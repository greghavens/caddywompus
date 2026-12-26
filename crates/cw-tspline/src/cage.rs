//! The control frame (cage) of a T-Spline body (§4): faces, edges, vertices and
//! grips.
//!
//! The cage is the API-visible topology: `TSplineBody.faces/edges/vertices/grips`
//! walk it, `boundingBox` bounds it (not the limit surface, §4.1), and `move` and
//! `transform` act on its vertices (§4.7). Grips are the editable control points:
//! every cage vertex carries its position grip, and extra grips may hang off a
//! vertex (§4.4, §4.5).
//!
//! **Identity.** Every cage has a process-wide unique identity (`uid`), and every
//! entity id carries the uid of its cage plus a slot index. An id therefore only
//! resolves on the cage that issued it: an id from another body, or from a cage
//! that replaced this one, does not resolve. Storage is slot based: a removed
//! entity leaves a free slot that is never reused, so a stale id never resolves to
//! a different entity. A cloned cage gets a fresh uid, so handles taken from one
//! copy are foreign to the other.
//!
//! **Record numbers.** Separately from the slot, every face, edge, vertex, grip
//! and link carries the number the TSM description lists it under (§5.4). These
//! numbers follow the kernel's allocation: a new entity takes the lowest free
//! number of its table, otherwise the next one past the end; removing an entity
//! frees its number, and free numbers at the end of a table are dropped, so the
//! table never ends in a gap. A free number inside a table is written as a bare
//! record and keeps the later numbers in place.
//!
//! **Links.** Each edge has two links (half-edges): the first leaves its start
//! vertex, the second its end vertex. The link that runs along a face loop
//! belongs to that face; a link no face uses runs along the open border. The
//! edge's start is the origin of its first link, and a face's loop starts at the
//! origin of its first link. The TSM `l` records are derived from this.
//!
//! **Geometry.** A vertex's position and its position grip's position are one
//! value: every mutation goes through [`Cage::set_vertex_position`] or
//! [`Cage::set_grip_position`], which keep them equal. Extra grips move with
//! their vertex.
//!
//! **Topology.** A face stores its boundary as an ordered vertex loop and the
//! parallel edge loop (edge `i` joins vertex `i` to vertex `i + 1`). A vertex that
//! sits on a straight side of a face because an edit stopped there is a
//! T-junction of that face; it is listed in the face loop and recorded as a
//! T-junction, and [`CageFace::side_count`] does not count it. Every builder
//! validates its whole input before it writes any storage or adjacency.
//!
//! Ordering: the collections iterate live slots in index order. That order is
//! stable while the body is unchanged. The API collections are ordered by
//! object identity, which no caller can rely on; compare by geometry.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::atomic::{AtomicU64, Ordering};

use cw_math::tolerance::kernel;
use cw_math::{Matrix4, Point3, Vector3};

use crate::error::TsplineError;
use crate::tsm::VertexDirection;

/// The process-wide cage identity counter. Zero is never issued.
static NEXT_CAGE_UID: AtomicU64 = AtomicU64::new(1);

fn next_cage_uid() -> u64 {
    NEXT_CAGE_UID.fetch_add(1, Ordering::Relaxed)
}

macro_rules! cage_id {
    ($(#[$meta:meta])* $name:ident) => {
        $(#[$meta])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name {
            cage: u64,
            index: u32,
        }

        impl $name {
            /// An id for the slot of the given cage.
            #[inline]
            #[must_use]
            pub(crate) const fn new(cage: u64, index: u32) -> Self {
                Self { cage, index }
            }

            /// The raw slot index within the owning cage.
            #[inline]
            #[must_use]
            pub const fn index(self) -> u32 {
                self.index
            }

            /// The identity of the cage that issued the id.
            #[inline]
            #[must_use]
            pub const fn cage_uid(self) -> u64 {
                self.cage
            }
        }
    };
}

cage_id!(
    /// A cage face id (§4.2 `TSplineFace`), scoped to its cage.
    CageFaceId
);
cage_id!(
    /// A cage edge id (§4.3 `TSplineEdge`), scoped to its cage.
    CageEdgeId
);
cage_id!(
    /// A cage vertex id (§4.4 `TSplineVertex`), scoped to its cage.
    CageVertexId
);
cage_id!(
    /// A cage grip id (§4.5 `TSplineGrip`), scoped to its cage.
    CageGripId
);

/// The four directions around a vertex in which extra grips are laid out
/// (§5.4 grip layout), counter-clockwise about the surface normal: `+v`,
/// `−u`, `−v`, `+u`.
pub const GRIP_DIRECTIONS: [VertexDirection; 4] = [
    VertexDirection::North,
    VertexDirection::West,
    VertexDirection::South,
    VertexDirection::East,
];

/// A cage vertex (§4.4): the control point and its grips.
#[derive(Clone, Debug, PartialEq)]
pub struct CageVertex {
    id: CageVertexId,
    /// The TSM record number (see the module docs).
    record: u32,
    /// The cage (control point) position, `geometry` (§4.4). Equal to the
    /// position of the vertex's position grip.
    position: Point3,
    /// The grips owned by this vertex: its position grip first, then the
    /// extra grips in layout order (§4.4).
    grips: Vec<u32>,
    /// The extra grip rows along each of [`GRIP_DIRECTIONS`]. Sector `k`
    /// (from direction `k` to direction `k + 1`, wrapping) holds
    /// `c[k] · (c[k + 1] + 1)` grips; the extra grips are listed sector by
    /// sector.
    grip_rows: [u32; 4],
    /// The incident edges, in the order they were attached.
    edges: Vec<u32>,
    /// Whether the vertex is frozen against edits (the immobilized refusals
    /// of §6).
    is_immobilized: bool,
    /// The link that orients the vertex's parameter directions, by record
    /// number, and the direction that link runs in.
    orientation: Option<u32>,
    direction: VertexDirection,
    /// The vertex's crease mark (a sharp vertex).
    is_sharp: bool,
    /// The poke-point numbers the vertex carries, ascending.
    poke_points: Vec<i32>,
}

impl CageVertex {
    /// The vertex id.
    #[must_use]
    pub const fn id(&self) -> CageVertexId {
        self.id
    }

    /// The number the TSM description lists the vertex under.
    #[must_use]
    pub const fn record(&self) -> u32 {
        self.record
    }

    /// The cage position (`geometry`).
    #[must_use]
    pub const fn position(&self) -> Point3 {
        self.position
    }

    /// The grip ids owned by this vertex, position grip first, then the
    /// extra grips in layout order (§4.4).
    #[must_use]
    pub fn grips(&self) -> Vec<CageGripId> {
        self.grips
            .iter()
            .map(|&g| CageGripId::new(self.id.cage, g))
            .collect()
    }

    /// The extra grip rows along each of [`GRIP_DIRECTIONS`].
    #[must_use]
    pub const fn grip_rows(&self) -> [u32; 4] {
        self.grip_rows
    }

    /// The incident edges (§4.4 `edges`).
    #[must_use]
    pub fn edges(&self) -> Vec<CageEdgeId> {
        self.edges
            .iter()
            .map(|&e| CageEdgeId::new(self.id.cage, e))
            .collect()
    }

    /// Whether the vertex is immobilized (§6 refusal state).
    #[must_use]
    pub const fn is_immobilized(&self) -> bool {
        self.is_immobilized
    }

    /// The direction the vertex's orienting link runs in.
    #[must_use]
    pub const fn direction(&self) -> VertexDirection {
        self.direction
    }

    /// The record number of the vertex's orienting link, if it has one.
    #[must_use]
    pub const fn orientation(&self) -> Option<u32> {
        self.orientation
    }

    /// Whether the vertex carries a crease mark.
    #[must_use]
    pub const fn is_sharp(&self) -> bool {
        self.is_sharp
    }

    /// The poke-point numbers of the vertex, ascending.
    #[must_use]
    pub fn poke_points(&self) -> &[i32] {
        &self.poke_points
    }
}

/// A cage grip (§4.5): an editable control point handle.
#[derive(Clone, Debug, PartialEq)]
pub struct CageGrip {
    id: CageGripId,
    /// The TSM record number.
    record: u32,
    /// The vertex the grip belongs to (`parentVertex`, §4.5).
    vertex: u32,
    /// The grip position in the cage (`geometry`, §4.5).
    position: Point3,
    /// True for every grip that is not its vertex's position grip (§4.5
    /// `isTangency`).
    is_tangency: bool,
    /// Whether the grip is linked to adjacent grips (§4.5 `isLinked`).
    is_linked: bool,
    /// Whether the grip is frozen against edits.
    is_frozen: bool,
    /// The weight of the control point (the fourth real of the TSM `g`
    /// record). Every primitive writes 1.
    weight: f64,
}

impl CageGrip {
    /// The grip id.
    #[must_use]
    pub const fn id(&self) -> CageGripId {
        self.id
    }

    /// The number the TSM description lists the grip under.
    #[must_use]
    pub const fn record(&self) -> u32 {
        self.record
    }

    /// The owning vertex (`parentVertex`).
    #[must_use]
    pub const fn vertex(&self) -> CageVertexId {
        CageVertexId::new(self.id.cage, self.vertex)
    }

    /// The grip position in the cage.
    #[must_use]
    pub const fn position(&self) -> Point3 {
        self.position
    }

    /// True for an extra grip (not the vertex's position grip).
    #[must_use]
    pub const fn is_tangency(&self) -> bool {
        self.is_tangency
    }

    /// Whether the grip is linked to adjacent grips. A fresh grip is not
    /// linked.
    #[must_use]
    pub const fn is_linked(&self) -> bool {
        self.is_linked
    }

    /// Whether the grip is frozen against edits.
    #[must_use]
    pub const fn is_frozen(&self) -> bool {
        self.is_frozen
    }

    /// The weight of the control point.
    #[must_use]
    pub const fn weight(&self) -> f64 {
        self.weight
    }
}

/// A cage edge (§4.3): a cage edge between two vertices.
#[derive(Clone, Debug, PartialEq)]
pub struct CageEdge {
    id: CageEdgeId,
    /// The TSM record number.
    record: u32,
    /// The vertex at the low parameter end (`startVertex`).
    start: u32,
    /// The vertex at the high parameter end (`endVertex`).
    end: u32,
    /// The record numbers of the edge's two links: the first leaves `start`,
    /// the second leaves `end`.
    links: [u32; 2],
    /// The adjacent cage faces: one on a boundary, two in the interior (§4.3).
    faces: Vec<u32>,
    /// The crease flag (`isCreased`, §4.3).
    is_creased: bool,
    /// Whether the edge is frozen against edits (§6 refusal state).
    is_immobilized: bool,
    /// The knot interval of the edge (the TSM `e` record's real). Fresh
    /// primitive edges carry 1 (the plane carries `1/n`); splitting an edge
    /// divides its interval between the pieces.
    knot_interval: f64,
    /// The end condition of a clamped border edge (the TSM `ec` record):
    /// `Some(0.0)` on a clamped border, `None` elsewhere.
    end_condition: Option<f64>,
}

impl CageEdge {
    /// The edge id.
    #[must_use]
    pub const fn id(&self) -> CageEdgeId {
        self.id
    }

    /// The number the TSM description lists the edge under.
    #[must_use]
    pub const fn record(&self) -> u32 {
        self.record
    }

    /// The vertex at the low parameter end.
    #[must_use]
    pub const fn start(&self) -> CageVertexId {
        CageVertexId::new(self.id.cage, self.start)
    }

    /// The vertex at the high parameter end.
    #[must_use]
    pub const fn end(&self) -> CageVertexId {
        CageVertexId::new(self.id.cage, self.end)
    }

    /// The record numbers of the two links: the one leaving the start vertex,
    /// then the one leaving the end vertex.
    #[must_use]
    pub const fn links(&self) -> [u32; 2] {
        self.links
    }

    /// The adjacent cage faces (§4.3).
    #[must_use]
    pub fn faces(&self) -> Vec<CageFaceId> {
        self.faces
            .iter()
            .map(|&f| CageFaceId::new(self.id.cage, f))
            .collect()
    }

    /// The crease flag (§4.3).
    #[must_use]
    pub const fn is_creased(&self) -> bool {
        self.is_creased
    }

    /// Whether the edge is immobilized (§6 refusal state).
    #[must_use]
    pub const fn is_immobilized(&self) -> bool {
        self.is_immobilized
    }

    /// The knot interval.
    #[must_use]
    pub const fn knot_interval(&self) -> f64 {
        self.knot_interval
    }

    /// The end condition of a clamped border edge, if any.
    #[must_use]
    pub const fn end_condition(&self) -> Option<f64> {
        self.end_condition
    }

    /// The other endpoint, given one of the two.
    pub(crate) fn other(&self, vertex: u32) -> u32 {
        if self.start == vertex {
            self.end
        } else {
            self.start
        }
    }
}

/// A cage face (§4.2): a region of the cage bounded by edges.
#[derive(Clone, Debug, PartialEq)]
pub struct CageFace {
    id: CageFaceId,
    /// The TSM record number.
    record: u32,
    /// The boundary vertex loop.
    vertices: Vec<u32>,
    /// The boundary edge loop: edge `i` joins vertex `i` to vertex `i + 1`.
    edges: Vec<u32>,
    /// The loop vertices that are T-junctions of this face.
    t_junctions: Vec<u32>,
    /// Whether the face is frozen against edits (§6 refusal state).
    is_immobilized: bool,
    /// The face flags of the TSM `f` record (bit 0: hidden).
    flags: i32,
}

impl CageFace {
    /// The face id.
    #[must_use]
    pub const fn id(&self) -> CageFaceId {
        self.id
    }

    /// The number the TSM description lists the face under.
    #[must_use]
    pub const fn record(&self) -> u32 {
        self.record
    }

    /// The edges bounding the cage face, in loop order: edge `i` joins
    /// vertex `i` to vertex `i + 1`.
    #[must_use]
    pub fn edges(&self) -> Vec<CageEdgeId> {
        self.edges
            .iter()
            .map(|&e| CageEdgeId::new(self.id.cage, e))
            .collect()
    }

    /// The boundary vertices, in loop order, counter-clockwise about the
    /// face normal, starting at the origin of the face's first link.
    /// T-junction vertices are part of the loop.
    #[must_use]
    pub fn vertices(&self) -> Vec<CageVertexId> {
        self.vertices
            .iter()
            .map(|&v| CageVertexId::new(self.id.cage, v))
            .collect()
    }

    /// The loop vertices that are T-junctions of this face.
    #[must_use]
    pub fn t_junctions(&self) -> Vec<CageVertexId> {
        self.t_junctions
            .iter()
            .map(|&v| CageVertexId::new(self.id.cage, v))
            .collect()
    }

    /// The number of sides: 3 for a triangle, 4 for a quad, n for an n-gon
    /// (§4.2 `sideCount`). T-junction vertices do not start a side.
    #[must_use]
    pub fn side_count(&self) -> usize {
        self.vertices.len() - self.t_junctions.len()
    }

    /// Whether the face is immobilized (§6 refusal state).
    #[must_use]
    pub const fn is_immobilized(&self) -> bool {
        self.is_immobilized
    }

    /// The face flags of the TSM `f` record (bit 0: hidden).
    #[must_use]
    pub const fn flags(&self) -> i32 {
        self.flags
    }

    pub(crate) fn raw_vertices(&self) -> &[u32] {
        &self.vertices
    }

    pub(crate) fn raw_edges(&self) -> &[u32] {
        &self.edges
    }

    pub(crate) fn raw_t_junctions(&self) -> &[u32] {
        &self.t_junctions
    }

    /// The corner vertices: the loop without its T-junctions.
    pub(crate) fn raw_corners(&self) -> Vec<u32> {
        self.vertices
            .iter()
            .copied()
            .filter(|v| !self.t_junctions.contains(v))
            .collect()
    }
}

/// A pool of record numbers (see the module docs): the lowest free number
/// is taken first, and free numbers at the end of the table are dropped.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct RecordPool {
    free: std::collections::BTreeSet<u32>,
    len: u32,
    /// Whether new numbers are appended past the end instead of taking the
    /// lowest free one.
    appending: bool,
}

impl RecordPool {
    /// Takes the lowest free number, or the next one past the end (always
    /// the next one past the end while appending).
    pub(crate) fn take(&mut self) -> u32 {
        if self.appending {
            self.len += 1;
            return self.len - 1;
        }
        if let Some(&n) = self.free.iter().next() {
            self.free.remove(&n);
            n
        } else {
            self.len += 1;
            self.len - 1
        }
    }

    /// Marks a given number used (builders and the TSM reader number their
    /// records themselves). Numbers skipped over become free.
    pub(crate) fn claim(&mut self, n: u32) {
        if n >= self.len {
            self.free.extend(self.len..n);
            self.len = n + 1;
        } else {
            self.free.remove(&n);
        }
    }

    /// Frees a number; free numbers at the end are dropped.
    pub(crate) fn release(&mut self, n: u32) {
        self.free.insert(n);
        while self.len > 0 && self.free.remove(&(self.len - 1)) {
            self.len -= 1;
        }
    }

    /// Extends the table to at least `n` numbers; the added ones are free.
    pub(crate) fn claim_len(&mut self, n: u32) {
        if n > self.len {
            self.free.extend(self.len..n);
            self.len = n;
        }
    }

    /// The table length: one past the highest number in use.
    pub(crate) const fn len(&self) -> u32 {
        self.len
    }
}

/// The record pools of a cage, one per TSM table.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct Records {
    pub faces: RecordPool,
    pub edges: RecordPool,
    pub vertices: RecordPool,
    pub links: RecordPool,
    pub grips: RecordPool,
}

impl Records {
    /// Switches every pool between taking the lowest free number (the
    /// default) and appending past the end of the table.
    pub(crate) fn set_appending(&mut self, appending: bool) {
        for pool in [
            &mut self.faces,
            &mut self.edges,
            &mut self.vertices,
            &mut self.links,
            &mut self.grips,
        ] {
            pool.appending = appending;
        }
    }
}

/// The radial symmetry a revolved primitive carries (§5.4 symmetry records):
/// the frame of the pattern, its segment count and sweep, the isolated faces,
/// and for faces, edges and vertices the map from each element to its
/// partner one segment further counter-clockwise. Elements of the last
/// segment have no forward partner (nothing wraps). Maps and the isolated
/// faces are kept by slot, so they survive renumbering; an element that is
/// removed leaves the maps.
#[derive(Clone, Debug, PartialEq)]
pub struct Radial {
    /// The frame origin, X axis and Y axis, each as `x y z w`.
    pub plane: [f64; 12],
    /// The number of segments.
    pub segments: i32,
    /// The sweep, as a fraction of a full turn.
    pub sweep: f64,
    /// The isolated faces, by slot.
    pub isolate: Vec<u32>,
    /// Forward partners of faces, by slot.
    pub faces: BTreeMap<u32, u32>,
    /// Forward partners of edges, by slot.
    pub edges: BTreeMap<u32, u32>,
    /// Forward partners of vertices, by slot.
    pub vertices: BTreeMap<u32, u32>,
}

impl Radial {
    fn transform(&mut self, matrix: &Matrix4) {
        let p = &mut self.plane;
        let origin = matrix.transform_point(Point3::new(p[0], p[1], p[2]));
        let x = matrix.transform_vector(Vector3::new(p[4], p[5], p[6]));
        let y = matrix.transform_vector(Vector3::new(p[8], p[9], p[10]));
        *p = [
            origin.x, origin.y, origin.z, p[3], x.x, x.y, x.z, p[7], y.x, y.y, y.z, p[11],
        ];
    }

    fn forget(map: &mut BTreeMap<u32, u32>, slot: u32) {
        map.retain(|&a, &mut b| a != slot && b != slot);
    }
}

/// A mirror symmetry a primitive carries (§5.4 symmetry records): the
/// mirror frame (a point on the plane and two axes in it, each as
/// `x y z w`; the normal is the first axis crossed with the second), the
/// isolated faces, and for faces, edges
/// and vertices each element's mirror image with a flag marking the
/// elements on the positive side of the plane. Elements on the plane are
/// their own image. Kept by slot; a removed element leaves the maps.
#[derive(Clone, Debug, PartialEq)]
pub struct Mirror {
    /// The frame origin, first axis and second axis, each as `x y z w`.
    pub plane: [f64; 12],
    /// The isolated faces, by slot.
    pub isolate: Vec<u32>,
    /// Face images and flags, by slot.
    pub faces: BTreeMap<u32, (u32, bool)>,
    /// Edge images and flags, by slot.
    pub edges: BTreeMap<u32, (u32, bool)>,
    /// Vertex images and flags, by slot.
    pub vertices: BTreeMap<u32, (u32, bool)>,
}

impl Mirror {
    fn transform(&mut self, matrix: &Matrix4) {
        let p = &mut self.plane;
        let origin = matrix.transform_point(Point3::new(p[0], p[1], p[2]));
        let a = matrix.transform_vector(Vector3::new(p[4], p[5], p[6]));
        let b = matrix.transform_vector(Vector3::new(p[8], p[9], p[10]));
        *p = [
            origin.x, origin.y, origin.z, p[3], a.x, a.y, a.z, p[7], b.x, b.y, b.z, p[11],
        ];
    }

    fn forget(map: &mut BTreeMap<u32, (u32, bool)>, slot: u32) {
        map.retain(|&a, &mut (b, _)| a != slot && b != slot);
    }
}

/// The control frame of a T-Spline body (§4): the four entity collections.
#[derive(Debug)]
pub struct Cage {
    uid: u64,
    faces: Vec<Option<CageFace>>,
    edges: Vec<Option<CageEdge>>,
    vertices: Vec<Option<CageVertex>>,
    grips: Vec<Option<CageGrip>>,
    records: Records,
    /// The radial symmetry record, if the cage has one.
    radial: Option<Radial>,
    /// The mirror symmetry records.
    mirrors: Vec<Mirror>,
    /// Whether the cage carries crease records (set by the first crease edit
    /// or read from a description); once present they are written even
    /// when nothing is creased.
    crease_records: bool,
}

impl Default for Cage {
    fn default() -> Self {
        Self::new()
    }
}

impl Clone for Cage {
    /// A copy with a **fresh** identity: handles taken from the original are
    /// foreign to the copy.
    fn clone(&self) -> Self {
        self.clone_with_uid(next_cage_uid())
    }
}

impl PartialEq for Cage {
    /// Structural equality: the same slots with the same contents, whatever
    /// the identities of the two cages.
    fn eq(&self, other: &Self) -> bool {
        let a = self.clone_with_uid(0);
        let b = other.clone_with_uid(0);
        a.faces == b.faces
            && a.edges == b.edges
            && a.vertices == b.vertices
            && a.grips == b.grips
            && a.crease_records == b.crease_records
            && a.radial == b.radial
            && a.mirrors == b.mirrors
    }
}

/// The failure a cage builder reports: code 3 carrying what was wrong.
fn invalid(message: &str) -> TsplineError {
    TsplineError::validation_message(message)
}

fn is_finite_point(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

impl Cage {
    /// An empty cage with a fresh identity.
    #[must_use]
    pub fn new() -> Self {
        Self {
            uid: next_cage_uid(),
            faces: Vec::new(),
            edges: Vec::new(),
            vertices: Vec::new(),
            grips: Vec::new(),
            records: Records::default(),
            crease_records: false,
            radial: None,
            mirrors: Vec::new(),
        }
    }

    /// The process-wide identity of this cage.
    #[must_use]
    pub const fn uid(&self) -> u64 {
        self.uid
    }

    /// A copy that keeps this cage's identity (the undo history and the
    /// transactional rollback restore such copies, so handles stay valid).
    pub(crate) fn snapshot(&self) -> Self {
        self.clone_with_uid(self.uid)
    }

    fn clone_with_uid(&self, uid: u64) -> Self {
        Self {
            uid,
            faces: self
                .faces
                .iter()
                .map(|slot| {
                    slot.clone().map(|mut f| {
                        f.id = CageFaceId::new(uid, f.id.index);
                        f
                    })
                })
                .collect(),
            edges: self
                .edges
                .iter()
                .map(|slot| {
                    slot.clone().map(|mut e| {
                        e.id = CageEdgeId::new(uid, e.id.index);
                        e
                    })
                })
                .collect(),
            vertices: self
                .vertices
                .iter()
                .map(|slot| {
                    slot.clone().map(|mut v| {
                        v.id = CageVertexId::new(uid, v.id.index);
                        v
                    })
                })
                .collect(),
            grips: self
                .grips
                .iter()
                .map(|slot| {
                    slot.clone().map(|mut g| {
                        g.id = CageGripId::new(uid, g.id.index);
                        g
                    })
                })
                .collect(),
            records: self.records.clone(),
            crease_records: self.crease_records,
            radial: self.radial.clone(),
            mirrors: self.mirrors.clone(),
        }
    }

    // ------------------------------------------------------------------
    // Collections (§4.6)
    // ------------------------------------------------------------------

    /// The live cage faces, in slot order (§4.6 collection).
    pub fn faces(&self) -> impl Iterator<Item = &CageFace> + '_ {
        self.faces.iter().flatten()
    }

    /// The live cage edges, in slot order.
    pub fn edges(&self) -> impl Iterator<Item = &CageEdge> + '_ {
        self.edges.iter().flatten()
    }

    /// The live cage vertices, in slot order.
    pub fn vertices(&self) -> impl Iterator<Item = &CageVertex> + '_ {
        self.vertices.iter().flatten()
    }

    /// The live cage grips, in slot order.
    pub fn grips(&self) -> impl Iterator<Item = &CageGrip> + '_ {
        self.grips.iter().flatten()
    }

    /// The number of live faces (§4.6 `count`).
    #[must_use]
    pub fn face_count(&self) -> usize {
        self.faces().count()
    }

    /// The number of live edges.
    #[must_use]
    pub fn edge_count(&self) -> usize {
        self.edges().count()
    }

    /// The number of live vertices.
    #[must_use]
    pub fn vertex_count(&self) -> usize {
        self.vertices().count()
    }

    /// The number of live grips.
    #[must_use]
    pub fn grip_count(&self) -> usize {
        self.grips().count()
    }

    /// The slot table sizes (faces, edges, vertices, grips), free slots
    /// included.
    #[must_use]
    pub fn slot_counts(&self) -> [usize; 4] {
        [
            self.faces.len(),
            self.edges.len(),
            self.vertices.len(),
            self.grips.len(),
        ]
    }

    /// The id of the live face in slot `index`, if any.
    #[must_use]
    pub fn face_id(&self, index: u32) -> Option<CageFaceId> {
        self.raw_face(index).map(CageFace::id)
    }

    /// The id of the live edge in slot `index`, if any.
    #[must_use]
    pub fn edge_id(&self, index: u32) -> Option<CageEdgeId> {
        self.raw_edge(index).map(CageEdge::id)
    }

    /// The id of the live vertex in slot `index`, if any.
    #[must_use]
    pub fn vertex_id(&self, index: u32) -> Option<CageVertexId> {
        self.raw_vertex(index).map(CageVertex::id)
    }

    /// The id of the live grip in slot `index`, if any.
    #[must_use]
    pub fn grip_id(&self, index: u32) -> Option<CageGripId> {
        self.raw_grip(index).map(CageGrip::id)
    }

    /// The face with the given id, or `None` when the id is foreign, stale or
    /// out of range.
    #[must_use]
    pub fn face(&self, id: CageFaceId) -> Option<&CageFace> {
        (id.cage == self.uid)
            .then(|| self.raw_face(id.index))
            .flatten()
    }

    /// The edge with the given id, or `None` when it does not resolve here.
    #[must_use]
    pub fn edge(&self, id: CageEdgeId) -> Option<&CageEdge> {
        (id.cage == self.uid)
            .then(|| self.raw_edge(id.index))
            .flatten()
    }

    /// The vertex with the given id, or `None` when it does not resolve here.
    #[must_use]
    pub fn vertex(&self, id: CageVertexId) -> Option<&CageVertex> {
        (id.cage == self.uid)
            .then(|| self.raw_vertex(id.index))
            .flatten()
    }

    /// The grip with the given id, or `None` when it does not resolve here.
    #[must_use]
    pub fn grip(&self, id: CageGripId) -> Option<&CageGrip> {
        (id.cage == self.uid)
            .then(|| self.raw_grip(id.index))
            .flatten()
    }

    pub(crate) fn raw_face(&self, index: u32) -> Option<&CageFace> {
        self.faces.get(index as usize).and_then(Option::as_ref)
    }

    pub(crate) fn raw_edge(&self, index: u32) -> Option<&CageEdge> {
        self.edges.get(index as usize).and_then(Option::as_ref)
    }

    pub(crate) fn raw_vertex(&self, index: u32) -> Option<&CageVertex> {
        self.vertices.get(index as usize).and_then(Option::as_ref)
    }

    pub(crate) fn raw_grip(&self, index: u32) -> Option<&CageGrip> {
        self.grips.get(index as usize).and_then(Option::as_ref)
    }

    fn face_mut(&mut self, index: u32) -> &mut CageFace {
        self.faces[index as usize].as_mut().expect("a live face")
    }

    fn edge_mut(&mut self, index: u32) -> &mut CageEdge {
        self.edges[index as usize].as_mut().expect("a live edge")
    }

    fn vertex_mut(&mut self, index: u32) -> &mut CageVertex {
        self.vertices[index as usize]
            .as_mut()
            .expect("a live vertex")
    }

    fn grip_mut(&mut self, index: u32) -> &mut CageGrip {
        self.grips[index as usize].as_mut().expect("a live grip")
    }

    pub(crate) fn live_face_indices(&self) -> Vec<u32> {
        self.faces().map(|f| f.id.index).collect()
    }

    pub(crate) fn live_edge_indices(&self) -> Vec<u32> {
        self.edges().map(|e| e.id.index).collect()
    }

    pub(crate) fn live_vertex_indices(&self) -> Vec<u32> {
        self.vertices().map(|v| v.id.index).collect()
    }

    pub(crate) fn position_of(&self, vertex: u32) -> Point3 {
        self.raw_vertex(vertex).expect("a live vertex").position
    }

    // ------------------------------------------------------------------
    // Validated builders
    // ------------------------------------------------------------------

    /// Adds a vertex with its position grip (§4.4: the position grip comes
    /// first; tangency handles are added separately) and returns the vertex
    /// id. A non-finite position is refused (code 3) before anything is
    /// written.
    pub fn add_vertex(&mut self, position: Point3) -> Result<CageVertexId, TsplineError> {
        if !is_finite_point(position) {
            return Err(invalid("a vertex position must be finite"));
        }
        Ok(CageVertexId::new(self.uid, self.push_vertex(position)))
    }

    /// Adds an edge between two live, distinct vertices that are not joined
    /// yet, and returns its id. Anything else is refused (code 3) before
    /// anything is written.
    pub fn add_edge(
        &mut self,
        start: CageVertexId,
        end: CageVertexId,
    ) -> Result<CageEdgeId, TsplineError> {
        if self.vertex(start).is_none() || self.vertex(end).is_none() {
            return Err(invalid("an edge endpoint does not resolve on this cage"));
        }
        if start == end {
            return Err(invalid("an edge needs two distinct endpoints"));
        }
        if self.find_edge(start.index, end.index).is_some() {
            return Err(invalid("the two vertices are already joined by an edge"));
        }
        Ok(CageEdgeId::new(
            self.uid,
            self.push_edge(start.index, end.index),
        ))
    }

    /// Adds a face bounded by the given vertex loop and returns its id. The
    /// loop needs at least three distinct live vertices; consecutive vertices
    /// that are already joined reuse that edge, which must border at most one
    /// face so far; missing edges are created. Every check runs before
    /// anything is written (code 3).
    pub fn add_face(&mut self, vertices: &[CageVertexId]) -> Result<CageFaceId, TsplineError> {
        if vertices.iter().any(|v| self.vertex(*v).is_none()) {
            return Err(invalid("a face corner does not resolve on this cage"));
        }
        let raw: Vec<u32> = vertices.iter().map(|v| v.index).collect();
        self.check_face_loop(&raw)?;
        Ok(CageFaceId::new(self.uid, self.push_face_loop(&raw)))
    }

    /// Adds an extra grip to a live vertex (§4.4/§4.5) and returns its id: one
    /// more grip row along `direction` (one of [`GRIP_DIRECTIONS`]). The
    /// layout keeps each sector a full grid, so a row can only be added along
    /// a direction whose two neighbouring directions carry no rows yet. A
    /// vertex that does not resolve, any other direction, a blocked direction
    /// or a non-finite position is refused (code 3) before the grip table
    /// grows.
    pub fn add_tangency_grip(
        &mut self,
        vertex: CageVertexId,
        direction: VertexDirection,
        position: Point3,
    ) -> Result<CageGripId, TsplineError> {
        let Some(v) = self.vertex(vertex) else {
            return Err(invalid("the parent vertex does not resolve on this cage"));
        };
        let Some(k) = GRIP_DIRECTIONS.iter().position(|d| *d == direction) else {
            return Err(invalid("a grip row runs north, west, south or east"));
        };
        let rows = v.grip_rows;
        if rows[(k + 1) % 4] != 0 || rows[(k + 3) % 4] != 0 {
            return Err(invalid(
                "a grip row needs both neighbouring directions free of rows",
            ));
        }
        if !is_finite_point(position) {
            return Err(invalid("a grip position must be finite"));
        }
        // Sector k holds rows[k] grips (no rows beside it); the new grip ends
        // it. Sectors before k come first in the list.
        let before: usize = (0..k)
            .map(|s| (rows[s] * (rows[(s + 1) % 4] + 1)) as usize)
            .sum();
        let at = 1 + before + rows[k] as usize;
        let index = self.push_grip(vertex.index, position, true);
        let v = self.vertex_mut(vertex.index);
        v.grips.insert(at, index);
        v.grip_rows[k] += 1;
        Ok(CageGripId::new(self.uid, index))
    }

    /// Grows a vertex's grip group by one row along ring position `k`. Every
    /// existing grip keeps its cell. The new cells are filled sector by
    /// sector, row by row and then across, each with a new extra grip
    /// standing on the nearest existing grip of its sector. A new cell of a
    /// sector marked in `empty`, past its first column, would stay without a
    /// grip, which a cage cannot hold, so that is refused. Returns the new
    /// grips in creation order.
    pub(crate) fn grow_grip_row(
        &mut self,
        vertex: u32,
        k: usize,
        empty: [bool; 4],
    ) -> Result<Vec<u32>, TsplineError> {
        let (old_rows, old_grips) = {
            let v = self.raw_vertex(vertex).expect("live vertex");
            (v.grip_rows, v.grips.clone())
        };
        let old = |s: usize, a: u32, b: u32| -> u32 {
            if a == 0 && b == 0 {
                return old_grips[0];
            }
            let (s, a0, b) = if a == 0 {
                ((s + 1) % 4, b - 1, 0)
            } else {
                (s, a - 1, b)
            };
            let start: u32 = (0..s)
                .map(|t| old_rows[t] * (old_rows[(t + 1) % 4] + 1))
                .sum();
            old_grips[1 + (start + b * old_rows[s] + a0) as usize]
        };
        let mut rows = old_rows;
        rows[k] += 1;
        let mut cells: Vec<u32> = Vec::new();
        let mut created = Vec::new();
        for s in 0..4 {
            let next = (s + 1) % 4;
            let a_end = old_rows[s].max(rows[s]) + 1;
            let b_end = old_rows[next].max(rows[next]) + 1;
            let mut block = vec![u32::MAX; (rows[s] * (rows[next] + 1)) as usize];
            for a in 1..a_end {
                for b in 0..b_end {
                    if a > rows[s] || b > rows[next] {
                        continue;
                    }
                    let at = (b * rows[s] + a - 1) as usize;
                    if a <= old_rows[s] && b <= old_rows[next] {
                        block[at] = old(s, a, b);
                        continue;
                    }
                    if empty[s] && b > 0 {
                        return Err(invalid("a grip row would leave a cell without a grip"));
                    }
                    let source = old(s, a.min(old_rows[s]), b.min(old_rows[next]));
                    let (position, weight) = {
                        let g = self.raw_grip(source).expect("live grip");
                        (g.position, g.weight)
                    };
                    let grip = self.push_grip(vertex, position, true);
                    self.grip_mut(grip).weight = weight;
                    block[at] = grip;
                    created.push(grip);
                }
            }
            cells.extend(block);
        }
        let v = self.vertex_mut(vertex);
        v.grip_rows = rows;
        v.grips.truncate(1);
        v.grips.extend(cells);
        Ok(created)
    }

    /// The loop checks of [`Cage::add_face`] on raw indices.
    pub(crate) fn check_face_loop(&self, raw: &[u32]) -> Result<(), TsplineError> {
        if raw.len() < 3 {
            return Err(invalid("a face needs at least three corners"));
        }
        let distinct: HashSet<u32> = raw.iter().copied().collect();
        if distinct.len() != raw.len() {
            return Err(invalid("a face corner is repeated"));
        }
        if raw.iter().any(|&v| self.raw_vertex(v).is_none()) {
            return Err(invalid("a face corner does not resolve on this cage"));
        }
        for i in 0..raw.len() {
            let (a, b) = (raw[i], raw[(i + 1) % raw.len()]);
            if let Some(edge) = self.find_edge(a, b) {
                let faces = &self.raw_edge(edge).expect("live").faces;
                if faces.len() >= 2 {
                    return Err(invalid(
                        "a face side would join an edge that already borders two faces",
                    ));
                }
                if faces.iter().any(|&f| self.face_walks(f, a, b)) {
                    return Err(invalid(
                        "a face side would run the same way as the face beside it",
                    ));
                }
            }
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // Raw storage (callers validate first)
    // ------------------------------------------------------------------

    /// Adds a vertex with its position grip and returns the vertex slot.
    pub(crate) fn push_vertex(&mut self, position: Point3) -> u32 {
        let grip = self.push_grip(u32::MAX, position, false);
        self.push_vertex_on(vec![grip], [0; 4])
    }

    /// Adds a vertex owning grips made beforehand with
    /// [`Self::push_loose_grip`]: the position grip first, then the extra
    /// grips in layout order for the given rows. The vertex takes the
    /// position grip's position.
    pub(crate) fn push_vertex_on(&mut self, grips: Vec<u32>, grip_rows: [u32; 4]) -> u32 {
        let index = self.vertices.len() as u32;
        let record = self.records.vertices.take();
        let position = self.raw_grip(grips[0]).expect("a live grip").position;
        for (i, &grip) in grips.iter().enumerate() {
            let g = self.grip_mut(grip);
            g.vertex = index;
            g.is_tangency = i > 0;
        }
        self.vertices.push(Some(CageVertex {
            id: CageVertexId::new(self.uid, index),
            record,
            position,
            grips,
            grip_rows,
            edges: Vec::new(),
            is_immobilized: false,
            orientation: None,
            direction: VertexDirection::Invalid,
            is_sharp: false,
            poke_points: Vec::new(),
        }));
        index
    }

    /// Adds a grip that a vertex made later will own.
    pub(crate) fn push_loose_grip(&mut self, position: Point3) -> u32 {
        self.push_grip(u32::MAX, position, false)
    }

    fn push_grip(&mut self, vertex: u32, position: Point3, is_tangency: bool) -> u32 {
        let index = self.grips.len() as u32;
        let record = self.records.grips.take();
        self.grips.push(Some(CageGrip {
            id: CageGripId::new(self.uid, index),
            record,
            vertex,
            position,
            is_tangency,
            is_linked: false,
            is_frozen: false,
            weight: 1.0,
        }));
        index
    }

    /// Adds an edge with two new links and returns its slot.
    pub(crate) fn push_edge(&mut self, start: u32, end: u32) -> u32 {
        let index = self.edges.len() as u32;
        let record = self.records.edges.take();
        let links = [self.records.links.take(), self.records.links.take()];
        self.edges.push(Some(CageEdge {
            id: CageEdgeId::new(self.uid, index),
            record,
            start,
            end,
            links,
            faces: Vec::new(),
            is_creased: false,
            is_immobilized: false,
            knot_interval: 1.0,
            end_condition: None,
        }));
        self.vertex_mut(start).edges.push(index);
        self.vertex_mut(end).edges.push(index);
        index
    }

    /// Adds a face over a checked loop, creating the missing edges.
    pub(crate) fn push_face_loop(&mut self, raw: &[u32]) -> u32 {
        let n = raw.len();
        let mut edges = Vec::with_capacity(n);
        for i in 0..n {
            let (a, b) = (raw[i], raw[(i + 1) % n]);
            let edge = match self.find_edge(a, b) {
                Some(edge) => edge,
                None => self.push_edge(a, b),
            };
            edges.push(edge);
        }
        self.push_face_on(raw.to_vec(), edges)
    }

    /// Adds a face over a loop of existing edges (edge `i` joins vertex `i`
    /// to vertex `i + 1`).
    pub(crate) fn push_face_on(&mut self, vertices: Vec<u32>, edges: Vec<u32>) -> u32 {
        let index = self.faces.len() as u32;
        let record = self.records.faces.take();
        for &edge in &edges {
            self.edge_mut(edge).faces.push(index);
        }
        self.faces.push(Some(CageFace {
            id: CageFaceId::new(self.uid, index),
            record,
            vertices,
            edges,
            t_junctions: Vec::new(),
            is_immobilized: false,
            flags: 0,
        }));
        index
    }

    /// Switches the record pools between taking the lowest free number and
    /// appending past the end of each table.
    pub(crate) fn set_appending(&mut self, appending: bool) {
        self.records.set_appending(appending);
    }

    /// Gives an edge of a freshly built cage its link numbers; the builder
    /// calls [`Self::rebuild_records`] once every edge has them.
    pub(crate) fn set_links(&mut self, edge: u32, links: [u32; 2]) {
        self.edge_mut(edge).links = links;
    }

    /// Rebuilds the record pools from the records the live entities carry.
    pub(crate) fn rebuild_records(&mut self) {
        let mut records = Records::default();
        for f in self.faces.iter().flatten() {
            records.faces.claim(f.record);
        }
        for e in self.edges.iter().flatten() {
            records.edges.claim(e.record);
            records.links.claim(e.links[0]);
            records.links.claim(e.links[1]);
        }
        for v in self.vertices.iter().flatten() {
            records.vertices.claim(v.record);
        }
        for g in self.grips.iter().flatten() {
            records.grips.claim(g.record);
        }
        self.records = records;
    }

    /// The radial symmetry record, if any.
    #[must_use]
    pub fn radial(&self) -> Option<&Radial> {
        self.radial.as_ref()
    }

    /// The mirror symmetry records.
    #[must_use]
    pub fn mirrors(&self) -> &[Mirror] {
        &self.mirrors
    }

    /// Sets the mirror symmetry records.
    pub(crate) fn set_mirrors(&mut self, mirrors: Vec<Mirror>) {
        self.mirrors = mirrors;
    }

    /// Sets the radial symmetry record.
    pub(crate) fn set_radial(&mut self, radial: Option<Radial>) {
        self.radial = radial;
    }

    /// Whether the cage carries crease records.
    pub(crate) const fn has_crease_records(&self) -> bool {
        self.crease_records
    }

    /// The TSM table lengths: faces, edges, vertices, links, grips.
    pub(crate) const fn record_lengths(&self) -> [u32; 5] {
        [
            self.records.faces.len(),
            self.records.edges.len(),
            self.records.vertices.len(),
            self.records.links.len(),
            self.records.grips.len(),
        ]
    }

    /// Sets a vertex's orienting link (by record number) and its direction.
    pub(crate) fn set_orientation(&mut self, vertex: u32, link: Option<u32>, dir: VertexDirection) {
        let v = self.vertex_mut(vertex);
        v.orientation = link;
        v.direction = dir;
    }

    /// Sets the end condition of an edge (`Some(0.0)` on a clamped border).
    pub(crate) fn set_end_condition(&mut self, edge: u32, value: Option<f64>) {
        self.edge_mut(edge).end_condition = value;
    }

    /// Sets the knot interval of an edge.
    pub(crate) fn set_knot_interval(&mut self, edge: u32, value: f64) {
        self.edge_mut(edge).knot_interval = value;
    }

    /// Restores the tables read from a TSM description (§5.4). Each table is
    /// positional: slot `n` is record `n`, and a `None` slot is a free
    /// record. The caller has validated every cross reference.
    pub(crate) fn from_raw_parts(
        faces: Vec<Option<RawFace>>,
        edges: Vec<Option<RawEdge>>,
        vertices: Vec<Option<RawVertex>>,
        grips: Vec<Option<RawGrip>>,
        crease_records: bool,
    ) -> Self {
        let uid = next_cage_uid();
        let mut cage = Self {
            uid,
            faces: Vec::with_capacity(faces.len()),
            edges: Vec::with_capacity(edges.len()),
            vertices: Vec::with_capacity(vertices.len()),
            grips: Vec::with_capacity(grips.len()),
            records: Records::default(),
            crease_records,
            radial: None,
            mirrors: Vec::new(),
        };
        for (index, slot) in vertices.into_iter().enumerate() {
            cage.vertices.push(slot.map(|v| CageVertex {
                id: CageVertexId::new(uid, index as u32),
                record: index as u32,
                position: v.position,
                grips: v.grips,
                grip_rows: v.grip_rows,
                edges: Vec::new(),
                is_immobilized: v.is_immobilized,
                orientation: v.orientation,
                direction: v.direction,
                is_sharp: v.is_sharp,
                poke_points: v.poke_points,
            }));
        }
        for (index, slot) in grips.into_iter().enumerate() {
            cage.grips.push(slot.map(|g| CageGrip {
                id: CageGripId::new(uid, index as u32),
                record: index as u32,
                vertex: g.vertex,
                position: g.position,
                is_tangency: g.is_tangency,
                is_linked: g.is_linked,
                is_frozen: g.is_frozen,
                weight: g.weight,
            }));
        }
        for (index, slot) in edges.into_iter().enumerate() {
            let edge = slot.map(|e| CageEdge {
                id: CageEdgeId::new(uid, index as u32),
                record: index as u32,
                start: e.start,
                end: e.end,
                links: e.links,
                faces: Vec::new(),
                is_creased: e.is_creased,
                is_immobilized: e.is_immobilized,
                knot_interval: e.knot_interval,
                end_condition: e.end_condition,
            });
            if let Some(e) = &edge {
                let (s, t) = (e.start, e.end);
                cage.edges.push(edge);
                cage.vertex_mut(s).edges.push(index as u32);
                cage.vertex_mut(t).edges.push(index as u32);
            } else {
                cage.edges.push(None);
            }
        }
        for (index, slot) in faces.into_iter().enumerate() {
            match slot {
                Some(f) => {
                    for &edge in &f.edges {
                        cage.edge_mut(edge).faces.push(index as u32);
                    }
                    cage.faces.push(Some(CageFace {
                        id: CageFaceId::new(uid, index as u32),
                        record: index as u32,
                        vertices: f.vertices,
                        edges: f.edges,
                        t_junctions: f.t_junctions,
                        is_immobilized: f.is_immobilized,
                        flags: f.flags,
                    }));
                }
                None => cage.faces.push(None),
            }
        }
        cage.rebuild_records();
        // A read table may end in free records; they stay in the table.
        cage.records.faces.claim_len(cage.faces.len() as u32);
        cage.records.edges.claim_len(cage.edges.len() as u32);
        cage.records.vertices.claim_len(cage.vertices.len() as u32);
        cage.records.grips.claim_len(cage.grips.len() as u32);
        cage
    }
    // ------------------------------------------------------------------
    // Adjacency queries
    // ------------------------------------------------------------------

    /// The edge joining two vertices, if any.
    pub(crate) fn find_edge(&self, a: u32, b: u32) -> Option<u32> {
        let vertex = self.raw_vertex(a)?;
        vertex.edges.iter().copied().find(|&e| {
            let edge = self.raw_edge(e).expect("live incident edge");
            (edge.start == a && edge.end == b) || (edge.start == b && edge.end == a)
        })
    }

    /// The faces around the vertex: those that use an edge incident to it
    /// (§4.4 `faces`), in first-seen order.
    #[must_use]
    pub fn vertex_faces(&self, vertex: CageVertexId) -> Vec<CageFaceId> {
        let Some(v) = self.vertex(vertex) else {
            return Vec::new();
        };
        let mut faces = Vec::new();
        for &edge in &v.edges {
            for &face in &self.raw_edge(edge).expect("live").faces {
                let id = CageFaceId::new(self.uid, face);
                if !faces.contains(&id) {
                    faces.push(id);
                }
            }
        }
        faces
    }

    pub(crate) fn raw_vertex_faces(&self, vertex: u32) -> Vec<u32> {
        self.vertex_faces(CageVertexId::new(self.uid, vertex))
            .into_iter()
            .map(|f| f.index)
            .collect()
    }

    /// The vertices joined to the vertex by an edge.
    pub(crate) fn raw_neighbours(&self, vertex: u32) -> Vec<u32> {
        self.raw_vertex(vertex)
            .map(|v| {
                v.edges
                    .iter()
                    .map(|&e| self.raw_edge(e).expect("live").other(vertex))
                    .collect()
            })
            .unwrap_or_default()
    }

    /// Whether the face walks its loop from `a` straight to `b`.
    pub(crate) fn face_walks(&self, face: u32, a: u32, b: u32) -> bool {
        let f = self.raw_face(face).expect("live face");
        let n = f.vertices.len();
        (0..n).any(|i| f.vertices[i] == a && f.vertices[(i + 1) % n] == b)
    }

    /// True for collapsed geometry, such as a pole or cone apex (§4.3): the
    /// two endpoints coincide within the kernel absolute resolution.
    #[must_use]
    pub fn is_degenerate(&self, edge: CageEdgeId) -> bool {
        self.edge(edge).is_some_and(|e| {
            self.position_of(e.start)
                .distance_to(self.position_of(e.end))
                <= kernel::resabs()
        })
    }

    /// The centroid of a face's loop vertices.
    pub(crate) fn face_centroid(&self, face: u32) -> Point3 {
        let f = self.raw_face(face).expect("live face");
        centroid(f.vertices.iter().map(|&v| self.position_of(v)))
    }

    /// The midpoint of an edge.
    pub(crate) fn edge_midpoint(&self, edge: u32) -> Point3 {
        let e = self.raw_edge(edge).expect("live edge");
        self.position_of(e.start).midpoint(self.position_of(e.end))
    }

    // ------------------------------------------------------------------
    // Geometry (shared vertex/grip state, §4.4/§4.5)
    // ------------------------------------------------------------------

    /// Moves a vertex: its position grip follows, and its tangency handles
    /// translate with it.
    pub(crate) fn set_vertex_position(&mut self, vertex: u32, position: Point3) {
        let delta = position - self.position_of(vertex);
        let grips = self.raw_vertex(vertex).expect("live").grips.clone();
        self.vertex_mut(vertex).position = position;
        for (i, grip) in grips.into_iter().enumerate() {
            let g = self.grip_mut(grip);
            if i == 0 {
                g.position = position;
            } else {
                g.position += delta;
            }
        }
    }

    /// Moves a grip. A position grip moves its vertex (and the vertex's
    /// tangency handles); a tangency handle moves alone.
    pub(crate) fn set_grip_position(&mut self, grip: u32, position: Point3) {
        let g = self.raw_grip(grip).expect("live grip");
        if g.is_tangency {
            self.grip_mut(grip).position = position;
        } else {
            let vertex = g.vertex;
            self.set_vertex_position(vertex, position);
        }
    }

    /// Sets one control point outright, its weight included: a position
    /// grip moves its vertex but not the vertex's other grips.
    pub(crate) fn place_grip(&mut self, grip: u32, position: Point3, weight: f64) {
        let (vertex, is_tangency) = {
            let g = self.raw_grip(grip).expect("live grip");
            (g.vertex, g.is_tangency)
        };
        if !is_tangency {
            self.vertex_mut(vertex).position = position;
        }
        let g = self.grip_mut(grip);
        g.position = position;
        g.weight = weight;
    }

    pub(crate) fn set_grip_linked(&mut self, grip: u32, value: bool) {
        self.grip_mut(grip).is_linked = value;
    }

    /// Sets the crease flag of an edge. The first crease edit gives the cage
    /// its crease records.
    pub(crate) fn set_edge_creased(&mut self, edge: u32, value: bool) {
        self.crease_records = true;
        self.edge_mut(edge).is_creased = value;
    }

    /// Sets the crease mark of a vertex (a sharp vertex). The first crease
    /// edit gives the cage its crease records.
    pub(crate) fn set_vertex_sharp(&mut self, vertex: u32, value: bool) {
        self.crease_records = true;
        self.vertex_mut(vertex).is_sharp = value;
    }

    pub(crate) fn set_edge_immobilized(&mut self, edge: u32, value: bool) {
        self.edge_mut(edge).is_immobilized = value;
    }

    pub(crate) fn set_vertex_immobilized(&mut self, vertex: u32, value: bool) {
        self.vertex_mut(vertex).is_immobilized = value;
    }

    pub(crate) fn set_face_immobilized(&mut self, face: u32, value: bool) {
        self.face_mut(face).is_immobilized = value;
    }

    /// Applies a matrix to every cage vertex and grip position (§4.7: each
    /// affected cage vertex is mapped as a point).
    pub(crate) fn transform_all(&mut self, matrix: &Matrix4) {
        for vertex in self.vertices.iter_mut().flatten() {
            vertex.position = matrix.transform_point(vertex.position);
        }
        for grip in self.grips.iter_mut().flatten() {
            grip.position = matrix.transform_point(grip.position);
        }
        if let Some(radial) = self.radial.as_mut() {
            radial.transform(matrix);
        }
        for mirror in &mut self.mirrors {
            mirror.transform(matrix);
        }
    }

    /// Whether every vertex and grip position is finite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.vertices().all(|v| is_finite_point(v.position))
            && self.grips().all(|g| is_finite_point(g.position))
    }

    // ------------------------------------------------------------------
    // Topology edits (callers validate first)
    // ------------------------------------------------------------------

    /// Splits an edge at the fraction `t` (from its start) and returns the
    /// new vertex and the new edge. The original edge keeps its id and now
    /// runs from its start to the new vertex; the new edge runs from the new
    /// vertex to the old end. Every face that uses the edge gets the vertex
    /// in its loop. The crease and immobilized flags carry over, and the knot
    /// interval divides in proportion. The original edge keeps both of its
    /// links (its second link now leaves the new vertex); the new edge gets
    /// two new links.
    pub(crate) fn split_edge(&mut self, edge: u32, t: f64) -> (u32, u32) {
        let (start, end, creased, immobilized, interval, faces, end_condition) = {
            let e = self.raw_edge(edge).expect("live edge");
            (
                e.start,
                e.end,
                e.is_creased,
                e.is_immobilized,
                e.knot_interval,
                e.faces.clone(),
                e.end_condition,
            )
        };
        let a = self.position_of(start);
        let b = self.position_of(end);
        let position = a + (b - a) * t;
        let middle = self.push_vertex(position);
        // The original edge now ends at the new vertex.
        {
            let e = self.edge_mut(edge);
            e.end = middle;
            e.knot_interval = interval * t;
        }
        self.vertex_mut(end).edges.retain(|&x| x != edge);
        self.vertex_mut(middle).edges.push(edge);
        let tail = self.push_edge(middle, end);
        {
            let e = self.edge_mut(tail);
            e.is_creased = creased;
            e.is_immobilized = immobilized;
            e.knot_interval = interval * (1.0 - t);
            e.end_condition = end_condition;
        }
        // The new edge's first link starts at the new vertex and orients it;
        // the twin link now starts at the new vertex, so an end vertex it
        // oriented takes the new edge's twin link instead.
        let [_, twin] = self.raw_edge(edge).expect("live edge").links;
        let [tail_link, tail_twin] = self.raw_edge(tail).expect("live edge").links;
        if self.raw_vertex(end).expect("live vertex").orientation == Some(twin) {
            self.vertex_mut(end).orientation = Some(tail_twin);
        }
        // The new vertex faces north unless the edge was a loop.
        let direction = if start == end {
            VertexDirection::Invalid
        } else {
            VertexDirection::North
        };
        self.set_orientation(middle, Some(tail_link), direction);
        for face in faces {
            let f = self.face_mut(face);
            let n = f.vertices.len();
            let position = f
                .edges
                .iter()
                .position(|&x| x == edge)
                .expect("the face uses the edge");
            let forward = f.vertices[position] == start && f.vertices[(position + 1) % n] == end;
            // Edge `position` joins loop vertex `position` to `position + 1`.
            if forward {
                // ... start, [edge] end ...  →  start, [edge] middle, [tail] end
                f.vertices.insert(position + 1, middle);
                f.edges.insert(position + 1, tail);
            } else {
                // ... end, [edge] start ...  →  end, [tail] middle, [edge] start
                f.vertices.insert(position + 1, middle);
                f.edges[position] = tail;
                f.edges.insert(position + 1, edge);
            }
            self.edge_mut(tail).faces.push(face);
        }
        (middle, tail)
    }

    /// Splits a face along a new edge between two of its loop vertices that
    /// are not neighbours in the loop, the kernel's way. Positions are
    /// counted from the face's origin (its first loop vertex); the two
    /// corners are swapped when the first is at position 0 or the second
    /// comes before it, so the leading corner `c1` comes after the origin and
    /// before `c2`. The new edge runs `c1 → c2`; the face keeps its origin and
    /// the part from `c2` round to `c1`, closed by the new edge; the new face
    /// starts at `c1` and takes the part from `c1` to `c2`, closed by the new
    /// edge back to `c1`. The new face copies the old face's flags. Returns
    /// the new edge and the new face.
    pub(crate) fn split_face(&mut self, face: u32, a: u32, b: u32) -> (u32, u32) {
        let (vertices, edges, t_junctions, immobilized, flags) = {
            let f = self.raw_face(face).expect("live face");
            (
                f.vertices.clone(),
                f.edges.clone(),
                f.t_junctions.clone(),
                f.is_immobilized,
                f.flags,
            )
        };
        let pa = vertices.iter().position(|&v| v == a).expect("a in loop");
        let pb = vertices.iter().position(|&v| v == b).expect("b in loop");
        let (p1, p2) = if pa == 0 || pb < pa {
            (pb, pa)
        } else {
            (pa, pb)
        };
        let (c1, c2) = (vertices[p1], vertices[p2]);
        let new_edge = self.push_edge(c1, c2);
        // The run from position `from` forward to `to` (wrapping): its
        // vertices, both ends included, and the loop edges between them.
        let n = vertices.len();
        let run = |from: usize, to: usize| -> (Vec<u32>, Vec<u32>) {
            let mut vs = vec![vertices[from]];
            let mut es = Vec::new();
            let mut i = from;
            while i != to {
                es.push(edges[i]);
                i = (i + 1) % n;
                vs.push(vertices[i]);
            }
            (vs, es)
        };
        // The face: c2 round to c1, then the new edge c1 → c2, rotated to
        // start at the old origin vertex.
        let (mut kept_vertices, mut kept_edges) = run(p2, p1);
        kept_edges.push(new_edge);
        if let Some(shift) = kept_vertices.iter().position(|&v| v == vertices[0]) {
            kept_vertices.rotate_left(shift);
            kept_edges.rotate_left(shift);
        }
        // The new face: c1 round to c2, then the new edge back to c1.
        let (new_vertices, mut new_edges) = run(p1, p2);
        new_edges.push(new_edge);
        let new_face = self.faces.len() as u32;
        let record = self.records.faces.take();
        for &edge in &new_edges[..new_edges.len() - 1] {
            let e = self.edge_mut(edge);
            for slot in &mut e.faces {
                if *slot == face {
                    *slot = new_face;
                }
            }
        }
        self.edge_mut(new_edge).faces.push(face);
        self.edge_mut(new_edge).faces.push(new_face);
        let inside = |list: &[u32], v: &u32| list.contains(v) && *v != c1 && *v != c2;
        let kept_t: Vec<u32> = t_junctions
            .iter()
            .copied()
            .filter(|v| inside(&kept_vertices, v))
            .collect();
        let new_t: Vec<u32> = t_junctions
            .iter()
            .copied()
            .filter(|v| inside(&new_vertices, v))
            .collect();
        {
            let f = self.face_mut(face);
            f.vertices = kept_vertices;
            f.edges = kept_edges;
            f.t_junctions = kept_t;
        }
        self.faces.push(Some(CageFace {
            id: CageFaceId::new(self.uid, new_face),
            record,
            vertices: new_vertices,
            edges: new_edges,
            t_junctions: new_t,
            is_immobilized: immobilized,
            flags,
        }));
        (new_edge, new_face)
    }

    /// Joins two vertices of a face by a new edge the way edge insertion
    /// does: the face splits as in [`Self::split_face`], but the new edge
    /// starts at the second corner `c2`, on the new face's side, and the new
    /// face starts with it. The links keep their numbers. Returns the new
    /// edge and the new face.
    pub(crate) fn connect(&mut self, face: u32, a: u32, b: u32) -> (u32, u32) {
        let (edge, new_face) = self.split_face(face, a, b);
        let start = {
            let e = self.edge_mut(edge);
            std::mem::swap(&mut e.start, &mut e.end);
            e.links.swap(0, 1);
            e.start
        };
        let f = self.face_mut(new_face);
        if let Some(shift) = f.vertices.iter().position(|&v| v == start) {
            f.vertices.rotate_left(shift);
            f.edges.rotate_left(shift);
        }
        (edge, new_face)
    }

    /// Appends another cage's entities after this cage's tables: every slot
    /// and every record number of `other` is shifted by the size of this
    /// cage's table of that kind, and free slots stay free. The other
    /// cage's symmetry records are not carried over.
    pub(crate) fn append(&mut self, other: &Cage) {
        let (vo, eo, fo, go) = (
            self.vertices.len() as u32,
            self.edges.len() as u32,
            self.faces.len() as u32,
            self.grips.len() as u32,
        );
        let (rv, re, rf, rl, rg) = (
            self.records.vertices.len(),
            self.records.edges.len(),
            self.records.faces.len(),
            self.records.links.len(),
            self.records.grips.len(),
        );
        let uid = self.uid;
        for grip in &other.grips {
            self.grips.push(grip.as_ref().map(|g| {
                self.records.grips.claim(g.record + rg);
                CageGrip {
                    id: CageGripId::new(uid, g.id.index + go),
                    record: g.record + rg,
                    vertex: g.vertex + vo,
                    ..g.clone()
                }
            }));
        }
        for vertex in &other.vertices {
            self.vertices.push(vertex.as_ref().map(|v| {
                self.records.vertices.claim(v.record + rv);
                CageVertex {
                    id: CageVertexId::new(uid, v.id.index + vo),
                    record: v.record + rv,
                    grips: v.grips.iter().map(|g| g + go).collect(),
                    edges: v.edges.iter().map(|e| e + eo).collect(),
                    orientation: v.orientation.map(|l| l + rl),
                    ..v.clone()
                }
            }));
        }
        for edge in &other.edges {
            self.edges.push(edge.as_ref().map(|e| {
                self.records.edges.claim(e.record + re);
                self.records.links.claim(e.links[0] + rl);
                self.records.links.claim(e.links[1] + rl);
                CageEdge {
                    id: CageEdgeId::new(uid, e.id.index + eo),
                    record: e.record + re,
                    start: e.start + vo,
                    end: e.end + vo,
                    links: [e.links[0] + rl, e.links[1] + rl],
                    faces: e.faces.iter().map(|f| f + fo).collect(),
                    ..e.clone()
                }
            }));
        }
        for face in &other.faces {
            self.faces.push(face.as_ref().map(|f| {
                self.records.faces.claim(f.record + rf);
                CageFace {
                    id: CageFaceId::new(uid, f.id.index + fo),
                    record: f.record + rf,
                    vertices: f.vertices.iter().map(|v| v + vo).collect(),
                    edges: f.edges.iter().map(|e| e + eo).collect(),
                    t_junctions: f.t_junctions.iter().map(|v| v + vo).collect(),
                    ..f.clone()
                }
            }));
        }
        self.records
            .vertices
            .claim_len(rv + other.records.vertices.len());
        self.records.edges.claim_len(re + other.records.edges.len());
        self.records.faces.claim_len(rf + other.records.faces.len());
        self.records.links.claim_len(rl + other.records.links.len());
        self.records.grips.claim_len(rg + other.records.grips.len());
        self.crease_records |= other.crease_records;
    }

    /// Removes a face, leaving its edges and vertices in place.
    pub(crate) fn remove_face(&mut self, face: u32) {
        let edges = self.raw_face(face).expect("live face").edges.clone();
        for edge in edges {
            self.edge_mut(edge).faces.retain(|&f| f != face);
        }
        let record = self.raw_face(face).expect("live face").record;
        self.records.faces.release(record);
        if let Some(radial) = self.radial.as_mut() {
            Radial::forget(&mut radial.faces, face);
            radial.isolate.retain(|&f| f != face);
        }
        for mirror in &mut self.mirrors {
            Mirror::forget(&mut mirror.faces, face);
            mirror.isolate.retain(|&f| f != face);
        }
        self.faces[face as usize] = None;
    }

    /// Removes an edge that borders no face, detaching it from its vertices.
    pub(crate) fn remove_edge(&mut self, edge: u32) {
        let (start, end, record, links) = {
            let e = self.raw_edge(edge).expect("live edge");
            debug_assert!(e.faces.is_empty(), "only a faceless edge is removed");
            (e.start, e.end, e.record, e.links)
        };
        self.records.edges.release(record);
        self.records.links.release(links[0]);
        self.records.links.release(links[1]);
        if let Some(radial) = self.radial.as_mut() {
            Radial::forget(&mut radial.edges, edge);
        }
        for mirror in &mut self.mirrors {
            Mirror::forget(&mut mirror.edges, edge);
        }
        self.vertex_mut(start).edges.retain(|&x| x != edge);
        self.vertex_mut(end).edges.retain(|&x| x != edge);
        self.edges[edge as usize] = None;
    }

    /// Removes a vertex no edge uses, with its grips; their record numbers
    /// become free.
    pub(crate) fn remove_vertex(&mut self, vertex: u32) {
        let (record, grips) = {
            let v = self.raw_vertex(vertex).expect("live vertex");
            debug_assert!(v.edges.is_empty(), "only an unattached vertex is removed");
            (v.record, v.grips.clone())
        };
        self.records.vertices.release(record);
        for grip in grips {
            let g = self.raw_grip(grip).expect("live grip").record;
            self.records.grips.release(g);
            self.grips[grip as usize] = None;
        }
        if let Some(radial) = self.radial.as_mut() {
            Radial::forget(&mut radial.vertices, vertex);
        }
        for mirror in &mut self.mirrors {
            Mirror::forget(&mut mirror.vertices, vertex);
        }
        self.vertices[vertex as usize] = None;
    }

    /// Replaces the T-junction marks of a face (each must be a loop vertex).
    pub(crate) fn set_t_junctions(&mut self, face: u32, t_junctions: Vec<u32>) {
        let f = self.face_mut(face);
        debug_assert!(t_junctions.iter().all(|v| f.vertices.contains(v)));
        f.t_junctions = t_junctions;
    }

    /// Marks a loop vertex of a face as a T-junction of that face.
    pub(crate) fn mark_t_junction(&mut self, face: u32, vertex: u32) {
        let f = self.face_mut(face);
        if f.vertices.contains(&vertex) && !f.t_junctions.contains(&vertex) {
            f.t_junctions.push(vertex);
        }
    }

    // ------------------------------------------------------------------
    // Selections
    // ------------------------------------------------------------------

    /// Whether the selected edges form a single closed loop: every vertex on
    /// the selection has exactly two selected edges and the selection is
    /// connected. Repeated ids count once; an id that does not resolve on
    /// this cage fails the test.
    #[must_use]
    pub fn edges_form_single_loop(&self, selected: &[CageEdgeId]) -> bool {
        let Some(edges) = self.resolve_edge_set(selected) else {
            return false;
        };
        let incidence = self.selection_incidence(&edges);
        if incidence.values().any(|list| list.len() != 2) {
            return false;
        }
        self.selection_is_connected(&edges, &incidence)
    }

    /// Whether the selected edges lie on one simple chain: connected, and no
    /// vertex has more than two selected edges (an open path or a closed
    /// loop). Repeated ids count once.
    #[must_use]
    pub fn edges_form_single_chain(&self, selected: &[CageEdgeId]) -> bool {
        let Some(edges) = self.resolve_edge_set(selected) else {
            return false;
        };
        let incidence = self.selection_incidence(&edges);
        if incidence.values().any(|list| list.len() > 2) {
            return false;
        }
        self.selection_is_connected(&edges, &incidence)
    }

    /// The selected edges as a deduplicated list of raw indices, or `None`
    /// when the selection is empty or an id does not resolve here.
    fn resolve_edge_set(&self, selected: &[CageEdgeId]) -> Option<Vec<u32>> {
        if selected.is_empty() {
            return None;
        }
        let mut seen = HashSet::new();
        let mut edges = Vec::new();
        for id in selected {
            self.edge(*id)?;
            if seen.insert(id.index) {
                edges.push(id.index);
            }
        }
        Some(edges)
    }

    /// The selected edges at each vertex of the selection (built once).
    fn selection_incidence(&self, edges: &[u32]) -> HashMap<u32, Vec<u32>> {
        let mut incidence: HashMap<u32, Vec<u32>> = HashMap::new();
        for &edge in edges {
            let e = self.raw_edge(edge).expect("resolved");
            incidence.entry(e.start).or_default().push(edge);
            incidence.entry(e.end).or_default().push(edge);
        }
        incidence
    }

    /// Whether the selected edges form one connected component, walking the
    /// incidence lists; visited edges are tracked by edge index.
    fn selection_is_connected(&self, edges: &[u32], incidence: &HashMap<u32, Vec<u32>>) -> bool {
        let mut visited: HashSet<u32> = HashSet::new();
        let mut frontier = vec![edges[0]];
        visited.insert(edges[0]);
        while let Some(current) = frontier.pop() {
            let e = self.raw_edge(current).expect("resolved");
            for vertex in [e.start, e.end] {
                for &other in &incidence[&vertex] {
                    if visited.insert(other) {
                        frontier.push(other);
                    }
                }
            }
        }
        visited.len() == edges.len()
    }

    // ------------------------------------------------------------------
    // Bounding box (§4.1)
    // ------------------------------------------------------------------

    /// The cage bounding box: the axis-aligned box of every cage vertex
    /// position (§4.1 `boundingBox` bounds the control frame, not the limit
    /// surface). `None` for a cage without vertices — a missing frame is the
    /// kernel's internal failure (§4.1: code 2), which the body layer maps.
    #[must_use]
    pub fn bounding_box(&self) -> Option<CageBox> {
        let mut points = self.vertices().map(|v| v.position);
        let first = points.next()?;
        let mut b = CageBox {
            min: first,
            max: first,
        };
        for p in points {
            b.include(p);
        }
        Some(b)
    }
}

/// The raw face record a TSM description restores.
#[derive(Clone, Debug)]
pub(crate) struct RawFace {
    pub vertices: Vec<u32>,
    pub edges: Vec<u32>,
    pub t_junctions: Vec<u32>,
    pub is_immobilized: bool,
    pub flags: i32,
}

/// The raw edge record a TSM description restores.
#[derive(Clone, Debug)]
pub(crate) struct RawEdge {
    pub start: u32,
    pub end: u32,
    pub links: [u32; 2],
    pub is_creased: bool,
    pub is_immobilized: bool,
    pub knot_interval: f64,
    pub end_condition: Option<f64>,
}

/// The raw vertex record a TSM description restores.
#[derive(Clone, Debug)]
pub(crate) struct RawVertex {
    pub position: Point3,
    pub grips: Vec<u32>,
    pub grip_rows: [u32; 4],
    pub is_immobilized: bool,
    pub direction: VertexDirection,
    pub orientation: Option<u32>,
    pub is_sharp: bool,
    pub poke_points: Vec<i32>,
}

/// The raw grip record a TSM description restores.
#[derive(Clone, Debug)]
pub(crate) struct RawGrip {
    pub vertex: u32,
    pub position: Point3,
    pub is_tangency: bool,
    pub is_linked: bool,
    pub is_frozen: bool,
    pub weight: f64,
}

/// The centroid of a set of points (the origin for an empty set).
pub(crate) fn centroid(points: impl Iterator<Item = Point3>) -> Point3 {
    let mut sum = Vector3::ZERO;
    let mut count = 0usize;
    for p in points {
        sum += p.as_vector();
        count += 1;
    }
    if count == 0 {
        Point3::ORIGIN
    } else {
        (sum / count as f64).as_point()
    }
}

/// The axis-aligned bounding box of a cage (§4.1): the min and max corners.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CageBox {
    min: Point3,
    max: Point3,
}

impl CageBox {
    /// The minimum corner.
    #[must_use]
    pub const fn min(&self) -> Point3 {
        self.min
    }

    /// The maximum corner.
    #[must_use]
    pub const fn max(&self) -> Point3 {
        self.max
    }

    /// The box of a set of points, or `None` for an empty set.
    pub(crate) fn of_points(points: impl IntoIterator<Item = Point3>) -> Option<Self> {
        let mut points = points.into_iter();
        let first = points.next()?;
        let mut b = Self {
            min: first,
            max: first,
        };
        for p in points {
            b.include(p);
        }
        Some(b)
    }

    fn include(&mut self, p: Point3) {
        self.min.x = self.min.x.min(p.x);
        self.min.y = self.min.y.min(p.y);
        self.min.z = self.min.z.min(p.z);
        self.max.x = self.max.x.max(p.x);
        self.max.y = self.max.y.max(p.y);
        self.max.z = self.max.z.max(p.z);
    }

    /// Whether both corners are finite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        is_finite_point(self.min) && is_finite_point(self.max)
    }

    /// The eight corners of the box, in a deterministic order. The proxy
    /// `boundingBox` maps all eight through the proxy transform and returns the
    /// axis-aligned box of the eight results (§4.1).
    #[must_use]
    pub fn corners(&self) -> [Point3; 8] {
        let (a, b) = (self.min, self.max);
        [
            Point3::new(a.x, a.y, a.z),
            Point3::new(b.x, a.y, a.z),
            Point3::new(a.x, b.y, a.z),
            Point3::new(a.x, a.y, b.z),
            Point3::new(b.x, b.y, a.z),
            Point3::new(b.x, a.y, b.z),
            Point3::new(a.x, b.y, b.z),
            Point3::new(b.x, b.y, b.z),
        ]
    }

    /// The axis-aligned box containing the eight transformed corners.
    #[must_use]
    pub fn transformed(&self, matrix: &Matrix4) -> Self {
        let corners = self.corners();
        let first = matrix.transform_point(corners[0]);
        let mut b = Self {
            min: first,
            max: first,
        };
        for corner in &corners[1..] {
            b.include(matrix.transform_point(*corner));
        }
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    fn unit_quad(cage: &mut Cage) -> (Vec<CageVertexId>, CageFaceId) {
        let v: Vec<CageVertexId> = [
            p(0.0, 0.0, 0.0),
            p(1.0, 0.0, 0.0),
            p(1.0, 1.0, 0.0),
            p(0.0, 1.0, 0.0),
        ]
        .into_iter()
        .map(|q| cage.add_vertex(q).expect("finite"))
        .collect();
        let f = cage.add_face(&v).expect("face");
        (v, f)
    }

    #[test]
    fn vertex_gets_its_position_grip() {
        let mut cage = Cage::new();
        let v = cage.add_vertex(p(1.0, 2.0, 3.0)).expect("finite");
        // §4.4: the position grip comes first; no tangency handles yet.
        let grips = cage.vertex(v).unwrap().grips();
        assert_eq!(grips.len(), 1);
        let grip = cage.grip(grips[0]).unwrap();
        assert!(!grip.is_tangency());
        assert_eq!(grip.position(), p(1.0, 2.0, 3.0));
        assert_eq!(grip.vertex(), v);
    }

    #[test]
    fn position_grip_and_vertex_share_one_position() {
        let mut cage = Cage::new();
        let v = cage.add_vertex(p(0.0, 0.0, 0.0)).expect("finite");
        let t = cage
            .add_tangency_grip(v, crate::tsm::VertexDirection::East, p(0.5, 0.0, 0.0))
            .expect("grip");
        let position_grip = cage.vertex(v).unwrap().grips()[0];
        // Moving the position grip moves the vertex and its handle.
        cage.set_grip_position(position_grip.index(), p(1.0, 1.0, 0.0));
        assert_eq!(cage.vertex(v).unwrap().position(), p(1.0, 1.0, 0.0));
        assert_eq!(cage.grip(t).unwrap().position(), p(1.5, 1.0, 0.0));
        // Moving the vertex moves the position grip.
        cage.set_vertex_position(v.index(), p(2.0, 0.0, 0.0));
        assert_eq!(
            cage.grip(position_grip).unwrap().position(),
            p(2.0, 0.0, 0.0)
        );
        // A tangency handle moves alone.
        cage.set_grip_position(t.index(), p(9.0, 9.0, 9.0));
        assert_eq!(cage.vertex(v).unwrap().position(), p(2.0, 0.0, 0.0));
        let b = cage.bounding_box().unwrap();
        assert_eq!(b.max(), p(2.0, 0.0, 0.0));
    }

    #[test]
    fn coincident_endpoints_make_a_degenerate_edge() {
        // §4.3: isDegenerate is true for collapsed geometry.
        let mut cage = Cage::new();
        let a = cage.add_vertex(Point3::ORIGIN).unwrap();
        let b = cage.add_vertex(Point3::ORIGIN).unwrap();
        let e = cage.add_edge(a, b).unwrap();
        assert!(cage.is_degenerate(e));
        let c = cage.add_vertex(p(1.0, 0.0, 0.0)).unwrap();
        let e2 = cage.add_edge(a, c).unwrap();
        assert!(!cage.is_degenerate(e2));
    }

    #[test]
    fn face_registers_itself_on_its_edges() {
        let mut cage = Cage::new();
        let (v, f) = unit_quad(&mut cage);
        assert_eq!(cage.face(f).unwrap().side_count(), 4);
        let edges = cage.face(f).unwrap().edges();
        // §4.3: a boundary edge has one face.
        assert_eq!(cage.edge(edges[0]).unwrap().faces(), vec![f]);
        assert_eq!(cage.edge(edges[0]).unwrap().start(), v[0]);
        assert_eq!(cage.edge(edges[0]).unwrap().end(), v[1]);
        // A second face sharing an edge reuses it.
        let e = cage.add_vertex(p(0.5, -1.0, 0.0)).unwrap();
        let g = cage.add_face(&[v[1], v[0], e]).expect("face");
        assert_eq!(cage.edge(edges[0]).unwrap().faces(), vec![f, g]);
        assert_eq!(cage.edge_count(), 6);
    }

    #[test]
    fn builders_refuse_dangling_topology_before_writing() {
        let mut cage = Cage::new();
        let (v, _) = unit_quad(&mut cage);
        let counts = cage.slot_counts();
        let mut other = Cage::new();
        let foreign = other.add_vertex(Point3::ORIGIN).unwrap();
        // A tangency grip on a vertex of another cage: refused, table unchanged.
        assert!(
            cage.add_tangency_grip(foreign, crate::tsm::VertexDirection::East, Point3::ORIGIN)
                .is_err()
        );
        assert_eq!(cage.slot_counts(), counts);
        // A non-finite grip position.
        assert!(
            cage.add_tangency_grip(
                v[0],
                crate::tsm::VertexDirection::East,
                p(f64::NAN, 0.0, 0.0)
            )
            .is_err()
        );
        // Edges: foreign endpoint, equal endpoints, duplicate edge.
        assert!(cage.add_edge(v[0], foreign).is_err());
        assert!(cage.add_edge(v[0], v[0]).is_err());
        assert!(cage.add_edge(v[0], v[1]).is_err());
        // Faces: too few corners, a repeated corner, a foreign corner, and a
        // side that would give an edge a third face.
        assert!(cage.add_face(&[v[0], v[1]]).is_err());
        assert!(cage.add_face(&[v[0], v[1], v[0]]).is_err());
        assert!(cage.add_face(&[v[0], v[1], foreign]).is_err());
        let x = cage.add_vertex(p(0.5, -1.0, 0.0)).unwrap();
        let counts = cage.slot_counts();
        cage.add_face(&[v[1], v[0], x])
            .expect("second face on the edge");
        let after_second = cage.slot_counts();
        assert_ne!(after_second, counts);
        let y = cage.add_vertex(p(0.5, -2.0, 0.0)).unwrap();
        let before = cage.slot_counts();
        assert!(cage.add_face(&[v[0], v[1], y]).is_err());
        assert_eq!(cage.slot_counts(), before);
        // A non-finite vertex.
        assert!(cage.add_vertex(p(f64::INFINITY, 0.0, 0.0)).is_err());
        assert_eq!(cage.slot_counts(), before);
    }

    #[test]
    fn ids_are_scoped_to_their_cage() {
        let mut a = Cage::new();
        let mut b = Cage::new();
        let (_, fa) = unit_quad(&mut a);
        let (_, fb) = unit_quad(&mut b);
        // Both are slot 0, but each only resolves on its own cage.
        assert_eq!(fa.index(), fb.index());
        assert!(a.face(fa).is_some());
        assert!(a.face(fb).is_none());
        assert!(b.face(fa).is_none());
        // A clone has a fresh identity; a snapshot keeps it.
        let copy = a.clone();
        assert!(copy.face(fa).is_none());
        assert_eq!(copy, a);
        let snap = a.snapshot();
        assert!(snap.face(fa).is_some());
    }

    #[test]
    fn transform_moves_vertices_and_grips() {
        // §4.7: each cage vertex is mapped as a point.
        let mut cage = Cage::new();
        let v = cage.add_vertex(p(1.0, 0.0, 0.0)).unwrap();
        let m = Matrix4::from_translation(Vector3::new(0.0, 2.0, 0.0));
        cage.transform_all(&m);
        assert_eq!(cage.vertex(v).unwrap().position(), p(1.0, 2.0, 0.0));
        let grip_id = cage.vertex(v).unwrap().grips()[0];
        assert_eq!(cage.grip(grip_id).unwrap().position(), p(1.0, 2.0, 0.0));
    }

    #[test]
    fn split_edge_updates_every_face_loop() {
        let mut cage = Cage::new();
        let (v, f) = unit_quad(&mut cage);
        let x = cage.add_vertex(p(0.5, -1.0, 0.0)).unwrap();
        let g = cage.add_face(&[v[1], v[0], x]).unwrap();
        let shared = cage.find_edge(v[0].index(), v[1].index()).unwrap();
        let (middle, tail) = cage.split_edge(shared, 0.25);
        assert_eq!(cage.position_of(middle), p(0.25, 0.0, 0.0));
        // The quad walks v0 → middle → v1; the triangle walks v1 → middle → v0.
        assert!(cage.face_walks(f.index(), v[0].index(), middle));
        assert!(cage.face_walks(f.index(), middle, v[1].index()));
        assert!(cage.face_walks(g.index(), v[1].index(), middle));
        assert!(cage.face_walks(g.index(), middle, v[0].index()));
        assert_eq!(cage.raw_edge(shared).unwrap().knot_interval(), 0.25);
        assert_eq!(cage.raw_edge(tail).unwrap().knot_interval(), 0.75);
        assert_eq!(cage.raw_edge(tail).unwrap().faces.len(), 2);
        for face in [f, g] {
            let fc = cage.face(face).unwrap();
            let n = fc.raw_vertices().len();
            for i in 0..n {
                let e = cage.raw_edge(fc.raw_edges()[i]).unwrap();
                let (a, b) = (fc.raw_vertices()[i], fc.raw_vertices()[(i + 1) % n]);
                assert!((e.start == a && e.end == b) || (e.start == b && e.end == a));
            }
        }
    }

    #[test]
    fn split_face_divides_the_loop() {
        let mut cage = Cage::new();
        let (v, f) = unit_quad(&mut cage);
        let (edge, g) = cage.split_face(f.index(), v[0].index(), v[2].index());
        assert_eq!(cage.face_count(), 2);
        assert_eq!(cage.raw_face(f.index()).unwrap().raw_vertices().len(), 3);
        assert_eq!(cage.raw_face(g).unwrap().raw_vertices().len(), 3);
        assert_eq!(cage.raw_edge(edge).unwrap().faces.len(), 2);
    }

    #[test]
    fn bounding_box_bounds_the_cage() {
        let mut cage = Cage::new();
        assert!(cage.bounding_box().is_none());
        cage.add_vertex(p(-1.0, 0.0, 2.0)).unwrap();
        cage.add_vertex(p(3.0, -4.0, 0.5)).unwrap();
        let b = cage.bounding_box().unwrap();
        assert_eq!(b.min(), p(-1.0, -4.0, 0.5));
        assert_eq!(b.max(), p(3.0, 0.0, 2.0));
    }

    #[test]
    fn transformed_box_is_the_container_of_the_eight_corners() {
        // §4.1: a rotated occurrence gets a box that contains the whole
        // transformed cage box.
        let b = CageBox {
            min: p(0.0, 0.0, 0.0),
            max: p(1.0, 2.0, 3.0),
        };
        let rotated = Matrix4::rotation_about_unit_axis(std::f64::consts::FRAC_PI_4, Vector3::X);
        let t = b.transformed(&rotated);
        for corner in b.corners() {
            let q = rotated.transform_point(corner);
            assert!(t.min().x <= q.x + 1e-12 && q.x <= t.max().x + 1e-12);
            assert!(t.min().y <= q.y + 1e-12 && q.y <= t.max().y + 1e-12);
            assert!(t.min().z <= q.z + 1e-12 && q.z <= t.max().z + 1e-12);
        }
    }

    /// Four vertices on a square and the four sides as edges, with `extra`
    /// unrelated edges added first so the side ids are sparse.
    fn square_with_sparse_edges(extra: usize) -> (Cage, Vec<CageEdgeId>) {
        let mut cage = Cage::new();
        let mut spare = Vec::new();
        for i in 0..=extra {
            spare.push(cage.add_vertex(p(10.0 + i as f64, 0.0, 0.0)).unwrap());
        }
        for i in 0..extra {
            cage.add_edge(spare[i], spare[i + 1]).unwrap();
        }
        let v: Vec<CageVertexId> = (0..4)
            .map(|i| cage.add_vertex(p(i as f64, 0.0, 0.0)).unwrap())
            .collect();
        let sides = (0..4)
            .map(|i| cage.add_edge(v[i], v[(i + 1) % 4]).unwrap())
            .collect();
        (cage, sides)
    }

    #[test]
    fn single_loop_detection() {
        let (cage, edges) = square_with_sparse_edges(0);
        assert!(cage.edges_form_single_loop(&edges));
        // An open chain is not a single loop.
        assert!(!cage.edges_form_single_loop(&edges[..3]));
        // One edge alone is not a loop.
        assert!(!cage.edges_form_single_loop(&edges[..1]));
        // Empty selection: not a loop.
        assert!(!cage.edges_form_single_loop(&[]));
    }

    #[test]
    fn single_loop_detection_with_sparse_and_shuffled_ids() {
        // Five unrelated edges first: the square's sides are edges 5–8, past
        // the selection length. The test must not index by edge id.
        let (cage, edges) = square_with_sparse_edges(5);
        assert_eq!(
            edges.iter().map(|e| e.index()).collect::<Vec<_>>(),
            vec![5, 6, 7, 8]
        );
        assert!(cage.edges_form_single_loop(&edges));
        let shuffled = [edges[2], edges[0], edges[3], edges[1]];
        assert!(cage.edges_form_single_loop(&shuffled));
        // Repeats count once.
        let repeated = [edges[2], edges[0], edges[3], edges[1], edges[0]];
        assert!(cage.edges_form_single_loop(&repeated));
        assert!(!cage.edges_form_single_loop(&[edges[3], edges[1], edges[0]]));
        // Two disjoint squares are not a single loop.
        let (mut two, first) = square_with_sparse_edges(3);
        let w: Vec<CageVertexId> = (0..4)
            .map(|i| two.add_vertex(p(i as f64, 5.0, 0.0)).unwrap())
            .collect();
        let second: Vec<CageEdgeId> = (0..4)
            .map(|i| two.add_edge(w[i], w[(i + 1) % 4]).unwrap())
            .collect();
        let both: Vec<CageEdgeId> = first.iter().chain(&second).copied().collect();
        assert!(!two.edges_form_single_loop(&both));
        // Chains: an open path qualifies, a branch does not.
        assert!(cage.edges_form_single_chain(&[edges[3], edges[1], edges[2]]));
        assert!(!cage.edges_form_single_chain(&[edges[0], edges[2]]));
        // An id of another cage resolves nowhere.
        assert!(!two.edges_form_single_loop(&edges));
    }
}
