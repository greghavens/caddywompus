//! The control frame (cage) of a T-Spline body (§4): faces, edges, vertices and
//! grips, plus the smooth limit surface the cage drives.
//!
//! The cage is the API-visible topology: `TSplineBody.faces/edges/vertices/grips`
//! walk it, `boundingBox` bounds it (not the limit surface, §4.1), and `move` and
//! `transform` act on its vertices (§4.7). Grips are the editable control points:
//! every cage vertex carries its position grip, and tangency handles may hang off
//! a vertex (§4.4, §4.5).
//!
//! Entities carry typed ids over a raw `u32` collection index, mirroring
//! `cw-topology`'s id pattern; an id carries no validity. Adjacency (face edges,
//! edge faces, vertex edges, vertex faces) is stored on the entities and kept
//! consistent by the builders in [`crate::creation`].
//!
//! Ordering: the index order of the collections is stable while the body is
//! unchanged and assumed to follow the kernel's internal ordering (UNCERTAIN-09);
//! this crate builds cages in its own deterministic order, and the face/edge/vertex
//! ordering *within* a face or the loop structure of a selection is UNCERTAIN-06/07.
//! The exact cage topology the kernel builds for a primitive (T-junctions, star and
//! polar faces, end caps) is kernel geometry; the builders here are structural
//! (UNCERTAIN pins in `UNCERTAIN.md`).

use cw_math::{Matrix4, Point3, Vector3};

macro_rules! cage_id {
    ($(#[$meta:meta])* $name:ident) => {
        $(#[$meta])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name(u32);

        impl $name {
            /// Wraps a raw collection index.
            #[inline]
            #[must_use]
            pub const fn new(index: u32) -> Self {
                Self(index)
            }

            /// The raw collection index.
            #[inline]
            #[must_use]
            pub const fn index(self) -> u32 {
                self.0
            }
        }
    };
}

cage_id!(
    /// A cage face id (§4.2 `TSplineFace`).
    CageFaceId
);
cage_id!(
    /// A cage edge id (§4.3 `TSplineEdge`).
    CageEdgeId
);
cage_id!(
    /// A cage vertex id (§4.4 `TSplineVertex`).
    CageVertexId
);
cage_id!(
    /// A cage grip id (§4.5 `TSplineGrip`).
    CageGripId
);

/// A cage vertex (§4.4): the control point and its grips.
#[derive(Clone, Debug, PartialEq)]
pub struct CageVertex {
    id: CageVertexId,
    /// The cage (control point) position, `geometry` (§4.4).
    position: Point3,
    /// The grips owned by this vertex: its position grip plus any tangency
    /// handles (§4.4). The position grip comes first.
    grips: Vec<CageGripId>,
    /// Whether the vertex refuses edits. The API layer only reads this state
    /// (the immobilized-edge/vertex/face refusals of §6); the kernel state that
    /// sets it is not traced (UNCERTAIN pin).
    is_immobilized: bool,
}

impl CageVertex {
    /// A vertex with the given position and no grips.
    pub(crate) fn new(id: CageVertexId, position: Point3) -> Self {
        Self {
            id,
            position,
            grips: Vec::new(),
            is_immobilized: false,
        }
    }

    /// The vertex id.
    #[must_use]
    pub const fn id(&self) -> CageVertexId {
        self.id
    }

    /// The cage position (`geometry`).
    #[must_use]
    pub const fn position(&self) -> Point3 {
        self.position
    }

    /// Sets the cage position.
    pub fn set_position(&mut self, position: Point3) {
        self.position = position;
    }

    /// The grip ids owned by this vertex (§4.4).
    #[must_use]
    pub fn grips(&self) -> &[CageGripId] {
        &self.grips
    }

    /// Whether the vertex is immobilized (§6 refusal state).
    #[must_use]
    pub const fn is_immobilized(&self) -> bool {
        self.is_immobilized
    }

    /// Sets the immobilized flag (the kernel state that sets it is UNCERTAIN).
    pub fn set_is_immobilized(&mut self, value: bool) {
        self.is_immobilized = value;
    }

    pub(crate) fn push_grip(&mut self, grip: CageGripId) {
        self.grips.push(grip);
    }
}

/// A cage grip (§4.5): an editable control point handle.
#[derive(Clone, Debug, PartialEq)]
pub struct CageGrip {
    id: CageGripId,
    /// The vertex the grip belongs to (`parentVertex`, §4.5).
    vertex: CageVertexId,
    /// The grip position in the cage (`geometry`, §4.5).
    position: Point3,
    /// True if the grip is a tangency handle (§4.5 `isTangency`).
    is_tangency: bool,
    /// Whether the grip is linked to adjacent grips (§4.5 `isLinked`).
    ///
    /// Asymmetric setter at the API layer: for a tangency handle only re-linking
    /// (`true`) is meaningful; unlinking is a side effect of `move`/`transform`
    /// and setting `false` is an error (code 3). Setting `true` on a non-tangency
    /// handle is also an error; setting `true` on an already linked grip is a
    /// successful no-op.
    is_linked: bool,
}

impl CageGrip {
    /// A grip on the given vertex.
    pub(crate) fn new(
        id: CageGripId,
        vertex: CageVertexId,
        position: Point3,
        is_tangency: bool,
    ) -> Self {
        Self {
            id,
            vertex,
            position,
            is_tangency,
            // A fresh grip follows the surface: linked (UNCERTAIN pin: the
            // kernel's initial linked state is not traced).
            is_linked: true,
        }
    }

    /// The grip id.
    #[must_use]
    pub const fn id(&self) -> CageGripId {
        self.id
    }

    /// The owning vertex (`parentVertex`).
    #[must_use]
    pub const fn vertex(&self) -> CageVertexId {
        self.vertex
    }

    /// The grip position in the cage.
    #[must_use]
    pub const fn position(&self) -> Point3 {
        self.position
    }

    /// Sets the grip position.
    pub fn set_position(&mut self, position: Point3) {
        self.position = position;
    }

    /// True if the grip is a tangency handle.
    #[must_use]
    pub const fn is_tangency(&self) -> bool {
        self.is_tangency
    }

    /// Whether the grip is linked to adjacent grips.
    #[must_use]
    pub const fn is_linked(&self) -> bool {
        self.is_linked
    }

    /// Sets the linked flag (the API-layer setter rules of §4.5 are enforced in
    /// [`crate::body`], which owns the error channel).
    pub fn set_is_linked(&mut self, value: bool) {
        self.is_linked = value;
    }
}

/// A cage edge (§4.3): a cage edge between two vertices.
#[derive(Clone, Debug, PartialEq)]
pub struct CageEdge {
    id: CageEdgeId,
    /// The vertex at the low parameter end (`startVertex`).
    start: CageVertexId,
    /// The vertex at the high parameter end (`endVertex`).
    end: CageVertexId,
    /// The adjacent cage faces: one on a boundary, two in the interior (§4.3).
    faces: Vec<CageFaceId>,
    /// True for collapsed geometry, such as a pole or cone apex (§4.3).
    is_degenerate: bool,
    /// The crease flag (`isCreased`, §4.3). Setting it changes the limit surface.
    is_creased: bool,
    /// Whether the edge refuses edits (§6 refusal state; UNCERTAIN pin).
    is_immobilized: bool,
}

impl CageEdge {
    /// An edge between two vertices.
    pub(crate) fn new(id: CageEdgeId, start: CageVertexId, end: CageVertexId) -> Self {
        Self {
            id,
            start,
            end,
            faces: Vec::new(),
            is_degenerate: false,
            is_creased: false,
            is_immobilized: false,
        }
    }

    /// The edge id.
    #[must_use]
    pub const fn id(&self) -> CageEdgeId {
        self.id
    }

    /// The vertex at the low parameter end.
    #[must_use]
    pub const fn start(&self) -> CageVertexId {
        self.start
    }

    /// The vertex at the high parameter end.
    #[must_use]
    pub const fn end(&self) -> CageVertexId {
        self.end
    }

    /// The adjacent cage faces (§4.3).
    #[must_use]
    pub fn faces(&self) -> &[CageFaceId] {
        &self.faces
    }

    /// True for collapsed geometry (§4.3).
    #[must_use]
    pub const fn is_degenerate(&self) -> bool {
        self.is_degenerate
    }

    /// Marks the edge degenerate (collapsed geometry such as a pole).
    pub fn set_is_degenerate(&mut self, value: bool) {
        self.is_degenerate = value;
    }

    /// The crease flag (§4.3).
    #[must_use]
    pub const fn is_creased(&self) -> bool {
        self.is_creased
    }

    /// Sets the crease flag. The limit surface re-evaluation the API layer
    /// triggers is a kernel effect (UNCERTAIN pin).
    pub fn set_is_creased(&mut self, value: bool) {
        self.is_creased = value;
    }

    /// Whether the edge is immobilized (§6 refusal state; UNCERTAIN pin).
    #[must_use]
    pub const fn is_immobilized(&self) -> bool {
        self.is_immobilized
    }

    /// Sets the immobilized flag.
    pub fn set_is_immobilized(&mut self, value: bool) {
        self.is_immobilized = value;
    }

    pub(crate) fn push_face(&mut self, face: CageFaceId) {
        self.faces.push(face);
    }
}

/// A cage face (§4.2): a region of the cage bounded by edges.
#[derive(Clone, Debug, PartialEq)]
pub struct CageFace {
    id: CageFaceId,
    /// The edges bounding the cage face. Ordering is UNCERTAIN-06.
    edges: Vec<CageEdgeId>,
    /// The corner vertices. Ordering is UNCERTAIN-06.
    vertices: Vec<CageVertexId>,
    /// Whether the face refuses edits (§6 refusal state; UNCERTAIN pin).
    is_immobilized: bool,
}

impl CageFace {
    /// A face with its bounding edges and corner vertices.
    pub(crate) fn new(id: CageFaceId, edges: Vec<CageEdgeId>, vertices: Vec<CageVertexId>) -> Self {
        Self {
            id,
            edges,
            vertices,
            is_immobilized: false,
        }
    }

    /// The face id.
    #[must_use]
    pub const fn id(&self) -> CageFaceId {
        self.id
    }

    /// The edges bounding the cage face (ordering UNCERTAIN-06).
    #[must_use]
    pub fn edges(&self) -> &[CageEdgeId] {
        &self.edges
    }

    /// The corner vertices (ordering UNCERTAIN-06).
    #[must_use]
    pub fn vertices(&self) -> &[CageVertexId] {
        &self.vertices
    }

    /// The number of sides: 3 for a triangle, 4 for a quad, n for an n-gon
    /// (§4.2 `sideCount`). Whether T-junctions count is UNCERTAIN-07.
    #[must_use]
    pub fn side_count(&self) -> usize {
        self.edges.len()
    }

    /// Whether the face is immobilized (§6 refusal state; UNCERTAIN pin).
    #[must_use]
    pub const fn is_immobilized(&self) -> bool {
        self.is_immobilized
    }

    /// Sets the immobilized flag.
    pub fn set_is_immobilized(&mut self, value: bool) {
        self.is_immobilized = value;
    }
}

/// The control frame of a T-Spline body (§4): the four entity collections.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Cage {
    faces: Vec<CageFace>,
    edges: Vec<CageEdge>,
    vertices: Vec<CageVertex>,
    grips: Vec<CageGrip>,
}

impl Cage {
    /// An empty cage.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The cage faces (§4.6 collection).
    #[must_use]
    pub fn faces(&self) -> &[CageFace] {
        &self.faces
    }

    /// The cage edges (§4.6 collection).
    #[must_use]
    pub fn edges(&self) -> &[CageEdge] {
        &self.edges
    }

    /// The cage vertices (§4.6 collection).
    #[must_use]
    pub fn vertices(&self) -> &[CageVertex] {
        &self.vertices
    }

    /// The cage grips (§4.6 collection).
    #[must_use]
    pub fn grips(&self) -> &[CageGrip] {
        &self.grips
    }

    /// The face with the given id, or `None` when the id dangles.
    #[must_use]
    pub fn face(&self, id: CageFaceId) -> Option<&CageFace> {
        self.faces.get(id.index() as usize)
    }

    /// The mutable face with the given id.
    pub fn face_mut(&mut self, id: CageFaceId) -> Option<&mut CageFace> {
        self.faces.get_mut(id.index() as usize)
    }

    /// The edge with the given id, or `None` when the id dangles.
    #[must_use]
    pub fn edge(&self, id: CageEdgeId) -> Option<&CageEdge> {
        self.edges.get(id.index() as usize)
    }

    /// The mutable edge with the given id.
    pub fn edge_mut(&mut self, id: CageEdgeId) -> Option<&mut CageEdge> {
        self.edges.get_mut(id.index() as usize)
    }

    /// The vertex with the given id, or `None` when the id dangles.
    #[must_use]
    pub fn vertex(&self, id: CageVertexId) -> Option<&CageVertex> {
        self.vertices.get(id.index() as usize)
    }

    /// The mutable vertex with the given id.
    pub fn vertex_mut(&mut self, id: CageVertexId) -> Option<&mut CageVertex> {
        self.vertices.get_mut(id.index() as usize)
    }

    /// The grip with the given id, or `None` when the id dangles.
    #[must_use]
    pub fn grip(&self, id: CageGripId) -> Option<&CageGrip> {
        self.grips.get(id.index() as usize)
    }

    /// The mutable grip with the given id.
    pub fn grip_mut(&mut self, id: CageGripId) -> Option<&mut CageGrip> {
        self.grips.get_mut(id.index() as usize)
    }

    /// Adds a vertex with its position grip (§4.4: the position grip comes
    /// first; tangency handles are added by editing) and returns the vertex id.
    pub fn add_vertex(&mut self, position: Point3) -> CageVertexId {
        let id = CageVertexId::new(self.vertices.len() as u32);
        let mut vertex = CageVertex::new(id, position);
        let grip_id = CageGripId::new(self.grips.len() as u32);
        let grip = CageGrip::new(grip_id, id, position, false);
        vertex.push_grip(grip_id);
        self.vertices.push(vertex);
        self.grips.push(grip);
        id
    }

    /// Adds an edge between two existing vertices and returns its id. An edge
    /// whose endpoints coincide is marked degenerate (§4.3).
    pub fn add_edge(&mut self, start: CageVertexId, end: CageVertexId) -> CageEdgeId {
        let id = CageEdgeId::new(self.edges.len() as u32);
        let mut edge = CageEdge::new(id, start, end);
        let degenerate = match (self.vertex(start), self.vertex(end)) {
            (Some(a), Some(b)) => a.position() == b.position(),
            _ => false,
        };
        edge.set_is_degenerate(degenerate);
        self.edges.push(edge);
        id
    }

    /// Adds a face with the given bounding edges and corner vertices, registers
    /// it on its edges, and returns its id.
    pub fn add_face(&mut self, edges: Vec<CageEdgeId>, vertices: Vec<CageVertexId>) -> CageFaceId {
        let id = CageFaceId::new(self.faces.len() as u32);
        for &edge in &edges {
            if let Some(e) = self.edge_mut(edge) {
                e.push_face(id);
            }
        }
        self.faces.push(CageFace::new(id, edges, vertices));
        id
    }

    /// Adds a tangency grip to a vertex (§4.4/§4.5) and returns its id.
    pub fn add_tangency_grip(
        &mut self,
        vertex: CageVertexId,
        position: Point3,
    ) -> Option<CageGripId> {
        let id = CageGripId::new(self.grips.len() as u32);
        let grip = CageGrip::new(id, vertex, position, true);
        self.grips.push(grip);
        self.vertex_mut(vertex)?.push_grip(id);
        Some(id)
    }

    /// The faces that use edges incident to the vertex (§4.4 `faces`).
    #[must_use]
    pub fn vertex_faces(&self, vertex: CageVertexId) -> Vec<CageFaceId> {
        let mut faces = Vec::new();
        for edge_id in self.vertex_edges_ids(vertex) {
            if let Some(edge) = self.edge(edge_id) {
                for &face in edge.faces() {
                    if !faces.contains(&face) {
                        faces.push(face);
                    }
                }
            }
        }
        faces
    }

    /// The edges incident to the vertex (§4.4 `edges`), in collection order.
    #[must_use]
    pub fn vertex_edges_ids(&self, vertex: CageVertexId) -> Vec<CageEdgeId> {
        self.edges
            .iter()
            .filter(|e| e.start() == vertex || e.end() == vertex)
            .map(|e| e.id())
            .collect()
    }

    /// The edges bounding the face (§4.2).
    #[must_use]
    pub fn face_edges(&self, face: CageFaceId) -> Vec<CageEdgeId> {
        self.face(face)
            .map(|f| f.edges().to_vec())
            .unwrap_or_default()
    }

    /// The corner vertices of the face (§4.2).
    #[must_use]
    pub fn face_vertices(&self, face: CageFaceId) -> Vec<CageVertexId> {
        self.face(face)
            .map(|f| f.vertices().to_vec())
            .unwrap_or_default()
    }

    /// Applies a matrix to every cage vertex and grip position (§4.7: each
    /// affected cage vertex is mapped as a point).
    pub fn transform(&mut self, matrix: &Matrix4) {
        for vertex in &mut self.vertices {
            let p = matrix.transform_point(vertex.position());
            vertex.set_position(p);
        }
        for grip in &mut self.grips {
            let p = matrix.transform_point(grip.position());
            grip.set_position(p);
        }
    }

    /// Translates every cage vertex and grip position by the vector (§4.1
    /// `move`: the shared transform path builds a translation matrix).
    pub fn move_by(&mut self, vector: Vector3) {
        self.transform(&Matrix4::from_translation(vector));
    }

    /// Whether the selected edges form a single closed loop (§6.4: `insertEdge`
    /// refuses a selection that does not lie on a single edge loop).
    ///
    /// The test walks the selected edges through their shared vertices: a single
    /// loop visits each selected edge once, and every vertex on it has exactly
    /// two selected edges incident (a chain with two free ends, a figure eight,
    /// or a loose edge is not a single loop).
    #[must_use]
    pub fn edges_form_single_loop(&self, selected: &[CageEdgeId]) -> bool {
        if selected.is_empty() {
            return false;
        }
        // Count selected-edge incidence per selected vertex.
        let mut incidence: std::collections::BTreeMap<CageVertexId, usize> =
            std::collections::BTreeMap::new();
        for &id in selected {
            let Some(edge) = self.edge(id) else {
                return false;
            };
            *incidence.entry(edge.start()).or_insert(0) += 1;
            *incidence.entry(edge.end()).or_insert(0) += 1;
        }
        // A closed loop has exactly two selected edges at every vertex.
        if incidence.values().any(|&count| count != 2) {
            return false;
        }
        // One connected component: walk from the first edge.
        let mut visited = vec![false; selected.len()];
        let start_index = 0;
        visited[start_index] = true;
        let mut frontier = vec![selected[start_index]];
        while let Some(current) = frontier.pop() {
            let Some(edge) = self.edge(current) else {
                return false;
            };
            for vertex in [edge.start(), edge.end()] {
                for &other in selected {
                    if visited[other.index() as usize] {
                        continue;
                    }
                    let connected = self
                        .edge(other)
                        .is_some_and(|e| e.start() == vertex || e.end() == vertex);
                    if connected {
                        visited[other.index() as usize] = true;
                        frontier.push(other);
                    }
                }
            }
        }
        visited.iter().all(|&v| v)
    }

    /// The cage bounding box: the axis-aligned box of every cage vertex
    /// position (§4.1 `boundingBox` bounds the control frame, not the limit
    /// surface). `None` for an empty cage — a missing frame is the kernel's
    /// internal failure (§4.1: code 2), which the body layer maps.
    #[must_use]
    pub fn bounding_box(&self) -> Option<CageBox> {
        let mut min = Point3 {
            x: f64::INFINITY,
            y: f64::INFINITY,
            z: f64::INFINITY,
        };
        let mut max = Point3 {
            x: f64::NEG_INFINITY,
            y: f64::NEG_INFINITY,
            z: f64::NEG_INFINITY,
        };
        let mut any = false;
        for vertex in &self.vertices {
            any = true;
            let p = vertex.position();
            min.x = min.x.min(p.x);
            min.y = min.y.min(p.y);
            min.z = min.z.min(p.z);
            max.x = max.x.max(p.x);
            max.y = max.y.max(p.y);
            max.z = max.z.max(p.z);
        }
        any.then_some(CageBox { min, max })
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

    /// The eight corners of the box, in a deterministic order. The proxy
    /// `boundingBox` maps all eight through the proxy transform and returns the
    /// axis-aligned box of the eight results (§4.1).
    #[must_use]
    pub fn corners(&self) -> [Point3; 8] {
        [
            Point3 {
                x: self.min.x,
                y: self.min.y,
                z: self.min.z,
            },
            Point3 {
                x: self.max.x,
                y: self.min.y,
                z: self.min.z,
            },
            Point3 {
                x: self.min.x,
                y: self.max.y,
                z: self.min.z,
            },
            Point3 {
                x: self.min.x,
                y: self.min.y,
                z: self.max.z,
            },
            Point3 {
                x: self.max.x,
                y: self.max.y,
                z: self.min.z,
            },
            Point3 {
                x: self.max.x,
                y: self.min.y,
                z: self.max.z,
            },
            Point3 {
                x: self.min.x,
                y: self.max.y,
                z: self.max.z,
            },
            Point3 {
                x: self.max.x,
                y: self.max.y,
                z: self.max.z,
            },
        ]
    }

    /// The axis-aligned box containing the eight transformed corners.
    #[must_use]
    pub fn transformed(&self, matrix: &Matrix4) -> Self {
        let mut box_: Option<Self> = None;
        for corner in self.corners() {
            let p = matrix.transform_point(corner);
            box_ = Some(match box_ {
                None => Self { min: p, max: p },
                Some(existing) => Self {
                    min: Point3 {
                        x: existing.min.x.min(p.x),
                        y: existing.min.y.min(p.y),
                        z: existing.min.z.min(p.z),
                    },
                    max: Point3 {
                        x: existing.max.x.max(p.x),
                        y: existing.max.y.max(p.y),
                        z: existing.max.z.max(p.z),
                    },
                },
            });
        }
        box_.expect("eight corners")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vertex_gets_its_position_grip() {
        let mut cage = Cage::new();
        let v = cage.add_vertex(Point3 {
            x: 1.0,
            y: 2.0,
            z: 3.0,
        });
        // §4.4: the position grip comes first; no tangency handles yet.
        assert_eq!(cage.vertex(v).unwrap().grips().len(), 1);
        let grip_id = cage.vertex(v).unwrap().grips()[0];
        let grip = cage.grip(grip_id).unwrap();
        assert!(!grip.is_tangency());
        assert_eq!(
            grip.position(),
            Point3 {
                x: 1.0,
                y: 2.0,
                z: 3.0
            }
        );
        assert_eq!(grip.vertex(), v);
    }

    #[test]
    fn coincident_endpoints_make_a_degenerate_edge() {
        // §4.3: isDegenerate is true for collapsed geometry.
        let mut cage = Cage::new();
        let a = cage.add_vertex(Point3::ORIGIN);
        let b = cage.add_vertex(Point3::ORIGIN);
        let e = cage.add_edge(a, b);
        assert!(cage.edge(e).unwrap().is_degenerate());
        let c = cage.add_vertex(Point3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        });
        let e2 = cage.add_edge(a, c);
        assert!(!cage.edge(e2).unwrap().is_degenerate());
    }

    #[test]
    fn face_registers_itself_on_its_edges() {
        let mut cage = Cage::new();
        let a = cage.add_vertex(Point3::ORIGIN);
        let b = cage.add_vertex(Point3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        });
        let c = cage.add_vertex(Point3 {
            x: 1.0,
            y: 1.0,
            z: 0.0,
        });
        let d = cage.add_vertex(Point3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        });
        let e0 = cage.add_edge(a, b);
        let e1 = cage.add_edge(b, c);
        let e2 = cage.add_edge(c, d);
        let e3 = cage.add_edge(d, a);
        let f = cage.add_face(vec![e0, e1, e2, e3], vec![a, b, c, d]);
        assert_eq!(cage.face(f).unwrap().side_count(), 4);
        // §4.3: an interior edge has two faces, a boundary one.
        assert_eq!(cage.edge(e0).unwrap().faces(), &[f]);
        assert_eq!(cage.face_edges(f), vec![e0, e1, e2, e3]);
    }

    #[test]
    fn transform_moves_vertices_and_grips() {
        // §4.7: each cage vertex is mapped as a point.
        let mut cage = Cage::new();
        let v = cage.add_vertex(Point3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        });
        let m = Matrix4::from_translation(Vector3::new(0.0, 2.0, 0.0));
        cage.transform(&m);
        assert_eq!(
            cage.vertex(v).unwrap().position(),
            Point3 {
                x: 1.0,
                y: 2.0,
                z: 0.0
            }
        );
        let grip_id = cage.vertex(v).unwrap().grips()[0];
        assert_eq!(
            cage.grip(grip_id).unwrap().position(),
            Point3 {
                x: 1.0,
                y: 2.0,
                z: 0.0
            }
        );
    }

    #[test]
    fn bounding_box_bounds_the_cage() {
        let mut cage = Cage::new();
        assert!(cage.bounding_box().is_none());
        cage.add_vertex(Point3 {
            x: -1.0,
            y: 0.0,
            z: 2.0,
        });
        cage.add_vertex(Point3 {
            x: 3.0,
            y: -4.0,
            z: 0.5,
        });
        let b = cage.bounding_box().unwrap();
        assert_eq!(
            b.min(),
            Point3 {
                x: -1.0,
                y: -4.0,
                z: 0.5
            }
        );
        assert_eq!(
            b.max(),
            Point3 {
                x: 3.0,
                y: 0.0,
                z: 2.0
            }
        );
    }

    #[test]
    fn transformed_box_is_the_container_of_the_eight_corners() {
        // §4.1: a rotated occurrence gets a box that contains the whole
        // transformed cage box.
        let b = CageBox {
            min: Point3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            max: Point3 {
                x: 1.0,
                y: 2.0,
                z: 3.0,
            },
        };
        let rotated = Matrix4::rotation_about_unit_axis(std::f64::consts::FRAC_PI_4, Vector3::X);
        let t = b.transformed(&rotated);
        for corner in b.corners() {
            let p = rotated.transform_point(corner);
            assert!(t.min().x <= p.x + 1e-12 && p.x <= t.max().x + 1e-12);
            assert!(t.min().y <= p.y + 1e-12 && p.y <= t.max().y + 1e-12);
            assert!(t.min().z <= p.z + 1e-12 && p.z <= t.max().z + 1e-12);
        }
    }

    #[test]
    fn single_loop_detection() {
        let mut cage = Cage::new();
        let mut vertices = Vec::new();
        for i in 0..4 {
            let a = i as f64;
            vertices.push(cage.add_vertex(Point3 {
                x: a,
                y: 0.0,
                z: 0.0,
            }));
        }
        let mut edges = Vec::new();
        for i in 0..4 {
            edges.push(cage.add_edge(vertices[i], vertices[(i + 1) % 4]));
        }
        assert!(cage.edges_form_single_loop(&edges));
        // An open chain is not a single loop.
        assert!(!cage.edges_form_single_loop(&edges[..3]));
        // One edge alone is not a loop.
        assert!(!cage.edges_form_single_loop(&edges[..1]));
        // Empty selection: not a loop.
        assert!(!cage.edges_form_single_loop(&[]));
    }
}
