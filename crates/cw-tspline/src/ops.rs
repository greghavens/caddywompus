//! Cage edits behind the manager (§6.3-§6.6): extrusion, edge insertion,
//! point insertion, subdivision, soft-modification weights and snapping.
//!
//! Every function works on raw slot indices of one cage. The callers validate
//! the caller-facing rules first; the functions here check their own
//! topological preconditions **before** writing anything, so a refusal leaves
//! the cage untouched. A vertex created on an existing edge that does not
//! become a corner of a face beside it is recorded as a T-junction of that
//! face. Edge insertion follows the T-Spline knot rules: rails split at one
//! knot offset, and exact mode refines by cubic knot insertion.

use std::collections::{HashMap, HashSet, VecDeque};

use cw_math::{Matrix4, Point3, Vector3};

use crate::body::FormFeatureHandle;
use crate::cage::{Cage, centroid};
use crate::enums::FormEdgeInsertionSide;
use crate::error::TsplineError;
use crate::face_frame::FaceFrame;
use crate::manager::SoftModification;
use crate::refiner::Refiner;
use crate::relations;
use crate::tsm::{self, TsmSurface, VertexDirection};

fn refuse(message: &str) -> TsplineError {
    TsplineError::validation_message(message)
}

/// Tracks which edges are pieces of one original edge, so a vertex created
/// inside an edge can be recognised as a T-junction of the faces beside it.
#[derive(Debug, Default)]
struct Pieces {
    group: HashMap<u32, u32>,
    created: Vec<u32>,
}

impl Pieces {
    fn group_of(&self, edge: u32) -> u32 {
        *self.group.get(&edge).unwrap_or(&edge)
    }

    /// Splits `edge` at the fraction `t` measured from vertex `from` (one of
    /// its endpoints) and returns the new vertex.
    fn split(&mut self, cage: &mut Cage, edge: u32, from: u32, t: f64) -> u32 {
        self.split_with_tail(cage, edge, from, t).0
    }

    /// Like [`Self::split`], also returning the new edge (the piece from the
    /// new vertex to the old end).
    fn split_with_tail(&mut self, cage: &mut Cage, edge: u32, from: u32, t: f64) -> (u32, u32) {
        let start = cage.raw_edge(edge).expect("live edge").start().index();
        let local = if start == from { t } else { 1.0 - t };
        let (middle, tail) = cage.split_edge(edge, local);
        self.adopt(edge, middle, tail);
        (middle, tail)
    }

    /// Records a split made elsewhere: `edge` and its new piece `tail`
    /// come from one original edge, and `middle` is new.
    fn adopt(&mut self, edge: u32, middle: u32, tail: u32) {
        let group = self.group_of(edge);
        self.group.insert(edge, group);
        self.group.insert(tail, group);
        self.created.push(middle);
    }

    /// Whether the vertex at loop position `at` of `face` lies inside one of
    /// the face's sides rather than at a corner: it is a marked T-junction of
    /// the face, or a created vertex whose two loop edges are pieces of the
    /// same original edge.
    fn is_mid_side(&self, cage: &Cage, face: u32, at: usize) -> bool {
        let f = cage.raw_face(face).expect("live face");
        let (vertices, edges) = (f.raw_vertices(), f.raw_edges());
        let n = vertices.len();
        let vertex = vertices[at];
        f.raw_t_junctions().contains(&vertex)
            || (self.created.contains(&vertex)
                && self.group_of(edges[(at + n - 1) % n]) == self.group_of(edges[at]))
    }

    /// The knot interval of a new edge joining loop positions `a` and `b` of
    /// `face`. When both ends lie inside sides of a four-sided face it is the
    /// mean length of the two sides next to `b`'s side; otherwise it is the
    /// face's perimeter over its corner count.
    ///
    /// The face is measured through its parameter frame on the encoded
    /// surface, with each loop link flagged as lying inside a side or not,
    /// so the sums run in the frame's own order: the perimeter from `b`'s
    /// link, a side from its first link (or the carried lengths).
    fn joining_interval(&self, cage: &Cage, face: u32, a: usize, b: usize) -> f64 {
        let mut surface = tsm::encode_cage(cage, &TsmSurface::new());
        let f = cage.raw_face(face).expect("live face");
        let (vertices, edges) = (f.raw_vertices(), f.raw_edges());
        let n = vertices.len();
        let link_at = |i: usize| tsm::link_leaving(cage, edges[i], vertices[i]) as usize;
        let mid_side: Vec<bool> = (0..n).map(|i| self.is_mid_side(cage, face, i)).collect();
        for (i, &inside) in mid_side.iter().enumerate() {
            let cells = surface.links[link_at(i)].as_mut().expect("encoded link");
            cells[6] = i32::from(inside);
        }
        let mut frame = FaceFrame::new(&surface, f.record() as usize).expect("encoded face");
        frame.seek_link(link_at(b));
        if frame.sides == 4 && mid_side[a] && mid_side[b] {
            return (frame.length(1) + frame.length(-1)) * 0.5;
        }
        let (mut perimeter, mut corners) = (0.0, 0i32);
        for k in 0..frame.links as i64 {
            frame.move_by(k);
            perimeter += frame.interval(frame.link);
            if frame.turn_flags(frame.link) == 0 {
                corners += 1;
            }
        }
        perimeter / f64::from(corners)
    }

    /// Marks every created vertex as a T-junction of each face where both of
    /// its loop edges are pieces of the same original edge. Faces in `skip`
    /// (rebuilt with explicit marks) are left alone.
    fn mark_t_junctions(&self, cage: &mut Cage, skip: &HashSet<u32>) {
        for &vertex in &self.created {
            for face in cage.raw_vertex_faces(vertex) {
                if skip.contains(&face) {
                    continue;
                }
                let f = cage.raw_face(face).expect("live face");
                let vertices = f.raw_vertices();
                let edges = f.raw_edges();
                let n = vertices.len();
                let Some(at) = vertices.iter().position(|&v| v == vertex) else {
                    continue;
                };
                let incoming = edges[(at + n - 1) % n];
                let outgoing = edges[at];
                if self.group_of(incoming) == self.group_of(outgoing) {
                    cage.mark_t_junction(face, vertex);
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Extrusion (§6.3 isExtrude)
// ---------------------------------------------------------------------------

/// Extrudes a face region: the region boundary is duplicated, side quads join
/// the old boundary to the copy, and the region faces move onto the copy.
/// Returns the vertices of the moved region (the copies plus the region's
/// interior vertices), which the caller then transforms. With
/// `maintain_creases` the region's edges keep their crease flags on the copy;
/// without it the copies are smooth.
pub(crate) fn extrude_faces(cage: &mut Cage, faces: &[u32], maintain_creases: bool) -> Vec<u32> {
    let region: HashSet<u32> = faces.iter().copied().collect();
    let loops: Vec<(u32, Vec<u32>, Vec<u32>)> = faces
        .iter()
        .map(|&f| {
            let face = cage.raw_face(f).expect("live face");
            (
                f,
                face.raw_vertices().to_vec(),
                face.raw_t_junctions().to_vec(),
            )
        })
        .collect();
    // Boundary edges: region edges with exactly one region face.
    let mut boundary_edges: Vec<(u32, u32, u32)> = Vec::new();
    let mut region_edges: HashSet<u32> = HashSet::new();
    for (f, vertices, _) in &loops {
        let n = vertices.len();
        for i in 0..n {
            let (a, b) = (vertices[i], vertices[(i + 1) % n]);
            let edge = cage.find_edge(a, b).expect("loop edge");
            region_edges.insert(edge);
            let in_region = cage
                .raw_edge(edge)
                .expect("live")
                .faces()
                .iter()
                .filter(|x| region.contains(&x.index()))
                .count();
            if in_region == 1 {
                boundary_edges.push((*f, a, b));
            }
        }
    }
    let boundary_vertices: HashSet<u32> = boundary_edges
        .iter()
        .flat_map(|&(_, a, b)| [a, b])
        .collect();
    let creased: HashSet<(u32, u32)> = region_edges
        .iter()
        .filter_map(|&e| {
            let edge = cage.raw_edge(e).expect("live");
            edge.is_creased().then(|| {
                let (s, t) = (edge.start().index(), edge.end().index());
                (s.min(t), s.max(t))
            })
        })
        .collect();
    // Duplicate the boundary vertices.
    let mut copy: HashMap<u32, u32> = HashMap::new();
    let mut ordered: Vec<u32> = boundary_vertices.iter().copied().collect();
    ordered.sort_unstable();
    for v in ordered {
        let position = cage.position_of(v);
        copy.insert(v, cage.push_vertex(position));
    }
    let map = |v: u32| *copy.get(&v).unwrap_or(&v);
    for (f, _, _) in &loops {
        cage.remove_face(*f);
    }
    // Side quads: the old boundary edge a→b (as the region face walked it),
    // then up to the copies.
    for &(_, a, b) in &boundary_edges {
        cage.push_face_loop(&[a, b, map(b), map(a)]);
    }
    // The region faces on the copies.
    let mut moved: HashSet<u32> = HashSet::new();
    for (_, vertices, t_junctions) in &loops {
        let mapped: Vec<u32> = vertices.iter().map(|&v| map(v)).collect();
        moved.extend(mapped.iter().copied());
        let face = cage.push_face_loop(&mapped);
        cage.set_t_junctions(face, t_junctions.iter().map(|&v| map(v)).collect());
        let n = mapped.len();
        for i in 0..n {
            let (a, b) = (vertices[i], vertices[(i + 1) % n]);
            let edge = cage
                .find_edge(mapped[i], mapped[(i + 1) % n])
                .expect("loop");
            let key = (a.min(b), a.max(b));
            cage.set_edge_creased(edge, maintain_creases && creased.contains(&key));
        }
    }
    // Interior edges of the old region that no face uses any more.
    for edge in region_edges {
        if cage.raw_edge(edge).is_some_and(|e| e.faces().is_empty()) {
            cage.remove_edge(edge);
        }
    }
    let mut moved: Vec<u32> = moved.into_iter().collect();
    moved.sort_unstable();
    moved
}

// ---------------------------------------------------------------------------
// Edge insertion (§6.4)
// ---------------------------------------------------------------------------

/// A face beside a selected edge, with its two rails.
#[derive(Clone, Copy, Debug)]
struct SideFace {
    face: u32,
    /// The selected edge the face lies beside.
    edge: u32,
    /// The selected-edge vertex each rail starts from and the rail edge, at
    /// the walk's from end and at its to end.
    rails: [(u32, u32); 2],
}

/// The selected edges oriented along the full edge loop of the first one
/// (which runs start to end), in loop order with the first edge first;
/// `None` when an edge is not on that loop.
pub(crate) fn oriented_selection(cage: &Cage, chain: &[u32]) -> Option<Vec<(u32, u32, u32)>> {
    let full = relations::directed_edge_loop(cage, chain[0]);
    if chain.iter().any(|e| !full.iter().any(|&(x, _, _)| x == *e)) {
        return None;
    }
    let selected: HashSet<u32> = chain.iter().copied().collect();
    Some(
        full.into_iter()
            .filter(|(e, _, _)| selected.contains(e))
            .collect(),
    )
}

/// The rail of a face at a selected-edge vertex: the loop edge at that
/// vertex other than the selected edge.
fn rail_at(cage: &Cage, face: u32, chain_edge: u32, vertex: u32) -> u32 {
    let f = cage.raw_face(face).expect("live face");
    let vertices = f.raw_vertices();
    let edges = f.raw_edges();
    let n = vertices.len();
    let at = vertices.iter().position(|&v| v == vertex).expect("on loop");
    let incoming = edges[(at + n - 1) % n];
    let outgoing = edges[at];
    if incoming == chain_edge {
        outgoing
    } else {
        incoming
    }
}

/// The result of an edge or point insertion: the new edges and vertices.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Inserted {
    pub edges: Vec<u32>,
    pub vertices: Vec<u32>,
}

/// Inserts edges beside selected edges of one edge loop (§6.4). The loop
/// runs the way of the first selected edge, start to end, and that fixes
/// the side for every selected edge: the positive side is the face whose
/// loop runs the way of the walk, the negative side the other face. A
/// single side uses the positive side for `distance > 0` and the negative
/// side otherwise; both sides use both faces, except that a zero distance
/// in simple mode inserts on the positive side only. (The caller handles a
/// zero distance on a single side, which inserts nothing.)
///
/// The new edges sit at one knot offset from the selected edges on every
/// side: `0.5` (simple mode) or `|distance|` (exact mode) times the
/// reference interval, the smallest knot interval over the crossed rails of
/// every side used. Every
/// rail is split at that offset from its selected-edge end, in ascending
/// rail id: the rail keeps the piece at the selected edge and the new edge
/// the rest, the new vertex on the straight rail. Each side face is then
/// split between its two new vertices by an edge with the selected edge's
/// interval. Exact mode then refines each rail's line of control points by
/// cubic knot insertion, rail by rail in ascending id (see [`refine_line`]).
///
/// Refused (code 3, nothing written) when an edge is not on the first
/// edge's loop, a face lies beside two selected edges, no face lies on an
/// insertion side, or the offset does not fall inside a rail. Returns the
/// new edges (the split-off rail pieces and the inserted edges) in
/// ascending id and the new vertices in creation order.
pub(crate) fn insert_edges(
    cage: &mut Cage,
    chain: &[u32],
    side: FormEdgeInsertionSide,
    distance: f64,
    exact: bool,
) -> Result<Inserted, TsplineError> {
    let ordered = oriented_selection(cage, chain)
        .ok_or_else(|| refuse("the edges do not lie on one edge loop"))?;
    let sides: Vec<bool> = match side {
        FormEdgeInsertionSide::Single => vec![distance > 0.0],
        FormEdgeInsertionSide::Both if distance == 0.0 => vec![true],
        FormEdgeInsertionSide::Both => vec![true, false],
    };
    let chain_set: HashSet<u32> = chain.iter().copied().collect();
    let mut plan: Vec<SideFace> = Vec::new();
    let mut used_faces: HashSet<u32> = HashSet::new();
    for &positive in &sides {
        for &(edge, from, to) in &ordered {
            let face = cage
                .raw_edge(edge)
                .expect("live")
                .faces()
                .into_iter()
                .map(|f| f.index())
                .find(|&f| {
                    if positive {
                        cage.face_walks(f, from, to)
                    } else {
                        cage.face_walks(f, to, from)
                    }
                });
            let Some(face) = face else { continue };
            if !used_faces.insert(face) {
                return Err(refuse("one face lies beside two of the selected edges"));
            }
            let rails = [
                (from, rail_at(cage, face, edge, from)),
                (to, rail_at(cage, face, edge, to)),
            ];
            if rails.iter().any(|(_, r)| chain_set.contains(r)) {
                return Err(refuse("one face lies beside two of the selected edges"));
            }
            plan.push(SideFace { face, edge, rails });
        }
    }
    let interval = |cage: &Cage, edge: u32| cage.raw_edge(edge).expect("live").knot_interval();
    // The smallest interval over the crossed rails of every side used (the
    // smaller of the per-side minima with both sides).
    let reference = plan
        .iter()
        .flat_map(|s| s.rails.iter().map(|&(_, rail)| interval(cage, rail)))
        .reduce(f64::min)
        .ok_or_else(|| refuse("no face lies beside the selected edges on the insertion side"))?;
    let offset = if exact { distance.abs() } else { 0.5 } * reference;
    // Every rail once, in ascending id, with the selected-edge vertex it is
    // measured from; the offset must fall inside each.
    let mut rails: Vec<(u32, u32)> = plan
        .iter()
        .flat_map(|s| s.rails.iter().map(|&(vertex, rail)| (rail, vertex)))
        .collect();
    rails.sort_unstable();
    rails.dedup_by_key(|(rail, _)| *rail);
    let fractions: Vec<f64> = rails
        .iter()
        .map(|&(rail, _)| offset / interval(cage, rail))
        .collect();
    if fractions.iter().any(|t| !(*t > 0.0 && *t < 1.0)) {
        return Err(refuse("the insertion offset does not fall inside a rail"));
    }
    let mut pieces = Pieces::default();
    let mut rail_points: HashMap<u32, u32> = HashMap::new();
    let mut result = Inserted::default();
    // Exact mode records every control point's blending function before the
    // mesh changes, and its splits go through the refiner.
    let mut refiner = if exact {
        Some(Refiner::seed(cage, &TsmSurface::new())?)
    } else {
        None
    };
    let fraction_of: HashMap<u32, f64> = rails
        .iter()
        .zip(&fractions)
        .map(|(&(rail, _), &t)| (rail, t))
        .collect();
    // Face by face along the chain: split the face's rails not split yet,
    // then join the two new vertices across the face.
    for side_face in &plan {
        for &(vertex, rail) in &side_face.rails {
            if rail_points.contains_key(&rail) {
                continue;
            }
            let (point, tail) = match refiner.as_mut() {
                Some(r) => {
                    r.sync(cage)?;
                    let e = cage.raw_edge(rail).expect("live");
                    let at = if e.start().index() == vertex {
                        offset
                    } else {
                        e.knot_interval() - offset
                    };
                    let (point, tail) = r.split_edge(cage, rail, at).ok_or_else(|| {
                        refuse("the insertion offset does not fall inside a rail")
                    })?;
                    pieces.adopt(rail, point, tail);
                    pieces.mark_t_junctions(cage, &HashSet::new());
                    (point, tail)
                }
                None => pieces.split_with_tail(cage, rail, vertex, fraction_of[&rail]),
            };
            rail_points.insert(rail, point);
            result.vertices.push(point);
            result.edges.push(tail);
        }
        let a = rail_points[&side_face.rails[0].1];
        let b = rail_points[&side_face.rails[1].1];
        let along = if exact {
            let vertices = cage.raw_face(side_face.face).expect("live").raw_vertices();
            let at = |v: u32| vertices.iter().position(|&x| x == v).expect("on loop");
            let (pa, pb) = (at(a), at(b));
            pieces.mark_t_junctions(cage, &HashSet::new());
            pieces.joining_interval(cage, side_face.face, pa, pb)
        } else {
            interval(cage, side_face.edge)
        };
        if let Some(r) = refiner.as_mut() {
            r.sync(cage)?;
        }
        let (edge, _) = cage.connect(side_face.face, a, b);
        cage.set_knot_interval(edge, along);
        result.edges.push(edge);
        if let Some(r) = refiner.as_mut() {
            r.refresh(cage);
        }
    }
    pieces.mark_t_junctions(cage, &HashSet::new());
    match refiner.as_mut() {
        Some(r) => r.sync(cage)?,
        None => {
            crate::grip_rows::line_up(cage, &TsmSurface::new())?;
        }
    }
    if let Some(mut r) = refiner {
        r.run(cage)?;
    }
    result.edges.sort_unstable();
    Ok(result)
}

// ---------------------------------------------------------------------------
// Face addition (§6.7)
// ---------------------------------------------------------------------------

/// How close, per coordinate, a cage vertex must be to a new face's vertex
/// to be welded to it (cm, boundary included).
pub(crate) const MERGE_TOLERANCE: f64 = 0.001;

/// Whether two positions are within [`MERGE_TOLERANCE`] in every
/// coordinate.
fn within_merge_tolerance(a: Point3, b: Point3) -> bool {
    (a.x - b.x).abs() <= MERGE_TOLERANCE
        && (a.y - b.y).abs() <= MERGE_TOLERANCE
        && (a.z - b.z).abs() <= MERGE_TOLERANCE
}

/// Adds a face through the given corner positions and merges it into the
/// cage (§6.7 `addFace`).
///
/// The face is built on its own first, from the corners in the given order
/// (its loop starts at the first corner and is never reversed): one new
/// vertex per distinct corner position, then one new edge per side and the
/// face. It is then merged: each existing vertex within [`MERGE_TOLERANCE`]
/// of a new vertex replaces it. A side whose two ends both became existing
/// vertices is zipped with the existing border edge between them when that
/// edge runs the other way in its face, so the two faces share it;
/// otherwise the side keeps its own edge, beside the existing one. The
/// replaced vertices and zipped edges leave their record numbers free.
///
/// The face's records are appended after the cage's tables, free slots
/// unused: the face, then for each side in corner order two links, an edge
/// and its first vertex. A replaced vertex always has the larger number, so
/// the existing vertex keeps its own; numbers freed at the end of a table
/// are dropped, inner ones stay free.
///
/// Refused (code 3) when two corners give the same vertex, before anything
/// is written for that case: the caller rolls the cage back on error.
pub(crate) fn add_merged_face(cage: &mut Cage, corners: &[Point3]) -> Result<u32, TsplineError> {
    cage.set_appending(true);
    let result = build_merged_face(cage, corners);
    cage.set_appending(false);
    result
}

/// Builds a face from points alone in a blank cage (§6.7 `addFace` with
/// points only): one new vertex per corner, coincident corners included,
/// then one edge per side in corner order and the face. Nothing is welded,
/// since a blank cage has no vertex to weld to and the new points are never
/// matched against each other.
pub(crate) fn add_points_face(cage: &mut Cage, corners: &[Point3]) -> Result<u32, TsplineError> {
    cage.set_appending(true);
    let vertices: Vec<u32> = corners.iter().map(|&p| cage.push_vertex(p)).collect();
    let n = vertices.len();
    let edges: Vec<u32> = (0..n)
        .map(|i| cage.push_edge(vertices[i], vertices[(i + 1) % n]))
        .collect();
    let face = cage.push_face_on(vertices.clone(), edges.clone());
    let fresh: HashSet<u32> = vertices.iter().copied().collect();
    orient_face_corners(cage, &vertices, &edges, &fresh);
    for &e in &edges {
        cage.set_end_condition(e, Some(0.0));
    }
    let meta = TsmSurface::new();
    let surface = tsm::encode_cage(cage, &meta);
    let links = crate::walker::Links::new(&surface);
    let corners: Vec<u32> = vertices
        .iter()
        .copied()
        .filter(|&v| {
            let record = cage.raw_vertex(v).expect("live vertex").record() as i32;
            crate::repair::is_lone_corner(&links, record)
        })
        .collect();
    for v in corners {
        cage.set_vertex_sharp(v, true);
    }
    cage.set_appending(false);
    crate::repair::prepare(cage, &meta)?;
    Ok(face)
}

/// The direction that follows `d` round a new face's corners.
const NEXT_CORNER_DIRECTION: [VertexDirection; 4] = [
    VertexDirection::West,
    VertexDirection::North,
    VertexDirection::East,
    VertexDirection::South,
];

/// Orients the corners of a new face that are new vertices: each takes the
/// face's link leaving it, the first corner's direction `EAST` and each
/// next corner's the direction after its predecessor's (`EAST`, `NORTH`,
/// `WEST`, `SOUTH`, …), whether or not that corner is new. A vertex at
/// several corners keeps the first.
fn orient_face_corners(cage: &mut Cage, vertices: &[u32], edges: &[u32], fresh: &HashSet<u32>) {
    let mut direction = VertexDirection::East;
    let mut done: HashSet<u32> = HashSet::new();
    for (&v, &e) in vertices.iter().zip(edges) {
        if fresh.contains(&v) && done.insert(v) {
            let edge = cage.raw_edge(e).expect("live edge");
            let link = if edge.start().index() == v {
                edge.links()[0]
            } else {
                edge.links()[1]
            };
            cage.set_orientation(v, Some(link), direction);
        }
        direction = NEXT_CORNER_DIRECTION[direction as usize];
    }
}

/// The body of [`add_merged_face`], with the record pools appending.
fn build_merged_face(cage: &mut Cage, corners: &[Point3]) -> Result<u32, TsplineError> {
    let existing: Vec<u32> = cage.live_vertex_indices();
    let existing_edges: HashSet<u32> = cage.live_edge_indices().into_iter().collect();
    let failed = || refuse("the face could not be created");
    // The face on its own: one vertex per distinct corner position.
    let mut built: Vec<u32> = Vec::new();
    let mut positions: Vec<Point3> = Vec::new();
    let mut corner_vertex: Vec<u32> = Vec::with_capacity(corners.len());
    for &p in corners {
        if let Some(i) = positions.iter().position(|&q| q == p) {
            corner_vertex.push(built[i]);
        } else {
            let v = cage.push_vertex(p);
            positions.push(p);
            built.push(v);
            corner_vertex.push(v);
        }
    }
    // The merge: each new vertex is replaced by the first existing vertex
    // within the tolerance.
    let welded: HashMap<u32, u32> = built
        .iter()
        .zip(&positions)
        .filter_map(|(&v, &p)| {
            existing
                .iter()
                .find(|&&e| within_merge_tolerance(cage.position_of(e), p))
                .map(|&e| (v, e))
        })
        .collect();
    let final_loop: Vec<u32> = corner_vertex
        .iter()
        .map(|v| *welded.get(v).unwrap_or(v))
        .collect();
    let distinct: HashSet<u32> = final_loop.iter().copied().collect();
    if distinct.len() != final_loop.len() {
        return Err(failed());
    }
    let n = final_loop.len();
    let mut edges = Vec::with_capacity(n);
    let mut zipped = Vec::new();
    for i in 0..n {
        let (a, b) = (final_loop[i], final_loop[(i + 1) % n]);
        let partner = existing_edges.iter().copied().find(|&e| {
            let edge = cage.raw_edge(e).expect("live");
            let ends = (edge.start().index(), edge.end().index());
            (ends == (a, b) || ends == (b, a))
                && edge.faces().len() == 1
                && cage.face_walks(edge.faces()[0].index(), b, a)
        });
        match partner {
            Some(e) => {
                // The side's own edge is made, then dropped by the zip.
                let (oa, ob) = (corner_vertex[i], corner_vertex[(i + 1) % n]);
                zipped.push(cage.push_edge(oa, ob));
                edges.push(e);
            }
            None => edges.push(cage.push_edge(a, b)),
        }
    }
    let fresh: HashSet<u32> = built
        .iter()
        .copied()
        .filter(|v| !welded.contains_key(v))
        .collect();
    let face = cage.push_face_on(final_loop.clone(), edges.clone());
    orient_face_corners(cage, &final_loop, &edges, &fresh);
    for edge in zipped {
        cage.remove_edge(edge);
    }
    let mut replaced: Vec<u32> = welded.keys().copied().collect();
    replaced.sort_unstable();
    for vertex in replaced {
        cage.remove_vertex(vertex);
    }
    Ok(face)
}
// ---------------------------------------------------------------------------
// Point insertion (§6.5)
// ---------------------------------------------------------------------------

/// One recorded insertion location, on raw indices.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum PointLocation {
    /// A point on an edge at a fraction measured from the edge's start.
    Edge { edge: u32, fraction: f64 },
    /// An existing vertex.
    Vertex(u32),
}

/// The face in which two vertices can be joined by a new edge: both on its
/// loop and not already neighbours there.
fn joining_face(cage: &Cage, a: u32, b: u32) -> Option<u32> {
    cage.raw_vertex_faces(a).into_iter().find(|&face| {
        let f = cage.raw_face(face).expect("live");
        let vertices = f.raw_vertices();
        let n = vertices.len();
        let ia = vertices.iter().position(|&v| v == a);
        let ib = vertices.iter().position(|&v| v == b);
        match (ia, ib) {
            (Some(i), Some(j)) => (i + 1) % n != j && (j + 1) % n != i,
            _ => false,
        }
    })
}

/// Simple-mode point insertion: every edge location becomes a vertex on its
/// edge; consecutive locations that share a face are joined by a new edge
/// across it (the first edge repeated at the end closes the loop). Returns
/// every new vertex in location order.
pub(crate) fn insert_points_simple(cage: &mut Cage, locations: &[PointLocation]) -> Inserted {
    let mut pieces = Pieces::default();
    let mut result = Inserted::default();
    let mut sequence: Vec<u32> = Vec::new();
    let mut by_edge: HashMap<u32, u32> = HashMap::new();
    for location in locations {
        match *location {
            PointLocation::Vertex(v) => sequence.push(v),
            PointLocation::Edge { edge, fraction } => {
                if let Some(&existing) = by_edge.get(&edge) {
                    sequence.push(existing);
                    continue;
                }
                let start = cage.raw_edge(edge).expect("live").start().index();
                let point = pieces.split(cage, edge, start, fraction);
                by_edge.insert(edge, point);
                result.vertices.push(point);
                sequence.push(point);
            }
        }
    }
    for pair in sequence.windows(2) {
        if let Some(face) = joining_face(cage, pair[0], pair[1]) {
            let vertices = cage.raw_face(face).expect("live").raw_vertices();
            let at = |v: u32| vertices.iter().position(|&x| x == v).expect("on loop");
            let (a, b) = (at(pair[0]), at(pair[1]));
            let interval = pieces.joining_interval(cage, face, a, b);
            let (edge, _) = cage.split_face(face, pair[0], pair[1]);
            cage.set_knot_interval(edge, interval);
            result.edges.push(edge);
        }
    }
    pieces.mark_t_junctions(cage, &HashSet::new());
    result
}

/// The ring walk from an edge in one direction: each step crosses a quad to
/// its opposite edge. Returns `(edge, crossed face)` pairs.
fn ring_walk(cage: &Cage, edge: u32, first_face: u32) -> Vec<(u32, u32)> {
    let mut out = Vec::new();
    let mut current = edge;
    let mut face = first_face;
    let mut seen = HashSet::from([edge]);
    loop {
        let f = cage.raw_face(face).expect("live");
        let edges = f.raw_edges();
        if edges.len() != 4 || !f.raw_t_junctions().is_empty() {
            break;
        }
        let at = edges.iter().position(|&e| e == current).expect("on face");
        let next = edges[(at + 2) % 4];
        if !seen.insert(next) {
            break;
        }
        out.push((next, face));
        let Some(other) = cage
            .raw_edge(next)
            .expect("live")
            .faces()
            .into_iter()
            .map(|x| x.index())
            .find(|&x| x != face)
        else {
            break;
        };
        current = next;
        face = other;
    }
    out
}

/// Exact-mode point insertion: the point on `edge` at `fraction` (from the
/// edge's start) propagates around the edge ring — to the whole ring, or
/// only from the edge up to `parallel` when it is given — and the points are
/// joined across the crossed quads, so the surface gains a full knot line
/// instead of a T-junction inside the ring. Returns the vertex on `edge`.
pub(crate) fn insert_point_exact(
    cage: &mut Cage,
    edge: u32,
    fraction: f64,
    parallel: Option<u32>,
) -> Result<Inserted, TsplineError> {
    let faces: Vec<u32> = cage
        .raw_edge(edge)
        .expect("live")
        .faces()
        .into_iter()
        .map(|f| f.index())
        .collect();
    let mut walks: Vec<Vec<(u32, u32)>> = faces.iter().map(|&f| ring_walk(cage, edge, f)).collect();
    if let Some(parallel) = parallel {
        if parallel == edge {
            walks.iter_mut().for_each(Vec::clear);
        } else {
            let Some(which) = walks
                .iter()
                .position(|w| w.iter().any(|&(e, _)| e == parallel))
            else {
                return Err(refuse(
                    "parallelEdge is not on the ring of the recorded edge",
                ));
            };
            for (i, walk) in walks.iter_mut().enumerate() {
                if i == which {
                    let stop = walk
                        .iter()
                        .position(|&(e, _)| e == parallel)
                        .expect("on walk");
                    walk.truncate(stop + 1);
                } else {
                    walk.clear();
                }
            }
        }
    }
    // The fraction is measured from a "from" vertex that follows the ring.
    let origin_from = cage.raw_edge(edge).expect("live").start().index();
    let mut steps: Vec<(u32, u32, u32)> = Vec::new(); // (edge, from, crossed face)
    for walk in &walks {
        let mut from = origin_from;
        for &(next, face) in walk {
            // In the quad, `from` is joined by a loop edge to one end of the
            // opposite edge: that end is the next "from".
            let next_edge = cage.raw_edge(next).expect("live");
            let (s, t) = (next_edge.start().index(), next_edge.end().index());
            let f = cage.raw_face(face).expect("live");
            let vertices = f.raw_vertices();
            let at = vertices.iter().position(|&v| v == from).expect("on loop");
            let n = vertices.len();
            let neighbours = [vertices[(at + 1) % n], vertices[(at + n - 1) % n]];
            let next_from = if neighbours.contains(&s) { s } else { t };
            steps.push((next, next_from, face));
            from = next_from;
        }
    }
    let mut pieces = Pieces::default();
    let origin = pieces.split(cage, edge, origin_from, fraction);
    let mut result = Inserted {
        edges: Vec::new(),
        vertices: vec![origin],
    };
    let mut point_of: HashMap<u32, u32> = HashMap::from([(edge, origin)]);
    for &(next, from, _) in &steps {
        let point = pieces.split(cage, next, from, fraction);
        point_of.insert(next, point);
    }
    // Join consecutive ring points across the crossed quads.
    for walk in &walks {
        let mut previous = origin;
        for &(next, _) in walk {
            let point = point_of[&next];
            if let Some(face) = joining_face(cage, previous, point) {
                let (e, _) = cage.split_face(face, previous, point);
                result.edges.push(e);
            }
            previous = point;
        }
    }
    pieces.mark_t_junctions(cage, &HashSet::new());
    Ok(result)
}

// ---------------------------------------------------------------------------
// Subdivision (§6.6)
// ---------------------------------------------------------------------------

/// How the selected faces are subdivided.
#[derive(Clone, Debug)]
pub(crate) enum SubdividePlan {
    /// The consistent-quad case: each face becomes an `m × n` grid, `m`
    /// along sides 0 and 2 and `n` along sides 1 and 3 (from the UV labels).
    Grid(HashMap<u32, (usize, usize)>),
    /// Every other case: every side of every face is split into `k` pieces;
    /// quads become `k × k` grids and other faces one grid per corner region
    /// around a centre vertex.
    PerSide(usize),
}

/// A boundary path with the points the grid needs flagged.
type Leg = Vec<(u32, bool)>;

/// The loop path of a face from corner `a` to the next corner `b`.
fn side_path(cage: &Cage, face: u32, a: u32, b: u32) -> Vec<u32> {
    let f = cage.raw_face(face).expect("live face");
    let vertices = f.raw_vertices();
    let n = vertices.len();
    let start = vertices
        .iter()
        .position(|&v| v == a)
        .expect("corner on loop");
    let mut path = vec![a];
    let mut i = start;
    loop {
        i = (i + 1) % n;
        path.push(vertices[i]);
        if vertices[i] == b {
            break;
        }
    }
    path
}

/// The arc-length parameters of a path's vertices, in [0, 1].
fn path_params(cage: &Cage, path: &[u32]) -> Vec<f64> {
    let mut cumulative = vec![0.0];
    for pair in path.windows(2) {
        let d = cage
            .position_of(pair[0])
            .distance_to(cage.position_of(pair[1]));
        cumulative.push(cumulative.last().expect("non-empty") + d);
    }
    let total = *cumulative.last().expect("non-empty");
    if total > 0.0 {
        cumulative.iter().map(|c| c / total).collect()
    } else {
        let last = (path.len() - 1) as f64;
        (0..path.len()).map(|i| i as f64 / last).collect()
    }
}

const PARAM_TOLERANCE: f64 = 1e-9;

/// Makes sure a vertex exists on the side path at each fraction, splitting
/// the side's edges where needed.
fn ensure_fractions(
    cage: &mut Cage,
    pieces: &mut Pieces,
    face: u32,
    a: u32,
    b: u32,
    fractions: &[f64],
) {
    for &fraction in fractions {
        let path = side_path(cage, face, a, b);
        let params = path_params(cage, &path);
        if params
            .iter()
            .any(|p| (p - fraction).abs() <= PARAM_TOLERANCE)
        {
            continue;
        }
        let i = params
            .windows(2)
            .position(|w| w[0] < fraction && fraction < w[1])
            .expect("the fraction lies inside the side");
        let local = (fraction - params[i]) / (params[i + 1] - params[i]);
        let edge = cage.find_edge(path[i], path[i + 1]).expect("side edge");
        pieces.split(cage, edge, path[i], local);
    }
}

/// The side path with the wanted fractions flagged as required.
fn leg(cage: &Cage, face: u32, a: u32, b: u32, fractions: &[f64]) -> Leg {
    let path = side_path(cage, face, a, b);
    let params = path_params(cage, &path);
    path.iter()
        .zip(&params)
        .enumerate()
        .map(|(i, (&v, &p))| {
            let required = i == 0
                || i + 1 == path.len()
                || fractions.iter().any(|f| (f - p).abs() <= PARAM_TOLERANCE);
            (v, required)
        })
        .collect()
}

fn reversed(leg: &Leg) -> Leg {
    leg.iter().rev().copied().collect()
}

/// The indices of the required points of a leg.
fn required(leg: &Leg) -> Vec<usize> {
    leg.iter()
        .enumerate()
        .filter(|(_, (_, r))| *r)
        .map(|(i, _)| i)
        .collect()
}

/// Builds the cells of a four-legged region (legs: q0→q1, q1→q2, q3→q2,
/// q0→q3) as a grid whose lines end at the required leg points; leg points
/// that are not required stay on the cell loops as T-junctions. Interior
/// lattice points come from the Coons patch of the four legs. Returns the
/// new faces.
fn grid_region(cage: &mut Cage, legs: [Leg; 4], created: &mut Vec<u32>) -> Vec<u32> {
    let r: Vec<Vec<usize>> = legs.iter().map(required).collect();
    let m = r[0].len() - 1;
    let n = r[1].len() - 1;
    debug_assert_eq!(r[2].len() - 1, m);
    debug_assert_eq!(r[3].len() - 1, n);
    let at = |leg: usize, k: usize| legs[leg][r[leg][k]].0;
    let mut lattice = vec![vec![0u32; n + 1]; m + 1];
    for (i, column) in lattice.iter_mut().enumerate() {
        column[0] = at(0, i);
        column[n] = at(2, i);
    }
    for j in 0..=n {
        lattice[0][j] = at(3, j);
        lattice[m][j] = at(1, j);
    }
    let p = |cage: &Cage, v: u32| cage.position_of(v).as_vector();
    let corners = [
        p(cage, lattice[0][0]),
        p(cage, lattice[m][0]),
        p(cage, lattice[m][n]),
        p(cage, lattice[0][n]),
    ];
    for i in 1..m {
        for j in 1..n {
            let u = i as f64 / m as f64;
            let v = j as f64 / n as f64;
            let bottom = p(cage, lattice[i][0]);
            let top = p(cage, lattice[i][n]);
            let left = p(cage, lattice[0][j]);
            let right = p(cage, lattice[m][j]);
            let bilinear = corners[0] * ((1.0 - u) * (1.0 - v))
                + corners[1] * (u * (1.0 - v))
                + corners[2] * (u * v)
                + corners[3] * ((1.0 - u) * v);
            let point = bottom * (1.0 - v) + top * v + left * (1.0 - u) + right * u - bilinear;
            let vertex = cage.push_vertex(point.as_point());
            created.push(vertex);
            lattice[i][j] = vertex;
        }
    }
    // The points of a leg strictly between two consecutive required ones.
    let between = |leg: usize, k: usize| -> Vec<u32> {
        legs[leg][r[leg][k] + 1..r[leg][k + 1]]
            .iter()
            .map(|(v, _)| *v)
            .collect()
    };
    let mut faces = Vec::new();
    for i in 0..m {
        for j in 0..n {
            let mut vertices = vec![lattice[i][j]];
            let mut extras = Vec::new();
            if j == 0 {
                extras.extend(between(0, i));
                vertices.extend(between(0, i));
            }
            vertices.push(lattice[i + 1][j]);
            if i + 1 == m {
                extras.extend(between(1, j));
                vertices.extend(between(1, j));
            }
            vertices.push(lattice[i + 1][j + 1]);
            if j + 1 == n {
                let mut top = between(2, i);
                top.reverse();
                extras.extend(top.iter().copied());
                vertices.extend(top);
            }
            vertices.push(lattice[i][j + 1]);
            if i == 0 {
                let mut left = between(3, j);
                left.reverse();
                extras.extend(left.iter().copied());
                vertices.extend(left);
            }
            let face = cage.push_face_loop(&vertices);
            cage.set_t_junctions(face, extras);
            faces.push(face);
        }
    }
    faces
}

fn fractions(count: usize) -> Vec<f64> {
    (1..count).map(|i| i as f64 / count as f64).collect()
}

/// Subdivides the selected faces (§6.6). Returns the new vertices.
pub(crate) fn subdivide(cage: &mut Cage, faces: &[u32], plan: &SubdividePlan) -> Vec<u32> {
    // Corners and per-side fractions, fixed before anything is split.
    let corners: Vec<(u32, Vec<u32>)> = faces
        .iter()
        .map(|&f| (f, cage.raw_face(f).expect("live").raw_corners()))
        .collect();
    let side_fractions = |face: u32, corner_count: usize, side: usize| -> Vec<f64> {
        match plan {
            SubdividePlan::Grid(counts) => {
                let (m, n) = counts[&face];
                fractions(if side.is_multiple_of(2) { m } else { n })
            }
            SubdividePlan::PerSide(k) => {
                let mut f = fractions(*k);
                if corner_count != 4 && !f.iter().any(|x| (x - 0.5).abs() <= PARAM_TOLERANCE) {
                    f.push(0.5);
                    f.sort_by(f64::total_cmp);
                }
                f
            }
        }
    };
    let mut pieces = Pieces::default();
    for (face, c) in &corners {
        let n = c.len();
        for s in 0..n {
            let wanted = side_fractions(*face, n, s);
            ensure_fractions(cage, &mut pieces, *face, c[s], c[(s + 1) % n], &wanted);
        }
    }
    let mut created = pieces.created.clone();
    let mut rebuilt: HashSet<u32> = HashSet::new();
    for (face, c) in &corners {
        let n = c.len();
        let legs: Vec<Leg> = (0..n)
            .map(|s| {
                let wanted = side_fractions(*face, n, s);
                leg(cage, *face, c[s], c[(s + 1) % n], &wanted)
            })
            .collect();
        cage.remove_face(*face);
        if n == 4 {
            let new = grid_region(
                cage,
                [
                    legs[0].clone(),
                    legs[1].clone(),
                    reversed(&legs[2]),
                    reversed(&legs[3]),
                ],
                &mut created,
            );
            rebuilt.extend(new);
            continue;
        }
        // Corner regions around a centre vertex: region j has corners
        // c_j, m_j (middle of side j), the centre, m_{j-1}.
        let centre_point = centroid(c.iter().map(|&v| cage.position_of(v)));
        let centre = cage.push_vertex(centre_point);
        created.push(centre);
        let halves: Vec<(Leg, Leg)> = legs
            .iter()
            .map(|l| {
                let params = path_params(cage, &l.iter().map(|(v, _)| *v).collect::<Vec<_>>());
                let mid = params
                    .iter()
                    .position(|p| (p - 0.5).abs() <= PARAM_TOLERANCE)
                    .expect("the side middle exists");
                let mut first: Leg = l[..=mid].to_vec();
                let mut second: Leg = l[mid..].to_vec();
                first.last_mut().expect("non-empty").1 = true;
                second.first_mut().expect("non-empty").1 = true;
                (first, second)
            })
            .collect();
        let a = required(&halves[0].0).len() - 1;
        // Spokes from the centre to each side middle.
        let spokes: Vec<Leg> = halves
            .iter()
            .map(|(first, _)| {
                let middle = first.last().expect("non-empty").0;
                let target = cage.position_of(middle);
                let mut spoke = vec![(centre, true)];
                for step in 1..a {
                    let t = step as f64 / a as f64;
                    let point = centre_point + (target - centre_point) * t;
                    let v = cage.push_vertex(point);
                    created.push(v);
                    spoke.push((v, true));
                }
                spoke.push((middle, true));
                spoke
            })
            .collect();
        for j in 0..n {
            let previous = (j + n - 1) % n;
            let new = grid_region(
                cage,
                [
                    halves[j].0.clone(),
                    reversed(&spokes[j]),
                    reversed(&spokes[previous]),
                    reversed(&halves[previous].1),
                ],
                &mut created,
            );
            rebuilt.extend(new);
        }
    }
    pieces.mark_t_junctions(cage, &rebuilt);
    created
}

// ---------------------------------------------------------------------------
// Soft modification (§6.3)
// ---------------------------------------------------------------------------

/// The soft-modification curve at the normalised distance `t` in [0, 1]: a
/// smooth cubic falloff, 1 at `t = 0`, 0.25 at `t = 0.5` and 0 at `t = 1`.
/// With `s = 2t`: for `t < 0.5`, `u = 1 − s` and
/// `f = 1.5 · (2u³/3 + 2u²s + us² + s³/6)`; otherwise `f = 1.5 · (2 − s)³ / 6`.
fn soft_curve(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    let s = 2.0 * t;
    if t < 0.5 {
        let u = 1.0 - s;
        1.5 * (2.0 * u.powi(3) / 3.0 + 2.0 * u * u * s + u * s * s + s.powi(3) / 6.0)
    } else {
        1.5 * (2.0 - s).powi(3) / 6.0
    }
}

/// The factor of a vertex at distance `d` from the selection in a region of
/// size `size`: the curve at `d / size` (1 when `|d| ≤ 1e-6`), then the
/// weight. A weight with `|w| ≥ 1e-6` changes a factor that is not within
/// 1e-6 of 1: a negative weight scales it by `1 + w`, a positive weight
/// moves it towards 1 by `w · (1 − f)`.
fn soft_factor(d: f64, size: f64, weight: f64) -> f64 {
    let f = if d.abs() <= 1e-6 || size <= 0.0 {
        1.0
    } else {
        soft_curve(d / size)
    };
    if weight.abs() < 1e-6 || (f - 1.0).abs() <= 1e-6 {
        f
    } else if weight < 0.0 {
        f * (1.0 + weight)
    } else {
        f + weight * (1.0 - f)
    }
}

/// The shortest distance from the selection to every vertex along cage
/// edges, each edge weighted by its straight-line length, up to `limit`.
fn edge_path_distances(cage: &Cage, selected: &[u32], limit: f64) -> HashMap<u32, f64> {
    let mut best: HashMap<u32, f64> = selected.iter().map(|&v| (v, 0.0)).collect();
    let mut open: Vec<(f64, u32)> = selected.iter().map(|&v| (0.0, v)).collect();
    while let Some(at) = open
        .iter()
        .enumerate()
        .min_by(|a, b| a.1.0.total_cmp(&b.1.0))
        .map(|(i, _)| i)
    {
        let (d, v) = open.swap_remove(at);
        if best.get(&v).is_some_and(|&known| known < d) {
            continue;
        }
        let p = cage.position_of(v);
        for next in cage.raw_neighbours(v) {
            let nd = d + p.distance_to(cage.position_of(next));
            if nd > limit {
                continue;
            }
            if best.get(&next).is_none_or(|&known| nd < known) {
                best.insert(next, nd);
                open.push((nd, next));
            }
        }
    }
    best
}

/// The straight-line distance from `p` to the nearest selected vertex.
fn nearest_selected(cage: &Cage, selected: &[u32], p: Point3) -> f64 {
    selected
        .iter()
        .map(|&s| p.distance_to(cage.position_of(s)))
        .fold(f64::INFINITY, f64::min)
}

/// The factors of a region measured by straight-line distance to the
/// selection: the region's largest distance is the falloff size.
fn region_factors(
    cage: &Cage,
    selected: &[u32],
    region: impl IntoIterator<Item = u32>,
    weight: f64,
) -> HashMap<u32, f64> {
    let distances: HashMap<u32, f64> = region
        .into_iter()
        .map(|v| (v, nearest_selected(cage, selected, cage.position_of(v))))
        .collect();
    let size = distances.values().copied().fold(0.0, f64::max);
    distances
        .into_iter()
        .map(|(v, d)| (v, soft_factor(d, size, weight)))
        .collect()
}

/// The soft-modification factor of every affected vertex (§6.3): 1 on the
/// selection, falling to 0 at the edge of the region along the cubic curve
/// of [`soft_curve`], then adjusted by the weight ([`soft_factor`]). A
/// vertex reached from several selected vertices keeps the larger factor.
///
/// * `Distance`: the distance is the shortest path along cage edges (each
///   edge weighted by its length) and the region size is the given
///   distance; vertices farther away get no factor and do not move.
/// * `FaceCount`: the region grows from the selection by one ring of faces
///   per count; a vertex's distance is the straight-line distance to the
///   nearest selected vertex and the region size is the largest such
///   distance in the region.
/// * `RectangularFaceCount`: as `FaceCount`, but the region grows by the
///   length count along the selection's first edge direction and by the
///   width count across it.
pub(crate) fn soft_weights(
    cage: &Cage,
    selected: &[u32],
    mode: SoftModification,
    weight: f64,
) -> HashMap<u32, f64> {
    let mut out = match mode {
        SoftModification::Distance { distance } => edge_path_distances(cage, selected, distance)
            .into_iter()
            .map(|(v, d)| (v, soft_factor(d, distance, weight)))
            .collect(),
        SoftModification::FaceCount { face_count } => {
            let mut faces: HashSet<u32> = HashSet::new();
            let mut frontier: HashSet<u32> = selected.iter().copied().collect();
            let mut region: HashSet<u32> = frontier.clone();
            for _ in 0..face_count {
                let mut next = HashSet::new();
                for &v in &frontier {
                    for face in cage.raw_vertex_faces(v) {
                        if faces.insert(face) {
                            for &corner in cage.raw_face(face).expect("live").raw_vertices() {
                                if region.insert(corner) {
                                    next.insert(corner);
                                }
                            }
                        }
                    }
                }
                frontier = next;
            }
            region_factors(cage, selected, region, weight)
        }
        SoftModification::RectangularFaceCount { length, width } => {
            let region = rectangular_region(cage, selected, length, width);
            region_factors(cage, selected, region, weight)
        }
    };
    for &v in selected {
        out.insert(v, 1.0);
    }
    out
}

/// The vertices of the rectangular region: up to `length` steps along the
/// direction of the first selected vertex's first edge and `width` steps
/// across it.
fn rectangular_region(cage: &Cage, selected: &[u32], length: u32, width: u32) -> Vec<u32> {
    let mut steps: HashMap<u32, (u32, u32)> = selected.iter().map(|&v| (v, (0, 0))).collect();
    let Some(&first) = selected.first() else {
        return Vec::new();
    };
    let incident = cage.raw_vertex(first).expect("live").edges();
    let Some(first_edge) = incident.first() else {
        return selected.to_vec();
    };
    let e = cage.raw_edge(first_edge.index()).expect("live");
    let u = (cage.position_of(e.other(first)) - cage.position_of(first))
        .normalized_with(cw_math::Tolerance::GLOBAL);
    let mut queue: VecDeque<u32> = selected.iter().copied().collect();
    while let Some(v) = queue.pop_front() {
        let (du, dv) = steps[&v];
        for next in cage.raw_neighbours(v) {
            if steps.contains_key(&next) {
                continue;
            }
            let direction = cage.position_of(next) - cage.position_of(v);
            let along = direction.dot(u).abs();
            let across = (direction - u * direction.dot(u)).length();
            let step = if along >= across {
                (du + 1, dv)
            } else {
                (du, dv + 1)
            };
            if step.0 <= length && step.1 <= width {
                steps.insert(next, step);
                queue.push_back(next);
            }
        }
    }
    steps.into_keys().collect()
}

/// The rotation angle and unit axis of a rotation matrix (`rows` holds its
/// 3 × 3 rows); a zero angle gives the Z axis.
fn axis_angle(r: [[f64; 3]; 3]) -> (f64, Vector3) {
    let cos = ((r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0).clamp(-1.0, 1.0);
    let angle = cos.acos();
    let axis = Vector3::new(r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]);
    if axis.length() > 1e-12 {
        return (angle, axis * (1.0 / axis.length()));
    }
    if angle < 1e-12 {
        return (0.0, Vector3::Z);
    }
    // A half turn: the axis is the column of (R + I) / 2 with the largest
    // diagonal entry.
    let k = (0..3)
        .max_by(|&a, &b| r[a][a].total_cmp(&r[b][b]))
        .expect("three entries");
    let column = Vector3::new(
        (r[0][k] + if k == 0 { 1.0 } else { 0.0 }) / 2.0,
        (r[1][k] + if k == 1 { 1.0 } else { 0.0 }) / 2.0,
        (r[2][k] + if k == 2 { 1.0 } else { 0.0 }) / 2.0,
    );
    (angle, column * (1.0 / column.length()))
}

/// The matrix applied to a vertex with factor `f`: the full matrix when
/// `f ≥ 0.999999`; otherwise the translation, the rotation angle (about the
/// same axis) and each axis scale's change (`scale − 1`) are all scaled by
/// `f`. The matrix is read as translation · rotation · axis scales.
fn scaled_transform(matrix: &Matrix4, f: f64) -> Matrix4 {
    if f >= 0.999_999 {
        return *matrix;
    }
    let cell = |r: usize, c: usize| matrix.get_cell(r, c).expect("in range");
    let columns: [Vector3; 3] =
        std::array::from_fn(|c| Vector3::new(cell(0, c), cell(1, c), cell(2, c)));
    let scales: [f64; 3] = std::array::from_fn(|c| columns[c].length());
    let mut rotation = [[0.0; 3]; 3];
    for c in 0..3 {
        let unit = if scales[c] > 1e-300 {
            columns[c] * (1.0 / scales[c])
        } else {
            Vector3::new(
                f64::from(u8::from(c == 0)),
                f64::from(u8::from(c == 1)),
                f64::from(u8::from(c == 2)),
            )
        };
        rotation[0][c] = unit.x;
        rotation[1][c] = unit.y;
        rotation[2][c] = unit.z;
    }
    let (angle, axis) = axis_angle(rotation);
    let partial_rotation = Matrix4::rotation_about_unit_axis(angle * f, axis);
    let mut scale = Matrix4::IDENTITY;
    for (c, s) in scales.iter().enumerate() {
        scale.set_cell(c, c, 1.0 + f * (s - 1.0)).expect("in range");
    }
    let mut out = scale;
    out.transform_by(&partial_rotation);
    out.transform_by(&Matrix4::from_translation(matrix.translation() * f));
    out
}

/// The positions after a soft move: each affected vertex is mapped by the
/// matrix scaled by its factor ([`scaled_transform`]).
pub(crate) fn soft_moves(
    cage: &Cage,
    weights: &HashMap<u32, f64>,
    matrix: &Matrix4,
) -> HashMap<u32, Point3> {
    weights
        .iter()
        .map(|(&v, &w)| {
            let p = cage.position_of(v);
            (v, scaled_transform(matrix, w).transform_point(p))
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Snapping (§6.3 isObjectSnap)
// ---------------------------------------------------------------------------

/// The kind of a snap target; candidates are searched B-Rep first, then
/// mesh bodies, then sketch curves (§6.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum SnapKind {
    /// A visible B-Rep body.
    BRep,
    /// A visible mesh body.
    Mesh,
    /// A visible sketch's curves.
    Sketch,
}

/// A geometry the edited positions can snap to (§6.3). Positions are in
/// world space; a target that lives in an occurrence maps itself.
pub trait SnapTarget: std::fmt::Debug {
    /// The target kind.
    fn kind(&self) -> SnapKind;
    /// Whether the target is visible; hidden and suppressed bodies and
    /// invisible sketches are skipped.
    fn is_visible(&self) -> bool {
        true
    }
    /// For a B-Rep body: the form feature that produced it, if any. The
    /// bodies produced by the form feature being edited are never snap
    /// targets.
    fn form_feature(&self) -> Option<FormFeatureHandle> {
        None
    }
    /// The closest point to `query`, with the vector the offset displaces
    /// along (not renormalised): zero for a B-Rep body, the normal of the
    /// nearest triangle (mapped into world space) for a mesh body, the
    /// sketch plane normal (mapped into world space) for a sketch curve.
    fn closest_point(&self, query: Point3) -> Option<(Point3, Vector3)>;
    /// For a B-Rep target: the normal, evaluated at `query`, of the first
    /// face in body order whose closest point to `query` is `point` within
    /// the global tolerance.
    fn face_normal_through(&self, _point: Point3, _query: Point3) -> Option<Vector3> {
        None
    }
}

/// Snaps one position (§6.3): the closest candidate over the visible
/// targets in kind order (B-Rep bodies, mesh bodies, sketch curves, each in
/// the given order) wins, a later candidate only when strictly closer; there
/// is no distance limit. Targets produced by `edited_feature` are skipped. A
/// winning B-Rep body is recorded; a later mesh winner clears the record, a
/// sketch winner does not. With |offset| > 1e-6 the result is the winner
/// displaced by `offset` along its vector, which the recorded B-Rep body's
/// face normal through the winning point replaces when there is one. A
/// position with no candidate keeps its value.
pub(crate) fn snap(
    targets: &[&dyn SnapTarget],
    edited_feature: Option<FormFeatureHandle>,
    query: Point3,
    offset: f64,
) -> Point3 {
    let mut ordered: Vec<&dyn SnapTarget> = targets
        .iter()
        .copied()
        .filter(|t| t.is_visible())
        .filter(|t| edited_feature.is_none() || t.form_feature() != edited_feature)
        .collect();
    ordered.sort_by_key(|t| t.kind());
    let mut best: Option<(f64, Point3, Vector3)> = None;
    let mut brep: Option<&dyn SnapTarget> = None;
    for target in ordered {
        let Some((point, vector)) = target.closest_point(query) else {
            continue;
        };
        let d = point.distance_to(query);
        if best.as_ref().is_none_or(|(b, ..)| d < *b) {
            best = Some((d, point, vector));
            match target.kind() {
                SnapKind::BRep => brep = Some(target),
                SnapKind::Mesh => brep = None,
                SnapKind::Sketch => {}
            }
        }
    }
    let Some((_, point, mut vector)) = best else {
        return query;
    };
    if offset.abs() > 1e-6 {
        if let Some(target) = brep
            && let Some(normal) = target.face_normal_through(point, query)
        {
            vector = normal;
        }
        return point + vector * offset;
    }
    point
}

/// Orients a face's corners the way a face built from points orients
/// them, skipping the vertices in `oriented` and adding the rest to it:
/// for test grids put together face by face.
#[cfg(test)]
pub(crate) fn orient_built_face(cage: &mut Cage, corners: &[u32], oriented: &mut HashSet<u32>) {
    let n = corners.len();
    let edges: Vec<u32> = (0..n)
        .map(|i| {
            cage.find_edge(corners[i], corners[(i + 1) % n])
                .expect("a side edge")
        })
        .collect();
    let fresh: HashSet<u32> = corners
        .iter()
        .copied()
        .filter(|v| !oriented.contains(v))
        .collect();
    orient_face_corners(cage, corners, &edges, &fresh);
    oriented.extend(fresh);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An nx × ny flat quad grid; vertex (i, j) at (i, j, 0), each vertex
    /// oriented by the first face that has it.
    pub(crate) fn grid(nx: usize, ny: usize) -> (Cage, Vec<Vec<u32>>) {
        let mut cage = Cage::new();
        let ids: Vec<Vec<_>> = (0..=ny)
            .map(|j| {
                (0..=nx)
                    .map(|i| {
                        cage.add_vertex(Point3::new(i as f64, j as f64, 0.0))
                            .unwrap()
                    })
                    .collect()
            })
            .collect();
        let mut oriented = HashSet::new();
        for j in 0..ny {
            for i in 0..nx {
                let corners = [ids[j][i], ids[j][i + 1], ids[j + 1][i + 1], ids[j + 1][i]];
                cage.add_face(&corners).unwrap();
                let raw: Vec<u32> = corners.iter().map(|v| v.index()).collect();
                orient_built_face(&mut cage, &raw, &mut oriented);
            }
        }
        let raw = ids
            .iter()
            .map(|r| r.iter().map(|v| v.index()).collect())
            .collect();
        (cage, raw)
    }

    fn euler(cage: &Cage) -> i64 {
        cage.vertex_count() as i64 - cage.edge_count() as i64 + cage.face_count() as i64
    }

    fn every_edge_has_one_or_two_faces(cage: &Cage) -> bool {
        cage.edges().all(|e| (1..=2).contains(&e.faces().len()))
    }

    #[test]
    fn extrusion_adds_side_quads_and_moves_the_copy() {
        let (mut cage, v) = grid(2, 2);
        let face = cage.raw_vertex_faces(v[0][0])[0];
        let moved = extrude_faces(&mut cage, &[face], false);
        // One face extruded: 4 copies, 4 side quads.
        assert_eq!(moved.len(), 4);
        assert_eq!(cage.face_count(), 4 + 4);
        assert_eq!(cage.vertex_count(), 9 + 4);
        assert!(every_edge_has_one_or_two_faces(&cage));
        assert_eq!(euler(&cage), 1);
        // The extruded face no longer uses the original corner.
        assert!(cage.raw_vertex_faces(v[0][0]).len() == 2);
    }

    #[test]
    fn extruding_a_region_moves_its_interior_vertex_without_copying_it() {
        let (mut cage, v) = grid(2, 2);
        let faces = cage.live_face_indices();
        let moved = extrude_faces(&mut cage, &faces, false);
        // 8 boundary copies plus the interior vertex.
        assert_eq!(moved.len(), 9);
        assert!(moved.contains(&v[1][1]));
        assert_eq!(cage.face_count(), 4 + 8);
        assert!(every_edge_has_one_or_two_faces(&cage));
    }

    #[test]
    fn insert_edge_splits_the_faces_beside_the_chain() {
        let (mut cage, v) = grid(3, 2);
        // The middle row of horizontal edges between rows 0 and 1.
        let chain: Vec<u32> = (0..3)
            .map(|i| cage.find_edge(v[1][i], v[1][i + 1]).unwrap())
            .collect();
        let before = cage.face_count();
        let result =
            insert_edges(&mut cage, &chain, FormEdgeInsertionSide::Single, 0.5, false).unwrap();
        // Four split-off rail pieces and three inserted edges.
        assert_eq!(result.edges.len(), 7);
        assert_eq!(result.vertices.len(), 4);
        assert_eq!(cage.face_count(), before + 3);
        assert!(every_edge_has_one_or_two_faces(&cage));
        // Simple mode places the new knot at half the rail.
        for &p in &result.vertices {
            assert!(
                (cage.position_of(p).y - 1.5).abs() < 1e-12
                    || (cage.position_of(p).y - 0.5).abs() < 1e-12
            );
        }
        // Both sides: two rows of new edges at the same knot offset.
        let (mut cage, v) = grid(3, 2);
        let chain: Vec<u32> = (0..3)
            .map(|i| cage.find_edge(v[1][i], v[1][i + 1]).unwrap())
            .collect();
        let result =
            insert_edges(&mut cage, &chain, FormEdgeInsertionSide::Both, 0.25, true).unwrap();
        assert_eq!(result.edges.len(), 14);
        let ys: Vec<f64> = result
            .vertices
            .iter()
            .map(|&p| cage.position_of(p).y)
            .collect();
        // The two rows mirror each other about the chain, each between it and
        // the next row out.
        assert!(
            ys.iter()
                .all(|y| (0.0..1.0).contains(y) || (1.0..2.0).contains(y))
        );
        assert!(
            ys.iter()
                .all(|y| ys.iter().any(|z| (y + z - 2.0).abs() < 1e-12))
        );
        assert!(ys.iter().any(|&y| y < 1.0) && ys.iter().any(|&y| y > 1.0));
    }

    /// The lines of `expected` that `ours` lacks and the lines `ours` has
    /// beyond it, counted as multisets.
    fn line_differences(expected: &str, ours: &str) -> (Vec<String>, Vec<String>) {
        let mut missing: Vec<String> = Vec::new();
        let mut extra: Vec<String> = ours.lines().map(str::to_owned).collect();
        for line in expected.lines() {
            match extra.iter().position(|x| x == line) {
                Some(i) => {
                    extra.remove(i);
                }
                None => missing.push(line.to_owned()),
            }
        }
        (missing, extra)
    }

    /// Inserts beside the edges of row `y = 3` from `x = from` to `to` of the
    /// six-by-six plane and returns the
    /// description afterwards.
    fn plane6_insertion(from: u32, to: u32, distance: f64, exact: bool) -> String {
        let before = tsm::read_tsm(include_str!("../tests/data/plane6.tsm")).unwrap();
        let mut cage = tsm::decode_cage(&before).unwrap();
        let at = |cage: &Cage, x: u32| {
            cage.vertices()
                .find(|v| {
                    v.position()
                        .distance_to(Point3::new(f64::from(x), 3.0, 0.0))
                        < 1e-9
                })
                .unwrap()
                .id()
                .index()
        };
        let chain: Vec<u32> = (from..to)
            .map(|x| cage.find_edge(at(&cage, x), at(&cage, x + 1)).unwrap())
            .collect();
        insert_edges(
            &mut cage,
            &chain,
            FormEdgeInsertionSide::Single,
            distance,
            exact,
        )
        .unwrap();
        tsm::write_tsm(&tsm::encode_cage(&cage, &before))
    }

    /// Inserts beside the edge from `a` to `b` of a recorded box and returns
    /// the description afterwards.
    fn box_insertion(before: &str, a: [f64; 3], b: [f64; 3], distance: f64) -> String {
        let before = tsm::read_tsm(before).unwrap();
        let mut cage = tsm::decode_cage(&before).unwrap();
        let at = |cage: &Cage, p: [f64; 3]| {
            cage.vertices()
                .find(|v| v.position().distance_to(Point3::new(p[0], p[1], p[2])) < 1e-9)
                .unwrap()
                .id()
                .index()
        };
        let chain = [cage.find_edge(at(&cage, a), at(&cage, b)).unwrap()];
        insert_edges(
            &mut cage,
            &chain,
            FormEdgeInsertionSide::Single,
            distance,
            true,
        )
        .unwrap();
        tsm::write_tsm(&tsm::encode_cage(&cage, &before))
    }

    // Local record numbers and the edit counter depend on allocation order.
    // Identify vertices by their unique homogeneous coordinates, then compare
    // oriented face cycles including knot lengths and T-junctions.
    fn box_loops(text: &str) -> Vec<Vec<([i64; 4], u64, i32)>> {
        let surface = tsm::read_tsm(text).unwrap();
        let cage = tsm::decode_cage(&surface).unwrap();
        let mut positions = cage
            .grips()
            .map(|g| {
                let p = g.position();
                (
                    [p.x, p.y, p.z, g.weight()].map(|x| (x * 1e12).round() as i64),
                    g.record(),
                )
            })
            .collect::<Vec<_>>();
        positions.sort_unstable();
        assert!(positions.windows(2).all(|w| w[0].0 != w[1].0));
        let ids: std::collections::BTreeMap<_, _> =
            positions.iter().map(|(xyz, v)| (*v as i32, *xyz)).collect();
        let mut loops = vec![];
        for [start, _] in surface.faces.iter().flatten() {
            let mut ring = vec![];
            let mut h = *start;
            loop {
                let link = surface.links[h as usize].unwrap();
                let edge = surface.edges[link[5] as usize].unwrap();
                ring.push((ids[&link[3]], edge.1.to_bits(), link[6]));
                h = link[1];
                if h == *start {
                    break;
                }
                assert!(ring.len() < surface.links.len());
            }
            let first = ring.iter().enumerate().min_by_key(|(_, v)| **v).unwrap().0;
            ring.rotate_left(first);
            loops.push(ring);
        }
        loops.sort_unstable();
        loops
    }

    #[test]
    fn exact_insertion_on_a_box_matches_the_expected_topology_and_weights() {
        for (input, expected, x) in [
            (
                include_str!("../tests/data/box2.tsm"),
                include_str!("../tests/data/box2-one-edge-exact.tsm"),
                0.0,
            ),
            (
                include_str!("../tests/data/box3.tsm"),
                include_str!("../tests/data/box3-one-edge-exact.tsm"),
                1.0,
            ),
        ] {
            let ours = box_insertion(input, [x, 0.0, 1.0], [x + 1.0, 0.0, 1.0], 0.5);
            assert_eq!(box_loops(&ours), box_loops(expected));
        }
    }

    /// Simple insertion beside one edge matches the expected description
    /// line for line; only the surface's edit counter differs.
    #[test]
    fn simple_insertion_beside_one_edge_matches_the_expected_text() {
        let ours = plane6_insertion(2, 3, 0.5, false);
        let (missing, extra) = line_differences(
            include_str!("../tests/data/plane6-one-edge-simple.tsm"),
            &ours,
        );
        assert_eq!(missing, ["ver 156"]);
        assert_eq!(extra, ["ver 64"]);
    }

    /// Simple insertion across a whole row matches the expected description,
    /// the grip rows grown at the two split border vertices included; only
    /// the edit counter differs.
    #[test]
    fn simple_insertion_across_a_row_matches_the_expected_text() {
        let ours = plane6_insertion(0, 6, 0.5, false);
        let (missing, extra) = line_differences(
            include_str!("../tests/data/plane6-row-simple-half.tsm"),
            &ours,
        );
        assert_eq!(missing, ["ver 471"]);
        assert_eq!(extra, ["ver 64"]);
    }

    /// Exact insertion beside one edge refines the surface as expected:
    /// every link, edge, face, vertex and control point matches. Not
    /// yet written: the border edge sets (extension 100002) and the edit
    /// counter.
    #[test]
    fn exact_insertion_beside_one_edge_matches_the_expected_text() {
        let ours = plane6_insertion(2, 3, 0.5, true);
        let (missing, extra) = line_differences(
            include_str!("../tests/data/plane6-one-edge-exact-half.tsm"),
            &ours,
        );
        assert_eq!(
            missing,
            [
                "100002rset 0 EDGE_INDEX_TYPE",
                "100002rset 1 EDGE_INDEX_TYPE",
                "100002rset 2 EDGE_INDEX_TYPE 0 1 2 3 4 5 78 79 80 81 82 83",
                "100002rset 3 EDGE_INDEX_TYPE 36 37 38 39 40 41 42 43 44 45 46 47",
                "ver 185",
            ]
        );
        assert_eq!(extra, ["ver 64"]);
    }

    /// Exact insertion across a whole row refines the surface as expected,
    /// the grip rows grown at the two split border vertices included. Not
    /// yet written: the border edge sets (extension 100002) and the edit
    /// counter.
    #[test]
    fn exact_insertion_across_a_row_matches_the_expected_text() {
        let ours = plane6_insertion(0, 6, 0.5, true);
        let (missing, extra) = line_differences(
            include_str!("../tests/data/plane6-row-exact-half.tsm"),
            &ours,
        );
        assert_eq!(
            missing,
            [
                "100002rset 0 EDGE_INDEX_TYPE",
                "100002rset 1 EDGE_INDEX_TYPE",
                "100002rset 2 EDGE_INDEX_TYPE 0 1 2 3 4 5 78 79 80 81 82 83 95",
                "100002rset 3 EDGE_INDEX_TYPE 36 37 38 39 40 41 42 43 44 45 46 47 84",
                "ver 518",
            ]
        );
        assert_eq!(extra, ["ver 64"]);
    }

    #[test]
    fn insert_edge_marks_t_junctions_at_open_chain_ends() {
        let (mut cage, v) = grid(3, 2);
        let chain = [cage.find_edge(v[1][1], v[1][2]).unwrap()];
        let result =
            insert_edges(&mut cage, &chain, FormEdgeInsertionSide::Single, 1.0, false).unwrap();
        // The rail points sit inside the rails of the neighbouring faces.
        let t: usize = cage.faces().map(|f| f.t_junctions().len()).sum();
        assert_eq!(t, 2);
        assert_eq!(result.edges.len(), 3);
    }

    #[test]
    fn insert_edge_refuses_a_face_beside_two_chain_edges() {
        let (mut cage, v) = grid(2, 2);
        let chain = [
            cage.find_edge(v[0][0], v[0][1]).unwrap(),
            cage.find_edge(v[0][1], v[1][1]).unwrap(),
        ];
        let snapshot = cage.snapshot();
        assert!(insert_edges(&mut cage, &chain, FormEdgeInsertionSide::Both, 0.5, false).is_err());
        assert_eq!(cage, snapshot);
    }

    #[test]
    fn simple_point_insertion_joins_consecutive_points() {
        let (mut cage, v) = grid(1, 1);
        let bottom = cage.find_edge(v[0][0], v[0][1]).unwrap();
        let top = cage.find_edge(v[1][0], v[1][1]).unwrap();
        let result = insert_points_simple(
            &mut cage,
            &[
                PointLocation::Edge {
                    edge: bottom,
                    fraction: 0.5,
                },
                PointLocation::Edge {
                    edge: top,
                    fraction: 0.5,
                },
            ],
        );
        assert_eq!(result.vertices.len(), 2);
        assert_eq!(result.edges.len(), 1);
        assert_eq!(cage.face_count(), 2);
    }

    /// A unit quad with sides of intervals 2 (bottom), 5 (right), 2 (top)
    /// and 3 (left), and its four edges.
    fn measured_quad() -> (Cage, Vec<Vec<u32>>, [u32; 4]) {
        let (mut cage, v) = grid(1, 1);
        let bottom = cage.find_edge(v[0][0], v[0][1]).unwrap();
        let right = cage.find_edge(v[0][1], v[1][1]).unwrap();
        let top = cage.find_edge(v[1][0], v[1][1]).unwrap();
        let left = cage.find_edge(v[0][0], v[1][0]).unwrap();
        for (edge, value) in [(bottom, 2.0), (right, 5.0), (top, 2.0), (left, 3.0)] {
            cage.set_knot_interval(edge, value);
        }
        (cage, v, [bottom, right, top, left])
    }

    #[test]
    fn a_joining_edge_between_two_side_points_takes_the_mean_of_the_crossed_sides() {
        let (mut cage, _, [bottom, _, top, _]) = measured_quad();
        let result = insert_points_simple(
            &mut cage,
            &[
                PointLocation::Edge {
                    edge: bottom,
                    fraction: 0.5,
                },
                PointLocation::Edge {
                    edge: top,
                    fraction: 0.5,
                },
            ],
        );
        let joined = cage.raw_edge(result.edges[0]).unwrap().knot_interval();
        assert_eq!(joined, (5.0 + 3.0) * 0.5);
    }

    #[test]
    fn a_joining_edge_from_a_corner_takes_the_perimeter_over_the_corner_count() {
        let (mut cage, v, [_, _, top, _]) = measured_quad();
        let result = insert_points_simple(
            &mut cage,
            &[
                PointLocation::Vertex(v[0][0]),
                PointLocation::Edge {
                    edge: top,
                    fraction: 0.5,
                },
            ],
        );
        let joined = cage.raw_edge(result.edges[0]).unwrap().knot_interval();
        // 2 + 5 + (1 + 1) + 3 round the loop, over its four corners.
        assert_eq!(joined, 12.0 / 4.0);
    }

    #[test]
    fn exact_point_insertion_runs_around_the_ring_and_stops_at_parallel_edge() {
        let (mut cage, v) = grid(1, 3);
        let first = cage.find_edge(v[0][0], v[0][1]).unwrap();
        let result = insert_point_exact(&mut cage, first, 0.5, None).unwrap();
        assert_eq!(result.vertices.len(), 1);
        // The ring of 4 horizontal edges is cut, 3 faces split.
        assert_eq!(cage.face_count(), 6);
        assert_eq!(
            cage.faces().map(|f| f.t_junctions().len()).sum::<usize>(),
            0
        );
        let (mut cage, v) = grid(1, 3);
        let first = cage.find_edge(v[0][0], v[0][1]).unwrap();
        let parallel = cage.find_edge(v[1][0], v[1][1]).unwrap();
        insert_point_exact(&mut cage, first, 0.5, Some(parallel)).unwrap();
        assert_eq!(cage.face_count(), 4);
        // The cut ends inside the next face: a T-junction there.
        assert_eq!(
            cage.faces().map(|f| f.t_junctions().len()).sum::<usize>(),
            1
        );
        // A parallel edge off the ring is refused before anything is written.
        let (mut cage, v) = grid(1, 3);
        let first = cage.find_edge(v[0][0], v[0][1]).unwrap();
        let off = cage.find_edge(v[0][0], v[1][0]).unwrap();
        let snapshot = cage.snapshot();
        assert!(insert_point_exact(&mut cage, first, 0.5, Some(off)).is_err());
        assert_eq!(cage, snapshot);
    }

    #[test]
    fn grid_subdivision_splits_shared_edges_once() {
        let (mut cage, _) = grid(2, 1);
        let faces = cage.live_face_indices();
        let counts = faces.iter().map(|&f| (f, (2, 3))).collect();
        subdivide(&mut cage, &faces, &SubdividePlan::Grid(counts));
        assert_eq!(cage.face_count(), 12);
        assert!(every_edge_has_one_or_two_faces(&cage));
        assert_eq!(euler(&cage), 1);
        assert!(
            cage.faces()
                .all(|f| f.side_count() == 4 && f.t_junctions().is_empty())
        );
    }

    #[test]
    fn subdividing_one_face_leaves_t_junctions_in_its_neighbour() {
        let (mut cage, v) = grid(2, 1);
        let face = cage.raw_vertex_faces(v[0][0])[0];
        subdivide(&mut cage, &[face], &SubdividePlan::PerSide(2));
        assert_eq!(cage.face_count(), 5);
        let neighbour_t: usize = cage.faces().map(|f| f.t_junctions().len()).sum();
        assert_eq!(neighbour_t, 1);
        assert_eq!(euler(&cage), 1);
    }

    #[test]
    fn star_subdivision_builds_corner_regions() {
        let mut cage = Cage::new();
        let v: Vec<_> = [(0.0, 0.0), (2.0, 0.0), (1.0, 2.0)]
            .iter()
            .map(|&(x, y)| cage.add_vertex(Point3::new(x, y, 0.0)).unwrap())
            .collect();
        let f = cage.add_face(&v).unwrap();
        subdivide(&mut cage, &[f.index()], &SubdividePlan::PerSide(2));
        // Catmull-Clark style: three quads.
        assert_eq!(cage.face_count(), 3);
        assert!(cage.faces().all(|f| f.side_count() == 4));
        // k = 3 adds the side middles: three 2×2 corner grids.
        let mut cage = Cage::new();
        let v: Vec<_> = [(0.0, 0.0), (2.0, 0.0), (1.0, 2.0)]
            .iter()
            .map(|&(x, y)| cage.add_vertex(Point3::new(x, y, 0.0)).unwrap())
            .collect();
        let f = cage.add_face(&v).unwrap();
        subdivide(&mut cage, &[f.index()], &SubdividePlan::PerSide(3));
        assert_eq!(cage.face_count(), 12);
        assert!(every_edge_has_one_or_two_faces(&cage));
        assert_eq!(euler(&cage), 1);
    }

    #[test]
    fn soft_weights_fall_off_with_distance() {
        // The curve: 1, 0.25 and 0 at t = 0, 0.5 and 1, smooth in between.
        assert_eq!(soft_curve(0.0), 1.0);
        assert!((soft_curve(0.5) - 0.25).abs() < 1e-15);
        assert_eq!(soft_curve(1.0), 0.0);
        assert!((soft_curve(0.75) - 0.031_25).abs() < 1e-15);
        assert!((soft_curve(0.5 - 1e-9) - 0.25).abs() < 1e-8);
        let (cage, v) = grid(4, 1);
        // Distance mode: shortest edge paths, size = the distance.
        let weights = soft_weights(
            &cage,
            &[v[0][0]],
            SoftModification::Distance { distance: 2.0 },
            0.0,
        );
        assert_eq!(weights[&v[0][0]], 1.0);
        assert!((weights[&v[0][1]] - 0.25).abs() < 1e-15);
        assert!((weights[&v[1][0]] - 0.25).abs() < 1e-15);
        // The diagonal neighbour is two edges away: at the region's edge.
        assert_eq!(weights[&v[1][1]], 0.0);
        assert_eq!(weights[&v[0][2]], 0.0);
        assert!(!weights.contains_key(&v[0][3]));
        // Weights: a negative weight scales, a positive one pulls towards 1.
        let weighted = |w: f64| {
            soft_weights(
                &cage,
                &[v[0][0]],
                SoftModification::Distance { distance: 2.0 },
                w,
            )
        };
        assert!((weighted(-0.5)[&v[0][1]] - 0.125).abs() < 1e-15);
        assert!((weighted(0.5)[&v[0][1]] - 0.625).abs() < 1e-15);
        assert_eq!(weighted(0.5)[&v[0][0]], 1.0);
        assert_eq!(weighted(1e-7)[&v[0][1]], 0.25);
        // Face-count mode: one ring of faces, straight-line distances, size
        // = the largest distance in the region.
        let rings = soft_weights(
            &cage,
            &[v[0][0]],
            SoftModification::FaceCount { face_count: 1 },
            0.0,
        );
        assert_eq!(rings.len(), 4);
        assert_eq!(rings[&v[1][1]], 0.0);
        assert!((rings[&v[0][1]] - soft_curve(1.0 / 2f64.sqrt())).abs() < 1e-15);
        assert!(!rings.contains_key(&v[0][2]));
        let rings = soft_weights(
            &cage,
            &[v[0][0]],
            SoftModification::FaceCount { face_count: 2 },
            0.0,
        );
        assert!(rings.contains_key(&v[0][2]));
        assert!((rings[&v[0][1]] - soft_curve(1.0 / 5f64.sqrt())).abs() < 1e-15);
        let rect = soft_weights(
            &cage,
            &[v[0][0]],
            SoftModification::RectangularFaceCount {
                length: 2,
                width: 1,
            },
            0.0,
        );
        assert!(rect.contains_key(&v[0][2]));
        assert!(!rect.contains_key(&v[0][3]));
    }

    #[test]
    fn soft_moves_scale_translation_rotation_and_scale_by_the_factor() {
        let point = Point3::new(1.0, 0.0, 0.0);
        let half = |m: &Matrix4| scaled_transform(m, 0.5).transform_point(point);
        let near = |a: Point3, b: Point3| a.distance_to(b) < 1e-12;
        let shift = Matrix4::from_translation(Vector3::new(0.0, 0.0, 2.0));
        assert!(near(half(&shift), Point3::new(1.0, 0.0, 1.0)));
        let quarter = Matrix4::rotation_about_unit_axis(std::f64::consts::FRAC_PI_2, Vector3::Z);
        let eighth = std::f64::consts::FRAC_PI_4;
        assert!(near(
            half(&quarter),
            Point3::new(eighth.cos(), eighth.sin(), 0.0)
        ));
        let mut scale = Matrix4::IDENTITY;
        scale.set_cell(0, 0, 3.0).unwrap();
        assert!(near(half(&scale), Point3::new(2.0, 0.0, 0.0)));
        // A factor of (nearly) 1 is the full matrix.
        assert_eq!(scaled_transform(&quarter, 0.999_999_5), quarter);
    }

    #[derive(Debug)]
    struct PlaneTarget {
        z: f64,
        kind: SnapKind,
        feature: Option<FormFeatureHandle>,
    }

    fn plane(z: f64, kind: SnapKind) -> PlaneTarget {
        PlaneTarget {
            z,
            kind,
            feature: None,
        }
    }

    impl SnapTarget for PlaneTarget {
        fn kind(&self) -> SnapKind {
            self.kind
        }
        fn form_feature(&self) -> Option<FormFeatureHandle> {
            self.feature
        }
        fn closest_point(&self, q: Point3) -> Option<(Point3, Vector3)> {
            // B-Rep hits carry no vector; a mesh hit carries its triangle
            // normal and a sketch hit its plane normal (both +Z here, scaled
            // to show they are not renormalised).
            let vector = match self.kind {
                SnapKind::BRep => Vector3::ZERO,
                SnapKind::Mesh | SnapKind::Sketch => Vector3::new(0.0, 0.0, 2.0),
            };
            Some((Point3::new(q.x, q.y, self.z), vector))
        }
        fn face_normal_through(&self, _p: Point3, _q: Point3) -> Option<Vector3> {
            Some(Vector3::Z)
        }
    }

    #[test]
    fn snapping_prefers_the_strictly_closer_and_earlier_kind() {
        let brep = plane(1.0, SnapKind::BRep);
        let mesh = plane(-1.0, SnapKind::Mesh);
        // An exact tie: the B-Rep candidate comes first and wins.
        let p = snap(&[&mesh, &brep], None, Point3::ORIGIN, 0.0);
        assert_eq!(p, Point3::new(0.0, 0.0, 1.0));
        // A mesh hit is displaced along its (not renormalised) triangle
        // normal, and clears the recorded B-Rep body.
        let close_mesh = plane(-0.5, SnapKind::Mesh);
        let p = snap(&[&brep, &close_mesh], None, Point3::ORIGIN, 0.25);
        assert_eq!(p, Point3::new(0.0, 0.0, 0.0));
        // A B-Rep hit is displaced along the face normal through it.
        let p = snap(&[&brep], None, Point3::ORIGIN, 0.25);
        assert_eq!(p, Point3::new(0.0, 0.0, 1.25));
        // A sketch winner keeps the recorded B-Rep body: its face normal
        // replaces the sketch vector.
        let close_sketch = plane(0.5, SnapKind::Sketch);
        let p = snap(&[&brep, &close_sketch], None, Point3::ORIGIN, 0.25);
        assert_eq!(p, Point3::new(0.0, 0.0, 0.75));
        // Alone, a sketch hit moves along its plane normal.
        let p = snap(&[&close_sketch], None, Point3::ORIGIN, 0.25);
        assert_eq!(p, Point3::new(0.0, 0.0, 1.0));
        // An offset of at most 1e-6 displaces nothing.
        let p = snap(&[&close_sketch], None, Point3::ORIGIN, 1e-6);
        assert_eq!(p, Point3::new(0.0, 0.0, 0.5));
        // The bodies of the edited form feature are never targets.
        let feature = FormFeatureHandle::new(7);
        let own = PlaneTarget {
            feature: Some(feature),
            ..plane(0.1, SnapKind::BRep)
        };
        let p = snap(&[&own, &brep], Some(feature), Point3::ORIGIN, 0.0);
        assert_eq!(p, Point3::new(0.0, 0.0, 1.0));
        let p = snap(&[&own, &brep], None, Point3::ORIGIN, 0.0);
        assert_eq!(p, Point3::new(0.0, 0.0, 0.1));
    }
}
