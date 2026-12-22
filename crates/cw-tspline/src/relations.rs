//! Relationship walks over a cage (§6.2 `getRelatedEntities`) and the UV
//! orientation test (§6.1 `hasConsistentOrientation`).
//!
//! The functions work on raw slot indices of one cage; the manager resolves
//! the caller's handles to one body first. The inclusion rules follow the §6.2
//! working model; the exact reference rules are UNCERTAIN-17. Adjacency: two
//! vertices are neighbours when an edge joins them, two edges when they share
//! a vertex, two faces when they share an edge. Positions: a vertex's cage
//! position, an edge's midpoint, a face's centroid.

use std::collections::{HashMap, HashSet, VecDeque};

use cw_math::{Point3, Vector3};

use crate::cage::Cage;
use crate::enums::RelationshipType;
use crate::error::TsplineError;

/// The entity kind a relationship walk runs over.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    Face,
    Edge,
    Vertex,
}

/// The cosine a directional step must beat: a neighbour counts as "one step
/// along the axis" only when its direction is within 45° of the axis.
const DIRECTIONAL_COSINE: f64 = std::f64::consts::FRAC_1_SQRT_2;

fn kind_error(message: &str) -> TsplineError {
    TsplineError::validation_message(message)
}

/// The neighbours of an element of the given kind, in a deterministic order.
fn neighbours(cage: &Cage, kind: Kind, element: u32) -> Vec<u32> {
    match kind {
        Kind::Vertex => cage.raw_neighbours(element),
        Kind::Edge => {
            let e = cage.raw_edge(element).expect("live edge");
            let mut out = Vec::new();
            for vertex in [e.start().index(), e.end().index()] {
                for other in cage.raw_vertex(vertex).expect("live").edges() {
                    let other = other.index();
                    if other != element && !out.contains(&other) {
                        out.push(other);
                    }
                }
            }
            out
        }
        Kind::Face => {
            let f = cage.raw_face(element).expect("live face");
            let mut out = Vec::new();
            for &edge in f.raw_edges() {
                for face in cage.raw_edge(edge).expect("live").faces() {
                    let face = face.index();
                    if face != element && !out.contains(&face) {
                        out.push(face);
                    }
                }
            }
            out
        }
    }
}

fn position(cage: &Cage, kind: Kind, element: u32) -> Point3 {
    match kind {
        Kind::Vertex => cage.position_of(element),
        Kind::Edge => cage.edge_midpoint(element),
        Kind::Face => cage.face_centroid(element),
    }
}

fn live(cage: &Cage, kind: Kind) -> Vec<u32> {
    match kind {
        Kind::Vertex => cage.live_vertex_indices(),
        Kind::Edge => cage.live_edge_indices(),
        Kind::Face => cage.live_face_indices(),
    }
}

/// Appends the items not yet in `out`.
fn extend_unique(out: &mut Vec<u32>, items: impl IntoIterator<Item = u32>) {
    for item in items {
        if !out.contains(&item) {
            out.push(item);
        }
    }
}

/// The edge opposite `edge` across a face whose boundary has four sides, or
/// `None` when the face is not a plain quad loop.
fn opposite_in_face(cage: &Cage, face: u32, edge: u32) -> Option<u32> {
    let f = cage.raw_face(face).expect("live face");
    let edges = f.raw_edges();
    if edges.len() != 4 || !f.raw_t_junctions().is_empty() {
        return None;
    }
    let at = edges.iter().position(|&e| e == edge)?;
    Some(edges[(at + 2) % 4])
}

/// The ring neighbours of an edge: the opposite edges across its quad faces.
fn ring_neighbours(cage: &Cage, edge: u32) -> Vec<u32> {
    cage.raw_edge(edge)
        .expect("live edge")
        .faces()
        .into_iter()
        .filter_map(|f| opposite_in_face(cage, f.index(), edge))
        .collect()
}

/// The full ring through an edge: walk across quads to the opposite edges in
/// both directions until the walk leaves the quads, reaches the boundary or
/// comes back.
pub(crate) fn edge_ring(cage: &Cage, edge: u32) -> Vec<u32> {
    let mut ring = vec![edge];
    for start_face in cage.raw_edge(edge).expect("live").faces() {
        let mut current = edge;
        let mut face = start_face.index();
        while let Some(next) = opposite_in_face(cage, face, current) {
            if ring.contains(&next) {
                break;
            }
            ring.push(next);
            let Some(other) = cage
                .raw_edge(next)
                .expect("live")
                .faces()
                .into_iter()
                .map(|f| f.index())
                .find(|&f| f != face)
            else {
                break;
            };
            current = next;
            face = other;
        }
    }
    ring
}

/// The edge that continues `edge` straight through `vertex`, if the vertex
/// is regular: an interior vertex of valence 4 continues to the one incident
/// edge that shares no face with `edge`; a boundary edge continues along the
/// boundary when the vertex has exactly two boundary edges.
fn loop_continuation(cage: &Cage, edge: u32, vertex: u32) -> Option<u32> {
    let v = cage.raw_vertex(vertex).expect("live vertex");
    let incident: Vec<u32> = v.edges().iter().map(|e| e.index()).collect();
    let is_boundary = |e: u32| cage.raw_edge(e).expect("live").faces().len() < 2;
    if is_boundary(edge) {
        let boundary: Vec<u32> = incident.iter().copied().filter(|&e| is_boundary(e)).collect();
        return (boundary.len() == 2)
            .then(|| boundary.into_iter().find(|&e| e != edge))
            .flatten();
    }
    if incident.len() != 4 || incident.iter().any(|&e| is_boundary(e)) {
        return None;
    }
    let faces_of = |e: u32| -> Vec<u32> {
        cage.raw_edge(e)
            .expect("live")
            .faces()
            .into_iter()
            .map(|f| f.index())
            .collect()
    };
    let own = faces_of(edge);
    let candidates: Vec<u32> = incident
        .into_iter()
        .filter(|&e| e != edge && faces_of(e).iter().all(|f| !own.contains(f)))
        .collect();
    (candidates.len() == 1).then(|| candidates[0])
}

/// The full edge loop through an edge, walking straight through regular
/// vertices in both directions.
pub(crate) fn edge_loop(cage: &Cage, edge: u32) -> Vec<u32> {
    let e = cage.raw_edge(edge).expect("live edge");
    let mut result = vec![edge];
    for start_vertex in [e.end().index(), e.start().index()] {
        let mut current = edge;
        let mut vertex = start_vertex;
        while let Some(next) = loop_continuation(cage, current, vertex) {
            if result.contains(&next) {
                break;
            }
            result.push(next);
            vertex = cage.raw_edge(next).expect("live").other(vertex);
            current = next;
        }
    }
    result
}

/// The face loop through two adjacent quads: across the shared edge and on
/// through the opposite edges, in both directions.
fn face_loop(cage: &Cage, a: u32, shared: u32) -> Vec<u32> {
    let mut result = vec![a];
    // Walk from `a` across `shared`, and from `a` across its opposite edge.
    let starts = [Some(shared), opposite_in_face(cage, a, shared)];
    for start in starts.into_iter().flatten() {
        let mut face = a;
        let mut crossing = start;
        loop {
            let Some(next) = cage
                .raw_edge(crossing)
                .expect("live")
                .faces()
                .into_iter()
                .map(|f| f.index())
                .find(|&f| f != face)
            else {
                break;
            };
            if result.contains(&next) {
                break;
            }
            result.push(next);
            let Some(opposite) = opposite_in_face(cage, next, crossing) else {
                break;
            };
            face = next;
            crossing = opposite;
        }
    }
    result
}

/// Breadth-first shortest path between two elements of the kind's adjacency
/// graph, endpoints included; `None` when they are not connected.
fn shortest_path(cage: &Cage, kind: Kind, from: u32, to: u32) -> Option<Vec<u32>> {
    let mut previous: HashMap<u32, u32> = HashMap::new();
    let mut queue = VecDeque::from([from]);
    let mut seen = HashSet::from([from]);
    while let Some(current) = queue.pop_front() {
        if current == to {
            let mut path = vec![to];
            let mut at = to;
            while let Some(&p) = previous.get(&at) {
                path.push(p);
                at = p;
            }
            path.reverse();
            return Some(path);
        }
        for next in neighbours(cage, kind, current) {
            if seen.insert(next) {
                previous.insert(next, current);
                queue.push_back(next);
            }
        }
    }
    None
}

/// The directional step of one element: the neighbour whose direction is
/// closest to the axis, if it is within 45°.
fn step(cage: &Cage, kind: Kind, element: u32, axis: Vector3) -> Option<u32> {
    let here = position(cage, kind, element);
    let candidates = match kind {
        Kind::Edge => ring_neighbours(cage, element),
        _ => neighbours(cage, kind, element),
    };
    let mut best: Option<(f64, u32)> = None;
    for candidate in candidates {
        let direction = position(cage, kind, candidate) - here;
        let length = direction.length();
        if length == 0.0 {
            continue;
        }
        let cosine = direction.dot(axis) / length;
        if cosine > DIRECTIONAL_COSINE && best.is_none_or(|(b, _)| cosine > b) {
            best = Some((cosine, candidate));
        }
    }
    best.map(|(_, c)| c)
}

/// `getRelatedEntities` over one cage (§6.2). `inputs` are deduplicated raw
/// indices of one kind, in the caller's order; `x_axis` and `y_axis` are the
/// unit directions of the directional types. A relationship that does not
/// apply to the kind is code 3. The directional types return the inputs
/// unchanged when any element cannot step (§6.1).
pub(crate) fn related(
    cage: &Cage,
    kind: Kind,
    inputs: &[u32],
    relationship: RelationshipType,
    x_axis: Vector3,
    y_axis: Vector3,
) -> Result<Vec<u32>, TsplineError> {
    use RelationshipType as R;
    let in_set: HashSet<u32> = inputs.iter().copied().collect();
    let edges_only = |what: &str| -> Result<(), TsplineError> {
        if kind == Kind::Edge {
            Ok(())
        } else {
            Err(kind_error(&format!("{what} applies to edges only")))
        }
    };
    match relationship {
        R::Grow => {
            let mut out = inputs.to_vec();
            for &element in inputs {
                extend_unique(&mut out, neighbours(cage, kind, element));
            }
            Ok(out)
        }
        R::Shrink => Ok(inputs
            .iter()
            .copied()
            .filter(|&element| {
                neighbours(cage, kind, element)
                    .iter()
                    .all(|n| in_set.contains(n))
            })
            .collect()),
        R::Loop => {
            let mut out = Vec::new();
            match kind {
                Kind::Edge => {
                    for &edge in inputs {
                        extend_unique(&mut out, edge_loop(cage, edge));
                    }
                }
                Kind::Face => {
                    for &face in inputs {
                        let mut walked = false;
                        for &edge in cage.raw_face(face).expect("live").raw_edges() {
                            let across = cage
                                .raw_edge(edge)
                                .expect("live")
                                .faces()
                                .into_iter()
                                .map(|f| f.index())
                                .find(|&f| f != face);
                            if across.is_some_and(|f| in_set.contains(&f)) {
                                extend_unique(&mut out, face_loop(cage, face, edge));
                                walked = true;
                            }
                        }
                        if !walked {
                            extend_unique(&mut out, [face]);
                        }
                    }
                }
                Kind::Vertex => {
                    for &vertex in inputs {
                        let mut walked = false;
                        for edge in cage.raw_vertex(vertex).expect("live").edges() {
                            let e = cage.raw_edge(edge.index()).expect("live");
                            if in_set.contains(&e.other(vertex)) {
                                for piece in edge_loop(cage, edge.index()) {
                                    let p = cage.raw_edge(piece).expect("live");
                                    extend_unique(
                                        &mut out,
                                        [p.start().index(), p.end().index()],
                                    );
                                }
                                walked = true;
                            }
                        }
                        if !walked {
                            extend_unique(&mut out, [vertex]);
                        }
                    }
                }
            }
            Ok(out)
        }
        R::LoopGrow => {
            edges_only("LoopGrow")?;
            let mut out = inputs.to_vec();
            for &edge in inputs {
                let e = cage.raw_edge(edge).expect("live");
                for vertex in [e.start().index(), e.end().index()] {
                    let open_end = cage
                        .raw_vertex(vertex)
                        .expect("live")
                        .edges()
                        .iter()
                        .all(|x| x.index() == edge || !in_set.contains(&x.index()));
                    if open_end && let Some(next) = loop_continuation(cage, edge, vertex) {
                        extend_unique(&mut out, [next]);
                    }
                }
            }
            Ok(out)
        }
        R::LoopShrink => {
            edges_only("LoopShrink")?;
            Ok(inputs
                .iter()
                .copied()
                .filter(|&edge| {
                    let e = cage.raw_edge(edge).expect("live");
                    [e.start().index(), e.end().index()].iter().all(|&vertex| {
                        cage.raw_vertex(vertex)
                            .expect("live")
                            .edges()
                            .iter()
                            .any(|x| x.index() != edge && in_set.contains(&x.index()))
                    })
                })
                .collect())
        }
        R::NextX | R::NextY | R::PreviousX | R::PreviousY => {
            let axis = match relationship {
                R::NextX => x_axis,
                R::NextY => y_axis,
                R::PreviousX => -x_axis,
                _ => -y_axis,
            };
            let mut out = Vec::new();
            for &element in inputs {
                match step(cage, kind, element, axis) {
                    Some(next) => extend_unique(&mut out, [next]),
                    // The step cannot be validated: the inputs come back.
                    None => return Ok(inputs.to_vec()),
                }
            }
            Ok(out)
        }
        R::Ring => {
            edges_only("Ring")?;
            let mut out = Vec::new();
            for &edge in inputs {
                extend_unique(&mut out, edge_ring(cage, edge));
            }
            Ok(out)
        }
        R::RingGrow => {
            edges_only("RingGrow")?;
            let mut out = inputs.to_vec();
            for &edge in inputs {
                extend_unique(&mut out, ring_neighbours(cage, edge));
            }
            Ok(out)
        }
        R::RingShrink => {
            edges_only("RingShrink")?;
            Ok(inputs
                .iter()
                .copied()
                .filter(|&edge| {
                    let neighbours = ring_neighbours(cage, edge);
                    neighbours.len() == 2 && neighbours.iter().all(|n| in_set.contains(n))
                })
                .collect())
        }
        R::Invert => Ok(live(cage, kind)
            .into_iter()
            .filter(|e| !in_set.contains(e))
            .collect()),
        R::Range => {
            let mut out = vec![inputs[0]];
            for pair in inputs.windows(2) {
                match shortest_path(cage, kind, pair[0], pair[1]) {
                    Some(path) => extend_unique(&mut out, path),
                    None => return Ok(Vec::new()),
                }
            }
            Ok(out)
        }
        R::Feature => {
            if kind != Kind::Face {
                return Err(kind_error("Feature applies to faces only"));
            }
            let mut out = inputs.to_vec();
            let mut queue: VecDeque<u32> = inputs.iter().copied().collect();
            while let Some(face) = queue.pop_front() {
                for &edge in cage.raw_face(face).expect("live").raw_edges() {
                    let e = cage.raw_edge(edge).expect("live");
                    if e.is_creased() {
                        continue;
                    }
                    for next in e.faces() {
                        let next = next.index();
                        let quad = cage.raw_face(next).expect("live").side_count() == 4;
                        if quad && !out.contains(&next) {
                            out.push(next);
                            queue.push_back(next);
                        }
                    }
                }
            }
            Ok(out)
        }
    }
}

/// The side of a face an edge lies on (sides run corner to corner and may
/// hold T-junctions), and whether the face walks the edge from its start to
/// its end.
pub(crate) fn side_of_edge(cage: &Cage, face: u32, edge: u32) -> Option<(usize, bool)> {
    let f = cage.raw_face(face).expect("live face");
    let vertices = f.raw_vertices();
    let edges = f.raw_edges();
    let corners = f.raw_corners();
    let n = vertices.len();
    // Rotate the walk to start at the first corner.
    let start = vertices.iter().position(|v| *v == corners[0])?;
    let mut side = 0usize;
    for k in 0..n {
        let i = (start + k) % n;
        if k > 0 && corners.contains(&vertices[i]) {
            side += 1;
        }
        if edges[i] == edge {
            let e = cage.raw_edge(edge).expect("live");
            return Some((side, e.start().index() == vertices[i]));
        }
    }
    None
}

/// The UV labelling of a face set (§6.1 `hasConsistentOrientation`): for each
/// face an offset such that side `s` of the face runs along U exactly when
/// `(s + offset)` is even. The labelling propagates across shared edges: the
/// two faces must walk the shared edge in opposite directions and give it the
/// same direction class. `None` when a face is not a quad or the propagation
/// meets a contradiction.
pub(crate) fn uv_offsets(cage: &Cage, faces: &[u32]) -> Option<HashMap<u32, usize>> {
    if faces
        .iter()
        .any(|&f| cage.raw_face(f).expect("live").side_count() != 4)
    {
        return None;
    }
    let set: HashSet<u32> = faces.iter().copied().collect();
    let mut offsets: HashMap<u32, usize> = HashMap::new();
    for &seed in faces {
        if offsets.contains_key(&seed) {
            continue;
        }
        offsets.insert(seed, 0);
        let mut queue = VecDeque::from([seed]);
        while let Some(face) = queue.pop_front() {
            let offset = offsets[&face];
            for &edge in cage.raw_face(face).expect("live").raw_edges() {
                let (side_a, forward_a) = side_of_edge(cage, face, edge)?;
                for other in cage.raw_edge(edge).expect("live").faces() {
                    let other = other.index();
                    if other == face || !set.contains(&other) {
                        continue;
                    }
                    let (side_b, forward_b) = side_of_edge(cage, other, edge)?;
                    if forward_a == forward_b {
                        return None;
                    }
                    let class = (side_a + offset) % 2;
                    let wanted = (class + side_b) % 2;
                    match offsets.get(&other) {
                        Some(&existing) if existing != wanted => return None,
                        Some(_) => {}
                        None => {
                            offsets.insert(other, wanted);
                            queue.push_back(other);
                        }
                    }
                }
            }
        }
    }
    Some(offsets)
}

/// Whether every face is a quad and the set has a consistent UV mapping.
pub(crate) fn has_consistent_orientation(cage: &Cage, faces: &[u32]) -> bool {
    uv_offsets(cage, faces).is_some()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 4×3 flat quad grid; vertex (i, j) at (i, j, 0).
    fn grid(nx: usize, ny: usize) -> (Cage, Vec<Vec<u32>>) {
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
        for j in 0..ny {
            for i in 0..nx {
                cage.add_face(&[ids[j][i], ids[j][i + 1], ids[j + 1][i + 1], ids[j + 1][i]])
                    .unwrap();
            }
        }
        let raw = ids
            .iter()
            .map(|r| r.iter().map(|v| v.index()).collect())
            .collect();
        (cage, raw)
    }

    fn edge(cage: &Cage, a: u32, b: u32) -> u32 {
        cage.find_edge(a, b).unwrap()
    }

    fn run(cage: &Cage, kind: Kind, inputs: &[u32], r: RelationshipType) -> Vec<u32> {
        related(cage, kind, inputs, r, Vector3::X, Vector3::Y).unwrap()
    }

    #[test]
    fn grow_and_shrink_vertices() {
        let (cage, v) = grid(4, 3);
        let grown = run(&cage, Kind::Vertex, &[v[1][1]], RelationshipType::Grow);
        assert_eq!(grown.len(), 5);
        assert_eq!(grown[0], v[1][1]);
        let shrunk = run(&cage, Kind::Vertex, &grown, RelationshipType::Shrink);
        assert_eq!(shrunk, vec![v[1][1]]);
    }

    #[test]
    fn edge_loops_and_rings_on_a_grid() {
        let (cage, v) = grid(4, 3);
        // A horizontal interior edge: its loop is the whole row of 4 edges.
        let e = edge(&cage, v[1][1], v[1][2]);
        let row = run(&cage, Kind::Edge, &[e], RelationshipType::Loop);
        assert_eq!(row.len(), 4);
        // Its ring is the column of 4 parallel horizontal edges.
        let ring = run(&cage, Kind::Edge, &[e], RelationshipType::Ring);
        assert_eq!(ring.len(), 4);
        assert!(ring.contains(&edge(&cage, v[0][1], v[0][2])));
        assert!(ring.contains(&edge(&cage, v[3][1], v[3][2])));
        // Ring types refuse faces with code 3.
        let face = cage.raw_edge(e).unwrap().faces()[0].index();
        assert!(
            related(
                &cage,
                Kind::Face,
                &[face],
                RelationshipType::Ring,
                Vector3::X,
                Vector3::Y
            )
            .is_err()
        );
        // LoopGrow adds one edge at each open end; LoopShrink drops the ends.
        let grown = run(&cage, Kind::Edge, &[e], RelationshipType::LoopGrow);
        assert_eq!(grown.len(), 3);
        let shrunk = run(&cage, Kind::Edge, &grown, RelationshipType::LoopShrink);
        assert_eq!(shrunk, vec![e]);
        // RingGrow adds both ring neighbours.
        let ring_grown = run(&cage, Kind::Edge, &[e], RelationshipType::RingGrow);
        assert_eq!(ring_grown.len(), 3);
        let ring_shrunk = run(&cage, Kind::Edge, &ring_grown, RelationshipType::RingShrink);
        assert_eq!(ring_shrunk, vec![e]);
    }

    #[test]
    fn invert_returns_the_complement_without_the_inputs() {
        let (cage, v) = grid(2, 2);
        let inverted = run(&cage, Kind::Vertex, &[v[0][0]], RelationshipType::Invert);
        assert_eq!(inverted.len(), 8);
        assert!(!inverted.contains(&v[0][0]));
    }

    #[test]
    fn directional_steps_follow_the_axes_and_fall_back() {
        let (cage, v) = grid(4, 3);
        let next = run(&cage, Kind::Vertex, &[v[1][1]], RelationshipType::NextX);
        assert_eq!(next, vec![v[1][2]]);
        let up = run(&cage, Kind::Vertex, &[v[1][1]], RelationshipType::NextY);
        assert_eq!(up, vec![v[2][1]]);
        let back = run(&cage, Kind::Vertex, &[v[1][1]], RelationshipType::PreviousX);
        assert_eq!(back, vec![v[1][0]]);
        // At the -X boundary the step cannot be made: inputs come back.
        let stuck = run(
            &cage,
            Kind::Vertex,
            &[v[1][1], v[1][0]],
            RelationshipType::PreviousX,
        );
        assert_eq!(stuck, vec![v[1][1], v[1][0]]);
        // A rotated frame: X along world +Y.
        let rotated = related(
            &cage,
            Kind::Vertex,
            &[v[1][1]],
            RelationshipType::NextX,
            Vector3::Y,
            -Vector3::X,
        )
        .unwrap();
        assert_eq!(rotated, vec![v[2][1]]);
    }

    #[test]
    fn range_spans_between_inputs() {
        let (cage, v) = grid(4, 3);
        let range = run(&cage, Kind::Vertex, &[v[0][0], v[0][3]], RelationshipType::Range);
        assert_eq!(range, vec![v[0][0], v[0][1], v[0][2], v[0][3]]);
    }

    #[test]
    fn feature_stops_at_creases_and_refuses_non_faces() {
        let (mut cage, v) = grid(4, 1);
        let crease = edge(&cage, v[0][2], v[1][2]);
        cage.set_edge_creased(crease, true);
        let first = cage.raw_vertex_faces(v[0][0])[0];
        let region = run(&cage, Kind::Face, &[first], RelationshipType::Feature);
        assert_eq!(region.len(), 2);
        assert!(
            related(
                &cage,
                Kind::Vertex,
                &[v[0][0]],
                RelationshipType::Feature,
                Vector3::X,
                Vector3::Y
            )
            .is_err()
        );
    }

    #[test]
    fn grids_are_consistent_and_valence_three_corners_are_not() {
        let (cage, _) = grid(3, 2);
        let faces = cage.live_face_indices();
        assert!(has_consistent_orientation(&cage, &faces));
        // Three quads around a valence-3 vertex cannot share one UV labelling.
        let mut cage = Cage::new();
        let p = |cage: &mut Cage, x: f64, y: f64, z: f64| {
            cage.add_vertex(Point3::new(x, y, z)).unwrap()
        };
        let o = p(&mut cage, 0.0, 0.0, 0.0);
        let x = p(&mut cage, 1.0, 0.0, 0.0);
        let y = p(&mut cage, 0.0, 1.0, 0.0);
        let z = p(&mut cage, 0.0, 0.0, 1.0);
        let xy = p(&mut cage, 1.0, 1.0, 0.0);
        let yz = p(&mut cage, 0.0, 1.0, 1.0);
        let zx = p(&mut cage, 1.0, 0.0, 1.0);
        cage.add_face(&[o, y, xy, x]).unwrap();
        cage.add_face(&[o, z, yz, y]).unwrap();
        cage.add_face(&[o, x, zx, z]).unwrap();
        let faces = cage.live_face_indices();
        assert!(!has_consistent_orientation(&cage, &faces));
        // Each pair alone is consistent.
        assert!(has_consistent_orientation(&cage, &faces[..2]));
    }
}
