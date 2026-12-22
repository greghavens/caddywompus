//! Relationship walks over a cage (§6.2 `getRelatedEntities`) and the UV
//! orientation test (§6.1 `hasConsistentOrientation`).
//!
//! The functions work on raw slot indices of one cage; the manager resolves
//! the caller's handles to one body first. Inputs are de-duplicated and every
//! result is in ascending id order, whatever the input order. An empty result
//! is a valid answer.
//!
//! Neighbourhoods (the Grow relation): two vertices are neighbours when they
//! are corners of a common face (diagonals included) or joined by an edge;
//! two edges when they share an endpoint; two faces when they share a vertex.
//! An edge loop continues straight only through a vertex with exactly four
//! edges, to the one edge there that shares no face with the edge it came
//! from. A face loop (and an edge ring) crosses a plain quad — four sides,
//! each a single edge — from one side to the opposite one.

use std::collections::{BTreeSet, HashMap, HashSet, VecDeque};

use cw_math::{Matrix4, Point3, Vector3};

use crate::cage::Cage;
use crate::enums::RelationshipType;

/// The entity kind a relationship walk runs over.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    Face,
    Edge,
    Vertex,
}

fn faces_of_edge(cage: &Cage, edge: u32) -> Vec<u32> {
    cage.raw_edge(edge)
        .expect("live edge")
        .faces()
        .into_iter()
        .map(|f| f.index())
        .collect()
}

fn edges_of_vertex(cage: &Cage, vertex: u32) -> Vec<u32> {
    cage.raw_vertex(vertex)
        .expect("live vertex")
        .edges()
        .into_iter()
        .map(|e| e.index())
        .collect()
}

fn is_border_edge(cage: &Cage, edge: u32) -> bool {
    faces_of_edge(cage, edge).len() < 2
}

fn is_border_vertex(cage: &Cage, vertex: u32) -> bool {
    edges_of_vertex(cage, vertex)
        .into_iter()
        .any(|e| is_border_edge(cage, e))
}

/// The Grow neighbourhood of an element.
fn neighbours(cage: &Cage, kind: Kind, element: u32) -> BTreeSet<u32> {
    let mut out = BTreeSet::new();
    match kind {
        Kind::Vertex => {
            for face in cage.raw_vertex_faces(element) {
                out.extend(
                    cage.raw_face(face)
                        .expect("live")
                        .raw_vertices()
                        .iter()
                        .copied(),
                );
            }
            out.extend(cage.raw_neighbours(element));
        }
        Kind::Edge => {
            let e = cage.raw_edge(element).expect("live edge");
            for vertex in [e.start().index(), e.end().index()] {
                out.extend(edges_of_vertex(cage, vertex));
            }
        }
        Kind::Face => {
            for &vertex in cage.raw_face(element).expect("live face").raw_vertices() {
                out.extend(cage.raw_vertex_faces(vertex));
            }
        }
    }
    out.remove(&element);
    out
}

fn live(cage: &Cage, kind: Kind) -> Vec<u32> {
    match kind {
        Kind::Vertex => cage.live_vertex_indices(),
        Kind::Edge => cage.live_edge_indices(),
        Kind::Face => cage.live_face_indices(),
    }
}

/// Whether a face is a plain quad: four corners, each side a single edge.
fn is_plain_quad(cage: &Cage, face: u32) -> bool {
    let f = cage.raw_face(face).expect("live face");
    f.raw_edges().len() == 4 && f.raw_t_junctions().is_empty()
}

/// The position of `edge` in the loop of a plain quad.
fn side_index(cage: &Cage, face: u32, edge: u32) -> Option<usize> {
    let f = cage.raw_face(face).expect("live face");
    f.raw_edges().iter().position(|&e| e == edge)
}

/// The edge opposite `edge` across a plain quad, or `None` when the face is
/// not a plain quad.
fn opposite_in_face(cage: &Cage, face: u32, edge: u32) -> Option<u32> {
    if !is_plain_quad(cage, face) {
        return None;
    }
    let at = side_index(cage, face, edge)?;
    Some(cage.raw_face(face).expect("live").raw_edges()[(at + 2) % 4])
}

/// The face across `edge` from `face`, if any.
fn face_across(cage: &Cage, face: u32, edge: u32) -> Option<u32> {
    faces_of_edge(cage, edge).into_iter().find(|&f| f != face)
}

/// The ring neighbours of an edge: the opposite edges across its quad faces.
fn ring_neighbours(cage: &Cage, edge: u32) -> Vec<u32> {
    faces_of_edge(cage, edge)
        .into_iter()
        .filter_map(|f| opposite_in_face(cage, f, edge))
        .collect()
}

/// The full ring through an edge: walk across plain quads to the opposite
/// edges in both directions until the walk reaches the border, a face that
/// is not a plain quad, or comes back.
pub(crate) fn edge_ring(cage: &Cage, edge: u32) -> Vec<u32> {
    let mut ring = vec![edge];
    for start_face in faces_of_edge(cage, edge) {
        let mut current = edge;
        let mut face = start_face;
        while let Some(next) = opposite_in_face(cage, face, current) {
            if ring.contains(&next) {
                break;
            }
            ring.push(next);
            let Some(other) = face_across(cage, face, next) else {
                break;
            };
            current = next;
            face = other;
        }
    }
    ring
}

/// The edge that continues `edge` straight through `vertex`: only a vertex
/// with exactly four edges continues, to the one edge that shares no face
/// with `edge`.
pub(crate) fn loop_continuation(cage: &Cage, edge: u32, vertex: u32) -> Option<u32> {
    let incident = edges_of_vertex(cage, vertex);
    if incident.len() != 4 {
        return None;
    }
    let own = faces_of_edge(cage, edge);
    let candidates: Vec<u32> = incident
        .into_iter()
        .filter(|&e| e != edge && faces_of_edge(cage, e).iter().all(|f| !own.contains(f)))
        .collect();
    (candidates.len() == 1).then(|| candidates[0])
}

/// The edges met walking straight from `edge` through `vertex`, in walk
/// order (`edge` excluded); the walk stops where it cannot continue or comes
/// back to `edge`.
fn walk_edges(cage: &Cage, edge: u32, vertex: u32) -> Vec<u32> {
    let mut out = Vec::new();
    let (mut current, mut at) = (edge, vertex);
    while let Some(next) = loop_continuation(cage, current, at) {
        if next == edge || out.contains(&next) {
            break;
        }
        out.push(next);
        at = cage.raw_edge(next).expect("live").other(at);
        current = next;
    }
    out
}

/// The full edge loop through an edge, walking straight in both directions.
pub(crate) fn edge_loop(cage: &Cage, edge: u32) -> Vec<u32> {
    let e = cage.raw_edge(edge).expect("live edge");
    let mut result = vec![edge];
    for vertex in [e.end().index(), e.start().index()] {
        for next in walk_edges(cage, edge, vertex) {
            if !result.contains(&next) {
                result.push(next);
            }
        }
    }
    result
}

/// The full edge loop through an edge, each edge with the vertex it is
/// walked from and the vertex it is walked to when the loop runs the way of
/// `edge` (start to end). Edges ahead of `edge` come first, then those
/// behind it.
pub(crate) fn directed_edge_loop(cage: &Cage, edge: u32) -> Vec<(u32, u32, u32)> {
    let e = cage.raw_edge(edge).expect("live edge");
    let (start, end) = (e.start().index(), e.end().index());
    let mut result = vec![(edge, start, end)];
    let mut at = end;
    for next in walk_edges(cage, edge, end) {
        if result.iter().any(|&(x, _, _)| x == next) {
            break;
        }
        let to = cage.raw_edge(next).expect("live").other(at);
        result.push((next, at, to));
        at = to;
    }
    let mut at = start;
    for next in walk_edges(cage, edge, start) {
        if result.iter().any(|&(x, _, _)| x == next) {
            break;
        }
        let from = cage.raw_edge(next).expect("live").other(at);
        result.push((next, from, at));
        at = from;
    }
    result
}

/// The vertices of an edge loop.
fn loop_vertices(cage: &Cage, edges: &[u32]) -> BTreeSet<u32> {
    let mut out = BTreeSet::new();
    for &e in edges {
        let edge = cage.raw_edge(e).expect("live");
        out.insert(edge.start().index());
        out.insert(edge.end().index());
    }
    out
}

/// The faces met walking from `face` across `edge` and on through the
/// opposite sides: a face that is not a plain quad is included and ends the
/// walk; the walk also ends at the border or back at the start face.
fn walk_faces(cage: &Cage, face: u32, edge: u32) -> Vec<u32> {
    let mut out = Vec::new();
    let (mut from, mut crossing) = (face, edge);
    while let Some(next) = face_across(cage, from, crossing) {
        if next == face || out.contains(&next) {
            break;
        }
        out.push(next);
        let Some(opposite) = opposite_in_face(cage, next, crossing) else {
            break;
        };
        from = next;
        crossing = opposite;
    }
    out
}

/// The face loop through `face` crossing `edge`, walked both ways.
fn face_loop(cage: &Cage, face: u32, edge: u32) -> BTreeSet<u32> {
    let mut out = BTreeSet::from([face]);
    out.extend(walk_faces(cage, face, edge));
    if let Some(opposite) = opposite_in_face(cage, face, edge) {
        out.extend(walk_faces(cage, face, opposite));
    }
    out
}

/// The faces between `a` and `b` along a face loop, both included: from
/// each side of `a` in loop order the walk crosses opposite sides of plain
/// quads (stopping at the border, a face that is not a plain quad or the
/// start face); the shortest walk that reaches `b` wins, the first on a tie.
fn face_range(cage: &Cage, a: u32, b: u32) -> Option<Vec<u32>> {
    if !is_plain_quad(cage, a) {
        return None;
    }
    let mut best: Option<Vec<u32>> = None;
    for &edge in cage.raw_face(a).expect("live").raw_edges() {
        let mut path = vec![a];
        let (mut from, mut crossing) = (a, edge);
        while let Some(next) = face_across(cage, from, crossing) {
            if next == a || !is_plain_quad(cage, next) && next != b {
                break;
            }
            path.push(next);
            if next == b {
                if best.as_ref().is_none_or(|p| path.len() < p.len()) {
                    best = Some(path.clone());
                }
                break;
            }
            let Some(opposite) = opposite_in_face(cage, next, crossing) else {
                break;
            };
            from = next;
            crossing = opposite;
        }
    }
    best
}

/// The edges between `a` and `b` along the edge loop of `a`, both included:
/// the shorter of the two walks, the walk through `a`'s end vertex first on
/// a tie.
fn edge_range(cage: &Cage, a: u32, b: u32) -> Option<Vec<u32>> {
    let e = cage.raw_edge(a).expect("live");
    let mut best: Option<Vec<u32>> = None;
    for vertex in [e.end().index(), e.start().index()] {
        let walk = walk_edges(cage, a, vertex);
        if let Some(at) = walk.iter().position(|&x| x == b) {
            let mut path = vec![a];
            path.extend_from_slice(&walk[..=at]);
            if best.as_ref().is_none_or(|p| path.len() < p.len()) {
                best = Some(path);
            }
        }
    }
    best
}

/// The vertices between `a` and `b` along one of the straight edge walks
/// leaving `a`, both included: the shortest walk wins, the first tried (in
/// the order of `a`'s edges) on a tie.
fn vertex_range(cage: &Cage, a: u32, b: u32) -> Option<Vec<u32>> {
    let mut best: Option<Vec<u32>> = None;
    for first in edges_of_vertex(cage, a) {
        let mut path = vec![a];
        let mut at = cage.raw_edge(first).expect("live").other(a);
        path.push(at);
        let mut current = first;
        let mut found = at == b;
        while !found {
            let Some(next) = loop_continuation(cage, current, at) else {
                break;
            };
            at = cage.raw_edge(next).expect("live").other(at);
            if at == a || path.contains(&at) {
                break;
            }
            path.push(at);
            current = next;
            found = at == b;
        }
        if found && best.as_ref().is_none_or(|p| path.len() < p.len()) {
            best = Some(path);
        }
    }
    best
}

/// The position a vertex steps from: its cage position, or the average of
/// its grips when it owns a block of several (an even count in a direction
/// is averaged over its middle grips, which for a block of one or two per
/// direction is the whole block).
fn vertex_step_position(cage: &Cage, vertex: u32) -> Point3 {
    let v = cage.raw_vertex(vertex).expect("live vertex");
    let grips = v.grips();
    if grips.len() <= 1 {
        return v.position();
    }
    crate::cage::centroid(
        grips
            .iter()
            .map(|&g| cage.grip(g).expect("live grip").position()),
    )
}

/// The candidates of a directional step and the displacement to each.
fn step_candidates(cage: &Cage, kind: Kind, element: u32) -> Vec<(u32, Vector3)> {
    match kind {
        Kind::Vertex => {
            let here = vertex_step_position(cage, element);
            edges_of_vertex(cage, element)
                .into_iter()
                .map(|e| {
                    let far = cage.raw_edge(e).expect("live").other(element);
                    (far, vertex_step_position(cage, far) - here)
                })
                .collect()
        }
        Kind::Edge => {
            let here = cage.edge_midpoint(element);
            let e = cage.raw_edge(element).expect("live");
            let mut candidates = ring_neighbours(cage, element);
            for vertex in [e.start().index(), e.end().index()] {
                if let Some(next) = loop_continuation(cage, element, vertex) {
                    candidates.push(next);
                }
            }
            candidates
                .into_iter()
                .map(|c| (c, cage.edge_midpoint(c) - here))
                .collect()
        }
        Kind::Face => {
            let f = cage.raw_face(element).expect("live face");
            let centre =
                crate::cage::centroid(f.raw_corners().iter().map(|&v| cage.position_of(v)));
            f.raw_edges()
                .iter()
                .filter_map(|&edge| {
                    face_across(cage, element, edge)
                        .map(|other| (other, cage.edge_midpoint(edge) - centre))
                })
                .collect()
        }
    }
}

/// One directional step: the candidate whose mapped displacement has the
/// highest cosine with the axis, strictly above 0; the earlier candidate on
/// a tie; the element itself when there is none.
fn step(cage: &Cage, kind: Kind, element: u32, map: &Matrix4, axis: Vector3) -> u32 {
    let mut best: Option<(f64, u32)> = None;
    for (candidate, displacement) in step_candidates(cage, kind, element) {
        let mapped = map.transform_vector(displacement);
        let length = mapped.length();
        if length == 0.0 {
            continue;
        }
        let cosine = mapped.dot(axis) / length;
        if cosine > 0.0 && best.is_none_or(|(b, _)| cosine > b) {
            best = Some((cosine, candidate));
        }
    }
    best.map_or(element, |(_, c)| c)
}

/// The connected groups of a set under the Grow neighbourhood.
fn groups(cage: &Cage, kind: Kind, set: &BTreeSet<u32>) -> Vec<BTreeSet<u32>> {
    let mut seen = HashSet::new();
    let mut out = Vec::new();
    for &seed in set {
        if !seen.insert(seed) {
            continue;
        }
        let mut group = BTreeSet::from([seed]);
        let mut queue = VecDeque::from([seed]);
        while let Some(at) = queue.pop_front() {
            for n in neighbours(cage, kind, at) {
                if set.contains(&n) && seen.insert(n) {
                    group.insert(n);
                    queue.push_back(n);
                }
            }
        }
        out.push(group);
    }
    out
}

/// The faces of the closed ring through `face` entering across its side
/// `side` (and leaving through the opposite side), in walk order with the
/// side each face is crossed on, or `None` when the walk does not close.
fn closed_ring(cage: &Cage, face: u32, side: usize) -> Option<Vec<(u32, usize)>> {
    let edges = cage.raw_face(face).expect("live").raw_edges().to_vec();
    let mut ring = vec![(face, side)];
    let (mut from, mut crossing) = (face, edges[(side + 2) % 4]);
    loop {
        let next = face_across(cage, from, crossing)?;
        if next == face {
            return Some(ring);
        }
        if !is_plain_quad(cage, next) || ring.iter().any(|&(f, _)| f == next) {
            return None;
        }
        let entry = side_index(cage, next, crossing)?;
        ring.push((next, entry));
        let opposite = opposite_in_face(cage, next, crossing)?;
        from = next;
        crossing = opposite;
    }
}

/// Whether a vertex can lie between two parallel strips of a feature region:
/// four edges, none creased, and only plain quads around it.
fn regular_strip_vertex(cage: &Cage, vertex: u32) -> bool {
    let edges = edges_of_vertex(cage, vertex);
    edges.len() == 4
        && edges
            .iter()
            .all(|&e| !cage.raw_edge(e).expect("live").is_creased())
        && cage
            .raw_vertex_faces(vertex)
            .into_iter()
            .all(|f| is_plain_quad(cage, f))
}

/// The strip parallel to `ring` on the side `offset` (1 or 3 sides after the
/// crossing side of each face), when it is a closed ring of plain quads of
/// the same length, different from `ring` and outside `region`, and every
/// vertex on the shared boundary is a regular strip vertex.
fn parallel_strip(
    cage: &Cage,
    ring: &[(u32, usize)],
    offset: usize,
    region: &BTreeSet<u32>,
) -> Option<Vec<(u32, usize)>> {
    let mut next = Vec::with_capacity(ring.len());
    for &(face, entry) in ring {
        let edges = cage.raw_face(face).expect("live").raw_edges().to_vec();
        let rail = edges[(entry + offset) % 4];
        let e = cage.raw_edge(rail).expect("live");
        if !regular_strip_vertex(cage, e.start().index())
            || !regular_strip_vertex(cage, e.end().index())
        {
            return None;
        }
        let across = face_across(cage, face, rail)?;
        if region.contains(&across) || !is_plain_quad(cage, across) {
            return None;
        }
        // The neighbour is crossed parallel to the ring: its entry side is
        // one step from the side it shares with `face`, away from the ring.
        let shared = side_index(cage, across, rail)?;
        next.push((across, (shared + 4 - offset) % 4));
    }
    let distinct: BTreeSet<u32> = next.iter().map(|&(f, _)| f).collect();
    if distinct.len() != ring.len() {
        return None;
    }
    // The strip must itself be a closed ring of the same faces.
    let (first, entry) = next[0];
    let check = closed_ring(cage, first, entry)?;
    let check_faces: BTreeSet<u32> = check.iter().map(|&(f, _)| f).collect();
    (check_faces == distinct).then_some(next)
}

/// The Feature region of one face: the smaller closed ring through it (the
/// second direction on a tie, the closing one when only one closes, nothing
/// when neither closes), grown sideways one parallel strip at a time on
/// each side while the strips qualify.
fn feature_region(cage: &Cage, face: u32) -> BTreeSet<u32> {
    if !is_plain_quad(cage, face) {
        return BTreeSet::new();
    }
    let ring = match (closed_ring(cage, face, 0), closed_ring(cage, face, 1)) {
        (Some(a), Some(b)) => {
            if a.len() < b.len() {
                a
            } else {
                b
            }
        }
        (Some(a), None) => a,
        (None, Some(b)) => b,
        (None, None) => return BTreeSet::new(),
    };
    let mut region: BTreeSet<u32> = ring.iter().map(|&(f, _)| f).collect();
    let total = cage.face_count();
    for offset in [1, 3] {
        if region.len() >= total {
            break;
        }
        let mut current = ring.clone();
        while let Some(next) = parallel_strip(cage, &current, offset, &region) {
            region.extend(next.iter().map(|&(f, _)| f));
            current = next;
        }
    }
    region
}

/// `getRelatedEntities` over one cage (§6.2). `inputs` are raw indices of
/// one kind (repeats count once); `map` takes a cage displacement into the
/// frame of the directional types (the caller's transform, its translation
/// ignored), whose axes are the frame's X and Y. The result is in ascending
/// id order.
pub(crate) fn related(
    cage: &Cage,
    kind: Kind,
    inputs: &[u32],
    relationship: RelationshipType,
    map: &Matrix4,
) -> Vec<u32> {
    use RelationshipType as R;
    let set: BTreeSet<u32> = inputs.iter().copied().collect();
    let unchanged = || set.iter().copied().collect::<Vec<u32>>();
    let out: BTreeSet<u32> = match relationship {
        R::Grow => {
            let mut out = set.clone();
            for &element in &set {
                out.extend(neighbours(cage, kind, element));
            }
            out
        }
        R::Shrink => shrink(cage, kind, &set),
        R::Loop => loop_of(cage, kind, &set),
        R::LoopGrow => {
            let mut out = set.clone();
            match kind {
                Kind::Edge => {
                    for &edge in &set {
                        let e = cage.raw_edge(edge).expect("live");
                        for vertex in [e.start().index(), e.end().index()] {
                            out.extend(loop_continuation(cage, edge, vertex));
                        }
                    }
                }
                Kind::Face => {
                    for &face in &set {
                        for &edge in cage.raw_face(face).expect("live").raw_edges() {
                            let Some(other) = face_across(cage, face, edge) else {
                                continue;
                            };
                            if !set.contains(&other) {
                                continue;
                            }
                            // The face beyond `face`, away from `other`.
                            if let Some(opposite) = opposite_in_face(cage, face, edge)
                                && let Some(beyond) = face_across(cage, face, opposite)
                                && is_plain_quad(cage, beyond)
                            {
                                out.insert(beyond);
                            }
                        }
                    }
                }
                Kind::Vertex => {
                    let looped = loop_of(cage, kind, &set);
                    for &v in &looped {
                        if set.contains(&v) {
                            continue;
                        }
                        if cage.raw_neighbours(v).iter().any(|n| set.contains(n)) {
                            out.insert(v);
                        }
                    }
                }
            }
            out
        }
        R::LoopShrink => match kind {
            Kind::Edge => set
                .iter()
                .copied()
                .filter(|&edge| {
                    let e = cage.raw_edge(edge).expect("live");
                    [e.start().index(), e.end().index()].iter().all(|&vertex| {
                        loop_continuation(cage, edge, vertex).is_some_and(|n| set.contains(&n))
                    })
                })
                .collect(),
            Kind::Vertex => {
                let kept: BTreeSet<u32> = set
                    .iter()
                    .copied()
                    .filter(|&v| {
                        cage.raw_neighbours(v)
                            .iter()
                            .filter(|n| set.contains(n))
                            .count()
                            >= 2
                    })
                    .collect();
                if kept.len() == set.len() {
                    shrink(cage, kind, &set)
                } else {
                    kept
                }
            }
            Kind::Face => set
                .iter()
                .copied()
                .filter(|&face| {
                    if !is_plain_quad(cage, face) {
                        return false;
                    }
                    let edges = cage.raw_face(face).expect("live").raw_edges().to_vec();
                    (0..2).any(|s| {
                        [edges[s], edges[s + 2]].iter().all(|&edge| {
                            face_across(cage, face, edge).is_some_and(|other| {
                                set.contains(&other)
                                    && !cage
                                        .raw_face(other)
                                        .expect("live")
                                        .raw_t_junctions()
                                        .iter()
                                        .any(|&t| {
                                            let e = cage.raw_edge(edge).expect("live");
                                            t == e.start().index() || t == e.end().index()
                                        })
                            })
                        })
                    })
                })
                .collect(),
        },
        R::NextX | R::NextY | R::PreviousX | R::PreviousY => {
            let (axis, back) = match relationship {
                R::NextX => (Vector3::X, -Vector3::X),
                R::NextY => (Vector3::Y, -Vector3::Y),
                R::PreviousX => (-Vector3::X, Vector3::X),
                _ => (-Vector3::Y, Vector3::Y),
            };
            let mut out = BTreeSet::new();
            for group in groups(cage, kind, &set) {
                let stepped: BTreeSet<u32> = group
                    .iter()
                    .map(|&e| step(cage, kind, e, map, axis))
                    .collect();
                let returned: BTreeSet<u32> = stepped
                    .iter()
                    .map(|&e| step(cage, kind, e, map, back))
                    .collect();
                if stepped.len() != group.len() || returned != group {
                    return unchanged();
                }
                out.extend(stepped);
            }
            out
        }
        R::Ring | R::RingGrow | R::RingShrink if kind != Kind::Edge => return unchanged(),
        R::Ring => {
            let mut out = BTreeSet::new();
            for &edge in &set {
                out.extend(edge_ring(cage, edge));
            }
            out
        }
        R::RingGrow => {
            let mut out = set.clone();
            for &edge in &set {
                out.extend(ring_neighbours(cage, edge));
            }
            out
        }
        R::RingShrink => set
            .iter()
            .copied()
            .filter(|&edge| {
                let n = ring_neighbours(cage, edge);
                n.len() == 2 && n.iter().all(|x| set.contains(x))
            })
            .collect(),
        R::Invert => live(cage, kind)
            .into_iter()
            .filter(|e| !set.contains(e))
            .collect(),
        R::Range => {
            let mut out = set.clone();
            let list: Vec<u32> = set.iter().copied().collect();
            for (i, &a) in list.iter().enumerate() {
                for &b in &list[i + 1..] {
                    let path = match kind {
                        Kind::Face => face_range(cage, a, b),
                        Kind::Edge => edge_range(cage, a, b),
                        Kind::Vertex => vertex_range(cage, a, b),
                    };
                    out.extend(path.into_iter().flatten());
                }
            }
            out
        }
        R::Feature => {
            if kind != Kind::Face {
                return unchanged();
            }
            let mut out = BTreeSet::new();
            for &face in &set {
                out.extend(feature_region(cage, face));
            }
            out
        }
    };
    out.into_iter().collect()
}

/// Shrink: an element is removed when one of its Grow neighbours is not
/// selected or the open border touches it (an edge with a border edge at
/// either end, a vertex on the border, a face with a corner on the border).
fn shrink(cage: &Cage, kind: Kind, set: &BTreeSet<u32>) -> BTreeSet<u32> {
    set.iter()
        .copied()
        .filter(|&element| {
            let touches_border = match kind {
                Kind::Vertex => is_border_vertex(cage, element),
                Kind::Edge => {
                    let e = cage.raw_edge(element).expect("live");
                    is_border_vertex(cage, e.start().index())
                        || is_border_vertex(cage, e.end().index())
                }
                Kind::Face => cage
                    .raw_face(element)
                    .expect("live")
                    .raw_vertices()
                    .iter()
                    .any(|&v| is_border_vertex(cage, v)),
            };
            !touches_border
                && neighbours(cage, kind, element)
                    .iter()
                    .all(|n| set.contains(n))
        })
        .collect()
}

/// Loop: edges take their whole edge loop; a vertex or face takes the loop
/// through each selected neighbour joined to it by an edge (faces: sharing an
/// edge), walked both ways; a lone element stays as it is.
fn loop_of(cage: &Cage, kind: Kind, set: &BTreeSet<u32>) -> BTreeSet<u32> {
    let mut out = set.clone();
    match kind {
        Kind::Edge => {
            for &edge in set {
                out.extend(edge_loop(cage, edge));
            }
        }
        Kind::Vertex => {
            for &vertex in set {
                for edge in edges_of_vertex(cage, vertex) {
                    let other = cage.raw_edge(edge).expect("live").other(vertex);
                    if set.contains(&other) {
                        out.extend(loop_vertices(cage, &edge_loop(cage, edge)));
                    }
                }
            }
        }
        Kind::Face => {
            for &face in set {
                for &edge in cage.raw_face(face).expect("live").raw_edges() {
                    if face_across(cage, face, edge).is_some_and(|f| set.contains(&f)) {
                        out.extend(face_loop(cage, face, edge));
                    }
                }
            }
        }
    }
    out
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

    /// A flat quad grid; vertex (i, j) at (i, j, 0).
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

    fn face_at(cage: &Cage, x: f64, y: f64) -> u32 {
        cage.live_face_indices()
            .into_iter()
            .find(|&f| cage.face_centroid(f).distance_to(Point3::new(x, y, 0.0)) < 1e-9)
            .unwrap()
    }

    fn run(cage: &Cage, kind: Kind, inputs: &[u32], r: RelationshipType) -> Vec<u32> {
        related(cage, kind, inputs, r, &Matrix4::IDENTITY)
    }

    fn sorted(mut v: Vec<u32>) -> Vec<u32> {
        v.sort_unstable();
        v
    }

    #[test]
    fn grow_takes_face_corners_and_shrink_respects_the_border() {
        let (cage, v) = grid(4, 3);
        // A vertex grows to the corners of the faces around it.
        let grown = run(&cage, Kind::Vertex, &[v[1][1]], RelationshipType::Grow);
        assert_eq!(grown.len(), 9);
        assert_eq!(
            run(&cage, Kind::Vertex, &grown, RelationshipType::Shrink),
            vec![v[1][1]]
        );
        // Faces grow across shared vertices.
        let f = face_at(&cage, 1.5, 1.5);
        let faces = run(&cage, Kind::Face, &[f], RelationshipType::Grow);
        assert_eq!(faces.len(), 9);
        // Every face of the grid touches the border at a corner except none:
        // shrinking the whole grid of faces leaves the faces whose corners
        // are all interior.
        let all = cage.live_face_indices();
        let shrunk = run(&cage, Kind::Face, &all, RelationshipType::Shrink);
        assert_eq!(shrunk, sorted(vec![f, face_at(&cage, 2.5, 1.5)]));
        // A border vertex never survives Shrink.
        let all = cage.live_vertex_indices();
        let shrunk = run(&cage, Kind::Vertex, &all, RelationshipType::Shrink);
        assert_eq!(shrunk.len(), 3 * 2);
        // The output is in ascending id order whatever the input order.
        let reversed: Vec<u32> = grown.iter().rev().copied().collect();
        assert_eq!(
            run(&cage, Kind::Vertex, &reversed, RelationshipType::Grow),
            sorted(run(&cage, Kind::Vertex, &grown, RelationshipType::Grow))
        );
    }

    #[test]
    fn edge_loops_and_rings_on_a_grid() {
        let (cage, v) = grid(4, 3);
        // A horizontal interior edge: its loop runs through the valence-4
        // vertices and stops at the valence-3 border vertices.
        let e = edge(&cage, v[1][1], v[1][2]);
        let row = run(&cage, Kind::Edge, &[e], RelationshipType::Loop);
        assert_eq!(row.len(), 4);
        // Its ring is the column of 4 parallel horizontal edges.
        let ring = run(&cage, Kind::Edge, &[e], RelationshipType::Ring);
        assert_eq!(ring.len(), 4);
        assert!(ring.contains(&edge(&cage, v[0][1], v[0][2])));
        assert!(ring.contains(&edge(&cage, v[3][1], v[3][2])));
        // A border edge stops at the first border vertex (valence 3).
        let border = edge(&cage, v[0][1], v[0][2]);
        let border_loop = run(&cage, Kind::Edge, &[border], RelationshipType::Loop);
        assert_eq!(border_loop, vec![border]);
        // Ring types on faces and vertices return the inputs unchanged.
        let face = face_at(&cage, 0.5, 0.5);
        assert_eq!(
            run(&cage, Kind::Face, &[face], RelationshipType::Ring),
            vec![face]
        );
        assert_eq!(
            run(&cage, Kind::Vertex, &[v[1][1]], RelationshipType::RingGrow),
            vec![v[1][1]]
        );
        // LoopGrow on an edge adds both continuations; LoopShrink keeps an
        // edge only when both continuations are selected.
        let grown = run(&cage, Kind::Edge, &[e], RelationshipType::LoopGrow);
        assert_eq!(grown.len(), 3);
        assert_eq!(
            run(&cage, Kind::Edge, &grown, RelationshipType::LoopShrink),
            vec![e]
        );
    }

    #[test]
    fn face_and_vertex_loops_follow_selected_neighbours() {
        let (cage, v) = grid(4, 3);
        let a = face_at(&cage, 1.5, 1.5);
        let b = face_at(&cage, 2.5, 1.5);
        // Two neighbours: the whole row of faces.
        let row = run(&cage, Kind::Face, &[a, b], RelationshipType::Loop);
        assert_eq!(row.len(), 4);
        // A lone face, or diagonal faces, come back unchanged.
        assert_eq!(
            run(&cage, Kind::Face, &[a], RelationshipType::Loop),
            vec![a]
        );
        let diagonal = face_at(&cage, 2.5, 2.5);
        assert_eq!(
            run(&cage, Kind::Face, &[a, diagonal], RelationshipType::Loop),
            sorted(vec![a, diagonal])
        );
        // LoopGrow adds the face beyond each of the pair.
        let grown = run(&cage, Kind::Face, &[a, b], RelationshipType::LoopGrow);
        assert_eq!(
            grown,
            sorted(vec![
                a,
                b,
                face_at(&cage, 0.5, 1.5),
                face_at(&cage, 3.5, 1.5)
            ])
        );
        // LoopShrink keeps a face whose two opposite neighbours are selected.
        assert_eq!(
            run(&cage, Kind::Face, &grown, RelationshipType::LoopShrink),
            sorted(vec![a, b])
        );
        // Vertices: two neighbours give their edge loop.
        let loop_vertices = run(
            &cage,
            Kind::Vertex,
            &[v[1][1], v[1][2]],
            RelationshipType::Loop,
        );
        assert_eq!(loop_vertices.len(), 5);
        // LoopGrow adds the loop vertices next to the selection only.
        let grown = run(
            &cage,
            Kind::Vertex,
            &[v[1][1], v[1][2]],
            RelationshipType::LoopGrow,
        );
        assert_eq!(grown, sorted(vec![v[1][0], v[1][1], v[1][2], v[1][3]]));
        // LoopShrink keeps vertices with two selected edge neighbours.
        assert_eq!(
            run(
                &cage,
                Kind::Vertex,
                &[v[1][1], v[1][2], v[1][3]],
                RelationshipType::LoopShrink
            ),
            vec![v[1][2]]
        );
    }

    #[test]
    fn invert_returns_the_complement_without_the_inputs() {
        let (cage, v) = grid(2, 2);
        let inverted = run(&cage, Kind::Vertex, &[v[0][0]], RelationshipType::Invert);
        assert_eq!(inverted.len(), 8);
        assert!(!inverted.contains(&v[0][0]));
    }

    #[test]
    fn directional_steps_follow_the_axes_and_validate_back() {
        let (cage, v) = grid(4, 3);
        let next = run(&cage, Kind::Vertex, &[v[1][1]], RelationshipType::NextX);
        assert_eq!(next, vec![v[1][2]]);
        let up = run(&cage, Kind::Vertex, &[v[1][1]], RelationshipType::NextY);
        assert_eq!(up, vec![v[2][1]]);
        let back = run(&cage, Kind::Vertex, &[v[1][1]], RelationshipType::PreviousX);
        assert_eq!(back, vec![v[1][0]]);
        // A vertex at the -X border maps to itself, and the back-step of its
        // group fails: every input comes back unchanged.
        let stuck = run(&cage, Kind::Vertex, &[v[1][0]], RelationshipType::PreviousX);
        assert_eq!(stuck, vec![v[1][0]]);
        let groups = run(
            &cage,
            Kind::Vertex,
            &[v[1][1], v[3][4]],
            RelationshipType::NextX,
        );
        assert_eq!(groups, sorted(vec![v[1][1], v[3][4]]));
        // Faces step to the face whose shared edge lies along the axis.
        let f = face_at(&cage, 1.5, 1.5);
        assert_eq!(
            run(&cage, Kind::Face, &[f], RelationshipType::NextX),
            vec![face_at(&cage, 2.5, 1.5)]
        );
        // A frame turned a quarter about Z: displacements are mapped by it.
        let rotated = related(
            &cage,
            Kind::Vertex,
            &[v[1][1]],
            RelationshipType::NextX,
            &Matrix4::rotation_about_unit_axis(-std::f64::consts::FRAC_PI_2, Vector3::Z),
        );
        assert_eq!(rotated, vec![v[2][1]]);
    }

    #[test]
    fn range_joins_every_pair_along_a_loop() {
        let (cage, v) = grid(4, 3);
        let range = run(
            &cage,
            Kind::Vertex,
            &[v[1][0], v[1][3]],
            RelationshipType::Range,
        );
        assert_eq!(range, sorted(vec![v[1][0], v[1][1], v[1][2], v[1][3]]));
        // No common loop: only the inputs.
        let apart = run(
            &cage,
            Kind::Vertex,
            &[v[1][1], v[2][3]],
            RelationshipType::Range,
        );
        assert_eq!(apart, sorted(vec![v[1][1], v[2][3]]));
        let a = face_at(&cage, 0.5, 1.5);
        let b = face_at(&cage, 3.5, 1.5);
        assert_eq!(
            run(&cage, Kind::Face, &[a, b], RelationshipType::Range).len(),
            4
        );
    }

    #[test]
    fn feature_needs_a_closed_ring() {
        // An open grid has no closed ring: nothing is returned.
        let (cage, _) = grid(4, 1);
        let first = cage.live_face_indices()[0];
        assert!(run(&cage, Kind::Face, &[first], RelationshipType::Feature).is_empty());
        // Feature on a vertex returns the input.
        let (cage, v) = grid(1, 1);
        assert_eq!(
            run(&cage, Kind::Vertex, &[v[0][0]], RelationshipType::Feature),
            vec![v[0][0]]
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
