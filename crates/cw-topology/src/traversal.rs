//! Traversal: cyclic neighbours in a loop, edge partners, the co-edge ring
//! around an edge, wire walks, face adjacency and flood fill.
//!
//! `coedge_next`/`coedge_previous` are the cyclic next/previous neighbours of
//! a co-edge in its loop, or along its wire (where a free end of an open
//! wire is its own neighbour). The co-edges of an edge form a ring
//! ([`coedge_ring`]) starting at the edge's stored co-edge, each later use
//! entering right after it; three or more uses of an edge bounding faces are
//! sorted by angle around the edge. `coedge_partner` is
//! the next co-edge in that ring (`None` for an edge used once).
//! `wire_coedges` walks a wire. `adjacent_faces` collects the faces next to a
//! face across its edges (the full adjacency; the public
//! tangentially-connected-faces query is the smooth subset).
//! `connected_faces` floods the adjacency from a seed face.

use std::collections::VecDeque;

use cw_geom::Surface;
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point3, Vector3};

use crate::ids::{CoEdgeId, EdgeId, FaceId, WireId};
use crate::topology::Topology;

/// Angles closer than this (radians) count as equal when sorting the ring.
const ANGLE_TOL: f64 = 1e-10;

/// The next co-edge in the loop (cyclic) or along the wire, or `None` when
/// the co-edge or its owner dangles. A loop holding a single co-edge has it
/// as its own next; the last co-edge of an open wire (one whose last
/// co-edge does not end where its first starts) is its own next.
#[must_use]
pub fn coedge_next(topo: &Topology, id: CoEdgeId) -> Option<CoEdgeId> {
    neighbour(topo, id, 1)
}

/// The previous co-edge in the loop (cyclic) or along the wire, or `None`
/// when the co-edge or its owner dangles. The first co-edge of an open wire
/// is its own previous.
#[must_use]
pub fn coedge_previous(topo: &Topology, id: CoEdgeId) -> Option<CoEdgeId> {
    neighbour(topo, id, -1)
}

/// Steps `step` positions through the co-edge's loop, cyclically, or along
/// its wire's chain, stopping at an open wire's ends.
fn neighbour(topo: &Topology, id: CoEdgeId, step: isize) -> Option<CoEdgeId> {
    let coedge = topo.coedge(id)?;
    let (chain, closed) = match coedge.owner {
        crate::entities::CoEdgeOwner::Loop(l) => (&topo.loop_(l)?.coedges, true),
        crate::entities::CoEdgeOwner::Wire(w) => {
            let chain = &topo.wire(w)?.coedges;
            (chain, wire_is_closed(topo, chain))
        }
    };
    let n = chain.len();
    if n == 0 {
        return None;
    }
    let position = chain.iter().position(|&c| c == id)?;
    let next = position as isize + step;
    if !closed && !(0..n as isize).contains(&next) {
        return Some(id);
    }
    Some(chain[next.rem_euclid(n as isize) as usize])
}

/// Whether a wire's chain closes: its last co-edge ends where its first
/// starts.
fn wire_is_closed(topo: &Topology, chain: &[CoEdgeId]) -> bool {
    let end_of = |id: CoEdgeId, at_end: bool| {
        let coedge = topo.coedge(id)?;
        let edge = topo.edge(coedge.edge)?;
        Some(if coedge.forward == at_end {
            edge.end
        } else {
            edge.start
        })
    };
    match (chain.first(), chain.last()) {
        (Some(&first), Some(&last)) => {
            end_of(first, false).is_some() && end_of(first, false) == end_of(last, true)
        }
        _ => false,
    }
}

/// The co-edge's partner (`BRepCoEdge.partner`): the next co-edge in the
/// edge's ring, or `None` when the edge has a single co-edge (a boundary
/// edge) or the co-edge dangles.
#[must_use]
pub fn coedge_partner(topo: &Topology, id: CoEdgeId) -> Option<CoEdgeId> {
    let coedge = topo.coedge(id)?;
    let ring = coedge_ring(topo, coedge.edge);
    if ring.len() < 2 {
        return None;
    }
    let position = ring.iter().position(|&c| c == id)?;
    Some(ring[(position + 1) % ring.len()])
}

/// The co-edges of an edge in ring order (`BRepEdge.coEdges`), starting at
/// the edge's stored co-edge. Each use attached later enters the ring right
/// after the stored one, so the ring runs: stored, last attached, ...,
/// second attached.
///
/// With three or more uses, and the first use bounding a face, the ring is
/// sorted by angle around the edge: at the curve point halfway along the
/// edge, each co-edge's direction into its face (the face normal crossed
/// with the co-edge's direction) is measured anticlockwise about the edge
/// tangent from the first co-edge's. Angles within 1e-10 of each other are
/// ordered by the face's normal curvature across the edge, smaller first,
/// then a co-edge running along the edge before one opposed to it. A
/// co-edge whose direction cannot be evaluated (a wire co-edge, a dangling
/// face) keeps its place after the sorted ones.
#[must_use]
pub fn coedge_ring(topo: &Topology, edge: EdgeId) -> Vec<CoEdgeId> {
    let attached: Vec<CoEdgeId> = topo
        .edge_coedges(edge)
        .iter()
        .copied()
        .filter(|&c| topo.coedge(c).is_some())
        .collect();
    let stored = topo
        .edge(edge)
        .and_then(|e| e.coedge)
        .filter(|c| attached.contains(c))
        .or_else(|| attached.first().copied());
    let mut uses: Vec<CoEdgeId> = stored.into_iter().collect();
    uses.extend(attached.iter().rev().filter(|&&c| Some(c) != stored));
    if uses.len() < 3 {
        return uses;
    }
    let Some(first) = topo.coedge(uses[0]) else {
        return uses;
    };
    if first.in_loop().is_none() {
        return uses; // wire co-edges are never sorted
    }
    let Some(frame) = edge_frame(topo, edge) else {
        return uses;
    };
    let Some((reference, _)) = into_face(topo, uses[0], &frame) else {
        return uses;
    };
    let mut keyed: Vec<(f64, f64, bool, usize, CoEdgeId)> = Vec::new();
    let mut unsorted = Vec::new();
    for (order, &id) in uses.iter().enumerate() {
        let Some((direction, curvature)) = into_face(topo, id, &frame) else {
            unsorted.push(id);
            continue;
        };
        let angle = if order == 0 {
            0.0
        } else {
            let a = frame
                .tangent
                .dot(reference.cross(direction))
                .atan2(reference.dot(direction));
            if a < 0.0 {
                a + std::f64::consts::TAU
            } else {
                a
            }
        };
        let forward = topo.coedge(id).is_some_and(|c| c.forward);
        keyed.push((angle, curvature, forward, order, id));
    }
    keyed.sort_by(|a, b| {
        if (a.0 - b.0).abs() >= ANGLE_TOL {
            return a.0.total_cmp(&b.0);
        }
        a.1.total_cmp(&b.1)
            .then_with(|| b.2.cmp(&a.2))
            .then_with(|| a.3.cmp(&b.3))
    });
    let mut ring: Vec<CoEdgeId> = keyed.into_iter().map(|k| k.4).collect();
    ring.extend(unsorted);
    ring
}

/// The point halfway along an edge and the edge's unit tangent there.
struct EdgeFrame {
    point: Point3,
    tangent: Vector3,
}

/// The frame at the edge's parameter midpoint, the tangent following the
/// edge's direction. `None` for a degenerate or unevaluable edge.
fn edge_frame(topo: &Topology, edge: EdgeId) -> Option<EdgeFrame> {
    let edge = topo.edge(edge)?;
    let curve = edge.curve.as_ref()?;
    let range = edge.parameter_range()?;
    if !range.is_bounded() {
        return None;
    }
    let t = 0.5 * (range.start + range.end);
    let point = curve.point_at(t).ok()?;
    let mut tangent = curve.first_derivative(t).ok()?.try_normalized()?;
    if edge.reversed {
        tangent = -tangent;
    }
    Some(EdgeFrame { point, tangent })
}

/// A co-edge's unit direction into its face at the edge frame, and the
/// face's normal curvature in that direction. `None` for a wire co-edge or
/// when the face cannot be evaluated there.
fn into_face(topo: &Topology, id: CoEdgeId, frame: &EdgeFrame) -> Option<(Vector3, f64)> {
    let coedge = topo.coedge(id)?;
    let face = topo.face(topo.loop_(coedge.in_loop()?)?.face)?;
    let mut normal = face.surface.normal_at_point(frame.point).ok()?;
    if face.reversed {
        normal = -normal;
    }
    let along = if coedge.forward {
        frame.tangent
    } else {
        -frame.tangent
    };
    let direction = normal.cross(along).try_normalized()?;
    Some((
        direction,
        normal_curvature(&face.surface, frame.point, normal, direction),
    ))
}

/// The surface's normal curvature at `point` in the tangent direction
/// `direction`, signed against `normal`. Zero when the surface cannot be
/// evaluated there.
fn normal_curvature(surface: &Surface, point: Point3, normal: Vector3, direction: Vector3) -> f64 {
    let Some(uv) = crate::loops::project_uv(surface, point) else {
        return 0.0;
    };
    let Ok(d) = surface.evaluate(uv, 2) else {
        return 0.0;
    };
    // Express the direction in the (du, dv) basis by least squares.
    let (e, f, g) = (d.du.dot(d.du), d.du.dot(d.dv), d.dv.dot(d.dv));
    let det = e * g - f * f;
    if det.abs() <= f64::MIN_POSITIVE {
        return 0.0;
    }
    let (pu, pv) = (d.du.dot(direction), d.dv.dot(direction));
    let a = (g * pu - f * pv) / det;
    let b = (e * pv - f * pu) / det;
    let first = e * a * a + 2.0 * f * a * b + g * b * b;
    if first <= f64::MIN_POSITIVE {
        return 0.0;
    }
    let second = (d.duu * (a * a) + d.duv * (2.0 * a * b) + d.dvv * (b * b)).dot(normal);
    second / first
}

/// The co-edges of a wire in walk order (`BRepWire.coEdges`).
///
/// The walk starts at the wire's first co-edge and follows the chain of
/// connected edges: from each co-edge it continues at the vertex its
/// direction leads to, else at the vertex it came from. Other branches met
/// at a vertex are set aside and walked once the current branch ends, and
/// every co-edge is visited once; co-edges the walk cannot reach follow in
/// stored order. The visited edges, without repeats, then give the result:
/// every co-edge of each edge in ring order, this wire's or not.
#[must_use]
pub fn wire_coedges(topo: &Topology, wire: WireId) -> Vec<CoEdgeId> {
    let Some(part) = topo.wire(wire) else {
        return Vec::new();
    };
    let members: Vec<CoEdgeId> = part
        .coedges
        .iter()
        .copied()
        .filter(|&c| topo.coedge(c).is_some_and(|x| x.in_wire() == Some(wire)))
        .collect();
    let ends = |id: CoEdgeId| -> Option<(crate::ids::VertexId, crate::ids::VertexId)> {
        let c = topo.coedge(id)?;
        let e = topo.edge(c.edge)?;
        Some(if c.forward {
            (e.start, e.end)
        } else {
            (e.end, e.start)
        })
    };
    let mut visited = vec![false; members.len()];
    let mut order: Vec<EdgeId> = Vec::new();
    let mut pending: Vec<usize> = Vec::new();
    let mut next_start = 0;
    loop {
        // The next co-edge to walk from: a set-aside branch, else the first
        // co-edge not yet visited.
        let start = loop {
            if let Some(i) = pending.pop() {
                if !visited[i] {
                    break Some(i);
                }
                continue;
            }
            while next_start < members.len() && visited[next_start] {
                next_start += 1;
            }
            break (next_start < members.len()).then_some(next_start);
        };
        let Some(mut current) = start else {
            break;
        };
        loop {
            visited[current] = true;
            if let Some(c) = topo.coedge(members[current])
                && !order.contains(&c.edge)
            {
                order.push(c.edge);
            }
            let Some((from, to)) = ends(members[current]) else {
                break;
            };
            let touching = |v: crate::ids::VertexId, visited: &[bool]| -> Vec<usize> {
                (0..members.len())
                    .filter(|&j| {
                        !visited[j] && ends(members[j]).is_some_and(|(a, b)| a == v || b == v)
                    })
                    .collect()
            };
            let mut ahead = touching(to, &visited);
            let mut behind = touching(from, &visited);
            behind.retain(|j| !ahead.contains(j));
            let next = if ahead.is_empty() {
                if behind.is_empty() {
                    None
                } else {
                    Some(behind.remove(0))
                }
            } else {
                Some(ahead.remove(0))
            };
            // Branches not taken wait their turn.
            for j in ahead.into_iter().chain(behind).rev() {
                pending.push(j);
            }
            match next {
                Some(j) => current = j,
                None => break,
            }
        }
    }
    let mut result = Vec::with_capacity(members.len());
    for edge in order {
        for id in coedge_ring(topo, edge) {
            if !result.contains(&id) {
                result.push(id);
            }
        }
    }
    result
}

/// The faces next to `face` across its edges: for each of the face's edges
/// in turn ([`Topology::face_edges`]), the edge's faces other than `face`
/// ([`Topology::edge_faces`]). A face sharing several edges with `face` is
/// listed once per shared edge.
#[must_use]
pub fn adjacent_faces(topo: &Topology, face: FaceId) -> Vec<FaceId> {
    let mut result = Vec::new();
    if topo.face(face).is_none() {
        return result;
    }
    for edge in topo.face_edges(face) {
        for neighbor in topo.edge_faces(edge) {
            if neighbor != face && topo.face(neighbor).is_some() {
                result.push(neighbor);
            }
        }
    }
    result
}

/// Every face reachable from `seed` by crossing edges (flood fill), including
/// the seed, in breadth-first order. A dangling seed or a dangling neighbour
/// fails closed: the flood fill simply does not reach them (the seed itself is
/// only visited when it resolves to a real face), so traversal never panics on
/// malformed parts.
#[must_use]
pub fn connected_faces(topo: &Topology, seed: FaceId) -> Vec<FaceId> {
    let mut seen = vec![false; topo.parts().faces.len()];
    let mut order = Vec::new();
    // A dangling seed resolves to no face: fail closed with an empty result.
    let Some(seed_slot) = face_slot(&seen, seed) else {
        return order;
    };
    seen[seed_slot] = true;
    let mut queue = VecDeque::from([seed]);
    while let Some(face) = queue.pop_front() {
        order.push(face);
        for neighbor in adjacent_faces(topo, face) {
            if let Some(slot) = face_slot(&seen, neighbor)
                && !seen[slot]
            {
                seen[slot] = true;
                queue.push_back(neighbor);
            }
        }
    }
    order
}

/// The `seen` slot of a face id, or `None` when the id dangles past the face
/// arena.
fn face_slot(seen: &[bool], id: FaceId) -> Option<usize> {
    usize::try_from(id.index())
        .ok()
        .filter(|&index| index < seen.len())
}
