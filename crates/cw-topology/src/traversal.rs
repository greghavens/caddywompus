//! Traversal: cyclic neighbours in a loop, edge partners, face adjacency and
//! flood fill.
//!
//! `coedge_next`/`coedge_previous` are the cyclic neighbours of
//! `BRepCoEdge.next`/`previous`. `coedge_partner` is `BRepCoEdge.partner`: the
//! co-edge of the same edge on the adjacent face, null on a boundary (open)
//! edge; for a non-manifold edge with more than two co-edges the first other
//! co-edge is returned (which one Fusion returns is unconfirmed, see
//! `UNCERTAIN.md`). `adjacent_faces` collects the faces next to a face across
//! its edges (the full adjacency; `BRepFace.tangentiallyConnectedFaces` is the
//! smooth subset). `connected_faces` floods the adjacency from a seed face.

use std::collections::VecDeque;

use crate::ids::{CoEdgeId, FaceId};
use crate::topology::Topology;

/// The next co-edge in the loop (cyclic), or `None` when the co-edge or its
/// loop dangles. A loop holding a single co-edge has it as its own next.
#[must_use]
pub fn coedge_next(topo: &Topology, id: CoEdgeId) -> Option<CoEdgeId> {
    neighbour(topo, id, 1)
}

/// The previous co-edge in the loop (cyclic), or `None` when the co-edge or
/// its loop dangles.
#[must_use]
pub fn coedge_previous(topo: &Topology, id: CoEdgeId) -> Option<CoEdgeId> {
    neighbour(topo, id, -1)
}

/// Steps `step` positions through the co-edge's loop, cyclically.
fn neighbour(topo: &Topology, id: CoEdgeId, step: isize) -> Option<CoEdgeId> {
    let coedge = topo.coedge(id)?;
    let loop_ = topo.loop_(coedge.in_loop)?;
    let n = loop_.coedges.len();
    if n == 0 {
        return None;
    }
    let position = loop_.coedges.iter().position(|&c| c == id)?;
    let next = (position as isize + step).rem_euclid(n as isize) as usize;
    Some(loop_.coedges[next])
}

/// The co-edge of the same edge on the adjacent face (`BRepCoEdge.partner`):
/// the first other co-edge of the edge, or `None` on a boundary edge (the edge
/// has a single co-edge).
#[must_use]
pub fn coedge_partner(topo: &Topology, id: CoEdgeId) -> Option<CoEdgeId> {
    let coedge = topo.coedge(id)?;
    topo.edge_coedges(coedge.edge)
        .iter()
        .copied()
        .find(|&other| other != id)
}

/// The faces next to `face` across its edges, in traversal order, deduplicated
/// and excluding the face itself. Every co-edge of the face's loops contributes
/// all the edge's other co-edges, so a non-manifold edge (more than two uses)
/// contributes every face using it, not just the first partner; the same set of
/// faces is reachable from every seed. A neighbour whose co-edge, loop or face
/// dangles is skipped.
#[must_use]
pub fn adjacent_faces(topo: &Topology, face: FaceId) -> Vec<FaceId> {
    let mut result = Vec::new();
    let Some(part) = topo.face(face) else {
        return result;
    };
    for &loop_id in &part.loops {
        for &coedge in topo.loop_coedges(loop_id) {
            let Some(edge) = topo.coedge(coedge).map(|c| c.edge) else {
                continue;
            };
            for &other in topo.edge_coedges(edge) {
                if let Some(neighbor) = topo
                    .coedge(other)
                    .and_then(|c| topo.loop_(c.in_loop))
                    .map(|l| l.face)
                    .filter(|&n| topo.face(n).is_some())
                    && neighbor != face
                    && !result.contains(&neighbor)
                {
                    result.push(neighbor);
                }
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
