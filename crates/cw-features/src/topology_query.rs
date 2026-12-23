//! Read-only queries on registered body topology that the feature checks use:
//! face adjacency through shared edges, tangent face chains and free edges.
//! These read the shape; they build nothing.

use std::collections::BTreeSet;

use cw_math::eval::SurfaceEvaluator;
use cw_topology::{EdgeId, FaceId, Topology};

/// The largest cross-product length of two unit normals that still counts as
/// tangent (the faces meet smoothly across their shared edge).
const TANGENT_TOL: f64 = 1e-6;

/// The edges bounding `face`, in loop order.
pub(crate) fn face_edges(topo: &Topology, face: FaceId) -> Vec<EdgeId> {
    topo.face_loops(face)
        .iter()
        .flat_map(|l| topo.loop_coedges(*l).iter())
        .filter_map(|c| topo.coedge(*c).map(|c| c.edge))
        .collect()
}

/// The faces that share at least one edge with `face`, excluding `face`.
pub(crate) fn adjacent_faces(topo: &Topology, face: FaceId) -> BTreeSet<FaceId> {
    face_edges(topo, face)
        .into_iter()
        .flat_map(|e| topo.edge_faces(e))
        .filter(|f| *f != face)
        .collect()
}

/// Whether the two faces meet smoothly across `edge`: their surface normals at
/// the edge's start point are parallel (either sign).
fn tangent_across(topo: &Topology, edge: EdgeId, a: FaceId, b: FaceId) -> bool {
    let Some(p) = topo
        .edge(edge)
        .and_then(|e| topo.vertex(e.start))
        .map(|v| v.point)
    else {
        return false;
    };
    let normal = |f: FaceId| {
        topo.face(f)
            .and_then(|face| face.surface.normal_at_point(p).ok())
            .and_then(cw_math::Vector3::try_normalized)
    };
    match (normal(a), normal(b)) {
        (Some(na), Some(nb)) => na.cross(nb).length() <= TANGENT_TOL,
        _ => false,
    }
}

/// `faces` grown by every face reached through a smooth (tangent) shared edge,
/// repeatedly, in first-reached order.
pub(crate) fn tangent_chain(topo: &Topology, faces: &[FaceId]) -> Vec<FaceId> {
    let mut out: Vec<FaceId> = Vec::new();
    for f in faces {
        if !out.contains(f) {
            out.push(*f);
        }
    }
    let mut i = 0;
    while i < out.len() {
        let face = out[i];
        for edge in face_edges(topo, face) {
            for other in topo.edge_faces(edge) {
                if other != face && !out.contains(&other) && tangent_across(topo, edge, face, other)
                {
                    out.push(other);
                }
            }
        }
        i += 1;
    }
    out
}

/// Whether `faces` form one set connected through shared edges.
pub(crate) fn faces_connected(topo: &Topology, faces: &[FaceId]) -> bool {
    let Some(first) = faces.first() else {
        return true;
    };
    let set: BTreeSet<FaceId> = faces.iter().copied().collect();
    let mut reached = BTreeSet::from([*first]);
    let mut stack = vec![*first];
    while let Some(face) = stack.pop() {
        for other in adjacent_faces(topo, face) {
            if set.contains(&other) && reached.insert(other) {
                stack.push(other);
            }
        }
    }
    reached.len() == set.len()
}

/// Whether the topology is a solid: it has shells, every shell is closed and
/// no edge is free (a body with faces taken away is open).
pub(crate) fn is_solid(topo: &Topology) -> bool {
    let parts = topo.parts();
    !parts.shells.is_empty()
        && parts.shells.iter().all(|s| s.closed)
        && (0..parts.edges.len()).all(|i| !is_free_edge(topo, EdgeId::new(i as u32)))
}

/// Whether `edge` is a free edge: used by exactly one face side (a boundary
/// edge of an open sheet).
pub(crate) fn is_free_edge(topo: &Topology, edge: EdgeId) -> bool {
    topo.edge_coedges(edge).len() == 1
}

/// The free edges joined end to end with a free edge, walking out from both
/// of its ends through vertices shared by exactly two free edges, ordered
/// from the far end on the start side to the far end on the end side. A
/// closed edge (one vertex) is returned alone.
pub(crate) fn free_edge_chain(topo: &Topology, edge: EdgeId) -> Vec<EdgeId> {
    let Some(e) = topo.edge(edge) else {
        return vec![edge];
    };
    if e.start == e.end {
        return vec![edge];
    }
    let free: Vec<EdgeId> = (0..topo.parts().edges.len())
        .filter_map(|i| u32::try_from(i).ok().map(EdgeId::new))
        .filter(|&id| topo.edge(id).is_some() && is_free_edge(topo, id))
        .collect();
    let at = |vertex, skip: &[EdgeId]| -> Option<EdgeId> {
        let users: Vec<EdgeId> = free
            .iter()
            .copied()
            .filter(|&id| {
                topo.edge(id)
                    .is_some_and(|x| x.start == vertex || x.end == vertex)
            })
            .collect();
        if users.len() != 2 {
            return None;
        }
        users.into_iter().find(|id| !skip.contains(id))
    };
    let mut chain = vec![edge];
    let walk = |from_vertex, chain: &mut Vec<EdgeId>, front: bool| {
        let mut vertex = from_vertex;
        while let Some(next) = at(vertex, chain) {
            let Some(n) = topo.edge(next) else { break };
            vertex = if n.start == vertex { n.end } else { n.start };
            if front {
                chain.insert(0, next);
            } else {
                chain.push(next);
            }
        }
    };
    walk(e.start, &mut chain, true);
    walk(e.end, &mut chain, false);
    chain
}
