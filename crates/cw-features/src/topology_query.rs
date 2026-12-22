//! Read-only queries on registered body topology that the feature checks use:
//! face adjacency through shared edges, tangent face chains, free edges and
//! edge end points. These read the shape; they build nothing.

use std::collections::BTreeSet;

use cw_math::Point3;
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

/// Whether `edge` is a free edge: used by exactly one face side (a boundary
/// edge of an open sheet).
pub(crate) fn is_free_edge(topo: &Topology, edge: EdgeId) -> bool {
    topo.edge_coedges(edge).len() == 1
}

/// The start and end points of `edge`.
pub(crate) fn edge_end_points(topo: &Topology, edge: EdgeId) -> Option<(Point3, Point3)> {
    let e = topo.edge(edge)?;
    Some((topo.vertex(e.start)?.point, topo.vertex(e.end)?.point))
}

/// Whether `edge` is closed (it starts and ends on the same vertex).
pub(crate) fn is_closed_edge(topo: &Topology, edge: EdgeId) -> bool {
    topo.edge(edge).is_some_and(cw_topology::Edge::is_closed)
}
