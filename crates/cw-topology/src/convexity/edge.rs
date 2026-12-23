//! An edge's convexity class as the queries see it: the stored class, or
//! the class computed from the faces where the whole edge has one; and the
//! faces reached from a face across edges.

use cw_math::Interval;

use super::TANGENT_TOL;
use super::analyzer::calc_cvty_segments;
use super::cvty::EdgeConvexity;
use super::triple::TripleProduct;
use crate::ids::{CoEdgeId, EdgeId, FaceId};
use crate::topology::Topology;
use crate::traversal::coedge_partner;

/// The class of `edge`'s convexity over its whole length, computed from
/// its two faces with tangent tolerance `tol` over `range` of the curve's
/// parameters (the whole edge where `None`): `Some` where the edge is one
/// stretch of one class, `None` where it has no triple-product function or
/// its class changes along it.
#[must_use]
pub fn const_type(
    topo: &Topology,
    edge: EdgeId,
    tol: f64,
    range: Option<Interval>,
) -> Option<EdgeConvexity> {
    if TripleProduct::of_edge(topo, edge).is_none() {
        return Some(EdgeConvexity::Unknown);
    }
    match calc_cvty_segments(topo, edge, tol, range).as_slice() {
        [one] => Some(one.class),
        _ => None,
    }
}

/// The edge's convexity class: the stored class, or (where it stores
/// [`EdgeConvexity::Unknown`]) the class of the whole edge computed with
/// the default tangent tolerance, [`EdgeConvexity::Unknown`] where it has
/// none.
#[must_use]
pub fn edge_convexity(topo: &Topology, edge: EdgeId) -> EdgeConvexity {
    let Some(e) = topo.edge(edge) else {
        return EdgeConvexity::Unknown;
    };
    if e.convexity != EdgeConvexity::Unknown {
        return e.convexity;
    }
    const_type(topo, edge, TANGENT_TOL, None).unwrap_or(EdgeConvexity::Unknown)
}

/// The convexity class the edge query reports, with its numeric values.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EdgeConvexityType {
    /// The edge has no two faces to class it by.
    Undefined = 0,
    /// The class changes along the edge.
    Mixed = 1,
    /// The faces meet tangentially.
    Tangent = 2,
    /// The faces fold back on each other.
    Knife = 3,
    /// The faces meet at a convex angle.
    Convex = 4,
    /// The faces meet at a concave angle.
    Concave = 5,
}

impl EdgeConvexityType {
    /// The query class of a stored or computed class.
    #[must_use]
    pub const fn of(class: EdgeConvexity) -> Self {
        match class {
            EdgeConvexity::Concave => Self::Concave,
            EdgeConvexity::Tangent | EdgeConvexity::SmoothG2 => Self::Tangent,
            EdgeConvexity::Convex => Self::Convex,
            EdgeConvexity::Knife => Self::Knife,
            EdgeConvexity::Unknown => Self::Undefined,
        }
    }
}

/// The edge's convexity as the query reports it: the stored class where it
/// is set; otherwise [`EdgeConvexityType::Undefined`] where the edge has no
/// two faces to class it by, the class of the whole edge where it has one,
/// and [`EdgeConvexityType::Mixed`] where its class changes along it.
#[must_use]
pub fn edge_convexity_type(topo: &Topology, edge: EdgeId) -> EdgeConvexityType {
    let Some(e) = topo.edge(edge) else {
        return EdgeConvexityType::Undefined;
    };
    if e.convexity != EdgeConvexity::Unknown {
        return EdgeConvexityType::of(e.convexity);
    }
    if TripleProduct::of_edge(topo, edge).is_none() {
        return EdgeConvexityType::Undefined;
    }
    match calc_cvty_segments(topo, edge, TANGENT_TOL, None).as_slice() {
        [one] => EdgeConvexityType::of(one.class),
        _ => EdgeConvexityType::Mixed,
    }
}

/// The co-edges of `face`: its loops in order, each from its first co-edge.
fn face_coedges(topo: &Topology, face: FaceId) -> Vec<CoEdgeId> {
    topo.face_loops(face)
        .iter()
        .flat_map(|&l| topo.loop_coedges(l).to_vec())
        .collect()
}

/// The faces reached from `seed` across edges, in the order reached: each
/// co-edge of the work list (at first the seed's co-edges) in turn crosses
/// to its partner's face, which is added where it is not yet listed (and,
/// with `tangent_only`, where the partner's edge is tangent). With
/// `propagate`, an added face's co-edges join the work list (one entry for
/// each co-edge of its ring not yet on the list). The seed is listed only
/// where it is reached back.
#[must_use]
pub fn find_connected_faces(
    topo: &Topology,
    seed: FaceId,
    propagate: bool,
    tangent_only: bool,
) -> Vec<FaceId> {
    let mut faces = Vec::new();
    if topo.face(seed).is_none() {
        return faces;
    }
    let mut work = face_coedges(topo, seed);
    let mut i = 0;
    while i < work.len() {
        let c = work[i];
        i += 1;
        let Some(p) = coedge_partner(topo, c) else {
            continue;
        };
        let Some(face) = topo
            .coedge(p)
            .and_then(|co| co.in_loop())
            .and_then(|l| topo.loop_(l))
            .map(|l| l.face)
        else {
            continue;
        };
        if faces.contains(&face) {
            continue;
        }
        if tangent_only {
            let Some(edge) = topo.coedge(p).map(|co| co.edge) else {
                continue;
            };
            if edge_convexity_type(topo, edge) != EdgeConvexityType::Tangent {
                continue;
            }
        }
        faces.push(face);
        if propagate {
            for c2 in face_coedges(topo, face) {
                let mut q = coedge_partner(topo, c2);
                while let Some(member) = q {
                    if member == c2 {
                        break;
                    }
                    if !work.contains(&member) {
                        work.push(c2);
                    }
                    q = coedge_partner(topo, member);
                }
            }
        }
    }
    faces
}

/// The faces reached from `face` across tangent edges
/// (`BRepFace.tangentiallyConnectedFaces`).
#[must_use]
pub fn tangent_faces(topo: &Topology, face: FaceId) -> Vec<FaceId> {
    find_connected_faces(topo, face, true, true)
}
