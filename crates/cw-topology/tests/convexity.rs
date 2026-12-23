//! Edge convexity from the triple product of the edge tangent and the two
//! faces' outward normals.

mod common;

use common::{line, p3, v3};
use cw_geom::{Plane, Surface};
use cw_math::Interval;
use cw_math::{Point3, Vector3};
use cw_topology::convexity::{EdgeConvexity, TripleProduct, calc_cvty_segments};
use cw_topology::{EdgeId, Topology};

/// Two planar faces sharing the edge from (0,0,0) to (1,0,0): the top face
/// over y in [0, 1] with normal +z, and a second face through the edge
/// whose far side is `far` (two points, in loop order after the shared edge
/// runs backwards) with outward normal `normal`.
fn two_faces(far: [Point3; 2], normal: Vector3) -> (Topology, EdgeId) {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let v: Vec<_> = [
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(0.0, 1.0, 0.0),
        far[0],
        far[1],
    ]
    .iter()
    .map(|&p| topo.add_vertex(p))
    .collect();
    let pt = |topo: &Topology, i: usize| topo.vertex(v[i]).unwrap().point;
    let edge = |topo: &mut Topology, a: usize, b: usize| {
        let curve = line(pt(topo, a), pt(topo, b));
        topo.add_edge(curve, v[a], v[b]).unwrap()
    };
    let shared = edge(&mut topo, 0, 1);
    let top_edges = [
        shared,
        edge(&mut topo, 1, 2),
        edge(&mut topo, 2, 3),
        edge(&mut topo, 3, 0),
    ];
    let top = topo
        .add_face(
            Surface::Plane(Plane::create(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0)).unwrap()),
            shell,
        )
        .unwrap();
    let l = topo.add_loop(top).unwrap();
    for e in top_edges {
        topo.add_coedge(e, l, true).unwrap();
    }
    // The second face: the shared edge backwards, then 0 -> far[0] -> far[1] -> 1.
    let a = edge(&mut topo, 0, 4);
    let b = edge(&mut topo, 4, 5);
    let c = edge(&mut topo, 5, 1);
    let wall = topo
        .add_face(
            Surface::Plane(Plane::create(p3(0.0, 0.0, 0.0), normal).unwrap()),
            shell,
        )
        .unwrap();
    let l = topo.add_loop(wall).unwrap();
    for (e, fwd) in [(shared, false), (a, true), (b, true), (c, true)] {
        topo.add_coedge(e, l, fwd).unwrap();
    }
    (topo, shared)
}

#[test]
fn a_wall_falling_away_meets_the_top_convexly() {
    let (topo, e) = two_faces([p3(0.0, 0.0, -1.0), p3(1.0, 0.0, -1.0)], v3(0.0, -1.0, 0.0));
    let f = TripleProduct::of_edge(&topo, e).unwrap().evaluate(0.5);
    assert!((f.f - 1.0).abs() < 1e-12, "{f:?}");
    assert!(f.df.abs() < 1e-12 && f.d2f.abs() < 1e-12);
}

#[test]
fn a_wall_rising_above_meets_the_top_concavely() {
    let (topo, e) = two_faces([p3(0.0, 0.0, 1.0), p3(1.0, 0.0, 1.0)], v3(0.0, 1.0, 0.0));
    let f = TripleProduct::of_edge(&topo, e).unwrap().evaluate(0.5);
    assert!((f.f + 1.0).abs() < 1e-12, "{f:?}");
}

#[test]
fn a_coplanar_continuation_is_tangent() {
    let (topo, e) = two_faces([p3(0.0, -1.0, 0.0), p3(1.0, -1.0, 0.0)], v3(0.0, 0.0, 1.0));
    let f = TripleProduct::of_edge(&topo, e).unwrap().evaluate(0.5);
    assert!(f.f.abs() < 1e-12, "{f:?}");
    assert!(f.point.cvty.has(cw_topology::convexity::Cvty::TANGENT));
}

/// The sine of one degree, the tangent tolerance faces are walked with.
const TOL: f64 = 0.017_452_406_437_283_51;

#[test]
fn a_convex_edge_is_one_convex_stretch() {
    let (topo, e) = two_faces([p3(0.0, 0.0, -1.0), p3(1.0, 0.0, -1.0)], v3(0.0, -1.0, 0.0));
    let segs = calc_cvty_segments(&topo, e, TOL, None);
    assert_eq!(segs.len(), 1, "{segs:?}");
    assert_eq!(segs[0].class, EdgeConvexity::Convex);
    assert_eq!(segs[0].start, 0.0);
    assert_eq!(segs[0].point, v3(0.0, 0.0, 0.0));
}

#[test]
fn a_concave_edge_is_one_concave_stretch() {
    let (topo, e) = two_faces([p3(0.0, 0.0, 1.0), p3(1.0, 0.0, 1.0)], v3(0.0, 1.0, 0.0));
    let segs = calc_cvty_segments(&topo, e, TOL, None);
    assert_eq!(segs.len(), 1, "{segs:?}");
    assert_eq!(segs[0].class, EdgeConvexity::Concave);
}

#[test]
fn a_coplanar_edge_is_one_tangent_stretch() {
    let (topo, e) = two_faces([p3(0.0, -1.0, 0.0), p3(1.0, -1.0, 0.0)], v3(0.0, 0.0, 1.0));
    let segs = calc_cvty_segments(&topo, e, TOL, None);
    assert_eq!(segs.len(), 1, "{segs:?}");
    assert_eq!(segs[0].class, EdgeConvexity::Tangent);
}

#[test]
fn a_range_limits_the_stretches_to_the_edge() {
    let (topo, e) = two_faces([p3(0.0, 0.0, -1.0), p3(1.0, 0.0, -1.0)], v3(0.0, -1.0, 0.0));
    let segs = calc_cvty_segments(&topo, e, TOL, Some(Interval::new(0.25, 0.75)));
    assert_eq!(segs.len(), 1, "{segs:?}");
    assert_eq!(segs[0].start, 0.25);
    assert_eq!(segs[0].point, v3(0.25, 0.0, 0.0));
    // A range past the edge's end keeps only the part on the edge.
    let segs = calc_cvty_segments(&topo, e, TOL, Some(Interval::new(0.5, 3.0)));
    assert_eq!(segs.len(), 1, "{segs:?}");
    assert_eq!(segs[0].start, 0.5);
    // A range off the edge gives nothing.
    assert!(calc_cvty_segments(&topo, e, TOL, Some(Interval::new(2.0, 3.0))).is_empty());
}

#[test]
fn tangent_faces_cross_only_tangent_edges_and_leave_out_the_seed() {
    use cw_topology::convexity::tangent_faces;
    let (topo, _) = two_faces([p3(0.0, -1.0, 0.0), p3(1.0, -1.0, 0.0)], v3(0.0, 0.0, 1.0));
    let (top, wall) = (cw_topology::FaceId::new(0), cw_topology::FaceId::new(1));
    assert_eq!(tangent_faces(&topo, top), vec![wall]);
    assert_eq!(tangent_faces(&topo, wall), vec![top]);
    let (topo, _) = two_faces([p3(0.0, 0.0, -1.0), p3(1.0, 0.0, -1.0)], v3(0.0, -1.0, 0.0));
    assert!(tangent_faces(&topo, top).is_empty());
}

#[test]
fn a_stored_class_overrides_the_computed_one() {
    use cw_topology::convexity::{
        EdgeConvexityType, edge_convexity, edge_convexity_type, tangent_faces,
    };
    let (mut topo, e) = two_faces([p3(0.0, -1.0, 0.0), p3(1.0, -1.0, 0.0)], v3(0.0, 0.0, 1.0));
    assert_eq!(edge_convexity(&topo, e), EdgeConvexity::Tangent);
    assert_eq!(edge_convexity_type(&topo, e), EdgeConvexityType::Tangent);
    topo.set_edge_convexity(e, EdgeConvexity::Convex).unwrap();
    assert_eq!(edge_convexity(&topo, e), EdgeConvexity::Convex);
    assert_eq!(edge_convexity_type(&topo, e), EdgeConvexityType::Convex);
    assert!(tangent_faces(&topo, cw_topology::FaceId::new(0)).is_empty());
}

#[test]
fn an_edge_with_one_face_has_no_class() {
    use cw_topology::convexity::{EdgeConvexityType, edge_convexity, edge_convexity_type};
    let (topo, _) = two_faces([p3(0.0, 0.0, -1.0), p3(1.0, 0.0, -1.0)], v3(0.0, -1.0, 0.0));
    let boundary = cw_topology::EdgeId::new(1);
    assert_eq!(edge_convexity(&topo, boundary), EdgeConvexity::Unknown);
    assert_eq!(
        edge_convexity_type(&topo, boundary),
        EdgeConvexityType::Undefined
    );
}
