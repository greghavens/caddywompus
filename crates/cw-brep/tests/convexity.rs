//! Edge convexity and the dihedral turn, by the kernel's triple-product rule.

use std::f64::consts::FRAC_PI_2;

use cw_brep::convexity::EdgeConvexity;
use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};

/// Every edge of a box joins two faces at a right angle, turning outward: all twelve
/// are convex and none concave, each with a dihedral turn of π/2.
#[test]
fn box_edges_are_convex_at_a_right_angle() {
    let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 3.0, 4.0)
        .expect("box");
    let body = TemporaryBRepManager::get()
        .create_box(&obb)
        .expect("box body");
    let edges = body.edges();
    assert_eq!(edges.len(), 12);
    assert_eq!(body.convex_edges(), edges);
    assert!(body.concave_edges().is_empty());
    for e in edges {
        assert_eq!(body.edge_convexity(e), Ok(EdgeConvexity::Convex));
        let range = body
            .edge(e)
            .expect("edge")
            .curve
            .as_ref()
            .expect("curve")
            .parameter_range();
        let mid = 0.5 * (range.start + range.end);
        let angle = body
            .edge_dihedral_angle(e, mid)
            .expect("angle")
            .expect("two faces");
        assert!((angle - FRAC_PI_2).abs() < 1e-12, "angle {angle}");
    }
}

/// A cylinder's two rim circles are convex; its seam joins the side face to itself
/// tangentially.
#[test]
fn cylinder_rims_convex_and_seam_tangent() {
    let body = TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 1.0)
        .expect("cylinder");
    let mut convex = 0;
    let mut tangent = 0;
    for e in body.edges() {
        match body.edge_convexity(e).expect("convexity") {
            EdgeConvexity::Convex => convex += 1,
            EdgeConvexity::Tangent => tangent += 1,
            other => panic!("unexpected {other:?}"),
        }
    }
    assert_eq!(convex, 2);
    assert_eq!(tangent, body.edges().len() - 2);
}
