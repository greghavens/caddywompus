//! The inward form of cylinders and cones: the kernel stores a surface whose
//! normals point toward its axis with a negative cosine of its half-angle.
//! Turning a surface inward keeps every point and reverses every normal, and
//! a point's parameters still lead back to it.

use cw_geom::{Cone, Cylinder, EllipticalCone};
use cw_math::eval::SurfaceEvaluator;
use cw_math::{Point2, Point3, Vector3};

fn samples() -> Vec<Point2> {
    let mut out = Vec::new();
    for i in 0..5 {
        for j in 0..7 {
            out.push(Point2::new(
                -0.6 + 0.3 * f64::from(i),
                -3.0 + 0.9 * f64::from(j),
            ));
        }
    }
    out
}

fn same_points_reversed_normals<S: SurfaceEvaluator>(outward: &S, inward: &S) {
    for uv in samples() {
        let (p, q) = (outward.point_at(uv).unwrap(), inward.point_at(uv).unwrap());
        assert!(p.distance_to(q) < 1e-12, "{uv:?}: {p:?} vs {q:?}");
        let (n, m) = (
            outward.normal_at_parameter(uv).unwrap(),
            inward.normal_at_parameter(uv).unwrap(),
        );
        assert!((n + m).length() < 1e-12, "{uv:?}: {n:?} vs {m:?}");
    }
}

fn round_trips<S: SurfaceEvaluator>(s: &S) {
    for uv in samples() {
        let p = s.point_at(uv).unwrap();
        let back = s.point_at(s.parameter_at_point(p).unwrap()).unwrap();
        assert!(p.distance_to(back) < 1e-9, "{uv:?}: {p:?} -> {back:?}");
    }
}

#[test]
fn an_inward_cylinder_keeps_its_points_and_turns_its_normals() {
    let outward = Cylinder::create(Point3::new(1.0, 2.0, 3.0), Vector3::Z, 2.0).unwrap();
    let mut inward = outward;
    assert!(!inward.is_inward());
    inward.set_inward(true);
    assert!(inward.is_inward());
    same_points_reversed_normals(&outward, &inward);
    round_trips(&inward);
    inward.set_inward(false);
    assert_eq!(inward, outward);
}

#[test]
fn an_inward_cone_keeps_its_points_and_turns_its_normals() {
    let outward = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 0.4).unwrap();
    let mut inward = outward;
    inward.set_inward(true);
    assert!(inward.is_inward());
    same_points_reversed_normals(&outward, &inward);
    assert!(outward.apex().distance_to(inward.apex()) < 1e-12);
    round_trips(&outward);
    round_trips(&inward);
}

#[test]
fn an_inward_elliptical_cone_keeps_its_points_and_turns_its_normals() {
    let outward =
        EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, 0.3).unwrap();
    let mut inward = outward;
    inward.set_inward(true);
    same_points_reversed_normals(&outward, &inward);
    round_trips(&inward);
}

/// The half-angle setter stores a negative angle with both values negated,
/// which is the inward form of the cone of that angle.
#[test]
fn a_setter_cone_with_a_negative_angle_is_inward_and_inverts() {
    let mut c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 0.5).unwrap();
    c.set_half_angle(-0.5).unwrap();
    assert!(c.is_inward());
    round_trips(&c);
}
