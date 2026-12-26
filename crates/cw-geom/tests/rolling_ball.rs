//! The exact parameterization of a rolling-ball blend.

use std::f64::consts::FRAC_PI_2;

use cw_geom::blend::RollingBall;
use cw_geom::surface::Plane;
use cw_geom::{NurbsCurve3, Surface};
use cw_math::{Point2, Point3, Vector3};

/// A ball of radius 1 rolled between the planes z = 0 and x = 0: its centre runs along
/// the line x = z = 1, the parameter being y.
fn corner_blend() -> RollingBall {
    let floor = Plane::create_using_directions(
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
    )
    .expect("floor");
    let wall = Plane::create_using_directions(
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
    )
    .expect("wall");
    let spine = NurbsCurve3::create_non_rational(
        &[Point3::new(1.0, 0.0, 1.0), Point3::new(1.0, 10.0, 1.0)],
        1,
        &[0.0, 0.0, 10.0, 10.0],
        false,
    )
    .expect("spine");
    RollingBall {
        supports: [Surface::Plane(floor), Surface::Plane(wall)],
        radii: [1.0, 1.0],
        spine,
        v_periodic: false,
        spine_safe_range: (None, None),
    }
}

/// The point at fraction `s` of the quarter arc from the floor contact to the wall
/// contact, at spine parameter `t`.
fn on_arc(s: f64, t: f64) -> Point3 {
    let a = s * FRAC_PI_2;
    Point3::new(1.0 - a.sin(), t, 1.0 - a.cos())
}

/// `u` is the angle from the first support's contact over the arc's whole angle and `v`
/// the spine parameter whose section holds the point; neither is clamped to the blend,
/// so a point a little past either edge gets a `u` a little below 0 or above 1.
#[test]
fn parameters_are_section_angle_and_spine_parameter() {
    let b = corner_blend();
    for &(s, t) in &[
        (0.0, 2.0),
        (0.25, 3.5),
        (0.5, 5.0),
        (1.0, 7.25),
        (-0.01, 4.0),
        (1.02, 6.0),
    ] {
        let got = b
            .parameters(on_arc(s, t), Some(Point2::new(0.5, t + 0.3)))
            .expect("parameters");
        assert!((got.x - s).abs() < 1e-12, "u {} for {s}", got.x);
        assert!((got.y - t).abs() < 1e-9, "v {} for {t}", got.y);
    }
}

/// A true spine point lies on both supports offset by the radius, in the plane normal to
/// the fitted spine at its parameter.
#[test]
fn spine_points_lie_on_both_offsets() {
    let b = corner_blend();
    for t in [0.0, 1.5, 9.0] {
        let c = b.spine_point(t).expect("spine point");
        assert!((c.z - 1.0).abs() < 1e-12 && (c.x - 1.0).abs() < 1e-12);
        assert!((c.y - t).abs() < 1e-12);
    }
}
