//! Pins of behaviour not yet confirmed against Fusion.
//!
//! Each test matches one numbered item of the crate's `UNCERTAIN.md` and is ignored until a
//! differential run against Fusion confirms it. Run them with `cargo test -- --ignored`.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use cw_geom::conventions::{
    AS_INFINITE_LINE_NORMALIZES, CONE_SECTION_CAP_EXTENT,
    CONE_SECTION_DIRECTION_FOLLOWS_N_CROSS_AXIS, CONE_SECTION_KNOT_RANGE, CONIC_NURBS_IS_PERIODIC,
    INTERSECTION_TOLERANCE, LINE_REJECTS_COINCIDENT_POINTS, OVERLAP_REPORTS_NOTHING,
    PLANE_EVALUATOR_USES_UNIT_DIRECTIONS, SURFACE_ANGLE_START, TORUS_ALLOWS_SPINDLE,
    TRACER_FIT_TOLERANCE, TRACER_LOOP_ORDER_IS_DISCOVERY_ORDER, TRACER_SECTION_KNOT_RANGE,
    VILLARCEAU_PLUS_SIDE_FIRST, arc_sweep, cone_half_angle_is_valid, conic_nurbs_knot_range,
    curve_radius_is_valid,
};
use cw_geom::{
    Arc2D, Arc3D, Circle2D, Circle3D, Cone, Curve3D, Cylinder, Ellipse2D, Ellipse3D,
    EllipticalArc2D, EllipticalCone, GeomError, InfiniteLine3D, Line2D, Line3D, Plane, Polyline3D,
    Sphere, Surface, SurfaceIntersection, Torus,
};
use cw_math::eval::{CurveEvaluator, EvalError, SurfaceEvaluator};
use cw_math::{Interval, Matrix3, Matrix4, Point2, Point3, Vector2, Vector3};
use cw_nurbs::{NurbsSurface, NurbsSurfaceProperties};

fn p2(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn v3(x: f64, y: f64, z: f64) -> Vector3 {
    Vector3::new(x, y, z)
}

fn near3(a: Point3, b: Point3) -> bool {
    a.distance_to(b) < 1e-12
}

fn near2(a: Point2, b: Point2) -> bool {
    a.distance_to(b) < 1e-12
}

fn bad(message: &'static str) -> GeomError {
    GeomError::InvalidArgument(message)
}

/// Item 1.
#[test]
#[ignore = "needs differential confirmation"]
fn line_with_coincident_points_is_rejected() {
    const { assert!(LINE_REJECTS_COINCIDENT_POINTS) };
    let a = p3(1.0, 2.0, 3.0);
    assert_eq!(
        Line3D::create(a, a).unwrap_err(),
        bad("argument endPoint is invalid")
    );
    assert_eq!(
        Line2D::create(p2(1.0, 2.0), p2(1.0, 2.0)).unwrap_err(),
        bad("argument endPoint is invalid")
    );
    let mut l = Line3D::create(a, p3(2.0, 2.0, 3.0)).unwrap();
    assert_eq!(
        l.set_end_point(a).unwrap_err(),
        bad("argument value is invalid")
    );
    assert_eq!(
        l.set_start_point(p3(2.0, 2.0, 3.0)).unwrap_err(),
        bad("argument value is invalid")
    );
}

/// Item 2.
#[test]
#[ignore = "needs differential confirmation"]
fn zero_radius_is_rejected() {
    // Full circles are settled separately (zero kept, negative stored as its absolute value;
    // golden test `recorded_circle_radius_readback`); this pin covers arcs and spheres.
    assert!(!curve_radius_is_valid(0.0));
    assert!(Arc2D::create_by_center(Point2::ORIGIN, 0.0, 0.0, 1.0, false).is_err());
    assert!(
        Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 0.0, 0.0, 1.0).is_err()
    );
    assert_eq!(
        Sphere::create(Point3::ORIGIN, 0.0).unwrap_err(),
        bad("argument radius is invalid")
    );
    // A cylinder of radius 0 is accepted (its check is `radius must not be negative`).
    assert!(Cylinder::create(Point3::ORIGIN, Vector3::Z, 0.0).is_ok());
}

/// Item 3.
#[test]
#[ignore = "needs differential confirmation"]
fn ellipse_minor_above_major_is_rejected() {
    assert_eq!(
        Ellipse2D::create(Point2::ORIGIN, Vector2::X, 1.0, 2.0).unwrap_err(),
        bad("argument minorRadius is invalid")
    );
    assert!(Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 2.0).is_err());
    let e = Ellipse2D::create(Point2::ORIGIN, Vector2::X, 1.0, 1.0).unwrap();
    assert_eq!(e.get_data(), (Point2::ORIGIN, Vector2::X, 1.0, 1.0));
}

/// Item 4.
#[test]
#[ignore = "needs differential confirmation"]
fn arc_sweep_rules() {
    assert!(Arc2D::create_by_center(Point2::ORIGIN, 1.0, 1.0, 1.0, false).is_err());
    let full = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, TAU, false).unwrap();
    assert_eq!(full.sweep(), TAU);
    assert_eq!(arc_sweep(0.0, 3.0 * TAU), TAU);
    let a = Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 0.5, 0.5);
    assert!(a.is_err());
}

/// Item 5.
#[test]
#[ignore = "needs differential confirmation"]
fn arc_angles_round_trip() {
    let a = Arc2D::create_by_center(p2(1.0, 1.0), 2.0, -1.0, 7.0, false).unwrap();
    assert_eq!(a.start_angle(), -1.0);
    assert_eq!(a.end_angle(), 7.0);
    assert_eq!(a.get_data(), (p2(1.0, 1.0), 2.0, -1.0, 7.0, false));
    let c = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, -FRAC_PI_2, true).unwrap();
    assert_eq!(c.get_data(), (Point2::ORIGIN, 1.0, 0.0, -FRAC_PI_2, true));
    let e = EllipticalArc2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0, 5.0, 9.0).unwrap();
    assert_eq!((e.start_angle(), e.end_angle()), (5.0, 9.0));
}

/// Item 6.
#[test]
fn cone_half_angle_range() {
    // cw-geom performs no half-angle validation: every value is accepted — the universal
    // rule attributed to cw-geom; the loop below is a local acceptance check over the
    // fixture list. The recorded factory readbacks (UNCERTAIN item 6) name their
    // inputs: a factory call with `2` returns a cone whose half-angle reads back `π−2`;
    // `0`, `−1` and `±π/2` round-trip.
    for h in [0.0, FRAC_PI_2, -FRAC_PI_2, 2.0, -1.5, f64::NAN] {
        assert!(cone_half_angle_is_valid(h));
        assert!(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, h).is_ok());
    }
    assert!(EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, 0.0).is_ok());
    // Recorded factory readbacks: 0 and −1 round-trip, 2 returns π−2, both ±π/2 round-trip.
    for (input, readback) in [
        (0.0, 0.0),
        (-1.0, -1.0),
        (2.0, PI - 2.0),
        (FRAC_PI_2, FRAC_PI_2),
        (-FRAC_PI_2, -FRAC_PI_2),
    ] {
        let c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, input).unwrap();
        assert!(c.half_angle() == readback, "{input} read back {readback}");
    }
    // The slope comes from the normalised angle: `2` reads back the positive π−2, so the cone
    // widens towards +axis (apex at negative z), not the negative slope tan(2).
    let c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 2.0).unwrap();
    assert!(c.apex().z < 0.0, "{:?}", c.apex());
    // Recorded setter readbacks: assigning −1, 0, 2 yields 1, 0, π−2; cw-geom's setter takes
    // the absolute value first.
    let mut c = Cone::create(Point3::ORIGIN, Vector3::Z, 2.0, 0.5).unwrap();
    for (input, readback) in [(-1.0, 1.0), (0.0, 0.0), (2.0, PI - 2.0)] {
        c.set_half_angle(input).unwrap();
        assert!(c.half_angle() == readback, "{input} read back {readback}");
    }
}

/// Item 6 (derived rule beyond the recorded readbacks): any angle reflects onto `[−π/2, π/2]`
/// by the triangle wave of period 2π, the setter takes the absolute value first, and the
/// elliptical cone follows the same rule (its setter is not recorded).
#[test]
#[ignore = "needs differential confirmation"]
fn cone_half_angle_reflection_beyond_records() {
    let c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 5.0).unwrap();
    assert!(
        (c.half_angle() - (5.0 - TAU)).abs() < 1e-15,
        "{}",
        c.half_angle()
    );
    let c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, -5.0).unwrap();
    assert!(
        (c.half_angle() - (TAU - 5.0)).abs() < 1e-15,
        "{}",
        c.half_angle()
    );
    let c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 3.0).unwrap();
    assert!(
        (c.half_angle() - (PI - 3.0)).abs() < 1e-15,
        "{}",
        c.half_angle()
    );
    let mut c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 0.5).unwrap();
    c.set_half_angle(-5.0).unwrap();
    assert!(
        (c.half_angle() - (5.0 - TAU)).abs() < 1e-15,
        "{}",
        c.half_angle()
    );
    let e = EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, 2.0).unwrap();
    assert!(
        (e.half_angle() - (PI - 2.0)).abs() < 1e-15,
        "{}",
        e.half_angle()
    );
}

/// Item 6 (evaluability): a NaN half-angle is accepted as an argument but makes the cone
/// unevaluable — current choice: evaluation fails with `NonFinite` and intersections report
/// no hits. The pin must distinguish argument acceptance from evaluability.
#[test]
#[ignore = "needs differential confirmation"]
fn cone_nan_half_angle_is_accepted_but_unevaluable() {
    let c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, f64::NAN).unwrap();
    assert!(c.half_angle().is_nan());
    let surf = Surface::Cone(c);
    assert!(matches!(
        surf.evaluate(p2(0.0, 0.0), 0),
        Err(EvalError::NonFinite)
    ));
    assert!(matches!(
        surf.parameter_at_point(p3(0.5, 0.0, 1.0)),
        Err(EvalError::NonFinite)
    ));
    let xy = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    assert!(xy.intersect_with_surface(&surf).unwrap().is_empty());
    let e = Surface::EllipticalCone(
        EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, f64::NAN).unwrap(),
    );
    assert!(matches!(
        e.evaluate(p2(0.0, 0.0), 0),
        Err(EvalError::NonFinite)
    ));
    assert!(xy.intersect_with_surface(&e).unwrap().is_empty());
}

/// Item 7.
#[test]
#[ignore = "needs differential confirmation"]
fn spindle_torus_is_accepted() {
    const { assert!(TORUS_ALLOWS_SPINDLE) };
    let t = Torus::create(Point3::ORIGIN, Vector3::Z, 1.0, 2.0).unwrap();
    assert_eq!(t.get_data(), (Point3::ORIGIN, Vector3::Z, 1.0, 2.0));
}

/// Item 8.
#[test]
#[ignore = "needs differential confirmation"]
fn non_finite_inputs_are_rejected() {
    let nan = f64::NAN;
    let inf = f64::INFINITY;
    assert_eq!(
        Circle2D::create_by_center(p2(nan, 0.0), 1.0).unwrap_err(),
        bad("argument center is invalid")
    );
    assert!(Circle2D::create_by_center(Point2::ORIGIN, inf).is_err());
    assert_eq!(
        Sphere::create(p3(0.0, inf, 0.0), 1.0).unwrap_err(),
        bad("argument origin is invalid")
    );
    assert!(Plane::create(p3(nan, 0.0, 0.0), Vector3::Z).is_err());
    assert!(Plane::create(Point3::ORIGIN, v3(nan, 0.0, 1.0)).is_err());
    assert!(Line3D::create(Point3::ORIGIN, p3(1.0, nan, 0.0)).is_err());
    assert!(InfiniteLine3D::create(Point3::ORIGIN, v3(inf, 0.0, 0.0)).is_err());
    assert!(Arc2D::create_by_center(Point2::ORIGIN, 1.0, nan, 1.0, false).is_err());
    assert!(Cylinder::create(Point3::ORIGIN, Vector3::Z, nan).is_err());
    assert!(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, inf).is_err());
}

/// Item 9.
#[test]
#[ignore = "needs differential confirmation"]
fn failed_setter_leaves_object_unchanged() {
    let mut c = Circle3D::create_by_center(p3(1.0, 0.0, 0.0), Vector3::Z, 2.0).unwrap();
    let before = c;
    assert!(c.set_radius(f64::NAN).is_err());
    assert!(c.set_normal(Vector3::ZERO).is_err());
    assert!(c.set(Point3::ORIGIN, Vector3::ZERO, 1.0).is_err());
    let squash = Matrix4::from_rows([
        [2.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]);
    assert!(c.transform_by(&squash).is_err());
    assert_eq!(c, before);
    let mut p = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    let pb = p;
    assert!(p.set_uv_directions(Vector3::X, v3(1.0, 1.0, 0.0)).is_err());
    assert_eq!(p, pb);
}

/// Item 10.
#[test]
#[ignore = "needs differential confirmation"]
fn setter_messages() {
    let mut c = Circle2D::create_by_center(Point2::ORIGIN, 1.0).unwrap();
    assert_eq!(
        c.set_radius(f64::INFINITY).unwrap_err(),
        bad("argument value is invalid")
    );
    let mut e = Ellipse2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0).unwrap();
    assert_eq!(
        e.set_major_axis(Vector2::ZERO).unwrap_err(),
        bad("argument value is invalid")
    );
    let mut s = Sphere::create(Point3::ORIGIN, 1.0).unwrap();
    assert_eq!(
        s.set_radius(-2.0).unwrap_err(),
        bad("argument value is invalid")
    );
}

/// Item 11 (probe-confirmed: the range is `[start, start + sweep]` in both senses; a clockwise
/// arc stores frame angles — its world angles are the negated stored ones).
#[test]
fn clockwise_arc_parameterisation() {
    // Probe case (radius 2): (0, π/2, cw) → start (2, 0), end (≈0, −2).
    let a = Arc2D::create_by_center(Point2::ORIGIN, 2.0, 0.0, FRAC_PI_2, true).unwrap();
    let (s, e) = a.parameter_extents().unwrap();
    assert_eq!(s, 0.0);
    assert!((e - FRAC_PI_2).abs() < 1e-15);
    assert!(near2(a.point_at(s).unwrap(), p2(2.0, 0.0)));
    assert!(near2(a.point_at(e).unwrap(), p2(0.0, -2.0)));
    assert!(near2(
        a.point_at(FRAC_PI_4).unwrap(),
        p2(2.0 * 0.5_f64.sqrt(), -(2.0 * 0.5_f64.sqrt()))
    ));
    // Probe case (radius 2): (π, 0, cw) → data (π, 2π, true): the range runs from the stored
    // start by the stored sweep, the end angle lifted to ≥ start.
    let b = Arc2D::create_by_center(Point2::ORIGIN, 2.0, PI, 0.0, true).unwrap();
    let (s, e) = b.parameter_extents().unwrap();
    assert!((s - PI).abs() < 1e-15);
    assert!((e - TAU).abs() < 1e-15);
    assert!(near2(b.point_at(s).unwrap(), p2(-2.0, 0.0)));
    assert!(near2(b.point_at(e).unwrap(), p2(2.0, 0.0)));
}

/// Item 12.
#[test]
fn three_point_arc_frames() {
    let a = Arc2D::create_by_three_points(p2(1.0, 0.0), p2(0.0, 1.0), p2(-1.0, 0.0)).unwrap();
    assert!(near2(a.center(), Point2::ORIGIN));
    assert!(!a.is_clockwise());
    assert_eq!(a.start_angle(), 0.0);
    assert!((a.end_angle() - PI).abs() < 1e-15);
    let b = Arc2D::create_by_three_points(p2(-1.0, 0.0), p2(0.0, 1.0), p2(1.0, 0.0)).unwrap();
    assert!(b.is_clockwise());
    assert!((b.start_angle() - PI).abs() < 1e-15);
    assert_eq!(b.end_angle(), 0.0);
    let c = Arc2D::create_by_three_points(p2(0.0, -1.0), p2(1.0, 0.0), p2(-1.0, 0.0)).unwrap();
    assert!((c.start_angle() - 1.5 * PI).abs() < 1e-15);
    assert!((c.end_angle() - PI).abs() < 1e-15);
    let d = Arc3D::create_by_three_points(p3(1.0, 0.0, 5.0), p3(0.0, 1.0, 5.0), p3(-1.0, 0.0, 5.0))
        .unwrap();
    assert!(near3(d.center(), p3(0.0, 0.0, 5.0)));
    assert!((d.normal() - Vector3::Z).length() < 1e-15);
    assert!((d.reference_vector() - Vector3::X).length() < 1e-15);
    assert_eq!(d.start_angle(), 0.0);
    assert!((d.end_angle() - PI).abs() < 1e-15);
}

/// Item 13.
#[test]
#[ignore = "needs differential confirmation"]
fn circle_parameter_origin() {
    let c = |n: Vector3| Circle3D::create_by_center(Point3::ORIGIN, n, 1.0).unwrap();
    assert!(near3(
        c(Vector3::Z).point_at(0.0).unwrap(),
        p3(1.0, 0.0, 0.0)
    ));
    assert!(near3(
        c(Vector3::X).point_at(0.0).unwrap(),
        p3(0.0, 1.0, 0.0)
    ));
    assert!(near3(
        c(-Vector3::Z).point_at(0.0).unwrap(),
        p3(-1.0, 0.0, 0.0)
    ));
    // (0.01, 0.01, 1) normalised: cw-geom's implementation selects its (z, 0, −x) branch of
    // the rule; the expected parameter-zero point (n.z, 0, −n.x) normalised is recorded.
    let n = v3(0.01, 0.01, 1.0).normalized();
    let expect = v3(n.z, 0.0, -n.x).normalized();
    assert!(near3(c(n).point_at(0.0).unwrap(), Point3::ORIGIN + expect));
    // The check that separates the two readings of the rule: the same direction given with
    // length 2. cw-geom's raw-components implementation selects (−y, x, 0) = +Y as given; the
    // normalise-first reading would select (z, 0, −x) ≈ +X, so the expected parameter-zero
    // point is +Y.
    let scaled = c(v3(0.02, 0.0, 2.0)).point_at(0.0).unwrap();
    assert!(near3(scaled, p3(0.0, 1.0, 0.0)), "{scaled:?}");
    let t =
        Circle3D::create_by_three_points(p3(0.0, 1.0, 0.0), p3(-1.0, 0.0, 0.0), p3(0.0, -1.0, 0.0))
            .unwrap();
    assert!(near3(t.point_at(0.0).unwrap(), p3(1.0, 0.0, 0.0)));
}

/// Item 14.
#[test]
fn as_infinite_line_direction() {
    const { assert!(!AS_INFINITE_LINE_NORMALIZES) };
    let l = Line3D::create(p3(1.0, 1.0, 1.0), p3(3.0, 1.0, 1.0)).unwrap();
    let inf = l.as_infinite_line();
    assert_eq!(inf.origin(), p3(1.0, 1.0, 1.0));
    assert_eq!(inf.raw_direction(), v3(2.0, 0.0, 0.0));
    assert_eq!(inf.direction(), Vector3::X);
    assert_eq!(inf.point_at(1.0).unwrap(), p3(3.0, 1.0, 1.0));
}

/// Item 15.
#[test]
fn is_circular_tolerance() {
    let mk =
        |b: f64| EllipticalArc2D::create(Point2::ORIGIN, Vector2::X, 1.0, b, 0.0, 1.0).unwrap();
    assert!(mk(1.0).is_circular());
    // Literal offsets around 1e-10: changing the production tolerance cannot move the test
    // inputs with it.
    assert!(mk(1.0 - 5e-11).is_circular());
    assert!(!mk(1.0 - 2e-10).is_circular());
    // cw-geom compares the translated points, not the radii: with the centre at 1e8 the
    // two points along +X round to the same coordinates (the ulp there is ≈ 1.49e-8), so a
    // 2e-10 radius gap still reads circular.
    let far = EllipticalArc2D::create(
        Point2::new(1e8, 0.0),
        Vector2::X,
        1.0,
        1.0 - 2e-10,
        0.0,
        1.0,
    )
    .unwrap();
    assert!(far.is_circular());
}

/// Item 16.
#[test]
fn colinear_rule() {
    let a = Line3D::create(Point3::ORIGIN, p3(1.0, 0.0, 0.0)).unwrap();
    let b = Line3D::create(p3(7.0, 0.0, 0.0), p3(5.0, 0.0, 0.0)).unwrap();
    let c = Line3D::create(p3(0.0, 1.0, 0.0), p3(1.0, 1.0, 0.0)).unwrap();
    assert!(a.is_colinear_to(&b));
    assert!(!a.is_colinear_to(&c));
    // The check covers the other line's origin and direction only: a far endpoint can
    // leave the line by more than the point tolerance while the directions still read
    // parallel (offset 1e-7 on the X axis, direction angle ~1e-13 within the vector
    // tolerance 1e-12).
    let far = Line3D::create(Point3::ORIGIN, p3(1e6, 1e-7, 0.0)).unwrap();
    assert!(a.is_colinear_to(&far));
    assert!(far.is_colinear_to(&a));
    let i = InfiniteLine3D::create(p3(3.0, 0.0, 0.0), v3(-5.0, 0.0, 0.0)).unwrap();
    let j = InfiniteLine3D::create(p3(3.0, 0.0, 1e-3), Vector3::X).unwrap();
    assert!(a.as_infinite_line().is_colinear_to(&i));
    assert!(!i.is_colinear_to(&j));
}

/// Item 17.
#[test]
fn surface_seams() {
    // The surface side of the reference-direction comparison: the three axis-aligned
    // seams read back their reference directions (`plane_rules` records the plane side;
    // no test pins the oblique comparison).
    assert_eq!(SURFACE_ANGLE_START, 0.0);
    let c = Cylinder::create(Point3::ORIGIN, Vector3::Z, 2.0).unwrap();
    assert_eq!(c.reference_direction(), Vector3::X);
    assert_eq!(c.point_at(p2(0.0, 0.0)).unwrap(), p3(2.0, 0.0, 0.0));
    let a = c.param_anomaly();
    let pu = a.periodicity_u.unwrap();
    assert_eq!((pu.period, pu.start), (TAU, 0.0));
    let x = Cylinder::create(Point3::ORIGIN, Vector3::X, 1.0).unwrap();
    assert_eq!(x.reference_direction(), Vector3::Y);
    let t = Torus::create(Point3::ORIGIN, Vector3::Y, 3.0, 1.0).unwrap();
    // Axis +Y: the rule gives (−y, x, 0) = (−1, 0, 0).
    assert_eq!(t.reference_direction(), -Vector3::X);
}

/// Item 18.
#[test]
#[ignore = "needs differential confirmation"]
fn surface_parameter_roles() {
    let c = Cylinder::create(Point3::ORIGIN, Vector3::Z, 2.0).unwrap();
    assert!(near3(
        c.point_at(p2(FRAC_PI_2, 3.0)).unwrap(),
        p3(0.0, 2.0, 3.0)
    ));
    assert!((c.normal_at_parameter(p2(0.0, 0.0)).unwrap() - Vector3::X).length() < 1e-15);
    let k = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap();
    assert!(near3(k.point_at(p2(0.0, 1.0)).unwrap(), p3(2.0, 0.0, 1.0)));
    let n = k.normal_at_parameter(p2(0.0, 1.0)).unwrap();
    assert!((n - v3(1.0, 0.0, -1.0).normalized()).length() < 1e-15);
    let s = Sphere::create(Point3::ORIGIN, 1.0).unwrap();
    assert_eq!(s.v_range().start, -FRAC_PI_2);
    assert!(near3(
        s.point_at(p2(0.0, FRAC_PI_2)).unwrap(),
        p3(0.0, 0.0, 1.0)
    ));
    let t = Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap();
    assert!(near3(t.point_at(p2(0.0, 0.0)).unwrap(), p3(4.0, 0.0, 0.0)));
}

/// Item 19.
#[test]
fn cone_range_is_half_bounded() {
    let w = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap();
    let r = w.v_range();
    assert!((r.start + 1.0).abs() < 1e-15);
    assert_eq!(r.end, f64::INFINITY);
    let n = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, -FRAC_PI_4).unwrap();
    let r = n.v_range();
    assert_eq!(r.start, f64::NEG_INFINITY);
    assert!((r.end - 1.0).abs() < 1e-15);
    assert_eq!(n.singularities_v().as_slice().len(), 1);
    let a = w.param_anomaly();
    assert!(a.unbounded_v && !a.unbounded_u);
    let box2 = w.parametric_range();
    assert_eq!(box2.max.y, f64::MAX);
}

/// Item 20.
#[test]
#[ignore = "needs differential confirmation"]
fn elliptical_cone_scaling() {
    let k = EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, FRAC_PI_4)
        .unwrap();
    assert!(near3(k.point_at(p2(0.0, 1.0)).unwrap(), p3(3.0, 0.0, 1.0)));
    assert!(near3(
        k.point_at(p2(FRAC_PI_2, 1.0)).unwrap(),
        p3(0.0, 1.5, 1.0)
    ));
    assert!((k.v_range().start + 2.0).abs() < 1e-15);
}

/// Item 21.
#[test]
#[ignore = "needs differential confirmation"]
fn plane_evaluator_directions() {
    const { assert!(PLANE_EVALUATOR_USES_UNIT_DIRECTIONS) };
    let p = Plane::create_using_directions(Point3::ORIGIN, v3(2.0, 0.0, 0.0), v3(0.0, 3.0, 0.0))
        .unwrap();
    assert_eq!(p.point_at(p2(1.0, 1.0)).unwrap(), p3(1.0, 1.0, 0.0));
    assert_eq!(p.u_direction(), Vector3::X);
    assert_eq!(p.v_direction(), Vector3::Y);
}

/// Item 22.
#[test]
#[ignore = "needs differential confirmation"]
fn non_uniform_transform_is_rejected() {
    let squash = Matrix4::from_rows([
        [2.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]);
    let mut c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    assert_eq!(
        c.transform_by(&squash).unwrap_err(),
        bad("argument matrix is invalid")
    );
    let mut s = Sphere::create(Point3::ORIGIN, 1.0).unwrap();
    assert!(s.transform_by(&squash).is_err());
    // A uniform scale is fine.
    let mut double = squash;
    double.set_cell(1, 1, 2.0).unwrap();
    double.set_cell(2, 2, 2.0).unwrap();
    s.transform_by(&double).unwrap();
    assert_eq!(s.radius(), 2.0);
    // A mirror flips a 2D arc's direction but keeps its end points.
    let mut a = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, FRAC_PI_2, false).unwrap();
    let mirror = Matrix3::from_rows([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]]);
    a.transform_by(&mirror).unwrap();
    assert!(a.is_clockwise());
    assert!(near2(a.start_point(), p2(1.0, 0.0)));
    assert!(near2(a.end_point(), p2(0.0, -1.0)));
    // A mirrored cylinder keeps outward normals, so its angle runs the other way.
    let mut c = Cylinder::create(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    let before = c.point_at(p2(1.0, 2.0)).unwrap();
    let mirror_y = Matrix4::from_rows([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]);
    c.transform_by(&mirror_y).unwrap();
    let after = c.point_at(p2(TAU - 1.0, 2.0)).unwrap();
    assert!(near3(after, mirror_y.transform_point(before)));
    assert!((c.normal_at_parameter(p2(0.0, 0.0)).unwrap() - Vector3::X).length() < 1e-15);
}

/// Item 23.
#[test]
fn overlaps_report_nothing() {
    const { assert!(OVERLAP_REPORTS_NOTHING) };
    let a = Line3D::create(Point3::ORIGIN, p3(2.0, 0.0, 0.0)).unwrap();
    let b = Line3D::create(p3(1.0, 0.0, 0.0), p3(3.0, 0.0, 0.0)).unwrap();
    assert!(a.intersect_with_curve(&Curve3D::Line(b)).is_empty());
    let xy = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    assert!(xy.intersect_with_curve(&Curve3D::Circle(c)).is_empty());
    assert!(a.intersect_with_surface(&Surface::Plane(xy)).is_empty());
    let cyl = Cylinder::create(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    let on = InfiniteLine3D::create(p3(1.0, 0.0, 0.0), Vector3::Z).unwrap();
    assert!(
        on.intersect_with_surface(&Surface::Cylinder(cyl))
            .is_empty()
    );
}

/// Item 24.
#[test]
fn tangency_gives_one_point() {
    let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    let t = Line3D::create(p3(-2.0, 1.0, 0.0), p3(2.0, 1.0, 0.0)).unwrap();
    let h = t.intersect_with_curve(&Curve3D::Circle(c));
    assert_eq!(h.len(), 1);
    assert!(near3(h[0], p3(0.0, 1.0, 0.0)));
    // Just inside the tolerance still counts as touching.
    let near = Line3D::create(
        p3(-2.0, 1.0 + 0.5 * INTERSECTION_TOLERANCE, 0.0),
        p3(2.0, 1.0 + 0.5 * INTERSECTION_TOLERANCE, 0.0),
    )
    .unwrap();
    assert_eq!(near.intersect_with_curve(&Curve3D::Circle(c)).len(), 1);
    let s = Sphere::create(Point3::ORIGIN, 1.0).unwrap();
    assert_eq!(t.intersect_with_surface(&Surface::Sphere(s)).len(), 1);
    // A secant 5e-11 cm inside the circle crosses it about 2e-5 cm apart, but the circle stays
    // within tolerance of the line between the crossings: one point.
    let inside = Line3D::create(p3(-2.0, 1.0 - 5e-11, 0.0), p3(2.0, 1.0 - 5e-11, 0.0)).unwrap();
    let h = inside.intersect_with_curve(&Curve3D::Circle(c));
    assert_eq!(h.len(), 1);
    assert!(h[0].distance_to(p3(0.0, 1.0, 0.0)) < 1e-9);
    // Likewise a plane within tolerance of the pole touches the sphere at one point.
    let pole = Plane::create(p3(0.0, 0.0, 1.0 - 5e-11), Vector3::Z).unwrap();
    let h = pole.intersect_with_surface(&Surface::Sphere(s)).unwrap();
    assert!(matches!(h.as_slice(), [SurfaceIntersection::Point(_)]));
}

/// Item 23, NURBS line-surface path: a line lying in a NURBS surface — partly, fully or as
/// an infinite line — reports nothing about the overlapping portion, the same choice the
/// analytic paths make; the promise scopes to that portion, because the boundary sweep seeds
/// Newton independently and the same query can still report a transverse crossing elsewhere.
/// Unresolved against Fusion; compare a line crossing a planar patch half-in half-out.
#[test]
#[ignore = "needs differential confirmation"]
fn nurbs_overlaps_report_nothing() {
    const { assert!(OVERLAP_REPORTS_NOTHING) };
    // Planar patch [0,1]².
    let flat = Surface::Nurbs(
        NurbsSurface::create(
            1,
            1,
            2,
            2,
            &[
                p3(0.0, 0.0, 0.0),
                p3(1.0, 0.0, 0.0),
                p3(0.0, 1.0, 0.0),
                p3(1.0, 1.0, 0.0),
            ],
            &[0.0, 0.0, 1.0, 1.0],
            &[0.0, 0.0, 1.0, 1.0],
            &[],
            NurbsSurfaceProperties::OPEN,
            NurbsSurfaceProperties::OPEN,
        )
        .unwrap(),
    );
    // Half in, half out.
    let half = Line3D::create(p3(0.5, 0.5, 0.0), p3(1.5, 0.5, 0.0)).unwrap();
    assert!(half.intersect_with_surface(&flat).is_empty());
    // Fully inside.
    let full = Line3D::create(p3(0.2, 0.5, 0.0), p3(0.8, 0.5, 0.0)).unwrap();
    assert!(full.intersect_with_surface(&flat).is_empty());
    // An infinite line in the patch's plane.
    let inf = InfiniteLine3D::create(p3(0.0, 0.5, 0.0), Vector3::X).unwrap();
    assert!(inf.intersect_with_surface(&flat).is_empty());
}

/// Item 24, NURBS line-surface path: a tangent line reports nothing at its tangent contact,
/// diverging from the confirmed analytic behaviour above (a tangent line→circle gives exactly
/// one point). A
/// tangency is a singular root of the cross-product system, so the candidate iterate at the
/// contact fails the in-loop test (a non-finite `det_s` or `|det_s| <= 2 *
/// SINGULAR_JACOBIAN_REL`) and is rejected; the rejection scopes to that candidate iterate —
/// seeds whose query also reaches a transverse crossing can pass both guards — and the
/// contact is not reported; the final iterate is additionally classified by the inclusive
/// absolute cosine of the line direction with the surface normal — rejected at or below the
/// threshold, a classification distinct from the in-loop scale-free Jacobian guard.
/// Unresolved against Fusion; compare a tangent line on a curved NURBS surface.
#[test]
#[ignore = "needs differential confirmation"]
fn nurbs_tangency_is_not_reported() {
    // Patch S(u,v) = (u, v, u²) on [0,2]×[0,1]: z = u² has Bernstein coefficients
    // [0, 0, 4] on u ∈ [0,2]; y = v is the identity; z is independent of v.
    let zu = [0.0_f64, 0.0, 4.0];
    let mut cps = Vec::new();
    for (i, &z) in zu.iter().enumerate() {
        for j in 0..2 {
            cps.push(p3(i as f64, j as f64, z));
        }
    }
    let par = Surface::Nurbs(
        NurbsSurface::create(
            2,
            1,
            3,
            2,
            &cps,
            &[0.0, 0.0, 0.0, 2.0, 2.0, 2.0],
            &[0.0, 0.0, 1.0, 1.0],
            &[],
            NurbsSurfaceProperties::OPEN,
            NurbsSurfaceProperties::OPEN,
        )
        .unwrap(),
    );
    // The tangent line at (1, 0.5, 1): direction S_u = (1, 0, 2u) at u = 1 is (1, 0, 2);
    // the residual along the line is −s², a double root with no sign change.
    let line = Line3D::create(p3(-1.0, 0.5, -3.0), p3(3.0, 0.5, 5.0)).unwrap();
    assert!(line.intersect_with_surface(&par).is_empty());
}

/// Item 25.
#[test]
fn intersection_order() {
    // Curve path: Fusion reports hits in curve-parameter order (angle 0 first, CCW), which
    // cw-geom now reproduces. Reference fixtures: secant (−5→+5 along X) × circle r2@origin
    // → [(2,0,0), (−2,0,0)]; circle r1@(−3,0,0) → [(−2,·), (−4,·)]; circle r1@(3,0,0) →
    // [(4,·), (2,·)].
    let circle = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 2.0).unwrap();
    let secant = Line3D::create(p3(-5.0, 0.0, 0.0), p3(5.0, 0.0, 0.0)).unwrap();
    let h = secant.intersect_with_curve(&Curve3D::Circle(circle));
    assert!(near3(h[0], p3(2.0, 0.0, 0.0)) && near3(h[1], p3(-2.0, 0.0, 0.0)));
    let c1 = Circle3D::create_by_center(p3(-3.0, 0.0, 0.0), Vector3::Z, 1.0).unwrap();
    let h = secant.intersect_with_curve(&Curve3D::Circle(c1));
    assert!(near3(h[0], p3(-2.0, 0.0, 0.0)) && near3(h[1], p3(-4.0, 0.0, 0.0)));
    let c2 = Circle3D::create_by_center(p3(3.0, 0.0, 0.0), Vector3::Z, 1.0).unwrap();
    let h = secant.intersect_with_curve(&Curve3D::Circle(c2));
    assert!(near3(h[0], p3(4.0, 0.0, 0.0)) && near3(h[1], p3(2.0, 0.0, 0.0)));
    // Surface path: Line×surface keeps LINE order (the two API paths differ in Fusion).
    let s = Surface::Sphere(Sphere::create(Point3::ORIGIN, 2.0).unwrap());
    let fwd = Line3D::create(p3(-5.0, 0.0, 0.0), p3(5.0, 0.0, 0.0)).unwrap();
    let h = fwd.intersect_with_surface(&s);
    assert!(near3(h[0], p3(-2.0, 0.0, 0.0)) && near3(h[1], p3(2.0, 0.0, 0.0)));
    let back = Line3D::create(p3(5.0, 0.0, 0.0), p3(-5.0, 0.0, 0.0)).unwrap();
    let h = back.intersect_with_surface(&s);
    assert!(near3(h[0], p3(2.0, 0.0, 0.0)) && near3(h[1], p3(-2.0, 0.0, 0.0)));
    let xy = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
    let h = xy.intersect_with_surface(&t).unwrap();
    assert_eq!(h.len(), 2);
    let radius = |i: usize| match h[i] {
        SurfaceIntersection::Curve(Curve3D::Circle(c)) => c.radius(),
        _ => panic!("expected a circle"),
    };
    assert!((radius(0) - 4.0).abs() < 1e-12 && (radius(1) - 2.0).abs() < 1e-12);
}

/// Item 26.
#[test]
fn plane_plane_line_origin() {
    // The first plane sits away from the world origin: the foot is the point of the
    // intersection line closest to THIS plane's origin, so moving the origin moves the foot
    // (a foot measured from the world origin, or a normalised direction, would differ).
    let xy = Plane::create(p3(3.0, 4.0, 0.0), Vector3::Z).unwrap();
    let x1 = Plane::create(p3(1.0, 5.0, 5.0), Vector3::X).unwrap();
    let l = xy.intersect_with_plane(&x1).unwrap();
    assert!(near3(l.origin(), p3(1.0, 4.0, 0.0)));
    assert_eq!(l.raw_direction(), Vector3::Y);
    let tilted = Plane::create(p3(0.0, 0.0, 1.0), v3(0.0, 2.0, 2.0)).unwrap();
    let l = xy.intersect_with_plane(&tilted).unwrap();
    // The foot closest to (3, 4, 0), not the one closest to the world origin (0, 1, 0);
    // the raw direction is the cross product of the unit normals — length 1/√2, not unit.
    assert!(near3(l.origin(), p3(3.0, 1.0, 0.0)));
    assert!((l.raw_direction() - v3(-2.0f64.sqrt() / 2.0, 0.0, 0.0)).length() < 1e-12);
    assert!(
        xy.intersect_with_plane(&Plane::create(p3(0.0, 0.0, 3.0), -Vector3::Z).unwrap())
            .is_none()
    );
}

/// Item 27.
#[test]
#[ignore = "needs differential confirmation"]
fn plane_section_curves() {
    let cut = Plane::create(p3(0.0, 0.0, 1.0), Vector3::Z).unwrap();
    let cyl = Surface::Cylinder(Cylinder::create(Point3::ORIGIN, -Vector3::Z, 1.0).unwrap());
    let h = cut.intersect_with_surface(&cyl).unwrap();
    assert_eq!(h.len(), 1);
    match &h[0] {
        SurfaceIntersection::Curve(Curve3D::Circle(c)) => {
            assert!(near3(c.center(), p3(0.0, 0.0, 1.0)));
            assert_eq!(c.normal(), Vector3::Z);
            assert_eq!(c.radius(), 1.0);
        }
        other => panic!("unexpected {other:?}"),
    }
    let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
    let through_axis = Plane::create(Point3::ORIGIN, Vector3::X).unwrap();
    let h = through_axis.intersect_with_surface(&cone).unwrap();
    assert_eq!(h.len(), 2);
    for r in h.iter() {
        match r {
            SurfaceIntersection::Curve(Curve3D::InfiniteLine(l)) => {
                assert!(l.origin().distance_to(p3(0.0, 0.0, -1.0)) < 1e-12);
                // The line lies on the cone on the open side of the apex and runs on through
                // the missing nappe on the other side.
                let t = 1.0 / l.raw_direction().length();
                let ahead = l.point_at(t).unwrap();
                let behind = l.point_at(-t).unwrap();
                let (ahead, behind) = if ahead.z > behind.z {
                    (ahead, behind)
                } else {
                    (behind, ahead)
                };
                assert!(cone.distance_to(ahead) < 1e-12);
                assert!(cone.distance_to(behind) > 0.1);
            }
            other => panic!("unexpected {other:?}"),
        }
    }
    let below = Plane::create(p3(0.0, 0.0, -2.0), Vector3::Z).unwrap();
    assert!(below.intersect_with_surface(&cone).unwrap().is_empty());
    // An elliptical cylinder with a zero minor radius is a strip; its section is a segment.
    let strip = Surface::EllipticalCylinder(
        cw_geom::EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 0.0)
            .unwrap(),
    );
    let h = cut.intersect_with_surface(&strip).unwrap();
    match h.as_slice() {
        [SurfaceIntersection::Curve(Curve3D::Line(l))] => {
            assert!(
                near3(l.start_point(), p3(-2.0, 0.0, 1.0))
                    || near3(l.start_point(), p3(2.0, 0.0, 1.0))
            );
            assert!((l.length() - 4.0).abs() < 1e-12);
        }
        other => panic!("unexpected {other:?}"),
    }
}

/// Item 28.
#[test]
#[ignore = "needs differential confirmation"]
fn clockwise_elliptical_arc_round_trip() {
    let mut a =
        EllipticalArc2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0, 0.0, FRAC_PI_2).unwrap();
    let mut mirror = Matrix3::IDENTITY;
    mirror.m[1][1] = -1.0;
    a.transform_by(&mirror).unwrap();
    assert!(a.is_clockwise());
    // The mirrored quarter runs clockwise from (2, 0) to (0, −1).
    assert!(near2(a.start_point(), p2(2.0, 0.0)) && near2(a.end_point(), p2(0.0, -1.0)));
    let (c, m, ra, rb, s, e) = a.get_data();
    // A mirror keeps the stored angles and flips only the direction.
    assert_eq!((s, e), (0.0, FRAC_PI_2));
    let mut b = a;
    b.set(c, m, ra, rb, s, e).unwrap();
    // `set` gives the counter-clockwise arc back: the same quarter as the original.
    assert!(!b.is_clockwise());
    assert!(
        (b.parameter_extents().unwrap().1 - b.parameter_extents().unwrap().0 - FRAC_PI_2).abs()
            < 1e-15
    );
    assert!(near2(
        b.point_at(FRAC_PI_4).unwrap(),
        p2(2.0 * 0.5_f64.sqrt(), 0.5_f64.sqrt())
    ));
}

/// Item 29.
#[test]
#[ignore = "needs differential confirmation"]
fn infinite_line_get_data_direction() {
    let l = InfiniteLine3D::create(p3(1.0, 0.0, 0.0), v3(0.0, 2.0, 0.0)).unwrap();
    assert_eq!(l.get_data(), (p3(1.0, 0.0, 0.0), Vector3::Y));
    let mut m = l;
    let (o, d) = l.get_data();
    m.set(o, d).unwrap();
    assert!(m.is_colinear_to(&l));
    assert_eq!(l.point_at(1.0).unwrap(), p3(1.0, 2.0, 0.0));
    assert_eq!(m.point_at(1.0).unwrap(), p3(1.0, 1.0, 0.0));
}

/// Item 30.
#[test]
#[ignore = "needs differential confirmation"]
fn stroke_limit() {
    assert_eq!(cw_geom::conventions::MAX_STROKE_SEGMENTS, 1 << 20);
    let c = Circle2D::create_by_center(Point2::ORIGIN, 1.0).unwrap();
    let mut out = Vec::new();
    // 1e-12 cm on a unit circle needs about 2.2 million chords.
    assert_eq!(
        c.strokes(0.0, TAU, 1e-12, &mut out),
        Err(cw_math::eval::EvalError::InvalidTolerance)
    );
    // A span of many turns on a full circle hits the same limit.
    assert_eq!(
        c.strokes(0.0, 1e20, 0.01, &mut out),
        Err(cw_math::eval::EvalError::InvalidTolerance)
    );
    c.strokes(0.0, TAU, 1e-10, &mut out).unwrap();
    assert!(out.len() > 200_000 && out.len() <= (1 << 20) + 1);
}

/// Item 31.
#[test]
#[ignore = "needs differential confirmation"]
fn as_nurbs_curve_layout() {
    const { assert!(!CONIC_NURBS_IS_PERIODIC) };
    assert_eq!(conic_nurbs_knot_range(0.5, 2.0), (0.5, 2.0));
    let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 2.0).unwrap();
    let n = c.as_nurbs_curve().unwrap();
    assert_eq!(n.degree(), 2);
    assert_eq!(n.control_point_count(), 9);
    assert_eq!(n.knots()[0], 0.0);
    assert_eq!(n.knots()[11], TAU);
    assert!((n.knots()[3] - FRAC_PI_2).abs() < 1e-15);
    assert!(n.is_rational() && !n.is_periodic() && n.is_closed());
    // Clockwise, frame angles 0 to −π/2 (world angles 0 to +π/2 the long way): sweep 3π/2,
    // three segments.
    let a = Arc2D::create_by_center(p2(0.0, 0.0), 1.0, 0.0, -FRAC_PI_2, true).unwrap();
    let n = a.as_nurbs_curve().unwrap();
    assert_eq!(n.parameter_range(), a.parameter_range());
    assert_eq!(n.knots().len(), 10);
}

/// Item 32.
#[test]
#[ignore = "needs differential confirmation"]
fn cone_section_cap_extent() {
    assert_eq!(CONE_SECTION_CAP_EXTENT, 1e4);
    // The cap bounds the branch: in the steep hyperbola case the two ends sit
    // `CONE_SECTION_CAP_EXTENT` beyond the branch vertex along the cone axis.
    let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
    let plane = Plane::create(p3(0.5, 0.0, 0.0), Vector3::X).unwrap();
    let h = plane.intersect_with_surface(&cone).unwrap();
    match &h[0] {
        SurfaceIntersection::Curve(Curve3D::Nurbs(c)) => {
            let r = c.parameter_range();
            let vertex = c.point_at((r.start + r.end) * 0.5).unwrap();
            for t in [r.start, r.end] {
                let e = c.point_at(t).unwrap();
                assert!(
                    ((e.z - vertex.z) - CONE_SECTION_CAP_EXTENT).abs() < 1e-6,
                    "{e:?}"
                );
            }
        }
        other => panic!("unexpected {other:?}"),
    }
}

/// Item 33.
#[test]
#[ignore = "needs differential confirmation"]
fn cone_section_knot_range() {
    assert_eq!(CONE_SECTION_KNOT_RANGE, (0.0, 1.0));
    // Both the hyperbola and the parabola section run over `[0, 1]`.
    let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
    let planes = [
        Plane::create(p3(0.5, 0.0, 0.0), Vector3::X).unwrap(),
        Plane::create(Point3::ORIGIN, v3(1.0, 0.0, -1.0)).unwrap(),
    ];
    for plane in planes {
        let h = plane.intersect_with_surface(&cone).unwrap();
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Nurbs(c)) => {
                let r = c.parameter_range();
                assert!(r.start.abs() < 1e-15 && (r.end - 1.0).abs() < 1e-15);
                let knots = c.knots();
                assert_eq!(knots.len(), 6);
                assert!(knots.iter().all(|k| *k == 0.0 || *k == 1.0));
            }
            other => panic!("unexpected {other:?}"),
        }
    }
}

/// Item 34.
#[test]
#[ignore = "needs differential confirmation"]
fn cone_section_direction() {
    const { assert!(CONE_SECTION_DIRECTION_FOLLOWS_N_CROSS_AXIS) };
    // Steep hyperbola, either normal direction: the travel chord from start to end has a
    // non-negative dot with `n_plane × N_cone`.
    let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
    for normal in [Vector3::X, -Vector3::X] {
        let plane = Plane::create(p3(0.5, 0.0, 0.0), normal).unwrap();
        let h = plane.intersect_with_surface(&cone).unwrap();
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Nurbs(c)) => {
                let r = c.parameter_range();
                let chord = c.point_at(r.end).unwrap() - c.point_at(r.start).unwrap();
                let n_cross_axis = plane.unit_normal().cross(Vector3::Z);
                assert!(chord.dot(n_cross_axis) >= 0.0, "{chord:?}");
            }
            other => panic!("unexpected {other:?}"),
        }
    }
}

/// Item 35.
#[test]
#[ignore = "needs differential confirmation"]
fn cone_section_parabolic_boundary() {
    let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
    let apex = p3(0.0, 0.0, -1.0);
    // Vertex on the missing nappe: within rounding of the parabolic boundary the section
    // is registered empty rather than a capped branch.
    let c = 1.0 - 1e-13;
    let n = v3(1.0, 0.0, -c).normalized();
    let plane = Plane::create(apex + n * 1.0, n).unwrap();
    assert!(plane.intersect_with_surface(&cone).unwrap().is_empty());
    // Cap plane misses the present nappe: within rounding of the boundary the plane cuts
    // every generator, a genuine closed section — an ellipse, not a capped open branch.
    for c in [1.0 + 5e-13, 1.0 + 1e-9] {
        let n = v3(1.0, 0.0, c).normalized();
        let plane = Plane::create(apex + n * 1e-9, n).unwrap();
        let h = plane.intersect_with_surface(&cone).unwrap();
        assert_eq!(h.len(), 1);
        assert!(
            matches!(h[0], SurfaceIntersection::Curve(Curve3D::Ellipse(_))),
            "unexpected {:?}",
            h[0]
        );
    }
}

/// Item 36.
#[test]
#[ignore = "needs differential confirmation"]
fn plane_parametric_range_null() {
    // Fusion's Plane parametricRange is a null box;
    // BoundingBox2 cannot represent null, so cw-geom reports the degenerate [0, 0] box that
    // cw-math uses for a fully unbounded direction, and the anomaly flags say the range is
    // unbounded.
    let plane = Plane::create(p3(1.0, 2.0, 3.0), v3(0.0, 1.0, 1.0)).unwrap();
    let r = plane.parametric_range();
    assert_eq!((r.min, r.max), (Point2::ORIGIN, Point2::ORIGIN));
    let a = plane.param_anomaly();
    assert!(a.unbounded_u && a.unbounded_v);
}

/// Item 37.
#[test]
#[ignore = "needs differential confirmation"]
fn villarceau_plus_side_first() {
    const { assert!(VILLARCEAU_PLUS_SIDE_FIRST) };
    // Torus R=3 r=1 about Z. The plane through the centre with direction (1, 0, 2√2) has
    // unit normal (1/3, 0, 2√2/3), so |n⊥| = 1/3 = r/R: bitangent, a Villarceau section.
    // The two circles have radius 3 and centres ±r·unit(n × Z) = ±(0, −1, 0); the circle on
    // the + side (along n × Z = −Y) is emitted first.
    let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
    let plane = Plane::create(Point3::ORIGIN, v3(1.0, 0.0, 2.0 * 2.0f64.sqrt())).unwrap();
    let h = plane.intersect_with_surface(&t).unwrap();
    match (&h[0], &h[1]) {
        (
            SurfaceIntersection::Curve(Curve3D::Circle(a)),
            SurfaceIntersection::Curve(Curve3D::Circle(b)),
        ) => {
            assert!((a.radius() - 3.0).abs() < 1e-12 && (b.radius() - 3.0).abs() < 1e-12);
            assert!(near3(a.center(), p3(0.0, -1.0, 0.0)), "{:?}", a.center());
            assert!(near3(b.center(), p3(0.0, 1.0, 0.0)), "{:?}", b.center());
        }
        other => panic!("unexpected {other:?}"),
    }
}

/// Item 38.
#[test]
#[ignore = "needs differential confirmation"]
fn tracer_loop_order_and_start() {
    const { assert!(TRACER_LOOP_ORDER_IS_DISCOVERY_ORDER) };
    // Torus R=3 r=1 about Z, plane through the centre with normal (0, 1, 1): |n⊥| = 1/√2 ≠
    // 1/3, so the tracer runs. It emits two closed loops over [0, 1] in discovery order.
    // The discovery order depends on the marching grid (an implementation detail; with the
    // 65-point grid the +x loop is found first, where the earlier 5-point grid found −x
    // first), so the pin checks the order this grid produces, plus closure and range.
    let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
    let plane = Plane::create(Point3::ORIGIN, v3(0.0, 1.0, 1.0)).unwrap();
    let h = plane.intersect_with_surface(&t).unwrap();
    assert_eq!(h.len(), 2);
    let mut side = Vec::new();
    for item in &h {
        match item {
            SurfaceIntersection::Curve(Curve3D::Nurbs(c)) => {
                let r = c.parameter_range();
                assert!(TRACER_SECTION_KNOT_RANGE == (r.start, r.end), "{r:?}");
                let a = c.point_at(r.start).unwrap();
                let b = c.point_at(r.end).unwrap();
                assert!(near3(a, b), "loop not closed: {a:?} vs {b:?}");
                side.push(if a.x < 0.0 { "neg" } else { "pos" });
            }
            other => panic!("unexpected {other:?}"),
        }
    }
    assert_eq!(side, ["pos", "neg"], "the +x loop is discovered first");
}

/// Item 39.
#[test]
#[ignore = "needs differential confirmation"]
fn tracer_fit_tolerance() {
    assert_eq!(TRACER_FIT_TOLERANCE, 1e-6);
    // The pin checks the constant and the two residuals independently: 201 uniformly spaced
    // samples per curve must each lie within the tolerance of the torus and of the plane.
    // It does not confirm the fit convention; sampling does not bound the true error between
    // samples.
    let n = v3(0.0, 1.0, 1.0);
    let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
    let plane = Plane::create(Point3::ORIGIN, n).unwrap();
    let h = plane.intersect_with_surface(&t).unwrap();
    assert_eq!(h.len(), 2);
    for item in &h {
        match item {
            SurfaceIntersection::Curve(Curve3D::Nurbs(c)) => {
                let r = c.parameter_range();
                for i in 0..=200 {
                    let tm = r.start + (r.end - r.start) * i as f64 / 200.0;
                    let p = c.evaluate(tm, 0).unwrap().point;
                    let surf = t.distance_to(p);
                    let pl = (n.dot(p - Point3::ORIGIN) / 2.0f64.sqrt()).abs();
                    assert!(
                        surf < TRACER_FIT_TOLERANCE && pl < TRACER_FIT_TOLERANCE,
                        "{p:?}"
                    );
                }
            }
            other => panic!("unexpected {other:?}"),
        }
    }
}

/// Item 40.
#[test]
#[ignore = "needs differential confirmation"]
fn polyline_degenerate() {
    // A zero-length segment is accepted; the span search skips it and `t = L` clamps to
    // the last non-degenerate segment.
    let pl = Polyline3D::create(vec![
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
    ])
    .unwrap();
    assert_eq!(pl.parameter_range(), Interval::new(0.0, 1.0));
    assert!(near3(pl.point_at(0.0).unwrap(), p3(0.0, 0.0, 0.0)));
    assert!(near3(pl.point_at(1.0).unwrap(), p3(1.0, 0.0, 0.0)));
    assert!((pl.first_derivative(1.0).unwrap() - v3(1.0, 0.0, 0.0)).length() < 1e-15);
    // The doubled end knot repeats above the degree: no NURBS form.
    assert!(pl.as_nurbs_curve().is_err());
    // A fully degenerate polyline has the degenerate range [0, 0] and fails to evaluate.
    let deg = Polyline3D::create(vec![p3(1.0, 2.0, 3.0); 3]).unwrap();
    assert_eq!(deg.parameter_range(), Interval::new(0.0, 0.0));
    assert!(deg.evaluate(0.0, 0).is_err());
    assert!(deg.parameter_at_point(p3(1.0, 2.0, 3.0)).is_err());
    assert!(deg.as_nurbs_curve().is_err());
}

/// Item 41.
#[test]
#[ignore = "needs differential confirmation"]
fn polyline_projection_and_strokes() {
    let pl = Polyline3D::create(vec![
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ])
    .unwrap();
    // The projection onto each non-degenerate segment, clamped to the segment.
    assert!((pl.parameter_at_point(p3(2.0, 1.0, 0.0)).unwrap() - 2.0).abs() < 1e-12);
    assert!(pl.parameter_at_point(p3(-1.0, 0.0, 0.0)).unwrap().abs() < 1e-12);
    // An interior projection onto the second segment.
    assert!((pl.parameter_at_point(p3(1.5, 0.5, 0.0)).unwrap() - 1.5).abs() < 1e-12);
    // Equidistant from both segments (1 from (0, 0, 0) and from (1, 1, 0)): the
    // smallest parameter wins the tie.
    assert!(pl.parameter_at_point(p3(0.0, 1.0, 0.0)).unwrap().abs() < 1e-12);
    assert!(pl.parameter_at_point(p3(f64::NAN, 0.0, 0.0)).is_err());
    // The exact polyline: both end points and every vertex strictly between them.
    let mut out = Vec::new();
    pl.strokes(0.5, 1.5, 1e-6, &mut out).unwrap();
    assert_eq!(out.len(), 3);
    assert!(near3(out[0], p3(0.5, 0.0, 0.0)));
    assert!(near3(out[1], p3(1.0, 0.0, 0.0)));
    assert!(near3(out[2], p3(1.0, 0.5, 0.0)));
    let mut out = Vec::new();
    pl.strokes(0.0, 2.0, 1e-6, &mut out).unwrap();
    assert_eq!(out.len(), 3);
    assert!(near3(out[0], p3(0.0, 0.0, 0.0)));
    assert!(near3(out[1], p3(1.0, 0.0, 0.0)));
    assert!(near3(out[2], p3(1.0, 1.0, 0.0)));
    // A reverse span visits the interior vertices in reverse order (the stroke follows the
    // polyline back). Four vertices so the span straddles two interior vertices.
    let pl4 = Polyline3D::create(vec![
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(2.0, 1.0, 0.0),
    ])
    .unwrap();
    let mut out = Vec::new();
    pl4.strokes(3.0, 0.0, 1e-6, &mut out).unwrap();
    assert_eq!(out.len(), 4);
    assert!(near3(out[0], p3(2.0, 1.0, 0.0)));
    assert!(near3(out[1], p3(1.0, 1.0, 0.0)));
    assert!(near3(out[2], p3(1.0, 0.0, 0.0)));
    assert!(near3(out[3], p3(0.0, 0.0, 0.0)));
}

/// Item 43.
#[test]
#[ignore = "needs differential confirmation"]
fn ulp_span_crossing_reports_nothing() {
    // Knots one ulp apart at 2^33: the parameter domain [a, a'] holds only two representable
    // values, and the crossing of the image square sits at the unrepresentable midpoint, so
    // Newton stalls on the clamped corners and nothing is reported (the geometric crossing
    // exists). Fusion's treatment of degenerate parameter ranges is untested.
    let a = 2.0f64.powi(33);
    let ap = a.next_up();
    let knots = [a, a, ap, ap];
    let cps = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ];
    let surf = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &cps,
        &knots,
        &knots,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    let line = Line3D::create(p3(0.5, 0.5, -1.0), p3(0.5, 0.5, 1.0)).unwrap();
    assert!(
        line.intersect_with_surface(&Surface::Nurbs(surf))
            .is_empty()
    );
}

/// Item 44.
#[test]
#[ignore = "needs differential confirmation"]
fn leaf_cap_exhaustion_reports_a_subset() {
    // A degree-2 surface with dense uniform knots and stripe-alternating control values
    // oscillates across every span, so neither residual component localises: the split tree
    // consumes the 100k leaf cap and every further cell that bounds pruning has not already
    // dropped is contoured at its size-at-pop.
    // Crossings whose cells the cap never refined are silently omitted — a 300x300 sample
    // of the residuals puts the transverse crossings in the thousands (~1681 cells with
    // both sign flips), while the deterministic result below is a small subset. Fusion's
    // treatment of an exhausted subdivision budget is untested.
    let mut knots = vec![0.0, 0.0, 0.0];
    for i in 1..40 {
        knots.push(i as f64 / 40.0);
    }
    knots.push(1.0);
    knots.push(1.0);
    knots.push(1.0);
    let ncp = knots.len() - 3;
    let mut cps = Vec::new();
    for i in 0..ncp {
        for j in 0..ncp {
            let y = if i % 2 == 0 { 1.0 } else { -1.0 };
            let z = if j % 2 == 0 { 1.0 } else { -1.0 };
            cps.push(p3(j as f64 / (ncp as f64 - 1.0), y, z));
        }
    }
    let surf = NurbsSurface::create(
        2,
        2,
        ncp,
        ncp,
        &cps,
        &knots,
        &knots,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    let line = InfiniteLine3D::create(p3(0.0, 0.0, 0.0), Vector3::X).unwrap();
    let hits = line.intersect_with_surface(&Surface::Nurbs(surf));
    assert_eq!(hits.len(), 41, "{hits:?}");
}

/// Item 45.
#[test]
#[ignore = "needs differential confirmation"]
fn corner_contact_hit_is_direction_dependent() {
    // Patch S(u, v) = (u, v, -u - v) on [0, 1]^2: degree (1, 1) with the corner values as
    // control points. An X-directed line through the origin meets the patch transversely at
    // its corner (0, 0, 0) — the direction (1, 0, 0) is not in the corner's tangent plane,
    // spanned by (1, 0, -1) and (0, 1, -1). The +X direction reports the hit; in the -X
    // direction both selected residual components are nonnegative everywhere, so neither the
    // leaves nor the boundary sweep seed Newton and the same crossing goes unreported.
    // Fusion's treatment of corner contacts is untested.
    let cps = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, -1.0),
        p3(1.0, 0.0, -1.0),
        p3(1.0, 1.0, -2.0),
    ];
    let knots = [0.0, 0.0, 1.0, 1.0];
    let surf = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &cps,
        &knots,
        &knots,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    let forward = InfiniteLine3D::create(p3(-1.0, 0.0, 0.0), Vector3::X).unwrap();
    let hits = forward.intersect_with_surface(&Surface::Nurbs(surf.clone()));
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert!(
        hits.as_slice()[0].distance_to(p3(0.0, 0.0, 0.0)) < 1e-12,
        "{hits:?}"
    );
    let backward = InfiniteLine3D::create(p3(1.0, 0.0, 0.0), Vector3::new(-1.0, 0.0, 0.0)).unwrap();
    assert!(
        backward
            .intersect_with_surface(&Surface::Nurbs(surf))
            .is_empty()
    );
}

/// Item 47. Centre and radius of the recorded X-axis triples are active regressions in the
/// golden tests; this pins the generalisation and the frames, which are not recorded.
#[test]
#[ignore = "needs differential confirmation"]
fn degenerate_three_point_frames() {
    // Diameter from the first point to the second; to the third when the second coincides.
    let c = Circle2D::create_by_three_points(p2(0.0, 0.0), p2(0.0, 3.0), p2(0.0, 1.0)).unwrap();
    assert!(near2(c.center(), p2(0.0, 1.5)));
    assert!((c.radius() - 1.5).abs() < 1e-15);
    // The 2D arc runs counter-clockwise from the first point to the far end of the diameter.
    let a = Arc2D::create_by_three_points(p2(0.0, 0.0), p2(1.0, 0.0), p2(2.0, 0.0)).unwrap();
    assert!(!a.is_clockwise());
    assert!((a.start_angle() - PI).abs() < 1e-15);
    assert_eq!(a.end_angle(), 0.0);
    assert!(near2(a.end_point(), p2(1.0, 0.0)));
    // The 3D normal is the arbitrary perpendicular of the diameter direction (+X gives +Y);
    // the arc starts at the first point and sweeps π.
    let b = Arc3D::create_by_three_points(Point3::ORIGIN, p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0))
        .unwrap();
    assert!((b.normal() - Vector3::Y).length() < 1e-15);
    assert!((b.reference_vector() + Vector3::X).length() < 1e-15);
    assert_eq!(b.start_angle(), 0.0);
    assert_eq!(b.end_angle(), PI);
    assert!(near3(b.start_point(), Point3::ORIGIN));
    assert!(near3(b.end_point(), p3(1.0, 0.0, 0.0)));
    let k = Circle3D::create_by_three_points(Point3::ORIGIN, Point3::ORIGIN, p3(1.0, 0.0, 0.0))
        .unwrap();
    assert!((k.normal() - Vector3::Y).length() < 1e-15);
    // All three points coinciding is still rejected.
    assert!(Arc3D::create_by_three_points(Point3::ORIGIN, Point3::ORIGIN, Point3::ORIGIN).is_err());
}
