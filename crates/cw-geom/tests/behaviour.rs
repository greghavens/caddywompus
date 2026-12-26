//! Validation, parameterisation and intersection rules of the curve and surface types: what
//! the factories and setters accept, where parameters start and run, how transforms act, and
//! what the intersections report.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, PI, SQRT_2, TAU};

use cw_geom::conventions::{SURFACE_ANGLE_START, arc_sweep};
use cw_geom::{
    Arc2D, Arc3D, Circle2D, Circle3D, Cone, Curve3D, Cylinder, Ellipse2D, Ellipse3D,
    EllipticalArc2D, EllipticalArc3D, EllipticalCone, EllipticalCylinder, ErrorCode, GeomError,
    InfiniteLine3D, Line2D, Line3D, Plane, Polyline3D, Sphere, Surface, SurfaceIntersection, Torus,
};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Interval, Matrix3, Matrix4, Point2, Point3, Vector2, Vector3};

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

fn internal(e: GeomError) {
    assert_eq!(e.code(), ErrorCode::InternalValidationError, "{e:?}");
}

fn scale4(x: f64, y: f64, z: f64) -> Matrix4 {
    Matrix4::from_rows([
        [x, 0.0, 0.0, 0.0],
        [0.0, y, 0.0, 0.0],
        [0.0, 0.0, z, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ])
}

fn curve_of(h: &SurfaceIntersection) -> &Curve3D {
    match h {
        SurfaceIntersection::Curve(c) => c,
        other => panic!("expected a curve, got {other:?}"),
    }
}

// ----- validation -----

#[test]
fn line_end_points_may_coincide() {
    let a = p3(1.0, 2.0, 3.0);
    let l = Line3D::create(a, a).unwrap();
    assert_eq!(l.get_data(), (a, a));
    assert_eq!(l.point_at(0.7).unwrap(), a);
    Line2D::create(p2(1.0, 2.0), p2(1.0, 2.0)).unwrap();
    let mut l = Line3D::create(a, p3(2.0, 2.0, 3.0)).unwrap();
    l.set_end_point(a).unwrap();
    l.set_start_point(p3(2.0, 2.0, 3.0)).unwrap();
}

#[test]
fn proper_segments_need_a_direction() {
    let a = p3(1.0, 2.0, 3.0);
    let msg = |r: Result<Line3D, GeomError>| r.unwrap_err().to_string();
    assert_eq!(
        msg(Line3D::create_proper(a, a)),
        "argument endPoint is invalid"
    );
    assert_eq!(
        msg(Line3D::create_proper(a, p3(1.0 + 1e-12, 2.0, 3.0))),
        "argument endPoint is invalid"
    );
    assert!(Line3D::create_proper(a, p3(f64::NAN, 2.0, 3.0)).is_err());
    assert!(Line3D::create_proper(p3(f64::INFINITY, 0.0, 0.0), a).is_err());
    let l = Line3D::create_proper(a, p3(2.0, 2.0, 3.0)).unwrap();
    assert_eq!(l.get_data(), (a, p3(2.0, 2.0, 3.0)));
    assert!(Line2D::create_proper(p2(1.0, 2.0), p2(1.0, 2.0)).is_err());
    assert!(Line2D::create_proper(p2(1.0, 2.0), p2(1.0, 3.0)).is_ok());
}

#[test]
fn proper_conics_need_a_frame_and_an_extent() {
    use cw_geom::curve3d::ARC3D_OVERLOAD_MESSAGE;
    let o = Point3::ORIGIN;
    let nan = f64::NAN;
    let msg = |e: GeomError| e.to_string();
    // Circles: a finite centre and normal; any radius, stored as the factory stores it.
    assert_eq!(
        msg(Circle3D::create_proper(p3(nan, 0.0, 0.0), Vector3::Z, 1.0).unwrap_err()),
        "argument center is invalid"
    );
    assert_eq!(
        msg(Circle3D::create_proper(o, Vector3::ZERO, 1.0).unwrap_err()),
        "argument normal is invalid"
    );
    assert_eq!(
        Circle3D::create_proper(o, Vector3::Z, -2.0)
            .unwrap()
            .radius(),
        2.0
    );
    // Arcs: axes, a positive radius and a sweep in both senses.
    let arc = |n: Vector3, r: Vector3, rad: f64, s: f64, e: f64| {
        Arc3D::create_proper(o, n, r, rad, s, e).map_err(msg)
    };
    let z = Vector3::Z;
    let x = Vector3::X;
    assert_eq!(
        arc(Vector3::ZERO, x, 1.0, 0.0, 1.0).unwrap_err(),
        "argument normal is invalid for the arc axes"
    );
    assert_eq!(
        arc(z, v3(1.0, 0.0, 1.0), 1.0, 0.0, 1.0).unwrap_err(),
        "argument referenceVector is invalid"
    );
    for r in [0.0, -1.0, nan, f64::INFINITY] {
        assert_eq!(
            arc(z, x, r, 0.0, 1.0).unwrap_err(),
            "argument radius is invalid"
        );
    }
    for (s, e) in [
        (1.0, 1.0),
        (nan, 1.0),
        (0.0, f64::INFINITY),
        (1e300, 1e300 + 1.0),
    ] {
        assert_eq!(
            arc(z, x, 1.0, s, e).unwrap_err(),
            ARC3D_OVERLOAD_MESSAGE,
            "{s} {e}"
        );
    }
    // A whole number of turns is a sweep; the factory keeps the given end angle.
    let a = arc(z, x, 1.0, 0.0, 6.0 * PI).unwrap();
    assert_eq!(a.get_data().5, 6.0 * PI);
    // Ellipses: axes, then the major radius, then the minor (not above the major).
    let ell = |m: Vector3, a: f64, b: f64| Ellipse3D::create_proper(o, z, m, a, b).map_err(msg);
    assert_eq!(
        ell(v3(1.0, 0.0, 1.0), 2.0, 1.0).unwrap_err(),
        "argument majorAxis is invalid"
    );
    assert_eq!(
        ell(x, 0.0, 1.0).unwrap_err(),
        "argument majorRadius is invalid"
    );
    assert_eq!(
        ell(x, 1.0, 2.0).unwrap_err(),
        "argument minorRadius is invalid"
    );
    assert_eq!(
        ell(x, 2.0, nan).unwrap_err(),
        "argument minorRadius is invalid"
    );
    assert!(ell(x, 2.0, 2.0).is_ok());
    // Elliptical arcs: the ellipse checks, then the angles.
    let earc = |a: f64, b: f64, s: f64, e: f64| {
        EllipticalArc3D::create_proper(o, z, x, a, b, s, e).map_err(msg)
    };
    assert_eq!(
        earc(1.0, 2.0, 1.0, 1.0).unwrap_err(),
        "argument minorRadius is invalid"
    );
    assert_eq!(
        earc(2.0, 1.0, 1.0, 1.0).unwrap_err(),
        "argument endAngle is invalid"
    );
    assert!(earc(2.0, 1.0, 0.0, 1.0).is_ok());
}

#[test]
fn zero_and_negative_radii() {
    // Arcs check nothing; a negative radius is stored as |r| with the frame turned by half a
    // turn.
    Arc2D::create_by_center(Point2::ORIGIN, 0.0, 0.0, 1.0, false).unwrap();
    Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 0.0, 0.0, 1.0).unwrap();
    let a = Arc2D::create_by_center(Point2::ORIGIN, -1.0, 0.0, FRAC_PI_2, false).unwrap();
    assert_eq!(a.radius(), 1.0);
    assert!(near2(a.point_at(0.0).unwrap(), p2(-1.0, 0.0)));
    // The sphere factory accepts 0 and gives an internal-validation error below it.
    Sphere::create(Point3::ORIGIN, 0.0).unwrap();
    internal(Sphere::create(Point3::ORIGIN, -1.0).unwrap_err());
    Cylinder::create(Point3::ORIGIN, Vector3::Z, 0.0).unwrap();
}

#[test]
fn ellipse_radii_are_never_compared() {
    let e = Ellipse2D::create(Point2::ORIGIN, Vector2::X, 1.0, 2.0).unwrap();
    assert_eq!(e.get_data(), (Point2::ORIGIN, Vector2::X, 1.0, 2.0));
    Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 2.0).unwrap();
    let e3 = Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 5.0, 7.0).unwrap();
    assert_eq!((e3.major_radius(), e3.minor_radius()), (5.0, 7.0));
    let mut e = e;
    assert_eq!(
        e.set(Point2::ORIGIN, Vector2::X, -1.0, 1.0).unwrap_err(),
        bad("argument majorRadius is invalid")
    );
    assert_eq!(
        e.set(Point2::ORIGIN, Vector2::X, 1.0, -1.0).unwrap_err(),
        bad("argument minorRadius is invalid")
    );
}

#[test]
fn arc_sweeps_are_not_validated() {
    let a = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 1.0, 1.0, false).unwrap();
    assert_eq!(a.sweep(), 0.0);
    let full = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, TAU, false).unwrap();
    assert_eq!(full.sweep(), TAU);
    assert_eq!(arc_sweep(0.0, 3.0 * TAU), 3.0 * TAU);
    Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 0.5, 0.5).unwrap();
    // An end below the start is raised by whole turns.
    let b = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 5.9, 0.3, false).unwrap();
    assert_eq!((b.start_angle(), b.end_angle()), (5.9, 0.3 + TAU));
    let c = Arc2D::create_by_center(Point2::ORIGIN, 1.0, PI, 0.0, true).unwrap();
    assert_eq!((c.start_angle(), c.end_angle()), (PI, TAU));
}

#[test]
fn arc_angles_round_trip() {
    let a = Arc2D::create_by_center(p2(1.0, 1.0), 2.0, -1.0, 7.0, false).unwrap();
    assert_eq!(a.get_data(), (p2(1.0, 1.0), 2.0, -1.0, 7.0, false));
    let c = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, -FRAC_PI_2, true).unwrap();
    assert_eq!(c.get_data(), (Point2::ORIGIN, 1.0, 0.0, 1.5 * PI, true));
    let e = EllipticalArc2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0, 5.0, 9.0).unwrap();
    assert_eq!((e.start_angle(), e.end_angle()), (5.0, 9.0));
}

#[test]
fn cone_half_angles() {
    // The factory reads back asin(sin h).
    for (input, expected) in [
        (0.0, 0.0),
        (-1.0, -1.0),
        (2.0, PI - 2.0),
        (5.0, 5.0 - TAU),
        (-5.0, TAU - 5.0),
        (3.0, PI - 3.0),
    ] {
        let c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, input).unwrap();
        assert!(
            (c.half_angle() - expected).abs() < 1e-15,
            "{input}: {}",
            c.half_angle()
        );
    }
    let e = EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, 2.0).unwrap();
    assert!((e.half_angle() - (PI - 2.0)).abs() < 1e-15);
    // The setter keeps the normal orientation and reads back asin(|sin h|).
    let mut c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 0.5).unwrap();
    c.set_half_angle(-5.0).unwrap();
    assert!(
        (c.half_angle() - (TAU - 5.0)).abs() < 1e-15,
        "{}",
        c.half_angle()
    );
    // With cos h < 0 the cone narrows towards +axis and its normals point inward.
    let c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 2.0).unwrap();
    assert!((c.apex().z - 0.45765755436).abs() < 1e-10, "{:?}", c.apex());
    let n = c.normal_at_parameter(p2(0.0, 0.0)).unwrap();
    assert!(n.x < 0.0, "{n:?}");
}

#[test]
fn nan_cone_evaluates_to_nan() {
    let c = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, f64::NAN).unwrap());
    let d = c.evaluate(p2(0.0, 0.0), 0).unwrap();
    assert!(d.point.x.is_nan());
    let xy = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    assert!(xy.intersect_with_surface(&c).unwrap().is_empty());
}

#[test]
fn torus_radii() {
    let t = Torus::create(Point3::ORIGIN, Vector3::Z, 1.0, 2.0).unwrap();
    assert_eq!(t.get_data(), (Point3::ORIGIN, Vector3::Z, 1.0, 2.0));
    internal(Torus::create(Point3::ORIGIN, Vector3::Z, 0.0, 1.0).unwrap_err());
    internal(Torus::create(Point3::ORIGIN, Vector3::Z, 1.0, 0.0).unwrap_err());
    Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, f64::INFINITY).unwrap();
    Torus::create(Point3::ORIGIN, Vector3::Z, f64::NAN, 1.0).unwrap();
}

#[test]
fn non_finite_inputs_are_accepted() {
    let nan = f64::NAN;
    let inf = f64::INFINITY;
    Circle2D::create_by_center(p2(nan, 0.0), 1.0).unwrap();
    Sphere::create(p3(0.0, inf, 0.0), 1.0).unwrap();
    Plane::create(p3(nan, 0.0, 0.0), Vector3::Z).unwrap();
    Plane::create(Point3::ORIGIN, v3(nan, 0.0, 1.0)).unwrap();
    Line3D::create(Point3::ORIGIN, p3(1.0, nan, 0.0)).unwrap();
    InfiniteLine3D::create(Point3::ORIGIN, v3(inf, 0.0, 0.0)).unwrap();
    InfiniteLine3D::create(Point3::ORIGIN, Vector3::ZERO).unwrap();
    Arc2D::create_by_center(Point2::ORIGIN, 1.0, nan, 1.0, false).unwrap();
    Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, inf).unwrap();
    // The one rejection: a cylinder with a NaN radius.
    internal(Cylinder::create(Point3::ORIGIN, Vector3::Z, nan).unwrap_err());
}

#[test]
fn failed_calls_leave_the_object_unchanged() {
    let mut p = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    let before = p;
    assert_eq!(
        p.set_uv_directions(Vector3::X, v3(1.0, 1.0, 0.0))
            .unwrap_err(),
        GeomError::VectorsNotPerpendicular
    );
    assert_eq!(p, before);
    let mut e = Ellipse2D::create(p2(1.0, 0.0), Vector2::X, 2.0, 1.0).unwrap();
    let before = e;
    assert!(e.set(Point2::ORIGIN, Vector2::X, -1.0, 1.0).is_err());
    assert_eq!(e, before);
}

#[test]
fn setters() {
    let mut e = Ellipse2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0).unwrap();
    e.set_major_axis(Vector2::ZERO).unwrap();
    assert_eq!(
        e.set_major_radius(-1.0).unwrap_err(),
        bad("argument value is invalid")
    );
    let mut s = Sphere::create(Point3::ORIGIN, 1.0).unwrap();
    s.set_radius(-2.0).unwrap();
    assert_eq!(s.radius(), 2.0);
}

#[test]
fn plane_validation_uses_fixed_absolute_tolerances() {
    let o = Point3::ORIGIN;
    // A vector is zero-length at or below 1e-12, whatever the application settings.
    assert!(
        (Plane::create(o, v3(0.0, 0.0, 1e-11)).unwrap().normal() - Vector3::Z).length() < 1e-15
    );
    assert_eq!(
        Plane::create(o, v3(0.0, 0.0, 1e-13)).unwrap_err(),
        GeomError::ZeroLengthVector
    );
    // Non-finite origins and normals pass the zero-length test.
    assert!(Plane::create(p3(f64::NAN, 0.0, 0.0), Vector3::Z).is_ok());
    assert!(Plane::create(o, v3(f64::NAN, 0.0, 1.0)).is_ok());
    // A non-finite direction passes the zero-length test and fails the perpendicular one.
    for bad_u in [v3(f64::NAN, 0.0, 0.0), v3(f64::INFINITY, 0.0, 0.0)] {
        assert_eq!(
            Plane::create_using_directions(o, bad_u, Vector3::Y).unwrap_err(),
            GeomError::VectorsNotPerpendicular
        );
    }
    assert_eq!(
        Plane::create_using_directions(o, Vector3::ZERO, Vector3::Y).unwrap_err(),
        GeomError::ZeroLengthVector
    );
    // Tiny directions are stored raw: the normal getter returns their raw cross product.
    let tiny = Plane::create_using_directions(o, v3(1e-11, 0.0, 0.0), v3(0.0, 1e-11, 0.0)).unwrap();
    assert!((tiny.normal() - v3(0.0, 0.0, 1e-22)).length() < 1e-30);
    assert!((tiny.u_direction() - Vector3::X).length() < 1e-15);
}

#[test]
fn degenerate_planes_evaluate_without_failing() {
    // A zero normal set on a plane gives zero directions; every parameter maps to the origin
    // and the normal evaluator reports the zero vector.
    let o = p3(1.0, 2.0, 3.0);
    let mut p = Plane::create(o, Vector3::Z).unwrap();
    p.set_normal(Vector3::ZERO).unwrap();
    assert_eq!(
        (p.u_direction(), p.v_direction(), p.normal()),
        (Vector3::ZERO, Vector3::ZERO, Vector3::ZERO)
    );
    assert_eq!(p.point_at(p2(1.0, 2.0)).unwrap(), o);
    assert_eq!(p.normal_at_parameter(p2(1.0, 2.0)).unwrap(), Vector3::ZERO);
    // A NaN normal gives NaN everywhere.
    p.set_normal(v3(f64::NAN, 0.0, 1.0)).unwrap();
    assert!(p.normal_at_parameter(p2(0.0, 0.0)).unwrap().x.is_nan());
    // Neither direction of a plane is closed; a cylinder is closed around its axis only.
    let q = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    assert!(!q.is_closed_in_u() && !q.is_closed_in_v());
    let c = Cylinder::create(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    assert!(!c.is_closed_in_u() && c.is_closed_in_v());
}

#[test]
fn conic_frames_keep_the_given_reference() {
    let o = Point3::ORIGIN;
    // A reference off the plane of the normal is kept; the normal tilts to stay perpendicular.
    let r = v3(1.0, 0.0, 1.0);
    let a = Arc3D::create_by_center(o, Vector3::Z, r, 1.0, 0.0, 1.0).unwrap();
    assert!((a.reference_vector() - r.normalized()).length() < 1e-15);
    assert!((a.normal() - v3(-1.0, 0.0, 1.0).normalized()).length() < 1e-15);
    // A zero reference gives a zero frame: every point is the centre and the normal is zero.
    let z = Arc3D::create_by_center(o, Vector3::Z, Vector3::ZERO, 1.0, 0.0, 1.0).unwrap();
    assert_eq!(
        (z.normal(), z.reference_vector()),
        (Vector3::ZERO, Vector3::ZERO)
    );
    assert_eq!(z.point_at(0.5).unwrap(), o);
    // A zero normal keeps the reference: the points lie on the line along it.
    let n = Arc3D::create_by_center(o, Vector3::ZERO, Vector3::X, 1.0, 0.0, 1.0).unwrap();
    assert_eq!(n.normal(), Vector3::ZERO);
    assert!(near3(n.point_at(0.5).unwrap(), p3(0.5f64.cos(), 0.0, 0.0)));
    // A circle with a zero normal has a zero frame.
    let c = Circle3D::create_by_center(o, Vector3::ZERO, 1.0).unwrap();
    assert_eq!(c.normal(), Vector3::ZERO);
    assert_eq!(c.point_at(0.5).unwrap(), o);
    // Ellipses follow the same rule for the major axis.
    let m = v3(1.0, 0.0, 1.0);
    let e = Ellipse3D::create(o, Vector3::Z, m, 2.0, 1.0).unwrap();
    assert!((e.major_axis() - m.normalized()).length() < 1e-15);
    assert!((e.normal() - v3(-1.0, 0.0, 1.0).normalized()).length() < 1e-15);
    // A new major axis pairs with a minor axis from the current normal; a zero one gives a
    // zero frame and a zero normal.
    let mut f = Ellipse3D::create(o, Vector3::Z, Vector3::X, 2.0, 1.0).unwrap();
    f.set_major_axis(Vector3::Y).unwrap();
    assert_eq!(f.normal(), Vector3::Z);
    assert!(near3(f.point_at(0.0).unwrap(), p3(0.0, 2.0, 0.0)));
    f.set_major_axis(Vector3::ZERO).unwrap();
    assert_eq!((f.normal(), f.major_axis()), (Vector3::ZERO, Vector3::ZERO));
    assert_eq!(f.point_at(0.5).unwrap(), o);
}

#[test]
fn conic_setters_accept_zero_and_infinity() {
    let o = Point3::ORIGIN;
    let mut e = Ellipse3D::create(o, Vector3::Z, Vector3::X, 2.0, 1.0).unwrap();
    e.set_major_radius(0.0).unwrap();
    e.set_minor_radius(f64::INFINITY).unwrap();
    assert_eq!((e.major_radius(), e.minor_radius()), (0.0, f64::INFINITY));
    for bad_value in [-1.0, f64::NAN] {
        let before = e;
        assert_eq!(
            e.set_major_radius(bad_value).unwrap_err(),
            bad("argument value is invalid")
        );
        assert_eq!(
            e.set_minor_radius(bad_value).unwrap_err(),
            bad("argument value is invalid")
        );
        assert_eq!(e, before);
    }
    let mut a = EllipticalArc3D::create(o, Vector3::Z, Vector3::X, 2.0, 1.0, 0.0, 1.0).unwrap();
    a.set_end_angle(f64::INFINITY).unwrap();
    let before = a;
    assert_eq!(
        a.set_start_angle(-1.0).unwrap_err(),
        bad("argument value is invalid")
    );
    assert_eq!(a, before);
    // The circular arcs check no angle or radius at all.
    let mut c = Arc3D::create_by_center(o, Vector3::Z, Vector3::X, 1.0, 0.0, 1.0).unwrap();
    c.set_start_angle(-1.0).unwrap();
    c.set_radius(f64::NAN).unwrap();
    assert!(c.radius().is_nan());
}

// ----- curve parameterisation -----

#[test]
fn clockwise_arc_parameterisation() {
    let a = Arc2D::create_by_center(Point2::ORIGIN, 2.0, 0.0, FRAC_PI_2, true).unwrap();
    assert_eq!(a.parameter_extents(), Some((0.0, FRAC_PI_2)));
    assert!(near2(a.point_at(0.0).unwrap(), p2(2.0, 0.0)));
    assert!(near2(a.point_at(FRAC_PI_2).unwrap(), p2(0.0, -2.0)));
    let b = Arc2D::create_by_center(Point2::ORIGIN, 2.0, PI, 0.0, true).unwrap();
    assert_eq!(b.parameter_extents(), Some((PI, TAU)));
    assert!(near2(b.point_at(PI).unwrap(), p2(-2.0, 0.0)));
    assert!(near2(b.point_at(TAU).unwrap(), p2(2.0, 0.0)));
}

#[test]
fn three_point_arc_frames() {
    // The frame's reference direction is the unit vector from the centre to the first point.
    let a = Arc2D::create_by_three_points(p2(1.0, 0.0), p2(0.0, 1.0), p2(-1.0, 0.0)).unwrap();
    assert!(!a.is_clockwise());
    assert_eq!(a.start_angle(), 0.0);
    assert!((a.end_angle() - PI).abs() < 1e-15);
    let b = Arc2D::create_by_three_points(p2(-1.0, 0.0), p2(0.0, 1.0), p2(1.0, 0.0)).unwrap();
    assert!(b.is_clockwise());
    assert_eq!(b.start_angle(), 0.0);
    assert!((b.end_angle() - PI).abs() < 1e-15);
    assert!(near2(b.point_at(0.0).unwrap(), p2(-1.0, 0.0)));
    assert!(near2(b.point_at(FRAC_PI_2).unwrap(), p2(0.0, 1.0)));
    let c = Arc2D::create_by_three_points(p2(0.0, -1.0), p2(1.0, 0.0), p2(-1.0, 0.0)).unwrap();
    assert_eq!(c.start_angle(), 0.0);
    assert!((c.end_angle() - 1.5 * PI).abs() < 1e-15);
    let d = Arc3D::create_by_three_points(p3(1.0, 0.0, 5.0), p3(0.0, 1.0, 5.0), p3(-1.0, 0.0, 5.0))
        .unwrap();
    assert!(near3(d.center(), p3(0.0, 0.0, 5.0)));
    assert!((d.normal() - Vector3::Z).length() < 1e-15);
    assert!((d.reference_vector() - Vector3::X).length() < 1e-15);
    assert!((d.end_angle() - PI).abs() < 1e-15);
    // Arcs from a centre measure from +X.
    let e = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, 1.0, true).unwrap();
    assert_eq!(e.reference_vector(), Vector2::X);
}

#[test]
fn circle_parameter_origin() {
    let c = |n: Vector3, r: f64| Circle3D::create_by_center(Point3::ORIGIN, n, r).unwrap();
    assert!(near3(
        c(Vector3::Z, 1.0).point_at(0.0).unwrap(),
        p3(1.0, 0.0, 0.0)
    ));
    assert!(near3(
        c(Vector3::X, 1.0).point_at(0.0).unwrap(),
        p3(0.0, 1.0, 0.0)
    ));
    assert!(near3(
        c(-Vector3::Z, 1.0).point_at(0.0).unwrap(),
        p3(-1.0, 0.0, 0.0)
    ));
    assert!(near3(
        c(Vector3::Y, 2.0).point_at(0.0).unwrap(),
        p3(-2.0, 0.0, 0.0)
    ));
    // The rule reads the components as given: (0.02, 0, 2) selects (−y, x, 0) = +Y.
    assert!(near3(
        c(v3(0.02, 0.0, 2.0), 1.0).point_at(0.0).unwrap(),
        p3(0.0, 1.0, 0.0)
    ));
    let n = v3(0.01, 0.01, 1.0).normalized();
    let expect = v3(n.z, 0.0, -n.x).normalized();
    assert!(near3(
        c(n, 1.0).point_at(0.0).unwrap(),
        Point3::ORIGIN + expect
    ));
}

#[test]
fn as_infinite_line_keeps_the_raw_direction() {
    let l = Line3D::create(p3(1.0, 1.0, 1.0), p3(3.0, 1.0, 1.0)).unwrap();
    let inf = l.as_infinite_line();
    assert_eq!(inf.raw_direction(), v3(2.0, 0.0, 0.0));
    assert_eq!(inf.direction(), Vector3::X);
    assert_eq!(inf.point_at(1.0).unwrap(), p3(3.0, 1.0, 1.0));
}

#[test]
fn is_circular_compares_translated_points() {
    let mk =
        |b: f64| EllipticalArc2D::create(Point2::ORIGIN, Vector2::X, 1.0, b, 0.0, 1.0).unwrap();
    assert!(mk(1.0).is_circular());
    assert!(mk(1.0 - 5e-11).is_circular());
    assert!(!mk(1.0 - 2e-10).is_circular());
    let far =
        EllipticalArc2D::create(p2(1e8, 0.0), Vector2::X, 1.0, 1.0 - 2e-10, 0.0, 1.0).unwrap();
    assert!(far.is_circular());
    // An overflowing translation is not circular.
    let huge = EllipticalArc2D::create(p2(1e308, 0.0), Vector2::X, 1e308, 1e308, 0.0, 1.0).unwrap();
    assert!(!huge.is_circular());
}

#[test]
fn colinear_rule() {
    let a = Line3D::create(Point3::ORIGIN, p3(1.0, 0.0, 0.0)).unwrap();
    let b = Line3D::create(p3(7.0, 0.0, 0.0), p3(5.0, 0.0, 0.0)).unwrap();
    let c = Line3D::create(p3(0.0, 1.0, 0.0), p3(1.0, 1.0, 0.0)).unwrap();
    assert!(a.is_colinear_to(&b));
    assert!(!a.is_colinear_to(&c));
    let far = Line3D::create(Point3::ORIGIN, p3(1e6, 1e-7, 0.0)).unwrap();
    assert!(a.is_colinear_to(&far));
    assert!(far.is_colinear_to(&a));
}

#[test]
fn infinite_line_get_data_direction() {
    let l = InfiniteLine3D::create(p3(1.0, 0.0, 0.0), v3(0.0, 2.0, 0.0)).unwrap();
    assert_eq!(l.get_data(), (p3(1.0, 0.0, 0.0), Vector3::Y));
    let tiny = InfiniteLine3D::create(Point3::ORIGIN, v3(0.0, 0.0, 1e-13)).unwrap();
    assert_eq!(tiny.get_data().1, v3(0.0, 0.0, 1e-13));
}

#[test]
fn stroke_counts() {
    // Radius 2, full turn: tolerance → number of points.
    let c = Circle2D::create_by_center(Point2::ORIGIN, 2.0).unwrap();
    let mut out = Vec::new();
    for (tol, count) in [(0.1, 11), (0.01, 33), (0.001, 101), (1e-5, 995)] {
        c.strokes(0.0, TAU, tol, &mut out).unwrap();
        assert_eq!(out.len(), count, "{tol}");
    }
    // The count is capped at 1500 chords.
    let u = Circle2D::create_by_center(Point2::ORIGIN, 1.0).unwrap();
    for tol in [1e-10, 1e-12] {
        u.strokes(0.0, TAU, tol, &mut out).unwrap();
        assert_eq!(out.len(), 1501);
    }
    assert!(u.strokes(0.0, 1e20, 0.01, &mut out).is_err());
    assert!(u.strokes(0.0, TAU, 0.0, &mut out).is_err());
}

#[test]
fn stroke_check_order() {
    use cw_math::eval::EvalError;
    // Every curve checks `from`, then `to`, then the tolerance; a NaN tolerance passes. The
    // out-of-range parameters are out under every curve's rule (an arc wraps a parameter by
    // whole turns, so they land in its gap).
    fn check<P>(c: &impl CurveEvaluator<Point = P>, end: f64) {
        let mut out = Vec::new();
        assert!(c.strokes(0.0, end, f64::NAN, &mut out).is_ok());
        assert!(matches!(
            c.strokes(0.0, end, 0.0, &mut out),
            Err(EvalError::InvalidTolerance)
        ));
        assert!(matches!(
            c.strokes(-3.0, end, 0.0, &mut out),
            Err(EvalError::ParameterOutOfRange { .. })
        ));
        assert!(matches!(
            c.strokes(0.0, end + 2.0, -1.0, &mut out),
            Err(EvalError::ParameterOutOfRange { .. })
        ));
    }
    let l3 = Line3D::create(Point3::ORIGIN, p3(2.0, 0.0, 0.0)).unwrap();
    check(&l3, l3.parameter_range().end);
    let l2 = Line2D::create(Point2::ORIGIN, p2(2.0, 0.0)).unwrap();
    check(&l2, l2.parameter_range().end);
    let pl =
        Polyline3D::create(vec![Point3::ORIGIN, p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)]).unwrap();
    check(&pl, pl.parameter_range().end);
    let arc = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, FRAC_PI_2, false).unwrap();
    check(&arc, FRAC_PI_2);
}

#[test]
fn as_nurbs_curve_layout() {
    let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 2.0).unwrap();
    let n = c.as_nurbs_curve().unwrap();
    assert_eq!(n.degree(), 2);
    assert_eq!(n.control_point_count(), 9);
    assert!((n.knots()[3] - FRAC_PI_2).abs() < 1e-15);
    assert!(n.is_rational() && !n.is_periodic() && n.is_closed());
    // A sweep of 2 takes two segments with a double knot at 1.
    let a = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, 2.0, false).unwrap();
    let n = a.as_nurbs_curve().unwrap();
    assert_eq!(n.knots(), [0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0]);
    // Above a full turn: four segments.
    let big = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, 3.0 * PI, false).unwrap();
    assert_eq!(big.as_nurbs_curve().unwrap().control_point_count(), 9);
}

#[test]
fn mirrored_elliptical_arc_round_trips() {
    let mut a =
        EllipticalArc2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0, 0.0, FRAC_PI_2).unwrap();
    let mut mirror = Matrix3::IDENTITY;
    mirror.m[1][1] = -1.0;
    a.transform_by(&mirror).unwrap();
    assert!(a.is_clockwise());
    assert!(near2(a.start_point(), p2(2.0, 0.0)) && near2(a.end_point(), p2(0.0, -1.0)));
    let (c, m, ra, rb, s, e) = a.get_data();
    assert_eq!((s, e), (0.0, FRAC_PI_2));
    let mut b = a;
    b.set(c, m, ra, rb, s, e).unwrap();
    assert!(!b.is_clockwise());
}

// ----- surface parameterisation -----

#[test]
fn surface_seams() {
    assert_eq!(SURFACE_ANGLE_START, -PI);
    let c = Cylinder::create(Point3::ORIGIN, Vector3::Z, 2.0).unwrap();
    let pv = c.param_anomaly().periodicity_v.unwrap();
    assert_eq!((pv.period, pv.start), (TAU, -PI));
    assert_eq!(c.reference_direction(), Vector3::X);
    // The axis components as given: (0.02, 0, 2) gives +Y.
    let k = Cylinder::create(Point3::ORIGIN, v3(0.02, 0.0, 2.0), 1.0).unwrap();
    assert!((k.reference_direction() - Vector3::Y).length() < 1e-15);
    // Torus: unit(axis × Y), or unit(axis × X) when that is shorter than 0.5.
    let tz = Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap();
    assert_eq!(tz.reference_direction(), -Vector3::X);
    let ty = Torus::create(Point3::ORIGIN, Vector3::Y, 3.0, 1.0).unwrap();
    assert_eq!(ty.reference_direction(), -Vector3::Z);
}

#[test]
fn surface_parameter_roles() {
    let c = Cylinder::create(Point3::ORIGIN, Vector3::Z, 2.0).unwrap();
    assert!(near3(
        c.point_at(p2(1.5, FRAC_PI_2)).unwrap(),
        p3(0.0, 2.0, 3.0)
    ));
    assert!((c.normal_at_parameter(p2(0.0, 0.0)).unwrap() - Vector3::X).length() < 1e-15);
    let k = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap();
    assert!(near3(
        k.point_at(p2(SQRT_2, 0.0)).unwrap(),
        p3(2.0, 0.0, 1.0)
    ));
    let n = k.normal_at_parameter(p2(SQRT_2, 0.0)).unwrap();
    assert!((n - v3(1.0, 0.0, -1.0).normalized()).length() < 1e-15);
    let s = Sphere::create(Point3::ORIGIN, 1.0).unwrap();
    assert_eq!(s.u_range(), Interval::new(-FRAC_PI_2, FRAC_PI_2));
    assert!(near3(
        s.point_at(p2(FRAC_PI_2, 0.0)).unwrap(),
        p3(0.0, 0.0, 1.0)
    ));
    let t = Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap();
    assert!(near3(t.point_at(p2(0.0, 0.0)).unwrap(), p3(-4.0, 0.0, 0.0)));
    assert!(near3(
        t.point_at(p2(FRAC_PI_2, 0.0)).unwrap(),
        p3(-3.0, 0.0, 1.0)
    ));
}

#[test]
fn cone_range_is_half_bounded() {
    let k = Cone::create(Point3::ORIGIN, Vector3::Z, 2.0, 0.3).unwrap();
    let r = k.parametric_range();
    assert!((r.min.x - -3.383863361824123).abs() < 1e-12, "{r:?}");
    assert_eq!(r.max.x, f64::MAX);
    assert_eq!((r.min.y, r.max.y), (-PI, PI));
    let a = k.param_anomaly();
    assert!(a.unbounded_u && !a.unbounded_v);
    assert!(a.singularities_u.as_slice().is_empty());
    let pv = a.periodicity_v.unwrap();
    assert_eq!((pv.period, pv.start), (TAU, -PI));
}

#[test]
fn elliptical_cone_scaling() {
    let k = EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, FRAC_PI_4)
        .unwrap();
    assert!(near3(
        k.point_at(p2(FRAC_1_SQRT_2, 0.0)).unwrap(),
        p3(3.0, 0.0, 1.0)
    ));
    assert!(near3(
        k.point_at(p2(FRAC_1_SQRT_2, FRAC_PI_2)).unwrap(),
        p3(0.0, 1.5, 1.0)
    ));
    assert!((k.u_range().start + SQRT_2).abs() < 1e-15);
}

#[test]
fn plane_evaluator_uses_the_raw_directions() {
    let p = Plane::create_using_directions(Point3::ORIGIN, v3(2.0, 0.0, 0.0), v3(0.0, 3.0, 0.0))
        .unwrap();
    assert_eq!(p.point_at(p2(1.0, 1.0)).unwrap(), p3(2.0, 3.0, 0.0));
    assert_eq!(p.u_direction(), Vector3::X);
}

#[test]
fn plane_parametric_range_is_null() {
    let plane = Plane::create(p3(1.0, 2.0, 3.0), v3(0.0, 1.0, 1.0)).unwrap();
    assert!(plane.reported_parametric_range().is_none());
    let a = plane.param_anomaly();
    assert!(a.unbounded_u && a.unbounded_v);
    let c = Surface::Cylinder(Cylinder::create(Point3::ORIGIN, Vector3::Z, 1.0).unwrap());
    let r = c.reported_parametric_range().unwrap();
    assert_eq!((r.min, r.max), (p2(0.0, -PI), p2(0.0, PI)));
}

// ----- transforms -----

#[test]
fn transforms_are_exact_affine_images() {
    let squash = scale4(2.0, 1.0, 1.0);
    let mut c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    c.transform_by(&squash).unwrap();
    assert_eq!(c.radius(), 2.0);
    assert!(near3(c.point_at(FRAC_PI_2).unwrap(), p3(0.0, 1.0, 0.0)));
    // Analytic surfaces take only similarities; anything else leaves them unchanged.
    let mut s = Sphere::create(Point3::ORIGIN, 1.0).unwrap();
    let before = s;
    s.transform_by(&squash).unwrap();
    assert_eq!(s, before);
    s.transform_by(&scale4(2.0, 2.0, 2.0)).unwrap();
    assert_eq!(s.radius(), 2.0);
    // A mirror flips a 2D arc's sense and keeps its end points.
    let mut a = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, FRAC_PI_2, false).unwrap();
    let mirror = Matrix3::from_rows([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]]);
    a.transform_by(&mirror).unwrap();
    assert!(a.is_clockwise());
    assert!(near2(a.start_point(), p2(1.0, 0.0)));
    assert!(near2(a.end_point(), p2(0.0, -1.0)));
    // A mirrored cylinder maps each parameter pair to the mirrored point and keeps its
    // normals outward.
    let mut k = Cylinder::create(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    let at = p2(2.0, 1.0);
    let before = k.point_at(at).unwrap();
    let mirror_y = scale4(1.0, -1.0, 1.0);
    k.transform_by(&mirror_y).unwrap();
    assert!(near3(
        k.point_at(at).unwrap(),
        mirror_y.transform_point(before)
    ));
    assert!((k.normal_at_parameter(p2(0.0, 0.0)).unwrap() - Vector3::X).length() < 1e-15);
}

#[test]
fn proper_transforms_keep_the_shape_or_fail() {
    let squash = scale4(2.0, 1.0, 1.0);
    let msg = |e: GeomError| e.to_string();
    // Conics and analytic surfaces need a similarity; a failure leaves them unchanged.
    let circle = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    let mut c = Curve3D::Circle(circle);
    assert_eq!(
        msg(c.transform_proper(&squash).unwrap_err()),
        "argument matrix is invalid"
    );
    assert_eq!(c, Curve3D::Circle(circle));
    c.transform_proper(&scale4(3.0, 3.0, 3.0)).unwrap();
    let Curve3D::Circle(big) = c else { panic!() };
    assert_eq!(big.radius(), 3.0);
    let sphere = Sphere::create(Point3::ORIGIN, 1.0).unwrap();
    let mut s = Surface::Sphere(sphere);
    assert!(s.transform_proper(&squash).is_err());
    assert_eq!(s, Surface::Sphere(sphere));
    // Lines, planes and NURBS take any affine matrix.
    let mut l = Curve3D::Line(Line3D::create(Point3::ORIGIN, p3(1.0, 1.0, 0.0)).unwrap());
    l.transform_proper(&squash).unwrap();
    let Curve3D::Line(l2) = l else { panic!() };
    assert_eq!(l2.get_data(), (Point3::ORIGIN, p3(2.0, 1.0, 0.0)));
    let mut p = Surface::Plane(Plane::create(Point3::ORIGIN, Vector3::Z).unwrap());
    p.transform_proper(&squash).unwrap();
    // A matrix that collapses a segment or a plane, or is not affine, fails.
    let flatten = scale4(1.0, 1.0, 0.0);
    let mut v = Curve3D::Line(Line3D::create(Point3::ORIGIN, p3(0.0, 0.0, 1.0)).unwrap());
    assert!(v.transform_proper(&flatten).is_err());
    let mut side = Surface::Plane(Plane::create(Point3::ORIGIN, Vector3::X).unwrap());
    assert!(side.transform_proper(&flatten).is_err());
    let mut perspective = Matrix4::IDENTITY;
    perspective.m[3][2] = 1.0;
    assert!(l.transform_proper(&perspective).is_err());
    // A scale that overflows a radius fails.
    let mut huge =
        Curve3D::Circle(Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1e300).unwrap());
    assert!(huge.transform_proper(&scale4(1e10, 1e10, 1e10)).is_err());
}

// ----- intersections -----

#[test]
fn intersections_return_every_result() {
    // No path caps its results: a zigzag crossing the plane z = 0 ten times gives ten points,
    // in the curve's order.
    let pts: Vec<Point3> = (0..=10)
        .map(|i| p3(i as f64, 0.0, if i % 2 == 0 { -1.0 } else { 1.0 }))
        .collect();
    let zigzag = Curve3D::Polyline(Polyline3D::create(pts).unwrap());
    let xy = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    let hits = xy.intersect_with_curve(&zigzag);
    assert_eq!(hits.len(), 10);
    for (i, h) in hits.iter().enumerate() {
        assert!(near3(*h, p3(i as f64 + 0.5, 0.0, 0.0)), "{i}: {h:?}");
    }
    // The same through a line: the line along x crosses every leg.
    let axis = Line3D::create(p3(-1.0, 0.0, 0.0), p3(11.0, 0.0, 0.0)).unwrap();
    assert_eq!(axis.intersect_with_curve(&zigzag).len(), 10);
}

#[test]
fn overlaps() {
    // Line × line: a collinear overlap of positive length gives nothing; touching end
    // points give the point.
    let a = Line3D::create(Point3::ORIGIN, p3(2.0, 0.0, 0.0)).unwrap();
    let b = Line3D::create(p3(1.0, 0.0, 0.0), p3(3.0, 0.0, 0.0)).unwrap();
    assert!(a.intersect_with_curve(&Curve3D::Line(b)).is_empty());
    let u = Line3D::create(Point3::ORIGIN, p3(1.0, 0.0, 0.0)).unwrap();
    let w = Line3D::create(p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)).unwrap();
    assert_eq!(
        u.intersect_with_curve(&Curve3D::Line(w)).as_slice(),
        &[p3(1.0, 0.0, 0.0)]
    );
    // A curve lying in a plane gives the start of the coincident run; a bounded line gives
    // nothing.
    let xy = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    let h = xy.intersect_with_curve(&Curve3D::Circle(c));
    assert_eq!(h.len(), 1);
    assert!(near3(h[0], c.point_at(0.0).unwrap()));
    assert!(xy.intersect_with_curve(&Curve3D::Line(a)).is_empty());
    // Line × surface: the low end of the overlap, in line order.
    assert_eq!(
        a.intersect_with_surface(&Surface::Plane(xy))
            .unwrap()
            .as_slice(),
        &[Point3::ORIGIN]
    );
    let back = Line3D::create(p3(2.0, 0.0, 0.0), Point3::ORIGIN).unwrap();
    assert_eq!(
        back.intersect_with_surface(&Surface::Plane(xy))
            .unwrap()
            .as_slice(),
        &[p3(2.0, 0.0, 0.0)]
    );
}

#[test]
fn tangencies() {
    let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    let t = Line3D::create(p3(-2.0, 1.0, 0.0), p3(2.0, 1.0, 0.0)).unwrap();
    let h = t.intersect_with_curve(&Curve3D::Circle(c));
    assert_eq!(h.len(), 1);
    assert!(near3(h[0], p3(0.0, 1.0, 0.0)));
    let s = Surface::Sphere(Sphere::create(Point3::ORIGIN, 1.0).unwrap());
    assert_eq!(t.intersect_with_surface(&s).unwrap().len(), 1);
    // Plane × sphere: within the tolerance of touching gives nothing; further in, a circle.
    let touch = Plane::create(p3(0.0, 0.0, 1.0 - 5e-11), Vector3::Z).unwrap();
    assert!(touch.intersect_with_surface(&s).unwrap().is_empty());
    let cut = Plane::create(p3(0.0, 0.0, 1.0 - 2e-10), Vector3::Z).unwrap();
    match curve_of(&cut.intersect_with_surface(&s).unwrap()[0]) {
        Curve3D::Circle(k) => assert!((k.radius() - (4e-10_f64).sqrt()).abs() < 1e-9),
        other => panic!("{other:?}"),
    }
}

#[test]
fn intersection_order() {
    // Line × circle: circle-parameter order.
    let circle = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 2.0).unwrap();
    let secant = Line3D::create(p3(-5.0, 0.0, 0.0), p3(5.0, 0.0, 0.0)).unwrap();
    let h = secant.intersect_with_curve(&Curve3D::Circle(circle));
    assert!(near3(h[0], p3(2.0, 0.0, 0.0)) && near3(h[1], p3(-2.0, 0.0, 0.0)));
    // Line × ellipse: line order.
    let e = Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0).unwrap();
    let fwd = Line3D::create(p3(-2.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)).unwrap();
    let h = fwd.intersect_with_curve(&Curve3D::Ellipse(e));
    assert_eq!(h.len(), 2);
    assert!(
        h[0].distance_to(p3(-2.0, 0.0, 0.0)) < 1e-9 && h[1].distance_to(p3(2.0, 0.0, 0.0)) < 1e-9
    );
    let back = Line3D::create(p3(2.0, 0.0, 0.0), p3(-2.0, 0.0, 0.0)).unwrap();
    let h = back.intersect_with_curve(&Curve3D::Ellipse(e));
    assert!(
        h[0].distance_to(p3(2.0, 0.0, 0.0)) < 1e-9 && h[1].distance_to(p3(-2.0, 0.0, 0.0)) < 1e-9
    );
    // Line × surface: line order.
    let s = Surface::Sphere(Sphere::create(Point3::ORIGIN, 2.0).unwrap());
    let h = secant.intersect_with_surface(&s).unwrap();
    assert!(near3(h[0], p3(-2.0, 0.0, 0.0)) && near3(h[1], p3(2.0, 0.0, 0.0)));
    // Plane × cylinder parallel to the axis: lines in descending base angle, each along
    // n × outward normal.
    let cyl = Surface::Cylinder(Cylinder::create(Point3::ORIGIN, Vector3::Z, 1.0).unwrap());
    let x = Plane::create(p3(0.5, 0.0, 0.0), Vector3::X).unwrap();
    let h = x.intersect_with_surface(&cyl).unwrap();
    assert_eq!(h.len(), 2);
    let half = 0.75_f64.sqrt();
    for (item, (y, dz)) in h.iter().zip([(half, 1.0), (-half, -1.0)]) {
        match curve_of(item) {
            Curve3D::InfiniteLine(l) => {
                assert!(near3(l.origin(), p3(0.5, y, 0.0)), "{:?}", l.origin());
                assert!(
                    (l.direction() - v3(0.0, 0.0, dz)).length() < 1e-12,
                    "{:?}",
                    l.direction()
                );
            }
            other => panic!("{other:?}"),
        }
    }
    // Plane × torus perpendicular to the axis: the outer circle (plane normal) first, then
    // the inner one (reversed normal).
    let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
    let z = Plane::create(p3(0.0, 0.0, 0.5), Vector3::Z).unwrap();
    let h = z.intersect_with_surface(&t).unwrap();
    let w = 0.75_f64.sqrt();
    for (item, (r, nz)) in h.iter().zip([(3.0 + w, 1.0), (3.0 - w, -1.0)]) {
        match curve_of(item) {
            Curve3D::Circle(k) => {
                assert!((k.radius() - r).abs() < 1e-12);
                assert_eq!(k.normal(), v3(0.0, 0.0, nz));
            }
            other => panic!("{other:?}"),
        }
    }
}

#[test]
fn plane_plane_line_origin() {
    let xy = Plane::create(p3(3.0, 4.0, 0.0), Vector3::Z).unwrap();
    let tilted = Plane::create(p3(0.0, 0.0, 1.0), v3(0.0, 2.0, 2.0)).unwrap();
    let l = xy.intersect_with_plane(&tilted).unwrap();
    assert!(near3(l.origin(), p3(3.0, 1.0, 0.0)));
    assert!((l.raw_direction() - v3(-FRAC_1_SQRT_2, 0.0, 0.0)).length() < 1e-12);
    let parallel = Plane::create(p3(0.0, 0.0, 3.0), -Vector3::Z).unwrap();
    assert!(xy.intersect_with_plane(&parallel).is_none());
}

#[test]
fn plane_section_curves() {
    let cut = Plane::create(p3(0.0, 0.0, 1.0), Vector3::Z).unwrap();
    let cyl = Surface::Cylinder(Cylinder::create(Point3::ORIGIN, -Vector3::Z, 1.0).unwrap());
    match curve_of(&cut.intersect_with_surface(&cyl).unwrap()[0]) {
        Curve3D::Circle(c) => {
            assert!(near3(c.center(), p3(0.0, 0.0, 1.0)));
            assert_eq!(c.normal(), Vector3::Z);
            assert_eq!(c.parameter_range(), Interval::new(-PI, PI));
        }
        other => panic!("{other:?}"),
    }
    let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
    let through_axis = Plane::create(Point3::ORIGIN, Vector3::X).unwrap();
    let generators = through_axis.intersect_with_surface(&cone).unwrap();
    assert_eq!(generators.len(), 2);
    assert!(
        generators
            .iter()
            .all(|x| matches!(curve_of(x), Curve3D::InfiniteLine(_)))
    );
    let below = Plane::create(p3(0.0, 0.0, -2.0), Vector3::Z).unwrap();
    assert!(below.intersect_with_surface(&cone).unwrap().is_empty());
    let strip = Surface::EllipticalCylinder(
        EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 0.0).unwrap(),
    );
    match curve_of(&cut.intersect_with_surface(&strip).unwrap()[0]) {
        Curve3D::Ellipse(e) => {
            assert!(near3(e.center(), p3(0.0, 0.0, 1.0)));
            assert_eq!((e.major_radius(), e.minor_radius()), (2.0, 0.0));
        }
        other => panic!("{other:?}"),
    }
    assert!(cut.intersect_with_surface(&Surface::Plane(cut)).is_err());
}

/// The open branch of `Cone(O, Z, 1, π/4)` cut by `x = 0.5` (normal `normal`).
fn hyperbola(normal: Vector3) -> cw_nurbs::NurbsCurve3 {
    let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
    let plane = Plane::create(p3(0.5, 0.0, 0.0), normal).unwrap();
    match curve_of(&plane.intersect_with_surface(&cone).unwrap()[0]) {
        Curve3D::Nurbs(c) => c.clone(),
        other => panic!("{other:?}"),
    }
}

#[test]
fn open_cone_sections() {
    // The branch is cut where it leaves the ±1e4 world box, runs along n × outward normal,
    // and is one rational quadratic over [0, L].
    let c = hyperbola(Vector3::X);
    let r = c.parameter_range();
    assert_eq!(r.start, 0.0);
    assert!((r.end - 28286.392558967).abs() < 1e-6, "{r:?}");
    assert_eq!(c.knots(), [0.0, 0.0, 0.0, r.end, r.end, r.end]);
    let start = c.point_at(r.start).unwrap();
    let end = c.point_at(r.end).unwrap();
    assert!(
        start.distance_to(p3(0.5, -10000.9999875, 10000.0)) < 1e-6,
        "{start:?}"
    );
    assert!(
        end.distance_to(p3(0.5, 10000.9999875, 10000.0)) < 1e-6,
        "{end:?}"
    );
    let flipped = hyperbola(-Vector3::X);
    let fr = flipped.parameter_range();
    assert!(flipped.point_at(fr.start).unwrap().distance_to(end) < 1e-6);
    // The parabola.
    let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
    let para = Plane::create(Point3::ORIGIN, v3(1.0, 0.0, -1.0)).unwrap();
    match curve_of(&para.intersect_with_surface(&cone).unwrap()[0]) {
        Curve3D::Nurbs(c) => {
            assert!((c.parameter_range().end - 28287.099639235).abs() < 1e-6);
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn cone_sections_near_the_parabolic_boundary() {
    let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
    let apex = p3(0.0, 0.0, -1.0);
    let n = v3(1.0, 0.0, -(1.0 - 1e-13)).normalized();
    let plane = Plane::create(apex + n, n).unwrap();
    assert!(plane.intersect_with_surface(&cone).unwrap().is_empty());
    for c in [1.0 + 5e-13, 1.0 + 1e-9] {
        let n = v3(1.0, 0.0, c).normalized();
        let plane = Plane::create(apex + n * 1e-9, n).unwrap();
        assert!(
            plane.intersect_with_surface(&cone).unwrap().is_empty(),
            "{c}"
        );
    }
    let n = v3(1.0, 0.0, 1.001).normalized();
    let plane = Plane::create(apex + n * 1e-9, n).unwrap();
    let h = plane.intersect_with_surface(&cone).unwrap();
    assert!(matches!(curve_of(&h[0]), Curve3D::Ellipse(_)), "{h:?}");
}

#[test]
fn villarceau_sections_are_four_arcs() {
    let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
    let n = v3(1.0, 0.0, 2.0 * SQRT_2) / 3.0;
    let plane = Plane::create(Point3::ORIGIN, n).unwrap();
    let h = plane.intersect_with_surface(&t).unwrap();
    assert_eq!(h.len(), 4);
    let p1 = p3(8.0 / 3.0, 0.0, -2.0 * SQRT_2 / 3.0);
    let p2_ = p3(-8.0 / 3.0, 0.0, 2.0 * SQRT_2 / 3.0);
    let expect = [
        (p3(0.0, -1.0, 0.0), -n, p2_, p1),
        (p3(0.0, -1.0, 0.0), n, p2_, p1),
        (p3(0.0, 1.0, 0.0), -n, p1, p2_),
        (p3(0.0, 1.0, 0.0), n, p1, p2_),
    ];
    for (item, (centre, normal, from, to)) in h.iter().zip(expect) {
        match curve_of(item) {
            Curve3D::Arc(a) => {
                assert!((a.radius() - 3.0).abs() < 1e-12);
                assert!(a.center().distance_to(centre) < 1e-12, "{:?}", a.center());
                assert!((a.normal() - normal).length() < 1e-12, "{:?}", a.normal());
                assert!(
                    a.start_point().distance_to(from) < 1e-9,
                    "{:?}",
                    a.start_point()
                );
                assert!(a.end_point().distance_to(to) < 1e-9, "{:?}", a.end_point());
            }
            other => panic!("{other:?}"),
        }
    }
}

/// The traced section of the torus `R = 3, r = 1` by the plane through its centre with
/// normal `n`.
fn traced(n: Vector3) -> Vec<cw_nurbs::NurbsCurve3> {
    let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
    let plane = Plane::create(Point3::ORIGIN, n).unwrap();
    plane
        .intersect_with_surface(&t)
        .unwrap()
        .iter()
        .map(|h| match curve_of(h) {
            Curve3D::Nurbs(c) => c.clone(),
            other => panic!("{other:?}"),
        })
        .collect()
}

#[test]
fn traced_loops_start_on_the_outer_equator() {
    let curves = traced(v3(0.0, 1.0, 1.0));
    assert_eq!(curves.len(), 2);
    let starts = [p3(-4.0, 0.0, 0.0), p3(4.0, 0.0, 0.0)];
    let heads = [v3(0.0, -1.0, 1.0), v3(0.0, 1.0, -1.0)];
    for (c, (s, h)) in curves.iter().zip(starts.into_iter().zip(heads)) {
        let r = c.parameter_range();
        assert_eq!(r.start, 0.0);
        assert!(c.point_at(r.start).unwrap().distance_to(s) < 1e-12);
        assert!(c.point_at(r.end).unwrap().distance_to(s) < 1e-12);
        let d = c.tangent(r.start).unwrap();
        assert!((d - h.normalized()).length() < 1e-9, "{d:?}");
    }
}

#[test]
fn traced_loops_are_within_the_fit_tolerance() {
    let n = v3(0.0, 1.0, 1.0).normalized();
    let t = Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap();
    for c in traced(n) {
        let r = c.parameter_range();
        for i in 0..=200 {
            let q = c
                .point_at(r.start + (r.end - r.start) * f64::from(i) / 200.0)
                .unwrap();
            assert!(t.distance_to(q) <= 1e-3);
            assert!(n.dot(q - Point3::ORIGIN).abs() <= 1e-3);
        }
    }
}

#[test]
fn traced_loops_ignore_periodic_seams() {
    // The plane rotated a quarter turn about Z crosses the parameter seams of the torus.
    let curves = traced(v3(-1.0, 0.0, 1.0));
    assert_eq!(curves.len(), 2);
    for c in curves {
        let r = c.parameter_range();
        assert!(
            c.point_at(r.start)
                .unwrap()
                .distance_to(c.point_at(r.end).unwrap())
                < 1e-12
        );
    }
}

// ----- polylines -----

#[test]
fn polyline_degenerate() {
    let pl = Polyline3D::create(vec![
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
    ])
    .unwrap();
    assert_eq!(pl.parameter_range(), Interval::new(0.0, 1.0));
    // The span search clamps to the zero-length last segment: NaN, not an error.
    assert!(pl.point_at(1.0).unwrap().x.is_nan());
    let inner = Polyline3D::create(vec![
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(2.0, 0.0, 0.0),
    ])
    .unwrap();
    assert!(near3(inner.point_at(1.0).unwrap(), p3(1.0, 0.0, 0.0)));
    inner.as_nurbs_curve().unwrap();
    let deg = Polyline3D::create(vec![p3(1.0, 2.0, 3.0); 3]).unwrap();
    assert_eq!(deg.parameter_range(), Interval::new(0.0, 0.0));
    assert!(deg.point_at(0.0).unwrap().x.is_nan());
    assert_eq!(deg.parameter_at_point(p3(1.0, 2.0, 3.0)).unwrap(), 0.0);
    assert_eq!(deg.parameter_at_point(p3(1.0, 2.0, 4.0)).unwrap(), -1.0);
}

#[test]
fn polyline_points_and_strokes() {
    let pl = Polyline3D::create(vec![
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ])
    .unwrap();
    // Only points on the polyline have a parameter; any other point reads −1.
    for q in [
        p3(2.0, 1.0, 0.0),
        p3(-1.0, 0.0, 0.0),
        p3(1.5, 0.5, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(f64::NAN, 0.0, 0.0),
    ] {
        assert_eq!(pl.parameter_at_point(q).unwrap(), -1.0, "{q:?}");
    }
    assert_eq!(pl.parameter_at_point(p3(1.0, 0.5, 0.0)).unwrap(), 1.5);
    assert_eq!(pl.parameter_at_point(p3(1.0, 0.0, 0.0)).unwrap(), 1.0);
    // Strokes: the point at `from`, then every later vertex to the last one.
    let mut out = Vec::new();
    pl.strokes(0.5, 1.5, 1e-6, &mut out).unwrap();
    assert_eq!(
        out,
        [p3(0.5, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)]
    );
    pl.strokes(1.0, 2.0, 1e-6, &mut out).unwrap();
    assert_eq!(out, [p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)]);
}

#[test]
fn polyline_intersections_follow_the_segments() {
    // One point per segment crossing, in the polyline's order whichever way the line runs.
    let pl = Polyline3D::create(vec![
        p3(0.2, -1.0, 0.0),
        p3(0.2, 1.0, 0.0),
        p3(0.4, -1.0, 0.0),
    ])
    .unwrap();
    let axis = Line3D::create(p3(-1.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)).unwrap();
    let h = axis.intersect_with_curve(&Curve3D::Polyline(pl.clone()));
    assert_eq!(h.len(), 2);
    assert!(
        near3(h[0], p3(0.2, 0.0, 0.0)) && near3(h[1], p3(0.3, 0.0, 0.0)),
        "{h:?}"
    );
    let back = Line3D::create(p3(1.0, 0.0, 0.0), p3(-1.0, 0.0, 0.0)).unwrap();
    let h = back.intersect_with_curve(&Curve3D::Polyline(pl.clone()));
    assert!(
        near3(h[0], p3(0.2, 0.0, 0.0)) && near3(h[1], p3(0.3, 0.0, 0.0)),
        "{h:?}"
    );
    let x = Plane::create(Point3::ORIGIN, Vector3::Y).unwrap();
    let h = x.intersect_with_curve(&Curve3D::Polyline(pl));
    assert!(
        near3(h[0], p3(0.2, 0.0, 0.0)) && near3(h[1], p3(0.3, 0.0, 0.0)),
        "{h:?}"
    );
}

/// A sphere on its own axes: zero latitude and longitude on the reference direction, the
/// pole at latitude π/2, and longitude π/2 towards `pole × reference` (or the other way
/// with the longitude reversed). The reference direction is made perpendicular to the pole.
#[test]
fn sphere_on_its_own_axes() {
    let o = p3(1.0, -2.0, 0.5);
    let s3 = 3.0_f64.sqrt();
    let reference = v3(-1.0, -1.0, 1.0) * (1.0 / s3);
    let pole = v3(1.0, -2.0, -1.0) * (1.0 / 6.0_f64.sqrt());
    let at = |s: &Sphere, u: f64, v: f64| s.evaluate(p2(u, v), 0).unwrap().point;
    let close = |a: Point3, b: Point3| a.distance_to(b) < 1e-12;
    for reversed in [false, true] {
        // A reference direction leaning towards the pole is straightened.
        let s = Sphere::with_axes(o, 2.0, pole * 3.0, reference + pole * 0.25, reversed).unwrap();
        assert!((s.reference_direction() - reference).length() < 1e-12);
        assert!((s.pole() - pole).length() < 1e-12);
        assert_eq!(s.longitude_reversed(), reversed);
        assert!(close(at(&s, 0.0, 0.0), o + reference * 2.0));
        assert!(close(at(&s, FRAC_PI_2, 0.7), o + pole * 2.0));
        let side = if reversed {
            reference.cross(pole)
        } else {
            pole.cross(reference)
        };
        assert!(close(at(&s, 0.0, FRAC_PI_2), o + side * 2.0));
        // Parameters come back from their points, and the normal points outwards.
        for (u, v) in [(0.3, -2.0), (-1.1, 0.4), (0.9, 3.0)] {
            let q = at(&s, u, v);
            let back = s.parameter_at_point(q).unwrap();
            assert!(
                (back.x - u).abs() < 1e-12 && (back.y - v).abs() < 1e-12,
                "{back:?}"
            );
            let n = s.normal_at_parameter(p2(u, v)).unwrap();
            assert!((n - (q - o) * 0.5).length() < 1e-12);
        }
    }
    internal(Sphere::with_axes(o, 1.0, Vector3::ZERO, reference, false).unwrap_err());
    internal(Sphere::with_axes(o, 1.0, pole, pole * 2.0, false).unwrap_err());
    internal(Sphere::with_axes(o, -1.0, pole, reference, false).unwrap_err());
}

/// A torus with its own reference direction: `v = 0` on it, `v = π/2` towards
/// `axis × reference` (or the other way with the longitude reversed). The reference
/// direction is made perpendicular to the axis.
#[test]
fn torus_with_its_own_reference_direction() {
    let o = p3(0.5, 1.0, -2.0);
    let axis = v3(0.0, 0.6, 0.8);
    let reference = v3(1.0, 0.0, 0.0);
    let at = |t: &Torus, u: f64, v: f64| t.evaluate(p2(u, v), 0).unwrap().point;
    for reversed in [false, true] {
        let t = Torus::with_reference(o, axis * 2.0, 1.1, 0.4, reference + axis * 0.3, reversed)
            .unwrap();
        assert!((t.reference_direction() - reference).length() < 1e-12);
        assert_eq!(t.longitude_reversed(), reversed);
        // The outer equator at v = 0 lies on the reference direction.
        assert!(at(&t, 0.0, 0.0).distance_to(o + reference * 1.5) < 1e-12);
        let side = if reversed {
            reference.cross(axis)
        } else {
            axis.cross(reference)
        };
        assert!(at(&t, 0.0, FRAC_PI_2).distance_to(o + side * 1.5) < 1e-12);
        // The top of the tube lies along the axis.
        assert!(at(&t, FRAC_PI_2, 0.0).distance_to(o + reference * 1.1 + axis * 0.4) < 1e-12);
        for (u, v) in [(0.3, -2.0), (-1.1, 0.4), (2.5, 3.0)] {
            let back = t.parameter_at_point(at(&t, u, v)).unwrap();
            assert!(
                (back.x - u).abs() < 1e-12 && (back.y - v).abs() < 1e-12,
                "{back:?}"
            );
        }
    }
    internal(Torus::with_reference(o, axis, 1.1, 0.4, axis, false).unwrap_err());
    internal(Torus::with_reference(o, Vector3::ZERO, 1.1, 0.4, reference, false).unwrap_err());
}

/// Setting a cylinder's or cone's reference direction moves its parameters, not its
/// points: `v = 0` lands on the reference (made perpendicular to the axis), `v` runs
/// towards `axis × reference`, and every point keeps its distance from the axis.
#[test]
fn cylinder_and_cone_reference_direction() {
    let o = p3(1.0, 2.0, -1.0);
    let axis = v3(0.0, 0.6, 0.8);
    let reference = v3(1.0, 0.0, 0.0);
    let mut cyl = Cylinder::create(o, axis, 1.5).unwrap();
    let mut cone = Cone::create(o, axis, 1.5, 0.3).unwrap();
    let before = (cyl, cone);
    cyl.set_reference_direction(reference + axis * 0.4).unwrap();
    cone.set_reference_direction(reference + axis * 0.4)
        .unwrap();
    for (s, old) in [
        (
            &cyl as &dyn SurfaceEvaluator,
            &before.0 as &dyn SurfaceEvaluator,
        ),
        (&cone, &before.1),
    ] {
        let p = s.evaluate(p2(0.0, 0.0), 0).unwrap().point;
        assert!(p.distance_to(o + reference * 1.5) < 1e-12, "{p:?}");
        let q = s.evaluate(p2(0.0, FRAC_PI_2), 0).unwrap().point;
        assert!(
            q.distance_to(o + axis.cross(reference) * 1.5) < 1e-12,
            "{q:?}"
        );
        // The same surface: a point of the new parameters lies on the old surface.
        let r = s.evaluate(p2(0.7, 2.2), 0).unwrap().point;
        let back = old.parameter_at_point(r).unwrap();
        assert!(old.evaluate(back, 0).unwrap().point.distance_to(r) < 1e-12);
    }
    assert_eq!(cyl.reference_direction(), reference);
    internal(cyl.set_reference_direction(axis).unwrap_err());
    assert_eq!(cyl.reference_direction(), reference);
}
