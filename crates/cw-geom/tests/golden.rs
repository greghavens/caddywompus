//! Golden values for every curve and surface type through the public API: factory messages
//! and error codes, evaluator outputs, parameter ranges and dispatch through the enums.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use cw_geom::{
    Arc2D, Arc3D, Circle2D, Circle3D, Cone, Curve2D, Curve2DType, Curve3D, Curve3DType, Cylinder,
    Ellipse2D, Ellipse3D, EllipticalArc2D, EllipticalArc3D, EllipticalCone, EllipticalCylinder,
    ErrorCode, GeomError, InfiniteLine3D, Line2D, Line3D, Plane, Polyline2D, Polyline3D, Sphere,
    Surface, SurfaceIntersection, SurfaceType, Torus,
};
use cw_math::eval::{CurveEvaluator, EvalError, SurfaceEvaluator};
use cw_math::{Interval, Matrix4, Point2, Point3, Vector2, Vector3};

fn p2(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn v3(x: f64, y: f64, z: f64) -> Vector3 {
    Vector3::new(x, y, z)
}

fn bad(message: &'static str) -> GeomError {
    GeomError::InvalidArgument(message)
}

#[track_caller]
fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} != {b} (tol {tol})");
}

#[track_caller]
fn close3(a: Point3, b: Point3) {
    assert!(a.distance_to(b) < 1e-12, "{a:?} != {b:?}");
}

#[track_caller]
fn close2(a: Point2, b: Point2) {
    assert!(a.distance_to(b) < 1e-12, "{a:?} != {b:?}");
}

#[track_caller]
fn closev(a: Vector3, b: Vector3) {
    assert!((a - b).length() < 1e-12, "{a:?} != {b:?}");
}

// ----- circle cases -----

#[test]
fn circle_radius_is_stored_as_its_absolute_value() {
    // Both circle factories return a circle for radius 0 and for radius −1, with radius 0
    // and +1; radius assignments −1, 0, 2 in sequence give 1, 0, 2.
    let o2 = Point2::ORIGIN;
    let o3 = Point3::ORIGIN;
    assert_eq!(Circle2D::create_by_center(o2, 0.0).unwrap().radius(), 0.0);
    assert_eq!(Circle2D::create_by_center(o2, -1.0).unwrap().radius(), 1.0);
    assert_eq!(
        Circle3D::create_by_center(o3, Vector3::Z, 0.0)
            .unwrap()
            .radius(),
        0.0
    );
    assert_eq!(
        Circle3D::create_by_center(o3, Vector3::Z, -1.0)
            .unwrap()
            .radius(),
        1.0
    );
    let mut c2 = Circle2D::create_by_center(o2, 2.0).unwrap();
    let mut c3 = Circle3D::create_by_center(o3, Vector3::Z, 2.0).unwrap();
    for (input, expected) in [(-1.0, 1.0), (0.0, 0.0), (2.0, 2.0)] {
        c2.set_radius(input).unwrap();
        c3.set_radius(input).unwrap();
        assert_eq!(c2.radius(), expected);
        assert_eq!(c3.radius(), expected);
    }
    // `set` follows the factory.
    c2.set(o2, -3.0).unwrap();
    assert_eq!(c2.get_data(), (o2, 3.0));
    c3.set(o3, Vector3::Z, -3.0).unwrap();
    assert_eq!(c3.radius(), 3.0);
    // The negative-radius circle is the circle of the absolute radius, with its parameter
    // origin turned by half a turn.
    let c = Circle2D::create_by_center(o2, -1.0).unwrap();
    assert!(c.point_at(0.0).unwrap().distance_to(p2(-1.0, 0.0)) < 1e-15);
    // A zero-radius circle evaluates to its centre and has zero length.
    let z = Circle3D::create_by_center(p3(1.0, 2.0, 3.0), Vector3::Z, 0.0).unwrap();
    close3(z.point_at(1.0).unwrap(), p3(1.0, 2.0, 3.0));
    assert_eq!(z.length_between(0.0, TAU).unwrap(), 0.0);
}

#[test]
fn collinear_three_point_circles_and_arcs() {
    // For both arc and circle three-point factories in 2D and 3D, the X triples
    // (0, 1, 2) and (0, 0, 1), other coordinates zero, give centre 0.5·X and radius 0.5.
    for xs in [[0.0, 1.0, 2.0], [0.0, 0.0, 1.0]] {
        let [a, b, c] = xs.map(|x| p2(x, 0.0));
        let circle = Circle2D::create_by_three_points(a, b, c).unwrap();
        assert!(circle.center().distance_to(p2(0.5, 0.0)) < 1e-15, "{xs:?}");
        assert_eq!(circle.radius(), 0.5);
        let arc = Arc2D::create_by_three_points(a, b, c).unwrap();
        assert!(arc.center().distance_to(p2(0.5, 0.0)) < 1e-15, "{xs:?}");
        assert_eq!(arc.radius(), 0.5);

        let [a, b, c] = xs.map(|x| p3(x, 0.0, 0.0));
        let circle = Circle3D::create_by_three_points(a, b, c).unwrap();
        close3(circle.center(), p3(0.5, 0.0, 0.0));
        assert_eq!(circle.radius(), 0.5);
        let arc = Arc3D::create_by_three_points(a, b, c).unwrap();
        close3(arc.center(), p3(0.5, 0.0, 0.0));
        assert_eq!(arc.radius(), 0.5);
    }
}

#[test]
fn circle_radius_is_never_rejected() {
    // Settled: no circle factory, `set` or radius setter rejects a radius. The absolute value
    // is stored (NaN stays NaN, −∞ reads +∞). A negative radius turns the parameter origin by
    // half a turn in the `Circle2D` factory, `set` and setter and in the `Circle3D` setter; the
    // `Circle3D` factory and `set` keep it.
    let o2 = Point2::ORIGIN;
    let o3 = Point3::ORIGIN;
    assert!(
        Circle2D::create_by_center(o2, f64::NAN)
            .unwrap()
            .radius()
            .is_nan()
    );
    assert_eq!(
        Circle2D::create_by_center(o2, f64::NEG_INFINITY)
            .unwrap()
            .radius(),
        f64::INFINITY
    );
    let c3 = Circle3D::create_by_center(o3, Vector3::Z, f64::NAN).unwrap();
    assert!(c3.radius().is_nan());
    let c3 = Circle3D::create_by_center(o3, Vector3::Z, f64::NEG_INFINITY).unwrap();
    assert_eq!(c3.radius(), f64::INFINITY);
    let mut c2 = Circle2D::create_by_center(o2, 1.0).unwrap();
    c2.set_radius(f64::NAN).unwrap();
    assert!(c2.radius().is_nan());
    c2.set_radius(f64::INFINITY).unwrap();
    assert_eq!(c2.radius(), f64::INFINITY);
    // Parameter origin: the 2D setter flips it on every negative value.
    let mut c2 = Circle2D::create_by_center(o2, 1.0).unwrap();
    c2.set_radius(-2.0).unwrap();
    close2(c2.point_at(0.0).unwrap(), p2(-2.0, 0.0));
    c2.set_radius(-2.0).unwrap();
    close2(c2.point_at(0.0).unwrap(), p2(2.0, 0.0));
    c2.set(o2, -1.0).unwrap();
    close2(c2.point_at(0.0).unwrap(), p2(-1.0, 0.0));
    // The 3D factory and `set` keep the origin; the 3D setter flips it.
    let mut c3 = Circle3D::create_by_center(o3, Vector3::Z, -1.0).unwrap();
    let start = c3.point_at(0.0).unwrap();
    c3.set(o3, Vector3::Z, -1.0).unwrap();
    close3(c3.point_at(0.0).unwrap(), start);
    c3.set_radius(-1.0).unwrap();
    close3(c3.point_at(0.0).unwrap(), p3(-start.x, -start.y, -start.z));
    c3.set_radius(f64::NAN).unwrap();
    assert!(c3.radius().is_nan());
}

#[test]
fn degenerate_three_point_rule() {
    // Settled: only the first point is compared with the others. Distinct collinear points
    // give radius 0.5 from the first point towards the third whatever the spacing; when one
    // point coincides with the first, the other one ends the diameter; three coincident points
    // give radius 0 at the first point.
    let x2 = |x: f64| p2(x, 0.0);
    for (xs, centre, radius) in [
        ([0.0, 0.0, 3.0], 1.5, 1.5),
        ([0.0, 1.0, 3.0], 0.5, 0.5),
        ([0.0, -1.0, 2.0], 0.5, 0.5),
        ([0.0, 2.0, 2.0], 0.5, 0.5),
        ([0.0, 3.0, 0.0], 1.5, 1.5),
        ([0.0, 0.0, 0.0], 0.0, 0.0),
    ] {
        let [a, b, c] = xs.map(x2);
        let circle = Circle2D::create_by_three_points(a, b, c).unwrap();
        close2(circle.center(), x2(centre));
        assert_eq!(circle.radius(), radius, "{xs:?}");
        let arc = Arc2D::create_by_three_points(a, b, c).unwrap();
        close2(arc.center(), x2(centre));
        assert_eq!(arc.radius(), radius, "{xs:?}");
        let [a, b, c] = xs.map(|x| p3(x, 0.0, 0.0));
        let circle = Circle3D::create_by_three_points(a, b, c).unwrap();
        close3(circle.center(), p3(centre, 0.0, 0.0));
        assert_eq!(circle.radius(), radius, "{xs:?}");
        let arc = Arc3D::create_by_three_points(a, b, c).unwrap();
        close3(arc.center(), p3(centre, 0.0, 0.0));
        assert_eq!(arc.radius(), radius, "{xs:?}");
    }
    // Frames for planar input: reference along the diameter, normal −Z, angles 0 to π; the 2D
    // arc is clockwise and ends at the first point.
    let arc =
        Arc3D::create_by_three_points(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0))
            .unwrap();
    assert_eq!(arc.reference_vector(), Vector3::X);
    assert_eq!(arc.normal(), -Vector3::Z);
    assert_eq!((arc.start_angle(), arc.end_angle()), (0.0, PI));
    close3(arc.end_point(), p3(0.0, 0.0, 0.0));
    let circle =
        Circle3D::create_by_three_points(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0))
            .unwrap();
    assert_eq!(circle.normal(), -Vector3::Z);
    let arc = Arc2D::create_by_three_points(p2(0.0, 0.0), p2(1.0, 0.0), p2(2.0, 0.0)).unwrap();
    assert!(arc.is_clockwise());
    assert_eq!((arc.start_angle(), arc.end_angle()), (0.0, PI));
    close2(arc.start_point(), p2(1.0, 0.0));
    close2(arc.end_point(), p2(0.0, 0.0));
    // Three coincident points: counter-clockwise 2D arc, 3D normal +Z and reference +X.
    let arc = Arc2D::create_by_three_points(p2(1.0, 1.0), p2(1.0, 1.0), p2(1.0, 1.0)).unwrap();
    assert!(!arc.is_clockwise());
    let arc =
        Arc3D::create_by_three_points(p3(1.0, 1.0, 1.0), p3(1.0, 1.0, 1.0), p3(1.0, 1.0, 1.0))
            .unwrap();
    assert_eq!(
        (arc.normal(), arc.reference_vector()),
        (Vector3::Z, Vector3::X)
    );
    // Collinear points off the XY plane: the normal is the unit (M·n)M − n with n the unit
    // perpendicular of the diameter direction M.
    let arc =
        Arc3D::create_by_three_points(p3(0.0, 0.0, 0.0), p3(0.0, 0.0, 1.0), p3(0.0, 0.0, 2.0))
            .unwrap();
    assert_eq!(arc.reference_vector(), Vector3::Z);
    assert!(arc.normal().dot(Vector3::Z).abs() < 1e-15);
    assert!((arc.normal().length() - 1.0).abs() < 1e-15);
}

// ----- factory messages and codes -----

#[test]
fn curve_factory_messages() {
    let o2 = Point2::ORIGIN;
    let o3 = Point3::ORIGIN;
    // The factories check nothing: non-finite points, zero axes and any radii are stored.
    Ellipse2D::create(p2(f64::NAN, 0.0), Vector2::X, 2.0, 1.0).unwrap();
    Ellipse2D::create(o2, Vector2::ZERO, 2.0, 1.0).unwrap();
    Ellipse2D::create(o2, Vector2::X, -2.0, 1.0).unwrap();
    Ellipse2D::create(o2, Vector2::X, 2.0, 0.0).unwrap();
    Ellipse3D::create(o3, Vector3::ZERO, Vector3::X, 2.0, 1.0).unwrap();
    InfiniteLine3D::create(o3, Vector3::ZERO).unwrap();
    Arc2D::create_by_center(p2(f64::NAN, 0.0), 1.0, 0.0, 1.0, false).unwrap();
    Arc3D::create_by_center(o3, Vector3::Z, v3(1.0, 0.0, 1.0), 1.0, 0.0, 1.0).unwrap();
    // `set` checks the radii: a negative or NaN major radius, then a negative or NaN minor radius.
    let mut e = Ellipse2D::create(o2, Vector2::X, 2.0, 1.0).unwrap();
    assert_eq!(
        e.set(o2, Vector2::X, -2.0, 1.0).unwrap_err(),
        bad("argument majorRadius is invalid")
    );
    assert_eq!(
        e.set(o2, Vector2::X, 2.0, f64::NAN).unwrap_err(),
        bad("argument minorRadius is invalid")
    );
    assert_eq!(
        e.set(o2, Vector2::X, f64::NAN, 1.0).unwrap_err(),
        bad("argument majorRadius is invalid")
    );
    // Three points with a NaN coordinate are not rejected: they take the degenerate-triple
    // rule and give a zero-radius arc or circle.
    let nan2 = p2(f64::NAN, 0.0);
    let nan3 = p3(f64::NAN, 0.0, 0.0);
    Arc2D::create_by_three_points(nan2, o2, o2).unwrap();
    Arc2D::create_by_three_points(nan2, p2(1.0, 0.0), p2(0.0, 1.0)).unwrap();
    Arc3D::create_by_three_points(nan3, p3(1.0, 0.0, 0.0), p3(0.0, 1.0, 0.0)).unwrap();
    let mut a = Arc3D::create_by_center(o3, Vector3::Z, Vector3::X, 1.0, 0.0, 1.0).unwrap();
    // Neither axis is checked.
    a.set_axes(Vector3::ZERO, Vector3::X).unwrap();
    a.set_axes(Vector3::X, Vector3::X).unwrap();
    a.set_axes(Vector3::X, Vector3::Y).unwrap();
    close3(a.start_point(), p3(0.0, 1.0, 0.0));
    Circle3D::create_by_three_points(nan3, p3(1.0, 0.0, 0.0), p3(0.0, 1.0, 0.0)).unwrap();
    Circle2D::create_by_three_points(nan2, p2(1.0, 0.0), p2(0.0, 1.0)).unwrap();
    assert_eq!(bad("x").code(), ErrorCode::BadApiCallError);
}

#[test]
fn surface_factory_messages() {
    let o = Point3::ORIGIN;
    let z = Vector3::Z;
    let x = Vector3::X;
    assert_eq!(
        Plane::create(o, Vector3::ZERO).unwrap_err(),
        GeomError::ZeroLengthVector
    );
    assert_eq!(
        Plane::create_using_directions(o, x, Vector3::ZERO).unwrap_err(),
        GeomError::ZeroLengthVector
    );
    assert_eq!(
        Plane::create_using_directions(o, x, v3(1.0, 1.0, 0.0)).unwrap_err(),
        GeomError::VectorsNotPerpendicular
    );
    assert_eq!(
        GeomError::VectorsNotPerpendicular.code(),
        ErrorCode::BadApiCallError
    );
    // Origins and axes are never checked; the factories reject only negative (and, where
    // noted, NaN or zero) radii, with an internal-validation error.
    let internal = |e: GeomError| assert_eq!(e.code(), ErrorCode::InternalValidationError);
    Cylinder::create(p3(f64::NAN, 0.0, 0.0), z, 1.0).unwrap();
    Cylinder::create(o, Vector3::ZERO, 1.0).unwrap();
    internal(Cylinder::create(o, z, -1.0).unwrap_err());
    internal(Cylinder::create(o, z, f64::NAN).unwrap_err());
    Torus::create(o, Vector3::ZERO, 3.0, 1.0).unwrap();
    internal(Torus::create(o, z, 3.0, 0.0).unwrap_err());
    internal(Torus::create(o, z, 0.0, 1.0).unwrap_err());
    EllipticalCylinder::create(o, z, Vector3::ZERO, 2.0, 1.0).unwrap();
    internal(EllipticalCylinder::create(o, z, x, -2.0, 1.0).unwrap_err());
    EllipticalCone::create(o, z, Vector3::ZERO, 2.0, 1.0, 0.3).unwrap();
    internal(EllipticalCone::create(o, z, x, -2.0, 1.0, 0.3).unwrap_err());
    Sphere::create(o, 0.0).unwrap();
    internal(Sphere::create(o, -1.0).unwrap_err());
    // `set` names the radius argument instead.
    let mut s = Sphere::create(o, 1.0).unwrap();
    assert_eq!(
        s.set(o, -1.0).unwrap_err(),
        bad("argument radius is invalid")
    );
}

// ----- curves -----

#[test]
fn line_parameterisation() {
    let l = Line3D::create(p3(1.0, 2.0, 3.0), p3(4.0, 6.0, 3.0)).unwrap();
    assert_eq!(l.parameter_extents(), Some((0.0, 1.0)));
    assert_eq!(l.point_at(0.25).unwrap(), p3(1.75, 3.0, 3.0));
    assert_eq!(l.first_derivative(0.7).unwrap(), v3(3.0, 4.0, 0.0));
    assert_eq!(l.second_derivative(0.7).unwrap(), Vector3::ZERO);
    // The tangent is the first derivative as evaluated, not normalised.
    assert_eq!(l.tangent(0.7).unwrap(), v3(3.0, 4.0, 0.0));
    assert_eq!(l.length_between(0.0, 1.0).unwrap(), 5.0);
    assert_eq!(l.curve_type(), Curve3DType::Line3D);
    let i = InfiniteLine3D::create(p3(0.0, 0.0, 1.0), v3(0.0, 2.0, 0.0)).unwrap();
    assert_eq!(i.parameter_extents(), None);
    assert_eq!(i.end_points().unwrap(), (None, None));
    assert_eq!(i.point_at(-3.0).unwrap(), p3(0.0, -6.0, 1.0));
    assert_eq!(i.parameter_at_point(p3(5.0, 3.0, 9.0)).unwrap(), 1.5);
    assert_eq!(i.direction(), Vector3::Y);
    assert_eq!(i.get_data(), (p3(0.0, 0.0, 1.0), Vector3::Y));
}

#[test]
fn circle_and_arc_values() {
    let c = Circle2D::create_by_center(p2(1.0, 1.0), 2.0).unwrap();
    assert_eq!(c.parameter_extents(), Some((0.0, TAU)));
    assert!(c.is_closed() && c.is_periodic());
    let q = c.point_at(FRAC_PI_2).unwrap();
    assert!(q.distance_to(p2(1.0, 3.0)) < 1e-15);
    let (dir, k) = c.curvature(0.3).unwrap();
    close(k, 0.5, 1e-15);
    let toward = (c.center() - c.point_at(0.3).unwrap()).normalized();
    assert!((dir - toward).length() < 1e-14);
    close(c.length_between(0.0, TAU).unwrap(), 4.0 * PI, 1e-12);

    let a = Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 0.0, FRAC_PI_2)
        .unwrap();
    assert_eq!(a.parameter_extents(), Some((0.0, FRAC_PI_2)));
    close3(a.end_point(), p3(0.0, 2.0, 0.0));
    let d = a.evaluate(FRAC_PI_4, 3).unwrap();
    let h = 2.0_f64.sqrt();
    closev(d.d1, v3(-h, h, 0.0));
    closev(d.d2, v3(-h, -h, 0.0));
    closev(d.d3, v3(h, -h, 0.0));
    close(a.length_between(0.0, FRAC_PI_2).unwrap(), PI, 1e-12);
    close(
        a.parameter_at_length(0.0, PI / 2.0).unwrap(),
        FRAC_PI_4,
        1e-12,
    );
    assert!(a.point_at(2.0).is_err());
    close(
        a.parameter_at_point(p3(-5.0, -0.1, 0.0)).unwrap(),
        FRAC_PI_2,
        1e-15,
    );

    let c3 = Circle3D::create_by_center(p3(0.0, 0.0, 1.0), v3(0.0, 0.0, 5.0), 1.0).unwrap();
    assert_eq!(c3.normal(), Vector3::Z);
    assert_eq!(c3.get_data(), (p3(0.0, 0.0, 1.0), Vector3::Z, 1.0));
}

#[test]
fn ellipse_values() {
    let e = Ellipse2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0).unwrap();
    assert_eq!(e.point_at(0.0).unwrap(), p2(2.0, 0.0));
    let (_, k0) = e.curvature(0.0).unwrap();
    let (_, k1) = e.curvature(FRAC_PI_2).unwrap();
    close(k0, 2.0, 1e-14);
    close(k1, 0.25, 1e-14);
    close(
        e.length_between(0.0, TAU).unwrap(),
        9.688_448_220_547_675,
        1e-9,
    );

    let e3 = Ellipse3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 1.0).unwrap();
    close3(e3.point_at(0.0).unwrap(), p3(0.0, 2.0, 0.0));
    // Minor axis = normal × major = X × Y = Z.
    close3(e3.point_at(FRAC_PI_2).unwrap(), p3(0.0, 0.0, 1.0));

    let a =
        EllipticalArc3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, 0.0, PI).unwrap();
    assert_eq!(a.parameter_extents(), Some((0.0, PI)));
    close3(a.point_at(PI).unwrap(), p3(-2.0, 0.0, 0.0));
    close(
        a.parameter_at_point(p3(0.0, 5.0, 0.0)).unwrap(),
        FRAC_PI_2,
        1e-12,
    );

    let a2 = EllipticalArc2D::create(p2(1.0, 0.0), Vector2::Y, 2.0, 1.0, 0.0, FRAC_PI_2).unwrap();
    assert!(!a2.is_clockwise() && !a2.is_circular());
    assert!(a2.start_point().distance_to(p2(1.0, 2.0)) < 1e-15);
    // Minor axis = major rotated +90° = (−1, 0).
    assert!(a2.end_point().distance_to(p2(0.0, 0.0)) < 1e-15);
}

#[test]
fn curve_enums_dispatch() {
    let curves: [Curve3D; 6] = [
        Line3D::create(Point3::ORIGIN, p3(1.0, 0.0, 0.0))
            .unwrap()
            .into(),
        InfiniteLine3D::create(Point3::ORIGIN, Vector3::X)
            .unwrap()
            .into(),
        Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 0.0, 1.0)
            .unwrap()
            .into(),
        Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0)
            .unwrap()
            .into(),
        Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0)
            .unwrap()
            .into(),
        EllipticalArc3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, 0.0, 1.0)
            .unwrap()
            .into(),
    ];
    let types = [
        Curve3DType::Line3D,
        Curve3DType::InfiniteLine3D,
        Curve3DType::Arc3D,
        Curve3DType::Circle3D,
        Curve3DType::Ellipse3D,
        Curve3DType::EllipticalArc3D,
    ];
    let move_x = Matrix4::from_translation(Vector3::X);
    for (mut c, t) in curves.into_iter().zip(types) {
        assert_eq!(c.curve_type(), t);
        let before = c.point_at(0.0).unwrap();
        c.transform_by(&move_x).unwrap();
        close3(c.point_at(0.0).unwrap(), before + Vector3::X);
    }
    let c2: Curve2D = Line2D::create(Point2::ORIGIN, p2(0.0, 2.0)).unwrap().into();
    assert_eq!(c2.curve_type(), Curve2DType::Line2D);
    assert_eq!(c2.point_at(0.5).unwrap(), p2(0.0, 1.0));
}

#[test]
fn batch_evaluation() {
    let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    let ts = [0.0, FRAC_PI_2, PI];
    let mut pts = [Point3::ORIGIN; 3];
    c.points_at(&ts, &mut pts).unwrap();
    close3(pts[2], p3(-1.0, 0.0, 0.0));
    let mut short = [Point3::ORIGIN; 2];
    assert!(matches!(
        c.points_at(&ts, &mut short),
        Err(EvalError::LengthMismatch { .. })
    ));
    // The batch methods agree exactly with single evaluation, and an arc rejects the whole
    // batch for a parameter outside its range.
    let e = Ellipse3D::create(
        p3(1.0, 2.0, 3.0),
        v3(1.0, 1.0, 1.0),
        v3(1.0, -1.0, 0.0),
        3.0,
        2.0,
    )
    .unwrap();
    let ts = [-7.0, 0.0, 0.3, 2.0, 9.5];
    let (mut pts, mut d1s) = ([Point3::ORIGIN; 5], [Vector3::ZERO; 5]);
    e.points_at(&ts, &mut pts).unwrap();
    e.first_derivatives(&ts, &mut d1s).unwrap();
    for ((&t, p), d1) in ts.iter().zip(pts).zip(d1s) {
        assert_eq!(p, e.point_at(t).unwrap());
        assert_eq!(d1, e.first_derivative(t).unwrap());
    }
    let a = Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 0.0, PI).unwrap();
    let mut pts2 = [Point3::ORIGIN; 2];
    a.points_at(&[0.5, 1.0], &mut pts2).unwrap();
    assert_eq!(pts2[0], a.point_at(0.5).unwrap());
    assert!(a.points_at(&[0.5, 4.0], &mut pts2).is_err());
    assert!(
        a.first_derivatives(&[4.0, 0.5], &mut [Vector3::ZERO; 2])
            .is_err()
    );
    let mut strokes = Vec::new();
    c.strokes(0.0, TAU, 0.01, &mut strokes).unwrap();
    assert!(strokes.len() > 8);
    close3(strokes[0], p3(1.0, 0.0, 0.0));
    close3(*strokes.last().unwrap(), p3(1.0, 0.0, 0.0));
    assert!(c.strokes(0.0, TAU, 0.0, &mut strokes).is_err());
}

// ----- surfaces -----

#[test]
fn plane_rules() {
    // cw-geom computes U as the unit cross of the least-parallel world axis with the (unit)
    // normal and V = N × U. The table below lists the returned directions for all six
    // axis normals, plus the tilted normal below. This test checks the plane's own outputs;
    // the surface side of the reference-direction comparison is `surface_seams` (three
    // axis-aligned seams), and no test pins the oblique comparison.
    let cases = [
        (v3(0.0, 0.0, 1.0), Vector3::X, Vector3::Y),
        (v3(0.0, 0.0, -1.0), v3(-1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0)),
        (v3(1.0, 0.0, 0.0), Vector3::Y, Vector3::Z),
        (v3(-1.0, 0.0, 0.0), v3(0.0, -1.0, 0.0), Vector3::Z),
        (v3(0.0, 1.0, 0.0), v3(-1.0, 0.0, 0.0), Vector3::Z),
        (v3(0.0, -1.0, 0.0), Vector3::X, Vector3::Z),
    ];
    for (n, u, v) in cases {
        let p = Plane::create(Point3::ORIGIN, n).unwrap();
        closev(p.u_direction(), u);
        closev(p.v_direction(), v);
    }
    let p = Plane::create(Point3::ORIGIN, v3(0.01, 0.0, 1.0)).unwrap();
    closev(p.u_direction(), v3(1.0, 0.0, -0.01).normalized());
    // The normal setter discards the old U.
    let mut q = Plane::create_using_directions(p3(1.0, 1.0, 1.0), Vector3::Y, Vector3::Z).unwrap();
    closev(q.normal(), Vector3::X);
    q.set_normal(Vector3::Z).unwrap();
    closev(q.u_direction(), Vector3::X);
    assert_eq!(q.origin(), p3(1.0, 1.0, 1.0));
    q.set_normal(Vector3::ZERO).unwrap();
    assert_eq!(
        (q.normal(), q.u_direction(), q.v_direction()),
        (Vector3::ZERO, Vector3::ZERO, Vector3::ZERO)
    );
    let xy = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    let up = Line3D::create(p3(5.0, 5.0, 0.0), p3(5.0, 5.0, 3.0)).unwrap();
    let flat = Line3D::create(p3(0.0, 0.0, 2.0), p3(1.0, 1.0, 2.0)).unwrap();
    assert!(xy.is_perpendicular_to_line(&up) && !xy.is_parallel_to_line(&up));
    assert!(xy.is_parallel_to_line(&flat) && !xy.is_perpendicular_to_line(&flat));
    let xy2 = Plane::create(p3(3.0, 4.0, 0.0), -Vector3::Z).unwrap();
    assert!(xy.is_coplanar_to(&xy2) && xy.is_parallel_to_plane(&xy2));
    let yz = Plane::create(Point3::ORIGIN, Vector3::X).unwrap();
    assert!(xy.is_perpendicular_to_plane(&yz) && !xy.is_coplanar_to(&yz));
    assert_eq!(
        xy.intersect_with_line(&up.as_infinite_line()),
        Some(p3(5.0, 5.0, 0.0))
    );
    assert_eq!(xy.intersect_with_line(&flat.as_infinite_line()), None);
    // Two parallel planes: the surface intersection fails with the null-item error.
    let err = xy
        .intersect_with_surface(&Surface::Plane(
            Plane::create(p3(0.0, 0.0, 1.0), Vector3::Z).unwrap(),
        ))
        .unwrap_err();
    assert_eq!(err, GeomError::NullCollectionItem);
    assert_eq!(err.code(), ErrorCode::BadApiCallError);
    assert_eq!(xy.surface_type(), SurfaceType::Plane);
    assert!(xy.param_anomaly().unbounded_u && xy.param_anomaly().unbounded_v);
    let r = xy.parametric_range();
    assert_eq!((r.min, r.max), (Point2::ORIGIN, Point2::ORIGIN));
}

#[test]
fn surface_ranges_and_anomalies() {
    let o = Point3::ORIGIN;
    let surfaces: [(Surface, SurfaceType); 7] = [
        (
            Plane::create(o, Vector3::Z).unwrap().into(),
            SurfaceType::Plane,
        ),
        (
            Cylinder::create(o, Vector3::Z, 1.0).unwrap().into(),
            SurfaceType::Cylinder,
        ),
        (
            Cone::create(o, Vector3::Z, 1.0, 0.5).unwrap().into(),
            SurfaceType::Cone,
        ),
        (Sphere::create(o, 1.0).unwrap().into(), SurfaceType::Sphere),
        (
            Torus::create(o, Vector3::Z, 3.0, 1.0).unwrap().into(),
            SurfaceType::Torus,
        ),
        (
            EllipticalCylinder::create(o, Vector3::Z, Vector3::X, 2.0, 1.0)
                .unwrap()
                .into(),
            SurfaceType::EllipticalCylinder,
        ),
        (
            EllipticalCone::create(o, Vector3::Z, Vector3::X, 2.0, 1.0, 0.5)
                .unwrap()
                .into(),
            SurfaceType::EllipticalCone,
        ),
    ];
    for (s, t) in &surfaces {
        assert_eq!(s.surface_type(), *t);
        assert_eq!(s.area(), Err(EvalError::NotSupported));
        let a = s.param_anomaly();
        // The angle is `v`, periodic over [−π, π] with its seam at ±π; the torus tube
        // angle `u` is periodic the same way.
        if *t != SurfaceType::Plane {
            let pv = a.periodicity_v.unwrap();
            assert_eq!((pv.period, pv.start), (TAU, -PI));
        }
        assert_eq!(a.periodicity_u.is_some(), *t == SurfaceType::Torus);
        // `isClosedInV` is true for everything but the plane, `isClosedInU` only for the
        // torus.
        let closed_u = *t == SurfaceType::Torus;
        let closed_v = *t != SurfaceType::Plane;
        assert_eq!(s.is_closed_in_u(), closed_u);
        assert_eq!(s.is_closed_in_v(), closed_v);
    }
    // Closedness compares the surface points at the two ends of a bounded range: the
    // latitude range of a zero-radius sphere closes because its poles meet.
    let point_sphere = Sphere::create(o, 0.0).unwrap();
    assert!(point_sphere.is_closed_in_u() && point_sphere.is_closed_in_v());
    // The plane, unbounded and non-periodic both ways, has no range.
    assert!(surfaces[0].0.reported_parametric_range().is_none());
    // Sphere: latitude u, longitude v.
    let r = surfaces[3].0.reported_parametric_range().unwrap();
    assert_eq!((r.min, r.max), (p2(-FRAC_PI_2, -PI), p2(FRAC_PI_2, PI)));
    // Cylinder: the unbounded axial direction reads [0, 0].
    let cyl = &surfaces[1].0;
    let r = cyl.reported_parametric_range().unwrap();
    assert_eq!((r.min, r.max), (p2(0.0, -PI), p2(0.0, PI)));
    assert!(cyl.is_parameter_on_face(p2(1e9, 1.0)));
    assert!(!cyl.is_parameter_on_face(p2(0.0, 7.0)));
    // Cone: bounded at the apex, u = −1/sin h, and open on the wide side.
    let r = surfaces[2].0.reported_parametric_range().unwrap();
    close(r.min.x, -1.0 / 0.5_f64.sin(), 1e-15);
    assert_eq!(r.max.x, f64::MAX);
    let a = surfaces[2].0.param_anomaly();
    assert!(a.unbounded_u && !a.unbounded_v);
    // An elliptical cone without extents runs over u = ±1/sin h.
    let r = surfaces[6].0.reported_parametric_range().unwrap();
    close(r.min.x, -1.0 / 0.5_f64.sin(), 1e-15);
    close(r.max.x, 1.0 / 0.5_f64.sin(), 1e-15);
}

#[test]
fn surface_derivatives() {
    // u runs along the axis in units of the radius, v is the angle from +X.
    let c = Cylinder::create(p3(0.0, 0.0, 1.0), Vector3::Z, 2.0).unwrap();
    let (du, dv) = c.first_derivative(p2(0.0, FRAC_PI_2)).unwrap();
    closev(du, v3(0.0, 0.0, 2.0));
    closev(dv, v3(-2.0, 0.0, 0.0));
    let (duu, duv, dvv) = c.second_derivative(p2(0.0, 0.0)).unwrap();
    closev(duu, Vector3::ZERO);
    closev(duv, Vector3::ZERO);
    closev(dvv, v3(-2.0, 0.0, 0.0));
    // The geometry curvature formula reports the +1e12 sentinel on a cylinder.
    let k = c.curvature(p2(4.0, 0.3)).unwrap();
    assert_eq!((k.max_curvature, k.min_curvature), (1e12, 1e12));
    close3(c.point_at(p2(-1.0, 0.0)).unwrap(), p3(2.0, 0.0, -1.0));
    let uv = c.parameter_at_point(p3(0.0, -7.0, 3.0)).unwrap();
    close(uv.x, 1.0, 1e-15);
    close(uv.y, -FRAC_PI_2, 1e-15);
    closev(c.normal_at_point(p3(0.0, 5.0, 9.0)).unwrap(), Vector3::Y);

    // Torus: u around the tube, v around the axis from the reference (−1, 0, 0).
    let t = Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap();
    let (duuu, dvvv) = t.third_derivative(p2(0.0, 0.0)).unwrap();
    closev(duuu, v3(0.0, 0.0, -1.0));
    closev(dvvv, v3(0.0, 4.0, 0.0));

    let e = EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0).unwrap();
    let uv = e.parameter_at_point(p3(0.0, 3.0, 1.0)).unwrap();
    close(uv.y, FRAC_PI_2, 1e-12);
    close(uv.x, 0.5, 1e-12);
    close(e.distance_to(p3(0.0, 3.0, 1.0)), 2.0, 1e-12);
}

#[test]
fn surface_setters() {
    let mut c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap();
    // The half-angle setter keeps the normal orientation: −π/4 is stored with both cosine
    // and sine negated, so it reads back π/4 and the cone narrows towards +axis.
    c.set_half_angle(-FRAC_PI_4).unwrap();
    close(c.half_angle(), FRAC_PI_4, 1e-15);
    close(c.u_range().start, -2.0_f64.sqrt(), 1e-15);
    assert_eq!(c.u_range().end, f64::INFINITY);
    close3(c.apex(), p3(0.0, 0.0, 1.0));
    c.set_radius(2.0).unwrap();
    let (o, axis, r, h) = c.get_data();
    assert_eq!((o, axis, r), (Point3::ORIGIN, Vector3::Z, 2.0));
    close(h, FRAC_PI_4, 1e-15);
    let mut e =
        EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, 0.5).unwrap();
    e.set_axes(Vector3::X, Vector3::Y).unwrap();
    assert_eq!(e.get_axes(), (Vector3::X, Vector3::Y));
    // The axes are not checked.
    e.set_axes(Vector3::X, Vector3::X).unwrap();
    // A torus about X takes the reference X × Y = Z.
    let mut t = Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap();
    t.set_axis(Vector3::X).unwrap();
    close3(t.point_at(p2(0.0, 0.0)).unwrap(), p3(0.0, 0.0, 4.0));
    let mut s = Sphere::create(Point3::ORIGIN, 1.0).unwrap();
    s.set_origin(p3(1.0, 0.0, 0.0)).unwrap();
    close(s.distance_to(Point3::ORIGIN), 0.0, 1e-15);
}

// ----- intersections -----

#[test]
fn line_surface_intersections() {
    let ray = Line3D::create(p3(-10.0, 0.0, 0.5), p3(10.0, 0.0, 0.5)).unwrap();
    let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
    let h = ray.intersect_with_surface(&t).unwrap();
    assert_eq!(h.len(), 4);
    let x = 0.75_f64.sqrt();
    let expect = [-3.0 - x, -3.0 + x, 3.0 - x, 3.0 + x];
    for (q, e) in h.iter().zip(expect) {
        close3(*q, p3(e, 0.0, 0.5));
    }
    let ec = Surface::EllipticalCylinder(
        EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0).unwrap(),
    );
    let h = ray.intersect_with_surface(&ec).unwrap();
    assert_eq!(h.len(), 2);
    close3(h[0], p3(-2.0, 0.0, 0.5));
    let short = Line3D::create(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)).unwrap();
    assert!(short.intersect_with_surface(&ec).unwrap().is_empty());
    assert_eq!(
        short
            .as_infinite_line()
            .intersect_with_surface(&ec)
            .unwrap()
            .len(),
        2
    );
}

#[test]
fn plane_surface_sections() {
    let tilt = Plane::create(Point3::ORIGIN, v3(1.0, 0.0, 1.0)).unwrap();
    let cyl = Surface::Cylinder(Cylinder::create(Point3::ORIGIN, Vector3::Z, 1.0).unwrap());
    let h = tilt.intersect_with_surface(&cyl).unwrap();
    assert_eq!(h.len(), 1);
    match &h[0] {
        SurfaceIntersection::Curve(Curve3D::Ellipse(e)) => {
            close(e.major_radius(), 2.0_f64.sqrt(), 1e-12);
            close(e.minor_radius(), 1.0, 1e-12);
        }
        other => panic!("unexpected {other:?}"),
    }
    let s = Surface::Sphere(Sphere::create(Point3::ORIGIN, 1.0).unwrap());
    let touch = Plane::create(p3(0.0, 0.0, 1.0), Vector3::Z).unwrap();
    // A point contact is never returned.
    assert!(touch.intersect_with_surface(&s).unwrap().is_empty());
    let side = Plane::create(p3(1.0, 0.0, 0.0), Vector3::X).unwrap();
    let h = side.intersect_with_surface(&cyl).unwrap();
    assert_eq!(h.len(), 1);
    assert!(matches!(
        h[0],
        SurfaceIntersection::Curve(Curve3D::InfiniteLine(_))
    ));
    // Steeper than the generators: one hyperbola branch as a rational quadratic NURBS curve,
    // capped far beyond the vertex; the sampled points lie on the plane and the cone.
    let steep = Plane::create(p3(0.0, 0.0, 0.0), v3(1.0, 0.0, 0.2)).unwrap();
    let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
    let h = steep.intersect_with_surface(&cone).unwrap();
    assert_eq!(h.len(), 1);
    match &h[0] {
        SurfaceIntersection::Curve(Curve3D::Nurbs(c)) => {
            assert_eq!(c.degree(), 2);
            assert_eq!(c.control_point_count(), 3);
            assert!(c.is_rational());
            let w = c.weights().unwrap()[1];
            assert!(w > 1.0, "hyperbola weight {w}");
            for i in 0..=4 {
                let q = c.point_at(0.25 * i as f64).unwrap();
                assert!(cone.distance_to(q) < 1e-7, "{}", cone.distance_to(q));
                assert!(steep.distance_to(q) < 1e-9);
            }
        }
        other => panic!("unexpected {other:?}"),
    }
}

/// `asNurbsCurve` of every bounded curve type lies on the curve, keeps its ends, direction
/// and parameter extents.
#[test]
fn as_nurbs_curve_matches_the_curve() {
    use cw_geom::{Curve2D, Curve3DType};
    let curves3: Vec<Curve3D> = vec![
        Line3D::create(Point3::new(1.0, 2.0, 3.0), Point3::new(-1.0, 0.5, 2.0))
            .unwrap()
            .into(),
        Circle3D::create_by_center(Point3::new(1.0, 0.0, 0.0), Vector3::new(0.3, 0.2, 1.0), 2.0)
            .unwrap()
            .into(),
        Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.5, 0.3, 2.9)
            .unwrap()
            .into(),
        Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 3.0, 1.0)
            .unwrap()
            .into(),
        EllipticalArc3D::create(Point3::ORIGIN, Vector3::Y, Vector3::X, 3.0, 1.0, -1.0, 4.0)
            .unwrap()
            .into(),
    ];
    for c in &curves3 {
        let n = c.as_nurbs_curve().unwrap();
        let (r, rn) = (c.parameter_range(), n.parameter_range());
        // The line's NURBS form spans the segment length rather than the segment's own
        // `[0, 1]` (degree-1 knots `[0, 0, L, L]`); every other curve keeps its own
        // parameter range.
        let expected = match c {
            Curve3D::Line(l) => cw_math::Interval::new(0.0, l.length()),
            _ => r,
        };
        assert!((expected.start - rn.start).abs() < 1e-15 && (expected.end - rn.end).abs() < 1e-15);
        assert!(
            c.point_at(r.start)
                .unwrap()
                .distance_to(n.point_at(rn.start).unwrap())
                < 1e-12
        );
        assert!(
            c.point_at(r.end)
                .unwrap()
                .distance_to(n.point_at(rn.end).unwrap())
                < 1e-12
        );
        for i in 0..=64 {
            let t = rn.start + rn.length() * f64::from(i) / 64.0;
            let q = n.point_at(t).unwrap();
            let back = c.parameter_at_point(q).unwrap();
            assert!(
                c.point_at(back).unwrap().distance_to(q) < 1e-12,
                "{c:?} {t}"
            );
            let (dn, dc) = (
                n.first_derivative(t).unwrap(),
                c.first_derivative(back).unwrap(),
            );
            assert!(dn.dot(dc) > 0.0);
        }
        assert_eq!(Curve3D::Nurbs(n).curve_type(), Curve3DType::NurbsCurve3D);
    }
    let arc = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, 2.0, true).unwrap();
    let n = Curve2D::Arc(arc).as_nurbs_curve().unwrap();
    assert!(arc.start_point().distance_to(n.end_points().0) < 1e-12);
    assert!(arc.end_point().distance_to(n.end_points().1) < 1e-12);
    for i in 0..=16 {
        let r = n.parameter_range();
        let q = n
            .point_at(r.start + r.length() * f64::from(i) / 16.0)
            .unwrap();
        assert!((q.distance_to(Point2::ORIGIN) - 1.0).abs() < 1e-12);
    }
}

/// The line→NURBS form is degree 1 with knots `[0, 0, L, L]` (`L` the segment length) and
/// the two end points as control points, while the segment itself spans `[0, 1]`: line2d
/// (0, 0)→(1, 1) gives `[0, 0, √2, √2]`, line3d (0, 0, 0)→(1, 1, 1) gives `[0, 0, √3, √3]`.
#[test]
fn line_as_nurbs_curve_spans_the_segment_length() {
    let l2 = Line2D::create(Point2::ORIGIN, Point2::new(1.0, 1.0)).unwrap();
    let n2 = l2.as_nurbs_curve().unwrap();
    assert_eq!(n2.degree(), 1);
    assert!(!n2.is_rational());
    assert_eq!(n2.knots(), [0.0, 0.0, 2.0f64.sqrt(), 2.0f64.sqrt()]);
    assert_eq!(n2.parameter_range(), Interval::new(0.0, 2.0f64.sqrt()));
    assert!(n2.point_at(0.0).unwrap().distance_to(Point2::ORIGIN) < 1e-12);
    assert!(
        n2.point_at(2.0f64.sqrt())
            .unwrap()
            .distance_to(Point2::new(1.0, 1.0))
            < 1e-12
    );
    // The NURBS curve traces the segment at unit speed: half the length is the midpoint.
    let mid = 0.5f64 * 2.0f64.sqrt();
    assert!(n2.point_at(mid).unwrap().distance_to(Point2::new(0.5, 0.5)) < 1e-12);

    let l3 = Line3D::create(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0)).unwrap();
    let n3 = l3.as_nurbs_curve().unwrap();
    assert_eq!(n3.knots(), [0.0, 0.0, 3.0f64.sqrt(), 3.0f64.sqrt()]);
    assert_eq!(n3.parameter_range(), Interval::new(0.0, 3.0f64.sqrt()));
    assert!(
        n3.point_at(3.0f64.sqrt())
            .unwrap()
            .distance_to(Point3::new(1.0, 1.0, 1.0))
            < 1e-12
    );
}

/// The polyline types: the chord-length parameterisation and its fixtures, the
/// validation messages, the repeated-vertex rule and the NURBS layout.
#[test]
fn polylines() {
    // Polyline3D: the vertices (0, 0, 0), (1, 0, 0), (1, 1, 0) span `[0, 2]`;
    // getPointAtParameter(0.0) = (0, 0, 0), getPointAtParameter(2.0) = (1, 1, 0).
    let pts = vec![p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)];
    let pl = Polyline3D::create(pts.clone()).unwrap();
    assert_eq!(pl.point_count(), 3);
    assert_eq!(pl.points(), pts.as_slice());
    assert_eq!(pl.curve_type(), Curve3DType::Polyline3D);
    assert_eq!(pl.parameter_range(), Interval::new(0.0, 2.0));
    assert!((pl.length() - 2.0).abs() < 1e-15);
    close3(pl.point_at(0.0).unwrap(), p3(0.0, 0.0, 0.0));
    close3(pl.point_at(1.0).unwrap(), p3(1.0, 0.0, 0.0));
    close3(pl.point_at(2.0).unwrap(), p3(1.0, 1.0, 0.0));
    // Segment midpoints (the parameterisation is the accumulated chord length).
    close3(pl.point_at(0.5).unwrap(), p3(0.5, 0.0, 0.0));
    close3(pl.point_at(1.5).unwrap(), p3(1.0, 0.5, 0.0));
    // The first derivative is the unit segment direction: the right-hand segment wins at
    // the interior knot, so the tangent at 1.0 is Y, not X.
    closev(pl.first_derivative(0.0).unwrap(), v3(1.0, 0.0, 0.0));
    closev(pl.first_derivative(1.0).unwrap(), v3(0.0, 1.0, 0.0));
    // The arc-length parameterisation makes length and length-at exact.
    assert!((pl.length_between(0.5, 1.5).unwrap() - 1.0).abs() < 1e-15);
    assert!((pl.parameter_at_length(0.5, 1.0).unwrap() - 1.5).abs() < 1e-15);
    // A point of the polyline projects back to a parameter evaluating to it.
    for t in [0.0, 0.5, 1.0, 1.5, 2.0] {
        let q = pl.point_at(t).unwrap();
        let back = pl.parameter_at_point(q).unwrap();
        assert!(pl.point_at(back).unwrap().distance_to(q) < 1e-12, "{t}");
    }
    // asNurbsCurve: degree 1, non-rational, the vertices as control points, the
    // chord-length knots with the ends doubled: [0, 0, 1, 2, 2].
    let n = pl.as_nurbs_curve().unwrap();
    assert_eq!(n.degree(), 1);
    assert!(!n.is_rational());
    assert_eq!(n.knots(), [0.0, 0.0, 1.0, 2.0, 2.0]);
    assert_eq!(n.parameter_range(), Interval::new(0.0, 2.0));
    for i in 0..=2 {
        let t = f64::from(i);
        assert!(n.point_at(t).unwrap().distance_to(pl.point_at(t).unwrap()) < 1e-12);
    }

    // Polyline2D: the 3+4 chain spans `[0, 7]`, the tangent at zero is X and the
    // point at parameter 1 is (1, 0).
    let chain = Polyline2D::create(vec![p2(0.0, 0.0), p2(3.0, 0.0), p2(3.0, 4.0)]).unwrap();
    assert_eq!(chain.parameter_range(), Interval::new(0.0, 7.0));
    assert!(chain.point_at(1.0).unwrap().distance_to(p2(1.0, 0.0)) < 1e-12);
    assert!((chain.first_derivative(0.0).unwrap() - Vector2::X).length() < 1e-15);

    // Validation: fewer than two points is `argument points is invalid` (create) and
    // `argument value is invalid` (the setter, which leaves the polyline unchanged).
    assert_eq!(
        Polyline3D::create(vec![p3(0.0, 0.0, 0.0)]).unwrap_err(),
        bad("argument points is invalid")
    );
    let mut pl2 = Polyline2D::create(vec![p2(0.0, 0.0), p2(1.0, 0.0), p2(1.0, 1.0)]).unwrap();
    assert_eq!(
        pl2.set_points(vec![p2(5.0, 5.0)]).unwrap_err(),
        bad("argument value is invalid")
    );
    assert_eq!(pl2.point_count(), 3);
    assert!(pl2.set_points(vec![p2(0.0, 0.0), p2(2.0, 0.0)]).is_ok());
    assert_eq!(pl2.points(), [p2(0.0, 0.0), p2(2.0, 0.0)]);
    assert_eq!(pl2.parameter_range(), Interval::new(0.0, 2.0));

    // createByArray holds complete vertices only — a partial final pair is rejected
    // (2D: n = 2, 4, 5, 6, 7 doubles give error 3, 2 points, error 3, 3 points, error 3;
    // 3D: error 3, error 3, error 3, 2 points, error 3).
    for (coords, dim, expected) in [
        (vec![0.0, 1.0], 2, None),
        (vec![0.0, 1.0, 2.0, 3.0], 2, Some(2)),
        (vec![0.0, 1.0, 2.0, 3.0, 4.0], 2, None),
        (vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0], 2, Some(3)),
        (vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0], 2, None),
        (vec![0.0; 4], 3, None),
        (vec![0.0; 6], 3, Some(2)),
        (vec![0.0; 7], 3, None),
    ] {
        let r = if dim == 2 {
            Polyline2D::create_by_array(&coords).map(|p| p.point_count())
        } else {
            Polyline3D::create_by_array(&coords).map(|p| p.point_count())
        };
        match expected {
            Some(count) => assert_eq!(r.unwrap(), count, "{coords:?}"),
            None => assert_eq!(
                r.unwrap_err(),
                bad("argument pointCoordinates is invalid"),
                "{coords:?}"
            ),
        }
    }

    // Repeated vertices are accepted (two and three copies of the same point succeed);
    // a fully degenerate polyline still converts: all three vertices take part in the
    // interpolation, whose system is singular, so every control point is NaN; the knots
    // are the clamped zero parameters.
    let rep = Polyline3D::create(vec![p3(1.0, 2.0, 3.0); 3]).unwrap();
    assert_eq!(rep.point_count(), 3);
    assert!((rep.length()).abs() < 1e-15);
    let n = rep.as_nurbs_curve().unwrap();
    assert_eq!(n.degree(), 1);
    assert_eq!(n.knots(), vec![0.0; 5]);
    let cps = n.control_points();
    assert_eq!(cps.len(), 3);
    assert!(
        cps.iter()
            .all(|q| q.x.is_nan() && q.y.is_nan() && q.z.is_nan()),
        "{cps:?}"
    );
    // Without repeated vertices the control points are the vertices and the knots the
    // chord lengths with the ends doubled.
    let plain = Polyline3D::create(vec![
        p3(0.0, 0.0, 0.0),
        p3(3.0, 0.0, 0.0),
        p3(3.0, 4.0, 0.0),
    ])
    .unwrap()
    .as_nurbs_curve()
    .unwrap();
    assert_eq!(
        plain.control_points(),
        vec![p3(0.0, 0.0, 0.0), p3(3.0, 0.0, 0.0), p3(3.0, 4.0, 0.0)]
    );
    assert_eq!(plain.knots(), vec![0.0, 0.0, 3.0, 7.0, 7.0]);

    // transformBy translates every vertex and rebuilds the knots.
    let mut pl = Polyline3D::create(pts).unwrap();
    pl.transform_by(&Matrix4::from_translation(v3(10.0, 20.0, 30.0)))
        .unwrap();
    close3(pl.point_at(0.0).unwrap(), p3(10.0, 20.0, 30.0));
    close3(pl.point_at(2.0).unwrap(), p3(11.0, 21.0, 30.0));
    assert!((pl.length() - 2.0).abs() < 1e-15);

    // Enum dispatch.
    let c3 = Curve3D::Polyline(pl);
    assert_eq!(c3.curve_type(), Curve3DType::Polyline3D);
    assert_eq!(c3.parameter_range(), Interval::new(0.0, 2.0));
    let n3 = c3.as_nurbs_curve().unwrap();
    assert_eq!(n3.knots(), [0.0, 0.0, 1.0, 2.0, 2.0]);
    let c2 = Curve2D::Polyline(Polyline2D::create(vec![p2(0.0, 0.0), p2(1.0, 0.0)]).unwrap());
    assert_eq!(c2.curve_type(), Curve2DType::Polyline2D);
    assert_eq!(c2.parameter_range(), Interval::new(0.0, 1.0));
}

/// Lengths and the parameters found back from them on an eccentric elliptical arc, as the
/// reference reports them. The lengths match to the bit. The search for a parameter at a
/// length takes Newton steps on the speed at the current point and stops after 24, so for the
/// first length it oscillates across the arc and ends near its start; the reference returns
/// the same. The parameters are matched to 1e-9: the speed comes from sines and cosines, which
/// the reference's runtime does not round correctly.
#[test]
fn eccentric_arc_length_search_does_not_invert() {
    let e = EllipticalArc3D::create(
        Point3::ORIGIN,
        -Vector3::Z,
        -Vector3::Y,
        0.5,
        0.1696634521778879,
        -0.42978670654393686,
        5.3520522947147775,
    )
    .unwrap();
    let c = Curve3D::EllipticalArc(e);
    let t0 = -0.1406947564810011;
    for (t, len, back) in [
        (1.5757461888339936, 0.5854026788672759, -0.13161440099266608),
        (0.7265810937078061, 0.20299207406617722, 0.7265810936196626),
        (2.4611327940854206, 0.9789299335564998, 2.461132794176136),
        (4.195684494463035, 1.451497656101531, 4.195684494658619),
    ] {
        assert_eq!(c.length_between(t0, t).unwrap(), len);
        let got = c.parameter_at_length(t0, len).unwrap();
        assert!((got - back).abs() <= 1e-9, "{got} vs {back}");
    }
}

/// A rational curve keeps its control points weighted, so reading them back divides by the
/// weight again: the fourth point, given as `x = 3` with weight 1.9, reads back one unit in the
/// last place below 3. The reference reports exactly these values, before and after the curve
/// has been evaluated; knots and weights come back as given.
#[test]
fn rational_curve_reads_back_weighted_control_points() {
    use cw_geom::NurbsCurve3;
    let pc = [
        (0.0, 0.0, 0.0),
        (1.0, 2.0, 0.5),
        (2.5, -1.0, 1.0),
        (3.0, 0.3, -0.7),
        (4.2, 1.1, 0.2),
        (5.0, -0.4, 0.9),
    ]
    .map(|(x, y, z)| cw_math::Point3::new(x, y, z));
    let knots = [0.0, 0.0, 0.0, 0.0, 0.25, 0.6, 1.7, 1.7, 1.7, 1.7];
    let weights = [1.0, 1.3, 0.7, 1.9, 1.1, 1.0];
    let c = NurbsCurve3::create_rational(&pc, 3, &knots, &weights, false).unwrap();
    let got: Vec<[u64; 3]> = c
        .control_points()
        .iter()
        .map(|q| [q.x, q.y, q.z].map(f64::to_bits))
        .collect();
    let want: Vec<[u64; 3]> = [
        [0.0, 0.0, 0.0],
        [1.0, 2.0, 0.5],
        [2.5, -1.0, 1.0],
        [2.9999999999999996, 0.3, -0.7],
        [4.2, 1.1, 0.2],
        [5.0, -0.4, 0.9],
    ]
    .iter()
    .map(|p| p.map(f64::to_bits))
    .collect();
    assert_eq!(got, want);
    assert_eq!(c.weights().unwrap(), weights.to_vec());
    assert_eq!(c.knots(), &knots[..]);
}
