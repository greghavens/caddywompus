//! Numerical robustness: near-parallel, far-away, tiny, huge and degenerate inputs, with
//! independently known answers.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use cw_geom::{
    Arc2D, Arc3D, Circle2D, Circle3D, Curve3D, Cylinder, Ellipse2D, EllipticalArc2D,
    EllipticalCylinder, InfiniteLine3D, Line2D, Line3D, Plane, Sphere, Surface,
    SurfaceIntersection, Torus,
};
use cw_math::eval::{CurveEvaluator, EvalError, SurfaceEvaluator};
use cw_math::{Matrix3, Matrix4, Point2, Point3, Vector2, Vector3};
use cw_nurbs::{NurbsSurface, NurbsSurfaceProperties};

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn p2(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

#[track_caller]
fn hits_are(got: &[Point3], want: &[Point3], tol: f64) {
    assert_eq!(got.len(), want.len(), "{got:?}");
    for (g, w) in got.iter().zip(want) {
        assert!(g.distance_to(*w) <= tol, "{g:?} != {w:?}");
    }
}

// ----- intersections -----

#[test]
fn nearly_parallel_lines_still_meet() {
    // Directions 1e-9 apart (distinct under the 1e-12 vector tolerance) meet at x = 1e9.
    let a = InfiniteLine3D::create(Point3::ORIGIN, Vector3::X).unwrap();
    let b = InfiniteLine3D::create(p3(0.0, -1.0, 0.0), Vector3::new(1.0, 1e-9, 0.0)).unwrap();
    let h = a.intersect_with_curve(&Curve3D::InfiniteLine(b));
    hits_are(&h, &[p3(1e9, 0.0, 0.0)], 1e-6);
}

#[test]
fn far_line_origins_keep_their_hits() {
    let sphere = Surface::Sphere(Sphere::create(Point3::ORIGIN, 1.0).unwrap());
    let cyl = Surface::Cylinder(Cylinder::create(Point3::ORIGIN, Vector3::Z, 1.0).unwrap());
    let torus = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
    let circle =
        Curve3D::Circle(Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap());
    for far in [1e2, 1e4, 1e6] {
        let l = InfiniteLine3D::create(p3(far, 0.0, 0.0), -Vector3::X).unwrap();
        let ends = [p3(1.0, 0.0, 0.0), p3(-1.0, 0.0, 0.0)];
        hits_are(&l.intersect_with_surface(&sphere).unwrap(), &ends, 1e-10);
        hits_are(&l.intersect_with_surface(&cyl).unwrap(), &ends, 1e-10);
        hits_are(&l.intersect_with_curve(&circle), &ends, 1e-10);
        let ring = [4.0, 2.0, -2.0, -4.0].map(|x| p3(x, 0.0, 0.0));
        hits_are(&l.intersect_with_surface(&torus).unwrap(), &ring, 1e-10);
    }
}

#[test]
fn nearly_coplanar_line_crosses_a_circle_twice() {
    // Rising 1e-11 per cm, the line stays within the point tolerance of the circle's plane
    // across the whole circle, so it meets it at both crossings, not only where it pierces
    // the plane. Hits come in curve-parameter order (angle 0 first).
    let circle =
        Curve3D::Circle(Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap());
    let l = InfiniteLine3D::create(p3(-5.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 1e-11)).unwrap();
    let h = l.intersect_with_curve(&circle);
    hits_are(&h, &[p3(1.0, 0.0, 0.0), p3(-1.0, 0.0, 0.0)], 1e-10);
}

#[test]
fn zero_radius_cylinders() {
    // Radius 0: there is no major axis to build the cross-section from, so every point is the
    // origin and no line meets it.
    let c = Cylinder::create(p3(1.0, 2.0, 0.0), Vector3::Z, 0.0).unwrap();
    assert_eq!(c.point_at(p2(1.0, 0.0)).unwrap(), p3(1.0, 2.0, 0.0));
    let r = c.parametric_range();
    assert_eq!((r.min, r.max), (p2(0.0, -PI), p2(0.0, PI)));
    let axis = Surface::Cylinder(c);
    let l = InfiniteLine3D::create(p3(-5.0, 2.0, 7.0), Vector3::X).unwrap();
    assert!(l.intersect_with_surface(&axis).unwrap().is_empty());
    let cut = Plane::create(p3(0.0, 0.0, 3.0), Vector3::Z).unwrap();
    assert!(cut.intersect_with_surface(&axis).unwrap().is_empty());
    // Minor radius 0: the strip |x| <= 2, y = 0.
    let strip = Surface::EllipticalCylinder(
        EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 0.0).unwrap(),
    );
    let across = InfiniteLine3D::create(p3(1.5, -3.0, 4.0), Vector3::Y).unwrap();
    hits_are(
        &across.intersect_with_surface(&strip).unwrap(),
        &[p3(1.5, 0.0, 4.0)],
        1e-12,
    );
    let outside = InfiniteLine3D::create(p3(2.5, -3.0, 4.0), Vector3::Y).unwrap();
    assert!(outside.intersect_with_surface(&strip).unwrap().is_empty());
    // A plane perpendicular to the strip's axis cuts it in an ellipse of minor radius 0.
    match cut.intersect_with_surface(&strip).unwrap().as_slice() {
        [SurfaceIntersection::Curve(Curve3D::Ellipse(e))] => {
            assert!(e.center().distance_to(p3(0.0, 0.0, 3.0)) < 1e-12);
            assert_eq!((e.major_radius(), e.minor_radius()), (2.0, 0.0));
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn zero_radius_cone_is_met_only_at_its_apex() {
    let cone =
        Surface::Cone(cw_geom::Cone::create(p3(1.0, 2.0, 3.0), Vector3::Z, 0.0, PI / 6.0).unwrap());
    // Any line through the apex, a generator included, meets it once, at the apex.
    for dir in [
        Vector3::X,
        Vector3::Z,
        Vector3::new(0.5, 0.0, 3f64.sqrt() / 2.0),
    ] {
        let l = InfiniteLine3D::create(p3(1.0, 2.0, 3.0) - dir * 5.0, dir).unwrap();
        hits_are(
            &l.intersect_with_surface(&cone).unwrap(),
            &[p3(1.0, 2.0, 3.0)],
            0.0,
        );
    }
    // A segment that stops short of the apex does not.
    let short = Line3D::create(p3(-4.0, 2.0, 3.0), p3(0.0, 2.0, 3.0)).unwrap();
    assert!(short.intersect_with_surface(&cone).unwrap().is_empty());
    // A zero-radius cylinder is never met, even along its axis.
    let cyl = Surface::Cylinder(Cylinder::create(p3(1.0, 2.0, 3.0), Vector3::Z, 0.0).unwrap());
    let through = InfiniteLine3D::create(p3(-4.0, 2.0, 3.0), Vector3::X).unwrap();
    assert!(through.intersect_with_surface(&cyl).unwrap().is_empty());
}

#[test]
fn oblique_torus_planes_that_miss_or_touch() {
    let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
    let n = Vector3::new(1.0, 0.0, 1.0);
    // The torus reaches 3·sin 45° + 1 = 3.1213... along n.
    let reach = 3.0 * 0.5f64.sqrt() + 1.0;
    let far = Plane::create(Point3::ORIGIN + n * 100.0, n).unwrap();
    assert!(far.intersect_with_surface(&t).unwrap().is_empty());
    let touching = Plane::create(Point3::ORIGIN + n.normalized() * reach, n).unwrap();
    // Touching planes on either side are point contacts, which are never returned.
    assert!(touching.intersect_with_surface(&t).unwrap().is_empty());
    let behind = Plane::create(Point3::ORIGIN - n.normalized() * reach, n).unwrap();
    assert!(behind.intersect_with_surface(&t).unwrap().is_empty());
    // Cutting through it traces two closed NURBS loops (|n⊥| = 1/√2 ≠ r/R, so no
    // Villarceau section).
    let through = Plane::create(Point3::ORIGIN, n).unwrap();
    let h = through.intersect_with_surface(&t).unwrap();
    assert_eq!(h.len(), 2);
    assert!(
        h.iter()
            .all(|hit| matches!(hit, SurfaceIntersection::Curve(Curve3D::Nurbs(_))))
    );
    // Geometric accuracy: every sample is within the fit tolerance (1e-3 here) of the torus,
    // and on the cutting plane, because every control point of the fit lies in it.
    let mut worst_surf: f64 = 0.0;
    let mut worst_plane: f64 = 0.0;
    for hit in h.as_slice() {
        let SurfaceIntersection::Curve(Curve3D::Nurbs(c)) = hit else {
            panic!("{hit:?}")
        };
        let r = c.parameter_range();
        for i in 0..=200 {
            let tm = r.start + (r.end - r.start) * f64::from(i) / 200.0;
            let p = c.evaluate(tm, 0).unwrap().point;
            worst_surf = worst_surf.max(t.distance_to(p));
            worst_plane = worst_plane.max((n.dot(p - Point3::ORIGIN) / 2.0f64.sqrt()).abs());
        }
    }
    assert!(worst_surf <= 1e-3, "{worst_surf:e}");
    assert!(worst_plane < 1e-9, "{worst_plane:e}");
}

// ----- planes -----

#[test]
fn tiny_plane_directions_still_make_a_plane() {
    let p = Plane::create_using_directions(p3(0.0, 0.0, 1.0), Vector3::X * 1e-8, Vector3::Y * 1e-8)
        .unwrap();
    // cw-geom's getter scales only above the equal-vector tolerance. The directions are
    // 1e-8-scale, so the normal reads back as the raw cross product, unchanged ...
    assert_eq!(p.normal(), Vector3::new(0.0, 0.0, 1e-8 * 1e-8));
    // ... while the geometry uses a unit normal.
    assert_eq!(p.unit_normal(), Vector3::Z);
    assert_eq!(p.distance_to(p3(5.0, 5.0, 3.0)), 2.0);
    let vertical = InfiniteLine3D::create(p3(0.3, 0.2, 5.0), Vector3::Z).unwrap();
    assert_eq!(p.intersect_with_line(&vertical), Some(p3(0.3, 0.2, 1.0)));
    // The evaluator uses the directions as given.
    assert_eq!(p.point_at(p2(1.0, 2.0)).unwrap(), p3(1e-8, 2e-8, 1.0));
    // The evaluator normal is `u × v` of those directions, normalised only above the
    // equal-vector tolerance: here it stays the raw 1e-16 cross product.
    assert_eq!(
        p.normal_at_parameter(p2(0.0, 0.0)).unwrap(),
        Vector3::new(0.0, 0.0, 1e-8 * 1e-8)
    );
    let s = Surface::Sphere(Sphere::create(Point3::ORIGIN, 2.0).unwrap());
    match p.intersect_with_surface(&s).unwrap().as_slice() {
        [SurfaceIntersection::Curve(Curve3D::Circle(c))] => {
            assert!((c.radius() - 3.0f64.sqrt()).abs() < 1e-15);
        }
        other => panic!("{other:?}"),
    }
}

/// The plane's computing frame follows every change of its directions.
#[test]
fn plane_frame_follows_setters_and_transforms() {
    let mut p = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    p.set_normal(Vector3::X * 3.0).unwrap();
    assert_eq!(p.unit_normal(), Vector3::X);
    assert_eq!(p.distance_to(p3(2.0, 7.0, 7.0)), 2.0);
    p.set_uv_directions(Vector3::Y * 1e-8, Vector3::X * 1e-8)
        .unwrap();
    assert_eq!(p.unit_normal(), -Vector3::Z);
    assert!(
        p.point_at(p2(2.0, 3.0))
            .unwrap()
            .distance_to(p3(3e-8, 2e-8, 0.0))
            < 1e-22
    );
    p.transform_by(&Matrix4::from_translation(Vector3::Z * 4.0))
        .unwrap();
    assert_eq!(p.distance_to(p3(1.0, 1.0, 1.0)), 3.0);
    p.transform_by(
        &Matrix4::from_array(&[
            1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        ])
        .unwrap(),
    )
    .unwrap();
    let n = p.unit_normal();
    assert!((n - Vector3::Y).length() < 1e-15, "{n:?}");
    p.set_normal(Vector3::ZERO).unwrap();
    assert_eq!(p.unit_normal(), Vector3::ZERO);
}

#[test]
fn plane_accepts_non_finite_input() {
    // The normal setter checks nothing, and a plane takes any matrix.
    let mut p = Plane::create(p3(1.0, 2.0, 3.0), Vector3::Z).unwrap();
    p.set_normal(Vector3::new(f64::NAN, 0.0, 1.0)).unwrap();
    let mut p = Plane::create(p3(1.0, 2.0, 3.0), Vector3::Z).unwrap();
    assert_eq!(
        p.parameter_at_point(p3(f64::NAN, 0.0, 0.0)).unwrap_err(),
        EvalError::NonFinite
    );
    let mut huge = Matrix4::IDENTITY;
    huge.m[0][3] = f64::MAX;
    p.set_origin(p3(f64::MAX, 0.0, 0.0)).unwrap();
    p.transform_by(&huge).unwrap();
}

// ----- huge and tiny vectors -----

#[test]
fn huge_axes_are_normalised() {
    let c = Cylinder::create(Point3::ORIGIN, Vector3::new(0.0, 0.0, 1e200), 1.0).unwrap();
    assert_eq!(c.axis(), Vector3::Z);
    let k = Circle3D::create_by_center(Point3::ORIGIN, Vector3::new(1e300, 0.0, 0.0), 1.0).unwrap();
    assert_eq!(k.normal(), Vector3::X);
    // The frame follows the same rule: the arbitrary perpendicular of (1e300, 0, 0) is
    // (0, 1e300, 0), scaled to (0, 1, 0), so parameter 0 sits at +Y.
    let k0 = k.point_at(0.0).unwrap();
    assert!(k0.distance_to(p3(0.0, 1.0, 0.0)) < 1e-12, "{k0:?}");
    let e = Ellipse2D::create(Point2::ORIGIN, Vector2::new(0.0, 1e300), 2.0, 1.0).unwrap();
    assert_eq!(e.major_axis(), Vector2::Y);
    // Plane: `axes_from_normal` guarded-normalises the normal before choosing the world
    // axis, so the huge +Z normal reads back the +Z frame: u = X, v = Y, normal = Z.
    let p = Plane::create(Point3::ORIGIN, Vector3::new(0.0, 0.0, 1e300)).unwrap();
    assert_eq!(p.u_direction(), Vector3::X);
    assert_eq!(p.v_direction(), Vector3::Y);
    assert_eq!(p.normal(), Vector3::Z);
}

#[test]
fn tiny_perpendicular_is_left_unnormalised() {
    // Normal (0, 6e-13, 9e-13): the selected perpendicular (−6e-13, 0, 0) is no longer than
    // 1e-12, so it is kept as it is and the circle's frame is degenerate.
    let n = Vector3::new(0.0, 6e-13, 9e-13);
    let c = Circle3D::create_by_center(Point3::ORIGIN, n, 1.0).unwrap();
    assert_eq!(c.reference_vector(), Vector3::new(-6e-13, 0.0, 0.0));
    let p0 = c.point_at(0.0).unwrap();
    assert!(p0.distance_to(Point3::ORIGIN) < 1e-11, "{p0:?}");
}

#[test]
fn equal_huge_radii_overflow_to_not_circular() {
    // Centre (f64::MAX, 0) with both radii f64::MAX along +X: translating the centre by
    // either radius overflows to infinity, the two translated points differ by NaN, and the
    // tolerance comparison reads false.
    let e = EllipticalArc2D::create(p2(f64::MAX, 0.0), Vector2::X, f64::MAX, f64::MAX, 0.0, 1.0)
        .unwrap();
    assert!(!e.is_circular());
}

#[test]
fn small_three_point_circles() {
    // A right triangle with 1e-7 cm legs: its edge cross product (1e-14) is below the
    // zero-length tolerance, but the points are distinct and not collinear.
    let (a, b, c) = (Point3::ORIGIN, p3(1e-7, 0.0, 0.0), p3(0.0, 1e-7, 0.0));
    let k = Circle3D::create_by_three_points(a, b, c).unwrap();
    assert!(k.center().distance_to(p3(5e-8, 5e-8, 0.0)) < 1e-20);
    assert!((k.radius() - 0.5f64.sqrt() * 1e-7).abs() < 1e-20);
    assert_eq!(k.normal(), Vector3::Z);
    // The arc reports its first axis crossed with its second, not renormalised.
    let arc = Arc3D::create_by_three_points(a, b, c).unwrap();
    assert!((arc.normal() - Vector3::Z).length() < 1e-15);
    assert!(arc.end_point().distance_to(c) < 1e-20);
}

// ----- end points and angles -----

#[test]
fn segment_end_point_is_exact() {
    let l = Line3D::create(p3(1e16, 0.0, 0.0), p3(1.0, 0.0, 0.0)).unwrap();
    assert_eq!(l.point_at(1.0).unwrap(), p3(1.0, 0.0, 0.0));
    assert_eq!(l.end_points().unwrap().1, Some(p3(1.0, 0.0, 0.0)));
    let m = Line2D::create(p2(1e16, 0.0), p2(1.0, 0.0)).unwrap();
    assert_eq!(m.point_at(1.0).unwrap(), p2(1.0, 0.0));
}

#[test]
fn huge_arc_angles_are_stored() {
    // Near 1e18 the spacing of doubles is 128: the angles are stored as given.
    let start = 1e18;
    let a = Arc2D::create_by_center(Point2::ORIGIN, 1.0, start, start + 1024.0, false).unwrap();
    assert_eq!((a.start_angle(), a.end_angle()), (start, start + 1024.0));
    Arc3D::create_by_center(
        Point3::ORIGIN,
        Vector3::Z,
        Vector3::X,
        1.0,
        start,
        start + 1024.0,
    )
    .unwrap();
    // An end below the start is raised by whole turns, lifted in one step for a large gap.
    let mut a = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, 1.0, false).unwrap();
    a.set_start_angle(start).unwrap();
    assert_eq!(a.start_angle(), start);
    // At 1e18 a whole turn rounds away, so the end stops within one double spacing of
    // the start instead of reaching it.
    assert!((a.end_angle() - start).abs() <= 128.0);
}

// ----- transforms -----

fn rotation2(angle: f64) -> Matrix3 {
    Matrix3::rotation(angle, Point2::ORIGIN)
}

fn mirror_y() -> Matrix3 {
    let mut m = Matrix3::IDENTITY;
    m.m[1][1] = -1.0;
    m
}

#[test]
fn circle2d_transform_carries_the_parameterisation() {
    let c0 = Circle2D::create_by_center(p2(1.0, 0.0), 2.0).unwrap();
    for m in [
        rotation2(0.7),
        mirror_y(),
        Matrix3::from_translation(Vector2::new(3.0, -1.0)),
    ] {
        let mut c = c0;
        c.transform_by(&m).unwrap();
        for t in [0.0, 0.5, 2.0, 4.0] {
            let want = m.transform_point(c0.point_at(t).unwrap());
            assert!(c.point_at(t).unwrap().distance_to(want) < 1e-12, "{t}");
        }
    }
    let mut c = c0;
    c.transform_by(&rotation2(FRAC_PI_2)).unwrap();
    assert!(c.point_at(0.0).unwrap().distance_to(p2(0.0, 3.0)) < 1e-12);
    // `set` restores the default parameterisation.
    let (center, radius) = c.get_data();
    c.set(center, radius).unwrap();
    assert!(c.point_at(0.0).unwrap().distance_to(p2(2.0, 1.0)) < 1e-12);
}

#[test]
fn ellipse2d_transform_carries_the_parameterisation() {
    let e0 = Ellipse2D::create(p2(1.0, 1.0), Vector2::new(1.0, 1.0), 3.0, 1.0).unwrap();
    for m in [rotation2(0.3), mirror_y()] {
        let mut e = e0;
        e.transform_by(&m).unwrap();
        for t in [0.0, 1.0, 2.5, 5.0] {
            let want = m.transform_point(e0.point_at(t).unwrap());
            assert!(e.point_at(t).unwrap().distance_to(want) < 1e-12, "{t}");
        }
    }
}

#[test]
fn tiny_uniform_scale_keeps_unit_axes() {
    let mut m = Matrix3::IDENTITY;
    m.m[0][0] = 1e-13;
    m.m[1][1] = 1e-13;
    let mut e = Ellipse2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0).unwrap();
    e.transform_by(&m).unwrap();
    assert_eq!(e.major_axis(), Vector2::X);
    assert_eq!(e.point_at(0.0).unwrap(), p2(2e-13, 0.0));
    let mut a = EllipticalArc2D::create(Point2::ORIGIN, Vector2::Y, 2.0, 1.0, 0.0, 1.0).unwrap();
    a.transform_by(&m).unwrap();
    assert_eq!(a.major_axis(), Vector2::Y);
}

#[test]
fn transforms_never_fail() {
    // A transform that overflows or underflows a radius still succeeds.
    let mut big = Matrix4::IDENTITY;
    big.m[0][0] = 1e200;
    big.m[1][1] = 1e200;
    big.m[2][2] = 1e200;
    let mut s = Sphere::create(Point3::ORIGIN, 1e200).unwrap();
    s.transform_by(&big).unwrap();
    assert_eq!(s.radius(), f64::INFINITY);
    let mut c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1e200).unwrap();
    c.transform_by(&big).unwrap();
    let mut tiny = Matrix3::IDENTITY;
    tiny.m[0][0] = 1e-200;
    tiny.m[1][1] = 1e-200;
    let mut k = Circle2D::create_by_center(Point2::ORIGIN, 1e-200).unwrap();
    k.transform_by(&tiny).unwrap();
    assert_eq!(k.radius(), 0.0);
}

// ----- strokes and singularities -----

#[test]
fn circle_strokes_cap_the_step_count() {
    // The fixed-step conic sampler takes at most 1500 steps: a tolerance the cap cannot meet,
    // and a span of many turns, both give 1501 points instead of failing or allocating
    // without bound.
    let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
    let mut pts = Vec::new();
    c.strokes(0.0, TAU, 1e-9, &mut pts).unwrap();
    assert_eq!(pts.len(), 1501);
    for p in &pts {
        assert!((p.distance_to(Point3::ORIGIN) - 1.0).abs() < 1e-12);
    }
    c.strokes(0.0, 1000.0 * TAU, 0.01, &mut pts).unwrap();
    assert_eq!(pts.len(), 1501);
    // A parameter so large that a whole turn no longer changes it cannot be wrapped into
    // the range: no answer exists there.
    assert_eq!(
        c.strokes(0.0, 1e20, 0.01, &mut pts),
        Err(EvalError::NonFinite)
    );
    // A tolerance the cap allows is met: every chord's sagitta stays within it.
    let tol = 1e-4;
    c.strokes(0.0, TAU, tol, &mut pts).unwrap();
    assert!(pts.len() < 1501);
    for w in pts.windows(2) {
        let mid = Point3::ORIGIN + ((w[0] - Point3::ORIGIN) + (w[1] - Point3::ORIGIN)) * 0.5;
        assert!(1.0 - mid.distance_to(Point3::ORIGIN) <= tol * 1.000_001);
    }
}

#[test]
fn torus_singularities() {
    // The tube angle u puts a point on the axis where R + r·cos u = 0.
    let ring = Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap();
    assert!(ring.singularities_u().is_empty());
    let horn = Torus::create(Point3::ORIGIN, Vector3::Z, 2.0, 2.0).unwrap();
    assert_eq!(horn.singularities_u().as_slice(), &[-PI, PI]);
    assert!(
        horn.point_at(p2(PI, 1.0))
            .unwrap()
            .distance_to(Point3::ORIGIN)
            < 1e-15
    );
    let spindle = Torus::create(Point3::ORIGIN, Vector3::Z, 1.0, 2.0).unwrap();
    let s = spindle.singularities_u();
    // cos u = −1/2: u = ±2π/3, where every v is on the axis.
    let want = [-2.0 * PI / 3.0, 2.0 * PI / 3.0];
    assert_eq!(s.as_slice().len(), 2);
    for (got, want) in s.as_slice().iter().zip(want) {
        assert!((got - want).abs() < 1e-15);
        let q = spindle.point_at(p2(*got, 0.7)).unwrap();
        assert!(q.x.hypot(q.y) < 1e-15);
    }
    assert_eq!(
        Surface::Torus(spindle).param_anomaly().singularities_u,
        spindle.singularities_u()
    );
}

/// An elliptical cylinder flattened to a strip has a zero `v` derivative along the
/// generators at the strip's edges.
#[test]
fn strip_singularities() {
    let dv_at = |s: &EllipticalCylinder, v: f64| s.evaluate(p2(0.4, v), 1).unwrap().dv;
    let strip =
        EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 0.0).unwrap();
    assert_eq!(strip.singularities_v().as_slice(), &[-PI, 0.0, PI]);
    for &v in strip.singularities_v().as_slice() {
        assert!(dv_at(&strip, v).length() < 1e-15);
    }
    assert!(dv_at(&strip, 1.0).length() > 1.0);
    assert_eq!(
        Surface::EllipticalCylinder(strip)
            .param_anomaly()
            .singularities_v,
        strip.singularities_v()
    );
    let full =
        EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0).unwrap();
    assert!(full.singularities_v().is_empty());
}

// ----- enclosed section components (finding 2) -----

/// A degree-(2,2) NURBS patch `S(u, v) = (u, v, (u − cu)² + (v − cv)²)` on `[0,1]²`: the z
/// part is separable, so the control values are `zu[i] + zv[j]` with the Bernstein
/// coefficients of `(u − cu)²` and `(v − cv)²` on `[0,1]`.
fn dipped_paraboloid(cu: f64, cv: f64) -> Surface {
    let zu = [cu * cu, cu * cu - cu, 1.0 - 2.0 * cu + cu * cu];
    let zv = [cv * cv, cv * cv - cv, 1.0 - 2.0 * cv + cv * cv];
    let mut cps = Vec::new();
    for (i, u) in [0.0_f64, 0.5, 1.0].into_iter().enumerate() {
        for (j, v) in [0.0_f64, 0.5, 1.0].into_iter().enumerate() {
            cps.push(p3(u, v, zu[i] + zv[j]));
        }
    }
    let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    Surface::Nurbs(
        NurbsSurface::create(
            2,
            2,
            3,
            3,
            &cps,
            &knots,
            &knots,
            &[],
            NurbsSurfaceProperties::OPEN,
            NurbsSurfaceProperties::OPEN,
        )
        .unwrap(),
    )
}

#[test]
fn trapped_section_component_is_found() {
    // The plane z = (1/256)² cuts the circle of radius 1/256 around (65/128, 65/128), which
    // lies entirely inside one cell of the tracer's 65-point grid: every corner sample of
    // that cell is positive, so only the seed beside the minimum finds it.
    let c = 65.0 / 128.0;
    let surface = dipped_paraboloid(c, c);
    let h: f64 = (1.0 / 256.0) * (1.0 / 256.0);
    let plane = Plane::create(p3(0.0, 0.0, h), Vector3::Z).unwrap();
    let hits = plane.intersect_with_surface(&surface).unwrap();
    assert_eq!(hits.len(), 1, "{hits:?}");
    let SurfaceIntersection::Curve(Curve3D::Nurbs(curve)) = &hits.as_slice()[0] else {
        panic!("{:?}", hits.as_slice()[0])
    };
    // The section is the circle: check the fitted curve against it densely, within the fit
    // tolerance 0.1/κ = 0.1/256.
    let rg = curve.parameter_range();
    let mut worst: f64 = 0.0;
    for k in 0..=400 {
        let t = rg.start + (rg.end - rg.start) * k as f64 / 400.0;
        let p = curve.evaluate(t, 0).unwrap().point;
        let radial = ((p.x - c).powi(2) + (p.y - c).powi(2)).sqrt() - 1.0 / 256.0;
        worst = worst.max(radial.abs()).max((p.z - h).abs());
    }
    assert!(worst <= 0.1 / 256.0, "{worst:e}");
}

/// The section circle straddles the interior grid line u = 0.5 (centre 0.501, radius 0.005),
/// crossing it twice inside one grid edge, so no grid edge sees a sign change: the circle is
/// found from the seed beside the minimum, and traced as one closed curve across the grid
/// line.
#[test]
fn closed_section_through_internal_grid_edge() {
    let cu = 0.501_f64;
    let cv = 65.0 / 128.0;
    let surface = dipped_paraboloid(cu, cv);
    let r = 0.005_f64;
    let plane = Plane::create(p3(0.0, 0.0, r * r), Vector3::Z).unwrap();
    let hits = plane.intersect_with_surface(&surface).unwrap();
    assert_eq!(hits.len(), 1, "{hits:?}");
    let SurfaceIntersection::Curve(Curve3D::Nurbs(curve)) = &hits.as_slice()[0] else {
        panic!("{:?}", hits.as_slice()[0])
    };
    let rg = curve.parameter_range();
    let a = curve.evaluate(rg.start, 0).unwrap().point;
    let b = curve.evaluate(rg.end, 0).unwrap().point;
    assert!(a.distance_to(b) < 1e-9, "open arc for a closed section");
    // The section is the circle of radius r around (cu, cv): check the fitted curve
    // against it densely.
    let mut worst: f64 = 0.0;
    for k in 0..=400 {
        let t = rg.start + (rg.end - rg.start) * k as f64 / 400.0;
        let p = curve.evaluate(t, 0).unwrap().point;
        let radial = ((p.x - cu).powi(2) + (p.y - cv).powi(2)).sqrt() - r;
        worst = worst.max(radial.abs()).max((p.z - r * r).abs());
    }
    assert!(worst < 1e-6, "{worst:e}");
}

/// The plane `z = 0` touches the patch at the single point `(65/128, 65/128, 0)`: a point
/// contact is never returned. Raised by 1e-6 it cuts a closed loop of radius 1e-3, which is
/// found.
#[test]
fn point_contact_section_is_empty() {
    let surface = dipped_paraboloid(65.0 / 128.0, 65.0 / 128.0);
    let plane = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    assert!(plane.intersect_with_surface(&surface).unwrap().is_empty());
    let raised = Plane::create(p3(0.0, 0.0, 1e-6), Vector3::Z).unwrap();
    let hits = raised.intersect_with_surface(&surface).unwrap();
    match hits.as_slice() {
        [SurfaceIntersection::Curve(Curve3D::Nurbs(c))] => {
            let r = c.parameter_range();
            let (a, b) = (c.point_at(r.start).unwrap(), c.point_at(r.end).unwrap());
            assert!(a.distance_to(b) < 1e-12);
            let centre = p3(65.0 / 128.0, 65.0 / 128.0, 1e-6);
            assert!((a.distance_to(centre) - 1e-3).abs() < 1e-4);
        }
        other => panic!("{other:?}"),
    }
}
