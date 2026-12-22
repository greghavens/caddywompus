//! Numerical robustness: near-parallel, far-away, tiny, huge and degenerate inputs, with
//! independently known answers.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use cw_geom::{
    Arc2D, Arc3D, Circle2D, Circle3D, Curve3D, Cylinder, Ellipse2D, EllipticalArc2D,
    EllipticalCylinder, GeomError, InfiniteLine3D, Line2D, Line3D, Plane, Sphere, Surface,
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
        hits_are(&l.intersect_with_surface(&sphere), &ends, 1e-10);
        hits_are(&l.intersect_with_surface(&cyl), &ends, 1e-10);
        hits_are(&l.intersect_with_curve(&circle), &ends, 1e-10);
        let ring = [4.0, 2.0, -2.0, -4.0].map(|x| p3(x, 0.0, 0.0));
        hits_are(&l.intersect_with_surface(&torus), &ring, 1e-10);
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
    // Radius 0: the axis itself.
    let axis = Surface::Cylinder(Cylinder::create(p3(1.0, 2.0, 0.0), Vector3::Z, 0.0).unwrap());
    let l = InfiniteLine3D::create(p3(-5.0, 2.0, 7.0), Vector3::X).unwrap();
    hits_are(
        &l.intersect_with_surface(&axis),
        &[p3(1.0, 2.0, 7.0)],
        1e-12,
    );
    let miss = InfiniteLine3D::create(p3(-5.0, 2.5, 7.0), Vector3::X).unwrap();
    assert!(miss.intersect_with_surface(&axis).is_empty());
    // Minor radius 0: the strip |x| <= 2, y = 0.
    let strip = Surface::EllipticalCylinder(
        EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 0.0).unwrap(),
    );
    let across = InfiniteLine3D::create(p3(1.5, -3.0, 4.0), Vector3::Y).unwrap();
    hits_are(
        &across.intersect_with_surface(&strip),
        &[p3(1.5, 0.0, 4.0)],
        1e-12,
    );
    let outside = InfiniteLine3D::create(p3(2.5, -3.0, 4.0), Vector3::Y).unwrap();
    assert!(outside.intersect_with_surface(&strip).is_empty());
    // Plane sections: a point of the axis, a segment of the strip.
    let cut = Plane::create(p3(0.0, 0.0, 3.0), Vector3::Z).unwrap();
    assert_eq!(
        cut.intersect_with_surface(&axis).unwrap().as_slice(),
        &[SurfaceIntersection::Point(p3(1.0, 2.0, 3.0))]
    );
    match cut.intersect_with_surface(&strip).unwrap().as_slice() {
        [SurfaceIntersection::Curve(Curve3D::Line(s))] => {
            let (a, b) = s.get_data();
            let ends = if a.x < b.x { (a, b) } else { (b, a) };
            assert!(ends.0.distance_to(p3(-2.0, 0.0, 3.0)) < 1e-12);
            assert!(ends.1.distance_to(p3(2.0, 0.0, 3.0)) < 1e-12);
        }
        other => panic!("{other:?}"),
    }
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
    let h = touching.intersect_with_surface(&t).unwrap();
    // The touching point: 3 along x from the axis, then 1 along the plane normal.
    let k = 0.5f64.sqrt();
    let want = p3(3.0 + k, 0.0, k);
    match h.as_slice() {
        [SurfaceIntersection::Point(q)] => assert!(q.distance_to(want) < 1e-12, "{q:?}"),
        other => panic!("{other:?}"),
    }
    assert!(t.distance_to(want) < 1e-12);
    let behind = Plane::create(Point3::ORIGIN - n.normalized() * reach, n).unwrap();
    match behind.intersect_with_surface(&t).unwrap().as_slice() {
        [SurfaceIntersection::Point(q)] => {
            assert!(q.distance_to(p3(-want.x, 0.0, -want.z)) < 1e-12)
        }
        other => panic!("{other:?}"),
    }
    // Cutting through it traces two closed NURBS loops (|n⊥| = 1/√2 ≠ r/R, so no
    // Villarceau section).
    let through = Plane::create(Point3::ORIGIN, n).unwrap();
    let h = through.intersect_with_surface(&t).unwrap();
    assert_eq!(h.len(), 2);
    assert!(
        h.iter()
            .all(|hit| matches!(hit, SurfaceIntersection::Curve(Curve3D::Nurbs(_))))
    );
    // Geometric accuracy: the assertions bound two residuals independently — the distance of
    // every sample of both loops from the torus, and the height of every sample off the cutting
    // plane; their worst values stay below 1e-5 and 1e-9 respectively. Observed worst
    // deviations are ~2.3e-7 (torus) and ~7.8e-13 (plane); the bounds are deliberately loose —
    // they catch structural breakage (a broken tracer misses by
    // O(1)) without tying the regression to the unconfirmed fit-tolerance convention
    // (UNCERTAIN item 39). The ignored `tracer_fit_tolerance` pin checks the constant and the
    // two residuals independently at 201 uniformly spaced samples; it does not confirm the
    // convention itself.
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
    assert!(worst_surf < 1e-5, "{worst_surf:e}");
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
    assert_eq!(p.point_at(p2(1.0, 2.0)).unwrap(), p3(1.0, 2.0, 1.0));
    assert_eq!(p.normal_at_parameter(p2(0.0, 0.0)).unwrap(), Vector3::Z);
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
    assert_eq!(p.point_at(p2(2.0, 3.0)).unwrap(), p3(3.0, 2.0, 0.0));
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
fn plane_rejects_non_finite_input() {
    let mut p = Plane::create(p3(1.0, 2.0, 3.0), Vector3::Z).unwrap();
    let before = p;
    assert_eq!(
        p.set_normal(Vector3::new(f64::NAN, 0.0, 1.0)).unwrap_err(),
        GeomError::InvalidArgument("argument value is invalid")
    );
    assert_eq!(p, before);
    assert_eq!(
        p.parameter_at_point(p3(f64::NAN, 0.0, 0.0)).unwrap_err(),
        EvalError::NonFinite
    );
    let mut huge = Matrix4::IDENTITY;
    huge.m[0][3] = f64::MAX;
    p.set_origin(p3(f64::MAX, 0.0, 0.0)).unwrap();
    let before = p;
    assert!(p.transform_by(&huge).is_err());
    assert_eq!(p, before);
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
fn tiny_perpendicular_gives_a_unit_circle_frame() {
    // Normal (0, 6e-13, 9e-13): its length ≈ 1.08e-12 passes the 1e-12 zero-length guard,
    // but the selected perpendicular (−6e-13, 0, 0) sits below that guard, so a guarded
    // normalisation would leave it tiny and the unit circle would evaluate near its centre.
    let n = Vector3::new(0.0, 6e-13, 9e-13);
    let c = Circle3D::create_by_center(Point3::ORIGIN, n, 1.0).unwrap();
    let r = c.reference_vector();
    assert!((r - Vector3::new(-1.0, 0.0, 0.0)).length() < 1e-12, "{r:?}");
    let p0 = c.point_at(0.0).unwrap();
    assert!(p0.distance_to(Point3::ORIGIN) > 1.0 - 1e-12, "{p0:?}");
}

#[test]
fn equal_huge_radii_read_circular() {
    // Centre (f64::MAX, 0) with both radii f64::MAX along +X: translating the centre by
    // either radius overflows to infinity, so the two translated points differ by NaN and
    // the tolerance comparison reads false. The exact-equality check must come first for an
    // equal-radius (circular) case to survive the overflow.
    let e = EllipticalArc2D::create(p2(f64::MAX, 0.0), Vector2::X, f64::MAX, f64::MAX, 0.0, 1.0)
        .unwrap();
    assert!(e.is_circular());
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
    let arc = Arc3D::create_by_three_points(a, b, c).unwrap();
    assert_eq!(arc.normal(), Vector3::Z);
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
fn unrepresentable_arc_sweeps_are_rejected() {
    // Near 1e18 the spacing of doubles is 128, so no sweep can be added to the start angle.
    let start = 1e18;
    assert!(Arc2D::create_by_center(Point2::ORIGIN, 1.0, start, start + 1024.0, false).is_err());
    assert!(
        Arc3D::create_by_center(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::X,
            1.0,
            start,
            start + 1024.0
        )
        .is_err()
    );
    let mut a = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, 1.0, false).unwrap();
    assert!(a.set_start_angle(start).is_err());
    assert_eq!(a.start_angle(), 0.0);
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
fn transforms_with_non_finite_results_fail() {
    let mut big = Matrix4::IDENTITY;
    big.m[0][0] = 1e200;
    big.m[1][1] = 1e200;
    big.m[2][2] = 1e200;
    let mut s = Sphere::create(Point3::ORIGIN, 1e200).unwrap();
    let before = s;
    assert_eq!(
        s.transform_by(&big).unwrap_err(),
        GeomError::InvalidArgument("argument matrix is invalid")
    );
    assert_eq!(s, before);
    let mut c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1e200).unwrap();
    assert!(c.transform_by(&big).is_err());
    let mut tiny = Matrix3::IDENTITY;
    tiny.m[0][0] = 1e-200;
    tiny.m[1][1] = 1e-200;
    let mut k = Circle2D::create_by_center(Point2::ORIGIN, 1e-200).unwrap();
    assert!(k.transform_by(&tiny).is_err());
    assert_eq!(k.radius(), 1e-200);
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
    let ring = Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap();
    assert!(ring.singularities_v().is_empty());
    let horn = Torus::create(Point3::ORIGIN, Vector3::Z, 2.0, 2.0).unwrap();
    assert_eq!(horn.singularities_v().as_slice(), &[PI]);
    assert!(
        horn.point_at(p2(1.0, PI))
            .unwrap()
            .distance_to(Point3::ORIGIN)
            < 1e-15
    );
    let spindle = Torus::create(Point3::ORIGIN, Vector3::Z, 1.0, 2.0).unwrap();
    let s = spindle.singularities_v();
    // cos v = −1/2: v = 2π/3 and 4π/3; both put every u on the axis.
    let want = [2.0 * PI / 3.0, 4.0 * PI / 3.0];
    for (got, want) in s.as_slice().iter().zip(want) {
        assert!((got - want).abs() < 1e-15);
        let q = spindle.point_at(p2(0.7, *got)).unwrap();
        assert!(q.x.hypot(q.y) < 1e-15);
    }
    assert_eq!(s.as_slice().len(), 2);
    assert_eq!(
        Surface::Torus(spindle).param_anomaly().singularities_v,
        spindle.singularities_v()
    );
}

/// An elliptical cylinder flattened to a strip has a zero `u` derivative along two generators.
#[test]
fn strip_singularities() {
    let du_at = |s: &EllipticalCylinder, u: f64| s.evaluate(p2(u, 0.4), 1).unwrap().du;
    let strip =
        EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 0.0).unwrap();
    assert_eq!(strip.singularities_u().as_slice(), &[0.0, PI]);
    for &u in strip.singularities_u().as_slice() {
        assert!(du_at(&strip, u).length() < 1e-15);
    }
    assert!(du_at(&strip, 1.0).length() > 1.0);
    let other =
        EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 0.0, 3.0).unwrap();
    assert_eq!(other.singularities_u().as_slice(), &[FRAC_PI_2, 1.5 * PI]);
    for &u in other.singularities_u().as_slice() {
        assert!(du_at(&other, u).length() < 1e-15);
    }
    assert_eq!(
        Surface::EllipticalCylinder(strip)
            .param_anomaly()
            .singularities_u,
        strip.singularities_u()
    );
    let full =
        EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0).unwrap();
    assert!(full.singularities_u().is_empty());
    let axis =
        EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 0.0, 0.0).unwrap();
    assert!(axis.singularities_u().is_empty());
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
    // that cell is positive, so only the enclosed-component probes find it.
    let c = 65.0 / 128.0;
    let surface = dipped_paraboloid(c, c);
    let h: f64 = (1.0 / 256.0) * (1.0 / 256.0);
    let plane = Plane::create(p3(0.0, 0.0, h), Vector3::Z).unwrap();
    let hits = plane.intersect_with_surface(&surface).unwrap();
    assert_eq!(hits.len(), 1, "{hits:?}");
    let SurfaceIntersection::Curve(Curve3D::Nurbs(curve)) = &hits.as_slice()[0] else {
        panic!("{:?}", hits.as_slice()[0])
    };
    // The section is the circle: check the fitted curve against it densely. The check bounds
    // two residuals separately and takes the worst of them — the radial residual (the offset
    // of the point's distance from the circle's centre from the radius 1/256) and the axial
    // residual (the height off the plane `z = h`) — rather than measuring the true distance
    // to the section. Those two residuals are what the assertion bounds: the worst of them
    // stays below 1e-6 at all 401 samples.
    let mut worst: f64 = 0.0;
    for k in 0..=400 {
        let t = k as f64 / 400.0;
        let p = curve.evaluate(t, 0).unwrap().point;
        let radial = ((p.x - c).powi(2) + (p.y - c).powi(2)).sqrt() - 1.0 / 256.0;
        worst = worst.max(radial.abs()).max((p.z - h).abs());
    }
    assert!(worst < 1e-6, "{worst:e}");
}

/// The section circle straddles the interior coarse grid line u = 0.5 (centre 0.501, radius
/// 0.005), crossing it twice inside one coarse edge: the cell to the right is probe-flagged
/// and refined, the cell to the left gets neither a probe hit nor a coarse sign change. The
/// refinement must propagate across the fine crossings on the shared edge, or the traced arc
/// ends on the interior grid edge and the closed section comes back as an open arc (plus
/// degenerate false closures of the single-edge chains left behind).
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

/// The plane `z = 0` touches the patch at the single point `(65/128, 65/128, 0)`: a
/// stationary zero of the residual with no sign change. Sampling cannot tell an isolated
/// contact from a near miss, so the section reports nothing (current choice; the façade
/// supports point results, so Fusion's behaviour here needs differential confirmation).
#[test]
#[ignore = "needs differential confirmation"]
fn point_contact_section_is_empty() {
    let surface = dipped_paraboloid(65.0 / 128.0, 65.0 / 128.0);
    let plane = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
    assert!(plane.intersect_with_surface(&surface).unwrap().is_empty());
}
