//! Behaviour chosen where Fusion's exact behaviour is not yet confirmed.
//!
//! Each test pins the behaviour this crate currently implements and describes what to compare
//! against Fusion. They are ignored until a differential run confirms or corrects them; see
//! `UNCERTAIN.md` for the list.

mod common;

use common::{Circle2, Cylinder, Helix3, Segment3, Sphere};
use cw_math::eval::{
    CurveEvaluator, EvalError, IsoCurve, IsoDirection, NOT_PERIODIC_ARRAY_LEN, Periodicity,
    SURFACE_NORMAL_RELATIVE_TOLERANCE, SurfaceEvaluator, iso_direction_from_flag, surface_normal,
};
use cw_math::{
    BoundingBox2, BoundingBox3, MathError, Matrix3, Matrix4, OrientedBoundingBox3, Point2, Point3,
    Tolerance, Vector2, Vector3,
};

const WHY: &str = "needs differential confirmation";

#[test]
#[ignore = "needs differential confirmation"]
fn global_tolerance_is_never_changed() {
    // Fusion: compare Point3D.isEqualTo for offsets 0.9e-10 and 1.1e-10 cm, and Vector3D.isEqualTo
    // for 0.9e-12 / 1.1e-12, to confirm the defaults are in force at run time.
    let _ = WHY;
    assert!(Point3::ORIGIN.is_equal_to(Point3::new(0.9e-10, 0.0, 0.0)));
    assert!(!Point3::ORIGIN.is_equal_to(Point3::new(1.1e-10, 0.0, 0.0)));
    assert!(Vector3::ZERO.is_equal_to(Vector3::new(0.9e-12, 0.0, 0.0)));
    assert!(!Vector3::ZERO.is_equal_to(Vector3::new(1.1e-12, 0.0, 0.0)));
    assert_eq!(Tolerance::GLOBAL, Tolerance::new(1e-10, 1e-12));
}

#[test]
#[ignore = "needs differential confirmation"]
fn vector_transform_ignores_translation() {
    // Fusion: Vector3D(1,0,0).transformBy(pure translation (5,6,7)) should stay (1,0,0).
    let mut v = Vector3::X;
    v.transform_by(&Matrix4::from_translation(Vector3::new(5.0, 6.0, 7.0)));
    assert_eq!(v, Vector3::X);
    let mut w = Vector2::X;
    w.transform_by(&Matrix3::from_translation(Vector2::new(5.0, 6.0)));
    assert_eq!(w, Vector2::X);
}

#[test]
#[ignore = "needs differential confirmation"]
fn matrix_transform_by_order() {
    // Fusion: T = translation (1,0,0), R = rotation 90° about Z; T.transformBy(R); transform the
    // origin. "Apply T, then R" gives (0,1,0); the other order gives (1,0,0).
    let mut m = Matrix4::from_translation(Vector3::X);
    m.transform_by(
        &Matrix4::rotation(std::f64::consts::FRAC_PI_2, Vector3::Z, Point3::ORIGIN).unwrap(),
    );
    assert!(
        m.transform_point(Point3::ORIGIN)
            .is_equal_to(Point3::new(0.0, 1.0, 0.0))
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn matrix_array_layout() {
    // Fusion: Matrix3D with translation (1,2,3): asArray() should be row-major with the
    // translation at indices 3, 7, 11; Matrix2D translation at indices 2, 5.
    let m = Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0)).as_array();
    assert_eq!((m[3], m[7], m[11]), (1.0, 2.0, 3.0));
    let n = Matrix3::from_translation(Vector2::new(1.0, 2.0)).as_array();
    assert_eq!((n[2], n[5]), (1.0, 2.0));
}

#[test]
#[ignore = "needs differential confirmation"]
fn matrix_cell_out_of_range() {
    // Fusion: getCell(4, 0) / setCell(-1, 0, 1) on Matrix3D and getCell(3, 0) on Matrix2D:
    // record return value and getLastError.
    assert!(matches!(
        Matrix4::IDENTITY.get_cell(4, 0),
        Err(MathError::IndexOutOfRange { .. })
    ));
    assert!(matches!(
        Matrix3::IDENTITY.get_cell(3, 0),
        Err(MathError::IndexOutOfRange { .. })
    ));
}

#[test]
#[ignore = "needs differential confirmation"]
fn matrix_is_equal_tolerance() {
    // Fusion: identity vs identity with one cell perturbed by 0.9e-12, 1.1e-12, 1e-11, 1e-10.
    let mut b = Matrix4::IDENTITY;
    b.m[0][1] = 0.9e-12;
    assert!(Matrix4::IDENTITY.is_equal_to(&b));
    b.m[0][1] = 1.1e-12;
    assert!(!Matrix4::IDENTITY.is_equal_to(&b));
}

#[test]
#[ignore = "needs differential confirmation"]
fn matrix_singular_threshold() {
    // Fusion: invert diag(s, s, s, 1) for s = 1e-3, 1e-4, 1e-5; record which fail.
    let diag = |s: f64| {
        let mut m = Matrix4::IDENTITY;
        (m.m[0][0], m.m[1][1], m.m[2][2]) = (s, s, s);
        m
    };
    assert!(diag(1e-3).inverse().is_ok());
    assert!(diag(1e-4).inverse().is_err());
    assert_eq!(
        Matrix3::from_rows([[0.0; 3]; 3]).inverse(),
        Err(MathError::SingularMatrix)
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn non_orthogonal_coordinate_systems() {
    // Fusion: setWithCoordinateSystem with x=(1,0,0), y=(1,1,0), z=(0,0,2); read back with
    // getAsCoordinateSystem and asArray. Then setToAlignCoordinateSystems with the same "from"
    // frame to the world frame and transform (1,1,0).
    let m = Matrix4::from_coordinate_system(
        Point3::ORIGIN,
        Vector3::X,
        Vector3::new(1.0, 1.0, 0.0),
        Vector3::Z * 2.0,
    );
    assert_eq!(m.get_as_coordinate_system().2, Vector3::new(1.0, 1.0, 0.0));
    let a = Matrix4::align_coordinate_systems(
        Point3::ORIGIN,
        Vector3::X,
        Vector3::new(1.0, 1.0, 0.0),
        Vector3::Z * 2.0,
        Point3::ORIGIN,
        Vector3::X,
        Vector3::Y,
        Vector3::Z,
    )
    .unwrap();
    assert!(
        a.transform_point(Point3::new(1.0, 1.0, 0.0))
            .is_equal_to(Point3::new(0.0, 1.0, 0.0))
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn matrix2d_rotate_to_sign() {
    // Fusion: Matrix2D.setToRotateTo((1,0), (0,-1)) then transform (1,0): expect (0,-1).
    // Also setToRotateTo((0,0), (1,0)): record result and getLastError.
    let m = Matrix3::rotate_to(Vector2::X, -Vector2::Y);
    assert!(m.transform_vector(Vector2::X).is_equal_to(-Vector2::Y));
    assert_eq!(
        Matrix3::rotate_to(Vector2::ZERO, Vector2::X),
        Matrix3::IDENTITY
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn rotation_with_zero_axis() {
    // Fusion: Matrix3D.setToRotation(1.0, Vector3D(0,0,0), origin): record result.
    assert_eq!(
        Matrix4::rotation(1.0, Vector3::ZERO, Point3::ORIGIN),
        Err(MathError::InvalidArgument("axis"))
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn rotate_to_fallback_uses_unnormalised_from() {
    // Fusion: setToRotateTo(from=(0.01,0,0.1), to=-from, no axis): the default perpendicular is
    // chosen from the raw components ((0.1,0,-0.01) here) rather than the unit vector
    // ((0,0.0995,0)); read the matrix.
    let from = Vector3::new(0.01, 0.0, 0.1);
    let m = Matrix4::rotate_to(from, -from, None).unwrap();
    let axis = Vector3::new(0.1, 0.0, -0.01).normalized();
    assert!(m.is_equal_to_with(
        &Matrix4::rotation_about_unit_axis(std::f64::consts::PI, axis),
        Tolerance::new(0.0, 1e-15)
    ));
}

#[test]
#[ignore = "needs differential confirmation"]
fn set_with_array_lengths() {
    // Fusion: Point3D.setWithArray([1,2,3,4]), Vector2D.setWithArray([1]), Matrix3D.setWithArray
    // with 17 values: record result and object state.
    let mut p = Point3::ORIGIN;
    assert!(p.set_with_array(&[1.0, 2.0, 3.0, 4.0]).is_err());
    assert_eq!(p, Point3::ORIGIN);
    let mut v = Vector2::ZERO;
    assert!(v.set_with_array(&[1.0]).is_err());
    assert!(Matrix4::from_array(&[0.0; 17]).is_err());
}

#[test]
#[ignore = "needs differential confirmation"]
fn non_finite_inputs_are_stored() {
    // Fusion: Point3D.create(NaN, inf, -inf), Vector3D.create(NaN,0,0).normalize(); record.
    let p = Point3::new(f64::NAN, f64::INFINITY, f64::NEG_INFINITY);
    assert!(p.x.is_nan());
    let mut v = Vector3::new(f64::NAN, 0.0, 0.0);
    v.normalize();
    assert!(v.x.is_nan());
}

#[test]
#[ignore = "needs differential confirmation"]
fn bounding_box_corner_order() {
    // Fusion: BoundingBox3D.create((1,0,5), (0,1,2)); read minPoint/maxPoint. Then set
    // minPoint to (2,0,0) and read both again.
    let b = BoundingBox3::new(Point3::new(1.0, 0.0, 5.0), Point3::new(0.0, 1.0, 2.0));
    assert_eq!(
        (b.min, b.max),
        (Point3::new(0.0, 0.0, 2.0), Point3::new(1.0, 1.0, 5.0))
    );
    let mut c = BoundingBox2::new(Point2::ORIGIN, Point2::new(1.0, 1.0));
    c.set_min_point(Point2::new(2.0, 0.0));
    assert_eq!(
        (c.min, c.max),
        (Point2::new(1.0, 0.0), Point2::new(2.0, 1.0))
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn bounding_box_3d_boundaries() {
    // Fusion: BoundingBox3D (0,0,0)-(1,1,1): contains((1,1,1)), contains((1+1e-12,0,0));
    // intersects with a box starting at x=1 (touching) and at x=1+1e-12.
    let b = BoundingBox3::new(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0));
    assert!(b.contains(Point3::new(1.0, 1.0, 1.0)));
    assert!(!b.contains(Point3::new(1.0 + 1e-12, 0.0, 0.0)));
    assert!(b.intersects(&BoundingBox3::new(
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(2.0, 1.0, 1.0)
    )));
    assert!(!b.intersects(&BoundingBox3::new(
        Point3::new(1.0 + 1e-12, 0.0, 0.0),
        Point3::new(2.0, 1.0, 1.0)
    )));
}

#[test]
#[ignore = "needs differential confirmation"]
fn oriented_box_rules() {
    // Fusion: OrientedBoundingBox3D.create with sizes 0 and -1; with width direction
    // (1e-13,1,0) and (1e-11,1,0) against length (1,0,0); contains() on a face point and 1e-12
    // outside it.
    let c = Point3::ORIGIN;
    assert!(OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, 0.0, 1.0, 1.0).is_ok());
    assert!(OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, -1.0, 1.0, 1.0).is_err());
    assert!(
        OrientedBoundingBox3::new(c, Vector3::X, Vector3::new(1e-13, 1.0, 0.0), 1.0, 1.0, 1.0)
            .is_ok()
    );
    assert!(
        OrientedBoundingBox3::new(c, Vector3::X, Vector3::new(1e-11, 1.0, 0.0), 1.0, 1.0, 1.0)
            .is_err()
    );
    // Accepted nearly perpendicular directions are squared up: widthDirection reads back as
    // exactly (0,1,0) here.
    let sq = OrientedBoundingBox3::new(c, Vector3::X, Vector3::new(1e-13, 1.0, 0.0), 1.0, 1.0, 1.0)
        .unwrap();
    assert_eq!(sq.width_direction(), Vector3::Y);
    let b = OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, 2.0, 2.0, 2.0).unwrap();
    assert!(b.contains(Point3::new(1.0, 0.0, 0.0)));
    assert!(!b.contains(Point3::new(1.0 + 1e-12, 0.0, 0.0)));
}

#[test]
#[ignore = "needs differential confirmation"]
fn projective_point_transform() {
    // Fusion: Matrix3D with cell (3,3) = 2; Point3D(2,4,6).transformBy: divided by w or not.
    let mut m = Matrix4::IDENTITY;
    m.m[3][3] = 2.0;
    assert_eq!(
        m.transform_point(Point3::new(2.0, 4.0, 6.0)),
        Point3::new(1.0, 2.0, 3.0)
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn evaluator_out_of_range_fails() {
    // Fusion: Line3D (0,0,0)-(1,0,0) evaluator: getPointAtParameter(1.5) and (-0.5); fail or
    // extrapolate. Also a batch [0, 2] (all fail, or partial) and an empty batch.
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(1.0, 0.0, 0.0),
    };
    assert!(matches!(
        seg.point_at(1.5),
        Err(EvalError::ParameterOutOfRange { .. })
    ));
    let mut out = [Point3::ORIGIN; 2];
    assert!(seg.points_at(&[0.0, 2.0], &mut out).is_err());
    assert!(seg.points_at(&[], &mut []).is_ok());
}

#[test]
#[ignore = "needs differential confirmation"]
fn tangent_and_curvature_conventions() {
    // Fusion: Circle2D radius 2: getTangent(0) length (1 vs 2), getCurvature(0) direction length
    // and sign; Line2D getCurvature: direction and curvature; a degenerate (zero-length)
    // derivative: result.
    let c = Circle2 {
        center: Point2::ORIGIN,
        radius: 2.0,
    };
    assert!((c.tangent(0.0).unwrap().length() - 1.0).abs() < 1e-15);
    let (dir, k) = c.curvature(0.0).unwrap();
    assert!((dir.length() - 1.0).abs() < 1e-15 && (k - 0.5).abs() < 1e-15);
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(1.0, 0.0, 0.0),
    };
    assert_eq!(seg.curvature(0.5), Ok((Vector3::ZERO, 0.0)));
    let degenerate = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::ORIGIN,
    };
    assert_eq!(degenerate.tangent(0.5), Err(EvalError::Degenerate));
}

#[test]
#[ignore = "needs differential confirmation"]
fn length_sign_and_overrun() {
    // Fusion: getLengthAtParameter(1, 0) on a curve (negative or positive), and
    // getParameterAtLength running past the end (fail, clamp or extrapolate).
    let h = Helix3 {
        radius: 1.0,
        rise_per_radian: 0.0,
        turns: 1.0,
    };
    assert!(h.length_between(1.0, 0.0).unwrap() > 0.0);
    assert!(matches!(
        h.parameter_at_length(0.0, 100.0),
        Err(EvalError::ParameterOutOfRange { .. })
    ));
}

#[test]
#[ignore = "needs differential confirmation"]
fn strokes_point_counts() {
    // Fusion: Circle2D radius 1 getStrokes(0, 2π, tol) for tol 1e-1..1e-5: compare point counts
    // and coordinates; tolerance 0 accepted or rejected.
    let c = Circle2 {
        center: Point2::ORIGIN,
        radius: 1.0,
    };
    let mut pts = Vec::new();
    c.strokes(0.0, std::f64::consts::TAU, 1e-1, &mut pts)
        .unwrap();
    assert_eq!(pts.len(), 9);
    assert_eq!(
        c.strokes(0.0, 1.0, 0.0, &mut pts),
        Err(EvalError::InvalidTolerance)
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn surface_curvature_sign() {
    // Fusion: Sphere radius 2 evaluator getCurvature at (0.3, 0.4): sign of max/min curvature
    // (+0.5 expected here) and which principal direction is reported first.
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 2.0,
    };
    let c = s.curvature(Point2::new(0.3, 0.4)).unwrap();
    assert!((c.max_curvature - 0.5).abs() < 1e-14);
}

#[test]
#[ignore = "needs differential confirmation"]
fn iso_curve_flag_and_support() {
    // Fusion: Cylinder evaluator getIsoCurve(0.5, true): fails, or returns a circle (V fixed)
    // or a line (U fixed). Here: a circle of radius 3 at height 0.5.
    assert_eq!(iso_direction_from_flag(true), IsoDirection::U);
    let cyl = Cylinder { radius: 3.0 };
    let iso = IsoCurve::new(&cyl, 0.5, iso_direction_from_flag(true)).unwrap();
    assert!(iso.is_periodic());
    let p = iso.point_at(0.0).unwrap();
    assert!(p.is_equal_to(Point3::new(3.0, 0.0, 0.5)));
    let mut spans = Vec::new();
    cyl.iso_curve_spans(0.5, iso_direction_from_flag(true), &mut spans)
        .unwrap();
    assert_eq!(spans.len(), 1);
}

#[test]
#[ignore = "needs differential confirmation"]
fn surface_normal_degeneracy_rule() {
    // Fusion: Sphere geometry evaluator getNormalAtParameter at a pole (0, π/2), and a plane
    // built so its partials are 1e-7 long: fails, or returns the limit normal / +Z. Here the
    // normal fails only when the partials are parallel within a relative 1e-12 or one is zero.
    assert_eq!(SURFACE_NORMAL_RELATIVE_TOLERANCE, 1e-12);
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 1.0,
    };
    let pole = s.normal_at_parameter(Point2::new(0.0, std::f64::consts::FRAC_PI_2));
    assert!(
        pole.unwrap()
            .is_equal_to_with(Vector3::Z, Tolerance::new(0.0, 1e-15))
    );
    assert_eq!(
        surface_normal(Vector3::X * 1e-7, Vector3::Y * 1e-7),
        Ok(Vector3::Z)
    );
    assert_eq!(
        surface_normal(Vector3::ZERO, Vector3::Y),
        Err(EvalError::Degenerate)
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn param_anomaly_array_length() {
    // Fusion: Plane evaluator getParamAnomaly: length of periodicityU when not periodic.
    assert_eq!(NOT_PERIODIC_ARRAY_LEN, 1);
    assert_eq!(Periodicity::to_fusion_array(None).1, 1);
}

#[test]
#[ignore = "needs differential confirmation"]
fn area_on_geometry_evaluator() {
    // Fusion: Sphere geometry evaluator area(): fails or returns 4πr².
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 1.0,
    };
    assert_eq!(s.area(), Err(EvalError::NotSupported));
}
