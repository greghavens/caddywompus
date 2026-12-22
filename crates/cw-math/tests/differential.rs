//! Regression tests for the behaviours recorded in `UNCERTAIN.md`.
//!
//! Each test was resolved against the decompiled Fusion bodies (December 2026 pass): most are
//! confirmed or confirmed-divergent (model kept) and run un-pinned. The tests that remain
//! `#[ignore]` cover items the static evidence could not answer (UNCERTAIN.md items 20, 21, 26).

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

#[test]
fn global_tolerance_is_never_changed() {
    // Confirmed: AcGeTol ctor (acge26 @0x1800_dcd50) sets equalPoint = 1e-10 / equalVector =
    // 1e-12; point equality is sum-of-squares <= equalPoint^2 (@0x1800_448a0). Item 1.
    assert!(Point3::ORIGIN.is_equal_to(Point3::new(0.9e-10, 0.0, 0.0)));
    assert!(!Point3::ORIGIN.is_equal_to(Point3::new(1.1e-10, 0.0, 0.0)));
    assert!(Vector3::ZERO.is_equal_to(Vector3::new(0.9e-12, 0.0, 0.0)));
    assert!(!Vector3::ZERO.is_equal_to(Vector3::new(1.1e-12, 0.0, 0.0)));
    assert_eq!(Tolerance::GLOBAL, Tolerance::new(1e-10, 1e-12));
}

#[test]
fn vector_transform_ignores_translation() {
    // Confirmed: AcGeVector3d::transformBy (acge26 @0x1800_4b6a0) applies the linear part only.
    // Item 2.
    let mut v = Vector3::X;
    v.transform_by(&Matrix4::from_translation(Vector3::new(5.0, 6.0, 7.0)));
    assert_eq!(v, Vector3::X);
    let mut w = Vector2::X;
    w.transform_by(&Matrix3::from_translation(Vector2::new(5.0, 6.0)));
    assert_eq!(w, Vector2::X);
}

#[test]
fn matrix_transform_by_order() {
    // Confirmed: Xl::Matrix3D::transformBy_raw (XLayer10 @0x1801_45590) pre-multiplies
    // self = M·self (assembly-verified). "Apply T, then R" gives (0,1,0). Item 5.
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
fn matrix_array_layout() {
    // Confirmed: row-major, cell (r, c) at offset r*32 + c*8, translation last
    // (XLayer10 @0x1801_43620 / @0x1801_43190). Item 6.
    let m = Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0)).as_array();
    assert_eq!((m[3], m[7], m[11]), (1.0, 2.0, 3.0));
    let n = Matrix3::from_translation(Vector2::new(1.0, 2.0)).as_array();
    assert_eq!((n[2], n[5]), (1.0, 2.0));
}

#[test]
fn matrix_cell_out_of_range() {
    // Divergent: Fusion never range-checks cells (unchecked arithmetic, XLayer10 @0x1801_44240);
    // IndexOutOfRange is cw-math's safe-Rust equivalent. Item 7.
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
fn matrix_is_equal_tolerance() {
    // Divergent: Fusion compares per-column squared norms over rows 0-2, skipping the bottom
    // row; cw-math's per-cell rule agrees on single-cell perturbations and diverges on
    // aggregation. Item 8.
    let mut b = Matrix4::IDENTITY;
    b.m[0][1] = 0.9e-12;
    assert!(Matrix4::IDENTITY.is_equal_to(&b));
    b.m[0][1] = 1.1e-12;
    assert!(!Matrix4::IDENTITY.is_equal_to(&b));
    // Two individually-tolerated deltas in one column: the per-cell rule accepts both;
    // Fusion's per-column squared norm (1.62e-24 > 1e-24) would reject.
    let mut c = Matrix4::IDENTITY;
    c.m[0][1] = 0.9e-12;
    c.m[2][1] = -0.9e-12;
    assert!(Matrix4::IDENTITY.is_equal_to(&c));
    // Bottom-row delta: cw-math's per-cell rule includes the bottom row, which Fusion skips.
    let mut d = Matrix4::IDENTITY;
    d.m[3][2] = 5.0e-12;
    assert!(!Matrix4::IDENTITY.is_equal_to(&d));
}

#[test]
fn matrix_singular_threshold() {
    // Divergent: Fusion never rejects singular matrices (invert returns the inf/NaN cells and
    // true, @0x1801_438e0 / @0x1800_3cb20); the |det| <= 1e-12 rejection is stricter. Item 9.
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
fn non_orthogonal_coordinate_systems() {
    // Confirmed: Fusion builds M = M_to · inverse(M_from) with the general inverse (@0x1800_3ea20)
    // and does not orthogonalise; caveat: Fusion fails only on zero-length axes. Item 10.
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
fn matrix2d_rotate_to_sign() {
    // Divergent: Fusion's angle convention matches (unsigned, negated when cross < 0,
    // @0x1801_42280) but zero vectors THROW there; cw-math returns identity. Item 11.
    let m = Matrix3::rotate_to(Vector2::X, -Vector2::Y);
    assert!(m.transform_vector(Vector2::X).is_equal_to(-Vector2::Y));
    assert_eq!(
        Matrix3::rotate_to(Vector2::ZERO, Vector2::X),
        Matrix3::IDENTITY
    );
}

#[test]
fn rotation_with_zero_axis() {
    // Divergent: Fusion's setToRotation has no zero-axis check and yields the exact identity
    // (@0x1800_3de10); the InvalidArgument("axis") rejection is stricter. Item 12.
    assert_eq!(
        Matrix4::rotation(1.0, Vector3::ZERO, Point3::ORIGIN),
        Err(MathError::InvalidArgument("axis"))
    );
}

#[test]
fn rotate_to_fallback_uses_unnormalised_from() {
    // Mechanism confirmed: antiparallel falls back to a perpendicular axis, normalised iff
    // |o| > 1e-12 (@0x1800_46110); Fusion's exact axis (gOrthoVector) is not recoverable. Item 13.
    let from = Vector3::new(0.01, 0.0, 0.1);
    let m = Matrix4::rotate_to(from, -from, None).unwrap();
    let axis = Vector3::new(0.1, 0.0, -0.01).normalized();
    assert!(m.is_equal_to_with(
        &Matrix4::rotation_about_unit_axis(std::f64::consts::PI, axis),
        Tolerance::new(0.0, 1e-15)
    ));
}

#[test]
fn set_with_array_lengths() {
    // Divergent: Fusion rejects only too-SHORT arrays (extra values ignored, @0x1801_44fd0 /
    // @0x1801_55000); cw-math also rejects too-long. Item 3.
    let mut p = Point3::ORIGIN;
    assert!(p.set_with_array(&[1.0, 2.0, 3.0, 4.0]).is_err());
    assert_eq!(p, Point3::ORIGIN);
    let mut v = Vector2::ZERO;
    assert!(v.set_with_array(&[1.0]).is_err());
    assert!(Matrix4::from_array(&[0.0; 17]).is_err());
}

#[test]
fn non_finite_inputs_are_stored() {
    // Confirmed: storage preserves non-finite coordinates as given, both infinities included;
    // normalisation is a separate operation. Item 4.
    let p = Point3::new(f64::NAN, f64::INFINITY, f64::NEG_INFINITY);
    assert!(p.x.is_nan());
    assert!(p.y.is_infinite() && p.y > 0.0);
    assert!(p.z.is_infinite() && p.z < 0.0);
    // Normalisation: a NaN length fails the |v| > equalVector guard, so the vector is returned
    // unchanged; an infinite length would pass the guard and scale the vector (an infinite
    // component becomes NaN via inf · 0, finite components are zeroed) — which is why the
    // storage claim above is asserted separately from this routine.
    let mut v = Vector3::new(f64::NAN, 0.0, 0.0);
    v.normalize();
    assert!(v.x.is_nan());
}

#[test]
fn bounding_box_corner_order() {
    // Confirmed: Ns::BBox(min, max) ctor (NsTypes10 @0x1800_d97d0) swaps per axis; setters
    // re-order too (@0x1800_d6ab0). Item 15.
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
fn bounding_box_3d_boundaries() {
    // Confirmed-divergent: contains is boundary-inclusive (@0x1800_da280) but Fusion applies an
    // outer tolerance (DAT_1801_c8aa8, value not recoverable); cw-math's exact rule = tol 0.
    // intersects = !isDisjoint (@0x1801_1d900 / @0x1800_d8380). Item 16.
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
fn oriented_box_rules() {
    // Confirmed-divergent: all acceptance rules match the reference constructor, with two
    // differences — the reference normalises both directions before storing them (cw-math also
    // squares the width up, which can affect containment), and it accepts positive infinite
    // dimensions while cw-math rejects every non-finite size. Item 17.
    let c = Point3::ORIGIN;
    assert!(OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, 0.0, 1.0, 1.0).is_ok());
    assert!(OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, -1.0, 1.0, 1.0).is_err());
    // Non-finite sizes: cw-math rejects +inf and NaN where the reference accepts +inf.
    assert!(
        OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, f64::INFINITY, 1.0, 1.0).is_err()
    );
    assert!(
        OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, f64::NAN, 1.0, 1.0).is_err()
    );
    assert!(
        OrientedBoundingBox3::new(c, Vector3::X, Vector3::new(1e-13, 1.0, 0.0), 1.0, 1.0, 1.0)
            .is_ok()
    );
    assert!(
        OrientedBoundingBox3::new(c, Vector3::X, Vector3::new(1e-11, 1.0, 0.0), 1.0, 1.0, 1.0)
            .is_err()
    );
    // Accepted near-perpendicular pair: read-back is squared up to exactly (0,1,0), and the
    // squaring affects containment too — with the raw width direction (1e-13, 1, 0) the width
    // plane at (0.4, 0.5, 0.2) would read 0.5 + 4e-14 > 0.5 and exclude the point; squared up,
    // the projection is exactly 0.5 and the point is contained.
    let sq = OrientedBoundingBox3::new(c, Vector3::X, Vector3::new(1e-13, 1.0, 0.0), 1.0, 1.0, 1.0)
        .unwrap();
    assert_eq!(sq.width_direction(), Vector3::Y);
    assert!(sq.contains(Point3::new(0.4, 0.5, 0.2)));
    let b = OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, 2.0, 2.0, 2.0).unwrap();
    assert!(b.contains(Point3::new(1.0, 0.0, 0.0)));
    assert!(!b.contains(Point3::new(1.0 + 1e-12, 0.0, 0.0)));
}

#[test]
fn projective_point_transform() {
    // Confirmed: AcGePoint3d::transformBy (acge26 @0x1800_440b0) divides by the resulting w;
    // cw-math's `w != 1` guard is the same behaviour. Item 14.
    let mut m = Matrix4::IDENTITY;
    m.m[3][3] = 2.0;
    assert_eq!(
        m.transform_point(Point3::new(2.0, 4.0, 6.0)),
        Point3::new(1.0, 2.0, 3.0)
    );
}

#[test]
fn evaluator_out_of_range_fails() {
    // Confirmed: single-point and batch bodies throw on the first failing element; empty batch
    // succeeds. The batch contract cw-math chooses: successful results are written directly
    // into the caller's slice, so earlier writes remain observable on failure. Item 18.
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(1.0, 0.0, 0.0),
    };
    assert!(matches!(
        seg.point_at(1.5),
        Err(EvalError::ParameterOutOfRange { .. })
    ));
    // Sentinel outputs: element 0 succeeds and overwrites its sentinel; element 1 fails and
    // leaves its sentinel untouched.
    let mut out = [Point3::ORIGIN; 2];
    assert!(seg.points_at(&[0.5, 2.0], &mut out).is_err());
    assert!(out[0].is_equal_to(Point3::new(0.5, 0.0, 0.0)));
    assert!(out[1].is_equal_to(Point3::ORIGIN));
    assert!(seg.points_at(&[], &mut []).is_ok());
}

#[test]
fn tangent_and_curvature_conventions() {
    // Divergent (tangent): Fusion returns the RAW derivative, no normalisation, no zero error
    // (@0x1801_28790 / @0x1801_2c5e0); cw-math's unit tangent + Err(Degenerate) is stricter.
    // Curvature matches. Item 19.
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
#[ignore = "UNCERTAIN.md item 20: AcGeCurve::length is virtual dispatch; sign/overrun not recoverable"]
fn length_sign_and_overrun() {
    // PINNED: 2D getParameterAtLength (@0x1801_27110) clamps at bounded ends without error and
    // implies a signed length; 3D (@0x1801_2b030) delegates to an unrecoverable virtual. The
    // cw-math contract (never negative, Err on overrun) likely diverges from Fusion's 2D path.
    // Item 20.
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
#[ignore = "UNCERTAIN.md item 21: Fusion stroke point count depends on kernel sampling, not recoverable"]
fn strokes_point_counts() {
    // PINNED: tol <= 0 rejection matches Fusion ("invalid argument tolerance", @0x1801_2c2a0 /
    // @0x1801_28450), but the 9-point count is cw-math's own sampler — Fusion's depends on
    // AcGeCurve::getSamplePoints (virtual). Item 21.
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
fn surface_curvature_sign() {
    // Confirmed-divergent (mechanism): the reference core requests the normal through surface
    // evaluation and negates the normal-curvature quotient; exact sphere/umbilic parity is OPEN
    // pending a reference fixture. This sphere assertion is kept as a local regression of
    // cw-math's own convention. Item 22.
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 2.0,
    };
    let c = s.curvature(Point2::new(0.3, 0.4)).unwrap();
    assert!((c.max_curvature - 0.5).abs() < 1e-14);
}

#[test]
fn iso_curve_flag_and_support() {
    // Confirmed-divergent (geometry evaluators only): Fusion's geometry surface evaluator ALWAYS
    // reports no iso curve; the face evaluator is a separate implementation that USES the flag
    // (trimmed pieces, can be several). cw-math's true→U mapping agrees with the face behaviour;
    // its untrimmed IsoCurve on geometry is the extension. Item 23.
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
#[ignore = "UNCERTAIN.md item 26: Fusion delegates to the surface's own evalPoint; generic degenerate-partials rule not recoverable"]
fn surface_normal_degeneracy_rule() {
    // PINNED: Fusion's getNormalAtParameter (@0x1801_5bfc0) delegates to the surface's own
    // evalPoint — no generic du x dv tolerance rule observed; the relative-1e-12 rule is a
    // cw-math design choice. Item 26.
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
fn param_anomaly_array_length() {
    // Divergent: Fusion's getParamAnomaly (@0x1801_5cda0) ALWAYS emits size-2 arrays; a
    // non-periodic direction gets [0.0, 0.0]. cw-math's length-1 convention diverges. Item 24.
    assert_eq!(NOT_PERIODIC_ARRAY_LEN, 1);
    assert_eq!(Periodicity::to_fusion_array(None).1, 1);
}

#[test]
fn area_on_geometry_evaluator() {
    // Confirmed: area_raw (@0x1801_5a4d0) ALWAYS throws "area is only valid when it's associated
    // with BRepFace" — same contract as cw-math's Err(NotSupported). Item 25.
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 1.0,
    };
    assert_eq!(s.area(), Err(EvalError::NotSupported));
}
