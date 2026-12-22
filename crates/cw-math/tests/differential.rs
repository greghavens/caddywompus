//! Regression tests for the behaviours recorded in `UNCERTAIN.md`.
//!
//! Each test was resolved against recorded reference evidence: most
//! are confirmed or confirmed-divergent (model kept) and run
//! un-pinned. The tests that remain `#[ignore]` cover items the recorded evidence could not
//! answer (UNCERTAIN.md items 20, 21, 26).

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
    // Confirmed: the reference equal-point tolerance is 1e-10 and the equal-vector tolerance
    // is 1e-12, and point equality's observable boundary is Euclidean distance <= the
    // equal-point tolerance, boundary inclusive. cw-math
    // computes that boundary as a sum-of-squared-differences comparison. Item 1.
    assert!(Point3::ORIGIN.is_equal_to(Point3::new(0.9e-10, 0.0, 0.0)));
    assert!(!Point3::ORIGIN.is_equal_to(Point3::new(1.1e-10, 0.0, 0.0)));
    assert!(Vector3::ZERO.is_equal_to(Vector3::new(0.9e-12, 0.0, 0.0)));
    assert!(!Vector3::ZERO.is_equal_to(Vector3::new(1.1e-12, 0.0, 0.0)));
    assert_eq!(Tolerance::GLOBAL, Tolerance::new(1e-10, 1e-12));
}

#[test]
fn vector_transform_ignores_translation() {
    // Confirmed for 3D: the reference 3D vector transform applies the linear part only. The
    // Vector2 assertions below are cw-math's contract — the 2D transform applies the linear
    // part only — kept as a local regression. Item 2.
    let mut v = Vector3::X;
    v.transform_by(&Matrix4::from_translation(Vector3::new(5.0, 6.0, 7.0)));
    assert_eq!(v, Vector3::X);
    let mut w = Vector2::X;
    w.transform_by(&Matrix3::from_translation(Vector2::new(5.0, 6.0)));
    assert_eq!(w, Vector2::X);
}

#[test]
fn matrix_transform_by_order() {
    // Confirmed: the reference transform returns the same composition order — self first, then
    // M ("apply T, then R" gives (0,1,0)); cw-math pre-multiplies self = M·self. Item 5.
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
    // Confirmed for Matrix4 only: row-major layout with the translation at cells 3/7/11.
    // The Matrix3 translation at cells 2/5 is cw-math's own
    // layout, kept as a local regression here — not part of the reference confirmation.
    // Item 6.
    let m = Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0)).as_array();
    assert_eq!((m[3], m[7], m[11]), (1.0, 2.0, 3.0));
    let n = Matrix3::from_translation(Vector2::new(1.0, 2.0)).as_array();
    assert_eq!((n[2], n[5]), (1.0, 2.0));
}

#[test]
fn matrix_cell_out_of_range() {
    // Divergent: for the recorded 3D cell operations the evidence records the observed
    // absence of a reported error for out-of-range cells;
    // cw-math rejects them with IndexOutOfRange on every matrix type — cw-math's own
    // rejection. The Matrix3 assertion is local cw-math (no 2D reference evidence). Item 7.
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
    // Divergent: in the reference, the regression's single bottom-row edit leaves equality
    // unchanged, and the regression's paired same-column deltas (+0.9e-12 and -0.9e-12 in
    // column 1) each compare equal on their own yet compare unequal together; cw-math's
    // per-cell rule agrees on the named single-cell edits outside the bottom row and diverges
    // in the tested bottom-row and paired same-column cases. Item 8.
    let mut b = Matrix4::IDENTITY;
    b.m[0][1] = 0.9e-12;
    assert!(Matrix4::IDENTITY.is_equal_to(&b));
    b.m[0][1] = 1.1e-12;
    assert!(!Matrix4::IDENTITY.is_equal_to(&b));
    // Two individually-tolerated deltas in one column: the per-cell rule accepts both; in the
    // reference the two compare unequal together even though each compares equal on its own.
    let mut c = Matrix4::IDENTITY;
    c.m[0][1] = 0.9e-12;
    c.m[2][1] = -0.9e-12;
    assert!(Matrix4::IDENTITY.is_equal_to(&c));
    // Bottom-row delta: cw-math's per-cell rule includes the bottom row and rejects this
    // delta; the recorded reference outcome is that this exact bottom-row-only edit leaves
    // equality unchanged.
    let mut d = Matrix4::IDENTITY;
    d.m[3][2] = 5.0e-12;
    assert!(!Matrix4::IDENTITY.is_equal_to(&d));
}

#[test]
fn matrix_singular_threshold() {
    // Divergent: for singular affine 3D matrices Fusion never rejects (invert returns the
    // inf/NaN cells and true); the |det| <= 1e-12 rejection is stricter. The zero-matrix 2D
    // assertion below is a local cw-math contract, not a reference read-back. Item 9.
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
    // Confirmed-divergent: the reference returns an alignment matrix mapping the from frame
    // onto the to frame and fails only on zero-length axes — a coplanar-but-nonzero frame yields
    // non-finite cells there — while cw-math returns
    // SingularMatrix; cw-math computes the matrix as M = M_to · inverse(M_from). Item 10.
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
    // Divergent: clockwise turns return negative angles in both (Fusion's angle convention
    // matches) but zero vectors THROW there; cw-math returns identity. Item 11.
    let m = Matrix3::rotate_to(Vector2::X, -Vector2::Y);
    assert!(m.transform_vector(Vector2::X).is_equal_to(-Vector2::Y));
    assert_eq!(
        Matrix3::rotate_to(Vector2::ZERO, Vector2::X),
        Matrix3::IDENTITY
    );
}

#[test]
fn rotation_with_zero_axis() {
    // Divergent: Fusion yields the exact identity rotation for a zero axis; the InvalidArgument("axis") rejection is stricter. Item 12.
    assert_eq!(
        Matrix4::rotation(1.0, Vector3::ZERO, Point3::ORIGIN),
        Err(MathError::InvalidArgument("axis"))
    );
}

#[test]
fn rotate_to_fallback_uses_unnormalised_from() {
    // Mechanism confirmed: antiparallel yields a π rotation about a perpendicular axis;
    // Fusion's exact perpendicular axis is not recoverable. Item 13.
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
    // Confirmed: every setter needs at least 2/3 values (points, vectors) or 9/16 (matrices),
    // ignores any extra values, and leaves the object unchanged when the slice is too short.
    // Item 3.
    let mut p = Point3::ORIGIN;
    assert_eq!(p.set_with_array(&[1.0, 2.0, 3.0, 4.0]), Ok(()));
    assert_eq!(p, Point3::new(1.0, 2.0, 3.0));
    assert!(p.set_with_array(&[7.0, 8.0]).is_err());
    assert_eq!(p, Point3::new(1.0, 2.0, 3.0));
    let mut q = Point2::ORIGIN;
    assert_eq!(q.set_with_array(&[5.0, 6.0, 7.0]), Ok(()));
    assert_eq!(q, Point2::new(5.0, 6.0));
    assert!(q.set_with_array(&[1.0]).is_err());
    assert_eq!(q, Point2::new(5.0, 6.0));
    let mut v = Vector2::ZERO;
    assert!(v.set_with_array(&[1.0]).is_err());
    assert_eq!(v, Vector2::ZERO);
    assert_eq!(v.set_with_array(&[1.0, 2.0, 3.0]), Ok(()));
    assert_eq!(v, Vector2::new(1.0, 2.0));
    let mut w = Vector3::ZERO;
    assert_eq!(w.set_with_array(&[1.0, 2.0, 3.0, 4.0]), Ok(()));
    assert_eq!(w, Vector3::new(1.0, 2.0, 3.0));

    // Recorded case: both matrix setters accept [0, 1, ..., 19] and keep the first 9 or 16
    // cells in row-major order, so cell (1, 0) reads 3 and 4 respectively.
    let twenty: Vec<f64> = (0..20).map(f64::from).collect();
    let mut m3 = Matrix3::IDENTITY;
    assert_eq!(m3.set_with_array(&twenty), Ok(()));
    assert_eq!(m3.as_array().to_vec(), twenty[..9].to_vec());
    assert_eq!(m3.get_cell(1, 0), Ok(3.0));
    let mut m4 = Matrix4::IDENTITY;
    assert_eq!(m4.set_with_array(&twenty), Ok(()));
    assert_eq!(m4.as_array().to_vec(), twenty[..16].to_vec());
    assert_eq!(m4.get_cell(1, 0), Ok(4.0));
    // Too short: rejected, matrix unchanged.
    assert!(m3.set_with_array(&twenty[..8]).is_err());
    assert_eq!(m3.get_cell(1, 0), Ok(3.0));
    assert!(m4.set_with_array(&twenty[..15]).is_err());
    assert_eq!(m4.get_cell(1, 0), Ok(4.0));
    // The standalone constructors keep their exact-size contract.
    assert!(Matrix3::from_array(&twenty[..10]).is_err());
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
    // Normalisation: a NaN length fails the equal-vector-tolerance guard, so the vector is
    // returned unchanged; an infinite length would pass the guard and scale the vector (an
    // infinite component becomes NaN via inf · 0, finite components are zeroed) — which is why
    // the storage claim above is asserted separately from this routine.
    let mut v = Vector3::new(f64::NAN, 0.0, 0.0);
    v.normalize();
    assert!(v.x.is_nan());
}

#[test]
fn bounding_box_corner_order() {
    // Confirmed for 3D: the reference 3D bounding-box constructor returns ordered corners
    // per axis so min <= max, and the 3D bound-setting entry points also return ordered
    // corners. The 2D constructor and setter re-ordering
    // below are cw-math's contract — the same per-axis rule, kept locally. Item 15.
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
    // Confirmed-divergent: contains is boundary-inclusive and admits points slightly beyond
    // the exact bounds; cw-math's exact rule = tol 0. The
    // touching-box intersects assertions below are cw-math's local contract — no reference
    // intersects outcome is recorded. Item 16.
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
    // Confirmed-divergent: the tested acceptance outcomes match the reference constructor —
    // the perpendicular and near-perpendicular width directions were accepted, the direction
    // further off a right angle than the accepted near-perpendicular one was rejected — and
    // so do the tested containment outcomes: the face point was contained, the point beyond
    // the bound was not. Two differences remain — the
    // reference's direction read-back is normalised (cw-math also squares the width up, which
    // can affect containment), and it accepts positive infinite dimensions while cw-math
    // rejects every non-finite size. Item 17.
    let c = Point3::ORIGIN;
    assert!(OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, 0.0, 1.0, 1.0).is_ok());
    assert!(OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, -1.0, 1.0, 1.0).is_err());
    // Non-finite sizes: cw-math rejects +inf and NaN where the reference accepts +inf.
    assert!(OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, f64::INFINITY, 1.0, 1.0).is_err());
    assert!(OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, f64::NAN, 1.0, 1.0).is_err());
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
    // Confirmed for 3D: the reference 3D point transform returns the transformed point divided
    // by its resulting w component; this Matrix4 fixture
    // (w = 2) returns the same divided coordinates in cw-math. The `w != 1` guard is a cw-math
    // implementation choice (dividing by 1 is identity). Item 14.
    let mut m = Matrix4::IDENTITY;
    m.m[3][3] = 2.0;
    assert_eq!(
        m.transform_point(Point3::new(2.0, 4.0, 6.0)),
        Point3::new(1.0, 2.0, 3.0)
    );
}

#[test]
fn evaluator_out_of_range_fails() {
    // Confirmed-divergent: cw-math's single-point and batch evaluations throw on the first
    // failing element, with run_batch stopping at that element, while the reference publishes
    // no output on failure and cw-math keeps the earlier successful
    // writes in the caller's slice (partial-write contract, pinned below). Empty batch succeeds.
    // Item 18.
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(1.0, 0.0, 0.0),
    };
    assert!(matches!(
        seg.point_at(1.5),
        Err(EvalError::ParameterOutOfRange { .. })
    ));
    // Sentinel outputs: element 0 succeeds and overwrites its sentinel; element 1 fails and
    // must leave its sentinel untouched. Both slots start at distinct NON-default points, so
    // a clear-to-default implementation would fail the second assertion.
    let mut out = [Point3::new(11.0, -2.0, 3.0), Point3::new(-4.0, 7.0, 1.0)];
    assert!(seg.points_at(&[0.5, 2.0], &mut out).is_err());
    assert!(out[0].is_equal_to(Point3::new(0.5, 0.0, 0.0)));
    assert!(out[1].is_equal_to(Point3::new(-4.0, 7.0, 1.0)));
    assert!(seg.points_at(&[], &mut []).is_ok());
}

#[test]
fn tangent_and_curvature_conventions() {
    // Divergent (tangent): Fusion's tangent output is unnormalised (the raw first derivative),
    // and a zero derivative is not an error; cw-math's unit tangent + Err(Degenerate) is
    // stricter. Curvature matches. Item 19.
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
#[ignore = "UNCERTAIN.md item 20: curve-length call paths unresolved; sign/overrun not recoverable"]
fn length_sign_and_overrun() {
    // PINNED: the 2D parameter-at-length clamps at bounded ends without error; the 3D path is unrecoverable. The observed difference is the
    // 2D clamp (bounded end returned with success) versus cw-math's Err on overrun; the
    // length sign convention stays unresolved separately. Item 20.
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
    // PINNED: tol <= 0 rejection matches Fusion, but the 9-point count is cw-math's own
    // sampler — Fusion's point count is not recoverable. Item 21.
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
    // Mechanism confirmed (parity open): exact sphere/umbilic parity is OPEN pending a
    // reference fixture (UNCERTAIN.md item 22). These sphere assertions are active local regressions of
    // cw-math's own convention: the +1/r value AND the umbilic max-tangent fallback (a sphere
    // is umbilic everywhere, so the max tangent must be the unit du). Item 22.
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 2.0,
    };
    let uv = Point2::new(0.3, 0.4);
    let c = s.curvature(uv).unwrap();
    assert!((c.max_curvature - 0.5).abs() < 1e-14);
    let d = s.evaluate(uv, 1).unwrap();
    assert!(c.max_tangent.is_equal_to(d.du.normalized()));
}

#[test]
fn iso_curve_flag_and_support() {
    // Confirmed-divergent (geometry evaluators only): Fusion's geometry surface evaluator ALWAYS
    // reports no iso curve; the face evaluator USES the flag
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
#[ignore = "UNCERTAIN.md item 26: generic degenerate-partials rule not recoverable"]
fn surface_normal_degeneracy_rule() {
    // PINNED: the recorded reference evidence is an invalid-parameter rejection of the
    // reference normal export; the generic-degeneracy rule
    // is not recoverable, and cw-math's relative-1e-12 du x dv rule is a design choice.
    // Item 26.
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
    // Divergent: Fusion's parameter-anomaly export ALWAYS emits size-2 arrays; a non-periodic
    // direction gets [0.0, 0.0]. cw-math's length-1 convention diverges. Item 24.
    assert_eq!(NOT_PERIODIC_ARRAY_LEN, 1);
    assert_eq!(Periodicity::to_fusion_array(None).1, 1);
}

#[test]
fn area_on_geometry_evaluator() {
    // Confirmed: the reference area export ALWAYS throws that area is only valid when the
    // evaluator is associated with a face — both report the
    // operation as unsupported on a generic evaluator; cw-math's error is Err(NotSupported).
    // Item 25.
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 1.0,
    };
    assert_eq!(s.area(), Err(EvalError::NotSupported));
}
