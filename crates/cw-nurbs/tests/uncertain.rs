//! Behaviour chosen where Fusion's exact behaviour is not yet confirmed.
//!
//! Each test pins what this crate currently does and says what to compare against Fusion.
//! They are ignored until a differential run confirms or corrects them; see `UNCERTAIN.md`.

mod common;

use std::f64::consts::{FRAC_1_SQRT_2, TAU};

use common::{p2, p3};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Matrix4, Point2, Point3, Vector2};
use cw_nurbs::policy::{self, MAX_DEGREE};
use cw_nurbs::{
    NurbsCurve2, NurbsCurve3, NurbsError, NurbsSurface, NurbsSurfaceProperties as Props, convert,
};

const BAD_KNOTS: NurbsError = NurbsError::InvalidArgument("knots");

fn line_pts() -> [Point3; 3] {
    [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(2.0, 1.0, 0.0)]
}

#[test]
fn knot_count_must_be_exact() {
    // Confirmed: Fusion refuses a non-periodic count mismatch (knots != N + 1 + degree) with
    // "invalid argument controlPoints"; this crate refuses it with "knots". 3 points, degree 2
    // need 6 knots; 5 and 7 are refused, 6 accepted.
    let k7 = [0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0];
    assert_eq!(
        NurbsCurve3::create_non_rational(&line_pts(), 2, &k7, false).unwrap_err(),
        BAD_KNOTS
    );
    assert!(NurbsCurve3::create_non_rational(&line_pts(), 2, &k7[..5], false).is_err());
    assert!(
        NurbsCurve3::create_non_rational(&line_pts(), 2, &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false)
            .is_ok()
    );
}

#[test]
fn knot_multiplicity_limit_is_degree_plus_one() {
    // Confirmed: Fusion enforces NO multiplicity, monotonicity or gap rule at construction —
    // an interior knot of multiplicity 3 at degree 1, decreasing knots and subnormal gaps are
    // all accepted there. This crate guards them (the basis recurrence divides by the gaps).
    let pts = [
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(2.0, 0.0, 0.0),
        p3(3.0, 0.0, 0.0),
    ];
    let ok = [0.0, 0.0, 0.5, 0.5, 1.0, 1.0];
    assert!(NurbsCurve3::create_non_rational(&pts, 1, &ok, false).is_ok());
    let pts5 = [pts[0], pts[1], pts[2], pts[3], p3(4.0, 0.0, 0.0)];
    let bad = [0.0, 0.0, 0.5, 0.5, 0.5, 1.0, 1.0];
    assert_eq!(
        NurbsCurve3::create_non_rational(&pts5, 1, &bad, false).unwrap_err(),
        BAD_KNOTS
    );
    assert_eq!(policy::max_knot_multiplicity(3), 4);
    // Knots 1e-310 apart (a subnormal gap) are refused here, accepted by Fusion.
    assert_eq!(
        NurbsCurve3::create_non_rational(&pts[..2], 1, &[0.0, 0.0, 1e-310, 1e-310], false)
            .unwrap_err(),
        BAD_KNOTS
    );
}

#[test]
fn degree_range() {
    // Confirmed: Fusion refuses only degree < 1 ("invalid argument degree"); there is no upper
    // bound and no degree-vs-point-count check. This crate keeps MAX_DEGREE = 25 and the
    // degree-below-N rule as local policy.
    assert_eq!(policy::MIN_DEGREE, 1);
    assert_eq!(MAX_DEGREE, 25);
    let n = 27;
    let pts: Vec<Point3> = (0..n).map(|i| p3(i as f64, 0.0, 0.0)).collect();
    let k25 = cw_nurbs::basis::clamped_uniform_knots(25, n);
    assert!(NurbsCurve3::create_non_rational(&pts, 25, &k25, false).is_ok());
    let k26 = cw_nurbs::basis::clamped_uniform_knots(26, n);
    assert_eq!(
        NurbsCurve3::create_non_rational(&pts, 26, &k26, false).unwrap_err(),
        NurbsError::InvalidArgument("degree")
    );
}

#[test]
fn non_positive_weights_are_rejected() {
    // Confirmed: Fusion never inspects weight VALUES at construction (only count == N and
    // type); zero, negative, NaN, infinite and extreme-ratio weights are accepted there.
    // This crate keeps the finiteness/positivity/ratio guards as local policy.
    let k = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    for w in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_eq!(
            NurbsCurve3::create_rational(&line_pts(), 2, &k, &[1.0, w, 1.0], false).unwrap_err(),
            NurbsError::InvalidArgument("weights")
        );
    }
    // Weights 1e-160 and 1e160 (ratio above 1e300) are refused here, accepted by Fusion.
    assert_eq!(
        NurbsCurve3::create_rational(&line_pts(), 2, &k, &[1e-160, 1.0, 1e160], false).unwrap_err(),
        NurbsError::InvalidArgument("weights")
    );
}

#[test]
fn non_finite_control_points_are_rejected() {
    // Confirmed: Fusion checks only that the array exists and every element is a non-null
    // Point3D; coordinates are copied verbatim (NaN/inf accepted, no minimum count). This
    // crate keeps the finiteness and N >= 2 guards as local policy.
    let pts = [p3(0.0, 0.0, 0.0), p3(f64::INFINITY, 0.0, 0.0)];
    assert_eq!(
        NurbsCurve3::create_non_rational(&pts, 1, &[0.0, 0.0, 1.0, 1.0], false).unwrap_err(),
        NurbsError::InvalidArgument("controlPoints")
    );
}

#[test]
fn non_rational_get_data_and_set_weights() {
    // Confirmed: getData on a non-rational curve reports an empty weights array; set with
    // isRational = false never reads the weights argument (a wrong-length array is fine, no
    // error); createRational with all weights 1 is rational because rationality is a stored
    // flag set from weights presence, not from the weight values.
    let k = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let mut c = NurbsCurve3::create_non_rational(&line_pts(), 2, &k, false).unwrap();
    assert!(c.get_data().weights.is_empty());
    const { assert!(policy::SET_IGNORES_WEIGHTS_WHEN_NON_RATIONAL) };
    c.set(&line_pts(), 2, &k, false, &[2.0, 2.0], false)
        .unwrap();
    assert!(!c.is_rational());
    let r = NurbsCurve3::create_rational(&line_pts(), 2, &k, &[1.0; 3], false).unwrap();
    const { assert!(policy::RATIONAL_MEANS_HAS_WEIGHTS) };
    assert!(r.is_rational());
}

#[test]
fn periodic_encoding_is_wrapped() {
    // Confirmed: Fusion applies no wrap check — periodic input that does not wrap is
    // accepted. Fusion's own API periodic form is N points/N knots (compact layout), while
    // this crate requires the wrapped N + d + 1 knot count; both are accepted here.
    let base = [p2(1.0, 0.0), p2(0.0, 1.0), p2(-1.0, 0.0), p2(0.0, -1.0)];
    let pts: Vec<Point2> = (0..7).map(|i| base[i % 4]).collect();
    let knots: Vec<f64> = (0..11).map(f64::from).collect();
    let c = NurbsCurve2::create_non_rational(&pts, 3, &knots, true).unwrap();
    assert_eq!(c.parameter_extents(), Some((3.0, 7.0)));
    assert!(c.is_closed());
    const { assert!(!policy::PERIODIC_REQUIRES_WRAPPED_POINTS) };
    let open: Vec<Point2> = (0..7).map(|i| p2(i as f64, 0.0)).collect();
    assert!(NurbsCurve2::create_non_rational(&open, 3, &knots, true).is_ok());
}

#[test]
fn is_closed_uses_the_global_point_tolerance() {
    // Confirmed: Fusion's isClosed passes the global tolerance into point equality
    // (sum-of-squared-differences <= 1e-10^2) and returns true immediately for periodic
    // curves; a 0.9e-10 gap is closed, 1.1e-10 is not.
    let mk = |gap: f64| {
        NurbsCurve3::create_non_rational(
            &[
                p3(0.0, 0.0, 0.0),
                p3(1.0, 0.0, 0.0),
                p3(1.0, 1.0, 0.0),
                p3(gap, 0.0, 0.0),
            ],
            1,
            &[0.0, 0.0, 1.0, 2.0, 3.0, 3.0],
            false,
        )
        .unwrap()
    };
    assert!(mk(0.9e-10).is_closed());
    assert!(!mk(1.1e-10).is_closed());
}

#[test]
fn merge_keeps_gap_and_removes_junction_knots() {
    // Fusion (`joinWith` + `removeKnot`): merge two lines with a gap of 1 — the result
    // jumps at the junction: knots [0, 0, 1, 1, 2, 2], all four points kept, and the
    // junction knot keeps its full multiplicity because the limit positions differ. Two
    // touching lines at a corner: the limit positions meet, so the junction knot loses
    // one copy (knots [0, 0, 1, 2, 2]). Two collinear touching lines: at most one copy is
    // removed per merge, so the junction knot survives once there as well.
    let a = convert::line_segment(p2(0.0, 0.0), p2(1.0, 0.0)).unwrap();
    let gap = convert::line_segment(p2(1.0, 1.0), p2(2.0, 1.0)).unwrap();
    let m = a.merge(&gap).unwrap();
    assert_eq!(m.knots(), &[0.0, 0.0, 1.0, 1.0, 2.0, 2.0]);
    assert_eq!(m.control_point_count(), 4);
    let corner = convert::line_segment(p2(1.0, 0.0), p2(1.0, 1.0)).unwrap();
    assert_eq!(
        a.merge(&corner).unwrap().knots(),
        &[0.0, 0.0, 1.0, 2.0, 2.0]
    );
    let straight = convert::line_segment(p2(1.0, 0.0), p2(2.0, 0.0)).unwrap();
    let joined = a.merge(&straight).unwrap();
    assert_eq!(joined.knots(), &[0.0, 0.0, 1.0, 2.0, 2.0]);
    assert_eq!(joined.control_point_count(), 3);
    // A periodic input makes the merge a no-op (Fusion's `joinWith` returns `this`).
    let base = [p2(1.0, 0.0), p2(0.0, 1.0), p2(-1.0, 0.0), p2(0.0, -1.0)];
    let pp: Vec<Point2> = (0..7).map(|i| base[i % 4]).collect();
    let pk: Vec<f64> = (0..11).map(f64::from).collect();
    let cyc = NurbsCurve2::create_non_rational(&pp, 3, &pk, true).unwrap();
    let merged = cyc.merge(&a).unwrap();
    assert!(merged.is_periodic());
    assert_eq!(merged.knots(), cyc.knots());
}

#[test]
fn extract_rules() {
    // Confirmed (decompiled): the kernel trim worker has no failure path — it wraps both
    // parameters on a periodic curve, inserts a knot of multiplicity degree+1 at each trim
    // parameter and truncates knots/cps/weights there, so the result is clamped and keeps the
    // original parameter values (the [0.25, 0.25, 0.75, 0.75] below). A reversed range just
    // truncates to a degenerate result instead of failing, and out-of-range parameters pass
    // through unclamped; the error codes below are this crate's validation layer, which
    // rejects those cases before trimming.
    let c = convert::line_segment(p2(0.0, 0.0), p2(1.0, 0.0)).unwrap();
    const { assert!(policy::EXTRACT_REVERSED_RANGE_FAILS) };
    assert_eq!(
        c.extract(0.8, 0.2).unwrap_err(),
        NurbsError::InvalidArgument("endParam")
    );
    assert_eq!(
        c.extract(-0.5, 0.5).unwrap_err(),
        NurbsError::InvalidArgument("startParam")
    );
    let e = c.extract(0.25, 0.75).unwrap();
    assert_eq!(e.knots(), &[0.25, 0.25, 0.75, 0.75]);
}

#[test]
fn reverse_keeps_the_parameter_range() {
    // Confirmed (decompiled): the curve's reverse maps knot k to start + end − k over the
    // reversed knot array (it computes the same values incrementally and leaves the first
    // knot untouched, which equals start for a clamped curve), reverses the control points
    // and the weights, and keeps the domain. For a curve with knots [0, 0, 0, 1, 3, 3, 3]
    // the result is [0, 0, 0, 2, 3, 3, 3].
    let pts = [
        p3(0.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(2.0, 0.0, 0.0),
        p3(3.0, 1.0, 0.0),
    ];
    let mut c =
        NurbsCurve3::create_non_rational(&pts, 2, &[0.0, 0.0, 0.0, 1.0, 3.0, 3.0, 3.0], false)
            .unwrap();
    c.reverse().unwrap();
    assert_eq!(c.knots(), &[0.0, 0.0, 0.0, 2.0, 3.0, 3.0, 3.0]);
    assert_eq!(policy::reversed_knot(0.0, 3.0, 1.0), 2.0);
}

#[test]
fn interior_knot_of_full_multiplicity_evaluates_from_the_right() {
    // Confirmed: Fusion's evalPoint builds its evaluation data through the knot vector's
    // getInterval — a half-open span search (knots[i] <= t < knots[i + 1], searched over
    // [degree, count)) that lands on the LAST occurrence of a repeated knot, so a junction
    // parameter evaluates from the right piece. Point at the junction parameter of a merged
    // curve with a gap: this is the second segment's start.
    let a = convert::line_segment(p2(0.0, 0.0), p2(1.0, 0.0)).unwrap();
    let b = convert::line_segment(p2(5.0, 5.0), p2(6.0, 5.0)).unwrap();
    let m = a.merge(&b).unwrap();
    assert_eq!(m.point_at(1.0).unwrap(), p2(5.0, 5.0));
}

#[test]
fn surface_control_points_are_u_major() {
    // Confirmed: the kernel surface getter walks the flat control-point array with U as the
    // outer loop and V as the inner one (index u * countV + v) and emits points in that
    // order; the legacy setters memcpy the caller's flat array verbatim. The crate's
    // surface_point_index is exactly this index. (Legacy-kernel caveat recorded in
    // UNCERTAIN.md item 11.)
    let pts: Vec<Point3> = (0..6).map(|k| p3(k as f64, (k * k) as f64, 0.0)).collect();
    let s = NurbsSurface::create(
        1,
        1,
        2,
        3,
        &pts,
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 0.5, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert_eq!(s.point_at(Point2::new(0.0, 1.0)).unwrap(), pts[2]);
    assert_eq!(policy::surface_point_index(1, 2, 3), 5);
}

#[test]
#[ignore = "partially confirmed: legacy setter accepts any bits and forces Periodic⇒Closed; the PropertiesV spelling and strict rejection are crate-local (UNCERTAIN.md item 10)"]
fn surface_properties() {
    // Fusion: create with propertiesU = 0x20 (unknown bit) and with Open|Closed; read
    // propertiesU/V of an open, a closed and a periodic surface, rational or not.
    let pts = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ];
    let k = [0.0, 0.0, 1.0, 1.0];
    assert_eq!(
        NurbsSurface::create(
            1,
            1,
            2,
            2,
            &pts,
            &k,
            &k,
            &[],
            Props::from_bits(0x20),
            Props::OPEN
        )
        .unwrap_err(),
        NurbsError::InvalidArgument(policy::PROPERTIES_U_ERROR_NAME)
    );
    assert_eq!(policy::PROPERTIES_U_ERROR_NAME, "PropertiesV");
    let s = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &pts,
        &k,
        &k,
        &[1.0; 4],
        Props::NONE,
        Props::NONE,
    )
    .unwrap();
    assert_eq!(s.properties_u(), Props::OPEN | Props::RATIONAL);
    assert_eq!(
        policy::output_properties(true, true, false),
        Props::PERIODIC
    );
    assert_eq!(policy::output_properties(false, true, false), Props::CLOSED);
}

#[test]
fn conic_conversion_layout() {
    // Confirmed (decompiled): Fusion's asNurbsCurve builds a degree-2 rational quadratic with
    // one segment per started quarter turn, interior knots of multiplicity 2, end weights 1 and
    // middle weights cos(Δθ/2); a full circle (0..2π) has 9 points. Fusion's knots lie over the
    // arc's raw angular range [start_angle, end_angle] (setToUnitArc writes the angle range; the
    // API copies knotAt verbatim — no normalisation). This crate normalises the knots to [0, 1]
    // (CONIC_KNOTS_NORMALISED), a documented representation choice; the asserted knots
    // [0,0,0,0.5,0.5,1,1,1] are this crate's layout (Fusion: [0,0,0,π/2,π/2,π,π,π] for 0..π).
    const { assert!(policy::CONIC_KNOTS_NORMALISED) };
    let arc = convert::circular_arc(
        Point2::ORIGIN,
        Vector2::X,
        Vector2::Y,
        1.0,
        0.0,
        std::f64::consts::PI,
    )
    .unwrap();
    assert_eq!(arc.knots(), &[0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0]);
    let w = arc.weights().unwrap();
    assert!((w[1] - FRAC_1_SQRT_2).abs() < 1e-16);
    let circle =
        convert::circular_arc(Point2::ORIGIN, Vector2::X, Vector2::Y, 1.0, 0.0, TAU).unwrap();
    assert_eq!(circle.control_point_count(), 9);
}

#[test]
fn polyline_conversion_uses_chord_length_knots() {
    // Fusion: Polyline2D::asNurbsCurve returns a geometrically identical curve whose knots
    // are the accumulated chord lengths with both ends doubled. Unit chords (1 and 1 here)
    // coincide with the vertex index: [0, 0, 1, 2, 2].
    let c = convert::polyline(&[p2(0.0, 0.0), p2(1.0, 0.0), p2(1.0, 1.0)]).unwrap();
    assert_eq!(c.knots(), &[0.0, 0.0, 1.0, 2.0, 2.0]);
    // Non-unit chords (3 then 4): accumulated 3, total 7 — vertex index would say [0, 0, 1, 2, 2].
    let c = convert::polyline(&[p2(0.0, 0.0), p2(3.0, 0.0), p2(3.0, 4.0)]).unwrap();
    assert_eq!(c.knots(), &[0.0, 0.0, 3.0, 7.0, 7.0]);
}

#[test]
#[ignore = "no confirmation found: the core projection evaluator is not in the decompiled corpus (UNCERTAIN.md item 18)"]
fn off_geometry_projection() {
    // Fusion: getParameterAtPoint for a point equidistant from two curve points (the centre
    // of a full circle: here any circle point may be returned, whichever seed converges best)
    // and for a point far from a surface.
    let circle = convert::circle(
        Point3::ORIGIN,
        cw_math::Vector3::X,
        cw_math::Vector3::Y,
        1.0,
    )
    .unwrap();
    let t = circle.parameter_at_point(Point3::ORIGIN).unwrap();
    assert!((0.0..=1.0).contains(&t));
    assert!((circle.point_at(t).unwrap().distance_to(Point3::ORIGIN) - 1.0).abs() < 1e-15);
    let s = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &[
            p3(0.0, 0.0, 0.0),
            p3(0.0, 1.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
        ],
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    let uv = s.parameter_at_point(p3(5.0, 0.5, 3.0)).unwrap();
    assert_eq!(uv, Point2::new(1.0, 0.5));
}

#[test]
#[ignore = "divergence: Fusion keeps periodicity on plain inserts, no-ops periodic removals; crate drops uniformly (local policy)"]
fn editing_a_periodic_curve_drops_periodicity() {
    // Differential result (2026-12-21): degree elevation and no-op edits match Fusion; but
    // Fusion's insertKnot keeps periodicity through a plain interior insert (it only unwraps
    // when multiplicity would reach wrapField + 1) and its removeKnot is a NO-OP on a periodic
    // curve. The crate drops periodicity on any effective edit — a local simplification.
    let base = [
        p3(1.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.5),
        p3(-1.0, 0.0, 0.0),
        p3(0.0, -1.0, -0.5),
    ];
    let pp: Vec<Point3> = (0..7).map(|i| base[i % 4]).collect();
    let pk: Vec<f64> = (0..11).map(f64::from).collect();
    let c = NurbsCurve3::create_non_rational(&pp, 3, &pk, true).unwrap();
    let mut inserted = c.clone();
    assert_eq!(inserted.insert_knot(4.5, 1), Ok(1));
    let mut refined = c.clone();
    assert_eq!(refined.refine_knots(&[3.25, 5.5]), Ok(2));
    let mut elevated = c.clone();
    elevated.elevate_degree(1).unwrap();
    for e in [&inserted, &refined, &elevated] {
        assert!(!e.is_periodic());
        assert!(e.is_closed());
        assert_eq!(e.parameter_extents(), Some((3.0, 7.0)));
        for i in 0..=8 {
            let t = 3.0 + 0.5 * i as f64;
            assert!(e.point_at(t).unwrap().distance_to(c.point_at(t).unwrap()) < 1e-12);
        }
    }
    // An edit that changes nothing keeps the curve periodic.
    let mut same = c.clone();
    assert_eq!(same.insert_knot(4.0, 0), Ok(0));
    assert!(same.is_periodic());
    // A knot removal that removes nothing also keeps it.
    let mut kept = c.clone();
    assert_eq!(kept.remove_knot(4.0, 1, 0.0), 0);
    assert!(kept.is_periodic());
}

#[test]
#[ignore = "no confirmation found: the corpus 'singularity' bodies are legacy property bitmasks, not this rule (UNCERTAIN.md item 19)"]
fn singularities_are_reported_only_at_range_ends() {
    // Fusion: getParamAnomaly on a bilinear surface S(u, v) = (u, (u − 0.5) v, 0), whose
    // iso curve at u = 0.5 collapses to a point while both U boundaries are regular.
    let s = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &[
            p3(0.0, 0.0, 0.0),
            p3(0.0, -0.5, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 0.5, 0.0),
        ],
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    for v in [0.0, 0.5, 1.0] {
        let p = s.point_at(Point2::new(0.5, v)).unwrap();
        assert!(p.distance_to(p3(0.5, 0.0, 0.0)) < 1e-15);
    }
    // The interior collapse is not reported.
    assert!(s.singularities_u().is_empty());
    assert!(s.singularities_v().is_empty());
}

#[test]
#[ignore = "no confirmation found: no NURBS stroker or inverse-length body in the corpus (UNCERTAIN.md items 20-21)"]
fn strokes_and_inverse_length_rules() {
    // Fusion: getStrokes on a unit-radius full circle (NurbsCurve2D from Circle2D) at
    // tolerance 1e-3: compare the point count; then getParameterAtLength on a curve that is
    // constant over its last piece.
    let circle = convert::circle(Point2::ORIGIN, Vector2::X, Vector2::Y, 1.0).unwrap();
    let mut out = Vec::new();
    circle.strokes(0.0, 1.0, 1e-3, &mut out).unwrap();
    // Each quarter is bisected to 32 chords (16 would leave a sagitta above 1e-3): 129 points,
    // where a stroker with free chord placement needs about 72.
    assert_eq!(out.len(), 129);
    // The first parameter at the requested length is returned when the curve stops moving.
    let pts: Vec<Point3> = [0.0, 1.0, 1.0].iter().map(|&x| p3(x, 0.0, 0.0)).collect();
    let c = NurbsCurve3::create_non_rational(&pts, 1, &[0.0, 0.0, 0.5, 1.0, 1.0], false).unwrap();
    let t = c.parameter_at_length(0.0, 1.0).unwrap();
    assert!((t - 0.5).abs() < 1e-12, "{t}");
}

#[test]
#[ignore = "no confirmation found: no NURBS-to-Bezier conversion API in the public corpus (UNCERTAIN.md item 22)"]
fn bezier_decomposition_convention() {
    // Item 22: one polygon per nonempty span of the active domain [knots[degree], knots[N]],
    // in knot order, with the curve's own degree and knot vector. Sol's example: quadratic X
    // controls [0, 1, 3, 7] on knots [0, 0, 0, 1, 2, 2, 2] decompose into the polygons
    // [0, 1, 2] and [2, 3, 7]; the pieces meet at the simple interior knot, where the curve
    // value is 2. The expected polygons are independent of the implementation.
    let c = NurbsCurve3::create_non_rational(
        &[
            p3(0.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(3.0, 0.0, 0.0),
            p3(7.0, 0.0, 0.0),
        ],
        2,
        &[0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0],
        false,
    )
    .unwrap();
    let segs = c.bezier_segments();
    assert_eq!(segs.len(), 2);
    let xs: Vec<Vec<f64>> = segs
        .iter()
        .map(|poly| poly.iter().map(|h| h[0] / h[3]).collect())
        .collect();
    assert_eq!(xs, vec![vec![0.0, 1.0, 2.0], vec![2.0, 3.0, 7.0]]);
    for poly in &segs {
        for h in poly {
            assert_eq!(h[1], 0.0);
            assert_eq!(h[2], 0.0);
            assert_eq!(h[3], 1.0);
        }
    }

    // A jump knot (multiplicity degree + 1) separates the pieces: the polygons end and start
    // at the curve's different one-sided limits (here 1 and 2).
    let j = NurbsCurve3::create_non_rational(
        &[
            p3(0.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(2.0, 0.0, 0.0),
            p3(3.0, 0.0, 0.0),
        ],
        1,
        &[0.0, 0.0, 0.5, 0.5, 1.0, 1.0],
        false,
    )
    .unwrap();
    let jsegs = j.bezier_segments();
    assert_eq!(jsegs.len(), 2);
    let jxs: Vec<Vec<f64>> = jsegs
        .iter()
        .map(|poly| poly.iter().map(|h| h[0] / h[3]).collect())
        .collect();
    assert_eq!(jxs, vec![vec![0.0, 1.0], vec![2.0, 3.0]]);

    // The periodic flag wraps parameters, not the decomposition: a periodic curve's polygons
    // still cover its active domain exactly once (a periodic line on [0, 1] stays one
    // polygon).
    let line = NurbsCurve3::create_non_rational(
        &[p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)],
        1,
        &[0.0, 0.0, 1.0, 1.0],
        true,
    )
    .unwrap();
    let lsegs = line.bezier_segments();
    assert_eq!(lsegs.len(), 1);
    assert_eq!(lsegs[0][0], [0.0, 0.0, 0.0, 1.0]);
    assert_eq!(lsegs[0][1], [1.0, 0.0, 0.0, 1.0]);
}

#[test]
#[ignore = "no confirmation found: legacy storage has no homogeneous tuples; the modern getData is not in the corpus (UNCERTAIN.md item 23)"]
fn homogeneous_cache_is_authoritative() {
    // Fusion: after a projective transformBy, does getData report the dehomogenised stored
    // tuples (which can leave the finite range) while evaluation keeps using the finite
    // homogeneous values? Does a finite dehomogenise/rehomogenise round trip drift?
    //
    // Review fixture: bilinear surface, first U row x = 1e308, second row x = 0, weights 1;
    // projective diag(1, 1, 1, 0.5). The stored tuples stay finite; the Cartesian getter
    // overflows. (The review's companion drift claim — X = 0.1, w = 5 rebuilding as
    // 0.10000000000000002 — is exact on every path of the current code; the drift it
    // describes is reproduced below with w = 9.)
    let mut s = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &[
            p3(1e308, 0.0, 0.0),
            p3(1e308, 0.0, 0.0),
            p3(0.0, 0.0, 0.0),
            p3(0.0, 0.0, 0.0),
        ],
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[1.0, 1.0, 1.0, 1.0],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    let m = Matrix4::from_rows([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 0.5],
    ]);
    s.transform_by(&m).unwrap();
    // The stored homogeneous tuples are finite and authoritative ...
    assert_eq!(s.homogeneous_points()[0], [1e308, 0.0, 0.0, 0.5]);
    // ... the Cartesian getters return the stored tuples as they are, even when the
    // projection leaves the finite range ...
    assert!(s.control_points()[0].x.is_infinite());
    // ... and evaluation stays finite (the routed batch path is bit-identical; see
    // batch_routing.rs).
    let p = s.point_at(Point2::new(0.5, 0.5)).unwrap();
    assert_eq!(p.x, 1e308);
    // Rebuilding from the getters is rejected (non-finite Cartesian points).
    let d = s.get_data();
    assert!(matches!(
        NurbsSurface::create(
            1,
            1,
            2,
            2,
            &d.control_points,
            &d.knots_u,
            &d.knots_v,
            &d.weights,
            Props::OPEN,
            Props::OPEN,
        ),
        Err(NurbsError::InvalidArgument("controlPoints"))
    ));
    // A finite round trip can still drift by 1 ulp: dehomogenise multiplies by 1/w. The
    // geometry value is 0.2; the getter returns one ulp below, and rebuilding from it
    // changes the cache (0.8999999999999999 instead of the stored 0.9).
    let mut t = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &[
            p3(0.1, 0.0, 0.0),
            p3(0.1, 0.0, 0.0),
            p3(0.1, 0.0, 0.0),
            p3(0.1, 0.0, 0.0),
        ],
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &[9.0, 9.0, 9.0, 9.0],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    t.transform_by(&m).unwrap();
    assert_eq!(t.homogeneous_points()[0], [0.9, 0.0, 0.0, 4.5]);
    assert_eq!(t.control_points()[0].x, 0.19999999999999998);
    let d = t.get_data();
    let rebuilt = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &d.control_points,
        &d.knots_u,
        &d.knots_v,
        &d.weights,
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert_ne!(
        rebuilt.homogeneous_points()[0][0],
        t.homogeneous_points()[0][0]
    );
}

#[test]
#[ignore = "local policy: Fusion validation has no weight-value checks and accepts these inputs (UNCERTAIN.md item 24)"]
fn unrepresentable_weight_coordinate_scales_are_refused() {
    // Fusion: for control points and weights that no common power-of-two scale can store
    // (coordinate and weight magnitudes spanning more than the finite range), does create
    // refuse the input or store the flushed products? This crate refuses with
    // `invalid argument controlPoints`. The rescue halves the common scale while a product
    // overflows and enlarges it while a nonzero coordinate flushes to zero; whatever flush
    // remains is refused.
    let sub = f64::from_bits(1); // smallest positive subnormal
    // Weights [1, 2^-996, 1, 1]: the product 2^-996 · 2^-1074 flushes at scale 1, and
    // doubling the scale overflows 2 · f64::MAX — no single scale keeps both products
    // finite and nonzero.
    let w_small = f64::from_bits(27u64 << 52); // 2^-996
    let pts = [
        p3(f64::MAX, 0.0, 0.0),
        p3(sub, 0.0, 0.0),
        p3(0.0, 0.0, 0.0),
        p3(0.0, 0.0, 0.0),
    ];
    let ws = [1.0, w_small, 1.0, 1.0];
    assert!(matches!(
        NurbsSurface::create(
            1,
            1,
            2,
            2,
            &pts,
            &[0.0, 0.0, 1.0, 1.0],
            &[0.0, 0.0, 1.0, 1.0],
            &ws,
            Props::OPEN,
            Props::OPEN,
        ),
        Err(NurbsError::InvalidArgument("controlPoints"))
    ));
    // The same combination on a curve is refused as well.
    assert!(matches!(
        NurbsCurve3::create_rational(&pts[..2], 1, &[0.0, 0.0, 1.0, 1.0], &ws[..2], false),
        Err(NurbsError::InvalidArgument("controlPoints"))
    ));
    // The boundary of the rescue: with weights [1, 2^-900, 1, 1] and an ordinary first
    // coordinate, the scale 2^900 keeps both products finite and nonzero, and the geometry
    // is kept exactly.
    let w_small = f64::from_bits(123u64 << 52); // 2^-900
    let pts = [
        p3(1.0, 0.0, 0.0),
        p3(sub, 0.0, 0.0),
        p3(0.0, 0.0, 0.0),
        p3(0.0, 0.0, 0.0),
    ];
    let ws = [1.0, w_small, 1.0, 1.0];
    let s = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &pts,
        &[0.0, 0.0, 1.0, 1.0],
        &[0.0, 0.0, 1.0, 1.0],
        &ws,
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert_eq!(s.control_points()[0], Point3::new(1.0, 0.0, 0.0));
    assert_eq!(s.control_points()[1].x, sub);
    // The rescue stores the cache at the common scale 2^900: the first tuple is
    // [2^900, 0, 0, 2^900] (the product 1 · 2^900 is exact) and the subnormal one is
    // [2^-1074, 0, 0, 1] — the previously flushed product is now representable.
    let scale = 2f64.powi(900);
    assert_eq!(s.homogeneous_points()[0], [scale, 0.0, 0.0, scale]);
    assert_eq!(s.homogeneous_points()[1], [sub, 0.0, 0.0, 1.0]);
    // The corner evaluates to control point 0 exactly, from the rescued cache.
    let p = s.point_at(Point2::new(0.0, 0.0)).unwrap();
    assert_eq!(p, Point3::new(1.0, 0.0, 0.0));
}
