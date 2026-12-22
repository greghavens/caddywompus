//! Curve behaviour pinned to Fusion's exact results: construction checks, storage layouts,
//! evaluation, editing, conversions, closest points, arc length and stroking.

mod common;

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use common::{p2, p3};
use cw_math::eval::{CurveEvaluator, EvalError};
use cw_math::{Matrix4, Point2, Point3, Vector2, Vector3};
use cw_nurbs::{NurbsCurve2, NurbsCurve3, NurbsError, convert};

fn bad(name: &'static str) -> NurbsError {
    NurbsError::InvalidArgument(name)
}

// ----- construction -----

#[test]
fn construction_checks_run_in_order() {
    let pts = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(2.0, 1.0, 0.0)];
    let k6 = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    // Knots first, then weights, then the degree, then the knot count, then the weight count.
    assert_eq!(
        NurbsCurve3::create_non_rational(&pts, 0, &[], false).unwrap_err(),
        bad("knots")
    );
    assert_eq!(
        NurbsCurve3::create_rational(&pts, 0, &k6, &[], false).unwrap_err(),
        bad("weights")
    );
    assert_eq!(
        NurbsCurve3::create_non_rational(&pts, 0, &k6, false).unwrap_err(),
        bad("degree")
    );
    assert_eq!(
        NurbsCurve3::create_non_rational(&pts, 2, &k6[..5], false).unwrap_err(),
        bad("controlPoints")
    );
    assert_eq!(
        NurbsCurve3::create_non_rational(&pts, 2, &k6, true).unwrap_err(),
        bad("knots")
    );
    assert_eq!(
        NurbsCurve3::create_rational(&pts, 2, &k6, &[1.0, 1.0], false).unwrap_err(),
        bad("weights")
    );
    // No upper degree, no degree-versus-count rule, no knot order or multiplicity rule and
    // no weight or coordinate value checks.
    let k: Vec<f64> = (0..34).map(|i| if i < 17 { 0.0 } else { 1.0 }).collect();
    assert!(NurbsCurve3::create_non_rational(&pts, 30, &k, false).is_ok());
    assert!(
        NurbsCurve3::create_non_rational(&pts, 2, &[3.0, 2.0, 1.0, 0.0, -1.0, -2.0], false).is_ok()
    );
    assert!(NurbsCurve3::create_rational(&pts, 2, &k6, &[0.0, -1.0, f64::NAN], false).is_ok());
    let nan = [p3(f64::NAN, 0.0, 0.0), p3(f64::INFINITY, 0.0, 0.0)];
    assert!(NurbsCurve3::create_non_rational(&nan, 1, &[0.0, 0.0, 1.0, 1.0], false).is_ok());
    // Zero points: degree 1 needs the two knots [0, 0].
    let empty = NurbsCurve3::create_non_rational(&[], 1, &[0.0, 0.0], false).unwrap();
    assert_eq!(empty.control_point_count(), 0);
    assert_eq!(empty.parameter_extents(), Some((0.0, 0.0)));
}

#[test]
fn rational_means_weights_were_given_and_set_reads_weights_only_when_rational() {
    let pts = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(2.0, 1.0, 0.0)];
    let k = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let mut c = NurbsCurve3::create_non_rational(&pts, 2, &k, false).unwrap();
    assert!(c.get_data().weights.is_empty());
    // A wrong-length weight array is never read when the curve is not rational, and set
    // reports false even though it replaced the curve.
    assert_eq!(c.set(&pts, 2, &k, false, &[2.0, 2.0], false), Ok(false));
    assert!(!c.is_rational());
    // Rational with no weights builds a non-rational curve.
    assert_eq!(c.set(&pts, 2, &k, true, &[], false), Ok(false));
    assert!(!c.is_rational());
    assert_eq!(
        c.set(&pts, 2, &k, true, &[1.0, 1.0], false),
        Err(bad("weights"))
    );
    let r = NurbsCurve3::create_rational(&pts, 2, &k, &[1.0; 3], false).unwrap();
    assert!(r.is_rational());
}

#[test]
fn unclamped_knots_are_converted_to_the_clamped_form() {
    let pts = [p3(0.0, 0.0, 0.0), p3(2.0, 4.0, 0.0), p3(4.0, 0.0, 0.0)];
    let c =
        NurbsCurve3::create_non_rational(&pts, 2, &[0.0, 1.0, 2.0, 3.0, 4.0, 5.0], false).unwrap();
    assert_eq!(c.knots(), &[2.0, 2.0, 2.0, 3.0, 3.0, 3.0]);
    assert_eq!(
        c.control_points(),
        vec![p3(1.0, 2.0, 0.0), p3(2.0, 4.0, 0.0), p3(3.0, 2.0, 0.0)]
    );
    assert_eq!(c.parameter_extents(), Some((2.0, 3.0)));
    let l = NurbsCurve3::create_non_rational(&pts[..2], 1, &[0.0, 1.0, 2.0, 3.0], false).unwrap();
    assert_eq!(l.knots(), &[1.0, 1.0, 2.0, 2.0]);
    assert_eq!(l.control_points(), pts[..2].to_vec());
}

// ----- periodic curves -----

fn periodic_square() -> NurbsCurve3 {
    NurbsCurve3::create_non_rational(
        &[
            p3(0.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
            p3(0.0, 1.0, 0.0),
            p3(9.0, 9.0, 9.0),
        ],
        2,
        &[0.0, 1.0, 2.0, 3.0, 4.0],
        true,
    )
    .unwrap()
}

#[test]
fn periodic_curves_use_the_compact_layout() {
    let c = periodic_square();
    assert_eq!(c.parameter_extents(), Some((0.0, 4.0)));
    assert!(c.is_closed());
    assert_eq!(c.point_at(0.0).unwrap(), p3(0.5, 1.0, 0.0));
    assert_eq!(c.point_at(0.5).unwrap(), p3(0.125, 0.875, 0.0));
    assert_eq!(c.point_at(3.5).unwrap(), p3(0.875, 0.875, 0.0));
    assert_eq!(c.point_at(4.0).unwrap(), p3(0.5, 1.0, 0.0));
    // The getters report stored point N − 2 first and shift the rest by one.
    assert_eq!(
        c.control_points(),
        vec![
            p3(0.0, 1.0, 0.0),
            p3(0.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
            p3(0.0, 1.0, 0.0)
        ]
    );
    // Out of range: refused unless the wrapped point is the start or end point.
    assert!(matches!(
        c.point_at(4.5),
        Err(EvalError::ParameterOutOfRange { .. })
    ));
    assert_eq!(c.point_at(8.0).unwrap(), p3(0.5, 1.0, 0.0));
}

fn cubic_pin() -> NurbsCurve3 {
    NurbsCurve3::create_non_rational(
        &[
            p3(1.0, 0.0, 0.0),
            p3(0.0, 1.0, 0.5),
            p3(-1.0, 0.0, 0.0),
            p3(0.0, -1.0, -0.5),
        ],
        3,
        &[0.0, 1.0, 2.0, 3.0],
        true,
    )
    .unwrap()
}

#[test]
fn reversing_a_short_periodic_curve_reads_the_insertion_fill_value() {
    // Four points at degree 3: opening the curve inserts three knots, and the wrapped read
    // of the insertion reaches the not-yet-computed entries.
    let mut c = cubic_pin();
    c.reverse();
    assert!(c.is_periodic());
    assert_eq!(c.knots(), &[0.0, 0.0, 0.0, 1.0, 2.0, 3.0]);
    assert_eq!(c.parameter_extents(), Some((0.0, 3.0)));
    let hw: Vec<[f64; 3]> = c
        .homogeneous_points()
        .iter()
        .map(|h| [h[0], h[1], h[2]])
        .collect();
    assert_eq!(
        hw,
        vec![
            [-44.333333333333336, -43.66666666666667, -44.0],
            [1.0, 0.0, 0.0],
            [-1.0, 0.0, 0.0],
            [-0.3333333333333333, 0.6666666666666667, 0.33333333333333337],
            [
                -22.333333333333336,
                -21.500000000000004,
                -21.833333333333332
            ],
            [-44.333333333333336, -43.66666666666667, -44.0],
        ]
    );
}

#[test]
fn reverse_mirrors_the_knots_over_the_range() {
    let pts = [
        p3(0.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(2.0, 0.0, 0.0),
        p3(3.0, 1.0, 0.0),
    ];
    let mut c =
        NurbsCurve3::create_non_rational(&pts, 2, &[0.0, 0.0, 0.0, 1.0, 3.0, 3.0, 3.0], false)
            .unwrap();
    c.reverse();
    assert_eq!(c.knots(), &[0.0, 0.0, 0.0, 2.0, 3.0, 3.0, 3.0]);
    let rev: Vec<Point3> = pts.iter().rev().copied().collect();
    assert_eq!(c.control_points(), rev);
}

// ----- extract -----

fn arch() -> NurbsCurve2 {
    NurbsCurve2::create_non_rational(
        &[p2(0.0, 0.0), p2(1.0, 2.0), p2(2.0, 0.0)],
        2,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        false,
    )
    .unwrap()
}

#[test]
fn extract_trims_at_inserted_knots() {
    let c = arch();
    assert_eq!(c.extract(-0.1, 0.5).unwrap_err(), bad("startParam"));
    assert_eq!(c.extract(0.0, 1.1).unwrap_err(), bad("endParam"));
    assert_eq!(c.extract(0.0, f64::NAN).unwrap_err(), bad("endParam"));
    // A reversed range inserts nothing (both ends already have full multiplicity).
    let r = c.extract(1.0, 0.0).unwrap();
    assert_eq!(r.knots(), c.knots());
    assert_eq!(r.control_points(), c.control_points());
    assert_eq!(r.parameter_extents(), Some((0.0, 1.0)));
    let full = c.extract(0.0, 1.0).unwrap();
    assert_eq!(full.knots(), c.knots());
    // Equal ends: the end side finds the knot already at full multiplicity and is not cut.
    let e = c.extract(0.5, 0.5).unwrap();
    assert_eq!(e.knots(), &[0.5, 0.5, 0.5, 1.0, 1.0, 1.0]);
    assert_eq!(
        e.control_points(),
        vec![p2(1.0, 1.0), p2(1.5, 1.0), p2(2.0, 0.0)]
    );
    let m = c.extract(0.2, 0.8).unwrap();
    assert_eq!(m.knots(), &[0.2, 0.2, 0.2, 0.8, 0.8, 0.8]);
    let want = [p2(0.4, 0.64), p2(1.0, 1.36), p2(1.6, 0.64)];
    for (g, w) in m.control_points().iter().zip(want) {
        assert!(g.distance_to(w) < 1e-15, "{g:?}");
    }
}

#[test]
fn extract_near_the_ends_only_resets_the_range() {
    let c = arch();
    let e = c.extract(5e-10, 1.0).unwrap();
    assert_eq!(e.knots(), c.knots());
    assert_eq!(e.parameter_extents(), Some((5e-10, 1.0)));
}

fn periodic_quadratic() -> (NurbsCurve2, [Point2; 5]) {
    let p: [Point2; 5] = std::array::from_fn(|i| p2(i as f64, (i * i) as f64));
    let c = NurbsCurve2::create_non_rational(&p, 2, &[0.0, 1.0, 2.0, 3.0, 4.0], true).unwrap();
    (c, p)
}

#[test]
fn extract_inside_a_periodic_curve_keeps_the_periodic_flag() {
    let (c, p) = periodic_quadratic();
    let e = c.extract(1.0, 3.0).unwrap();
    assert!(e.is_periodic());
    assert!(!e.is_closed());
    assert_eq!(e.knots(), &[1.0, 1.0, 1.0, 2.0, 3.0, 3.0, 3.0]);
    let a = p2(0.5 * p[3].x + 0.5 * p[0].x, 0.5 * p[3].y + 0.5 * p[0].y);
    // Stored [A, P0, P1, B]; the periodic getter reports [P1, A, P0, P1].
    assert_eq!(e.control_points(), vec![p[1], a, p[0], p[1]]);
    // Through the seam: one non-finite point and knots [3, 1, 1, 1].
    let s = c.extract(3.0, 1.0).unwrap();
    assert!(s.is_periodic());
    assert_eq!(s.knots(), &[3.0, 1.0, 1.0, 1.0]);
    assert_eq!(s.control_point_count(), 1);
    let h = s.homogeneous_points()[0];
    assert!(!(h[0].is_finite() && h[1].is_finite()));
}

// ----- merge -----

#[test]
fn merge_keeps_gaps_and_drops_one_junction_copy_where_the_curve_meets() {
    let a = arch();
    let b = NurbsCurve2::create_non_rational(
        &[p2(5.0, 0.0), p2(6.0, 0.0), p2(7.0, 1.0)],
        2,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        false,
    )
    .unwrap();
    let m = a.merge(&b);
    assert_eq!(m.knots(), &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0]);
    assert_eq!(m.control_point_count(), 6);
    assert_eq!(m.parameter_extents(), Some((0.0, 2.0)));
    // An interior knot evaluates from the span on its right.
    assert_eq!(m.point_at(1.0).unwrap(), p2(5.0, 0.0));

    let l = convert::line_segment(p2(0.0, 0.0), p2(1.0, 0.0)).unwrap();
    let straight = convert::line_segment(p2(1.0, 0.0), p2(2.0, 0.0)).unwrap();
    let corner = convert::line_segment(p2(1.0, 0.0), p2(1.0, 1.0)).unwrap();
    let s = l.merge(&straight);
    assert_eq!(s.knots(), &[0.0, 0.0, 1.0, 2.0, 2.0]);
    assert_eq!(
        s.control_points(),
        vec![p2(0.0, 0.0), p2(1.0, 0.0), p2(2.0, 0.0)]
    );
    let k = l.merge(&corner);
    assert_eq!(k.knots(), &[0.0, 0.0, 1.0, 2.0, 2.0]);
    assert_eq!(
        k.control_points(),
        vec![p2(0.0, 0.0), p2(1.0, 0.0), p2(1.0, 1.0)]
    );
}

// ----- evaluation -----

#[test]
fn zero_derivatives_succeed() {
    let c = NurbsCurve3::create_non_rational(
        &[p3(0.0, 0.0, 0.0), p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)],
        2,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        false,
    )
    .unwrap();
    assert_eq!(c.tangent(0.0).unwrap(), Vector3::ZERO);
    assert_eq!(
        c.second_derivative(0.0).unwrap(),
        Vector3::new(2.0, 0.0, 0.0)
    );
    assert_eq!(c.third_derivative(0.0).unwrap(), Vector3::ZERO);
    let (dir, k) = c.curvature(0.0).unwrap();
    assert!(k.is_nan() && dir.x.is_nan());
    assert_eq!(c.tangent(1.0).unwrap(), Vector3::new(2.0, 0.0, 0.0));
    let (dir, k) = c.curvature(1.0).unwrap();
    assert_eq!((dir, k), (Vector3::ZERO, 0.0));
    let flat = NurbsCurve2::create_non_rational(
        &[p2(0.0, 0.0), p2(0.0, 0.0), p2(1.0, 0.0)],
        2,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        false,
    )
    .unwrap();
    let (dir, _) = flat.curvature(1.0).unwrap();
    assert_eq!(dir.x.to_bits(), (-0.0f64).to_bits());
    assert_eq!(dir.y.to_bits(), 0.0f64.to_bits());
}

#[test]
fn rational_third_derivative_matches_fusion() {
    // Fusion's rational third derivative uses the first derivative in both weighted terms:
    // ((A‴ − 3w′·C′) − 3w″·C′ − w‴·C) / w. A quadratic quarter circle has w′ ≠ 0 at its
    // start.
    let c =
        convert::circular_arc(Point3::ORIGIN, Vector3::X, Vector3::Y, 1.0, 0.0, FRAC_PI_2).unwrap();
    let t = 0.25;
    let d = c.evaluate(t, 3).unwrap();
    // The homogeneous curve is quadratic, so A‴ = 0 and w‴ = 0.
    let hw = c.homogeneous_points();
    let w = |t: f64| {
        let s = t / FRAC_PI_2;
        (1.0 - s) * (1.0 - s) * hw[0][3] + 2.0 * s * (1.0 - s) * hw[1][3] + s * s * hw[2][3]
    };
    let h = 1e-4;
    let w1 = (w(t + h) - w(t - h)) / (2.0 * h);
    let w2 = (w(t + h) - 2.0 * w(t) + w(t - h)) / (h * h);
    let want = (d.d1 * (-3.0 * w1) + d.d1 * (-3.0 * w2)) * (1.0 / w(t));
    assert!((d.d3 - want).length() < 1e-6, "{:?} vs {want:?}", d.d3);
    let correct = (d.d2 * (-3.0 * w1) + d.d1 * (-3.0 * w2)) * (1.0 / w(t));
    assert!((d.d3 - correct).length() > 1e-3);
}

#[test]
fn the_end_parameter_selects_the_span_one_offset_below() {
    let pts = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)];
    let narrow =
        NurbsCurve3::create_non_rational(&pts, 1, &[0.0, 0.0, 1.0, 1.0 + 5e-9, 1.0 + 5e-9], false)
            .unwrap();
    let end = 1.0 + 5e-9;
    assert_eq!(narrow.point_at(end).unwrap(), p3(1.000000005, 0.0, 0.0));
    assert_eq!(
        narrow.first_derivative(end).unwrap(),
        Vector3::new(1.0, 0.0, 0.0)
    );
    assert_eq!(narrow.point_at(1.0).unwrap(), p3(1.0, 0.0, 0.0));
    assert_eq!(
        narrow.first_derivative(1.0).unwrap(),
        Vector3::new(0.0, 200000001.21549422, 0.0)
    );
    let wide =
        NurbsCurve3::create_non_rational(&pts, 1, &[0.0, 0.0, 1.0, 2.0, 2.0], false).unwrap();
    assert_eq!(wide.point_at(2.0).unwrap(), p3(1.0, 1.0, 0.0));
    assert_eq!(
        wide.first_derivative(2.0).unwrap(),
        Vector3::new(0.0, 1.0, 0.0)
    );
}

#[test]
fn is_closed_uses_the_point_tolerance() {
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

// ----- transforms and storage -----

#[test]
fn transform_by_divides_by_the_last_row_and_keeps_the_weights() {
    let m = Matrix4::from_rows([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 0.5],
    ]);
    let mut c = NurbsCurve3::create_rational(
        &[p3(0.1, 0.0, 0.0), p3(0.1, 1.0, 0.0)],
        1,
        &[0.0, 0.0, 1.0, 1.0],
        &[9.0, 9.0],
        false,
    )
    .unwrap();
    c.transform_by(&m);
    assert_eq!(c.control_points()[0], p3(0.2, 0.0, 0.0));
    assert_eq!(c.weights().unwrap(), vec![9.0, 9.0]);
    let mut big = NurbsCurve3::create_non_rational(
        &[p3(1e308, 0.0, 0.0), p3(0.0, 0.0, 0.0)],
        1,
        &[0.0, 0.0, 1.0, 1.0],
        false,
    )
    .unwrap();
    big.transform_by(&m);
    assert!(big.control_points()[0].x.is_infinite());
}

#[test]
fn weighted_points_are_stored_as_plain_products() {
    let c = NurbsCurve3::create_rational(
        &[p3(f64::MAX, 0.0, 0.0), p3(5e-324, 0.0, 0.0)],
        1,
        &[0.0, 0.0, 1.0, 1.0],
        &[2.0, 0.5],
        false,
    )
    .unwrap();
    let pts = c.control_points();
    assert!(pts[0].x.is_infinite());
    assert_eq!(pts[1].x, 0.0);
}

// ----- conversions -----

#[test]
fn conics_are_built_over_their_angle_range() {
    let arc = convert::circular_arc(Point2::ORIGIN, Vector2::X, Vector2::Y, 1.0, 0.0, PI).unwrap();
    assert_eq!(
        arc.knots(),
        &[0.0, 0.0, 0.0, FRAC_PI_2, FRAC_PI_2, PI, PI, PI]
    );
    let w = arc.weights().unwrap();
    assert_eq!(
        w,
        vec![1.0, 0.7071067811865476, 1.0, 0.7071067811865476, 1.0]
    );
    let p = arc.control_points();
    assert_eq!(p[0], p2(1.0, 0.0));
    assert!(p[1].distance_to(p2(1.0, 0.9999999999999999)) <= 1.2e-16);
    assert!(p[2].distance_to(p2(6.123233995736766e-17, 1.0)) <= 1e-16);
    assert!(p[4].distance_to(p2(-1.0, 1.2246467991473532e-16)) <= 1e-16);
    let three =
        convert::circular_arc(Point2::ORIGIN, Vector2::X, Vector2::Y, 1.0, 0.0, 1.5 * PI).unwrap();
    assert_eq!(three.control_point_count(), 7);
    assert_eq!(*three.knots().last().unwrap(), 4.71238898038469);
    let circle = convert::circle(Point2::ORIGIN, Vector2::X, Vector2::Y, 1.0).unwrap();
    assert_eq!(circle.control_point_count(), 9);
    let q = FRAC_PI_2;
    assert_eq!(
        circle.knots(),
        &[
            0.0,
            0.0,
            0.0,
            q,
            q,
            q + q,
            q + q,
            q + q + q,
            q + q + q,
            TAU,
            TAU,
            TAU
        ]
    );
    assert!(!circle.is_periodic());
    assert!(circle.is_closed());
    // A zero sweep is one segment of three equal points.
    let dot = convert::circular_arc(Point2::ORIGIN, Vector2::X, Vector2::Y, 1.0, 1.0, 1.0).unwrap();
    assert_eq!(dot.knots(), &[1.0; 6]);
    assert_eq!(dot.weights().unwrap(), vec![1.0; 3]);
}

#[test]
fn polylines_interpolate_their_vertices_at_chord_lengths() {
    let c = convert::polyline(&[p2(0.0, 0.0), p2(3.0, 0.0), p2(3.0, 4.0)]).unwrap();
    assert_eq!(c.knots(), &[0.0, 0.0, 3.0, 7.0, 7.0]);
    assert_eq!(
        c.control_points(),
        vec![p2(0.0, 0.0), p2(3.0, 0.0), p2(3.0, 4.0)]
    );
    // A repeated interior or last vertex makes the solve produce NaN everywhere.
    let rep = convert::polyline(&[p2(0.0, 0.0), p2(1.0, 0.0), p2(1.0, 0.0), p2(1.0, 1.0)]).unwrap();
    assert_eq!(rep.knots(), &[0.0, 0.0, 1.0, 1.0, 2.0, 2.0]);
    assert!(
        rep.control_points()
            .iter()
            .all(|p| p.x.is_nan() && p.y.is_nan())
    );
    let last = convert::polyline(&[p2(0.0, 0.0), p2(1.0, 0.0), p2(1.0, 0.0)]).unwrap();
    assert!(last.control_points().iter().all(|p| p.x.is_nan()));
    // A repeated first vertex works.
    let first = convert::polyline(&[p2(0.0, 0.0), p2(0.0, 0.0), p2(1.0, 0.0)]).unwrap();
    assert_eq!(first.knots(), &[0.0, 0.0, 0.0, 1.0, 1.0]);
    assert_eq!(
        first.control_points(),
        vec![p2(0.0, 0.0), p2(0.0, 0.0), p2(1.0, 0.0)]
    );
    let line = convert::line_segment(p3(0.0, 0.0, 0.0), p3(3.0, 4.0, 0.0)).unwrap();
    assert_eq!(line.knots(), &[0.0, 0.0, 5.0, 5.0]);
}

// ----- closest points, length, strokes -----

fn unit_circle() -> NurbsCurve2 {
    convert::circle(Point2::ORIGIN, Vector2::X, Vector2::Y, 1.0).unwrap()
}

#[test]
fn closest_parameter_follows_the_stroke_seeded_search() {
    let c = unit_circle();
    assert_eq!(
        c.parameter_at_point(Point2::ORIGIN).unwrap(),
        0.9817477042468103
    );
    let c = unit_circle();
    assert_eq!(c.parameter_at_point(p2(2.0, 0.0)).unwrap(), 0.0);
    let c = unit_circle();
    assert_eq!(
        c.parameter_at_point(p2(-1.0, -1.0)).unwrap(),
        3.9269908169872414
    );
    let c = unit_circle();
    assert_eq!(
        c.parameter_at_point(p2(0.5, 0.5)).unwrap(),
        0.7853981633974484
    );
}

#[test]
fn stroke_counts() {
    let c = unit_circle();
    let mut out = Vec::new();
    for (tol, n) in [(1.0, 3), (0.1, 9), (0.01, 33), (0.001, 129)] {
        c.strokes(0.0, TAU, tol, &mut out).unwrap();
        assert_eq!(out.len(), n, "tolerance {tol}");
    }
    for (tol, n) in [(1.0, 2), (0.1, 3), (0.01, 5), (0.001, 17)] {
        c.strokes(0.0, 1.0, tol, &mut out).unwrap();
        assert_eq!(out.len(), n, "tolerance {tol}");
    }
    c.strokes(1.0, 0.5, 1e-3, &mut out).unwrap();
    assert_eq!(out.len(), 2);
    assert_eq!(
        c.strokes(0.0, 1.0, 0.0, &mut out),
        Err(EvalError::InvalidTolerance)
    );
}

#[test]
fn arc_lengths() {
    let c = unit_circle();
    assert_eq!(
        c.length_between(0.0, FRAC_PI_2).unwrap(),
        1.5707963268108078
    );
    assert_eq!(c.length_between(0.0, TAU).unwrap(), 6.28318530724323);
    assert_eq!(c.length_between(0.0, 1.0).unwrap(), 1.010798051643949);
    assert_eq!(c.length_between(1.0, 0.0).unwrap(), -1.010798051643949);
    assert_eq!(c.parameter_at_length(0.0, 1.0).unwrap(), 0.9896379018574396);
    // 2D: a length past the end returns the end.
    assert_eq!(c.parameter_at_length(0.0, 7.0).unwrap(), TAU);
    let c3 = convert::circle(Point3::ORIGIN, Vector3::X, Vector3::Y, 1.0).unwrap();
    // 3D: the solver gives up with 0.
    assert_eq!(c3.parameter_at_length(0.0, 7.0).unwrap(), 0.0);
    // A negative length before the start: 2D returns the start, 3D bisects down to the
    // first parameter interval narrower than the length resolution.
    assert_eq!(c.parameter_at_length(1.0, -5.0).unwrap(), 0.0);
    assert_eq!(
        c3.parameter_at_length(1.0, -5.0).unwrap(),
        9.143237995419748e-11
    );
    // The end point is the last span's power expansion evaluated at 2π.
    assert_eq!(
        unit_circle().end_points(),
        (p2(1.0, 0.0), p2(1.0, -2.3590413354800427e-16))
    );
}

#[test]
fn parameter_at_length_where_the_curve_stops() {
    let pts = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)];
    let k = [0.0, 0.0, 0.5, 1.0, 1.0];
    let c = NurbsCurve3::create_non_rational(&pts, 1, &k, false).unwrap();
    // The speed jumps at 0.5, which each piece reads from the span on its right.
    assert_eq!(c.length_between(0.0, 1.0).unwrap(), 0.9998512817970026);
    assert_eq!(c.parameter_at_length(0.0, 1.0).unwrap(), 0.0);
    assert!((c.parameter_at_length(0.0, 0.5).unwrap() - 0.25).abs() < 1e-12);
    let flat: Vec<Point2> = pts.iter().map(|p| p2(p.x, p.y)).collect();
    let c2 = NurbsCurve2::create_non_rational(&flat, 1, &k, false).unwrap();
    assert_eq!(c2.parameter_at_length(0.0, 1.0).unwrap(), 1.0);
}
