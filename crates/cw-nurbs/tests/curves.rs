//! Unit tests of NURBS curves with exact golden values.

mod common;

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};

use common::{dist, p2, p3, reference_point};
use cw_math::eval::{CurveEvaluator, EvalError};
use cw_math::{Matrix4, Point2, Point3, Vector2, Vector3};
use cw_nurbs::point::Homogeneous;
use cw_nurbs::{NurbsCurve2, NurbsCurve3, convert};

fn bezier2() -> NurbsCurve2 {
    NurbsCurve2::create_non_rational(
        &[p2(0.0, 0.0), p2(1.0, 2.0), p2(2.0, 0.0)],
        2,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        false,
    )
    .unwrap()
}

fn quarter_circle() -> NurbsCurve2 {
    NurbsCurve2::create_rational(
        &[p2(1.0, 0.0), p2(1.0, 1.0), p2(0.0, 1.0)],
        2,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        &[1.0, FRAC_1_SQRT_2, 1.0],
        false,
    )
    .unwrap()
}

/// Piegl & Tiller's example curve: degree 2, knots {0,0,0,1,2,3,4,4,5,5,5}.
fn example_curve() -> NurbsCurve3 {
    let pts: Vec<Point3> = (0..8)
        .map(|i| p3(i as f64, ((i * 7) % 5) as f64, (i % 3) as f64))
        .collect();
    NurbsCurve3::create_non_rational(
        &pts,
        2,
        &[0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0, 5.0, 5.0, 5.0],
        false,
    )
    .unwrap()
}

#[test]
fn bezier_golden_values() {
    let c = bezier2();
    let d = c.evaluate(0.5, 3).unwrap();
    assert_eq!(d.point, p2(1.0, 1.0));
    assert_eq!(d.d1, Vector2::new(2.0, 0.0));
    assert_eq!(d.d2, Vector2::new(0.0, -8.0));
    assert_eq!(d.d3, Vector2::ZERO);
    // Plain points by de Boor's algorithm on a curve not yet used for derivatives.
    let c = bezier2();
    assert_eq!(c.point_at(0.0).unwrap(), p2(0.0, 0.0));
    // The end parameter evaluates the last span's power expansion about a centre just
    // below it, which is exact only to rounding.
    assert!(c.point_at(1.0).unwrap().distance_to(p2(2.0, 0.0)) < 1e-15);
    assert_eq!(c.first_derivative(0.0).unwrap(), Vector2::new(2.0, 4.0));
    assert_eq!(c.parameter_extents(), Some((0.0, 1.0)));
}

#[test]
fn rational_quarter_circle() {
    let c = quarter_circle();
    let p = c.point_at(0.5).unwrap();
    assert!((p.x - FRAC_1_SQRT_2).abs() < 1e-15 && (p.y - FRAC_1_SQRT_2).abs() < 1e-15);
    // C'(0) = 2 (w1 / w0) (P1 − P0).
    let d = c.first_derivative(0.0).unwrap();
    assert!((d.x).abs() < 1e-15 && (d.y - 2.0 * FRAC_1_SQRT_2).abs() < 1e-15);
    for i in 0..=20 {
        let t = i as f64 / 20.0;
        let p = c.point_at(t).unwrap();
        assert!((p.x.hypot(p.y) - 1.0).abs() < 1e-15);
        let (_, k) = c.curvature(t).unwrap();
        assert!((k - 1.0).abs() < 1e-12, "curvature {k}");
    }
    let len = c.length_between(0.0, 1.0).unwrap();
    assert!((len - PI / 2.0).abs() < 1e-10, "{len}");
}

#[test]
fn rational_derivatives_match_finite_differences() {
    let c = convert::elliptical_arc(
        p3(1.0, 2.0, 3.0),
        Vector3::X,
        Vector3::Y,
        3.0,
        1.5,
        0.2,
        5.0,
    )
    .unwrap();
    // Only the first two orders: a rational curve's third derivative follows its own
    // formula, which is not the exact quotient-rule derivative.
    let h = 1e-5;
    // Sample away from the knots (the derivatives are only one-sided there).
    for i in 0..20 {
        let t = 0.2 + 4.8 * (i as f64 + 0.37) / 20.0;
        let d = c.evaluate(t, 3).unwrap();
        let a = c.evaluate(t - h, 2).unwrap();
        let b = c.evaluate(t + h, 2).unwrap();
        let fd1 = (b.point - a.point) / (2.0 * h);
        let fd2 = (b.d1 - a.d1) / (2.0 * h);
        assert!((d.d1 - fd1).length() < 1e-6 * d.d1.length().max(1.0));
        assert!((d.d2 - fd2).length() < 1e-5 * d.d2.length().max(1.0));
    }
}

#[test]
fn near_overflow_control_points_keep_the_derivative_finite() {
    // Control points of ±6e307 differ by 1.2e308 across the first span: its power expansion
    // keeps the difference finite, so the derivative is 1.2e308 rather than Inf.
    let sub = f64::from_bits(1);
    let c = NurbsCurve3::create_rational(
        &[p3(-6e307, 0.0, 0.0), p3(6e307, 0.0, 0.0), p3(0.0, 0.0, sub)],
        1,
        &[0.0, 0.0, 1.0, 2.0, 2.0],
        &[1.0, 1.0, 0.5],
        false,
    )
    .unwrap();
    for t in [0.25, 0.5, 0.75] {
        let d = c.evaluate(t, 1).unwrap();
        assert!(d.d1.x.is_finite(), "t={t}: d1 = {:?}", d.d1);
        assert!(
            (d.d1.x - 1.2e308).abs() <= 1.2e308 * 1e-9,
            "t={t}: d1.x = {} vs the Cartesian derivative 1.2e308",
            d.d1.x
        );
    }
}

#[test]
fn evaluation_matches_reference() {
    let c = example_curve();
    for i in 0..=50 {
        let t = 5.0 * i as f64 / 50.0;
        assert!(dist(c.point_at(t).unwrap(), reference_point(&c, t)) < 1e-12);
    }
}

#[test]
fn data_round_trip_and_set() {
    let pts = [p3(0.0, 0.0, 0.0), p3(1.0, 0.1, 0.0), p3(2.0, 1.0, 0.3)];
    let k = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let mut c = NurbsCurve3::create_rational(&pts, 2, &k, &[1.0, 0.5, 2.0], false).unwrap();
    let d = c.get_data();
    assert_eq!(d.control_points, pts);
    assert_eq!(d.degree, 2);
    assert_eq!(d.knots, k);
    assert!(d.is_rational);
    assert_eq!(d.weights, vec![1.0, 0.5, 2.0]);
    assert!(!d.is_periodic);
    assert_eq!(c.control_point_count(), 3);
    assert_eq!(c.knot_count(), 6);

    // A failed set leaves the curve unchanged.
    let before = c.clone();
    assert!(c.set(&pts, 5, &k, false, &[], false).is_err());
    assert_eq!(c, before);
    c.set(&pts, 2, &k, false, &[9.0], false).unwrap();
    assert!(!c.is_rational());
    assert!(c.get_data().weights.is_empty());
    assert_eq!(c.weights(), None);
}

#[test]
fn out_of_range_and_non_finite_parameters() {
    let c = bezier2();
    assert!(matches!(
        c.point_at(1.1),
        Err(EvalError::ParameterOutOfRange { .. })
    ));
    // A NaN parameter passes the range test and evaluates to NaN.
    assert!(c.point_at(f64::NAN).unwrap().x.is_nan());
    // A parameter whose point is within the point tolerance of the end is accepted and
    // evaluated where it is.
    assert!(c.point_at(1.0 + 1e-12).unwrap().distance_to(p2(2.0, 0.0)) < 1e-10);
}

#[test]
fn a_circle_is_closed_but_not_periodic() {
    let circle = convert::circle(Point2::ORIGIN, Vector2::X, Vector2::Y, 2.0).unwrap();
    assert!(circle.is_closed());
    assert!(!circle.is_periodic());
    assert!(!bezier2().is_closed());
}

#[test]
fn reverse_keeps_shape_and_range() {
    let c = example_curve();
    let mut r = c.clone();
    r.reverse();
    assert_eq!(r.parameter_range(), c.parameter_range());
    assert_eq!(
        r.knots(),
        &[0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0, 5.0]
    );
    for i in 0..=50 {
        let t = 5.0 * i as f64 / 50.0;
        assert!(dist(c.point_at(t).unwrap(), r.point_at(5.0 - t).unwrap()) < 1e-12);
    }
    r.reverse();
    assert_eq!(r, c);
}

#[test]
fn closest_point_projection() {
    let c = example_curve();
    for i in 0..=40 {
        let t = 5.0 * i as f64 / 40.0;
        let p = c.point_at(t).unwrap();
        let s = c.parameter_at_point(p).unwrap();
        assert!(c.point_at(s).unwrap().distance_to(p) < 1e-9, "t {t} s {s}");
    }
    let circle = convert::circle(Point3::ORIGIN, Vector3::X, Vector3::Y, 1.0).unwrap();
    // A point off the circle projects radially.
    let q = p3(3.0 * 0.6, 3.0 * 0.8, 1.0);
    let t = circle.parameter_at_point(q).unwrap();
    let p = circle.point_at(t).unwrap();
    assert!((p.x - 0.6).abs() < 1e-10 && (p.y - 0.8).abs() < 1e-10);
    let mut out = [0.0; 2];
    circle
        .parameters_at_points(&[q, p3(0.0, -2.0, 0.0)], &mut out)
        .unwrap();
    assert!((circle.point_at(out[1]).unwrap().y + 1.0).abs() < 1e-10);
}

#[test]
fn arc_length_of_circle_and_line() {
    let circle = convert::circle(Point2::ORIGIN, Vector2::X, Vector2::Y, 2.0).unwrap();
    // The circle's parameter is its angle.
    let len = circle.length_between(0.0, TAU).unwrap();
    assert!((len - 2.0 * TAU).abs() < 1e-9, "{len}");
    // A reversed interval gives the negated length.
    assert_eq!(circle.length_between(TAU, 0.0).unwrap(), -len);
    let line = convert::line_segment(p3(0.0, 0.0, 0.0), p3(3.0, 4.0, 0.0)).unwrap();
    // A line's parameter is its chord length.
    assert_eq!(line.parameter_range().end, 5.0);
    assert!((line.length_between(0.0, 5.0).unwrap() - 5.0).abs() < 1e-12);
    let t = line.parameter_at_length(0.0, 2.5).unwrap();
    assert!((t - 2.5).abs() < 1e-12);
}

#[test]
fn batch_evaluation_matches_single() {
    let c = example_curve();
    let params: Vec<f64> = (0..100).map(|i| 5.0 * i as f64 / 99.0).collect();
    let mut pts = vec![Point3::ORIGIN; 100];
    let mut d1 = vec![Vector3::ZERO; 100];
    let mut d2 = vec![Vector3::ZERO; 100];
    let mut d3 = vec![Vector3::ZERO; 100];
    let mut tan = vec![Vector3::ZERO; 100];
    c.points_at(&params, &mut pts).unwrap();
    c.first_derivatives(&params, &mut d1).unwrap();
    c.second_derivatives(&params, &mut d2).unwrap();
    c.third_derivatives(&params, &mut d3).unwrap();
    c.tangents(&params, &mut tan).unwrap();
    for (i, &t) in params.iter().enumerate() {
        let d = c.evaluate(t, 3).unwrap();
        assert_eq!(pts[i], c.point_at(t).unwrap());
        assert_eq!(d1[i], d.d1);
        assert_eq!(d2[i], d.d2);
        assert_eq!(d3[i], d.d3);
        assert_eq!(tan[i], c.tangent(t).unwrap());
    }
    assert!(matches!(
        c.points_at(&params, &mut pts[..3]),
        Err(EvalError::LengthMismatch { .. })
    ));
    assert!(c.points_at(&[1.0, 9.0], &mut pts[..2]).is_err());
}

#[test]
fn conversions() {
    let arc = convert::circular_arc(Point2::ORIGIN, Vector2::X, Vector2::Y, 1.0, 0.0, PI).unwrap();
    assert_eq!(arc.degree(), 2);
    assert_eq!(arc.control_point_count(), 5);
    // The knots are the angles.
    assert_eq!(
        arc.knots(),
        &[0.0, 0.0, 0.0, FRAC_PI_2, FRAC_PI_2, PI, PI, PI]
    );
    let w = arc.weights().unwrap();
    assert_eq!(w[0], 1.0);
    assert!((w[1] - FRAC_1_SQRT_2).abs() < 1e-16);
    for i in 0..=20 {
        let p = arc.point_at(PI * i as f64 / 20.0).unwrap();
        assert!((p.x.hypot(p.y) - 1.0).abs() < 1e-15);
        assert!(p.y >= -1e-15);
    }
    let circle = convert::circle(Point3::ORIGIN, Vector3::X, Vector3::Y, 1.0).unwrap();
    assert_eq!(circle.control_point_count(), 9);
    let ell = convert::elliptical_arc(Point2::ORIGIN, Vector2::X, Vector2::Y, 3.0, 2.0, 0.0, TAU)
        .unwrap();
    for i in 0..=40 {
        let p = ell.point_at(TAU * i as f64 / 40.0).unwrap();
        assert!(((p.x / 3.0).powi(2) + (p.y / 2.0).powi(2) - 1.0).abs() < 1e-14);
    }
    assert!(convert::circular_arc(Point2::ORIGIN, Vector2::X, Vector2::Y, 0.0, 0.0, 1.0).is_err());
    let poly = convert::polyline(&[p2(0.0, 0.0), p2(1.0, 0.0), p2(1.0, 1.0)]).unwrap();
    assert_eq!(poly.knots(), &[0.0, 0.0, 1.0, 2.0, 2.0]);
    assert_eq!(poly.point_at(1.5).unwrap(), p2(1.0, 0.5));
}

#[test]
fn transform_moves_curve() {
    let mut c = example_curve();
    let before = c.point_at(1.3).unwrap();
    c.transform_by(&Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0)));
    let after = c.point_at(1.3).unwrap();
    assert!((after - before - Vector3::new(1.0, 2.0, 3.0)).length() < 1e-14);
}

#[test]
fn high_degree_uses_large_buffers() {
    let n = 14;
    let pts: Vec<Point3> = (0..n)
        .map(|i| p3(i as f64, (i as f64).sin(), 0.0))
        .collect();
    let knots = cw_nurbs::basis::clamped_uniform_knots(12, n);
    let c = NurbsCurve3::create_non_rational(&pts, 12, &knots, false).unwrap();
    for i in 0..=20 {
        let t = i as f64 / 20.0;
        assert!(dist(c.point_at(t).unwrap(), reference_point(&c, t)) < 1e-12);
    }
    let d = c.evaluate(0.3, 3).unwrap();
    assert!(d.d3.length() > 0.0);
}

#[test]
fn extreme_but_valid_weights_evaluate_finitely() {
    let pts = [p3(2.0, 0.0, 0.0), p3(4.0, 1.0, 0.0)];
    let k = [0.0, 0.0, 1.0, 1.0];
    let plain = NurbsCurve3::create_non_rational(&pts, 1, &k, false).unwrap();
    // A common factor on all weights does not change the geometry, however large or small.
    for w in [1e-200, 1e200] {
        let c = NurbsCurve3::create_rational(&pts, 1, &k, &[w, w], false).unwrap();
        // The given weights are kept for data access.
        assert_eq!(c.get_data().weights, vec![w, w]);
        for i in 0..=4 {
            let t = i as f64 / 4.0;
            let d = c.evaluate(t, 2).unwrap();
            let e = plain.evaluate(t, 2).unwrap();
            assert!(dist(d.point, e.point) < 1e-14, "w {w} t {t}");
            assert!((d.d1 - e.d1).length() < 1e-14);
            assert!(d.d2.length() < 1e-14);
        }
    }
    // Ordinary weights are used exactly as given.
    let c = NurbsCurve3::create_rational(&pts, 1, &k, &[3.0, 5.0], false).unwrap();
    assert_eq!(c.homogeneous_points()[0], [6.0, 0.0, 0.0, 3.0]);
    // Weight values are not checked.
    assert!(NurbsCurve3::create_rational(&pts, 1, &k, &[1e-160, 1e160], false).is_ok());
}

#[test]
fn projection_is_not_fooled_by_many_close_decoys() {
    // One long segment crossing the query point, then nine short constant pieces 0.1 away
    // (separated by full-multiplicity knots). Their samples are closer than any sample of the
    // long segment, but the crossing must still be found.
    let mut pts = vec![p3(-300000.0, 0.0, 0.0), p3(700000.0, 0.0, 0.0)];
    let mut knots = vec![0.0, 0.0];
    for k in 1..10 {
        pts.push(p3(0.1, 0.0, 0.0));
        pts.push(p3(0.1, 0.0, 0.0));
        knots.extend([k as f64, k as f64]);
    }
    knots.extend([10.0, 10.0]);
    let c = NurbsCurve3::create_non_rational(&pts, 1, &knots, false).unwrap();
    let t = c.closest_parameter(p3(0.0, 0.0, 0.0));
    assert!((t - 0.3).abs() < 1e-12, "t {t}");
    assert!(c.point_at(t).unwrap().distance_to(Point3::ORIGIN) < 1e-9);
}

#[test]
fn projection_at_a_jump_returns_a_publicly_evaluable_parameter() {
    // Two segments [0, 1] and [10, 11] joined by a full-multiplicity knot at t = 1. The
    // point x = 1 is the left limit at t = 1, where the public evaluation gives x = 10.
    let pts: Vec<Point3> = [0.0, 1.0, 10.0, 11.0]
        .iter()
        .map(|&x| p3(x, 0.0, 0.0))
        .collect();
    let c =
        NurbsCurve3::create_non_rational(&pts, 1, &[0.0, 0.0, 1.0, 1.0, 2.0, 2.0], false).unwrap();
    for q in [p3(1.0, 0.0, 0.0), p3(1.5, 0.3, 0.0)] {
        let t = c.closest_parameter(q);
        assert!(t < 1.0, "t {t}");
        assert!(c.point_at(t).unwrap().distance_to(p3(1.0, 0.0, 0.0)) < 1e-12);
    }
    // At the right piece's start the parameter is the knot itself.
    let t = c.closest_parameter(p3(9.5, 0.0, 0.0));
    assert_eq!(t, 1.0);
}

#[test]
fn projection_of_off_curve_points_is_globally_closest() {
    // A wiggly cubic: compare against a dense brute-force search.
    let c = example_curve();
    for (i, q) in [
        p3(2.0, 5.0, 1.0),
        p3(-1.0, 0.0, 0.0),
        p3(4.0, 2.0, -3.0),
        p3(7.5, 1.0, 2.0),
        p3(3.3, 3.3, 3.3),
    ]
    .into_iter()
    .enumerate()
    {
        let t = c.closest_parameter(q);
        let d = c.point_at(t).unwrap().distance_to(q);
        let brute = (0..=50_000)
            .map(|k| {
                c.point_at(5.0 * k as f64 / 50_000.0)
                    .unwrap()
                    .distance_to(q)
            })
            .fold(f64::INFINITY, f64::min);
        assert!(d <= brute + 1e-12, "case {i}: {d} vs {brute}");
    }
}

#[test]
fn rational_length_with_concentrated_speed() {
    // A straight rational segment of length 1 whose speed `w/((1−t)+w·t)²` is concentrated
    // near t = 0. With two weights the end-weight rule does not apply, and the Romberg
    // integration keeps its own convergence test: it converges with a small error, stops
    // early on two agreeing rows, or never converges and counts the span as 0 (leaving
    // only the end piece `speed·1e-9`).
    for (w, len, t3, t2) in [
        (
            1e3,
            1.0000012215593916,
            0.000999000998871727,
            0.000999000998871727,
        ),
        (
            1e6,
            1.5273875288540966,
            9.999989998704373e-07,
            9.999989998704373e-07,
        ),
        (1e12, 1.0000000010000001e-21, 0.0, 1.0),
    ] {
        let c = NurbsCurve3::create_rational(
            &[p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)],
            1,
            &[0.0, 0.0, 1.0, 1.0],
            &[1.0, w],
            false,
        )
        .unwrap();
        assert_eq!(c.length_between(0.0, 1.0).unwrap(), len, "w {w}");
        assert_eq!(c.parameter_at_length(0.0, 0.5).unwrap(), t3, "w {w}");
        let c2 = NurbsCurve2::create_rational(
            &[p2(0.0, 0.0), p2(1.0, 0.0)],
            1,
            &[0.0, 0.0, 1.0, 1.0],
            &[1.0, w],
            false,
        )
        .unwrap();
        assert_eq!(c2.parameter_at_length(0.0, 0.5).unwrap(), t2, "w {w}");
    }
    // A quarter circle with an extreme but exact reweighting keeps its shape. Its first
    // weight is below a tenth of the second, so its first span (here the only one) is
    // left out of the length.
    let q = NurbsCurve2::create_rational(
        &[p2(1.0, 0.0), p2(1.0, 1.0), p2(0.0, 1.0)],
        2,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        &[1.0, 1e4 * FRAC_1_SQRT_2, 1e8],
        false,
    )
    .unwrap();
    for i in 0..=10 {
        let p = q.point_at(i as f64 / 10.0).unwrap();
        assert!((p.x.hypot(p.y) - 1.0).abs() < 1e-14);
    }
    assert_eq!(q.length_between(0.0, 1.0).unwrap(), 0.0);
}

#[test]
fn strokes_follow_the_curve_and_check_their_arguments() {
    // Every chord of a stroked circle arc stays within the tolerance.
    let circle = convert::circle(Point2::ORIGIN, Vector2::X, Vector2::Y, 3.0).unwrap();
    let tol = 1e-3;
    let mut out = Vec::new();
    circle.strokes(0.0, 1.0, tol, &mut out).unwrap();
    assert_eq!(out.first(), Some(&circle.point_at(0.0).unwrap()));
    assert!(dist2d(*out.last().unwrap(), circle.point_at(1.0).unwrap()) < 1e-15);
    for w in out.windows(2) {
        let mid = Point2::new(0.5 * (w[0].x + w[1].x), 0.5 * (w[0].y + w[1].y));
        // Sagitta of the chord: radius minus the distance of its midpoint to the centre.
        assert!(3.0 - mid.x.hypot(mid.y) <= tol);
    }
    // A reversed interval runs from its first parameter to its second.
    circle.strokes(1.0, 0.0, tol, &mut out).unwrap();
    assert!(dist2d(*out.first().unwrap(), circle.point_at(1.0).unwrap()) < 1e-15);
    assert_eq!(out.last(), Some(&p2(3.0, 0.0)));
    assert!(matches!(
        circle.strokes(0.0, 1.0, 0.0, &mut out),
        Err(EvalError::InvalidTolerance)
    ));
}

fn dist2d(a: Point2, b: Point2) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

/// Rational Bézier evaluation of a homogeneous polygon (projective de Casteljau), returned
/// in homogeneous form.
fn bezier_homogeneous(poly: &[Homogeneous], t: f64) -> Homogeneous {
    let p = poly.len() - 1;
    let mut d = poly.to_vec();
    for r in 1..=p {
        for j in (r..=p).rev() {
            for k in 0..4 {
                d[j][k] = (1.0 - t) * d[j - 1][k] + t * d[j][k];
            }
        }
    }
    d[p]
}

#[test]
fn bezier_decomposition_matches_evaluation() {
    // Piegl & Tiller's example curve: degree 2, knots {0,0,0,1,2,3,4,4,5,5,5}. The distinct
    // knots are 0…5, so five polygons of degree + 1 = 3 homogeneous points.
    let c = example_curve();
    let segs = c.bezier_segments();
    assert_eq!(segs.len(), 5);
    let bounds = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0];
    for (i, seg) in segs.iter().enumerate() {
        assert_eq!(seg.len(), 3);
        let (lo, hi) = (bounds[i], bounds[i + 1]);
        // The polygon joins the curve at the knots and at samples inside the span.
        for t in [lo, lo + 0.25 * (hi - lo), lo + 0.75 * (hi - lo), hi] {
            let tn = (t - lo) / (hi - lo);
            let h = bezier_homogeneous(seg, tn);
            let q = c.point_at(t).unwrap();
            assert!(
                (h[0] / h[3] - q.x).abs() < 1e-12
                    && (h[1] / h[3] - q.y).abs() < 1e-12
                    && (h[2] / h[3] - q.z).abs() < 1e-12,
                "span {i} at {t}: {h:?} vs {q:?}"
            );
        }
    }
    // Consecutive polygons meet at the shared knot.
    for w in segs.windows(2) {
        assert!(
            w[0][2]
                .iter()
                .zip(&w[1][0])
                .all(|(a, b)| (a - b).abs() < 1e-12)
        );
    }
}

#[test]
fn bezier_decomposition_skips_degenerate_spans() {
    // Knots [0,0,0, 1,1, 2,2,2]: the interior knot 1 has multiplicity two, equal to the
    // degree, which is below the jump multiplicity (degree + 1): the curve stays continuous
    // there, so the two nonempty spans [0, 1] and [1, 2] of the active domain emit polygons
    // that meet at the knot. The zero-width span [1, 1] carries no polynomial piece and is
    // skipped.
    let c = NurbsCurve3::create_non_rational(
        &[
            p3(0.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(2.0, 1.0, 0.0),
            p3(3.0, 1.0, 0.0),
            p3(4.0, 0.0, 0.0),
        ],
        2,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0],
        false,
    )
    .unwrap();
    let segs = c.bezier_segments();
    assert_eq!(segs.len(), 2);
    // Independent expected values: the clamped ends reproduce the first and last control
    // points, and at the interior knot only the basis function N_2 is nonzero, so both
    // polygons' shared endpoint is the control point (2, 1, 0) = C(1).
    assert_eq!(segs[0][0], [0.0, 0.0, 0.0, 1.0]);
    assert_eq!(segs[1][2], [4.0, 0.0, 0.0, 1.0]);
    for h in [segs[0][2], segs[1][0]] {
        assert!((h[0] - 2.0).abs() < 1e-12 && (h[1] - 1.0).abs() < 1e-12);
        assert_eq!(h[2], 0.0);
        assert_eq!(h[3], 1.0);
    }
}

#[test]
fn bezier_extraction_keeps_a_far_out_control_point() {
    // The control coordinate 1e20 lies far outside the active span, so the blossom's
    // knot-distance ratio at the shared knot rounds to 1. Both coefficients are formed from
    // the knot distances, so the 1e20 point's tiny basis weight is kept and both polygons
    // meet at x = 1 at the shared knot t = -1.
    let c = NurbsCurve3::create_non_rational(
        &[
            p3(0.0, 0.0, 0.0),
            p3(1e20, 0.0, 0.0),
            p3(0.0, 0.0, 0.0),
            p3(0.0, 0.0, 0.0),
        ],
        2,
        &[-1e20, -1e20, -1e20, -1.0, 0.0, 0.0, 0.0],
        false,
    )
    .unwrap();
    let segs = c.bezier_segments();
    assert_eq!(segs.len(), 2);
    assert_eq!(segs[0][2], [1.0, 0.0, 0.0, 1.0]);
    assert_eq!(segs[1][0], [1.0, 0.0, 0.0, 1.0]);
}

#[test]
fn bezier_extraction_of_f64_max_control_points_stays_finite() {
    // With all four X coords equal to f64::MAX, a direct blend of two independently rounded
    // coefficients would overflow at the shared knot (and a later 0 · Inf give NaN). The
    // overflow-safe convex blend keeps the extracted polygons finite and next to the
    // constant control point.
    let m = f64::MAX;
    let c = NurbsCurve3::create_non_rational(
        &[
            p3(m, 0.0, 0.0),
            p3(m, 0.0, 0.0),
            p3(m, 0.0, 0.0),
            p3(m, 0.0, 0.0),
        ],
        2,
        &[-15.0, -15.0, -15.0, 1.099_999_999_999_999_9, 2.0, 2.0, 2.0],
        false,
    )
    .unwrap();
    let segs = c.bezier_segments();
    assert_eq!(segs.len(), 2);
    for (i, seg) in segs.iter().enumerate() {
        for (j, h) in seg.iter().enumerate() {
            assert!(
                h.iter().all(|v| v.is_finite()),
                "segment {i} point {j} is non-finite: {h:?}"
            );
            // The curve is the constant point (f64::MAX, 0, 0): every polygon point stays
            // next to it instead of drifting to Inf or NaN.
            assert!(
                (h[0] - m).abs() <= m * 1e-9,
                "segment {i} point {j}: x = {} drifted from {m}",
                h[0]
            );
            assert!(h[3] > 0.5, "segment {i} point {j}: weight = {}", h[3]);
        }
    }
    // The two polygons still meet at the shared knot.
    let (l, r) = (segs[0][2][0], segs[1][0][0]);
    assert!((l - r).abs() <= m * 1e-9, "shared knot: {l} vs {r}");
}

/// Largest point distance between two curves over `n` samples of `a`'s range.
fn max_gap<P: cw_nurbs::ControlPoint>(
    a: &cw_nurbs::NurbsCurve<P>,
    b: &cw_nurbs::NurbsCurve<P>,
    n: usize,
) -> f64 {
    let r = a.parameter_range();
    (0..=n)
        .map(|i| {
            let t = r.start + (r.end - r.start) * i as f64 / n as f64;
            let (p, q) = (a.eval_at(t, 0)[0], b.eval_at(t, 0)[0]);
            (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f64>().sqrt()
        })
        .fold(0.0, f64::max)
}

#[test]
fn kernel_operations_keep_the_geometry() {
    let p: [Point2; 5] = std::array::from_fn(|i| p2(i as f64, (i * i) as f64));
    let periodic =
        NurbsCurve2::create_non_rational(&p, 2, &[0.0, 1.0, 2.0, 3.0, 4.0], true).unwrap();
    let w = FRAC_1_SQRT_2;
    let arc = NurbsCurve2::create_rational(
        &[p2(1.0, 0.0), p2(1.0, 1.0), p2(0.0, 1.0)],
        2,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        &[1.0, w, 1.0],
        false,
    )
    .unwrap();
    for c in [periodic, arc] {
        let clamped = c.to_clamped();
        assert!(!clamped.is_periodic());
        assert_eq!(clamped.parameter_range(), c.parameter_range());
        assert!(max_gap(&c, &clamped, 40) < 1e-12);

        let r = c.parameter_range();
        let mid = r.start + 0.375 * (r.end - r.start);
        let mut inserted = c.clone();
        assert_eq!(inserted.insert_knot(mid, 2).unwrap(), 2);
        assert_eq!(inserted.degree(), 2);
        assert!(max_gap(&c, &inserted, 40) < 1e-12);
        assert!(inserted.clone().insert_knot(r.end + 1.0, 1).is_err());
        assert!(inserted.clone().insert_knot(f64::NAN, 1).is_err());

        let mut elevated = c.clone();
        elevated.elevate_degree(2);
        assert_eq!(elevated.degree(), 4);
        assert_eq!(elevated.is_rational(), c.is_rational());
        assert!(max_gap(&c, &elevated, 40) < 1e-12);

        let (before, after) = c.split_at(mid).unwrap();
        assert_eq!(before.parameter_range().end, mid);
        assert_eq!(after.parameter_range().start, mid);
        assert!(max_gap(&before, &c, 20) < 1e-12);
        assert!(max_gap(&after, &c, 20) < 1e-12);
        assert!(c.split_at(r.start).is_err() && c.split_at(r.end).is_err());
    }
}

/// A curve a kernel file stores periodic is held clamped as stored: its period is its
/// range's length, a parameter outside the range evaluates where it lands after whole
/// periods, and reversing it keeps it so. Unmarked, the same curve extrapolates.
#[test]
fn kernel_periodic_curve_wraps_its_parameter() {
    let square = [
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(0.0, 0.0, 0.0),
    ];
    let knots = [0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0];
    let plain = NurbsCurve3::create_non_rational(&square, 1, &knots, false).unwrap();
    assert!(!plain.is_kernel_periodic());
    assert_eq!(plain.period(), None);
    let mut c = plain.clone().with_kernel_periodic(true);
    assert!(c.is_kernel_periodic());
    assert_eq!(c.period(), Some(4.0));
    let at = |c: &NurbsCurve3, t: f64| {
        let [p, ..] = c.eval_at(t, 0);
        p3(p[0], p[1], p[2])
    };
    for t in [0.5, 1.25, 2.0, 3.75] {
        assert!(dist(at(&c, t + 4.0), at(&c, t)) < 1e-12, "{t} + period");
        assert!(dist(at(&c, t - 8.0), at(&c, t)) < 1e-12, "{t} - 2 periods");
    }
    // Past the end, the unmarked curve runs on along its last span.
    assert!(dist(at(&plain, 4.5), p3(0.0, 0.5, 0.0)) > 0.4);
    assert!(dist(at(&c, 4.5), p3(0.5, 0.0, 0.0)) < 1e-12);
    c.reverse();
    assert!(c.is_kernel_periodic());
    assert_eq!(c.period(), Some(4.0));
}
