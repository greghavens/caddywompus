//! Unit tests of NURBS curves with exact golden values.

mod common;

use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};

use common::{dist, p2, p3, reference_point};
use cw_math::eval::{CurveEvaluator, EvalError, numeric};
use cw_math::{Matrix4, Point2, Point3, Vector2, Vector3};
use cw_nurbs::point::Homogeneous;
use cw_nurbs::{NurbsCurve2, NurbsCurve3, NurbsError, convert};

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
    assert_eq!(c.point_at(0.0).unwrap(), p2(0.0, 0.0));
    assert_eq!(c.point_at(1.0).unwrap(), p2(2.0, 0.0));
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
    // The adaptive integral stops at a relative accuracy of about 1e-10.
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
    let h = 1e-5;
    // Sample away from the knots (the derivatives are only one-sided there).
    for i in 0..20 {
        let t = (i as f64 + 0.37) / 20.0;
        let d = c.evaluate(t, 3).unwrap();
        let a = c.evaluate(t - h, 2).unwrap();
        let b = c.evaluate(t + h, 2).unwrap();
        let fd1 = (b.point - a.point) / (2.0 * h);
        let fd2 = (b.d1 - a.d1) / (2.0 * h);
        let fd3 = (b.d2 - a.d2) / (2.0 * h);
        assert!((d.d1 - fd1).length() < 1e-6 * d.d1.length().max(1.0));
        assert!((d.d2 - fd2).length() < 1e-5 * d.d2.length().max(1.0));
        assert!((d.d3 - fd3).length() < 1e-4 * d.d3.length().max(1.0));
    }
}

#[test]
fn rescued_cache_keeps_the_derivative_finite() {
    // Re-review finding 3: the cache-scale rescue doubles the homogeneous X components to
    // 2.4e308, which overflows the first span's homogeneous derivative accumulation while
    // the Cartesian quotient — the actual derivative — is finite (1.2e308). Evaluation
    // retries on the cache scaled by exact powers of two, so the derivative stays finite
    // and exact instead of turning Inf.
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
fn all_subnormal_weights_and_coordinates_are_accepted() {
    // Re-review finding 4: every weight and every X coord is the smallest positive
    // subnormal. Scaling the weights to 1 keeps every coordinate exactly, but the required
    // factor 2^1074 does not fit an f64 scale — the search tracks the factor as an integer
    // exponent (applied through exact powers of two), so the representable cache is found
    // and the input is accepted instead of refused.
    let sub = f64::from_bits(1);
    let pts = [p3(sub, 0.0, 0.0), p3(sub, 0.0, 0.0)];
    let ws = [sub, sub];
    let c = NurbsCurve3::create_rational(&pts, 1, &[0.0, 0.0, 1.0, 1.0], &ws, false).unwrap();
    // The rescue scales both weights to 1; each product is the subnormal coordinate itself.
    assert_eq!(
        c.homogeneous_points(),
        [[sub, 0.0, 0.0, 1.0], [sub, 0.0, 0.0, 1.0]]
    );
    // The geometry is unchanged: the corner is control point 0 exactly.
    assert_eq!(c.control_points(), &[pts[0], pts[1]]);
    assert_eq!(c.point_at(0.0).unwrap().distance_to(pts[0]), 0.0);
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
fn validation_errors() {
    let pts = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(2.0, 1.0, 0.0)];
    let k = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let e = |r: Result<NurbsCurve3, NurbsError>| r.unwrap_err();
    assert_eq!(
        e(NurbsCurve3::create_non_rational(
            &pts[..1],
            1,
            &[0.0, 0.0, 1.0],
            false
        )),
        NurbsError::InvalidArgument("controlPoints")
    );
    assert_eq!(
        e(NurbsCurve3::create_non_rational(
            &[p3(f64::NAN, 0.0, 0.0), pts[1]],
            1,
            &[0.0, 0.0, 1.0, 1.0],
            false
        )),
        NurbsError::InvalidArgument("controlPoints")
    );
    assert_eq!(
        e(NurbsCurve3::create_non_rational(&pts, 0, &k, false)),
        NurbsError::InvalidArgument("degree")
    );
    assert_eq!(
        e(NurbsCurve3::create_non_rational(&pts, 3, &k, false)),
        NurbsError::InvalidArgument("degree")
    );
    assert_eq!(
        e(NurbsCurve3::create_non_rational(&pts, 26, &k, false)),
        NurbsError::InvalidArgument("degree")
    );
    assert_eq!(
        e(NurbsCurve3::create_non_rational(&pts, 2, &k[..5], false)),
        NurbsError::InvalidArgument("knots")
    );
    assert_eq!(
        e(NurbsCurve3::create_non_rational(
            &pts,
            2,
            &[0.0, 0.0, 0.0, 1.0, 0.5, 1.0],
            false
        )),
        NurbsError::InvalidArgument("knots")
    );
    assert_eq!(
        e(NurbsCurve3::create_rational(
            &pts,
            2,
            &k,
            &[1.0, 1.0],
            false
        )),
        NurbsError::InvalidArgument("weights")
    );
    assert_eq!(
        e(NurbsCurve3::create_rational(
            &pts,
            2,
            &k,
            &[1.0, 0.0, 1.0],
            false
        )),
        NurbsError::InvalidArgument("weights")
    );
    assert_eq!(
        e(NurbsCurve3::create_rational(
            &pts,
            2,
            &k,
            &[1.0, -1.0, 1.0],
            false
        )),
        NurbsError::InvalidArgument("weights")
    );
    // Check order: control points before degree before knots before weights.
    assert_eq!(
        e(NurbsCurve3::create_rational(&pts[..1], 0, &[], &[], false)),
        NurbsError::InvalidArgument("controlPoints")
    );
    assert_eq!(
        e(NurbsCurve3::create_rational(&pts, 0, &[], &[], false)),
        NurbsError::InvalidArgument("degree")
    );
    assert_eq!(
        e(NurbsCurve3::create_rational(&pts, 2, &[], &[], false)),
        NurbsError::InvalidArgument("knots")
    );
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
    // NaN is accepted and gives NaN values.
    let p = c.point_at(f64::NAN).unwrap();
    assert!(p.x.is_nan() && p.y.is_nan());
    // A parameter whose point lies within 1e-10 of an end is accepted and evaluated where
    // it is (the end piece is extrapolated, not clamped); one farther out is rejected.
    let d = c.first_derivative(1.0).unwrap();
    let past = c.point_at(1.0 + 1e-12).unwrap();
    assert_eq!(past, c.evaluate(1.0 + 1e-12, 0).unwrap().point);
    assert!(past.distance_to(p2(2.0, 0.0)) <= 1e-10);
    let far = 1.0 + 2e-10 / d.length();
    assert!(matches!(
        c.point_at(far),
        Err(EvalError::ParameterOutOfRange { .. })
    ));
}

#[test]
fn closed_and_periodic() {
    let circle = convert::circle(Point2::ORIGIN, Vector2::X, Vector2::Y, 2.0).unwrap();
    assert!(circle.is_closed());
    assert!(!circle.is_periodic());
    assert!(!bezier2().is_closed());

    // A periodic uniform cubic: 6 control points, the last 3 repeating the first 3.
    let base = [p2(1.0, 0.0), p2(0.0, 1.0), p2(-1.0, 0.0), p2(0.0, -1.0)];
    let pts: Vec<Point2> = (0..7).map(|i| base[i % 4]).collect();
    let knots: Vec<f64> = (0..11).map(f64::from).collect();
    let c = NurbsCurve2::create_non_rational(&pts, 3, &knots, true).unwrap();
    assert!(c.is_periodic());
    assert!(c.is_closed());
    assert_eq!(c.period(), Some(4.0));
    assert_eq!(c.parameter_range().start, 3.0);
    assert_eq!(c.parameter_range().end, 7.0);
    // The evaluation repeats with the period, but the parameter rule is the bounded-curve
    // one: a parameter outside the range is accepted only where its point lies within the
    // equal-point tolerance of an end point.
    let a = c.point_at(3.7).unwrap();
    let b = c.evaluate(3.7 + 4.0 * 5.0, 0).unwrap().point;
    let m = c.evaluate(3.7 - 8.0, 0).unwrap().point;
    assert!(a.distance_to(b) < 1e-12 && a.distance_to(m) < 1e-12);
    assert_eq!(
        c.point_at(3.7 + 4.0 * 5.0),
        Err(EvalError::ParameterOutOfRange { parameter: 23.7 })
    );
    assert!(c.point_at(7.0 + 4.0).is_ok());
    // Smooth across the seam.
    let d0 = c.evaluate(3.0, 2).unwrap();
    let d1 = c.evaluate(7.0 - 1e-13, 2).unwrap();
    assert!(d0.point.distance_to(d1.point) < 1e-9);
    assert!((d0.d1 - d1.d1).length() < 1e-9);
    // Arc length over two periods is twice one period.
    let one = c.length_between(3.0, 7.0).unwrap();
    let two = c.length_between(3.0, 11.0).unwrap();
    assert!((two - 2.0 * one).abs() < 1e-10);
    // Extract across the seam.
    let e = c.extract(6.0, 4.0).unwrap();
    assert!(!e.is_periodic());
    assert_eq!(e.parameter_range().start, 6.0);
    assert_eq!(e.parameter_range().end, 8.0);
    for i in 0..=10 {
        let t = 6.0 + 0.2 * i as f64;
        assert!(
            e.point_at(t)
                .unwrap()
                .distance_to(c.evaluate(t, 0).unwrap().point)
                < 1e-12
        );
    }
    // Equal parameters give one full period.
    let full = c.extract(4.5, 4.5).unwrap();
    assert_eq!(
        full.parameter_range().end - full.parameter_range().start,
        4.0
    );
}

#[test]
fn periodic_mapping_survives_far_parameters() {
    // Re-review finding 5: periodic line, domain [-1e308, -9e307]. The wrap computed
    // `t - start` before reducing modulo the period; for t = 1e308 that subtraction
    // overflowed to infinity and the mapped parameter turned into NaN, which the checked
    // evaluator then refused. Both sides are reduced modulo the period first now, so the
    // documented mapping sequence stays finite on this range.
    let pts = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)];
    let c =
        NurbsCurve3::create_non_rational(&pts, 1, &[-1e308, -1e308, -9e307, -9e307], true).unwrap();
    let range = c.parameter_range();
    for t in [1e308, 9e307, 1.7e308, f64::MAX] {
        let m = c.map_parameter(t);
        assert!(m.is_finite(), "map_parameter({t:e}) = {m}");
        assert!(
            (range.start..=range.end).contains(&m),
            "map_parameter({t:e}) = {m} outside {range:?}"
        );
    }
    // The documented call sequence: the mapped parameter feeds span_of and evaluation.
    let m = c.map_parameter(1e308);
    let p = c.point_at(1e308).unwrap();
    assert!(p.distance_to(c.point_at(m).unwrap()) < 1e-12);
    // The same overflow on a domain whose start is more negative.
    let c2 =
        NurbsCurve3::create_non_rational(&pts, 1, &[-1.7e308, -1.7e308, -1.6e308, -1.6e308], true)
            .unwrap();
    let m2 = c2.map_parameter(1e308);
    assert!(m2.is_finite(), "map_parameter(1e308) = {m2}");
    assert!(
        c2.point_at(1e308)
            .unwrap()
            .distance_to(c2.point_at(m2).unwrap())
            < 1e-12
    );
}

#[test]
fn knot_insertion() {
    let c = example_curve();
    let mut d = c.clone();
    assert_eq!(d.insert_knot(2.5, 1).unwrap(), 1);
    assert_eq!(d.control_point_count(), 9);
    assert_eq!(
        d.knots(),
        &[0.0, 0.0, 0.0, 1.0, 2.0, 2.5, 3.0, 4.0, 4.0, 5.0, 5.0, 5.0]
    );
    // Multiplicity is capped at the degree.
    assert_eq!(d.insert_knot(4.0, 5).unwrap(), 0);
    assert_eq!(d.insert_knot(1.0, 5).unwrap(), 1);
    for i in 0..=50 {
        let t = 5.0 * i as f64 / 50.0;
        assert!(dist(c.point_at(t).unwrap(), d.point_at(t).unwrap()) < 1e-12);
    }
    assert_eq!(
        d.insert_knot(7.0, 1),
        Err(NurbsError::InvalidArgument("parameter"))
    );
    // Refinement.
    let mut r = c.clone();
    assert_eq!(r.refine_knots(&[0.5, 1.5, 1.5, 3.25]).unwrap(), 4);
    for i in 0..=50 {
        let t = 5.0 * i as f64 / 50.0;
        assert!(dist(c.point_at(t).unwrap(), r.point_at(t).unwrap()) < 1e-12);
    }
}

#[test]
fn knot_removal_undoes_insertion() {
    let c = example_curve();
    let mut d = c.clone();
    d.insert_knot(2.5, 2).unwrap();
    assert_eq!(d.remove_knot(2.5, 2, 1e-9), 2);
    assert_eq!(d.knots(), c.knots());
    for (a, b) in d.control_points().iter().zip(c.control_points()) {
        assert!(a.distance_to(*b) < 1e-12);
    }
    // A knot that changes the shape cannot be removed within a small tolerance.
    let mut e = c.clone();
    assert_eq!(e.remove_knot(2.0, 1, 1e-9), 0);
}

#[test]
fn degree_elevation() {
    let c = example_curve();
    let mut d = c.clone();
    d.elevate_degree(2).unwrap();
    assert_eq!(d.degree(), 4);
    // Interior knots gain the elevation; the ends stay clamped.
    assert_eq!(
        d.knots(),
        &[
            0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 3.0, 3.0, 3.0, 4.0, 4.0, 4.0,
            4.0, 5.0, 5.0, 5.0, 5.0, 5.0
        ]
    );
    assert_eq!(d.control_point_count(), d.knot_count() - 5);
    for i in 0..=50 {
        let t = 5.0 * i as f64 / 50.0;
        assert!(dist(c.point_at(t).unwrap(), d.point_at(t).unwrap()) < 1e-12);
    }
    let mut q = quarter_circle();
    q.elevate_degree(1).unwrap();
    for i in 0..=10 {
        let p = q.point_at(i as f64 / 10.0).unwrap();
        assert!((p.x.hypot(p.y) - 1.0).abs() < 1e-14);
    }
    assert_eq!(
        q.elevate_degree(30),
        Err(NurbsError::InvalidArgument("degree"))
    );
}

#[test]
fn extract_and_split() {
    let c = example_curve();
    let e = c.extract(0.5, 3.5).unwrap();
    assert_eq!(e.parameter_range().start, 0.5);
    assert_eq!(e.parameter_range().end, 3.5);
    assert_eq!(&e.knots()[..3], &[0.5, 0.5, 0.5]);
    assert_eq!(&e.knots()[3..6], &[1.0, 2.0, 3.0]);
    for i in 0..=30 {
        let t = 0.5 + 3.0 * i as f64 / 30.0;
        assert!(dist(c.point_at(t).unwrap(), e.point_at(t).unwrap()) < 1e-12);
    }
    assert_eq!(
        c.extract(3.0, 1.0).unwrap_err(),
        NurbsError::InvalidArgument("endParam")
    );
    assert_eq!(
        c.extract(-1.0, 1.0).unwrap_err(),
        NurbsError::InvalidArgument("startParam")
    );
    assert_eq!(
        c.extract(1.0, 6.0).unwrap_err(),
        NurbsError::InvalidArgument("endParam")
    );
    let (a, b) = c.split_at(2.2).unwrap();
    assert_eq!(a.parameter_range().end, 2.2);
    assert_eq!(b.parameter_range().start, 2.2);
    assert!(dist(a.point_at(2.2).unwrap(), b.point_at(2.2).unwrap()) < 1e-12);
    assert!(c.split_at(0.0).is_err());
}

#[test]
fn reverse_keeps_shape_and_range() {
    let c = example_curve();
    let mut r = c.clone();
    r.reverse().unwrap();
    assert_eq!(r.parameter_range(), c.parameter_range());
    assert_eq!(
        r.knots(),
        &[0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0, 5.0]
    );
    for i in 0..=50 {
        let t = 5.0 * i as f64 / 50.0;
        assert!(dist(c.point_at(t).unwrap(), r.point_at(5.0 - t).unwrap()) < 1e-12);
    }
    r.reverse().unwrap();
    assert_eq!(r, c);
}

#[test]
fn merge_joins_curves() {
    // Two touching curves of different degrees: the line is elevated and the corner kept.
    let a = bezier2();
    let line = convert::line_segment(p2(2.0, 0.0), p2(3.0, 1.0)).unwrap();
    let m = a.merge(&line).unwrap();
    assert_eq!(m.degree(), 2);
    assert_eq!(m.parameter_range().start, 0.0);
    assert_eq!(m.parameter_range().end, 2.0);
    // The coincident junction control points were merged: multiplicity 2 at the junction.
    assert_eq!(m.knots(), &[0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0]);
    assert_eq!(m.control_point_count(), 5);
    for i in 0..=10 {
        let t = i as f64 / 10.0;
        assert!(m.point_at(t).unwrap().distance_to(a.point_at(t).unwrap()) < 1e-12);
        assert!(
            m.point_at(1.0 + t)
                .unwrap()
                .distance_to(line.point_at(t).unwrap())
                < 1e-12
        );
    }
    // Curves that are apart: all control points kept, junction multiplicity degree + 1.
    let far = convert::line_segment(p2(5.0, 5.0), p2(6.0, 5.0)).unwrap();
    let g = a.merge(&far).unwrap();
    assert_eq!(g.control_point_count(), 6);
    assert_eq!(g.knot_multiplicity(1.0), 3);
    assert_eq!(g.point_at(2.0).unwrap(), p2(6.0, 5.0));
    // A smooth join loses exactly one junction copy (Fusion's `removeKnot` removes at most
    // one per merge), leaving multiplicity `degree` there.
    let (l, r) = example_curve().split_at(2.5).unwrap();
    let j = l.merge(&r).unwrap();
    assert_eq!(j.knot_multiplicity(2.5), 2);
    assert_eq!(j.control_point_count(), 10);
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
    let len = circle.length_between(0.0, 1.0).unwrap();
    // The adaptive integral stops at a relative accuracy of about 1e-10, and the length is
    // signed: reversing the parameters negates it exactly.
    assert!((len - 2.0 * TAU).abs() < 1e-9, "{len}");
    assert_eq!(circle.length_between(1.0, 0.0).unwrap(), -len);
    let line = convert::line_segment(p3(0.0, 0.0, 0.0), p3(3.0, 4.0, 0.0)).unwrap();
    assert!((line.length_between(0.0, 1.0).unwrap() - 5.0).abs() < 1e-14);
    let t = line.parameter_at_length(0.0, 2.5).unwrap();
    assert!((t - 0.5).abs() < 1e-12);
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
        assert_eq!(pts[i], d.point);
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
    assert_eq!(arc.knots(), &[0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0]);
    let w = arc.weights().unwrap();
    assert_eq!(w[0], 1.0);
    assert!((w[1] - FRAC_1_SQRT_2).abs() < 1e-16);
    for i in 0..=20 {
        let p = arc.point_at(i as f64 / 20.0).unwrap();
        assert!((p.x.hypot(p.y) - 1.0).abs() < 1e-15);
        assert!(p.y >= -1e-15);
    }
    let circle = convert::circle(Point3::ORIGIN, Vector3::X, Vector3::Y, 1.0).unwrap();
    assert_eq!(circle.control_point_count(), 9);
    let ell = convert::elliptical_arc(Point2::ORIGIN, Vector2::X, Vector2::Y, 3.0, 2.0, 0.0, TAU)
        .unwrap();
    for i in 0..=40 {
        let p = ell.point_at(i as f64 / 40.0).unwrap();
        assert!(((p.x / 3.0).powi(2) + (p.y / 2.0).powi(2) - 1.0).abs() < 1e-14);
    }
    assert!(convert::circular_arc(Point2::ORIGIN, Vector2::X, Vector2::Y, 0.0, 0.0, 1.0).is_err());
    assert!(convert::circular_arc(Point2::ORIGIN, Vector2::X, Vector2::Y, 1.0, 1.0, 1.0).is_err());
    let poly = convert::polyline(&[p2(0.0, 0.0), p2(1.0, 0.0), p2(1.0, 1.0)]).unwrap();
    assert_eq!(poly.knots(), &[0.0, 0.0, 1.0, 2.0, 2.0]);
    assert_eq!(poly.point_at(1.5).unwrap(), p2(1.0, 0.5));
}

#[test]
fn transform_moves_curve() {
    let mut c = example_curve();
    let before = c.point_at(1.3).unwrap();
    c.transform_by(&Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0)))
        .unwrap();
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
fn unclamped_and_periodic_editing() {
    // A uniform unclamped cubic: 6 control points, knots 0..=9, range [3, 6].
    let pts: Vec<Point3> = (0..6)
        .map(|i| p3(i as f64, ((i * 5) % 3) as f64, (i % 2) as f64))
        .collect();
    let knots: Vec<f64> = (0..10).map(f64::from).collect();
    let c = NurbsCurve3::create_non_rational(&pts, 3, &knots, false).unwrap();
    assert_eq!(c.parameter_extents(), Some((3.0, 6.0)));
    let clamped = c.to_clamped();
    assert_eq!(&clamped.knots()[..4], &[3.0; 4]);
    assert_eq!(&clamped.knots()[clamped.knot_count() - 4..], &[6.0; 4]);
    let mut elevated = c.clone();
    elevated.elevate_degree(1).unwrap();
    let mut inserted = c.clone();
    inserted.insert_knot(6.0, 3).unwrap();
    let (a, b) = c.split_at(4.5).unwrap();
    for i in 0..=30 {
        let t = 3.0 + 0.1 * i as f64;
        let p = c.point_at(t).unwrap();
        assert!(dist(p, clamped.point_at(t).unwrap()) < 1e-12);
        assert!(dist(p, elevated.point_at(t).unwrap()) < 1e-12);
        assert!(dist(p, inserted.point_at(t).unwrap()) < 1e-12);
        let piece = if t <= 4.5 { &a } else { &b };
        assert!(dist(p, piece.point_at(t).unwrap()) < 1e-12);
    }

    // A periodic curve: elevation gives a closed non-periodic curve with the same shape.
    let base = [
        p3(1.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.5),
        p3(-1.0, 0.0, 0.0),
        p3(0.0, -1.0, -0.5),
    ];
    let pp: Vec<Point3> = (0..7).map(|i| base[i % 4]).collect();
    let pk: Vec<f64> = (0..11).map(f64::from).collect();
    let periodic = NurbsCurve3::create_non_rational(&pp, 3, &pk, true).unwrap();
    let mut e = periodic.clone();
    e.elevate_degree(2).unwrap();
    assert!(!e.is_periodic());
    assert!(e.is_closed());
    let mut rev = periodic.clone();
    rev.reverse().unwrap();
    assert!(rev.is_periodic());
    for i in 0..=40 {
        let t = 3.0 + 0.1 * i as f64;
        let p = periodic.point_at(t).unwrap();
        assert!(dist(p, e.point_at(t).unwrap()) < 1e-12);
        assert!(dist(p, rev.point_at(10.0 - t).unwrap()) < 1e-12);
        let s = periodic.parameter_at_point(p).unwrap();
        assert!(dist(periodic.point_at(s).unwrap(), p) < 1e-9);
    }
    // Merging a periodic curve is a no-op (Fusion's `joinWith` returns `this` unchanged).
    let line = convert::line_segment(e.end_points().1, p3(3.0, 3.0, 3.0)).unwrap();
    let m = periodic.merge(&line).unwrap();
    assert_eq!(m, periodic);
}

#[test]
fn editing_guards_do_not_overflow() {
    let mut c = bezier2();
    let before = c.clone();
    assert_eq!(
        c.elevate_degree(usize::MAX),
        Err(NurbsError::InvalidArgument("degree"))
    );
    assert_eq!(c, before);
    // Reversing a range near the largest finite value keeps finite knots and the range.
    let mut big = NurbsCurve3::create_non_rational(
        &[p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)],
        1,
        &[1e308, 1e308, 1.1e308, 1.1e308],
        false,
    )
    .unwrap();
    big.reverse().unwrap();
    assert_eq!(big.knots(), &[1e308, 1e308, 1.1e308, 1.1e308]);
    assert!(dist(big.point_at(1e308).unwrap(), p3(1.0, 0.0, 0.0)) < 1e-15);
}

#[test]
fn degree_elevation_across_a_jump() {
    // Degree 1 with a full-multiplicity interior knot: two separate segments.
    let pts: Vec<Point3> = [10.0, 11.0, 20.0, 21.0]
        .iter()
        .map(|&x| p3(x, 0.5 * x, 0.0))
        .collect();
    let knots = [0.0, 0.0, 1.0, 1.0, 2.0, 2.0];
    for rational in [false, true] {
        let c = if rational {
            NurbsCurve3::create_rational(&pts, 1, &knots, &[1.0, 2.0, 0.5, 3.0], false).unwrap()
        } else {
            NurbsCurve3::create_non_rational(&pts, 1, &knots, false).unwrap()
        };
        let mut e = c.clone();
        e.elevate_degree(2).unwrap();
        assert_eq!(e.degree(), 3);
        assert_eq!(
            e.knots(),
            &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0]
        );
        if let Some(w) = e.weights() {
            assert!(w.iter().all(|&w| w > 0.0));
        }
        for i in 0..=40 {
            let t = i as f64 / 20.0;
            assert!(
                dist(c.point_at(t).unwrap(), e.point_at(t).unwrap()) < 1e-12,
                "t {t}"
            );
        }
        // The left limit at the jump is kept too.
        let t = 1.0 - 1e-9;
        assert!(dist(c.point_at(t).unwrap(), e.point_at(t).unwrap()) < 1e-9);
    }
}

#[test]
fn periodic_extract_through_the_seam() {
    // Periodic input that does not wrap: the wrapped evaluation jumps at the seam, and the
    // extracted part reproduces it (with a full-multiplicity junction).
    let open = NurbsCurve3::create_non_rational(
        &[p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)],
        1,
        &[0.0, 0.0, 1.0, 1.0],
        true,
    )
    .unwrap();
    let e = open.extract(0.75, 0.25).unwrap();
    assert_eq!(e.knots(), &[0.75, 0.75, 1.0, 1.0, 1.25, 1.25]);
    assert_eq!(e.parameter_range().start, 0.75);
    for i in 0..=10 {
        let t = 0.75 + 0.05 * i as f64;
        if t == 1.0 {
            continue;
        }
        assert!(
            dist(e.point_at(t).unwrap(), open.evaluate(t, 0).unwrap().point) < 1e-15,
            "t {t}"
        );
    }
    let full = open.extract(0.25, 0.25).unwrap();
    assert_eq!(full.parameter_range().end, 1.25);

    // A wrapped periodic cubic: the part through the seam stays smooth (no jump knot).
    let base = [
        p3(1.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.5),
        p3(-1.0, 0.0, 0.0),
        p3(0.0, -1.0, -0.5),
    ];
    let pp: Vec<Point3> = (0..7).map(|i| base[i % 4]).collect();
    let pk: Vec<f64> = (0..11).map(f64::from).collect();
    let periodic = NurbsCurve3::create_non_rational(&pp, 3, &pk, true).unwrap();
    let part = periodic.extract(6.5, 4.5).unwrap();
    assert_eq!(part.parameter_range().start, 6.5);
    assert_eq!(part.parameter_range().end, 8.5);
    assert!(part.knots().iter().all(|&k| part.knot_multiplicity(k) <= 4));
    assert_eq!(part.knot_multiplicity(7.0), 1);
    for i in 0..=20 {
        let t = 6.5 + 0.1 * i as f64;
        assert!(
            dist(
                part.point_at(t).unwrap(),
                periodic.evaluate(t, 0).unwrap().point
            ) < 1e-12
        );
    }
}

#[test]
fn extreme_but_valid_weights_evaluate_finitely() {
    let pts = [p3(2.0, 0.0, 0.0), p3(4.0, 1.0, 0.0)];
    let k = [0.0, 0.0, 1.0, 1.0];
    let plain = NurbsCurve3::create_non_rational(&pts, 1, &k, false).unwrap();
    // A common factor on all weights does not change the geometry, however large or small.
    for w in [1e-310, 1e-200, 1e200, 1e308] {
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
    // Weight ratios beyond the accepted bound are rejected.
    assert_eq!(
        NurbsCurve3::create_rational(&pts, 1, &k, &[1e-160, 1e160], false),
        Err(NurbsError::InvalidArgument("weights"))
    );
}

#[test]
fn knot_removal_is_scale_invariant_in_the_weights() {
    // Two separate unit segments joined by a full-multiplicity knot: removing the junction
    // would close a 1 cm gap, so it must be refused at any common weight scale.
    let pts: Vec<Point3> = [0.0, 1.0, 2.0, 3.0]
        .iter()
        .map(|&x| p3(x, 0.0, 0.0))
        .collect();
    let k = [0.0, 0.0, 1.0, 1.0, 2.0, 2.0];
    for w in [1e-200, 1.0, 1e200] {
        let mut c = NurbsCurve3::create_rational(&pts, 1, &k, &[w; 4], false).unwrap();
        assert_eq!(c.remove_knot(1.0, 1, 0.0), 0, "w {w}");
        assert_eq!(c.remove_knot(1.0, 1, 1e-6), 0, "w {w}");
    }
}

#[test]
fn knot_vectors_with_unrepresentable_gaps_are_rejected() {
    let pts = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)];
    assert_eq!(
        NurbsCurve3::create_non_rational(&pts, 1, &[0.0, 0.0, 1e-310, 1e-310], false),
        Err(NurbsError::InvalidArgument("knots"))
    );
    // Inserting a knot a subnormal distance from an existing one is refused, unchanged.
    let mut c = NurbsCurve3::create_non_rational(&pts, 1, &[0.0, 0.0, 1.0, 1.0], false).unwrap();
    let before = c.clone();
    assert_eq!(
        c.insert_knot(1e-310, 1),
        Err(NurbsError::InvalidArgument("parameter"))
    );
    assert_eq!(c, before);
}

#[test]
fn merge_joins_rational_curves_with_different_end_weights() {
    // Two halves of a parabola-like rational curve whose touching ends carry different
    // weights: the junction meets, so merging removes the junction knot down to the
    // continuity the pieces have, and the shape is unchanged.
    let whole = NurbsCurve3::create_rational(
        &[
            p3(0.0, 0.0, 0.0),
            p3(1.0, 2.0, 0.0),
            p3(2.0, -1.0, 1.0),
            p3(3.0, 0.0, 0.0),
        ],
        3,
        &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
        &[1.0, 2.0, 0.5, 1.5],
        false,
    )
    .unwrap();
    let (a, b) = whole.split_at(0.4).unwrap();
    // Rescale the second piece's weights: same shape, different weight at the junction.
    let d = b.get_data();
    let w: Vec<f64> = d.weights.iter().map(|w| w * 3.0).collect();
    let b3 = NurbsCurve3::create_rational(&d.control_points, 3, &d.knots, &w, false).unwrap();
    let m = a.merge(&b3).unwrap();
    // The split point was not a knot of the original curve, so the junction meets: one copy
    // is removed (Fusion removes at most one per merge), leaving multiplicity `degree`.
    assert_eq!(m.knot_multiplicity(0.4), 3);
    assert_eq!(m.control_point_count(), 7);
    for i in 0..=20 {
        let t = i as f64 / 20.0;
        // Merged parameters: [0, 0.4] then the second piece shifted to start at 0.4.
        assert!(
            dist(m.point_at(t).unwrap(), whole.point_at(t).unwrap()) < 1e-12,
            "t {t}"
        );
    }
}

#[test]
fn projective_transform_is_exact_and_invalid_results_are_refused() {
    // x ↦ x / (1 + x): the image of the segment [0, 1] is the segment [0, 1/2], and the
    // midpoint parameter maps to 1/3 (not to the midpoint of the transformed end points).
    let proj = Matrix4::from_rows([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0, 1.0],
    ]);
    let mut line = convert::line_segment(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)).unwrap();
    line.transform_by(&proj).unwrap();
    assert!(line.is_rational());
    for i in 0..=10 {
        let t = i as f64 / 10.0;
        let x = line.point_at(t).unwrap().x;
        assert!((x - t / (1.0 + t)).abs() < 1e-15, "t {t} x {x}");
    }
    // A map that sends a control point to infinity (weight 0) is refused, unchanged.
    let mut c = convert::line_segment(p3(-1.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)).unwrap();
    let before = c.clone();
    assert_eq!(
        c.transform_by(&proj),
        Err(NurbsError::InvalidArgument("matrix"))
    );
    assert_eq!(c, before);
    // Conversions validate their inputs.
    assert_eq!(
        convert::line_segment(p3(f64::NAN, 0.0, 0.0), p3(1.0, 0.0, 0.0)).err(),
        Some(NurbsError::InvalidArgument("startPoint"))
    );
    assert_eq!(
        convert::circular_arc(
            Point2::ORIGIN,
            Vector2::new(f64::INFINITY, 0.0),
            Vector2::Y,
            1.0,
            0.0,
            1.0
        )
        .err(),
        Some(NurbsError::InvalidArgument("xAxis"))
    );
    assert_eq!(
        convert::circle(p2(0.0, f64::NAN), Vector2::X, Vector2::Y, 1.0).err(),
        Some(NurbsError::InvalidArgument("center"))
    );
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
    // Periodic input that does not wrap: its end point is only the left limit at the seam.
    let open = NurbsCurve3::create_non_rational(
        &[p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)],
        1,
        &[0.0, 0.0, 1.0, 1.0],
        true,
    )
    .unwrap();
    let t = open.closest_parameter(p3(1.2, 0.0, 0.0));
    assert!(
        open.point_at(t).unwrap().distance_to(p3(1.0, 0.0, 0.0)) < 1e-12,
        "t {t}"
    );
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
fn length_and_inverse_use_the_shared_integrator() {
    // NURBS curves have no closed-form length: the length is the shared signed adaptive
    // integral of the speed and the inverse is the shared safeguarded Newton search, so both
    // agree bit for bit with the shared algorithms.
    let pts: Vec<Point3> = [0.0, 0.0, 1.0, 1.0]
        .iter()
        .map(|&x| p3(x, 0.0, 0.0))
        .collect();
    let c = NurbsCurve3::create_non_rational(&pts, 1, &[0.0, 0.0, 0.01, 0.0101, 1.0, 1.0], false)
        .unwrap();
    for (from, to) in [(0.0, 1.0), (1.0, 0.0), (0.005, 0.0105), (0.3, 0.7)] {
        assert_eq!(
            c.length_between(from, to).unwrap(),
            numeric::arc_length(&c, from, to).unwrap()
        );
    }
    for (from, len) in [(0.0, 0.5), (1.0, -0.5), (0.0, 1.5), (0.5, -3.0)] {
        assert_eq!(
            c.parameter_at_length(from, len).unwrap(),
            numeric::parameter_at_length(&c, from, len).unwrap()
        );
    }
    // Inside one smooth piece of a circle (the first quarter, [0, 0.25]) the length is
    // signed and the inverse round-trips.
    let circle = convert::circle(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0).unwrap();
    for (from, len) in [(0.05, 1.0), (0.2, -1.0)] {
        let t = circle.parameter_at_length(from, len).unwrap();
        let back = circle.length_between(from, t).unwrap();
        assert!((back - len).abs() < 1e-9, "{from} {len}: {t} {back}");
    }
    // Running past a bounded end does not fail: the search stops just short of that end.
    let t = circle.parameter_at_length(0.0, 100.0).unwrap();
    assert!(1.0 - 1e-9 < t && t <= 1.0, "{t}");
    let t = circle.parameter_at_length(1.0, -100.0).unwrap();
    assert!((0.0..1e-9).contains(&t), "{t}");
}

#[test]
fn rational_length_follows_the_integrator() {
    // A straight rational segment of length 1 whose speed is concentrated near t = 0. While
    // the integrator resolves the concentration the length is 1; it is the shared integral
    // in every case.
    for w in [1e3, 1e6, 1e12] {
        let c = NurbsCurve3::create_rational(
            &[p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)],
            1,
            &[0.0, 0.0, 1.0, 1.0],
            &[1.0, w],
            false,
        )
        .unwrap();
        let len = c.length_between(0.0, 1.0).unwrap();
        assert_eq!(len, numeric::arc_length(&c, 0.0, 1.0).unwrap());
        if w <= 1e6 {
            assert!((len - 1.0).abs() < 1e-9, "w {w}: {len}");
        }
    }
    // A quarter circle with an extreme but exact reweighting (same shape).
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
    assert_eq!(
        q.length_between(0.0, 1.0).unwrap(),
        numeric::arc_length(&q, 0.0, 1.0).unwrap()
    );
}

#[test]
fn periodic_length_is_the_integral_over_the_given_span() {
    let base = [
        p3(1.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.5),
        p3(-1.0, 0.0, 0.0),
        p3(0.0, -1.0, -0.5),
    ];
    let pp: Vec<Point3> = (0..7).map(|i| base[i % 4]).collect();
    let pk: Vec<f64> = (0..11).map(f64::from).collect();
    let c = NurbsCurve3::create_non_rational(&pp, 3, &pk, true).unwrap();
    let one = c.length_between(3.0, 7.0).unwrap();
    // A whole number of periods past the end lands on the start point, so the parameter is
    // accepted, and the integral runs over the whole span.
    let two = c.length_between(3.0, 11.0).unwrap();
    assert!((two - 2.0 * one).abs() < 1e-9, "{two} {one}");
    // A parameter off the range whose point is not at an end is rejected.
    assert!(matches!(
        c.length_between(3.5, 9.25),
        Err(EvalError::ParameterOutOfRange { .. })
    ));
    // The inverse removes whole periods first, so a length of several periods comes back
    // into one period from the start.
    let t = c.parameter_at_length(3.5, 2.0 * one + 0.3).unwrap();
    assert!(
        (c.length_between(3.5, t).unwrap() - 0.3).abs() < 1e-9,
        "{t}"
    );
}

#[test]
fn strokes_subdivide_at_midpoints() {
    // Midpoint subdivision with two probes per span: a narrow spike that no probe reaches is
    // not seen, so the straight base line comes back as its two end points.
    let pts = [
        p2(0.0, 0.0),
        p2(0.01, 0.0),
        p2(0.02, 1.0),
        p2(0.03, 0.0),
        p2(1.0, 0.0),
    ];
    let c =
        NurbsCurve2::create_non_rational(&pts, 1, &[0.0, 0.0, 0.01, 0.02, 0.03, 1.0, 1.0], false)
            .unwrap();
    let mut out = Vec::new();
    c.strokes(0.0, 1.0, 0.01, &mut out).unwrap();
    assert_eq!(out, vec![p2(0.0, 0.0), p2(1.0, 0.0)]);
    // A backwards span is never split.
    c.strokes(1.0, 0.0, 0.01, &mut out).unwrap();
    assert_eq!(out, vec![p2(1.0, 0.0), p2(0.0, 0.0)]);
    assert!(matches!(
        c.strokes(0.0, 1.0, 0.0, &mut out),
        Err(EvalError::InvalidTolerance)
    ));
    let mut shared = Vec::new();
    numeric::subdivision_strokes(&c, 0.0, 1.0, 0.01, &mut shared).unwrap();
    c.strokes(0.0, 1.0, 0.01, &mut out).unwrap();
    assert_eq!(out, shared);

    // A stroked circle: every chord stays within the tolerance (checked at the probes).
    let circle = convert::circle(Point2::ORIGIN, Vector2::X, Vector2::Y, 3.0).unwrap();
    let tol = 1e-3;
    circle.strokes(0.0, 1.0, tol, &mut out).unwrap();
    assert_eq!(out.first(), Some(&circle.point_at(0.0).unwrap()));
    assert_eq!(out.last(), Some(&circle.point_at(1.0).unwrap()));
    for w in out.windows(2) {
        let mid = Point2::new(0.5 * (w[0].x + w[1].x), 0.5 * (w[0].y + w[1].y));
        // Sagitta of the chord: radius minus the distance of its midpoint to the centre.
        assert!(3.0 - mid.x.hypot(mid.y) <= tol + 1e-12);
    }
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
    // Review finding 1: the control coordinate 1e20 lies far outside the active span, so the
    // blossom's knot-distance ratio at the shared knot rounds to 1. Taking the other coefficient
    // as `1 - alpha` is then exactly 0 and erases the control point's contribution: both extracted
    // polygons returned x = 0 at the shared knot while the scalar evaluation keeps the ~1e-20
    // basis weight and returns x ≈ 1. Both coefficients are now formed from the knot distances.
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
    // The scalar evaluation keeps the tiny basis weight on the 1e20 control point.
    let q = c.point_at(-1.0).unwrap();
    assert!(q.x.is_finite() && q.x > 0.5, "scalar eval x = {}", q.x);
    let segs = c.bezier_segments();
    assert_eq!(segs.len(), 2);
    // Both polygons meet the curve at the shared knot t = -1, keeping the contribution.
    for (side, h) in [("left", segs[0][2]), ("right", segs[1][0])] {
        let x = h[0] / h[3];
        assert!(x.is_finite() && x > 0.5, "{side} polygon at t=-1: x = {x}");
        assert!(
            (x - q.x).abs() < 1e-6,
            "{side} polygon at t=-1: {x} vs {}",
            q.x
        );
    }
}

#[test]
fn bezier_extraction_of_f64_max_control_points_stays_finite() {
    // Re-review finding 1 (a regression the round-1 blend_pair fix introduced): with all
    // four X coords equal to f64::MAX, the two independently rounded blossom coefficients
    // overflow the direct blend at the shared knot, turning a previously finite polygon into
    // Inf, and the 0 * Inf of the next triangle then produces NaN. The overflow-safe convex
    // blend keeps the extracted polygons finite and next to the constant control point.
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

#[test]
fn bezier_decomposition_of_a_rational_curve() {
    // A rational quarter circle is one Bézier span: the homogeneous polygon is the control
    // points scaled by the weights, and its midpoint is the circle point at 45°.
    let c = quarter_circle();
    let segs = c.bezier_segments();
    assert_eq!(segs.len(), 1);
    let h = bezier_homogeneous(&segs[0], 0.5);
    assert!((h[0] / h[3] - FRAC_1_SQRT_2).abs() < 1e-12);
    assert!((h[1] / h[3] - FRAC_1_SQRT_2).abs() < 1e-12);
    // span_of maps parameters into the range and locates the span.
    assert_eq!(c.span_of(0.5), 2);
    let d = c.eval_span(2, 0.5, 1).unwrap();
    let q = c.point_at(0.5).unwrap();
    assert!((d[0][0] - q.x).abs() < 1e-12 && (d[0][1] - q.y).abs() < 1e-12);
}

#[test]
fn eval_span_checks_its_indices() {
    // Review finding 3: the public explicit-span evaluator rejects a span outside the active
    // range [degree, n-1] (degree 1, span 0 underflows `span - degree` in the kernel), a
    // zero-width span (no polynomial piece: 0/0 NaNs) and a parameter outside the selected
    // span's closed interval (extrapolation).
    let pts: Vec<Point3> = (0..3).map(|i| p3(i as f64, 0.0, 0.0)).collect();
    let c = NurbsCurve3::create_non_rational(&pts, 1, &[0.0, 0.5, 1.0, 1.5, 2.0], false).unwrap();
    // Span below the active range.
    assert!(matches!(
        c.eval_span(0, 0.5, 0),
        Err(NurbsError::InvalidArgument("span"))
    ));
    // Span above the active range.
    assert!(matches!(
        c.eval_span(3, 1.2, 0),
        Err(NurbsError::InvalidArgument("span"))
    ));
    // Parameter outside the selected span's closed interval [0.5, 1].
    assert!(matches!(
        c.eval_span(1, 0.2, 0),
        Err(NurbsError::InvalidArgument("parameter"))
    ));
    // A valid span still evaluates: the whole-curve oracle.
    let d = c.eval_span(1, 0.7, 0).unwrap();
    let q = c.point_at(0.7).unwrap();
    assert!((d[0][0] - q.x).abs() < 1e-12, "{} vs {}", d[0][0], q.x);

    // Zero-width span: quadratic, knots [0, 0, 0, 0.5, 0.5, 1, 1]; span 3 covers [0.5, 0.5].
    let q = NurbsCurve3::create_non_rational(
        &[
            p3(0.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
            p3(2.0, 1.0, 0.0),
        ],
        2,
        &[0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0],
        false,
    )
    .unwrap();
    assert!(matches!(
        q.eval_span(3, 0.5, 0),
        Err(NurbsError::InvalidArgument("span"))
    ));
    // Both sides of a knot are still evaluable at the knot itself: a simple interior knot
    // (multiplicity one below the degree) and a jump knot (multiplicity degree + 1).
    let smooth = NurbsCurve3::create_non_rational(
        &[
            p3(0.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
            p3(2.0, 1.0, 0.0),
        ],
        2,
        &[0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0],
        false,
    )
    .unwrap();
    let left = smooth.eval_span(2, 0.5, 0).unwrap();
    let right = smooth.eval_span(3, 0.5, 0).unwrap();
    for d in 0..3 {
        assert!(
            (left[0][d] - right[0][d]).abs() < 1e-12,
            "knot sides disagree: {} vs {}",
            left[0][d],
            right[0][d]
        );
    }
    // The jump layout [0, 0, 0.5, 0.5, 1, 1]: the two copies of the jump knot leave the
    // zero-width span 2 empty, and both nonzero spans evaluate at the knot.
    let jump = NurbsCurve3::create_non_rational(
        &[
            p3(0.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
            p3(2.0, 0.0, 0.0),
        ],
        1,
        &[0.0, 0.0, 0.5, 0.5, 1.0, 1.0],
        false,
    )
    .unwrap();
    assert!(matches!(
        jump.eval_span(2, 0.5, 0),
        Err(NurbsError::InvalidArgument("span"))
    ));
    let lo = jump.eval_span(1, 0.5, 0).unwrap();
    let hi = jump.eval_span(3, 0.5, 0).unwrap();
    assert_ne!(lo[0], hi[0]);
}

#[test]
fn reverse_reports_unrepresentable_knot_layouts() {
    // Review finding 5: mirroring over the parameter range can carry an exterior knot out of
    // the finite range (degree-2 fixture: -9e307 mirrors to 2.1e308, which rounds to
    // infinity, and the infinite knot then zeroes a blossom contribution, making evaluation
    // return NaN), or round distinct knots onto one another past the multiplicity limit
    // (degree-1 fixture: the knots 0 and 1 both mirror to 1e20, which would silently drop a
    // span). Both layouts are refused with `invalid argument knots` and the curve is left
    // unchanged.
    let pts = [p3(0.0, 0.0, 0.0), p3(1.0, 1.0, 0.0), p3(2.0, 0.0, 0.0)];
    let mut c = NurbsCurve3::create_non_rational(
        &pts,
        2,
        &[-1e308, -9e307, 5e307, 6e307, 6.5e307, 7e307],
        false,
    )
    .unwrap();
    assert!(matches!(
        c.reverse(),
        Err(NurbsError::InvalidArgument("knots"))
    ));
    assert_eq!(c.knots(), &[-1e308, -9e307, 5e307, 6e307, 6.5e307, 7e307]);
    // The unreversed curve evaluates to finite values.
    assert!(
        c.eval_mapped(5.5e307, 1)
            .iter()
            .all(|row| row.iter().all(|x| x.is_finite()))
    );

    let pts2 = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)];
    let mut c2 =
        NurbsCurve3::create_non_rational(&pts2, 1, &[0.0, 0.0, 1.0, 1e20, 1e20], false).unwrap();
    // Two polygons before the reversal: the interior knot 1 spans its own piece.
    assert_ne!(c2.span_of(0.5), c2.span_of(1e19));
    assert!(matches!(
        c2.reverse(),
        Err(NurbsError::InvalidArgument("knots"))
    ));
    assert_eq!(c2.knots(), &[0.0, 0.0, 1.0, 1e20, 1e20]);
    assert_ne!(c2.span_of(0.5), c2.span_of(1e19));
}

#[test]
fn reverse_rejects_a_collapsed_active_span() {
    // Re-review finding 2: degree 1, knots [-65536, 0, 1, 1e20, 2e20]. Both 0 and 1 mirror
    // onto 1e20, and the resulting multiplicity two is legal, so the mirrored vector passes
    // validity — but the active span [0, 1] mirrors to zero width, silently dropping the
    // polynomial piece it carried (the active span count drops 2 → 1). The reversal is
    // refused with `invalid argument knots` before any mutation, and the curve is unchanged.
    let pts = [p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)];
    let mut c = NurbsCurve3::create_non_rational(&pts, 1, &[-65536.0, 0.0, 1.0, 1e20, 2e20], false)
        .unwrap();
    // Two active spans before: the interior knot 1 separates them.
    assert_eq!(c.span_of(0.5), 1);
    assert_eq!(c.span_of(1e19), 2);
    assert!(matches!(
        c.reverse(),
        Err(NurbsError::InvalidArgument("knots"))
    ));
    assert_eq!(c.knots(), &[-65536.0, 0.0, 1.0, 1e20, 2e20]);
    assert_eq!(c.span_of(0.5), 1);
    assert_eq!(c.span_of(1e19), 2);
}

#[test]
fn span_of_and_eval_span_use_the_mapped_parameter() {
    // Review finding 6: span_of maps the parameter into the range but discards the mapped
    // value, so eval_span must receive map_parameter(t), not t itself.

    // The review fixture: the flagged-periodic line x = t on [0, 1]. t = 1.25 wraps to 0.25:
    // the span is the span of 0.25, eval_span needs the mapped value, and the raw t is
    // outside the selected span's closed interval.
    let line = NurbsCurve3::create_non_rational(
        &[p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)],
        1,
        &[0.0, 0.0, 1.0, 1.0],
        true,
    )
    .unwrap();
    assert_eq!(line.map_parameter(1.25), 0.25);
    assert_eq!(line.span_of(1.25), 1);
    assert!(matches!(
        line.eval_span(1, 1.25, 0),
        Err(NurbsError::InvalidArgument("parameter"))
    ));
    let d = line.eval_span(1, 0.25, 0).unwrap();
    assert!((d[0][0] - 0.25).abs() < 1e-15 && d[0][1] == 0.0 && d[0][2] == 0.0);
    // The whole-curve evaluation wraps the same way.
    let p = line.evaluate(1.25, 0).unwrap().point;
    assert!((p.x - 0.25).abs() < 1e-15 && p.y == 0.0 && p.z == 0.0);
    // The periodic upper endpoint wraps: 1.4 goes to 0.4 (up to wrap rounding), and exactly
    // 1.0 lands on the start.
    assert!((line.map_parameter(1.4) - 0.4).abs() < 1e-15);
    assert_eq!(line.span_of(1.4), 1);
    assert!((line.eval_span(1, 0.4, 0).unwrap()[0][0] - 0.4).abs() < 1e-15);
    assert_eq!(line.map_parameter(1.0), 0.0);
    assert_eq!(line.span_of(1.0), 1);
    assert!(line.eval_span(1, 0.0, 0).unwrap()[0][0] < 1e-15);
    // Interior samples and out-of-range parameters agree with the whole-curve evaluation.
    for t in [0.1, 0.37, 0.9, 1.2] {
        let d = line
            .eval_span(line.span_of(t), line.map_parameter(t), 0)
            .unwrap();
        let p = line.evaluate(t, 0).unwrap().point;
        assert!((d[0][0] - p.x).abs() < 1e-15);
        assert!((d[0][1] - p.y).abs() < 1e-15);
        assert!((d[0][2] - p.z).abs() < 1e-15);
    }

    // Discontinuous curve: a jump at 0.5 (interior knot of multiplicity degree + 1).
    let jump = NurbsCurve3::create_non_rational(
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
    for t in [0.2, 0.35, 0.6, 0.83] {
        let d = jump
            .eval_span(jump.span_of(t), jump.map_parameter(t), 0)
            .unwrap();
        let p = jump.point_at(t).unwrap();
        assert!((d[0][0] - p.x).abs() < 1e-12);
    }
    // Right side at the interior knot: the whole-curve evaluation at the jump is the right
    // limit, and the right span reproduces it; the explicit left span gives the left limit.
    assert_eq!(jump.span_of(0.5), 3);
    let right = jump.eval_span(3, 0.5, 0).unwrap();
    let left = jump.eval_span(1, 0.5, 0).unwrap();
    assert!((right[0][0] - 2.0).abs() < 1e-12);
    assert!((left[0][0] - 1.0).abs() < 1e-12);
    let pj = jump.point_at(0.5).unwrap();
    assert!((pj.x - right[0][0]).abs() < 1e-12);
    // Non-periodic upper endpoint: the last nonempty span, evaluated at the end.
    assert_eq!(jump.span_of(1.0), 3);
    assert!((jump.eval_span(3, 1.0, 0).unwrap()[0][0] - 3.0).abs() < 1e-12);

    // Unclamped fixture: the range is [0.5, 1.5] and both spans are nonempty.
    let open = NurbsCurve3::create_non_rational(
        &[p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)],
        1,
        &[0.0, 0.5, 1.0, 1.5, 2.0],
        false,
    )
    .unwrap();
    for t in [0.7, 1.2] {
        let d = open
            .eval_span(open.span_of(t), open.map_parameter(t), 0)
            .unwrap();
        let p = open.point_at(t).unwrap();
        assert!((d[0][0] - p.x).abs() < 1e-12);
    }
    assert_eq!(open.span_of(1.5), 2);
    assert!((open.eval_span(2, 1.5, 0).unwrap()[0][0] - 2.0).abs() < 1e-12);

    // Upper endpoint at a zero-width span: the range ends at a jump knot, and the last
    // nonempty span is the one before the zero-width span.
    let end_jump = NurbsCurve3::create_non_rational(
        &[p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)],
        1,
        &[0.0, 0.0, 0.5, 0.5, 1.0],
        false,
    )
    .unwrap();
    assert_eq!(end_jump.parameter_range().end, 0.5);
    assert_eq!(end_jump.span_of(0.5), 1);
    let d = end_jump.eval_span(1, 0.5, 0).unwrap();
    let p = end_jump.point_at(0.5).unwrap();
    assert!((d[0][0] - p.x).abs() < 1e-12);
}
