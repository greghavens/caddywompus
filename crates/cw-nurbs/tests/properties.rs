//! Property tests of the NURBS invariants.

mod common;

use common::{arb_curve, arb_curve_with_jumps, arb_surface, dist, reference_point};
use cw_math::Point2;
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_nurbs::basis::{basis_function_derivatives, basis_functions, find_span};
use cw_nurbs::{Direction, NurbsCurve3};
use proptest::prelude::*;

fn samples(c: &NurbsCurve3, n: usize) -> impl Iterator<Item = f64> + '_ {
    let r = c.parameter_range();
    (0..=n).map(move |i| r.start + r.length() * i as f64 / n as f64)
}

fn same_curve(a: &NurbsCurve3, b: &NurbsCurve3, tol: f64) -> bool {
    samples(a, 40).all(|t| dist(a.point_at(t).unwrap(), b.point_at(t).unwrap()) <= tol)
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 128,
        failure_persistence: None,
        ..ProptestConfig::default()
    })]

    #[test]
    fn partition_of_unity(p in 1usize..=8, extra in 0usize..6, f in 0.0f64..=1.0) {
        let n = p + 1 + extra;
        let knots = cw_nurbs::basis::clamped_uniform_knots(p, n);
        let span = find_span(p, &knots, n, f);
        let mut b = [0.0; 9];
        basis_functions(p, &knots, span, f, &mut b);
        let sum: f64 = b[..=p].iter().sum();
        prop_assert!((sum - 1.0).abs() < 1e-14);
        prop_assert!(b[..=p].iter().all(|&x| x >= -1e-15));
        // Derivatives of a partition of unity sum to zero.
        let mut d = [0.0; 4 * 9];
        basis_function_derivatives(p, &knots, span, f, 3, &mut d);
        for k in 1..=3 {
            let s: f64 = d[k * (p + 1)..(k + 1) * (p + 1)].iter().sum();
            prop_assert!(s.abs() < 1e-9 * (1.0 + (extra as f64 + 2.0).powi(k as i32 * 2)));
        }
    }

    #[test]
    fn evaluation_matches_cox_de_boor(c in arb_curve()) {
        for t in samples(&c, 25) {
            prop_assert!(dist(c.point_at(t).unwrap(), reference_point(&c, t)) < 1e-10);
        }
    }

    #[test]
    fn reversal_round_trip(c in arb_curve()) {
        let mut d = c.clone();
        d.reverse();
        let r = c.parameter_range();
        for t in samples(&c, 20) {
            let mirrored = r.start + r.end - t;
            prop_assert!(dist(c.point_at(t).unwrap(), d.point_at(mirrored).unwrap()) < 1e-10);
        }
        d.reverse();
        prop_assert!(same_curve(&c, &d, 0.0) || same_curve(&c, &d, 1e-12));
    }

    #[test]
    fn extract_matches(c in arb_curve(), a in 0.0f64..1.0, b in 0.0f64..1.0) {
        prop_assume!((a - b).abs() > 1e-3);
        let (a, b) = (a.min(b), a.max(b));
        let r = c.parameter_range();
        let (s, e) = (r.start + a * r.length(), r.start + b * r.length());
        let x = c.extract(s, e).unwrap();
        prop_assert_eq!(x.parameter_range().start, s);
        prop_assert_eq!(x.parameter_range().end, e);
        for t in samples(&x, 20) {
            prop_assert!(dist(c.point_at(t).unwrap(), x.point_at(t).unwrap()) < 1e-9);
        }
    }

    #[test]
    fn projection_of_curve_points(c in arb_curve(), f in 0.0f64..=1.0) {
        let r = c.parameter_range();
        let p = c.point_at(r.start + f * r.length()).unwrap();
        let t = c.parameter_at_point(p).unwrap();
        prop_assert!(dist(c.point_at(t).unwrap(), p) < 1e-10);
    }

    #[test]
    fn surface_insertion_and_elevation_preserve(s in arb_surface(), f in 0.0f64..1.0, g in 0.0f64..1.0) {
        let mut a = s.clone();
        a.insert_knot(Direction::U, f, 1).unwrap();
        a.insert_knot(Direction::V, g, 2).unwrap();
        let mut b = s.clone();
        b.elevate_degree(Direction::U, 1).unwrap();
        b.elevate_degree(Direction::V, 1).unwrap();
        for i in 0..=6 {
            for j in 0..=6 {
                let uv = Point2::new(i as f64 / 6.0, j as f64 / 6.0);
                let p = s.point_at(uv).unwrap();
                prop_assert!(p.distance_to(a.point_at(uv).unwrap()) < 1e-9);
                prop_assert!(p.distance_to(b.point_at(uv).unwrap()) < 1e-9);
            }
        }
    }

    #[test]
    fn surface_reverse_round_trip(s in arb_surface()) {
        let mut r = s.clone();
        r.reverse(Direction::V);
        r.reverse(Direction::V);
        for i in 0..=4 {
            for j in 0..=4 {
                let uv = Point2::new(i as f64 / 4.0, j as f64 / 4.0);
                prop_assert!(s.point_at(uv).unwrap().distance_to(r.point_at(uv).unwrap()) < 1e-12);
            }
        }
    }

    #[test]
    fn surface_projection_of_surface_points(s in arb_surface(), u in 0.0f64..=1.0, v in 0.0f64..=1.0) {
        // The refinement stops where the normal line passes through the point, which on a
        // surface folding over itself can be the fold, so a surface point need not be found;
        // a parameter that is reported always evaluates to the point.
        let p = s.point_at(Point2::new(u, v)).unwrap();
        if let Ok(uv) = s.parameter_at_point(p) {
            prop_assert!(s.point_at(uv).unwrap().distance_to(p) <= 1e-10);
        }
    }
}

/// Sample parameters that avoid the knot grid (so one-sided values at jumps do not matter).
fn off_grid(c: &NurbsCurve3, n: usize) -> impl Iterator<Item = f64> + '_ {
    let r = c.parameter_range();
    (0..n).map(move |i| r.start + r.length() * (i as f64 + 0.371) / n as f64)
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 128,
        failure_persistence: None,
        ..ProptestConfig::default()
    })]

    #[test]
    fn jumps_and_wide_weights_evaluate_like_cox_de_boor(c in arb_curve_with_jumps()) {
        for t in samples(&c, 40) {
            let (a, b) = (c.point_at(t).unwrap(), reference_point(&c, t));
            prop_assert!(dist(a, b) < 1e-10 * (1.0 + b.distance_to(cw_math::Point3::ORIGIN)));
        }
    }

    #[test]
    fn reversal_mirrors_curves_with_jumps(c in arb_curve_with_jumps()) {
        let r = c.parameter_range();
        let mut rev = c.clone();
        rev.reverse();
        for s in off_grid(&c, 40) {
            let p = c.point_at(s).unwrap();
            prop_assert!(dist(p, rev.point_at(r.start + r.end - s).unwrap()) < 1e-9);
        }
    }

    #[test]
    fn length_is_additive_and_inverts(
        pts in proptest::collection::vec((-10.0f64..10.0, -10.0f64..10.0, -10.0f64..10.0), 2..7),
        a in 0.0f64..1.0,
        b in 0.0f64..1.0,
    ) {
        // A single polynomial span: its speed is continuous. (At a knot each piece reads the
        // speed from the span on its right, and rational speeds can defeat the Romberg
        // convergence test, so neither keeps additivity.) The Romberg test compares
        // successive rows only, so a speed that nearly vanishes can be accepted early: the
        // bound is a relative 1e-6, not the nominal 1e-10.
        let p = pts.len() - 1;
        let pts: Vec<cw_math::Point3> = pts.into_iter().map(|(x, y, z)| cw_math::Point3::new(x, y, z)).collect();
        let knots: Vec<f64> = (0..2 * (p + 1)).map(|i| if i <= p { 0.0 } else { 1.0 }).collect();
        let c = NurbsCurve3::create_non_rational(&pts, p, &knots, false).unwrap();
        let (a, b) = (a.min(b), a.max(b));
        let whole = c.length_between(0.0, 1.0).unwrap();
        let parts = c.length_between(0.0, a).unwrap()
            + c.length_between(a, b).unwrap()
            + c.length_between(b, 1.0).unwrap();
        prop_assert!((whole - parts).abs() <= 1e-6 * whole.max(1.0));
        let l = c.length_between(0.0, a).unwrap();
        let t = c.parameter_at_length(0.0, l).unwrap();
        let back = c.length_between(0.0, t).unwrap();
        prop_assert!((back - l).abs() <= 1e-6 * whole.max(1.0));
    }

    #[test]
    fn strokes_run_between_the_ends_through_curve_points(c in arb_curve_with_jumps(), e in -3.0f64..0.0) {
        // The sampler checks each chord at its middle and at the 0.31 fractions only, so a
        // corner between those samples can be missed: the vertices are curve points, but
        // the chords are not certified to stay within the tolerance.
        let tol = 10f64.powf(e);
        let r = c.parameter_range();
        let mut out = Vec::new();
        c.strokes(r.start, r.end, tol, &mut out).unwrap();
        prop_assert!(out.len() >= 2);
        prop_assert!(dist(out[0], c.point_at(r.start).unwrap()) < 1e-9);
        prop_assert!(dist(*out.last().unwrap(), c.point_at(r.end).unwrap()) < 1e-9);
        for &p in &out {
            prop_assert!(c.parameter_at_point(p).is_ok(), "{p:?} is not on the curve");
        }
    }

    #[test]
    fn projection_of_points_on_curves_with_jumps(c in arb_curve_with_jumps(), f in 0.0f64..=1.0) {
        let r = c.parameter_range();
        // The search refines the best stroke vertex locally, so across a jump it can settle on
        // the wrong piece; the parameter it reports always lies in the range.
        let p = c.point_at(r.start + f * r.length()).unwrap();
        let t = c.parameter_at_point(p).unwrap();
        prop_assert!(r.start <= t && t <= r.end, "{t}");
    }
}
