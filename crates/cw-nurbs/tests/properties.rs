//! Property tests of the NURBS invariants.

mod common;

use common::{arb_curve, arb_curve_with_jumps, arb_surface, clamped_knots, dist, reference_point};
use cw_math::Point2;
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator, numeric};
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
    fn knot_insertion_preserves_curve(c in arb_curve(), f in 0.0f64..1.0, times in 1usize..4) {
        let mut d = c.clone();
        let r = c.parameter_range();
        d.insert_knot(r.start + f * r.length(), times).unwrap();
        prop_assert!(same_curve(&c, &d, 1e-10));
    }

    #[test]
    fn refinement_preserves_curve(c in arb_curve(), ks in proptest::collection::vec(0.0f64..1.0, 1..6)) {
        let mut d = c.clone();
        let r = c.parameter_range();
        let ks: Vec<f64> = ks.iter().map(|f| r.start + f * r.length()).collect();
        d.refine_knots(&ks).unwrap();
        prop_assert!(same_curve(&c, &d, 1e-10));
    }

    #[test]
    fn insertion_then_removal_round_trips(c in arb_curve(), f in 0.05f64..0.95) {
        let r = c.parameter_range();
        let t = r.start + f * r.length();
        prop_assume!(c.knot_multiplicity(t) == 0);
        let mut d = c.clone();
        d.insert_knot(t, 1).unwrap();
        prop_assert_eq!(d.remove_knot(t, 1, 1e-8), 1);
        prop_assert_eq!(d.knots(), c.knots());
        prop_assert!(same_curve(&c, &d, 1e-9));
    }

    #[test]
    fn degree_elevation_preserves_curve(c in arb_curve(), by in 1usize..3) {
        let mut d = c.clone();
        d.elevate_degree(by).unwrap();
        prop_assert_eq!(d.degree(), c.degree() + by);
        prop_assert!(same_curve(&c, &d, 1e-9));
    }

    #[test]
    fn reversal_round_trip(c in arb_curve()) {
        let mut d = c.clone();
        d.reverse().unwrap();
        let r = c.parameter_range();
        for t in samples(&c, 20) {
            let mirrored = r.start + r.end - t;
            prop_assert!(dist(c.point_at(t).unwrap(), d.point_at(mirrored).unwrap()) < 1e-10);
        }
        d.reverse().unwrap();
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
    fn split_then_merge_is_same_curve(c in arb_curve(), f in 0.1f64..0.9) {
        let r = c.parameter_range();
        let t = r.start + f * r.length();
        let (a, b) = c.split_at(t).unwrap();
        let m = a.merge(&b).unwrap();
        prop_assert_eq!(m.parameter_range(), r);
        prop_assert!(same_curve(&c, &m, 1e-9));
    }

    #[test]
    fn projection_of_curve_points(c in arb_curve(), f in 0.0f64..=1.0) {
        let r = c.parameter_range();
        let p = c.point_at(r.start + f * r.length()).unwrap();
        let t = c.parameter_at_point(p).unwrap();
        prop_assert!(dist(c.point_at(t).unwrap(), p) < 1e-10);
    }

    #[test]
    fn knot_vectors_validate(
        (p, n, k) in (1usize..=5, 0usize..6).prop_flat_map(|(p, e)| {
            let n = p + 1 + e;
            (Just(p), Just(n), clamped_knots(p, n))
        })
    ) {
        prop_assert!(cw_nurbs::basis::knot_vector_is_valid(&k, p, n));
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
        r.reverse(Direction::V).unwrap();
        r.reverse(Direction::V).unwrap();
        for i in 0..=4 {
            for j in 0..=4 {
                let uv = Point2::new(i as f64 / 4.0, j as f64 / 4.0);
                prop_assert!(s.point_at(uv).unwrap().distance_to(r.point_at(uv).unwrap()) < 1e-12);
            }
        }
    }

    #[test]
    fn surface_projection_of_surface_points(s in arb_surface(), u in 0.0f64..=1.0, v in 0.0f64..=1.0) {
        let p = s.point_at(Point2::new(u, v)).unwrap();
        let uv = s.parameter_at_point(p).unwrap();
        prop_assert!(s.point_at(uv).unwrap().distance_to(p) < 1e-10);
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
    fn editing_preserves_curves_with_jumps(c in arb_curve_with_jumps(), f in 0.0f64..1.0, by in 1usize..3) {
        let r = c.parameter_range();
        let t = r.start + f * r.length();
        let mut ins = c.clone();
        ins.insert_knot(t, 2).unwrap();
        let mut ele = c.clone();
        ele.elevate_degree(by).unwrap();
        let mut rev = c.clone();
        rev.reverse().unwrap();
        for s in samples(&c, 40) {
            let p = c.point_at(s).unwrap();
            prop_assert!(dist(p, ins.point_at(s).unwrap()) < 1e-9);
            prop_assert!(dist(p, ele.point_at(s).unwrap()) < 1e-9);
        }
        for s in off_grid(&c, 40) {
            let p = c.point_at(s).unwrap();
            prop_assert!(dist(p, rev.point_at(r.start + r.end - s).unwrap()) < 1e-9);
        }
    }

    #[test]
    fn length_is_additive_inside_a_piece(
        c in arb_curve(),
        a in 0.0f64..1.0,
        b in 0.0f64..1.0,
        k in 0usize..16,
    ) {
        // The length is an adaptive integral of the speed. Its stopping rule compares the last
        // refinement with 1e-10 of the running estimate, which bounds the error well where the
        // speed is smooth (inside one polynomial piece) but not to 1e-10: a sharp turn inside
        // the piece (or a near-stop of the speed) leaves errors of several parts in 1e9 and
        // more, so the check allows 1e-6.
        let knots = c.knots();
        let pieces: Vec<(f64, f64)> = (c.degree()..c.control_point_count())
            .map(|i| (knots[i], knots[i + 1]))
            .filter(|(lo, hi)| lo < hi)
            .collect();
        let (lo, hi) = pieces[k % pieces.len()];
        let (a, b) = (lo + a.min(b) * (hi - lo), lo + a.max(b) * (hi - lo));
        let whole = c.length_between(lo, hi).unwrap();
        let parts = c.length_between(lo, a).unwrap()
            + c.length_between(a, b).unwrap()
            + c.length_between(b, hi).unwrap();
        prop_assert!((whole - parts).abs() <= 1e-6 * whole.max(1.0));
    }

    #[test]
    fn strokes_run_from_end_to_end_by_subdivision(c in arb_curve_with_jumps(), e in -3.0f64..0.0) {
        // NURBS curves use the shared midpoint subdivision: the polyline runs from the start
        // point to the end point.
        let tol = 10f64.powf(e);
        let r = c.parameter_range();
        let mut out = Vec::new();
        c.strokes(r.start, r.end, tol, &mut out).unwrap();
        prop_assert!(out.len() >= 2);
        prop_assert_eq!(out[0], c.point_at(r.start).unwrap());
        prop_assert_eq!(*out.last().unwrap(), c.point_at(r.end).unwrap());
        let mut shared = Vec::new();
        numeric::subdivision_strokes(&c, r.start, r.end, tol, &mut shared).unwrap();
        prop_assert_eq!(out, shared);
    }

    #[test]
    fn projection_of_points_on_curves_with_jumps(c in arb_curve_with_jumps(), f in 0.0f64..=1.0) {
        let r = c.parameter_range();
        let p = c.point_at(r.start + f * r.length()).unwrap();
        let t = c.parameter_at_point(p).unwrap();
        prop_assert!(dist(c.point_at(t).unwrap(), p) < 1e-10 * (1.0 + p.distance_to(cw_math::Point3::ORIGIN)));
    }
}
