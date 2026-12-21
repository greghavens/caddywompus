//! cw-compute NURBS basis kernels checked against the cw-nurbs scalar references (CPU backend,
//! runs without a device).
//!
//! The kernels mirror cw-nurbs `basis::find_span`, `basis_core` and `ders_core` cell for cell,
//! so the comparison is exact — any difference is a real divergence, not a tolerance question.
//! Both buffer tiers (degree ≤ 7 small, higher up to 25) and both kernel dispatch paths (order 0
//! flat recurrence, order > 0 algorithm A2.3) are exercised, including orders above the degree
//! (zero rows) and repeated interior knots.

use cw_compute::cpu;
use cw_nurbs::basis::{basis_function_derivatives, basis_functions, find_span};
use proptest::prelude::*;

/// A clamped knot vector for the given degree and control-point count `n`: `degree + 1` zeros,
/// sorted interior knots in (0, 1) (repeats allowed, so multiplicities above one occur),
/// `degree + 1` ones.
fn case() -> impl Strategy<Value = (usize, Vec<f64>, usize)> {
    (0..=cpu::MAX_BASIS_DEGREE, 0..=8usize).prop_flat_map(|(degree, extra)| {
        let n = degree + 1 + extra;
        let interior = n - degree - 1;
        prop::collection::vec(0.0f64..1.0, interior).prop_map(move |mut interior| {
            interior.sort_by(f64::total_cmp);
            let mut knots = vec![0.0; degree + 1];
            knots.extend(interior);
            knots.extend(std::iter::repeat_n(1.0, degree + 1));
            (degree, knots, n)
        })
    })
}

/// Parameters inside `[knots[degree], knots[n]]`, including the exact endpoints.
fn domain_params(raw: &[f64], lo: f64, hi: f64) -> Vec<f64> {
    raw.iter()
        .map(|&x| lo + x * (hi - lo))
        .chain([lo, hi])
        .collect()
}

/// Batches above the serial cutoff exercise the chunked parallel branch of `cpu::find_spans`:
/// chunks run in order with the hint carried from chunk to chunk, and a hint that misses falls
/// back to the binary search, so the spans must still match the reference exactly.
#[test]
fn find_spans_parallel_chunks_match_reference() {
    let degree = 3;
    let knots = vec![0.0, 0.0, 0.0, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.0, 1.0, 1.0];
    let n = 8;
    // A sorted run far above the cutoff, then a backward jump into an earlier span: the hint
    // must miss there and the fallback must recover the right span.
    let mut params: Vec<f64> = (0..6000).map(|i| i as f64 / 6000.0).collect();
    params.extend([0.05, 0.15, 0.05, 0.95, 0.05]);
    let mut got = vec![f64::NAN; params.len()];
    cpu::find_spans(degree, &knots, n, &params, &mut got);
    for (i, &t) in params.iter().enumerate() {
        assert_eq!(
            got[i],
            find_span(degree, &knots, n, t) as f64,
            "param {i} = {t}"
        );
    }
}

proptest! {
    /// `cpu::find_spans` matches `basis::find_span` exactly, including parameters outside the
    /// knot range (clamped below, scanned back from the last non-empty span above).
    #[test]
    fn find_spans_matches_reference(
        (degree, knots, n) in case(),
        raw in prop::collection::vec(-0.5f64..1.5, 1..=64),
    ) {
        let mut got = vec![f64::NAN; raw.len()];
        cpu::find_spans(degree, &knots, n, &raw, &mut got);
        for (i, &t) in raw.iter().enumerate() {
            prop_assert_eq!(got[i], find_span(degree, &knots, n, t) as f64);
        }
    }

    /// `cpu::basis_derivatives` at order 0 matches `basis_functions` bit for bit.
    #[test]
    fn basis_derivatives_order0_matches_reference(
        (degree, knots, n) in case(),
        raw in prop::collection::vec(0.0f64..1.0, 1..=32),
    ) {
        let lo = knots[degree];
        let hi = knots[n];
        let params = domain_params(&raw, lo, hi);
        let mut spans = vec![0.0; params.len()];
        cpu::find_spans(degree, &knots, n, &params, &mut spans);
        let row = degree + 1;
        let mut got = vec![f64::NAN; params.len() * row];
        cpu::basis_derivatives(degree, &knots, &spans, &params, 0, &mut got);
        for (i, &t) in params.iter().enumerate() {
            let mut want = vec![0.0; row];
            basis_functions(degree, &knots, find_span(degree, &knots, n, t), t, &mut want);
            for k in 0..row {
                prop_assert_eq!(got[i * row + k].to_bits(), want[k].to_bits());
            }
        }
    }

    /// `cpu::basis_derivatives` at orders 1 to 3 matches `basis_function_derivatives` bit for
    /// bit, including orders above the degree (rows of exact zeros).
    #[test]
    fn basis_derivatives_matches_reference(
        (degree, knots, n) in case(),
        raw in prop::collection::vec(0.0f64..1.0, 1..=32),
        order in 1..=3usize,
    ) {
        let lo = knots[degree];
        let hi = knots[n];
        let params = domain_params(&raw, lo, hi);
        let mut spans = vec![0.0; params.len()];
        cpu::find_spans(degree, &knots, n, &params, &mut spans);
        let row = (order + 1) * (degree + 1);
        let mut got = vec![f64::NAN; params.len() * row];
        cpu::basis_derivatives(degree, &knots, &spans, &params, order, &mut got);
        for (i, &t) in params.iter().enumerate() {
            let mut want = vec![0.0; row];
            basis_function_derivatives(
                degree,
                &knots,
                find_span(degree, &knots, n, t),
                t,
                order,
                &mut want,
            );
            for k in 0..row {
                prop_assert_eq!(got[i * row + k].to_bits(), want[k].to_bits());
            }
        }
    }
}
