//! Facade-level validation for the NURBS batch kernels (Sol review finding 3).
//!
//! The GPU path indexes `knots` and `dst` unchecked, so the `Compute` facade must reject
//! malformed batches *before* backend dispatch: knot vectors too short for the batch shape,
//! non-integral or out-of-window spans, and size arithmetic that wraps. The cpu kernels keep
//! their bounds-checking panics as a backstop for direct internal calls.

use cw_compute::{Compute, ComputeError, Target, cpu};

/// A knot vector too short for `n + degree + 1` is rejected before dispatch (n = 1, degree = 1
/// with two knots passed the old shape checks).
#[test]
fn find_spans_rejects_short_knot_vector() {
    let err =
        Compute::find_spans(Target::Cpu, 1, &[0.0, 1.0], 1, &[0.5], &mut [0.0; 1]).unwrap_err();
    assert!(matches!(err, ComputeError::InvalidInput(_)), "got {err:?}");
}

/// A dst that cannot hold one span per parameter is rejected.
#[test]
fn find_spans_rejects_mismatched_dst() {
    let knots = [0.0, 0.0, 1.0, 1.0]; // n = 2, degree = 1: four knots, valid shape
    let err =
        Compute::find_spans(Target::Cpu, 1, &knots, 2, &[0.25, 0.75], &mut [0.0; 3]).unwrap_err();
    assert!(matches!(err, ComputeError::InvalidInput(_)), "got {err:?}");
}

/// NaN and non-integral spans are rejected. The truncating `as usize` cast alone would let
/// `0.5` through at degree 0, so integrality is checked explicitly.
#[test]
fn basis_derivatives_rejects_non_integral_spans() {
    let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0]; // n = 3, degree = 2: six knots
    let params = [0.5];
    let mut dst = vec![0.0; 6];
    for bad in [f64::NAN, f64::INFINITY, 0.5] {
        let err = Compute::basis_derivatives(Target::Cpu, 2, &knots, &[bad], &params, 1, &mut dst)
            .unwrap_err();
        assert!(matches!(err, ComputeError::InvalidInput(_)), "got {err:?}");
    }
    // Degree 0 with a fractional span: the truncated span would otherwise be in-window.
    let mut dst1 = vec![0.0; 1];
    let err = Compute::basis_derivatives(Target::Cpu, 0, &knots, &[0.5], &params, 0, &mut dst1)
        .unwrap_err();
    assert!(matches!(err, ComputeError::InvalidInput(_)), "got {err:?}");
}

/// A span whose knot window `[span + 1 - degree, span + degree]` leaves the knot vector is
/// rejected; the review's out-of-bounds class (degree 1, two knots, span past the end) is
/// covered. Spans below `degree` — never produced by `find_spans` — are rejected too.
#[test]
fn basis_derivatives_rejects_out_of_window_spans() {
    let knots = [0.0, 1.0]; // degree 1: the kernel reads knots[span] and knots[span + 1]
    let params = [0.5];
    let mut dst = vec![0.0; 4];
    for bad in [2.0f64, f64::MAX] {
        let err = Compute::basis_derivatives(Target::Cpu, 1, &knots, &[bad], &params, 1, &mut dst)
            .unwrap_err();
        assert!(matches!(err, ComputeError::InvalidInput(_)), "got {err:?}");
    }
    // Span below degree: 0 < 1.
    let err = Compute::basis_derivatives(Target::Cpu, 1, &knots, &[0.0], &params, 1, &mut dst)
        .unwrap_err();
    assert!(matches!(err, ComputeError::InvalidInput(_)), "got {err:?}");
}

/// Size arithmetic is checked: `(order + 1) * (degree + 1)` that wraps is rejected instead of
/// silently reshaping the batch.
#[test]
fn basis_derivatives_rejects_overflowing_row_size() {
    let knots = [0.0, 1.0];
    let params = [0.5];
    let err = Compute::basis_derivatives(
        Target::Cpu,
        1,
        &knots,
        &[1.0],
        &params,
        usize::MAX - 1,
        &mut [0.0; 1],
    )
    .unwrap_err();
    assert!(matches!(err, ComputeError::InvalidInput(_)), "got {err:?}");
}

/// Well-formed batches still route through the facade and match the cpu kernels.
#[test]
fn facade_accepts_valid_batch() {
    let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0]; // n = 3, degree = 2
    let params = [0.5];
    let mut spans = vec![0.0; 1];
    Compute::find_spans(Target::Cpu, 2, &knots, 3, &params, &mut spans).expect("find_spans");
    let mut got = vec![0.0; 6];
    Compute::basis_derivatives(Target::Cpu, 2, &knots, &spans, &params, 1, &mut got)
        .expect("basis_derivatives");
    let mut want = vec![0.0; 6];
    cpu::find_spans(2, &knots, 3, &params, &mut spans);
    cpu::basis_derivatives(2, &knots, &spans, &params, 1, &mut want);
    assert_eq!(got, want);
}

/// The `_selected` entry points (one `select` per batch instead of one per kernel call) apply
/// the same validation as the `Target` entry points and produce identical results.
#[test]
fn selected_variants_match_target_variants() {
    let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0]; // n = 3, degree = 2
    let params = [0.25, 0.75];
    let selected = cw_compute::select(Target::Cpu).expect("select cpu");

    // Validation: a short knot vector is rejected at the selected entry point too.
    let err = Compute::find_spans_selected(&selected, 1, &[0.0, 1.0], 1, &params, &mut [0.0; 2])
        .unwrap_err();
    assert!(matches!(err, ComputeError::InvalidInput(_)), "got {err:?}");

    // Dispatch: bit-identical results to the `Target` variants.
    let mut spans = vec![0.0; params.len()];
    Compute::find_spans(Target::Cpu, 2, &knots, 3, &params, &mut spans).expect("find_spans");
    let mut spans_sel = vec![0.0; params.len()];
    Compute::find_spans_selected(&selected, 2, &knots, 3, &params, &mut spans_sel)
        .expect("find_spans_selected");
    assert_eq!(spans, spans_sel);

    let mut ders = vec![0.0; params.len() * 6];
    Compute::basis_derivatives(Target::Cpu, 2, &knots, &spans, &params, 1, &mut ders)
        .expect("basis_derivatives");
    let mut ders_sel = vec![0.0; params.len() * 6];
    Compute::basis_derivatives_selected(
        &selected,
        2,
        &knots,
        &spans_sel,
        &params,
        1,
        &mut ders_sel,
    )
    .expect("basis_derivatives_selected");
    assert_eq!(ders, ders_sel);

    // Out-of-window spans are rejected at the selected entry point as well.
    let mut dst = vec![0.0; 4];
    let err = Compute::basis_derivatives_selected(
        &selected,
        1,
        &[0.0, 1.0],
        &[2.0],
        &params,
        1,
        &mut dst,
    )
    .unwrap_err();
    assert!(matches!(err, ComputeError::InvalidInput(_)), "got {err:?}");
}

/// Backstop: a direct `cpu::basis_derivatives` call with an out-of-window span still panics on
/// the bounds-checked knot read (the facade rejects it before dispatch; this pins the backstop).
#[test]
#[should_panic(expected = "index out of bounds")]
fn cpu_kernel_backstop_panics_on_bad_span() {
    let knots = [0.0, 1.0];
    cpu::basis_derivatives(1, &knots, &[2.0], &[0.5], 1, &mut [0.0; 4]);
}
