//! Pins of behaviour not yet confirmed against Fusion.
//!
//! Each test matches one numbered item of the crate's `UNCERTAIN.md` and is ignored until a
//! differential run against Fusion confirms it. Run them with `cargo test -- --ignored`.

use cw_compute::cpu;

/// UNCERTAIN.md item 1: the running winner of `min_distance` is seeded with the first pair and
/// never replaced by a NaN candidate; an all-infinite batch resolves to index 0 with distance
/// `inf`. Pins the convention on the rayon path (5000 pairs, above the serial cutoff).
#[test]
#[ignore = "UNCERTAIN.md item 1: non-finite min_distance convention, unconfirmed against Fusion"]
fn min_distance_non_finite_convention() {
    // All squared distances infinite: b - a = inf - 0 per pair.
    let a = vec![0.0f64; 3 * 5000];
    let mut b = vec![0.0f64; 3 * 5000];
    for i in 0..5000 {
        b[3 * i] = f64::INFINITY;
    }
    let m = cpu::min_distance(&a, &b).expect("non-empty batch");
    assert_eq!(
        m.index, 0,
        "first pair wins when every distance is infinite"
    );
    assert!(
        m.distance.is_infinite(),
        "distance stays inf, got {}",
        m.distance
    );

    // All squared distances NaN: inf - inf per pair. The first pair still wins.
    let mut a2 = vec![0.0f64; 3 * 5000];
    for i in 0..5000 {
        a2[3 * i] = f64::INFINITY;
    }
    let m2 = cpu::min_distance(&a2, &b).expect("non-empty batch");
    assert_eq!(m2.index, 0, "NaN never replaces the winner");
    assert!(
        m2.distance.is_nan(),
        "distance stays NaN, got {}",
        m2.distance
    );

    // A NaN candidate never replaces a finite winner.
    let a3 = vec![0.0, 0.0, 0.0, f64::INFINITY, 0.0, 0.0, 1.0, 0.0, 0.0];
    let b3 = vec![0.0, 0.0, 0.0, f64::INFINITY, 0.0, 0.0, 0.0, 0.0, 0.0];
    // pair 0: 0, pair 1: NaN, pair 2: 1 → the finite pair 0 wins.
    let m3 = cpu::min_distance(&a3, &b3).expect("non-empty batch");
    assert_eq!(m3.index, 0);
    assert_eq!(m3.distance, 0.0);
}

/// UNCERTAIN.md item 2: GPU compilers may contract the determinant multiply-add chains into
/// FMAs, so a determinant within floating-point noise of the `1e-12` singularity threshold can
/// classify differently from the CPU reference. Pins that CPU and GPU currently agree on a
/// near-threshold batch; a divergence here is the registered uncertainty. Skipped (with a
/// notice) without a GPU feature or an f64-capable device.
#[test]
#[ignore = "UNCERTAIN.md item 2: FMA contraction near the singularity threshold, unconfirmed against Fusion"]
fn gpu_singular_threshold_contraction() {
    #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
    {
        eprintln!("gpu_singular_threshold_contraction: skipping — built without a GPU feature");
    }
    #[cfg(any(feature = "cuda", feature = "wgpu"))]
    {
        let Some(selected) = cw_compute::probe()
            .into_iter()
            .find(|d| d.backend != cw_compute::Backend::Cpu && d.f64)
            .map(|d| match d.backend {
                cw_compute::Backend::Cuda => cw_compute::Target::Cuda,
                cw_compute::Backend::Wgpu => cw_compute::Target::Wgpu,
                cw_compute::Backend::Cpu => unreachable!(),
            })
            .and_then(|target| cw_compute::select(target).ok())
        else {
            eprintln!("gpu_singular_threshold_contraction: skipping — no f64-capable device");
            return;
        };
        let Some(client) = selected.client.as_ref() else {
            return;
        };

        // A diagonal 3×3 with a[8] = 1e-12 has det exactly at the threshold (singular), and a
        // scaled general matrix whose determinant lands near the threshold.
        let mut mats = vec![0.0f64; 9 * 2];
        mats[0] = 1.0;
        mats[4] = 1.0;
        mats[8] = 1e-12; // det = 1e-12 exactly → |det| <= 1e-12 → singular
        // det of [1, 2, 3; 0, 1, 4; 5, 0, 1] is 26; scaled by s, det = 26 s³ ≈ 1e-12.
        let s = 3.375_306_508_913_026e-5f64;
        let general = [1.0, 2.0, 3.0, 0.0, 1.0, 4.0, 5.0, 0.0, 1.0];
        for (j, &c) in general.iter().enumerate() {
            mats[9 + j] = c * s;
        }

        let mut expect = vec![f64::NAN; mats.len()];
        let expect_singular = cpu::inverse3(&mats, &mut expect);

        let mut got = vec![f64::NAN; mats.len()];
        let got_singular =
            cw_compute::gpu::inverse3(client, &mats, &mut got).expect("gpu inverse3");

        assert_eq!(
            got_singular, expect_singular,
            "CPU and GPU disagree on the near-threshold batch — UNCERTAIN.md item 2"
        );
    }
}

/// UNCERTAIN.md item 3: the GPU basis recurrence may contract its multiply-add chains into
/// FMAs and round differently from the CPU reference, while the routed evaluator claims bit
/// identity between backends. Pins that CPU and GPU currently produce bit-identical basis rows
/// on a representative batch (sorted parameters, repeated spans, exact endpoints); any
/// divergence here is the registered uncertainty. Skipped (with a notice) without a GPU
/// feature or an f64-capable device.
#[test]
#[ignore = "UNCERTAIN.md item 3: GPU basis parity tolerance under FMA contraction, unconfirmed against Fusion"]
fn gpu_basis_parity_fma_contraction() {
    #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
    {
        eprintln!("gpu_basis_parity_fma_contraction: skipping — built without a GPU feature");
    }
    #[cfg(any(feature = "cuda", feature = "wgpu"))]
    {
        let Some(selected) = cw_compute::probe()
            .into_iter()
            .find(|d| d.backend != cw_compute::Backend::Cpu && d.f64)
            .map(|d| match d.backend {
                cw_compute::Backend::Cuda => cw_compute::Target::Cuda,
                cw_compute::Backend::Wgpu => cw_compute::Target::Wgpu,
                cw_compute::Backend::Cpu => unreachable!(),
            })
            .and_then(|target| cw_compute::select(target).ok())
        else {
            eprintln!("gpu_basis_parity_fma_contraction: skipping — no f64-capable device");
            return;
        };
        let Some(client) = selected.client.as_ref() else {
            return;
        };

        // Clamped cubic knots with a repeated interior knot, sorted parameters including both
        // exact endpoints and several same-span repeats.
        let degree = 3;
        let n = 5;
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0];
        let params = vec![0.0, 0.1, 0.25, 0.25, 0.25, 0.5, 0.5, 0.75, 0.99, 1.0, 1.0];
        let mut spans = vec![f64::NAN; params.len()];
        cw_compute::gpu::find_spans(client, degree, &knots, n, &params, &mut spans)
            .expect("gpu find_spans");
        let mut cpu_spans = vec![f64::NAN; params.len()];
        cpu::find_spans(degree, &knots, n, &params, &mut cpu_spans);
        assert_eq!(
            spans, cpu_spans,
            "CPU and GPU disagree on spans — UNCERTAIN.md item 3"
        );

        let order = 2;
        let row = (order + 1) * (degree + 1);
        let mut got = vec![f64::NAN; params.len() * row];
        cw_compute::gpu::basis_derivatives(
            client, degree, &knots, &spans, &params, order, &mut got,
        )
        .expect("gpu basis_derivatives");
        let mut want = vec![f64::NAN; params.len() * row];
        cpu::basis_derivatives(degree, &knots, &cpu_spans, &params, order, &mut want);
        for (i, (&g, &w)) in got.iter().zip(&want).enumerate() {
            assert_eq!(
                g.to_bits(),
                w.to_bits(),
                "CPU and GPU basis rows differ at cell {i} — UNCERTAIN.md item 3"
            );
        }
    }
}
