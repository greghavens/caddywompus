//! GPU-vs-CPU equality proptests.
//!
//! Compiled only with the `cuda` or `wgpu` feature. When no f64-capable GPU device is present
//! every property prints one skip notice and passes trivially; the CPU-vs-`cw-math` checks in
//! `cpu_semantics.rs` always run regardless.
//!
//! Every kernel keeps its products from fusing into multiply-adds, so results are compared bit
//! for bit.
//!
//! Every available GPU backend is selected once and its client reused across all cases (the
//! [`Compute`] facade re-selects per call, which would measure device opening, not kernels);
//! the facade GPU path itself is covered by `facade_gpu_matches_cpu_reference` below. A
//! backend that probing finds an f64-capable device for but that fails selection fails the
//! suite loudly instead of skipping silently.

#![cfg(any(feature = "cuda", feature = "wgpu"))]

use cubecl::prelude::Client;
use cw_compute::{Backend, Compute, DeviceInfo, Selected, Target, cpu, gpu};
use proptest::prelude::*;

/// Small case count: the device client is cached, but launches still queue behind other jobs.
const CASES: u32 = 12;

fn cells(n: usize) -> impl Strategy<Value = Vec<f64>> {
    prop::collection::vec(-1.0e6f64..1.0e6f64, n)
        .prop_filter("finite cells", |v| v.iter().all(|x| x.is_finite()))
}

/// Every GPU backend this machine offers and that selects cleanly, in preference order
/// (CUDA, then wgpu); selected once and cached for the process. A backend with no probed
/// device is skipped; a backend that probed an f64-capable device but fails selection is a
/// hard error, because silently skipping would hide a broken device path.
fn gpus() -> &'static [Selected] {
    static GPUS: std::sync::OnceLock<Vec<Selected>> = std::sync::OnceLock::new();
    GPUS.get_or_init(|| {
        let probed = cw_compute::probe();
        let mut out = Vec::new();
        #[cfg(feature = "cuda")]
        select_if_probed(&mut out, &probed, Backend::Cuda, Target::Cuda);
        #[cfg(feature = "wgpu")]
        select_if_probed(&mut out, &probed, Backend::Wgpu, Target::Wgpu);
        out
    })
}

/// Add `target`'s selection to `out` when probing found an f64-capable device for `backend`;
/// panic when selection fails despite a probed device.
fn select_if_probed(
    out: &mut Vec<Selected>,
    probed: &[DeviceInfo],
    backend: Backend,
    target: Target,
) {
    let present = probed.iter().any(|d| d.backend == backend && d.f64);
    if !present {
        return;
    }
    match cw_compute::select(target) {
        Ok(selected) => out.push(selected),
        Err(err) => panic!("gpu_eq: {backend} probed a device but selection failed: {err:?}"),
    }
}

/// Print the skip notice once per process.
fn skip_notice() {
    static NOTICED: std::sync::OnceLock<()> = std::sync::OnceLock::new();
    if NOTICED.set(()).is_ok() {
        eprintln!("gpu_eq: skipping — no f64-capable CUDA/Vulkan device found");
    }
}

/// Run one parity case on every selected GPU backend. With no GPU device on the machine,
/// print the skip notice once and do nothing.
fn each_gpu(mut f: impl FnMut(&Selected, &Client)) {
    let gpus = gpus();
    if gpus.is_empty() {
        skip_notice();
        return;
    }
    for selected in gpus {
        let client = selected
            .client
            .as_ref()
            .expect("gpu_eq: GPU selection always carries a client");
        f(selected, client);
    }
}

/// Bit-exact cell comparison: the GPU kernels keep products from fusing into multiply-adds, so
/// every cell must carry the CPU reference's bits (any two NaNs count as equal, since NaN
/// payloads are not part of the contract).
fn same_bits(x: f64, y: f64) -> bool {
    x.to_bits() == y.to_bits() || (x.is_nan() && y.is_nan())
}

fn cells_same(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| same_bits(*x, *y))
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(CASES))]

    /// GPU `transform_points` equals the CPU reference.
    #[test]
    fn gpu_transform_points(mc in cells(16), src in cells(3 * 4)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut m = [0.0f64; 16];
            m.copy_from_slice(&mc);
            let mut expect = vec![0.0f64; src.len()];
            let mut got = vec![0.0f64; src.len()];
            cpu::transform_points(&m, &src, &mut expect);
            gpu::transform_points(client, &m, &src, &mut got).expect("gpu transform_points");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `transform_points_multi` equals the CPU reference.
    #[test]
    fn gpu_transform_points_multi(mats in cells(16 * 3), src in cells(3 * 3)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![0.0f64; src.len()];
            let mut got = vec![0.0f64; src.len()];
            cpu::transform_points_multi(&mats, &src, &mut expect);
            gpu::transform_points_multi(client, &mats, &src, &mut got).expect("gpu multi");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `transform_vectors` equals the CPU reference.
    #[test]
    fn gpu_transform_vectors(mc in cells(16), src in cells(3 * 4)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut m = [0.0f64; 16];
            m.copy_from_slice(&mc);
            let mut expect = vec![0.0f64; src.len()];
            let mut got = vec![0.0f64; src.len()];
            cpu::transform_vectors(&m, &src, &mut expect);
            gpu::transform_vectors(client, &m, &src, &mut got).expect("gpu transform_vectors");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `transform_vectors_multi` equals the CPU reference.
    #[test]
    fn gpu_transform_vectors_multi(mats in cells(16 * 3), src in cells(3 * 3)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![0.0f64; src.len()];
            let mut got = vec![0.0f64; src.len()];
            cpu::transform_vectors_multi(&mats, &src, &mut expect);
            gpu::transform_vectors_multi(client, &mats, &src, &mut got).expect("gpu multi vec");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `dot` equals the CPU reference.
    #[test]
    fn gpu_dot(a in cells(3 * 5), b in cells(3 * 5)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![0.0f64; a.len() / 3];
            let mut got = vec![0.0f64; a.len() / 3];
            cpu::dot(&a, &b, &mut expect);
            gpu::dot(client, &a, &b, &mut got).expect("gpu dot");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `cross` equals the CPU reference.
    #[test]
    fn gpu_cross(a in cells(3 * 5), b in cells(3 * 5)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![0.0f64; a.len()];
            let mut got = vec![0.0f64; a.len()];
            cpu::cross(&a, &b, &mut expect);
            gpu::cross(client, &a, &b, &mut got).expect("gpu cross");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `normalize` equals the CPU reference.
    #[test]
    fn gpu_normalize(src in cells(3 * 5)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![0.0f64; src.len()];
            let mut got = vec![0.0f64; src.len()];
            cpu::normalize(&src, &mut expect);
            gpu::normalize(client, &src, &mut got).expect("gpu normalize");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `lengths` equals the CPU reference.
    #[test]
    fn gpu_lengths(src in cells(3 * 5)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![0.0f64; src.len() / 3];
            let mut got = vec![0.0f64; src.len() / 3];
            cpu::lengths(&src, &mut expect);
            gpu::lengths(client, &src, &mut got).expect("gpu lengths");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `matmul3` equals the CPU reference.
    #[test]
    fn gpu_matmul3(a in cells(9), b in cells(9)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![0.0f64; 9];
            let mut got = vec![0.0f64; 9];
            cpu::matmul3(&a, &b, &mut expect);
            gpu::matmul3(client, &a, &b, &mut got).expect("gpu matmul3");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `matmul4` equals the CPU reference.
    #[test]
    fn gpu_matmul4(a in cells(16), b in cells(16)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![0.0f64; 16];
            let mut got = vec![0.0f64; 16];
            cpu::matmul4(&a, &b, &mut expect);
            gpu::matmul4(client, &a, &b, &mut got).expect("gpu matmul4");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `gemm` equals the CPU reference on a non-square batch.
    #[test]
    fn gpu_gemm(_seed in 0..1u64) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            const M: usize = 100;
            const N: usize = 37;
            const K: usize = 23;
            let mut a = vec![0.0f64; M * K];
            let mut b = vec![0.0f64; K * N];
            let mut rng = 0x9E37_79B9_7F4A_7C15_u64;
            let mut next = move || {
                rng ^= rng >> 12;
                rng ^= rng << 25;
                rng ^= rng >> 27;
                let u = rng.wrapping_mul(0x2545_F491_4F6C_DD1D);
                (u as f64 / u32::MAX as f64) * 2.0 - 1.0
            };
            for x in a.iter_mut() {
                *x = next();
            }
            for x in b.iter_mut() {
                *x = next();
            }
            let mut expect = vec![0.0f64; M * N];
            let mut got = vec![0.0f64; M * N];
            cpu::gemm(&a, &b, &mut expect, M, N, K);
            gpu::gemm(client, &a, &b, &mut got, M, N, K).expect("gpu gemm");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `determinant3` equals the CPU reference.
    #[test]
    fn gpu_determinant3(mats in cells(9 * 3)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![0.0f64; mats.len() / 9];
            let mut got = vec![0.0f64; mats.len() / 9];
            cpu::determinant3(&mats, &mut expect);
            gpu::determinant3(client, &mats, &mut got).expect("gpu det3");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `determinant4` equals the CPU reference.
    #[test]
    fn gpu_determinant4(mats in cells(16 * 3)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![0.0f64; mats.len() / 16];
            let mut got = vec![0.0f64; mats.len() / 16];
            cpu::determinant4(&mats, &mut expect);
            gpu::determinant4(client, &mats, &mut got).expect("gpu det4");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `inverse3` equals the CPU reference bit for bit.
    #[test]
    fn gpu_inverse3(mats in cells(9 * 3)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![f64::NAN; mats.len()];
            let mut got = vec![f64::NAN; mats.len()];
            cpu::inverse3(&mats, &mut expect);
            gpu::inverse3(client, &mats, &mut got).expect("gpu inverse3");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `inverse4` equals the CPU reference bit for bit on both paths: a general bottom row
    /// (Gauss-Jordan) and an affine one (closed form).
    #[test]
    fn gpu_inverse4(mats in cells(16 * 2)) {
        let mut batch = mats.clone();
        batch[28..32].copy_from_slice(&[0.0, 0.0, 0.0, 1.0]);
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![f64::NAN; batch.len()];
            let mut got = vec![f64::NAN; batch.len()];
            cpu::inverse4(&batch, &mut expect);
            gpu::inverse4(client, &batch, &mut got).expect("gpu inverse4");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `pair_distances` equals the CPU reference.
    #[test]
    fn gpu_pair_distances(a in cells(3 * 5), b in cells(3 * 5)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let mut expect = vec![0.0f64; a.len() / 3];
            let mut got = vec![0.0f64; a.len() / 3];
            cpu::pair_distances(&a, &b, &mut expect);
            gpu::pair_distances(client, &a, &b, &mut got).expect("gpu pair_distances");
            if !cells_same(&got, &expect) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }

    /// GPU `min_distance` matches the CPU reference (same index, same distance bits).
    #[test]
    fn gpu_min_distance(a in cells(3 * 6), b in cells(3 * 6)) {
        let mut bad: Option<Backend> = None;
        each_gpu(|selected, client| {
            let expect = cpu::min_distance(&a, &b).expect("cpu min_distance");
            let got = gpu::min_distance(client, &a, &b).expect("gpu min_distance");
            if got.index != expect.index || !same_bits(got.distance, expect.distance) {
                bad.get_or_insert(selected.backend);
            }
        });
        prop_assert!(bad.is_none(), "parity mismatch on {bad:?}");
    }
}

/// The facade routes `Target::Cpu` to the CPU reference (runs even without any GPU device).
#[test]
fn facade_cpu_target_routes_to_cpu_reference() {
    let m = [
        1.0, 0.0, 0.0, 2.0, 0.0, 1.0, 0.0, 3.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
    ];
    let src = vec![1.0, 2.0, 3.0, -4.0, 5.0, -6.0];
    let mut expect = vec![0.0f64; src.len()];
    let mut got = vec![0.0f64; src.len()];
    cpu::transform_points(&m, &src, &mut expect);
    Compute::transform_points(Target::Cpu, &m, &src, &mut got).expect("cpu facade");
    assert_eq!(got, expect);

    let mut d = vec![0.0f64; 2];
    Compute::dot(Target::Cpu, &src, &src, &mut d).expect("cpu facade dot");
    let mut expect_dot = vec![0.0f64; 2];
    cpu::dot(&src, &src, &mut expect_dot);
    assert_eq!(d, expect_dot);
    let mut c = vec![0.0f64; src.len()];
    Compute::cross(Target::Cpu, &src, &src, &mut c).expect("cpu facade cross");
    let mut expect_cross = vec![0.0f64; src.len()];
    cpu::cross(&src, &src, &mut expect_cross);
    assert_eq!(c, expect_cross);
}

/// The facade's GPU path (select + route + launch) agrees with the CPU reference, on every
/// GPU backend this machine offers. Skips without a device. Uses a handful of calls, not a
/// sweep: each call re-selects the device.
#[test]
fn facade_gpu_matches_cpu_reference() {
    let targets: Vec<Target> = gpus()
        .iter()
        .map(|selected| match selected.backend {
            Backend::Cuda => Target::Cuda,
            Backend::Wgpu => Target::Wgpu,
            Backend::Cpu => unreachable!("GPU selection never yields the CPU reference"),
        })
        .collect();
    if targets.is_empty() {
        skip_notice();
        return;
    }
    let m = [
        2.0, 0.0, 0.0, 1.0, 0.0, 2.0, 0.0, 1.0, 0.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0, 1.0,
    ];
    let src = vec![1.0, 2.0, 3.0, -4.0, 5.0, -6.0, 7.0, -8.0, 9.0];
    for &target in &targets {
        let mut expect = vec![0.0f64; src.len()];
        let mut got = vec![0.0f64; src.len()];
        cpu::transform_points(&m, &src, &mut expect);
        Compute::transform_points(target, &m, &src, &mut got).expect("facade gpu transform_points");
        assert!(
            cells_same(&got, &expect),
            "{target:?} transform_points mismatch"
        );

        let mut d = vec![0.0f64; 3];
        Compute::dot(target, &src, &src, &mut d).expect("facade gpu dot");
        let mut expect_dot = vec![0.0f64; 3];
        cpu::dot(&src, &src, &mut expect_dot);
        assert!(cells_same(&d, &expect_dot), "{target:?} dot mismatch");
    }
}

/// The GPU minimum-distance reduction picks the same pair as the CPU fold when NaN pairs are
/// present: a NaN pair never hides a finite minimum (whichever side of a reduction step it
/// lands on), a NaN pair 0 is never displaced, and an infinite pair 0 beats NaN pairs.
#[test]
fn gpu_min_distance_non_finite_matches_cpu() {
    let nan = f64::NAN;
    let inf = f64::INFINITY;
    let mut batches: Vec<Vec<[f64; 3]>> = vec![
        vec![
            [3.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [nan, 0.0, 0.0],
            [1.0, 0.0, 0.0],
        ],
        vec![[nan, 0.0, 0.0], [1.0, 0.0, 0.0]],
        vec![[inf, 0.0, 0.0], [nan, 0.0, 0.0]],
        vec![[inf, 0.0, 0.0], [nan, 0.0, 0.0], [inf, 0.0, 0.0]],
    ];
    // A large batch with NaN pairs on both sides of the reduction steps.
    let mut big: Vec<[f64; 3]> = (0..10_000).map(|i| [10.0 + i as f64, 0.0, 0.0]).collect();
    for i in (1..big.len()).step_by(3) {
        big[i][0] = nan;
    }
    big[7777] = [0.5, 0.0, 0.0];
    batches.push(big.clone());
    big[0][0] = nan;
    batches.push(big);
    each_gpu(|selected, client| {
        for (k, pts) in batches.iter().enumerate() {
            let a = vec![0.0f64; 3 * pts.len()];
            let b: Vec<f64> = pts.iter().flatten().copied().collect();
            let expect = cpu::min_distance(&a, &b).expect("cpu min_distance");
            let got = gpu::min_distance(client, &a, &b).expect("gpu min_distance");
            assert_eq!(
                got.index, expect.index,
                "{:?} batch {k}: GPU picked another pair",
                selected.backend
            );
            assert!(
                same_bits(got.distance, expect.distance),
                "{:?} batch {k}: distance {} vs {}",
                selected.backend,
                got.distance,
                expect.distance
            );
        }
        // The first batch's winner is pair 3 at distance 1.
        let a = vec![0.0f64; 12];
        let b: Vec<f64> = batches[0].iter().flatten().copied().collect();
        let got = gpu::min_distance(client, &a, &b).expect("gpu min_distance");
        assert_eq!((got.index, got.distance), (3, 1.0));
    });
}

/// Matrices whose determinant is exactly 0 when every product is rounded on its own but about
/// -1.8e-12 when a multiply-add is fused. The CPU inverse of each is non-finite; the GPU must
/// compute the same determinant and inverse bits (3×3, 4×4 affine closed form, and 4×4
/// Gauss-Jordan), together with a tiny-determinant matrix that inverts normally.
#[test]
fn gpu_inverse_matches_cpu_where_fusion_would_change_it() {
    let a = 2f64.powi(21) * (1.0 + 2f64.powi(-30));
    let b = 2f64.powi(21);
    let d = 1.0 - 2f64.powi(-30);
    let mut m3 = vec![a, b, 0.0, 1.0, d, 0.0, 0.0, 0.0, 1.0];
    m3.extend([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1e-12]);
    let affine = [
        a, b, 0.0, 0.0, 1.0, d, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
    ];
    let mut general = affine;
    general[15] = 2.0;
    let m4 = [affine, general].concat();

    let mut det3 = vec![f64::NAN; 2];
    cpu::determinant3(&m3, &mut det3);
    let mut det4 = vec![f64::NAN; 2];
    cpu::determinant4(&m4, &mut det4);
    assert_eq!((det3[0], det4[0]), (0.0, 0.0), "CPU reference determinants");
    let mut inv3 = vec![f64::NAN; m3.len()];
    cpu::inverse3(&m3, &mut inv3);
    let mut inv4 = vec![f64::NAN; m4.len()];
    cpu::inverse4(&m4, &mut inv4);
    assert!(
        inv3[..9].iter().any(|x| !x.is_finite()),
        "CPU 3×3 inverse is non-finite"
    );
    assert_eq!(inv3[17], 1e12, "tiny determinant inverts");
    assert!(
        inv4[..12].iter().any(|x| !x.is_finite()),
        "CPU affine inverse is non-finite"
    );

    each_gpu(|selected, client| {
        let backend = selected.backend;
        let mut got = vec![f64::NAN; 2];
        gpu::determinant3(client, &m3, &mut got).expect("gpu determinant3");
        assert!(
            cells_same(&got, &det3),
            "{backend:?} determinant3 {got:?} vs {det3:?}"
        );
        let mut got = vec![f64::NAN; 2];
        gpu::determinant4(client, &m4, &mut got).expect("gpu determinant4");
        assert!(
            cells_same(&got, &det4),
            "{backend:?} determinant4 {got:?} vs {det4:?}"
        );
        let mut got = vec![f64::NAN; m3.len()];
        gpu::inverse3(client, &m3, &mut got).expect("gpu inverse3");
        assert!(
            cells_same(&got, &inv3),
            "{backend:?} inverse3 {got:?} vs {inv3:?}"
        );
        let mut got = vec![f64::NAN; m4.len()];
        gpu::inverse4(client, &m4, &mut got).expect("gpu inverse4");
        assert!(
            cells_same(&got, &inv4),
            "{backend:?} inverse4 {got:?} vs {inv4:?}"
        );
    });
}

/// Knot spans and basis rows are bit-identical between GPU and CPU: spans at exact interior
/// knots and both domain ends, and a sweep of 1,000,003 evenly spaced parameters (both ends
/// included) through a cubic with derivative orders up to 3.
#[test]
fn gpu_basis_rows_match_cpu_bit_for_bit() {
    each_gpu(|selected, client| {
        let backend = selected.backend;
        // Degree 2, knots [0,0,0,0.5,1,1,1]: an interior knot belongs to the span on its right,
        // the end parameter to the last non-empty span.
        let knots = [0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0];
        let params = [1.0, 0.5, 0.0, 0.5 - 1e-13];
        let mut got = vec![f64::NAN; params.len()];
        gpu::find_spans(client, 2, &knots, 4, &params, &mut got).expect("gpu find_spans");
        let mut want = vec![f64::NAN; params.len()];
        cpu::find_spans(2, &knots, 4, &params, &mut want);
        assert_eq!(want, [3.0, 3.0, 2.0, 2.0], "CPU reference spans");
        assert_eq!(got, want, "{backend:?} spans");

        let degree = 3;
        let knots = [0.0, 0.0, 0.0, 0.0, 0.1, 0.35, 0.7, 1.0, 1.0, 1.0, 1.0];
        let n = knots.len() - degree - 1;
        let count = 1_000_003usize;
        let params: Vec<f64> = (0..count).map(|i| i as f64 / (count - 1) as f64).collect();
        let mut spans = vec![f64::NAN; count];
        gpu::find_spans(client, degree, &knots, n, &params, &mut spans).expect("gpu find_spans");
        let mut cpu_spans = vec![f64::NAN; count];
        cpu::find_spans(degree, &knots, n, &params, &mut cpu_spans);
        assert_eq!(spans, cpu_spans, "{backend:?} sweep spans");
        for order in 0..=3 {
            let row = (order + 1) * (degree + 1);
            let mut got = vec![f64::NAN; count * row];
            gpu::basis_derivatives(client, degree, &knots, &spans, &params, order, &mut got)
                .expect("gpu basis_derivatives");
            let mut want = vec![f64::NAN; count * row];
            cpu::basis_derivatives(degree, &knots, &cpu_spans, &params, order, &mut want);
            let mismatches = got
                .iter()
                .zip(&want)
                .filter(|(g, w)| !same_bits(**g, **w))
                .count();
            assert_eq!(mismatches, 0, "{backend:?} order {order}: cells differ");
        }
    });
}

/// A NaN cell or a determinant that overflows gives the same non-finite inverse cells on the
/// GPU as on the CPU (including the NaN pivot choice of Gauss-Jordan); finite neighbours invert
/// bit for bit.
#[test]
fn gpu_non_finite_inverses_match_cpu() {
    let mut m3 = vec![f64::NAN, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    m3.extend([1e300, 0.0, 0.0, 0.0, 1e300, 0.0, 0.0, 0.0, 1e300]);
    m3.extend([2.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 8.0]);
    let mut m4 = vec![0.0f64; 16 * 4];
    for k in 0..4 {
        m4[5 * k] = 1.0;
        m4[16 + 5 * k] = 1e200;
        m4[32 + 5 * k] = 0.5;
        m4[48 + 5 * k] = 3.0;
    }
    m4[3] = f64::NAN; // affine path with a NaN translation
    m4[31] = 2.0; // Gauss-Jordan path, huge diagonal
    m4[52] = f64::NAN; // Gauss-Jordan path with a NaN below the first pivot
    let mut inv3 = vec![0.0f64; m3.len()];
    cpu::inverse3(&m3, &mut inv3);
    let mut inv4 = vec![0.0f64; m4.len()];
    cpu::inverse4(&m4, &mut inv4);
    assert!(
        inv3[..9].iter().any(|x| x.is_nan()),
        "CPU: NaN cell gives NaN cells"
    );
    assert!(
        inv4[..16].iter().any(|x| x.is_nan()),
        "CPU: NaN translation gives NaN cells"
    );
    assert!(
        inv4[48..64].iter().any(|x| x.is_nan()),
        "CPU: NaN pivot gives NaN cells"
    );
    each_gpu(|selected, client| {
        let backend = selected.backend;
        let mut got = vec![0.0f64; m3.len()];
        gpu::inverse3(client, &m3, &mut got).expect("gpu inverse3");
        assert!(
            cells_same(&got, &inv3),
            "{backend:?} inverse3 {got:?} vs {inv3:?}"
        );
        let mut got = vec![0.0f64; m4.len()];
        gpu::inverse4(client, &m4, &mut got).expect("gpu inverse4");
        assert!(
            cells_same(&got, &inv4),
            "{backend:?} inverse4 {got:?} vs {inv4:?}"
        );
    });
}

/// Non-finite input gives the same cells on the GPU as on the CPU: a vector with a NaN
/// component passes `normalize` through unchanged, and a point whose homogeneous `w` is NaN or
/// infinite is scaled by its reciprocal.
#[test]
fn gpu_non_finite_inputs_take_cpu_branches() {
    let nan = f64::NAN;
    let inf = f64::INFINITY;
    let v = vec![1.0, nan, 2.0, inf, 0.0, 0.0, 3.0, 4.0, 0.0];
    let mut want_n = vec![0.0f64; v.len()];
    cpu::normalize(&v, &mut want_n);
    assert_eq!(want_n[0], 1.0, "CPU reference passes a NaN vector through");
    let mut m = [0.0f64; 16];
    m[0] = 1.0;
    m[5] = 1.0;
    m[10] = 1.0;
    m[12] = 1.0; // w = x
    let p = vec![nan, 1.0, 1.0, inf, 1.0, 1.0, 2.0, 1.0, 1.0];
    let mut want_p = vec![0.0f64; p.len()];
    cpu::transform_points(&m, &p, &mut want_p);
    each_gpu(|selected, client| {
        let backend = selected.backend;
        let mut got = vec![0.0f64; v.len()];
        gpu::normalize(client, &v, &mut got).expect("gpu normalize");
        assert!(
            cells_same(&got, &want_n),
            "{backend:?} normalize {got:?} vs {want_n:?}"
        );
        let mut got = vec![0.0f64; p.len()];
        gpu::transform_points(client, &m, &p, &mut got).expect("gpu transform_points");
        assert!(
            cells_same(&got, &want_p),
            "{backend:?} transform_points {got:?} vs {want_p:?}"
        );
    });
}

/// GPU `gemm` seeds each sum with its first product like the CPU, so a row of `-0.0` products
/// stays `-0.0`; GPU block determinants ignore the cells outside the block like the CPU.
#[test]
fn gpu_gemm_negative_zero_and_block_determinants_match_cpu() {
    let a = [
        -1.0, -1.0, -1.0, -1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0,
    ];
    let b = [
        0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
    ];
    let mut want = vec![f64::NAN; 16];
    cpu::gemm(&a, &b, &mut want, 4, 4, 4);
    assert_eq!(want[0].to_bits(), (-0.0f64).to_bits());
    let m3 = [2.0, 1.0, 99.0, 3.0, 4.0, 99.0, 99.0, 99.0, 99.0];
    let mut d3 = [f64::NAN; 1];
    cpu::determinant3(&m3, &mut d3);
    let mut d4 = [f64::NAN; 1];
    cpu::determinant4(&a, &mut d4);
    each_gpu(|selected, client| {
        let backend = selected.backend;
        let mut got = vec![f64::NAN; 16];
        gpu::gemm(client, &a, &b, &mut got, 4, 4, 4).expect("gpu gemm");
        assert!(
            cells_same(&got, &want),
            "{backend:?} gemm {got:?} vs {want:?}"
        );
        let mut g3 = [f64::NAN; 1];
        gpu::determinant3(client, &m3, &mut g3).expect("gpu determinant3");
        assert!(cells_same(&g3, &d3), "{backend:?} determinant3");
        let mut g4 = [f64::NAN; 1];
        gpu::determinant4(client, &a, &mut g4).expect("gpu determinant4");
        assert!(cells_same(&g4, &d4), "{backend:?} determinant4");
    });
}

/// Probing lists every CUDA device the runtime enumerates: there is no fixed device limit.
#[cfg(feature = "cuda")]
#[test]
fn probe_lists_every_cuda_device() {
    let probed = cw_compute::probe()
        .iter()
        .filter(|d| d.backend == Backend::Cuda)
        .count();
    let enumerated = cubecl::Device::enumerate_all()
        .iter()
        .filter(|d| matches!(d, cubecl::Device::Cuda(_)))
        .count();
    assert_eq!(probed, enumerated);
}
