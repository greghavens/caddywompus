//! GPU-vs-CPU equality proptests.
//!
//! Compiled only with the `cuda` or `wgpu` feature. When no f64-capable GPU device is present
//! every property prints one skip notice and passes trivially; the CPU-vs-`cw-math` checks in
//! `cpu_semantics.rs` always run regardless.
//!
//! GPU arithmetic may contract multiply-add into an FMA, so results are compared with a small
//! relative tolerance rather than bit equality. The singular-index lists are exact.
//!
//! One device is selected and its client reused across all cases (the [`Compute`] facade
//! re-selects per call, which would measure device opening, not kernels); the facade GPU path
//! itself is covered by `facade_gpu_matches_cpu_reference` below.

#![cfg(any(feature = "cuda", feature = "wgpu"))]

use cubecl::prelude::Client;
use cw_compute::{Backend, Compute, Selected, Target, cpu, gpu};
use proptest::prelude::*;

/// Small case count: the device client is cached, but launches still queue behind other jobs.
const CASES: u32 = 12;

fn cells(n: usize) -> impl Strategy<Value = Vec<f64>> {
    prop::collection::vec(-1.0e6f64..1.0e6f64, n)
        .prop_filter("finite cells", |v| v.iter().all(|x| x.is_finite()))
}

/// The first probed f64-capable GPU device, selected once and cached for the process.
fn gpu() -> Option<&'static Selected> {
    static GPU: std::sync::OnceLock<Option<Selected>> = std::sync::OnceLock::new();
    GPU.get_or_init(|| {
        let device = cw_compute::probe()
            .into_iter()
            .find(|d| d.backend != Backend::Cpu && d.f64)?;
        let target = match device.backend {
            Backend::Cuda => Target::Cuda,
            Backend::Wgpu => Target::Wgpu,
            Backend::Cpu => return None,
        };
        cw_compute::select(target).ok()
    })
    .as_ref()
}

/// Print the skip notice once per process.
fn skip_notice() {
    static NOTICED: std::sync::OnceLock<()> = std::sync::OnceLock::new();
    if NOTICED.set(()).is_ok() {
        eprintln!("gpu_eq: skipping — no f64-capable CUDA/Vulkan device found");
    }
}

/// Borrow the cached client, printing the skip notice when no device is present.
fn client_of(selected: &Selected) -> Option<&Client> {
    let Selected {
        client: Some(client),
        ..
    } = selected
    else {
        return None;
    };
    Some(client)
}

/// Relative-tolerance cell comparison (GPU compilers may fuse multiply-add).
fn near(x: f64, y: f64) -> bool {
    let scale = x.abs().max(y.abs()).max(1.0);
    (x - y).abs() <= 1e-9 * scale
}

fn cells_near(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| near(*x, *y))
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(CASES))]

    /// GPU `transform_points` equals the CPU reference.
    #[test]
    fn gpu_transform_points(mc in cells(16), src in cells(3 * 4)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut m = [0.0f64; 16];
        m.copy_from_slice(&mc);
        let mut expect = vec![0.0f64; src.len()];
        let mut got = vec![0.0f64; src.len()];
        cpu::transform_points(&m, &src, &mut expect);
        gpu::transform_points(client, &m, &src, &mut got).expect("gpu transform_points");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `transform_points_multi` equals the CPU reference.
    #[test]
    fn gpu_transform_points_multi(mats in cells(16 * 3), src in cells(3 * 3)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![0.0f64; src.len()];
        let mut got = vec![0.0f64; src.len()];
        cpu::transform_points_multi(&mats, &src, &mut expect);
        gpu::transform_points_multi(client, &mats, &src, &mut got).expect("gpu multi");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `transform_vectors` equals the CPU reference.
    #[test]
    fn gpu_transform_vectors(mc in cells(16), src in cells(3 * 4)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut m = [0.0f64; 16];
        m.copy_from_slice(&mc);
        let mut expect = vec![0.0f64; src.len()];
        let mut got = vec![0.0f64; src.len()];
        cpu::transform_vectors(&m, &src, &mut expect);
        gpu::transform_vectors(client, &m, &src, &mut got).expect("gpu transform_vectors");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `transform_vectors_multi` equals the CPU reference.
    #[test]
    fn gpu_transform_vectors_multi(mats in cells(16 * 3), src in cells(3 * 3)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![0.0f64; src.len()];
        let mut got = vec![0.0f64; src.len()];
        cpu::transform_vectors_multi(&mats, &src, &mut expect);
        gpu::transform_vectors_multi(client, &mats, &src, &mut got).expect("gpu multi vec");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `dot` equals the CPU reference.
    #[test]
    fn gpu_dot(a in cells(3 * 5), b in cells(3 * 5)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![0.0f64; a.len() / 3];
        let mut got = vec![0.0f64; a.len() / 3];
        cpu::dot(&a, &b, &mut expect);
        gpu::dot(client, &a, &b, &mut got).expect("gpu dot");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `cross` equals the CPU reference.
    #[test]
    fn gpu_cross(a in cells(3 * 5), b in cells(3 * 5)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![0.0f64; a.len()];
        let mut got = vec![0.0f64; a.len()];
        cpu::cross(&a, &b, &mut expect);
        gpu::cross(client, &a, &b, &mut got).expect("gpu cross");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `normalize` equals the CPU reference.
    #[test]
    fn gpu_normalize(src in cells(3 * 5)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![0.0f64; src.len()];
        let mut got = vec![0.0f64; src.len()];
        cpu::normalize(&src, &mut expect);
        gpu::normalize(client, &src, &mut got).expect("gpu normalize");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `lengths` equals the CPU reference.
    #[test]
    fn gpu_lengths(src in cells(3 * 5)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![0.0f64; src.len() / 3];
        let mut got = vec![0.0f64; src.len() / 3];
        cpu::lengths(&src, &mut expect);
        gpu::lengths(client, &src, &mut got).expect("gpu lengths");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `matmul3` equals the CPU reference.
    #[test]
    fn gpu_matmul3(a in cells(9), b in cells(9)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![0.0f64; 9];
        let mut got = vec![0.0f64; 9];
        cpu::matmul3(&a, &b, &mut expect);
        gpu::matmul3(client, &a, &b, &mut got).expect("gpu matmul3");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `matmul4` equals the CPU reference.
    #[test]
    fn gpu_matmul4(a in cells(16), b in cells(16)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![0.0f64; 16];
        let mut got = vec![0.0f64; 16];
        cpu::matmul4(&a, &b, &mut expect);
        gpu::matmul4(client, &a, &b, &mut got).expect("gpu matmul4");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `gemm` equals the CPU reference on a non-square batch.
    #[test]
    fn gpu_gemm(_seed in 0..1u64) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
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
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `determinant3` equals the CPU reference.
    #[test]
    fn gpu_determinant3(mats in cells(9 * 3)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![0.0f64; mats.len() / 9];
        let mut got = vec![0.0f64; mats.len() / 9];
        cpu::determinant3(&mats, &mut expect);
        gpu::determinant3(client, &mats, &mut got).expect("gpu det3");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `determinant4` equals the CPU reference.
    #[test]
    fn gpu_determinant4(mats in cells(16 * 3)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![0.0f64; mats.len() / 16];
        let mut got = vec![0.0f64; mats.len() / 16];
        cpu::determinant4(&mats, &mut expect);
        gpu::determinant4(client, &mats, &mut got).expect("gpu det4");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `inverse3` matches the CPU reference: same singular list, same cells otherwise.
    #[test]
    fn gpu_inverse3(mats in cells(9 * 3)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![f64::NAN; mats.len()];
        let mut got = vec![f64::NAN; mats.len()];
        let expect_singular = cpu::inverse3(&mats, &mut expect);
        let got_singular = gpu::inverse3(client, &mats, &mut got).expect("gpu inverse3");
        prop_assert_eq!(got_singular.as_slice(), expect_singular.as_slice());
        for i in 0..mats.len() / 9 {
            if expect_singular.contains(&i) {
                prop_assert!(got[9 * i..9 * i + 9].iter().all(|x| x.is_nan()));
            } else {
                prop_assert!(cells_near(&got[9 * i..9 * i + 9], &expect[9 * i..9 * i + 9]));
            }
        }
    }

    /// GPU `inverse4` matches the CPU reference: same singular list, same cells otherwise.
    #[test]
    fn gpu_inverse4(mats in cells(16 * 2)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![f64::NAN; mats.len()];
        let mut got = vec![f64::NAN; mats.len()];
        let expect_singular = cpu::inverse4(&mats, &mut expect);
        let got_singular = gpu::inverse4(client, &mats, &mut got).expect("gpu inverse4");
        prop_assert_eq!(got_singular.as_slice(), expect_singular.as_slice());
        for i in 0..mats.len() / 16 {
            if expect_singular.contains(&i) {
                prop_assert!(got[16 * i..16 * i + 16].iter().all(|x| x.is_nan()));
            } else {
                prop_assert!(cells_near(&got[16 * i..16 * i + 16], &expect[16 * i..16 * i + 16]));
            }
        }
    }

    /// GPU `pair_distances` equals the CPU reference.
    #[test]
    fn gpu_pair_distances(a in cells(3 * 5), b in cells(3 * 5)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let mut expect = vec![0.0f64; a.len() / 3];
        let mut got = vec![0.0f64; a.len() / 3];
        cpu::pair_distances(&a, &b, &mut expect);
        gpu::pair_distances(client, &a, &b, &mut got).expect("gpu pair_distances");
        prop_assert!(cells_near(&got, &expect));
    }

    /// GPU `min_distance` matches the CPU reference (index exact, distance within tolerance).
    #[test]
    fn gpu_min_distance(a in cells(3 * 6), b in cells(3 * 6)) {
        let Some(selected) = gpu() else { skip_notice(); return Ok(()); };
        let Some(client) = client_of(selected) else { return Ok(()); };
        let expect = cpu::min_distance(&a, &b).expect("cpu min_distance");
        let got = gpu::min_distance(client, &a, &b).expect("gpu min_distance");
        prop_assert_eq!(got.index, expect.index);
        prop_assert!(near(got.distance, expect.distance));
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

/// The facade's GPU path (select + route + launch) agrees with the CPU reference. Skips
/// without a device. Uses a handful of calls, not a sweep: each call re-selects the device.
#[test]
fn facade_gpu_matches_cpu_reference() {
    let Some(target) = cw_compute::probe()
        .into_iter()
        .find(|d| d.backend != Backend::Cpu && d.f64)
        .map(|d| match d.backend {
            Backend::Cuda => Target::Cuda,
            Backend::Wgpu => Target::Wgpu,
            Backend::Cpu => unreachable!(),
        })
    else {
        skip_notice();
        return;
    };
    let m = [
        2.0, 0.0, 0.0, 1.0, 0.0, 2.0, 0.0, 1.0, 0.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0, 1.0,
    ];
    let src = vec![1.0, 2.0, 3.0, -4.0, 5.0, -6.0, 7.0, -8.0, 9.0];
    let mut expect = vec![0.0f64; src.len()];
    let mut got = vec![0.0f64; src.len()];
    cpu::transform_points(&m, &src, &mut expect);
    Compute::transform_points(target, &m, &src, &mut got).expect("facade gpu transform_points");
    assert!(cells_near(&got, &expect));

    let mut d = vec![0.0f64; 3];
    Compute::dot(target, &src, &src, &mut d).expect("facade gpu dot");
    let mut expect_dot = vec![0.0f64; 3];
    cpu::dot(&src, &src, &mut expect_dot);
    assert!(cells_near(&d, &expect_dot));
}
