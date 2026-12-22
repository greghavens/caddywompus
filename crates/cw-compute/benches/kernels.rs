//! Criterion benches for the cw-compute kernels.
//!
//! Method: batch kernels are swept over [`SIZES`] (1e2..1e7 points); the multi-matrix kernels
//! stop at [`MULTI_SIZE_MAX`] because one matrix per point needs 16 cells each (1e7 matrices
//! would need ~1.3 GB per input). `gemm` is benchmarked at fixed square shapes instead.
//!
//! The CPU is noisy on this machine (shared background job): numbers recorded here were only
//! taken on a quiet machine, and the threshold constants below are **provisional and
//! unmeasured** until then (see README, "Benchmarks").
//!
//! GPU benches reuse one selected client per group (the [`Compute`] facade re-selects per call,
//! which would measure device opening instead of the kernel).

use criterion::{BenchmarkId, Criterion, criterion_group, criterion_main};
use cw_compute::cpu;
use std::hint::black_box;

#[cfg(any(feature = "cuda", feature = "wgpu"))]
use cw_compute::{Backend, Selected, Target, gpu};

/// Sweep sizes for the batch kernels (points or matrices).
const SIZES: &[usize] = &[100, 1_000, 10_000, 100_000, 1_000_000, 10_000_000];

/// Upper size for the multi-matrix kernels (16 cells of matrix per point).
const MULTI_SIZE_MAX: usize = 1_000_000;

/// Fixed square shapes for `gemm` (a full 1e2..1e7 sweep would be minutes per sample).
const GEMM_SHAPES: &[(usize, usize, usize)] = &[(64, 64, 64), (256, 256, 256), (1024, 1024, 1024)];

/// Provisional, **unmeasured** routing thresholds (see README, "Benchmarks").
///
/// Below this batch size the CPU reference runs serially (matches `cpu::SERIAL_MAX`); above
/// it, work is split across rayon workers.
#[allow(dead_code)] // documented routing threshold; the code constant is private
const SERIAL_BATCH_THRESHOLD: usize = 4096;

/// Provisional, **unmeasured**: below this batch size the CPU reference is preferred over a
/// GPU launch (transfer overhead dominates). Replace with the measured crossover.
#[allow(dead_code)] // documented routing threshold, pending measurement
const GPU_BATCH_THRESHOLD: usize = 65_536;

/// Deterministic pseudo-random cells in [-1, 1] (xorshift64*, no `rand` dependency).
///
/// Each call advances a per-process counter, so successive calls draw different streams:
/// restarting the same seed every call would feed every sample identical values. The stream
/// itself stays deterministic for a given call order, so runs remain reproducible.
fn data(n: usize) -> Vec<f64> {
    use std::sync::atomic::{AtomicU64, Ordering};
    static CALL: AtomicU64 = AtomicU64::new(0);
    // xorshift64* is stuck at the zero state; mixing the counter keeps it off zero.
    let mut rng = 0x9E37_79B9_7F4A_7C15_u64 ^ CALL.fetch_add(1, Ordering::Relaxed);
    if rng == 0 {
        rng = 1;
    }
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        rng ^= rng >> 12;
        rng ^= rng << 25;
        rng ^= rng >> 27;
        let u = rng.wrapping_mul(0x2545_F491_4F6C_DD1D);
        // The sample is 64 bits: normalise by u64::MAX, not u32::MAX (which would blow the
        // range up to ~1e19).
        out.push(u as f64 / u64::MAX as f64 * 2.0 - 1.0);
    }
    out
}

fn matrix16() -> [f64; 16] {
    [
        0.5, -0.25, 0.125, 2.0, //
        0.0, 1.0, 0.0, -1.0, //
        -0.5, 0.25, 1.0, 0.5, //
        0.0, 0.0, 0.0, 1.0, //
    ]
}

/// One CPU group per kernel: sweep [`SIZES`], reusing the output buffer.
fn cpu_groups(c: &mut Criterion) {
    let m = matrix16();

    let mut g = c.benchmark_group("transform_points");
    for &n in SIZES {
        let src = data(3 * n);
        let mut dst = vec![0.0; 3 * n];
        g.bench_with_input(BenchmarkId::from_parameter(n), &src, |bencher, src| {
            bencher
                .iter(|| cpu::transform_points(black_box(&m), black_box(src), black_box(&mut dst)))
        });
    }
    g.finish();

    let mut g = c.benchmark_group("transform_points_multi");
    for n in SIZES.iter().copied().take_while(|&n| n <= MULTI_SIZE_MAX) {
        let mats = data(16 * n);
        let src = data(3 * n);
        let mut dst = vec![0.0; 3 * n];
        g.bench_with_input(
            BenchmarkId::from_parameter(n),
            &(mats, src),
            |bencher, (mats, src)| {
                bencher.iter(|| {
                    cpu::transform_points_multi(
                        black_box(mats),
                        black_box(src),
                        black_box(&mut dst),
                    )
                })
            },
        );
    }
    g.finish();

    let mut g = c.benchmark_group("transform_vectors");
    for &n in SIZES {
        let src = data(3 * n);
        let mut dst = vec![0.0; 3 * n];
        g.bench_with_input(BenchmarkId::from_parameter(n), &src, |bencher, src| {
            bencher
                .iter(|| cpu::transform_vectors(black_box(&m), black_box(src), black_box(&mut dst)))
        });
    }
    g.finish();

    let mut g = c.benchmark_group("transform_vectors_multi");
    for n in SIZES.iter().copied().take_while(|&n| n <= MULTI_SIZE_MAX) {
        let mats = data(16 * n);
        let src = data(3 * n);
        let mut dst = vec![0.0; 3 * n];
        g.bench_with_input(
            BenchmarkId::from_parameter(n),
            &(mats, src),
            |bencher, (mats, src)| {
                bencher.iter(|| {
                    cpu::transform_vectors_multi(
                        black_box(mats),
                        black_box(src),
                        black_box(&mut dst),
                    )
                })
            },
        );
    }
    g.finish();

    for name in ["dot", "cross", "normalize", "lengths", "pair_distances"] {
        let mut g = c.benchmark_group(name);
        for &n in SIZES {
            let (a, b) = (data(3 * n), data(3 * n));
            let scalar_out = name == "dot" || name == "lengths" || name == "pair_distances";
            let mut dst = vec![0.0; if scalar_out { n } else { 3 * n }];
            g.bench_with_input(
                BenchmarkId::from_parameter(n),
                &(a, b),
                |bencher, (a, b)| {
                    bencher.iter(|| match name {
                        "dot" => cpu::dot(black_box(a), black_box(b), black_box(&mut dst)),
                        "cross" => cpu::cross(black_box(a), black_box(b), black_box(&mut dst)),
                        "normalize" => cpu::normalize(black_box(a), black_box(&mut dst)),
                        "lengths" => cpu::lengths(black_box(a), black_box(&mut dst)),
                        _ => cpu::pair_distances(black_box(a), black_box(b), black_box(&mut dst)),
                    })
                },
            );
        }
        g.finish();
    }

    for (name, cells) in [("matmul3", 9usize), ("matmul4", 16)] {
        let mut g = c.benchmark_group(name);
        for &n in SIZES {
            let (a, b) = (data(cells * n), data(cells * n));
            let mut dst = vec![0.0; cells * n];
            g.bench_with_input(
                BenchmarkId::from_parameter(n),
                &(a, b),
                |bencher, (a, b)| {
                    bencher.iter(|| match cells {
                        9 => cpu::matmul3(black_box(a), black_box(b), black_box(&mut dst)),
                        _ => cpu::matmul4(black_box(a), black_box(b), black_box(&mut dst)),
                    })
                },
            );
        }
        g.finish();
    }

    for (name, cells) in [("determinant3", 9usize), ("determinant4", 16)] {
        let mut g = c.benchmark_group(name);
        for &n in SIZES {
            let mats = data(cells * n);
            let mut dst = vec![0.0; n];
            g.bench_with_input(BenchmarkId::from_parameter(n), &mats, |bencher, mats| {
                bencher.iter(|| match cells {
                    9 => cpu::determinant3(black_box(mats), black_box(&mut dst)),
                    _ => cpu::determinant4(black_box(mats), black_box(&mut dst)),
                })
            });
        }
        g.finish();
    }

    for (name, cells) in [("inverse3", 9usize), ("inverse4", 16)] {
        let mut g = c.benchmark_group(name);
        for &n in SIZES {
            let mats = data(cells * n);
            let mut dst = vec![0.0; cells * n];
            g.bench_with_input(BenchmarkId::from_parameter(n), &mats, |bencher, mats| {
                bencher.iter(|| match cells {
                    9 => {
                        black_box(cpu::inverse3(black_box(mats), black_box(&mut dst)));
                    }
                    _ => {
                        black_box(cpu::inverse4(black_box(mats), black_box(&mut dst)));
                    }
                })
            });
        }
        g.finish();
    }

    let mut g = c.benchmark_group("gemm");
    for &(m, n, k) in GEMM_SHAPES {
        let (a, b) = (data(m * k), data(k * n));
        let mut dst = vec![0.0; m * n];
        g.bench_with_input(
            BenchmarkId::new(format!("{m}x{n}x{k}"), 0),
            &(a, b),
            |bencher, (a, b)| {
                bencher.iter(|| cpu::gemm(black_box(a), black_box(b), black_box(&mut dst), m, n, k))
            },
        );
    }
    g.finish();

    let mut g = c.benchmark_group("min_distance");
    for &n in SIZES {
        let (a, b) = (data(3 * n), data(3 * n));
        g.bench_with_input(
            BenchmarkId::from_parameter(n),
            &(a, b),
            |bencher, (a, b)| {
                bencher.iter(|| {
                    black_box(cpu::min_distance(black_box(a), black_box(b)).unwrap());
                })
            },
        );
    }
    g.finish();
}

/// Select one GPU device of `backend` for a whole bench group (the client is reused across
/// iterations; the [`Compute`] facade would re-open the device per call).
#[cfg(any(feature = "cuda", feature = "wgpu"))]
fn gpu_client(backend: Backend) -> Option<Selected> {
    let target = match backend {
        Backend::Cuda => Target::Cuda,
        Backend::Wgpu => Target::Wgpu,
        Backend::Cpu => return None,
    };
    cw_compute::select(target).ok()
}

/// GPU groups mirroring part of the CPU sweep, gated on the backend feature and device presence.
#[cfg(any(feature = "cuda", feature = "wgpu"))]
fn gpu_groups(c: &mut Criterion, backend: Backend) {
    let Some(selected) = gpu_client(backend) else {
        eprintln!("bench: no f64-capable {backend} device; skipping {backend} groups");
        return;
    };
    let Selected {
        client: Some(client),
        ..
    } = selected
    else {
        return;
    };
    let m = matrix16();

    let mut g = c.benchmark_group(format!("gpu/transform_points/{backend}"));
    for &n in SIZES {
        let src = data(3 * n);
        let mut dst = vec![0.0; 3 * n];
        g.bench_with_input(BenchmarkId::from_parameter(n), &src, |bencher, src| {
            bencher.iter(|| {
                gpu::transform_points(&client, black_box(&m), black_box(src), black_box(&mut dst))
                    .unwrap()
            })
        });
    }
    g.finish();

    let mut g = c.benchmark_group(format!("gpu/dot/{backend}"));
    for &n in SIZES {
        let (a, b) = (data(3 * n), data(3 * n));
        let mut dst = vec![0.0; n];
        g.bench_with_input(
            BenchmarkId::from_parameter(n),
            &(a, b),
            |bencher, (a, b)| {
                bencher.iter(|| {
                    gpu::dot(&client, black_box(a), black_box(b), black_box(&mut dst)).unwrap()
                })
            },
        );
    }
    g.finish();

    let mut g = c.benchmark_group(format!("gpu/matmul4/{backend}"));
    for &n in SIZES {
        let (a, b) = (data(16 * n), data(16 * n));
        let mut dst = vec![0.0; 16 * n];
        g.bench_with_input(
            BenchmarkId::from_parameter(n),
            &(a, b),
            |bencher, (a, b)| {
                bencher.iter(|| {
                    gpu::matmul4(&client, black_box(a), black_box(b), black_box(&mut dst)).unwrap()
                })
            },
        );
    }
    g.finish();

    let mut g = c.benchmark_group(format!("gpu/gemm/{backend}"));
    for &(m, n, k) in GEMM_SHAPES {
        let (a, b) = (data(m * k), data(k * n));
        let mut dst = vec![0.0; m * n];
        g.bench_with_input(
            BenchmarkId::new(format!("{m}x{n}x{k}"), 0),
            &(a, b),
            |bencher, (a, b)| {
                bencher.iter(|| {
                    gpu::gemm(
                        &client,
                        black_box(a),
                        black_box(b),
                        black_box(&mut dst),
                        m,
                        n,
                        k,
                    )
                    .unwrap()
                })
            },
        );
    }
    g.finish();

    let mut g = c.benchmark_group(format!("gpu/inverse4/{backend}"));
    for &n in SIZES {
        let mats = data(16 * n);
        let mut dst = vec![0.0; 16 * n];
        g.bench_with_input(BenchmarkId::from_parameter(n), &mats, |bencher, mats| {
            bencher.iter(|| {
                black_box(gpu::inverse4(&client, black_box(mats), black_box(&mut dst)).unwrap());
            })
        });
    }
    g.finish();

    let mut g = c.benchmark_group(format!("gpu/min_distance/{backend}"));
    for &n in SIZES {
        let (a, b) = (data(3 * n), data(3 * n));
        g.bench_with_input(
            BenchmarkId::from_parameter(n),
            &(a, b),
            |bencher, (a, b)| {
                bencher.iter(|| {
                    black_box(gpu::min_distance(&client, black_box(a), black_box(b)).unwrap());
                })
            },
        );
    }
    g.finish();
}

/// Dispatch the GPU groups per compiled backend feature.
#[cfg(any(feature = "cuda", feature = "wgpu"))]
fn gpu_all(c: &mut Criterion) {
    #[cfg(feature = "cuda")]
    gpu_groups(c, Backend::Cuda);
    #[cfg(feature = "wgpu")]
    gpu_groups(c, Backend::Wgpu);
}

/// No GPU features compiled: nothing to run.
#[cfg(not(any(feature = "cuda", feature = "wgpu")))]
fn gpu_all(_c: &mut Criterion) {}

criterion_group! {
    name = benches;
    config = Criterion::default().sample_size(20);
    targets = cpu_groups, gpu_all
}

criterion_main!(benches);
