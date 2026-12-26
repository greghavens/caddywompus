//! Batch linear algebra and vector kernels on the best available backend.
//!
//! # Layout
//!
//! - [`cpu`]: the reference implementation (rayon + autovectorized loops). Every other backend
//!   must mirror it; its transforms, products and vector kernels match `cw-math` cell for cell.
//! - [`gpu`]: CubeCL kernels (CUDA and wgpu/Vulkan) mirroring [`cpu`], behind the `cuda` and
//!   `wgpu` cargo features. Their results are bit-identical to [`cpu`] — values, inverses,
//!   knot spans, basis rows and the chosen `min_distance` pair — so the backend never
//!   changes an answer.
//! - [`backend`]: device probing ([`probe`]) and selection ([`select`], [`Target`],
//!   [`DeviceInfo`]), with the `CW_COMPUTE_BACKEND` environment override.
//! - [`Compute`]: the routing facade. Each method takes a [`Target`], picks the backend and
//!   runs the kernel.
//!
//! # Conventions
//!
//! Points and vectors are packed `[x, y, z]` triples (`3n` f64s for `n` of them); 4×4 matrices
//! are row-major (`m[row * 4 + col]`), column-vector convention, translation in the last
//! column; 3×3 matrices are 2D homogeneous, row-major. A point transform multiplies by the
//! reciprocal of the homogeneous coordinate `w`; a vector transform uses the linear part only.
//! Inversion never fails and matches `cw-math` cell for cell (3×3 cofactor inverse; 4×4 affine
//! closed form or Gauss-Jordan elimination): a singular matrix gives infinite or NaN cells.
//!
//! # Quick start
//!
//! ```
//! use cw_compute::{Compute, Target};
//!
//! # fn main() -> Result<(), cw_compute::ComputeError> {
//! let m = [1.0, 0.0, 0.0, 2.0, 0.0, 1.0, 0.0, 3.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
//! let src = vec![1.0, 2.0, 3.0];
//! let mut dst = vec![0.0; 3];
//! Compute::transform_points(Target::Cpu, &m, &src, &mut dst)?;
//! assert_eq!(dst, [3.0, 5.0, 3.0]);
//! # Ok(())
//! # }
//! ```
//!
//! # Kernels
//!
//! Every batch kernel processes `n` items per launch from flat f64 slices:
//! point/vector transforms by one matrix or one matrix per item (`transform_points`,
//! `transform_points_multi`, `transform_vectors`, `transform_vectors_multi`), `dot`, `cross`,
//! `normalize` (scales by `1/len` only when `len > 1e-12`, shorter vectors pass through),
//! `lengths`, `matmul3`/`matmul4`, one `gemm` (`m×k` times `k×n`), `determinant3`/
//! `determinant4` (upper-left block determinants, as `cw-math`), `inverse3`/`inverse4` (never
//! failing; singular matrices give non-finite cells), `pair_distances`, `min_distance`, and
//! the NURBS basis kernels (`find_spans`, `basis_derivatives`).
//!
//! # Cargo features
//!
//! - *(default)*: the CPU reference only.
//! - `cuda`: the CUDA backend through CubeCL (driver and NVRTC loaded at run time).
//! - `wgpu`: the Vulkan backend through CubeCL's wgpu runtime with the SPIR-V compiler.
//!
//! GPU features are purely additive; the CPU reference is always available. Building `cuda`
//! needs a C++17 compiler (set `CXX`), an order-insensitive linker (`lld` or `mold`, set through
//! `CARGO_TARGET_X86_64_UNKNOWN_LINUX_GNU_LINKER`, because GNU `ld` can fail on the circular
//! library dependencies CubeCL emits) and an unversioned `libstdc++.so` reachable through
//! `LIBRARY_PATH`. The first launch of each CUDA kernel includes its JIT compilation; later
//! runs use the CubeCL kernel cache.
//!
//! # Device probing and selection
//!
//! [`probe`] returns one [`DeviceInfo`] per device; the CPU is always present. Software
//! rasterizers are excluded, and a device that panics while being queried is reported with
//! `f64: false` instead of aborting the probe. [`select`] never picks a device without f64
//! support. [`ComputeError::BackendNotCompiled`] means the requested GPU feature is not built
//! in; [`ComputeError::NoDevice`] means it is built but no f64-capable device was found.
//!
//! # Release check
//!
//! [`record`] keeps, on request, the backend each completed batch ran on; [`release`] runs
//! the eligible batches on the CPU reference and on the automatically selected backend and
//! fails the accelerated case when a batch did not run on the machine's accelerator (or the
//! machine has none). `cargo run -p cw-compute --example release_check` prints the report.
//!
//! # Environment
//!
//! - `CW_COMPUTE_BACKEND` (`cpu` | `cuda` | `wgpu`, trimmed, case-insensitive): force the
//!   backend for [`Target::Auto`]. Any other value is [`ComputeError::InvalidInput`], never a
//!   silent fallback.
//! - `CW_COMPUTE_DEVICE_INDEX`: which device (within the chosen backend) to open; the default
//!   is the first f64-capable one.
//! - `CW_CUDA_LIB_DIR` (with the `cuda` feature): a directory of CUDA driver libraries
//!   (`libcuda*`, `libnvrtc*`, `libcudart*`) to `dlopen` with `RTLD_GLOBAL` before CubeCL
//!   loads the driver itself, for driver libraries outside the default linker search path.
//!   Preloading is best-effort: a missing library surfaces at kernel launch. Extending
//!   `LD_LIBRARY_PATH` works as well.
//!
//! All kernels are f64. A device without f64 support is rejected by selection.
//!
//! # Tests and benchmarks
//!
//! The CPU semantics, backend selection and NURBS basis parity tests always run; the GPU
//! equality tests are compiled with `cuda`/`wgpu` and skip with a notice when no f64-capable
//! device is present. `benches/kernels.rs` sweeps batch sizes from 1e2 to 1e7 on the CPU
//! reference and on every compiled GPU backend with a device.

pub mod backend;
pub mod cpu;
mod error;
#[cfg(any(feature = "cuda", feature = "wgpu"))]
pub mod gpu;
pub mod record;
pub mod release;

pub use backend::{Backend, DeviceInfo, Selected, Target};
pub use cpu::MinPair;
pub use error::ComputeError;

/// Re-export of the device probe so callers do not need the module path.
pub fn probe() -> Vec<DeviceInfo> {
    backend::probe()
}

/// Re-export of the device selection so callers do not need the module path.
pub fn select(target: Target) -> Result<Selected, ComputeError> {
    backend::select(target)
}

/// The routing facade: one entry point per kernel, choosing the backend from a [`Target`].
///
/// The CPU reference validates input shapes and panics on a mismatch (see each `cpu` function);
/// GPU backends additionally report device failures as [`ComputeError`].
#[derive(Clone, Copy, Debug, Default)]
pub struct Compute;

impl Compute {
    /// Name of the environment variable that picks the device index within a backend.
    pub const DEVICE_INDEX_ENV: &str = "CW_COMPUTE_DEVICE_INDEX";

    /// Transform `src` points by one 4×4 matrix into `dst`.
    pub fn transform_points(
        target: Target,
        m: &[f64; 16],
        src: &[f64],
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::transform_points(m, src, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::transform_points(&client, m, src, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("transform_points", selected.backend, result)
    }

    /// Transform each point of `src` by its own matrix (`16n` cells) into `dst`.
    pub fn transform_points_multi(
        target: Target,
        mats: &[f64],
        src: &[f64],
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::transform_points_multi(mats, src, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::transform_points_multi(&client, mats, src, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("transform_points_multi", selected.backend, result)
    }

    /// Transform `src` vectors by one 4×4 matrix (linear part only) into `dst`.
    pub fn transform_vectors(
        target: Target,
        m: &[f64; 16],
        src: &[f64],
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::transform_vectors(m, src, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::transform_vectors(&client, m, src, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("transform_vectors", selected.backend, result)
    }

    /// Transform each vector of `src` by its own matrix (`16n` cells), linear part only.
    pub fn transform_vectors_multi(
        target: Target,
        mats: &[f64],
        src: &[f64],
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::transform_vectors_multi(mats, src, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::transform_vectors_multi(&client, mats, src, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("transform_vectors_multi", selected.backend, result)
    }

    /// Dot product of `n` pairs of 3D vectors into `n` scalars.
    pub fn dot(target: Target, a: &[f64], b: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::dot(a, b, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::dot(&client, a, b, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("dot", selected.backend, result)
    }

    /// Cross product of `n` pairs of 3D vectors into `3n` cells.
    pub fn cross(
        target: Target,
        a: &[f64],
        b: &[f64],
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::cross(a, b, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::cross(&client, a, b, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("cross", selected.backend, result)
    }

    /// Normalize `src` vectors into `dst` (zero-length vectors pass through unchanged).
    pub fn normalize(target: Target, src: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::normalize(src, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::normalize(&client, src, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("normalize", selected.backend, result)
    }

    /// Euclidean length of `n` 3D vectors into `n` scalars.
    pub fn lengths(target: Target, src: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::lengths(src, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::lengths(&client, src, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("lengths", selected.backend, result)
    }

    /// Batch 3×3 matrix multiply into `dst`.
    pub fn matmul3(
        target: Target,
        a: &[f64],
        b: &[f64],
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::matmul3(a, b, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::matmul3(&client, a, b, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("matmul3", selected.backend, result)
    }

    /// Batch 4×4 matrix multiply into `dst`.
    pub fn matmul4(
        target: Target,
        a: &[f64],
        b: &[f64],
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::matmul4(a, b, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::matmul4(&client, a, b, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("matmul4", selected.backend, result)
    }

    /// General matrix multiply `C = A · B` (row-major, `A` is `m × k`, `B` is `k × n`).
    pub fn gemm(
        target: Target,
        a: &[f64],
        b: &[f64],
        dst: &mut [f64],
        m: usize,
        n: usize,
        k: usize,
    ) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::gemm(a, b, dst, m, n, k);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::gemm(&client, a, b, dst, m, n, k)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("gemm", selected.backend, result)
    }

    /// Determinant of `n` 3×3 matrices into `n` scalars: the upper-left 2×2 block, as
    /// `cw-math`'s `Matrix3::determinant` (see [`cpu::determinant3`]).
    pub fn determinant3(target: Target, mats: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::determinant3(mats, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::determinant3(&client, mats, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("determinant3", selected.backend, result)
    }

    /// Determinant of `n` 4×4 matrices into `n` scalars: the upper-left 3×3 block, as
    /// `cw-math`'s `Matrix4::determinant` (see [`cpu::determinant4`]).
    pub fn determinant4(target: Target, mats: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::determinant4(mats, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::determinant4(&client, mats, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("determinant4", selected.backend, result)
    }

    /// Inverse of `n` 3×3 matrices into `dst`, as `cw-math` inverts them (see
    /// [`cpu::inverse3`]). It never fails: a singular matrix gives infinite or
    /// NaN cells.
    pub fn inverse3(target: Target, mats: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::inverse3(mats, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::inverse3(&client, mats, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("inverse3", selected.backend, result)
    }

    /// Inverse of `n` 4×4 matrices into `dst`, as `cw-math` inverts them (see
    /// [`cpu::inverse4`]). It never fails: a singular matrix gives infinite or
    /// NaN cells.
    pub fn inverse4(target: Target, mats: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::inverse4(mats, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::inverse4(&client, mats, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("inverse4", selected.backend, result)
    }

    /// Euclidean distance of `n` pairs of 3D points into `n` scalars.
    pub fn pair_distances(
        target: Target,
        a: &[f64],
        b: &[f64],
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => {
                cpu::pair_distances(a, b, dst);
                Ok(())
            }
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::pair_distances(&client, a, b, dst)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("pair_distances", selected.backend, result)
    }

    /// Minimum Euclidean distance over pairs of 3D points, with the index of the winning pair
    /// (smallest index wins ties).
    pub fn min_distance(target: Target, a: &[f64], b: &[f64]) -> Result<MinPair, ComputeError> {
        let selected = backend::select(target)?;
        let result = match selected.backend {
            Backend::Cpu => cpu::min_distance(a, b),
            _ => {
                #[cfg(any(feature = "cuda", feature = "wgpu"))]
                {
                    let client = client_of(&selected)?;
                    gpu::min_distance(&client, a, b)
                }
                #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
                {
                    let _ = selected;
                    unreachable!("GPU backends are not compiled in")
                }
            }
        };
        record::batch("min_distance", selected.backend, result)
    }

    /// Batch NURBS knot-span lookup. `dst[i]` is the knot span of `params[i]` as an f64 (spans
    /// are small integers, exactly representable); `n` is the control-point count.
    ///
    /// # Errors
    /// [`ComputeError::InvalidInput`] when `dst` is not as long as `params`, `n <= degree`, or
    /// `knots` does not cover `n + degree + 1` entries (checked arithmetic; the kernels read
    /// `knots[degree..=n]`).
    pub fn find_spans(
        target: Target,
        degree: usize,
        knots: &[f64],
        n: usize,
        params: &[f64],
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        validate_find_spans(degree, knots, n, params, dst)?;
        let selected = backend::select(target)?;
        dispatch_find_spans(&selected, degree, knots, n, params, dst)
    }

    /// Batch NURBS knot-span lookup on an already selected backend: one
    /// [`select`](crate::select) per batch instead of one per kernel call (with GPU
    /// auto-selection every selection probes the devices again).
    ///
    /// # Errors
    /// As [`find_spans`](Self::find_spans).
    pub fn find_spans_selected(
        selected: &Selected,
        degree: usize,
        knots: &[f64],
        n: usize,
        params: &[f64],
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        validate_find_spans(degree, knots, n, params, dst)?;
        dispatch_find_spans(selected, degree, knots, n, params, dst)
    }

    /// Batch NURBS basis functions and derivatives. `spans[i]` is the knot span of
    /// `params[i]` (as produced by [`find_spans`](Self::find_spans)); element `i` writes
    /// `(order + 1) * (degree + 1)` cells to `dst`, with
    /// `dst[i * row + k * (degree + 1) + j]` the `k`-th derivative of basis function
    /// `N[span - degree + j]` at `params[i]` (`row = (order + 1) * (degree + 1)`). Derivative
    /// orders above `degree` are zero.
    ///
    /// # Errors
    /// [`ComputeError::InvalidInput`] when `spans` and `params` differ in length, `degree` is
    /// above [`cpu::MAX_BASIS_DEGREE`], `dst` is not `params.len() * (order + 1) * (degree + 1)`
    /// long (checked arithmetic), or a span is not a finite integer whose knot window
    /// `[span + 1 - degree, span + degree]` fits inside `knots`.
    pub fn basis_derivatives(
        target: Target,
        degree: usize,
        knots: &[f64],
        spans: &[f64],
        params: &[f64],
        order: usize,
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        validate_basis_derivatives(degree, knots, spans, params, order, dst)?;
        let selected = backend::select(target)?;
        dispatch_basis_derivatives(&selected, degree, knots, spans, params, order, dst)
    }

    /// Batch NURBS basis functions and derivatives on an already selected backend: one
    /// [`select`](crate::select) per batch instead of one per kernel call (with GPU
    /// auto-selection every selection probes the devices again).
    ///
    /// # Errors
    /// As [`basis_derivatives`](Self::basis_derivatives).
    pub fn basis_derivatives_selected(
        selected: &Selected,
        degree: usize,
        knots: &[f64],
        spans: &[f64],
        params: &[f64],
        order: usize,
        dst: &mut [f64],
    ) -> Result<(), ComputeError> {
        validate_basis_derivatives(degree, knots, spans, params, order, dst)?;
        dispatch_basis_derivatives(selected, degree, knots, spans, params, order, dst)
    }
}

// Validate before dispatch: the GPU paths index knots unchecked, so a malformed knot count,
// batch shape or span window must never reach a kernel. Shared by the `Target` and `Selected`
// entry points.
fn validate_find_spans(
    degree: usize,
    knots: &[f64],
    n: usize,
    params: &[f64],
    dst: &[f64],
) -> Result<(), ComputeError> {
    if dst.len() != params.len() {
        return Err(ComputeError::InvalidInput(
            "find_spans: dst must hold one span per parameter",
        ));
    }
    let knot_count = n.checked_add(degree).ok_or(ComputeError::InvalidInput(
        "find_spans: knot index arithmetic overflowed",
    ))?;
    if n <= degree || knots.len() <= knot_count {
        return Err(ComputeError::InvalidInput(
            "find_spans: knot vector must hold n + degree + 1 knots",
        ));
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn validate_basis_derivatives(
    degree: usize,
    knots: &[f64],
    spans: &[f64],
    params: &[f64],
    order: usize,
    dst: &[f64],
) -> Result<(), ComputeError> {
    if spans.len() != params.len() {
        return Err(ComputeError::InvalidInput(
            "basis_derivatives: spans and params lengths differ",
        ));
    }
    if degree > cpu::MAX_BASIS_DEGREE {
        return Err(ComputeError::InvalidInput(
            "basis_derivatives: degree above the supported maximum",
        ));
    }
    let row = (order + 1)
        .checked_mul(degree + 1)
        .ok_or(ComputeError::InvalidInput(
            "basis_derivatives: row size arithmetic overflowed",
        ))?;
    let expected = params
        .len()
        .checked_mul(row)
        .ok_or(ComputeError::InvalidInput(
            "basis_derivatives: dst size arithmetic overflowed",
        ))?;
    if dst.len() != expected {
        return Err(ComputeError::InvalidInput(
            "basis_derivatives: dst must hold (order + 1) * (degree + 1) cells per element",
        ));
    }
    for &s in spans {
        if !s.is_finite() || s.fract() != 0.0 {
            return Err(ComputeError::InvalidInput(
                "basis_derivatives: spans must be finite integers",
            ));
        }
        // A finite span at or above `2^64` saturates to `usize::MAX` here and fails the
        // window check below. `span >= degree` matches the range [`Compute::find_spans`]
        // produces; the kernel's lowest knot read is `knots[span + 1 - degree]`.
        let span = s as usize;
        if span < degree
            || span
                .checked_add(degree + 1)
                .is_none_or(|end| end > knots.len())
        {
            return Err(ComputeError::InvalidInput(
                "basis_derivatives: span window outside the knot vector",
            ));
        }
    }
    Ok(())
}

fn dispatch_find_spans(
    selected: &Selected,
    degree: usize,
    knots: &[f64],
    n: usize,
    params: &[f64],
    dst: &mut [f64],
) -> Result<(), ComputeError> {
    let result = match selected.backend {
        Backend::Cpu => {
            cpu::find_spans(degree, knots, n, params, dst);
            Ok(())
        }
        _ => {
            #[cfg(any(feature = "cuda", feature = "wgpu"))]
            {
                let client = client_of(selected)?;
                gpu::find_spans(&client, degree, knots, n, params, dst)
            }
            #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
            {
                let _ = selected;
                unreachable!("GPU backends are not compiled in")
            }
        }
    };
    record::batch("find_spans", selected.backend, result)
}

#[allow(clippy::too_many_arguments)]
fn dispatch_basis_derivatives(
    selected: &Selected,
    degree: usize,
    knots: &[f64],
    spans: &[f64],
    params: &[f64],
    order: usize,
    dst: &mut [f64],
) -> Result<(), ComputeError> {
    let result = match selected.backend {
        Backend::Cpu => {
            cpu::basis_derivatives(degree, knots, spans, params, order, dst);
            Ok(())
        }
        _ => {
            #[cfg(any(feature = "cuda", feature = "wgpu"))]
            {
                let client = client_of(selected)?;
                gpu::basis_derivatives(&client, degree, knots, spans, params, order, dst)
            }
            #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
            {
                let _ = selected;
                unreachable!("GPU backends are not compiled in")
            }
        }
    };
    record::batch("basis_derivatives", selected.backend, result)
}

/// The client a GPU selection carries, or an error when it does not (which cannot happen for a
/// GPU backend).
#[cfg(any(feature = "cuda", feature = "wgpu"))]
fn client_of(selected: &Selected) -> Result<cubecl::client::Client, ComputeError> {
    selected.client.clone().ok_or(ComputeError::Device(
        "selection carries no client".to_owned(),
    ))
}

/// GPU smoke test: runs one f64 kernel on every CUDA and Vulkan device found, printing the
/// device name and f64 support. Requires the `cuda` and/or `wgpu` features.
#[cfg(any(feature = "cuda", feature = "wgpu"))]
#[allow(missing_docs, clippy::missing_panics_doc)]
pub mod proto {
    use cubecl::prelude::*;

    #[cube(launch_unchecked)]
    pub fn xform(m: &[f64], p: &[f64], out: &mut [f64], n: usize) {
        let i = ABSOLUTE_POS;
        if i < n {
            let x = p[3 * i];
            let y = p[3 * i + 1];
            let z = p[3 * i + 2];
            out[3 * i] = m[0] * x + m[1] * y + m[2] * z + m[3];
            out[3 * i + 1] = m[4] * x + m[5] * y + m[6] * z + m[7];
            out[3 * i + 2] = (m[8] * x + m[9] * y + m[10] * z + m[11]).sqrt();
        }
    }

    pub fn run(device: &cubecl::Device) -> Vec<f64> {
        let client = device.client();
        println!(
            "{} f64={:?}",
            client.name(),
            client
                .properties()
                .supports_type(cubecl::ir::ElemType::Float(cubecl::ir::FloatKind::F64))
        );
        let m: Vec<f64> = (0..16).map(|v| v as f64).collect();
        let n = 1000usize;
        let p: Vec<f64> = (0..3 * n).map(|v| v as f64 * 0.5).collect();
        let mh = client.create_from_slice(f64::as_bytes(&m));
        let ph = client.create_from_slice(f64::as_bytes(&p));
        let oh = client.empty(3 * n * 8);
        unsafe {
            xform::launch_unchecked(
                &client,
                CubeCount::Static(n.div_ceil(256) as u32, 1, 1),
                CubeDim::new_1d(256),
                BufferArg::from_raw_parts(mh, 16),
                BufferArg::from_raw_parts(ph, 3 * n),
                BufferArg::from_raw_parts(oh.clone(), 3 * n),
                n,
            )
        };
        let b = client.read_one(oh).unwrap();
        f64::from_bytes(&b).to_vec()
    }
}
