# cw-compute

Batch linear algebra and vector kernels for Fusion-style workloads, built on the f64 semantics of
[`cw-math`](../cw-math) (single-matrix reference), executed on the best available backend —
rayon-parallel CPU, CUDA, or Vulkan through [CubeCL](https://github.com/triumphtech/cubecl).

The CPU implementation in [`cpu`](src/cpu.rs) is the reference: its transforms, products and
vector kernels match `cw-math` operation-for-operation (row-major `[f64; 16]` matrices, points
multiplied by `1 / w`), and its determinant and inverse kernels are full determinants and
cofactor inverses that report singular matrices (`|det| <= 1e-12`), so GPU results are validated
against it.

## Quick start

```rust
use cw_compute::{Compute, Target};

let m = [1.0, 0.0, 0.0, 2.0, 0.0, 1.0, 0.0, 3.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
let src = vec![1.0, 2.0, 3.0];
let mut dst = vec![0.0; 3];
Compute::transform_points(Target::Auto, &m, &src, &mut dst)?;
```

Each `Compute::*` method takes a [`Target`](src/backend.rs) (`Auto`, `Cpu`, `Cuda`, `Wgpu`) and
routes to the CPU reference or the matching GPU backend. `Target::Auto` probes devices at
selection time (see [`probe`](src/backend.rs) / [`select`](src/backend.rs)).

## Features

| Feature | Effect |
|---|---|
| *(default)* | CPU reference only (rayon + autovectorized loops) |
| `cuda` | CUDA backend via CubeCL |
| `wgpu` | Vulkan backend via CubeCL (works with RADV/RADV-GLK drivers) |

`cuda` and `wgpu` pull in CubeCL and compile the kernels in [`gpu`](src/gpu.rs). The CPU
reference is always available; GPU features are purely additive.

## Build requirements (GPU features)

The CubeCL CUDA backend links against a C++ standard library; on this platform the build needs:

1. **A C++17 compiler** for the C++ parts of the CUDA runtime stack (the `cuda` feature). Set
   `CXX` to it, e.g. a conda or system `g++`.
2. **An order-insensitive linker** (`lld` or `mold`) via
   `CARGO_TARGET_X86_64_UNKNOWN_LINUX_GNU_LINKER` — the default GNU `ld` can fail on the
   circular library dependencies CubeCL emits. A wrapper script (`cc -fuse-ld=lld ...`) works.
3. **A `libstdc++.so` dev symlink** if your toolchain ships only the versioned soname: put a
   `libstdc++.so` symlink in a directory listed in `LIBRARY_PATH`.

With these set, `cargo build -p cw-compute --features cuda,wgpu` produces both GPU backends.
The first CUDA kernel launch includes JIT compilation (roughly 150–250 ms per kernel on the
first run; subsequent runs use the CubeCL kernel cache).

## Device probing and selection

- [`probe`](src/backend.rs) returns one [`DeviceInfo`](src/backend.rs) per device (name,
  backend, `f64` support, baseline rate). CPU is always present. Runtime panics while querying a
  device (e.g. a driver that refuses to answer) are caught and reported as a device with
  `f64: false`, so a broken device never aborts probing.
- [`select(Target)`](src/backend.rs) resolves a target to a concrete device, honouring
  `CW_COMPUTE_BACKEND` (below) for `Target::Auto`.
- All kernels require **f64 support** on the device; a device that reports `f64: false` is
  never selected (software rasterizers like llvmpipe are filtered out of probing).

## Environment variables

| Variable | Values | Effect |
|---|---|---|
| `CW_COMPUTE_BACKEND` | `cpu`, `cuda`, `wgpu` (case-insensitive, trimmed) | Overrides `Target::Auto` with this backend. Unknown values are an error (`InvalidInput`), not a silent fallback. |
| `CW_COMPUTE_DEVICE_INDEX` | integer | Selects the device with this index within the backend (default: the first f64-capable one). |
| `CW_CUDA_LIB_DIR` | directory | Directory dlopened with `RTLD_GLOBAL` for `libcuda*`, `libnvrtc*`, `libcudart*` before CUDA work (see below). |

### `CW_CUDA_LIB_DIR` and `LD_LIBRARY_PATH`

If `libcuda.so` (the driver's userspace library) or the NVRTC runtime is not on the default
loader path, point `CW_CUDA_LIB_DIR` at the directory containing them:
[`preload_cuda_libs`](src/gpu.rs) `dlopen`s them with `RTLD_GLOBAL` so CubeCL's CUDA backend can
resolve the symbols. Alternatively (or additionally) export `LD_LIBRARY_PATH` before running:

```sh
export LD_LIBRARY_PATH=/path/to/cuda/lib64:$LD_LIBRARY_PATH
```

Preloading is best-effort: if a library is missing the error surfaces at kernel launch, not at
build or probe time.

## Kernels

All kernels take flat row-major f64 slices; points/vectors are `[x, y, z]` triples, matrices are
row-major with `m[row * 4 + col]`. The batch kernels below process `n` items per launch:

| Kernel | Inputs | Output |
|---|---|---|
| `transform_points` | 4×4 matrix, n points | transformed points (multiplied by `1 / w`) |
| `transform_points_multi` | n 4×4 matrices, n points | point `i` transformed by matrix `i` |
| `transform_vectors` | 4×4 matrix, n vectors | vectors transformed by the linear 3×3 part |
| `transform_vectors_multi` | n 4×4 matrices, n vectors | same, per-vector matrix |
| `dot` | n vector pairs | n dot products |
| `cross` | n vector pairs | n cross products |
| `normalize` | n vectors | unit vectors (zero/near-zero vectors pass through) |
| `lengths` | n vectors | n lengths |
| `matmul3` / `matmul4` | n 3×3 / 4×4 matrix pairs | n products |
| `gemm` | `m×k` and `k×n` matrices | one product |
| `determinant3` / `determinant4` | n 3×3 / 4×4 matrices | n determinants |
| `inverse3` / `inverse4` | n matrices | inverses + sorted singular indices |
| `pair_distances` | n point pairs | n distances |
| `min_distance` | n point pairs | `(distance, index)` of the smallest, ties to the lowest index |

Semantics details: a point transform multiplies by the reciprocal of the homogeneous `w`
(as `cw-math` does); a vector transform uses the upper-left 3×3 only; `normalize` scales by
`1/len` only when `len > 1e-12`; determinants are the full determinants and inverse is the
cofactor inverse (unlike `cw-math`'s matrix types, which report the upper-left block
determinant and always invert); a matrix is singular when `!det.is_finite() || |det| <= 1e-12`;
singular dst cells are left untouched and the singular indices are returned sorted.

## Tests

- `tests/cpu_semantics.rs` (always runs): every CPU kernel against `cw-math` or an independent
  reference as proptests, plus edge cases (tie-breaking, empty batches, singular matrices,
  layout).
- `tests/backend_select.rs` (always runs): probing, `CW_COMPUTE_BACKEND` overrides, device-index
  env handling, `Target::Cpu` routing.
- `tests/gpu_eq.rs` (compiled with `cuda`/`wgpu`): every kernel against the CPU reference with
  a relative tolerance (GPU compilers may contract multiply-add into FMA). **Skips with a
  notice when no f64-capable GPU device is present** — it never fails for a missing device.

```sh
cargo test -p cw-compute                      # CPU-only machine: semantics + selection
cargo test -p cw-compute --features cuda,wgpu # + GPU-vs-CPU equality (skips without a device)
```

## Benchmarks

`benches/kernels.rs` sweeps batch sizes 1e2…1e7 for the CPU reference (multi-matrix kernels cap
at 1e6 — 16 cells of matrix per point) and benches CUDA/wgpu groups when those features are
compiled and a device is present.

**No benchmark numbers have been recorded yet.** The machine is shared (a long-running
background job plus other agents), so measurements taken now would be noise; per the project
rules the benches are wired and **pending a quiet-machine run** rather than filled with
fabricated numbers. Two threshold constants are documented in the bench file
(`SERIAL_BATCH_THRESHOLD`, `GPU_BATCH_THRESHOLD`) as **provisional, unmeasured**: replace them
with the measured crossovers once the first quiet run completes.

## Troubleshooting

- **`BackendNotCompiled`**: the requested GPU feature is not compiled in — build with
  `--features cuda` and/or `--features wgpu`.
- **`NoDevice`**: the feature is compiled but no f64-capable device was found. Check driver
  support (Vulkan: `vulkaninfo`; CUDA: `nvidia-smi`), and that the device is not filtered as a
  software rasterizer.
- **CUDA kernel launch fails after the library is present**: check `CW_CUDA_LIB_DIR` /
  `LD_LIBRARY_PATH` (see above); `libcuda.so.1` must be loadable.
- **Slow first launch**: JIT compilation — expected, ~150–250 ms per kernel once.