//! CubeCL kernels mirroring the CPU reference, on CUDA and wgpu/Vulkan clients.
//!
//! Every kernel follows the prototype pattern: one workgroup of 256 threads, one thread per
//! element (or per matrix / per output cell), guarded by `ABSOLUTE_POS < n`. Host functions
//! upload slices with `create_from_slice`, launch with `launch_unchecked`, read the result back
//! with `read_one` and copy it into the caller's `dst`.
//!
//! Expression order inside each kernel mirrors [`crate::cpu`] (and therefore `cw-math`), so
//! element-wise results agree bit-for-bit with the CPU reference wherever the backend does not
//! contract or reorder floating-point operations. Reductions (`min_distance`) break ties by
//! smallest index on both backends.

use cubecl::prelude::*;

use crate::cpu::MinPair;
use crate::error::ComputeError;

/// One workgroup of 256 threads, matching the prototype kernel.
const THREADS: usize = 256;

fn grid(n: usize) -> CubeCount {
    // Vulkan (and the wgpu-types default) caps every workgroup dimension at 65535, so a single
    // dimension holding more than 65535 groups — batches above 65535 * 256 = 16,776,960 items —
    // would be rejected at dispatch. Split the group count into two dimensions: `gx` groups wide,
    // `gy = ceil(groups / gx)` tall. CubeCL's SPIR-V linearisation (cube_pos = z*(cy*cx) + y*cx +
    // x) is bijective over the 2D grid, so ABSOLUTE_POS still enumerates every element exactly
    // once, and each kernel's `ABSOLUTE_POS < n` guard makes any over-dispatch harmless.
    const MAX_GROUPS_PER_DIM: u32 = 65_535;
    let groups = n.div_ceil(THREADS) as u32;
    let gx = groups.min(MAX_GROUPS_PER_DIM);
    // `grid` is only called with `n > 0` (every launcher returns early on an empty batch), so
    // `groups >= 1`; the `max(1)` just keeps the division total.
    let gy = groups.div_ceil(gx.max(1));
    CubeCount::Static(gx, gy, 1)
}

fn dim() -> CubeDim {
    CubeDim::new_1d(THREADS as u32)
}

/// Map a runtime read failure to a [`ComputeError`].
fn read_err(op: &str, err: impl std::fmt::Debug) -> ComputeError {
    ComputeError::Device(format!("{op} read failed: {err:?}"))
}

// --------------------------------------------------------------------------- kernels

#[cube(launch_unchecked)]
fn k_transform_points(m: &[f64], p: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        let px = m[0] * x + m[1] * y + m[2] * z + m[3];
        let py = m[4] * x + m[5] * y + m[6] * z + m[7];
        let pz = m[8] * x + m[9] * y + m[10] * z + m[11];
        let w = m[12] * x + m[13] * y + m[14] * z + m[15];
        if w == 1.0 {
            out[3 * i] = px;
            out[3 * i + 1] = py;
            out[3 * i + 2] = pz;
        } else {
            out[3 * i] = px / w;
            out[3 * i + 1] = py / w;
            out[3 * i + 2] = pz / w;
        }
    }
}

#[cube(launch_unchecked)]
fn k_transform_points_multi(m: &[f64], p: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 16 * i;
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        let px = m[o] * x + m[o + 1] * y + m[o + 2] * z + m[o + 3];
        let py = m[o + 4] * x + m[o + 5] * y + m[o + 6] * z + m[o + 7];
        let pz = m[o + 8] * x + m[o + 9] * y + m[o + 10] * z + m[o + 11];
        let w = m[o + 12] * x + m[o + 13] * y + m[o + 14] * z + m[o + 15];
        if w == 1.0 {
            out[3 * i] = px;
            out[3 * i + 1] = py;
            out[3 * i + 2] = pz;
        } else {
            out[3 * i] = px / w;
            out[3 * i + 1] = py / w;
            out[3 * i + 2] = pz / w;
        }
    }
}

#[cube(launch_unchecked)]
fn k_transform_vectors(m: &[f64], p: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        out[3 * i] = m[0] * x + m[1] * y + m[2] * z;
        out[3 * i + 1] = m[4] * x + m[5] * y + m[6] * z;
        out[3 * i + 2] = m[8] * x + m[9] * y + m[10] * z;
    }
}

#[cube(launch_unchecked)]
fn k_transform_vectors_multi(m: &[f64], p: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 16 * i;
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        out[3 * i] = m[o] * x + m[o + 1] * y + m[o + 2] * z;
        out[3 * i + 1] = m[o + 4] * x + m[o + 5] * y + m[o + 6] * z;
        out[3 * i + 2] = m[o + 8] * x + m[o + 9] * y + m[o + 10] * z;
    }
}

#[cube(launch_unchecked)]
fn k_dot(a: &[f64], b: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        out[i] = a[3 * i] * b[3 * i] + a[3 * i + 1] * b[3 * i + 1] + a[3 * i + 2] * b[3 * i + 2];
    }
}

#[cube(launch_unchecked)]
fn k_cross(a: &[f64], b: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let ax = a[3 * i];
        let ay = a[3 * i + 1];
        let az = a[3 * i + 2];
        let bx = b[3 * i];
        let by = b[3 * i + 1];
        let bz = b[3 * i + 2];
        out[3 * i] = ay * bz - az * by;
        out[3 * i + 1] = az * bx - ax * bz;
        out[3 * i + 2] = ax * by - ay * bx;
    }
}

#[cube(launch_unchecked)]
fn k_normalize(p: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        let len = (x * x + y * y + z * z).sqrt();
        if len > 1e-12 {
            let s = 1.0 / len;
            out[3 * i] = x * s;
            out[3 * i + 1] = y * s;
            out[3 * i + 2] = z * s;
        } else {
            out[3 * i] = x;
            out[3 * i + 1] = y;
            out[3 * i + 2] = z;
        }
    }
}

#[cube(launch_unchecked)]
fn k_lengths(p: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        out[i] = (x * x + y * y + z * z).sqrt();
    }
}

#[cube(launch_unchecked)]
fn k_matmul3(a: &[f64], b: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 9 * i;
        for r in 0..3 {
            for c in 0..3 {
                out[o + r * 3 + c] = a[o + r * 3] * b[o + c]
                    + a[o + r * 3 + 1] * b[o + 3 + c]
                    + a[o + r * 3 + 2] * b[o + 6 + c];
            }
        }
    }
}

#[cube(launch_unchecked)]
fn k_matmul4(a: &[f64], b: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 16 * i;
        for r in 0..4 {
            for c in 0..4 {
                out[o + r * 4 + c] = a[o + r * 4] * b[o + c]
                    + a[o + r * 4 + 1] * b[o + 4 + c]
                    + a[o + r * 4 + 2] * b[o + 8 + c]
                    + a[o + r * 4 + 3] * b[o + 12 + c];
            }
        }
    }
}

#[cube(launch_unchecked)]
fn k_gemm(a: &[f64], b: &[f64], out: &mut [f64], total: usize, n: usize, k: usize) {
    let i = ABSOLUTE_POS;
    // `total` is computed host-side in full width. The guard and the row/col decomposition are
    // done in 64 bits: the wgpu/Vulkan backend lowers index arithmetic to 32 bits by default,
    // so an in-kernel `m * n`, `row * k + p` or `p * n + col` would wrap for large dimensions.
    // CubeCL only indexes slices by `usize`, so each computed index is cast back after the
    // 64-bit math.
    if (i as u64) < (total as u64) {
        let row = (i as u64) / (n as u64);
        let col = (i as u64) % (n as u64);
        let mut acc = 0.0;
        for p in 0..k {
            acc += a[(row * (k as u64) + (p as u64)) as usize]
                * b[((p as u64) * (n as u64) + col) as usize];
        }
        out[i] = acc;
    }
}

#[cube(launch_unchecked)]
fn k_det3(m: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 9 * i;
        out[i] = m[o] * (m[o + 4] * m[o + 8] - m[o + 5] * m[o + 7])
            - m[o + 1] * (m[o + 3] * m[o + 8] - m[o + 5] * m[o + 6])
            + m[o + 2] * (m[o + 3] * m[o + 7] - m[o + 4] * m[o + 6]);
    }
}

#[cube(launch_unchecked)]
fn k_det4(m: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 16 * i;
        let s0 = m[o] * m[o + 5] - m[o + 4] * m[o + 1];
        let s1 = m[o] * m[o + 6] - m[o + 4] * m[o + 2];
        let s2 = m[o] * m[o + 7] - m[o + 4] * m[o + 3];
        let s3 = m[o + 1] * m[o + 6] - m[o + 5] * m[o + 2];
        let s4 = m[o + 1] * m[o + 7] - m[o + 5] * m[o + 3];
        let s5 = m[o + 2] * m[o + 7] - m[o + 6] * m[o + 3];
        let c0 = m[o + 8] * m[o + 13] - m[o + 12] * m[o + 9];
        let c1 = m[o + 8] * m[o + 14] - m[o + 12] * m[o + 10];
        let c2 = m[o + 8] * m[o + 15] - m[o + 12] * m[o + 11];
        let c3 = m[o + 9] * m[o + 14] - m[o + 13] * m[o + 10];
        let c4 = m[o + 9] * m[o + 15] - m[o + 13] * m[o + 11];
        let c5 = m[o + 10] * m[o + 15] - m[o + 14] * m[o + 11];
        out[i] = s0 * c5 - s1 * c4 + s2 * c3 + s3 * c2 - s4 * c1 + s5 * c0;
    }
}

#[cube(launch_unchecked)]
fn k_inverse3(m: &[f64], out: &mut [f64], flags: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 9 * i;
        let c00 = m[o + 4] * m[o + 8] - m[o + 5] * m[o + 7];
        let c01 = m[o + 5] * m[o + 6] - m[o + 3] * m[o + 8];
        let c02 = m[o + 3] * m[o + 7] - m[o + 4] * m[o + 6];
        let det = m[o] * c00 + m[o + 1] * c01 + m[o + 2] * c02;
        // Singular: |det| <= 1e-12 or non-finite. `det - det != 0` catches NaN and ±inf with
        // plain arithmetic, matching `cw-math`'s `is_singular_determinant`.
        let bad = (det - det) != 0.0;
        let ad = if det < 0.0 { -det } else { det };
        if bad || ad <= 1e-12 {
            flags[i] = 1.0;
            terminate!();
        }
        flags[i] = 0.0;
        let k = 1.0 / det;
        out[o] = c00 * k;
        out[o + 1] = (m[o + 2] * m[o + 7] - m[o + 1] * m[o + 8]) * k;
        out[o + 2] = (m[o + 1] * m[o + 5] - m[o + 2] * m[o + 4]) * k;
        out[o + 3] = c01 * k;
        out[o + 4] = (m[o] * m[o + 8] - m[o + 2] * m[o + 6]) * k;
        out[o + 5] = (m[o + 2] * m[o + 3] - m[o] * m[o + 5]) * k;
        out[o + 6] = c02 * k;
        out[o + 7] = (m[o + 1] * m[o + 6] - m[o] * m[o + 7]) * k;
        out[o + 8] = (m[o] * m[o + 4] - m[o + 1] * m[o + 3]) * k;
    }
}

#[cube(launch_unchecked)]
fn k_inverse4(m: &[f64], out: &mut [f64], flags: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 16 * i;
        let s0 = m[o] * m[o + 5] - m[o + 4] * m[o + 1];
        let s1 = m[o] * m[o + 6] - m[o + 4] * m[o + 2];
        let s2 = m[o] * m[o + 7] - m[o + 4] * m[o + 3];
        let s3 = m[o + 1] * m[o + 6] - m[o + 5] * m[o + 2];
        let s4 = m[o + 1] * m[o + 7] - m[o + 5] * m[o + 3];
        let s5 = m[o + 2] * m[o + 7] - m[o + 6] * m[o + 3];
        let c0 = m[o + 8] * m[o + 13] - m[o + 12] * m[o + 9];
        let c1 = m[o + 8] * m[o + 14] - m[o + 12] * m[o + 10];
        let c2 = m[o + 8] * m[o + 15] - m[o + 12] * m[o + 11];
        let c3 = m[o + 9] * m[o + 14] - m[o + 13] * m[o + 10];
        let c4 = m[o + 9] * m[o + 15] - m[o + 13] * m[o + 11];
        let c5 = m[o + 10] * m[o + 15] - m[o + 14] * m[o + 11];
        let det = s0 * c5 - s1 * c4 + s2 * c3 + s3 * c2 - s4 * c1 + s5 * c0;
        // Singular: |det| <= 1e-12 or non-finite (see `k_inverse3`).
        let bad = (det - det) != 0.0;
        let ad = if det < 0.0 { -det } else { det };
        if bad || ad <= 1e-12 {
            flags[i] = 1.0;
            terminate!();
        }
        flags[i] = 0.0;
        let k = 1.0 / det;
        out[o] = (m[o + 5] * c5 - m[o + 6] * c4 + m[o + 7] * c3) * k;
        out[o + 1] = (-m[o + 1] * c5 + m[o + 2] * c4 - m[o + 3] * c3) * k;
        out[o + 2] = (m[o + 13] * s5 - m[o + 14] * s4 + m[o + 15] * s3) * k;
        out[o + 3] = (-m[o + 9] * s5 + m[o + 10] * s4 - m[o + 11] * s3) * k;
        out[o + 4] = (-m[o + 4] * c5 + m[o + 6] * c2 - m[o + 7] * c1) * k;
        out[o + 5] = (m[o] * c5 - m[o + 2] * c2 + m[o + 3] * c1) * k;
        out[o + 6] = (-m[o + 12] * s5 + m[o + 14] * s2 - m[o + 15] * s1) * k;
        out[o + 7] = (m[o + 8] * s5 - m[o + 10] * s2 + m[o + 11] * s1) * k;
        out[o + 8] = (m[o + 4] * c4 - m[o + 5] * c2 + m[o + 7] * c0) * k;
        out[o + 9] = (-m[o] * c4 + m[o + 1] * c2 - m[o + 3] * c0) * k;
        out[o + 10] = (m[o + 12] * s4 - m[o + 13] * s2 + m[o + 15] * s0) * k;
        out[o + 11] = (-m[o + 8] * s4 + m[o + 9] * s2 - m[o + 11] * s0) * k;
        out[o + 12] = (-m[o + 4] * c3 + m[o + 5] * c1 - m[o + 6] * c0) * k;
        out[o + 13] = (m[o] * c3 - m[o + 1] * c1 + m[o + 2] * c0) * k;
        out[o + 14] = (-m[o + 12] * s3 + m[o + 13] * s1 - m[o + 14] * s0) * k;
        out[o + 15] = (m[o + 8] * s3 - m[o + 9] * s1 + m[o + 10] * s0) * k;
    }
}

#[cube(launch_unchecked)]
fn k_pair_distances(a: &[f64], b: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let dx = b[3 * i] - a[3 * i];
        let dy = b[3 * i + 1] - a[3 * i + 1];
        let dz = b[3 * i + 2] - a[3 * i + 2];
        out[i] = (dx * dx + dy * dy + dz * dz).sqrt();
    }
}

#[cube(launch_unchecked)]
fn k_pair_distance_squared(a: &[f64], b: &[f64], out: &mut [f64], n: usize) {
    let i = ABSOLUTE_POS;
    if i < n {
        let dx = b[3 * i] - a[3 * i];
        let dy = b[3 * i + 1] - a[3 * i + 1];
        let dz = b[3 * i + 2] - a[3 * i + 2];
        out[i] = dx * dx + dy * dy + dz * dz;
    }
}

/// One tree-reduction step: each thread combines positions `2i` and `2i + 1`, keeping the
/// smaller value; ties keep the left (smaller-index) candidate, matching the CPU reference.
#[cube(launch_unchecked)]
fn k_min_reduce(vals: &[f64], idx: &[f64], out_vals: &mut [f64], out_idx: &mut [f64], len: usize) {
    let i = ABSOLUTE_POS;
    if i * 2 < len {
        let a = vals[2 * i];
        let ia = idx[2 * i];
        if 2 * i + 1 < len {
            let b = vals[2 * i + 1];
            let ib = idx[2 * i + 1];
            // Right wins only if strictly smaller, or equal with a smaller original index —
            // exactly the CPU `pick` rule. A NaN on either side loses to the running winner
            // (both comparisons are false), so a finite left value beats a NaN right value and
            // a NaN left value is never displaced, matching the serial fold.
            if b < a || (b == a && ib < ia) {
                out_vals[i] = b;
                out_idx[i] = ib;
            } else {
                out_vals[i] = a;
                out_idx[i] = ia;
            }
        } else {
            out_vals[i] = a;
            out_idx[i] = ia;
        }
    }
}

/// Batch knot-span lookup, mirroring [`crate::cpu::find_spans`] (and the reference
/// knot-span search it mirrors) cell for cell.
#[cube(launch_unchecked)]
fn k_find_spans(
    knots: &[f64],
    params: &[f64],
    out: &mut [f64],
    degree: usize,
    ncp: usize,
    n: usize,
) {
    let i = ABSOLUTE_POS;
    if i < n {
        let t = params[i];
        let end = knots[ncp];
        // `s` starts at the lower search bound and is only overwritten on the paths that move
        // it, so every path reads the binding (no dead store). Mirrors `cpu::find_span_scalar`.
        let mut s = degree;
        if t >= end {
            s = ncp - 1;
            while s > degree && knots[s] >= end {
                s -= 1;
            }
        } else if t >= knots[degree] {
            // Invariant: knots[s] <= t < knots[hi].
            let mut hi = ncp;
            while hi - s > 1 {
                let mid = (s + hi) / 2;
                if knots[mid] <= t {
                    s = mid;
                } else {
                    hi = mid;
                }
            }
        }
        out[i] = s as f64;
    }
}

/// Batch NURBS basis functions and derivatives, mirroring [`crate::cpu::basis_derivatives`]
/// cell for cell (same dispatch: order 0 runs the flat basis recurrence, higher orders run
/// algorithm A2.3). Stack buffers are sized for the maximum degree, which writes the same
/// bits as the reference's per-degree tiers.
#[cube(launch_unchecked)]
fn k_basis_derivatives(
    knots: &[f64],
    spans: &[f64],
    params: &[f64],
    out: &mut [f64],
    degree: usize,
    order: usize,
    row: usize,
    n: usize,
) {
    // Sized for the maximum basis degree (crate::cpu::MAX_BASIS_DEGREE + 1). The CubeCL
    // frontend has no array-literal expansion (`[0.0f64; 26]` fails with E0433), so the stack
    // buffers are zero-initialized `Array`s indexed flat; the bits written match the reference's
    // per-degree tiers because every slot touched is written before it is read.
    let i = ABSOLUTE_POS;
    if i < n {
        let span = spans[i] as usize;
        let t = params[i];
        let base = i * row;
        let stride = degree + 1;
        if order == 0 {
            let mut left = Array::<f64>::new(26usize);
            let mut right = Array::<f64>::new(26usize);
            out[base] = 1.0;
            for j in 1..=degree {
                left[j] = t - knots[span + 1 - j];
                right[j] = knots[span + j] - t;
                let mut saved = 0.0;
                for r in 0..j {
                    let temp = out[base + r] / (right[r + 1] + left[j - r]);
                    out[base + r] = saved + right[r + 1] * temp;
                    saved = left[j - r] * temp;
                }
                out[base + j] = saved;
            }
        } else {
            let p = degree;
            let mut ndu = Array::<f64>::new(26usize * 26usize);
            let mut left = Array::<f64>::new(26usize);
            let mut right = Array::<f64>::new(26usize);
            ndu[0] = 1.0;
            for j in 1..=p {
                left[j] = t - knots[span + 1 - j];
                right[j] = knots[span + j] - t;
                let mut saved = 0.0;
                for r in 0..j {
                    ndu[j * 26 + r] = right[r + 1] + left[j - r];
                    let temp = ndu[r * 26 + j - 1] / ndu[j * 26 + r];
                    ndu[r * 26 + j] = saved + right[r + 1] * temp;
                    saved = left[j - r] * temp;
                }
                ndu[j * 26 + j] = saved;
            }
            for j in 0..=p {
                out[base + j] = ndu[j * 26 + p];
            }
            let nn = p.min(order);
            let mut a = Array::<f64>::new(2usize * 26usize);
            for r in 0..=p {
                a[0] = 1.0;
                for k in 1..=nn {
                    let mut d = 0.0;
                    let rk = r as isize - k as isize;
                    let pk = p - k;
                    // The reference swaps two row selectors `s1`/`s2` each derivative order;
                    // they alternate 0/1 with k, so they are computed from k instead of swapped
                    // (the CubeCL frontend rejects reassigning these plain-`usize` bindings).
                    let s1 = (k + 1) % 2;
                    let s2 = k % 2;
                    if r >= k {
                        let rk = rk as usize;
                        a[s2 * 26] = a[s1 * 26] / ndu[(pk + 1) * 26 + rk];
                        d = a[s2 * 26] * ndu[rk * 26 + pk];
                    }
                    // `rk >= -1` is `r >= k - 1` and `r - 1 <= pk` is `r <= pk + 1`; comparing
                    // the loop variables directly keeps the isize/i32 literal mix out of the
                    // CubeCL frontend (same branch, bit-identical).
                    let j1 = if r >= k - 1 { 1usize } else { (-rk) as usize };
                    let j2 = if r <= pk + 1 { k - 1 } else { p - r };
                    for j in j1..=j2 {
                        let idx = (rk + j as isize) as usize;
                        a[s2 * 26 + j] =
                            (a[s1 * 26 + j] - a[s1 * 26 + j - 1]) / ndu[(pk + 1) * 26 + idx];
                        d += a[s2 * 26 + j] * ndu[idx * 26 + pk];
                    }
                    if r <= pk {
                        a[s2 * 26 + k] = -a[s1 * 26 + k - 1] / ndu[(pk + 1) * 26 + r];
                        d += a[s2 * 26 + k] * ndu[r * 26 + pk];
                    }
                    out[base + k * stride + r] = d;
                }
            }
            let mut factor = p as f64;
            for k in 1..=nn {
                for j in 0..=p {
                    out[base + k * stride + j] *= factor;
                }
                factor *= (p - k) as f64;
            }
            for k in nn + 1..=order {
                for j in 0..=p {
                    out[base + k * stride + j] = 0.0;
                }
            }
        }
    }
}

// --------------------------------------------------------------------------- host launchers

/// Upload `src`, launch `kernel`, read the output handle back into `dst`.
fn copy_out(
    client: &Client,
    handle: cubecl::server::Handle,
    dst: &mut [f64],
    op: &str,
) -> Result<(), ComputeError> {
    let bytes = client.read_one(handle).map_err(|e| read_err(op, e))?;
    dst.copy_from_slice(f64::from_bytes(&bytes));
    Ok(())
}

/// Launch the point-transform kernel on `client` (see [`crate::cpu::transform_points`]).
///
/// Mirrors [`crate::cpu::transform_points`]; `client` may be shared across calls.
pub fn transform_points(
    client: &Client,
    m: &[f64; 16],
    src: &[f64],
    dst: &mut [f64],
) -> Result<(), ComputeError> {
    // Mirror the CPU contract so backend selection cannot change observable behaviour and the
    // declared `from_raw_parts` length never exceeds the uploaded buffer.
    assert_eq!(
        src.len() % 3,
        0,
        "transform_points: src not a multiple of 3"
    );
    assert_eq!(dst.len(), src.len(), "transform_points: dst length differs");
    let n = src.len() / 3;
    if n == 0 {
        return Ok(());
    }
    let mh = client.create_from_slice(f64::as_bytes(m));
    let ph = client.create_from_slice(f64::as_bytes(src));
    let oh = client.empty(3 * n * 8);
    unsafe {
        k_transform_points::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(mh, 16),
            BufferArg::from_raw_parts(ph, 3 * n),
            BufferArg::from_raw_parts(oh.clone(), 3 * n),
            n,
        )
    };
    copy_out(client, oh, dst, "transform_points")
}

/// Launch the per-point-matrix point-transform kernel on `client`.
///
/// Mirrors [`crate::cpu::transform_points_multi`]; `client` may be shared across calls.
pub fn transform_points_multi(
    client: &Client,
    mats: &[f64],
    src: &[f64],
    dst: &mut [f64],
) -> Result<(), ComputeError> {
    assert_eq!(
        src.len() % 3,
        0,
        "transform_points_multi: src not a multiple of 3"
    );
    assert_eq!(
        mats.len() % 16,
        0,
        "transform_points_multi: mats not a multiple of 16"
    );
    assert_eq!(
        src.len() / 3,
        mats.len() / 16,
        "transform_points_multi: matrix and point counts differ"
    );
    assert_eq!(
        dst.len(),
        src.len(),
        "transform_points_multi: dst length differs"
    );
    let n = src.len() / 3;
    if n == 0 {
        return Ok(());
    }
    let mh = client.create_from_slice(f64::as_bytes(mats));
    let ph = client.create_from_slice(f64::as_bytes(src));
    let oh = client.empty(3 * n * 8);
    unsafe {
        k_transform_points_multi::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(mh, 16 * n),
            BufferArg::from_raw_parts(ph, 3 * n),
            BufferArg::from_raw_parts(oh.clone(), 3 * n),
            n,
        )
    };
    copy_out(client, oh, dst, "transform_points_multi")
}

/// Launch the vector-transform kernel (linear part only) on `client`.
///
/// Mirrors [`crate::cpu::transform_vectors`]; `client` may be shared across calls.
pub fn transform_vectors(
    client: &Client,
    m: &[f64; 16],
    src: &[f64],
    dst: &mut [f64],
) -> Result<(), ComputeError> {
    assert_eq!(
        src.len() % 3,
        0,
        "transform_vectors: src not a multiple of 3"
    );
    assert_eq!(
        dst.len(),
        src.len(),
        "transform_vectors: dst length differs"
    );
    let n = src.len() / 3;
    if n == 0 {
        return Ok(());
    }
    let mh = client.create_from_slice(f64::as_bytes(m));
    let ph = client.create_from_slice(f64::as_bytes(src));
    let oh = client.empty(3 * n * 8);
    unsafe {
        k_transform_vectors::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(mh, 16),
            BufferArg::from_raw_parts(ph, 3 * n),
            BufferArg::from_raw_parts(oh.clone(), 3 * n),
            n,
        )
    };
    copy_out(client, oh, dst, "transform_vectors")
}

/// Launch the per-vector-matrix vector-transform kernel on `client`.
///
/// Mirrors [`crate::cpu::transform_vectors_multi`]; `client` may be shared across calls.
pub fn transform_vectors_multi(
    client: &Client,
    mats: &[f64],
    src: &[f64],
    dst: &mut [f64],
) -> Result<(), ComputeError> {
    assert_eq!(
        src.len() % 3,
        0,
        "transform_vectors_multi: src not a multiple of 3"
    );
    assert_eq!(
        mats.len() % 16,
        0,
        "transform_vectors_multi: mats not a multiple of 16"
    );
    assert_eq!(
        src.len() / 3,
        mats.len() / 16,
        "transform_vectors_multi: matrix and vector counts differ"
    );
    assert_eq!(
        dst.len(),
        src.len(),
        "transform_vectors_multi: dst length differs"
    );
    let n = src.len() / 3;
    if n == 0 {
        return Ok(());
    }
    let mh = client.create_from_slice(f64::as_bytes(mats));
    let ph = client.create_from_slice(f64::as_bytes(src));
    let oh = client.empty(3 * n * 8);
    unsafe {
        k_transform_vectors_multi::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(mh, 16 * n),
            BufferArg::from_raw_parts(ph, 3 * n),
            BufferArg::from_raw_parts(oh.clone(), 3 * n),
            n,
        )
    };
    copy_out(client, oh, dst, "transform_vectors_multi")
}

/// Launch the batch dot-product kernel on `client`.
///
/// Mirrors [`crate::cpu::dot`]; `client` may be shared across calls.
pub fn dot(client: &Client, a: &[f64], b: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
    assert_eq!(a.len() % 3, 0, "dot: a not a multiple of 3");
    assert_eq!(a.len(), b.len(), "dot: a and b lengths differ");
    assert_eq!(
        dst.len(),
        a.len() / 3,
        "dot: dst must hold one scalar per pair"
    );
    let n = a.len() / 3;
    if n == 0 {
        return Ok(());
    }
    let ah = client.create_from_slice(f64::as_bytes(a));
    let bh = client.create_from_slice(f64::as_bytes(b));
    let oh = client.empty(n * 8);
    unsafe {
        k_dot::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(ah, 3 * n),
            BufferArg::from_raw_parts(bh, 3 * n),
            BufferArg::from_raw_parts(oh.clone(), n),
            n,
        )
    };
    copy_out(client, oh, dst, "dot")
}

/// Launch the batch cross-product kernel on `client`.
///
/// Mirrors [`crate::cpu::cross`]; `client` may be shared across calls.
pub fn cross(client: &Client, a: &[f64], b: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
    assert_eq!(a.len() % 3, 0, "cross: a not a multiple of 3");
    assert_eq!(a.len(), b.len(), "cross: a and b lengths differ");
    assert_eq!(dst.len(), a.len(), "cross: dst length differs");
    let n = a.len() / 3;
    if n == 0 {
        return Ok(());
    }
    let ah = client.create_from_slice(f64::as_bytes(a));
    let bh = client.create_from_slice(f64::as_bytes(b));
    let oh = client.empty(3 * n * 8);
    unsafe {
        k_cross::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(ah, 3 * n),
            BufferArg::from_raw_parts(bh, 3 * n),
            BufferArg::from_raw_parts(oh.clone(), 3 * n),
            n,
        )
    };
    copy_out(client, oh, dst, "cross")
}

/// Launch the batch normalize kernel on `client`.
///
/// Mirrors [`crate::cpu::normalize`]; `client` may be shared across calls.
pub fn normalize(client: &Client, src: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
    assert_eq!(src.len() % 3, 0, "normalize: src not a multiple of 3");
    assert_eq!(dst.len(), src.len(), "normalize: dst length differs");
    let n = src.len() / 3;
    if n == 0 {
        return Ok(());
    }
    let ph = client.create_from_slice(f64::as_bytes(src));
    let oh = client.empty(3 * n * 8);
    unsafe {
        k_normalize::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(ph, 3 * n),
            BufferArg::from_raw_parts(oh.clone(), 3 * n),
            n,
        )
    };
    copy_out(client, oh, dst, "normalize")
}

/// Launch the batch vector-length kernel on `client`.
///
/// Mirrors [`crate::cpu::lengths`]; `client` may be shared across calls.
pub fn lengths(client: &Client, src: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
    assert_eq!(src.len() % 3, 0, "lengths: src not a multiple of 3");
    assert_eq!(
        dst.len(),
        src.len() / 3,
        "lengths: dst must hold one scalar per vector"
    );
    let n = src.len() / 3;
    if n == 0 {
        return Ok(());
    }
    let ph = client.create_from_slice(f64::as_bytes(src));
    let oh = client.empty(n * 8);
    unsafe {
        k_lengths::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(ph, 3 * n),
            BufferArg::from_raw_parts(oh.clone(), n),
            n,
        )
    };
    copy_out(client, oh, dst, "lengths")
}

/// Launch the batch 3×3 multiply kernel on `client`.
///
/// Mirrors [`crate::cpu::matmul3`]; `client` may be shared across calls.
pub fn matmul3(client: &Client, a: &[f64], b: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
    assert_eq!(a.len() % 9, 0, "matmul3: a not a multiple of 9");
    assert_eq!(a.len(), b.len(), "matmul3: a and b lengths differ");
    assert_eq!(dst.len(), a.len(), "matmul3: dst length differs");
    let n = a.len() / 9;
    if n == 0 {
        return Ok(());
    }
    let ah = client.create_from_slice(f64::as_bytes(a));
    let bh = client.create_from_slice(f64::as_bytes(b));
    let oh = client.empty(9 * n * 8);
    unsafe {
        k_matmul3::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(ah, 9 * n),
            BufferArg::from_raw_parts(bh, 9 * n),
            BufferArg::from_raw_parts(oh.clone(), 9 * n),
            n,
        )
    };
    copy_out(client, oh, dst, "matmul3")
}

/// Launch the batch 4×4 multiply kernel on `client`.
///
/// Mirrors [`crate::cpu::matmul4`]; `client` may be shared across calls.
pub fn matmul4(client: &Client, a: &[f64], b: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
    assert_eq!(a.len() % 16, 0, "matmul4: a not a multiple of 16");
    assert_eq!(a.len(), b.len(), "matmul4: a and b lengths differ");
    assert_eq!(dst.len(), a.len(), "matmul4: dst length differs");
    let n = a.len() / 16;
    if n == 0 {
        return Ok(());
    }
    let ah = client.create_from_slice(f64::as_bytes(a));
    let bh = client.create_from_slice(f64::as_bytes(b));
    let oh = client.empty(16 * n * 8);
    unsafe {
        k_matmul4::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(ah, 16 * n),
            BufferArg::from_raw_parts(bh, 16 * n),
            BufferArg::from_raw_parts(oh.clone(), 16 * n),
            n,
        )
    };
    copy_out(client, oh, dst, "matmul4")
}

/// Launch the general GEMM kernel (`m × k · k × n`) on `client`.
///
/// Mirrors [`crate::cpu::gemm`]; `client` may be shared across calls.
pub fn gemm(
    client: &Client,
    a: &[f64],
    b: &[f64],
    dst: &mut [f64],
    m: usize,
    n: usize,
    k: usize,
) -> Result<(), ComputeError> {
    // Mirror the CPU contract: checked dimension products, then exact length assertions, so a
    // wrapped product cannot pass validation by coincidence and the declared buffer lengths
    // match the uploaded slices.
    let mk = m.checked_mul(k).expect("gemm: dimensions overflow");
    let kn = k.checked_mul(n).expect("gemm: dimensions overflow");
    let mn = m.checked_mul(n).expect("gemm: dimensions overflow");
    assert_eq!(a.len(), mk, "gemm: a length must be m * k");
    assert_eq!(b.len(), kn, "gemm: b length must be k * n");
    assert_eq!(dst.len(), mn, "gemm: dst length must be m * n");
    if mn == 0 {
        return Ok(());
    }
    let ah = client.create_from_slice(f64::as_bytes(a));
    let bh = client.create_from_slice(f64::as_bytes(b));
    let oh = client.empty(mn * 8);
    unsafe {
        k_gemm::launch_unchecked(
            client,
            grid(mn),
            dim(),
            BufferArg::from_raw_parts(ah, mk),
            BufferArg::from_raw_parts(bh, kn),
            BufferArg::from_raw_parts(oh.clone(), mn),
            mn,
            n,
            k,
        )
    };
    copy_out(client, oh, dst, "gemm")
}

/// Launch the batch 3×3 determinant kernel on `client`.
///
/// Mirrors [`crate::cpu::determinant3`]; `client` may be shared across calls.
pub fn determinant3(client: &Client, mats: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
    assert_eq!(mats.len() % 9, 0, "determinant3: mats not a multiple of 9");
    assert_eq!(
        dst.len(),
        mats.len() / 9,
        "determinant3: dst must hold one scalar per matrix"
    );
    let n = mats.len() / 9;
    if n == 0 {
        return Ok(());
    }
    let mh = client.create_from_slice(f64::as_bytes(mats));
    let oh = client.empty(n * 8);
    unsafe {
        k_det3::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(mh, 9 * n),
            BufferArg::from_raw_parts(oh.clone(), n),
            n,
        )
    };
    copy_out(client, oh, dst, "determinant3")
}

/// Launch the batch 4×4 determinant kernel on `client`.
///
/// Mirrors [`crate::cpu::determinant4`]; `client` may be shared across calls.
pub fn determinant4(client: &Client, mats: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
    assert_eq!(
        mats.len() % 16,
        0,
        "determinant4: mats not a multiple of 16"
    );
    assert_eq!(
        dst.len(),
        mats.len() / 16,
        "determinant4: dst must hold one scalar per matrix"
    );
    let n = mats.len() / 16;
    if n == 0 {
        return Ok(());
    }
    let mh = client.create_from_slice(f64::as_bytes(mats));
    let oh = client.empty(n * 8);
    unsafe {
        k_det4::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(mh, 16 * n),
            BufferArg::from_raw_parts(oh.clone(), n),
            n,
        )
    };
    copy_out(client, oh, dst, "determinant4")
}

/// Launch an inverse batch, read back the inverse and the per-matrix singular flags, copy the
/// non-singular matrices into `dst` (leaving singular `dst` cells untouched, as on CPU) and
/// return the singular indices.
fn inverse_batch(
    client: &Client,
    mats: &[f64],
    dst: &mut [f64],
    cells: usize,
    three_arg: bool,
) -> Result<Vec<usize>, ComputeError> {
    let n = mats.len() / cells;
    if n == 0 {
        return Ok(Vec::new());
    }
    let mh = client.create_from_slice(f64::as_bytes(mats));
    let oh = client.empty(n * cells * 8);
    let fh = client.empty(n * 8);
    unsafe {
        if three_arg {
            k_inverse3::launch_unchecked(
                client,
                grid(n),
                dim(),
                BufferArg::from_raw_parts(mh, n * cells),
                BufferArg::from_raw_parts(oh.clone(), n * cells),
                BufferArg::from_raw_parts(fh.clone(), n),
                n,
            )
        } else {
            k_inverse4::launch_unchecked(
                client,
                grid(n),
                dim(),
                BufferArg::from_raw_parts(mh, n * cells),
                BufferArg::from_raw_parts(oh.clone(), n * cells),
                BufferArg::from_raw_parts(fh.clone(), n),
                n,
            )
        }
    };
    let inv = f64::from_bytes(&client.read_one(oh).map_err(|e| read_err("inverse", e))?).to_vec();
    let flags = f64::from_bytes(
        &client
            .read_one(fh)
            .map_err(|e| read_err("inverse flags", e))?,
    )
    .to_vec();
    let mut singular = Vec::new();
    for i in 0..n {
        if flags[i] == 1.0 {
            singular.push(i);
        } else {
            dst[i * cells..(i + 1) * cells].copy_from_slice(&inv[i * cells..(i + 1) * cells]);
        }
    }
    Ok(singular)
}

/// Launch the batch 3×3 cofactor-inverse kernel on `client`; returns the singular indices.
///
/// Mirrors [`crate::cpu::inverse3`]; `client` may be shared across calls.
pub fn inverse3(
    client: &Client,
    mats: &[f64],
    dst: &mut [f64],
) -> Result<Vec<usize>, ComputeError> {
    assert_eq!(mats.len() % 9, 0, "inverse3: mats not a multiple of 9");
    assert_eq!(dst.len(), mats.len(), "inverse3: dst length differs");
    inverse_batch(client, mats, dst, 9, true)
}

/// Launch the batch 4×4 cofactor-inverse kernel on `client`; returns the singular indices.
///
/// Mirrors [`crate::cpu::inverse4`]; `client` may be shared across calls.
pub fn inverse4(
    client: &Client,
    mats: &[f64],
    dst: &mut [f64],
) -> Result<Vec<usize>, ComputeError> {
    assert_eq!(mats.len() % 16, 0, "inverse4: mats not a multiple of 16");
    assert_eq!(dst.len(), mats.len(), "inverse4: dst length differs");
    inverse_batch(client, mats, dst, 16, false)
}

/// Launch the batch point-pair distance kernel on `client`.
///
/// Mirrors [`crate::cpu::pair_distances`]; `client` may be shared across calls.
pub fn pair_distances(
    client: &Client,
    a: &[f64],
    b: &[f64],
    dst: &mut [f64],
) -> Result<(), ComputeError> {
    assert_eq!(a.len() % 3, 0, "pair_distances: a not a multiple of 3");
    assert_eq!(a.len(), b.len(), "pair_distances: a and b lengths differ");
    assert_eq!(
        dst.len(),
        a.len() / 3,
        "pair_distances: dst must hold one scalar per pair"
    );
    let n = a.len() / 3;
    if n == 0 {
        return Ok(());
    }
    let ah = client.create_from_slice(f64::as_bytes(a));
    let bh = client.create_from_slice(f64::as_bytes(b));
    let oh = client.empty(n * 8);
    unsafe {
        k_pair_distances::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(ah, 3 * n),
            BufferArg::from_raw_parts(bh, 3 * n),
            BufferArg::from_raw_parts(oh.clone(), n),
            n,
        )
    };
    copy_out(client, oh, dst, "pair_distances")
}

/// Launch the batch minimum-distance reduction on `client`.
///
/// One kernel writes per-pair squared distances, then tree-reduction kernels halve the batch
/// until one candidate remains (each step keeps the smaller value, ties to the smaller index).
/// The final distance is the square root of the winning squared distance, matching the CPU
/// reference.
///
/// Mirrors [`crate::cpu::min_distance`]; `client` may be shared across calls.
pub fn min_distance(client: &Client, a: &[f64], b: &[f64]) -> Result<MinPair, ComputeError> {
    assert_eq!(a.len() % 3, 0, "min_distance: a not a multiple of 3");
    assert_eq!(a.len(), b.len(), "min_distance: a and b lengths differ");
    let n = a.len() / 3;
    if n == 0 {
        return Err(ComputeError::InvalidInput("min_distance: empty batch"));
    }
    let ah = client.create_from_slice(f64::as_bytes(a));
    let bh = client.create_from_slice(f64::as_bytes(b));
    let mut vals = client.empty(n * 8);
    unsafe {
        k_pair_distance_squared::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(ah, 3 * n),
            BufferArg::from_raw_parts(bh, 3 * n),
            BufferArg::from_raw_parts(vals.clone(), n),
            n,
        )
    };
    let idx: Vec<f64> = (0..n).map(|v| v as f64).collect();
    let mut idxh = client.create_from_slice(f64::as_bytes(&idx));
    let mut len = n;
    while len > 1 {
        let half = len.div_ceil(2);
        let ov = client.empty(half * 8);
        let oi = client.empty(half * 8);
        unsafe {
            k_min_reduce::launch_unchecked(
                client,
                grid(half),
                dim(),
                BufferArg::from_raw_parts(vals.clone(), len),
                BufferArg::from_raw_parts(idxh.clone(), len),
                BufferArg::from_raw_parts(ov.clone(), half),
                BufferArg::from_raw_parts(oi.clone(), half),
                len,
            )
        };
        vals = ov;
        idxh = oi;
        len = half;
    }
    let vb = client
        .read_one(vals)
        .map_err(|e| read_err("min distance", e))?;
    let ib = client
        .read_one(idxh)
        .map_err(|e| read_err("min distance index", e))?;
    let distance = f64::from_bytes(&vb)[0].sqrt();
    let index = f64::from_bytes(&ib)[0] as usize;
    Ok(MinPair { index, distance })
}

/// Launch the batch knot-span lookup on `client`.
///
/// Mirrors [`crate::cpu::find_spans`]; `client` may be shared across calls.
pub fn find_spans(
    client: &Client,
    degree: usize,
    knots: &[f64],
    n: usize,
    params: &[f64],
    dst: &mut [f64],
) -> Result<(), ComputeError> {
    assert_eq!(
        dst.len(),
        params.len(),
        "find_spans: dst must hold one span per parameter"
    );
    assert!(
        n > degree && knots.len() > n + degree,
        "find_spans: knot vector must hold n + degree + 1 knots"
    );
    let count = params.len();
    if count == 0 {
        return Ok(());
    }
    let kh = client.create_from_slice(f64::as_bytes(knots));
    let ph = client.create_from_slice(f64::as_bytes(params));
    let oh = client.empty(count * 8);
    unsafe {
        k_find_spans::launch_unchecked(
            client,
            grid(count),
            dim(),
            BufferArg::from_raw_parts(kh, knots.len()),
            BufferArg::from_raw_parts(ph, count),
            BufferArg::from_raw_parts(oh.clone(), count),
            degree,
            n,
            count,
        )
    };
    copy_out(client, oh, dst, "find_spans")
}

/// Launch the batch NURBS basis-derivative kernel on `client`.
///
/// Mirrors [`crate::cpu::basis_derivatives`]; `client` may be shared across calls.
pub fn basis_derivatives(
    client: &Client,
    degree: usize,
    knots: &[f64],
    spans: &[f64],
    params: &[f64],
    order: usize,
    dst: &mut [f64],
) -> Result<(), ComputeError> {
    assert_eq!(
        spans.len(),
        params.len(),
        "basis_derivatives: spans and params lengths differ"
    );
    assert!(
        degree <= crate::cpu::MAX_BASIS_DEGREE,
        "basis_derivatives: degree above the supported maximum"
    );
    let row = (order + 1) * (degree + 1);
    assert_eq!(
        dst.len(),
        params.len() * row,
        "basis_derivatives: dst must hold (order + 1) * (degree + 1) cells per element"
    );
    let count = params.len();
    if count == 0 {
        return Ok(());
    }
    let kh = client.create_from_slice(f64::as_bytes(knots));
    let sh = client.create_from_slice(f64::as_bytes(spans));
    let ph = client.create_from_slice(f64::as_bytes(params));
    let oh = client.empty(count * row * 8);
    unsafe {
        k_basis_derivatives::launch_unchecked(
            client,
            grid(count),
            dim(),
            BufferArg::from_raw_parts(kh, knots.len()),
            BufferArg::from_raw_parts(sh, count),
            BufferArg::from_raw_parts(ph, count),
            BufferArg::from_raw_parts(oh.clone(), count * row),
            degree,
            order,
            row,
            count,
        )
    };
    copy_out(client, oh, dst, "basis_derivatives")
}

/// Preload CUDA driver libraries from `CW_CUDA_LIB_DIR` with `RTLD_GLOBAL` before CubeCL's
/// CUDA runtime loads `libcuda` itself, so driver libraries living outside the default linker
/// search path (for example in a conda environment) are found. Best effort: a directory that
/// cannot be read or a library that fails to load is reported on stderr and skipped.
#[cfg(feature = "cuda")]
/// dlopen the CUDA libraries in `CW_CUDA_LIB_DIR` with `RTLD_GLOBAL` (best effort).
///
/// Mirrors [`crate::cpu::preload_cuda_libs`]; `client` may be shared across calls.
pub fn preload_cuda_libs() {
    use libloading::os::unix::{Library, RTLD_GLOBAL, RTLD_LAZY};
    use std::sync::OnceLock;

    static PRELOADED: OnceLock<Vec<Library>> = OnceLock::new();

    let Ok(dir) = std::env::var("CW_CUDA_LIB_DIR") else {
        return;
    };
    let entries = match std::fs::read_dir(&dir) {
        Ok(entries) => entries,
        Err(err) => {
            eprintln!("cw-compute: CW_CUDA_LIB_DIR={dir} unreadable: {err}");
            return;
        }
    };
    let mut libs = Vec::new();
    for entry in entries.flatten() {
        let name = entry.file_name().to_string_lossy().to_string();
        if !(name.starts_with("libcuda")
            || name.starts_with("libnvrtc")
            || name.starts_with("libcudart"))
        {
            continue;
        }
        let path = entry.path();
        // SAFETY: dlopen of a shared library named by the user; failure is reported, not fatal.
        match unsafe { Library::open(Some(path.clone()), RTLD_LAZY | RTLD_GLOBAL) } {
            Ok(lib) => libs.push(lib),
            Err(err) => eprintln!("cw-compute: preload of {} failed: {err}", path.display()),
        }
    }
    // Keep the handles alive for the process lifetime so the loaded symbols stay global.
    let _ = PRELOADED.set(libs);
}

#[cfg(test)]
mod tests {
    use super::{THREADS, grid};
    use cubecl::prelude::CubeCount;

    /// The dispatch grid must cover every element while staying within the per-dimension
    /// workgroup cap that Vulkan (and the wgpu-types defaults) impose: 65535 groups per
    /// dimension. Pure host maths — no device involved.
    #[test]
    fn grid_within_dispatch_limits() {
        for n in [
            1,
            THREADS,
            THREADS + 1,
            65_535 * THREADS,     // exactly fills the 1D limit
            65_535 * THREADS + 1, // one element past it
            1_000_000_000,
        ] {
            let CubeCount::Static(gx, gy, gz) = grid(n) else {
                panic!("grid must return a static count");
            };
            assert_eq!(gz, 1, "depth stays 1 at n={n}");
            assert!(
                gx <= 65_535 && gy <= 65_535,
                "dimensions within cap at n={n}: {gx}x{gy}"
            );
            let groups = gx as usize * gy as usize;
            assert!(
                groups * THREADS >= n,
                "grid covers all {n} elements at n={n}: {groups} groups"
            );
            // Minimal height: one row fewer would not cover the batch.
            assert!(
                (gy as usize - 1) * gx as usize * THREADS < n,
                "gy is minimal at n={n}: {gx}x{gy}"
            );
        }
    }
}
