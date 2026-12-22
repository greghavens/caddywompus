//! CubeCL kernels mirroring the CPU reference, on CUDA and wgpu/Vulkan clients.
//!
//! Every kernel follows the prototype pattern: one workgroup of 256 threads, one thread per
//! element (or per matrix / per output cell), guarded by `ABSOLUTE_POS < n`. Host functions
//! upload slices with `create_from_slice`, launch with `launch_unchecked`, read the result back
//! with `read_one` and copy it into the caller's `dst`.
//!
//! Expression order inside each kernel mirrors [`crate::cpu`], and every product is kept from
//! fusing into a multiply-add (see `mul`), so every kernel writes the same bits as the CPU
//! reference: values, inverses, knot spans and basis rows. There is no tolerance
//! between backends. Reductions (`min_distance`) pick the same pair as the CPU fold, ties to
//! the smallest index.

use cubecl::prelude::*;

use crate::cpu::MinPair;
use crate::error::ComputeError;

/// One workgroup of 256 threads, matching the prototype kernel.
const THREADS: usize = 256;

/// The `one` argument of every arithmetic kernel: passed at launch so the compiler cannot fold
/// it, which keeps products from fusing into multiply-adds (see `mul`).
const ONE: f64 = 1.0;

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

/// `a * b` rounded on its own before any addition uses it.
///
/// GPU compilers fuse a multiply that feeds an add into one fused multiply-add (NVRTC does it
/// by default, Vulkan drivers may), which rounds once instead of twice and makes results differ
/// from the CPU reference. Multiplying the product by `one` — a kernel argument that is always
/// `1.0` but unknown to the compiler — makes the add consume a multiply by `one` instead of
/// `a * b`. Fusing that multiply is harmless: `p * 1 + c` rounds exactly like `p + c`. Every
/// floating-point product that can reach an addition or subtraction goes through this helper,
/// so every kernel writes the same bits as [`crate::cpu`].
#[cube]
fn mul(a: f64, b: f64, one: f64) -> f64 {
    a * b * one
}

#[cube(launch_unchecked)]
fn k_transform_points(m: &[f64], p: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        let px = mul(m[0], x, one) + mul(m[1], y, one) + mul(m[2], z, one) + m[3];
        let py = mul(m[4], x, one) + mul(m[5], y, one) + mul(m[6], z, one) + m[7];
        let pz = mul(m[8], x, one) + mul(m[9], y, one) + mul(m[10], z, one) + m[11];
        let w = mul(m[12], x, one) + mul(m[13], y, one) + mul(m[14], z, one) + m[15];
        let r = 1.0 / w;
        out[3 * i] = px * r;
        out[3 * i + 1] = py * r;
        out[3 * i + 2] = pz * r;
    }
}

#[cube(launch_unchecked)]
fn k_transform_points_multi(m: &[f64], p: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 16 * i;
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        let px = mul(m[o], x, one) + mul(m[o + 1], y, one) + mul(m[o + 2], z, one) + m[o + 3];
        let py = mul(m[o + 4], x, one) + mul(m[o + 5], y, one) + mul(m[o + 6], z, one) + m[o + 7];
        let pz = mul(m[o + 8], x, one) + mul(m[o + 9], y, one) + mul(m[o + 10], z, one) + m[o + 11];
        let w =
            mul(m[o + 12], x, one) + mul(m[o + 13], y, one) + mul(m[o + 14], z, one) + m[o + 15];
        let r = 1.0 / w;
        out[3 * i] = px * r;
        out[3 * i + 1] = py * r;
        out[3 * i + 2] = pz * r;
    }
}

#[cube(launch_unchecked)]
fn k_transform_vectors(m: &[f64], p: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        out[3 * i] = mul(m[0], x, one) + mul(m[1], y, one) + mul(m[2], z, one);
        out[3 * i + 1] = mul(m[4], x, one) + mul(m[5], y, one) + mul(m[6], z, one);
        out[3 * i + 2] = mul(m[8], x, one) + mul(m[9], y, one) + mul(m[10], z, one);
    }
}

#[cube(launch_unchecked)]
fn k_transform_vectors_multi(m: &[f64], p: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 16 * i;
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        out[3 * i] = mul(m[o], x, one) + mul(m[o + 1], y, one) + mul(m[o + 2], z, one);
        out[3 * i + 1] = mul(m[o + 4], x, one) + mul(m[o + 5], y, one) + mul(m[o + 6], z, one);
        out[3 * i + 2] = mul(m[o + 8], x, one) + mul(m[o + 9], y, one) + mul(m[o + 10], z, one);
    }
}

#[cube(launch_unchecked)]
fn k_dot(a: &[f64], b: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        out[i] = mul(a[3 * i], b[3 * i], one)
            + mul(a[3 * i + 1], b[3 * i + 1], one)
            + mul(a[3 * i + 2], b[3 * i + 2], one);
    }
}

#[cube(launch_unchecked)]
fn k_cross(a: &[f64], b: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let ax = a[3 * i];
        let ay = a[3 * i + 1];
        let az = a[3 * i + 2];
        let bx = b[3 * i];
        let by = b[3 * i + 1];
        let bz = b[3 * i + 2];
        out[3 * i] = mul(ay, bz, one) - mul(az, by, one);
        out[3 * i + 1] = mul(az, bx, one) - mul(ax, bz, one);
        out[3 * i + 2] = mul(ax, by, one) - mul(ay, bx, one);
    }
}

#[cube(launch_unchecked)]
fn k_normalize(p: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        let len = (mul(x, x, one) + mul(y, y, one) + mul(z, z, one)).sqrt();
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
fn k_lengths(p: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let x = p[3 * i];
        let y = p[3 * i + 1];
        let z = p[3 * i + 2];
        out[i] = (mul(x, x, one) + mul(y, y, one) + mul(z, z, one)).sqrt();
    }
}

#[cube(launch_unchecked)]
fn k_matmul3(a: &[f64], b: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 9 * i;
        for r in 0..3 {
            for c in 0..3 {
                out[o + r * 3 + c] = mul(a[o + r * 3], b[o + c], one)
                    + mul(a[o + r * 3 + 1], b[o + 3 + c], one)
                    + mul(a[o + r * 3 + 2], b[o + 6 + c], one);
            }
        }
    }
}

#[cube(launch_unchecked)]
fn k_matmul4(a: &[f64], b: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 16 * i;
        for r in 0..4 {
            for c in 0..4 {
                out[o + r * 4 + c] = mul(a[o + r * 4], b[o + c], one)
                    + mul(a[o + r * 4 + 1], b[o + 4 + c], one)
                    + mul(a[o + r * 4 + 2], b[o + 8 + c], one)
                    + mul(a[o + r * 4 + 3], b[o + 12 + c], one);
            }
        }
    }
}

#[cube(launch_unchecked)]
fn k_gemm(a: &[f64], b: &[f64], out: &mut [f64], total: usize, n: usize, k: usize, one: f64) {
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
            acc += mul(
                a[(row * (k as u64) + (p as u64)) as usize],
                b[((p as u64) * (n as u64) + col) as usize],
                one,
            );
        }
        out[i] = acc;
    }
}

#[cube(launch_unchecked)]
fn k_det3(m: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 9 * i;
        out[i] = mul(
            m[o],
            mul(m[o + 4], m[o + 8], one) - mul(m[o + 5], m[o + 7], one),
            one,
        ) - mul(
            m[o + 1],
            mul(m[o + 3], m[o + 8], one) - mul(m[o + 5], m[o + 6], one),
            one,
        ) + mul(
            m[o + 2],
            mul(m[o + 3], m[o + 7], one) - mul(m[o + 4], m[o + 6], one),
            one,
        );
    }
}

#[cube(launch_unchecked)]
fn k_det4(m: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 16 * i;
        let s0 = mul(m[o], m[o + 5], one) - mul(m[o + 4], m[o + 1], one);
        let s1 = mul(m[o], m[o + 6], one) - mul(m[o + 4], m[o + 2], one);
        let s2 = mul(m[o], m[o + 7], one) - mul(m[o + 4], m[o + 3], one);
        let s3 = mul(m[o + 1], m[o + 6], one) - mul(m[o + 5], m[o + 2], one);
        let s4 = mul(m[o + 1], m[o + 7], one) - mul(m[o + 5], m[o + 3], one);
        let s5 = mul(m[o + 2], m[o + 7], one) - mul(m[o + 6], m[o + 3], one);
        let c0 = mul(m[o + 8], m[o + 13], one) - mul(m[o + 12], m[o + 9], one);
        let c1 = mul(m[o + 8], m[o + 14], one) - mul(m[o + 12], m[o + 10], one);
        let c2 = mul(m[o + 8], m[o + 15], one) - mul(m[o + 12], m[o + 11], one);
        let c3 = mul(m[o + 9], m[o + 14], one) - mul(m[o + 13], m[o + 10], one);
        let c4 = mul(m[o + 9], m[o + 15], one) - mul(m[o + 13], m[o + 11], one);
        let c5 = mul(m[o + 10], m[o + 15], one) - mul(m[o + 14], m[o + 11], one);
        out[i] = mul(s0, c5, one) - mul(s1, c4, one) + mul(s2, c3, one) + mul(s3, c2, one)
            - mul(s4, c1, one)
            + mul(s5, c0, one);
    }
}

/// Batch 3×3 inverse, mirroring [`crate::cpu::inverse3`] (and `cw-math`) cell for cell.
#[cube(launch_unchecked)]
fn k_inverse3(m: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 9 * i;
        let m00 = m[o];
        let m01 = m[o + 1];
        let m02 = m[o + 2];
        let m10 = m[o + 3];
        let m11 = m[o + 4];
        let m12 = m[o + 5];
        let m20 = m[o + 6];
        let m21 = m[o + 7];
        let m22 = m[o + 8];
        let a = mul(m11, m22, one) - mul(m12, m21, one);
        let b = mul(m10, m22, one) - mul(m20, m12, one);
        let c = mul(m10, m21, one) - mul(m20, m11, one);
        let r = 1.0 / ((mul(a, m00, one) - mul(b, m01, one)) + mul(c, m02, one));
        out[o] = r * a;
        out[o + 1] = (-(mul(m01, m22, one) - mul(m02, m21, one))) * r;
        out[o + 2] = (mul(m01, m12, one) - mul(m02, m11, one)) * r;
        out[o + 3] = (-b) * r;
        out[o + 4] = (mul(m00, m22, one) - mul(m02, m20, one)) * r;
        out[o + 5] = (-(mul(m00, m12, one) - mul(m02, m10, one))) * r;
        out[o + 6] = r * c;
        out[o + 7] = (-(mul(m00, m21, one) - mul(m01, m20, one))) * r;
        out[o + 8] = (mul(m00, m11, one) - mul(m01, m10, one)) * r;
    }
}

/// Batch 4×4 inverse, mirroring [`crate::cpu::inverse4`] (and `cw-math`) cell for cell: the
/// affine closed form when the bottom row is within 1e-10 of `(0, 0, 0, 1)`, else Gauss-Jordan
/// elimination with partial pivoting.
#[cube(launch_unchecked)]
fn k_inverse4(m: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let o = 16 * i;
        let affine = f64::abs(m[o + 12]) <= 1e-10
            && f64::abs(m[o + 13]) <= 1e-10
            && f64::abs(m[o + 14]) <= 1e-10
            && f64::abs(1.0 - m[o + 15]) <= 1e-10;
        if affine {
            let m00 = m[o];
            let m01 = m[o + 1];
            let m02 = m[o + 2];
            let m03 = m[o + 3];
            let m10 = m[o + 4];
            let m11 = m[o + 5];
            let m12 = m[o + 6];
            let m13 = m[o + 7];
            let m20 = m[o + 8];
            let m21 = m[o + 9];
            let m22 = m[o + 10];
            let m23 = m[o + 11];
            let a = mul(m11, m22, one) - mul(m21, m12, one);
            let b = mul(m01, m22, one) - mul(m21, m02, one);
            let c = mul(m01, m12, one) - mul(m11, m02, one);
            let d = mul(m10, m22, one) - mul(m20, m12, one);
            let e = mul(m00, m22, one) - mul(m20, m02, one);
            let f = mul(m00, m12, one) - mul(m10, m02, one);
            let g = mul(m10, m21, one) - mul(m11, m20, one);
            let h = mul(m00, m21, one) - mul(m20, m01, one);
            let k = mul(m00, m11, one) - mul(m10, m01, one);
            let r = 1.0 / ((mul(a, m00, one) - mul(b, m10, one)) + mul(c, m20, one));
            out[o] = r * a;
            out[o + 1] = (-b) * r;
            out[o + 2] = r * c;
            out[o + 3] = ((mul(b, m13, one) - mul(a, m03, one)) - mul(c, m23, one)) * r;
            out[o + 4] = (-d) * r;
            out[o + 5] = r * e;
            out[o + 6] = (-f) * r;
            out[o + 7] = ((mul(d, m03, one) - mul(e, m13, one)) + mul(f, m23, one)) * r;
            out[o + 8] = r * g;
            out[o + 9] = (-h) * r;
            out[o + 10] = r * k;
            out[o + 11] = ((mul(h, m13, one) - mul(g, m03, one)) - mul(k, m23, one)) * r;
            out[o + 12] = 0.0;
            out[o + 13] = 0.0;
            out[o + 14] = 0.0;
            out[o + 15] = 1.0;
        } else {
            let mut a = Array::<f64>::new(16usize);
            let mut r = Array::<f64>::new(16usize);
            for j in 0..16usize {
                a[j] = m[o + j];
                r[j] = 0.0;
            }
            r[0] = 1.0;
            r[5] = 1.0;
            r[10] = 1.0;
            r[15] = 1.0;
            for k in 0..4usize {
                let mut p = k;
                for i2 in k + 1..4usize {
                    // A strictly larger magnitude takes the pivot, and so does a NaN (on either
                    // side); the NaN tests are explicit because a GPU compiler may assume
                    // ordered comparisons never meet one.
                    let x = f64::abs(a[4 * i2 + k]);
                    let y = f64::abs(a[4 * p + k]);
                    if x > y || x.is_nan() || y.is_nan() {
                        p = i2;
                    }
                }
                if p != k {
                    for j in 0..4usize {
                        let ta = a[4 * k + j];
                        a[4 * k + j] = a[4 * p + j];
                        a[4 * p + j] = ta;
                        let tr = r[4 * k + j];
                        r[4 * k + j] = r[4 * p + j];
                        r[4 * p + j] = tr;
                    }
                }
                let d = 1.0 / a[4 * k + k];
                for j in k + 1..4usize {
                    a[4 * k + j] = mul(a[4 * k + j], d, one);
                }
                for j in 0..4usize {
                    r[4 * k + j] = mul(r[4 * k + j], d, one);
                }
                for i2 in 0..4usize {
                    if i2 != k {
                        let f = a[4 * i2 + k];
                        if f64::abs(f) > 1e-10 {
                            for j in k + 1..4usize {
                                a[4 * i2 + j] = a[4 * i2 + j] - mul(a[4 * k + j], f, one);
                            }
                            for j in 0..4usize {
                                r[4 * i2 + j] = r[4 * i2 + j] - mul(f, r[4 * k + j], one);
                            }
                        }
                    }
                }
            }
            for j in 0..16usize {
                out[o + j] = r[j];
            }
        }
    }
}

#[cube(launch_unchecked)]
fn k_pair_distances(a: &[f64], b: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let dx = b[3 * i] - a[3 * i];
        let dy = b[3 * i + 1] - a[3 * i + 1];
        let dz = b[3 * i + 2] - a[3 * i + 2];
        out[i] = (mul(dx, dx, one) + mul(dy, dy, one) + mul(dz, dz, one)).sqrt();
    }
}

/// Squared pair distances for the minimum-distance reduction. A NaN squared distance at any
/// index but 0 is stored as `+inf`: the CPU fold never lets a NaN candidate replace its running
/// winner, and in the tree reduction a NaN would otherwise block a finite value paired with it.
/// As `+inf` it loses to every finite value and ties with a real `+inf` resolve to the smaller
/// index; it can only win when pair 0 is itself `+inf`, and then pair 0 wins the tie. A NaN at
/// index 0 is kept: it is the CPU fold's seed, sits leftmost in every reduction step and is
/// never displaced.
#[cube(launch_unchecked)]
fn k_pair_distance_squared(a: &[f64], b: &[f64], out: &mut [f64], n: usize, one: f64) {
    let i = ABSOLUTE_POS;
    if i < n {
        let dx = b[3 * i] - a[3 * i];
        let dy = b[3 * i + 1] - a[3 * i + 1];
        let dz = b[3 * i + 2] - a[3 * i + 2];
        let sq = mul(dx, dx, one) + mul(dy, dy, one) + mul(dz, dz, one);
        if i > 0 && sq.is_nan() {
            out[i] = f64::INFINITY;
        } else {
            out[i] = sq;
        }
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
            // exactly the CPU `pick` rule. The only NaN that reaches the reduction is pair 0's
            // (see `k_pair_distance_squared`); it always sits leftmost and both comparisons
            // against it are false, so it is never displaced, matching the CPU fold's seed.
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
    one: f64,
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
                    out[base + r] = saved + mul(right[r + 1], temp, one);
                    saved = mul(left[j - r], temp, one);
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
                    ndu[r * 26 + j] = saved + mul(right[r + 1], temp, one);
                    saved = mul(left[j - r], temp, one);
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
                        d = mul(a[s2 * 26], ndu[rk * 26 + pk], one);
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
                        d += mul(a[s2 * 26 + j], ndu[idx * 26 + pk], one);
                    }
                    if r <= pk {
                        a[s2 * 26 + k] = -a[s1 * 26 + k - 1] / ndu[(pk + 1) * 26 + r];
                        d += mul(a[s2 * 26 + k], ndu[r * 26 + pk], one);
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
            ONE,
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
            ONE,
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
            ONE,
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
            ONE,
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
            ONE,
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
            ONE,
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
            ONE,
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
            ONE,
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
            ONE,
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
            ONE,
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
            ONE,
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
            ONE,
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
            ONE,
        )
    };
    copy_out(client, oh, dst, "determinant4")
}

/// Launch the batch 3×3 inverse kernel on `client`.
///
/// Mirrors [`crate::cpu::inverse3`] bit for bit and, like it, never fails: a singular matrix
/// gives infinite or NaN cells. `client` may be shared across calls.
pub fn inverse3(client: &Client, mats: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
    assert_eq!(mats.len() % 9, 0, "inverse3: mats not a multiple of 9");
    assert_eq!(dst.len(), mats.len(), "inverse3: dst length differs");
    let n = mats.len() / 9;
    if n == 0 {
        return Ok(());
    }
    let mh = client.create_from_slice(f64::as_bytes(mats));
    let oh = client.empty(n * 9 * 8);
    unsafe {
        k_inverse3::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(mh, 9 * n),
            BufferArg::from_raw_parts(oh.clone(), 9 * n),
            n,
            ONE,
        )
    };
    copy_out(client, oh, dst, "inverse3")
}

/// Launch the batch 4×4 inverse kernel on `client`.
///
/// Mirrors [`crate::cpu::inverse4`] bit for bit and, like it, never fails: a singular matrix
/// gives infinite or NaN cells. `client` may be shared across calls.
pub fn inverse4(client: &Client, mats: &[f64], dst: &mut [f64]) -> Result<(), ComputeError> {
    assert_eq!(mats.len() % 16, 0, "inverse4: mats not a multiple of 16");
    assert_eq!(dst.len(), mats.len(), "inverse4: dst length differs");
    let n = mats.len() / 16;
    if n == 0 {
        return Ok(());
    }
    let mh = client.create_from_slice(f64::as_bytes(mats));
    let oh = client.empty(n * 16 * 8);
    unsafe {
        k_inverse4::launch_unchecked(
            client,
            grid(n),
            dim(),
            BufferArg::from_raw_parts(mh, 16 * n),
            BufferArg::from_raw_parts(oh.clone(), 16 * n),
            n,
            ONE,
        )
    };
    copy_out(client, oh, dst, "inverse4")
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
            ONE,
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
            ONE,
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
            ONE,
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
