//! CPU reference implementation of every kernel in this crate.
//!
//! Conventions (identical on every backend):
//!
//! - Points and vectors are packed `[x, y, z]` triples; `n` of them are `3n` f64s.
//! - 4×4 matrices are row-major (`m[row * 4 + col]`), column-vector convention (`p' = M · p`),
//!   translation in the last column; `n` of them are `16n` f64s.
//! - 3×3 matrices (2D homogeneous) are row-major; `n` of them are `9n` f64s.
//! - A point transform multiplies by the reciprocal of the homogeneous coordinate `w`, always
//!   (no guard for `w = 0`); a vector transform uses the linear part only.
//! - Determinants are the full 3×3 and 4×4 determinants, and inversion is the cofactor
//!   inverse; a matrix is singular when `|det| <= 1e-12` or the determinant is not finite.
//!
//! The transforms, products and vector kernels mirror `cw-math` cell for cell, so the CPU
//! reference and `cw-math` agree bit-for-bit on the same inputs. The determinant and inverse
//! kernels are this crate's own batch linear algebra: `cw-math`'s matrix types report the
//! upper-left block determinant and always invert, so a batch that needs a singularity guard
//! uses these kernels. Loops are written for autovectorization; batches at or above
//! [`SERIAL_MAX`] elements split across rayon workers.

use rayon::prelude::*;

use crate::error::ComputeError;

/// Determinant magnitude at or below which a matrix counts as singular in [`inverse3`] and
/// [`inverse4`].
pub const SINGULAR_DETERMINANT_TOLERANCE: f64 = 1e-12;

/// Vector length at or below which [`normalize`] leaves a vector unchanged, mirroring
/// `cw_math::Tolerance::GLOBAL.equal_vector`.
pub const ZERO_LENGTH_TOLERANCE: f64 = 1e-12;

/// Batch sizes below this run serially (rayon dispatch overhead dominates below it).
const SERIAL_MAX: usize = 4096;

/// True when a determinant makes a matrix non-invertible: `|det| <= 1e-12`, NaN or infinite.
#[inline]
fn is_singular(det: f64) -> bool {
    !det.is_finite() || det.abs() <= SINGULAR_DETERMINANT_TOLERANCE
}

/// Interior-mutability wrapper letting the rayon branch call the `FnMut` work closure through
/// a shared reference: `rayon::for_each` requires an `Fn` closure, and a plain `&mut` capture
/// would only be `FnMut`. `Sync` when the closure is `Sync`.
struct SharedWork<F>(std::cell::UnsafeCell<F>);
unsafe impl<F: Sync> Sync for SharedWork<F> {}
unsafe impl<F: Send> Send for SharedWork<F> {}

/// Run `work(i)` for `i in 0..n`, serially below [`SERIAL_MAX`] and on rayon workers above.
fn parallel_for(n: usize, mut work: impl FnMut(usize) + Sync + Send) {
    if n < SERIAL_MAX {
        for i in 0..n {
            work(i);
        }
    } else {
        let shared = SharedWork(std::cell::UnsafeCell::new(&mut work));
        // Shadow with a shared reference so the per-item closure captures `&SharedWork`
        // (which is `Sync`) rather than the raw `UnsafeCell` field (which is `!Sync`).
        let shared = &shared;
        (0..n).into_par_iter().for_each(|i| {
            // SAFETY:
            // 1. `for_each` visits each `i` in `0..n` exactly once, and each visit runs to
            //    completion before the enclosing `for_each` joins, so every deref below
            //    happens-before the serial reads of `dst`/flags after the call.
            // 2. `shared.0.get()` yields the same `*mut F` to every worker; the call
            //    `(*ptr)(i)` auto-reborrows it to a short-lived `&mut F` that lives only for
            //    the duration of one `work(i)` invocation. Two workers therefore hold two
            //    distinct `&mut F` reborrows of the same raw pointer at once. This is sound
            //    under Stacked Borrows because each reborrow is derived fresh from the raw
            //    pointer (raw pointers may be reborrowed repeatedly) and the reborrows do
            //    not write through `F` itself: the closure body only *reads* its captured
            //    `&`/`&mut` slice pointers/lengths, so no worker observes another's
            //    intermediate `F` state.
            // 3. Every caller maps index `i` to a fixed-size, pairwise-disjoint output
            //    region (e.g. `dst[k*i .. k*(i+1)]`), so the `&mut` slice reborrows derived
            //    inside `work(i)` never overlap between concurrent calls; writes to disjoint
            //    sub-slices of the same allocation are sound (the `split_at_mut` contract).
            // 4. `SharedWork<F>: Sync` requires `F: Sync`, satisfied by all callers (their
            //    captures are shared references to slices/vectors, which are `Sync`).
            unsafe { (*shared.0.get())(i) };
        });
    }
}

/// Transform `src` points by one 4×4 matrix `m` into `dst` (row-major, column-vector
/// convention), multiplied by `1 / w` from the bottom row.
///
/// # Panics
/// When `src` is not a multiple of 3 long or `dst` is not the same length as `src`.
pub fn transform_points(m: &[f64; 16], src: &[f64], dst: &mut [f64]) {
    assert_eq!(
        src.len() % 3,
        0,
        "transform_points: src not a multiple of 3"
    );
    assert_eq!(dst.len(), src.len(), "transform_points: dst length differs");
    let n = src.len() / 3;
    parallel_for(n, |i| {
        let (x, y, z) = (src[3 * i], src[3 * i + 1], src[3 * i + 2]);
        let px = m[0] * x + m[1] * y + m[2] * z + m[3];
        let py = m[4] * x + m[5] * y + m[6] * z + m[7];
        let pz = m[8] * x + m[9] * y + m[10] * z + m[11];
        let w = m[12] * x + m[13] * y + m[14] * z + m[15];
        let r = 1.0 / w;
        dst[3 * i] = px * r;
        dst[3 * i + 1] = py * r;
        dst[3 * i + 2] = pz * r;
    });
}

/// Transform each point of `src` by its own matrix from `mats` (`16n` cells, matrix `i` at
/// `mats[16 * i..]`) into `dst`, multiplied by `1 / w` from each bottom row.
///
/// # Panics
/// When `src` is not a multiple of 3 long, `mats` is not a multiple of 16 long, the counts
/// differ, or `dst` is not the same length as `src`.
pub fn transform_points_multi(mats: &[f64], src: &[f64], dst: &mut [f64]) {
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
    parallel_for(n, |i| {
        let m = &mats[16 * i..];
        let (x, y, z) = (src[3 * i], src[3 * i + 1], src[3 * i + 2]);
        let px = m[0] * x + m[1] * y + m[2] * z + m[3];
        let py = m[4] * x + m[5] * y + m[6] * z + m[7];
        let pz = m[8] * x + m[9] * y + m[10] * z + m[11];
        let w = m[12] * x + m[13] * y + m[14] * z + m[15];
        let r = 1.0 / w;
        dst[3 * i] = px * r;
        dst[3 * i + 1] = py * r;
        dst[3 * i + 2] = pz * r;
    });
}

/// Transform `src` vectors by one 4×4 matrix `m`, using the linear (upper-left 3×3) part only;
/// translation and the bottom row are ignored.
///
/// # Panics
/// When `src` is not a multiple of 3 long or `dst` is not the same length as `src`.
pub fn transform_vectors(m: &[f64; 16], src: &[f64], dst: &mut [f64]) {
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
    parallel_for(n, |i| {
        let (x, y, z) = (src[3 * i], src[3 * i + 1], src[3 * i + 2]);
        dst[3 * i] = m[0] * x + m[1] * y + m[2] * z;
        dst[3 * i + 1] = m[4] * x + m[5] * y + m[6] * z;
        dst[3 * i + 2] = m[8] * x + m[9] * y + m[10] * z;
    });
}

/// Transform each vector of `src` by its own matrix from `mats` (`16n` cells), linear part
/// only.
///
/// # Panics
/// When `src` is not a multiple of 3 long, `mats` is not a multiple of 16 long, the counts
/// differ, or `dst` is not the same length as `src`.
pub fn transform_vectors_multi(mats: &[f64], src: &[f64], dst: &mut [f64]) {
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
    parallel_for(n, |i| {
        let m = &mats[16 * i..];
        let (x, y, z) = (src[3 * i], src[3 * i + 1], src[3 * i + 2]);
        dst[3 * i] = m[0] * x + m[1] * y + m[2] * z;
        dst[3 * i + 1] = m[4] * x + m[5] * y + m[6] * z;
        dst[3 * i + 2] = m[8] * x + m[9] * y + m[10] * z;
    });
}

/// Dot product of `n` pairs of 3D vectors: `dst[i] = aᵢ · bᵢ`.
///
/// # Panics
/// When `a` and `b` are not multiples of 3 long, their lengths differ, or `dst` is not `n`
/// long.
pub fn dot(a: &[f64], b: &[f64], dst: &mut [f64]) {
    assert_eq!(a.len() % 3, 0, "dot: a not a multiple of 3");
    assert_eq!(a.len(), b.len(), "dot: a and b lengths differ");
    assert_eq!(
        dst.len(),
        a.len() / 3,
        "dot: dst must hold one scalar per pair"
    );
    let n = a.len() / 3;
    parallel_for(n, |i| {
        dst[i] = a[3 * i] * b[3 * i] + a[3 * i + 1] * b[3 * i + 1] + a[3 * i + 2] * b[3 * i + 2];
    });
}

/// Cross product of `n` pairs of 3D vectors: `dst[i] = aᵢ × bᵢ`.
///
/// # Panics
/// When `a` and `b` are not multiples of 3 long, their lengths differ, or `dst` is not the
/// same length as `a`.
pub fn cross(a: &[f64], b: &[f64], dst: &mut [f64]) {
    assert_eq!(a.len() % 3, 0, "cross: a not a multiple of 3");
    assert_eq!(a.len(), b.len(), "cross: a and b lengths differ");
    assert_eq!(dst.len(), a.len(), "cross: dst length differs");
    let n = a.len() / 3;
    parallel_for(n, |i| {
        let (ax, ay, az) = (a[3 * i], a[3 * i + 1], a[3 * i + 2]);
        let (bx, by, bz) = (b[3 * i], b[3 * i + 1], b[3 * i + 2]);
        dst[3 * i] = ay * bz - az * by;
        dst[3 * i + 1] = az * bx - ax * bz;
        dst[3 * i + 2] = ax * by - ay * bx;
    });
}

/// Normalize `src` vectors into `dst`: scale by `1 / length` when the length is strictly
/// greater than [`ZERO_LENGTH_TOLERANCE`], otherwise leave unchanged (never fails).
///
/// # Panics
/// When `src` is not a multiple of 3 long or `dst` is not the same length as `src`.
pub fn normalize(src: &[f64], dst: &mut [f64]) {
    assert_eq!(src.len() % 3, 0, "normalize: src not a multiple of 3");
    assert_eq!(dst.len(), src.len(), "normalize: dst length differs");
    let n = src.len() / 3;
    parallel_for(n, |i| {
        let (x, y, z) = (src[3 * i], src[3 * i + 1], src[3 * i + 2]);
        let len = (x * x + y * y + z * z).sqrt();
        if len > ZERO_LENGTH_TOLERANCE {
            let s = 1.0 / len;
            dst[3 * i] = x * s;
            dst[3 * i + 1] = y * s;
            dst[3 * i + 2] = z * s;
        } else {
            dst[3 * i] = x;
            dst[3 * i + 1] = y;
            dst[3 * i + 2] = z;
        }
    });
}

/// Euclidean length of `n` 3D vectors: `dst[i] = |srcᵢ|`.
///
/// # Panics
/// When `src` is not a multiple of 3 long or `dst` is not `n` long.
pub fn lengths(src: &[f64], dst: &mut [f64]) {
    assert_eq!(src.len() % 3, 0, "lengths: src not a multiple of 3");
    assert_eq!(
        dst.len(),
        src.len() / 3,
        "lengths: dst must hold one scalar per vector"
    );
    let n = src.len() / 3;
    parallel_for(n, |i| {
        let (x, y, z) = (src[3 * i], src[3 * i + 1], src[3 * i + 2]);
        dst[i] = (x * x + y * y + z * z).sqrt();
    });
}

/// Batch 3×3 matrix multiply: `dst[i] = a[i] · b[i]` (row-major, 9 cells each).
///
/// # Panics
/// When `a`, `b` are not multiples of 9 long, their lengths differ, or `dst` differs.
pub fn matmul3(a: &[f64], b: &[f64], dst: &mut [f64]) {
    assert_eq!(a.len() % 9, 0, "matmul3: a not a multiple of 9");
    assert_eq!(a.len(), b.len(), "matmul3: a and b lengths differ");
    assert_eq!(dst.len(), a.len(), "matmul3: dst length differs");
    let n = a.len() / 9;
    parallel_for(n, |i| {
        let (a, b, c) = (
            &a[9 * i..9 * i + 9],
            &b[9 * i..9 * i + 9],
            &mut dst[9 * i..9 * i + 9],
        );
        for r in 0..3 {
            for col in 0..3 {
                c[r * 3 + col] =
                    a[r * 3] * b[col] + a[r * 3 + 1] * b[3 + col] + a[r * 3 + 2] * b[6 + col];
            }
        }
    });
}

/// Batch 4×4 matrix multiply: `dst[i] = a[i] · b[i]` (row-major, 16 cells each).
///
/// # Panics
/// When `a`, `b` are not multiples of 16 long, their lengths differ, or `dst` differs.
pub fn matmul4(a: &[f64], b: &[f64], dst: &mut [f64]) {
    assert_eq!(a.len() % 16, 0, "matmul4: a not a multiple of 16");
    assert_eq!(a.len(), b.len(), "matmul4: a and b lengths differ");
    assert_eq!(dst.len(), a.len(), "matmul4: dst length differs");
    let n = a.len() / 16;
    parallel_for(n, |i| {
        let (a, b, c) = (
            &a[16 * i..16 * i + 16],
            &b[16 * i..16 * i + 16],
            &mut dst[16 * i..16 * i + 16],
        );
        for r in 0..4 {
            for col in 0..4 {
                c[r * 4 + col] = a[r * 4] * b[col]
                    + a[r * 4 + 1] * b[4 + col]
                    + a[r * 4 + 2] * b[8 + col]
                    + a[r * 4 + 3] * b[12 + col];
            }
        }
    });
}

/// General matrix multiply `C = A · B` for row-major matrices: `A` is `m × k`, `B` is `k × n`,
/// `C` is `m × n` (`m * n` cells). Inner loop in `k` order with contiguous `B` rows and `C`
/// rows, which autovectorizes; rows split across rayon workers for large `m`.
///
/// # Panics
/// When `a.len() != m * k`, `b.len() != k * n` or `dst.len() != m * n`, or when a dimension
/// product overflows `usize`. A zero-width result (`n == 0`) is valid and computes nothing.
pub fn gemm(a: &[f64], b: &[f64], dst: &mut [f64], m: usize, n: usize, k: usize) {
    // Checked products: a wrapped `m * k` could equal `a.len()` by coincidence and pass the
    // checks below, leaving the inner loops reading cells no slice actually covers.
    let mk = m.checked_mul(k).expect("gemm: dimensions overflow");
    let kn = k.checked_mul(n).expect("gemm: dimensions overflow");
    let mn = m.checked_mul(n).expect("gemm: dimensions overflow");
    assert_eq!(a.len(), mk, "gemm: a length must be m * k");
    assert_eq!(b.len(), kn, "gemm: b length must be k * n");
    assert_eq!(dst.len(), mn, "gemm: dst length must be m * n");
    if n == 0 {
        // Zero-width result: nothing to compute, and `par_chunks_mut(0)` would panic.
        return;
    }
    if m < SERIAL_MAX {
        for i in 0..m {
            gemm_row(a, b, &mut dst[i * n..(i + 1) * n], i, k);
        }
    } else {
        dst.par_chunks_mut(n)
            .enumerate()
            .for_each(|(i, row)| gemm_row(a, b, row, i, k));
    }
}

fn gemm_row(a: &[f64], b: &[f64], row: &mut [f64], i: usize, k: usize) {
    let n = row.len();
    for j in 0..n {
        let mut acc = 0.0;
        for p in 0..k {
            acc += a[i * k + p] * b[p * n + j];
        }
        row[j] = acc;
    }
}

/// Determinant of `n` 3×3 matrices (row-major, 9 cells each) into `dst` (`n` scalars).
///
/// # Panics
/// When `mats` is not a multiple of 9 long or `dst` is not `n` long.
pub fn determinant3(mats: &[f64], dst: &mut [f64]) {
    assert_eq!(mats.len() % 9, 0, "determinant3: mats not a multiple of 9");
    assert_eq!(
        dst.len(),
        mats.len() / 9,
        "determinant3: dst must hold one scalar per matrix"
    );
    let n = mats.len() / 9;
    parallel_for(n, |i| {
        let a = &mats[9 * i..9 * i + 9];
        dst[i] = a[0] * (a[4] * a[8] - a[5] * a[7]) - a[1] * (a[3] * a[8] - a[5] * a[6])
            + a[2] * (a[3] * a[7] - a[4] * a[6]);
    });
}

/// Determinant of `n` 4×4 matrices (row-major, 16 cells each) into `dst` (`n` scalars), using
/// the 2×2 sub-determinant expansion (the full determinant).
///
/// # Panics
/// When `mats` is not a multiple of 16 long or `dst` is not `n` long.
pub fn determinant4(mats: &[f64], dst: &mut [f64]) {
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
    parallel_for(n, |i| {
        let a = &mats[16 * i..16 * i + 16];
        let s = [
            a[0] * a[5] - a[4] * a[1],
            a[0] * a[6] - a[4] * a[2],
            a[0] * a[7] - a[4] * a[3],
            a[1] * a[6] - a[5] * a[2],
            a[1] * a[7] - a[5] * a[3],
            a[2] * a[7] - a[6] * a[3],
        ];
        let c = [
            a[8] * a[13] - a[12] * a[9],
            a[8] * a[14] - a[12] * a[10],
            a[8] * a[15] - a[12] * a[11],
            a[9] * a[14] - a[13] * a[10],
            a[9] * a[15] - a[13] * a[11],
            a[10] * a[15] - a[14] * a[11],
        ];
        dst[i] = s[0] * c[5] - s[1] * c[4] + s[2] * c[3] + s[3] * c[2] - s[4] * c[1] + s[5] * c[0];
    });
}

/// Cofactor inverse of `n` 3×3 matrices (row-major) into `dst`.
///
/// Returns the indices of the singular matrices (`|det| <= 1e-12` or non-finite); the `dst`
/// cells of singular matrices are left untouched.
///
/// # Panics
/// When `mats` is not a multiple of 9 long or `dst` differs in length.
pub fn inverse3(mats: &[f64], dst: &mut [f64]) -> Vec<usize> {
    assert_eq!(mats.len() % 9, 0, "inverse3: mats not a multiple of 9");
    assert_eq!(dst.len(), mats.len(), "inverse3: dst length differs");
    let n = mats.len() / 9;
    let mut flags = vec![false; n];
    parallel_for(n, |i| {
        let a = &mats[9 * i..9 * i + 9];
        let c = &mut dst[9 * i..9 * i + 9];
        let c00 = a[4] * a[8] - a[5] * a[7];
        let c01 = a[5] * a[6] - a[3] * a[8];
        let c02 = a[3] * a[7] - a[4] * a[6];
        let det = a[0] * c00 + a[1] * c01 + a[2] * c02;
        if is_singular(det) {
            flags[i] = true;
            return;
        }
        let k = 1.0 / det;
        c[0] = c00 * k;
        c[1] = (a[2] * a[7] - a[1] * a[8]) * k;
        c[2] = (a[1] * a[5] - a[2] * a[4]) * k;
        c[3] = c01 * k;
        c[4] = (a[0] * a[8] - a[2] * a[6]) * k;
        c[5] = (a[2] * a[3] - a[0] * a[5]) * k;
        c[6] = c02 * k;
        c[7] = (a[1] * a[6] - a[0] * a[7]) * k;
        c[8] = (a[0] * a[4] - a[1] * a[3]) * k;
    });
    (0..n).filter(|&i| flags[i]).collect()
}

/// Cofactor inverse of `n` 4×4 matrices (row-major) into `dst`, using the same sub-determinant
/// expansion as [`determinant4`].
///
/// Returns the indices of the singular matrices (`|det| <= 1e-12` or non-finite); the `dst`
/// cells of singular matrices are left untouched.
///
/// # Panics
/// When `mats` is not a multiple of 16 long or `dst` differs in length.
pub fn inverse4(mats: &[f64], dst: &mut [f64]) -> Vec<usize> {
    assert_eq!(mats.len() % 16, 0, "inverse4: mats not a multiple of 16");
    assert_eq!(dst.len(), mats.len(), "inverse4: dst length differs");
    let n = mats.len() / 16;
    let mut flags = vec![false; n];
    parallel_for(n, |i| {
        let a = &mats[16 * i..16 * i + 16];
        let c = &mut dst[16 * i..16 * i + 16];
        let s = [
            a[0] * a[5] - a[4] * a[1],
            a[0] * a[6] - a[4] * a[2],
            a[0] * a[7] - a[4] * a[3],
            a[1] * a[6] - a[5] * a[2],
            a[1] * a[7] - a[5] * a[3],
            a[2] * a[7] - a[6] * a[3],
        ];
        let t = [
            a[8] * a[13] - a[12] * a[9],
            a[8] * a[14] - a[12] * a[10],
            a[8] * a[15] - a[12] * a[11],
            a[9] * a[14] - a[13] * a[10],
            a[9] * a[15] - a[13] * a[11],
            a[10] * a[15] - a[14] * a[11],
        ];
        let det = s[0] * t[5] - s[1] * t[4] + s[2] * t[3] + s[3] * t[2] - s[4] * t[1] + s[5] * t[0];
        if is_singular(det) {
            flags[i] = true;
            return;
        }
        let k = 1.0 / det;
        c[0] = (a[5] * t[5] - a[6] * t[4] + a[7] * t[3]) * k;
        c[1] = (-a[1] * t[5] + a[2] * t[4] - a[3] * t[3]) * k;
        c[2] = (a[13] * s[5] - a[14] * s[4] + a[15] * s[3]) * k;
        c[3] = (-a[9] * s[5] + a[10] * s[4] - a[11] * s[3]) * k;
        c[4] = (-a[4] * t[5] + a[6] * t[2] - a[7] * t[1]) * k;
        c[5] = (a[0] * t[5] - a[2] * t[2] + a[3] * t[1]) * k;
        c[6] = (-a[12] * s[5] + a[14] * s[2] - a[15] * s[1]) * k;
        c[7] = (a[8] * s[5] - a[10] * s[2] + a[11] * s[1]) * k;
        c[8] = (a[4] * t[4] - a[5] * t[2] + a[7] * t[0]) * k;
        c[9] = (-a[0] * t[4] + a[1] * t[2] - a[3] * t[0]) * k;
        c[10] = (a[12] * s[4] - a[13] * s[2] + a[15] * s[0]) * k;
        c[11] = (-a[8] * s[4] + a[9] * s[2] - a[11] * s[0]) * k;
        c[12] = (-a[4] * t[3] + a[5] * t[1] - a[6] * t[0]) * k;
        c[13] = (a[0] * t[3] - a[1] * t[1] + a[2] * t[0]) * k;
        c[14] = (-a[12] * s[3] + a[13] * s[1] - a[14] * s[0]) * k;
        c[15] = (a[8] * s[3] - a[9] * s[1] + a[10] * s[0]) * k;
    });
    (0..n).filter(|&i| flags[i]).collect()
}

/// The result of [`min_distance`]: the smallest distance and the index of the pair achieving
/// it (smallest index wins ties).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MinPair {
    /// Index of the closest pair.
    pub index: usize,
    /// Its Euclidean distance.
    pub distance: f64,
}

/// Euclidean distance of `n` pairs of 3D points: `dst[i] = |bᵢ − aᵢ|`.
///
/// # Panics
/// When `a` and `b` are not multiples of 3 long, their lengths differ, or `dst` differs.
pub fn pair_distances(a: &[f64], b: &[f64], dst: &mut [f64]) {
    assert_eq!(a.len() % 3, 0, "pair_distances: a not a multiple of 3");
    assert_eq!(a.len(), b.len(), "pair_distances: a and b lengths differ");
    assert_eq!(
        dst.len(),
        a.len() / 3,
        "pair_distances: dst must hold one scalar per pair"
    );
    let n = a.len() / 3;
    parallel_for(n, |i| {
        let dx = b[3 * i] - a[3 * i];
        let dy = b[3 * i + 1] - a[3 * i + 1];
        let dz = b[3 * i + 2] - a[3 * i + 2];
        dst[i] = (dx * dx + dy * dy + dz * dz).sqrt();
    });
}

/// Minimum Euclidean distance over `n` pairs of 3D points and the index of the pair achieving
/// it (smallest index wins ties).
///
/// The running winner is seeded with pair 0 and replaced only by a strictly smaller squared
/// distance, so non-finite input is never rejected: a NaN candidate never wins, a NaN at pair 0
/// is never displaced (the result is index 0 with distance NaN), and when every squared
/// distance is infinite pair 0 wins with distance `inf`. The serial, rayon and GPU paths all
/// return the same pair.
///
/// # Errors
/// [`ComputeError::InvalidInput`] when the batch is empty.
///
/// # Panics
/// When `a` and `b` are not multiples of 3 long or their lengths differ.
pub fn min_distance(a: &[f64], b: &[f64]) -> Result<MinPair, ComputeError> {
    assert_eq!(a.len() % 3, 0, "min_distance: a not a multiple of 3");
    assert_eq!(a.len(), b.len(), "min_distance: a and b lengths differ");
    let n = a.len() / 3;
    if n == 0 {
        return Err(ComputeError::InvalidInput("min_distance: empty batch"));
    }
    let best = |i: usize| {
        let dx = b[3 * i] - a[3 * i];
        let dy = b[3 * i + 1] - a[3 * i + 1];
        let dz = b[3 * i + 2] - a[3 * i + 2];
        (dx * dx + dy * dy + dz * dz, i)
    };
    let pick = |acc: (f64, usize), cand: (f64, usize)| {
        if cand.0 < acc.0 || (cand.0 == acc.0 && cand.1 < acc.1) {
            cand
        } else {
            acc
        }
    };
    // Both paths seed from the first candidate, never from a sentinel: a sentinel would
    // survive when every squared distance is infinite (no candidate ever beats it), while
    // `best(0)` makes the all-infinite and all-NaN cases agree with the serial fold.
    let head = best(0);
    let (best_sq, best_index) = if n < SERIAL_MAX {
        let mut acc = head;
        for i in 1..n {
            acc = pick(acc, best(i));
        }
        acc
    } else {
        (1..n)
            .into_par_iter()
            .fold(|| head, |acc, i| pick(acc, best(i)))
            // `n >= SERIAL_MAX` here, so the iterator is never empty.
            .reduce_with(pick)
            .expect("min_distance: non-empty batch")
    };
    Ok(MinPair {
        index: best_index,
        distance: best_sq.sqrt(),
    })
}

// --------------------------------------------------------------------------- NURBS basis

/// Highest basis degree the NURBS kernels support, mirroring the NURBS policy's degree limit
/// (this crate stays dependency-free, so the limit is restated here).
pub const MAX_BASIS_DEGREE: usize = 25;

/// Stack buffer length for the basis kernels, one above [`MAX_BASIS_DEGREE`]. The reference
/// implementation tiers its buffers by degree (small for degrees up to 7, large above), but
/// every index the recurrences touch is at most the degree, so one maximum-size buffer writes
/// the same bits as either tier.
const BASIS_BUF: usize = MAX_BASIS_DEGREE + 1;

/// Scalar mirror of the NURBS knot-span lookup (the unhinted variant; the hinted one returns
/// the same span for every valid input, only faster). Expression order matches the reference
/// cell for cell.
#[inline]
fn find_span_scalar(degree: usize, knots: &[f64], n: usize, t: f64) -> usize {
    debug_assert!(n > degree && knots.len() > n + degree);
    let end = knots[n];
    if t >= end {
        let mut s = n - 1;
        while s > degree && knots[s] >= end {
            s -= 1;
        }
        return s;
    }
    let (mut lo, mut hi) = (degree, n);
    if t < knots[lo] {
        return lo;
    }
    // Invariant: knots[lo] <= t < knots[hi].
    while hi - lo > 1 {
        let mid = (lo + hi) / 2;
        if knots[mid] <= t {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

/// [`find_span_scalar`] that first tries `hint` and the span after it (the hinted variant of
/// the reference `find_span_hinted`): sorted or locally coherent batches answer in constant
/// time, and the returned span is the same as the unhinted binary search for every valid
/// input (a hint passing the defining test `knots[hint] <= t < knots[hint + 1]` is the unique
/// span of `t`).
#[inline]
fn find_span_hinted_scalar(degree: usize, knots: &[f64], n: usize, t: f64, hint: usize) -> usize {
    if hint >= degree && hint < n {
        if knots[hint] <= t && t < knots[hint + 1] {
            return hint;
        }
        let next = hint + 1;
        if next < n && knots[next] <= t && t < knots[next + 1] {
            return next;
        }
    }
    find_span_scalar(degree, knots, n, t)
}

/// Chunk size of the parallel [`find_spans`] branch: chunks run in order, so each one starts
/// from the last span of the chunk before it, and Rayon splits each chunk across workers.
const SPAN_CHUNK: usize = 1024;

/// Batch knot-span lookup: `dst[i]` is the span `s` in `[degree, n - 1]` with
/// `knots[s] <= params[i] < knots[s + 1]`, written as an f64 (spans are small integers, exactly
/// representable). Mirrors [`find_span_scalar`] per element; parameters at or beyond
/// `knots[n]` give the last non-empty span, parameters before `knots[degree]` give `degree`.
/// The previous span is kept as a lookup hint (per element in the serial branch, per chunk in
/// the parallel one), so same-span and adjacent-span lookups on sorted inputs skip the binary
/// search.
///
/// # Panics
/// When `dst` is not as long as `params`, `knots` is shorter than `n + degree + 1`, or
/// `n <= degree`.
pub fn find_spans(degree: usize, knots: &[f64], n: usize, params: &[f64], dst: &mut [f64]) {
    assert_eq!(
        dst.len(),
        params.len(),
        "find_spans: dst must hold one span per parameter"
    );
    assert!(
        n > degree && knots.len() > n + degree,
        "find_spans: knot vector must hold n + degree + 1 knots"
    );
    if params.len() < SERIAL_MAX {
        // Carry the previous span as a hint: sorted or locally coherent batches answer in
        // constant time.
        let mut hint = degree;
        for i in 0..params.len() {
            hint = find_span_hinted_scalar(degree, knots, n, params[i], hint);
            dst[i] = hint as f64;
        }
    } else {
        // Chunks run in order, so each one starts from the last span of the chunk before it;
        // within a chunk Rayon hands each worker an exclusive `&mut f64` slot, so concurrent
        // workers never alias the same cell (the `parallel_for` route gives them overlapping
        // `&mut` to `dst`).
        let mut hint = degree;
        let mut start = 0;
        while start < dst.len() {
            let end = (start + SPAN_CHUNK).min(dst.len());
            dst[start..end]
                .par_iter_mut()
                .enumerate()
                .for_each(|(j, out)| {
                    *out =
                        find_span_hinted_scalar(degree, knots, n, params[start + j], hint) as f64;
                });
            hint = dst[end - 1] as usize;
            start = end;
        }
    }
}

/// Mirror of the zero-order basis recurrence (Cox–de Boor, one flat row), sized for the
/// maximum degree. Expression order matches the reference `basis_core` cell for cell.
#[inline(always)]
fn basis_core_scalar(degree: usize, knots: &[f64], span: usize, t: f64, out: &mut [f64]) {
    let mut left = [0.0f64; BASIS_BUF];
    let mut right = [0.0f64; BASIS_BUF];
    out[0] = 1.0;
    for j in 1..=degree {
        left[j] = t - knots[span + 1 - j];
        right[j] = knots[span + j] - t;
        let mut saved = 0.0;
        for r in 0..j {
            let temp = out[r] / (right[r + 1] + left[j - r]);
            out[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        out[j] = saved;
    }
}

/// Mirror of algorithm A2.3 (basis functions and their derivatives), sized for the maximum
/// degree. Expression order matches the reference `ders_core` cell for cell; the row stride
/// only moves where a row is written, never its value.
#[inline(always)]
fn ders_core_scalar(
    degree: usize,
    knots: &[f64],
    span: usize,
    t: f64,
    n: usize,
    out: &mut [f64],
    stride: usize,
) {
    let p = degree;
    let mut ndu = [[0.0f64; BASIS_BUF]; BASIS_BUF];
    let mut left = [0.0f64; BASIS_BUF];
    let mut right = [0.0f64; BASIS_BUF];
    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = t - knots[span + 1 - j];
        right[j] = knots[span + j] - t;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }
    for j in 0..=p {
        out[j] = ndu[j][p];
    }
    let nn = n.min(p);
    let mut a = [[0.0f64; BASIS_BUF]; 2];
    for r in 0..=p {
        let (mut s1, mut s2) = (0usize, 1usize);
        a[0][0] = 1.0;
        for k in 1..=nn {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = p - k;
            if r >= k {
                let rk = rk as usize;
                a[s2][0] = a[s1][0] / ndu[pk + 1][rk];
                d = a[s2][0] * ndu[rk][pk];
            }
            let j1: usize = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2: usize = if r as isize - 1 <= pk as isize {
                k - 1
            } else {
                p - r
            };
            for j in j1..=j2 {
                let idx = (rk + j as isize) as usize;
                a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][idx];
                d += a[s2][j] * ndu[idx][pk];
            }
            if r <= pk {
                a[s2][k] = -a[s1][k - 1] / ndu[pk + 1][r];
                d += a[s2][k] * ndu[r][pk];
            }
            out[k * stride + r] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }
    let mut factor = p as f64;
    for k in 1..=nn {
        for j in 0..=p {
            out[k * stride + j] *= factor;
        }
        factor *= (p - k) as f64;
    }
    for k in nn + 1..=n {
        for j in 0..=p {
            out[k * stride + j] = 0.0;
        }
    }
}

/// Batch NURBS basis functions and their derivatives. `spans[i]` is the knot span of
/// `params[i]` (as produced by [`find_spans`]); element `i` writes `(order + 1) * (degree + 1)`
/// cells to `dst`, with `dst[i * row + k * (degree + 1) + j]` the `k`-th derivative of the
/// basis function `N[span - degree + j]` at `params[i]` (`row = (order + 1) * (degree + 1)`).
/// Derivative orders above `degree` are zero.
///
/// The per-element dispatch mirrors the homogeneous-derivative kernel of the reference
/// implementation: order 0 runs the flat basis recurrence, higher orders run algorithm A2.3.
/// Both produce bit-identical values to the reference at either buffer tier and any row
/// stride, so this kernel agrees with it bit for bit.
///
/// # Panics
/// When `spans` and `params` differ in length, `degree` is above [`MAX_BASIS_DEGREE`], or
/// `dst` is not `params.len() * (order + 1) * (degree + 1)` long.
pub fn basis_derivatives(
    degree: usize,
    knots: &[f64],
    spans: &[f64],
    params: &[f64],
    order: usize,
    dst: &mut [f64],
) {
    assert_eq!(
        spans.len(),
        params.len(),
        "basis_derivatives: spans and params lengths differ"
    );
    assert!(
        degree <= MAX_BASIS_DEGREE,
        "basis_derivatives: degree above the supported maximum"
    );
    let row = (order + 1) * (degree + 1);
    assert_eq!(
        dst.len(),
        params.len() * row,
        "basis_derivatives: dst must hold (order + 1) * (degree + 1) cells per element"
    );
    if params.len() < SERIAL_MAX {
        for i in 0..params.len() {
            let span = spans[i] as usize;
            let base = i * row;
            let out = &mut dst[base..base + row];
            if order == 0 {
                basis_core_scalar(degree, knots, span, params[i], out);
            } else {
                ders_core_scalar(degree, knots, span, params[i], order, out, degree + 1);
            }
        }
    } else {
        // `dst.len() == params.len() * row`, so `par_chunks_exact_mut` yields exactly one
        // full row per element, each an exclusive `&mut [f64]` (the `parallel_for` route gives
        // concurrent workers overlapping `&mut` to `dst`).
        dst.par_chunks_exact_mut(row)
            .enumerate()
            .for_each(|(i, out)| {
                let span = spans[i] as usize;
                if order == 0 {
                    basis_core_scalar(degree, knots, span, params[i], out);
                } else {
                    ders_core_scalar(degree, knots, span, params[i], order, out, degree + 1);
                }
            });
    }
}
