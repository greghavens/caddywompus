//! CPU reference kernels checked against `cw-math` semantics (always run, no device needed).
//!
//! Every kernel is compared with the `cw-math` function that defines the same semantics; the
//! formulas match operation-for-operation, so differences beyond the global tolerance indicate
//! a real divergence.

use cw_compute::ComputeError;
use cw_compute::cpu;
use cw_math::{matrix3::Matrix3, matrix4::Matrix4, point::Point3, vector::Vector3};
use proptest::prelude::*;

/// Finite cells in a moderate range (keeps determinants well away from overflow).
fn cells(n: usize) -> impl Strategy<Value = Vec<f64>> {
    prop::collection::vec(-1.0e6f64..1.0e6f64, n)
        .prop_filter("finite cells", |v| v.iter().all(|x| x.is_finite()))
}

fn matrix4_cells() -> impl Strategy<Value = [f64; 16]> {
    cells(16).prop_map(|v| {
        let mut m = [0.0f64; 16];
        m.copy_from_slice(&v);
        m
    })
}

fn to_matrix4(c: &[f64; 16]) -> Matrix4 {
    Matrix4 {
        m: [
            [c[0], c[1], c[2], c[3]],
            [c[4], c[5], c[6], c[7]],
            [c[8], c[9], c[10], c[11]],
            [c[12], c[13], c[14], c[15]],
        ],
    }
}

fn to_matrix3(c: &[f64; 9]) -> Matrix3 {
    Matrix3 {
        m: [[c[0], c[1], c[2]], [c[3], c[4], c[5]], [c[6], c[7], c[8]]],
    }
}

fn points(c: &[f64]) -> Vec<Point3> {
    c.as_chunks::<3>()
        .0
        .iter()
        .map(|g| Point3 {
            x: g[0],
            y: g[1],
            z: g[2],
        })
        .collect()
}

fn vector3(c: &[f64]) -> Vector3 {
    Vector3 {
        x: c[0],
        y: c[1],
        z: c[2],
    }
}

/// Cell-wise bit equality (any two NaNs count as equal).
fn same_bits(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(x, y)| x.to_bits() == y.to_bits() || (x.is_nan() && y.is_nan()))
}

/// `cw-math`'s inverse of each 3×3 matrix of a batch, flattened row-major.
fn cw_math_inverse3(mats: &[f64]) -> Vec<f64> {
    mats.as_chunks::<9>()
        .0
        .iter()
        .flat_map(|c| to_matrix3(c).inverse().m.into_iter().flatten())
        .collect()
}

/// `cw-math`'s inverse of each 4×4 matrix of a batch, flattened row-major.
fn cw_math_inverse4(mats: &[f64]) -> Vec<f64> {
    mats.as_chunks::<16>()
        .0
        .iter()
        .flat_map(|c| to_matrix4(c).inverse().m.into_iter().flatten())
        .collect()
}

/// Full 3×3 determinant by expansion along the first column (gates the identity check of the
/// inverse tests; the batch determinant kernels report a block determinant instead).
fn determinant3_reference(c: &[f64]) -> f64 {
    let minor =
        |r1: usize, r2: usize| c[3 * r1 + 1] * c[3 * r2 + 2] - c[3 * r1 + 2] * c[3 * r2 + 1];
    c[0] * minor(1, 2) - c[3] * minor(0, 2) + c[6] * minor(0, 1)
}

/// Full 4×4 determinant by cofactor expansion along the first row.
fn determinant4_reference(c: &[f64]) -> f64 {
    let mut det = 0.0;
    for col in 0..4 {
        let mut minor = [0.0f64; 9];
        let mut k = 0;
        for r in 1..4 {
            for cc in (0..4).filter(|&cc| cc != col) {
                minor[k] = c[4 * r + cc];
                k += 1;
            }
        }
        let sign = if col % 2 == 0 { 1.0 } else { -1.0 };
        det += sign * c[col] * determinant3_reference(&minor);
    }
    det
}

/// True when the determinant is not small against the product of the row lengths (the
/// Hadamard bound), so the inverse is accurate enough to check by multiplication.
fn well_conditioned(det: f64, m: &[f64], n: usize) -> bool {
    let rows = (0..n)
        .map(|r| {
            (0..n)
                .map(|k| m[n * r + k] * m[n * r + k])
                .sum::<f64>()
                .sqrt()
        })
        .product::<f64>();
    det.abs() > 1e-3 * rows
}

/// `m · inv` is the identity within `1e-6` per cell.
fn product_is_identity(m: &[f64], inv: &[f64], n: usize) -> bool {
    (0..n).all(|r| {
        (0..n).all(|c| {
            let p: f64 = (0..n).map(|k| m[n * r + k] * inv[n * k + c]).sum();
            let want = if r == c { 1.0 } else { 0.0 };
            (p - want).abs() <= 1e-6
        })
    })
}

proptest! {
    /// `cpu::transform_points` matches `Matrix4::transform_points` (multiplied by `1 / w`).
    #[test]
    fn transform_points_matches_cw_math(
        mc in matrix4_cells(),
        src in cells(3 * 6),
    ) {
        let n = src.len() / 3;
        let m = to_matrix4(&mc);
        let mut expect = vec![Point3::default(); n];
        m.transform_points(&points(&src), &mut expect);
        let mut got = vec![0.0f64; src.len()];
        cpu::transform_points(&mc, &src, &mut got);
        for (i, p) in expect.iter().enumerate() {
            prop_assert_eq!(got[3 * i], p.x);
            prop_assert_eq!(got[3 * i + 1], p.y);
            prop_assert_eq!(got[3 * i + 2], p.z);
        }
    }

    /// `cpu::transform_vectors` matches `Matrix4::transform_vector` (linear part only).
    #[test]
    fn transform_vectors_matches_cw_math(
        mc in matrix4_cells(),
        src in cells(3 * 6),
    ) {
        let n = src.len() / 3;
        let m = to_matrix4(&mc);
        let mut expect = vec![Vector3::default(); n];
        for (i, v) in points(&src).iter().enumerate() {
            expect[i] = m.transform_vector(Vector3 { x: v.x, y: v.y, z: v.z });
        }
        let mut got = vec![0.0f64; src.len()];
        cpu::transform_vectors(&mc, &src, &mut got);
        for (i, v) in expect.iter().enumerate() {
            prop_assert_eq!(got[3 * i], v.x);
            prop_assert_eq!(got[3 * i + 1], v.y);
            prop_assert_eq!(got[3 * i + 2], v.z);
        }
    }

    /// `cpu::transform_points_multi` matches one `Matrix4` per point.
    #[test]
    fn transform_points_multi_matches_cw_math(
        mats in cells(16 * 4),
        src in cells(3 * 4),
    ) {
        let n = src.len() / 3;
        prop_assume!(n <= mats.len() / 16);
        let mut expect = vec![0.0f64; src.len()];
        for i in 0..n {
            let mut mc = [0.0f64; 16];
            mc.copy_from_slice(&mats[16 * i..16 * i + 16]);
            let m = to_matrix4(&mc);
            let p = m.transform_point(points(&src)[i]);
            expect[3 * i] = p.x;
            expect[3 * i + 1] = p.y;
            expect[3 * i + 2] = p.z;
        }
        let mut got = vec![0.0f64; src.len()];
        cpu::transform_points_multi(&mats, &src, &mut got);
        prop_assert!(got.iter().zip(&expect).all(|(a, b)| a == b));
    }

    /// `cpu::transform_vectors_multi` matches one `Matrix4` linear part per vector.
    #[test]
    fn transform_vectors_multi_matches_cw_math(
        mats in cells(16 * 4),
        src in cells(3 * 4),
    ) {
        let n = src.len() / 3;
        prop_assume!(n <= mats.len() / 16);
        let mut got = vec![0.0f64; src.len()];
        cpu::transform_vectors_multi(&mats, &src, &mut got);
        for i in 0..n {
            let mut mc = [0.0f64; 16];
            mc.copy_from_slice(&mats[16 * i..16 * i + 16]);
            let m = to_matrix4(&mc);
            let v = points(&src)[i];
            let r = m.transform_vector(Vector3 { x: v.x, y: v.y, z: v.z });
            prop_assert_eq!(got[3 * i], r.x);
            prop_assert_eq!(got[3 * i + 1], r.y);
            prop_assert_eq!(got[3 * i + 2], r.z);
        }
    }

    /// `cpu::dot` matches `Vector3::dot`.
    #[test]
    fn dot_matches_cw_math(a in cells(3 * 5), b in cells(3 * 5)) {
        let mut expect = vec![0.0f64; a.len() / 3];
        let mut got = vec![0.0f64; a.len() / 3];
        for i in 0..a.len() / 3 {
            expect[i] = vector3(&a[3 * i..]).dot(vector3(&b[3 * i..]));
        }
        cpu::dot(&a, &b, &mut got);
        prop_assert!(got.iter().zip(&expect).all(|(x, y)| x == y));
    }

    /// `cpu::cross` matches `Vector3::cross`.
    #[test]
    fn cross_matches_cw_math(a in cells(3 * 5), b in cells(3 * 5)) {
        let mut expect = vec![0.0f64; a.len()];
        let mut got = vec![0.0f64; a.len()];
        for i in 0..a.len() / 3 {
            let r = vector3(&a[3 * i..]).cross(vector3(&b[3 * i..]));
            expect[3 * i] = r.x;
            expect[3 * i + 1] = r.y;
            expect[3 * i + 2] = r.z;
        }
        cpu::cross(&a, &b, &mut got);
        prop_assert!(got.iter().zip(&expect).all(|(x, y)| x == y));
    }

    /// `cpu::normalize` matches `Vector3::normalize` (scaled by `1 / len` only when
    /// `len > 1e-12`, otherwise unchanged).
    #[test]
    fn normalize_matches_cw_math(src in cells(3 * 5)) {
        let mut expect = vec![0.0f64; src.len()];
        let mut got = vec![0.0f64; src.len()];
        for i in 0..src.len() / 3 {
            let mut v = vector3(&src[3 * i..]);
            v.normalize();
            expect[3 * i] = v.x;
            expect[3 * i + 1] = v.y;
            expect[3 * i + 2] = v.z;
        }
        cpu::normalize(&src, &mut got);
        prop_assert!(got.iter().zip(&expect).all(|(x, y)| x == y));
    }

    /// `cpu::lengths` matches `Vector3::length`.
    #[test]
    fn lengths_matches_cw_math(src in cells(3 * 5)) {
        let mut expect = vec![0.0f64; src.len() / 3];
        let mut got = vec![0.0f64; src.len() / 3];
        for i in 0..src.len() / 3 {
            expect[i] = vector3(&src[3 * i..]).length();
        }
        cpu::lengths(&src, &mut got);
        prop_assert!(got.iter().zip(&expect).all(|(x, y)| x == y));
    }

    /// `cpu::matmul3` matches `Matrix3::transform_by` (`b.transform_by(&a)` is `a · b`).
    #[test]
    fn matmul3_matches_cw_math(a in cells(9), b in cells(9)) {
        let mut ma = [0.0f64; 9];
        let mut mb = [0.0f64; 9];
        ma.copy_from_slice(&a);
        mb.copy_from_slice(&b);
        let mut expect = to_matrix3(&mb);
        expect.transform_by(&to_matrix3(&ma));
        let mut got = vec![0.0f64; 9];
        cpu::matmul3(&a, &b, &mut got);
        let cells = expect.as_array();
        prop_assert!(same_bits(&got, &cells));
    }

    /// `cpu::matmul4` matches `Matrix4::transform_by` (`b.transform_by(&a)` is `a · b`).
    #[test]
    fn matmul4_matches_cw_math(a in cells(16), b in cells(16)) {
        let mut ma = [0.0f64; 16];
        let mut mb = [0.0f64; 16];
        ma.copy_from_slice(&a);
        mb.copy_from_slice(&b);
        let mut expect = to_matrix4(&mb);
        expect.transform_by(&to_matrix4(&ma));
        let mut got = vec![0.0f64; 16];
        cpu::matmul4(&a, &b, &mut got);
        let c = expect.as_array();
        prop_assert!(same_bits(&got, &c));
    }

    /// `cpu::determinant3` is `Matrix3::determinant` bit for bit: the upper-left 2×2 block.
    #[test]
    fn determinant3_matches_cw_math(mats in cells(9 * 4)) {
        let mut got = vec![0.0f64; mats.len() / 9];
        cpu::determinant3(&mats, &mut got);
        let want: Vec<f64> =
            mats.as_chunks::<9>().0.iter().map(|c| to_matrix3(c).determinant()).collect();
        prop_assert!(same_bits(&got, &want));
    }

    /// `cpu::determinant4` is `Matrix4::determinant` bit for bit: the upper-left 3×3 block.
    #[test]
    fn determinant4_matches_cw_math(mats in cells(16 * 4)) {
        let mut got = vec![0.0f64; mats.len() / 16];
        cpu::determinant4(&mats, &mut got);
        let want: Vec<f64> =
            mats.as_chunks::<16>().0.iter().map(|c| to_matrix4(c).determinant()).collect();
        prop_assert!(same_bits(&got, &want));
    }

    /// `cpu::inverse3` is `Matrix3::inverse` bit for bit, and a well-conditioned matrix times
    /// its inverse is the identity.
    #[test]
    fn inverse3_matches_cw_math(mats in cells(9 * 4)) {
        let n = mats.len() / 9;
        let mut got = vec![f64::NAN; mats.len()];
        cpu::inverse3(&mats, &mut got);
        prop_assert!(same_bits(&got, &cw_math_inverse3(&mats)));
        let det: Vec<f64> =
            mats.as_chunks::<9>().0.iter().map(|c| determinant3_reference(c)).collect();
        for i in 0..n {
            let m = &mats[9 * i..9 * i + 9];
            if well_conditioned(det[i], m, 3) {
                prop_assert!(product_is_identity(m, &got[9 * i..9 * i + 9], 3));
            }
        }
    }

    /// `cpu::inverse4` is `Matrix4::inverse` bit for bit on both of its paths: general bottom
    /// rows (Gauss-Jordan) and bottom rows within 1e-10 of `(0, 0, 0, 1)` (affine closed
    /// form); a well-conditioned matrix times its inverse is the identity.
    #[test]
    fn inverse4_matches_cw_math(
        mats in cells(16 * 3),
        nudge in prop::collection::vec(-1.0e-10f64..=1.0e-10, 4),
    ) {
        let mut batch = mats.clone();
        // Matrix 1: exact affine bottom row; matrix 2: affine within the tolerance.
        batch[28..32].copy_from_slice(&[0.0, 0.0, 0.0, 1.0]);
        batch[44..48].copy_from_slice(&[nudge[0], nudge[1], nudge[2], 1.0 + nudge[3]]);
        let mut got = vec![f64::NAN; batch.len()];
        cpu::inverse4(&batch, &mut got);
        prop_assert!(same_bits(&got, &cw_math_inverse4(&batch)));
        prop_assert_eq!(&got[28..32], &[0.0, 0.0, 0.0, 1.0]);
        let det: Vec<f64> =
            batch.as_chunks::<16>().0.iter().map(|c| determinant4_reference(c)).collect();
        for i in [0usize, 1] {
            let m = &batch[16 * i..16 * i + 16];
            if well_conditioned(det[i], m, 4) {
                prop_assert!(product_is_identity(m, &got[16 * i..16 * i + 16], 4));
            }
        }
    }

    /// `cpu::pair_distances` matches `Vector3` distance, and `cpu::min_distance` picks the
    /// smallest distance with the smallest index winning ties.
    #[test]
    fn pair_and_min_distance_match_cw_math(a in cells(3 * 6), b in cells(3 * 6)) {
        let n = a.len() / 3;
        let pa = points(&a);
        let pb = points(&b);
        let mut expect = vec![0.0f64; n];
        let mut best = (f64::MAX, 0usize);
        for i in 0..n {
            let d = pa[i].distance_to(pb[i]);
            expect[i] = d;
            if d < best.0 {
                best = (d, i);
            }
        }
        let mut got = vec![0.0f64; n];
        cpu::pair_distances(&a, &b, &mut got);
        prop_assert!(got.iter().zip(&expect).all(|(x, y)| x == y));
        let min = cpu::min_distance(&a, &b).expect("non-empty batch");
        prop_assert_eq!(min.index, best.1);
        prop_assert_eq!(min.distance, best.0);
    }
}

/// Inversion never fails: singular matrices give non-finite cells (matching `cw-math` bit for
/// bit), and a tiny but non-zero determinant is inverted, not refused.
#[test]
fn singular_matrices_give_non_finite_cells() {
    // 3×3 batch: zero matrix, rank-1 (identical rows), and identity with a[8] = 1e-12.
    let zero = vec![0.0f64; 9];
    let rank1 = vec![1.0f64; 9];
    let mut tiny = vec![0.0f64; 9];
    tiny[0] = 1.0;
    tiny[4] = 1.0;
    tiny[8] = 1e-12;
    let mats3 = [zero, rank1, tiny].concat();
    let mut dst3 = vec![0.0f64; mats3.len()];
    cpu::inverse3(&mats3, &mut dst3);
    assert!(same_bits(&dst3, &cw_math_inverse3(&mats3)));
    assert!(dst3[0..9].iter().all(|x| !x.is_finite()), "zero matrix");
    assert!(dst3[9..18].iter().any(|x| !x.is_finite()), "rank-1 matrix");
    assert_eq!(dst3[18..27], [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1e12]);

    // 4×4: a singular affine matrix (zero linear part), a singular general matrix (zero
    // bottom row), a NaN cell, and a general diagonal with a tiny entry.
    let mut m4 = vec![0.0f64; 4 * 16];
    m4[15] = 1.0;
    m4[16] = 1.0;
    m4[21] = 1.0;
    m4[26] = 1.0;
    for k in 0..4 {
        m4[32 + 5 * k] = 1.0;
        m4[48 + 5 * k] = 2.0;
    }
    m4[33] = f64::NAN;
    m4[63] = 1e-12;
    let mut dst4 = vec![0.0f64; m4.len()];
    cpu::inverse4(&m4, &mut dst4);
    assert!(same_bits(&dst4, &cw_math_inverse4(&m4)));
    assert!(
        dst4[0..12].iter().all(|x| !x.is_finite()),
        "singular affine"
    );
    assert_eq!(
        dst4[12..16],
        [0.0, 0.0, 0.0, 1.0],
        "affine bottom row is exact"
    );
    assert!(
        dst4[16..32].iter().any(|x| !x.is_finite()),
        "singular general"
    );
    assert!(dst4[32..48].iter().any(|x| x.is_nan()), "NaN cell");
    let mut diag = [0.0f64; 16];
    diag[0] = 0.5;
    diag[5] = 0.5;
    diag[10] = 0.5;
    diag[15] = 1e12;
    assert_eq!(dst4[48..64], diag, "tiny determinant is inverted");
}

/// `min_distance` tie-break: equal distances resolve to the smaller index.
#[test]
fn min_distance_tie_breaks_to_smallest_index() {
    let a = vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0];
    let b = vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let m = cpu::min_distance(&a, &b).unwrap();
    assert_eq!(m.index, 0);
    assert_eq!(m.distance, 1.0);
    // Reversed order: index 1 wins only if it were smaller; index 0 still wins.
    let a2 = vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let b2 = vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0];
    let m2 = cpu::min_distance(&a2, &b2).unwrap();
    assert_eq!(m2.index, 0);
}

/// `min_distance` rejects an empty batch.
#[test]
fn min_distance_empty_batch_is_invalid_input() {
    let err = cpu::min_distance(&[], &[]).unwrap_err();
    assert!(matches!(err, ComputeError::InvalidInput(_)), "got {err:?}");
}

/// The parallel `min_distance` path seeds from the first candidate, never from a sentinel:
/// when every squared distance is infinite (or NaN) index 0 wins, exactly as the serial fold
/// does. A `(f64::MAX, usize::MAX)` identity would instead survive both cases.
#[test]
fn min_distance_non_finite_matches_serial_convention() {
    const N: usize = 5000; // above SERIAL_MAX, so the rayon path runs
    // Every pair at infinite distance: b - a = inf - 0 = inf for each pair.
    let a = vec![0.0f64; 3 * N];
    let mut b = vec![0.0f64; 3 * N];
    for i in 0..N {
        b[3 * i] = f64::INFINITY;
    }
    let m = cpu::min_distance(&a, &b).unwrap();
    assert_eq!(m.index, 0);
    assert!(m.distance.is_infinite(), "got {}", m.distance);
    // Every pair at NaN distance: inf - inf. The first pair still wins (NaN never replaces).
    let mut a2 = vec![0.0f64; 3 * N];
    for i in 0..N {
        a2[3 * i] = f64::INFINITY;
    }
    let m2 = cpu::min_distance(&a2, &b).unwrap();
    assert_eq!(m2.index, 0);
    assert!(m2.distance.is_nan(), "got {}", m2.distance);
}

/// Pairs from the origin `a` to the points `b`, for the non-finite `min_distance` cases.
fn from_origin(b: &[[f64; 3]]) -> (Vec<f64>, Vec<f64>) {
    (
        vec![0.0; 3 * b.len()],
        b.iter().flatten().copied().collect(),
    )
}

/// Non-finite `min_distance` input is never rejected: the winner is seeded with pair 0 and
/// replaced only by a strictly smaller squared distance. A NaN candidate never wins, a NaN at
/// pair 0 is never displaced, and an infinite pair 0 keeps the win over NaN candidates.
#[test]
fn min_distance_non_finite_candidates() {
    let nan = f64::NAN;
    let inf = f64::INFINITY;
    // A NaN between finite pairs is skipped: pair 3 (distance 1) wins.
    let (a, b) = from_origin(&[
        [3.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [nan, 0.0, 0.0],
        [1.0, 0.0, 0.0],
    ]);
    let m = cpu::min_distance(&a, &b).unwrap();
    assert_eq!((m.index, m.distance), (3, 1.0));
    // A NaN at pair 0 is never displaced, even by a finite pair.
    let (a, b) = from_origin(&[[nan, 0.0, 0.0], [1.0, 0.0, 0.0]]);
    let m = cpu::min_distance(&a, &b).unwrap();
    assert_eq!(m.index, 0);
    assert!(m.distance.is_nan(), "got {}", m.distance);
    // An infinite pair 0 keeps the win over a NaN pair.
    let (a, b) = from_origin(&[[inf, 0.0, 0.0], [nan, 0.0, 0.0]]);
    let m = cpu::min_distance(&a, &b).unwrap();
    assert_eq!((m.index, m.distance), (0, inf));
    // inf - inf at pair 0 is NaN, so pair 0 wins with distance NaN.
    let a = vec![inf, 0.0, 0.0, 0.0, 0.0, 0.0];
    let b = vec![inf, 0.0, 0.0, 1.0, 0.0, 0.0];
    let m = cpu::min_distance(&a, &b).unwrap();
    assert_eq!(m.index, 0);
    assert!(m.distance.is_nan(), "got {}", m.distance);
}

/// The rayon path keeps the same rule: NaN pairs scattered through a large batch never hide
/// the finite minimum, and a NaN pair 0 still wins.
#[test]
fn min_distance_non_finite_candidates_parallel() {
    const N: usize = 5000; // above SERIAL_MAX, so the rayon path runs
    let mut pts: Vec<[f64; 3]> = (0..N).map(|i| [10.0 + i as f64, 0.0, 0.0]).collect();
    for i in (1..N).step_by(3) {
        pts[i][0] = f64::NAN;
    }
    pts[4000] = [0.5, 0.0, 0.0];
    let (a, b) = from_origin(&pts);
    let m = cpu::min_distance(&a, &b).unwrap();
    assert_eq!((m.index, m.distance), (4000, 0.5));
    pts[0][0] = f64::NAN;
    let (a, b) = from_origin(&pts);
    let m = cpu::min_distance(&a, &b).unwrap();
    assert_eq!(m.index, 0);
    assert!(m.distance.is_nan(), "got {}", m.distance);
}

/// The rayon path (`n >= SERIAL_MAX`) agrees with the serial path on a large batch.
#[test]
fn large_batches_agree_with_small_batches() {
    const N: usize = 5000; // above the 4096 serial cutoff
    let mut mats = Vec::with_capacity(16 * N);
    let mut src = Vec::with_capacity(3 * N);
    let mut rng = 0x1234_5678_u64;
    let mut next = move || {
        // xorshift64* for deterministic pseudo-random cells in [-100, 100]
        rng ^= rng >> 12;
        rng ^= rng << 25;
        rng ^= rng >> 27;
        let u = rng.wrapping_mul(0x2545_F491_4F6C_DD1D);
        (u as f64 / u32::MAX as f64) * 200.0 - 100.0
    };
    for _ in 0..N {
        for _ in 0..16 {
            mats.push(next());
        }
        for _ in 0..3 {
            src.push(next());
        }
    }
    let mut dst = vec![0.0f64; 3 * N];
    cpu::transform_points_multi(&mats, &src, &mut dst);
    // Compare the first matrix against the single-matrix kernel.
    let mut one = [0.0f64; 3];
    cpu::transform_points(&mats[..16].try_into().unwrap(), &src[..3], &mut one);
    assert_eq!(dst[..3], one[..]);
    // Compare a middle matrix.
    let mid = N / 2;
    let mut m2 = [0.0f64; 3];
    cpu::transform_points(
        &mats[16 * mid..16 * mid + 16].try_into().unwrap(),
        &src[3 * mid..3 * mid + 3],
        &mut m2,
    );
    assert_eq!(dst[3 * mid..3 * mid + 3], m2[..]);

    // inverse4 over the same batch size (the rayon path): every matrix matches cw-math bit
    // for bit.
    let mut dst_inv = vec![f64::NAN; 16 * N];
    cpu::inverse4(&mats, &mut dst_inv);
    assert!(same_bits(&dst_inv, &cw_math_inverse4(&mats)));
}

/// `gemm` matches a naive triple loop, including above the serial cutoff.
#[test]
fn gemm_matches_naive_loop() {
    const M: usize = 4200; // above the 4096 serial cutoff
    const N: usize = 5;
    const K: usize = 5;
    let mut a = vec![0.0f64; M * K];
    let mut b = vec![0.0f64; K * N];
    let mut rng = 0xFEED_BEEF_u64;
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
    let mut dst = vec![0.0f64; M * N];
    cpu::gemm(&a, &b, &mut dst, M, N, K);
    for i in 0..M {
        for j in 0..N {
            let mut expect = a[i * K] * b[j];
            for p in 1..K {
                expect += a[i * K + p] * b[p * N + j];
            }
            assert_eq!(
                dst[i * N + j].to_bits(),
                expect.to_bits(),
                "cell ({i},{j}): {} vs {expect}",
                dst[i * N + j]
            );
        }
    }
}

/// `gemm` of two 4×4 matrices matches `Matrix4` multiplication.
#[test]
fn gemm_4x4_matches_matrix4_product() {
    let a = [
        1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0, 16.0,
    ];
    let b = [
        16.0, 15.0, 14.0, 13.0, 12.0, 11.0, 10.0, 9.0, 8.0, 7.0, 6.0, 5.0, 4.0, 3.0, 2.0, 1.0,
    ];
    let mut dst = vec![0.0f64; 16];
    cpu::gemm(&a, &b, &mut dst, 4, 4, 4);
    let mut expect = to_matrix4(&b);
    expect.transform_by(&to_matrix4(&a));
    assert!(same_bits(&dst, &expect.as_array()));
}

/// `gemm` with a zero-width result (`n = 0`) succeeds on the rayon path instead of panicking
/// in `par_chunks_mut(0)`.
#[test]
fn gemm_zero_width_batch_succeeds() {
    const M: usize = 5000; // above `SERIAL_MAX`, so the parallel path would run
    const K: usize = 4;
    let a = vec![1.0f64; M * K];
    let b: Vec<f64> = Vec::new(); // k * n = 0
    let mut dst: Vec<f64> = Vec::new(); // m * n = 0
    cpu::gemm(&a, &b, &mut dst, M, 0, K);
    assert!(dst.is_empty());
}

/// Dimension products that wrap `usize` are rejected instead of passing the length checks by
/// coincidence.
#[test]
#[should_panic(expected = "gemm: dimensions overflow")]
fn gemm_wrapping_dimensions_are_rejected() {
    // m * k = 2^32 * 2^32 = 2^64 wraps to 0, which would match an empty `a`.
    cpu::gemm(&[], &[], &mut [], 1 << 32, 1, 1 << 32);
}

/// `Point3` default is used by the transform tests; make sure it exists as expected.
#[test]
fn point3_default_is_origin() {
    let p = Point3::default();
    assert_eq!((p.x, p.y, p.z), (0.0, 0.0, 0.0));
}

/// Products that are all `-0.0` sum to `-0.0` in `gemm`, as in `cw-math`'s matrix product
/// (the sum starts from the first product, not from `+0.0`); an empty inner dimension gives
/// `+0.0`.
#[test]
fn gemm_keeps_negative_zero_sums() {
    let a = [
        -1.0, -1.0, -1.0, -1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0,
    ];
    let b = [
        0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
    ];
    let mut dst = vec![f64::NAN; 16];
    cpu::gemm(&a, &b, &mut dst, 4, 4, 4);
    let expect = to_matrix4(&a) * to_matrix4(&b);
    assert!(same_bits(&dst, &expect.as_array()));
    assert_eq!(
        dst[0].to_bits(),
        (-0.0f64).to_bits(),
        "four (-1)·0 products sum to -0.0"
    );
    let mut empty = vec![f64::NAN; 6];
    cpu::gemm(&[], &[], &mut empty, 2, 3, 0);
    assert!(empty.iter().all(|x| x.to_bits() == 0.0f64.to_bits()));
}

/// The batch determinants read only the upper-left block, like `cw-math`: translation,
/// bottom row and (for 3×3) the last row and column do not change them.
#[test]
fn determinants_read_the_upper_left_block() {
    let m3 = [2.0, 1.0, 99.0, 3.0, 4.0, 99.0, 99.0, 99.0, 99.0];
    let mut d3 = [0.0f64; 1];
    cpu::determinant3(&m3, &mut d3);
    assert_eq!(d3[0], 5.0);
    let mut m4 = [0.0f64; 16];
    m4[0] = 2.0;
    m4[5] = 3.0;
    m4[10] = 4.0;
    m4[3] = 7.0;
    m4[15] = 5.0;
    m4[12] = 9.0;
    let mut d4 = [0.0f64; 1];
    cpu::determinant4(&m4, &mut d4);
    assert_eq!(d4[0], 24.0);
}
