//! CPU reference kernels checked against `cw-math` semantics (always run, no device needed).
//!
//! Every kernel is compared with the `cw-math` function that defines the same semantics; the
//! formulas match operation-for-operation, so differences beyond the global tolerance indicate
//! a real divergence.

use cw_compute::ComputeError;
use cw_compute::cpu;
use cw_math::{
    matrix3::Matrix3, matrix4::Matrix4, point::Point3, tolerance::Tolerance, vector::Vector3,
};
use proptest::prelude::*;

/// Cell-wise comparison tolerance used for kernel-vs-`cw-math` checks.
const TOL: Tolerance = Tolerance::GLOBAL;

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

/// Every pair of cells differs by at most the equal-vector tolerance.
fn cells_close(a: &[f64], b: &[f64], tol: Tolerance) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(x, y)| (x - y).abs() <= tol.equal_vector)
}

/// The singular rule of the inverse kernels: `|det| <= 1e-12`, NaN or infinite.
fn is_singular(det: f64) -> bool {
    !det.is_finite() || det.abs() <= cpu::SINGULAR_DETERMINANT_TOLERANCE
}

/// Full 3×3 determinant by expansion along the first column, with the sum of the magnitudes
/// of its terms (the scale its rounding error is measured against).
fn determinant3_reference(c: &[f64]) -> (f64, f64) {
    let minor =
        |r1: usize, r2: usize| c[3 * r1 + 1] * c[3 * r2 + 2] - c[3 * r1 + 2] * c[3 * r2 + 1];
    let terms = [c[0] * minor(1, 2), -c[3] * minor(0, 2), c[6] * minor(0, 1)];
    let scale = (0..3)
        .map(|r| (0..3).map(|k| c[3 * r + k].abs()).sum::<f64>())
        .product::<f64>();
    (terms.iter().sum(), scale)
}

/// Full 4×4 determinant by cofactor expansion along the first row, with a bound on the
/// magnitudes of its terms.
fn determinant4_reference(c: &[f64]) -> (f64, f64) {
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
        det += sign * c[col] * determinant3_reference(&minor).0;
    }
    let scale = (0..4)
        .map(|r| (0..4).map(|k| c[4 * r + k].abs()).sum::<f64>())
        .product::<f64>();
    (det, scale)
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
        prop_assert!(got.iter().zip(cells).all(|(x, y)| (x - y).abs() <= TOL.equal_vector));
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
        prop_assert!(cells_close(&got, &c, TOL));
    }

    /// `cpu::determinant3` is the full 3×3 determinant: it agrees with an expansion along the
    /// first column to rounding.
    #[test]
    fn determinant3_is_the_full_determinant(mats in cells(9 * 4)) {
        let n = mats.len() / 9;
        let mut got = vec![0.0f64; n];
        cpu::determinant3(&mats, &mut got);
        for i in 0..n {
            let c = &mats[9 * i..9 * i + 9];
            let (expect, scale) = determinant3_reference(c);
            prop_assert!((got[i] - expect).abs() <= 1e-12 * scale, "{} vs {}", got[i], expect);
        }
    }

    /// `cpu::determinant4` is the full 4×4 determinant: it agrees with a cofactor expansion
    /// along the first row to rounding.
    #[test]
    fn determinant4_is_the_full_determinant(mats in cells(16 * 4)) {
        let n = mats.len() / 16;
        let mut got = vec![0.0f64; n];
        cpu::determinant4(&mats, &mut got);
        for i in 0..n {
            let c = &mats[16 * i..16 * i + 16];
            let (expect, scale) = determinant4_reference(c);
            prop_assert!((got[i] - expect).abs() <= 1e-12 * scale, "{} vs {}", got[i], expect);
        }
    }

    /// `cpu::inverse3` reports exactly the matrices whose determinant is singular (and leaves
    /// them untouched); the others come back as inverses.
    #[test]
    fn inverse3_inverts_or_reports_singular(mats in cells(9 * 4)) {
        let n = mats.len() / 9;
        let mut det = vec![0.0f64; n];
        cpu::determinant3(&mats, &mut det);
        let expect_singular: Vec<usize> = (0..n).filter(|&i| is_singular(det[i])).collect();
        let mut got = vec![f64::NAN; mats.len()];
        let singular = cpu::inverse3(&mats, &mut got);
        prop_assert_eq!(&singular, &expect_singular);
        for i in 0..n {
            let m = &mats[9 * i..9 * i + 9];
            let inv = &got[9 * i..9 * i + 9];
            if expect_singular.contains(&i) {
                prop_assert!(inv.iter().all(|x| x.is_nan()));
            } else if well_conditioned(det[i], m, 3) {
                prop_assert!(product_is_identity(m, inv, 3));
            }
        }
    }

    /// `cpu::inverse4` follows the same contract as `inverse3`.
    #[test]
    fn inverse4_inverts_or_reports_singular(mats in cells(16 * 3)) {
        let n = mats.len() / 16;
        let mut det = vec![0.0f64; n];
        cpu::determinant4(&mats, &mut det);
        let expect_singular: Vec<usize> = (0..n).filter(|&i| is_singular(det[i])).collect();
        let mut got = vec![f64::NAN; mats.len()];
        let singular = cpu::inverse4(&mats, &mut got);
        prop_assert_eq!(&singular, &expect_singular);
        for i in 0..n {
            let m = &mats[16 * i..16 * i + 16];
            let inv = &got[16 * i..16 * i + 16];
            if expect_singular.contains(&i) {
                prop_assert!(inv.iter().all(|x| x.is_nan()));
            } else if well_conditioned(det[i], m, 4) {
                prop_assert!(product_is_identity(m, inv, 4));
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

/// Singular determinants (zero, tiny, or non-finite) are reported by `inverse3`/`inverse4`,
/// and the singular matrices are left untouched.
#[test]
fn singular_matrices_reported_and_left_untouched() {
    // 3×3 batch: zero matrix (det 0), rank-1 diagonal (det 0), identity with a[8] = 1e-12
    // (det exactly at the tolerance boundary → singular, |det| <= 1e-12).
    let mut mats3 = vec![0.0f64; 9];
    mats3[4] = 1.0;
    mats3[8] = 1.0;
    let rank1 = vec![1.0f64; 9]; // identical rows → det 0
    let mut boundary = vec![0.0f64; 9];
    boundary[0] = 1.0;
    boundary[4] = 1.0;
    boundary[8] = 1e-12;
    let mats3 = [mats3, rank1, boundary].concat();
    let mut dst3 = vec![f64::NAN; mats3.len()];
    let s3 = cpu::inverse3(&mats3, &mut dst3);
    assert_eq!(s3, vec![0, 1, 2]);
    assert!(dst3.iter().all(|x| x.is_nan()));

    // The same three cases as 4×4 diagonal batches: det = diag product.
    let mut m4 = vec![0.0f64; 3 * 16];
    for i in 0..3 {
        m4[16 * i] = 1.0;
        m4[16 * i + 5] = 1.0;
        m4[16 * i + 10] = 1.0;
        m4[16 * i + 15] = if i == 2 { 1e-12 } else { 0.5 };
    }
    // i = 0, 1: det 0.5, invertible; i = 2: det 1e-12, singular.
    let mut dst4 = vec![f64::NAN; m4.len()];
    let s4 = cpu::inverse4(&m4, &mut dst4);
    assert_eq!(s4, vec![2]);
    assert!(dst4[0..16].iter().all(|x| x.is_finite()));
    assert!(dst4[16..32].iter().all(|x| x.is_finite()));
    assert!(dst4[32..48].iter().all(|x| x.is_nan()));
    for i in [0usize, 1] {
        let det = cpu_determinant4_one(&m4[16 * i..16 * i + 16]);
        assert!(!is_singular(det));
    }
}

fn cpu_determinant4_one(cells: &[f64]) -> f64 {
    let mut dst = [0.0f64; 1];
    cpu::determinant4(cells, &mut dst);
    dst[0]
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

    // inverse4 over the same batch size: every reported singular index must have a singular
    // determinant, and every other matrix a finite inverse.
    let mut dst_inv = vec![f64::NAN; 16 * N];
    let singular = cpu::inverse4(&mats, &mut dst_inv);
    for i in 0..N {
        let det = cpu_determinant4_one(&mats[16 * i..16 * i + 16]);
        if singular.contains(&i) {
            assert!(
                is_singular(det),
                "matrix {i} reported singular but invertible"
            );
            assert!(dst_inv[16 * i..16 * i + 16].iter().all(|x| x.is_nan()));
        } else {
            assert!(!is_singular(det), "matrix {i} is singular but was inverted");
            assert!(dst_inv[16 * i..16 * i + 16].iter().all(|x| x.is_finite()));
        }
    }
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
            let mut expect = 0.0;
            for p in 0..K {
                expect += a[i * K + p] * b[p * N + j];
            }
            assert!(
                (dst[i * N + j] - expect).abs() <= 1e-12,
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
    assert!(cells_close(&dst, &expect.as_array(), TOL));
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
