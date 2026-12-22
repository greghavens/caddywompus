//! Arithmetic on placement matrices ([`Transform`]): composition along an occurrence
//! path, the inverse that removes a parent placement from the front of a path's
//! placement, and the checks a placement argument must pass.
//!
//! A placement is a row-major 4x4 matrix whose last column holds the translation, so a
//! point `p` maps to `M * p`. The placement of an occurrence seen through a path is the
//! product of the placements along the path, outermost first: `T(a + b) = T(a) * T(b)`.

use crate::types::{IDENTITY, Transform};

/// The product `a * b` (apply `b` first, then `a`).
#[must_use]
pub fn multiply(a: &Transform, b: &Transform) -> Transform {
    let mut out = [0.0; 16];
    for r in 0..4 {
        for c in 0..4 {
            let mut s = 0.0;
            for k in 0..4 {
                s += a[r * 4 + k] * b[k * 4 + c];
            }
            out[r * 4 + c] = s;
        }
    }
    out
}

/// The product of the placements in order, outermost first (the identity for none).
#[must_use]
pub fn compose<'a>(placements: impl IntoIterator<Item = &'a Transform>) -> Transform {
    placements
        .into_iter()
        .fold(IDENTITY, |acc, t| multiply(&acc, t))
}

/// The 4x4 determinant.
#[must_use]
pub fn determinant(m: &Transform) -> f64 {
    let inv = cofactors(m);
    m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12]
}

/// The inverse, or `None` for a singular matrix.
#[must_use]
pub fn inverse(m: &Transform) -> Option<Transform> {
    let inv = cofactors(m);
    let det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    if det == 0.0 || !det.is_finite() {
        return None;
    }
    let mut out = [0.0; 16];
    for (o, v) in out.iter_mut().zip(inv.iter()) {
        *o = v / det;
    }
    Some(out)
}

/// The adjugate (transposed cofactor matrix), laid out so that `m * adj = det * I`.
fn cofactors(m: &Transform) -> Transform {
    let mut inv = [0.0; 16];
    inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15]
        + m[9] * m[7] * m[14]
        + m[13] * m[6] * m[11]
        - m[13] * m[7] * m[10];
    inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15]
        - m[8] * m[7] * m[14]
        - m[12] * m[6] * m[11]
        + m[12] * m[7] * m[10];
    inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15]
        + m[8] * m[7] * m[13]
        + m[12] * m[5] * m[11]
        - m[12] * m[7] * m[9];
    inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14]
        - m[8] * m[6] * m[13]
        - m[12] * m[5] * m[10]
        + m[12] * m[6] * m[9];
    inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15]
        - m[9] * m[3] * m[14]
        - m[13] * m[2] * m[11]
        + m[13] * m[3] * m[10];
    inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15]
        + m[8] * m[3] * m[14]
        + m[12] * m[2] * m[11]
        - m[12] * m[3] * m[10];
    inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15]
        - m[8] * m[3] * m[13]
        - m[12] * m[1] * m[11]
        + m[12] * m[3] * m[9];
    inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14]
        + m[8] * m[2] * m[13]
        + m[12] * m[1] * m[10]
        - m[12] * m[2] * m[9];
    inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15]
        + m[5] * m[3] * m[14]
        + m[13] * m[2] * m[7]
        - m[13] * m[3] * m[6];
    inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15]
        - m[4] * m[3] * m[14]
        - m[12] * m[2] * m[7]
        + m[12] * m[3] * m[6];
    inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15]
        + m[4] * m[3] * m[13]
        + m[12] * m[1] * m[7]
        - m[12] * m[3] * m[5];
    inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14]
        - m[4] * m[2] * m[13]
        - m[12] * m[1] * m[6]
        + m[12] * m[2] * m[5];
    inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11]
        - m[5] * m[3] * m[10]
        - m[9] * m[2] * m[7]
        + m[9] * m[3] * m[6];
    inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11]
        + m[4] * m[3] * m[10]
        + m[8] * m[2] * m[7]
        - m[8] * m[3] * m[6];
    inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11]
        - m[4] * m[3] * m[9]
        - m[8] * m[1] * m[7]
        + m[8] * m[3] * m[5];
    inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10]
        + m[4] * m[2] * m[9]
        + m[8] * m[1] * m[6]
        - m[8] * m[2] * m[5];
    inv
}

/// Removes the parent placement from the front of a full placement:
/// `parent⁻¹ * full`. `None` when the parent placement is singular.
#[must_use]
pub fn pop_front(parent: &Transform, full: &Transform) -> Option<Transform> {
    inverse(parent).map(|p| multiply(&p, full))
}

/// Whether every element is finite.
#[must_use]
pub fn is_finite(m: &Transform) -> bool {
    m.iter().all(|v| v.is_finite())
}

/// Maps a point through a placement.
#[must_use]
pub fn apply_point(m: &Transform, p: [f64; 3]) -> [f64; 3] {
    let mut out = [0.0; 3];
    for (r, o) in out.iter_mut().enumerate() {
        *o = m[r * 4] * p[0] + m[r * 4 + 1] * p[1] + m[r * 4 + 2] * p[2] + m[r * 4 + 3];
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::translation;

    fn rot_z(a: f64) -> Transform {
        let (s, c) = a.sin_cos();
        [
            c, -s, 0.0, 0.0, //
            s, c, 0.0, 0.0, //
            0.0, 0.0, 1.0, 0.0, //
            0.0, 0.0, 0.0, 1.0,
        ]
    }

    fn near(a: &Transform, b: &Transform) {
        for (x, y) in a.iter().zip(b.iter()) {
            assert!((x - y).abs() < 1e-12, "{a:?} != {b:?}");
        }
    }

    #[test]
    fn composition_applies_the_inner_placement_first() {
        // A parent at (10, 0, 0) turned a quarter about Z, its child at (0, 3, 0) in the
        // parent: the child's origin lands at (10 - 3, 0, 0).
        let parent = multiply(
            &translation(10.0, 0.0, 0.0),
            &rot_z(std::f64::consts::FRAC_PI_2),
        );
        let child = translation(0.0, 3.0, 0.0);
        let full = compose([&parent, &child]);
        let o = apply_point(&full, [0.0, 0.0, 0.0]);
        assert!((o[0] - 7.0).abs() < 1e-12 && o[1].abs() < 1e-12 && o[2] == 0.0);
        near(&compose(std::iter::empty()), &IDENTITY);
    }

    #[test]
    fn inverse_and_pop_front_undo_the_parent() {
        let parent = multiply(&translation(1.0, 2.0, 3.0), &rot_z(0.3));
        let child = multiply(&rot_z(-1.1), &translation(-4.0, 0.5, 2.0));
        let full = multiply(&parent, &child);
        near(&pop_front(&parent, &full).unwrap(), &child);
        near(&multiply(&inverse(&parent).unwrap(), &parent), &IDENTITY);
        assert!((determinant(&parent) - 1.0).abs() < 1e-12);
        let mut singular = IDENTITY;
        singular[0] = 0.0;
        assert!(inverse(&singular).is_none());
        assert!(!is_finite(&[f64::NAN; 16]));
    }
}
