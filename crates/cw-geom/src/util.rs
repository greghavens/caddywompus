//! Internal helpers: finiteness checks, similarity transforms and unit vectors.

use cw_math::{Matrix3, Matrix4, Point2, Point3, Vector2, Vector3};

use crate::conventions::UNIFORM_SCALE_RELATIVE_TOLERANCE;

/// All components finite.
#[inline]
pub(crate) fn finite3(v: Vector3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// All coordinates finite.
#[inline]
pub(crate) fn finite_p3(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

/// The unit vector along a non-zero, finite `v`, robust against overflow and underflow of the
/// squared length: when that is not a normal finite number, `v` is first divided by its
/// largest component. A zero or non-finite `v` is returned unchanged.
#[inline]
pub(crate) fn unit_scaled3(v: Vector3) -> Vector3 {
    let l2 = v.length_squared();
    if l2.is_finite() && l2 >= f64::MIN_POSITIVE {
        return v * (1.0 / l2.sqrt());
    }
    let m = v.x.abs().max(v.y.abs()).max(v.z.abs());
    if !(m > 0.0 && m.is_finite()) {
        return v;
    }
    let w = v / m;
    w * (1.0 / w.length())
}

/// The 2D counterpart of [`unit_scaled3`].
#[inline]
pub(crate) fn unit_scaled2(v: Vector2) -> Vector2 {
    let l2 = v.length_squared();
    if l2.is_finite() && l2 >= f64::MIN_POSITIVE {
        return v * (1.0 / l2.sqrt());
    }
    let m = v.x.abs().max(v.y.abs());
    if !(m > 0.0 && m.is_finite()) {
        return v;
    }
    let w = v / m;
    w * (1.0 / w.length())
}

/// `v` scaled to unit length when its length is above `1e-12`, otherwise unchanged (the
/// geometry library's own normalisation of stored directions).
#[inline]
pub(crate) fn guarded_unit2(v: Vector2) -> Vector2 {
    if v.length() > 1e-12 {
        unit_scaled2(v)
    } else {
        v
    }
}

/// A conic frame mapped by a 2D matrix: the centre through the full matrix (with the
/// perspective divide), both axes through the linear part and then divided by the length `L`
/// of the mapped first axis, so `(centre, x, y, L)` with every radius to be multiplied by `L`:
/// each point of the conic maps to the exact image of its point.
#[inline]
pub(crate) fn map_conic_frame2(
    m: &Matrix3,
    center: Point2,
    x: Vector2,
    y: Vector2,
) -> (Point2, Vector2, Vector2, f64) {
    let mx = m.transform_vector(x);
    let l = mx.length();
    (
        m.transform_point(center),
        mx / l,
        m.transform_vector(y) / l,
        l,
    )
}

/// The 3D counterpart of [`map_conic_frame2`].
#[inline]
pub(crate) fn map_conic_frame3(
    m: &Matrix4,
    center: Point3,
    x: Vector3,
    y: Vector3,
) -> (Point3, Vector3, Vector3, f64) {
    let mx = m.transform_vector(x);
    let l = mx.length();
    (
        m.transform_point(center),
        mx / l,
        m.transform_vector(y) / l,
        l,
    )
}

/// cw-geom's guarded normalisation: scales to unit length only when the length is above the
/// equal-vector tolerance, otherwise returns the vector unchanged; no overflow for huge vectors.
/// Above the tolerance the returned vector is unit-length; at or below it the input comes back
/// unchanged: a plane built from 1e-8-scale directions returns its normal as the raw cross
/// product.
#[inline]
pub(crate) fn normalized_guarded3(v: Vector3) -> Vector3 {
    if v.length() > cw_math::Tolerance::GLOBAL.equal_vector {
        unit_scaled3(v)
    } else {
        v
    }
}

/// A similarity transform's uniform scale.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Similarity {
    /// Uniform scale factor (> 0).
    pub scale: f64,
}

/// The uniform scale of a linear part given by its columns, or `None` when the columns are
/// not of equal length and pairwise orthogonal within the relative tolerance. The columns are
/// divided by their largest entry first, so huge and tiny scales neither overflow nor
/// underflow.
#[inline]
fn similarity_of_columns<const N: usize>(mut cols: [[f64; N]; N]) -> Option<f64> {
    let m = cols.iter().flatten().fold(0.0_f64, |m, x| m.max(x.abs()));
    if !(m > 0.0 && m.is_finite()) {
        return None;
    }
    for x in cols.iter_mut().flatten() {
        *x /= m;
    }
    let len2 = |c: &[f64; N]| c.iter().map(|x| x * x).sum::<f64>();
    let l0 = len2(&cols[0]);
    if !(l0.is_finite() && l0 > 0.0) {
        return None;
    }
    let tol = UNIFORM_SCALE_RELATIVE_TOLERANCE * l0;
    for i in 0..N {
        if (len2(&cols[i]) - l0).abs() > tol {
            return None;
        }
        for j in (i + 1)..N {
            let d: f64 = cols[i].iter().zip(cols[j].iter()).map(|(a, b)| a * b).sum();
            if d.abs() > tol {
                return None;
            }
        }
    }
    Some(l0.sqrt() * m)
}

/// The uniform scale of an affine 3D similarity, or `None` when the matrix is not affine,
/// not finite, has a non-uniform scale or shear, or is singular.
pub(crate) fn similarity4(m: &Matrix4) -> Option<Similarity> {
    let a = &m.m;
    if a[3] != [0.0, 0.0, 0.0, 1.0] || !a.iter().flatten().all(|x| x.is_finite()) {
        return None;
    }
    let cols = [
        [a[0][0], a[1][0], a[2][0]],
        [a[0][1], a[1][1], a[2][1]],
        [a[0][2], a[1][2], a[2][2]],
    ];
    similarity_of_columns(cols).map(|scale| Similarity { scale })
}

/// Rotates a 2D vector by +90°.
#[inline]
pub(crate) fn perp(v: Vector2) -> Vector2 {
    Vector2::new(-v.y, v.x)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn similarity_detection() {
        let mut m = Matrix4::IDENTITY;
        assert_eq!(similarity4(&m).unwrap().scale, 1.0);
        m.m[0][0] = -2.0;
        m.m[1][1] = 2.0;
        m.m[2][2] = 2.0;
        assert_eq!(similarity4(&m).unwrap().scale, 2.0);
        m.m[2][2] = 3.0;
        assert!(similarity4(&m).is_none());
        let mut p = Matrix4::IDENTITY;
        p.m[3][0] = 1.0;
        assert!(similarity4(&p).is_none());
    }

    #[test]
    fn units() {
        assert_eq!(unit_scaled3(Vector3::new(0.0, 0.0, 2.0)), Vector3::Z);
        assert_eq!(unit_scaled3(Vector3::ZERO), Vector3::ZERO);
        let u = unit_scaled2(Vector2::new(3.0, 4.0));
        assert!((u.x - 0.6).abs() < 1e-15 && (u.y - 0.8).abs() < 1e-15);
        assert_eq!(
            guarded_unit2(Vector2::new(0.0, 1e-13)),
            Vector2::new(0.0, 1e-13)
        );
        assert_eq!(perp(Vector2::X), Vector2::Y);
    }
}
