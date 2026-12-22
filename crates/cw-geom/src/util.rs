//! Internal helpers: finiteness checks, similarity transforms and unit vectors.

use cw_math::{Matrix3, Matrix4, Point2, Point3, Vector2, Vector3};

use crate::conventions::UNIFORM_SCALE_RELATIVE_TOLERANCE;
use crate::error::{GeomError, invalid};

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

/// All components finite.
#[inline]
pub(crate) fn finite2(v: Vector2) -> bool {
    v.x.is_finite() && v.y.is_finite()
}

/// All coordinates finite.
#[inline]
pub(crate) fn finite_p2(p: Point2) -> bool {
    p.x.is_finite() && p.y.is_finite()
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

/// cw-geom's guarded normalisation: scales to unit length only when the length is above the
/// equal-vector tolerance, otherwise returns the vector unchanged; no overflow for huge vectors.
/// Above the tolerance the returned vector is unit-length; at or below it the input comes back
/// unchanged. A concrete readback of the unchanged branch: a plane built from 1e-8-scale
/// directions reads its normal back as the raw cross product, unchanged (registry).
#[inline]
pub(crate) fn normalized_guarded3(v: Vector3) -> Vector3 {
    if v.length() > cw_math::Tolerance::GLOBAL.equal_vector {
        unit_scaled3(v)
    } else {
        v
    }
}

/// The unit vector of `v`, or `Err(message)` when `v` is zero-length under the global
/// tolerance or not finite.
#[inline]
pub(crate) fn unit3(v: Vector3, message: &'static str) -> Result<Vector3, GeomError> {
    if !finite3(v) || v.is_zero_length() {
        return invalid(message);
    }
    Ok(unit_scaled3(v))
}

/// The unit vector of `v`, or `Err(message)` when `v` is zero-length under the global
/// tolerance or not finite.
#[inline]
pub(crate) fn unit2(v: Vector2, message: &'static str) -> Result<Vector2, GeomError> {
    if !finite2(v) || v.is_zero_length() {
        return invalid(message);
    }
    Ok(unit_scaled2(v))
}

/// `n × r`, normalised, for unit `n` and a unit `r` perpendicular to it (renormalised to
/// remove rounding).
#[inline]
pub(crate) fn second_axis(n: Vector3, r: Vector3) -> Vector3 {
    n.cross(r).normalized()
}

/// A similarity transform's scale and handedness.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Similarity {
    /// Uniform scale factor (> 0).
    pub scale: f64,
    /// True when the transform reverses orientation (negative determinant).
    pub mirror: bool,
}

/// The message of every `transformBy` rejection.
pub(crate) const MATRIX_MESSAGE: &str = "invalid argument for matrix";

/// `length · scale` for a transformed radius, or `invalid argument for matrix` when the result
/// overflows, or underflows to zero from a positive length.
#[inline]
pub(crate) fn scaled_length(length: f64, scale: f64) -> Result<f64, GeomError> {
    let r = length * scale;
    if r.is_finite() && (r > 0.0) == (length > 0.0) {
        Ok(r)
    } else {
        invalid(MATRIX_MESSAGE)
    }
}

/// `Ok(point)` when the transformed point is finite, otherwise `invalid argument for matrix`.
#[inline]
pub(crate) fn finite_point3(p: Point3) -> Result<Point3, GeomError> {
    if finite_p3(p) {
        Ok(p)
    } else {
        invalid(MATRIX_MESSAGE)
    }
}

#[inline]
fn similarity_of_columns<const N: usize>(cols: [[f64; N]; N]) -> Option<f64> {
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
    Some(l0.sqrt())
}

/// Checks that `m` is affine (bottom row `0 0 0 1`).
#[inline]
pub(crate) fn check_affine4(m: &Matrix4) -> Result<(), GeomError> {
    let r = m.m[3];
    if r == [0.0, 0.0, 0.0, 1.0] && m.m.iter().flatten().all(|x| x.is_finite()) {
        Ok(())
    } else {
        invalid(MATRIX_MESSAGE)
    }
}

/// Checks that `m` is affine (bottom row `0 0 1`).
#[inline]
pub(crate) fn check_affine3(m: &Matrix3) -> Result<(), GeomError> {
    let r = m.m[2];
    if r == [0.0, 0.0, 1.0] && m.m.iter().flatten().all(|x| x.is_finite()) {
        Ok(())
    } else {
        invalid(MATRIX_MESSAGE)
    }
}

/// The similarity parameters of an affine 3D matrix, or `invalid argument for matrix` when it is
/// not affine, has a non-uniform scale or shear, or is singular.
pub(crate) fn similarity4(m: &Matrix4) -> Result<Similarity, GeomError> {
    check_affine4(m)?;
    let a = &m.m;
    let cols = [
        [a[0][0], a[1][0], a[2][0]],
        [a[0][1], a[1][1], a[2][1]],
        [a[0][2], a[1][2], a[2][2]],
    ];
    let scale = similarity_of_columns(cols).ok_or(GeomError::InvalidArgument(MATRIX_MESSAGE))?;
    let c0 = Vector3::new(cols[0][0], cols[0][1], cols[0][2]);
    let c1 = Vector3::new(cols[1][0], cols[1][1], cols[1][2]);
    let c2 = Vector3::new(cols[2][0], cols[2][1], cols[2][2]);
    let det = c0.cross(c1).dot(c2);
    Ok(Similarity {
        scale,
        mirror: det < 0.0,
    })
}

/// The similarity parameters of an affine 2D matrix (see [`similarity4`]).
pub(crate) fn similarity3(m: &Matrix3) -> Result<Similarity, GeomError> {
    check_affine3(m)?;
    let a = &m.m;
    let cols = [[a[0][0], a[1][0]], [a[0][1], a[1][1]]];
    let scale = similarity_of_columns(cols).ok_or(GeomError::InvalidArgument(MATRIX_MESSAGE))?;
    let det = cols[0][0] * cols[1][1] - cols[0][1] * cols[1][0];
    Ok(Similarity {
        scale,
        mirror: det < 0.0,
    })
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
        let s = similarity4(&m).unwrap();
        assert_eq!(s.scale, 2.0);
        assert!(s.mirror);
        m.m[2][2] = 3.0;
        assert_eq!(
            similarity4(&m).unwrap_err(),
            GeomError::InvalidArgument("invalid argument for matrix")
        );
        let mut p = Matrix4::IDENTITY;
        p.m[3][0] = 1.0;
        assert!(similarity4(&p).is_err());
        let mut s2 = Matrix3::IDENTITY;
        s2.m[0][1] = 1.0;
        assert!(similarity3(&s2).is_err());
        let r = Matrix3::rotation(0.3, Point2::ORIGIN);
        let s = similarity3(&r).unwrap();
        assert!((s.scale - 1.0).abs() < 1e-15 && !s.mirror);
    }

    #[test]
    fn units() {
        assert!(unit3(Vector3::new(0.0, 0.0, 1e-13), "m").is_err());
        assert_eq!(unit3(Vector3::new(0.0, 0.0, 2.0), "m"), Ok(Vector3::Z));
        assert!(unit3(Vector3::new(f64::NAN, 0.0, 1.0), "m").is_err());
        let u = unit2(Vector2::new(3.0, 4.0), "m").unwrap();
        assert!((u.x - 0.6).abs() < 1e-15 && (u.y - 0.8).abs() < 1e-15);
        assert!(unit2(Vector2::ZERO, "m").is_err());
        assert_eq!(perp(Vector2::X), Vector2::Y);
    }
}
