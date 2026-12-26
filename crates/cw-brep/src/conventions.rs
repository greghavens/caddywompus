//! Fusion tolerances and predicate rules (§2.1, §5.4 of the feature map).
//!
//! All lengths are centimetres; all angles are radians. The gTol tolerances are
//! Fusion's geometric tolerances; its API uses them for every point/vector
//! equality and predicate test in the transient geometry layer.

use cw_math::{MathError, Point3, Tolerance, Vector3};

/// The point-equality tolerance: two points are equal when their squared
/// distance is at most `(1e-10)^2` (boundary inclusive).
pub const POINT_EQUALITY_TOL: f64 = 1e-10;

/// The vector-equality tolerance: two vectors are equal when the length of
/// their difference is at most `1e-12`.
pub const VECTOR_EQUALITY_TOL: f64 = 1e-12;

/// The modelling kernel's point tolerance (cm): the value `Application.pointTolerance`
/// reports. The kernel operations (primitive construction, wire joining, coplanarity,
/// silhouettes, imprint coincidence) compare lengths and distances against it; the
/// transient geometry layer keeps the tighter gTol of [`POINT_EQUALITY_TOL`].
pub const KERNEL_POINT_TOL: f64 = 1e-6;

/// The largest gap the body converter closes when it merges coincident vertices and
/// absorbs a vertex lying off its edge curve (cm). Gaps up to this size become one
/// tolerant vertex; a single-co-edge loop whose two ends are farther apart than this is
/// an open loop.
pub const CONVERTER_GAP_TOL: f64 = 0.05;

/// Point equality: `‖p − q‖² ≤ (1e-10)²`, boundary inclusive.
#[must_use]
pub fn points_equal(p: Point3, q: Point3) -> bool {
    let d = p - q;
    d.length_squared() <= POINT_EQUALITY_TOL * POINT_EQUALITY_TOL
}

/// Vector equality: `‖a − b‖ ≤ 1e-12`, boundary inclusive.
#[must_use]
pub fn vectors_equal(a: Vector3, b: Vector3) -> bool {
    (a - b).length() <= VECTOR_EQUALITY_TOL
}

/// Parallelism test result: either a verdict or the class-specific failure.
pub type ParallelResult = Result<bool, MathError>;

/// Perpendicularity test result: either a verdict or the class-specific failure.
pub type PerpendicularResult = Result<bool, MathError>;

/// `a` is parallel to `b` when both are normalised and the normalised
/// difference length is within the vector tolerance; anti-parallel counts.
/// Zero-length inputs fail with the class-specific message (error 100).
pub fn vectors_parallel(a: Vector3, b: Vector3) -> ParallelResult {
    match zero_length_check(a, b, false) {
        Ok(()) => {
            let na = a.normalized();
            let nb = b.normalized();
            Ok(vectors_equal(na, nb) || vectors_equal(na, -nb))
        }
        Err(e) => Err(e),
    }
}

/// `a` is perpendicular to `b` when `|dot(na, nb)| ≤ 1e-12` (boundary
/// inclusive); zero-length inputs fail with the class-specific message
/// (error 100).
pub fn vectors_perpendicular(a: Vector3, b: Vector3) -> PerpendicularResult {
    match zero_length_check(a, b, true) {
        Ok(()) => {
            let na = a.normalized();
            let nb = b.normalized();
            let d = na.dot(nb).abs();
            Ok(d <= VECTOR_EQUALITY_TOL)
        }
        Err(e) => Err(e),
    }
}

fn zero_length_check(a: Vector3, b: Vector3, perpendicular: bool) -> Result<(), MathError> {
    let tol = Tolerance::new(POINT_EQUALITY_TOL, VECTOR_EQUALITY_TOL);
    if a.is_zero_length_with(tol) || b.is_zero_length_with(tol) {
        return Err(if perpendicular {
            MathError::ZeroLengthPerpendicularTest
        } else {
            MathError::ZeroLengthParallelTest
        });
    }
    Ok(())
}

/// The U-axis rule Fusion's plane geometry uses (settled behaviour):
/// `gOrthoVector` returns `(-n_y, n_x, 0)` when `‖n_x‖ ≥ 1/64` or
/// `‖n_y‖ ≥ 1/64`, else `(n_z, 0, -n_x)`; if that result is zero within
/// `1e-24` (squared) it falls back to `(-n_y, n_x, 0)`. The result is
/// normalised.
#[must_use]
pub fn plane_u_axis(normal: Vector3) -> Vector3 {
    const SIXTY_FOURTH: f64 = 1.0 / 64.0;
    const ZERO_GUARD_SQUARED: f64 = 1e-24;
    let (ux, uy, uz) = if normal.x.abs() >= SIXTY_FOURTH || normal.y.abs() >= SIXTY_FOURTH {
        (-normal.y, normal.x, 0.0)
    } else {
        (normal.z, 0.0, -normal.x)
    };
    let u = Vector3::new(ux, uy, uz);
    let u = if u.length_squared() <= ZERO_GUARD_SQUARED {
        Vector3::new(-normal.y, normal.x, 0.0)
    } else {
        u
    };
    u.normalized()
}

/// The V axis completing the right-handed frame `(U, V, N)`: V = N × U,
/// normalised.
#[must_use]
pub fn plane_v_axis(normal: Vector3) -> Vector3 {
    let u = plane_u_axis(normal);
    normal.cross(u).normalized()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gtol_constants_pin_the_global_tolerance() {
        // The settled §2.1 values: equal-point 1e-10 cm (squared-distance test),
        // equal-vector 1e-12 cm (length-of-difference test).
        assert_eq!(POINT_EQUALITY_TOL, 1e-10);
        assert_eq!(VECTOR_EQUALITY_TOL, 1e-12);
        assert_eq!(POINT_EQUALITY_TOL, Tolerance::GLOBAL.equal_point);
        assert_eq!(VECTOR_EQUALITY_TOL, Tolerance::GLOBAL.equal_vector);
    }

    #[test]
    fn point_equality_boundary_inclusive() {
        let p = Point3::new(0.0, 0.0, 0.0);
        assert!(points_equal(p, Point3::new(1e-11, 0.0, 0.0)));
        assert!(points_equal(p, Point3::new(1e-10, 0.0, 0.0)));
        assert!(!points_equal(p, Point3::new(1.1e-10, 0.0, 0.0)));
    }

    #[test]
    fn vector_equality_boundary_inclusive() {
        let a = Vector3::new(0.0, 0.0, 0.0);
        assert!(vectors_equal(a, Vector3::new(1e-13, 0.0, 0.0)));
        assert!(vectors_equal(a, Vector3::new(1e-12, 0.0, 0.0)));
        assert!(!vectors_equal(a, Vector3::new(1.1e-12, 0.0, 0.0)));
    }

    #[test]
    fn parallel_anti_parallel_counts() {
        let x = Vector3::new(1.0, 0.0, 0.0);
        assert_eq!(vectors_parallel(x, -x), Ok(true));
        assert_eq!(vectors_parallel(x, x), Ok(true));
        assert_eq!(vectors_parallel(x, Vector3::new(0.0, 1.0, 0.0)), Ok(false));
    }

    #[test]
    fn parallel_boundary_inclusive() {
        // |dot| at the tolerance counts as parallel (normalized-difference rule).
        let x = Vector3::new(1.0, 0.0, 0.0);
        // Angle such that normalized difference length ≈ 1e-12: tiny rotation.
        let eps = 1e-13;
        let near = Vector3::new(1.0, eps, 0.0);
        assert_eq!(vectors_parallel(x, near), Ok(true));
    }

    #[test]
    fn perpendicular_boundary_inclusive() {
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        assert_eq!(vectors_perpendicular(x, y), Ok(true));
        // |dot| of the normalised vectors exactly at the tolerance: boundary inclusive.
        let at = Vector3::new(1e-12, 1.0, 0.0).normalized();
        assert_eq!(vectors_perpendicular(x, at), Ok(true));
        let over = Vector3::new(1.1e-12, 1.0, 0.0).normalized();
        assert_eq!(vectors_perpendicular(x, over), Ok(false));
    }

    #[test]
    fn zero_length_predicates_fail_class_specific() {
        let zero = Vector3::new(0.0, 0.0, 0.0);
        let x = Vector3::new(1.0, 0.0, 0.0);
        assert_eq!(
            vectors_parallel(zero, x),
            Err(MathError::ZeroLengthParallelTest)
        );
        assert_eq!(
            vectors_perpendicular(zero, x),
            Err(MathError::ZeroLengthPerpendicularTest)
        );
        assert_eq!(
            vectors_parallel(x, zero),
            Err(MathError::ZeroLengthParallelTest)
        );
        assert_eq!(
            vectors_perpendicular(x, zero),
            Err(MathError::ZeroLengthPerpendicularTest)
        );
    }

    #[test]
    fn plane_u_axis_rule() {
        // |n_x| ≥ 1/64 → U = (-n_y, n_x, 0), normalised.
        let n = Vector3::new(0.5, 0.0, 0.8).normalized();
        assert_eq!(plane_u_axis(n), Vector3::new(0.0, 1.0, 0.0).normalized());
        // |n_x| < 1/64 → U = (n_z, 0, -n_x), normalised. Recorded test vector (0.01, 0, 1).
        let n = Vector3::new(0.01, 0.0, 1.0);
        assert_eq!(plane_u_axis(n), Vector3::new(1.0, 0.0, -0.01).normalized());
        // Fallback: result zero within 1e-24 (squared) → (-n_y, n_x, 0), then normalised.
        // n = (0, 1.1e-12, 1e-12) is a valid (non-gTol-zero) normal; the second branch
        // gives (1e-12, 0, 0), squared length 1e-24 → fallback (-1.1e-12, 0, 0) → (-1, 0, 0).
        let n = Vector3::new(0.0, 1.1e-12, 1e-12);
        assert_eq!(plane_u_axis(n), Vector3::new(-1.0, 0.0, 0.0));
        // Right-handed (U, V, N) with V = N × U, normalised.
        let n = Vector3::new(0.2, 0.5, 0.8).normalized();
        let u = plane_u_axis(n);
        let v = plane_v_axis(n);
        assert!(vectors_perpendicular(u, n).unwrap_or(false));
        assert!(vectors_perpendicular(v, u).unwrap_or(false));
        assert!((u.cross(v).normalized() - n).length() < 1e-12);
    }
}
