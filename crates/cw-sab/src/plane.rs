//! The U axis a restored plane ends up with.
//!
//! A plane stores its root point, its normal and, from version 10300 on, a U axis and a
//! logical. A restore keeps the stored axis only when it is perpendicular to the normal and not
//! zero; otherwise it builds a new one, with a warning when an axis was stored. Building one
//! fails only for a zero normal with a zero stored axis, which stops the restore.

use crate::header::{FUSION_RESABS, FUSION_RESNOR};

/// The code of the hard error raised when no U axis can be built.
pub const NO_U_AXIS_CODE: u32 = 73007;

/// The code of the warning given when a stored U axis is replaced.
pub const U_AXIS_REPLACED_CODE: u32 = 73010;

/// What a restore does with a plane's U axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum UAxis {
    /// The stored axis is kept as read.
    Kept([f64; 3]),
    /// A new axis replaces the stored one (or stands in for one the stream does not carry).
    /// `warned` is true when a stored axis was replaced, which the kernel reports with warning
    /// [`U_AXIS_REPLACED_CODE`].
    Built {
        /// The new axis. It is the stored axis projected into the plane, which is not
        /// normalised, unless that projection is zero; then it is a unit axis across the
        /// normal.
        axis: [f64; 3],
        /// Whether a stored axis was replaced.
        warned: bool,
    },
    /// No axis can be built: the restore stops with hard error [`NO_U_AXIS_CODE`].
    Fails,
}

/// The U axis a restore gives a plane with unit normal `normal` (as the unit vector read
/// returned it) and the stored axis `stored`, or `None` below version 10300, where the stream
/// carries no axis.
pub fn restored_u_axis(normal: [f64; 3], stored: Option<[f64; 3]>) -> UAxis {
    let Some(u) = stored else {
        return built([0.0; 3], normal, false);
    };
    if perpendicular(normal, u, FUSION_RESNOR) && !is_zero(u, FUSION_RESABS) {
        return UAxis::Kept(u);
    }
    built(u, normal, true)
}

fn built(u: [f64; 3], n: [f64; 3], warned: bool) -> UAxis {
    match generate(u, n) {
        Some(axis) => UAxis::Built { axis, warned },
        None => UAxis::Fails,
    }
}

/// The kernel's axis generation: the axis projected into the plane, or if that is zero, the
/// first of `y × n` and `x × n` not zero within 0.5, normalised.
fn generate(u: [f64; 3], n: [f64; 3]) -> Option<[f64; 3]> {
    let d = n[0] * u[0] + n[1] * u[1] + n[2] * u[2];
    let p = [u[0] - d * n[0], u[1] - d * n[1], u[2] - d * n[2]];
    if !is_zero(p, FUSION_RESABS) {
        return Some(p);
    }
    let mut q = across(n, [0.0, 1.0, 0.0]);
    if is_zero(q, 0.5) {
        q = across(n, [1.0, 0.0, 0.0]);
    }
    let len = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt();
    if len == 0.0 {
        return None;
    }
    Some([q[0] / len, q[1] / len, q[2] / len])
}

/// `a × n` with the kernel's operand order.
fn across(n: [f64; 3], a: [f64; 3]) -> [f64; 3] {
    [
        n[2] * a[1] - n[1] * a[2],
        n[0] * a[2] - a[0] * n[2],
        a[0] * n[1] - n[0] * a[1],
    ]
}

/// The kernel's test that a vector lies within `tol` of zero: every component within `tol`
/// and the squared length at most `tol²`. A NaN component is never zero.
fn is_zero(v: [f64; 3], tol: f64) -> bool {
    v.iter().all(|&c| -tol <= c && c <= tol) && v[1] * v[1] + v[0] * v[0] + v[2] * v[2] <= tol * tol
}

/// The kernel's test that a vector is perpendicular to a unit vector: the squared dot product
/// at most the vector's squared length times `tol²`.
fn perpendicular(n: [f64; 3], v: [f64; 3], tol: f64) -> bool {
    let d = v[1] * n[1] + v[0] * n[0] + v[2] * n[2];
    d * d <= (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) * tol * tol
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_perpendicular_axis_is_kept() {
        assert_eq!(
            restored_u_axis([0.0, 0.0, 1.0], Some([2.0, 0.0, 0.0])),
            UAxis::Kept([2.0, 0.0, 0.0])
        );
    }

    #[test]
    fn a_slanted_axis_is_projected_without_normalising() {
        assert_eq!(
            restored_u_axis([0.0, 0.0, 1.0], Some([2.0, 0.0, 1.0])),
            UAxis::Built {
                axis: [2.0, 0.0, 0.0],
                warned: true
            }
        );
    }

    #[test]
    fn a_zero_axis_is_built_across_the_normal() {
        assert_eq!(
            restored_u_axis([0.0, 0.0, 1.0], Some([0.0; 3])),
            UAxis::Built {
                axis: [1.0, 0.0, 0.0],
                warned: true
            }
        );
        // A normal along y makes y × n zero, so x × n is used.
        assert_eq!(
            restored_u_axis([0.0, 1.0, 0.0], None),
            UAxis::Built {
                axis: [0.0, 0.0, 1.0],
                warned: false
            }
        );
    }

    #[test]
    fn a_zero_normal_with_a_zero_axis_fails() {
        assert_eq!(
            restored_u_axis([0.0; 3], Some([1e-7, 0.0, 0.0])),
            UAxis::Fails
        );
        assert_eq!(restored_u_axis([0.0; 3], None), UAxis::Fails);
        // Any axis not zero is perpendicular to a zero normal and is kept.
        assert_eq!(
            restored_u_axis([0.0; 3], Some([1.0, 0.0, 0.0])),
            UAxis::Kept([1.0, 0.0, 0.0])
        );
    }

    #[test]
    fn nan_is_carried_through() {
        let UAxis::Built { axis, warned: true } =
            restored_u_axis([0.0, 0.0, 1.0], Some([f64::NAN, 0.0, 0.0]))
        else {
            panic!("a NaN axis is replaced");
        };
        assert!(axis[0].is_nan());
    }
}
