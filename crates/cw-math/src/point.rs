//! 2D and 3D points.
//!
//! Point equality follows the reference distance-based boundary recorded for 3D points,
//! decided by cw-math as an inclusive squared-distance comparison: two points are equal when
//! `|p − q|² <= tol²` (equal-point tolerance `1e-10` cm under the global tolerance). This
//! is a distance test, not a per-component test; the 2D predicate is cw-math's contract of
//! the same shape.

use std::fmt::Debug;
use std::ops::{Add, AddAssign, Sub, SubAssign};

use crate::error::MathError;
use crate::matrix3::Matrix3;
use crate::matrix4::Matrix4;
use crate::tolerance::Tolerance;
use crate::vector::{EuclideanVector, Vector2, Vector3};

/// Operations shared by [`Point2`] and [`Point3`], used by dimension-generic code.
pub trait EuclideanPoint:
    Copy
    + Debug
    + PartialEq
    + Sub<Self, Output = <Self as EuclideanPoint>::Vector>
    + Add<<Self as EuclideanPoint>::Vector, Output = Self>
    + Sub<<Self as EuclideanPoint>::Vector, Output = Self>
{
    /// The matching vector type.
    type Vector: EuclideanVector;

    /// The origin.
    const ORIGIN: Self;

    /// Squared distance to `other`.
    #[inline]
    fn distance_squared_to(self, other: Self) -> f64 {
        (other - self).length_squared()
    }

    /// Distance to `other`.
    #[inline]
    fn distance_to(self, other: Self) -> f64 {
        self.distance_squared_to(other).sqrt()
    }

    /// Linear interpolation `self + t (other − self)`.
    #[inline]
    fn lerp(self, other: Self, t: f64) -> Self {
        self + (other - self) * t
    }
}

macro_rules! point_common {
    ($P:ident, $V:ident, $M:ident, $N:literal, { $($f:ident),+ }) => {
        impl Add<$V> for $P {
            type Output = $P;
            #[inline]
            fn add(self, v: $V) -> $P {
                $P { $($f: self.$f + v.$f),+ }
            }
        }
        impl Sub<$V> for $P {
            type Output = $P;
            #[inline]
            fn sub(self, v: $V) -> $P {
                $P { $($f: self.$f - v.$f),+ }
            }
        }
        impl Sub for $P {
            type Output = $V;
            #[inline]
            fn sub(self, o: $P) -> $V {
                $V { $($f: self.$f - o.$f),+ }
            }
        }
        impl AddAssign<$V> for $P {
            #[inline]
            fn add_assign(&mut self, v: $V) {
                $(self.$f += v.$f;)+
            }
        }
        impl SubAssign<$V> for $P {
            #[inline]
            fn sub_assign(&mut self, v: $V) {
                $(self.$f -= v.$f;)+
            }
        }

        impl $P {
            /// Euclidean distance to `other`.
            #[inline]
            #[must_use]
            pub fn distance_to(self, other: $P) -> f64 {
                (other - self).length()
            }

            /// Squared Euclidean distance to `other`.
            #[inline]
            #[must_use]
            pub fn distance_squared_to(self, other: $P) -> f64 {
                (other - self).length_squared()
            }

            /// Equality under the global tolerance: `|p − q|² <= (1e-10)²`, inclusive.
            #[inline]
            #[must_use]
            pub fn is_equal_to(self, other: $P) -> bool {
                self.is_equal_to_with(other, Tolerance::GLOBAL)
            }

            /// Equality with an explicit tolerance in cm, under the equal-by-tolerance
            /// boundary recorded for 3D points (cw-math's contract for 2D). cw-math decides
            /// it as an inclusive squared-distance comparison,
            /// `|p − q|² <= tolerance²` — no square root, and the edge cases follow from
            /// that comparison: a negative tolerance behaves like its absolute value; a
            /// tiny nonzero displacement whose square underflows to zero gives a computed
            /// square of zero and passes for any non-NaN tolerance (a square is never
            /// negative); and a nonzero tolerance whose own square underflows to zero leaves
            /// the right side at 0, so only a zero computed squared distance passes.
            #[inline]
            #[must_use]
            pub fn is_equal_to_by_tolerance(self, other: $P, tolerance: f64) -> bool {
                self.is_equal_to_with(other, Tolerance::with_equal_point(tolerance))
            }

            /// Equality under `tol`: `|p − q|² <= tol.equal_point²`, inclusive.
            #[inline]
            #[must_use]
            pub fn is_equal_to_with(self, other: $P, tol: Tolerance) -> bool {
                (self - other).length_squared() <= tol.equal_point * tol.equal_point
            }

            /// Vector from this point to `other` (`other − self`).
            #[inline]
            #[must_use]
            pub fn vector_to(self, other: $P) -> $V {
                other - self
            }

            /// Vector with the same components.
            #[inline]
            #[must_use]
            pub fn as_vector(self) -> $V {
                $V { $($f: self.$f),+ }
            }

            /// Adds `v` to this point in place.
            #[inline]
            pub fn translate_by(&mut self, v: $V) {
                *self += v;
            }

            /// Applies the full homogeneous transform `m` (including translation) in place.
            #[inline]
            pub fn transform_by(&mut self, m: &$M) {
                *self = m.transform_point(*self);
            }

            /// Returns the point transformed by `m` (including translation).
            #[inline]
            #[must_use]
            pub fn transformed(self, m: &$M) -> $P {
                m.transform_point(self)
            }

            /// Replaces the coordinates from the first
            #[doc = concat!(stringify!($N), " values of the slice; any further values are ignored.")]
            /// Unchanged on error.
            ///
            /// # Errors
            /// `InvalidArgument("coordinates")` when the slice is shorter than that.
            #[inline]
            pub fn set_with_array(&mut self, coordinates: &[f64]) -> Result<(), MathError> {
                let a: [f64; $N] = coordinates
                    .get(..$N)
                    .and_then(|prefix| prefix.try_into().ok())
                    .ok_or(MathError::InvalidArgument("coordinates"))?;
                *self = $P::from(a);
                Ok(())
            }

            /// Midpoint of this point and `other`.
            #[inline]
            #[must_use]
            pub fn midpoint(self, other: $P) -> $P {
                $P { $($f: 0.5 * (self.$f + other.$f)),+ }
            }
        }

        impl EuclideanPoint for $P {
            type Vector = $V;
            const ORIGIN: $P = $P::ORIGIN;
        }

        impl From<$P> for [f64; $N] {
            #[inline]
            fn from(p: $P) -> Self {
                p.as_array()
            }
        }
    };
}

/// A 2D point (cm).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point2 {
    /// X coordinate.
    pub x: f64,
    /// Y coordinate.
    pub y: f64,
}

/// A 3D point (cm).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point3 {
    /// X coordinate.
    pub x: f64,
    /// Y coordinate.
    pub y: f64,
    /// Z coordinate.
    pub z: f64,
}

point_common!(Point2, Vector2, Matrix3, 2, { x, y });
point_common!(Point3, Vector3, Matrix4, 3, { x, y, z });

impl From<[f64; 2]> for Point2 {
    #[inline]
    fn from(a: [f64; 2]) -> Self {
        Point2 { x: a[0], y: a[1] }
    }
}

impl From<[f64; 3]> for Point3 {
    #[inline]
    fn from(a: [f64; 3]) -> Self {
        Point3 {
            x: a[0],
            y: a[1],
            z: a[2],
        }
    }
}

impl Point2 {
    /// The origin.
    pub const ORIGIN: Point2 = Point2 { x: 0.0, y: 0.0 };

    /// Creates a point. Fusion's defaults are `(0, 0)` ([`Point2::ORIGIN`]).
    #[inline]
    #[must_use]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    /// `[x, y]`.
    #[inline]
    #[must_use]
    pub fn as_array(self) -> [f64; 2] {
        [self.x, self.y]
    }

    /// Extends to 3D with the given `z`.
    #[inline]
    #[must_use]
    pub fn extend(self, z: f64) -> Point3 {
        Point3 {
            x: self.x,
            y: self.y,
            z,
        }
    }
}

impl Point3 {
    /// The origin.
    pub const ORIGIN: Point3 = Point3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// Creates a point. Fusion's defaults are `(0, 0, 0)` ([`Point3::ORIGIN`]).
    #[inline]
    #[must_use]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    /// `[x, y, z]`.
    #[inline]
    #[must_use]
    pub fn as_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }

    /// Drops the z coordinate.
    #[inline]
    #[must_use]
    pub fn truncate(self) -> Point2 {
        Point2 {
            x: self.x,
            y: self.y,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn equality_is_a_distance_test() {
        let p = Point3::new(0.0, 0.0, 0.0);
        // Exactly at the tolerance on one axis: equal (inclusive).
        assert!(p.is_equal_to(Point3::new(1e-10, 0.0, 0.0)));
        assert!(!p.is_equal_to(Point3::new(1.0000001e-10, 0.0, 0.0)));
        // Per-component each within tolerance, but the distance is not.
        assert!(!p.is_equal_to(Point3::new(1e-10, 1e-10, 0.0)));
        assert!(Point2::ORIGIN.is_equal_to(Point2::new(6e-11, 8e-11)));
    }

    #[test]
    fn equal_by_tolerance() {
        let p = Point2::new(1.0, 1.0);
        let q = Point2::new(1.5, 1.0);
        assert!(p.is_equal_to_by_tolerance(q, 0.5));
        assert!(p.is_equal_to_by_tolerance(q, -0.5));
        assert!(!p.is_equal_to_by_tolerance(q, 0.49));
        assert!(p.is_equal_to_by_tolerance(p, 0.0));
        assert!(!p.is_equal_to_by_tolerance(Point2::new(1.0, 1.0 + f64::EPSILON), 0.0));
    }

    #[test]
    fn basic_ops() {
        let p = Point3::new(1.0, 2.0, 3.0);
        let q = Point3::new(4.0, 6.0, 3.0);
        assert_eq!(p.distance_to(q), 5.0);
        assert_eq!(p.vector_to(q), Vector3::new(3.0, 4.0, 0.0));
        let mut r = p;
        r.translate_by(Vector3::new(1.0, 1.0, 1.0));
        assert_eq!(r, Point3::new(2.0, 3.0, 4.0));
        assert_eq!(p.as_vector(), Vector3::new(1.0, 2.0, 3.0));
        assert_eq!(p.as_array(), [1.0, 2.0, 3.0]);
        let mut s = Point2::ORIGIN;
        assert_eq!(s.set_with_array(&[1.0, 2.0]), Ok(()));
        assert_eq!(s, Point2::new(1.0, 2.0));
        assert_eq!(s.set_with_array(&[3.0, 4.0, 5.0]), Ok(()));
        assert_eq!(s, Point2::new(3.0, 4.0));
        assert_eq!(
            s.set_with_array(&[1.0]),
            Err(MathError::InvalidArgument("coordinates"))
        );
        assert_eq!(s, Point2::new(3.0, 4.0));
        assert_eq!(Point2::from([3.0, 4.0]), Point2::new(3.0, 4.0));
        assert_eq!(p.midpoint(q), Point3::new(2.5, 4.0, 3.0));
        assert_eq!(EuclideanPoint::lerp(p, q, 0.5), Point3::new(2.5, 4.0, 3.0));
    }
}
