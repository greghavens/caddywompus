//! 2D and 3D vectors.
//!
//! Predicates share the global geometric tolerance ([`Tolerance::GLOBAL`]):
//!
//! - **Equality** compares components: the squared length of the difference vector,
//!   `(dx² + dy²) + dz²`, is at most the squared equal-vector tolerance (`1e-12²`), inclusive.
//!   No square root is taken. Vectors with the same direction and different lengths are not
//!   equal.
//! - **Zero length**: the squared length is at most the squared equal-vector tolerance.
//! - **Normalise**: the vector is scaled by `1 / length` only when its length is strictly
//!   greater than the equal-vector tolerance; otherwise it is left unchanged. It never fails.
//! - **Parallel**: both vectors are normalised (each only when longer than the tolerance), the
//!   second is flipped when the dot product is negative, and the two are parallel when the
//!   distance between them is at most the tolerance. Anti-parallel counts as parallel.
//! - **Perpendicular**: the absolute dot product of the normalised vectors is at most the
//!   tolerance.
//! - **Angle**: `acos(a·b / (|a||b|))`; a quotient above 1 gives 0, below −1 gives π, and a
//!   zero vector (quotient NaN) gives 0.
//!
//! The in-place `add`/`subtract` operations are the `+=`/`-=` operators.

use std::fmt::Debug;
use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

use crate::error::MathError;
use crate::matrix3::Matrix3;
use crate::matrix4::Matrix4;
use crate::point::{Point2, Point3};
use crate::tolerance::Tolerance;

/// Operations shared by [`Vector2`] and [`Vector3`], used by dimension-generic code such as the
/// default methods of the curve evaluator trait.
pub trait EuclideanVector:
    Copy
    + Debug
    + PartialEq
    + Add<Output = Self>
    + Sub<Output = Self>
    + Neg<Output = Self>
    + Mul<f64, Output = Self>
    + Div<f64, Output = Self>
    + AddAssign
    + SubAssign
    + MulAssign<f64>
{
    /// The zero vector.
    const ZERO: Self;

    /// Number of components (2 or 3).
    const DIMENSION: usize;

    /// Dot product.
    fn dot(self, other: Self) -> f64;

    /// Curvature vector of a curve with first derivative `d1` and second derivative `d2`:
    /// the vector toward the centre of curvature whose length is the curvature
    /// `|d1 × d2| / |d1|³` (see [`Vector2::curvature_vector`] and
    /// [`Vector3::curvature_vector`]).
    fn curvature_vector(d1: Self, d2: Self) -> Self;

    /// Squared length.
    #[inline]
    fn length_squared(self) -> f64 {
        self.dot(self)
    }

    /// Euclidean length.
    #[inline]
    fn length(self) -> f64 {
        self.length_squared().sqrt()
    }
}

macro_rules! vector_ops {
    ($V:ident { $($f:ident),+ }) => {
        impl Add for $V {
            type Output = $V;
            #[inline]
            fn add(self, o: $V) -> $V {
                $V { $($f: self.$f + o.$f),+ }
            }
        }
        impl Sub for $V {
            type Output = $V;
            #[inline]
            fn sub(self, o: $V) -> $V {
                $V { $($f: self.$f - o.$f),+ }
            }
        }
        impl Neg for $V {
            type Output = $V;
            #[inline]
            fn neg(self) -> $V {
                $V { $($f: -self.$f),+ }
            }
        }
        impl Mul<f64> for $V {
            type Output = $V;
            #[inline]
            fn mul(self, s: f64) -> $V {
                $V { $($f: self.$f * s),+ }
            }
        }
        impl Mul<$V> for f64 {
            type Output = $V;
            #[inline]
            fn mul(self, v: $V) -> $V {
                v * self
            }
        }
        impl Div<f64> for $V {
            type Output = $V;
            #[inline]
            fn div(self, s: f64) -> $V {
                $V { $($f: self.$f / s),+ }
            }
        }
        impl AddAssign for $V {
            #[inline]
            fn add_assign(&mut self, o: $V) {
                $(self.$f += o.$f;)+
            }
        }
        impl SubAssign for $V {
            #[inline]
            fn sub_assign(&mut self, o: $V) {
                $(self.$f -= o.$f;)+
            }
        }
        impl MulAssign<f64> for $V {
            #[inline]
            fn mul_assign(&mut self, s: f64) {
                $(self.$f *= s;)+
            }
        }
        impl DivAssign<f64> for $V {
            #[inline]
            fn div_assign(&mut self, s: f64) {
                $(self.$f /= s;)+
            }
        }
    };
}

/// Shared method bodies for both vector types (the formulas are dimension independent).
macro_rules! vector_common {
    ($V:ident, $N:literal, $P:ident) => {
        impl $V {
            /// Squared length.
            #[inline]
            #[must_use]
            pub fn length_squared(self) -> f64 {
                self.dot(self)
            }

            /// Euclidean length (`sqrt` of the sum of squared components).
            #[inline]
            #[must_use]
            pub fn length(self) -> f64 {
                self.length_squared().sqrt()
            }

            /// Multiplies this vector by `scale` in place (a negative factor is allowed).
            #[inline]
            pub fn scale_by(&mut self, scale: f64) {
                *self *= scale;
            }

            /// True when the squared length is at most the squared global equal-vector
            /// tolerance (`1e-24`).
            #[inline]
            #[must_use]
            pub fn is_zero_length(self) -> bool {
                self.is_zero_length_with(Tolerance::GLOBAL)
            }

            /// True when the squared length is at most `tol.equal_vector²`.
            #[inline]
            #[must_use]
            pub fn is_zero_length_with(self, tol: Tolerance) -> bool {
                self.length_squared() <= tol.equal_vector * tol.equal_vector
            }

            /// Normalises in place under the global tolerance.
            ///
            /// The vector is multiplied by `1 / length` only when its length is strictly
            /// greater than the equal-vector tolerance (`1e-12`); a zero or near-zero vector,
            /// and a vector whose length is NaN, is left unchanged. An infinite length gives a
            /// factor of 0, so infinite components become NaN and finite ones 0. This never
            /// fails.
            #[inline]
            pub fn normalize(&mut self) {
                *self = self.normalized_with(Tolerance::GLOBAL);
            }

            /// Returns the vector normalised under the global tolerance (see
            /// [`normalize`](Self::normalize)).
            #[inline]
            #[must_use]
            pub fn normalized(self) -> $V {
                self.normalized_with(Tolerance::GLOBAL)
            }

            /// Returns the vector scaled by `1 / length` when its length is strictly greater
            /// than `tol.equal_vector`, otherwise unchanged.
            #[inline]
            #[must_use]
            pub fn normalized_with(self, tol: Tolerance) -> $V {
                let len = self.length();
                if len > tol.equal_vector {
                    self * (1.0 / len)
                } else {
                    self
                }
            }

            /// Returns the unit vector, or `None` when the length is at most the global
            /// equal-vector tolerance.
            #[inline]
            #[must_use]
            pub fn try_normalized(self) -> Option<$V> {
                let len = self.length();
                if len > Tolerance::GLOBAL.equal_vector {
                    Some(self * (1.0 / len))
                } else {
                    None
                }
            }

            /// Unsigned angle to `other` in radians, in `[0, π]`.
            ///
            /// `acos(a·b / (|a||b|))`: a quotient above 1 gives 0, below −1 gives π, and a zero
            /// vector (quotient NaN) gives 0. No error is raised for zero vectors.
            #[inline]
            #[must_use]
            pub fn angle_to(self, other: $V) -> f64 {
                let q = self.dot(other) / (self.length() * other.length());
                if q.is_nan() || q >= 1.0 {
                    0.0
                } else if q <= -1.0 {
                    std::f64::consts::PI
                } else {
                    q.acos()
                }
            }

            /// Component equality under the global tolerance: `|self − other|² <= 1e-12²`.
            #[inline]
            #[must_use]
            pub fn is_equal_to(self, other: $V) -> bool {
                self.is_equal_to_with(other, Tolerance::GLOBAL)
            }

            /// Component equality: `|self − other|² <= tol.equal_vector²`, inclusive, with no
            /// square root.
            #[inline]
            #[must_use]
            pub fn is_equal_to_with(self, other: $V, tol: Tolerance) -> bool {
                (self - other).length_squared() <= tol.equal_vector * tol.equal_vector
            }

            /// Parallel or anti-parallel test as the API reports it.
            ///
            /// # Errors
            /// [`MathError::ZeroLengthParallelTest`] when either vector is zero-length under
            /// the global tolerance (squared length at most 1e-24). A vector with a NaN or
            /// infinite component is never zero-length; the comparison then sees NaN and the
            /// result is `false`.
            #[inline]
            pub fn is_parallel_to(self, other: $V) -> Result<bool, MathError> {
                // Same result as the zero-length checks followed by `is_parallel_to_with`, with
                // each length computed once: both lengths exceed the tolerance here, so the
                // normalisation always scales.
                let tol = Tolerance::GLOBAL.equal_vector;
                let (sa, sb) = (self.length_squared(), other.length_squared());
                if sb <= tol * tol || sa <= tol * tol {
                    return Err(MathError::ZeroLengthParallelTest);
                }
                let (la, lb) = (sa.sqrt(), sb.sqrt());
                let a = self * (1.0 / la);
                let mut b = other * (1.0 / lb);
                if a.dot(b) < 0.0 {
                    b = -b;
                }
                Ok((a - b).length() <= tol)
            }

            /// Raw parallel test (no zero-length check). Both vectors are normalised (each only
            /// when longer than `tol.equal_vector`), the second is flipped when the dot product
            /// is negative, and the result is `|â − b̂| <= tol.equal_vector`.
            #[inline]
            #[must_use]
            pub fn is_parallel_to_with(self, other: $V, tol: Tolerance) -> bool {
                let a = self.normalized_with(tol);
                let mut b = other.normalized_with(tol);
                if a.dot(b) < 0.0 {
                    b = -b;
                }
                (a - b).length() <= tol.equal_vector
            }

            /// Perpendicularity test as the API reports it.
            ///
            /// # Errors
            /// [`MathError::ZeroLengthPerpendicularTest`] when either vector is zero-length
            /// under the global tolerance (squared length at most 1e-24). A vector with a NaN
            /// or infinite component is never zero-length; the comparison then sees NaN and
            /// the result is `false`.
            #[inline]
            pub fn is_perpendicular_to(self, other: $V) -> Result<bool, MathError> {
                // Same result as the zero-length checks followed by
                // `is_perpendicular_to_with`, with each length computed once.
                let tol = Tolerance::GLOBAL.equal_vector;
                let (sa, sb) = (self.length_squared(), other.length_squared());
                if sb <= tol * tol || sa <= tol * tol {
                    return Err(MathError::ZeroLengthPerpendicularTest);
                }
                let (la, lb) = (sa.sqrt(), sb.sqrt());
                let a = self * (1.0 / la);
                let b = other * (1.0 / lb);
                Ok(a.dot(b).abs() <= tol)
            }

            /// Raw perpendicularity test (no zero-length check):
            /// `|â · b̂| <= tol.equal_vector`, each vector normalised only when longer than the
            /// tolerance.
            #[inline]
            #[must_use]
            pub fn is_perpendicular_to_with(self, other: $V, tol: Tolerance) -> bool {
                let a = self.normalized_with(tol);
                let b = other.normalized_with(tol);
                a.dot(b).abs() <= tol.equal_vector
            }

            /// Point with the same components.
            #[inline]
            #[must_use]
            pub fn as_point(self) -> $P {
                $P::from(self.as_array())
            }

            /// Replaces the components from the first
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
                *self = $V::from(a);
                Ok(())
            }
        }

        impl EuclideanVector for $V {
            const ZERO: $V = $V::ZERO;
            const DIMENSION: usize = $N;
            #[inline]
            fn dot(self, other: $V) -> f64 {
                $V::dot(self, other)
            }
            #[inline]
            fn curvature_vector(d1: $V, d2: $V) -> $V {
                $V::curvature_vector(d1, d2)
            }
        }
    };
}

/// A 2D vector.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vector2 {
    /// X component.
    pub x: f64,
    /// Y component.
    pub y: f64,
}

/// A 3D vector.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vector3 {
    /// X component.
    pub x: f64,
    /// Y component.
    pub y: f64,
    /// Z component.
    pub z: f64,
}

vector_ops!(Vector2 { x, y });
vector_ops!(Vector3 { x, y, z });
vector_common!(Vector2, 2, Point2);
vector_common!(Vector3, 3, Point3);

impl Vector2 {
    /// The zero vector.
    pub const ZERO: Vector2 = Vector2 { x: 0.0, y: 0.0 };
    /// Unit X.
    pub const X: Vector2 = Vector2 { x: 1.0, y: 0.0 };
    /// Unit Y.
    pub const Y: Vector2 = Vector2 { x: 0.0, y: 1.0 };

    /// Creates a vector. A zero vector is allowed.
    #[inline]
    #[must_use]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    /// Dot product.
    #[inline]
    #[must_use]
    pub fn dot(self, o: Vector2) -> f64 {
        self.x * o.x + self.y * o.y
    }

    /// 2D cross product (the z component of the 3D cross product): `x₁y₂ − y₁x₂`.
    #[inline]
    #[must_use]
    pub fn cross(self, o: Vector2) -> f64 {
        self.x * o.y - self.y * o.x
    }

    /// Curvature vector of a plane curve from its first two derivatives: with
    /// `c = d1.x·d2.y − d1.y·d2.x` and `q = |d1|⁴`, the vector `(−d1.y·c / q, c·d1.x / q)`.
    /// It is the left normal scaled by the curvature, so it points toward the centre of
    /// curvature; a zero `d1` gives NaN components.
    #[inline]
    #[must_use]
    pub fn curvature_vector(d1: Vector2, d2: Vector2) -> Vector2 {
        let c = d1.x * d2.y - d1.y * d2.x;
        let s = d1.y * d1.y + d1.x * d1.x;
        let q = s * s;
        Vector2 {
            x: (-d1.y * c) / q,
            y: (c * d1.x) / q,
        }
    }

    /// The vector rotated by +90° (counter-clockwise): `(−y, x)`.
    #[inline]
    #[must_use]
    pub fn perp(self) -> Vector2 {
        Vector2 {
            x: -self.y,
            y: self.x,
        }
    }

    /// `[x, y]`.
    #[inline]
    #[must_use]
    pub fn as_array(self) -> [f64; 2] {
        [self.x, self.y]
    }

    /// Applies the linear part of `m` (translation does not affect a vector).
    #[inline]
    pub fn transform_by(&mut self, m: &Matrix3) {
        *self = m.transform_vector(*self);
    }

    /// Returns the vector transformed by the linear part of `m`.
    #[inline]
    #[must_use]
    pub fn transformed(self, m: &Matrix3) -> Vector2 {
        m.transform_vector(self)
    }

    /// Extends to 3D with `z = 0`.
    #[inline]
    #[must_use]
    pub fn extend(self, z: f64) -> Vector3 {
        Vector3 {
            x: self.x,
            y: self.y,
            z,
        }
    }
}

impl Vector3 {
    /// The zero vector.
    pub const ZERO: Vector3 = Vector3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    /// Unit X.
    pub const X: Vector3 = Vector3 {
        x: 1.0,
        y: 0.0,
        z: 0.0,
    };
    /// Unit Y.
    pub const Y: Vector3 = Vector3 {
        x: 0.0,
        y: 1.0,
        z: 0.0,
    };
    /// Unit Z.
    pub const Z: Vector3 = Vector3 {
        x: 0.0,
        y: 0.0,
        z: 1.0,
    };

    /// Creates a vector. A zero vector is allowed.
    #[inline]
    #[must_use]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    /// Dot product.
    #[inline]
    #[must_use]
    pub fn dot(self, o: Vector3) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    /// Right-handed cross product `self × o`.
    #[inline]
    #[must_use]
    pub fn cross(self, o: Vector3) -> Vector3 {
        Vector3 {
            x: self.y * o.z - self.z * o.y,
            y: self.z * o.x - self.x * o.z,
            z: self.x * o.y - self.y * o.x,
        }
    }

    /// Curvature vector of a space curve from its first two derivatives:
    /// `((d1 × d2) × d1) / |d1|⁴`, divided component by component. Its length is the curvature
    /// `|d1 × d2| / |d1|³` and it points toward the centre of curvature; a zero `d1` gives NaN
    /// components.
    #[inline]
    #[must_use]
    pub fn curvature_vector(d1: Vector3, d2: Vector3) -> Vector3 {
        let w = d1.cross(d2).cross(d1);
        let s = (d1.y * d1.y + d1.x * d1.x) + d1.z * d1.z;
        let q = s * s;
        Vector3 {
            x: w.x / q,
            y: w.y / q,
            z: w.z / q,
        }
    }

    /// `[x, y, z]`.
    #[inline]
    #[must_use]
    pub fn as_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }

    /// Applies the linear part of `m` (translation does not affect a vector).
    #[inline]
    pub fn transform_by(&mut self, m: &Matrix4) {
        *self = m.transform_vector(*self);
    }

    /// Returns the vector transformed by the linear part of `m`.
    #[inline]
    #[must_use]
    pub fn transformed(self, m: &Matrix4) -> Vector3 {
        m.transform_vector(self)
    }

    /// Drops the z component.
    #[inline]
    #[must_use]
    pub fn truncate(self) -> Vector2 {
        Vector2 {
            x: self.x,
            y: self.y,
        }
    }

    /// The arbitrary perpendicular of this vector (used for the U direction of a plane built
    /// from a normal, the parameter origin of a circle built from a normal, and the fallback
    /// axis of an anti-parallel rotate-to).
    ///
    /// Computed from the components as given (the input is not normalised, and neither is the
    /// result): `(−y, x, 0)` when `|x|` or `|y|` is at least `1/64`; otherwise `(z, 0, −x)`,
    /// unless that has a squared length of at most `1e-24`, in which case `(−y, x, 0)`.
    #[inline]
    #[must_use]
    pub fn arbitrary_perpendicular(self) -> Vector3 {
        const ARBITRARY_AXIS_LIMIT: f64 = 1.0 / 64.0;
        const FALLBACK_SQUARED: f64 = 1e-24;
        let first = Vector3 {
            x: -self.y,
            y: self.x,
            z: 0.0,
        };
        if self.x.abs() >= ARBITRARY_AXIS_LIMIT || self.y.abs() >= ARBITRARY_AXIS_LIMIT {
            return first;
        }
        let second = Vector3 {
            x: self.z,
            y: 0.0,
            z: -self.x,
        };
        if second.length_squared() <= FALLBACK_SQUARED {
            first
        } else {
            second
        }
    }
}

impl From<[f64; 2]> for Vector2 {
    #[inline]
    fn from(a: [f64; 2]) -> Self {
        Vector2 { x: a[0], y: a[1] }
    }
}

impl From<[f64; 3]> for Vector3 {
    #[inline]
    fn from(a: [f64; 3]) -> Self {
        Vector3 {
            x: a[0],
            y: a[1],
            z: a[2],
        }
    }
}

impl From<Vector2> for [f64; 2] {
    #[inline]
    fn from(v: Vector2) -> Self {
        v.as_array()
    }
}

impl From<Vector3> for [f64; 3] {
    #[inline]
    fn from(v: Vector3) -> Self {
        v.as_array()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn normalize_rules() {
        let mut v = Vector3::new(3.0, 4.0, 0.0);
        v.normalize();
        assert_eq!(v, Vector3::new(0.6000000000000001, 0.8, 0.0));
        let mut z = Vector3::ZERO;
        z.normalize();
        assert_eq!(z, Vector3::ZERO);
        // Exactly at the tolerance: left unchanged (strictly greater required).
        let mut t = Vector2::new(1e-12, 0.0);
        t.normalize();
        assert_eq!(t, Vector2::new(1e-12, 0.0));
        // Just above: normalised.
        let mut u = Vector2::new(1.1e-12, 0.0);
        u.normalize();
        assert_eq!(u, Vector2::new(1.0, 0.0));
        assert_eq!(Vector3::ZERO.try_normalized(), None);
        // An infinite length gives a factor of 0: the infinite component becomes NaN and the
        // finite ones 0.
        let inf = Vector3::new(f64::INFINITY, 1.0, 0.0).normalized();
        assert!(inf.x.is_nan());
        assert_eq!((inf.y, inf.z), (0.0, 0.0));
    }

    #[test]
    fn angle_to_golden() {
        assert_eq!(Vector2::X.angle_to(Vector2::Y), PI / 2.0);
        assert_eq!(Vector2::X.angle_to(-Vector2::X), PI);
        assert_eq!(Vector2::X.angle_to(Vector2::X * 5.0), 0.0);
        assert_eq!(Vector3::ZERO.angle_to(Vector3::X), 0.0);
        assert_eq!(Vector2::ZERO.angle_to(Vector2::ZERO), 0.0);
        // The arc-cosine form (not atan2) is used, so 45° lands one ulp above π/4.
        assert_eq!(
            Vector3::X.angle_to(Vector3::new(1.0, 1.0, 0.0)),
            0.785_398_163_397_448_4
        );
        assert_eq!(
            Vector3::X.angle_to(Vector3::new(1.0, 1.0, 0.0)),
            (1.0 / 2f64.sqrt()).acos()
        );
        // Symmetric and unsigned.
        assert_eq!(Vector2::X.angle_to(-Vector2::Y), PI / 2.0);
    }

    #[test]
    fn cross_is_right_handed() {
        assert_eq!(Vector3::X.cross(Vector3::Y), Vector3::Z);
        assert_eq!(Vector3::Y.cross(Vector3::Z), Vector3::X);
        assert_eq!(Vector3::Z.cross(Vector3::X), Vector3::Y);
        assert_eq!(Vector3::Y.cross(Vector3::X), -Vector3::Z);
        assert_eq!(Vector2::X.cross(Vector2::Y), 1.0);
    }

    #[test]
    fn equality_threshold() {
        let a = Vector3::new(1.0, 2.0, 3.0);
        assert!(a.is_equal_to(a + Vector3::new(5e-13, 0.0, 0.0)));
        assert!(!a.is_equal_to(a + Vector3::new(2e-12, 0.0, 0.0)));
        // Same direction, different length: not equal.
        assert!(!Vector2::X.is_equal_to(Vector2::X * 2.0));
        assert!(Vector2::ZERO.is_equal_to(Vector2::new(1e-12, 0.0)));
        assert!(!Vector2::ZERO.is_equal_to(Vector2::new(1.0000001e-12, 0.0)));
        // Squared comparison: these differences have a squared length above 1e-24 even though
        // the square root of it rounds to at most 1e-12.
        let a = Vector3::new(9.911579685293405e-13, 1.3268715620131028e-13, 0.0);
        assert!(a.length() <= 1e-12);
        assert!(!a.is_equal_to(Vector3::ZERO));
        assert!(!a.is_zero_length());
        let b = Vector3::new(7.842847828486446e-13, 6.204009827458806e-13, 0.0);
        assert!(!b.is_equal_to(Vector3::ZERO));
        assert!(Vector3::new(1e-12, 0.0, 0.0).is_zero_length());
    }

    #[test]
    fn parallel_and_perpendicular() {
        assert_eq!(Vector3::X.is_parallel_to(-Vector3::X * 3.0), Ok(true));
        assert_eq!(
            Vector3::X.is_parallel_to(Vector3::new(1.0, 1e-11, 0.0)),
            Ok(false)
        );
        assert_eq!(
            Vector3::X.is_parallel_to(Vector3::new(1.0, 1e-13, 0.0)),
            Ok(true)
        );
        assert_eq!(
            Vector3::X.is_parallel_to(Vector3::ZERO),
            Err(MathError::ZeroLengthParallelTest)
        );
        assert_eq!(
            Vector2::ZERO.is_parallel_to(Vector2::X),
            Err(MathError::ZeroLengthParallelTest)
        );
        assert_eq!(Vector3::X.is_perpendicular_to(Vector3::Y * 7.0), Ok(true));
        assert_eq!(
            Vector3::X.is_perpendicular_to(Vector3::new(1e-11, 1.0, 0.0)),
            Ok(false)
        );
        assert_eq!(
            Vector2::X.is_perpendicular_to(Vector2::new(0.0, 1e-12)),
            Err(MathError::ZeroLengthPerpendicularTest)
        );
        // Raw form accepts zero vectors: a zero vector is perpendicular to everything.
        assert!(Vector3::ZERO.is_perpendicular_to_with(Vector3::X, Tolerance::GLOBAL));
    }

    #[test]
    fn arbitrary_perpendicular_golden() {
        assert_eq!(
            Vector3::Z.arbitrary_perpendicular(),
            Vector3::new(1.0, 0.0, 0.0)
        );
        assert_eq!(
            Vector3::new(0.0, 0.0, -1.0).arbitrary_perpendicular(),
            Vector3::new(-1.0, 0.0, 0.0)
        );
        assert_eq!(
            Vector3::X.arbitrary_perpendicular(),
            Vector3::new(0.0, 1.0, 0.0)
        );
        assert_eq!(
            Vector3::new(0.01, 0.0, 1.0).arbitrary_perpendicular(),
            Vector3::new(1.0, 0.0, -0.01)
        );
        // Boundary: exactly 1/64 takes the first branch.
        assert_eq!(
            Vector3::new(1.0 / 64.0, 0.0, 1.0).arbitrary_perpendicular(),
            Vector3::new(0.0, 1.0 / 64.0, 0.0)
        );
        // Tiny vector falls back to (−y, x, 0).
        let p = Vector3::new(1e-13, 2e-13, 1e-13).arbitrary_perpendicular();
        assert_eq!(p, Vector3::new(-2e-13, 1e-13, 0.0));
    }

    #[test]
    fn arrays() {
        let mut v = Vector3::ZERO;
        assert_eq!(v.set_with_array(&[1.0, 2.0, 3.0]), Ok(()));
        assert_eq!(v.as_array(), [1.0, 2.0, 3.0]);
        assert_eq!(
            v.set_with_array(&[1.0, 2.0]),
            Err(MathError::InvalidArgument("coordinates"))
        );
        assert_eq!(v.as_point(), Point3::new(1.0, 2.0, 3.0));
        let mut w = Vector2::new(1.0, 2.0);
        w.scale_by(-2.0);
        assert_eq!(w, Vector2::new(-2.0, -4.0));
        w += Vector2::new(1.0, 1.0);
        w -= Vector2::new(0.5, 0.5);
        assert_eq!(w, Vector2::new(-1.5, -3.5));
    }
}
