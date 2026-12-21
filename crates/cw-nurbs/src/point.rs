//! Control-point abstraction shared by 2D and 3D curves.

use cw_math::{EuclideanPoint, Matrix3, Matrix4, Point2, Point3, Vector2, Vector3};

/// A homogeneous control point `(w·x, w·y, w·z, w)`. 2D points use `z = 0`.
pub type Homogeneous = [f64; 4];

mod sealed {
    pub trait Sealed {}
    impl Sealed for cw_math::Point2 {}
    impl Sealed for cw_math::Point3 {}
}

/// A point type usable as a NURBS control point: [`Point2`] or [`Point3`].
///
/// The NURBS algorithms work on homogeneous 4-vectors; this trait converts between the point
/// types and that representation. It is sealed (implemented only for the two point types).
pub trait ControlPoint: EuclideanPoint + Default + Send + Sync + sealed::Sealed + 'static {
    /// The matrix type that transforms this point ([`Matrix3`] for 2D, [`Matrix4`] for 3D).
    type Matrix;

    /// Number of coordinates (2 or 3).
    const DIM: usize;

    /// Homogeneous form `(w·x, w·y, w·z, w)` (`z = 0` in 2D).
    fn to_homogeneous(self, w: f64) -> Homogeneous;

    /// Point from Cartesian coordinates (`z` ignored in 2D).
    fn from_xyz(c: [f64; 3]) -> Self;

    /// Vector from Cartesian components (`z` ignored in 2D).
    fn vector_from_xyz(c: [f64; 3]) -> Self::Vector;

    /// Cartesian coordinates (`z = 0` in 2D).
    fn xyz(self) -> [f64; 3];

    /// True when every coordinate is finite.
    fn is_finite(self) -> bool;

    /// The point transformed by `m`.
    fn transformed_by(self, m: &Self::Matrix) -> Self;
}

impl ControlPoint for Point2 {
    type Matrix = Matrix3;
    const DIM: usize = 2;

    #[inline]
    fn to_homogeneous(self, w: f64) -> Homogeneous {
        [self.x * w, self.y * w, 0.0, w]
    }
    #[inline]
    fn from_xyz(c: [f64; 3]) -> Self {
        Point2::new(c[0], c[1])
    }
    #[inline]
    fn vector_from_xyz(c: [f64; 3]) -> Vector2 {
        Vector2::new(c[0], c[1])
    }
    #[inline]
    fn xyz(self) -> [f64; 3] {
        [self.x, self.y, 0.0]
    }
    #[inline]
    fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }
    #[inline]
    fn transformed_by(self, m: &Matrix3) -> Self {
        m.transform_point(self)
    }
}

impl ControlPoint for Point3 {
    type Matrix = Matrix4;
    const DIM: usize = 3;

    #[inline]
    fn to_homogeneous(self, w: f64) -> Homogeneous {
        [self.x * w, self.y * w, self.z * w, w]
    }
    #[inline]
    fn from_xyz(c: [f64; 3]) -> Self {
        Point3::new(c[0], c[1], c[2])
    }
    #[inline]
    fn vector_from_xyz(c: [f64; 3]) -> Vector3 {
        Vector3::new(c[0], c[1], c[2])
    }
    #[inline]
    fn xyz(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }
    #[inline]
    fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
    #[inline]
    fn transformed_by(self, m: &Matrix4) -> Self {
        m.transform_point(self)
    }
}

/// `a + s·b`, component-wise.
#[inline(always)]
pub(crate) fn axpy(a: Homogeneous, s: f64, b: Homogeneous) -> Homogeneous {
    [
        a[0] + s * b[0],
        a[1] + s * b[1],
        a[2] + s * b[2],
        a[3] + s * b[3],
    ]
}

/// `s·a + (1 − s)·b`.
#[inline(always)]
pub(crate) fn blend(s: f64, a: Homogeneous, b: Homogeneous) -> Homogeneous {
    let r = 1.0 - s;
    [
        s * a[0] + r * b[0],
        s * a[1] + r * b[1],
        s * a[2] + r * b[2],
        s * a[3] + r * b[3],
    ]
}

/// `s·a`.
#[inline(always)]
pub(crate) fn scale(s: f64, a: Homogeneous) -> Homogeneous {
    [s * a[0], s * a[1], s * a[2], s * a[3]]
}

/// `a − b`.
#[inline(always)]
pub(crate) fn sub(a: Homogeneous, b: Homogeneous) -> Homogeneous {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2], a[3] - b[3]]
}

/// Euclidean length of the 4-vector.
#[inline(always)]
pub(crate) fn norm4(a: Homogeneous) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2] + a[3] * a[3]).sqrt()
}

/// Cartesian point of a homogeneous point: the first three components divided by the weight
/// (rational) or taken as they are (non-rational, weight exactly 1 by construction).
#[inline(always)]
pub(crate) fn dehomogenize(h: Homogeneous, rational: bool) -> [f64; 3] {
    if rational {
        let inv = 1.0 / h[3];
        [h[0] * inv, h[1] * inv, h[2] * inv]
    } else {
        [h[0], h[1], h[2]]
    }
}
