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

    /// True when `m` is affine with a unit corner (bottom row `0 … 0 1`), so it maps
    /// Cartesian control points exactly.
    fn matrix_is_affine(m: &Self::Matrix) -> bool;

    /// The homogeneous point `h` transformed by the full (possibly projective) matrix `m`.
    fn transform_homogeneous(h: Homogeneous, m: &Self::Matrix) -> Homogeneous;

    /// The Cartesian point `c` (`z` ignored in 2D) mapped by `m`, divided by the last row:
    /// each row is summed as `((y·m₁ + x·m₀) + z·m₂) + m₃` and the result multiplied by the
    /// reciprocal of the last row's sum.
    fn transform_projective(c: [f64; 3], m: &Self::Matrix) -> [f64; 3];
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
    fn matrix_is_affine(m: &Matrix3) -> bool {
        let a = m.as_array();
        a[6] == 0.0 && a[7] == 0.0 && a[8] == 1.0
    }
    fn transform_homogeneous(h: Homogeneous, m: &Matrix3) -> Homogeneous {
        let a = m.as_array();
        let v = [h[0], h[1], h[3]];
        let row = |r: usize| a[3 * r] * v[0] + a[3 * r + 1] * v[1] + a[3 * r + 2] * v[2];
        [row(0), row(1), 0.0, row(2)]
    }
    fn transform_projective(c: [f64; 3], m: &Matrix3) -> [f64; 3] {
        let a = m.as_array();
        let row = |r: usize| (c[1] * a[3 * r + 1] + c[0] * a[3 * r]) + a[3 * r + 2];
        let inv = 1.0 / row(2);
        [row(0) * inv, row(1) * inv, 0.0]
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
    fn matrix_is_affine(m: &Matrix4) -> bool {
        let a = m.as_array();
        a[12] == 0.0 && a[13] == 0.0 && a[14] == 0.0 && a[15] == 1.0
    }
    fn transform_homogeneous(h: Homogeneous, m: &Matrix4) -> Homogeneous {
        let a = m.as_array();
        let row = |r: usize| (0..4).map(|c| a[4 * r + c] * h[c]).sum::<f64>();
        [row(0), row(1), row(2), row(3)]
    }
    fn transform_projective(c: [f64; 3], m: &Matrix4) -> [f64; 3] {
        let a = m.as_array();
        let row = |r: usize| {
            ((c[1] * a[4 * r + 1] + c[0] * a[4 * r]) + c[2] * a[4 * r + 2]) + a[4 * r + 3]
        };
        let inv = 1.0 / row(3);
        [row(0) * inv, row(1) * inv, row(2) * inv]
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

/// `s·a + t·b` component-wise, overflow-safe. The direct sum is used whenever it is finite;
/// two same-sign operands near the largest finite value can overflow it by one rounding step
/// even though the exact convex combination stays finite, so the component then falls back to
/// the endpoint form `a + t·(b − a)`, which is exact at `t = 0` and `t = 1` and stays finite
/// for the convex combinations of finite operands that overflow the direct sum (Bézier
/// extraction of control points at `f64::MAX`).
#[inline(always)]
fn convex_component(s: f64, t: f64, a: f64, b: f64) -> f64 {
    let direct = s * a + t * b;
    if direct.is_finite() {
        direct
    } else {
        a + t * (b - a)
    }
}

/// `s·a + t·b` component-wise, overflow-safe (see [`convex_component`]).
#[inline(always)]
pub(crate) fn convex(s: f64, t: f64, a: Homogeneous, b: Homogeneous) -> Homogeneous {
    [
        convex_component(s, t, a[0], b[0]),
        convex_component(s, t, a[1], b[1]),
        convex_component(s, t, a[2], b[2]),
        convex_component(s, t, a[3], b[3]),
    ]
}

/// `s·a + (1 − s)·b`.
#[inline(always)]
pub(crate) fn blend(s: f64, a: Homogeneous, b: Homogeneous) -> Homogeneous {
    convex(s, 1.0 - s, a, b)
}

/// `s·a + t·b` with both coefficients formed directly from the input data. Unlike [`blend`],
/// the second coefficient is not obtained as `1 − s`, so it cannot round to zero when `s`
/// rounds to one and erase `b`'s contribution.
#[inline(always)]
pub(crate) fn blend_pair(s: f64, t: f64, a: Homogeneous, b: Homogeneous) -> Homogeneous {
    convex(s, t, a, b)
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

/// Euclidean length of the 4-vector, computed with scaling so that tiny or huge components
/// neither underflow nor overflow when squared.
#[inline]
pub(crate) fn norm4(a: Homogeneous) -> f64 {
    let m = a.iter().fold(0.0f64, |m, &x| m.max(x.abs()));
    if m == 0.0 || !m.is_finite() {
        return m;
    }
    let inv = 1.0 / m;
    let s: f64 = a.iter().map(|&x| (x * inv) * (x * inv)).sum();
    m * s.sqrt()
}

/// Homogeneous control points `(w·x, w·y, w·z, w)` of `points` with `weights` (all 1 when
/// `None`). Each product is formed once in double precision and kept as it is: a product
/// that overflows stays infinite and one that underflows stays zero, exactly as a curve
/// stores its weighted control points.
pub(crate) fn homogeneous_points<P: ControlPoint>(
    points: &[P],
    weights: Option<&[f64]>,
) -> Vec<Homogeneous> {
    match weights {
        Some(w) => points
            .iter()
            .zip(w)
            .map(|(p, &wi)| p.to_homogeneous(wi))
            .collect(),
        None => points.iter().map(|p| p.to_homogeneous(1.0)).collect(),
    }
}

/// `[x/w, y/w, z/w]`, one division per component.
#[inline]
pub(crate) fn divide_by_weight(v: [f64; 3], w: f64) -> [f64; 3] {
    [v[0] / w, v[1] / w, v[2] / w]
}

/// Cartesian point of a homogeneous point: the first three components divided by the weight
/// (rational) or taken as they are (non-rational, weight exactly 1).
#[inline(always)]
pub(crate) fn dehomogenize(h: Homogeneous, rational: bool) -> [f64; 3] {
    if rational {
        divide_by_weight([h[0], h[1], h[2]], h[3])
    } else {
        [h[0], h[1], h[2]]
    }
}
