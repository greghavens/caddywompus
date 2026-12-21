//! Control-point abstraction shared by 2D and 3D curves.

use cw_math::{EuclideanPoint, Matrix3, Matrix4, Point2, Point3, Vector2, Vector3};

use crate::policy::weight_scale;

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

/// Exact power of two `2^j`, down to the smallest subnormal (the subnormal encodings are
/// the mantissa integers `2^(j + 1074)`).
#[inline(always)]
pub(crate) fn pow2(j: i32) -> f64 {
    if j >= -1022 {
        f64::from_bits(((1023 + j) as u64) << 52)
    } else {
        f64::from_bits(1u64 << (j + 1074))
    }
}

/// Most halvings the evaluation headroom retry tries (see [`with_eval_headroom`]). Each
/// halving buys one factor of two of exponent headroom for the accumulation and the
/// quotient rule; 64 covers every growth the basis recurrence and the tensor-product
/// assembly produce for knot gaps down to `2^-64` of the curve scale — far below a gap the
/// basis recurrence can resolve. An input needing more keeps its non-finite result.
pub(crate) const MAX_EVAL_RESCUE_HALVINGS: i32 = 64;

/// Evaluates `eval` on the homogeneous cache; while the result is non-finite, retries with
/// the cache scaled down by exact powers of two (up to [`MAX_EVAL_RESCUE_HALVINGS`] times).
///
/// The homogeneous accumulation and the quotient rule are homogeneous of degree one in the
/// cache, and a power-of-two scale rounds exactly, so scaling the cache by `2^-j` scales
/// every intermediate by `2^-j`: a rational result — a quotient of two equally scaled
/// quantities — is scale invariant and is returned as computed, while a non-rational result
/// is scaled back by `2^j` through `restore`. This gives the derivative accumulation the
/// exponent headroom the cache scale alone cannot carry: a cache rescued away from an
/// underflow can hold components whose accumulation overflows while the Cartesian quotient
/// is finite. When no retry rescues the result, the first (unscaled) result is returned
/// unchanged, so a genuine overflow keeps its original value.
pub(crate) fn with_eval_headroom<T>(
    rational: bool,
    hw: &[Homogeneous],
    mut eval: impl FnMut(&[Homogeneous]) -> T,
    all_finite: impl Fn(&T) -> bool,
    mut restore: impl FnMut(&mut T, f64),
) -> T {
    let first = eval(hw);
    if all_finite(&first) {
        return first;
    }
    for j in 1..=MAX_EVAL_RESCUE_HALVINGS {
        let scaled: Vec<Homogeneous> = hw.iter().map(|h| scale(pow2(-j), *h)).collect();
        let out = eval(&scaled);
        if all_finite(&out) {
            let mut out = out;
            if !rational {
                restore(&mut out, pow2(j));
            }
            return out;
        }
    }
    first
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
/// `None`). Weights are first multiplied by [`weight_scale`] of the largest weight, an exact
/// power of two that is 1 for ordinary weights. When a `weight · coordinate` product would
/// then overflow or flush to zero, a further common power of two is chosen from the weight
/// and coordinate magnitudes: the scale is halved until every product is finite and every
/// scaled weight stays positive, and enlarged while that removes products flushed to zero.
/// The scale is tracked as an integer exponent and applied through [`pow2_mul`], so the
/// search is not limited to scales representable as `f64` (an all-subnormal cache needs
/// factors of `2^1074` and more). Homogeneous tuples are scale invariant, so the geometry
/// is unchanged. Inputs whose coordinate magnitudes span more than the finite range have no
/// single representable scale; [`cache_is_exact`] detects the flushed products left behind so
/// the constructors can refuse them.
pub(crate) fn homogeneous_points<P: ControlPoint>(
    points: &[P],
    weights: Option<&[f64]>,
) -> Vec<Homogeneous> {
    match weights {
        Some(w) => {
            let max_w = w.iter().fold(0.0f64, |m, &x| m.max(x));
            // `weight_scale` returns an exact power of two, so its exponent is read off
            // the bits and the whole search can run on integer exponents.
            let mut k = (weight_scale(max_w).to_bits() >> 52) as i32 - 1023;
            let mut hw = scale_points(points, w, k);
            // Overflow rescue: halve the common scale until every product is finite and
            // every scaled weight is positive. `2^-1074` is the smallest subnormal; one
            // further halving would flush the weights to zero.
            while !cache_is_usable(&hw) && k > -1074 {
                k -= 1;
                hw = scale_points(points, w, k);
            }
            // Underflow rescue: enlarge the scale while that keeps the cache usable and
            // removes more tuples whose nonzero coordinate flushed to zero. The search
            // runs past the largest finite `f64` scale — [`pow2_mul`] keeps the weight
            // scale exact — and stops at the first scale whose cache is unusable (the
            // weights themselves overflow there).
            if cache_is_usable(&hw) {
                let mut flushed = flushed_count(points, &hw);
                let mut k2 = k + 1;
                while flushed > 0 {
                    let cand = scale_points(points, w, k2);
                    if !cache_is_usable(&cand) {
                        break;
                    }
                    let f = flushed_count(points, &cand);
                    if f < flushed {
                        flushed = f;
                        hw = cand;
                    }
                    k2 += 1;
                }
            }
            hw
        }
        None => points.iter().map(|p| p.to_homogeneous(1.0)).collect(),
    }
}

/// The homogeneous tuples of `points` with each weight scaled by the exact power
/// `2^k` (`pow2_mul` keeps the scale exact for exponents beyond the `f64` range).
fn scale_points<P: ControlPoint>(points: &[P], w: &[f64], k: i32) -> Vec<Homogeneous> {
    points
        .iter()
        .zip(w)
        .map(|(p, &wi)| p.to_homogeneous(pow2_mul(wi, k)))
        .collect()
}

/// `w · 2^k`, exact for every exponent the search uses: for `k ≤ 1023` a single
/// multiplication by the exact [`pow2`]; past it, one factor of `2^1023` at a time
/// (each multiplication only shifts the exponent, so no intermediate rounds while
/// the weights are positive and the total shift stays exact).
fn pow2_mul(w: f64, k: i32) -> f64 {
    if k <= 1023 {
        return w * pow2(k);
    }
    let mut w = w;
    let mut rem = k;
    while rem > 1023 {
        w *= f64::from_bits(2046u64 << 52); // 2^1023
        rem -= 1023;
    }
    w * pow2(rem)
}

/// Whether a homogeneous cache is usable: every stored component is finite and every
/// scaled weight is positive.
pub(crate) fn cache_is_usable(hw: &[Homogeneous]) -> bool {
    hw.iter()
        .all(|h| h.iter().all(|c| c.is_finite()) && h[3] > 0.0)
}

/// Whether a homogeneous cache can represent `points`: every stored component is finite,
/// every scaled weight is positive, and no nonzero coordinate had its `weight · coordinate`
/// product flushed to zero. The constructors refuse inputs whose cache fails this (a common
/// power-of-two scale cannot always keep every product in the finite range).
pub(crate) fn cache_is_exact<P: ControlPoint>(points: &[P], hw: &[Homogeneous]) -> bool {
    cache_is_usable(hw) && flushed_count(points, hw) == 0
}

/// Tuples whose nonzero coordinate flushed its `weight · coordinate` product to zero.
pub(crate) fn flushed_count<P: ControlPoint>(points: &[P], hw: &[Homogeneous]) -> usize {
    points
        .iter()
        .zip(hw)
        .filter(|(p, h)| {
            p.xyz()
                .iter()
                .zip(&h[..3])
                .any(|(c, &v)| *c != 0.0 && v == 0.0)
        })
        .count()
}

/// `[x/w, y/w, z/w]`. Multiplies by the reciprocal when it is finite; otherwise (a subnormal
/// weight makes `1/w` overflow) divides component-wise, which stays finite for the true
/// quotient that the reciprocal path would lose to `Inf` and `0 * Inf`.
#[inline]
pub(crate) fn divide_by_weight(v: [f64; 3], w: f64) -> [f64; 3] {
    let inv = 1.0 / w;
    if inv.is_finite() {
        [v[0] * inv, v[1] * inv, v[2] * inv]
    } else {
        [v[0] / w, v[1] / w, v[2] / w]
    }
}

/// Cartesian point of a homogeneous point: the first three components divided by the weight
/// (rational) or taken as they are (non-rational, weight exactly 1 by construction).
#[inline(always)]
pub(crate) fn dehomogenize(h: Homogeneous, rational: bool) -> [f64; 3] {
    if rational {
        divide_by_weight([h[0], h[1], h[2]], h[3])
    } else {
        [h[0], h[1], h[2]]
    }
}
