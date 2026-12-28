//! NURBS surfaces: construction, validation, data access and editing.

use cw_math::{Interval, Matrix4, Point3};

use crate::basis::basis_functions;
use crate::curve::{NurbsCurve3, POINT_TOLERANCE};
use crate::error::{NurbsError, invalid};
use crate::point::{Homogeneous, axpy};
use crate::properties::NurbsSurfaceProperties;
use crate::spline::Spline;

/// Highest degree a surface direction may have; other surfaces are stored empty.
pub const MAX_SURFACE_DEGREE: usize = 25;

/// Smallest weight a surface may have; other surfaces are stored empty.
pub const MIN_SURFACE_WEIGHT: f64 = 1e-11;

/// Knot tolerance of surfaces: neighbouring knots closer than this are the same knot.
pub const SURFACE_KNOT_TOLERANCE: f64 = 1e-10;

/// Squared tolerance of the control-row comparisons of the periodic test.
const ROW_TOLERANCE_SQUARED: f64 = 1e-12;

/// Sample fractions of the closure test along the other direction.
const CLOSURE_NEAR: f64 = 0.6251637485769099;
const CLOSURE_FAR: f64 = 0.37483625142309;

/// A parameter direction of a surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Direction {
    /// The U direction (first parameter).
    U,
    /// The V direction (second parameter).
    V,
}

/// Index of control point `(i, j)` (`i` along U, `j` along V) in a surface's flat
/// control-point array with `count_v` points along V: U-major, `i · count_v + j`.
#[inline]
#[must_use]
pub const fn surface_point_index(i: usize, j: usize, count_v: usize) -> usize {
    i * count_v + j
}

/// One parameter direction of a surface.
#[derive(Clone, Debug, PartialEq, Default)]
pub(crate) struct Axis {
    pub(crate) degree: usize,
    pub(crate) count: usize,
    /// Knots as `getData` reports them.
    pub(crate) knots: Vec<f64>,
    /// Knots the direction is evaluated with (`count + degree + 1`).
    pub(crate) ev_knots: Vec<f64>,
    /// True when the geometry is periodic in this direction (see
    /// [`NurbsSurface::properties_u`]).
    pub(crate) periodic: bool,
    /// True when the boundary iso curves coincide (see [`NurbsSurface::is_closed_u`]).
    pub(crate) closed: bool,
}

impl Axis {
    /// The parameter range `[ev_knots[degree], ev_knots[count]]`, `[0, 1]` when empty.
    pub(crate) fn range(&self) -> Interval {
        if self.ev_knots.is_empty() {
            return Interval::new(0.0, 1.0);
        }
        Interval::new(self.ev_knots[self.degree], self.ev_knots[self.count])
    }

    /// The period of a periodic direction (the range length).
    pub(crate) fn period(&self) -> Option<f64> {
        self.periodic.then(|| {
            let r = self.range();
            r.end - r.start
        })
    }

    /// True when the first `degree` knots after the first and before the last equal the end
    /// knots within [`SURFACE_KNOT_TOLERANCE`].
    fn is_clamped(knots: &[f64], degree: usize) -> bool {
        let m = knots.len();
        (1..=degree).all(|i| {
            (knots[i] - knots[0]).abs() < SURFACE_KNOT_TOLERANCE
                && (knots[m - 1 - i] - knots[m - 1]).abs() < SURFACE_KNOT_TOLERANCE
        })
    }

    /// Builds a direction from its full knot vector (`count + degree + 1` knots, already
    /// checked). A clamped or degree-1 direction is stored with its first and last
    /// `degree + 1` knots replaced by the range ends; an unclamped one is evaluated on the
    /// given knots and reports them without the first and the last. A knot within
    /// [`SURFACE_KNOT_TOLERANCE`] of the previous one is set equal to it.
    fn new(degree: usize, count: usize, full: &[f64]) -> Self {
        let mut k = full.to_vec();
        for i in 1..k.len() {
            if (k[i] - k[i - 1]).abs() < SURFACE_KNOT_TOLERANCE {
                k[i] = k[i - 1];
            }
        }
        let (knots, ev_knots) = if degree == 1 || Self::is_clamped(&k, degree) {
            let (a, b) = (k[degree], k[count]);
            let mut c = k.clone();
            for x in &mut c[..=degree] {
                *x = a;
            }
            for x in &mut c[count..] {
                *x = b;
            }
            (c.clone(), c)
        } else {
            (k[1..k.len() - 1].to_vec(), k)
        };
        Self {
            degree,
            count,
            knots,
            ev_knots,
            periodic: false,
            closed: false,
        }
    }
}

/// A NURBS surface (API `NurbsSurface`).
///
/// `count_u × count_v` control points stored U-major (see [`surface_point_index`]), a degree
/// and knot vector per direction, and optionally one weight per control point. The control
/// points and weights are kept as given and combined only during evaluation. Whether a
/// direction is closed or periodic is decided from the geometry (see
/// [`properties_u`](Self::properties_u)).
///
/// A definition the surface kernel cannot hold (a degree above [`MAX_SURFACE_DEGREE`], a
/// weight below [`MIN_SURFACE_WEIGHT`] or not finite, knots that are not finite or decrease,
/// an interior knot repeated more than `degree` times or an end knot more than `degree + 1`
/// times, or a periodic direction given only `count` knots) is accepted by
/// [`create`](Self::create) but stored as the empty surface: degrees and counts 0, no points
/// or knots, every evaluation `(0, 0, 0)`, ranges `[0, 1]`, closed in both directions.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct NurbsSurface {
    pub(crate) u: Axis,
    pub(crate) v: Axis,
    pub(crate) points: Vec<Point3>,
    pub(crate) weights: Option<Vec<f64>>,
    pub(crate) rational: bool,
    pub(crate) empty: bool,
    /// True when a transform has reversed the reported normal.
    pub(crate) normal_flip: bool,
    /// The homogeneous control points used by evaluation.
    pub(crate) hw: Vec<Homogeneous>,
    /// The recorded singularity in u and v: bit 0 when the low end collapses to a point, bit 1
    /// when the high end does.
    pub(crate) singular: [u8; 2],
    /// Which directions the kernel counts as rational, u then v: both for a rational surface
    /// unless a file says otherwise, neither for a non-rational one.
    pub(crate) rational_dirs: [bool; 2],
    /// The kernel's form of each direction, u then v: 0 open, 1 closed, 2 periodic.
    pub(crate) forms: [u8; 2],
}

/// The full definition of a surface, as API `getData` returns it.
#[derive(Clone, Debug, PartialEq)]
pub struct NurbsSurfaceData {
    /// Degree in U.
    pub degree_u: usize,
    /// Degree in V.
    pub degree_v: usize,
    /// Control points along U.
    pub control_point_count_u: usize,
    /// Control points along V.
    pub control_point_count_v: usize,
    /// Control points, U-major.
    pub control_points: Vec<Point3>,
    /// U knots.
    pub knots_u: Vec<f64>,
    /// V knots.
    pub knots_v: Vec<f64>,
    /// Weights; empty for a non-rational surface.
    pub weights: Vec<f64>,
    /// U properties.
    pub properties_u: NurbsSurfaceProperties,
    /// V properties.
    pub properties_v: NurbsSurfaceProperties,
}

/// Validates a surface definition in API order.
#[allow(clippy::too_many_arguments)]
fn validate(
    degree_u: usize,
    degree_v: usize,
    count_u: usize,
    count_v: usize,
    points: &[Point3],
    knots_u: &[f64],
    knots_v: &[f64],
    weights: &[f64],
    properties_u: NurbsSurfaceProperties,
    properties_v: NurbsSurfaceProperties,
) -> Result<(), NurbsError> {
    if knots_u.is_empty() {
        return invalid("knotsU");
    }
    if knots_v.is_empty() {
        return invalid("knotsV");
    }
    if degree_u < 1 {
        return invalid("degreeU");
    }
    if degree_v < 1 {
        return invalid("degreeV");
    }
    let count_ok = |len: usize, count: usize, degree: usize, p: NurbsSurfaceProperties| {
        len == count + degree + 1 || (p.contains(NurbsSurfaceProperties::PERIODIC) && len == count)
    };
    if !count_ok(knots_u.len(), count_u, degree_u, properties_u) {
        return invalid("controlPointCountU");
    }
    if !count_ok(knots_v.len(), count_v, degree_v, properties_v) {
        return invalid("controlPointCountV");
    }
    if count_u.checked_mul(count_v) != Some(points.len()) {
        return invalid("controlPoints");
    }
    let rational = properties_u.contains(NurbsSurfaceProperties::RATIONAL);
    if rational != properties_v.contains(NurbsSurfaceProperties::RATIONAL) {
        return invalid("PropertiesV");
    }
    if !rational && !weights.is_empty() {
        return invalid("weights");
    }
    if rational && weights.len() != points.len() {
        return invalid("weights");
    }
    Ok(())
}

/// True when the kernel holds a direction with these knots: finite, non-decreasing (knots
/// within [`SURFACE_KNOT_TOLERANCE`] count as equal), no interior knot repeated more than
/// `degree` times and no end knot more than `degree + 1` times.
fn kernel_knots_ok(knots: &[f64], degree: usize) -> bool {
    if knots.iter().any(|k| !k.is_finite()) {
        return false;
    }
    if knots
        .windows(2)
        .any(|w| w[1] < w[0] && (w[1] - w[0]).abs() >= SURFACE_KNOT_TOLERANCE)
    {
        return false;
    }
    let m = knots.len();
    let mut i = 0;
    while i < m {
        let mut j = i + 1;
        while j < m && (knots[j] - knots[j - 1]).abs() < SURFACE_KNOT_TOLERANCE {
            j += 1;
        }
        let mult = j - i;
        let at_end = i == 0 || j == m;
        if mult > degree + 1 || (!at_end && mult > degree) {
            return false;
        }
        i = j;
    }
    true
}

impl NurbsSurface {
    // ----- construction -----

    /// API `NurbsSurface.create`.
    ///
    /// `weights` is one per control point when the properties carry the Rational flag (both
    /// directions must agree), empty otherwise. A direction whose properties carry the
    /// Periodic flag may also be given only `count` knots. No other input flag has an
    /// effect: closure and periodicity are decided from the geometry.
    ///
    /// # Errors
    /// In this order: `invalid argument knotsU` / `knotsV` (no knots), `degreeU` /
    /// `degreeV` (below 1), `controlPointCountU` / `controlPointCountV` (a knot count other
    /// than `count + degree + 1`, or `count` for a periodic direction), `controlPoints` (not
    /// `count_u · count_v` points), `PropertiesV` (the Rational flags of the two directions
    /// differ), `weights` (weights on a non-rational surface, or not one per point on a
    /// rational one). A definition passing these checks that the kernel cannot hold gives the
    /// empty surface (see [`NurbsSurface`]).
    #[allow(clippy::too_many_arguments)]
    pub fn create(
        degree_u: usize,
        degree_v: usize,
        control_point_count_u: usize,
        control_point_count_v: usize,
        control_points: &[Point3],
        knots_u: &[f64],
        knots_v: &[f64],
        weights: &[f64],
        properties_u: NurbsSurfaceProperties,
        properties_v: NurbsSurfaceProperties,
    ) -> Result<Self, NurbsError> {
        validate(
            degree_u,
            degree_v,
            control_point_count_u,
            control_point_count_v,
            control_points,
            knots_u,
            knots_v,
            weights,
            properties_u,
            properties_v,
        )?;
        let rational = properties_u.contains(NurbsSurfaceProperties::RATIONAL);
        let full_u = knots_u.len() == control_point_count_u + degree_u + 1;
        let full_v = knots_v.len() == control_point_count_v + degree_v + 1;
        let held = full_u
            && full_v
            && (1..=MAX_SURFACE_DEGREE).contains(&degree_u)
            && (1..=MAX_SURFACE_DEGREE).contains(&degree_v)
            && weights
                .iter()
                .all(|w| w.is_finite() && *w >= MIN_SURFACE_WEIGHT)
            && kernel_knots_ok(knots_u, degree_u)
            && kernel_knots_ok(knots_v, degree_v);
        if !held {
            return Ok(Self::empty_surface());
        }
        Ok(Self::build(
            [degree_u, degree_v],
            [control_point_count_u, control_point_count_v],
            control_points.to_vec(),
            rational.then(|| weights.to_vec()),
            [knots_u, knots_v],
        ))
    }

    /// A surface from a net the surface kernel itself produced, such as a clamped copy of
    /// another surface: full knot vectors (`count + degree + 1` each), points U-major and, for
    /// a rational net, one weight per point. Unlike [`create`](Self::create) it does not
    /// check the definition, since the kernel can produce nets `create` refuses (an end knot
    /// repeated once more where an interior knot meets the range end).
    #[must_use]
    pub fn from_kernel_net(
        degree: [usize; 2],
        count: [usize; 2],
        points: Vec<Point3>,
        weights: Option<Vec<f64>>,
        knots: [&[f64]; 2],
    ) -> Self {
        Self::build(degree, count, points, weights, knots)
    }

    /// A net read from a file the kernel wrote, held as the kernel holds it: like
    /// [`from_kernel_net`](Self::from_kernel_net), after checking only that the definition is
    /// well formed (degrees 1 to [`MAX_SURFACE_DEGREE`], `count + degree + 1` finite,
    /// non-decreasing knots per direction, `count_u · count_v` points, and for a rational net
    /// one finite weight of at least [`MIN_SURFACE_WEIGHT`] per point). `None` otherwise.
    #[must_use]
    pub fn from_kernel_file_net(
        degree: [usize; 2],
        count: [usize; 2],
        points: Vec<Point3>,
        weights: Option<Vec<f64>>,
        knots: [&[f64]; 2],
    ) -> Option<Self> {
        let dir_ok = |k: usize| {
            (1..=MAX_SURFACE_DEGREE).contains(&degree[k])
                && knots[k].len() == count[k] + degree[k] + 1
                && knots[k].iter().all(|x| x.is_finite())
                && knots[k].windows(2).all(|w| w[0] <= w[1])
        };
        let n = count[0].checked_mul(count[1])?;
        let weights_ok = weights.as_ref().is_none_or(|w| {
            w.len() == n && w.iter().all(|x| x.is_finite() && *x >= MIN_SURFACE_WEIGHT)
        });
        (dir_ok(0) && dir_ok(1) && points.len() == n && weights_ok)
            .then(|| Self::build(degree, count, points, weights, knots))
    }

    /// The empty surface (see [`NurbsSurface`]).
    fn empty_surface() -> Self {
        let mut s = Self {
            empty: true,
            ..Self::default()
        };
        s.u.closed = true;
        s.v.closed = true;
        s
    }

    /// Builds a held surface from full knot vectors and decides its closure and periodicity.
    pub(crate) fn build(
        degree: [usize; 2],
        count: [usize; 2],
        points: Vec<Point3>,
        weights: Option<Vec<f64>>,
        knots: [&[f64]; 2],
    ) -> Self {
        let mut s = Self {
            u: Axis::new(degree[0], count[0], knots[0]),
            v: Axis::new(degree[1], count[1], knots[1]),
            points,
            rational: weights.is_some(),
            rational_dirs: [weights.is_some(); 2],
            forms: [0, 0],
            weights,
            empty: false,
            normal_flip: false,
            hw: Vec::new(),
            singular: [0, 0],
        };
        s.hw = s.homogeneous_points();
        s.u.closed = s.ends_coincide(Direction::U);
        s.v.closed = s.ends_coincide(Direction::V);
        s.u.periodic = s.detect_periodic(Direction::U);
        s.v.periodic = s.detect_periodic(Direction::V);
        s.forms = [&s.u, &s.v].map(|a| u8::from(a.periodic) + u8::from(a.closed));
        s
    }

    /// Builds a surface from homogeneous control points (an edit's result).
    fn from_homogeneous(
        degree: [usize; 2],
        count: [usize; 2],
        hw: &[Homogeneous],
        rational: bool,
        knots: [&[f64]; 2],
    ) -> Self {
        let points = hw
            .iter()
            .map(|h| {
                if rational {
                    Point3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3])
                } else {
                    Point3::new(h[0], h[1], h[2])
                }
            })
            .collect();
        let weights = rational.then(|| hw.iter().map(|h| h[3]).collect());
        Self::build(degree, count, points, weights, knots)
    }

    // ----- data access -----

    /// API `getData`.
    #[must_use]
    pub fn get_data(&self) -> NurbsSurfaceData {
        NurbsSurfaceData {
            degree_u: self.u.degree,
            degree_v: self.v.degree,
            control_point_count_u: self.u.count,
            control_point_count_v: self.v.count,
            control_points: self.points.clone(),
            knots_u: self.u.knots.clone(),
            knots_v: self.v.knots.clone(),
            weights: self.weights.clone().unwrap_or_default(),
            properties_u: self.properties_u(),
            properties_v: self.properties_v(),
        }
    }

    /// API `set`: replaces the whole definition (same arguments and rules as
    /// [`create`](Self::create)). On failure the surface is unchanged. Returns `true`.
    ///
    /// # Errors
    /// As [`create`](Self::create).
    #[allow(clippy::too_many_arguments)]
    pub fn set(
        &mut self,
        degree_u: usize,
        degree_v: usize,
        control_point_count_u: usize,
        control_point_count_v: usize,
        control_points: &[Point3],
        knots_u: &[f64],
        knots_v: &[f64],
        weights: &[f64],
        properties_u: NurbsSurfaceProperties,
        properties_v: NurbsSurfaceProperties,
    ) -> Result<bool, NurbsError> {
        *self = Self::create(
            degree_u,
            degree_v,
            control_point_count_u,
            control_point_count_v,
            control_points,
            knots_u,
            knots_v,
            weights,
            properties_u,
            properties_v,
        )?;
        Ok(true)
    }

    /// True for the empty surface the kernel stores for a definition it cannot hold.
    #[inline]
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.empty
    }

    /// Degree in U.
    #[inline]
    #[must_use]
    pub fn degree_u(&self) -> usize {
        self.u.degree
    }

    /// Degree in V.
    #[inline]
    #[must_use]
    pub fn degree_v(&self) -> usize {
        self.v.degree
    }

    /// Control points along U.
    #[inline]
    #[must_use]
    pub fn control_point_count_u(&self) -> usize {
        self.u.count
    }

    /// Control points along V.
    #[inline]
    #[must_use]
    pub fn control_point_count_v(&self) -> usize {
        self.v.count
    }

    /// Number of reported U knots.
    #[inline]
    #[must_use]
    pub fn knot_count_u(&self) -> usize {
        self.u.knots.len()
    }

    /// Number of reported V knots.
    #[inline]
    #[must_use]
    pub fn knot_count_v(&self) -> usize {
        self.v.knots.len()
    }

    /// Control points, U-major, as given.
    #[inline]
    #[must_use]
    pub fn control_points(&self) -> &[Point3] {
        &self.points
    }

    /// Control point `(i, j)` (`i` along U, `j` along V).
    ///
    /// # Panics
    /// When the index is out of range.
    #[inline]
    #[must_use]
    pub fn control_point(&self, i: usize, j: usize) -> Point3 {
        assert!(i < self.u.count && j < self.v.count);
        self.points[surface_point_index(i, j, self.v.count)]
    }

    /// U knots as `getData` reports them: a clamped direction's full knots, an unclamped
    /// direction's knots without the first and the last.
    #[inline]
    #[must_use]
    pub fn knots_u(&self) -> &[f64] {
        &self.u.knots
    }

    /// V knots (see [`knots_u`](Self::knots_u)).
    #[inline]
    #[must_use]
    pub fn knots_v(&self) -> &[f64] {
        &self.v.knots
    }

    /// The full U knot vector the surface is evaluated with.
    #[inline]
    #[must_use]
    pub fn evaluation_knots_u(&self) -> &[f64] {
        &self.u.ev_knots
    }

    /// The full V knot vector the surface is evaluated with.
    #[inline]
    #[must_use]
    pub fn evaluation_knots_v(&self) -> &[f64] {
        &self.v.ev_knots
    }

    /// Weights, `None` for a non-rational surface.
    #[inline]
    #[must_use]
    pub fn weights(&self) -> Option<&[f64]> {
        self.weights.as_deref()
    }

    /// Homogeneous control points `(w·x, w·y, w·z, w)` (`w = 1` for a non-rational surface),
    /// indexed like [`control_point`](Self::control_point).
    #[must_use]
    pub fn homogeneous_points(&self) -> Vec<Homogeneous> {
        match &self.weights {
            Some(w) => self
                .points
                .iter()
                .zip(w)
                .map(|(p, &w)| [p.x * w, p.y * w, p.z * w, w])
                .collect(),
            None => self.points.iter().map(|p| [p.x, p.y, p.z, 1.0]).collect(),
        }
    }

    /// True when the surface is rational.
    #[inline]
    #[must_use]
    pub fn is_rational(&self) -> bool {
        self.rational
    }

    /// True when periodic in U.
    #[inline]
    #[must_use]
    pub fn is_periodic_u(&self) -> bool {
        self.u.periodic
    }

    /// True when periodic in V.
    #[inline]
    #[must_use]
    pub fn is_periodic_v(&self) -> bool {
        self.v.periodic
    }

    /// Reported U properties: Closed (2) when [`is_closed_u`](Self::is_closed_u), else Open
    /// (1); plus Periodic (4) when periodic in U and Rational (8) when rational.
    #[must_use]
    pub fn properties_u(&self) -> NurbsSurfaceProperties {
        Self::properties(&self.u, self.rational)
    }

    /// Reported V properties (see [`properties_u`](Self::properties_u)).
    #[must_use]
    pub fn properties_v(&self) -> NurbsSurfaceProperties {
        Self::properties(&self.v, self.rational)
    }

    fn properties(axis: &Axis, rational: bool) -> NurbsSurfaceProperties {
        let mut p = if axis.closed {
            NurbsSurfaceProperties::CLOSED
        } else {
            NurbsSurfaceProperties::OPEN
        };
        if axis.periodic {
            p |= NurbsSurfaceProperties::PERIODIC;
        }
        if rational {
            p |= NurbsSurfaceProperties::RATIONAL;
        }
        p
    }

    /// U parameter range `[knots[degree], knots[count]]` of the evaluation knots.
    #[inline]
    #[must_use]
    pub fn u_range(&self) -> Interval {
        self.u.range()
    }

    /// V parameter range.
    #[inline]
    #[must_use]
    pub fn v_range(&self) -> Interval {
        self.v.range()
    }

    /// U period, `None` when not periodic in U.
    #[inline]
    #[must_use]
    pub fn period_u(&self) -> Option<f64> {
        self.u.period()
    }

    /// V period, `None` when not periodic in V.
    #[inline]
    #[must_use]
    pub fn period_v(&self) -> Option<f64> {
        self.v.period()
    }

    /// True when the surface points at both ends of the U range coincide within the point
    /// tolerance at two V parameters, `0.6251637485769099·v_hi + 0.37483625142309·v_lo` and
    /// the mirrored one.
    #[inline]
    #[must_use]
    pub fn is_closed_u(&self) -> bool {
        self.u.closed
    }

    /// The same test in V.
    #[inline]
    #[must_use]
    pub fn is_closed_v(&self) -> bool {
        self.v.closed
    }

    fn axis(&self, dir: Direction) -> &Axis {
        match dir {
            Direction::U => &self.u,
            Direction::V => &self.v,
        }
    }

    /// Point at `(u, v)` with `dir`'s parameter first.
    fn point_dir(&self, dir: Direction, a: f64, b: f64) -> [f64; 3] {
        match dir {
            Direction::U => self.eval_uv(a, b, 0)[0][0],
            Direction::V => self.eval_uv(b, a, 0)[0][0],
        }
    }

    /// The closure test (see [`is_closed_u`](Self::is_closed_u)).
    fn ends_coincide(&self, dir: Direction) -> bool {
        let (r, o) = match dir {
            Direction::U => (self.u.range(), self.v.range()),
            Direction::V => (self.v.range(), self.u.range()),
        };
        let s1 = CLOSURE_NEAR * o.end + CLOSURE_FAR * o.start;
        let s2 = CLOSURE_NEAR * o.start + CLOSURE_FAR * o.end;
        [s1, s2].iter().all(|&s| {
            let a = self.point_dir(dir, r.start, s);
            let b = self.point_dir(dir, r.end, s);
            let d2 = (a[0] - b[0]) * (a[0] - b[0])
                + (a[1] - b[1]) * (a[1] - b[1])
                + (a[2] - b[2]) * (a[2] - b[2]);
            d2 <= POINT_TOLERANCE * POINT_TOLERANCE
        })
    }

    /// Control point of row `row` (index along `dir`) at index `k` along the other direction.
    fn row_point(&self, dir: Direction, row: usize, k: usize) -> usize {
        match dir {
            Direction::U => surface_point_index(row, k, self.v.count),
            Direction::V => surface_point_index(k, row, self.v.count),
        }
    }

    /// True when the boundary row of `dir` at the start or end collapses to a point: its
    /// consecutive control points lie within a squared distance of `1e-12` (weights
    /// ignored).
    pub fn row_collapsed(&self, dir: Direction, at_end: bool) -> bool {
        let (axis, other) = match dir {
            Direction::U => (&self.u, &self.v),
            Direction::V => (&self.v, &self.u),
        };
        let row = if at_end { axis.count - 1 } else { 0 };
        (0..other.count.saturating_sub(1)).all(|k| {
            let a = self.points[self.row_point(dir, row, k)];
            let b = self.points[self.row_point(dir, row, k + 1)];
            let d = [a.x - b.x, a.y - b.y, a.z - b.z];
            d[0] * d[0] + d[1] * d[1] + d[2] * d[2] <= ROW_TOLERANCE_SQUARED
        })
    }

    /// The periodic test for `dir`.
    ///
    /// The first and last control rows must match (squared difference at most `1e-12`, the
    /// weight counted as a fourth coordinate), neither boundary row may be collapsed, and at
    /// five parameters across the other direction (both ends included, skipping an end whose
    /// boundary row is collapsed) the unit derivatives along `dir` at the two ends must be
    /// parallel or opposite (or vanish): `|T₀ × T₁|² <= (100·1e-10)²`.
    fn detect_periodic(&self, dir: Direction) -> bool {
        let (axis, other) = match dir {
            Direction::U => (&self.u, &self.v),
            Direction::V => (&self.v, &self.u),
        };
        if axis.count < 2 {
            return false;
        }
        let last = axis.count - 1;
        let rows_match = (0..other.count).all(|k| {
            let ia = self.row_point(dir, 0, k);
            let ib = self.row_point(dir, last, k);
            let (a, b) = (self.points[ia], self.points[ib]);
            let mut d2 =
                (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z);
            if let Some(w) = &self.weights {
                d2 += (w[ia] - w[ib]) * (w[ia] - w[ib]);
            }
            d2 <= ROW_TOLERANCE_SQUARED
        });
        if !rows_match || self.row_collapsed(dir, false) || self.row_collapsed(dir, true) {
            return false;
        }
        let other_dir = match dir {
            Direction::U => Direction::V,
            Direction::V => Direction::U,
        };
        let (r, o) = (axis.range(), other.range());
        let lo_collapsed = self.row_collapsed(other_dir, false);
        let hi_collapsed = self.row_collapsed(other_dir, true);
        let unit = |t: [f64; 3]| {
            let l2 = t[0] * t[0] + t[1] * t[1] + t[2] * t[2];
            if l2 >= 1e-20 {
                let l = l2.sqrt();
                [t[0] / l, t[1] / l, t[2] / l]
            } else {
                [0.0; 3]
            }
        };
        let tangent = |a: f64, s: f64| match dir {
            Direction::U => self.eval_uv(a, s, 1)[1][0],
            Direction::V => self.eval_uv(s, a, 1)[0][1],
        };
        let limit = ((POINT_TOLERANCE * 100.0) * POINT_TOLERANCE) * 100.0;
        (0..5).all(|i| {
            let s = ((i as f64 * (o.end - o.start)) * 0.25) + o.start;
            if (s - o.start).abs() < 1e-11 && lo_collapsed
                || (s - o.end).abs() < 1e-11 && hi_collapsed
            {
                return true;
            }
            let t0 = unit(tangent(r.start, s));
            let t1 = unit(tangent(r.end, s));
            let c = [
                t0[1] * t1[2] - t0[2] * t1[1],
                t0[2] * t1[0] - t0[0] * t1[2],
                t0[0] * t1[1] - t0[1] * t1[0],
            ];
            c[0] * c[0] + c[1] * c[1] + c[2] * c[2] <= limit
        })
    }

    /// The recorded singularity in u and v, as a file stores it: bit 0 when the low end
    /// collapses to a point, bit 1 when the high end does. Zero unless set with
    /// [`with_singularity`](Self::with_singularity); edits do not keep it.
    #[must_use]
    pub fn singularity(&self) -> [u8; 2] {
        self.singular
    }

    /// This surface with the recorded singularity `s` (see
    /// [`singularity`](Self::singularity)); bits other than the two ends are dropped.
    #[must_use]
    pub fn with_singularity(mut self, s: [u8; 2]) -> Self {
        self.singular = s.map(|b| b & 3);
        self
    }

    /// Which directions the kernel counts as rational, u then v. A file can mark a rational
    /// surface rational in one direction only; the weights are still one per point, but some
    /// kernel searches treat the weight as constant along the other direction. Both for a
    /// rational surface unless set with
    /// [`with_rational_directions`](Self::with_rational_directions), neither for a
    /// non-rational one; edits do not keep it.
    #[must_use]
    pub fn rational_directions(&self) -> [bool; 2] {
        self.rational_dirs
    }

    /// This surface with the rational directions `d` (see
    /// [`rational_directions`](Self::rational_directions)). A non-rational surface, or `d`
    /// naming neither direction, leaves the surface as it is.
    #[must_use]
    pub fn with_rational_directions(mut self, d: [bool; 2]) -> Self {
        if self.rational && (d[0] || d[1]) {
            self.rational_dirs = d;
        }
        self
    }

    /// The kernel's form of each direction, u then v: 0 open, 1 closed, 2 periodic. A file
    /// records it with the surface; the kernel takes periodicity from it, not from the
    /// geometry. Unless set with [`with_kernel_forms`](Self::with_kernel_forms) it follows
    /// [`is_periodic_u`](Self::is_periodic_u) and [`is_closed_u`](Self::is_closed_u) (and the
    /// same in v); edits do not keep it.
    #[must_use]
    pub fn kernel_forms(&self) -> [u8; 2] {
        self.forms
    }

    /// This surface with the kernel forms `f` (see [`kernel_forms`](Self::kernel_forms)); a
    /// value other than 0, 1 or 2 leaves that direction as it is.
    #[must_use]
    pub fn with_kernel_forms(mut self, f: [u8; 2]) -> Self {
        for k in 0..2 {
            if f[k] <= 2 {
                self.forms[k] = f[k];
            }
        }
        self
    }

    /// Singular parameters in `dir`: none (no singularities are reported for NURBS
    /// surfaces).
    #[must_use]
    pub fn singular_parameters(&self, _dir: Direction) -> ([f64; 2], usize) {
        ([0.0; 2], 0)
    }

    // ----- editing -----

    /// Splines along `dir` over the evaluation knots: one per control-point line in the
    /// other direction.
    fn lines(&self, dir: Direction) -> Vec<Spline> {
        let hw = self.homogeneous_points();
        let cv = self.v.count;
        match dir {
            Direction::U => (0..cv)
                .map(|j| Spline {
                    degree: self.u.degree,
                    knots: self.u.ev_knots.clone(),
                    cps: (0..self.u.count)
                        .map(|i| hw[surface_point_index(i, j, cv)])
                        .collect(),
                })
                .collect(),
            Direction::V => (0..self.u.count)
                .map(|i| Spline {
                    degree: self.v.degree,
                    knots: self.v.ev_knots.clone(),
                    cps: hw[i * cv..(i + 1) * cv].to_vec(),
                })
                .collect(),
        }
    }

    /// Rebuilds from lines along `dir` (all with the same knots), keeping the other direction.
    fn with_lines(&self, dir: Direction, lines: &[Spline]) -> Self {
        let first = &lines[0];
        let (deg, n) = (first.degree, first.cps.len());
        match dir {
            Direction::U => {
                let cv = self.v.count;
                let mut hw = vec![[0.0; 4]; n * cv];
                for (j, l) in lines.iter().enumerate() {
                    for (i, &h) in l.cps.iter().enumerate() {
                        hw[surface_point_index(i, j, cv)] = h;
                    }
                }
                Self::from_homogeneous(
                    [deg, self.v.degree],
                    [n, cv],
                    &hw,
                    self.rational,
                    [&first.knots, &self.v.ev_knots],
                )
            }
            Direction::V => {
                let cu = self.u.count;
                let mut hw = Vec::with_capacity(cu * n);
                for l in lines {
                    hw.extend_from_slice(&l.cps);
                }
                Self::from_homogeneous(
                    [self.u.degree, deg],
                    [cu, n],
                    &hw,
                    self.rational,
                    [&self.u.ev_knots, &first.knots],
                )
            }
        }
    }

    fn edit_parameter(&self, dir: Direction, t: f64) -> Result<f64, NurbsError> {
        let r = self.axis(dir).range();
        if self.empty || !(t >= r.start && t <= r.end) {
            return invalid("parameter");
        }
        Ok(t)
    }

    /// Inserts the knot `t` in direction `dir` up to `times` times (capped at the degree).
    /// The geometry is unchanged. Returns the number of insertions.
    ///
    /// # Errors
    /// `invalid argument parameter` for a parameter outside the range.
    pub fn insert_knot(
        &mut self,
        dir: Direction,
        t: f64,
        times: usize,
    ) -> Result<usize, NurbsError> {
        let t = self.edit_parameter(dir, t)?;
        let mut lines = self.lines(dir);
        let mut n = 0;
        for l in &mut lines {
            n = l.insert_knot(t, times);
        }
        if n > 0 {
            *self = self.with_lines(dir, &lines);
        }
        Ok(n)
    }

    /// Raises the degree in direction `dir` by `by` without changing the geometry. That
    /// direction is clamped to its range first.
    ///
    /// # Errors
    /// `invalid argument degreeU` / `degreeV` when the new degree would exceed
    /// [`MAX_SURFACE_DEGREE`] or the surface is empty.
    pub fn elevate_degree(&mut self, dir: Direction, by: usize) -> Result<(), NurbsError> {
        if by == 0 {
            return Ok(());
        }
        let name = match dir {
            Direction::U => "degreeU",
            Direction::V => "degreeV",
        };
        let axis = self.axis(dir);
        if self.empty || by > MAX_SURFACE_DEGREE - axis.degree {
            return invalid(name);
        }
        let r = axis.range();
        let lines: Vec<Spline> = self
            .lines(dir)
            .into_iter()
            .map(|l| l.sub_spline(r.start, r.end).elevate_degree(by))
            .collect();
        *self = self.with_lines(dir, &lines);
        Ok(())
    }

    /// The patch over `[u0, u1] × [v0, v1]`, clamped and keeping the original parameters.
    ///
    /// # Errors
    /// `invalid argument parameter` for parameters outside the ranges or an empty range.
    pub fn extract(&self, u0: f64, u1: f64, v0: f64, v1: f64) -> Result<Self, NurbsError> {
        let mut s = self.clone();
        for (dir, a, b) in [(Direction::U, u0, u1), (Direction::V, v0, v1)] {
            let a = s.edit_parameter(dir, a)?;
            let b = s.edit_parameter(dir, b)?;
            if b <= a {
                return invalid("parameter");
            }
            let lines: Vec<Spline> = s
                .lines(dir)
                .into_iter()
                .map(|l| l.sub_spline(a, b))
                .collect();
            s = s.with_lines(dir, &lines);
        }
        Ok(s)
    }

    /// Reverses direction `dir` in place: control points flipped and knots mirrored over the
    /// knot vector (`k′ᵢ = k₀ + k_last − k_(last − i)`), keeping the shape.
    pub fn reverse(&mut self, dir: Direction) {
        if self.empty {
            return;
        }
        let lines: Vec<Spline> = self
            .lines(dir)
            .into_iter()
            .map(|l| {
                let m = l.knots.len();
                let sum = l.knots[0] + l.knots[m - 1];
                l.reversed(|k| sum - k)
            })
            .collect();
        *self = self.with_lines(dir, &lines);
    }

    /// The same surface with U and V swapped.
    #[must_use]
    pub fn transposed(&self) -> Self {
        if self.empty {
            return self.clone();
        }
        let (cu, cv) = (self.u.count, self.v.count);
        let mut pts = Vec::with_capacity(cu * cv);
        let mut ws = self.weights.as_ref().map(|_| Vec::with_capacity(cu * cv));
        for j in 0..cv {
            for i in 0..cu {
                let k = surface_point_index(i, j, cv);
                pts.push(self.points[k]);
                if let (Some(ws), Some(w)) = (&mut ws, &self.weights) {
                    ws.push(w[k]);
                }
            }
        }
        Self::build(
            [self.v.degree, self.u.degree],
            [cv, cu],
            pts,
            ws,
            [&self.v.ev_knots, &self.u.ev_knots],
        )
    }

    /// The exact iso curve with the parameter of direction `fixed` held at `t`: `fixed = U`
    /// gives the curve running along V at `u = t`, and the reverse. The curve keeps the
    /// running direction's degree and evaluation knots.
    ///
    /// # Errors
    /// `invalid argument parameter` for a parameter outside the range.
    pub fn iso_curve(&self, fixed: Direction, t: f64) -> Result<NurbsCurve3, NurbsError> {
        let t = self.edit_parameter(fixed, t)?;
        let (axis, other) = match fixed {
            Direction::U => (&self.u, &self.v),
            Direction::V => (&self.v, &self.u),
        };
        let p = axis.degree;
        let span =
            crate::surface_eval::surface_span(axis, t, crate::surface_eval::surface_side(axis, t));
        let mut n = vec![0.0; p + 1];
        basis_functions(p, &axis.ev_knots, span, t, &mut n);
        let hw = self.homogeneous_points();
        let cps: Vec<Homogeneous> = (0..other.count)
            .map(|k| {
                let mut acc = [0.0; 4];
                for (r, &nr) in n.iter().enumerate() {
                    let i = span - p + r;
                    let idx = match fixed {
                        Direction::U => surface_point_index(i, k, self.v.count),
                        Direction::V => surface_point_index(k, i, self.v.count),
                    };
                    acc = axpy(acc, nr, hw[idx]);
                }
                acc
            })
            .collect();
        let pts: Vec<Point3> = cps
            .iter()
            .map(|h| {
                if self.rational {
                    Point3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3])
                } else {
                    Point3::new(h[0], h[1], h[2])
                }
            })
            .collect();
        if self.rational {
            let w: Vec<f64> = cps.iter().map(|h| h[3]).collect();
            NurbsCurve3::create_rational(&pts, other.degree, &other.ev_knots, &w, false)
        } else {
            NurbsCurve3::create_non_rational(&pts, other.degree, &other.ev_knots, false)
        }
    }

    /// API `transformBy`: the projective row of `m` is ignored and the weights are kept.
    ///
    /// The three upper columns `X`, `Y`, `Z` are each divided by their length
    /// `√((y² + x²) + z²)` when it exceeds `1e-12`. The scale `s` is the length of the first
    /// column, or exactly 1 when that length exceeds 0.5 and the column differs from its unit
    /// vector by a squared length of at most `1e-24`. Each control point becomes
    /// `s·((y·Y + x·X) + z·Z) + T`, with `T` the fourth column. When `|s − 1| > 1e-11` the
    /// scaled axes must form a similarity (pairwise orthogonal within `1e-10`, equal lengths
    /// within `1e-11`, length at least `1e-11`); otherwise the control points are left as they
    /// are. A determinant of the upper 3×3 below `1e-10` reverses the reported normal.
    ///
    /// # Errors
    /// Never; the `Result` keeps the shape of the other geometry types' transforms.
    pub fn transform_by(&mut self, m: &Matrix4) -> Result<(), NurbsError> {
        let a = &m.m;
        let det = (a[1][1] * a[2][2] - a[1][2] * a[2][1]) * a[0][0]
            - (a[0][1] * a[2][2] - a[0][2] * a[2][1]) * a[1][0]
            + (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * a[2][0];
        if det < 1e-10 {
            self.normal_flip = !self.normal_flip;
        }
        if self.empty {
            return Ok(());
        }
        self.replace_positions(self.transform_points(m));
        Ok(())
    }

    /// Apply a modelling-space affine map to the entire control net, keeping
    /// the knots and rational weights. Reflections preserve outward normals.
    pub fn transform_affine(&mut self, m: &Matrix4) {
        if self.empty {
            return;
        }
        let points = self.points.iter().map(|p| m.transform_point(*p)).collect();
        if m.determinant() < 0. {
            self.normal_flip = !self.normal_flip;
        }
        self.replace_positions(points);
    }

    fn replace_positions(&mut self, pts: Vec<Point3>) {
        let weights = self.weights.clone();
        let flip = self.normal_flip;
        *self = Self::build(
            [self.u.degree, self.v.degree],
            [self.u.count, self.v.count],
            pts,
            weights,
            [&self.u.ev_knots, &self.v.ev_knots],
        );
        self.normal_flip = flip;
    }

    /// The control points mapped as described on [`transform_by`](Self::transform_by).
    fn transform_points(&self, m: &Matrix4) -> Vec<Point3> {
        let a = &m.m;
        let len = |c: [f64; 3]| ((c[1] * c[1] + c[0] * c[0]) + c[2] * c[2]).sqrt();
        let unit = |c: [f64; 3]| {
            let l = len(c);
            if l > 1e-12 {
                [c[0] / l, c[1] / l, c[2] / l]
            } else {
                c
            }
        };
        let col = |j: usize| [a[0][j], a[1][j], a[2][j]];
        let (x, y, z) = (unit(col(0)), unit(col(1)), unit(col(2)));
        let c0 = col(0);
        let l0 = len(c0);
        let s = if l0 > 0.5 {
            let d = [c0[0] - c0[0] / l0, c0[1] - c0[1] / l0, c0[2] - c0[2] / l0];
            if (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2] <= 1e-24 {
                1.0
            } else {
                l0
            }
        } else {
            l0
        };
        let t = col(3);
        if (s - 1.0).abs() > 1e-11 {
            let rows = [x, y, z].map(|c| c.map(|v| v * s));
            let lens = rows.map(len);
            let dot = |a: [f64; 3], b: [f64; 3]| (a[1] * b[1] + a[0] * b[0]) + a[2] * b[2];
            let orthogonal = [(0, 1), (0, 2), (1, 2)].iter().all(|&(i, j)| {
                let d = dot(rows[i], rows[j]);
                d * d < 1e-20 * (lens[i] * lens[i]) * (lens[j] * lens[j])
            });
            let equal = [(0, 1), (0, 2), (1, 2)]
                .iter()
                .all(|&(i, j)| (lens[i] - lens[j]).abs() <= 1e-11);
            if !(orthogonal && equal && lens[0] >= 1e-11) {
                return self.points.clone();
            }
        }
        self.points
            .iter()
            .map(|p| {
                let q: [f64; 3] = std::array::from_fn(|i| (p.y * y[i] + p.x * x[i]) + p.z * z[i]);
                Point3::new(s * q[0] + t[0], s * q[1] + t[1], s * q[2] + t[2])
            })
            .collect()
    }
}
