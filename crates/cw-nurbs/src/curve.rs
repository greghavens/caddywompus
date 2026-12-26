//! NURBS curves in 2D and 3D: construction, data access and editing.

use std::marker::PhantomData;

use cw_math::{Interval, Point2, Point3};

use crate::basis::{MAX_ORDER, curve_span_parameter};
use crate::error::{NurbsError, invalid};
use crate::point::{ControlPoint, Homogeneous, blend_pair, dehomogenize, homogeneous_points};
use crate::power::SpanPoly;
use crate::spline::Spline;

/// Point tolerance (cm): two points closer than this are the same point (closure, the
/// on-curve parameter test, joining two curves).
pub const POINT_TOLERANCE: f64 = 1e-10;

/// Knot tolerance: two knots closer than this are the same knot value.
pub const KNOT_TOLERANCE: f64 = 1e-9;

/// A NURBS curve with control points of type `P` ([`Point2`] or [`Point3`]).
///
/// Matches API `NurbsCurve2D` / `NurbsCurve3D`.
///
/// A non-periodic curve has `N` control points, a degree `d ≥ 1` and `N + d + 1` knots. It is
/// kept clamped: a knot vector whose two ends are not already repeated `d + 1` times is
/// converted on creation to the clamped form over `[knots[d], knots[N]]`. A periodic curve
/// has `N` control points and `N` knots `t₀ … t_L` (`L = N − 1`) and is kept as given: its
/// range is `[t₀, t_L]` with period `T = t_L − t₀`, the knot sequence continues outside the
/// given knots by whole periods and the control points repeat with period `L`, so the last
/// control point does not take part in the shape.
///
/// The weighted control points `(w·x, w·y, w·z, w)` are stored; the Cartesian getters divide
/// them by their weights again.
#[derive(Clone, Debug, PartialEq)]
pub struct NurbsCurve<P: ControlPoint> {
    degree: usize,
    knots: Vec<f64>,
    hw: Vec<Homogeneous>,
    rational: bool,
    periodic: bool,
    /// Stored periodic by a kernel file: the curve is held clamped as stored, closed, and
    /// a parameter outside its range is wrapped into it by whole periods.
    kernel_periodic: bool,
    /// Knots of the evaluation layout: the stored knots (padded to at least `2d + 1`) for a
    /// non-periodic curve, the periodic knot sequence over `[t₋d, t_(L+d)]` otherwise.
    ev_knots: Vec<f64>,
    /// Weighted control points of the evaluation layout (padded with zero tuples where the
    /// evaluation layout needs more points than are stored).
    ev_hw: Vec<Homogeneous>,
    /// True when evaluation divides by the accumulated weight (rational, or padded).
    ev_divide: bool,
    /// The reported parameter range when a trim set it apart from the knots.
    range: Option<Interval>,
    /// The curve's own evaluator (see [`eval_at`](Self::eval_at)).
    own: OwnState,
    _point: PhantomData<P>,
}

/// State of a curve's own evaluator: its cached span and whether plain points are still
/// evaluated by de Boor's algorithm inside the range.
#[derive(Debug, Default)]
struct OwnEval {
    poly: SpanPoly,
    power_mode: bool,
}

/// The curve's own evaluator behind a lock, boxed to keep curves small. A copy of a curve
/// starts with a fresh one, and it takes no part in comparisons.
#[derive(Debug, Default)]
struct OwnState(Box<std::sync::Mutex<OwnEval>>);

impl OwnState {
    fn lock(&self) -> std::sync::MutexGuard<'_, OwnEval> {
        self.0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }
}

impl Clone for OwnState {
    fn clone(&self) -> Self {
        Self::default()
    }
}

impl PartialEq for OwnState {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

/// A 2D NURBS curve (API `NurbsCurve2D`).
pub type NurbsCurve2 = NurbsCurve<Point2>;
/// A 3D NURBS curve (API `NurbsCurve3D`).
pub type NurbsCurve3 = NurbsCurve<Point3>;

/// The full definition of a curve, as API `getData` returns it.
#[derive(Clone, Debug, PartialEq)]
pub struct NurbsCurveData<P> {
    /// Control points.
    pub control_points: Vec<P>,
    /// Degree.
    pub degree: usize,
    /// Knot vector.
    pub knots: Vec<f64>,
    /// True for a rational curve.
    pub is_rational: bool,
    /// Weights; empty for a non-rational curve.
    pub weights: Vec<f64>,
    /// True for a periodic curve.
    pub is_periodic: bool,
}

/// Validates a curve definition in this order: knots present, weights present (rational
/// creation), degree, knot count, weight count.
fn validate(
    n: usize,
    degree: usize,
    knots: &[f64],
    weights: Option<&[f64]>,
    periodic: bool,
) -> Result<(), NurbsError> {
    if knots.is_empty() {
        return invalid("knots");
    }
    if weights.is_some_and(<[f64]>::is_empty) {
        return invalid("weights");
    }
    if degree < 1 {
        return invalid("degree");
    }
    if periodic {
        if knots.len() != n {
            return invalid("knots");
        }
    } else if knots.len() != n + degree + 1 {
        return invalid("controlPoints");
    }
    if weights.is_some_and(|w| w.len() != n) {
        return invalid("weights");
    }
    Ok(())
}

/// True when two neighbouring knots count as the same value.
#[inline]
fn same_knot(a: f64, b: f64) -> bool {
    (b - a).abs() < KNOT_TOLERANCE
}

/// True when a non-periodic knot vector is already clamped: at least `2(d + 1)` knots whose
/// first and last values each repeat `d + 1` times (neighbours within [`KNOT_TOLERANCE`]).
fn is_clamped_layout(knots: &[f64], degree: usize) -> bool {
    let m = knots.len();
    m >= 2 * (degree + 1)
        && (0..degree).all(|i| same_knot(knots[i], knots[i + 1]))
        && (m - 1 - degree..m - 1).all(|i| same_knot(knots[i], knots[i + 1]))
}

/// `t` brought into `[a, b]` by whole periods `T = b − a` (with a slack of five units of
/// rounding at each end). Parameters that a period cannot move are returned unchanged.
pub(crate) fn wrap_periodic(t: f64, a: f64, b: f64) -> f64 {
    let period = b - a;
    if !(period > 0.0 && period.is_finite() && t.is_finite()) {
        return t;
    }
    let mut t = t;
    let hi = b + 5.0 * f64::EPSILON * b.abs();
    let lo = a - 5.0 * f64::EPSILON * a.abs();
    while t > hi {
        let next = t - period;
        if next == t {
            break;
        }
        t = next;
    }
    while t < lo {
        let next = t + period;
        if next == t {
            break;
        }
        t = next;
    }
    t
}

/// The knot sequence and control points a curve is evaluated with (see the fields of
/// [`NurbsCurve`]), and whether evaluation divides by the accumulated weight.
fn eval_layout(
    degree: usize,
    knots: &[f64],
    hw: &[Homogeneous],
    rational: bool,
    periodic: bool,
) -> (Vec<f64>, Vec<Homogeneous>, bool) {
    let p = degree;
    let (mut ek, mut eh) = if periodic && !knots.is_empty() {
        let l = knots.len() - 1;
        let t0 = knots[0];
        let period = knots[l] - t0;
        let tau = |j: isize| -> f64 {
            if l == 0 {
                return t0;
            }
            let (mut j, mut shift) = (j, 0.0);
            while j < 0 {
                j += l as isize;
                shift -= period;
            }
            while j > l as isize {
                j -= l as isize;
                shift += period;
            }
            knots[j as usize] + shift
        };
        let ek: Vec<f64> = (-(p as isize)..=(l + p) as isize).map(tau).collect();
        let count = l + p;
        // A periodic layout left with fewer points than knots (a trim inside the period)
        // reads zero tuples where no point is stored.
        let eh: Vec<Homogeneous> = (0..count)
            .map(|k| {
                let i = if l == 0 {
                    0
                } else {
                    (k as isize - p as isize).rem_euclid(l as isize) as usize
                };
                hw.get(i).copied().unwrap_or([0.0; 4])
            })
            .collect();
        (ek, eh)
    } else {
        (knots.to_vec(), hw.to_vec())
    };
    let last = *ek.last().unwrap_or(&0.0);
    while ek.len() < 2 * p + 1 {
        ek.push(last);
    }
    let need = (ek.len() - p - 1).max(p + 1);
    let padded = eh.len() < need;
    while eh.len() < need {
        eh.push([0.0; 4]);
    }
    (ek, eh, rational || padded)
}

impl<P: ControlPoint> NurbsCurve<P> {
    // ----- construction -----

    /// API `createNonRational`.
    ///
    /// # Errors
    /// In this order: `invalid argument knots` (no knots), `degree` (below 1),
    /// `controlPoints` (a non-periodic curve without exactly `N + degree + 1` knots) or `knots`
    /// (a periodic curve without exactly `N` knots).
    pub fn create_non_rational(
        control_points: &[P],
        degree: usize,
        knots: &[f64],
        is_periodic: bool,
    ) -> Result<Self, NurbsError> {
        validate(control_points.len(), degree, knots, None, is_periodic)?;
        Ok(Self::build(
            control_points,
            None,
            degree,
            knots,
            is_periodic,
        ))
    }

    /// API `createRational`: as [`create_non_rational`](Self::create_non_rational) plus
    /// one weight per control point. The weights are used as given (zero, negative and
    /// non-finite weights included); the curve is rational because weights were given.
    ///
    /// # Errors
    /// As `create_non_rational`, and `invalid argument weights` (no weights, checked before the
    /// degree, or not one weight per control point, checked last).
    pub fn create_rational(
        control_points: &[P],
        degree: usize,
        knots: &[f64],
        weights: &[f64],
        is_periodic: bool,
    ) -> Result<Self, NurbsError> {
        validate(
            control_points.len(),
            degree,
            knots,
            Some(weights),
            is_periodic,
        )?;
        Ok(Self::build(
            control_points,
            Some(weights),
            degree,
            knots,
            is_periodic,
        ))
    }

    /// Stores a validated definition.
    ///
    /// A non-periodic knot vector that is not clamped (and has more control points than the
    /// degree) is converted to the clamped form over `[knots[d], knots[N]]` by knot insertion.
    /// That conversion works on the control points as given together with their weights,
    /// without weighting them first, so a rational curve converted this way evaluates to
    /// `Σ Nᵢ·Pᵢ / Σ Nᵢ·wᵢ`.
    fn build(
        points: &[P],
        weights: Option<&[f64]>,
        degree: usize,
        knots: &[f64],
        periodic: bool,
    ) -> Self {
        let rational = weights.is_some();
        let n = points.len();
        let convertible = !periodic
            && n > degree
            && !is_clamped_layout(knots, degree)
            && knots.windows(2).all(|w| w[0] <= w[1])
            && knots.iter().all(|k| k.is_finite())
            && knots[degree] < knots[n];
        if !convertible {
            return Self::from_stored(
                degree,
                knots.to_vec(),
                homogeneous_points(points, weights),
                rational,
                periodic,
            );
        }
        let raw: Vec<Homogeneous> = points
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let c = p.xyz();
                [c[0], c[1], c[2], weights.map_or(1.0, |w| w[i])]
            })
            .collect();
        let s = Spline {
            degree,
            knots: knots.to_vec(),
            cps: raw,
        }
        .sub_spline(knots[degree], knots[n]);
        Self::from_stored(degree, s.knots, s.cps, rational, false)
    }

    /// Builds from stored data (weighted control points).
    pub(crate) fn from_stored(
        degree: usize,
        knots: Vec<f64>,
        hw: Vec<Homogeneous>,
        rational: bool,
        periodic: bool,
    ) -> Self {
        let (ev_knots, ev_hw, ev_divide) = eval_layout(degree, &knots, &hw, rational, periodic);
        Self {
            degree,
            knots,
            hw,
            rational,
            periodic,
            kernel_periodic: false,
            ev_knots,
            ev_hw,
            ev_divide,
            range: None,
            own: OwnState::default(),
            _point: PhantomData,
        }
    }

    /// The stored homogeneous spline.
    pub(crate) fn to_spline(&self) -> Spline {
        Spline {
            degree: self.degree,
            knots: self.knots.clone(),
            cps: self.hw.clone(),
        }
    }

    // ----- data access -----

    /// Index of the stored control point reported at index `i`. A periodic curve reports
    /// stored point `i − 1` at index `i ≥ 1` and stored point `N − 2` at index 0.
    fn reported_index(&self, i: usize) -> usize {
        let n = self.hw.len();
        if !self.periodic || n < 2 {
            i
        } else if i == 0 {
            n - 2
        } else {
            i - 1
        }
    }

    /// API `getData`. `weights` is empty for a non-rational curve.
    #[must_use]
    pub fn get_data(&self) -> NurbsCurveData<P> {
        NurbsCurveData {
            control_points: self.control_points(),
            degree: self.degree,
            knots: self.knots.clone(),
            is_rational: self.rational,
            weights: self.weights().unwrap_or_default(),
            is_periodic: self.periodic,
        }
    }

    /// API `set`: replaces the whole definition. On failure the curve is unchanged.
    ///
    /// The weights are read only when `is_rational` is true and `weights` is not empty; with
    /// `is_rational` true and no weights the curve becomes non-rational.
    ///
    /// Returns `Ok(false)` on success, as API `set` does: it reports `false` even
    /// though the curve has been replaced.
    ///
    /// # Errors
    /// As [`create_non_rational`](Self::create_non_rational), and `invalid argument weights`
    /// when weights are read and their count is not the control-point count.
    pub fn set(
        &mut self,
        control_points: &[P],
        degree: usize,
        knots: &[f64],
        is_rational: bool,
        weights: &[f64],
        is_periodic: bool,
    ) -> Result<bool, NurbsError> {
        let w = (is_rational && !weights.is_empty()).then_some(weights);
        validate(control_points.len(), degree, knots, w, is_periodic)?;
        *self = Self::build(control_points, w, degree, knots, is_periodic);
        Ok(false)
    }

    /// Number of control points.
    #[inline]
    #[must_use]
    pub fn control_point_count(&self) -> usize {
        self.hw.len()
    }

    /// Degree.
    #[inline]
    #[must_use]
    pub fn degree(&self) -> usize {
        self.degree
    }

    /// Number of knots.
    #[inline]
    #[must_use]
    pub fn knot_count(&self) -> usize {
        self.knots.len()
    }

    /// True when the curve was given weights (whatever their values).
    #[inline]
    #[must_use]
    pub fn is_rational(&self) -> bool {
        self.rational
    }

    /// True for a periodic curve.
    #[inline]
    #[must_use]
    pub fn is_periodic(&self) -> bool {
        self.periodic
    }

    /// True when the curve's start and end points coincide within [`POINT_TOLERANCE`], or
    /// when its range is bounded, its start knot (and, for a non-periodic curve, its end
    /// knot) has multiplicity at least `degree + 1` and its first and last stored weighted
    /// control points coincide within that tolerance.
    #[must_use]
    pub fn is_closed(&self) -> bool {
        let tol2 = POINT_TOLERANCE * POINT_TOLERANCE;
        let r = self.parameter_range();
        let a = self.eval_at(r.start, 0)[0];
        let b = self.eval_at(r.end, 0)[0];
        let d2 = (a[1] - b[1]) * (a[1] - b[1])
            + (a[0] - b[0]) * (a[0] - b[0])
            + (a[2] - b[2]) * (a[2] - b[2]);
        if d2 <= tol2 {
            return true;
        }
        let order = self.degree + 1;
        let k = &self.knots;
        let (Some(&first), Some(&last)) = (k.first(), k.last()) else {
            return false;
        };
        let (Some(h0), Some(h1)) = (self.hw.first(), self.hw.last()) else {
            return false;
        };
        let start_mult = k.iter().filter(|&&x| x == first).count();
        let end_mult = k.iter().filter(|&&x| x == last).count();
        let hd2 = (h0[1] - h1[1]) * (h0[1] - h1[1])
            + (h0[0] - h1[0]) * (h0[0] - h1[0])
            + (h0[2] - h1[2]) * (h0[2] - h1[2]);
        r.is_bounded() && start_mult >= order && (self.periodic || end_mult >= order) && hd2 <= tol2
    }

    /// Control points: each stored weighted point divided by its weight (so a rational
    /// point can differ from the given one in the last bit). For a periodic curve see
    /// [`NurbsCurve`]: index 0 and the last index report the second-to-last stored point and
    /// index `i ≥ 1` reports stored point `i − 1`.
    #[must_use]
    pub fn control_points(&self) -> Vec<P> {
        (0..self.hw.len())
            .map(|i| P::from_xyz(dehomogenize(self.hw[self.reported_index(i)], self.rational)))
            .collect()
    }

    /// Knot vector.
    #[inline]
    #[must_use]
    pub fn knots(&self) -> &[f64] {
        &self.knots
    }

    /// Weights (in the order of [`control_points`](Self::control_points)), `None` for a
    /// non-rational curve.
    #[must_use]
    pub fn weights(&self) -> Option<Vec<f64>> {
        self.rational.then(|| {
            (0..self.hw.len())
                .map(|i| self.hw[self.reported_index(i)][3])
                .collect()
        })
    }

    /// The stored weighted control points `(w·x, w·y, w·z, w)` (`z = 0` in 2D; `w = 1` for a
    /// non-rational curve), in storage order.
    #[inline]
    #[must_use]
    pub fn homogeneous_points(&self) -> &[Homogeneous] {
        &self.hw
    }

    /// Parameter range: `[knots[d], knots[N]]` for a non-periodic curve, `[t₀, t_L]` for a
    /// periodic one. It is reversed or empty when the knots are.
    #[inline]
    #[must_use]
    pub fn parameter_range(&self) -> Interval {
        self.range.unwrap_or_else(|| self.knot_range())
    }

    /// The parameter range given by the knots (see [`parameter_range`](Self::parameter_range)).
    #[inline]
    #[must_use]
    pub(crate) fn knot_range(&self) -> Interval {
        let k = &self.ev_knots;
        Interval::new(k[self.degree], k[k.len() - 1 - self.degree])
    }

    /// The curve marked as stored periodic by a kernel file (see
    /// [`is_kernel_periodic`](Self::is_kernel_periodic)), or not.
    #[must_use]
    pub fn with_kernel_periodic(mut self, on: bool) -> Self {
        self.kernel_periodic = on;
        self
    }

    /// True for a curve a kernel file stores periodic: it is held clamped as stored, its
    /// period is its range's length and parameters outside the range wrap into it.
    #[inline]
    #[must_use]
    pub fn is_kernel_periodic(&self) -> bool {
        self.kernel_periodic
    }

    /// Period of a periodic curve (`t_L − t₀`), or of one a kernel file stores periodic
    /// (its range's length); `None` otherwise.
    #[inline]
    #[must_use]
    pub fn period(&self) -> Option<f64> {
        (self.periodic || self.kernel_periodic).then(|| {
            let r = self.parameter_range();
            r.end - r.start
        })
    }

    // ----- evaluation -----

    /// Knots of the evaluation layout.
    #[inline]
    pub(crate) fn ev_knots(&self) -> &[f64] {
        &self.ev_knots
    }

    /// Weighted control points of the evaluation layout.
    #[inline]
    pub(crate) fn ev_points(&self) -> &[Homogeneous] {
        &self.ev_hw
    }

    /// True when evaluation divides by the accumulated weight.
    #[inline]
    pub(crate) fn ev_rational(&self) -> bool {
        self.ev_divide
    }

    /// Number of evaluation spans' control points (`ev_knots.len() − degree − 1`).
    #[inline]
    pub(crate) fn ev_count(&self) -> usize {
        self.ev_knots.len() - self.degree - 1
    }

    /// A periodic curve's parameter brought into its range by whole periods; other curves'
    /// parameters unchanged.
    #[inline]
    pub(crate) fn wrap(&self, t: f64) -> f64 {
        if self.periodic || self.kernel_periodic {
            let r = self.parameter_range();
            wrap_periodic(t, r.start, r.end)
        } else {
            t
        }
    }

    /// Cartesian point and derivatives `[C, C′, C″, C‴]` (up to `order`) at `t` through the
    /// curve's own evaluator. A periodic curve wraps `t` into its range; the span is chosen as
    /// described on [`curve_span_parameter`](crate::basis::curve_span_parameter) and its
    /// polynomial evaluated at `t` itself (so parameters outside a non-periodic range
    /// extrapolate).
    ///
    /// A plain point (`order` 0) at a parameter that selects its own span is computed by de
    /// Boor's algorithm and divided by its weight, until
    /// [`closest_parameter`](Self::closest_parameter) has switched the curve to its power
    /// form; other points and every derivative come from the span's power expansion, which is
    /// kept between calls. No parameter check is made.
    #[must_use]
    pub fn eval_at(&self, t: f64, order: usize) -> [[f64; 3]; 4] {
        let t = self.wrap(t);
        let mut st = self.own.lock();
        if order == 0 {
            let s = curve_span_parameter(self.degree, &self.ev_knots, t);
            let point = if !st.power_mode && s == t {
                st.poly.de_boor(self, t)
            } else {
                st.poly.own_derivatives(self, t, 0)[0]
            };
            return [point, [0.0; 3], [0.0; 3], [0.0; 3]];
        }
        st.poly.own_derivatives(self, t, order)
    }

    /// Replaces the definition with `next` in place: the evaluator's cached span is dropped
    /// but its mode is kept.
    fn replace_keeping_mode(&mut self, next: Self) {
        let mode = self.own.lock().power_mode;
        *self = next;
        self.own.lock().power_mode = mode;
    }

    /// Switches the curve's own evaluator to the power form for plain points as well,
    /// dropping its cached span when it was not in that mode yet.
    pub(crate) fn use_power_form(&self) {
        let mut st = self.own.lock();
        if !st.power_mode {
            st.power_mode = true;
            st.poly = SpanPoly::default();
        }
    }

    /// The on-curve parameter test: the start and end points are evaluated, then `t` is
    /// accepted when it lies in the parameter range (a NaN parameter is accepted too) or when
    /// the point at `t` coincides within [`POINT_TOLERANCE`] with the start or the end point.
    #[must_use]
    pub fn accepts_parameter(&self, t: f64) -> bool {
        let r = self.parameter_range();
        let start = self.eval_at(r.start, 0)[0];
        let end = self.eval_at(r.end, 0)[0];
        if !(t < r.start || t > r.end) {
            return true;
        }
        let q = self.eval_at(t, 0)[0];
        let near = |c: [f64; 3]| {
            let (dx, dy, dz) = (c[0] - q[0], c[1] - q[1], c[2] - q[2]);
            dy * dy + dx * dx + dz * dz <= POINT_TOLERANCE * POINT_TOLERANCE
        };
        near(start) || near(end)
    }

    // ----- Bézier decomposition -----

    /// The Bézier decomposition: one homogeneous Bézier control polygon (degree + 1 points)
    /// per nonempty knot span of the evaluation layout inside the parameter range, in knot
    /// order, keeping the curve's degree. Spans inside a repeated knot carry no polynomial
    /// piece and are skipped; consecutive polygons meet at knots of multiplicity at most
    /// `degree`, while across a jump knot (multiplicity `degree + 1`) they end and start at
    /// the curve's different one-sided limits. A periodic curve's polygons cover one period.
    /// For a rational curve the polygons are homogeneous (`w·x, w·y, w·z, w`); their
    /// projections are the Cartesian Bézier control points.
    #[must_use]
    pub fn bezier_segments(&self) -> Vec<Vec<Homogeneous>> {
        let p = self.degree;
        let mut out = Vec::new();
        for span in p..self.ev_count() {
            let (lo, hi) = (self.ev_knots[span], self.ev_knots[span + 1]);
            if lo < hi {
                out.push(self.bezier(span, lo, hi)[..=p].to_vec());
            }
        }
        out
    }

    /// Bézier control points of the polynomial piece of evaluation span `span` restricted to
    /// `[a, b]`, by blossoming: point `i` is the blossom at `a` (`degree − i` times) and `b`
    /// (`i` times). Degrees above the stack tier are not decomposed (empty result).
    pub(crate) fn bezier(&self, span: usize, a: f64, b: f64) -> Vec<Homogeneous> {
        let p = self.degree;
        let knots = &self.ev_knots;
        let cps = &self.ev_hw;
        let mut out = vec![[0.0; 4]; p + 1];
        let mut d = vec![[0.0; 4]; p + 1];
        for (i, o) in out.iter_mut().enumerate() {
            d.copy_from_slice(&cps[span - p..=span]);
            for r in 1..=p {
                let x = if r <= p - i { a } else { b };
                for j in (r..=p).rev() {
                    let lo = knots[span - p + j];
                    let hi = knots[span + 1 + j - r];
                    let width = hi - lo;
                    let ca = (x - lo) / width;
                    let cb = (hi - x) / width;
                    d[j] = blend_pair(ca, cb, d[j], d[j - 1]);
                }
            }
            *o = d[p];
        }
        let _ = MAX_ORDER;
        out
    }

    // ----- editing -----

    /// API `reverse`: flips the parameter direction in place.
    ///
    /// A non-periodic curve keeps its knot span: knot `i` becomes
    /// `(k₀ + k_last) − k_(last − i)`, and the control points and weights are reversed. A
    /// periodic curve is opened (see [`Spline::opened_periodic`]), reversed that way and
    /// closed again into the compact layout, after which the seam copy of the first knot is
    /// removed when the curve is continuous there: its knots become `k′₀` repeated `d` times
    /// followed by `k′₁ … k′_L` (with `k′ⱼ = t₀ + t_L − t_(L − j)`).
    pub fn reverse(&mut self) {
        if !self.periodic {
            let s = reversed_spline(&self.to_spline());
            let mut next = Self::from_stored(self.degree, s.knots, s.cps, self.rational, false);
            next.kernel_periodic = self.kernel_periodic;
            self.replace_keeping_mode(next);
            return;
        }
        let p = self.degree;
        let open = self.to_spline().opened_periodic(self.rational);
        let closed = reversed_spline(&open).closed_periodic();
        let closed = Self::from_stored(p, closed.knots, closed.cps, self.rational, true);
        let u = closed.knots[0];
        let next = closed.junction_removed(u);
        self.replace_keeping_mode(next);
    }

    // ----- kernel operations (no API counterpart) -----

    /// The same curve, clamped and not periodic. A periodic curve is opened (see
    /// [`Spline::opened_periodic`]); a non-periodic curve is already stored clamped and is
    /// returned unchanged.
    #[must_use]
    pub fn to_clamped(&self) -> Self {
        if !self.periodic {
            return self.clone();
        }
        let s = self.to_spline().opened_periodic(self.rational);
        Self::from_stored(self.degree, s.knots, s.cps, self.rational, false)
    }

    /// Inserts the knot `t` up to `times` times (fewer when its multiplicity would exceed
    /// the degree) without changing the geometry, and returns the number of insertions
    /// made. A periodic curve is clamped first (see [`to_clamped`](Self::to_clamped)).
    ///
    /// # Errors
    /// `invalid argument parameter` for a non-finite `t` or one outside the range.
    pub fn insert_knot(&mut self, t: f64, times: usize) -> Result<usize, NurbsError> {
        let r = self.parameter_range();
        if !t.is_finite() || t < r.start || t > r.end {
            return invalid("parameter");
        }
        let mut s = self.to_clamped().to_spline();
        let made = s.insert_knot(t, times);
        *self = Self::from_stored(self.degree, s.knots, s.cps, self.rational, false);
        Ok(made)
    }

    /// Splits the curve at `t` (strictly inside the range) into the pieces before and after
    /// it, each clamped and keeping the original parameters (see [`Spline::sub_spline`]).
    /// A periodic curve is clamped first; neither piece is periodic.
    ///
    /// # Errors
    /// `invalid argument parameter` for a non-finite `t` or one not strictly inside the
    /// range.
    pub fn split_at(&self, t: f64) -> Result<(Self, Self), NurbsError> {
        let r = self.parameter_range();
        if !t.is_finite() || t <= r.start || t >= r.end {
            return invalid("parameter");
        }
        let s = self.to_clamped().to_spline();
        let piece = |a: f64, b: f64| {
            let p = s.sub_spline(a, b);
            Self::from_stored(p.degree, p.knots, p.cps, self.rational, false)
        };
        Ok((piece(r.start, t), piece(t, r.end)))
    }

    /// Raises the degree by `by` without changing the geometry. A periodic curve is clamped
    /// first (see [`to_clamped`](Self::to_clamped)).
    pub fn elevate_degree(&mut self, by: usize) {
        if by == 0 {
            return;
        }
        let s = self.to_clamped().to_spline().elevate_degree(by);
        *self = Self::from_stored(s.degree, s.knots, s.cps, self.rational, false);
    }

    /// Removes one copy of the knot `u` where the curve is continuous there.
    ///
    /// Nothing happens unless a knot lies within [`KNOT_TOLERANCE`] of `u`. The knot `i` is
    /// the span of `u + KNOT_TOLERANCE` (see [`Spline::search_span`]) and `g` its
    /// multiplicity. Copies beyond `degree + 1` are removed first, each with control point
    /// `i − degree − 1`, nothing being recomputed. A knot of multiplicity `degree + 1` then
    /// loses one copy, with control point `i − degree` (counted from the end for a periodic
    /// curve when negative), when the points one rounding step before and after `u` (a
    /// periodic curve wraps `u` into its range first) are within [`POINT_TOLERANCE`]. No
    /// other control point is recomputed. A periodic curve's first control point is then
    /// copied over its last one.
    fn junction_removed(&self, u: f64) -> Self {
        let p = self.degree;
        if !self.knots.iter().any(|&k| (k - u).abs() < KNOT_TOLERANCE) {
            return self.clone();
        }
        let mut s = self.to_spline();
        let (lo, hi) = s.search_bounds(self.periodic);
        let mut i = s.search_span(u + KNOT_TOLERANCE, lo, hi);
        let g = s.multiplicity_at(i);
        if g > p + 1 {
            for _ in 0..g - p - 1 {
                if i < p + 1 || i - p > s.cps.len() {
                    break;
                }
                s.knots.remove(i);
                s.cps.remove(i - p - 1);
                i -= 1;
            }
        }
        let cur = Self::from_stored(
            p,
            s.knots.clone(),
            s.cps.clone(),
            self.rational,
            self.periodic,
        );
        if g < p + 1 {
            return cur;
        }
        let u = cur.wrap(u);
        let left = cur.eval_at(step_off(u, -1.0), 0)[0];
        let right = cur.eval_at(step_off(u, 1.0), 0)[0];
        let d2: f64 = (0..3)
            .map(|k| (left[k] - right[k]) * (left[k] - right[k]))
            .sum();
        if !(d2 <= POINT_TOLERANCE * POINT_TOLERANCE) {
            return cur;
        }
        let count = s.cps.len();
        let point = if i >= p {
            i - p
        } else if self.periodic && count > 0 {
            (i + count - 1).saturating_sub(p)
        } else {
            return cur;
        };
        if i >= s.knots.len() || point >= count {
            return cur;
        }
        s.knots.remove(i);
        s.cps.remove(point);
        if self.periodic && !s.cps.is_empty() {
            let first = s.cps[0];
            if let Some(last) = s.cps.last_mut() {
                *last = first;
            }
        }
        Self::from_stored(p, s.knots, s.cps, self.rational, self.periodic)
    }

    /// API `transformBy`: maps every control point by `m` (with the projective division
    /// by the last row) and keeps the weights.
    pub fn transform_by(&mut self, m: &P::Matrix) {
        let rational = self.rational;
        let hw: Vec<Homogeneous> = self
            .hw
            .iter()
            .map(|&h| {
                let w = h[3];
                let c = dehomogenize(h, rational);
                let t = P::transform_projective(c, m);
                if rational {
                    [t[0] * w, t[1] * w, t[2] * w, w]
                } else {
                    [t[0], t[1], t[2], 1.0]
                }
            })
            .collect();
        let next = Self::from_stored(self.degree, self.knots.clone(), hw, rational, self.periodic);
        self.replace_keeping_mode(next);
    }

    /// API `extract`: the part of the curve from `start_param` to `end_param`.
    ///
    /// The parameters are checked against the parameter range with no tolerance; their order
    /// is not checked. The curve is then trimmed (see [`trimmed`](Self::trimmed)).
    ///
    /// # Errors
    /// `invalid argument startParam` when `start_param` is before the range, `endParam` when
    /// `end_param` is after it (or NaN).
    pub fn extract(&self, start_param: f64, end_param: f64) -> Result<Self, NurbsError> {
        let r = self.parameter_range();
        if start_param < r.start {
            return invalid("startParam");
        }
        if !(end_param <= r.end) {
            return invalid("endParam");
        }
        Ok(self.trimmed(start_param, end_param))
    }

    /// The curve trimmed to `[a, b]`, the parameters used exactly as given.
    ///
    /// The bounds are `[knots[d], knots[K − d − 1]]` (`[t₀, t_L]` for a periodic curve). A
    /// side within [`KNOT_TOLERANCE`] of its bound, or beyond it (then moved onto it), is at
    /// its end. When both sides are, only the reported parameter range becomes `[a, b]`.
    /// Otherwise a periodic curve with a side at its end is first opened into its clamped
    /// form (see [`Spline::opened_periodic`]). An interior start side gets the knot `a`
    /// inserted up to multiplicity `d + 1` and everything before it cut away; then an
    /// interior end side gets `b` inserted and everything after it cut away (see
    /// [`Spline::insert`] and [`Spline::cut`]). A side where no knot had to be inserted is
    /// not cut. The result keeps the original parameter values, and a periodic curve with
    /// both sides interior keeps its periodic flag on the trimmed layout.
    pub(crate) fn trimmed(&self, a: f64, b: f64) -> Self {
        let p = self.degree;
        let k = &self.knots;
        let kc = k.len();
        if kc == 0 {
            return self.clone();
        }
        let (lo, hi) = if self.periodic {
            (k[0], k[kc - 1])
        } else {
            (k[p.min(kc - 1)], k[kc.saturating_sub(p + 1)])
        };
        let (mut a, mut b) = (a, b);
        let a_at = (lo - a).abs() < KNOT_TOLERANCE;
        let a_before = a - lo < 0.0;
        if a_before {
            a = lo;
        }
        let b_at = (hi - b).abs() < KNOT_TOLERANCE;
        let b_after = hi - b < 0.0;
        if b_after {
            b = hi;
        }
        let start_end = a_before || a_at;
        let end_end = b_after || b_at;
        if start_end && end_end {
            let mut out = self.clone();
            out.range = Some(Interval::new(a, b));
            return out;
        }
        let mut periodic = self.periodic;
        let mut s = self.to_spline();
        if periodic && (start_end || end_end) {
            s = s.opened_periodic(self.rational);
            periodic = false;
        }
        if !start_end {
            let before = s.knots.len();
            s.insert(a, p + 1, periodic, self.rational);
            if s.knots.len() > before {
                s.cut(a, true, periodic);
            }
        }
        if !end_end {
            let before = s.knots.len();
            s.insert(b, p + 1, periodic, self.rational);
            if s.knots.len() > before {
                s.cut(b, false, periodic);
            }
        }
        Self::from_stored(p, s.knots, s.cps, self.rational, periodic)
    }

    /// API `merge`: a new curve made of this curve followed by `other`, its start
    /// attached to this curve's end even when the two are apart (callers check the gap).
    ///
    /// A curve whose reported range ends (for `other`: starts) inside its knot range is first
    /// trimmed there. When only one curve is rational the other gets uniform weights equal to
    /// the rational curve's weight at the junction. The lower degree is then raised to the
    /// higher one. `other`'s knots are shifted so its first knot equals this curve's last knot and its
    /// leading `degree + 1` knots are dropped; all control points are kept, giving a junction
    /// knot of multiplicity `degree + 1`. One copy of it and `other`'s first control point
    /// are then removed when the curve is continuous there within [`POINT_TOLERANCE`], with
    /// no other control point recomputed. The result keeps this curve's periodic
    /// flag.
    #[must_use]
    pub fn merge(&self, other: &Self) -> Self {
        let (ra, ka) = (self.parameter_range(), self.knot_range());
        let first = if ra.end == ka.end {
            self.clone()
        } else {
            self.trimmed(ka.start, ra.end)
        };
        let (rb, kb) = (other.parameter_range(), other.knot_range());
        let second = if rb.start == kb.start {
            other.clone()
        } else {
            other.trimmed(rb.start, kb.end)
        };
        let mut a = first.to_spline();
        let mut b = second.to_spline();
        let (ra, rb) = (self.rational, other.rational);
        if ra && !rb {
            let w = a.cps.last().map_or(1.0, |h| h[3]);
            b = b.reweighted(w);
        } else if rb && !ra {
            let w = b.cps.first().map_or(1.0, |h| h[3]);
            a = a.reweighted(w);
        }
        if a.degree < b.degree {
            a = a.elevate_degree(b.degree - a.degree);
        } else if b.degree < a.degree {
            b = b.elevate_degree(a.degree - b.degree);
        }
        let p = a.degree;
        let junction = *a.knots.last().expect("knots");
        let shift = junction - b.knots[0];
        let mut knots = a.knots;
        knots.extend(b.knots.iter().skip(p + 1).map(|&k| shift + k));
        let mut cps = a.cps;
        cps.extend_from_slice(&b.cps);
        let rational = ra || rb;
        let joined = Self::from_stored(p, knots, cps, rational, self.periodic);
        joined.junction_removed(junction)
    }

    /// The bounding box of the stored control points (Cartesian), as `(min, max)`
    /// coordinate triples (`z = 0` in 2D).
    #[must_use]
    pub fn control_box(&self) -> ([f64; 3], [f64; 3]) {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for &h in &self.hw {
            let c = dehomogenize(h, self.rational);
            for i in 0..3 {
                lo[i] = lo[i].min(c[i]);
                hi[i] = hi[i].max(c[i]);
            }
        }
        (lo, hi)
    }

    /// The points at the start and the end of the parameter range. Each is queried like a
    /// point on the curve, whose parameter test evaluates the start and then the end point:
    /// the start point is the first of those four evaluations, the end point the last.
    #[must_use]
    pub fn end_points(&self) -> (P, P) {
        let r = self.parameter_range();
        let start = self.eval_at(r.start, 0)[0];
        let _ = self.eval_at(r.end, 0);
        let _ = self.eval_at(r.start, 0);
        let end = self.eval_at(r.end, 0)[0];
        (P::from_xyz(start), P::from_xyz(end))
    }
}

/// The reversed spline: knot `i` becomes `(k₀ + k_last) − k_(last − i)` and the control
/// points are reversed.
fn reversed_spline(s: &Spline) -> Spline {
    let m = s.knots.len();
    let sum = s.knots[0] + s.knots[m - 1];
    Spline {
        degree: s.degree,
        knots: (0..m).map(|i| sum - s.knots[m - 1 - i]).collect(),
        cps: s.cps.iter().rev().copied().collect(),
    }
}

/// `u` moved by the smallest offset `e = 1e-20 · 2^k` that changes it, in the direction of
/// `sign`.
fn step_off(u: f64, sign: f64) -> f64 {
    let mut e = 1e-20;
    while u + sign * e == u && e.is_finite() {
        e *= 2.0;
    }
    u + sign * e
}
