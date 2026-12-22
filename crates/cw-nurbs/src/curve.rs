//! NURBS curves in 2D and 3D: construction, validation, data access and editing.

use cw_math::{Interval, Point2, Point3};

use crate::basis::{MAX_ORDER, find_span, knot_multiplicity, knot_vector_is_valid};
use crate::error::{NurbsError, invalid};
use crate::point::{
    ControlPoint, Homogeneous, blend_pair, cache_is_exact, dehomogenize, homogeneous_points,
};
use crate::policy::{
    EXTRACT_REVERSED_RANGE_FAILS, MAX_DEGREE, MIN_DEGREE, PERIODIC_REQUIRES_WRAPPED_POINTS,
    RATIONAL_MEANS_HAS_WEIGHTS, SET_IGNORES_WEIGHTS_WHEN_NON_RATIONAL, closure_tolerance,
    merge_removal_tolerance, reversed_knot, weights_are_valid,
};
use crate::spline::{Spline, periodic_parts};

/// A NURBS curve with control points of type `P` ([`Point2`] or [`Point3`]).
///
/// Matches Fusion's `NurbsCurve2D` / `NurbsCurve3D`:
///
/// - `N` control points, a degree `d` (1 to [`MAX_DEGREE`]) and exactly `N + d + 1`
///   non-decreasing knots; optionally one positive weight per control point (rational).
/// - The parameter range is `[knots[d], knots[N]]` (the knot range of a clamped curve).
/// - A periodic curve uses the wrapped encoding: its last `d` control points repeat its first
///   `d`, its knot spacing repeats with the period `knots[N] − knots[d]`, and parameters
///   outside the range wrap into it.
///
/// The control points, knots and weights are kept exactly as given, so the getters return the
/// input values bit for bit. A homogeneous copy of the control points is cached for
/// evaluation.
#[derive(Clone, Debug, PartialEq)]
pub struct NurbsCurve<P: ControlPoint> {
    degree: usize,
    points: Vec<P>,
    weights: Option<Vec<f64>>,
    knots: Vec<f64>,
    periodic: bool,
    hw: Vec<Homogeneous>,
}

/// A 2D NURBS curve (Fusion's `NurbsCurve2D`).
pub type NurbsCurve2 = NurbsCurve<Point2>;
/// A 3D NURBS curve (Fusion's `NurbsCurve3D`).
pub type NurbsCurve3 = NurbsCurve<Point3>;

/// The full definition of a curve, as Fusion's `getData` returns it.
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

/// Validates a curve definition in Fusion's argument order: control points, degree, knots,
/// weights.
fn validate<P: ControlPoint>(
    points: &[P],
    degree: usize,
    knots: &[f64],
    weights: Option<&[f64]>,
    periodic: bool,
) -> Result<(), NurbsError> {
    if points.len() < 2 || points.iter().any(|p| !p.is_finite()) {
        return invalid("controlPoints");
    }
    if !(MIN_DEGREE..=MAX_DEGREE).contains(&degree) || degree >= points.len() {
        return invalid("degree");
    }
    if !knot_vector_is_valid(knots, degree, points.len()) {
        return invalid("knots");
    }
    if let Some(w) = weights
        && (w.len() != points.len() || !weights_are_valid(w))
    {
        return invalid("weights");
    }
    if periodic && PERIODIC_REQUIRES_WRAPPED_POINTS {
        let s = Spline {
            degree,
            knots: knots.to_vec(),
            cps: homogeneous_points(points, weights),
        };
        if !s.is_wrapped_periodic(closure_tolerance()) {
            return invalid("controlPoints");
        }
    }
    Ok(())
}

/// Relative slack an edit parameter may lie beyond the ends of its range.
pub(crate) const EDIT_PARAMETER_RELATIVE_SLACK: f64 = 1e-10;

/// Slack allowed beyond the ends of a parameter range by the editing methods, scaled by
/// `max(1, |a|, |b|)`.
#[inline]
pub(crate) fn range_slack(a: f64, b: f64) -> f64 {
    EDIT_PARAMETER_RELATIVE_SLACK * 1f64.max(a.abs()).max(b.abs())
}

/// `t` wrapped into `[a, a + period)`.
///
/// The offset is taken modulo the period on both sides before the difference, so `t - a`
/// cannot overflow to infinity (and turn the wrap into `NaN`) for parameters far outside a
/// range whose ends are large: each side is reduced into `[0, period)` first, where the
/// difference and the final addition stay in the finite range.
#[inline]
pub(crate) fn wrap(t: f64, a: f64, period: f64) -> f64 {
    let w = a + ((t.rem_euclid(period) - a.rem_euclid(period)).rem_euclid(period));
    if w >= a + period { a } else { w }
}

impl<P: ControlPoint> NurbsCurve<P> {
    // ----- construction -----

    /// Fusion's `createNonRational`.
    ///
    /// # Errors
    /// `invalid argument controlPoints` (fewer than 2, or a non-finite coordinate),
    /// `degree` (outside 1 to [`MAX_DEGREE`], or not below the control-point count), `knots`
    /// (see [`knot_vector_is_valid`]).
    pub fn create_non_rational(
        control_points: &[P],
        degree: usize,
        knots: &[f64],
        is_periodic: bool,
    ) -> Result<Self, NurbsError> {
        validate(control_points, degree, knots, None, is_periodic)?;
        Ok(Self::from_parts(
            degree,
            control_points.to_vec(),
            None,
            knots.to_vec(),
            is_periodic,
        ))
    }

    /// Fusion's `createRational`: as [`create_non_rational`](Self::create_non_rational) plus
    /// one weight per control point.
    ///
    /// # Errors
    /// As `create_non_rational`, and `invalid argument weights` (wrong count, or a weight that
    /// is not finite and strictly positive). `controlPoints` is also refused when no common
    /// scale of the weights keeps every `weight · coordinate` product finite and nonzero (see
    /// [`cache_is_exact`]).
    pub fn create_rational(
        control_points: &[P],
        degree: usize,
        knots: &[f64],
        weights: &[f64],
        is_periodic: bool,
    ) -> Result<Self, NurbsError> {
        validate(control_points, degree, knots, Some(weights), is_periodic)?;
        let s = Self::from_parts(
            degree,
            control_points.to_vec(),
            Some(weights.to_vec()),
            knots.to_vec(),
            is_periodic,
        );
        if !cache_is_exact(control_points, &s.hw) {
            return invalid("controlPoints");
        }
        Ok(s)
    }

    /// Builds from already validated parts.
    pub(crate) fn from_parts(
        degree: usize,
        points: Vec<P>,
        weights: Option<Vec<f64>>,
        knots: Vec<f64>,
        periodic: bool,
    ) -> Self {
        let hw = homogeneous_points(&points, weights.as_deref());
        Self {
            degree,
            points,
            weights,
            knots,
            periodic,
            hw,
        }
    }

    /// Builds from a homogeneous spline.
    pub(crate) fn from_spline(s: Spline, rational: bool, periodic: bool) -> Self {
        let points = s
            .cps
            .iter()
            .map(|&h| P::from_xyz(dehomogenize(h, rational)))
            .collect();
        let weights = rational.then(|| s.cps.iter().map(|h| h[3]).collect());
        let hw = if rational {
            s.cps
        } else {
            s.cps.iter().map(|h| [h[0], h[1], h[2], 1.0]).collect()
        };
        Self {
            degree: s.degree,
            points,
            weights,
            knots: s.knots,
            periodic,
            hw,
        }
    }

    /// The homogeneous spline of this curve (a periodic curve's wrapped data, read as a
    /// non-periodic spline over the same range, which is the same geometry).
    pub(crate) fn to_spline(&self) -> Spline {
        Spline {
            degree: self.degree,
            knots: self.knots.clone(),
            cps: self.hw.clone(),
        }
    }

    // ----- data access -----

    /// Fusion's `getData`. `weights` is empty for a non-rational curve.
    #[must_use]
    pub fn get_data(&self) -> NurbsCurveData<P> {
        NurbsCurveData {
            control_points: self.points.clone(),
            degree: self.degree,
            knots: self.knots.clone(),
            is_rational: self.is_rational(),
            weights: self.weights.clone().unwrap_or_default(),
            is_periodic: self.periodic,
        }
    }

    /// Fusion's `set`: replaces the whole definition. On failure the curve is unchanged.
    ///
    /// With `is_rational == false` the `weights` argument is ignored (see
    /// [`SET_IGNORES_WEIGHTS_WHEN_NON_RATIONAL`]).
    ///
    /// # Errors
    /// As [`create_rational`](Self::create_rational).
    pub fn set(
        &mut self,
        control_points: &[P],
        degree: usize,
        knots: &[f64],
        is_rational: bool,
        weights: &[f64],
        is_periodic: bool,
    ) -> Result<(), NurbsError> {
        let w = if is_rational {
            Some(weights)
        } else if SET_IGNORES_WEIGHTS_WHEN_NON_RATIONAL || weights.is_empty() {
            None
        } else {
            return invalid("weights");
        };
        validate(control_points, degree, knots, w, is_periodic)?;
        let s = Self::from_parts(
            degree,
            control_points.to_vec(),
            w.map(<[f64]>::to_vec),
            knots.to_vec(),
            is_periodic,
        );
        if w.is_some() && !cache_is_exact(control_points, &s.hw) {
            return invalid("controlPoints");
        }
        *self = s;
        Ok(())
    }

    /// Number of control points.
    #[inline]
    #[must_use]
    pub fn control_point_count(&self) -> usize {
        self.points.len()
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

    /// True when the curve is rational: it has weights (see [`RATIONAL_MEANS_HAS_WEIGHTS`];
    /// with that choice off, only weights that are not all equal make it rational).
    #[inline]
    #[must_use]
    pub fn is_rational(&self) -> bool {
        match &self.weights {
            None => false,
            Some(_) if RATIONAL_MEANS_HAS_WEIGHTS => true,
            Some(w) => w.iter().any(|&x| x != w[0]),
        }
    }

    /// True for a periodic curve.
    #[inline]
    #[must_use]
    pub fn is_periodic(&self) -> bool {
        self.periodic
    }

    /// True when the curve is periodic or its end points coincide within
    /// [`closure_tolerance`].
    #[must_use]
    pub fn is_closed(&self) -> bool {
        if self.periodic {
            return true;
        }
        let r = self.parameter_range();
        let a = self.eval_mapped(r.start, 0)[0];
        let b = self.eval_mapped(r.end, 0)[0];
        let d2: f64 = (0..3).map(|i| (a[i] - b[i]) * (a[i] - b[i])).sum();
        let tol = closure_tolerance();
        d2 <= tol * tol
    }

    /// Control points.
    #[inline]
    #[must_use]
    pub fn control_points(&self) -> &[P] {
        &self.points
    }

    /// Knot vector.
    #[inline]
    #[must_use]
    pub fn knots(&self) -> &[f64] {
        &self.knots
    }

    /// Weights, `None` for a non-rational curve.
    #[inline]
    #[must_use]
    pub fn weights(&self) -> Option<&[f64]> {
        self.weights.as_deref()
    }

    /// Homogeneous control points `(w·x, w·y, w·z, w)` (`z = 0` in 2D) used for evaluation.
    /// The weights are the given ones, except that extreme weights are rescaled by an exact
    /// power of two (see [`weight_scale`](crate::policy::weight_scale)).
    #[inline]
    #[must_use]
    pub fn homogeneous_points(&self) -> &[Homogeneous] {
        &self.hw
    }

    /// Parameter range `[knots[degree], knots[N]]`.
    #[inline]
    #[must_use]
    pub fn parameter_range(&self) -> Interval {
        Interval::new(self.knots[self.degree], self.knots[self.points.len()])
    }

    /// Period of a periodic curve (`knots[N] − knots[degree]`), `None` otherwise.
    #[inline]
    #[must_use]
    pub fn period(&self) -> Option<f64> {
        self.periodic.then(|| self.parameter_range().length())
    }

    /// Multiplicity of the knot value `t` (exact comparison).
    #[inline]
    #[must_use]
    pub fn knot_multiplicity(&self, t: f64) -> usize {
        knot_multiplicity(&self.knots, t)
    }

    // ----- evaluation -----

    /// Maps a parameter into the range: wraps a periodic curve, clamps the slack beyond the
    /// ends of a non-periodic one. The curve counterpart of the surface's
    /// [`map_uv`](crate::NurbsSurface::map_uv): [`span_of`](Self::span_of) maps internally,
    /// but [`eval_span`](Self::eval_span) does not, so a parameter that may lie outside the
    /// range is evaluated through its mapped value:
    ///
    /// ```text
    /// let m = c.map_parameter(t);
    /// let d = c.eval_span(c.span_of(t), m, order)?;
    /// ```
    ///
    /// Mapping is pure (wrap or clamp, no finiteness check; a non-finite parameter maps to a
    /// range value on a non-periodic curve and to itself on a periodic one) — the editing
    /// methods validate parameters before mapping them.
    #[inline]
    pub fn map_parameter(&self, t: f64) -> f64 {
        let r = self.parameter_range();
        if self.periodic {
            wrap(t, r.start, r.end - r.start)
        } else {
            r.clamp(t)
        }
    }

    /// The parameter the evaluator computes at: wrapped into the range on a periodic curve
    /// (the curve repeats), unchanged otherwise (an open curve extrapolates its end pieces).
    #[inline]
    #[must_use]
    pub fn evaluation_parameter(&self, t: f64) -> f64 {
        if self.periodic {
            let r = self.parameter_range();
            wrap(t, r.start, r.end - r.start)
        } else {
            t
        }
    }

    /// The knot span containing `t`: the parameter is mapped into the range first (wrapped
    /// for a periodic curve, clamped otherwise). Pass the mapped parameter
    /// ([`map_parameter`](Self::map_parameter)), not `t`, to [`eval_span`](Self::eval_span)
    /// when `t` can lie outside the range.
    #[inline]
    #[must_use]
    pub fn span_of(&self, t: f64) -> usize {
        find_span(
            self.degree,
            &self.knots,
            self.points.len(),
            self.map_parameter(t),
        )
    }

    /// Cartesian derivatives `[C, C', C'', C''']` (up to `order`) at a parameter already
    /// inside the range.
    #[inline]
    pub fn eval_mapped(&self, t: f64, order: usize) -> [[f64; 3]; 4] {
        let span = find_span(self.degree, &self.knots, self.points.len(), t);
        self.eval_span_unchecked(span, t, order)
    }

    /// As [`eval_mapped`](Self::eval_mapped) with a known span (see [`span_of`](Self::span_of)).
    /// At a knot of multiplicity above zero the derivatives are the one-sided ones of the span.
    ///
    /// # Errors
    /// `invalid argument span` when `span` is outside the active range
    /// `[degree, points.len() - 1]` or covers a zero-width knot interval (no polynomial
    /// piece, so the evaluation would be 0/0), and `invalid argument parameter` when `t` is
    /// outside the closed interval `[knots[span], knots[span + 1]]`. Both sides of a knot
    /// stay evaluable at the knot itself, from their own span.
    #[inline]
    pub fn eval_span(
        &self,
        span: usize,
        t: f64,
        order: usize,
    ) -> Result<[[f64; 3]; 4], NurbsError> {
        if span < self.degree
            || span >= self.points.len()
            || self.knots[span] >= self.knots[span + 1]
        {
            return invalid("span");
        }
        let (lo, hi) = (self.knots[span], self.knots[span + 1]);
        if !(t >= lo && t <= hi) {
            return invalid("parameter");
        }
        Ok(self.eval_span_unchecked(span, t, order))
    }

    /// Unchecked explicit-span kernel. Internal callers derive the span with
    /// [`find_span`](crate::basis::find_span) (or [`find_span_hinted`]) from a parameter
    /// inside the range, which guarantees an active, non-degenerate span containing `t`.
    ///
    /// The homogeneous accumulation and quotient rule are homogeneous of degree one in the
    /// cache, and a power-of-two scale rounds exactly, so a cache rescued away from an
    /// underflow — whose Cartesian quotient is finite while its homogeneous accumulation
    /// overflows — is re-evaluated on a scaled copy until the result is finite (see
    /// [`with_eval_headroom`](crate::point::with_eval_headroom)).
    #[inline]
    pub(crate) fn eval_span_unchecked(&self, span: usize, t: f64, order: usize) -> [[f64; 3]; 4] {
        let rational = self.weights.is_some();
        crate::point::with_eval_headroom(
            rational,
            &self.hw,
            |cache| {
                let h = crate::eval::curve_hders(self.degree, &self.knots, cache, span, t, order);
                crate::eval::rational_curve_ders(&h, order, rational)
            },
            |c| c.iter().flatten().all(|x| x.is_finite()),
            |out, s| {
                for row in out.iter_mut() {
                    for c in row.iter_mut() {
                        *c *= s;
                    }
                }
            },
        )
    }

    // ----- Bézier decomposition -----

    /// The Bézier decomposition: one homogeneous Bézier control polygon (degree + 1 points)
    /// per nonempty knot span of the active domain `[knots[degree], knots[N]]`, in knot
    /// order, keeping the curve's degree and knot vector. Spans inside a repeated knot carry
    /// no polynomial piece and are skipped; consecutive polygons meet at knots of multiplicity
    /// at most `degree`, while across a jump knot (multiplicity `degree + 1`) they end and
    /// start at the curve's different one-sided limits. For a rational curve the polygons are
    /// homogeneous (`w·x, w·y, w·z, w`); their projections are the Cartesian Bézier control
    /// points.
    #[must_use]
    pub fn bezier_segments(&self) -> Vec<Vec<Homogeneous>> {
        let p = self.degree;
        let mut out = Vec::new();
        for span in p..self.points.len() {
            let (lo, hi) = (self.knots[span], self.knots[span + 1]);
            if lo < hi {
                out.push(self.bezier(span, lo, hi)[..=p].to_vec());
            }
        }
        out
    }

    /// Bézier control points of the polynomial piece of `span` restricted to `[a, b]` (both
    /// inside the span), by blossoming: point `i` is the blossom at `a` (`degree − i` times)
    /// and `b` (`i` times).
    pub(crate) fn bezier(&self, span: usize, a: f64, b: f64) -> [Homogeneous; MAX_ORDER] {
        let p = self.degree;
        let knots = &self.knots;
        let cps = &self.hw;
        let mut out = [[0.0; 4]; MAX_ORDER];
        let mut d = [[0.0; 4]; MAX_ORDER];
        for (i, o) in out.iter_mut().enumerate().take(p + 1) {
            d[..=p].copy_from_slice(&cps[span - p..=span]);
            for r in 1..=p {
                let x = if r <= p - i { a } else { b };
                for j in (r..=p).rev() {
                    let lo = knots[span - p + j];
                    let hi = knots[span + 1 + j - r];
                    // Both coefficients come from the knot distances directly: when a control
                    // coordinate lies far outside the span, `(x - lo) / (hi - lo)` can round to
                    // 1 and `1 - alpha` would then be exactly 0, erasing that control point's
                    // contribution (review finding 1).
                    let width = hi - lo;
                    let ca = (x - lo) / width;
                    let cb = (hi - x) / width;
                    d[j] = blend_pair(ca, cb, d[j], d[j - 1]);
                }
            }
            *o = d[p];
        }
        out
    }

    // ----- editing -----

    /// Fusion's `reverse`: flips the parameter direction in place, keeping the shape and the
    /// parameter range (each knot `k` becomes [`reversed_knot`]`(start, end, k)`).
    ///
    /// Errors with `invalid argument knots` when the mirrored knot vector is not a valid knot
    /// vector — mirroring can carry an exterior knot out of the finite range, or round
    /// distinct knots onto one another past the multiplicity limit, which would silently drop
    /// a span — or when mirroring collapses a nonzero-width active span to zero width
    /// (distinct knots rounding onto one another inside the range), which would silently
    /// drop the polynomial piece that span carried — and leaves the curve unchanged.
    pub fn reverse(&mut self) -> Result<(), NurbsError> {
        let r = self.parameter_range();
        let knots: Vec<f64> = self
            .knots
            .iter()
            .rev()
            .map(|&k| reversed_knot(r.start, r.end, k))
            .collect();
        if !knot_vector_is_valid(&knots, self.degree, self.points.len()) {
            return invalid("knots");
        }
        // Mirroring maps old span `s` onto mirrored span `m - 2 - s` (with
        // `m = knots.len()`): reject when a nonzero-width active span has zero width
        // after mirroring, which the validity check alone cannot see.
        let m = knots.len();
        if (self.degree..self.points.len())
            .any(|s| self.knots[s] < self.knots[s + 1] && knots[m - 1 - s] <= knots[m - 2 - s])
        {
            return invalid("knots");
        }
        self.knots = knots;
        self.points.reverse();
        if let Some(w) = &mut self.weights {
            w.reverse();
        }
        self.hw.reverse();
        Ok(())
    }

    /// Fusion's `transformBy`: transforms the curve by `m` in place.
    ///
    /// An affine matrix (bottom row `0 … 0 1`) maps the control points and keeps the weights.
    /// Any other matrix is applied to the homogeneous control points, which is exact for
    /// projective maps; the curve then becomes rational.
    ///
    /// # Errors
    /// `invalid argument matrix` when the result is not a valid curve (a non-finite point, or
    /// a projective map that sends a control point to or beyond infinity, giving a weight
    /// that is not positive). The curve is then unchanged.
    pub fn transform_by(&mut self, m: &P::Matrix) -> Result<(), NurbsError> {
        if P::matrix_is_affine(m) {
            let points: Vec<P> = self.points.iter().map(|p| p.transformed_by(m)).collect();
            if !points.iter().all(|p| p.is_finite()) {
                return invalid("matrix");
            }
            self.hw = homogeneous_points(&points, self.weights.as_deref());
            self.points = points;
            return Ok(());
        }
        let hw: Vec<Homogeneous> = self
            .hw
            .iter()
            .map(|&h| P::transform_homogeneous(h, m))
            .collect();
        let s = Spline {
            degree: self.degree,
            knots: self.knots.clone(),
            cps: hw,
        };
        if !s.is_valid() || !weights_are_valid(&s.cps.iter().map(|h| h[3]).collect::<Vec<_>>()) {
            return invalid("matrix");
        }
        *self = Self::from_spline(s, true, self.periodic);
        Ok(())
    }

    /// Validates an edit parameter: finite and inside the range (with the evaluator slack),
    /// mapped into the range.
    fn edit_parameter(&self, t: f64, name: &'static str) -> Result<f64, NurbsError> {
        if !t.is_finite() {
            return invalid(name);
        }
        let r = self.parameter_range();
        if !self.periodic {
            let slack = range_slack(r.start, r.end);
            if t < r.start - slack || t > r.end + slack {
                return invalid(name);
            }
        }
        Ok(self.map_parameter(t))
    }

    /// Fusion's `extract`: a new clamped curve covering `[start_param, end_param]`, with the
    /// original parameter values (the result's knots start at `start_param`).
    ///
    /// On a periodic curve both parameters wrap into the range and an end at or before the
    /// start runs through the seam (equal parameters give one full period). The result is not
    /// periodic.
    ///
    /// # Errors
    /// `invalid argument startParam` / `endParam` for a non-finite parameter or one outside the
    /// range of a non-periodic curve, and `endParam` when it does not lie after `start_param`
    /// on a non-periodic curve (see [`EXTRACT_REVERSED_RANGE_FAILS`]).
    pub fn extract(&self, start_param: f64, end_param: f64) -> Result<Self, NurbsError> {
        let mut s = self.edit_parameter(start_param, "startParam")?;
        let mut e = self.edit_parameter(end_param, "endParam")?;
        let rational = self.weights.is_some();
        let sub = if self.periodic {
            periodic_parts(&[self.to_spline()], s, e, closure_tolerance())
                .pop()
                .expect("one line")
        } else {
            if e <= s {
                if EXTRACT_REVERSED_RANGE_FAILS || e == s {
                    return invalid("endParam");
                }
                std::mem::swap(&mut s, &mut e);
            }
            self.to_spline().sub_spline(s, e)
        };
        if !sub.is_valid() {
            // A range too narrow to be represented (knots closer than the smallest normal
            // number).
            return invalid("endParam");
        }
        Ok(Self::from_spline(sub, rational, false))
    }

    /// Splits the curve at `t` (strictly inside the range) into the pieces before and after
    /// it, each clamped and keeping the original parameters. A periodic curve is split over
    /// its principal range; neither piece is periodic.
    ///
    /// # Errors
    /// `invalid argument parameter` for a non-finite `t` or one not strictly inside the range.
    pub fn split_at(&self, t: f64) -> Result<(Self, Self), NurbsError> {
        if !t.is_finite() {
            return invalid("parameter");
        }
        let r = self.parameter_range();
        if t <= r.start || t >= r.end {
            return invalid("parameter");
        }
        let s = self.to_spline();
        let rational = self.weights.is_some();
        let (a, b) = (s.sub_spline(r.start, t), s.sub_spline(t, r.end));
        if !(a.is_valid() && b.is_valid()) {
            return invalid("parameter");
        }
        Ok((
            Self::from_spline(a, rational, false),
            Self::from_spline(b, rational, false),
        ))
    }

    /// The same curve with clamped ends (end knots of multiplicity `degree + 1`) and not
    /// periodic. A clamped non-periodic curve is returned unchanged.
    #[must_use]
    pub fn to_clamped(&self) -> Self {
        let s = self.to_spline();
        if s.is_clamped() && !self.periodic {
            return self.clone();
        }
        let r = self.parameter_range();
        Self::from_spline(s.sub_spline(r.start, r.end), self.weights.is_some(), false)
    }

    /// Fusion's `merge`: a new curve made of this curve followed by `other`, its start
    /// attached to this curve's end even when the two are apart (callers check the gap).
    ///
    /// A periodic input makes the merge a no-op (Fusion's `joinWith` returns `this`
    /// unchanged). Otherwise both curves are clamped and brought to the higher degree;
    /// `other`'s knots are shifted so its first knot equals this curve's last knot; all
    /// knots, control points (and weights, when either curve is rational) are appended,
    /// giving a junction knot of multiplicity `degree + 1`. The junction knot then loses
    /// at most one copy, and only when the curves meet there: the left and right limit
    /// positions at the junction (this curve's last and `other`'s first control point)
    /// are within [`merge_removal_tolerance`]. Ends that are apart are not moved: the
    /// result jumps at the junction and the junction knot keeps its full multiplicity.
    ///
    /// # Errors
    /// None for valid curves; the `Result` mirrors Fusion's `invalid argument nurbsCurve`.
    pub fn merge(&self, other: &Self) -> Result<Self, NurbsError> {
        if self.is_periodic() || other.is_periodic() {
            return Ok(self.clone());
        }
        let mut a = self.to_clamped().to_spline();
        let mut b = other.to_clamped().to_spline();
        if a.degree < b.degree {
            a = a.elevate_degree(b.degree - a.degree);
        } else if b.degree < a.degree {
            b = b.elevate_degree(a.degree - b.degree);
        }
        let p = a.degree;
        // Give the second curve's first control point the weight of the first curve's last
        // one (a common rescaling of its weights, which keeps its shape), so a junction whose
        // ends meet is recognised as removable even when the weights there differ.
        let ea = a.cps[a.cps.len() - 1];
        let sb = b.cps[0];
        let wa = ea[3];
        let wb = sb[3];
        if wa != wb {
            b = b.reweighted(wa / wb);
        }
        let junction = *a.knots.last().expect("knots");
        let shift = junction - b.knots[0];
        let mut knots = a.knots;
        knots.extend(b.knots[p + 1..].iter().map(|&k| k + shift));
        let mut cps = a.cps;
        cps.extend_from_slice(&b.cps);
        let mut s = Spline {
            degree: p,
            knots,
            cps,
        };
        if !s.is_valid() {
            // The shifted knots of `other` cannot be represented next to this curve's range
            // (distinct knots collapse), or the rescaled weights are out of range.
            return invalid("nurbsCurve");
        }
        // Fusion (`removeKnot` after the merge): the junction knot loses at most one copy,
        // and only when the limit positions at the junction meet — the first curve's last
        // and the second curve's first control point (degree elevation and the weight
        // rescaling above leave both in place), compared as Euclidean points. A gap keeps
        // the junction at full multiplicity: the result jumps there.
        let tol = merge_removal_tolerance();
        let ex = [ea[0] / ea[3], ea[1] / ea[3], ea[2] / ea[3]];
        let sx = [sb[0] / sb[3], sb[1] / sb[3], sb[2] / sb[3]];
        let d2 = (ex[0] - sx[0]) * (ex[0] - sx[0])
            + (ex[1] - sx[1]) * (ex[1] - sx[1])
            + (ex[2] - sx[2]) * (ex[2] - sx[2]);
        if d2 <= tol * tol {
            s.remove_knot(junction, 1, tol);
        }
        Ok(Self::from_spline(
            s,
            self.weights.is_some() || other.weights.is_some(),
            false,
        ))
    }

    /// Inserts the knot `t` up to `times` times (fewer when its multiplicity would exceed the
    /// degree). The geometry is unchanged. A periodic curve becomes a non-periodic (closed)
    /// curve with the same range. Returns the number of insertions made.
    ///
    /// # Errors
    /// `invalid argument parameter` for a non-finite `t` or one outside the range.
    pub fn insert_knot(&mut self, t: f64, times: usize) -> Result<usize, NurbsError> {
        let t = self.edit_parameter(t, "parameter")?;
        let mut s = self.to_spline();
        let n = s.insert_knot(t, times);
        if n > 0 && !s.is_valid() {
            return invalid("parameter");
        }
        if n > 0 {
            *self = Self::from_spline(s, self.weights.is_some(), false);
        }
        Ok(n)
    }

    /// Knot refinement: inserts each value of `new_knots` once (values whose multiplicity is
    /// already the degree are skipped). The geometry is unchanged; a periodic curve becomes
    /// non-periodic. Returns the number of knots inserted.
    ///
    /// # Errors
    /// `invalid argument knots` when a value is non-finite or outside the range (the curve is
    /// then unchanged).
    pub fn refine_knots(&mut self, new_knots: &[f64]) -> Result<usize, NurbsError> {
        let mut mapped = Vec::with_capacity(new_knots.len());
        for &k in new_knots {
            mapped.push(
                self.edit_parameter(k, "knots")
                    .map_err(|_| NurbsError::InvalidArgument("knots"))?,
            );
        }
        let mut s = self.to_spline();
        let mut count = 0;
        for k in mapped {
            count += s.insert_knot(k, 1);
        }
        if count > 0 && !s.is_valid() {
            return invalid("knots");
        }
        if count > 0 {
            *self = Self::from_spline(s, self.weights.is_some(), false);
        }
        Ok(count)
    }

    /// Removes the interior knot `t` up to `times` times while the curve moves by at most
    /// `tolerance` (cm). Returns the number of removals. A periodic curve becomes
    /// non-periodic when a knot is removed.
    pub fn remove_knot(&mut self, t: f64, times: usize, tolerance: f64) -> usize {
        let mut s = self.to_spline();
        let n = s.remove_knot(t, times, tolerance);
        if n > 0 {
            *self = Self::from_spline(s, self.weights.is_some(), false);
        }
        n
    }

    /// Raises the degree by `by` without changing the geometry. The curve is clamped first;
    /// a periodic curve becomes non-periodic.
    ///
    /// # Errors
    /// `invalid argument degree` when the new degree would exceed [`MAX_DEGREE`].
    pub fn elevate_degree(&mut self, by: usize) -> Result<(), NurbsError> {
        if by == 0 {
            return Ok(());
        }
        if by > MAX_DEGREE - self.degree {
            return invalid("degree");
        }
        let s = self.to_clamped().to_spline().elevate_degree(by);
        if !s.is_valid() {
            return invalid("degree");
        }
        *self = Self::from_spline(s, self.weights.is_some(), false);
        Ok(())
    }

    /// The bounding box of the control points (contains the curve, by the convex hull
    /// property), as `(min, max)` coordinate triples (`z = 0` in 2D).
    #[must_use]
    pub fn control_box(&self) -> ([f64; 3], [f64; 3]) {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for p in &self.points {
            let c = p.xyz();
            for i in 0..3 {
                lo[i] = lo[i].min(c[i]);
                hi[i] = hi[i].max(c[i]);
            }
        }
        (lo, hi)
    }

    /// The start and end points of the parameter range.
    #[must_use]
    pub fn end_points(&self) -> (P, P) {
        let r = self.parameter_range();
        (
            P::from_xyz(self.eval_mapped(r.start, 0)[0]),
            P::from_xyz(self.eval_mapped(r.end, 0)[0]),
        )
    }
}
