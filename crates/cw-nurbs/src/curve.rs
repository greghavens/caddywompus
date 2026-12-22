//! NURBS curves in 2D and 3D: construction, data access and editing.

use std::marker::PhantomData;

use cw_math::{Interval, Point2, Point3};

use crate::basis::{MAX_ORDER, curve_span_parameter, find_span};
use crate::error::{NurbsError, invalid};
use crate::point::{ControlPoint, Homogeneous, blend_pair, dehomogenize, homogeneous_points};
use crate::spline::Spline;

/// Point tolerance (cm): two points closer than this are the same point (closure, the
/// on-curve parameter test, joining two curves).
pub const POINT_TOLERANCE: f64 = 1e-10;

/// Knot tolerance: two knots closer than this are the same knot value.
pub const KNOT_TOLERANCE: f64 = 1e-9;

/// A NURBS curve with control points of type `P` ([`Point2`] or [`Point3`]).
///
/// Matches Fusion's `NurbsCurve2D` / `NurbsCurve3D`.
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
    /// Knots of the evaluation layout: the stored knots (padded to at least `2d + 1`) for a
    /// non-periodic curve, the periodic knot sequence over `[t₋d, t_(L+d)]` otherwise.
    ev_knots: Vec<f64>,
    /// Weighted control points of the evaluation layout (padded with zero tuples where the
    /// evaluation layout needs more points than are stored).
    ev_hw: Vec<Homogeneous>,
    /// True when evaluation divides by the accumulated weight (rational, or padded).
    ev_divide: bool,
    _point: PhantomData<P>,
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

/// Validates a curve definition in Fusion's order: knots present, weights present (rational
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
        let eh: Vec<Homogeneous> = (0..count)
            .map(|k| {
                if l == 0 {
                    hw[0]
                } else {
                    hw[(k as isize - p as isize).rem_euclid(l as isize) as usize]
                }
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

    /// Fusion's `createNonRational`.
    ///
    /// # Errors
    /// In Fusion's order: `invalid argument knots` (no knots), `degree` (below 1),
    /// `controlPoints` (a non-periodic curve without exactly `N + degree + 1` knots) or `knots`
    /// (a periodic curve without exactly `N` knots).
    pub fn create_non_rational(
        control_points: &[P],
        degree: usize,
        knots: &[f64],
        is_periodic: bool,
    ) -> Result<Self, NurbsError> {
        validate(control_points.len(), degree, knots, None, is_periodic)?;
        Ok(Self::build(control_points, None, degree, knots, is_periodic))
    }

    /// Fusion's `createRational`: as [`create_non_rational`](Self::create_non_rational) plus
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
            ev_knots,
            ev_hw,
            ev_divide,
            _point: PhantomData,
        }
    }

    /// Builds a non-periodic curve from a homogeneous spline.
    pub(crate) fn from_spline(s: Spline, rational: bool) -> Self {
        let hw = if rational {
            s.cps
        } else {
            s.cps.iter().map(|h| [h[0], h[1], h[2], 1.0]).collect()
        };
        Self::from_stored(s.degree, s.knots, hw, rational, false)
    }

    /// The stored homogeneous spline.
    pub(crate) fn to_spline(&self) -> Spline {
        Spline {
            degree: self.degree,
            knots: self.knots.clone(),
            cps: self.hw.clone(),
        }
    }

    /// The evaluation spline (see [`NurbsCurve`]): for a periodic curve the knot sequence and
    /// control points over one period plus `degree` spans on each side.
    pub(crate) fn eval_spline(&self) -> Spline {
        Spline {
            degree: self.degree,
            knots: self.ev_knots.clone(),
            cps: self.ev_hw.clone(),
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

    /// Fusion's `getData`. `weights` is empty for a non-rational curve.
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

    /// Fusion's `set`: replaces the whole definition. On failure the curve is unchanged.
    ///
    /// The weights are read only when `is_rational` is true and `weights` is not empty; with
    /// `is_rational` true and no weights the curve becomes non-rational.
    ///
    /// Returns `Ok(false)` on success, as Fusion's `set` does: it reports `false` even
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
        r.is_bounded()
            && start_mult >= order
            && (self.periodic || end_mult >= order)
            && hd2 <= tol2
    }

    /// Control points: each stored weighted point divided by its weight (so a rational
    /// point can differ from the given one in the last bit). For a periodic curve see
    /// [`NurbsCurve`]: index 0 and the last index report the second-to-last stored point and
    /// index `i ≥ 1` reports stored point `i − 1`.
    #[must_use]
    pub fn control_points(&self) -> Vec<P> {
        (0..self.hw.len())
            .map(|i| {
                P::from_xyz(dehomogenize(
                    self.hw[self.reported_index(i)],
                    self.rational,
                ))
            })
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
        let k = &self.ev_knots;
        Interval::new(k[self.degree], k[k.len() - 1 - self.degree])
    }

    /// Period of a periodic curve (`t_L − t₀`), `None` otherwise.
    #[inline]
    #[must_use]
    pub fn period(&self) -> Option<f64> {
        self.periodic.then(|| {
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
        if self.periodic {
            let r = self.parameter_range();
            wrap_periodic(t, r.start, r.end)
        } else {
            t
        }
    }

    /// The evaluation span for a parameter already wrapped (see [`wrap`](Self::wrap)).
    #[inline]
    pub(crate) fn span_at(&self, t: f64) -> usize {
        let s = curve_span_parameter(self.degree, &self.ev_knots, t);
        find_span(self.degree, &self.ev_knots, self.ev_count(), s)
    }

    /// Cartesian derivatives `[C, C', C'', C''']` (up to `order`) at `t`: a periodic curve
    /// wraps `t` into its range; the span is chosen as described on
    /// [`curve_span_parameter`](crate::basis::curve_span_parameter) and its polynomial is
    /// evaluated at `t` itself (so parameters outside a non-periodic range extrapolate).
    #[inline]
    pub(crate) fn eval_at(&self, t: f64, order: usize) -> [[f64; 3]; 4] {
        let t = self.wrap(t);
        self.eval_span_unchecked(self.span_at(t), t, order)
    }

    /// Cartesian derivatives of the polynomial piece of evaluation span `span` at `t`.
    #[inline]
    pub(crate) fn eval_span_unchecked(&self, span: usize, t: f64, order: usize) -> [[f64; 3]; 4] {
        let h = crate::eval::curve_hders(self.degree, &self.ev_knots, &self.ev_hw, span, t, order);
        crate::eval::rational_curve_ders(&h, order, self.ev_divide)
    }

    /// Fusion's on-curve parameter test: `t` is accepted when it lies in the parameter range
    /// (a NaN parameter is accepted too) or when the point at `t` coincides within
    /// [`POINT_TOLERANCE`] with the start or the end point.
    #[must_use]
    pub fn accepts_parameter(&self, t: f64) -> bool {
        let r = self.parameter_range();
        if !(t < r.start || t > r.end) {
            return true;
        }
        let q = self.eval_at(t, 0)[0];
        let near = |u: f64| {
            let c = self.eval_at(u, 0)[0];
            let d2: f64 = (0..3).map(|i| (c[i] - q[i]) * (c[i] - q[i])).sum();
            d2 <= POINT_TOLERANCE * POINT_TOLERANCE
        };
        near(r.start) || near(r.end)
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

    /// Fusion's `reverse`: flips the parameter direction in place.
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
            *self = Self::from_stored(self.degree, s.knots, s.cps, self.rational, false);
            return;
        }
        let p = self.degree;
        let open = self.to_spline().opened_periodic(self.rational);
        let closed = reversed_spline(&open).closed_periodic();
        *self = Self::from_stored(p, closed.knots, closed.cps, self.rational, true);
        self.remove_seam_copy();
    }

    /// After closing a curve into the compact periodic layout: when the first knot has
    /// multiplicity `degree + 1` and the curve is continuous across the seam within
    /// [`POINT_TOLERANCE`] (compared one rounding step before and after the first knot), one
    /// copy of the first knot and the first control point are removed and the new first
    /// control point is copied over the last one.
    fn remove_seam_copy(&mut self) {
        let p = self.degree;
        let Some(&u) = self.knots.first() else {
            return;
        };
        if knot_multiplicity_near(&self.knots, u) != p + 1 || self.hw.len() < 2 {
            return;
        }
        let left = self.eval_at(step_off(u, -1.0), 0)[0];
        let right = self.eval_at(step_off(u, 1.0), 0)[0];
        let d2: f64 = (0..3).map(|i| (left[i] - right[i]) * (left[i] - right[i])).sum();
        if d2 > POINT_TOLERANCE * POINT_TOLERANCE {
            return;
        }
        let mut knots = self.knots.clone();
        let mut hw = self.hw.clone();
        knots.remove(p);
        hw.remove(0);
        let first = hw[0];
        if let Some(last) = hw.last_mut() {
            *last = first;
        }
        *self = Self::from_stored(p, knots, hw, self.rational, true);
    }

    /// Fusion's `transformBy`: maps every control point by `m` (with the projective division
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
        *self = Self::from_stored(self.degree, self.knots.clone(), hw, rational, self.periodic);
    }

    /// Fusion's `extract`: the part of the curve from `start_param` to `end_param`.
    ///
    /// The parameters are checked against the range with no tolerance; their order is not
    /// checked. Each side that is not at its end of the range (within [`KNOT_TOLERANCE`]) gets
    /// knots inserted up to multiplicity `degree + 1` there and the curve is cut at that knot
    /// (the start side first, keeping what follows it; then the end side, keeping what
    /// precedes it); a side where no knot had to be inserted is not cut. When both sides are
    /// at the ends the curve is returned unchanged. The result keeps the original parameter
    /// values. A periodic curve is opened into its clamped form over one period first.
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
        let start_at_end = (r.start - start_param).abs() < KNOT_TOLERANCE;
        let end_at_end = (r.end - end_param).abs() < KNOT_TOLERANCE;
        if start_at_end && end_at_end {
            return Ok(self.clone());
        }
        let mut s = if self.periodic {
            self.to_spline().opened_periodic(self.rational)
        } else {
            self.to_spline()
        };
        if !start_at_end && let Some(i) = s.insert_to_full_multiplicity(start_param) {
            s = s.split_at_knot(i).1;
        }
        if !end_at_end && let Some(i) = s.insert_to_full_multiplicity(end_param) {
            s = s.split_at_knot(i).0;
        }
        Ok(Self::from_spline(s, self.rational))
    }

    /// Fusion's `merge`: a new curve made of this curve followed by `other`, its start
    /// attached to this curve's end even when the two are apart (callers check the gap).
    ///
    /// The lower degree is raised to the higher one. When only one curve is rational the
    /// other gets uniform weights equal to the rational curve's weight at the junction; when
    /// both are and their junction weights differ, `other`'s weights are scaled by the ratio.
    /// `other`'s knots are shifted so its first knot equals this curve's last knot and its
    /// leading `degree + 1` knots are dropped; all control points are kept, giving a junction
    /// knot of multiplicity `degree + 1`. One copy of it is then removed when the curve is
    /// continuous there within [`POINT_TOLERANCE`]. The result keeps this curve's periodic
    /// flag.
    #[must_use]
    pub fn merge(&self, other: &Self) -> Self {
        let mut a = self.to_spline();
        let mut b = other.to_spline();
        if a.degree < b.degree {
            a = a.elevate_degree(b.degree - a.degree);
        } else if b.degree < a.degree {
            b = b.elevate_degree(a.degree - b.degree);
        }
        let p = a.degree;
        let (ra, rb) = (self.rational, other.rational);
        let wa = a.cps.last().map_or(1.0, |h| h[3]);
        let wb = b.cps.first().map_or(1.0, |h| h[3]);
        if ra && !rb {
            b = b.reweighted(wa);
        } else if rb && !ra {
            a = a.reweighted(wb);
        } else if ra && rb && wa != wb {
            b = b.reweighted(wa / wb);
        }
        let junction = *a.knots.last().expect("knots");
        let shift = junction - b.knots[0];
        let mut knots = a.knots;
        knots.extend(b.knots.iter().skip(p + 1).map(|&k| k + shift));
        let a_count = a.cps.len();
        let mut cps = a.cps;
        cps.extend_from_slice(&b.cps);
        let mut s = Spline {
            degree: p,
            knots,
            cps,
        };
        let first_count = a_count;
        let rational = ra || rb;
        let hw = |s: Spline| -> Vec<Homogeneous> {
            if rational {
                s.cps
            } else {
                s.cps.iter().map(|h| [h[0], h[1], h[2], 1.0]).collect()
            }
        };
        if knot_multiplicity_near(&s.knots, junction) == p + 1 {
            // Compare the curve one rounding step before and after the junction.
            let joined = Self::from_stored(p, s.knots.clone(), hw(s.clone()), rational, self.periodic);
            let left = joined.eval_at(step_off(junction, -1.0), 0)[0];
            let right = joined.eval_at(step_off(junction, 1.0), 0)[0];
            let d2: f64 = (0..3).map(|i| (left[i] - right[i]) * (left[i] - right[i])).sum();
            if d2 <= POINT_TOLERANCE * POINT_TOLERANCE {
                s.remove_copy_and_point(junction, first_count);
            }
        }
        Self::from_stored(p, s.knots.clone(), hw(s), rational, self.periodic)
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

    /// The points at the start and the end of the parameter range.
    #[must_use]
    pub fn end_points(&self) -> (P, P) {
        let r = self.parameter_range();
        (
            P::from_xyz(self.eval_at(r.start, 0)[0]),
            P::from_xyz(self.eval_at(r.end, 0)[0]),
        )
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

/// Number of knots within [`KNOT_TOLERANCE`] of `u`.
fn knot_multiplicity_near(knots: &[f64], u: f64) -> usize {
    knots.iter().filter(|&&k| (k - u).abs() < KNOT_TOLERANCE).count()
}
