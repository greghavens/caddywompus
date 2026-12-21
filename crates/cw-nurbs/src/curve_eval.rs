//! [`CurveEvaluator`] implementation for NURBS curves: evaluation, batch evaluation with span
//! caching, closest-point projection and span-wise arc length.

use cw_math::eval::{
    CurveDerivatives, CurveEvaluator, EvalError, check_batch, check_parameter, numeric,
};
use cw_math::{EuclideanVector, Interval};

use crate::basis::find_span_hinted;
use crate::candidates::Candidates;
use crate::curve::NurbsCurve;
use crate::point::ControlPoint;

/// Samples per knot span used to seed the closest-point search: `2 · (degree + 1)`, at least
/// 4.
#[inline]
fn samples_per_span(degree: usize) -> usize {
    (2 * (degree + 1)).max(4)
}

/// Number of sampled local minima per knot span refined by Newton iteration in the
/// closest-point search.
const SPAN_CANDIDATES: usize = 4;

/// Relative decrease of the squared distance a doubled-sampling pass must achieve for the
/// projection to keep refining; a pass that improves less shows the sampling has resolved the
/// closest basin.
pub(crate) const PROJECTION_IMPROVEMENT: f64 = 1e-9;

/// Relative distance below which a projection pass counts as having found the point on the
/// curve (scaled by `1 + |q|`).
pub(crate) const PROJECTION_HIT_TOLERANCE: f64 = 1e-12;

/// Maximum number of sampling refinements (each doubles the samples per span) after the first
/// projection pass.
pub const PROJECTION_MAX_LEVELS: usize = 4;

/// Largest number of samples one projection pass may take. A refinement level that would
/// exceed it is not run, which bounds the cost of projecting points that are off very large
/// curves or surfaces.
pub const PROJECTION_SAMPLE_BUDGET: usize = 1 << 16;

/// Maximum Newton iterations of the closest-point refinement.
const PROJECTION_MAX_ITERATIONS: usize = 50;

impl<P: ControlPoint> NurbsCurve<P> {
    #[inline]
    fn to_derivatives(c: [[f64; 3]; 4]) -> CurveDerivatives<P, P::Vector> {
        CurveDerivatives {
            point: P::from_xyz(c[0]),
            d1: P::vector_from_xyz(c[1]),
            d2: P::vector_from_xyz(c[2]),
            d3: P::vector_from_xyz(c[3]),
        }
    }

    /// Batch evaluation of one derivative row with span caching.
    fn batch_row<T>(
        &self,
        params: &[f64],
        out: &mut [T],
        order: usize,
        pick: impl Fn([[f64; 3]; 4]) -> T,
    ) -> Result<(), EvalError> {
        check_batch(params.len(), out.len())?;
        let range = self.parameter_range();
        let period = self.period();
        let n = self.control_point_count();
        let mut hint = self.degree();
        for (o, &t) in out.iter_mut().zip(params) {
            check_parameter(range, period, t)?;
            let t = self.map_parameter(t);
            hint = find_span_hinted(self.degree(), self.knots(), n, t, hint);
            *o = pick(self.eval_span(hint, t, order));
        }
        Ok(())
    }

    /// Squared distance from `q` to the point at `t` of the polynomial piece of `span`.
    #[inline]
    fn dist2(&self, span: usize, t: f64, q: [f64; 3]) -> f64 {
        let c = self.eval_span(span, t, 0)[0];
        (0..3).map(|i| (c[i] - q[i]) * (c[i] - q[i])).sum()
    }

    /// Newton refinement of the closest parameter inside one knot span (the span's own
    /// polynomial piece is used, so the derivatives are the one-sided ones at its ends), with
    /// step halving so the distance never increases. Returns `(t, distance²)`.
    fn refine_projection(&self, q: [f64; 3], t0: f64, span: usize, max_step: f64) -> (f64, f64) {
        let knots = self.knots();
        let r = Interval::new(knots[span], knots[span + 1]);
        let mut t = t0;
        let mut d2 = self.dist2(span, t, q);
        for _ in 0..PROJECTION_MAX_ITERATIONS {
            let c = self.eval_span(span, t, 2);
            let diff = [c[0][0] - q[0], c[0][1] - q[1], c[0][2] - q[2]];
            let f: f64 = (0..3).map(|i| diff[i] * c[1][i]).sum();
            let fp: f64 = (0..3).map(|i| c[1][i] * c[1][i] + diff[i] * c[2][i]).sum();
            if f == 0.0 {
                break;
            }
            // Newton where the second-order model is convex, otherwise a gradient step.
            let mut step = if fp > 0.0 {
                -f / fp
            } else {
                let s2: f64 = (0..3).map(|i| c[1][i] * c[1][i]).sum();
                if s2 > 0.0 { -f / s2 } else { break }
            };
            // Trust region: at most one sampling cell per iteration, so the iteration stays in
            // the basin of the sample it started from.
            step = step.clamp(-max_step, max_step);
            let mut moved = false;
            for _ in 0..40 {
                let next = r.clamp(t + step);
                let nd2 = self.dist2(span, next, q);
                if nd2 <= d2 {
                    moved = next != t;
                    t = next;
                    d2 = nd2;
                    break;
                }
                step *= 0.5;
            }
            if !moved || step.abs() <= 4.0 * f64::EPSILON * t.abs().max(1.0) {
                break;
            }
        }
        (t, d2)
    }

    /// Fast path for points on the curve: starts Newton at the Greville abscissa of the
    /// nearest control point and returns `(distance², t, span)` when it lands on the curve.
    fn greville_guess(&self, q: [f64; 3], m: usize, hit: f64) -> Option<(f64, f64, usize)> {
        let p = self.degree();
        let n = self.control_point_count();
        let knots = self.knots();
        let mut nearest = (f64::INFINITY, 0);
        for (i, pt) in self.control_points().iter().enumerate() {
            let c = pt.xyz();
            let d2: f64 = (0..3).map(|k| (c[k] - q[k]).powi(2)).sum();
            if d2 < nearest.0 {
                nearest = (d2, i);
            }
        }
        let i = nearest.1;
        let r = self.parameter_range();
        let g = r.clamp(knots[i + 1..=i + p].iter().sum::<f64>() / p as f64);
        let span = crate::basis::find_span(p, knots, n, g);
        let cell = (knots[span + 1] - knots[span]) / m as f64;
        let (t, d2) = self.refine_projection(q, g, span, cell);
        (d2 <= hit).then_some((d2, t, span))
    }

    /// Squared distance from `q` to the bounding box of the control points of `span` (a lower
    /// bound of the distance to that piece, by the convex hull property), and the squared
    /// distance to the nearest of those control points.
    fn span_bound(&self, s: usize, q: [f64; 3]) -> (f64, f64) {
        let p = self.degree();
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let mut near = f64::INFINITY;
        for pt in &self.control_points()[s - p..=s] {
            let c = pt.xyz();
            near = near.min((0..3).map(|k| (c[k] - q[k]).powi(2)).sum());
            for k in 0..3 {
                lo[k] = lo[k].min(c[k]);
                hi[k] = hi[k].max(c[k]);
            }
        }
        let bound = (0..3)
            .map(|k| {
                let d = (lo[k] - q[k]).max(q[k] - hi[k]).max(0.0);
                d * d
            })
            .sum();
        (bound, near)
    }

    /// Samples one knot span at `m + 1` evenly spaced parameters, refines the best local
    /// minima of the sampled distance (up to [`SPAN_CANDIDATES`]) by Newton iteration and
    /// folds the results into `best` (`(distance², t, span)`, ties to the smaller `t`).
    fn project_on_span(&self, q: [f64; 3], s: usize, m: usize, best: &mut (f64, f64, usize)) {
        let knots = self.knots();
        let (a, b) = (knots[s], knots[s + 1]);
        let at = |i: usize| {
            if i == m {
                b
            } else {
                a + (b - a) * (i as f64 / m as f64)
            }
        };
        let mut minima: Candidates<f64, SPAN_CANDIDATES> = Candidates::new(0.0);
        // Sliding window over the samples: a sample is a local minimum when it is not above
        // either neighbour (the span ends count with their one neighbour).
        let mut prev = f64::INFINITY;
        let mut cur = self.dist2(s, a, q);
        for i in 0..=m {
            let next = if i < m {
                self.dist2(s, at(i + 1), q)
            } else {
                f64::INFINITY
            };
            if cur <= prev && cur <= next {
                minima.offer(cur, at(i), |_| false);
            }
            prev = cur;
            cur = next;
        }
        let cell = (b - a) / m as f64;
        for &(_, t) in minima.as_slice() {
            let (rt, rd2) = self.refine_projection(q, t, s, cell);
            if rd2 < best.0 || (rd2 == best.0 && rt < best.1) {
                *best = (rd2, rt, s);
            }
        }
    }

    /// One projection pass with `m` samples per knot span. Every span whose control points
    /// may hold a point closer than the best found so far (starting from `best`) is sampled
    /// and its local minima refined. Returns the improved `(distance², t, span)`.
    fn projection_pass(
        &self,
        q: [f64; 3],
        m: usize,
        mut best: (f64, f64, usize),
    ) -> (f64, f64, usize) {
        let p = self.degree();
        let n = self.control_point_count();
        let knots = self.knots();
        // Start with the span whose control points come closest, so pruning bites early.
        let mut first = ((f64::INFINITY, f64::INFINITY), p);
        for s in p..n {
            if knots[s] < knots[s + 1] {
                let lb = self.span_bound(s, q);
                if lb.0 < first.0.0 || (lb.0 == first.0.0 && lb.1 < first.0.1) {
                    first = (lb, s);
                }
            }
        }
        self.project_on_span(q, first.1, m, &mut best);
        for s in p..n {
            if knots[s] >= knots[s + 1] || s == first.1 || self.span_bound(s, q).0 > best.0 {
                continue;
            }
            self.project_on_span(q, s, m, &mut best);
        }
        best
    }

    /// Makes a projection result agree with the public evaluation convention. A point found
    /// at the right end of its span is the left-hand limit there; when the public evaluation
    /// at that parameter gives a different point (a jump at a full-multiplicity knot, or the
    /// seam of periodic input that does not wrap), the parameter just below is returned
    /// instead, whose public point is that limit.
    fn settle_projection(&self, q: [f64; 3], (d2, t, span): (f64, f64, usize)) -> f64 {
        if t < self.knots()[span + 1] || t <= self.parameter_range().start {
            return t;
        }
        let public = self.eval_mapped(self.map_parameter(t), 0)[0];
        let pd2: f64 = (0..3).map(|i| (public[i] - q[i]).powi(2)).sum();
        if pd2 <= d2 + 1e-24 * (1.0 + d2) {
            return t;
        }
        let below = t.next_down();
        let lower = self.eval_mapped(self.map_parameter(below), 0)[0];
        let ld2: f64 = (0..3).map(|i| (lower[i] - q[i]).powi(2)).sum();
        if ld2 < pd2 { below } else { t }
    }

    /// Parameter of the curve point closest to `q` (Cartesian coordinates, `z = 0` in 2D).
    ///
    /// Points on the curve are found directly by Newton iteration from the Greville abscissa
    /// of the nearest control point. Otherwise every knot span whose control-point box may
    /// hold a closer point is sampled (`2 · (degree + 1)` samples per span) and the local
    /// minima of each are refined by Newton iteration inside the span. Sampling is doubled
    /// (up to [`PROJECTION_MAX_LEVELS`] times, within [`PROJECTION_SAMPLE_BUDGET`]) while a
    /// pass still improves the result and has not found the point on the curve. Ties go to
    /// the smaller parameter. At a jump the returned parameter is the one whose public
    /// evaluation is the closest point. Allocation-free.
    #[must_use]
    pub fn closest_parameter(&self, q: P) -> f64 {
        let q = q.xyz();
        let qn = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt();
        let hit = (PROJECTION_HIT_TOLERANCE * (1.0 + qn)).powi(2);
        let mut m = samples_per_span(self.degree());
        if let Some(found) = self.greville_guess(q, m, hit) {
            return self.settle_projection(q, found);
        }
        let start = (f64::INFINITY, self.knots()[self.degree()], self.degree());
        let mut best = self.projection_pass(q, m, start);
        let spans = self.control_point_count() - self.degree();
        for _ in 0..PROJECTION_MAX_LEVELS {
            if best.0 <= hit || (2 * m + 1) * spans > PROJECTION_SAMPLE_BUDGET {
                break;
            }
            m *= 2;
            let next = self.projection_pass(q, m, best);
            let improved = next.0 < best.0 * (1.0 - PROJECTION_IMPROVEMENT);
            best = next;
            if !improved {
                break;
            }
        }
        self.settle_projection(q, best)
    }

    /// Breakpoints (distinct knot values) strictly inside `(lo, hi)`, in increasing order,
    /// passed to `f`. For a periodic curve the knots repeat with the period.
    fn for_each_breakpoint(&self, lo: f64, hi: f64, mut f: impl FnMut(f64)) {
        let r = self.parameter_range();
        let p = self.degree();
        let n = self.control_point_count();
        let knots = &self.knots()[p..=n];
        let emit_range = |shift: f64, f: &mut dyn FnMut(f64)| {
            let mut prev = f64::NAN;
            for &k in knots {
                if k == prev {
                    continue;
                }
                prev = k;
                let x = k + shift;
                if x > lo && x < hi {
                    f(x);
                }
            }
        };
        match self.period() {
            None => emit_range(0.0, &mut f),
            Some(period) => {
                let j0 = ((lo - r.start) / period).floor() as i64;
                let j1 = ((hi - r.start) / period).ceil() as i64;
                let mut last = f64::NEG_INFINITY;
                for j in j0..=j1 {
                    emit_range(j as f64 * period, &mut |x| {
                        // The range end of one period is the start of the next.
                        if x > last {
                            last = x;
                            f(x);
                        }
                    });
                }
            }
        }
    }
}

impl<P: ControlPoint> CurveEvaluator for NurbsCurve<P> {
    type Point = P;
    type Vector = P::Vector;

    #[inline]
    fn parameter_range(&self) -> Interval {
        NurbsCurve::parameter_range(self)
    }

    #[inline]
    fn evaluate(&self, t: f64, order: usize) -> Result<CurveDerivatives<P, P::Vector>, EvalError> {
        check_parameter(self.parameter_range(), self.period(), t)?;
        let t = self.map_parameter(t);
        Ok(Self::to_derivatives(self.eval_mapped(t, order)))
    }

    fn parameter_at_point(&self, point: P) -> Result<f64, EvalError> {
        if !point.is_finite() {
            return Err(EvalError::NonFinite);
        }
        Ok(self.closest_parameter(point))
    }

    #[inline]
    fn period(&self) -> Option<f64> {
        NurbsCurve::period(self)
    }

    #[inline]
    fn is_closed(&self) -> bool {
        NurbsCurve::is_closed(self)
    }

    /// Arc length, integrated knot span by knot span (the speed is smooth inside a span).
    fn length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        check_parameter(self.parameter_range(), self.period(), from)?;
        check_parameter(self.parameter_range(), self.period(), to)?;
        let (lo, hi) = if from <= to { (from, to) } else { (to, from) };
        let mut total = 0.0;
        let mut a = lo;
        let mut err = None;
        self.for_each_breakpoint(lo, hi, |x| {
            if err.is_none() {
                match numeric::integrate_speed(self, a, x) {
                    Ok(l) => total += l,
                    Err(e) => err = Some(e),
                }
                a = x;
            }
        });
        if let Some(e) = err {
            return Err(e);
        }
        total += numeric::integrate_speed(self, a, hi)?;
        Ok(total.abs())
    }

    fn points_at(&self, params: &[f64], out: &mut [P]) -> Result<(), EvalError> {
        self.batch_row(params, out, 0, |c| P::from_xyz(c[0]))
    }

    fn first_derivatives(&self, params: &[f64], out: &mut [P::Vector]) -> Result<(), EvalError> {
        self.batch_row(params, out, 1, |c| P::vector_from_xyz(c[1]))
    }

    fn second_derivatives(&self, params: &[f64], out: &mut [P::Vector]) -> Result<(), EvalError> {
        self.batch_row(params, out, 2, |c| P::vector_from_xyz(c[2]))
    }

    fn third_derivatives(&self, params: &[f64], out: &mut [P::Vector]) -> Result<(), EvalError> {
        self.batch_row(params, out, 3, |c| P::vector_from_xyz(c[3]))
    }

    fn tangents(&self, params: &[f64], out: &mut [P::Vector]) -> Result<(), EvalError> {
        check_batch(params.len(), out.len())?;
        let range = self.parameter_range();
        let period = self.period();
        let n = self.control_point_count();
        let mut hint = self.degree();
        for (o, &t) in out.iter_mut().zip(params) {
            check_parameter(range, period, t)?;
            let t = self.map_parameter(t);
            hint = find_span_hinted(self.degree(), self.knots(), n, t, hint);
            let d1 = P::vector_from_xyz(self.eval_span(hint, t, 1)[1]);
            let len = d1.length();
            if len == 0.0 || !len.is_finite() {
                return Err(EvalError::Degenerate);
            }
            *o = d1 * (1.0 / len);
        }
        Ok(())
    }
}
