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

/// Number of best samples refined by Newton iteration in the closest-point search.
const PROJECTION_CANDIDATES: usize = 8;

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
    /// nearest control point and returns the result when it lands on the curve.
    fn greville_guess(&self, q: [f64; 3], m: usize, hit: f64) -> Option<f64> {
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
        (d2 <= hit).then_some(t)
    }

    /// One projection pass with `m` samples per knot span: the best samples are refined by
    /// Newton iteration. Returns `(distance², t)`.
    fn projection_pass(&self, q: [f64; 3], m: usize, bound: f64) -> (f64, f64) {
        let p = self.degree();
        let n = self.control_point_count();
        let knots = self.knots();
        let pts = self.control_points();
        let mut best: Candidates<(f64, usize), PROJECTION_CANDIDATES> = Candidates::new((0.0, 0));
        // Lower bound of the distance² to span `s`: the box of its control points.
        // Also returns the distance² to the nearest of those points (to pick a first span).
        let span_bound = |s: usize| -> (f64, f64) {
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            let mut near = f64::INFINITY;
            for pt in &pts[s - p..=s] {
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
        };
        let sample_span = |s: usize, best: &mut Candidates<(f64, usize), PROJECTION_CANDIDATES>| {
            let (a, b) = (knots[s], knots[s + 1]);
            let reach = 1.5 * (b - a) / m as f64;
            let mut min = f64::INFINITY;
            for i in 0..=m {
                let t = if i == m {
                    b
                } else {
                    a + (b - a) * (i as f64 / m as f64)
                };
                let d2 = self.dist2(s, t, q);
                min = min.min(d2);
                best.offer(d2, (t, s), |&(o, os)| os == s && (o - t).abs() <= reach);
            }
            min
        };
        // Start with the span whose control points come closest, so pruning bites early.
        let mut first = ((f64::INFINITY, f64::INFINITY), p);
        for s in p..n {
            if knots[s] < knots[s + 1] {
                let lb = span_bound(s);
                if lb.0 < first.0.0 || (lb.0 == first.0.0 && lb.1 < first.0.1) {
                    first = (lb, s);
                }
            }
        }
        let mut limit = bound.min(sample_span(first.1, &mut best));
        for s in p..n {
            if knots[s] >= knots[s + 1] || s == first.1 || span_bound(s).0 > limit {
                continue;
            }
            limit = limit.min(sample_span(s, &mut best));
        }
        let mut result = (f64::INFINITY, knots[p]);
        for &(_, (t, span)) in best.as_slice() {
            let cell = (knots[span + 1] - knots[span]) / m as f64;
            let (rt, rd2) = self.refine_projection(q, t, span, cell);
            if rd2 < result.0 || (rd2 == result.0 && rt < result.1) {
                result = (rd2, rt);
            }
        }
        result
    }

    /// Parameter of the curve point closest to `q` (Cartesian coordinates, `z = 0` in 2D).
    ///
    /// Samples every knot span (`2 · (degree + 1)` samples per span), refines the best
    /// candidates (the best sample of each separate region) by Newton iteration inside their
    /// spans, and repeats with doubled sampling (up to [`PROJECTION_MAX_LEVELS`] times, within
    /// [`PROJECTION_SAMPLE_BUDGET`]) until a pass finds the point on the curve. Ties go to the smaller parameter. Allocation-free.
    #[must_use]
    pub fn closest_parameter(&self, q: P) -> f64 {
        let q = q.xyz();
        let qn = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt();
        let hit = (PROJECTION_HIT_TOLERANCE * (1.0 + qn)).powi(2);
        let mut m = samples_per_span(self.degree());
        if let Some(t) = self.greville_guess(q, m, hit) {
            return t;
        }
        let mut best = self.projection_pass(q, m, f64::INFINITY);
        let spans = self.control_point_count() - self.degree();
        for _ in 0..PROJECTION_MAX_LEVELS {
            if best.0 <= hit || (2 * m + 1) * spans > PROJECTION_SAMPLE_BUDGET {
                break;
            }
            m *= 2;
            let next = self.projection_pass(q, m, best.0);
            if next.0 < best.0 {
                best = next;
            }
        }
        best.1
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
