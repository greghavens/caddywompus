//! [`CurveEvaluator`] implementation for NURBS curves: evaluation, batch evaluation with span
//! caching, closest-point projection and span-wise arc length.

use cw_math::eval::{
    CurveDerivatives, CurveEvaluator, EvalError, check_batch, check_parameter, numeric,
};
use cw_math::{EuclideanVector, Interval};

use crate::basis::find_span_hinted;
use crate::curve::{NurbsCurve, wrap};
use crate::point::ControlPoint;

/// Samples per knot span used to seed the closest-point search: `2 · (degree + 1)`, at least
/// 4.
#[inline]
fn samples_per_span(degree: usize) -> usize {
    (2 * (degree + 1)).max(4)
}

/// Number of best samples refined by Newton iteration in the closest-point search.
const PROJECTION_CANDIDATES: usize = 3;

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

    /// Squared distance from `q` to the curve point at a mapped parameter.
    #[inline]
    fn dist2(&self, t: f64, q: [f64; 3]) -> f64 {
        let c = self.eval_mapped(t, 0)[0];
        (0..3).map(|i| (c[i] - q[i]) * (c[i] - q[i])).sum()
    }

    /// Newton refinement of the closest parameter, with step halving so the distance never
    /// increases. Returns `(t, distance²)`.
    fn refine_projection(&self, q: [f64; 3], t0: f64) -> (f64, f64) {
        let r = self.parameter_range();
        let periodic = self.is_periodic();
        let mut t = t0;
        let mut d2 = self.dist2(t, q);
        for _ in 0..PROJECTION_MAX_ITERATIONS {
            let c = self.eval_mapped(t, 2);
            let diff = [c[0][0] - q[0], c[0][1] - q[1], c[0][2] - q[2]];
            let f: f64 = (0..3).map(|i| diff[i] * c[1][i]).sum();
            let fp: f64 = (0..3).map(|i| c[1][i] * c[1][i] + diff[i] * c[2][i]).sum();
            if !(fp > 0.0) || f == 0.0 {
                break;
            }
            let mut step = -f / fp;
            let mut improved = false;
            for _ in 0..30 {
                let mut next = t + step;
                next = if periodic {
                    wrap(next, r.start, r.end - r.start)
                } else {
                    r.clamp(next)
                };
                let nd2 = self.dist2(next, q);
                if nd2 <= d2 {
                    let moved = (next - t).abs();
                    t = next;
                    d2 = nd2;
                    improved = moved > 0.0;
                    break;
                }
                step *= 0.5;
            }
            if !improved || step.abs() <= 4.0 * f64::EPSILON * t.abs().max(1.0) {
                break;
            }
        }
        (t, d2)
    }

    /// Parameter of the curve point closest to `q` (Cartesian coordinates, `z = 0` in 2D):
    /// samples every knot span, refines the best candidates by Newton iteration and returns
    /// the closest. Ties go to the smaller parameter. Allocation-free.
    #[must_use]
    pub fn closest_parameter(&self, q: P) -> f64 {
        let q = q.xyz();
        let p = self.degree();
        let n = self.control_point_count();
        let knots = self.knots();
        let m = samples_per_span(p);
        let mut best = [(f64::INFINITY, 0.0f64); PROJECTION_CANDIDATES];
        for s in p..n {
            let (a, b) = (knots[s], knots[s + 1]);
            if a >= b {
                continue;
            }
            for i in 0..=m {
                let t = if i == m {
                    b
                } else {
                    a + (b - a) * (i as f64 / m as f64)
                };
                let d2 = self.dist2(t, q);
                // Insert into the sorted candidate list (strictly better only, so ties keep
                // the smaller parameter).
                if d2 < best[PROJECTION_CANDIDATES - 1].0 {
                    let mut k = PROJECTION_CANDIDATES - 1;
                    while k > 0 && d2 < best[k - 1].0 {
                        best[k] = best[k - 1];
                        k -= 1;
                    }
                    best[k] = (d2, t);
                }
            }
        }
        let mut result = (f64::INFINITY, best[0].1);
        for &(d2, t) in &best {
            if !d2.is_finite() {
                continue;
            }
            let (rt, rd2) = self.refine_projection(q, t);
            if rd2 < result.0 || (rd2 == result.0 && rt < result.1) {
                result = (rd2, rt);
            }
        }
        result.1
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
    fn evaluate(
        &self,
        t: f64,
        order: usize,
    ) -> Result<CurveDerivatives<P, P::Vector>, EvalError> {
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
