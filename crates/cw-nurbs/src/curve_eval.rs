//! [`CurveEvaluator`] implementation for NURBS curves: evaluation, batch evaluation,
//! closest-point parameters, arc length and stroking.

use cw_compute::{Compute, Target};
use cw_math::Interval;
use cw_math::eval::{CurveDerivatives, CurveEvaluator, EvalError, check_batch};

use crate::basis::curve_span_parameter;
use crate::curve::{NurbsCurve, POINT_TOLERANCE};
use crate::curve_length::EvalCache;
use crate::eval::MAX_DERIVATIVE_ORDER;
use crate::point::{ControlPoint, axpy};

/// Batch size at or above which evaluation routes through cw-compute (the GPU backend when
/// selected and available, the CPU reference otherwise). Below it, small operations stay on the
/// serial scalar path: cw-compute's own CPU kernel runs serially under this size anyway, and
/// with the GPU features compiled in every routed call pays device selection and launch
/// overhead that only large batches amortize.
pub(crate) const COMPUTE_BATCH_MIN: usize = 4096;

/// Number of stroke-tolerance steps per knot span in the closest-point search: the span is
/// sampled with a chord tolerance of its width divided by this.
const PROJECTION_STEPS_PER_SPAN: f64 = 91.0;

/// Golden-section fractions of the closest-point line search.
const GOLDEN_SHORT: f64 = 0.381966;
const GOLDEN_LONG: f64 = 0.618034;

/// Bisection steps of the closest-point line search.
const PROJECTION_BISECTION_STEPS: usize = 44;

/// Smallest squared length a curvature direction is normalised at, and the threshold below
/// which it is left as computed.
const VECTOR_TOLERANCE: f64 = 1e-12;

/// `x·y + …` sums in x, y, z order.
#[inline]
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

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

    /// Fusion's parameter check for evaluation (see
    /// [`accepts_parameter`](NurbsCurve::accepts_parameter)).
    #[inline]
    fn check(&self, t: f64) -> Result<(), EvalError> {
        if self.accepts_parameter(t) {
            Ok(())
        } else {
            Err(EvalError::ParameterOutOfRange { parameter: t })
        }
    }

    /// Batch evaluation of one derivative row.
    fn batch_row<T>(
        &self,
        params: &[f64],
        out: &mut [T],
        order: usize,
        pick: impl Fn([[f64; 3]; 4]) -> T,
    ) -> Result<(), EvalError> {
        check_batch(params.len(), out.len())?;
        // Large, fully valid batches route through cw-compute; validating every parameter
        // first lets the routed path compute the whole batch before writing anything. Any
        // failure falls through to the serial loop below, which writes up to the first
        // refused parameter.
        if params.len() >= COMPUTE_BATCH_MIN
            && params.iter().all(|&t| self.accepts_parameter(t))
            && let Ok(ders) = self.compute_derivatives(params, order)
        {
            crate::routing::note_routed_batch();
            for (o, c) in out.iter_mut().zip(ders) {
                *o = pick(c);
            }
            return Ok(());
        }
        for (o, &t) in out.iter_mut().zip(params) {
            self.check(t)?;
            *o = pick(self.eval_at(t, order));
        }
        Ok(())
    }

    /// Batch knot spans and basis derivatives through cw-compute (GPU backend when selected
    /// and available, CPU reference otherwise), then the homogeneous assembly and the quotient
    /// rule per element. The backend is selected once for the whole batch.
    ///
    /// Bit-identical to the serial path: the span kernel runs on the same span-selection
    /// parameters, the basis kernels mirror the basis dispatch of the serial kernel cell for
    /// cell, the homogeneous accumulation repeats it operation for operation, and
    /// [`rational_curve_ders`](crate::eval::rational_curve_ders) is the serial quotient rule
    /// itself.
    fn compute_derivatives(
        &self,
        params: &[f64],
        order: usize,
    ) -> Result<Vec<[[f64; 3]; 4]>, cw_compute::ComputeError> {
        let order = order.min(MAX_DERIVATIVE_ORDER);
        let degree = self.degree();
        let n = self.ev_count();
        let knots = self.ev_knots();
        let hw = self.ev_points();
        let rational = self.ev_rational();
        let count = params.len();
        let row = (order + 1) * (degree + 1);
        let ts: Vec<f64> = params.iter().map(|&p| self.wrap(p)).collect();
        let sel: Vec<f64> = ts
            .iter()
            .map(|&t| curve_span_parameter(degree, knots, t))
            .collect();
        let selected = cw_compute::select(Target::Auto)?;
        let mut spans = vec![0.0; count];
        Compute::find_spans_selected(&selected, degree, knots, n, &sel, &mut spans)?;
        let mut ders = vec![0.0; count * row];
        Compute::basis_derivatives_selected(
            &selected, degree, knots, &spans, &ts, order, &mut ders,
        )?;
        let top = if order == 0 { 0 } else { order.min(degree) };
        let mut out = Vec::with_capacity(count);
        for i in 0..count {
            let base = spans[i] as usize - degree;
            let mut h = [[0.0; 4]; 4];
            for k in 0..=top {
                let mut acc = [0.0; 4];
                for j in 0..=degree {
                    acc = axpy(acc, ders[i * row + k * (degree + 1) + j], hw[base + j]);
                }
                h[k] = acc;
            }
            out.push(crate::eval::rational_curve_ders(&h, order, rational));
        }
        Ok(out)
    }

    /// Fusion's curvature at `t`: for `d1 = C′`, `d2 = C″`, the vector
    /// `((d1 × d2) × d1) / (|d1|²)²` (in 2D `(−y′·c, x′·c) / (|d1|²)²` with
    /// `c = x′y″ − y′x″`) and its length. The direction is the vector normalised when it is
    /// longer than `1e-12` and left as it is otherwise; a zero first derivative gives NaN.
    fn curvature_at(&self, t: f64) -> (P::Vector, f64) {
        let c = self.eval_at(t, 2);
        let (d1, d2) = (c[1], c[2]);
        let s2 = dot(d1, d1);
        let s4 = s2 * s2;
        let v = if P::DIM == 2 {
            let cr = d1[0] * d2[1] - d1[1] * d2[0];
            [-d1[1] * cr / s4, d1[0] * cr / s4, 0.0]
        } else {
            let a = [
                d1[1] * d2[2] - d1[2] * d2[1],
                d1[2] * d2[0] - d1[0] * d2[2],
                d1[0] * d2[1] - d1[1] * d2[0],
            ];
            let b = [
                a[1] * d1[2] - a[2] * d1[1],
                a[2] * d1[0] - a[0] * d1[2],
                a[0] * d1[1] - a[1] * d1[0],
            ];
            [b[0] / s4, b[1] / s4, b[2] / s4]
        };
        let k = dot(v, v).sqrt();
        let dir = if k > VECTOR_TOLERANCE {
            [v[0] / k, v[1] / k, v[2] / k]
        } else {
            v
        };
        (P::vector_from_xyz(dir), k)
    }

    /// Squared distance `dy² + dx² + dz²` from `q` to the curve point at `t`.
    fn proj_f(ev: &mut EvalCache<'_, P>, q: [f64; 3], t: f64) -> f64 {
        let c = ev.point(t);
        let (dx, dy, dz) = (c[0] - q[0], c[1] - q[1], c[2] - q[2]);
        dy * dy + dx * dx + dz * dz
    }

    /// Derivative of the squared distance from `q` at `t`.
    fn proj_g(ev: &mut EvalCache<'_, P>, q: [f64; 3], t: f64) -> f64 {
        let (c, d) = ev.d1(t);
        let v = ((c[0] - q[0]) * d[0] + (c[1] - q[1]) * d[1]) + (c[2] - q[2]) * d[2];
        v + v
    }

    /// Bisection on the sign of the squared-distance derivative over `[a, b]`, splitting at
    /// the golden section toward the end with the smaller slope magnitude.
    fn proj_bisect(ev: &mut EvalCache<'_, P>, q: [f64; 3], mut a: f64, mut b: f64) -> f64 {
        let eps = (POINT_TOLERANCE * POINT_TOLERANCE).max(1e-16);
        let mut ga = Self::proj_g(ev, q, a);
        let mut gb = Self::proj_g(ev, q, b);
        let thr = (if -ga > gb { -ga } else { gb }) * eps;
        let mut x = a;
        for _ in 0..PROJECTION_BISECTION_STEPS {
            x = if (gb - eps) > -ga {
                b * GOLDEN_SHORT + a * GOLDEN_LONG
            } else if -ga > (gb + eps) {
                b * GOLDEN_LONG + a * GOLDEN_SHORT
            } else {
                (a + b) * 0.5
            };
            let gx = Self::proj_g(ev, q, x);
            if thr > gx.abs() || eps > (b - a) {
                break;
            }
            if gx * ga > 0.0 {
                a = x;
                ga = gx;
            } else {
                b = x;
                gb = gx;
            }
        }
        x
    }

    /// The local minimum of the squared distance from `q` over `[a, b]`, starting from `x`.
    fn proj_solve(ev: &mut EvalCache<'_, P>, q: [f64; 3], a: f64, b: f64, x: f64) -> f64 {
        let eps = (POINT_TOLERANCE * POINT_TOLERANCE).max(1e-16);
        let (mut a, mut b, mut x) = (a, b, x);
        let fa = Self::proj_f(ev, q, a);
        let fb = Self::proj_f(ev, q, b);
        if x <= a || x >= b {
            x = if (fb - eps) > fa {
                b * GOLDEN_SHORT + a * GOLDEN_LONG
            } else if (fa - eps) > fb {
                a * GOLDEN_SHORT + b * GOLDEN_LONG
            } else {
                (b + a) * 0.5
            };
        }
        let fx = Self::proj_f(ev, q, x);
        if fx < fa - eps && fx < fb - eps {
            return Self::proj_bisect(ev, q, a, b);
        }
        if fx > fa - eps && fx > fb - eps {
            return if fb < fa { b } else { a };
        }
        let zero = |v: f64| if v.abs() < eps { 0.0 } else { v };
        let ga = zero(Self::proj_g(ev, q, a));
        let gb = zero(Self::proj_g(ev, q, b));
        let gx = zero(Self::proj_g(ev, q, x));
        if (fx + eps) > fa && (fb + eps) > fx {
            if gx >= 0.0 {
                if ga >= 0.0 {
                    return a;
                }
                b = x;
                Self::proj_bisect(ev, q, a, b)
            } else {
                let a0 = a;
                let r = Self::proj_bisect(ev, q, a, b);
                if Self::proj_f(ev, q, r) > fa { a0 } else { r }
            }
        } else if gx <= 0.0 {
            if gb <= 0.0 {
                return b;
            }
            a = x;
            Self::proj_bisect(ev, q, a, b)
        } else {
            let b0 = b;
            let r = Self::proj_bisect(ev, q, a, b);
            if Self::proj_f(ev, q, r) > fb { b0 } else { r }
        }
    }

    /// Fusion's `getParameterAtPoint`: the parameter of the curve point closest to `q`
    /// (Cartesian, `z = 0` in 2D). There is no distance limit.
    ///
    /// The best so far starts at the range start. Each knot span (spans narrower than a
    /// quarter of the point tolerance merge into the next) is stroked with the chord
    /// tolerance `width / 91`; when the stroke polyline comes within
    /// `2·step + 4·1e-10 + best` of `q`, a line search over the two stroke segments around
    /// the nearest polyline point refines it, and the result replaces the best when strictly
    /// closer. Ties keep the earlier parameter.
    #[must_use]
    pub fn closest_parameter(&self, q: P) -> f64 {
        let q = q.xyz();
        let tol = POINT_TOLERANCE;
        let r = self.parameter_range();
        let start = self.eval_at(r.start, 0)[0];
        let mut best_dist = {
            let (dx, dy, dz) = (q[0] - start[0], q[1] - start[1], q[2] - start[2]);
            (dx * dx + dy * dy + dz * dz).sqrt()
        };
        let mut best_t = r.start;
        let mut result_ev = EvalCache::new(self);
        let k = self.knots();
        let p = self.degree();
        let iend = k.len().saturating_sub(p);
        let mut i = p;
        let sq = |a: [f64; 3], b: [f64; 3]| {
            let mut s = 0.0;
            for c in 0..3 {
                s += (a[c] - b[c]) * (a[c] - b[c]);
            }
            s
        };
        let mut prm = Vec::new();
        let mut pts = Vec::new();
        while i < iend {
            let ta = k[i];
            while i < iend && !(k[i] - ta > tol * 0.25) {
                i += 1;
            }
            if i >= iend {
                break;
            }
            let tb = k[i];
            let step = (tb - ta) / PROJECTION_STEPS_PER_SPAN;
            prm.clear();
            pts.clear();
            let mut ev = EvalCache::new(self);
            Self::sample(&mut ev, ta, tb, step, &mut prm, &mut pts);
            let n = pts.len();
            let mut best2 = sq(q, pts[0]);
            let (mut seg, mut frac) = (0usize, 0.0f64);
            for s in 0..n - 1 {
                let mut e = [0.0; 3];
                let mut f = [0.0; 3];
                for c in 0..3 {
                    e[c] = pts[s + 1][c] - pts[s][c];
                    f[c] = q[c] - pts[s][c];
                }
                let (mut l, mut d, mut pa) = (0.0, 0.0, 0.0);
                for c in 0..3 {
                    l += e[c] * e[c];
                }
                for c in 0..3 {
                    d += e[c] * f[c];
                }
                for c in 0..3 {
                    pa += f[c] * f[c];
                }
                let (d2, fr) = if tol * tol < l {
                    if d > l {
                        continue;
                    } else if d >= 0.0 {
                        (pa - (d * d) / l, d / l)
                    } else {
                        (pa, 0.0)
                    }
                } else {
                    (sq(q, pts[s + 1]), 1.0)
                };
                if d2 < best2 {
                    best2 = d2;
                    seg = s;
                    frac = fr;
                }
            }
            if sq(q, pts[n - 1]) < best2 {
                best2 = sq(q, pts[n - 1]);
                seg = n - 2;
                frac = 1.0;
            }
            let poly = best2.max(0.0).sqrt();
            if !(poly < ((step + step) + tol * 4.0) + best_dist) {
                continue;
            }
            let x = (prm[seg + 1] - prm[seg]) * frac + prm[seg];
            let mut lo = if seg >= 1 { prm[seg - 1] } else { prm[seg] };
            let mut hi = if seg + 2 < n { prm[seg + 2] } else { prm[seg + 1] };
            if hi < lo {
                std::mem::swap(&mut lo, &mut hi);
            }
            let mut ev = EvalCache::new(self);
            let t = Self::proj_solve(&mut ev, q, lo, hi, x);
            let c = result_ev.point(t);
            let dist = crate::curve_length::distance(c, q);
            if dist < best_dist {
                best_dist = dist;
                best_t = t;
            }
        }
        best_t
    }
}

impl<P: ControlPoint> CurveEvaluator for NurbsCurve<P> {
    type Point = P;
    type Vector = P::Vector;

    #[inline]
    fn parameter_range(&self) -> Interval {
        NurbsCurve::parameter_range(self)
    }

    /// Point and derivatives at `t`. A parameter outside the range is accepted when the point
    /// there is within the point tolerance of the start or end point (a NaN parameter gives
    /// NaN values).
    ///
    /// # Errors
    /// [`EvalError::ParameterOutOfRange`] for other parameters.
    #[inline]
    fn evaluate(&self, t: f64, order: usize) -> Result<CurveDerivatives<P, P::Vector>, EvalError> {
        self.check(t)?;
        Ok(Self::to_derivatives(self.eval_at(t, order)))
    }

    fn parameter_at_point(&self, point: P) -> Result<f64, EvalError> {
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

    /// The first derivative itself (not normalised; zero where the curve stops).
    fn tangent(&self, t: f64) -> Result<P::Vector, EvalError> {
        self.check(t)?;
        Ok(P::vector_from_xyz(self.eval_at(t, 1)[1]))
    }

    /// Curvature direction and magnitude (see [`NurbsCurve::curvature_at`]); NaN where the
    /// first derivative is zero.
    fn curvature(&self, t: f64) -> Result<(P::Vector, f64), EvalError> {
        self.check(t)?;
        Ok(self.curvature_at(t))
    }

    fn length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        self.arc_length(from, to)
    }

    fn parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        self.parameter_at_arc_length(from, length)
    }

    fn strokes(
        &self,
        from: f64,
        to: f64,
        tolerance: f64,
        out: &mut Vec<P>,
    ) -> Result<(), EvalError> {
        self.stroke(from, to, tolerance, out)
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
        self.batch_row(params, out, 1, |c| P::vector_from_xyz(c[1]))
    }
}
