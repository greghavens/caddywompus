//! [`SurfaceEvaluator`] implementation for NURBS surfaces.

use cw_math::eval::{
    EvalError, PrincipalCurvatures, Singularities, SurfaceDerivatives, SurfaceEvaluator,
    check_batch,
};
use cw_math::{Interval, Point2, Point3, Vector3};

use crate::curve::POINT_TOLERANCE;
use crate::surface::{Axis, NurbsSurface};

/// Distance from a range end within which a parameter counts as on that end when it is
/// wrapped into a periodic direction.
const WRAP_SLACK: f64 = 1e-10;

/// Length below which a principal direction is left as computed.
const VECTOR_TOLERANCE: f64 = 1e-12;

/// Curvature reported when the first fundamental form vanishes along a direction.
const DEGENERATE_CURVATURE: f64 = 1e12;

#[inline]
fn v3(a: [f64; 3]) -> Vector3 {
    Vector3::new(a[0], a[1], a[2])
}

#[inline]
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// The side a parameter is evaluated from: `+1` (the span above) near the range start or
/// before the first knot, `-1` (the span below) everywhere else.
pub(crate) fn surface_side(axis: &Axis, t: f64) -> i32 {
    let r = axis.range();
    let mut side = 0;
    if t < r.start + WRAP_SLACK {
        side = 1;
    }
    if t > r.end - WRAP_SLACK {
        side = -1;
    }
    if side == 0 {
        side = if t < axis.ev_knots[0] + WRAP_SLACK {
            1
        } else {
            -1
        };
    }
    side
}

/// The evaluation span of `t` in `axis` for `side` (see [`surface_side`]).
///
/// The span `[kᵢ, kᵢ₊₁)` of nonzero length with `kᵢ <= t < kᵢ₊₁` is chosen (the last one at
/// or past the range end, the first one before the range start). Then, on side `-1`, a
/// parameter within `1e-10` above `kᵢ` moves to the nonzero span below, and on side `+1`
/// one within `1e-10` below `kᵢ₊₁` moves to the nonzero span above. So an interior knot and
/// the range end are evaluated from the span below them and the range start from the
/// first span.
pub(crate) fn surface_span(axis: &Axis, t: f64, side: i32) -> usize {
    let k = &axis.ev_knots;
    let (p, n) = (axis.degree, axis.count);
    let nonzero = |i: usize| k[i] < k[i + 1];
    let mut first = p;
    while first + 1 < n && !nonzero(first) {
        first += 1;
    }
    let mut last = n - 1;
    while last > first && !nonzero(last) {
        last -= 1;
    }
    let mut i = if t >= k[last + 1] {
        last
    } else if t < k[first] {
        first
    } else {
        (first..=last)
            .find(|&i| nonzero(i) && k[i] <= t && t < k[i + 1])
            .unwrap_or(last)
    };
    if side < 0 && t < k[i] + WRAP_SLACK && i > first {
        let mut j = i - 1;
        while j > first && !nonzero(j) {
            j -= 1;
        }
        i = j;
    } else if side > 0 && t > k[i + 1] - WRAP_SLACK && i < last {
        let mut j = i + 1;
        while j < last && !nonzero(j) {
            j += 1;
        }
        i = j;
    }
    i
}

/// `t` wrapped into a periodic direction's range: a parameter within `1e-10` of an end is
/// kept on that end's side, others move by whole periods; the range end itself maps to the
/// start.
fn wrap(axis: &Axis, t: f64) -> f64 {
    let Some(period) = axis.period() else {
        return t;
    };
    if !(period > 0.0) || !t.is_finite() {
        return t;
    }
    let r = axis.range();
    let (lo, hi) = (r.start, r.end);
    let (lo2, hi2) = if t < lo + WRAP_SLACK {
        (lo - WRAP_SLACK, hi - WRAP_SLACK)
    } else if t > hi - WRAP_SLACK {
        (lo + WRAP_SLACK, hi + WRAP_SLACK)
    } else {
        (lo, hi)
    };
    let mut t = t;
    if t > hi2 {
        t -= period;
        if t > hi2 {
            t -= ((t - hi2) / period).ceil() * period;
        }
    }
    if t < lo2 {
        t += period;
        if t < lo2 {
            t += ((lo2 - t) / period).ceil() * period;
        }
    }
    if t >= hi2 {
        t -= period;
    }
    t
}

impl NurbsSurface {
    /// Cartesian derivatives `S[k][l]` (∂^(k+l)/∂u^k ∂v^l, `k + l <= order`) at `(u, v)`.
    /// A periodic direction wraps its parameter; other parameters outside the range
    /// extrapolate the end span. The empty surface evaluates to zero.
    pub(crate) fn eval_uv(&self, u: f64, v: f64, order: usize) -> [[[f64; 3]; 4]; 4] {
        if self.empty {
            return [[[0.0; 3]; 4]; 4];
        }
        let (side_u, side_v) = (surface_side(&self.u, u), surface_side(&self.v, v));
        let (u, v) = (wrap(&self.u, u), wrap(&self.v, v));
        let (su, sv) = (
            surface_span(&self.u, u, side_u),
            surface_span(&self.v, v, side_v),
        );
        let h = crate::eval::surface_hders(
            self.u.degree,
            self.v.degree,
            &self.u.ev_knots,
            &self.v.ev_knots,
            &self.hw,
            self.v.count,
            su,
            sv,
            u,
            v,
            order,
        );
        crate::eval::rational_surface_ders(&h, order, self.rational)
    }

    fn to_derivatives(s: [[[f64; 3]; 4]; 4]) -> SurfaceDerivatives {
        SurfaceDerivatives {
            point: Point3::new(s[0][0][0], s[0][0][1], s[0][0][2]),
            du: v3(s[1][0]),
            dv: v3(s[0][1]),
            duu: v3(s[2][0]),
            duv: v3(s[1][1]),
            dvv: v3(s[0][2]),
            duuu: v3(s[3][0]),
            duuv: v3(s[2][1]),
            duvv: v3(s[1][2]),
            dvvv: v3(s[0][3]),
        }
    }

    /// The unit normal `(Su × Sv) / |Su × Sv|`, zero where `|Su × Sv|² < 1e-20`.
    fn normal_from(su: [f64; 3], sv: [f64; 3]) -> [f64; 3] {
        let c = cross(su, sv);
        let l2 = dot(c, c);
        if l2 >= 1e-20 {
            let l = l2.sqrt();
            [c[0] / l, c[1] / l, c[2] / l]
        } else {
            [0.0; 3]
        }
    }

    /// `c` with each component divided by `l`, with no length threshold: the limit-normal
    /// path takes the direction of an `Su × Sv` far below the plain normal's cutoff.
    fn divided(c: [f64; 3], l: f64) -> [f64; 3] {
        [c[0] / l, c[1] / l, c[2] / l]
    }

    /// The reported unit normal: [`normal_at`](Self::normal_at), negated when a transform
    /// reversed the surface's sense.
    fn oriented_normal(&self, u: f64, v: f64, d: &[[[f64; 3]; 4]; 4]) -> [f64; 3] {
        let n = self.normal_at(u, v, d);
        if self.normal_flip {
            [-n[0], -n[1], -n[2]]
        } else {
            n
        }
    }

    /// The unit normal at `(u, v)` before any transform reversal.
    ///
    /// `unit(Su × Sv)` unless `|Su × Sv|² < 1e-20`. Then, with `T` the square root of the
    /// largest `|Su × Sv|²` at the diagonal fractions 0.2, 0.5 and 0.8 of the ranges (at
    /// least `1e-11`) and "acceptable" meaning above `1e-9·T`, the normal is the limit from
    /// the nearest collapsed boundary: in a frame running along (`r`) and across (`s`) that
    /// boundary, `M = Pr × Ps` and its derivatives classify the point as regular
    /// (`unit(Su × Sv)`), first order (`±unit(Ms)`), second order (`unit(Mss)`) or
    /// undefined (zero).
    fn normal_at(&self, u: f64, v: f64, d: &[[[f64; 3]; 4]; 4]) -> [f64; 3] {
        let c = cross(d[1][0], d[0][1]);
        let c2 = dot(c, c);
        if c2 >= 1e-20 {
            return Self::normal_from(d[1][0], d[0][1]);
        }
        let (ru, rv) = (self.u.range(), self.v.range());
        let mut typ2: f64 = 1e-11;
        for f in [0.2, 0.5, 0.8] {
            let e = self.eval_uv(
                ru.start + f * (ru.end - ru.start),
                rv.start + f * (rv.end - rv.start),
                1,
            );
            let x = cross(e[1][0], e[0][1]);
            typ2 = typ2.max(dot(x, x));
        }
        let typ = typ2.sqrt();
        let acc = |x: f64| x > 1e-9 * typ;
        if c2.sqrt() > 1e-9 * typ {
            return Self::divided(c, c2.sqrt());
        }
        // Candidate boundaries: (is a U boundary, at the high end, distance).
        let (u_hi, du) = if (ru.end - u).abs() <= (ru.start - u).abs() {
            (true, (ru.end - u).abs())
        } else {
            (false, (ru.start - u).abs())
        };
        let (v_hi, dv) = if (rv.end - v).abs() <= (rv.start - v).abs() {
            (true, (rv.end - v).abs())
        } else {
            (false, (rv.start - v).abs())
        };
        let mut cands = [(true, u_hi), (false, v_hi)];
        if dv < du {
            cands.swap(0, 1);
        }
        let collapsed = |(is_u, hi): (bool, bool)| {
            let dir = if is_u {
                crate::surface::Direction::U
            } else {
                crate::surface::Direction::V
            };
            self.row_collapsed(dir, hi)
        };
        let neg = |a: [f64; 3]| [-a[0], -a[1], -a[2]];
        let frame = |(is_u, _): (bool, bool)| {
            if is_u {
                // Along V, across −U.
                [
                    d[0][1],
                    neg(d[1][0]),
                    d[0][2],
                    neg(d[1][1]),
                    d[2][0],
                    d[0][3],
                    neg(d[1][2]),
                    d[2][1],
                    neg(d[3][0]),
                ]
            } else {
                [
                    d[1][0], d[0][1], d[2][0], d[1][1], d[0][2], d[3][0], d[2][1], d[1][2], d[0][3],
                ]
            }
        };
        let chosen = if collapsed(cands[0]) {
            cands[0]
        } else if collapsed(cands[1]) {
            cands[1]
        } else {
            // Neither is collapsed: the first when its squared derivative along it is
            // strictly smaller, otherwise (ties included) the second.
            let along = |b| {
                let f = frame(b);
                dot(f[0], f[0])
            };
            if along(cands[0]) < along(cands[1]) {
                cands[0]
            } else {
                cands[1]
            }
        };
        let (is_u, hi) = chosen;
        let [pr, ps, prr, prs, pss, prrr, prrs, prss, psss] = frame(chosen);
        let _ = prrr;
        let flag = if is_u { hi } else { !hi };
        let (r, half) = if is_u {
            (v - rv.start, (rv.end - rv.start) * 0.5)
        } else {
            (u - ru.start, (ru.end - ru.start) * 0.5)
        };
        let add = |a: [f64; 3], b: [f64; 3]| [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
        let twice = |a: [f64; 3]| [2.0 * a[0], 2.0 * a[1], 2.0 * a[2]];
        let len = |a: [f64; 3]| dot(a, a).sqrt();
        let m = cross(pr, ps);
        let mr = add(cross(prr, ps), cross(pr, prs));
        let ms = add(cross(prs, ps), cross(pr, pss));
        let mrr = add(
            add(twice(cross(prr, prs)), cross(prrr, ps)),
            cross(pr, prrs),
        );
        let mrs = add(add(cross(pr, prss), cross(prr, pss)), cross(prrs, ps));
        let mss = add(
            add(twice(cross(prs, pss)), cross(pr, psss)),
            cross(prss, ps),
        );
        let (m0, lr, ls) = (len(m), len(mr), len(ms));
        let (lrr, lrs, lss) = (len(mrr), len(mrs), len(mss));
        let k = lrr.max(lrs).max(lss);
        let q = typ.sqrt();
        let unit = |a: [f64; 3], l: f64| [a[0] / l, a[1] / l, a[2] / l];
        let first = || {
            if flag {
                unit(ms, ls)
            } else {
                unit(neg(ms), ls)
            }
        };
        let second = || {
            if acc(dot(ps, ps)) {
                unit(mss, lss)
            } else {
                [0.0; 3]
            }
        };
        let regular = || Self::divided(c, c2.sqrt());
        let step_s = || {
            let pok = acc(dot(pr, pr)) && acc(dot(ps, ps));
            if pok && acc(ls) && acc(lr) {
                let mut a = unit(mr, lr);
                let mut b = unit(ms, ls);
                if r < half {
                    a = neg(a);
                }
                if flag {
                    b = neg(b);
                }
                let ab = dot(a, b);
                let (a2, b2) = (dot(a, a), dot(b, b));
                let x = cross(a, b);
                if ab >= 0.0 && 0.999 * a2 * b2 <= ab * ab && dot(x, x) <= 1e-20 * a2 * b2 {
                    return first();
                }
            }
            if m0 > 0.0 && pok {
                regular()
            } else if m0 < ls && 2e-8 * lss < ls {
                first()
            } else if lss <= m0 {
                [0.0; 3]
            } else {
                second()
            }
        };
        if acc(100.0 * m0) && m0 > 2e-8 * q * lr.max(ls) {
            regular()
        } else if acc(0.01 * lr) && lr > 2e-8 * ls {
            step_s()
        } else if acc(0.01 * ls) || ((acc(ls) || acc(lr)) && 2e-8 * q * k < ls) {
            first()
        } else if lrr > 2e-8 * lss || lrs > 2e-8 * lss || !acc(lss) {
            step_s()
        } else {
            second()
        }
    }

    /// The principal curvatures at `(u, v)`.
    ///
    /// With `A₀ = Su`, `A₁ = Suu`, the forms are `E = A₀·A₀`, `F = A₀·A₁`, `G = A₁·A₁`,
    /// `L = n·Sv`, `M = n·Suv`, `N = n·Svv`. The quadratic `a x² + b x y + c y²` with
    /// `a = N·F − M·G`, `b = N·E + G·L`, `c = M·E − L·F` gives two directions
    /// `α·A₀ + β·A₁`, each normalised when longer than `1e-12`, and the curvature along
    /// `(x, y)` is `−(M x² + 2L x y + N y²) / (E x² + 2F x y + G y²)` (`±1e12` when the
    /// denominator is zero). The larger curvature's direction is reported with both values;
    /// when the first is not the larger, both reported values are the second.
    fn curvature_at(&self, u: f64, v: f64) -> PrincipalCurvatures {
        let s = self.eval_uv(u, v, 3);
        let (a0, a1, a2, a3, a4) = (s[1][0], s[2][0], s[0][1], s[0][2], s[1][1]);
        let n = self.oriented_normal(u, v, &s);
        let e = dot(a0, a0);
        let f = dot(a0, a1);
        let g = dot(a1, a1);
        let l = dot(n, a2);
        let m = dot(n, a4);
        let nn = dot(n, a3);
        let a = nn * f - m * g;
        let b = nn * e + g * l;
        let c = m * e - l * f;
        let sq = (b * b - 4.0 * a * c).abs().sqrt();
        let (p, q) = (b - sq, b + sq);
        let ((alpha, beta), (mut gamma, mut delta)) = if q.abs() >= p.abs() {
            ((-2.0 * a, q), (q, -2.0 * c))
        } else {
            ((p, -2.0 * c), (-2.0 * a, p))
        };
        if delta * alpha - gamma * beta < 0.0 {
            gamma = -gamma;
            delta = -delta;
        }
        let dir = |x: f64, y: f64| {
            let d = [
                x * a0[0] + y * a1[0],
                x * a0[1] + y * a1[1],
                x * a0[2] + y * a1[2],
            ];
            let len = dot(d, d).sqrt();
            if len > VECTOR_TOLERANCE {
                let inv = 1.0 / len;
                [d[0] * inv, d[1] * inv, d[2] * inv]
            } else {
                d
            }
        };
        let k = |x: f64, y: f64| {
            let num = m * x * x + 2.0 * l * x * y + nn * y * y;
            let den = e * x * x + 2.0 * f * x * y + g * y * y;
            if den == 0.0 {
                if num < 0.0 {
                    DEGENERATE_CURVATURE
                } else {
                    -DEGENERATE_CURVATURE
                }
            } else {
                -num / den
            }
        };
        let (k1, k2) = (k(alpha, beta), k(gamma, delta));
        if k1 >= k2 {
            PrincipalCurvatures {
                max_tangent: v3(dir(alpha, beta)),
                max_curvature: k1,
                min_curvature: k2,
            }
        } else {
            PrincipalCurvatures {
                max_tangent: v3(dir(gamma, delta)),
                max_curvature: k2,
                min_curvature: k2,
            }
        }
    }

    /// Parameters of the surface point closest to `q`, always inside the parameter range.
    #[must_use]
    pub fn closest_parameters(&self, q: Point3) -> Point2 {
        crate::surface_project::project(self, [q.x, q.y, q.z])
    }

    /// API `getParameterAtPoint`: the closest parameters when the surface point there is
    /// within the point tolerance of `q`.
    fn parameter_on_surface(&self, q: Point3) -> Option<Point2> {
        let uv = self.closest_parameters(q);
        let s = self.eval_uv(uv.x, uv.y, 0)[0][0];
        let d = [s[0] - q.x, s[1] - q.y, s[2] - q.z];
        (dot(d, d) <= POINT_TOLERANCE * POINT_TOLERANCE).then_some(uv)
    }
}

impl SurfaceEvaluator for NurbsSurface {
    #[inline]
    fn u_range(&self) -> Interval {
        NurbsSurface::u_range(self)
    }

    #[inline]
    fn v_range(&self) -> Interval {
        NurbsSurface::v_range(self)
    }

    /// Point and derivatives at `uv`. There is no range check: a periodic direction wraps,
    /// other parameters extrapolate.
    #[inline]
    fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
        Ok(Self::to_derivatives(self.eval_uv(uv.x, uv.y, order)))
    }

    /// # Errors
    /// [`EvalError::NoSolution`] when the closest surface point is farther than the point
    /// tolerance from `point`.
    fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError> {
        self.parameter_on_surface(point)
            .ok_or(EvalError::NoSolution)
    }

    #[inline]
    fn period_u(&self) -> Option<f64> {
        NurbsSurface::period_u(self)
    }

    #[inline]
    fn period_v(&self) -> Option<f64> {
        NurbsSurface::period_v(self)
    }

    fn is_closed_in_u(&self) -> bool {
        self.is_closed_u()
    }

    fn is_closed_in_v(&self) -> bool {
        self.is_closed_v()
    }

    fn singularities_u(&self) -> Singularities {
        Singularities::NONE
    }

    fn singularities_v(&self) -> Singularities {
        Singularities::NONE
    }

    /// The unit normal (zero where the partial derivatives are parallel or vanish), negated
    /// when a transform reversed it.
    fn normal_at_parameter(&self, uv: Point2) -> Result<Vector3, EvalError> {
        let s = self.eval_uv(uv.x, uv.y, 3);
        Ok(v3(self.oriented_normal(uv.x, uv.y, &s)))
    }

    /// The normal at the closest parameters, with no distance check.
    fn normal_at_point(&self, point: Point3) -> Result<Vector3, EvalError> {
        let uv = self.closest_parameters(point);
        self.normal_at_parameter(uv)
    }

    fn curvature(&self, uv: Point2) -> Result<PrincipalCurvatures, EvalError> {
        Ok(self.curvature_at(uv.x, uv.y))
    }

    /// The plural parameter query reports `(0, 0)` for every point without consulting
    /// the surface.
    fn parameters_at_points(&self, points: &[Point3], out: &mut [Point2]) -> Result<(), EvalError> {
        check_batch(points.len(), out.len())?;
        for o in out.iter_mut() {
            *o = Point2::new(0.0, 0.0);
        }
        Ok(())
    }
}
