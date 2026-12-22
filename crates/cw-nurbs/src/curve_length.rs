//! Arc length, parameter at arc length and stroking of NURBS curves.
//!
//! All three evaluate the curve through an [`EvalCache`] created for the call, so values
//! repeat the same arithmetic wherever the curve is evaluated the same way.

use cw_math::eval::EvalError;

use crate::curve::{KNOT_TOLERANCE, NurbsCurve, POINT_TOLERANCE};
use crate::point::ControlPoint;
use crate::power::SpanPoly;

/// Deepest recursion level of the stroke sampler.
pub const STROKE_MAX_DEPTH: u32 = 20;

/// Narrowest parameter interval the stroke sampler still splits.
pub const STROKE_MIN_WIDTH: f64 = 1e-9;

/// Fractions of the two extra samples the stroke sampler compares against its chord.
const STROKE_NEAR: f64 = 0.31026371807130004;
const STROKE_FAR: f64 = 0.6897362819287;

/// Last row (counted from 0) of the Romberg table.
const ROMBERG_MAX_ROW: usize = 19;

/// Newton steps of the parameter-at-length solver before it bisects.
const AT_LENGTH_NEWTON_STEPS: usize = 24;

/// An evaluation object: one curve evaluated for the duration of one call through its own
/// cached span in power form (see [`SpanPoly::point_d1`]).
pub(crate) struct EvalCache<'a, P: ControlPoint> {
    curve: &'a NurbsCurve<P>,
    poly: SpanPoly,
}

impl<'a, P: ControlPoint> EvalCache<'a, P> {
    /// A fresh evaluation object.
    pub(crate) fn new(curve: &'a NurbsCurve<P>) -> Self {
        Self {
            curve,
            poly: SpanPoly::default(),
        }
    }

    /// Point at `t`.
    pub(crate) fn point(&mut self, t: f64) -> [f64; 3] {
        self.poly.point_d1(self.curve, t).0
    }

    /// Point and first derivative at `t`.
    pub(crate) fn d1(&mut self, t: f64) -> ([f64; 3], [f64; 3]) {
        self.poly.point_d1(self.curve, t)
    }

    /// Speed `√(x′² + y′² + z′²)` at `t`.
    fn speed(&mut self, t: f64) -> f64 {
        let d = self.d1(t).1;
        (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
    }
}

/// Distance `√(dy² + dx² + dz²)` between two points.
#[inline]
pub(crate) fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    (dy * dy + dx * dx + dz * dz).sqrt()
}

/// Romberg integration of `f` over `[a, b]` with absolute tolerance `tol`.
///
/// Row 0 is the trapezoid `(f(b) + f(a))·(h/2)`; row `k` adds `2^(k−1)` midpoints and
/// extrapolates `R[k][j] = (4^j·R[k][j−1] − R[k−1][j−1]) / (4^j − 1)`. From row 2 on the
/// result is returned when `|R[k][k] − R[k][k−1]| < tol`; when row 19 still misses it the
/// integral is taken as 0.
fn romberg(mut f: impl FnMut(f64) -> f64, a: f64, b: f64, tol: f64) -> f64 {
    let mut h = b - a;
    let fb = f(b);
    let fa = f(a);
    let mut prev = vec![(fb + fa) * (h * 0.5)];
    for k in 1..=ROMBERG_MAX_ROW {
        let n = 1usize << (k - 1);
        let mut s = 0.0;
        for i in 1..=n {
            s += f((i as f64 - 0.5) * h + a);
        }
        let mut row = Vec::with_capacity(k + 1);
        row.push((s * h + prev[0]) * 0.5);
        let mut four = 1.0;
        for j in 1..=k {
            four *= 4.0;
            row.push((four * row[j - 1] - prev[j - 1]) / (four - 1.0));
        }
        if k >= 2 && (row[k] - row[k - 1]).abs() < tol {
            return row[k];
        }
        h *= 0.5;
        prev = row;
    }
    0.0
}

impl<P: ControlPoint> NurbsCurve<P> {
    /// Fusion's on-curve parameter check for the length and stroke calls.
    fn check_on_curve(&self, t: f64) -> Result<(), EvalError> {
        if self.accepts_parameter(t) {
            Ok(())
        } else {
            Err(EvalError::ParameterOutOfRange { parameter: t })
        }
    }

    /// Arc length from `from` to `to` (negative when `to < from`), integrated with absolute
    /// tolerance `tol`.
    ///
    /// The knot spans `[Kᵢ, Kᵢ₊₁]` at least [`KNOT_TOLERANCE`] wide that meet
    /// `[min(from, to), max(from, to)]` are integrated in knot order by [`romberg`] over
    /// their overlap with it. The piece ending at the curve's last knot when the upper bound
    /// is there stops [`KNOT_TOLERANCE`] short and adds the speed there times that width.
    /// Parameters outside the knots contribute nothing.
    pub(crate) fn length_with(&self, from: f64, to: f64, tol: f64) -> f64 {
        let (lo, hi) = if to < from { (to, from) } else { (from, to) };
        let k = self.knots();
        if k.len() < 2 {
            return 0.0;
        }
        let last = k[k.len() - 1];
        let mut ev = EvalCache::new(self);
        let mut total = 0.0;
        for i in 0..k.len() - 1 {
            if !(k[i + 1] - k[i] >= KNOT_TOLERANCE && lo <= k[i + 1]) {
                continue;
            }
            if hi < k[i] {
                break;
            }
            let a = k[i].max(lo);
            let b = k[i + 1].min(hi);
            let piece = if (last - hi).abs() < KNOT_TOLERANCE && (b - hi).abs() < KNOT_TOLERANCE {
                let end = b - KNOT_TOLERANCE;
                let r = romberg(|t| ev.speed(t), a, end, tol);
                r + ev.speed(end) * KNOT_TOLERANCE
            } else {
                romberg(|t| ev.speed(t), a, b, tol)
            };
            total += piece;
        }
        let total = total.abs();
        if to < from { -total } else { total }
    }

    /// Fusion's `getLengthAtParameter`-style arc length between two parameters on the curve.
    pub(crate) fn arc_length(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        self.check_on_curve(from)?;
        self.check_on_curve(to)?;
        Ok(self.length_with(from, to, POINT_TOLERANCE))
    }

    /// Fusion's `getParameterAtLength`.
    ///
    /// A 2D curve returns its end when the length past `from` is shorter than `length`, and
    /// its start when `length` is below the (non-positive) length back to the start; other
    /// requests, and every 3D request, go to the solver (see
    /// [`solve_at_length`](Self::solve_at_length)).
    pub(crate) fn parameter_at_arc_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        self.check_on_curve(from)?;
        let r = self.parameter_range();
        if P::DIM == 2 {
            if self.length_with(from, r.end, POINT_TOLERANCE) < length {
                return Ok(r.end);
            }
            if length < self.length_with(from, r.start, POINT_TOLERANCE) {
                return Ok(r.start);
            }
        }
        Ok(self.solve_at_length(from, length))
    }

    /// The parameter `length` along the curve from `from`, by Newton steps on the arc length
    /// with bisection.
    ///
    /// The bracket is the parameter range (`[from, from + period]` on a periodic curve).
    /// When the length to its end differs from `length` by less than [`POINT_TOLERANCE`] the
    /// end is returned, when it falls short by more the result is `0`. Otherwise up to 24
    /// Newton steps are taken from `from` (clamped into the bracket; three clamps end
    /// them), then the bracket is bisected on the sign of the remaining length, the Newton
    /// steps resuming after each bisection, until the bracket is narrower than the length
    /// resolution `length(bracket)·tol / width`.
    pub(crate) fn solve_at_length(&self, from: f64, length: f64) -> f64 {
        let tol = POINT_TOLERANCE;
        let r = self.parameter_range();
        let (mut lo, mut hi) = match self.period() {
            Some(period) => (from, from + period),
            None => (r.start, r.end),
        };
        let d = self.length_with(from, hi, tol) - length;
        if !(tol <= d) {
            return if d > -tol { hi } else { 0.0 };
        }
        let mut rem = -length;
        let mut t = from;
        let mut minw = 0.0;
        if hi - lo < 0.0 {
            return hi;
        }
        let mut ev = EvalCache::new(self);
        loop {
            let mut clamps = 0;
            let width = hi - lo;
            for _ in 0..AT_LENGTH_NEWTON_STEPS {
                if tol > rem.abs() {
                    return t;
                }
                let old = t;
                let sp = ev.speed(t);
                if tol > width * sp {
                    break;
                }
                let tn = t - rem / sp;
                if lo > tn {
                    t = lo;
                    clamps += 1;
                } else {
                    t = tn;
                }
                if t > hi {
                    t = hi;
                    clamps += 1;
                }
                if clamps > 2 {
                    t = old;
                    break;
                }
                if t >= old {
                    rem += self.length_with(old, t, tol);
                } else {
                    rem -= self.length_with(t, old, tol);
                }
            }
            let mid = (hi + lo) * 0.5;
            if minw == 0.0 {
                let total = self.length_with(lo, hi, 0.1);
                minw = if width > tol { (total * tol) / width } else { tol };
            }
            if minw > width {
                return t;
            }
            if mid >= t {
                rem += self.length_with(t, mid, tol);
            } else {
                rem -= self.length_with(mid, t, tol);
            }
            t = mid;
            if rem >= 0.0 {
                hi = mid;
            } else {
                lo = mid;
            }
            if !((hi - lo) >= minw) {
                return hi;
            }
        }
    }

    /// Samples `[from, to]` into `prm` / `pts` with the stroke sampler (see
    /// [`stroke`](Self::stroke)), evaluating through `ev`.
    pub(crate) fn sample(
        ev: &mut EvalCache<'_, P>,
        from: f64,
        to: f64,
        tol: f64,
        prm: &mut Vec<f64>,
        pts: &mut Vec<[f64; 3]>,
    ) {
        let a = ev.point(from);
        let b = ev.point(to);
        prm.push(from);
        pts.push(a);
        Self::sample_rec(ev, from, to, a, b, tol, 1, prm, pts);
        prm.push(to);
        pts.push(b);
    }

    #[allow(clippy::too_many_arguments)]
    fn sample_rec(
        ev: &mut EvalCache<'_, P>,
        a: f64,
        b: f64,
        pa: [f64; 3],
        pb: [f64; 3],
        tol: f64,
        depth: u32,
        prm: &mut Vec<f64>,
        pts: &mut Vec<[f64; 3]>,
    ) {
        if depth > STROKE_MAX_DEPTH || STROKE_MIN_WIDTH > b - a {
            return;
        }
        let m = (b + a) * 0.5;
        let pm = ev.point(m);
        let mid = [
            (pa[0] + pb[0]) * 0.5,
            (pa[1] + pb[1]) * 0.5,
            (pa[2] + pb[2]) * 0.5,
        ];
        let mut flat = distance(pm, mid) < tol;
        if flat {
            let t2 = b * STROKE_NEAR + a * STROKE_FAR;
            let c2 = ev.point(t2);
            let q2 = [
                (pa[0] - pb[0]) * STROKE_FAR + pb[0],
                (pa[1] - pb[1]) * STROKE_FAR + pb[1],
                (pa[2] - pb[2]) * STROKE_FAR + pb[2],
            ];
            flat = distance(c2, q2) < tol;
        }
        if flat {
            let t3 = a * STROKE_NEAR + b * STROKE_FAR;
            let c3 = ev.point(t3);
            let q3 = [
                (pb[0] - pa[0]) * STROKE_FAR + pa[0],
                (pb[1] - pa[1]) * STROKE_FAR + pa[1],
                (pb[2] - pa[2]) * STROKE_FAR + pa[2],
            ];
            flat = distance(c3, q3) < tol;
        }
        if flat {
            return;
        }
        Self::sample_rec(ev, a, m, pa, pm, tol, depth + 1, prm, pts);
        prm.push(m);
        pts.push(pm);
        Self::sample_rec(ev, m, b, pm, pb, tol, depth + 1, prm, pts);
    }

    /// Fusion's `getStrokes`: a polyline from `from` to `to`.
    ///
    /// The interval is bisected recursively (at most 20 levels, never below a width of
    /// `1e-9`). A part is kept as one chord when the curve point at its middle and at the
    /// fractions 0.31026… from either end lie strictly within `tolerance` of the matching
    /// points of the chord; otherwise it is split at its middle. The points are the start,
    /// the split points in parameter order and the end.
    pub(crate) fn stroke(
        &self,
        from: f64,
        to: f64,
        tolerance: f64,
        out: &mut Vec<P>,
    ) -> Result<(), EvalError> {
        self.check_on_curve(from)?;
        self.check_on_curve(to)?;
        let mut ev = EvalCache::new(self);
        let mut prm = Vec::new();
        let mut pts = Vec::new();
        Self::sample(&mut ev, from, to, tolerance, &mut prm, &mut pts);
        out.clear();
        out.extend(pts.into_iter().map(P::from_xyz));
        Ok(())
    }
}
