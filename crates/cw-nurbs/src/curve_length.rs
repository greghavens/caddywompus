//! Knot-aware arc length, inverse arc length and certified stroking for NURBS curves.
//!
//! All three walk the curve piece by piece, a piece being the part between two consecutive
//! distinct knots (repeating with the period on a periodic curve), so the integrand or the
//! polynomial being approximated is smooth inside each piece:
//!
//! - Arc length integrates the speed over each piece. On a rational curve a piece is further
//!   bisected until its weights vary by at most a factor of 2, because a strongly varying
//!   weight concentrates the speed in a small part of the piece where quadrature nodes can miss
//!   it.
//! - The inverse (parameter at a given length) accumulates whole pieces and solves inside the
//!   piece that holds the target, so a short piece that carries most of the length is never
//!   skipped.
//! - Stroking extracts each piece's Bézier control points and bisects them until every control
//!   point lies within the tolerance of the chord. The curve lies in the convex hull of those
//!   points (positive weights) and distance to a segment is convex, so this certifies the
//!   chord deviation instead of estimating it from samples.

use cw_math::EuclideanVector;
use cw_math::eval::numeric::{ARC_LENGTH_TOLERANCE, STROKES_MAX_DEPTH, integrate_speed};
use cw_math::eval::{CurveEvaluator, EvalError, check_parameter};

use crate::basis::{MAX_ORDER, find_span};
use crate::curve::NurbsCurve;
use crate::point::{ControlPoint, Homogeneous, blend};

/// Largest ratio between the largest and smallest Bézier weight of a rational piece that is
/// integrated directly; pieces with more weight variation are bisected first.
const WEIGHT_RATIO_FOR_QUADRATURE: f64 = 2.0;

/// Maximum bisection depth used to bring a rational piece's weight ratio down.
const WEIGHT_SPLIT_MAX_DEPTH: u32 = 64;

/// Bézier control points of one polynomial piece: up to `MAX_ORDER` homogeneous points.
type Bezier = [Homogeneous; MAX_ORDER];

/// Cartesian coordinates of a homogeneous point.
#[inline]
fn cart(h: Homogeneous) -> [f64; 3] {
    [h[0] / h[3], h[1] / h[3], h[2] / h[3]]
}

/// Distance from `p` to the segment `[a, b]`.
fn distance_to_segment(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let len2: f64 = ab.iter().map(|x| x * x).sum();
    let t = if len2 > 0.0 {
        ((0..3).map(|i| ap[i] * ab[i]).sum::<f64>() / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (0..3)
        .map(|i| (ap[i] - ab[i] * t).powi(2))
        .sum::<f64>()
        .sqrt()
}

/// Splits a degree-`p` Bézier curve at its parameter midpoint (de Casteljau).
fn split_half(b: &Bezier, p: usize) -> (Bezier, Bezier) {
    let mut left = [[0.0; 4]; MAX_ORDER];
    let mut right = [[0.0; 4]; MAX_ORDER];
    let mut w = *b;
    for r in 0..=p {
        left[r] = w[0];
        right[p - r] = w[p - r];
        for j in 0..p - r {
            w[j] = blend(0.5, w[j + 1], w[j]);
        }
    }
    (left, right)
}

impl<P: ControlPoint> NurbsCurve<P> {
    /// The next breakpoint (distinct knot value of the parameter range, repeated with the
    /// period on a periodic curve) strictly beyond `x` in direction `dir` (`+1` or `−1`), or
    /// an infinite value past the end of a non-periodic curve.
    fn next_breakpoint(&self, x: f64, dir: f64) -> f64 {
        let p = self.degree();
        let n = self.control_point_count();
        let knots = &self.knots()[p..=n];
        let after = |y: f64| {
            let i = knots.partition_point(|&k| k <= y);
            knots.get(i).copied()
        };
        let before = |y: f64| {
            let i = knots.partition_point(|&k| k < y);
            (i > 0).then(|| knots[i - 1])
        };
        let Some(period) = self.period() else {
            let found = if dir > 0.0 { after(x) } else { before(x) };
            return found.unwrap_or(f64::INFINITY * dir);
        };
        let a = knots[0];
        let mut shift = ((x - a) / period).floor() * period;
        let mut y = x - shift;
        for _ in 0..=2 * knots.len() {
            let found = if dir > 0.0 { after(y) } else { before(y) };
            match found {
                Some(k) => {
                    let c = k + shift;
                    if (c - x) * dir > 0.0 {
                        return c;
                    }
                    // Rounding put the shifted knot back on `x`: step past it.
                    y = k;
                }
                None => {
                    // Past the end of the principal knots: continue in the adjacent period.
                    shift += dir * period;
                    y -= dir * period;
                }
            }
        }
        x + dir * period
    }

    /// The knot span and range-mapped ends of the piece `[a, b]` (inside one piece).
    fn piece_span(&self, a: f64, b: f64) -> (usize, f64, f64) {
        let mid = 0.5 * (a + b);
        let mm = self.map_parameter(mid);
        let shift = mid - mm;
        let span = find_span(self.degree(), self.knots(), self.control_point_count(), mm);
        let k = self.knots();
        let lo = (a - shift).clamp(k[span], k[span + 1]);
        let hi = (b - shift).clamp(k[span], k[span + 1]);
        (span, lo, hi)
    }

    /// Bézier control points of the polynomial piece of `span` restricted to `[a, b]` (both
    /// inside the span), by blossoming: point `i` is the blossom at `a` (`degree − i` times)
    /// and `b` (`i` times).
    fn bezier(&self, span: usize, a: f64, b: f64) -> Bezier {
        let p = self.degree();
        let knots = self.knots();
        let cps = self.homogeneous_points();
        let mut out = [[0.0; 4]; MAX_ORDER];
        let mut d = [[0.0; 4]; MAX_ORDER];
        for (i, o) in out.iter_mut().enumerate().take(p + 1) {
            d[..=p].copy_from_slice(&cps[span - p..=span]);
            for r in 1..=p {
                let x = if r <= p - i { a } else { b };
                for j in (r..=p).rev() {
                    let lo = knots[span - p + j];
                    let hi = knots[span + 1 + j - r];
                    let alpha = (x - lo) / (hi - lo);
                    d[j] = blend(alpha, d[j], d[j - 1]);
                }
            }
            *o = d[p];
        }
        out
    }

    /// Arc length of `[a, b]` (`a <= b`) inside one piece.
    fn piece_length(&self, a: f64, b: f64) -> Result<f64, EvalError> {
        if self.weights().is_some() {
            self.rational_piece_length(a, b, 0)
        } else {
            integrate_speed(self, a, b)
        }
    }

    fn rational_piece_length(&self, a: f64, b: f64, depth: u32) -> Result<f64, EvalError> {
        if depth < WEIGHT_SPLIT_MAX_DEPTH && b > a {
            let (span, lo, hi) = self.piece_span(a, b);
            let bz = self.bezier(span, lo, hi);
            let (mut wmin, mut wmax) = (f64::INFINITY, 0.0f64);
            for h in &bz[..=self.degree()] {
                wmin = wmin.min(h[3]);
                wmax = wmax.max(h[3]);
            }
            let m = 0.5 * (a + b);
            if wmax > WEIGHT_RATIO_FOR_QUADRATURE * wmin && m > a && m < b {
                return Ok(self.rational_piece_length(a, m, depth + 1)?
                    + self.rational_piece_length(m, b, depth + 1)?);
            }
        }
        integrate_speed(self, a, b)
    }

    /// Arc length from `lo` to `hi` (`lo <= hi`), piece by piece.
    fn length_walk(&self, lo: f64, hi: f64) -> Result<f64, EvalError> {
        let mut total = 0.0;
        let mut x = lo;
        while x < hi {
            let next = self.next_breakpoint(x, 1.0).min(hi);
            total += self.piece_length(x, next)?;
            x = next;
        }
        Ok(total)
    }

    /// Knot-aware arc length between two parameters (the order does not matter). Whole
    /// periods of a periodic curve are counted with one period's length.
    pub(crate) fn arc_length(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        let range = self.parameter_range();
        check_parameter(range, self.period(), from)?;
        check_parameter(range, self.period(), to)?;
        let (lo, hi) = if from <= to { (from, to) } else { (to, from) };
        if lo == hi {
            self.evaluate(lo, 0)?;
            return Ok(0.0);
        }
        if let Some(period) = self.period() {
            let whole = ((hi - lo) / period).floor();
            if whole >= 1.0 {
                let one = self.length_walk(range.start, range.end)?;
                let rest = self.length_walk(lo, (hi - whole * period).max(lo))?;
                return Ok(whole * one + rest);
            }
        }
        self.length_walk(lo, hi)
    }

    /// Solves `length(x, u) = target` for `u` between `x` and `end` (one piece, travelled in
    /// direction `dir`) by safeguarded Newton iteration on the accumulated length.
    fn solve_in_piece(
        &self,
        x: f64,
        end: f64,
        dir: f64,
        target: f64,
        piece: f64,
        tol: f64,
    ) -> Result<f64, EvalError> {
        // Work in the distance `s` from `x` along `dir`; g(s) = length(x, x + dir·s) − target.
        let (mut s_lo, mut s_hi) = (0.0, (end - x) * dir);
        let frac = if piece > 0.0 {
            (target / piece).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let mut s = s_hi * frac;
        let length = |a: f64, b: f64| -> Result<f64, EvalError> {
            let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
            self.piece_length(lo, hi)
        };
        let mut g = length(x, x + dir * s)? - target;
        for _ in 0..100 {
            if g.abs() <= tol {
                break;
            }
            if g < 0.0 {
                s_lo = s;
            } else {
                s_hi = s;
            }
            let speed = self.evaluate(x + dir * s, 1)?.d1.length();
            let mut next = if speed > 0.0 { s - g / speed } else { f64::NAN };
            if !(next > s_lo && next < s_hi) {
                next = 0.5 * (s_lo + s_hi);
            }
            if next == s || s_hi - s_lo <= f64::EPSILON * s_hi.abs().max(x.abs()).max(1.0) {
                break;
            }
            let step = length(x + dir * s, x + dir * next)?;
            g += if next > s { step } else { -step };
            s = next;
        }
        Ok(x + dir * s)
    }

    /// Knot-aware inverse arc length: the parameter reached by travelling `length` from
    /// `from` (negative lengths travel toward smaller parameters).
    pub(crate) fn parameter_at_arc_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        if !from.is_finite() || !length.is_finite() {
            return Err(EvalError::NonFinite);
        }
        self.evaluate(from, 0)?;
        if length == 0.0 {
            return Ok(from);
        }
        let dir = length.signum();
        let mut target = length.abs();
        let tol = ARC_LENGTH_TOLERANCE * target.max(1.0);
        let range = self.parameter_range();
        let mut x = from;
        if let Some(period) = self.period() {
            let one = self.length_walk(range.start, range.end)?;
            if one > 0.0 && target >= one {
                let whole = (target / one).floor();
                x += dir * whole * period;
                target -= whole * one;
                if target <= tol {
                    return Ok(x);
                }
            }
        }
        let bound = match self.period() {
            Some(_) => f64::INFINITY * dir,
            None if dir > 0.0 => range.end,
            None => range.start,
        };
        let mut travelled = 0.0;
        loop {
            if (bound - x) * dir <= 0.0 {
                if target - travelled <= tol {
                    return Ok(bound);
                }
                return Err(EvalError::ParameterOutOfRange { parameter: bound });
            }
            let next = if dir > 0.0 {
                self.next_breakpoint(x, dir).min(bound)
            } else {
                self.next_breakpoint(x, dir).max(bound)
            };
            let (lo, hi) = if x <= next { (x, next) } else { (next, x) };
            let piece = self.piece_length(lo, hi)?;
            if travelled + piece >= target - tol {
                return self.solve_in_piece(x, next, dir, target - travelled, piece, tol);
            }
            travelled += piece;
            x = next;
        }
    }

    /// Strokes one Bézier piece into `out` (its start is already there), bisecting until
    /// every control point lies within `tol` of the chord.
    fn stroke_bezier(&self, b: &Bezier, tol: f64, depth: u32, out: &mut Vec<P>) {
        let p = self.degree();
        let (c0, cp) = (cart(b[0]), cart(b[p]));
        let deviation = (1..p)
            .map(|i| distance_to_segment(cart(b[i]), c0, cp))
            .fold(0.0f64, f64::max);
        if deviation <= tol || depth >= STROKES_MAX_DEPTH {
            out.push(P::from_xyz(cp));
            return;
        }
        let (l, r) = split_half(b, p);
        self.stroke_bezier(&l, tol, depth + 1, out);
        self.stroke_bezier(&r, tol, depth + 1, out);
    }

    /// Polyline from `from` to `to` (either order) whose chords deviate from the curve by at
    /// most `tolerance`, certified per Bézier piece. `out` is cleared and receives both end
    /// points; a jump inside the range appears as a segment between its two sides.
    pub(crate) fn stroke(
        &self,
        from: f64,
        to: f64,
        tolerance: f64,
        out: &mut Vec<P>,
    ) -> Result<(), EvalError> {
        if tolerance.is_nan() || tolerance <= 0.0 {
            return Err(EvalError::InvalidTolerance);
        }
        let start = self.evaluate(from, 0)?.point;
        let end = self.evaluate(to, 0)?.point;
        out.clear();
        if from == to {
            out.push(start);
            return Ok(());
        }
        let (lo, hi) = if from <= to { (from, to) } else { (to, from) };
        out.push(if from <= to { start } else { end });
        let mut x = lo;
        while x < hi {
            let next = self.next_breakpoint(x, 1.0).min(hi);
            let (span, a, b) = self.piece_span(x, next);
            let bz = self.bezier(span, a, b);
            // Across a jump, connect the two sides.
            let first = P::from_xyz(cart(bz[0]));
            if out
                .last()
                .is_some_and(|&l| l.distance_to(first) > tolerance)
            {
                out.push(first);
            }
            self.stroke_bezier(&bz, tolerance, 0, out);
            x = next;
        }
        // The public end point (right-hand value at a jump or wrapped seam).
        let last = if from <= to { end } else { start };
        if out.last().is_some_and(|&l| l.distance_to(last) > tolerance) {
            out.push(last);
        }
        if from > to {
            out.reverse();
        }
        Ok(())
    }
}
