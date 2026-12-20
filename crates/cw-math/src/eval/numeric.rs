//! Dimension-generic numerical algorithms over curve evaluators.
//!
//! These back the provided methods of [`CurveEvaluator`] and are public so implementations
//! can reuse them (for example to refine a closed-form initial guess). None of them allocates,
//! except [`adaptive_strokes`], which pushes into the caller's `Vec`.

use crate::eval::{CurveEvaluator, EvalError};
use crate::point::EuclideanPoint;
use crate::vector::EuclideanVector;

/// Relative accuracy target of [`arc_length`] (relative to the length, with an absolute floor
/// of this value in cm).
pub const ARC_LENGTH_TOLERANCE: f64 = 1e-12;

/// Maximum bisection depth of the adaptive arc-length quadrature.
const ARC_LENGTH_MAX_DEPTH: u32 = 24;

/// Number of equal panels the arc-length quadrature starts from.
const ARC_LENGTH_INITIAL_PANELS: usize = 4;

/// Five-point Gauss–Legendre nodes on `[-1, 1]`.
const GL5_NODES: [f64; 5] = [
    -0.906_179_845_938_664,
    -0.538_469_310_105_683_1,
    0.0,
    0.538_469_310_105_683_1,
    0.906_179_845_938_664,
];

/// Five-point Gauss–Legendre weights.
const GL5_WEIGHTS: [f64; 5] = [
    0.236_926_885_056_189_08,
    0.478_628_670_499_366_47,
    0.568_888_888_888_888_9,
    0.478_628_670_499_366_47,
    0.236_926_885_056_189_08,
];

#[inline]
fn speed<E: CurveEvaluator + ?Sized>(e: &E, t: f64) -> Result<f64, EvalError> {
    Ok(e.evaluate(t, 1)?.d1.length())
}

#[inline]
fn gl5<E: CurveEvaluator + ?Sized>(e: &E, a: f64, b: f64) -> Result<f64, EvalError> {
    let half = 0.5 * (b - a);
    let mid = 0.5 * (a + b);
    let mut sum = 0.0;
    for (x, w) in GL5_NODES.iter().zip(GL5_WEIGHTS) {
        sum += w * speed(e, mid + half * x)?;
    }
    Ok(sum * half)
}

fn adaptive<E: CurveEvaluator + ?Sized>(e: &E, a: f64, b: f64, whole: f64, tol: f64, depth: u32) -> Result<f64, EvalError> {
    let m = 0.5 * (a + b);
    let left = gl5(e, a, m)?;
    let right = gl5(e, m, b)?;
    let both = left + right;
    if depth == 0 || (both - whole).abs() <= tol {
        return Ok(both);
    }
    Ok(adaptive(e, a, m, left, 0.5 * tol, depth - 1)? + adaptive(e, m, b, right, 0.5 * tol, depth - 1)?)
}

/// Signed integral of the speed `|C'(t)|` from `a` to `b` (negative when `b < a`).
///
/// # Errors
/// [`EvalError::NonFinite`] for a non-finite bound, or evaluation failures.
pub fn integrate_speed<E: CurveEvaluator + ?Sized>(e: &E, a: f64, b: f64) -> Result<f64, EvalError> {
    if !a.is_finite() || !b.is_finite() {
        return Err(EvalError::NonFinite);
    }
    if a == b {
        return Ok(0.0);
    }
    let (lo, hi, sign) = if a < b { (a, b, 1.0) } else { (b, a, -1.0) };
    let step = (hi - lo) / ARC_LENGTH_INITIAL_PANELS as f64;
    let mut estimates = [0.0; ARC_LENGTH_INITIAL_PANELS];
    for (i, est) in estimates.iter_mut().enumerate() {
        let p0 = lo + step * i as f64;
        let p1 = if i + 1 == ARC_LENGTH_INITIAL_PANELS { hi } else { p0 + step };
        *est = gl5(e, p0, p1)?;
    }
    let rough: f64 = estimates.iter().sum();
    let tol = ARC_LENGTH_TOLERANCE * rough.max(1.0) / ARC_LENGTH_INITIAL_PANELS as f64;
    let mut total = 0.0;
    for (i, &est) in estimates.iter().enumerate() {
        let p0 = lo + step * i as f64;
        let p1 = if i + 1 == ARC_LENGTH_INITIAL_PANELS { hi } else { p0 + step };
        total += adaptive(e, p0, p1, est, tol, ARC_LENGTH_MAX_DEPTH)?;
    }
    Ok(sign * total)
}

/// Arc length between two parameters (non-negative, argument order irrelevant).
///
/// Adaptive Gauss–Legendre quadrature of `|C'|` to a relative accuracy of
/// [`ARC_LENGTH_TOLERANCE`].
///
/// Whether Fusion reports a negative length when `from > to` is not confirmed (listed in
/// `UNCERTAIN.md`); this function is the single place that decides it (currently: never
/// negative).
///
/// # Errors
/// As [`integrate_speed`].
pub fn arc_length<E: CurveEvaluator + ?Sized>(e: &E, from: f64, to: f64) -> Result<f64, EvalError> {
    Ok(integrate_speed(e, from, to)?.abs())
}

/// Parameter reached by travelling `length` along the curve from `from` (negative lengths go
/// toward smaller parameters).
///
/// Safeguarded Newton iteration on the arc-length function, bracketed by the range end in the
/// direction of travel (periodic curves are not bounded). Converges to `1e-12` relative in
/// length.
///
/// Running past a bounded end is an error rather than a clamp; Fusion's behaviour there is not
/// confirmed (listed in `UNCERTAIN.md`).
///
/// # Errors
/// [`EvalError::ParameterOutOfRange`] when the requested length runs past a bounded end,
/// [`EvalError::NonFinite`] for non-finite input, [`EvalError::NoSolution`] when no bracket is
/// found on an unbounded curve, or evaluation failures.
pub fn parameter_at_length<E: CurveEvaluator + ?Sized>(e: &E, from: f64, length: f64) -> Result<f64, EvalError> {
    if !from.is_finite() || !length.is_finite() {
        return Err(EvalError::NonFinite);
    }
    if length == 0.0 {
        e.evaluate(from, 0)?;
        return Ok(from);
    }
    let dir = length.signum();
    let target = length.abs();
    let tol = ARC_LENGTH_TOLERANCE * target.max(1.0);
    let range = e.parameter_range();
    let bound = if e.is_periodic() {
        f64::INFINITY * dir
    } else if dir > 0.0 {
        range.end
    } else {
        range.start
    };

    // Bracket in u = distance in parameter from `from` along `dir`: g(u) = L(u) - target.
    let (mut u_lo, mut g_lo) = (0.0, -target);
    let (mut u_hi, mut g_hi);
    if bound.is_finite() {
        u_hi = (bound - from) * dir;
        if u_hi < 0.0 {
            return Err(EvalError::ParameterOutOfRange { parameter: from });
        }
        g_hi = integrate_speed(e, from, bound)?.abs() - target;
        if g_hi < -tol {
            return Err(EvalError::ParameterOutOfRange { parameter: bound });
        }
        if g_hi <= tol {
            return Ok(bound);
        }
    } else {
        let s0 = speed(e, from)?;
        let mut step = if s0 > 0.0 { target / s0 } else { 1.0 };
        let mut found = false;
        g_hi = 0.0;
        u_hi = 0.0;
        for _ in 0..64 {
            let u = u_lo + step;
            let g = g_lo + integrate_speed(e, from + dir * u_lo, from + dir * u)?.abs();
            if g >= 0.0 {
                u_hi = u;
                g_hi = g;
                found = true;
                break;
            }
            u_lo = u;
            g_lo = g;
            step *= 2.0;
        }
        if !found {
            return Err(EvalError::NoSolution);
        }
    }

    // Safeguarded Newton from the lower end of the bracket, accumulating length incrementally.
    let mut u = u_lo + (u_hi - u_lo) * (-g_lo / (g_hi - g_lo)).clamp(0.0, 1.0);
    let mut g = g_lo + integrate_speed(e, from + dir * u_lo, from + dir * u)?.abs();
    for _ in 0..100 {
        if g.abs() <= tol {
            return Ok(from + dir * u);
        }
        if g < 0.0 {
            u_lo = u;
        } else {
            u_hi = u;
        }
        let s = speed(e, from + dir * u)?;
        let mut next = if s > 0.0 { u - g / s } else { f64::NAN };
        if !(next > u_lo && next < u_hi) {
            next = 0.5 * (u_lo + u_hi);
        }
        if next == u {
            return Ok(from + dir * u);
        }
        g += integrate_speed(e, from + dir * u, from + dir * next)? * dir;
        u = next;
        if (u_hi - u_lo) <= f64::EPSILON * u_hi.abs().max(1.0) {
            return Ok(from + dir * u);
        }
    }
    Err(EvalError::NoSolution)
}

/// Maximum bisection depth of [`adaptive_strokes`].
pub const STROKES_MAX_DEPTH: u32 = 20;

#[inline]
fn distance_to_segment<P: EuclideanPoint>(p: P, a: P, b: P) -> f64 {
    let ab = b - a;
    let ap = p - a;
    let len2 = ab.length_squared();
    let t = if len2 > 0.0 { (ap.dot(ab) / len2).clamp(0.0, 1.0) } else { 0.0 };
    (ap - ab * t).length()
}

#[allow(clippy::too_many_arguments)]
fn strokes_rec<E: CurveEvaluator + ?Sized>(
    e: &E,
    a: f64,
    pa: E::Point,
    b: f64,
    pb: E::Point,
    tol: f64,
    depth: u32,
    out: &mut Vec<E::Point>,
) -> Result<(), EvalError> {
    let mut deviation: f64 = 0.0;
    for f in [0.25, 0.5, 0.75] {
        let p = e.point_at(a + (b - a) * f)?;
        deviation = deviation.max(distance_to_segment(p, pa, pb));
    }
    if depth >= STROKES_MAX_DEPTH || deviation <= tol {
        out.push(pb);
        return Ok(());
    }
    let m = 0.5 * (a + b);
    let pm = e.point_at(m)?;
    strokes_rec(e, a, pa, m, pm, tol, depth + 1, out)?;
    strokes_rec(e, m, pm, b, pb, tol, depth + 1, out)
}

/// Adaptive polyline approximation from `from` to `to` (either order) whose chords deviate
/// from the curve by at most `tolerance`, judged at the quarter points of each chord's
/// parameter span. `out` is cleared and receives both end points.
///
/// Fusion's own stroker (point counts and placement) is not reproduced; matching it is a
/// parity item listed in `UNCERTAIN.md`.
///
/// # Errors
/// [`EvalError::InvalidTolerance`] when `tolerance` is not strictly positive, or evaluation
/// failures.
pub fn adaptive_strokes<E: CurveEvaluator + ?Sized>(
    e: &E,
    from: f64,
    to: f64,
    tolerance: f64,
    out: &mut Vec<E::Point>,
) -> Result<(), EvalError> {
    if tolerance.is_nan() || tolerance <= 0.0 {
        return Err(EvalError::InvalidTolerance);
    }
    out.clear();
    let pa = e.point_at(from)?;
    out.push(pa);
    if from == to {
        return Ok(());
    }
    let pb = e.point_at(to)?;
    strokes_rec(e, from, pa, to, pb, tolerance, 0, out)
}

/// Refines `guess` to the parameter of the curve point closest to `point` by Newton iteration
/// on `(C(t) − p) · C'(t) = 0`, keeping `t` inside the range unless the curve is periodic.
/// Returns the refined parameter (or `guess` if the iteration cannot improve it).
///
/// # Errors
/// Evaluation failures.
pub fn refine_closest_parameter<E: CurveEvaluator + ?Sized>(e: &E, point: E::Point, guess: f64) -> Result<f64, EvalError> {
    let range = e.parameter_range();
    let periodic = e.is_periodic();
    let mut t = guess;
    for _ in 0..32 {
        let d = e.evaluate(t, 2)?;
        let r = d.point - point;
        let f = r.dot(d.d1);
        let fp = d.d1.length_squared() + r.dot(d.d2);
        if fp.is_nan() || fp <= 0.0 {
            break;
        }
        let mut next = t - f / fp;
        if !periodic {
            next = range.clamp(next);
        }
        if (next - t).abs() <= 4.0 * f64::EPSILON * t.abs().max(1.0) {
            return Ok(next);
        }
        t = next;
    }
    Ok(t)
}
