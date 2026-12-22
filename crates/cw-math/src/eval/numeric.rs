//! Dimension-generic numerical algorithms over curve evaluators.
//!
//! These back the provided methods of [`CurveEvaluator`] and are public so implementations
//! can call them from overrides. None of them allocates, except the stroke samplers, which
//! push into the caller's `Vec`. Every algorithm evaluates the curve with
//! [`CurveEvaluator::evaluate`] directly (no parameter validation): callers validate first.

use crate::eval::{CurveEvaluator, EvalError};
use crate::point::EuclideanPoint;
use crate::vector::EuclideanVector;

/// `2π` as the length and stroke algorithms use it.
const TURN: f64 = std::f64::consts::TAU;

/// `π` as the length algorithms use it.
const HALF_TURN: f64 = std::f64::consts::PI;

/// Accuracy target of the length integral and of the parameter-at-length search (cm).
pub const LENGTH_TOLERANCE: f64 = 1e-10;

/// Depth limit of the length integral: a panel at this depth is never computed, and it is the
/// starting refinement limit (which drops to 7 once the evaluation budget is spent).
const INTEGRAL_MAX_DEPTH: u32 = 31;

/// Starting evaluation budget of the length integral (speed evaluations).
const INTEGRAL_MAX_EVALUATIONS: u32 = 2048;

/// Inner Gauss–Legendre node offset (fraction of the step).
const NODE_INNER: f64 = 0.169_990_521_792_428;

/// Outer Gauss–Legendre node offset (fraction of the step).
const NODE_OUTER: f64 = 0.430_568_155_797_026_5;

/// Weight of the outer nodes.
const WEIGHT_OUTER: f64 = 0.173_927_422_568_727;

/// Weight of the inner nodes.
const WEIGHT_INNER: f64 = 0.326_072_577_431_273;

/// Scale of the correction term a refined panel contributes.
const CORRECTION_SCALE: f64 = 0.003_906_25;

/// Speed `|C'(t)|` with the evaluation's own rounding: `sqrt((y² + x²) + z²)`.
#[inline]
fn speed<E: CurveEvaluator + ?Sized>(e: &E, t: f64) -> Result<f64, EvalError> {
    Ok(e.evaluate(t, 1)?.d1.length())
}

/// Result of [`integrate_speed`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpeedIntegral {
    /// The signed integral of the speed, correction included.
    pub length: f64,
    /// True when the refinement hit its depth limit; the length is still the best estimate.
    pub failed: bool,
}

/// State of one adaptive integration.
struct Integrator<'a, E: CurveEvaluator + ?Sized> {
    e: &'a E,
    width: f64,
    depth: u32,
    max_depth: u32,
    evaluations: u32,
    max_evaluations: u32,
    count: u64,
    estimate: f64,
    correction: f64,
    last: f64,
    failed: bool,
}

impl<E: CurveEvaluator + ?Sized> Integrator<'_, E> {
    /// One panel `[a, b]` with midpoint `m` and the coarser estimate `old`: four Gauss nodes
    /// in each half, refined into the right half first, then the left half, while the change
    /// is not small against the running estimate.
    fn node(&mut self, a: f64, m: f64, b: f64, old: f64) -> Result<f64, EvalError> {
        if self.depth >= INTEGRAL_MAX_DEPTH {
            self.failed = true;
            return Ok(old);
        }
        self.depth += 1;
        let n = self.count;
        self.count = 2 * n;
        let h = self.width / ((2 * n) as f64);
        let m_right = (m + b) * 0.5;
        let m_left = (a + m) * 0.5;
        let g1 = h * NODE_INNER;
        let g2 = h * NODE_OUTER;
        let f1 = speed(self.e, m_left - g1)?;
        let f2 = speed(self.e, g1 + m_left)?;
        let f3 = speed(self.e, m_right - g1)?;
        let f4 = speed(self.e, g1 + m_right)?;
        let f5 = speed(self.e, m_left - g2)?;
        let f6 = speed(self.e, g2 + m_left)?;
        let f7 = speed(self.e, m_right - g2)?;
        let f8 = speed(self.e, g2 + m_right)?;
        let left = h * (((f5 + f6) * WEIGHT_OUTER + (f1 + f2) * WEIGHT_INNER) + 0.0);
        let right = (((f7 + f8) * WEIGHT_OUTER + (f3 + f4) * WEIGHT_INNER) + 0.0) * h;
        let e0 = self.evaluations;
        self.evaluations = e0 + 8;
        let new = right + left;
        self.last = (new - old) * CORRECTION_SCALE;
        self.estimate += new - old;
        let mut result = new;
        if (self.estimate.abs() * LENGTH_TOLERANCE) / (self.count as f64) < self.last.abs() {
            if self.depth < self.max_depth {
                if e0 + 8 < self.max_evaluations {
                    let r = self.node(m, m_right, b, right)?;
                    let l = self.node(a, m_left, m, left)?;
                    result = r + l;
                } else {
                    self.max_evaluations *= 2;
                    self.max_depth = 7;
                }
            } else {
                self.failed = true;
            }
        }
        if !self.failed {
            self.depth -= 1;
            self.count /= 2;
            self.correction += self.last;
        }
        Ok(result)
    }
}

/// Signed integral of the speed `|C'(t)|` from `from` to `to` (negative when `to < from`).
///
/// Adaptive four-point Gauss–Legendre quadrature on panel halves with tolerance
/// [`LENGTH_TOLERANCE`], a recursion depth limit of 31 and a budget of 2048 speed
/// evaluations (past the budget the depth limit drops to 7). Each refinement adds a small
/// correction term to the result. The computation is deterministic and evaluates the
/// curve in a fixed order.
///
/// # Errors
/// Evaluation failures.
pub fn integrate_speed<E: CurveEvaluator + ?Sized>(
    e: &E,
    from: f64,
    to: f64,
) -> Result<SpeedIntegral, EvalError> {
    let mut g = Integrator {
        e,
        width: to - from,
        depth: 0,
        max_depth: INTEGRAL_MAX_DEPTH,
        evaluations: 0,
        max_evaluations: INTEGRAL_MAX_EVALUATIONS,
        count: 1,
        estimate: 0.0,
        correction: 0.0,
        last: 0.0,
        failed: false,
    };
    let value = g.node(from, (to + from) * 0.5, to, 0.0)?;
    Ok(SpeedIntegral {
        length: value + g.correction,
        failed: g.failed,
    })
}

/// Arc length from `from` to `to` of a general curve: the signed speed integral
/// ([`integrate_speed`]), so `arc_length(b, a) = −arc_length(a, b)`.
///
/// # Errors
/// Evaluation failures.
pub fn arc_length<E: CurveEvaluator + ?Sized>(e: &E, from: f64, to: f64) -> Result<f64, EvalError> {
    Ok(integrate_speed(e, from, to)?.length)
}

/// Length of a line between two parameters: the distance between
/// `origin + direction·from` and `origin + direction·to`, never negative.
#[inline]
#[must_use]
pub fn line_length<P: EuclideanPoint>(origin: P, direction: P::Vector, from: f64, to: f64) -> f64 {
    let a = origin + direction * from;
    let b = origin + direction * to;
    (a - b).length()
}

/// Length of a circular arc travelled counter-clockwise (about the circle's normal) from
/// the point `at_from` (parameter `from`) to `at_to` (parameter `to`), never negative.
///
/// When the two points are farther apart than the equal-point tolerance, the angle is the
/// counter-clockwise angle from `at_from − center` to `at_to − center`: `acos` of their
/// normalised dot product (0 when that quotient exceeds 1 or is NaN, `π` below −1), replaced
/// by `2π − angle` when `turn(a, b)` — the component of `a × b` along the circle's normal —
/// is negative. When the points coincide, the angle is 0 if `|from − to| <= π`, else `2π`.
/// The length is `angle · radius`. So with `to < from` inside an arc the length is still
/// measured forward around the circle.
#[must_use]
pub fn circular_length<P: EuclideanPoint>(
    center: P,
    radius: f64,
    at_from: P,
    at_to: P,
    from: f64,
    to: f64,
    turn: impl FnOnce(P::Vector, P::Vector) -> f64,
) -> f64 {
    let d = at_from - at_to;
    let angle = if 1e-10 * 1e-10 < d.length_squared() {
        let a = at_from - center;
        let b = at_to - center;
        let cos = a.dot(b) / (b.length() * a.length());
        if cos > 1.0 || cos.is_nan() {
            0.0
        } else if cos < -1.0 {
            HALF_TURN
        } else {
            let angle = cos.acos();
            if turn(a, b) < 0.0 {
                TURN - angle
            } else {
                angle
            }
        }
    } else if (from - to).abs() <= HALF_TURN {
        0.0
    } else {
        TURN
    };
    angle * radius
}

/// Parameter at a length along a line whose direction (per unit parameter) has length
/// `direction_length`: `from + length / direction_length`. It extrapolates past either end.
#[inline]
#[must_use]
pub fn line_parameter_at_length(from: f64, length: f64, direction_length: f64) -> f64 {
    from + length / direction_length
}

/// Parameter at a length along a circular arc of `radius` over `[start, end]` (angles).
///
/// `t = from + length / radius` is moved up by `2π` while below `start`; then `u = t` is moved
/// down by `2π` while above `end`. The result is `u`, except when `u < start`, `end < t` and
/// `t − end < start − u`, where it is `t`. It can lie outside `[start, end]`.
///
/// # Errors
/// [`EvalError::NonFinite`] when the turn-by-turn wrapping cannot make progress (an infinite
/// or NaN-free but huge value that adding `2π` no longer changes): no answer exists there.
pub fn circular_parameter_at_length(
    from: f64,
    length: f64,
    radius: f64,
    start: f64,
    end: f64,
) -> Result<f64, EvalError> {
    let mut t = from + length / radius;
    while t < start {
        let next = t + TURN;
        if next == t {
            return Err(EvalError::NonFinite);
        }
        t = next;
    }
    let mut u = t;
    while end < u {
        let next = u - TURN;
        if next == u {
            return Err(EvalError::NonFinite);
        }
        u = next;
    }
    if u < start && end < t && (t - end) < (start - u) {
        Ok(t)
    } else {
        Ok(u)
    }
}

/// Bracket half-width used for a curve unbounded at both ends.
const UNBOUNDED_BRACKET: f64 = 1e11;

/// Bracket extent past the one bounded end of a half-bounded curve.
const HALF_BOUNDED_BRACKET: f64 = 1e21;

/// Newton steps allowed before the current iterate is returned.
const NEWTON_MAX_STEPS: u32 = 23;

/// Parameter reached by travelling `length` from `from` along a general curve (a negative
/// length travels toward smaller parameters). It never fails on an overrun.
///
/// The search runs inside a bracket: one period from `from` on a periodic curve (with whole
/// periods' lengths removed from `length` first, when the period's integral succeeded), the
/// parameter range on a bounded curve, `±1e11` on a curve unbounded at both ends, and the
/// bounded end plus or minus `1e21` otherwise. From `from`, Newton steps on the remaining
/// length (each step's length from [`integrate_speed`]) are clamped into the bracket; after
/// three clamps the bracket is bisected toward the target instead. The search stops when the
/// remaining length is below [`LENGTH_TOLERANCE`], when the bracket times the speed is below
/// it, after 24 Newton steps, or when an integral hits its depth limit. Past a bounded end the
/// result is therefore within `1e-10 / speed` of that end.
///
/// # Errors
/// [`EvalError::NonFinite`] when removing whole periods cannot make progress (a period of zero
/// length or an infinite length); evaluation failures.
pub fn parameter_at_length<E: CurveEvaluator + ?Sized>(
    e: &E,
    from: f64,
    length: f64,
) -> Result<f64, EvalError> {
    let range = e.parameter_range();
    let period = e.period();
    let (mut lo, mut hi) = if let Some(p) = period {
        (from, from + p)
    } else {
        match (range.start.is_finite(), range.end.is_finite()) {
            (true, true) => (range.start, range.end),
            (false, false) => (-UNBOUNDED_BRACKET, UNBOUNDED_BRACKET),
            (true, false) => (range.start, range.start + HALF_BOUNDED_BRACKET),
            (false, true) => (range.end - HALF_BOUNDED_BRACKET, range.end),
        }
    };
    let mut length = length;
    if period.is_some() {
        let total = integrate_speed(e, lo, hi)?;
        if !total.failed {
            let total = total.length;
            if length >= 0.0 {
                while total < length {
                    let next = length - total;
                    if next == length {
                        return Err(EvalError::NonFinite);
                    }
                    length = next;
                }
            } else {
                while length < -total {
                    let next = length + total;
                    if next == length {
                        return Err(EvalError::NonFinite);
                    }
                    length = next;
                }
            }
        }
    }
    let mut remaining = -length;
    let mut cur = from;
    let mut result = from;
    while lo <= hi {
        let mut clamps = 0u32;
        let mut steps = 0u32;
        let bisect = loop {
            result = cur;
            if remaining.abs() < LENGTH_TOLERANCE {
                return Ok(cur);
            }
            let s = speed(e, cur)?;
            if (hi - lo) * s < LENGTH_TOLERANCE {
                break clamps >= 3;
            }
            let mut t1 = cur - remaining / s;
            if t1 < lo {
                clamps += 1;
                t1 = lo;
            }
            if hi < t1 {
                clamps += 1;
                t1 = hi;
            }
            result = t1;
            if clamps > 2 {
                break true;
            }
            let step = integrate_speed(e, cur, t1)?;
            if step.failed {
                return Ok(t1);
            }
            remaining += step.length;
            steps += 1;
            cur = t1;
            if steps > NEWTON_MAX_STEPS {
                return Ok(t1);
            }
        };
        if !bisect {
            return Ok(cur);
        }
        let mid = (hi + lo) * 0.5;
        let step = integrate_speed(e, cur, mid)?;
        if step.failed {
            return Ok(cur);
        }
        remaining += step.length;
        if remaining >= 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
        cur = mid;
    }
    Ok(result)
}

/// Maximum nesting of [`subdivision_strokes`]: at most `2^20 + 1` points.
pub const STROKES_MAX_DEPTH: u32 = 20;

/// Smallest parameter span [`subdivision_strokes`] splits.
const STROKES_MIN_SPAN: f64 = 1e-9;

/// Position of the two off-centre probes of [`subdivision_strokes`] along a span.
const PROBE_FAR: f64 = 0.689_736_281_928_7;

/// Complement of [`PROBE_FAR`] as the probes use it.
const PROBE_NEAR: f64 = 0.310_263_718_071_300_04;

/// Midpoint of two points, `(b + a) · 0.5` per coordinate.
#[inline]
fn midpoint<P: EuclideanPoint>(a: P, b: P) -> P {
    P::ORIGIN + ((b - P::ORIGIN) + (a - P::ORIGIN)) * 0.5
}

/// One recursion of [`subdivision_strokes`] between `(ta, pa)` and `(tb, pb)`.
// The comparisons are written negated so that a NaN span or deviation splits.
#[allow(clippy::too_many_arguments, clippy::neg_cmp_op_on_partial_ord)]
fn subdivide<E: CurveEvaluator + ?Sized>(
    e: &E,
    ta: f64,
    pa: E::Point,
    tb: f64,
    pb: E::Point,
    eps: f64,
    depth: u32,
    out: &mut Vec<E::Point>,
) -> Result<(), EvalError> {
    let depth = depth + 1;
    if depth > STROKES_MAX_DEPTH {
        return Ok(());
    }
    if !(STROKES_MIN_SPAN <= tb - ta) {
        return Ok(());
    }
    let tm = (tb + ta) * 0.5;
    let pm = e.evaluate(tm, 0)?.point;
    let mut split = !((pm - midpoint(pa, pb)).length() < eps);
    if !split {
        let t1 = tb * PROBE_NEAR + ta * PROBE_FAR;
        let chord1 = pb + (pa - pb) * PROBE_FAR;
        split = !((e.evaluate(t1, 0)?.point - chord1).length() < eps);
    }
    if !split {
        let t2 = ta * PROBE_NEAR + tb * PROBE_FAR;
        let chord2 = pa + (pb - pa) * PROBE_FAR;
        split = !((e.evaluate(t2, 0)?.point - chord2).length() < eps);
    }
    if split {
        subdivide(e, ta, pa, tm, pm, eps, depth, out)?;
        out.push(pm);
        subdivide(e, tm, pm, tb, pb, eps, depth, out)?;
    }
    Ok(())
}

/// Polyline by midpoint subdivision, the stroker of every curve without a closed form
/// (lines, NURBS and other general curves). `out` is cleared and receives the points in
/// order.
///
/// It starts from the two points at `from` and `to`. A span `[ta, tb]` is split at its
/// parameter midpoint when the curve point there is not closer than `tolerance` to the chord
/// midpoint, or when either of two probes at about 31% and 69% of the span is not closer than
/// `tolerance` to the matching chord point; a span shorter than `1e-9` (or running backwards,
/// `to < from`) is never split, and nesting stops at [`STROKES_MAX_DEPTH`] levels. A straight
/// line gives exactly its two end points, and a NaN deviation always splits.
///
/// # Errors
/// Evaluation failures.
pub fn subdivision_strokes<E: CurveEvaluator + ?Sized>(
    e: &E,
    from: f64,
    to: f64,
    tolerance: f64,
    out: &mut Vec<E::Point>,
) -> Result<(), EvalError> {
    out.clear();
    let pa = e.evaluate(from, 0)?.point;
    let pb = e.evaluate(to, 0)?.point;
    out.push(pa);
    subdivide(e, from, pa, to, pb, tolerance, 0, out)?;
    out.push(pb);
    Ok(())
}

/// Maximum number of steps of [`conic_strokes`].
pub const CONIC_STROKES_MAX_STEPS: i32 = 1500;

/// Largest angular step of [`conic_strokes`] (`2π/3`).
const CONIC_MAX_STEP: f64 = 2.094_395_102_393_195_3;

/// Truncation of a double to a 32-bit integer the way the processor's conversion does it:
/// toward zero, with NaN and out-of-range values becoming `i32::MIN`.
#[inline]
fn truncate_to_i32(x: f64) -> i32 {
    if x > -2_147_483_649.0 && x < 2_147_483_648.0 {
        x as i32
    } else {
        i32::MIN
    }
}

/// Fixed-step polyline of a conic `P(φ) = center + A cos φ + B sin φ`, the stroker of
/// circles, arcs, ellipses and elliptical arcs. `phi_offset` maps the curve parameter to `φ`
/// (`φ = t + phi_offset`), `major_radius` is the larger radius. `out` is cleared.
///
/// When `A` is zero-length (squared length at most `1e-24`) no point is produced. Otherwise
/// the chord tolerance `eps` (replaced by `major_radius / 2` when negative or larger than the
/// diameter) gives the step `2·acos((R − eps)/R)` (the cosine clamped to `[−1, 1]`, so NaN
/// becomes −1), at most `2π/3`. The number of steps is `trunc((to − from)/step) + 1`, replaced
/// by [`CONIC_STROKES_MAX_STEPS`] when below 1 or above it (so a backwards span gives 1500
/// steps). The points are produced by rotating `(U, V)` step by step from
/// `U = B sin φ₀ + A cos φ₀`, `V = B cos φ₀ − A sin φ₀`; there are `steps + 1` of them and the
/// last is not snapped to the end point.
#[allow(clippy::too_many_arguments)]
pub fn conic_strokes<P: EuclideanPoint>(
    center: P,
    a: P::Vector,
    b: P::Vector,
    major_radius: f64,
    phi_offset: f64,
    from: f64,
    to: f64,
    tolerance: f64,
    out: &mut Vec<P>,
) {
    out.clear();
    if a.length_squared() <= 1e-12 * 1e-12 {
        return;
    }
    let r = major_radius;
    let mut eps = tolerance;
    if eps < 0.0 || 2.0 * r < eps {
        eps = r * 0.5;
    }
    let mut c = (r - eps) / r;
    c = if -1.0 <= c { c } else { -1.0 };
    c = if c <= 1.0 { c } else { 1.0 };
    let half = c.acos();
    let step = if 2.0 * half <= CONIC_MAX_STEP {
        2.0 * half
    } else {
        CONIC_MAX_STEP
    };
    let mut n = truncate_to_i32((to - from) / step).wrapping_add(1);
    if !(1..=CONIC_STROKES_MAX_STEPS).contains(&n) {
        n = CONIC_STROKES_MAX_STEPS;
    }
    let dt = (to - from) / f64::from(n);
    let (cd, sd) = (dt.cos(), dt.sin());
    let phi0 = from + phi_offset;
    let (s0, c0) = (phi0.sin(), phi0.cos());
    let mut u = b * s0 + a * c0;
    let mut v = b * c0 - a * s0;
    out.reserve(n as usize + 1);
    out.push(center + u);
    for _ in 0..n {
        let u_new = v * sd + u * cd;
        let v_new = v * cd - u * sd;
        u = u_new;
        v = v_new;
        out.push(center + u);
    }
}

/// Refines `guess` to the parameter of the curve point closest to `point` by Newton iteration
/// on `(C(t) − p) · C'(t) = 0`, keeping `t` inside the range unless the curve is periodic.
/// Returns the refined parameter (or `guess` if the iteration cannot improve it).
///
/// # Errors
/// Evaluation failures.
pub fn refine_closest_parameter<E: CurveEvaluator + ?Sized>(
    e: &E,
    point: E::Point,
    guess: f64,
) -> Result<f64, EvalError> {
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
