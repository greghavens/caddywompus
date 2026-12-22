//! Curve and surface evaluator traits.
//!
//! These traits are the contract between geometry producers (NURBS, analytic curves and
//! surfaces, B-Rep edges and faces) and every consumer (meshing, intersection, CAM, the API
//! layer). They mirror the method set of Fusion's curve and surface evaluators, adapted to
//! Rust:
//!
//! - A small set of **required** methods: the natural parameter range, one combined
//!   point-and-derivatives evaluation ([`CurveEvaluator::evaluate`],
//!   [`SurfaceEvaluator::evaluate`]) and the inverse (parameter at point). `evaluate` computes
//!   at the parameter it is given, inside the range or not; it does not validate.
//! - Everything else is a **provided** method built on those (validation, tangent, curvature,
//!   normals, principal curvatures, arc length, parameter at length, strokes, batch versions).
//!   An implementor overrides a provided method when it has a closed form, a different
//!   validity rule or a faster path.
//! - **Batch** methods take an input slice and write into caller-owned output slices of the
//!   same length, so evaluating many parameters never allocates. Only
//!   [`CurveEvaluator::strokes`] and the trimmed-piece queries
//!   ([`SurfaceEvaluator::iso_curve_spans`], [`SurfaceEvaluator::model_curve_spans`]) write
//!   into a `Vec`, because their output length is not known in advance; the caller can reuse
//!   the same `Vec` across calls.
//!
//! Shared rules, decided in one place each so every implementation agrees:
//!
//! - Curve parameter validity: [`CurveEvaluator::validate_parameter`], with the rules for
//!   bounded curves ([`bounded_curve_parameter_check`]), line segments
//!   ([`segment_parameter_valid`]) and angle-parameterised conics ([`angle_parameter_check`]).
//!   An accepted parameter outside the range is evaluated where it is (extrapolated).
//! - Surface parameter validity: [`check_uv`].
//! - Batch handling: [`check_batch`] and [`run_batch`]. An empty batch fails with
//!   [`EvalError::EmptyInput`]; every element is validated before the first write, so a
//!   failing element leaves the caller's output untouched.
//! - Units are centimetres and radians, as everywhere in this crate.

mod adapters;
mod curve;
pub mod numeric;
mod surface;

pub use adapters::{CurveOnSurface, IsoCurve, IsoDirection, iso_direction_from_flag};
pub use curve::{
    CurveDerivatives, CurveEvaluator, CurveEvaluator2, CurveEvaluator3, EndPoints, curve_curvature,
};
pub use surface::{
    NOT_PERIODIC_ARRAY_LEN, ParamAnomaly, Periodicity, PrincipalCurvatures, Singularities,
    SurfaceDerivatives, SurfaceEvaluator, ZERO_PARTIAL_TOLERANCE, fusion_parametric_range,
    principal_curvatures, surface_normal,
};

use std::fmt;

use crate::interval::Interval;
use crate::point::{EuclideanPoint, Point2};
use crate::tolerance::Tolerance;

/// Failure of an evaluator call.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EvalError {
    /// A parameter is not valid for the evaluator (see
    /// [`CurveEvaluator::validate_parameter`] and [`check_uv`]).
    ParameterOutOfRange {
        /// The offending parameter (for surfaces, the offending coordinate).
        parameter: f64,
    },
    /// An input is NaN or infinite where a finite value is needed.
    NonFinite,
    /// A batch output slice does not have the same length as the input slice.
    LengthMismatch {
        /// Input length.
        expected: usize,
        /// Output length.
        actual: usize,
    },
    /// A batch input is empty (an invalid argument, as an absent array is in Fusion).
    EmptyInput,
    /// A tolerance argument is not strictly positive.
    InvalidTolerance,
    /// The geometry is degenerate at the requested parameter.
    Degenerate,
    /// The operation needs a bounded parameter range in the requested direction.
    Unbounded,
    /// An iterative computation did not converge.
    NoSolution,
    /// The evaluator does not support this operation (for example `area` on a geometry
    /// evaluator, which only face evaluators provide).
    NotSupported,
}

impl fmt::Display for EvalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            EvalError::ParameterOutOfRange { parameter } => {
                write!(f, "parameter {parameter} is out of range")
            }
            EvalError::NonFinite => f.write_str("non-finite input"),
            EvalError::LengthMismatch { expected, actual } => {
                write!(
                    f,
                    "output length {actual} does not match input length {expected}"
                )
            }
            EvalError::EmptyInput => f.write_str("the input array is empty"),
            EvalError::InvalidTolerance => f.write_str("argument 'tolerance' is invalid"),
            EvalError::Degenerate => f.write_str("degenerate geometry at the requested parameter"),
            EvalError::Unbounded => f.write_str("the parameter range is unbounded"),
            EvalError::NoSolution => f.write_str("no solution found"),
            EvalError::NotSupported => f.write_str("operation not supported by this evaluator"),
        }
    }
}

impl std::error::Error for EvalError {}

/// Squared distance within which a point evaluated outside the parameter range counts as
/// near a curve end: the square of the global equal-point tolerance (`1e-10` cm).
#[inline]
#[must_use]
fn near_squared() -> f64 {
    Tolerance::GLOBAL.equal_point * Tolerance::GLOBAL.equal_point
}

/// The default curve parameter rule, for bounded curves such as NURBS.
///
/// A parameter is out of range only when `t < start` or `end < t` (an unbounded end never
/// excludes, and NaN is never out of range). An out-of-range parameter is still accepted when
/// the curve point there lies within the equal-point tolerance of the start point or of the
/// end point (squared distance at most `1e-20`); a NaN distance is not near. So the slack is
/// a distance (`1e-10` cm past an end), not a parameter amount, and an infinite parameter is
/// rejected unless the curve evaluates near an end there.
///
/// # Errors
/// [`EvalError::ParameterOutOfRange`] when the parameter is rejected (including when the
/// curve cannot be evaluated there).
pub fn bounded_curve_parameter_check<E: CurveEvaluator + ?Sized>(
    e: &E,
    t: f64,
) -> Result<(), EvalError> {
    let r = e.parameter_range();
    if !(t < r.start || r.end < t) {
        return Ok(());
    }
    let rejected = EvalError::ParameterOutOfRange { parameter: t };
    let Ok(at) = e.evaluate(t, 0) else {
        return Err(rejected);
    };
    let near = |end: f64| -> bool {
        end.is_finite()
            && e.evaluate(end, 0)
                .is_ok_and(|d| d.point.distance_squared_to(at.point) <= near_squared())
    };
    if near(r.start) || near(r.end) {
        Ok(())
    } else {
        Err(rejected)
    }
}

/// The parameter rule of a line segment over `[0, 1]`: `t` is out of range only when
/// `t < 0` or `1 < t` (NaN is never out of range), and an out-of-range `t` is still valid
/// unless its point `at_t` is farther than the equal-point tolerance from both `start` and
/// `end` (squared distances compared with `1e-20`; a NaN distance does not count as far).
#[inline]
#[must_use]
pub fn segment_parameter_valid<P: EuclideanPoint>(t: f64, at_t: P, start: P, end: P) -> bool {
    if !(t < 0.0 || 1.0 < t) {
        return true;
    }
    let tol2 = near_squared();
    !(tol2 < at_t.distance_squared_to(start) && tol2 < at_t.distance_squared_to(end))
}

/// The parameter rule of an angle-parameterised conic (circle, arc, ellipse, elliptical arc)
/// over `[start_angle, end_angle]`.
///
/// `u = t` is moved up by `2π` while `u < start_angle`, then down by `2π` while
/// `u > end_angle`. Unless the result lies below `start_angle` (in the gap of an arc), the
/// parameter is valid; in the gap it is valid only when the point at `t` (from `at_t`) lies
/// within the equal-point tolerance of the arc's `start` or `end` point. A full circle or
/// ellipse therefore accepts every finite parameter, an arc accepts parameters a whole number
/// of turns away from its range, and NaN is accepted.
///
/// # Errors
/// [`EvalError::NonFinite`] when the turn-by-turn wrapping cannot make progress (an infinite
/// parameter, or one so large that adding `2π` no longer changes it): no answer exists there.
/// [`EvalError::ParameterOutOfRange`] for a rejected parameter.
// The final range test is negated so that a NaN parameter is accepted.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub fn angle_parameter_check<P: EuclideanPoint>(
    t: f64,
    start_angle: f64,
    end_angle: f64,
    at_t: impl FnOnce() -> P,
    start: P,
    end: P,
) -> Result<(), EvalError> {
    const TURN: f64 = std::f64::consts::TAU;
    let mut u = t;
    while u < start_angle {
        let next = u + TURN;
        if next == u {
            return Err(EvalError::NonFinite);
        }
        u = next;
    }
    while u > end_angle {
        let next = u - TURN;
        if next == u {
            return Err(EvalError::NonFinite);
        }
        u = next;
    }
    if !(u < start_angle) {
        return Ok(());
    }
    let p = at_t();
    let tol2 = near_squared();
    if p.distance_squared_to(start) <= tol2 || p.distance_squared_to(end) <= tol2 {
        Ok(())
    } else {
        Err(EvalError::ParameterOutOfRange { parameter: t })
    }
}

/// Relative slack allowed beyond the ends of a surface parameter range before a coordinate
/// counts as out of range (scaled by `max(1, |start|, |end|)` over the finite ends).
pub const SURFACE_PARAMETER_RELATIVE_SLACK: f64 = 1e-10;

/// Validates one surface parameter coordinate against its range.
///
/// - NaN or infinite gives [`EvalError::NonFinite`].
/// - A periodic direction (`period` is `Some`) accepts every finite value.
/// - Otherwise a value beyond a finite end by more than [`SURFACE_PARAMETER_RELATIVE_SLACK`]
///   (scaled) gives [`EvalError::ParameterOutOfRange`].
///
/// # Errors
/// As listed above.
#[inline]
pub fn check_surface_parameter(
    range: Interval,
    period: Option<f64>,
    t: f64,
) -> Result<(), EvalError> {
    if !t.is_finite() {
        return Err(EvalError::NonFinite);
    }
    if period.is_some() {
        return Ok(());
    }
    let mut scale: f64 = 1.0;
    if range.start.is_finite() {
        scale = scale.max(range.start.abs());
    }
    if range.end.is_finite() {
        scale = scale.max(range.end.abs());
    }
    let slack = SURFACE_PARAMETER_RELATIVE_SLACK * scale;
    if t < range.start - slack || t > range.end + slack {
        return Err(EvalError::ParameterOutOfRange { parameter: t });
    }
    Ok(())
}

/// Validates a surface parameter pair: [`check_surface_parameter`] on each coordinate.
///
/// # Errors
/// As [`check_surface_parameter`].
#[inline]
pub fn check_uv(
    u_range: Interval,
    v_range: Interval,
    period_u: Option<f64>,
    period_v: Option<f64>,
    uv: Point2,
) -> Result<(), EvalError> {
    check_surface_parameter(u_range, period_u, uv.x)?;
    check_surface_parameter(v_range, period_v, uv.y)
}

/// Validates the shape of a batch: an empty input fails first, then the output slice must
/// match the input in length.
///
/// # Errors
/// [`EvalError::EmptyInput`] for an empty input, [`EvalError::LengthMismatch`] when the
/// lengths differ.
#[inline]
pub fn check_batch(input_len: usize, output_len: usize) -> Result<(), EvalError> {
    if input_len == 0 {
        return Err(EvalError::EmptyInput);
    }
    if input_len == output_len {
        Ok(())
    } else {
        Err(EvalError::LengthMismatch {
            expected: input_len,
            actual: output_len,
        })
    }
}

/// Runs a single-output batch: checks its shape with [`check_batch`], validates every input
/// in order with `validate`, and only then writes `compute(input)` for each element.
///
/// A rejected element therefore leaves `out` exactly as it was. Only a failure of `compute`
/// itself (an evaluation failure after every input was accepted) can stop the batch after
/// some writes.
///
/// # Errors
/// As [`check_batch`], the first error returned by `validate`, or the first error returned
/// by `compute`.
#[inline]
pub fn run_batch<I: Copy, O>(
    inputs: &[I],
    out: &mut [O],
    mut validate: impl FnMut(I) -> Result<(), EvalError>,
    mut compute: impl FnMut(I) -> Result<O, EvalError>,
) -> Result<(), EvalError> {
    check_batch(inputs.len(), out.len())?;
    for &i in inputs {
        validate(i)?;
    }
    for (o, &i) in out.iter_mut().zip(inputs) {
        *o = compute(i)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::point::Point3;

    #[test]
    fn surface_parameter_checks() {
        let r = Interval::new(0.0, 1.0);
        assert_eq!(check_surface_parameter(r, None, 0.5), Ok(()));
        assert_eq!(check_surface_parameter(r, None, 1.0 + 1e-11), Ok(()));
        assert_eq!(
            check_surface_parameter(r, None, 1.0 + 1e-9),
            Err(EvalError::ParameterOutOfRange {
                parameter: 1.0 + 1e-9
            })
        );
        assert_eq!(check_surface_parameter(r, Some(1.0), 7.0), Ok(()));
        assert_eq!(
            check_surface_parameter(r, None, f64::NAN),
            Err(EvalError::NonFinite)
        );
        assert_eq!(
            check_surface_parameter(Interval::UNBOUNDED, None, -1e300),
            Ok(())
        );
        assert!(check_uv(r, r, None, None, Point2::new(0.5, 2.0)).is_err());
    }

    #[test]
    fn batch_shape() {
        assert_eq!(check_batch(3, 3), Ok(()));
        assert_eq!(check_batch(0, 0), Err(EvalError::EmptyInput));
        assert_eq!(check_batch(0, 2), Err(EvalError::EmptyInput));
        assert_eq!(
            check_batch(3, 2),
            Err(EvalError::LengthMismatch {
                expected: 3,
                actual: 2
            })
        );
        let mut out = [7.0, 8.0];
        let r = run_batch(
            &[1.0, -1.0],
            &mut out,
            |x: f64| {
                if x < 0.0 {
                    Err(EvalError::NonFinite)
                } else {
                    Ok(())
                }
            },
            |x| Ok(x * 2.0),
        );
        assert_eq!(r, Err(EvalError::NonFinite));
        assert_eq!(out, [7.0, 8.0]);
        assert_eq!(
            EvalError::InvalidTolerance.to_string(),
            "argument 'tolerance' is invalid"
        );
    }

    #[test]
    fn segment_rule_is_a_distance() {
        let (a, b) = (Point3::ORIGIN, Point3::new(1e-6, 0.0, 0.0));
        let at = |t: f64| Point3::new(t * 1e-6, 0.0, 0.0);
        assert!(segment_parameter_valid(1.0 + 1e-5, at(1.0 + 1e-5), a, b));
        assert!(!segment_parameter_valid(1.0 + 1e-3, at(1.0 + 1e-3), a, b));
        assert!(segment_parameter_valid(f64::NAN, at(f64::NAN), a, b));
        assert!(segment_parameter_valid(-0.0, at(0.0), a, b));
    }

    #[test]
    fn angle_rule_wraps_by_turns() {
        use std::f64::consts::{FRAC_PI_2, TAU};
        let p = |a: f64| Point2::new(a.cos(), a.sin());
        let (s, e) = (p(0.0), p(FRAC_PI_2));
        assert_eq!(
            angle_parameter_check(TAU + 0.1, 0.0, FRAC_PI_2, || p(TAU + 0.1), s, e),
            Ok(())
        );
        assert_eq!(
            angle_parameter_check(-0.1, 0.0, FRAC_PI_2, || p(-0.1), s, e),
            Err(EvalError::ParameterOutOfRange { parameter: -0.1 })
        );
        assert_eq!(
            angle_parameter_check(f64::NAN, 0.0, FRAC_PI_2, || p(f64::NAN), s, e),
            Ok(())
        );
        assert_eq!(
            angle_parameter_check(f64::INFINITY, 0.0, TAU, || p(0.0), s, s),
            Err(EvalError::NonFinite)
        );
        assert_eq!(
            angle_parameter_check(3.0 * std::f64::consts::PI, 0.0, TAU, || p(0.0), s, s),
            Ok(())
        );
    }
}
