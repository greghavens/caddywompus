//! Curve and surface evaluator traits.
//!
//! These traits are the contract between geometry producers (NURBS, analytic curves and
//! surfaces, B-Rep edges and faces) and every consumer (meshing, intersection, CAM, the API
//! layer). They mirror the method set of Fusion's curve and surface evaluators, adapted to
//! Rust:
//!
//! - A small set of **required** methods: the natural parameter range, one combined
//!   point-and-derivatives evaluation ([`CurveEvaluator::evaluate`],
//!   [`SurfaceEvaluator::evaluate`]) and the inverse (parameter at point).
//! - Everything else is a **provided** method built on those (tangent, curvature, normals,
//!   principal curvatures, arc length, parameter at length, strokes, batch versions). An
//!   implementor overrides a provided method when it has a closed form or a faster path.
//! - **Batch** methods take an input slice and write into caller-owned output slices of the
//!   same length, so evaluating many parameters never allocates. Only
//!   [`CurveEvaluator::strokes`] and the trimmed-piece queries
//!   ([`SurfaceEvaluator::iso_curve_spans`], [`SurfaceEvaluator::model_curve_spans`]) write
//!   into a `Vec`, because their output length is not known in advance; the caller can reuse
//!   the same `Vec` across calls.
//!
//! Shared rules, decided in one place each so every implementation agrees:
//!
//! - Parameter validation: [`check_parameter`] / [`check_uv`].
//! - Batch handling: [`check_batch`] and [`run_batch`]. A batch stops at the first failing
//!   element: the writes before it remain in the caller's slice, later ones are never written.
//! - Units are centimetres and radians, as everywhere in this crate.

mod adapters;
mod curve;
pub mod numeric;
mod surface;

pub use adapters::{
    CurveOnSurface, IsoCurve, IsoDirection, iso_direction_from_flag, untrimmed_iso_curve_span,
};
pub use curve::{
    CurveDerivatives, CurveEvaluator, CurveEvaluator2, CurveEvaluator3, EndPoints, curve_curvature,
};
pub use surface::{
    NOT_PERIODIC_ARRAY_LEN, ParamAnomaly, Periodicity, PrincipalCurvatures,
    SURFACE_NORMAL_RELATIVE_TOLERANCE, Singularities, SurfaceDerivatives, SurfaceEvaluator,
    fusion_parametric_range, principal_curvatures, surface_curvature_sign, surface_normal,
};

use std::fmt;

use crate::interval::Interval;
use crate::point::Point2;

/// Failure of an evaluator call.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EvalError {
    /// A parameter lies outside the evaluator's parameter range.
    ParameterOutOfRange {
        /// The offending parameter (for surfaces, the offending coordinate).
        parameter: f64,
    },
    /// An input is NaN or infinite.
    NonFinite,
    /// A batch output slice does not have the same length as the input slice.
    LengthMismatch {
        /// Input length.
        expected: usize,
        /// Output length.
        actual: usize,
    },
    /// A tolerance argument is not strictly positive.
    InvalidTolerance,
    /// The geometry is degenerate at the requested parameter (for example a zero first
    /// derivative when a tangent is requested, or a zero normal).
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
            EvalError::InvalidTolerance => f.write_str("invalid argument 'tolerance'"),
            EvalError::Degenerate => f.write_str("degenerate geometry at the requested parameter"),
            EvalError::Unbounded => f.write_str("the parameter range is unbounded"),
            EvalError::NoSolution => f.write_str("no solution found"),
            EvalError::NotSupported => f.write_str("operation not supported by this evaluator"),
        }
    }
}

impl std::error::Error for EvalError {}

/// Relative slack allowed beyond the ends of a parameter range before a parameter counts as
/// out of range (scaled by `max(1, |start|, |end|)` over the finite ends). It absorbs rounding
/// in callers that compute end parameters.
pub const PARAMETER_RANGE_RELATIVE_SLACK: f64 = 1e-10;

/// Whether evaluating outside the parameter range fails (`true`) or extrapolates (`false`).
///
/// Confirmed against Fusion (UNCERTAIN.md item 18) for curve point evaluation, 2D and 3D
/// including batches: out-of-range parameters throw (details in the review registry), never
/// extrapolate. [`check_parameter`] honours this; [`check_uv`] applies it per coordinate as
/// cw-math's rule.
pub const OUT_OF_RANGE_FAILS: bool = true;

/// Validates a curve parameter against a parameter range.
///
/// - NaN or infinite `t` gives [`EvalError::NonFinite`].
/// - A periodic evaluator (`period` is `Some`) accepts every finite parameter.
/// - Otherwise, when [`OUT_OF_RANGE_FAILS`] holds, a parameter beyond a finite end by more than
///   [`PARAMETER_RANGE_RELATIVE_SLACK`] (scaled) gives [`EvalError::ParameterOutOfRange`].
///
/// Implementations should call this at the top of their `evaluate`.
///
/// # Errors
/// As listed above.
#[inline]
pub fn check_parameter(range: Interval, period: Option<f64>, t: f64) -> Result<(), EvalError> {
    if !t.is_finite() {
        return Err(EvalError::NonFinite);
    }
    if period.is_some() || !OUT_OF_RANGE_FAILS {
        return Ok(());
    }
    let mut scale: f64 = 1.0;
    if range.start.is_finite() {
        scale = scale.max(range.start.abs());
    }
    if range.end.is_finite() {
        scale = scale.max(range.end.abs());
    }
    let slack = PARAMETER_RANGE_RELATIVE_SLACK * scale;
    if t < range.start - slack || t > range.end + slack {
        return Err(EvalError::ParameterOutOfRange { parameter: t });
    }
    Ok(())
}

/// Validates a surface parameter pair: [`check_parameter`] on each coordinate.
///
/// # Errors
/// As [`check_parameter`].
#[inline]
pub fn check_uv(
    u_range: Interval,
    v_range: Interval,
    period_u: Option<f64>,
    period_v: Option<f64>,
    uv: Point2,
) -> Result<(), EvalError> {
    check_parameter(u_range, period_u, uv.x)?;
    check_parameter(v_range, period_v, uv.y)
}

/// Validates that a batch output slice matches its input slice in length. Empty batches are
/// valid (they succeed and write nothing).
///
/// # Errors
/// [`EvalError::LengthMismatch`] when the lengths differ.
#[inline]
pub fn check_batch(input_len: usize, output_len: usize) -> Result<(), EvalError> {
    if input_len == output_len {
        Ok(())
    } else {
        Err(EvalError::LengthMismatch {
            expected: input_len,
            actual: output_len,
        })
    }
}

/// Runs a single-output batch: validates lengths with [`check_batch`], then writes `f(input)`
/// for each element, stopping at the first error.
///
/// Partial-write contract: when an element fails, every write already made — each successful
/// element before the failing one — REMAINS in the caller's slice (not rolled back); elements
/// after the failure are never written; the `Err` returned is the first error only.
///
/// Confirmed against Fusion (UNCERTAIN.md item 18): the reference batch throws an out-of-range
/// error when any element is out of range and publishes no output — cw-math keeps the earlier
/// successful writes (divergence recorded, sentinel-output regression pins it). Scope note: the
/// range-check details are recorded in the review registry — they establish fail-not-extrapolate
/// but not cw-math's relative
/// `1e-10` slack (a cw-math design choice).
///
/// # Errors
/// [`EvalError::LengthMismatch`] or the first error returned by `f`.
#[inline]
pub fn run_batch<I: Copy, O>(
    inputs: &[I],
    out: &mut [O],
    mut f: impl FnMut(I) -> Result<O, EvalError>,
) -> Result<(), EvalError> {
    check_batch(inputs.len(), out.len())?;
    for (o, &i) in out.iter_mut().zip(inputs) {
        *o = f(i)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parameter_checks() {
        let r = Interval::new(0.0, 1.0);
        assert_eq!(check_parameter(r, None, 0.5), Ok(()));
        assert_eq!(check_parameter(r, None, 1.0 + 1e-11), Ok(()));
        assert_eq!(
            check_parameter(r, None, 1.0 + 1e-9),
            Err(EvalError::ParameterOutOfRange {
                parameter: 1.0 + 1e-9
            })
        );
        assert_eq!(check_parameter(r, Some(1.0), 7.0), Ok(()));
        assert_eq!(
            check_parameter(r, None, f64::NAN),
            Err(EvalError::NonFinite)
        );
        assert_eq!(check_parameter(Interval::UNBOUNDED, None, -1e300), Ok(()));
        let big = Interval::new(0.0, 1e6);
        assert_eq!(check_parameter(big, None, 1e6 + 1e-5), Ok(()));
        assert!(check_uv(r, r, None, None, Point2::new(0.5, 2.0)).is_err());
        assert_eq!(check_batch(3, 3), Ok(()));
        assert_eq!(
            check_batch(3, 2),
            Err(EvalError::LengthMismatch {
                expected: 3,
                actual: 2
            })
        );
        assert_eq!(
            EvalError::InvalidTolerance.to_string(),
            "invalid argument 'tolerance'"
        );
    }
}
