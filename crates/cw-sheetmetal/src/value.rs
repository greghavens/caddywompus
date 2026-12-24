//! Shared member plumbing: evaluating a [`ValueInput`] in its member's unit context, and
//! the API boundary every public member that can fail runs inside.
//!
//! A real is already in internal units (cm for lengths, radians for angles, unitless for
//! counts and fractions, §1.5). An expression string reads a bare number in the member's
//! own unit — millimetres for a length (centimetres for the lofted flange's facet distance
//! and chord tolerance), radians for an angle — whatever the design's display units;
//! explicit units win, and a result of the wrong dimension or an unknown identifier does
//! not evaluate. Non-finite results never evaluate. Values are evaluated in the design's
//! parameter scope (`Thickness` and the `dN` parameters, `crate::parameters`).

use cw_features::{CallScope, log_error};

use crate::error::SheetMetalError;

/// The unit context of a length member: a bare number is in millimetres.
pub(crate) const LENGTH: &str = "mm";
/// The unit context of the lofted flange's facet distance and chord tolerance: a bare
/// number is in centimetres.
pub(crate) const LOFT_LENGTH: &str = "cm";
/// The unit context of an angle member: a bare number is in radians.
pub(crate) const ANGLE: &str = "rad";
/// The unit context of a unitless member (counts, fractions).
pub(crate) const UNITLESS: &str = "";

/// The API boundary of a public member: the member runs inside a [`CallScope`] (the
/// outermost call clears the last-error record before it runs, nested calls do not), and
/// a failure is logged with its message and code, so the last-error record matches the
/// returned result. Logging keeps an earlier code-3 record when a nested member logs a
/// different code.
pub(crate) fn api<R>(
    member: impl FnOnce() -> Result<R, SheetMetalError>,
) -> Result<R, SheetMetalError> {
    let _scope = CallScope::enter();
    let result = member();
    if let Err(error) = &result {
        log_error(error.message(), error.code());
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parameters::Scope;
    use cw_features::{FeatureErrorCode, ValueInput, get_last_error};

    fn evaluate(value: &ValueInput, units: &str) -> Option<f64> {
        Scope::empty().evaluate(value, units)
    }

    #[test]
    fn expressions_evaluate_in_their_unit_context() {
        let length = |text: &str| evaluate(&ValueInput::Expression(text.to_owned()), LENGTH);
        let angle = |text: &str| evaluate(&ValueInput::Expression(text.to_owned()), ANGLE);
        // A bare length is in millimetres.
        assert!((length("2").unwrap() - 0.2).abs() < 1e-12);
        assert!((length("10 mm").unwrap() - 1.0).abs() < 1e-12);
        assert!((length("2 cm").unwrap() - 2.0).abs() < 1e-12);
        // A length member refuses an angle and an unknown identifier.
        assert_eq!(length("25 deg"), None);
        assert_eq!(length("width"), None);
        // An angle string reads a bare number in radians (measured); explicit degrees
        // convert.
        assert!((angle("1.5").unwrap() - 1.5).abs() < 1e-12);
        assert!((angle("180 deg").unwrap() - std::f64::consts::PI).abs() < 1e-12);
        assert_eq!(angle("2 cm"), None);
        // Non-finite reals never evaluate.
        assert_eq!(evaluate(&ValueInput::Real(f64::NAN), LENGTH), None);
        assert_eq!(evaluate(&ValueInput::Real(f64::INFINITY), LENGTH), None);
        assert_eq!(evaluate(&ValueInput::Real(-3.0), LENGTH), Some(-3.0));
    }

    #[test]
    fn the_boundary_keeps_the_last_error_consistent() {
        // A failure is logged...
        let failed: Result<(), _> = api(|| Err(SheetMetalError::BadApi("first failure")));
        assert!(failed.is_err());
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(get_last_error().message(), "first failure");
        // ...a successful outermost call clears it...
        api(|| Ok::<_, SheetMetalError>(())).unwrap();
        assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
        // ...and a different failure replaces it.
        let failed: Result<(), _> = api(|| Err(SheetMetalError::InternalValidation("x")));
        assert!(failed.is_err());
        assert_eq!(
            get_last_error().code(),
            FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn nested_members_keep_the_outer_code_three() {
        // A nested member's code-3 failure survives a later code-2 log in the same call,
        // and the nested call does not clear the record.
        let result: Result<(), SheetMetalError> = api(|| {
            let inner: Result<(), _> = api(|| Err(SheetMetalError::BadApi("inner")));
            assert!(inner.is_err());
            api(|| Ok::<_, SheetMetalError>(())).unwrap();
            assert_eq!(get_last_error().message(), "inner");
            Err(SheetMetalError::InternalValidation("outer"))
        });
        assert!(result.is_err());
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(get_last_error().message(), "inner");
    }
}
