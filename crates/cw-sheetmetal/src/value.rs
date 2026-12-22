//! Shared member plumbing: evaluating a [`ValueInput`] in its member's unit context, and
//! the API boundary every public member that can fail runs inside.
//!
//! A real is already in internal units (cm for lengths, radians for angles, unitless for
//! counts and fractions, §1.5). An expression string is evaluated with no variables in
//! scope: bare numbers read in the member's default unit (cm for lengths, **degrees** for
//! angles, §6.5), explicit units win, and a result of the wrong dimension or an unknown
//! identifier does not evaluate. Non-finite results never evaluate.

use cw_expr::{NoVariables, evaluate_expression};
use cw_features::{CallScope, ValueInput, log_error};
use cw_units::{UnitContext, UnitSystem};

use crate::error::SheetMetalError;

/// The unit context of a length member: bare numbers in cm.
pub(crate) const LENGTH: &str = "cm";
/// The unit context of an angle member: bare numbers in degrees, the value in radians.
pub(crate) const ANGLE: &str = "deg";
/// The unit context of a unitless member (counts, fractions).
pub(crate) const UNITLESS: &str = "";

fn unit_context() -> UnitContext {
    UnitContext::for_system(UnitSystem::CentimeterGram)
}

/// The value of `value` in internal units, or `None` when it does not evaluate in the
/// `units` context (wrong dimension, unknown identifier, parse error) or is not finite.
pub(crate) fn evaluate(value: &ValueInput, units: &str) -> Option<f64> {
    let number = match value {
        ValueInput::Real(number) => *number,
        ValueInput::Expression(text) => {
            evaluate_expression(text, units, &unit_context(), &NoVariables).ok()?
        }
    };
    number.is_finite().then_some(number)
}

/// The API boundary of a public member: the member runs inside a [`CallScope`] (the
/// outermost call clears the last-error record before it runs, nested calls do not), and
/// a failure is logged with its message and code, so the last-error record matches the
/// returned result. Logging keeps an earlier code-3 record when a nested member logs a
/// different code (the `logError` rule).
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
    use cw_features::{FeatureErrorCode, get_last_error};

    #[test]
    fn expressions_evaluate_in_their_unit_context() {
        let length = |text: &str| evaluate(&ValueInput::Expression(text.to_owned()), LENGTH);
        let angle = |text: &str| evaluate(&ValueInput::Expression(text.to_owned()), ANGLE);
        assert_eq!(length("2"), Some(2.0));
        assert!((length("10 mm").unwrap() - 1.0).abs() < 1e-12);
        // A length member refuses an angle and an unknown identifier.
        assert_eq!(length("25 deg"), None);
        assert_eq!(length("width"), None);
        // An angle string reads bare numbers in degrees and evaluates to radians.
        assert!((angle("180").unwrap() - std::f64::consts::PI).abs() < 1e-12);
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
