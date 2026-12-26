//! The error model of the script host and the binding layer.
//!
//! A failed API member records a last error of *(code, description)* on the calling thread
//! and returns null, false or an empty result; the host shares the feature layer's
//! last-error sink (`cw_features::error`), so one `getLastError` reflects every layer with
//! the same rules: an outermost call clears the record, nested calls do not, and a stored
//! code-3 error is kept when a later error of another code is logged inside the same call.
//!
//! The Python binding turns a non-zero code into `RuntimeError` whose text is the decimal
//! code, a space, a colon, a space, then the description ([`runtime_error_text`]).

use std::fmt;

use cw_features::error::{CallScope, FeatureErrorCode, get_last_error, log_error};

/// The numeric error codes the host reports (`cw::core::GenericErrors`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ErrorCode {
    /// No error occurred.
    Ok = 0,
    /// An unexpected failure.
    Unexpected = 1,
    /// An internal consistency check failed.
    InternalValidation = 2,
    /// The caller passed a bad argument or called in a wrong state.
    BadApiCall = 3,
    /// The object no longer exists.
    ObjectDeleted = 4,
    /// The operation itself failed.
    OperationFailed = 5,
    /// An expression could not be evaluated.
    ExpressionError = 6,
    /// The geometry is invalid.
    InvalidGeometry = 7,
    /// A failure particular to one class.
    ClassSpecific = 100,
    /// A failure particular to one member.
    FunctionSpecific = 200,
}

impl ErrorCode {
    /// The numeric value.
    #[must_use]
    pub const fn value(self) -> i32 {
        self as i32
    }

    const fn sink_code(self) -> FeatureErrorCode {
        match self {
            Self::Ok => FeatureErrorCode::Ok,
            Self::Unexpected => FeatureErrorCode::UnexpectedError,
            Self::InternalValidation => FeatureErrorCode::InternalValidationError,
            Self::BadApiCall => FeatureErrorCode::BadApiCallError,
            Self::ObjectDeleted => FeatureErrorCode::UnderlyingObjectDeletedError,
            Self::OperationFailed => FeatureErrorCode::OperationFailed,
            Self::ExpressionError => FeatureErrorCode::ExpressionError,
            Self::InvalidGeometry => FeatureErrorCode::InvalidGeometryError,
            Self::ClassSpecific => FeatureErrorCode::ClassSpecificError,
            Self::FunctionSpecific => FeatureErrorCode::FunctionSpecificError,
        }
    }
}

/// A failed host member: the code and the description recorded as the last error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AddinError {
    code: ErrorCode,
    message: String,
}

impl AddinError {
    /// An error with this code and description.
    #[must_use]
    pub fn new(code: ErrorCode, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
        }
    }

    /// A bad API call (code 3).
    #[must_use]
    pub fn bad_call(message: impl Into<String>) -> Self {
        Self::new(ErrorCode::BadApiCall, message)
    }

    /// An internal validation failure (code 2).
    #[must_use]
    pub fn internal(message: impl Into<String>) -> Self {
        Self::new(ErrorCode::InternalValidation, message)
    }

    /// The code.
    #[must_use]
    pub const fn code(&self) -> ErrorCode {
        self.code
    }

    /// The description.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }

    /// The text the Python binding raises for this error.
    #[must_use]
    pub fn runtime_error_text(&self) -> String {
        runtime_error_text(self.code.value(), &self.message)
    }
}

impl fmt::Display for AddinError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} (code {})", self.message, self.code.value())
    }
}

impl std::error::Error for AddinError {}

/// The result of a host member.
pub type AddinResult<T> = Result<T, AddinError>;

/// Runs one public member at the API boundary: an outermost call clears the last error
/// before the member runs, and a failure is recorded into the shared sink.
pub(crate) fn api<R>(member: impl FnOnce() -> AddinResult<R>) -> AddinResult<R> {
    let _scope = CallScope::enter();
    let result = member();
    if let Err(error) = &result {
        log_error(error.message.clone(), error.code.sink_code());
    }
    result
}

/// The last error recorded on this thread, as *(code, description)*; code 0 means none.
#[must_use]
pub fn last_error() -> (i32, String) {
    let record = get_last_error();
    (record.code() as i32, record.message().to_owned())
}

/// The `RuntimeError` text of the Python binding: the decimal code, the three characters
/// space, colon, space, and the description.
#[must_use]
pub fn runtime_error_text(code: i32, description: &str) -> String {
    format!("{code} : {description}")
}

/// The check every Python wrapper makes after its native call: `None` when the last error
/// is clear, otherwise the `RuntimeError` text (the call's own result is then discarded).
#[must_use]
pub fn check_last_error() -> Option<String> {
    let (code, description) = last_error();
    (code != 0).then(|| runtime_error_text(code, &description))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn runtime_error_text_joins_code_and_description() {
        assert_eq!(runtime_error_text(3, "bad index"), "3 : bad index");
        assert_eq!(
            AddinError::internal("broken").runtime_error_text(),
            "2 : broken"
        );
    }

    #[test]
    fn api_records_failures_and_clears_on_success() {
        let failed: AddinResult<()> = api(|| Err(AddinError::bad_call("nope")));
        assert!(failed.is_err());
        assert_eq!(last_error(), (3, "nope".to_owned()));
        assert_eq!(check_last_error().as_deref(), Some("3 : nope"));
        api(|| Ok(())).unwrap();
        assert_eq!(last_error().0, 0);
        assert_eq!(check_last_error(), None);
    }

    #[test]
    fn inner_code_three_survives_outer_code_two() {
        let result: AddinResult<()> = api(|| {
            let _inner: AddinResult<()> = api(|| Err(AddinError::bad_call("inner")));
            Err(AddinError::internal("outer"))
        });
        assert!(result.is_err());
        assert_eq!(last_error(), (3, "inner".to_owned()));
    }

    #[test]
    fn every_code_is_recorded_with_its_public_value() {
        for (code, value) in [
            (ErrorCode::Ok, 0),
            (ErrorCode::Unexpected, 1),
            (ErrorCode::InternalValidation, 2),
            (ErrorCode::BadApiCall, 3),
            (ErrorCode::ObjectDeleted, 4),
            (ErrorCode::OperationFailed, 5),
            (ErrorCode::ExpressionError, 6),
            (ErrorCode::InvalidGeometry, 7),
            (ErrorCode::ClassSpecific, 100),
            (ErrorCode::FunctionSpecific, 200),
        ] {
            assert_eq!(code.value(), value);
            let failed: AddinResult<()> = api(|| Err(AddinError::new(code, "failed")));
            assert!(failed.is_err());
            assert_eq!(last_error(), (value, "failed".to_owned()));
        }
    }
}
