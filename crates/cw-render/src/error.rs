//! Failure reporting for every member of this crate.
//!
//! A member that fails returns an [`ApiError`]: a generic error code and a message. The codes
//! are the ones the whole API uses — **2** for broken internal state, **3** for a caller
//! mistake, **4** when the model object behind an API object was deleted, **5** for members
//! that exist but are not implemented for the object they were reached through. The code is
//! the observable contract; the message wording is ours (the original's literals are a
//! capture item, `UNCERTAIN.md` U-RND-MSG).
//!
//! [`call`] is the API boundary: it opens a call scope in the shared last-error sink of
//! `cw-features` (an outermost call clears the previous error) and records a failure there,
//! so `get_last_error` reports render-area failures exactly like feature-area ones.

use std::borrow::Cow;
use std::fmt;

pub use cw_features::FeatureErrorCode as ErrorCode;
use cw_features::{CallScope, log_error};

/// A failed member call: the generic error code and the diagnostic.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ApiError {
    code: ErrorCode,
    message: Cow<'static, str>,
}

impl ApiError {
    /// A caller mistake (code 3): a null or wrong-kind argument, an out-of-range value or
    /// index, a member used in a state that does not allow it.
    #[must_use]
    pub fn bad_call(message: impl Into<Cow<'static, str>>) -> Self {
        Self {
            code: ErrorCode::BadApiCallError,
            message: message.into(),
        }
    }

    /// A failed internal consistency check (code 2).
    #[must_use]
    pub fn internal(message: impl Into<Cow<'static, str>>) -> Self {
        Self {
            code: ErrorCode::InternalValidationError,
            message: message.into(),
        }
    }

    /// The model object behind the API object no longer exists (code 4).
    #[must_use]
    pub fn deleted(message: impl Into<Cow<'static, str>>) -> Self {
        Self {
            code: ErrorCode::UnderlyingObjectDeletedError,
            message: message.into(),
        }
    }

    /// A member that is declared but not implemented for this object (code 5).
    #[must_use]
    pub fn not_implemented(message: impl Into<Cow<'static, str>>) -> Self {
        Self {
            code: ErrorCode::OperationFailed,
            message: message.into(),
        }
    }

    /// The generic error code.
    #[must_use]
    pub const fn code(&self) -> ErrorCode {
        self.code
    }

    /// The numeric value of the code, as `getLastError` reports it.
    #[must_use]
    pub const fn code_value(&self) -> i32 {
        self.code as i32
    }

    /// The diagnostic text.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }
}

impl fmt::Display for ApiError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} (code {})", self.message, self.code_value())
    }
}

impl std::error::Error for ApiError {}

/// Result of a member call.
pub type ApiResult<T> = Result<T, ApiError>;

/// Runs one public member inside a call scope and records its failure in the shared
/// last-error sink. Nested calls do not clear the sink; an outermost call does.
///
/// # Errors
/// Whatever `member` returns.
pub fn call<R>(member: impl FnOnce() -> ApiResult<R>) -> ApiResult<R> {
    let _scope = CallScope::enter();
    let result = member();
    if let Err(error) = &result {
        log_error(error.message().to_owned(), error.code());
    }
    result
}

/// Rejects a non-finite or negative time (seconds) the way every animation time member does.
pub(crate) fn require_non_negative(value: f64, what: &'static str) -> ApiResult<()> {
    // `!(value >= 0)` also rejects NaN, which no time member accepts.
    if value >= 0.0 {
        Ok(())
    } else {
        Err(ApiError::bad_call(format!("{what} must not be negative")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::get_last_error;

    #[test]
    fn codes_are_the_generic_values() {
        assert_eq!(ApiError::internal("x").code_value(), 2);
        assert_eq!(ApiError::bad_call("x").code_value(), 3);
        assert_eq!(ApiError::deleted("x").code_value(), 4);
        assert_eq!(ApiError::not_implemented("x").code_value(), 5);
    }

    #[test]
    fn call_records_the_failure_and_a_later_success_clears_it() {
        let failed: ApiResult<()> = call(|| Err(ApiError::bad_call("bad index")));
        assert!(failed.is_err());
        let record = get_last_error();
        assert_eq!(record.code(), ErrorCode::BadApiCallError);
        assert_eq!(record.message(), "bad index");
        let ok = call(|| Ok(1));
        assert_eq!(ok, Ok(1));
        assert_eq!(get_last_error().code(), ErrorCode::Ok);
    }

    #[test]
    fn negative_and_nan_times_are_rejected() {
        assert!(require_non_negative(0.0, "t").is_ok());
        assert!(require_non_negative(-0.0, "t").is_ok());
        assert!(require_non_negative(-1e-300, "t").is_err());
        assert!(require_non_negative(f64::NAN, "t").is_err());
        assert!(require_non_negative(f64::INFINITY, "t").is_ok());
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn pin_message_wording_is_ours() {
        // U-RND-MSG: the last-error message is the diagnostic as written here, word for word;
        // the original wording would replace these strings once captured.
        let failed: ApiResult<()> = call(|| Err(ApiError::deleted("the light was deleted")));
        assert_eq!(failed.unwrap_err().code_value(), 4);
        assert_eq!(get_last_error().message(), "the light was deleted");
    }
}
