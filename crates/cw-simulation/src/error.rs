//! The simulation API error model (§1.2 of the reference).
//!
//! Every failed member throws an exception carrying a code and a message; the catch
//! handler records `code` and `message` as the thread's last error and the member
//! returns its zero value (`false`, null, 0, empty string, or the member's initial
//! result — [`cw_units::API_FAILURE_VALUE`] for the expression members). "Returns
//! false" and "returns null" in the API documentation therefore always mean "zero
//! value plus last error"; no member fails silently for a caller mistake.
//!
//! The codes are:
//!
//! | Code | Name | Used for |
//! |---|---|---|
//! | 1 | `UnexpectedError` | catch-all handlers only |
//! | 2 | `InternalValidationError` | broken invariants; the text starts with the code-2 tag and the failing expression |
//! | 3 | `BadApiCallError` | almost every argument or state check a caller can trigger |
//! | 4 | `UnderlyingObjectDeletedError` | the API object's native entity is gone |
//! | 5 | `OperationFailed` | members that are declared but not implemented |
//! | 6 | `ExpressionError` | `SimUnitsManager.evaluateExpression` |
//!
//! One known caller-triggerable code 2: `getForceUnitString` with an out-of-enum
//! force unit. Code 1 only arises from catch-all handlers.

/// `UnexpectedError`: only from catch-all handlers and one deliberate log.
pub const UNEXPECTED_ERROR_CODE: i32 = 1;
/// `InternalValidationError`: broken invariants.
pub const INTERNAL_VALIDATION_ERROR_CODE: i32 = 2;
/// `BadApiCallError`: almost every caller argument or state check.
pub const BAD_API_CALL_ERROR_CODE: i32 = 3;
/// `UnderlyingObjectDeletedError`: the native entity is gone.
pub const UNDERLYING_OBJECT_DELETED_ERROR_CODE: i32 = 4;
/// `OperationFailed`: declared but not implemented.
pub const OPERATION_FAILED_ERROR_CODE: i32 = 5;
/// `ExpressionError`: expression evaluation failure.
pub const EXPRESSION_ERROR_CODE: i32 = 6;

/// The tag every code-2 message starts with, followed by the failing expression.
pub const INTERNAL_VALIDATION_TAG: &str = "Internal validation error: ";

/// The one fixed developer message the not-implemented members share.
///
/// The message texts are developer English literals in the reference binary's read-only
/// data; the differential harness takes the byte-parity texts from the binary as
/// fixtures. This constant is the port's copy of that single shared message.
pub const NOT_IMPLEMENTED_MESSAGE: &str = "The operation is not implemented.";

/// The six error codes of the simulation API, with their numeric values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ErrorCode {
    /// Code 1, `UnexpectedError`.
    Unexpected = UNEXPECTED_ERROR_CODE,
    /// Code 2, `InternalValidationError`.
    InternalValidation = INTERNAL_VALIDATION_ERROR_CODE,
    /// Code 3, `BadApiCallError`.
    BadApiCall = BAD_API_CALL_ERROR_CODE,
    /// Code 4, `UnderlyingObjectDeletedError`.
    UnderlyingObjectDeleted = UNDERLYING_OBJECT_DELETED_ERROR_CODE,
    /// Code 5, `OperationFailed`.
    OperationFailed = OPERATION_FAILED_ERROR_CODE,
    /// Code 6, `ExpressionError`.
    Expression = EXPRESSION_ERROR_CODE,
}

impl ErrorCode {
    /// All six codes, in numeric order.
    pub const ALL: [ErrorCode; 6] = [
        ErrorCode::Unexpected,
        ErrorCode::InternalValidation,
        ErrorCode::BadApiCall,
        ErrorCode::UnderlyingObjectDeleted,
        ErrorCode::OperationFailed,
        ErrorCode::Expression,
    ];

    /// The code for an API integer; `None` outside 1..=6.
    #[must_use]
    pub const fn from_api(v: i32) -> Option<Self> {
        Some(match v {
            1 => Self::Unexpected,
            2 => Self::InternalValidation,
            3 => Self::BadApiCall,
            4 => Self::UnderlyingObjectDeleted,
            5 => Self::OperationFailed,
            6 => Self::Expression,
            _ => return None,
        })
    }

    /// The numeric value the bindings expose.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

/// A recorded failure: an error code plus the developer message text.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SimError {
    code: ErrorCode,
    message: String,
}

impl SimError {
    /// A new error with the given code and message.
    #[must_use]
    pub fn new(code: ErrorCode, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
        }
    }

    /// The error code.
    #[must_use]
    pub const fn code(&self) -> ErrorCode {
        self.code
    }

    /// The message text.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }

    /// The text the Python binding raises for this error: `"<code> : <message>"`.
    #[must_use]
    pub fn runtime_message(&self) -> String {
        format!("{} : {}", self.code.api_value(), self.message)
    }
}

impl core::fmt::Display for SimError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{} : {}", self.code.api_value(), self.message)
    }
}

/// Builds the code-2 message: the fixed tag followed by the failing expression.
#[must_use]
pub fn internal_validation_message(expression: &str) -> String {
    format!("{INTERNAL_VALIDATION_TAG}{expression}")
}

/// Builds the code-3 message of an out-of-range numeric property: the property name, a
/// fixed phrase announcing the valid values, and the range's own text form (§6.0).
#[must_use]
pub fn range_message(property: &str, range_description: &str) -> String {
    format!("{property} is out of range; the valid values are {range_description}")
}

/// The thread's last error, with the precedence rule of the reference's error logger.
///
/// When a new error with a code other than 3 is recorded while the current last error
/// already has code 3, the new one is **dropped** and the code-3 error stays; in every
/// other case the new error replaces the old one. A port must reproduce this, because a
/// catch-all handler (code 1) running after a code-3 throw would otherwise mask it.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct LastError {
    current: Option<SimError>,
}

impl LastError {
    /// An empty last-error state.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Records an error under the precedence rule; returns `true` when it replaced or
    /// became the current error, `false` when the precedence rule dropped it.
    pub fn record(&mut self, error: SimError) -> bool {
        let dropped = self
            .current
            .as_ref()
            .is_some_and(|cur| cur.code == ErrorCode::BadApiCall)
            && error.code != ErrorCode::BadApiCall;
        if dropped {
            false
        } else {
            self.current = Some(error);
            true
        }
    }

    /// The current last error, if any.
    #[must_use]
    pub fn get(&self) -> Option<&SimError> {
        self.current.as_ref()
    }

    /// Clears the last error (the API layer clears it when a call begins).
    pub fn clear(&mut self) {
        self.current = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The six codes carry the settled numeric values.
    #[test]
    fn code_values() {
        assert_eq!(UNEXPECTED_ERROR_CODE, 1);
        assert_eq!(INTERNAL_VALIDATION_ERROR_CODE, 2);
        assert_eq!(BAD_API_CALL_ERROR_CODE, 3);
        assert_eq!(UNDERLYING_OBJECT_DELETED_ERROR_CODE, 4);
        assert_eq!(OPERATION_FAILED_ERROR_CODE, 5);
        assert_eq!(EXPRESSION_ERROR_CODE, 6);
        assert_eq!(ErrorCode::from_api(1), Some(ErrorCode::Unexpected));
        assert_eq!(ErrorCode::from_api(6), Some(ErrorCode::Expression));
        assert_eq!(ErrorCode::from_api(0), None);
        assert_eq!(ErrorCode::from_api(7), None);
        assert_eq!(ErrorCode::OperationFailed.api_value(), 5);
    }

    /// The runtime message the Python binding raises is `"<code> : <message>"`.
    #[test]
    fn runtime_message_format() {
        let err = SimError::new(ErrorCode::BadApiCall, "bad argument");
        assert_eq!(err.runtime_message(), "3 : bad argument");
        assert_eq!(err.to_string(), "3 : bad argument");
    }

    /// A code-2 message starts with the fixed tag and the failing expression.
    #[test]
    fn internal_validation_message_shape() {
        let msg = internal_validation_message("x + y");
        assert!(msg.starts_with(INTERNAL_VALIDATION_TAG));
        assert!(msg.ends_with("x + y"));
        assert_eq!(msg, format!("{INTERNAL_VALIDATION_TAG}x + y"));
    }

    /// Precedence: a non-code-3 error is dropped while the current error has code 3.
    #[test]
    fn precedence_drops_non_three_while_current_is_three() {
        let mut state = LastError::new();
        state.record(SimError::new(ErrorCode::BadApiCall, "first"));
        // A catch-all handler running after the code-3 throw must not mask it.
        assert!(!state.record(SimError::new(ErrorCode::Unexpected, "catch-all")));
        assert_eq!(state.get().unwrap().code(), ErrorCode::BadApiCall);
        assert_eq!(state.get().unwrap().message(), "first");
        // A code-6 error is dropped the same way.
        assert!(!state.record(SimError::new(ErrorCode::Expression, "expr")));
        assert_eq!(state.get().unwrap().code(), ErrorCode::BadApiCall);
    }

    /// Precedence: another code-3 error replaces the current one.
    #[test]
    fn precedence_three_replaces_three() {
        let mut state = LastError::new();
        state.record(SimError::new(ErrorCode::BadApiCall, "first"));
        assert!(state.record(SimError::new(ErrorCode::BadApiCall, "second")));
        assert_eq!(state.get().unwrap().message(), "second");
    }

    /// Precedence: with any other current code the new error replaces it.
    #[test]
    fn precedence_replaces_non_three_current() {
        let mut state = LastError::new();
        // A code-3 current does not block another code-3.
        state.record(SimError::new(ErrorCode::BadApiCall, "caller"));
        assert!(state.record(SimError::new(ErrorCode::BadApiCall, "second")));
        assert_eq!(state.get().unwrap().message(), "second");
        // A code-1 after a code-5 replaces it.
        let mut other = LastError::new();
        other.record(SimError::new(
            ErrorCode::OperationFailed,
            NOT_IMPLEMENTED_MESSAGE,
        ));
        assert!(other.record(SimError::new(ErrorCode::Unexpected, "again")));
        assert_eq!(other.get().unwrap().code(), ErrorCode::Unexpected);
    }

    /// With no current error every code is recorded.
    #[test]
    fn precedence_records_into_empty_state() {
        let mut state = LastError::new();
        assert!(state.record(SimError::new(ErrorCode::InternalValidation, "broken")));
        assert_eq!(
            state.get().unwrap().code(),
            ErrorCode::InternalValidation,
            "code 2 records into an empty state"
        );
        state.clear();
        assert!(state.get().is_none(), "clear empties the state");
    }

    /// The range message names the property, the fixed phrase and the range text.
    #[test]
    fn range_message_shape() {
        let msg = range_message("contactDetectionTolerance", "[0, 1000000]");
        assert_eq!(
            msg,
            "contactDetectionTolerance is out of range; the valid values are [0, 1000000]"
        );
    }
}
