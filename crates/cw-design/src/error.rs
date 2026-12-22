//! The error model of the design layer.
//!
//! A failed API member returns null, false or an empty result and records a last error of
//! *(code, message)* on the thread (design-structure.md §2.2). The design layer shares the
//! last-error sink of the feature layer (`cw_features::error`), so one `getLastError`
//! reflects both layers, with the same precedence rule: a stored code-3 error is not
//! overwritten by a later error of another code inside the same outermost call.
//!
//! Codes used here: 2 (internal validation), 3 (bad API call), 4 (the object was deleted),
//! 6 (expression error) and 200 (a cyclic parameter reference).

use std::fmt;

use cw_features::error::{CallScope, FeatureErrorCode, log_error};

/// The numeric error codes the design layer reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ErrorCode {
    /// An unexpected failure.
    Unexpected = 1,
    /// An internal consistency check failed.
    InternalValidation = 2,
    /// The caller passed a bad argument or called in a wrong state.
    BadApiCall = 3,
    /// The object no longer exists.
    ObjectDeleted = 4,
    /// An expression could not be parsed, type-checked or evaluated.
    Expression = 6,
    /// A parameter expression references itself, directly or through others.
    CyclicParameterReference = 200,
}

impl ErrorCode {
    /// The numeric value.
    #[must_use]
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The code for a numeric value, `Unexpected` for a value the layer never reports.
    #[must_use]
    pub const fn from_value(value: i32) -> Self {
        match value {
            2 => Self::InternalValidation,
            3 => Self::BadApiCall,
            4 => Self::ObjectDeleted,
            6 => Self::Expression,
            200 => Self::CyclicParameterReference,
            _ => Self::Unexpected,
        }
    }

    /// The feature layer's code for the shared last-error sink.
    const fn sink_code(self) -> FeatureErrorCode {
        match self {
            Self::Unexpected => FeatureErrorCode::UnexpectedError,
            Self::InternalValidation => FeatureErrorCode::InternalValidationError,
            Self::BadApiCall => FeatureErrorCode::BadApiCallError,
            Self::ObjectDeleted => FeatureErrorCode::UnderlyingObjectDeletedError,
            Self::Expression => FeatureErrorCode::ExpressionError,
            Self::CyclicParameterReference => FeatureErrorCode::FunctionSpecificError,
        }
    }
}

/// A failed design-layer member: the code and the message recorded as the last error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DesignError {
    code: ErrorCode,
    message: String,
}

impl DesignError {
    /// An error with this code and message.
    #[must_use]
    pub fn new(code: ErrorCode, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
        }
    }

    /// A bad API call (code 3): a rejected argument or a call in the wrong state.
    #[must_use]
    pub fn bad_call(message: impl Into<String>) -> Self {
        Self::new(ErrorCode::BadApiCall, message)
    }

    /// An internal validation failure (code 2).
    #[must_use]
    pub fn internal(message: impl Into<String>) -> Self {
        Self::new(ErrorCode::InternalValidation, message)
    }

    /// The object no longer exists (code 4).
    #[must_use]
    pub fn deleted(message: impl Into<String>) -> Self {
        Self::new(ErrorCode::ObjectDeleted, message)
    }

    /// The code.
    #[must_use]
    pub const fn code(&self) -> ErrorCode {
        self.code
    }

    /// The message.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }
}

impl fmt::Display for DesignError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} (code {})", self.message, self.code.value())
    }
}

impl std::error::Error for DesignError {}

/// The result of a design-layer member.
pub type DesignResult<T> = Result<T, DesignError>;

/// Runs one public member at the API boundary: an outermost call clears the last error
/// before the member runs (nested calls do not), and a failure is recorded into the
/// shared last-error sink.
pub(crate) fn api<R>(member: impl FnOnce() -> DesignResult<R>) -> DesignResult<R> {
    let _scope = CallScope::enter();
    let result = member();
    if let Err(error) = &result {
        log_error(error.message.clone(), error.code.sink_code());
    }
    result
}

/// The last error recorded on this thread, as *(code, message)*; code 0 means none.
#[must_use]
pub fn last_error() -> (i32, String) {
    let record = cw_features::error::get_last_error();
    (record.code() as i32, record.message().to_owned())
}
