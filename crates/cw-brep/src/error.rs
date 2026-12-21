//! The error type of the B-Rep construction layer.
//!
//! Every failure carries the Fusion error code (the `GenericErrors` enum, §2.2 of the
//! construction spec) and the message. Factory methods return `Err` (Fusion: null); mutators
//! return `Err` (Fusion: false). The validation messages follow the paraphrases of the
//! §15.2 catalogue: a validation failure names the parameter it rejects.

use cw_geom::{ErrorCode, GeomError};

/// The Fusion error code of a failure (§2.2 `GenericErrors`).
pub use cw_geom::ErrorCode as GenericErrorCode;

/// A failure of the construction layer: a message plus its Fusion error code.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BRepError {
    message: String,
    code: ErrorCode,
}

impl BRepError {
    /// A rejected argument: code 3 (`BadApiCallError`), message
    /// `a validation failure for \`param\`` (§15.2).
    pub fn validation(param: &str) -> Self {
        Self {
            message: format!("a validation failure for `{param}`"),
            code: ErrorCode::BadApiCallError,
        }
    }

    /// A rejected argument with an explicit message: code 3.
    pub fn validation_message(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            code: ErrorCode::BadApiCallError,
        }
    }

    /// An internal-validation failure: code 2 (`InternalValidationError`).
    pub fn internal(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            code: ErrorCode::InternalValidationError,
        }
    }

    /// An operation failure: code 5 (`OperationFailed`).
    pub fn operation_failed(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            code: ErrorCode::OperationFailed,
        }
    }

    /// A failure with an explicit code (used for the kernel-mapped outcomes, which carry
    /// codes other than 3 in the recorded cases).
    pub fn with_code(message: impl Into<String>, code: ErrorCode) -> Self {
        Self {
            message: message.into(),
            code,
        }
    }

    /// The complete message.
    pub fn message(&self) -> &str {
        &self.message
    }

    /// The Fusion error code.
    pub fn code(&self) -> ErrorCode {
        self.code
    }
}

impl From<GeomError> for BRepError {
    fn from(e: GeomError) -> Self {
        Self {
            message: e.to_string(),
            code: e.code(),
        }
    }
}

impl std::fmt::Display for BRepError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} (code {})", self.message, self.code as u8)
    }
}

impl std::error::Error for BRepError {}
