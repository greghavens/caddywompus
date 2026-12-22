//! The error type of the T-Spline layer (§2 error channel).
//!
//! Every implementation method reports failure by carrying an integer code from
//! `core::GenericErrors`: **3** (`BadApiCallError`) for caller mistakes (null or
//! out-of-range argument, wrong state) and **2**
//! (`InternalValidationError`) for internal post-condition failures; a call on
//! an entity that no longer exists is **4** (`UnderlyingObjectDeletedError`). A
//! failed request reports its status text with **code 3**. The caller then sees the
//! method's neutral value (null, empty array, `false`, 0) and the code and
//! message in `Application.getLastError`. The message texts are implementation
//! strings; this crate spells its own.

use cw_geom::ErrorCode;

/// The Fusion error code of a failure (§2 `GenericErrors`).
pub use cw_geom::ErrorCode as GenericErrorCode;

/// A failure of the T-Spline layer: a message plus its Fusion error code.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TsplineError {
    message: String,
    code: ErrorCode,
}

impl TsplineError {
    /// A rejected argument: code 3 (`BadApiCallError`), message
    /// `a validation failure for \`param\``.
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

    /// A call on an entity that no longer exists: code 4
    /// (`UnderlyingObjectDeletedError`).
    pub fn deleted(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            code: ErrorCode::UnderlyingObjectDeletedError,
        }
    }

    /// A failed request or kernel call: code 3 carrying the status text (§4.1
    /// `saveAsTSMFile`, §5.1 primitive and import requests, §6).
    pub fn status(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            code: ErrorCode::BadApiCallError,
        }
    }

    /// A failure with an explicit code (some refusals carry codes
    /// other than 3 in the recorded cases).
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

impl std::fmt::Display for TsplineError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} (code {})", self.message, self.code as u8)
    }
}

impl std::error::Error for TsplineError {}
