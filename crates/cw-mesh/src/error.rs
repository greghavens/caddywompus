//! The error type of the mesh layer.
//!
//! Every failure carries the Fusion error code (the `GenericErrors` enum, §2) and the
//! message. Factory methods return `Err` (Fusion: null/false/empty). The two dominant
//! codes of this area are **3** (`BadApiCallError`) for caller mistakes and **2**
//! (`InternalValidationError`) for internal post-condition failures (§2).

use cw_geom::{ErrorCode, GeomError};

/// The Fusion error code of a failure (§2 `GenericErrors`).
pub use cw_geom::ErrorCode as GenericErrorCode;

/// A failure of the mesh layer: a message plus its Fusion error code.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MeshError {
    message: String,
    code: ErrorCode,
}

impl MeshError {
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

    /// An internal-validation failure: code 2 (`InternalValidationError`). Used for
    /// failed import requests, failed mesh requests and the unset `ValueInput` getters
    /// of §8.1 item 9.
    pub fn internal(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            code: ErrorCode::InternalValidationError,
        }
    }

    /// A failure with an explicit code.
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

impl From<GeomError> for MeshError {
    fn from(e: GeomError) -> Self {
        Self {
            message: e.to_string(),
            code: e.code(),
        }
    }
}

impl std::fmt::Display for MeshError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} (code {})", self.message, self.code as u8)
    }
}

impl std::error::Error for MeshError {}
