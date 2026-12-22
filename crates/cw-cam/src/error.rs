//! Failure model of the CAM API layer.
//!
//! A failing member reports an error with a numeric code and returns its failure value
//! (`false`, `None`, `0`, an empty string). Argument and state checks an add-in can trigger
//! use code 3 ([`ErrorCode::BadApiCall`]); broken internal invariants use code 2
//! ([`ErrorCode::InternalValidation`]); the few members that are declared but not implemented
//! use code 5 ([`ErrorCode::NotImplemented`]); a failure that is none of these (a lookup
//! outside a built-in table, a file-system error) uses code 1 ([`ErrorCode::Unexpected`]).
//! There is no silent-`false` path for argument errors. Messages are written in caddywompus'
//! own words; tests compare error codes.

use std::fmt;

/// Numeric code of a CAM API failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ErrorCode {
    /// Code 1: an unexpected failure (a lookup outside a built-in table, a file-system error).
    Unexpected,
    /// Code 2: an internal invariant does not hold (missing native object, missing document,
    /// a request that could not be built).
    InternalValidation,
    /// Code 3: the caller passed a bad argument or called the member in a bad state.
    BadApiCall,
    /// Code 5: the member is declared but not implemented.
    NotImplemented,
}

impl ErrorCode {
    /// The numeric value reported as the last error code.
    #[must_use]
    pub const fn value(self) -> i32 {
        match self {
            ErrorCode::Unexpected => 1,
            ErrorCode::InternalValidation => 2,
            ErrorCode::BadApiCall => 3,
            ErrorCode::NotImplemented => 5,
        }
    }
}

/// A CAM API failure: a code plus a message in our own words.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CamError {
    /// The numeric code.
    pub code: ErrorCode,
    /// Human-readable reason.
    pub message: String,
}

impl CamError {
    /// A code-3 failure (bad argument or bad state).
    pub fn bad_call(message: impl Into<String>) -> Self {
        CamError {
            code: ErrorCode::BadApiCall,
            message: message.into(),
        }
    }

    /// A code-2 failure (internal invariant broken).
    pub fn internal(message: impl Into<String>) -> Self {
        CamError {
            code: ErrorCode::InternalValidation,
            message: message.into(),
        }
    }

    /// A code-1 failure (unexpected: outside a built-in table, file system).
    pub fn unexpected(message: impl Into<String>) -> Self {
        CamError {
            code: ErrorCode::Unexpected,
            message: message.into(),
        }
    }

    /// A code-5 failure (member declared but not implemented).
    pub fn not_implemented(message: impl Into<String>) -> Self {
        CamError {
            code: ErrorCode::NotImplemented,
            message: message.into(),
        }
    }
}

impl fmt::Display for CamError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "CAM error {}: {}", self.code.value(), self.message)
    }
}

impl std::error::Error for CamError {}

/// Result alias for CAM API members.
pub type CamResult<T> = Result<T, CamError>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_have_the_documented_values() {
        assert_eq!(ErrorCode::Unexpected.value(), 1);
        assert_eq!(CamError::unexpected("x").code.value(), 1);
        assert_eq!(ErrorCode::InternalValidation.value(), 2);
        assert_eq!(ErrorCode::BadApiCall.value(), 3);
        assert_eq!(ErrorCode::NotImplemented.value(), 5);
        let e = CamError::bad_call("index out of range");
        assert_eq!(e.code, ErrorCode::BadApiCall);
        assert!(e.to_string().contains("3"));
    }
}
