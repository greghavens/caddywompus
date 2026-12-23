//! Failure results of the Materials API.
//!
//! Every API member either succeeds, returns an empty result (`None` / `false`) without an
//! error, or fails with one of two error codes, which the caller records as its last error:
//!
//! - [`ApiError::Internal`] (code 2): the operation could not be carried out: a lookup
//!   inside the store failed, a file could not be opened, a write was refused.
//! - [`ApiError::Invalid`] (code 3): the argument or the object's state rules the call out:
//!   a null or empty argument, an index out of range, a read-only target, a name that is
//!   already taken.

use std::fmt;

/// A Materials API failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApiError {
    /// Code 2: the operation failed inside the store.
    Internal,
    /// Code 3: the argument or the object's state rules the call out.
    Invalid,
}

impl ApiError {
    /// The numeric error code.
    #[must_use]
    pub const fn code(self) -> u32 {
        match self {
            Self::Internal => 2,
            Self::Invalid => 3,
        }
    }
}

impl fmt::Display for ApiError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Internal => write!(f, "the operation failed (code 2)"),
            Self::Invalid => write!(f, "invalid argument or state (code 3)"),
        }
    }
}

impl std::error::Error for ApiError {}

/// The result of an API member.
pub type ApiResult<T> = std::result::Result<T, ApiError>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes() {
        assert_eq!(ApiError::Internal.code(), 2);
        assert_eq!(ApiError::Invalid.code(), 3);
    }
}
