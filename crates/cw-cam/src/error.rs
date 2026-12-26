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

thread_local! {
    static LAST_ERROR: std::cell::RefCell<(i32, String)> =
        const { std::cell::RefCell::new((0, String::new())) };
    static CALL_DEPTH: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
}

/// The calling thread's last-error record (`Application.getLastError`): code (0 when no
/// error) and message.
#[must_use]
pub fn last_error() -> (i32, String) {
    LAST_ERROR.with(|r| r.borrow().clone())
}

/// Resets the calling thread's last-error record to code 0.
pub fn clear_last_error() {
    LAST_ERROR.with(|r| *r.borrow_mut() = (0, String::new()));
}

/// Writes the calling thread's last-error record, except that a code-3 record is not
/// replaced by a later record with another code.
pub fn log_error(code: ErrorCode, message: &str) {
    LAST_ERROR.with(|r| {
        let mut rec = r.borrow_mut();
        if rec.0 == ErrorCode::BadApiCall.value() && code != ErrorCode::BadApiCall {
            return;
        }
        *rec = (code.value(), message.to_string());
    });
}

/// Runs one API member the way the API layer does: the outermost call resets the thread's
/// last-error record, nested calls keep it, and a failure is logged into it (see
/// [`log_error`]) before it is returned.
///
/// # Errors
/// The member's own error.
pub fn api_call<T>(f: impl FnOnce() -> CamResult<T>) -> CamResult<T> {
    let outermost = CALL_DEPTH.with(|d| {
        let depth = d.get();
        d.set(depth + 1);
        depth == 0
    });
    if outermost {
        clear_last_error();
    }
    let result = f();
    CALL_DEPTH.with(|d| d.set(d.get() - 1));
    if let Err(e) = &result {
        log_error(e.code, &e.message);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn last_error_follows_the_api_layer_rules() {
        let ok: CamResult<i32> = api_call(|| Ok(1));
        assert_eq!(ok.unwrap(), 1);
        assert_eq!(last_error().0, 0);
        let r: CamResult<()> = api_call(|| Err(CamError::internal("inner")));
        assert!(r.is_err());
        assert_eq!(last_error(), (2, "inner".to_string()));
        // A new outermost call starts from code 0.
        let _ = api_call(|| Ok(()));
        assert_eq!(last_error().0, 0);
        // A nested call's code-3 record survives the outer call's code-1 failure.
        let r: CamResult<()> = api_call(|| {
            let inner: CamResult<()> = api_call(|| Err(CamError::bad_call("specific")));
            assert!(inner.is_err());
            Err(CamError::unexpected("outer"))
        });
        assert!(r.is_err());
        assert_eq!(last_error(), (3, "specific".to_string()));
        // A success that logs a note keeps the note.
        let r = api_call(|| {
            log_error(ErrorCode::BadApiCall, "note");
            Ok(5)
        });
        assert_eq!(r.unwrap(), 5);
        assert_eq!(last_error(), (3, "note".to_string()));
        clear_last_error();
        assert_eq!(last_error().0, 0);
    }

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
