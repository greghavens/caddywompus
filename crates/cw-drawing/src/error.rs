//! The error model of the drawing API (drawing spec §2.2, §23.6).
//!
//! Every rejected call carries a `GenericErrors` code and a message: code 3 for argument and
//! state rejection, 2 for broken internal invariants, 4 for a proxy whose drawing has gone and
//! 5 for an unimplemented member. Setters return `Err` where the reference returns `false`;
//! factories return `Err` where it returns null. A rejected set leaves the previous value in
//! place.
//!
//! The messages are written in our own words. The engine-status mapping of §23.6.2 is
//! [`status_error`]: a non-zero status of a content operation becomes a code-3 error built
//! from the status and an operation label, terminated by a full stop.

use std::fmt;

/// The `GenericErrors` code of a failure.
pub use cw_geom::ErrorCode;

/// A failure of a drawing API call: the code and the message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DrawingError {
    code: ErrorCode,
    message: String,
}

/// The result type of the drawing API.
pub type DrawingResult<T> = Result<T, DrawingError>;

impl DrawingError {
    /// An argument or state rejection (code 3, `BadApiCallError`).
    pub fn bad_call(message: impl Into<String>) -> Self {
        Self {
            code: ErrorCode::BadApiCallError,
            message: message.into(),
        }
    }

    /// A broken internal invariant (code 2). The message is the condition that failed,
    /// prefixed as the reference does: `InternalValidationError : <condition>`.
    pub fn internal(condition: &str) -> Self {
        Self {
            code: ErrorCode::InternalValidationError,
            message: format!("InternalValidationError : {condition}"),
        }
    }

    /// An internal-validation error that carries a numeric engine status as its code
    /// (`Sheet.autoDimension`, §13.4).
    pub fn internal_with_status(condition: &str, status: i32) -> Self {
        Self {
            code: code_from_raw(status),
            message: format!("InternalValidationError : {condition}"),
        }
    }

    /// A proxy whose drawing or entity no longer exists (code 4).
    pub fn deleted() -> Self {
        Self {
            code: ErrorCode::UnderlyingObjectDeletedError,
            message: "the object this reference points to has been deleted".into(),
        }
    }

    /// A member that has no implementation (code 5).
    pub fn unimplemented(member: &str) -> Self {
        Self {
            code: ErrorCode::OperationFailed,
            message: format!("{member} is not implemented"),
        }
    }

    /// The `GenericErrors` code.
    #[must_use]
    pub fn code(&self) -> ErrorCode {
        self.code
    }

    /// The message.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }

    /// The text the Python binding raises: `<code> : <message>` (§2.2).
    #[must_use]
    pub fn binding_text(&self) -> String {
        format!("{} : {}", self.code as i32, self.message)
    }
}

impl fmt::Display for DrawingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} : {}", self.code as i32, self.message)
    }
}

impl std::error::Error for DrawingError {}

/// The `ErrorCode` for a raw numeric value; values without an enumerator map to
/// `UnexpectedError`.
fn code_from_raw(raw: i32) -> ErrorCode {
    match raw {
        0 => ErrorCode::Ok,
        2 => ErrorCode::InternalValidationError,
        3 => ErrorCode::BadApiCallError,
        4 => ErrorCode::UnderlyingObjectDeletedError,
        5 => ErrorCode::OperationFailed,
        6 => ErrorCode::ExpressionError,
        7 => ErrorCode::InvalidGeometryError,
        100 => ErrorCode::ClassSpecificError,
        200 => ErrorCode::FunctionSpecificError,
        _ => ErrorCode::UnexpectedError,
    }
}

/// The status a local engine operation reports (§23.6.2). `Ok` is success; every other value
/// is mapped to a message by [`status_error`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EngineStatus {
    /// 0: success.
    Ok,
    /// 1: the sheet carries no bend data.
    NoBendData,
    /// 2: generic failure.
    Failed,
    /// 3: the operation timed out.
    TimedOut,
    /// 4: the drawing document refused the operation.
    DocumentRejected,
    /// 0x0c: the transport to the engine failed.
    TransportError,
    /// 0x11: the table handle is not valid.
    InvalidTableHandle,
    /// 0x12: the row index is not valid.
    InvalidRowIndex,
    /// 0x13: the view curve is not valid for the operation.
    InvalidViewCurve,
    /// 0x14: the referenced design is not configured.
    NotConfigured,
    /// 0x16: the operation's parameters could not be built.
    ParameterError,
    /// 0x17: the operation succeeded but produced no entity.
    NoResultHandle,
    /// 0x18: an input of the operation was rejected.
    InvalidInput,
    /// 0x19: the target sheet could not be activated.
    SheetActivationFailed,
    /// Any other non-zero value.
    Other(i32),
}

impl EngineStatus {
    /// The numeric status.
    #[must_use]
    pub fn raw(self) -> i32 {
        match self {
            EngineStatus::Ok => 0,
            EngineStatus::NoBendData => 1,
            EngineStatus::Failed => 2,
            EngineStatus::TimedOut => 3,
            EngineStatus::DocumentRejected => 4,
            EngineStatus::TransportError => 0x0c,
            EngineStatus::InvalidTableHandle => 0x11,
            EngineStatus::InvalidRowIndex => 0x12,
            EngineStatus::InvalidViewCurve => 0x13,
            EngineStatus::NotConfigured => 0x14,
            EngineStatus::ParameterError => 0x16,
            EngineStatus::NoResultHandle => 0x17,
            EngineStatus::InvalidInput => 0x18,
            EngineStatus::SheetActivationFailed => 0x19,
            EngineStatus::Other(v) => v,
        }
    }

    /// The status for a numeric value.
    #[must_use]
    pub fn from_raw(raw: i32) -> Self {
        match raw {
            0 => EngineStatus::Ok,
            1 => EngineStatus::NoBendData,
            2 => EngineStatus::Failed,
            3 => EngineStatus::TimedOut,
            4 => EngineStatus::DocumentRejected,
            0x0c => EngineStatus::TransportError,
            0x11 => EngineStatus::InvalidTableHandle,
            0x12 => EngineStatus::InvalidRowIndex,
            0x13 => EngineStatus::InvalidViewCurve,
            0x14 => EngineStatus::NotConfigured,
            0x16 => EngineStatus::ParameterError,
            0x17 => EngineStatus::NoResultHandle,
            0x18 => EngineStatus::InvalidInput,
            0x19 => EngineStatus::SheetActivationFailed,
            v => EngineStatus::Other(v),
        }
    }
}

/// Maps a non-zero engine status to its code-3 error (§23.6.2): a fixed message for the two
/// self-describing statuses, otherwise a status-specific prefix, the operation label and a
/// full stop. `None` for success.
#[must_use]
pub fn status_error(status: EngineStatus, op: &str) -> Option<DrawingError> {
    let message = match status {
        EngineStatus::Ok => return None,
        EngineStatus::NoBendData => "the sheet has no bend data".to_string(),
        EngineStatus::NotConfigured => "the referenced design is not a configured design".into(),
        EngineStatus::TimedOut => format!("{op} timed out"),
        EngineStatus::DocumentRejected => {
            format!("the drawing document rejected the request: {op}.")
        }
        EngineStatus::TransportError => {
            format!("communication with the drawing engine failed: {op}.")
        }
        EngineStatus::InvalidTableHandle => format!("the table handle is not valid: {op}."),
        EngineStatus::InvalidRowIndex => format!("the row index is not valid: {op}."),
        EngineStatus::InvalidViewCurve => format!("the view curve is not valid: {op}."),
        EngineStatus::ParameterError => format!("the parameters could not be prepared: {op}."),
        EngineStatus::NoResultHandle => {
            format!("the operation produced no entity: {op}.")
        }
        EngineStatus::InvalidInput => format!("an input was rejected: {op}."),
        EngineStatus::SheetActivationFailed => {
            format!("the sheet could not be activated: {op}.")
        }
        EngineStatus::Failed | EngineStatus::Other(_) => format!("the operation failed: {op}."),
    };
    Some(DrawingError::bad_call(message))
}

/// Converts a status into `Ok(())` or its mapped error.
///
/// # Errors
/// The mapped code-3 error for a non-zero status.
pub fn check_status(status: EngineStatus, op: &str) -> DrawingResult<()> {
    match status_error(status, op) {
        None => Ok(()),
        Some(e) => Err(e),
    }
}

/// The standard rejection of an enum value outside the members a setter accepts (§2.2).
#[must_use]
pub fn rejected_value() -> DrawingError {
    DrawingError::bad_call("the argument value is not valid")
}

/// The standard rejection of a collection index at or beyond the count (§2.2).
#[must_use]
pub fn rejected_index() -> DrawingError {
    DrawingError::bad_call("the argument index is out of range")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_and_binding_text() {
        let e = DrawingError::bad_call("x");
        assert_eq!(e.code(), ErrorCode::BadApiCallError);
        assert_eq!(e.binding_text(), "3 : x");
        let i = DrawingError::internal("commandstarted");
        assert_eq!(i.code(), ErrorCode::InternalValidationError);
        assert_eq!(i.message(), "InternalValidationError : commandstarted");
        assert_eq!(DrawingError::deleted().code() as i32, 4);
        assert_eq!(DrawingError::unimplemented("m").code() as i32, 5);
        let s = DrawingError::internal_with_status("commandStatus", 7);
        assert_eq!(s.code(), ErrorCode::InvalidGeometryError);
    }

    #[test]
    fn status_mapping_round_trips_and_terminates() {
        for raw in [
            0, 1, 2, 3, 4, 0x0c, 0x11, 0x12, 0x13, 0x14, 0x16, 0x17, 0x18, 0x19, 99,
        ] {
            assert_eq!(EngineStatus::from_raw(raw).raw(), raw);
        }
        assert!(status_error(EngineStatus::Ok, "op").is_none());
        let e = status_error(EngineStatus::InvalidInput, "base view creation").unwrap();
        assert_eq!(e.code(), ErrorCode::BadApiCallError);
        assert!(e.message().ends_with("base view creation."));
        let t = status_error(EngineStatus::TimedOut, "export").unwrap();
        assert!(t.message().starts_with("export"));
        assert!(!t.message().ends_with('.'));
        // The two fixed messages do not carry the label.
        let b = status_error(EngineStatus::NoBendData, "bend table").unwrap();
        assert!(!b.message().contains("bend table"));
        assert!(check_status(EngineStatus::Other(77), "op").is_err());
    }
}
