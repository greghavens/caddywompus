//! The error model of the application layer.
//!
//! Every public member returns its failure value on error and records *(code, message)* as
//! the thread's last error (core-app-ui.md §2.3). The application shares the last-error sink
//! of the feature and design layers, so one [`last_error`] reflects every layer with the
//! same rules: an outermost member call clears the previous error on entry, nested calls do
//! not, and within one outermost call a stored code-3 error is never replaced by an error
//! of another code.
//!
//! The shared sink stores the generic codes and the two catch-all class codes (100, 200).
//! The application also reports the class-specific save codes 201 (disk full) and 202
//! (file read only); those are logged into the sink as code 200 and their exact value is
//! kept beside it, tied to the stored message, so [`last_error`] returns the exact code as
//! long as that record is the current one.

use std::cell::RefCell;
use std::fmt;

use cw_features::error::{CallScope, FeatureErrorCode, get_last_error, log_error};

/// The numeric error codes the application layer reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ErrorCode {
    /// An unexpected failure (1).
    Unexpected,
    /// An internal consistency check failed (2).
    InternalValidation,
    /// A rejected argument or a call in the wrong state (3).
    BadApiCall,
    /// The object no longer exists (4).
    ObjectDeleted,
    /// The operation is not available here (5).
    OperationFailed,
    /// An expression could not be evaluated (6).
    Expression,
    /// A value of the wrong kind was read (100, `ValueNotOfTypeError`).
    ValueNotOfType,
    /// The user cancelled a close (200, `CloseCancelledError`).
    CloseCancelled,
    /// The file to open does not exist (200, `DocumentNotFoundError`).
    DocumentNotFound,
    /// The user cancelled a save (200, `SaveCancelledSaveLocalError`).
    SaveCancelled,
    /// The disk is full (201, `DiskFullSaveLocalError`).
    DiskFull,
    /// The file is read only (202, `FileReadOnlySaveLocalError`).
    FileReadOnly,
}

impl ErrorCode {
    /// The numeric value reported by [`last_error`].
    #[must_use]
    pub const fn value(self) -> i32 {
        match self {
            Self::Unexpected => 1,
            Self::InternalValidation => 2,
            Self::BadApiCall => 3,
            Self::ObjectDeleted => 4,
            Self::OperationFailed => 5,
            Self::Expression => 6,
            Self::ValueNotOfType => 100,
            Self::CloseCancelled | Self::DocumentNotFound | Self::SaveCancelled => 200,
            Self::DiskFull => 201,
            Self::FileReadOnly => 202,
        }
    }

    /// The code the shared sink stores.
    const fn sink_code(self) -> FeatureErrorCode {
        match self {
            Self::Unexpected => FeatureErrorCode::UnexpectedError,
            Self::InternalValidation => FeatureErrorCode::InternalValidationError,
            Self::BadApiCall => FeatureErrorCode::BadApiCallError,
            Self::ObjectDeleted => FeatureErrorCode::UnderlyingObjectDeletedError,
            Self::OperationFailed => FeatureErrorCode::OperationFailed,
            Self::Expression => FeatureErrorCode::ExpressionError,
            Self::ValueNotOfType => FeatureErrorCode::ClassSpecificError,
            Self::CloseCancelled
            | Self::DocumentNotFound
            | Self::SaveCancelled
            | Self::DiskFull
            | Self::FileReadOnly => FeatureErrorCode::FunctionSpecificError,
        }
    }
}

/// A failed application-layer member: the code and the message recorded as the last error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AppError {
    code: ErrorCode,
    message: String,
}

impl AppError {
    /// An error with this code and message.
    #[must_use]
    pub fn new(code: ErrorCode, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
        }
    }

    /// A bad API call (code 3).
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

    /// The operation is not available (code 5).
    #[must_use]
    pub fn failed(message: impl Into<String>) -> Self {
        Self::new(ErrorCode::OperationFailed, message)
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

impl fmt::Display for AppError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} (code {})", self.message, self.code.value())
    }
}

impl std::error::Error for AppError {}

impl From<cw_design::DesignError> for AppError {
    fn from(e: cw_design::DesignError) -> Self {
        let code = match e.code() {
            cw_design::ErrorCode::Unexpected => ErrorCode::Unexpected,
            cw_design::ErrorCode::InternalValidation => ErrorCode::InternalValidation,
            cw_design::ErrorCode::BadApiCall => ErrorCode::BadApiCall,
            cw_design::ErrorCode::ObjectDeleted => ErrorCode::ObjectDeleted,
            cw_design::ErrorCode::OperationFailed => ErrorCode::OperationFailed,
            cw_design::ErrorCode::Expression => ErrorCode::Expression,
        };
        Self::new(code, e.message())
    }
}

/// The result of an application-layer member.
pub type AppResult<T> = Result<T, AppError>;

thread_local! {
    /// The exact class-specific code of the current record when the sink cannot store it,
    /// with the message it belongs to.
    static EXACT: RefCell<Option<(i32, String)>> = const { RefCell::new(None) };
}

/// Records an error into the shared sink (with the code-3 precedence rule of the sink).
pub fn record(error: &AppError) {
    log_error(error.message.clone(), error.code.sink_code());
    let current = get_last_error();
    if current.code() == FeatureErrorCode::FunctionSpecificError
        && current.message() == error.message
    {
        EXACT.with(|e| *e.borrow_mut() = Some((error.code.value(), error.message.clone())));
    }
}

/// Runs one public member at the API boundary: an outermost call clears the last error
/// before the member runs, and a failure is recorded.
pub(crate) fn api<R>(member: impl FnOnce() -> AppResult<R>) -> AppResult<R> {
    let _scope = CallScope::enter();
    let result = member();
    if let Err(error) = &result {
        record(error);
    }
    result
}

/// The last error recorded on this thread, as *(code, message)*; code 0 means none. Reading
/// it does not clear it.
#[must_use]
pub fn last_error() -> (i32, String) {
    let record = get_last_error();
    let mut code = record.code() as i32;
    if record.code() == FeatureErrorCode::FunctionSpecificError {
        EXACT.with(|e| {
            if let Some((exact, message)) = e.borrow().as_ref()
                && message == record.message()
            {
                code = *exact;
            }
        });
    }
    (code, record.message().to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn outermost_call_clears_and_failure_records() {
        let _ = api(|| -> AppResult<()> { Err(AppError::bad_call("first")) });
        assert_eq!(last_error(), (3, "first".to_owned()));
        // Reading twice gives the same record.
        assert_eq!(last_error(), (3, "first".to_owned()));
        // A succeeding outermost call clears it.
        api(|| Ok(())).unwrap();
        assert_eq!(last_error(), (0, String::new()));
    }

    #[test]
    fn code_three_is_kept_inside_one_call() {
        let _ = api(|| -> AppResult<()> {
            let _ = api(|| -> AppResult<()> { Err(AppError::bad_call("inner")) });
            Err(AppError::internal("outer"))
        });
        assert_eq!(last_error(), (3, "inner".to_owned()));
        // Without a stored code 3 the later error replaces the earlier one.
        let _ = api(|| -> AppResult<()> {
            let _ = api(|| -> AppResult<()> { Err(AppError::internal("inner")) });
            Err(AppError::failed("outer"))
        });
        assert_eq!(last_error(), (5, "outer".to_owned()));
    }

    #[test]
    fn exact_save_codes_survive_the_sink() {
        let _ =
            api(|| -> AppResult<()> { Err(AppError::new(ErrorCode::FileReadOnly, "read only")) });
        assert_eq!(last_error(), (202, "read only".to_owned()));
        let _ = api(|| -> AppResult<()> { Err(AppError::new(ErrorCode::DiskFull, "full")) });
        assert_eq!(last_error(), (201, "full".to_owned()));
        // A plain code-200 error with another message reads back as 200.
        let _ =
            api(|| -> AppResult<()> { Err(AppError::new(ErrorCode::CloseCancelled, "cancelled")) });
        assert_eq!(last_error(), (200, "cancelled".to_owned()));
        // The class code of a wrong value kind.
        let _ =
            api(|| -> AppResult<()> { Err(AppError::new(ErrorCode::ValueNotOfType, "not real")) });
        assert_eq!(last_error(), (100, "not real".to_owned()));
    }
}
