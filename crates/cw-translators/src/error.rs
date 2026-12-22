//! The error model of the translation layer.
//!
//! A run surfaces two kinds of failure (translators-and-derivatives.md §2.5, §2.2 step 12):
//! the ATF-level exceptions thrown inside a run (`FileException` with its
//! `FileErrorCodeEnum`, `ObjectException`, `TranslationFailedException`, ...) and the
//! user-visible translator message id the Na-level request posts when the run fails
//! (ui-commands-file-io.md §9.1). [`TranslatorError`] carries both: the [`ErrorKind`] of
//! the failure and, when the failing layer posts one, the message id.

use std::fmt;

/// The ATF exception families (§2.5) plus the argument and I/O failures of this crate.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ErrorKind {
    /// An argument was refused before any work was done.
    InvalidArgument,
    /// `ATF::FileException`: a file could not be opened, read, written or recognised.
    File(FileErrorCode),
    /// `ATF::ObjectException`: one object could not be converted.
    Object,
    /// `ATF::NumericConverterException`.
    NumericConversion,
    /// `ATF::TranslationFailedException`: the run as a whole failed.
    TranslationFailed,
    /// A capability whose byte layout is not settled by the specification, or whose engine
    /// lives in an unlanded crate (see `UNCERTAIN.md`).
    Unsupported,
}

/// `ATF::FileErrorCodeEnum` values this crate raises. Only code 9 (an unknown USD suffix,
/// §6.5) is numbered by the specification; the other codes are this crate's own and are
/// listed in `UNCERTAIN.md`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FileErrorCode {
    /// The file does not exist or cannot be opened.
    NotFound,
    /// The file could not be read or parsed.
    Unreadable,
    /// The file could not be written.
    NotWritable,
    /// §6.5: the target suffix selects no writer (USD: file error 9, reporter 3).
    UnsupportedSuffix,
}

impl FileErrorCode {
    /// The numeric `FileErrorCodeEnum` value (§6.5 numbers only the unsupported suffix).
    #[must_use]
    pub const fn code(self) -> i32 {
        match self {
            Self::NotFound => 1,
            Self::Unreadable => 2,
            Self::NotWritable => 3,
            Self::UnsupportedSuffix => 9,
        }
    }
}

/// A failed translation step.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TranslatorError {
    /// What failed.
    pub kind: ErrorKind,
    /// The Na-level message id posted for the failure, when the failing layer posts one
    /// (ui-commands-file-io.md §9.1; for example `CollectComponentsForExportStepError`).
    pub message_id: Option<&'static str>,
    /// This crate's own description (the ATF event texts go to the log only, §2.5).
    pub detail: String,
}

impl TranslatorError {
    /// A failure of the given kind without a message id.
    pub fn new(kind: ErrorKind, detail: impl Into<String>) -> Self {
        Self {
            kind,
            message_id: None,
            detail: detail.into(),
        }
    }

    /// An invalid-argument failure.
    pub fn invalid(detail: impl Into<String>) -> Self {
        Self::new(ErrorKind::InvalidArgument, detail)
    }

    /// A file failure.
    pub fn file(code: FileErrorCode, detail: impl Into<String>) -> Self {
        Self::new(ErrorKind::File(code), detail)
    }

    /// A read/parse failure of file content.
    pub fn parse(detail: impl Into<String>) -> Self {
        Self::file(FileErrorCode::Unreadable, detail)
    }

    /// A whole-run failure.
    pub fn failed(detail: impl Into<String>) -> Self {
        Self::new(ErrorKind::TranslationFailed, detail)
    }

    /// A capability that is not available (unsettled layout or unlanded engine).
    pub fn unsupported(detail: impl Into<String>) -> Self {
        Self::new(ErrorKind::Unsupported, detail)
    }

    /// The same failure carrying the Na-level message id.
    #[must_use]
    pub fn with_message_id(mut self, id: &'static str) -> Self {
        self.message_id = Some(id);
        self
    }

    /// An I/O error on `path` mapped to a file failure.
    pub fn io(path: &std::path::Path, err: &std::io::Error, writing: bool) -> Self {
        let code = match err.kind() {
            std::io::ErrorKind::NotFound if !writing => FileErrorCode::NotFound,
            _ if writing => FileErrorCode::NotWritable,
            _ => FileErrorCode::Unreadable,
        };
        Self::file(code, format!("{}: {err}", path.display()))
    }
}

impl fmt::Display for TranslatorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.message_id {
            Some(id) => write!(f, "{id}: {}", self.detail),
            None => f.write_str(&self.detail),
        }
    }
}

impl std::error::Error for TranslatorError {}

/// The result type of this crate.
pub type Result<T> = std::result::Result<T, TranslatorError>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn message_id_is_shown_first() {
        let e = TranslatorError::failed("no bodies")
            .with_message_id("CollectComponentsForExportStlError");
        assert_eq!(
            e.to_string(),
            "CollectComponentsForExportStlError: no bodies"
        );
        assert_eq!(FileErrorCode::UnsupportedSuffix.code(), 9);
    }

    #[test]
    fn io_errors_map_by_direction() {
        let nf = std::io::Error::from(std::io::ErrorKind::NotFound);
        let p = std::path::Path::new("x");
        assert_eq!(
            TranslatorError::io(p, &nf, false).kind,
            ErrorKind::File(FileErrorCode::NotFound)
        );
        assert_eq!(
            TranslatorError::io(p, &nf, true).kind,
            ErrorKind::File(FileErrorCode::NotWritable)
        );
    }
}
