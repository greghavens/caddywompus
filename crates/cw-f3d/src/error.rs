//! The error type of the crate.

use std::fmt;

use cw_c3d::Error as ContainerError;
use cw_sab::SabError;
use cw_zip::ZipError;

/// An error from reading, checking or writing a design document.
#[derive(Debug)]
#[non_exhaustive]
pub enum F3dError {
    /// The ZIP container could not be read or written.
    Zip(ZipError),
    /// A binary body member could not be read.
    Sab(SabError),
    /// The cw-c3d container could not be read or written.
    Container(ContainerError),
    /// A stream ends before a field is complete.
    Truncated {
        /// Which stream or structure.
        what: &'static str,
        /// Byte offset at which more data was needed.
        offset: usize,
    },
    /// Bytes follow the last field of a stream that has no trailing data.
    TrailingData {
        /// Which stream.
        what: &'static str,
        /// Byte offset of the first unexpected byte.
        offset: usize,
    },
    /// A field holds a value the format does not allow.
    Invalid {
        /// Which stream or structure.
        what: &'static str,
        /// Byte offset of the field, when it is known.
        offset: Option<usize>,
        /// What is wrong.
        detail: String,
    },
    /// A member the document needs is missing from the archive.
    MissingMember(String),
    /// A JSON member could not be parsed.
    Json(String),
    /// A file or folder could not be read or written (`.f3z` extraction).
    Io(std::io::Error),
    /// The document was written with a newer data-model schema than Fusion 2707 reads: a
    /// manifest or stream revision, or a registered type's version, above the build's. Fusion
    /// refuses to open such a document.
    NewerSchema(String),
    /// The document holds data at an older schema version whose migration is prohibited, so
    /// Fusion refuses to open it.
    NotMigratable(String),
}

impl F3dError {
    /// An [`F3dError::Invalid`] error.
    pub(crate) fn invalid(
        what: &'static str,
        offset: Option<usize>,
        detail: impl Into<String>,
    ) -> Self {
        Self::Invalid {
            what,
            offset,
            detail: detail.into(),
        }
    }
}

impl fmt::Display for F3dError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Zip(e) => write!(f, "archive: {e}"),
            Self::Sab(e) => write!(f, "binary body: {e}"),
            Self::Container(e) => write!(f, "container: {e}"),
            Self::Truncated { what, offset } => write!(f, "{what}: truncated at offset {offset}"),
            Self::TrailingData { what, offset } => {
                write!(f, "{what}: unexpected data at offset {offset}")
            }
            Self::Invalid {
                what,
                offset: Some(offset),
                detail,
            } => write!(f, "{what}: {detail} (offset {offset})"),
            Self::Invalid {
                what,
                offset: None,
                detail,
            } => write!(f, "{what}: {detail}"),
            Self::MissingMember(name) => write!(f, "missing archive member {name:?}"),
            Self::Json(e) => write!(f, "JSON: {e}"),
            Self::Io(e) => write!(f, "file system: {e}"),
            Self::NewerSchema(d) => write!(f, "written with a newer schema: {d}"),
            Self::NotMigratable(d) => write!(f, "older data that cannot be migrated: {d}"),
        }
    }
}

impl std::error::Error for F3dError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Zip(e) => Some(e),
            Self::Sab(e) => Some(e),
            Self::Container(e) => Some(e),
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<ZipError> for F3dError {
    fn from(e: ZipError) -> Self {
        Self::Zip(e)
    }
}

impl From<SabError> for F3dError {
    fn from(e: SabError) -> Self {
        Self::Sab(e)
    }
}

impl From<ContainerError> for F3dError {
    fn from(e: ContainerError) -> Self {
        Self::Container(e)
    }
}

/// Result alias used throughout the crate.
pub type Result<T, E = F3dError> = std::result::Result<T, E>;

impl From<std::io::Error> for F3dError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e)
    }
}
