//! The error type shared by the reader and the writer.

use std::{fmt, io};

/// An error from reading or writing an archive.
#[derive(Debug)]
#[non_exhaustive]
pub enum ZipError {
    /// The underlying reader or writer failed.
    Io(io::Error),
    /// No end-of-central-directory record was found: the data is not a ZIP archive.
    NotZip,
    /// A structure runs past the end of the data or of the region that should contain it.
    Truncated(&'static str),
    /// A record does not start with its signature.
    BadSignature {
        /// Which record was expected.
        what: &'static str,
        /// Byte offset of the record in the archive.
        offset: u64,
    },
    /// The archive uses a feature this crate does not handle: multiple volumes, or writing a
    /// method it only reads.
    Unsupported(&'static str),
    /// Compressed data is malformed.
    Corrupt(&'static str),
    /// The CRC-32 of the extracted data differs from the one recorded in the archive.
    CrcMismatch {
        /// CRC-32 recorded in the central directory.
        expected: u32,
        /// CRC-32 of the extracted data.
        actual: u32,
    },
    /// The extracted size differs from the one recorded in the archive.
    SizeMismatch {
        /// Size recorded in the central directory.
        expected: u64,
        /// Size actually produced (a lower bound when the data was longer than recorded).
        actual: u64,
    },
    /// The entry's compression method (the one of its encrypted data, for an AES entry) is not
    /// one the reader decodes: Stored, Deflate, bzip2 or Zstandard.
    UnsupportedMethod(u16),
    /// The entry is encrypted; no password is ever supplied.
    Encrypted,
    /// A local header disagrees with the entry's central directory record.
    Inconsistent(&'static str),
    /// A member name given to the writer is not acceptable.
    InvalidName(String),
    /// A size or offset does not fit the classic (non-ZIP64) header field that holds it.
    TooLarge(&'static str),
    /// A date or time cannot be represented as an MS-DOS timestamp.
    InvalidDateTime,
    /// A package holds a name Fusion's package reader stops the process on.
    PackageRefused(&'static str),
    /// A package could not be opened. Fusion's package open reports every archive or member
    /// failure this way, whatever the cause; the cause is the first failure in its check order.
    PackageOpen(Box<ZipError>),
}

impl fmt::Display for ZipError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "I/O error: {e}"),
            Self::NotZip => f.write_str("no end-of-central-directory record: not a ZIP archive"),
            Self::Truncated(what) => write!(f, "truncated archive: {what}"),
            Self::BadSignature { what, offset } => {
                write!(f, "bad {what} signature at offset {offset}")
            }
            Self::Unsupported(what) => write!(f, "unsupported ZIP feature: {what}"),
            Self::Corrupt(what) => write!(f, "corrupt compressed data: {what}"),
            Self::CrcMismatch { expected, actual } => {
                write!(
                    f,
                    "CRC-32 mismatch: recorded {expected:08x}, computed {actual:08x}"
                )
            }
            Self::SizeMismatch { expected, actual } => {
                write!(f, "size mismatch: recorded {expected}, extracted {actual}")
            }
            Self::UnsupportedMethod(code) => write!(f, "unsupported compression method {code}"),
            Self::Encrypted => f.write_str("encrypted entry: no password"),
            Self::Inconsistent(what) => write!(f, "inconsistent archive: {what}"),
            Self::InvalidName(why) => write!(f, "invalid member name: {why}"),
            Self::TooLarge(what) => write!(f, "too large for a non-ZIP64 archive: {what}"),
            Self::InvalidDateTime => f.write_str("date or time not representable in MS-DOS format"),
            Self::PackageRefused(why) => write!(f, "package refused: {why}"),
            Self::PackageOpen(cause) => write!(f, "failed to open the zip package: {cause}"),
        }
    }
}

impl std::error::Error for ZipError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            Self::PackageOpen(cause) => Some(cause.as_ref()),
            _ => None,
        }
    }
}

impl From<io::Error> for ZipError {
    /// Wraps the I/O error, or unwraps a [`ZipError`] that was carried inside one (as the
    /// streaming readers do).
    fn from(e: io::Error) -> Self {
        if !e.get_ref().is_some_and(|inner| inner.is::<ZipError>()) {
            return Self::Io(e);
        }
        let kind = e.kind();
        match e.into_inner().map(|inner| inner.downcast::<ZipError>()) {
            Some(Ok(zip)) => *zip,
            // Not reachable: the inner error was checked to be a ZipError above.
            Some(Err(other)) => Self::Io(io::Error::new(kind, other)),
            None => Self::Io(kind.into()),
        }
    }
}

impl From<ZipError> for io::Error {
    fn from(e: ZipError) -> Self {
        match e {
            ZipError::Io(e) => e,
            other => io::Error::new(io::ErrorKind::InvalidData, other),
        }
    }
}

/// Result alias used throughout the crate.
pub type Result<T, E = ZipError> = std::result::Result<T, E>;
