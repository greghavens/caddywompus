//! The error type shared by the reader and the writer.

use std::{fmt, io};

/// What went wrong while reading or writing a binary body stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ErrorKind {
    /// The stream does not start with a known magic string.
    BadMagic,
    /// The data ends inside the header, a token, or before the end marker.
    UnexpectedEof,
    /// A byte that is not a known token tag was found where a token should start.
    UnknownTag(u8),
    /// The four header integers fail the kernel's checks (for every integer format the magic
    /// allows); the reason says which check.
    BadHeader(&'static str),
    /// The save version is outside the range the kernel reads or writes: the full version for
    /// a header that was read, the header version for one being built.
    UnsupportedVersion(i64),
    /// A kernel version string that does not name a major and minor version
    /// (`ASM <major>.<minor>…`).
    BadKernelVersion,
    /// A header field was found with a token of the wrong type.
    BadHeaderToken {
        /// Which header field.
        field: &'static str,
        /// The tag that was found instead.
        tag: u8,
    },
    /// A record ends (or the stream ends) before its type name is complete.
    MissingTypeName,
    /// Bytes follow the end marker.
    TrailingData,
    /// A pointer in an entity record is neither -1 (null) nor the index of an entity record.
    PointerOutOfRange(i64),
    /// An integer does not fit the stream's integer width, or is outside the signed 32-bit
    /// range the kernel accepts for integers of 8-byte streams.
    IntegerOutOfRange(i64),
    /// A string or text block carries a negative length.
    NegativeLength(i64),
    /// A string or name is too long for the form chosen for it.
    StringTooLong {
        /// The tag of the chosen form.
        tag: u8,
        /// The length that was asked for.
        len: usize,
    },
    /// A token or marker is not valid where it was found or where the writer was asked to put
    /// it (for example an unbalanced subtype block, a history marker out of turn, or an
    /// end-of-record token among a record's fields).
    Misplaced(&'static str),
    /// The underlying writer failed.
    Io(io::ErrorKind),
}

/// An error from reading or writing a binary body stream, with the byte offset where it was
/// detected (in the input for reading, in the output for writing).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SabError {
    /// What went wrong.
    pub kind: ErrorKind,
    /// Byte offset at which it was detected.
    pub offset: usize,
}

impl SabError {
    /// An error of `kind` detected at `offset`.
    pub const fn new(kind: ErrorKind, offset: usize) -> Self {
        Self { kind, offset }
    }
}

impl fmt::Display for SabError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.kind {
            ErrorKind::BadMagic => f.write_str("not a binary body stream: unknown magic")?,
            ErrorKind::UnexpectedEof => f.write_str("unexpected end of data")?,
            ErrorKind::UnknownTag(tag) => write!(f, "unknown token tag 0x{tag:02x}")?,
            ErrorKind::BadHeader(why) => write!(f, "invalid header: {why}")?,
            ErrorKind::UnsupportedVersion(v) => write!(f, "unsupported save version {v}")?,
            ErrorKind::BadKernelVersion => f.write_str("kernel version string has no version")?,
            ErrorKind::BadHeaderToken { field, tag } => {
                write!(f, "header field {field} has token tag 0x{tag:02x}")?;
            }
            ErrorKind::MissingTypeName => f.write_str("record has no complete type name")?,
            ErrorKind::TrailingData => f.write_str("data after the end marker")?,
            ErrorKind::PointerOutOfRange(p) => {
                write!(f, "pointer {p} does not refer to an entity record")?;
            }
            ErrorKind::IntegerOutOfRange(v) => {
                write!(f, "integer {v} does not fit the stream's integer width")?;
            }
            ErrorKind::NegativeLength(len) => write!(f, "negative length {len}")?,
            ErrorKind::StringTooLong { tag, len } => {
                write!(f, "length {len} too long for token tag 0x{tag:02x}")?;
            }
            ErrorKind::Misplaced(what) => write!(f, "misplaced token: {what}")?,
            ErrorKind::Io(kind) => write!(f, "I/O error: {kind}")?,
        }
        write!(f, " at byte offset {}", self.offset)
    }
}

impl std::error::Error for SabError {}

impl From<SabError> for io::Error {
    fn from(e: SabError) -> Self {
        match e.kind {
            ErrorKind::Io(kind) => kind.into(),
            _ => io::Error::new(io::ErrorKind::InvalidData, e),
        }
    }
}

/// Result alias used throughout the crate.
pub type Result<T, E = SabError> = std::result::Result<T, E>;
