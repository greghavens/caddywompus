//! The error type shared by the reader and the writer.
//!
//! The reader fails where the kernel's restore fails, with an [`ErrorKind`] for each kind of
//! failure it reports; [`ErrorKind::restore_code`] gives the numeric code a restore reports
//! for it.

use std::{fmt, io};

/// What went wrong while reading or writing a binary body stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ErrorKind {
    /// The stream does not start with a known magic string (or is shorter than one).
    BadMagic,
    /// The data ends inside a token, or before the stream's last item.
    UnexpectedEof,
    /// The header integers are cut short or fail the header checks (for every integer format
    /// the magic allows), or the record count is 0 in a stream too old to end with a marker;
    /// the reason says which.
    BadHeader(&'static str),
    /// The full save version (carried) is below the oldest one the kernel reads.
    SaveVersionTooOld(i64),
    /// The full save version (carried) is newer than the kernel.
    SaveVersionTooNew(i64),
    /// The full save version (carried) belongs to the range of old versions the kernel does
    /// not read.
    IncompatibleSaveVersion(i64),
    /// Writing: the requested save version is outside the range the kernel writes (the
    /// header version asked for).
    UnsupportedVersion(i64),
    /// Writing: a kernel version string that does not name a major and minor version
    /// (`ASM <major>.<minor>…`).
    BadKernelVersion,
    /// An integer was expected and another token was found. The kernel reports the same
    /// failure for a missing pointer, string, character, short integer or type name.
    MissingInteger,
    /// A double or single-precision value (or a position, vector or parameter position) was
    /// expected and another token was found.
    MissingReal,
    /// A logical was expected and another token was found.
    MissingLogical,
    /// A 64-bit integer was expected and another token was found.
    MissingInt64,
    /// An enumeration value was expected and another token was found.
    MissingEnum,
    /// A type name was expected and another token, or text, was found.
    MissingTypeName,
    /// A type name of 255 bytes or more (parts joined by `-`), or a string length of -1 where
    /// a token is skipped.
    IdentifierTooLong,
    /// The data is inconsistent and the restore stops: a non-finite number, a negative or
    /// oversized length, an undefined enumeration value, a bulletin board owned by another
    /// delta state, a bulletin linking entities of different types and the like; the reason
    /// says which.
    Inconsistent(&'static str),
    /// A record's type name is not one the kernel can restore (the end marker in a stream
    /// with a record count, for example).
    UnknownEntityType,
    /// A `ref` subtype names a subtype that has not been read.
    UnknownSubtype(i64),
    /// A bulletin board or bulletin of an old history section does not carry its name.
    BadBulletinName,
    /// The history section is inconsistent: a ring of partner delta states is broken.
    BrokenHistory,
    /// A pointer names an entity record of a type the field does not allow (carried: the
    /// pointer), for example a history stream's entity that is not a history attribute.
    WrongEntityType(i64),
    /// A pointer is neither negative (null) nor the index of an entity record it may refer
    /// to.
    PointerOutOfRange(i64),
    /// An integer of an 8-byte stream is outside the signed 32-bit range the kernel accepts,
    /// or (writing) an integer does not fit 32 bits.
    IntegerOutOfRange(i64),
    /// Writing: a string or name is too long for the form chosen for it.
    StringTooLong {
        /// The tag of the chosen form.
        tag: u8,
        /// The length that was asked for.
        len: usize,
    },
    /// Writing: a token or marker that cannot be written where the writer was asked to put
    /// it (an end-of-record token among a record's fields, a text-block string, a record of
    /// another format).
    Misplaced(&'static str),
    /// A failure inside a subtype's data that stops the restore whatever it does with
    /// problems, with the code the kernel reports and what was wrong.
    Subtype {
        /// The kernel's code.
        code: u32,
        /// What was wrong.
        what: &'static str,
    },
    /// The underlying writer failed.
    Io(io::ErrorKind),
}

impl ErrorKind {
    /// The code a restore reports for this failure, or `None` for the errors only the writer
    /// raises.
    pub const fn restore_code(self) -> Option<u32> {
        Some(match self {
            Self::BadMagic | Self::BadHeader(_) => 58000,
            Self::SaveVersionTooOld(_) => 65003,
            Self::SaveVersionTooNew(_) => 65005,
            Self::IncompatibleSaveVersion(_) => 65006,
            Self::IdentifierTooLong => 75001,
            Self::UnexpectedEof => 75003,
            Self::MissingLogical => 75004,
            Self::MissingInteger | Self::MissingTypeName => 75005,
            Self::MissingInt64 => 75006,
            Self::MissingReal => 75007,
            Self::IntegerOutOfRange(_) => 75008,
            Self::MissingEnum => 75013,
            Self::Inconsistent(_) => 75015,
            Self::UnknownEntityType => 65010,
            Self::UnknownSubtype(_) => 65011,
            Self::PointerOutOfRange(_) => 65000,
            Self::BadBulletinName | Self::BrokenHistory => 81004,
            Self::WrongEntityType(_) => 65000,
            Self::Subtype { code, .. } => code,
            Self::UnsupportedVersion(_)
            | Self::BadKernelVersion
            | Self::StringTooLong { .. }
            | Self::Misplaced(_)
            | Self::Io(_) => return None,
        })
    }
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
            ErrorKind::BadHeader(why) => write!(f, "invalid header: {why}")?,
            ErrorKind::SaveVersionTooOld(v) => write!(f, "save version {v} is too old")?,
            ErrorKind::SaveVersionTooNew(v) => write!(f, "save version {v} is too new")?,
            ErrorKind::IncompatibleSaveVersion(v) => {
                write!(f, "save version {v} cannot be read")?;
            }
            ErrorKind::UnsupportedVersion(v) => write!(f, "unsupported save version {v}")?,
            ErrorKind::BadKernelVersion => f.write_str("kernel version string has no version")?,
            ErrorKind::MissingInteger => f.write_str("expected an integer")?,
            ErrorKind::MissingReal => f.write_str("expected a real number")?,
            ErrorKind::MissingLogical => f.write_str("expected a logical")?,
            ErrorKind::MissingInt64 => f.write_str("expected a 64-bit integer")?,
            ErrorKind::MissingEnum => f.write_str("expected an enumeration value")?,
            ErrorKind::MissingTypeName => f.write_str("expected a type name")?,
            ErrorKind::IdentifierTooLong => f.write_str("identifier too long")?,
            ErrorKind::Inconsistent(why) => write!(f, "inconsistent data: {why}")?,
            ErrorKind::UnknownEntityType => f.write_str("unknown entity type")?,
            ErrorKind::UnknownSubtype(i) => write!(f, "subtype reference {i} is not defined")?,
            ErrorKind::BadBulletinName => f.write_str("bulletin board or bulletin unnamed")?,
            ErrorKind::BrokenHistory => f.write_str("broken ring of partner delta states")?,
            ErrorKind::WrongEntityType(p) => {
                write!(f, "pointer {p} names an entity of the wrong type")?;
            }
            ErrorKind::PointerOutOfRange(p) => {
                write!(f, "pointer {p} does not refer to an entity record")?;
            }
            ErrorKind::IntegerOutOfRange(v) => {
                write!(f, "integer {v} is outside the signed 32-bit range")?;
            }
            ErrorKind::StringTooLong { tag, len } => {
                write!(f, "length {len} too long for token tag 0x{tag:02x}")?;
            }
            ErrorKind::Misplaced(what) => write!(f, "misplaced token: {what}")?,
            ErrorKind::Subtype { code, what } => write!(f, "subtype data: {what} ({code})")?,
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
