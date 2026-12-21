//! The error type shared by the reader and the writer.

use std::path::PathBuf;
use std::{fmt, io};

/// An error from reading, writing or validating a `.c3d` container.
#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// The underlying reader or writer failed.
    Io(io::Error),
    /// The file does not start with [`crate::MAGIC`]: it is not a `.c3d` container.
    InvalidMagic,
    /// The format version is not the one this crate reads or writes.
    UnsupportedVersion {
        /// The version found in the header.
        found: u32,
    },
    /// A header field is inconsistent (size, arena start, commit hint or count).
    BadHeader(&'static str),
    /// A record, chunk or string runs past the end of the data.
    Truncated(&'static str),
    /// An offset or a length does not fit inside the file (or before the arena start).
    OffsetOutOfRange {
        /// Which record or chunk the value came from.
        what: &'static str,
        /// The offending offset.
        offset: u64,
        /// The length that must fit after the offset.
        span: u64,
        /// The data length the values were checked against.
        file_len: u64,
    },
    /// A BLAKE3 hash does not match the bytes it covers (chunk content or commit record).
    BadHash(&'static str),
    /// A section id, the tool stamp or the save message is not acceptable.
    BadName(&'static str),
    /// A flag word holds bits this format version does not define.
    BadFlags {
        /// Which record the flags came from.
        what: &'static str,
        /// The flag word found.
        flags: u64,
    },
    /// A count exceeds the format's bound.
    TooMany {
        /// Which count was too large.
        what: &'static str,
        /// The value found.
        found: u64,
        /// The bound.
        max: u64,
    },
    /// Compressed data is malformed, truncated, or holds data after the end of the frame.
    Corrupt(&'static str),
    /// A chunk's decompressed data differs from the length recorded in its reference.
    SizeMismatch {
        /// Size recorded in the chunk reference.
        expected: u64,
        /// Size actually produced.
        actual: u64,
    },
    /// A section id appears twice in one commit.
    DuplicateSection(String),
    /// A `blob/*` section is not referenced by any `segment/*/records` section: the commit is
    /// rejected (the format's blob-reference policy).
    UnreferencedBlob(String),
    /// The commit ordinal is not in the file's history.
    NoSuchVersion {
        /// The requested 1-based ordinal.
        ordinal: usize,
    },
    /// The section id is not in the commit it was asked for.
    NoSuchSection(String),
    /// The writer still holds sections staged for a commit that never happened.
    PendingSections {
        /// How many sections were staged.
        count: usize,
    },
    /// Another writer holds the path-scoped lock: a `.c3d` file allows one writer handle at
    /// a time, so a stale handle cannot publish over a newer one.
    Locked,
    /// [`Container::create`](crate::Container::create) found an occupied path: existing files
    /// are never truncated or replaced by creation.
    AlreadyExists(PathBuf),
    /// The zstd compressor failed (not expected in practice).
    Compress,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "I/O error: {e}"),
            Self::InvalidMagic => f.write_str("not a .c3d container: bad magic"),
            Self::UnsupportedVersion { found } => {
                write!(f, "unsupported .c3d format version {found}")
            }
            Self::BadHeader(what) => write!(f, "bad .c3d header: {what}"),
            Self::Truncated(what) => write!(f, "truncated .c3d container: {what}"),
            Self::OffsetOutOfRange {
                what,
                offset,
                span,
                file_len,
            } => write!(
                f,
                "{what} at offset {offset} + {span} bytes does not fit in the {file_len}-byte file"
            ),
            Self::BadHash(what) => write!(f, "hash mismatch: {what}"),
            Self::BadName(what) => write!(f, "bad name: {what}"),
            Self::BadFlags { what, flags } => {
                write!(f, "bad {what} flags: {flags:#x}")
            }
            Self::TooMany { what, found, max } => {
                write!(f, "too many {what}: {found} (bound {max})")
            }
            Self::Corrupt(what) => write!(f, "corrupt {what}"),
            Self::SizeMismatch { expected, actual } => {
                write!(f, "size mismatch: expected {expected}, got {actual}")
            }
            Self::DuplicateSection(id) => write!(f, "duplicate section id {id:?}"),
            Self::UnreferencedBlob(id) => {
                write!(f, "section {id:?} is a blob no segment records reference")
            }
            Self::NoSuchVersion { ordinal } => {
                write!(f, "no commit with ordinal {ordinal}")
            }
            Self::NoSuchSection(id) => {
                write!(f, "no section {id:?} in the commit")
            }
            Self::PendingSections { count } => {
                write!(
                    f,
                    "{count} section(s) staged for a commit that never happened"
                )
            }
            Self::Locked => {
                f.write_str("another writer holds the lock on this .c3d file")
            }
            Self::AlreadyExists(path) => {
                write!(f, "path already exists: {}", path.display())
            }
            Self::Compress => f.write_str("zstd compression failed"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<io::Error> for Error {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

/// The result of a container operation.
pub type Result<T> = std::result::Result<T, Error>;
