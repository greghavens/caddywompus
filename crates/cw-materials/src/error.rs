//! Error types of the crate.
//!
//! The SPD reader fails the whole library on a container or zlib error (settled choice, spec
//! section 3.7); unresolved links are reported but kept, not failed.

use std::fmt;

/// Crate-wide error.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MaterialsError {
    /// The file does not start with the `spd!` magic.
    BadMagic,
    /// The format version has a nonzero low 16 bits (rejected by the translator's header check).
    BadVersion(u32),
    /// The index offset is below 8 (rejected by the translator's header check).
    IndexTooLow(u64),
    /// The header is shorter than the 48-byte layout needs.
    TruncatedHeader,
    /// A segment or index offset/size pair runs past the end of the file.
    OutOfBounds {
        /// Field that ran past the end.
        field: &'static str,
        /// Offset the field names.
        offset: u64,
        /// Length the field claims.
        length: u64,
        /// Actual file length.
        file_len: u64,
    },
    /// A stored-bytes checksum does not match the entry's `hash`.
    ChecksumMismatch {
        /// Entry name the checksum was computed for.
        entry: String,
        /// Checksum recorded in the container.
        expected: u64,
        /// Checksum recomputed from the stored bytes.
        actual: u64,
    },
    /// A zlib stream could not be inflated (truncated, corrupted or wrong stream type).
    Zlib(String),
    /// A segment inflated to a length other than the recorded `dsize`.
    SizeMismatch {
        /// Entry name.
        entry: String,
        /// Length recorded in the container.
        expected: usize,
        /// Length actually inflated.
        actual: usize,
    },
    /// The index XML is malformed.
    IndexXml(String),
    /// An atom reference is out of range for the atom table.
    AtomOutOfRange {
        /// The offending reference text.
        reference: String,
        /// Number of atoms in the table.
        table_len: usize,
    },
    /// An atom-encoded document is missing a part the grammar requires.
    MalformedDocument(String),
    /// A JSON document (ATF physical-material extension data, section 7.3) is malformed.
    Json(String),
    /// A link names an asset that is not in this library (kept by the reader, reported).
    UnresolvedLink(String),
    /// An `.adsklib` ZIP layout problem (section 7.4).
    AdskLib(String),
    /// A material-library container (`.matlib`) ZIP layout problem (section 7.4).
    MatLib(String),
    /// A small XML side-car file is malformed (section 8).
    XmlCar(String),
    /// I/O failure.
    Io(String),
}

impl fmt::Display for MaterialsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BadMagic => write!(f, "not an SPD file: bad magic"),
            Self::BadVersion(v) => {
                write!(f, "SPD format version {v:#010x} has nonzero low 16 bits")
            }
            Self::IndexTooLow(off) => write!(f, "SPD index offset {off} below 8"),
            Self::TruncatedHeader => write!(f, "SPD header shorter than 48 bytes"),
            Self::OutOfBounds {
                field,
                offset,
                length,
                file_len,
            } => write!(
                f,
                "SPD {field} runs past end of file: offset {offset} + length {length} > {file_len}"
            ),
            Self::ChecksumMismatch {
                entry,
                expected,
                actual,
            } => {
                write!(
                    f,
                    "checksum mismatch for {entry}: stored {expected}, computed {actual}"
                )
            }
            Self::Zlib(msg) => write!(f, "zlib error: {msg}"),
            Self::SizeMismatch {
                entry,
                expected,
                actual,
            } => {
                write!(
                    f,
                    "inflated size mismatch for {entry}: recorded {expected}, got {actual}"
                )
            }
            Self::IndexXml(msg) => write!(f, "malformed SPD index XML: {msg}"),
            Self::AtomOutOfRange {
                reference,
                table_len,
            } => {
                write!(
                    f,
                    "atom reference {reference:?} out of range (table holds {table_len})"
                )
            }
            Self::MalformedDocument(msg) => write!(f, "malformed SPD document: {msg}"),
            Self::Json(msg) => write!(f, "malformed JSON document: {msg}"),
            Self::UnresolvedLink(link) => write!(f, "unresolved link {link}"),
            Self::AdskLib(msg) => write!(f, "adsklib error: {msg}"),
            Self::MatLib(msg) => write!(f, "material library error: {msg}"),
            Self::XmlCar(msg) => write!(f, "XML side-car error: {msg}"),
            Self::Io(msg) => write!(f, "I/O error: {msg}"),
        }
    }
}

impl std::error::Error for MaterialsError {}

impl From<std::io::Error> for MaterialsError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e.to_string())
    }
}

/// Result alias for this crate.
pub type Result<T> = std::result::Result<T, MaterialsError>;
