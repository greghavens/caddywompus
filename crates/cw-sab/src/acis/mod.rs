//! ACIS save files: the SAT text form and the SAB binary form of the same records.
//!
//! * [`model`]: the record form both encodings share: [`model::Record`]s of typed
//!   fields to write, [`model::RawRecord`]s of tokens read back, and a typed
//!   [`model::Cursor`] over them.
//! * [`text`]: the text encoding (three header lines, one record per line, `#` ends a
//!   record, the end marker).
//! * [`binary`]: the binary encoding, on this crate's [`Tokenizer`](crate::Tokenizer)
//!   and [`Writer`](crate::Writer).
//! * [`layout`]: the save version table and the field layouts shared by several record
//!   kinds (B-spline data blocks, enumeration words).
//!
//! * [`entities`]: kernel bodies to records and back, through a neutral body form.

use std::fmt;

use crate::SabError;

pub mod binary;
pub mod entities;
pub mod layout;
pub mod model;
pub mod text;

/// Why an ACIS save or restore failed.
#[derive(Clone, Debug, PartialEq)]
pub enum AcisError {
    /// The data is not well-formed ACIS (a missing header line, a record cut short, a
    /// field of the wrong kind).
    Malformed(String),
    /// Well-formed data holding something this code does not handle (a record kind, a
    /// procedural curve or surface).
    Unsupported(String),
    /// A request the format cannot carry out (an unknown save version, a value out of
    /// range).
    Invalid(String),
    /// A geometry or topology operation failed on otherwise valid input (a curve or
    /// surface the NURBS layer refuses, a topology the kernel rejects).
    Failed(String),
    /// The binary token layer refused the stream.
    Sab(SabError),
}

impl fmt::Display for AcisError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Malformed(m) => write!(f, "ACIS: {m}"),
            Self::Unsupported(m) => write!(f, "ACIS: unsupported: {m}"),
            Self::Invalid(m) => write!(f, "ACIS: invalid: {m}"),
            Self::Failed(m) => write!(f, "ACIS: failed: {m}"),
            Self::Sab(e) => write!(f, "ACIS binary stream: {e}"),
        }
    }
}

impl std::error::Error for AcisError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Sab(e) => Some(e),
            _ => None,
        }
    }
}

impl From<SabError> for AcisError {
    fn from(e: SabError) -> Self {
        Self::Sab(e)
    }
}

/// The result of ACIS operations.
pub type Result<T> = std::result::Result<T, AcisError>;
