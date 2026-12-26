//! MaterialX: the document model with its reader and writer, the shipped data libraries and
//! node library, and the conversion of appearances into MaterialX documents.

pub mod bake;
pub mod convert;
pub mod document;
mod files;
pub mod from_api;
pub mod generic_form;
pub mod generic_ops;
pub mod library;
pub mod props;
pub mod stdsurf;
pub mod upgrade;
pub mod value;
pub mod xml;

use std::fmt;

/// A MaterialX failure.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MtlxError {
    /// The XML could not be parsed.
    Parse(xml::XmlError),
    /// A document-level failure, with the loader's message.
    Exception(String),
}

impl fmt::Display for MtlxError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Parse(e) => write!(f, "XML parse error ({e})"),
            Self::Exception(m) => f.write_str(m),
        }
    }
}

impl std::error::Error for MtlxError {}

/// Result of MaterialX operations.
pub type Result<T> = std::result::Result<T, MtlxError>;
