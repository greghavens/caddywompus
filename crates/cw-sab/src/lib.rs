//! Reader and writer for the binary body format stored in Fusion design archives
//! (`.smb` bodies and `.smbh` bodies with modelling history).
//!
//! A stream is a header ([`Header`]: magic, four raw integers, three string tokens, three
//! double tokens) followed by tagged tokens ([`Token`]) that form records, history section
//! markers and an end marker ([`record`]).
//!
//! * [`Tokenizer`] reads tokens from a byte slice without copying or allocating: strings and
//!   names borrow from the input, numbers are decoded with their exact bit patterns.
//! * [`SabFile`] checks a whole stream as the kernel restores it with the given [`Restore`]
//!   choices (with or without history, stopping on problems or carrying on past them) and
//!   gives the entity-level view: [`Record`]s with their type names, index and field tokens,
//!   and a [`RecordIndex`] to resolve pointers.
//! * [`Writer`] encodes headers, tokens and records. Writing back what was read reproduces the
//!   input byte for byte.
//!
//! ```
//! use cw_sab::{Header, Restore, SabFile, Token, Writer};
//!
//! let header = Header::fusion("ASM 227.3.1.65535 NT", "", 1, false).unwrap();
//! let mut w = Writer::for_header(&header).unwrap();
//! w.record(
//!     [&b"asmheader"[..]],
//!     [Token::Pointer(-1), Token::Int(-1), Token::Str("227.3.1.65535".into())],
//! )
//! .unwrap();
//! w.record([&b"body"[..]], [Token::Pointer(-1), Token::Int(-1)]).unwrap();
//! w.end_marker(header.marker_word()).unwrap();
//! let bytes = w.into_inner();
//!
//! let file = SabFile::parse(&bytes, Restore::FUSION_BODY).unwrap();
//! assert!(!file.header().has_history());
//! let names: Vec<String> = file.records().map(|r| r.type_name().to_string()).collect();
//! assert_eq!(names, ["asmheader", "body"]);
//! let body = file.index().entity(1).copied().unwrap();
//! assert!(body.type_name().is("body"));
//! assert_eq!(body.fields().next().unwrap().unwrap(), Token::Pointer(-1));
//! assert_eq!(file.to_vec().unwrap(), bytes);
//! ```

#![warn(missing_docs)]

pub mod acis;
pub mod error;
pub mod format;
pub mod header;
mod layouts;
pub mod plane;
pub mod read;
pub mod record;
pub mod restore;
mod subtype;
pub mod token;
pub mod typed;
pub mod write;

pub use error::{ErrorKind, Result, SabError};
pub use format::{Endian, Format, Magic};
pub use header::{HISTORY_FLAG, Header};
pub use read::Tokenizer;
pub use record::{
    Item, Items, Marker, Record, RecordIndex, SabFile, Section, Segments, StreamEnd, TypeName,
};
pub use restore::{Problems, Restore};
pub use token::{Str, StrForm, Token};
pub use typed::{Transform, TypedReader, UNDEFINED_ENUM};
pub use write::{Writer, encode_token};
