//! `cw-translators`: local file import and export for caddywompus.
//!
//! The crate follows the translation framework the reference product uses underneath its
//! per-format translators (translators-and-derivatives.md, cited below by section):
//!
//! - [`error`], [`units`]: the error model and the unit tables.
//!
//! Units: lengths are centimetres and angles radians unless a format says otherwise.
//! Open questions are registered in `UNCERTAIN.md`, each with a pin in
//! `tests/uncertain.rs` (`#[ignore = "needs differential confirmation"]` while open).

pub mod atf;
pub mod error;
pub mod ext;
pub mod formats;
pub mod neutron;
pub mod options;
pub mod tess;
pub mod units;

pub use error::{ErrorKind, FileErrorCode, Result, TranslatorError};
pub use units::{AtfUnit, InsUnits};
