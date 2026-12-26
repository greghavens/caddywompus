//! `cw-translators`: local file import and export for caddywompus.
//!
//! The crate follows the translation framework the reference product uses underneath its
//! per-format translators (translators-and-derivatives.md, cited below by section):
//!
//! - [`atf`]: the translation processor, the object model, producers and consumers (§2);
//! - [`options`]: the per-format option classes with their defaults (§3);
//! - [`neutron`]: the bridge between the object model and a design (§4);
//! - [`ext`]: the extension data the formats carry (§5);
//! - [`formats`]: the format readers and writers (§6 onwards);
//! - [`requests`]: the per-format save options and the open, import and export flows;
//! - [`tess`]: the B-Rep faceter the mesh writers use;
//! - [`error`], [`units`]: the error model and the unit tables;
//! - [`clock`]: local time for the header time stamps.
//!
//! Units: lengths are centimetres and angles radians unless a format says otherwise.

pub mod atf;
pub mod clock;
pub mod companion;
pub mod design_export;
pub mod error;
pub mod ext;
pub mod formats;
pub mod neutron;
pub mod options;
pub mod requests;
pub mod tess;
pub mod units;

pub use error::{ErrorKind, FileErrorCode, Result, TranslatorError};
pub use units::{AtfUnit, InsUnits};
