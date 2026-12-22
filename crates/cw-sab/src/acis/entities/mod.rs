//! Kernel bodies to ACIS records and back.
//!
//! * [`form`]: the neutral body form records are written from and read into.
//! * [`topology`]: kernel topology to the neutral form and back.
//! * [`senses`]: loop sides and parameter unwrapping on closed surfaces.
//! * [`geometry`]: curve trimming, reversed surfaces and exact NURBS forms.
//! * [`write`]: the neutral form to records at a save version.
//! * [`read`]: decoded records to the neutral form.

pub mod form;
pub mod geometry;
pub mod read;
pub mod senses;
pub mod topology;
pub mod write;

use super::AcisError;

pub(crate) fn invalid(m: impl Into<String>) -> AcisError {
    AcisError::Invalid(m.into())
}

pub(crate) fn unsupported(m: impl Into<String>) -> AcisError {
    AcisError::Unsupported(m.into())
}

pub(crate) fn failed(m: impl Into<String>) -> AcisError {
    AcisError::Failed(m.into())
}
