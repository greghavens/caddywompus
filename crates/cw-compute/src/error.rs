//! Error type for compute operations.

use std::fmt;

use crate::Backend;

/// Failure of a compute-layer operation: a backend that is not compiled in or has no device on
/// this machine, a device failing at creation or launch, or an empty batch.
#[derive(Clone, Debug, PartialEq)]
pub enum ComputeError {
    /// The build does not contain the requested backend (its cargo feature is off).
    BackendNotCompiled(Backend),
    /// No device of the requested backend is present on this machine (or none answered probing).
    NoDevice(Backend),
    /// A device failed while being created, queried or launched on (the runtime refused or
    /// panicked). The payload describes the failure.
    Device(String),
    /// The batch input cannot produce a result (for example an empty batch asked for a minimum).
    InvalidInput(&'static str),
}

impl fmt::Display for ComputeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BackendNotCompiled(b) => {
                write!(
                    f,
                    "backend {b} is not compiled in (enable its cargo feature)"
                )
            }
            Self::NoDevice(b) => write!(f, "no {b} device available on this machine"),
            Self::Device(msg) => write!(f, "device failure: {msg}"),
            Self::InvalidInput(msg) => write!(f, "invalid input: {msg}"),
        }
    }
}

impl std::error::Error for ComputeError {}
