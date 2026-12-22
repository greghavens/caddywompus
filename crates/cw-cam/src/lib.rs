//! `cw-cam`: the Manufacture (CAM) core of caddywompus.
//!
//! Everything here runs locally and works on files the user owns:
//!
//! - [`error`]: the failure model of the CAM API layer (every argument or state failure is
//!   code 3, broken internal invariants are code 2, declared-but-unimplemented members are
//!   code 5).
//!
//! - [`enums`]: the public CAM enumerations with their integer values.
//!
//! Units follow the CAM conventions: lengths in centimetres, angles in radians, except where a
//! value type says otherwise (feed rates are mm/min, spindle speeds rpm; see
//! [`params::FloatValueType`]).

pub mod enums;
pub mod error;

pub use error::{CamError, CamResult, ErrorCode};
