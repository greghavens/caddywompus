//! B-Rep construction layer: transient geometry, the B-Rep builder definition
//! tree, the temporary-manager API and SAT/SMT file I/O.
//!
//! Ground truth: the `brep-geometry-construction` feature map. Units are
//! centimetres and radians everywhere; tolerances follow Fusion's gTol rules
//! (see [`conventions`]).

pub mod conventions;
pub mod error;

pub use error::{BrepError, ErrorCode};
