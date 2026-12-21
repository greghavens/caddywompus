//! NURBS curves and surfaces for caddywompus.
//!
//! - [`basis`]: B-spline basis functions and their derivatives (allocation-free, stack
//!   buffers), knot spans and knot-vector validation.
//! - [`policy`]: every behaviour choice not yet confirmed against Fusion, one named item each
//!   (listed in the crate's `UNCERTAIN.md`).
//!
//! Units are centimetres, as everywhere in caddywompus.

#![warn(missing_docs)]

pub mod basis;
mod candidates;
pub mod convert;
pub mod curve;
pub mod curve_eval;
pub mod error;
pub mod eval;
pub mod point;
pub mod policy;
pub mod properties;
pub(crate) mod spline;
pub mod surface;
mod surface_eval;

pub use curve::{NurbsCurve, NurbsCurve2, NurbsCurve3, NurbsCurveData};
pub use error::NurbsError;
pub use eval::MAX_DERIVATIVE_ORDER;
pub use point::{ControlPoint, Homogeneous};
pub use properties::NurbsSurfaceProperties;
pub use surface::{Direction, NurbsSurface, NurbsSurfaceData};
