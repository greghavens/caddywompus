//! Analytic curves and surfaces with evaluators.

#![warn(missing_docs)]

mod conic;
pub mod conventions;
pub mod curve2d;
pub mod curve3d;
pub mod error;
mod segment;
pub mod types;
mod util;

pub use curve2d::Line2D;
pub use curve3d::{InfiniteLine3D, Line3D};
pub use error::{ErrorCode, GeomError};
pub use types::{Curve2DType, Curve3DType, SurfaceType};
