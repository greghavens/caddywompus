//! 3D analytic curves.

mod line;

pub(crate) use line::point_on_line;
pub use line::{InfiniteLine3D, Line3D};
