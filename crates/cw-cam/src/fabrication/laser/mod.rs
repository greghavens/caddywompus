//! Composite laser projection paths. Geometry is in model coordinates (cm).

pub mod dxf;

use cw_math::Point3;

/// Projector trail on a named layer.
#[derive(Clone, Debug, PartialEq)]
pub struct Trail {
    /// Layer name in the output.
    pub layer: String,
    /// Ordered points in cm.
    pub points: Vec<Point3>,
    /// Include the final segment back to the start.
    pub closed: bool,
}
