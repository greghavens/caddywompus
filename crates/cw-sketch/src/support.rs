//! Test fixtures shared by the crate's modules.

use cw_geom::Line3D;
use cw_math::Point3;

pub mod fixtures {
    use super::*;

    #[must_use]
    pub fn line() -> Line3D {
        Line3D::create_proper(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0))
            .expect("valid fixture line")
    }
}
