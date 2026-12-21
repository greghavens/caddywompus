//! `CoordinateSystem3D`: a minimal transient value type (origin plus three axes).
//!
//! **No ground truth**: the construction feature map does not describe a `CoordinateSystem3D`
//! member set (it appears only in the dispatch scope), so this is the smallest type that can
//! carry a placement for the manager's transform paths. The rules below are provisional and
//! pinned in `UNCERTAIN.md`.

use cw_math::{Matrix4, Point3, Tolerance, Vector3};

use crate::error::BRepError;

/// A coordinate system: an origin and three axis directions, stored as a 4×4 placement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoordinateSystem3D {
    matrix: Matrix4,
}

impl CoordinateSystem3D {
    /// Creates the system. The axes are stored normalised; a zero-length or non-finite axis
    /// is rejected with code 3.
    ///
    /// # Errors
    /// Code 3 for a non-finite origin or a zero-length axis (`invalid argument origin`,
    /// `invalid argument x_axis` and friends); the axes need not be perpendicular (they are
    /// stored as given, normalised).
    pub fn create(
        origin: Point3,
        x_axis: Vector3,
        y_axis: Vector3,
        z_axis: Vector3,
    ) -> Result<Self, BRepError> {
        if !origin.x.is_finite() || !origin.y.is_finite() || !origin.z.is_finite() {
            return Err(BRepError::validation("origin"));
        }
        let x = unit_axis(x_axis, "x_axis")?;
        let y = unit_axis(y_axis, "y_axis")?;
        let z = unit_axis(z_axis, "z_axis")?;
        Ok(Self {
            matrix: Matrix4::from_coordinate_system(origin, x, y, z),
        })
    }

    /// The origin.
    #[must_use]
    pub fn origin(&self) -> Point3 {
        self.matrix.get_as_coordinate_system().0
    }

    /// The X axis (normalised).
    #[must_use]
    pub fn x_axis(&self) -> Vector3 {
        self.matrix.get_as_coordinate_system().1
    }

    /// The Y axis (normalised).
    #[must_use]
    pub fn y_axis(&self) -> Vector3 {
        self.matrix.get_as_coordinate_system().2
    }

    /// The Z axis (normalised).
    #[must_use]
    pub fn z_axis(&self) -> Vector3 {
        self.matrix.get_as_coordinate_system().3
    }

    /// The placement matrix.
    #[must_use]
    pub fn matrix(&self) -> Matrix4 {
        self.matrix
    }

    /// A copy of this system.
    #[must_use]
    pub fn copy(&self) -> CoordinateSystem3D {
        Clone::clone(self)
    }
}

fn unit_axis(axis: Vector3, name: &'static str) -> Result<Vector3, BRepError> {
    if !axis.x.is_finite() || !axis.y.is_finite() || !axis.z.is_finite() {
        return Err(BRepError::validation(name));
    }
    if axis.length() <= Tolerance::GLOBAL.equal_vector {
        return Err(BRepError::validation(name));
    }
    Ok(axis.normalized())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip() {
        let cs = CoordinateSystem3D::create(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::X,
            Vector3::Y,
            Vector3::Z,
        )
        .unwrap();
        assert_eq!(cs.origin(), Point3::new(1.0, 2.0, 3.0));
        assert_eq!(cs.x_axis(), Vector3::X);
        assert_eq!(cs.z_axis(), Vector3::Z);
    }

    #[test]
    fn rejects_zero_axis() {
        assert!(CoordinateSystem3D::create(
            Point3::ORIGIN,
            Vector3::ZERO,
            Vector3::Y,
            Vector3::Z
        )
        .is_err());
    }

    #[test]
    fn normalises_long_axes() {
        let cs = CoordinateSystem3D::create(
            Point3::ORIGIN,
            Vector3::new(5.0, 0.0, 0.0),
            Vector3::Y,
            Vector3::Z,
        )
        .unwrap();
        assert_eq!(cs.x_axis(), Vector3::X);
    }
}