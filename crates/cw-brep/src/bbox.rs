//! The bounding-box transient geometry types (§5.3): `BoundingBox3D` and
//! `OrientedBoundingBox3D`.
//!
//! Both wrap the `cw-math` storage (`BoundingBox3`, `OrientedBoundingBox3`) and add the
//! Fusion API semantics read off the decompiled `XLayer10` bodies: corner normalisation at
//! creation, the ε containment rule of `BoundingBox3D`, `intersects` as the negation of
//! `isDisjoint` (touching boxes intersect, no tolerance), and the right-angle and size
//! validation of the oriented box.
//!
//! Null and wrong-class arguments (which Fusion reports with codes 3 and 2) are unrepresentable
//! in this type system: the storage is always the right class and never null.

use cw_geom::ErrorCode;
use cw_math::{BoundingBox3, MathError, OrientedBoundingBox3, Point3, Tolerance, Vector3};

use crate::error::BRepError;

/// An axis-aligned bounding box in centimetres (`BoundingBox3D`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundingBox3D {
    inner: BoundingBox3,
}

impl BoundingBox3D {
    /// A box from two corners, normalised: the constructor orders the corners so the result
    /// holds the minimum and maximum of the pair ((1,1,1),(0,0,0) gives min (0,0,0), max
    /// (1,1,1); mixed corners (1,0,3),(0,2,0) give maximum (1,2,3)).
    #[must_use]
    pub fn create(min_point: Point3, max_point: Point3) -> Self {
        Self {
            inner: BoundingBox3::new(min_point, max_point),
        }
    }

    /// The minimum corner.
    #[must_use]
    pub fn min_point(&self) -> Point3 {
        self.inner.min
    }

    /// Sets the minimum corner. The setter always succeeds (Fusion returns true).
    pub fn set_min_point(&mut self, value: Point3) -> bool {
        self.inner.set_min_point(value);
        true
    }

    /// The maximum corner.
    #[must_use]
    pub fn max_point(&self) -> Point3 {
        self.inner.max
    }

    /// Sets the maximum corner. The setter always succeeds (Fusion returns true).
    pub fn set_max_point(&mut self, value: Point3) -> bool {
        self.inner.set_max_point(value);
        true
    }

    /// Containment test with the Fusion ε rule: the box is checked per coordinate with
    /// strict inequalities grown by the equal-point tolerance (`1e-10` cm), so a boundary
    /// point is inside but a point exactly ε outside is not. A box whose minimum exceeds its
    /// maximum on any axis contains nothing.
    #[must_use]
    pub fn contains(&self, point: Point3) -> bool {
        let eps = Tolerance::GLOBAL.equal_point;
        let (min, max) = (self.inner.min, self.inner.max);
        min.x <= max.x
            && min.y <= max.y
            && min.z <= max.z
            && point.x - min.x > -eps
            && point.x - max.x < eps
            && point.y - min.y > -eps
            && point.y - max.y < eps
            && point.z - min.z > -eps
            && point.z - max.z < eps
    }

    /// Grows the box to include `point`. The operation always succeeds (Fusion returns true).
    pub fn expand(&mut self, point: Point3) -> bool {
        self.inner.expand(point);
        true
    }

    /// True when the boxes overlap: the negation of `isDisjoint`, so boxes that only touch
    /// intersect, with no tolerance.
    #[must_use]
    pub fn intersects(&self, other: &BoundingBox3D) -> bool {
        self.inner.intersects(&other.inner)
    }

    /// Grows this box to the union of both boxes; the argument is not changed.
    pub fn combine(&mut self, other: &BoundingBox3D) -> bool {
        self.inner.combine(&other.inner);
        true
    }

    /// A copy of this box.
    #[must_use]
    pub fn copy(&self) -> BoundingBox3D {
        *self
    }

    /// The underlying storage (read-only).
    #[must_use]
    pub fn storage(&self) -> &BoundingBox3 {
        &self.inner
    }
}

/// An oriented box (`OrientedBoundingBox3D`): a centre, two perpendicular unit directions
/// (length and width; the height direction is their cross product) and three sizes in cm.
///
/// The magnitudes of the two direction vectors are ignored (they are normalised). The
/// right-angle test passes at δ = 1e−12 and fails at 1.1e−12 (the global vector tolerance);
/// sizes admit zero and reject −1 with code 3.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrientedBoundingBox3D {
    inner: OrientedBoundingBox3,
}

impl OrientedBoundingBox3D {
    /// Creates the oriented box.
    ///
    /// # Errors
    /// Code 3 for a zero-length direction (`invalid argument lengthDirection` /
    /// `invalid argument widthDirection`), a width direction not perpendicular to the length
    /// direction (same `widthDirection` message), or a size that is not finite and ≥ 0
    /// (`invalid argument length` / `width` / `height`).
    pub fn create(
        center_point: Point3,
        length_direction: Vector3,
        width_direction: Vector3,
        length: f64,
        width: f64,
        height: f64,
    ) -> Result<Self, BRepError> {
        Ok(Self {
            inner: OrientedBoundingBox3::new(
                center_point,
                length_direction,
                width_direction,
                length,
                width,
                height,
            )
            .map_err(BRepError::from)?,
        })
    }

    /// The centre point.
    #[must_use]
    pub fn center_point(&self) -> Point3 {
        self.inner.center_point()
    }

    /// Sets the centre point. The setter always succeeds (Fusion returns true).
    pub fn set_center_point(&mut self, value: Point3) -> bool {
        self.inner.set_center_point(value);
        true
    }

    /// Sets the orientation: the same right-angle requirement as [`Self::create`].
    ///
    /// # Errors
    /// As [`Self::create`], for the two direction arguments.
    pub fn set_orientation(
        &mut self,
        length_direction: Vector3,
        width_direction: Vector3,
    ) -> Result<(), BRepError> {
        self.inner
            .set_orientation(length_direction, width_direction)
            .map_err(BRepError::from)?;
        Ok(())
    }

    /// The length direction (normalised, read-only).
    #[must_use]
    pub fn length_direction(&self) -> Vector3 {
        self.inner.length_direction()
    }

    /// The width direction (normalised, read-only).
    #[must_use]
    pub fn width_direction(&self) -> Vector3 {
        self.inner.width_direction()
    }

    /// The height direction (normalised, read-only): `length × width`.
    #[must_use]
    pub fn height_direction(&self) -> Vector3 {
        self.inner.height_direction()
    }

    /// The size along the length direction (cm).
    #[must_use]
    pub fn length(&self) -> f64 {
        self.inner.length()
    }

    /// The size along the width direction (cm).
    #[must_use]
    pub fn width(&self) -> f64 {
        self.inner.width()
    }

    /// The size along the height direction (cm).
    #[must_use]
    pub fn height(&self) -> f64 {
        self.inner.height()
    }

    /// Sets the length. Admits zero, rejects −1 (code 3).
    pub fn set_length(&mut self, value: f64) -> Result<(), BRepError> {
        self.inner.set_length(value).map_err(BRepError::from)?;
        Ok(())
    }

    /// Sets the width. Admits zero, rejects −1 (code 3).
    pub fn set_width(&mut self, value: f64) -> Result<(), BRepError> {
        self.inner.set_width(value).map_err(BRepError::from)?;
        Ok(())
    }

    /// Sets the height. Admits zero, rejects −1 (code 3).
    pub fn set_height(&mut self, value: f64) -> Result<(), BRepError> {
        self.inner.set_height(value).map_err(BRepError::from)?;
        Ok(())
    }

    /// Containment test: the absolute signed distance to the three centre planes against
    /// half the respective dimensions; all three tests inclusive with no added tolerance.
    #[must_use]
    pub fn contains(&self, point: Point3) -> bool {
        self.inner.contains(point)
    }

    /// A copy of this box.
    #[must_use]
    pub fn copy(&self) -> OrientedBoundingBox3D {
        *self
    }

    /// The underlying storage (read-only).
    #[must_use]
    pub fn storage(&self) -> &OrientedBoundingBox3 {
        &self.inner
    }
}

impl From<MathError> for BRepError {
    fn from(e: MathError) -> Self {
        match e {
            // cw-math names the failing argument after its own parameter (snake_case) and its
            // Display form quotes it; the reference message template is unquoted and spells the
            // two OBB direction labels camel-case (registry mapping).
            MathError::InvalidArgument(name) => Self::with_code(
                format!("invalid argument {}", reference_argument_name(name)),
                ErrorCode::BadApiCallError,
            ),
            other => Self::with_code(other.to_string(), ErrorCode::BadApiCallError),
        }
    }
}

/// Translate a cw-math argument name to the reference-facing spelling: the OBB direction
/// labels are camel-case in the reference message (`lengthDirection` / `widthDirection`);
/// every other name passes through unchanged.
fn reference_argument_name(name: &str) -> &str {
    match name {
        "length_direction" => "lengthDirection",
        "width_direction" => "widthDirection",
        _ => name,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn box3d_normalises_corners() {
        let b = BoundingBox3D::create(Point3::new(1.0, 1.0, 1.0), Point3::ORIGIN);
        assert_eq!(b.min_point(), Point3::ORIGIN);
        assert_eq!(b.max_point(), Point3::new(1.0, 1.0, 1.0));
        let mixed = BoundingBox3D::create(Point3::new(1.0, 0.0, 3.0), Point3::new(0.0, 2.0, 0.0));
        assert_eq!(mixed.max_point(), Point3::new(1.0, 2.0, 3.0));
    }

    #[test]
    fn box3d_contains_epsilon_rule() {
        let b = BoundingBox3D::create(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0));
        // A boundary point counts as inside.
        assert!(b.contains(Point3::new(0.0, 0.0, 0.0)));
        assert!(b.contains(Point3::new(1.0, 1.0, 1.0)));
        // Just inside the ε band.
        assert!(b.contains(Point3::new(1.0 + 0.5e-10, 0.5, 0.5)));
        // Exactly ε outside fails.
        assert!(!b.contains(Point3::new(1.0 + 1e-10, 0.5, 0.5)));
        assert!(!b.contains(Point3::new(-1e-10, 0.5, 0.5)));
    }

    #[test]
    fn box3d_touching_boxes_intersect() {
        let a = BoundingBox3D::create(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0));
        let touching =
            BoundingBox3D::create(Point3::new(1.0, 0.0, 0.0), Point3::new(2.0, 1.0, 1.0));
        assert!(a.intersects(&touching));
        let apart = BoundingBox3D::create(Point3::new(2.0, 0.0, 0.0), Point3::new(3.0, 1.0, 1.0));
        assert!(!a.intersects(&apart));
    }

    #[test]
    fn box3d_combine_and_expand() {
        let mut a = BoundingBox3D::create(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0));
        let other = BoundingBox3D::create(Point3::new(5.0, 5.0, 5.0), Point3::new(6.0, 6.0, 6.0));
        assert!(a.combine(&other));
        assert_eq!(a.max_point(), Point3::new(6.0, 6.0, 6.0));
        assert_eq!(other.min_point(), Point3::new(5.0, 5.0, 5.0)); // argument unchanged
        assert!(a.expand(Point3::new(-1.0, 0.0, 0.0)));
        assert_eq!(a.min_point(), Point3::new(-1.0, 0.0, 0.0));
    }

    #[test]
    fn obb_size_validation() {
        let x = Vector3::X;
        let y = Vector3::Y;
        let ok = OrientedBoundingBox3D::create(Point3::ORIGIN, x, y, 0.0, 2.0, 3.0);
        assert!(ok.is_ok(), "zero size admits");
        let bad = OrientedBoundingBox3D::create(Point3::ORIGIN, x, y, -1.0, 2.0, 3.0);
        let e = bad.unwrap_err();
        assert_eq!(e.code(), ErrorCode::BadApiCallError);
        assert_eq!(e.message(), "invalid argument length");
    }

    #[test]
    fn obb_right_angle_tolerance() {
        let x = Vector3::X;
        // δ = 1e-12 succeeds unchanged.
        let ok = OrientedBoundingBox3D::create(
            Point3::ORIGIN,
            x,
            Vector3::new(1e-12, 1.0, 0.0),
            1.0,
            1.0,
            1.0,
        );
        assert!(ok.is_ok());
        // 1.1e-12 fails on widthDirection with code 3.
        let bad = OrientedBoundingBox3D::create(
            Point3::ORIGIN,
            x,
            Vector3::new(1.1e-12, 1.0, 0.0),
            1.0,
            1.0,
            1.0,
        );
        let e = bad.unwrap_err();
        assert_eq!(e.code(), ErrorCode::BadApiCallError);
        assert_eq!(e.message(), "invalid argument widthDirection");
    }

    #[test]
    fn obb_contains_inclusive() {
        let b = OrientedBoundingBox3D::create(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::X,
            Vector3::Y,
            2.0,
            4.0,
            6.0,
        )
        .unwrap();
        assert!(b.contains(Point3::new(2.0, 2.0, 3.0))); // exactly on the +length face
        assert!(b.contains(Point3::new(0.0, 2.0, 3.0))); // exactly on the −length face
        assert!(!b.contains(Point3::new(2.0 + 1e-12, 2.0, 3.0))); // no added tolerance
        assert_eq!(b.length_direction(), Vector3::X);
        assert_eq!(b.height_direction(), Vector3::Z);
    }

    #[test]
    fn obb_setters() {
        let mut b =
            OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 1.0, 1.0, 1.0)
                .unwrap();
        assert!(b.set_center_point(Point3::new(4.0, 5.0, 6.0)));
        assert_eq!(b.center_point(), Point3::new(4.0, 5.0, 6.0));
        assert!(b.set_length(0.0).is_ok());
        assert!(b.set_width(-1.0).is_err());
        assert!(b.set_height(2.5).is_ok());
        assert!(b.set_orientation(Vector3::Y, Vector3::Z).is_ok());
        assert!(b.set_orientation(Vector3::X, Vector3::X).is_err());
    }
}
