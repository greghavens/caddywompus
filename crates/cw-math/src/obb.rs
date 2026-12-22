//! Oriented bounding box.

use crate::bbox::BoundingBox3;
use crate::error::MathError;
use crate::point::Point3;
use crate::tolerance::Tolerance;
use crate::vector::Vector3;

/// Validation of an oriented box size (length, width or height).
///
/// Confirmed against Fusion (UNCERTAIN.md item 17): the reference constructor rejects negative
/// sizes and allows zero, but accepts positive infinite dimensions; cw-math
/// is stricter and rejects every non-finite size. This function is the single place that decides
/// the rule: the value must be finite and not negative (zero is allowed, so a flat box is
/// representable).
#[inline]
#[must_use]
pub fn is_valid_obb_size(value: f64) -> bool {
    value.is_finite() && value >= 0.0
}

/// Right-angle requirement between the length and width directions.
///
/// Confirmed against Fusion (UNCERTAIN.md item 17): the reference constructor accepted the
/// tested perpendicular pair and the tested near-perpendicular width direction, rejected
/// the tested width direction further off a right angle than the accepted near-perpendicular
/// one, and callers read back normalised direction values (details in the review registry).
/// Local formula: cw-math decides the check as a
/// dot-product test (`|dot| <= 1e-12`). Storage difference: cw-math additionally squares
/// the accepted width up to the length direction (a local width adjustment), which can
/// affect containment as well as direction read-back. This function is the single place
/// that decides the rule.
#[inline]
#[must_use]
pub fn obb_directions_perpendicular(length_direction: Vector3, width_direction: Vector3) -> bool {
    length_direction.is_perpendicular_to_with(width_direction, Tolerance::GLOBAL)
}

/// A box with arbitrary orientation: a centre, two perpendicular unit directions (length and
/// width) and three sizes in cm. The height direction is `length × width`.
///
/// Directions that pass the right-angle test but are not exactly perpendicular are stored with
/// the width direction made exactly perpendicular to the length direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrientedBoundingBox3 {
    center: Point3,
    length_direction: Vector3,
    width_direction: Vector3,
    height_direction: Vector3,
    length: f64,
    width: f64,
    height: f64,
}

impl OrientedBoundingBox3 {
    /// Creates an oriented box. The magnitudes of the two directions are ignored (they are
    /// normalised).
    ///
    /// # Errors
    /// - `InvalidArgument("length_direction")` for a zero-length length direction;
    /// - `InvalidArgument("width_direction")` for a zero-length width direction or one not
    ///   perpendicular to the length direction ([`obb_directions_perpendicular`]);
    /// - `InvalidArgument("length" | "width" | "height")` for a size rejected by
    ///   [`is_valid_obb_size`].
    ///
    /// The payloads are this crate's parameter names; the reference message spells the two
    /// direction labels camel-case (mapping in the review registry), which the API layer
    /// applies when translating.
    pub fn new(
        center: Point3,
        length_direction: Vector3,
        width_direction: Vector3,
        length: f64,
        width: f64,
        height: f64,
    ) -> Result<Self, MathError> {
        let (l, w, h) = Self::orientation(length_direction, width_direction)?;
        for (value, name) in [(length, "length"), (width, "width"), (height, "height")] {
            if !is_valid_obb_size(value) {
                return Err(MathError::InvalidArgument(name));
            }
        }
        Ok(Self {
            center,
            length_direction: l,
            width_direction: w,
            height_direction: h,
            length,
            width,
            height,
        })
    }

    fn orientation(
        length_direction: Vector3,
        width_direction: Vector3,
    ) -> Result<(Vector3, Vector3, Vector3), MathError> {
        let l = length_direction
            .try_normalized()
            .ok_or(MathError::InvalidArgument("length_direction"))?;
        let w = width_direction
            .try_normalized()
            .ok_or(MathError::InvalidArgument("width_direction"))?;
        if !obb_directions_perpendicular(l, w) {
            return Err(MathError::InvalidArgument("width_direction"));
        }
        // Accepted directions may still be off a right angle by up to the tolerance; remove
        // that residue so the three axes are orthonormal and the box contains its own
        // corners. Exactly perpendicular input is kept bit for bit.
        let lw = l.dot(w);
        let w = if lw == 0.0 {
            w
        } else {
            (w - l * lw).normalized()
        };
        let h = l.cross(w).normalized();
        Ok((l, w, h))
    }

    /// Centre point.
    #[inline]
    #[must_use]
    pub fn center_point(&self) -> Point3 {
        self.center
    }

    /// Replaces the centre point.
    #[inline]
    pub fn set_center_point(&mut self, value: Point3) {
        self.center = value;
    }

    /// Replaces both directions; unchanged on error.
    ///
    /// # Errors
    /// As for the directions in [`OrientedBoundingBox3::new`].
    pub fn set_orientation(
        &mut self,
        length_direction: Vector3,
        width_direction: Vector3,
    ) -> Result<(), MathError> {
        let (l, w, h) = Self::orientation(length_direction, width_direction)?;
        self.length_direction = l;
        self.width_direction = w;
        self.height_direction = h;
        Ok(())
    }

    /// Unit length direction.
    #[inline]
    #[must_use]
    pub fn length_direction(&self) -> Vector3 {
        self.length_direction
    }

    /// Unit width direction.
    #[inline]
    #[must_use]
    pub fn width_direction(&self) -> Vector3 {
        self.width_direction
    }

    /// Unit height direction (`length × width`).
    #[inline]
    #[must_use]
    pub fn height_direction(&self) -> Vector3 {
        self.height_direction
    }

    /// Size along the length direction (cm).
    #[inline]
    #[must_use]
    pub fn length(&self) -> f64 {
        self.length
    }

    /// Size along the width direction (cm).
    #[inline]
    #[must_use]
    pub fn width(&self) -> f64 {
        self.width
    }

    /// Size along the height direction (cm).
    #[inline]
    #[must_use]
    pub fn height(&self) -> f64 {
        self.height
    }

    /// Sets the length.
    ///
    /// # Errors
    /// `InvalidArgument("value")` when rejected by [`is_valid_obb_size`].
    pub fn set_length(&mut self, value: f64) -> Result<(), MathError> {
        self.length = Self::checked_size(value)?;
        Ok(())
    }

    /// Sets the width.
    ///
    /// # Errors
    /// `InvalidArgument("value")` when rejected by [`is_valid_obb_size`].
    pub fn set_width(&mut self, value: f64) -> Result<(), MathError> {
        self.width = Self::checked_size(value)?;
        Ok(())
    }

    /// Sets the height.
    ///
    /// # Errors
    /// `InvalidArgument("value")` when rejected by [`is_valid_obb_size`].
    pub fn set_height(&mut self, value: f64) -> Result<(), MathError> {
        self.height = Self::checked_size(value)?;
        Ok(())
    }

    #[inline]
    fn checked_size(value: f64) -> Result<f64, MathError> {
        if is_valid_obb_size(value) {
            Ok(value)
        } else {
            Err(MathError::InvalidArgument("value"))
        }
    }

    /// Containment test: cw-math's rule is that the absolute value of the offset from the
    /// centre, projected on each direction, is at most half the matching size (inclusive,
    /// no tolerance).
    ///
    /// Confirmed against Fusion (UNCERTAIN.md item 17): the recorded reference outcomes are
    /// that the tested point exactly on a face was contained and the tested point just
    /// beyond the bound was not (details in the review registry).
    #[inline]
    #[must_use]
    pub fn contains(&self, p: Point3) -> bool {
        let d = p - self.center;
        d.dot(self.length_direction).abs() <= 0.5 * self.length
            && d.dot(self.width_direction).abs() <= 0.5 * self.width
            && d.dot(self.height_direction).abs() <= 0.5 * self.height
    }

    /// The eight corners. Bit 0 of the index selects +length, bit 1 +width, bit 2 +height.
    #[must_use]
    pub fn corners(&self) -> [Point3; 8] {
        let hl = self.length_direction * (0.5 * self.length);
        let hw = self.width_direction * (0.5 * self.width);
        let hh = self.height_direction * (0.5 * self.height);
        let mut out = [self.center; 8];
        for (i, c) in out.iter_mut().enumerate() {
            let sl = if i & 1 != 0 { 1.0 } else { -1.0 };
            let sw = if i & 2 != 0 { 1.0 } else { -1.0 };
            let sh = if i & 4 != 0 { 1.0 } else { -1.0 };
            *c = self.center + hl * sl + hw * sw + hh * sh;
        }
        out
    }

    /// Axis-aligned box enclosing this box.
    #[must_use]
    pub fn axis_aligned(&self) -> BoundingBox3 {
        let e = |axis: fn(Vector3) -> f64| {
            0.5 * (self.length * axis(self.length_direction).abs()
                + self.width * axis(self.width_direction).abs()
                + self.height * axis(self.height_direction).abs())
        };
        let ext = Vector3::new(e(|v| v.x), e(|v| v.y), e(|v| v.z));
        BoundingBox3 {
            min: self.center - ext,
            max: self.center + ext,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit_box() -> OrientedBoundingBox3 {
        OrientedBoundingBox3::new(
            Point3::new(1.0, 1.0, 1.0),
            Vector3::X * 5.0,
            Vector3::Y * 0.1,
            2.0,
            4.0,
            6.0,
        )
        .unwrap()
    }

    #[test]
    fn directions_are_normalised() {
        let b = unit_box();
        assert_eq!(b.length_direction(), Vector3::X);
        assert_eq!(b.width_direction(), Vector3::Y);
        assert_eq!(b.height_direction(), Vector3::Z);
        assert_eq!((b.length(), b.width(), b.height()), (2.0, 4.0, 6.0));
    }

    #[test]
    fn validation() {
        let c = Point3::ORIGIN;
        assert_eq!(
            OrientedBoundingBox3::new(c, Vector3::ZERO, Vector3::Y, 1.0, 1.0, 1.0),
            Err(MathError::InvalidArgument("length_direction"))
        );
        assert_eq!(
            OrientedBoundingBox3::new(c, Vector3::X, Vector3::ZERO, 1.0, 1.0, 1.0),
            Err(MathError::InvalidArgument("width_direction"))
        );
        assert_eq!(
            OrientedBoundingBox3::new(c, Vector3::X, Vector3::new(1e-6, 1.0, 0.0), 1.0, 1.0, 1.0),
            Err(MathError::InvalidArgument("width_direction"))
        );
        assert_eq!(
            OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, -1.0, 1.0, 1.0),
            Err(MathError::InvalidArgument("length"))
        );
        assert_eq!(
            OrientedBoundingBox3::new(c, Vector3::X, Vector3::Y, 1.0, 1.0, f64::NAN),
            Err(MathError::InvalidArgument("height"))
        );
        let mut b = unit_box();
        assert_eq!(b.set_width(-2.0), Err(MathError::InvalidArgument("value")));
        assert_eq!(b.width(), 4.0);
        assert!(b.set_orientation(Vector3::X, Vector3::X).is_err());
        assert_eq!(b.length_direction(), Vector3::X);
        assert_eq!(b.set_orientation(Vector3::Y, Vector3::X), Ok(()));
        assert_eq!(b.height_direction(), -Vector3::Z);
    }

    #[test]
    fn contains_boundary_inclusive() {
        let b = unit_box();
        assert!(b.contains(Point3::new(2.0, 3.0, 4.0)));
        assert!(!b.contains(Point3::new(2.0 + 1e-12, 3.0, 4.0)));
        for c in b.corners() {
            assert!(b.contains(c));
        }
        // Nearly perpendicular directions are accepted and squared up, so every corner is
        // still inside.
        let skew = OrientedBoundingBox3::new(
            Point3::ORIGIN,
            Vector3::X,
            Vector3::new(5e-13, 1.0, 0.0),
            2.0,
            2.0,
            2.0,
        )
        .unwrap();
        assert_eq!(skew.length_direction().dot(skew.width_direction()), 0.0);
        for c in skew.corners() {
            assert!(skew.contains(c));
        }
        let aabb = b.axis_aligned();
        assert_eq!(
            aabb,
            BoundingBox3::new(Point3::new(0.0, -1.0, -2.0), Point3::new(2.0, 3.0, 4.0))
        );
    }
}
