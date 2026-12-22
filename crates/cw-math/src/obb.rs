//! Oriented bounding box.

use crate::bbox::BoundingBox3;
use crate::error::MathError;
use crate::point::Point3;
use crate::tolerance::Tolerance;
use crate::vector::Vector3;

/// Right-angle requirement between the length and width directions: both are normalised (each
/// only when longer than `1e-12`) and `|l̂ · ŵ| <= 1e-12`.
#[inline]
#[must_use]
pub fn obb_directions_perpendicular(length_direction: Vector3, width_direction: Vector3) -> bool {
    length_direction.is_perpendicular_to_with(width_direction, Tolerance::GLOBAL)
}

/// The unit normal [`OrientedBoundingBox3::contains`] measures along for the box direction
/// `n`: `u` is the [arbitrary perpendicular](Vector3::arbitrary_perpendicular) of `n`,
/// normalised twice; `v = n × u` and `m = u × v`, each normalised. Every normalisation scales
/// only a vector longer than `1e-12`.
#[inline]
#[must_use]
pub fn obb_plane_normal(n: Vector3) -> Vector3 {
    let u = n.arbitrary_perpendicular().normalized().normalized();
    let v = n.cross(u).normalized();
    u.cross(v).normalized()
}

/// A box with arbitrary orientation: a centre, a unit length direction, a unit width
/// direction and three sizes in cm. The height direction is `length × width`.
///
/// The two directions are normalised independently: a width direction that passed the
/// right-angle test while being off a right angle by up to the tolerance is stored as given
/// (normalised), not squared up to the length direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrientedBoundingBox3 {
    center: Point3,
    length_direction: Vector3,
    width_direction: Vector3,
    length: f64,
    width: f64,
    height: f64,
}

impl OrientedBoundingBox3 {
    /// Creates an oriented box. The magnitudes of the two directions are ignored (they are
    /// normalised).
    ///
    /// # Errors
    /// Checked in this order:
    /// - `InvalidArgument("length_direction")` for a zero-length length direction (squared
    ///   length at most `1e-24`);
    /// - `InvalidArgument("width_direction")` for a zero-length width direction or one not
    ///   perpendicular to the length direction ([`obb_directions_perpendicular`]);
    /// - `InvalidArgument("length")` when `length < 0` (a NaN length is accepted);
    /// - `InvalidArgument("width")` / `InvalidArgument("height")` unless `0 <= value` (NaN is
    ///   refused).
    ///
    /// Zero sizes and `+∞` are accepted for all three sizes.
    // The width and height tests are negated so that NaN is refused.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub fn new(
        center: Point3,
        length_direction: Vector3,
        width_direction: Vector3,
        length: f64,
        width: f64,
        height: f64,
    ) -> Result<Self, MathError> {
        let (l, w) = Self::orientation(length_direction, width_direction)?;
        if length < 0.0 {
            return Err(MathError::InvalidArgument("length"));
        }
        if !(0.0 <= width) {
            return Err(MathError::InvalidArgument("width"));
        }
        if !(0.0 <= height) {
            return Err(MathError::InvalidArgument("height"));
        }
        Ok(Self {
            center,
            length_direction: l,
            width_direction: w,
            length,
            width,
            height,
        })
    }

    fn orientation(
        length_direction: Vector3,
        width_direction: Vector3,
    ) -> Result<(Vector3, Vector3), MathError> {
        if length_direction.is_zero_length() {
            return Err(MathError::InvalidArgument("length_direction"));
        }
        if width_direction.is_zero_length()
            || !obb_directions_perpendicular(length_direction, width_direction)
        {
            return Err(MathError::InvalidArgument("width_direction"));
        }
        Ok((length_direction.normalized(), width_direction.normalized()))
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
        let (l, w) = Self::orientation(length_direction, width_direction)?;
        self.length_direction = l;
        self.width_direction = w;
        Ok(())
    }

    /// Unit length direction.
    #[inline]
    #[must_use]
    pub fn length_direction(&self) -> Vector3 {
        self.length_direction
    }

    /// Unit width direction, as given (normalised).
    #[inline]
    #[must_use]
    pub fn width_direction(&self) -> Vector3 {
        self.width_direction
    }

    /// Height direction: `length_direction × width_direction`, computed on demand and not
    /// normalised again.
    #[inline]
    #[must_use]
    pub fn height_direction(&self) -> Vector3 {
        self.length_direction.cross(self.width_direction)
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
    /// `InvalidArgument("value")` unless `0 <= value` (negative and NaN are refused; zero
    /// and `+∞` are accepted).
    pub fn set_length(&mut self, value: f64) -> Result<(), MathError> {
        self.length = Self::checked_size(value)?;
        Ok(())
    }

    /// Sets the width.
    ///
    /// # Errors
    /// As [`set_length`](Self::set_length).
    pub fn set_width(&mut self, value: f64) -> Result<(), MathError> {
        self.width = Self::checked_size(value)?;
        Ok(())
    }

    /// Sets the height.
    ///
    /// # Errors
    /// As [`set_length`](Self::set_length).
    pub fn set_height(&mut self, value: f64) -> Result<(), MathError> {
        self.height = Self::checked_size(value)?;
        Ok(())
    }

    #[inline]
    fn checked_size(value: f64) -> Result<f64, MathError> {
        if 0.0 <= value {
            Ok(value)
        } else {
            Err(MathError::InvalidArgument("value"))
        }
    }

    /// Containment test. For each of the length direction, the width direction and
    /// `length × width`, the plane through the centre is given the unit normal
    /// [`obb_plane_normal`], and the signed distance of `p` is `d = −((c − p) · m)`. The point
    /// is inside when `|d| <= size / 2` for the length, width and height in that order
    /// (inclusive, no further tolerance). A NaN gives false; an infinite size admits every
    /// finite coordinate in that direction.
    #[inline]
    #[must_use]
    pub fn contains(&self, p: Point3) -> bool {
        let c = self.center - p;
        let within = |n: Vector3, size: f64| -> bool {
            let d = -c.dot(obb_plane_normal(n));
            d.abs() <= size * 0.5
        };
        within(self.length_direction, self.length)
            && within(self.width_direction, self.width)
            && within(self.height_direction(), self.height)
    }

    /// The eight corners. Bit 0 of the index selects +length, bit 1 +width, bit 2 +height.
    #[must_use]
    pub fn corners(&self) -> [Point3; 8] {
        let hl = self.length_direction * (0.5 * self.length);
        let hw = self.width_direction * (0.5 * self.width);
        let hh = self.height_direction() * (0.5 * self.height);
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
        let hd = self.height_direction();
        let e = |axis: fn(Vector3) -> f64| {
            0.5 * (self.length * axis(self.length_direction).abs()
                + self.width * axis(self.width_direction).abs()
                + self.height * axis(hd).abs())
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
        let make = |l: Vector3, w: Vector3, a: f64, b: f64, h: f64| {
            OrientedBoundingBox3::new(c, l, w, a, b, h)
        };
        assert_eq!(
            make(Vector3::ZERO, Vector3::ZERO, 1.0, 1.0, 1.0),
            Err(MathError::InvalidArgument("length_direction"))
        );
        assert_eq!(
            make(Vector3::X, Vector3::ZERO, 1.0, 1.0, 1.0),
            Err(MathError::InvalidArgument("width_direction"))
        );
        assert_eq!(
            make(Vector3::X, Vector3::new(1e-11, 1.0, 0.0), 1.0, 1.0, 1.0),
            Err(MathError::InvalidArgument("width_direction"))
        );
        assert_eq!(
            make(Vector3::X, Vector3::Y, -1.0, f64::NAN, 1.0),
            Err(MathError::InvalidArgument("length"))
        );
        assert!(make(Vector3::X, Vector3::Y, f64::NAN, 1.0, 1.0).is_ok());
        assert_eq!(
            make(Vector3::X, Vector3::Y, 1.0, f64::NAN, 1.0),
            Err(MathError::InvalidArgument("width"))
        );
        assert_eq!(
            make(Vector3::X, Vector3::Y, 1.0, 1.0, f64::NAN),
            Err(MathError::InvalidArgument("height"))
        );
        for inf in [
            (f64::INFINITY, 1.0, 1.0),
            (1.0, f64::INFINITY, 1.0),
            (1.0, 1.0, f64::INFINITY),
        ] {
            assert!(make(Vector3::X, Vector3::Y, inf.0, inf.1, inf.2).is_ok());
        }
        let mut b = unit_box();
        assert_eq!(b.set_width(-2.0), Err(MathError::InvalidArgument("value")));
        assert_eq!(
            b.set_length(f64::NAN),
            Err(MathError::InvalidArgument("value"))
        );
        assert_eq!(b.width(), 4.0);
        assert_eq!(b.set_height(f64::INFINITY), Ok(()));
        assert!(b.set_orientation(Vector3::X, Vector3::X).is_err());
        assert_eq!(b.length_direction(), Vector3::X);
        assert_eq!(b.set_orientation(Vector3::Y, Vector3::X), Ok(()));
        assert_eq!(b.height_direction(), -Vector3::Z);
    }

    #[test]
    fn contains_rules() {
        let b = unit_box();
        assert!(b.contains(Point3::new(2.0, 3.0, 4.0)));
        assert!(!b.contains(Point3::new(2.0 + 1e-12, 3.0, 4.0)));
        for c in b.corners() {
            assert!(b.contains(c));
        }
        // A near-perpendicular width direction is stored as given (normalised), and the
        // containment test uses it.
        let skew = OrientedBoundingBox3::new(
            Point3::ORIGIN,
            Vector3::X,
            Vector3::new(1e-13, 1.0, 0.0),
            1.0,
            1.0,
            1.0,
        )
        .unwrap();
        assert_eq!(
            skew.width_direction(),
            Vector3::new(1e-13, 1.0, 0.0).normalized()
        );
        assert!(!skew.contains(Point3::new(0.4, 0.5, 0.2)));
        let flat = OrientedBoundingBox3::new(
            Point3::ORIGIN,
            Vector3::X,
            Vector3::Y,
            f64::INFINITY,
            1.0,
            1.0,
        )
        .unwrap();
        assert!(flat.contains(Point3::new(1e300, 0.0, 0.0)));
        assert!(!flat.contains(Point3::new(f64::NAN, 0.0, 0.0)));
        let two = OrientedBoundingBox3::new(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 2.0, 2.0)
            .unwrap();
        assert!(two.contains(Point3::new(1.0, 0.0, 0.0)));
        assert!(!two.contains(Point3::new(1.0 + 1e-12, 0.0, 0.0)));
        assert!(
            OrientedBoundingBox3::new(Point3::ORIGIN, Vector3::X, Vector3::Y, 0.0, 1.0, 1.0)
                .is_ok()
        );
        let aabb = b.axis_aligned();
        assert_eq!(
            aabb,
            BoundingBox3::new(Point3::new(0.0, -1.0, -2.0), Point3::new(2.0, 3.0, 4.0))
        );
    }
}
