//! Axis-aligned bounding boxes.
//!
//! Rules (matching Fusion where confirmed; the disjointness algorithm below is cw-math's own
//! local rule — no reference intersects outcome is recorded — and the exact zero-tolerance
//! containment predicate is cw-math's rule):
//!
//! - [`contains`](BoundingBox3::contains) is cw-math's exact rule: it tests `min <= p <= max`
//!   on every axis with no tolerance; boundary points are inside. The recorded reference 3D
//!   containment is boundary-inclusive and admits points slightly beyond the exact bounds
//!   (UNCERTAIN.md item 16); cw-math's exact rule corresponds to tolerance 0, and cw-math's
//!   2D containment is a local rule of the same shape.
//! - [`intersects`](BoundingBox3::intersects) is cw-math's local rule: the negation of
//!   "disjoint", where two boxes are disjoint when, on some axis, one box's minimum is
//!   strictly greater than the other's maximum. Boxes that only touch intersect.
//! - [`expand`](BoundingBox3::expand) and [`combine`](BoundingBox3::combine) grow the box to
//!   include a point or another box.
//! - Constructing from two corners orders them per axis (see [`order_corners_3d`]).
//!
//! [`BoundingBox3::EMPTY`] (min `+∞`, max `−∞`) is an accumulator start value: it contains
//! nothing, intersects nothing, and expanding or combining it yields the other operand.

use crate::point::{Point2, Point3};
use crate::vector::{Vector2, Vector3};

/// Orders two 2D corners per axis into `(min, max)`.
///
/// cw-math's contract for 2D boxes (UNCERTAIN.md item 15): the constructor orders the
/// corners per axis so `min <= max`; this function is the single place that decides it.
/// The recorded reference confirmation covers the 3D constructor; this 2D rule is the
/// same per-axis ordering, kept locally.
#[inline]
#[must_use]
pub fn order_corners_2d(a: Point2, b: Point2) -> (Point2, Point2) {
    (
        Point2::new(a.x.min(b.x), a.y.min(b.y)),
        Point2::new(a.x.max(b.x), a.y.max(b.y)),
    )
}

/// Orders two 3D corners per axis into `(min, max)`; confirmed against Fusion (UNCERTAIN.md
/// item 15); [`order_corners_2d`] applies the same per-axis rule as cw-math's local contract.
#[inline]
#[must_use]
pub fn order_corners_3d(a: Point3, b: Point3) -> (Point3, Point3) {
    (
        Point3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z)),
        Point3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z)),
    )
}

/// A 2D axis-aligned bounding box. Also used for surface parameter ranges (X = U, Y = V).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundingBox2 {
    /// Minimum corner.
    pub min: Point2,
    /// Maximum corner.
    pub max: Point2,
}

/// A 3D axis-aligned bounding box.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundingBox3 {
    /// Minimum corner.
    pub min: Point3,
    /// Maximum corner.
    pub max: Point3,
}

impl BoundingBox2 {
    /// The empty box (contains nothing; identity for `expand`/`combine`).
    pub const EMPTY: BoundingBox2 = BoundingBox2 {
        min: Point2::new(f64::INFINITY, f64::INFINITY),
        max: Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
    };

    /// Box from two corners, ordered per axis by [`order_corners_2d`].
    #[inline]
    #[must_use]
    pub fn new(min_point: Point2, max_point: Point2) -> Self {
        let (min, max) = order_corners_2d(min_point, max_point);
        Self { min, max }
    }

    /// Smallest box containing all `points`; `None` for an empty slice.
    #[must_use]
    pub fn from_points(points: &[Point2]) -> Option<Self> {
        if points.is_empty() {
            return None;
        }
        let mut b = Self::EMPTY;
        for &p in points {
            b.expand(p);
        }
        Some(b)
    }

    /// Replaces the minimum corner (the corners are re-ordered per axis).
    #[inline]
    pub fn set_min_point(&mut self, value: Point2) {
        *self = Self::new(value, self.max);
    }

    /// Replaces the maximum corner (the corners are re-ordered per axis).
    #[inline]
    pub fn set_max_point(&mut self, value: Point2) {
        *self = Self::new(self.min, value);
    }

    /// True when the box contains no point (`min > max` on some axis).
    #[inline]
    #[must_use]
    pub fn is_empty(&self) -> bool {
        !(self.min.x <= self.max.x && self.min.y <= self.max.y)
    }

    /// Inclusive, exact containment test.
    #[inline]
    #[must_use]
    pub fn contains(&self, p: Point2) -> bool {
        self.min.x <= p.x && p.x <= self.max.x && self.min.y <= p.y && p.y <= self.max.y
    }

    /// Grows the box to include `p`.
    #[inline]
    pub fn expand(&mut self, p: Point2) {
        self.min.x = self.min.x.min(p.x);
        self.min.y = self.min.y.min(p.y);
        self.max.x = self.max.x.max(p.x);
        self.max.y = self.max.y.max(p.y);
    }

    /// True unless the boxes are disjoint; touching boxes intersect.
    #[inline]
    #[must_use]
    pub fn intersects(&self, o: &BoundingBox2) -> bool {
        !(self.min.x > o.max.x
            || o.min.x > self.max.x
            || self.min.y > o.max.y
            || o.min.y > self.max.y)
    }

    /// Grows this box to the union of both boxes.
    ///
    /// Works component-wise on the corners, so combining with [`BoundingBox2::EMPTY`] (in
    /// either order) leaves the other box unchanged.
    #[inline]
    pub fn combine(&mut self, o: &BoundingBox2) {
        self.min.x = self.min.x.min(o.min.x);
        self.min.y = self.min.y.min(o.min.y);
        self.max.x = self.max.x.max(o.max.x);
        self.max.y = self.max.y.max(o.max.y);
    }

    /// Centre point.
    #[inline]
    #[must_use]
    pub fn center(&self) -> Point2 {
        self.min.midpoint(self.max)
    }

    /// `max − min`.
    #[inline]
    #[must_use]
    pub fn size(&self) -> Vector2 {
        self.max - self.min
    }
}

impl BoundingBox3 {
    /// The empty box (contains nothing; identity for `expand`/`combine`).
    pub const EMPTY: BoundingBox3 = BoundingBox3 {
        min: Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
        max: Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
    };

    /// Box from two corners, ordered per axis by [`order_corners_3d`].
    #[inline]
    #[must_use]
    pub fn new(min_point: Point3, max_point: Point3) -> Self {
        let (min, max) = order_corners_3d(min_point, max_point);
        Self { min, max }
    }

    /// Smallest box containing all `points`; `None` for an empty slice.
    #[must_use]
    pub fn from_points(points: &[Point3]) -> Option<Self> {
        if points.is_empty() {
            return None;
        }
        let mut b = Self::EMPTY;
        for &p in points {
            b.expand(p);
        }
        Some(b)
    }

    /// Replaces the minimum corner (the corners are re-ordered per axis).
    #[inline]
    pub fn set_min_point(&mut self, value: Point3) {
        *self = Self::new(value, self.max);
    }

    /// Replaces the maximum corner (the corners are re-ordered per axis).
    #[inline]
    pub fn set_max_point(&mut self, value: Point3) {
        *self = Self::new(self.min, value);
    }

    /// True when the box contains no point (`min > max` on some axis).
    #[inline]
    #[must_use]
    pub fn is_empty(&self) -> bool {
        !(self.min.x <= self.max.x && self.min.y <= self.max.y && self.min.z <= self.max.z)
    }

    /// Inclusive, exact containment test.
    ///
    /// Confirmed-divergent (UNCERTAIN.md item 16): the recorded reference 3D test is
    /// boundary-inclusive and admits points slightly beyond the exact bounds (details in the
    /// review registry); cw-math's exact rule corresponds to tolerance 0.
    #[inline]
    #[must_use]
    pub fn contains(&self, p: Point3) -> bool {
        self.min.x <= p.x
            && p.x <= self.max.x
            && self.min.y <= p.y
            && p.y <= self.max.y
            && self.min.z <= p.z
            && p.z <= self.max.z
    }

    /// Grows the box to include `p`.
    #[inline]
    pub fn expand(&mut self, p: Point3) {
        self.min.x = self.min.x.min(p.x);
        self.min.y = self.min.y.min(p.y);
        self.min.z = self.min.z.min(p.z);
        self.max.x = self.max.x.max(p.x);
        self.max.y = self.max.y.max(p.y);
        self.max.z = self.max.z.max(p.z);
    }

    /// True unless the boxes are disjoint; touching boxes intersect.
    #[inline]
    #[must_use]
    pub fn intersects(&self, o: &BoundingBox3) -> bool {
        !(self.min.x > o.max.x
            || o.min.x > self.max.x
            || self.min.y > o.max.y
            || o.min.y > self.max.y
            || self.min.z > o.max.z
            || o.min.z > self.max.z)
    }

    /// Grows this box to the union of both boxes.
    ///
    /// Works component-wise on the corners, so combining with [`BoundingBox3::EMPTY`] (in
    /// either order) leaves the other box unchanged.
    #[inline]
    pub fn combine(&mut self, o: &BoundingBox3) {
        self.min.x = self.min.x.min(o.min.x);
        self.min.y = self.min.y.min(o.min.y);
        self.min.z = self.min.z.min(o.min.z);
        self.max.x = self.max.x.max(o.max.x);
        self.max.y = self.max.y.max(o.max.y);
        self.max.z = self.max.z.max(o.max.z);
    }

    /// Centre point.
    #[inline]
    #[must_use]
    pub fn center(&self) -> Point3 {
        self.min.midpoint(self.max)
    }

    /// `max − min`.
    #[inline]
    #[must_use]
    pub fn size(&self) -> Vector3 {
        self.max - self.min
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn create_orders_corners() {
        let b = BoundingBox3::new(Point3::new(1.0, 0.0, 5.0), Point3::new(0.0, 1.0, 2.0));
        assert_eq!(b.min, Point3::new(0.0, 0.0, 2.0));
        assert_eq!(b.max, Point3::new(1.0, 1.0, 5.0));
        let mut c = b;
        c.set_min_point(Point3::new(2.0, 0.0, 0.0));
        assert_eq!(c.min, Point3::new(1.0, 0.0, 0.0));
        assert_eq!(c.max, Point3::new(2.0, 1.0, 5.0));
    }

    #[test]
    fn contains_is_inclusive_and_exact() {
        let b = BoundingBox2::new(Point2::new(0.0, 0.0), Point2::new(1.0, 1.0));
        assert!(b.contains(Point2::new(1.0, 0.0)));
        assert!(b.contains(Point2::new(0.5, 0.5)));
        assert!(!b.contains(Point2::new(1.0 + 1e-15, 0.5)));
        let c = BoundingBox3::new(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0));
        assert!(c.contains(Point3::new(0.0, 1.0, 1.0)));
        assert!(!c.contains(Point3::new(0.0, 1.0, -1e-300)));
    }

    #[test]
    fn touching_boxes_intersect() {
        let a = BoundingBox3::new(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0));
        let b = BoundingBox3::new(Point3::new(1.0, 0.0, 0.0), Point3::new(2.0, 1.0, 1.0));
        let c = BoundingBox3::new(
            Point3::new(1.0 + 1e-15, 0.0, 0.0),
            Point3::new(2.0, 1.0, 1.0),
        );
        assert!(a.intersects(&b) && b.intersects(&a));
        assert!(!a.intersects(&c) && !c.intersects(&a));
        let d = BoundingBox2::new(Point2::new(1.0, 1.0), Point2::new(2.0, 2.0));
        let e = BoundingBox2::new(Point2::ORIGIN, Point2::new(1.0, 1.0));
        assert!(d.intersects(&e));
    }

    #[test]
    fn expand_combine_empty() {
        let mut b = BoundingBox3::EMPTY;
        assert!(b.is_empty());
        assert!(!b.contains(Point3::ORIGIN));
        assert!(!b.intersects(&BoundingBox3::new(
            Point3::ORIGIN,
            Point3::new(1.0, 1.0, 1.0)
        )));
        b.expand(Point3::new(1.0, 2.0, 3.0));
        assert_eq!(b.min, b.max);
        let mut c = BoundingBox3::EMPTY;
        c.combine(&BoundingBox3::new(
            Point3::ORIGIN,
            Point3::new(1.0, 1.0, 1.0),
        ));
        c.combine(&b);
        assert_eq!(
            c,
            BoundingBox3::new(Point3::ORIGIN, Point3::new(1.0, 2.0, 3.0))
        );
        assert_eq!(c.center(), Point3::new(0.5, 1.0, 1.5));
        assert_eq!(c.size(), Vector3::new(1.0, 2.0, 3.0));
        // Combining a non-empty box with the empty box leaves it unchanged.
        let unit3 = BoundingBox3::new(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0));
        let mut u3 = unit3;
        u3.combine(&BoundingBox3::EMPTY);
        assert_eq!(u3, unit3);
        let unit2 = BoundingBox2::new(Point2::ORIGIN, Point2::new(1.0, 1.0));
        let mut u2 = unit2;
        u2.combine(&BoundingBox2::EMPTY);
        assert_eq!(u2, unit2);
        let mut e2 = BoundingBox2::EMPTY;
        e2.combine(&BoundingBox2::EMPTY);
        assert!(e2.is_empty());
        assert_eq!(BoundingBox2::from_points(&[]), None);
        let f =
            BoundingBox2::from_points(&[Point2::new(1.0, -1.0), Point2::new(-2.0, 3.0)]).unwrap();
        assert_eq!(
            f,
            BoundingBox2::new(Point2::new(-2.0, -1.0), Point2::new(1.0, 3.0))
        );
    }
}
