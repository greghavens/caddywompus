//! Axis-aligned bounding boxes.
//!
//! Rules:
//!
//! - **Corners**: constructing from two corners orders them per axis with exact comparisons
//!   (see [`order_axis`]); a NaN on an axis collapses that axis onto the first corner's value.
//!   The maximum is stored the way Fusion reads it back: as `min + (max − min)`, which can
//!   differ from the given maximum by an ulp (see [`stored_max`]).
//! - **Corner setters**: [`set_max_point`](BoundingBox3::set_max_point) keeps the minimum on an
//!   axis only when it is at most the new maximum; otherwise that axis collapses onto the new
//!   value. [`set_min_point`](BoundingBox3::set_min_point) works the same way the other way
//!   round. Neither swaps corners.
//! - **3D containment** admits points up to (but not including) `1e-10` outside the box on
//!   each axis (see [`CONTAINS_TOLERANCE_3D`]); **2D containment** is exact and inclusive.
//! - [`intersects`](BoundingBox3::intersects) is exact: two boxes are disjoint when, on some
//!   axis, one box's minimum is strictly greater than the other's maximum. Boxes that only
//!   touch intersect, and a NaN coordinate never makes boxes disjoint.
//! - [`expand`](BoundingBox3::expand) and [`combine`](BoundingBox3::combine) grow the box to
//!   include a point or another box, and store the maximum as the constructor does.
//!
//! [`BoundingBox3::EMPTY`] (min `+∞`, max `−∞`) is an accumulator start value: it contains
//! nothing, intersects nothing, and expanding or combining it yields the other operand.

use crate::point::{Point2, Point3};
use crate::vector::{Vector2, Vector3};

/// Slack of [`BoundingBox3::contains`]: a point counts as inside while it is less than this
/// far outside the box on every axis.
pub const CONTAINS_TOLERANCE_3D: f64 = 1e-10;

/// Orders one axis of two corners `a` (given minimum) and `b` (given maximum) into
/// `(low, high)`: `low = if b < a { b } else { a }` and `high = if a < b { b } else { a }`.
/// When either value is NaN both are `a`.
#[inline]
#[must_use]
pub fn order_axis(a: f64, b: f64) -> (f64, f64) {
    (if b < a { b } else { a }, if a < b { b } else { a })
}

/// The maximum a box stores for the axis `[low, high]`: `low + (high − low)`, or `low` when
/// that sum is NaN (for example `low = −∞`, `high = +∞`).
#[inline]
#[must_use]
pub fn stored_max(low: f64, high: f64) -> f64 {
    let max = low + (high - low);
    if max.is_nan() { low } else { max }
}

/// One axis of a box after a corner was replaced: the stored maximum when the axis is not
/// empty, the values unchanged otherwise (so the empty accumulator stays empty).
#[inline]
fn restore(low: f64, high: f64) -> f64 {
    if low <= high {
        stored_max(low, high)
    } else {
        high
    }
}

/// Orders two 2D corners per axis into `(min, max)` with [`order_axis`] and [`stored_max`].
#[inline]
#[must_use]
pub fn order_corners_2d(a: Point2, b: Point2) -> (Point2, Point2) {
    let (x0, x1) = order_axis(a.x, b.x);
    let (y0, y1) = order_axis(a.y, b.y);
    (
        Point2::new(x0, y0),
        Point2::new(stored_max(x0, x1), stored_max(y0, y1)),
    )
}

/// Orders two 3D corners per axis into `(min, max)` with [`order_axis`] and [`stored_max`].
#[inline]
#[must_use]
pub fn order_corners_3d(a: Point3, b: Point3) -> (Point3, Point3) {
    let (x0, x1) = order_axis(a.x, b.x);
    let (y0, y1) = order_axis(a.y, b.y);
    let (z0, z1) = order_axis(a.z, b.z);
    (
        Point3::new(x0, y0, z0),
        Point3::new(stored_max(x0, x1), stored_max(y0, y1), stored_max(z0, z1)),
    )
}

/// Minimum after setting the maximum to `value` on one axis: kept when at most `value`,
/// otherwise collapsed onto `value` (a NaN `value` gives NaN).
#[inline]
fn min_for_new_max(current_min: f64, value: f64) -> f64 {
    if current_min <= value {
        current_min
    } else {
        value
    }
}

/// Maximum after setting the minimum to `value` on one axis: kept when at least `value`,
/// otherwise collapsed onto `value`.
#[inline]
fn max_for_new_min(current_max: f64, value: f64) -> f64 {
    if current_max <= value {
        value
    } else {
        current_max
    }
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

    /// Replaces the minimum corner. On an axis where `value` exceeds the current maximum, the
    /// axis collapses onto `value`.
    #[inline]
    pub fn set_min_point(&mut self, value: Point2) {
        let max = Point2::new(
            max_for_new_min(self.max.x, value.x),
            max_for_new_min(self.max.y, value.y),
        );
        *self = Self::new(value, max);
    }

    /// Replaces the maximum corner. On an axis where `value` is below the current minimum, the
    /// axis collapses onto `value`.
    #[inline]
    pub fn set_max_point(&mut self, value: Point2) {
        let min = Point2::new(
            min_for_new_max(self.min.x, value.x),
            min_for_new_max(self.min.y, value.y),
        );
        *self = Self::new(min, value);
    }

    /// True when the box contains no point (`min > max` on some axis).
    #[inline]
    #[must_use]
    pub fn is_empty(&self) -> bool {
        !(self.min.x <= self.max.x && self.min.y <= self.max.y)
    }

    /// Inclusive, exact containment test (`min <= p <= max` on both axes).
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
        self.max.x = restore(self.min.x, self.max.x.max(p.x));
        self.max.y = restore(self.min.y, self.max.y.max(p.y));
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
        self.max.x = restore(self.min.x, self.max.x.max(o.max.x));
        self.max.y = restore(self.min.y, self.max.y.max(o.max.y));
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

    /// Replaces the minimum corner. On an axis where `value` exceeds the current maximum, the
    /// axis collapses onto `value`.
    #[inline]
    pub fn set_min_point(&mut self, value: Point3) {
        let max = Point3::new(
            max_for_new_min(self.max.x, value.x),
            max_for_new_min(self.max.y, value.y),
            max_for_new_min(self.max.z, value.z),
        );
        *self = Self::new(value, max);
    }

    /// Replaces the maximum corner. On an axis where `value` is below the current minimum, the
    /// axis collapses onto `value`.
    #[inline]
    pub fn set_max_point(&mut self, value: Point3) {
        let min = Point3::new(
            min_for_new_max(self.min.x, value.x),
            min_for_new_max(self.min.y, value.y),
            min_for_new_max(self.min.z, value.z),
        );
        *self = Self::new(min, value);
    }

    /// True when the box contains no point (`min > max` on some axis).
    #[inline]
    #[must_use]
    pub fn is_empty(&self) -> bool {
        !(self.min.x <= self.max.x && self.min.y <= self.max.y && self.min.z <= self.max.z)
    }

    /// Containment with a strict `1e-10` slack ([`CONTAINS_TOLERANCE_3D`]): false unless
    /// `min.x <= max.x`; then true when, on every axis, `p − min > −1e-10` and
    /// `p − max < 1e-10`. A NaN coordinate gives false.
    #[inline]
    #[must_use]
    pub fn contains(&self, p: Point3) -> bool {
        let t = CONTAINS_TOLERANCE_3D;
        self.min.x <= self.max.x
            && (p.x - self.min.x) > -t
            && (p.y - self.min.y) > -t
            && (p.z - self.min.z) > -t
            && (p.x - self.max.x) < t
            && (p.y - self.max.y) < t
            && (p.z - self.max.z) < t
    }

    /// Grows the box to include `p`.
    #[inline]
    pub fn expand(&mut self, p: Point3) {
        self.min.x = self.min.x.min(p.x);
        self.min.y = self.min.y.min(p.y);
        self.min.z = self.min.z.min(p.z);
        self.max.x = restore(self.min.x, self.max.x.max(p.x));
        self.max.y = restore(self.min.y, self.max.y.max(p.y));
        self.max.z = restore(self.min.z, self.max.z.max(p.z));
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
        self.max.x = restore(self.min.x, self.max.x.max(o.max.x));
        self.max.y = restore(self.min.y, self.max.y.max(o.max.y));
        self.max.z = restore(self.min.z, self.max.z.max(o.max.z));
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
        // The maximum reads back as min + (max − min).
        let r = BoundingBox3::new(
            Point3::new(-4.122175063618756, 0.0, 0.0),
            Point3::new(5.375837745546892, 1.0, 1.0),
        );
        assert_eq!(r.max.x, 5.3758377455468915);
        let s = BoundingBox2::new(Point2::new(-0.3, 0.0), Point2::new(0.1, 1.0));
        assert_eq!(s.max.x, 0.10000000000000003);
        // NaN collapses the axis onto the first corner's value.
        let n = BoundingBox3::new(Point3::ORIGIN, Point3::new(f64::NAN, 1.0, 1.0));
        assert_eq!((n.min.x, n.max.x), (0.0, 0.0));
        let m = BoundingBox3::new(Point3::new(f64::NAN, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0));
        assert!(m.min.x.is_nan() && m.max.x.is_nan());
        // An infinite extent reads back the minimum.
        let i = BoundingBox2::new(
            Point2::new(f64::NEG_INFINITY, 0.0),
            Point2::new(f64::INFINITY, 1.0),
        );
        assert_eq!(i.max.x, f64::NEG_INFINITY);
    }

    #[test]
    fn corner_setters_collapse() {
        let mut c = BoundingBox2::new(Point2::ORIGIN, Point2::new(1.0, 1.0));
        c.set_min_point(Point2::new(2.0, 0.0));
        assert_eq!(
            (c.min, c.max),
            (Point2::new(2.0, 0.0), Point2::new(2.0, 1.0))
        );
        let mut d = BoundingBox2::new(Point2::ORIGIN, Point2::new(1.0, 1.0));
        d.set_max_point(Point2::new(-1.0, 0.5));
        assert_eq!(
            (d.min, d.max),
            (Point2::new(-1.0, 0.0), Point2::new(-1.0, 0.5))
        );
        let mut e = BoundingBox3::new(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0));
        e.set_max_point(Point3::new(2.0, f64::NAN, 3.0));
        assert_eq!((e.min.x, e.max.x, e.max.z), (0.0, 2.0, 3.0));
        assert!(e.min.y.is_nan() && e.max.y.is_nan());
        let mut f = BoundingBox3::new(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0));
        f.set_min_point(Point3::new(0.5, f64::NAN, 0.0));
        assert_eq!((f.min.x, f.max.x), (0.5, 1.0));
        assert!(f.min.y.is_nan() && f.max.y.is_nan());
    }

    #[test]
    fn contains_rules() {
        let b = BoundingBox2::new(Point2::new(0.0, 0.0), Point2::new(1.0, 1.0));
        assert!(b.contains(Point2::new(1.0, 0.0)));
        assert!(b.contains(Point2::new(0.5, 0.5)));
        assert!(!b.contains(Point2::new(1.0 + 1e-12, 0.5)));
        let c = BoundingBox3::new(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0));
        assert!(c.contains(Point3::new(0.0, 1.0, 1.0)));
        assert!(c.contains(Point3::new(1.0 + 1e-12, 0.0, 0.0)));
        assert!(c.contains(Point3::new(-0.5e-10, 0.0, 0.0)));
        assert!(!c.contains(Point3::new(1.0 + 2e-10, 0.0, 0.0)));
        // (1 + 1e-10) − 1 rounds to just above 1e-10.
        assert!(!c.contains(Point3::new(1.0 + 1e-10, 0.0, 0.0)));
        assert!(!c.contains(Point3::new(f64::NAN, 0.0, 0.0)));
        let inverted = BoundingBox3 {
            min: Point3::new(2.0, 0.0, 0.0),
            max: Point3::new(1.0, 1.0, 1.0),
        };
        assert!(!inverted.contains(Point3::new(1.5, 0.5, 0.5)));
    }

    #[test]
    fn touching_boxes_intersect() {
        let a = BoundingBox3::new(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0));
        let b = BoundingBox3::new(Point3::new(1.0, 0.0, 0.0), Point3::new(2.0, 1.0, 1.0));
        let c = BoundingBox3::new(
            Point3::new(1.0 + 1e-12, 0.0, 0.0),
            Point3::new(2.0, 1.0, 1.0),
        );
        assert!(a.intersects(&b) && b.intersects(&a));
        assert!(!a.intersects(&c) && !c.intersects(&a));
        let d = BoundingBox2::new(Point2::new(1.0, 1.0), Point2::new(2.0, 2.0));
        let e = BoundingBox2::new(Point2::ORIGIN, Point2::new(1.0, 1.0));
        assert!(d.intersects(&e));
        let nan = BoundingBox3 {
            min: Point3::new(f64::NAN, 5.0, 5.0),
            max: Point3::new(f64::NAN, 6.0, 6.0),
        };
        assert!(!a.intersects(&nan));
        let nan_all = BoundingBox3 {
            min: Point3::new(f64::NAN, f64::NAN, f64::NAN),
            max: Point3::new(f64::NAN, f64::NAN, f64::NAN),
        };
        assert!(a.intersects(&nan_all));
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
        // Expanding stores the maximum as min + (max − min).
        let g =
            BoundingBox2::from_points(&[Point2::new(-0.3, 0.0), Point2::new(0.1, 1.0)]).unwrap();
        assert_eq!(g.max.x, 0.10000000000000003);
    }
}
