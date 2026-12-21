//! Fixed-capacity, allocation-free result lists for intersections.

use std::ops::Deref;

use cw_math::Point3;

use crate::curve3d::Curve3D;

/// An inline list of at most `N` results. Intersections of the analytic geometry in this crate
/// never produce more than four results, so they return this list instead of allocating.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hits<T: Copy + Default, const N: usize> {
    items: [T; N],
    len: usize,
}

impl<T: Copy + Default, const N: usize> Default for Hits<T, N> {
    #[inline]
    fn default() -> Self {
        Self {
            items: [T::default(); N],
            len: 0,
        }
    }
}

impl<T: Copy + Default, const N: usize> Hits<T, N> {
    /// An empty list.
    #[inline]
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Appends `item`; returns false (and drops it) when the list is full.
    #[inline]
    pub fn push(&mut self, item: T) -> bool {
        if self.len < N {
            self.items[self.len] = item;
            self.len += 1;
            true
        } else {
            false
        }
    }

    /// The results as a slice.
    #[inline]
    #[must_use]
    pub fn as_slice(&self) -> &[T] {
        &self.items[..self.len]
    }

    /// Mutable access to the results.
    #[inline]
    pub(crate) fn as_mut_slice(&mut self) -> &mut [T] {
        &mut self.items[..self.len]
    }

    /// Keeps the first `len` results.
    #[inline]
    pub(crate) fn truncate(&mut self, len: usize) {
        self.len = self.len.min(len);
    }
}

impl<T: Copy + Default, const N: usize> Deref for Hits<T, N> {
    type Target = [T];
    #[inline]
    fn deref(&self) -> &[T] {
        self.as_slice()
    }
}

impl<'a, T: Copy + Default, const N: usize> IntoIterator for &'a Hits<T, N> {
    type Item = &'a T;
    type IntoIter = std::slice::Iter<'a, T>;
    #[inline]
    fn into_iter(self) -> Self::IntoIter {
        self.as_slice().iter()
    }
}

/// Capacity of every intersection result list.
pub const MAX_HITS: usize = 4;

/// Intersection points (Fusion returns them in an `ObjectCollection` of `Point3D`).
pub type PointHits = Hits<Point3, MAX_HITS>;

/// One item of a surface intersection: a point (where the geometry touches) or a curve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SurfaceIntersection {
    /// An isolated intersection point.
    Point(Point3),
    /// An intersection curve.
    Curve(Curve3D),
}

impl Default for SurfaceIntersection {
    #[inline]
    fn default() -> Self {
        SurfaceIntersection::Point(Point3::ORIGIN)
    }
}

/// Points and curves of a surface intersection, in order.
pub type SurfaceHits = Hits<SurfaceIntersection, MAX_HITS>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn capacity() {
        let mut h: Hits<f64, 2> = Hits::new();
        assert!(h.is_empty());
        assert!(h.push(1.0));
        assert!(h.push(2.0));
        assert!(!h.push(3.0));
        assert_eq!(h.as_slice(), &[1.0, 2.0]);
        assert_eq!((&h).into_iter().count(), 2);
        h.truncate(1);
        assert_eq!(h.len(), 1);
    }
}
