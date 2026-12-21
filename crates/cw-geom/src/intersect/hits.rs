//! Result lists for intersections: inline storage for the usual few results, spilling to the
//! heap only when an intersection with NURBS geometry produces more.

use std::ops::Deref;

use cw_math::Point3;

use crate::curve3d::Curve3D;

/// A list of results that keeps up to `N` items inline and moves to a heap vector only when
/// more are pushed. Intersections of the analytic geometry never produce more than four
/// results, so they never allocate; intersections with NURBS curves and surfaces can produce
/// any number.
#[derive(Clone, Debug)]
pub struct Hits<T, const N: usize> {
    items: [T; N],
    len: usize,
    /// All items once more than `N` were pushed (then `items` is unused).
    spill: Vec<T>,
}

impl<T: Default, const N: usize> Default for Hits<T, N> {
    #[inline]
    fn default() -> Self {
        Self {
            items: std::array::from_fn(|_| T::default()),
            len: 0,
            spill: Vec::new(),
        }
    }
}

impl<T: Default + Clone, const N: usize> Hits<T, N> {
    /// An empty list.
    #[inline]
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Appends `item`.
    #[inline]
    pub fn push(&mut self, item: T) {
        if self.spill.is_empty() {
            if self.len < N {
                self.items[self.len] = item;
                self.len += 1;
                return;
            }
            self.spill.reserve(2 * N.max(1));
            self.spill.extend(self.items[..self.len].iter().cloned());
        }
        self.spill.push(item);
    }
}

impl<T, const N: usize> Hits<T, N> {
    /// The results as a slice.
    #[inline]
    #[must_use]
    pub fn as_slice(&self) -> &[T] {
        if self.spill.is_empty() {
            &self.items[..self.len]
        } else {
            &self.spill
        }
    }

    /// Mutable access to the results.
    #[inline]
    pub(crate) fn as_mut_slice(&mut self) -> &mut [T] {
        if self.spill.is_empty() {
            &mut self.items[..self.len]
        } else {
            &mut self.spill
        }
    }

    /// True when the results moved to the heap (more than `N` were pushed).
    #[inline]
    #[must_use]
    pub fn spilled(&self) -> bool {
        !self.spill.is_empty()
    }
}

impl<T: PartialEq, const N: usize> PartialEq for Hits<T, N> {
    #[inline]
    fn eq(&self, other: &Self) -> bool {
        self.as_slice() == other.as_slice()
    }
}

impl<T, const N: usize> Deref for Hits<T, N> {
    type Target = [T];
    #[inline]
    fn deref(&self) -> &[T] {
        self.as_slice()
    }
}

impl<'a, T, const N: usize> IntoIterator for &'a Hits<T, N> {
    type Item = &'a T;
    type IntoIter = std::slice::Iter<'a, T>;
    #[inline]
    fn into_iter(self) -> Self::IntoIter {
        self.as_slice().iter()
    }
}

/// Inline capacity of every intersection result list (results beyond it move to the heap).
pub const MAX_HITS: usize = 4;

/// Intersection points (Fusion returns them in an `ObjectCollection` of `Point3D`).
pub type PointHits = Hits<Point3, MAX_HITS>;

/// One item of a surface intersection: a point (where the geometry touches) or a curve.
#[derive(Clone, Debug, PartialEq)]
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
    fn inline_then_spill() {
        let mut h: Hits<f64, 2> = Hits::new();
        assert!(h.is_empty());
        h.push(1.0);
        h.push(2.0);
        assert!(!h.spilled());
        h.push(3.0);
        assert!(h.spilled());
        assert_eq!(h.as_slice(), &[1.0, 2.0, 3.0]);
        assert_eq!((&h).into_iter().count(), 3);
        h.as_mut_slice()[0] = 5.0;
        assert_eq!(h[0], 5.0);
        let mut g: Hits<f64, 4> = Hits::new();
        for x in [5.0, 2.0, 3.0] {
            g.push(x);
        }
        let mut k: Hits<f64, 2> = Hits::new();
        for x in [5.0, 2.0, 3.0] {
            k.push(x);
        }
        assert_eq!(k, h);
        assert_eq!(g.as_slice(), k.as_slice());
    }
}
