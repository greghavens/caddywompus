//! The kernel's axis-aligned boxes, with its own choice of operand where values tie.
//!
//! A box is empty when its x range has `lo > hi`; only the x range is looked at.
//!
//! The negated comparisons keep the kernel's outcome for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::interval::{Bounds, Interval};

/// The half-width the kernel gives an unbounded side of a box.
const UNBOUNDED_HALF_WIDTH: f64 = f64::from_bits(0x43AB_C16D_674E_C800);

/// An axis-aligned box.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Bbox {
    pub lo: [f64; 3],
    pub hi: [f64; 3],
}

impl Bbox {
    /// The empty box.
    pub(crate) fn empty_box() -> Self {
        Self {
            lo: [1.0; 3],
            hi: [0.0; 3],
        }
    }

    /// Whether the x range has `hi < lo`.
    pub(crate) fn empty(&self) -> bool {
        self.hi[0] < self.lo[0]
    }

    /// The box with corners `a` and `b`.
    pub(crate) fn from_points(a: [f64; 3], b: [f64; 3]) -> Self {
        let mut r = Self::empty_box();
        for i in 0..3 {
            if b[i] <= a[i] {
                r.lo[i] = b[i];
                r.hi[i] = a[i];
            } else {
                r.lo[i] = a[i];
                r.hi[i] = b[i];
            }
        }
        r
    }

    /// The box with the given ranges; an unbounded range spans `±1e18`, and any empty range
    /// makes the box empty.
    pub(crate) fn from_intervals(x: &Interval, y: &Interval, z: &Interval) -> Self {
        let mut r = Self {
            lo: [x.lo, y.lo, z.lo],
            hi: [x.hi, y.hi, z.hi],
        };
        for (i, iv) in [x, y, z].into_iter().enumerate() {
            if iv.bounds == Bounds::Neither {
                r.lo[i] = -UNBOUNDED_HALF_WIDTH;
                r.hi[i] = UNBOUNDED_HALF_WIDTH;
            }
        }
        if x.empty() || y.empty() || z.empty() {
            return Self::empty_box();
        }
        r
    }

    /// The smallest box holding `a` and `b`; an empty `a` gives `b`, else an empty `b` gives
    /// `a`. Each range is the lowest `lo` to the highest `hi`, the two swapped should they cross.
    pub(crate) fn union(a: &Self, b: &Self) -> Self {
        if !(a.lo[0] <= a.hi[0]) {
            return *b;
        }
        if !(b.lo[0] <= b.hi[0]) {
            return *a;
        }
        let mut r = Self::empty_box();
        for i in 0..3 {
            let m = if b.lo[i] <= a.lo[i] { b.lo[i] } else { a.lo[i] };
            let big = if a.hi[i] <= b.hi[i] { b.hi[i] } else { a.hi[i] };
            if big <= m {
                r.lo[i] = big;
                r.hi[i] = m;
            } else {
                r.lo[i] = m;
                r.hi[i] = big;
            }
        }
        r
    }

    /// Grows the box to hold `o`; an empty `o` changes nothing, and an empty box becomes `o`.
    pub(crate) fn include_box(&mut self, o: &Self) {
        if !(o.lo[0] <= o.hi[0]) {
            return;
        }
        if self.hi[0] < self.lo[0] {
            *self = *o;
            return;
        }
        for i in 0..3 {
            if o.lo[i] <= self.lo[i] {
                self.lo[i] = o.lo[i];
            }
            if self.hi[i] <= o.hi[i] {
                self.hi[i] = o.hi[i];
            }
        }
    }

    /// Grows the box to hold the point `p`; an empty box becomes the point.
    pub(crate) fn include_point(&mut self, p: [f64; 3]) {
        if self.hi[0] < self.lo[0] {
            self.lo = p;
            self.hi = p;
            return;
        }
        if self.lo[0] <= p[0] {
            if self.hi[0] < p[0] {
                self.hi[0] = p[0];
            }
        } else {
            self.lo[0] = p[0];
        }
        if self.lo[1] <= p[1] {
            if self.hi[1] < p[1] {
                self.hi[1] = p[1];
            }
        } else {
            self.lo[1] = p[1];
        }
        if p[2] < self.lo[2] {
            self.lo[2] = p[2];
        } else if self.hi[2] < p[2] {
            self.hi[2] = p[2];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn points_and_unions() {
        let a = Bbox::from_points([1.0, 0.0, 5.0], [0.0, 2.0, 3.0]);
        assert_eq!((a.lo, a.hi), ([0.0, 0.0, 3.0], [1.0, 2.0, 5.0]));
        let b = Bbox::from_points([4.0, -1.0, 4.0], [4.0, -1.0, 4.0]);
        let u = Bbox::union(&a, &b);
        assert_eq!((u.lo, u.hi), ([0.0, -1.0, 3.0], [4.0, 2.0, 5.0]));
        assert_eq!(Bbox::union(&Bbox::empty_box(), &b), b);
        let mut c = a;
        c.include_box(&b);
        assert_eq!(c, u);
        let mut d = Bbox::empty_box();
        d.include_point([1.0, 2.0, 3.0]);
        d.include_point([0.0, 5.0, 4.0]);
        assert_eq!((d.lo, d.hi), ([0.0, 2.0, 3.0], [1.0, 5.0, 4.0]));
    }

    #[test]
    fn unbounded_ranges_span_1e18() {
        let b = Bbox::from_intervals(
            &Interval::unbounded(),
            &Interval::new(0.0, 1.0),
            &Interval::new(2.0, 3.0),
        );
        assert_eq!((b.lo[0], b.hi[0]), (-1e18, 1e18));
    }
}
