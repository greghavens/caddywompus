//! The kernel's parameter intervals: bounded, bounded on one side, or unbounded.

use super::cvec::RESABS;

/// Which ends of an interval are bounded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Bounds {
    /// Both ends; empty when `lo > hi`.
    Both = 1,
    /// Only the lower end.
    Below = 2,
    /// Only the upper end.
    Above = 3,
    /// Neither end.
    Neither = 4,
}

/// A parameter interval. Unbounded ends keep whatever value is stored there; only the
/// bounded ends mean anything.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Interval {
    pub lo: f64,
    pub hi: f64,
    pub bounds: Bounds,
}

impl Interval {
    /// The bounded interval between `a` and `b`, whichever is lower first.
    pub(crate) fn new(a: f64, b: f64) -> Self {
        if a <= b {
            Self {
                lo: a,
                hi: b,
                bounds: Bounds::Both,
            }
        } else {
            Self {
                lo: b,
                hi: a,
                bounds: Bounds::Both,
            }
        }
    }

    /// The interval with no bounds.
    pub(crate) fn unbounded() -> Self {
        Self {
            lo: 1.0,
            hi: 0.0,
            bounds: Bounds::Neither,
        }
    }

    /// The empty interval.
    pub(crate) fn empty_interval() -> Self {
        Self {
            lo: 1.0,
            hi: 0.0,
            bounds: Bounds::Both,
        }
    }

    /// The interval reflected through zero: `[-hi, -lo]`, a lower bound becoming an upper.
    pub(crate) fn negated(&self) -> Self {
        Self {
            lo: -self.hi,
            hi: -self.lo,
            bounds: match self.bounds {
                Bounds::Below => Bounds::Above,
                Bounds::Above => Bounds::Below,
                b => b,
            },
        }
    }

    /// Whether the interval is bounded and has `lo > hi`.
    pub(crate) fn empty(&self) -> bool {
        self.bounds == Bounds::Both && self.hi <= self.lo && self.lo != self.hi
    }

    /// `hi − lo` when bounded, `-1` when empty and `-2` when not bounded.
    pub(crate) fn length(&self) -> f64 {
        if self.bounds != Bounds::Both {
            return -2.0;
        }
        if self.lo <= self.hi {
            self.hi - self.lo
        } else {
            -1.0
        }
    }

    /// `(hi + lo) · 0.5`.
    pub(crate) fn mid_pt(&self) -> f64 {
        (self.hi + self.lo) * 0.5
    }

    /// The sum of two intervals; an empty one stays as it is, an empty `o` is the result.
    /// An end is bounded when it is bounded in both.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub(crate) fn add(&self, o: &Interval) -> Interval {
        let mut r = *self;
        if self.bounds == Bounds::Both && !(self.lo <= self.hi) {
            return r;
        }
        if o.empty() {
            return *o;
        }
        r.lo += o.lo;
        r.hi += o.hi;
        let k = self.bounds;
        let has_lo = matches!(k, Bounds::Both | Bounds::Below)
            && matches!(o.bounds, Bounds::Both | Bounds::Below);
        let has_hi = matches!(k, Bounds::Both | Bounds::Above)
            && matches!(o.bounds, Bounds::Both | Bounds::Above);
        r.bounds = match (has_lo, has_hi) {
            (true, true) => Bounds::Both,
            (true, false) => Bounds::Below,
            (false, true) => Bounds::Above,
            (false, false) => Bounds::Neither,
        };
        r
    }

    /// Both ends less `d`.
    pub(crate) fn sub_scalar(&self, d: f64) -> Interval {
        Interval {
            lo: self.lo - d,
            hi: self.hi - d,
            bounds: self.bounds,
        }
    }

    /// Both ends divided by `d`, swapped (with which end is bounded) when `d ≤ 0`; dividing
    /// by zero leaves no bounds. An empty interval stays as it is.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub(crate) fn div(&self, d: f64) -> Interval {
        let mut r = *self;
        if self.bounds == Bounds::Both && !(self.lo <= self.hi) {
            return r;
        }
        if d == 0.0 {
            r.bounds = Bounds::Neither;
            return r;
        }
        let a = self.lo / d;
        let b = self.hi / d;
        if d <= 0.0 {
            r.lo = b;
            r.hi = a;
            r.bounds = match self.bounds {
                Bounds::Below => Bounds::Above,
                Bounds::Above => Bounds::Below,
                k => k,
            };
        } else {
            r.lo = a;
            r.hi = b;
        }
        r
    }

    /// Whether `t` lies within `tol` of the interval: never in an empty one, always in an
    /// unbounded one, otherwise no more than `tol` past a bounded end.
    // The negated comparison keeps the kernel's outcome for NaN.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub(crate) fn contains(&self, t: f64, tol: f64) -> bool {
        match self.bounds {
            Bounds::Both if self.empty() => return false,
            Bounds::Neither => return true,
            _ => {}
        }
        if self.bounds != Bounds::Above {
            if t < self.lo - tol {
                return false;
            }
            if self.bounds == Bounds::Below {
                return true;
            }
        }
        !(tol + self.hi < t)
    }

    /// Narrows the interval to its overlap with `o`. Bounded ends that cross by no more than
    /// the absolute resolution meet at their midpoint; crossing by more leaves it empty.
    pub(crate) fn intersect(&mut self, o: &Interval) {
        let k = self.bounds;
        if self.empty() {
            return;
        }
        let ok = o.bounds;
        let take_lo = match ok {
            Bounds::Both => {
                if o.empty() {
                    *self = *o;
                    return;
                }
                true
            }
            Bounds::Below => true,
            _ => false,
        };
        if take_lo
            && (matches!(k, Bounds::Above | Bounds::Neither)
                || (self.lo <= o.lo && o.lo != self.lo))
        {
            self.lo = o.lo;
        }
        if matches!(ok, Bounds::Both | Bounds::Above)
            && (matches!(k, Bounds::Neither | Bounds::Below)
                || (o.hi <= self.hi && self.hi != o.hi))
        {
            self.hi = o.hi;
        }
        let has_lo =
            matches!(k, Bounds::Both | Bounds::Below) || matches!(ok, Bounds::Both | Bounds::Below);
        let has_hi = (has_lo && k == Bounds::Both)
            || k == Bounds::Above
            || matches!(ok, Bounds::Both | Bounds::Above);
        if has_lo {
            self.bounds = if has_hi { Bounds::Both } else { Bounds::Below };
            if self.bounds == Bounds::Both && self.hi <= self.lo && self.lo != self.hi {
                if RESABS < self.lo - self.hi {
                    *self = Self::empty_interval();
                    return;
                }
                let m = (self.lo + self.hi) * 0.5;
                self.lo = m;
                self.hi = m;
            }
        } else {
            self.bounds = if has_hi {
                Bounds::Above
            } else {
                Bounds::Neither
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn overlap_of_bounded_intervals() {
        let mut a = Interval::new(0.0, 2.0);
        a.intersect(&Interval::new(1.0, 3.0));
        assert_eq!(a, Interval::new(1.0, 2.0));
        let mut b = Interval::new(0.0, 1.0);
        b.intersect(&Interval::new(1.0 + 1e-7, 2.0));
        let m = ((1.0 + 1e-7) + 1.0) * 0.5;
        assert_eq!((b.lo, b.hi), (m, m));
        let mut c = Interval::new(0.0, 1.0);
        c.intersect(&Interval::new(2.0, 3.0));
        assert!(c.empty());
    }

    #[test]
    fn unbounded_takes_the_other_bounds() {
        let mut a = Interval::unbounded();
        a.intersect(&Interval::new(-1.0, 4.0));
        assert_eq!(a, Interval::new(-1.0, 4.0));
        assert_eq!(Interval::unbounded().length(), -2.0);
        assert_eq!(Interval::empty_interval().length(), -1.0);
    }
}
