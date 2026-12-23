//! The kernel's parameter intervals, with its kinds and the exact way it intersects and joins
//! them.
//!
//! An interval is bounded on both sides ([`Bound::Finite`]), on one side, or on neither. A
//! finite interval whose high end lies below its low end is empty.

/// Which sides of an interval are bounded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bound {
    /// Both sides.
    Finite,
    /// Below only.
    Below,
    /// Above only.
    Above,
    /// Neither.
    Infinite,
}

/// An interval.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Interval {
    /// The low end (meaningful when bounded below).
    pub low: f64,
    /// The high end (meaningful when bounded above).
    pub high: f64,
    /// Which sides are bounded.
    pub bound: Bound,
}

/// The kernel's absolute tolerance.
pub(crate) const RESABS: f64 = 1e-6;

impl Interval {
    /// The empty interval, `[1, 0]`: what callers hand a law to fill in.
    pub const EMPTY: Self = Self {
        low: 1.0,
        high: 0.0,
        bound: Bound::Finite,
    };

    /// The unbounded interval.
    pub const INFINITE: Self = Self {
        low: 1.0,
        high: 0.0,
        bound: Bound::Infinite,
    };

    /// The finite interval between `a` and `b`, in either order.
    pub fn new(a: f64, b: f64) -> Self {
        if a <= b {
            Self {
                low: a,
                high: b,
                bound: Bound::Finite,
            }
        } else {
            Self {
                low: b,
                high: a,
                bound: Bound::Finite,
            }
        }
    }

    /// The interval from `low` up, unbounded above.
    pub const fn from(low: f64) -> Self {
        Self {
            low,
            high: 0.0,
            bound: Bound::Below,
        }
    }

    /// Whether the interval is finite and empty.
    pub fn is_empty(&self) -> bool {
        self.bound == Bound::Finite && self.high < self.low
    }

    /// Whether it is bounded below.
    pub fn bounded_below(&self) -> bool {
        matches!(self.bound, Bound::Finite | Bound::Below)
    }

    /// Whether it is bounded above.
    pub fn bounded_above(&self) -> bool {
        matches!(self.bound, Bound::Finite | Bound::Above)
    }

    /// The length, as the kernel gives it: `-2` unless bounded on both sides, `-1` when empty.
    pub fn length(&self) -> f64 {
        if self.bound != Bound::Finite {
            return -2.0;
        }
        if self.low <= self.high {
            self.high - self.low
        } else {
            -1.0
        }
    }

    /// The point a fraction `t` of the way from the low end to the high end.
    pub fn interpolate(&self, t: f64) -> f64 {
        (1.0 - t) * self.low + t * self.high
    }

    /// The middle of the two ends.
    pub fn mid(&self) -> f64 {
        (self.high + self.low) * 0.5
    }

    /// Intersects with `o` as the kernel does: an empty interval stays empty, an empty `o`
    /// replaces it, and two finite intervals that miss each other by no more than the
    /// tolerance meet at the middle of the gap.
    pub fn intersect(&mut self, o: &Self) {
        use Bound as B;
        let k = self.bound;
        if self.is_empty() {
            return;
        }
        if o.bound == B::Finite && o.high < o.low {
            *self = *o;
            return;
        }
        if matches!(o.bound, B::Finite | B::Below)
            && (matches!(k, B::Above | B::Infinite) || self.low < o.low)
        {
            self.low = o.low;
        }
        if matches!(o.bound, B::Finite | B::Above)
            && (matches!(k, B::Infinite | B::Below) || o.high < self.high)
        {
            self.high = o.high;
        }
        let below = matches!(k, B::Finite | B::Below) || matches!(o.bound, B::Finite | B::Below);
        let above =
            (below && k == B::Finite) || k == B::Above || matches!(o.bound, B::Finite | B::Above);
        if below {
            self.bound = if above { B::Finite } else { B::Below };
            if self.bound == B::Finite && self.high < self.low {
                if RESABS < self.low - self.high {
                    *self = Self::EMPTY;
                } else {
                    let m = (self.low + self.high) * 0.5;
                    self.low = m;
                    self.high = m;
                }
            }
        } else {
            self.bound = if above { B::Above } else { B::Infinite };
        }
    }

    /// Joins with `o` as the kernel does.
    pub fn join(&mut self, o: &Self) {
        use Bound as B;
        let k = self.bound;
        if self.is_empty() {
            *self = *o;
            return;
        }
        if o.bound == B::Finite && (o.low > o.high || o.low.is_nan() || o.high.is_nan()) {
            return;
        }
        if o.low < self.low {
            self.low = o.low;
        }
        if self.high < o.high {
            self.high = o.high;
        }
        let below = matches!(k, B::Finite | B::Below) && matches!(o.bound, B::Finite | B::Below);
        let above = matches!(k, B::Finite | B::Above) && matches!(o.bound, B::Finite | B::Above);
        self.bound = match (below, above) {
            (true, true) => B::Finite,
            (true, false) => B::Below,
            (false, true) => B::Above,
            (false, false) => B::Infinite,
        };
    }

    /// The kernel's interval equality: the same kind of bounds, and each bounded end within
    /// the normal tolerance of the other's.
    pub fn same_as(&self, o: &Self) -> bool {
        if self.bound != o.bound {
            return false;
        }
        let tol = crate::eval::RESNOR;
        let low = matches!(self.bound, Bound::Finite | Bound::Below);
        let high = matches!(self.bound, Bound::Finite | Bound::Above);
        if low && tol < (self.low - o.low).abs() {
            return false;
        }
        !high || (self.high - o.high).abs() <= tol
    }

    /// The kernel's `make_bound_interval`: an unbounded side is closed at `width` from the
    /// other end, an interval unbounded on both sides becomes `[-width/2, width/2]`.
    pub fn bound_to(&mut self, width: f64) {
        let (a, b) = if self.bound == Bound::Infinite {
            (-width * 0.5, width * 0.5)
        } else if self.bounded_below() {
            if self.bounded_above() {
                return;
            }
            (self.low, self.low + width)
        } else {
            (self.high - width, self.high)
        };
        *self = Self::new(a, b);
    }
}
