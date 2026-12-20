//! Closed parameter intervals, possibly unbounded.

/// A closed interval `[start, end]` of real parameters.
///
/// Either end may be infinite: `start = -∞` means unbounded below, `end = +∞` unbounded above.
/// Curve and surface evaluators use it for their natural parameter ranges.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Interval {
    /// Lower end.
    pub start: f64,
    /// Upper end.
    pub end: f64,
}

impl Interval {
    /// The interval `(-∞, +∞)`.
    pub const UNBOUNDED: Interval = Interval {
        start: f64::NEG_INFINITY,
        end: f64::INFINITY,
    };

    /// Creates `[start, end]` as given (no reordering).
    #[inline]
    #[must_use]
    pub const fn new(start: f64, end: f64) -> Self {
        Self { start, end }
    }

    /// True when both ends are finite.
    #[inline]
    #[must_use]
    pub fn is_bounded(&self) -> bool {
        self.start.is_finite() && self.end.is_finite()
    }

    /// True when the lower end is finite.
    #[inline]
    #[must_use]
    pub fn is_bounded_below(&self) -> bool {
        self.start.is_finite()
    }

    /// True when the upper end is finite.
    #[inline]
    #[must_use]
    pub fn is_bounded_above(&self) -> bool {
        self.end.is_finite()
    }

    /// `end - start` (infinite for an unbounded interval).
    #[inline]
    #[must_use]
    pub fn length(&self) -> f64 {
        self.end - self.start
    }

    /// Midpoint of a bounded interval.
    #[inline]
    #[must_use]
    pub fn mid(&self) -> f64 {
        0.5 * (self.start + self.end)
    }

    /// Inclusive containment test, exact (no tolerance).
    #[inline]
    #[must_use]
    pub fn contains(&self, t: f64) -> bool {
        self.start <= t && t <= self.end
    }

    /// Clamps `t` into the interval.
    #[inline]
    #[must_use]
    pub fn clamp(&self, t: f64) -> f64 {
        t.max(self.start).min(self.end)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn basics() {
        let i = Interval::new(1.0, 3.0);
        assert!(i.is_bounded());
        assert_eq!(i.length(), 2.0);
        assert_eq!(i.mid(), 2.0);
        assert!(i.contains(1.0) && i.contains(3.0) && !i.contains(3.000_000_1));
        assert_eq!(i.clamp(5.0), 3.0);
        assert!(!Interval::UNBOUNDED.is_bounded());
        assert!(Interval::new(0.0, f64::INFINITY).is_bounded_below());
        assert!(!Interval::new(0.0, f64::INFINITY).is_bounded_above());
    }
}
