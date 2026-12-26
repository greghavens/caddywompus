//! Function values and roots of the kernel's one-variable root finder.
//!
//! The root finder works on a scalar function `f(t)` (for curve-curve intersection, the
//! distance function between the curves). Every sample it takes is an [`Fval`]: the parameter,
//! the value and its first two derivatives, and a set of flags saying whether the sample is a
//! root, a tangency or a bound of the range. A [`Root`] is a found zero: the sample at it, how
//! the function enters and leaves it, and, for a coincident stretch, the sample at the far end
//! of that stretch.

/// The sample is a root of the function.
pub const FVAL_ROOT: u32 = 1;
/// The function touches zero tangentially at the sample.
pub const FVAL_TANGENT: u32 = 2;
/// The sample lies on a bound of the parameter range.
pub const FVAL_BOUND: u32 = 4;

/// One sample of the root finder's function.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fval {
    /// The parameter.
    pub t: f64,
    /// The value and its first and second derivatives.
    pub f: [f64; 3],
    /// The [`FVAL_ROOT`], [`FVAL_TANGENT`] and [`FVAL_BOUND`] flags.
    pub kind: u32,
    /// For a sample of a function along a curve, the side the curve point was evaluated
    /// from (`1` above, `-1` below, `0` neither); `0` otherwise.
    pub side: i8,
}

impl Fval {
    /// An empty sample: everything zero, no flags.
    pub fn empty() -> Self {
        Self {
            t: 0.0,
            f: [0.0; 3],
            kind: 0,
            side: 0,
        }
    }

    /// A sample with the given values.
    pub fn new(t: f64, f: f64, df: f64, ddf: f64, kind: u32) -> Self {
        Self {
            t,
            f: [f, df, ddf],
            kind,
            side: 0,
        }
    }

    /// Replaces every field.
    pub fn overwrite(&mut self, f: f64, df: f64, ddf: f64, t: f64, kind: u32) {
        self.t = t;
        self.f = [f, df, ddf];
        self.kind = kind;
    }

    /// The value (`order` 0), first derivative (`order` 1) or second derivative (any other).
    pub fn deriv(&self, order: i32) -> f64 {
        match order {
            0 => self.f[0],
            1 => self.f[1],
            _ => self.f[2],
        }
    }

    /// The first derivative.
    pub fn derivative(&self) -> f64 {
        self.f[1]
    }

    /// Whether the sample is a root.
    pub fn is_root(&self) -> bool {
        self.kind & FVAL_ROOT != 0
    }

    /// Whether the sample is a tangent root.
    pub fn is_tangent(&self) -> bool {
        self.kind & FVAL_TANGENT != 0
    }

    /// Whether the sample is at a bound of the range.
    pub fn is_bound(&self) -> bool {
        self.kind & FVAL_BOUND != 0
    }

    /// Marks the sample a root.
    pub fn set_root(&mut self) {
        self.kind |= FVAL_ROOT;
    }

    /// Marks the sample a tangent root.
    pub fn set_tangent(&mut self) {
        self.kind |= FVAL_TANGENT;
    }

    /// Marks the sample a bound.
    pub fn set_bound(&mut self) {
        self.kind |= FVAL_BOUND;
    }

    /// Sets the sample's flags.
    pub fn set_type(&mut self, kind: u32) {
        self.kind = kind;
    }

    /// The same sample one period further on: the parameter plus `period`, everything else
    /// unchanged.
    pub fn periodic_copy(&self, period: f64) -> Self {
        Self {
            t: period + self.t,
            ..*self
        }
    }
}

/// How the function crosses zero at a root, on one side of it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RootType {
    /// The function is positive on that side.
    Positive,
    /// The function is zero or negative on that side.
    NonPositive,
    /// Not yet classified.
    Unknown,
}

impl RootType {
    /// The classification of a sample beside the root: by the sign of its value, `≤ 0` counting
    /// as non-positive.
    fn of(v: &Fval) -> Self {
        if v.f[0] <= 0.0 {
            Self::NonPositive
        } else {
            Self::Positive
        }
    }
}

/// A root of the function.
#[derive(Clone, Debug, PartialEq)]
pub struct Root {
    /// How the function enters the root.
    pub entry: RootType,
    /// How the function leaves the root.
    pub leave: RootType,
    /// The sample at the root.
    pub at: Fval,
    /// For a coincident stretch starting at the root, the sample at its far end.
    pub coi_region: Option<Fval>,
}

impl Root {
    /// A root at `at`, unclassified on both sides.
    pub fn new(at: Fval, coi_region: Option<Fval>) -> Self {
        Self {
            entry: RootType::Unknown,
            leave: RootType::Unknown,
            at,
            coi_region,
        }
    }

    /// The root's parameter.
    pub fn t(&self) -> f64 {
        self.at.t
    }

    /// Classifies the entry side from a sample before the root.
    pub fn classify_entry(&mut self, before: &Fval) {
        self.entry = RootType::of(before);
    }

    /// Classifies the leaving side from a sample after the root.
    pub fn classify_leave(&mut self, after: &Fval) {
        self.leave = RootType::of(after);
    }

    /// Sets how the function enters and leaves the root.
    pub fn set_types(&mut self, entry: RootType, leave: RootType) {
        self.entry = entry;
        self.leave = leave;
    }

    /// Sets the far end of the coincident stretch starting at the root.
    pub fn set_coi_region(&mut self, end: Option<Fval>) {
        self.coi_region = end;
    }

    /// Clears the coincident stretch.
    pub fn remove_coi_region(&mut self) {
        self.coi_region = None;
    }

    /// Takes the coincident stretch's far end out of the root.
    pub fn steal_coi_region(&mut self) -> Option<Fval> {
        self.coi_region.take()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flags_accumulate() {
        let mut v = Fval::new(1.0, 0.0, 2.0, 3.0, 0);
        v.set_root();
        v.set_bound();
        assert!(v.is_root() && v.is_bound() && !v.is_tangent());
        assert_eq!(v.kind, FVAL_ROOT | FVAL_BOUND);
        assert_eq!(
            (v.deriv(0), v.deriv(1), v.deriv(2), v.deriv(7)),
            (0.0, 2.0, 3.0, 3.0)
        );
    }

    #[test]
    fn roots_classify_by_sign() {
        let mut r = Root::new(Fval::new(0.5, 0.0, 1.0, 0.0, FVAL_ROOT), None);
        assert_eq!((r.entry, r.leave), (RootType::Unknown, RootType::Unknown));
        r.classify_entry(&Fval::new(0.4, -0.1, 1.0, 0.0, 0));
        r.classify_leave(&Fval::new(0.6, 0.0, 1.0, 0.0, 0));
        assert_eq!(
            (r.entry, r.leave),
            (RootType::NonPositive, RootType::NonPositive)
        );
        r.classify_leave(&Fval::new(0.6, 0.1, 1.0, 0.0, 0));
        assert_eq!(r.leave, RootType::Positive);
        assert_eq!(r.t(), 0.5);
    }

    #[test]
    fn periodic_copy_shifts_the_parameter() {
        let v = Fval::new(0.25, 1.0, 2.0, 3.0, FVAL_TANGENT);
        let w = v.periodic_copy(std::f64::consts::TAU);
        assert_eq!(w.t, std::f64::consts::TAU + 0.25);
        assert_eq!((w.f, w.kind), (v.f, v.kind));
    }
}
