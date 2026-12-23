//! The kernel's one-variable root finder: the driver shared by every function it solves.
//!
//! A [`RootFunction`] supplies the function (its samples and the tests the kernel lets each
//! kind of function override); a [`Finder`] holds the root finder's state: the roots found so
//! far, the last sample that was not a root (which classifies how the next root is entered and
//! the last root is left), and the abort code.

use super::cvec::{NULL_VALUE, RESABS, RESMCH};
use super::fval::{Fval, Root};

/// The functions the root finder solves. The default methods are the kernel's base versions.
pub(crate) trait RootFunction {
    /// The root finder's zero tolerance on the function value.
    fn epsilon(&self) -> f64;

    /// The sample at `t`, or `None` where the function cannot be evaluated. `side` is the
    /// kernel's evaluation side code.
    fn fval(&mut self, t: f64, side: i32) -> Option<Fval>;

    /// Called before the search of `[lo, hi]`.
    fn prepare_interval(&mut self, _lo: &Fval, _hi: &Fval) {}

    /// Whether the sample is a root: its value lies strictly within `epsilon` of zero.
    fn zero(&self, v: &Fval) -> bool {
        v.f[0] < self.epsilon() && -self.epsilon() < v.f[0]
    }

    /// Whether the function is flat at the sample: its derivative lies strictly within the
    /// absolute resolution of zero.
    fn flat(&self, v: &Fval) -> bool {
        v.f[1] < RESABS && -RESABS < v.f[1]
    }

    /// Whether the whole of `[lo, hi]` is one coincident stretch.
    fn coincident_region(&mut self, _lo: &Fval, _hi: &Fval) -> bool {
        false
    }

    /// Whether two samples are the same.
    fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool;

    /// Whether the function behaves like a cubic between the samples, so that no further
    /// root can hide between them.
    fn cubic_like(&self, a: &Fval, b: &Fval) -> bool {
        cubic_like(a, b, self.epsilon())
    }

    /// Whether root `a` comes before root `b`.
    fn in_order(&self, a: &Root, b: &Root) -> bool {
        a.at.t <= b.at.t
    }

    /// Makes the root at `at`, with `coi_end` the far end of a coincident stretch.
    fn new_root(&mut self, at: Fval, coi_end: Option<Fval>) -> Root {
        Root::new(at, coi_end)
    }
}

/// The kernel's base `cubic_like` test, with `epsilon` the function's zero tolerance.
pub(crate) fn cubic_like(a: &Fval, b: &Fval, epsilon: f64) -> bool {
    let d2a = a.f[2];
    let dt = b.t - a.t;
    if (d2a == NULL_VALUE && b.f[2] == NULL_VALUE) || dt < RESMCH {
        return true;
    }
    let p = (b.f[1] - a.f[1]) * dt;
    let q = (b.f[0] - a.f[0]) * 6.0 - (a.f[1] + b.f[1]) * dt * 3.0;
    if d2a != NULL_VALUE {
        let mut lim = ((p + q) / (dt * dt)).abs() * 10.0;
        if lim <= epsilon {
            lim = epsilon;
        }
        if lim <= d2a.abs() {
            return false;
        }
    }
    if b.f[2] != NULL_VALUE {
        let mut lim = ((p - q) / (dt * dt)).abs() * 10.0;
        if lim <= epsilon {
            lim = epsilon;
        }
        if lim <= b.f[2].abs() {
            return false;
        }
    }
    true
}

/// The root finder's state.
#[derive(Clone, Debug, Default)]
pub(crate) struct Finder {
    /// Every root found, in the order the kernel links them.
    pub roots: Vec<Root>,
    /// The first root added by the current search.
    pub first_new: Option<usize>,
    /// The last sample that was not a root, not yet used to classify a root's entry.
    pub pending: Option<Fval>,
    /// A sample at which the next search is split in two.
    pub split: Option<Fval>,
    /// Stop at the first root.
    pub existence_only: bool,
    /// The abort code; 0 while the search runs.
    pub abort: i32,
    /// How many searches were started.
    pub calls: i32,
}

impl Finder {
    /// Adds the root `f.new_root(at, coi_end)` at the end of the list. The pending sample, if
    /// any, classifies how the root is entered and is then dropped.
    pub(crate) fn store_root<F: RootFunction + ?Sized>(
        &mut self,
        f: &mut F,
        at: Fval,
        coi_end: Option<Fval>,
    ) {
        let mut r = f.new_root(at, coi_end);
        if let Some(p) = self.pending.take() {
            r.classify_entry(&p);
        }
        self.roots.push(r);
        if self.first_new.is_none() {
            self.first_new = Some(self.roots.len() - 1);
        }
    }

    /// Records `v`, a sample that is not a root. Once the search has found a root, the sample
    /// classifies how the last root is left.
    pub(crate) fn store_non_zero_fval(&mut self, v: Fval) {
        self.pending = Some(v);
        if let (Some(_), Some(last)) = (self.first_new, self.roots.last_mut()) {
            last.classify_leave(&v);
        }
    }

    /// Inserts `r` after the root at `after`, or at the head of the list.
    pub(crate) fn add_root(&mut self, after: Option<usize>, r: Root) {
        match after {
            None => self.roots.insert(0, r),
            Some(i) => self.roots.insert(i + 1, r),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Line {
        a: f64,
    }

    impl RootFunction for Line {
        fn epsilon(&self) -> f64 {
            1e-10
        }
        fn fval(&mut self, t: f64, _side: i32) -> Option<Fval> {
            Some(Fval::new(t, t - self.a, 1.0, 0.0, 0))
        }
        fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool {
            a.t == b.t
        }
    }

    #[test]
    fn the_base_tests() {
        let l = Line { a: 0.0 };
        assert!(l.zero(&Fval::new(0.0, 5e-11, 1.0, 0.0, 0)));
        assert!(!l.zero(&Fval::new(0.0, 1e-10, 1.0, 0.0, 0)));
        assert!(l.flat(&Fval::new(0.0, 1.0, 5e-7, 0.0, 0)));
        assert!(!l.flat(&Fval::new(0.0, 1.0, -1e-6, 0.0, 0)));
        // A straight line is cubic-like; a sample whose curvature dwarfs the chord's is not.
        let a = Fval::new(0.0, -1.0, 1.0, 0.0, 0);
        let b = Fval::new(2.0, 1.0, 1.0, 0.0, 0);
        assert!(cubic_like(&a, &b, 1e-10));
        let c = Fval::new(0.0, -1.0, 1.0, 50.0, 0);
        assert!(!cubic_like(&c, &b, 1e-10));
    }

    #[test]
    fn roots_are_classified_by_their_neighbours() {
        let mut l = Line { a: 0.5 };
        let mut s = Finder::default();
        s.store_non_zero_fval(Fval::new(0.0, -0.5, 1.0, 0.0, 0));
        s.store_root(&mut l, Fval::new(0.5, 0.0, 1.0, 0.0, 1), None);
        s.store_non_zero_fval(Fval::new(1.0, 0.5, 1.0, 0.0, 0));
        let r = &s.roots[0];
        assert_eq!(r.entry, super::super::fval::RootType::NonPositive);
        assert_eq!(r.leave, super::super::fval::RootType::Positive);
        assert_eq!(s.first_new, Some(0));
    }
}
