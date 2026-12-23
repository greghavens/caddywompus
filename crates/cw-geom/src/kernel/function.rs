//! The kernel's one-variable root finder: the driver shared by every function it solves.
//!
//! A [`RootFunction`] supplies the function (its samples and the tests the kernel lets each
//! kind of function override); a [`Finder`] holds the root finder's state: the roots found so
//! far, the last sample that was not a root (which classifies how the next root is entered and
//! the last root is left), and the abort code.

use super::cubic::solve_cubic;
use super::cvec::{NULL_VALUE, RESABS, RESMCH, RESNOR};
use super::fval::{FVAL_TANGENT, Fval, Root};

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

/// The largest of `values`, the first of equals, ignoring NaN (the kernel's `max_element`).
fn max_element(values: &[f64]) -> f64 {
    let mut m = f64::MIN;
    for &v in values {
        if v > m {
            m = v;
        }
    }
    m
}

/// The kernel's root in `[0, 1]` of `a·x² + 2b·x + c`. Of two roots in range it takes the
/// smaller when `d·e < 0`, else the larger; with `a` negligible, the linear root; with no root,
/// the null value (or the out-of-range 2.0 for a negligible second root).
// The negated comparisons keep the kernel's NaN branches.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn unit_quadratic_root(a: f64, b: f64, c: f64, d: f64, e: f64) -> f64 {
    if !(a.abs() > RESNOR) {
        return if b.abs() > RESNOR {
            c * -0.5 / b
        } else {
            NULL_VALUE
        };
    }
    let disc = b * b - a * c;
    if disc <= 0.0 {
        return NULL_VALUE;
    }
    let mut r = disc.sqrt();
    if !(0.0 > b) {
        r = -r;
    }
    let q = r - b;
    let x1 = q / a;
    let x2 = if q.abs() > RESNOR { c / q } else { 2.0 };
    if 0.0 > x1 || x1 > 1.0 {
        return x2;
    }
    if 0.0 > x2 || x2 > 1.0 {
        return x1;
    }
    if 0.0 > d * e {
        // `minsd`: the second operand on equality or NaN.
        if x1 < x2 { x1 } else { x2 }
    } else if x2 > x1 {
        x2
    } else {
        x1
    }
}

/// Where, as a fraction of `[a, b]`, the quintic Hermite fit to the two samples has the
/// extremum that the kernel steps to when searching for a root of a monotonic stretch; the
/// null value if there is none.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub(crate) fn monotonic_estimate(a: &Fval, b: &Fval) -> f64 {
    let h = b.t - a.t;
    let df = b.f[0] - a.f[0];
    let sb = h * b.f[1];
    let sa = h * a.f[1];
    let h2 = h * h;
    let cb = h2 * b.f[2];
    let ca = h2 * a.f[2];
    let dif = sb - sa;
    let sum = sb + sa;
    let cdif = cb - ca;
    let csum = cb + ca;
    let m = max_element(&[
        1.0,
        a.f[0].abs(),
        b.f[0].abs(),
        sa.abs(),
        sb.abs(),
        ca.abs(),
        cb.abs(),
    ]);
    if !(ca.abs() > RESNOR) {
        if !(cb.abs() > RESNOR) {
            let den = df * 20.0 - sum * 10.0;
            return if den.abs() > RESNOR {
                dif / den + 0.5
            } else {
                NULL_VALUE
            };
        }
        let qa = (df * 120.0 - sum * 60.0) + cdif * 10.0;
        let qb = ((((sum * 45.0 - df * 90.0) - dif * 3.0) - cdif * 7.5) + csum * 1.5);
        let qc = ((((df * 60.0 - sum * 30.0) + dif * 6.0) + cdif * 6.0) - csum * 3.0);
        return unit_quadratic_root(qa, qb, qc, sum, cb);
    }
    let lin = df * 120.0 - sum * 60.0;
    if !(b.f[2].abs() > (m * RESNOR).abs()) {
        let qa = lin - ca * 10.0;
        let qb = ((sum * 15.0 - df * 30.0) - dif * 3.0) + ca * 4.0;
        return unit_quadratic_root(qa, qb, -ca, sum, ca);
    }
    let c4 = cdif * 10.0 + lin;
    let c3 = (((sum * 90.0 - df * 180.0) - dif * 6.0) - cdif * 15.0) + csum * 3.0;
    let c2 = (((df * 60.0 - sum * 30.0) + dif * 6.0) + cdif * 6.0) - csum * 3.0;
    let c1 = ca;
    let mut roots = [0.0; 3];
    let n;
    if c4.abs() > (max_element(&[1.0, c3.abs()]) * RESNOR).abs() {
        n = solve_cubic(&mut roots, c3 / c4, c2 / c4, c1 / c4);
    } else if c3.abs() > (max_element(&[1.0, c2.abs()]) * RESNOR).abs() {
        let disc = c2 * c2 - c3 * 4.0 * c1;
        if disc > -RESNOR {
            let s = if 0.0 >= disc { 0.0 } else { disc.sqrt() };
            let q = if c2 > 0.0 {
                (s + c2) * -0.5
            } else {
                (s - c2) * 0.5
            };
            roots[0] = q / c3;
            roots[1] = if roots[0].abs() > RESMCH {
                c1 / (roots[0] * c3)
            } else {
                c1 / (c3 * RESMCH)
            };
            n = 2;
        } else {
            n = 0;
        }
    } else if c2.abs() > (max_element(&[1.0, ca.abs()]) * RESNOR).abs() {
        roots[0] = -c1 / c2;
        n = 1;
    } else {
        n = 0;
    }
    let mut valid = 0;
    for r in roots.iter_mut().take(n) {
        if RESNOR > *r || *r > 1.0 - RESNOR {
            *r = NULL_VALUE;
        } else {
            valid += 1;
        }
    }
    if valid == 1 {
        return if roots[0] != NULL_VALUE {
            roots[0]
        } else if roots[1] != NULL_VALUE {
            roots[1]
        } else {
            roots[2]
        };
    }
    let slope = if a.kind & FVAL_TANGENT != 0 {
        b.f[1]
    } else if b.kind & FVAL_TANGENT != 0 {
        a.f[1]
    } else if b.f[1].abs() > a.f[1].abs() {
        b.f[1]
    } else {
        a.f[1]
    };
    let mut found = NULL_VALUE;
    for &x in roots.iter().take(n) {
        if x == NULL_VALUE {
            continue;
        }
        let x2 = x * x;
        let x3 = x2 * x;
        let x4 = x2 * x2;
        let mut g = (((1.0 - x2 * 18.0) + x3 * 32.0) - x4 * 15.0) * sa;
        g += ((x2 * 30.0 - x3 * 60.0) + x4 * 30.0) * df;
        g += ((x3 * 28.0 - x2 * 12.0) - x4 * 15.0) * sb;
        let ga = ((((x + x) - x2 * 9.0) + x3 * 12.0) - x4 * 5.0) * 0.5 * ca;
        let gb = (((x2 * 3.0 - x3 * 8.0) + x4 * 5.0) * 0.5) * cb;
        g += ga;
        g += gb;
        if (g > 0.0) != (slope > 0.0) {
            if g.abs() > RESNOR {
                return x;
            }
            found = x;
        }
    }
    found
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
    fn monotonic_estimates() {
        // Without curvature the estimate is the cubic fit's inflexion.
        let a = Fval::new(0.0, -1.0, 1.0, 0.0, 0);
        let b = Fval::new(1.0, 2.0, 1.0, 0.0, 0);
        assert_eq!(monotonic_estimate(&a, &b), 0.5);
        // The quadratic helper picks the root in range.
        assert_eq!(unit_quadratic_root(1.0, -0.5, 0.0, 1.0, 1.0), 1.0);
        assert_eq!(unit_quadratic_root(0.0, 1.0, -1.0, 1.0, 1.0), 0.5);
        assert_eq!(unit_quadratic_root(1.0, 0.0, 1.0, 1.0, 1.0), NULL_VALUE);
        // With curvature at both ends, the stationary point of the fit lies inside.
        let c = Fval::new(0.0, 1.0, -3.0, 2.0, 0);
        let d = Fval::new(2.0, 0.5, 0.5, 2.0, 0);
        let x = monotonic_estimate(&c, &d);
        assert!(x > 0.0 && x < 1.0, "{x}");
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
