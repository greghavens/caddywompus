//! The kernel's one-variable root finder: the driver shared by every function it solves.
//!
//! A [`RootFunction`] supplies the function (its samples and the tests the kernel lets each
//! kind of function override); a [`Finder`] holds the root finder's state: the roots found so
//! far, the last sample that was not a root (which classifies how the next root is entered and
//! the last root is left), and the abort code.

use super::cubic::solve_cubic;
use super::cvec::{NULL_VALUE, RESABS, RESMCH, RESNOR};
use super::fval::{FVAL_BOUND, FVAL_ROOT, FVAL_TANGENT, Fval, Root, RootType};

/// The functions the root finder solves. The default methods are the kernel's base versions.
pub(crate) trait RootFunction {
    /// The root finder's state, which the function shares with the driver (its samples can
    /// set the abort code).
    fn state(&mut self) -> &mut Finder;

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

    /// Whether a bound root is preferred over a plain root at the same place when two
    /// roots are merged (the kernel's base answer is yes).
    fn prefer_bound(&self, _a: &Root, _b: &Root) -> bool {
        true
    }

    /// Whether the coincident stretch at `coi` absorbs the root `other` when the two are
    /// merged (the kernel's base answer is yes).
    fn coi_absorbs(&self, _coi: &Root, _other: &Root) -> bool {
        true
    }

    /// The function's period, or null when it is not periodic (the kernel's base answer).
    fn period(&mut self) -> f64 {
        NULL_VALUE
    }

    /// Whether the roots at `a` and `b` must not be merged, with the kernel's merge code
    /// (0 for the base, which merges everything).
    fn unmergeable(&mut self, _a: usize, _b: usize) -> Option<u32> {
        None
    }

    /// A copy of `r` one period on (the kernel's base periodic copy of a root).
    fn periodic_copy(&mut self, r: &Root) -> Root {
        let p = self.period();
        let mut c = self.new_root(r.at.periodic_copy(p), None);
        if let Some(coi) = &r.coi_region {
            c.coi_region = Some(coi.periodic_copy(p));
        }
        c.entry = r.entry;
        c.leave = r.leave;
        c
    }

    /// Merges the root at `i` in the finder's list with the one after it, whose leaving
    /// side was not classified; returns the index the merge walk continues from.
    fn merge_roots(&mut self, i: usize) -> usize {
        merge_roots(self, i)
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
        let qb = (((sum * 45.0 - df * 90.0) - dif * 3.0) - cdif * 7.5) + csum * 1.5;
        let qc = (((df * 60.0 - sum * 30.0) + dif * 6.0) + cdif * 6.0) - csum * 3.0;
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
#[derive(Clone, Debug)]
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
    /// The step a crawl starts from where the function gives no better one; null until set.
    pub step_hint: f64,
    /// Cleared while a crawl runs and set again after it; set by a new function and by a strip.
    pub fresh: bool,
    /// Whether a crawl keeps its last sample that is not a root as the next split sample.
    pub keep_split: bool,
}

impl Default for Finder {
    fn default() -> Self {
        Self {
            roots: Vec::new(),
            first_new: None,
            pending: None,
            split: None,
            existence_only: false,
            abort: 0,
            calls: 0,
            step_hint: NULL_VALUE,
            fresh: true,
            keep_split: false,
        }
    }
}

/// Adds the root `f.new_root(at, coi_end)` at the end of the list. The pending sample, if
/// any, classifies how the root is entered and is then dropped.
pub(crate) fn store_root<F: RootFunction + ?Sized>(f: &mut F, at: Fval, coi_end: Option<Fval>) {
    let mut r = f.new_root(at, coi_end);
    let s = f.state();
    if let Some(p) = s.pending.take() {
        r.classify_entry(&p);
    }
    s.roots.push(r);
    if s.first_new.is_none() {
        s.first_new = Some(s.roots.len() - 1);
    }
}

impl Finder {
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

/// A sample taken by the driver, with the kernel's evaluation side code `0x55`.
fn sample<F: RootFunction + ?Sized>(f: &mut F, t: f64) -> Option<Fval> {
    f.fval(t, 0x55)
}

/// The kernel's `|a − b| ≤ resabs`.
fn near(a: f64, b: f64) -> bool {
    RESABS >= (a - b).abs()
}

/// The kernel's `|a| > |resnor·b|`.
fn big(a: f64, b: f64) -> bool {
    a.abs() > (RESNOR * b).abs()
}

/// The slope the monotonic search follows: the steeper end's, or the other end's where one
/// end is a tangency.
fn search_slope(a: &Fval, b: &Fval) -> f64 {
    if a.kind & FVAL_TANGENT != 0 {
        b.f[1]
    } else if b.kind & FVAL_TANGENT != 0 {
        a.f[1]
    } else if b.f[1].abs() > a.f[1].abs() {
        b.f[1]
    } else {
        a.f[1]
    }
}

/// Whether a sample's slope runs against the search slope.
fn against(d1: f64, slope: f64) -> bool {
    if 0.0 > d1 { slope > 0.0 } else { 0.0 > slope }
}

/// The kernel's search for a sample between `a` and `b` where the function turns back, so
/// that a root may lie on either side of it; `None` where the stretch is monotonic. `count`
/// limits the refinements (5 when absent); `depth` limits the flat-ends recursion.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub(crate) fn monotonic<F: RootFunction + ?Sized>(
    f: &mut F,
    a: &Fval,
    b: &Fval,
    count: Option<i32>,
    depth: i32,
) -> Option<Fval> {
    if a.f[1] == NULL_VALUE || b.f[1] == NULL_VALUE {
        return None;
    }
    if (a.f[1] > 0.0) != (b.f[1] > 0.0)
        && ((a.kind & FVAL_TANGENT != 0 && a.f[1].abs() > 0.01)
            || (b.kind & FVAL_TANGENT != 0 && b.f[1].abs() > 0.01))
    {
        return None;
    }
    if f.flat(a) && f.flat(b) {
        return monotonic_flat_ends(f, a, b, b.f[0] - a.f[0], depth);
    }
    let x = if a.f[2] == NULL_VALUE || b.f[2] == NULL_VALUE {
        let h = b.t - a.t;
        let sa = h * a.f[1];
        let sb = h * b.f[1];
        let den = (sb + sa) * 6.0 + (a.f[0] - b.f[0]) * 12.0;
        let m = max_element(&[a.f[0].abs(), b.f[0].abs(), 1.0]);
        if den.abs() > (RESNOR * m).abs() {
            (sa - sb) / den + 0.5
        } else {
            NULL_VALUE
        }
    } else {
        monotonic_estimate(a, b)
    };
    if x == NULL_VALUE || RESNOR > x || x > 1.0 - RESNOR {
        return None;
    }
    let mid = sample(f, (b.t - a.t) * x + a.t);
    if f.state().abort != 0 {
        f.state().abort = 0;
        return None;
    }
    let mid = mid?;
    if mid.f[1] == NULL_VALUE {
        return None;
    }
    let slope = search_slope(a, b);
    if against(mid.f[1], slope) {
        if a.kind & FVAL_TANGENT != 0 && f.fvals_equal(a, &mid) {
            return None;
        }
        if b.kind & FVAL_TANGENT != 0 && f.fvals_equal(&mid, b) {
            return None;
        }
        return Some(mid);
    }
    if f.fvals_equal(a, &mid) || f.fvals_equal(&mid, b) {
        return None;
    }
    let mut flagged = false;
    let mut step;
    if mid.f[0] > a.f[0] + RESNOR && mid.f[0] > RESNOR + b.f[0] {
        step = slope;
        flagged = true;
    } else if a.f[0] - RESNOR > mid.f[0] && b.f[0] - RESNOR > mid.f[0] {
        step = -slope;
        flagged = true;
    } else {
        let mut d2 = mid.f[2];
        if d2 == NULL_VALUE {
            let p = mid.t - a.t;
            let q = mid.t - b.t;
            let r = q - p;
            let r2 = r * r;
            let p2 = p * p;
            let q2 = q * q;
            let r3 = r2 * r;
            let mut e = (((r * 3.0 - (p + p)) * q2) / (r3 * p2)) * a.f[0];
            e += (q2 / (r2 * p)) * a.f[1];
            e += ((p * -10.0 * q - r2 * 3.0) / (q2 * p2)) * mid.f[0];
            e += (((q + p) + (q + p)) / (q * p)) * mid.f[1];
            e += ((((q + q) + r * 3.0) * p2) / (r3 * q2)) * b.f[0];
            e += (p2 / (r2 * q)) * b.f[1];
            d2 = e + e;
        }
        if !(RESNOR < d2.abs()) {
            return None;
        }
        step = -mid.f[1] / d2;
        if 0.0 > step {
            if (a.t - mid.t) > step {
                return None;
            }
        } else if step > (b.t - mid.t) {
            return None;
        }
    }
    let cnt = count.unwrap_or(5);
    let frac = f64::from(6 - cnt) * 0.1;
    let bound = if x > frac && (1.0 - frac) > x {
        mid
    } else {
        let tf = if x > 0.5 { 1.0 - frac } else { frac };
        let bnd = match sample(f, (b.t - a.t) * tf + a.t) {
            None => mid,
            Some(m2) => {
                if against(m2.f[1], slope) {
                    return Some(m2);
                }
                m2
            }
        };
        let mut d = bnd.f[2];
        if d == 0.0 {
            d = 1.0;
        }
        step = -bnd.f[1] / d;
        bnd
    };
    if cnt < 0 {
        return None;
    }
    let left = cnt - 1;
    if 0.0 > step {
        if !flagged && f.flat(a) && a.f[2] != NULL_VALUE && a.f[2] * slope > 0.0 {
            let q = (b.t - a.t) * 0.5;
            let v = ((q * 0.5) * q) * a.f[2] + a.f[0];
            let go = if slope > 0.0 { v > b.f[0] } else { b.f[0] > v };
            if !go {
                return None;
            }
        }
        monotonic(f, a, &bound, Some(left), depth)
    } else {
        if !flagged && f.flat(b) && b.f[2] != NULL_VALUE && 0.0 > b.f[2] * slope {
            let q = (b.t - a.t) * 0.5;
            let v = ((q * 0.5) * q) * b.f[2] + b.f[0];
            let go = if 0.0 > slope { v > a.f[0] } else { a.f[0] > v };
            if !go {
                return None;
            }
        }
        monotonic(f, &bound, b, Some(left), depth)
    }
}

/// The kernel's evaluation side codes: from the right of the parameter, from the left, or
/// either.
const SIDE_RIGHT: i32 = 0x52;
const SIDE_LEFT: i32 = 0x4c;
const SIDE_ANY: i32 = 0x55;

/// The kernel's root of the function between `a` and `b`, whose values have opposite signs
/// (or one is zero): Halley-like quadratic steps, Newton steps, secant steps and bisection,
/// switching between them as each makes or fails to make progress. `None` when a sample
/// aborts the search.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub(crate) fn get_root<F: RootFunction + ?Sized>(f: &mut F, a: &Fval, b: &Fval) -> Option<Fval> {
    let tol = RESNOR;
    let mut cur = if a.f[0].abs() > b.f[0].abs() { *b } else { *a };
    let (mut lo_t, mut flo) = (a.t, a.f[0]);
    let (mut hi_t, mut fhi) = (b.t, b.f[0]);
    let lo_lim = a.t + tol;
    let hi_lim = b.t - tol;
    let biggest = if b.f[0].abs() > a.f[0].abs() {
        b.f[0].abs()
    } else {
        a.f[0].abs()
    };
    let mut mode = 3;
    if cur.f[0].abs() > biggest * 0.9 {
        mode = 1;
    }
    let mut step = 0.0;
    let mut stalls = 0;
    let mut x = cur.t;
    let mut fv = cur.f[0];
    let side_of = |t: f64| {
        if lo_lim > t {
            SIDE_RIGHT
        } else if t > hi_lim {
            SIDE_LEFT
        } else {
            SIDE_ANY
        }
    };
    let mut iter = 0;
    loop {
        if fv == 0.0 {
            break;
        }
        let d1 = cur.f[1];
        let t0 = x;
        // Each arm sets `x` to the next parameter and leaves the loop, or ends the search.
        let mut accept = false;
        if mode == 3 {
            let d2 = cur.f[2];
            if d2 == NULL_VALUE || d2 == 0.0 {
                mode = 0;
            } else {
                let tf = fv + fv;
                let disc = d1 * d1 - tf * d2;
                if !(0.0 < disc) {
                    if d1.abs() > (d2 * tol).abs() {
                        step = d1 / d2;
                    } else {
                        mode = 2;
                    }
                } else if disc > tol || d1.abs() > (d2 * tol).abs() {
                    let sq = disc.sqrt();
                    let den = if d1 > 0.0 { sq + d1 } else { d1 - sq };
                    step = tf / den;
                } else {
                    let sq = disc.sqrt();
                    step = if 0.0 > d1 {
                        (sq + d1) / d2
                    } else {
                        (d1 - sq) / d2
                    };
                }
                if mode == 3 {
                    x = t0 - step;
                    if lo_t < x && x < hi_t {
                        accept = true;
                    } else {
                        if x == t0 {
                            break;
                        }
                        if disc > 0.0 {
                            let sq = disc.sqrt();
                            let den = if d1 > 0.0 { sq + d1 } else { d1 - sq };
                            step = den / d2;
                            x = t0 - step;
                            if lo_t < x && x < hi_t {
                                accept = true;
                            }
                        }
                        if !accept {
                            mode = 0;
                        }
                    }
                }
            }
        }
        if !accept && mode == 0 {
            if d1 == NULL_VALUE {
                mode = 1;
            } else if d1 == 0.0 {
                mode = 2;
            } else {
                step = fv / d1;
                // From wherever the quadratic step left the parameter.
                x -= step;
                if lo_t < x && x < hi_t {
                    accept = true;
                } else if 0.0 > (fhi - flo) * d1 {
                    mode = 2;
                } else {
                    mode = 1;
                }
            }
        }
        if !accept && mode == 1 {
            let dt = hi_t - lo_t;
            let df = fhi - flo;
            if cur.t == lo_t {
                step = (dt * flo) / df;
                x = lo_t - step;
                accept = x < hi_t;
            } else {
                step = (dt * fhi) / df;
                x = hi_t - step;
                accept = lo_t < x;
            }
            if !accept {
                mode = 2;
            }
        } else if !accept && mode == 5 {
            x -= step;
            step += step;
            if lo_t > x || x > hi_t {
                mode = 2;
            } else {
                accept = true;
            }
        }
        if !accept && mode == 2 {
            step = (lo_t - hi_t) * 0.5;
            x = lo_t - step;
        }
        if x == t0 {
            break;
        }
        let new = f.fval(x, side_of(x));
        if f.state().abort != 0 {
            return None;
        }
        let new = new?;
        let fn_ = new.f[0];
        if !(step.abs() > tol) {
            if fn_.abs() > fv.abs() {
                let back = f.fval(t0, side_of(t0));
                if f.state().abort == 0 {
                    let mut r = back?;
                    r.set_root();
                    return Some(r);
                }
                f.state().abort = 0;
                let again = f.fval(x, side_of(x));
                if f.state().abort != 0 {
                    return None;
                }
                let mut r = again?;
                r.set_root();
                return Some(r);
            }
            cur = new;
            break;
        }
        let prod = fn_ * fv;
        let stalled =
            prod > 0.0 && (d1 == NULL_VALUE || new.f[1] == NULL_VALUE || new.f[1] * d1 > 0.0);
        let mut to_bracket = false;
        if stalled {
            stalls += 1;
            if stalls >= 6 && mode != 2 {
                mode = 5;
                to_bracket = true;
            }
        } else {
            stalls = 0;
        }
        if !to_bracket {
            mode = match mode {
                0 => {
                    if stalled && fn_.abs() > fv.abs() * 0.75 {
                        1
                    } else {
                        3
                    }
                }
                1 => {
                    if stalled && fn_.abs() > fv.abs() * 0.3 {
                        2
                    } else {
                        3
                    }
                }
                2 => 3,
                5 => {
                    if stalled {
                        5
                    } else if 0.0 > prod {
                        1
                    } else {
                        2
                    }
                }
                m => m,
            };
        }
        if fn_ * flo > 0.0 {
            lo_t = x;
            flo = fn_;
        } else {
            hi_t = x;
            fhi = fn_;
        }
        cur = new;
        fv = fn_;
        iter += 1;
        if iter >= 100 {
            break;
        }
    }
    cur.set_root();
    Some(cur)
}

/// The kernel's search for where the function's derivative vanishes between `a` and `b`,
/// whose derivatives have opposite signs: steps from the quadratic or cubic fit of the
/// derivative, secant steps on the derivative and bisection. With `direction` set, a sample
/// that crosses zero towards the side the stretch does not lie on ends the search at once.
/// The result is marked a tangency, unless the search ended on such a crossing.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub(crate) fn extreme<F: RootFunction + ?Sized>(
    f: &mut F,
    a: &Fval,
    b: &Fval,
    direction: bool,
) -> Option<Fval> {
    let (mut x0, mut f0, mut g0, mut x1, mut f1, mut g1);
    let start = if a.f[1].abs() > b.f[1].abs() {
        (x0, f0, g0, x1, f1, g1) = (b.t, b.f[0], b.f[1], a.t, a.f[0], a.f[1]);
        *b
    } else {
        (x0, f0, g0, x1, f1, g1) = (a.t, a.f[0], a.f[1], b.t, b.f[0], b.f[1]);
        *a
    };
    let lo_lim = RESNOR + a.t;
    let hi_lim = b.t - RESNOR;
    let eps = f.epsilon();
    let (mut up, mut down) = (false, false);
    if direction {
        if f0 > eps && f1 > eps {
            up = true;
        } else if -eps > f0 && -eps > f1 {
            down = true;
        }
    }
    let mut mode = 4;
    if a.f[2] != NULL_VALUE
        && !(a.f[2].abs() > (RESNOR * a.f[1]).abs())
        && b.f[2] != NULL_VALUE
        && !big(b.f[2], b.f[1])
    {
        mode = 6;
    }
    let mut best: Option<Fval> = None;
    let mut stall = 0;
    let mut cur = start;
    let mut iter = 0;
    let finish = |r: Option<Fval>, best: Option<Fval>| -> Option<Fval> {
        let mut r = r?;
        if let Some(bst) = best
            && r.f[1] != NULL_VALUE
            && bst.t != r.t
            && r.f[1].abs() > bst.f[1].abs()
        {
            r = bst;
        }
        r.set_tangent();
        Some(r)
    };
    loop {
        if g0 == 0.0 {
            return finish(Some(cur), best);
        }
        let dx = x1 - x0;
        let mut w = 0.5;
        if mode == 6 {
            let q = (g0 - g1) * dx;
            if RESMCH > q.abs() {
                mode = 4;
            } else {
                w = ((f1 - f0) - dx * g1) / q;
                if 0.0 > w || w > 1.0 {
                    mode = 4;
                    w = 0.5;
                }
            }
        }
        if mode == 4 {
            let pa = dx * g0;
            let pb = dx * g1;
            let c = (pa + pb) * 3.0 + (f0 - f1) * 6.0;
            if !(c.abs() > RESNOR) {
                mode = 1;
            } else {
                let mut d = (c - pa) - pb;
                d *= d;
                d -= pa * 4.0 * pb;
                let mut sq = if d > 0.0 { d.sqrt() } else { 0.0 };
                if 0.0 > pb {
                    sq = -sq;
                }
                let e = (c + pa) - pb;
                w = if e * sq > 0.0 {
                    ((e + sq) * 0.5) / c
                } else {
                    (pa + pa) / (e - sq)
                };
                if 0.0 > w || w > 1.0 {
                    mode = 1;
                    w = 0.5;
                }
            }
        }
        if mode == 1 {
            let den = g0 - g1;
            if den == 0.0 {
                w = 0.5;
            } else {
                w = g0 / den;
                if 0.0 > w || w > 1.0 {
                    mode = 2;
                    w = 0.5;
                }
            }
        }
        let st = dx * w;
        let t = st + x0;
        if t == cur.t {
            return finish(Some(cur), best);
        }
        let side = if lo_lim > t {
            SIDE_RIGHT
        } else if t > hi_lim {
            SIDE_LEFT
        } else {
            SIDE_ANY
        };
        let new = f.fval(t, side);
        if f.state().abort != 0 {
            return None;
        }
        let new = new?;
        if new.f[1] == NULL_VALUE {
            return finish(Some(new), best);
        }
        if !(st.abs() > RESNOR) {
            return finish(Some(new), best);
        }
        if (down && new.f[0] > eps) || (up && -eps > new.f[0]) {
            return Some(new);
        }
        if (down && new.f[0] > -eps) || (up && eps > new.f[0]) {
            best = Some(new);
        }
        let sgn = (f1 - f0) * g0 * st;
        let r = if sgn > 0.0 { g1 } else { g0 };
        if new.f[1].abs() > r.abs() * 0.2 {
            stall += 1;
        } else {
            stall = 0;
        }
        if mode == 2 || mode == 6 || (mode == 1 && iter % 3 == 0) {
            mode = 4;
            stall = 0;
        } else if stall == 2 {
            mode = if mode == 1 || iter % 4 == 0 { 2 } else { 1 };
            stall = 0;
        } else if iter > 30 && iter % 5 == 0 {
            mode = 2;
        }
        let (fn_, g) = (new.f[0], new.f[1]);
        if 0.0 > g * g0 {
            if g0.abs() > g.abs() {
                (x1, f1, g1) = (x0, f0, g0);
                (x0, f0, g0) = (t, fn_, g);
                best = Some(new);
            } else {
                (x1, f1, g1) = (t, fn_, g);
            }
        } else if g.abs() > g1.abs() {
            (x0, f0, g0) = (x1, f1, g1);
            (x1, f1, g1) = (t, fn_, g);
        } else {
            (x0, f0, g0) = (t, fn_, g);
        }
        cur = new;
        iter += 1;
        if iter >= 100 {
            return finish(Some(cur), best);
        }
    }
}

/// Whether the function's quadratic from the root sample `r` changes sign towards `x`
/// differently from `x`'s own value: a crossing the root search would otherwise miss.
fn crossing(x: &Fval, r: &Fval) -> bool {
    if x.f[2] == NULL_VALUE && r.f[2] == NULL_VALUE {
        return false;
    }
    let h = x.t - r.t;
    if RESMCH > h.abs() {
        return false;
    }
    let v = ((r.f[2] * 0.5) * h) * h + h * r.f[1];
    let sv = if 0.0 > v { -1.0 } else { 1.0 };
    let sx = if 0.0 > x.f[0] { -1.0 } else { 1.0 };
    sv != sx
}

/// Searches `[a, b]`, where the function's derivative changes sign, through the point where
/// the derivative vanishes.
pub(crate) fn process_extreme<F: RootFunction + ?Sized>(
    f: &mut F,
    a: &Fval,
    b: &Fval,
    count: &mut i32,
) {
    let old = *count;
    *count -= 1;
    if old < 0 {
        return;
    }
    let e = extreme(f, a, b, true);
    if f.state().abort != 0 {
        return;
    }
    let Some(e) = e else { return };
    if f.fvals_equal(a, b) {
        if f.zero(&e) {
            store_root(f, e, None);
        }
        return;
    }
    if f.zero(&e) {
        process_monotonic(f, a, &e, count);
        store_root(f, e, None);
        process_monotonic(f, &e, b, count);
        return;
    }
    if a.f[0] * e.f[0] >= 0.0 {
        process_monotonic(f, a, &e, count);
    } else {
        process_root(f, a, &e, count);
    }
    f.state().store_non_zero_fval(e);
    if b.f[0] * e.f[0] >= 0.0 {
        process_monotonic(f, &e, b, count);
    } else {
        process_root(f, &e, b, count);
    }
}

/// Searches `[a, b]`, where the function is monotonic, splitting it where its derivative
/// would change sign.
pub(crate) fn process_monotonic<F: RootFunction + ?Sized>(
    f: &mut F,
    a: &Fval,
    b: &Fval,
    count: &mut i32,
) {
    let old = *count;
    *count -= 1;
    if old < 0 || f.fvals_equal(a, b) {
        return;
    }
    let m = monotonic(f, a, b, None, 0);
    if f.state().abort != 0 {
        return;
    }
    let Some(m) = m else { return };
    if a.kind & FVAL_ROOT != 0 {
        process_extreme(f, a, &m, count);
    } else {
        process_interval(f, a, &m, count, false);
    }
    if f.zero(&m) {
        store_root(f, m, None);
    } else {
        f.state().store_non_zero_fval(m);
    }
    if b.kind & FVAL_ROOT != 0 {
        process_extreme(f, &m, b, count);
    } else {
        process_interval(f, &m, b, count, false);
    }
}

/// Searches `[a, b]` for roots. `halved` is set on the halves of an interval split at its
/// middle, which are not split again.
pub(crate) fn process_interval<F: RootFunction + ?Sized>(
    f: &mut F,
    a: &Fval,
    b: &Fval,
    count: &mut i32,
    halved: bool,
) {
    let old = *count;
    *count -= 1;
    if old < 0 {
        return;
    }
    let p = b.f[0] * a.f[0];
    if !(0.0 < p || p.is_nan()) {
        process_root(f, a, b, count);
        return;
    }
    if a.f[1] == NULL_VALUE || b.f[1] == NULL_VALUE {
        return;
    }
    if f.zero(a) && f.zero(b) && 0.0 > a.f[1] * b.f[1] {
        process_extreme(f, a, b, count);
        return;
    }
    if a.f[2] != NULL_VALUE && b.f[2] != NULL_VALUE {
        let eps = f.epsilon();
        let h = b.t - a.t;
        // Whether `v`, a Taylor estimate of the function, stays on the side of zero `base`
        // is on, by more than the tolerance.
        let keeps = |base: f64, v: f64| -> bool {
            if 0.0 >= base && v > -eps {
                return false;
            }
            if base >= 0.0 && eps > v {
                return false;
            }
            true
        };
        let fa = a.f[0];
        let mut v = h * a.f[1] + fa;
        let q = (h * 0.5) * h;
        let mut same = keeps(fa, v);
        if same {
            v += q * a.f[2];
            same = keeps(fa, v);
        }
        if same {
            let fb = b.f[0];
            let mut w = fb - h * b.f[1];
            same = keeps(fb, w);
            if same {
                w += q * b.f[2];
                same = keeps(fb, w);
            }
        }
        if same && f.cubic_like(a, b) {
            return;
        }
    }
    if f.zero(a) || f.zero(b) {
        if 0.0 > a.f[1] * b.f[1] {
            process_extreme(f, a, b, count);
        } else {
            process_monotonic(f, a, b, count);
        }
        return;
    }
    let b_away = b.f[1] * b.f[0] > 0.0;
    if 0.0 > a.f[1] * a.f[0] {
        if b_away {
            process_extreme(f, a, b, count);
        } else {
            process_monotonic(f, a, b, count);
        }
        return;
    }
    if b_away || f.flat(a) || f.flat(b) {
        process_monotonic(f, a, b, count);
        return;
    }
    if halved {
        return;
    }
    let Some(m) = sample(f, (a.t + b.t) * 0.5) else {
        return;
    };
    if f.state().abort != 0 {
        return;
    }
    process_interval(f, a, &m, count, true);
    if !f.zero(&m) {
        f.state().store_non_zero_fval(m);
    }
    process_interval(f, &m, b, count, true);
}

/// Searches `[a, b]`, across which the function changes sign: finds the root between them
/// and searches the stretches on either side of it.
pub(crate) fn process_root<F: RootFunction + ?Sized>(
    f: &mut F,
    a: &Fval,
    b: &Fval,
    count: &mut i32,
) {
    let old = *count;
    *count -= 1;
    if old < 0 {
        return;
    }
    let r = get_root(f, a, b);
    if f.state().abort != 0 {
        return;
    }
    if f.state().existence_only {
        f.state().abort = 3;
        return;
    }
    let Some(rc) = r else { return };
    let rise = b.f[0] - a.f[0];
    if a.f[1] != NULL_VALUE && rc.f[1] != NULL_VALUE && rc.t > a.t {
        if rise * rc.f[1] < 0.0 {
            if 0.0 <= a.f[1] * rc.f[1] {
                process_monotonic(f, a, &rc, count);
            } else {
                process_extreme(f, a, &rc, count);
            }
        } else if a.f[1] * a.f[0] < 0.0 || a.kind & FVAL_TANGENT != 0 {
            process_monotonic(f, a, &rc, count);
        } else if f.zero(a) || f.flat(&rc) || crossing(a, &rc) {
            process_extreme(f, a, &rc, count);
        }
    }
    if a.t < rc.t && rc.t < b.t {
        store_root(f, rc, None);
    }
    if b.f[1] != NULL_VALUE && rc.f[1] != NULL_VALUE && rc.t < b.t {
        if rise * rc.f[1] < 0.0 {
            if 0.0 <= b.f[1] * rc.f[1] {
                process_monotonic(f, &rc, b, count);
            } else {
                process_extreme(f, &rc, b, count);
            }
        } else if 0.0 < b.f[1] * b.f[0] || b.kind & FVAL_TANGENT != 0 {
            process_monotonic(f, &rc, b, count);
        } else if f.zero(b) || f.flat(&rc) || crossing(b, &rc) {
            process_extreme(f, &rc, b, count);
        }
    }
}

/// The kernel's root search of `[lo, hi]`: the roots found are added to the finder's list.
pub(crate) fn find_roots<F: RootFunction + ?Sized>(f: &mut F, lo: &Fval, hi: &Fval) {
    f.prepare_interval(lo, hi);
    {
        let s = f.state();
        s.calls += 1;
        s.first_new = None;
        s.pending = None;
    }
    if f.coincident_region(lo, hi) {
        if f.state().existence_only {
            f.state().abort = 3;
        } else {
            store_root(f, *lo, Some(*hi));
        }
        return;
    }
    let split = f.state().split.take();
    if let Some(s) = split
        && s.t > RESMCH + lo.t
        && hi.t - RESMCH > s.t
    {
        find_roots_internal(f, lo, &s);
        find_roots_internal(f, &s, hi);
    } else {
        find_roots_internal(f, lo, hi);
    }
    f.state().split = None;
}

#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn find_roots_internal<F: RootFunction + ?Sized>(f: &mut F, lo: &Fval, hi: &Fval) {
    if f.zero(lo) {
        store_root(f, *lo, None);
    } else {
        f.state().store_non_zero_fval(*lo);
    }
    let mut count = 100;
    let constant = !(RESMCH > lo.f[0].abs())
        && !(RESMCH > hi.f[0].abs())
        && !((lo.f[0] - hi.f[0]).abs() > RESMCH)
        && !(lo.f[1].abs() > RESMCH)
        && !(hi.f[1].abs() > RESMCH)
        && !(lo.f[2].abs() > RESMCH);
    if !constant && ((hi.f[0] > 0.0) != (lo.f[0] > 0.0) || !f.fvals_equal(lo, hi)) {
        process_interval(f, lo, hi, &mut count, false);
    }
    if f.zero(hi) {
        store_root(f, *hi, None);
    } else if f.state().first_new.is_some() {
        if f.state().existence_only {
            f.state().abort = 3;
            return;
        }
        if let Some(last) = f.state().roots.last_mut() {
            last.classify_leave(hi);
        }
    }
    let Some(mut i) = f.state().first_new else {
        return;
    };
    while i + 1 < f.state().roots.len() {
        if f.state().roots[i].leave == RootType::Unknown {
            let m = f.merge_roots(i);
            if f.state().first_new == Some(i) {
                f.state().first_new = Some(m);
            }
            i = m;
        } else {
            i += 1;
        }
    }
}

/// The SSE `minsd`: `a` when it is below `b`, otherwise `b` (so `b` when either is NaN).
fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

/// The SSE `maxsd`: `a` when it is above `b`, otherwise `b` (so `b` when either is NaN).
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// The kernel's crawl step from a sample with value `f`, derivatives `d1` and `d2`, towards
/// the band `[-eps, eps]`: the quadratic's nearest crossing of the band, or the linear one
/// where the second derivative is too small, or the given fallback steps. `hint` is doubled
/// when it is used. The step is at most `1.1 ×` the half span and at least the angular
/// resolution.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn crawl_step(f: f64, d1: f64, d2: f64, eps: f64, hint: &mut f64, half: f64) -> f64 {
    let r = RESNOR;
    let step;
    if d2 != NULL_VALUE && d2.abs() > r {
        let p = f + eps;
        let m = f - eps;
        let dsq = d1 * d1;
        let p2 = p + p;
        let m2 = m + m;
        let disc_p = dsq - p2 * d2;
        let disc_m = dsq - m2 * d2;
        if 0.0 > disc_p {
            if 0.0 > disc_m {
                step = half;
            } else {
                let s = disc_m.sqrt();
                if d1 > 0.0 {
                    step = -m2 / (s + d1);
                } else {
                    let mut st = (s - d1) / d2;
                    if d1.abs() > (r * d2).abs() {
                        let alt = -p / d1;
                        if st.abs() > alt.abs() {
                            st = alt;
                        }
                    }
                    step = st;
                }
            }
        } else if 0.0 > disc_m {
            let s = disc_p.sqrt();
            if 0.0 > d1 {
                step = p2 / (s - d1);
            } else {
                let mut st = -(s + d1) / d2;
                if d1.abs() > (r * d2).abs() {
                    let alt = (eps - f) / d1;
                    if st.abs() > alt.abs() {
                        st = alt;
                    }
                }
                step = st;
            }
        } else if d1 > 0.0 {
            let s = disc_m.sqrt() + d1;
            step = if s.abs() > (m2 * r).abs() {
                -m2 / s
            } else {
                0.0
            };
        } else {
            let s = d1 - disc_p.sqrt();
            step = if s.abs() > (r * p2).abs() {
                -p2 / s
            } else {
                0.0
            };
        }
    } else if d1 != NULL_VALUE && d1.abs() > r {
        let target = if d1 > 0.0 { eps } else { -eps };
        step = (target - f) / d1;
    } else if d2 == NULL_VALUE && *hint != NULL_VALUE {
        step = *hint;
        *hint = step + step;
    } else {
        step = half;
    }
    maxsd(r, minsd(half, step * 1.1))
}

/// How a crawl ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Crawl {
    /// It reached a root or the far sample.
    Reached,
    /// It stopped at a sample whose value is within twice the tolerance of zero.
    Near,
    /// The function could not be evaluated; the sample is where it gave up.
    Failed,
    /// It ran out of steps or could not close in.
    Exhausted,
}

/// The kernel's crawl from sample `a` towards `b`, stepping until the function reaches its
/// zero band. Returns how it ended and the last sample.
#[allow(clippy::neg_cmp_op_on_partial_ord, clippy::too_many_lines)]
pub(crate) fn crawl<F: RootFunction + ?Sized>(f: &mut F, a: &Fval, b: &Fval) -> (Crawl, Fval) {
    if f.fvals_equal(a, b) {
        return (Crawl::Reached, *b);
    }
    let eps = f.epsilon();
    let mut hint = f.state().step_hint;
    let mut half = (b.t - a.t) * 0.5;
    f.prepare_interval(a, b);
    let fresh = f.state().fresh;
    f.state().fresh = false;
    let mut out = *a;
    let mut step = crawl_step(a.f[0], a.f[1], a.f[2], eps, &mut hint, half);
    let mut from = a.t;
    let mut t = a.t;
    let twice = eps + eps;
    let mut back_step = NULL_VALUE;
    let mut shrinks = 0;
    let mut iter = 0;
    let finish = |f: &mut F, code: Crawl, out: Fval| {
        if fresh {
            f.state().fresh = true;
        }
        (code, out)
    };
    // What to do with a sample once one is in hand.
    enum Next {
        Sample,
        GiveUp,
    }
    loop {
        t += step;
        let mut at_end = false;
        if step * 0.01 > b.t - t {
            if step <= half - RESNOR {
                at_end = true;
            } else {
                if back_step == NULL_VALUE {
                    back_step = crawl_step(b.f[0], -b.f[1], b.f[2], eps, &mut hint, half);
                }
                let s = step + ((b.t - back_step) - t);
                if s <= RESNOR {
                    at_end = true;
                } else {
                    t = b.t - back_step;
                }
            }
        }
        let next = if at_end {
            t = b.t;
            out = *b;
            Next::Sample
        } else {
            let v = f.fval(t, 0x55);
            let mut got = v;
            let mut next = None;
            match f.state().abort {
                0 => {}
                2 => {
                    let mut k = 0;
                    loop {
                        step *= 0.5;
                        f.state().abort = 0;
                        t -= step;
                        got = f.fval(t, 0x55);
                        let ab = f.state().abort;
                        if ab == 0 {
                            break;
                        }
                        if ab == 1 {
                            next = Some(Next::GiveUp);
                            break;
                        }
                        k += 1;
                        if k >= 4 {
                            next = Some(Next::GiveUp);
                            break;
                        }
                    }
                }
                _ => next = Some(Next::GiveUp),
            }
            match (next, got) {
                (Some(n), _) => n,
                (None, Some(v)) => {
                    out = v;
                    Next::Sample
                }
                (None, None) => Next::GiveUp,
            }
        };
        if let Next::GiveUp = next {
            let o = f.fval(from, 0x55).unwrap_or(*a);
            let code = if iter >= 1000 {
                Crawl::Exhausted
            } else {
                Crawl::Failed
            };
            return finish(f, code, o);
        }
        if f.zero(&out) {
            if at_end {
                let code = if iter >= 1000 {
                    Crawl::Exhausted
                } else {
                    Crawl::Reached
                };
                return finish(f, code, out);
            }
            from = t;
            step = crawl_step(out.f[0], out.f[1], out.f[2], eps, &mut hint, half);
        } else {
            if f.state().keep_split {
                f.state().split = Some(out);
            }
            let size = out.f[0].abs();
            if !(size > twice) {
                let code = if iter >= 1000 {
                    Crawl::Exhausted
                } else {
                    Crawl::Near
                };
                return finish(f, code, out);
            }
            let mut gone = t - from;
            step = (cube_root(eps / size) - 1.0) * gone;
            shrinks += 1;
            if shrinks > 10 {
                gone += step;
                if RESNOR > gone {
                    let o = f.fval(from, 0x55).unwrap_or(*a);
                    return finish(f, Crawl::Exhausted, o);
                }
            }
            half *= 0.5;
        }
        iter += 1;
        if iter >= 1000 {
            return finish(f, Crawl::Exhausted, out);
        }
    }
}

/// The kernel's ordering of the roots: bubble passes over the list, swapping neighbours that
/// are out of order, until a pass swaps nothing.
pub(crate) fn order<F: RootFunction + ?Sized>(f: &mut F) {
    if f.state().roots.is_empty() {
        return;
    }
    loop {
        let mut swapped = false;
        let mut i = 0;
        while i + 1 < f.state().roots.len() {
            let (a, b) = {
                let r = &f.state().roots;
                (r[i].clone(), r[i + 1].clone())
            };
            if !f.in_order(&a, &b) {
                swapped = true;
                f.state().roots.swap(i, i + 1);
            }
            i += 1;
        }
        if !swapped {
            break;
        }
    }
}

/// The kernel's last pass over the roots: orders them, then merges each root with the
/// following ones that the function crawls to without leaving its zero band; for a periodic
/// function, also merges the last root with the first one, a period on.
pub(crate) fn post_process<F: RootFunction + ?Sized>(f: &mut F) {
    if f.state().roots.is_empty() {
        return;
    }
    order(f);
    // The far end reached so far from the current root, and whether the last step merged.
    let mut reach: Option<Fval> = None;
    let mut merged = false;
    let mut cur = 0;
    let mut next = 0;
    while cur < f.state().roots.len() {
        if !merged {
            reach = None;
            next = cur + 1;
        }
        loop {
            if next >= f.state().roots.len() {
                break;
            }
            merged = false;
            if let Some(code) = f.unmergeable(cur, next) {
                if code & !2 != 0 {
                    break;
                }
                next += 1;
                continue;
            }
            let from = *reach.get_or_insert_with(|| {
                let r = &f.state().roots[cur];
                r.coi_region.unwrap_or(r.at)
            });
            let to = f.state().roots[next].at;
            if from.t < to.t {
                let (code, out) = crawl(f, &from, &to);
                match code {
                    Crawl::Reached => {}
                    Crawl::Near => {
                        f.state().roots[cur].classify_leave(&out);
                        break;
                    }
                    Crawl::Failed => {
                        f.state().abort = 0;
                        break;
                    }
                    Crawl::Exhausted => break,
                }
            }
            let end = {
                let r = &f.state().roots[next];
                r.coi_region.unwrap_or(r.at)
            };
            if end.t > from.t {
                reach = Some(end);
            }
            if next != cur + 1 {
                let r = f.state().roots.remove(next);
                f.state().roots.insert(cur + 1, r);
            }
            cur = f.merge_roots(cur);
            next = cur + 1;
            merged = true;
        }
        if !(merged && next >= f.state().roots.len()) {
            merged = false;
        }
        cur += 1;
    }
    if f.period() == NULL_VALUE || f.state().roots.len() < 2 {
        return;
    }
    let head = f.state().roots[0].clone();
    let pc = f.periodic_copy(&head);
    let last = f.state().roots.len() - 1;
    let from = reach.unwrap_or_else(|| {
        let r = &f.state().roots[last];
        r.coi_region.unwrap_or(r.at)
    });
    f.state().roots.push(pc.clone());
    if f.state().roots[last].at.t < pc.at.t {
        if f.unmergeable(last, last + 1).is_some() {
            f.state().roots.pop();
            return;
        }
        let (code, out) = crawl(f, &from, &pc.at);
        match code {
            Crawl::Reached => {}
            Crawl::Near => {
                f.state().roots.pop();
                f.state().roots[last].classify_leave(&out);
                return;
            }
            Crawl::Failed => {
                f.state().roots.pop();
                f.state().abort = 0;
                return;
            }
            Crawl::Exhausted => {
                f.state().roots.pop();
                return;
            }
        }
    }
    let res = f.merge_roots(last);
    if res != last {
        let kept = f.state().roots[res].clone();
        let h = &mut f.state().roots[0];
        if h.entry == RootType::Unknown {
            h.entry = kept.entry;
        }
        if h.leave == RootType::Unknown {
            h.leave = kept.leave;
        }
    }
    f.state().roots.remove(0);
}

/// The kernel's cube root (the C library's `cbrt`).
fn cube_root(x: f64) -> f64 {
    x.cbrt()
}

/// Fills the unclassified sides of `into` from `from`.
fn fill_types(into: &mut Root, from: &Root) {
    if into.entry == RootType::Unknown {
        into.entry = from.entry;
    }
    if into.leave == RootType::Unknown {
        into.leave = from.leave;
    }
}

/// Keeps the root at `i`, dropping the one after it.
fn keep_first(s: &mut Finder, i: usize) -> usize {
    let b = s.roots.remove(i + 1);
    fill_types(&mut s.roots[i], &b);
    i
}

/// Keeps the root after `i`, dropping the one at `i`.
fn keep_second(s: &mut Finder, i: usize) -> usize {
    let a = s.roots.remove(i);
    fill_types(&mut s.roots[i], &a);
    i
}

/// The kernel's base merge of the root at `i` with the one after it.
pub(crate) fn merge_roots<F: RootFunction + ?Sized>(f: &mut F, i: usize) -> usize {
    let a = f.state().roots[i].clone();
    let b = f.state().roots[i + 1].clone();
    let a_bound = a.at.kind & FVAL_BOUND != 0 && f.prefer_bound(&a, &b);
    let b_bound = b.at.kind & FVAL_BOUND != 0 && f.prefer_bound(&a, &b);
    let a_tan = a.at.kind & FVAL_TANGENT != 0;
    let b_tan = b.at.kind & FVAL_TANGENT != 0;
    if let Some(ac) = a.coi_region {
        if let Some(bc) = b.coi_region {
            // Two coincident stretches: the first reaches to the further end.
            let s = f.state();
            if bc.t > ac.t {
                s.roots[i].coi_region = Some(bc);
            }
            return keep_first(s, i);
        }
        if b_bound {
            let s = f.state();
            if b.at.t > ac.t {
                s.roots[i].coi_region = Some(b.at);
            }
            return keep_first(s, i);
        }
        if !b_tan && !f.flat(&b.at) {
            if f.coi_absorbs(&a, &b) && b.at.t > ac.t {
                f.state().roots[i].coi_region = Some(b.at);
            }
            return keep_first(f.state(), i);
        }
        if f.coi_absorbs(&a, &b) && b.at.t > ac.t {
            f.state().roots[i].coi_region = Some(b.at);
        }
        return keep_first(f.state(), i);
    }
    if a_bound {
        if b.coi_region.is_some() {
            let s = f.state();
            s.roots[i].coi_region = s.roots[i + 1].coi_region.take();
            return keep_first(s, i);
        }
        if b.at.kind & FVAL_BOUND != 0 {
            if !f.fvals_equal(&a.at, &b.at) {
                f.state().roots[i].coi_region = Some(b.at);
            }
            return keep_first(f.state(), i);
        }
        if !b_tan || !a_tan {
            let s = f.state();
            if b.at.kind & FVAL_ROOT != 0 {
                s.roots[i].at.set_root();
            }
            if b_tan {
                s.roots[i].at.set_tangent();
            }
            return keep_first(s, i);
        }
        return merge_tan_tan(f, i);
    }
    let a_root = !a_tan && !f.flat(&a.at);
    if b.coi_region.is_some() {
        // A root or tangency merged with a coincident stretch after it.
        if f.coi_absorbs(&b, &a) {
            let s = f.state();
            s.roots[i].coi_region = s.roots[i + 1].coi_region.take();
            return keep_first(s, i);
        }
        return keep_second(f.state(), i);
    }
    if b_bound {
        let s = f.state();
        if a.at.kind & FVAL_ROOT != 0 {
            s.roots[i + 1].at.set_root();
        }
        if a_tan {
            s.roots[i + 1].at.set_tangent();
        }
        return keep_second(s, i);
    }
    let b_root = !b_tan && !f.flat(&b.at);
    match (a_root, b_root) {
        (true, true) => merge_root_root(f, i),
        (true, false) => keep_second(f.state(), i),
        (false, true) => keep_first(f.state(), i),
        (false, false) => merge_tan_tan(f, i),
    }
}

fn merge_root_root<F: RootFunction + ?Sized>(f: &mut F, i: usize) -> usize {
    let a = f.state().roots[i].at;
    let b = f.state().roots[i + 1].at;
    if a.f[1] != NULL_VALUE && b.f[1] != NULL_VALUE && 0.0 >= a.f[1] * b.f[1] {
        f.prepare_interval(&a, &b);
        let e = extreme(f, &a, &b, false);
        if f.state().abort == 0 {
            if let Some(e) = e
                && f.zero(&e)
            {
                let mut n = f.new_root(e, None);
                let s = f.state();
                n.entry = s.roots[i].entry;
                n.leave = s.roots[i + 1].leave;
                s.roots.insert(i + 1, n);
                let j = keep_second(s, i);
                return keep_first(s, j);
            }
            // Both roots stay; the walk goes on from the second.
            return i + 1;
        }
        f.state().abort = 0;
    }
    if a.f[0].abs() <= b.f[0].abs() {
        keep_first(f.state(), i)
    } else {
        keep_second(f.state(), i)
    }
}

fn merge_tan_tan<F: RootFunction + ?Sized>(f: &mut F, i: usize) -> usize {
    let a = f.state().roots[i].at;
    let b = f.state().roots[i + 1].at;
    let ta = a.kind & FVAL_TANGENT != 0;
    let tb = b.kind & FVAL_TANGENT != 0;
    if ta {
        if !tb {
            return keep_first(f.state(), i);
        }
        if f.coincident_region(&a, &b) {
            f.state().roots[i].set_coi_region(Some(b));
            return keep_first(f.state(), i);
        }
    } else if tb {
        return keep_second(f.state(), i);
    }
    let (da, db) = (a.f[1], b.f[1]);
    let s = f.state();
    if da.abs() <= db.abs() {
        if tb || da * db <= 0.0 {
            s.roots[i].at.set_tangent();
        }
        keep_first(s, i)
    } else {
        if ta || da * db <= 0.0 {
            s.roots[i + 1].at.set_tangent();
        }
        keep_second(s, i)
    }
}

/// [`monotonic`] where both ends are flat: `df` is the change in value across the stretch.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn monotonic_flat_ends<F: RootFunction + ?Sized>(
    f: &mut F,
    a: &Fval,
    b: &Fval,
    df: f64,
    depth: i32,
) -> Option<Fval> {
    let d = depth + 1;
    if d > 8 {
        return None;
    }
    if RESABS >= (a.t - b.t).abs() {
        return None;
    }
    if !(RESABS < df.abs()) {
        return flat_ends_small_change(f, a, b, df, d);
    }
    let eps = f.epsilon();
    if a.f[2] == NULL_VALUE && b.f[2] == NULL_VALUE {
        let m = sample(f, (a.t + b.t) * 0.5);
        if f.state().abort != 0 {
            return None;
        }
        let m = m?;
        if 0.0 > df * m.f[1] {
            return Some(m);
        }
        let below = a.f[0] - eps > m.f[0] && b.f[0] - eps > m.f[0];
        let above = m.f[0] > a.f[0] + eps && m.f[0] > eps + b.f[0];
        if !below && !above {
            return None;
        }
        return if (0.0 > df) == below {
            monotonic(f, &m, b, None, d)
        } else {
            monotonic(f, a, &m, None, d)
        };
    }
    let fa = a.f[0];
    let fb = b.f[0];
    let h = b.t - a.t;
    let h2 = h * h;
    let c1 = if a.f[2] == NULL_VALUE {
        0.0
    } else {
        a.f[2] * h2
    };
    let c2 = if b.f[2] == NULL_VALUE {
        0.0
    } else {
        b.f[2] * h2
    };
    let e = fb - fa;
    let qa = (c1 - c2) * 2.5 - e * 30.0;
    let qb = (e * 15.0 + c2 * 0.75) - c1 * 1.75;
    let mut x1 = 2.0;
    let mx = if c1.abs() > qb.abs() {
        c1.abs()
    } else {
        qb.abs()
    };
    let x0;
    if big(qa, mx) {
        let disc = qb * qb - qa * c1;
        if -RESNOR > disc {
            return None;
        }
        let mut s = if disc > 0.0 { disc.sqrt() } else { 0.0 };
        if qb > 0.0 {
            s = -s;
        }
        x0 = (s - qb) / qa;
        if x0 != 0.0 {
            x1 = c1 / (x0 * qa);
        }
    } else if big(qb, c1) {
        x0 = c1 * -0.5 / qb;
    } else {
        return None;
    }
    let hi = if fb > fa { fb } else { fa };
    let lo = if fb < fa { fb } else { fa };
    let tip_a = a.f[2] != NULL_VALUE && c1.abs() > RESMCH && ((c1 > RESMCH) != (df > 0.0));
    let tip_b = b.f[2] != NULL_VALUE && c2.abs() > RESMCH && ((RESMCH > c2) != (df > 0.0));
    let mut prev: Option<Fval> = None;
    for k in 0..2 {
        let x = if k == 0 { x0 } else { x1 };
        if RESNOR >= x || x >= 1.0 - RESNOR {
            prev = None;
            continue;
        }
        let m = sample(f, x * h + a.t)?;
        if m.f[1] != NULL_VALUE && 0.0 > m.f[1] * df && !f.flat(&m) {
            return Some(m);
        }
        let above = m.f[0] > hi;
        let below = lo > m.f[0];
        if above || below || tip_a || tip_b {
            let mut m = m;
            if f.flat(&m) {
                let tgt = if (0.0 > df) != (fa > m.f[0]) { a } else { b };
                let n = sample(f, (tgt.t + m.t) * 0.5)?;
                if n.f[1] != NULL_VALUE && 0.0 > n.f[1] * df {
                    return Some(n);
                }
                m = n;
            }
            let right = if above {
                df > 0.0
            } else if below {
                0.0 > df
            } else {
                tip_b
            };
            return if right {
                monotonic(f, &m, b, None, d)
            } else {
                monotonic(f, a, &m, None, d)
            };
        }
        if k == 0 {
            prev = Some(m);
            continue;
        }
        let p = prev?;
        let rising = df > 0.0;
        let turn = (0.0 > (p.f[0] - m.f[0])) ^ (m.t <= p.t);
        if turn == rising {
            let n = sample(f, (p.t + m.t) * 0.5);
            if f.state().abort != 0 {
                return None;
            }
            let n = n?;
            if n.f[1] == NULL_VALUE || (n.f[1] > 0.0) == rising {
                return None;
            }
            return Some(n);
        }
        let r = if f.flat(&m) && f.flat(&p) {
            sample(f, (m.t + p.t) * 0.5)
        } else if m.t > p.t {
            monotonic(f, &p, &m, None, d)
        } else {
            monotonic(f, &m, &p, None, d)
        };
        if f.state().abort != 0 {
            return None;
        }
        let r = r?;
        if r.f[1] == NULL_VALUE {
            return None;
        }
        return Some(r);
    }
    None
}

/// [`monotonic_flat_ends`] where the value hardly changes across the stretch; `d` is the
/// recursion depth already increased.
fn flat_ends_small_change<F: RootFunction + ?Sized>(
    f: &mut F,
    a: &Fval,
    b: &Fval,
    df: f64,
    d: i32,
) -> Option<Fval> {
    let m = sample(f, a.t * 0.45 + b.t * 0.55);
    if f.state().abort != 0 {
        return None;
    }
    let mut m = m?;
    if m.f[1] != NULL_VALUE && !f.flat(&m) {
        if 0.0 >= m.f[1] * df {
            return Some(m);
        }
        if 0.0 >= m.f[1] * a.f[1] && 0.0 >= m.f[1] * b.f[1] {
            return Some(m);
        }
        if near(a.f[0], m.f[0]) && near(m.f[0], b.f[0]) {
            let mut g = (m.f[0].abs() + f.epsilon()) / m.f[1].abs();
            if g > (b.t - a.t) * 0.5 {
                return None;
            }
            if (m.f[0] > 0.0) != (m.f[1] > 0.0) {
                g = -g;
            }
            m = sample(f, g + m.t)?;
            if near(a.f[0], m.f[0]) && near(m.f[0], b.f[0]) {
                return None;
            }
        } else {
            return if (a.f[0] > m.f[0]) == (df > 0.0) {
                monotonic(f, a, &m, None, d)
            } else {
                monotonic(f, &m, b, None, d)
            };
        }
    }
    if near(a.f[0], m.f[0]) && near(m.f[0], b.f[0]) {
        return None;
    }
    if d >= 8 {
        return None;
    }
    let step = (b.t - a.t) * 0.1;
    let mut t = a.t + step;
    let mut k = 0;
    while b.t > t {
        k += 1;
        if k > 10 {
            return None;
        }
        let m = sample(f, t);
        if f.state().abort != 0 {
            return None;
        }
        let m = m?;
        if m.f[1] != NULL_VALUE && !f.flat(&m) {
            return Some(m);
        }
        t += step;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Line {
        a: f64,
        state: Finder,
    }

    impl RootFunction for Line {
        fn state(&mut self) -> &mut Finder {
            &mut self.state
        }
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
        let l = Line {
            a: 0.0,
            state: Finder::default(),
        };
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

    struct Parabola {
        state: Finder,
    }

    impl RootFunction for Parabola {
        fn state(&mut self) -> &mut Finder {
            &mut self.state
        }
        fn epsilon(&self) -> f64 {
            1e-10
        }
        fn fval(&mut self, t: f64, _side: i32) -> Option<Fval> {
            // Rising at both ends, falling in the middle.
            let u = t - 0.5;
            Some(Fval::new(
                t,
                u * u * u - 0.05 * u,
                3.0 * u * u - 0.05,
                6.0 * u,
                0,
            ))
        }
        fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool {
            (a.t - b.t).abs() < 1e-12
        }
    }

    #[test]
    fn a_dip_between_rising_ends_is_found() {
        let mut p = Parabola {
            state: Finder::default(),
        };
        let a = p.fval(0.0, 0).unwrap();
        let b = p.fval(1.0, 0).unwrap();
        let m = monotonic(&mut p, &a, &b, None, 0).expect("a turning sample");
        // The sample lies where the slope has turned against the ends'.
        assert!(m.t > 0.0 && m.t < 1.0);
        assert!(against(m.f[1], search_slope(&a, &b)));
    }

    #[test]
    fn roots_are_polished_to_the_kernel_tolerance() {
        let mut p = Parabola {
            state: Finder::default(),
        };
        // u³ − 0.05u has a root at u = 0, that is t = 0.5, between these samples.
        let a = p.fval(0.4, 0).unwrap();
        let b = p.fval(0.6, 0).unwrap();
        let r = get_root(&mut p, &a, &b).expect("a root");
        assert!((r.t - 0.5).abs() < 1e-12, "{}", r.t);
        assert!(r.is_root());
    }

    #[test]
    fn roots_are_classified_by_their_neighbours() {
        let mut l = Line {
            a: 0.5,
            state: Finder::default(),
        };
        l.state
            .store_non_zero_fval(Fval::new(0.0, -0.5, 1.0, 0.0, 0));
        store_root(&mut l, Fval::new(0.5, 0.0, 1.0, 0.0, 1), None);
        l.state
            .store_non_zero_fval(Fval::new(1.0, 0.5, 1.0, 0.0, 0));
        let r = &l.state.roots[0];
        assert_eq!(r.entry, super::super::fval::RootType::NonPositive);
        assert_eq!(r.leave, super::super::fval::RootType::Positive);
        assert_eq!(l.state.first_new, Some(0));
    }

    #[test]
    fn the_search_finds_every_root_of_a_cubic() {
        let mut p = Parabola {
            state: Finder::default(),
        };
        // u³ − 0.05u vanishes at u = 0 and u = ±√0.05.
        let a = p.fval(0.0, 0).unwrap();
        let b = p.fval(1.0, 0).unwrap();
        find_roots(&mut p, &a, &b);
        let ts: Vec<f64> = p.state.roots.iter().map(Root::t).collect();
        let h = 0.05f64.sqrt();
        assert_eq!(ts.len(), 3, "{ts:?}");
        for (t, want) in ts.iter().zip([0.5 - h, 0.5, 0.5 + h]) {
            assert!((t - want).abs() < 1e-12, "{ts:?}");
        }
        let types: Vec<_> = p.state.roots.iter().map(|r| (r.entry, r.leave)).collect();
        use super::super::fval::RootType::{NonPositive as N, Positive as P};
        assert_eq!(types, [(N, P), (P, N), (N, P)]);
    }

    #[test]
    fn a_line_has_one_root() {
        let mut l = Line {
            a: 0.25,
            state: Finder::default(),
        };
        let a = l.fval(0.0, 0).unwrap();
        let b = l.fval(1.0, 0).unwrap();
        find_roots(&mut l, &a, &b);
        assert_eq!(l.state.roots.len(), 1);
        assert_eq!(l.state.roots[0].t(), 0.25);
        assert_eq!(l.state.calls, 1);
    }

    #[test]
    fn a_crawl_runs_through_the_zero_band() {
        // A function that stays within the tolerance band is crawled to the far sample.
        let mut l = Line {
            a: 0.25,
            state: Finder::default(),
        };
        let a = Fval::new(0.0, 0.0, 1e-11, 0.0, 0);
        let b = Fval::new(1.0, 1e-11, 1e-11, 0.0, 0);
        struct Flat(Finder);
        impl RootFunction for Flat {
            fn state(&mut self) -> &mut Finder {
                &mut self.0
            }
            fn epsilon(&self) -> f64 {
                1e-10
            }
            fn fval(&mut self, t: f64, _side: i32) -> Option<Fval> {
                Some(Fval::new(t, 1e-11 * t, 1e-11, 0.0, 0))
            }
            fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool {
                a.t == b.t
            }
        }
        let mut flat = Flat(Finder::default());
        assert_eq!(crawl(&mut flat, &a, &b), (Crawl::Reached, b));
        assert!(flat.0.fresh);
        // Equal samples are reached at once.
        let s = l.fval(1.0, 0).unwrap();
        assert_eq!(crawl(&mut l, &s, &s), (Crawl::Reached, s));
    }

    #[test]
    fn crawl_steps_follow_the_band() {
        let mut hint = NULL_VALUE;
        // Linear: (eps - f) / d1, times 1.1.
        assert_eq!(
            crawl_step(-0.25, 1.0, 0.0, 1e-10, &mut hint, 0.5),
            (1e-10 + 0.25) * 1.1
        );
        // Capped at the half span, floored at the angular resolution.
        assert_eq!(crawl_step(-5.0, 1.0, 0.0, 1e-10, &mut hint, 0.5), 0.5);
        assert_eq!(crawl_step(1.0, 1.0, 0.0, 1e-10, &mut hint, 0.5), RESNOR);
        // No derivatives: the hint is used and doubled.
        let mut hint = 0.01;
        assert_eq!(
            crawl_step(1.0, NULL_VALUE, NULL_VALUE, 1e-10, &mut hint, 0.5),
            0.01 * 1.1
        );
        assert_eq!(hint, 0.02);
    }

    #[test]
    fn roots_are_ordered_by_parameter() {
        let mut l = Line {
            a: 0.0,
            state: Finder::default(),
        };
        for t in [0.5, 0.1, 0.3, 0.1] {
            let v = l.fval(t, 0).unwrap();
            l.state.roots.push(Root::new(v, None));
        }
        order(&mut l);
        let ts: Vec<f64> = l.state.roots.iter().map(Root::t).collect();
        assert_eq!(ts, [0.1, 0.1, 0.3, 0.5]);
    }

    #[test]
    fn post_processing_merges_roots_joined_by_the_zero_band() {
        struct Band(Finder, f64);
        impl RootFunction for Band {
            fn state(&mut self) -> &mut Finder {
                &mut self.0
            }
            fn epsilon(&self) -> f64 {
                1e-10
            }
            fn fval(&mut self, t: f64, _side: i32) -> Option<Fval> {
                Some(Fval::new(t, self.1 * t, self.1, 0.0, 0))
            }
            fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool {
                a.t == b.t
            }
        }
        // Within the band all the way: the two roots become one.
        let mut flat = Band(Finder::default(), 1e-11);
        for t in [0.6, 0.2] {
            let v = flat.fval(t, 0).unwrap();
            flat.0.roots.push(Root::new(v, None));
        }
        post_process(&mut flat);
        assert_eq!(flat.0.roots.len(), 1);
        // Leaving the band between them: both stay, in order.
        let mut steep = Band(Finder::default(), 1.0);
        for t in [0.6, 0.2] {
            let v = steep.fval(t, 0).unwrap();
            steep.0.roots.push(Root::new(v, None));
        }
        post_process(&mut steep);
        let ts: Vec<f64> = steep.0.roots.iter().map(Root::t).collect();
        assert_eq!(ts, [0.2, 0.6]);
    }
}
