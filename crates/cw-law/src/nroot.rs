//! The kernel's numeric roots and maximum of a one-input law over an interval.
//!
//! [`nroot`] finds the inputs at which a law is zero: it covers the interval with stretches
//! known to hold no root, stepping by second-order Newton steps from the middle of the largest
//! gap left and bisecting gaps that are small enough and change sign, then polishes a root in
//! each stretch of the found ones and adds the roots it skipped where the law crosses zero
//! between them. [`nmax`] gives the input at which a law is greatest, among the ends, the roots
//! of its derivative and its singular points.
//!
//! The tolerances are the law module's, which the search loosens while it covers the interval
//! and sets back to their defaults when it is done; a search starts from the defaults.

// The kernel tests "not greater" in places, and NaN goes where that sends it.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use crate::Result;
use crate::domain::in_domain;
use crate::eval::{RESNOR, eval1};
use crate::interval::RESABS;
use crate::law::Law;
use crate::problem::Problems;
use crate::singular::singularities;

/// The law module's root tolerances.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Tolerances {
    /// How close two parameters are to count as one.
    step: f64,
    /// How small a value is to count as zero.
    value: f64,
    /// How small a second-order coefficient is to make a Newton step first order.
    quadratic: f64,
    /// The fraction of the interval below which a gap is bisected.
    small_gap: f64,
    /// The fraction of a pair of derivative roots within which a step lands on one of them.
    near_root: f64,
    /// The Newton steps taken at most.
    newton_steps: i32,
    /// The bisection steps taken at most.
    bisection_steps: i32,
    /// The looser tolerance used while the interval is covered.
    loose: f64,
}

/// The defaults (`set_root_tol_default`).
const DEFAULTS: Tolerances = Tolerances {
    step: 1e-14,
    value: 1e-7,
    quadratic: 1e-7,
    small_gap: 0.05,
    near_root: 0.1,
    newton_steps: 10,
    bisection_steps: 40,
    loose: 1e-4,
};

/// Where the law is first sampled, as a fraction of the interval.
const FIRST_SAMPLE: f64 = 0.345756734;

/// Where it is compared with that first sample, to tell a constant law.
const SAMPLES: [f64; 8] = [
    0.189674986,
    0.2867345889,
    0.498608968,
    0.5986708968,
    0.643590569,
    0.7233409543,
    0.854789523,
    0.9472389094,
];

/// From this kernel version (219.0) a candidate for a maximum has to exceed the best so far
/// by `1e-11`.
const MARGIN_FROM: i32 = 2_190_000;
const MARGIN: f64 = 1e-11;

/// A set of stretches of a finite interval, kept sorted and apart (the kernel's `Open_set`,
/// which this search only ever makes over an interval that is not periodic).
struct OpenSet {
    lo: f64,
    hi: f64,
    parts: Vec<[f64; 2]>,
}

impl OpenSet {
    fn new(lo: f64, hi: f64) -> Self {
        Self {
            lo,
            hi,
            parts: Vec::new(),
        }
    }

    /// The first stretch `x` lies in, within `tol` of either end.
    fn find(&self, x: f64, tol: f64) -> Option<usize> {
        self.parts
            .iter()
            .position(|&[s, e]| s - x < tol && x - e < tol)
    }

    /// The last stretch of those ending at or before `x`, counted from the first.
    fn before(&self, x: f64) -> Option<usize> {
        let mut found = None;
        for (i, &[_, e]) in self.parts.iter().enumerate() {
            if !(e <= x) {
                break;
            }
            found = Some(i);
        }
        found
    }

    /// The first stretch starting at or after `x`.
    fn after(&self, x: f64) -> Option<usize> {
        self.parts.iter().position(|&[s, _]| x <= s)
    }

    /// Adds the stretch between `a` and `b`, clipped to the interval, joining the stretches
    /// it meets.
    fn add(&mut self, a: f64, b: f64, tol: f64) {
        let (mut a, mut b) = if b < a { (b, a) } else { (a, b) };
        if !(a <= self.hi && self.lo <= b) {
            return;
        }
        if a < self.lo {
            a = self.lo;
        }
        if self.hi < b {
            b = self.hi;
        }
        match (self.find(a, tol), self.find(b, tol)) {
            (Some(i), Some(j)) => {
                if i != j {
                    self.parts[i][1] = self.parts[j][1];
                    self.parts.drain(i + 1..=j);
                }
            }
            (Some(i), None) => {
                let end = self.after(b).unwrap_or(self.parts.len());
                self.parts.drain(i + 1..end.max(i + 1));
                self.parts[i][1] = b;
            }
            (None, Some(j)) => {
                let start = self.before(a).map_or(0, |i| i + 1);
                self.parts.drain(start..j.max(start));
                self.parts[start][0] = a;
            }
            (None, None) => {
                let start = self.before(a).map_or(0, |i| i + 1);
                let end = self.after(b).unwrap_or(self.parts.len());
                self.parts.splice(start..end.max(start), [[a, b]]);
            }
        }
    }

    /// Whether one stretch covers the interval, within `tol` at each end.
    fn is_full(&self, tol: f64) -> bool {
        match self.parts.as_slice() {
            [[s, e]] => s - tol <= self.lo && self.hi <= tol + e,
            _ => false,
        }
    }

    /// The middle of the gap after the first stretch (zero when there is none).
    fn hole(&self) -> f64 {
        match self.parts.as_slice() {
            [first, second, ..] => (first[1] + second[0]) * 0.5,
            _ => 0.0,
        }
    }

    /// The width of the gap after the first stretch (zero when there is none).
    fn hole_size(&self) -> f64 {
        match self.parts.as_slice() {
            [first, second, ..] => second[0] - first[1],
            _ => 0.0,
        }
    }

    /// The middle of each stretch.
    fn mid_points(&self) -> Vec<f64> {
        self.parts.iter().map(|&[s, e]| (e + s) * 0.5).collect()
    }
}

/// One Newton step of `f` from `x`, through the parabola its value and first two derivatives
/// (`f1`, `f2`) give there: 0 when there is none, 1 with the root it lands on in `out`, 2 with
/// the nearer of two roots in `out` and the other in `other`. A point outside the law's domain
/// moves up by `resabs` first.
#[allow(clippy::too_many_arguments)]
fn newton_step(
    p: &mut dyn Problems,
    f: &Law,
    f1: &Law,
    f2: &Law,
    x: f64,
    out: &mut f64,
    other: Option<&mut f64>,
    t: &Tolerances,
) -> Result<i32> {
    let mut x = x;
    if !in_domain(p, f, &[x])? {
        x += RESABS;
    }
    let v = eval1(p, f, x)?;
    let d1 = eval1(p, f1, x)?;
    let d2 = eval1(p, f2, x)?;
    let a = d2 * 0.5;
    let b = d1 - d2 * x;
    let c = (v - a * x * x) - b * x;
    let tol = t.quadratic;
    if tol > a.abs() {
        if !(tol > b.abs()) && !(tol > d1.abs()) {
            *out = x - v / d1;
            return Ok(1);
        }
        if tol > c.abs() {
            *out = x;
            return Ok(1);
        }
        return Ok(0);
    }
    let d = a + a;
    let disc = b * b - a * 4.0 * c;
    if 0.0 > disc {
        *out = -b / d;
        return Ok(1);
    }
    let s = disc.sqrt();
    let r1 = (-b - s) / d;
    let r2 = (s - b) / d;
    let larger = if r2 > r1 { r2 } else { r1 };
    let smaller = if r2 < r1 { r2 } else { r1 };
    let one = if d2 > 0.0 {
        if 0.0 > v {
            None
        } else if d1 > 0.0 {
            Some(larger)
        } else {
            Some(smaller)
        }
    } else if v > 0.0 {
        None
    } else if 0.0 > d1 {
        Some(larger)
    } else {
        Some(smaller)
    };
    if let Some(r) = one {
        *out = r;
        return Ok(1);
    }
    let (near, far) = if (x - r1).abs() > (x - r2).abs() {
        (r2, r1)
    } else {
        (r1, r2)
    };
    *out = near;
    if let Some(o) = other {
        *o = far;
    }
    Ok(2)
}

/// Newton steps from `start` until `f` is small, a step fails or leaves `[lo, hi]`: 0 when they
/// find no root, 1 with it in `out`. Given `other`, a second root reached from the other root
/// of the first step goes there and counts too.
#[allow(clippy::too_many_arguments)]
fn newton(
    p: &mut dyn Problems,
    f: &Law,
    f1: &Law,
    f2: &Law,
    lo: f64,
    hi: f64,
    start: f64,
    out: &mut f64,
    mut other: Option<&mut f64>,
    t: &Tolerances,
) -> Result<i32> {
    *out = lo - 1.0;
    if let Some(o) = other.as_deref_mut() {
        *o = lo - 1.0;
    }
    let mut found = 1;
    let mut i = 0;
    let mut x = start;
    loop {
        i += 1;
        let k = newton_step(p, f, f1, f2, x, out, other.as_deref_mut(), t)?;
        x = *out;
        if k == 0 || lo > x || x > hi {
            found = 0;
            break;
        }
        if i == t.newton_steps {
            break;
        }
        if !(eval1(p, f, x)?.abs() > t.value) {
            break;
        }
    }
    let Some(o) = other else {
        return Ok(found);
    };
    let y = *o;
    if !(y >= lo && hi >= y) {
        return Ok(found);
    }
    let (mut first, mut second) = (0.0, 0.0);
    let k = newton_step(p, f, f1, f2, start, &mut first, Some(&mut second), t)?;
    if k <= 1 || !(second >= lo && hi >= second) {
        return Ok(found);
    }
    found += 1;
    let mut i = 0;
    let mut x = second;
    loop {
        i += 1;
        let k = newton_step(p, f, f1, f2, x, o, None, t)?;
        x = *o;
        if k == 0 || lo > x || x > hi {
            found -= 1;
            break;
        }
        if i == t.newton_steps {
            break;
        }
        if !(eval1(p, f, x)?.abs() > t.value) {
            break;
        }
    }
    Ok(found)
}

/// Bisects `[a, b]` for a zero of `f`, until its value is small or the steps run out.
fn bisect(p: &mut dyn Problems, f: &Law, a: f64, b: f64, t: &Tolerances) -> Result<f64> {
    let (mut a, mut b) = (a, b);
    let mut m = (a + b) * 0.5;
    let mut fa = eval1(p, f, a)?;
    let mut fm = eval1(p, f, m)?;
    if fm.abs() > t.value {
        let mut i = 0;
        loop {
            if i >= t.bisection_steps {
                break;
            }
            i += 1;
            if !(fm * fa <= 0.0) {
                a = m;
                fa = fm;
            } else {
                b = m;
            }
            m = (a + b) * 0.5;
            fm = eval1(p, f, m)?;
            if !(fm.abs() > t.value) {
                break;
            }
        }
    }
    Ok(m)
}

/// The roots the covering search finds, one per stretch of them.
fn covered_roots(p: &mut dyn Problems, f: &Law, a: f64, b: f64) -> Result<Vec<f64>> {
    let (lo, hi) = if a > b { (b, a) } else { (a, b) };
    let width = hi - lo;
    let mut t = DEFAULTS;
    let first = eval1(p, f, width * FIRST_SAMPLE + lo)?;
    let mut same = 0;
    for c in SAMPLES {
        let v = eval1(p, f, width * c + lo)?;
        if (first - v).abs() > t.value {
            break;
        }
        same += 1;
    }
    if same == SAMPLES.len() {
        let v = eval1(p, f, lo)?;
        return Ok(if t.value > v.abs() { vec![lo] } else { vec![] });
    }
    t.step = t.loose;
    t.value = t.loose;
    let f1 = f.derivative(p, 0)?;
    let f2 = f1.derivative(p, 0)?;
    let f3 = f2.derivative(p, 0)?;
    let mut covered = OpenSet::new(lo, hi);
    let mut roots = OpenSet::new(lo, hi);
    let (mut r, mut s) = (0.0, 0.0);

    if newton(p, f, &f1, &f2, lo, hi, lo, &mut r, None, &t)? != 0 {
        roots.add(r, r, t.step);
    }
    let k = newton(p, &f1, &f2, &f3, lo, hi, lo, &mut r, Some(&mut s), &t)?;
    let mut end = lo;
    if k != 0 {
        end = r;
        if k == 2 && s > lo {
            end = s;
        }
    }
    covered.add(lo, end, t.step);

    if newton(p, f, &f1, &f2, lo, hi, hi, &mut r, None, &t)? != 0 {
        roots.add(r, r, t.step);
    }
    let k = newton(p, &f1, &f2, &f3, lo, hi, hi, &mut r, Some(&mut s), &t)?;
    let mut start = hi;
    if k != 0 {
        start = r;
        if k == 2 && hi > s {
            start = s;
        }
    }
    covered.add(start, hi, t.step);

    let mut last_hole = f64::MAX;
    while !covered.is_full(t.step) {
        let h = covered.hole();
        if RESNOR > (last_hole - h).abs() {
            break;
        }
        last_hole = h;
        let size = covered.hole_size();
        let lo2 = h - size * 0.5;
        let hi2 = size * 0.5 + h;

        // Newton steps of the law itself from the middle of the gap.
        let mut x = h;
        let mut i = 0;
        r = lo2 - 1.0;
        let mut landed = loop {
            i += 1;
            let k = newton_step(p, f, &f1, &f2, x, &mut r, None, &t)?;
            x = r;
            if k == 0 || lo2 > x || x > hi2 {
                break false;
            }
            if i == t.newton_steps || !(eval1(p, f, x)?.abs() > t.value) {
                break true;
            }
        };
        if landed && (x > hi2 - t.step || t.step + lo2 > x) {
            landed = false;
        }
        if landed {
            roots.add(x, x, t.step);
        } else {
            covered.add(h, h, t.step);
        }

        // Where the law turns: the gap up to a root of its derivative holds at most one root.
        let mut k = newton(p, &f1, &f2, &f3, lo2, hi2, h, &mut r, Some(&mut s), &t)?;
        let mut apart = 0.0;
        let two = if k == 2 {
            apart = (r - s).abs();
            if t.step > apart {
                k = 1;
                false
            } else {
                true
            }
        } else {
            false
        };
        if two {
            if t.near_root > (r - h).abs() / apart {
                covered.add(r, h, t.step);
            } else if t.near_root > (s - h).abs() / apart {
                covered.add(s, h, t.step);
            } else {
                covered.add(r, s, t.step);
            }
        } else {
            let mut skip = false;
            if k == 1 {
                if r > hi2 - t.step || t.step + lo2 > r {
                    k = 0;
                }
                skip = width * t.small_gap > size;
            }
            if !skip && k == 1 && h != r {
                covered.add(h, r, t.step);
            }
        }

        // A small gap is closed, bisected first when the law changes sign across it.
        let (mut c0, mut c1) = (h, h);
        if width * t.small_gap > size {
            let fa = eval1(p, f, lo2)?;
            let fb = eval1(p, f, hi2)?;
            c0 = lo2;
            c1 = hi2;
            if 0.0 > fb * fa && !landed {
                let m = bisect(p, f, lo2, hi2, &t)?;
                if t.value > eval1(p, f, m)?.abs() {
                    roots.add(m, m, t.step);
                    c0 = m - t.step;
                    c1 = t.step + m;
                }
            }
        }
        covered.add(c0, c1, t.step);
    }

    let t = DEFAULTS;
    let mut out = Vec::new();
    for m in roots.mid_points() {
        let mut r = 0.0;
        if newton(p, f, &f1, &f2, lo, hi, m, &mut r, None, &t)? > 0
            && t.value > eval1(p, f, r)?.abs()
        {
            out.push(r);
        }
    }
    Ok(out)
}

/// The inputs in `[a, b]` at which `f` is zero (the kernel's `Nroot`), `a` not above `b`.
pub(crate) fn nroot(p: &mut dyn Problems, f: &Law, a: f64, b: f64) -> Result<Vec<f64>> {
    let mut r = covered_roots(p, f, a, b)?;

    // Two roots with nothing larger between them are one.
    'merge: loop {
        let mut i = 1;
        while i < r.len() {
            let m = (r[i - 1] + r[i]) * 0.5;
            let fm = eval1(p, f, m)?.abs();
            let fi = eval1(p, f, r[i])?.abs();
            let fp = eval1(p, f, r[i - 1])?.abs();
            let kept = if fi > fm {
                if fp > fm { m } else { r[i - 1] }
            } else if fp > fm {
                r[i]
            } else {
                i += 1;
                continue;
            };
            r[i - 1] = kept;
            r.remove(i);
            continue 'merge;
        }
        break;
    }

    // A crossing between two neighbours (or an end) that the search skipped.
    let d = f.derivative(p, 0)?;
    'scan: loop {
        let mut before = a;
        let mut i = 0;
        loop {
            let n = r.len();
            let x = if i == n { b } else { r[i] };
            if !in_domain(p, f, &[before])? {
                before += RESABS;
            }
            let fa = eval1(p, f, before)?;
            let fb = eval1(p, f, x)?;
            let da = eval1(p, &d, before)?;
            let db = eval1(p, &d, x)?;
            let mut sa = 0;
            if 0.0 > RESABS + fa || (RESABS > fa.abs() && 0.0 > RESABS + da) {
                sa = -1;
            }
            if fa - RESABS > 0.0 || (RESABS > fa.abs() && da - RESABS > 0.0) {
                sa = 1;
            }
            let mut sb = 0;
            if 0.0 > RESABS + fb || (RESABS > fb.abs() && db - RESABS > 0.0) {
                sb = -1;
            }
            if fb - RESABS > 0.0 || (RESABS > fb.abs() && 0.0 > RESABS + db) {
                sb = 1;
            }
            if sa * sb == -1 && x - before > RESABS + RESABS {
                let m = bisect(p, f, RESABS + before, x - RESABS, &DEFAULTS)?;
                let side = if x - m > m - before {
                    m + before
                } else {
                    m + x
                };
                let away = eval1(p, f, side * 0.5)?;
                let lifts = !(RESABS > away.abs());
                if RESABS > eval1(p, f, m)?.abs() && lifts {
                    r.insert(i, m);
                    continue 'scan;
                }
            }
            i += 1;
            before = x;
            if i > n {
                return Ok(r);
            }
        }
    }
}

/// The input in `[a, b]` at which `f` is greatest (the kernel's `Nmax`): the first of the low
/// end, the high end, the roots of its derivative and its singular points to beat the best
/// before it.
pub(crate) fn nmax(p: &mut dyn Problems, f: &Law, a: f64, b: f64) -> Result<f64> {
    let (lo, hi) = if a > b { (b, a) } else { (a, b) };
    let d = f.derivative(p, 0)?;
    let roots = nroot(p, &d, lo, hi)?;
    let margin = p.version() >= MARGIN_FROM;
    let beats = |v: f64, best: f64| {
        if margin { v - MARGIN > best } else { v > best }
    };
    let mut at = lo;
    let mut best = eval1(p, f, lo)?;
    let top = eval1(p, f, hi)?;
    if beats(top, best) {
        at = hi;
        best = top;
    }
    for x in roots {
        let v = eval1(p, f, x)?;
        if beats(v, best) {
            at = x;
            best = v;
        }
    }
    let s = singularities(p, f, -f64::MAX, f64::MAX)?;
    if let Some(points) = s.at.first() {
        for &x in points {
            let v = eval1(p, f, x)?;
            if beats(v, best) {
                at = x;
                best = v;
            }
        }
    }
    Ok(at)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::problem::Session;
    use crate::str_to_law;

    fn law(text: &str) -> Law {
        str_to_law(text.as_bytes(), &[], &mut { Session::STOP })
            .unwrap()
            .unwrap()
    }

    #[test]
    fn open_sets_join_what_they_meet() {
        let t = 1e-4;
        let mut s = OpenSet::new(0.0, 10.0);
        s.add(1.0, 2.0, t);
        s.add(5.0, 4.0, t);
        assert_eq!(s.parts, vec![[1.0, 2.0], [4.0, 5.0]]);
        assert_eq!(s.hole(), 3.0);
        assert_eq!(s.hole_size(), 2.0);
        s.add(1.5, 4.5, t);
        assert_eq!(s.parts, vec![[1.0, 5.0]]);
        s.add(-3.0, 0.5, t);
        s.add(7.0, 20.0, t);
        assert_eq!(s.parts, vec![[0.0, 0.5], [1.0, 5.0], [7.0, 10.0]]);
        s.add(0.2, 6.0, t);
        assert_eq!(s.parts, vec![[0.0, 6.0], [7.0, 10.0]]);
        s.add(6.5, 7.0, t);
        assert_eq!(s.parts, vec![[0.0, 6.0], [6.5, 10.0]]);
        assert!(!s.is_full(t));
        s.add(6.0, 6.5, t);
        assert!(s.is_full(t));
        assert_eq!(s.mid_points(), vec![5.0]);
        s.add(11.0, 12.0, t);
        assert_eq!(s.parts, vec![[0.0, 10.0]]);
    }

    #[test]
    fn a_point_near_a_stretch_joins_it() {
        let mut s = OpenSet::new(0.0, 1.0);
        s.add(0.5, 0.5, 1e-4);
        s.add(0.50005, 0.50005, 1e-4);
        assert_eq!(s.parts, vec![[0.5, 0.5]]);
        s.add(0.6, 0.6, 1e-4);
        assert_eq!(s.parts, vec![[0.5, 0.5], [0.6, 0.6]]);
    }

    #[test]
    fn roots_of_a_cubic() {
        let s = &mut { Session::STOP };
        let r = nroot(s, &law("(X-0.5)*(X-1.5)*(X-2.25)"), 0.0, 3.0).unwrap();
        assert_eq!(r.len(), 3, "{r:?}");
        for (x, want) in r.iter().zip([0.5, 1.5, 2.25]) {
            assert!((x - want).abs() < 1e-7, "{r:?}");
        }
    }

    #[test]
    fn roots_of_a_sine() {
        let s = &mut { Session::STOP };
        let r = nroot(s, &law("SIN(X)"), 0.5, 10.0).unwrap();
        assert_eq!(r.len(), 3, "{r:?}");
        for (x, k) in r.iter().zip(1..) {
            assert!(
                (x - f64::from(k) * std::f64::consts::PI).abs() < 1e-7,
                "{r:?}"
            );
        }
    }

    #[test]
    fn a_constant_law_has_a_root_only_where_it_is_zero() {
        let s = &mut { Session::STOP };
        assert_eq!(nroot(s, &law("0"), 1.0, 2.0).unwrap(), vec![1.0]);
        assert!(nroot(s, &law("3"), 1.0, 2.0).unwrap().is_empty());
    }

    #[test]
    fn a_law_without_roots_has_none() {
        let s = &mut { Session::STOP };
        assert!(nroot(s, &law("X*X+1"), -2.0, 2.0).unwrap().is_empty());
    }

    #[test]
    fn the_maximum_is_at_a_turning_point_or_an_end() {
        let s = &mut { Session::STOP };
        let x = nmax(s, &law("SIN(X)"), 0.0, 3.0).unwrap();
        assert!((x - std::f64::consts::FRAC_PI_2).abs() < 1e-7, "{x}");
        assert_eq!(nmax(s, &law("X"), 2.0, -1.0).unwrap(), 2.0);
        assert_eq!(nmax(s, &law("-X"), -1.0, 2.0).unwrap(), -1.0);
    }

    #[test]
    fn a_newton_step_through_a_parabola() {
        let s = &mut { Session::STOP };
        let f = law("X*X-4");
        let f1 = f.derivative(s, 0).unwrap();
        let f2 = f1.derivative(s, 0).unwrap();
        let (mut out, mut other) = (0.0, 0.0);
        let k = newton_step(s, &f, &f1, &f2, 1.0, &mut out, Some(&mut other), &DEFAULTS).unwrap();
        assert_eq!((k, out, other), (2, 2.0, -2.0));
        let k = newton_step(s, &f, &f1, &f2, 3.0, &mut out, None, &DEFAULTS).unwrap();
        assert_eq!((k, out), (1, 2.0));
    }
}
