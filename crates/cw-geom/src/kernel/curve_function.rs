//! The kernel's base for functions along a curve: the curve, the parameter range searched,
//! and the tests its root searches share.

use super::curve::KernelCurve;
use super::cvec::{Cvec, NULL_VALUE, RESABS, RESMCH};
use super::function::{RootFunction, find_roots, post_process};
use super::fval::Fval;
use super::interval::Interval;

/// The kernel's evaluation side codes, as the root finder passes them.
const SIDE_LEFT: i32 = 0x4c;
const SIDE_RIGHT: i32 = 0x52;

/// A function along a curve.
#[derive(Clone, Debug)]
pub struct CurveFunction<'a> {
    /// The curve searched.
    pub curve: &'a KernelCurve,
    /// The parameter range searched.
    pub range: Interval,
    /// Whether the function runs along the curve against its parameter.
    pub reversed: bool,
    /// The curve point tolerance, the kernel's absolute resolution unless the function sets
    /// its own.
    pub local_resabs: f64,
    turning: Option<f64>,
    periodic: Option<bool>,
}

#[allow(clippy::neg_cmp_op_on_partial_ord)]
impl<'a> CurveFunction<'a> {
    /// The function along `curve` over `range`; an empty `range` stands for the curve's own
    /// range inside the cube `±10·resabs/resnor` about the origin.
    pub fn new(curve: &'a KernelCurve, range: Interval) -> Self {
        let bc = super::bounded::BoundedCurve::new(curve, range);
        Self {
            curve,
            range: bc.range,
            reversed: false,
            local_resabs: RESABS,
            turning: None,
            periodic: None,
        }
    }

    /// The curve parameter and evaluation side for the function's parameter `t` and the
    /// root finder's side code.
    pub fn curve_param(&self, t: f64, side: i32) -> (f64, i8) {
        let s: i8 = match side {
            SIDE_LEFT => -1,
            SIDE_RIGHT => 1,
            _ => 0,
        };
        if self.reversed { (-t, -s) } else { (t, s) }
    }

    /// The curve point for the sample `v`.
    pub fn cvec(&self, v: &Fval) -> Cvec<'a> {
        let t = if self.reversed { -v.t } else { v.t };
        Cvec::new(self.curve, t, v.side)
    }

    /// The kernel's test that two samples are the same: within `1e-11` in parameter, or
    /// within a parameter step of at most 1 over which the first point's speed moves less
    /// than the point tolerance and the two points lie within it.
    pub fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool {
        let dt = b.t - a.t;
        if dt < 1e-11 {
            return true;
        }
        if dt > 1.0 {
            return false;
        }
        let lr = self.local_resabs;
        let mut ca = self.cvec(a);
        let d = ca.d(1);
        let (dx, dy, dz) = (d[0], d[1], d[2]);
        if !(dt * dy * dt * dy + dt * dx * dt * dx + dt * dz * dt * dz <= lr * lr) {
            return false;
        }
        let mut cb = self.cvec(b);
        let (pa, pb) = (ca.p(), cb.p());
        let ex = pa[0] - pb[0];
        if !(ex <= lr && -lr <= ex) {
            return false;
        }
        let ey = pa[1] - pb[1];
        if !(ey <= lr && -lr <= ey) {
            return false;
        }
        let ez = pa[2] - pb[2];
        ez <= lr && -lr <= ez && ey * ey + ex * ex + ez * ez <= lr * lr
    }

    /// The kernel's test that the sample `v` and the parameter `t`, a step `dt` away, are the
    /// same: within `1e-11`, or within a step of at most 1 over which the point moves, to
    /// first and to second order, less than the point tolerance.
    pub fn fval_equals_param(&self, v: &Fval, dt: f64) -> bool {
        if dt < 1e-11 {
            return true;
        }
        if dt > 1.0 {
            return false;
        }
        let lr = self.local_resabs;
        let mut c = self.cvec(v);
        let d = c.d(1);
        if !(dt * d[1] * dt * d[1] + dt * d[0] * dt * d[0] + dt * d[2] * dt * d[2] <= lr * lr) {
            return false;
        }
        let e = c.d(2);
        let h = dt * 0.5 * dt;
        h * e[1] * h * e[1] + h * e[0] * h * e[0] + h * e[2] * h * e[2] <= lr * lr
    }

    /// Whether the range searched is one whole period of a periodic curve.
    pub fn periodic(&mut self) -> bool {
        if let Some(p) = self.periodic {
            return p;
        }
        let p = self.curve.periodic()
            && (self.range.length() - self.curve.param_period()).abs() <= RESABS;
        self.periodic = Some(p);
        p
    }

    /// Whether the range searched closes on itself.
    pub fn closed(&mut self) -> bool {
        if self.periodic() {
            return true;
        }
        self.curve.closed()
            && !self.curve.periodic()
            && (self.curve.param_range().length() - self.range.length()).abs() <= RESABS
    }

    /// The function's period: the curve's, when the range searched is a whole period.
    pub fn period(&mut self) -> f64 {
        if self.periodic() {
            self.curve.param_period()
        } else {
            NULL_VALUE
        }
    }

    /// How far the curve's direction turns over the range searched: none for a straight, the
    /// range's length for an ellipse.
    pub fn turning_angle(&mut self) -> f64 {
        if let Some(a) = self.turning {
            return a;
        }
        let a = match self.curve {
            KernelCurve::Straight { .. } => 0.0,
            KernelCurve::Ellipse { .. } => self.range.length(),
            KernelCurve::Spline { .. } => super::spline_curve::turning_angle(self.curve, &{
                if self.reversed {
                    self.range.negated()
                } else {
                    self.range
                }
            }),
            KernelCurve::Evaluated { curve, .. } => curve.turning_angle(&{
                if self.reversed {
                    self.range.negated()
                } else {
                    self.range
                }
            }),
        };
        self.turning = Some(a);
        a
    }

    /// Whether `[lo, hi]` (`hi` absent for the whole range) is short enough, or the curve
    /// straight enough over the range, for the root search to treat it in one piece.
    pub fn safe_interval(&mut self, lo: &Fval, hi: Option<&Fval>) -> bool {
        let whole = match hi {
            None => true,
            Some(h) => self.range.length() * 0.5 <= h.t - lo.t,
        };
        !(whole && self.turning_angle() >= std::f64::consts::PI)
    }
}

/// The kernel's `CURVE_FUNCTION::coincident_region`: `[lo, hi]` is one coincident stretch
/// when both ends are roots, the two samples are not the same, and a crawl from `lo`
/// reaches `hi` staying on the zero band.
pub fn curve_coincident_region<F: RootFunction + ?Sized>(f: &mut F, lo: &Fval, hi: &Fval) -> bool {
    f.zero(lo)
        && f.zero(hi)
        && !f.fvals_equal(lo, hi)
        && super::function::crawl(f, lo, hi).0 == super::function::Crawl::Reached
}

/// A root function along a curve: the kernel's `CURVE_FUNCTION` and the functions built on it.
pub trait CurveRoot<'a>: RootFunction {
    /// The curve function underneath.
    fn curve_fn(&self) -> &CurveFunction<'a>;

    /// The sample at the curve point `c` (the function's parameter is `c`'s, mapped back
    /// when the function runs against the curve); `None` where it cannot be evaluated.
    fn sample(&mut self, c: &mut Cvec<'a>) -> Option<Fval>;

    /// Whether the root search may treat `[lo, hi]` as one interval (the kernel's
    /// `safe_interval`); the functions in use say yes.
    fn safe_interval(&mut self, _lo: &Fval, _hi: &Fval) -> bool {
        true
    }

    /// Called before a marching step from `lo`: with the step's end when the interval is
    /// safe, otherwise with none and `open` set.
    fn prepare_step(&mut self, _lo: &Fval, _hi: Option<&Fval>, _open: bool) {}

    /// The sample at the curve point for the function's parameter `t` on side `side`.
    fn sample_at(&mut self, t: f64, side: i8) -> Option<Fval> {
        let cf = self.curve_fn();
        let (ct, cs) = if cf.reversed { (-t, -side) } else { (t, side) };
        let mut c = Cvec::new(cf.curve, ct, cs);
        self.sample(&mut c)
    }

    /// The kernel's `change_side` of a sample: re-evaluated on the other side when it was
    /// taken on one.
    fn change_side(&mut self, v: &mut Fval) {
        if v.side != 0 {
            let cf = self.curve_fn();
            let t = if cf.reversed { -v.t } else { v.t };
            let mut c = Cvec::new(cf.curve, t, -v.side);
            if let Some(w) = self.sample(&mut c) {
                *v = w;
            }
        }
    }
}

/// The length of a vector, as the kernel's `vector::len` sums it.
pub fn vlen(a: [f64; 3]) -> f64 {
    ((a[0] * a[0] + a[1] * a[1]) + a[2] * a[2]).sqrt()
}

/// The SSE `minsd` and `maxsd`: the first operand when it compares below (above) the second,
/// otherwise the second.
pub fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// Whether the kernel's cubic consistency check sends the step between `a` and `b` to be
/// split at its middle: the second derivatives of the Hermite cubic through the two samples
/// disagree by more than half with the samples' own, on the side where the sign matters.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn cubic_inconsistent(a: &Fval, b: &Fval) -> bool {
    let n = NULL_VALUE;
    let (fa, da, dda) = (a.f[0], a.f[1], a.f[2]);
    let (fb, db, ddb) = (b.f[0], b.f[1], b.f[2]);
    if da == n || db == n {
        return true;
    }
    let h = b.t - a.t;
    if 1e-5 > h {
        return false;
    }
    let ca = ((fb - fa) * 6.0) / (h * h) - (db + db + da * 4.0) / h;
    if dda != n && (ca - dda).abs() > ca.abs() * 0.5 && (fa >= 0.0) != (dda > 0.0) {
        return true;
    }
    let cb = ((db - da) + (db - da)) / h - ca;
    if ddb == n {
        return false;
    }
    (cb - ddb).abs() > cb.abs() * 0.5 && (fb >= 0.0) != (ddb > 0.0)
}

/// The kernel's `CURVE_FUNCTION::seek`: marches from `lo` to `hi` in steps the curve turns
/// less than about `acos 0.92` over (and at most `0.4 / |T′|` long), stopping at the spline's
/// knots, and searches each step for roots; then post-processes the roots. `parts`, when
/// positive, caps the step at that fraction of the span.
#[allow(clippy::neg_cmp_op_on_partial_ord, clippy::too_many_lines)]
pub fn seek<'a, F: CurveRoot<'a> + ?Sized>(f: &mut F, lo: &Fval, hi: &Fval, parts: i32) {
    if lo.t > hi.t - RESMCH {
        find_roots(f, lo, hi);
        return;
    }
    let curve = f.curve_fn().curve;
    let (knots, cubic_check): (Vec<f64>, bool) = match curve {
        KernelCurve::Spline { curve, .. } => (curve.knots().to_vec(), curve.degree() > 3),
        KernelCurve::Evaluated { curve, .. } => curve.seek_knots().unwrap_or_default(),
        _ => (Vec::new(), false),
    };
    let knots_on = match curve {
        KernelCurve::Spline { .. } => true,
        KernelCurve::Evaluated { curve, .. } => curve.seek_knots().is_some(),
        _ => false,
    };
    let mut step0 = hi.t - lo.t;
    if parts > 0 {
        step0 /= f64::from(parts);
    }
    let mut limit: i64 = 1000;
    if knots_on && knots.len() as i64 > limit {
        limit = ((knots.len() as f64) * 1.1).ceil() as i64;
    }
    let mut tt_len = NULL_VALUE;
    let mut cos = 0.1;
    let mut prev: Option<Fval> = Some(*lo);
    if f.safe_interval(lo, hi) {
        f.prepare_step(lo, Some(hi), false);
    } else {
        f.prepare_step(lo, None, true);
    }
    let mut prev_t = lo.t;
    if !(hi.t > prev_t) {
        post_process(f);
        return;
    }
    let mut count: i64 = 1;
    if limit < 1 {
        post_process(f);
        return;
    }
    loop {
        let mut x6 = hi.t - prev_t;
        if let Some(p) = &prev {
            let mut c = f.curve_fn().cvec(p);
            tt_len = vlen(c.tangent_rate());
        }
        if tt_len > RESMCH {
            x6 = 0.4 / tt_len;
        }
        let mut t = minsd(step0, x6) + prev_t;
        if t > hi.t - RESMCH {
            t = hi.t;
        }
        let mut pulled = knots_on && pull_back(prev_t, &mut t, &knots);
        let mut cur: Option<Fval> = if t == hi.t { Some(*hi) } else { None };
        let target = t;
        let mut iter = 0;
        loop {
            let mut c = match &cur {
                Some(v) => f.curve_fn().cvec(v),
                None => {
                    let cf = f.curve_fn();
                    let side = if pulled { -1 } else { 0 };
                    let ct = if cf.reversed { -t } else { t };
                    Cvec::new(cf.curve, ct, side)
                }
            };
            let tc = c.tangent();
            if let Some(p) = &prev {
                let mut pc = f.curve_fn().cvec(p);
                let tp = pc.tangent();
                cos = (tc[1] * tp[1] + tp[0] * tc[0]) + tc[2] * tp[2];
            }
            if cos == 0.0 {
                if tc == [0.0; 3] {
                    cos = 1.0;
                }
            } else if !cos.is_finite() {
                cos = 1.0;
            }
            let mut accept = false;
            if prev.is_none() || !(cos < 0.92) {
                if cur.is_some() {
                    accept = true;
                } else {
                    match f.sample(&mut c) {
                        Some(v) => {
                            cur = Some(v);
                            accept = true;
                        }
                        None => {
                            if f.state().abort == 1 {
                                accept = true;
                            } else {
                                f.state().abort = 0;
                                iter += 1;
                                t = (t - prev_t) * 0.5 + prev_t;
                            }
                        }
                    }
                }
            }
            if accept {
                break;
            }
            let d = t - prev_t;
            if !(d > RESMCH) {
                break;
            }
            if 0.92 > cos {
                cur = None;
                cos = maxsd(0.1, cos);
                let ang = if cos > 1.0 {
                    0.0
                } else if -1.0 > cos {
                    std::f64::consts::PI
                } else {
                    cw_math::libm::acos(cos)
                };
                let nt = ((d * 0.95) * 0.4) / ang + prev_t;
                if t == nt {
                    break;
                }
                t = nt;
            }
            pulled = false;
            if iter >= 100 {
                break;
            }
        }
        if !(RESMCH < t - prev_t) {
            if prev.is_none() && cur.is_none() {
                t = target;
                advance(f, &mut prev, cur, hi, t);
            } else {
                // Too short a step: move just past it and start again from there.
                if cur.is_some_and(|c| c != *hi) {
                    cur = None;
                }
                t += RESMCH + RESMCH;
                let v = f.sample_at(t, 0);
                if f.state().abort == 3 {
                    return;
                }
                match v {
                    None => {
                        if let Some(p) = prev
                            && p != *lo
                        {
                            open_step(f, &p, cur.as_ref());
                        }
                        prev = None;
                    }
                    Some(v) => {
                        prev = Some(v);
                        open_step(f, &v, cur.as_ref());
                    }
                }
            }
        } else if let (Some(p), Some(mut c)) = (prev, cur) {
            if cubic_check && cubic_inconsistent(&p, &c) {
                t = (p.t + c.t) * 0.5;
                match f.fval(t, 0x55) {
                    Some(m) => c = m,
                    None => t = c.t,
                }
            }
            find_roots(f, &p, &c);
            if f.state().abort == 3 {
                return;
            }
            advance(f, &mut prev, Some(c), hi, t);
        } else {
            advance(f, &mut prev, cur, hi, t);
        }
        prev_t = t;
        if !(hi.t > prev_t) {
            break;
        }
        count += 1;
        if count > limit {
            break;
        }
    }
    post_process(f);
}

/// The step that ends at a sample that could not be searched from: prepare the next step
/// from `p`.
fn open_step<'a, F: CurveRoot<'a> + ?Sized>(f: &mut F, p: &Fval, cur: Option<&Fval>) {
    match cur {
        Some(c) if f.safe_interval(p, c) => f.prepare_step(p, Some(c), false),
        _ => f.prepare_step(p, None, true),
    }
}

/// Ends a marching step at `cur`: prepares the next step from the old start, makes `cur`
/// the new start and, short of `hi`, re-takes it on the other side.
fn advance<'a, F: CurveRoot<'a> + ?Sized>(
    f: &mut F,
    prev: &mut Option<Fval>,
    cur: Option<Fval>,
    hi: &Fval,
    t: f64,
) {
    if let Some(p) = *prev {
        match &cur {
            Some(c) if f.safe_interval(&p, c) => f.prepare_step(&p, Some(c), true),
            _ => f.prepare_step(&p, None, true),
        }
    }
    let mut cur = cur;
    if let Some(c) = &mut cur
        && hi.t > t
    {
        f.change_side(c);
    }
    *prev = cur;
}

/// The knot pull-back of a step on a spline that runs with its knots.
fn pull_back(prev: f64, t: &mut f64, knots: &[f64]) -> bool {
    super::spline_curve::pull_back_to_knot(false, None, prev, t, knots)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::{Point3, Vector3};

    fn circle() -> KernelCurve {
        KernelCurve::Ellipse {
            centre: Point3::new(0.0, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(1.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::unbounded(),
        }
    }

    #[test]
    fn a_whole_circle_is_periodic_and_turns_a_full_turn() {
        let c = circle();
        let mut f = CurveFunction::new(&c, Interval::empty_interval());
        assert!(f.periodic() && f.closed());
        assert_eq!(f.period(), std::f64::consts::TAU);
        assert_eq!(f.turning_angle(), std::f64::consts::TAU);
        let lo = Fval::new(-1.0, 0.0, 0.0, 0.0, 0);
        assert!(!f.safe_interval(&lo, None));
        // A short piece is safe whatever the curve does over the whole range.
        let hi = Fval::new(-0.5, 0.0, 0.0, 0.0, 0);
        assert!(f.safe_interval(&lo, Some(&hi)));
    }

    #[test]
    fn samples_are_equal_within_the_point_tolerance() {
        let l = KernelCurve::Straight {
            root: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::new(1.0, 0.0, 0.0),
            scale: 1.0,
            subset: Interval::unbounded(),
        };
        let f = CurveFunction::new(&l, Interval::new(0.0, 10.0));
        let a = Fval::new(1.0, 0.0, 0.0, 0.0, 0);
        assert!(f.fvals_equal(&a, &Fval::new(1.0 + 5e-12, 0.0, 0.0, 0.0, 0)));
        assert!(f.fvals_equal(&a, &Fval::new(1.0 + 5e-7, 0.0, 0.0, 0.0, 0)));
        assert!(!f.fvals_equal(&a, &Fval::new(1.0 + 2e-6, 0.0, 0.0, 0.0, 0)));
        assert!(f.fval_equals_param(&a, 5e-7));
        assert!(!f.fval_equals_param(&a, 2e-6));
        assert!(!f.fvals_equal(&a, &Fval::new(3.0, 0.0, 0.0, 0.0, 0)));
    }

    #[test]
    fn a_reversed_function_runs_against_the_curve() {
        let c = circle();
        let mut f = CurveFunction::new(&c, Interval::empty_interval());
        f.reversed = true;
        assert_eq!(f.curve_param(0.5, SIDE_LEFT), (-0.5, 1));
        assert_eq!(f.curve_param(0.5, SIDE_RIGHT), (-0.5, -1));
        assert_eq!(f.curve_param(0.5, 0x55), (-0.5, 0));
    }

    /// The curve's height above the plane `y = h`, as a root function along the curve.
    struct Height<'a> {
        cf: CurveFunction<'a>,
        state: crate::kernel::function::Finder,
        h: f64,
    }

    impl RootFunction for Height<'_> {
        fn state(&mut self) -> &mut crate::kernel::function::Finder {
            &mut self.state
        }
        fn epsilon(&self) -> f64 {
            1e-10
        }
        fn fval(&mut self, t: f64, side: i32) -> Option<Fval> {
            let (_, s) = self.cf.curve_param(t, side);
            self.sample_at(t, s)
        }
        fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool {
            self.cf.fvals_equal(a, b)
        }
        fn coincident_region(&mut self, lo: &Fval, hi: &Fval) -> bool {
            curve_coincident_region(self, lo, hi)
        }
    }

    impl<'a> CurveRoot<'a> for Height<'a> {
        fn curve_fn(&self) -> &CurveFunction<'a> {
            &self.cf
        }
        fn sample(&mut self, c: &mut Cvec<'a>) -> Option<Fval> {
            let p = c.p();
            let d1 = c.d(1);
            let d2 = c.d(2);
            let mut v = Fval::new(c.t, p[1] - self.h, d1[1], d2[1], 0);
            v.side = c.side;
            Some(v)
        }
    }

    #[test]
    fn a_curve_lying_in_the_zero_band_is_one_coincident_region() {
        let flat = KernelCurve::Straight {
            root: Point3::new(0.0, 0.5, 0.0),
            direction: Vector3::new(1.0, 0.0, 0.0),
            scale: 1.0,
            subset: Interval::unbounded(),
        };
        let mut f = Height {
            cf: CurveFunction::new(&flat, Interval::new(0.0, 2.0)),
            state: crate::kernel::function::Finder::default(),
            h: 0.5,
        };
        let (lo, hi) = (f.fval(0.0, 0).unwrap(), f.fval(2.0, 0).unwrap());
        assert!(f.coincident_region(&lo, &hi));
        assert!(!f.coincident_region(&lo, &lo));
        let c = circle();
        let mut g = Height {
            cf: CurveFunction::new(&c, Interval::new(-3.0, 3.0)),
            state: crate::kernel::function::Finder::default(),
            h: 0.5,
        };
        let (a, b) = (g.fval(-3.0, 0).unwrap(), g.fval(3.0, 0).unwrap());
        assert!(!g.coincident_region(&a, &b));
    }

    #[test]
    fn seeking_along_a_circle_finds_both_crossings() {
        let c = circle();
        let mut f = Height {
            cf: CurveFunction::new(&c, Interval::new(-3.0, 3.0)),
            state: crate::kernel::function::Finder::default(),
            h: 0.5,
        };
        let lo = f.fval(-3.0, 0).unwrap();
        let hi = f.fval(3.0, 0).unwrap();
        seek(&mut f, &lo, &hi, 0);
        let ts: Vec<f64> = f.state.roots.iter().map(|r| r.t()).collect();
        assert_eq!(ts.len(), 2, "{ts:?}");
        let pi = std::f64::consts::PI;
        assert!((ts[0] - pi / 6.0).abs() < 1e-9, "{ts:?}");
        assert!((ts[1] - 5.0 * pi / 6.0).abs() < 1e-9, "{ts:?}");
    }
}
