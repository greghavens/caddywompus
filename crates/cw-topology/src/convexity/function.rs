//! A real function of one parameter and the search for its roots, extremes
//! and zero stretches over an interval.
//!
//! The search splits the interval at extremes and points of inflection
//! until each piece is monotonic, then closes on each sign change with a
//! guarded Newton, secant and bisection iteration. The roots it finds are
//! kept in order, each with the side the function enters and leaves it
//! from, and stretches where the function stays at zero are kept as one
//! root with the far end of the stretch.

use super::triple::NULL;

/// The normal resolution: the smallest parameter or value difference the
/// search tells apart.
pub const RESNOR: f64 = 1e-10;

/// The absolute resolution: the positional tolerance.
pub const RESABS: f64 = 1e-6;

/// The side a value is taken from where the function may jump.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// From below the parameter.
    Left,
    /// From above the parameter.
    Right,
    /// Either side.
    Unknown,
}

/// What a value is known to be (bits; a value may be several).
pub mod kind {
    /// A root of the function.
    pub const ROOT: u32 = 1;
    /// An extreme of the function (where its derivative vanishes).
    pub const EXTREME: u32 = 2;
    /// An end of the interval searched.
    pub const BOUND: u32 = 4;
}

/// The function, its first two derivatives and what is known about it at
/// one parameter, with the evaluator's own data there.
#[derive(Clone, Debug, PartialEq)]
pub struct Fval<D> {
    /// The parameter.
    pub t: f64,
    /// The function (`NULL` where it could not be evaluated).
    pub f: f64,
    /// The first derivative (`NULL` where unknown).
    pub df: f64,
    /// The second derivative (`NULL` where unknown).
    pub d2f: f64,
    /// What the value is known to be, a set of [`kind`] bits.
    pub kind: u32,
    /// The evaluator's data at the parameter.
    pub data: D,
}

impl<D: Default> Default for Fval<D> {
    fn default() -> Self {
        Self {
            t: NULL,
            f: 0.0,
            df: 0.0,
            d2f: 0.0,
            kind: 0,
            data: D::default(),
        }
    }
}

impl<D> Fval<D> {
    /// The value is a root.
    #[must_use]
    pub const fn is_root(&self) -> bool {
        self.kind & kind::ROOT != 0
    }

    /// The value is an extreme.
    #[must_use]
    pub const fn is_extreme(&self) -> bool {
        self.kind & kind::EXTREME != 0
    }

    /// The value is an end of the interval.
    #[must_use]
    pub const fn is_bound(&self) -> bool {
        self.kind & kind::BOUND != 0
    }

    /// Marks the value a root.
    pub fn set_root(&mut self) {
        self.kind |= kind::ROOT;
    }

    /// Marks the value an extreme.
    pub fn set_extreme(&mut self) {
        self.kind |= kind::EXTREME;
    }

    /// Marks the value an end of the interval.
    pub fn set_bound(&mut self) {
        self.kind |= kind::BOUND;
    }
}

/// The side of zero the function is on as it enters or leaves a root.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RootType {
    /// Above zero.
    Above,
    /// Below zero.
    Below,
    /// At an end of the interval.
    Bound,
    /// Not known yet.
    Unset,
}

impl RootType {
    /// The side `f` is on.
    #[must_use]
    pub fn of(f: f64) -> Self {
        if f <= 0.0 { Self::Below } else { Self::Above }
    }
}

/// A root, or a stretch where the function stays at zero.
#[derive(Clone, Debug, PartialEq)]
pub struct Root<D> {
    /// The side the function enters from.
    pub entry: RootType,
    /// The side the function leaves to.
    pub leave: RootType,
    /// The root (the start of the stretch).
    pub fval: Fval<D>,
    /// The end of the stretch, for a stretch.
    pub coi: Option<Fval<D>>,
}

impl<D> Root<D> {
    /// The root's parameter.
    #[must_use]
    pub const fn t(&self) -> f64 {
        self.fval.t
    }
}

/// How a crawl along the function ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CrawlCode {
    /// The function stayed at zero all the way.
    Succeeded,
    /// The function left zero.
    Failed,
    /// An evaluation failed.
    Aborted,
    /// The crawl made no progress.
    Stalled,
}

/// The search's working state, shared by every function.
#[derive(Clone, Debug)]
pub struct FunctionState<D> {
    /// The value tolerance: values smaller than this are zero.
    pub tol: f64,
    /// Stop with status 3 at the first root found.
    pub stop_at_root: bool,
    /// The last evaluation.
    pub work: Fval<D>,
    /// The last value known not to be a root, which classifies the next
    /// root's entry.
    pending: Option<Fval<D>>,
    /// Keep the last value a crawl found off zero (to split the search).
    keep_split: bool,
    /// The last value a crawl found off zero.
    split: Option<Fval<D>>,
    /// The first root this search stored.
    current: Option<usize>,
    /// The number of searches made.
    pub calls: i32,
    /// The search's status: 0 while all is well, nonzero after an
    /// evaluation failed (2 for a failed step) or the search was stopped
    /// (3).
    pub status: i32,
    /// Outside a crawl.
    outside_crawl: bool,
    /// The step a crawl last took where nothing else sized it.
    hint: f64,
    /// The number of subdivisions a maximum search may still make.
    budget: i32,
    /// The roots found, in order.
    pub roots: Vec<Root<D>>,
}

impl<D: Default> FunctionState<D> {
    /// A fresh state with value tolerance `tol`.
    #[must_use]
    pub fn new(tol: f64) -> Self {
        Self {
            tol,
            stop_at_root: false,
            work: Fval::default(),
            pending: None,
            keep_split: false,
            split: None,
            current: None,
            calls: 0,
            status: 0,
            outside_crawl: true,
            hint: NULL,
            budget: -1,
            roots: Vec::new(),
        }
    }

    /// Forgets the roots found.
    pub fn strip(&mut self) {
        self.roots.clear();
        self.outside_crawl = true;
        self.calls = 0;
    }
}

/// A function the search runs over.
pub trait Function {
    /// The evaluator's data kept with each value.
    type Data: Clone + Default;

    /// The search state.
    fn state(&self) -> &FunctionState<Self::Data>;

    /// The search state, to change.
    fn state_mut(&mut self) -> &mut FunctionState<Self::Data>;

    /// Evaluates the function at `t` from `side` into the state's working
    /// value; `false` where there is no value there.
    fn fval(&mut self, t: f64, side: Side) -> bool;

    /// A root at an end of the interval merges with the roots beside it.
    fn merges_bounds(&self) -> bool {
        true
    }

    /// A stretch at zero grows over the roots that follow it.
    fn extends_coi(&self) -> bool {
        true
    }

    /// Gets ready to search between `a` and `b`.
    fn prepare(&mut self, _a: &Fval<Self::Data>, _b: &Fval<Self::Data>) {}

    /// The value is zero.
    fn zero(&self, v: &Fval<Self::Data>) -> bool {
        let tol = self.state().tol;
        v.f < tol && -tol < v.f
    }

    /// The function is flat at the value.
    fn flat(&self, v: &Fval<Self::Data>) -> bool {
        v.df < RESABS && -RESABS < v.df
    }

    /// The two values are at the same point.
    fn fvals_equal(&self, a: &Fval<Self::Data>, b: &Fval<Self::Data>) -> bool {
        b.t - a.t < RESNOR
    }

    /// The value is at parameter `t`.
    fn fvals_equal_at(&self, a: &Fval<Self::Data>, t: f64) -> bool {
        t - a.t < RESNOR
    }

    /// Parameter `t` is at the value.
    fn fvals_equal_from(&self, t: f64, a: &Fval<Self::Data>) -> bool {
        a.t - t < RESNOR
    }

    /// The function's period (`NULL` when it is not periodic).
    fn period(&self) -> f64 {
        NULL
    }

    /// The function stays at zero from `a` to `b`.
    fn coincident_region(&mut self, a: &Fval<Self::Data>, b: &Fval<Self::Data>) -> bool {
        if self.zero(a) && self.flat(a) && self.zero(b) && self.flat(b) && !self.fvals_equal(a, b) {
            let (code, _) = crawl(self, a, b);
            return code == CrawlCode::Succeeded;
        }
        false
    }

    /// The function behaves like a cubic between `a` and `b` (its second
    /// derivatives are no larger than a cubic through the two ends would
    /// give).
    fn cubic_like(&self, a: &Fval<Self::Data>, b: &Fval<Self::Data>) -> bool {
        if (a.d2f == NULL && b.d2f == NULL) || b.t - a.t < 1e-11 {
            return true;
        }
        let dt = b.t - a.t;
        let slope = (b.df - a.df) * dt;
        let tol = self.state().tol;
        let cubic = (b.f - a.f) * 6.0 - (a.df + b.df) * dt * 3.0;
        if a.d2f != NULL {
            let bound = (((slope + cubic) / (dt * dt)).abs() * 10.0).max(tol);
            if bound <= a.d2f.abs() {
                return false;
            }
        }
        if b.d2f != NULL {
            let bound = (((slope - cubic) / (dt * dt)).abs() * 10.0).max(tol);
            if bound <= b.d2f.abs() {
                return false;
            }
        }
        true
    }
}

/// The working value, or `None` where the last evaluation gave none.
fn eval<F: Function + ?Sized>(f: &mut F, t: f64, side: Side) -> Option<Fval<F::Data>> {
    f.fval(t, side).then(|| f.state().work.clone())
}

/// The side to evaluate `t` from when it lies within the normal
/// resolution of an end of `[lo, hi]`.
fn side_within(t: f64, lo: f64, hi: f64) -> Side {
    if t < lo {
        Side::Right
    } else if hi < t {
        Side::Left
    } else {
        Side::Unknown
    }
}

/// The parameter step from a value `(f, df, d2f)` that brings the function
/// within `tol` of zero (by the quadratic through the value), capped at
/// 1.1 times the last step and floored at the normal resolution. `hint`
/// sizes the step where nothing else does (and doubles); `max` is the
/// largest step.
fn crawl_step(f: f64, df: f64, d2f: f64, tol: f64, hint: &mut f64, max: f64) -> f64 {
    let res = RESNOR;
    let step = 'step: {
        if d2f == NULL || d2f.abs() <= res {
            if df != NULL && res < df.abs() {
                let target = if df <= 0.0 { -tol } else { tol };
                break 'step (target - f) / df;
            }
            if d2f == NULL && *hint != NULL {
                let h = *hint;
                *hint = h + h;
                break 'step h;
            }
        } else {
            let up = f + tol;
            let up2 = up + up;
            let down2 = (f - tol) + (f - tol);
            let disc_up = df * df - up2 * d2f;
            let disc_down = df * df - down2 * d2f;
            if 0.0 <= disc_up {
                if 0.0 <= disc_down {
                    if df <= 0.0 {
                        let q = df - disc_up.sqrt();
                        if (res * up2).abs() < q.abs() {
                            break 'step -up2 / q;
                        }
                    } else {
                        let s = disc_down.sqrt();
                        if (down2 * res).abs() < (s + df).abs() {
                            break 'step -down2 / (s + df);
                        }
                    }
                    break 'step 0.0;
                }
                let s = disc_up.sqrt();
                if 0.0 <= df {
                    let mut step = -(s + df) / d2f;
                    if (res * d2f).abs() < df.abs() {
                        let linear = (tol - f) / df;
                        if linear.abs() < step.abs() {
                            step = linear;
                        }
                    }
                    break 'step step;
                }
                break 'step up2 / (s - df);
            }
            if 0.0 <= disc_down {
                let s = disc_down.sqrt();
                if df <= 0.0 {
                    let mut step = (s - df) / d2f;
                    if (res * d2f).abs() < df.abs() && (-up / df).abs() < step.abs() {
                        step = -up / df;
                    }
                    break 'step step;
                }
                break 'step -down2 / (s + df);
            }
        }
        max
    };
    let capped = if step * 1.1 <= max { step * 1.1 } else { max };
    if res <= capped { capped } else { res }
}

/// Where a crawl stopped.
#[derive(Clone, Debug)]
pub enum CrawlEnd<D> {
    /// At the start.
    Start,
    /// At the end it aimed for.
    End,
    /// At a value it evaluated.
    At(Fval<D>),
    /// Where the last evaluation failed.
    Nowhere,
}

/// Crawls from `a` toward `b` while the function stays within its
/// tolerance of zero; returns how it ended and where it stopped.
pub fn crawl<F: Function + ?Sized>(
    f: &mut F,
    a: &Fval<F::Data>,
    b: &Fval<F::Data>,
) -> (CrawlCode, CrawlEnd<F::Data>) {
    if f.fvals_equal(a, b) {
        return (CrawlCode::Succeeded, CrawlEnd::End);
    }
    let mut hint = f.state().hint;
    let mut code = CrawlCode::Succeeded;
    let mut max = (b.t - a.t) * 0.5;
    f.prepare(a, b);
    let guard = f.state().outside_crawl;
    f.state_mut().outside_crawl = false;
    let mut end: CrawlEnd<F::Data>;
    let tol = f.state().tol;
    let mut step = crawl_step(a.f, a.df, a.d2f, tol, &mut hint, max);
    let mut t = a.t;
    let mut fails = 0;
    let mut last = a.t;
    let mut back = NULL;
    let mut iter = 0;
    let finish = |f: &mut F, code, end| {
        if guard {
            f.state_mut().outside_crawl = true;
        }
        (code, end)
    };
    loop {
        t += step;

        let reached = if step * 0.01 <= b.t - t {
            false
        } else {
            let mut beyond = true;
            if max - RESNOR < step {
                if back == NULL {
                    back = crawl_step(b.f, -b.df, b.d2f, tol, &mut hint, max);
                }
                step += (b.t - back) - t;
                if RESNOR < step {
                    t = b.t - back;
                    beyond = false;
                }
            }
            beyond
        };
        let at: Option<Fval<F::Data>>;
        if reached {
            t = b.t;
            end = CrawlEnd::End;
            at = Some(b.clone());
        } else {
            let mut v = eval(f, t, Side::Unknown);
            end = v.clone().map_or(CrawlEnd::Nowhere, CrawlEnd::At);
            let mut aborted = false;
            match f.state().status {
                0 => {
                    if v.is_none() {
                        aborted = true;
                    }
                }
                2 => {
                    let mut tries = 0;
                    loop {
                        step *= 0.5;
                        f.state_mut().status = 0;
                        t -= step;
                        v = eval(f, t, Side::Unknown);
                        end = v.clone().map_or(CrawlEnd::Nowhere, CrawlEnd::At);
                        let status = f.state().status;
                        if status == 0 {
                            aborted = v.is_none();
                            break;
                        }
                        tries += 1;
                        if status == 1 || 3 < tries {
                            aborted = true;
                            break;
                        }
                    }
                }
                _ => aborted = true,
            }
            if aborted {
                let back_at = eval(f, last, Side::Unknown);
                end = back_at.map_or(CrawlEnd::Start, CrawlEnd::At);
                code = CrawlCode::Aborted;
                if iter < 1000 {
                    return finish(f, code, end);
                }
                break;
            }
            at = v;
        }
        let at = at.expect("a value");
        if f.zero(&at) {
            if matches!(end, CrawlEnd::End) {
                if iter < 1000 {
                    return finish(f, code, end);
                }
                break;
            }
            step = crawl_step(at.f, at.df, at.d2f, f.state().tol, &mut hint, max);
            last = t;
        } else {
            if f.state().keep_split {
                f.state_mut().split = Some(at.clone());
            }
            if at.f.abs() <= tol + tol {
                code = CrawlCode::Failed;
            } else {
                step = ((tol / at.f.abs()).cbrt() - 1.0) * (t - last);
                fails += 1;
                if fails < 11 || RESNOR <= (t - last) + step {
                    max *= 0.5;
                    iter += 1;
                    if iter < 1000 {
                        continue;
                    }
                    break;
                }
                let back_at = eval(f, last, Side::Unknown);
                end = back_at.map_or(CrawlEnd::Start, CrawlEnd::At);
                code = CrawlCode::Stalled;
            }
            if iter < 1000 {
                return finish(f, code, end);
            }
            break;
        }
        iter += 1;
        if 1000 <= iter {
            break;
        }
    }
    finish(f, CrawlCode::Stalled, end)
}

/// One end of a bracket an iteration narrows: parameter, value, slope.
#[derive(Clone, Copy, Debug)]
struct End {
    t: f64,
    f: f64,
    df: f64,
}

impl End {
    fn of<D>(v: &Fval<D>) -> Self {
        Self {
            t: v.t,
            f: v.f,
            df: v.df,
        }
    }
}

/// Which value an iteration last stood on.
enum Cur {
    A,
    B,
    Work,
}

/// Marks the value the iteration stood on with `mark` and returns it.
fn take<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
    cur: &Cur,
    mark: fn(&mut Fval<F::Data>),
) -> Fval<F::Data> {
    match cur {
        Cur::A => {
            mark(a);
            a.clone()
        }
        Cur::B => {
            mark(b);
            b.clone()
        }
        Cur::Work => {
            let w = &mut f.state_mut().work;
            mark(w);
            w.clone()
        }
    }
}

/// The extreme of the function between `a` and `b` (where its derivative
/// changes sign). With `use_tol`, where both ends are beyond the tolerance
/// on one side of zero the search stops at the first value beyond it on
/// the other side. A value returned without a fresh evaluation is the end
/// itself, which is then marked an extreme.
pub fn extreme<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
    use_tol: bool,
) -> Option<Fval<F::Data>> {
    let swap = b.df.abs() < a.df.abs();
    let (mut p, mut q) = if swap {
        (End::of(b), End::of(a))
    } else {
        (End::of(a), End::of(b))
    };
    let mut cur = if a.df.abs() <= b.df.abs() {
        Cur::A
    } else {
        Cur::B
    };
    let lo = RESNOR + a.t;
    let hi = b.t - RESNOR;
    let tol = f.state().tol;
    let (mut below, mut above) = (false, false);
    if use_tol {
        if p.f <= tol || q.f <= tol {
            if p.f < -tol {
                below = q.f < -tol;
            }
        } else {
            above = true;
        }
    }
    let mut mode = 4;
    if a.d2f != NULL
        && a.d2f.abs() <= (RESNOR * a.df).abs()
        && b.d2f != NULL
        && (b.d2f.abs() <= (RESNOR * b.df).abs())
    {
        mode = 6;
    }
    let mut best: Option<Fval<F::Data>> = None;
    let mut stall = 0;
    let mut iter: i32 = 0;
    let mut alive = true;
    while p.df != 0.0 {
        let mut dt = q.t - p.t;
        let mut frac = 0.5;
        let base = p.t;
        let mut cubic = false;
        let mut linear = false;
        match mode {
            6 => {
                let den = (p.df - q.df) * dt;
                if den.abs() < 1e-11 {
                    mode = 4;
                    cubic = true;
                } else {
                    frac = ((q.f - p.f) - dt * q.df) / den;
                    if !(0.0..=1.0).contains(&frac) {
                        mode = 4;
                        cubic = true;
                    }
                }
            }
            4 => cubic = true,
            1 => linear = true,
            _ => frac = 0.5,
        }
        if cubic {
            let sa = dt * p.df;
            let sb = dt * q.df;
            let c = (sa + sb) * 3.0 + (p.f - q.f) * 6.0;
            let mut found = false;
            if RESNOR < c.abs() {
                let d = (c - sa) - sb;
                let d = d * d - sa * 4.0 * sb;
                let mut s = if d <= 0.0 { 0.0 } else { d.sqrt() };
                if sb < 0.0 {
                    s = -s;
                }
                let e = (c + sa) - sb;
                frac = if e * s <= 0.0 {
                    (sa + sa) / (e - s)
                } else {
                    ((e + s) * 0.5) / c
                };
                found = (0.0..=1.0).contains(&frac);
            }
            if !found {
                mode = 1;
                linear = true;
            }
        }
        if linear {
            let den = p.df - q.df;
            if den == 0.0 {
                frac = 0.5;
            } else {
                frac = p.df / den;
                if !(0.0..=1.0).contains(&frac) {
                    mode = 2;
                    frac = 0.5;
                }
            }
        }
        dt *= frac;
        let tn = dt + base;
        let cur_t = match cur {
            Cur::A => a.t,
            Cur::B => b.t,
            Cur::Work => f.state().work.t,
        };
        if tn == cur_t {
            break;
        }
        let ok = f.fval(tn, side_within(tn, lo, hi));
        if f.state().status != 0 || !ok {
            alive = false;
            break;
        }
        cur = Cur::Work;
        let w = f.state().work.clone();
        if w.df == NULL || dt.abs() <= RESNOR {
            break;
        }
        if (below && tol < w.f) || (above && w.f < -tol) {
            return Some(w);
        }
        if (below && -tol < w.f) || (above && w.f < tol) {
            best = Some(w.clone());
        }
        let reference = if (q.f - p.f) * p.df * dt <= 0.0 {
            p.df
        } else {
            q.df
        };
        if w.df.abs() <= reference.abs() * 0.2 {
            stall = 0;
        } else {
            stall += 1;
        }
        if mode == 2 || mode == 6 || (mode == 1 && iter % 3 == 0) {
            mode = 4;
            stall = 0;
        } else if stall == 2 {
            mode = if mode != 1 && iter % 4 != 0 { 1 } else { 2 };
            stall = 0;
        } else if 30 < iter && iter % 5 == 0 {
            mode = 2;
        }
        let c = End {
            t: tn,
            f: w.f,
            df: w.df,
        };
        if 0.0 <= w.df * p.df {
            if q.df.abs() < w.df.abs() {
                p = q;
                q = c;
            } else {
                p = c;
            }
        } else if p.df.abs() <= w.df.abs() {
            q = c;
        } else {
            best = Some(w.clone());
            q = p;
            p = c;
        }
        iter += 1;
        if 99 < iter {
            break;
        }
    }
    if !alive {
        return None;
    }
    if let (Cur::Work, Some(best)) = (&cur, best) {
        let w = &f.state().work;
        if w.df != NULL && best.t != w.t && best.df.abs() < w.df.abs() {
            f.state_mut().work = best;
        }
    }
    Some(take(f, a, b, &cur, Fval::set_extreme))
}

/// The root between `a` and `b`, whose values differ in sign: a guarded
/// mix of Newton steps on the quadratic through the value, Newton steps,
/// secant steps and bisection. A value returned without a fresh
/// evaluation is the end itself, which is then marked a root.
pub fn get_root<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
) -> Option<Fval<F::Data>> {
    #[derive(PartialEq, Eq)]
    enum Go {
        Newton,
        Secant,
        Mid,
        Eval,
    }
    let res = RESNOR;
    let (mut fb, mut fa) = (b.f, a.f);
    let (mut thi, mut tlo) = (b.t, a.t);
    let lo_lim = tlo + res;
    let hi_lim = thi - res;
    let maxabs = fb.abs().max(fa.abs());
    let mut cur = if fb.abs() < fa.abs() { Cur::B } else { Cur::A };
    let (mut fcur, mut tcur, mut d, mut d2) = match cur {
        Cur::B => (b.f, b.t, b.df, b.d2f),
        _ => (a.f, a.t, a.df, a.d2f),
    };
    let mut mode = if maxabs * 0.9 < fcur.abs() { 1 } else { 3 };
    let mut step = 0.0;
    let mut nsame = 0;
    let mut iter = 0;
    loop {
        if fcur == 0.0 {
            return Some(take(f, a, b, &cur, Fval::set_root));
        }
        let mut tn = tcur;
        let mut go = match mode {
            3 => {
                if d2 == NULL || d2 == 0.0 {
                    mode = 0;
                    Go::Newton
                } else {
                    let two_f = fcur + fcur;
                    let disc = d * d - two_f * d2;
                    'quad: {
                        if disc <= 0.0 {
                            if (d2 * res).abs() < d.abs() {
                                step = d / d2;
                            } else {
                                mode = 2;
                                break 'quad Go::Mid;
                            }
                        } else if res < disc || (d2 * res).abs() < d.abs() {
                            let s = disc.sqrt();
                            let den = if d <= 0.0 { d - s } else { s + d };
                            step = two_f / den;
                        } else {
                            let s = disc.sqrt();
                            step = if 0.0 <= d { (d - s) / d2 } else { (s + d) / d2 };
                        }
                        tn = tcur - step;
                        if tn <= tlo || thi <= tn {
                            if tn == tcur {
                                return Some(take(f, a, b, &cur, Fval::set_root));
                            }
                            if 0.0 < disc {
                                let s = disc.sqrt();
                                let x = if d <= 0.0 { d - s } else { s + d };
                                step = x / d2;
                                tn = tcur - step;
                                if tlo < tn && tn < thi {
                                    break 'quad Go::Eval;
                                }
                            }
                            mode = 0;
                            break 'quad Go::Newton;
                        }
                        Go::Eval
                    }
                }
            }
            0 => Go::Newton,
            1 => Go::Secant,
            5 => {
                let s0 = step;
                tn = tcur - s0;
                step = s0 + s0;
                if tn < tlo || thi < tn {
                    mode = 2;
                    Go::Mid
                } else {
                    Go::Eval
                }
            }
            2 => Go::Mid,
            _ => Go::Eval,
        };
        if go == Go::Newton {
            go = 'n: {
                if d != NULL {
                    if d == 0.0 {
                        mode = 2;
                        break 'n Go::Mid;
                    }
                    step = fcur / d;
                    tn -= step;
                    if tlo < tn && tn < thi {
                        break 'n Go::Eval;
                    }
                    if (fb - fa) * d < 0.0 {
                        mode = 2;
                        break 'n Go::Mid;
                    }
                }
                mode = 1;
                Go::Secant
            };
        }
        if go == Go::Secant {
            let span = fb - fa;
            if tcur == tlo {
                step = ((thi - tlo) * fa) / span;
                tn = tlo - step;
                go = if thi <= tn { Go::Mid } else { Go::Eval };
            } else {
                step = ((thi - tlo) * fb) / span;
                tn = thi - step;
                go = if tn <= tlo { Go::Mid } else { Go::Eval };
            }
            if go == Go::Mid {
                mode = 2;
            }
        }
        if go == Go::Mid {
            step = (tlo - thi) * 0.5;
            tn = tlo - step;
        }
        if tn == tcur {
            return Some(take(f, a, b, &cur, Fval::set_root));
        }
        let ok = f.fval(tn, side_within(tn, lo_lim, hi_lim));
        if f.state().status != 0 || !ok {
            return None;
        }
        let fnew = f.state().work.f;
        let dnew = f.state().work.df;
        if step.abs() <= res {
            if fcur.abs() < fnew.abs() {
                f.fval(tcur, side_within(tcur, lo_lim, hi_lim));
                if f.state().status != 0 {
                    f.state_mut().status = 0;
                    let ok = f.fval(tn, side_within(tn, lo_lim, hi_lim));
                    if f.state().status != 0 || !ok {
                        return None;
                    }
                }
            }
            return Some(take(f, a, b, &Cur::Work, Fval::set_root));
        }
        let prod = fnew * fcur;
        let mut adjust = true;
        let same;
        if 0.0 < prod {
            if d != NULL && dnew != NULL && dnew * d <= 0.0 {
                same = false;
                nsame = 0;
            } else {
                nsame += 1;
                same = true;
                if !(nsame < 6 || mode == 2) {
                    mode = 5;
                    adjust = false;
                }
            }
        } else {
            same = false;
            nsame = 0;
        }
        if adjust {
            match mode {
                0 => {
                    if same {
                        mode = 1;
                        if fnew.abs() <= fcur.abs() * 0.75 {
                            mode = 3;
                        }
                    } else {
                        mode = 3;
                    }
                }
                1 => {
                    mode = if !same || fnew.abs() <= fcur.abs() * 0.3 {
                        3
                    } else {
                        2
                    };
                }
                2 => mode = 3,
                5 if !same => mode = if 0.0 <= prod { 2 } else { 1 },
                _ => {}
            }
        }
        if fnew * fa <= 0.0 {
            fb = fnew;
            thi = tn;
        } else {
            fa = fnew;
            tlo = tn;
        }
        iter += 1;
        cur = Cur::Work;
        fcur = fnew;
        tcur = tn;
        d = dnew;
        d2 = f.state().work.d2f;
        if 99 < iter {
            return Some(take(f, a, b, &Cur::Work, Fval::set_root));
        }
    }
}

/// The real roots of `x^3 + a x^2 + b x + c`: one, or three (some may be
/// repeated).
#[must_use]
pub fn solve_cubic(a: f64, b: f64, c: f64) -> Vec<f64> {
    let a3 = a / 3.0;
    let q = (a * a - b * 3.0) / 9.0;
    let q3 = q * q * q;
    let r = (((a + a) * a * a - a * 9.0 * b) + c * 27.0) / 54.0;
    let r2 = r * r;
    let d = r2 - q3;
    let tiny = (RESNOR * r2).abs();
    if d.abs().is_nan() || tiny.is_nan() || d.abs() <= tiny || r2 <= q3 {
        let sq = q.sqrt();
        let theta = if tiny < d.abs() {
            let ratio = r / (sq * q);
            let angle = if ratio <= 1.0 {
                if -1.0 <= ratio {
                    ratio.acos()
                } else {
                    std::f64::consts::PI
                }
            } else {
                0.0
            };
            angle / 3.0
        } else if r <= 0.0 {
            std::f64::consts::PI
        } else {
            0.0
        };
        let (s, c_) = theta.sin_cos();
        let m = sq * -2.0;
        let x0 = m * c_ - a3;
        let (x1, x2);
        if 1e-6 < s.abs() || x0 == 0.0 {
            x1 = (s * 0.866_025_403_784_438_6 + c_ * -0.5) * m - a3;
            x2 = (c_ * -0.5 - s * 0.866_025_403_784_438_6) * m - a3;
            return vec![x0, x2, x1];
        }
        let p = x0 + a;
        let disc = p * p - (-c / x0) * 4.0;
        let root = if 0.0 < disc { disc.sqrt() } else { 0.0 };
        x1 = if p <= 0.0 {
            (root - p) * 0.5
        } else {
            (root + p) * -0.5
        };
        x2 = if x1 != 0.0 { (-c / x0) / x1 } else { 0.0 };
        return vec![x0, x1, x2];
    }
    let s = d.sqrt();
    let mut m = ((s + r.abs()).ln() / 3.0).exp();
    if 0.0 < r {
        m = -m;
    }
    let n = if m != 0.0 { q / m } else { 0.0 };
    vec![(n + m) - a3]
}

/// The slope at an end that a monotonic piece must keep: the larger of the
/// two ends' slopes, or the other end's where one end is an extreme.
fn reference_slope<D>(a: &Fval<D>, b: &Fval<D>) -> f64 {
    if a.is_extreme() || (!b.is_extreme() && a.df.abs() < b.df.abs()) {
        b.df
    } else {
        a.df
    }
}

/// The fraction of the way from `a` to `b` where the quintic through the
/// two values (with their first two derivatives) has its extreme, or
/// `NULL` where there is none.
fn quintic_extreme<D>(a: &Fval<D>, b: &Fval<D>) -> f64 {
    let res = RESNOR;
    let dt = b.t - a.t;
    let df = b.f - a.f;
    let sb = dt * b.df;
    let sa = dt * a.df;
    let cb = dt * dt * b.d2f;
    let ca = dt * dt * a.d2f;
    let d1 = sb - sa;
    let s1 = sb + sa;
    let d2 = cb - ca;
    let s2 = cb + ca;
    let scale = [
        1.0,
        a.f.abs(),
        b.f.abs(),
        sa.abs(),
        sb.abs(),
        ca.abs(),
        cb.abs(),
    ]
    .into_iter()
    .fold(f64::MIN, f64::max);
    let quadratic = |p1: f64, p2: f64, p3: f64, p4: f64, p5: f64| -> f64 {
        if p1.abs() <= res {
            if p2.abs() <= res {
                NULL
            } else {
                (p3 * -0.5) / p2
            }
        } else {
            let disc = p2 * p2 - p1 * p3;
            if 0.0 < disc {
                let mut s = disc.sqrt();
                if 0.0 <= p2 {
                    s = -s;
                }
                let s = s - p2;
                let r1 = s / p1;
                let r2 = if s.abs() <= res { 2.0 } else { p3 / s };
                if (0.0..=1.0).contains(&r1) {
                    if (0.0..=1.0).contains(&r2) {
                        if p4 * p5 < 0.0 {
                            return r1.min(r2);
                        }
                        return r1.max(r2);
                    }
                    return r1;
                }
                r2
            } else {
                NULL
            }
        }
    };
    if ca.abs() <= res {
        if cb.abs() <= res {
            let den = df * 20.0 - s1 * 10.0;
            return if res < den.abs() {
                d1 / den + 0.5
            } else {
                NULL
            };
        }
        return quadratic(
            df * 120.0 - s1 * 60.0 + d2 * 10.0,
            s1 * 45.0 - df * 90.0 - d1 * 3.0 - d2 * 7.5 + s2 * 1.5,
            df * 60.0 - s1 * 30.0 + d1 * 6.0 + d2 * 6.0 - s2 * 3.0,
            s1,
            cb,
        );
    }
    if b.d2f.abs() <= (scale * res).abs() {
        return quadratic(
            df * 120.0 - s1 * 60.0 - ca * 10.0,
            s1 * 15.0 - df * 30.0 - d1 * 3.0 + ca * 4.0,
            -ca,
            s1,
            ca,
        );
    }
    let c3 = df * 120.0 - s1 * 60.0 + d2 * 10.0;
    let c2 = s1 * 90.0 - df * 180.0 - d1 * 6.0 - d2 * 15.0 + s2 * 3.0;
    let c1 = df * 60.0 - s1 * 30.0 + d1 * 6.0 + d2 * 6.0 - s2 * 3.0;
    let mut roots: Vec<f64> = Vec::new();
    if (1.0f64.max(c2.abs()) * res).abs() < c3.abs() {
        roots = solve_cubic(c2 / c3, c1 / c3, ca / c3);
    } else if (1.0f64.max(c1.abs()) * res).abs() < c2.abs() {
        let disc = c1 * c1 - c2 * 4.0 * ca;
        if -res < disc {
            let s = if 0.0 < disc { disc.sqrt() } else { 0.0 };
            let q = if 0.0 < c1 {
                (s + c1) * -0.5
            } else {
                (s - c1) * 0.5
            };
            let r0 = q / c2;
            let r1 = if 1e-11 < r0.abs() {
                ca / (r0 * c2)
            } else {
                ca / (c2 * 1e-11)
            };
            roots = vec![r0, r1];
        }
    } else if (1.0f64.max(ca.abs()) * res).abs() < c1.abs() {
        roots = vec![-ca / c1];
    }
    let mut kept = 0;
    for r in &mut roots {
        if *r < res || 1.0 - res < *r {
            *r = NULL;
        } else {
            kept += 1;
        }
    }
    if kept == 1 {
        return roots.into_iter().find(|r| *r != NULL).unwrap_or(NULL);
    }
    let dref = reference_slope(a, b);
    let mut result = NULL;
    for r in roots {
        if r == NULL {
            continue;
        }
        let t2 = r * r;
        let t3 = t2 * r;
        let t4 = t2 * t2;
        let g = (((1.0 - t2 * 18.0) + t3 * 32.0) - t4 * 15.0) * sa
            + ((t2 * 30.0 - t3 * 60.0) + t4 * 30.0) * df
            + ((t3 * 28.0 - t2 * 12.0) - t4 * 15.0) * sb
            + ((((r + r) - t2 * 9.0) + t3 * 12.0) - t4 * 5.0) * 0.5 * ca
            + ((t2 * 3.0 - t3 * 8.0) + t4 * 5.0) * 0.5 * cb;
        if (0.0 < dref) != (0.0 < g) {
            if res < g.abs() {
                return r;
            }
            result = r;
        }
    }
    result
}

/// `|a - b|` is within the absolute resolution.
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= RESABS
}

/// A value inside `(a, b)` where the function's slope turns against the
/// slope it must keep for the piece to be monotonic, splitting the piece;
/// `None` where the piece is monotonic. `budget` limits the subdivision
/// (5 by default); `flat_depth` limits the search between flat ends.
pub fn monotonic<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
    budget: Option<i32>,
    flat_depth: i32,
) -> Option<Fval<F::Data>> {
    let res = RESNOR;
    if a.df == NULL
        || b.df == NULL
        || ((0.0 < a.df) != (0.0 < b.df)
            && ((a.is_extreme() && 0.01 < a.df.abs()) || (b.is_extreme() && 0.01 < b.df.abs())))
    {
        return None;
    }
    if f.flat(a) && f.flat(b) {
        let rise = b.f - a.f;
        return monotonic_flat(f, a, b, rise, flat_depth);
    }
    let frac = if a.d2f == NULL || b.d2f == NULL {
        let sa = (b.t - a.t) * a.df;
        let sb = (b.t - a.t) * b.df;
        let den = (sb + sa) * 6.0 + (a.f - b.f) * 12.0;
        let scale = a.f.abs().max(b.f.abs()).max(1.0);
        if (res * scale).abs() < den.abs() {
            (sa - sb) / den + 0.5
        } else {
            NULL
        }
    } else {
        quintic_extreme(a, b)
    };
    if frac == NULL || frac < res || 1.0 - res < frac {
        return None;
    }
    let ok = f.fval((b.t - a.t) * frac + a.t, Side::Unknown);
    if f.state().status != 0 {
        f.state_mut().status = 0;
        return None;
    }
    if !ok || f.state().work.df == NULL {
        return None;
    }
    let m = f.state().work.clone();
    let dref = reference_slope(a, b);
    let keeps = if 0.0 <= m.df { 0.0 < dref } else { dref < 0.0 };
    if !keeps && dref != 0.0 {
        if (!a.is_extreme() || !f.fvals_equal(a, &m)) && (!b.is_extreme() || !f.fvals_equal(&m, b))
        {
            return Some(m);
        }
        return None;
    }
    if f.fvals_equal(a, &m) || f.fvals_equal(&m, b) {
        return None;
    }
    let mut near_end = false;
    let mut step_dir = dref;
    if m.f <= a.f + res || m.f <= res + b.f {
        if a.f - res <= m.f || b.f - res <= m.f {
            let mut d2 = m.d2f;
            if d2 == NULL {
                let ua = m.t - a.t;
                let ub = m.t - b.t;
                let w = ub - ua;
                let w2 = w * w;
                let ua2 = ua * ua;
                let ub2 = ub * ub;
                let v = (((w * 3.0 - (ua + ua)) * ub2) / (w2 * w * ua2)) * a.f
                    + (ub2 / (w2 * ua)) * a.df
                    + ((ua * -10.0 * ub - w2 * 3.0) / (ub2 * ua2)) * m.f
                    + ((ub + ua + ub + ua) / (ub * ua)) * m.df
                    + (((ub + ub + w * 3.0) * ua2) / (w2 * w * ub2)) * b.f
                    + (ua2 / (w2 * ub)) * b.df;
                d2 = v + v;
            }
            if d2.abs() <= res {
                return None;
            }
            step_dir = -m.df / d2;
            let (lim, inside) = if 0.0 <= step_dir {
                let lim = b.t - m.t;
                (lim, step_dir < lim)
            } else {
                let lim = a.t - m.t;
                (lim, lim < step_dir)
            };
            if !inside && lim != step_dir {
                return None;
            }
        } else {
            step_dir = -dref;
            near_end = true;
        }
    } else {
        near_end = true;
    }
    let budget_v = budget.unwrap_or(5);
    let mut edge = f64::from(6 - budget_v) * 0.1;
    let mut c;
    if frac <= edge || 1.0 - edge <= frac {
        if 0.5 < frac {
            edge = 1.0 - edge;
        }
        let ok = f.fval((b.t - a.t) * edge + a.t, Side::Unknown);
        if ok {
            let m2 = f.state().work.clone();
            let keeps = if 0.0 <= m2.df { 0.0 < dref } else { dref < 0.0 };
            if !keeps && dref != 0.0 {
                return Some(m2);
            }
            c = m2;
        } else {
            c = f.state().work.clone();
        }
        let d2 = if c.d2f == 0.0 { 1.0 } else { c.d2f };
        step_dir = -c.df / d2;
    } else {
        c = m;
    }
    if budget_v < 0 {
        return None;
    }
    let budget_next = Some(budget_v - 1);
    if 0.0 <= step_dir {
        if !near_end && f.flat(b) && b.d2f != NULL && b.d2f * dref < 0.0 {
            let h = (b.t - a.t) * 0.5;
            let v = h * 0.5 * h * b.d2f + b.f;
            let beyond = if 0.0 <= dref { a.f < v } else { v < a.f };
            if beyond || v == a.f {
                return None;
            }
        }
        return monotonic(f, &mut c, b, budget_next, flat_depth);
    }
    if near_end || !f.flat(a) || a.d2f == NULL || a.d2f * dref <= 0.0 {
        return monotonic(f, a, &mut c, budget_next, flat_depth);
    }
    let h = (b.t - a.t) * 0.5;
    let v = h * 0.5 * h * a.d2f + a.f;
    let beyond = if dref <= 0.0 { b.f < v } else { v < b.f };
    if !beyond && v != b.f {
        return monotonic(f, a, &mut c, budget_next, flat_depth);
    }
    None
}

/// [`monotonic`] between two ends where the function is flat; `rise` is
/// `b.f - a.f`, the direction the function must keep.
fn monotonic_flat<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
    rise: f64,
    depth: i32,
) -> Option<Fval<F::Data>> {
    let depth = depth + 1;
    if !(depth < 9 && RESABS < (a.t - b.t).abs()) {
        return None;
    }
    let tol = f.state().tol;
    if RESABS < rise.abs() {
        if a.d2f == NULL && b.d2f == NULL {
            let ok = f.fval((b.t + a.t) * 0.5, Side::Unknown);
            if ok && f.state().status == 0 {
                let m = f.state().work.clone();
                if rise * m.df < 0.0 {
                    return Some(m);
                }
                let below = !(a.f - tol <= m.f || b.f - tol <= m.f);
                let above = !(m.f <= a.f + tol || m.f <= tol + b.f);
                if below || above {
                    let mut c = m;
                    return if (rise < 0.0) == below {
                        monotonic(f, &mut c, b, None, depth)
                    } else {
                        monotonic(f, a, &mut c, None, depth)
                    };
                }
            }
            return None;
        }
        let (fa, fb) = (a.f, b.f);
        let dt = b.t - a.t;
        let ca = if a.d2f == NULL { 0.0 } else { a.d2f * dt * dt };
        let cb = if b.d2f == NULL { 0.0 } else { b.d2f * dt * dt };
        let c3 = (ca - cb) * 2.5 - (fb - fa) * 30.0;
        let c2 = ((fb - fa) * 15.0 + cb * 0.75) - ca * 1.75;
        let big = |x: f64, y: f64| (RESNOR * y).abs() < x.abs();
        let (r0, r1);
        if big(c3, ca.abs().max(c2.abs())) {
            let disc = c2 * c2 - c3 * ca;
            if disc < -RESNOR {
                return None;
            }
            let mut s = if disc <= 0.0 { 0.0 } else { disc.sqrt() };
            if 0.0 < c2 {
                s = -s;
            }
            r0 = (s - c2) / c3;
            r1 = if r0 == 0.0 { 2.0 } else { ca / (r0 * c3) };
        } else if big(c2, ca) {
            r0 = (ca * -0.5) / c2;
            r1 = 2.0;
        } else {
            return None;
        }
        let (hi, lo) = (fa.max(fb), fa.min(fb));
        let mut saved: Option<Fval<F::Data>> = None;
        let mut it = 0;
        loop {
            let r = if it == 0 { r0 } else { r1 };
            if !(RESNOR < r && r < 1.0 - RESNOR) {
                it += 1;
                if 1 < it {
                    return None;
                }
                if it == 1 && !(RESNOR < r1 && r1 < 1.0 - RESNOR) {
                    return None;
                }
                if saved.is_none() || it == 1 {
                    continue;
                }
            }
            if !f.fval(r * dt + a.t, Side::Unknown) {
                return None;
            }
            let v = f.state().work.clone();
            if v.df != NULL && v.df * rise < 0.0 && !f.flat(&v) {
                return Some(v);
            }
            let fv = v.f;
            let wa = !(a.d2f == NULL || ca.abs() <= 1e-11 || ((1e-11 < ca) == (0.0 < rise)));
            let mut wb = !(b.d2f == NULL || cb.abs() <= 1e-11 || ((cb < 1e-11) == (0.0 < rise)));
            if hi < fv || fv < lo || wa || wb {
                let mut v = v;
                if f.flat(&v) {
                    let e = if (rise < 0.0) != (v.f < fa) { a.t } else { b.t };
                    if !f.fval((e + v.t) * 0.5, Side::Unknown) {
                        return None;
                    }
                    v = f.state().work.clone();
                    if v.df != NULL && rise * v.df < 0.0 {
                        return Some(v);
                    }
                }
                let mut c = v;
                if hi < fv {
                    wb = 0.0 < rise;
                } else if fv < lo {
                    wb = rise < 0.0;
                }
                return if wb {
                    monotonic(f, &mut c, b, None, depth)
                } else {
                    monotonic(f, a, &mut c, None, depth)
                };
            }
            if it != 0 {
                let mut s = saved.take()?;
                if ((s.f - v.f < 0.0) != (v.t <= s.t)) == (0.0 < rise) {
                    let ok = f.fval((s.t + v.t) * 0.5, Side::Unknown);
                    let w = &f.state().work;
                    if ok && f.state().status == 0 && w.df != NULL && (0.0 < w.df) != (0.0 < rise) {
                        return Some(w.clone());
                    }
                } else {
                    let mut c = v;
                    let w = if !f.flat(&c) || !f.flat(&s) {
                        if c.t <= s.t {
                            monotonic(f, &mut c, &mut s, None, depth)
                        } else {
                            monotonic(f, &mut s, &mut c, None, depth)
                        }
                    } else {
                        eval(f, (c.t + s.t) * 0.5, Side::Unknown)
                    };
                    if let Some(w) = w
                        && f.state().status == 0
                        && w.df != NULL
                    {
                        return Some(w);
                    }
                }
                return None;
            }
            saved = Some(v);
            it = 1;
        }
    }
    let ok = f.fval(b.t * 0.55 + a.t * 0.45, Side::Unknown);
    if !ok || f.state().status != 0 {
        return None;
    }
    let mut m = f.state().work.clone();
    if m.df != NULL && !f.flat(&m) {
        let dm = m.df;
        if dm * rise <= 0.0 || (dm * a.df <= 0.0 && dm * b.df <= 0.0) {
            return Some(m);
        }
        if !near(a.f, m.f) || !near(m.f, b.f) {
            let mut c = m.clone();
            return if (m.f < a.f) == (0.0 < rise) {
                monotonic(f, a, &mut c, None, depth)
            } else {
                monotonic(f, &mut c, b, None, depth)
            };
        }
        let mut step = (m.f.abs() + tol) / m.df.abs();
        if (b.t - a.t) * 0.5 < step {
            return None;
        }
        if (0.0 < m.f) != (0.0 < m.df) {
            step = -step;
        }
        if !f.fval(step + m.t, Side::Unknown) {
            return None;
        }
        m = f.state().work.clone();
        if near(a.f, m.f) && near(m.f, b.f) {
            return None;
        }
    }
    if (!near(a.f, m.f) || !near(m.f, b.f)) && depth < 8 {
        let h = (b.t - a.t) * 0.1;
        let mut t = a.t + h;
        if t < b.t {
            for _ in 1..11 {
                if !f.fval(t, Side::Unknown) || f.state().status != 0 {
                    break;
                }
                let w = &f.state().work;
                if w.df != NULL && !f.flat(w) {
                    return Some(w.clone());
                }
                t += h;
                if b.t <= t {
                    break;
                }
            }
        }
    }
    None
}

impl<D> Root<D> {
    /// A root at `fval` (a stretch to `coi`), its sides not known yet.
    #[must_use]
    pub const fn new(fval: Fval<D>, coi: Option<Fval<D>>) -> Self {
        Self {
            entry: RootType::Unset,
            leave: RootType::Unset,
            fval,
            coi,
        }
    }

    /// Classifies the side the function enters from by a value before it.
    pub fn classify_entry(&mut self, v: &Fval<D>) {
        self.entry = RootType::of(v.f);
    }

    /// Classifies the side the function leaves to by a value after it.
    pub fn classify_leave(&mut self, v: &Fval<D>) {
        self.leave = RootType::of(v.f);
    }

    /// Takes the sides this root does not know from `other`.
    fn inherit(&mut self, other: &Self) {
        if self.entry == RootType::Unset {
            self.entry = other.entry;
        }
        if self.leave == RootType::Unset {
            self.leave = other.leave;
        }
    }
}

/// Stores a root at `v`, classifying its entry by the last value off zero.
fn store_root<F: Function + ?Sized>(f: &mut F, v: Fval<F::Data>) {
    let st = f.state_mut();
    let mut root = Root::new(v, None);
    if let Some(p) = st.pending.take() {
        root.classify_entry(&p);
    }
    st.roots.push(root);
    if st.current.is_none() {
        st.current = Some(st.roots.len() - 1);
    }
}

/// Stores a root at `v` that the search goes on using: returns where it
/// is kept, so marks the search later makes on `v` reach the stored root
/// through [`sync_root`].
fn store_shared_root<F: Function + ?Sized>(f: &mut F, v: &Fval<F::Data>) -> usize {
    store_root(f, v.clone());
    f.state().roots.len() - 1
}

/// Carries the marks made on `v` since it was stored at `at` to the root.
fn sync_root<F: Function + ?Sized>(f: &mut F, at: usize, v: &Fval<F::Data>) {
    if let Some(root) = f.state_mut().roots.get_mut(at) {
        root.fval.kind = v.kind;
    }
}

/// Records `v` as the last value off zero, classifying the last root's
/// leave by it.
fn store_non_zero_fval<F: Function + ?Sized>(f: &mut F, v: Fval<F::Data>) {
    let st = f.state_mut();
    if st.current.is_some()
        && let Some(last) = st.roots.last_mut()
    {
        last.classify_leave(&v);
    }
    st.pending = Some(v);
}

/// Spends one step of the search's budget; `false` when none was left.
fn spend(budget: &mut i32) -> bool {
    let left = *budget;
    *budget -= 1;
    0 <= left
}

/// Finds the roots of the function between `a` and `b`, adding them to the
/// roots found so far.
pub fn find_roots<F: Function + ?Sized>(f: &mut F, a: &mut Fval<F::Data>, b: &mut Fval<F::Data>) {
    f.prepare(a, b);
    {
        let st = f.state_mut();
        st.calls += 1;
        st.current = None;
        st.pending = None;
        st.keep_split = true;
    }
    if f.coincident_region(a, b) {
        if f.state().stop_at_root {
            f.state_mut().status = 3;
        } else {
            let st = f.state_mut();
            let mut root = Root::new(a.clone(), Some(b.clone()));
            if let Some(p) = st.pending.take() {
                root.classify_entry(&p);
            }
            st.roots.push(root);
            if st.current.is_none() {
                st.current = Some(st.roots.len() - 1);
            }
        }
        return;
    }
    f.state_mut().keep_split = false;
    let split = f.state_mut().split.take();
    let mut done = false;
    if let Some(mut s) = split
        && a.t + 1e-11 < s.t
        && s.t < b.t - 1e-11
    {
        find_roots_internal(f, a, &mut s);
        find_roots_internal(f, &mut s, b);
        done = true;
    }
    if !done {
        find_roots_internal(f, a, b);
    }
    let st = f.state_mut();
    st.pending = None;
    st.keep_split = false;
    st.split = None;
}

/// [`find_roots`] over one interval with no stretch at zero to split at.
fn find_roots_internal<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
) {
    if f.zero(a) {
        store_root(f, a.clone());
    } else {
        let st = f.state_mut();
        st.pending = Some(a.clone());
        if st.current.is_some()
            && let Some(last) = st.roots.last_mut()
        {
            last.classify_leave(a);
        }
    }
    let mut budget = 100;
    let constant = 1e-11 <= a.f.abs()
        && 1e-11 <= b.f.abs()
        && (a.f - b.f).abs() <= 1e-11
        && a.df.abs() <= 1e-11
        && b.df.abs() <= 1e-11
        && a.d2f.abs() <= 1e-11;
    if !constant && ((0.0 < a.f) != (0.0 < b.f) || !f.fvals_equal(a, b)) {
        process_interval(f, a, b, &mut budget, false);
    }
    if f.zero(b) {
        store_root(f, b.clone());
    } else if f.state().current.is_some() {
        if f.state().stop_at_root {
            f.state_mut().status = 3;
            return;
        }
        if let Some(last) = f.state_mut().roots.last_mut() {
            last.classify_leave(b);
        }
    }
    let Some(mut i) = f.state().current else {
        return;
    };
    while i + 1 < f.state().roots.len() {
        if f.state().roots[i].leave == RootType::Unset {
            let s = merge_roots(f, i);
            if f.state().current == Some(i) {
                f.state_mut().current = Some(s);
            }
            i = s;
        } else {
            i += 1;
        }
    }
}

/// Searches `(a, b)` for roots.
fn process_interval<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
    budget: &mut i32,
    inner: bool,
) {
    if !spend(budget) {
        return;
    }
    if b.f * a.f <= 0.0 {
        process_root(f, a, b, budget);
        return;
    }
    if a.df == NULL || b.df == NULL {
        return;
    }
    if f.zero(a) && f.zero(b) && a.df * b.df < 0.0 {
        process_extreme(f, a, b, budget);
        return;
    }
    if a.d2f != NULL && b.d2f != NULL {
        let tol = f.state().tol;
        let clear = |end: f64, v: f64| (0.0 < end || v <= -tol) && (end < 0.0 || tol <= v);
        let dt = b.t - a.t;
        let mut v = dt * a.df + a.f;
        if clear(a.f, v) {
            let h = dt * 0.5 * dt;
            v += h * a.d2f;
            if clear(a.f, v) {
                let mut w = b.f - dt * b.df;
                if clear(b.f, w) {
                    w += h * b.d2f;
                    if clear(b.f, w) && f.cubic_like(a, b) {
                        return;
                    }
                }
            }
        }
    }
    if !f.zero(a) && !f.zero(b) {
        let b_away = 0.0 < b.df * b.f;
        if 0.0 <= a.df * a.f {
            if !b_away && !f.flat(a) && !f.flat(b) {
                if inner {
                    return;
                }
                let ok = f.fval((a.t + b.t) * 0.5, Side::Unknown);
                if f.state().status != 0 || !ok {
                    return;
                }
                let mut m = f.state().work.clone();
                process_interval(f, a, &mut m, budget, true);
                if !f.zero(&m) {
                    store_non_zero_fval(f, m.clone());
                }
                process_interval(f, &mut m, b, budget, true);
                return;
            }
        } else if b_away {
            process_extreme(f, a, b, budget);
            return;
        }
    } else if a.df * b.df < 0.0 {
        process_extreme(f, a, b, budget);
        return;
    }
    process_monotonic(f, a, b, budget);
}

/// Splits `(a, b)` where the function stops being monotonic and searches
/// each piece.
fn process_monotonic<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
    budget: &mut i32,
) {
    if !spend(budget) || f.fvals_equal(a, b) {
        return;
    }
    let m = monotonic(f, a, b, None, 0);
    if f.state().status != 0 {
        return;
    }
    let Some(mut m) = m else {
        return;
    };
    if a.is_root() {
        process_extreme(f, a, &mut m, budget);
    } else {
        process_interval(f, a, &mut m, budget, false);
    }
    let stored = if f.zero(&m) {
        Some(store_shared_root(f, &m))
    } else {
        store_non_zero_fval(f, m.clone());
        None
    };
    if b.is_root() {
        process_extreme(f, &mut m, b, budget);
    } else {
        process_interval(f, &mut m, b, budget, false);
    }
    if let Some(at) = stored {
        sync_root(f, at, &m);
    }
}

/// Searches `(a, b)` on either side of the function's extreme there.
fn process_extreme<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
    budget: &mut i32,
) {
    if !spend(budget) {
        return;
    }
    let e = extreme(f, a, b, true);
    if f.state().status != 0 {
        return;
    }
    let Some(mut e) = e else {
        return;
    };
    if f.fvals_equal(a, b) {
        if f.zero(&e) {
            store_root(f, e);
        }
        return;
    }
    if f.zero(&e) {
        process_monotonic(f, a, &mut e, budget);
        let at = store_shared_root(f, &e);
        process_monotonic(f, &mut e, b, budget);
        sync_root(f, at, &e);
        return;
    }
    if 0.0 <= a.f * e.f {
        process_monotonic(f, a, &mut e, budget);
    } else {
        process_root(f, a, &mut e, budget);
    }
    store_non_zero_fval(f, e.clone());
    if b.f * e.f < 0.0 {
        process_root(f, &mut e, b, budget);
    } else {
        process_monotonic(f, &mut e, b, budget);
    }
}

/// The function's quadratic at `p` predicts a different side of zero at
/// `end` than `end` is on.
fn turns_before<D>(end: &Fval<D>, p: &Fval<D>) -> bool {
    if end.d2f == NULL && p.d2f == NULL {
        return false;
    }
    let d = end.t - p.t;
    if d.abs() < 1e-11 {
        return false;
    }
    let predicted = 0.0 <= p.d2f * 0.5 * d * d + d * p.df;
    let side = 0.0 < end.f || end.f == 0.0;
    predicted != side
}

/// Finds the root between `a` and `b` (whose values differ in sign), then
/// searches either side of it.
fn process_root<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
    budget: &mut i32,
) {
    if !spend(budget) {
        return;
    }
    let r = get_root(f, a, b);
    if f.state().status != 0 {
        return;
    }
    if f.state().stop_at_root {
        f.state_mut().status = 3;
        return;
    }
    let Some(mut r) = r else {
        return;
    };
    let rise = b.f - a.f;
    if a.df != NULL && r.df != NULL && a.t < r.t {
        if rise * r.df < 0.0 {
            if 0.0 <= a.df * r.df {
                process_monotonic(f, a, &mut r, budget);
            } else {
                process_extreme(f, a, &mut r, budget);
            }
        } else if a.df * a.f < 0.0 || a.is_extreme() {
            process_monotonic(f, a, &mut r, budget);
        } else if f.zero(a) || f.flat(&r) || turns_before(a, &r) {
            process_extreme(f, a, &mut r, budget);
        }
    }
    let stored = (a.t < r.t && r.t < b.t).then(|| store_shared_root(f, &r));
    if b.df != NULL && r.df != NULL && r.t < b.t {
        if rise * r.df < 0.0 {
            if 0.0 <= b.df * r.df {
                process_monotonic(f, &mut r, b, budget);
            } else {
                process_extreme(f, &mut r, b, budget);
            }
        } else if 0.0 < b.df * b.f || b.is_extreme() {
            process_monotonic(f, &mut r, b, budget);
        } else if f.zero(b) || f.flat(&r) || turns_before(b, &r) {
            process_extreme(f, &mut r, b, budget);
        }
    }
    if let Some(at) = stored {
        sync_root(f, at, &r);
    }
}

/// Absorbs the root after `i` into the root at `i`; returns `i`.
fn absorb_next<F: Function + ?Sized>(f: &mut F, i: usize) -> usize {
    let roots = &mut f.state_mut().roots;
    let next = roots.remove(i + 1);
    roots[i].inherit(&next);
    i
}

/// Drops the root at `i` for the root after it, which takes the sides it
/// does not know; returns where the survivor now is (`i`).
fn yield_to_next<F: Function + ?Sized>(f: &mut F, i: usize) -> usize {
    let roots = &mut f.state_mut().roots;
    let gone = roots.remove(i);
    roots[i].inherit(&gone);
    i
}

/// Merges the root at `i` with the root after it, which the search found
/// with no value off zero between them; returns where the root that
/// stands for both now is (`i + 1` where both stand).
fn merge_roots<F: Function + ?Sized>(f: &mut F, i: usize) -> usize {
    let (p1, p2) = {
        let roots = &f.state().roots;
        (roots[i].clone(), roots[i + 1].clone())
    };
    if let Some(c1) = &p1.coi {
        match &p2.coi {
            None => {
                if p2.fval.is_bound() && f.merges_bounds() {
                    if c1.t < p2.fval.t {
                        f.state_mut().roots[i].coi = Some(p2.fval.clone());
                    }
                } else if !p2.fval.is_extreme() && !f.flat(&p2.fval) {
                    if f.extends_coi() && c1.t < p2.fval.t {
                        f.state_mut().roots[i].coi = Some(p2.fval.clone());
                    }
                } else if f.extends_coi() && c1.t < p2.fval.t {
                    f.state_mut().roots[i].coi = Some(p2.fval.clone());
                }
            }
            Some(c2) => {
                if c1.t < c2.t {
                    f.state_mut().roots[i].coi = Some(c2.clone());
                }
            }
        }
        return absorb_next(f, i);
    }
    let set_marks = |from: &Fval<F::Data>, to: &mut Fval<F::Data>| {
        if from.is_root() {
            to.set_root();
        }
        if from.is_extreme() {
            to.set_extreme();
        }
    };
    if p1.fval.is_bound() && f.merges_bounds() {
        if let Some(c2) = p2.coi {
            f.state_mut().roots[i].coi = Some(c2);
            return absorb_next(f, i);
        }
        if p2.fval.is_bound() {
            if !f.fvals_equal(&p1.fval, &p2.fval) {
                f.state_mut().roots[i].coi = Some(p2.fval.clone());
            }
            return absorb_next(f, i);
        }
        if !p2.fval.is_extreme() || !p1.fval.is_extreme() {
            set_marks(&p2.fval, &mut f.state_mut().roots[i].fval);
            return absorb_next(f, i);
        }
        return merge_tan_tan(f, i);
    }
    let plain_first = !p1.fval.is_extreme() && !f.flat(&p1.fval);
    if let Some(c2) = p2.coi {
        if f.extends_coi() {
            f.state_mut().roots[i].coi = Some(c2);
            return absorb_next(f, i);
        }
        return yield_to_next(f, i);
    }
    if p2.fval.is_bound() && f.merges_bounds() {
        set_marks(&p1.fval, &mut f.state_mut().roots[i + 1].fval);
        return yield_to_next(f, i);
    }
    let plain_second = !p2.fval.is_extreme() && !f.flat(&p2.fval);
    match (plain_first, plain_second) {
        (true, true) => merge_root_root(f, i),
        (true, false) => yield_to_next(f, i),
        (false, true) => absorb_next(f, i),
        (false, false) => merge_tan_tan(f, i),
    }
}

/// Merges two plain roots: where the function turns between them and
/// touches zero there, the touch stands for both; otherwise the root
/// nearer zero.
fn merge_root_root<F: Function + ?Sized>(f: &mut F, i: usize) -> usize {
    let (mut a, mut b) = {
        let roots = &f.state().roots;
        (roots[i].fval.clone(), roots[i + 1].fval.clone())
    };
    if a.df != NULL && b.df != NULL && a.df * b.df <= 0.0 {
        f.prepare(&a, &b);
        let e = extreme(f, &mut a, &mut b, true);
        {
            let roots = &mut f.state_mut().roots;
            roots[i].fval.kind = a.kind;
            roots[i + 1].fval.kind = b.kind;
        }
        if f.state().status == 0 {
            if let Some(e) = e.filter(|e| f.zero(e)) {
                let roots = &mut f.state_mut().roots;
                let mut touch = Root::new(e, None);
                touch.entry = roots[i].entry;
                touch.leave = roots[i + 1].leave;
                roots.insert(i + 1, touch);
                let s = yield_to_next(f, i);
                return absorb_next(f, s);
            }
            return i + 1;
        }
        f.state_mut().status = 0;
    }
    if a.f.abs() <= b.f.abs() {
        absorb_next(f, i)
    } else {
        yield_to_next(f, i)
    }
}

/// Merges two roots of which neither is a plain crossing.
fn merge_tan_tan<F: Function + ?Sized>(f: &mut F, i: usize) -> usize {
    let (a, b) = {
        let roots = &f.state().roots;
        (roots[i].fval.clone(), roots[i + 1].fval.clone())
    };
    let (e1, e2) = (a.is_extreme(), b.is_extreme());
    if e1 && !e2 {
        return absorb_next(f, i);
    }
    if !e1 && e2 {
        return yield_to_next(f, i);
    }
    if e1 && e2 && f.coincident_region(&a, &b) {
        f.state_mut().roots[i].coi = Some(b);
        return absorb_next(f, i);
    }
    if a.df.abs() <= b.df.abs() {
        if e2 || a.df * b.df <= 0.0 {
            f.state_mut().roots[i].fval.set_extreme();
        }
        absorb_next(f, i)
    } else {
        if e1 || a.df * b.df <= 0.0 {
            f.state_mut().roots[i + 1].fval.set_extreme();
        }
        yield_to_next(f, i)
    }
}

/// The largest value of the function between `a` and `b`.
pub fn find_maximum<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
) -> Option<Fval<F::Data>> {
    let larger_end = |a: &Fval<F::Data>, b: &Fval<F::Data>| {
        if a.f <= b.f { b.clone() } else { a.clone() }
    };
    if a.df == NULL || b.df == NULL {
        return Some(larger_end(a, b));
    }
    f.prepare(a, b);
    f.state_mut().budget = 50;
    let found = if !f.flat(a) || !f.flat(b) || f.state().tol <= (a.f - b.f).abs() {
        if a.df <= 0.0 || 0.0 <= b.df {
            if a.df * b.df < 0.0 {
                None
            } else {
                process_mono_maximum(f, a, b)
            }
        } else {
            process_maximum(f, a, b)
        }
    } else {
        let ok = f.fval((a.t + b.t) * 0.5, Side::Unknown);
        if !ok || f.state().status != 0 {
            return None;
        }
        let mut m = f.state().work.clone();
        if RESNOR + a.f.max(b.f) < m.f {
            let best = if 0.0 <= m.df {
                if b.df <= 0.0 {
                    process_maximum(f, &mut m.clone(), b)
                } else {
                    process_mono_maximum(f, &mut m.clone(), b)
                }
            } else if 0.0 <= a.df {
                process_maximum(f, a, &mut m.clone())
            } else {
                process_mono_maximum(f, a, &mut m.clone())
            };
            match best {
                Some(best) if m.f <= best.f => Some(best),
                _ => Some(m),
            }
        } else if f.flat(&m) {
            None
        } else if 0.0 <= m.df {
            process_mono_maximum(f, &mut m, b)
        } else {
            process_mono_maximum(f, a, &mut m)
        }
    };
    found.or_else(|| Some(larger_end(a, b)))
}

/// The largest value between `a` (rising) and `b` (falling), at the
/// extreme between them or on either side of it.
fn process_maximum<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
) -> Option<Fval<F::Data>> {
    if f.state().budget <= 0 {
        return None;
    }
    f.state_mut().budget -= 1;
    let e = extreme(f, a, b, true);
    if f.state().status != 0 {
        return None;
    }
    let mut e = e?;
    if !f.flat(&e) {
        return Some(e);
    }
    let mut best = e.clone();
    if let Some(left) = process_mono_maximum(f, a, &mut e)
        && best.f < left.f
    {
        best = left;
    }
    if let Some(right) = process_mono_maximum(f, &mut e, b)
        && best.f < right.f
    {
        best = right;
    }
    Some(best)
}

/// The largest value between `a` and `b` where the function should be
/// monotonic, splitting where it is not.
fn process_mono_maximum<F: Function + ?Sized>(
    f: &mut F,
    a: &mut Fval<F::Data>,
    b: &mut Fval<F::Data>,
) -> Option<Fval<F::Data>> {
    if f.state().budget < 1 {
        return None;
    }
    f.state_mut().budget -= 1;
    if f.fvals_equal(a, b) {
        return None;
    }
    let m = monotonic(f, a, b, None, 0);
    if f.state().status != 0 {
        return None;
    }
    let mut m = m?;
    let inner = if 0.0 <= m.df {
        if 0.0 <= b.df {
            process_mono_maximum(f, &mut m, b)
        } else {
            process_maximum(f, &mut m, b)
        }
    } else if a.df <= 0.0 {
        process_mono_maximum(f, a, &mut m)
    } else {
        process_maximum(f, a, &mut m)
    };
    let mut best = match inner {
        Some(v) if a.f <= v.f => v,
        _ => a.clone(),
    };
    if best.f < b.f {
        best = b.clone();
    }
    Some(best)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A polynomial with its derivatives.
    struct Poly {
        coeffs: Vec<f64>,
        state: FunctionState<()>,
    }

    impl Poly {
        fn new(coeffs: &[f64]) -> Self {
            Self {
                coeffs: coeffs.to_vec(),
                state: FunctionState::new(1e-10),
            }
        }

        fn at(&mut self, t: f64) -> Fval<()> {
            assert!(self.fval(t, Side::Unknown));
            self.state.work.clone()
        }
    }

    impl Function for Poly {
        type Data = ();

        fn state(&self) -> &FunctionState<()> {
            &self.state
        }

        fn state_mut(&mut self) -> &mut FunctionState<()> {
            &mut self.state
        }

        fn fval(&mut self, t: f64, _side: Side) -> bool {
            let (mut f, mut df, mut d2f) = (0.0, 0.0, 0.0);
            for &c in self.coeffs.iter().rev() {
                d2f = d2f * t + 2.0 * df;
                df = df * t + f;
                f = f * t + c;
            }
            self.state.work = Fval {
                t,
                f,
                df,
                d2f,
                kind: 0,
                data: (),
            };
            true
        }
    }

    #[test]
    fn roots_of_a_quadratic_are_found_in_order_with_their_sides() {
        // (t - 0.3)(t - 0.7) = t^2 - t + 0.21
        let mut p = Poly::new(&[0.21, -1.0, 1.0]);
        let (mut a, mut b) = (p.at(0.0), p.at(1.0));
        find_roots(&mut p, &mut a, &mut b);
        let ts: Vec<f64> = p.state.roots.iter().map(Root::t).collect();
        assert_eq!(ts.len(), 2, "{ts:?}");
        assert!(
            (ts[0] - 0.3).abs() < 1e-9 && (ts[1] - 0.7).abs() < 1e-9,
            "{ts:?}"
        );
        assert_eq!(p.state.roots[0].entry, RootType::Above);
        assert_eq!(p.state.roots[0].leave, RootType::Below);
        assert_eq!(p.state.roots[1].entry, RootType::Below);
        assert_eq!(p.state.roots[1].leave, RootType::Above);
    }

    #[test]
    fn a_double_root_is_found_once() {
        // (t - 0.5)^2
        let mut p = Poly::new(&[0.25, -1.0, 1.0]);
        let (mut a, mut b) = (p.at(0.0), p.at(1.0));
        find_roots(&mut p, &mut a, &mut b);
        assert_eq!(p.state.roots.len(), 1);
        assert!((p.state.roots[0].t() - 0.5).abs() < 1e-5);
    }

    #[test]
    fn a_function_clear_of_zero_has_no_roots() {
        let mut p = Poly::new(&[1.0, 0.0, 1.0]);
        let (mut a, mut b) = (p.at(-1.0), p.at(1.0));
        find_roots(&mut p, &mut a, &mut b);
        assert!(p.state.roots.is_empty());
    }

    #[test]
    fn the_maximum_of_a_cap_is_at_its_top() {
        // -(t - 0.4)^2 + 1
        let mut p = Poly::new(&[0.84, 0.8, -1.0]);
        let (mut a, mut b) = (p.at(0.0), p.at(1.0));
        let m = find_maximum(&mut p, &mut a, &mut b).unwrap();
        assert!(
            (m.t - 0.4).abs() < 1e-6 && (m.f - 1.0).abs() < 1e-9,
            "{m:?}"
        );
    }

    #[test]
    fn the_maximum_of_a_rising_function_is_its_end() {
        let mut p = Poly::new(&[0.0, 1.0]);
        let (mut a, mut b) = (p.at(0.0), p.at(1.0));
        let m = find_maximum(&mut p, &mut a, &mut b).unwrap();
        assert_eq!(m.t, 1.0);
    }
}
