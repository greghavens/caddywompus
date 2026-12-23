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
        if self.zero(a)
            && self.flat(a)
            && self.zero(b)
            && self.flat(b)
            && !self.fvals_equal(a, b)
        {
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
pub fn crawl<F: Function + ?Sized>(f: &mut F, a: &Fval<F::Data>, b: &Fval<F::Data>) -> (CrawlCode, CrawlEnd<F::Data>) {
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
        let reached;
        if step * 0.01 <= b.t - t {
            reached = false;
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
            reached = beyond;
        }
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
        Self { t: v.t, f: v.f, df: v.df }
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
    let (mut p, mut q) = if swap { (End::of(b), End::of(a)) } else { (End::of(a), End::of(b)) };
    let mut cur = if a.df.abs() <= b.df.abs() { Cur::A } else { Cur::B };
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
                frac = if e * s <= 0.0 { (sa + sa) / (e - s) } else { ((e + s) * 0.5) / c };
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
        let reference = if (q.f - p.f) * p.df * dt <= 0.0 { p.df } else { q.df };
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
        let c = End { t: tn, f: w.f, df: w.df };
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
                    mode = if !same || fnew.abs() <= fcur.abs() * 0.3 { 3 } else { 2 };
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
