//! The convexity of an edge stretch by stretch: the edge's parameter range
//! is cut at the curve's discontinuities, each piece is searched for the
//! roots of the triple-product function and split where the function
//! crosses zero, the pieces are classed convex, concave or tangent by the
//! sides of zero the function stays on, and neighbouring pieces of one
//! class are merged back.

use cw_math::{Interval, Vector3};

use super::cvty::{Cvty, EdgeConvexity};
use super::function::{
    CrawlCode, CrawlEnd, Function, FunctionState, Fval, RESABS, RESNOR, Root, RootType, Side,
    crawl, find_maximum, find_roots,
};
use super::point::{PointCvty, USE_DEFAULT};
use super::triple::{NULL, TripleProduct};
use crate::EdgeId;
use crate::topology::Topology;

/// What the function keeps with each value: the curve point and its first
/// two derivatives along the edge, and the convexity information there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveData {
    /// The curve point and its first two derivatives.
    pub curve: [Vector3; 3],
    /// The convexity information at the point.
    pub point: PointCvty,
}

impl Default for CurveData {
    fn default() -> Self {
        Self {
            curve: [Vector3::ZERO; 3],
            point: PointCvty::marker(false),
        }
    }
}

/// The triple-product function of an edge, searched over edge parameters.
#[derive(Debug)]
pub struct CvtyFunction {
    tp: TripleProduct,
    state: FunctionState<CurveData>,
    /// Stretches at zero are not looked for (while a tangent stretch is
    /// tested for strictness).
    no_coincident: bool,
}

impl CvtyFunction {
    /// The function of `edge` with tangent tolerance `tol`, or `None` where
    /// the edge has no triple-product function (see
    /// [`TripleProduct::of_edge`]).
    #[must_use]
    pub fn of_edge(topo: &Topology, edge: EdgeId, tol: f64) -> Option<Self> {
        Some(Self {
            tp: TripleProduct::of_edge(topo, edge)?,
            state: FunctionState::new(tol),
            no_coincident: false,
        })
    }

    /// The edge's range of edge parameters.
    #[must_use]
    pub const fn range(&self) -> Interval {
        self.tp.range()
    }

    /// The value at `t`.
    fn at(&mut self, t: f64) -> Fval<CurveData> {
        self.fval(t, Side::Unknown);
        self.state.work.clone()
    }
}

/// `p` and `q` are within `tol` of each other, axis by axis and in length.
fn close(p: Vector3, q: Vector3, tol: f64) -> bool {
    let d = p - q;
    d.x <= tol
        && -tol <= d.x
        && d.y <= tol
        && -tol <= d.y
        && d.z <= tol
        && -tol <= d.z
        && d.y * d.y + d.x * d.x + d.z * d.z <= tol * tol
}

/// The curve moves no further than the absolute resolution over `dt` from
/// `v`, to second order.
fn still_within(v: &Fval<CurveData>, dt: f64) -> bool {
    if dt < 1e-11 {
        return true;
    }
    if 1.0 < dt {
        return false;
    }
    let res = RESABS;
    let d1 = v.data.curve[1] * dt;
    if res * res < d1.y * d1.y + d1.x * d1.x + d1.z * d1.z {
        return false;
    }
    let h = dt * 0.5 * dt;
    let d2 = v.data.curve[2] * h;
    d2.y * d2.y + d2.x * d2.x + d2.z * d2.z <= res * res
}

impl Function for CvtyFunction {
    type Data = CurveData;

    fn state(&self) -> &FunctionState<CurveData> {
        &self.state
    }

    fn state_mut(&mut self) -> &mut FunctionState<CurveData> {
        &mut self.state
    }

    fn fval(&mut self, t: f64, _side: Side) -> bool {
        let v = self.tp.evaluate(t);
        self.state.work = Fval {
            t,
            f: v.f,
            df: v.df,
            d2f: v.d2f,
            kind: 0,
            data: CurveData {
                curve: v.curve,
                point: v.point,
            },
        };
        true
    }

    fn fvals_equal(&self, a: &Fval<CurveData>, b: &Fval<CurveData>) -> bool {
        let dt = b.t - a.t;
        if dt < 1e-11 {
            return true;
        }
        if 1.0 < dt {
            return false;
        }
        let res = RESABS;
        let d1 = a.data.curve[1] * dt;
        d1.y * d1.y + d1.x * d1.x + d1.z * d1.z <= res * res
            && close(a.data.curve[0], b.data.curve[0], res)
    }

    fn fvals_equal_at(&self, a: &Fval<CurveData>, t: f64) -> bool {
        still_within(a, t - a.t)
    }

    fn fvals_equal_from(&self, t: f64, a: &Fval<CurveData>) -> bool {
        still_within(a, a.t - t)
    }

    fn coincident_region(&mut self, a: &Fval<CurveData>, b: &Fval<CurveData>) -> bool {
        if self.no_coincident {
            return false;
        }
        self.zero(a)
            && self.zero(b)
            && !self.fvals_equal(a, b)
            && crawl(self, a, b).0 == CrawlCode::Succeeded
    }
}

/// The approximate length of the curve between two values: the mean of
/// their speeds times the parameter step.
fn length_between(a: &Fval<CurveData>, b: &Fval<CurveData>) -> f64 {
    (b.data.curve[1].length() + a.data.curve[1].length()) * (b.t - a.t).abs() * 0.5
}

/// A stretch of the edge between two of the analyzer's points.
#[derive(Clone, Copy, Debug)]
struct Region {
    start: usize,
    end: usize,
    length: f64,
    cvty: Cvty,
}

/// The stretches of one edge and the points between them.
struct Analyzer {
    f: CvtyFunction,
    /// The smallest value told apart from zero.
    resnor: f64,
    /// The tangent tolerance: values within it are tangent.
    tol: f64,
    /// The points, never removed (a region refers to its ends by index).
    points: Vec<Fval<CurveData>>,
    /// The regions in order along the edge.
    regions: Vec<Region>,
}

impl Analyzer {
    fn new(f: CvtyFunction) -> Self {
        let tol = f.state.tol;
        Self {
            f,
            resnor: RESNOR,
            tol,
            points: Vec::new(),
            regions: Vec::new(),
        }
    }

    /// The point at `v`'s parameter, added where there is none.
    fn point(&mut self, v: Fval<CurveData>) -> usize {
        if let Some(i) = self.points.iter().position(|p| p.t == v.t) {
            return i;
        }
        self.points.push(v);
        self.points.len() - 1
    }

    fn length(&self, r: &Region) -> f64 {
        length_between(&self.points[r.start], &self.points[r.end])
    }

    /// Searches the region for roots: returns where the roots this search
    /// added start in the function's root list.
    fn region_roots(&mut self, r: usize) -> usize {
        let first = self.f.state.roots.len();
        let (start, end) = (self.regions[r].start, self.regions[r].end);
        let mut a = self.points[start].clone();
        let mut b = self.points[end].clone();
        find_roots(&mut self.f, &mut a, &mut b);
        first
    }

    /// Splits region `r` at `v`: `r` keeps the stretch up to `v`, the new
    /// region after it (returned) the rest, with `r`'s class.
    fn split(&mut self, r: usize, v: Fval<CurveData>) -> usize {
        let p = self.point(v);
        let region = self.regions[r];
        let tail = Region {
            start: p,
            end: region.end,
            length: 0.0,
            cvty: region.cvty,
        };
        let tail = Region {
            length: self.length(&tail),
            ..tail
        };
        self.regions.insert(r + 1, tail);
        self.regions[r].end = p;
        self.regions[r].length = self.length(&self.regions[r]);
        r + 1
    }

    /// Merges region `r + 1` into region `r`.
    fn absorb_next(&mut self, r: usize) {
        let next = self.regions.remove(r + 1);
        let region = &mut self.regions[r];
        region.length += next.length;
        region.end = next.end;
    }

    /// Merges two neighbouring regions, `a` and `b` in either order: the
    /// survivor is the earlier one and takes `a`'s class; returns it.
    fn merge_pair(&mut self, a: usize, b: usize) -> usize {
        let (ta, tb) = (
            self.points[self.regions[a].start].t,
            self.points[self.regions[b].start].t,
        );
        if ta <= tb && ta + 1e-11 <= tb {
            self.absorb_next(a);
            a
        } else {
            self.regions[b].cvty = self.regions[a].cvty;
            self.absorb_next(b);
            b
        }
    }

    /// Classes region `r` by the roots of the function in it, splitting it
    /// where the function crosses or touches zero from one side to the
    /// other.
    fn process_region(&mut self, r: usize) {
        let first = self.region_roots(r);
        self.regions[r].cvty = Cvty::UNSET;
        let roots: Vec<Root<CurveData>> = self.f.state.roots[first..].to_vec();
        let sides = |t: RootType| matches!(t, RootType::Above | RootType::Below);
        if roots.is_empty() {
            let (fa, fb) = (
                self.points[self.regions[r].start].f,
                self.points[self.regions[r].end].f,
            );
            self.regions[r].cvty = class_of_values(fa.min(fb), fa.max(fb), self.tol);
            return;
        }
        let mut c = Cvty::UNSET;
        let mut splits = Vec::new();
        for root in &roots {
            if root.entry == RootType::Above || root.leave == RootType::Above {
                c.set(Cvty::CONVEX, true);
            }
            if root.entry == RootType::Below || root.leave == RootType::Below {
                c.set(Cvty::CONCAVE, true);
            }
            if sides(root.entry) && sides(root.leave) {
                splits.push(root.clone());
            }
        }
        if c == Cvty::UNSET {
            c.set(Cvty::TANGENT, true);
        }
        if c.has(Cvty::CONVEX | Cvty::CONCAVE) {
            c.set(Cvty::MIXED, true);
        }
        self.regions[r].cvty = c;
        let mut r = r;
        for root in splits {
            let at = match &root.coi {
                Some(coi) => self.f.at((root.fval.t + coi.t) * 0.5),
                None => root.fval.clone(),
            };
            let next = self.split(r, at);
            self.regions[r].cvty = side_class(root.entry);
            self.regions[next].cvty = side_class(root.leave);
            r = next;
        }
    }

    /// The region at `r` is tangent: where either neighbour meets it at a
    /// value off zero, it is not strictly tangent and joins a neighbour (or
    /// is cut where the function touches zero nearest it). Returns the
    /// region to go on from.
    fn strictly_tangent(&mut self, r: usize) -> usize {
        if !self.regions[r].cvty.has(Cvty::TANGENT) {
            return r + 1;
        }
        let n = self.regions.len();
        let start_f = self.points[self.regions[r].start].f;
        let end_f = self.points[self.regions[r].end].f;
        let prev = (r != 0 && self.resnor < start_f.abs()).then(|| r - 1);
        let next = (r + 1 != n && self.resnor < end_f.abs()).then_some(r + 1);
        let tangent = |a: &Self, i: usize| a.regions[i].cvty.has(Cvty::TANGENT);
        match (prev, next) {
            (None, None) => return r + 1,
            (Some(p), None) => return self.merge_pair(p, r),
            (None, Some(x)) => return self.merge_pair(x, r),
            (Some(p), Some(x)) => {
                if tangent(self, p) && tangent(self, x) {
                    self.absorb_next(r);
                    self.absorb_next(p);
                    return p;
                }
                if tangent(self, p) {
                    return self.merge_pair(p, r);
                }
                if tangent(self, x) {
                    return self.merge_pair(x, r);
                }
            }
        }
        let (p, x) = (r - 1, r + 1);
        self.f.no_coincident = true;
        let mut found = None;
        for i in [r, p, x] {
            let first = self.region_roots(i);
            if let Some(root) = self.f.state.roots.get(first).cloned() {
                found = Some(root);
                break;
            }
        }
        let at = match found {
            Some(root) => match &root.coi {
                Some(coi) => self.f.at((root.fval.t + coi.t) * 0.5),
                None => root.fval,
            },
            None => {
                let mid = (self.points[self.regions[r].end].t
                    + self.points[self.regions[r].start].t)
                    * 0.5;
                self.f.at(mid)
            }
        };
        self.f.no_coincident = false;
        let (rs, re) = (
            self.points[self.regions[r].start].t,
            self.points[self.regions[r].end].t,
        );
        let last = if (rs - at.t).abs() < 1e-11 {
            self.merge_pair(x, r)
        } else if (re - at.t).abs() < 1e-11 {
            self.merge_pair(p, r)
        } else if at.t < rs {
            let piece = self.split(p, at);
            let r = piece + 1;
            let joined = self.merge_pair(r + 1, r);
            self.merge_pair(joined, piece)
        } else if re < at.t {
            self.split(x, at);
            let joined = self.merge_pair(p, r);
            self.merge_pair(joined, joined + 1)
        } else {
            self.split(r, at);
            let joined = self.merge_pair(p, r);
            self.merge_pair(joined + 2, joined + 1)
        };
        last + 1
    }

    /// The function's value at the shared point `m` of two neighbouring
    /// regions of one class keeps them apart: it reaches zero there (or
    /// nearer zero close by, where the shared point then moves).
    fn keeps_apart(&mut self, r1: usize, r2: usize) -> bool {
        let cvty = self.regions[r1].cvty;
        let m = self.regions[r1].end;
        let mf = self.points[m].f;
        if self.tol < mf.abs() {
            return false;
        }
        let touches = |f: f64, resnor: f64| {
            (cvty.has(Cvty::CONVEX) && f <= resnor) || (cvty.has(Cvty::CONCAVE) && -resnor <= f)
        };
        if touches(mf, self.resnor) {
            return true;
        }
        if self.tol < self.resnor + 1e-11 {
            return false;
        }
        let mut a = self.points[self.regions[r1].start].clone();
        let mut b = self.points[self.regions[r2].end].clone();
        let mv = self.points[m].clone();
        if !self.leave_tolerance(&mv, &mut a) || !self.leave_tolerance(&mv, &mut b) {
            return true;
        }
        let mut best = mv.clone();
        if cvty.has(Cvty::CONCAVE) {
            for (mut lo, mut hi) in [(a.clone(), mv.clone()), (mv.clone(), b.clone())] {
                if let Some(v) = find_maximum(&mut self.f, &mut lo, &mut hi)
                    && best.f < v.f
                {
                    best = v;
                }
            }
        } else {
            for (lo, hi) in [(a.clone(), mv.clone()), (mv.clone(), b.clone())] {
                if let Some(v) = self.minimum(&lo, &hi)
                    && v.f < best.f
                {
                    best = v;
                }
            }
        }
        if mv.t != best.t {
            self.points[m] = best.clone();
            self.regions[r1].length = self.length(&self.regions[r1]);
            self.regions[r2].length = self.length(&self.regions[r2]);
        }
        touches(best.f, self.resnor)
    }

    /// Moves `end` to where the function, crawling from `m` (within the
    /// tolerance of zero), first leaves the tolerance; `false` where it
    /// does not leave it before `end`.
    fn leave_tolerance(&mut self, m: &Fval<CurveData>, end: &mut Fval<CurveData>) -> bool {
        if end.f.abs() <= self.tol {
            let (lo, hi) = if end.t <= m.t {
                (end.clone(), m.clone())
            } else {
                (m.clone(), end.clone())
            };
            match crawl(&mut self.f, &lo, &hi) {
                (CrawlCode::Failed, CrawlEnd::At(v)) => *end = v,
                _ => return false,
            }
        }
        true
    }

    /// The smallest value of the function between `a` and `b`.
    fn minimum(&mut self, a: &Fval<CurveData>, b: &Fval<CurveData>) -> Option<Fval<CurveData>> {
        let negate = |v: &Fval<CurveData>| {
            let flip = |x: f64| if x == NULL { NULL } else { -x };
            Fval {
                f: flip(v.f),
                df: flip(v.df),
                d2f: flip(v.d2f),
                kind: 0,
                ..v.clone()
            }
        };
        self.f.tp.invert();
        let (mut na, mut nb) = (negate(a), negate(b));
        let m = find_maximum(&mut self.f, &mut na, &mut nb);
        self.f.tp.invert();
        m.map(|v| negate(&v))
    }

    /// Merges away regions shorter than their tolerance: the first and last
    /// regions into their neighbours, then each inner region whose ends
    /// lie within `mid_tol` of each other into its shorter long neighbour.
    /// Returns the number of merges, or `None` where an inner short region
    /// has no long neighbour.
    fn remove_short(&mut self, start_tol: f64, end_tol: f64, mid_tol: f64) -> Option<usize> {
        let mut count = 0;
        loop {
            let mut changed = 0;
            if 2 <= self.regions.len() {
                let last = self.regions.len() - 1;
                if end_tol < 0.0 || self.short(last, end_tol) {
                    self.absorb_next(last - 1);
                    changed += 1;
                }
            }
            if 2 <= self.regions.len() && (start_tol < 0.0 || self.short(0, start_tol)) {
                self.regions[0].cvty = self.regions[1].cvty;
                self.absorb_next(0);
                changed += 1;
            }
            count += changed;
            if changed == 0 {
                break;
            }
        }
        if self.regions.len() <= 2 {
            return Some(count);
        }
        let mut short: Vec<f64> = (1..self.regions.len() - 1)
            .filter(|&i| self.short(i, mid_tol))
            .map(|i| self.points[self.regions[i].start].t)
            .collect();
        while !short.is_empty() {
            let mut best: Option<(usize, usize)> = None;
            for (k, &t) in short.iter().enumerate() {
                let c = self.index_at(t);
                let (p, x) = (c - 1, c + 1);
                let sp = self.short(p, mid_tol);
                let sx = self.short(x, mid_tol);
                let pick = match (sp, sx) {
                    (true, true) => None,
                    (true, false) => Some(x),
                    (false, true) => Some(p),
                    (false, false) => Some(if self.regions[p].length < self.regions[x].length {
                        p
                    } else {
                        x
                    }),
                };
                if let Some(n) = pick
                    && best.is_none_or(|(b, _)| self.regions[n].length < self.regions[b].length)
                {
                    best = Some((n, k));
                }
            }
            let (n, k) = best?;
            let last = short.len() - 1;
            short.swap(k, last);
            let c = self.index_at(short[last]);
            let nt = self.points[self.regions[n].start].t;
            let ct = self.points[self.regions[c].start].t;
            if ct < nt || ct < nt + 1e-11 {
                self.regions[c].cvty = self.regions[n].cvty;
                self.absorb_next(c);
            } else {
                self.absorb_next(n);
            }
            count += 1;
            short.pop();
        }
        Some(count)
    }

    /// The region that starts at parameter `t`.
    fn index_at(&self, t: f64) -> usize {
        self.regions
            .iter()
            .position(|r| self.points[r.start].t == t)
            .unwrap_or(0)
    }

    /// The region's ends lie within `tol` of each other.
    fn short(&self, r: usize, tol: f64) -> bool {
        let region = &self.regions[r];
        close(
            self.points[region.start].data.curve[0],
            self.points[region.end].data.curve[0],
            tol,
        )
    }

    /// Merges neighbouring regions of one class that nothing keeps apart;
    /// returns the number of merges.
    fn merge_alike(&mut self) -> usize {
        let mut count = 0;
        let mut r = 0;
        while r + 1 < self.regions.len() {
            let (c1, c2) = (self.regions[r].cvty, self.regions[r + 1].cvty);
            if c1 == c2 && (c1.has(Cvty::TANGENT) || !self.keeps_apart(r, r + 1)) {
                self.absorb_next(r);
                count += 1;
            } else {
                r += 1;
            }
        }
        count
    }

    /// Cuts `range` into regions at the curve's discontinuities and classes
    /// them.
    fn analyze(&mut self, range: Interval, cuts: &[f64]) {
        if range.start.partial_cmp(&range.end) != Some(std::cmp::Ordering::Less) {
            return;
        }
        let a = self.f.at(range.start);
        self.point(a);
        let b = self.f.at(range.end);
        self.point(b);
        for &t in cuts {
            if range.start <= t && t <= range.end {
                let v = self.f.at(t);
                self.point(v);
            }
        }
        let mut order: Vec<usize> = (0..self.points.len()).collect();
        order.sort_by(|&i, &j| self.points[i].t.total_cmp(&self.points[j].t));
        self.regions = order
            .windows(2)
            .map(|w| {
                let r = Region {
                    start: w[0],
                    end: w[1],
                    length: 0.0,
                    cvty: Cvty::UNSET,
                };
                Region {
                    length: self.length(&r),
                    ..r
                }
            })
            .collect();
        let mut r = 0;
        let mut originals = self.regions.len();
        while originals != 0 {
            let before = self.regions.len();
            self.process_region(r);
            r += 1 + (self.regions.len() - before);
            originals -= 1;
        }
        if self.resnor + 1e-11 < self.tol && 1 < self.regions.len() {
            let mut r = 0;
            while r < self.regions.len() {
                r = self.strictly_tangent(r);
            }
        }
        self.merge_alike();
    }
}

/// The class of a stretch whose values lie in `[lo, hi]` with no root.
fn class_of_values(lo: f64, hi: f64, tol: f64) -> Cvty {
    let mut c = Cvty::UNSET;
    if lo <= -tol {
        c.set(Cvty::CONCAVE, true);
    }
    if tol <= hi {
        c.set(Cvty::CONVEX, true);
    }
    if c == Cvty::UNSET {
        c.set(Cvty::TANGENT, true);
    }
    if c.has(Cvty::CONVEX | Cvty::CONCAVE) {
        c.set(Cvty::MIXED, true);
    }
    c
}

/// The class of the side of zero a root is entered from or left to.
fn side_class(side: RootType) -> Cvty {
    Cvty(match side {
        RootType::Above => Cvty::CONVEX,
        RootType::Below => Cvty::CONCAVE,
        _ => Cvty::UNKNOWN,
    })
}

/// One stretch of an edge of one convexity class.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CvtySegment {
    /// The class.
    pub class: EdgeConvexity,
    /// The edge parameter where the stretch starts.
    pub start: f64,
    /// The point where it starts.
    pub point: Vector3,
}

/// The stretches of `edge` of one convexity class each, in order along the
/// edge, with tangent tolerance `tol`, over `range` of the curve's
/// parameters (the whole edge where `None` or empty). The stretches start at
/// edge parameters. Empty where the edge has no triple-product function,
/// where `range` misses the edge, or where a short stretch could not be
/// merged away.
#[must_use]
pub fn calc_cvty_segments(
    topo: &Topology,
    edge: EdgeId,
    tol: f64,
    range: Option<Interval>,
) -> Vec<CvtySegment> {
    let Some(f) = CvtyFunction::of_edge(topo, edge, tol) else {
        return Vec::new();
    };
    let Some(e) = topo.edge(edge) else {
        return Vec::new();
    };
    let edge_range = f.range();
    // The range is turned into edge parameters and limits the edge's range.
    let range = match range.filter(|r| r.start <= r.end) {
        Some(r) => {
            let r = if e.reversed {
                Interval::new(-r.end, -r.start)
            } else {
                r
            };
            Interval::new(r.start.max(edge_range.start), r.end.min(edge_range.end))
        }
        None => edge_range,
    };
    // The curve's discontinuities, in edge parameters.
    let cuts: Vec<f64> = e
        .curve
        .as_ref()
        .map(super::discontinuities::of_curve)
        .unwrap_or_default()
        .into_iter()
        .map(|t| if e.reversed { -t } else { t })
        .collect();
    let mut an = Analyzer::new(f);
    an.analyze(range, &cuts);
    if 1 < an.regions.len() {
        // The crate's edges and vertices carry no tolerance of their own.
        let mid = RESABS;
        let start_tol = RESABS;
        let end_tol = RESABS;
        match an.remove_short(start_tol, end_tol, mid) {
            None => return Vec::new(),
            Some(0) => {}
            Some(_) => {
                an.merge_alike();
            }
        }
    }
    an.regions
        .iter()
        .map(|r| {
            let start = &an.points[r.start];
            let class = if r.cvty.has(Cvty::TANGENT) {
                let end = &an.points[r.end];
                let tangent_at = |v: &Fval<CurveData>| {
                    v.data
                        .point
                        .resolve(tol, USE_DEFAULT, USE_DEFAULT)
                        .has(Cvty::TANGENT)
                };
                if !tangent_at(start) && !tangent_at(end) {
                    EdgeConvexity::Knife
                } else {
                    EdgeConvexity::Tangent
                }
            } else {
                r.cvty.edge_class()
            };
            CvtySegment {
                class,
                start: start.t,
                point: start.data.curve[0],
            }
        })
        .collect()
}
