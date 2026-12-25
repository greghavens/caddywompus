//! Laying a face's grid lines across it: after the boundary has a point on every line it
//! crosses, each line is drawn from a point where the boundary falls through it to the
//! next point along the line where the boundary rises through it, cutting the face into
//! strips, and the strips are then cut by the next direction's lines the same way.
//!
//! For each line, every rising or falling run of the boundary that reaches the line is
//! walked from where the previous line left it, through the points within a hundredth of
//! the spacing of the line. The run's crossing is the point among those furthest back
//! along the line (on a rising run) or furthest on (on a falling run), skipping a run end
//! where the loop does not turn clockwise; the stretch along the line the walk covered,
//! widened to where the run's edges meet the band's edges, is kept too. Crossings are
//! sorted along the line and taken in pairs; a falling crossing followed by a rising one
//! gets an edge between them, unless the two are within 1e-11 along the line, the gap
//! between them lies within a stretch some run covers, or the new edge would turn back
//! against the boundary at either end.

use super::boundary::{RESNOR, WorkingFace};
use super::grid_split::{GridLadder, Run, runs, split_runs};
use super::mesh::{BIT25, Link, OUTSIDE, SINGULAR, SWEEP_SEAM, UseId, UseSet};
use super::seam::{ring_pair, splice};

/// Two points closer than this along a line are not joined; a stretch covers a gap to
/// within it.
const GAP_TOL: f64 = 1e-11;

/// A run of the boundary as the lines are laid: the run and the use the next line's walk
/// starts from (the run's start on a rising run, its end otherwise, at first).
#[derive(Clone, Copy, Debug)]
struct Chain {
    run: Run,
    current: UseId,
}

/// A closed stretch along a line, empty when `hi < lo`.
#[derive(Clone, Copy, Debug)]
struct Span {
    lo: f64,
    hi: f64,
}

impl Span {
    const EMPTY: Self = Self { lo: 1.0, hi: 0.0 };

    fn is_empty(&self) -> bool {
        self.hi < self.lo
    }

    /// Widens the stretch to take in `x`.
    fn add(&mut self, x: f64) {
        if self.lo <= self.hi {
            if x < self.lo {
                self.lo = x;
            } else if self.hi < x {
                self.hi = x;
            }
        } else {
            self.lo = x;
            self.hi = x;
        }
    }

    /// Widens the stretch to take in `o`.
    fn join(&mut self, o: &Self) {
        if self.is_empty() {
            *self = *o;
            return;
        }
        if o.is_empty() {
            return;
        }
        if o.lo < self.lo {
            self.lo = o.lo;
        }
        if self.hi < o.hi {
            self.hi = o.hi;
        }
    }

    /// Whether the stretch covers `o` to within `tol`.
    fn covers(&self, o: &Self, tol: f64) -> bool {
        if o.is_empty() {
            return true;
        }
        if self.is_empty() {
            return false;
        }
        self.lo - tol <= o.lo && o.hi <= self.hi + tol
    }
}

/// Where a run meets a line: the use (none when no use in the band could be taken), the
/// chain, the position along the line, and −1 for a falling run, 1 for a rising one, 0
/// when there is no use.
#[derive(Clone, Copy, Debug)]
struct Crossing {
    at: Option<UseId>,
    chain: usize,
    along: f64,
    sign: i32,
}

/// The use before `u` around its loop.
fn prev(mesh: &UseSet, u: UseId) -> UseId {
    mesh.get(mesh.get(mesh.get(u).mate).next).mate
}

/// The kernel's order of crossings: along the line (to within [`RESNOR`]), then rising
/// before falling, then, between two crossings of the same sign, one whose use comes
/// three steps on from the other's.
fn before(mesh: &UseSet, a: &Crossing, b: &Crossing) -> bool {
    if a.along < b.along - RESNOR {
        return true;
    }
    if b.along + RESNOR < a.along {
        return false;
    }
    if b.sign < a.sign {
        return true;
    }
    if a.sign < b.sign {
        return false;
    }
    let ahead = |u: UseId| {
        let nn = mesh.get(mesh.get(u).next).next;
        mesh.get(mesh.get(nn).mate).next
    };
    if let Some(x) = a.at
        && Some(ahead(x)) == b.at
    {
        return a.sign == -1;
    }
    if let Some(y) = b.at
        && Some(ahead(y)) == a.at
    {
        return a.sign == 1;
    }
    false
}

/// Sorts the crossings the kernel's way: an insertion sort with [`before`].
fn sort_crossings(mesh: &UseSet, x: &mut [Crossing]) {
    for i in 1..x.len() {
        let v = x[i];
        if before(mesh, &v, &x[0]) {
            x.copy_within(0..i, 1);
            x[0] = v;
        } else {
            let mut j = i;
            while before(mesh, &v, &x[j - 1]) {
                x[j] = x[j - 1];
                j -= 1;
            }
            x[j] = v;
        }
    }
}

/// Twice the signed area of the triangle `a`, `b`, `c` in parameter space, halved: the
/// kernel's turn test.
fn turn(mesh: &UseSet, a: UseId, b: UseId, c: UseId) -> f64 {
    let (a, b, c) = (mesh.get(a).uv, mesh.get(b).uv, mesh.get(c).uv);
    (((b.y - c.y) * a.x - (b.x - c.x) * a.y) + (c.y * b.x - c.x * b.y)) * 0.5
}

/// The kernel's copy of a point onto a new use: its parameters, its outside and singular
/// flags, its link when it has one, and its sweep-seam flag; the position goes stale.
fn copy_point(mesh: &mut UseSet, to: UseId, from: UseId) {
    let src = mesh.get(from).clone();
    let d = mesh.get_mut(to);
    d.uv = src.uv;
    d.flags = (d.flags & !OUTSIDE) | (src.flags & OUTSIDE);
    if src.link != Link::None {
        d.link = src.link;
    }
    d.flags = (d.flags & !SINGULAR) | (src.flags & SINGULAR);
    d.flags = (d.flags & !SWEEP_SEAM) | (src.flags & SWEEP_SEAM);
    d.position_stale = true;
    d.state2 = false;
}

/// Whether a use in the band may be a run's crossing: not a run end where the loop turns
/// counterclockwise.
fn may_cross(c: &Chain, p: UseId) -> bool {
    if p == c.run.start {
        c.run.start_clockwise
    } else if p == c.run.end {
        c.run.end_clockwise
    } else {
        true
    }
}

/// Walks a rising chain through the band around `line`: the stretch it covers and its
/// crossing, or nothing when no use lies in the band. Moves the chain on to the first use
/// in the band.
fn walk_rising(
    mesh: &UseSet,
    ch: &mut Chain,
    k: usize,
    g: &GridLadder,
    line: f64,
    tol: f64,
) -> Option<(Span, Crossing)> {
    let mut first: Option<UseId> = None;
    let mut best: Option<UseId> = None;
    let mut along = 0.0;
    let mut span = Span::EMPTY;
    let mut p = ch.current;
    let mut c = g.coords(mesh.get(p).uv);
    let mut s;
    loop {
        s = 0;
        if line + tol < c.1 {
            s = 1;
            break;
        }
        if line - tol <= c.1 {
            if first.is_none() {
                first = Some(p);
                along = c.0;
            }
            let pick = best.is_none() || c.0 < span.lo;
            if pick && may_cross(ch, p) {
                best = Some(p);
                along = c.0;
            }
            span.add(c.0);
        } else {
            s = -1;
        }
        if p == ch.run.end {
            break;
        }
        p = mesh.get(p).next;
        c = g.coords(mesh.get(p).uv);
        if p == ch.current {
            return None;
        }
    }
    let f = first?;
    if f != ch.current {
        let a = g.coords(mesh.get(f).uv);
        let b = g.coords(mesh.get(prev(mesh, f)).uv);
        span.add(((line - tol) - b.1) * (a.0 - b.0) / (a.1 - b.1) + b.0);
    }
    if s == 1 {
        let a = g.coords(mesh.get(prev(mesh, p)).uv);
        let b = g.coords(mesh.get(p).uv);
        span.add(((line + tol) - a.1) * (b.0 - a.0) / (b.1 - a.1) + a.0);
    }
    ch.current = f;
    Some((
        span,
        Crossing {
            at: best,
            chain: k,
            along,
            sign: i32::from(best.is_some()),
        },
    ))
}

/// Walks a falling chain back from its current use through the band around `line`, as
/// [`walk_rising`] does forwards.
fn walk_falling(
    mesh: &UseSet,
    ch: &mut Chain,
    k: usize,
    g: &GridLadder,
    line: f64,
    tol: f64,
) -> Option<(Span, Crossing)> {
    let mut first: Option<UseId> = None;
    let mut best: Option<UseId> = None;
    let mut along = 0.0;
    let mut span = Span::EMPTY;
    let mut p = ch.current;
    let mut c = g.coords(mesh.get(p).uv);
    let mut s;
    loop {
        s = 0;
        if line + tol < c.1 {
            s = 1;
            break;
        }
        if line - tol <= c.1 {
            if first.is_none() {
                first = Some(p);
                along = c.0;
            }
            let pick = best.is_none() || span.hi < c.0;
            if pick && may_cross(ch, p) {
                best = Some(p);
                along = c.0;
            }
            span.add(c.0);
        } else {
            s = -1;
        }
        if p == ch.run.start {
            break;
        }
        p = prev(mesh, p);
        c = g.coords(mesh.get(p).uv);
        if p == ch.current {
            return None;
        }
    }
    let f = first?;
    if f != ch.current {
        let a = g.coords(mesh.get(f).uv);
        let b = g.coords(mesh.get(mesh.get(f).next).uv);
        span.add(((line - tol) - b.1) * (a.0 - b.0) / (a.1 - b.1) + b.0);
    }
    if s == 1 {
        let a = g.coords(mesh.get(mesh.get(p).next).uv);
        let b = g.coords(mesh.get(p).uv);
        span.add(((line + tol) - a.1) * (b.0 - a.0) / (b.1 - a.1) + a.0);
    }
    ch.current = f;
    Some((
        span,
        Crossing {
            at: best,
            chain: k,
            along,
            sign: -i32::from(best.is_some()),
        },
    ))
}

/// Joins a falling crossing to the rising one after it, when the kernel would.
// The negated comparison sends NaN positions the way the kernel does.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn join_pair(
    mesh: &mut UseSet,
    chains: &mut [Chain],
    spans: &[Span],
    x: &mut [Crossing],
    j: usize,
    g: &GridLadder,
) {
    let (a, b) = (x[j], x[j + 1]);
    let (Some(ua), Some(ub)) = (a.at, b.at) else {
        return;
    };
    if !(a.sign < 0 && 0 < b.sign && ua != ub) {
        return;
    }
    let ca = g.coords(mesh.get(ua).uv);
    let cb = g.coords(mesh.get(ub).uv);
    if !(ca.0 + GAP_TOL <= cb.0) {
        return;
    }
    let gap = Span {
        lo: ca.0.min(cb.0),
        hi: ca.0.max(cb.0),
    };
    if spans.iter().any(|s| s.covers(&gap, GAP_TOL)) {
        return;
    }
    let (ra, rb) = (chains[a.chain].run, chains[b.chain].run);
    if GAP_TOL < (ca.1 - cb.1).abs() {
        let mut t = [1.0; 4];
        if ua != ra.start {
            t[0] = turn(mesh, prev(mesh, ua), ua, ub);
        }
        if ua != ra.end {
            t[1] = turn(mesh, ub, ua, mesh.get(ua).next);
        }
        if ub != rb.start {
            t[2] = turn(mesh, prev(mesh, ub), ub, ua);
        }
        if ub != rb.end {
            t[3] = turn(mesh, ua, ub, mesh.get(ub).next);
        }
        if t.iter().any(|&v| v < 0.0) {
            return;
        }
    }
    let (na, nb) = ring_pair(mesh, 0);
    splice(mesh, na, ua);
    copy_point(mesh, na, ua);
    splice(mesh, nb, ub);
    copy_point(mesh, nb, ub);
    mesh.set_flag(na, BIT25, true);
    mesh.set_flag(nb, BIT25, true);
    chains[a.chain].current = na;
    chains[b.chain].current = ub;
    if j + 2 < x.len() {
        let k = x[j + 2].chain;
        if chains[k].run.end == ub {
            chains[k].run.end = nb;
            chains[k].current = nb;
            x[j + 2].at = Some(nb);
        }
    }
}

/// Lays the lines of `g` across the runs: every line but the first and last, in order.
fn lay_lines(mesh: &mut UseSet, runs: &[Run], g: &GridLadder) {
    if g.is_degenerate() {
        return;
    }
    let tol = g.ladder.spacing * 0.01;
    let mut chains: Vec<Chain> = runs
        .iter()
        .map(|&run| Chain {
            run,
            current: if run.direction < 1 {
                run.end
            } else {
                run.start
            },
        })
        .collect();
    let n = g.ladder.n as u32;
    let mut i: u32 = 1;
    while i != 0 && i < n {
        let line = g.line(i as i32);
        let mut spans = Vec::new();
        let mut x = Vec::new();
        for (k, ch) in chains.iter_mut().enumerate() {
            let r = ch.run;
            let rising =
                !(r.direction < 1 || line < r.start_across - tol || r.end_across + tol < line);
            let got = if rising {
                walk_rising(mesh, ch, k, g, line, tol)
            } else if r.direction < 0 && r.end_across - tol <= line && line <= r.start_across + tol
            {
                walk_falling(mesh, ch, k, g, line, tol)
            } else {
                None
            };
            if let Some((s, c)) = got {
                spans.push(s);
                x.push(c);
            }
        }
        if 1 < spans.len() {
            spans.sort_by(|a, b| a.lo.partial_cmp(&b.lo).unwrap_or(std::cmp::Ordering::Equal));
            let mut j = 0;
            while j + 1 < spans.len() {
                if spans[j + 1].lo <= spans[j].hi {
                    let o = spans.remove(j + 1);
                    spans[j].join(&o);
                } else {
                    j += 1;
                }
            }
        }
        sort_crossings(mesh, &mut x);
        let mut j = 0;
        while j + 1 < x.len() {
            join_pair(mesh, &mut chains, &spans, &mut x, j, g);
            j += 2;
        }
        i += 1;
    }
}

/// The faceter's grid building for a face whose boundary has been split on its grid: the
/// first direction's lines are laid across the face's loops, then each later direction's
/// lines across every strip of more than two uses the earlier lines made. Before each
/// direction's lines are laid, the edges they cross are split, for the first direction
/// only when `merged` (the face's loops were merged first) or `single_node` is set.
/// Interior edges are split only with `single_node` (the working face's single-node
/// flag); boundary edges on the first direction only when `merged`. Nothing is done when
/// the face's loops enclose a negative area.
pub fn build_grids(
    wf: &mut WorkingFace<'_>,
    ladders: &[GridLadder],
    merged: bool,
    single_node: bool,
) {
    let Some(first) = ladders.first() else {
        return;
    };
    let loops = wf.mesh.loops();
    let (rs, ok) = runs(&wf.mesh, &loops, first);
    if !ok {
        return;
    }
    if merged || single_node {
        split_runs(wf, &rs, first, single_node, merged);
    }
    lay_lines(&mut wf.mesh, &rs, first);
    for g in &ladders[1..] {
        for f in wf.mesh.loops() {
            if wf.mesh.ring(f).len() > 2 {
                let (rs, _) = runs(&wf.mesh, &[f], g);
                split_runs(wf, &rs, g, single_node, true);
                lay_lines(&mut wf.mesh, &rs, g);
            }
        }
    }
}
