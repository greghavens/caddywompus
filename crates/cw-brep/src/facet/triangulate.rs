//! Triangulating a face's working mesh the way the kernel's faceter does: every loop is
//! swept in a lexical order (v, then u, each compared to within 2e-9 and then on a 1e-9
//! grid to within 1e-11), its local minima classified as starts of monotone pieces or
//! not, and each piece then cut into triangles from its lowest point upwards along its
//! two chains, a diagonal drawn wherever the chain turns convexly.
//!
//! A loop that is not one monotone piece is first regularized: its minima are swept
//! upwards, once in the parameters as they are and once half turned, keeping the chains
//! that bound each region of the loop, and every minimum where two pieces meet is joined
//! by a diagonal to the highest point swept between the chains around it.

use super::boundary::{RESABS, RESNOR};
use super::mesh::{AT_VERTEX, BIT25, DELETED, Link, MARK, ON_BOX, OUTSIDE, UseId, UseSet};
use super::seam::join;
use super::smooth::loops_near_boundary;

/// The lexical order's tolerances: first comparison, snapping grid, snapped comparison.
const COARSE: f64 = 2e-9;
const SNAP: f64 = 1e-9;
const FINE: f64 = 1e-11;

/// The squared sine above which a turn counts as clearly convex or reflex.
const TURN: f64 = 1e-4;

/// A loop the triangulation could not handle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TriangulateError {
    /// The loop (one of its uses) has no minimum in either sweep, and the refinement's
    /// conversion mode sends such a loop to a routine that is not ported.
    NoMinimum(UseId),
    /// The sweep could not place a minimum of a face with holes, which sends the face to
    /// a routine that cuts its loops apart first, not ported.
    HolesUnjoined,
    /// The face's single-node flag sends a face with holes to a routine that is not
    /// ported.
    SingleNodeHoles,
}

/// The frame a sweep reads parameters in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Frame {
    /// The parameters as they are.
    Identity,
    /// Turned half a turn: (−u, −v).
    HalfTurn,
}

impl Frame {
    fn map(self, mesh: &UseSet, u: UseId) -> (f64, f64) {
        let p = mesh.get(u).uv;
        match self {
            Frame::Identity => (p.x, p.y),
            Frame::HalfTurn => (-p.x, -p.y),
        }
    }
}

/// What the kernel asks about the body at a face vertex where the loop turns too little
/// to tell its convexity from the parameters.
pub trait FaceTopology {
    /// How the face meets itself at the vertex between the coedges `a` and `b`: 0 for a
    /// convex corner, 2 for a concave one, 1 otherwise; `None` when unknown.
    fn vertex_convexity(&self, a: Link, b: Link) -> Option<i32>;
    /// Whether two coedge links lie on the same edge.
    fn same_edge(&self, a: Link, b: Link) -> bool;
}

/// A face with no body behind it: every question unanswered.
#[derive(Clone, Copy, Debug, Default)]
pub struct NoTopology;

impl FaceTopology for NoTopology {
    fn vertex_convexity(&self, _: Link, _: Link) -> Option<i32> {
        None
    }
    fn same_edge(&self, _: Link, _: Link) -> bool {
        false
    }
}

/// One coordinate of the lexical order: −1 when `p` comes first, 1 when `q` does.
fn order1(p: f64, q: f64) -> i32 {
    let d = q - p;
    if d <= COARSE {
        if d < -COARSE {
            return 1;
        }
        let inv = 1.0 / SNAP;
        let s = (inv * q + 0.5).floor() * SNAP - (inv * p + 0.5).floor() * SNAP;
        if s <= FINE {
            return i32::from(s < -FINE);
        }
    }
    -1
}

/// The lexical order of two points: by v, then by u.
fn order(a: (f64, f64), b: (f64, f64)) -> i32 {
    let c = order1(a.1, b.1);
    if c != 0 { c } else { order1(a.0, b.0) }
}

/// The sweep state: the frame and the minima found.
struct Sweep<'a> {
    mesh: &'a mut UseSet,
    frame: Frame,
    /// (use, type) for every local minimum found, in the order found.
    events: Vec<(UseId, i32)>,
    starts: i32,
    others: i32,
    /// The diagonals drawn since the last reset, one use of each.
    made: Vec<UseId>,
    /// The regularization's chains, linked left to right between two sentinels.
    regions: Vec<Region>,
    /// The left and right sentinels' places in `regions`.
    left: usize,
    right: usize,
    /// Minima the regularization could not place in a region.
    failures: u32,
    /// Chains found ended at a point where they may close a region, in pairs.
    pending: Vec<usize>,
}

/// A chain of the regularization's sweep: the point it has reached and its neighbours.
#[derive(Clone, Copy, Debug)]
struct Region {
    /// The use the chain has reached; `None` for a sentinel.
    at: Option<UseId>,
    prev: usize,
    next: usize,
    /// [`FORWARD`] and [`ENDED`].
    flags: u8,
}

/// The chain climbs along the loop (to the right of it lies outside the loop); without
/// it the chain climbs against the loop.
const FORWARD: u8 = 1;
/// The chain has reached its top.
const ENDED: u8 = 2;

impl<'a> Sweep<'a> {
    fn new(mesh: &'a mut UseSet) -> Self {
        Sweep {
            mesh,
            frame: Frame::Identity,
            events: Vec::new(),
            starts: 0,
            others: 0,
            made: Vec::new(),
            regions: Vec::new(),
            left: 0,
            right: 0,
            failures: 0,
            pending: Vec::new(),
        }
    }

    fn cmp(&self, a: UseId, b: UseId) -> i32 {
        order(self.frame.map(self.mesh, a), self.frame.map(self.mesh, b))
    }

    fn reset(&mut self, frame: Frame) {
        self.frame = frame;
        self.events.clear();
        self.starts = 0;
        self.others = 0;
        self.made.clear();
        self.failures = 0;
        self.pending.clear();
    }

    /// Records the local minima of the loop through `f`.
    fn collect(&mut self, f: UseId, topo: &dyn FaceTopology) {
        let mut a = f;
        let mut m = self.mesh.get(a).next;
        let mut b = self.mesh.get(m).next;
        let mut before = self.cmp(a, m);
        loop {
            let after = self.cmp(m, b);
            if 0 < before && after < 0 {
                let t = classify(self.mesh, self.frame, a, m, b, false, topo);
                self.events.push((m, t));
                if t == -1 {
                    self.starts += 1;
                } else {
                    self.others += 1;
                }
            }
            a = m;
            m = b;
            b = self.mesh.get(b).next;
            before = after;
            if a == f {
                break;
            }
        }
    }

    /// Draws an edge from `p` to `q` inside their loop: new uses copying `p` and `q`,
    /// spliced into their vertex rings. Returns the use at `p` and the one at `q`.
    fn diagonal(&mut self, p: UseId, q: UseId) -> (UseId, UseId) {
        let (a, b) = join(self.mesh, p, q);
        self.made.push(a);
        (a, b)
    }

    /// Whether the loop turns convexly at the use after `p`, both legs longer than the
    /// normal resolution.
    fn convex(&self, p: UseId) -> bool {
        let m = &*self.mesh;
        let q = m.get(p).next;
        let r = m.get(q).next;
        let (a, b, c) = (m.get(p).uv, m.get(q).uv, m.get(r).uv);
        let (d5, d4) = (b.x - a.x, b.y - a.y);
        let (d3, d2) = (c.x - b.x, c.y - b.y);
        let t = RESNOR;
        let long = |x: f64, y: f64| x < -t || y < -t || t < x || t < y || t * t < x * x + y * y;
        if long(d5, d4) && long(d3, d2) {
            let cross = d2 * d5 - d3 * d4;
            if t <= cross {
                return 0.0 < cross;
            }
        }
        false
    }

    /// Cuts the monotone piece whose lowest point is `l` into triangles.
    fn monotone(&mut self, mut l: UseId) {
        loop {
            let p7 = self.mesh.prev(l);
            let p10 = self.mesh.get(l).next;
            let mut p98 = self.mesh.get(p10).next;
            let p8 = self.mesh.prev(p7);
            if p7 == p98 || p8 == p10 || p7 == p10 {
                return;
            }
            if 0 < self.cmp(p7, p10) {
                // The right chain is lower: climb it.
                let mut base = l;
                let mut top = p10;
                let mut left = p7;
                loop {
                    if self.cmp(left, p98) <= 0 {
                        break;
                    }
                    if self.convex(base) {
                        while base != left {
                            let (a, _) = self.diagonal(base, p98);
                            top = a;
                            if base == l {
                                l = a;
                            }
                            base = self.mesh.prev(a);
                            if !self.convex(base) {
                                break;
                            }
                        }
                    }
                    base = top;
                    top = p98;
                    p98 = self.mesh.get(p98).next;
                    if p98 == left {
                        break;
                    }
                }
                let mut x = l;
                loop {
                    x = self.mesh.get(x).next;
                    if self.mesh.get(x).next == left {
                        return;
                    }
                    let (a, _) = self.diagonal(left, x);
                    left = a;
                    if x == top {
                        break;
                    }
                }
                l = x;
            } else {
                // The left chain is lower: climb it.
                let (mut r14, mut r12, mut r13) = (l, p7, p8);
                let r15 = p10;
                loop {
                    if 0 <= self.cmp(r13, r15) {
                        break;
                    }
                    if self.convex(r13) {
                        while r14 != r15 {
                            let (_, b) = self.diagonal(r14, r13);
                            r13 = b;
                            r12 = r14;
                            r14 = self.mesh.get(r14).next;
                            if !self.convex(r13) {
                                break;
                            }
                        }
                    }
                    r14 = r12;
                    r12 = r13;
                    r13 = self.mesh.prev(r13);
                    if r13 == r15 {
                        break;
                    }
                }
                let mut x = l;
                loop {
                    x = self.mesh.prev(x);
                    if self.mesh.get(r15).next == x {
                        return;
                    }
                    let (a, _) = self.diagonal(x, r15);
                    x = a;
                    if self.mesh.get(r13).next == x {
                        break;
                    }
                }
                l = x;
            }
        }
    }
}

/// The regularization: the sweep of a loop's minima that joins every minimum where two
/// monotone pieces meet to the region below it.
impl Sweep<'_> {
    fn at(&self, u: UseId) -> (f64, f64) {
        self.frame.map(self.mesh, u)
    }

    /// The lexical order of the second coordinate alone.
    fn cmp_v(&self, a: UseId, b: UseId) -> i32 {
        order1(self.at(a).1, self.at(b).1)
    }

    /// The order the minima are swept in, as the kernel sorts them: −1 when `x` is
    /// swept after `y`. A tie goes to the minimum where pieces meet, then to the turn
    /// from the point before `x` through `x` to the point before `y`.
    fn event_order(&self, x: (UseId, i32), y: (UseId, i32)) -> i32 {
        let mut c = self.cmp(x.0, y.0);
        if c != 0 {
            return c;
        }
        if x.1 == 1 {
            c = -1;
        } else if y.1 == 1 {
            c = 1;
        }
        if x.0 == y.0 {
            if x.1 != y.1 {
                return c;
            }
            if self.at(x.0) == self.at(y.0) {
                return 0;
            }
        }
        if x.1 == y.1 && x.1 != 1 {
            let b = self.at(self.mesh.prev(x.0));
            let d = self.at(x.0);
            let e = self.at(self.mesh.prev(y.0));
            let cross = (d.0 - b.0) * (e.1 - d.1) - (e.0 - d.0) * (d.1 - b.1);
            c = if 0.0 < cross { -1 } else { 1 };
        }
        c
    }

    /// Whether `x` goes before `y` in the sorted minima (the last is swept first).
    fn before(&self, x: (UseId, i32), y: (UseId, i32)) -> bool {
        0 < self.event_order(x, y)
    }

    /// The kernel's insertion sort of a run of minima.
    fn insertion_sort(&self, v: &mut [(UseId, i32)]) {
        for k in 1..v.len() {
            let x = v[k];
            if self.before(x, v[0]) {
                v.copy_within(0..k, 1);
                v[0] = x;
                continue;
            }
            let mut j = k;
            while self.before(x, v[j - 1]) {
                v[j] = v[j - 1];
                j -= 1;
            }
            v[j] = x;
        }
    }

    /// Merges two sorted runs, keeping their order on ties.
    fn merge(&self, a: &[(UseId, i32)], b: &[(UseId, i32)]) -> Vec<(UseId, i32)> {
        let mut out = Vec::with_capacity(a.len() + b.len());
        let (mut i, mut j) = (0, 0);
        while i < a.len() && j < b.len() {
            if self.before(b[j], a[i]) {
                out.push(b[j]);
                j += 1;
            } else {
                out.push(a[i]);
                i += 1;
            }
        }
        out.extend_from_slice(&a[i..]);
        out.extend_from_slice(&b[j..]);
        out
    }

    /// Sorts a half of the minima the kernel's buffered way: runs of 32 by insertion,
    /// then merged pairwise.
    fn chunked_sort(&self, v: &mut [(UseId, i32)]) {
        const CHUNK: usize = 32;
        for run in v.chunks_mut(CHUNK) {
            self.insertion_sort(run);
        }
        let mut width = CHUNK;
        while width < v.len() {
            let mut start = 0;
            while start + width < v.len() {
                let end = (start + 2 * width).min(v.len());
                let merged = self.merge(&v[start..start + width], &v[start + width..end]);
                v[start..end].copy_from_slice(&merged);
                start = end;
            }
            width *= 2;
        }
    }

    /// Sorts the minima the kernel's stable way.
    fn sort_events(&mut self) {
        let mut v = std::mem::take(&mut self.events);
        if v.len() <= 32 {
            self.insertion_sort(&mut v);
        } else {
            let mid = v.len() - v.len() / 2;
            let (a, b) = v.split_at_mut(mid);
            self.chunked_sort(a);
            self.chunked_sort(b);
            let merged = self.merge(a, b);
            v.copy_from_slice(&merged);
        }
        self.events = v;
    }

    /// Adds two linked chains; returns their places.
    fn push_pair(&mut self, a: Option<UseId>, fa: u8, b: Option<UseId>, fb: u8) -> (usize, usize) {
        let n = self.regions.len();
        self.regions.push(Region {
            at: a,
            prev: n,
            next: n + 1,
            flags: fa & FORWARD,
        });
        self.regions.push(Region {
            at: b,
            prev: n,
            next: n + 1,
            flags: fb & FORWARD,
        });
        (n, n + 1)
    }

    /// Unlinks every chain between `l` and `r`; returns whether there was one.
    fn unlink_between(&mut self, l: usize, r: usize) -> bool {
        let x = self.regions[l].next;
        if x == r {
            return false;
        }
        let y = self.regions[r].prev;
        self.regions[x].prev = x;
        self.regions[y].next = y;
        self.regions[l].next = r;
        self.regions[r].prev = l;
        true
    }

    /// Puts the chains `n` and `n1` in place of every chain between `l` and `r`.
    fn replace_between(&mut self, l: usize, r: usize, n: usize, n1: usize) {
        self.unlink_between(l, r);
        self.regions[l].next = n;
        self.regions[n].prev = l;
        self.regions[n1].next = r;
        self.regions[r].prev = n1;
    }

    /// Splits the loop the minima were collected from into monotone pieces. Returns the
    /// number of diagonals drawn.
    /// With `stop`, the sweep stops at the first minimum it cannot place.
    fn regularize(&mut self, topo: &dyn FaceTopology, stop: bool) -> usize {
        if self.others == 0 {
            return 0;
        }
        self.sort_events();
        self.regions.clear();
        let (l, r) = self.push_pair(None, FORWARD, None, 0);
        self.left = l;
        self.right = r;
        while let Some(ev) = self.events.pop() {
            self.sweep_event(ev, topo);
            if stop && 0 < self.failures {
                break;
            }
        }
        self.made.len()
    }

    /// Sweeps one minimum: a start opens a region where it lies outside the loop; a
    /// minimum where pieces meet is joined to the region it lies in.
    fn sweep_event(&mut self, ev: (UseId, i32), topo: &dyn FaceTopology) {
        let (l, r) = self.locate(ev.0, topo);
        let lf = self.regions[l].flags & FORWARD != 0;
        let rf = self.regions[r].flags & FORWARD != 0;
        if ev.1 == -1 {
            if lf && !rf {
                let (n, n1) = self.push_pair(Some(ev.0), 0, Some(ev.0), FORWARD);
                self.replace_between(l, r, n, n1);
                return;
            }
        } else if ev.1 == 1 && !lf && rf {
            self.connect(ev.0, l, r, topo);
            return;
        }
        self.failures += 1;
    }

    /// Joins the minimum `ev`, inside the region between the chains `l` and `r`, to the
    /// highest point the chains between them have reached that it sees.
    fn connect(&mut self, ev: UseId, l: usize, r: usize, topo: &dyn FaceTopology) {
        let mut best = r;
        let mut i = l;
        while i != r {
            if let (Some(e), Some(b)) = (self.regions[i].at, self.regions[best].at) {
                let c = self.cmp_v(e, b);
                if 0 <= c && self.sees(ev, e, topo) {
                    let take = if c == 0 {
                        let (eu, vu, bu) = (self.at(e).0, self.at(ev).0, self.at(b).0);
                        (bu - vu).abs() > RESNOR + (eu - vu).abs()
                    } else {
                        true
                    };
                    if take {
                        best = i;
                    }
                }
            }
            i = self.regions[i].next;
        }
        let Some(target) = self.regions[best].at else {
            self.failures += 1;
            return;
        };
        let (a, b) = join(self.mesh, ev, target);
        self.made.push(a);
        let mut bi = best;
        let mut assign = true;
        if self.regions[bi].flags & FORWARD != 0 {
            let p = self.regions[bi].prev;
            if self.regions[p].at == self.regions[bi].at {
                bi = p;
            }
            if self.regions[bi].flags & FORWARD != 0 {
                assign = false;
            }
        }
        if assign {
            self.regions[bi].at = Some(b);
        }
        let (n, n1) = self.push_pair(Some(ev), FORWARD, Some(a), 0);
        self.replace_between(l, r, n, n1);
    }

    /// Whether the diagonal from `p` to `q` (lower) runs inside the loop at both ends.
    #[allow(clippy::many_single_char_names)]
    fn sees(&self, p: UseId, q: UseId, topo: &dyn FaceTopology) -> bool {
        let m = &*self.mesh;
        let (pp, pn) = (m.prev(p), m.get(p).next);
        let (qp, qn) = (m.prev(q), m.get(q).next);
        let e = self.at(p);
        let d = self.at(q);
        let p2 = self.at(pp);
        let n2 = self.at(pn);
        let p3 = self.at(qp);
        let n3 = self.at(qn);
        let mut b = true;
        if self.cmp(qp, q) < 0
            && self.cmp(qn, q) < 0
            && classify(m, self.frame, qp, q, qn, true, topo) == 1
        {
            b = false;
        }
        if self.cmp_v(pp, p) < 0 || self.cmp_v(pn, p) < 0 {
            b = false;
        }
        let v5 = 0 <= self.cmp_v(p, q) && b;
        let r = RESNOR;
        let mut v4 = v5;
        if r + d.0 <= e.0 && r + n2.0 <= e.0 {
            v4 = 0.0 < (n2.1 - e.1) * (e.0 - d.0) - (e.1 - d.1) * (n2.0 - e.0) && v5;
        }
        if e.0 <= d.0 - r && e.0 <= p2.0 - r {
            v4 = 0.0 < (d.1 - e.1) * (e.0 - p2.0) - (e.1 - p2.1) * (d.0 - e.0) && v4;
        }
        if r + e.0 <= d.0 && r + p3.0 <= d.0 {
            v4 = 0.0 < (e.1 - d.1) * (d.0 - p3.0) - (d.1 - p3.1) * (e.0 - d.0) && v4;
        }
        if d.0 <= e.0 - r && d.0 <= n3.0 - r {
            v4 = 0.0 < (n3.1 - d.1) * (d.0 - e.0) - (d.1 - e.1) * (n3.0 - d.0) && v4;
        }
        if self.cmp(q, qn) < 0 {
            v4 = 0.0 < (n3.1 - d.1) * (d.0 - e.0) - (d.1 - e.1) * (n3.0 - d.0) && v4;
        }
        if self.cmp(q, qp) < 0 {
            v4 = 0.0 < (e.1 - d.1) * (d.0 - p3.0) - (d.1 - p3.1) * (e.0 - d.0) && v4;
        }
        if (n3.1 - d.1) * (d.0 - p3.0) - (n3.0 - d.0) * (d.1 - p3.1) <= 0.0 {
            if 0.0 < (p3.1 - d.1) * (d.0 - n3.0) - (p3.0 - d.0) * (d.1 - n3.1)
                && 0.0 < (d.0 - e.0) * (p3.1 - d.1) - (d.1 - e.1) * (p3.0 - d.0)
            {
                return (e.1 - d.1) * (d.0 - n3.0) - (e.0 - d.0) * (d.1 - n3.1) <= 0.0 && v4;
            }
        } else if (e.1 - d.1) * (d.0 - p3.0) - (e.0 - d.0) * (d.1 - p3.1) <= 0.0
            || (d.0 - e.0) * (n3.1 - d.1) - (d.1 - e.1) * (n3.0 - d.0) <= 0.0
        {
            return false;
        }
        v4
    }

    /// The chains on either side of `ev`: the last chain it lies right of and the first
    /// it lies left of. Chains that end at a point where two of them may close a region
    /// are paired up afterwards and, where they do, unlinked.
    fn locate(&mut self, ev: UseId, topo: &dyn FaceTopology) -> (usize, usize) {
        let (mut l, mut r) = (self.left, self.right);
        if self.left != self.right {
            let mut i = self.regions[self.left].next;
            loop {
                let j = self.regions[i].next;
                if j != self.right
                    && let (Some(x), Some(y)) = (self.regions[i].at, self.regions[j].at)
                    && x != y
                {
                    let (pe, px, py) = (
                        self.mesh.get(ev).uv,
                        self.mesh.get(x).uv,
                        self.mesh.get(y).uv,
                    );
                    let near = |a: f64, b: f64| (a - b).abs() < RESNOR;
                    if near(px.x, pe.x) && near(pe.x, py.x) && near(px.y, pe.y) && near(pe.y, py.y)
                    {
                        return (i, j);
                    }
                }
                let mut closes = false;
                match self.chain_side(ev, i, &mut closes, topo) {
                    0 => {
                        r = i;
                        break;
                    }
                    1 => l = i,
                    2 if closes => self.pending.push(i),
                    _ => {}
                }
                if i == self.right {
                    break;
                }
                i = self.regions[i].next;
            }
        }
        let pending = std::mem::take(&mut self.pending);
        if pending.len().is_multiple_of(2) {
            for pair in pending.chunks(2) {
                let (a, b) = (pair[0], pair[1]);
                if a == self.left || b == self.right {
                    continue;
                }
                let (ra, rb) = (self.regions[a], self.regions[b]);
                let (Some(x), Some(y)) = (ra.at, rb.at) else {
                    continue;
                };
                if b != ra.next || a != rb.prev || ra.flags & ENDED == 0 || rb.flags & ENDED == 0 {
                    continue;
                }
                if x != y {
                    continue;
                }
                let n = self.mesh.get(x).next;
                let p = self.mesh.prev(x);
                if self.cmp_v(p, x) < 0
                    && 0 < self.cmp_v(x, n)
                    && classify(self.mesh, self.frame, p, x, n, true, topo) == 1
                {
                    self.unlink_between(ra.prev, rb.next);
                }
            }
        }
        (l, r)
    }

    /// Marks the chain `i` ended at `x`, and sets `closes` where `x` is a top the chain
    /// may close a region at.
    fn end_chain(&mut self, i: usize, x: UseId, closes: &mut bool, topo: &dyn FaceTopology) -> u8 {
        self.regions[i].flags |= ENDED;
        self.regions[i].at = Some(x);
        let n = self.mesh.get(x).next;
        let p = self.mesh.prev(x);
        if 0 <= self.cmp_v(p, x) || self.cmp_v(x, n) < 1 {
            return 2;
        }
        if classify(self.mesh, self.frame, p, x, n, true, topo) == 1 {
            *closes = true;
        }
        2
    }

    /// Climbs the chain `i` up to `ev` and tells which side of it `ev` lies: 0 left,
    /// 1 right, 2 when the chain ended below it.
    fn chain_side(
        &mut self,
        ev: UseId,
        i: usize,
        closes: &mut bool,
        topo: &dyn FaceTopology,
    ) -> u8 {
        *closes = false;
        let a = self.at(ev);
        let reg = self.regions[i];
        let Some(x0) = reg.at else {
            return reg.flags & FORWARD;
        };
        if reg.flags & ENDED != 0 {
            return 2;
        }
        let fwd = reg.flags & FORWARD != 0;
        let step = |m: &UseSet, u: UseId| if fwd { m.get(u).next } else { m.prev(u) };
        let mut b = self.at(x0);
        let mut cur = x0;
        loop {
            let mut nxt = step(self.mesh, cur);
            let mut c = self.at(nxt);
            let mut r5 = order(b, c);
            let mut below = cur;
            loop {
                cur = nxt;
                if r5 != 0 || cur == x0 {
                    break;
                }
                let r = order(c, a);
                if r < 0 {
                    b = c;
                }
                let keep = if 0 <= r { below } else { cur };
                nxt = step(self.mesh, cur);
                c = self.at(nxt);
                r5 = order(b, c);
                below = keep;
            }
            if cur == x0 && r5 < 0 {
                self.regions[i].flags |= ENDED;
                let mut top = cur;
                let mut tp = self.at(cur);
                let mut x = cur;
                loop {
                    x = self.mesh.get(x).next;
                    let p = self.at(x);
                    if tp.1 <= p.1 && (p.1 != tp.1 || tp.0 < p.0) {
                        top = x;
                        tp = p;
                    }
                    if x == x0 {
                        break;
                    }
                }
                self.regions[i].at = Some(top);
                return 2;
            }
            let r6 = order(a, b);
            if 0 <= r5 {
                return self.end_chain(i, below, closes, topo);
            }
            let ac = order(a, c);
            if ac < 1 {
                if ac != 0 {
                    let m = &*self.mesh;
                    if below == m.get(ev).mate && self.cmp(ev, below) == 0 {
                        return 1;
                    }
                    if ev != m.get(below).mate || self.cmp(ev, below) != 0 {
                        let i5 = order1(a.0, b.0);
                        let i7 = order1(a.0, c.0);
                        if 0 <= i5 || 0 <= i7 {
                            if i5 < 1 || i7 < 1 {
                                let mut q = a;
                                if r6 == 0 {
                                    q = self.at(m.get(ev).next);
                                    if 0.0 < (q.1 - c.1) * (c.0 - b.0) - (q.0 - c.0) * (c.1 - b.1) {
                                        return 0;
                                    }
                                    if 0.0 < (q.1 - b.1) * (b.0 - c.0) - (q.0 - b.0) * (b.1 - c.1) {
                                        return 1;
                                    }
                                }
                                if 0.0 < (q.1 - c.1) * (c.0 - b.0) - (q.0 - c.0) * (c.1 - b.1) {
                                    return 0;
                                }
                                if order1(q.1, c.1) == 0 {
                                    return 0;
                                }
                            }
                            return 1;
                        }
                    }
                    return 0;
                }
                let nn = step(self.mesh, cur);
                if order(c, self.at(nn)) < 1 {
                    return reg.flags & FORWARD;
                }
                return self.end_chain(i, cur, closes, topo);
            }
            b = c;
            self.regions[i].at = Some(cur);
        }
    }
}

/// The signed squared sine of the turn from `d` to `e`.
fn sine2(d: (f64, f64), e: (f64, f64)) -> (f64, f64) {
    let cross = e.1 * d.0 - e.0 * d.1;
    let n = (e.1 * e.1 + e.0 * e.0) * (d.1 * d.1 + d.0 * d.0);
    let s = cross * cross / if n == 0.0 { 1.0 } else { n };
    (if cross < 0.0 { -s } else { s }, cross)
}

/// The kernel's type of a local minimum `m` between `a` and `b`: −1 where a monotone
/// piece starts (the loop turns convexly there), 1 where two pieces meet, 0 when the
/// parameters cannot tell. With `flip` the points are read half turned and the answer
/// negated.
fn classify(
    mesh: &UseSet,
    frame: Frame,
    a: UseId,
    m: UseId,
    b: UseId,
    flip: bool,
    topo: &dyn FaceTopology,
) -> i32 {
    let s = if flip { -1.0 } else { 1.0 };
    let get = |u: UseId| {
        let p = frame.map(mesh, u);
        (p.0 * s, p.1 * s)
    };
    let p0 = get(mesh.prev(a));
    let pa = get(a);
    let pm = get(m);
    let pb = get(b);
    let p4 = get(mesh.get(b).next);
    let tol = RESABS * RESABS;
    let r = classify_points(mesh, a, m, p0, pa, pm, pb, p4, tol, topo);
    if !flip {
        return r;
    }
    match r {
        -1 => 1,
        1 => -1,
        _ => 0,
    }
}

/// The comparison of the two legs at the minimum the kernel falls back on: the turn at
/// the end of the shorter leg in raw parameters.
#[allow(clippy::too_many_arguments)]
fn leg_turn(
    mesh: &UseSet,
    a: UseId,
    m: UseId,
    p0: (f64, f64),
    pa: (f64, f64),
    pm: (f64, f64),
    pb: (f64, f64),
    p4: (f64, f64),
) -> f64 {
    let ua = mesh.get(a).uv;
    let un = mesh.get(mesh.get(a).next).uv;
    let um = mesh.get(m).uv;
    let umn = mesh.get(mesh.get(m).next).uv;
    let la = (ua.x - un.x).powi(2) + (ua.y - un.y).powi(2);
    let lm = (um.x - umn.x).powi(2) + (um.y - umn.y).powi(2);
    let (d14, d11, d16, d15) = if la <= lm {
        let d11 = pm.1 - p0.1;
        let d16 = pb.1 - pm.1;
        let d14 = pm.0 - p0.0;
        let d15 = pb.0 - pm.0;
        (d14, d11, d16, d15)
    } else {
        // cross = (p4.y − m.y)(m.x − a.x) − (p4.x − m.x)(m.y − a.y)
        let d17 = pm.0 - pa.0;
        let d15 = pm.1 - pa.1;
        let d16 = p4.0 - pm.0;
        let d14 = p4.1 - pm.1;
        let cross = d14 * d17 - d16 * d15;
        let n = (d14 * d14 + d16 * d16) * (d15 * d15 + d17 * d17);
        let v = cross * cross / if n == 0.0 { 1.0 } else { n };
        return if cross < 0.0 { -v } else { v };
    };
    let cross = d14 * d16 - d11 * d15;
    let n = (d11 * d11 + d14 * d14) * (d16 * d16 + d15 * d15);
    let v = cross * cross / if n == 0.0 { 1.0 } else { n };
    if cross < 0.0 { -v } else { v }
}

#[allow(clippy::too_many_arguments, clippy::neg_cmp_op_on_partial_ord)]
fn classify_points(
    mesh: &UseSet,
    a: UseId,
    m: UseId,
    p0: (f64, f64),
    pa: (f64, f64),
    pm: (f64, f64),
    pb: (f64, f64),
    p4: (f64, f64),
    tol: f64,
    topo: &dyn FaceTopology,
) -> i32 {
    if pa.0 < pm.0 && pm.0 < pb.0 {
        return -1;
    }
    if pm.0 < pa.0 && pb.0 < pm.0 {
        return 1;
    }
    let (s, _) = sine2((pm.0 - pa.0, pm.1 - pa.1), (pb.0 - pm.0, pb.1 - pm.1));
    if TURN < s {
        return -1;
    }
    if s < -TURN {
        return 1;
    }
    // A face vertex where the boundary barely turns: ask the body.
    let fa = mesh.get(a).flags;
    let n = mesh.get(a).next;
    let fm = mesh.get(n).flags;
    let mm = mesh.get(mesh.get(n).mate).flags;
    let mnm = mesh.get(mesh.get(mesh.get(n).next).mate).flags;
    let la = mesh.get(a).link;
    let lm = mesh.get(n).link;
    if fa & OUTSIDE == 0
        && fm & OUTSIDE == 0
        && mm & AT_VERTEX != 0
        && mm & OUTSIDE != 0
        && mnm & OUTSIDE != 0
        && la != Link::None
        && lm != Link::None
        && la != lm
    {
        match topo.vertex_convexity(la, lm) {
            Some(2) => return -1,
            Some(0) => return 1,
            _ => {}
        }
    }
    if s <= tol {
        if s <= -tol && -tol != s {
            let v = leg_turn(mesh, a, m, p0, pa, pm, pb, p4);
            return if tol <= v {
                if v.abs() < TURN { 1 } else { -1 }
            } else {
                1
            };
        }
        let lam = mesh.get(m).link;
        if la != Link::None && lam != Link::None && topo.same_edge(la, lam) {
            return 1;
        }
        // The turn from the point before `a` through `b` to the point after it.
        let (s2, _) = sine2((pb.0 - p0.0, pb.1 - p0.1), (p4.0 - pb.0, p4.1 - pb.1));
        if tol < s2 {
            return -1;
        }
        if s2 <= -tol && -tol != s2 {
            return 1;
        }
        if pm.1 < pa.1 && pm.1 < pb.1 {
            return 1;
        }
        if pa.1 < pm.1 && pb.1 < pm.1 {
            return -1;
        }
        if pm.0 < pa.0 && pm.0 < pb.0 {
            return 1;
        }
        if pm.0 <= pa.0 {
            return 0;
        }
        return if pm.0 <= pb.0 { 0 } else { -1 };
    }
    let v = leg_turn(mesh, a, m, p0, pa, pm, pb, p4);
    if -tol <= v && v != -tol {
        return -1;
    }
    if TURN <= v.abs() { 1 } else { -1 }
}

/// Whether the loop through `u` is a triangle.
fn is_triangle(mesh: &UseSet, u: UseId) -> bool {
    let n = mesh.get(u).next;
    let nn = mesh.get(n).next;
    mesh.get(nn).next == u
}

/// How far from the boundary a triangulation mode reaches: `None` for every loop, else
/// the loops within that many steps of the boundary (see
/// [`loops_near_boundary`]). Mode 0, no triangulation, reaches none.
pub fn fringe(mode: u32) -> Option<usize> {
    match mode {
        1 => None,
        2 => Some(1),
        3 => Some(2),
        4 => Some(3),
        5 => Some(4),
        _ => Some(0),
    }
}

/// Triangulates the inside loops of the mesh within `limit` steps of the boundary (every
/// loop when `None`), in the order the faceter collects them; loops further in are left
/// for the output to fan. Returns one use of every diagonal drawn, in the order drawn.
/// `conversion` is whether the refinement's conversion mode is the kernel's third, which
/// sends a loop with no minimum to a routine that is not ported. `holes` is what
/// [`join_holes`] returned for the face: the sweeps then stop at the first minimum they
/// cannot place.
pub fn triangulate(
    mesh: &mut UseSet,
    limit: Option<usize>,
    conversion: bool,
    holes: bool,
    topo: &dyn FaceTopology,
) -> Result<Vec<UseId>, TriangulateError> {
    let faces = match limit {
        None => mesh.loops(),
        Some(d) => loops_near_boundary(mesh, d),
    };
    let mut s = Sweep::new(mesh);
    let mut faces = faces;
    for frame in [Frame::Identity, Frame::HalfTurn] {
        let mut added = 0;
        for &f in &faces {
            if s.mesh.get(s.mesh.get(f).next).next == f {
                continue;
            }
            s.reset(frame);
            s.collect(f, topo);
            if s.starts == 1 && s.others == 0 {
                continue;
            }
            if s.starts == 0 && s.others == 0 {
                if conversion {
                    return Err(TriangulateError::NoMinimum(f));
                }
                continue;
            }
            added += s.regularize(topo, holes);
            if holes && 0 < s.failures {
                return Err(TriangulateError::HolesUnjoined);
            }
        }
        if 0 < added {
            faces = match limit {
                None => s.mesh.loops(),
                Some(d) => loops_near_boundary(s.mesh, d),
            };
        }
    }
    s.reset(Frame::Identity);
    for &f in &faces {
        if !is_triangle(s.mesh, f) {
            s.collect(f, topo);
        }
    }
    let events = s.events.clone();
    for &(u, t) in &events {
        if t == -1 {
            s.monotone(u);
        }
    }
    for &(u, _) in &events {
        if !is_triangle(s.mesh, u) {
            s.monotone(u);
        }
    }
    let made = std::mem::take(&mut s.made);
    clear_grid_flags_inside_triangles(s.mesh);
    Ok(made)
}

/// The faceter's pass over a face's boundary before its grid is laid: when the face has
/// more than one loop and one of them encloses no positive area (a hole), the minima of
/// all its loops are swept together and every hole is joined by a diagonal to the loop
/// around it. Returns the number of diagonals drawn and whether the face has holes, which
/// the later [`triangulate`] needs. `single_node` is the working face's single-node flag.
///
/// # Errors
/// The two routines a face with holes may be sent to that are not ported: the one for
/// the single-node flag, and the one for a sweep that cannot place every minimum.
pub fn join_holes(
    mesh: &mut UseSet,
    single_node: bool,
    topo: &dyn FaceTopology,
) -> Result<(usize, bool), TriangulateError> {
    let loops = mesh.loops();
    if loops.len() < 2 || !loops.iter().any(|&l| mesh.area(&[l]) <= RESABS * RESABS) {
        return Ok((0, false));
    }
    if single_node {
        return Err(TriangulateError::SingleNodeHoles);
    }
    let mut s = Sweep::new(mesh);
    s.reset(Frame::Identity);
    for &l in &loops {
        s.collect(l, topo);
    }
    let made = s.regularize(topo, true);
    if 0 < s.failures {
        return Err(TriangulateError::HolesUnjoined);
    }
    Ok((made, true))
}

/// The kernel's last step: every vertex with no outside use whose every use lies in a
/// triangle loses the grid-line flag on all its uses, so the flips may turn the grid
/// edges around it. The walk leaves [`MARK`] on every live use it reaches, as the
/// kernel's does.
fn clear_grid_flags_inside_triangles(mesh: &mut UseSet) {
    for id in 0..mesh.uses.len() {
        if mesh.get(id).flags & DELETED == 0 {
            mesh.set_flag(id, MARK, false);
        }
    }
    let mut rings = Vec::new();
    for id in 0..mesh.uses.len() {
        let f = mesh.get(id).flags;
        if f & DELETED != 0 || f & MARK != 0 {
            continue;
        }
        let mut bad = false;
        let mut ring = Vec::new();
        let mut u = id;
        loop {
            mesh.set_flag(u, MARK, true);
            ring.push(u);
            if mesh.get(u).flags & OUTSIDE != 0 {
                bad = true;
            } else {
                let n = mesh.get(u).next;
                if n == u || mesh.get(mesh.get(n).next).next != u {
                    bad = true;
                }
            }
            u = mesh.get(u).mate;
            if u == id {
                break;
            }
        }
        if !bad {
            rings.push(ring);
        }
    }
    for ring in rings {
        for u in ring {
            mesh.set_flag(u, BIT25, false);
        }
    }
}

/// How the output walks from one polygon to the next: the mesh manager's search
/// order. The walk starts a polygon at every inside use not yet reached, in creation
/// order, and the order says where it goes on from the polygon just taken.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SearchOrder {
    /// No strips: each polygon is taken on its own.
    Each,
    /// Strips: across the last corner's vertex, every other triangle across the corner
    /// after it instead (an indexed mesh with strips asked for).
    Strips,
    /// Across the vertex after the last corner.
    AcrossNext,
    /// Across the last corner's vertex.
    AcrossLast,
    /// To the neighbour across the polygon's sides not yet taken, the last one found
    /// (an indexed mesh by default).
    Neighbours,
}

/// The use the output starts a polygon at when the walk reaches `u`: a triangle is
/// started at a corner whose neighbour round the vertex is outside the face, so a
/// strip can run on from it, when it has one (the kernel's start search).
fn polygon_start(mesh: &UseSet, u: UseId, reached: &[bool]) -> UseId {
    let fs = |x: UseId| mesh.get(x).next;
    let vs = |x: UseId| mesh.get(x).mate;
    let open = |x: UseId| mesh.get(x).flags & OUTSIDE == 0 && !reached[x];
    if fs(fs(fs(u))) != u {
        return u;
    }
    let mut ahead = fs(u);
    let mut at = u;
    let mut fallback = None;
    loop {
        ahead = fs(ahead);
        if open(vs(ahead)) {
            if mesh.get(vs(fs(at))).flags & OUTSIDE == 0 {
                let across = vs(vs(ahead));
                return if open(across) { at } else { vs(fs(across)) };
            }
            fallback = Some(at);
        }
        at = fs(at);
        if at == u {
            return fallback.unwrap_or(u);
        }
    }
}

/// The corner each polygon of the mesh is handed on from, in the order the output
/// takes the polygons. Every polygon has at least three
/// corners; outside loops are not polygons.
#[must_use]
pub fn polygon_starts(mesh: &UseSet, order: SearchOrder) -> Vec<UseId> {
    let n_uses = mesh.uses.len();
    let mut reached = vec![false; n_uses];
    let mut starts = Vec::new();
    for u in 0..n_uses {
        // A use already reached still starts a search: it can lead to a neighbour the
        // walk has not reached.
        if mesh.get(u).flags & DELETED != 0 {
            continue;
        }
        let mut start = polygon_start(mesh, u, &reached);
        if reached[start] {
            continue;
        }
        // The previous polygon's corner count, and the strip's alternation.
        let mut previous = -1i32;
        let mut alternate = false;
        let mut stepped = -1i32;
        loop {
            if mesh.get(start).flags & OUTSIDE != 0 {
                break;
            }
            let ring = mesh.ring(start);
            for &r in &ring {
                reached[r] = true;
            }
            // Corners whose side has no model length (flagged [`ON_BOX`] when the
            // positions were brought up to date) are not handed on, and a polygon with
            // one ends its strip.
            let boxed = ring
                .iter()
                .filter(|&&r| mesh.get(r).flags & ON_BOX != 0)
                .count();
            let n = (ring.len() - boxed) as i32;
            if n != previous {
                stepped = -1;
            }
            if n > 2 {
                starts.push(start);
            }
            previous = n;
            if stepped == -1 && n == 3 {
                alternate = false;
            }
            stepped = -1;
            // The strip goes on from the last corner taken.
            let last = ring[ring.len() - 1];
            start = last;
            if boxed == 0 && n > 2 {
                let fs = |x: UseId| mesh.get(x).next;
                let vs = |x: UseId| mesh.get(x).mate;
                match order {
                    SearchOrder::Each => {}
                    SearchOrder::Strips => {
                        if !alternate || n > 3 {
                            start = vs(last);
                            stepped = n - 2;
                            if n < 4 && mesh.get(vs(start)).flags & OUTSIDE != 0 {
                                stepped = -1;
                            }
                        } else {
                            stepped = n - 1;
                            start = vs(fs(last));
                        }
                        alternate = !alternate;
                    }
                    SearchOrder::AcrossNext => start = vs(fs(last)),
                    SearchOrder::AcrossLast => start = vs(last),
                    SearchOrder::Neighbours => {
                        let mut p = last;
                        for _ in 0..n {
                            p = fs(p);
                            let m = vs(p);
                            if mesh.get(m).flags & OUTSIDE == 0 && !reached[m] {
                                p = m;
                            }
                        }
                        start = p;
                    }
                }
            }
            if reached[start] {
                break;
            }
        }
    }
    starts
}

/// Splits every polygon of more than three corners into a fan from the corner the
/// output starts it at, as the mesh output hands polygons on as triangles.
pub fn fan_polygons(mesh: &mut UseSet, order: SearchOrder) {
    for s in polygon_starts(mesh, order) {
        let mut apex = s;
        loop {
            let n = mesh.get(apex).next;
            let nn = mesh.get(n).next;
            if mesh.get(nn).next == apex {
                break;
            }
            let (a, _) = join(mesh, apex, nn);
            apex = a;
        }
    }
}
