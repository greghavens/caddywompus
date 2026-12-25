//! Triangulating a face's working mesh the way the kernel's faceter does: every loop is
//! swept in a lexical order (v, then u, each compared to within 2e-9 and then on a 1e-9
//! grid to within 1e-11), its local minima classified as starts of monotone pieces or
//! not, and each piece then cut into triangles from its lowest point upwards along its
//! two chains, a diagonal drawn wherever the chain turns convexly.
//!
//! A loop that is not one monotone piece needs the sweep's regularization (diagonals
//! that split it into monotone pieces), which is not ported: such a loop is reported as
//! [`TriangulateError::NeedsRegularization`] and nothing is changed.

use super::boundary::{RESABS, RESNOR};
use super::mesh::{AT_VERTEX, BIT25, DELETED, Link, MARK, OUTSIDE, UseId, UseSet};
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
    /// The loop (one of its uses) is not a single monotone piece.
    NeedsRegularization(UseId),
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
    /// The diagonals drawn, one use of each.
    made: Vec<UseId>,
}

impl Sweep<'_> {
    fn cmp(&self, a: UseId, b: UseId) -> i32 {
        order(self.frame.map(self.mesh, a), self.frame.map(self.mesh, b))
    }

    fn reset(&mut self, frame: Frame) {
        self.frame = frame;
        self.events.clear();
        self.starts = 0;
        self.others = 0;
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
/// sends a loop with no minimum to a routine that is not ported.
pub fn triangulate(
    mesh: &mut UseSet,
    limit: Option<usize>,
    conversion: bool,
    topo: &dyn FaceTopology,
) -> Result<Vec<UseId>, TriangulateError> {
    let faces = match limit {
        None => mesh.loops(),
        Some(d) => loops_near_boundary(mesh, d),
    };
    let mut s = Sweep {
        mesh,
        frame: Frame::Identity,
        events: Vec::new(),
        starts: 0,
        others: 0,
        made: Vec::new(),
    };
    for frame in [Frame::Identity, Frame::HalfTurn] {
        for &f in &faces {
            if s.mesh.get(s.mesh.get(f).next).next == f {
                continue;
            }
            s.reset(frame);
            s.collect(f, topo);
            let monotone = s.starts == 1 && s.others == 0;
            let empty = s.starts == 0 && s.others == 0;
            if !monotone && (!empty || conversion) {
                return Err(TriangulateError::NeedsRegularization(f));
            }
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

/// Fans every inside loop that is still not a triangle from its first use, the way the
/// output hands such a loop on as triangles. Loops are taken in creation order of their
/// first use.
pub fn fan_remaining(mesh: &mut UseSet) {
    let loops = mesh.loops();
    for l in loops {
        let ring = mesh.ring(l);
        let first = *ring.iter().min().unwrap_or(&l);
        let mut apex = first;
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
