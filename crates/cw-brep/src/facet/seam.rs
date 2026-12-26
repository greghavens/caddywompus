//! Closing a face's boundary where its surface is closed: the box loops the faceter adds
//! when a closed surface has no boundary of its own, and the seam sets that cut loops
//! crossing a seam.

use std::collections::BTreeSet;

use cw_geom::Surface;
use cw_math::Point2;

use super::boundary::{RESABS, RESNOR, WorkingFace};
use super::grid::UvBox;
use super::mesh::{AT_VERTEX, BIT23, DELETED, Link, ON_BOX, OUTSIDE, SINGULAR, UseId, UseSet};
use super::split::split_edge;

/// The kernel's equality test for parameters and lengths.
fn is_equal(a: f64, b: f64) -> bool {
    (a - b).abs() < RESABS
}

/// The box corners with the kernel's fallback for an empty box: `(u0, v0, u1, v1)`.
fn corners(b: &UvBox) -> (f64, f64, f64, f64) {
    let u0 = if b.empty || b.u1 < b.u0 { 1.0 } else { b.u0 };
    let u1 = if b.empty || b.u1 < b.u0 { 0.0 } else { b.u1 };
    let v0 = if b.empty || b.v1 < b.v0 { 1.0 } else { b.v0 };
    let v1 = if b.empty || b.v1 < b.v0 { 0.0 } else { b.v1 };
    (u0, v0, u1, v1)
}

/// Two new uses forming one ring, each its own mate; `bits` 1 marks them [`BIT23`], 2
/// marks them [`ON_BOX`].
pub fn ring_pair(mesh: &mut UseSet, bits: u32) -> (UseId, UseId) {
    let a = mesh.new_use();
    let b = mesh.new_use();
    mesh.get_mut(a).mate = a;
    mesh.get_mut(a).next = b;
    mesh.get_mut(b).mate = b;
    mesh.get_mut(b).next = a;
    if bits & 2 != 0 {
        mesh.set_flag(a, ON_BOX, true);
        mesh.set_flag(b, ON_BOX, true);
    }
    if bits & 1 != 0 {
        mesh.set_flag(a, BIT23, true);
        mesh.set_flag(b, BIT23, true);
    }
    (a, b)
}

/// The kernel's splice of two uses' rings.
pub fn splice(mesh: &mut UseSet, p: UseId, q: UseId) {
    let pm = mesh.get(p).mate;
    let qm = mesh.get(q).mate;
    let x = mesh.get(mesh.get(pm).next).mate;
    let y = mesh.get(mesh.get(qm).next).mate;
    mesh.get_mut(p).mate = qm;
    mesh.get_mut(q).mate = pm;
    let xn = mesh.get(x).next;
    let yn = mesh.get(y).next;
    mesh.get_mut(x).next = yn;
    mesh.get_mut(y).next = xn;
}

/// Draws an edge from `p` to `q` inside their loop: new uses copying `p` and `q`,
/// spliced into their vertex rings. Returns the use at `p` and the one at `q`.
pub fn join(mesh: &mut UseSet, p: UseId, q: UseId) -> (UseId, UseId) {
    let (a, b) = ring_pair(mesh, 0);
    mesh.copy_point(a, p);
    mesh.copy_point(b, q);
    splice(mesh, p, a);
    splice(mesh, q, b);
    (a, b)
}

fn lerp(a: Point2, b: Point2, f: f64) -> Point2 {
    Point2::new((b.x - a.x) * f + a.x, (b.y - a.y) * f + a.y)
}

/// The edge parameters at both ends of the boundary edge starting at `c`, when the use
/// lies on a coedge: `Some((at c, at the next))`.
fn edge_parameters(wf: &WorkingFace<'_>, c: UseId) -> Option<(bool, f64, f64)> {
    let m = &wf.mesh;
    let l1 = m.get(m.get(m.get(c).next).mate).next;
    let l2 = m.get(m.get(m.get(l1).mate).next).mate;
    let Link::Coedge(ci) = m.get(c).link else {
        return None;
    };
    if !m.get(l1).has(OUTSIDE) || m.get(c).has(ON_BOX) {
        return None;
    }
    let t0 = m.get(l1).uv.y;
    if !m.get(l2).has(AT_VERTEX) && !m.get(m.get(l2).mate).has(ON_BOX) {
        return Some((true, t0, m.get(l2).uv.y));
    }
    Some((true, t0, wf.coedge_end.get(ci).copied().unwrap_or(0.0)))
}

/// Splits the edge after `start` into `n` equal pieces.
pub fn subdivide(wf: &mut WorkingFace<'_>, start: UseId, n: i32) {
    if n < 2 {
        return;
    }
    let mut c = start;
    let mut left = n;
    for _ in 0..n - 1 {
        let f = 1.0 / f64::from(left);
        let nx = wf.mesh.get(c).next;
        let link = wf.mesh.get(c).link;
        let m = wf.mesh.get(nx).mate;
        let mn = wf.mesh.get(m).next;
        let plain = link == Link::None
            || (link == wf.mesh.get(nx).link && !wf.mesh.get(m).has(AT_VERTEX))
            || !wf.mesh.get(m).has(OUTSIDE)
            || !wf.mesh.get(mn).has(OUTSIDE);
        let (cu, nu, mu, mnu) = (
            wf.mesh.get(c).uv,
            wf.mesh.get(nx).uv,
            wf.mesh.get(m).uv,
            wf.mesh.get(mn).uv,
        );
        let p = if plain { None } else { edge_parameters(wf, c) };
        let c_on_box = wf.mesh.get(c).has(ON_BOX);
        let m_on_box = wf.mesh.get(m).has(ON_BOX);
        let mut cur = Some(c);
        let (a, b) = wf.mesh.add_edge(&mut cur);
        wf.mesh.get_mut(a).set_uv(lerp(cu, nu, f));
        if plain {
            wf.mesh.get_mut(b).set_uv(lerp(mnu, mu, f));
            if link != Link::None {
                wf.mesh.get_mut(a).link = link;
            }
        } else {
            match p {
                Some((_, t0, t1)) => wf
                    .mesh
                    .get_mut(b)
                    .set_uv(Point2::new(0.0, (t1 - t0) * f + t0)),
                None if !c_on_box || !m_on_box => wf.mesh.get_mut(b).set_uv(lerp(mnu, mu, f)),
                None => wf.mesh.get_mut(b).set_uv(Point2::new(0.0, mnu.y)),
            }
            wf.mesh.get_mut(a).link = link;
        }
        let cl = wf.mesh.get(c).link;
        wf.mesh.get_mut(a).link = cl;
        c = a;
        left -= 1;
    }
}

/// A closed surface with no boundary at all: the whole box as two rectangles, each side
/// cut into `nu` and `nv` pieces.
pub fn box_loop_both(wf: &mut WorkingFace<'_>) {
    let bx = wf.uv_box;
    box_loop_both_in(wf, &bx);
}

/// [`box_loop_both`] round the box `bx`.
fn box_loop_both_in(wf: &mut WorkingFace<'_>, bx: &UvBox) {
    let (u0, v0, u1, v1) = corners(bx);
    let (a, b) = ring_pair(&mut wf.mesh, 1);
    let (c, d) = ring_pair(&mut wf.mesh, 1);
    splice(&mut wf.mesh, a, b);
    splice(&mut wf.mesh, b, c);
    splice(&mut wf.mesh, d, a);
    wf.mesh.get_mut(a).set_uv(Point2::new(u1, v1));
    wf.mesh.get_mut(b).set_uv(Point2::new(u0, v0));
    wf.mesh.get_mut(c).set_uv(Point2::new(u1, v0));
    wf.mesh.get_mut(d).set_uv(Point2::new(u0, v1));
    subdivide(wf, a, 6);
    subdivide(wf, c, 6);
}

/// A surface closed along v with no boundary crossing it: two box sides along v joined
/// across u, `n` pieces each, with the singular ends `lo`, `hi` as poles.
pub fn box_loop_v(wf: &mut WorkingFace<'_>, lo: bool, hi: bool) {
    let n = 2;
    let (u0, v0, u1, v1) = corners(&wf.uv_box);
    let dv = v1 - v0;
    if lo && hi {
        let mut p12 = None;
        let mut p9 = None;
        for u in wf.mesh.uses.iter() {
            let f = u.flags;
            if f & super::mesh::DELETED != 0 || f & OUTSIDE == 0 || f & AT_VERTEX == 0 {
                continue;
            }
            let m = u.mate;
            let mu = wf.mesh.get(m);
            if mu.next == m && is_equal(mu.uv.x, u0) {
                if p12.is_none() {
                    p12 = Some(m);
                }
            } else if mu.next == m && is_equal(mu.uv.x, u1) && p9.is_none() {
                p9 = Some(m);
            }
        }
        if let (Some(p12), Some(p9)) = (p12, p9) {
            let (a, b) = ring_pair(&mut wf.mesh, 1);
            splice(&mut wf.mesh, p9, a);
            splice(&mut wf.mesh, p12, b);
            wf.mesh.get_mut(p12).set_uv(Point2::new(u0, v1));
            wf.mesh.set_flag(p12, SINGULAR | ON_BOX, true);
            wf.mesh.get_mut(p9).set_uv(Point2::new(u1, v0));
            wf.mesh.set_flag(p9, SINGULAR | ON_BOX, true);
            wf.mesh.get_mut(a).set_uv(Point2::new(u1, v1));
            wf.mesh.set_flag(a, SINGULAR, true);
            wf.mesh.get_mut(a).link = Link::None;
            wf.mesh.get_mut(b).set_uv(Point2::new(u0, v0));
            wf.mesh.set_flag(b, SINGULAR, true);
            wf.mesh.get_mut(b).link = Link::None;
            let mut c9 = Some(p9);
            let mut c12 = Some(p12);
            for i in 1..n {
                let v = (f64::from(i) / f64::from(n)) * dv.abs() + v0;
                let (r, e) = wf.mesh.add_edge(&mut c9);
                wf.mesh.get_mut(r).set_uv(Point2::new(u1, v));
                wf.mesh.get_mut(e).set_uv(Point2::new(u1, v));
                c9 = Some(r);
                let (r2, e2) = wf.mesh.add_edge(&mut c12);
                wf.mesh.get_mut(r2).set_uv(Point2::new(u0, v));
                wf.mesh.get_mut(e2).set_uv(Point2::new(u0, v));
            }
            return;
        }
    }
    let mut c1: Option<UseId> = None;
    let mut c2: Option<UseId> = None;
    let mut r2_last = 0;
    for i in 0..n {
        let t = f64::from(i) / f64::from(n);
        let (r, e) = wf.mesh.add_edge(&mut c1);
        let uv = Point2::new(t * 0.0 + u1, dv * t + v0);
        wf.mesh.get_mut(e).set_uv(uv);
        wf.mesh.get_mut(r).set_uv(uv);
        c1 = Some(r);
        if hi {
            wf.mesh.set_flag(e, ON_BOX, true);
            wf.mesh.set_flag(r, ON_BOX, true);
        }
        let (r2, e2) = wf.mesh.add_edge(&mut c2);
        let uv2 = Point2::new(t * 0.0 + u0, (v0 - v1) * t + v1);
        wf.mesh.get_mut(e2).set_uv(uv2);
        wf.mesh.get_mut(r2).set_uv(uv2);
        c2 = Some(r2);
        r2_last = r2;
        if lo {
            wf.mesh.set_flag(e2, ON_BOX, true);
            wf.mesh.set_flag(r2, ON_BOX, true);
        }
    }
    let Some(c1v) = c1 else {
        return;
    };
    let mut p = wf.mesh.get(c1v).next;
    let mut q = wf.mesh.get(r2_last).next;
    for i in 0..n {
        let (a, b) = if i == 0 {
            ring_pair(&mut wf.mesh, 1)
        } else {
            ring_pair(&mut wf.mesh, 0)
        };
        let pv = wf.mesh.get(p).uv.y;
        let qv = wf.mesh.get(q).uv.y;
        wf.mesh.get_mut(a).set_uv(Point2::new(u1, qv));
        wf.mesh.get_mut(b).set_uv(Point2::new(u0, pv));
        splice(&mut wf.mesh, q, b);
        splice(&mut wf.mesh, p, a);
        p = wf.mesh.get(p).next;
        let bm = wf.mesh.get(b).mate;
        q = wf.mesh.get(wf.mesh.get(bm).next).mate;
    }
}

/// A sphere or torus whose loops enclose nothing: the box as one rectangle with its u
/// sides cut into `nu` pieces and its v side into `nv`, using the poles already there.
pub fn box_loop_v_split(
    wf: &mut WorkingFace<'_>,
    bx: &UvBox,
    nu: i32,
    nv: i32,
    lo: bool,
    hi: bool,
) {
    let (u0, v0, u1, v1) = corners(bx);
    let mut r: Option<UseId> = None;
    let mut rm: Option<UseId> = None;
    let mut l: Option<UseId> = None;
    if lo || hi {
        let mut ok = true;
        let mut p9: Option<UseId> = None;
        let mut p11: Option<UseId> = None;
        for u in &wf.mesh.uses {
            let f = u.flags;
            if f & super::mesh::DELETED != 0 || f & OUTSIDE == 0 || f & AT_VERTEX == 0 {
                continue;
            }
            let m = u.mate;
            let mu = wf.mesh.get(m);
            let ring1 = mu.next == m;
            if lo && ring1 && is_equal(mu.uv.x, u0) {
                if p11.is_none() {
                    p11 = Some(m);
                } else {
                    ok = false;
                }
            } else if hi && ring1 && is_equal(mu.uv.x, u1) {
                if p9.is_some() {
                    ok = false;
                } else {
                    p9 = Some(m);
                }
            }
        }
        if ok {
            if let (true, Some(p)) = (hi, p9) {
                let pm = wf.mesh.get(p).mate;
                wf.mesh.set_flag(p, ON_BOX | SINGULAR, true);
                wf.mesh.set_flag(pm, ON_BOX | SINGULAR, true);
                r = Some(p);
                rm = Some(pm);
            }
            if let (true, Some(p)) = (lo, p11) {
                let pm = wf.mesh.get(p).mate;
                wf.mesh.set_flag(p, ON_BOX | SINGULAR, true);
                wf.mesh.set_flag(pm, ON_BOX | SINGULAR, true);
                l = Some(p);
            }
        }
        if r.is_none() {
            let mut cur = None;
            let (a, b) = wf.mesh.add_edge(&mut cur);
            if hi {
                wf.mesh.set_flag(a, ON_BOX, true);
                wf.mesh.set_flag(b, ON_BOX, true);
            }
            r = Some(a);
            rm = Some(b);
        }
    } else {
        let mut cur = None;
        let (a, b) = wf.mesh.add_edge(&mut cur);
        r = Some(a);
        rm = Some(b);
    }
    let _ = rm;
    let l = match l {
        Some(l) => l,
        None => {
            let mut cur = None;
            let (a, b) = wf.mesh.add_edge(&mut cur);
            if lo {
                wf.mesh.set_flag(a, ON_BOX, true);
                wf.mesh.set_flag(b, ON_BOX, true);
            }
            a
        }
    };
    let r = r.unwrap_or(l);
    let (p, q) = ring_pair(&mut wf.mesh, 1);
    wf.mesh.get_mut(r).set_uv(Point2::new(u1, v0));
    wf.mesh.get_mut(p).set_uv(Point2::new(u1, v1));
    wf.mesh.get_mut(l).set_uv(Point2::new(u0, v1));
    wf.mesh.get_mut(q).set_uv(Point2::new(u0, v0));
    splice(&mut wf.mesh, r, p);
    splice(&mut wf.mesh, l, q);
    if nu > 1 {
        subdivide(wf, r, nu);
        subdivide(wf, l, nu);
    }
    if nv > 1 {
        subdivide(wf, p, nv);
    }
}

/// The kernel's seam set: where a closed direction's seam runs and what lies across it.
#[derive(Clone, Debug)]
pub struct SeamSet {
    /// The seam direction's range start.
    pub lo: f64,
    /// The seam direction's range end.
    pub hi: f64,
    /// Half the range.
    pub half: f64,
    /// The range's length.
    pub length: f64,
    /// The tolerance.
    pub tol: f64,
    /// The range's middle.
    pub mid: f64,
    /// Whether the seam runs along v (otherwise along u).
    pub along_v: bool,
    /// The across range start.
    pub across_lo: f64,
    /// The across range end.
    pub across_hi: f64,
    /// Whether the low across end is singular.
    pub singular_lo: bool,
    /// Whether the high across end is singular.
    pub singular_hi: bool,
    /// Whether the across direction wraps too (both directions closed).
    pub wraps_across: bool,
    /// The uses passed along the seam lines, in creation order.
    pub used: BTreeSet<UseId>,
}

impl SeamSet {
    /// The seam set of `wf`'s box along v (`along_v`) or u, with the singular ends
    /// `a`, `b` of the other direction.
    pub fn new(wf: &WorkingFace<'_>, along_v: bool, a: bool, b: bool) -> Self {
        let bx = &wf.uv_box;
        let empty = bx.empty;
        let (lo, hi, across_lo, across_hi, s_lo, s_hi);
        if !along_v {
            lo = if empty || bx.u1 < bx.u0 { 1.0 } else { bx.u0 };
            hi = if empty || bx.u1 < bx.u0 { 0.0 } else { bx.u1 };
            across_lo = if !empty && bx.v0 <= bx.v1 { bx.v0 } else { 1.0 };
            across_hi = if empty || bx.v1 < bx.v0 { 0.0 } else { bx.v1 };
            s_lo = a;
            s_hi = b;
        } else {
            lo = if empty || bx.v1 < bx.v0 { 1.0 } else { bx.v0 };
            hi = if empty || bx.v1 < bx.v0 { 0.0 } else { bx.v1 };
            across_lo = -(if !empty && bx.u0 <= bx.u1 { bx.u1 } else { 0.0 });
            across_hi = -(if empty || bx.u1 < bx.u0 { 1.0 } else { bx.u0 });
            s_lo = b;
            s_hi = a;
        }
        Self {
            lo,
            hi,
            half: (hi - lo) * 0.5,
            length: hi - lo,
            tol: RESABS,
            mid: (hi + lo) * 0.5,
            along_v,
            across_lo,
            across_hi,
            singular_lo: s_lo,
            singular_hi: s_hi,
            wraps_across: false,
            used: BTreeSet::new(),
        }
    }
}

/// Splits the edge after `p` at fraction `f`: the new use sits between `p` and its next,
/// its mate between the mate side's ends (edge parameters interpolated on a boundary
/// edge). Returns `(new, mate)`.
pub fn split_at(wf: &mut WorkingFace<'_>, p: UseId, f: f64) -> (UseId, UseId) {
    let nx = wf.mesh.get(p).next;
    let link = wf.mesh.get(p).link;
    let m = wf.mesh.get(nx).mate;
    let mn = wf.mesh.get(m).next;
    let plain = link == Link::None
        || (link == wf.mesh.get(nx).link && !wf.mesh.get(m).has(AT_VERTEX))
        || !wf.mesh.get(m).has(OUTSIDE)
        || !wf.mesh.get(mn).has(OUTSIDE);
    let params = if plain { None } else { edge_parameters(wf, p) };
    let p_on_box = wf.mesh.get(p).has(ON_BOX);
    let m_on_box = wf.mesh.get(m).has(ON_BOX);
    let (pu, nu, mu, mnu) = (
        wf.mesh.get(p).uv,
        wf.mesh.get(nx).uv,
        wf.mesh.get(m).uv,
        wf.mesh.get(mn).uv,
    );
    let mut cur = Some(p);
    let (a, b) = wf.mesh.add_edge(&mut cur);
    wf.mesh.get_mut(a).set_uv(lerp(pu, nu, f));
    if plain {
        wf.mesh.get_mut(b).set_uv(lerp(mnu, mu, f));
        if link == Link::None {
            return (a, b);
        }
    } else {
        match params {
            Some((_, t0, t1)) => wf
                .mesh
                .get_mut(b)
                .set_uv(Point2::new(0.0, (t1 - t0) * f + t0)),
            None if !p_on_box || !m_on_box => wf.mesh.get_mut(b).set_uv(lerp(mnu, mu, f)),
            None => wf.mesh.get_mut(b).set_uv(Point2::new(0.0, mnu.y)),
        }
    }
    wf.mesh.get_mut(a).link = link;
    (a, b)
}

/// Where the segment `prev`→`q` crosses the seam: `(code, fraction, point)`, code 0 when
/// it does not, ±1 by how far it jumps.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub fn crossing(s: &SeamSet, prev: Point2, q: Point2) -> (i32, f64, Point2) {
    let c = |p: Point2| if s.along_v { p.y } else { p.x };
    let a = |p: Point2| if s.along_v { -p.x } else { p.y };
    let (c0, c1, a0, a1) = (c(prev), c(q), a(prev), a(q));
    let d = c1 - c0;
    let span = s.across_hi - s.across_lo;
    let da = a1 - a0;
    let off = |x: f64| s.tol <= (x - s.lo).abs() && s.tol <= (x - s.hi).abs();
    if !(s.half - RESABS < d.abs()) || !off(c0) || !off(c1) {
        return (0, 0.0, Point2::new(0.0, 0.0));
    }
    let code = if d.abs() < RESABS + s.half { -1 } else { 1 };
    let (x, c0w) = if d >= 0.0 {
        (s.hi, (c0 - s.lo) + s.hi)
    } else {
        (s.lo, s.lo - (s.hi - c0))
    };
    let t = (x - c0w) / (c1 - c0w);
    let across = if s.wraps_across && span * 0.5 - RESABS < da.abs() {
        if da >= 0.0 {
            let mut v = ((a1 - span) - a0) * t + a0;
            if is_equal(v, s.across_lo) {
                v = s.across_lo;
            }
            if v < s.across_lo - RESABS {
                v += span;
            }
            v
        } else {
            let mut v = ((a1 + span) - a0) * t + a0;
            if is_equal(v, s.across_hi) {
                v = s.across_hi;
            }
            if RESABS + s.across_hi < v {
                v -= span;
            }
            v
        }
    } else {
        da * t + a0
    };
    let pt = if s.along_v {
        Point2::new(-across, x)
    } else {
        Point2::new(x, across)
    };
    (code, t, pt)
}

/// Whether the boundary turns clockwise at the use after `p`.
pub fn turns_clockwise(mesh: &UseSet, p: UseId) -> bool {
    let n = mesh.get(p).next;
    let nn = mesh.get(n).next;
    let (a, b, c) = (mesh.get(p).uv, mesh.get(n).uv, mesh.get(nn).uv);
    (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x) < 0.0
}

/// A loop's touch of the seam: the use, how it meets the seam (which sides it comes from
/// and leaves to), and where along the seam.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossing {
    /// The use on the seam.
    pub at: UseId,
    /// 0: from below to above, 1: above to below, 2: below and back, 3: above and back,
    /// 5: otherwise.
    pub kind: i32,
    /// The position along the seam (v for a seam along u, −u for one along v).
    pub across: f64,
}

/// Snaps a use's seam coordinate to the seam's low end (−1), middle (0) or high end (1).
pub fn snap_to_seam(wf: &mut WorkingFace<'_>, s: &SeamSet, u: UseId, side: i32) {
    if wf.mesh.get(u).has(OUTSIDE) {
        return;
    }
    let val = match side {
        -1 => s.lo,
        0 => (s.hi + s.lo) * 0.5,
        1 => s.hi,
        _ => f64::MAX,
    };
    let uv = wf.mesh.get(u).uv;
    let nuv = if s.along_v {
        Point2::new(uv.x, val)
    } else {
        Point2::new(val, uv.y)
    };
    wf.mesh.get_mut(u).set_uv(nuv);
}

/// Records a crossing at `u` arriving from side `from` and leaving to side `to`.
pub fn record_crossing(
    wf: &WorkingFace<'_>,
    s: &SeamSet,
    out: &mut Vec<Crossing>,
    u: UseId,
    from: i32,
    to: i32,
) {
    let uv = wf.mesh.get(u).uv;
    let across = if s.along_v { -uv.x } else { uv.y };
    let kind = match (from, to) {
        (-1, 1) => 0,
        (-1, -1) => 2,
        (1, 1) => 3,
        (1, -1) => 1,
        _ => 5,
    };
    out.push(Crossing {
        at: u,
        kind,
        across,
    });
}

/// Which seam line a point lies on: −1 the low one, 1 the high one, 0 neither.
pub fn on_seam_line(s: &SeamSet, uv: Point2) -> i32 {
    let c = if s.along_v { uv.y } else { uv.x };
    if (c - s.lo).abs() < s.tol {
        -1
    } else {
        i32::from((c - s.hi).abs() < s.tol)
    }
}

/// The kernel's ordering of crossings along the seam (positions within the tolerance
/// count as equal, except that a downward crossing goes before an upward one there).
fn crossing_before(x: &Crossing, y: &Crossing) -> bool {
    let d = x.across - y.across;
    d < -RESABS || (d <= RESABS && y.kind == 1 && x.kind == 0)
}

/// Sorts crossings along the seam the way the kernel's stable sort does.
pub fn sort_crossings(x: &mut [Crossing]) {
    super::stdsort::stable_sort_by(x, crossing_before);
}

/// Whether two neighbouring crossings meet at one place going opposite ways.
pub fn has_opposed_pair(x: &[Crossing]) -> bool {
    x.windows(2).any(|w| {
        (w[0].across - w[1].across).abs() <= RESABS
            && ((w[1].kind == 1 && w[0].kind == 0) || (w[1].kind == 0 && w[0].kind == 1))
    })
}

/// The seam coordinate of `uv` (along the seam's direction).
fn seam_coord(s: &SeamSet, uv: Point2) -> f64 {
    if s.along_v { uv.y } else { uv.x }
}

/// The across coordinate of `uv`.
fn across_coord(s: &SeamSet, uv: Point2) -> f64 {
    if s.along_v { -uv.x } else { uv.y }
}

/// Places `a` on the seam's low line and `b` on its high line, both where `r` crosses.
fn place_on_lines(wf: &mut WorkingFace<'_>, s: &SeamSet, r: UseId, a: UseId, b: UseId) {
    let w = across_coord(s, wf.mesh.get(r).uv);
    let at = |c: f64| {
        if s.along_v {
            Point2::new(-w, c)
        } else {
            Point2::new(c, w)
        }
    };
    if !wf.mesh.get(a).has(OUTSIDE) {
        wf.mesh.get_mut(a).set_uv(at(s.lo));
    }
    if !wf.mesh.get(b).has(OUTSIDE) {
        wf.mesh.get_mut(b).set_uv(at(s.hi));
    }
}

/// Moves a use that lies on a seam line to the line its next use is nearer.
fn settle_on_seam(wf: &mut WorkingFace<'_>, s: &SeamSet, u: UseId) {
    let k = on_seam_line(s, wf.mesh.get(u).uv);
    let nx = wf.mesh.get(u).next;
    let side = if s.mid <= seam_coord(s, wf.mesh.get(nx).uv) {
        1
    } else {
        -1
    };
    if k != 0 && k != side {
        snap_to_seam(wf, s, u, side);
    }
}

/// A box-side piece of seam from the use `from` along the seam line to the across end
/// `end` (`low`: the low end), three pieces, its far end a vertex.
fn seam_to_end(
    wf: &mut WorkingFace<'_>,
    s: &SeamSet,
    at: UseId,
    low_line_first: bool,
    end: f64,
) -> (UseId, UseId) {
    let (c, d) = ring_pair(&mut wf.mesh, 1);
    let mut cur = None;
    let (a8, a0) = wf.mesh.add_edge(&mut cur);
    wf.mesh.set_flag(a8, ON_BOX, true);
    wf.mesh.set_flag(a0, ON_BOX, true);
    let link = wf.mesh.get(at).link;
    splice(&mut wf.mesh, at, c);
    splice(&mut wf.mesh, d, a8);
    wf.mesh.get_mut(c).link = link;
    if low_line_first {
        place_on_lines(wf, s, at, at, c);
    } else {
        place_on_lines(wf, s, at, c, at);
    }
    let pt = |c0: f64| {
        if s.along_v {
            Point2::new(-end, c0)
        } else {
            Point2::new(c0, end)
        }
    };
    let (first, second) = if low_line_first {
        (s.lo, s.hi)
    } else {
        (s.hi, s.lo)
    };
    if !wf.mesh.get(d).has(OUTSIDE) {
        wf.mesh.get_mut(d).set_uv(pt(first));
    }
    if !wf.mesh.get(a8).has(OUTSIDE) {
        wf.mesh.get_mut(a8).set_uv(pt(second));
    }
    subdivide(wf, a8, 3);
    wf.mesh.set_flag(a0, AT_VERTEX, true);
    (c, d)
}

/// Joins the loop pieces at the recorded crossings with seam edges.
pub fn build_seams(
    wf: &mut WorkingFace<'_>,
    x: &mut [Crossing],
    s: &SeamSet,
    mut other: Option<(&mut [Crossing], &SeamSet)>,
) -> bool {
    let n = x.len() as i32;
    let mut joined = false;
    if n == 0 {
        return joined;
    }
    let last = (n - 1) as usize;
    if let Some((ox, os)) = other.as_mut()
        && x[0].kind == 0
        && x[last].kind == 1
    {
        let (c8, c0) = ring_pair(&mut wf.mesh, 1);
        let first = x[0].at;
        let end = x[last].at;
        splice(&mut wf.mesh, first, c8);
        splice(&mut wf.mesh, end, c0);
        place_on_lines(wf, s, first, c8, first);
        place_on_lines(wf, s, end, end, c0);
        let pa = ox.iter().position(|c| c.at == first);
        let pb = ox.iter().position(|c| c.at == end);
        x[0].kind = 4;
        x[last].kind = 4;
        for u in [first, end, c8, c0] {
            settle_on_seam(wf, os, u);
        }
        joined = true;
        if let Some(k) = pa {
            ox[k].at = c8;
        }
        if let Some(k) = pb {
            ox[k].at = c0;
        }
    }
    let mut i: i32 = 0;
    while i < n {
        let k = x[i as usize].kind;
        let next = if i + 1 < n {
            Some((i + 1) as usize)
        } else {
            None
        };
        let kn = next.map_or(5, |j| x[j].kind);
        let mut step = 2;
        if n == 1 && (k == 2 || k == 3) {
            // A lone touch from one side: nothing to join.
        } else if let (Some(j), 1) = (next, k) {
            if kn == 0 || kn == 2 || kn == 3 {
                let (c8, c0) = ring_pair(&mut wf.mesh, 1);
                let here = x[i as usize].at;
                let there = x[j].at;
                splice(&mut wf.mesh, here, c8);
                splice(&mut wf.mesh, there, c0);
                place_on_lines(wf, s, here, here, c8);
                place_on_lines(wf, s, there, c0, there);
                let lh = wf.mesh.get(here).link;
                let lt = wf.mesh.get(there).link;
                wf.mesh.get_mut(c8).link = lh;
                wf.mesh.get_mut(c0).link = lt;
                if x[j].kind == 3 {
                    x[j].at = c0;
                    step = 1;
                    x[j].kind = 1;
                } else if x[j].kind == 2 {
                    step = 1;
                    x[j].kind = 1;
                }
                if let Some((_, os)) = other.as_ref() {
                    let d = (seam_coord(os, wf.mesh.get(here).uv)
                        - seam_coord(os, wf.mesh.get(c0).uv))
                    .abs()
                        / os.length;
                    if 0.9 <= d {
                        subdivide(wf, c8, 3);
                    } else if 0.45 <= d {
                        subdivide(wf, c8, 2);
                    }
                }
            }
        } else if (k == 3 && kn == 2) || (k == 2 && kn == 3) {
            step = 1;
        } else if !(i == 0 && k == 0 && s.singular_lo) {
            if !(i == n - 1 && k == 1) {
                step = if k == 4 || k == 2 || k == 3 { 1 } else { 2 };
            } else if s.singular_hi {
                let here = x[i as usize].at;
                let (_c, d) = seam_to_end(wf, s, here, true, s.across_hi);
                if x[i as usize].kind == 3 {
                    x[i as usize].kind = 1;
                    x[i as usize].at = d;
                    step = 0;
                } else {
                    step = if x[i as usize].kind == 2 {
                        x[i as usize].kind = 1;
                        0
                    } else {
                        1
                    };
                }
            }
        } else {
            let first = x[0].at;
            let (_c, d) = seam_to_end(wf, s, first, false, s.across_lo);
            if x[0].kind == 3 {
                x[0].at = d;
                x[0].kind = 1;
                step = 0;
            } else {
                step = if x[0].kind == 2 {
                    x[0].kind = 1;
                    0
                } else {
                    1
                };
            }
        }
        i += step;
    }
    joined
}

/// Which seam line a seam coordinate is on (−1 low, 1 high, 0 neither).
fn line_of(s: &SeamSet, c: f64) -> i32 {
    if (c - s.lo).abs() < s.tol {
        -1
    } else {
        i32::from((c - s.hi).abs() < s.tol)
    }
}

/// Whether a seam coordinate is off both seam lines.
fn off_lines(s: &SeamSet, c: f64) -> bool {
    s.tol <= (c - s.lo).abs() && s.tol <= (c - s.hi).abs()
}

/// The side of the seam's middle a seam coordinate lies on.
fn side_of(s: &SeamSet, c: f64) -> i32 {
    if s.mid <= c { 1 } else { -1 }
}

/// A difference along the across direction, brought into the half-period of `s2`.
fn wrapped(s2: Option<&SeamSet>, mut d: f64) -> f64 {
    if let Some(t) = s2 {
        if t.half < d {
            d -= t.length;
        } else if d < -t.half {
            d += t.length;
        }
    }
    d
}

/// The sign of `d` with the absolute tolerance, keeping `keep` when `d` is within it.
fn sign_or(d: f64, keep: i32) -> i32 {
    let mut s = keep;
    if RESABS < d {
        s = 1;
    }
    if d < -RESABS {
        s = -1;
    }
    s
}

/// The coedge a use is tied to, if any.
fn coedge_of(wf: &WorkingFace<'_>, u: UseId) -> Option<usize> {
    match wf.mesh.get(u).link {
        Link::Coedge(i) => Some(i),
        _ => None,
    }
}

/// Whether a use is tied to a seam coedge.
fn on_seam_coedge(wf: &WorkingFace<'_>, u: UseId) -> bool {
    coedge_of(wf, u).is_some_and(|i| wf.coedge_seam.get(i).copied().unwrap_or(false))
}

/// A three-use window walking a ring, with the parameters it read for each use.
#[derive(Clone, Copy)]
struct Window {
    p: [UseId; 3],
    uv: [Point2; 3],
}

impl Window {
    fn new(wf: &WorkingFace<'_>, p: [UseId; 3]) -> Self {
        let uv = p.map(|u| wf.mesh.get(u).uv);
        Self { p, uv }
    }

    /// Moves the window one use on, reading only the new last use.
    fn shift(&mut self, wf: &WorkingFace<'_>) {
        self.p[0] = self.p[1];
        self.uv[0] = self.uv[1];
        self.p[1] = self.p[2];
        self.uv[1] = self.uv[2];
        self.p[2] = wf.mesh.get(self.p[2]).next;
        self.uv[2] = wf.mesh.get(self.p[2]).uv;
    }
}

/// Moves a use just inside the seam line on `side` (−1 low, 1 high); a use on a seam
/// coedge goes onto the line itself.
fn snap_inside(wf: &mut WorkingFace<'_>, s: &SeamSet, u: UseId, side: i32) {
    if side != -1 && side != 1 {
        return;
    }
    if on_seam_coedge(wf, u) {
        snap_to_seam(wf, s, u, side);
        return;
    }
    if wf.mesh.get(u).has(OUTSIDE) {
        return;
    }
    let c = if side == -1 {
        s.lo + RESABS * 4.0
    } else {
        s.hi - RESABS * 4.0
    };
    let uv = wf.mesh.get(u).uv;
    let nuv = if s.along_v {
        Point2::new(uv.x, c)
    } else {
        Point2::new(c, uv.y)
    };
    wf.mesh.get_mut(u).set_uv(nuv);
}

/// Whether a run of uses along a seam line from the window's middle turns back on
/// itself before it leaves the line, between two different coedges at least one of
/// which is not a seam.
fn run_turns_back(wf: &WorkingFace<'_>, s: &SeamSet, s2: Option<&SeamSet>, win: &Window) -> bool {
    let mut w = Window::new(wf, win.p);
    let start = w.p[0];
    if line_of(s, seam_coord(s, w.uv[1])) == 0 || line_of(s, seam_coord(s, w.uv[2])) == 0 {
        return false;
    }
    let along = |wf: &WorkingFace<'_>, w: &Window| {
        let a1 = across_coord(s, wf.mesh.get(w.p[1]).uv);
        let a2 = across_coord(s, wf.mesh.get(w.p[2]).uv);
        wrapped(s2, a2 - a1)
    };
    let first = sign_or(along(wf, &w), 0);
    if first == 0 {
        return false;
    }
    let c1 = coedge_of(wf, w.p[1]);
    loop {
        w.shift(wf);
        if off_lines(s, seam_coord(s, w.uv[2])) {
            return false;
        }
        let now = sign_or(along(wf, &w), 0);
        if now * first < 0 {
            break;
        }
        if w.p[2] == start {
            return false;
        }
    }
    let c2 = coedge_of(wf, w.p[1]);
    let (Some(a), Some(b)) = (c1, c2) else {
        return true;
    };
    if a != b {
        let seam_a = wf.coedge_seam.get(a).copied().unwrap_or(false);
        let seam_b = wf.coedge_seam.get(b).copied().unwrap_or(false);
        if !seam_a || !seam_b {
            return true;
        }
    }
    false
}

/// Pulls a run along a seam line that turns back on itself just inside the line, so it
/// no longer counts as lying on the seam.
fn pull_run_inside(wf: &mut WorkingFace<'_>, s: &SeamSet, s2: Option<&SeamSet>, win: &Window) {
    let mut w = Window::new(wf, win.p);
    let c0 = seam_coord(s, w.uv[0]);
    if (c0 - s.lo).abs() < s.tol || (c0 - s.hi).abs() < s.tol {
        return;
    }
    if off_lines(s, seam_coord(s, w.uv[1])) || off_lines(s, seam_coord(s, w.uv[2])) {
        return;
    }
    let along = |wf: &WorkingFace<'_>, w: &Window| {
        let a1 = across_coord(s, wf.mesh.get(w.p[1]).uv);
        let a2 = across_coord(s, wf.mesh.get(w.p[2]).uv);
        wrapped(s2, a2 - a1)
    };
    let first = sign_or(along(wf, &w), 0);
    let side0 = side_of(s, c0);
    let mut q = wf.mesh.get(w.p[2]).next;
    loop {
        if off_lines(s, seam_coord(s, wf.mesh.get(q).uv)) {
            break;
        }
        q = wf.mesh.get(q).next;
        if q == w.p[0] {
            return;
        }
    }
    let side_end = side_of(s, seam_coord(s, wf.mesh.get(q).uv));
    let seam_start = on_seam_coedge(wf, w.p[1]);
    let first_side = if seam_start { first } else { side0 };
    snap_inside(wf, s, w.p[1], first_side);
    let mut turned = false;
    let mut move_back = false;
    let mut now = first;
    loop {
        w.shift(wf);
        if off_lines(s, seam_coord(s, w.uv[2])) {
            return;
        }
        now = sign_or(along(wf, &w), now);
        let reversed = now * first < 0;
        if reversed {
            move_back = !(turned || side0 == side_end || seam_start);
            turned = true;
        }
        if on_seam_coedge(wf, w.p[1]) {
            snap_inside(wf, s, w.p[1], now);
        } else if reversed {
            if move_back {
                snap_to_seam(wf, s, w.p[1], now);
            } else {
                snap_inside(wf, s, w.p[1], side_end);
            }
        } else {
            snap_inside(wf, s, w.p[1], side0);
            if turned {
                snap_inside(wf, s, w.p[1], side_end);
            }
        }
        if w.p[2] == q {
            return;
        }
    }
}

/// Whether `u`'s across position lies on an edge between two uses already passed along
/// the seam (other than the edges into and out of `u`).
fn already_covered(wf: &WorkingFace<'_>, s: &SeamSet, s2: Option<&SeamSet>, u: UseId) -> bool {
    let x0 = across_coord(s, wf.mesh.get(u).uv);
    for &w in &s.used {
        let n = wf.mesh.get(w).next;
        if w == u || n == u {
            continue;
        }
        let a0 = across_coord(s, wf.mesh.get(w).uv);
        let mut a1 = across_coord(s, wf.mesh.get(n).uv);
        let mut x = x0;
        if let Some(t) = s2 {
            let d = a1 - a0;
            if t.half < d {
                a1 -= t.length;
            } else if d < -t.half {
                a1 += t.length;
            }
            let d = x - a0;
            if t.half < d {
                x -= t.length;
            } else if d < -t.half {
                x += t.length;
            }
        }
        let (lo, hi) = if a0 <= a1 { (a0, a1) } else { (a1, a0) };
        if lo <= x && x <= hi {
            return true;
        }
    }
    false
}

/// Classifies how the loop meets the seam at the window's middle use and records the
/// crossing: a use touching the seam line between two uses off it, or a run of uses
/// along the line.
#[allow(clippy::too_many_arguments)]
fn classify_touch(
    wf: &mut WorkingFace<'_>,
    s: &mut SeamSet,
    s2: Option<&SeamSet>,
    out: &mut Vec<Crossing>,
    win: &mut Window,
    count: &mut i32,
    covered_check: bool,
) {
    if line_of(s, seam_coord(s, win.uv[1])) == 0 {
        return;
    }
    let k0 = line_of(s, seam_coord(s, win.uv[0]));
    let k2 = line_of(s, seam_coord(s, win.uv[2]));
    if k0 != 0 {
        return;
    }
    if k2 == 0 {
        let s0 = side_of(s, seam_coord(s, win.uv[0]));
        let s2v = side_of(s, seam_coord(s, win.uv[2]));
        snap_to_seam(wf, s, win.p[1], s2v);
        if let Some(t) = s2
            && on_seam_line(t, win.uv[1]) != 0
            && off_lines(t, seam_coord(t, win.uv[2]))
        {
            let side = side_of(t, seam_coord(t, win.uv[2]));
            snap_to_seam(wf, t, win.p[1], side);
        }
        if s0 == s2v {
            wf.mesh.set_flag(win.p[1], BIT23, true);
        } else {
            record_crossing(wf, s, out, win.p[1], s0, s2v);
        }
        return;
    }
    if !s.singular_hi && !s.singular_lo && run_turns_back(wf, s, s2, win) {
        pull_run_inside(wf, s, s2, win);
        win.uv[1] = wf.mesh.get(win.p[1]).uv;
        win.uv[2] = wf.mesh.get(win.p[2]).uv;
        if on_seam_line(s, win.uv[1]) == 0 || on_seam_line(s, win.uv[2]) == 0 {
            return;
        }
    }
    let s0 = side_of(s, seam_coord(s, win.uv[0]));
    let mut dd = wrapped(s2, across_coord(s, win.uv[2]) - across_coord(s, win.uv[1]));
    let mut q = win.p[2];
    let mut prev = win.uv[2];
    loop {
        q = wf.mesh.get(q).next;
        let quv = wf.mesh.get(q).uv;
        let c = seam_coord(s, quv);
        if off_lines(s, c) || line_of(s, c) != k2 {
            break;
        }
        dd += wrapped(s2, across_coord(s, quv) - across_coord(s, prev));
        prev = quv;
        if q == win.p[1] {
            break;
        }
    }
    if dd.abs() < RESNOR {
        dd = wrapped(s2, across_coord(s, win.uv[2]) - across_coord(s, win.uv[1]));
    }
    let mut dir = if 0.0 < dd { 1 } else { -1 };
    *count = 1;
    if covered_check && already_covered(wf, s, s2, win.p[1]) {
        dir = s0;
    } else if dir != s0 {
        record_crossing(wf, s, out, win.p[1], s0, dir);
    }
    snap_to_seam(wf, s, win.p[1], dir);
    loop {
        if !covered_check {
            s.used.insert(win.p[1]);
        }
        win.shift(wf);
        if off_lines(s, seam_coord(s, win.uv[2])) {
            break;
        }
        snap_to_seam(wf, s, win.p[1], dir);
    }
    snap_to_seam(wf, s, win.p[1], dir);
    let s_end = side_of(s, seam_coord(s, win.uv[2]));
    snap_to_seam(wf, s, win.p[1], s_end);
    if dir != s_end {
        record_crossing(wf, s, out, win.p[1], dir, s_end);
    }
}

/// Which singular across end a use is at: 1 the high end, −1 the low one, 0 neither.
fn at_pole(s: &SeamSet, uv: Point2) -> i32 {
    let a = across_coord(s, uv);
    if s.singular_hi && (a - s.across_hi).abs() < s.tol {
        1
    } else if s.singular_lo && (a - s.across_lo).abs() < s.tol {
        -1
    } else {
        0
    }
}

/// Puts a use (unless outside) at seam coordinate `c` and across coordinate `a`.
fn set_point(wf: &mut WorkingFace<'_>, s: &SeamSet, u: UseId, c: f64, a: f64) {
    if wf.mesh.get(u).has(OUTSIDE) {
        return;
    }
    let uv = if s.along_v {
        Point2::new(-a, c)
    } else {
        Point2::new(c, a)
    };
    wf.mesh.get_mut(u).set_uv(uv);
}

/// Sets a use's (unless outside) seam coordinate to `c`.
fn set_seam(wf: &mut WorkingFace<'_>, s: &SeamSet, u: UseId, c: f64) {
    if wf.mesh.get(u).has(OUTSIDE) {
        return;
    }
    let uv = wf.mesh.get(u).uv;
    let nuv = if s.along_v {
        Point2::new(uv.x, c)
    } else {
        Point2::new(c, uv.y)
    };
    wf.mesh.get_mut(u).set_uv(nuv);
}

/// The seam distance between two uses as a fraction of the seam's length.
fn seam_fraction(wf: &WorkingFace<'_>, s: &SeamSet, a: UseId, b: UseId) -> f64 {
    (seam_coord(s, wf.mesh.get(a).uv) - seam_coord(s, wf.mesh.get(b).uv)).abs() / s.length
}

/// The uses around `u`'s vertex: the last outside one, and the latest-made inside one.
fn around_vertex(wf: &WorkingFace<'_>, u: UseId) -> (Option<UseId>, Option<UseId>) {
    let start = wf.mesh.get(u).mate;
    let (mut outside, mut inside) = (None, None);
    let mut w = start;
    loop {
        if wf.mesh.get(w).has(OUTSIDE) {
            outside = Some(w);
        } else if inside.is_none_or(|i| i < w) {
            inside = Some(w);
        }
        w = wf.mesh.get(w).mate;
        if w == start {
            break;
        }
    }
    (outside, inside)
}

/// The use before `u` around its vertex on the other side.
fn back_around(wf: &WorkingFace<'_>, u: UseId) -> UseId {
    let m = wf.mesh.get(u).mate;
    wf.mesh.get(wf.mesh.get(m).next).mate
}

/// Where the boundary from `p` to `q` reaches the singular across end on `side` (1 high,
/// −1 low): the boundary is run along the pole from `p`'s seam position to the next use's,
/// with the pole uses marked singular.
pub fn pole_seam(wf: &mut WorkingFace<'_>, s: &SeamSet, p: UseId, q: UseId, side: i32) {
    if at_pole(s, wf.mesh.get(q).uv) != side {
        return;
    }
    let puv = wf.mesh.get(p).uv;
    let cp = seam_coord(s, puv);
    let n = wf.mesh.get(q).next;
    let nuv = wf.mesh.get(n).uv;
    let cn = seam_coord(s, nuv);
    let (mut near, far) = if side == 1 {
        (s.lo, s.hi)
    } else {
        (s.hi, s.lo)
    };
    let pole = if side == 1 { s.across_hi } else { s.across_lo };
    if at_pole(s, puv) == side || at_pole(s, nuv) == side {
        if at_pole(s, nuv) == 0 {
            if off_lines(s, cn) {
                near = cn;
            }
            set_point(wf, s, q, near, pole);
        }
        return;
    }
    let mut cur = Some(p);
    let (r, rm) = wf.mesh.add_edge(&mut cur);
    set_point(wf, s, r, cp, pole);
    let link = wf.mesh.get(p).link;
    wf.mesh.get_mut(r).link = link;
    wf.mesh.set_flag(r, ON_BOX, true);
    wf.mesh.set_flag(rm, ON_BOX, false);
    let nm = wf.mesh.get(n).mate;
    let after = wf.mesh.get(nm).next;
    wf.mesh.set_flag(after, ON_BOX, true);
    set_point(wf, s, q, cn, pole);
    let kp = line_of(s, cp);
    let kn = line_of(s, cn);
    let (start, count) = if kp == 0 {
        if kn != 0 {
            let mut w = q;
            while w != p {
                if off_lines(s, seam_coord(s, wf.mesh.get(w).uv)) {
                    break;
                }
                if at_pole(s, wf.mesh.get(w).uv) == -side {
                    break;
                }
                set_seam(wf, s, w, near);
                w = wf.mesh.get(w).next;
            }
            (r, (seam_fraction(wf, s, r, q) * 3.0 + 0.5) as i32)
        } else {
            if (cn - cp) * f64::from(side) < 0.0 {
                mark_pole(wf, q, r);
                return;
            }
            let mut c2 = Some(r);
            let (r2, r2m) = wf.mesh.add_edge(&mut c2);
            wf.mesh.set_flag(r2, ON_BOX, true);
            wf.mesh.set_flag(r2m, ON_BOX, true);
            set_point(wf, s, r2, near, pole);
            let l = wf.mesh.get(r).link;
            wf.mesh.get_mut(r2).link = l;
            let k = (seam_fraction(wf, s, r, r2) * 3.0 + 0.5) as i32;
            subdivide(wf, r, k);
            set_point(wf, s, r2, far, pole);
            (r2, (seam_fraction(wf, s, r2, q) * 3.0 + 0.5) as i32)
        }
    } else if kn == 0 {
        set_seam(wf, s, r, far);
        let mut w = p;
        if w != n {
            loop {
                if off_lines(s, seam_coord(s, wf.mesh.get(w).uv)) {
                    break;
                }
                set_seam(wf, s, w, far);
                if at_pole(s, wf.mesh.get(w).uv) != 0 {
                    break;
                }
                w = back_around(wf, w);
                if w == n {
                    break;
                }
            }
        }
        (r, (seam_fraction(wf, s, r, q) * 3.0 + 0.5) as i32)
    } else {
        set_seam(wf, s, p, far);
        set_seam(wf, s, r, far);
        set_seam(wf, s, q, near);
        set_seam(wf, s, n, near);
        (r, 3)
    };
    subdivide(wf, start, count);
    mark_pole(wf, q, r);
}

/// Marks the uses from `q` round to where the pole edge from `r` ends as singular, each
/// paired with the outside use at `q`'s vertex.
fn mark_pole(wf: &mut WorkingFace<'_>, q: UseId, r: UseId) {
    let (outside, _) = around_vertex(wf, q);
    let stop = back_around(wf, r);
    if q == stop {
        return;
    }
    let link = wf.mesh.get(q).link;
    let out_link = outside.map(|o| wf.mesh.get(o).link).unwrap_or(Link::None);
    let mut w = q;
    loop {
        let (o, _) = around_vertex(wf, w);
        wf.mesh.get_mut(w).link = link;
        if let Some(o) = o {
            wf.mesh.get_mut(o).link = out_link;
            wf.mesh.set_flag(o, SINGULAR, true);
        }
        wf.mesh.set_flag(w, SINGULAR, true);
        w = back_around(wf, w);
        if w == stop {
            break;
        }
    }
}

/// Whether `p` is within `tol` of one of a sphere's poles (no other surface here has
/// singular points the seam pass meets).
fn at_sphere_pole(wf: &WorkingFace<'_>, p: cw_math::Point3, tol: f64) -> bool {
    use cw_math::eval::SurfaceEvaluator;
    if !matches!(wf.surface, Surface::Sphere(_)) {
        return false;
    }
    let half = std::f64::consts::FRAC_PI_2;
    [half, -half].iter().any(|&u| {
        wf.surface.point_at(Point2::new(u, 0.0)).is_ok_and(|c| {
            let d = c - p;
            d.x.abs() <= tol
                && d.y.abs() <= tol
                && d.z.abs() <= tol
                && d.x * d.x + d.y * d.y + d.z * d.z <= tol * tol
        })
    })
}

/// A sphere's boundary reaching a pole at `q` (coming from `p`): the pole is split into
/// its own uses, and when the boundary turns back the other way round the pole, the
/// pole is run out to both ends of the longitude range.
pub fn sphere_pole(wf: &mut WorkingFace<'_>, q: UseId, p: UseId) {
    let link = wf.mesh.get(q).link;
    let (qu, qv) = (wf.mesh.get(q).uv.x, wf.mesh.get(q).uv.y);
    let (pu, pv) = (wf.mesh.get(p).uv.x, wf.mesh.get(p).uv.y);
    let pn = wf.mesh.get(p).next;
    let pnv = wf.mesh.get(pn).uv.y;
    let l = wf.mesh.get(wf.mesh.get(pn).mate).next;
    let luv = wf.mesh.get(l).uv;
    let mut cur = Some(q);
    let (r, rm) = wf.mesh.add_edge(&mut cur);
    wf.mesh.get_mut(r).set_uv(Point2::new(pu, qv));
    wf.mesh.get_mut(rm).set_uv(luv);
    wf.mesh.get_mut(r).link = link;
    wf.mesh.get_mut(rm).link = Link::None;
    wf.mesh.set_flag(r, ON_BOX, true);
    wf.mesh.set_flag(rm, ON_BOX, false);
    wf.mesh.set_flag(l, ON_BOX, true);
    for u in [r, rm, p, l] {
        wf.mesh.set_flag(u, SINGULAR, true);
    }
    wf.mesh.get_mut(p).set_uv(Point2::new(pu, pnv));
    if (qu < pu) == (pv < qv) {
        let pi = std::f64::consts::PI;
        let off_south = RESABS <= (pu + std::f64::consts::FRAC_PI_2).abs();
        let mut c2 = Some(r);
        let (r2, r2m) = wf.mesh.add_edge(&mut c2);
        wf.mesh
            .get_mut(r2)
            .set_uv(Point2::new(pu, if off_south { pi } else { -pi }));
        wf.mesh.get_mut(r2m).set_uv(luv);
        wf.mesh.get_mut(r2).link = link;
        wf.mesh.get_mut(r2m).link = Link::None;
        for u in [r2, r2m] {
            wf.mesh.set_flag(u, ON_BOX, true);
            wf.mesh.set_flag(u, SINGULAR, true);
        }
        let mut c3 = Some(r2);
        let (r3, r3m) = wf.mesh.add_edge(&mut c3);
        wf.mesh
            .get_mut(r3)
            .set_uv(Point2::new(pu, if off_south { -pi } else { pi }));
        wf.mesh.get_mut(r2m).set_uv(luv);
        wf.mesh.get_mut(r3).link = link;
        wf.mesh.get_mut(r3m).link = Link::None;
        for u in [r3, r3m] {
            wf.mesh.set_flag(u, ON_BOX, true);
            wf.mesh.set_flag(u, SINGULAR, true);
        }
    }
}

/// Splits every edge of the ring from `r` where it crosses the seam (and runs the
/// boundary along a pole where it reaches one). With `sphere_check`, a sphere boundary
/// reaching a pole is handled as a sphere pole.
pub fn insert_crossings(wf: &mut WorkingFace<'_>, s: &SeamSet, r: UseId, sphere_check: bool) {
    let sphere = matches!(wf.surface, Surface::Sphere(_));
    let torus = matches!(wf.surface, Surface::Torus(_));
    let dir = if s.along_v {
        Point2::new(-1.0, 0.0)
    } else {
        Point2::new(0.0, 1.0)
    };
    let mut prev = wf.mesh.get(r).uv;
    let mut p = r;
    loop {
        let q = wf.mesh.get(p).next;
        let quv = wf.mesh.get(q).uv;
        let pole = at_pole(s, quv);
        if pole != 0 {
            let as_sphere = sphere_check && {
                let on_face = match wf.mesh.get(p).link {
                    Link::Coedge(_) => sphere,
                    _ => true,
                };
                ((quv.x.abs() - std::f64::consts::FRAC_PI_2).abs() < RESABS) && on_face
            };
            if as_sphere {
                sphere_pole(wf, q, p);
            } else {
                pole_seam(wf, s, p, q, pole);
            }
            p = back_around(wf, q);
            prev = wf.mesh.get(q).uv;
        } else {
            let (k, t, pt) = crossing(s, prev, quv);
            if k > 0 {
                let puv = wf.mesh.get(p).uv;
                let even = (0.25..=0.75).contains(&t)
                    && (0.25..=0.75)
                        .contains(&((seam_coord(s, puv) - seam_coord(s, quv)).abs() / s.length));
                let project = sphere || even || torus;
                split_edge(wf, p, pt, t, dir, true, true, project);
            } else if k < 0 {
                if sphere {
                    match sphere_crossing(wf, s, p, q, prev, quv, pt, t, dir) {
                        SphereCrossing::NoCurve => {
                            let b = back_around(wf, p);
                            if turns_clockwise(&wf.mesh, b) {
                                split_edge(wf, p, pt, t, dir, true, true, true);
                            }
                        }
                        SphereCrossing::ToPole => p = back_around(wf, q),
                        SphereCrossing::Done => {}
                    }
                } else {
                    split_edge(wf, p, pt, t, dir, true, true, false);
                }
            }
            prev = quv;
        }
        p = wf.mesh.get(p).next;
        if p == r {
            return;
        }
    }
}

/// What the sphere crossing test did.
enum SphereCrossing {
    /// The edge has no curve to test.
    NoCurve,
    /// The edge was split, or left, by its middle.
    Done,
    /// The boundary was run to the pole.
    ToPole,
}

/// A sphere boundary edge from `p` to `q` crossing the seam the short way round a pole:
/// split where it crosses when its middle lies beyond both ends in latitude, otherwise
/// run the boundary to the pole.
#[allow(clippy::too_many_arguments)]
fn sphere_crossing(
    wf: &mut WorkingFace<'_>,
    s: &SeamSet,
    p: UseId,
    q: UseId,
    prev: Point2,
    quv: Point2,
    pt: Point2,
    t: f64,
    dir: Point2,
) -> SphereCrossing {
    use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
    let Link::Coedge(ci) = wf.mesh.get(p).link else {
        return SphereCrossing::NoCurve;
    };
    let Some(curve) = wf.coedge_curve.get(ci).copied().flatten() else {
        return SphereCrossing::NoCurve;
    };
    let (t0, t1) = match edge_parameters(wf, p) {
        Some((_, a, b)) => (a, b),
        None => {
            let a = wf.mesh.get(wf.mesh.get(p).mate).uv.y;
            let b = if Link::Coedge(ci) != wf.mesh.get(q).link {
                wf.coedge_end.get(ci).copied().unwrap_or(0.0)
            } else {
                wf.mesh.get(wf.mesh.get(q).mate).uv.y
            };
            (a, b)
        }
    };
    let Ok(mid) = curve.point_at((t1 - t0) * 0.5 + t0) else {
        return SphereCrossing::Done;
    };
    let Ok(muv) = wf.surface.parameter_at_point(mid) else {
        return SphereCrossing::Done;
    };
    let x = wf.forward(muv);
    if !at_sphere_pole(wf, mid, RESABS) && !is_equal(prev.y, x.y) && !is_equal(quv.y, x.y) {
        let between = (prev.y < x.y && x.y < quv.y) || (quv.y < x.y && x.y < prev.y);
        if !between {
            split_edge(wf, p, pt, t, dir, true, true, true);
        }
        return SphereCrossing::Done;
    }
    let half = std::f64::consts::FRAC_PI_2;
    let mut pole = half;
    if RESABS <= x.x {
        if prev.x < RESABS && quv.x < RESABS {
            pole = -half;
        }
    } else if prev.x <= -RESABS || quv.x <= -RESABS {
        pole = -half;
    }
    let d1 = (prev.x - pole).abs();
    let d = (quv.x - pole).abs() + d1;
    let w = if d.abs() < RESABS {
        (t1 - t0) * 0.5
    } else {
        (t1 - t0) * (d1 / d)
    };
    let tm = w + t0;
    let mut cur = Some(p);
    let (a, b) = wf.mesh.add_edge(&mut cur);
    let link = wf.mesh.get(p).link;
    wf.mesh.get_mut(a).link = link;
    wf.mesh.get_mut(b).link = Link::None;
    wf.mesh.get_mut(a).set_uv(Point2::new(pole, prev.y));
    wf.mesh.get_mut(b).set_uv(Point2::new(0.0, tm));
    wf.mesh.set_flag(a, ON_BOX, true);
    wf.mesh.set_flag(b, ON_BOX, false);
    wf.mesh.set_flag(a, SINGULAR, true);
    wf.mesh.set_flag(b, SINGULAR, true);
    let acr = if s.along_v { -pole } else { prev.y };
    let side = if s.singular_hi && (acr - s.across_hi).abs() < s.tol {
        1
    } else if s.singular_lo && (acr - s.across_lo).abs() < s.tol {
        -1
    } else {
        0
    };
    pole_seam(wf, s, p, a, side);
    SphereCrossing::ToPole
}

/// Records where each loop meets the seam: for every loop, a start off the seam lines (or
/// at a pole) is found, the loop's edges are split where they cross, and each use on a
/// seam line is classified. Returns the crossings and whether any loop ran along a seam
/// line.
pub fn find_crossings(
    wf: &mut WorkingFace<'_>,
    loops: &[UseId],
    s: &mut SeamSet,
    s2: Option<&SeamSet>,
    sphere_check: bool,
    covered_check: bool,
) -> (Vec<Crossing>, bool) {
    let mut out: Vec<Crossing> = Vec::new();
    let mut count = 0;
    for &start in loops {
        let mut r = start;
        let mut it;
        if wf.mesh.get(start).next != start {
            let mut found = false;
            loop {
                if off_lines(s, seam_coord(s, wf.mesh.get(r).uv)) {
                    found = true;
                    break;
                }
                r = wf.mesh.get(r).next;
                if r == start {
                    break;
                }
            }
            if found {
                it = 1;
            } else {
                loop {
                    let a = across_coord(s, wf.mesh.get(r).uv);
                    it = 0;
                    if s.singular_hi && (a - s.across_hi).abs() < s.tol {
                        it = 1;
                        break;
                    }
                    if s.singular_lo && (a - s.across_lo).abs() < s.tol {
                        it = -1;
                        break;
                    }
                    r = wf.mesh.get(r).next;
                    if r == start {
                        break;
                    }
                }
            }
        } else {
            let uv = wf.mesh.get(start).uv;
            let a = across_coord(s, uv);
            let kind = if s.singular_hi && (a - s.across_hi).abs() < s.tol {
                Some(0)
            } else if s.singular_lo && (a - s.across_lo).abs() < s.tol {
                Some(1)
            } else {
                None
            };
            if let Some(kind) = kind {
                out.push(Crossing {
                    at: start,
                    kind,
                    across: a,
                });
                wf.mesh.set_flag(start, SINGULAR, true);
                let m = wf.mesh.get(wf.mesh.get(start).next).mate;
                wf.mesh.set_flag(m, SINGULAR, true);
            }
            it = 1;
        }
        it = after_pole(wf, s, start, &mut r, it);
        if it != 0 {
            insert_crossings(wf, s, r, sphere_check);
            let p1 = wf.mesh.get(r).next;
            let mut win = Window::new(wf, [r, p1, wf.mesh.get(p1).next]);
            let stop = win.p[1];
            loop {
                classify_touch(wf, s, s2, &mut out, &mut win, &mut count, covered_check);
                win.shift(wf);
                if win.p[1] == stop {
                    break;
                }
            }
        }
    }
    (out, count != 0)
}

/// From a start at a pole: runs the boundary along the pole and moves `r` on to the first
/// use off the seam lines. Returns whether one was found (1) or not (0); a start not at a
/// pole is left as it is.
fn after_pole(wf: &mut WorkingFace<'_>, s: &SeamSet, start: UseId, r: &mut UseId, it: i32) -> i32 {
    let side = at_pole(s, wf.mesh.get(*r).uv);
    if side == 0 {
        return it;
    }
    let before = back_around(wf, *r);
    pole_seam(wf, s, before, *r, side);
    loop {
        if off_lines(s, seam_coord(s, wf.mesh.get(*r).uv)) {
            return 1;
        }
        *r = back_around(wf, *r);
        if *r == start {
            return 0;
        }
    }
}

/// Each loop's signed parameter area summed, and whether every loop's area is below
/// `tol`.
fn loop_areas(wf: &WorkingFace<'_>, loops: &[UseId], tol: f64) -> (bool, f64) {
    let mut total = 0.0;
    let mut ok = true;
    for &start in loops {
        let mut a = 0.0;
        let mut p = start;
        loop {
            let n = wf.mesh.get(p).next;
            let (pu, nu) = (wf.mesh.get(p).uv, wf.mesh.get(n).uv);
            a -= (nu.y + pu.y) * (nu.x - pu.x);
            p = n;
            if n == start {
                break;
            }
        }
        total += a * 0.5;
        if tol <= a * 0.5 {
            ok = false;
        }
    }
    (ok, total)
}

/// Whether two parameter points are within `tol` of each other.
fn close(a: Point2, b: Point2, tol: f64) -> bool {
    let (dx, dy) = (a.x - b.x, a.y - b.y);
    dx <= tol && -tol <= dx && dy <= tol && -tol <= dy && dx * dx + dy * dy <= tol * tol
}

/// Whether the segments `a`–`b` and `c`–`d` cross inside both (no shared ends).
fn segments_cross(a: Point2, b: Point2, c: Point2, d: Point2) -> bool {
    if close(a, c, RESNOR) || close(a, d, RESNOR) || close(b, c, RESNOR) || close(b, d, RESNOR) {
        return false;
    }
    let dx = d.x - c.x;
    let by = b.y - a.y;
    let bx = b.x - a.x;
    let den = (d.y - c.y) * bx - dx * by;
    if -1e-11 < den && den < 1e-11 {
        return false;
    }
    let ay = a.y - c.y;
    let ax = a.x - c.x;
    let s = (ay * dx - ax * (d.y - c.y)) / den;
    let t = (ay * bx - ax * by) / den;
    RESNOR < s && s < 1.0 - RESNOR && RESNOR < t && t < 1.0 - RESNOR
}

/// Brings `x` to within half a period of `guess`.
pub fn map_param_to_guess(x: &mut f64, guess: f64, p: f64) {
    if guess <= *x {
        if guess < *x {
            if guess < *x {
                *x -= p;
                if guess < *x {
                    *x -= ((*x - guess) / p).ceil() * p;
                }
            }
            if (*x + p) - guess < guess - *x {
                *x += p;
            }
        }
    } else {
        *x += p;
        if *x < guess {
            *x += ((guess - *x) / p).ceil() * p;
        }
        if (guess - *x) + p < *x - guess {
            *x -= p;
        }
    }
}

/// A parameter direction: the unit vector, or zero for one shorter than the parameter
/// tolerance.
fn par_dir(x: f64, y: f64) -> (f64, f64) {
    let l = (x * x + y * y).sqrt();
    if l < RESNOR {
        (0.0, 0.0)
    } else {
        (x / l, y / l)
    }
}

/// The kernel's unit vector: zero below a squared length of 1e-20.
fn unit(v: cw_math::Vector3) -> cw_math::Vector3 {
    let l2 = v.x * v.x + v.y * v.y + v.z * v.z;
    if 1e-20 <= l2 {
        v * (1.0 / l2.sqrt())
    } else {
        cw_math::Vector3::new(0.0, 0.0, 0.0)
    }
}

/// The kernel's zero test for a vector.
fn zero_vector(v: cw_math::Vector3) -> bool {
    let t = RESABS;
    -t <= v.x
        && -t <= v.y
        && -t <= v.z
        && v.x <= t
        && v.y <= t
        && v.z <= t
        && v.x * v.x + v.y * v.y + v.z * v.z <= t * t
}

/// Whether a face's only loop, which crosses no seam, leaves the surface's box to be
/// added: the loop is a doubled edge, or it turns against the face's normal (when
/// that cannot be told from the turn, whether the surface has a normal at the start).
fn single_loop_needs_box(wf: &WorkingFace<'_>, start: UseId) -> bool {
    use cw_math::eval::SurfaceEvaluator;
    let mut first = start;
    let ci = loop {
        if let Link::Coedge(i) = wf.mesh.get(first).link {
            break i;
        }
        first = wf.mesh.get(first).next;
        if first == start {
            return false;
        }
    };
    if wf.coedge_doubled_loop.get(ci).copied().unwrap_or(false) {
        return true;
    }
    let zero = cw_math::Vector3::new(0.0, 0.0, 0.0);
    let origin = wf.mesh.get(start).position;
    let (mut n_sum, mut fan) = (zero, zero);
    let mut fans = 0;
    let mut p = start;
    loop {
        let pos = wf.mesh.get(p).position;
        n_sum += wf.surface.normal_at_point(pos).unwrap_or(zero);
        let nx = wf.mesh.get(p).next;
        let (up, un) = (wf.mesh.get(p), wf.mesh.get(nx));
        if p != start
            && nx != start
            && up.link != Link::None
            && un.link != Link::None
            && !up.position_stale
            && !un.position_stale
        {
            fans += 1;
            let (a, b) = (up.position - origin, un.position - origin);
            fan += cw_math::Vector3::new(
                b.z * a.y - b.y * a.z,
                b.x * a.z - b.z * a.x,
                b.y * a.x - b.x * a.y,
            );
        }
        p = nx;
        if p == start {
            break;
        }
    }
    if fans == 0 {
        return false;
    }
    let mut n = unit(n_sum);
    if zero_vector(n) {
        return !zero_vector(wf.surface.normal_at_point(origin).unwrap_or(zero));
    }
    if wf.reversed {
        n *= -1.0;
    }
    let d = n.y * fan.y + n.x * fan.x + n.z * fan.z;
    d < -1e-11
}

/// Whether a closed-both-ways face whose loops cross no seam needs the surface's box
/// added round them: when the loops enclose no area (or one loop runs against the face),
/// and, with several loops, when none of the face's loops bounds it from outside.
fn needs_box_loop(wf: &WorkingFace<'_>, loops: &[UseId]) -> bool {
    let (ok, area) = loop_areas(wf, loops, RESABS);
    if !ok {
        return false;
    }
    let mut th = -RESABS;
    if loops.len() == 1 && wf.mesh.live_count() < 61 && (-1000.0 * RESABS..=-RESABS).contains(&area)
    {
        let start = loops[0];
        let mut crossed = false;
        let mut a = start;
        let mut b = wf.mesh.get(a).next;
        let mut c = wf.mesh.get(b).next;
        if c != start {
            let mut d = wf.mesh.get(c).next;
            'outer: while d != start {
                let mut cc = c;
                let mut dd = d;
                loop {
                    let uv = |u: UseId| wf.mesh.get(u).uv;
                    if segments_cross(uv(a), uv(b), uv(cc), uv(dd)) {
                        crossed = true;
                        break 'outer;
                    }
                    let n = wf.mesh.get(dd).next;
                    cc = dd;
                    dd = n;
                    if n == start {
                        break;
                    }
                }
                a = b;
                b = c;
                c = wf.mesh.get(c).next;
                d = wf.mesh.get(c).next;
            }
        }
        if crossed {
            th = -1000.0 * RESABS;
        } else {
            let (pu, pv) = (wf.u_period, wf.v_period);
            let lim = std::f64::consts::FRAC_PI_4.cos();
            let mut p = start;
            th = -1000.0 * RESABS;
            loop {
                let n = wf.mesh.get(p).next;
                let nn = wf.mesh.get(n).next;
                let (puv, nuv, nnuv) = (wf.mesh.get(p).uv, wf.mesh.get(n).uv, wf.mesh.get(nn).uv);
                let (mut a0, mut a1, mut b0, mut b1) = (puv.x, puv.y, nnuv.x, nnuv.y);
                if pu != 0.0 {
                    map_param_to_guess(&mut a0, nuv.x, pu);
                    map_param_to_guess(&mut b0, nuv.x, pu);
                }
                if pv != 0.0 {
                    map_param_to_guess(&mut a1, nuv.y, pv);
                    map_param_to_guess(&mut b1, nuv.y, pv);
                }
                let d1 = par_dir(nuv.x - a0, nuv.y - a1);
                let d2 = par_dir(b0 - nuv.x, b1 - nuv.y);
                let dot = d1.1 * d2.1 + d1.0 * d2.0;
                if dot.abs() < lim {
                    th = -RESABS;
                    break;
                }
                p = n;
                if p == start {
                    break;
                }
            }
        }
    }
    if loops.len() < 2 {
        if area < th {
            return true;
        }
        return loops.first().is_some_and(|&l| single_loop_needs_box(wf, l));
    }
    !wf.has_periphery
}

/// Whether the use's coedge lies in a loop made only of doubled edges.
fn in_doubled_loop(wf: &WorkingFace<'_>, u: UseId) -> bool {
    match wf.mesh.get(u).link {
        Link::Coedge(i) => wf.coedge_doubled_loop.get(i).copied().unwrap_or(false),
        _ => false,
    }
}

/// The turn at an opposed pair of crossings: the boundary into the upward crossing's
/// vertex and on out of the downward one.
fn pair_turn(wf: &WorkingFace<'_>, a: &Crossing, b: &Crossing) -> f64 {
    let up = if a.kind == 1 { a } else { b };
    let dn = if b.kind == 0 { b } else { a };
    let (u, d) = (up.at, dn.at);
    let l = back_around(wf, u);
    let uv = |x: UseId| wf.mesh.get(x).uv;
    let (p1, p2, p3) = if l == wf.mesh.get(d).next {
        (uv(back_around(wf, d)), uv(u), uv(wf.mesh.get(u).next))
    } else {
        (uv(l), uv(d), uv(wf.mesh.get(d).next))
    };
    (p3.y - p2.y) * (p2.x - p1.x) - (p2.y - p1.y) * (p3.x - p2.x)
}

/// Whether two crossings sit at the same place along the seam.
fn same_place(a: &Crossing, b: &Crossing) -> bool {
    (a.across - b.across).abs() <= RESABS
}

/// Whether `a`, `b` are an upward and a downward crossing at the same place.
fn opposed(a: &Crossing, b: &Crossing) -> bool {
    same_place(a, b) && ((b.kind == 1 && a.kind == 0) || (b.kind == 0 && a.kind == 1))
}

/// Puts the first two crossings the right way round at a singular low end.
fn order_first_pair(wf: &WorkingFace<'_>, s: &SeamSet, x: &mut [Crossing]) {
    if !s.singular_lo || x.len() < 2 {
        return;
    }
    let (k0, k1) = (x[0].kind, x[1].kind);
    if k0 == 2 || (3..=5).contains(&k0) || k0 == k1 || !opposed(&x[0], &x[1]) {
        return;
    }
    if in_doubled_loop(wf, x[0].at) {
        return;
    }
    let n = x.len();
    if n == 2 {
        if !s.singular_hi {
            if k0 != 0 || k1 != 1 {
                return;
            }
        } else if pair_turn(wf, &x[0], &x[1]) <= RESNOR {
            return;
        }
        x.swap(0, 1);
        return;
    }
    if n == 3 {
        let ok = if s.singular_hi {
            if x[2].kind == 0 {
                k0 == 1 && k1 == 0
            } else {
                k0 == 0 && k1 == 1
            }
        } else {
            k0 == 1 && k1 == 0
        };
        if ok {
            x.swap(0, 1);
        }
        return;
    }
    let (e2, e3) = (x[2], x[3]);
    let c2 = in_doubled_loop(wf, e2.at);
    let near = same_place(&e2, &e3);
    let swap = if near && ((e3.kind == 1 && e2.kind == 0) || (e3.kind == 0 && e2.kind == 1)) && !c2
    {
        let t01 = pair_turn(wf, &x[0], &x[1]);
        let t23 = pair_turn(wf, &e2, &e3);
        let t = if t23.abs() <= t01.abs() { t01 } else { t23 };
        RESNOR < t
    } else if near && e3.kind == 0 && e2.kind != 1 {
        k0 == 1 && k1 == 0
    } else if e2.kind == 1 {
        k0 == 0 && k1 == 1
    } else {
        k0 == 1 && k1 == 0
    };
    if swap {
        x.swap(0, 1);
    }
}

/// Reorders crossings that meet at one place going opposite ways so the seam edges join
/// them the way the boundary runs.
pub fn reorder_opposed(wf: &WorkingFace<'_>, s: &SeamSet, x: &mut [Crossing]) {
    let n = x.len();
    if n < 2 {
        return;
    }
    let (mut cnt, mut pairs, mut doubles, mut other) = (0i32, 0, 0, 0);
    let mut prev: Option<Crossing> = None;
    for &e in x.iter() {
        let mut counted = false;
        if let Some(p) = prev
            && same_place(&p, &e)
        {
            if e.kind == 1 {
                if p.kind == 0 {
                    pairs += 1;
                } else {
                    cnt += 1;
                    counted = true;
                }
            } else if e.kind == 0 && p.kind == 1 {
                pairs += 1;
            }
        }
        if !counted {
            match e.kind {
                0 | 1 => cnt += 1,
                2 | 3 => {
                    cnt += 2;
                    doubles += 1;
                }
                _ => other += 1,
            }
        }
        prev = Some(e);
    }
    if other > 0 || cnt <= doubles {
        return;
    }
    let ends = i32::from(s.singular_lo) + i32::from(s.singular_hi);
    if ends == 0 && cnt % 2 == 1 {
        return;
    }
    if cnt == 1 && ends != 0 {
        return;
    }
    let (first, last) = (x[0], x[n - 1]);
    let (kf, kl) = (first.kind, last.kind);
    if ends < 2 {
        if cnt == 2 {
            if kf == 0 && kl == 1 && same_place(&first, &last) {
                if s.wraps_across && pair_turn(wf, &first, &last) <= RESNOR {
                    return;
                }
                x.swap(0, 1);
            }
            return;
        }
        let parity = cnt % 2;
        if parity == 0 && pairs == 1 {
            if s.singular_lo
                && kf == 0
                && x[1].kind == 1
                && same_place(&x[0], &x[1])
                && n > 2
                && x[2].kind == 1
            {
                x.swap(0, 1);
                return;
            }
            if s.singular_hi && kl == 1 {
                let e = x[n - 2];
                if e.kind == 0 && same_place(&e, &last) && (n < 3 || x[n - 3].kind == 0) {
                    x.swap(n - 2, n - 1);
                    return;
                }
            }
            if ends != 0 {
                order_first_pair(wf, s, x);
            }
        } else if ends == 1 {
            if parity == 1 && pairs == 1 {
                if s.singular_lo
                    && kf == 1
                    && x[1].kind == 0
                    && same_place(&x[0], &x[1])
                    && n > 2
                    && x[2].kind == 0
                {
                    x.swap(0, 1);
                    return;
                }
                if s.singular_hi && kl == 0 {
                    let e = x[n - 2];
                    if e.kind == 1 && same_place(&e, &last) && n > 2 && x[n - 3].kind == 1 {
                        x.swap(n - 2, n - 1);
                        return;
                    }
                }
            }
            order_first_pair(wf, s, x);
        }
    } else {
        order_first_pair(wf, s, x);
    }
    let mut mark = false;
    let mut cur = false;
    if s.wraps_across && kf == 0 && kl == 1 {
        let doubled_two = n == 2 && in_doubled_loop(wf, x[0].at);
        if doubled_two {
            mark = true;
            cur = true;
        } else {
            let (e1, el2) = (x[1], x[n - 2]);
            let mut compare = false;
            let mut set = false;
            if same_place(&x[0], &e1)
                && ((e1.kind == 1 && x[0].kind == 0) || (e1.kind == 0 && x[0].kind == 1))
            {
                compare = true;
            } else if !same_place(&el2, &last) {
                set = true;
            } else if last.kind == 1 {
                if el2.kind != 0 {
                    set = true;
                } else {
                    compare = true;
                }
            } else if last.kind != 0 || el2.kind != 1 {
                set = true;
            } else {
                compare = true;
            }
            if !set && compare {
                let t1 = pair_turn(wf, &x[0], &e1);
                let t2 = pair_turn(wf, &el2, &last);
                let t = if t2.abs() <= t1.abs() { t1 } else { t2 };
                set = RESNOR < t;
            }
            if set {
                mark = true;
                cur = true;
            }
        }
    }
    let mut i = 0usize;
    loop {
        let e = x[i];
        let nx = if i + 1 < n { Some(x[i + 1]) } else { None };
        if i == 0 && ((s.singular_lo && e.kind != 1) || cur) {
            i = 1;
            cur = mark;
        } else if n - 1 != i {
            match nx {
                None => {
                    i += 2;
                    cur = mark;
                }
                Some(nx) if !(2..=5).contains(&nx.kind) => {
                    let b18 = (e.kind == 1 || (2..=3).contains(&e.kind)) && nx.kind == 0;
                    let b19 = nx.kind == 1 && matches!(e.kind, 0 | 2 | 3);
                    if !b18 && !b19 {
                        if n <= i + 2 {
                            return;
                        }
                        let f = x[i + 2];
                        if !same_place(&nx, &f) {
                            return;
                        }
                        let ok = if f.kind == 1 {
                            nx.kind == 0
                        } else {
                            f.kind == 0 && nx.kind == 1
                        };
                        if !ok {
                            return;
                        }
                        let b = (e.kind == 1 || (2..=3).contains(&e.kind))
                            && (0..=3).contains(&f.kind)
                            && f.kind != 1;
                        if b && !in_doubled_loop(wf, nx.at) {
                            x.swap(i + 1, i + 2);
                        }
                        return;
                    }
                    mark = cur;
                    if same_place(&e, &nx)
                        && ((nx.kind == 1 && e.kind == 0) || (nx.kind == 0 && e.kind == 1))
                        && b19
                        && !b18
                    {
                        x.swap(i, i + 1);
                    }
                    i += 2;
                    cur = mark;
                }
                Some(_) => {
                    i += 1;
                    cur = mark;
                }
            }
        } else {
            i += 1;
            cur = mark;
        }
        if n <= i {
            return;
        }
        mark = cur;
    }
}

/// The parameter box a seam set spans.
fn seam_box(s: &SeamSet) -> UvBox {
    let (xs, ys) = if s.along_v {
        ((-s.across_lo, -s.across_hi), (s.lo, s.hi))
    } else {
        ((s.lo, s.hi), (s.across_lo, s.across_hi))
    };
    UvBox {
        empty: false,
        u0: xs.0.min(xs.1),
        v0: ys.0.min(ys.1),
        u1: xs.0.max(xs.1),
        v1: ys.0.max(ys.1),
    }
}

/// Cuts the face's loops along one seam: where they cross it, the pieces are joined by
/// seam edges; where they do not and both across ends are singular, the box is added
/// round them when they need it.
pub fn split_loops(wf: &mut WorkingFace<'_>, loops: &[UseId], s: &mut SeamSet, sphere_check: bool) {
    let (mut x, _) = find_crossings(wf, loops, s, None, sphere_check, false);
    if x.is_empty() {
        if s.singular_lo && s.singular_hi && s.along_v && needs_box_loop(wf, loops) {
            let nv = if s.singular_lo && s.singular_hi { 3 } else { 1 };
            let bx = seam_box(s);
            box_loop_v_split(wf, &bx, 3, nv, s.singular_lo, s.singular_hi);
        }
    } else {
        sort_crossings(&mut x);
        if has_opposed_pair(&x) {
            reorder_opposed(wf, s, &mut x);
        }
        build_seams(wf, &mut x, s, None);
    }
}

/// The kernel's mapping of `x` into `[lo, hi]` by whole periods `p`: whether it lands
/// inside; when it cannot, `x` is left one step past the nearer end (or as it was).
pub fn map_into_interval(lo: f64, hi: f64, x: &mut f64, p: f64) -> bool {
    let orig = *x;
    if lo <= *x && *x <= hi {
        return true;
    }
    let mut n = 0.0;
    if *x < lo {
        *x += p;
        n = 1.0;
        if *x < lo {
            let k = ((lo - *x) / p).ceil();
            *x += k * p;
            n = k + 1.0;
        }
    } else if hi < *x {
        *x -= p;
        n = -1.0;
        if hi < *x {
            let k = ((*x - hi) / p).ceil();
            *x -= k * p;
            n = -k - 1.0;
        }
    }
    if n == 0.0 {
        *x = orig;
    }
    if 0.0 < n {
        if *x - hi <= (lo - *x) + p {
            return *x <= hi;
        }
        *x = if n != 1.0 { *x - p } else { orig };
        return false;
    }
    if 0.0 <= n {
        return true;
    }
    if lo - *x <= (*x + p) - hi {
        return lo <= *x;
    }
    *x = if n != -1.0 { *x + p } else { orig };
    false
}

/// The parameter box of a loop walked with each use brought to within half a period of
/// the one before; none if a use is marked or the walk does not close.
fn unwrapped_box(wf: &WorkingFace<'_>, start: UseId) -> Option<UvBox> {
    use super::boundary::map_near_target;
    let (pu, pv) = (wf.u_period, wf.v_period);
    let s = wf.mesh.get(start).uv;
    let (mut u0, mut v0, mut u1, mut v1) = (s.x, s.y, s.x, s.y);
    let mut prev = s;
    let mut p = wf.mesh.get(start).next;
    loop {
        let u = wf.mesh.get(p);
        if u.has(BIT23) || u.has(SINGULAR) {
            return None;
        }
        let (mut x, mut y) = (u.uv.x, u.uv.y);
        if pu != 0.0 {
            map_near_target(prev.x, &mut x, pu);
        }
        if pv != 0.0 {
            map_near_target(prev.y, &mut y, pv);
        }
        if x < u0 {
            u0 = x;
        }
        if u1 < x {
            u1 = x;
        }
        if y < v0 {
            v0 = y;
        }
        if v1 < y {
            v1 = y;
        }
        if p == start {
            if 1e-11 < (s.x - x).abs() || 1e-11 < (s.y - y).abs() {
                return None;
            }
            break;
        }
        prev = Point2::new(x, y);
        p = wf.mesh.get(p).next;
    }
    Some(UvBox {
        empty: false,
        u0,
        v0,
        u1,
        v1,
    })
}

/// Moves the face's box to `bx`: the surface ranges follow it and every use not outside
/// is brought into it by whole periods.
fn relocate(wf: &mut WorkingFace<'_>, bx: UvBox) {
    wf.uv_box = bx;
    let a = wf.inverse(Point2::new(bx.u0, bx.v0));
    let b = wf.inverse(Point2::new(bx.u1, bx.v1));
    wf.u_range = (a.x.min(b.x), a.x.max(b.x));
    wf.v_range = (a.y.min(b.y), a.y.max(b.y));
    let (iu0, iu1) = if bx.empty || bx.u1 < bx.u0 {
        (1.0, 0.0)
    } else {
        (bx.u0, bx.u1)
    };
    let (iv0, iv1) = if bx.empty || bx.v1 < bx.v0 {
        (1.0, 0.0)
    } else {
        (bx.v0, bx.v1)
    };
    let (pu, pv) = (wf.u_period, wf.v_period);
    for i in 0..wf.mesh.uses.len() {
        if wf.mesh.uses[i].has(OUTSIDE) {
            continue;
        }
        let mut uv = wf.mesh.uses[i].uv;
        if pu != 0.0 {
            map_into_interval(iu0, iu1, &mut uv.x, pu);
        }
        if pv != 0.0 {
            map_into_interval(iv0, iv1, &mut uv.y, pv);
        }
        wf.mesh.uses[i].set_uv(uv);
    }
}

/// A face with one loop on a periodic surface: when the loop spans less than the period
/// (by a margin), the box is centred on the loop so the loop lies inside it.
pub fn fit_single_loop(wf: &mut WorkingFace<'_>, loops: &[UseId]) {
    use cw_math::eval::SurfaceEvaluator;
    if loops.len() != 1 || !(wf.surface.period_u().is_some() || wf.surface.period_v().is_some()) {
        return;
    }
    let Some(b) = unwrapped_box(wf, loops[0]) else {
        return;
    };
    if !(b.u0 + 1e-11 <= b.u1 && b.v0 + 1e-11 <= b.v1) {
        return;
    }
    let mut nb = wf.uv_box;
    let mut changed = false;
    let du = (b.u1 - b.u0).max(0.0);
    let pu = wf.u_period;
    if du * 1.05 < pu {
        let mut x = if wf.uv_box.empty { 1.0 } else { wf.uv_box.u0 };
        if map_into_interval(b.u0, b.u1, &mut x, pu) {
            let mid = (b.u0 + b.u1) * 0.5;
            let (lo, hi) = (mid - pu * 0.5, mid + pu * 0.5);
            if hi < lo {
                nb.u0 = 1.0;
                nb.u1 = 0.0;
            } else {
                nb.u0 = lo;
                nb.u1 = hi;
            }
            changed = true;
        }
    }
    let dv = (b.v1 - b.v0).max(0.0);
    let pv = wf.v_period;
    if dv * 1.05 < pv {
        let mut y = if wf.uv_box.empty { 1.0 } else { wf.uv_box.v0 };
        if map_into_interval(b.v0, b.v1, &mut y, pv) {
            let mid = (b.v0 + b.v1) * 0.5;
            let (lo, hi) = (mid - pv * 0.5, mid + pv * 0.5);
            if hi < lo {
                nb.v0 = 1.0;
                nb.v1 = 0.0;
            } else {
                nb.v0 = lo;
                nb.v1 = hi;
            }
            changed = true;
        }
    }
    if changed {
        relocate(wf, nb);
    }
}

/// The box's ends along one direction as the pole pass reads them: the low end (1 when
/// the box is empty or inverted) and the high end (0 then).
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub fn pole_box_ends(b: &UvBox, along_u: bool) -> (f64, f64) {
    let (lo, hi) = if along_u { (b.u0, b.u1) } else { (b.v0, b.v1) };
    let lo = if !b.empty && lo <= hi { lo } else { 1.0 };
    let hi = if !b.empty && !(hi < lo) { hi } else { 0.0 };
    (lo, hi)
}

/// On a surface open in both directions, splits every boundary use that reaches a
/// singular side of the box, so the pole becomes an edge of its own, then flips the
/// face's parameters when its loops run the wrong way round.
pub fn split_poles(wf: &mut WorkingFace<'_>, loops: &mut [UseId]) {
    let (a, b) = wf.singular_u_ends();
    let (v_lo, v_hi) = pole_box_ends(&wf.uv_box, false);
    let s0 = wf.singular_v(v_lo);
    let s1 = wf.singular_v(v_hi);
    if a || b || s0 || s1 {
        wf.singular_sides = i32::from(s1) + i32::from(s0) + i32::from(a) + i32::from(b);
        for &start in loops.iter() {
            let mut c = start;
            loop {
                let l1 = wf.mesh.get(wf.mesh.get(wf.mesh.get(c).next).mate).next;
                if wf.mesh.get(l1).has(AT_VERTEX) {
                    let uv = wf.mesh.get(c).uv;
                    let (u_lo, u_hi) = pole_box_ends(&wf.uv_box, true);
                    let (v_lo, v_hi) = pole_box_ends(&wf.uv_box, false);
                    let along_u = if (s0 && (uv.y - v_lo).abs() < RESABS)
                        || (s1 && (uv.y - v_hi).abs() < RESABS)
                    {
                        Some(false)
                    } else if (a && (uv.x - u_lo).abs() < RESABS)
                        || (b && (uv.x - u_hi).abs() < RESABS)
                    {
                        Some(true)
                    } else {
                        None
                    };
                    if let Some(u_side) = along_u {
                        split_at_pole(wf, c, u_side);
                    }
                }
                c = wf.mesh.get(c).next;
                if c == start {
                    break;
                }
            }
        }
    }
    if wf.mesh.area(loops) < -RESABS {
        flip_face(wf);
    }
}

/// Splits the boundary at `c`, which lies on a singular side: along u when `u_side`
/// (keeping u and taking the neighbour's v), otherwise along v.
fn split_at_pole(wf: &mut WorkingFace<'_>, c: UseId, u_side: bool) {
    let cuv = wf.mesh.get(c).uv;
    let o = wf.mesh.get(wf.mesh.get(wf.mesh.get(c).mate).next).mate;
    let ouv = wf.mesh.get(o).uv;
    let a_uv = if u_side {
        Point2::new(cuv.x, ouv.y)
    } else {
        Point2::new(ouv.x, cuv.y)
    };
    let o_link = wf.mesh.get(o).link;
    let c_link = wf.mesh.get(c).link;
    let params = edge_parameters(wf, o);
    let mut cur = Some(o);
    let (na, nb) = wf.mesh.add_edge(&mut cur);
    wf.mesh.get_mut(na).set_uv(a_uv);
    match params {
        Some((_, _, t1)) => wf.mesh.get_mut(nb).set_uv(Point2::new(0.0, t1)),
        None if c_link != o_link => {
            let t = match o_link {
                Link::Coedge(ci) => wf.coedge_end.get(ci).copied().unwrap_or(0.0),
                _ => 0.0,
            };
            wf.mesh.get_mut(nb).set_uv(Point2::new(0.0, t));
        }
        None => {
            let x = wf.mesh.get(wf.mesh.get(wf.mesh.get(nb).mate).next).mate;
            let xuv = wf.mesh.get(x).uv;
            wf.mesh.get_mut(nb).set_uv(xuv);
        }
    }
    wf.mesh.set_flag(na, ON_BOX, true);
    wf.mesh.set_flag(nb, ON_BOX, false);
    wf.mesh.set_flag(na, SINGULAR, true);
    wf.mesh.set_flag(nb, SINGULAR, true);
    wf.mesh.get_mut(na).link = o_link;
    let nuv = wf.mesh.get(wf.mesh.get(c).next).uv;
    let c_uv = if u_side {
        Point2::new(cuv.x, nuv.y)
    } else {
        Point2::new(nuv.x, cuv.y)
    };
    wf.mesh.get_mut(c).set_uv(c_uv);
    wf.mesh.set_flag(c, SINGULAR, true);
    wf.mesh.set_flag(c, ON_BOX, false);
    let x = wf.mesh.get(wf.mesh.get(wf.mesh.get(nb).mate).next).mate;
    wf.mesh.set_flag(x, ON_BOX, true);
    wf.mesh.set_flag(x, SINGULAR, true);
}

/// Flips the face's working parameters along u: every live use inside the face and
/// the box change sides, and the sense changes sign.
pub fn flip_face(wf: &mut WorkingFace<'_>) {
    for i in 0..wf.mesh.uses.len() {
        let u = wf.mesh.get(i);
        if u.flags & DELETED == 0 && u.flags & OUTSIDE == 0 {
            let uv = u.uv;
            wf.mesh.get_mut(i).set_uv(Point2::new(-uv.x, uv.y));
        }
    }
    wf.sense = -wf.sense;
    let b = &mut wf.uv_box;
    let (u0, u1) = (-b.u0, -b.u1);
    b.u0 = u0.min(u1);
    b.u1 = if u0 < u1 { u1 } else { u0 };
    b.v0 = b.v0.min(b.v1);
    b.v1 = if b.v1 < b.v0 { b.v0 } else { b.v1 };
    b.empty = false;
}

/// A seam set's point at seam position `a` and across position `b` (−1 the low end, 0
/// the middle, 1 the high end; anything else the largest value).
fn seam_point(s: &SeamSet, a: i32, b: i32) -> Point2 {
    let c = match a {
        -1 => s.lo,
        0 => (s.hi + s.lo) * 0.5,
        1 => s.hi,
        _ => f64::MAX,
    };
    let d = match b {
        -1 => s.across_lo,
        0 => (s.across_hi + s.across_lo) * 0.5,
        1 => s.across_hi,
        _ => f64::MAX,
    };
    if s.along_v {
        Point2::new(-d, c)
    } else {
        Point2::new(c, d)
    }
}

/// Moves a use inside the face to a seam set's point (see [`seam_point`]).
fn place_at(wf: &mut WorkingFace<'_>, s: &SeamSet, u: UseId, a: i32, b: i32) {
    if !wf.mesh.get(u).has(OUTSIDE) {
        let p = seam_point(s, a, b);
        wf.mesh.get_mut(u).set_uv(p);
    }
}

/// Which line of `s` the coordinate `c` is on: −1 low, 1 high, 0 neither.
fn line_index(s: &SeamSet, c: f64) -> i32 {
    if (c - s.lo).abs() < s.tol {
        -1
    } else if (c - s.hi).abs() < s.tol {
        1
    } else {
        0
    }
}

/// For a loop lying wholly on one seam's lines, snaps each use to the side the loop
/// runs to along the seam.
fn snap_loop_to_side(wf: &mut WorkingFace<'_>, s: &SeamSet, start: UseId) {
    let across = |wf: &WorkingFace<'_>, u: UseId| across_coord(s, wf.mesh.get(u).uv);
    let mut best: Option<UseId> = None;
    let (mut best_abs, mut best_d) = (0.0, 0.0);
    let mut prev = across(wf, start);
    let mut p = start;
    loop {
        let n = wf.mesh.get(p).next;
        let a = across(wf, n);
        let d = a - prev;
        if d != 0.0 && (best.is_none() || d.abs() < best_abs) {
            best_abs = d.abs();
            best = Some(p);
            best_d = d;
        }
        prev = a;
        p = n;
        if n == start {
            break;
        }
    }
    let side = if 0.0 < best_d { 1 } else { -1 };
    let mut p = start;
    loop {
        snap_to_seam(wf, s, p, side);
        p = wf.mesh.get(p).next;
        if p == start {
            break;
        }
    }
}

/// Before the crossings along both seams are found, snaps every loop that lies wholly
/// on the lines of one seam to a side of it.
fn snap_seam_loops(wf: &mut WorkingFace<'_>, loops: &[UseId], a: &SeamSet, b: &SeamSet) {
    for &start in loops {
        let mut found = None;
        let mut p = start;
        loop {
            if off_lines(a, seam_coord(a, wf.mesh.get(p).uv)) {
                found = Some(p);
                break;
            }
            p = wf.mesh.get(p).next;
            if p == start {
                break;
            }
        }
        let Some(f) = found else {
            snap_loop_to_side(wf, a, start);
            continue;
        };
        let mut q = f;
        let mut off_b = false;
        loop {
            if off_lines(b, seam_coord(b, wf.mesh.get(q).uv)) {
                off_b = true;
                break;
            }
            q = wf.mesh.get(q).next;
            if q == f {
                break;
            }
        }
        if !off_b {
            snap_loop_to_side(wf, b, start);
        }
    }
}

/// The area of a whole torus as the no-crossing check measures it.
fn torus_whole(major: f64, minor: f64) -> f64 {
    let r = minor.abs();
    let vortex = (major - r).abs() < RESABS;
    let apple = 0.0 < major && major <= r - RESABS;
    if RESABS + r <= major || vortex {
        major * 39.47841760435743 * r
    } else if apple || major <= 0.0 {
        let a = r + major + r + major;
        (r + r) * (a + a) + a * a
    } else if (r - major).abs() < major.abs() {
        r * 39.47841760435743 * r
    } else {
        r * 12.566370614359172 * r
    }
}

/// With no crossing along either seam: adds the box round the loops when they run the
/// wrong way round a face with a hole, or when they enclose almost nothing of a face
/// that is large.
fn box_without_crossings(wf: &mut WorkingFace<'_>, loops: &[UseId], s: &SeamSet) {
    let area = wf.mesh.area(loops);
    let sq = RESABS * RESABS;
    let boxed = if area < -sq && wf.has_hole {
        true
    } else if sq <= area {
        false
    } else {
        let whole = match wf.surface {
            Surface::Torus(t) => torus_whole(t.major_radius(), t.minor_radius()),
            _ => 0.0,
        };
        whole * 0.03125 + 1e-11 < wf.face_area
    };
    if boxed {
        let bx = seam_box(s);
        box_loop_both_in(wf, &bx);
    }
}

/// Closes the gap between the first crossing (kind 0) and the last (kind 1) of one seam
/// round the box corners.
fn close_round_box(wf: &mut WorkingFace<'_>, x: &mut [Crossing], s: &SeamSet) -> bool {
    let n = x.len();
    if n < 2 || x[0].kind != 0 || x[n - 1].kind != 1 {
        return false;
    }
    let first = x[0].at;
    let end = x[n - 1].at;
    let (p48, p38) = ring_pair(&mut wf.mesh, 1);
    let (p40, p30) = ring_pair(&mut wf.mesh, 1);
    let (r8, r20) = ring_pair(&mut wf.mesh, 1);
    splice(&mut wf.mesh, r8, r20);
    splice(&mut wf.mesh, p38, r20);
    splice(&mut wf.mesh, p48, first);
    splice(&mut wf.mesh, p30, r8);
    splice(&mut wf.mesh, p40, end);
    place_on_lines(wf, s, first, p48, first);
    place_on_lines(wf, s, end, end, p40);
    place_at(wf, s, p38, 1, -1);
    place_at(wf, s, p30, -1, 1);
    place_at(wf, s, r8, 1, 1);
    place_at(wf, s, r20, -1, -1);
    x[n - 1].kind = 4;
    x[0].kind = 4;
    true
}

/// Where the first or last crossing of `a` is also an end crossing of `b` (a corner
/// of the box), splits the corner so each seam has its own use there.
fn split_corner(
    wf: &mut WorkingFace<'_>,
    sa: &SeamSet,
    sb: &SeamSet,
    a: &mut [Crossing],
    b: &mut [Crossing],
) -> bool {
    let (na, nb) = (a.len(), b.len());
    let i6 = line_index(sb, wf.mesh.get(a[0].at).uv.y);
    let i3 = line_index(sb, wf.mesh.get(a[na - 1].at).uv.y);
    if i6 == 0 && i3 == 0 {
        return false;
    }
    let ka = if i6 != 0 { 0 } else { na - 1 };
    let at = a[ka].at;
    if at != b[0].at && at != b[nb - 1].at {
        return false;
    }
    let kb = if at == b[0].at { 0 } else { nb - 1 };
    let o = wf.mesh.get(wf.mesh.get(wf.mesh.get(at).mate).next).mate;
    let uv = wf.mesh.get(at).uv;
    let iu = line_index(sa, uv.x);
    let iv = line_index(sb, uv.y);
    let mut cur = Some(o);
    let (nu, _) = wf.mesh.add_edge(&mut cur);
    wf.mesh.set_flag(nu, ON_BOX, true);
    if iu == iv {
        place_at(wf, sa, nu, -iu, iv);
        b[kb].at = nu;
    } else {
        place_at(wf, sa, nu, iu, -iv);
        a[ka].at = nu;
    }
    true
}

/// With crossings along both seams: splits a shared corner, or closes both seams' end
/// crossings round the box; otherwise re-keys both lists by position and sorts them.
fn join_both(
    wf: &mut WorkingFace<'_>,
    a: &mut [Crossing],
    b: &mut [Crossing],
    sa: &SeamSet,
    sb: &SeamSet,
) -> bool {
    let (na, nb) = (a.len(), b.len());
    if na < 2 || nb < 2 {
        return false;
    }
    if !split_corner(wf, sa, sb, a, b) {
        if a[0].kind == 0 && a[na - 1].kind == 1 && b[0].kind == 0 && b[nb - 1].kind == 1 {
            let (a0, al, b0, bl) = (a[0].at, a[na - 1].at, b[0].at, b[nb - 1].at);
            let (p88, p68) = ring_pair(&mut wf.mesh, 1);
            let (p80, r8) = ring_pair(&mut wf.mesh, 1);
            let (p78, p60) = ring_pair(&mut wf.mesh, 1);
            let (p70, r10) = ring_pair(&mut wf.mesh, 1);
            splice(&mut wf.mesh, p88, a0);
            splice(&mut wf.mesh, p80, al);
            splice(&mut wf.mesh, p78, b0);
            splice(&mut wf.mesh, p70, bl);
            splice(&mut wf.mesh, r8, p60);
            splice(&mut wf.mesh, r8, r10);
            splice(&mut wf.mesh, r10, p68);
            place_on_lines(wf, sa, a0, p88, a0);
            place_on_lines(wf, sa, al, al, p80);
            place_on_lines(wf, sb, b0, p78, b0);
            place_on_lines(wf, sb, bl, bl, p70);
            place_at(wf, sa, p68, 1, -1);
            place_at(wf, sa, r8, -1, 1);
            place_at(wf, sa, p60, 1, 1);
            place_at(wf, sa, r10, -1, -1);
            a[na - 1].kind = 4;
            a[0].kind = 4;
            b[nb - 1].kind = 4;
            b[0].kind = 4;
            return true;
        }
    } else {
        for c in a.iter_mut() {
            c.across = across_coord(sa, wf.mesh.get(c.at).uv);
        }
        for c in b.iter_mut() {
            c.across = across_coord(sb, wf.mesh.get(c.at).uv);
        }
        sort_crossings(a);
        sort_crossings(b);
    }
    false
}

/// Moves the lone crossing of one seam a little along the other until a second one
/// appears (at most eleven tries): `first` moves the crossing of `a` (in u), otherwise
/// that of `b` (in v).
fn nudge_lone(
    wf: &mut WorkingFace<'_>,
    loops: &[UseId],
    sa: &mut SeamSet,
    sb: &mut SeamSet,
    xa: &mut Vec<Crossing>,
    xb: &mut Vec<Crossing>,
    first: bool,
) {
    let singular = |sa: &SeamSet, sb: &SeamSet| {
        sa.singular_hi || sa.singular_lo || sb.singular_hi || sb.singular_lo
    };
    let mut tries = 0;
    loop {
        let (own, other) = if first {
            (xa.len(), xb.len())
        } else {
            (xb.len(), xa.len())
        };
        if own != 1 || 1 < other || singular(sa, sb) {
            break;
        }
        let s: &SeamSet = if first { sa } else { sb };
        let u = if first { xa[0].at } else { xb[0].at };
        let uv = wf.mesh.get(u).uv;
        let c = seam_coord(s, uv);
        let at_lo = (c - s.lo).abs() < s.tol;
        if !wf.mesh.get(u).has(OUTSIDE) {
            let to = if at_lo { s.hi } else { s.lo };
            let p = if s.along_v {
                Point2::new(uv.x, to)
            } else {
                Point2::new(to, uv.y)
            };
            wf.mesh.get_mut(u).set_uv(p);
        }
        let uv = wf.mesh.get(u).uv;
        let step = if at_lo { -4.0 * RESABS } else { 4.0 * RESABS };
        let p = if first {
            Point2::new(uv.x + step, uv.y)
        } else {
            Point2::new(uv.x, uv.y + step)
        };
        wf.mesh.get_mut(u).set_uv(p);
        *xa = find_crossings(wf, loops, sa, Some(sb), false, false).0;
        *xb = find_crossings(wf, loops, sb, Some(sa), false, false).0;
        tries += 1;
        let own = if first { xa.len() } else { xb.len() };
        if 10 < tries || own != 1 {
            break;
        }
    }
}

/// Cuts the face's loops along both seams of a surface closed in both directions.
pub fn split_loops_both(
    wf: &mut WorkingFace<'_>,
    loops: &mut Vec<UseId>,
    sa: &mut SeamSet,
    sb: &mut SeamSet,
) {
    snap_seam_loops(wf, loops, sa, sb);
    let (mut xa, fa) = find_crossings(wf, loops, sa, Some(sb), false, false);
    let (mut xb, fb) = find_crossings(wf, loops, sb, Some(sa), false, false);
    if fa || fb {
        xa = find_crossings(wf, loops, sa, Some(sb), false, true).0;
        xb = find_crossings(wf, loops, sb, Some(sa), false, true).0;
    }
    if xa.len() == 1 {
        nudge_lone(wf, loops, sa, sb, &mut xa, &mut xb, true);
    }
    if xb.len() == 1 {
        nudge_lone(wf, loops, sa, sb, &mut xa, &mut xb, false);
    }
    if xa.is_empty() {
        if xb.is_empty() {
            box_without_crossings(wf, loops, sa);
        } else {
            sort_crossings(&mut xb);
            if has_opposed_pair(&xb) {
                reorder_opposed(wf, sb, &mut xb);
            }
            close_round_box(wf, &mut xb, sb);
            build_seams(wf, &mut xb, sb, None);
        }
    } else if xb.is_empty() {
        sort_crossings(&mut xa);
        if has_opposed_pair(&xa) {
            reorder_opposed(wf, sa, &mut xa);
        }
        close_round_box(wf, &mut xa, sa);
        build_seams(wf, &mut xa, sa, None);
    } else {
        sort_crossings(&mut xa);
        sort_crossings(&mut xb);
        join_both(wf, &mut xa, &mut xb, sa, sb);
        let joined = build_seams(wf, &mut xa, sa, Some((&mut xb, sb)));
        if joined {
            *loops = wf.mesh.loops();
            xb = find_crossings(wf, loops, sb, Some(sa), false, false).0;
            sort_crossings(&mut xb);
        }
        build_seams(wf, &mut xb, sb, Some((&mut xa, sa)));
    }
}

/// The seam wrap of a difference: brought back by one seam length when beyond half.
fn wrap_diff(s: &SeamSet, d: f64) -> f64 {
    if s.half < d {
        return d - s.length;
    }
    if d < -s.half { d + s.length } else { d }
}

/// On a surface closed both ways whose two singular points coincide: moves every loop
/// use at that point to the box corner it belongs to, so the point becomes the box's
/// corners. A loop that is only the point itself is placed by the orientation of the
/// rest of the boundary.
pub fn pole_pair(wf: &mut WorkingFace<'_>, loops: &[UseId]) -> bool {
    use super::closure::{closure, same_point, singular_positions};
    let sp = singular_positions(wf.surface);
    if sp.len() != 2 || !same_point(sp[0], sp[1], RESABS) {
        return false;
    }
    let p = sp[0];
    let cl = closure(wf.surface);
    let mut u_mode = true;
    let (mut sv_lo, mut sv_hi, mut a, mut b) = (false, false, false, false);
    if cl.periodic_u && !cl.periodic_v {
        u_mode = false;
        let (v_lo, v_hi) = pole_box_ends(&wf.uv_box, false);
        sv_lo = wf.singular_v(v_lo);
        sv_hi = wf.singular_v(v_hi);
        if !sv_lo || !sv_hi {
            return false;
        }
    } else if cl.periodic_v && !cl.periodic_u {
        (a, b) = wf.singular_u_ends();
        if !a || !b {
            return false;
        }
    }
    let (u0, u1) = pole_box_ends(&wf.uv_box, true);
    let (v0, v1) = pole_box_ends(&wf.uv_box, false);
    let du = (u1 - u0).abs();
    let dv = (v1 - v0).abs();
    let mut count = 0;
    let (mut first, mut second, mut walked) = (None, None, None);
    for &start in loops {
        let l = start;
        let lm = wf.mesh.get(l).mate;
        if wf.mesh.get(l).next == l
            && wf.mesh.get(lm).has(AT_VERTEX)
            && same_point(p, wf.mesh.get(l).position, RESABS)
        {
            count += 1;
            wf.mesh.set_flag(l, SINGULAR, true);
            wf.mesh.set_flag(lm, SINGULAR, true);
            if count == 1 {
                first = Some(l);
            } else if count == 2 {
                second = Some(l);
            }
            continue;
        }
        let mut w = l;
        loop {
            let wm = wf.mesh.get(w).mate;
            if wf.mesh.get(wm).has(AT_VERTEX) && same_point(p, wf.mesh.get(w).position, RESABS) {
                let o = wf.mesh.get(wf.mesh.get(wm).next).mate;
                let Point2 { mut x, mut y } = wf.mesh.get(o).uv;
                if u_mode {
                    x = if du * 0.5 < (u1 - x).abs() { u0 } else { u1 };
                } else {
                    y = if dv * 0.5 < (v1 - y).abs() { v0 } else { v1 };
                }
                wf.mesh.get_mut(w).set_uv(Point2::new(x, y));
                wf.mesh.set_flag(w, SINGULAR, true);
                wf.mesh.set_flag(wm, SINGULAR, true);
                if walked.is_none() {
                    walked = Some(w);
                }
            }
            w = wf.mesh.get(w).next;
            if w == l {
                break;
            }
        }
    }
    if count == 0 {
        return true;
    }
    if 2 < count {
        return false;
    }
    let Some(fa) = first else {
        return false;
    };
    if count == 2 {
        let Some(fb) = second else {
            return false;
        };
        let (pa, pb) = if u_mode {
            (Point2::new(u1, v0), Point2::new(u0, v1))
        } else {
            (Point2::new(u1, v1), Point2::new(u0, v0))
        };
        wf.mesh.get_mut(fa).set_uv(pa);
        wf.mesh.get_mut(fb).set_uv(pb);
        return true;
    }
    let pa = match walked {
        None => {
            let s = if u_mode {
                SeamSet::new(wf, true, a, b)
            } else {
                SeamSet::new(wf, false, sv_lo, sv_hi)
            };
            let shift = |c: f64| if c < 0.0 { c * -2.0 } else { 0.0 };
            let sh = if u_mode { shift(u0) } else { shift(v0) };
            let mut sum = 0.0;
            for &start in loops {
                let mut w = start;
                loop {
                    let n = wf.mesh.get(w).next;
                    let (wu, nu) = (wf.mesh.get(w).uv, wf.mesh.get(n).uv);
                    sum += if u_mode {
                        (nu.x + wu.x + sh) * wrap_diff(&s, nu.y - wu.y)
                    } else {
                        (nu.y + wu.y + sh) * wrap_diff(&s, wu.x - nu.x)
                    };
                    w = n;
                    if w == start {
                        break;
                    }
                }
            }
            match (u_mode, sum < 0.0) {
                (true, true) => Point2::new(u1, v0),
                (true, false) => Point2::new(u0, v1),
                (false, true) => Point2::new(u1, v1),
                (false, false) => Point2::new(u0, v0),
            }
        }
        Some(f) => {
            let fuv = wf.mesh.get(f).uv;
            if u_mode {
                if (u1 - fuv.x).abs() <= du * 0.5 {
                    Point2::new(u0, v1)
                } else {
                    Point2::new(u1, v0)
                }
            } else if (v1 - fuv.y).abs() <= dv * 0.5 {
                Point2::new(u0, v0)
            } else {
                Point2::new(u1, v1)
            }
        }
    };
    wf.mesh.get_mut(fa).set_uv(pa);
    true
}
