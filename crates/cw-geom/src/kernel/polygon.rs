//! The kernel's parameter-space polygon of a face loop: points sampled along each coedge in
//! the surface's parameters, used to tell a loop that bounds the face from outside from a
//! hole and from a loop that goes round a closed surface.
//!
//! - **Closed directions:** a parameter in a closed direction is mapped into the surface's
//!   range, and one within `resabs` of the top taken down a period. Walking the ring, each
//!   point is moved by whole periods to within half a period of the one before; a step of
//!   just under half a period goes the way that keeps it on the side of the other
//!   parameter's middle.
//! - **Area:** the shoelace sum over the ring, summed four terms at a time, halved.

use super::cvec::{is_zero, len_sq, normalise};
use super::interval::Interval;
use super::periodic::{MapSetting, map_into_range};
use super::surface::map_into_interval;
use std::cmp::Ordering::{Equal, Less};

/// The absolute resolution, the tolerance a polygon is built to.
const RESABS: f64 = 1e-6;

/// One point of the ring: its parameters, the coedge parameter it came from and its kind.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PsLoc {
    /// The surface parameters.
    pub uv: [f64; 2],
    /// The coedge parameter the point came from.
    pub t: f64,
    /// The point's kind, as [`turn_angle_of_kind`] reads it.
    pub kind: i32,
}

/// The polygon's view of its surface: which directions close and repeat, and the ranges.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PsFrame {
    /// The surface closes in u.
    pub closed_u: bool,
    /// The surface closes in v.
    pub closed_v: bool,
    /// The surface repeats in u.
    pub periodic_u: bool,
    /// The surface repeats in v.
    pub periodic_v: bool,
    /// The surface's u range.
    pub u_range: Interval,
    /// The surface's v range.
    pub v_range: Interval,
    /// The parameter tolerance.
    pub tol: f64,
}

impl PsFrame {
    /// Takes a parameter pair into the surface's range in each closed direction.
    pub fn adjust_closed_param(&self, uv: &mut [f64; 2]) {
        if self.closed_u {
            let l = self.u_range.length();
            map_into_interval(self.u_range.lo, self.u_range.hi, &mut uv[0], l);
            if (uv[0] - self.u_range.hi).abs() < self.tol {
                uv[0] -= l;
            }
        }
        if self.closed_v {
            let l = self.v_range.length();
            map_into_interval(self.v_range.lo, self.v_range.hi, &mut uv[1], l);
            if (uv[1] - self.v_range.hi).abs() < self.tol {
                uv[1] -= l;
            }
        }
    }

    /// As [`Self::adjust_closed_param`] in each periodic direction.
    pub fn adjust_for_period(&self, uv: [f64; 2]) -> [f64; 2] {
        let mut r = uv;
        if self.periodic_u {
            let l = self.u_range.length();
            map_into_interval(self.u_range.lo, self.u_range.hi, &mut r[0], l);
            if (r[0] - self.u_range.hi).abs() < self.tol {
                r[0] -= l;
            }
        }
        if self.periodic_v {
            let l = self.v_range.length();
            map_into_interval(self.v_range.lo, self.v_range.hi, &mut r[1], l);
            if (r[1] - self.v_range.hi).abs() < self.tol {
                r[1] -= l;
            }
        }
        r
    }

    /// Makes the ring continuous across closed directions (`along`), or takes every point back
    /// into the surface's range (not `along`).
    pub fn adjust_ring(&self, ring: &mut [PsLoc], along: bool) {
        if ring.is_empty() {
            return;
        }
        if along {
            for k in [0usize, 1] {
                let (closed, range, other) = if k == 0 {
                    (self.closed_u, &self.u_range, &self.v_range)
                } else {
                    (self.closed_v, &self.v_range, &self.u_range)
                };
                if !closed {
                    continue;
                }
                let mut prev = 0usize;
                let mut i = 0usize;
                loop {
                    let mut d = ring[i].uv[k] - ring[prev].uv[k];
                    let l = range.length().abs();
                    let h = l * 0.5;
                    if d.abs() <= self.tol + h {
                        if h - self.tol < d.abs() {
                            let side = ring[prev].uv[1 - k] <= other.mid_pt();
                            let up = if k == 0 { side } else { !side };
                            if up {
                                if d < 0.0 {
                                    ring[i].uv[k] += l;
                                }
                            } else if 0.0 < d {
                                ring[i].uv[k] -= l;
                            }
                        }
                    } else {
                        map_into_interval(-h, h, &mut d, l);
                        ring[i].uv[k] = d + ring[prev].uv[k];
                    }
                    prev = i;
                    i += 1;
                    if i == ring.len() {
                        break;
                    }
                }
            }
        } else {
            for k in [0usize, 1] {
                let (closed, range) = if k == 0 {
                    (self.closed_u, &self.u_range)
                } else {
                    (self.closed_v, &self.v_range)
                };
                if !closed {
                    continue;
                }
                let l = range.length().abs();
                for p in ring.iter_mut() {
                    map_into_interval(range.lo, range.hi, &mut p.uv[k], l);
                    if (p.uv[k] - range.hi).abs() < self.tol {
                        p.uv[k] -= l;
                    }
                }
            }
        }
    }
}

/// `acos`, 0 above 1 and π below −1.
fn safe_acos(c: f64) -> f64 {
    if 1.0 < c {
        0.0
    } else if c < -1.0 {
        std::f64::consts::PI
    } else {
        cw_math::libm::acos(c)
    }
}

/// An angle snapped to π within `tol` of ±π and to 0 within `tol` of 0 (strict).
fn snap_angle(a: f64, tol: f64) -> f64 {
    let pi = std::f64::consts::PI;
    if 0.0 < tol {
        if (a - pi).abs() < tol || (a + pi).abs() < tol {
            return pi;
        }
        if a.abs() < tol {
            return 0.0;
        }
    }
    a
}

/// The signed turn from the unit direction `a` to `b`: negative when `a × b` is below
/// `−tol`, snapped to π and 0 within `tol`.
pub fn turn_angle(a: [f64; 3], b: [f64; 3], tol: f64) -> f64 {
    let cross = a[0] * b[1] - b[0] * a[1];
    let dot = b[0] * a[0] + b[1] * a[1] + a[2] * b[2];
    let c = if -1.0 <= dot { dot } else { -1.0 };
    let c = if c <= 1.0 { c } else { 1.0 };
    let pi = std::f64::consts::PI;
    let ang = if cross.abs() <= 1e-11 || 0.0 <= cross {
        if c <= 1.0 {
            if -1.0 <= c {
                cw_math::libm::acos(c)
            } else {
                pi
            }
        } else {
            0.0
        }
    } else if c <= 1.0 {
        if -1.0 <= c {
            -cw_math::libm::acos(c)
        } else {
            -pi
        }
    } else {
        -0.0
    };
    snap_angle(ang, tol)
}

/// The signed turn from `a` to the next point's direction `b` for a point of `kind`. Unless
/// asked to `follow` the cross product (or the kind is 0) and not at a kind 3 or 4 point, the
/// sign is the kind's (negative for kind 2) unless the cross product passes 0.1. Otherwise
/// the sign is the cross product's (negative below `−1e-11`); `straight` is set when the turn
/// is a half-turn (past `π − 1e-11`) with the cross product under `1e-11`. Snapped as
/// [`turn_angle`] within `tol`.
pub fn turn_angle_of_kind(
    a: [f64; 3],
    b: [f64; 3],
    follow: bool,
    kind: i32,
    tol: f64,
    straight: Option<&mut bool>,
) -> f64 {
    let dot = (b[1] * a[1] + a[0] * b[0]) + a[2] * b[2];
    let c = dot.clamp(-1.0, 1.0);
    let ang = if (!follow || kind != 0) && !(3..=4).contains(&kind) {
        let cross = a[0] * b[1] - b[0] * a[1];
        let mut neg = kind == 2;
        if cross.abs() > 0.1 {
            neg = 0.0 > cross;
        }
        let r = safe_acos(c);
        if neg { -r } else { r }
    } else {
        let cross = a[0] * b[1] - b[0] * a[1];
        let pi = std::f64::consts::PI;
        let r = if -1e-11 > cross {
            if c > 1.0 {
                -0.0
            } else if -1.0 > c {
                -pi
            } else {
                -cw_math::libm::acos(c)
            }
        } else if c > 1.0 {
            0.0
        } else if -1.0 > c {
            pi
        } else {
            cw_math::libm::acos(c)
        };
        if let Some(s) = straight
            && r.abs() > 3.141592653579793
            && 1e-11 > cross.abs()
        {
            *s = true;
        }
        r
    };
    snap_angle(ang, tol)
}

/// Twice-halved shoelace area of the closed ring of `x` and `y`, summed four terms at a time.
pub fn shoelace(x: &[f64], y: &[f64]) -> f64 {
    let n = x.len();
    let next = |i: usize| if i + 1 == n { 0 } else { i + 1 };
    let term = |i: usize| x[i] * y[next(i)] - y[i] * x[next(i)];
    let mut s = 0.0;
    let mut i = 0;
    while n > 3 && i + 3 < n {
        s += ((term(i) + term(i + 1)) + term(i + 2)) + term(i + 3);
        i += 4;
    }
    while i < n {
        s += term(i);
        i += 1;
    }
    s * 0.5
}

/// The signed area of the ring in parameter space, the ring made continuous first and, when
/// `restore`, taken back into the surface's range after.
pub fn area_of_polygon(frame: &PsFrame, ring: &mut [PsLoc], restore: bool) -> f64 {
    if ring.len() < 2 {
        return 0.0;
    }
    frame.adjust_ring(ring, true);
    let x: Vec<f64> = ring.iter().map(|p| p.uv[0]).collect();
    let y: Vec<f64> = ring.iter().map(|p| p.uv[1]).collect();
    let a = shoelace(&x, &y);
    if restore {
        frame.adjust_ring(ring, false);
    }
    a
}

/// A crossing of the ring with an iso-parameter line: where it crosses, the step of the
/// ring's edge there, and how: 0 inside the edge, 1 at its end, 2 at its start, 3 an end of
/// an edge lying along the line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PsIntersect {
    /// Where the ring crosses the line.
    pub uv: [f64; 2],
    /// The step of the ring's edge there.
    pub d: [f64; 2],
    /// How it crosses: 0 inside the edge, 1 at its end, 2 at its start, 3 an end of an edge
    /// lying along the line.
    pub kind: i32,
}

/// The ring's crossings with the iso line where parameter `k` (0 for u, 1 for v) is `c`, in
/// ring order. Each edge runs from the point before to the point, starting with the first
/// point against itself and stopping before the edge back to the first. An edge along the
/// line gives both its ends as kind 3 when `add_tangent`. When `continuous`, each point is
/// first taken into the surface's range and each edge made shorter than half a period in
/// closed directions (moving the ring's points), the other parameter of a crossing taken
/// back into range, and the ring taken back into range at the end.
pub fn iso_intersect(
    frame: &PsFrame,
    ring: &mut [PsLoc],
    k: usize,
    c: f64,
    add_tangent: bool,
    continuous: bool,
) -> Vec<PsIntersect> {
    let mut out = Vec::new();
    if ring.is_empty() {
        return out;
    }
    let o = 1 - k;
    let (closed_k, range_k, closed_o, range_o) = if k == 0 {
        (frame.closed_u, frame.u_range, frame.closed_v, frame.v_range)
    } else {
        (frame.closed_v, frame.v_range, frame.closed_u, frame.u_range)
    };
    let half_k = range_k.length() * 0.5 - frame.tol;
    let half_o = range_o.length() * 0.5 - frame.tol;
    let mut prev = 0usize;
    let mut cur = 0usize;
    loop {
        let (dk, d_o);
        if continuous {
            frame.adjust_closed_param(&mut ring[cur].uv);
            let mut a = ring[cur].uv[k] - ring[prev].uv[k];
            let mut b = ring[cur].uv[o] - ring[prev].uv[o];
            if closed_k && half_k < a.abs() {
                let ep = ring[prev].uv[k] - c;
                let ec = ring[cur].uv[k] - c;
                let l = range_k.length().abs();
                if ec.abs() <= ep.abs() || ((ep - 0.0).abs() < frame.tol && ec <= 0.0) {
                    if a <= 0.0 {
                        ring[prev].uv[k] -= l;
                    } else {
                        ring[prev].uv[k] += l;
                    }
                } else if a <= 0.0 {
                    ring[cur].uv[k] += l;
                } else {
                    ring[cur].uv[k] -= l;
                }
                a = ring[cur].uv[k] - ring[prev].uv[k];
            }
            if closed_o && half_o < b.abs() {
                let l = range_o.length();
                if b <= 0.0 {
                    ring[prev].uv[o] -= l;
                } else {
                    ring[prev].uv[o] += l;
                }
                b = ring[cur].uv[o] - ring[prev].uv[o];
            }
            dk = a;
            d_o = b;
        } else {
            dk = ring[cur].uv[k] - ring[prev].uv[k];
            d_o = ring[cur].uv[o] - ring[prev].uv[o];
        }
        let mut d = [0.0; 2];
        d[k] = dk;
        d[o] = d_o;
        let p = ring[prev].uv;
        let q = ring[cur].uv;
        let mut tangent = false;
        if 1e-10 <= dk.abs() {
            let s = (c - p[k]) / dk;
            let e = (frame.tol / dk).abs();
            if -e <= s && s <= e + 1.0 {
                let (kind, w) = if s < e && 1.0 - e < s {
                    (3, 0.0)
                } else if s < 0.0 {
                    (2, p[o])
                } else if 1.0 < s {
                    (1, q[o])
                } else if s < e {
                    (2, p[o])
                } else if 1.0 - e < s {
                    (1, q[o])
                } else {
                    (0, d_o * s + p[o])
                };
                if kind == 3 {
                    tangent = true;
                } else {
                    let mut w = w;
                    if closed_o && continuous {
                        if range_o.hi + frame.tol < w {
                            w -= range_o.length();
                        } else if w < range_o.lo - frame.tol {
                            w += range_o.length();
                        }
                    }
                    let mut uv = [0.0; 2];
                    uv[k] = c;
                    uv[o] = w;
                    out.push(PsIntersect { uv, d, kind });
                }
            }
        } else if (c - p[k]).abs() < frame.tol && frame.tol <= d_o.abs() {
            tangent = true;
        }
        if tangent && add_tangent {
            out.push(PsIntersect { uv: p, d, kind: 3 });
            out.push(PsIntersect { uv: q, d, kind: 3 });
        }
        prev = cur;
        cur += 1;
        if cur == ring.len() {
            break;
        }
    }
    if continuous {
        frame.adjust_ring(ring, false);
    }
    out
}

/// The normal resolution: how far a crossing's step must be from 0 to count as one way.
const RESNOR: f64 = 1e-10;

/// The longest stretch inside the ring along the iso line where the parameter `along_u`
/// picks (u when true) is `c`, kept in `point` (its middle) and `dist` (its length) when
/// longer than `dist` by more than `1e-11`; true if it was.
///
/// Crossings within `1e-11` of each other along the line are taken together and the groups
/// walked in order. A lone crossing inside an edge, or a pair at the end of one edge and the
/// start of the next going the same way, enters or leaves the inside; a pair that turns back
/// closes a stretch and starts another when inside. An edge along the line remembers the way
/// the edge before it went and enters the inside after it if the edge after it goes the same
/// way, or if it was inside before. Two edges along the line meeting inside, a step too small
/// to tell the way, or anything else stops the walk.
pub fn find_interior_point_on_ray(
    frame: &PsFrame,
    ring: &mut [PsLoc],
    along_u: bool,
    c: f64,
    point: &mut [f64; 2],
    dist: &mut f64,
) -> bool {
    let k = if along_u { 0 } else { 1 };
    let o = 1 - k;
    let xs = iso_intersect(frame, ring, k, c, true, false);
    let mut found = false;
    if xs.is_empty() {
        return found;
    }
    let mut groups: Vec<(f64, Vec<PsIntersect>)> = Vec::new();
    for x in &xs {
        let at = x.uv[o];
        let mut joined = false;
        for g in groups.iter_mut() {
            if (at - g.0).abs() < 1e-11 {
                joined = true;
                g.1.push(*x);
            }
        }
        if !joined {
            groups.push((at, vec![*x]));
        }
    }
    let mut order: Vec<(f64, usize)> = groups.iter().enumerate().map(|(i, g)| (g.0, i)).collect();
    crate::stdsort::sort_by(&mut order, &|a: &(f64, usize), b: &(f64, usize)| {
        a.0 < b.0 - 1e-11
    });
    let step = |x: &PsIntersect| x.d[k];
    let mut inside = false;
    let mut pending = false;
    let mut pend_inside = false;
    let mut pend_d = 0.0f64;
    let mut start = -f64::MAX;
    let mut degenerate = false;
    for &(_, gi) in &order {
        let (at, g) = (&groups[gi].0, &groups[gi].1);
        let was = inside;
        let mut close = false;
        let mut open = false;
        match g.len() {
            1 => {
                if g[0].kind != 0 {
                    break;
                }
                close = was;
                open = !was;
                inside = !was;
            }
            2 => {
                let (a, b) = (&g[0], &g[1]);
                let (ka, kb) = (a.kind, b.kind);
                let end = |kd: i32| kd == 1 || kd == 2;
                let along = (ka == 3 && end(kb)) || (end(ka) && kb == 3);
                let pair = (ka == 2 && kb == 1) || (ka == 1 && kb == 2);
                if ka == 3 && kb == 3 {
                    if was {
                        break;
                    }
                    continue;
                } else if along {
                    if !pending {
                        if end(ka) {
                            pend_d = step(a);
                        }
                        if end(kb) {
                            pend_d = step(b);
                        }
                        inside = false;
                        pend_inside = was;
                        pending = true;
                        close = pend_inside;
                    } else {
                        let d = if end(ka) {
                            step(a)
                        } else if end(kb) {
                            step(b)
                        } else {
                            0.0
                        };
                        if (pend_d - 0.0).abs() < 1e-11 || (d - 0.0).abs() < 1e-11 {
                            degenerate = true;
                        } else if (pend_d > 1e-11 && d > 1e-11) || (-1e-11 > pend_d && -1e-11 > d) {
                            if !pend_inside {
                                inside = true;
                                open = true;
                            }
                        } else {
                            if pend_inside {
                                inside = true;
                            }
                            open = pend_inside;
                        }
                        pending = false;
                        if degenerate {
                            break;
                        }
                    }
                } else if pair {
                    let (da, db) = (step(a), step(b));
                    if (da - 0.0).abs() < 1e-11 || (db - 0.0).abs() < 1e-11 {
                        degenerate = true;
                    }
                    if (da > RESNOR && db > RESNOR) || (-RESNOR > da && -RESNOR > db) {
                        close = was;
                        open = !was;
                        inside = !was;
                    } else if was {
                        close = true;
                        open = true;
                    }
                    if degenerate {
                        break;
                    }
                } else if ka == 0 && kb == 0 {
                    close = was;
                    open = was;
                } else {
                    break;
                }
            }
            n if n > 2 => break,
            _ => continue,
        }
        if close {
            let span = at - start;
            if *dist + 1e-11 < span {
                found = true;
                *dist = span;
                let mid = (at + start) * 0.5;
                *point = if along_u { [c, mid] } else { [mid, c] };
            }
        }
        if open {
            start = *at;
        }
    }
    found
}

/// The fit resolution.
pub const RESFIT: f64 = 1e-3;

/// A point well inside the ring: the middle of the longest inside stretch along iso lines
/// spread evenly across the ring's box (3 lines, or 10 for a self-intersecting ring), along
/// u lines when `along_u`, else along v lines. The stretch's length goes in `dist`.
///
/// Along v lines the result fails under `resabs`, or for a self-intersecting ring under
/// `resfit` and a hundredth of the box's u size. Along u lines a stretch of a tenth of the
/// box's v size is taken at once; otherwise v lines are tried too and their point taken
/// unless the u lines' stretch was good (at least `resabs`, and `resfit` or a hundredth of
/// the v size) and no shorter. `dist` is always the u lines' length then.
pub fn find_root_point(
    frame: &PsFrame,
    ring: &mut [PsLoc],
    self_intersecting: bool,
    along_u: bool,
    root: &mut [f64; 2],
    dist_out: Option<&mut f64>,
) -> bool {
    let (mut minu, mut maxu, mut minv, mut maxv) = (f64::MAX, -f64::MAX, f64::MAX, -f64::MAX);
    for p in ring.iter() {
        let (u, v) = (p.uv[0], p.uv[1]);
        minu = if minu <= u { minu } else { u };
        maxu = if u <= maxu { maxu } else { u };
        minv = if minv <= v { minv } else { v };
        maxv = if v <= maxv { maxv } else { v };
    }
    let du = maxu - minu;
    let dv = maxv - minv;
    let n = if self_intersecting { 11 } else { 4 };
    let mut dist = 0.0;
    let mut p = [0.0; 2];
    let result;
    if !along_u {
        for i in 1..n {
            let c = f64::from(i) * (dv / f64::from(n)) + minv;
            find_interior_point_on_ray(frame, ring, false, c, &mut p, &mut dist);
        }
        if frame.tol > dist
            || (RESFIT > dist && du * 0.01 > dist && (self_intersecting || frame.tol > dist))
        {
            return false;
        }
        result = p;
    } else {
        for i in 1..n {
            let c = f64::from(i) * (du / f64::from(n)) + minu;
            find_interior_point_on_ray(frame, ring, true, c, &mut p, &mut dist);
        }
        let ok = !(frame.tol > dist || (RESFIT > dist && dv * 0.01 > dist));
        if ok && dv * 0.1 <= dist {
            result = p;
        } else {
            let mut dist2 = 0.0;
            let mut p2 = [0.0; 2];
            if find_root_point(
                frame,
                ring,
                self_intersecting,
                false,
                &mut p2,
                Some(&mut dist2),
            ) {
                result = if ok && dist2 <= dist { p } else { p2 };
            } else if ok {
                result = p;
            } else {
                return false;
            }
        }
    }
    if let Some(d) = dist_out {
        *d = dist;
    }
    *root = result;
    true
}

/// The polygon's own state beside its ring: the winding number once found (0 until then),
/// the step it was sampled at and whether its ring crosses itself.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PsState {
    /// The winding number once found (0 until then).
    pub winding: f64,
    /// The step the ring was sampled at.
    pub sample_tol: f64,
    /// The ring crosses itself.
    pub self_intersecting: bool,
    /// The loop type once found (0 until then).
    pub loop_type: i32,
    /// The crossings of the v and u seam lines found with it.
    pub crossings: [i32; 2],
    /// The loop has no real edge.
    pub degenerate: bool,
    /// How many singular points the loop runs through.
    pub sing_count: i32,
}

fn uv_vec(a: [f64; 2], b: [f64; 2]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], 0.0]
}

/// The total turn of the direction from a root point inside the ring to each point in turn,
/// the ring made continuous meanwhile. False when the ring has under two points, no root
/// point is found, or the turn passes 3π.
pub fn winding_angle(frame: &PsFrame, state: &PsState, ring: &mut [PsLoc], w: &mut f64) -> bool {
    *w = 0.0;
    let n = ring.len();
    if n < 2 {
        return false;
    }
    let mut cur = [0.0; 3];
    frame.adjust_ring(ring, true);
    let mut r = [0.0; 2];
    if !find_root_point(frame, ring, state.self_intersecting, true, &mut r, None) {
        frame.adjust_ring(ring, false);
        return false;
    }
    let mut prev = normalise(uv_vec(ring[0].uv, r));
    for i in 0..n {
        let d = uv_vec(ring[(i + 1) % n].uv, r);
        if !is_zero(d, 1e-11) {
            cur = normalise(d);
            *w += turn_angle(prev, cur, 1e-11);
            prev = cur;
        }
    }
    *w += turn_angle(prev, cur, 1e-11);
    frame.adjust_ring(ring, false);
    w.abs() <= 9.42477796076938
}

/// The ring's winding number as a turn in radians, kept in `state` once found. Without
/// `from` and `to` the turn about a root point is taken when it is within π/100 of a whole
/// turn. Otherwise the ring is started at `from` and the turns of its edges summed up to
/// `to` (both the start when not given), skipping edges shorter than a tolerance: `resabs`
/// (ten times that for a coarsely sampled ring), or half the longest edge when no edge is
/// longer than it. An edge along an iso line, a half-turn, or a turn past π after a skipped
/// edge, or a total of at most π, gives way to the turn about the middle of the ring's box,
/// nudged off it by a fraction of `resfit`.
pub fn winding_number(
    frame: &PsFrame,
    state: &mut PsState,
    ring: &mut [PsLoc],
    from: Option<usize>,
    to: Option<usize>,
) -> f64 {
    let pi = std::f64::consts::PI;
    if frame.tol <= (state.winding - 0.0).abs() {
        return state.winding;
    }
    let n = ring.len();
    if from.is_none() && to.is_none() {
        let mut w = 0.0;
        if winding_angle(frame, state, ring, &mut w) && 0.0314159 > (w.abs() - 2.0 * pi).abs() {
            state.winding = w;
            return w;
        }
    }
    if n == 0 {
        return state.winding;
    }
    let p1 = from.unwrap_or(0);
    let p2 = to.unwrap_or(0);
    if (p1 + 1) % n == p2 {
        return state.winding;
    }
    let mut tol = frame.tol;
    if state.sample_tol > RESFIT + 1e-11 {
        tol *= 10.0;
    }
    ring.rotate_left(p1);
    let p2 = (p2 + n - p1) % n;
    let next = |i: usize| (i + 1) % n;
    let tt = tol * tol;
    let mut exceeded = false;
    let mut max = 0.0f64;
    let mut i = 0;
    loop {
        let e = len_sq(uv_vec(ring[next(next(i))].uv, ring[next(i)].uv));
        if e > tt {
            exceeded = true;
        }
        if i == 0 || e > max {
            max = e;
        }
        i = next(i);
        if exceeded || i == 0 {
            break;
        }
    }
    if !exceeded {
        tol = max.sqrt() * 0.5;
    }
    frame.adjust_ring(ring, true);
    let mut prev = normalise(uv_vec(ring[1 % n].uv, ring[0].uv));
    let (mut minu, mut maxu, mut minv, mut maxv) = (f64::MAX, -f64::MAX, f64::MAX, -f64::MAX);
    for p in ring.iter() {
        minu = if p.uv[0] < minu { p.uv[0] } else { minu };
        maxu = if p.uv[0] > maxu { p.uv[0] } else { maxu };
        minv = if p.uv[1] < minv { p.uv[1] } else { minv };
        maxv = if p.uv[1] > maxv { p.uv[1] } else { maxv };
    }
    state.winding = 0.0;
    let mut cur = [0.0; 3];
    let mut flag = false;
    let mut skip = false;
    let mut i = 0;
    loop {
        let m = next(i);
        let d = uv_vec(ring[next(m)].uv, ring[m].uv);
        if is_zero(d, tol) {
            skip = true;
        } else {
            cur = normalise(d);
            let kind = ring[m].kind;
            if kind == 3 || kind == 4 {
                flag = true;
                break;
            }
            let a = turn_angle_of_kind(prev, cur, true, kind, 0.0, Some(&mut flag));
            if skip && a.abs() > 3.1405926535897932 {
                flag = true;
                break;
            }
            if flag {
                break;
            }
            state.winding += a;
            prev = cur;
            skip = false;
        }
        i = m;
        if i == p2 {
            break;
        }
    }
    state.winding += turn_angle_of_kind(prev, cur, true, ring[i].kind, 0.0, Some(&mut flag));
    if flag || state.winding.abs() <= pi {
        let c = [
            (maxu + minu) * 0.5 + RESFIT * 0.33,
            (maxv + minv) * 0.5 - RESFIT * 0.17,
        ];
        let mut prev = normalise(uv_vec(ring[0].uv, c));
        state.winding = 0.0;
        let mut i = 0;
        loop {
            let m = next(i);
            let d = uv_vec(ring[m].uv, c);
            if !is_zero(d, tol) {
                cur = normalise(d);
                state.winding += turn_angle_of_kind(prev, cur, true, ring[m].kind, 0.0, None);
                prev = cur;
            }
            i = m;
            if i == 0 {
                break;
            }
        }
        state.winding += turn_angle_of_kind(prev, cur, true, ring[0].kind, 0.0, None);
    }
    frame.adjust_ring(ring, false);
    state.winding
}

/// The ring's crossings with the iso line a little over a quarter (0.27) of the way along
/// the range of parameter `k`, the ring made continuous meanwhile.
pub fn seam_intersect(frame: &PsFrame, ring: &mut [PsLoc], k: usize) -> Vec<PsIntersect> {
    let r = if k == 0 { frame.u_range } else { frame.v_range };
    let c = r.length() * 0.27 + r.lo;
    iso_intersect(frame, ring, k, c, false, true)
}

/// Whether a loop that goes round two singular points is always taken to bound the face
/// from outside (the kernel's option, on unless changed).
pub const TWO_SING_LOOP_ALWAYS_PERIPHERY: bool = true;

/// How many times the ring crosses the seam line of parameter `k`: crossings inside an
/// edge and at either end, except an edge end followed by the next edge's start going the
/// same way, which counts once.
fn seam_crossings(frame: &PsFrame, ring: &mut [PsLoc], k: usize) -> i32 {
    let xs = seam_intersect(frame, ring, k);
    let n = xs.len();
    let mut count = 0;
    for i in 0..n {
        let x = &xs[i];
        let nx = &xs[(i + 1) % n];
        let counted = match x.kind {
            1 => {
                if nx.kind == 2 {
                    let t = frame.tol;
                    (x.d[k] <= t || nx.d[k] <= t) && (-t <= x.d[k] || -t <= nx.d[k])
                } else {
                    true
                }
            }
            0 | 2 => true,
            _ => false,
        };
        if counted {
            count += 1;
        }
    }
    count
}

/// The loop's type: 1 bounds the face from outside, 2 a hole, 4, 5 and 6 go round the
/// surface across the v seam line, the u seam line and both (crossing counts kept), 0
/// unknown. Kept once found. A loop without real edges is 0, or on a torus 4 when it sits
/// on a singularity (`torus_singular`) and 2 otherwise. A loop crossing a seam line an odd
/// number of times goes round the surface; otherwise the winding number decides, a
/// self-intersecting ring's area having to agree. `by_area` first (or, for `area_if_open`,
/// when the winding number does not decide) takes the sign of the ring's area. A loop
/// through two singular points of a periodic surface bounds the face from outside.
pub fn get_type(
    frame: &PsFrame,
    state: &mut PsState,
    ring: &mut [PsLoc],
    torus_singular: Option<bool>,
    area_if_open: bool,
    by_area: bool,
) -> (i32, [i32; 2]) {
    if state.loop_type != 0 {
        return (state.loop_type, state.crossings);
    }
    if state.degenerate {
        return (
            match torus_singular {
                Some(true) => 4,
                Some(false) => 2,
                None => 0,
            },
            state.crossings,
        );
    }
    let periodic = frame.periodic_u || frame.periodic_v;
    if frame.closed_u || frame.closed_v {
        let nv = if frame.closed_v {
            seam_crossings(frame, ring, 1)
        } else {
            0
        };
        let nu = if frame.closed_u {
            seam_crossings(frame, ring, 0)
        } else {
            0
        };
        let sep = match (nu % 2 == 1, nv % 2 == 1) {
            (true, true) => 3,
            (true, false) => 2,
            (false, true) => 1,
            (false, false) => 0,
        };
        if sep != 0 {
            if state.sing_count == 2 && (TWO_SING_LOOP_ALWAYS_PERIPHERY || periodic) {
                state.loop_type = 1;
                return (1, state.crossings);
            }
            match sep {
                1 => {
                    state.crossings[0] = nv;
                    state.loop_type = 4;
                }
                2 => {
                    state.crossings[1] = nu;
                    state.loop_type = 5;
                }
                _ => {
                    state.crossings = [nv, nu];
                    state.loop_type = 6;
                }
            }
            return (state.loop_type, state.crossings);
        }
    }
    if by_area {
        let a = area_of_polygon(frame, ring, true);
        if 1e-11 <= a.abs() {
            state.loop_type = if 0.0 <= a { 1 } else { 2 };
            return (state.loop_type, state.crossings);
        }
        state.loop_type = 0;
    }
    let w = winding_number(frame, state, ring, None, None);
    if std::f64::consts::PI <= w.abs() {
        state.loop_type = if w < 0.0 { 2 } else { 1 };
        if state.self_intersecting {
            let a = area_of_polygon(frame, ring, true);
            if (state.loop_type == 1 && a < 1e-11) || (state.loop_type == 2 && 1e-11 < a) {
                state.loop_type = 0;
            }
        }
    } else {
        state.loop_type = 0;
        if area_if_open {
            let a = area_of_polygon(frame, ring, true);
            if 1e-11 <= a.abs() {
                state.loop_type = if !state.self_intersecting || RESFIT * RESFIT <= a.abs() {
                    if 0.0 <= a { 1 } else { 2 }
                } else {
                    0
                };
            }
        }
    }
    if state.sing_count == 2 && state.loop_type != 1 && (TWO_SING_LOOP_ALWAYS_PERIPHERY || periodic)
    {
        state.loop_type = 1;
    }
    (state.loop_type, state.crossings)
}

/// The unit direction of a parameter step, zero below `resnor`.
fn par_dir(d: [f64; 2]) -> [f64; 2] {
    let l = (d[0] * d[0] + d[1] * d[1]).sqrt();
    if l < RESNOR {
        [0.0; 2]
    } else {
        [d[0] / l, d[1] / l]
    }
}

/// Whether two finite ranges come within `tol` of overlapping (strictly).
fn intervals_clash(a: &Interval, b: &Interval, tol: f64) -> bool {
    let below = |x: f64, y: f64| matches!(x.partial_cmp(&y), Some(Less | Equal));
    if a.lo < b.lo {
        !below(tol + a.hi, b.lo)
    } else {
        !below(tol + b.hi, a.lo)
    }
}

/// Whether `c` and `d` lie strictly on opposite sides of the line through `p` along `dir`,
/// or either lies within `tol` of it.
fn straddles(p: [f64; 2], dir: [f64; 2], c: [f64; 2], d: [f64; 2], tol: f64) -> bool {
    let sc = (c[1] - p[1]) * dir[0] + (c[0] - p[0]) * -dir[1];
    if tol <= sc.abs() {
        let sd = (d[1] - p[1]) * dir[0] + (d[0] - p[0]) * -dir[1];
        if tol <= sd.abs() {
            return sd * sc < 0.0;
        }
    }
    true
}

/// Whether the segments `p`–`q` (along `dp`) and `a`–`b` (along `da`) meet within `tol`;
/// parallel ones when on one line with overlapping spans (to `resabs`).
fn int_segment_segment(
    p: [f64; 2],
    q: [f64; 2],
    dp: [f64; 2],
    a: [f64; 2],
    b: [f64; 2],
    da: [f64; 2],
    tol: f64,
) -> bool {
    if tol <= (dp[0] * da[1] - dp[1] * da[0]).abs() {
        straddles(p, dp, a, b, tol) && straddles(a, da, p, q, tol)
    } else if (-dp[1] * (a[0] - p[0]) + (a[1] - p[1]) * dp[0]).abs() < tol {
        let s = Interval::new(
            (a[0] - p[0]) * dp[0] + (a[1] - p[1]) * dp[1],
            (b[1] - p[1]) * dp[1] + (b[0] - p[0]) * dp[0],
        );
        let t = Interval::new(0.0, (q[1] - p[1]) * dp[1] + (q[0] - p[0]) * dp[0]);
        intervals_clash(&s, &t, RESABS)
    } else {
        false
    }
}

/// Whether two parameter points agree within `resnor`.
fn same_within_resnor(a: [f64; 2], b: [f64; 2]) -> bool {
    let du = a[0] - b[0];
    let dv = a[1] - b[1];
    (-RESNOR..=RESNOR).contains(&du)
        && (-RESNOR..=RESNOR).contains(&dv)
        && dv * dv + du * du <= RESNOR * RESNOR
}

/// Whether two points agree within `1e-11` in each parameter (strictly).
fn same_within_1e11(a: [f64; 2], b: [f64; 2]) -> bool {
    (a[0] - b[0]).abs() < 1e-11 && (a[1] - b[1]).abs() < 1e-11
}

/// Whether the ring crosses itself: each edge is tested against the later-listed edges
/// sharing an eighth-by-eighth cell of the ring's box with it, skipping its neighbours,
/// edges back to its start, and (on a periodic surface) edges that are a point in the
/// surface's range. The ring is made continuous first when `adjust`, and taken back after
/// (except for a ring of under three points).
pub fn self_intersects(frame: &PsFrame, ring: &mut [PsLoc], adjust: bool) -> bool {
    if adjust {
        frame.adjust_ring(ring, true);
    }
    let n = ring.len();
    if n < 3 {
        return false;
    }
    let next = |i: usize| (i + 1) % n;
    let (mut minu, mut maxu, mut minv, mut maxv) = (f64::MAX, -f64::MAX, f64::MAX, -f64::MAX);
    for p in ring.iter() {
        let (u, v) = (p.uv[0], p.uv[1]);
        minu = if minu <= u { minu } else { u };
        maxu = if u <= maxu { maxu } else { u };
        minv = if minv <= v { minv } else { v };
        maxv = if v <= maxv { maxv } else { v };
    }
    let su = (maxu - minu) * 0.125;
    let sv = (maxv - minv) * 0.125;
    struct Cell {
        b: [f64; 4],
        segs: Vec<(usize, usize, Interval, Interval)>,
    }
    let mut cells = Vec::with_capacity(64);
    for i in 0..8 {
        for j in 0..8 {
            cells.push(Cell {
                b: [
                    f64::from(i) * su + minu,
                    f64::from(i + 1) * su + minu,
                    f64::from(j) * sv + minv,
                    f64::from(j + 1) * sv + minv,
                ],
                segs: Vec::new(),
            });
        }
    }
    let meets = |b: &[f64; 4], ui: &Interval, vi: &Interval| {
        b[0] - 1e-11 < ui.hi && ui.lo < b[1] + 1e-11 && b[2] - 1e-11 < vi.hi && vi.lo < b[3] + 1e-11
    };
    for i in 0..n {
        let j = next(i);
        let ui = Interval::new(ring[i].uv[0], ring[j].uv[0]);
        let vi = Interval::new(ring[i].uv[1], ring[j].uv[1]);
        for c in cells.iter_mut() {
            if meets(&c.b, &ui, &vi) {
                c.segs.push((i, j, ui, vi));
            }
        }
    }
    let periodic = frame.periodic_u || frame.periodic_v;
    let mut found = false;
    'outer: for p in 0..n {
        let q = next(p);
        let r = next(q);
        let (pp, qq, rr) = (ring[p].uv, ring[q].uv, ring[r].uv);
        let dp = par_dir([qq[0] - pp[0], qq[1] - pp[1]]);
        let ui = Interval::new(pp[0], qq[0]);
        let vi = Interval::new(pp[1], qq[1]);
        if same_within_resnor(pp, qq) {
            continue;
        }
        if periodic && same_within_resnor(frame.adjust_for_period(pp), frame.adjust_for_period(qq))
        {
            continue;
        }
        for c in &cells {
            if !meets(&c.b, &ui, &vi) {
                continue;
            }
            for &(a, b, eu, ev) in &c.segs {
                if a == p || a == q {
                    if a != r {
                        continue;
                    }
                    if same_within_1e11(qq, rr) {
                        continue;
                    }
                } else if a == r && same_within_1e11(qq, rr) {
                    continue;
                }
                let bn = next(b);
                if b == p || (bn == p && same_within_1e11(ring[b].uv, ring[bn].uv)) {
                    break;
                }
                let (aa, bb) = (ring[a].uv, ring[b].uv);
                if periodic
                    && same_within_resnor(frame.adjust_for_period(aa), frame.adjust_for_period(bb))
                {
                    break;
                }
                if intervals_clash(&ui, &eu, 1e-11) && intervals_clash(&vi, &ev, 1e-11) {
                    let da = par_dir([bb[0] - aa[0], bb[1] - aa[1]]);
                    if int_segment_segment(pp, qq, dp, aa, bb, da, 1e-11) {
                        found = true;
                        break 'outer;
                    }
                }
            }
        }
    }
    if adjust {
        frame.adjust_ring(ring, false);
    }
    found
}

/// How far the point `m` sampled between ring points `a` and `b` lies off the chord from `a`
/// to `b`, after moving `b` and `m` by periods to lie by `a` in closed directions: 0 when `m`
/// is at either end, infinite when the chord goes the long way round past `m` or `m` lies
/// behind `a` or beyond `b`. A point taken back down a period in v moves its u up a period
/// instead, as the kernel does.
pub fn deviation(frame: &PsFrame, m: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (mut m, mut b) = (m, b);
    let tol = frame.tol;
    if ((m[0] - a[0]).abs() < tol && (m[1] - a[1]).abs() < tol)
        || ((m[0] - b[0]).abs() < tol && (m[1] - b[1]).abs() < tol)
    {
        return 0.0;
    }
    if frame.closed_u {
        let l = frame.u_range.length();
        let h = l * 0.5 - tol;
        let d = b[0] - a[0];
        if d.abs() > h {
            if (d < 0.0 && b[0] < m[0] && m[0] < a[0]) || (d > 0.0 && a[0] < m[0] && m[0] < b[0]) {
                return f64::INFINITY;
            }
            b[0] += if d < 0.0 { l } else { -l };
        }
        let e = m[0] - a[0];
        if e.abs() > h {
            m[0] += if e < 0.0 { l } else { -l };
        }
    }
    if frame.closed_v {
        let l = frame.v_range.length();
        let h = l * 0.5 - tol;
        let d = b[1] - a[1];
        if d.abs() > h {
            if (d < 0.0 && m[1] < a[1] && b[1] < m[1]) || (d > 0.0 && a[1] < m[1] && m[1] < b[1]) {
                return f64::INFINITY;
            }
            b[1] += if d < 0.0 { l } else { -l };
        }
        let e = m[1] - a[1];
        if h < e.abs() {
            if e >= 0.0 {
                m[1] -= l;
            } else {
                m[0] += l;
            }
        }
    }
    let du = m[0] - a[0];
    let dv = m[1] - a[1];
    let bu = b[0] - a[0];
    let bv = b[1] - a[1];
    if bv * dv + bu * du < -1e-11 || bv * bv + bu * bu < dv * dv + du * du {
        return f64::INFINITY;
    }
    let mut nx = a[0] - b[0];
    let mut ny = b[1] - a[1];
    let l = (nx * nx + ny * ny).sqrt();
    if 1e-11 < l {
        ny /= l;
        nx /= l;
    }
    (dv * nx + du * ny).abs()
}

/// Whether a parameter step of `gap` is too small to split, against the edge's fine step
/// and the ring's sample tolerance: under `resnor`; or under the fine step and under
/// `resabs`, under a hundredth of the fine step, or between points `p` and `q` no more than
/// five sample tolerances apart.
pub fn param_gap_too_small(gap: f64, fine: f64, p: [f64; 2], q: [f64; 2], sample_tol: f64) -> bool {
    if gap < RESNOR {
        return true;
    }
    if gap < fine {
        if gap < RESABS || gap < fine / 100.0 {
            return true;
        }
        let du = p[0] - q[0];
        let dv = p[1] - q[1];
        return (dv * dv + du * du).sqrt() <= sample_tol * 5.0;
    }
    false
}

/// Whether the middle sample `m` between `a` and `b` jumps across the range of a closed
/// direction `r`: the ends on one side of the middle of the range and the sample on the
/// other, one of them away from the range's end by a twentieth of the range.
pub fn jumps(r: &Interval, a: f64, m: f64, b: f64) -> bool {
    let l = r.length();
    let e = l / 20.0;
    let mid = r.mid_pt();
    let (mut a, mut m, mut b) = (a, m, b);
    for x in [&mut a, &mut m, &mut b] {
        let _ = map_into_range(r.lo, r.hi, x, l, MapSetting::HiOpen);
    }
    if a < mid - 1e-11 && b < mid - 1e-11 && mid + 1e-11 < m {
        r.lo + e <= a || r.lo + e <= b || m <= r.hi - e
    } else if mid + 1e-11 < a && mid + 1e-11 < b && m < mid - 1e-11 {
        a <= r.hi - e || b <= r.hi - e || r.lo + e <= m
    } else {
        false
    }
}

/// Whether two parameter points agree within `tol` in each direction, or differ by a period
/// (`pu`, `pv`) within it.
pub fn same_mod_period(a: [f64; 2], b: [f64; 2], pu: f64, pv: f64, tol: f64) -> bool {
    let du = (a[0] - b[0]).abs();
    if tol < du && tol < (du - pu).abs() {
        return false;
    }
    let dv = (a[1] - b[1]).abs();
    if tol < dv {
        return (dv - pv).abs() <= tol;
    }
    true
}

/// Where the lines `p1 + s·d1` and `p2 + t·d2` come closest, as `(s, t)`; both 0 when the
/// lines are parallel to `resnor`.
pub fn int_2_lines_3d(p1: [f64; 3], d1: [f64; 3], p2: [f64; 3], d2: [f64; 3]) -> (f64, f64) {
    let w = [p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]];
    let a = d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2];
    let b = d2[0] * d1[0] + d2[1] * d1[1] + d2[2] * d1[2];
    let c = d2[0] * d2[0] + d2[1] * d2[1] + d2[2] * d2[2];
    let den = b * b - c * a;
    if RESNOR <= den.abs() {
        let w2 = w[0] * d2[0] + w[1] * d2[1] + w[2] * d2[2];
        let w1 = w[0] * d1[0] + w[1] * d1[1] + w[2] * d1[2];
        let w2b = w[1] * d2[1] + w[0] * d2[0] + w[2] * d2[2];
        ((w2 * b - w1 * c) / den, (w2b * a - w1 * b) / den)
    } else {
        (0.0, 0.0)
    }
}

/// Inserts the points the kernel puts between `from` and `to` across a closed direction:
/// as many evenly spaced points as half periods the step spans (to `resabs`), the ring made
/// continuous meanwhile. Returns the index of the last point inserted, or `from`.
pub fn add_virtual_edge(
    frame: &PsFrame,
    ring: &mut Vec<PsLoc>,
    pu: f64,
    pv: f64,
    from: usize,
    to: usize,
) -> usize {
    frame.adjust_ring(ring, true);
    let tol = frame.tol;
    let (f, t) = (ring[from].uv, ring[to].uv);
    let mut k = 0i32;
    if 0.0 < pu {
        let d = (f[0] - t[0]).abs();
        if pu * 0.5 - tol <= d {
            k = 1 - ((d * -2.0) / pu) as i32;
        }
    }
    if 0.0 < pv {
        let d = (f[1] - t[1]).abs();
        if pv * 0.5 - tol <= d {
            let kv = 1 - ((d * -2.0) / pv) as i32;
            if k < kv {
                k = kv;
            }
        }
    }
    let mut last = from;
    if 0 < k {
        let n = f64::from(k + 1);
        for _ in 0..k {
            let p = ring[last].uv;
            let node = PsLoc {
                uv: [(t[0] - f[0]) / n + p[0], (t[1] - f[1]) / n + p[1]],
                t: 0.0,
                kind: 0,
            };
            ring.insert(last + 1, node);
            last += 1;
        }
    }
    frame.adjust_ring(ring, false);
    last
}
#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> PsFrame {
        PsFrame {
            closed_u: false,
            closed_v: true,
            periodic_u: false,
            periodic_v: true,
            u_range: Interval::new(0.0, 1.0),
            v_range: Interval::new(-std::f64::consts::PI, std::f64::consts::PI),
            tol: RESABS,
        }
    }

    fn loc(u: f64, v: f64) -> PsLoc {
        PsLoc {
            uv: [u, v],
            t: 0.0,
            kind: 0,
        }
    }

    #[test]
    fn square_area_is_signed() {
        let f = frame();
        let mut ring = vec![loc(0.0, 0.0), loc(1.0, 0.0), loc(1.0, 1.0), loc(0.0, 1.0)];
        assert_eq!(area_of_polygon(&f, &mut ring, true), 1.0);
        ring.reverse();
        assert_eq!(area_of_polygon(&f, &mut ring, true), -1.0);
    }

    #[test]
    fn top_of_a_closed_range_goes_down_a_period() {
        let f = frame();
        let mut uv = [0.5, std::f64::consts::PI];
        f.adjust_closed_param(&mut uv);
        assert_eq!(uv[1], -std::f64::consts::PI);
    }

    #[test]
    fn ring_is_made_continuous_across_the_seam() {
        let f = frame();
        let mut ring = vec![loc(0.0, 3.0), loc(0.0, -3.0)];
        f.adjust_ring(&mut ring, true);
        assert!((ring[1].uv[1] - (std::f64::consts::TAU - 3.0)).abs() < 1e-12);
        f.adjust_ring(&mut ring, false);
        assert!((ring[1].uv[1] + 3.0).abs() < 1e-12);
    }

    #[test]
    fn iso_line_crosses_the_ring_edges_but_not_the_closing_one() {
        let f = frame();
        let mut ring = vec![loc(0.0, 0.0), loc(1.0, 0.0), loc(1.0, 1.0), loc(0.0, 1.0)];
        let x = iso_intersect(&f, &mut ring, 0, 0.5, true, false);
        assert_eq!(x.len(), 2);
        assert_eq!((x[0].uv, x[0].kind), ([0.5, 0.0], 0));
        assert_eq!((x[1].uv, x[1].kind), ([0.5, 1.0], 0));
        let y = iso_intersect(&f, &mut ring, 0, 1.0, true, false);
        assert_eq!(
            y.iter().map(|i| i.kind).collect::<Vec<_>>(),
            vec![1, 3, 3, 2]
        );
    }

    #[test]
    fn interior_point_is_the_middle_of_the_longest_inside_stretch() {
        let f = frame();
        let mut ring = vec![
            loc(0.0, 0.0),
            loc(1.0, 0.0),
            loc(1.0, 1.0),
            loc(0.0, 1.0),
            loc(0.0, 0.0),
        ];
        let (mut p, mut d) = ([0.0; 2], 0.0);
        assert!(find_interior_point_on_ray(
            &f, &mut ring, false, 0.25, &mut p, &mut d
        ));
        assert_eq!((p, d), ([0.5, 0.25], 1.0));
        assert!(!find_interior_point_on_ray(
            &f, &mut ring, true, 0.5, &mut p, &mut d
        ));
    }

    #[test]
    fn root_point_is_on_the_first_of_the_longest_u_lines() {
        let f = frame();
        let mut ring = vec![
            loc(0.0, 0.0),
            loc(1.0, 0.0),
            loc(1.0, 1.0),
            loc(0.0, 1.0),
            loc(0.0, 0.0),
        ];
        let (mut r, mut d) = ([0.0; 2], 0.0);
        assert!(find_root_point(
            &f,
            &mut ring,
            false,
            true,
            &mut r,
            Some(&mut d)
        ));
        assert_eq!((r, d), ([0.25, 0.5], 1.0));
    }

    #[test]
    fn winding_number_is_a_signed_whole_turn() {
        let f = frame();
        let mut ring = vec![
            loc(0.0, 0.0),
            loc(1.0, 0.0),
            loc(1.0, 1.0),
            loc(0.0, 1.0),
            loc(0.0, 0.0),
        ];
        let mut s = PsState::default();
        let w = winding_number(&f, &mut s, &mut ring, None, None);
        assert!((w - std::f64::consts::TAU).abs() < 1e-6, "{w}");
        ring.reverse();
        let mut s = PsState::default();
        let w = winding_number(&f, &mut s, &mut ring, None, None);
        assert!((w + std::f64::consts::TAU).abs() < 1e-6, "{w}");
        let mut s = PsState::default();
        let w = winding_number(&f, &mut s, &mut ring, Some(0), Some(0));
        assert!((w + std::f64::consts::TAU).abs() < 1e-6, "{w}");
    }

    #[test]
    fn loop_types_from_seam_crossings_and_winding() {
        let f = frame();
        let mut round = vec![
            loc(0.2, -3.0),
            loc(0.2, -1.0),
            loc(0.2, 1.0),
            loc(0.2, 3.0),
            loc(0.2, -3.0),
        ];
        let mut s = PsState::default();
        assert_eq!(
            get_type(&f, &mut s, &mut round, None, false, false),
            (4, [1, 0])
        );
        let mut square = vec![
            loc(0.25, 0.0),
            loc(0.75, 0.0),
            loc(0.75, 0.5),
            loc(0.25, 0.5),
            loc(0.25, 0.0),
        ];
        let mut s = PsState::default();
        assert_eq!(get_type(&f, &mut s, &mut square, None, false, false).0, 1);
        square.reverse();
        let mut s = PsState::default();
        assert_eq!(get_type(&f, &mut s, &mut square, None, false, false).0, 2);
    }

    #[test]
    fn a_bow_tie_crosses_itself_and_a_square_does_not() {
        let f = frame();
        let mut square = vec![loc(0.0, 0.0), loc(1.0, 0.0), loc(1.0, 1.0), loc(0.0, 1.0)];
        assert!(!self_intersects(&f, &mut square, true));
        let mut bow = vec![loc(0.0, 0.0), loc(1.0, 1.0), loc(1.0, 0.0), loc(0.0, 1.0)];
        assert!(self_intersects(&f, &mut bow, true));
    }

    #[test]
    fn deviation_is_the_distance_off_the_chord() {
        let f = frame();
        assert_eq!(deviation(&f, [0.5, 0.0], [0.0, 0.0], [1.0, 0.0]), 0.0);
        assert!((deviation(&f, [0.5, 0.1], [0.0, 0.0], [1.0, 0.0]) - 0.1).abs() < 1e-15);
        assert_eq!(
            deviation(&f, [1.5, 0.0], [0.0, 0.0], [1.0, 0.0]),
            f64::INFINITY
        );
    }

    #[test]
    fn a_virtual_edge_splits_a_long_step() {
        let f = frame();
        let mut ring = vec![loc(0.0, 0.0), loc(0.9, 0.0)];
        let last = add_virtual_edge(&f, &mut ring, 1.0, 0.0, 0, 1);
        assert_eq!(last, 2);
        assert_eq!(ring.len(), 4);
        assert!((ring[1].uv[0] - 0.3).abs() < 1e-15 && (ring[2].uv[0] - 0.6).abs() < 1e-15);
    }
}
