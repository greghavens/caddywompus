//! Offsetting an outline outward by half a gap, joining the offset steps where they meet.

use super::super::math::atan2f;
use super::super::prims::dist_to_line;
use super::inter::{equal_within, unit_dir};
use super::{CONSTS, Engine, Ptr};

/// Tolerance of the full-turn test on arc angles.
const TURN_TOL: f32 = 0.01;

/// The angle swept about (`cx`, `cy`) from (`ax`, `ay`) to (`bx`, `by`), counter-clockwise
/// when `dir` is positive and clockwise otherwise, in `(0, 2π]`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn arc_sweep(
    ax: f32,
    ay: f32,
    bx: f32,
    by: f32,
    cx: f32,
    cy: f32,
    dir: i32,
    two_pi: f32,
) -> f32 {
    let (px, py) = (ax - cx, ay - cy);
    let (qx, qy) = (bx - cx, by - cy);
    let a = if dir > 0 {
        atan2f(py * qx - px * qy, py * qy + px * qx)
    } else {
        atan2f(px * qy - py * qx, py * qy + qx * px)
    };
    if 0.0 >= a { a + two_pi } else { a }
}

/// Where the circle about (`ax`, `ay`) of radius `ra` meets the one about (`bx`, `by`) of
/// radius `rb`: the two points as `([x0, x1], [y0, y1])`, or none when they miss by more
/// than `tol`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn circles_meet(
    ax: f32,
    ay: f32,
    ra: f32,
    bx: f32,
    by: f32,
    rb: f32,
    tol: f32,
) -> Option<([f32; 2], [f32; 2])> {
    let dx = bx - ax;
    let dy = by - ay;
    let d2 = dx * dx + dy * dy;
    let d = d2.sqrt();
    if d > (ra + rb) + tol || rb > (ra + tol) + d || ra > (tol + rb) + d {
        return None;
    }
    let ux = dx / d;
    let uy = dy / d;
    let r2 = ra * ra;
    let a = ((d2 + r2) - rb * rb) / (d + d);
    let h2 = r2 - a * a;
    let h = if 0.0 > h2 { 0.0 } else { h2.sqrt() };
    let px = ux * a + ax;
    let py = a * uy + ay;
    let sy = uy * h;
    let sx = h * ux;
    Some(([px - sy, px + sy], [py + sx, py - sx]))
}

/// Where the line through (`ox`, `oy`) along unit (`ux`, `uy`) meets the circle about
/// (`px`, `py`) of radius `r`: the two points as `([x0, x1], [y0, y1])`, or none when the
/// line passes farther than `r` plus `tol` from the centre.
#[allow(clippy::too_many_arguments)]
pub(crate) fn circle_ray(
    px: f32,
    py: f32,
    r: f32,
    ox: f32,
    oy: f32,
    ux: f32,
    uy: f32,
    tol: f32,
) -> Option<([f32; 2], [f32; 2])> {
    let d = (py - oy) * ux - (px - ox) * uy;
    if d.abs() > r + tol {
        return None;
    }
    let fx = uy * d + px;
    let fy = py - ux * d;
    let h2 = r * r - d * d;
    let h = if 0.0 > h2 { 0.0 } else { h2.sqrt() };
    let ax = ux * h;
    let ay = uy * h;
    Some(([fx - ax, ax + fx], [fy - ay, ay + fy]))
}

impl Engine {
    /// How far along (`*ux`, `*uy`) the line through the step `xs`/`ys` (two points) is
    /// met when travelling along (`*vx`, `*vy`), to `*out`: `*big` when the two directions
    /// run parallel and 0 when the step is shorter than the tolerance.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn ray_gauge(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        ux: Ptr,
        uy: Ptr,
        vx: Ptr,
        vy: Ptr,
        out: Ptr,
        big: Ptr,
    ) {
        let dx = self.f(xs + 4) - self.f(xs);
        let dy = self.f(ys + 4) - self.f(ys);
        let tol = self.f(CONSTS + 36);
        let v = if tol * tol > dx * dx + dy * dy {
            0.0
        } else {
            let a = self.f(ux);
            let b = self.f(uy);
            let den = b * self.f(vx) - a * self.f(vy);
            if tol > den.abs() {
                self.f(big)
            } else {
                (a * dy - b * dx) / den
            }
        };
        self.set_f(out, v);
    }

    /// Moves (`*x`, `*y`) by `*d` along (`*a`, `*b`).
    pub(crate) fn push_point(&mut self, x: Ptr, y: Ptr, d: Ptr, a: Ptr, b: Ptr) {
        let dv = self.f(d);
        let v = dv * self.f(a) + self.f(x);
        self.set_f(x, v);
        let v = dv * self.f(b) + self.f(y);
        self.set_f(y, v);
    }

    /// Drops the points of `xs`/`ys`/`kinds` (`*n` of them) that repeat the point kept
    /// before them, and the middle points of straight runs of plain points, keeping the
    /// count in `*n`.
    pub(crate) fn drop_repeats(&mut self, xs: Ptr, ys: Ptr, kinds: Ptr, n: Ptr) {
        let n0 = self.i(n);
        let tol = self.f(CONSTS + 36);
        let mut s: Ptr = 1;
        if n0 > 1 {
            let mut moved = false;
            for j in 2..=n0 as Ptr {
                let copy = 'decide: {
                    if equal_within(self.f(xs + 4 * (j - 1)), self.f(xs + 4 * (s - 1)), tol)
                        && equal_within(self.f(ys + 4 * (j - 1)), self.f(ys + 4 * (s - 1)), tol)
                    {
                        moved = true;
                        break 'decide None;
                    }
                    if s > 1
                        && self.h(kinds + 2 * (j - 1)) == 0
                        && self.h(kinds + 2 * (s - 1)) == 0
                        && self.h(kinds + 2 * (s - 2)) == 0
                    {
                        let d = dist_to_line(
                            (self.f(xs + 4 * (s - 2)), self.f(ys + 4 * (s - 2))),
                            (self.f(xs + 4 * (s - 1)), self.f(ys + 4 * (s - 1))),
                            (self.f(xs + 4 * (j - 1)), self.f(ys + 4 * (j - 1))),
                            tol,
                        );
                        if tol > d {
                            break 'decide Some(s);
                        }
                    }
                    s += 1;
                    if moved { Some(s) } else { None }
                };
                if let Some(t) = copy {
                    let v = self.f(xs + 4 * (j - 1));
                    self.set_f(xs + 4 * (t - 1), v);
                    let v = self.f(ys + 4 * (j - 1));
                    self.set_f(ys + 4 * (t - 1), v);
                    let v = self.h(kinds + 2 * (j - 1));
                    self.set_h(kinds + 2 * (t - 1), v);
                    moved = true;
                }
            }
        }
        self.set_i(n, s as i32);
    }

    /// Sets unit direction `ux`/`uy` and length `len` of the step from point `a` to point
    /// `b` of `xs`/`ys` (zero-based), turning the way `dir` says.
    #[allow(clippy::too_many_arguments)]
    fn step_dir(&mut self, xs: Ptr, ys: Ptr, a: Ptr, b: Ptr, dir: i32, ux: Ptr, uy: Ptr, len: Ptr) {
        let tol = self.f(CONSTS + 36);
        let (u, v, l) = unit_dir(
            self.f(xs + 4 * a),
            self.f(ys + 4 * a),
            self.f(xs + 4 * b),
            self.f(ys + 4 * b),
            dir,
            tol,
        );
        self.set_f(uy, v);
        self.set_f(len, l);
        self.set_f(ux, u);
    }

    /// Where the offset copy of a step (`xs`/`ys`, kind `*kind`, direction `*ux`, `*uy`)
    /// meets the offset copy of the step after it (kind `*kind2`, direction `*vx`, `*vy`):
    /// the distance along the first to `*dist` and whether it lies within `*limit` to
    /// `*hit`. Arcs meet by their circles; lines fall back to the straight gauge (`*big`
    /// when parallel). An arc step leaves its end tangent in `*ux`, `*uy`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn offset_meet(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kind: Ptr,
        ux: Ptr,
        uy: Ptr,
        kind2: Ptr,
        vx: Ptr,
        vy: Ptr,
        hit: Ptr,
        dist: Ptr,
        limit: Ptr,
        big: Ptr,
    ) {
        let tol = self.f(CONSTS + 36);
        let two_pi = self.f(CONSTS + 32);
        let f = |e: &Self, p: Ptr, i: Ptr| e.f(p + 4 * i);
        let line = |e: &mut Self, i: Ptr| {
            let mark = e.mark();
            let tx = e.real(-e.f(vx));
            let ty = e.real(-e.f(vy));
            e.ray_gauge(
                xs + 4 * (i - 1),
                ys + 4 * (i - 1),
                ux,
                uy,
                tx,
                ty,
                dist,
                big,
            );
            e.release(mark);
        };
        self.set_i(hit, 0);
        let ka = self.i(kind);
        let dir;
        let (met, m, i_line, rad_other, rad_own);
        if ka.wrapping_abs() != 1 {
            let kb = self.i(kind2);
            dir = kb;
            if kb.wrapping_abs() != 1 {
                line(self, 1);
                return;
            }
            let dx = f(self, xs, 1) - f(self, xs, 2);
            let dy = f(self, ys, 1) - f(self, ys, 2);
            let r = (dx * dx + dy * dy).sqrt();
            met = circle_ray(
                f(self, xs, 2),
                f(self, ys, 2),
                r,
                f(self, xs, 0),
                f(self, ys, 0),
                self.f(ux),
                self.f(uy),
                tol,
            );
            (m, i_line, rad_other, rad_own) = (2, kb.wrapping_abs() as Ptr, r, 0.0);
        } else {
            dir = ka;
            let dx = f(self, xs, 2) - f(self, xs, 1);
            let dy = f(self, ys, 2) - f(self, ys, 1);
            let r0 = (dx * dx + dy * dy).sqrt();
            if self.i(kind2).wrapping_abs() != 1 {
                met = circle_ray(
                    f(self, xs, 1),
                    f(self, ys, 1),
                    r0,
                    f(self, xs, 3),
                    f(self, ys, 3),
                    self.f(vx),
                    self.f(vy),
                    tol,
                );
                (m, i_line, rad_other, rad_own) = (1, 3, 0.0, r0);
            } else {
                let dx = f(self, xs, 3) - f(self, xs, 4);
                let dy = f(self, ys, 3) - f(self, ys, 4);
                let r1 = (dx * dx + dy * dy).sqrt();
                if equal_within(r0, r1, tol)
                    && equal_within(f(self, xs, 1), f(self, xs, 4), tol)
                    && equal_within(f(self, ys, 1), f(self, ys, 4), tol)
                {
                    self.set_i(hit, 1);
                    self.set_f(dist, 0.0);
                    return;
                }
                met = circles_meet(
                    f(self, xs, 1),
                    f(self, ys, 1),
                    r0,
                    f(self, xs, 4),
                    f(self, ys, 4),
                    r1,
                    tol,
                );
                (m, i_line, rad_other, rad_own) = (1, 3, r1, r0);
            }
        }
        self.set_i(hit, i32::from(met.is_some()));
        let Some((mut xo, mut yo)) = met else {
            line(self, i_line);
            return;
        };
        let (cx, cy) = (f(self, xs, m), f(self, ys, m));
        let sweep = arc_sweep(
            f(self, xs, m - 1),
            f(self, ys, m - 1),
            f(self, xs, m + 1),
            f(self, ys, m + 1),
            cx,
            cy,
            dir,
            two_pi,
        );
        let (mut a4, mut a0, rad);
        if self.i(kind).wrapping_abs() != 1 {
            let (sx, sy) = (f(self, xs, m + 1), f(self, ys, m + 1));
            a4 = arc_sweep(sx, sy, xo[0], yo[0], cx, cy, -dir, two_pi);
            a0 = arc_sweep(sx, sy, xo[1], yo[1], cx, cy, -dir, two_pi);
            rad = rad_other;
        } else {
            let (sx, sy) = (f(self, xs, m - 1), f(self, ys, m - 1));
            a4 = arc_sweep(sx, sy, xo[0], yo[0], cx, cy, dir, two_pi);
            a0 = arc_sweep(sx, sy, xo[1], yo[1], cx, cy, dir, two_pi);
            rad = rad_own;
        }
        if equal_within(a4, two_pi, TURN_TOL) && a0 > TURN_TOL {
            a4 = 0.0;
        }
        if equal_within(a0, two_pi, TURN_TOL) && a4 > TURN_TOL {
            a0 = 0.0;
        }
        let d0 = if a0 > sweep { a0 - sweep } else { sweep - a0 };
        let mut d1 = if a4 > sweep { a4 - sweep } else { sweep - a4 };
        if d1 > d0 {
            xo[0] = xo[1];
            yo[0] = yo[1];
            a4 = a0;
            d1 = d0;
        }
        if a4 > sweep {
            let dd = rad * d1;
            self.set_f(dist, dd);
            let ok = self.f(limit) >= dd;
            self.set_i(hit, i32::from(ok));
        }
        if self.i(hit) == 0 {
            line(self, i_line);
            return;
        }
        let (sux, suy) = (self.f(ux), self.f(uy));
        let d;
        if self.i(kind).wrapping_abs() != 1 {
            d = if sux.abs() > suy.abs() {
                (xo[0] - f(self, xs, 0)) / sux
            } else {
                (yo[0] - f(self, ys, 0)) / suy
            };
            self.set_f(dist, d);
            if !(d > self.f(limit)) {
                return;
            }
        } else {
            let nk = self.i(kind).wrapping_neg();
            let (u, v, _) = unit_dir(cx, cy, xo[0], yo[0], nk, tol);
            self.set_f(uy, v);
            self.set_f(ux, u);
            d = if self.i(kind2).wrapping_abs() == 1 {
                0.0
            } else {
                let (a, b) = (self.f(vx), self.f(vy));
                if a.abs() > b.abs() {
                    (f(self, xs, i_line) - xo[0]) / a
                } else {
                    (f(self, ys, i_line) - yo[0]) / b
                }
            };
            self.set_f(dist, d);
            if !(d > self.f(limit)) {
                if self.i(hit) == 0 {
                    line(self, i_line);
                }
                return;
            }
        }
        self.set_i(hit, 0);
        self.set_f(ux, sux);
        self.set_f(uy, suy);
        line(self, i_line);
    }

    /// Offsets outline `xs`/`ys`/`kinds` (`*n` points) by half of `*gap` (outward when
    /// positive), working after the outline's end and then moving the result to its start
    /// with `*n` its new count (0 when nothing is left). Repeated points are dropped first;
    /// consecutive offset steps are joined where they meet or by a round corner, and the
    /// outline is treated as closed when its ends coincide or `*closed` is set.
    pub(crate) fn offset_outline(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        n: Ptr,
        gap: Ptr,
        closed: Ptr,
    ) {
        if self.i(n) <= 1 {
            return;
        }
        self.drop_repeats(xs, ys, kinds, n);
        let nn = self.i(n) as Ptr;
        let h = 0.5 * self.f(gap);
        let tol = self.f(CONSTS + 36);
        if tol > h.abs() {
            return;
        }
        let mark = self.mark();
        let s = |e: &mut Self| e.alloc(4);
        let (hp, ka, kb, ux, uy, len) = (s(self), s(self), s(self), s(self), s(self), s(self));
        let (ux2, uy2, len2, ux3, uy3, len3) =
            (s(self), s(self), s(self), s(self), s(self), s(self));
        let (hit, dist, lim1, lim2, neg) = (s(self), s(self), s(self), s(self), s(self));
        let x = |p: Ptr| xs + 4 * p;
        let y = |p: Ptr| ys + 4 * p;
        let k = |p: Ptr| kinds + 2 * p;
        let copy = |e: &mut Self, to: Ptr, from: Ptr, kind: bool| {
            let v = e.f(x(from));
            e.set_f(x(to), v);
            let v = e.f(y(from));
            e.set_f(y(to), v);
            if kind {
                let v = e.h(k(from));
                e.set_h(k(to), v);
            }
        };
        let push =
            |e: &mut Self, at: Ptr, d: Ptr, a: Ptr, b: Ptr| e.push_point(x(at), y(at), d, a, b);
        let push_out = |e: &mut Self, at: Ptr, d: Ptr, a: Ptr, b: Ptr| {
            let v = -e.f(b);
            e.set_f(neg, v);
            e.push_point(x(at), y(at), d, neg, a);
        };
        self.set_f(hp, h);
        let k1 = i32::from(self.h(k(1)));
        self.set_i(ka, k1);
        let i0: Ptr = 1 + Ptr::from(self.h(k(1)).wrapping_abs() == 1);
        if equal_within(self.f(x(i0 - 1)), self.f(x(i0)), tol)
            && equal_within(self.f(y(i0 - 1)), self.f(y(i0)), tol)
        {
            let m = self.i(n) as Ptr;
            let kk = i32::from(self.h(k(m - 2)));
            self.set_i(kb, kk);
            self.step_dir(xs, ys, m - 2, m - 1, kk.wrapping_neg(), ux, uy, len);
            self.set_f(len, 0.0);
        } else {
            self.step_dir(xs, ys, i0 - 1, i0, k1.wrapping_neg(), ux, uy, len);
        }
        let mut w: Ptr = nn + 2;
        copy(self, nn, 0, true);
        push_out(self, nn, hp, ux, uy);
        let m = self.i(n) as Ptr;
        let mut shut = None;
        if equal_within(self.f(xs), self.f(x(m - 1)), tol) {
            let m = self.i(n) as Ptr;
            if equal_within(self.f(ys), self.f(y(m - 1)), tol) && i0 + 1 < m {
                shut = Some((true, self.i(n) as Ptr));
            }
        }
        let (shut, count) = match shut {
            Some(v) => v,
            None => (self.i(closed) != 0, self.i(n) as Ptr),
        };
        for j in 1..count.max(1) {
            if self.h(k(j - 1)).wrapping_abs() == 1 {
                continue;
            }
            let arc = self.i(ka).wrapping_abs() == 1;
            let back: Ptr = if arc { 3 } else { 1 };
            let e_i = j + 1 + Ptr::from(arc);
            let p = if e_i < self.i(n) as Ptr { e_i } else { 1 };
            let kbv = i32::from(self.h(k(p)));
            self.set_i(kb, kbv);
            if equal_within(self.f(x(p - 1)), self.f(x(p)), tol)
                && equal_within(self.f(y(p - 1)), self.f(y(p)), tol)
            {
                let v = self.f(ux);
                self.set_f(ux2, v);
                let v = self.f(uy);
                self.set_f(uy2, v);
                self.set_f(len2, 0.0);
            } else {
                self.step_dir(xs, ys, p - 1, p, kbv, ux2, uy2, len2);
            }
            let next_arc = self.i(kb).wrapping_abs() == 1;
            if next_arc {
                self.step_dir(xs, ys, p, p + 1, kbv.wrapping_neg(), ux3, uy3, len3);
            } else {
                for (to, from) in [(ux3, ux2), (uy3, uy2), (len3, len2)] {
                    let v = self.f(from);
                    self.set_f(to, v);
                }
            }
            if arc {
                copy(self, w - 1, j, true);
                w += 1;
            }
            let q = e_i - 1;
            copy(self, w - 1, q, true);
            push_out(self, w - 1, hp, ux, uy);
            let w1 = w + 1;
            if !(e_i < self.i(n) as Ptr || shut) {
                w = w1;
                continue;
            }
            copy(self, w, p - 1, true);
            push_out(self, w, hp, ux2, uy2);
            if next_arc {
                copy(self, w + 1, p, false);
                copy(self, w + 2, p + 1, false);
                push_out(self, w + 2, hp, ux3, uy3);
            }
            let ah = h.abs();
            let l1 = ah * 1.5;
            self.set_f(lim1, l1);
            self.set_f(lim2, ah * 5.0);
            let e = w1 - back;
            self.offset_meet(
                x(e - 1),
                y(e - 1),
                ka,
                ux,
                uy,
                kb,
                ux2,
                uy2,
                hit,
                dist,
                lim1,
                lim2,
            );
            let kav = self.i(ka);
            // Which join to finish with: a round corner (`None`) or straight on.
            let mut corner = false;
            if kav.wrapping_abs() != 1 {
                if self.f(dist) > l1 {
                    copy(self, w1, w, true);
                    w += 2;
                    corner = true;
                } else {
                    push(self, w - 1, dist, ux, uy);
                    w = w1;
                    if self.i(kb).wrapping_abs() == 1 && self.i(hit) == 0 {
                        w = w1 + 1;
                    }
                }
            } else if self.i(hit) != 0 {
                if self.f(dist) > l1 {
                    w = w1;
                    corner = true;
                } else {
                    copy(self, w - 1, w - 2, false);
                    if kav != 1 {
                        let v = -self.f(len);
                        self.set_f(len, v);
                    }
                    let v = h + self.f(len);
                    self.set_f(dist, v);
                    push_out(self, w - 1, dist, ux, uy);
                    w = w1;
                }
            } else {
                copy(self, w + 1, w, true);
                copy(self, w, w - 1, true);
                let w0 = w;
                w += 2;
                if self.f(dist) > l1 {
                    corner = true;
                } else {
                    push(self, w0, dist, ux, uy);
                    if self.i(kb).wrapping_abs() == 1 {
                        w = w0 + 3;
                    }
                }
            }
            if corner {
                copy(self, w - 2, q, false);
                let turn = if 0.0 > h { -1 } else { 1 };
                self.set_h(k(w - 2), turn);
                w += 1;
                self.set_f(dist, 0.0);
                self.set_i(hit, 1);
            }
            if self.i(kb).wrapping_abs() != 1 {
                let v = self.f(len2) + self.f(dist);
                self.set_f(len2, v);
            }
            for (to, from) in [(ux, ux3), (uy, uy3), (len, len3)] {
                let v = self.f(from);
                self.set_f(to, v);
            }
            let v = self.i(kb);
            self.set_i(ka, v);
        }
        let c = w - 1;
        if shut {
            let at = self.i(n) as Ptr;
            copy(self, at, c - 1, false);
        }
        let m = self.i(n) as Ptr;
        let mut d: Ptr = 0;
        if c > m {
            for s in (m + 1)..=c {
                let (sx, sy) = (self.f(x(s - 1)), self.f(y(s - 1)));
                if d > 0
                    && equal_within(self.f(x(d - 1)), sx, tol)
                    && equal_within(self.f(y(d - 1)), sy, tol)
                {
                    continue;
                }
                self.set_f(x(d), sx);
                self.set_f(y(d), sy);
                let v = self.h(k(s - 1));
                self.set_h(k(d), v);
                d += 1;
            }
        }
        self.set_i(n, d as i32);
        self.release(mark);
    }
}
