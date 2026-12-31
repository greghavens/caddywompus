//! Crossings of outline segments: line with line, and the tolerance tests they rest on.

use super::{Engine, Ptr};

/// Whether `a` and `b` differ by at most `tol`.
pub(crate) fn equal_within(a: f32, b: f32, tol: f32) -> bool {
    tol >= (a - b).abs()
}

/// Whether `v` lies between `a` and `b` (either order), widened by `tol`.
pub(crate) fn between(v: f32, a: f32, b: f32, tol: f32) -> bool {
    let t = -tol;
    if b > a {
        v - a > t && b - v > t
    } else {
        v - b > t && a - v > t
    }
}

/// The box of the segment from (`x0`, `y0`) to (`x1`, `y1`) widened by `tol`, as
/// `[x max, y max, x min, y min]`.
pub(crate) fn seg_box(x0: f32, y0: f32, x1: f32, y1: f32, tol: f32) -> [f32; 4] {
    let (xh, xl) = if x0 > x1 {
        (x0 + tol, x1 - tol)
    } else {
        (x1 + tol, x0 - tol)
    };
    let (yh, yl) = if y0 > y1 {
        (y0 + tol, y1 - tol)
    } else {
        (y1 + tol, y0 - tol)
    };
    [xh, yh, xl, yl]
}

/// Whether boxes `a` and `b` (`[x min, y min, x max, y max]`) touch.
pub(crate) fn boxes_meet(a: [f32; 4], b: [f32; 4]) -> bool {
    a[2] >= b[0] && b[2] >= a[0] && a[3] >= b[1] && b[3] >= a[1]
}

/// `[x max, y max, x min, y min]` reordered as `[x min, y min, x max, y max]`.
fn low_high(b: [f32; 4]) -> [f32; 4] {
    [b[2], b[3], b[0], b[1]]
}

impl Engine {
    /// Keeps crossing `k` (1 or 2) of `xo`/`yo` on the segment `xs`/`ys`: true when it lies
    /// on it within twice the tolerance; otherwise, when an end of the segment lies on the
    /// segment from crossing 1 to crossing 2, moves crossing `k` onto that end (the nearer
    /// of the two to it when both do) and returns true; otherwise false.
    pub(crate) fn snap_end(&mut self, xo: Ptr, yo: Ptr, xs: Ptr, ys: Ptr, k: usize) -> bool {
        let tol2 = {
            let t = self.f(super::CONSTS + 36);
            t + t
        };
        let kk = 4 * (k as Ptr - 1);
        if between(self.f(xo + kk), self.f(xs), self.f(xs + 4), tol2)
            && between(self.f(yo + kk), self.f(ys), self.f(ys + 4), tol2)
        {
            return true;
        }
        let end = if between(self.f(xs), self.f(xo), self.f(xo + 4), tol2)
            && between(self.f(ys), self.f(yo), self.f(yo + 4), tol2)
        {
            if !between(self.f(xs + 4), self.f(xo), self.f(xo + 4), tol2)
                || !between(self.f(ys + 4), self.f(yo), self.f(yo + 4), tol2)
            {
                0
            } else {
                let px = self.f(xo + kk);
                let py = self.f(yo + kk);
                let a = self.f(xs) - px;
                let b = self.f(ys) - py;
                let c = self.f(xs + 4) - px;
                let d = self.f(ys + 4) - py;
                let d0 = a * a + b * b;
                let d1 = c * c + d * d;
                if d1 > d0 { 0 } else { 1 }
            }
        } else if between(self.f(xs + 4), self.f(xo), self.f(xo + 4), tol2)
            && between(self.f(ys + 4), self.f(yo), self.f(yo + 4), tol2)
        {
            1
        } else {
            return false;
        };
        let x = self.f(xs + 4 * end);
        self.set_f(xo + kk, x);
        let y = self.f(ys + 4 * end);
        self.set_f(yo + kk, y);
        true
    }

    /// Where segment `xs`/`ys` meets segment `xt`/`yt` (two points each): the crossings go
    /// to `xo`/`yo` and their number to `*count` (2 for an overlap of collinear segments).
    /// With `*mode` 1 the lines are crossed without the end tests and a crossing is always
    /// reported; otherwise only segments that come within the tolerance of each other
    /// count. Returns whether they meet.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn line_cross(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        xt: Ptr,
        yt: Ptr,
        xo: Ptr,
        yo: Ptr,
        count: Ptr,
        mode: Ptr,
    ) -> bool {
        let tol = self.f(super::CONSTS + 36);
        let free = self.i(mode) == 1;
        self.set_i(count, 0);
        let mut met = true;
        let mut box_s = [0.0f32; 4];
        let mut box_t = [0.0f32; 4];
        if !free {
            box_s = seg_box(self.f(xs), self.f(ys), self.f(xs + 4), self.f(ys + 4), tol);
            box_t = seg_box(self.f(xt), self.f(yt), self.f(xt + 4), self.f(yt + 4), tol);
            if !boxes_meet(low_high(box_s), low_high(box_t)) {
                return false;
            }
            met = false;
        }
        let x0 = self.f(xs);
        let dx1 = self.f(xs + 4) - x0;
        let y0 = self.f(ys);
        let dy1 = self.f(ys + 4) - y0;
        let len1 = (dx1 * dx1 + dy1 * dy1).sqrt();
        let u0 = self.f(xt);
        let dx2 = self.f(xt + 4) - u0;
        let v0 = self.f(yt);
        let dy2 = self.f(yt + 4) - v0;
        let len2 = (dx2 * dx2 + dy2 * dy2).sqrt();
        if tol >= len1 {
            if tol >= len2 {
                self.set_f(xo, x0);
                self.set_f(yo, y0);
                self.set_i(count, 1);
                return true;
            }
            if !free {
                let d = (dx2 / len2) * (y0 - v0) - (dy2 / len2) * (x0 - u0);
                met = tol > d.abs();
            }
            self.set_f(xo, x0);
            self.set_f(yo, y0);
            self.set_i(count, 1);
            return met;
        }
        let ex = u0 - x0;
        let ey = v0 - y0;
        if tol >= len2 {
            if !free {
                let d = (dx1 / len1) * ey - (dy1 / len1) * ex;
                met = tol > d.abs();
            }
            self.set_f(xo, u0);
            self.set_f(yo, v0);
            self.set_i(count, 1);
            return met;
        }
        let tol2 = tol + tol;
        if equal_within(dy1 * dx2, dx1 * dy2, tol2 * (len1 + len2)) {
            return self.collinear_cross(
                xs, ys, xt, yt, xo, yo, count, free, dx1, dy1, dx2, dy2, len2,
            );
        }
        let ux2 = dx2 / len2;
        let uy2 = dy2 / len2;
        let ux1 = dx1 / len1;
        let uy1 = dy1 / len1;
        let at_t = |e: &mut Self, t: f32| {
            e.set_i(count, 1);
            let x = ux2 * t + e.f(xt);
            e.set_f(xo, x);
            let y = t * uy2 + e.f(yt);
            e.set_f(yo, y);
        };
        if free {
            let t = (ey * ux1 - ex * uy1) / (uy1 * ux2 - ux1 * uy2);
            at_t(self, t);
            return true;
        }
        let det = ux2 * uy1 - uy2 * ux1;
        let s = (ey * ux2 - uy2 * ex) / det;
        if between(s, 0.0, len1, tol) {
            let t = (ux1 * ey - uy1 * ex) / det;
            if between(t, 0.0, len2, tol) {
                at_t(self, t);
                return true;
            }
        }
        // No crossing inside both: an end of one within half the tolerance of the other.
        let mut reach = 0.5 * tol;
        for k in 0..2 {
            let kk = 4 * k;
            let px = self.f(xs + kk);
            let py = self.f(ys + kk);
            if boxes_meet(
                [px - reach, py - reach, px + reach, py + reach],
                low_high(box_t),
            ) {
                let (py, px) = (self.f(ys + kk), self.f(xs + kk));
                let d = ((py - self.f(yt)) * dx2 - (px - self.f(xt)) * dy2) / len2;
                if reach > d.abs() {
                    reach = d;
                    self.set_f(xo, px);
                    self.set_f(yo, py);
                    self.set_i(count, 1);
                    met = true;
                }
            }
            let qx = self.f(xt + kk);
            let qy = self.f(yt + kk);
            if boxes_meet(
                [qx - reach, qy - reach, qx + reach, qy + reach],
                low_high(box_s),
            ) {
                let (qy, qx) = (self.f(yt + kk), self.f(xt + kk));
                let d = ((qy - self.f(ys)) * dx1 - (qx - self.f(xs)) * dy1) / len1;
                if reach > d.abs() {
                    reach = d;
                    self.set_f(xo, qx);
                    self.set_f(yo, qy);
                    self.set_i(count, 1);
                    met = true;
                }
            }
        }
        met
    }

    /// [`Engine::line_cross`] for segments along one line: the part of `xs`/`ys` that lies
    /// on `xt`/`yt`, trimmed to within twice the tolerance, as two crossings.
    #[allow(clippy::too_many_arguments)]
    fn collinear_cross(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        xt: Ptr,
        yt: Ptr,
        xo: Ptr,
        yo: Ptr,
        count: Ptr,
        free: bool,
        dx1: f32,
        dy1: f32,
        dx2: f32,
        dy2: f32,
        len2: f32,
    ) -> bool {
        let ux = dx2 / len2;
        let uy = dy2 / len2;
        let y0 = self.f(ys);
        let v0 = self.f(yt);
        let x0 = self.f(xs);
        let u0 = self.f(xt);
        let d1 = (y0 - v0) * ux - (x0 - u0) * uy;
        let y1 = self.f(ys + 4);
        let x1 = self.f(xs + 4);
        let d2 = ux * (y1 - v0) - uy * (x1 - u0);
        self.set_f(xo, x0);
        self.set_f(yo, y0);
        self.set_f(xo + 4, x1);
        self.set_f(yo + 4, y1);
        let a1 = d1.abs();
        let tol2 = {
            let t = self.f(super::CONSTS + 36);
            t + t
        };
        // Move the far end in to where the segment leaves the band.
        let end_in = |e: &mut Self, t: f32| {
            let x = dx1 * t + x0;
            e.set_f(xo + 4, x);
            let y = t * dy1 + y0;
            e.set_f(yo + 4, y);
        };
        // Move the near end in to where the segment enters the band.
        let start_in = |e: &mut Self, t: f32| {
            let x = x1 - dx1 * t;
            e.set_f(xo, x);
            let y = y1 - t * dy1;
            e.set_f(yo, y);
        };
        let same_side = (d2 > 0.0) == (d1 > 0.0);
        let mut ok = true;
        if tol2 > a1 {
            if !(tol2 > d2.abs()) {
                if same_side {
                    end_in(self, (d2.abs() - tol2) / (d2 - d1).abs());
                } else {
                    self.crossing_band(d1, d2, a1, tol2, &end_in, &start_in);
                }
            }
        } else if !same_side {
            self.crossing_band(d1, d2, a1, tol2, &end_in, &start_in);
        } else if tol2 > d2.abs() {
            start_in(self, (a1 - tol2) / (d1 - d2).abs());
        } else if !free {
            ok = false;
        }
        if !ok || !self.snap_end(xo, yo, xs, ys, 1) {
            return false;
        }
        if !self.snap_end(xo, yo, xs, ys, 2)
            || !self.snap_end(xo, yo, xt, yt, 1)
            || !self.snap_end(xo, yo, xt, yt, 2)
        {
            return false;
        }
        self.set_i(count, 2);
        true
    }

    /// Trims both ends of a collinear segment whose ends lie on opposite sides of the band.
    fn crossing_band(
        &mut self,
        d1: f32,
        d2: f32,
        a1: f32,
        tol2: f32,
        end_in: &dyn Fn(&mut Self, f32),
        start_in: &dyn Fn(&mut Self, f32),
    ) {
        let a2 = d2.abs();
        if a2 > tol2 {
            end_in(self, (a1 + tol2) / (d1 - d2).abs());
        }
        if a1 > tol2 {
            start_in(self, (a2 + tol2) / (d2 - d1).abs());
        }
    }
}

/// The point box of (`x`, `y`): `[x, y, x, y]`.
fn dot(x: f32, y: f32) -> [f32; 4] {
    [x, y, x, y]
}

/// Whether the boxes of segment (`x0`, `y0`)–(`x1`, `y1`) and segment (`u0`, `v0`)–(`u1`,
/// `v1`), each widened by `tol`, touch.
#[allow(clippy::too_many_arguments)]
pub(crate) fn seg_boxes_meet(
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    u0: f32,
    v0: f32,
    u1: f32,
    v1: f32,
    tol: f32,
) -> bool {
    boxes_meet(
        low_high(seg_box(x0, y0, x1, y1, tol)),
        low_high(seg_box(u0, v0, u1, v1, tol)),
    )
}

/// The direction from (`x0`, `y0`) to (`x1`, `y1`) as `(ux, uy, length)`: unit, turned a
/// quarter (left for `dir` 1, right for -1) when `|dir|` is 1, and (1, 0) when the points
/// are within the tolerance of each other.
pub(crate) fn unit_dir(x0: f32, y0: f32, x1: f32, y1: f32, dir: i32, tol: f32) -> (f32, f32, f32) {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let len = (dx * dx + dy * dy).sqrt();
    if tol >= len {
        return (1.0, 0.0, len);
    }
    if dir.wrapping_abs() == 1 {
        let f = dir as f32;
        (-((dy * f) / len), (dx * f) / len, len)
    } else {
        (dx / len, dy / len, len)
    }
}

/// The foot of the perpendicular from (`px`, `py`) on the line through (`x0`, `y0`) and
/// (`x1`, `y1`); the first point when they coincide.
pub(crate) fn foot(x0: f32, y0: f32, x1: f32, y1: f32, px: f32, py: f32) -> (f32, f32) {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let l2 = dx * dx + dy * dy;
    let t = if l2 == 0.0 {
        0.0
    } else {
        ((px - x0) * dx + (py - y0) * dy) / l2
    };
    (dx * t + x0, t * dy + y0)
}

impl Engine {
    /// Where segment `xs`/`ys` (two points) meets the arc from (`ax[0]`, `ay[0]`) to
    /// (`ax[1]`, `ay[1]`) about (`*cx`, `*cy`): crossings to `xo`/`yo`, their number to
    /// `*count`, ordered so that the one nearer the starts comes first. With `*mode` other
    /// than 1 the boxes must touch first. Returns whether there is a crossing.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn line_arc(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        ax: Ptr,
        ay: Ptr,
        cx: Ptr,
        cy: Ptr,
        xo: Ptr,
        yo: Ptr,
        count: Ptr,
        mode: Ptr,
    ) -> bool {
        let tol = self.f(super::CONSTS + 36);
        let f = |e: &Self, p: Ptr| e.f(p);
        self.set_i(count, 0);
        let checked = self.i(mode) != 1;
        if checked
            && !seg_boxes_meet(
                f(self, xs),
                f(self, ys),
                f(self, xs + 4),
                f(self, ys + 4),
                f(self, ax),
                f(self, ay),
                f(self, ax + 4),
                f(self, ay + 4),
                tol,
            )
        {
            return false;
        }
        let (fx, fy) = foot(
            f(self, xs),
            f(self, ys),
            f(self, xs + 4),
            f(self, ys + 4),
            f(self, cx),
            f(self, cy),
        );
        let ccx = f(self, cx);
        let ccy = f(self, cy);
        let rx = f(self, ax) - ccx;
        let ry = f(self, ay) - ccy;
        let r2 = rx * rx + ry * ry;
        let ox = fx - ccx;
        let oy = fy - ccy;
        let d2 = ox * ox + oy * oy;
        if checked && d2 > r2 {
            return false;
        }
        let (p1x, p1y, p2x, p2y);
        if tol >= d2 {
            let (ux, uy, _) = unit_dir(
                f(self, xs),
                f(self, ys),
                f(self, xs + 4),
                f(self, ys + 4),
                0,
                tol,
            );
            let h = r2.sqrt();
            let a = h * ux;
            let b = h * uy;
            p1x = fx + a;
            p1y = fy + b;
            p2x = fx - a;
            p2y = fy - b;
        } else {
            let h = (r2 - d2).sqrt();
            let d = d2.sqrt();
            let ux = ox / d;
            let uy = oy / d;
            p1x = fx - uy * h;
            p1y = fy + ux * h;
            p2x = fx + uy * h;
            p2y = fy - ux * h;
        }
        let (x0, y0, x1, y1) = (f(self, xs), f(self, ys), f(self, xs + 4), f(self, ys + 4));
        let on_line = |px: f32, py: f32| seg_boxes_meet(x0, y0, x1, y1, px, py, px, py, tol);
        let (a0, b0, a1, b1) = (f(self, ax), f(self, ay), f(self, ax + 4), f(self, ay + 4));
        let on_arc = |px: f32, py: f32| seg_boxes_meet(a0, b0, a1, b1, px, py, px, py, tol);
        let first = on_line(p1x, p1y) && on_arc(p1x, p1y);
        let second = on_line(p2x, p2y) && on_arc(p2x, p2y);
        self.put_two(
            xo,
            yo,
            count,
            first,
            second,
            (p1x, p1y),
            (p2x, p2y),
            xs,
            ys,
            ax,
            ay,
            tol,
        );
        0 < self.i(count)
    }

    /// Stores the crossings found by [`Engine::line_arc`] or [`Engine::arc_arc`]: one when
    /// only one of `p` and `q` counts, both ordered by the starts of the two curves
    /// (`xs`/`ys` and `xt`/`yt`) when both do.
    #[allow(clippy::too_many_arguments)]
    fn put_two(
        &mut self,
        xo: Ptr,
        yo: Ptr,
        count: Ptr,
        first: bool,
        second: bool,
        p: (f32, f32),
        q: (f32, f32),
        xs: Ptr,
        ys: Ptr,
        xt: Ptr,
        yt: Ptr,
        tol: f32,
    ) {
        if first && second {
            let near = (q.0 - self.f(xt)).abs() > (p.0 - self.f(xs)).abs();
            let at_starts = |e: &Self, r: (f32, f32)| {
                equal_within(r.0, e.f(xs), tol)
                    && equal_within(r.1, e.f(ys), tol)
                    && equal_within(r.0, e.f(xt), tol)
                    && equal_within(r.1, e.f(yt), tol)
            };
            let both = at_starts(self, p) || at_starts(self, q);
            let (a, b) = if both == near { (q, p) } else { (p, q) };
            if both == near {
                self.set_f(xo, a.0);
                self.set_f(yo, a.1);
                self.set_f(xo + 4, b.0);
                self.set_f(yo + 4, b.1);
            } else {
                self.set_f(xo + 4, b.0);
                self.set_f(yo + 4, b.1);
                self.set_f(xo, a.0);
                self.set_f(yo, a.1);
            }
            self.set_i(count, 2);
        } else if first {
            self.set_f(xo, p.0);
            self.set_f(yo, p.1);
            self.set_i(count, 1);
        } else if second {
            self.set_f(xo, q.0);
            self.set_f(yo, q.1);
            self.set_i(count, 1);
        }
    }
}

impl Engine {
    /// Where the arc from (`ax[0]`, `ay[0]`) to (`ax[1]`, `ay[1]`) about (`*acx`, `*acy`)
    /// meets the arc from (`bx[0]`, `by[0]`) to (`bx[1]`, `by[1]`) about (`*bcx`, `*bcy`):
    /// crossings to `xo`/`yo`, their number to `*count`. Arcs about one centre share the
    /// ends of each that lie on the other. With `*mode` other than 1 the boxes must touch
    /// and the circles must meet first.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn arc_arc(
        &mut self,
        ax: Ptr,
        ay: Ptr,
        acx: Ptr,
        acy: Ptr,
        bx: Ptr,
        by: Ptr,
        bcx: Ptr,
        bcy: Ptr,
        xo: Ptr,
        yo: Ptr,
        count: Ptr,
        mode: Ptr,
    ) -> bool {
        let tol = self.f(super::CONSTS + 36);
        let f = |e: &Self, p: Ptr| e.f(p);
        let box_a = low_high(seg_box(
            f(self, ax),
            f(self, ay),
            f(self, ax + 4),
            f(self, ay + 4),
            tol,
        ));
        let box_b = low_high(seg_box(
            f(self, bx),
            f(self, by),
            f(self, bx + 4),
            f(self, by + 4),
            tol,
        ));
        self.set_i(count, 0);
        let checked = self.i(mode) != 1;
        if checked && !boxes_meet(box_b, box_a) {
            return false;
        }
        let ccx = f(self, acx);
        let ccy = f(self, acy);
        let rax = f(self, ax) - ccx;
        let ray = f(self, ay) - ccy;
        let ra2 = rax * rax + ray * ray;
        let dcx = f(self, bcx);
        let dcy = f(self, bcy);
        let rbx = f(self, bx) - dcx;
        let rby = f(self, by) - dcy;
        let rb2 = rbx * rbx + rby * rby;
        let dx = dcx - ccx;
        let dy = dcy - ccy;
        let dd = dx * dx + dy * dy;
        let d = dd.sqrt();
        if checked {
            let ra = ra2.sqrt();
            let rb = rb2.sqrt();
            if d > ra + rb || rb > ra + d || ra > rb + d {
                return false;
            }
        }
        if tol >= d {
            return self.shared_arc(ax, ay, bx, by, xo, yo, count, tol);
        }
        let ux = dx / d;
        let uy = dy / d;
        let a = ((dd + ra2) - rb2) / (d + d);
        let h = (ra2 - a * a).sqrt();
        let mx = ux * a + ccx;
        let my = a * uy + ccy;
        let p = (mx - uy * h, my + ux * h);
        let q = (mx + uy * h, my - ux * h);
        let second = boxes_meet(box_a, dot(q.0, q.1)) && boxes_meet(box_b, dot(q.0, q.1));
        let first = boxes_meet(box_a, dot(p.0, p.1)) && boxes_meet(box_b, dot(p.0, p.1));
        // The first-found crossing here is `q`, so the pair is stored the other way round.
        self.put_two(xo, yo, count, second, first, q, p, ax, ay, bx, by, tol);
        0 < self.i(count)
    }

    /// [`Engine::arc_arc`] for arcs about one centre: the ends of each arc that lie on the
    /// other, the pair ordered by x. Always reports a meeting.
    #[allow(clippy::too_many_arguments)]
    fn shared_arc(
        &mut self,
        ax: Ptr,
        ay: Ptr,
        bx: Ptr,
        by: Ptr,
        xo: Ptr,
        yo: Ptr,
        count: Ptr,
        tol: f32,
    ) -> bool {
        let push = |e: &mut Self, x: f32, y: f32| {
            let n = e.i(count);
            e.set_i(count, n + 1);
            e.set_f(xo + 4 * n as Ptr, x);
            e.set_f(yo + 4 * n as Ptr, y);
        };
        let f = |e: &Self, p: Ptr| e.f(p);
        for k in [0, 4] {
            if between(f(self, ax + k), f(self, bx), f(self, bx + 4), tol)
                && between(f(self, ay + k), f(self, by), f(self, by + 4), tol)
            {
                let (x, y) = (f(self, ax + k), f(self, ay + k));
                push(self, x, y);
            }
        }
        if self.i(count) <= 1 {
            for k in [0, 4] {
                if k == 4 && 1 < self.i(count) {
                    break;
                }
                if between(f(self, bx + k), f(self, ax), f(self, ax + 4), tol)
                    && between(f(self, by + k), f(self, ay), f(self, ay + 4), tol)
                {
                    let (x, y) = (f(self, bx + k), f(self, by + k));
                    push(self, x, y);
                }
            }
        }
        if self.i(count) == 2 {
            let x0 = f(self, xo);
            let x1 = f(self, xo + 4);
            if x0 > x1 {
                self.set_f(xo, x1);
                self.set_f(xo + 4, x0);
                let y0 = f(self, yo);
                let y1 = f(self, yo + 4);
                self.set_f(yo, y1);
                self.set_f(yo + 4, y0);
            }
        }
        true
    }

    /// Whether two outline steps meet, each a line (two points) or an arc (start, centre,
    /// end) as its kind `*ka`/`*kb` says (±1 for an arc).
    pub(crate) fn seg_cross(
        &mut self,
        xa: Ptr,
        ya: Ptr,
        ka: Ptr,
        xb: Ptr,
        yb: Ptr,
        kb: Ptr,
    ) -> bool {
        let mark = self.mark();
        let xo = self.alloc(8);
        let yo = self.alloc(8);
        let count = self.alloc(4);
        let mode = self.int(0);
        let arc_a = self.h(ka).wrapping_abs() == 1;
        let arc_b = self.h(kb).wrapping_abs() == 1;
        let ends = |e: &mut Self, xs: Ptr, ys: Ptr| -> (Ptr, Ptr) {
            let ex = e.alloc(8);
            let ey = e.alloc(8);
            let v = e.f(xs);
            e.set_f(ex, v);
            let v = e.f(ys);
            e.set_f(ey, v);
            let v = e.f(xs + 8);
            e.set_f(ex + 4, v);
            let v = e.f(ys + 8);
            e.set_f(ey + 4, v);
            (ex, ey)
        };
        let v = match (arc_a, arc_b) {
            (false, false) => self.line_cross(xb, yb, xa, ya, xo, yo, count, mode),
            (true, false) => {
                let (ex, ey) = ends(self, xa, ya);
                self.line_arc(xb, yb, ex, ey, xa + 4, ya + 4, xo, yo, count, mode)
            }
            (false, true) => {
                let (ex, ey) = ends(self, xb, yb);
                self.line_arc(xa, ya, ex, ey, xb + 4, yb + 4, xo, yo, count, mode)
            }
            (true, true) => {
                let (ex, ey) = ends(self, xa, ya);
                let (fx, fy) = ends(self, xb, yb);
                self.arc_arc(
                    ex,
                    ey,
                    xa + 4,
                    ya + 4,
                    fx,
                    fy,
                    xb + 4,
                    yb + 4,
                    xo,
                    yo,
                    count,
                    mode,
                )
            }
        };
        self.release(mark);
        v
    }
}
