//! Clipping outline steps to boxes.

use super::layout::{GRID_MODE, REGION_KIND, REGION_START, REGION_X, REGION_Y};
use super::region::{group_first, group_last};
use super::{CONSTS, Engine, Ptr};

/// How a step with extent `[sx min, sx max] x [sy min, sy max]` lies against the box
/// `[x min, x max] x [y min, y max]`: -1 apart (or the box empty), 1 inside, 0 across.
#[allow(clippy::too_many_arguments)]
pub(crate) fn box_vs_box(
    xmax: f32,
    xmin: f32,
    ymax: f32,
    ymin: f32,
    sxmax: f32,
    sxmin: f32,
    symax: f32,
    symin: f32,
) -> i32 {
    if xmin > sxmax || sxmin > xmax || ymin > symax || symin > ymax || xmin > xmax || ymin > ymax {
        return -1;
    }
    i32::from(xmax >= sxmax && sxmin >= xmin && ymax >= symax && symin >= ymin)
}

/// How the span `[s min, s max]` lies against `[min, max]`: -1 apart, 1 inside, 0 across.
pub(crate) fn span_vs_span(max: f32, min: f32, smax: f32, smin: f32) -> i32 {
    if min > smax || smin > max {
        return -1;
    }
    i32::from(max >= smax && smin >= min)
}

impl Engine {
    /// Moves the end (`*p`, `*q`) of the step `xs`/`ys` (a line of 2 points, or an arc of
    /// start, centre and end when `*n` is 3) to where the step meets `p = *lim`.
    pub(crate) fn clip_end(&mut self, xs: Ptr, ys: Ptr, lim: Ptr, p: Ptr, q: Ptr, n: Ptr) {
        let tol = self.f(CONSTS + 36);
        if self.i(n) == 2 {
            let x0 = self.f(xs);
            let d = self.f(xs + 4) - x0;
            if d.abs() > tol {
                let y0 = self.f(ys);
                let t = (self.f(lim) - x0) / d * (self.f(ys + 4) - y0) + y0;
                self.set_f(q, t);
            }
        } else {
            let cx = self.f(xs + 4);
            let a = self.f(xs) - cx;
            let y0 = self.f(ys);
            let cy = self.f(ys + 4);
            let b = y0 - cy;
            let c = self.f(lim) - cx;
            let rest = (a * a + b * b) - c * c;
            let h = if 0.0 > rest {
                0.0
            } else if y0 + self.f(ys + 8) > cy + cy {
                rest.sqrt()
            } else {
                -rest.sqrt()
            };
            self.set_f(q, cy + h);
        }
        let v = self.f(lim);
        self.set_f(p, v);
    }

    /// Clips the step `xs`/`ys` of `*n` points (2 for a line, 3 for an arc) to the box
    /// `[*xmin, *xmax] x [*ymin, *ymax]`: -1 when it lies outside (or the box is empty), 1
    /// when inside, 0 when it was cut back to the box, -2 when it was cut in x and found
    /// outside in y.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn clip_step(
        &mut self,
        xmax: Ptr,
        xmin: Ptr,
        ymax: Ptr,
        ymin: Ptr,
        xs: Ptr,
        ys: Ptr,
        n: Ptr,
    ) -> i32 {
        let k = self.i(n) as Ptr;
        if self.f(xmin) > self.f(xmax) || self.f(ymin) > self.f(ymax) {
            return -1;
        }
        let last = 4 * (k - 1);
        let (iymax, iymin) = if self.f(ys) > self.f(ys + last) {
            (0, last)
        } else {
            (last, 0)
        };
        let (ixmax, ixmin) = if self.f(xs) > self.f(xs + last) {
            (0, last)
        } else {
            (last, 0)
        };
        let r = box_vs_box(
            self.f(xmax),
            self.f(xmin),
            self.f(ymax),
            self.f(ymin),
            self.f(xs + ixmax),
            self.f(xs + ixmin),
            self.f(ys + iymax),
            self.f(ys + iymin),
        );
        if r != 0 {
            return r;
        }
        if self.f(xs + ixmax) > self.f(xmax) {
            self.clip_end(xs, ys, xmax, xs + ixmax, ys + ixmax, n);
        }
        if self.f(xmin) > self.f(xs + ixmin) {
            self.clip_end(xs, ys, xmin, xs + ixmin, ys + ixmin, n);
        }
        let r = span_vs_span(
            self.f(ymax),
            self.f(ymin),
            self.f(ys + iymax),
            self.f(ys + iymin),
        );
        if r != 0 {
            return r - 1;
        }
        if self.f(ys + iymax) > self.f(ymax) {
            self.clip_end(ys, xs, ymax, ys + iymax, xs + iymax, n);
        }
        if self.f(ymin) > self.f(ys + iymin) {
            self.clip_end(ys, xs, ymin, ys + iymin, xs + iymin, n);
        }
        0
    }

    /// Clips each line or arc step of the `*n` points `xs`/`ys`/`kinds` (an arc taking
    /// three points, its centre marked) to the box `*xmax`, `*xmin`, `*ymax`, `*ymin`, one
    /// at a time: every step that keeps a part is appended at point `*next` of `xo`/`yo`/
    /// `ko` as an outline of its own, `*next` moved past it and recorded in `starts` (`i16`,
    /// `*count` of them before).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn clip_steps(
        &mut self,
        xo: Ptr,
        yo: Ptr,
        ko: Ptr,
        starts: Ptr,
        count: Ptr,
        next: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        n: Ptr,
        xmax: Ptr,
        xmin: Ptr,
        ymax: Ptr,
        ymin: Ptr,
    ) {
        let total = self.i(n);
        if total <= 1 {
            return;
        }
        let mark = self.mark();
        let len = self.alloc(4);
        for i in 0..(total - 1) as Ptr {
            if self.h(kinds + 2 * i) != 0 {
                continue;
            }
            let m = self.i(next) as Ptr;
            let v = self.i(xs + 4 * i);
            self.set_i(xo + 4 * (m - 1), v);
            let v = self.i(ys + 4 * i);
            self.set_i(yo + 4 * (m - 1), v);
            self.set_h(ko + 2 * (m - 1), 0);
            let v = self.i(xs + 4 * (i + 1));
            self.set_i(xo + 4 * m, v);
            let v = self.i(ys + 4 * (i + 1));
            self.set_i(yo + 4 * m, v);
            let k1 = self.h(kinds + 2 * (i + 1));
            self.set_h(ko + 2 * m, k1);
            if k1 == 0 {
                self.set_i(len, 2);
            } else {
                self.set_i(len, 3);
                let v = self.i(xs + 4 * (i + 2));
                self.set_i(xo + 4 * (m + 1), v);
                let v = self.i(ys + 4 * (i + 2));
                self.set_i(yo + 4 * (m + 1), v);
                let v = self.h(kinds + 2 * (i + 2));
                self.set_h(ko + 2 * (m + 1), v);
            }
            let r = self.clip_step(
                xmax,
                xmin,
                ymax,
                ymin,
                xo + 4 * (m - 1),
                yo + 4 * (m - 1),
                len,
            );
            if 0 <= r {
                let to = self.i(len).wrapping_add(self.i(next));
                self.set_i(next, to);
                let c = self.i(count);
                self.set_i(count, c.wrapping_add(1));
                self.set_h(starts + 2 * c as Ptr, to as i16);
            }
        }
        self.release(mark);
    }

    /// Clips the outlines of group `*g` of region store `*b` to the box `*xmax`, `*xmin`,
    /// `*ymax`, `*ymin` into the filled region's outline points, appending at point `*next`
    /// and recording each new outline's end after the `*count` already there. With `*mode`
    /// zero an outline inside the box is copied whole, one across it is clipped step by
    /// step and one outside it is dropped; otherwise every outline is copied whole. `xs`,
    /// `ys`, `kinds` are the store's point window, `boxes` and `firsts` its shape page's
    /// boxes and first points.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn clip_group(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        boxes: Ptr,
        firsts: Ptr,
        mode: Ptr,
        g: Ptr,
        b: Ptr,
        count: Ptr,
        next: Ptr,
        xmax: Ptr,
        xmin: Ptr,
        ymax: Ptr,
        ymin: Ptr,
    ) {
        let (bv, gv) = (self.i(b), self.i(g));
        let mut s = self.i(group_first(bv, gv));
        let last = self.i(group_last(bv, gv));
        if s > last {
            return;
        }
        let mark = self.mark();
        let shape = self.int(s);
        let ss = self.alloc(4);
        let end = self.alloc(4);
        let slot = self.alloc(4);
        let back = self.alloc(4);
        let len = self.alloc(4);
        loop {
            self.shape_slot(shape, ss, b);
            let k = self.i(ss) as Ptr;
            let e = i32::from(self.h(firsts + 2 * k)) - 1;
            self.set_i(end, e);
            let st = i32::from(self.h(firsts + 2 * (k - 1)));
            let cnt = e.wrapping_sub(st);
            self.point_slot(end, slot, b);
            self.set_i(back, st.wrapping_sub(e));
            self.next_point(slot, back, b);
            let whole = if self.i(mode) == 0 {
                let bx = boxes + 16 * (k - 1);
                let (sxmax, sxmin) = (self.f(bx), self.f(bx + 8));
                let (symax, symin) = (self.f(bx + 4), self.f(bx + 12));
                let r = box_vs_box(
                    self.f(xmax),
                    self.f(xmin),
                    self.f(ymax),
                    self.f(ymin),
                    sxmax,
                    sxmin,
                    symax,
                    symin,
                );
                if self.grid_mode() {
                    self.fail("grid clipping is not supported".into());
                    None
                } else if r > 0 {
                    Some(true)
                } else if r == 0 {
                    Some(false)
                } else {
                    None
                }
            } else if self.grid_mode() {
                self.fail("grid clipping is not supported".into());
                None
            } else {
                Some(true)
            };
            let p = self.i(slot) as Ptr;
            match whole {
                Some(true) => {
                    if 0 <= cnt {
                        let m = self.i(next);
                        for t in 0..=cnt as Ptr {
                            let q = m as Ptr + t;
                            let v = self.i(xs + 4 * (p + t - 1));
                            self.set_i(REGION_X + 4 * (q - 1), v);
                            let v = self.i(ys + 4 * (p + t - 1));
                            self.set_i(REGION_Y + 4 * (q - 1), v);
                            let v = self.h(kinds + 2 * (p + t - 1));
                            self.set_h(REGION_KIND + 2 * (q - 1), v);
                        }
                        self.set_i(next, m + 1 + cnt);
                    }
                    let c = self.i(count);
                    self.set_i(count, c.wrapping_add(1));
                    let v = self.i(next) as i16;
                    self.set_h(REGION_START + 2 + 2 * c as Ptr, v);
                }
                Some(false) => {
                    self.set_i(len, cnt.wrapping_add(1));
                    self.clip_steps(
                        REGION_X,
                        REGION_Y,
                        REGION_KIND,
                        REGION_START + 2,
                        count,
                        next,
                        xs + 4 * (p - 1),
                        ys + 4 * (p - 1),
                        kinds + 2 * (p - 1),
                        len,
                        xmax,
                        xmin,
                        ymax,
                        ymin,
                    );
                }
                None => {}
            }
            s = s.wrapping_add(1);
            self.set_i(shape, s);
            if s > last {
                break;
            }
        }
        self.release(mark);
    }

    /// Whether outlines are clipped to a grid (set from the sheet's clamp list).
    fn grid_mode(&self) -> bool {
        self.i(GRID_MODE) != 0
    }
}
