//! Clipping outline steps to boxes.

use super::layout::{
    CLIP_TURN, CORNER_SIDES, GRID_MODE, LIMIT_BOX, LIMIT_ON, NEST_OPTIONS, PICK, PLATE_PAGE,
    PLATES, REGION_KIND, REGION_RANGE, REGION_START, REGION_X, REGION_Y, RUN_SHEET_SIZE, SHEET,
    SHEET_FREE, SHEET_PLACED, SHEET_SIZE_ONLY, START_CORNER, TORCHES, UNIT_ITEMS,
};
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

    /// Clips the part's outlines (group by group of region store `*b`, one group a turn)
    /// to where the part could go on plate `*plate`, for each quarter turn the pick allows
    /// and, when it allows mirrored turns, for each of those too. The pick's box is turned
    /// with the part, and each turn's outline count goes to the region's ranges. With
    /// `*mode` set every outline is kept whole.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn clip_turns(
        &mut self,
        mode: Ptr,
        plate: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        boxes: Ptr,
        firsts: Ptr,
        b: Ptr,
    ) {
        let mark = self.mark();
        let rec = self.alloc(4);
        let slot = self.alloc(4);
        let per = self.int(24);
        let len = self.int(2048);
        let one = self.int(1);
        self.page_to(
            plate,
            rec,
            slot,
            PLATE_PAGE + 4,
            PLATE_PAGE,
            PLATE_PAGE + 8,
            UNIT_ITEMS,
            per,
            len,
            PLATES,
            one,
        );
        let tol = self.f(CONSTS + 36);
        let (width, height) = if self.i(TORCHES + 0x104) > 1
            || self.i(RUN_SHEET_SIZE) != 0
            || self.i(SHEET_SIZE_ONLY) != 0
        {
            let frame = self.f(NEST_OPTIONS + 12);
            let gap = self.f(NEST_OPTIONS + 8);
            (
                (self.f(NEST_OPTIONS + 0x94) - frame) - gap,
                (self.f(NEST_OPTIONS + 0x98) - frame) - gap,
            )
        } else {
            let s = self.i(slot) as Ptr;
            let frame = self.f(NEST_OPTIONS + 12);
            let frame2 = frame + frame;
            let gap = self.f(NEST_OPTIONS + 8);
            let gap2 = gap + gap;
            let floor = self.f(NEST_OPTIONS + 0x88);
            let margin = |e: &Self, k: Ptr| e.f(PLATES + 0x5a0 + 16 * (s - 1) + 4 * k);
            let counts = |m: f32| m > floor && m.abs() > tol;
            let mut w = (self.f(PLATES + 0xc0 + 4 * (s - 1)) - frame2) - gap2;
            for k in [0, 2] {
                let m = margin(self, k);
                if counts(m) {
                    w = (w - m) + floor;
                }
            }
            let mut h = (self.f(PLATES + 0x120 + 4 * (s - 1)) - frame2) - gap2;
            for k in [1, 3] {
                let m = margin(self, k);
                if counts(m) {
                    h = (h - m) + floor;
                }
            }
            (w, h)
        };
        let sh = self.i(SHEET) as Ptr;
        let free = SHEET_FREE + 16 * (sh - 1);
        let free_w = self.f(free) - self.f(free + 8);
        let free_h = self.f(free + 4) - self.f(free + 12);
        self.set_i(REGION_RANGE + 4, 1);
        self.set_h(REGION_START + 2, 1);
        let count = self.int(1);
        let next = self.int(1);
        let group = self.int(0);
        let keep = self.alloc(4);
        let lim = self.alloc(16);
        let (x_hi, x_lo, y_hi, y_lo) = (PICK + 0x1c, PICK + 0x24, PICK + 0x20, PICK + 0x28);
        let mut pass = 1;
        loop {
            if self.i(PICK + 0x34) <= 15 && pass == 2 {
                let (a, c) = (self.f(x_hi), self.f(x_lo));
                self.set_f(x_hi, -c);
                self.set_f(x_lo, -a);
                break;
            }
            for turn in 0..4 {
                if (self.i(PICK + 0x34) >> turn) & 1 != 0 {
                    let g = self.i(group) + 1;
                    self.set_i(group, g);
                    let clip = if self.i(mode) != 0 {
                        self.set_i(keep, 1);
                        true
                    } else {
                        self.limits(width, height, free_w, free_h, keep, lim)
                    };
                    if clip {
                        self.clip_group(
                            xs,
                            ys,
                            kinds,
                            boxes,
                            firsts,
                            keep,
                            group,
                            b,
                            count,
                            next,
                            lim,
                            lim + 4,
                            lim + 8,
                            lim + 12,
                        );
                    }
                    let g = self.i(group) as Ptr;
                    let c = self.i(count);
                    self.set_i(REGION_RANGE + 4 + 4 * g, c);
                }
                let (a, bb, c, d) = (self.f(x_hi), self.f(y_hi), self.f(x_lo), self.f(y_lo));
                if pass == 2 {
                    self.set_f(y_hi, -c);
                    self.set_f(y_lo, -a);
                    let t = 90.0 + self.f(CLIP_TURN);
                    self.set_f(CLIP_TURN, t);
                    self.set_f(x_hi, bb);
                    self.set_f(x_lo, d);
                } else {
                    self.set_f(y_hi, a);
                    self.set_f(x_hi, -d);
                    self.set_f(y_lo, c);
                    self.set_f(x_lo, -bb);
                    let t = 90.0 + self.f(CLIP_TURN);
                    self.set_f(CLIP_TURN, t);
                }
            }
            let (a, c) = (self.f(x_hi), self.f(x_lo));
            self.set_f(x_hi, -c);
            self.set_f(x_lo, -a);
            if pass == 2 {
                break;
            }
            pass += 1;
        }
        self.release(mark);
    }

    /// The box the part's outlines are clipped to at the pick's current turn, written to
    /// `lim` (x high, x low, y high, y low), and in `*keep` whether the part fits the
    /// usable `width` by `height` whole. False when the part cannot go there at all.
    fn limits(
        &mut self,
        width: f32,
        height: f32,
        free_w: f32,
        free_h: f32,
        keep: Ptr,
        lim: Ptr,
    ) -> bool {
        let (x1, x2) = (self.f(PICK + 0x1c), self.f(PICK + 0x24));
        let mut w = x1 - x2;
        if w > width {
            return false;
        }
        let (y1, y2) = (self.f(PICK + 0x20), self.f(PICK + 0x28));
        let mut h = y1 - y2;
        if h > height {
            return false;
        }
        let sh = self.i(SHEET) as Ptr;
        let (mut xh, mut xl, mut yh, mut yl);
        if self.i(SHEET_PLACED + 4 * sh) <= 0 {
            xh = width - w;
            xl = w - width;
            yh = height - h;
            yl = h - height;
        } else {
            let gap = self.f(NEST_OPTIONS + 8);
            w = (w + free_w) + gap;
            h = (h + free_h) + gap;
            let f = SHEET_FREE + 16 * (sh - 1);
            let (f0, f1, f2, f3) = (self.f(f), self.f(f + 4), self.f(f + 8), self.f(f + 12));
            xh = (f2 - x1) + width;
            xl = (f0 - x2) - width;
            yh = (f3 - y1) + height;
            yl = (f1 - y2) - height;
            let sides = self.i(CORNER_SIDES);
            let on = self.i(TORCHES + 0x108) > 1 || {
                let d = if sides < 0 { sides + 3 } else { sides };
                d & 4 == 0
            };
            if sides % 2 == 1 && on {
                let c = self.i(START_CORNER);
                if (c + i32::from(c < 0)) & 2 == 0 {
                    xh = f0 - x1;
                }
                if (c / 2) % 2 == 1 {
                    xl = f2 - x2;
                }
            }
            if (sides / 2) % 2 == 1 && on {
                let c = self.i(START_CORNER).wrapping_add(1) / 2;
                if c % 2 == 1 {
                    yh = f1 - y1;
                }
                if c & 1 == 0 {
                    yl = f3 - y2;
                }
            }
            if self.i(LIMIT_ON) != 0 {
                xh = min_ss(self.f(LIMIT_BOX) - x1, xh);
                yh = min_ss(self.f(LIMIT_BOX + 4) - y1, yh);
                xl = max_ss(self.f(LIMIT_BOX + 8) - x2, xl);
                yl = max_ss(self.f(LIMIT_BOX + 12) - y2, yl);
            }
        }
        self.set_f(lim, xh);
        self.set_f(lim + 4, xl);
        self.set_f(lim + 8, yh);
        self.set_f(lim + 12, yl);
        self.set_i(keep, i32::from(w <= width && h <= height));
        !(xl > xh || yl > yh)
    }
}

/// The smaller of `a` and `b` as the single-precision min instruction picks it.
fn min_ss(a: f32, b: f32) -> f32 {
    if a < b { a } else { b }
}

/// The larger of `a` and `b` as the single-precision max instruction picks it.
fn max_ss(a: f32, b: f32) -> f32 {
    if a > b { a } else { b }
}
