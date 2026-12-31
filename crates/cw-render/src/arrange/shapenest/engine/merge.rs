//! Merging outlines: walking an outline from crossing to crossing into new shapes.

use super::inter::equal_within;
use super::layout::{
    CONSTS, MERGE_CONTOUR, MERGE_CROSSINGS, MERGE_ENDS, MERGE_KIND, MERGE_RUNS, MERGE_STARTS,
    MERGE_X, MERGE_Y, POINT_OVERFLOW,
};
use super::region::{
    group_box, group_count, group_first, group_last, point_count, shape_count, shape_dirty,
};
use super::{Engine, Ptr};

/// The most points a merged outline may hold.
const POINT_LIMIT: i32 = 4000;

/// An outline: x and y (`f32`) and kind (`i16`) by point.
#[derive(Clone, Copy)]
pub(crate) struct Points {
    pub(crate) x: Ptr,
    pub(crate) y: Ptr,
    pub(crate) k: Ptr,
}

/// A list of crossings: x and y (`f32`), the outline point each was found from on the
/// outline walked (`a`) and on the other (`b`), and its tag (all `i16` but x and y).
#[derive(Clone, Copy)]
pub(crate) struct Crossings {
    pub(crate) x: Ptr,
    pub(crate) y: Ptr,
    pub(crate) a: Ptr,
    pub(crate) b: Ptr,
    pub(crate) tag: Ptr,
}

impl Engine {
    /// Steps the new outline's point number; past the limit it raises the overflow flag
    /// and returns true.
    fn next_out(&mut self, q: &mut i32) -> bool {
        *q += 1;
        if POINT_LIMIT < *q {
            self.set_i(POINT_OVERFLOW, 1);
            return true;
        }
        false
    }

    /// Writes point `q` (from 1) of `out` from the raw words `x`, `y` and kind `k`.
    fn put_out(&mut self, out: Points, q: i32, x: i32, y: i32, k: i16) {
        let at = q as Ptr - 1;
        self.set_i(out.x + 4 * at, x);
        self.set_i(out.y + 4 * at, y);
        self.set_h(out.k + 2 * at, k);
    }

    /// Copies point `i` (from 1) of `from` to point `q` of `out`.
    fn copy_out(&mut self, out: Points, q: i32, from: Points, i: i32) {
        let at = i as Ptr - 1;
        let (x, y, k) = (
            self.i(from.x + 4 * at),
            self.i(from.y + 4 * at),
            self.h(from.k + 2 * at),
        );
        self.put_out(out, q, x, y, k);
    }

    /// Walks outline `line` from point `*start` through crossings `*first` to `*last`
    /// of `cross`, building new shapes in `out`: shape `n` runs from point
    /// `starts[n]` to `ends[n]` (`i16`, from 1), `*shapes` counting them. The crossings
    /// are first sorted along the outline and the start point appended as one more,
    /// tagged `*owner`. Crossings tagged `*owner` or negative are taken in turn: from
    /// each, a new shape follows the outline from the point after the last one taken up
    /// to the crossing (points within three tolerances of each other count as one), the
    /// first taken closing the walk at the end. Crossings left tagged (other than zero)
    /// are kept, packed from `*first` on, and `*last` set to the last kept. Past the
    /// point limit the overflow flag is raised and the walk stops where it is.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn trace_outline(
        &mut self,
        line: Points,
        start: Ptr,
        cross: Crossings,
        first: Ptr,
        last: Ptr,
        out: Points,
        starts: Ptr,
        ends: Ptr,
        shapes: Ptr,
        owner: Ptr,
    ) {
        let tol3 = 3.0 * self.f(CONSTS + 0x24);
        let eq =
            |a: i32, b: i32| equal_within(f32::from_bits(a as u32), f32::from_bits(b as u32), tol3);
        let lx = |e: &Self, i: i32| e.i(line.x + 4 * (i as Ptr - 1));
        let ly = |e: &Self, i: i32| e.i(line.y + 4 * (i as Ptr - 1));
        let arc_after = |e: &Self, i: i32| e.h(line.k + 2 * i as Ptr).wrapping_abs() == 1;
        let base = self.h(starts + 2 * self.i(shapes) as Ptr);
        let f0 = self.i(first);
        let mark = self.mark();
        let n = self.int(self.i(last) - f0 + 1);
        let off = (f0 - 1) as Ptr;
        self.sort_crossings(
            owner,
            cross.x + 4 * off,
            cross.y + 4 * off,
            cross.a + 2 * off,
            cross.b + 2 * off,
            cross.tag + 2 * off,
            line.x,
            line.y,
            line.k,
            n,
        );
        self.release(mark);
        let c = self.i(last);
        self.set_i(last, c + 1);
        let s = self.i(start);
        let cp = c as Ptr;
        let v = lx(self, s);
        self.set_i(cross.x + 4 * cp, v);
        let v = ly(self, s);
        self.set_i(cross.y + 4 * cp, v);
        self.set_h(cross.tag + 2 * cp, self.i(owner) as i16);
        self.set_h(cross.a + 2 * cp, s as i16);
        self.set_h(cross.b + 2 * cp, s as i16);
        let f = self.i(first);
        let mut kept = f - 1;
        let (mut cur_x, mut cur_y) = (0i32, 0i32);
        let (mut first_x, mut first_y) = (0i32, 0i32);
        let mut lead: i32 = 0;
        let mut prev: i32 = 0;
        let mut prev_step: i32 = 0;
        let mut taking_first = true;
        let mut emitted = false;
        let mut last_emitted = false;
        if c + 1 < f {
            self.set_i(last, f - 1);
        } else {
            for j in f..=c + 1 {
                let jp = j as Ptr - 1;
                let (xj, yj) = (cross.x + 4 * jp, cross.y + 4 * jp);
                let t = self.h(cross.tag + 2 * jp);
                let k = if i32::from(t) == self.i(owner) {
                    self.set_h(cross.tag + 2 * jp, 0);
                    Some(i32::from(self.h(cross.b + 2 * jp)))
                } else if 0 <= t {
                    None
                } else {
                    self.set_h(cross.tag + 2 * jp, t.wrapping_neg());
                    Some(i32::from(self.h(cross.a + 2 * jp)))
                };
                last_emitted = false;
                if let Some(k) = k {
                    if taking_first {
                        cur_x = self.i(xj);
                        cur_y = self.i(yj);
                        first_x = cur_x;
                        first_y = cur_y;
                        let top = self.i(last) - 1;
                        let low = self.i(first);
                        let mut i = top;
                        while low < i {
                            let ip = i as Ptr - 1;
                            let (xi, yi) = (cross.x + 4 * ip, cross.y + 4 * ip);
                            if !(eq(self.i(xi), cur_x) && eq(self.i(yi), cur_y)) {
                                break;
                            }
                            let ti = self.h(cross.tag + 2 * ip);
                            if ti < 0 {
                                if i32::from(self.h(cross.a + 2 * ip)) == k {
                                    self.set_h(cross.tag + 2 * ip, ti.wrapping_neg());
                                }
                                self.set_i(xi, cur_x);
                                self.set_i(yi, cur_y);
                            } else if i32::from(self.h(cross.tag + 2 * jp)) == self.i(owner) {
                                if i32::from(self.h(cross.b + 2 * ip)) == k {
                                    self.set_h(cross.tag + 2 * ip, 0);
                                }
                                self.set_i(xi, cur_x);
                                self.set_i(yi, cur_y);
                            }
                            i -= 1;
                        }
                        lead = k;
                        prev = k;
                        prev_step = k;
                        taking_first = false;
                    } else {
                        let same = eq(self.i(xj), cur_x) && eq(self.i(yj), cur_y);
                        if same {
                            self.set_i(xj, cur_x);
                            self.set_i(yj, cur_y);
                        }
                        if !(same && k == prev_step) {
                            let sh = self.i(shapes);
                            self.set_i(shapes, sh + 1);
                            let mut q = i32::from(self.h(starts + 2 * sh as Ptr));
                            self.put_out(out, q, cur_x, cur_y, 0);
                            let mut from = prev + 1;
                            if arc_after(self, prev) {
                                if eq(cur_x, lx(self, prev + 2)) && eq(cur_y, ly(self, prev + 2)) {
                                    from = prev + 3;
                                }
                            } else if eq(cur_x, lx(self, prev + 1)) && eq(cur_y, ly(self, prev + 1))
                            {
                                from = prev + 2;
                            }
                            for i in from..=k {
                                if self.next_out(&mut q) {
                                    return;
                                }
                                self.copy_out(out, q, line, i);
                            }
                            emitted = true;
                            let rolled =
                                if eq(self.i(xj), lx(self, k)) && eq(self.i(yj), ly(self, k)) {
                                    let (x, y) = (self.i(xj), self.i(yj));
                                    self.put_out(out, q, x, y, 0);
                                    if k < from {
                                        let v = self.i(shapes) - 1;
                                        self.set_i(shapes, v);
                                        self.set_i(xj, cur_x);
                                        self.set_i(yj, cur_y);
                                        prev = k;
                                        true
                                    } else {
                                        cur_x = x;
                                        cur_y = y;
                                        false
                                    }
                                } else {
                                    if arc_after(self, k) {
                                        if self.next_out(&mut q) {
                                            return;
                                        }
                                        self.copy_out(out, q, line, k + 1);
                                    }
                                    if self.next_out(&mut q) {
                                        return;
                                    }
                                    let (x, y) = (self.i(xj), self.i(yj));
                                    self.put_out(out, q, x, y, 0);
                                    cur_x = x;
                                    cur_y = y;
                                    false
                                };
                            if !rolled {
                                let sh = self.i(shapes) as Ptr;
                                self.set_h(ends + 2 * (sh - 1), q as i16);
                                let mut q2 = q;
                                if self.next_out(&mut q2) {
                                    return;
                                }
                                self.set_h(starts + 2 * sh, q2 as i16);
                                prev_step = k;
                                prev = k;
                                last_emitted = true;
                            }
                        }
                    }
                }
                let d = self.h(cross.tag + 2 * jp);
                if d != 0 {
                    let w = kept as Ptr;
                    kept += 1;
                    self.set_h(cross.tag + 2 * w, d);
                    let v = self.h(cross.b + 2 * jp);
                    self.set_h(cross.b + 2 * w, v);
                    let v = self.h(cross.a + 2 * jp);
                    self.set_h(cross.a + 2 * w, v);
                    let v = self.i(xj);
                    self.set_i(cross.x + 4 * w, v);
                    let v = self.i(yj);
                    self.set_i(cross.y + 4 * w, v);
                }
            }
            self.set_i(last, kept);
        }
        let sh = self.i(shapes);
        let mut q = i32::from(self.h(starts + 2 * sh as Ptr)) - 1;
        let close_from;
        let close_to;
        if emitted {
            close_to = lead;
            if self.i(start) == lead || !last_emitted {
                self.set_i(shapes, sh + 1);
                close_from = if eq(cur_x, lx(self, 1)) && eq(cur_y, ly(self, 1)) {
                    if self.next_out(&mut q) {
                        return;
                    }
                    self.put_out(out, q, cur_x, cur_y, 0);
                    2
                } else {
                    1
                };
            } else {
                close_from = 2;
            }
        } else {
            self.set_i(shapes, sh + 1);
            close_to = self.i(start);
            self.put_out(out, q, first_x, first_y, 0);
            close_from = 2;
        }
        for i in close_from..=close_to {
            if self.next_out(&mut q) {
                return;
            }
            self.copy_out(out, q, line, i);
        }
        if !(eq(first_x, lx(self, close_to)) && eq(first_y, ly(self, close_to))) {
            if arc_after(self, close_to) {
                if self.next_out(&mut q) {
                    return;
                }
                self.copy_out(out, q, line, close_to + 1);
            }
            if self.next_out(&mut q) {
                return;
            }
        }
        self.put_out(out, q, first_x, first_y, 0);
        let sh = self.i(shapes) as Ptr;
        self.set_h(ends + 2 * (sh - 1), q as i16);
        let mut q2 = q;
        if self.next_out(&mut q2) {
            return;
        }
        self.set_h(starts + 2 * sh, q2 as i16);
        if q == i32::from(self.h(starts + 2 * (sh - 1))) {
            if i32::from(base) < q - 1 {
                let at = q as Ptr - 2;
                self.set_i(out.x + 4 * at, first_x);
                self.set_i(out.y + 4 * at, first_y);
            }
            self.set_i(shapes, sh as i32 - 1);
        }
    }

    /// Rebuilds the merge scratch's runs into shapes of store `*b`, as a new group: each
    /// traced contour (see [`Self::trace_contour`]) becomes a shape, its points added
    /// with straight runs joined (when a contour comes back to its first point, that
    /// point closes it), measured (`area`, `length`, `boxes`, centroid `cx`, `cy`) and
    /// given depth 0 and a first point inside it (`fx`, `fy`: off its longest step for a
    /// large shape, else on a vertical through its middle, else its first point), the
    /// group's box grown over it and `starts` (`i16`, by shape page slot) set. When no
    /// contour is left the group is closed and its shapes' containment settled (see
    /// [`Self::contain_depths`]), unless the point limit was passed.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn rebuild_contours(
        &mut self,
        b: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        area: Ptr,
        length: Ptr,
        boxes: Ptr,
        cx: Ptr,
        cy: Ptr,
        depth: Ptr,
        fx: Ptr,
        fy: Ptr,
        starts: Ptr,
    ) {
        let bv = self.i(b);
        let tol = self.f(CONSTS + 0x24);
        let g = self.i(group_count(bv)) + 1;
        self.set_i(group_count(bv), g);
        let v = if g <= 1 {
            1
        } else {
            self.i(group_last(bv, g - 1)) + 1
        };
        self.set_i(group_first(bv, g), v);
        let mark = self.mark();
        let q = self.alloc(4);
        let at_point = self.alloc(4);
        let sh = self.alloc(4);
        let slot = self.alloc(4);
        let runs = self.alloc(4);
        let xb = self.alloc(8);
        let yb = self.alloc(8);
        let held = self.alloc(4);
        let near = self.alloc(4);
        let len = self.alloc(4);
        let longest_at = self.alloc(4);
        let longest = self.alloc(4);
        let crossings = self.alloc(4);
        let dist = self.alloc(4);
        let group = self.alloc(4);
        let one = self.alloc(4);
        let back = self.alloc(4);
        self.set_i(one, 1);
        self.set_i(back, -1);
        self.set_i(q, self.i(point_count(bv)) + 1);
        self.point_slot(q, at_point, b);
        self.set_i(sh, self.i(shape_count(bv)) + 1);
        self.shape_slot(sh, slot, b);
        let mut mark_count = 0i32;
        let mut saved = (0i32, 0i32);
        let mut opening = true;
        loop {
            if !self.trace_contour(
                MERGE_CONTOUR,
                runs,
                MERGE_X,
                MERGE_Y,
                MERGE_KIND,
                MERGE_STARTS,
                MERGE_ENDS,
                MERGE_RUNS,
            ) {
                if self.i(POINT_OVERFLOW) == 0 {
                    let v = self.i(shape_count(bv));
                    self.set_i(group_last(bv, g), v);
                    self.set_i(group, g);
                    self.contain_depths(
                        xs,
                        ys,
                        kinds,
                        area,
                        boxes,
                        depth,
                        starts,
                        fx,
                        fy,
                        MERGE_CROSSINGS,
                        group,
                        b,
                    );
                }
                self.release(mark);
                return;
            }
            let sv = self.i(slot) as Ptr;
            let sp = starts + 2 * sv;
            self.set_h(sp - 2, (self.i(point_count(bv)) + 1) as i16);
            let nr = self.i(runs);
            let mut closing = false;
            for m in 1..=nr {
                let run = Ptr::from(self.h(MERGE_CONTOUR + 2 * (m as Ptr - 1)));
                let st = self.h(MERGE_STARTS + 2 * (run - 1)).wrapping_abs();
                let e = i32::from(self.h(MERGE_ENDS + 2 * (run - 1)));
                let last = nr == m;
                let mut i = i32::from(st);
                if m == 1 {
                    let at = Ptr::from(st.wrapping_sub(1));
                    let v = self.i(MERGE_X + 4 * at);
                    self.set_i(xb, v);
                    let v = self.i(MERGE_Y + 4 * at);
                    self.set_i(yb, v);
                    self.set_i(held, 1);
                    opening = true;
                    closing = false;
                } else {
                    i += 1;
                    if closing && last {
                        let at = e as Ptr - 1;
                        self.set_i(MERGE_X + 4 * at, saved.0);
                        self.set_i(MERGE_Y + 4 * at, saved.1);
                    }
                }
                while i <= e {
                    let at = i as Ptr - 1;
                    let (px, py, pk) = (MERGE_X + 4 * at, MERGE_Y + 4 * at, MERGE_KIND + 2 * at);
                    if opening {
                        mark_count = self.i(point_count(bv));
                    } else {
                        self.set_f(near, 10.0 * tol);
                        if !self.run_point(px, py, pk, xb, yb, held, near) {
                            let v = self.i(point_count(bv)) - 1;
                            self.set_i(point_count(bv), v);
                            self.next_point(at_point, back, b);
                            if self.i(point_count(bv)) == mark_count {
                                if last {
                                    let end = e as Ptr - 1;
                                    let v = self.i(px);
                                    self.set_i(MERGE_X + 4 * end, v);
                                    let v = self.i(py);
                                    self.set_i(MERGE_Y + 4 * end, v);
                                } else {
                                    saved = (self.i(px), self.i(py));
                                }
                                closing = true;
                            }
                        }
                    }
                    self.add_point(px, py, pk, at_point, b);
                    self.next_point(at_point, one, b);
                    i += 1;
                    opening = false;
                }
            }
            let q0 = i32::from(self.h(sp - 2));
            self.set_i(q, q0);
            self.point_slot(q, at_point, b);
            self.set_i(len, self.i(point_count(bv)) - q0 + 1);
            let at = sv - 1;
            let xv = self.i(at_point);
            let p0 = xv as Ptr - 1;
            self.measure_outline(
                xs + 4 * p0,
                ys + 4 * p0,
                kinds + 2 * p0,
                len,
                one,
                len,
                area + 4 * at,
                length + 4 * at,
                boxes + 16 * at,
                cx + 4 * at,
                cy + 4 * at,
                longest_at,
                longest,
            );
            // One past the longest step's first point, in the store.
            let past = xv + self.i(longest_at);
            self.set_h(depth + 2 * at, 0);
            let a = self.f(area + 4 * at).abs();
            let bx = boxes + 16 * at;
            if tol * 100.0 > a {
                let mut inside = false;
                if !(tol > a) {
                    let v = (self.f(bx + 8) + self.f(bx)) * 0.5;
                    self.set_f(fx + 4 * at, v);
                    self.vertical_crossings(
                        xs + 4 * p0,
                        ys + 4 * p0,
                        kinds + 2 * p0,
                        len,
                        fx + 4 * at,
                        MERGE_CROSSINGS,
                        crossings,
                    );
                    if self.i(crossings) > 1 {
                        let v = (self.f(MERGE_CROSSINGS) + self.f(MERGE_CROSSINGS + 4)) * 0.5;
                        self.set_f(fy + 4 * at, v);
                        inside = true;
                    }
                }
                if !inside {
                    let v = self.i(xs + 4 * p0);
                    self.set_i(fx + 4 * at, v);
                    let v = self.i(ys + 4 * p0);
                    self.set_i(fy + 4 * at, v);
                }
            } else {
                let w = self.f(bx) - self.f(bx + 8);
                let h = self.f(bx + 4) - self.f(bx + 12);
                let mut d = if h < w { h } else { w };
                let ll = self.f(longest);
                d = if d < ll { d } else { ll };
                d /= 100.0;
                let floor = tol * 10.0;
                self.set_f(dist, if d > floor { d } else { floor });
                let from = past as Ptr - 2;
                self.side_point(
                    fx + 4 * at,
                    fy + 4 * at,
                    area + 4 * at,
                    xs + 4 * from,
                    ys + 4 * from,
                    kinds + 2 * (past as Ptr - 1),
                    dist,
                );
            }
            self.next_point(at_point, len, b);
            self.set_h(sp, (self.i(point_count(bv)) + 1) as i16);
            let ns = self.i(shape_count(bv)) + 1;
            self.set_i(shape_count(bv), ns);
            self.set_i(shape_dirty(bv), 1);
            let gb = group_box(bv, g);
            if ns == self.i(group_first(bv, g)) {
                for k in 0..4 {
                    let v = self.i(bx + 4 * k);
                    self.set_i(gb + 4 * k, v);
                }
            } else {
                for k in 0..2 {
                    let v = self.f(bx + 4 * k);
                    if v > self.f(gb + 4 * k) {
                        self.set_f(gb + 4 * k, v);
                    }
                    let v = self.f(bx + 8 + 4 * k);
                    if self.f(gb + 8 + 4 * k) > v {
                        self.set_f(gb + 8 + 4 * k, v);
                    }
                }
            }
            self.next_shape(slot, one, b);
        }
    }
}
