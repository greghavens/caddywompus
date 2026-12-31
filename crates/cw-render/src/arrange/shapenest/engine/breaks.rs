//! Break points: where the outlines being combined cross a step, sorted along the step
//! and laid into the outline being built (which is filled from its top slot down).

use super::inter::equal_within;
use super::layout::{CONSTS, POINT_OVERFLOW};
use super::{Engine, Ptr};

impl Engine {
    /// Shell-sorts the `*n` break points `xs`/`ys`/`kinds` along a step. A point moving
    /// down stays where it is when its kind is 0 or more and not `*group`; it passes a
    /// point of positive kind other than `*group` outright, and any other point when, by
    /// x (with `*by_x` set) or by y, that point lies above it exactly when `*x_down`
    /// (`*y_down`) is 1.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn sort_breaks(
        &mut self,
        group: Ptr,
        x_down: Ptr,
        y_down: Ptr,
        by_x: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        n: Ptr,
    ) {
        if self.i(n) <= 1 {
            return;
        }
        let mut gap = self.i(n) / 2;
        loop {
            let total = self.i(n);
            if total > gap {
                let mut first = 1;
                loop {
                    let mut at = first;
                    let mut from = gap + first;
                    loop {
                        let (c, p) = ((at - 1) as Ptr, (from - 1) as Ptr);
                        let g = self.i(group);
                        let kp = self.h(kinds + 2 * p);
                        if kp >= 0 && i32::from(kp) != g {
                            break;
                        }
                        let kc = self.h(kinds + 2 * c);
                        let pass = if kc > 0 && i32::from(kc) != g {
                            true
                        } else {
                            let above = i32::from(self.f(xs + 4 * c) > self.f(xs + 4 * p));
                            if above == self.i(x_down) && self.i(by_x) != 0 {
                                true
                            } else if self.i(by_x) != 0 {
                                false
                            } else {
                                i32::from(self.f(ys + 4 * c) > self.f(ys + 4 * p)) == self.i(y_down)
                            }
                        };
                        if !pass {
                            break;
                        }
                        for (arr, size) in [(xs, 4), (ys, 4)] {
                            let (a, b) = (self.i(arr + size * c), self.i(arr + size * p));
                            self.set_i(arr + size * c, b);
                            self.set_i(arr + size * p, a);
                        }
                        let (a, b) = (self.h(kinds + 2 * c), self.h(kinds + 2 * p));
                        self.set_h(kinds + 2 * c, b);
                        self.set_h(kinds + 2 * p, a);
                        from = at;
                        at -= gap;
                        if at <= 0 {
                            break;
                        }
                    }
                    first += 1;
                    if total < gap + first {
                        break;
                    }
                }
            }
            if gap <= 1 {
                return;
            }
            gap /= 2;
        }
    }

    /// Moves `*slot` down one; past `*floor` the outline is full: the point overflow is
    /// flagged and `true` returned. (The nester also raises a user event there, which
    /// has no counterpart here.)
    fn step_back(&mut self, slot: Ptr, floor: Ptr) -> bool {
        let v = self.i(slot).wrapping_sub(1);
        self.set_i(slot, v);
        if v < self.i(floor) {
            self.set_i(POINT_OVERFLOW, 1);
            return true;
        }
        false
    }

    /// Lays the break points `bx`/`by`/`bkinds` (`*bn` of them) of the step `sx`/`sy`
    /// (two points, or three with an arc centre when `*kind` is ±1) into the outline
    /// `ox`/`oy`/`okinds` built from the top down. The point (`*px`, `*py`) joins the
    /// breaks (as one of `*group`) when the step starts there; the breaks are sorted from
    /// the step's start along its longer axis. Each break of `*group` or of negative kind
    /// not already reached closes the outline's open run `*run` (its start slot in
    /// `starts`, its last in `ends`): the step's arc centre when it has one, then the
    /// break twice, opening a new run; a break where the outline already stands opens a
    /// new run on that point unless the run is empty. The breaks other than `*group`'s
    /// are kept, with negative kinds made positive, and `*bn` counts them. The step's
    /// start then follows (with its arc centre) unless the outline already stands there.
    /// Gives up (leaving `*bn`) when the outline runs below slot `*floor`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn lay_breaks(
        &mut self,
        sx: Ptr,
        sy: Ptr,
        kind: Ptr,
        group: Ptr,
        bx: Ptr,
        by: Ptr,
        bkinds: Ptr,
        bn: Ptr,
        ox: Ptr,
        oy: Ptr,
        okinds: Ptr,
        starts: Ptr,
        ends: Ptr,
        run: Ptr,
        px: Ptr,
        py: Ptr,
        floor: Ptr,
    ) {
        let tol = CONSTS + 0x24;
        let arc = |e: &Self| e.h(kind).wrapping_abs() == 1;
        let (xe, ye) = if arc(self) {
            (self.f(sx + 8), self.f(sy + 8))
        } else {
            (self.f(sx + 4), self.f(sy + 4))
        };
        let (x0, y0) = (self.f(sx), self.f(sy));
        let mark = self.mark();
        let y_down = self.int(i32::from(y0 > ye));
        let x_down = self.int(i32::from(x0 > xe));
        let by_x = self.int(i32::from((x0 - xe).abs() > (y0 - ye).abs()));
        let slot = self.alloc(4);
        let slot2 = self.alloc(4);
        let j = (self.h(starts + 2 * self.i(run) as Ptr) as Ptr) - 1;
        let mut y_prev = self.f(oy + 4 * j);
        let mut x_prev = self.f(ox + 4 * j);
        if equal_within(self.f(sx), self.f(px), self.f(tol))
            && equal_within(self.f(sy), self.f(py), self.f(tol))
        {
            let m = self.i(bn);
            self.set_i(bn, m + 1);
            let m = m as Ptr;
            let v = self.i(px);
            self.set_i(bx + 4 * m, v);
            let v = self.i(py);
            self.set_i(by + 4 * m, v);
            let g = self.i(group) as i16;
            self.set_h(bkinds + 2 * m, g);
        }
        self.sort_breaks(group, x_down, y_down, by_x, bx, by, bkinds, bn);
        // Puts (x, y, kind) in outline slot `s`.
        let put = |e: &mut Self, s: i32, x: f32, y: f32, k: i16| {
            let j = (s - 1) as Ptr;
            e.set_f(ox + 4 * j, x);
            e.set_f(oy + 4 * j, y);
            e.set_h(okinds + 2 * j, k);
        };
        let n = self.i(bn);
        let mut kept = 0i32;
        for i in 0..n.max(0) as Ptr {
            let v = self.h(bkinds + 2 * i);
            let fresh = if i32::from(v) == self.i(group) {
                Some(0)
            } else if v < 0 {
                Some(v.wrapping_neg())
            } else {
                None
            };
            if let Some(nv) = fresh {
                self.set_h(bkinds + 2 * i, nv);
                let at_prev = equal_within(self.f(bx + 4 * i), x_prev, self.f(tol))
                    && equal_within(self.f(by + 4 * i), y_prev, self.f(tol));
                if at_prev {
                    let d = self.i(run) as Ptr;
                    let e0 = self.h(starts + 2 * d);
                    if self.h(ends + 2 * d) != e0 {
                        self.set_i(run, d as i32 + 1);
                        self.set_i(slot, i32::from(e0));
                        self.set_i(slot2, i32::from(e0));
                        if self.step_back(slot2, floor) {
                            self.release(mark);
                            return;
                        }
                        let s = self.i(slot2);
                        put(self, s, x_prev, y_prev, 0);
                        let d = self.i(run) as Ptr;
                        self.set_h(ends + 2 * d, s as i16);
                        self.set_h(starts + 2 * d, s as i16);
                    }
                } else {
                    x_prev = self.f(bx + 4 * i);
                    y_prev = self.f(by + 4 * i);
                    let d = self.i(run);
                    self.set_i(run, d + 1);
                    let s = i32::from(self.h(starts + 2 * d as Ptr));
                    self.set_i(slot, s);
                    if arc(self) {
                        if self.step_back(slot, floor) {
                            self.release(mark);
                            return;
                        }
                        let s = self.i(slot);
                        let k = self.h(kind);
                        put(self, s, self.f(sx + 4), self.f(sy + 4), k);
                    }
                    if self.step_back(slot, floor) {
                        self.release(mark);
                        return;
                    }
                    let s = self.i(slot);
                    let d = self.i(run) as Ptr;
                    self.set_h(starts + 2 * (d - 1), s as i16);
                    put(self, s, x_prev, y_prev, 0);
                    self.set_i(slot2, s);
                    if self.step_back(slot2, floor) {
                        self.release(mark);
                        return;
                    }
                    let s2 = self.i(slot2);
                    put(self, s2, x_prev, y_prev, 0);
                    let d = self.i(run) as Ptr;
                    self.set_h(ends + 2 * d, s2 as i16);
                    self.set_h(starts + 2 * d, s2 as i16);
                }
            }
            let v = self.h(bkinds + 2 * i);
            if v != 0 {
                let k = kept as Ptr;
                self.set_h(bkinds + 2 * k, v);
                let x = self.i(bx + 4 * i);
                self.set_i(bx + 4 * k, x);
                let y = self.i(by + 4 * i);
                self.set_i(by + 4 * k, y);
                kept += 1;
            }
        }
        let reached = equal_within(x_prev, self.f(sx), self.f(tol))
            && equal_within(y_prev, self.f(sy), self.f(tol));
        if !reached {
            let s = i32::from(self.h(starts + 2 * self.i(run) as Ptr));
            self.set_i(slot, s);
            if arc(self) {
                if self.step_back(slot, floor) {
                    self.release(mark);
                    return;
                }
                let s = self.i(slot);
                let k = self.h(kind);
                put(self, s, self.f(sx + 4), self.f(sy + 4), k);
            }
            if self.step_back(slot, floor) {
                self.release(mark);
                return;
            }
            let s = self.i(slot);
            self.set_h(starts + 2 * self.i(run) as Ptr, s as i16);
            put(self, s, self.f(sx), self.f(sy), 0);
        }
        self.set_i(bn, kept);
        self.release(mark);
    }

    /// Finds where the step `sx`/`sy` (kind `*kind`; an arc's points run start, centre,
    /// end) crosses the outline `ox`/`oy`/`okinds` over the segments starting at slots
    /// `*from` to `*to` − 1, and appends the crossings to `bx`/`by`/`bkinds` from `*bn`
    /// on, each with the negated slot as its kind. A crossing that lands on an end of
    /// the step or of the segment takes that end's exact position. A step lying on a
    /// segment (the same line, or the same arc) is not broken at all. Where the step
    /// runs along a segment it touches only at its ends, those ends stay unbroken: the
    /// crossings there are dropped, and so, at the close, is every break on such an end
    /// whose kind is negative or `*group`. An arc step's centre and end trade places
    /// while it is examined (and are left traded when it lies on an arc segment).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn find_breaks(
        &mut self,
        sx: Ptr,
        sy: Ptr,
        kind: Ptr,
        group: Ptr,
        ox: Ptr,
        oy: Ptr,
        okinds: Ptr,
        from: Ptr,
        to: Ptr,
        bx: Ptr,
        by: Ptr,
        bkinds: Ptr,
        bn: Ptr,
    ) {
        let tol = self.f(CONSTS + 0x24);
        let eq = |e: &Self, a: Ptr, b: Ptr| equal_within(e.f(a), e.f(b), tol);
        let at = |e: &Self, ax: Ptr, ay: Ptr, px: Ptr, py: Ptr| eq(e, ax, px) && eq(e, ay, py);
        let is_arc = |e: &Self, p: Ptr| e.h(p).wrapping_abs() == 1;
        let arc_step = is_arc(self, kind);
        let mark = self.mark();
        let ends_x = self.alloc(8);
        let ends_y = self.alloc(8);
        let count = self.alloc(4);
        let checked = self.int(0);
        let mut kept = [false; 2];
        if arc_step {
            self.swap_words(sx + 4, sx + 8);
            self.swap_words(sy + 4, sy + 8);
        }
        let first = self.i(from);
        let stop = self.i(to);
        let mut i = first;
        while i < stop {
            let s = i as Ptr;
            let (px, py) = (ox + 4 * (s - 1), oy + 4 * (s - 1));
            if is_arc(self, okinds + 2 * (s - 1)) {
                i += 1;
                continue;
            }
            let seg_arc = is_arc(self, okinds + 2 * s);
            let n0 = self.i(bn) as Ptr;
            let (xo, yo) = (bx + 4 * n0, by + 4 * n0);
            let (cx, cy) = (ox + 4 * s, oy + 4 * s);
            if seg_arc {
                for (d, k) in [(ends_x, ox), (ends_y, oy)] {
                    let v = self.i(k + 4 * (s - 1));
                    self.set_i(d, v);
                    let v = self.i(k + 4 * (s + 1));
                    self.set_i(d + 4, v);
                }
            }
            let hit = match (arc_step, seg_arc) {
                (true, true) => self.arc_arc(
                    sx,
                    sy,
                    sx + 8,
                    sy + 8,
                    ends_x,
                    ends_y,
                    cx,
                    cy,
                    xo,
                    yo,
                    count,
                    checked,
                ),
                (true, false) => {
                    self.line_arc(px, py, sx, sy, sx + 8, sy + 8, xo, yo, count, checked)
                }
                (false, true) => {
                    self.line_arc(sx, sy, ends_x, ends_y, cx, cy, xo, yo, count, checked)
                }
                (false, false) => self.line_cross(sx, sy, px, py, xo, yo, count, checked),
            };
            let span: Ptr = if seg_arc { 2 } else { 1 };
            if !hit {
                i += 1;
                continue;
            }
            let pair_same = |e: &Self| {
                let n = e.i(bn) as Ptr;
                at(
                    e,
                    bx + 4 * n,
                    by + 4 * n,
                    bx + 4 * (n + 1),
                    by + 4 * (n + 1),
                )
            };
            let mut record = true;
            if arc_step && seg_arc && self.i(count) == 2 {
                if eq(self, sx + 8, cx) && eq(self, sy + 8, cy) {
                    let (ex0, ex1, ey0, ey1) = (ends_x, ends_x + 4, ends_y, ends_y + 4);
                    let forward = eq(self, sx, ex0)
                        && eq(self, sx + 4, ex1)
                        && eq(self, sy, ey0)
                        && eq(self, sy + 4, ey1);
                    let backward = eq(self, sx, ex1)
                        && eq(self, sx + 4, ex0)
                        && eq(self, sy, ey1)
                        && eq(self, sy + 4, ey0);
                    if forward || backward {
                        self.release(mark);
                        return;
                    }
                }
                if !pair_same(self) {
                    self.set_i(count, 0);
                    let n = self.i(bn) as Ptr;
                    for (k, flag) in kept.iter_mut().enumerate() {
                        let k = k as Ptr;
                        for j in 1..=2 {
                            if !*flag {
                                let q = j + n - 1;
                                *flag = at(self, bx + 4 * q, by + 4 * q, sx + 4 * k, sy + 4 * k);
                            }
                        }
                    }
                    record = false;
                }
            } else if !arc_step && !seg_arc && self.i(count) == 2 {
                let mut on = [false; 4];
                for k in 0..2 {
                    for m in 0..2 {
                        on[(k + 2 * m) as usize] =
                            at(self, sx + 4 * k, sy + 4 * k, px + 4 * m, py + 4 * m);
                    }
                }
                if (on[0] && on[3]) || (on[2] && on[1]) {
                    self.release(mark);
                    return;
                }
                if !pair_same(self) {
                    for k in 0..2usize {
                        if !(on[k] || on[k + 2]) {
                            continue;
                        }
                        let (ex, ey) = (sx + 4 * k as Ptr, sy + 4 * k as Ptr);
                        let c = self.i(count);
                        let n = self.i(bn) as Ptr;
                        let q = c as Ptr + n - 1;
                        if at(self, bx + 4 * q, by + 4 * q, ex, ey) {
                            self.set_i(count, c - 1);
                            kept[k] = true;
                        } else if c == 2 && at(self, bx + 4 * n, by + 4 * n, ex, ey) {
                            let v = self.i(bx + 4 * (n + 1));
                            self.set_i(bx + 4 * n, v);
                            let v = self.i(by + 4 * (n + 1));
                            self.set_i(by + 4 * n, v);
                            self.set_i(count, 1);
                            kept[k] = true;
                        }
                    }
                }
            }
            if record {
                let c = self.i(count);
                let (qx, qy) = (ox + 4 * (s - 1 + span), oy + 4 * (s - 1 + span));
                for _ in 0..c.max(0) {
                    let j = self.i(bn);
                    self.set_i(bn, j.wrapping_add(1));
                    let j = j as Ptr;
                    self.set_h(bkinds + 2 * j, (i as i16).wrapping_neg());
                    let (tx, ty) = (bx + 4 * j, by + 4 * j);
                    let snap = [(sx, sy), (sx + 4, sy + 4), (px, py), (qx, qy)]
                        .into_iter()
                        .find(|&(ax, ay)| at(self, ax, ay, tx, ty));
                    if let Some((ax, ay)) = snap {
                        let v = self.i(ax);
                        self.set_i(tx, v);
                        let v = self.i(ay);
                        self.set_i(ty, v);
                    }
                }
            }
            i += 1;
        }
        if kept[0] || kept[1] {
            let n = self.i(bn);
            let g = self.i(group);
            let mut out: Ptr = 0;
            for j in 0..n.max(0) as Ptr {
                let bk = self.h(bkinds + 2 * j);
                let (tx, ty) = (bx + 4 * j, by + 4 * j);
                let ours = bk < 0 || i32::from(bk) == g;
                let on_end = |e: &Self, k: Ptr| at(e, tx, ty, sx + 4 * k, sy + 4 * k);
                if ours && ((kept[0] && on_end(self, 0)) || (kept[1] && on_end(self, 1))) {
                    continue;
                }
                let v = self.i(tx);
                self.set_i(bx + 4 * out, v);
                let v = self.i(ty);
                self.set_i(by + 4 * out, v);
                self.set_h(bkinds + 2 * out, bk);
                out += 1;
            }
            self.set_i(bn, out as i32);
        }
        if is_arc(self, kind) {
            self.swap_words(sx + 4, sx + 8);
            self.swap_words(sy + 4, sy + 8);
        }
        self.release(mark);
    }
}
