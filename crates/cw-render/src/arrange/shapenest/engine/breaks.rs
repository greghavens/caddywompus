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
}
