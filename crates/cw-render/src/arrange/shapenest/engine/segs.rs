//! Box corners and the cutting of one segment against two boxes.

use super::layout::{CONSTS, WARNING};
use super::{Engine, Ptr};

impl Engine {
    /// Corner `*which` of the box at `b` (x low, y low, x high, y high): 1 is low-low,
    /// 2 high-low, 3 high-high and anything else low-high; stored at `x`, `y`.
    pub(crate) fn box_corner(&mut self, which: Ptr, b: Ptr, x: Ptr, y: Ptr) {
        let (cx, cy) = match self.i(which) {
            1 => (0, 1),
            2 => (2, 1),
            3 => (2, 3),
            _ => (0, 3),
        };
        let vx = self.i(b + 4 * cx);
        let vy = self.i(b + 4 * cy);
        self.set_i(x, vx);
        self.set_i(y, vy);
    }

    /// The corner that follows corner `*which` going round, and the side between them:
    /// stored at `next` and `side`.
    pub(crate) fn corner_next(&mut self, which: Ptr, next: Ptr, side: Ptr) {
        let (n, s) = match self.i(which) {
            1 => (1, 2),
            2 => (3, 2),
            3 => (3, 4),
            _ => (1, 4),
        };
        self.set_i(next, n);
        self.set_i(side, s);
    }

    /// Inserts the break `*at` into the descending list `xs` (with values `ys`) of `*n`
    /// entries, before the first entry from entry `*from` on that is smaller; the inserted
    /// value is interpolated from its neighbours. `*from` becomes the entry after the
    /// insertion and `*n` grows by one; with no smaller entry nothing is inserted and
    /// `*from` becomes `*n + 1`.
    pub(crate) fn insert_break(&mut self, xs: Ptr, ys: Ptr, n: Ptr, from: Ptr, at: Ptr) {
        let count = self.i(n);
        let mut j = self.i(from) as Ptr;
        if j <= count as Ptr {
            let v = self.f(at);
            loop {
                let here = self.f(xs - 4 + j * 4);
                if here <= v && v != here {
                    let jj = j as i32;
                    let mut k = count as Ptr;
                    while jj as Ptr <= k {
                        let vx = self.i(xs - 4 + k * 4);
                        self.set_i(xs + k * 4, vx);
                        let vy = self.i(ys - 4 + k * 4);
                        self.set_i(ys + k * 4, vy);
                        k -= 1;
                    }
                    let hi = j - 1;
                    let lo = j - 2;
                    let x0 = self.f(xs + lo * 4);
                    let span = self.f(xs + hi * 4) - x0;
                    let y = if !(self.f(CONSTS + 36) > span.abs()) {
                        let y0 = self.f(ys + lo * 4);
                        ((self.f(ys + hi * 4) - y0) * (v - x0)) / span + y0
                    } else {
                        (self.f(ys + hi * 4) + self.f(ys + lo * 4)) * 0.5
                    };
                    self.set_f(ys + hi * 4, y);
                    self.set_f(xs + hi * 4, v);
                    self.set_i(from, jj + 1);
                    self.set_i(n, count + 1);
                    return;
                }
                j += 1;
                if j as i32 > count {
                    break;
                }
            }
        }
        self.set_i(from, count + 1);
    }

    /// Adds to the descending break list `xs`, `ys` (`*n` entries) the positions where the
    /// segment that starts at `*xs`, offset by `*a` and by `*b`, passes the limits `*c` and
    /// `*d`: the limit passed further from the start first.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn clip_breaks(&mut self, xs: Ptr, ys: Ptr, n: Ptr, a: Ptr, b: Ptr, c: Ptr, d: Ptr) {
        let mark = self.mark();
        let two = self.int(2);
        let va = self.f(a);
        let x0 = self.f(xs);
        let vc = self.f(c);
        if vc < va + x0 {
            let vb = self.f(b);
            let vd = self.f(d);
            if vd < x0 + vb {
                if vc - vd < va - vb {
                    let t = self.real(vd - vb);
                    self.insert_break(xs, ys, n, two, t);
                    let t = self.real(self.f(c) - self.f(a));
                    self.insert_break(xs, ys, n, two, t);
                } else {
                    let t = self.real(vc - va);
                    self.insert_break(xs, ys, n, two, t);
                    let t = self.real(self.f(d) - self.f(b));
                    self.insert_break(xs, ys, n, two, t);
                }
            } else {
                let t = self.real(vc - va);
                self.insert_break(xs, ys, n, two, t);
            }
        } else {
            let vb = self.f(b);
            let vd = self.f(d);
            if vd < x0 + vb {
                let t = self.real(vd - vb);
                self.insert_break(xs, ys, n, two, t);
            }
        }
        self.release(mark);
    }

    /// Cuts the segment `xs`, `ys` (two points) where it crosses the edges of the boxes
    /// `b1` and `b2` (four values each), in x and then in y; the pieces' points go to
    /// `ox`, `oy` with their count at `on`. `*arc` other than zero is not handled and sets
    /// the warning.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn chop_segment(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        arc: Ptr,
        b1: Ptr,
        b2: Ptr,
        ox: Ptr,
        oy: Ptr,
        on: Ptr,
    ) {
        if self.i(arc) != 0 {
            self.set_i(on, 2);
            self.set_i(WARNING, 1);
            return;
        }
        let (mut first, mut second): (i16, i16) = (1, 2);
        if self.f(xs) < self.f(xs + 4) {
            std::mem::swap(&mut first, &mut second);
        }
        self.set_i(on, 2);
        let f = Ptr::from(first) - 1;
        let s = Ptr::from(second) - 1;
        let v = self.i(xs + f * 4);
        self.set_i(ox, v);
        let v = self.i(ys + f * 4);
        self.set_i(oy, v);
        let v = self.i(xs + s * 4);
        self.set_i(ox + 4, v);
        let v = self.i(ys + s * 4);
        self.set_i(oy + 4, v);
        self.clip_breaks(ox, oy, on, b1, b1 + 8, b2, b2 + 8);
        if self.f(ys + f * 4) < self.f(ys + s * 4) {
            let count = self.i(on);
            let mut hi = count as i16;
            let half = (count / 2) as i16;
            if 0 < half {
                let mut k: i16 = 0;
                loop {
                    let lo = Ptr::from(k) * 4;
                    let up = Ptr::from(hi) * 4 - 4;
                    self.swap_words(ox + lo, ox + up);
                    self.swap_words(oy + lo, oy + up);
                    hi -= 1;
                    k += 1;
                    if half < k + 1 {
                        break;
                    }
                }
            }
        }
        self.clip_breaks(oy, ox, on, b1 + 4, b1 + 12, b2 + 4, b2 + 12);
    }

    /// Swaps the 4-byte words at `a` and `b`.
    pub(crate) fn swap_words(&mut self, a: Ptr, b: Ptr) {
        let va = self.i(a);
        let vb = self.i(b);
        self.set_i(a, vb);
        self.set_i(b, va);
    }
}
