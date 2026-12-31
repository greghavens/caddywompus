//! Where a vertical line crosses a stretch of outline, and the best part position along the
//! stretches a part slides on.

use super::fit::{max_ss, min_ss};
use super::layout::CONSTS;
use super::{Engine, Ptr};

impl Engine {
    /// Where the vertical line `x = *x` crosses the stretch `xs`, `ys` (two points; `*arc`
    /// nonzero makes it an arc about its second point turning that way): the lower crossing
    /// goes to `y` and the result tells whether there is one. `*dy` and `*dx` are the
    /// stretch's rise and run.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn cross_at(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        dx: Ptr,
        dy: Ptr,
        x: Ptr,
        y: Ptr,
        arc: Ptr,
    ) -> bool {
        if self.i(arc) == 0 {
            let x0 = self.f(xs);
            let v = self.f(x);
            let inside = if !(x0 > v) && self.f(xs + 4) >= v {
                true
            } else {
                !(v < self.f(xs + 4)) && !(x0 < v)
            };
            if !inside {
                return false;
            }
            let run = self.f(dx);
            let r = if self.f(CONSTS + 36) > run.abs() {
                min_ss(self.f(ys), self.f(ys + 4))
            } else {
                ((v - x0) * self.f(dy)) / run + self.f(ys)
            };
            self.set_f(y, r);
            true
        } else {
            let mark = self.mark();
            let hits = self.alloc(8);
            let count = self.alloc(4);
            self.arc_cross(xs, ys, arc, x, hits, count);
            let n = self.i(count);
            let found = n != 0;
            if found {
                let r = if n == 1 {
                    self.f(hits)
                } else {
                    min_ss(self.f(hits), self.f(hits + 4))
                };
                self.set_f(y, r);
            }
            self.release(mark);
            found
        }
    }

    /// Where the vertical line `x = *x` crosses the arc from `(xs[0], ys[0])` about the
    /// centre `(xs[1], ys[1])` turning `*dir`: the crossings go to `ys_out` (two values) and
    /// their count to `count` (2 when both stand, 1 when the first value holds the one on
    /// the arc).
    pub(crate) fn arc_cross(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        dir: Ptr,
        x: Ptr,
        ys_out: Ptr,
        count: Ptr,
    ) {
        let cx = self.f(xs + 4);
        let rx = self.f(xs) - cx;
        let cy = self.f(ys + 4);
        let ry = self.f(ys) - cy;
        let r2 = rx * rx + ry * ry;
        let c = self.f(x) - cx;
        let c2 = c * c;
        if !(r2 > c2) {
            self.set_i(count, 0);
            return;
        }
        let (ya, yb) = if 0.001f32 > c2 {
            let y = cy + r2.sqrt();
            (y, y)
        } else {
            let s = (r2 - c2).sqrt();
            let t = (c / c2) * s;
            (cy + t, cy - t)
        };
        self.set_f(ys_out, ya);
        self.set_f(ys_out + 4, yb);
        if (self.f(xs) - self.f(xs + 4)).abs() <= 0.001f32 {
            self.set_i(count, 2);
            return;
        }
        let (turn, hi, lo) = if self.f(xs + 4) > self.f(xs) {
            (self.i(dir), 2, 1)
        } else {
            (self.i(dir).wrapping_neg(), 1, 2)
        };
        self.set_i(count, 1);
        let v = self.f(x);
        let at = |e: &Self, k: Ptr| e.f(xs + 4 * (k - 1));
        let lower = |e: &mut Self| {
            let m = min_ss(e.f(ys_out), e.f(ys_out + 4));
            e.set_f(ys_out, m);
        };
        let upper = |e: &mut Self| {
            let m = max_ss(e.f(ys_out), e.f(ys_out + 4));
            e.set_f(ys_out, m);
        };
        if !(at(self, lo) >= v) {
            if v > at(self, hi) {
                self.set_i(count, i32::from(turn != 1) * 2);
            } else if turn == 1 {
                lower(self);
            } else {
                upper(self);
            }
        } else if !(at(self, hi) >= v) {
            if turn == 1 {
                upper(self);
            } else {
                lower(self);
            }
        } else {
            self.set_i(count, i32::from(turn == 1) * 2);
        }
    }

    /// The best position for the part along the stretch `xs`, `ys` (`*n` points; `*dx`,
    /// `*dy` the run and rise of its first segment, `*arc` its arc turn): the places where
    /// the region's sides `*side` and `*side + 2`, less the part's, meet the stretch and
    /// its ends are scored in pairs, and the best goes to `ox`, `oy` with its score at
    /// `score` and side scores at `sx`, `sy`. `region` and `part` are the region and part
    /// boxes; the other arguments pass to the pairwise scoring.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn best_on_stretch(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        dx: Ptr,
        dy: Ptr,
        arc: Ptr,
        n: Ptr,
        region: Ptr,
        part: Ptr,
        side: Ptr,
        rest: [Ptr; 12],
        score: Ptr,
        ox: Ptr,
        oy: Ptr,
        sx: Ptr,
        sy: Ptr,
    ) {
        let mark = self.mark();
        let px = self.alloc(12);
        let py = self.alloc(12);
        let s = self.i(side) as Ptr;
        let w = self.f(region + 4 * (s + 1)) - self.f(part + 4 * (s + 1));
        self.set_f(ox, w);
        let mut found = 0 as Ptr;
        if self.cross_at(xs, ys, dx, dy, ox, oy, arc) {
            let v = self.f(ox);
            self.set_f(px, v);
            let v = self.f(oy);
            self.set_f(py, v);
            found = 1;
        }
        let s = self.i(side) as Ptr;
        let w = self.f(region + 4 * (s - 1)) - self.f(part + 4 * (s - 1));
        self.set_f(ox, w);
        let pair = |e: &mut Self, a: Ptr, b: Ptr| {
            e.best_of_two(
                ox,
                oy,
                score,
                px + 4 * a,
                py + 4 * a,
                px + 4 * b,
                py + 4 * b,
                region,
                part,
                side,
                rest[0],
                rest[1],
                rest[2],
                rest[3],
                rest[4],
                rest[5],
                rest[6],
                rest[7],
                rest[8],
                rest[9],
                rest[10],
                rest[11],
                sx,
                sy,
            );
        };
        if self.cross_at(xs, ys, dx, dy, ox, oy, arc) {
            let v = self.f(ox);
            self.set_f(px + 4 * found, v);
            let v = self.f(oy);
            self.set_f(py + 4 * found, v);
            if found + 1 > 1 {
                pair(self, 0, 1);
                self.release(mark);
                return;
            }
            let v = self.f(xs);
            self.set_f(px + 4 * (found + 1), v);
            let v = self.f(ys);
            self.set_f(py + 4 * (found + 1), v);
            let last = self.i(n) as Ptr - 1;
            let v = self.f(xs + 4 * last);
            self.set_f(px + 4 * (found + 2), v);
            let v = self.f(ys + 4 * last);
            self.set_f(py + 4 * (found + 2), v);
            pair(self, 0, 1);
        } else {
            let v = self.f(xs);
            self.set_f(px + 4 * found, v);
            let v = self.f(ys);
            self.set_f(py + 4 * found, v);
            let last = self.i(n) as Ptr - 1;
            let v = self.f(xs + 4 * last);
            self.set_f(px + 4 * (found + 1), v);
            let v = self.f(ys + 4 * last);
            self.set_f(py + 4 * (found + 1), v);
            pair(self, 0, 1);
            if found <= 0 {
                self.release(mark);
                return;
            }
        }
        let v = self.f(ox);
        self.set_f(px + 4, v);
        let v = self.f(oy);
        self.set_f(py + 4, v);
        pair(self, 1, 2);
        self.release(mark);
    }
}
