//! Splitting outline steps where other steps cross them.

use super::inter::equal_within;
use super::layout::CONSTS;
use super::{Engine, Ptr};

impl Engine {
    /// Whether (`*x`, `*y`) and (`*u`, `*v`) are the same point within the tolerance.
    fn same_point(&self, x: Ptr, y: Ptr, u: Ptr, v: Ptr) -> bool {
        let tol = self.f(CONSTS + 0x24);
        equal_within(self.f(x), self.f(u), tol) && equal_within(self.f(y), self.f(v), tol)
    }

    /// Finds where the step `xs`/`ys` (a line, or with `*kind` ±1 an arc given as start,
    /// centre, end) crosses the outline steps from point `*first` to point `*last` of
    /// `px`/`py`/`pk` (a point of kind ±1 is the centre of an arc from the point before to
    /// the point after). Each crossing is added at `*count` to `ox`/`oy`, tagged in `tags`
    /// (`i16`) with the outline point it was found from, negated, and snapped onto any
    /// step end it lies on. Where the step runs along an outline step the ends it shares
    /// are noted, and afterwards crossings at those ends are dropped unless tagged with
    /// another owner than `*owner`; a step lying wholly on an outline step stops the search
    /// with nothing dropped (an arc step is then left with its centre and end swapped).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn split_step(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kind: Ptr,
        owner: Ptr,
        px: Ptr,
        py: Ptr,
        pk: Ptr,
        first: Ptr,
        last: Ptr,
        ox: Ptr,
        oy: Ptr,
        tags: Ptr,
        count: Ptr,
    ) {
        let mark = self.mark();
        let arc = self.h(kind).wrapping_abs() == 1;
        let swap = |e: &mut Self| {
            for p in [xs, ys] {
                let a = e.i(p + 4);
                let b = e.i(p + 8);
                e.set_i(p + 4, b);
                e.set_i(p + 8, a);
            }
        };
        if arc {
            swap(self);
        }
        let n = self.alloc(4);
        let mode = self.int(0);
        let ex = self.alloc(8);
        let ey = self.alloc(8);
        let mut shared = [false; 2];
        let lo = self.i(first);
        let hi = self.i(last);
        if lo < hi {
            for k in lo..hi {
                let kp = k as Ptr;
                let at = |o: Ptr, j: Ptr| o + 4 * (kp - 1 + j);
                if self.h(pk + 2 * (kp - 1)).wrapping_abs() == 1 {
                    continue;
                }
                let next_arc = self.h(pk + 2 * kp).wrapping_abs() == 1;
                let c = self.i(count) as Ptr;
                let (wx, wy) = (ox + 4 * c, oy + 4 * c);
                let step: Ptr;
                let met = if next_arc {
                    for (d, s) in [(ex, px), (ey, py)] {
                        let v = self.i(at(s, 0));
                        self.set_i(d, v);
                        let v = self.i(at(s, 2));
                        self.set_i(d + 4, v);
                    }
                    step = 2;
                    if arc {
                        self.arc_arc(
                            xs,
                            ys,
                            xs + 8,
                            ys + 8,
                            ex,
                            ey,
                            at(px, 1),
                            at(py, 1),
                            wx,
                            wy,
                            n,
                            mode,
                        )
                    } else {
                        self.line_arc(xs, ys, ex, ey, at(px, 1), at(py, 1), wx, wy, n, mode)
                    }
                } else {
                    step = 1;
                    if arc {
                        self.line_arc(
                            at(px, 0),
                            at(py, 0),
                            xs,
                            ys,
                            xs + 8,
                            ys + 8,
                            wx,
                            wy,
                            n,
                            mode,
                        )
                    } else {
                        self.line_cross(xs, ys, at(px, 0), at(py, 0), wx, wy, n, mode)
                    }
                };
                if !met {
                    continue;
                }
                let pair = self.i(n) == 2 && next_arc == arc;
                if pair {
                    let coincide = self.same_point(wx, wy, wx + 4, wy + 4);
                    if arc {
                        if self.same_point(xs + 8, ys + 8, at(px, 1), at(py, 1)) {
                            let t = self.f(CONSTS + 0x24);
                            let eq = |e: &Self, a: Ptr, b: Ptr| equal_within(e.f(a), e.f(b), t);
                            if eq(self, xs, ex)
                                && eq(self, xs + 4, ex + 4)
                                && eq(self, ys, ey)
                                && eq(self, ys + 4, ey + 4)
                            {
                                self.release(mark);
                                return;
                            }
                            if eq(self, xs, ex + 4)
                                && eq(self, xs + 4, ex)
                                && eq(self, ys, ey + 4)
                                && eq(self, ys + 4, ey)
                            {
                                self.release(mark);
                                return;
                            }
                        }
                        if !coincide {
                            self.set_i(n, 0);
                            for (i, s) in shared.iter_mut().enumerate() {
                                let i = i as Ptr;
                                for j in 0..2 {
                                    if !*s {
                                        *s = self.same_point(
                                            wx + 4 * j,
                                            wy + 4 * j,
                                            xs + 4 * i,
                                            ys + 4 * i,
                                        );
                                    }
                                }
                            }
                            continue;
                        }
                    } else {
                        let mut on = [false; 4];
                        for i in 0..2 {
                            for j in 0..2 {
                                on[(i + 2 * j) as usize] =
                                    self.same_point(xs + 4 * i, ys + 4 * i, at(px, j), at(py, j));
                            }
                        }
                        if (on[0] && on[3]) || (on[2] && on[1]) {
                            self.release(mark);
                            return;
                        }
                        if !coincide {
                            for i in 0..2usize {
                                let got = self.i(n);
                                if on[i] || on[i + 2] {
                                    let ip = i as Ptr;
                                    let lw = got as Ptr - 1;
                                    if self.same_point(
                                        wx + 4 * lw,
                                        wy + 4 * lw,
                                        xs + 4 * ip,
                                        ys + 4 * ip,
                                    ) {
                                        self.set_i(n, got - 1);
                                        shared[i] = true;
                                    } else if got == 2
                                        && self.same_point(wx, wy, xs + 4 * ip, ys + 4 * ip)
                                    {
                                        let v = self.i(wx + 4);
                                        self.set_i(wx, v);
                                        let v = self.i(wy + 4);
                                        self.set_i(wy, v);
                                        self.set_i(n, 1);
                                        shared[i] = true;
                                    }
                                }
                            }
                        }
                    }
                }
                let got = self.i(n);
                for _ in 0..got.max(0) {
                    let c = self.i(count);
                    self.set_i(count, c + 1);
                    let cp = c as Ptr;
                    self.set_h(tags + 2 * cp, (k as i16).wrapping_neg());
                    let (wx, wy) = (ox + 4 * cp, oy + 4 * cp);
                    let snap = [
                        (xs, ys),
                        (xs + 4, ys + 4),
                        (at(px, 0), at(py, 0)),
                        (at(px, step), at(py, step)),
                    ];
                    for (sx, sy) in snap {
                        if self.same_point(sx, sy, wx, wy) {
                            let v = self.i(sx);
                            self.set_i(wx, v);
                            let v = self.i(sy);
                            self.set_i(wy, v);
                            break;
                        }
                    }
                }
            }
            if shared[0] || shared[1] {
                let total = self.i(count);
                let own = self.i(owner);
                let mut kept = 0;
                for e in 0..total.max(0) as Ptr {
                    let tag = self.h(tags + 2 * e);
                    let mine = tag < 0 || i32::from(tag) == own;
                    let drop = (0..2).any(|i| {
                        shared[i as usize]
                            && self.same_point(ox + 4 * e, oy + 4 * e, xs + 4 * i, ys + 4 * i)
                            && mine
                    });
                    if !drop {
                        let kp = kept as Ptr;
                        let v = self.i(ox + 4 * e);
                        self.set_i(ox + 4 * kp, v);
                        let v = self.i(oy + 4 * e);
                        self.set_i(oy + 4 * kp, v);
                        self.set_h(tags + 2 * kp, tag);
                        kept += 1;
                    }
                }
                self.set_i(count, kept);
            }
        }
        if arc {
            swap(self);
        }
        self.release(mark);
    }
}
