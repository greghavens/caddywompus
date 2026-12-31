//! Splitting outline steps where other steps cross them.

use super::inter::{equal_within, seg_box};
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

    /// Whether box `a` (x high, y high, x low, y low at `a`) touches box `b` widened by
    /// `w` on every side.
    fn box_touches(&self, a: [f32; 4], b: Ptr, w: f32) -> bool {
        let lo_x = self.f(b + 8) - w;
        let lo_y = self.f(b + 12) - w;
        let hi_x = w + self.f(b);
        let hi_y = w + self.f(b + 4);
        !(a[0] < lo_x) && a[2] <= hi_x && !(a[1] < lo_y) && a[3] <= hi_y
    }

    /// Splits the steps of one shape where the steps of another cross them. The first
    /// shape has box `box1`, points `rec1[0]` to `rec1[1]` (`i16`) in store `*b1` whose
    /// window is `x1`/`y1`/`k1`; the second likewise from `box2`, `rec2`, `x2`/`y2`/`k2`
    /// and `*b2`. When the boxes touch, every step of the first shape whose box touches
    /// the second's box (widened by five tolerances) is split by [`Self::split_step`]
    /// against all of the second shape; each crossing found is added at `*count` to
    /// `ox`/`oy` with the step's number in the shape (`steps`), the outline point of the
    /// second shape it was found from (`tags`) and `-*owner` (`owners`), all `i16`. Arc
    /// steps take their box from the second store's window, as the original does.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn split_shape(
        &mut self,
        box1: Ptr,
        rec1: Ptr,
        x1: Ptr,
        y1: Ptr,
        k1: Ptr,
        b1: Ptr,
        owner: Ptr,
        box2: Ptr,
        rec2: Ptr,
        x2: Ptr,
        y2: Ptr,
        k2: Ptr,
        b2: Ptr,
        ox: Ptr,
        oy: Ptr,
        steps: Ptr,
        tags: Ptr,
        owners: Ptr,
        count: Ptr,
    ) {
        let tol = self.f(CONSTS + 0x24);
        let a = [
            self.f(box1),
            self.f(box1 + 4),
            self.f(box1 + 8),
            self.f(box1 + 12),
        ];
        if !self.box_touches(a, box2, tol) {
            return;
        }
        let mark = self.mark();
        let n1 = self.int(i32::from(self.h(rec1 + 2)) - 1);
        let s1 = self.alloc(4);
        self.point_slot(n1, s1, b1);
        let back1 = self.i(n1) - i32::from(self.h(rec1));
        let step = self.int(i32::from(self.h(rec1)) - self.i(n1));
        self.next_point(s1, step, b1);
        let n2 = self.int(i32::from(self.h(rec2 + 2)) - 1);
        let s2 = self.alloc(4);
        self.point_slot(n2, s2, b2);
        let span2 = self.i(n2) - i32::from(self.h(rec2));
        let step = self.int(i32::from(self.h(rec2)) - self.i(n2));
        self.next_point(s2, step, b2);
        let last2 = self.int(span2 + 1);
        let start = self.i(s1);
        let end = back1 + start;
        let k = self.int(start);
        let one = self.int(1);
        let found = self.int(0);
        while self.i(k) < end {
            let kv = self.i(k) as Ptr;
            let here_arc = self.h(k1 + 2 * (kv - 1)).wrapping_abs() == 1;
            if !here_arc {
                let bx = if self.h(k1 + 2 * kv).wrapping_abs() == 1 {
                    let (p, q) = (kv - 1, kv + 1);
                    seg_box(
                        self.f(x2 + 4 * p),
                        self.f(y2 + 4 * p),
                        self.f(x2 + 4 * q),
                        self.f(y2 + 4 * q),
                        tol,
                    )
                } else {
                    let (p, q) = (kv - 1, kv);
                    seg_box(
                        self.f(x1 + 4 * p),
                        self.f(y1 + 4 * p),
                        self.f(x1 + 4 * q),
                        self.f(y1 + 4 * q),
                        tol,
                    )
                };
                if self.box_touches(bx, box2, 5.0 * tol) {
                    self.set_i(found, 0);
                    let c = self.i(count) as Ptr;
                    let s = self.i(s2) as Ptr - 1;
                    self.split_step(
                        x1 + 4 * (kv - 1),
                        y1 + 4 * (kv - 1),
                        k1 + 2 * kv,
                        k,
                        x2 + 4 * s,
                        y2 + 4 * s,
                        k2 + 2 * s,
                        one,
                        last2,
                        ox + 4 * c,
                        oy + 4 * c,
                        tags + 2 * c,
                        found,
                    );
                    let got = self.i(found);
                    if 0 < got {
                        let num = (self.i(k) as i16)
                            .wrapping_add(1)
                            .wrapping_sub(start as i16);
                        let who = (self.i(owner) as i16).wrapping_neg();
                        let c0 = self.i(count);
                        for e in c0..c0 + got {
                            let e = e as Ptr;
                            self.set_h(steps + 2 * e, num);
                            let t = self.h(tags + 2 * e).wrapping_neg();
                            self.set_h(tags + 2 * e, t);
                            self.set_h(owners + 2 * e, who);
                        }
                        self.set_i(count, c0 + got);
                    }
                }
            }
            let v = self.i(k) + 1;
            self.set_i(k, v);
        }
        self.release(mark);
    }

    /// Shell-sorts the `*n` crossings at `xs`/`ys` (with their `i16` fields `a`, `b` and
    /// `tags`) along the outline `ox`/`oy`/`ok`: a crossing tagged `*owner` or negative is
    /// placed by its `b` field, any other by its `a` field, and two at the same outline
    /// point go in the direction of that point's step, by x when the step runs more along
    /// x and by y otherwise. Crossings tagged with another positive owner are not moved
    /// past.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn sort_crossings(
        &mut self,
        owner: Ptr,
        xs: Ptr,
        ys: Ptr,
        a: Ptr,
        b: Ptr,
        tags: Ptr,
        ox: Ptr,
        oy: Ptr,
        ok: Ptr,
        n: Ptr,
    ) {
        let total = self.i(n);
        if total <= 1 {
            return;
        }
        let mut gap = total / 2;
        loop {
            let n = self.i(n);
            let mut i = gap + 1;
            while i <= n {
                let mut u = i as Ptr;
                let mut m = (i - gap) as Ptr;
                loop {
                    let own = self.i(owner);
                    let tu = i32::from(self.h(tags + 2 * (u - 1)));
                    if 0 <= tu && tu != own {
                        break;
                    }
                    let tm = i32::from(self.h(tags + 2 * (m - 1)));
                    let swap = if 0 < tm && own != tm {
                        true
                    } else {
                        let km = i32::from(self.h(if own == tm { b } else { a } + 2 * (m - 1)));
                        let ku = i32::from(self.h(if tu == own { b } else { a } + 2 * (u - 1)));
                        if km == ku {
                            let k = km as Ptr;
                            let arc = Ptr::from(self.h(ok + 2 * k).wrapping_abs() == 1);
                            let xa = self.f(ox + 4 * (k - 1));
                            let xb = self.f(ox + 4 * (k + arc));
                            let ya = self.f(oy + 4 * (k - 1));
                            let yb = self.f(oy + 4 * (k + arc));
                            let dx = (xa - xb).abs();
                            let dy = (ya - yb).abs();
                            if dx > dy {
                                (self.f(xs + 4 * (m - 1)) > self.f(xs + 4 * (u - 1))) == (xb > xa)
                            } else {
                                (self.f(ys + 4 * (m - 1)) > self.f(ys + 4 * (u - 1))) == (yb > ya)
                            }
                        } else {
                            km > ku
                        }
                    };
                    if !swap {
                        break;
                    }
                    for (p, w) in [(xs, 4), (ys, 4)] {
                        let (pm, pu) = (p + w * (m - 1), p + w * (u - 1));
                        let (vm, vu) = (self.i(pm), self.i(pu));
                        self.set_i(pm, vu);
                        self.set_i(pu, vm);
                    }
                    for p in [a, b, tags] {
                        let (pm, pu) = (p + 2 * (m - 1), p + 2 * (u - 1));
                        let (vm, vu) = (self.h(pm), self.h(pu));
                        self.set_h(pm, vu);
                        self.set_h(pu, vm);
                    }
                    let next = m as i32 - gap;
                    if next <= 0 {
                        break;
                    }
                    u = m;
                    m = next as Ptr;
                }
                i += 1;
            }
            if gap <= 1 {
                return;
            }
            gap /= 2;
        }
    }
}
