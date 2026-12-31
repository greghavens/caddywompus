//! Whether two outlines overlap: crossing steps, or one lying inside the other.

use super::inter::equal_within;
use super::{CONSTS, Engine, Ptr};

/// Tolerance for an outline point lying on the vertical through a test point.
const ON_VERTICAL: f32 = 0.0002;

impl Engine {
    /// Where the line step `xs`/`ys` (two points) crosses the vertical `x = *xv`: `*n` 1 and
    /// the height to `*y`, 0 when it does not, -1 when the step lies along it.
    pub(crate) fn line_at_x(&mut self, xs: Ptr, ys: Ptr, xv: Ptr, y: Ptr, n: Ptr) {
        let v = self.f(xv);
        let e0 = equal_within(self.f(xs), v, ON_VERTICAL);
        let e1 = equal_within(self.f(xs + 4), v, ON_VERTICAL);
        if e0 && e1 {
            self.set_i(n, -1);
            return;
        }
        if e0 {
            self.set_i(n, 1);
            let h = self.f(ys);
            self.set_f(y, h);
            return;
        }
        if e1 {
            self.set_i(n, 1);
            let h = self.f(ys + 4);
            self.set_f(y, h);
            return;
        }
        let x0 = self.f(xs);
        let hit = (v >= x0 && self.f(xs + 4) >= v) || (v >= self.f(xs + 4) && x0 >= v);
        if hit {
            self.set_i(n, 1);
            let y0 = self.f(ys);
            let h = (v - x0) / (self.f(xs + 4) - x0) * (self.f(ys + 4) - y0) + y0;
            self.set_f(y, h);
        } else {
            self.set_i(n, 0);
        }
    }

    /// [`Engine::line_at_x`] for the arc step `xs`/`ys` (start, centre, end): `*n` 2 and
    /// the height on the arc's side of the centre, or 0.
    pub(crate) fn arc_at_x(&mut self, xs: Ptr, ys: Ptr, xv: Ptr, y: Ptr, n: Ptr) {
        let x2 = self.f(xs + 8);
        let v = self.f(xv);
        let x0 = self.f(xs);
        let hit = if x2 == v {
            if v == x0 {
                self.set_i(n, 2);
                let h = self.f(ys);
                self.set_f(y, h);
                return;
            }
            v >= x0 || x0 >= v
        } else {
            (v >= x0 && x2 >= v) || (v >= x2 && x0 >= v)
        };
        if !hit {
            self.set_i(n, 0);
            return;
        }
        self.set_i(n, 2);
        let y0 = self.f(ys);
        let cy = self.f(ys + 4);
        let a = y0 - cy;
        let cx = self.f(xs + 4);
        let b = x0 - cx;
        let c = cx - v;
        let rest = (a * a + b * b) - c * c;
        let h = if !(rest > 0.0) {
            cy
        } else if (y0 + self.f(ys + 8)) * 0.5 > cy {
            cy + rest.sqrt()
        } else {
            cy - rest.sqrt()
        };
        self.set_f(y, h);
    }

    /// Adds height `*y` to the crossing list `list` (`*count` entries) when the outline's
    /// direction across the vertical (rightward when `*x1 > *x0`) differs from the last
    /// crossing's, `*first` and `*last` holding the first and last directions.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn add_crossing(
        &mut self,
        list: Ptr,
        count: Ptr,
        x0: Ptr,
        x1: Ptr,
        y: Ptr,
        first: Ptr,
        last: Ptr,
    ) {
        let dir = i32::from(self.f(x1) > self.f(x0));
        let n = self.i(count);
        if n == 0 {
            self.set_i(count, 1);
            let v = self.f(y);
            self.set_f(list, v);
            self.set_i(first, dir);
        } else if self.i(last) != dir {
            self.set_i(count, n + 1);
            let v = self.f(y);
            self.set_f(list + 4 * n as Ptr, v);
        }
        self.set_i(last, dir);
    }

    /// Sorts `*n` values at `list` ascending (shell sort, halving gaps).
    pub(crate) fn sort_reals(&mut self, list: Ptr, n: Ptr) {
        let mut gap = self.i(n) / 2;
        if self.i(n) <= 1 {
            return;
        }
        loop {
            let nn = self.i(n);
            let mut i = gap + 1;
            while i <= nn {
                let mut j = i - gap;
                let mut a = i;
                loop {
                    let pj = list + 4 * (j as Ptr - 1);
                    let pa = list + 4 * (a as Ptr - 1);
                    if !(self.f(pj) > self.f(pa)) {
                        break;
                    }
                    let (u, w) = (self.f(pj), self.f(pa));
                    self.set_f(pj, w);
                    self.set_f(pa, u);
                    if j - gap <= 0 {
                        break;
                    }
                    a = j;
                    j -= gap;
                }
                i += 1;
            }
            if gap <= 1 {
                return;
            }
            gap /= 2;
        }
    }

    /// The heights where outline `xs`/`ys`/`kinds` (`*np` points) crosses the vertical
    /// `x = *xv`, sorted, in `list` (`*count` of them); a crossing at a point where the
    /// outline turns back is kept once.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn vertical_crossings(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        np: Ptr,
        xv: Ptr,
        list: Ptr,
        count: Ptr,
    ) {
        self.set_i(count, 0);
        let n = self.i(np);
        if n > 1 {
            let mark = self.mark();
            let hits = self.alloc(4);
            let y = self.alloc(4);
            let last = self.alloc(4);
            let first = self.alloc(4);
            for i in 1..n as Ptr {
                let k = kinds + 2 * (i - 1);
                let px = xs + 4 * (i - 1);
                let py = ys + 4 * (i - 1);
                if self.h(k).wrapping_abs() == 1 {
                    continue;
                }
                let next = self.h(k + 2);
                if next.wrapping_abs() == 1 {
                    self.arc_at_x(px, py, xv, y, hits);
                    if 0 < self.i(hits) {
                        self.add_crossing(list, count, px, px + 8, y, first, last);
                    }
                    continue;
                }
                if next == 10 {
                    continue;
                }
                self.line_at_x(px, py, xv, y, hits);
                if 0 < self.i(hits) {
                    self.add_crossing(list, count, px, px + 4, y, first, last);
                }
            }
            let c = self.i(count);
            if c > 1 && self.i(first) == self.i(last) {
                self.set_i(count, c - 1);
            }
            self.release(mark);
        }
        self.sort_reals(list, count);
    }

    /// Where `*v` falls among the `*n` ascending values at `list`: the one-based index of
    /// the first value above it (1 when there are none).
    pub(crate) fn rank_of(&self, v: Ptr, list: Ptr, n: Ptr) -> i32 {
        let mut hi = self.i(n);
        let mut lo = 1;
        if hi <= 0 {
            return 1;
        }
        let x = self.f(v);
        loop {
            let mid = (hi + lo) / 2;
            if self.f(list + 4 * (mid as Ptr - 1)) > x {
                hi = mid - 1;
            } else {
                lo = mid + 1;
            }
            if hi < lo {
                return lo;
            }
        }
    }

    /// Whether the other outline (first point `*oxs`, `*oys`; box `obox`; area `*oarea`)
    /// lies inside outline `xs`/`ys`/`kinds` (`*np` points, area `*area`, box `bx`): the
    /// larger in area, its box holding the other's, and the other's first point inside
    /// one of its loops. `list` is scratch for the crossing heights.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn holds(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        np: Ptr,
        area: Ptr,
        bx: Ptr,
        oxs: Ptr,
        oys: Ptr,
        oarea: Ptr,
        obox: Ptr,
        list: Ptr,
    ) -> bool {
        let tol = self.f(CONSTS + 36);
        let oa = self.f(oarea).abs();
        if tol > oa {
            return false;
        }
        let a = self.f(area).abs();
        if tol > a || !(a > oa) {
            return false;
        }
        let m = tol * 100.0;
        let inner = [
            m + self.f(obox + 8),
            m + self.f(obox + 12),
            self.f(obox) - m,
            self.f(obox + 4) - m,
        ];
        let fits = inner[0] >= self.f(bx + 8)
            && self.f(bx) >= inner[2]
            && inner[1] >= self.f(bx + 12)
            && self.f(bx + 4) >= inner[3];
        if !fits {
            return false;
        }
        let mark = self.mark();
        let count = self.alloc(4);
        let hits = self.alloc(4);
        let mut i = 1;
        let r = loop {
            let n = self.i(np);
            let mut len = n - i + 1;
            let mut j = i + 1;
            while j <= n {
                if self.h(kinds + 2 * (j as Ptr - 1)) == 10 {
                    len = j - i;
                    break;
                }
                j += 1;
            }
            self.set_i(count, len);
            let at = 4 * (i as Ptr - 1);
            self.vertical_crossings(
                xs + at,
                ys + at,
                kinds + 2 * (i as Ptr - 1),
                count,
                oxs,
                list,
                hits,
            );
            i += self.i(count);
            let rank = self.rank_of(oys, list, hits);
            let odd = rank & 1 != 0;
            if (!odd || equal_within(self.f(oys), self.f(list + 4 * (rank as Ptr - 1)), tol))
                && self.i(hits) >= rank
            {
                break true;
            }
            if self.i(np) < i {
                break false;
            }
        };
        self.release(mark);
        r
    }
}

impl Engine {
    /// Whether outline step `sx`/`sy` (kind `*skind`; an arc when ±1) crosses outline
    /// `xs`/`ys`/`kinds` (`*np` points) once clipped to that outline's box `bx` (`[x max,
    /// y max, x min, y min]`) widened by the tolerance.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn step_meets(
        &mut self,
        sx: Ptr,
        sy: Ptr,
        skind: Ptr,
        bx: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        np: Ptr,
    ) -> bool {
        let mark = self.mark();
        let lx = self.alloc(12);
        let ly = self.alloc(12);
        let n = self.alloc(4);
        let lim = self.alloc(16);
        for k in 0..2 {
            let v = self.f(sx + 4 * k);
            self.set_f(lx + 4 * k, v);
            let v = self.f(sy + 4 * k);
            self.set_f(ly + 4 * k, v);
        }
        let mut points = 2;
        if self.h(skind).wrapping_abs() == 1 {
            let v = self.f(sx + 8);
            self.set_f(lx + 8, v);
            let v = self.f(sy + 8);
            self.set_f(ly + 8, v);
            points = 3;
        }
        self.set_i(n, points);
        let tol = self.f(CONSTS + 36);
        let v = tol + self.f(bx);
        self.set_f(lim, v);
        let v = self.f(bx + 8) - tol;
        self.set_f(lim + 4, v);
        let v = tol + self.f(bx + 4);
        self.set_f(lim + 8, v);
        let v = self.f(bx + 12) - tol;
        self.set_f(lim + 12, v);
        let mut met = false;
        if 0 <= self.clip_step(lim, lim + 4, lim + 8, lim + 12, lx, ly, n) {
            let count = self.i(np);
            for i in 1..count.max(1) as Ptr {
                if self.skips_step(kinds, i) {
                    continue;
                }
                let at = 4 * (i - 1);
                if self.seg_cross(lx, ly, skind, xs + at, ys + at, kinds + 2 * i) {
                    met = true;
                    break;
                }
            }
        }
        self.release(mark);
        met
    }

    /// Whether the step from point `i` (one-based) of an outline with point kinds `kinds`
    /// is not walked: `i` is an arc's centre, or the step ends at a break (kind 10).
    fn skips_step(&self, kinds: Ptr, i: Ptr) -> bool {
        if self.h(kinds + 2 * (i - 1)).wrapping_abs() == 1 {
            return true;
        }
        let arc = self.h(kinds + 2 * i).wrapping_abs() == 1;
        self.h(kinds + 2 * (i + Ptr::from(arc))) == 10
    }

    /// Whether outline A (box `ba`, area `*aa`, points `xa`/`ya`/`ka`, `*na` of them) and
    /// outline B overlap: their boxes touch, and a step of the larger one (by box size)
    /// crosses the other, or the other lies inside it.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn outlines_overlap(
        &mut self,
        ba: Ptr,
        aa: Ptr,
        xa: Ptr,
        ya: Ptr,
        ka: Ptr,
        na: Ptr,
        bb: Ptr,
        ab: Ptr,
        xb: Ptr,
        yb: Ptr,
        kb: Ptr,
        nb: Ptr,
    ) -> bool {
        let f = |e: &Self, p: Ptr| e.f(p);
        let low_high = |e: &Self, b: Ptr| [f(e, b + 8), f(e, b + 12), f(e, b), f(e, b + 4)];
        if !super::inter::boxes_meet(low_high(self, bb), low_high(self, ba)) {
            return false;
        }
        let size_b = (f(self, bb) - f(self, bb + 8)) + (f(self, bb + 4) - f(self, bb + 12));
        let size_a = (f(self, ba + 4) - f(self, ba + 12)) + (f(self, ba) - f(self, ba + 8));
        if size_b > size_a {
            self.walk_into(xb, yb, kb, nb, ab, bb, xa, ya, ka, na, aa, ba)
        } else {
            self.walk_into(xa, ya, ka, na, aa, ba, xb, yb, kb, nb, ab, bb)
        }
    }

    /// [`Engine::outlines_overlap`] walking the steps of the first outline.
    #[allow(clippy::too_many_arguments)]
    fn walk_into(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        np: Ptr,
        area: Ptr,
        bx: Ptr,
        oxs: Ptr,
        oys: Ptr,
        okinds: Ptr,
        onp: Ptr,
        oarea: Ptr,
        obox: Ptr,
    ) -> bool {
        let n = self.i(np);
        for i in 1..n.max(1) as Ptr {
            if self.skips_step(kinds, i) {
                continue;
            }
            let at = 4 * (i - 1);
            if self.step_meets(xs + at, ys + at, kinds + 2 * i, obox, oxs, oys, okinds, onp) {
                return true;
            }
        }
        let list = oxs + 4 * self.i(onp) as Ptr;
        self.holds(xs, ys, kinds, np, area, bx, oxs, oys, oarea, obox, list)
    }
}
