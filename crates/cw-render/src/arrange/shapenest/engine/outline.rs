//! Loading an item's outlines, placed at an angle and offset, from the paged point records.

use super::super::math::sincos_d;
use super::inter::{equal_within, unit_dir};
use super::layout::{
    CONSTS, KITS, PART_PAGE, POINT_PAGE, ROTATION, SHAPE_PAGE, UNIT_COUNTS, UNIT_ITEMS,
};
use super::{Engine, Ptr, RECORD_LEN};

/// Points held by one point record.
const POINTS_PER_RECORD: i32 = 93;

/// The slot (1 to 93) of one-based point `p` in its record.
fn point_slot(p: i32) -> i32 {
    let s = p % POINTS_PER_RECORD;
    if s == 0 { POINTS_PER_RECORD } else { s }
}

impl Engine {
    /// Adds point (`*x`, `*y`) of kind `*kind` to the two-point window `xb`/`yb` (`*n`
    /// points held) that tracks the current straight run. Returns false when the point
    /// repeats the last one, or extends the run in a straight line so that it replaces
    /// the run's end; true when it starts a new step (an arc point clears the window).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn run_point(
        &mut self,
        x: Ptr,
        y: Ptr,
        kind: Ptr,
        xb: Ptr,
        yb: Ptr,
        n: Ptr,
        tol: Ptr,
    ) -> bool {
        let c = self.i(n);
        if c <= 0 {
            let v = self.f(x);
            self.set_f(xb, v);
            let v = self.f(y);
            self.set_f(yb, v);
            self.set_i(n, 1);
            return true;
        }
        if equal_within(self.f(x), self.f(xb + 4 * (c as Ptr - 1)), self.f(tol)) {
            let c = self.i(n);
            if equal_within(self.f(y), self.f(yb + 4 * (c as Ptr - 1)), self.f(tol)) {
                return false;
            }
        }
        if self.h(kind).wrapping_abs() == 1 {
            self.set_i(n, 0);
            return true;
        }
        if self.i(n) == 1 {
            let v = self.f(x);
            self.set_f(xb + 4, v);
            let v = self.f(y);
            self.set_f(yb + 4, v);
            self.set_i(n, 2);
            return true;
        }
        let small = self.f(CONSTS + 36);
        let (ux, uy, len) = unit_dir(self.f(xb), self.f(yb), self.f(x), self.f(y), 0, small);
        let off = if self.f(tol) > len {
            let (_, _, d) = unit_dir(
                self.f(xb + 4),
                self.f(yb + 4),
                self.f(x),
                self.f(y),
                0,
                small,
            );
            d
        } else {
            ((self.f(yb + 4) - self.f(yb)) * ux - (self.f(xb + 4) - self.f(xb)) * uy)
                / (ux * ux + uy * uy)
        };
        let mut r = false;
        if !(self.f(tol) > off.abs()) {
            let v = self.f(xb + 4);
            self.set_f(xb, v);
            let v = self.f(yb + 4);
            self.set_f(yb, v);
            r = true;
        }
        let v = self.f(x);
        self.set_f(xb + 4, v);
        let v = self.f(y);
        self.set_f(yb + 4, v);
        r
    }

    /// Sets the direction (`ux`, `uy`) and length (`len`) slots of step `i` (zero-based)
    /// from point `i` to point `i + 1`, turning the way point `i`'s kind says, reversed.
    #[allow(clippy::too_many_arguments)]
    fn set_step(&mut self, xs: Ptr, ys: Ptr, kinds: Ptr, ux: Ptr, uy: Ptr, len: Ptr, i: Ptr) {
        let dir = -i32::from(self.h(kinds + 2 * i));
        let small = self.f(CONSTS + 36);
        let (a, b, l) = unit_dir(
            self.f(xs + 4 * i),
            self.f(ys + 4 * i),
            self.f(xs + 4 * (i + 1)),
            self.f(ys + 4 * (i + 1)),
            dir,
            small,
        );
        self.set_f(ux + 4 * i, a);
        self.set_f(uy + 4 * i, b);
        self.set_f(len + 4 * i, l);
    }

    /// Brings point record `rec` into the point page, writing back the page held when it
    /// changed.
    fn point_record(&mut self, rec: i32) {
        let cur = POINT_PAGE + 0x808;
        if rec == self.i(cur) {
            return;
        }
        let mark = self.mark();
        let n = self.int(RECORD_LEN as i32);
        let zero = self.int(0);
        if 0 < self.i(POINT_PAGE + 0x80c) {
            self.write_record(UNIT_ITEMS, cur, POINT_PAGE, n, zero);
            self.set_i(POINT_PAGE + 0x80c, 0);
        }
        self.set_i(cur, rec);
        self.read_record(UNIT_ITEMS, cur, POINT_PAGE, n, zero);
        self.release(mark);
    }

    /// Appends one shape's points `*first` to `*last` to `xs`/`ys`/`kinds` (at most `*max`
    /// in all, `*count` on return), turned by the angle held in the rotation slots (mirrored
    /// in x first when `*mirror` is set) and moved by (`*dx`, `*dy`). Points that repeat or
    /// that only extend a straight run are merged. The points before `*lead` and after
    /// `*tail` are then appended again in reverse with their turns flipped, the point order
    /// is reversed when mirrored and the outline is closed on its first point. With `*dirs`
    /// set, each step's direction and length go to `ux`/`uy`/`len` as well. `*first` is
    /// left holding `*last`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn load_shape_points(
        &mut self,
        first: Ptr,
        last: Ptr,
        lead: Ptr,
        tail: Ptr,
        dx: Ptr,
        dy: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        ux: Ptr,
        uy: Ptr,
        len: Ptr,
        count: Ptr,
        max: Ptr,
        mirror: Ptr,
        dirs: Ptr,
    ) {
        let mark = self.mark();
        let tol = self.real(self.f(CONSTS + 36));
        let xb = self.alloc(8);
        let yb = self.alloc(8);
        let held = self.alloc(4);
        let lo = (self.i(first) - 1) / POINTS_PER_RECORD;
        let hi = (self.i(last) - 1) / POINTS_PER_RECORD;
        let base = self.i(POINT_PAGE + 0x800);
        let (rec_a, rec_b) = (lo + base, hi + base);
        self.set_i(count, 0);
        let cos = self.m.d(ROTATION + 8);
        let sin = self.m.d(ROTATION + 16);
        let (cxx, cxy, cyx, cyy, sign) = if self.i(mirror) != 0 {
            (-cos, sin, -sin, cos, -1_i16)
        } else {
            (cos, sin, sin, cos, 1_i16)
        };
        if lo <= hi {
            let mut rec = rec_a;
            'records: loop {
                self.point_record(rec);
                let start = if rec == rec_a {
                    point_slot(self.i(first))
                } else {
                    1
                };
                let end = if rec == rec_b {
                    point_slot(self.i(last))
                } else {
                    POINTS_PER_RECORD
                };
                if rec == rec_b && start > end {
                    break 'records;
                }
                for j in start..=end {
                    let at = POINT_PAGE + 4 * (j as Ptr - 1);
                    let n = (self.i(count) + 1).min(self.i(max));
                    self.set_i(count, n);
                    let k = n as Ptr - 1;
                    let x = f64::from(self.f(at));
                    let y = f64::from(self.f(at + 0x174));
                    let px = ((x * cxx - y * cxy) + f64::from(self.f(dx))) as f32;
                    self.set_f(xs + 4 * k, px);
                    let py = ((x * cyx + y * cyy) + f64::from(self.f(dy))) as f32;
                    self.set_f(ys + 4 * k, py);
                    let kind = sign.wrapping_mul(self.h(POINT_PAGE + 0x744 + 2 * (j as Ptr - 1)));
                    self.set_h(kinds + 2 * k, kind);
                    if self.i(dirs) != 0 {
                        let a = f64::from(self.f(at + 0x2e8));
                        let b = f64::from(self.f(at + 0x45c));
                        self.set_f(ux + 4 * k, (a * cyy - b * cyx) as f32);
                        self.set_f(uy + 4 * k, (a * cxy + b * cxx) as f32);
                        let v = self.f(at + 0x5d0);
                        self.set_f(len + 4 * k, v);
                    }
                    if n == 1 {
                        self.set_f(xb, px);
                        self.set_f(yb, py);
                        self.set_i(held, 1);
                        continue;
                    }
                    if self.run_point(xs + 4 * k, ys + 4 * k, kinds + 2 * k, xb, yb, held, tol) {
                        continue;
                    }
                    let c = self.i(count) as Ptr;
                    self.set_i(count, c as i32 - 1);
                    let v = self.f(xs + 4 * (c - 1));
                    self.set_f(xs + 4 * (c - 2), v);
                    let v = self.f(ys + 4 * (c - 1));
                    self.set_f(ys + 4 * (c - 2), v);
                    let v = self.h(kinds + 2 * (c - 1));
                    self.set_h(kinds + 2 * (c - 2), v);
                    if self.i(dirs) == 0 {
                        continue;
                    }
                    for arr in [ux, uy, len] {
                        let v = self.f(arr + 4 * (c - 1));
                        self.set_f(arr + 4 * (c - 2), v);
                    }
                    if c - 1 > 1 {
                        self.set_step(xs, ys, kinds, ux, uy, len, c - 3);
                    }
                }
                rec += 1;
                if rec_b < rec {
                    break;
                }
            }
        }
        let last_v = self.i(last);
        let t = self.i(tail);
        if last_v > t {
            let c0 = self.i(count) as Ptr;
            let stop = (c0 - 1) - (last_v - t) as Ptr;
            self.mirror_back(
                xs,
                ys,
                kinds,
                ux,
                uy,
                len,
                count,
                max,
                dirs,
                c0 - 2,
                stop - 1,
            );
        }
        let l = self.i(lead);
        let f = self.i(first);
        if l > f {
            self.mirror_back(
                xs,
                ys,
                kinds,
                ux,
                uy,
                len,
                count,
                max,
                dirs,
                (l - f - 1) as Ptr,
                -1,
            );
        }
        self.set_i(first, last_v);
        if self.i(mirror) != 0 {
            let n = self.i(count);
            if n > 0 {
                for i in 1..=((n + 1) / 2) as Ptr {
                    let (a, b) = (i - 1, n as Ptr - i);
                    for arr in [xs, ys] {
                        let (u, w) = (self.f(arr + 4 * a), self.f(arr + 4 * b));
                        self.set_f(arr + 4 * a, w);
                        self.set_f(arr + 4 * b, u);
                    }
                    let (u, w) = (self.h(kinds + 2 * a), self.h(kinds + 2 * b));
                    self.set_h(kinds + 2 * a, w);
                    self.set_h(kinds + 2 * b, u);
                }
            }
            if self.i(dirs) != 0 {
                let m = self.i(count) - 1;
                if m > 1 {
                    for i in 1..=(m / 2) as Ptr {
                        let (a, b) = (i - 1, m as Ptr - i);
                        for arr in [ux, uy, len] {
                            let (u, w) = (self.f(arr + 4 * b), self.f(arr + 4 * a));
                            self.set_f(arr + 4 * b, w);
                            self.set_f(arr + 4 * a, u);
                        }
                    }
                }
            }
        }
        let c = self.i(count) as Ptr;
        if self.i(dirs) != 0 {
            for arr in [ux, uy, len] {
                self.set_f(arr + 4 * (c - 1), 0.0);
            }
        }
        let v = self.f(xs);
        self.set_f(xs + 4 * (c - 1), v);
        let v = self.f(ys);
        self.set_f(ys + 4 * (c - 1), v);
        self.set_h(kinds + 2 * (c - 1), 0);
        if self.i(dirs) != 0 && c > 1 {
            self.set_step(xs, ys, kinds, ux, uy, len, c - 2);
        }
        self.release(mark);
    }

    /// Appends the points from zero-based `from` down to (not including) `stop` in reverse,
    /// turns flipped and directions reversed, capped at `*max` points.
    #[allow(clippy::too_many_arguments)]
    fn mirror_back(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        ux: Ptr,
        uy: Ptr,
        len: Ptr,
        count: Ptr,
        max: Ptr,
        dirs: Ptr,
        from: Ptr,
        stop: Ptr,
    ) {
        let mut c = self.i(count);
        let m = self.i(max);
        let d = self.i(dirs) != 0;
        let mut s = from;
        while s != stop {
            c = (c + 1).min(m);
            let k = c as Ptr - 1;
            let v = self.f(xs + 4 * s);
            self.set_f(xs + 4 * k, v);
            let v = self.f(ys + 4 * s);
            self.set_f(ys + 4 * k, v);
            let v = self.h(kinds + 2 * s);
            self.set_h(kinds + 2 * k, v.wrapping_neg());
            if d {
                let v = self.f(ux + 4 * s);
                self.set_f(ux + 4 * (k - 1), -v);
                let v = self.f(uy + 4 * s);
                self.set_f(uy + 4 * (k - 1), -v);
                let v = self.f(len + 4 * s);
                self.set_f(len + 4 * (k - 1), v);
            }
            s -= 1;
        }
        self.set_i(count, c);
    }

    /// Grows box `bx` (`[x max, y max, x min, y min]`) over the `*n` points of
    /// `xs`/`ys`, skipping arc centres (kind ±1).
    pub(crate) fn grow_box(&mut self, xs: Ptr, ys: Ptr, kinds: Ptr, n: Ptr, bx: Ptr) {
        for i in 0..self.i(n).max(0) as Ptr {
            if self.h(kinds + 2 * i).wrapping_abs() == 1 {
                continue;
            }
            let x = self.f(xs + 4 * i);
            if x > self.f(bx) {
                self.set_f(bx, x);
            } else if self.f(bx + 8) > x {
                self.set_f(bx + 8, x);
            }
            let y = self.f(ys + 4 * i);
            if y > self.f(bx + 4) {
                self.set_f(bx + 4, y);
            } else if self.f(bx + 12) > y {
                self.set_f(bx + 12, y);
            }
        }
    }

    /// Grows box `bx` (`[x max, y max, x min, y min]`) to take point (`*x`, `*y`).
    pub(crate) fn grow_to(&mut self, bx: Ptr, x: Ptr, y: Ptr) {
        let x = self.f(x);
        if x > self.f(bx) {
            self.set_f(bx, x);
        } else if self.f(bx + 8) > x {
            self.set_f(bx + 8, x);
        }
        let y = self.f(y);
        if y > self.f(bx + 4) {
            self.set_f(bx + 4, y);
        } else if self.f(bx + 12) > y {
            self.set_f(bx + 12, y);
        }
    }

    /// Grows box `bx` (`[x max, y max, x min, y min]`) to take the arc from (`*x0`,
    /// `*y0`) to (`*x1`, `*y1`) about (`*cx`, `*cy`), counterclockwise when `*kind` is
    /// positive: each side of the box moves out to the circle where the circle's point
    /// on that side lies within the arc's sweep (a sweep of almost nothing counting as
    /// the whole circle).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn grow_by_arc(
        &mut self,
        bx: Ptr,
        x0: Ptr,
        y0: Ptr,
        cx: Ptr,
        cy: Ptr,
        x1: Ptr,
        y1: Ptr,
        kind: Ptr,
    ) {
        let full = self.f(CONSTS + 0x20);
        let (cxv, cyv) = (self.f(cx), self.f(cy));
        let a = cxv - self.f(x0);
        let b = cyv - self.f(y0);
        let c = self.f(x1) - cxv;
        let d = self.f(y1) - cyv;
        let r = (a * a + b * b).sqrt();
        let ccw = self.i(kind) > 0;
        // The sweep from the arc's start to direction (x, y), as the arc runs.
        let to = |e: &Self, x: f32, y: f32| {
            let t = if ccw {
                e.sweep(a, b, x, y)
            } else {
                e.sweep(x, y, a, b)
            };
            if 0.0 > t { t + full } else { t }
        };
        let mut span = if ccw {
            self.sweep(a, b, c, d)
        } else {
            self.sweep(c, d, a, b)
        };
        if 0.001 >= span.abs() {
            span = full;
        }
        if 0.0 > span {
            span += full;
        }
        if r + cxv > self.f(bx) && span > to(self, r, 0.0) {
            self.set_f(bx, cxv + r);
        }
        if self.f(bx + 8) > cxv - r && span > to(self, -r, 0.0) {
            self.set_f(bx + 8, cxv - r);
        }
        if r + cyv > self.f(bx + 4) && span > to(self, 0.0, r) {
            self.set_f(bx + 4, cyv + r);
        }
        if self.f(bx + 12) > cyv - r && span > to(self, 0.0, -r) {
            self.set_f(bx + 12, cyv - r);
        }
    }

    /// Sets box `bx` (`[x max, y max, x min, y min]`) to the `*n` points of `xs`/`ys`,
    /// arcs (a point of nonzero kind being the centre of the arc through its neighbours)
    /// taken whole.
    pub(crate) fn outline_box(&mut self, xs: Ptr, ys: Ptr, kinds: Ptr, n: Ptr, bx: Ptr) {
        let (x, y) = (self.f(xs), self.f(ys));
        self.set_f(bx, x);
        self.set_f(bx + 4, y);
        self.set_f(bx + 8, x);
        self.set_f(bx + 12, y);
        let mark = self.mark();
        let kind = self.alloc(4);
        let n = self.i(n);
        let mut l = 2;
        while l <= n {
            let i = (l - 1) as Ptr;
            let k = self.h(kinds + 2 * i);
            if k == 0 {
                self.grow_to(bx, xs + 4 * i, ys + 4 * i);
            } else {
                self.set_i(kind, i32::from(k));
                self.grow_by_arc(
                    bx,
                    xs + 4 * (i - 1),
                    ys + 4 * (i - 1),
                    xs + 4 * i,
                    ys + 4 * i,
                    xs + 4 * (i + 1),
                    ys + 4 * (i + 1),
                    kind,
                );
            }
            l += 1;
        }
        self.release(mark);
    }

    /// Loads kit `*kit`'s outlines turned by `*angle` degrees (mirrored first when
    /// `*mirror` is set) and moved by (`*dx`, `*dy`) into `xs`/`ys`/`kinds` (`*count`
    /// points, at most `*max`), each outline opening with a break (kind 10); its area goes
    /// to `*area` and the outlines' box to `bx`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn load_kit_outlines(
        &mut self,
        kit: Ptr,
        angle: Ptr,
        mirror: Ptr,
        dx: Ptr,
        dy: Ptr,
        bx: Ptr,
        area: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        count: Ptr,
        max: Ptr,
    ) {
        let mark = self.mark();
        let one = self.int(1);
        let n = self.int(RECORD_LEN as i32);
        let six = self.int(6);
        let per = self.int(85);
        let no = self.int(0);
        let rec = self.alloc(4);
        let slot = self.alloc(4);
        let part = self.alloc(4);
        let shape = self.alloc(4);
        let srec = self.alloc(4);
        let sslot = self.alloc(4);
        let first = self.alloc(4);
        let lead = self.alloc(4);
        let tail = self.alloc(4);
        let last = self.alloc(4);
        let got = self.alloc(4);
        self.page_to(
            kit,
            rec,
            slot,
            KITS + 0x804,
            KITS + 0x800,
            KITS + 0x808,
            UNIT_ITEMS,
            six,
            n,
            KITS,
            one,
        );
        let s = self.i(slot) as Ptr;
        let v = self.f(KITS + 4 * (s - 1));
        self.set_f(area, v);
        let a = f64::from(self.f(angle));
        self.m.set_d(ROTATION, a);
        let (sn, cs) = sincos_d(a * self.m.d(CONSTS) / 180.0);
        self.m.set_d(ROTATION + 16, sn);
        self.m.set_d(ROTATION + 8, cs);
        let lo = i32::from(self.h(KITS + 0x7ae + 2 * s));
        let hi = i32::from(self.h(KITS + 0x7b0 + 2 * s));
        self.set_i(count, 0);
        self.set_i(part, lo);
        if hi > lo {
            let mut at: Ptr = 1;
            loop {
                self.page_to(
                    part,
                    rec,
                    slot,
                    PART_PAGE + 0x804,
                    PART_PAGE + 0x800,
                    PART_PAGE + 0x808,
                    UNIT_ITEMS,
                    per,
                    n,
                    PART_PAGE,
                    one,
                );
                let p = self.i(slot) as Ptr;
                let v = i32::from(self.h(PART_PAGE + 0x74e + 2 * p)) - 1;
                self.set_i(shape, v);
                self.page_to(
                    shape,
                    srec,
                    sslot,
                    SHAPE_PAGE + 0x804,
                    SHAPE_PAGE + 0x800,
                    SHAPE_PAGE + 0x808,
                    UNIT_COUNTS,
                    per,
                    n,
                    SHAPE_PAGE,
                    one,
                );
                let t = self.i(sslot) as Ptr;
                let f = self.i(SHAPE_PAGE + 0x6a0 + 4 * t);
                self.set_i(first, f);
                self.set_i(lead, i32::from(self.h(SHAPE_PAGE + 0x2a6 + 2 * t)) + f);
                self.set_i(tail, i32::from(self.h(SHAPE_PAGE + 0x350 + 2 * t)) + f);
                let v = self.i(SHAPE_PAGE + 0x6a4 + 4 * t) - 1;
                self.set_i(last, v);
                let k = at - 1;
                self.load_shape_points(
                    first,
                    last,
                    lead,
                    tail,
                    dx,
                    dy,
                    xs + 4 * k,
                    ys + 4 * k,
                    kinds + 2 * k,
                    xs,
                    xs,
                    xs,
                    got,
                    max,
                    mirror,
                    no,
                );
                self.set_h(kinds + 2 * k, 10);
                let g = self.i(got);
                let c = self.i(count);
                self.set_i(count, c + g);
                at += g as Ptr;
                let nx = self.i(part) + 1;
                self.set_i(part, nx);
                if hi <= nx {
                    break;
                }
            }
        }
        let x = self.f(xs);
        let y = self.f(ys);
        self.set_f(bx, x);
        self.set_f(bx + 4, y);
        self.set_f(bx + 8, x);
        self.set_f(bx + 12, y);
        self.grow_box(xs, ys, kinds, count, bx);
        self.release(mark);
    }
}
