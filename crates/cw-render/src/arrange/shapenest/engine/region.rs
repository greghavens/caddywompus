//! The four region stores the outline set operations work in. Each store keeps a window
//! of its points in memory (x, y and kind for 4096 points, written back and read in
//! sub-pages) and one page of its shape table, the rest living in the region file.

use super::layout::{
    REGION_HEAD, REGION_STORES, SAVE_BUFFER, SAVED_STORES, UNIT_ITEMS, UNIT_REGIONS,
};
use super::{Engine, Ptr};

/// Points held in memory by one store.
const WINDOW: i32 = 4096;
/// Shapes on one page of a store's shape table.
const SHAPES_PER_PAGE: i32 = 93;
/// Bytes of one record of the region file.
const RECORD: i32 = 2048;
/// Offset of the in-memory shape page in a store.
const SHAPE_PAGE: Ptr = 0xa000;

/// Byte offsets of the per-store fields of the region header, by one-based store.
pub(crate) fn shape_count(b: i32) -> Ptr {
    REGION_HEAD + 4 * (b as Ptr - 1)
}
pub(crate) fn point_count(b: i32) -> Ptr {
    REGION_HEAD + 0xc + 4 * b as Ptr
}
pub(crate) fn sub_dirty(b: i32, k: i32) -> Ptr {
    REGION_HEAD + 0x32c + 16 * b as Ptr + 4 * k as Ptr
}
fn window_page(b: i32) -> Ptr {
    REGION_HEAD + 0x37c + 4 * b as Ptr
}
fn window_first(b: i32) -> Ptr {
    REGION_HEAD + 0x38c + 4 * b as Ptr
}
fn point_base(b: i32) -> Ptr {
    REGION_HEAD + 0x39c + 4 * b as Ptr
}
fn record_stride(b: i32) -> Ptr {
    REGION_HEAD + 0x3ac + 4 * b as Ptr
}
fn subs(b: i32) -> Ptr {
    REGION_HEAD + 0x3bc + 4 * b as Ptr
}
pub(crate) fn shape_dirty(b: i32) -> Ptr {
    REGION_HEAD + 0x3cc + 4 * b as Ptr
}
fn shape_base(b: i32) -> Ptr {
    REGION_HEAD + 0x3dc + 4 * b as Ptr
}
fn shape_held(b: i32) -> Ptr {
    REGION_HEAD + 0x3ec + 4 * b as Ptr
}
pub(crate) fn group_count(b: i32) -> Ptr {
    REGION_HEAD + 0x1c + 4 * b as Ptr
}
pub(crate) fn group_first(b: i32, g: i32) -> Ptr {
    REGION_HEAD + 0xc + 32 * b as Ptr + 4 * g as Ptr
}
pub(crate) fn group_last(b: i32, g: i32) -> Ptr {
    REGION_HEAD + 0x8c + 32 * b as Ptr + 4 * g as Ptr
}
/// A group's box: x high, y high, x low, y low (`f32` each).
pub(crate) fn group_box(b: i32, g: i32) -> Ptr {
    REGION_HEAD + 0xa0 + 16 * (g as Ptr + 8 * b as Ptr)
}

/// The shape page fields of one side of a group copy, each indexed by shape slot: two
/// values, the box (four `f32` a slot), two more values, the kind (`i16`), two more values
/// and the first point (`i16`, one more slot past the page for the last shape's end).
#[derive(Clone, Copy)]
pub(crate) struct ShapePage {
    pub(crate) a: Ptr,
    pub(crate) b: Ptr,
    pub(crate) bx: Ptr,
    pub(crate) c: Ptr,
    pub(crate) d: Ptr,
    pub(crate) kind: Ptr,
    pub(crate) e: Ptr,
    pub(crate) f: Ptr,
    pub(crate) first: Ptr,
}

/// The memory of store `b` (stores past the third share the fourth).
fn store(b: i32) -> Ptr {
    match b {
        1 => REGION_STORES[0],
        2 => REGION_STORES[1],
        3 => REGION_STORES[2],
        _ => REGION_STORES[3],
    }
}

/// Store `b`'s point window and its shape page fields.
pub(crate) fn store_window(b: i32) -> (Ptr, ShapePage) {
    let w = store(b);
    let page = ShapePage {
        a: w + 0xa000,
        b: w + 0xa174,
        bx: w + 0xa2e8,
        c: w + 0xa8b8,
        d: w + 0xaa2c,
        kind: w + 0xae88,
        e: w + 0xaba0,
        f: w + 0xad14,
        first: w + 0xaf42,
    };
    (w, page)
}

impl Engine {
    /// Stores point (`*x`, `*y`) of kind `*kind` in slot `*slot` of store `*b`'s window,
    /// counts it and marks its sub-page for writing back.
    pub(crate) fn add_point(&mut self, x: Ptr, y: Ptr, kind: Ptr, slot: Ptr, b: Ptr) {
        let b = self.i(b);
        let c = point_count(b);
        let n = self.i(c);
        self.set_i(c, n.wrapping_add(1));
        let base = store(b);
        let s = self.i(slot) as Ptr;
        let xv = self.i(x);
        self.set_i(base - 4 + 4 * s, xv);
        let yv = self.i(y);
        self.set_i(base + 0x3ffc + 4 * s, yv);
        let kv = self.h(kind);
        self.set_h(base + 0x7ffe + 2 * s, kv);
        let k = (self.i(slot).wrapping_mul(self.i(subs(b))) - 1) / WINDOW + 1;
        self.set_i(sub_dirty(b, k), 1);
    }

    /// Brings the shape page of store `*b` holding shape `*n` into memory (writing the
    /// held one back first when changed) and sets `*slot` to the shape's slot on it.
    pub(crate) fn shape_slot(&mut self, n: Ptr, slot: Ptr, b: Ptr) {
        let bv = self.i(b);
        let rec = ((self.i(n) - 1) / SHAPES_PER_PAGE)
            .wrapping_mul(self.i(record_stride(bv)))
            .wrapping_add(self.i(shape_base(bv)));
        let held = self.i(shape_held(bv));
        if rec != held {
            let mark = self.mark();
            let len = self.int(RECORD);
            let step = self.int(1);
            let page = store(bv) + SHAPE_PAGE;
            if 0 < self.i(shape_dirty(bv)) {
                let r = self.int(held);
                self.write_record(UNIT_REGIONS, r, page, len, step);
                self.write_record(UNIT_REGIONS, r, page + 0x800, len, step);
                self.set_i(shape_dirty(self.i(b)), 0);
            }
            let bv = self.i(b);
            self.set_i(shape_held(bv), rec);
            if self.i(n) <= self.i(shape_count(bv)) {
                let r = self.int(rec);
                let page = store(bv) + SHAPE_PAGE;
                self.read_record(UNIT_REGIONS, r, page, len, step);
                self.read_record(UNIT_REGIONS, r, page + 0x800, len, step);
            }
            self.release(mark);
        }
        let n = self.i(n);
        let mut s = n % SHAPES_PER_PAGE;
        if s <= 0 {
            s = SHAPES_PER_PAGE;
        }
        self.set_i(slot, s);
    }

    /// Steps shape slot `*slot` of store `*b` by `*step`, paging when it leaves the page.
    pub(crate) fn next_shape(&mut self, slot: Ptr, step: Ptr, b: Ptr) {
        let s = self.i(slot).wrapping_add(self.i(step));
        self.set_i(slot, s);
        if (s.wrapping_sub(1) as u32) <= (SHAPES_PER_PAGE - 1) as u32 {
            return;
        }
        let bv = self.i(b);
        let pages = (self.i(shape_held(bv)) - self.i(shape_base(bv))) / self.i(record_stride(bv));
        let mark = self.mark();
        let n = self.int(pages.wrapping_mul(SHAPES_PER_PAGE).wrapping_add(s));
        self.shape_slot(n, slot, b);
        self.release(mark);
    }

    /// Writes the changed sub-pages `*lo` to `*hi` of store `*b`'s point window back.
    pub(crate) fn write_point_pages(&mut self, lo: Ptr, hi: Ptr, b: Ptr) {
        self.point_pages(lo, hi, b, true);
    }

    /// Reads sub-pages `*lo` to `*hi` of store `*b`'s point window that hold stored points.
    pub(crate) fn read_point_pages(&mut self, lo: Ptr, hi: Ptr, b: Ptr) {
        self.point_pages(lo, hi, b, false);
    }

    /// The five records of each sub-page (x and y two each, kinds one) between the point
    /// window and the region file. Every sub-page goes to the records of the window's
    /// page; each handled sub-page is left clean.
    fn point_pages(&mut self, lo: Ptr, hi: Ptr, b: Ptr, write: bool) {
        let first = self.i(lo);
        let last = self.i(hi);
        let mut k = first;
        while k <= last {
            let bv = self.i(b);
            let sb = self.i(subs(bv));
            let go = if write {
                0 < self.i(sub_dirty(bv, k))
            } else {
                let start =
                    ((k << 12).wrapping_sub(WINDOW) / sb).wrapping_add(self.i(window_first(bv)));
                start <= self.i(point_count(bv))
            };
            if go {
                let page = self.i(window_page(bv));
                let mut r = page % sb;
                if r <= 0 {
                    r = sb;
                }
                let at = ((page - 1) / sb)
                    .wrapping_mul(self.i(record_stride(bv)))
                    .wrapping_add(self.i(point_base(bv)));
                let kinds_rec = at + 4 * sb + r - 1;
                let x_rec = at + 2 * r - 2;
                let y_rec = x_rec + 2 * sb;
                let base = store(bv);
                let mark = self.mark();
                let len = self.int(RECORD);
                let step = self.int(0);
                let recs = [
                    (x_rec, 2 * k - 2),
                    (x_rec + 1, 2 * k - 1),
                    (y_rec, 2 * k - 2 + 2 * sb),
                    (y_rec + 1, 2 * k - 1 + 2 * sb),
                    (kinds_rec, 2 * k - 1 + 4 * sb - k),
                ];
                for (rec, slot) in recs {
                    let r = self.int(rec);
                    let buf = base + RECORD as Ptr * slot as Ptr;
                    if write {
                        self.write_record(UNIT_REGIONS, r, buf, len, step);
                    } else {
                        self.read_record(UNIT_REGIONS, r, buf, len, step);
                    }
                }
                self.release(mark);
            }
            let bv = self.i(b);
            self.set_i(sub_dirty(bv, k), 0);
            k += 1;
        }
    }

    /// Moves window points of store `*b` so that slots `*from` to `*to` (walked from
    /// `*from`) take the points `4097 - *to - *from` slots away.
    pub(crate) fn shift_points(&mut self, from: Ptr, to: Ptr, b: Ptr) {
        let f = self.i(from);
        let t = self.i(to);
        let base = store(self.i(b));
        let (step, count) = if f <= t { (1, t - f) } else { (-1, f - t) };
        let mut dst = f as Ptr;
        let mut src = (WINDOW + 1 - t) as Ptr;
        for _ in 0..=count {
            let x = self.i(base - 4 + 4 * src);
            self.set_i(base - 4 + 4 * dst, x);
            let y = self.i(base + 0x3ffc + 4 * src);
            self.set_i(base + 0x3ffc + 4 * dst, y);
            let k = self.h(base + 0x7ffe + 2 * src);
            self.set_h(base + 0x7ffe + 2 * dst, k);
            dst += step;
            src += step;
        }
    }

    /// Moves store `*b`'s point window so it holds point `*n` and sets `*slot` to the
    /// point's slot in it: a whole number of sub-pages is written back, the kept points
    /// slide over and the uncovered sub-pages are read.
    pub(crate) fn point_slot(&mut self, n: Ptr, slot: Ptr, b: Ptr) {
        let bv = self.i(b);
        let sb = self.i(subs(bv));
        let per = WINDOW / sb;
        let nv = self.i(n);
        let first = self.i(window_first(bv));
        let mark = self.mark();
        let one = self.int(1);
        let full = self.int(WINDOW);
        if nv < first {
            let d = first - nv;
            self.set_i(slot, d);
            let q = (d - 1) / per;
            let moved = q + 1;
            let read_hi = if moved < sb {
                let lo = self.int(sb - moved + 1);
                self.write_point_pages(lo, subs(bv), b);
                let to = self.int(moved * per + 1);
                self.shift_points(full, to, b);
                let sb = self.i(subs(self.i(b)));
                // Only the last sub-page's flag is carried over, and only when exactly
                // one sub-page stays.
                if sb == q + 2 {
                    let bb = self.i(b);
                    let v = self.i(sub_dirty(bb, sb - moved));
                    self.set_i(sub_dirty(bb, sb), v);
                }
                self.int(moved)
            } else {
                self.write_point_pages(one, subs(bv), b);
                let v = self.i(subs(self.i(b)));
                self.int(v)
            };
            let bv = self.i(b);
            let first = self.i(window_first(bv)) - per * moved;
            self.set_i(window_first(bv), first);
            self.set_i(slot, self.i(n) - first + 1);
            let p = self.i(window_page(bv));
            self.set_i(window_page(bv), p - moved);
            self.read_point_pages(one, read_hi, b);
        } else if first + 0xfff < nv {
            self.set_i(slot, nv - first - 0xfff);
            let moved = (nv - first - WINDOW) / per + 1;
            let read_lo = if moved < sb {
                let hi = self.int(moved);
                self.write_point_pages(one, hi, b);
                let rest = self.i(subs(self.i(b))) - moved;
                let to = self.int(rest * per);
                self.shift_points(one, to, b);
                let lo = self.int(rest + 1);
                if 1 < rest + 1 {
                    let bb = self.i(b);
                    for j in 0..rest {
                        let v = self.i(sub_dirty(bb, 1 + j + moved));
                        self.set_i(sub_dirty(bb, 1 + j), v);
                    }
                }
                lo
            } else {
                self.write_point_pages(one, subs(bv), b);
                self.int(1)
            };
            let bv = self.i(b);
            let first = per * moved + self.i(window_first(bv));
            self.set_i(window_first(bv), first);
            self.set_i(slot, self.i(n) - first + 1);
            let p = self.i(window_page(bv));
            self.set_i(window_page(bv), p + moved);
            self.read_point_pages(read_lo, subs(bv), b);
        } else {
            self.set_i(slot, nv - first + 1);
        }
        self.release(mark);
    }

    /// Steps point slot `*slot` of store `*b` by `*step`, moving the window when it leaves.
    pub(crate) fn next_point(&mut self, slot: Ptr, step: Ptr, b: Ptr) {
        let s = self.i(slot).wrapping_add(self.i(step));
        self.set_i(slot, s);
        if (s.wrapping_sub(1) as u32) <= (WINDOW - 1) as u32 {
            return;
        }
        let bv = self.i(b);
        let mark = self.mark();
        let n = self.int(s.wrapping_add(self.i(window_first(bv))) - 1);
        self.point_slot(n, slot, b);
        self.release(mark);
    }

    /// Appends group `*g` of store `*from` to store `*to` as a new group, every shape and
    /// point moved by (`*dx`, `*dy`): shapes of negative kind are left out. `dst` and `src`
    /// are the two stores' shape pages, `xs`, `ys`, `kinds` the source's point window.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn copy_group(
        &mut self,
        dst: ShapePage,
        to: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        src: ShapePage,
        from: Ptr,
        g: Ptr,
        dx: Ptr,
        dy: Ptr,
    ) {
        let mark = self.mark();
        let shape = self.alloc(4);
        let dst_shape = self.alloc(4);
        let src_shape = self.alloc(4);
        let dst_point = self.alloc(4);
        let src_point = self.alloc(4);
        let src_slot = self.alloc(4);
        let first_point = self.alloc(4);
        let px = self.alloc(4);
        let py = self.alloc(4);
        let one = self.int(1);
        let tb = self.i(to);
        let ng = self.i(group_count(tb)).wrapping_add(1);
        self.set_i(group_count(tb), ng);
        let ns = self.i(shape_count(tb)).wrapping_add(1);
        self.set_i(shape, ns);
        self.set_i(group_first(tb, ng), ns);
        let np = self.i(point_count(tb)).wrapping_add(1);
        self.set_i(first_point, np);
        self.point_slot(first_point, dst_point, to);
        self.shape_slot(shape, dst_shape, to);
        let (fb, fg) = (self.i(from), self.i(g));
        let mut s = self.i(group_first(fb, fg));
        let last = self.i(group_last(fb, fg));
        self.set_i(shape, s);
        while s <= last {
            self.shape_slot(shape, src_shape, from);
            let ss = self.i(src_shape) as Ptr;
            let kind = self.h(src.kind + 2 * (ss - 1));
            if 0 <= kind {
                let ds = self.i(dst_shape) as Ptr;
                let v = self.i(src.a + 4 * (ss - 1));
                self.set_i(dst.a + 4 * (ds - 1), v);
                let v = self.i(src.b + 4 * (ss - 1));
                self.set_i(dst.b + 4 * (ds - 1), v);
                let (mx, my) = (self.f(dx), self.f(dy));
                let sb = src.bx + 16 * (ss - 1);
                let db = dst.bx + 16 * (ds - 1);
                for k in 0..4 {
                    let m = if k % 2 == 0 { mx } else { my };
                    let v = m + self.f(sb + 4 * k);
                    self.set_f(db + 4 * k, v);
                }
                let v = mx + self.f(src.c + 4 * (ss - 1));
                self.set_f(dst.c + 4 * (ds - 1), v);
                let v = my + self.f(src.d + 4 * (ss - 1));
                self.set_f(dst.d + 4 * (ds - 1), v);
                self.set_h(dst.kind + 2 * (ds - 1), kind);
                let v = mx + self.f(src.e + 4 * (ss - 1));
                self.set_f(dst.e + 4 * (ds - 1), v);
                let v = my + self.f(src.f + 4 * (ss - 1));
                self.set_f(dst.f + 4 * (ds - 1), v);
                let tb = self.i(to);
                let start = (self.i(point_count(tb)) as i16).wrapping_add(1);
                self.set_h(dst.first + 2 * (ds - 1), start);
                // Read after the write above: the two pages may be the same.
                let p1 = self.h(src.first + 2 * ss);
                let p0 = self.h(src.first + 2 * (ss - 1));
                self.set_h(dst.first + 2 * ds, start.wrapping_add(p1).wrapping_sub(p0));
                let c = self.i(shape_count(tb)).wrapping_add(1);
                self.set_i(shape_count(tb), c);
                self.set_i(shape_dirty(tb), 1);
                let gb = group_box(tb, ng);
                if c == self.i(group_first(tb, ng)) {
                    for k in 0..4 {
                        let v = self.i(db + 4 * k);
                        self.set_i(gb + 4 * k, v);
                    }
                } else {
                    for k in 0..2 {
                        let hi = self.f(db + 4 * k);
                        if hi > self.f(gb + 4 * k) {
                            self.set_f(gb + 4 * k, hi);
                        }
                        let lo = self.f(db + 8 + 4 * k);
                        if self.f(gb + 8 + 4 * k) > lo {
                            self.set_f(gb + 8 + 4 * k, lo);
                        }
                    }
                }
                self.set_i(src_point, i32::from(p0));
                let at = src_slot;
                self.point_slot(src_point, at, from);
                let end = i32::from(self.h(src.first + 2 * ss));
                let mut p = self.i(src_point);
                while p < end {
                    let sp = self.i(at) as Ptr;
                    let x = self.f(xs + 4 * (sp - 1)) + self.f(dx);
                    self.set_f(px, x);
                    let y = self.f(ys + 4 * (sp - 1)) + self.f(dy);
                    self.set_f(py, y);
                    self.add_point(px, py, kinds + 2 * (sp - 1), dst_point, to);
                    self.next_point(at, one, from);
                    self.next_point(dst_point, one, to);
                    p += 1;
                }
                self.next_shape(dst_shape, one, to);
            }
            s = self.i(shape).wrapping_add(1);
            self.set_i(shape, s);
        }
        let tb = self.i(to);
        let v = self.i(shape_count(tb));
        self.set_i(group_last(tb, ng), v);
        self.release(mark);
    }

    /// Appends group `*g` of store `*from` to store `*to` as that store's group `*g` (the
    /// group starting after group `*g - 1`), shapes of negative kind left out and positive
    /// kinds raised by `*raise`. `dst` and `src` are the two stores' shape pages, `xs`,
    /// `ys`, `kinds` the source's point window.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn move_group(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        src: ShapePage,
        from: Ptr,
        dst: ShapePage,
        to: Ptr,
        g: Ptr,
        raise: Ptr,
    ) {
        let tb = self.i(to);
        let gv = self.i(g);
        let start = if gv < 2 {
            1
        } else {
            self.i(group_last(tb, gv - 1)).wrapping_add(1)
        };
        self.set_i(group_first(tb, gv), start);
        let mark = self.mark();
        let dst_point = self.alloc(4);
        let dst_shape = self.alloc(4);
        let src_shape = self.alloc(4);
        let src_point = self.alloc(4);
        let src_slot = self.alloc(4);
        let one = self.int(1);
        let n = self.int(self.i(point_count(tb)).wrapping_add(1));
        self.point_slot(n, dst_point, to);
        self.set_i(n, self.i(shape_count(tb)).wrapping_add(1));
        self.shape_slot(n, dst_shape, to);
        let fb = self.i(from);
        let shape = self.int(self.i(group_first(fb, gv)));
        let last = self.i(group_last(fb, gv));
        while self.i(shape) <= last {
            self.shape_slot(shape, src_shape, from);
            let ss = self.i(src_shape) as Ptr;
            let mut kind = self.h(src.kind + 2 * (ss - 1));
            if 0 <= kind {
                let ds = self.i(dst_shape) as Ptr;
                let copy = |e: &mut Self, d: Ptr, s: Ptr| {
                    let v = e.i(s);
                    e.set_i(d, v);
                };
                copy(self, dst.a + 4 * (ds - 1), src.a + 4 * (ss - 1));
                copy(self, dst.b + 4 * (ds - 1), src.b + 4 * (ss - 1));
                let db = dst.bx + 16 * (ds - 1);
                for k in 0..4 {
                    copy(self, db + 4 * k, src.bx + 16 * (ss - 1) + 4 * k);
                }
                copy(self, dst.c + 4 * (ds - 1), src.c + 4 * (ss - 1));
                copy(self, dst.d + 4 * (ds - 1), src.d + 4 * (ss - 1));
                if 0 < kind {
                    kind = kind.wrapping_add(self.h(raise));
                }
                self.set_h(dst.kind + 2 * (ds - 1), kind);
                copy(self, dst.e + 4 * (ds - 1), src.e + 4 * (ss - 1));
                copy(self, dst.f + 4 * (ds - 1), src.f + 4 * (ss - 1));
                let tb = self.i(to);
                let begin = (self.i(point_count(tb)) as i16).wrapping_add(1);
                self.set_h(dst.first + 2 * (ds - 1), begin);
                let p1 = self.h(src.first + 2 * ss);
                let p0 = self.h(src.first + 2 * (ss - 1));
                self.set_h(dst.first + 2 * ds, begin.wrapping_add(p1).wrapping_sub(p0));
                let c = self.i(shape_count(tb)).wrapping_add(1);
                self.set_i(shape_count(tb), c);
                self.set_i(shape_dirty(tb), 1);
                let gb = group_box(tb, gv);
                if c == self.i(group_first(tb, gv)) {
                    for k in 0..4 {
                        copy(self, gb + 4 * k, db + 4 * k);
                    }
                } else {
                    for k in 0..2 {
                        let hi = self.f(db + 4 * k);
                        if hi > self.f(gb + 4 * k) {
                            self.set_f(gb + 4 * k, hi);
                        }
                        let lo = self.f(db + 8 + 4 * k);
                        if self.f(gb + 8 + 4 * k) > lo {
                            self.set_f(gb + 8 + 4 * k, lo);
                        }
                    }
                }
                self.set_i(src_point, i32::from(p0));
                self.point_slot(src_point, src_slot, from);
                let end = i32::from(self.h(src.first + 2 * ss));
                let mut p = self.i(src_point);
                while p < end {
                    let sp = self.i(src_slot) as Ptr - 1;
                    self.add_point(xs + 4 * sp, ys + 4 * sp, kinds + 2 * sp, dst_point, to);
                    self.next_point(dst_point, one, to);
                    self.next_point(src_slot, one, from);
                    p += 1;
                }
                self.next_shape(dst_shape, one, to);
            }
            let v = self.i(shape) + 1;
            self.set_i(shape, v);
        }
        let tb = self.i(to);
        let v = self.i(shape_count(tb));
        self.set_i(group_last(tb, gv), v);
        self.release(mark);
    }

    /// Adds to store `*b` a copy of its group `*g` moved by (`*dx`, `*dy`), as a new
    /// group after the store's last. The group's points (`xs`/`ys`/`kinds`, the store's
    /// window) and shapes (`page`) go through store `*t` (window `txs`/`tys`/`tkinds`,
    /// shape page `tmp`), moved on the way out, and come back at the end of the store,
    /// shapes moved on the way back.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn duplicate_group(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        page: ShapePage,
        b: Ptr,
        g: Ptr,
        txs: Ptr,
        tys: Ptr,
        tkinds: Ptr,
        tmp: ShapePage,
        t: Ptr,
        dx: Ptr,
        dy: Ptr,
    ) {
        let bv = self.i(b);
        let ng = self.i(group_count(bv)).wrapping_add(1);
        self.set_i(group_count(bv), ng);
        let s0 = self.i(shape_count(bv)).wrapping_add(1);
        self.set_i(group_first(bv, ng), s0);
        let gv = self.i(g);
        let f0 = self.i(group_first(bv, gv));
        let last_new = s0.wrapping_add(self.i(group_last(bv, gv))).wrapping_sub(f0);
        self.set_i(group_last(bv, ng), last_new);
        let (mx, my) = (self.f(dx), self.f(dy));
        for k in 0..4 {
            let m = if k % 2 == 0 { mx } else { my };
            let v = m + self.f(group_box(bv, gv) + 4 * k);
            self.set_f(group_box(bv, ng) + 4 * k, v);
        }
        if s0 > last_new {
            return;
        }
        let mark = self.mark();
        let slot = self.alloc(4);
        let n = self.alloc(4);
        let start = self.alloc(4);
        let src = self.alloc(4);
        let tslot = self.alloc(4);
        let one = self.int(1);
        let back = self.int(-1);
        self.shape_slot(group_last(bv, gv), slot, b);
        let end = i32::from(self.h(page.first + 2 * self.i(slot) as Ptr));
        self.set_i(n, f0);
        self.shape_slot(n, slot, b);
        let first_slot = self.i(slot);
        let p0 = i32::from(self.h(page.first + 2 * (first_slot as Ptr - 1)));
        self.set_i(start, p0);
        let npts = end.wrapping_sub(p0);
        let shift = self
            .i(point_count(self.i(b)))
            .wrapping_add(1)
            .wrapping_sub(p0);
        self.point_slot(start, src, b);
        self.point_slot(one, tslot, t);
        let page_of = |v: i32| v.wrapping_sub(1) / 4096;
        let (tv, bv) = (self.i(t), self.i(b));
        let top = page_of(npts.wrapping_mul(self.i(subs(bv)))).min(self.i(subs(tv)));
        for k in 0..=top {
            self.set_i(sub_dirty(tv, k + 1), 1);
        }
        if npts > 0 {
            let mut i = 1;
            loop {
                let d = self.i(src) as Ptr - 1;
                let ts = self.i(tslot);
                let ti = ts as Ptr - 1;
                let v = self.f(xs + 4 * d) + self.f(dx);
                self.set_f(txs + 4 * ti, v);
                let v = self.f(ys + 4 * d) + self.f(dy);
                self.set_f(tys + 4 * ti, v);
                let v = self.h(kinds + 2 * d);
                self.set_h(tkinds + 2 * ti, v);
                if ts > 0xfff {
                    let c = self.i(t);
                    let last = self.i(subs(c));
                    self.set_i(sub_dirty(c, last), 1);
                }
                self.next_point(tslot, one, t);
                self.next_point(src, one, b);
                i += 1;
                if i > npts {
                    break;
                }
            }
        }
        let bv = self.i(b);
        self.set_i(n, npts.wrapping_add(self.i(point_count(bv))));
        self.point_slot(n, src, b);
        let bv = self.i(b);
        let v = self.i(n);
        self.set_i(point_count(bv), v);
        let sb = self.i(subs(bv));
        let sl = self.i(src);
        let hi = page_of(sb.wrapping_mul(sl));
        let span = sl.wrapping_sub(npts).wrapping_add(1);
        let lo = if span > 0 {
            page_of(sb.wrapping_mul(span))
        } else {
            0
        };
        for k in lo..=hi {
            self.set_i(sub_dirty(bv, k + 1), 1);
        }
        if npts > 0 {
            let mut i = 1;
            loop {
                self.next_point(tslot, back, t);
                let d = self.i(tslot) as Ptr - 1;
                let dv = self.i(src);
                let di = dv as Ptr - 1;
                let v = self.i(txs + 4 * d);
                self.set_i(xs + 4 * di, v);
                let v = self.i(tys + 4 * d);
                self.set_i(ys + 4 * di, v);
                let v = self.h(tkinds + 2 * d);
                self.set_h(kinds + 2 * di, v);
                if dv > 1 {
                    self.next_point(src, back, b);
                } else if npts != i {
                    self.next_point(src, back, b);
                    let bv = self.i(b);
                    self.set_i(sub_dirty(bv, 1), 1);
                }
                i += 1;
                if i > npts {
                    break;
                }
            }
        }
        let (bv, gv) = (self.i(b), self.i(g));
        let span = self
            .i(group_last(bv, gv))
            .wrapping_sub(self.i(group_first(bv, gv)));
        let shapes = span.wrapping_add(1);
        self.set_i(src, first_slot);
        self.shape_slot(one, tslot, t);
        if shapes > 0 {
            let copy = |e: &mut Self, d: Ptr, s: Ptr| {
                let v = e.i(s);
                e.set_i(d, v);
            };
            let mut i = 0;
            loop {
                let ss = self.i(src) as Ptr;
                let ts = self.i(tslot) as Ptr;
                let (so, to) = (4 * (ss - 1), 4 * (ts - 1));
                copy(self, tmp.a + to, page.a + so);
                copy(self, tmp.b + to, page.b + so);
                copy(self, tmp.c + to, page.c + so);
                copy(self, tmp.d + to, page.d + so);
                copy(self, tmp.e + to, page.e + so);
                copy(self, tmp.f + to, page.f + so);
                let v = self.h(page.kind + 2 * (ss - 1));
                self.set_h(tmp.kind + 2 * (ts - 1), v);
                for k in 0..4 {
                    copy(
                        self,
                        tmp.bx + 16 * (ts - 1) + 4 * k,
                        page.bx + 16 * (ss - 1) + 4 * k,
                    );
                }
                let v = (shift as i16).wrapping_add(self.h(page.first + 2 * (ss - 1)));
                self.set_h(tmp.first + 2 * (ts - 1), v);
                let v = (shift as i16).wrapping_add(self.h(page.first + 2 * ss));
                self.set_h(tmp.first + 2 * ts, v);
                let tv = self.i(t);
                self.set_i(shape_dirty(tv), 1);
                self.next_shape(tslot, one, t);
                self.next_shape(src, one, b);
                i += 1;
                if i > span {
                    break;
                }
            }
        }
        let bv = self.i(b);
        self.set_i(n, shapes.wrapping_add(self.i(shape_count(bv))));
        self.shape_slot(n, src, b);
        let bv = self.i(b);
        let v = self.i(n);
        self.set_i(shape_count(bv), v);
        if shapes > 0 {
            let mut i = 1;
            loop {
                self.next_shape(tslot, back, t);
                let ts = self.i(tslot) as Ptr;
                let ds = self.i(src) as Ptr;
                let (so, to) = (4 * (ts - 1), 4 * (ds - 1));
                let v = self.i(tmp.a + so);
                self.set_i(page.a + to, v);
                let v = self.i(tmp.b + so);
                self.set_i(page.b + to, v);
                let mx = self.f(dx);
                let v = mx + self.f(tmp.c + so);
                self.set_f(page.c + to, v);
                let my = self.f(dy);
                let v = my + self.f(tmp.d + so);
                self.set_f(page.d + to, v);
                let v = mx + self.f(tmp.e + so);
                self.set_f(page.e + to, v);
                let v = my + self.f(tmp.f + so);
                self.set_f(page.f + to, v);
                let v = self.h(tmp.kind + 2 * (ts - 1));
                self.set_h(page.kind + 2 * (ds - 1), v);
                for k in 0..4 {
                    let m = if k % 2 == 0 { mx } else { my };
                    let v = m + self.f(tmp.bx + 16 * (ts - 1) + 4 * k);
                    self.set_f(page.bx + 16 * (ds - 1) + 4 * k, v);
                }
                let v = self.h(tmp.first + 2 * (ts - 1));
                self.set_h(page.first + 2 * (ds - 1), v);
                let v = self.h(tmp.first + 2 * ts);
                self.set_h(page.first + 2 * ds, v);
                let bv = self.i(b);
                self.set_i(shape_dirty(bv), 1);
                if shapes != i {
                    self.next_shape(src, back, b);
                }
                i += 1;
                if i == shapes.wrapping_add(1) {
                    break;
                }
            }
        }
        self.release(mark);
    }

    /// Whether store `*b` holds no group with points.
    pub(crate) fn store_empty(&self, b: Ptr) -> bool {
        let b = self.i(b);
        let mut g = 1;
        while g <= self.i(group_count(b)) {
            if self.i(group_first(b, g)) <= self.i(group_last(b, g)) {
                return false;
            }
            g += 1;
        }
        true
    }

    /// Empties store `*b`, setting its flag to `*flag` and its records to the store's own
    /// stretch of the region file.
    pub(crate) fn reset_store(&mut self, b: Ptr, flag: Ptr) {
        let bv = self.i(b);
        let f = self.i(flag);
        self.set_i(REGION_HEAD + 0x32c + 4 * bv as Ptr, f);
        self.set_i(point_count(bv), 0);
        self.set_i(group_count(bv), 0);
        let base = (bv - 1).wrapping_mul(22);
        self.set_i(point_base(bv), base + 1);
        self.set_i(record_stride(bv), 88);
        self.set_i(subs(bv), 4);
        self.set_i(window_page(bv), 1);
        self.set_i(window_first(bv), 1);
        for k in 1..=4 {
            self.set_i(sub_dirty(bv, k), 0);
        }
        self.set_i(shape_count(bv), 0);
        self.set_i(shape_dirty(bv), 0);
        self.set_i(shape_base(bv), base + 21);
        self.set_i(shape_held(bv), base + 21);
    }

    /// Loads saved store `*save` into store `*b`: its header (counts, groups and their
    /// boxes), every shape page and every point of its window, all marked changed so they
    /// reach the region file. `window` is the store's point window and `page` its shape
    /// page fields.
    pub(crate) fn load_store(&mut self, save: Ptr, b: Ptr, window: Ptr, page: ShapePage) {
        let mark = self.mark();
        let rec = self.int(self.i(SAVED_STORES) + self.i(save) - 1);
        let len = self.int(RECORD);
        let zero = self.int(0);
        self.read_record(UNIT_ITEMS, rec, SAVE_BUFFER, len, zero);
        self.reset_store(b, zero);
        let step = SAVED_STORES + 0x1c;
        self.fill_store(b, SAVE_BUFFER, UNIT_ITEMS, rec, step, window, page);
        self.release(mark);
    }

    /// Loads store `*b` from the region file at record `*rec`, the counterpart of
    /// [`Self::save_store_regions`]; the store is not emptied first.
    pub(crate) fn load_store_regions(&mut self, b: Ptr, rec: Ptr, window: Ptr, page: ShapePage) {
        let mark = self.mark();
        let at = self.int(self.i(rec));
        let len = self.int(RECORD);
        let zero = self.int(0);
        let one = self.int(1);
        let buf = REGION_STORES[2];
        self.read_record(UNIT_REGIONS + 4, at, buf, len, zero);
        let v = self.i(rec);
        self.set_i(at, v);
        self.fill_store(b, buf, UNIT_REGIONS + 4, at, one, window, page);
        self.release(mark);
    }

    /// Fills store `*b` from the record just read into `buf`: its header (counts, groups
    /// and their boxes), then every shape page and every point of its window streamed from
    /// the records that follow on `unit`, `*step` apart, all marked changed so they reach
    /// the region file.
    #[allow(clippy::too_many_arguments)]
    fn fill_store(
        &mut self,
        b: Ptr,
        buf: Ptr,
        unit: Ptr,
        rec: Ptr,
        step: Ptr,
        window: Ptr,
        page: ShapePage,
    ) {
        let mark = self.mark();
        let len = self.int(RECORD);
        let one = self.int(1);
        let shapes = self.i(buf);
        let points = self.i(buf + 4);
        let bv = self.i(b);
        let v = self.i(buf + 8);
        self.set_i(group_count(bv), v);
        let v = self.i(buf + 12);
        self.set_i(REGION_HEAD + 0x32c + 4 * bv as Ptr, v);
        for g in 1..=8i32 {
            let v = self.i(buf + 0x10 + 4 * (g as Ptr - 1));
            self.set_i(group_first(bv, g), v);
            let v = self.i(buf + 0x30 + 4 * (g as Ptr - 1));
            self.set_i(group_last(bv, g), v);
        }
        for g in 1..=8 {
            for k in 0..4 {
                let v = self.i(buf + 0x50 + 16 * (g as Ptr - 1) + 4 * k);
                self.set_i(group_box(bv, g) + 4 * k, v);
            }
        }
        let pos = self.int(0xd0);
        let at = self.int(1);
        let slot = self.alloc(4);
        let n = self.alloc(4);
        let q = (shapes - 1) / SHAPES_PER_PAGE;
        let pages = q + 1;
        if 0 < pages {
            let rem = shapes % SHAPES_PER_PAGE;
            let full = 0 < shapes && rem <= 0;
            let mut c = 1;
            loop {
                self.shape_slot(at, slot, b);
                let v = self.i(at) + SHAPES_PER_PAGE;
                self.set_i(at, v);
                self.set_i(shape_dirty(self.i(b)), 1);
                let read = |e: &mut Self, dst: Ptr| {
                    e.unpack(buf, len, pos, rec, unit, dst, n, step, one);
                };
                if c < pages {
                    self.set_i(n, 0x1000);
                    read(self, window + SHAPE_PAGE);
                } else {
                    let cnt = if full { SHAPES_PER_PAGE } else { rem };
                    self.set_i(n, cnt << 4);
                    read(self, page.bx);
                    let v = self.i(n);
                    self.set_i(n, v / 4);
                    for dst in [page.a, page.b, page.c, page.d, page.e, page.f] {
                        read(self, dst);
                    }
                    let v = self.i(n);
                    self.set_i(n, v / 2);
                    read(self, page.kind);
                    let v = self.i(n);
                    self.set_i(n, v + 2);
                    read(self, page.first);
                }
                if q < c {
                    break;
                }
                c += 1;
            }
        }
        let bv = self.i(b);
        self.set_i(shape_count(bv), shapes);
        self.set_i(at, 1);
        let q = (points - 1) / WINDOW;
        let pages = q + 1;
        if 0 < pages {
            let rem = points % WINDOW;
            let full = 0 < points && rem <= 0;
            let mut c = 1;
            loop {
                self.point_slot(at, slot, b);
                let v = self.i(at) + WINDOW;
                self.set_i(at, v);
                let read = |e: &mut Self, dst: Ptr| {
                    e.unpack(buf, len, pos, rec, unit, dst, n, step, one);
                };
                let marked = if c < pages {
                    self.set_i(n, 0xa000);
                    read(self, window);
                    self.i(subs(self.i(b)))
                } else {
                    let cnt = if full { WINDOW } else { rem };
                    self.set_i(n, cnt << 2);
                    read(self, window);
                    read(self, window + 0x4000);
                    let v = self.i(n);
                    self.set_i(n, v / 2);
                    read(self, window + 0x8000);
                    (self.i(n) / 2 + 0xfff) / WINDOW
                };
                self.set_i(n, marked);
                let bb = self.i(b);
                for k in 1..=marked {
                    self.set_i(sub_dirty(bb, k), 1);
                }
                if q < c {
                    break;
                }
                c += 1;
            }
        }
        let bv = self.i(b);
        self.set_i(point_count(bv), points);
        self.release(mark);
    }

    /// Saves store `*b` as saved store `*save`, the counterpart of [`Self::load_store`]:
    /// its header, every shape page and every point of its window, streamed through the
    /// save buffer one record after another.
    pub(crate) fn save_store(&mut self, save: Ptr, b: Ptr, window: Ptr, page: ShapePage) {
        let mark = self.mark();
        let sv = self.i(save);
        if self.i(SAVED_STORES + 4) < sv {
            self.set_i(SAVED_STORES + 4, sv);
        }
        let rec = self.int(sv + self.i(SAVED_STORES) - 1);
        let step = SAVED_STORES + 0x1c;
        let used = self.stream_store(b, SAVE_BUFFER, UNIT_ITEMS, rec, step, window, page);
        if 0 < used {
            let len = self.int(RECORD);
            let zero = self.int(0);
            self.write_record(UNIT_ITEMS, rec, SAVE_BUFFER, len, zero);
        }
        self.release(mark);
    }

    /// Saves store `*b` to the region file from record `*rec` on, through the third store's
    /// arrays as the buffer, and sets `*records` to the records it took.
    pub(crate) fn save_store_regions(
        &mut self,
        b: Ptr,
        rec: Ptr,
        records: Ptr,
        window: Ptr,
        page: ShapePage,
    ) {
        let mark = self.mark();
        let first = self.i(rec);
        let at = self.int(first);
        let one = self.int(1);
        let buf = REGION_STORES[2];
        let used = self.stream_store(b, buf, UNIT_REGIONS + 4, at, one, window, page);
        if used < 1 {
            let v = self.i(at) - 1;
            self.set_i(at, v);
        } else {
            let len = self.int(RECORD);
            let zero = self.int(0);
            self.write_record(UNIT_REGIONS + 4, at, buf, len, zero);
        }
        let n = (self.i(at) as i16)
            .wrapping_add(1)
            .wrapping_sub(self.i(rec) as i16);
        self.set_h(records, n);
        self.release(mark);
    }

    /// Streams store `*b` to records of the file on `unit` through `buf`, from record `*rec`
    /// on, `*step` records apart: its header, every shape page and every point of its
    /// window. Returns the bytes left in `buf` that are not yet written.
    #[allow(clippy::too_many_arguments)]
    fn stream_store(
        &mut self,
        b: Ptr,
        buf: Ptr,
        unit: Ptr,
        rec: Ptr,
        step: Ptr,
        window: Ptr,
        page: ShapePage,
    ) -> i32 {
        let mark = self.mark();
        let len = self.int(RECORD);
        let one = self.int(1);
        let bv = self.i(b);
        let shapes = self.i(shape_count(bv));
        let v = self.i(point_count(bv));
        self.set_i(buf + 4, v);
        let v = self.i(group_count(bv));
        self.set_i(buf + 8, v);
        let v = self.i(REGION_HEAD + 0x32c + 4 * bv as Ptr);
        self.set_i(buf + 12, v);
        self.set_i(buf, shapes);
        for g in 1..=8i32 {
            let v = self.i(group_first(bv, g));
            self.set_i(buf + 0x10 + 4 * (g as Ptr - 1), v);
            let v = self.i(group_last(bv, g));
            self.set_i(buf + 0x30 + 4 * (g as Ptr - 1), v);
        }
        for g in 1..=8 {
            for k in 0..4 {
                let v = self.i(group_box(bv, g) + 4 * k);
                self.set_i(buf + 0x50 + 16 * (g as Ptr - 1) + 4 * k, v);
            }
        }
        let pos = self.int(0xd0);
        let at = self.int(1);
        let slot = self.alloc(4);
        let n = self.alloc(4);
        let write = |e: &mut Self, src: Ptr| {
            e.pack(buf, len, pos, rec, unit, src, n, step, one);
        };
        let q = (shapes - 1) / SHAPES_PER_PAGE;
        let pages = q + 1;
        if 0 < pages {
            let mut c = 1;
            loop {
                self.shape_slot(at, slot, b);
                let v = self.i(at) + SHAPES_PER_PAGE;
                self.set_i(at, v);
                if c < pages {
                    self.set_i(n, 0x1000);
                    write(self, window + SHAPE_PAGE);
                } else {
                    let all = self.i(shape_count(self.i(b)));
                    let mut cnt = all % SHAPES_PER_PAGE;
                    if 0 < all && cnt < 1 {
                        cnt = SHAPES_PER_PAGE;
                    }
                    self.set_i(n, cnt << 4);
                    write(self, page.bx);
                    let v = self.i(n);
                    self.set_i(n, v / 4);
                    for src in [page.a, page.b, page.c, page.d, page.e, page.f] {
                        write(self, src);
                    }
                    let v = self.i(n);
                    self.set_i(n, v / 2);
                    write(self, page.kind);
                    let v = self.i(n);
                    self.set_i(n, v + 2);
                    write(self, page.first);
                }
                if q < c {
                    break;
                }
                c += 1;
            }
        }
        self.set_i(at, 1);
        let points = self.i(point_count(self.i(b)));
        let q = (points - 1) / WINDOW;
        let pages = q + 1;
        if 0 < pages {
            let mut c = 1;
            loop {
                self.point_slot(at, slot, b);
                let v = self.i(at) + WINDOW;
                self.set_i(at, v);
                if c < pages {
                    self.set_i(n, 0xa000);
                    write(self, window);
                } else {
                    let all = self.i(point_count(self.i(b)));
                    let mut cnt = all % WINDOW;
                    if 0 < all && cnt < 1 {
                        cnt = WINDOW;
                    }
                    self.set_i(n, cnt << 2);
                    write(self, window);
                    write(self, window + 0x4000);
                    let v = self.i(n);
                    self.set_i(n, v / 2);
                    write(self, window + 0x8000);
                }
                if q < c {
                    break;
                }
                c += 1;
            }
        }
        let used = self.i(pos);
        self.release(mark);
        used
    }
}
