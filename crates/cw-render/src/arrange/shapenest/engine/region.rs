//! The four region stores the outline set operations work in. Each store keeps a window
//! of its points in memory (x, y and kind for 4096 points, written back and read in
//! sub-pages) and one page of its shape table, the rest living in the region file.

use super::layout::{REGION_HEAD, REGION_STORES, UNIT_REGIONS};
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
fn shape_count(b: i32) -> Ptr {
    REGION_HEAD + 4 * (b as Ptr - 1)
}
fn point_count(b: i32) -> Ptr {
    REGION_HEAD + 0xc + 4 * b as Ptr
}
fn sub_dirty(b: i32, k: i32) -> Ptr {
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
fn shape_dirty(b: i32) -> Ptr {
    REGION_HEAD + 0x3cc + 4 * b as Ptr
}
fn shape_base(b: i32) -> Ptr {
    REGION_HEAD + 0x3dc + 4 * b as Ptr
}
fn shape_held(b: i32) -> Ptr {
    REGION_HEAD + 0x3ec + 4 * b as Ptr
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
}
