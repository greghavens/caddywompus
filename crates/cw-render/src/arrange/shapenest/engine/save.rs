//! The cache of plate outlines already turned into region stores: each entry keeps the
//! outline's name, turn and mirror flag and where its store was saved in the region file,
//! so the same outline at the same turn is loaded back instead of built again. Entries
//! sit on chained records of the region file, 63 to a record.

use super::inter::equal_within;
use super::layout::{
    KITS, LOAD_NEXT_FIRST, NAME_MARK, OUTLINE_SAVES, PART_SAVES, PART_STREAM, REGION_HEAD,
    SAVE_NEXT, UNIT_REGIONS,
};
use super::region::{ShapePage, group_first, group_last, store_window};
use super::{Engine, Ptr};

/// Entries on one record of the cache.
const PER_RECORD: i32 = 63;
/// The record length of the cache.
const RECORD: i32 = 2048;
/// The characters of a cached name.
const NAME: i32 = 20;
/// Shapes on a shape page.
const SHAPES_PER_PAGE: i32 = 93;
/// Points in a store's window.
const WINDOW: i32 = 4096;

impl Engine {
    /// Brings `*a` into 0 up to 360 degrees.
    pub(crate) fn wrap_angle(&mut self, a: Ptr) {
        let mut v = self.f(a);
        if 360.0 <= v {
            while 360.0 <= v {
                v -= 360.0;
            }
            self.set_f(a, v);
        }
        let mut v = self.f(a);
        if v < 0.0 {
            while v < 0.0 {
                v += 360.0;
            }
            self.set_f(a, v);
        }
    }

    /// Writes the name of outline `*pos` to the `NAME` characters at `out`: its pool
    /// string, marked when the outline is mirrored, followed by the name mark and a 255
    /// byte when there is a name mark.
    fn outline_name(&mut self, pos: Ptr, out: Ptr) {
        let mark = self.mark();
        let slot = self.kit_page(pos);
        let idx = self.int(self.i(KITS + 0x68c + 4 * slot));
        if 0 < self.m.b(KITS + 0x7c3 + slot) as i8 {
            self.mark_name(idx);
        }
        self.pool_string(idx, out, NAME);
        let m = self.i(NAME_MARK);
        if 0 < m {
            let l = self.trimmed_len(out, NAME);
            self.m.set_b(out + l as Ptr, m as u8);
            self.m.set_b(out + l as Ptr + 1, 0xff);
        }
        self.release(mark);
    }

    /// Writes the cache's open record back when it changed.
    fn flush_outline_saves(&mut self, len: Ptr, zero: Ptr) {
        if 0 < self.i(OUTLINE_SAVES + 0x7ec) {
            self.write_record(
                UNIT_REGIONS + 4,
                OUTLINE_SAVES + 0x7e8,
                OUTLINE_SAVES,
                len,
                zero,
            );
            self.set_i(OUTLINE_SAVES + 0x7ec, 0);
        }
    }

    /// Moves the cache to record `r`, writing the open one back first when it changed.
    fn open_outline_saves(&mut self, r: i32, len: Ptr, zero: Ptr) {
        self.flush_outline_saves(len, zero);
        self.set_i(OUTLINE_SAVES + 0x7e8, r);
        self.read_record(
            UNIT_REGIONS + 4,
            OUTLINE_SAVES + 0x7e8,
            OUTLINE_SAVES,
            len,
            zero,
        );
    }

    /// Looks outline `*pos` at turn `*turn` with mirror flag `*mirror` up in the cache and,
    /// when it is there, loads its saved store into store `*b`. Searches from the open
    /// record along the chain, then from the first record up to where it began. Returns
    /// whether it was found.
    pub(crate) fn load_saved_outline(&mut self, pos: Ptr, turn: Ptr, mirror: Ptr, b: Ptr) -> bool {
        let mark = self.mark();
        let len = self.int(RECORD);
        let zero = self.int(0);
        let name = self.alloc(24);
        let start = self.i(OUTLINE_SAVES + 0x7e8);
        let ang = self.real(self.f(turn));
        self.wrap_angle(ang);
        self.outline_name(pos, name);
        let tol = f32::from_bits(981_668_463);
        let mut first = true;
        let found = 'search: loop {
            let n = self.i(OUTLINE_SAVES + 0x7e0);
            for k in 1..=n.max(0) as Ptr {
                let hit = equal_within(self.f(OUTLINE_SAVES + 0x4e8 + 4 * k), self.f(ang), tol);
                if hit
                    && self.i(mirror) == i32::from(self.h(OUTLINE_SAVES + 0x6e2 + 2 * k))
                    && (0..NAME as Ptr).all(|j| {
                        self.m.b(OUTLINE_SAVES + NAME as Ptr * (k - 1) + j) == self.m.b(name + j)
                    })
                {
                    let (w, page) = store_window(self.i(b));
                    self.load_store_regions(b, OUTLINE_SAVES + 0x5e4 + 4 * k, w, page);
                    break 'search true;
                }
            }
            let next = self.i(OUTLINE_SAVES + 0x7e4);
            if first {
                if 0 < next {
                    self.open_outline_saves(next, len, zero);
                } else {
                    if self.i(OUTLINE_SAVES + 0x7e8) == 1 {
                        break false;
                    }
                    first = false;
                    self.open_outline_saves(1, len, zero);
                }
            } else {
                if next <= 0 {
                    break false;
                }
                self.open_outline_saves(next, len, zero);
                if self.i(OUTLINE_SAVES + 0x7e8) == start {
                    break false;
                }
            }
        };
        self.release(mark);
        found
    }

    /// Adds outline `*pos` at turn `*turn` with mirror flag `*mirror` to the cache and saves
    /// store `*b` for it to the region file's next free records. The entry goes on the
    /// chain's last record, or on a new record chained after it when that one is full.
    pub(crate) fn save_outline(&mut self, pos: Ptr, turn: Ptr, mirror: Ptr, b: Ptr) {
        let mark = self.mark();
        let len = self.int(RECORD);
        let zero = self.int(0);
        let slot = self.kit_page(pos);
        while 0 < self.i(OUTLINE_SAVES + 0x7e4) {
            let next = self.i(OUTLINE_SAVES + 0x7e4);
            self.open_outline_saves(next, len, zero);
        }
        let n = self.i(OUTLINE_SAVES + 0x7e0);
        if n < PER_RECORD {
            self.set_i(OUTLINE_SAVES + 0x7e0, n + 1);
        } else {
            let free = self.i(OUTLINE_SAVES + 0x7f0);
            self.set_i(OUTLINE_SAVES + 0x7e4, free);
            self.write_record(
                UNIT_REGIONS + 4,
                OUTLINE_SAVES + 0x7e8,
                OUTLINE_SAVES,
                len,
                zero,
            );
            self.set_i(OUTLINE_SAVES + 0x7e0, 1);
            self.set_i(OUTLINE_SAVES + 0x7e4, 0);
            self.set_i(OUTLINE_SAVES + 0x7e8, free);
            self.set_i(OUTLINE_SAVES + 0x7f0, free + 1);
        }
        self.set_i(OUTLINE_SAVES + 0x7ec, 1);
        let idx = self.int(self.i(KITS + 0x68c + 4 * slot));
        if 0 < self.m.b(KITS + 0x7c3 + slot) as i8 {
            self.mark_name(idx);
        }
        let k = self.i(OUTLINE_SAVES + 0x7e0) as Ptr;
        let at = OUTLINE_SAVES + NAME as Ptr * (k - 1);
        self.pool_string(idx, at, NAME);
        let m = self.i(NAME_MARK);
        if 0 < m {
            let l = self.trimmed_len(at, NAME);
            self.m.set_b(at + l as Ptr, m as u8);
            self.m.set_b(at + l as Ptr + 1, 0xff);
        }
        let k = self.i(OUTLINE_SAVES + 0x7e0) as Ptr;
        let v = self.f(turn);
        self.set_f(OUTLINE_SAVES + 0x4e8 + 4 * k, v);
        self.wrap_angle(OUTLINE_SAVES + 0x4e8 + 4 * k);
        let k = self.i(OUTLINE_SAVES + 0x7e0) as Ptr;
        let v = self.i(mirror) as i16;
        self.set_h(OUTLINE_SAVES + 0x6e2 + 2 * k, v);
        let free = self.i(OUTLINE_SAVES + 0x7f0);
        self.set_i(OUTLINE_SAVES + 0x5e4 + 4 * k, free);
        let (w, page) = store_window(self.i(b));
        self.save_store_regions(
            b,
            OUTLINE_SAVES + 0x5e4 + 4 * k,
            OUTLINE_SAVES + 0x760 + 2 * k,
            w,
            page,
        );
        let k = self.i(OUTLINE_SAVES + 0x7e0) as Ptr;
        let v = self.i(OUTLINE_SAVES + 0x7f0) + i32::from(self.h(OUTLINE_SAVES + 0x760 + 2 * k));
        self.set_i(OUTLINE_SAVES + 0x7f0, v);
        self.flush_outline_saves(len, zero);
        self.release(mark);
    }

    /// Appends group `*g` of store `*b` to the part save stream as part `*k`: the group's
    /// shape range, box and flag, then each of its shapes (box, values, kind and point
    /// count) and each of its points, chaining records from the saved-stream file's next
    /// free one as they fill. The part's start is kept in the part saves. `window` is the
    /// store's point window, `kind` its point kinds and `page` its shape page fields.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn save_part_group(
        &mut self,
        b: Ptr,
        g: Ptr,
        k: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        page: ShapePage,
    ) {
        let mark = self.mark();
        let len = self.int(RECORD);
        let zero = self.int(0);
        let unit = SAVE_NEXT + 4;
        let rec = PART_STREAM + 0x800;
        let dirty = PART_STREAM + 0x804;
        let pos = PART_STREAM + 0x808;
        let start = if self.i(PART_STREAM + 0x814) != 0 {
            let next = self.i(SAVE_NEXT);
            self.set_i(rec, next);
            self.set_i(PART_STREAM + 0x810, next);
            self.set_i(SAVE_NEXT, next.wrapping_add(1));
            self.set_i(PART_STREAM + 0x80c, 0);
            self.set_i(PART_STREAM + 0x814, 0);
            self.set_i(pos, 0);
            (self.i(rec), 1)
        } else {
            if self.i(rec) != self.i(PART_STREAM + 0x810) {
                if 0 < self.i(dirty) {
                    self.write_record(unit, rec, PART_STREAM, len, zero);
                    self.set_i(dirty, 0);
                }
                let v = self.i(PART_STREAM + 0x810);
                self.set_i(rec, v);
                self.read_record(unit, rec, PART_STREAM, len, zero);
            }
            let p = self.i(PART_STREAM + 0x80c);
            self.set_i(pos, p);
            if p == 0x7fc {
                (self.i(SAVE_NEXT), 1)
            } else {
                (self.i(rec), p + 1)
            }
        };
        let kv = self.i(k) as Ptr;
        self.set_i(PART_SAVES + 0x674 + 4 * kv, start.0);
        self.set_h(PART_SAVES + 0x78a + 2 * kv, start.1 as i16);
        self.set_i(PART_SAVES + 0x818, 1);
        let bv = self.i(b);
        let gv = self.i(g);
        let item = self.alloc(48);
        let mut lo = self.i(group_first(bv, gv));
        let mut hi = self.i(group_last(bv, gv));
        for j in 0..4 {
            let v = self.i(REGION_HEAD + 0xa0 + 16 * (gv + 8 * bv) as Ptr + 4 * j);
            self.set_i(item + 4 * j, v);
        }
        let v = self.i(REGION_HEAD + 0x32c + 4 * bv as Ptr);
        self.set_i(item + 0x10, v);
        self.set_i(item + 0x14, hi - lo + 1);
        let mode = self.int(2);
        let step = self.int(1);
        let n = self.int(24);
        self.pack(PART_STREAM, len, pos, rec, unit, item, n, step, mode);
        let at = self.alloc(4);
        let slot = self.alloc(4);
        let qa = (lo - 1) / SHAPES_PER_PAGE;
        let qb = (hi - 1) / SHAPES_PER_PAGE;
        let (pa, pb) = (qa + 1, qb + 1);
        self.set_i(at, qa * SHAPES_PER_PAGE + 1);
        if qa <= qb {
            self.set_i(n, 44);
            let mut c = pa;
            loop {
                self.shape_slot(at, slot, b);
                let v = self.i(at) + SHAPES_PER_PAGE;
                self.set_i(at, v);
                let mut s = 1;
                if c == pa {
                    s = lo % SHAPES_PER_PAGE;
                    if s == 0 {
                        s = SHAPES_PER_PAGE;
                    }
                    lo = i32::from(self.h(page.first + 2 * (s as Ptr - 1)));
                }
                let mut e = SHAPES_PER_PAGE;
                if c == pb {
                    e = hi % SHAPES_PER_PAGE;
                    if e == 0 && hi != 0 {
                        e = SHAPES_PER_PAGE;
                    }
                    hi = i32::from(self.h(page.first + 2 * e as Ptr)) - 1;
                }
                let mut j = s as Ptr;
                while j <= e as Ptr {
                    for w in 0..4 {
                        let v = self.i(page.bx + 16 * (j - 1) + 4 * w);
                        self.set_i(item + 4 * w, v);
                    }
                    for (o, src) in [page.a, page.b, page.c, page.d, page.e, page.f]
                        .into_iter()
                        .enumerate()
                    {
                        let v = self.i(src + 4 * (j - 1));
                        self.set_i(item + 0x10 + 4 * o as Ptr, v);
                    }
                    let v = self.h(page.kind + 2 * (j - 1));
                    self.set_h(item + 0x28, v);
                    let v = self
                        .h(page.first + 2 * j)
                        .wrapping_sub(self.h(page.first + 2 * (j - 1)));
                    self.set_h(item + 0x2a, v);
                    self.pack(PART_STREAM, len, pos, rec, unit, item, n, step, mode);
                    j += 1;
                }
                if qb < c {
                    break;
                }
                c += 1;
            }
        }
        self.set_i(item, hi - lo + 1);
        self.set_i(n, 4);
        self.pack(PART_STREAM, len, pos, rec, unit, item, n, step, mode);
        let ql = (lo - 1) / WINDOW;
        let qh = (hi - 1) / WINDOW;
        let (pl, ph) = (ql + 1, qh + 1);
        self.set_i(at, ql * WINDOW + 1);
        if ql <= qh {
            self.set_i(n, 10);
            let lr = lo % WINDOW;
            let hr = hi % WINDOW;
            let mut c = pl;
            loop {
                self.point_slot(at, slot, b);
                let v = self.i(at) + WINDOW;
                self.set_i(at, v);
                let mut s = 1;
                if c == pl {
                    s = if lo & 0xfff != 0 { lr } else { WINDOW };
                }
                let mut e = WINDOW;
                let mut run = true;
                if c == ph && (hi & 0xfff != 0 || hi == 0) {
                    if s > hr {
                        run = false;
                    } else {
                        e = hr;
                    }
                }
                if run {
                    let mut j = s as Ptr;
                    while j <= e as Ptr {
                        let v = self.i(xs + 4 * (j - 1));
                        self.set_i(item, v);
                        let v = self.i(ys + 4 * (j - 1));
                        self.set_i(item + 4, v);
                        let v = self.h(kinds + 2 * (j - 1));
                        self.set_h(item + 8, v);
                        self.pack(PART_STREAM, len, pos, rec, unit, item, n, step, mode);
                        j += 1;
                    }
                }
                if qh < c {
                    break;
                }
                c += 1;
            }
        }
        let v = self.i(rec);
        self.set_i(PART_STREAM + 0x810, v);
        let v = self.i(pos);
        self.set_i(PART_STREAM + 0x80c, v);
        self.set_i(dirty, 1);
        self.release(mark);
    }

    /// Multiplies the row (`*x`, `*y`, `*z`) by the 3 by 3 matrix at `m` (row major),
    /// in place.
    pub(crate) fn apply_matrix(&mut self, x: Ptr, y: Ptr, z: Ptr, m: Ptr) {
        let (a, b, c) = (self.f(x), self.f(y), self.f(z));
        let e = |k: Ptr| self.f(m + 4 * k);
        let nx = a * e(0) + b * e(3) + c * e(6);
        let ny = a * e(1) + b * e(4) + c * e(7);
        let nz = a * e(2) + b * e(5) + c * e(8);
        self.set_f(x, nx);
        self.set_f(y, ny);
        self.set_f(z, nz);
    }

    /// Transforms the point (`*x`, `*y`) by matrix `m`.
    fn move_point(&mut self, x: Ptr, y: Ptr, m: Ptr) {
        let mark = self.mark();
        let z = self.real(1.0);
        self.apply_matrix(x, y, z, m);
        self.release(mark);
    }

    /// Loads part `*k`'s saved group from the part save stream as group `*g` of store
    /// `*b`, every shape and point moved by matrix `m`: shape boxes collapse to their
    /// moved centres and grow again by the moved points, as does the group's box, and
    /// with `*mirror` set the point kinds change sign. The first group starts the store
    /// afresh; groups after it follow on from the group before (the fifth on leaves the
    /// next group's start alone). `*k` is left holding the last slot paged in.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn load_part_group(
        &mut self,
        b: Ptr,
        g: Ptr,
        k: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        page: ShapePage,
        m: Ptr,
        mirror: Ptr,
    ) {
        let mark = self.mark();
        let len = self.int(RECORD);
        let zero = self.int(0);
        let one = self.int(1);
        let mode = self.int(2);
        let unit = SAVE_NEXT + 4;
        let rec = PART_STREAM + 0x800;
        let dirty = PART_STREAM + 0x804;
        let pos = PART_STREAM + 0x808;
        let kv = self.i(k) as Ptr;
        if self.i(PART_SAVES + 0x674 + 4 * kv) != self.i(rec) {
            if 0 < self.i(dirty) {
                self.write_record(unit, rec, PART_STREAM, len, zero);
                self.set_i(dirty, 0);
            }
            let kv = self.i(k) as Ptr;
            let v = self.i(PART_SAVES + 0x674 + 4 * kv);
            self.set_i(rec, v);
            self.read_record(unit, rec, PART_STREAM, len, zero);
        }
        let kv = self.i(k) as Ptr;
        let v = i32::from(self.h(PART_SAVES + 0x78a + 2 * kv)) - 1;
        self.set_i(pos, v);
        let item = self.alloc(48);
        let n = self.int(24);
        let cx = self.alloc(4);
        let cy = self.alloc(4);
        let centre = |e: &mut Self| {
            let x = (e.f(item) + e.f(item + 8)) * 0.5;
            e.set_f(cx, x);
            let y = (e.f(item + 4) + e.f(item + 12)) * 0.5;
            e.set_f(cy, y);
            e.move_point(cx, cy, m);
        };
        self.unpack(PART_STREAM, len, pos, rec, unit, item, n, one, mode);
        centre(self);
        let bv = self.i(b);
        let gv = self.i(g);
        let gbox = REGION_HEAD + 0xa0 + 16 * (gv + 8 * bv) as Ptr;
        let (x, y) = (self.f(cx), self.f(cy));
        self.set_f(gbox, x);
        self.set_f(gbox + 4, y);
        self.set_f(gbox + 8, x);
        self.set_f(gbox + 12, y);
        let v = self.i(item + 0x10);
        self.set_i(REGION_HEAD + 0x32c + 4 * bv as Ptr, v);
        let count = self.i(item + 0x14);
        let (first, end) = if gv == 1 {
            self.set_i(group_first(bv, 1), 1);
            self.set_i(LOAD_NEXT_FIRST, 1);
            self.set_i(REGION_HEAD + 0xc + 4 * bv as Ptr, 0);
            self.set_i(group_last(bv, 1), count);
            (1, count.wrapping_add(1))
        } else {
            let first = self.i(group_first(bv, gv));
            let end = first.wrapping_add(count);
            self.set_i(group_last(bv, gv), end.wrapping_sub(1));
            (first, end)
        };
        if gv <= 3 {
            self.set_i(group_first(bv, gv + 1), end);
        }
        let hi = end.wrapping_sub(1);
        let at = self.alloc(4);
        let qa = (first - 1) / SHAPES_PER_PAGE;
        let qb = (end - 2) / SHAPES_PER_PAGE;
        let (pa, pb) = (qa + 1, qb + 1);
        self.set_i(at, qa * SHAPES_PER_PAGE + 1);
        if qa <= qb {
            let fr = first % SHAPES_PER_PAGE;
            let hr = hi % SHAPES_PER_PAGE;
            let whole = hr == 0 && hi != 0;
            self.set_i(n, 44);
            let mut c = pa;
            loop {
                self.shape_slot(at, k, b);
                let v = self.i(at) + SHAPES_PER_PAGE;
                self.set_i(at, v);
                let bv = self.i(b);
                self.set_i(REGION_HEAD + 0x3cc + 4 * bv as Ptr, 1);
                let s = if c == pa {
                    if fr == 0 { SHAPES_PER_PAGE } else { fr }
                } else {
                    1
                };
                let e = if c == pb && !whole {
                    hr
                } else {
                    SHAPES_PER_PAGE
                };
                if s == 1 {
                    let v = self.i(LOAD_NEXT_FIRST) as i16;
                    self.set_h(page.first, v);
                }
                let mut j = s as Ptr;
                while j <= e as Ptr {
                    self.unpack(PART_STREAM, len, pos, rec, unit, item, n, one, mode);
                    centre(self);
                    let (x, y) = (self.f(cx), self.f(cy));
                    let sb = page.bx + 16 * (j - 1);
                    self.set_f(sb, x);
                    self.set_f(sb + 4, y);
                    self.set_f(sb + 8, x);
                    self.set_f(sb + 12, y);
                    let o = 4 * (j - 1);
                    for (src, dst) in [
                        (0x10, page.a),
                        (0x14, page.b),
                        (0x18, page.c),
                        (0x1c, page.d),
                    ] {
                        let v = self.i(item + src);
                        self.set_i(dst + o, v);
                    }
                    self.move_point(page.c + o, page.d + o, m);
                    let v = self.i(item + 0x20);
                    self.set_i(page.e + o, v);
                    let v = self.i(item + 0x24);
                    self.set_i(page.f + o, v);
                    self.move_point(page.e + o, page.f + o, m);
                    let v = self.h(item + 0x28);
                    self.set_h(page.kind + 2 * (j - 1), v);
                    let v = self
                        .h(page.first + 2 * (j - 1))
                        .wrapping_add(self.h(item + 0x2a));
                    self.set_h(page.first + 2 * j, v);
                    j += 1;
                }
                if e == SHAPES_PER_PAGE {
                    let v = i32::from(self.h(page.first + 2 * SHAPES_PER_PAGE as Ptr));
                    self.set_i(LOAD_NEXT_FIRST, v);
                }
                if qb < c {
                    break;
                }
                c += 1;
            }
        }
        let shape = self.int(first);
        let slot = self.alloc(4);
        self.shape_slot(shape, slot, b);
        let mut cur = i32::from(self.h(page.first + 2 * (self.i(slot) as Ptr - 1)));
        self.set_i(n, 4);
        self.unpack(PART_STREAM, len, pos, rec, unit, item, n, one, mode);
        let bv = self.i(b);
        let had = self.i(REGION_HEAD + 0xc + 4 * bv as Ptr);
        let at0 = had.wrapping_add(1);
        let total = had.wrapping_add(self.i(item));
        self.set_i(REGION_HEAD + 0xc + 4 * bv as Ptr, total);
        let ql = had / WINDOW;
        let qh = (total - 1) / WINDOW;
        let (pl, ph) = (ql + 1, qh + 1);
        self.set_i(at, ql * WINDOW + 1);
        if ql <= qh {
            let tr = total % WINDOW;
            self.set_i(n, 10);
            let mut c = pl;
            loop {
                self.point_slot(at, k, b);
                let v = self.i(at) + WINDOW;
                self.set_i(at, v);
                let s = if c == pl {
                    if at0 & 0xfff != 0 {
                        at0 % WINDOW
                    } else {
                        WINDOW
                    }
                } else {
                    1
                };
                let mut e = WINDOW;
                let mut run = true;
                if c == ph && (total & 0xfff != 0 || total == 0) {
                    e = tr;
                    run = s <= tr;
                }
                if run {
                    let mut j = s as Ptr;
                    while j <= e as Ptr {
                        if i32::from(self.h(page.first + 2 * self.i(slot) as Ptr)) <= cur {
                            self.next_shape(slot, one, b);
                        }
                        cur += 1;
                        self.unpack(PART_STREAM, len, pos, rec, unit, item, n, one, mode);
                        let x = xs + 4 * (j - 1);
                        let y = ys + 4 * (j - 1);
                        let v = self.i(item);
                        self.set_i(x, v);
                        let v = self.i(item + 4);
                        self.set_i(y, v);
                        let kd = self.h(item + 8);
                        let kd = if self.i(mirror) == 0 {
                            kd
                        } else {
                            kd.wrapping_neg()
                        };
                        self.set_h(kinds + 2 * (j - 1), kd);
                        self.move_point(x, y, m);
                        let kd = self.h(kinds + 2 * (j - 1));
                        if kd.wrapping_abs() != 1 {
                            let (px, py) = (self.f(x), self.f(y));
                            let bv = self.i(b);
                            let gv = self.i(g);
                            let gbox = REGION_HEAD + 0xa0 + 16 * (gv + 8 * bv) as Ptr;
                            grow(self, gbox, px, py);
                            let sb = page.bx + 16 * (self.i(slot) as Ptr - 1);
                            grow(self, sb, px, py);
                            self.set_i(REGION_HEAD + 0x3cc + 4 * bv as Ptr, 1);
                        }
                        j += 1;
                    }
                }
                let ls = (s - 1) / WINDOW;
                let le = (e - 1) / WINDOW;
                if ls <= le {
                    let bv = self.i(b) as Ptr;
                    self.set_i(REGION_HEAD + 0x32c + 16 * bv + 4 * (ls as Ptr + 1), 1);
                    if ls < le {
                        self.set_i(REGION_HEAD + 0x32c + 16 * bv + 4 * (ls as Ptr + 2), 1);
                    }
                }
                if qh < c {
                    break;
                }
                c += 1;
            }
        }
        self.release(mark);
    }
}

/// Grows the box at `bx` (high x, high y, low x, low y) by the point (`x`, `y`): a value
/// above the high end raises it, otherwise one below the low end lowers that.
fn grow(e: &mut Engine, bx: Ptr, x: f32, y: f32) {
    if x > e.f(bx) {
        e.set_f(bx, x);
    } else if e.f(bx + 8) > x {
        e.set_f(bx + 8, x);
    }
    if y > e.f(bx + 4) {
        e.set_f(bx + 4, y);
    } else if e.f(bx + 12) > y {
        e.set_f(bx + 12, y);
    }
}
