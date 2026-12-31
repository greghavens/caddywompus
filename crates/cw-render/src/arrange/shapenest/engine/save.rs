//! The cache of plate outlines already turned into region stores: each entry keeps the
//! outline's name, turn and mirror flag and where its store was saved in the region file,
//! so the same outline at the same turn is loaded back instead of built again. Entries
//! sit on chained records of the region file, 63 to a record.

use super::super::math::{cosf, sinf};
use super::inter::equal_within;
use super::layout::CONSTS;
use super::layout::{
    KITS, LOAD_NEXT_FIRST, NAME_MARK, OUTLINE_SAVES, PART_NAMES, PART_SAVES, PART_STREAM,
    REGION_HEAD, SAVE_NEXT, UNIT_REGIONS,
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
/// Names on one record of the saved part names.
const NAMES_PER_RECORD: i32 = 78;
/// Entries on one record of a part's turn list.
const TURNS_PER_RECORD: i32 = 46;
/// How close two turns of a turn list must be to count as the same.
const TURN_MATCH: f32 = 0.001;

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

    /// Binary search of the `len` characters at `key` among the `*n` sorted entries of
    /// `size` characters from `table`: the entry's number when found, otherwise where it
    /// would go.
    fn sorted_slot(&self, key: Ptr, table: Ptr, n: Ptr, len: i32, size: i32) -> i32 {
        let mut hi = self.i(n);
        let mut lo = 1;
        while lo <= hi {
            let mid = (hi + lo) / 2;
            let c = compare_text(self, key, len, table + (size * (mid - 1)) as Ptr, size);
            if c == 0 {
                return mid;
            }
            if c < 0 {
                hi = mid - 1;
            } else {
                lo = mid + 1;
            }
        }
        lo
    }

    /// Writes the saved part names' open record back and reads record `r` in its place,
    /// keeping track of its place in the chain by `step`.
    fn turn_part_names(&mut self, r: i32, step: i32, write: bool) {
        let mark = self.mark();
        let len = self.int(RECORD);
        let zero = self.int(0);
        let unit = PART_NAMES + 0x814;
        if write {
            self.set_i(PART_NAMES + 0x804, 0);
            self.write_record(unit, PART_NAMES + 0x800, PART_NAMES, len, zero);
        }
        self.set_i(PART_NAMES + 0x800, r);
        let v = self.i(PART_NAMES + 0x80c) + step;
        self.set_i(PART_NAMES + 0x80c, v);
        self.read_record(unit, PART_NAMES + 0x800, PART_NAMES, len, zero);
        self.release(mark);
    }

    /// Finds the `len` characters at `key` among the saved part names, adding them in
    /// sorted place (moving later names along the chain of records, which grows by a
    /// record when the last is full) when they are not there yet, and returns the name's
    /// entry on the record then held. The first name starts the chain and empties the
    /// open turn list's name. The record held before is held again afterwards.
    pub(crate) fn part_name_slot(&mut self, key: Ptr, len: i32) -> i32 {
        let mark = self.mark();
        let rlen = self.int(RECORD);
        let zero = self.int(0);
        let unit = PART_NAMES + 0x814;
        let total = self.i(PART_NAMES + 0x808);
        let mut tail = total % NAMES_PER_RECORD;
        if tail <= 0 {
            tail = NAMES_PER_RECORD;
        }
        let mut n = if self.i(PART_NAMES + 0x750) == 0 {
            tail
        } else {
            NAMES_PER_RECORD
        };
        let mut moved = false;
        let found: Option<i32> = 'look: {
            if total == 0 {
                break 'look None;
            }
            loop {
                if 0 < compare_text(self, PART_NAMES, 20, key, len) {
                    if self.i(PART_NAMES + 0x754) == 0 || moved {
                        break 'look Some(-1);
                    }
                    let prev = self.i(PART_NAMES + 0x754);
                    let dirty = 0 < self.i(PART_NAMES + 0x804);
                    self.turn_part_names(prev, -1, dirty);
                    n = NAMES_PER_RECORD;
                    moved = false;
                } else if compare_text(self, PART_NAMES + (20 * (n - 1)) as Ptr, 20, key, len) < 0 {
                    if n < NAMES_PER_RECORD {
                        break 'look Some(-(n + 1));
                    }
                    if self.i(PART_NAMES + 0x750) <= 0 {
                        let free = self.i(SAVE_NEXT);
                        self.set_i(PART_NAMES + 0x750, free);
                        self.set_i(SAVE_NEXT, free.wrapping_add(1));
                        self.write_record(unit, PART_NAMES + 0x800, PART_NAMES, rlen, zero);
                        let v = self.i(PART_NAMES + 0x800);
                        self.set_i(PART_NAMES + 0x754, v);
                        let v = self.i(PART_NAMES + 0x750);
                        self.set_i(PART_NAMES + 0x800, v);
                        self.set_i(PART_NAMES + 0x750, 0);
                        let v = self.i(PART_NAMES + 0x80c) + 1;
                        self.set_i(PART_NAMES + 0x80c, v);
                        break 'look Some(-1);
                    }
                    let next = self.i(PART_NAMES + 0x750);
                    let dirty = 0 < self.i(PART_NAMES + 0x804);
                    self.turn_part_names(next, 1, dirty);
                    moved = true;
                    if self.i(PART_NAMES + 0x750) == 0 {
                        n = tail;
                    }
                } else {
                    let cnt = self.int(n);
                    let at = self.sorted_slot(key, PART_NAMES, cnt, len, 20);
                    if compare_text(self, key, len, PART_NAMES + (20 * (at - 1)) as Ptr, 20) == 0 {
                        break 'look Some(at);
                    }
                    break 'look Some(-at);
                }
                if self.i(PART_NAMES + 0x808) == 0 {
                    break 'look None;
                }
            }
        };
        let at = match found {
            Some(at) if 0 < at => {
                self.release(mark);
                return at;
            }
            Some(at) => -at,
            None => {
                self.set_i(PART_NAMES + 0x750, 0);
                self.set_i(PART_NAMES + 0x754, 0);
                let free = self.i(SAVE_NEXT);
                self.set_i(PART_NAMES + 0x800, free);
                self.set_i(SAVE_NEXT, free.wrapping_add(1));
                self.set_i(PART_NAMES + 0x80c, 1);
                for k in 0..20 {
                    self.m.set_b(PART_SAVES + 0x800 + k, b' ');
                }
                self.set_i(PART_SAVES + 0x818, 0);
                1
            }
        };
        let old = self.i(PART_NAMES + 0x808);
        let new = old.wrapping_add(1);
        self.set_i(PART_NAMES + 0x808, new);
        self.set_i(PART_NAMES + 0x804, 1);
        let mut m = new % NAMES_PER_RECORD;
        if m <= 0 {
            m = NAMES_PER_RECORD;
        }
        let q = old / NAMES_PER_RECORD;
        let place = self.i(PART_NAMES + 0x80c);
        n = if place == q + 1 { m } else { NAMES_PER_RECORD };
        let carry = self.alloc(20);
        let held = self.alloc(20);
        for k in 0..20 {
            let c = if (k as i32) < len {
                self.m.b(key + k)
            } else {
                b' '
            };
            self.m.set_b(carry + k, c);
        }
        let start = self.i(PART_NAMES + 0x800);
        let mut carry_rec = 0;
        let mut carry_n: i16 = 0;
        let mut p = at;
        loop {
            let e = n as Ptr;
            for k in 0..20 {
                let c = self.m.b(PART_NAMES + 20 * (e - 1) + k);
                self.m.set_b(held + k, c);
            }
            let held_rec = self.i(PART_NAMES + 0x614 + 4 * e);
            let held_n = self.h(PART_NAMES + 0x756 + 2 * e);
            let mut i = e;
            while (p as Ptr) < i {
                for k in 0..20 {
                    let c = self.m.b(PART_NAMES + 20 * (i - 2) + k);
                    self.m.set_b(PART_NAMES + 20 * (i - 1) + k, c);
                }
                let v = self.i(PART_NAMES + 0x610 + 4 * i);
                self.set_i(PART_NAMES + 0x614 + 4 * i, v);
                let v = self.h(PART_NAMES + 0x754 + 2 * i);
                self.set_h(PART_NAMES + 0x756 + 2 * i, v);
                i -= 1;
            }
            let pp = p as Ptr;
            for k in 0..20 {
                let c = self.m.b(carry + k);
                self.m.set_b(PART_NAMES + 20 * (pp - 1) + k, c);
            }
            self.set_i(PART_NAMES + 0x614 + 4 * pp, carry_rec);
            self.set_h(PART_NAMES + 0x756 + 2 * pp, carry_n);
            let now = self.i(PART_NAMES + 0x80c);
            if now == q + 1 {
                break;
            }
            self.set_i(PART_NAMES + 0x80c, now + 1);
            let fresh = now == q && {
                n = m;
                m == 1
            };
            if fresh {
                let free = self.i(SAVE_NEXT);
                self.set_i(PART_NAMES + 0x750, free);
                self.set_i(SAVE_NEXT, free.wrapping_add(1));
                self.write_record(unit, PART_NAMES + 0x800, PART_NAMES, rlen, zero);
                let v = self.i(PART_NAMES + 0x800);
                self.set_i(PART_NAMES + 0x754, v);
                let v = self.i(PART_NAMES + 0x750);
                self.set_i(PART_NAMES + 0x800, v);
                self.set_i(PART_NAMES + 0x750, 0);
            } else {
                self.write_record(unit, PART_NAMES + 0x800, PART_NAMES, rlen, zero);
                let v = self.i(PART_NAMES + 0x800);
                self.set_i(PART_NAMES + 0x754, v);
                let v = self.i(PART_NAMES + 0x750);
                self.set_i(PART_NAMES + 0x800, v);
                self.read_record(unit, PART_NAMES + 0x800, PART_NAMES, rlen, zero);
            }
            for k in 0..20 {
                let c = self.m.b(held + k);
                self.m.set_b(carry + k, c);
            }
            carry_rec = held_rec;
            carry_n = held_n;
            p = 1;
        }
        if self.i(PART_NAMES + 0x800) != start {
            self.write_record(unit, PART_NAMES + 0x800, PART_NAMES, rlen, zero);
            self.set_i(PART_NAMES + 0x804, 0);
            self.set_i(PART_NAMES + 0x80c, place);
            self.set_i(PART_NAMES + 0x800, start);
            self.read_record(unit, PART_NAMES + 0x800, PART_NAMES, rlen, zero);
        }
        self.release(mark);
        at
    }

    /// Binary search of `*key` among the `*n` sorted `i16` from `table`: its number when
    /// found, otherwise where it would go.
    fn sorted_side(&self, key: Ptr, table: Ptr, n: Ptr) -> i32 {
        let k = self.h(key);
        let mut hi = self.i(n);
        let mut lo = 1;
        while lo <= hi {
            let mid = (hi + lo) / 2;
            let v = self.h(table + 2 * (mid as Ptr - 1));
            if k == v {
                return mid;
            }
            if k < v {
                hi = mid - 1;
            } else {
                lo = mid + 1;
            }
        }
        lo
    }

    /// Binary search of `*key` among the `*n` sorted `f32` from `table`, equal within the
    /// engine's tolerance: its number when found, otherwise where it would go.
    fn sorted_turn(&self, key: Ptr, table: Ptr, n: Ptr) -> i32 {
        let k = self.f(key);
        let tol = self.f(CONSTS + 0x24);
        let mut hi = self.i(n);
        let mut lo = 1;
        while lo <= hi {
            let mid = (hi + lo) / 2;
            let v = self.f(table + 4 * (mid as Ptr - 1));
            if equal_within(k, v, tol) {
                return mid;
            }
            if v > k {
                hi = mid - 1;
            } else {
                lo = mid + 1;
            }
        }
        lo
    }

    /// Writes the open turn list record back when `write`, then reads record `r` in its
    /// place, keeping track of its place in the chain by `step`.
    fn turn_turn_list(&mut self, r: i32, step: i32, write: bool) {
        let mark = self.mark();
        let len = self.int(RECORD);
        let zero = self.int(0);
        let unit = PART_NAMES + 0x814;
        if write {
            self.set_i(PART_SAVES + 0x818, 0);
            self.write_record(unit, PART_SAVES + 0x814, PART_SAVES, len, zero);
        }
        self.set_i(PART_SAVES + 0x814, r);
        let v = self.i(PART_SAVES + 0x81c) + step;
        self.set_i(PART_SAVES + 0x81c, v);
        self.read_record(unit, PART_SAVES + 0x814, PART_SAVES, len, zero);
        self.release(mark);
    }

    /// Whether entry `e` of the open turn list sorts after the key (`len` characters at
    /// `key`, side `*side`, turn `*turn`): by name, then side, then turn, turns within
    /// the match tolerance counting as equal.
    fn turn_entry_after(&self, e: i32, key: Ptr, len: i32, side: Ptr, turn: Ptr) -> bool {
        let c = compare_text(self, PART_SAVES + (20 * (e - 1)) as Ptr, 20, key, len);
        if c != 0 {
            return 0 < c;
        }
        let es = self.h(PART_SAVES + 0x72e + 2 * e as Ptr);
        let ks = self.h(side);
        if es != ks {
            return es > ks;
        }
        let et = self.f(PART_SAVES + 0x394 + 4 * e as Ptr);
        let kt = self.f(turn);
        et > kt && !equal_within(et, kt, TURN_MATCH)
    }

    /// Whether entry `e` of the open turn list sorts before the key, as
    /// [`Self::turn_entry_after`] the other way round.
    fn turn_entry_before(&self, e: i32, key: Ptr, len: i32, side: Ptr, turn: Ptr) -> bool {
        let c = compare_text(self, PART_SAVES + (20 * (e - 1)) as Ptr, 20, key, len);
        if c != 0 {
            return c < 0;
        }
        let es = self.h(PART_SAVES + 0x72e + 2 * e as Ptr);
        let ks = self.h(side);
        if es != ks {
            return es < ks;
        }
        let et = self.f(PART_SAVES + 0x394 + 4 * e as Ptr);
        let kt = self.f(turn);
        kt > et && !equal_within(et, kt, TURN_MATCH)
    }

    /// Finds the key (`len` characters at `key`, side `*side`, turn `*turn`) in the turn
    /// list of saved part name `*slot`, opening that list first (a list not started yet
    /// gets the saved-stream file's next free record), and adds it in sorted place, with
    /// empty values, when it is not there. Returns its entry on the record then held; the
    /// record held before is held again afterwards.
    pub(crate) fn part_turn_slot(
        &mut self,
        key: Ptr,
        side: Ptr,
        turn: Ptr,
        slot: Ptr,
        len: i32,
    ) -> i32 {
        let mark = self.mark();
        let rlen = self.int(RECORD);
        let zero = self.int(0);
        let unit = PART_NAMES + 0x814;
        let sv = self.i(slot) as Ptr;
        let open = (0..20)
            .all(|k| self.m.b(PART_SAVES + 0x800 + k) == self.m.b(PART_NAMES + 20 * (sv - 1) + k));
        if !open {
            if 0 < self.i(PART_SAVES + 0x818) {
                self.write_record(unit, PART_SAVES + 0x814, PART_SAVES, rlen, zero);
                self.set_i(PART_SAVES + 0x818, 0);
            }
            let sv = self.i(slot) as Ptr;
            for k in 0..20 {
                let c = self.m.b(PART_NAMES + 20 * (sv - 1) + k);
                self.m.set_b(PART_SAVES + 0x800 + k, c);
            }
            let r = self.i(PART_NAMES + 0x614 + 4 * sv);
            if 0 < r {
                self.set_i(PART_SAVES + 0x814, r);
                self.read_record(unit, PART_SAVES + 0x814, PART_SAVES, rlen, zero);
            } else {
                let free = self.i(SAVE_NEXT);
                self.set_i(PART_NAMES + 0x614 + 4 * sv, free);
                self.set_i(PART_NAMES + 0x804, 1);
                self.set_i(PART_SAVES + 0x7e8, 0);
                self.set_i(PART_SAVES + 0x7ec, 0);
                self.set_i(PART_SAVES + 0x814, free);
                self.set_i(SAVE_NEXT, free.wrapping_add(1));
            }
            self.set_i(PART_SAVES + 0x81c, 1);
        }
        let entries = |e: &Self| i32::from(e.h(PART_NAMES + 0x756 + 2 * e.i(slot) as Ptr));
        let cnt = entries(self);
        let mut tail = cnt % TURNS_PER_RECORD;
        if tail <= 0 {
            tail = TURNS_PER_RECORD;
        }
        let mut n = if self.i(PART_SAVES + 0x7e8) == 0 {
            tail
        } else {
            TURNS_PER_RECORD
        };
        let mut moved = false;
        let p: i32 = 'look: {
            if cnt == 0 {
                break 'look 1;
            }
            loop {
                if self.turn_entry_after(1, key, len, side, turn) {
                    if self.i(PART_SAVES + 0x7ec) == 0 || moved {
                        break 'look 1;
                    }
                    let prev = self.i(PART_SAVES + 0x7ec);
                    let dirty = 0 < self.i(PART_SAVES + 0x818);
                    self.turn_turn_list(prev, -1, dirty);
                    n = TURNS_PER_RECORD;
                    moved = false;
                } else if self.turn_entry_before(n, key, len, side, turn) {
                    if n < TURNS_PER_RECORD {
                        break 'look n + 1;
                    }
                    if self.i(PART_SAVES + 0x7e8) <= 0 {
                        let free = self.i(SAVE_NEXT);
                        self.set_i(PART_SAVES + 0x7e8, free);
                        self.set_i(SAVE_NEXT, free.wrapping_add(1));
                        self.write_record(unit, PART_SAVES + 0x814, PART_SAVES, rlen, zero);
                        let v = self.i(PART_SAVES + 0x814);
                        self.set_i(PART_SAVES + 0x7ec, v);
                        let v = self.i(PART_SAVES + 0x7e8);
                        self.set_i(PART_SAVES + 0x814, v);
                        self.set_i(PART_SAVES + 0x7e8, 0);
                        let v = self.i(PART_SAVES + 0x81c) + 1;
                        self.set_i(PART_SAVES + 0x81c, v);
                        break 'look 1;
                    }
                    let next = self.i(PART_SAVES + 0x7e8);
                    let dirty = 0 < self.i(PART_SAVES + 0x818);
                    self.turn_turn_list(next, 1, dirty);
                    moved = true;
                    if self.i(PART_SAVES + 0x7e8) == 0 {
                        n = tail;
                    }
                } else {
                    let cn = self.int(n);
                    let mut lo = self.sorted_slot(key, PART_SAVES, cn, len, 20);
                    while 1 < lo {
                        let c =
                            compare_text(self, key, len, PART_SAVES + (20 * (lo - 2)) as Ptr, 20);
                        if c != 0 {
                            break;
                        }
                        lo -= 1;
                    }
                    let mut hi = lo - 1;
                    while hi < n {
                        let c = compare_text(self, key, len, PART_SAVES + (20 * hi) as Ptr, 20);
                        if c != 0 {
                            break;
                        }
                        hi += 1;
                    }
                    let cnt1 = self.int(hi - lo + 1);
                    let k = self.sorted_side(side, PART_SAVES + 0x72e + 2 * lo as Ptr, cnt1);
                    let mut t = lo - 1 + k;
                    let ks = self.h(side);
                    while lo < t && ks == self.h(PART_SAVES + 0x72c + 2 * t as Ptr) {
                        t -= 1;
                    }
                    let mut u = (t - 1).min(hi);
                    while u < hi && ks == self.h(PART_SAVES + 0x730 + 2 * u as Ptr) {
                        u += 1;
                    }
                    let cnt2 = self.int(u - t + 1);
                    let k2 = self.sorted_turn(turn, PART_SAVES + 0x394 + 4 * t as Ptr, cnt2);
                    let at = t - 1 + k2;
                    let a = at as Ptr;
                    if equal_within(self.f(PART_SAVES + 0x394 + 4 * a), self.f(turn), TURN_MATCH)
                        && ks == self.h(PART_SAVES + 0x72e + 2 * a)
                        && compare_text(self, key, len, PART_SAVES + 20 * (a - 1), 20) == 0
                    {
                        self.release(mark);
                        return at;
                    }
                    break 'look at;
                }
                if entries(self) == 0 {
                    break 'look 1;
                }
            }
        };
        let sv = self.i(slot) as Ptr;
        let new = self.h(PART_NAMES + 0x756 + 2 * sv).wrapping_add(1);
        self.set_h(PART_NAMES + 0x756 + 2 * sv, new);
        self.set_i(PART_NAMES + 0x804, 1);
        self.set_i(PART_SAVES + 0x818, 1);
        let new = i32::from(new);
        let q = (new - 1) / TURNS_PER_RECORD;
        let mut m = new % TURNS_PER_RECORD;
        if m <= 0 {
            m = TURNS_PER_RECORD;
        }
        let carry = self.alloc(20);
        let held = self.alloc(20);
        for k in 0..20 {
            let c = if (k as i32) < len {
                self.m.b(key + k)
            } else {
                b' '
            };
            self.m.set_b(carry + k, c);
        }
        let mut c_side = self.h(side);
        let mut c_turn = self.i(turn);
        let start = self.i(PART_SAVES + 0x814);
        let place = self.i(PART_SAVES + 0x81c);
        n = if place == q + 1 { m } else { TURNS_PER_RECORD };
        let (mut c_a, mut c_b, mut c_c, mut c_rec) = (0, 0, 0, 0);
        let mut c_pos: i16 = 0;
        let mut at = p;
        let words = [0x394, 0x44c, 0x504, 0x5bc, 0x674];
        loop {
            let e = n as Ptr;
            for k in 0..20 {
                let c = self.m.b(PART_SAVES + 20 * (e - 1) + k);
                self.m.set_b(held + k, c);
            }
            let h_side = self.h(PART_SAVES + 0x72e + 2 * e);
            let h_w: Vec<i32> = words
                .iter()
                .map(|&o| self.i(PART_SAVES + o + 4 * e))
                .collect();
            let h_pos = self.h(PART_SAVES + 0x78a + 2 * e);
            let mut i = e;
            while (at as Ptr) < i {
                for k in 0..20 {
                    let c = self.m.b(PART_SAVES + 20 * (i - 2) + k);
                    self.m.set_b(PART_SAVES + 20 * (i - 1) + k, c);
                }
                let v = self.h(PART_SAVES + 0x72c + 2 * i);
                self.set_h(PART_SAVES + 0x72e + 2 * i, v);
                for &o in &words {
                    let v = self.i(PART_SAVES + o - 4 + 4 * i);
                    self.set_i(PART_SAVES + o + 4 * i, v);
                }
                let v = self.h(PART_SAVES + 0x788 + 2 * i);
                self.set_h(PART_SAVES + 0x78a + 2 * i, v);
                i -= 1;
            }
            let a = at as Ptr;
            for k in 0..20 {
                let c = self.m.b(carry + k);
                self.m.set_b(PART_SAVES + 20 * (a - 1) + k, c);
            }
            self.set_h(PART_SAVES + 0x72e + 2 * a, c_side);
            for (&o, v) in words.iter().zip([c_turn, c_a, c_b, c_c, c_rec]) {
                self.set_i(PART_SAVES + o + 4 * a, v);
            }
            self.set_h(PART_SAVES + 0x78a + 2 * a, c_pos);
            let now = self.i(PART_SAVES + 0x81c);
            if now == q + 1 {
                break;
            }
            self.set_i(PART_SAVES + 0x81c, now + 1);
            let fresh = now == q && {
                n = m;
                m == 1
            };
            if fresh {
                let free = self.i(SAVE_NEXT);
                self.set_i(PART_SAVES + 0x7e8, free);
                self.set_i(SAVE_NEXT, free.wrapping_add(1));
                self.write_record(unit, PART_SAVES + 0x814, PART_SAVES, rlen, zero);
                let v = self.i(PART_SAVES + 0x814);
                self.set_i(PART_SAVES + 0x7ec, v);
                let v = self.i(PART_SAVES + 0x7e8);
                self.set_i(PART_SAVES + 0x814, v);
                self.set_i(PART_SAVES + 0x7e8, 0);
            } else {
                self.write_record(unit, PART_SAVES + 0x814, PART_SAVES, rlen, zero);
                let v = self.i(PART_SAVES + 0x814);
                self.set_i(PART_SAVES + 0x7ec, v);
                let v = self.i(PART_SAVES + 0x7e8);
                self.set_i(PART_SAVES + 0x814, v);
                self.read_record(unit, PART_SAVES + 0x814, PART_SAVES, rlen, zero);
            }
            for k in 0..20 {
                let c = self.m.b(held + k);
                self.m.set_b(carry + k, c);
            }
            c_side = h_side;
            c_turn = h_w[0];
            c_a = h_w[1];
            c_b = h_w[2];
            c_c = h_w[3];
            c_rec = h_w[4];
            c_pos = h_pos;
            at = 1;
        }
        if self.i(PART_SAVES + 0x814) != start {
            self.write_record(unit, PART_SAVES + 0x814, PART_SAVES, rlen, zero);
            self.set_i(PART_SAVES + 0x818, 0);
            self.set_i(PART_SAVES + 0x81c, place);
            self.set_i(PART_SAVES + 0x814, start);
            self.read_record(unit, PART_SAVES + 0x814, PART_SAVES, rlen, zero);
        }
        self.release(mark);
        p
    }

    /// Saves store `*b`'s groups as part `name` (`len1` characters) for each quarter turn
    /// allowed by `*mask` (bits 0 to 3; bits 4 to 7, when any is set, for the mirrored
    /// pass), starting from turn `*turn` and stepping 90 degrees: each turn gets an entry
    /// in the part's turn list under `sub` (`len2` characters) and side `*side`, keyed by
    /// the turn less `*base_turn` (720 degrees on when the mirror state differs), and a
    /// new entry records the turn, the offset of (`*x`, `*y`) from (`*x0`, `*y0`) and the
    /// group's place in the part save stream.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn save_part_turns(
        &mut self,
        name: Ptr,
        turn: Ptr,
        mirror: Ptr,
        x0: Ptr,
        y0: Ptr,
        sub: Ptr,
        base_turn: Ptr,
        base_mirror: Ptr,
        side: Ptr,
        x: Ptr,
        y: Ptr,
        mask: Ptr,
        b: Ptr,
        len1: i32,
        len2: i32,
    ) {
        let mark = self.mark();
        let slot = self.int(0);
        let v = self.part_name_slot(name, len1);
        self.set_i(slot, v);
        let group = self.int(0);
        let ang = self.real(self.f(turn));
        let d = self.alloc(4);
        let k = self.alloc(4);
        for pass in 1..=2 {
            let second = pass == 2;
            if self.i(mask) <= 15 && second {
                break;
            }
            for bit in 0..4 {
                if self.i(mask) >> bit & 1 != 0 {
                    let g = self.i(group) + 1;
                    self.set_i(group, g);
                    let v = self.f(ang) - self.f(base_turn);
                    self.set_f(d, v);
                    self.wrap_angle(ang);
                    self.wrap_angle(d);
                    if (self.i(mirror) != self.i(base_mirror)) != second {
                        let v = 720.0 + self.f(d);
                        self.set_f(d, v);
                    }
                    let v = self.part_turn_slot(sub, side, d, slot, len2);
                    self.set_i(k, v);
                    let kv = v as Ptr;
                    if self.i(PART_SAVES + 0x674 + 4 * kv) <= 0 {
                        let mut t = self.f(ang);
                        if self.i(mirror) != i32::from(second) {
                            t += 720.0;
                        }
                        self.set_f(PART_SAVES + 0x44c + 4 * kv, t);
                        let v = self.f(x) - self.f(x0);
                        self.set_f(PART_SAVES + 0x504 + 4 * kv, v);
                        let v = self.f(y) - self.f(y0);
                        self.set_f(PART_SAVES + 0x5bc + 4 * kv, v);
                        self.set_i(PART_SAVES + 0x818, 1);
                        let (w, page) = store_window(self.i(b));
                        self.save_part_group(b, group, k, w, w + 0x4000, w + 0x8000, page);
                    }
                }
                let v = 90.0 + self.f(ang);
                self.set_f(ang, v);
            }
        }
        self.release(mark);
    }

    /// Whether part `name` (`len1` characters) already has a saved group for every
    /// quarter turn allowed by `*mask`, looked up as [`Self::save_part_turns`] keys them
    /// (a missing key is added to the turn list on the way).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn has_part_turns(
        &mut self,
        name: Ptr,
        turn: Ptr,
        mirror: Ptr,
        sub: Ptr,
        base_turn: Ptr,
        base_mirror: Ptr,
        side: Ptr,
        mask: Ptr,
        len1: i32,
        len2: i32,
    ) -> bool {
        let mark = self.mark();
        let slot = self.int(0);
        let v = self.part_name_slot(name, len1);
        self.set_i(slot, v);
        let ang = self.real(self.f(turn));
        let d = self.alloc(4);
        let mut all = true;
        'passes: for pass in 1..=2 {
            let second = pass == 2;
            if self.i(mask) <= 15 && second {
                break;
            }
            for bit in 0..4 {
                if self.i(mask) >> bit & 1 != 0 {
                    let v = self.f(ang) - self.f(base_turn);
                    self.set_f(d, v);
                    self.wrap_angle(ang);
                    self.wrap_angle(d);
                    if (self.i(mirror) != self.i(base_mirror)) != second {
                        let v = 720.0 + self.f(d);
                        self.set_f(d, v);
                    }
                    let k = self.part_turn_slot(sub, side, d, slot, len2) as Ptr;
                    if self.i(PART_SAVES + 0x674 + 4 * k) <= 0 {
                        all = false;
                        break 'passes;
                    }
                }
                let v = 90.0 + self.f(ang);
                self.set_f(ang, v);
            }
        }
        self.release(mark);
        all
    }

    /// Product of the 3 by 3 matrices (row major) at `a` and `b`, into `c`.
    fn multiply_matrices(&mut self, a: Ptr, b: Ptr, c: Ptr) {
        for i in 0..3 {
            for j in 0..3 {
                let mut sum = 0.0f32;
                for k in 0..3 {
                    sum += self.f(a + 4 * (3 * i + k)) * self.f(b + 4 * (j + 3 * k));
                }
                self.set_f(c + 4 * (3 * i + j), sum);
            }
        }
    }

    /// Restores store `*b` from part `name`'s saved groups (`len1` characters), one group
    /// per quarter turn allowed by `*mask` as [`Self::save_part_turns`] keyed them: each
    /// group is undone from the turn and offset it was saved at and moved to the turn
    /// wanted now (`*turn` plus the quarter turns, 720 degrees on for a mirror) and the
    /// offset of (`*x`, `*y`) from (`*x0`, `*y0`). The store ends holding as many groups
    /// as were loaded, its shape count that of the last.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn restore_part_turns(
        &mut self,
        name: Ptr,
        turn: Ptr,
        mirror: Ptr,
        x0: Ptr,
        y0: Ptr,
        sub: Ptr,
        base_turn: Ptr,
        base_mirror: Ptr,
        side: Ptr,
        x: Ptr,
        y: Ptr,
        mask: Ptr,
        b: Ptr,
        len1: i32,
        len2: i32,
    ) {
        let mark = self.mark();
        let slot = self.int(0);
        let v = self.part_name_slot(name, len1);
        self.set_i(slot, v);
        let group = self.int(0);
        let ang = self.real(self.f(turn));
        let d = self.alloc(4);
        let k = self.alloc(4);
        let flip = self.alloc(4);
        let undo = self.alloc(36);
        let redo = self.alloc(36);
        let both = self.alloc(36);
        let pi = self.f(CONSTS + 0x18);
        for pass in 1..=2 {
            let second = pass == 2;
            if self.i(mask) <= 15 && second {
                break;
            }
            for bit in 0..4 {
                if self.i(mask) >> bit & 1 != 0 {
                    let g = self.i(group) + 1;
                    self.set_i(group, g);
                    let v = self.f(ang) - self.f(base_turn);
                    self.set_f(d, v);
                    self.wrap_angle(ang);
                    self.wrap_angle(d);
                    if (self.i(mirror) != self.i(base_mirror)) != second {
                        let v = 720.0 + self.f(d);
                        self.set_f(d, v);
                    }
                    let v = self.part_turn_slot(sub, side, d, slot, len2);
                    self.set_i(k, v);
                    let kv = v as Ptr;
                    let saved = self.f(PART_SAVES + 0x44c + 4 * kv);
                    let dx = self.f(PART_SAVES + 0x504 + 4 * kv);
                    let dy = self.f(PART_SAVES + 0x5bc + 4 * kv);
                    let r = saved * pi / 180.0;
                    let (c, s) = (cosf(r), sinf(r));
                    let held = 719.0 <= saved;
                    let (m0, m3, m6, m7) = if held {
                        (-c, -s, dx * c + dy * s, dx * s - dy * c)
                    } else {
                        (c, s, -(dx * c) - dy * s, dx * s - dy * c)
                    };
                    for (o, v) in [(0, m0), (1, -s), (2, 0.0), (3, m3), (4, c), (5, 0.0)] {
                        self.set_f(undo + 4 * o, v);
                    }
                    self.set_f(undo + 24, m6);
                    self.set_f(undo + 28, m7);
                    self.set_f(undo + 32, 1.0);
                    let mut flipped = i32::from(held);
                    let mut t = self.f(ang);
                    if self.i(mirror) != i32::from(second) {
                        t += 720.0;
                    }
                    let r = t * pi / 180.0;
                    let (c, s) = (cosf(r), sinf(r));
                    let (n0, n1) = if r < 719.0 * pi / 180.0 {
                        (c, s)
                    } else {
                        flipped ^= 1;
                        (-c, -s)
                    };
                    self.set_i(flip, flipped);
                    let nx = self.f(x) - self.f(x0);
                    let ny = self.f(y) - self.f(y0);
                    for (o, v) in [
                        (0, n0),
                        (1, n1),
                        (2, 0.0),
                        (3, -s),
                        (4, c),
                        (5, 0.0),
                        (6, nx),
                        (7, ny),
                        (8, 1.0),
                    ] {
                        self.set_f(redo + 4 * o, v);
                    }
                    self.multiply_matrices(undo, redo, both);
                    let (w, page) = store_window(self.i(b));
                    self.load_part_group(b, group, k, w, w + 0x4000, w + 0x8000, page, both, flip);
                }
                let v = 90.0 + self.f(ang);
                self.set_f(ang, v);
            }
        }
        let bv = self.i(b) as Ptr;
        let g = self.i(group);
        self.set_i(REGION_HEAD + 0x1c + 4 * bv, g);
        let v = self.i(REGION_HEAD + 4 * (0x23 + 8 * bv + g as Ptr));
        self.set_i(REGION_HEAD - 4 + 4 * bv, v);
        self.release(mark);
    }
}

/// Compares the `la` characters at `a` with the `lb` at `b` as blank-padded text: the
/// sign of the first difference, bytes unsigned.
fn compare_text(e: &Engine, a: Ptr, la: i32, b: Ptr, lb: i32) -> i32 {
    let n = la.min(lb).max(0) as Ptr;
    for k in 0..n {
        let (x, y) = (e.m.b(a + k), e.m.b(b + k));
        if x != y {
            return if x < y { -1 } else { 1 };
        }
    }
    let (s, len, sign) = if la > lb { (a, la, 1) } else { (b, lb, -1) };
    for k in n..len.max(0) as Ptr {
        let c = e.m.b(s + k);
        if c != b' ' {
            return if c > b' ' { sign } else { -sign };
        }
    }
    0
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
