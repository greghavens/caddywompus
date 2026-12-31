//! The cache of plate outlines already turned into region stores: each entry keeps the
//! outline's name, turn and mirror flag and where its store was saved in the region file,
//! so the same outline at the same turn is loaded back instead of built again. Entries
//! sit on chained records of the region file, 63 to a record.

use super::inter::equal_within;
use super::layout::{KITS, NAME_MARK, OUTLINE_SAVES, UNIT_REGIONS};
use super::region::store_window;
use super::{Engine, Ptr};

/// Entries on one record of the cache.
const PER_RECORD: i32 = 63;
/// The record length of the cache.
const RECORD: i32 = 2048;
/// The characters of a cached name.
const NAME: i32 = 20;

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
}
