//! Direct-access record files, record paging and the string pool.

use super::layout::{
    CONSTS, KIT_PART_CURSOR, KITS, NEST_OPTIONS, PAIR_TOGGLE, PAIR_TOGGLE_PLATE, PICK, PICKS,
    PLATE_PAGE, PLATE_USE, PLATES, QTY_PAGE, QTY_PAGE_BASE, SAVE_NEXT, SHEET, STRING_COUNT,
    STRING_ENDS, STRING_ORDER, STRING_POOL, UNIT_COUNTS, UNIT_ITEMS,
};
use super::{Engine, Ptr};

/// Bytes of one record of the engine's direct-access files.
const RECL: usize = 2048;

impl Engine {
    /// Notes the first error that ends the run.
    pub(crate) fn fail(&mut self, what: String) {
        if self.fault.is_none() {
            self.fault = Some(what);
        }
    }

    /// Reads `*n` bytes of record `*rec` of the file on unit `*unit` into `buf`, then steps
    /// `*rec` by `*step` when that is positive. A record number below 1, a record past the
    /// end of the file or more bytes than a record holds end the run.
    pub(crate) fn read_record(&mut self, unit: Ptr, rec: Ptr, buf: Ptr, n: Ptr, step: Ptr) {
        let u = self.i(unit);
        let r = self.i(rec);
        let n = self.i(n);
        let len = usize::try_from(n).unwrap_or(0);
        let have = self.files.get(&u).map_or(0, Vec::len);
        if r < 1 || n > RECL as i32 || (r as usize) * RECL > have {
            self.fail(format!("record {r} of unit {u} cannot be read ({n} bytes)"));
        }
        let at = (r.max(1) as usize - 1) * RECL;
        let data = self.files.entry(u).or_default();
        let mut bytes = vec![0u8; len];
        for (k, b) in bytes.iter_mut().enumerate() {
            *b = data.get(at + k).copied().unwrap_or(0);
        }
        for (k, b) in bytes.into_iter().enumerate() {
            self.m.set_b(buf + k as Ptr, b);
        }
        let s = self.i(step);
        if 0 < s {
            self.set_i(rec, r + s);
        }
    }

    /// Writes `*n` bytes from `buf` as record `*rec` of the file on unit `*unit`, the rest
    /// of the record zero, then steps `*rec` by `*step` when that is positive. A record
    /// number below 1 or more bytes than a record holds end the run.
    pub(crate) fn write_record(&mut self, unit: Ptr, rec: Ptr, buf: Ptr, n: Ptr, step: Ptr) {
        let u = self.i(unit);
        let r = self.i(rec);
        let n = self.i(n);
        if r < 1 || n > RECL as i32 {
            self.fail(format!(
                "record {r} of unit {u} cannot be written ({n} bytes)"
            ));
        }
        let len = usize::try_from(n).unwrap_or(0).min(RECL);
        let at = (r.max(1) as usize - 1) * RECL;
        let bytes: Vec<u8> = (0..len).map(|k| self.m.b(buf + k as Ptr)).collect();
        let data = self.files.entry(u).or_default();
        if data.len() < at + RECL {
            data.resize(at + RECL, 0);
        }
        data[at..at + len].copy_from_slice(&bytes);
        for b in &mut data[at + len..at + RECL] {
            *b = 0;
        }
        let s = self.i(step);
        if 0 < s {
            self.set_i(rec, r + s);
        }
    }

    /// Brings the page holding item `*pos` into `buf` and returns the page's index: pages
    /// of `*per` items, `*stride` records apart from record `*base` of the file on `*unit`;
    /// `*cur` is the record held in `buf` and `*dirty` whether it must be written back
    /// first. The record goes to `rec` and the item's slot on its page to `slot`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn page_to(
        &mut self,
        pos: Ptr,
        rec: Ptr,
        slot: Ptr,
        cur: Ptr,
        base: Ptr,
        dirty: Ptr,
        unit: Ptr,
        per: Ptr,
        n: Ptr,
        buf: Ptr,
        stride: Ptr,
    ) -> i32 {
        let r = ((self.i(pos) - 1) / self.i(per))
            .wrapping_mul(self.i(stride))
            .wrapping_add(self.i(base));
        self.set_i(rec, r);
        if r != self.i(cur) {
            let mark = self.mark();
            let zero = self.int(0);
            if 0 < self.i(dirty) {
                self.write_record(unit, cur, buf, n, zero);
                self.set_i(dirty, 0);
            }
            self.read_record(unit, rec, buf, n, zero);
            let v = self.i(rec);
            self.set_i(cur, v);
            self.release(mark);
        }
        let per = self.i(per);
        let p = self.i(pos);
        let mut s = p % per;
        if s <= 0 {
            s = per;
        }
        self.set_i(slot, s);
        p / per
    }

    /// Length of the `len` characters at `s` without trailing blanks, tabs and nulls.
    pub(crate) fn trimmed_len(&self, s: Ptr, len: i32) -> i32 {
        let mut k = len;
        while 0 < k {
            let c = self.m.b(s + k as Ptr - 1);
            if c != b' ' && c != b'\t' && c != 0 {
                return k;
            }
            k -= 1;
        }
        0
    }

    /// Whether the `len` characters at `s` hold a name that is not one of the reserved
    /// start and stop markers.
    pub(crate) fn is_named(&self, s: Ptr, len: i32) -> bool {
        if self.trimmed_len(s, len) <= 0 {
            return false;
        }
        let head: Vec<u8> = (0..3).map(|k| self.m.b(s + k)).collect();
        ![&b"STR"[..], b"str", b"stp", b"STP"].contains(&head.as_slice())
    }

    /// Copies string `*idx` of the string pool into the `len` characters at `out`, blank
    /// filled; a longer string keeps its last `len` characters.
    pub(crate) fn pool_string(&mut self, idx: Ptr, out: Ptr, len: i32) {
        for k in 0..len.max(0) as Ptr {
            self.m.set_b(out + k, b' ');
        }
        let i = self.i(idx);
        if (i.wrapping_sub(1) as u32) > 0x13ffe {
            return;
        }
        let end = self.i(STRING_ENDS + 4 * i as Ptr);
        let n = (end - self.i(STRING_ENDS + 4 * (i as Ptr - 1))).min(len);
        let mut k = n;
        while 0 < k {
            let c = self.m.b(STRING_POOL + (end - n) as Ptr + k as Ptr);
            self.m.set_b(out + k as Ptr - 1, c);
            k -= 1;
        }
    }

    /// Whether plate `*plate` has a name (rather than a reserved marker).
    pub(crate) fn plate_named(&mut self, plate: Ptr) -> bool {
        let mark = self.mark();
        let rec = self.alloc(4);
        let slot = self.alloc(4);
        let per = self.int(24);
        let n = self.int(RECL as i32);
        let stride = self.int(1);
        self.page_to(
            plate,
            rec,
            slot,
            PLATE_PAGE + 4,
            PLATE_PAGE,
            PLATE_PAGE + 8,
            UNIT_ITEMS,
            per,
            n,
            PLATES,
            stride,
        );
        let name = self.alloc(256);
        let s = self.i(slot) as Ptr;
        self.pool_string(PLATES + 0x29c + 4 * s, name, 256);
        let v = self.is_named(name, 256);
        self.release(mark);
        v
    }
}

/// The routine run on each page by [`Engine::for_pages`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PageStep {
    /// [`Engine::kit_sets_on_page`].
    KitSets,
    /// [`Engine::most_pieces_on_page`].
    MostPieces,
    /// [`Engine::clear_plate_page`].
    ClearPlates,
    /// [`Engine::pick_totals_on_page`].
    PickTotals,
    /// [`Engine::clearance_on_page`].
    Clearance,
    /// [`Engine::union_picks_on_page`].
    UnionPicks,
}

impl Engine {
    /// Walks the pages holding items 1 to `*count`: pages of `*per` items, `*step` records
    /// apart from record `*first` of the file on `*unit`, through `buf` (`*n` bytes, record
    /// `*cur` held, `*dirty` whether it changed). Runs `what` on each page with the item
    /// range on it, the page's record, the first record and the last record.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn for_pages(
        &mut self,
        first: Ptr,
        count: Ptr,
        per: Ptr,
        cur: Ptr,
        step: Ptr,
        unit: Ptr,
        buf: Ptr,
        dirty: Ptr,
        n: Ptr,
        what: PageStep,
    ) {
        let mark = self.mark();
        let one = self.int(1);
        let zero = self.int(0);
        let rec = self.alloc(4);
        let last = self.alloc(4);
        let items = self.alloc(4);
        let f = self.i(first);
        let st = self.i(step);
        let span = ((self.i(count) - 1) / self.i(per)).wrapping_mul(st);
        let end = f.wrapping_add(span);
        self.set_i(last, end);
        self.set_i(rec, f);
        let mut trips = if st < 0 {
            if f < end {
                self.release(mark);
                return;
            }
            (span.wrapping_neg() as u32) / (st.wrapping_neg() as u32)
        } else {
            if f > end {
                self.release(mark);
                return;
            }
            (span as u32) / (st as u32)
        };
        loop {
            if self.i(rec) != self.i(cur) {
                if 0 < self.i(dirty) {
                    self.write_record(unit, cur, buf, n, zero);
                    self.set_i(dirty, 0);
                }
                self.read_record(unit, rec, buf, n, zero);
                let v = self.i(rec);
                self.set_i(cur, v);
            }
            let k = if self.i(rec) == self.i(last) {
                let c = self.i(count);
                let p = self.i(per);
                let r = c % p;
                if 0 < c && r == 0 { p } else { r }
            } else {
                self.i(per)
            };
            self.set_i(items, k);
            match what {
                PageStep::KitSets => self.kit_sets_on_page(one, items, rec, first),
                PageStep::MostPieces => self.most_pieces_on_page(one, items, rec, first),
                PageStep::ClearPlates => self.clear_plate_page(one, items),
                PageStep::PickTotals => self.pick_totals_on_page(one, items, rec, first),
                PageStep::Clearance => self.clearance_on_page(one, items, rec, first),
                PageStep::UnionPicks => self.union_picks_on_page(one, items, rec, first, last),
            }
            let v = self.i(rec).wrapping_add(st);
            self.set_i(rec, v);
            if trips == 0 {
                break;
            }
            trips -= 1;
        }
        self.release(mark);
    }

    /// For kits `*lo..=*hi` of the open kit page: how many whole sets of the kit's parts
    /// are still wanted, from each part's quantity still wanted (or, for a part shared with
    /// another kit, the smaller of the two), divided by the parts a set takes; -1 when not
    /// even one set is. The running part count restarts on the first page.
    pub(crate) fn kit_sets_on_page(&mut self, lo: Ptr, hi: Ptr, rec: Ptr, first: Ptr) {
        if self.i(rec) == self.i(first) {
            self.set_i(KIT_PART_CURSOR, 0);
        }
        let mark = self.mark();
        let pos = self.alloc(4);
        let prec = self.alloc(4);
        let slot = self.alloc(4);
        let base = QTY_PAGE_BASE + 4 * self.i(SHEET) as Ptr;
        let per_page = self.int(1024);
        let bytes = self.int(RECL as i32);
        let stride = self.int(1);
        let page = |e: &mut Self, at: Ptr| {
            e.page_to(
                at,
                prec,
                slot,
                QTY_PAGE + 0x828,
                base,
                QTY_PAGE + 0x830,
                UNIT_COUNTS,
                per_page,
                bytes,
                QTY_PAGE,
                stride,
            );
        };
        let (l, h) = (self.i(lo), self.i(hi));
        let mut i = l;
        while i <= h {
            let i_p = i as Ptr;
            let p = self.i(KIT_PART_CURSOR);
            self.set_i(KIT_PART_CURSOR, p + 1);
            let shared = (self.m.b(KITS + 0x7bd + i_p) as i8) < 0;
            self.set_i(pos, if shared { p } else { p + 1 });
            page(self, pos);
            let mut want = i32::from(self.h(QTY_PAGE - 2 + 2 * self.i(slot) as Ptr));
            let mut grouped = false;
            if want < 0 {
                let other = self.h(KITS + 0x7a2 + 2 * i_p);
                if 0 < other {
                    self.set_i(pos, i32::from(other));
                    page(self, pos);
                    let neg = -want;
                    let q = i32::from(self.h(QTY_PAGE - 2 + 2 * self.i(slot) as Ptr));
                    want = neg;
                    if q < neg {
                        page(self, KIT_PART_CURSOR);
                        want = q;
                    }
                    grouped = true;
                }
            }
            let per = self.i(CONSTS + 44);
            let sets = if grouped || 1 < per || 1 < self.i(NEST_OPTIONS + 0x4c) {
                if per > want {
                    -1
                } else if let Some(v) = want.checked_div(per) {
                    v
                } else {
                    self.fail(format!("kit set size {per}"));
                    0
                }
            } else {
                0
            };
            self.set_h(KITS + 0x796 + 2 * i_p, sets as i16);
            self.set_i(KITS + 0x808, 1);
            i += 1;
        }
        self.release(mark);
    }

    /// Raises the most pieces wanted of one part (reset on the first page) to the largest
    /// quantity among parts `*lo..=*hi` of the open quantity page.
    pub(crate) fn most_pieces_on_page(&mut self, lo: Ptr, hi: Ptr, rec: Ptr, first: Ptr) {
        if self.i(rec) == self.i(first) {
            self.set_i(QTY_PAGE + 0x834, 0);
        }
        let (l, h) = (self.i(lo), self.i(hi));
        if l > h {
            return;
        }
        let mut best = self.i(QTY_PAGE + 0x834);
        let mut changed = false;
        for k in l..=h {
            let q = i32::from(self.h(QTY_PAGE - 2 + 2 * k as Ptr));
            if q > best {
                best = q;
                changed = true;
            }
        }
        if changed {
            self.set_i(QTY_PAGE + 0x834, best);
        }
    }

    /// Clears entries `*lo..=*hi` of the open plate-use page and marks it changed.
    pub(crate) fn clear_plate_page(&mut self, lo: Ptr, hi: Ptr) {
        let (l, h) = (self.i(lo), self.i(hi));
        for k in l..=h {
            self.set_h(PLATE_USE - 2 + 2 * k as Ptr, 0);
        }
        self.set_i(PLATE_USE + 0x800, 1);
    }
}

impl Engine {
    /// Brings the kit page holding kit `*pos` in and returns the kit's slot on it.
    pub(crate) fn kit_page(&mut self, pos: Ptr) -> Ptr {
        let mark = self.mark();
        let rec = self.alloc(4);
        let slot = self.alloc(4);
        let per = self.int(6);
        let n = self.int(RECL as i32);
        let stride = self.int(1);
        self.page_to(
            pos,
            rec,
            slot,
            KITS + 0x804,
            KITS + 0x800,
            KITS + 0x808,
            UNIT_ITEMS,
            per,
            n,
            KITS,
            stride,
        );
        let s = self.i(slot) as Ptr;
        self.release(mark);
        s
    }

    /// For picks `*lo..=*hi` of the open pick page, adds up the pieces picked of the part
    /// being placed (+0x78 of the placement search) and of parts on its plate (+0x80),
    /// counting a mirrored pair's pieces once for each side and a split pair's pieces
    /// every other time. The totals and the pair toggles restart on the first page.
    pub(crate) fn pick_totals_on_page(&mut self, lo: Ptr, hi: Ptr, rec: Ptr, first: Ptr) {
        if self.i(rec) == self.i(first) {
            self.set_i(PICK + 0x80, 0);
            self.set_i(PICK + 0x78, 0);
            self.set_i(PAIR_TOGGLE, 0);
            self.set_i(PAIR_TOGGLE_PLATE, 0);
        }
        let mark = self.mark();
        let pos = self.alloc(4);
        let add = |e: &mut Self, at: Ptr, v: i32| {
            let t = e.i(at).wrapping_add(v);
            e.set_i(at, t);
        };
        let (l, h) = (self.i(lo), self.i(hi));
        let mut i = l;
        while i <= h {
            let i_p = i as Ptr;
            let q = i32::from(self.h(PICKS + 0x58 + 2 * i_p));
            let part = i32::from(self.h(PICKS - 2 + 2 * i_p));
            self.set_i(pos, part);
            let a = self.kit_page(pos) - 1;
            let side = i32::from((self.m.b(KITS + 0x7be + a) as i32).wrapping_neg() as i8);
            let target = self.i(PICK + 0x40);
            if part == target {
                add(self, PICK + 0x78, q);
            }
            if self.i(KITS + 0x690 + 4 * a) == self.i(PICK + 0x90) {
                add(self, PICK + 0x80, q);
            }
            if 0 < side {
                self.set_i(pos, part - 1);
                if target == part - 1 {
                    add(self, PICK + 0x78, q.wrapping_mul(side));
                }
                let s = self.kit_page(pos);
                if self.i(KITS + 0x68c + 4 * s) == self.i(PICK + 0x90) {
                    add(self, PICK + 0x80, q.wrapping_mul(side));
                }
            } else if self.h(KITS + 0x6d8 + 2 * a) < 0 {
                let other = i32::from(self.h(KITS + 0x7a4 + 2 * a));
                if 0 < other {
                    if other == target {
                        let t = self.i(PAIR_TOGGLE);
                        if t != 0 {
                            add(self, PICK + 0x78, q);
                        }
                        self.set_i(PAIR_TOGGLE, t ^ 1);
                    }
                    self.set_i(pos, other);
                    let s = self.kit_page(pos);
                    if self.i(KITS + 0x68c + 4 * s) == self.i(PICK + 0x90) {
                        let t = self.i(PAIR_TOGGLE_PLATE);
                        if t != 0 {
                            add(self, PICK + 0x80, q);
                        }
                        self.set_i(PAIR_TOGGLE_PLATE, t ^ 1);
                    }
                }
            }
            i += 1;
        }
        self.release(mark);
    }

    /// Brings the quantity page holding part `*pos` in and returns the part's slot on it.
    pub(crate) fn qty_page(&mut self, pos: Ptr) -> Ptr {
        let mark = self.mark();
        let rec = self.alloc(4);
        let slot = self.alloc(4);
        let base = QTY_PAGE_BASE + 4 * self.i(SHEET) as Ptr;
        let per = self.int(1024);
        let n = self.int(RECL as i32);
        let stride = self.int(1);
        self.page_to(
            pos,
            rec,
            slot,
            QTY_PAGE + 0x828,
            base,
            QTY_PAGE + 0x830,
            UNIT_COUNTS,
            per,
            n,
            QTY_PAGE,
            stride,
        );
        let s = self.i(slot) as Ptr;
        self.release(mark);
        s
    }

    /// The pieces still wanted of part `*n`, or -1 when there is no such part. A part
    /// whose count is negative is shared with another kit: its count, turned positive,
    /// is capped by the partner's. For `-*n` the count of the part before kit `*n`'s
    /// parts is shared out over the kit's share.
    pub(crate) fn part_quantity(&mut self, n: Ptr) -> i32 {
        let v = self.i(n);
        let a = if v < 0 && v != i32::MIN { -v } else { v };
        if a <= 0 || a > self.i(QTY_PAGE + 0x82c) {
            return -1;
        }
        let mark = self.mark();
        let pos = self.int(a);
        let out = if 0 <= v {
            let s = self.qty_page(pos);
            let q = self.h(QTY_PAGE - 2 + 2 * s);
            if 0 <= q {
                i32::from(q)
            } else {
                let ks = self.kit_page(pos);
                let w = self.h(KITS + 0x7a2 + 2 * ks);
                if w < 0 {
                    i32::from(q)
                } else {
                    let own = q.wrapping_neg();
                    self.set_i(pos, i32::from(w));
                    let s2 = self.qty_page(pos);
                    let d = self.h(QTY_PAGE - 2 + 2 * s2);
                    i32::from(if own <= d { own } else { d })
                }
            }
        } else {
            let ks = self.kit_page(pos);
            let share = i32::from((self.m.b(KITS + 0x7bd + ks) as i8).wrapping_neg());
            self.set_i(pos, a - 1);
            let s = self.qty_page(pos);
            let d = self.h(QTY_PAGE - 2 + 2 * s);
            let d = if d < 0 && d != i16::MIN { -d } else { d };
            i32::from(d) / share
        };
        self.release(mark);
        out
    }

    /// Copies the next `*n` bytes of a record stream to `dst`: the stream is read from
    /// `buf`, `*len` bytes a record, from byte `*pos`; when a record is used up the next
    /// is read, `*step` records on with `*mode` 1, otherwise from the record number its
    /// last four bytes hold (only the bytes before them belong to the stream).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn unpack(
        &mut self,
        buf: Ptr,
        len: Ptr,
        pos: Ptr,
        rec: Ptr,
        unit: Ptr,
        dst: Ptr,
        n: Ptr,
        step: Ptr,
        mode: Ptr,
    ) {
        let total = self.i(n);
        if total <= 0 {
            return;
        }
        let mut l = self.i(len);
        if self.i(mode) != 1 {
            l -= 4;
        }
        let q = (total + self.i(pos) - 1) / l;
        let chunks = q + 1;
        if chunks <= 0 {
            return;
        }
        let mark = self.mark();
        let zero = self.int(0);
        let mut at = 1;
        let mut c = 1;
        loop {
            let mut copy = true;
            if self.i(pos) == l {
                self.set_i(pos, 0);
                if self.i(mode) == 1 {
                    let r = self.i(rec).wrapping_add(self.i(step));
                    self.set_i(rec, r);
                } else {
                    let r = self.i(buf + l as Ptr);
                    self.set_i(rec, r);
                }
                self.read_record(unit, rec, buf, len, zero);
                copy = c != 1;
            }
            if copy {
                let end = if c == chunks {
                    self.i(n) + self.i(pos) - at + 1
                } else {
                    l
                };
                let p = self.i(pos);
                let mut j = p + 1;
                while j <= end {
                    let v = self.m.b(buf + j as Ptr - 1);
                    self.m.set_b(dst + (at - p) as Ptr + j as Ptr - 2, v);
                    j += 1;
                }
                if p < end {
                    at = at - p + end;
                }
                self.set_i(pos, end);
            }
            if q < c {
                break;
            }
            c += 1;
        }
        self.release(mark);
    }

    /// Appends `*n` bytes from `src` to a record stream: they go into `buf`, `*len` bytes a
    /// record, from byte `*pos`; when a record is full it is written as record `*rec`, then
    /// with `*mode` 1 the record number steps by `*step`, otherwise its last four bytes
    /// first take the next free record of the saved-stream file, which becomes `*rec`
    /// while the free record moves `*step` on.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn pack(
        &mut self,
        buf: Ptr,
        len: Ptr,
        pos: Ptr,
        rec: Ptr,
        unit: Ptr,
        src: Ptr,
        n: Ptr,
        step: Ptr,
        mode: Ptr,
    ) {
        let total = self.i(n);
        if total <= 0 {
            return;
        }
        let mut l = self.i(len);
        if self.i(mode) != 1 {
            l -= 4;
        }
        let q = (total + self.i(pos) - 1) / l;
        let chunks = q + 1;
        if chunks <= 0 {
            return;
        }
        let mark = self.mark();
        let zero = self.int(0);
        let mut at = 1;
        let mut c = 1;
        loop {
            let mut copy = true;
            if self.i(pos) == l {
                self.set_i(pos, 0);
                if self.i(mode) == 1 {
                    self.write_record(unit, rec, buf, len, step);
                } else {
                    let next = self.i(SAVE_NEXT);
                    self.set_i(buf + l as Ptr, next);
                    self.write_record(unit, rec, buf, len, zero);
                    let next = self.i(SAVE_NEXT);
                    self.set_i(rec, next);
                    let s = self.i(step);
                    self.set_i(SAVE_NEXT, next.wrapping_add(s));
                }
                copy = c != 1;
            }
            if copy {
                let end = if c == chunks {
                    self.i(n) + self.i(pos) - at + 1
                } else {
                    l
                };
                let p = self.i(pos);
                let mut j = p + 1;
                while j <= end {
                    let v = self.m.b(src + (at - p) as Ptr + j as Ptr - 2);
                    self.m.set_b(buf + j as Ptr - 1, v);
                    j += 1;
                }
                if p < end {
                    at = at - p + end;
                }
                self.set_i(pos, end);
            }
            if q < c {
                break;
            }
            c += 1;
        }
        self.release(mark);
    }

    /// Compares the `len` characters at `a`, without trailing blanks, with the `*n` at `b`:
    /// 0 when equal, `k` or `-k` when the `k`-th character is greater or less, `*n + 1`
    /// when `a` is longer and the complement of `*n` when it is shorter.
    pub(crate) fn compare_name(&self, a: Ptr, b: Ptr, n: Ptr, len: i32) -> i32 {
        let la = self.trimmed_len(a, len);
        let nb = self.i(n);
        let m = la.min(nb);
        let mut k = 1;
        while k <= m {
            let d = i32::from(self.m.b(a + k as Ptr - 1)) - i32::from(self.m.b(b + k as Ptr - 1));
            if 0 < d {
                return k;
            }
            if d < 0 {
                return -k;
            }
            k += 1;
        }
        if nb < la {
            nb.wrapping_add(1)
        } else if la < nb {
            !nb
        } else {
            0
        }
    }

    /// Looks the `len` characters at `s` up among the pool's sorted strings: the sorted
    /// position when found, otherwise minus the position it would take.
    fn find_string(&mut self, s: Ptr, len: i32) -> i32 {
        let mark = self.mark();
        let n = self.alloc(4);
        let mut hi = self.i(STRING_COUNT);
        let mut lo = 1;
        let mut found = None;
        while lo <= hi {
            let mid = (hi + lo) / 2;
            let idx = self.i(STRING_ORDER + 4 * (mid as Ptr - 1)) as Ptr;
            let start = self.i(STRING_ENDS + 4 * (idx - 1));
            let v = self.i(STRING_ENDS + 4 * idx) - start;
            self.set_i(n, v);
            let c = self.compare_name(s, STRING_POOL + 1 + start as Ptr, n, len);
            if c == 0 {
                found = Some(mid);
                break;
            }
            if c < 0 {
                hi = mid - 1;
            } else {
                lo = mid + 1;
            }
        }
        self.release(mark);
        found.unwrap_or(-lo)
    }

    /// The pool's number for the `len` characters at `s` (without trailing blanks), adding
    /// them to the pool, in sorted place, when they are not there yet.
    pub(crate) fn add_string(&mut self, s: Ptr, len: i32) -> i32 {
        let r = self.find_string(s, len);
        let at = if r < 0 {
            let p = -r;
            let l = self.trimmed_len(s, len);
            if 0 < l {
                let used = self.i(STRING_COUNT + 4);
                for j in used + 1..=used + l {
                    let c = self.m.b(s + (j - used - 1) as Ptr);
                    self.m.set_b(STRING_POOL + j as Ptr, c);
                }
                self.set_i(STRING_COUNT + 4, used + l);
            }
            let count = self.i(STRING_COUNT);
            let new = count + 1;
            self.set_i(STRING_COUNT, new);
            let used = self.i(STRING_COUNT + 4);
            self.set_i(STRING_ENDS + 4 * new as Ptr, used);
            if p < new {
                let mut i = count;
                loop {
                    let v = self.i(STRING_ORDER + 4 * (i as Ptr - 1));
                    self.set_i(STRING_ORDER + 4 * i as Ptr, v);
                    i -= 1;
                    if i == p - 1 {
                        break;
                    }
                }
            }
            self.set_i(STRING_ORDER + 4 * (p as Ptr - 1), new);
            p
        } else {
            r
        };
        self.i(STRING_ORDER + 4 * (at as Ptr - 1))
    }

    /// Replaces string number `*idx` with a copy whose first character has its top bit
    /// set (characters above 127 become 255), the mark of a mirrored part's name.
    pub(crate) fn mark_name(&mut self, idx: Ptr) {
        let mark = self.mark();
        let buf = self.alloc(256);
        self.pool_string(idx, buf, 256);
        let c = self.m.b(buf).min(0x7f);
        self.m.set_b(buf, c + 0x80);
        let v = self.add_string(buf, 256);
        self.set_i(idx, v);
        self.release(mark);
    }
}
