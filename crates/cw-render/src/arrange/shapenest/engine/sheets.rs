//! The sheets nested on: choosing the next one, keeping the best nest tried on it, trimming
//! the offcut a nest leaves and recording the nest with the sheets it is stacked on.

use super::inter::equal_within;
use super::io::PageStep;
use super::layout::{
    CONSTS, CORNER_SIDES, FIT_EDGE_MODE, GANG, GRID_MODE, NEST_LIST, NEST_OPTIONS, NEST_RECORDS,
    OFFCUT_IN_PLACE, OFFCUT_NUMBERS, ORDERS, OUTLINE_SAVES, PICKS, PLATE_PAGE, PLATE_USE, PLATES,
    PROGRESS, QTY_PAGE, SHEET, UNIT_COUNTS, UNIT_ITEMS, UNIT_OUTLINES, WARNING,
};
use super::text::parse_int;
use super::{Engine, Ptr};

/// Bytes of a record.
const RECORD: i32 = 2048;
/// The gap kept between parts (`f32`) and, after it, the gap kept from the sheet edges.
const GAPS: Ptr = NEST_OPTIONS + 8;
/// The border taken for granted in a sheet's own edge margins (`f32`).
const BORDER: Ptr = NEST_OPTIONS + 136;
/// The step sheet sizes are rounded to (`f32`).
const SIZE_STEP: Ptr = 0x1acc28;
/// The share of a sheet's area judged without its offcut, in percent (`f32`).
const OFFCUT_SHARE: Ptr = 0x1acbd0;
/// Set when sheets are only cut in whole stacks (`i32`).
const WHOLE_STACKS: Ptr = 0x1acbfc;
/// Set when an offcut also loses the margins of the sheet's far edges (`i32`).
const BOTH_MARGINS: Ptr = 0x22df3c;
/// The most nests wanted in a list, 0 for no limit (`i32`).
const NEST_LIMIT: Ptr = NEST_OPTIONS + 756;
/// Sheets cut together in a stack (`i32`).
const STACK: Ptr = NEST_OPTIONS + 80;

impl Engine {
    /// Brings the plate page holding plate `*pos` in and returns the plate's slot on it.
    pub(crate) fn plate_page(&mut self, pos: Ptr) -> Ptr {
        self.item_page(
            pos,
            24,
            PLATES,
            PLATE_PAGE + 4,
            PLATE_PAGE,
            PLATE_PAGE + 8,
            UNIT_ITEMS,
            1,
        )
    }

    /// Brings the plate-use page holding plate `*pos` in and returns the plate's slot on it.
    pub(crate) fn use_page(&mut self, pos: Ptr) -> Ptr {
        let (cur, first) = (PLATE_USE + 2056, PLATE_USE + 2052);
        self.item_page(
            pos,
            512,
            PLATE_USE,
            cur,
            first,
            PLATE_USE + 2048,
            UNIT_COUNTS,
            1,
        )
    }

    /// Brings the pick page holding pick `*pos` of the side being filled in and returns the
    /// pick's slot on it.
    pub(crate) fn pick_page(&mut self, pos: Ptr) -> Ptr {
        let first = PICKS + 2068 + 4 * self.i(SHEET) as Ptr;
        self.item_page(
            pos,
            45,
            PICKS,
            PICKS + 2088,
            first,
            PICKS + 2092,
            UNIT_COUNTS,
            2,
        )
    }

    /// Brings the page holding item `*pos` into `buf` (see [`Engine::page_to`]) and returns
    /// the item's slot on it.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn item_page(
        &mut self,
        pos: Ptr,
        per: i32,
        buf: Ptr,
        cur: Ptr,
        first: Ptr,
        dirty: Ptr,
        unit: Ptr,
        stride: i32,
    ) -> Ptr {
        let mark = self.mark();
        let rec = self.alloc(4);
        let slot = self.alloc(4);
        let per = self.int(per);
        let n = self.int(RECORD);
        let stride = self.int(stride);
        self.page_to(pos, rec, slot, cur, first, dirty, unit, per, n, buf, stride);
        let s = self.i(slot) as Ptr;
        self.release(mark);
        s
    }

    /// Reads record `r` of the file on `*unit` into `buf`.
    pub(crate) fn load_page(&mut self, unit: Ptr, r: i32, buf: Ptr) {
        let mark = self.mark();
        let (rec, n, zero) = (self.int(r), self.int(RECORD), self.int(0));
        self.read_record(unit, rec, buf, n, zero);
        self.release(mark);
    }

    /// Writes `buf` as record `r` of the file on `*unit`.
    pub(crate) fn store_page(&mut self, unit: Ptr, r: i32, buf: Ptr) {
        let mark = self.mark();
        let (rec, n, zero) = (self.int(r), self.int(RECORD), self.int(0));
        self.write_record(unit, rec, buf, n, zero);
        self.release(mark);
    }

    /// Writes the quantity page back when it has changed.
    pub(crate) fn flush_quantities(&mut self) {
        if 0 < self.i(QTY_PAGE + 2096) {
            self.store_page(UNIT_COUNTS, self.i(QTY_PAGE + 2088), QTY_PAGE);
            self.set_i(QTY_PAGE + 2096, 0);
        }
    }

    /// Copies the quantities whose first record is `from` over those at record `to`, and
    /// notes the last record written as the one held.
    fn copy_quantities(&mut self, from: i32, to: i32) {
        let last = (self.i(QTY_PAGE + 2092) - 1) / 1024 + from;
        let mut w = to;
        for r in from..=last {
            self.load_page(UNIT_COUNTS, r, QTY_PAGE);
            self.store_page(UNIT_COUNTS, w, QTY_PAGE);
            w += 1;
        }
        self.set_i(QTY_PAGE + 2088, w - 1);
    }

    /// Restarts the side being filled from the quantities still wanted by the list.
    pub(crate) fn restart_quantities(&mut self) {
        self.flush_quantities();
        let list = 4 * (self.i(NEST_LIST) as Ptr + 1);
        let side = 4 * self.i(SHEET) as Ptr;
        let v = self.i(QTY_PAGE + 2068 + list);
        self.set_i(QTY_PAGE + 2064 + side, v);
        let from = self.i(QTY_PAGE + 2048 + list);
        let to = self.i(QTY_PAGE + 2044 + side);
        self.copy_quantities(from, to);
    }

    /// Empties the picks of side `side`.
    pub(crate) fn empty_side(&mut self, side: i32) {
        let s = 4 * side as Ptr;
        self.set_i(PICKS + 2076 + s, 0);
        self.set_f(PICKS + 2044 + s, -1.0);
        self.set_f(PICKS + 2132 + s, 0.0);
        self.set_h(PICKS + 2294 + 2 * side as Ptr, 1);
        for k in 0..4 {
            self.set_f(PICKS + 2144 + 4 * s + 4 * k, 0.0);
        }
    }

    /// Whether the string `*idx` of the pool names an offcut or stock sheet (see
    /// [`Engine::is_named`]).
    pub(crate) fn pool_named(&mut self, idx: Ptr) -> bool {
        let mark = self.mark();
        let name = self.alloc(256);
        self.pool_string(idx, name, 256);
        let v = self.is_named(name, 256);
        self.release(mark);
        v
    }

    /// Whether plate `*plate` is an offcut with a name of its own.
    pub(crate) fn offcut_named(&mut self, plate: Ptr) -> bool {
        let s = self.plate_page(plate);
        self.pool_named(PLATES + 572 + 4 * s)
    }

    /// Whether plate `*plate` is an offcut.
    pub(crate) fn is_offcut(&mut self, plate: Ptr) -> bool {
        let s = self.plate_page(plate);
        let mark = self.mark();
        let name = self.alloc(256);
        self.pool_string(PLATES + 572 + 4 * s, name, 256);
        let v = 0 < self.trimmed_len(name, 256);
        self.release(mark);
        v
    }

    /// Whether the list being filled may take another nest.
    fn list_open(&self) -> bool {
        let limit = self.i(NEST_LIMIT);
        self.i(PICKS + 2220 + 4 * self.i(NEST_LIST) as Ptr) < limit || limit == 0
    }

    /// Whether there are parts left to place and nests left to make.
    pub(crate) fn more_to_place(&self) -> bool {
        self.list_open() && 0 < self.i(QTY_PAGE + 2068 + 4 * (self.i(NEST_LIST) as Ptr + 1))
    }

    /// Steps `*plate` to the next sheet that is not used up, -1 when there is none: with
    /// `*how` 1 the current one if it still has sheets, 2 the one after, 3 the one after
    /// whether used up or not.
    pub(crate) fn next_sheet(&mut self, plate: Ptr, how: Ptr) {
        if !self.list_open() {
            self.set_i(plate, -1);
            return;
        }
        let count = self.i(PLATE_USE + 2060);
        let how = self.i(how);
        if how == 2 {
            let v = self.i(plate) + 1;
            self.set_i(plate, v);
        }
        let p = self.i(plate);
        if how == 3 || 0 < p {
            if count < p {
                self.set_i(plate, -1);
                return;
            }
            if how == 3 {
                self.set_i(plate, if count <= p { -1 } else { p + 1 });
                return;
            }
        } else {
            self.set_i(plate, 1);
            if count <= 0 {
                self.set_i(plate, -1);
                return;
            }
        }
        loop {
            let s = 2 * self.use_page(plate);
            if self.h(PLATE_USE - 2 + s) < self.h(PLATE_USE + 1022 + s) {
                return;
            }
            let v = self.i(plate) + 1;
            self.set_i(plate, v);
            if self.i(PLATE_USE + 2060) < v {
                self.set_i(plate, -1);
                return;
            }
        }
    }

    /// With a cost rule above 6 in `*cost`, whether plate `*plate` has the size of one of the
    /// `*n` sizes in `ws`/`hs`; when it has not, the size is added.
    pub(crate) fn size_seen(&mut self, plate: Ptr, ws: Ptr, hs: Ptr, n: Ptr, cost: Ptr) -> bool {
        if self.h(cost) <= 6 {
            return false;
        }
        let s = 4 * self.plate_page(plate);
        let (w, h) = (self.f(PLATES + 188 + s), self.f(PLATES + 284 + s));
        let tol = self.f(CONSTS + 36);
        let count = self.i(n);
        for k in 0..count as Ptr {
            if equal_within(self.f(ws + 4 * k), w, tol) && equal_within(self.f(hs + 4 * k), h, tol)
            {
                return true;
            }
        }
        self.set_i(n, count + 1);
        self.set_f(ws + 4 * count as Ptr, w);
        self.set_f(hs + 4 * count as Ptr, h);
        false
    }

    /// Starts a list over: every sheet unused, the list's totals zero and the orders and
    /// quantities as they were at first. With `*pick` set the list becomes the one of the
    /// two that made less of its sheets.
    pub(crate) fn restart_list(&mut self, pick: Ptr) {
        self.set_i(PLATE_USE + 2048, 0);
        let mark = self.mark();
        let (per, one, n) = (self.int(512), self.int(1), self.int(RECORD));
        self.for_pages(
            PLATE_USE + 2052,
            PLATE_USE + 2060,
            per,
            PLATE_USE + 2056,
            one,
            UNIT_COUNTS,
            PLATE_USE,
            PLATE_USE + 2048,
            n,
            PageStep::ClearPlates,
        );
        self.release(mark);
        if self.i(pick) != 0 {
            let (a, b) = (self.f(PICKS + 2192), self.f(PICKS + 2196));
            let list = if a <= 0.0 {
                1
            } else if b <= 0.0 {
                2
            } else {
                i32::from(self.f(PICKS + 2200) / a <= self.f(PICKS + 2204) / b) + 1
            };
            self.set_i(NEST_LIST, list);
        }
        let list = self.i(NEST_LIST) as Ptr;
        for at in [2212, 2188, 2196, 2220, 2228, 2252, 2268, 2260] {
            self.set_i(PICKS + at + 4 * list, 0);
        }
        for j in 0..self.i(ORDERS + 26000) as Ptr {
            self.set_h(ORDERS + 14002 + 2 * (list + 4 * j), 0);
            let v = self.h(ORDERS + 4000 + 2 * j);
            self.set_h(ORDERS + 6002 + 2 * (list + 4 * j), v);
            self.set_h(ORDERS + 26012 + 4 * j, 0);
            self.set_h(ORDERS + 26014 + 4 * j, 0);
            self.set_i(ORDERS + 22000 + 4 * j, 0);
        }
        self.flush_quantities();
        let v = self.i(QTY_PAGE + 2084);
        self.set_i(QTY_PAGE + 2068 + 4 * (list + 1), v);
        let to = self.i(QTY_PAGE + 2048 + 4 * (list + 1));
        self.copy_quantities(self.i(QTY_PAGE + 2064), to);
    }

    /// How many sheets may be stacked under the next nest: as many as the stack and the
    /// sheets left of plate `*plate` allow, and no more than the most pieces wanted.
    pub(crate) fn stack_height(&mut self, plate: Ptr) -> i32 {
        let stack = self.i(STACK);
        let most = if self.i(NEST_OPTIONS + 48) == 3 {
            stack
        } else {
            let s = 2 * self.use_page(plate);
            let left = self
                .h(PLATE_USE + 1022 + s)
                .wrapping_sub(self.h(PLATE_USE - 2 + s));
            stack.min(i32::from(left))
        };
        let mark = self.mark();
        let (per, one, n) = (self.int(1024), self.int(1), self.int(RECORD));
        let first = QTY_PAGE + 2044 + 4 * self.i(SHEET) as Ptr;
        self.for_pages(
            first,
            QTY_PAGE + 2092,
            per,
            QTY_PAGE + 2088,
            one,
            UNIT_COUNTS,
            QTY_PAGE,
            QTY_PAGE + 2096,
            n,
            PageStep::MostPieces,
        );
        self.release(mark);
        self.i(QTY_PAGE + 2100).min(most).max(1)
    }

    /// Gets ready to nest on plate `*plate`: its slot goes to `*slot` and its sheets in stock
    /// to `*stock`, the side being filled gets the quantities still wanted, and the saved
    /// outlines of a named sheet are opened (those of the sheet before are put away).
    pub(crate) fn open_sheet(&mut self, plate: Ptr, slot: Ptr, stock: Ptr) {
        let s = self.plate_page(plate);
        self.set_i(slot, s as i32);
        let v = i32::from(self.h(PLATES + 1006 + 2 * s));
        self.set_i(stock, v);
        self.restart_quantities();
        let unit = self.i(UNIT_OUTLINES);
        if self.i(OUTLINE_SAVES + 2036) != 0 {
            self.set_i(OUTLINE_SAVES + 2036, 0);
            if 0 < self.i(OUTLINE_SAVES + 2028) {
                self.store_page(UNIT_OUTLINES, self.i(OUTLINE_SAVES + 2024), OUTLINE_SAVES);
            }
            if let Some(file) = self.files.remove(&unit) {
                let name = self
                    .outlines_of
                    .unwrap_or_else(|| self.i(PLATES + 668 + 4 * s));
                self.files.insert(outline_file(name), file);
            }
            self.outlines_of = None;
        }
        if !self.plate_named(plate) {
            return;
        }
        let name = self.i(PLATES + 668 + 4 * self.i(slot) as Ptr);
        self.outlines_of = Some(name);
        self.set_i(OUTLINE_SAVES + 2024, 1);
        self.set_i(OUTLINE_SAVES + 2028, 0);
        self.set_i(OUTLINE_SAVES + 2032, 2);
        if let Some(file) = self.files.remove(&outline_file(name)) {
            self.files.insert(unit, file);
            let end = |e: &mut Self| {
                let n = 4 * e.i(OUTLINE_SAVES + 2016) as Ptr;
                let v =
                    i32::from(e.h(OUTLINE_SAVES + 1888 + n / 2)) + e.i(OUTLINE_SAVES + 1508 + n);
                e.set_i(OUTLINE_SAVES + 2032, v);
            };
            loop {
                self.load_page(UNIT_OUTLINES, self.i(OUTLINE_SAVES + 2024), OUTLINE_SAVES);
                let next = self.i(OUTLINE_SAVES + 2020);
                if next <= 0 || next == self.i(OUTLINE_SAVES + 2024) {
                    break;
                }
                self.set_i(OUTLINE_SAVES + 2024, next);
                end(self);
            }
            if self.i(OUTLINE_SAVES + 2016) != 0 {
                end(self);
            }
        } else {
            self.files.insert(unit, Vec::new());
            self.set_i(OUTLINE_SAVES + 2016, 0);
            self.set_i(OUTLINE_SAVES + 2020, 0);
            self.store_page(UNIT_OUTLINES, 1, OUTLINE_SAVES);
        }
        self.set_i(OUTLINE_SAVES + 2036, 1);
    }

    /// The next free offcut number.
    fn offcut_number(&mut self) -> i32 {
        let r = self.i(OFFCUT_NUMBERS + 516);
        let at = OFFCUT_NUMBERS + 2 * (r as Ptr - 1);
        let v = self.h(at).wrapping_add(1);
        self.set_h(at, v);
        if r < self.i(OFFCUT_NUMBERS + 512) {
            if i32::from(self.h(OFFCUT_NUMBERS + 2 * r as Ptr)) <= i32::from(v) + 1 {
                let n = self.i(OFFCUT_NUMBERS + 512) - 2;
                self.set_i(OFFCUT_NUMBERS + 512, n);
                if r <= n {
                    for k in r..=n {
                        let p = OFFCUT_NUMBERS + 2 * k as Ptr;
                        let v = self.h(p + 2);
                        self.set_h(p - 2, v);
                    }
                    if r == n {
                        self.set_i(OFFCUT_NUMBERS + 516, 2);
                    }
                }
            }
        } else {
            self.set_i(WARNING, 1);
        }
        i32::from(v)
    }

    /// The first of `*n` offcut numbers in a row.
    pub(crate) fn offcut_numbers(&mut self, n: Ptr) -> i32 {
        let mut first = self.offcut_number();
        let mut last = first;
        for _ in 1..self.i(n) {
            let v = self.offcut_number();
            if v - 1 != last {
                first = v;
            }
            last = v;
        }
        first
    }

    /// Records the better side as the list's next nest: how many sheets it is stacked on
    /// (`*how` 3 takes one more than fit the quantities, others stay within the sheets in
    /// stock and the stack), the sheets and pieces it uses up, its picks with the offsets
    /// of the nest on the sheet, and the list's totals. Both sides start over.
    pub(crate) fn record_nest(&mut self, how: Ptr) {
        if 0 < self.i(PICKS + 2092) {
            self.store_page(UNIT_COUNTS, self.i(PICKS + 2088), PICKS);
            self.set_i(PICKS + 2092, 0);
        }
        self.flush_quantities();
        let side = i32::from(
            self.f(PICKS + 2048) / self.f(PICKS + 2064)
                <= self.f(PICKS + 2052) / self.f(PICKS + 2068),
        ) + 1;
        self.set_i(SHEET, side);
        let side = 4 * side as Ptr;
        let list = 4 * self.i(NEST_LIST) as Ptr;
        let placed = self.i(QTY_PAGE + 2072 + list) - self.i(QTY_PAGE + 2064 + side);
        let count = self.i(QTY_PAGE + 2092);
        let from = self.i(QTY_PAGE + 2044 + side);
        let to = self.i(QTY_PAGE + 2052 + list);
        let last = (count - 1) / 1024 + from;
        let on_page = |r: i32| {
            if r == last && count & 0x3ff != 0 {
                count % 1024
            } else {
                1024
            }
        };
        let mut sheets = 99_999_999;
        'pages: for r in from..=last {
            self.load_page(UNIT_COUNTS, r, QTY_PAGE);
            self.load_page(UNIT_COUNTS, to + r - from, PICKS);
            for k in 0..on_page(r) as Ptr {
                if sheets < 1 {
                    break 'pages;
                }
                let left = self.h(QTY_PAGE + 2 * k);
                let used = self.h(PICKS + 2 * k).wrapping_sub(left).wrapping_abs();
                if 0 < used {
                    sheets = sheets.min(i32::from(left.wrapping_abs()) / i32::from(used));
                }
            }
        }
        let mark = self.mark();
        let plate = self.int(self.i(PICKS + 2116 + side));
        let u = PLATE_USE - 2 + 2 * self.use_page(plate);
        let stack = self.i(STACK);
        let some = self.i(WHOLE_STACKS) != 0 || self.i(GANG + 12) != 0;
        let all = self.i(GANG + 8) != 0;
        let clamp;
        if self.i(how) == 3 {
            sheets += 1;
            clamp = some || all;
        } else {
            let left = i32::from(self.h(u + 1024).wrapping_sub(self.h(u))) - 1;
            sheets = sheets.min(left) + 1;
            if stack < sheets {
                if stack == 0 {
                    self.fail("stack of no sheets".into());
                } else {
                    sheets = sheets / stack * stack;
                }
                clamp = some || all;
            } else {
                clamp = !some && all;
            }
        }
        if clamp && stack < sheets {
            sheets = stack;
        }
        let most = self.i(NEST_OPTIONS + 1060);
        if most < sheets && 0 < most {
            sheets = most;
        }
        let v = self.h(u).wrapping_add(sheets as i16);
        self.set_h(u, v);
        self.set_i(PLATE_USE + 2048, 1);
        for j in 0..self.i(ORDERS + 26000) as Ptr {
            let (s, l) = (8 * j + side / 2, 8 * j + list / 2);
            let mut v = self.h(ORDERS + 5998 + s);
            let placed = ORDERS + 26010 + 4 * j + side / 2;
            if 2 <= sheets {
                v = v.wrapping_sub((sheets as i16 - 1).wrapping_mul(self.h(placed)));
            }
            self.set_h(ORDERS + 6002 + l, v);
            let v = self.h(ORDERS + 6002 + l);
            self.set_h(ORDERS + 5998 + s, v);
            self.set_h(placed, 0);
            let v = self.h(ORDERS + 13998 + s);
            self.set_h(ORDERS + 14002 + l, v);
            self.set_i(ORDERS + 22000 + 4 * j, 0);
        }
        let v = self.i(QTY_PAGE + 2072 + list) - placed * sheets;
        self.set_i(QTY_PAGE + 2072 + list, v);
        let side_now = 4 * self.i(SHEET) as Ptr;
        self.set_i(QTY_PAGE + 2064 + side_now, v);
        for r in from..=last {
            let w = to + r - from;
            self.load_page(UNIT_COUNTS, r, QTY_PAGE);
            if sheets < 2 {
                self.store_page(UNIT_COUNTS, w, QTY_PAGE);
                continue;
            }
            self.load_page(UNIT_COUNTS, w, PICKS);
            for k in 0..on_page(r) as Ptr {
                let v = self.h(PICKS + 2 * k);
                let d = v
                    .wrapping_sub(self.h(QTY_PAGE + 2 * k))
                    .wrapping_mul(sheets as i16);
                self.set_h(PICKS + 2 * k, v.wrapping_sub(d));
            }
            self.store_page(UNIT_COUNTS, r, QTY_PAGE);
            self.store_page(UNIT_COUNTS, w, PICKS);
        }
        self.set_i(QTY_PAGE + 2088, from + count - 1);
        let p = 4 * self.plate_page(plate);
        self.write_picks(side, list, placed, sheets, p);
        self.release(mark);
        self.add_totals(side, list, sheets, p);
        self.clear_sides();
    }

    /// Writes the picks of side `side / 4` after the nests of list `list / 4`, moved to where
    /// the nest sits on its sheet, with the nest's figures on each page: `placed` pieces on
    /// `sheets` sheets of the plate at byte slot `p`.
    fn write_picks(&mut self, side: Ptr, list: Ptr, placed: i32, sheets: i32, p: Ptr) {
        let first = self.i(PICKS + 2068 + side);
        let mut to = self.i(PICKS + 2204 + list) + self.i(PICKS + 2212 + list) * 2;
        let count = self.i(PICKS + 2076 + side);
        let last_page = (count - 1) / 45;
        for page in 0..=last_page {
            self.load_page(UNIT_COUNTS, first + 2 * page, PICKS);
            let mut n = 45;
            if page == last_page {
                n = count % 45;
                if n < 1 {
                    n = 45;
                }
            }
            let (dx, dy) = (self.f(PICKS + 2236 + side), self.f(PICKS + 2244 + side));
            for k in 0..n as Ptr {
                let x = dx + self.f(PICKS + 900 + 4 * k);
                self.set_f(PICKS + 900 + 4 * k, x);
                let y = dy + self.f(PICKS + 1080 + 4 * k);
                self.set_f(PICKS + 1080 + 4 * k, y);
            }
            let bx = PICKS + 2144 + 4 * side;
            for (at, from) in [
                (1980, PICKS + 2044 + side),
                (1984, PICKS + 2052 + side),
                (1988, PICKS + 2060 + side),
                (1992, bx),
                (1996, bx + 4),
                (2000, bx + 8),
                (2004, bx + 12),
                (2008, PICKS + 2124 + side),
                (2012, PICKS + 2132 + side),
                (2016, PICKS + 2148 + side),
            ] {
                let v = self.i(from);
                self.set_i(PICKS + at, v);
            }
            let half = side / 2;
            for (at, v) in [
                (2020, (page + 1) as i16),
                (2022, self.i(PICKS + 2116 + side) as i16),
                (2024, sheets as i16),
                (2026, self.i(PICKS + 2092 + side) as i16),
                (2028, self.i(PICKS + 2100 + side) as i16),
                (2030, self.i(PICKS + 2108 + side) as i16),
                (2032, placed as i16),
                (2034, self.i(PICKS + 2076 + side) as i16),
                (2036, self.h(PICKS + 2142 + half)),
                (2038, self.h(PICKS + 2146 + half)),
            ] {
                self.set_h(PICKS + at, v);
            }
            let mut number = 0;
            if 0 < self.h(PICKS + 2030) {
                let mark = self.mark();
                let name = self.alloc(256);
                self.pool_string(PLATES + 572 + p, name, 256);
                let head: Vec<u8> = (0..4).map(|k| self.m.b(name + k)).collect();
                let n = self.trimmed_len(name, 256);
                number = if n == 0 || (n == 4 && head == b"STP-") {
                    let n = self.int(sheets);
                    self.offcut_numbers(n) as i16
                } else {
                    let v = self.text(name + 4, 252);
                    parse_int(&v, b',', 1) as i16
                };
                self.release(mark);
            }
            self.set_h(PICKS + 2040, number);
            self.store_page(UNIT_COUNTS, to, PICKS);
            to += 2;
        }
        self.set_i(PICKS + 2088, to - 2);
    }

    /// Adds the nest just written (see [`Self::write_picks`]) to the list's totals and sets
    /// the records the next nest's sides are kept in.
    fn add_totals(&mut self, side: Ptr, list: Ptr, sheets: i32, p: Ptr) {
        let pages = (self.i(PICKS + 2076 + side) - 1) / 45 + 1;
        for (at, d) in [(2212, pages), (2220, 1), (2228, sheets)] {
            let v = self.i(PICKS + at + list) + d;
            self.set_i(PICKS + at + list, v);
        }
        let n = sheets as f32;
        let bx = PICKS + 2144 + 4 * side;
        let w = self.f(bx) - self.f(bx + 8);
        let h = self.f(bx + 4) - self.f(bx + 12);
        let kerf = self.f(NEST_OPTIONS);
        let offcut = match self.h(PICKS + 2030) {
            1 => (h - kerf) * (w - kerf),
            2 => {
                (w * self.f(PLATES + 284 + p) + h * self.f(PLATES + 188 + p))
                    - (w - kerf) * (h - kerf)
            }
            _ => 0.0,
        };
        let area = self.f(PLATES - 4 + p);
        let add = |e: &mut Self, at: Ptr, d: f32| {
            let v = d + e.f(PICKS + at + list);
            e.set_f(PICKS + at + list, v);
        };
        add(self, 2252, offcut * n);
        add(self, 2268, n * area);
        let v = n * self.f(PICKS + 2132 + side);
        add(self, 2260, v);
        let v = n * self.f(PICKS + 2052 + side);
        add(self, 2188, v);
        let v = n * self.f(PICKS + 2060 + side) * (area - offcut);
        add(self, 2196, v);
        let end = (self.i(PICKS + 2208) + self.i(PICKS + 2216) * 2)
            .max(self.i(PICKS + 2212) + self.i(PICKS + 2220) * 2);
        self.set_i(PICKS + 2072, end + 2);
        self.set_i(PICKS + 2076, end + 3);
        for r in self.i(NEST_RECORDS) + 1..=end + 0xe0 {
            self.store_page(UNIT_COUNTS, r, PICKS);
        }
        self.set_i(NEST_RECORDS, end + 0xe0);
    }

    /// Empties both sides after a nest is recorded.
    fn clear_sides(&mut self) {
        for at in [2080, 2084, 2112, 2116, 2120, 2124, 2056, 2060, 2136, 2140] {
            self.set_i(PICKS + at, 0);
        }
        self.set_f(PICKS + 2048, -1.0);
        self.set_f(PICKS + 2052, -1.0);
        let side = 4 * self.i(SHEET) as Ptr;
        self.set_f(PICKS + 2044 + side, -0.5);
        self.set_f(PICKS + 2064, 1.0);
        self.set_f(PICKS + 2068, 1.0);
        self.set_h(PICKS + 2296, 1);
        self.set_h(PICKS + 2298, 1);
        for k in 0..8 {
            self.set_i(PICKS + 2160 + 4 * k, 0);
        }
    }

    /// Margin `m` of the plate at byte slot `p` (0 left, 1 low, 2 right, 3 high; `f32`) when
    /// it is wider than the border, else nothing.
    fn margin(&self, p: Ptr, m: Ptr) -> Option<f32> {
        let v = self.f(PLATES + 1424 + 4 * p + 4 * m);
        (self.f(BORDER) < v && self.f(CONSTS + 36) < v.abs()).then_some(v)
    }

    /// Rounds `*v` down to whole steps of `*step`.
    pub(crate) fn whole_steps(&mut self, v: Ptr, step: Ptr) {
        let s = self.f(step);
        let r = (self.f(v) / s) as i32 as f32 * s;
        self.set_f(v, r);
    }

    /// Works out the offcut left beside the nest in `bx` (x high, y high, x low, y low) on
    /// the plate in slot `*slot`: `bx` becomes the offcut's box, `*kind` how it is cut (0 not,
    /// 1 straight across, 2 or 3 an L), `*area` its area and `*full` whether the nest
    /// takes at least the least area wanted of a sheet.
    pub(crate) fn trim_offcut(&mut self, bx: Ptr, slot: Ptr, kind: Ptr, area: Ptr, full: Ptr) {
        let p = 4 * self.i(slot) as Ptr;
        let named = self.pool_named(PLATES + 668 + p);
        let tol = self.f(CONSTS + 36);
        let (part, edge) = (self.f(GAPS), self.f(GAPS + 4));
        let (w, h) = (self.f(PLATES + 188 + p), self.f(PLATES + 284 + p));
        let opt = |e: &Self, at: Ptr| e.i(NEST_OPTIONS + at) as f32;
        let min = |a: f32, b: f32| if a <= b { a } else { b };
        let least_w = min(opt(self, 120), w);
        let least_h = min(opt(self, 124), h);
        let least_area = min(opt(self, 128), w * h);
        let cut_w = if w * 0.99 <= opt(self, 108) {
            w * 0.99
        } else {
            opt(self, 108)
        };
        let cut_h = if h * 0.99 <= opt(self, 112) {
            h * 0.99
        } else {
            opt(self, 112)
        };
        let cut_area = opt(self, 116);
        let (e2, p2) = (edge + edge, part + part);
        let mut nw = (self.f(bx) - self.f(bx + 8)) + e2 + p2;
        let mut nh = (self.f(bx + 4) - self.f(bx + 12)) + e2 + p2;
        if named && self.m.b(NEST_OPTIONS + 666) != b'8' {
            nw = (nw - edge) - part;
            nh = (nh - edge) - part;
        }
        self.set_f(bx, w);
        self.set_f(bx + 4, h);
        let cut = self.m.b(PLATES + 1943 + p / 4) as i8;
        self.set_i(kind, i32::from(cut));
        if nw <= least_w {
            nw = least_w;
        }
        if nh <= least_h {
            nh = least_h;
        }
        self.set_f(bx + 8, nw);
        self.set_f(bx + 12, nh);
        self.set_i(full, i32::from(least_area <= nh * nw));
        let (rw, rh) = (w - nw, h - nh);
        let cut_w = cut_w - tol;
        let a = cut_area - tol;
        let tall = cut_h - tol;
        let mut across = cut_w < rw && tall < h && a < h * rw && 0.0 < cut_w && 0.0 < a;
        let mut along = false;
        let mut both = false;
        if !(rh <= tall || w <= cut_w || w * rh <= a || tall <= 0.0) {
            along = 0.0 < a;
            if cut == 1 || a <= 0.0 || !across {
                if across && 0.0 < a {
                    if w * rh < h * rw {
                        along = false;
                    } else {
                        across = false;
                    }
                }
            } else if (2..=3).contains(&cut) {
                both = true;
            } else {
                across = false;
                along = false;
            }
        }
        if both {
            let v = i32::from(self.pool_named(PLATES + 572 + p)) + 2;
            self.set_i(kind, v);
            self.set_f(area, (h * rw + w * rh) - rh * rw);
        } else if across {
            along = false;
            self.set_f(bx + 12, 0.0);
            self.set_f(area, rw * h);
            self.set_i(kind, 1);
        } else if along {
            self.set_f(bx + 8, 0.0);
            self.set_f(area, rh * w);
            self.set_i(kind, 1);
        } else {
            self.set_f(bx + 8, w);
            self.set_f(bx + 12, h);
            self.set_f(area, 0.0);
            self.set_i(kind, 0);
        }
        let corner = self.i(FIT_EDGE_MODE);
        let right = corner == 1 || corner == 4;
        let high = corner == 1 || corner == 2;
        let mark = self.mark();
        let (ow, oh) = (self.alloc(4), self.alloc(4));
        let mut round_w = true;
        if across || along {
            if right {
                let v = self.f(bx) - self.f(bx + 8);
                self.set_f(bx, v);
                self.set_f(bx + 8, 0.0);
            }
            if high {
                let v = self.f(bx + 4) - self.f(bx + 12);
                self.set_f(bx + 4, v);
                self.set_f(bx + 12, 0.0);
            }
            if named {
                for (k, at) in [(0, 1244), (4, 1340), (8, 1244), (12, 1340)] {
                    let v = self.f(PLATES + at + p) + self.f(bx + k);
                    self.set_f(bx + k, v);
                }
            } else {
                let two = self.i(BOTH_MARGINS) != 0;
                let border = self.f(BORDER);
                if across {
                    self.trim_side(bx, bx + 8, right, [2, 0], two, border, p);
                }
                if along {
                    self.trim_side(bx + 4, bx + 12, high, [1, 3], two, border, p);
                }
            }
            let v = self.f(bx) - self.f(bx + 8);
            self.set_f(ow, v);
            let v = self.f(bx + 4) - self.f(bx + 12);
            self.set_f(oh, v);
            let step = self.f(SIZE_STEP);
            let whole = equal_within(self.f(ow), self.f(PLATES + 188 + p), step);
            round_w = !(self.i(kind) == 1 && whole);
        } else {
            let v = self.f(bx) - w;
            self.set_f(ow, v);
            let v = self.f(bx + 4) - h;
            self.set_f(oh, v);
        }
        if round_w {
            self.whole_steps(ow, SIZE_STEP);
        }
        let step = self.f(SIZE_STEP);
        if self.i(kind) != 1 || !equal_within(self.f(oh), self.f(PLATES + 284 + p), step) {
            self.whole_steps(oh, SIZE_STEP);
        }
        let (ow, oh) = (self.f(ow), self.f(oh));
        self.release(mark);
        if high {
            let v = self.f(bx + 12) + oh;
            self.set_f(bx + 4, v);
        } else {
            let v = self.f(bx + 4) - oh;
            self.set_f(bx + 12, v);
        }
        if right {
            let v = self.f(bx + 8) + ow;
            self.set_f(bx, v);
        } else {
            let v = self.f(bx) - ow;
            self.set_f(bx + 8, v);
        }
    }

    /// Takes the plate's margins off an offcut's side running from `lo` to `hi`: with
    /// `from_high` off its high end, else onto its low end, the margin `m[0]` (when
    /// `from_high`, else `m[1]`) and with `two` the other one.
    #[allow(clippy::too_many_arguments)]
    fn trim_side(
        &mut self,
        hi: Ptr,
        lo: Ptr,
        from_high: bool,
        m: [Ptr; 2],
        two: bool,
        border: f32,
        p: Ptr,
    ) {
        let order = if from_high { m } else { [m[1], m[0]] };
        for (k, side) in order.into_iter().enumerate() {
            if k == 1 && !two {
                continue;
            }
            if let Some(v) = self.margin(p, side) {
                if from_high {
                    let v = (self.f(hi) - v) + border;
                    self.set_f(hi, v);
                } else {
                    let v = (v + self.f(lo)) - border;
                    self.set_f(lo, v);
                }
            }
        }
    }

    /// Scores the nest just tried on plate `*plate` with cost rule `*cost` and sequence
    /// `*seq`: where it goes on the sheet, the offcut it leaves and how well it uses the
    /// sheet. The better of the two sides is kept (its use goes to `*used` when the nest
    /// counts) and the other emptied for the next try, with the orders and quantities of
    /// the list. Returns whether the nest counts.
    pub(crate) fn keep_better_nest(&mut self, used: Ptr, seq: Ptr, cost: Ptr, plate: Ptr) -> i32 {
        let p = 4 * self.plate_page(plate);
        let side = 4 * self.i(SHEET) as Ptr;
        let v = i32::from(self.h(cost));
        self.set_i(PICKS + 2092 + side, v);
        let v = i32::from(self.h(seq));
        self.set_i(PICKS + 2100 + side, v);
        let v = self.i(plate);
        self.set_i(PICKS + 2116 + side, v);
        let named = self.pool_named(PLATES + 668 + p);
        let (part, edge) = (self.f(GAPS), self.f(GAPS + 4));
        let border = self.f(BORDER);
        let bx = PICKS + 2144 + 4 * side;
        let (move_x, move_y) = (PICKS + 2236 + side, PICKS + 2244 + side);
        let (pw, ph) = (self.f(PLATES + 188 + p), self.f(PLATES + 284 + p));
        let corner = self.i(FIT_EDGE_MODE);
        if named {
            let own = self.i(OFFCUT_IN_PLACE) != 0 && self.pool_named(PLATES + 572 + p);
            let (x, y) = if own {
                (-self.f(PLATES + 1244 + p), -self.f(PLATES + 1340 + p))
            } else {
                (0.0, 0.0)
            };
            self.set_f(move_x, x);
            self.set_f(move_y, y);
        } else {
            let ends = [
                (move_x, 0, pw, corner == 1 || corner == 4, [2, 0]),
                (move_y, 4, ph, corner == 1 || corner == 2, [1, 3]),
            ];
            for (at, k, size, from_high, m) in ends {
                let v = if from_high {
                    ((size - self.f(bx + k)) - edge) - part
                } else {
                    (edge - self.f(bx + 8 + k)) + part
                };
                self.set_f(at, v);
                if from_high {
                    if let Some(m) = self.margin(p, m[0]) {
                        self.set_f(at, (v - m) + border);
                    }
                } else if let Some(m) = self.margin(p, m[1]) {
                    self.set_f(at, (v + m) - border);
                }
            }
            if self.i(GRID_MODE) != 0 {
                self.fail("nesting on a clamp grid".into());
            }
        }
        let b: Vec<f32> = (0..4).map(|k| self.f(bx + 4 * k)).collect();
        let sheet = pw * ph;
        let mut full_bonus = ((sheet - (b[0] - b[2]) * (b[1] - b[3])) * 0.001) / (sheet + 0.01);
        if 0.001 < full_bonus {
            full_bonus = 0.001;
        }
        let mark = self.mark();
        let (slot, kind, area, full) = (
            self.int((p / 4) as i32),
            self.int(0),
            self.alloc(4),
            self.int(0),
        );
        let plate_area = PLATES - 4 + p;
        if self.i(PICKS + 2076 + side) < 1 {
            let v = self.f(plate_area);
            self.set_f(area, v);
        } else {
            self.trim_offcut(bx, slot, kind, area, full);
            if self.i(full) != 0 && named {
                let v = self.f(area);
                if self.f(plate_area) - v < self.f(PICKS + 2052 + side) {
                    self.set_f(area, v - (pw * ph - self.f(plate_area)));
                }
            }
        }
        let left = self.f(area);
        let v = self.i(kind);
        self.set_i(PICKS + 2108 + side, v);
        let counts = self.i(full);
        self.release(mark);
        let a = self.f(plate_area);
        let share = self.f(OFFCUT_SHARE);
        let base = ((a - left) * share) / 100.0 + ((100.0 - share) * a) / 100.0;
        let mark = self.mark();
        let name = self.alloc(256);
        self.pool_string(PLATES + 764 + p, name, 256);
        let stack = (0..5).map(|k| self.m.b(name + k)).eq(*b"STACK");
        self.release(mark);
        let extra = if stack {
            0.0
        } else {
            (if base <= left { base } else { left }) * 0.33
        };
        if base <= 0.0 {
            self.set_i(PICKS + 2044 + side, 0);
        } else {
            let cost = ((extra + base) * self.f(PLATES + 380 + p)) / base;
            self.set_f(PICKS + 2060 + side, cost);
            if !(0.0 < cost) {
                self.set_f(PICKS + 2060 + side, 1.0);
            }
            let v = self.f(PICKS + 2052 + side) / base;
            self.set_f(PICKS + 2044 + side, v);
        }
        self.centre_nest(&b, side, p);
        let kept = if counts == 0 {
            self.i(SHEET)
        } else {
            let v = full_bonus + self.f(PICKS + 2044 + side);
            self.set_f(PICKS + 2044 + side, v);
            let part = (self.i(NEST_OPTIONS + 72) as f32 - 1.0) / 7.0;
            let (n1, n2) = (self.h(PICKS + 2296), self.h(PICKS + 2298));
            let (f1, f2) = if n2 < n1 {
                (1.0, part)
            } else if n1 < n2 {
                (part, 1.0)
            } else {
                (1.0, 1.0)
            };
            let (u1, u2) = (self.f(PICKS + 2048), self.f(PICKS + 2052));
            if (f1 * u1) / self.f(PICKS + 2064) <= (f2 * u2) / self.f(PICKS + 2068) {
                self.set_f(used, u2);
                1
            } else {
                self.set_f(used, u1);
                2
            }
        };
        self.empty_side(kept);
        if self.i(SHEET) != kept && 0 < self.i(PICKS + 2092) {
            self.store_page(UNIT_COUNTS, self.i(PICKS + 2088), PICKS);
        }
        self.set_i(PICKS + 2092, 0);
        let (a, b) = (self.f(PLATES), self.f(PLATES + 4));
        self.set_f(PROGRESS + 4, if a <= b { b } else { a });
        let use_now = self.f(PICKS + 2136 + 4 * (kept % 2) as Ptr) / self.f(PROGRESS + 4);
        self.set_i(SHEET, kept);
        if self.f(PROGRESS + 16) < use_now {
            self.set_f(PROGRESS + 16, use_now);
        }
        let list = 4 * self.i(NEST_LIST) as Ptr;
        let side = 4 * kept as Ptr;
        for j in 0..self.i(ORDERS + 26000) as Ptr {
            let (s, l) = (8 * j + side / 2, 8 * j + list / 2);
            let v = self.h(ORDERS + 14002 + l);
            self.set_h(ORDERS + 13998 + s, v);
            let v = self.h(ORDERS + 6002 + l);
            self.set_h(ORDERS + 5998 + s, v);
            self.set_h(ORDERS + 26010 + 4 * j + side / 2, 0);
            self.set_i(ORDERS + 22000 + 4 * j, 0);
        }
        self.restart_quantities();
        counts
    }

    /// Moves the nest with box `b` of side `side / 4` towards the middle of the plate at byte
    /// slot `p`, in x or y as the run asks, by up to half the space left.
    fn centre_nest(&mut self, b: &[f32], side: Ptr, p: Ptr) {
        let tol = self.f(CONSTS + 36);
        let (part, edge) = (self.f(GAPS), self.f(GAPS + 4));
        let border = self.f(BORDER);
        let step = self.f(SIZE_STEP);
        let options = self.i(CORNER_SIDES);
        let corner = self.i(FIT_EDGE_MODE);
        let bx = PICKS + 2144 + 4 * side;
        for (bit, k, at, size, m, back) in [
            (8, 0, 2236, 188, [2, 0], corner == 1 || corner == 4),
            (16, 1, 2244, 284, [3, 1], corner == 1 || corner == 2),
        ] {
            if options / bit % 2 != 1 {
                continue;
            }
            let size = self.f(PLATES + size + p);
            let mut free = ((size - (b[k] - b[k + 2])) - (part + part)) - (edge + edge);
            for m in m {
                if let Some(v) = self.margin(p, m) {
                    free = (free - v) + border;
                }
            }
            let most = step + step;
            let free = if free <= most { free } else { most };
            let k = 4 * k as Ptr;
            let own = self.f(bx + k) - self.f(bx + 8 + k);
            if (size < own + tol || own < tol) && tol < free {
                let at = PICKS + at + side;
                let v = if back {
                    self.f(at) - free * 0.5
                } else {
                    free * 0.5 + self.f(at)
                };
                self.set_f(at, v);
            }
        }
    }
}

/// The key a sheet's saved outlines are kept under among the engine's files while another
/// sheet's are open: string `name` of the pool.
fn outline_file(name: i32) -> i32 {
    -1 - name
}
