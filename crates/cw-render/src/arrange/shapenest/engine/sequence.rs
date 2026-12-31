//! The order parts are tried in: walking a sequence of kits, the limits on open orders,
//! split pairs, and the holes of placed parts waiting to be filled.

use super::inter::equal_within;
use super::layout::{
    CONSTS, HOLES, KITS, NEST_LIST, NEST_OPTIONS, ORDERS, PART_PAGE, PICK, PICKS, QTY_PAGE,
    SEQUENCE_PAGE, SEQUENCES, SHEET, SPLIT, TORCHES, UNIT_COUNTS, UNIT_ITEMS, WARNING,
    WIDTH_FILTER,
};
use super::text::parse_int;
use super::{Engine, Ptr};

/// The width kits may have in their name (`f32`).
const KIT_WIDTH: Ptr = NEST_OPTIONS + 1048;
/// Limits on nests an order may stretch over, by whether its parts fill (`i32` each), and
/// the most orders open at once (`i32`).
const ORDER_SPAN: Ptr = NEST_OPTIONS + 760;
/// See [`ORDER_SPAN`].
const OPEN_ORDERS: Ptr = NEST_OPTIONS + 768;
/// The most nests wanted in a list (`i32`).
const NEST_LIMIT: Ptr = NEST_OPTIONS + 756;
/// Kits on a page of a sequence.
const PER_PAGE: i32 = 113;
/// Holes on a page.
const HOLES_PER_PAGE: i32 = 341;

impl Engine {
    /// Whether orders are limited at all.
    pub(crate) fn orders_limited(&self) -> bool {
        0 < self.i(ORDER_SPAN) || 0 < self.i(ORDER_SPAN + 4) || 0 < self.i(OPEN_ORDERS)
    }

    /// Whether parts of the order named `*order` may be placed now: always without limits,
    /// never once the order is closed, else when it is already started or fewer orders
    /// are open than allowed.
    pub(crate) fn order_allowed(&self, order: Ptr) -> bool {
        if !self.orders_limited() {
            return true;
        }
        let side = 2 * self.i(SHEET) as Ptr;
        let most = self.i(OPEN_ORDERS);
        let mut open = 0;
        for j in 1..=self.i(ORDERS + 26000) as Ptr {
            let left = self.h(ORDERS + 5990 + 8 * j + side);
            let wanted = self.h(ORDERS + 3998 + 2 * j);
            if self.i(order) == self.i(ORDERS - 4 + 4 * j) {
                if self.i(ORDERS + 21996 + 4 * j) != 0 {
                    return false;
                }
                if most == 0 || left < wanted {
                    return true;
                }
            } else if left != 0 && left < wanted {
                open += 1;
            }
        }
        open < most
    }

    /// When kit `*kit` is half of a split pair, makes `*kit` the kit before or after it that
    /// the pair starts with and returns that kit's name, else 0.
    pub(crate) fn split_partner(&mut self, kit: Ptr) -> i32 {
        let s = 4 * self.kit_page(kit);
        let mark = self.mark();
        let name = self.alloc(256);
        self.pool_string(KITS + 1676 + s, name, 256);
        let t = self.text(name, 8);
        self.release(mark);
        if &t[..5] != b"SPLIT" {
            return 0;
        }
        let v = parse_int(&t[5..], b',', 1);
        let v = self.i(kit) - 1 + (v % 2) * 2;
        self.set_i(kit, v);
        let s = 4 * self.kit_page(kit);
        self.i(KITS + 1676 + s)
    }

    /// Takes the first half of a split pair off the sheet again: its pick, its pieces and
    /// the sheet's totals from before it.
    pub(crate) fn undo_split(&mut self) {
        let side = self.i(SHEET) as Ptr;
        let count = PICKS + 2076 + 4 * side;
        let s = 2 * self.pick_page(count);
        let kit = i32::from(self.h(PICKS - 2 + s));
        let v = self.i(count) - 1;
        self.set_i(count, v);
        let mark = self.mark();
        let kit = self.int(kit);
        let s = 2 * self.qty_page(kit);
        self.release(mark);
        let n = self.i(PICK + 88).wrapping_abs() as i16;
        let v = self.h(QTY_PAGE - 2 + s).wrapping_sub(n);
        self.set_h(QTY_PAGE - 2 + s, v);
        let v = self.i(QTY_PAGE + 2096) + 1;
        self.set_i(QTY_PAGE + 2096, v);
        if 0 < self.i(count) {
            self.restore_totals(side);
        }
    }

    /// The totals of side `side` that a split pair keeps: where each is and whether it is an
    /// `i16`.
    fn split_totals(side: Ptr) -> [(Ptr, Ptr, bool); 13] {
        let s = side - 1;
        [
            (52, 2296 + 2 * s, true),
            (12, 2056 + 4 * s, false),
            (16, 2128 + 4 * s, false),
            (56, 2144 + 2 * s, true),
            (60, 2148 + 2 * s, true),
            (48, 2152 + 4 * s, false),
            (20, 2160 + 16 * s, false),
            (24, 2164 + 16 * s, false),
            (28, 2168 + 16 * s, false),
            (32, 2172 + 16 * s, false),
            (36, 2280 + 4 * s, false),
            (40, 2288 + 4 * s, false),
            (44, 2136 + 4 * s, false),
        ]
    }

    /// Keeps the totals of side `side` in case the pick being recorded is taken back.
    pub(crate) fn keep_totals(&mut self, side: Ptr) {
        for (at, from, half) in Self::split_totals(side) {
            let v = if half {
                i32::from(self.h(PICKS + from))
            } else {
                self.i(PICKS + from)
            };
            self.set_i(SPLIT + at, v);
        }
    }

    /// Puts the totals kept by [`Self::keep_totals`] back.
    fn restore_totals(&mut self, side: Ptr) {
        for (at, to, half) in Self::split_totals(side) {
            let v = self.i(SPLIT + at);
            if half {
                self.set_h(PICKS + to, v as i16);
            } else {
                self.set_i(PICKS + to, v);
            }
        }
    }

    /// Steps to the next kit of sequence `*seq` that still wants pieces and may be placed,
    /// from place `*at` (0 to start; -1 when the sequence is done): with `*step` 2 the
    /// next place, else the same one again, or its partner when it is half of a split pair.
    /// The kit goes to `*kit`, the first and last angle to try to `*from` and `*to` and
    /// the rotations allowed to `*turns`. Kits of a share count only on the first pass
    /// (`*pass`). A kit whose twin (same name, angles and rotations) earlier in the sequence
    /// wants more pieces is passed over. An order finished since the last step starts the
    /// sequence over.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn next_kit(
        &mut self,
        seq: Ptr,
        at: Ptr,
        from: Ptr,
        to: Ptr,
        turns: Ptr,
        kit: Ptr,
        step: Ptr,
        pass: Ptr,
    ) {
        if self.i(ORDERS + 30012) != 0 {
            self.set_i(ORDERS + 30012, 0);
            self.set_i(at, 0);
            self.set_i(step, 2);
            self.set_i(SPLIT, 0);
        } else if 0 < self.i(at) {
            if self.i(SPLIT) != 0 && self.i(step) == 1 {
                let v = self.i(SPLIT + 4) - 1;
                self.set_i(at, v);
                self.set_i(SPLIT, 0);
                self.set_i(step, 2);
            }
        } else {
            self.set_i(SPLIT, 0);
        }
        let mark = self.mark();
        let order = self.int(0);
        let item = self.int(0);
        let s = Ptr::from(self.h(seq));
        let count = self.i(SEQUENCES - 4 + 4 * s);
        let first = self.i(SEQUENCES + 20 + 4 * s);
        loop {
            if self.i(step) == 2 {
                let v = self.i(at) + 1;
                self.set_i(at, v);
            }
            if self.i(at) < 1 && 0 < count {
                self.set_i(at, 1);
            }
            let p = self.i(at);
            let found = 1 <= p
                && p <= count
                && match self.wanted_kit(seq, first, count, at, turns, kit, step, pass) {
                    Found::Kit(slot, wants) => {
                        let k = 8 * slot;
                        let v = self.i(SEQUENCE_PAGE + 896 + k);
                        self.set_i(from, v);
                        let v = self.i(SEQUENCE_PAGE + 900 + k);
                        self.set_i(to, v);
                        if self.orders_limited() {
                            let v = 4 * self.kit_page(kit);
                            let v = self.i(KITS + 1700 + v);
                            self.set_i(order, v);
                        }
                        if self.i(SPLIT) != 0 {
                            let v = 4 * self.kit_page(kit);
                            if self.i(KITS + 1676 + v) != self.i(SPLIT + 8) {
                                continue;
                            }
                        }
                        if self.twin_before(first, at, from, to, turns, kit, order, item, wants) {
                            self.set_i(step, 2);
                            continue;
                        }
                        true
                    }
                    Found::Split => continue,
                    Found::Nothing => false,
                };
            if found {
                if self.order_allowed(order) {
                    break;
                }
                self.set_i(step, 2);
                continue;
            }
            self.set_i(at, -1);
            if self.i(SPLIT) == 0 {
                break;
            }
            self.undo_split();
            self.set_i(SPLIT, 0);
            let v = self.i(SPLIT + 4);
            self.set_i(at, v);
            self.set_i(step, 2);
        }
        self.release(mark);
    }

    /// Brings record `r` of the sequences in.
    fn sequence_record(&mut self, r: i32) {
        if self.i(SEQUENCES + 60) != r {
            if 0 < self.i(SEQUENCES + 48) {
                self.store_page(UNIT_ITEMS, self.i(SEQUENCES + 60), SEQUENCE_PAGE);
                self.set_i(SEQUENCES + 48, 0);
            }
            self.load_page(UNIT_ITEMS, r, SEQUENCE_PAGE);
            self.set_i(SEQUENCES + 60, r);
        }
    }

    /// The kit at place `*at` of sequence `*seq`.
    pub(crate) fn sequence_kit(&mut self, seq: Ptr, at: Ptr) -> i32 {
        let s = Ptr::from(self.h(seq));
        let first = SEQUENCES + 20 + 4 * s;
        let slot = self.item_page(
            at,
            PER_PAGE,
            SEQUENCE_PAGE,
            SEQUENCES + 60,
            first,
            SEQUENCES + 48,
            UNIT_ITEMS,
            1,
        );
        i32::from(self.h(SEQUENCE_PAGE - 2 + 2 * slot))
    }

    /// From place `*at` on, the first kit that wants at least a stack for every torch and
    /// (while the sheet is empty) does not only fill; its rotations go to `*turns`.
    #[allow(clippy::too_many_arguments)]
    fn wanted_kit(
        &mut self,
        seq: Ptr,
        first: i32,
        count: i32,
        at: Ptr,
        turns: Ptr,
        kit: Ptr,
        step: Ptr,
        pass: Ptr,
    ) -> Found {
        let mut rec = (self.i(at) - 1) / PER_PAGE + first;
        let mut slot = self.i(at) % PER_PAGE;
        if slot < 1 {
            slot = PER_PAGE;
        }
        self.sequence_record(rec);
        self.set_i(SEQUENCES + 72, i32::from(self.h(seq)));
        let half = |e: &Self, slot: i32| i32::from(e.h(SEQUENCE_PAGE - 2 + 2 * slot as Ptr));
        if self.i(step) == 1 {
            self.set_i(kit, half(self, slot));
            let name = self.split_partner(kit);
            self.set_i(SPLIT + 8, name);
            if 0 < name {
                let v = self.i(at);
                self.set_i(SPLIT + 4, v);
                self.set_i(SPLIT, 1);
                self.set_i(step, 2);
                return Found::Split;
            }
        }
        let mark = self.mark();
        let item = self.alloc(4);
        let out = loop {
            let raw = half(self, slot);
            let way = i32::from(self.h(SEQUENCE_PAGE + 224 + 2 * slot as Ptr));
            self.set_i(turns, way.wrapping_abs());
            let k = if way < 0 { -raw } else { raw };
            self.set_i(item, k);
            let wants = if -1 < k || self.i(pass) < 2 {
                self.part_quantity(item)
            } else {
                -1
            };
            let fills = 1001 <= self.h(SEQUENCE_PAGE + 1806 + 2 * slot as Ptr);
            let placed = 0 < self.i(PICKS + 2076 + 4 * self.i(SHEET) as Ptr);
            if self.i(CONSTS + 44).wrapping_mul(self.i(TORCHES + 260)) <= wants
                && (placed || !fills)
            {
                self.set_i(kit, raw);
                if self.i(WIDTH_FILTER) != -1 {
                    break Found::Kit(slot as Ptr, wants);
                }
                let s = 4 * self.kit_page(kit);
                if self.width_in_name(KITS + 1652 + s, 40) <= self.f(KIT_WIDTH) {
                    break Found::Kit(slot as Ptr, wants);
                }
            }
            slot += 1;
            let v = self.i(at) + 1;
            self.set_i(at, v);
            if count < v {
                break Found::Nothing;
            }
            if PER_PAGE < slot {
                rec += 1;
                self.load_page(UNIT_ITEMS, rec, SEQUENCE_PAGE);
                self.set_i(SEQUENCES + 60, rec);
                slot = 1;
            }
        };
        self.release(mark);
        out
    }

    /// Whether a kit before place `*at` is the same part as `*kit`, turned the same way, and
    /// wants more pieces than `wants`.
    #[allow(clippy::too_many_arguments)]
    fn twin_before(
        &mut self,
        first: i32,
        at: Ptr,
        from: Ptr,
        to: Ptr,
        turns: Ptr,
        kit: Ptr,
        order: Ptr,
        item: Ptr,
        wants: i32,
    ) -> bool {
        let tol = self.f(CONSTS + 36);
        let mut rec = first - 1;
        let mut slot = PER_PAGE as Ptr + 1;
        for _ in 1..self.i(at) {
            if (PER_PAGE as Ptr) < slot {
                rec += 1;
                if rec != self.i(SEQUENCES + 60) {
                    self.load_page(UNIT_ITEMS, rec, SEQUENCE_PAGE);
                }
                self.set_i(SEQUENCES + 60, rec);
                slot = 1;
            }
            let mut way = i32::from(self.h(SEQUENCE_PAGE + 224 + 2 * slot));
            let mut k = i32::from(self.h(SEQUENCE_PAGE - 2 + 2 * slot));
            if way < 0 {
                k = -k;
                way = -way;
            }
            self.set_i(item, k);
            let (a, b) = (
                self.f(SEQUENCE_PAGE + 896 + 8 * slot),
                self.f(SEQUENCE_PAGE + 900 + 8 * slot),
            );
            if equal_within(self.f(from), a, tol)
                && equal_within(self.f(to), b, tol)
                && self.i(turns) == way
                && wants < self.part_quantity(item)
            {
                let s = 4 * self.kit_page(kit);
                let name = self.i(KITS + 1676 + s);
                self.set_i(item, k.wrapping_abs());
                let s = 4 * self.kit_page(item);
                let their_order = self.i(KITS + 1700 + s);
                if name == self.i(KITS + 1676 + s)
                    && (!self.orders_limited() || self.i(order) == their_order)
                {
                    return true;
                }
            }
            slot += 1;
        }
        false
    }

    /// Adds the holes of kit `*kit`, just placed as the sheet's last pick, to those waiting;
    /// `*at` is its place in the sequence. With `*fresh` set the list of holes starts over
    /// past the picks' records.
    pub(crate) fn add_holes(&mut self, kit: Ptr, at: Ptr, fresh: Ptr) {
        if self.i(fresh) != 0 {
            let r = self
                .i(PICKS + 2072)
                .max(self.i(PICKS + 2076))
                .max(self.i(PICKS + 2088));
            self.set_i(HOLES + 2052, 0);
            self.set_i(HOLES + 2048, r + 50);
            self.set_i(HOLES + 2056, r + 49);
            self.set_i(HOLES + 2060, 0);
        }
        let s = 2 * self.kit_page(kit);
        let (lo, hi) = (self.h(KITS + 1966 + s), self.h(KITS + 1968 + s));
        let mark = self.mark();
        let part = self.alloc(4);
        for p in lo..hi {
            self.set_i(part, i32::from(p));
            let s = 2 * self.item_page(
                part,
                85,
                PART_PAGE,
                PART_PAGE + 2052,
                PART_PAGE + 2048,
                PART_PAGE + 2056,
                UNIT_ITEMS,
                1,
            );
            let (a, b) = (self.h(PART_PAGE + 1868 + s), self.h(PART_PAGE + 1870 + s));
            for shape in i32::from(a)..i32::from(b) - 1 {
                let n = self.i(HOLES + 2052) + 1;
                self.set_i(HOLES + 2052, n);
                let mut slot = n % HOLES_PER_PAGE;
                if slot < 1 {
                    slot = HOLES_PER_PAGE;
                } else if slot == 1 {
                    if 0 < self.i(HOLES + 2060) {
                        self.store_page(UNIT_COUNTS, self.i(HOLES + 2056), HOLES);
                    }
                    let v = self.i(HOLES + 2056) + 1;
                    self.set_i(HOLES + 2056, v);
                }
                self.set_i(HOLES + 2060, 1);
                let to = HOLES + 2 * (slot as Ptr - 1);
                let v = self.i(PICKS + 2076 + 4 * self.i(SHEET) as Ptr) as i16;
                self.set_h(to, v);
                self.set_h(to + 682, shape as i16);
                let v = self.i(at) as i16;
                self.set_h(to + 1364, v);
            }
        }
        self.release(mark);
    }

    /// Takes the last hole waiting: its shape to `*shape`, the place in the sequence of the
    /// kit it is in to `*at` and the pick to `*pick`. Returns whether there was one.
    pub(crate) fn next_hole(&mut self, shape: Ptr, at: Ptr, pick: Ptr) -> bool {
        let n = self.i(HOLES + 2052);
        if n <= 0 {
            return false;
        }
        let mut slot = n % HOLES_PER_PAGE;
        if slot < 1 {
            slot = HOLES_PER_PAGE;
        }
        let from = HOLES + 2 * (slot as Ptr - 1);
        for (to, k) in [(pick, 0), (shape, 682), (at, 1364)] {
            let v = i32::from(self.h(from + k));
            self.set_i(to, v);
        }
        self.set_i(HOLES + 2052, n - 1);
        if slot == 1 {
            let r = self.i(HOLES + 2056) - 1;
            self.set_i(HOLES + 2056, r);
            self.set_i(HOLES + 2060, 0);
            if 0 < n - 1 {
                self.load_page(UNIT_COUNTS, r, HOLES);
            }
        }
        true
    }

    /// Looks through the sheet's picks for the first order that ran longer than it may; when
    /// there is one the sheet is emptied so the sequence can start over without it.
    /// Returns whether it was.
    pub(crate) fn drop_long_orders(&mut self) -> bool {
        self.set_i(ORDERS + 26004, 0);
        let first = self.i(PICKS + 2068 + 4 * self.i(SHEET) as Ptr);
        self.set_i(ORDERS + 26008, first);
        self.find_long_order();
        if self.i(ORDERS + 26004) <= 0 {
            return false;
        }
        let list = 2 * self.i(NEST_LIST) as Ptr;
        let side = 2 * self.i(SHEET) as Ptr;
        for j in 0..self.i(ORDERS + 26000) as Ptr {
            let v = self.h(ORDERS + 6002 + 8 * j + list);
            self.set_h(ORDERS + 5998 + 8 * j + side, v);
            self.set_h(ORDERS + 26010 + 4 * j + side, 0);
        }
        self.empty_side(side as i32 / 2);
        self.set_i(PICKS + 2092, 0);
        self.restart_quantities();
        true
    }

    /// Marks the orders among the sheet's picks that already stretch over more nests than
    /// allowed and are not finished; the first pick of the last page of them goes to the
    /// orders' note. Such an order on the list's first pick raises the nest limit instead.
    fn find_long_order(&mut self) {
        let side = self.i(SHEET) as Ptr;
        let count = self.i(PICKS + 2076 + 4 * side);
        let first = self.i(PICKS + 2068 + 4 * side);
        let mark = self.mark();
        let kit = self.alloc(4);
        let at = self.alloc(4);
        self.set_i(at, 1);
        self.pick_page(at);
        for n in 1..=count.max(0) {
            self.set_i(at, n);
            let slot = self.pick_page(at);
            let rec = first + (n - 1) / 45 * 2;
            let k = i32::from(self.h(PICKS - 2 + 2 * slot));
            self.set_i(kit, k);
            let s = self.kit_page(kit);
            let share = self.m.b(KITS + 1981 + s) as i8;
            let pair = self.h(KITS + 1954 + 2 * s);
            if share < 0 {
                if 0 < pair {
                    self.set_i(kit, k - 1);
                }
            } else if self.h(KITS + 1750 + 2 * s) < 0 && 0 < pair {
                self.set_i(kit, i32::from(pair));
            }
            let s = self.kit_page(kit);
            let fills = 1001 <= self.h(KITS + 1774 + 2 * s);
            let span = self.i(ORDER_SPAN + if fills { 4 } else { 0 });
            if span == 0 {
                continue;
            }
            let order = self.i(KITS + 1700 + 4 * s);
            let Some(j) =
                (1..=self.i(ORDERS + 26000) as Ptr).find(|&j| self.i(ORDERS - 4 + 4 * j) == order)
            else {
                continue;
            };
            let nests = self.i(PICKS + 2220 + 4 * self.i(NEST_LIST) as Ptr);
            let limit = self.i(NEST_LIMIT);
            let started = ORDERS + 13990 + 8 * j + 2 * side;
            if nests != limit && nests - i32::from(self.h(started)) + 1 < span {
                continue;
            }
            let left = self.h(ORDERS + 5990 + 8 * j + 2 * side);
            if left == 0 || self.h(ORDERS + 3998 + 2 * j) <= left {
                continue;
            }
            if slot == 1 && rec == first && 0 < limit {
                if nests == limit {
                    self.set_i(NEST_LIMIT, limit + 1);
                }
                self.set_h(started, (nests as i16).wrapping_add(1));
                self.set_i(WARNING, 1);
            } else {
                self.set_i(ORDERS + 21996 + 4 * j, 1);
                self.set_i(ORDERS + 26008, rec);
                self.set_i(ORDERS + 26004, slot as i32);
            }
        }
        self.release(mark);
    }
}

/// What a search for the next kit came to.
enum Found {
    /// The kit in this slot of the page, wanting this many pieces.
    Kit(Ptr, i32),
    /// The first half of a split pair: its other half is next.
    Split,
    /// None left.
    Nothing,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two orders, named 5 and 6, of 3 and 4 pieces, with `left` still to place.
    fn orders(left: [i16; 2]) -> Engine {
        let mut e = Engine::new();
        e.set_i(SHEET, 1);
        e.set_i(ORDERS + 26000, 2);
        for (j, (name, wanted)) in (0..).zip([(5, 3), (6, 4)]) {
            e.set_i(ORDERS + 4 * j, name);
            e.set_h(ORDERS + 4000 + 2 * j, wanted);
            e.set_h(ORDERS + 6000 + 8 * j, left[j as usize]);
        }
        e
    }

    fn allowed(e: &mut Engine, name: i32) -> bool {
        let order = e.int(name);
        e.order_allowed(order)
    }

    #[test]
    fn without_limits_any_order_may_be_placed() {
        assert!(allowed(&mut orders([1, 1]), 6));
    }

    #[test]
    fn a_new_order_waits_while_enough_are_open() {
        let mut e = orders([2, 4]);
        e.set_i(OPEN_ORDERS, 1);
        assert!(allowed(&mut e, 5), "already started");
        assert!(!allowed(&mut e, 6), "one is open");
        e.set_i(OPEN_ORDERS, 2);
        assert!(allowed(&mut e, 6));
    }

    #[test]
    fn a_closed_order_is_never_placed() {
        let mut e = orders([2, 4]);
        e.set_i(OPEN_ORDERS, 2);
        e.set_i(ORDERS + 22000, 1);
        assert!(!allowed(&mut e, 5));
    }

    #[test]
    fn holes_come_back_last_first_across_pages() {
        let mut e = Engine::new();
        e.set_i(UNIT_COUNTS, 19);
        for (page, first) in [(7, 0), (8, HOLES_PER_PAGE)] {
            for k in 0..HOLES_PER_PAGE {
                let at = HOLES + 2 * k as Ptr;
                e.set_h(at, 1);
                e.set_h(at + 682, (first + k) as i16);
                e.set_h(at + 1364, 2);
            }
            e.store_page(UNIT_COUNTS, page, HOLES);
        }
        e.set_i(HOLES + 2052, HOLES_PER_PAGE + 2);
        e.set_i(HOLES + 2056, 8);
        let (shape, at, pick) = (e.alloc(4), e.alloc(4), e.alloc(4));
        let mut got = Vec::new();
        while e.next_hole(shape, at, pick) {
            assert_eq!((e.i(pick), e.i(at)), (1, 2));
            got.push(e.i(shape));
        }
        let want: Vec<i32> = (0..HOLES_PER_PAGE + 2).rev().collect();
        assert_eq!(got, want);
        assert_eq!(e.i(HOLES + 2056), 6);
    }

    #[test]
    fn totals_kept_before_a_split_pair_come_back() {
        let mut e = Engine::new();
        for (at, half) in Engine::split_totals(2).map(|(_, at, half)| (at, half)) {
            if half {
                e.set_h(PICKS + at, at as i16);
            } else {
                e.set_i(PICKS + at, at as i32);
            }
        }
        let before = e.clone();
        e.keep_totals(2);
        for (at, half) in Engine::split_totals(2).map(|(_, at, half)| (at, half)) {
            if half {
                e.set_h(PICKS + at, -1);
            } else {
                e.set_i(PICKS + at, -1);
            }
        }
        e.restore_totals(2);
        for at in (2048..2304).step_by(4) {
            assert_eq!(e.i(PICKS + at), before.i(PICKS + at), "{at}");
        }
    }
}
