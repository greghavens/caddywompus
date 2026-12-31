//! Placing one part: trying it at every angle and rotation it may have against the filled
//! region, and recording the position kept as the sheet's next pick.

use super::super::math::sincos_d;
use super::io::PageStep;
use super::layout::{
    CONSTS, CUT_OPTIONS, FIT_EDGE_MODE, FIT_STRICT, FIT_TOUCH_ONLY, GRID_MODE, HOLE, HOLES, KITS,
    LIMIT_ON, NEST_LIST, NEST_OPTIONS, ORDERS, PICK, PICKS, PLATES, POINT_OVERFLOW, QTY_PAGE,
    RUN_SHEET_SIZE, SAVED_STORES, SHAPE_PAGE, SHEET, SHEET_SIZE_ONLY, SPLIT, TORCHES, UNIT_COUNTS,
};
use super::{Engine, Ptr};

/// The gap kept between parts (`f32`), then the gap kept from the sheet edges.
const GAPS: Ptr = NEST_OPTIONS + 8;
/// How far past the outline a hole's cut reaches (`f32`).
const KERF: Ptr = NEST_OPTIONS + 16;
/// The torches' share of the sheet: width and height (`f32`).
const SHARE_SIZE: Ptr = NEST_OPTIONS + 148;
/// The run's angle state, within the saved-stores words: the angle step (+16), the angles
/// tried (+28), pairs left in a run of pairs (+32).
const ANGLES: Ptr = SAVED_STORES;

/// Truncates like the processor: out of range gives the least whole number.
fn trunc(v: f32) -> i32 {
    if (-2_147_483_648.0..2_147_483_648.0).contains(&v) {
        v as i32
    } else {
        i32::MIN
    }
}

impl Engine {
    /// Runs `what` over the picks of the side being filled.
    pub(crate) fn walk_picks(&mut self, what: PageStep) {
        let side = 4 * self.i(SHEET) as Ptr;
        let mark = self.mark();
        let (per, two, n) = (self.int(45), self.int(2), self.int(2048));
        self.for_pages(
            PICKS + 2068 + side,
            PICKS + 2076 + side,
            per,
            PICKS + 2088,
            two,
            UNIT_COUNTS,
            PICKS,
            PICKS + 2092,
            n,
            what,
        );
        self.release(mark);
    }

    /// Whether the kit in slot `s` with `extra` pieces a pick has reached what it may have on
    /// a sheet or a nest, counting the pieces picked.
    fn over_limits(&self, s: Ptr, per: i32) -> bool {
        let more = per.wrapping_mul(self.i(TORCHES + 260));
        [(1930, 128), (1942, 120)].into_iter().any(|(at, picked)| {
            let most = i32::from(self.h(KITS + at + 2 * s));
            0 < most && most < more.wrapping_add(self.i(PICK + picked))
        })
    }

    /// Whether kit `*kit` may have another pick on this sheet; its name (that of the kit it
    /// shares a sheet limit with) goes to the search. `pair_left` is the pieces left of the
    /// kit it is paired with.
    fn within_limits(&mut self, kit: Ptr, pair_left: i32) -> bool {
        let s = self.kit_page(kit);
        let (a, b) = (self.h(KITS + 1930 + 2 * s), self.h(KITS + 1942 + 2 * s));
        if a < 0 || b < 0 {
            return false;
        }
        if a == 0 && b == 0 {
            return true;
        }
        let share = self.m.b(KITS + 1981 + s) as i8;
        let pair = self.h(KITS + 1954 + 2 * s);
        let mut per = 1;
        let mut other = None;
        if share < 0 {
            if 0 < pair {
                per = i32::from(share.wrapping_neg());
                other = Some(self.i(kit) - 1);
            }
        } else if self.h(KITS + 1750 + 2 * s) < 0 && 0 < pair {
            other = Some(i32::from(pair));
        }
        if let Some(k) = other {
            self.set_i(PICK + 64, k);
            let s = self.kit_page(PICK + 64);
            let v = self.i(KITS + 1676 + 4 * s);
            self.set_i(PICK + 144, v);
            if 0 <= share {
                let v = self.i(kit);
                self.set_i(PICK + 64, v);
            }
        }
        self.walk_picks(PageStep::PickTotals);
        let s = self.kit_page(kit);
        let v = self.i(kit);
        self.set_i(PICK + 64, v);
        let v = self.i(KITS + 1676 + 4 * s);
        self.set_i(PICK + 144, v);
        let stack = self.i(CONSTS + 44);
        if 0 < self.h(KITS + 1954 + 2 * s) && pair_left - (stack - 1) * self.i(PICK + 128) < stack {
            return false;
        }
        !self.over_limits(s, per)
    }

    /// The largest side of the boxes of the kit in slot `s`.
    fn kit_reach(&self, s: Ptr) -> f32 {
        let mut most = f32::NEG_INFINITY;
        for k in 0..15 {
            let b = KITS + 120 + 240 * (s - 1) + 16 * k;
            let x = self.f(b) - self.f(b + 8);
            let y = self.f(b + 4) - self.f(b + 12);
            let v = if y <= x { x } else { y };
            if k == 0 || most <= v {
                most = v;
            }
        }
        most
    }

    /// Tries kit `*kit` on plate `*plate` (or, with `*pick` positive, in hole `*plate` of that
    /// pick) at the angles from `*from` to `*to`, a step apart, and the rotations and
    /// mirroring in `*turns`, with fit rule `*rule`; `*hole` is noted with the pick and
    /// `*region` names the filled region. The best position that keeps clear of the
    /// other picks is recorded as a pick. Returns whether there was one.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn place_kit(
        &mut self,
        rule: Ptr,
        from: Ptr,
        to: Ptr,
        turns: Ptr,
        kit: Ptr,
        pick: Ptr,
        hole: Ptr,
        plate: Ptr,
        region: Ptr,
    ) -> i32 {
        let side = 4 * self.i(SHEET) as Ptr;
        let v = i32::from(self.h(rule));
        self.set_i(PICK + 44, v);
        let v = self.i(TORCHES + 260);
        self.set_i(PICK + 88, v);
        self.set_f(PICK + 80, 0.0);
        for (at, p) in [(56, hole), (60, pick), (64, kit)] {
            let v = self.i(p);
            self.set_i(PICK + at, v);
        }
        let v = self.i(plate);
        self.set_i(TORCHES + 268, v);
        let s = self.kit_page(kit);
        let step = self.f(KITS + 1604 + 4 * s);
        let v = self.i(KITS + 1676 + 4 * s);
        self.set_i(PICK + 144, v);
        let mark = self.mark();
        let name = self.alloc(40);
        self.pool_string(PICK + 144, name, 40);
        let coupon = self.text(name, 40).to_ascii_uppercase().trim_ascii_end() == b"COUPON";
        self.release(mark);
        self.set_i(FIT_STRICT, 0);
        if self.i(PICKS + 2076 + side) == 0 {
            self.set_i(FIT_TOUCH_ONLY, 0);
        }
        if 1000 < self.h(KITS + 1774 + 2 * s) && 5 < self.m.b(KITS + 1981 + s) as i8 && coupon {
            self.set_i(FIT_STRICT, 1);
        }
        let pair = i32::from(self.h(KITS + 1954 + 2 * s));
        let mut pair_left = 0;
        if 0 < pair {
            let mark = self.mark();
            let p = self.int(pair);
            let q = self.qty_page(p);
            pair_left = i32::from(self.h(QTY_PAGE - 2 + 2 * q));
            self.release(mark);
        }
        if !self.within_limits(kit, pair_left) {
            return 0;
        }
        let s = self.kit_page(kit);
        if 0 < self.m.b(KITS + 1987 + s) as i8 {
            self.mark_name(PICK + 144);
        }
        let known = step == self.f(ANGLES + 16);
        if !known {
            self.set_i(ANGLES + 4, 0);
            self.set_i(ANGLES + 32, 0);
            self.set_f(ANGLES + 16, step);
        }
        if !known || self.i(ANGLES + 28) == 0 {
            let n = trunc((self.f(to) - self.f(from)) / step);
            self.set_i(ANGLES + 28, if 0 < n { n + 1 } else { 1 });
        }
        let wanted = self.part_quantity(kit);
        let mark = self.mark();
        let many = self.int(i32::from(1 < wanted && self.i(LIMIT_ON) == 0));
        let in_hole = self.int(i32::from(0 < self.i(pick)));
        let named = self.int(1);
        let done = self.room_for(s, plate, in_hole, named);
        let out = if done {
            self.search_angles(
                from, to, turns, kit, pick, plate, region, s, step, in_hole, named, many,
            )
        } else {
            0
        };
        self.release(mark);
        out
    }

    /// Whether the area left on plate `*plate` (or in the hole, with `*in_hole` set) holds the
    /// kit in slot `s`; `*named` tells whether the plate is an offcut. The kit's figures go
    /// to the search. An empty sheet's nest box becomes the sheet.
    fn room_for(&mut self, s: Ptr, plate: Ptr, in_hole: Ptr, named: Ptr) -> bool {
        let side = 4 * self.i(SHEET) as Ptr;
        let (part, edge) = (self.f(GAPS), self.f(GAPS + 4));
        let area;
        let used;
        if self.i(in_hole) == 0 {
            let v = i32::from(self.plate_named(plate));
            self.set_i(named, v);
            let p = 4 * self.plate_page(plate);
            area = if self.i(TORCHES + 260) < 2
                && [RUN_SHEET_SIZE, SHEET_SIZE_ONLY]
                    .iter()
                    .all(|&at| self.i(at) == 0)
            {
                self.f(PLATES - 4 + p) - (edge + part) * self.f(PLATES + 92 + p)
            } else {
                let (w, h) = (self.f(SHARE_SIZE), self.f(SHARE_SIZE + 4));
                w * h - (edge + part) * (w + h)
            };
            if self.i(PICKS + 2076 + side) < 1 {
                let bx = PICKS + 2144 + 4 * side;
                let (x, y) = (self.f(PLATES + 1244 + p), self.f(PLATES + 1340 + p));
                let v = x + self.f(PLATES + 188 + p);
                self.set_f(bx, v);
                let v = y + self.f(PLATES + 284 + p);
                self.set_f(bx + 4, v);
                self.set_f(bx + 8, x);
                self.set_f(bx + 12, y);
            }
            used = PICKS + 2132 + side;
        } else {
            let p = 4 * self.item_page(
                plate,
                85,
                SHAPE_PAGE,
                SHAPE_PAGE + 2052,
                SHAPE_PAGE + 2048,
                SHAPE_PAGE + 2056,
                UNIT_COUNTS,
                1,
            );
            let k = self.f(KERF);
            area = (self.f(SHAPE_PAGE - 4 + p).abs() - self.f(SHAPE_PAGE + 336 + p) * part * 0.5)
                - k * k * self.f(CONSTS + 24);
            used = HOLE;
        }
        let k = 4 * (s - 1);
        let v = self.f(KITS + 72 + k);
        self.set_f(PICK + 140, v);
        if area < v + self.f(used) {
            return false;
        }
        let v = self.i(KITS + k);
        self.set_i(PICK + 112, v);
        let v = self.f(KITS + 24 + k) + self.f(KITS + 48 + k);
        self.set_f(PICK + 116, v);
        let half = k / 2;
        let v = self
            .h(KITS + 1824 + half)
            .wrapping_add(self.h(KITS + 1812 + half));
        self.set_i(PICK + 120, i32::from(v));
        let v = i32::from(self.h(KITS + 1800 + half));
        self.set_i(PICK + 124, v);
        let v = i32::from(self.h(KITS + 1824 + half));
        self.set_i(PICK + 128, v);
        let v = self.f(KITS + 1836 + k);
        self.set_f(PICK + 132, v);
        let v = self.f(KITS + 1860 + k);
        self.set_f(PICK + 136, v);
        true
    }

    /// The search of [`Self::place_kit`] over angles, tiles, rotations and mirroring.
    #[allow(clippy::too_many_arguments)]
    fn search_angles(
        &mut self,
        from: Ptr,
        to: Ptr,
        turns: Ptr,
        kit: Ptr,
        pick: Ptr,
        plate: Ptr,
        region: Ptr,
        s: Ptr,
        step: f32,
        in_hole: Ptr,
        named: Ptr,
        many: Ptr,
    ) -> i32 {
        let side = 4 * self.i(SHEET) as Ptr;
        let reach = self.kit_reach(s);
        let bx = PICKS + 2144 + 4 * side;
        let (x1, y1, x0, y0) = (self.f(bx), self.f(bx + 4), self.f(bx + 8), self.f(bx + 12));
        let (mut nx, mut ny) = (1, 1);
        if 1 <= self.i(PICKS + 2076 + side) && self.i(LIMIT_ON) != 0 {
            let two = reach + reach;
            nx = trunc(((two + x1) - x0) / two);
            ny = trunc(((two + y1) - y0) / two);
        }
        let (fx, fy) = (nx as f32, ny as f32);
        self.set_f(PICK + 84, 1e9);
        let v = self.f(from);
        self.set_f(PICK + 68, v);
        let paired = self.i(CUT_OPTIONS) / 4 % 2 == 1
            && self.i(TORCHES + 260) == 1
            && self.i(NEST_OPTIONS + 72) < 7;
        let tries = self.int(0);
        let mut found = false;
        loop {
            let v = self.i(turns);
            self.set_i(PICK + 52, v);
            let v = self.i(tries) + 1;
            self.set_i(tries, v);
            let a = f64::from(self.f(PICK + 68) / 180.0) * self.m.d(CONSTS);
            let (sn, cs) = sincos_d(a);
            let (sn, cs) = (sn as f32, cs as f32);
            let (cx, cy) = (self.f(PICK + 132), self.f(PICK + 136));
            self.set_f(PICK + 104, cx * cs - cy * sn);
            self.set_f(PICK + 108, cx * sn + cy * cs);
            let v = self.f(bx + 8) - reach;
            self.set_f(PICKS + 2308, v);
            for _ in 0..nx {
                let v = self.f(bx + 12) - reach;
                self.set_f(PICKS + 2312, v);
                let v = ((x1 - x0) + (fx + 1.0) * reach) / fx + self.f(PICKS + 2308);
                self.set_f(PICKS + 2300, v);
                for _ in 0..ny {
                    let v = ((y1 - y0) + (fy + 1.0) * reach) / fy + self.f(PICKS + 2312);
                    self.set_f(PICKS + 2304, v);
                    self.place_part_shapes(
                        PICK + 68,
                        turns,
                        kit,
                        PICK + 144,
                        plate,
                        region,
                        pick,
                        in_hole,
                        tries,
                        many,
                    );
                    if self.i(POINT_OVERFLOW) != 0 {
                        return 0;
                    }
                    if paired && self.i(in_hole) == 0 {
                        self.fail("parts cut in pairs".into());
                        return 0;
                    }
                    self.set_i(ANGLES + 32, 0);
                    found = self.search_turns(turns, in_hole, named, found);
                    let v = self.f(PICKS + 2304) - reach;
                    self.set_f(PICKS + 2312, v);
                }
                let v = self.f(PICKS + 2300) - reach;
                self.set_f(PICKS + 2308, v);
            }
            let v = step + self.f(PICK + 68);
            self.set_f(PICK + 68, v);
            if !(v <= self.f(to)) {
                break;
            }
        }
        if found {
            if paired {
                self.fail("parts cut in pairs".into());
            }
            let first = self.int(1);
            self.record_pick(first, in_hole, named);
        }
        if self.i(FIT_STRICT) != 0 {
            let v = self.i(FIT_TOUCH_ONLY) | i32::from(found);
            self.set_i(FIT_TOUCH_ONLY, v);
        }
        i32::from(found)
    }

    /// Tries the quarter turns in `*turns` (bits 0 to 3) against the filled region, then
    /// mirrored when any higher bit is set, keeping the best position clear of the other
    /// picks. Returns `found`, or whether the last better position was clear.
    fn search_turns(&mut self, turns: Ptr, in_hole: Ptr, named: Ptr, mut found: bool) -> bool {
        self.set_i(PICK + 52, 0);
        let mut mirrored = false;
        loop {
            for quarter in 0..4 {
                if self.i(turns) >> quarter & 1 != 0 {
                    let v = self.i(PICK + 52) + 1;
                    self.set_i(PICK + 52, v);
                    let v = self.pick_best_position(named, in_hole);
                    self.set_i(PICK + 48, v);
                    if v != 0 {
                        let better = self.f(PICK) < self.f(PICK + 84);
                        found |= !better || self.keep_position(quarter, mirrored);
                    }
                }
                let b: Vec<f32> = (0..4).map(|k| self.f(PICK + 28 + 4 * k)).collect();
                let (cx, cy) = (self.f(PICK + 104), self.f(PICK + 108));
                let (b, cx, cy) = if mirrored {
                    ([b[1], -b[2], b[3], -b[0]], cy, -cx)
                } else {
                    ([-b[3], b[0], -b[1], b[2]], -cy, cx)
                };
                for (k, v) in (0..).zip(b) {
                    self.set_f(PICK + 28 + 4 * k, v);
                }
                self.set_f(PICK + 104, cx);
                self.set_f(PICK + 108, cy);
            }
            if !mirrored && self.i(turns) <= 15 {
                return found;
            }
            let (x1, x0) = (self.f(PICK + 28), self.f(PICK + 36));
            self.set_f(PICK + 28, -x0);
            self.set_f(PICK + 36, -x1);
            let v = -self.f(PICK + 104);
            self.set_f(PICK + 104, v);
            if mirrored {
                return found;
            }
            mirrored = true;
        }
    }

    /// Keeps the position just found if the part there is clear of the other picks.
    fn keep_position(&mut self, quarter: i32, mirrored: bool) -> bool {
        let v = quarter as f32 * 90.0 + self.f(PICK + 68);
        self.set_f(PICK + 152, v);
        self.set_f(ANGLES + 36, 1.0);
        self.set_i(PICK + 148, i32::from(mirrored));
        if self.f(CONSTS + 36) < self.f(GAPS) {
            self.walk_picks(PageStep::Clearance);
        }
        if self.i(PICK + 48) == 0 {
            return false;
        }
        for (to, at) in [(84, 0), (92, 152), (72, 4), (76, 8), (96, 104), (100, 108)] {
            let v = self.i(PICK + at);
            self.set_i(PICK + to, v);
        }
        for k in 0..4 {
            let v = self.i(PICK + 28 + 4 * k);
            self.set_i(PICK + 12 + 4 * k, v);
        }
        let n = self.i(PICK + 88).wrapping_abs();
        self.set_i(PICK + 88, if mirrored { n.wrapping_neg() } else { n });
        true
    }

    /// Counts the pieces of the position kept: the order they are for, the sheet's pieces and
    /// the quantity still wanted. A share counts for the kit before, a split pair for the
    /// other half.
    fn count_pieces(&mut self) {
        let side = self.i(SHEET) as Ptr;
        let pieces = self.i(PICK + 88);
        let all = pieces.wrapping_abs();
        let mark = self.mark();
        let v = self.i(PICK + 64);
        let kit = self.int(v);
        let s = self.kit_page(kit);
        let share = self.m.b(KITS + 1981 + s) as i8;
        let pair = self.h(KITS + 1954 + 2 * s);
        let mut times = 1;
        if share < 0 {
            if 0 < pair {
                times = i32::from(share.wrapping_neg());
                self.set_i(kit, v - 1);
            }
        } else if self.h(KITS + 1750 + 2 * s) < 0 && 0 < pair {
            times = -1;
            self.set_i(kit, i32::from(pair));
        }
        let split = self.i(SPLIT) != 0;
        if self.orders_limited() {
            let s = self.kit_page(kit);
            let order = self.i(KITS + 1700 + 4 * s);
            let stack = self.i(CONSTS + 44);
            let hit =
                (1..=self.i(ORDERS + 26000) as Ptr).find(|&j| self.i(ORDERS - 4 + 4 * j) == order);
            if let Some(j) = hit {
                if 1 <= times || split {
                    let n = times.wrapping_mul(pieces).wrapping_abs();
                    let d = (n as i16).wrapping_mul(stack as i16);
                    let at = ORDERS + 5990 + 8 * j + 2 * side;
                    let left = self.h(at).wrapping_sub(d);
                    self.set_h(at, left);
                    if 0 < n.wrapping_mul(stack) && left == 0 {
                        self.set_i(ORDERS + 30012, 1);
                    }
                    let at = ORDERS + 26006 + 4 * j + 2 * side;
                    let v = self.h(at).wrapping_add(d);
                    self.set_h(at, v);
                    let at = ORDERS + 13990 + 8 * j + 2 * side;
                    if self.h(at) == 0 {
                        let v = self.i(PICKS + 2220 + 4 * self.i(NEST_LIST) as Ptr) as i16;
                        self.set_h(at, v);
                    }
                }
            }
        }
        let total = QTY_PAGE + 2064 + 4 * side;
        let take = |e: &mut Self, n: i16| {
            let q = QTY_PAGE - 2 + 2 * e.qty_page(kit);
            let v = e.h(q).wrapping_sub(n);
            e.set_h(q, v);
            let v = e.i(QTY_PAGE + 2096) + 1;
            e.set_i(QTY_PAGE + 2096, v);
        };
        if times < 0 {
            if split {
                let v = self.i(total) - all;
                self.set_i(total, v);
                take(self, all as i16);
            }
            self.set_i(kit, v);
        } else {
            let v = self.i(total) - all * times;
            self.set_i(total, v);
        }
        take(self, (all as i16).wrapping_mul(times as i16));
        self.release(mark);
    }

    /// Records the position kept as the side's next pick (`*first` set, then cleared: another
    /// pick rather than the same one again), with its figures added to the side's totals:
    /// area, cut length, pieces, the box around the nest and its middle. With `*in_hole`
    /// set the box and middle are the hole's. On an offcut (`*offcut`) the box starts at
    /// the corner nested from.
    pub(crate) fn record_pick(&mut self, first: Ptr, in_hole: Ptr, offcut: Ptr) {
        self.count_pieces();
        let side = self.i(SHEET) as Ptr;
        let count = PICKS + 2076 + 4 * side;
        let tol = self.f(CONSTS + 36);
        if self.i(first) != 0 {
            let v = self.i(count) + 1;
            self.set_i(count, v);
            self.set_i(first, 0);
        }
        if tol < self.f(PICK + 80) && self.i(PICK + 88) == 1 {
            let mark = self.mark();
            let before = self.int(self.i(count) - 1);
            let s = 4 * self.pick_page(before);
            self.release(mark);
            if self.f(PICK + 76) < self.f(PICKS + 1076 + s) && self.f(PICKS + 1436 + s) < tol {
                let v = self.f(PICK + 80);
                self.set_f(PICKS + 1436 + s, v);
                self.set_i(PICKS + 2092, 1);
                self.set_f(PICK + 80, 0.0);
            }
        }
        let s = self.pick_page(count);
        if self.i(GRID_MODE) != 0 && self.i(count) < 2 {
            let v = i32::from(tol < self.f(PICK + 92).abs());
            self.set_i(GRID_MODE + 120, v);
        }
        for (at, from) in [(-2, 64), (88, 88), (1618, 56), (1708, 60)] {
            let v = self.i(PICK + from) as i16;
            self.set_h(PICKS + at + 2 * s, v);
        }
        for (at, from) in [(896, 72), (1076, 76), (1256, 92), (1436, 80)] {
            let v = self.i(PICK + from);
            self.set_i(PICKS + at + 4 * s, v);
        }
        for k in 0..4 {
            let v = self.i(PICK + 12 + 4 * k);
            self.set_i(PICKS + 164 + 16 * s + 4 * k, v);
        }
        self.set_i(PICKS + 2092, 1);
        let all = self.i(PICK + 88).wrapping_abs();
        let (n, n16) = (all as f32, all as i16);
        let at = side - 1;
        let torches = self.i(TORCHES + 260);
        let stack = self.i(CONSTS + 44);
        let (x, y) = (self.f(PICK + 72), self.f(PICK + 76));
        let b: Vec<f32> = (0..4).map(|k| self.f(PICK + 12 + 4 * k)).collect();
        let bx = PICKS + 2160 + 16 * at;
        let around = [b[0] + x, b[1] + y, b[2] + x, b[3] + y];
        // The box `o` widened by `p`; a tie or an unordered pair keeps `p`'s value or `o`'s as
        // the comparison falls.
        let widen = |p: [f32; 4], o: [f32; 4]| -> [f32; 4] {
            [
                if p[0] <= o[0] { o[0] } else { p[0] },
                if p[1] <= o[1] { o[1] } else { p[1] },
                if o[2] <= p[2] { o[2] } else { p[2] },
                if o[3] <= p[3] { o[3] } else { p[3] },
            ]
        };
        let pieces = |e: &Self, k: Ptr| (e.i(PICK + k) as i16).wrapping_mul(n16);
        let twice = if 0 < self.i(PICK + 128) { n + n } else { n };
        let edge = (((b[0] - b[2]) + b[1]) - b[3]) * twice;
        let (cx, cy) = (self.f(PICK + 96), self.f(PICK + 100));
        let area = self.f(PICK + 140);
        if self.i(count) == 1 {
            self.set_h(
                PICKS + 2296 + 2 * at,
                (torches as i16).wrapping_mul(stack as i16),
            );
            let v = self.i(PICK + 112);
            self.set_i(PICKS + 2056 + 4 * at, v);
            let v = n * self.f(PICK + 116);
            self.set_f(PICKS + 2128 + 4 * at, v);
            self.set_f(PICKS + 2136 + 4 * at, area);
            let v = pieces(self, 120);
            self.set_h(PICKS + 2144 + 2 * at, v);
            let v = pieces(self, 124);
            self.set_h(PICKS + 2148 + 2 * at, v);
            self.set_f(PICKS + 2152 + 4 * at, edge);
            let box_now = if self.i(offcut) == 0 {
                around
            } else {
                self.box_from_corner(bx, around)
            };
            for (k, v) in (0..).zip(box_now) {
                self.set_f(bx + 4 * k, v);
            }
            self.set_f(PICKS + 2280 + 4 * at, cx + x);
            self.set_f(PICKS + 2288 + 4 * at, cy + y);
            return;
        }
        self.keep_totals(side);
        if self.i(SPLIT + 52) < stack * torches {
            self.set_h(
                PICKS + 2296 + 2 * at,
                (torches as i16).wrapping_mul(stack as i16),
            );
        }
        let v = self.f(PICKS + 2056 + 4 * at) + self.f(PICK + 112);
        self.set_f(PICKS + 2056 + 4 * at, v);
        let v = n * self.f(PICK + 116) + self.f(PICKS + 2128 + 4 * at);
        self.set_f(PICKS + 2128 + 4 * at, v);
        let read4 =
            |e: &Self, p: Ptr| -> [f32; 4] { [e.f(p), e.f(p + 4), e.f(p + 8), e.f(p + 12)] };
        if self.i(in_hole) == 0 {
            let w = widen(around, read4(self, bx));
            for (k, v) in (0..).zip(w) {
                self.set_f(bx + 4 * k, v);
            }
            let (mx, my) = (PICKS + 2280 + 4 * at, PICKS + 2288 + 4 * at);
            let before = self.f(PICKS + 2136 + 4 * at);
            let vx = (x + cx) * area + self.f(mx) * before;
            let vy = (y + cy) * area + self.f(my) * before;
            let total = before + area;
            self.set_f(PICKS + 2136 + 4 * at, total);
            let d = tol < total;
            self.set_f(mx, if d { vx / total } else { vx });
            self.set_f(my, if d { vy / total } else { vy });
        } else {
            let before = self.f(HOLE);
            let hb = HOLES + 2068;
            let w = if before < tol {
                self.box_from_corner(hb, around)
            } else {
                widen(around, read4(self, hb))
            };
            for (k, v) in (0..).zip(w) {
                self.set_f(hb + 4 * k, v);
            }
            let vx = (cx + x) * area + before * self.f(HOLES + 2084);
            let vy = (cy + y) * area + before * self.f(HOLES + 2088);
            let total = before + area;
            self.set_f(HOLE, total);
            let d = tol < total;
            self.set_f(HOLES + 2084, if d { vx / total } else { vx });
            self.set_f(HOLES + 2088, if d { vy / total } else { vy });
        }
        for (to, k) in [(2144, 120), (2148, 124)] {
            let v = self.h(PICKS + to + 2 * at).wrapping_add(pieces(self, k));
            self.set_h(PICKS + to + 2 * at, v);
        }
        let v = edge + self.f(PICKS + 2152 + 4 * at);
        self.set_f(PICKS + 2152 + 4 * at, v);
    }

    /// Box `p` stretched to the corner nested from of the box at `bx`.
    fn box_from_corner(&mut self, bx: Ptr, p: [f32; 4]) -> [f32; 4] {
        let mark = self.mark();
        let (px, py) = (self.alloc(4), self.alloc(4));
        self.box_corner(FIT_EDGE_MODE, bx, px, py);
        let (cx, cy) = (self.f(px), self.f(py));
        self.release(mark);
        [
            if p[0] <= cx { cx } else { p[0] },
            if p[1] <= cy { cy } else { p[1] },
            if cx <= p[2] { cx } else { p[2] },
            if cy <= p[3] { cy } else { p[3] },
        ]
    }

    /// Tries to fill the holes waiting, last one first: for each, from the place in sequence
    /// `*seq` of the kit the hole is in, the kits that follow, as long as each fits, with
    /// rule `*rule`. The holes of the parts placed join the list.
    pub(crate) fn fill_holes(&mut self, seq: Ptr, rule: Ptr, pass: Ptr) {
        let mark = self.mark();
        let shape = self.alloc(4);
        let at = self.alloc(4);
        let pick = self.alloc(4);
        let step = self.alloc(4);
        let from = self.alloc(4);
        let to = self.alloc(4);
        let turns = self.alloc(4);
        let kit = self.alloc(4);
        let region = self.alloc(4);
        let zero = self.int(0);
        loop {
            self.set_i(ANGLES + 24, 0);
            if !self.next_hole(shape, at, pick) {
                break;
            }
            self.set_i(step, 2);
            self.set_f(HOLE, 0.0);
            self.set_f(HOLES + 2084, 0.0);
            self.set_f(HOLES + 2088, 0.0);
            let bx = PICKS + 2144 + 16 * self.i(SHEET) as Ptr;
            for k in 0..4 {
                let v = self.i(bx + 4 * k);
                self.set_i(HOLES + 2068 + 4 * k, v);
            }
            let v = self.sequence_kit(seq, at);
            self.set_i(kit, v);
            let s = self.kit_page(kit);
            let v = self.i(KITS + 1676 + 4 * s);
            self.set_i(region, v);
            if 0 < self.m.b(KITS + 1987 + s) as i8 {
                self.mark_name(region);
            }
            loop {
                self.next_kit(seq, at, from, to, turns, kit, step, pass);
                if self.i(at) <= 0 {
                    break;
                }
                self.note_kit(from, to, turns, kit);
                let placed = self.place_kit(rule, from, to, turns, kit, pick, shape, shape, region);
                self.set_i(step, 2);
                if placed != 0 {
                    self.add_holes(kit, at, zero);
                    self.set_i(step, 1);
                }
            }
        }
        self.release(mark);
    }

    /// Notes the kit, angles and rotations tried next; when any differs from before, what was
    /// remembered of the last kit is dropped. Returns whether any did.
    pub(crate) fn note_kit(&mut self, from: Ptr, to: Ptr, turns: Ptr, kit: Ptr) -> bool {
        let same = self.i(kit) == self.i(ANGLES + 24)
            && self.i(turns) == self.i(ANGLES + 20)
            && self.f(from) == self.f(ANGLES + 8)
            && self.f(to) == self.f(ANGLES + 12);
        if same {
            return false;
        }
        self.set_i(ANGLES + 32, 0);
        self.set_i(ANGLES + 4, 0);
        for (at, p) in [(20, turns), (12, to), (8, from), (24, kit)] {
            let v = self.i(p);
            self.set_i(ANGLES + at, v);
        }
        self.set_i(ANGLES + 28, 0);
        true
    }
}
