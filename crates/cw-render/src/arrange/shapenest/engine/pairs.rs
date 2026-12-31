//! Where a part may not stand: the region swept by one part about another, about every
//! part already on a sheet, and about the sheet's edge.

use super::super::math::sincos_d;
use super::build::Outline;
use super::inter::equal_within;
use super::io::PageStep;
use super::layout::{
    ADDED_AGAIN, ADDED_LAST, BY_BOX, CLIP_TURN, CONSTS, CUT_OPTIONS, FIXED_POINTS, GRID_MODE, KITS,
    LAST_PAIR, LIMIT_BOX, LIMIT_ON, MOVING_POINTS, NEST_OPTIONS, PART_PAGE, PICK, PICKS, PLATES,
    POINT_OVERFLOW, ROTATION, SAVED_STORES, SHAPE_PAGE, SHEET, SHEET_PLACED, TORCHES, UNION_LAST,
    UNIT_COUNTS, UNIT_ITEMS,
};
use super::merge::Store;
use super::region::{
    group_box, group_count, group_first, group_last, point_count, shape_count, shape_dirty,
    sub_dirty,
};
use super::untangle::store_flag;
use super::{Engine, Ptr};

/// The most points an outline may have.
const MOST_POINTS: i32 = 28589;
/// How near two angles count as one, in degrees.
const TURN_TOL: f32 = 0.001;
/// Characters a part name is compared by.
const NAME: i32 = 20;

/// A part as it is placed: its turn in degrees, place and mirror flag, and its name's
/// string number.
#[derive(Clone, Copy)]
pub(crate) struct Placed {
    pub(crate) turn: Ptr,
    pub(crate) x: Ptr,
    pub(crate) y: Ptr,
    pub(crate) mirror: Ptr,
    pub(crate) name: Ptr,
}

/// A shape's points: first, last, lead and tail.
#[derive(Clone, Copy)]
struct Run {
    first: Ptr,
    last: Ptr,
    lead: Ptr,
    tail: Ptr,
}

impl Engine {
    /// The name string `*idx` is compared by, into the 20 bytes at `to`: the string when
    /// it fits, else its last characters with the string's number written over the front.
    fn short_name(&mut self, idx: Ptr, to: Ptr) {
        self.pool_string(idx, to, NAME);
        let k = self.i(idx);
        let ends = super::layout::STRING_ENDS + 4 * k as Ptr;
        if k < 1 || self.i(ends) - self.i(ends - 4) > NAME {
            for (j, c) in k.to_string().bytes().enumerate().take(NAME as usize) {
                self.m.set_b(to + j as Ptr, c);
            }
        }
    }

    /// Brings the page of kits holding `*pos` in; returns its slot.
    fn kit_slot(&mut self, pos: Ptr) -> Ptr {
        self.open_page(pos, KITS, UNIT_ITEMS, 6, 1, [0x804, 0x800, 0x808])
    }

    /// Brings the page of the current sheet's picks holding pick `*pos` in; returns its
    /// slot.
    fn pick_slot(&mut self, pos: Ptr) -> Ptr {
        let base = 0x814 + 4 * self.i(SHEET) as Ptr;
        self.open_page(pos, PICKS, UNIT_COUNTS, 45, 2, [0x828, base, 0x82c])
    }

    /// Brings the page of `buf` holding `*pos` in (`per` to a page, pages `stride` records
    /// apart); `words` are the offsets of the record held, the first record and the
    /// changed flag. Returns the item's slot.
    fn open_page(
        &mut self,
        pos: Ptr,
        buf: Ptr,
        unit: Ptr,
        per: i32,
        stride: i32,
        words: [Ptr; 3],
    ) -> Ptr {
        let mark = self.mark();
        let rec = self.alloc(4);
        let slot = self.alloc(4);
        let per = self.int(per);
        let n = self.int(2048);
        let stride = self.int(stride);
        let [cur, base, dirty] = words.map(|w| buf + w);
        self.page_to(pos, rec, slot, cur, base, dirty, unit, per, n, buf, stride);
        let k = self.i(slot) as Ptr;
        self.release(mark);
        k
    }

    /// The first and last of the entries a page's `i16` list at `list` gives slot `k`.
    fn item_range(&self, list: Ptr, k: Ptr) -> (i32, i32) {
        let at = |j: Ptr| i32::from(self.h(list + 2 * j));
        (at(k), at(k + 1) - 1)
    }

    /// The shape of item `*item`.
    fn item_shape(&mut self, item: Ptr) -> i32 {
        let k = self.open_page(item, PART_PAGE, UNIT_ITEMS, 85, 1, [0x804, 0x800, 0x808]);
        i32::from(self.h(PART_PAGE + 0x74e + 2 * k)) - 1
    }

    /// Sets `run` to the points of shape `*shape`.
    fn shape_run(&mut self, shape: Ptr, run: Run) {
        let k = self.open_page(shape, SHAPE_PAGE, UNIT_COUNTS, 85, 1, [0x804, 0x800, 0x808]);
        let first = self.i(SHAPE_PAGE + 0x6a0 + 4 * k);
        self.set_i(run.first, first);
        let v = i32::from(self.h(SHAPE_PAGE + 0x2a6 + 2 * k)) + first;
        self.set_i(run.lead, v);
        let v = i32::from(self.h(SHAPE_PAGE + 0x350 + 2 * k)) + first;
        self.set_i(run.tail, v);
        let v = self.i(SHAPE_PAGE + 0x6a4 + 4 * k) - 1;
        self.set_i(run.last, v);
    }

    /// Loads the next contour of `run`, placed as `at`, to `points` (count `n`).
    fn load_placed(&mut self, run: Run, at: Placed, points: [Ptr; 6], n: Ptr) {
        let r = f64::from(self.f(at.turn) / 180.0) * self.m.d(CONSTS);
        let (sin, cos) = sincos_d(r);
        self.m.set_d(ROTATION + 16, sin);
        self.m.set_d(ROTATION + 8, cos);
        let mark = self.mark();
        let max = self.int(MOST_POINTS);
        let one = self.int(1);
        let [xs, ys, ux, uy, len, kinds] = points;
        self.load_shape_points(
            run.first, run.last, run.lead, run.tail, at.x, at.y, xs, ys, kinds, ux, uy, len, n,
            max, at.mirror, one,
        );
        self.release(mark);
    }

    /// Adds to store `*b` where part `with` (kit `*kit`) may not stand for `fixed`: what
    /// `*of` is of kind `*kind` (2 or above a part of a kit list, 1 a plate, 0 and below a
    /// kit's part; 0 for none). `*mode` holds the sides wanted.
    ///
    /// A plate's or a named pair's region is taken from the saved ones when it is there
    /// and saved when it is not. Otherwise each contour of the fixed part is swept by each
    /// of the moving part's, kept `NEST_OPTIONS`' gap apart; points loaded for the last
    /// pair are used again when nothing has changed. For store 2 the sweeps after the
    /// first go through store 4 and are merged in. Without a fixed part only the moving
    /// part's box is worked out.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn pair_region(
        &mut self,
        fixed: Placed,
        with: Placed,
        kind: Ptr,
        of: Ptr,
        kit: Ptr,
        mode: Ptr,
        b: Ptr,
    ) {
        let mark = self.mark();
        self.sweep_pair(fixed, with, kind, of, kit, mode, b);
        self.release(mark);
    }

    #[allow(clippy::too_many_arguments)]
    fn sweep_pair(
        &mut self,
        fixed: Placed,
        with: Placed,
        kind: Ptr,
        of: Ptr,
        kit: Ptr,
        mode: Ptr,
        b: Ptr,
    ) {
        let last = |k: Ptr| LAST_PAIR + k;
        let tol = self.f(CONSTS + 0x24);
        let same = |e: &Self, k: Ptr, p: Ptr, t: f32| equal_within(e.f(last(k)), e.f(p), t);
        let fixed_name = self.alloc(24);
        let with_name = self.alloc(24);
        self.short_name(fixed.name, fixed_name);
        self.short_name(with.name, with_name);
        let side = self.alloc(4);
        let what = self.i(kind);
        let part = self.i(of);
        let held = if what == 1 {
            self.load_saved_outline(kit, with.turn, mode, b)
        } else if part != 0 {
            self.set_h(side, if what == 2 { part as i16 } else { 0 });
            let found = self.has_part_turns(
                with_name,
                with.turn,
                with.mirror,
                fixed_name,
                fixed.turn,
                fixed.mirror,
                side,
                mode,
                NAME,
                NAME,
            );
            if found {
                self.restore_part_turns(
                    with_name,
                    with.turn,
                    with.mirror,
                    with.x,
                    with.y,
                    fixed_name,
                    fixed.turn,
                    fixed.mirror,
                    side,
                    fixed.x,
                    fixed.y,
                    mode,
                    b,
                    NAME,
                    NAME,
                );
            }
            found
        } else {
            false
        };
        let what = self.i(kind);
        let gap = match what {
            1 => self.f(NEST_OPTIONS + 8) + self.f(NEST_OPTIONS + 12),
            2 => self.f(NEST_OPTIONS + 0x9c),
            _ => self.f(NEST_OPTIONS + 8),
        };
        // Whether there is a fixed part to sweep about.
        let sweeping = |e: &Self| 0 < e.i(of) && !held;
        let part = self.i(of);
        let (lo, hi) = if part == 0 || held {
            (0, 0)
        } else {
            if part != self.i(last(0x24)) || self.i(last(0x48)) != what {
                let (from, to) = match what {
                    1 => {
                        let words = [0x804, 0x800, 0x808];
                        let k = self.open_page(of, PLATES, UNIT_ITEMS, 24, 1, words);
                        self.item_range(PLATES + 0x7ae, k)
                    }
                    2 => (part, part),
                    _ => {
                        let k = self.kit_slot(of);
                        self.item_range(KITS + 0x7ae, k)
                    }
                };
                self.set_i(last(0x28), from);
                self.set_i(last(0x2c), to);
            }
            (self.i(last(0x28)), self.i(last(0x2c)))
        };
        if self.i(kit) != self.i(last(0)) {
            let k = self.kit_slot(kit);
            let (from, to) = self.item_range(KITS + 0x7ae, k);
            self.set_i(last(4), from);
            self.set_i(last(8), to);
            self.set_i(BY_BOX, 0);
        }
        let run = |e: &mut Self| Run {
            first: e.int(0),
            last: e.int(0),
            lead: e.int(0),
            tail: e.int(0),
        };
        let (fr, wr) = (run(self), run(self));
        let item = self.alloc(4);
        let shape = self.int(0);
        let with_item = self.alloc(4);
        let with_shape = self.alloc(4);
        let [fx, fy, fux, fuy, flen, fkinds] = FIXED_POINTS;
        let body = Outline {
            xs: fx,
            ys: fy,
            kinds: fkinds,
            ux: fux,
            uy: fuy,
            by_step: flen,
            n: last(0x68),
        };
        let [wx, wy, wux, wuy, wlen, wkinds] = MOVING_POINTS;
        let path = Outline {
            xs: wx,
            ys: wy,
            kinds: wkinds,
            ux: wux,
            uy: wuy,
            by_step: wlen,
            n: last(0x6c),
        };
        let hull = PICK + 28;
        let mut contours = 0;
        let mut item_first = 0;
        self.set_i(item, lo);
        while self.i(item) <= hi {
            let p = self.i(item);
            if sweeping(self) {
                let again = self.i(last(12)) == p
                    && self.i(kind) == self.i(last(0x48))
                    && self.i(shape) != 0;
                if !again {
                    let v = if self.i(kind) < 1 {
                        self.item_shape(item)
                    } else {
                        p
                    };
                    self.set_i(shape, v);
                    let v = self.i(item);
                    self.set_i(last(12), v);
                }
                if self.i(last(0x4c)) == self.i(shape) {
                    for (to, k) in [
                        (fr.first, 0x34),
                        (fr.lead, 0x38),
                        (fr.tail, 0x3c),
                        (fr.last, 0x40),
                    ] {
                        let v = self.i(last(k));
                        self.set_i(to, v);
                    }
                } else {
                    self.shape_run(shape, fr);
                    for (from, k) in [
                        (shape, 0x4c),
                        (fr.lead, 0x38),
                        (fr.tail, 0x3c),
                        (fr.last, 0x40),
                    ] {
                        let v = self.i(from);
                        self.set_i(last(k), v);
                    }
                }
                item_first = self.i(fr.first);
                contours = 0;
            }
            loop {
                if sweeping(self) {
                    contours += 1;
                    if self.i(fr.first) == self.i(last(0x34))
                        && self.i(last(0x44)) == 1
                        && self.i(fixed.mirror) == self.i(last(0x70))
                        && same(self, 0x50, fixed.turn, TURN_TOL)
                        && same(self, 0x58, fixed.x, tol)
                        && same(self, 0x5c, fixed.y, tol)
                    {
                        let v = self.i(fr.last);
                        self.set_i(fr.first, v);
                    } else {
                        self.load_placed(fr, fixed, FIXED_POINTS, last(0x68));
                    }
                }
                let with_last = self.i(last(8));
                let v = self.i(last(4));
                self.set_i(with_item, v);
                while self.i(with_item) <= with_last {
                    let q = self.i(with_item);
                    let held_run = [
                        (wr.first, 0x10),
                        (wr.lead, 0x14),
                        (wr.tail, 0x18),
                        (wr.last, 0x1c),
                    ];
                    if self.i(last(0x30)) == q {
                        for (to, k) in held_run {
                            let v = self.i(last(k));
                            self.set_i(to, v);
                        }
                    } else {
                        let v = self.item_shape(with_item);
                        self.set_i(with_shape, v);
                        self.shape_run(with_shape, wr);
                        self.set_i(last(0x30), q);
                        for (from, k) in &held_run[1..] {
                            let v = self.i(*from);
                            self.set_i(last(*k), v);
                        }
                    }
                    let with_first = self.i(wr.first);
                    let mut n = 0;
                    loop {
                        n += 1;
                        if self.i(wr.first) == self.i(last(0x10))
                            && self.i(last(0x20)) == 1
                            && self.i(with.mirror) == self.i(last(0x74))
                            && same(self, 0x60, with.x, tol)
                            && same(self, 0x64, with.y, tol)
                            && same(self, 0x54, with.turn, TURN_TOL)
                        {
                            let v = self.i(wr.last);
                            self.set_i(wr.first, v);
                            if p == 0 {
                                break;
                            }
                        } else {
                            self.load_placed(wr, with, MOVING_POINTS, last(0x6c));
                            if n == 1 && q == self.i(last(4)) {
                                for (k, from) in [wx, wy, wx, wy].into_iter().enumerate() {
                                    let v = self.i(from);
                                    self.set_i(hull + 4 * k as Ptr, v);
                                }
                            }
                            self.grow_box(wx, wy, wkinds, last(0x6c), hull);
                        }
                        if p != 0 {
                            let flag = self.int(i32::from(p == hi && 0 < what));
                            let by_box = self.i(flag) != 0 && self.i(BY_BOX) != 0;
                            let to = if by_box { self.box_path(hull) } else { path };
                            let room = if self.i(flag) == 0 && self.i(kind) == 1 && p < hi {
                                self.f(NEST_OPTIONS + 0xa8)
                            } else {
                                gap
                            };
                            let room = self.real(room);
                            let turn = self.real(0.0);
                            if self.i(b) == 2 && (lo != p || q != self.i(last(4))) {
                                let part = self.store_ref(4);
                                let zero = self.int(0);
                                self.reset_store(part.b, zero);
                                self.build_shape(body, to, mode, turn, room, flag, part.b);
                                let all = self.store_ref(2);
                                let work = self.store_ref(3);
                                self.merge_groups(part, all, work, zero, zero, mode);
                            } else {
                                self.build_shape(body, to, mode, turn, room, flag, b);
                            }
                            if self.i(POINT_OVERFLOW) != 0 {
                                return;
                            }
                        }
                        if self.i(wr.first) >= self.i(wr.last) {
                            break;
                        }
                    }
                    self.set_i(last(0x10), with_first);
                    self.set_i(last(0x20), n);
                    self.set_i(with_item, q + 1);
                }
                if self.i(of) == 0 || held {
                    break;
                }
                if self.i(fr.first) >= self.i(fr.last) {
                    self.set_i(last(0x34), item_first);
                    self.set_i(last(0x44), contours);
                    break;
                }
            }
            self.set_i(item, p + 1);
        }
        for (k, from) in [
            (0, kit),
            (0x54, with.turn),
            (0x74, with.mirror),
            (0x64, with.y),
            (0x60, with.x),
        ] {
            let v = self.i(from);
            self.set_i(last(k), v);
        }
        if self.i(of) == 0 || held {
            if self.i(kind) != 1 || held {
                return;
            }
        } else {
            for (k, from) in [
                (0x48, kind),
                (0x50, fixed.turn),
                (0x70, fixed.mirror),
                (0x5c, fixed.y),
                (0x58, fixed.x),
                (0x24, of),
            ] {
                let v = self.i(from);
                self.set_i(last(k), v);
            }
            if self.i(last(0x48)) != 1 {
                if self.i(CUT_OPTIONS + 8) == 0 {
                    self.save_part_turns(
                        with_name,
                        with.turn,
                        with.mirror,
                        with.x,
                        with.y,
                        fixed_name,
                        fixed.turn,
                        fixed.mirror,
                        side,
                        fixed.x,
                        fixed.y,
                        mode,
                        b,
                        NAME,
                        NAME,
                    );
                }
                return;
            }
        }
        self.save_outline(kit, with.turn, mode, b);
    }

    /// Box `b` (x high, y high, x low, y low) as an outline to follow, clockwise from its
    /// low corner.
    fn box_path(&mut self, b: Ptr) -> Outline {
        let [xh, yh, xl, yl] = [0, 4, 8, 12].map(|k| self.f(b + k));
        let list = |e: &mut Self, v: [f32; 5]| {
            let p = e.alloc(20);
            for (k, v) in v.into_iter().enumerate() {
                e.set_f(p + 4 * k as Ptr, v);
            }
            p
        };
        let (h, w) = (yh - yl, xh - xl);
        Outline {
            xs: list(self, [xl, xl, xh, xh, xl]),
            ys: list(self, [yl, yh, yh, yl, yl]),
            ux: list(self, [0.0, 1.0, 0.0, -1.0, 0.0]),
            uy: list(self, [1.0, 0.0, -1.0, 0.0, 0.0]),
            by_step: list(self, [h, w, h, w, 0.0]),
            kinds: list(self, [0.0; 5]),
            n: self.int(5),
        }
    }

    /// Copies the groups of store `from` into store `to`, moved by (`dx`, `dy`).
    fn copy_groups(&mut self, to: Store, from: Store, dx: f32, dy: f32) {
        let mark = self.mark();
        let dx = self.real(dx);
        let dy = self.real(dy);
        let g = self.int(1);
        let n = self.i(group_count(self.i(from.b)));
        while self.i(g) <= n {
            self.copy_group(
                to.page, to.b, from.xs, from.ys, from.kinds, from.page, from.b, g, dx, dy,
            );
            let v = self.i(g) + 1;
            self.set_i(g, v);
        }
        self.release(mark);
    }

    /// Adds to store 2 the region held there again for each further torch of a pick cut
    /// by `*count` torches, `*spacing` apart in y, `*per` torches to a part.
    fn add_torches(&mut self, spacing: Ptr, count: Ptr, per: Ptr) {
        let mark = self.mark();
        let zero = self.int(0);
        let [one, two, work, more] = [1, 2, 3, 4].map(|b| self.store_ref(b));
        self.reset_store(one.b, zero);
        self.copy_groups(one, two, 0.0, 0.0);
        let times = self.i(count) / self.i(per);
        let mut dy = 0.0f32;
        for _ in 2..=times {
            self.reset_store(more.b, zero);
            dy += self.f(spacing);
            self.copy_groups(more, one, 0.0, dy);
            self.merge_groups(more, two, work, zero, zero, PICK + 0x34);
            if self.i(POINT_OVERFLOW) != 0 {
                break;
            }
        }
        self.release(mark);
    }

    /// Joins into store 2 the regions about picks `*lo` to `*hi` of the open page of the
    /// sheet's picks (record `*rec`; `*first` and `*last` are the sheet's) that hold for
    /// the part being placed. A pick like the one before it takes a copy of that one's
    /// region from store 1. Picks outside the limit box are passed over, and the work stops
    /// once a flagged store 2 has nothing left. After the last page, a store still without
    /// a group is given an empty one for each side asked for.
    pub(crate) fn union_picks_on_page(
        &mut self,
        lo: Ptr,
        hi: Ptr,
        rec: Ptr,
        first: Ptr,
        last: Ptr,
    ) {
        let mark = self.mark();
        self.union_picks(lo, hi, rec, first, last);
        self.release(mark);
    }

    fn union_picks(&mut self, lo: Ptr, hi: Ptr, rec: Ptr, first: Ptr, last: Ptr) {
        let held = |k: Ptr| UNION_LAST + k;
        let (spacing, torches, was_mirror) = (held(0), held(4), held(8));
        let (was_kit, was_name, was_side) = (held(12), held(16), held(20));
        let (was_part, was_turn) = (held(24), held(28));
        let (was_y, was_x, was_angle) = (held(32), held(36), held(40));
        if self.i(first) == self.i(rec) {
            for k in 0..11 {
                self.set_i(held(4 * k), 0);
            }
            self.set_i(was_mirror, 1);
        }
        if self.i(POINT_OVERFLOW) != 0 {
            return;
        }
        let zero = self.int(0);
        let [one, two, work, more] = [1, 2, 3, 4].map(|b| self.store_ref(b));
        let flag = store_flag(2);
        let sides = PICK + 0x34;
        let part = self.alloc(4);
        let mirror = self.alloc(4);
        let name = self.alloc(4);
        let kind_zero = zero;
        let to = self.i(hi);
        let mut k = self.i(lo);
        while k <= to {
            if self.i(flag) != 0 && self.store_empty(two.b) {
                return;
            }
            let s = k as Ptr;
            let (px, py) = (PICKS + 0x380 + 4 * s, PICKS + 0x434 + 4 * s);
            let turn = PICKS + 0x4e8 + 4 * s;
            let ours = i32::from(self.h(PICKS + 0x652 + 2 * s)) == self.i(PICK + 0x38)
                && i32::from(self.h(PICKS + 0x6ac + 2 * s)) == self.i(PICK + 0x3c);
            k += 1;
            if !ours || !self.in_limit(px, py, PICKS + 0xa4 + 16 * s) {
                continue;
            }
            let count = i32::from(self.h(PICKS + 0x58 + 2 * s));
            if self.i(torches) == 0 {
                self.set_i(torches, count.wrapping_abs());
                let v = self.i(PICKS + 0x59c + 4 * s);
                self.set_i(spacing, v);
            } else if self.i(torches) != count.wrapping_abs() && 1 < self.i(NEST_OPTIONS + 0x4c) {
                let per = self.int(count.wrapping_abs());
                self.add_torches(spacing, torches, per);
                if self.i(POINT_OVERFLOW) != 0 {
                    return;
                }
                self.set_i(torches, count.wrapping_abs());
                let v = self.i(PICKS + 0x59c + 4 * s);
                self.set_i(spacing, v);
                self.set_i(was_part, 0);
            }
            let v = i32::from(self.h(PICKS - 2 + 2 * s));
            self.set_i(part, v);
            self.set_i(mirror, i32::from(count < 0));
            let words = [
                (was_side, PICK + 0x40),
                (was_kit, PICK + 0x38),
                (was_name, PICK + 0x3c),
            ];
            let again = self.i(was_part) == self.i(part)
                && equal_within(self.f(was_angle), self.f(turn), TURN_TOL)
                && self.i(was_mirror) == self.i(mirror)
                && words.iter().all(|&(a, b)| self.i(a) == self.i(b))
                && self.f(was_turn) == self.f(PICK + 0x44);
            if again {
                self.reset_store(more.b, zero);
                let dx = self.f(px) - self.f(was_x);
                let dy = self.f(py) - self.f(was_y);
                self.copy_groups(more, one, dx, dy);
            } else {
                for (at, from) in [
                    (was_angle, turn),
                    (was_x, px),
                    (was_y, py),
                    (was_mirror, mirror),
                    (was_part, part),
                    (was_turn, PICK + 0x44),
                ]
                .into_iter()
                .chain(words)
                {
                    let v = self.i(from);
                    self.set_i(at, v);
                }
                // Whether the region may be wanted again: the page's last pick, or one
                // followed by its like.
                let keep = s as i32 >= self.i(hi)
                    || (self.i(part) == i32::from(self.h(PICKS + 2 * s))
                        && equal_within(self.f(was_angle), self.f(turn + 4), TURN_TOL)
                        && i32::from(self.h(PICKS + 0x5a + 2 * s) < 0) == self.i(was_mirror));
                let slot = self.kit_slot(part);
                let v = self.i(KITS + 0x68c + 4 * slot);
                self.set_i(name, v);
                if 0 < self.m.b(KITS + 0x7c3 + slot) as i8 {
                    self.mark_name(name);
                }
                let fixed = Placed {
                    turn,
                    x: px,
                    y: py,
                    mirror,
                    name,
                };
                let start =
                    self.i(first) == self.i(rec) && self.i(lo) == s as i32 && self.i(flag) == 0;
                let into = if start { two } else { more };
                if !start {
                    self.reset_store(more.b, zero);
                }
                let with = self.part_placed(PICK + 0x44, PICK + 0x90, zero);
                self.pair_region(fixed, with, kind_zero, part, PICK + 0x40, sides, into.b);
                if self.i(POINT_OVERFLOW) != 0 {
                    return;
                }
                if keep {
                    self.reset_store(one.b, zero);
                    self.copy_groups(one, into, 0.0, 0.0);
                }
                if start {
                    continue;
                }
            }
            self.merge_groups(more, two, work, zero, zero, sides);
            if self.i(POINT_OVERFLOW) != 0 {
                return;
            }
        }
        if self.i(last) != self.i(rec) {
            return;
        }
        if self.i(group_count(2)) == 0 && self.i(flag) == 0 {
            let s = k as Ptr;
            let v = i32::from(self.h(PICKS + 0x58 + 2 * s) < 0);
            self.set_i(mirror, v);
            let fixed = Placed {
                turn: PICKS + 0x4e8 + 4 * s,
                x: PICKS + 0x380 + 4 * s,
                y: PICKS + 0x434 + 4 * s,
                mirror,
                name: PICK + 0x90,
            };
            let with = self.part_placed(PICK + 0x44, PICK + 0x90, zero);
            self.pair_region(fixed, with, zero, zero, PICK + 0x40, sides, two.b);
            if self.i(POINT_OVERFLOW) == 0 {
                self.empty_groups(two, self.i(sides));
            }
        } else if self.i(TORCHES + 0x104) < self.i(torches) && 1 < self.i(NEST_OPTIONS + 0x4c) {
            self.add_torches(spacing, torches, TORCHES + 0x104);
        }
    }

    /// A part unmoved, at turn `turn`, named `name`.
    fn part_placed(&self, turn: Ptr, name: Ptr, zero: Ptr) -> Placed {
        Placed {
            turn,
            x: zero,
            y: zero,
            mirror: zero,
            name,
        }
    }

    /// Whether the box `b` (x high, y high, x low, y low) at (`*x`, `*y`) reaches the limit
    /// box, when there is one.
    fn in_limit(&self, x: Ptr, y: Ptr, b: Ptr) -> bool {
        if self.i(LIMIT_ON) == 0 {
            return true;
        }
        let at = |p: Ptr, k: Ptr| self.f(p) + self.f(b + k);
        let limit = |k: Ptr| self.f(LIMIT_BOX + k);
        let (xl, yl, xh, yh) = (at(x, 8), at(y, 12), at(x, 0), at(y, 4));
        !(xh < limit(8)) && xl <= limit(0) && !(yh < limit(12)) && yl <= limit(4)
    }

    /// Gives store 2 an empty group, of one shape of one point, for each side in `sides`
    /// (each side twice above 15), and marks its first pages changed.
    fn empty_groups(&mut self, st: Store, sides: i32) {
        let mut g = self.i(group_count(2));
        let mut shapes = self.i(shape_count(2));
        let mut points = self.i(point_count(2));
        let page = st.page;
        for pass in 1..=2 {
            if pass == 2 && sides < 16 {
                break;
            }
            for bit in 0..4 {
                if sides >> bit & 1 == 0 {
                    continue;
                }
                g += 1;
                self.set_i(group_first(2, g), shapes + 1);
                self.set_i(group_last(2, g), shapes + 1);
                let s = shapes as Ptr;
                for k in 0..4 {
                    self.set_i(group_box(2, g) + 4 * k, 0);
                    self.set_i(page.bx + 16 * s + 4 * k, 0);
                }
                for f in [page.a, page.b, page.c, page.d, page.e, page.f] {
                    self.set_i(f + 4 * s, 0);
                }
                self.set_h(page.kind + 2 * s, 0);
                self.set_h(page.first + 2 * s, (points + 1) as i16);
                for p in [points as Ptr, points as Ptr + 1] {
                    self.set_i(st.xs + 4 * p, 0);
                    self.set_i(st.ys + 4 * p, 0);
                    self.set_h(st.kinds + 2 * p, 0);
                }
                shapes += 1;
                points += 2;
                self.set_i(point_count(2), points);
                self.set_i(shape_count(2), shapes);
                self.set_i(group_count(2), g);
            }
        }
        self.set_i(sub_dirty(2, 1), 1);
        self.set_i(shape_dirty(2), 1);
        let v = (self.i(point_count(2)) as i16).wrapping_add(1);
        self.set_h(page.first + 2 * self.i(shape_count(2)) as Ptr, v);
    }

    /// Works out into store 2 where the part of kit `*kit` (named `*name`), at `*turn`, may
    /// not stand on the current sheet for the sides `*mode`, clipped to plate `*plate`
    /// (named `*plate_name`).
    ///
    /// The region saved as `*save` has the last pick's region added when it is there;
    /// a pick like the last added one has that one's region moved to it. Otherwise the
    /// region starts from pick `*from` when `*about` is set, or the plate's edge when the
    /// plate has a name, and all the sheet's picks are joined to it. With `*keep` set the
    /// result is saved as `*save`. The work stops at the point limit.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn place_part_shapes(
        &mut self,
        turn: Ptr,
        mode: Ptr,
        kit: Ptr,
        name: Ptr,
        plate: Ptr,
        plate_name: Ptr,
        from: Ptr,
        about: Ptr,
        save: Ptr,
        keep: Ptr,
    ) {
        let mark = self.mark();
        let zero = self.int(0);
        let one = self.int(1);
        let [first, all, work, more] = [1, 2, 3, 4].map(|b| self.store_ref(b));
        let edge = self.alloc(4);
        let mirror = self.alloc(4);
        let part = self.alloc(4);
        let part_name = self.alloc(4);
        let was = |k: Ptr| ADDED_LAST + k;
        let (was_y, was_x, was_mode) = (was(0), was(4), was(8));
        let (was_turn, was_angle, was_part) = (was(12), was(16), was(20));
        let placed = SHEET_PLACED + 4 * self.i(SHEET) as Ptr;
        let with = self.part_placed(turn, name, zero);
        let pick_at = |e: &mut Self, pos: Ptr, name: Ptr| {
            let k = e.pick_slot(pos);
            let v = i32::from(e.h(PICKS + 0x58 + 2 * k) < 0);
            e.set_i(mirror, v);
            let at = Placed {
                turn: PICKS + 0x4e8 + 4 * k,
                x: PICKS + 0x380 + 4 * k,
                y: PICKS + 0x434 + 4 * k,
                mirror,
                name,
            };
            (k, at)
        };
        if self.i(placed) < 1 {
            self.set_i(was_part, 0);
        }
        self.reset_store(all.b, zero);
        let v = match self.i(about) {
            0 => i32::from(self.plate_named(plate)),
            v => v,
        };
        self.set_i(edge, v);
        let saved = self.i(save);
        if self.i(SAVED_STORES + 4) < saved || saved == 0 {
            if self.i(about) != 0 {
                let (_, at) = pick_at(self, from, plate_name);
                self.pair_region(at, with, all.b, plate, kit, mode, all.b);
            } else if self.plate_named(plate) {
                let at = self.part_placed(zero, plate_name, zero);
                self.pair_region(at, with, one, plate, kit, mode, all.b);
            }
            if self.i(POINT_OVERFLOW) != 0 {
                self.release(mark);
                return;
            }
            let start = PICKS + 0x814 + 4 * self.i(SHEET) as Ptr;
            let per = self.int(45);
            let step = self.int(2);
            let n = self.int(2048);
            self.for_pages(
                start,
                placed,
                per,
                PICKS + 0x828,
                step,
                UNIT_COUNTS,
                PICKS,
                PICKS + 0x82c,
                n,
                PageStep::UnionPicks,
            );
            if self.i(POINT_OVERFLOW) != 0 {
                self.release(mark);
                return;
            }
            self.set_i(ADDED_AGAIN, 0);
        } else {
            let (k, at) = pick_at(self, placed, part_name);
            let v = i32::from(self.h(PICKS - 2 + 2 * k));
            self.set_i(part, v);
            let again = v == self.i(was_part)
                && equal_within(self.f(was_angle), self.f(at.turn), TURN_TOL)
                && equal_within(self.f(was_turn), self.f(turn), TURN_TOL)
                && self.i(mode) == self.i(was_mode)
                && self.i(ADDED_AGAIN + 4) == self.i(mirror)
                && self.i(ADDED_AGAIN) != 0;
            let (dx, dy) = if again {
                (self.f(at.x) - self.f(was_x), self.f(at.y) - self.f(was_y))
            } else {
                self.reset_store(more.b, zero);
                let slot = self.kit_slot(part);
                let v = self.i(KITS + 0x68c + 4 * slot);
                self.set_i(part_name, v);
                if 0 < self.m.b(KITS + 0x7c3 + slot) as i8 {
                    self.mark_name(part_name);
                }
                self.pair_region(at, with, zero, part, kit, mode, more.b);
                if self.i(POINT_OVERFLOW) != 0 {
                    self.release(mark);
                    return;
                }
                for (to, v) in [
                    (was_angle, at.turn),
                    (was_x, at.x),
                    (was_y, at.y),
                    (was_turn, turn),
                    (was_mode, mode),
                    (ADDED_AGAIN + 4, mirror),
                    (was_part, part),
                ] {
                    let v = self.i(v);
                    self.set_i(to, v);
                }
                (0.0, 0.0)
            };
            self.copy_groups(all, more, dx, dy);
            self.load_store(save, first.b, first.xs, first.page);
            self.merge_groups(first, all, work, zero, zero, mode);
            if self.i(POINT_OVERFLOW) != 0 {
                self.release(mark);
                return;
            }
            self.set_i(ADDED_AGAIN, 1);
        }
        if self.i(keep) != 0 && (0 < self.i(placed) || self.i(edge) != 0) {
            self.save_store(save, all.b, all.xs, all.page);
        }
        if self.i(GRID_MODE) != 0 {
            let slot = self.kit_slot(kit);
            self.pool_string(KITS + 0x6bc + 4 * slot, GRID_MODE + 0x1c, 80);
            let v = self.i(turn);
            self.set_i(CLIP_TURN, v);
        }
        self.clip_turns(
            edge,
            plate,
            all.xs,
            all.ys,
            all.kinds,
            all.page.bx,
            all.page.first,
            all.b,
        );
        self.release(mark);
    }
}
