//! The nesting run: every sequence and cost rule tried on a sheet, and the walk over the
//! sheets that keeps the best nest of each until the parts or the sheets run out.

use super::io::PageStep;
use super::layout::{
    CONSTS, CUT_OPTIONS, FIT_EDGE_MODE, GRID_MODE, KITS, NEST_LIST, NEST_OPTIONS, OFFCUT_CORNERS,
    ONE_PASS, ORDERS, PICKS, PLATES, POINT_OVERFLOW, PROGRESS, RUN_SHEET_SIZE, SAVED_STORES,
    SHEET_SIZE_ONLY, SPLIT, STACK_OPTIONS, START_CORNER, TORCHES, UNIT_ITEMS, WIDTH_FILTER,
};
use super::{Engine, Ptr};

/// When the last progress was shown (`i32` seconds).
const LAST_SHOWN: Ptr = NEST_OPTIONS + 740;
/// Set when every try is also made mirrored (`i32`).
const MIRRORED_TRIES: Ptr = NEST_OPTIONS + 744;
/// The most torches that cut at once (`i32`).
const MOST_TORCHES: Ptr = NEST_OPTIONS + 76;
/// The width a sheet's name allows (`f32`).
const KIT_WIDTH: Ptr = NEST_OPTIONS + 1048;
/// The steps an offcut is nested back by: rows and columns wanted (+0, +4), then the row,
/// the column and the kit offset now (+8, +12, +16), `i32` each.
const STEPS_BACK: Ptr = 0x303f90;

impl Engine {
    /// The time by the run's clock.
    fn seconds(&self) -> i32 {
        self.clock.map_or(0, |c| c())
    }

    /// The use a plate must reach (percent, `i32`): offcuts have their own.
    fn use_wanted(&mut self, plate: Ptr) -> i32 {
        let at = if self.is_offcut(plate) { 68 } else { 64 };
        self.i(NEST_OPTIONS + at)
    }

    /// Whether `*spent` seconds on plate `*plate` are enough: past the most allowed, or past
    /// the least with the use wanted reached by `*used`.
    pub(crate) fn enough_tried(&mut self, spent: Ptr, used: Ptr, plate: Ptr) -> bool {
        let t = self.i(spent);
        if self.i(NEST_OPTIONS + 60) < t {
            return true;
        }
        self.i(NEST_OPTIONS + 56) < t && self.use_wanted(plate) as f32 <= self.f(used) * 100.0
    }

    /// Takes one off `*n` (torches or sheets of a stack) when it is above 1; returns whether
    /// the use `*used` is too low to stop there.
    pub(crate) fn fewer(&mut self, n: Ptr, used: Ptr, plate: Ptr) -> bool {
        let v = self.i(n);
        if v <= 1 {
            return false;
        }
        self.set_i(n, v - 1);
        let part = (self.i(NEST_OPTIONS + 72) as f32 - 1.0) / 7.0;
        self.f(used) * 100.0 <= self.use_wanted(plate) as f32 * part
    }

    /// Starts stepping an offcut back.
    fn start_steps(&mut self) {
        for at in [8, 12, 16] {
            self.set_i(STEPS_BACK + at, 1);
        }
        if self.i(STEPS_BACK) < 2 {
            let v = i32::from(1 < self.i(STEPS_BACK + 4));
            self.set_i(STEPS_BACK + 16, v);
        }
    }

    /// Steps an offcut back once more, rows or columns first by whether `n` is odd.
    fn step_back_offcut(&mut self, n: i32) {
        let (rows, cols) = (self.i(STEPS_BACK), self.i(STEPS_BACK + 4));
        let (mut r, mut c) = (self.i(STEPS_BACK + 8), self.i(STEPS_BACK + 12));
        if n % 2 == 1 {
            if r < rows {
                r += 1;
            } else {
                c += 1;
                r = 1;
            }
        } else if c < cols {
            c += 1;
        } else {
            r += 1;
            c = 1;
        }
        self.set_i(STEPS_BACK + 8, r);
        self.set_i(STEPS_BACK + 12, c);
        self.set_i(STEPS_BACK + 16, (r - 1) * rows + c);
    }

    /// Starts with every torch, none offset.
    fn start_torches(&mut self) {
        self.set_i(TORCHES + 264, 1);
        let n = self.i(TORCHES + 256);
        self.set_i(TORCHES + 260, n);
        for k in 0..n.max(0) as Ptr {
            self.set_i(TORCHES + 4 * k, 0);
        }
    }

    /// Whether plate `*plate` is an offcut to be nested from both corners.
    fn steps_offcut(&mut self, plate: Ptr) -> bool {
        self.i(OFFCUT_CORNERS) != 0 && self.offcut_named(plate)
    }

    /// Nests plate `*plate` with each of the `*nseq` sequences `seqs` (`i16`) and `*ncost` cost
    /// rules `costs` (`i16`), keeping the best nest, with fewer torches and then fewer
    /// stacked sheets while the use stays low. `*stop` is set when the run is to end.
    /// Returns whether a nest worth recording was made.
    pub(crate) fn nest_sheet(
        &mut self,
        seqs: Ptr,
        nseq: Ptr,
        costs: Ptr,
        ncost: Ptr,
        plate: Ptr,
        stop: Ptr,
    ) -> i32 {
        let mark = self.mark();
        let out = self.nest_sheet_with(seqs, nseq, costs, ncost, plate, stop);
        self.release(mark);
        out
    }

    fn nest_sheet_with(
        &mut self,
        seqs: Ptr,
        nseq: Ptr,
        costs: Ptr,
        ncost: Ptr,
        plate: Ptr,
        stop: Ptr,
    ) -> i32 {
        let slot = self.alloc(4);
        let stock = self.alloc(4);
        self.set_i(stop, 0);
        self.open_sheet(plate, slot, stock);
        if self.i(stock) < 0 {
            return 0;
        }
        let p = 4 * self.i(slot) as Ptr;
        let v = self.i(PLATES + 668 + p);
        let region = self.int(v);
        self.pool_string(PLATES + 860 + p, NEST_OPTIONS + 792, 256);
        if self.i(nseq).wrapping_mul(self.i(ncost)) == 0 {
            self.fail("nesting on a clamp grid".into());
            return 0;
        }
        self.set_i(GRID_MODE, 0);
        if 0x200 < self.i(STACK_OPTIONS) % 0x400 {
            self.fail("nesting on a named stack".into());
            return 0;
        }
        self.set_i(SHEET_SIZE_ONLY, 0);
        if self.i(WIDTH_FILTER) == -1 {
            let v = self.width_in_name(PLATES + 764 + p, 512);
            let v = if v <= self.f(CONSTS + 36) { 1e11 } else { v };
            self.set_f(KIT_WIDTH, v);
        }
        if 6 < self.h(costs + 2 * (self.i(ncost) as Ptr - 1)) {
            self.fail("cost rules above 6".into());
            return 0;
        }
        let limit = self.i(NEST_OPTIONS + 756);
        if limit != 0 && limit <= self.i(PICKS + 2220 + 4 * self.i(NEST_LIST) as Ptr) {
            return 0;
        }
        let v = self.stack_height(plate);
        self.set_i(CONSTS + 44, v);
        let used = self.real(0.0);
        let mut any = 0;
        loop {
            self.set_i(TORCHES + 256, 1);
            if !self.plate_named(plate) && self.i(CUT_OPTIONS) / 8 % 2 == 0 {
                let v = self.i(MOST_TORCHES);
                self.set_i(TORCHES + 256, v);
            }
            self.count_kit_sets();
            loop {
                match self.try_all(
                    seqs, nseq, costs, ncost, plate, stop, region, used, &mut any,
                ) {
                    Ended::Next => {
                        self.set_i(stop, 0);
                        if !self.fewer(TORCHES + 256, used, plate) {
                            break;
                        }
                    }
                    Ended::Stack => break,
                    Ended::Run => return any,
                    Ended::Failed => return 0,
                }
            }
            self.set_i(stop, 0);
            if !self.fewer(CONSTS + 44, used, plate) {
                return any;
            }
        }
    }

    /// Works out how many sets each kit has left (see [`Self::kit_sets_on_page`]).
    fn count_kit_sets(&mut self) {
        let mark = self.mark();
        let (per, one, n) = (self.int(6), self.int(1), self.int(2048));
        self.for_pages(
            KITS + 2048,
            KITS + 2060,
            per,
            KITS + 2052,
            one,
            UNIT_ITEMS,
            KITS,
            KITS + 2056,
            n,
            PageStep::KitSets,
        );
        self.release(mark);
    }

    /// One pass over the corners, sequences and cost rules.
    #[allow(clippy::too_many_arguments)]
    fn try_all(
        &mut self,
        seqs: Ptr,
        nseq: Ptr,
        costs: Ptr,
        ncost: Ptr,
        plate: Ptr,
        stop: Ptr,
        region: Ptr,
        used: Ptr,
        any: &mut i32,
    ) -> Ended {
        let began = self.seconds();
        self.tick(began);
        let mark = self.mark();
        let spent = self.int(0);
        let pass = self.alloc(4);
        let corners = if self.i(START_CORNER) == 5 { 4 } else { 1 };
        let two_passes = |e: &Self| {
            (e.i(RUN_SHEET_SIZE) == 0 || e.f(RUN_SHEET_SIZE + 28) <= 3.0)
                && e.i(ONE_PASS) == 0
                && e.i(MIRRORED_TRIES) != 0
        };
        for corner in 1..=corners {
            if self.i(START_CORNER) == 5 {
                self.set_i(FIT_EDGE_MODE, corner);
            }
            for i in 0..self.i(nseq) as Ptr {
                for j in 0..self.i(ncost) as Ptr {
                    self.set_i(pass, 1);
                    while self.i(pass) == 1 || (self.i(pass) == 2 && two_passes(self)) {
                        let (seq, cost) = (seqs + 2 * i, costs + 2 * j);
                        let nth = j as i32 + 1;
                        match self.try_once(seq, cost, nth, plate, stop, region, spent, used, pass)
                        {
                            Tried::Again => continue,
                            Tried::Enough => {
                                self.release(mark);
                                return Ended::Next;
                            }
                            Tried::Failed => {
                                self.release(mark);
                                return Ended::Failed;
                            }
                            Tried::Done => {}
                        }
                        *any |= self.keep_better_nest(used, seq, cost, plate);
                        let now = self.seconds();
                        self.set_i(spent, now - began);
                        self.tick(now);
                        let ended = match self.i(stop) {
                            3 => Some(Ended::Next),
                            4 => Some(Ended::Stack),
                            2 | 5.. => Some(Ended::Run),
                            _ => None,
                        };
                        if let Some(ended) = ended {
                            self.release(mark);
                            return ended;
                        }
                        self.set_i(stop, 0);
                        let v = self.i(pass) + 1;
                        self.set_i(pass, v);
                    }
                }
            }
        }
        self.release(mark);
        Ended::Next
    }

    /// Notes that progress was shown now, about every five minutes.
    fn tick(&mut self, now: i32) {
        if 0x122 < now - self.i(LAST_SHOWN) {
            self.set_i(LAST_SHOWN, now);
        }
    }

    /// Fills the sheet once with the kits of sequence `*seq` in turn under cost rule `*cost`,
    /// the `nth` tried (an offcut nested from both corners steps by whether that is odd),
    /// the holes of what is placed filled when a kit no longer fits.
    #[allow(clippy::too_many_arguments)]
    fn try_once(
        &mut self,
        seq: Ptr,
        cost: Ptr,
        nth: i32,
        plate: Ptr,
        stop: Ptr,
        region: Ptr,
        spent: Ptr,
        used: Ptr,
        pass: Ptr,
    ) -> Tried {
        self.set_i(STEPS_BACK + 16, 0);
        if self.steps_offcut(plate) {
            self.start_steps();
        }
        if self.enough_tried(spent, used, plate) {
            return Tried::Enough;
        }
        self.start_torches();
        if 1 < self.i(MOST_TORCHES) || self.i(RUN_SHEET_SIZE) != 0 || self.i(SHEET_SIZE_ONLY) != 0 {
            self.fail("cutting with several torches".into());
            return Tried::Failed;
        }
        let mark = self.mark();
        let at = self.alloc(4);
        let step = self.alloc(4);
        let from = self.alloc(4);
        let to = self.alloc(4);
        let turns = self.alloc(4);
        let kit = self.alloc(4);
        let zero = self.int(0);
        let fresh = self.int(1);
        let probe = self.alloc(4);
        let mut from_plate = self.i(plate);
        let out = 'fill: loop {
            self.set_i(step, 2);
            self.set_i(at, 0);
            self.set_i(ORDERS + 30012, 0);
            self.set_i(SAVED_STORES + 24, 0);
            while self.fault.is_none() && self.i(PROGRESS + 8) != 1 && self.i(stop) <= 0 {
                self.next_kit(seq, at, from, to, turns, kit, step, pass);
                if self.i(CUT_OPTIONS) / 2 % 2 != 0 {
                    self.fail("sequences checked per torch".into());
                    break 'fill Tried::Failed;
                }
                if self.i(at) < 1 {
                    if self.orders_limited() && self.drop_long_orders() {
                        break 'fill Tried::Again;
                    }
                    break;
                }
                if self.note_kit(from, to, turns, kit) {
                    self.set_i(fresh, 1);
                }
                if self.steps_offcut(plate) {
                    from_plate = self.i(plate);
                    self.set_i(plate, from_plate + self.i(STEPS_BACK + 16));
                }
                let placed = self.place_kit(cost, from, to, turns, kit, zero, zero, plate, region);
                if placed == 0 {
                    if self.i(SPLIT) == 0 {
                        self.fill_holes(seq, cost, pass);
                    }
                    self.set_i(step, 2);
                } else {
                    self.add_holes(kit, at, fresh);
                    let (now, split) = (self.i(at), self.i(SPLIT));
                    let finished = self.i(ORDERS + 30012);
                    self.set_i(fresh, 0);
                    self.set_i(step, 1);
                    self.set_i(probe, now);
                    self.set_i(ORDERS + 30012, 0);
                    self.next_kit(seq, probe, from, to, turns, kit, step, pass);
                    self.set_i(ORDERS + 30012, finished);
                    if now != self.i(probe) {
                        if self.i(SPLIT) == 0 {
                            self.fill_holes(seq, cost, pass);
                        }
                        if split != 0 {
                            self.set_i(SPLIT, 1);
                            self.set_i(step, 1);
                        }
                    }
                }
                if self.i(POINT_OVERFLOW) != 0 {
                    break 'fill Tried::Failed;
                }
                // The sheet stepped to decides whether to go back: when it is no offcut of its
                // own the nest stays on it.
                if self.steps_offcut(plate) {
                    self.set_i(plate, from_plate);
                }
            }
            if self.fault.is_some() {
                break Tried::Failed;
            }
            if self.steps_offcut(plate) {
                self.step_back_offcut(nth);
                if self.i(STEPS_BACK + 8) <= self.i(STEPS_BACK)
                    && self.i(STEPS_BACK + 12) <= self.i(STEPS_BACK + 4)
                {
                    continue;
                }
            }
            break Tried::Done;
        };
        self.release(mark);
        out
    }

    /// Nests sheet after sheet with the sequences and cost rules (see [`Self::nest_sheet`]) and
    /// records the nests, by the run's way of choosing sheets: 1 each sheet as long as it
    /// takes a nest, 2 the best of all sizes each time, 3 the whole job on each size, the
    /// better list kept. Ends when nothing is left to place, no sheet takes any or `*stop`
    /// passes 4.
    pub(crate) fn nest_sheets(&mut self, seqs: Ptr, nseq: Ptr, costs: Ptr, ncost: Ptr, stop: Ptr) {
        let mark = self.mark();
        let plate = self.int(0);
        let how = self.int(1);
        let done = |e: &Self| !e.more_to_place() || 4 < e.i(stop);
        match self.i(NEST_OPTIONS + 48) {
            1 => loop {
                self.next_sheet(plate, how);
                if self.i(plate) < 1 {
                    break;
                }
                let made = self.nest_sheet(seqs, nseq, costs, ncost, plate, stop);
                if self.i(POINT_OVERFLOW) != 0 || self.fault.is_some() {
                    break;
                }
                if made != 0 {
                    let one = self.int(1);
                    self.record_nest(one);
                }
                self.set_i(how, if made != 0 { 1 } else { 2 });
                if done(self) {
                    break;
                }
            },
            2 => {
                let (ws, hs, n) = (self.alloc(8000), self.alloc(8000), self.int(0));
                self.set_i(how, 2);
                let mut made = 0;
                loop {
                    self.next_sheet(plate, how);
                    if 0 < self.i(plate) {
                        let cost = costs + 2 * (self.i(ncost) as Ptr - 1);
                        if !self.size_seen(plate, ws, hs, n, cost) {
                            made |= self.nest_sheet(seqs, nseq, costs, ncost, plate, stop);
                            if self.i(POINT_OVERFLOW) != 0 || self.fault.is_some() {
                                break;
                            }
                        }
                        if self.i(stop) < 5 {
                            continue;
                        }
                    }
                    if made == 0 {
                        break;
                    }
                    self.record_nest(how);
                    made = 0;
                    if done(self) {
                        break;
                    }
                }
            }
            _ => {
                self.set_i(how, 3);
                loop {
                    self.next_sheet(plate, how);
                    if self.i(plate) < 1 {
                        break;
                    }
                    while self.nest_sheet(seqs, nseq, costs, ncost, plate, stop) != 0 {
                        self.record_nest(how);
                        if done(self) {
                            break;
                        }
                    }
                    if self.i(POINT_OVERFLOW) != 0 || self.fault.is_some() {
                        break;
                    }
                    let pick = self.int(i32::from(!self.more_to_place()));
                    self.restart_list(pick);
                    if 4 < self.i(stop) {
                        break;
                    }
                }
            }
        }
        self.release(mark);
    }
}

/// How a pass over the sequences ended.
enum Ended {
    /// Go on, with fewer torches if need be.
    Next,
    /// Go on with a lower stack.
    Stack,
    /// End the run here.
    Run,
    /// Something could not be worked out.
    Failed,
}

/// How one try ended.
enum Tried {
    /// The sheet was filled.
    Done,
    /// The sheet was emptied: try again.
    Again,
    /// Enough time was spent.
    Enough,
    /// Something could not be worked out.
    Failed,
}
