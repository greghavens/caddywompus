//! Setting a job up: the options, the kits (one part each) with their shapes, the sheets,
//! the six orders kits are tried in, and the empty pick pages.

use super::super::arcs::Consts;
use super::super::bbox::{Angles, Fan, Step};
use super::super::math::sincos_d;
use super::super::mem::Block;
use super::super::shape::{ShapeSegment, geometry, reversed};
use super::super::store::{AddCtx, PartSums, Store};
use super::layout::{
    ADDED_AGAIN, CONSTS, FIT_EDGE_MODE, KITS, LAST_PAIR, NEST_OPTIONS, OFFCUT_NUMBERS, PART_NAMES,
    PART_PAGE, PART_STREAM, PICKS, PLATES, POINT_OVERFLOW, POINT_PAGE, QTY_PAGE, ROTATION,
    SAVED_STORES, SEQUENCE_PAGE, SEQUENCES, SHAPE_PAGE, START_CORNER, UNIT_COUNTS, UNIT_ITEMS,
};
use super::{Engine, Ptr, RECORD_LEN};

/// Kits a page, sheets a page and quantities a page.
const KITS_PER_PAGE: usize = 6;
const PLATES_PER_PAGE: usize = 24;
const COUNTS_PER_PAGE: usize = 1024;
/// Items a page of parts and kits a page of a sequence.
const PARTS_PER_PAGE: usize = 85;
const SEQUENCE_ROOM: i32 = 113;
/// Items room is made for, a kit.
const ITEMS_PER_KIT: i32 = 10_000;
/// Orientation steps a quarter turn is boxed at.
const STEPS: i32 = 15;
/// Records a run's saved regions start past the pick pages.
const PICK_RECORDS: i32 = 446;
/// The shortest and longest seconds spent on a sheet, in the options.
const SHORTEST: Ptr = 0x38;
const LONGEST: Ptr = 0x3c;
/// The open page of sheet counts: use (+0) and count (`i16` from +1024) by sheet, whether
/// it changed (+2048), the first record (+2052), the record held (+2056), the sheets (+2060).
const SHEET_COUNTS: Ptr = 0x389d00;
/// The priorities asked for, rising (`i32` from +12), and how many (+60012).
const PRIORITIES: Ptr = 0x38a540;
/// Whether the material's grain is minded (`i32`), and its copy among the run's options.
const GRAIN_CONTROL: Ptr = 0x29f758;
const GRAIN_CONTROL_HELD: Ptr = 0x12f900 + 0xfe658;

/// Switches of the run that stay on.
const TORCH_MODE: Ptr = 0x303f90;
const CHECKS: Ptr = 0x307b60;
const SCORING: Ptr = 0xa14938;

/// A part to nest.
#[derive(Clone, Debug)]
pub(crate) struct Kit {
    /// Its pieces, each its contours as arranged for the nester, and the string its shape is
    /// told by.
    pub(crate) pieces: Vec<Vec<Vec<ShapeSegment>>>,
    pub(crate) name: String,
    pub(crate) quantity: i32,
    /// Turn it starts from, degrees.
    pub(crate) turn: f32,
    /// Largest turn away from the start and the step tried, degrees (0: none, 1 degree).
    pub(crate) deviation: f32,
    pub(crate) increment: f32,
    /// Quarter turns allowed: bit 0 90 degrees, bit 1 180, bit 2 270.
    pub(crate) turns: i32,
    pub(crate) priority: i32,
}

/// A size of sheet.
#[derive(Clone, Debug)]
pub(crate) struct Sheet {
    pub(crate) length: f32,
    pub(crate) width: f32,
    pub(crate) quantity: i32,
    pub(crate) cost: f32,
    /// Strips kept clear at the left, top, right and bottom.
    pub(crate) trims: [f32; 4],
    /// How its offcut is cut off: 1 straight, 2 in steps, 4 off a roll.
    pub(crate) edge: u8,
    /// The pieces of a sheet of another shape than a rectangle, arranged as a part's; none
    /// for a plain one.
    pub(crate) pieces: Vec<Vec<Vec<ShapeSegment>>>,
}

/// What a sheet's shapes come to: area, length and centre; the box of its outer contour; and
/// the shapes stored up to it.
struct SheetShape {
    sums: PartSums,
    high: [f32; 2],
    low: [f32; 2],
    shapes: i32,
}

/// The options of a job.
#[derive(Clone, Debug)]
pub(crate) struct Options {
    /// Gap between parts, margin of the sheet and width of the cut.
    pub(crate) separation: f32,
    pub(crate) frame: f32,
    pub(crate) kerf: f32,
    pub(crate) thickness: f32,
    pub(crate) density: f32,
    /// How sheets are chosen: 1 as listed, 2 the best mix, 3 the best size.
    pub(crate) sheet_choice: i32,
    /// Quarter turns the material allows (as [`Kit::turns`]) and the turn of its grain in
    /// degrees, minded only with `grain_control`.
    pub(crate) turns: i32,
    pub(crate) grain_turn: f32,
    pub(crate) grain_control: bool,
    /// Seconds a sheet is given at least and at most.
    pub(crate) min_time: i32,
    pub(crate) max_time: i32,
    /// Orders and cost rules tried (1 to 6 each) and the corner sheets are filled from
    /// (1 to 5; anything else is the usual one).
    pub(crate) sequences: Vec<i16>,
    pub(crate) costs: Vec<i16>,
    pub(crate) corner: i32,
    /// Percentages of use a sheet and an offcut are expected to reach.
    pub(crate) sheet_use: i32,
    pub(crate) offcut_use: i32,
    /// Smallest offcut kept: length, width and area.
    pub(crate) min_offcut: [i32; 3],
    pub(crate) offcut_cost: f32,
    /// Sheets cut together.
    pub(crate) stack: i32,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            separation: 5.0,
            frame: 2.0,
            kerf: 0.0,
            thickness: 1.0,
            density: 1.0,
            sheet_choice: 1,
            turns: 0,
            grain_turn: 0.0,
            grain_control: true,
            min_time: 0,
            max_time: 0,
            sequences: (1..=5).collect(),
            costs: (1..=6).collect(),
            corner: 0,
            sheet_use: 0,
            offcut_use: 75,
            min_offcut: [1; 3],
            offcut_cost: 0.0,
            stack: 1,
        }
    }
}

/// A place in a sequence.
#[derive(Clone, Copy, Debug)]
struct Entry {
    kit: i16,
    turns: i16,
    key: f32,
    from: f32,
    to: f32,
    priority: i16,
}

impl Entry {
    /// Whether this one goes before `other` when two sorted pages are merged.
    fn leads(&self, other: &Self) -> bool {
        self.priority < other.priority || (self.priority == other.priority && self.key > other.key)
    }
}

/// Sorts a page of a sequence by rising priority and falling key.
fn sort_page(v: &mut [Entry]) {
    let n = v.len();
    let mut gap = n / 2;
    while 0 < gap {
        for i in gap..n {
            let mut j = i;
            while gap <= j {
                let (a, b) = (v[j - gap], v[j]);
                let rests = a.priority <= b.priority
                    && (a.priority != b.priority || b.key < a.key || b.key == a.key);
                if rests {
                    break;
                }
                v.swap(j - gap, j);
                j -= gap;
            }
        }
        gap /= 2;
    }
}

/// Merges two sorted pages so that the first holds what goes first.
fn merge_pages(pages: &mut [Vec<Entry>], a: usize, b: usize) {
    let (x, y) = (std::mem::take(&mut pages[a]), std::mem::take(&mut pages[b]));
    let (mut i, mut j) = (0, 0);
    let mut all = Vec::with_capacity(x.len() + y.len());
    while i < x.len() && j < y.len() {
        if x[i].leads(&y[j]) {
            all.push(x[i]);
            i += 1;
        } else {
            all.push(y[j]);
            j += 1;
        }
    }
    all.extend_from_slice(&x[i..]);
    all.extend_from_slice(&y[j..]);
    let rest = all.split_off(all.len().min(SEQUENCE_ROOM as usize));
    pages[a] = all;
    pages[b] = rest;
}

/// Merges the sorted pages of a sequence into one order, by a merging network.
fn merge_all(pages: &mut [Vec<Entry>]) {
    let last = pages.len() as i32 - 1;
    let halvings = |v: i32| ((v as f32).ln() / std::f32::consts::LN_2) as i32;
    let rounds = halvings(last * 2 + 1);
    let mut groups = if (0..32).contains(&rounds) {
        1 << rounds
    } else {
        0
    };
    let mut half = 1;
    for _ in 0..rounds {
        for g in 0..groups / 2 {
            let start = g * half * 2;
            if last - start < half {
                continue;
            }
            for k in 0..half {
                let (a, b) = (start + k, start + half * 2 - 1 - k);
                if b <= last {
                    merge_pages(pages, a as usize, b as usize);
                }
            }
            let (mut blocks, mut size) = (2, half);
            for _ in 0..halvings(half * 2 - 1) {
                for n in 0..blocks {
                    let (from, step) = (start + n * size, size / 2);
                    for k in 0..step {
                        if last < from + step + k {
                            break;
                        }
                        merge_pages(pages, (from + k) as usize, (from + step + k) as usize);
                    }
                }
                blocks *= 2;
                size /= 2;
            }
        }
        half *= 2;
        groups /= 2;
    }
}

/// The pages `n` things fill, `per` to a page, at least one.
fn pages(n: usize, per: usize) -> i32 {
    n.div_ceil(per).max(1) as i32
}

impl Engine {
    /// Writes the page at `buf` as record `rec` of the file on `unit`.
    fn put_page(&mut self, unit: Ptr, rec: i32, buf: Ptr) {
        let mark = self.mark();
        let rec = self.int(rec);
        let n = self.int(RECORD_LEN as i32);
        let step = self.int(0);
        self.write_record(unit, rec, buf, n, step);
        self.release(mark);
    }

    /// Reads record `rec` of the file on `unit` into `buf`.
    fn get_page(&mut self, unit: Ptr, rec: i32, buf: Ptr) {
        let mark = self.mark();
        let rec = self.int(rec);
        let n = self.int(RECORD_LEN as i32);
        let step = self.int(0);
        self.read_record(unit, rec, buf, n, step);
        self.release(mark);
    }

    /// The pool's number of string `s`, added when it is new.
    fn string(&mut self, s: &str) -> i32 {
        let mark = self.mark();
        let p = self.alloc(256);
        for k in 0..256 {
            let c = s.as_bytes().get(k).copied().unwrap_or(b' ');
            self.m.set_b(p + k as Ptr, c);
        }
        let n = self.add_string(p, 256);
        self.release(mark);
        n
    }

    /// Sets a fresh engine up for `kits` on `sheets`.
    pub(crate) fn set_up(&mut self, kits: &[Kit], sheets: &[Sheet], o: &Options) {
        self.set_statics();
        self.set_options(o);
        self.set_kits(kits, o);
        self.set_sheets(sheets, kits.len());
        let shapes = self.load_shapes(kits, sheets);
        self.finish_sheets(sheets, &shapes);
        self.set_sequences(kits.len());
        self.set_picks();
    }

    /// The constants, file units and first values of the run's bookkeeping.
    fn set_statics(&mut self) {
        use std::f64::consts::{FRAC_PI_2, PI, TAU};
        for (k, v) in [PI, FRAC_PI_2, TAU].into_iter().enumerate() {
            self.m.set_d(CONSTS + 8 * k as Ptr, v);
        }
        for (k, v) in [PI, FRAC_PI_2, TAU].into_iter().enumerate() {
            self.set_f(CONSTS + 24 + 4 * k as Ptr, v as f32);
        }
        self.set_f(CONSTS + 36, 0.025_400_002);
        self.set_f(CONSTS + 40, 0.253_999_98);
        self.set_i(ADDED_AGAIN, 1);
        self.set_i(ADDED_AGAIN + 4, 1);
        for (at, v) in [
            (0, 20),
            (8, 17),
            (0x10, 19),
            (0x14, 1),
            (0x18, 1),
            (0x220, 30),
            (0x224, 40),
            (0x24c, 1),
            (0x25c, 1),
            (0x260, 1),
            (0x264, 1),
            (0x274, 11),
            (0x27c, 1000),
            (0x280, -1),
            (0x288, 8000),
            (0x28c, 2),
            (0x7d2b8, 1),
            (0x7d2ec, 13),
            (0x7d2f0, 1),
            (0x7d30c, 1),
            (0x7d314, 1),
            (0x7d318, 1),
            (0x7d370, 3),
            (0x7d374, 1),
            (0xfe60c, 1),
        ] {
            self.set_i(UNIT_COUNTS + at, v);
        }
        for (at, v) in [
            (0x7d2cc, 100.0),
            (0x7d2d0, 100.0),
            (0x7d328, 0.25),
            (0x7d32c, 0.1),
            (0xfe64c, 10.0),
        ] {
            self.set_f(UNIT_COUNTS + at, v);
        }
        for unit in [19, 20, 30, 40, 41] {
            self.files.insert(unit, Vec::new());
        }
        // The string pool starts empty, its first end before the first character.
        self.set_i(super::layout::STRING_ENDS, 1);
        self.set_i(super::layout::STRING_COUNT + 4, 1);
        for (k, v) in [0, 500, 499, 500, 10_000, 10_000].into_iter().enumerate() {
            self.set_h(OFFCUT_NUMBERS + 2 * k as Ptr, v);
        }
        self.set_i(OFFCUT_NUMBERS + 0x200, 6);
        self.set_i(OFFCUT_NUMBERS + 0x204, 4);
        self.set_i(PART_NAMES + 0x810, 2);
        self.set_i(PART_NAMES + 0x814, 41);
        self.set_i(PART_STREAM + 8, 2);
        self.put_page(PART_NAMES + 0x814, 1, PART_STREAM);
        self.set_i(PART_STREAM + 0x814, 1);
        self.set_i(LAST_PAIR + 0x48, -1);
        for at in [
            TORCH_MODE,
            TORCH_MODE + 4,
            CHECKS + 0x28010,
            CHECKS + 0x28018,
            SCORING,
        ] {
            self.set_i(at, 1);
        }
    }

    fn set_options(&mut self, o: &Options) {
        let at = |k: Ptr| NEST_OPTIONS + k;
        for (k, v) in [
            (0, o.kerf),
            (4, o.thickness.max(0.0)),
            (8, o.separation),
            (12, (o.frame - o.separation) + o.kerf),
            (0x1c, o.density),
            (0x24, o.offcut_cost),
            (0x5c, 0.5),
            (0x84, o.separation),
            (0x88, o.frame),
            (0x9c, o.separation),
            (0xa0, o.separation),
            (0xa8, o.frame + o.kerf),
            (0xac, o.frame + o.kerf),
        ] {
            self.set_f(at(k), v);
        }
        let tol = self.f(CONSTS + 36);
        for k in [4, 0x1c] {
            if self.f(at(k)) < tol {
                self.set_f(at(k), 1.0);
            }
        }
        for (k, v) in [
            (0x2c, 1),
            (0x30, o.sheet_choice),
            (0x34, o.turns),
            (SHORTEST, o.min_time),
            (LONGEST, o.max_time),
            (0x40, o.sheet_use),
            (0x44, o.offcut_use),
            (0x48, 1),
            (0x4c, 1),
            (0x50, o.stack.max(1)),
            (0x54, 1),
            (0x58, 1000),
            (0x424, (-o.stack).max(0)),
            (0x64, 200),
            (0x6c, o.min_offcut[0]),
            (0x70, o.min_offcut[1]),
            (0x74, o.min_offcut[2]),
            (0x78, 1),
            (0x7c, 1),
            (0x80, 1),
            (0xb0, 1),
            (0x2c8, o.sequences.len() as i32),
            (0x2cc, o.costs.len() as i32),
        ] {
            self.set_i(at(k), v);
        }
        for (k, v) in o.sequences.iter().enumerate() {
            self.set_h(at(0x2b0 + 2 * k as Ptr), *v);
        }
        for (k, v) in o.costs.iter().enumerate() {
            self.set_h(at(0x2bc + 2 * k as Ptr), *v);
        }
        self.set_f(at(0x60), o.grain_turn);
        let usual = 3;
        self.set_i(START_CORNER, usual);
        let corner = if (1..=5).contains(&o.corner) {
            o.corner
        } else {
            usual
        };
        if corner == 5 {
            self.set_i(START_CORNER, 5);
        }
        self.set_i(FIT_EDGE_MODE, if corner == 5 { usual } else { corner });
        for p in [GRAIN_CONTROL, GRAIN_CONTROL_HELD] {
            self.set_i(p, i32::from(o.grain_control));
        }
    }

    /// Lists the kits and their quantities.
    fn set_kits(&mut self, kits: &[Kit], o: &Options) {
        for (page, list) in kits.chunks(KITS_PER_PAGE).enumerate() {
            for (k, kit) in list.iter().enumerate() {
                let s = k as Ptr + 1;
                let word = |at: Ptr| KITS + at + 4 * s;
                let half = |at: Ptr| KITS + at + 2 * s;
                let blank = self.string("part");
                let name = self.string(&kit.name);
                self.set_i(word(0x65c), blank);
                self.set_i(word(0x674), blank);
                self.set_i(word(0x68c), name);
                self.set_i(word(0x6a4), blank);
                let note = self.string("1;");
                self.set_i(word(0x6bc), note);
                let mut turn = kit.turn;
                if o.grain_control {
                    turn -= o.grain_turn;
                }
                let mut turns = kit.turns & o.turns & 7;
                if turns == 6 {
                    // Half and three quarter turns alone: the same as a quarter and a half
                    // turn from half a turn on.
                    turns = 3;
                    turn += 180.0;
                }
                self.set_f(word(0x614), turn);
                self.set_f(word(0x62c), kit.deviation);
                let step = if kit.increment < self.f(CONSTS + 36) {
                    1.0
                } else {
                    kit.increment
                };
                self.set_f(word(0x644), step);
                self.set_h(half(0x6e2), turns as i16);
                self.set_h(half(0x6d6), kit.quantity as i16);
                let priority = if kit.priority < 0 {
                    1000 - kit.priority
                } else {
                    kit.priority
                };
                self.set_h(half(0x6ee), priority as i16);
                self.m.set_b(KITS + 0x7bd + s, 1);
                self.list_priority(priority, page * KITS_PER_PAGE + k == 0);
            }
            self.put_page(UNIT_ITEMS, page as i32 + 1, KITS);
        }
        let last = pages(kits.len(), KITS_PER_PAGE);
        for (k, v) in [(0x800, 1), (0x804, last), (0x80c, kits.len() as i32)] {
            self.set_i(KITS + k, v);
        }
        // Quantities: as asked for, a copy, and three more sets that all start as the first
        // page.
        let n = pages(kits.len(), COUNTS_PER_PAGE);
        let mut total = 0;
        for page in (0..n as usize).rev() {
            for k in 0..COUNTS_PER_PAGE {
                let q = kits
                    .get(page * COUNTS_PER_PAGE + k)
                    .map_or(0, |v| v.quantity);
                total += i32::from(q as i16).max(0);
                self.set_h(QTY_PAGE + 2 * k as Ptr, q as i16);
            }
            for set in 0..2 {
                self.put_page(UNIT_COUNTS, page as i32 + 1 + set * n, QTY_PAGE);
            }
        }
        for rec in 2 * n + 1..=5 * n {
            self.put_page(UNIT_COUNTS, rec, QTY_PAGE);
        }
        for (k, v) in [
            (0x810, 1),
            (0x808, 1 + n),
            (0x80c, 1 + 2 * n),
            (0x804, 1 + 3 * n),
            (0x800, 1 + 4 * n),
            (0x81c, total),
            (0x824, total),
            (0x828, 1),
            (0x82c, kits.len() as i32),
        ] {
            self.set_i(QTY_PAGE + k, v);
        }
    }

    /// Adds `v` to the rising list of priorities.
    fn list_priority(&mut self, v: i32, first: bool) {
        let count = PRIORITIES + 60_012;
        let at = |k: i32| PRIORITIES + 8 + 4 * k as Ptr;
        if first {
            self.set_i(count, 0);
        }
        let n = self.i(count);
        let mut k = 1;
        while k <= n && self.i(at(k)) < v {
            k += 1;
        }
        if k <= n && self.i(at(k)) == v {
            return;
        }
        for j in (k..=n).rev() {
            let w = self.i(at(j));
            self.set_i(at(j + 1), w);
        }
        self.set_i(at(k), v);
        self.set_i(count, n + 1);
    }

    /// Lists the sheets and their counts.
    fn set_sheets(&mut self, sheets: &[Sheet], kits: usize) {
        let first = pages(kits, KITS_PER_PAGE) + 1;
        for (page, list) in sheets.chunks(PLATES_PER_PAGE).enumerate() {
            for (k, sheet) in list.iter().enumerate() {
                let s = k as Ptr;
                let number = page * PLATES_PER_PAGE + k + 1;
                let id = self.string(&format!("sheet {number}"));
                let shape = if sheet.pieces.is_empty() {
                    self.string("")
                } else {
                    self.string(&format!("sheet shape {number}"))
                };
                let blank = self.string("");
                for (at, v) in [
                    (0x1e0, id),
                    (0x240, shape),
                    (0x2a0, shape),
                    (0x300, blank),
                    (0x360, blank),
                ] {
                    self.set_i(PLATES + at + 4 * s, v);
                }
                for (at, v) in [
                    (0xc0, sheet.length),
                    (0x120, sheet.width),
                    (0x180, sheet.cost),
                ] {
                    self.set_f(PLATES + at + 4 * s, v);
                }
                self.set_h(PLATES + 0x3c0 + 2 * s, sheet.quantity as i16);
                for (j, v) in sheet.trims.into_iter().enumerate() {
                    self.set_f(PLATES + 0x5a0 + 16 * s + 4 * j as Ptr, v);
                }
                self.m.set_b(
                    PLATES + 0x798 + s,
                    if sheet.pieces.is_empty() {
                        sheet.edge
                    } else {
                        sheet.edge.max(2)
                    },
                );
            }
            self.put_page(UNIT_ITEMS, first + page as i32, PLATES);
        }
        for (k, v) in [(0, first), (4, first), (12, sheets.len() as i32)] {
            self.set_i(PLATES + 0x800 + k, v);
        }
        let first = 1 + 5 * pages(kits, COUNTS_PER_PAGE);
        for (page, list) in sheets.chunks(512).enumerate() {
            for k in 0..512 {
                let q = list.get(k).map_or(0, |v| v.quantity);
                self.set_h(SHEET_COUNTS + 0x400 + 2 * k as Ptr, q as i16);
            }
            self.put_page(UNIT_COUNTS, first + page as i32, SHEET_COUNTS);
        }
        let last = first + pages(sheets.len(), 512) - 1;
        for (k, v) in [(0x804, first), (0x808, last), (0x80c, sheets.len() as i32)] {
            self.set_i(SHEET_COUNTS + k, v);
        }
    }

    /// Loads every kit's shapes: arcs and splines made straight, the shapes and their points
    /// stored, the kit's areas, lengths, centres and boxes by orientation worked out. The
    /// sheets' own shapes, the other way round, follow them.
    fn load_shapes(&mut self, kits: &[Kit], sheets: &[Sheet]) -> Vec<Option<SheetShape>> {
        let k = Consts {
            pi: self.f(CONSTS + 24),
            two_pi: self.f(CONSTS + 32),
            tol: self.f(CONSTS + 36),
            unit: self.f(CONSTS + 40),
        };
        let ang = Angles {
            pi: self.m.d(CONSTS),
            half_pi: self.m.d(CONSTS + 8),
            two_pi: self.m.d(CONSTS + 16),
        };
        let angle = ang.pi / 30.0;
        let (sin, cos) = sincos_d(angle);
        self.m.set_d(ROTATION, angle);
        self.m.set_d(ROTATION + 8, cos);
        self.m.set_d(ROTATION + 16, sin);
        let step = Step { angle, cos, sin };

        let sheet_pages = pages(self.i(PLATES + 0x80c) as usize, PLATES_PER_PAGE);
        let part_first = self.i(PLATES + 0x800) + sheet_pages;
        let part_pages = (kits.len() as i32 * ITEMS_PER_KIT - 1) / PARTS_PER_PAGE as i32 + 1;
        for r in 0..part_pages {
            self.put_page(UNIT_ITEMS, part_first + r, PART_PAGE);
        }
        self.set_i(PART_PAGE + 0x800, part_first);
        self.set_i(PART_PAGE + 0x804, part_first - 1);

        let counts = pages(self.i(SHEET_COUNTS + 0x80c) as usize, 512);
        let shape_first = self.i(SHEET_COUNTS + 0x804) + counts;
        let point_first = part_first + part_pages;
        let mut shapes = Block::new(super::super::store::PAGE_LEN);
        shapes.set_i(0x800, shape_first);
        shapes.set_i(0x804, shape_first - 1);
        let mut points = Block::new(super::super::store::PAGE_LEN);
        points.set_i(0x800, point_first);
        points.set_i(0x808, point_first - 1);
        let units = [self.i(UNIT_COUNTS), self.i(UNIT_ITEMS)];
        let mut store = Store {
            shapes,
            points,
            units,
            records: std::collections::HashMap::new(),
            last: (0.0, 0.0, 0),
        };
        let text = Block::new(600_000);
        let mut slot = PARTS_PER_PAGE;
        let mut size = 0.0f32;
        for (page, list) in kits.chunks(KITS_PER_PAGE).enumerate() {
            self.get_page(UNIT_ITEMS, page as i32 + 1, KITS);
            let v = (self.i(PART_PAGE + 0x80c) as i16).wrapping_add(1);
            self.set_h(KITS + 0x7b0, v);
            for (j, kit) in list.iter().enumerate() {
                let s = j as Ptr;
                let shapes_before = store.shapes.i(0x80c);
                let mut boxes = [0.0f32; 60];
                let mut fan_block = Block::new(3424);
                fan_block.set_f(512, kit.deviation);
                fan_block.set_f(516, 1.0);
                fan_block.set_i(520, 1);
                let mut first = true;
                for at in [0, 0x18, 0x30, 0x48, 0x60, 0x72c, 0x744, 0x75c, 0x774] {
                    self.set_f(KITS + at + 4 * s, 0.0);
                }
                self.set_h(KITS + 0x720 + 2 * s, 0);
                for piece in &kit.pieces {
                    if slot < PARTS_PER_PAGE {
                        slot += 1;
                    } else {
                        slot = 1;
                        let held = self.i(PART_PAGE + 0x804);
                        if self.i(PART_PAGE + 0x808) != 0 {
                            self.put_page(UNIT_ITEMS, held, PART_PAGE);
                        }
                        self.set_i(PART_PAGE + 0x804, held + 1);
                        let v = (store.shapes.i(0x80c) as i16).wrapping_add(1);
                        self.set_h(PART_PAGE + 0x74e, v);
                        self.set_i(PART_PAGE + 0x808, 1);
                    }
                    let mut geo = geometry(piece);
                    let n = geo.n_shapes();
                    geo.compact_tables();
                    let w = geo.sbox(n, 0) - geo.sbox(n, 2);
                    let h = geo.sbox(n, 1) - geo.sbox(n, 3);
                    let side = if h <= w { w } else { h };
                    size = side * side;
                    geo.flatten_arcs(&k, &mut size);
                    let half = k.tol * 0.5;
                    geo.compress_splines(&k, half, k.tol, half, k.tol);
                    let mut sums = PartSums::default();
                    let mut cx = AddCtx {
                        k,
                        ang,
                        step,
                        step_boxes: &mut boxes,
                        steps: STEPS,
                        boxes: true,
                        fan: Fan {
                            blk: &mut fan_block,
                        },
                        text_lines: &text,
                        drop_small: false,
                        small_area: 0.0,
                    };
                    geo.add_shapes(&mut store, &mut cx, &mut sums, &mut first);
                    let p = slot as Ptr - 1;
                    for (at, v) in [
                        (0, sums.area),
                        (340, sums.perim),
                        (680, sums.extra_len),
                        (1020, sums.cx),
                        (1360, sums.cy),
                    ] {
                        self.set_f(PART_PAGE + at + 4 * p, v);
                    }
                    self.set_h(PART_PAGE + 1700 + 2 * p, sums.extra_count);
                    let shape_count = store.shapes.i(0x80c);
                    self.set_h(
                        PART_PAGE + 0x750 + 2 * p,
                        (shape_count as i16).wrapping_add(1),
                    );
                    let total = self.i(PART_PAGE + 0x80c) + 1;
                    self.set_i(PART_PAGE + 0x80c, total);
                    // The kit's totals: all its shapes, then its outer contour alone.
                    let outer = ((shape_count - 1) % 85) as Ptr;
                    let of = |at: Ptr| store.shapes.f(at + 4 * outer);
                    for (area, length, x, y, add) in [
                        (
                            0,
                            0x18,
                            0x75c,
                            0x774,
                            [sums.area, sums.perim, sums.cx, sums.cy],
                        ),
                        (
                            0x48,
                            0x60,
                            0x72c,
                            0x744,
                            [of(0), of(340), of(1020), of(1360)],
                        ),
                    ] {
                        let at = |k: Ptr| KITS + k + 4 * s;
                        let [a, l, cx, cy] = add;
                        let had = self.f(at(area));
                        let cx = had * self.f(at(x)) + a * cx;
                        let cy = a * cy + had * self.f(at(y));
                        let total = had + a;
                        self.set_f(at(area), total);
                        let v = self.f(at(length)) + l;
                        self.set_f(at(length), v);
                        let mean = |c: f32| if 0.0001 < total.abs() { c / total } else { c };
                        self.set_f(at(x), mean(cx));
                        self.set_f(at(y), mean(cy));
                    }
                    let v = self.f(KITS + 0x30 + 4 * s) + sums.extra_len;
                    self.set_f(KITS + 0x30 + 4 * s, v);
                    let v = self.h(KITS + 0x720 + 2 * s) + sums.extra_count;
                    self.set_h(KITS + 0x720 + 2 * s, v);
                }
                for (b, v) in boxes.into_iter().enumerate() {
                    self.set_f(KITS + 120 + 240 * s + 4 * b as Ptr, v);
                }
                self.set_h(KITS + 0x708 + 2 * s, kit.pieces.len() as i16);
                let shape_count = store.shapes.i(0x80c);
                self.set_h(KITS + 0x714 + 2 * s, (shape_count - shapes_before) as i16);
                let v = self.h(KITS + 0x7b0 + 2 * s) + kit.pieces.len() as i16;
                self.set_h(KITS + 0x7b2 + 2 * s, v);
            }
            self.put_page(UNIT_ITEMS, page as i32 + 1, KITS);
        }
        let mut shaped = Vec::new();
        for sheet in sheets {
            let mut shape = None;
            for piece in &sheet.pieces {
                let turned: Vec<_> = piece.iter().map(|c| reversed(c)).collect();
                let mut geo = geometry(&turned);
                let n = geo.n_shapes();
                let edge = [0, 1, 2, 3].map(|k| geo.sbox(n, k));
                geo.compact_tables();
                geo.flatten_arcs(&k, &mut size);
                let half = k.tol * 0.5;
                geo.compress_splines(&k, half, k.tol, half, k.tol);
                let mut fan_block = Block::new(3424);
                let mut sums = PartSums::default();
                let mut cx = AddCtx {
                    k,
                    ang,
                    step,
                    step_boxes: &mut [0.0f32; 60],
                    steps: STEPS,
                    boxes: false,
                    fan: Fan {
                        blk: &mut fan_block,
                    },
                    text_lines: &text,
                    drop_small: false,
                    small_area: 0.0,
                };
                geo.add_shapes(&mut store, &mut cx, &mut sums, &mut true);
                shape = Some(SheetShape {
                    sums,
                    high: [edge[0], edge[1]],
                    low: [edge[2], edge[3]],
                    shapes: store.shapes.i(0x80c),
                });
            }
            shaped.push(shape);
        }
        self.set_f(NEST_OPTIONS + 0x90, size);
        // The pages still open go to their files; the engine's copies are kept.
        let shape_rec = store.shapes.i(0x804);
        let point_rec = store.points.i(0x808);
        let page = |b: &Block| b.raw()[..RECORD_LEN].to_vec();
        store
            .records
            .insert((units[0], shape_rec), page(&store.shapes));
        store
            .records
            .insert((units[1], point_rec), page(&store.points));
        store.shapes.set_i(0x808, 0);
        store.points.set_i(0x80c, 0);
        for ((unit, rec), data) in store.records {
            let file = self.files.entry(unit).or_default();
            let at = (rec as usize - 1) * RECORD_LEN;
            if file.len() < at + RECORD_LEN {
                file.resize(at + RECORD_LEN, 0);
            }
            file[at..at + RECORD_LEN].copy_from_slice(&data);
        }
        for (to, from) in [(SHAPE_PAGE, &store.shapes), (POINT_PAGE, &store.points)] {
            for (k, b) in from.raw().iter().enumerate() {
                self.m.set_b(to + k as Ptr, *b);
            }
        }
        shaped
    }

    /// Works out the sheets' areas, outlines and centres, and where each one's shapes start.
    fn finish_sheets(&mut self, sheets: &[Sheet], shapes: &[Option<SheetShape>]) {
        let first = self.i(PLATES + 0x800);
        let own: i32 = self.i(SHAPE_PAGE + 0x80c);
        let mut stored = shapes
            .iter()
            .flatten()
            .next()
            .map_or(own, |_| self.kit_shapes());
        for (page, list) in shapes.chunks(PLATES_PER_PAGE).enumerate() {
            let page = page as i32;
            self.get_page(UNIT_ITEMS, first + page, PLATES);
            self.set_i(PLATES + 0x808, 1);
            self.set_h(PLATES + 0x7b0, (stored as i16).wrapping_add(1));
            for (s, shape) in list.iter().enumerate() {
                let s = s as Ptr;
                let l = self.f(PLATES + 0xc0 + 4 * s);
                let w = self.f(PLATES + 0x120 + 4 * s);
                let mut fields = vec![
                    (0, l * w),
                    (0x60, l + w + l + w),
                    (0x420, l * 0.5),
                    (0x480, w * 0.5),
                ];
                if let Some(v) = shape {
                    stored = v.shapes;
                    fields = vec![
                        (0, v.sums.area),
                        (0x60, v.sums.perim),
                        (0x420, v.sums.cx),
                        (0x480, v.sums.cy),
                        (0xc0, v.high[0] - v.low[0]),
                        (0x120, v.high[1] - v.low[1]),
                        (0x4e0, v.low[0]),
                        (0x540, v.low[1]),
                    ];
                }
                for (at, v) in fields {
                    self.set_f(PLATES + at + 4 * s, v);
                }
                self.set_h(PLATES + 0x7b2 + 2 * s, (stored as i16).wrapping_add(1));
            }
            self.set_i(PLATES + 0x804, first + page);
            // The last page stays open, to be written when another is wanted.
            if page + 1 < pages(sheets.len(), PLATES_PER_PAGE) {
                self.put_page(UNIT_ITEMS, first + page, PLATES);
            }
        }
    }

    /// The shapes of all kits.
    fn kit_shapes(&self) -> i32 {
        let parts = self.i(PART_PAGE + 0x80c);
        let last = (parts - 1) % PARTS_PER_PAGE as i32;
        i32::from(self.h(PART_PAGE + 0x750 + 2 * last as Ptr)) - 1
    }

    /// The box of a kit (its boxes at `boxes`) over the turns from `*from` on: the end of
    /// the stretch it holds for, the start of the next and the box's size.
    fn next_turns(&self, from: f32, to: f32, step: f32, boxes: Ptr) -> (f32, f32, f32, f32) {
        let wide = (90 / STEPS) as f32;
        let times = if step < wide {
            ((wide / step + 0.99999) as i32) as f32
        } else {
            0.0
        };
        let mut end = step * times + from;
        if to <= end {
            end = to;
        }
        let next = (times + 1.0) * step + from;
        let mut mid = (from + end) * 0.5;
        while 360.0 <= mid {
            mid -= 360.0;
        }
        while mid < 0.0 {
            mid += 360.0;
        }
        let n = (mid / wide + 1.0) as i32;
        let (quarter, rest) = (n / STEPS, n % STEPS);
        let slot = if rest == 0 { STEPS } else { rest };
        let b: [f32; 4] =
            std::array::from_fn(|k| self.f(boxes + 16 * (slot as Ptr - 1) + 4 * k as Ptr));
        let (xh, yh, xl, yl) = match quarter & 3 {
            0 => (b[0], b[1], b[2], b[3]),
            1 => (-b[3], b[0], -b[1], b[2]),
            2 => (-b[2], -b[3], -b[0], -b[1]),
            _ => (b[3], -b[0], b[1], -b[2]),
        };
        (end, next, xh - xl, yh - yl)
    }

    /// Builds the six orders kits are tried in: by outer area, box area, box diagonal,
    /// length, width and as listed, each within rising priority.
    fn set_sequences(&mut self, kits: usize) {
        let mut rec = (self.i(POINT_PAGE + 0x804) - 1) / 93 + self.i(POINT_PAGE + 0x800);
        for order in 1..=6 {
            let first = rec + 1;
            let mut all: Vec<Entry> = Vec::new();
            for page in 0..pages(kits, KITS_PER_PAGE) {
                self.get_page(UNIT_ITEMS, page + 1, KITS);
                self.set_i(KITS + 0x804, page + 1);
                let done = page as usize * KITS_PER_PAGE;
                for k in 0..(kits - done).min(KITS_PER_PAGE) {
                    let s = k as Ptr;
                    let word = |e: &Self, at: Ptr| e.f(KITS + at + 4 * s);
                    let off = word(self, 0x630).abs();
                    let (from, to) = (word(self, 0x618) - off, word(self, 0x618) + off);
                    let turns = self.h(KITS + 0x6e4 + 2 * s) * 2 + 1;
                    let priority = self.h(KITS + 0x6fc + 2 * s) + self.h(KITS + 0x6f0 + 2 * s);
                    let entry = |turns: i16, key: f32, from: f32, to: f32| Entry {
                        kit: (done + k + 1) as i16,
                        turns,
                        key,
                        from,
                        to,
                        priority,
                    };
                    match order {
                        1 => all.push(entry(turns, word(self, 0x48), from, to)),
                        6 => {
                            let key = if all.is_empty() {
                                SEQUENCE_ROOM
                            } else {
                                (all.len() as i32 - 1) % SEQUENCE_ROOM + 1
                            };
                            all.push(entry(turns, key as f32, from, to));
                        }
                        _ => {
                            let step = word(self, 0x648);
                            let boxes = KITS + 120 + 240 * s;
                            let mut at = from;
                            loop {
                                let (end, next, w, h) = self.next_turns(at, to, step, boxes);
                                match order {
                                    2 => all.push(entry(turns, w * h, at, end)),
                                    3 => {
                                        all.push(entry(turns, (w * w + h * h).sqrt(), at, end));
                                    }
                                    _ => {
                                        // Upright turns by one side first, turns on the side
                                        // by the other.
                                        let (a, b) = if order == 4 { (w, h) } else { (h, w) };
                                        all.push(entry(turns & 0x15, a * 1000.0 + b, at, end));
                                        let turned = turns & 0x1a;
                                        if turned != 0 {
                                            all.push(entry(turned, b * 1000.0 + a, at, end));
                                        }
                                    }
                                }
                                if to < next {
                                    break;
                                }
                                at = next;
                            }
                        }
                    }
                }
            }
            let count = all.len() as i32;
            let mut list: Vec<Vec<Entry>> = all
                .chunks(SEQUENCE_ROOM as usize)
                .map(<[Entry]>::to_vec)
                .collect();
            for page in &mut list {
                sort_page(page);
            }
            if order != 6 {
                merge_all(&mut list);
            }
            for (k, page) in list.iter().enumerate() {
                for (j, e) in page.iter().enumerate() {
                    let j = j as Ptr;
                    self.set_h(SEQUENCE_PAGE + 2 * j, e.kit);
                    self.set_h(SEQUENCE_PAGE + 226 + 2 * j, e.turns);
                    self.set_f(SEQUENCE_PAGE + 452 + 4 * j, e.key);
                    self.set_f(SEQUENCE_PAGE + 904 + 8 * j, e.from);
                    self.set_f(SEQUENCE_PAGE + 908 + 8 * j, e.to);
                    self.set_h(SEQUENCE_PAGE + 1808 + 2 * j, e.priority);
                }
                self.put_page(UNIT_ITEMS, first + k as i32, SEQUENCE_PAGE);
            }
            rec = (count - 1) / SEQUENCE_ROOM + first;
            self.set_i(SEQUENCES - 4 + 4 * order, count);
            self.set_i(SEQUENCES + 20 + 4 * order, first);
            self.set_i(SEQUENCES + 60, rec);
            self.set_i(SEQUENCES + 72, order as i32);
        }
        self.set_i(SAVED_STORES, rec + 1);
    }

    /// Empties the pick pages, which follow the shapes in their file.
    fn set_picks(&mut self) {
        let shapes = self.i(SHAPE_PAGE + 0x80c);
        let first = (shapes - 1) / 85 + 1 + self.i(SHAPE_PAGE + 0x800);
        for (k, v) in [(2048, -0.5), (2052, -1.0), (2064, 1.0), (2068, 1.0)] {
            self.set_f(PICKS + k, v);
        }
        for (k, v) in [
            (2208, first),
            (2212, first + 1),
            (2072, first + 2),
            (2076, first + 3),
        ] {
            self.set_i(PICKS + k, v);
        }
        self.set_h(PICKS + 2296, 1);
        self.set_h(PICKS + 2298, 1);
        let end = first + PICK_RECORDS;
        self.set_i(UNIT_COUNTS + 0x21c, end);
        self.put_page(UNIT_COUNTS, end, PICKS);
    }

    /// Runs a job that is set up. With a longest time below the shortest, each order and each
    /// cost rule is first tried on the whole job by itself and with each of the others.
    pub(crate) fn run_job(&mut self) {
        let (orders, rules) = (NEST_OPTIONS + 0x2b0, NEST_OPTIONS + 0x2bc);
        let (n_orders, n_rules) = (NEST_OPTIONS + 0x2c8, NEST_OPTIONS + 0x2cc);
        let one = self.int(1);
        let stop = self.int(0);
        let mut passes = Vec::new();
        if self.i(NEST_OPTIONS + LONGEST) < self.i(NEST_OPTIONS + SHORTEST) {
            let each = |n: i32| 0..n.max(0) as Ptr;
            for i in each(self.i(n_orders)) {
                passes.push((orders + 2 * i, one, rules, n_rules));
                for j in each(self.i(n_rules)) {
                    passes.push((orders + 2 * i, one, rules + 2 * j, one));
                }
            }
            for j in each(self.i(n_rules)) {
                passes.push((orders, n_orders, rules + 2 * j, one));
            }
        }
        for (seqs, nseq, costs, ncost) in passes {
            self.nest_sheets(seqs, nseq, costs, ncost, stop);
            if self.ran_out_of_points() || self.fault.is_some() {
                return;
            }
            self.restart_list(one);
            if 4 < self.i(stop) {
                return;
            }
        }
        self.nest_sheets(orders, n_orders, rules, n_rules, stop);
        self.restart_list(one);
    }

    /// Whether an outline outgrew its room.
    pub(crate) fn ran_out_of_points(&self) -> bool {
        self.i(POINT_OVERFLOW) != 0
    }
}
