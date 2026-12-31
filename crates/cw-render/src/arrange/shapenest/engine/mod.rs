//! The nester's storage, its record files and its call frames.
//!
//! The nester passes every argument by reference and keeps nearly all of its state in
//! fixed common storage whose arrays are addressed with the same offsets in every routine,
//! overlapping where the layout makes them overlap. The engine keeps one byte memory laid
//! out the same way: its initialised statics and constants, then the common storage, then
//! a stack for the locals routines pass to one another. An argument is an offset into that
//! memory ([`Ptr`]), so aliasing between arguments and storage behaves exactly as it does
//! in the nester. The constants below name slots by byte offset into the memory.
//!
//! Pages of shapes, points, parts and plates are swapped through direct-access files of
//! fixed-length records; the engine keeps each file's bytes in memory by file unit.

use std::collections::HashMap;

use super::arcs::{Consts, turn_angle};
use super::mem::Block;

mod angle;
mod breaks;
mod build;
mod clear;
mod clip;
mod contour;
mod corners;
mod cross;
mod depth;
mod fit;
mod inter;
mod io;
pub(crate) mod job;
mod lanes;
pub(crate) mod layout;
mod merge;
mod nest;
mod offset;
mod outline;
mod overlap;
mod pairs;
mod pick;
mod place;
mod region;
pub(crate) mod results;
mod save;
mod segs;
mod sequence;
mod sheets;
mod side;
mod slide;
mod split;
mod text;
mod untangle;

/// An offset into the engine memory.
pub(crate) type Ptr = isize;

/// Bytes of the statics, constants and common storage.
pub(crate) const STORAGE_LEN: usize = 0x0120_e490;
/// Bytes of the call stack that follows the storage.
pub(crate) const STACK_LEN: usize = 0x0100_0000;
/// Bytes of the engine memory.
pub(crate) const MEM_LEN: usize = STORAGE_LEN + STACK_LEN;
/// Bytes of one record of the direct-access files.
pub(crate) const RECORD_LEN: usize = 2048;

/// Offset of the start of the common storage.
pub(crate) const COMMON: Ptr = 0x1b000;
pub(crate) use layout::CONSTS;

/// The nester's state.
#[derive(Clone)]
pub(crate) struct Engine {
    /// Statics, common storage and stack.
    pub(crate) m: Block,
    /// Lowest offset in use on the stack; frames grow downward from the end of memory.
    pub(crate) sp: Ptr,
    /// File contents by file unit.
    pub(crate) files: HashMap<i32, Vec<u8>>,
    /// The first error that ends the run (a record past the end of its file and the like);
    /// the run's results are not used once it is set.
    pub(crate) fault: Option<String>,
    /// What the nester leaves in the stack words a contour start reads without
    /// setting (see [`Engine::first_contour`]).
    pub(crate) contour_leftover: contour::Leftover,
    /// The sheet (its name in the string pool) whose saved outlines are open.
    pub(crate) outlines_of: Option<i32>,
    /// The clock the run's time limits go by (seconds). Without one no time passes and every
    /// try is made, whatever the limits.
    pub(crate) clock: Option<fn() -> i32>,
}

impl Default for Engine {
    fn default() -> Self {
        Self::new()
    }
}

impl Engine {
    /// A zeroed engine with an empty stack.
    pub(crate) fn new() -> Self {
        Self {
            m: Block::new(MEM_LEN),
            sp: MEM_LEN as Ptr,
            files: HashMap::new(),
            fault: None,
            contour_leftover: contour::Leftover::default(),
            outlines_of: None,
            clock: None,
        }
    }

    /// Reserves `n` zeroed bytes of stack (8-byte aligned) and returns their offset; give
    /// them back with [`Engine::release`] and the [`Engine::mark`] taken before.
    pub(crate) fn alloc(&mut self, n: usize) -> Ptr {
        let n = n.div_ceil(8) * 8;
        self.sp -= n as Ptr;
        assert!(self.sp >= STORAGE_LEN as Ptr, "engine stack exhausted");
        for k in 0..n as Ptr {
            self.m.set_b(self.sp + k, 0);
        }
        self.sp
    }

    /// The current stack mark.
    pub(crate) fn mark(&self) -> Ptr {
        self.sp
    }

    /// Releases the stack back to `mark`.
    pub(crate) fn release(&mut self, mark: Ptr) {
        self.sp = mark;
    }

    /// A stack slot holding the `i32` `v`.
    pub(crate) fn int(&mut self, v: i32) -> Ptr {
        let p = self.alloc(4);
        self.m.set_i(p, v);
        p
    }

    /// A stack slot holding the `f32` `v`.
    pub(crate) fn real(&mut self, v: f32) -> Ptr {
        let p = self.alloc(4);
        self.m.set_f(p, v);
        p
    }

    /// The `i32` at `p`.
    pub(crate) fn i(&self, p: Ptr) -> i32 {
        self.m.i(p)
    }

    /// Stores the `i32` `v` at `p`.
    pub(crate) fn set_i(&mut self, p: Ptr, v: i32) {
        self.m.set_i(p, v);
    }

    /// The `f32` at `p`.
    pub(crate) fn f(&self, p: Ptr) -> f32 {
        self.m.f(p)
    }

    /// Stores the `f32` `v` at `p`.
    pub(crate) fn set_f(&mut self, p: Ptr, v: f32) {
        self.m.set_f(p, v);
    }

    /// The `i16` at `p`.
    pub(crate) fn h(&self, p: Ptr) -> i16 {
        self.m.h(p)
    }

    /// Stores the `i16` `v` at `p`.
    pub(crate) fn set_h(&mut self, p: Ptr, v: i16) {
        self.m.set_h(p, v);
    }

    /// The single-precision run-time constants.
    pub(crate) fn consts(&self) -> Consts {
        Consts {
            pi: self.f(CONSTS + 24),
            two_pi: self.f(CONSTS + 32),
            tol: self.f(CONSTS + 36),
            unit: self.f(CONSTS + 40),
        }
    }

    /// The signed area under the polyline of `*n` points at `xs`, `ys` (`f32` each) with
    /// point kinds at `kinds` (`i16` each), stored at `out`. Each arc stretch adds the
    /// sector its turn covers: a point of kind ±1 makes the stretch from it to the next
    /// point an arc turning that way.
    pub(crate) fn polyline_area(&mut self, xs: Ptr, ys: Ptr, kinds: Ptr, n: Ptr, out: Ptr) {
        let k = self.consts();
        self.set_f(out, 0.0);
        let n = self.i(n);
        // The previous stretch's direction; an arc can only follow a first stretch, which
        // sets it, so its starting value is never used by a well-formed polyline.
        let (mut pdx, mut pdy) = (0.0f32, 0.0f32);
        let mut i: Ptr = 2;
        while i as i32 <= n {
            let dx = self.f(xs + 4 * (i - 1)) - self.f(xs + 4 * (i - 2));
            let y1 = self.f(ys + 4 * (i - 1));
            let y0 = self.f(ys + 4 * (i - 2));
            let dy = y1 - y0;
            self.set_f(out, (y1 + y0) * 0.5 * dx + self.f(out));
            if self.h(kinds + 2 * (i - 1)) == 0 {
                let turn = self.h(kinds + 2 * (i - 2));
                if turn.wrapping_abs() == 1 {
                    let mut a = if turn < 1 {
                        turn_angle(&k, dx, dy, pdx, pdy)
                    } else {
                        turn_angle(&k, pdx, pdy, dx, dy)
                    };
                    if a.abs() < 0.001 {
                        a = k.two_pi;
                    }
                    let v = (dx * dx + dy * dy) * a * f32::from(turn) * 0.5 + self.f(out);
                    self.set_f(out, v);
                }
            }
            pdx = dx;
            pdy = dy;
            i += 1;
        }
    }
}

/// The result of a routine run by [`dev_call`].
#[doc(hidden)]
#[derive(Clone, Copy, Debug, Default)]
pub struct DevResult {
    /// Integer result, if the routine has one.
    pub int: Option<i64>,
    /// Floating-point result, if the routine has one.
    pub real: Option<f32>,
}

/// Runs the ported routine `name` on engine memory `mem` ([`MEM_LEN`] bytes) and the
/// files `files` (contents by unit) with its arguments `args` (offsets into memory), the
/// stack in use from `sp` up (comparison tooling only).
#[doc(hidden)]
pub fn dev_call(
    name: &str,
    mem: &mut Vec<u8>,
    files: &mut HashMap<i32, Vec<u8>>,
    args: &[isize],
    sp: isize,
) -> DevResult {
    let mut e = Engine {
        m: Block::from_raw(mem, MEM_LEN),
        sp,
        files: std::mem::take(files),
        fault: None,
        contour_leftover: contour::Leftover::default(),
        outlines_of: None,
        clock: None,
    };
    let a = |i: usize| args[i];
    let mut r = DevResult::default();
    match name {
        "polyline_area" => e.polyline_area(a(0), a(1), a(2), a(3), a(4)),
        "box_corner" => e.box_corner(a(0), a(1), a(2), a(3)),
        "corner_next" => e.corner_next(a(0), a(1), a(2)),
        "insert_break" => e.insert_break(a(0), a(1), a(2), a(3), a(4)),
        "clip_breaks" => e.clip_breaks(a(0), a(1), a(2), a(3), a(4), a(5), a(6)),
        "score_fit" => e.score_fit(
            a(0),
            a(1),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
            a(13),
            a(14),
        ),
        "best_of_two" => e.best_of_two(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
            a(13),
            a(14),
            a(15),
            a(16),
            a(17),
            a(18),
            a(19),
            a(20),
            a(21),
            a(22),
            a(23),
        ),
        "cross_at" => {
            let v = e.cross_at(a(0), a(1), a(2), a(3), a(4), a(5), a(6));
            r.int = Some(i64::from(v));
        }
        "arc_cross" => e.arc_cross(a(0), a(1), a(2), a(3), a(4), a(5)),
        "best_on_stretch" => e.best_on_stretch(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            [
                a(9),
                a(10),
                a(11),
                a(12),
                a(13),
                a(14),
                a(15),
                a(16),
                a(17),
                a(18),
                a(19),
                a(20),
            ],
            a(21),
            a(22),
            a(23),
            a(24),
            a(25),
        ),
        "best_on_segment" => e.best_on_segment(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
            a(13),
            a(14),
            a(15),
            a(16),
            a(17),
            a(18),
        ),
        "pick_best_position" => {
            let v = e.pick_best_position(a(0), a(1));
            r.int = Some(i64::from(v));
        }
        "read_record" => e.read_record(a(0), a(1), a(2), a(3), a(4)),
        "write_record" => e.write_record(a(0), a(1), a(2), a(3), a(4)),
        "page_to" => {
            let v = e.page_to(
                a(0),
                a(1),
                a(2),
                a(3),
                a(4),
                a(5),
                a(6),
                a(7),
                a(8),
                a(9),
                a(10),
            );
            r.int = Some(i64::from(v));
        }
        "trimmed_len" => {
            let v = e.trimmed_len(a(0), args[1] as i32);
            r.int = Some(i64::from(v));
        }
        "is_named" => {
            let v = e.is_named(a(0), args[1] as i32);
            r.int = Some(i64::from(v));
        }
        "plate_named" => {
            let v = e.plate_named(a(0));
            r.int = Some(i64::from(v));
        }
        "pool_string" => e.pool_string(a(0), a(1), args[2] as i32),
        "line_cross" => {
            let v = e.line_cross(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7));
            r.int = Some(i64::from(v));
        }
        "seg_cross" => {
            let v = e.seg_cross(a(0), a(1), a(2), a(3), a(4), a(5));
            r.int = Some(i64::from(v));
        }
        "line_arc" => {
            let v = e.line_arc(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7), a(8), a(9));
            r.int = Some(i64::from(v));
        }
        "arc_arc" => {
            let v = e.arc_arc(
                a(0),
                a(1),
                a(2),
                a(3),
                a(4),
                a(5),
                a(6),
                a(7),
                a(8),
                a(9),
                a(10),
                a(11),
            );
            r.int = Some(i64::from(v));
        }
        "clip_step" => {
            let v = e.clip_step(a(0), a(1), a(2), a(3), a(4), a(5), a(6));
            r.int = Some(i64::from(v));
        }
        "step_meets" => {
            let v = e.step_meets(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7));
            r.int = Some(i64::from(v));
        }
        "holds" => {
            let v = e.holds(
                a(0),
                a(1),
                a(2),
                a(3),
                a(4),
                a(5),
                a(6),
                a(7),
                a(8),
                a(9),
                a(10),
            );
            r.int = Some(i64::from(v));
        }
        "vertical_crossings" => e.vertical_crossings(a(0), a(1), a(2), a(3), a(4), a(5), a(6)),
        "outlines_overlap" => {
            let v = e.outlines_overlap(
                a(0),
                a(1),
                a(2),
                a(3),
                a(4),
                a(5),
                a(6),
                a(7),
                a(8),
                a(9),
                a(10),
                a(11),
            );
            r.int = Some(i64::from(v));
        }
        "run_point" => {
            let v = e.run_point(a(0), a(1), a(2), a(3), a(4), a(5), a(6));
            r.int = Some(i64::from(v));
        }
        "load_shape_points" => e.load_shape_points(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
            a(13),
            a(14),
            a(15),
        ),
        "grow_box" => e.grow_box(a(0), a(1), a(2), a(3), a(4)),
        "load_kit_outlines" => e.load_kit_outlines(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
        ),
        "ray_gauge" => e.ray_gauge(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7)),
        "push_point" => e.push_point(a(0), a(1), a(2), a(3), a(4)),
        "drop_repeats" => e.drop_repeats(a(0), a(1), a(2), a(3)),
        "offset_meet" => e.offset_meet(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
        ),
        "offset_outline" => e.offset_outline(a(0), a(1), a(2), a(3), a(4), a(5)),
        "clearance_on_page" => e.clearance_on_page(a(0), a(1), a(2), a(3)),
        "for_pages" => {
            let what = match args[9] {
                0 => io::PageStep::KitSets,
                1 => io::PageStep::MostPieces,
                2 => io::PageStep::ClearPlates,
                3 => io::PageStep::PickTotals,
                4 => io::PageStep::Clearance,
                5 => io::PageStep::UnionPicks,
                v => panic!("page routine {v} not ported"),
            };
            e.for_pages(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7), a(8), what);
        }
        "kit_sets_on_page" => e.kit_sets_on_page(a(0), a(1), a(2), a(3)),
        "most_pieces_on_page" => e.most_pieces_on_page(a(0), a(1), a(2), a(3)),
        "pick_totals_on_page" => e.pick_totals_on_page(a(0), a(1), a(2), a(3)),
        "clear_plate_page" => e.clear_plate_page(a(0), a(1)),
        "add_point" => e.add_point(a(0), a(1), a(2), a(3), a(4)),
        "shape_slot" => e.shape_slot(a(0), a(1), a(2)),
        "next_shape" => e.next_shape(a(0), a(1), a(2)),
        "write_point_pages" => e.write_point_pages(a(0), a(1), a(2)),
        "read_point_pages" => e.read_point_pages(a(0), a(1), a(2)),
        "shift_points" => e.shift_points(a(0), a(1), a(2)),
        "point_slot" => e.point_slot(a(0), a(1), a(2)),
        "next_point" => e.next_point(a(0), a(1), a(2)),
        "part_quantity" => {
            let v = e.part_quantity(a(0));
            r.int = Some(i64::from(v));
        }
        "copy_group" => {
            let page = |k: usize| region::ShapePage {
                a: a(k),
                b: a(k + 1),
                bx: a(k + 2),
                c: a(k + 3),
                d: a(k + 4),
                kind: a(k + 5),
                e: a(k + 6),
                f: a(k + 7),
                first: a(k + 8),
            };
            e.copy_group(
                page(0),
                a(9),
                a(10),
                a(11),
                a(12),
                page(13),
                a(22),
                a(23),
                a(24),
                a(25),
            );
        }
        "clip_steps" => e.clip_steps(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
            a(13),
        ),
        "clip_group" => e.clip_group(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
            a(13),
        ),
        "clip_turns" => e.clip_turns(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7)),
        "reset_store" => e.reset_store(a(0), a(1)),
        "unpack" => e.unpack(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7), a(8)),
        "pack" => e.pack(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7), a(8)),
        "save_store" => {
            let page = region::ShapePage {
                a: a(3),
                b: a(4),
                bx: a(5),
                c: a(6),
                d: a(7),
                kind: a(8),
                e: a(9),
                f: a(10),
                first: a(11),
            };
            e.save_store(a(0), a(1), a(2), page);
        }
        "save_store_regions" => {
            let page = region::ShapePage {
                a: a(4),
                b: a(5),
                bx: a(6),
                c: a(7),
                d: a(8),
                kind: a(9),
                e: a(10),
                f: a(11),
                first: a(12),
            };
            e.save_store_regions(a(0), a(1), a(2), a(3), page);
        }
        "load_store_regions" => {
            let page = region::ShapePage {
                a: a(3),
                b: a(4),
                bx: a(5),
                c: a(6),
                d: a(7),
                kind: a(8),
                e: a(9),
                f: a(10),
                first: a(11),
            };
            e.load_store_regions(a(0), a(1), a(2), page);
        }
        "load_saved_outline" => {
            let v = e.load_saved_outline(a(0), a(1), a(2), a(3));
            r.int = Some(i64::from(v));
        }
        "save_part_group" => {
            let page = region::ShapePage {
                a: a(6),
                b: a(7),
                bx: a(8),
                c: a(9),
                d: a(10),
                kind: a(11),
                e: a(12),
                f: a(13),
                first: a(14),
            };
            e.save_part_group(a(0), a(1), a(2), a(3), a(4), a(5), page);
        }
        "load_part_group" => {
            let page = region::ShapePage {
                a: a(6),
                b: a(7),
                bx: a(8),
                c: a(9),
                d: a(10),
                kind: a(11),
                e: a(12),
                f: a(13),
                first: a(14),
            };
            e.load_part_group(a(0), a(1), a(2), a(3), a(4), a(5), page, a(15), a(16));
        }
        "part_name_slot" => {
            let v = e.part_name_slot(a(0), args[1] as i32);
            r.int = Some(i64::from(v));
        }
        "part_turn_slot" => {
            let v = e.part_turn_slot(a(0), a(1), a(2), a(3), args[4] as i32);
            r.int = Some(i64::from(v));
        }
        "save_part_turns" => e.save_part_turns(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
            args[13] as i32,
            args[14] as i32,
        ),
        "has_part_turns" => {
            let v = e.has_part_turns(
                a(0),
                a(1),
                a(2),
                a(3),
                a(4),
                a(5),
                a(6),
                a(7),
                args[8] as i32,
                args[9] as i32,
            );
            r.int = Some(i64::from(v));
        }
        "restore_part_turns" => e.restore_part_turns(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
            args[13] as i32,
            args[14] as i32,
        ),
        "split_step" => e.split_step(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
        ),
        "split_shape" => e.split_shape(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
            a(13),
            a(14),
            a(15),
            a(16),
            a(17),
            a(18),
        ),
        "shape_depths" => {
            let side = |o: usize| depth::DepthSide {
                xs: a(o),
                ys: a(o + 1),
                kinds: a(o + 2),
                area: a(o + 3),
                bx: a(o + 4),
                depth: a(o + 5),
                first: a(o + 6),
                fx: a(o + 7),
                fy: a(o + 8),
                b: a(o + 9),
            };
            let (one, two) = (side(0), side(10));
            e.shape_depths(&one, &two, a(20), a(21), a(22), a(23), a(24), a(25));
        }
        "move_group" => {
            let page = |k: usize| region::ShapePage {
                a: a(k),
                b: a(k + 1),
                bx: a(k + 2),
                c: a(k + 3),
                d: a(k + 4),
                kind: a(k + 5),
                e: a(k + 6),
                f: a(k + 7),
                first: a(k + 8),
            };
            e.move_group(
                a(0),
                a(1),
                a(2),
                page(3),
                a(12),
                page(13),
                a(22),
                a(23),
                a(24),
            );
        }
        "sort_crossings" => {
            e.sort_crossings(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7), a(8), a(9))
        }
        "trace_outline" => {
            let line = merge::Points {
                x: a(0),
                y: a(1),
                k: a(2),
            };
            let cross = merge::Crossings {
                x: a(4),
                y: a(5),
                a: a(6),
                b: a(7),
                tag: a(8),
            };
            let out = merge::Points {
                x: a(11),
                y: a(12),
                k: a(13),
            };
            e.trace_outline(
                line,
                a(3),
                cross,
                a(9),
                a(10),
                out,
                a(14),
                a(15),
                a(16),
                a(17),
            );
        }
        "drop_bad_shapes" => {
            e.drop_bad_shapes(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7), a(8), a(9))
        }
        "quadrant" => {
            let v = angle::quadrant(e.f(a(0)), e.f(a(1)));
            r.int = Some(i64::from(v));
        }
        "turns_past" => {
            let v = angle::turns_past(e.f(a(0)), e.f(a(1)), e.f(a(2)), e.f(a(3)));
            r.int = Some(i64::from(v));
        }
        "bisector" => {
            let tol = e.f(layout::CONSTS + 0x24);
            let (x, y) = angle::bisector(e.f(a(0)), e.f(a(1)), e.f(a(2)), e.f(a(3)), tol);
            e.set_f(a(4), x);
            e.set_f(a(5), y);
        }
        "dot_cross" => {
            let (d, c) = angle::dot_cross(e.f(a(0)), e.f(a(1)), e.f(a(2)), e.f(a(3)), e.h(a(4)));
            e.set_f(a(5), d);
            e.set_f(a(6), c);
        }
        "line_distance" => {
            let p = |i: usize| [e.f(a(i)), e.f(a(i + 1)), e.f(a(i + 2))];
            r.real = Some(angle::line_distance(p(0), p(3), p(6), e.f(a(9))));
        }
        "sweep" => r.real = Some(e.sweep(e.f(a(0)), e.f(a(1)), e.f(a(2)), e.f(a(3)))),
        "run_area" => {
            let v = e.run_area(a(0), a(1), a(2), e.i(a(3)));
            e.set_f(a(4), v);
        }
        "sorted_place" => {
            let v = contour::sorted_place(&e, e.f(a(0)), a(1), e.i(a(2)));
            r.int = Some(i64::from(v));
        }
        "unit_direction" => {
            let tol = e.f(layout::CONSTS + 0x24);
            let (x, y, len) =
                contour::unit_direction(e.f(a(0)), e.f(a(1)), e.f(a(2)), e.f(a(3)), e.i(a(4)), tol);
            e.set_f(a(7), len);
            e.set_f(a(5), x);
            e.set_f(a(6), y);
        }
        "closing_turn" => {
            let v = e.closing_turn(a(0), a(1), a(3), a(4), a(5), a(6), a(7));
            r.int = Some(i64::from(v));
        }
        "steps_past" => {
            let (x1, y1, x2, y2) = (e.f(a(0)), e.f(a(1)), e.f(a(2)), e.f(a(3)));
            let v = e.steps_past(x1, y1, x2, y2, a(4), a(5), a(7), a(8), a(9), a(10));
            r.int = Some(i64::from(v));
        }
        "measure_outline" => e.measure_outline(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
        ),
        "next_contour" => {
            let v = e.next_contour(
                a(0),
                a(1),
                a(2),
                a(3),
                a(4),
                a(5),
                a(6),
                a(7),
                a(8),
                a(9),
                a(10),
                a(11),
            );
            r.int = Some(i64::from(v));
        }
        "first_contour" => {
            let v = e.first_contour(
                a(0),
                a(1),
                a(2),
                a(3),
                a(4),
                a(5),
                a(6),
                a(7),
                a(8),
                a(9),
                a(10),
                a(11),
                a(12),
                a(13),
            );
            r.int = Some(i64::from(v));
        }
        "trace_contour" => {
            let v = e.trace_contour(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7));
            r.int = Some(i64::from(v));
        }
        "side_point" => e.side_point(a(0), a(1), a(2), a(3), a(4), a(5), a(6)),
        "contain_depths" => e.contain_depths(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
        ),
        "rebuild_contours" => e.rebuild_contours(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
        ),
        "tick_merges" => e.tick_merges(),
        "merge_groups" => {
            let store = |k: usize| merge::Store {
                b: a(k),
                xs: a(k + 1),
                ys: a(k + 2),
                kinds: a(k + 3),
                page: region::ShapePage {
                    a: a(k + 4),
                    b: a(k + 5),
                    bx: a(k + 6),
                    c: a(k + 7),
                    d: a(k + 8),
                    kind: a(k + 9),
                    e: a(k + 10),
                    f: a(k + 11),
                    first: a(k + 12),
                },
            };
            e.merge_groups(store(0), store(13), store(26), a(39), a(40), a(41));
        }
        "grow_to" => e.grow_to(a(0), a(1), a(2)),
        "grow_by_arc" => e.grow_by_arc(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7)),
        "outline_box" => e.outline_box(a(0), a(1), a(2), a(3), a(4)),
        "reset_lanes" => e.reset_lanes(a(0)),
        "lane_page" => e.lane_page(a(0), a(1)),
        "lane_point" => e.lane_point(a(0), a(1), a(2), a(3), a(4)),
        "set_lane_point" => e.set_lane_point(a(0), a(1), a(2), a(3), a(4)),
        "lane_line" => e.lane_line(a(0), a(1), a(2), a(3), a(4), a(5), a(6)),
        "close_lanes" => e.close_lanes(),
        "corner_gap" => {
            let pair = |p: isize| [e.f(p), e.f(p + 4)];
            let (d, len) = corners::corner_gap(
                e.f(a(0)),
                e.f(a(1)),
                e.f(a(2)),
                e.f(a(3)),
                pair(a(4)),
                pair(a(5)),
            );
            e.set_f(a(6), d);
            e.set_f(a(7), len);
        }
        "offset_line_step" => {
            e.offset_line_step(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7), a(8))
        }
        "lane_arc" => e.lane_arc(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7), a(8), a(9)),
        "arc_splits" => e.arc_splits(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
        ),
        "lane_arc_pieces" => e.lane_arc_pieces(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
        ),
        "offset_arc_step" => e.offset_arc_step(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
        ),
        "sweep_along_line" => e.sweep_along_line(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
            a(13),
        ),
        "sweep_along_arc" => e.sweep_along_arc(a(7), a(8), a(11), a(12), a(13), a(14), a(15)),
        "sort_breaks" => e.sort_breaks(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7)),
        "find_breaks" => e.find_breaks(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
        ),
        "lay_breaks" => e.lay_breaks(
            a(0),
            a(1),
            a(2),
            a(3),
            a(4),
            a(5),
            a(6),
            a(7),
            a(8),
            a(9),
            a(10),
            a(11),
            a(12),
            a(13),
            a(14),
            a(15),
            a(16),
        ),
        "reach_along" => {
            let pair = |p: isize| [e.f(p), e.f(p + 4)];
            let v = corners::reach_along(
                pair(a(0)),
                pair(a(1)),
                e.f(a(2)),
                e.f(a(3)),
                e.f(a(4)),
                e.f(a(5)),
                e.f(a(7)),
                e.f(layout::CONSTS + 0x24),
            );
            e.set_f(a(6), v);
        }
        "store_empty" => r.int = Some(i64::from(e.store_empty(a(0)))),
        "pair_region" => e.pair_region(
            pairs::Placed {
                turn: a(2),
                x: a(3),
                y: a(4),
                mirror: a(5),
                name: a(6),
            },
            pairs::Placed {
                turn: a(8),
                x: a(9),
                y: a(10),
                mirror: a(11),
                name: a(12),
            },
            a(0),
            a(1),
            a(7),
            a(13),
            a(14),
        ),
        "union_picks_on_page" => e.union_picks_on_page(a(0), a(1), a(2), a(3), a(4)),
        "place_part_shapes" => {
            e.place_part_shapes(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7), a(8), a(9))
        }
        "build_shape" => {
            let outline = |k: usize| build::Outline {
                xs: a(k),
                ys: a(k + 1),
                kinds: a(k + 2),
                ux: a(k + 3),
                uy: a(k + 4),
                by_step: a(k + 5),
                n: a(k + 6),
            };
            e.build_shape(outline(0), outline(7), a(14), a(15), a(16), a(19), a(20));
        }
        "untangle_lanes" => {
            let page = |k: usize| region::ShapePage {
                a: a(k),
                b: a(k + 1),
                bx: a(k + 2),
                c: a(k + 3),
                d: a(k + 4),
                kind: a(k + 5),
                e: a(k + 6),
                f: a(k + 7),
                first: a(k + 8),
            };
            e.untangle_lanes(
                a(0),
                a(1),
                a(2),
                a(3),
                page(4),
                a(13),
                a(14),
                a(15),
                a(16),
                page(17),
                a(26),
            );
        }
        "next_sheet" => e.next_sheet(a(0), a(1)),
        "more_to_place" => r.int = Some(i64::from(e.more_to_place())),
        "size_seen" => r.int = Some(i64::from(e.size_seen(a(0), a(1), a(2), a(3), a(4)))),
        "restart_list" => e.restart_list(a(0)),
        "stack_height" => r.int = Some(i64::from(e.stack_height(a(0)))),
        "open_sheet" => e.open_sheet(a(0), a(1), a(2)),
        "offcut_numbers" => r.int = Some(i64::from(e.offcut_numbers(a(0)))),
        "record_nest" => e.record_nest(a(0)),
        "trim_offcut" => e.trim_offcut(a(0), a(1), a(2), a(3), a(4)),
        "whole_steps" => e.whole_steps(a(0), a(1)),
        "keep_better_nest" => r.int = Some(i64::from(e.keep_better_nest(a(0), a(1), a(2), a(3)))),
        "offcut_named" => r.int = Some(i64::from(e.offcut_named(a(0)))),
        "is_offcut" => r.int = Some(i64::from(e.is_offcut(a(0)))),
        "order_allowed" => r.int = Some(i64::from(e.order_allowed(a(0)))),
        "split_partner" => r.int = Some(i64::from(e.split_partner(a(0)))),
        "undo_split" => e.undo_split(),
        "next_kit" => e.next_kit(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7)),
        "add_holes" => e.add_holes(a(0), a(1), a(2)),
        "next_hole" => r.int = Some(i64::from(e.next_hole(a(0), a(1), a(2)))),
        "drop_long_orders" => r.int = Some(i64::from(e.drop_long_orders())),
        "record_pick" => e.record_pick(a(0), a(1), a(2)),
        "place_kit" => {
            let v = e.place_kit(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7), a(8));
            r.int = Some(i64::from(v));
        }
        "fill_holes" => e.fill_holes(a(0), a(1), a(2)),
        "enough_tried" => r.int = Some(i64::from(e.enough_tried(a(0), a(1), a(2)))),
        "fewer" => r.int = Some(i64::from(e.fewer(a(0), a(1), a(2)))),
        "nest_sheet" => {
            r.int = Some(i64::from(e.nest_sheet(a(0), a(1), a(2), a(3), a(4), a(5))));
        }
        "nest_sheets" => e.nest_sheets(a(0), a(1), a(2), a(3), a(4)),
        // The run, then its nests as text lines in a file of their own.
        "nests" => {
            e.nest_sheets(a(0), a(1), a(2), a(3), a(4));
            let one = e.int(1);
            e.restart_list(one);
            let mut t = String::new();
            for n in e.nests() {
                t += &format!("nest {} {}\n", n.sheet, n.copies);
                for p in n.picks {
                    let m = i32::from(p.mirrored);
                    t += &format!("{} {:.4} {:.4} {:.4} {m}\n", p.part, p.turn, p.x, p.y);
                }
            }
            e.files.insert(i32::MIN, t.into_bytes());
        }
        "duplicate_group" => {
            let page = |k: usize| region::ShapePage {
                a: a(k),
                b: a(k + 1),
                bx: a(k + 2),
                c: a(k + 3),
                d: a(k + 4),
                kind: a(k + 5),
                e: a(k + 6),
                f: a(k + 7),
                first: a(k + 8),
            };
            e.duplicate_group(
                a(0),
                a(1),
                a(2),
                page(3),
                a(12),
                a(13),
                a(14),
                a(15),
                a(16),
                page(17),
                a(26),
                a(27),
                a(28),
            );
        }
        "apply_matrix" => e.apply_matrix(a(0), a(1), a(2), a(3)),
        "save_outline" => e.save_outline(a(0), a(1), a(2), a(3)),
        "wrap_angle" => e.wrap_angle(a(0)),
        "mark_name" => e.mark_name(a(0)),
        "add_string" => {
            let v = e.add_string(a(0), args[1] as i32);
            r.int = Some(i64::from(v));
        }
        "load_store" => {
            let page = region::ShapePage {
                a: a(3),
                b: a(4),
                bx: a(5),
                c: a(6),
                d: a(7),
                kind: a(8),
                e: a(9),
                f: a(10),
                first: a(11),
            };
            e.load_store(a(0), a(1), a(2), page);
        }
        "chop_segment" => e.chop_segment(a(0), a(1), a(2), a(3), a(4), a(5), a(6), a(7)),
        _ => panic!("unknown routine {name}"),
    }
    *mem = e.m.raw().to_vec();
    *files = e.files;
    if let Some(f) = e.fault {
        eprintln!("engine fault: {f}");
    }
    r
}

/// Bytes of engine memory, for the comparison tooling.
#[doc(hidden)]
pub const DEV_MEM_LEN: usize = MEM_LEN;
/// Bytes of storage before the stack, for the comparison tooling.
#[doc(hidden)]
pub const DEV_STORAGE_LEN: usize = STORAGE_LEN;

/// A job as the comparison tooling gives it: the parts (contours, quantity, start turn,
/// quarter turns, priority), the sheets (length, width, quantity) and the gap, margin,
/// material quarter turns and corner.
#[doc(hidden)]
#[allow(clippy::type_complexity)]
pub fn dev_job(
    parts: &[(Vec<Vec<super::shape::ShapeSegment>>, i32, f32, i32, i32)],
    sheets: &[(f32, f32, i32)],
    settings: (f32, f32, i32, i32),
) -> (Vec<u8>, HashMap<i32, Vec<u8>>, Option<String>) {
    let kits: Vec<job::Kit> = parts
        .iter()
        .enumerate()
        .map(|(k, p)| job::Kit {
            pieces: super::shape::arranged(&p.0),
            name: format!("shape {}", k + 1),
            quantity: p.1,
            turn: p.2,
            deviation: 0.0,
            increment: 0.0,
            turns: p.3,
            priority: p.4,
        })
        .collect();
    let sheets: Vec<job::Sheet> = sheets
        .iter()
        .map(|s| job::Sheet {
            length: s.0,
            width: s.1,
            quantity: s.2,
            cost: 0.0,
            trims: [0.0; 4],
            edge: 1,
            pieces: Vec::new(),
        })
        .collect();
    let mut e = Engine::new();
    e.set_up(
        &kits,
        &sheets,
        &job::Options {
            separation: settings.0,
            frame: settings.1,
            turns: settings.2,
            corner: settings.3,
            ..job::Options::default()
        },
    );
    (e.m.raw().to_vec(), e.files, e.fault)
}
