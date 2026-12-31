//! The search for the best position of a part along the filled region's outline.

use super::layout::{
    CONSTS, FIT_EDGE_MODE, HOLE, PICK, REGION_KIND, REGION_RANGE, REGION_START, REGION_X, REGION_Y,
    SHEET, SHEET_AIM, SHEET_AIM_WEIGHT, SHEET_FREE, SHEET_PLACED,
};
use super::{Engine, Ptr};

impl Engine {
    /// Searches the filled region's outlines in the current range for the best position of
    /// the part in the placement search; returns whether one was found. `*first` clear
    /// starts from the sheet corner alone; `*in_hole` set searches the hole being filled
    /// instead of the sheet.
    pub(crate) fn pick_best_position(&mut self, first: Ptr, in_hole: Ptr) -> i32 {
        let mark = self.mark();
        self.set_i(PICK + 48, 0);
        self.set_f(PICK, 1e7);
        let sx = self.real(1e7);
        let sy = self.real(1e7);
        let free = self.alloc(16);
        let tx = self.alloc(4);
        let ty = self.alloc(4);
        let wa = self.alloc(4);
        let fine = self.alloc(4);
        let arc = self.alloc(4);
        let s = self.i(SHEET) as Ptr - 1;
        let sheet_free = SHEET_FREE + 16 * s;
        let copy4 = |e: &mut Self, from: Ptr| {
            for k in 0..4 {
                let v = e.f(from + 4 * k);
                e.set_f(free + 4 * k, v);
            }
        };
        let open = 0 < self.i(SHEET_PLACED + 4 * (s + 1));
        let mut started = false;
        if open {
            let hw = self.f(HOLE);
            if !(self.f(CONSTS + 36) > hw) {
                if self.i(in_hole) != 0 {
                    self.set_i(fine, 0);
                    copy4(self, HOLE + 4);
                    let v = self.f(HOLE + 20);
                    self.set_f(tx, v);
                    let v = self.f(HOLE + 24);
                    self.set_f(ty, v);
                    self.set_f(wa, hw);
                    started = true;
                }
            } else if self.i(in_hole) != 0 {
                open_start(self, first, in_hole, free, tx, ty, fine, wa, sheet_free);
                started = true;
            }
            if !started {
                self.set_i(fine, 0);
                copy4(self, sheet_free);
                let v = self.f(SHEET_AIM + 4 * s);
                self.set_f(tx, v);
                let v = self.f(SHEET_AIM + 8 + 4 * s);
                self.set_f(ty, v);
                let v = self.f(SHEET_AIM_WEIGHT + 4 * s);
                self.set_f(wa, v);
            }
        } else {
            open_start(self, first, in_hole, free, tx, ty, fine, wa, sheet_free);
        }
        let idx = self.i(PICK + 52) as Ptr;
        let lo = self.i(REGION_RANGE + 4 * idx);
        let hi = self.i(REGION_RANGE + 4 + 4 * idx);
        let mut w = lo;
        while w < hi {
            let st = self.h(REGION_START + 2 * w as Ptr);
            let en = self.h(REGION_START + 2 + 2 * w as Ptr);
            if i32::from(st) <= i32::from(en) - 2 {
                let mut q = Ptr::from(st);
                while q <= Ptr::from(en) - 2 {
                    let kind = self.h(REGION_KIND + 2 * (q - 1));
                    let next = self.h(REGION_KIND + 2 * q);
                    if (kind == 0 || kind == 5) && next != 5 {
                        self.set_i(arc, i32::from(next));
                        self.best_on_segment(
                            free,
                            tx,
                            ty,
                            PICK + 28,
                            PICK + 104,
                            PICK + 108,
                            wa,
                            PICK + 140,
                            PICK + 4,
                            PICK + 8,
                            PICK,
                            sx,
                            sy,
                            PICK + 44,
                            REGION_X + 4 * (q - 1),
                            REGION_Y + 4 * (q - 1),
                            arc,
                            fine,
                            FIT_EDGE_MODE,
                        );
                        if 9_999_999.0f32 > self.f(PICK) {
                            self.set_i(PICK + 48, 1);
                        }
                    }
                    q += 1;
                }
            }
            w += 1;
        }
        self.release(mark);
        self.i(PICK + 48)
    }
}

/// The free box and aim point when nothing is placed yet on the sheet (or in the hole):
/// the part's own box shifted into the sheet's (or hole's) free box, aimed at the start
/// corner; with `*first` clear, the corner of the part box alone.
#[allow(clippy::too_many_arguments)]
fn open_start(
    e: &mut Engine,
    first: Ptr,
    in_hole: Ptr,
    free: Ptr,
    tx: Ptr,
    ty: Ptr,
    fine: Ptr,
    wa: Ptr,
    sheet_free: Ptr,
) {
    e.set_i(fine, 1);
    if e.i(first) == 0 {
        e.box_corner(FIT_EDGE_MODE, PICK + 28, tx, ty);
        let x = e.f(tx);
        e.set_f(free, x);
        e.set_f(free + 8, x);
        let y = e.f(ty);
        e.set_f(free + 4, y);
        e.set_f(free + 12, y);
    } else {
        let w = e.f(PICK + 28) - e.f(PICK + 36);
        let h = e.f(PICK + 32) - e.f(PICK + 40);
        let from = if e.i(in_hole) == 0 {
            sheet_free
        } else {
            HOLE + 4
        };
        let v = w + e.f(from);
        e.set_f(free, v);
        let v = e.f(from + 8) - w;
        e.set_f(free + 8, v);
        let v = h + e.f(from + 4);
        e.set_f(free + 4, v);
        let v = e.f(from + 12) - h;
        e.set_f(free + 12, v);
        e.box_corner(FIT_EDGE_MODE, free, tx, ty);
    }
    e.set_f(wa, 0.0);
}
