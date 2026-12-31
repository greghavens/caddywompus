//! Whether the part being tried at the picked position stays on the sheet and clear of the
//! parts already placed there.

use super::layout::{
    NEST_OPTIONS, OVERLAP_CACHE, PICK, PICKS, PLATE_PAGE, PLATES, RUN_SHEET_SIZE, SHEET,
    SHEET_FREE, SHEET_SIZE_ONLY, TORCHES, TRIED, TRIED_KIND, TRIED_X, TRIED_Y, UNIT_ITEMS,
};
use super::{CONSTS, Engine, Ptr, RECORD_LEN};

/// The most points an outline is loaded with for the check.
const MAX_POINTS: i32 = 28589;
/// Plates held by one plate record.
const PLATES_PER_RECORD: i32 = 24;

/// The larger of `a` and `b` as the single-precision max instruction picks it.
fn max_ss(a: f32, b: f32) -> f32 {
    if a > b { a } else { b }
}

/// The smaller of `a` and `b` as the single-precision min instruction picks it.
fn min_ss(a: f32, b: f32) -> f32 {
    if a < b { a } else { b }
}

impl Engine {
    /// One page of the clearance check over placed parts `*lo` to `*hi` (on record `*rec`
    /// of a walk starting at record `*first`): clears the pick's found flag when the tried
    /// part would leave the sheet's usable area or overlaps a placed part on the same plate
    /// and layer. The first page loads the tried part's outline (shrunk by twice the
    /// tolerance when the gap is smaller than that) and checks the sheet.
    pub(crate) fn clearance_on_page(&mut self, lo: Ptr, hi: Ptr, rec: Ptr, first: Ptr) {
        if self.i(PICK + 0x30) == 0 {
            return;
        }
        let mark = self.mark();
        let r = self.clearance_page(lo, hi, rec, first);
        self.release(mark);
        if !r {
            self.set_i(PICK + 0x30, 0);
        }
    }

    /// [`Engine::clearance_on_page`] returning false when the pick fails.
    fn clearance_page(&mut self, lo: Ptr, hi: Ptr, rec: Ptr, first: Ptr) -> bool {
        let tol = self.f(CONSTS + 36);
        let max = self.int(MAX_POINTS);
        if self.i(rec) == self.i(first) {
            self.load_kit_outlines(
                PICK + 0x40,
                PICK + 0x98,
                PICK + 0x94,
                PICK + 4,
                PICK + 8,
                TRIED + 16,
                TRIED + 8,
                TRIED_X,
                TRIED_Y,
                TRIED_KIND,
                TRIED + 4,
                max,
            );
            self.set_i(OVERLAP_CACHE + 0x20, 0);
            self.set_i(OVERLAP_CACHE, 0);
            if tol > self.f(NEST_OPTIONS + 8) {
                let gap = self.real(-(tol + tol));
                let shut = self.int(1);
                self.offset_outline(TRIED_X, TRIED_Y, TRIED_KIND, TRIED + 4, gap, shut);
            }
            let sh = self.i(SHEET) as Ptr;
            if 0 < self.i(PICKS + 0x81c + 4 * sh)
                && self.i(PICK + 0x3c) == 0
                && !self.fits_sheet(sh)
            {
                return false;
            }
        }
        self.clear_of_placed(lo, hi, max)
    }

    /// Whether the tried part's box fits the usable area of sheet `sh` (one-based) once
    /// grown over the sheet's free box.
    fn fits_sheet(&mut self, sh: Ptr) -> bool {
        let tol = self.f(CONSTS + 36);
        let b = SHEET_FREE + 16 * (sh - 1);
        let t = TRIED + 16;
        let x_hi = max_ss(self.f(b), self.f(t));
        let y_hi = self.f(b + 4);
        let y_hi_t = self.f(t + 4);
        let x_lo = min_ss(self.f(b + 8), self.f(t + 8));
        let y_lo = self.f(b + 12);
        let y_lo_t = self.f(t + 12);
        let plate = TORCHES + 0x10c;
        let named = self.plate_named(plate);
        let prec = self.alloc(4);
        let slot = self.alloc(4);
        let per = self.int(PLATES_PER_RECORD);
        let n = self.int(RECORD_LEN as i32);
        let one = self.int(1);
        self.page_to(
            plate,
            prec,
            slot,
            PLATE_PAGE + 4,
            PLATE_PAGE,
            PLATE_PAGE + 8,
            UNIT_ITEMS,
            per,
            n,
            PLATES,
            one,
        );
        let (width, height);
        if self.i(TORCHES + 0x104) > 1
            || self.i(RUN_SHEET_SIZE) != 0
            || self.i(SHEET_SIZE_ONLY) != 0
        {
            let frame = self.f(NEST_OPTIONS + 12);
            let gap = self.f(NEST_OPTIONS + 8);
            width = (self.f(NEST_OPTIONS + 0x94) - frame) - gap;
            height = (self.f(NEST_OPTIONS + 0x98) - frame) - gap;
        } else {
            let s = self.i(slot) as Ptr;
            let frame = self.f(NEST_OPTIONS + 12);
            let frame2 = frame + frame;
            let gap = self.f(NEST_OPTIONS + 8);
            let gap2 = gap + gap;
            let floor = self.f(NEST_OPTIONS + 0x88);
            let margin = |e: &Self, k: Ptr| e.f(PLATES + 0x5a0 + 16 * (s - 1) + 4 * k);
            let counts = |m: f32| m > floor && m.abs() > tol;
            let mut w = (self.f(PLATES + 0xc0 + 4 * (s - 1)) - frame2) - gap2;
            if named {
                w = (w + frame) + gap;
            } else {
                let m0 = margin(self, 0);
                if counts(m0) {
                    w = (w - m0) + floor;
                }
                let m2 = margin(self, 2);
                if counts(m2) {
                    w = (w - m2) + floor;
                }
            }
            let mut h = (self.f(PLATES + 0x120 + 4 * (s - 1)) - frame2) - gap2;
            if named {
                h = gap + (frame + h);
            } else {
                let m1 = margin(self, 1);
                if counts(m1) {
                    h = (h - m1) + floor;
                }
                let m3 = margin(self, 3);
                if counts(m3) {
                    h = (h - m3) + floor;
                }
            }
            (width, height) = (w, h);
        }
        if x_hi - x_lo > width + tol {
            return false;
        }
        let span = max_ss(y_hi, y_hi_t) - min_ss(y_lo, y_lo_t);
        !(span > tol + height)
    }

    /// Whether the tried part clears every part placed at slots `*lo` to `*hi` of the pick
    /// page that shares its plate and layer, each torch's copy included.
    fn clear_of_placed(&mut self, lo: Ptr, hi: Ptr, max: Ptr) -> bool {
        let kit = self.alloc(4);
        let mirror = self.alloc(4);
        let dy = self.alloc(4);
        let bx = self.alloc(16);
        let area = self.alloc(4);
        let hi = self.i(hi);
        let mut i = self.i(lo);
        while i <= hi {
            let p = i as Ptr;
            if i32::from(self.h(PICKS + 0x652 + 2 * p)) != self.i(PICK + 0x38) {
                i += 1;
                continue;
            }
            let layer = self.i(PICK + 0x3c);
            if i32::from(self.h(PICKS + 0x6ac + 2 * p)) != layer {
                i += 1;
                continue;
            }
            let v = i32::from(self.h(PICKS + 2 * (p - 1)));
            self.set_i(kit, v);
            let turn = self.h(PICKS + 0x58 + 2 * p);
            self.set_i(mirror, i32::from(turn < 0));
            let held = self.i(TRIED + 4) as Ptr;
            let copies = if layer > 0 {
                1
            } else {
                let a = i32::from(turn.wrapping_abs());
                match a.checked_div(self.i(PICK + 0x58).wrapping_abs()) {
                    Some(c) => c,
                    None => {
                        self.fail("integer division by zero in the clearance check".into());
                        return true;
                    }
                }
            };
            if copies > 0 {
                let (xs, ys, ks) = (
                    TRIED_X + 4 * held,
                    TRIED_Y + 4 * held,
                    TRIED_KIND + 2 * held,
                );
                for k in 0..copies as Ptr {
                    let v = self.f(PICKS + 0x434 + 4 * p) + self.f(TORCHES + 4 * k);
                    self.set_f(dy, v);
                    self.load_kit_outlines(
                        kit,
                        PICKS + 0x4e8 + 4 * p,
                        mirror,
                        PICKS + 0x380 + 4 * p,
                        dy,
                        bx,
                        area,
                        xs,
                        ys,
                        ks,
                        TRIED,
                        max,
                    );
                    if self.outlines_overlap(
                        bx,
                        area,
                        xs,
                        ys,
                        ks,
                        TRIED,
                        TRIED + 16,
                        TRIED + 8,
                        TRIED_X,
                        TRIED_Y,
                        TRIED_KIND,
                        TRIED + 4,
                    ) {
                        return false;
                    }
                }
            }
            i += 1;
        }
        true
    }
}
