//! Building where one outline may sit against another: the first outline is swept along
//! each step of the second, and each step's untangled offset is merged into the result.

use super::super::math::{cosf, sinf};
use super::corners::reach_along;
use super::inter::equal_within;
use super::layout::{CONSTS, POINT_OVERFLOW, STRING_ENDS, STRING_POOL};
use super::merge::Store;
use super::region::{group_count, store_window};
use super::{Engine, Ptr};

/// Degrees in the half turn the angle is scaled by.
const HALF_TURN: f32 = 180.0;
/// How far past the gap an offset corner may reach before it is cut off.
const CORNER_REACH: f32 = 1.5;
/// The reach given to a corner whose sides do not meet, in gaps.
const OPEN_REACH: f32 = 5.0;

/// An outline to build from: points, kinds, step directions, a value by step (arc radii
/// for the outline swept, step lengths for the one followed) and the point count.
#[derive(Clone, Copy)]
pub(crate) struct Outline {
    pub(crate) xs: Ptr,
    pub(crate) ys: Ptr,
    pub(crate) kinds: Ptr,
    pub(crate) ux: Ptr,
    pub(crate) uy: Ptr,
    pub(crate) by_step: Ptr,
    pub(crate) n: Ptr,
}

impl Engine {
    /// Moves the point at `x`/`y` by `d` along (`a`, `b`).
    fn shift_point(&mut self, x: Ptr, y: Ptr, d: f32, a: f32, b: f32) {
        let v = d * a + self.f(x);
        self.set_f(x, v);
        let v = d * b + self.f(y);
        self.set_f(y, v);
    }

    /// Store number `b` with its window and page, its number held at a new word.
    fn store_ref(&mut self, b: i32) -> Store {
        let (w, page) = store_window(b);
        Store {
            b: self.int(b),
            xs: w,
            ys: w + 0x4000,
            kinds: w + 0x8000,
            page,
        }
    }

    /// Builds into store `*b` (2, or 4 for any other number) the shapes swept by outline
    /// `body`, turned by `*turn` degrees, along the steps of `path`, on the sides `*mode`
    /// asks for, starting the store with flag `*flag`.
    ///
    /// With a `*gap` past the tolerance the path is first moved out by it: its corners
    /// are run on to where the moved steps meet, or, where that is more than one and a
    /// half gaps away, cut off by a step of their own. A step shortened to nothing by
    /// that is passed over, its end carried on to the next.
    ///
    /// The first step's sweep starts the store and each later one is swept into the
    /// first store and merged in. The work stops at the point limit, and, with `*flag`
    /// set, as soon as the store has no group with shapes left. Nothing is done for an
    /// outline of fewer than two points or one of two coincident points.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn build_shape(
        &mut self,
        body: Outline,
        path: Outline,
        mode: Ptr,
        turn: Ptr,
        gap: Ptr,
        flag: Ptr,
        b: Ptr,
    ) {
        let tol = self.f(CONSTS + 0x24);
        let bn = self.i(body.n);
        if bn <= 1 || self.i(path.n) <= 1 {
            return;
        }
        let same = |e: &Self, p: Ptr| equal_within(e.f(p), e.f(p + 4), tol);
        if bn == 2 && same(self, body.xs) && same(self, body.ys) {
            return;
        }
        let mark = self.mark();
        self.build_steps(body, path, mode, turn, gap, flag, b);
        self.release(mark);
    }

    #[allow(clippy::too_many_arguments)]
    fn build_steps(
        &mut self,
        body: Outline,
        path: Outline,
        mode: Ptr,
        turn: Ptr,
        gap: Ptr,
        flag: Ptr,
        b: Ptr,
    ) {
        let tol = self.f(CONSTS + 0x24);
        let rad = self.f(turn) * self.f(CONSTS + 24) / HALF_TURN;
        let c = self.alloc(4);
        let s = self.alloc(4);
        self.set_f(c, cosf(rad));
        self.set_f(s, sinf(rad));
        // The step being followed: its start, its end and the next step's start.
        let px = self.alloc(12);
        let py = self.alloc(12);
        let body_box = self.alloc(16);
        let path_box = self.alloc(16);
        self.outline_box(body.xs, body.ys, body.kinds, body.n, body_box);
        self.outline_box(path.xs, path.ys, path.kinds, path.n, path_box);
        let size = |e: &Self, p: Ptr| (e.f(p) - e.f(p + 8), e.f(p + 4) - e.f(p + 12));
        let g = self.f(gap);
        let (bw, bh) = size(self, body_box);
        let (pw, ph) = size(self, path_box);
        let (pw, ph) = (pw + (g + g), ph + (g + g));
        let fits = self.int(i32::from(pw > bw && ph > bh));
        let fits_turned = self.int(i32::from(ph > bw && pw > bh));
        let first = self.store_ref(1);
        let out = self.store_ref(if self.i(b) == 2 { 2 } else { 4 });
        let work = self.store_ref(3);

        let at = |p: Ptr, i: i32| p + 4 * i as Ptr;
        let load = |e: &mut Self, slot: Ptr, i: i32| {
            let v = e.i(at(path.xs, i));
            e.set_i(px + 4 * slot, v);
            let v = e.i(at(path.ys, i));
            e.set_i(py + 4 * slot, v);
        };
        let reach = |e: &Self, slot: Ptr, a: f32, bb: f32, cc: f32, d: f32, default: f32| {
            let pair = |p: Ptr| [e.f(p + 4 * slot), e.f(p + 4 * slot + 4)];
            reach_along(pair(px), pair(py), a, bb, cc, d, default, tol)
        };
        let arc = |e: &Self, i: i32| e.h(path.kinds + 2 * i as Ptr).wrapping_abs() == 1;

        let mut len = self.f(path.by_step);
        load(self, 1, 0);
        if g.abs() > tol {
            let (ux, uy) = (self.f(path.ux), self.f(path.uy));
            self.shift_point(px + 4, py + 4, g, -uy, ux);
            load(self, 0, 0);
            let k = self.i(path.n) - 2;
            let (lx, ly) = (self.f(at(path.ux, k)), self.f(at(path.uy, k)));
            self.shift_point(px, py, g, -ly, lx);
            let far = reach(self, 0, lx, ly, -ux, -uy, g.abs() * OPEN_REACH);
            let d = if far > g.abs() * CORNER_REACH {
                g.abs()
            } else {
                far
            };
            self.shift_point(px + 4, py + 4, d, -ux, -uy);
            len += d;
        }
        let steps = self.i(path.n);
        let mut i = 1;
        while i < steps {
            // Whether the step's own end is still to be followed, after its corner's cut
            // or, for a step passed over, by the next.
            let mut more = false;
            let (dx, dy) = (at(path.ux, i - 1), at(path.uy, i - 1));
            loop {
                if !arc(self, i - 1) {
                    if arc(self, i) {
                        // The moved copy of an arc step is worked out but the sweep is
                        // given the step itself.
                        self.sweep_along_arc(
                            at(path.xs, i - 1),
                            at(path.ys, i - 1),
                            dy,
                            at(path.by_step, i - 1),
                            c,
                            s,
                            mode,
                        );
                    } else {
                        for p in [px, py] {
                            let v = self.i(p + 4);
                            self.set_i(p, v);
                        }
                        if more {
                            for p in [px, py] {
                                let v = self.i(p + 8);
                                self.set_i(p + 4, v);
                            }
                            more = false;
                        } else if g.abs() > tol {
                            let (ux, uy) = (self.f(dx), self.f(dy));
                            load(self, 1, i);
                            self.shift_point(px + 4, py + 4, g, -uy, ux);
                            load(self, 2, i);
                            let k = if i + 1 < self.i(path.n) { i } else { 0 };
                            let (nx, ny) = (self.f(at(path.ux, k)), self.f(at(path.uy, k)));
                            let next = self.f(at(path.by_step, k));
                            self.shift_point(px + 8, py + 8, g, -ny, nx);
                            let far = reach(self, 1, ux, uy, -nx, -ny, g.abs() * OPEN_REACH);
                            if far > g.abs() * CORNER_REACH {
                                self.shift_point(px + 4, py + 4, g.abs(), ux, uy);
                                self.shift_point(px + 8, py + 8, g.abs(), -nx, -ny);
                                len = g.abs() + next;
                                more = true;
                            } else {
                                self.shift_point(px + 4, py + 4, far, ux, uy);
                                let passed = tol - len > far;
                                len = next + far;
                                if passed {
                                    more = true;
                                    break;
                                }
                            }
                        } else {
                            load(self, 1, i);
                        }
                        self.sweep_along_line(
                            body.xs,
                            body.ys,
                            body.kinds,
                            body.ux,
                            body.uy,
                            body.by_step,
                            body.n,
                            px,
                            py,
                            dx,
                            dy,
                            c,
                            s,
                            mode,
                        );
                    }
                    let fresh = self.i(group_count(self.i(b))) == 0;
                    let to = if fresh { out } else { first };
                    self.reset_store(if fresh { b } else { first.b }, flag);
                    self.untangle_lanes(
                        to.b, to.xs, to.ys, to.kinds, to.page, work.b, work.xs, work.ys,
                        work.kinds, work.page, mode,
                    );
                    if self.i(POINT_OVERFLOW) != 0 {
                        return;
                    }
                    if !fresh {
                        self.merge_groups(first, out, work, fits, fits_turned, mode);
                        if self.i(POINT_OVERFLOW) != 0 {
                            return;
                        }
                    }
                }
                if !more {
                    break;
                }
            }
            i += 1;
            if self.i(flag) != 0 && self.store_empty(b) && !more {
                break;
            }
        }
    }

    /// Copies string number `*idx` to the `len` bytes at `to`, padded with spaces; a
    /// longer string gives its last `len` characters. An unused number gives spaces.
    pub(crate) fn string_text(&mut self, idx: Ptr, to: Ptr, len: i32) {
        for j in 0..len.max(0) as Ptr {
            self.m.set_b(to + j, b' ');
        }
        let k = self.i(idx);
        if !(1..=0x13fff).contains(&k) {
            return;
        }
        let end = self.i(STRING_ENDS + 4 * k as Ptr);
        let held = end - self.i(STRING_ENDS + 4 * (k as Ptr - 1));
        let n = held.min(len);
        for j in (1..=n.max(0) as Ptr).rev() {
            let v = self.m.b(STRING_POOL + (end - n) as Ptr + j);
            self.m.set_b(to + j - 1, v);
        }
    }
}
