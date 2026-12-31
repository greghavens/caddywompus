//! Offsetting an outline's steps into the offset lanes, a lane for each side and corner
//! treatment asked for.

use super::inter::equal_within;
use super::lanes::take_as_is;
use super::{Engine, Ptr};

/// How near two products count as the same turn.
const SAME_TURN: f32 = 0.01;
/// How near a direction component counts as zero.
const NEAR_ZERO: f32 = 0.001;

/// For the step from (`xs[0]`, `ys[0]`) to (`xs[1]`, `ys[1]`) and the two offsets (`ux`,
/// `uy`) and (`vx`, `vy`) at its ends: the offsets' sum (their difference when they point
/// apart) gives the corner's direction; returns the cross product of the step with it and
/// its squared length.
pub(crate) fn corner_gap(
    ux: f32,
    uy: f32,
    vx: f32,
    vy: f32,
    xs: [f32; 2],
    ys: [f32; 2],
) -> (f32, f32) {
    let (a, b) = if 0.0 > vy * uy + vx * ux {
        (ux - vx, uy - vy)
    } else {
        (ux + vx, uy + vy)
    };
    let len = a * a + b * b;
    ((ys[1] - ys[0]) * a - b * (xs[1] - xs[0]), len)
}

impl Engine {
    /// Whether the corner gap of the step `xs`/`ys` for offsets (`*ux`, `*uy`) and
    /// (`vx`, `vy`) is small next to the gap's length (a straight run on).
    fn runs_on(&self, ux: Ptr, uy: Ptr, vx: f32, vy: f32, xs: Ptr, ys: Ptr) -> bool {
        let (d, len) = corner_gap(
            self.f(ux),
            self.f(uy),
            vx,
            vy,
            [self.f(xs), self.f(xs + 4)],
            [self.f(ys), self.f(ys + 4)],
        );
        !(SAME_TURN * len < d.abs())
    }

    /// Offsets the line step `xs`/`ys` (two points) into the lanes. (`*ux`, `*uy`) is
    /// the step's direction, `ox`/`oy` the offsets (two each) of its two sides and
    /// (`*cx`, `*cy`) the corner direction. `*mode` picks the lanes: bits 1 and 4 a lane
    /// on the first side, bits 2 and 8 one on the second, and above 15 one more on each
    /// for the other treatment of corners. On each lane the step goes out by whichever
    /// offset turns the right way; when the step runs straight on from the corner the
    /// lane's next corner is to be taken as it is instead.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn offset_line_step(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        ux: Ptr,
        uy: Ptr,
        ox: Ptr,
        oy: Ptr,
        cx: Ptr,
        cy: Ptr,
        mode: Ptr,
    ) {
        let mark = self.mark();
        let lane_a = self.alloc(4);
        let lane_b = self.alloc(4);
        let lane_c = self.alloc(4);
        let d = self.alloc(16);
        let m = self.i(mode);
        let (u, v, c, s) = (self.f(ux), self.f(uy), self.f(cx), self.f(cy));
        let neg = |e: &Self, p: Ptr| -e.f(p);
        // A lane step moved by (dx, dy) at both ends.
        let step = |e: &mut Self, k: Ptr, dx: f32, dy: f32| {
            e.set_f(d, dx);
            e.set_f(d + 4, dy);
            e.set_f(d + 8, dx);
            e.set_f(d + 12, dy);
            e.lane_line(k, xs, ys, d, d + 4, d + 8, d + 12);
        };
        if m & 5 == 0 {
            self.set_i(lane_a, 1);
            self.set_i(lane_c, 2);
        } else {
            self.set_i(lane_a, 2);
            self.set_i(lane_c, 4);
            let a = s * u;
            let b = v * c;
            if !equal_within(a, b, SAME_TURN) || !self.runs_on(ux, uy, c, s, xs, ys) {
                let one = self.int(1);
                let i = if !(a >= b) { 4 } else { 0 };
                let (dx, dy) = (neg(self, ox + i), neg(self, oy + i));
                step(self, one, dx, dy);
            } else {
                self.m.set_b(take_as_is(1), 1);
            }
        }
        if m & 10 == 0 {
            self.set_i(lane_b, 2);
        } else {
            self.set_i(lane_b, 3);
            let a = c * u;
            let b = -(v * s);
            if !equal_within(a, b, SAME_TURN) || !self.runs_on(ux, uy, -s, c, xs, ys) {
                let i = if !(a >= b) { 4 } else { 0 };
                let (dx, dy) = (self.f(oy + i), neg(self, ox + i));
                step(self, lane_a, dx, dy);
            } else {
                let k = self.i(lane_a);
                self.m.set_b(take_as_is(k), 1);
            }
        }
        if m <= 15 {
            self.release(mark);
            return;
        }
        if equal_within(c, 0.0, NEAR_ZERO) || equal_within(s, 0.0, NEAR_ZERO) {
            self.release(mark);
            return;
        }
        if (equal_within(c, s, NEAR_ZERO) || equal_within(c, -s, NEAR_ZERO))
            && m & 10 != 0
            && m & 5 != 0
        {
            self.release(mark);
            return;
        }
        if m & 5 != 0 {
            let a = s * u;
            let b = -(v * c);
            if !equal_within(a, b, SAME_TURN) || !self.runs_on(ux, uy, -c, s, xs, ys) {
                let i = if !(a >= b) { 4 } else { 0 };
                let (dx, dy) = (self.f(ox + i), neg(self, oy + i));
                step(self, lane_b, dx, dy);
            } else {
                let k = self.i(lane_b);
                self.m.set_b(take_as_is(k), 1);
            }
        }
        if m & 10 != 0 {
            let a = -(u * c);
            let b = -(s * v);
            if !equal_within(a, b, SAME_TURN) || !self.runs_on(ux, uy, -s, -c, xs, ys) {
                let i = if !(a >= b) { 0 } else { 4 };
                let (dx, dy) = (neg(self, oy + i), neg(self, ox + i));
                step(self, lane_c, dx, dy);
            } else {
                let k = self.i(lane_c);
                self.m.set_b(take_as_is(k), 1);
            }
        }
        self.release(mark);
    }
}
