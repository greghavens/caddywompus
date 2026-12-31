//! Offsetting an outline's steps into the offset lanes, a lane for each side and corner
//! treatment asked for.

use super::angle::{dot_cross, turns_past};
use super::contour::unit_direction;
use super::inter::equal_within;
use super::lanes::take_as_is;
use super::layout::{CONSTS, SWEEP};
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

/// How far the end of the segment from (`xs[0]`, `ys[0]`) to (`xs[1]`, `ys[1]`) must
/// move along (`c`, `d`) to reach the line through its start along (`a`, `b`): 0 for a
/// segment shorter than `tol`, `default` when the two directions are within `tol` of
/// parallel.
#[allow(clippy::too_many_arguments)]
pub(crate) fn reach_along(
    xs: [f32; 2],
    ys: [f32; 2],
    a: f32,
    b: f32,
    c: f32,
    d: f32,
    default: f32,
    tol: f32,
) -> f32 {
    let dx = xs[1] - xs[0];
    let dy = ys[1] - ys[0];
    if tol * tol > dx * dx + dy * dy {
        return 0.0;
    }
    let det = b * c - a * d;
    if tol > det.abs() {
        return default;
    }
    (a * dy - b * dx) / det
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

    /// Where the offset `*r` along (`*ox`, `*oy`) turned a quarter splits the arc step
    /// of kind `*kind` through (`*px`, `*py`) whose end directions `*ux`/`*uy` turn by
    /// (`*dot`, `*cross`): the offset turned each way that falls within the turn gives
    /// a split point, to `xo`/`yo` (two each, in turning order), their number to
    /// `*count`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn arc_splits(
        &mut self,
        px: Ptr,
        py: Ptr,
        kind: Ptr,
        r: Ptr,
        ux: Ptr,
        uy: Ptr,
        dot: Ptr,
        cross: Ptr,
        ox: Ptr,
        oy: Ptr,
        xo: Ptr,
        yo: Ptr,
        count: Ptr,
    ) {
        let (d, c) = dot_cross(self.f(ux), self.f(uy), self.f(ox), self.f(oy), self.h(kind));
        let (td, tc) = (self.f(dot), self.f(cross));
        let second = if !turns_past(d, c, td, tc) {
            let (first, second) = if !turns_past(-d, -c, td, tc) {
                self.set_i(count, 2);
                if turns_past(d, c, -d, -c) {
                    (1, 1)
                } else {
                    (0, 2)
                }
            } else {
                self.set_i(count, 1);
                (0, 0)
            };
            let rv = self.f(r);
            let v = self.f(px) - rv * self.f(oy);
            self.set_f(xo + 4 * first, v);
            let v = rv * self.f(ox) + self.f(py);
            self.set_f(yo + 4 * first, v);
            second
        } else {
            let n = i32::from(!turns_past(-d, -c, td, tc));
            self.set_i(count, n);
            n as Ptr
        };
        if second > 0 {
            let rv = self.f(r);
            let v = rv * self.f(oy) + self.f(px);
            self.set_f(xo + 4 * (second - 1), v);
            let v = self.f(py) - rv * self.f(ox);
            self.set_f(yo + 4 * (second - 1), v);
        }
    }

    /// Adds to lane `*k` the arc step `xs`/`ys` (start, centre, end) of kind `*kind`,
    /// split at the `*count` points `ex`/`ey`: the pieces up to the first split and from
    /// the last are moved by (`*ax`, `*ay`), a piece between two splits or after a lone
    /// one by (`*bx`, `*by`).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn lane_arc_pieces(
        &mut self,
        k: Ptr,
        xs: Ptr,
        ys: Ptr,
        kind: Ptr,
        ex: Ptr,
        ey: Ptr,
        count: Ptr,
        ax: Ptr,
        ay: Ptr,
        bx: Ptr,
        by: Ptr,
    ) {
        let (cx, cy) = (xs + 4, ys + 4);
        if self.i(count) < 1 {
            self.lane_arc(k, xs, ys, cx, cy, xs + 8, ys + 8, kind, ax, ay);
            return;
        }
        self.lane_arc(k, xs, ys, cx, cy, ex, ey, kind, ax, ay);
        if self.i(count) < 2 {
            self.lane_arc(k, ex, ey, cx, cy, xs + 8, ys + 8, kind, bx, by);
        } else {
            self.lane_arc(k, ex, ey, cx, cy, ex + 4, ey + 4, kind, bx, by);
            self.lane_arc(k, ex + 4, ey + 4, cx, cy, xs + 8, ys + 8, kind, ax, ay);
        }
    }

    /// Offsets the arc step `xs`/`ys` (start, centre, end) of kind `*kind` into the
    /// lanes as [`Self::offset_line_step`] does a line step: `ux`/`uy` hold the arc's
    /// two end directions, `*r` the offset, `ox`/`oy` the offsets (two each) of its two
    /// sides and (`*cx`, `*cy`) the corner direction. On each lane the arc is split where
    /// the offset turns past it and each piece goes out by the offset that turns the
    /// right way. On the first lane, when the turn picks the second side's offset for
    /// the outer pieces, the piece between splits (or after a lone split) takes the first
    /// side's offset with its y left unnegated, as the nester does.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn offset_arc_step(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kind: Ptr,
        ux: Ptr,
        uy: Ptr,
        r: Ptr,
        ox: Ptr,
        oy: Ptr,
        cx: Ptr,
        cy: Ptr,
        mode: Ptr,
    ) {
        let mark = self.mark();
        let dot = self.alloc(4);
        let cross = self.alloc(4);
        let (d, c) = dot_cross(
            self.f(ux),
            self.f(uy),
            self.f(ux + 4),
            self.f(uy + 4),
            self.h(kind),
        );
        self.set_f(dot, d);
        self.set_f(cross, c);
        let tol = self.f(CONSTS + 36);
        let (bx, by, _) = unit_direction(
            self.f(xs),
            self.f(ys),
            self.f(xs + 8),
            self.f(ys + 8),
            0,
            tol,
        );
        let lane_a = self.alloc(4);
        let lane_b = self.alloc(4);
        let lane_c = self.alloc(4);
        let ex = self.alloc(8);
        let ey = self.alloc(8);
        let count = self.alloc(4);
        let t = self.alloc(32);
        // The split points for the offset (`*sx`, `*sy`) and the direction to the first.
        let splits = |e: &mut Self, sx: Ptr, sy: Ptr| {
            e.arc_splits(
                xs + 4,
                ys + 4,
                kind,
                r,
                ux,
                uy,
                dot,
                cross,
                sx,
                sy,
                ex,
                ey,
                count,
            );
            if e.i(count) > 0 {
                let (wx, wy, _) =
                    unit_direction(e.f(xs), e.f(ys), e.f(ex), e.f(ey), 0, e.f(CONSTS + 36));
                (wx, wy)
            } else {
                (bx, by)
            }
        };
        let put = |e: &mut Self, at: Ptr, v: f32| {
            e.set_f(t + at, v);
            t + at
        };
        let m = self.i(mode);
        if m & 5 == 0 {
            self.set_i(lane_a, 1);
            self.set_i(lane_c, 2);
        } else {
            self.set_i(lane_a, 2);
            self.set_i(lane_c, 4);
            let (wx, wy) = splits(self, cx, cy);
            let one = self.int(1);
            let (vcx, vcy) = (self.f(cx), self.f(cy));
            if !(vcy * wx >= vcx * wy) {
                let a = put(self, 0, -self.f(ox + 4));
                let b = put(self, 4, -self.f(oy + 4));
                let c = put(self, 8, -self.f(ox));
                self.lane_arc_pieces(one, xs, ys, kind, ex, ey, count, a, b, c, oy);
            } else {
                let a = put(self, 0, -self.f(ox));
                let b = put(self, 4, -self.f(oy));
                let c = put(self, 8, -self.f(ox + 4));
                let d = put(self, 12, -self.f(oy + 4));
                self.lane_arc_pieces(one, xs, ys, kind, ex, ey, count, a, b, c, d);
            }
        }
        if m & 10 == 0 {
            self.set_i(lane_b, 2);
        } else {
            self.set_i(lane_b, 3);
            let s = put(self, 16, -self.f(cy));
            let (wx, wy) = splits(self, s, cx);
            let (vcx, vcy) = (self.f(cx), self.f(cy));
            if !(vcx * wx >= -(vcy * wy)) {
                let b = put(self, 0, -self.f(ox + 4));
                let d = put(self, 4, -self.f(ox));
                self.lane_arc_pieces(lane_a, xs, ys, kind, ex, ey, count, oy + 4, b, oy, d);
            } else {
                let b = put(self, 0, -self.f(ox));
                let d = put(self, 4, -self.f(ox + 4));
                self.lane_arc_pieces(lane_a, xs, ys, kind, ex, ey, count, oy, b, oy + 4, d);
            }
        }
        let m = self.i(mode);
        if m <= 15 {
            self.release(mark);
            return;
        }
        let (vcx, vcy) = (self.f(cx), self.f(cy));
        if equal_within(vcx, 0.0, NEAR_ZERO) || equal_within(vcy, 0.0, NEAR_ZERO) {
            self.release(mark);
            return;
        }
        if (equal_within(vcx, vcy, NEAR_ZERO) || equal_within(vcx, -vcy, NEAR_ZERO))
            && m & 10 != 0
            && m & 5 != 0
        {
            self.release(mark);
            return;
        }
        if self.i(mode) & 5 != 0 {
            let s = put(self, 16, -self.f(cx));
            let (wx, wy) = splits(self, s, cy);
            let (vcx, vcy) = (self.f(cx), self.f(cy));
            if !(vcy * wx >= -(vcx * wy)) {
                let b = put(self, 0, -self.f(oy + 4));
                let d = put(self, 4, -self.f(oy));
                self.lane_arc_pieces(lane_b, xs, ys, kind, ex, ey, count, ox + 4, b, ox, d);
            } else {
                let b = put(self, 0, -self.f(oy));
                let d = put(self, 4, -self.f(oy + 4));
                self.lane_arc_pieces(lane_b, xs, ys, kind, ex, ey, count, ox, b, ox + 4, d);
            }
        }
        if self.i(mode) & 10 != 0 {
            let s1 = put(self, 16, -self.f(cy));
            let s2 = put(self, 20, -self.f(cx));
            let (wx, wy) = splits(self, s1, s2);
            let (vcx, vcy) = (self.f(cx), self.f(cy));
            let (a, b, c, d) = if !(vcy * wy >= vcx * wx) {
                (
                    put(self, 0, -self.f(oy)),
                    put(self, 4, -self.f(ox)),
                    put(self, 8, -self.f(oy + 4)),
                    put(self, 12, -self.f(ox + 4)),
                )
            } else {
                (
                    put(self, 0, -self.f(oy + 4)),
                    put(self, 4, -self.f(ox + 4)),
                    put(self, 8, -self.f(oy)),
                    put(self, 12, -self.f(ox)),
                )
            };
            self.lane_arc_pieces(lane_c, xs, ys, kind, ex, ey, count, a, b, c, d);
        }
        self.release(mark);
    }

    /// The lanes to fill for `*mode`: one for each side asked for (bits 1 and 4, bits 2
    /// and 8).
    fn sweep_lanes(&self, mode: Ptr) -> i32 {
        let m = self.i(mode);
        i32::from(m & 5 != 0) + 1 - i32::from(m & 10 == 0)
    }

    /// Sweeps the outline `xs`/`ys`/`kinds` (`*n` points, step directions `ux`/`uy`, arc
    /// radii `r`) along a line step of the other shape: the step's offsets `sx`/`sy` (two
    /// each) and the corner direction (`*dx`, `*dy`) are turned by the angle with cosine
    /// `*c` and sine `*s` into [`SWEEP`], the lanes are reset (doubled above mode 16 unless
    /// the corner runs along an axis or, with both sides asked for, a diagonal), every
    /// line step not after an arc centre is offset as a line or, when the next point is an
    /// arc centre, as an arc, and the lanes are closed.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn sweep_along_line(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        ux: Ptr,
        uy: Ptr,
        r: Ptr,
        n: Ptr,
        sx: Ptr,
        sy: Ptr,
        dx: Ptr,
        dy: Ptr,
        c: Ptr,
        s: Ptr,
        mode: Ptr,
    ) {
        self.set_i(SWEEP + 40, 2);
        let (sn, cs) = (self.f(s), self.f(c));
        let (ax, ay) = (self.f(dx), self.f(dy));
        self.set_f(SWEEP, cs * ax - sn * ay);
        let cy = ax * sn + ay * cs;
        self.set_f(SWEEP + 8, cy);
        let (x0, y0) = (self.f(sx), self.f(sy));
        self.set_f(SWEEP + 16, cs * x0 - sn * y0);
        let (x1, y1) = (self.f(sx + 4), self.f(sy + 4));
        self.set_f(SWEEP + 20, cs * x1 - sn * y1);
        self.set_f(SWEEP + 28, x0 * sn + y0 * cs);
        self.set_f(SWEEP + 32, sn * x1 + cs * y1);
        let mut lanes = self.sweep_lanes(mode);
        if self.i(mode) > 16 {
            let cx = self.f(SWEEP);
            let cy = self.f(SWEEP + 8);
            if !equal_within(cx, 0.0, NEAR_ZERO) && !equal_within(cy, 0.0, NEAR_ZERO) {
                let diagonal = equal_within(cx, cy, NEAR_ZERO) || equal_within(cx, -cy, NEAR_ZERO);
                if !diagonal || lanes != 2 {
                    lanes <<= 1;
                }
            }
        }
        let mark = self.mark();
        let lanes = self.int(lanes);
        self.reset_lanes(lanes);
        self.release(mark);
        let count = self.i(n);
        if count > 1 {
            for i in 0..(count - 1) as Ptr {
                if self.h(kinds + 2 * i).wrapping_abs() == 1 {
                    continue;
                }
                let (x, y) = (xs + 4 * i, ys + 4 * i);
                let (u, v) = (ux + 4 * i, uy + 4 * i);
                if self.h(kinds + 2 * i + 2).wrapping_abs() == 1 {
                    self.offset_arc_step(
                        x,
                        y,
                        kinds + 2 * i + 2,
                        u,
                        v,
                        r + 4 * i,
                        SWEEP + 16,
                        SWEEP + 28,
                        SWEEP,
                        SWEEP + 8,
                        mode,
                    );
                } else {
                    self.offset_line_step(
                        x,
                        y,
                        u,
                        v,
                        SWEEP + 16,
                        SWEEP + 28,
                        SWEEP,
                        SWEEP + 8,
                        mode,
                    );
                }
            }
        }
        self.close_lanes();
    }

    /// Sweeps an outline along an arc step of the other shape: the step's offsets
    /// `sx`/`sy` (three each) and the corner directions `cx`/`cy` (two each) are turned by
    /// the angle with cosine `*c` and sine `*s` into [`SWEEP`] and the lanes are reset
    /// (doubled above mode 16) and closed. The nester offsets no step into the lanes on
    /// this path.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn sweep_along_arc(
        &mut self,
        sx: Ptr,
        sy: Ptr,
        cx: Ptr,
        cy: Ptr,
        c: Ptr,
        s: Ptr,
        mode: Ptr,
    ) {
        self.set_i(SWEEP + 40, 3);
        let (sn, cs) = (self.f(s), self.f(c));
        let (a0, b0) = (self.f(cx), self.f(cy));
        self.set_f(SWEEP, cs * a0 - sn * b0);
        let (a1, b1) = (self.f(cx + 4), self.f(cy + 4));
        self.set_f(SWEEP + 4, cs * a1 - sn * b1);
        self.set_f(SWEEP + 8, a0 * sn + cs * b0);
        self.set_f(SWEEP + 12, a1 * sn + cs * b1);
        let (x0, y0) = (self.f(sx), self.f(sy));
        self.set_f(SWEEP + 16, cs * x0 - sn * y0);
        let (x1, y1) = (self.f(sx + 4), self.f(sy + 4));
        self.set_f(SWEEP + 20, cs * x1 - sn * y1);
        let (x2, y2) = (self.f(sx + 8), self.f(sy + 8));
        self.set_f(SWEEP + 24, cs * x2 - sn * y2);
        self.set_f(SWEEP + 28, x0 * sn + cs * y0);
        self.set_f(SWEEP + 32, x1 * sn + cs * y1);
        self.set_f(SWEEP + 36, sn * x2 + cs * y2);
        let mut lanes = self.sweep_lanes(mode);
        if self.i(mode) > 16 {
            lanes <<= 1;
        }
        let mark = self.mark();
        let lanes = self.int(lanes);
        self.reset_lanes(lanes);
        self.release(mark);
        self.close_lanes();
    }
}
