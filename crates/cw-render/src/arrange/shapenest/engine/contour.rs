//! Walking the contours of merged outlines: which way to turn where runs meet.

use super::angle::{bisector, dot_cross, line_distance, turns_past};
use super::inter::equal_within;
use super::layout::{CLOSING_CROSSINGS, CLOSING_X, CLOSING_Y, CONSTS, LAST_TURN, POINT_OVERFLOW};
use super::{Engine, Ptr};

/// How near two directions must be, each way, before the runs behind them decide.
const NEAR_DIRECTION: f32 = 0.05;
/// The most points two runs may hold together for a closing run between them.
const CLOSING_LIMIT: i32 = 30000;
/// Arc sweeps within this of zero count as full circles when measuring.
const NO_SWEEP: f32 = 0.001;
/// Below this area an outline has no centroid.
const NO_AREA: f32 = 1.0e-4;
/// The most runs that may start, or end, at a contour's first point.
const RUNS_AT_START: i32 = 10;
/// The area a new contour starts out matching: none can.
const NO_MATCH_AREA: f32 = 1.0e12;

/// The four words a contour start reads as the incoming and outgoing directions it
/// bisects (in-x, in-y, out-x, out-y) when no run ends at its point: the reference never
/// sets them then, so they hold what the last contour start, or the contour steps taken
/// since at the same depth, left in that stack storage. Two other writers reach that
/// storage in the reference and are not followed here: an arc's sweep measured while a
/// rebuilt shape is sized (shapes reach the merge flattened, so none is measured) and
/// a store page read or written while points are added.
#[derive(Clone, Copy, Default, Debug)]
pub(crate) struct Leftover(pub(crate) [u32; 4]);

/// What one contour step leaves in the words of [`Leftover`]: the point count of the
/// most counterclockwise run starting at the point (in-x, when one was taken), the point
/// count of the run ending there (out-y; zero when none) and the x of the last direction
/// measured (out-x, when any was).
#[derive(Clone, Copy, Default)]
struct StepLeftover {
    most_n: Option<i32>,
    end_n: i32,
    last_ux: Option<f32>,
}

/// The place (from 1) where `v` would go in the `n` ascending values at `list`: one past
/// the last not above it.
pub(crate) fn sorted_place(e: &Engine, v: f32, list: Ptr, n: i32) -> i32 {
    let (mut lo, mut hi) = (1, n);
    while lo <= hi {
        let mid = (hi + lo) / 2;
        if e.f(list + 4 * (mid as Ptr - 1)) > v {
            hi = mid - 1;
        } else {
            lo = mid + 1;
        }
    }
    lo
}

/// The unit direction from (`x1`, `y1`) to (`x2`, `y2`), turned a quarter (counterclockwise
/// for `k` 1, clockwise for -1) when `k` is ±1, and the distance between them; (1, 0)
/// when the two lie within `tol`.
pub(crate) fn unit_direction(
    x1: f32,
    y1: f32,
    x2: f32,
    y2: f32,
    k: i32,
    tol: f32,
) -> (f32, f32, f32) {
    let dx = x2 - x1;
    let dy = y2 - y1;
    let len = (dx * dx + dy * dy).sqrt();
    if !(tol < len) {
        return (1.0, 0.0, len);
    }
    if k.wrapping_abs() == 1 {
        let s = k as f32;
        return (-(dy * s / len), dx * s / len, len);
    }
    (dx / len, dy / len, len)
}

impl Engine {
    /// Settles which of two runs of points in `xs`, `ys` (`f32`) that leave the same
    /// point turns further, from the area of the run closing them: the first run is the
    /// `*na` points from `*a`, the second the `*nb` from `*b`. Returns whether the closing
    /// run turns counterclockwise and sets `*settled` when the area decides, or when the
    /// start falls inside or outside the closing run as the area says. Runs shorter than
    /// three points, or closing on their own start, decide nothing; past the point limit
    /// the overflow flag is raised.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn closing_turn(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        a: Ptr,
        na: Ptr,
        b: Ptr,
        nb: Ptr,
        settled: Ptr,
    ) -> bool {
        self.set_i(settled, 0);
        let na = self.i(na);
        if na <= 2 {
            return false;
        }
        let nb = self.i(nb);
        if nb <= 2 {
            return false;
        }
        if na + nb > CLOSING_LIMIT {
            self.set_i(POINT_OVERFLOW, 1);
            return false;
        }
        let tol = self.f(CONSTS + 0x24);
        let x = |e: &Self, i: i32| e.f(xs + 4 * (i as Ptr - 1));
        let y = |e: &Self, i: i32| e.f(ys + 4 * (i as Ptr - 1));
        let a = self.i(a);
        let end_a = na + a - 1;
        let (ax, ay) = (x(self, a), y(self, a));
        if equal_within(ax, x(self, end_a), tol) && equal_within(ay, y(self, end_a), tol) {
            return false;
        }
        let b = self.i(b);
        let end_b = nb + b - 1;
        if equal_within(ax, x(self, end_b), tol) && equal_within(ay, y(self, end_b), tol) {
            return false;
        }
        let mark = self.mark();
        let kinds = self.alloc(2 * (na + nb) as usize);
        let count = self.alloc(4);
        let build = |e: &mut Self, with_start: bool| {
            let mut c: Ptr = 0;
            let mut put = |e: &mut Self, i: i32| {
                let (px, py) = (x(e, i), y(e, i));
                e.set_f(CLOSING_X + 4 * c, px);
                e.set_f(CLOSING_Y + 4 * c, py);
                e.set_h(kinds + 2 * c, 0);
                c += 1;
            };
            for i in (a + 1..=end_a).rev() {
                put(e, i);
            }
            if with_start {
                put(e, a);
            }
            put(e, b + 1);
            for i in b + 2..end_b + 1 {
                put(e, i);
            }
            put(e, end_a);
            e.set_i(count, c as i32);
        };
        build(self, false);
        let area = self.run_area(CLOSING_X, CLOSING_Y, kinds, self.i(count));
        let turn = if area.abs() >= tol {
            let n = self.alloc(4);
            self.vertical_crossings(
                CLOSING_X,
                CLOSING_Y,
                kinds,
                count,
                xs + 4 * (a as Ptr - 1),
                CLOSING_CROSSINGS,
                n,
            );
            let n = self.i(n);
            let place = sorted_place(self, ay, CLOSING_CROSSINGS, n);
            let inside = n >= place
                && (place & 1 == 0
                    || equal_within(ay, self.f(CLOSING_CROSSINGS + 4 * (place as Ptr - 1)), tol));
            self.set_i(settled, 1);
            if area > 0.0 && !inside {
                true
            } else {
                0.0 > area && inside
            }
        } else {
            build(self, true);
            let area = self.run_area(CLOSING_X, CLOSING_Y, kinds, self.i(count));
            if area.abs() >= tol {
                self.set_i(settled, 1);
            }
            area > 0.0
        };
        self.release(mark);
        turn
    }

    /// Whether direction (`x1`, `y1`) lies at or past (`x2`, `y2`) counterclockwise from
    /// +x, the two leaving point `*i` and point `*j` of `xs`, `ys` (`f32`). When the two
    /// are near the same and either run doubles back on the other's line, the area of the
    /// run closing the `*ni` points from `*i` and `*nj` from `*j` decides if it can.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn steps_past(
        &mut self,
        x1: f32,
        y1: f32,
        x2: f32,
        y2: f32,
        xs: Ptr,
        ys: Ptr,
        i: Ptr,
        ni: Ptr,
        j: Ptr,
        nj: Ptr,
    ) -> bool {
        if equal_within(x1, x2, NEAR_DIRECTION) && equal_within(y1, y2, NEAR_DIRECTION) {
            let r = f64::from((x1 * y2 - x2 * y1) / (y2 * y1 + x1 * x2));
            if f64::from(NEAR_DIRECTION) > r.abs() {
                let tol = self.f(CONSTS + 0x24);
                let p = |e: &Self, k: i32| {
                    let at = k as Ptr - 1;
                    [e.f(xs + 4 * at), e.f(ys + 4 * at), 0.0]
                };
                let (iv, jv) = (self.i(i), self.i(j));
                let d1 = line_distance(p(self, iv), p(self, jv + 1), p(self, iv + 1), tol);
                let d2 = line_distance(p(self, jv), p(self, iv + 1), p(self, jv + 1), tol);
                let near = if d1 < d2 { d1 } else { d2 };
                if !(near > 10.0 * tol) {
                    let mark = self.mark();
                    let settled = self.alloc(4);
                    let turn = self.closing_turn(xs, ys, i, ni, j, nj, settled);
                    let done = self.i(settled) != 0;
                    self.release(mark);
                    if done {
                        return turn;
                    }
                }
            }
        }
        turns_past(x1, y1, x2, y2)
    }

    /// Measures the `*n` points `xs`, `ys` (`f32`, kinds `kinds`, `i16`; an arc is a
    /// point of kind ±1, its centre, then its end): the box (`f32` x max, y max, x min,
    /// y min at `bx`), the length round (`*length`), the longest step (`*longest`, from
    /// point `*longest_at`), and over the steps ending at points `*lo + 1` to `*hi` the
    /// signed area (`*area`) and its centroid (`*sx`, `*sy`, left as first moments when the
    /// area is near zero).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn measure_outline(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        n: Ptr,
        lo: Ptr,
        hi: Ptr,
        area: Ptr,
        length: Ptr,
        bx: Ptr,
        sx: Ptr,
        sy: Ptr,
        longest_at: Ptr,
        longest: Ptr,
    ) {
        let v = self.f(xs);
        self.set_f(bx, v);
        self.set_f(bx + 8, v);
        let v = self.f(ys);
        self.set_f(bx + 4, v);
        self.set_f(bx + 12, v);
        self.set_f(length, 0.0);
        self.set_i(longest_at, 1);
        self.set_f(longest, 0.0);
        self.set_f(area, 0.0);
        self.set_f(sx, 0.0);
        self.set_f(sy, 0.0);
        let n = self.i(n);
        if n <= 1 {
            return;
        }
        let full = self.f(CONSTS + 0x20);
        let (mut pdx, mut pdy) = (0.0f32, 0.0f32);
        for i in 2..=n {
            let at = i as Ptr - 1;
            let (x0, x1) = (self.f(xs + 4 * (at - 1)), self.f(xs + 4 * at));
            let (y0, y1) = (self.f(ys + 4 * (at - 1)), self.f(ys + 4 * at));
            let dx = x1 - x0;
            let dy = y1 - y0;
            let sq = dx * dx + dy * dy;
            let len = sq.sqrt();
            let counted = self.i(lo) < i && i <= self.i(hi);
            if counted {
                let v = (y1 + y0) * 0.5 * dx + self.f(area);
                self.set_f(area, v);
                let m = ((y1 + y1 + y0) * x1 * x1 - (y1 + y0 + y0) * x0 * x0 - dy * x1 * x0) / 6.0;
                let v = m + self.f(sx);
                self.set_f(sx, v);
                let m =
                    (dx * y1 * y0 + ((x1 + x0 + x0) * y0 * y0 - (x1 + x1 + x0) * y1 * y1)) / 6.0;
                let v = m + self.f(sy);
                self.set_f(sy, v);
            }
            if self.h(kinds + 2 * at).wrapping_abs() != 1 {
                if x1 > self.f(bx) {
                    self.set_f(bx, x1);
                } else if self.f(bx + 8) > x1 {
                    self.set_f(bx + 8, x1);
                }
                if y1 > self.f(bx + 4) {
                    self.set_f(bx + 4, y1);
                } else if self.f(bx + 12) > y1 {
                    self.set_f(bx + 12, y1);
                }
                let s = self.h(kinds + 2 * (at - 1));
                if s.wrapping_abs() != 1 {
                    let v = len + self.f(length);
                    self.set_f(length, v);
                    if len > self.f(longest) {
                        self.set_i(longest_at, i - 1);
                        self.set_f(longest, len);
                    }
                } else {
                    let ccw = s > 0;
                    let turn = |e: &Self, x: f32, y: f32| {
                        if ccw {
                            e.sweep(pdx, pdy, x, y)
                        } else {
                            e.sweep(x, y, pdx, pdy)
                        }
                    };
                    let mut sweep = turn(self, dx, dy);
                    if equal_within(sweep, 0.0, NO_SWEEP) {
                        sweep = full;
                    }
                    if len + x0 > self.f(bx) && sweep > turn(self, len, 0.0) {
                        self.set_f(bx, x0 + len);
                    }
                    if self.f(bx + 8) > x0 - len && sweep > turn(self, -len, 0.0) {
                        self.set_f(bx + 8, x0 - len);
                    }
                    if len + y0 > self.f(bx + 4) && sweep > turn(self, 0.0, len) {
                        self.set_f(bx + 4, y0 + len);
                    }
                    if self.f(bx + 12) > y0 - len && sweep > turn(self, 0.0, -len) {
                        self.set_f(bx + 12, y0 - len);
                    }
                    let arc = len * sweep;
                    let v = arc + self.f(length);
                    self.set_f(length, v);
                    if arc > self.f(longest) {
                        self.set_i(longest_at, i - 2);
                        self.set_f(longest, arc);
                    }
                    if counted {
                        let s = f32::from(s);
                        let v = sweep * sq * s * 0.5 + self.f(area);
                        self.set_f(area, v);
                        let m = ((pdy + dy) / 3.0 - sweep * x0 * s * 0.5) * sq;
                        let v = self.f(sx) - m;
                        self.set_f(sx, v);
                        let m = (sweep * y0 * s * 0.5 + (pdx + dx) / 3.0) * sq;
                        let v = m + self.f(sy);
                        self.set_f(sy, v);
                    }
                }
            }
            pdx = dx;
            pdy = dy;
        }
        let a = self.f(area);
        if a.abs() > NO_AREA {
            let v = self.f(sx) / a;
            self.set_f(sx, v);
            let v = self.f(sy) / a;
            self.set_f(sy, v);
        }
    }

    /// Picks the run that carries a contour on from point (`*px`, `*py`), heading
    /// (`*dx`, `*dy`): of the `*count` runs of `xs`, `ys` (`f32`, kinds `kinds`) from
    /// `starts[i]` to `ends[i]` (`i16`; taken runs have a negative start), those starting
    /// there are ordered by how far counterclockwise they lie from the heading, and the
    /// least or the most is taken (`*chosen`), the least when no run ends there. Which of
    /// the two depends on whether the most counterclockwise run ending there lies past
    /// the least starting there; when it runs straight on or its area matches `*area`
    /// the last choice is repeated. The run taken is
    /// marked, the point and heading moved to its end and `*area` set to its own.
    /// Returns false when no run starts at the point.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn next_contour(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        starts: Ptr,
        ends: Ptr,
        count: Ptr,
        chosen: Ptr,
        dx: Ptr,
        dy: Ptr,
        px: Ptr,
        py: Ptr,
        area: Ptr,
    ) -> bool {
        self.contour_step(
            xs, ys, kinds, starts, ends, count, chosen, dx, dy, px, py, area,
        )
        .0
    }

    /// [`Self::next_contour`], with what it leaves in the words of [`Leftover`].
    #[allow(clippy::too_many_arguments)]
    fn contour_step(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        starts: Ptr,
        ends: Ptr,
        count: Ptr,
        chosen: Ptr,
        dx: Ptr,
        dy: Ptr,
        px: Ptr,
        py: Ptr,
        area: Ptr,
    ) -> (bool, StepLeftover) {
        let tol = self.f(CONSTS + 0x24);
        let mark = self.mark();
        // First point and point count of the least and most counterclockwise runs
        // starting at the point, and of the run being looked at.
        let least_s = self.alloc(4);
        let least_n = self.alloc(4);
        let most_s = self.alloc(4);
        let most_n = self.alloc(4);
        let cur_s = self.alloc(4);
        let cur_n = self.alloc(4);
        let (mut least, mut most, mut end) = ((1.0f32, 0.0f32), (1.0f32, 0.0f32), (1.0f32, 0.0f32));
        let (mut least_at, mut most_at) = (0i32, 0i32);
        let (mut end_s, mut end_n) = (0i32, 0i32);
        let (mut no_least, mut no_most, mut no_start, mut no_end) = (true, true, true, true);
        let heading = |e: &Self, from: i32, to: i32, k: i32| {
            let at = |i: i32| i as Ptr - 1;
            let (ux, uy, _) = unit_direction(
                e.f(xs + 4 * at(from)),
                e.f(ys + 4 * at(from)),
                e.f(xs + 4 * at(to)),
                e.f(ys + 4 * at(to)),
                k,
                tol,
            );
            (dot_cross(e.f(dx), e.f(dy), ux, uy, 0), ux)
        };
        let at_point = |e: &Self, i: i32| {
            let at = i as Ptr - 1;
            equal_within(e.f(xs + 4 * at), e.f(px), tol)
                && equal_within(e.f(ys + 4 * at), e.f(py), tol)
        };
        let mut left = StepLeftover::default();
        let n = self.i(count);
        for i in 1..=n {
            let s = i32::from(self.h(starts + 2 * (i as Ptr - 1)));
            let e = i32::from(self.h(ends + 2 * (i as Ptr - 1)));
            if s <= 0 {
                continue;
            }
            let len = e - s + 1;
            self.set_i(cur_s, s);
            self.set_i(cur_n, len);
            if at_point(self, s) {
                let k = i32::from(self.h(kinds + 2 * s as Ptr));
                let (cur, ux) = heading(self, s, s + 1, k);
                left.last_ux = Some(ux);
                if no_least
                    || self.steps_past(
                        least.0, least.1, cur.0, cur.1, xs, ys, least_s, least_n, cur_s, cur_n,
                    )
                {
                    self.set_i(least_s, s);
                    self.set_i(least_n, len);
                    least = cur;
                    least_at = i;
                }
                if no_most
                    || self.steps_past(
                        cur.0, cur.1, most.0, most.1, xs, ys, cur_s, cur_n, most_s, most_n,
                    )
                {
                    self.set_i(most_s, s);
                    self.set_i(most_n, len);
                    most = cur;
                    most_at = i;
                    left.most_n = Some(len);
                }
                no_least = false;
                no_most = false;
                no_start = false;
            }
            if at_point(self, e) {
                let k = i32::from(self.h(kinds + 2 * (e as Ptr - 2)).wrapping_neg());
                let (cur, ux) = heading(self, e, e - 1, k);
                left.last_ux = Some(ux);
                if no_end || turns_past(end.0, end.1, cur.0, cur.1) {
                    end = cur;
                    end_n = len;
                    left.end_n = len;
                    end_s = s;
                }
                no_end = false;
            }
        }
        self.release(mark);
        if no_start {
            return (false, left);
        }
        let pick = if no_end {
            least_at
        } else {
            let at = end_s as Ptr - 1;
            let end_area = self.run_area(xs + 4 * at, ys + 4 * at, kinds + 2 * at, end_n);
            let near = 10.0 * tol;
            if equal_within(end.0, 1.0, tol) || equal_within(end_area, self.f(area), near) {
                if self.i(LAST_TURN) == 0 {
                    most_at
                } else {
                    least_at
                }
            } else if turns_past(end.0, end.1, least.0, least.1) {
                self.set_i(LAST_TURN, 1);
                least_at
            } else {
                self.set_i(LAST_TURN, 0);
                most_at
            }
        };
        self.set_i(chosen, pick);
        let at = pick as Ptr - 1;
        let v = self.h(starts + 2 * at);
        self.set_h(starts + 2 * at, v.wrapping_neg());
        let s = i32::from(v.wrapping_abs());
        let e = i32::from(self.h(ends + 2 * at));
        let last = e as Ptr - 1;
        let v = self.f(xs + 4 * last);
        self.set_f(px, v);
        let v = self.f(ys + 4 * last);
        self.set_f(py, v);
        let k = i32::from(self.h(kinds + 2 * (last - 1)).wrapping_neg());
        let (ux, uy, _) = unit_direction(
            self.f(xs + 4 * (last - 1)),
            self.f(ys + 4 * (last - 1)),
            self.f(xs + 4 * last),
            self.f(ys + 4 * last),
            k,
            tol,
        );
        self.set_f(dx, ux);
        self.set_f(dy, uy);
        let first = Ptr::from((s as i16).wrapping_sub(1));
        let v = self.run_area(xs + 4 * first, ys + 4 * first, kinds + 2 * first, e - s + 1);
        self.set_f(area, v);
        (true, left)
    }

    /// Starts a contour at the lowest leftmost first point of the untaken runs (see
    /// [`Self::next_contour`]): the point goes to (`*px`, `*py`) and (`*cx`, `*cy`), the
    /// heading (`*dx`, `*dy`) bisects the pair of a run ending there and a run starting
    /// there that turns least counterclockwise, and the first run is picked from there
    /// with `*area` matching none. Returns false when no run is left, or when more than
    /// [`RUNS_AT_START`] runs start or end at the point (raising the overflow flag).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn first_contour(
        &mut self,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        starts: Ptr,
        ends: Ptr,
        count: Ptr,
        chosen: Ptr,
        dx: Ptr,
        dy: Ptr,
        px: Ptr,
        py: Ptr,
        cx: Ptr,
        cy: Ptr,
        area: Ptr,
    ) -> bool {
        let n = self.i(count);
        if n <= 0 {
            return false;
        }
        let tol = self.f(CONSTS + 0x24);
        let x = |e: &Self, i: i32| e.f(xs + 4 * (i as Ptr - 1));
        let y = |e: &Self, i: i32| e.f(ys + 4 * (i as Ptr - 1));
        let mut from: Vec<i32> = Vec::new();
        let mut into: Vec<i32> = Vec::new();
        let mut none = true;
        for i in 1..=n {
            let s = i32::from(self.h(starts + 2 * (i as Ptr - 1)));
            let e = i32::from(self.h(ends + 2 * (i as Ptr - 1)));
            if s <= 0 {
                continue;
            }
            let lower = if none {
                true
            } else if !equal_within(x(self, s), self.f(px), tol) {
                self.f(px) > x(self, s)
            } else if !equal_within(y(self, s), self.f(py), tol) {
                y(self, s) > self.f(py)
            } else {
                if from.len() as i32 + 1 > RUNS_AT_START {
                    self.set_i(POINT_OVERFLOW, 1);
                    return false;
                }
                from.push(s);
                false
            };
            if lower {
                let v = x(self, s);
                self.set_f(px, v);
                let v = y(self, s);
                self.set_f(py, v);
                from.clear();
                from.push(s);
                into.clear();
            }
            none = false;
            if equal_within(x(self, e), self.f(px), tol)
                && equal_within(y(self, e), self.f(py), tol)
            {
                if into.len() as i32 + 1 > RUNS_AT_START {
                    self.set_i(POINT_OVERFLOW, 1);
                    return false;
                }
                into.push(e);
            }
        }
        let (mut best_in, mut best_out) = ((0.0f32, 0.0f32), (0.0f32, 0.0f32));
        let mut best = (0.9f32, -0.1f32);
        let mut first = true;
        for &s in &from {
            let k = i32::from(self.h(kinds + 2 * s as Ptr));
            let (ux, uy, _) = unit_direction(
                x(self, s),
                y(self, s),
                x(self, s + 1),
                y(self, s + 1),
                k,
                tol,
            );
            for &e in &into {
                let k = i32::from(self.h(kinds + 2 * (e as Ptr - 2)).wrapping_neg());
                let (vx, vy, _) = unit_direction(
                    x(self, e - 1),
                    y(self, e - 1),
                    x(self, e),
                    y(self, e),
                    k,
                    tol,
                );
                let turn = dot_cross(vx, vy, ux, uy, 0);
                if first || turns_past(best.0, best.1, turn.0, turn.1) {
                    best_in = (vx, vy);
                    best_out = (ux, uy);
                    best = turn;
                }
                first = false;
            }
        }
        if none {
            return false;
        }
        if first {
            let [a, b, c, d] = self.contour_leftover.0.map(f32::from_bits);
            best_in = (a, b);
            best_out = (c, d);
        } else {
            let v = [best_in.0, best_in.1, best_out.0, best_out.1];
            self.contour_leftover = Leftover(v.map(f32::to_bits));
        }
        let (bx, by) = bisector(best_in.0, best_in.1, best_out.0, best_out.1, tol);
        self.set_f(dx, bx);
        self.set_f(dy, by);
        let v = self.f(px);
        self.set_f(cx, v);
        let v = self.f(py);
        self.set_f(cy, v);
        self.set_f(area, NO_MATCH_AREA);
        self.next_contour(
            xs, ys, kinds, starts, ends, count, chosen, dx, dy, cx, cy, area,
        )
    }

    /// Traces the contour through the runs of [`Self::next_contour`] from its first run
    /// until it comes back to its start, listing the runs taken (`i16`, by number) in
    /// `list` and their count in `*n`. When the contour closes on the start of a run taken
    /// earlier, the runs before that one are given back and only the loop kept; when no
    /// run carries it on, the trace stops where it is. Returns false when no contour can
    /// be started.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn trace_contour(
        &mut self,
        list: Ptr,
        n: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        starts: Ptr,
        ends: Ptr,
        count: Ptr,
    ) -> bool {
        let mark = self.mark();
        let chosen = self.alloc(4);
        let dx = self.alloc(4);
        let dy = self.alloc(4);
        let px = self.alloc(4);
        let py = self.alloc(4);
        let cx = self.alloc(4);
        let cy = self.alloc(4);
        let area = self.alloc(4);
        let found = self.first_contour(
            xs, ys, kinds, starts, ends, count, chosen, dx, dy, px, py, cx, cy, area,
        );
        if found {
            let state = [chosen, dx, dy, px, py, cx, cy, area];
            self.close_contour(list, n, xs, ys, kinds, starts, ends, count, state);
        }
        self.release(mark);
        found
    }

    /// The tracing loop of [`Self::trace_contour`] once its first run is taken; `state`
    /// holds the run taken, the heading, the start, the current point and the area.
    #[allow(clippy::too_many_arguments)]
    fn close_contour(
        &mut self,
        list: Ptr,
        n: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        starts: Ptr,
        ends: Ptr,
        count: Ptr,
        state: [Ptr; 8],
    ) {
        let [chosen, dx, dy, px, py, cx, cy, area] = state;
        let tol = self.f(CONSTS + 0x24);
        self.set_i(n, 1);
        let v = self.i(chosen) as i16;
        self.set_h(list, v);
        loop {
            if equal_within(self.f(px), self.f(cx), tol)
                && equal_within(self.f(py), self.f(cy), tol)
            {
                return;
            }
            let (taken, left) = self.contour_step(
                xs, ys, kinds, starts, ends, count, chosen, dx, dy, cx, cy, area,
            );
            let words = &mut self.contour_leftover.0;
            if let Some(n) = left.most_n {
                words[0] = n as u32;
            }
            if let Some(x) = left.last_ux {
                words[2] = x.to_bits();
            }
            words[3] = left.end_n as u32;
            if !taken {
                return;
            }
            let old = self.i(n);
            self.set_i(n, old + 1);
            let v = self.i(chosen) as i16;
            self.set_h(list + 2 * old as Ptr, v);
            let mut j = old;
            while j > 1 {
                let run = Ptr::from(self.h(list + 2 * (j as Ptr - 1)));
                let s = self.h(starts + 2 * (run - 1)).wrapping_abs();
                let at = Ptr::from(s.wrapping_sub(1));
                if equal_within(self.f(cx), self.f(xs + 4 * at), tol)
                    && equal_within(self.f(cy), self.f(ys + 4 * at), tol)
                {
                    for t in 0..(j - 1) as Ptr {
                        let run = Ptr::from(self.h(list + 2 * t));
                        let v = self.h(starts + 2 * (run - 1)).wrapping_abs();
                        self.set_h(starts + 2 * (run - 1), v);
                    }
                    let total = self.i(n);
                    if total < j {
                        self.set_i(n, 0);
                    } else {
                        for t in j..=total {
                            let v = self.h(list + 2 * (t as Ptr - 1));
                            self.set_h(list + 2 * (t - j) as Ptr, v);
                        }
                        self.set_i(n, total - j + 1);
                    }
                    return;
                }
                j -= 1;
            }
        }
    }

    /// A point beside the middle of a step, `*d` off to the left (or to the right for a
    /// negative `*side`; on the step for a `*side` within tolerance of zero): the step
    /// runs over points 1 and 2 of `xs`, `ys` (`f32`), or for an arc (`*kind` ±1) from
    /// point 1 round centre 2 to 3, its middle taken off the centre by the radius.
    /// Written to (`*x`, `*y`).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn side_point(
        &mut self,
        x: Ptr,
        y: Ptr,
        side: Ptr,
        xs: Ptr,
        ys: Ptr,
        kind: Ptr,
        d: Ptr,
    ) {
        let tol = self.f(CONSTS + 0x24);
        let s = self.f(side);
        let mut off = 0.0f32;
        if !(tol > s.abs()) {
            off = if s > 0.0 { self.f(d) } else { -self.f(d) };
        }
        let p = |e: &Self, i: Ptr| (e.f(xs + 4 * i), e.f(ys + 4 * i));
        let (x0, y0) = p(self, 0);
        let (x1, y1) = p(self, 1);
        let k = self.h(kind);
        let (ux, uy, bx, by) = if k.wrapping_abs() == 1 {
            let r = ((x0 - x1) * (x0 - x1) + (y0 - y1) * (y0 - y1)).sqrt();
            let (x2, y2) = p(self, 2);
            let (ux, uy, _) = unit_direction(x0, y0, x2, y2, 0, tol);
            off = if k == 1 { off - r } else { off + r };
            (ux, uy, x1, y1)
        } else {
            let (ux, uy, _) = unit_direction(x0, y0, x1, y1, 0, tol);
            (ux, uy, (x0 + x1) * 0.5, (y0 + y1) * 0.5)
        };
        self.set_f(x, off * uy + bx);
        self.set_f(y, by - off * ux);
    }
}
