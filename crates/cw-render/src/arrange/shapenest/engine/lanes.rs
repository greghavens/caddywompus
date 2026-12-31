//! Offset lanes: up to four outlines built side by side while a shape is offset, each in
//! its own share of the first store's point window and paged through the region file.
//!
//! The lane bookkeeping sits past the window's points (offsets from [`LANES`]); `k`
//! numbers lanes from 1:
//! - the last two points of the step before (`+0xa000` x, `+0xa020` y), of the step
//!   being added (`+0xa040`, `+0xa060`) and of the lane's first step (`+0xa080`,
//!   `+0xa0a0`), two `f32` a lane each;
//! - arc centres of the step before (`+0xa0c0` x, `+0xa0d0` y), of the step being added
//!   (`+0xa0e0`, `+0xa0f0`) and of the first step (`+0xa100`, `+0xa110`), one `f32` a
//!   lane;
//! - step kinds (`i16`) before (`+0xa120`), being added (`+0xa128`) and first (`+0xa130`);
//! - points a lane holds in the window (`+0xa138`) and records a lane's page spans
//!   (`+0xa13c`), both `i32`;
//! - by lane (`i32`): the first record (`+0xa140`), the record of the page in the window
//!   (`+0xa150`), whether the window's page has changed (`+0xa160`), the records between
//!   pages (`+0xa170`) and the points added (`+0xa180`);
//! - by lane (`u8`, `+0xa190`): whether the next corner is to be taken as it is.

use super::inter::equal_within;
use super::layout::{CONSTS, REGION_STORES, UNIT_REGIONS};
use super::{Engine, Ptr};

/// The first store's window, which the lanes share.
const LANES: Ptr = REGION_STORES[0];
/// Bytes in a record.
const RECORD: i32 = 2048;

/// Lane field `off` of lane `k` for a field of `size` bytes a lane.
fn lane(off: Ptr, size: Ptr, k: i32) -> Ptr {
    LANES + off + size * (k as Ptr - 1)
}

/// Points a lane holds in the window.
pub(crate) const PER_LANE: Ptr = LANES + 0xa138;
/// Records a lane's page spans.
pub(crate) const LANE_PAGES: Ptr = LANES + 0xa13c;

pub(crate) fn first_record(k: i32) -> Ptr {
    lane(0xa140, 4, k)
}
pub(crate) fn page_record(k: i32) -> Ptr {
    lane(0xa150, 4, k)
}
pub(crate) fn page_changed(k: i32) -> Ptr {
    lane(0xa160, 4, k)
}
pub(crate) fn record_step(k: i32) -> Ptr {
    lane(0xa170, 4, k)
}
pub(crate) fn lane_count(k: i32) -> Ptr {
    lane(0xa180, 4, k)
}
pub(crate) fn take_as_is(k: i32) -> Ptr {
    lane(0xa190, 1, k)
}
/// The step before's two points (x, y).
pub(crate) fn before_x(k: i32) -> Ptr {
    lane(0xa000, 8, k)
}
pub(crate) fn before_y(k: i32) -> Ptr {
    lane(0xa020, 8, k)
}
/// The step being added's two points.
pub(crate) fn step_x(k: i32) -> Ptr {
    lane(0xa040, 8, k)
}
pub(crate) fn step_y(k: i32) -> Ptr {
    lane(0xa060, 8, k)
}
/// The lane's first step's two points.
pub(crate) fn first_x(k: i32) -> Ptr {
    lane(0xa080, 8, k)
}
pub(crate) fn first_y(k: i32) -> Ptr {
    lane(0xa0a0, 8, k)
}
/// The arc centre of the step before.
pub(crate) fn before_cx(k: i32) -> Ptr {
    lane(0xa0c0, 4, k)
}
pub(crate) fn before_cy(k: i32) -> Ptr {
    lane(0xa0d0, 4, k)
}
/// The arc centre of the step being added.
pub(crate) fn step_cx(k: i32) -> Ptr {
    lane(0xa0e0, 4, k)
}
pub(crate) fn step_cy(k: i32) -> Ptr {
    lane(0xa0f0, 4, k)
}
/// The arc centre of the lane's first step.
pub(crate) fn first_cx(k: i32) -> Ptr {
    lane(0xa100, 4, k)
}
pub(crate) fn first_cy(k: i32) -> Ptr {
    lane(0xa110, 4, k)
}
/// Step kinds (`i16`): before, being added, first.
pub(crate) fn before_kind(k: i32) -> Ptr {
    lane(0xa120, 2, k)
}
pub(crate) fn step_kind(k: i32) -> Ptr {
    lane(0xa128, 2, k)
}
pub(crate) fn first_kind(k: i32) -> Ptr {
    lane(0xa130, 2, k)
}

impl Engine {
    /// Splits the window into `*n` lanes, each empty with its pages from its own first
    /// record on.
    pub(crate) fn reset_lanes(&mut self, n: Ptr) {
        let n = self.i(n);
        let pages = 8 / n;
        self.set_i(LANE_PAGES, pages);
        self.set_i(PER_LANE, 0x1000 / n);
        let mut r = 1i32;
        for k in 1..=n {
            self.set_i(first_record(k), r);
            self.set_i(record_step(k), 88);
            self.set_i(page_record(k), r - 88);
            self.set_i(page_changed(k), 0);
            self.set_i(lane_count(k), 0);
            self.m.set_b(take_as_is(k), 0);
            r = r.wrapping_add(pages);
        }
    }

    /// Writes (or reads) lane `k`'s window share as the records from `rec` on: its x and
    /// y pages, then its kinds (half as many).
    fn lane_records(&mut self, k: i32, rec: i32, write: bool) {
        let pages = self.i(LANE_PAGES);
        let first = (k - 1).wrapping_mul(pages);
        let mark = self.mark();
        let len = self.int(RECORD);
        let step = self.int(0);
        let r = self.alloc(4);
        let spans = [
            (1, pages, 0),
            (9, self.i(LANE_PAGES) + 8, 8),
            (17, self.i(LANE_PAGES) / 2 + 16, 16),
        ];
        for (from, to, page) in spans {
            let mut buf = LANES + RECORD as Ptr * (first as Ptr + page);
            for i in from..=to {
                self.set_i(r, rec - 1 + i);
                if write {
                    self.write_record(UNIT_REGIONS, r, buf, len, step);
                } else {
                    self.read_record(UNIT_REGIONS, r, buf, len, step);
                }
                buf += RECORD as Ptr;
            }
        }
        self.release(mark);
    }

    /// Brings record `*rec` into lane `*k`'s window share, writing back the page there
    /// when it has changed.
    pub(crate) fn lane_page(&mut self, k: Ptr, rec: Ptr) {
        let kv = self.i(k);
        let held = self.i(page_record(kv));
        if self.i(rec) == held {
            return;
        }
        if 0 < self.i(page_changed(kv)) {
            self.lane_records(kv, held, true);
        }
        let kv = self.i(k);
        self.set_i(page_changed(kv), 0);
        let r = self.i(rec);
        self.set_i(page_record(kv), r);
        self.lane_records(kv, r, false);
    }

    /// The window slot of lane `k`'s point `n`.
    fn lane_slot(&self, k: i32, n: i32) -> Ptr {
        let per = self.i(PER_LANE);
        let mut s = n % per;
        if s <= 0 {
            s = per;
        }
        ((k - 1) * per + s) as Ptr
    }

    /// Puts (`*x`, `*y`, `*kind`) in lane `k`'s window slot `at`.
    fn put_lane_point(&mut self, at: Ptr, x: Ptr, y: Ptr, kind: Ptr) {
        let v = self.i(x);
        self.set_i(LANES - 4 + 4 * at, v);
        let v = self.i(y);
        self.set_i(LANES + 0x3ffc + 4 * at, v);
        let v = self.h(kind);
        self.set_h(LANES + 0x7ffe + 2 * at, v);
    }

    /// Counts `*n` more points on lane `*k` and puts (`*x`, `*y`, `*kind`) at the last; a
    /// point opening a new page first writes back the page before (when it changed) and
    /// moves the lane on a page.
    pub(crate) fn lane_point(&mut self, k: Ptr, x: Ptr, y: Ptr, kind: Ptr, n: Ptr) {
        let kv = self.i(k);
        let c = self.i(n).wrapping_add(self.i(lane_count(kv)));
        self.set_i(lane_count(kv), c);
        let per = self.i(PER_LANE);
        let mut s = c % per;
        if s <= 0 {
            s = per;
        }
        if s == 1 {
            if 0 < self.i(page_changed(kv)) {
                let held = self.i(page_record(kv));
                self.lane_records(kv, held, true);
            }
            let kv = self.i(k);
            let v = self
                .i(page_record(kv))
                .wrapping_add(self.i(record_step(kv)));
            self.set_i(page_record(kv), v);
        }
        let kv = self.i(k);
        self.set_i(page_changed(kv), 1);
        let at = ((kv - 1) * self.i(PER_LANE) + s) as Ptr;
        self.put_lane_point(at, x, y, kind);
    }

    /// Replaces lane `*k`'s point `*n` with (`*x`, `*y`, `*kind`), bringing its page in.
    pub(crate) fn set_lane_point(&mut self, k: Ptr, x: Ptr, y: Ptr, kind: Ptr, n: Ptr) {
        let kv = self.i(k);
        let mark = self.mark();
        let page = (self.i(n) - 1) / self.i(PER_LANE);
        let rec = self.int(
            page.wrapping_mul(self.i(record_step(kv)))
                .wrapping_add(self.i(first_record(kv))),
        );
        self.lane_page(k, rec);
        self.release(mark);
        let kv = self.i(k);
        self.set_i(page_changed(kv), 1);
        let at = self.lane_slot(kv, self.i(n));
        self.put_lane_point(at, x, y, kind);
    }

    /// Adds to lane `*k` the line step from (`xs[0]`, `ys[0]`) to (`xs[1]`, `ys[1]`)
    /// moved by (`*dx0`, `*dy0`) at its start and (`*dx1`, `*dy1`) at its end. The lane's
    /// first step is kept as it is; a later one is met with the step before: where they
    /// cross (and the corner is not to be taken as it is) the crossing replaces the lane's
    /// last point and the step's end follows, otherwise both of the step's points follow.
    /// The step then becomes the step before.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn lane_line(
        &mut self,
        k: Ptr,
        xs: Ptr,
        ys: Ptr,
        dx0: Ptr,
        dy0: Ptr,
        dx1: Ptr,
        dy1: Ptr,
    ) {
        let kv = self.i(k);
        let x0 = self.f(xs) + self.f(dx0);
        self.set_f(step_x(kv), x0);
        let x1 = self.f(xs + 4) + self.f(dx1);
        self.set_f(step_x(kv) + 4, x1);
        let y0 = self.f(ys) + self.f(dy0);
        self.set_f(step_y(kv), y0);
        let y1 = self.f(ys + 4) + self.f(dy1);
        self.set_f(step_y(kv) + 4, y1);
        self.set_h(step_kind(kv), 0);
        let mark = self.mark();
        let one = self.int(1);
        let none = self.int(0);
        let mode = self.int(0);
        let xo = self.alloc(8);
        let yo = self.alloc(8);
        let count = self.alloc(4);
        let end_only = if self.i(lane_count(kv)) <= 0 {
            self.set_f(first_x(kv), x0);
            self.set_f(first_x(kv) + 4, x1);
            self.set_f(first_y(kv), y0);
            self.set_f(first_y(kv) + 4, y1);
            self.set_h(first_kind(kv), 0);
            false
        } else {
            let met = if self.h(before_kind(kv)) != 0 {
                self.line_arc(
                    step_x(kv),
                    step_y(kv),
                    before_x(kv),
                    before_y(kv),
                    before_cx(kv),
                    before_cy(kv),
                    xo,
                    yo,
                    count,
                    mode,
                )
            } else {
                self.line_cross(
                    before_x(kv),
                    before_y(kv),
                    step_x(kv),
                    step_y(kv),
                    xo,
                    yo,
                    count,
                    mode,
                )
            };
            if met {
                let kv = self.i(k);
                let as_is = self.m.b(take_as_is(kv));
                self.m.set_b(take_as_is(kv), 0);
                if as_is == 0 {
                    self.lane_point(k, xo, yo, step_kind(kv), none);
                    true
                } else {
                    false
                }
            } else {
                false
            }
        };
        if !end_only {
            let kv = self.i(k);
            self.m.set_b(take_as_is(kv), 0);
            self.lane_point(k, step_x(kv), step_y(kv), step_kind(kv), one);
        }
        let kv = self.i(k);
        self.lane_point(k, step_x(kv) + 4, step_y(kv) + 4, step_kind(kv), one);
        let kv = self.i(k);
        for (to, from) in [(before_x(kv), step_x(kv)), (before_y(kv), step_y(kv))] {
            let v = self.i(from);
            self.set_i(to, v);
            let v = self.i(from + 4);
            self.set_i(to + 4, v);
        }
        self.set_h(before_kind(kv), 0);
        self.release(mark);
    }

    /// Adds to lane `*k` the arc step of kind `*kind` from (`*x0`, `*y0`) about (`*cx`,
    /// `*cy`) to (`*x1`, `*y1`), its ends moved by (`*dx`, `*dy`) and its centre by `*dy`
    /// in both x and y (as the nester does). The lane's first step is kept as it is; a
    /// later one is met with the step before, and where they cross the crossing replaces
    /// the lane's last point, otherwise the step's start follows. The centre and the end
    /// follow in either case, and the step becomes the step before.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn lane_arc(
        &mut self,
        k: Ptr,
        x0: Ptr,
        y0: Ptr,
        cx: Ptr,
        cy: Ptr,
        x1: Ptr,
        y1: Ptr,
        kind: Ptr,
        dx: Ptr,
        dy: Ptr,
    ) {
        let kv = self.i(k);
        let ox = self.f(dx);
        let sx0 = ox + self.f(x0);
        self.set_f(step_x(kv), sx0);
        let sx1 = ox + self.f(x1);
        self.set_f(step_x(kv) + 4, sx1);
        let oy = self.f(dy);
        let sy0 = oy + self.f(y0);
        self.set_f(step_y(kv), sy0);
        let sy1 = oy + self.f(y1);
        self.set_f(step_y(kv) + 4, sy1);
        let kd = self.h(kind);
        self.set_h(step_kind(kv), kd);
        let scx = oy + self.f(cx);
        self.set_f(step_cx(kv), scx);
        let scy = oy + self.f(cy);
        self.set_f(step_cy(kv), scy);
        let mark = self.mark();
        let one = self.int(1);
        let none = self.int(0);
        let mode = self.int(0);
        let plain = self.alloc(4);
        self.set_h(plain, 0);
        let xo = self.alloc(8);
        let yo = self.alloc(8);
        let count = self.alloc(4);
        let met = if self.i(lane_count(kv)) < 1 {
            let v = self.i(step_x(kv));
            self.set_i(first_x(kv), v);
            self.set_f(first_x(kv) + 4, sx1);
            let v = self.i(step_y(kv));
            self.set_i(first_y(kv), v);
            self.set_f(first_y(kv) + 4, sy1);
            self.set_h(first_kind(kv), kd);
            self.set_f(first_cx(kv), scx);
            self.set_f(first_cy(kv), scy);
            false
        } else if self.h(before_kind(kv)) == 0 {
            self.line_arc(
                before_x(kv),
                before_y(kv),
                step_x(kv),
                step_y(kv),
                step_cx(kv),
                step_cy(kv),
                xo,
                yo,
                count,
                mode,
            )
        } else {
            self.arc_arc(
                before_x(kv),
                before_y(kv),
                before_cx(kv),
                before_cy(kv),
                step_x(kv),
                step_y(kv),
                step_cx(kv),
                step_cy(kv),
                xo,
                yo,
                count,
                mode,
            )
        };
        if met {
            self.lane_point(k, xo, yo, plain, none);
        } else {
            let kv = self.i(k);
            self.lane_point(k, step_x(kv), step_y(kv), plain, one);
        }
        let kv = self.i(k);
        self.lane_point(k, step_cx(kv), step_cy(kv), step_kind(kv), one);
        let kv = self.i(k);
        self.lane_point(k, step_x(kv) + 4, step_y(kv) + 4, plain, one);
        let kv = self.i(k);
        for (to, from) in [(before_x(kv), step_x(kv)), (before_y(kv), step_y(kv))] {
            let v = self.i(from);
            self.set_i(to, v);
            let v = self.i(from + 4);
            self.set_i(to + 4, v);
        }
        let v = self.h(kind);
        self.set_h(before_kind(kv), v);
        let v = self.i(step_cx(kv));
        self.set_i(before_cx(kv), v);
        let v = self.i(step_cy(kv));
        self.set_i(before_cy(kv), v);
        self.release(mark);
    }

    /// Closes each lane that holds points and does not already end where it starts.
    /// A lane of at least four points whose last step meets its first step has the
    /// crossing put in place of both its last point and its first (unless the corner is
    /// to be taken as it is); otherwise the lane's first point is added again at its end.
    pub(crate) fn close_lanes(&mut self) {
        let mark = self.mark();
        let kind = self.alloc(4);
        self.set_h(kind, 0);
        let k = self.alloc(4);
        let xo = self.alloc(8);
        let yo = self.alloc(8);
        let count = self.alloc(4);
        let mode = self.int(0);
        let none = self.int(0);
        let one = self.int(1);
        let tol = CONSTS + 0x24;
        let lanes = 8 / self.i(LANE_PAGES);
        self.set_i(k, 1);
        while self.i(k) <= lanes {
            let kv = self.i(k);
            if self.i(lane_count(kv)) > 0 {
                let closed =
                    equal_within(self.f(first_x(kv)), self.f(before_x(kv) + 4), self.f(tol))
                        && equal_within(self.f(first_y(kv)), self.f(before_y(kv) + 4), self.f(tol));
                if !closed {
                    let met = 3 < self.i(lane_count(kv))
                        && match (self.h(first_kind(kv)) != 0, self.h(before_kind(kv)) != 0) {
                            (false, false) => self.line_cross(
                                before_x(kv),
                                before_y(kv),
                                first_x(kv),
                                first_y(kv),
                                xo,
                                yo,
                                count,
                                mode,
                            ),
                            (false, true) => self.line_arc(
                                first_x(kv),
                                first_y(kv),
                                before_x(kv),
                                before_y(kv),
                                before_cx(kv),
                                before_cy(kv),
                                xo,
                                yo,
                                count,
                                mode,
                            ),
                            (true, false) => self.line_arc(
                                before_x(kv),
                                before_y(kv),
                                first_x(kv),
                                first_y(kv),
                                first_cx(kv),
                                first_cy(kv),
                                xo,
                                yo,
                                count,
                                mode,
                            ),
                            (true, true) => self.arc_arc(
                                before_x(kv),
                                before_y(kv),
                                before_cx(kv),
                                before_cy(kv),
                                first_x(kv),
                                first_y(kv),
                                first_cx(kv),
                                first_cy(kv),
                                xo,
                                yo,
                                count,
                                mode,
                            ),
                        };
                    let as_is = if met {
                        let v = self.m.b(take_as_is(kv));
                        self.m.set_b(take_as_is(kv), 0);
                        v != 0
                    } else {
                        self.m.set_b(take_as_is(kv), 0);
                        true
                    };
                    if as_is {
                        self.lane_point(k, first_x(kv), first_y(kv), kind, one);
                    } else {
                        self.lane_point(k, xo, yo, kind, none);
                        self.set_lane_point(k, xo, yo, kind, one);
                    }
                }
            }
            self.set_i(k, self.i(k) + 1);
        }
        self.release(mark);
    }
}
