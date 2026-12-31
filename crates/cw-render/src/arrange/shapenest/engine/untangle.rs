//! Untangling offset lanes: each lane built while a shape was offset is broken where it
//! crosses itself and rebuilt into clean shapes in a scratch store, which are then copied
//! (and, for a sweep, copied again at its other corners) into the store being built.

use super::inter::equal_within;
use super::lanes::{LANE_PAGES, PER_LANE, first_record, lane_count, record_step};
use super::layout::{
    CONSTS, MERGE_CONTOUR, MERGE_CROSS_COUNT, MERGE_CROSS_FROM, MERGE_CROSS_OWNER,
    MERGE_CROSS_STEP, MERGE_CROSS_X, MERGE_CROSS_Y, MERGE_CROSSINGS, MERGE_ENDS, MERGE_KIND,
    MERGE_RUNS, MERGE_STARTS, MERGE_X, MERGE_Y, POINT_OVERFLOW, REGION_HEAD, REGION_STORES, SWEEP,
};
use super::region::{ShapePage, group_count};
use super::{Engine, Ptr};

/// The window the lanes share.
const LANES: Ptr = REGION_STORES[0];
/// Slots in each merge scratch array; the last slot stands for the one before the first.
const SCRATCH: Ptr = 4000;
/// How near the sweep's corner direction must come to an axis, or its two parts to one
/// size, to count as such.
const SWEEP_TOL: f32 = 0.001;

/// Where store `b`'s flag for its first page sits in the region header.
pub(crate) fn store_flag(b: i32) -> Ptr {
    REGION_HEAD + 0x32c + 4 * b as Ptr
}

impl Engine {
    /// Rebuilds the offset lanes into store `*b` (point window `xs`/`ys`/`kinds`, shape
    /// page `page`), through store `*t` (window `txs`/`tys`/`tkinds`, page `tmp`), which
    /// is emptied first and takes the store's first-page flag.
    ///
    /// Each lane's points are paged in and gathered into the merge scratch, the lowest
    /// leftmost point kept as the start. Walking the lane backwards from its end, each
    /// step (an arc taken whole, centre and all) is broken where it crosses the earlier
    /// part of the lane and the breaks are laid in; the first point closes it. A lane's
    /// slots past its last page reach only as far as the last page's count, and on
    /// earlier pages the bound left from before is used. The traced contours become a
    /// group of `*t` and shapes whose depth does not suit their area are dropped. The
    /// point limit stops the work.
    ///
    /// Then by the bits of `*flags`, groups of `*t` are copied into `*b`: bit 0 the first
    /// as it is; bit 1 the first or second as it is; bit 2 one moved by the sweep's first
    /// corner offsets (a duplicate of the copy just made when bit 0 is set); bit 3 one
    /// moved a quarter turn on; bit 4 with bit 0 or 1, and bit 4 with bit 2, the next
    /// ones; bits 4 and 3 together the last. For a sweep of kind 2 these are duplicates
    /// of groups already copied, moved along the sweep, with special cases when its
    /// direction runs along an axis or on a diagonal.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn untangle_lanes(
        &mut self,
        b: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        page: ShapePage,
        t: Ptr,
        txs: Ptr,
        tys: Ptr,
        tkinds: Ptr,
        tmp: ShapePage,
        flags: Ptr,
    ) {
        let mark = self.mark();
        let flag = store_flag(self.i(b));
        self.reset_store(t, flag);
        if self.rebuild_lanes(t, txs, tys, tkinds, tmp) {
            self.copy_lanes_out(b, xs, ys, kinds, page, t, txs, tys, tkinds, tmp, flags);
        }
        self.release(mark);
    }

    /// The lane part of [`Self::untangle_lanes`]. Returns false when the point limit
    /// was passed.
    fn rebuild_lanes(&mut self, t: Ptr, txs: Ptr, tys: Ptr, tkinds: Ptr, tmp: ShapePage) -> bool {
        let tol = self.f(CONSTS + 0x24);
        let k = self.int(1);
        let rec = self.int(0);
        let np = self.int(0);
        let lo = self.int(0);
        let hi = self.int(0);
        let cur = self.int(0);
        let px = self.int(0);
        let py = self.int(0);
        let sx = self.alloc(12);
        let sy = self.alloc(12);
        let one = self.int(1);
        let zero = self.int(0);
        let level = self.int(0);
        let lanes = 8 / self.i(LANE_PAGES);
        if lanes <= 0 {
            return true;
        }
        let x_at = |n: i32| MERGE_X + 4 * (n as Ptr - 1);
        let y_at = |n: i32| MERGE_Y + 4 * (n as Ptr - 1);
        let kind_at = |n: i32| MERGE_KIND + 2 * (n as Ptr - 1);
        loop {
            let kv = self.i(k);
            let first = self.i(first_record(kv));
            let count = self.i(lane_count(kv));
            let step = self.i(record_step(kv));
            let last = (count.wrapping_sub(1) / self.i(PER_LANE))
                .wrapping_mul(step)
                .wrapping_add(first)
                .wrapping_sub(i32::from(count <= 0));
            self.set_i(np, 0);
            self.set_i(rec, first);
            let trips = if step < 0 {
                (first >= last)
                    .then(|| first.wrapping_sub(last) as u32 / step.wrapping_neg() as u32)
            } else {
                (first <= last).then(|| last.wrapping_sub(first) as u32 / step as u32)
            };
            if let Some(trips) = trips {
                for _ in 0..=trips {
                    self.lane_page(k, rec);
                    let kv = self.i(k);
                    let per = self.i(PER_LANE);
                    let base = kv.wrapping_sub(1).wrapping_mul(per);
                    let from = base.wrapping_add(1);
                    self.set_i(lo, from);
                    let r = self.i(rec);
                    if r == last {
                        let left = self.i(lane_count(kv)) % per;
                        let n = if left > 0 { left } else { per };
                        self.set_i(hi, n.wrapping_add(base));
                    }
                    if r == self.i(first_record(kv)) {
                        let v = self.i(LANES + 4 * base as Ptr);
                        self.set_i(px, v);
                        let v = self.i(LANES + 0x4000 + 4 * base as Ptr);
                        self.set_i(py, v);
                    }
                    let to = self.i(hi);
                    let mut j = from;
                    while j <= to {
                        let n = self.i(np);
                        self.set_i(np, n.wrapping_add(1));
                        let (s, d) = (j as Ptr - 1, n as Ptr);
                        let v = self.i(LANES + 4 * s);
                        self.set_i(MERGE_X + 4 * d, v);
                        let v = self.i(LANES + 0x4000 + 4 * s);
                        self.set_i(MERGE_Y + 4 * d, v);
                        let v = self.h(LANES + 0x8000 + 2 * s);
                        self.set_h(MERGE_KIND + 2 * d, v);
                        let (x, y) = (self.f(MERGE_X + 4 * d), self.f(MERGE_Y + 4 * d));
                        let take = if equal_within(self.f(px), x, tol) {
                            y > self.f(py)
                        } else {
                            self.f(px) > x
                        };
                        if take {
                            self.set_f(px, x);
                            self.set_f(py, y);
                        }
                        j += 1;
                    }
                    let r = self.i(rec).wrapping_add(step);
                    self.set_i(rec, r);
                }
            }
            self.set_h(MERGE_ENDS, SCRATCH as i16);
            self.set_h(MERGE_STARTS, SCRATCH as i16);
            let n = self.i(np);
            let wrap = SCRATCH - 1;
            let xl = self.i(x_at(n));
            self.set_i(MERGE_X + 4 * wrap, xl);
            let yl = self.i(y_at(n));
            self.set_i(MERGE_Y + 4 * wrap, yl);
            let kl = self.h(kind_at(n));
            self.set_h(MERGE_KIND + 2 * wrap, kl);
            self.set_i(MERGE_CROSS_COUNT, 0);
            self.set_i(MERGE_RUNS, 0);
            self.set_i(cur, n);
            self.set_i(sx + 4, xl);
            self.set_i(sy + 4, yl);
            let start = 2 + i32::from(self.h(kind_at(2)).wrapping_abs() == 1);
            let mut i = start;
            while i < n {
                let c = self.i(cur).wrapping_sub(1);
                self.set_i(cur, c);
                let v = self.i(x_at(c));
                self.set_i(sx, v);
                let v = self.i(y_at(c));
                self.set_i(sy, v);
                if self.h(kind_at(c)).wrapping_abs() == 1 {
                    for p in [sx, sy] {
                        let v = self.i(p + 4);
                        self.set_i(p + 8, v);
                        let v = self.i(p);
                        self.set_i(p + 4, v);
                    }
                    i += 1;
                    continue;
                }
                self.set_i(lo, if i == start { i } else { 1 });
                let open = i32::from(self.h(kind_at(c - 1)).wrapping_abs() != 1);
                self.set_i(hi, c.wrapping_sub(2).wrapping_add(open));
                self.find_breaks(
                    sx,
                    sy,
                    kind_at(c + 1),
                    cur,
                    MERGE_X,
                    MERGE_Y,
                    MERGE_KIND,
                    lo,
                    hi,
                    MERGE_CROSS_X,
                    MERGE_CROSS_Y,
                    MERGE_CROSS_STEP,
                    MERGE_CROSS_COUNT,
                );
                let next = kind_at(self.i(cur) + 1);
                self.lay_breaks(
                    sx,
                    sy,
                    next,
                    cur,
                    MERGE_CROSS_X,
                    MERGE_CROSS_Y,
                    MERGE_CROSS_STEP,
                    MERGE_CROSS_COUNT,
                    MERGE_X,
                    MERGE_Y,
                    MERGE_KIND,
                    MERGE_STARTS,
                    MERGE_ENDS,
                    MERGE_RUNS,
                    px,
                    py,
                    np,
                );
                if self.i(POINT_OVERFLOW) != 0 {
                    return false;
                }
                for p in [sx, sy] {
                    let v = self.i(p);
                    self.set_i(p + 4, v);
                }
                i += 1;
            }
            if self.i(np) > 0 {
                self.lay_breaks(
                    MERGE_X,
                    MERGE_Y,
                    kind_at(2),
                    one,
                    MERGE_CROSS_X,
                    MERGE_CROSS_Y,
                    MERGE_CROSS_STEP,
                    MERGE_CROSS_COUNT,
                    MERGE_X,
                    MERGE_Y,
                    MERGE_KIND,
                    MERGE_STARTS,
                    MERGE_ENDS,
                    MERGE_RUNS,
                    px,
                    py,
                    np,
                );
            }
            if self.i(POINT_OVERFLOW) != 0 {
                return false;
            }
            let run = self.i(MERGE_RUNS);
            let r = run as Ptr;
            if self.h(MERGE_STARTS + 2 * r) != self.h(MERGE_ENDS + 2 * r) {
                self.set_i(MERGE_RUNS, run.wrapping_add(1));
            }
            self.rebuild_contours(
                t, txs, tys, tkinds, tmp.a, tmp.b, tmp.bx, tmp.c, tmp.d, tmp.kind, tmp.e, tmp.f,
                tmp.first,
            );
            if self.i(POINT_OVERFLOW) != 0 {
                return false;
            }
            let held = i32::from(self.i(store_flag(self.i(t))) != 0);
            self.set_i(level, held);
            self.drop_bad_shapes(
                t,
                k,
                tmp.a,
                tmp.kind,
                MERGE_CONTOUR,
                MERGE_CROSS_FROM,
                MERGE_CROSS_OWNER,
                MERGE_CROSSINGS,
                zero,
                level,
            );
            let next = self.i(k).wrapping_add(1);
            self.set_i(k, next);
            if next > lanes {
                return true;
            }
        }
    }

    /// The copying part of [`Self::untangle_lanes`].
    #[allow(clippy::too_many_arguments)]
    fn copy_lanes_out(
        &mut self,
        b: Ptr,
        xs: Ptr,
        ys: Ptr,
        kinds: Ptr,
        page: ShapePage,
        t: Ptr,
        txs: Ptr,
        tys: Ptr,
        tkinds: Ptr,
        tmp: ShapePage,
        flags: Ptr,
    ) {
        let one = self.int(1);
        let zero = self.int(0);
        let mode = self.int(0);
        let dx = self.int(0);
        let dy = self.int(0);
        let grp = self.int(0);
        let copy = |e: &mut Self, g: Ptr, dx: Ptr, dy: Ptr| {
            e.copy_group(page, b, txs, tys, tkinds, tmp, t, g, dx, dy);
        };
        let dup = |e: &mut Self, g: i32, x: f32, y: f32| {
            e.set_i(grp, g);
            e.set_f(dx, x);
            e.set_f(dy, y);
            e.duplicate_group(
                xs, ys, kinds, page, b, grp, txs, tys, tkinds, tmp, t, dx, dy,
            );
        };
        let moved = |e: &mut Self, x: f32, y: f32| {
            e.set_f(dx, x);
            e.set_f(dy, y);
            copy(e, mode, dx, dy);
        };
        let groups = |e: &Self| e.i(group_count(e.i(b)));
        let s = |e: &Self, off: Ptr| e.f(SWEEP + off);
        let odd = |e: &Self| e.i(flags) % 2 > 0;
        let bits = |e: &Self, m: i32| e.i(flags) & m;
        // Whether the sweep's corner direction runs along an axis, whether its two parts
        // have one size, and whether they are equal.
        let along_axis = |e: &Self| SWEEP_TOL >= s(e, 0).abs() || SWEEP_TOL >= s(e, 8).abs();
        let diagonal = |e: &Self| equal_within(s(e, 0).abs(), s(e, 8).abs(), SWEEP_TOL);
        let same = |e: &Self| equal_within(s(e, 0), s(e, 8), SWEEP_TOL);
        let kind2 = |e: &Self| e.i(SWEEP + 0x28) == 2;
        // The group counts after the earlier copies (left 0 when that copy is skipped).
        let (mut after_second, mut after_third, mut after_fourth) = (0, 0, 0);
        let (mut after_fifth, mut after_sixth) = (0, 0);

        if odd(self) {
            copy(self, one, zero, zero);
        }
        self.set_i(mode, 2 - i32::from(bits(self, 5) == 0));
        if bits(self, 2) != 0 {
            copy(self, mode, zero, zero);
            after_second = groups(self);
        }
        if bits(self, 4) != 0 {
            let k = self.i(SWEEP + 0x28) as Ptr;
            let x = s(self, 0x10) + s(self, 0xc + 4 * k);
            let y = s(self, 0x1c) + s(self, 0x18 + 4 * k);
            if odd(self) {
                dup(self, 1, x, y);
            } else {
                self.set_f(dx, x);
                self.set_f(dy, y);
                copy(self, one, dx, dy);
            }
            after_third = groups(self);
        }
        if bits(self, 8) != 0 {
            let k = self.i(SWEEP + 0x28) as Ptr;
            let x = -s(self, 0x1c) - s(self, 0x18 + 4 * k);
            let y = s(self, 0x10) + s(self, 0xc + 4 * k);
            if bits(self, 2) == 0 {
                moved(self, x, y);
            } else {
                dup(self, after_second, x, y);
            }
            after_fourth = groups(self);
        }
        self.set_i(mode, 3 - i32::from(bits(self, 10) == 0));
        if bits(self, 0x11) > 0x10 {
            if kind2(self) && along_axis(self) {
                dup(self, 1, s(self, 0x10) + s(self, 0x14), 0.0);
            } else if kind2(self) && diagonal(self) && bits(self, 0xa) != 0 {
                let t0 = if same(self) {
                    s(self, 0x10) - s(self, 0x1c)
                } else {
                    s(self, 0x14) - s(self, 0x1c)
                };
                if bits(self, 2) != 0 {
                    dup(self, after_second, t0, t0);
                } else {
                    let y = (t0 - s(self, 0x10)) - s(self, 0x14);
                    let x = (t0 + s(self, 0x1c)) + s(self, 0x20);
                    dup(self, after_fourth, x, y);
                }
            } else {
                copy(self, mode, zero, zero);
            }
            after_fifth = groups(self);
        }
        self.set_i(mode, i32::from(bits(self, 5) != 0) * 2 + 2);
        if bits(self, 0x12) > 0x11 {
            if kind2(self) && along_axis(self) {
                dup(self, after_second, -s(self, 0x1c) - s(self, 0x20), 0.0);
            } else if kind2(self) && diagonal(self) && bits(self, 5) != 0 {
                let t0 = if same(self) {
                    -s(self, 0x1c) - s(self, 0x14)
                } else {
                    -s(self, 0x20) - s(self, 0x14)
                };
                if odd(self) {
                    let y = (t0 + s(self, 0x1c)) + s(self, 0x20);
                    let x = (t0 + s(self, 0x10)) + s(self, 0x14);
                    dup(self, 1, x, y);
                } else {
                    dup(self, after_third, t0, t0);
                }
            } else {
                copy(self, mode, zero, zero);
            }
            after_sixth = groups(self);
        }
        self.set_i(mode, 3 - i32::from(bits(self, 10) == 0));
        if bits(self, 0x14) > 0x13 {
            let x = -s(self, 0x10) - s(self, 0x14);
            let y = s(self, 0x1c) + s(self, 0x20);
            if !kind2(self) {
                moved(self, x, y);
            } else if odd(self) {
                dup(self, after_fifth, x, y);
            } else if along_axis(self) {
                dup(self, after_third, x, 0.0);
            } else if diagonal(self) && bits(self, 0xa) != 0 {
                let t0 = if same(self) {
                    s(self, 0x10) - s(self, 0x1c)
                } else {
                    s(self, 0x14) - s(self, 0x1c)
                };
                if bits(self, 2) != 0 {
                    let y = (t0 + s(self, 0x1c)) + s(self, 0x20);
                    let x = (t0 - s(self, 0x10)) - s(self, 0x14);
                    dup(self, after_second, x, y);
                } else {
                    let v =
                        (((t0 - s(self, 0x10)) - s(self, 0x14)) + s(self, 0x1c)) + s(self, 0x20);
                    dup(self, after_fourth, v, v);
                }
            } else {
                moved(self, x, y);
            }
        }
        self.set_i(mode, i32::from(bits(self, 5) != 0) * 2 + 2);
        if bits(self, 0x18) <= 0x17 {
            return;
        }
        let x = s(self, 0x1c) + s(self, 0x20);
        let y = s(self, 0x10) + s(self, 0x14);
        if !kind2(self) {
            moved(self, x, y);
        } else if bits(self, 2) != 0 {
            dup(self, after_sixth, x, y);
        } else if along_axis(self) {
            dup(self, after_fourth, x, 0.0);
        } else if diagonal(self) && bits(self, 5) != 0 {
            let t0 = if same(self) {
                s(self, 0x10) + s(self, 0x20)
            } else {
                s(self, 0x10) + s(self, 0x1c)
            };
            if odd(self) {
                after_third = 1;
                dup(self, after_third, t0, t0);
            } else {
                let y = (t0 - s(self, 0x1c)) - s(self, 0x20);
                let x = (t0 - s(self, 0x10)) - s(self, 0x14);
                dup(self, after_third, x, y);
            }
        } else {
            moved(self, x, y);
        }
    }
}
