//! The paged shape store: shapes and their outline points are appended to fixed-size pages,
//! and a full page is written out as one record of a direct-access file.

use std::collections::HashMap;

use super::arcs::{Consts, unit_dir};
use super::bbox::{Angles, Fan, Step, step_arc, step_init, step_point};
use super::geo::{Geo, KIND_LINE, KIND_MARK, is_contour, is_label, is_nesting};
use super::mem::{Block, near};

/// Shapes per shape page.
pub(crate) const SHAPES_PER_PAGE: i32 = 85;
/// Points per point page.
pub(crate) const POINTS_PER_PAGE: i32 = 93;
/// Bytes of a page that go to its record.
const RECORD_LEN: usize = 2048;
/// Bytes of a page block, its bookkeeping included.
pub(crate) const PAGE_LEN: usize = 2080;

// Shape page: per shape area, perimeter, two outline marks, centroid; then the first point of
// each shape; then bookkeeping.
const SH_AREA: isize = 0;
const SH_PERIM: isize = 340;
const SH_MARK1: isize = 680;
const SH_MARK2: isize = 850;
const SH_CX: isize = 1020;
const SH_CY: isize = 1360;
const SH_FIRST: isize = 1700;
const SH_BASE: isize = 2048;
const SH_PAGE: isize = 2052;
const SH_DIRTY: isize = 2056;
const SH_COUNT: isize = 2060;

// Point page: per point x, y, unit direction to the next point and its length, kind; then
// bookkeeping.
const PT_X: isize = 0;
const PT_Y: isize = 372;
const PT_UX: isize = 744;
const PT_UY: isize = 1116;
const PT_LEN: isize = 1488;
const PT_KIND: isize = 1860;
const PT_BASE: isize = 2048;
const PT_COUNT: isize = 2052;
const PT_PAGE: isize = 2056;
const PT_DIRTY: isize = 2060;

fn at(base: isize, i: i32, size: isize) -> isize {
    base + (isize::try_from(i).expect("index") - 1) * size
}

/// The store's open pages and its written records.
#[derive(Clone)]
pub(crate) struct Store {
    /// Open shape page.
    pub(crate) shapes: Block,
    /// Open point page.
    pub(crate) points: Block,
    /// File units of the shape and point records.
    pub(crate) units: [i32; 2],
    /// Written records by file unit and record number.
    pub(crate) records: HashMap<(i32, i32), Vec<u8>>,
    /// The last point added and its kind.
    pub(crate) last: (f32, f32, i32),
}

/// Running totals of the part being loaded.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct PartSums {
    /// Length of the part's non-nesting geometry (labels and markings).
    pub(crate) extra_len: f32,
    /// Count of non-nesting items.
    pub(crate) extra_count: i16,
    /// Net area of the stored contours.
    pub(crate) area: f32,
    /// Total contour length.
    pub(crate) perim: f32,
    /// Area-weighted centroid.
    pub(crate) cx: f32,
    pub(crate) cy: f32,
}

/// Settings of [`Geo::add_shapes`] besides the store.
pub(crate) struct AddCtx<'a> {
    pub(crate) k: Consts,
    pub(crate) ang: Angles,
    pub(crate) step: Step,
    /// Boxes of the orientation steps (four values per step).
    pub(crate) step_boxes: &'a mut [f32],
    pub(crate) steps: i32,
    pub(crate) boxes: bool,
    pub(crate) fan: Fan<'a>,
    /// Line counts of text items, cumulative by item.
    pub(crate) text_lines: &'a Block,
    /// Whether small holes are dropped, and the area below which a hole counts as small.
    pub(crate) drop_small: bool,
    pub(crate) small_area: f32,
}

/// Byte offset of the cumulative text line count `r` (zero-based).
const TEXT_LINES: isize = 540_000;

/// Whether a segment code marks auxiliary geometry that is never stored.
fn is_extra(code: i32) -> bool {
    (code & !4) == 2 || code == 0xfb
}

impl Store {
    fn write(&mut self, unit: i32, rec: i32, page: &Block) {
        self.records
            .insert((unit, rec), page.raw()[..RECORD_LEN].to_vec());
    }

    fn sh_count(&self) -> i32 {
        self.shapes.i(SH_COUNT)
    }

    fn pt_count(&self) -> i32 {
        self.points.i(PT_COUNT)
    }

    /// Brings the page bookkeeping to the current counts; returns the open slots.
    fn sync(&mut self) -> (i32, i32) {
        let n = self.sh_count();
        let mut sh_slot = SHAPES_PER_PAGE;
        if n % SHAPES_PER_PAGE != 0 {
            sh_slot = n % SHAPES_PER_PAGE;
        }
        let page = (n - 1) / SHAPES_PER_PAGE + self.shapes.i(SH_BASE);
        if self.shapes.i(SH_PAGE) != page && 0 < n {
            if 0 < self.shapes.i(SH_DIRTY) {
                let rec = self.shapes.i(SH_PAGE);
                let pg = self.shapes.clone();
                self.write(self.units[0], rec, &pg);
            }
            self.shapes.set_i(SH_PAGE, page);
        }
        let m = self.pt_count();
        let mut pt_slot = m % POINTS_PER_PAGE;
        if pt_slot == 0 {
            pt_slot = POINTS_PER_PAGE;
        }
        let page = (m - 1) / POINTS_PER_PAGE + self.points.i(PT_BASE);
        if self.points.i(PT_PAGE) != page && 0 < m {
            if 0 < self.points.i(PT_DIRTY) {
                let rec = self.points.i(PT_PAGE);
                let pg = self.points.clone();
                self.write(self.units[1], rec, &pg);
            }
            self.points.set_i(PT_PAGE, page);
        }
        (sh_slot, pt_slot)
    }

    /// Appends a point; `first` marks the first point of a shape, which has no incoming
    /// direction.
    fn add_point(
        &mut self,
        k: &Consts,
        x: f32,
        y: f32,
        kind: i32,
        slot: &mut i32,
        first: &mut bool,
    ) {
        if !*first {
            let (lx, ly, li) = self.last;
            let mut turn = -li;
            if li.wrapping_abs() != 1 {
                turn = kind;
                if kind.wrapping_abs() != 1 {
                    turn = 0;
                }
            }
            let (ux, uy, len) = unit_dir(k, lx, ly, x, y, turn);
            self.points.set_f(at(PT_UX, *slot, 4), ux);
            self.points.set_f(at(PT_UY, *slot, 4), uy);
            self.points.set_f(at(PT_LEN, *slot, 4), len);
        }
        self.points.set_i(PT_COUNT, self.pt_count() + 1);
        if *slot < POINTS_PER_PAGE {
            *slot += 1;
        } else {
            *slot = 1;
            if 0 < self.points.i(PT_DIRTY) {
                let rec = self.points.i(PT_PAGE);
                let pg = self.points.clone();
                self.write(self.units[1], rec, &pg);
            }
            self.points.set_i(PT_PAGE, self.points.i(PT_PAGE) + 1);
        }
        self.points.set_i(PT_DIRTY, 1);
        self.points.set_f(at(PT_X, *slot, 4), x);
        self.points.set_f(at(PT_Y, *slot, 4), y);
        self.points.set_h(at(PT_KIND, *slot, 2), kind as i16);
        self.last = (x, y, kind);
        *first = false;
    }

    /// The outline mark of shape slot `l`: points added since the shape's first point.
    fn mark(&self, l: i32) -> i16 {
        let first = self.shapes.h(at(SH_FIRST, l, 4));
        (self.pt_count() as i16).wrapping_add(1).wrapping_sub(first)
    }
}

impl Geo {
    /// Adds the loaded part's shapes to the store and totals them into `sums`. `first_shape`
    /// is set while no shape of the part has been stored yet.
    pub(crate) fn add_shapes(
        &self,
        st: &mut Store,
        cx: &mut AddCtx<'_>,
        sums: &mut PartSums,
        first_shape: &mut bool,
    ) {
        let k = cx.k;
        *sums = PartSums::default();
        let (mut sh_slot, mut pt_slot) = st.sync();
        let n = self.n_shapes();
        let fan_pt = |cx: &mut AddCtx<'_>, x: f32, y: f32| {
            if cx.boxes {
                step_point(x, y, cx.step_boxes, cx.steps, cx.step);
                cx.fan.expand([x, x], [y, y], 0.0, 0.0, 0, cx.ang);
            }
        };
        for j in 1..=n {
            let mut first = true;
            let s0 = i32::from(self.hb(0, j));
            let last = i32::from(self.hb(0, j + 1)) - 1;
            let cf = i32::from(self.code(s0));
            let cl = i32::from(self.code(last));
            if is_extra(cf) && is_extra(cl) {
                continue;
            }
            if self.kind(s0) == KIND_MARK {
                sums.extra_len += self.perim(j);
                let r = isize::from(self.sref(s0));
                let lines = cx
                    .text_lines
                    .h(TEXT_LINES + r * 2)
                    .wrapping_sub(cx.text_lines.h(TEXT_LINES - 2 + r * 2));
                sums.extra_count = lines.wrapping_add(sums.extra_count);
                continue;
            }
            if self.kind(s0) == KIND_LINE
                && last <= s0
                && near(self.px(2 * s0 - 1), self.px(2 * s0), k.tol)
                && near(self.py(2 * s0 - 1), self.py(2 * s0), k.tol)
            {
                sums.extra_count = sums.extra_count.wrapping_add(1);
                continue;
            }
            if is_label(cf) || is_label(cl) {
                sums.extra_len += self.perim(j) * 3.0;
                sums.extra_count = sums.extra_count.wrapping_add(24);
                continue;
            }
            if !(is_nesting(cf) || is_contour(cf) || is_nesting(cl) || is_contour(cl)) {
                if cf == 5 || cl == 5 {
                    if self.area(n).abs() <= self.area(j).abs() {
                        sums.extra_len += self.perim(j);
                    } else {
                        sums.area += self.area(j);
                        sums.perim += self.perim(j);
                    }
                } else {
                    sums.extra_len += self.perim(j);
                }
                sums.extra_count = sums.extra_count.wrapping_add(1);
                continue;
            }
            let a = self.area(j);
            let keep = !cx.drop_small
                || k.tol <= a
                || (cx.small_area <= a.abs() && k.tol <= cx.small_area);
            if !keep {
                sums.extra_count = sums.extra_count.wrapping_add(1);
                sums.area += a;
                sums.perim += self.perim(j);
                continue;
            }
            let prev = sums.area;
            let mx = prev * sums.cx + a * self.cx(j);
            sums.cx = mx;
            let my = a * self.cy(j) + prev * sums.cy;
            sums.cy = my;
            let tot = prev + a;
            sums.area = tot;
            sums.perim += self.perim(j);
            if 0.0001 < tot.abs() {
                sums.cx = mx / tot;
                sums.cy = my / tot;
            }
            st.shapes.set_i(SH_COUNT, st.sh_count() + 1);
            if sh_slot < SHAPES_PER_PAGE {
                sh_slot += 1;
            } else {
                if 0 < st.shapes.i(SH_DIRTY) {
                    let rec = st.shapes.i(SH_PAGE);
                    let pg = st.shapes.clone();
                    st.write(st.units[0], rec, &pg);
                }
                st.shapes.set_i(SH_PAGE, st.shapes.i(SH_PAGE) + 1);
                st.shapes.set_i(SH_FIRST, st.pt_count() + 1);
                sh_slot = 1;
            }
            st.shapes.set_i(SH_DIRTY, 1);
            let l = sh_slot;
            st.shapes.set_f(at(SH_AREA, l, 4), a);
            st.shapes.set_f(at(SH_PERIM, l, 4), self.perim(j));
            st.shapes
                .set_h(at(SH_MARK1, l, 2), self.hb(1, j).wrapping_sub(s0 as i16));
            st.shapes
                .set_h(at(SH_MARK2, l, 2), self.hb(2, j).wrapping_sub(s0 as i16));
            st.shapes.set_f(at(SH_CX, l, 4), self.cx(j));
            st.shapes.set_f(at(SH_CY, l, 4), self.cy(j));
            if *first_shape {
                if cx.boxes {
                    let (x, y) = (self.px(2 * last), self.py(2 * last));
                    step_init(x, y, cx.step_boxes, cx.steps, cx.step);
                    cx.fan.init(x, y, cx.ang.pi);
                }
                *first_shape = false;
            }
            let m1 = i32::from(self.hb(1, j));
            let m2 = i32::from(self.hb(2, j));
            for t in s0..=last {
                if m1 == t {
                    let v = st.mark(l);
                    st.shapes.set_h(at(SH_MARK1, l, 2), v);
                }
                if m2 == t {
                    let v = st.mark(l);
                    st.shapes.set_h(at(SH_MARK2, l, 2), v);
                }
                let kind = i32::from(self.kind(t));
                let (x0, y0) = (self.px(2 * t - 1), self.py(2 * t - 1));
                st.add_point(&k, x0, y0, 0, &mut pt_slot, &mut first);
                fan_pt(cx, x0, y0);
                let r = i32::from(self.sref(t));
                match kind.wrapping_abs() {
                    1 => {
                        let (ax, ay) = (self.acx(r), self.acy(r));
                        st.add_point(&k, ax, ay, kind, &mut pt_slot, &mut first);
                        if cx.boxes {
                            let xs = [x0, self.px(2 * t)];
                            let ys = [y0, self.py(2 * t)];
                            step_arc(
                                xs,
                                ys,
                                ax,
                                ay,
                                kind,
                                cx.step_boxes,
                                cx.steps,
                                cx.step,
                                cx.ang,
                            );
                            cx.fan.expand(xs, ys, ax, ay, kind, cx.ang);
                        }
                    }
                    5 => {
                        let mut sx = x0;
                        let mut sy = y0;
                        let hi = i32::from(self.sp_start(r + 1));
                        let mut i = i32::from(self.sp_start(r));
                        while i < hi {
                            let ck = i32::from(self.cp_kind(i));
                            let (px, py) = (self.cp_x(i), self.cp_y(i));
                            if ck.wrapping_abs() == 1 {
                                st.add_point(&k, px, py, ck, &mut pt_slot, &mut first);
                                if cx.boxes {
                                    let (nx, ny) = if hi - 1 == i {
                                        (self.px(2 * t), self.py(2 * t))
                                    } else {
                                        (self.cp_x(i + 1), self.cp_y(i + 1))
                                    };
                                    step_arc(
                                        [sx, nx],
                                        [sy, ny],
                                        px,
                                        py,
                                        ck,
                                        cx.step_boxes,
                                        cx.steps,
                                        cx.step,
                                        cx.ang,
                                    );
                                    cx.fan.expand([sx, nx], [sy, ny], px, py, ck, cx.ang);
                                }
                            } else {
                                st.add_point(&k, px, py, 0, &mut pt_slot, &mut first);
                                if cx.boxes {
                                    sx = px;
                                    sy = py;
                                    fan_pt(cx, sx, sy);
                                }
                            }
                            i += 1;
                        }
                    }
                    _ => {}
                }
            }
            if last < m1 {
                let v = st.mark(l);
                st.shapes.set_h(at(SH_MARK1, l, 2), v);
            }
            if last < m2 {
                let v = st.mark(l);
                st.shapes.set_h(at(SH_MARK2, l, 2), v);
            }
            let (ex, ey) = (self.px(2 * last), self.py(2 * last));
            st.add_point(&k, ex, ey, 0, &mut pt_slot, &mut first);
            fan_pt(cx, ex, ey);
            st.shapes.set_i(at(SH_FIRST, l + 1, 4), st.pt_count() + 1);
        }
    }
}
