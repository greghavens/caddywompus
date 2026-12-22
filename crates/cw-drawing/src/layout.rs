//! Layout of automatically generated sheets (drawing spec §6).
//!
//! * Projections: the candidate projected views of a base view are placed two view widths
//!   (heights) away on each side, the back view four widths to the right as a projection of
//!   the right-hand view; each candidate is kept inside the printable area. Pairs of views
//!   that repeat each other are then thinned out (see [`view_difference`]).
//! * Free space: the area inside the sheet border, less the title block and the tables.
//! * Nesting: every view of the sheet moves as one group, each view padded by one drawing text
//!   height around its curves and annotations, to the nest target of the preferences, or to
//!   the first corner where every padded view lies in free space.
//! * Automatic scale: the views step along the sheet's standard scale list to the largest
//!   scale at which they still fit; when they do not fit at all, the fit option decides.

use cw_math::{Point2, Vector2};

use crate::drawing::{Drawing, SheetId, ViewId};
use crate::enums::{ViewOrientationTypes, ViewTypes};
use crate::error::DrawingResult;
use crate::preferences::{
    IsometricCornerTypes, KEEP_BOTTOM, KEEP_LEFT, KEEP_RIGHT, KEEP_TOP, NestTargetTypes,
    ViewFitTypes,
};
use crate::view::View;

/// Cells along the longer side of the largest view compared by repeat detection; every view
/// of the step is rasterised with the same square cell.
pub const REPEAT_CELLS: f64 = 512.0;

/// Two grids are tested for containment only when their widths, and their heights, differ by
/// at most this many cells.
pub const CONTAINMENT_SIZE_SLACK: usize = 5;

/// A pair whose smaller one-sided difference is below this share (in percent of the pair's
/// occupied cells) repeats itself.
pub const REPEAT_THRESHOLD_PERCENT: f64 = 40.0;

/// The printable area (paper mm) used when the paper size is not valid.
pub const FALLBACK_PRINTABLE_MM: (f64, f64) = (420.0, 297.0);

/// A paper rectangle: lower-left and upper-right corners.
pub type Rect = (Point2, Point2);

const EPS: f64 = 1e-9;

fn overlaps(a: &Rect, b: &Rect) -> bool {
    a.0.x < b.1.x - EPS && b.0.x < a.1.x - EPS && a.0.y < b.1.y - EPS && b.0.y < a.1.y - EPS
}

fn inside(a: &Rect, outer: &Rect) -> bool {
    a.0.x >= outer.0.x - EPS
        && a.0.y >= outer.0.y - EPS
        && a.1.x <= outer.1.x + EPS
        && a.1.y <= outer.1.y + EPS
}

/// The maximal rectangles of an area that no occupied rectangle overlaps, largest first.
#[must_use]
pub fn free_rectangles(area: &Rect, occupied: &[Rect]) -> Vec<Rect> {
    let clip = |v: f64, lo: f64, hi: f64| v.clamp(lo, hi);
    let mut xs = vec![area.0.x, area.1.x];
    let mut ys = vec![area.0.y, area.1.y];
    for (lo, hi) in occupied {
        xs.extend([
            clip(lo.x, area.0.x, area.1.x),
            clip(hi.x, area.0.x, area.1.x),
        ]);
        ys.extend([
            clip(lo.y, area.0.y, area.1.y),
            clip(hi.y, area.0.y, area.1.y),
        ]);
    }
    xs.sort_by(f64::total_cmp);
    xs.dedup_by(|a, b| (*a - *b).abs() <= EPS);
    ys.sort_by(f64::total_cmp);
    ys.dedup_by(|a, b| (*a - *b).abs() <= EPS);
    let mut free: Vec<Rect> = Vec::new();
    for (i, x0) in xs.iter().enumerate() {
        for x1 in &xs[i + 1..] {
            for (j, y0) in ys.iter().enumerate() {
                for y1 in &ys[j + 1..] {
                    let r = (Point2::new(*x0, *y0), Point2::new(*x1, *y1));
                    if !occupied.iter().any(|o| overlaps(&r, o)) {
                        free.push(r);
                    }
                }
            }
        }
    }
    let area_of = |r: &Rect| (r.1.x - r.0.x) * (r.1.y - r.0.y);
    let maximal: Vec<Rect> = free
        .iter()
        .filter(|r| {
            !free
                .iter()
                .any(|o| o != *r && inside(r, o) && area_of(o) > area_of(r) + EPS)
        })
        .copied()
        .collect();
    let mut out = maximal;
    out.sort_by(|a, b| area_of(b).total_cmp(&area_of(a)));
    out
}

fn union(rects: &[Rect]) -> Option<Rect> {
    let mut it = rects.iter();
    let first = *it.next()?;
    Some(it.fold(first, |(lo, hi), (a, b)| {
        (
            Point2::new(lo.x.min(a.x), lo.y.min(a.y)),
            Point2::new(hi.x.max(b.x), hi.y.max(b.y)),
        )
    }))
}

/// The extent of a view's visible curves.
fn visible_extent(view: &View) -> Option<Rect> {
    let pts: Vec<Point2> = view
        .curves()
        .iter()
        .filter(|c| c.is_visible())
        .filter_map(|c| c.geometry().extent())
        .flat_map(|(a, b)| [a, b])
        .collect();
    crate::geometry2d::extent_of(&pts)
}

/// The occupancy cells of a view's visible curves, on square cells from the lower-left corner
/// of the curves' extent (the band between the curves and the view border is left out).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EdgeGrid {
    nx: usize,
    ny: usize,
    cells: Vec<bool>,
}

impl EdgeGrid {
    /// The grid of a view's visible curves with square cells of side `cell` (paper mm): the
    /// extent's width and height in whole cells (at least one). `None` when the view draws
    /// nothing.
    #[must_use]
    pub fn of(view: &View, cell: f64) -> Option<Self> {
        let (lo, hi) = visible_extent(view)?;
        if cell <= 0.0 {
            return None;
        }
        let nx = (((hi.x - lo.x) / cell) as usize).max(1);
        let ny = (((hi.y - lo.y) / cell) as usize).max(1);
        let mut cells = vec![false; nx * ny];
        for c in view.curves().iter().filter(|c| c.is_visible()) {
            let g = c.geometry();
            let n = ((g.length() / cell) * 2.0).ceil().max(2.0) as usize;
            for i in 0..=n {
                let Some(p) = g.point_at(i as f64 / n as f64) else {
                    continue;
                };
                let ix = (((p.x - lo.x) / cell).floor().max(0.0) as usize).min(nx - 1);
                let iy = (((p.y - lo.y) / cell).floor().max(0.0) as usize).min(ny - 1);
                cells[iy * nx + ix] = true;
            }
        }
        Some(Self { nx, ny, cells })
    }

    /// Width and height in cells.
    #[must_use]
    pub fn size(&self) -> (usize, usize) {
        (self.nx, self.ny)
    }

    /// The number of occupied cells.
    #[must_use]
    pub fn occupied(&self) -> usize {
        self.cells.iter().filter(|c| **c).count()
    }

    /// The cell at `(i, j)`; empty outside the grid.
    fn get(&self, i: isize, j: isize) -> bool {
        i >= 0
            && j >= 0
            && (i as usize) < self.nx
            && (j as usize) < self.ny
            && self.cells[j as usize * self.nx + i as usize]
    }

    /// An occupied cell at `(i, j)` or among its eight neighbours.
    fn near(&self, i: isize, j: isize) -> bool {
        (-1..=1).any(|a| (-1..=1).any(|b| self.get(i + a, j + b)))
    }

    fn remap(&self, nx: usize, ny: usize, from: impl Fn(usize, usize) -> (usize, usize)) -> Self {
        let mut cells = vec![false; nx * ny];
        for j in 0..ny {
            for i in 0..nx {
                let (a, b) = from(i, j);
                cells[j * nx + i] = self.cells[b * self.nx + a];
            }
        }
        Self { nx, ny, cells }
    }

    /// The grid as is, mirrored left-right, mirrored top-bottom, and turned half a turn.
    #[must_use]
    pub fn orientations(&self) -> [Self; 4] {
        let (nx, ny) = (self.nx, self.ny);
        [
            self.clone(),
            self.remap(nx, ny, |i, j| (nx - 1 - i, j)),
            self.remap(nx, ny, |i, j| (i, ny - 1 - j)),
            self.remap(nx, ny, |i, j| (nx - 1 - i, ny - 1 - j)),
        ]
    }

    /// The grid turned a quarter turn (width and height swap).
    #[must_use]
    pub fn turned(&self) -> Self {
        let ny = self.ny;
        self.remap(self.ny, self.nx, |i, j| (j, ny - 1 - i))
    }

    /// Where `other`'s cell `(0, 0)` lies on this grid when the two grids' centres coincide.
    fn centred_offset(&self, other: &Self) -> (isize, isize) {
        (
            (self.nx as isize - other.nx as isize) / 2,
            (self.ny as isize - other.ny as isize) / 2,
        )
    }

    /// Whether the two grids are close enough in size to be tested for containment.
    fn comparable(&self, other: &Self) -> bool {
        self.nx.abs_diff(other.nx) <= CONTAINMENT_SIZE_SLACK
            && self.ny.abs_diff(other.ny) <= CONTAINMENT_SIZE_SLACK
    }

    /// Whether `inner` lies inside this grid (their union is this grid), centres aligned, in
    /// one of `inner`'s [`orientations`](Self::orientations). An occupied cell of `inner`
    /// still matches when a neighbour of its place here is occupied. False when the sizes
    /// are not [comparable](Self::comparable).
    #[must_use]
    pub fn contains(&self, inner: &Self) -> bool {
        if !self.comparable(inner) {
            return false;
        }
        inner.orientations().iter().any(|o| {
            let (ox, oy) = self.centred_offset(o);
            (0..o.ny).all(|j| {
                (0..o.nx).all(|i| {
                    !o.cells[j * o.nx + i] || self.near(i as isize + ox, j as isize + oy)
                })
            })
        })
    }

    /// The percentage test of two grids, centres aligned, over `b`'s four orientations: the
    /// occupied cells only in `a` and only in `b` (a cell matches when a neighbour of its
    /// place in the other grid is occupied), and the smaller of the two as a share (percent)
    /// of the union's occupied cells. The orientation with the lowest share is returned as
    /// `(share, only_a, only_b)`.
    #[must_use]
    pub fn difference(a: &Self, b: &Self) -> (f64, usize, usize) {
        let mut best: Option<(f64, usize, usize)> = None;
        for o in b.orientations() {
            let (ox, oy) = a.centred_offset(&o);
            let (x0, y0) = (ox.min(0), oy.min(0));
            let x1 = (a.nx as isize).max(ox + o.nx as isize);
            let y1 = (a.ny as isize).max(oy + o.ny as isize);
            let (mut only_a, mut only_b, mut all) = (0usize, 0usize, 0usize);
            for j in y0..y1 {
                for i in x0..x1 {
                    let (x, y) = (a.get(i, j), o.get(i - ox, j - oy));
                    if x || y {
                        all += 1;
                    }
                    if x && !o.near(i - ox, j - oy) {
                        only_a += 1;
                    }
                    if y && !a.near(i, j) {
                        only_b += 1;
                    }
                }
            }
            let share = if all == 0 {
                0.0
            } else {
                100.0 * only_a.min(only_b) as f64 / all as f64
            };
            if best.is_none_or(|b| share < b.0) {
                best = Some((share, only_a, only_b));
            }
        }
        best.unwrap_or((0.0, 0, 0))
    }
}

/// A member of a compared pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PairMember {
    /// The first view of the pair.
    First,
    /// The second view of the pair.
    Second,
}

/// The containment test of a pair: the second view goes when it lies inside the first, the
/// first when it lies inside the second (identical grids lose the second).
#[must_use]
pub fn contained_member(first: &EdgeGrid, second: &EdgeGrid) -> Option<PairMember> {
    if first.contains(second) {
        Some(PairMember::Second)
    } else if second.contains(first) {
        Some(PairMember::First)
    } else {
        None
    }
}

/// The percentage test of a pair: when the smaller one-sided difference is below
/// [`REPEAT_THRESHOLD_PERCENT`], the view with fewer cells of its own goes (the second on a
/// tie).
#[must_use]
pub fn repeated_member(first: &EdgeGrid, second: &EdgeGrid) -> Option<PairMember> {
    let (share, only_first, only_second) = EdgeGrid::difference(first, second);
    if share >= REPEAT_THRESHOLD_PERCENT {
        return None;
    }
    Some(if only_first < only_second {
        PairMember::First
    } else {
        PairMember::Second
    })
}

/// The candidate projections of a base view, by sheet zone.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Projections {
    /// Right of the base view.
    pub right: Option<ViewId>,
    /// Four widths right of the base view (or four widths left when the right-hand view was
    /// dropped): the view from behind.
    pub back: Option<ViewId>,
    /// Left of the base view.
    pub left: Option<ViewId>,
    /// Above the base view.
    pub top: Option<ViewId>,
    /// Below the base view.
    pub bottom: Option<ViewId>,
}

impl Projections {
    /// The views kept, in creation order.
    #[must_use]
    pub fn kept(&self) -> Vec<ViewId> {
        [self.right, self.back, self.left, self.top, self.bottom]
            .into_iter()
            .flatten()
            .collect()
    }
}

impl Drawing {
    /// The printable area of a sheet: the paper less the plot-device margins (none locally);
    /// [`FALLBACK_PRINTABLE_MM`] when the paper size is not valid.
    pub fn printable_area(&self, sheet: SheetId) -> DrawingResult<Rect> {
        let (w, h) = self.sheet(sheet)?.paper_mm;
        let (w, h) = if w > 0.0 && h > 0.0 && w.is_finite() && h.is_finite() {
            (w, h)
        } else {
            FALLBACK_PRINTABLE_MM
        };
        Ok((Point2::ORIGIN, Point2::new(w, h)))
    }

    /// Which view of a pair repeats the other and goes: `None` when the smaller one-sided
    /// difference is at least [`DEDUP_THRESHOLD_PERCENT`]. Otherwise the view that adds the
    /// least to the other goes; the preferred view is tested first and stays on a tie.
    pub fn repeated_view(&self, preferred: ViewId, other: ViewId) -> DrawingResult<Option<ViewId>> {
        let Some((p, o)) = view_difference(self.view(preferred)?, self.view(other)?) else {
            return Ok(None);
        };
        if p.min(o) >= DEDUP_THRESHOLD_PERCENT {
            return Ok(None);
        }
        Ok(Some(if p < o { preferred } else { other }))
    }

    /// Adds the candidate projections of a base view (§6 automatic layout) and removes those
    /// that repeat another view. With the base view's centre `(x, y)` and its on-sheet size
    /// `w x h`, the right view goes to `x + 2w`, the back view to `x + 4w` (a projection of the
    /// right view toward the right, which looks from behind), the left view to `x - 2w`, the
    /// top view to `y + 2h` and the bottom view to `y - 2h`; a candidate that would cross the
    /// printable area is moved in until its extent (taken as the base view's half size) touches
    /// the edge. The projection angle only decides what each zone shows.
    ///
    /// Pairs are then compared with [`repeated_view`](Self::repeated_view): base and back
    /// (the back view goes when it repeats the front), left and right, top and bottom.
    /// `kept` (bits [`KEEP_TOP`], [`KEEP_LEFT`], [`KEEP_BOTTOM`], [`KEEP_RIGHT`]) names the
    /// preferred member of each pair; with both or neither bit set the right and top views
    /// are preferred. A back view whose right-hand parent goes is made again as a projection
    /// of the left view, four widths to the left.
    pub fn add_projections(
        &mut self,
        sheet: SheetId,
        base: ViewId,
        kept: u8,
    ) -> DrawingResult<Projections> {
        let b = self.view(base)?;
        let Some((lo, hi)) = b.extent_mm() else {
            return Ok(Projections::default());
        };
        let c = b.center_mm();
        let (w, h) = (hi.x - lo.x, hi.y - lo.y);
        let (plo, phi) = self.printable_area(sheet)?;
        let right_x = (c.x + 2.0 * w).min(phi.x - w / 2.0);
        let back_x = (c.x + 4.0 * w).min(phi.x - w / 2.0);
        let left_x = (c.x - 2.0 * w).max(plo.x + w / 2.0);
        let top_y = (c.y + 2.0 * h).min(phi.y - h / 2.0);
        let bottom_y = (c.y - 2.0 * h).max(plo.y + h / 2.0);
        let right =
            self.add_projected_view_toward(sheet, base, (1, 0), Point2::new(right_x, c.y))?;
        let back =
            self.add_projected_view_toward(sheet, right, (1, 0), Point2::new(back_x, c.y))?;
        let left =
            self.add_projected_view_toward(sheet, base, (-1, 0), Point2::new(left_x, c.y))?;
        let top = self.add_projected_view_toward(sheet, base, (0, 1), Point2::new(c.x, top_y))?;
        let bottom =
            self.add_projected_view_toward(sheet, base, (0, -1), Point2::new(c.x, bottom_y))?;
        let mut out = Projections {
            right: Some(right),
            back: Some(back),
            left: Some(left),
            top: Some(top),
            bottom: Some(bottom),
        };
        let prefer = |first: u8, second: u8| -> bool {
            // True when the first member of the pair is preferred.
            !(kept & second != 0 && kept & first == 0)
        };
        // The back view goes when it repeats the front.
        if self.repeated_view(base, back)?.is_some() {
            self.remove_view_chain(back)?;
            out.back = None;
        }
        let (pref, other) = if prefer(KEEP_RIGHT, KEEP_LEFT) {
            (right, left)
        } else {
            (left, right)
        };
        if let Some(gone) = self.repeated_view(pref, other)? {
            if gone == right && out.back.is_some() {
                // The back view depends on the right view: it is made again from the left
                // view, whose own left-hand projection also looks from behind.
                self.remove_view_chain(right)?;
                let x = (c.x - 4.0 * w).max(plo.x + w / 2.0);
                out.back = Some(self.add_projected_view_toward(
                    sheet,
                    left,
                    (-1, 0),
                    Point2::new(x, c.y),
                )?);
            } else {
                self.remove_view_chain(gone)?;
            }
            if gone == right {
                out.right = None;
            } else {
                out.left = None;
            }
        }
        let (pref, other) = if prefer(KEEP_TOP, KEEP_BOTTOM) {
            (top, bottom)
        } else {
            (bottom, top)
        };
        if let Some(gone) = self.repeated_view(pref, other)? {
            self.remove_view_chain(gone)?;
            if gone == top {
                out.top = None;
            } else {
                out.bottom = None;
            }
        }
        Ok(out)
    }

    /// Adds the isometric view of a component sheet: a projection of the base view toward a
    /// diagonal zone. For the top-right corner its centre goes to `(x + 2w, y + 2h)` (the base
    /// view's centre and on-sheet size), the other corners mirror the signs; it is then moved
    /// in until its own extent lies in the printable area.
    pub fn add_corner_isometric(
        &mut self,
        sheet: SheetId,
        base: ViewId,
        corner: IsometricCornerTypes,
    ) -> DrawingResult<Option<ViewId>> {
        let b = self.view(base)?;
        let Some((lo, hi)) = b.extent_mm() else {
            return Ok(None);
        };
        let c = b.center_mm();
        let (w, h) = (hi.x - lo.x, hi.y - lo.y);
        let (sx, sy) = corner.signs();
        let at = Point2::new(c.x + f64::from(sx) * 2.0 * w, c.y + f64::from(sy) * 2.0 * h);
        let iso = self.add_projected_view_toward(sheet, base, (sx, sy), at)?;
        self.keep_in_printable(sheet, iso)?;
        Ok(Some(iso))
    }

    /// Moves a view (with its dependants) in until its extent lies in the printable area.
    pub fn keep_in_printable(&mut self, sheet: SheetId, view: ViewId) -> DrawingResult<()> {
        let Some((ilo, ihi)) = self.view(view)?.extent_mm() else {
            return Ok(());
        };
        let (plo, phi) = self.printable_area(sheet)?;
        let shift = |lo: f64, hi: f64, min: f64, max: f64| {
            if lo < min {
                min - lo
            } else if hi > max {
                max - hi
            } else {
                0.0
            }
        };
        let d = Vector2::new(
            shift(ilo.x, ihi.x, plo.x, phi.x),
            shift(ilo.y, ihi.y, plo.y, phi.y),
        );
        if d.x != 0.0 || d.y != 0.0 {
            self.move_view_by(view, d)?;
        }
        Ok(())
    }

    /// The free space of a sheet: the area inside its border (the paper on a sheet without
    /// one) and the occupied rectangles in it (the title block and the tables).
    pub fn sheet_free_space(&self, sheet: SheetId) -> DrawingResult<(Rect, Vec<Rect>)> {
        let s = self.sheet(sheet)?;
        let area = if s.bordered {
            let f = self.sheet_frame(sheet)?;
            (f.frame_lo, f.frame_hi)
        } else {
            (Point2::ORIGIN, Point2::new(s.paper_mm.0, s.paper_mm.1))
        };
        let mut occupied = Vec::new();
        if let Some(def) = self.sheet_title_block(sheet)? {
            let o = self.title_block_origin(sheet, def)?;
            let (tw, th) = def.size_mm();
            occupied.push((o, Point2::new(o.x + tw, o.y + th)));
        }
        for t in &s.content.tables {
            if let Some(b) = self.table_box_mm(t.id())? {
                occupied.push(b);
            }
        }
        Ok((area, occupied))
    }

    /// The padded box of every view of a sheet once the views' scale is multiplied by `k`
    /// about the first root view's centre: the view's curves (scaled), its dimensions (kept
    /// at their distance outside the curves) and one drawing text height all round.
    fn padded_boxes(&self, sheet: SheetId, k: f64) -> DrawingResult<Vec<Rect>> {
        let s = self.sheet(sheet)?;
        let pad = crate::render::Painter::new(self).text_height();
        let anchor = s
            .content
            .views
            .iter()
            .find(|v| v.parent().is_none())
            .map_or(Point2::ORIGIN, View::center_mm);
        let mut out = Vec::new();
        for v in &s.content.views {
            let Some((lo, hi)) = v.extent_mm() else {
                continue;
            };
            let mut pts = vec![lo, hi];
            pts.extend(
                s.content
                    .dimensions
                    .iter()
                    .filter(|d| d.view == v.id())
                    .map(|d| d.placement),
            );
            let Some((alo, ahi)) = crate::geometry2d::extent_of(&pts) else {
                continue;
            };
            let c = v.center_mm();
            let c2 = anchor + (c - anchor) * k;
            let lo2 = c2 + (lo - c) * k - (lo - alo) - Vector2::new(pad, pad);
            let hi2 = c2 + (hi - c) * k + (ahi - hi) + Vector2::new(pad, pad);
            out.push((lo2, hi2));
        }
        Ok(out)
    }

    /// Where the views of a sheet go when nested with their scale multiplied by `k`: the
    /// offset that puts the group of padded views at the target (taken in the whole free
    /// area, then in each of its [`free_rectangles`], largest first), or else at the first of
    /// the corners (upper-left, upper-right, lower-left, lower-right, taken the same way)
    /// where every padded view lies inside the free area and clear of the occupied
    /// rectangles; the target's offset in the whole area when no position fits. The flag
    /// tells whether the views fit.
    fn nest_offset(
        &self,
        sheet: SheetId,
        k: f64,
        target: NestTargetTypes,
    ) -> DrawingResult<Option<(Vector2, bool)>> {
        let boxes = self.padded_boxes(sheet, k)?;
        let Some((glo, ghi)) = union(&boxes) else {
            return Ok(None);
        };
        let (area, occupied) = self.sheet_free_space(sheet)?;
        // The target is taken in the whole area first, then in each free rectangle, largest
        // first; then the corners the same way.
        let mut frames = vec![area];
        frames.extend(free_rectangles(&area, &occupied));
        let offset = |t: NestTargetTypes, area: &Rect| {
            use NestTargetTypes as T;
            let dx = match t {
                T::UpperLeft | T::LowerLeft => area.0.x - glo.x,
                T::UpperRight | T::LowerRight => area.1.x - ghi.x,
                _ => 0.5 * (area.0.x + area.1.x) - 0.5 * (glo.x + ghi.x),
            };
            let dy = match t {
                T::UpperLeft | T::UpperCenter | T::UpperRight => area.1.y - ghi.y,
                T::LowerLeft | T::LowerCenter | T::LowerRight => area.0.y - glo.y,
                T::MiddleCenter => 0.5 * (area.0.y + area.1.y) - 0.5 * (glo.y + ghi.y),
            };
            Vector2::new(dx, dy)
        };
        let fits = |d: Vector2| {
            boxes.iter().all(|(lo, hi)| {
                let r = (*lo + d, *hi + d);
                inside(&r, &area) && !occupied.iter().any(|o| overlaps(&r, o))
            })
        };
        let order = [
            target,
            NestTargetTypes::UpperLeft,
            NestTargetTypes::UpperRight,
            NestTargetTypes::LowerLeft,
            NestTargetTypes::LowerRight,
        ];
        for (i, t) in order.into_iter().enumerate() {
            if i > 0 && t == target {
                continue;
            }
            for f in &frames {
                let d = offset(t, f);
                if fits(d) {
                    return Ok(Some((d, true)));
                }
            }
        }
        Ok(Some((offset(target, &area), false)))
    }

    /// Whether every padded view of a sheet fits the free space at the current scale.
    pub fn sheet_views_fit(&self, sheet: SheetId, target: NestTargetTypes) -> DrawingResult<bool> {
        Ok(self
            .nest_offset(sheet, 1.0, target)?
            .is_none_or(|(_, fits)| fits))
    }

    /// Nests the views of a sheet as one group (see the module notes). Returns whether they
    /// fit.
    pub fn nest_sheet_views(
        &mut self,
        sheet: SheetId,
        target: NestTargetTypes,
    ) -> DrawingResult<bool> {
        let Some((d, fits)) = self.nest_offset(sheet, 1.0, target)? else {
            return Ok(true);
        };
        let roots: Vec<ViewId> = self
            .sheet(sheet)?
            .content
            .views
            .iter()
            .filter(|v| v.parent().is_none())
            .map(View::id)
            .collect();
        if d.x != 0.0 || d.y != 0.0 {
            for r in roots {
                self.move_view_by(r, d)?;
            }
        }
        Ok(fits)
    }

    /// The standard scales of a sheet, smallest first: [`crate::view::ISO_SCALES`], with
    /// [`crate::view::ANSI_EXTRA_SCALES`] on every size but A0..A4.
    pub fn sheet_scale_list(&self, sheet: SheetId) -> DrawingResult<Vec<f64>> {
        let size = self.sheet(sheet)?.size;
        let mut list = crate::view::ISO_SCALES.to_vec();
        if crate::view::auto_scale_uses_ansi_list(size) {
            list.extend_from_slice(&crate::view::ANSI_EXTRA_SCALES);
        }
        list.sort_by(f64::total_cmp);
        list.dedup();
        Ok(list)
    }

    /// Steps the scale of a sheet's views along [`sheet_scale_list`](Self::sheet_scale_list)
    /// (all views keep their places relative to the first root view, scaled with it). When
    /// the padded views fit the free space they step up while they still fit; otherwise the
    /// fit option decides: scale down steps down until they fit or the list ends, none
    /// leaves them, and move-to-bigger-sheet moves the sheet to the smallest bigger standard
    /// size of the drawing's standard where they fit (the largest when none does). Returns
    /// true when the views or the sheet changed.
    pub fn auto_scale_sheet_views(
        &mut self,
        sheet: SheetId,
        fit: ViewFitTypes,
        target: NestTargetTypes,
    ) -> DrawingResult<bool> {
        let Some(first) = self
            .sheet(sheet)?
            .content
            .views
            .iter()
            .find(|v| v.parent().is_none() && v.view_type() != ViewTypes::Perspective)
            .map(View::id)
        else {
            return Ok(false);
        };
        let s0 = self.view(first)?.effective_scale();
        if s0 <= 0.0 {
            return Ok(false);
        }
        let fits_at = |d: &Drawing, s: f64| -> DrawingResult<bool> {
            Ok(d.nest_offset(sheet, s / s0, target)?.is_none_or(|(_, f)| f))
        };
        let list = self.sheet_scale_list(sheet)?;
        if fits_at(self, s0)? {
            let mut best = s0;
            for s in list.iter().copied().filter(|s| *s > s0 * (1.0 + EPS)) {
                if fits_at(self, s)? {
                    best = s;
                } else {
                    break;
                }
            }
            if best == s0 {
                return Ok(false);
            }
            self.rescale_sheet_views(sheet, best / s0)?;
            return Ok(true);
        }
        match fit {
            ViewFitTypes::None => Ok(false),
            ViewFitTypes::ScaleDown => {
                let mut best = s0;
                for s in list.iter().rev().copied().filter(|s| *s < s0 * (1.0 - EPS)) {
                    best = s;
                    if fits_at(self, s)? {
                        break;
                    }
                }
                if best == s0 {
                    return Ok(false);
                }
                self.rescale_sheet_views(sheet, best / s0)?;
                Ok(true)
            }
            ViewFitTypes::MoveToBiggerSheet => {
                let current = self.sheet(sheet)?.sheet_size();
                let Some((cw, ch)) = current.dimensions_mm() else {
                    return Ok(false);
                };
                let area =
                    |s: &crate::enums::SheetSizes| s.dimensions_mm().map_or(0.0, |(w, h)| w * h);
                let mut bigger: Vec<crate::enums::SheetSizes> =
                    crate::auto_dimension::STANDARD_SIZES
                        .into_iter()
                        .filter(|s| s.valid_for_standard(self.standard()))
                        .filter(|s| area(s) > cw * ch)
                        .collect();
                bigger.sort_by(|a, b| area(a).total_cmp(&area(b)));
                let active = self.active;
                let mut changed = false;
                for size in bigger {
                    self.set_sheet_size(sheet, size)?;
                    changed = true;
                    if fits_at(self, s0)? {
                        break;
                    }
                }
                self.active = active;
                Ok(changed)
            }
        }
    }

    /// Multiplies the scale of every root view of a sheet by `k` and moves every view, its
    /// break windows and its dimensions so that their offsets from the first root view's
    /// centre scale with it.
    fn rescale_sheet_views(&mut self, sheet: SheetId, k: f64) -> DrawingResult<()> {
        let anchor = self
            .sheet(sheet)?
            .content
            .views
            .iter()
            .find(|v| v.parent().is_none())
            .map_or(Point2::ORIGIN, View::center_mm);
        let mut moved: Vec<(ViewId, Point2, Point2)> = Vec::new();
        let mut roots: Vec<(ViewId, f64)> = Vec::new();
        {
            let s = self.sheet_mut(sheet)?;
            for v in &mut s.content.views {
                let old = v.center;
                let new = anchor + (old - anchor) * k;
                let horizontal = v.breaks_horizontal();
                let (oc, nc) = if horizontal {
                    (old.x, new.x)
                } else {
                    (old.y, new.y)
                };
                for (a, b) in &mut v.breaks {
                    *a = nc + (*a - oc) * k;
                    *b = nc + (*b - oc) * k;
                }
                v.center = new;
                moved.push((v.id, old, new));
                if v.parent.is_none() && v.kind != ViewTypes::Perspective {
                    roots.push((v.id, v.effective_scale * k));
                }
            }
            for d in &mut s.content.dimensions {
                let Some((_, old, new)) = moved.iter().find(|m| m.0 == d.view) else {
                    continue;
                };
                d.placement = *new + (d.placement - *old) * k;
                if let crate::dimension::DimensionKind::JoggedRadius {
                    center_override,
                    jog,
                    ..
                } = &mut d.kind
                {
                    *center_override = *new + (*center_override - *old) * k;
                    *jog = *new + (*jog - *old) * k;
                }
            }
        }
        for (id, scale) in roots {
            self.view_mut(id)?.scale = scale;
            self.regenerate_view(id)?;
        }
        self.refresh_dimension_values();
        Ok(())
    }

    /// Whether a root view looks at the design from an isometric direction.
    #[must_use]
    pub(crate) fn is_isometric_root(view: &View) -> bool {
        matches!(
            view.orientation,
            ViewOrientationTypes::IsoTopRight
                | ViewOrientationTypes::IsoTopLeft
                | ViewOrientationTypes::IsoBottomLeft
                | ViewOrientationTypes::IsoBottomRight
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, SheetSizes};
    use crate::model::{ModelBody, StaticModel};
    use crate::test_support::block;
    use crate::view::DrawingPoint;
    use cw_brep::TemporaryBRepManager;
    use cw_math::Point3;

    fn drawing(model: StaticModel) -> (Drawing, SheetId) {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        (d, s)
    }

    fn block_drawing(l: f64, w: f64, h: f64) -> (Drawing, SheetId) {
        drawing(StaticModel::new("B").with_body(ModelBody::new("b", "B", block(l, w, h))))
    }

    fn base(
        d: &mut Drawing,
        s: SheetId,
        at: (f64, f64),
        scale: f64,
        orientation: ViewOrientationTypes,
    ) -> ViewId {
        let mut i = d.create_base_view_input();
        i.view_parameters.set_orientation(orientation).unwrap();
        i.view_parameters.set_scale_value(scale).unwrap();
        i.placement_point = Some(DrawingPoint::create(Point2::new(at.0, at.1)));
        d.add_base_view(s, &i).unwrap()
    }

    fn close(a: Point2, b: Point2) -> bool {
        (a - b).length() < 1e-6
    }

    #[test]
    fn repeating_views_are_found_on_a_common_mirrored_grid() {
        let cylinder = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(20.0, 0.0, 0.0),
                2.0,
                Point3::new(20.0, 0.0, 1.0),
                2.0,
            )
            .unwrap()
            .unwrap();
        // A plus sign of two 0.5 mm bars as wide and tall as the disc (4 cm).
        let bar = |l: f64, w: f64| {
            let b = cw_brep::OrientedBoundingBox3D::create(
                Point3::new(42.0, 2.0, 0.5),
                cw_math::Vector3::X,
                cw_math::Vector3::Y,
                l,
                w,
                1.0,
            )
            .unwrap();
            TemporaryBRepManager::get().create_box(&b).unwrap()
        };
        let (mut d, s) = drawing(
            StaticModel::new("A")
                .with_body(ModelBody::new("b", "Block", block(6.0, 4.0, 1.0)))
                .with_body(ModelBody::new("c", "Disc", cylinder))
                .with_body(ModelBody::new("h", "Bars", bar(4.0, 0.05)))
                .with_body(ModelBody::new("v", "Bars", bar(0.05, 4.0))),
        );
        let front = base(&mut d, s, (100.0, 100.0), 1.0, ViewOrientationTypes::Front);
        let back = base(&mut d, s, (300.0, 100.0), 1.0, ViewOrientationTypes::Back);
        let disc = base(&mut d, s, (300.0, 220.0), 1.0, ViewOrientationTypes::Front);
        let bars = base(&mut d, s, (100.0, 220.0), 1.0, ViewOrientationTypes::Front);
        for v in [front, back] {
            d.set_view_components(v, Some(vec!["Block".into()]))
                .unwrap();
        }
        d.set_view_components(disc, Some(vec!["Disc".into()]))
            .unwrap();
        d.set_view_components(bars, Some(vec!["Bars".into()]))
            .unwrap();
        // The back of a block is its front mirrored: nothing added either way; on the tie the
        // preferred view stays.
        let (a, b) = view_difference(d.view(front).unwrap(), d.view(back).unwrap()).unwrap();
        assert!(a < 1e-9 && b < 1e-9, "{a} {b}");
        assert_eq!(d.repeated_view(front, back).unwrap(), Some(back));
        assert_eq!(d.repeated_view(back, front).unwrap(), Some(front));
        // A 40 mm disc against the 60 x 40 rectangle: the disc adds less than the threshold,
        // so it repeats the rectangle and goes, though not preferred.
        let (a, b) = view_difference(d.view(front).unwrap(), d.view(disc).unwrap()).unwrap();
        assert!(b < DEDUP_THRESHOLD_PERCENT && b < a, "{a} {b}");
        assert_eq!(d.repeated_view(disc, front).unwrap(), Some(disc));
        // A disc and a plus sign as wide as it share only the four tips: both
        // stay.
        let (a, b) = view_difference(d.view(disc).unwrap(), d.view(bars).unwrap()).unwrap();
        assert!(
            a >= DEDUP_THRESHOLD_PERCENT && b >= DEDUP_THRESHOLD_PERCENT,
            "{a} {b}"
        );
        assert_eq!(d.repeated_view(disc, bars).unwrap(), None);
    }

    #[test]
    fn free_rectangles_split_around_the_title_block() {
        let (d, s) = block_drawing(1.0, 1.0, 1.0);
        let (area, occupied) = d.sheet_free_space(s).unwrap();
        // A3 landscape: the frame inside the border, the 180 x 47 title block in its
        // lower-right corner.
        assert!(close(area.0, Point2::new(20.0, 10.0)) && close(area.1, Point2::new(410.0, 287.0)));
        assert_eq!(occupied.len(), 1);
        assert!(close(occupied[0].0, Point2::new(230.0, 10.0)));
        assert!(close(occupied[0].1, Point2::new(410.0, 57.0)));
        let free = free_rectangles(&area, &occupied);
        assert_eq!(free.len(), 2);
        assert!(
            close(free[0].0, Point2::new(20.0, 57.0))
                && close(free[0].1, Point2::new(410.0, 287.0))
        );
        assert!(
            close(free[1].0, Point2::new(20.0, 10.0))
                && close(free[1].1, Point2::new(230.0, 287.0))
        );
    }

    #[test]
    fn nesting_centres_the_group_and_avoids_the_title_block() {
        let target = NestTargetTypes::MiddleCenter;
        // A small view over the title block moves to the middle of the sheet's frame.
        let (mut d, s) = block_drawing(2.0, 1.0, 1.0);
        let v = base(&mut d, s, (300.0, 40.0), 1.0, ViewOrientationTypes::Front);
        // Fitting means the group can be nested, wherever it is now.
        assert!(d.sheet_views_fit(s, target).unwrap());
        assert!(d.nest_sheet_views(s, target).unwrap());
        assert!(close(
            d.view(v).unwrap().center_mm(),
            Point2::new(215.0, 148.5)
        ));
        // A 300 x 200 view centred on the frame would reach into the title block: it is
        // centred in the free rectangle above it instead.
        let (mut d, s) = block_drawing(30.0, 20.0, 1.0);
        let v = base(&mut d, s, (100.0, 100.0), 1.0, ViewOrientationTypes::Front);
        assert!(d.nest_sheet_views(s, target).unwrap());
        assert!(close(
            d.view(v).unwrap().center_mm(),
            Point2::new(215.0, 172.0)
        ));
        let pad = crate::render::Painter::new(&d).text_height();
        let (_, occupied) = d.sheet_free_space(s).unwrap();
        for b in d.padded_boxes(s, 1.0).unwrap() {
            assert!(!occupied.iter().any(|o| overlaps(&b, o)));
        }
        // Another target: the upper-left corner of the frame.
        assert!(d.nest_sheet_views(s, NestTargetTypes::UpperLeft).unwrap());
        assert!(close(
            d.view(v).unwrap().center_mm(),
            Point2::new(20.0 + pad + 150.0, 287.0 - pad - 100.0)
        ));
        // A group that fits nowhere stays centred on the frame.
        let (mut d, s) = block_drawing(50.0, 40.0, 1.0);
        let v = base(&mut d, s, (100.0, 100.0), 1.0, ViewOrientationTypes::Front);
        assert!(!d.nest_sheet_views(s, target).unwrap());
        assert!(close(
            d.view(v).unwrap().center_mm(),
            Point2::new(215.0, 148.5)
        ));
    }

    #[test]
    fn the_scale_steps_along_the_list_to_the_largest_that_fits() {
        let target = NestTargetTypes::MiddleCenter;
        // 2 x 1 cm: 10:1 gives a 200 x 100 view that fits; 20:1 would be 400 mm wide.
        let (mut d, s) = block_drawing(2.0, 1.0, 1.0);
        let v = base(&mut d, s, (100.0, 100.0), 1.0, ViewOrientationTypes::Front);
        assert_eq!(
            d.sheet_scale_list(s).unwrap(),
            crate::view::ISO_SCALES.to_vec()
        );
        assert!(
            d.auto_scale_sheet_views(s, ViewFitTypes::ScaleDown, target)
                .unwrap()
        );
        assert!((d.view(v).unwrap().effective_scale() - 10.0).abs() < 1e-12);
        assert!(d.sheet_views_fit(s, target).unwrap());
        assert!(!d.nest_offset(s, 2.0, target).unwrap().unwrap().1);
        // 60 x 40 cm at 1:1 does not fit; scaling down stops at the first list scale that
        // fits (1:2, a 300 x 200 view above the title block).
        let (mut d, s) = block_drawing(60.0, 40.0, 1.0);
        let v = base(&mut d, s, (200.0, 150.0), 1.0, ViewOrientationTypes::Front);
        assert!(
            !d.auto_scale_sheet_views(s, ViewFitTypes::None, target)
                .unwrap()
        );
        assert!((d.view(v).unwrap().effective_scale() - 1.0).abs() < 1e-12);
        assert!(
            d.auto_scale_sheet_views(s, ViewFitTypes::ScaleDown, target)
                .unwrap()
        );
        assert!((d.view(v).unwrap().effective_scale() - 0.5).abs() < 1e-12);
        assert!(d.sheet_views_fit(s, target).unwrap());
        // Moving to a bigger sheet keeps the scale: A2 is too small, A1 holds the view.
        let (mut d, s) = block_drawing(60.0, 40.0, 1.0);
        let v = base(&mut d, s, (200.0, 150.0), 1.0, ViewOrientationTypes::Front);
        assert!(
            d.auto_scale_sheet_views(s, ViewFitTypes::MoveToBiggerSheet, target)
                .unwrap()
        );
        assert_eq!(d.sheet(s).unwrap().sheet_size(), SheetSizes::A1Iso);
        assert!((d.view(v).unwrap().effective_scale() - 1.0).abs() < 1e-12);
        assert!(d.sheet_views_fit(s, target).unwrap());
    }

    #[test]
    fn scaling_keeps_the_views_in_place_relative_to_the_base_view() {
        let (mut d, s) = block_drawing(6.0, 4.0, 1.0);
        let v = base(&mut d, s, (100.0, 100.0), 1.0, ViewOrientationTypes::Front);
        let r = d
            .add_projected_view_toward(s, v, (1, 0), Point2::new(220.0, 100.0))
            .unwrap();
        d.rescale_sheet_views(s, 0.5).unwrap();
        assert!((d.view(v).unwrap().effective_scale() - 0.5).abs() < 1e-12);
        assert!((d.view(r).unwrap().effective_scale() - 0.5).abs() < 1e-12);
        assert!(close(
            d.view(v).unwrap().center_mm(),
            Point2::new(100.0, 100.0)
        ));
        assert!(close(
            d.view(r).unwrap().center_mm(),
            Point2::new(160.0, 100.0)
        ));
        let (lo, hi) = d.view(v).unwrap().extent_mm().unwrap();
        assert!(((hi.x - lo.x) - 30.0).abs() < 1e-6);
    }

    #[test]
    fn projections_go_two_sizes_away_and_stay_printable() {
        // Metric preference: the right and top views stay.
        let (mut d, s) = block_drawing(6.0, 4.0, 1.0);
        let v = base(&mut d, s, (150.0, 140.0), 1.0, ViewOrientationTypes::Front);
        let p = d.add_projections(s, v, KEEP_TOP | KEEP_RIGHT).unwrap();
        assert!(p.left.is_none() && p.bottom.is_none() && p.back.is_none());
        let right = p.right.unwrap();
        let top = p.top.unwrap();
        assert!(close(
            d.view(right).unwrap().center_mm(),
            Point2::new(270.0, 140.0)
        ));
        assert!(close(
            d.view(top).unwrap().center_mm(),
            Point2::new(150.0, 220.0)
        ));
        assert_eq!(d.view_count(s).unwrap(), 3);
        // Imperial preference: the left and bottom views.
        let (mut d, s) = block_drawing(6.0, 4.0, 1.0);
        let v = base(&mut d, s, (150.0, 140.0), 1.0, ViewOrientationTypes::Front);
        let p = d.add_projections(s, v, KEEP_LEFT | KEEP_BOTTOM).unwrap();
        assert!(p.right.is_none() && p.top.is_none());
        assert!(close(
            d.view(p.left.unwrap()).unwrap().center_mm(),
            Point2::new(30.0, 140.0)
        ));
        assert!(close(
            d.view(p.bottom.unwrap()).unwrap().center_mm(),
            Point2::new(150.0, 60.0)
        ));
        // Near the paper's right edge the right view is moved in until the base view's half
        // width touches the edge.
        let (mut d, s) = block_drawing(6.0, 4.0, 1.0);
        let v = base(&mut d, s, (300.0, 140.0), 1.0, ViewOrientationTypes::Front);
        let p = d.add_projections(s, v, KEEP_TOP | KEEP_RIGHT).unwrap();
        assert!(close(
            d.view(p.right.unwrap()).unwrap().center_mm(),
            Point2::new(390.0, 140.0)
        ));
    }

    #[test]
    fn the_isometric_view_goes_to_its_corner_inside_the_paper() {
        let (mut d, s) = block_drawing(6.0, 4.0, 1.0);
        let v = base(&mut d, s, (150.0, 140.0), 1.0, ViewOrientationTypes::Front);
        let iso = d
            .add_corner_isometric(s, v, IsometricCornerTypes::TopRight)
            .unwrap()
            .unwrap();
        let view = d.view(iso).unwrap();
        assert_eq!(view.view_type(), ViewTypes::Projected);
        assert_eq!(view.parent(), Some(v));
        assert!(close(view.center_mm(), Point2::new(270.0, 220.0)));
        // Same frame as a projection toward the upper-right diagonal.
        let expected = d.view(v).unwrap().frame().projected(1, 1, false).unwrap();
        assert!((view.frame().z - expected.z).length() < 1e-12);
        // The other corners mirror the signs.
        let iso = d
            .add_corner_isometric(s, v, IsometricCornerTypes::TopLeft)
            .unwrap()
            .unwrap();
        assert!(close(
            d.view(iso).unwrap().center_mm(),
            Point2::new(30.0, 220.0)
        ));
        // From a base view near the lower-left paper corner, the corner point (-20, -10)
        // would leave the paper: the view is moved in until its extent touches the edges.
        let (mut d, s) = block_drawing(6.0, 4.0, 1.0);
        let v = base(&mut d, s, (100.0, 70.0), 1.0, ViewOrientationTypes::Front);
        let iso = d
            .add_corner_isometric(s, v, IsometricCornerTypes::BottomLeft)
            .unwrap()
            .unwrap();
        let (lo, _) = d.view(iso).unwrap().extent_mm().unwrap();
        assert!(lo.x.abs() < 1e-6 && lo.y.abs() < 1e-6, "{lo:?}");
        let c = d.view(iso).unwrap().center_mm();
        assert!(c.x < 100.0 && c.y < 70.0);
    }
}
