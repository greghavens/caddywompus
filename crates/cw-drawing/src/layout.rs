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
use crate::enums::{ViewTypes, ViewOrientationTypes};
use crate::error::DrawingResult;
use crate::preferences::{
    IsometricCornerTypes, KEEP_BOTTOM, KEEP_LEFT, KEEP_RIGHT, KEEP_TOP, NestTargetTypes,
    ViewFitTypes,
};
use crate::view::View;

/// Cells along the longer side of the common grid two views are compared on.
pub const DEDUP_CELLS: f64 = 128.0;

/// A view whose one-sided difference to the other view of its pair is below this share (in
/// percent of the pair's occupied cells) repeats that view.
pub const DEDUP_THRESHOLD_PERCENT: f64 = 40.0;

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
        xs.extend([clip(lo.x, area.0.x, area.1.x), clip(hi.x, area.0.x, area.1.x)]);
        ys.extend([clip(lo.y, area.0.y, area.1.y), clip(hi.y, area.0.y, area.1.y)]);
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

/// The occupancy cells of a view's visible curves on a grid anchored at the lower-left
/// corner of their extent.
struct EdgeGrid {
    nx: usize,
    ny: usize,
    cells: Vec<bool>,
}

impl EdgeGrid {
    fn of(view: &View, cell: f64, (nx, ny): (usize, usize), mirror: (bool, bool)) -> Self {
        let mut cells = vec![false; nx * ny];
        if let Some((lo, hi)) = visible_extent(view) {
            for c in view.curves().iter().filter(|c| c.is_visible()) {
                let g = c.geometry();
                let n = ((g.length() / cell) * 2.0).ceil().max(2.0) as usize;
                for i in 0..=n {
                    let Some(p) = g.point_at(i as f64 / n as f64) else {
                        continue;
                    };
                    let x = if mirror.0 { lo.x + hi.x - p.x } else { p.x };
                    let y = if mirror.1 { lo.y + hi.y - p.y } else { p.y };
                    let ix = (((x - lo.x) / cell).floor().max(0.0) as usize).min(nx - 1);
                    let iy = (((y - lo.y) / cell).floor().max(0.0) as usize).min(ny - 1);
                    cells[iy * nx + ix] = true;
                }
            }
        }
        Self { nx, ny, cells }
    }

    fn at(&self, i: usize, j: usize) -> bool {
        self.cells[j * self.nx + i]
    }

    /// An occupied cell within one cell of `(i, j)` (the slack absorbs rasterising the same
    /// edge on either side of a cell boundary).
    fn near(&self, i: usize, j: usize) -> bool {
        let (i0, i1) = (i.saturating_sub(1), (i + 1).min(self.nx - 1));
        let (j0, j1) = (j.saturating_sub(1), (j + 1).min(self.ny - 1));
        (i0..=i1).any(|a| (j0..=j1).any(|b| self.at(a, b)))
    }
}

/// The share (percent of the cells occupied in either grid) of `a`'s occupied cells with no
/// occupied cell of `b` near them, and the same for `b` against `a`.
fn one_sided(a: &EdgeGrid, b: &EdgeGrid) -> (f64, f64) {
    let (mut only_a, mut only_b, mut all) = (0usize, 0usize, 0usize);
    for j in 0..a.ny {
        for i in 0..a.nx {
            let (x, y) = (a.at(i, j), b.at(i, j));
            if x || y {
                all += 1;
            }
            if x && !b.near(i, j) {
                only_a += 1;
            }
            if y && !a.near(i, j) {
                only_b += 1;
            }
        }
    }
    if all == 0 {
        return (0.0, 0.0);
    }
    let pct = |n: usize| 100.0 * n as f64 / all as f64;
    (pct(only_a), pct(only_b))
}

/// What each of two views adds to the other, in percent: both views' visible edges are laid
/// on a common grid ([`DEDUP_CELLS`] cells along the longer side of the two), each anchored
/// at its own lower-left corner; the occupied cells of one view that are empty in the other
/// are counted in each direction as a share of the union's occupied cells. The second view
/// is also compared mirrored left-right, top-bottom and both ways, and the comparison whose
/// smaller one-sided difference is least is returned. `None` when a view draws nothing.
#[must_use]
pub fn view_difference(a: &View, b: &View) -> Option<(f64, f64)> {
    let (alo, ahi) = visible_extent(a)?;
    let (blo, bhi) = visible_extent(b)?;
    let w = (ahi.x - alo.x).max(bhi.x - blo.x);
    let h = (ahi.y - alo.y).max(bhi.y - blo.y);
    let longest = w.max(h);
    if longest <= 0.0 {
        return None;
    }
    let cell = longest / DEDUP_CELLS;
    let dims = (
        ((w / cell).ceil() as usize + 1).max(1),
        ((h / cell).ceil() as usize + 1).max(1),
    );
    let ga = EdgeGrid::of(a, cell, dims, (false, false));
    [(false, false), (true, false), (false, true), (true, true)]
        .into_iter()
        .map(|m| one_sided(&ga, &EdgeGrid::of(b, cell, dims, m)))
        .fold(None, |best: Option<(f64, f64)>, d| match best {
            Some(b) if b.0.min(b.1) <= d.0.min(d.1) => Some(b),
            _ => Some(d),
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
        let right = self.add_projected_view_toward(sheet, base, (1, 0), Point2::new(right_x, c.y))?;
        let back = self.add_projected_view_toward(sheet, right, (1, 0), Point2::new(back_x, c.y))?;
        let left = self.add_projected_view_toward(sheet, base, (-1, 0), Point2::new(left_x, c.y))?;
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
                out.back =
                    Some(self.add_projected_view_toward(sheet, left, (-1, 0), Point2::new(x, c.y))?);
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
        let at = Point2::new(
            c.x + f64::from(sx) * 2.0 * w,
            c.y + f64::from(sy) * 2.0 * h,
        );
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
    /// offset that puts the group of padded views at the target, or at the first of the
    /// corners (upper-left, upper-right, lower-left, lower-right) where every padded view lies
    /// inside the free area and clear of the occupied rectangles; the target's offset when no
    /// position fits. The flag tells whether the views fit.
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
            Ok(d.nest_offset(sheet, s / s0, target)?
                .is_none_or(|(_, f)| f))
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
                let area = |s: &crate::enums::SheetSizes| {
                    s.dimensions_mm().map_or(0.0, |(w, h)| w * h)
                };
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
