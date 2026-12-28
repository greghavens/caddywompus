//! Layout of automatically generated sheets (drawing spec §6).
//!
//! * Projections: the candidate projected views of a base view are placed two view widths
//!   (heights) away on each side, the back view four widths to the right as a projection of
//!   the right-hand view; each candidate is kept inside the printable area. Views that
//!   repeat another are then removed in stages, by containment and by a percentage test on
//!   cell grids of their visible edges (see [`Drawing::add_projections`]).
//! * Nesting: the views of a sheet move as one group (each view's border padded by one
//!   drawing text height), then each isometric view on its own toward its corner, on a grid
//!   of the printable area where every other sheet item occupies the cells it draws (see
//!   [`Drawing::nest_sheet_views`]). An entry with no place stays where it is.
//! * Automatic scale: the views step along the sheet's standard scale list to the largest
//!   scale at which the group still has a place; when it has none, the fit option decides.

use cw_math::{Point2, Vector2};

use crate::drawing::{Drawing, SheetId, ViewId};
use crate::enums::{ViewOrientationTypes, ViewTypes};
use crate::error::DrawingResult;
use crate::preferences::{
    IsometricCornerTypes, KEEP_LEFT, KEEP_TOP, NestDirectionTypes, NestTargetTypes, ViewFitTypes,
};
use crate::view::{View, ViewDirection};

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

/// What a sheet's nesting moves: the group's views, then each isometric view with the
/// corner it goes to.
type NestEntries = (Vec<ViewId>, Vec<(ViewId, NestTargetTypes)>);

const EPS: f64 = 1e-9;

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

/// Cells along the longer side of a sheet's printable area in the nesting grid.
pub const NEST_CELLS: f64 = 512.0;

/// Share of the rows (columns) by which a group nested toward a corner may reach past the
/// middle of the sheet.
const CORNER_SLACK: f64 = 0.025;

/// The occupied cells of a sheet's printable area, for nesting.
#[derive(Clone, Debug)]
struct NestGrid {
    lo: Point2,
    cell: f64,
    nx: usize,
    ny: usize,
    used: Vec<bool>,
}

impl NestGrid {
    /// An empty grid over an area: [`NEST_CELLS`] square cells along its longer side, whole
    /// cells along the other.
    fn new(area: &Rect) -> Option<Self> {
        let (w, h) = (area.1.x - area.0.x, area.1.y - area.0.y);
        if !(w > 0.0 && h > 0.0) {
            return None;
        }
        let cell = w.max(h) / NEST_CELLS;
        let n = |v: f64| ((v / cell + EPS).floor() as usize).max(1);
        let (nx, ny) = (n(w), n(h));
        Some(Self {
            lo: area.0,
            cell,
            nx,
            ny,
            used: vec![false; nx * ny],
        })
    }

    /// The cell a point falls in; `None` outside the grid.
    fn index(&self, p: Point2) -> Option<(usize, usize)> {
        let x = (p.x - self.lo.x) / self.cell;
        let y = (p.y - self.lo.y) / self.cell;
        if !(x >= 0.0 && y >= 0.0) {
            return None;
        }
        let (i, j) = (x.floor() as usize, y.floor() as usize);
        (i < self.nx && j < self.ny).then_some((i, j))
    }

    #[cfg(test)]
    fn is_used(&self, i: usize, j: usize) -> bool {
        self.used[j * self.nx + i]
    }

    /// The cells a curve passes through, sampled at the cell size.
    fn curve_cells(&self, g: &crate::geometry2d::ViewGeometry) -> Vec<(usize, usize)> {
        let n = (g.length() / self.cell).ceil().max(1.0) as usize;
        (0..=n)
            .filter_map(|k| g.point_at(k as f64 / n as f64))
            .filter_map(|p| self.index(p))
            .collect()
    }

    fn mark(&mut self, cells: &[(usize, usize)]) {
        for (i, j) in cells {
            self.used[j * self.nx + i] = true;
        }
    }

    fn mark_segment(&mut self, a: Point2, b: Point2) {
        let n = ((b - a).length() / self.cell).ceil().max(1.0) as usize;
        let cells: Vec<(usize, usize)> = (0..=n)
            .filter_map(|k| self.index(a + (b - a) * (k as f64 / n as f64)))
            .collect();
        self.mark(&cells);
    }

    /// A drawn item: curves as the cells they pass through; a text as the outline of its
    /// turned box and the two lines joining the middles of opposite sides. Filled marks and
    /// images take no cells.
    fn mark_primitive(&mut self, p: &crate::render::Primitive) {
        use crate::render::{Primitive, TextAnchor};
        match p {
            Primitive::Shape { geometry, .. } => {
                let cells = self.curve_cells(geometry);
                self.mark(&cells);
            }
            Primitive::Text {
                position,
                height,
                angle,
                text,
                font,
                anchor,
                bold,
                italic,
                ..
            } => {
                let w = crate::render::text_width_mm(font, *bold, *italic, text, *height);
                let x0 = match anchor {
                    TextAnchor::Left => 0.0,
                    TextAnchor::Center => -w / 2.0,
                    TextAnchor::Right => -w,
                };
                let (s, c) = angle.sin_cos();
                let at = |x: f64, y: f64| *position + Vector2::new(x * c - y * s, x * s + y * c);
                let (x1, h) = (x0 + w, *height);
                let corners = [at(x0, 0.0), at(x1, 0.0), at(x1, h), at(x0, h)];
                for k in 0..4 {
                    self.mark_segment(corners[k], corners[(k + 1) % 4]);
                }
                self.mark_segment(at(x0, h / 2.0), at(x1, h / 2.0));
                self.mark_segment(at((x0 + x1) / 2.0, 0.0), at((x0 + x1) / 2.0, h));
            }
            Primitive::Fill { .. } | Primitive::Image { .. } => {}
        }
    }

    /// A placed view: the cells of its visible curves, filled where a cell lies both within
    /// its row's first-to-last drawn cell and within its column's first-to-last drawn cell
    /// (an L-shaped view keeps its notch free).
    fn mark_view(&mut self, view: &View) {
        let drawn: Vec<(usize, usize)> = view
            .curves()
            .iter()
            .filter(|c| c.is_visible())
            .flat_map(|c| self.curve_cells(c.geometry()))
            .collect();
        let mut rows = vec![(usize::MAX, 0usize); self.ny];
        let mut cols = vec![(usize::MAX, 0usize); self.nx];
        for (i, j) in &drawn {
            rows[*j] = (rows[*j].0.min(*i), rows[*j].1.max(*i));
            cols[*i] = (cols[*i].0.min(*j), cols[*i].1.max(*j));
        }
        for (j, (r0, r1)) in rows.iter().enumerate() {
            if *r0 == usize::MAX {
                continue;
            }
            for i in *r0..=*r1 {
                let (c0, c1) = cols[i];
                if c0 != usize::MAX && c0 <= j && j <= c1 {
                    self.used[j * self.nx + i] = true;
                }
            }
        }
    }

    /// The rows and columns a rectangle spans, rounded up (at least one each).
    fn span(&self, r: &Rect) -> (usize, usize) {
        let n = |v: f64| ((v / self.cell - EPS).ceil() as usize).max(1);
        (n(r.1.y - r.0.y), n(r.1.x - r.0.x))
    }

    /// The lower-left corner of a cell.
    fn corner(&self, i: usize, j: usize) -> Point2 {
        self.lo + Vector2::new(i as f64 * self.cell, j as f64 * self.cell)
    }

    /// The grid's free space after dropping every run of free cells too short for a group
    /// of `rows` x `cols` cells: along each row, a run of free cells (the last column counts
    /// when free) stays free only when it is longer than `cols + 1`; then, on what is left,
    /// along each column a run stays free only when it is longer than `rows + 1`. `None`
    /// when no column run of at least `rows + 1` cells is left.
    fn empty_spaces(&self, rows: usize, cols: usize) -> Option<Vec<bool>> {
        let (nx, ny) = (self.nx, self.ny);
        let mut used = self.used.clone();
        let mut run: Vec<usize> = Vec::new();
        for j in 0..ny {
            run.clear();
            for i in 0..nx {
                let free = !used[j * nx + i];
                if free && i != nx - 1 {
                    run.push(i);
                    continue;
                }
                if free {
                    run.push(i);
                }
                let short = run.len() <= cols + 1;
                for &k in &run {
                    used[j * nx + k] = short;
                }
                run.clear();
            }
        }
        let mut any = false;
        for i in 0..nx {
            run.clear();
            for j in 0..ny {
                let free = !used[j * nx + i];
                if free && j != ny - 1 {
                    run.push(j);
                    continue;
                }
                if free {
                    run.push(j);
                }
                if run.len() > rows {
                    any = true;
                }
                let short = run.len() <= rows + 1;
                for &k in &run {
                    used[k * nx + i] = short;
                }
                run.clear();
            }
        }
        any.then_some(used)
    }

    /// The cells where a group of `rows` x `cols` cells can take its lower-left corner on a
    /// map of free cells: a free cell, not in the last column or row, followed by at least
    /// `cols` free cells along its row and `rows` free cells up its column (neither run
    /// reaching the last column or row), whose diagonal cell `rows` up and `cols` across is
    /// free.
    fn fit_cells(&self, used: &[bool], rows: usize, cols: usize) -> Vec<bool> {
        let (nx, ny) = (self.nx, self.ny);
        let mut across = vec![false; nx * ny];
        let mut up = vec![false; nx * ny];
        let mut run: Vec<usize> = Vec::new();
        for j in 0..ny {
            run.clear();
            for i in 0..nx {
                if !used[j * nx + i] && i != nx - 1 {
                    if run.len() >= cols {
                        across[j * nx + run[run.len() - cols]] = true;
                    }
                    run.push(i);
                } else {
                    run.clear();
                }
            }
        }
        for i in 0..nx {
            run.clear();
            for j in 0..ny {
                if !used[j * nx + i] && j != ny - 1 {
                    if run.len() >= rows {
                        up[run[run.len() - rows] * nx + i] = true;
                    }
                    run.push(j);
                } else {
                    run.clear();
                }
            }
        }
        let mut fit = vec![false; nx * ny];
        for j in 0..ny {
            for i in 0..nx {
                let k = j * nx + i;
                let corner_free =
                    j + rows < ny && i + cols < nx && !used[(j + rows) * nx + i + cols];
                fit[k] = across[k] && up[k] && corner_free;
            }
        }
        fit
    }

    /// The first fitting cell in the scan of a corner: rows from the top for the upper
    /// corners and from the bottom for the lower ones, columns from the left for the left
    /// corners and from the right for the right ones; rows outer when the direction is
    /// horizontal, columns outer when vertical.
    fn first_fit(
        &self,
        fit: &[bool],
        corner: NestTargetTypes,
        direction: NestDirectionTypes,
    ) -> Option<(usize, usize)> {
        use NestTargetTypes as T;
        let (from_top, from_left) = match corner {
            T::UpperLeft => (true, true),
            T::UpperRight => (true, false),
            T::LowerLeft => (false, true),
            T::LowerRight => (false, false),
            T::UpperCenter | T::LowerCenter | T::MiddleCenter => return None,
        };
        let rows_in: Vec<usize> = if from_top {
            (0..self.ny).rev().collect()
        } else {
            (0..self.ny).collect()
        };
        let cols_in: Vec<usize> = if from_left {
            (0..self.nx).collect()
        } else {
            (0..self.nx).rev().collect()
        };
        let ok = |i: usize, j: usize| fit[j * self.nx + i];
        match direction {
            NestDirectionTypes::Horizontal => rows_in
                .iter()
                .find_map(|&j| cols_in.iter().find(|&&i| ok(i, j)).map(|&i| (i, j))),
            NestDirectionTypes::Vertical => cols_in
                .iter()
                .find_map(|&i| rows_in.iter().find(|&&j| ok(i, j)).map(|&j| (i, j))),
        }
    }

    /// Whether a group of `rows` x `cols` cells anchored at `(i, j)` lies toward a corner:
    /// for the upper corners its top reaches the middle row plus 2.5 % of the rows, for the
    /// lower corners its anchor row is at most the middle row less 2.5 %; for the left
    /// corners its anchor column is at most the middle column less 2.5 % of the columns, for
    /// the right corners its right side reaches the middle column plus 2.5 %.
    fn toward_corner(
        &self,
        (i, j): (usize, usize),
        rows: usize,
        cols: usize,
        corner: NestTargetTypes,
    ) -> bool {
        use NestTargetTypes as T;
        let (upper, left) = match corner {
            T::UpperLeft => (true, true),
            T::UpperRight => (true, false),
            T::LowerLeft => (false, true),
            T::LowerRight => (false, false),
            T::UpperCenter | T::LowerCenter | T::MiddleCenter => return true,
        };
        let slack = |n: usize| (n as f64 * CORNER_SLACK) as usize;
        let (mid_r, mid_c) = (self.ny / 2, self.nx / 2);
        let row_ok = if upper {
            rows + j >= slack(self.ny) + mid_r
        } else {
            j <= mid_r.saturating_sub(slack(self.ny))
        };
        let col_ok = if left {
            i <= mid_c.saturating_sub(slack(self.nx))
        } else {
            cols + i >= slack(self.nx) + mid_c
        };
        row_ok && col_ok
    }

    /// The anchor cell of a group `rows` x `cols` cells at a target, on the free space left
    /// by [`empty_spaces`](Self::empty_spaces) and the cells of
    /// [`fit_cells`](Self::fit_cells).
    ///
    /// A corner target takes the first fitting cell of its scan when the group there lies
    /// toward the corner; otherwise the other corners are tried in turn (upper-left: upper
    /// right, lower left, lower right; upper-right: upper left, lower right, lower left;
    /// lower-left: lower right, upper left, upper right; lower-right: lower left, upper
    /// right, upper left), each taking its first fitting cell when the group there lies
    /// toward that corner; when none does, the target corner's first fitting cell is taken
    /// all the same. Centred targets take the fitting cell whose group centre (the cell plus
    /// half the rows and half the columns, rounded down) is strictly nearest to the middle
    /// column at the row above the top row, row 0 or the middle row, scanning rows from the
    /// bottom and columns from the left.
    fn find(
        &self,
        rows: usize,
        cols: usize,
        target: NestTargetTypes,
        direction: NestDirectionTypes,
    ) -> Option<(usize, usize)> {
        use NestTargetTypes as T;
        let used = self.empty_spaces(rows + 1, cols + 1)?;
        let fit = self.fit_cells(&used, rows, cols);
        let others = match target {
            T::UpperLeft => Some([T::UpperRight, T::LowerLeft, T::LowerRight]),
            T::UpperRight => Some([T::UpperLeft, T::LowerRight, T::LowerLeft]),
            T::LowerLeft => Some([T::LowerRight, T::UpperLeft, T::UpperRight]),
            T::LowerRight => Some([T::LowerLeft, T::UpperRight, T::UpperLeft]),
            T::UpperCenter | T::LowerCenter | T::MiddleCenter => None,
        };
        if let Some(others) = others {
            let first = self.first_fit(&fit, target, direction)?;
            if self.toward_corner(first, rows, cols, target) {
                return Some(first);
            }
            for corner in others {
                if let Some(at) = self.first_fit(&fit, corner, direction)
                    && self.toward_corner(at, rows, cols, corner)
                {
                    return Some(at);
                }
            }
            return Some(first);
        }
        let tx = (self.nx / 2) as i64;
        let ty = match target {
            T::UpperCenter => self.ny as i64,
            T::LowerCenter => 0,
            _ => (self.ny / 2) as i64,
        };
        let mut best: Option<((usize, usize), f64)> = None;
        for j in 0..self.ny {
            for i in 0..self.nx {
                if !fit[j * self.nx + i] {
                    continue;
                }
                let dx = (i + cols / 2) as i64 - tx;
                let dy = (j + rows / 2) as i64 - ty;
                let d = ((dx * dx + dy * dy) as f64).sqrt();
                if best.is_none_or(|(_, b)| d < b) {
                    best = Some(((i, j), d));
                }
            }
        }
        best.map(|(a, _)| a)
    }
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

    /// Where `other`'s cell `(0, 0)` lies on this grid when the two grids' box centres are
    /// aligned in whole cells: this grid's half width less the other's, each rounded down,
    /// and the same for the rows.
    fn centred_offset(&self, other: &Self) -> (isize, isize) {
        (
            (self.nx / 2) as isize - (other.nx / 2) as isize,
            (self.ny / 2) as isize - (other.ny / 2) as isize,
        )
    }

    /// Whether every occupied cell of `inner`, whose cell `(0, 0)` lies at `offset` on this
    /// grid, has an occupied cell of this grid at its place or among its eight neighbours.
    fn covers(&self, inner: &Self, (ox, oy): (isize, isize)) -> bool {
        (0..inner.ny).all(|j| {
            (0..inner.nx).all(|i| {
                !inner.cells[j * inner.nx + i] || self.near(i as isize + ox, j as isize + oy)
            })
        })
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
        inner
            .orientations()
            .iter()
            .any(|o| self.covers(o, self.centred_offset(o)))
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

/// The containment test of a pair, once the size gate passes: the second grid is tried as
/// is, mirrored left-right, mirrored top-bottom and both, centres aligned; at the first
/// orientation where one grid contains the other, the second view goes when the first
/// contains it (identical grids included), otherwise the first.
#[must_use]
pub fn contained_member(first: &EdgeGrid, second: &EdgeGrid) -> Option<PairMember> {
    if !first.comparable(second) {
        return None;
    }
    for o in second.orientations() {
        let (ox, oy) = first.centred_offset(&o);
        if first.covers(&o, (ox, oy)) {
            return Some(PairMember::Second);
        }
        if o.covers(first, (-ox, -oy)) {
            return Some(PairMember::First);
        }
    }
    None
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

/// The projected views of a base view that survived repeat detection, by sheet zone.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Projections {
    /// Right of the base view.
    pub right: Option<ViewId>,
    /// Four widths right of the base view, a projection of the right-hand view: the view
    /// from behind.
    pub back: Option<ViewId>,
    /// Left of the base view.
    pub left: Option<ViewId>,
    /// Above the base view.
    pub top: Option<ViewId>,
    /// Below the base view.
    pub bottom: Option<ViewId>,
    /// Whether the base view was turned to look from behind because its back showed more.
    pub swapped: bool,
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

/// The views of one repeat-detection step and their grids.
struct RepeatStep {
    grids: Vec<(ViewId, Option<EdgeGrid>)>,
    removed: Vec<ViewId>,
}

impl RepeatStep {
    fn grid(&self, v: ViewId) -> Option<&EdgeGrid> {
        self.grids
            .iter()
            .find(|(id, _)| *id == v)
            .and_then(|(_, g)| g.as_ref())
    }

    /// Runs a test on a pair unless either view is already going or draws nothing, and
    /// puts the losing view on the removal list. Returns whether a view was put there.
    fn judge(
        &mut self,
        first: ViewId,
        second: ViewId,
        test: impl Fn(&EdgeGrid, &EdgeGrid) -> Option<PairMember>,
    ) -> bool {
        if self.removed.contains(&first) || self.removed.contains(&second) {
            return false;
        }
        let (Some(a), Some(b)) = (self.grid(first), self.grid(second)) else {
            return false;
        };
        match test(a, b) {
            Some(PairMember::First) => self.removed.push(first),
            Some(PairMember::Second) => self.removed.push(second),
            None => return false,
        }
        true
    }

    /// A side stage over `[front, c0, c1]`: containment on (front, c0), (front, c1) and
    /// (c0, c1), then the percentage test on (c0, c1) when neither candidate goes.
    fn side_stage(&mut self, front: ViewId, c0: ViewId, c1: ViewId) {
        if self.grid(c0).is_none() || self.grid(c1).is_none() {
            return;
        }
        for (a, b) in [(front, c0), (front, c1), (c0, c1)] {
            self.judge(a, b, contained_member);
        }
        if !self.removed.contains(&c0) && !self.removed.contains(&c1) {
            self.judge(c0, c1, repeated_member);
        }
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

    /// The repeat grids of some views on one square cell: [`REPEAT_CELLS`] cells along the
    /// longer side of the view whose visible extent covers the largest area.
    pub fn repeat_grids(&self, views: &[ViewId]) -> DrawingResult<Vec<Option<EdgeGrid>>> {
        let mut largest: Option<(f64, f64)> = None;
        for v in views {
            if let Some((lo, hi)) = visible_extent(self.view(*v)?) {
                let (w, h) = (hi.x - lo.x, hi.y - lo.y);
                if largest.is_none_or(|(area, _)| w * h > area) {
                    largest = Some((w * h, w.max(h)));
                }
            }
        }
        let cell = largest.map_or(0.0, |(_, side)| side / REPEAT_CELLS);
        views
            .iter()
            .map(|v| Ok(EdgeGrid::of(self.view(*v)?, cell)))
            .collect()
    }

    /// Turns a root view to look from the opposite side: eye and target swap, up stays.
    pub(crate) fn reverse_view_camera(&mut self, id: ViewId) -> DrawingResult<()> {
        use ViewOrientationTypes as O;
        let v = self.view_mut(id)?;
        let f = v.frame;
        v.frame = crate::projection::ViewFrame {
            x: -f.x,
            y: f.y,
            z: -f.z,
        };
        v.orientation = match v.orientation {
            O::Front => O::Back,
            O::Back => O::Front,
            O::Left => O::Right,
            O::Right => O::Left,
            O::Top => O::Bottom,
            O::Bottom => O::Top,
            _ => O::Unknown,
        };
        self.regenerate_view(id)
    }

    /// Adds the projected views of a base view (§6 automatic layout) and removes those that
    /// repeat another view. With the base view's centre `(x, y)` and its on-sheet size
    /// `w x h`, the right view goes to `x + 2w`, the back view to `x + 4w` (a projection of the
    /// right view toward the right, which looks from behind), the left view to `x - 2w`, the
    /// top view to `y + 2h` and the bottom view to `y - 2h`; a candidate that would cross the
    /// printable area is moved in until its extent (taken as the base view's half size) touches
    /// the edge. The projection angle only decides what each zone shows.
    ///
    /// Repeats are found on [`repeat_grids`](Self::repeat_grids) in one pass per stage, the
    /// losing views collected and erased at the end; a pair is skipped once either view is
    /// going:
    /// 1. back: containment on (front, back), then the percentage test when neither went.
    ///    When the front loses, the base view is turned to look from behind, the projections
    ///    are made again and the step runs once more without this turn;
    /// 2. horizontal, over the right and left views (left first when the back view goes and
    ///    `kept` has [`KEEP_LEFT`]): containment on (front, h0), (front, h1), (h0, h1), then
    ///    the percentage test on (h0, h1) when neither went;
    /// 3. vertical the same, top first when `kept` has [`KEEP_TOP`], else bottom first;
    /// 4. cross: each horizontal view turned a quarter turn against each vertical view,
    ///    containment only, the vertical view second.
    ///
    /// The base view is never erased, nor the right view while the back view stays.
    pub fn add_projections(
        &mut self,
        sheet: SheetId,
        base: ViewId,
        kept: u8,
    ) -> DrawingResult<Projections> {
        self.add_projections_pass(sheet, base, kept, true)
    }

    fn add_projections_pass(
        &mut self,
        sheet: SheetId,
        base: ViewId,
        kept: u8,
        may_swap: bool,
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
        let ids = [base, right, back, left, top, bottom];
        let grids = self.repeat_grids(&ids)?;
        let mut step = RepeatStep {
            grids: ids.into_iter().zip(grids).collect(),
            removed: Vec::new(),
        };
        // 1. Back.
        if !step.judge(base, back, contained_member) {
            step.judge(base, back, repeated_member);
        }
        if may_swap && step.removed.contains(&base) {
            for v in [right, left, top, bottom] {
                self.remove_view_chain(v)?;
            }
            self.reverse_view_camera(base)?;
            let mut out = self.add_projections_pass(sheet, base, kept, false)?;
            out.swapped = true;
            return Ok(out);
        }
        let back_goes = step.removed.contains(&back);
        // 2. Horizontal.
        let (h0, h1) = if back_goes && kept & KEEP_LEFT != 0 {
            (left, right)
        } else {
            (right, left)
        };
        step.side_stage(base, h0, h1);
        // 3. Vertical.
        let (v0, v1) = if kept & KEEP_TOP != 0 {
            (top, bottom)
        } else {
            (bottom, top)
        };
        step.side_stage(base, v0, v1);
        // 4. Cross.
        if [h0, h1, v0, v1].iter().all(|v| step.grid(*v).is_some()) {
            for hv in [h0, h1] {
                for vv in [v0, v1] {
                    step.judge(hv, vv, |a, b| contained_member(&a.turned(), b));
                }
            }
        }
        let goes =
            |v: ViewId| step.removed.contains(&v) && v != base && !(v == right && !back_goes);
        let mut out = Projections::default();
        for (v, slot) in [
            (back, &mut out.back),
            (left, &mut out.left),
            (right, &mut out.right),
            (top, &mut out.top),
            (bottom, &mut out.bottom),
        ] {
            if goes(v) {
                self.remove_view_chain(v)?;
            } else {
                *slot = Some(v);
            }
        }
        Ok(out)
    }

    /// The two projected views of an assembly's orthogonal sheet, each two view sizes from
    /// the base view's centre, with no repeat detection: the view above when `kept` has
    /// [`KEEP_TOP`], else the view below; the view to the left when `kept` has
    /// [`KEEP_LEFT`], else the view to the right. Returns (vertical, horizontal).
    pub fn add_assembly_projections(
        &mut self,
        sheet: SheetId,
        base: ViewId,
        kept: u8,
    ) -> DrawingResult<Option<(ViewId, ViewId)>> {
        let b = self.view(base)?;
        let Some((lo, hi)) = b.extent_mm() else {
            return Ok(None);
        };
        let c = b.center_mm();
        let (w, h) = (hi.x - lo.x, hi.y - lo.y);
        let sy = if kept & KEEP_TOP != 0 { 1 } else { -1 };
        let sx = if kept & KEEP_LEFT != 0 { -1 } else { 1 };
        let vertical = self.add_projected_view_toward(
            sheet,
            base,
            (0, sy),
            Point2::new(c.x, c.y + f64::from(sy) * 2.0 * h),
        )?;
        let horizontal = self.add_projected_view_toward(
            sheet,
            base,
            (sx, 0),
            Point2::new(c.x + f64::from(sx) * 2.0 * w, c.y),
        )?;
        Ok(Some((vertical, horizontal)))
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

    /// The area inside a sheet's border (the paper on a sheet without one) and the boxes of
    /// its title block and tables.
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

    /// The padded box of each of some views of a sheet once the scale of the sheet's views
    /// is multiplied by `k` about the first root view's centre: the view's border rectangle
    /// (scaled) and one drawing text height all round.
    fn padded_boxes(&self, sheet: SheetId, k: f64, views: &[ViewId]) -> DrawingResult<Vec<Rect>> {
        let s = self.sheet(sheet)?;
        let pad = crate::render::Painter::new(self).text_height();
        let anchor = s
            .content
            .views
            .iter()
            .find(|v| v.parent().is_none())
            .map_or(Point2::ORIGIN, View::center_mm);
        let mut out = Vec::new();
        for v in s.content.views.iter().filter(|v| views.contains(&v.id())) {
            let Some((lo, hi)) = v.extent_mm() else {
                continue;
            };
            let c = v.center_mm();
            let c2 = anchor + (c - anchor) * k;
            let lo2 = c2 + (lo - c) * k - Vector2::new(pad, pad);
            let hi2 = c2 + (hi - c) * k + Vector2::new(pad, pad);
            out.push((lo2, hi2));
        }
        Ok(out)
    }

    /// What a sheet's nesting moves: the group (every view but the isometric ones, with the
    /// views that depend on them), then one entry per isometric view with the corner it goes
    /// to. Isometric views are the projections toward a diagonal zone and, on a sheet with
    /// another base view, isometric base views. An isometric view goes to the corner of its
    /// zone (a projection's diagonal side, or a base view's side of the sheet's first other
    /// base view) unless the preferences force a corner.
    fn nest_entries(&self, sheet: SheetId) -> DrawingResult<NestEntries> {
        let views = &self.sheet(sheet)?.content.views;
        let first_flat = views
            .iter()
            .find(|v| v.parent().is_none() && !Self::is_isometric_root(v))
            .map(View::center_mm);
        let forced = self
            .automation
            .view_layout_preferences
            .forced_isometric_corner;
        let corner_of = |sx: f64, sy: f64| {
            use NestTargetTypes as T;
            match (sx >= 0.0, sy >= 0.0) {
                (true, true) => T::UpperRight,
                (false, true) => T::UpperLeft,
                (false, false) => T::LowerLeft,
                (true, false) => T::LowerRight,
            }
        };
        let mut isos = Vec::new();
        for v in views {
            let zone = match (v.parent(), v.direction) {
                (Some(_), ViewDirection::Projected { sx, sy }) if sx != 0 && sy != 0 => {
                    Some(corner_of(f64::from(sx), f64::from(sy)))
                }
                (None, _) if Self::is_isometric_root(v) => first_flat.map(|c| {
                    let p = v.center_mm();
                    corner_of(p.x - c.x, p.y - c.y)
                }),
                _ => None,
            };
            if let Some(zone) = zone {
                isos.push((v.id(), forced.unwrap_or(zone)));
            }
        }
        let mut apart: Vec<ViewId> = isos.iter().map(|(v, _)| *v).collect();
        let mut i = 0;
        while i < apart.len() {
            let id = apart[i];
            apart.extend(
                views
                    .iter()
                    .filter(|v| v.parent() == Some(id))
                    .map(View::id),
            );
            i += 1;
        }
        let group = views
            .iter()
            .map(View::id)
            .filter(|v| !apart.contains(v))
            .collect();
        Ok((group, isos))
    }

    /// The nesting grid of a sheet over its printable area, with the cells every sheet item
    /// but the views occupies (border, title block, sketches, texts, dimensions, tables,
    /// symbols; images and filled marks take none) and the filled cells of the views
    /// already `placed`.
    fn nest_grid(&self, sheet: SheetId, placed: &[ViewId]) -> DrawingResult<Option<NestGrid>> {
        let area = self.printable_area(sheet)?;
        let Some(mut grid) = NestGrid::new(&area) else {
            return Ok(None);
        };
        for p in self.render_sheet_items(sheet)?.primitives() {
            grid.mark_primitive(p);
        }
        for v in placed {
            grid.mark_view(self.view(*v)?);
        }
        Ok(Some(grid))
    }

    /// The anchor cell of some views at a target on a grid, with their scale multiplied by
    /// `k`, and the lower-left corner of their padded group; `None` when no anchor fits.
    fn entry_anchor(
        &self,
        sheet: SheetId,
        grid: &NestGrid,
        views: &[ViewId],
        k: f64,
        target: NestTargetTypes,
        direction: NestDirectionTypes,
    ) -> DrawingResult<Option<((usize, usize), Point2)>> {
        let boxes = self.padded_boxes(sheet, k, views)?;
        let Some((glo, ghi)) = union(&boxes) else {
            return Ok(None);
        };
        let (rows, cols) = grid.span(&(glo, ghi));
        Ok(grid
            .find(rows, cols, target, direction)
            .map(|anchor| (anchor, glo)))
    }

    /// Whether the group of a sheet's views (see [`nest_entries`](Self::nest_entries)) has
    /// a place in the sheet's free space with their scale multiplied by `k`.
    fn group_fits(&self, sheet: SheetId, k: f64) -> DrawingResult<bool> {
        let Some(grid) = self.nest_grid(sheet, &[])? else {
            return Ok(true);
        };
        let (group, _) = self.nest_entries(sheet)?;
        if self.padded_boxes(sheet, k, &group)?.is_empty() {
            return Ok(true);
        }
        Ok(self
            .entry_anchor(
                sheet,
                &grid,
                &group,
                k,
                NestTargetTypes::MiddleCenter,
                NestDirectionTypes::Horizontal,
            )?
            .is_some())
    }

    /// Whether the group of a sheet's views fits the free space at the current scale.
    pub fn sheet_views_fit(&self, sheet: SheetId) -> DrawingResult<bool> {
        self.group_fits(sheet, 1.0)
    }

    /// Nests the views of a sheet (see the module notes): the group first, at `target`, then
    /// each isometric view at its corner on the grid where the views placed before it are
    /// occupied by their drawn curves. An entry with no anchor stays where it is. Returns
    /// whether the group found a place.
    pub fn nest_sheet_views(
        &mut self,
        sheet: SheetId,
        target: NestTargetTypes,
    ) -> DrawingResult<bool> {
        let direction = self.automation.view_layout_preferences.nest_direction;
        let (group, isos) = self.nest_entries(sheet)?;
        let mut fits = true;
        let mut placed = Vec::new();
        let mut entries = vec![(group, target, direction)];
        for (iso, corner) in isos {
            let d = if corner == NestTargetTypes::LowerRight {
                NestDirectionTypes::Vertical
            } else {
                direction
            };
            entries.push((vec![iso], corner, d));
        }
        for (n, (views, at, dir)) in entries.into_iter().enumerate() {
            let Some(g) = self.nest_grid(sheet, &placed)? else {
                return Ok(true);
            };
            let found = self.entry_anchor(sheet, &g, &views, 1.0, at, dir)?;
            if n == 0 {
                fits = found.is_some() || self.padded_boxes(sheet, 1.0, &views)?.is_empty();
            }
            if let Some(((i, j), glo)) = found {
                let d = g.corner(i, j) - glo;
                let movers: Vec<ViewId> = views
                    .iter()
                    .copied()
                    .filter(|v| {
                        self.view(*v)
                            .is_ok_and(|x| x.parent().is_none_or(|p| !views.contains(&p)))
                    })
                    .collect();
                if d.x != 0.0 || d.y != 0.0 {
                    for m in movers {
                        self.move_view_by(m, d)?;
                    }
                }
            }
            placed.extend(views);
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
    /// (all views keep their places relative to the first root view, scaled with it; an
    /// isometric base view nested on its own keeps its scale). When the group of padded
    /// views (see [`nest_entries`](Self::nest_entries)) has a place in the free space they step up while they still fit; otherwise the
    /// fit option decides: scale down steps down until they fit or the list ends, none
    /// leaves them, and move-to-bigger-sheet moves the sheet to the smallest bigger standard
    /// size of the drawing's standard where they fit (the largest when none does). Returns
    /// true when the views or the sheet changed.
    pub fn auto_scale_sheet_views(
        &mut self,
        sheet: SheetId,
        fit: ViewFitTypes,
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
        let fits_at = |d: &Drawing, s: f64| -> DrawingResult<bool> { d.group_fits(sheet, s / s0) };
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
        let (_, isos) = self.nest_entries(sheet)?;
        let mut fixed = Vec::new();
        for (v, _) in isos {
            if self.view(v)?.parent().is_none() {
                fixed.push(v);
            }
        }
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
                if fixed.contains(&v.id) {
                    continue;
                }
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
            let view = self.view_mut(id)?;
            view.scale = scale;
            view.scale_id = None;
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
    use crate::preferences::{KEEP_BOTTOM, KEEP_RIGHT};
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
    fn one_cell_size_serves_every_grid_of_a_step() {
        // A 100 x 50 mm front with a 20 x 50 side and a 100 x 20 top: the front covers the
        // largest area, so the cell is 100 / 512 mm. A 200 x 10 mm view (a smaller area)
        // leaves it unchanged.
        let (mut d, s) = drawing(
            StaticModel::new("A")
                .with_body(ModelBody::new("b", "Block", block(10.0, 5.0, 2.0)))
                .with_body(ModelBody::new("r", "Rod", block(20.0, 1.0, 1.0))),
        );
        let front = base(&mut d, s, (100.0, 100.0), 1.0, ViewOrientationTypes::Front);
        let side = base(&mut d, s, (200.0, 100.0), 1.0, ViewOrientationTypes::Right);
        let top = base(&mut d, s, (100.0, 200.0), 1.0, ViewOrientationTypes::Top);
        let rod = base(&mut d, s, (300.0, 250.0), 1.0, ViewOrientationTypes::Front);
        for v in [front, side, top] {
            d.set_view_components(v, Some(vec!["Block".into()]))
                .unwrap();
        }
        d.set_view_components(rod, Some(vec!["Rod".into()]))
            .unwrap();
        let sizes = |views: &[ViewId]| -> Vec<(usize, usize)> {
            d.repeat_grids(views)
                .unwrap()
                .into_iter()
                .map(|g| g.unwrap().size())
                .collect()
        };
        assert_eq!(
            sizes(&[front, side, top]),
            [(512, 256), (102, 256), (512, 102)]
        );
        assert_eq!(
            sizes(&[front, side, top, rod]),
            [(512, 256), (102, 256), (512, 102), (1024, 51)]
        );
    }

    #[test]
    fn repeat_grids_contain_and_compare_views() {
        let cylinder = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(20.0, 0.0, 0.0),
                2.0,
                Point3::new(20.0, 0.0, 1.0),
                2.0,
            )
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
                .with_body(ModelBody::new("b", "Block", block(10.0, 6.0, 2.0)))
                .with_body(ModelBody::new("c", "Disc", cylinder))
                .with_body(ModelBody::new("h", "Bars", bar(4.0, 0.05)))
                .with_body(ModelBody::new("v", "Bars", bar(0.05, 4.0))),
        );
        let front = base(&mut d, s, (100.0, 100.0), 1.0, ViewOrientationTypes::Front);
        let back = base(&mut d, s, (300.0, 100.0), 1.0, ViewOrientationTypes::Back);
        let right = base(&mut d, s, (200.0, 100.0), 1.0, ViewOrientationTypes::Right);
        let top = base(&mut d, s, (100.0, 200.0), 1.0, ViewOrientationTypes::Top);
        let disc = base(&mut d, s, (300.0, 220.0), 1.0, ViewOrientationTypes::Front);
        let bars = base(&mut d, s, (100.0, 220.0), 1.0, ViewOrientationTypes::Front);
        for v in [front, back, right, top] {
            d.set_view_components(v, Some(vec!["Block".into()]))
                .unwrap();
        }
        d.set_view_components(disc, Some(vec!["Disc".into()]))
            .unwrap();
        d.set_view_components(bars, Some(vec!["Bars".into()]))
            .unwrap();
        // One cell for the step: 512 along the 100 mm side of the largest view (the front).
        let g = d.repeat_grids(&[front, back, right, top]).unwrap();
        let [Some(gf), Some(gb), Some(gr), Some(gt)] = [&g[0], &g[1], &g[2], &g[3]] else {
            panic!("every view draws something");
        };
        assert_eq!(gf.size(), (512, 307));
        assert_eq!(gr.size(), (102, 307));
        assert_eq!(gt.size(), (512, 102));
        assert_eq!(gr.turned().size(), (307, 102));
        // The back of a block is its front mirrored: each contains the other, so the second
        // member of the pair goes.
        assert!(gf.contains(gb) && gb.contains(gf));
        assert_eq!(contained_member(gf, gb), Some(PairMember::Second));
        assert_eq!(contained_member(gb, gf), Some(PairMember::Second));
        // Grids more than 5 cells apart in size are never tested for containment.
        assert!(!gf.contains(gr) && !gt.contains(&gr.turned()));
        assert_eq!(contained_member(gf, gr), None);
        // A identical pair differs by nothing: below the threshold, the second member goes.
        let (share, only_a, only_b) = EdgeGrid::difference(gf, gb);
        assert!(share < 1e-9 && only_a == 0 && only_b == 0);
        assert_eq!(repeated_member(gf, gb), Some(PairMember::Second));
        // A disc against a plus sign as wide as it: they share only the four tips, so both
        // stay; and neither contains the other.
        let g = d.repeat_grids(&[disc, bars]).unwrap();
        let (gd, gp) = (g[0].as_ref().unwrap(), g[1].as_ref().unwrap());
        assert_eq!(contained_member(gd, gp), None);
        let (share, ..) = EdgeGrid::difference(gd, gp);
        assert!(share >= REPEAT_THRESHOLD_PERCENT, "{share}");
        assert_eq!(repeated_member(gd, gp), None);
        // The disc lies inside the disc-with-plus: the plus adds cells of its own, so the
        // view with fewer cells of its own (the disc) goes, first or second.
        let (mut d2, s2) = drawing(
            StaticModel::new("A")
                .with_body(ModelBody::new(
                    "c",
                    "Disc",
                    TemporaryBRepManager::get()
                        .create_cylinder_or_cone(
                            Point3::new(42.0, 2.0, 0.0),
                            2.0,
                            Point3::new(42.0, 2.0, 1.0),
                            2.0,
                        )
                        .unwrap(),
                ))
                .with_body(ModelBody::new("h", "Bars", bar(4.0, 0.05)))
                .with_body(ModelBody::new("v", "Bars", bar(0.05, 4.0))),
        );
        let plain = base(
            &mut d2,
            s2,
            (100.0, 100.0),
            1.0,
            ViewOrientationTypes::Front,
        );
        let both = base(
            &mut d2,
            s2,
            (300.0, 100.0),
            1.0,
            ViewOrientationTypes::Front,
        );
        d2.set_view_components(plain, Some(vec!["Disc".into()]))
            .unwrap();
        let g = d2.repeat_grids(&[plain, both]).unwrap();
        let (ga, gb) = (g[0].as_ref().unwrap(), g[1].as_ref().unwrap());
        assert_eq!(contained_member(ga, gb), Some(PairMember::First));
        assert_eq!(contained_member(gb, ga), Some(PairMember::Second));
    }

    /// Takes the border and the title block off a sheet.
    fn empty_sheet(d: &mut Drawing, s: SheetId) {
        let sh = d.sheet_mut(s).unwrap();
        sh.bordered = false;
        sh.title_block = String::new();
    }

    /// The padded box of every view of a sheet.
    fn group_box(d: &Drawing, s: SheetId) -> Rect {
        let views: Vec<ViewId> = d
            .sheet(s)
            .unwrap()
            .content
            .views
            .iter()
            .map(View::id)
            .collect();
        union(&d.padded_boxes(s, 1.0, &views).unwrap()).unwrap()
    }

    #[test]
    fn nesting_finds_the_nearest_place_to_the_centre_or_stays() {
        let target = NestTargetTypes::MiddleCenter;
        // A3: 512 cells of 420/512 mm along the paper, 362 up it.
        let (mut d, s) = block_drawing(2.0, 1.0, 1.0);
        let grid = d.nest_grid(s, &[]).unwrap().unwrap();
        assert_eq!((grid.nx, grid.ny), (512, 362));
        assert!((grid.cell - 420.0 / 512.0).abs() < 1e-12);
        // A small view over the title block moves to the middle of the paper, to within a
        // cell, clear of the title block.
        let v = base(&mut d, s, (300.0, 40.0), 1.0, ViewOrientationTypes::Front);
        assert!(d.sheet_views_fit(s).unwrap());
        assert!(d.nest_sheet_views(s, target).unwrap());
        let (lo, hi) = group_box(&d, s);
        let c = lo.midpoint(hi);
        assert!(
            (c - Point2::new(210.0, 148.5)).length() < 2.0 * grid.cell,
            "{c:?}"
        );
        let (_, occupied) = d.sheet_free_space(s).unwrap();
        let tb = occupied[0];
        assert!(hi.x <= tb.0.x || lo.y >= tb.1.y);
        // A group with no place anywhere stays where it is, for every target.
        let (mut d, s) = block_drawing(50.0, 40.0, 1.0);
        let v2 = base(&mut d, s, (100.0, 100.0), 1.0, ViewOrientationTypes::Front);
        for t in [
            target,
            NestTargetTypes::UpperLeft,
            NestTargetTypes::LowerRight,
        ] {
            assert!(!d.nest_sheet_views(s, t).unwrap());
            assert!(close(
                d.view(v2).unwrap().center_mm(),
                Point2::new(100.0, 100.0)
            ));
        }
        assert!(!d.sheet_views_fit(s).unwrap());
        let _ = v;
    }

    #[test]
    fn corner_targets_take_the_first_anchor_of_their_scan() {
        // An empty A3 sheet and a group exactly 10 x 10 cells: toward the upper-left corner
        // its lower-left cell goes to the highest row whose window of 10 more cells up the
        // column stays off the last row, then the leftmost column.
        let (mut d, s) = block_drawing(1.0, 1.0, 1.0);
        empty_sheet(&mut d, s);
        let pad = crate::render::Painter::new(&d).text_height();
        let cell = 420.0 / 512.0;
        let side_cm = (10.0 * cell - 2.0 * pad - 0.01) / 10.0;
        let (mut d, s) = block_drawing(side_cm, side_cm, 1.0);
        empty_sheet(&mut d, s);
        base(&mut d, s, (200.0, 100.0), 1.0, ViewOrientationTypes::Front);
        let grid = d.nest_grid(s, &[]).unwrap().unwrap();
        let (lo, hi) = group_box(&d, s);
        assert_eq!(grid.span(&(lo, hi)), (10, 10));
        assert!(d.nest_sheet_views(s, NestTargetTypes::UpperLeft).unwrap());
        let (lo, _) = group_box(&d, s);
        assert!(
            close(lo, Point2::new(0.0, (362 - 2 - 10) as f64 * cell)),
            "{lo:?}"
        );
        // Toward the lower-right corner: the bottom row, the rightmost column whose window of
        // 10 more cells along the row stays off the last column.
        assert!(d.nest_sheet_views(s, NestTargetTypes::LowerRight).unwrap());
        let (lo, _) = group_box(&d, s);
        assert!(
            close(lo, Point2::new((512 - 2 - 10) as f64 * cell, 0.0)),
            "{lo:?}"
        );
    }

    #[test]
    fn sheet_items_occupy_only_the_cells_they_draw() {
        // A text occupies the outline of its box and a cross through it, nothing inside.
        let (mut d, s) = block_drawing(1.0, 1.0, 1.0);
        empty_sheet(&mut d, s);
        let mut input = d.create_text_input();
        input.text_value.append_text("WWWWWW");
        input.text_style.set_height(40.0).unwrap();
        input.placement_point = Some(DrawingPoint::create(Point2::new(60.0, 200.0)));
        d.add_text(s, &input).unwrap();
        let grid = d.nest_grid(s, &[]).unwrap().unwrap();
        let items = d.render_sheet_items(s).unwrap();
        let Some(crate::render::Primitive::Text {
            position,
            height,
            text,
            font,
            bold,
            italic,
            anchor,
            ..
        }) = items
            .primitives()
            .find(|p| matches!(p, crate::render::Primitive::Text { .. }))
        else {
            panic!("the text is drawn");
        };
        assert_eq!(*anchor, crate::render::TextAnchor::Left);
        let w = crate::render::text_width_mm(font, *bold, *italic, text, *height);
        let at = |fx: f64, fy: f64| {
            let (i, j) = grid
                .index(*position + Vector2::new(fx * w, fy * height))
                .unwrap();
            grid.is_used(i, j)
        };
        assert!(at(0.5, 0.0) && at(0.0, 0.5) && at(0.5, 0.5) && at(0.25, 0.5) && at(0.5, 0.25));
        assert!(!at(0.25, 0.25) && !at(0.75, 0.75) && !at(0.25, 0.75) && !at(0.75, 0.25));
        // A group smaller than half the box in each direction still finds no room inside it.
        let pad = crate::render::Painter::new(&d).text_height();
        let gw = (w / 2.0 - 2.0 * pad) * 0.9;
        let gh = (height / 2.0 - 2.0 * pad) * 0.9;
        let (mut d2, s2) = block_drawing(gw / 10.0, gh / 10.0, 1.0);
        empty_sheet(&mut d2, s2);
        d2.add_text(s2, &input).unwrap();
        base(&mut d2, s2, (30.0, 30.0), 1.0, ViewOrientationTypes::Front);
        assert!(d2.nest_sheet_views(s2, NestTargetTypes::UpperLeft).unwrap());
        let (lo, hi) = group_box(&d2, s2);
        let (blo, bhi) = (*position, *position + Vector2::new(w, *height));
        let inside = lo.x >= blo.x && hi.x <= bhi.x && lo.y >= blo.y && hi.y <= bhi.y;
        assert!(!inside, "{lo:?} {hi:?}");
        // An image covering half the sheet takes no cells: a view nests over it at the centre.
        let (mut d, s) = block_drawing(4.0, 3.0, 1.0);
        empty_sheet(&mut d, s);
        d.sheet_mut(s)
            .unwrap()
            .content
            .images
            .push(crate::image::SheetImage {
                data: std::sync::Arc::new(crate::image::tests::tiny_png()),
                origin: Point2::new(105.0, 0.0),
                u: Vector2::new(210.0, 0.0),
                v: Vector2::new(0.0, 297.0),
                file_name: "half.png".into(),
            });
        let v = base(&mut d, s, (30.0, 30.0), 1.0, ViewOrientationTypes::Front);
        assert!(
            d.nest_sheet_views(s, NestTargetTypes::MiddleCenter)
                .unwrap()
        );
        let c = d.view(v).unwrap().center_mm();
        assert!((c - Point2::new(210.0, 148.5)).length() < 2.0, "{c:?}");
    }

    #[test]
    fn placed_views_fill_their_row_and_column_spans() {
        // An L of a 60 x 10 mm foot and a 10 x 40 mm upright: the foot and the upright are
        // filled, the notch between them stays free.
        let bx = |x: f64, y: f64, l: f64, w: f64| {
            let b = cw_brep::OrientedBoundingBox3D::create(
                Point3::new(x + l / 2.0, y + w / 2.0, 2.0),
                cw_math::Vector3::X,
                cw_math::Vector3::Y,
                l,
                w,
                4.0,
            )
            .unwrap();
            TemporaryBRepManager::get().create_box(&b).unwrap()
        };
        let (mut d, s) = drawing(
            StaticModel::new("L")
                .with_body(ModelBody::new("f", "L", bx(0.0, 0.0, 6.0, 1.0)))
                .with_body(ModelBody::new("u", "L", bx(0.0, 1.0, 1.0, 4.0))),
        );
        let v = base(&mut d, s, (200.0, 150.0), 1.0, ViewOrientationTypes::Front);
        let (lo, _) = d.view(v).unwrap().extent_mm().unwrap();
        let mut grid = NestGrid::new(&d.printable_area(s).unwrap()).unwrap();
        grid.mark_view(d.view(v).unwrap());
        let used = |x: f64, y: f64| {
            let (i, j) = grid.index(lo + Vector2::new(x, y)).unwrap();
            grid.is_used(i, j)
        };
        assert!(used(30.0, 5.0) && used(5.0, 30.0));
        assert!(!used(35.0, 30.0) && !used(55.0, 45.0));
    }

    #[test]
    fn a_moving_views_dimensions_block_its_old_place() {
        // A dimensioned view at the paper centre of an empty sheet: its dimensions are sheet
        // items, so the next nest sees them where they are and the view moves off its place.
        let (mut d, s) = block_drawing(6.0, 4.0, 1.0);
        empty_sheet(&mut d, s);
        let v = base(&mut d, s, (210.0, 148.5), 1.0, ViewOrientationTypes::Front);
        let mut input = d.create_auto_dimension_input(s).unwrap();
        input.set_view(Some(v)).unwrap();
        d.auto_dimension(s, Some(&input)).unwrap();
        assert!(d.dimension_count(s).unwrap() > 0);
        let (lo, hi) = d.view(v).unwrap().extent_mm().unwrap();
        let grid = d.nest_grid(s, &[]).unwrap().unwrap();
        let outside_used = (0..grid.ny).any(|j| {
            (0..grid.nx).any(|i| {
                let p = grid.corner(i, j);
                grid.is_used(i, j)
                    && (p.x < lo.x - 1.0 || p.x > hi.x || p.y < lo.y - 1.0 || p.y > hi.y)
            })
        });
        assert!(outside_used);
        // The view itself takes no cells while it moves.
        let (i, j) = grid.index(lo.midpoint(hi)).unwrap();
        assert!(!grid.is_used(i, j));
        assert!(
            d.nest_sheet_views(s, NestTargetTypes::MiddleCenter)
                .unwrap()
        );
        assert!(!close(
            d.view(v).unwrap().center_mm(),
            Point2::new(210.0, 148.5)
        ));
    }

    #[test]
    fn the_scale_steps_along_the_list_to_the_largest_that_fits() {
        // 2 x 1 cm: 10:1 gives a 200 x 100 view that fits; 20:1 would be 400 mm wide.
        let (mut d, s) = block_drawing(2.0, 1.0, 1.0);
        let v = base(&mut d, s, (100.0, 100.0), 1.0, ViewOrientationTypes::Front);
        assert_eq!(
            d.sheet_scale_list(s).unwrap(),
            crate::view::ISO_SCALES.to_vec()
        );
        assert!(
            d.auto_scale_sheet_views(s, ViewFitTypes::ScaleDown)
                .unwrap()
        );
        assert!((d.view(v).unwrap().effective_scale() - 10.0).abs() < 1e-12);
        assert!(d.sheet_views_fit(s).unwrap());
        assert!(!d.group_fits(s, 2.0).unwrap());
        // 60 x 40 cm at 1:1 does not fit; scaling down stops at the first list scale that
        // fits (1:2, a 300 x 200 view).
        let (mut d, s) = block_drawing(60.0, 40.0, 1.0);
        let v = base(&mut d, s, (200.0, 150.0), 1.0, ViewOrientationTypes::Front);
        assert!(!d.auto_scale_sheet_views(s, ViewFitTypes::None).unwrap());
        assert!((d.view(v).unwrap().effective_scale() - 1.0).abs() < 1e-12);
        assert!(
            d.auto_scale_sheet_views(s, ViewFitTypes::ScaleDown)
                .unwrap()
        );
        assert!((d.view(v).unwrap().effective_scale() - 0.5).abs() < 1e-12);
        assert!(d.sheet_views_fit(s).unwrap());
        // Moving to a bigger sheet keeps the scale: A2 is too small, A1 holds the view.
        let (mut d, s) = block_drawing(60.0, 40.0, 1.0);
        let v = base(&mut d, s, (200.0, 150.0), 1.0, ViewOrientationTypes::Front);
        assert!(
            d.auto_scale_sheet_views(s, ViewFitTypes::MoveToBiggerSheet)
                .unwrap()
        );
        assert_eq!(d.sheet(s).unwrap().sheet_size(), SheetSizes::A1Iso);
        assert!((d.view(v).unwrap().effective_scale() - 1.0).abs() < 1e-12);
        assert!(d.sheet_views_fit(s).unwrap());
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
    fn projections_go_two_sizes_away_and_repeats_are_removed() {
        let metric = KEEP_TOP | KEEP_RIGHT;
        let imperial = KEEP_LEFT | KEEP_BOTTOM;
        // A 10 x 6 x 2 block, front on the 10 x 6 face, drawn 50 x 30 mm. The back repeats the
        // front; the side views are too far from the front's size to be tested against it;
        // right and left repeat each other, as do top and bottom; a side view turned a
        // quarter turn is not the size of a top view. Metric keeps right and top.
        let (mut d, s) = block_drawing(10.0, 6.0, 2.0);
        let v = base(&mut d, s, (150.0, 140.0), 0.5, ViewOrientationTypes::Front);
        let p = d.add_projections(s, v, metric).unwrap();
        assert!(p.left.is_none() && p.bottom.is_none() && p.back.is_none() && !p.swapped);
        let at = |d: &Drawing, v: Option<ViewId>| d.view(v.unwrap()).unwrap().center_mm();
        assert!(close(at(&d, p.right), Point2::new(250.0, 140.0)));
        assert!(close(at(&d, p.top), Point2::new(150.0, 200.0)));
        assert_eq!(d.view_count(s).unwrap(), 3);
        // Inch: the back goes and the left bit is set, so left is tested first and right
        // (the second member) goes; bottom first, top goes.
        let (mut d, s) = block_drawing(10.0, 6.0, 2.0);
        let v = base(&mut d, s, (150.0, 140.0), 0.5, ViewOrientationTypes::Front);
        let p = d.add_projections(s, v, imperial).unwrap();
        assert!(p.right.is_none() && p.top.is_none() && p.back.is_none());
        assert!(close(at(&d, p.left), Point2::new(50.0, 140.0)));
        assert!(close(at(&d, p.bottom), Point2::new(150.0, 80.0)));
        assert_eq!(d.view_count(s).unwrap(), 3);
        // A cube: every projection lies inside the front, which stays alone.
        for kept in [metric, imperial] {
            let (mut d, s) = block_drawing(4.0, 4.0, 4.0);
            let v = base(&mut d, s, (150.0, 140.0), 1.0, ViewOrientationTypes::Front);
            let p = d.add_projections(s, v, kept).unwrap();
            assert!(p.kept().is_empty());
            assert_eq!(d.view_count(s).unwrap(), 1);
        }
        // Near the paper's right edge the right view is moved in until the base view's half
        // width touches the edge.
        let (mut d, s) = block_drawing(10.0, 6.0, 2.0);
        let v = base(&mut d, s, (350.0, 140.0), 0.5, ViewOrientationTypes::Front);
        let p = d.add_projections(s, v, metric).unwrap();
        assert!(close(at(&d, p.right), Point2::new(395.0, 140.0)));
    }

    #[test]
    fn a_front_whose_back_shows_more_is_turned_around() {
        // A 6 x 4 x 1 plate with ribs on its back face only: from the front they are hidden,
        // so the front lies inside the back and loses; the base view is turned to look from
        // behind and the step runs again, where the old front, now the back, goes.
        let bx = |x: f64, y: f64, z: f64, l: f64, w: f64, h: f64| {
            let b = cw_brep::OrientedBoundingBox3D::create(
                Point3::new(x + l / 2.0, y + w / 2.0, z + h / 2.0),
                cw_math::Vector3::X,
                cw_math::Vector3::Y,
                l,
                w,
                h,
            )
            .unwrap();
            TemporaryBRepManager::get().create_box(&b).unwrap()
        };
        let ribbed = || {
            let mut model = StaticModel::new("R").with_body(ModelBody::new(
                "p",
                "R",
                bx(0.0, 0.0, 0.0, 6.0, 4.0, 1.0),
            ));
            for k in 0..4 {
                model = model.with_body(ModelBody::new(
                    format!("r{k}"),
                    "R",
                    bx(0.5 + 1.4 * f64::from(k), 0.5, -0.5, 0.3, 3.0, 0.5),
                ));
            }
            model
        };
        let (mut d, s) = drawing(ribbed());
        let v = base(&mut d, s, (150.0, 140.0), 1.0, ViewOrientationTypes::Front);
        let front_eye = d.view(v).unwrap().frame().z;
        let p = d.add_projections(s, v, KEEP_TOP | KEEP_RIGHT).unwrap();
        assert!(p.swapped);
        assert!(p.back.is_none());
        let view = d.view(v).unwrap();
        assert_eq!(view.orientation, ViewOrientationTypes::Back);
        assert!((view.frame().z + front_eye).length() < 1e-12);
        // Only the projections of the second pass are on the sheet.
        assert_eq!(d.view_count(s).unwrap(), 1 + p.kept().len());
        // The same views as a fresh run looking from behind.
        let (mut fresh, fs) = drawing(ribbed());
        let fv = base(
            &mut fresh,
            fs,
            (150.0, 140.0),
            1.0,
            ViewOrientationTypes::Back,
        );
        let q = fresh
            .add_projections(fs, fv, KEEP_TOP | KEEP_RIGHT)
            .unwrap();
        assert!(!q.swapped);
        assert_eq!(fresh.view_count(fs).unwrap(), d.view_count(s).unwrap());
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
