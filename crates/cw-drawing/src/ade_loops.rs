//! The engine's loop step: a view's edges are drawn onto a cell map, the map is split into
//! its connected loops, and every dimension point is given to the loop it lies on. Each
//! loop is then sorted into a canonical shape, loops of the same outline are grouped, and
//! the symmetry of each loop is recorded.

use cw_math::{Point2, Vector2};

use crate::ade::{CurveShape, DimensionPoint, EngineView, GeometryType, PointRole};
use crate::cellmap::{
    AliveCell, Cell, CellSize, Cellmap, Extents, MapStrategy, Resolution, calculate_resolution,
};
use crate::cellmap_utils::{
    explode_cellmap_into_connected_loops, is_same, is_symmetric, split_into_unique_cellmaps,
};

/// The tolerance points are compared with when a loop's shape is decided.
const SHAPE_TOLERANCE: f64 = 1e-6;

/// The tolerance directions are compared with (parallel or perpendicular).
const VECTOR_TOLERANCE: f64 = 1e-10;

/// The cells a view map keeps: the points sampled along the curves.
pub const LOOP_MASK: u64 = 0x14;

/// The canonical shape of a loop.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CanonicalShapeType {
    /// None of the shapes below.
    #[default]
    Unknown = 0,
    /// A lone point.
    SinglePoint = 1,
    /// A circle.
    Circle = 2,
    /// A rectangle along the sheet axes.
    TwoPointRectangle = 3,
    /// A turned rectangle.
    ThreePointRectangle = 4,
    /// A rectangle with its diagonals.
    CenterRectangle = 5,
    /// A straight slot with a point between its arc centres.
    CenterCenterLinearSlot = 6,
    /// A straight slot of four curves.
    OverallLinearSlot = 7,
    /// A straight slot with a point midway between its arc centres.
    MidpointLinearSlot = 8,
    /// A slot of arcs only.
    CircularSlot = 9,
    /// An elliptical arc.
    Ellipse = 10,
    /// A regular polygon with a point at its centre.
    Polygon = 11,
}

impl CanonicalShapeType {
    /// The shape's name.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            CanonicalShapeType::SinglePoint => "SinglePoint",
            CanonicalShapeType::Circle => "Circle",
            CanonicalShapeType::TwoPointRectangle => "TwoPointRectangle",
            CanonicalShapeType::ThreePointRectangle => "ThreePointRectangle",
            CanonicalShapeType::CenterRectangle => "CenterRectangle",
            CanonicalShapeType::CenterCenterLinearSlot => "CenterCenterLinearSlot",
            CanonicalShapeType::OverallLinearSlot => "OverallLinearSlot",
            CanonicalShapeType::MidpointLinearSlot => "MidpointLinearSlot",
            CanonicalShapeType::CircularSlot => "CircularSlot",
            CanonicalShapeType::Ellipse => "Ellipse",
            CanonicalShapeType::Polygon => "Polygon",
            CanonicalShapeType::Unknown => "Unknown",
        }
    }
}

/// A closed outline of a view with the dimension points on it.
#[derive(Clone, Debug, PartialEq)]
pub struct EngineLoop {
    /// The curves of its points, each once, in the order first met.
    pub curves: Vec<usize>,
    /// Its dimension points (indices into the view's dimension points).
    pub points: Vec<usize>,
    /// Its shape.
    pub shape: CanonicalShapeType,
    /// The point other dimensions of the loop are measured from, once chosen.
    pub datum: Option<usize>,
}

/// What the loop step leaves on a view.
#[derive(Clone, Debug, PartialEq)]
pub struct LoopData {
    /// The cell size the view was mapped with.
    pub resolution: f64,
    /// One map per loop (a lone point that lies on no loop gets a one-cell map).
    pub cellmaps: Vec<Cellmap>,
    /// The loops, one per map.
    pub loops: Vec<EngineLoop>,
    /// Loops with the same outline, as lists of loop indices.
    pub same_loops: Vec<Vec<usize>>,
    /// Each loop's symmetry: bit 0 about a horizontal axis, bit 1 about a vertical axis.
    pub symmetry: Vec<u8>,
}

/// `a < b` does not hold (either is NaN, or `a` is not below `b`).
fn not_less(a: f64, b: f64) -> bool {
    !matches!(a.partial_cmp(&b), Some(std::cmp::Ordering::Less))
}

/// The box around a view's curves. The upper corner starts from the smallest positive
/// number, so a view lying wholly below or left of the origin keeps an upper corner of 0.
#[must_use]
pub fn view_extents(view: &EngineView) -> Extents {
    let mut min = [f64::MAX, f64::MAX];
    let mut max = [f64::MIN_POSITIVE, f64::MIN_POSITIVE];
    for c in &view.curves {
        let (lo, hi) = c.ortho_extents();
        for (i, (l, h)) in [(lo.x, hi.x), (lo.y, hi.y)].into_iter().enumerate() {
            if not_less(min[i], l) {
                min[i] = l;
            }
            if not_less(l, max[i]) {
                max[i] = l;
            }
            if not_less(min[i], h) {
                min[i] = h;
            }
            if not_less(h, max[i]) {
                max[i] = h;
            }
        }
    }
    [min, max]
}

/// The cell size a view is mapped with: its longer side over `size` cells.
#[must_use]
pub fn view_resolution(view: &EngineView, size: CellSize) -> f64 {
    calculate_resolution(&view_extents(view), size)
}

/// Positions from `lo` to `hi` half a cell apart, `hi` always last.
fn half_steps(res: f64, lo: f64, hi: f64) -> Vec<f64> {
    let mut out = vec![lo];
    let mut v = res * 0.5 + lo;
    while v < hi {
        out.push(v);
        v += res * 0.5;
    }
    out.push(hi);
    out
}

fn dedup_adjacent(cells: &mut Vec<AliveCell>) {
    cells.dedup_by(|b, a| a == b);
}

/// Every point of a box half a cell apart, as cells of `value`.
fn box_cells(res: f64, lo: Point2, hi: Point2, value: u64) -> Vec<AliveCell> {
    let xs = half_steps(res, lo.x, hi.x);
    let ys = half_steps(res, lo.y, hi.y);
    let mut all = Vec::new();
    for &x in &xs {
        let mut col: Vec<AliveCell> = ys.iter().map(|&y| AliveCell::new(x, y, value)).collect();
        dedup_adjacent(&mut col);
        all.extend(col);
    }
    all.sort_by(|a, b| {
        if a.less(b) {
            std::cmp::Ordering::Less
        } else if b.less(a) {
            std::cmp::Ordering::Greater
        } else {
            std::cmp::Ordering::Equal
        }
    });
    dedup_adjacent(&mut all);
    all
}

/// The cells one curve marks: its ends (value 2), points sampled along it two per cell
/// length (value 4), the whole box of a line that runs within one cell of an axis, every
/// cell carrying the curve's kind bits.
fn curve_cells(res: f64, curve: &crate::ade::ViewCurve) -> Vec<AliveCell> {
    let mut cells = Vec::new();
    let start = curve.start_point();
    if let Some(s) = start {
        cells.push(AliveCell::new(s.x, s.y, 2));
    }
    let n = (curve.length() / res).ceil() as i32 * 2;
    for p in curve.sample_points(n.max(0) as usize) {
        cells.push(AliveCell::new(p.x, p.y, 4));
    }
    let end = curve.end_point();
    if let Some(e) = end {
        cells.push(AliveCell::new(e.x, e.y, 2));
    }
    dedup_adjacent(&mut cells);
    if let (CurveShape::Line { .. }, Some(s), Some(e)) = (&curve.shape, start, end)
        && ((e.x - s.x).abs() < res || (e.y - s.y).abs() < res)
    {
        let (lo, hi) = curve.ortho_extents();
        cells.extend(box_cells(res, lo, hi, 4));
    }
    let bits = Cell(curve.cell_bits());
    for c in &mut cells {
        c.cell.0 |= bits.0;
    }
    cells
}

/// The cell map of a view's curves, none for a view without cells.
#[must_use]
pub fn view_cellmap(res: Resolution, view: &EngineView) -> Option<Cellmap> {
    let mut alive = Vec::new();
    for c in &view.curves {
        alive.extend(curve_cells(res.value, c));
    }
    if alive.is_empty() {
        return None;
    }
    Some(Cellmap::from_alive_cells(res, &alive, false))
}

/// The cell map of a view's curves keeping only the bits of `mask`.
#[must_use]
pub fn masked_view_cellmap(res: Resolution, view: &EngineView, mask: Cell) -> Option<Cellmap> {
    let mut map = view_cellmap(res, view)?;
    map.run_mask(mask);
    Some(map)
}

/// Whether a sheet point falls on a filled cell of the map or next to one. A point one cell
/// outside the low edge, or on the high edge, counts as the edge cell.
#[must_use]
pub fn point_lies_in_cellmap(map: &Cellmap, x: f64, y: f64, res: f64) -> bool {
    let col = (x / res).round() as i32 - map.min_x_loc();
    let row = (y / res).round() as i32 - map.min_y_loc();
    let col = if col == -1 { 0 } else { col };
    let row = if row == -1 { 0 } else { row };
    let (cols, rows) = (map.cols() as i32, map.rows() as i32);
    let col = if col == cols { cols - 1 } else { col };
    let row = if row == rows { rows - 1 } else { row };
    if col < 0 || row < 0 || cols <= col || rows <= row {
        return false;
    }
    if map.get_cell(row as u32, col as u32).any() {
        return true;
    }
    map.get_adjecent_cells(row as u32, col as u32, 1)
        .iter()
        .any(|&i| map.cells()[i].any())
}

/// The curves of a dimension point, one per sheet point, in point order.
#[must_use]
pub fn point_edges(view: &EngineView, point: &DimensionPoint) -> Vec<usize> {
    point.points.iter().map(|&i| view.points[i].curve).collect()
}

/// Whether a dimension point lies on the loop mapped by `map`: a point without curves never
/// does; the point tested is the dimension point, or the start of its first curve when that
/// curve is circular.
#[must_use]
pub fn dimension_point_lies_in_cellmap(
    map: &Cellmap,
    view: &EngineView,
    point: &DimensionPoint,
    res: f64,
) -> bool {
    let edges = point_edges(view, point);
    let Some(&first) = edges.first() else {
        return false;
    };
    let mut p = Point2::new(point.position[0], point.position[1]);
    if let CurveShape::CircArc { start, .. } = view.curves[first].shape {
        p = start;
    }
    point_lies_in_cellmap(map, p.x, p.y, res)
}

/// The curves a sheet point belongs to: a drawing view's point carries only the edge it
/// was made from.
fn view_point_curves(view: &EngineView, point: usize) -> Vec<usize> {
    vec![view.points[point].curve]
}

fn start_view_point(view: &EngineView, curve: usize) -> Option<usize> {
    view.points
        .iter()
        .position(|p| p.curve == curve && p.role == PointRole::Start)
}

fn end_view_point(view: &EngineView, curve: usize) -> Option<usize> {
    view.points
        .iter()
        .position(|p| p.curve == curve && p.role == PointRole::End)
}

fn pos2(p: &[f64; 3]) -> Point2 {
    Point2::new(p[0], p[1])
}

fn same_point(a: &[f64; 3], b: &[f64; 3], tol: f64) -> bool {
    let d = ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
    d <= tol
}

fn perpendicular(a: Vector2, b: Vector2) -> bool {
    let (la, lb) = (a.length(), b.length());
    la > 0.0 && lb > 0.0 && ((a.x * b.x + a.y * b.y) / (la * lb)).abs() <= VECTOR_TOLERANCE
}

fn parallel(a: Vector2, b: Vector2) -> bool {
    let (la, lb) = (a.length(), b.length());
    la > 0.0 && lb > 0.0 && ((a.x * b.y - a.y * b.x) / (la * lb)).abs() <= VECTOR_TOLERANCE
}

impl EngineLoop {
    /// The loop of the given dimension points with its shape decided.
    #[must_use]
    pub fn new(view: &EngineView, dims: &[DimensionPoint], points: Vec<usize>) -> EngineLoop {
        let mut curves: Vec<usize> = Vec::new();
        for &p in &points {
            for c in point_edges(view, &dims[p]) {
                if !curves.contains(&c) {
                    curves.push(c);
                }
            }
        }
        let mut lp = EngineLoop {
            curves,
            points,
            shape: CanonicalShapeType::Unknown,
            datum: None,
        };
        lp.compute_loop_shape(view, dims);
        lp
    }

    /// Whether the loop is a lone point.
    #[must_use]
    pub fn is_standalone_point_loop(&self) -> bool {
        self.curves.is_empty() && self.points.len() == 1
    }

    fn compute_loop_shape(&mut self, view: &EngineView, dims: &[DimensionPoint]) {
        if self.points.len() == 1 && self.curves.is_empty() {
            self.shape = CanonicalShapeType::SinglePoint;
        }
        if self.points.len() == 1 && self.curves.len() == 1 {
            match view.curves[self.curves[0]].geometry_type() {
                GeometryType::CircArc => self.shape = CanonicalShapeType::Circle,
                GeometryType::EllipticalArc => self.shape = CanonicalShapeType::Ellipse,
                _ => {}
            }
            return;
        }
        if self.is_rectangle(view, dims) {
            if self.points.len() == 4 && self.curves.len() == 6 {
                self.shape = CanonicalShapeType::CenterRectangle;
                return;
            }
            let Some(&c0) = self.curves.first() else {
                return;
            };
            self.shape = match view.curves[c0].line_direction() {
                Some(d)
                    if parallel(d, Vector2::new(1.0, 0.0))
                        || parallel(d, Vector2::new(0.0, 1.0)) =>
                {
                    CanonicalShapeType::TwoPointRectangle
                }
                _ => CanonicalShapeType::ThreePointRectangle,
            };
            return;
        }
        if self.is_slot(view, dims) {
            if self
                .curves
                .iter()
                .all(|&c| view.curves[c].geometry_type() == GeometryType::CircArc)
            {
                self.shape = CanonicalShapeType::CircularSlot;
                return;
            }
            if self.curves.len() == 4 {
                self.shape = CanonicalShapeType::OverallLinearSlot;
                return;
            }
            let centres: Vec<Point2> = self
                .curves
                .iter()
                .filter_map(|&c| match view.curves[c].shape {
                    CurveShape::CircArc { center, .. } => Some(center),
                    _ => None,
                })
                .collect();
            if centres.len() == 2 {
                let mid = [
                    (centres[0].x + centres[1].x) * 0.5,
                    (centres[0].y + centres[1].y) * 0.5,
                    0.0,
                ];
                let on_view = view.points.iter().any(|p| {
                    same_point(&[p.position[0], p.position[1], 0.0], &mid, SHAPE_TOLERANCE)
                });
                self.shape = if on_view {
                    CanonicalShapeType::MidpointLinearSlot
                } else {
                    CanonicalShapeType::CenterCenterLinearSlot
                };
            }
            return;
        }
        self.shape = if self.is_polygon(view, dims) {
            CanonicalShapeType::Polygon
        } else {
            CanonicalShapeType::Unknown
        };
    }

    /// Four points, three of them corners where two (or, with a diagonal, some two of
    /// three) straight curves meet square.
    fn is_rectangle(&self, view: &EngineView, dims: &[DimensionPoint]) -> bool {
        if self.points.len() != 4 {
            return false;
        }
        let mut corners = 0;
        for &p in &self.points {
            let edges = point_edges(view, &dims[p]);
            let dirs: Option<Vec<Vector2>> = match edges.len() {
                2 => edges[..2]
                    .iter()
                    .map(|&c| view.curves[c].line_direction())
                    .collect(),
                3 => edges[..3]
                    .iter()
                    .map(|&c| view.curves[c].line_direction())
                    .collect(),
                _ => Some(Vec::new()),
            };
            let Some(d) = dirs else {
                return false;
            };
            match d.len() {
                2 if perpendicular(d[0], d[1]) => corners += 1,
                3 if perpendicular(d[0], d[1])
                    || perpendicular(d[0], d[2])
                    || perpendicular(d[1], d[2]) =>
                {
                    corners += 1
                }
                _ => {}
            }
            if corners == 3 {
                return true;
            }
        }
        false
    }

    /// A slot: walking from a corner point along curves of two per point, four points of
    /// lines and open arcs that meet smoothly, at least two of the arcs half circles.
    fn is_slot(&self, view: &EngineView, dims: &[DimensionPoint]) -> bool {
        if self.points.is_empty() || self.curves.len().wrapping_sub(4) > 1 {
            return false;
        }
        let Some(mut at) = self.walk_start(view, dims) else {
            return false;
        };
        let mut half_circles = 0;
        let mut visited: Vec<usize> = Vec::new();
        let mut prev: Option<usize> = None;
        while visited.len() != 4 {
            let curves = view_point_curves(view, at);
            if curves.len() != 2 {
                return false;
            }
            let (p, next) = match prev {
                None => (curves[0], curves[1]),
                Some(p) if p == curves[0] => (p, curves[1]),
                Some(p) => (p, curves[0]),
            };
            let (pc, nc) = (&view.curves[p], &view.curves[next]);
            for c in [pc, nc] {
                let t = c.geometry_type();
                if (t != GeometryType::Line && t != GeometryType::CircArc) || c.is_closed() {
                    return false;
                }
            }
            if let CurveShape::CircArc {
                center, start, end, ..
            } = pc.shape
            {
                let (a, b) = (start - center, end - center);
                let (la, lb) = (a.length(), b.length());
                if la > 0.0
                    && lb > 0.0
                    && ((a.x * b.x + a.y * b.y) / (la * lb) - -1.0).abs() <= 1e-6
                {
                    half_circles += 1;
                }
            }
            let here = pos2(&view.points[at].position);
            let (Some(t1), Some(t2)) = (pc.tangent_at(here), pc.tangent_at(here)) else {
                return false;
            };
            if !parallel(t1, t2) {
                return false;
            }
            visited.push(at);
            let next_at = if start_view_point(view, next) == Some(at) {
                end_view_point(view, next)
            } else {
                start_view_point(view, next)
            };
            let Some(n) = next_at else {
                return false;
            };
            at = n;
            prev = Some(next);
        }
        half_circles > 1
    }

    /// The last point of the loop all of whose sheet points are ends of each of its
    /// curves that has both ends.
    fn walk_start(&self, view: &EngineView, dims: &[DimensionPoint]) -> Option<usize> {
        let mut found = None;
        for &p in &self.points {
            let dp = &dims[p];
            let mut ok = false;
            let mut rejected = false;
            for c in point_edges(view, dp) {
                let (Some(s), Some(e)) = (start_view_point(view, c), end_view_point(view, c))
                else {
                    continue;
                };
                let (sp, ep) = (view.points[s].position, view.points[e].position);
                for &q in &dp.points {
                    let qp = view.points[q].position;
                    if !same_point(&qp, &sp, SHAPE_TOLERANCE)
                        && !same_point(&qp, &ep, SHAPE_TOLERANCE)
                    {
                        rejected = true;
                        break;
                    }
                }
                if rejected {
                    break;
                }
                ok = true;
            }
            if !rejected && ok {
                found = dp.points.first().copied();
            }
        }
        found
    }

    /// A regular polygon: three or more curves whose ends lie equally far apart, the points all as
    /// far from their centroid, and a view point at the centroid.
    fn is_polygon(&self, view: &EngineView, dims: &[DimensionPoint]) -> bool {
        if self.curves.len() <= 2 {
            return false;
        }
        let side = |c: usize| -> Option<f64> {
            let (s, e) = (start_view_point(view, c)?, end_view_point(view, c)?);
            let (a, b) = (view.points[s].position, view.points[e].position);
            Some(((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt())
        };
        let Some(first) = side(self.curves[0]) else {
            return false;
        };
        for &c in &self.curves[1..] {
            match side(c) {
                Some(l) if (first - l).abs() <= SHAPE_TOLERANCE => {}
                _ => return false,
            }
        }
        if self.points.is_empty() {
            return false;
        }
        let n = self.points.len() as f64;
        let mut c = [0.0; 3];
        for &p in &self.points {
            for i in 0..3 {
                c[i] += dims[p].position[i];
            }
        }
        for v in &mut c {
            *v /= n;
        }
        if !view
            .points
            .iter()
            .any(|p| same_point(&p.position, &c, SHAPE_TOLERANCE))
        {
            return false;
        }
        let dist = |p: &[f64; 3]| {
            ((p[0] - c[0]).powi(2) + (p[1] - c[1]).powi(2) + (p[2] - c[2]).powi(2)).sqrt()
        };
        let d0 = dist(&dims[self.points[0]].position);
        self.points[1..]
            .iter()
            .all(|&p| (dist(&dims[p].position) - d0).abs() <= SHAPE_TOLERANCE)
    }
}

/// The loop step on one view: map the curves, split the map into loops, give each dimension
/// point to the first loop it lies on (a point without curves becomes a loop of its own),
/// then group loops of the same outline and record each loop's symmetry.
#[must_use]
pub fn generate_loops(view: &EngineView, dims: &[DimensionPoint]) -> LoopData {
    let resolution = view_resolution(view, CellSize::Optimal);
    let res = Resolution::new(resolution, MapStrategy::Round, 0);
    let mut cellmaps: Vec<Cellmap> = masked_view_cellmap(res, view, Cell(LOOP_MASK))
        .and_then(|m| explode_cellmap_into_connected_loops(&m).ok())
        .and_then(|m| split_into_unique_cellmaps(&m).ok())
        .unwrap_or_default();
    let mut groups: Vec<Vec<usize>> = vec![Vec::new(); cellmaps.len()];
    for (pi, dp) in dims.iter().enumerate() {
        if let Some(k) = (0..groups.len())
            .find(|&k| dimension_point_lies_in_cellmap(&cellmaps[k], view, dp, resolution))
        {
            groups[k].push(pi);
            continue;
        }
        if point_edges(view, dp).is_empty() {
            groups.push(vec![pi]);
            let cell = AliveCell::new(dp.position[0], dp.position[1], 4);
            cellmaps.push(Cellmap::from_alive_cells(res, &[cell], false));
        }
    }
    let loops: Vec<EngineLoop> = groups
        .into_iter()
        .map(|g| EngineLoop::new(view, dims, g))
        .collect();
    let same_loops = same_loop_groups(&cellmaps);
    let symmetry = cellmaps
        .iter()
        .map(|m| is_symmetric(m, false).map(|(s, _)| s).unwrap_or(0))
        .collect();
    LoopData {
        resolution,
        cellmaps,
        loops,
        same_loops,
        symmetry,
    }
}

/// Groups maps of the same outline: each map in turn takes every map still ungrouped that
/// matches it (itself included while ungrouped).
#[must_use]
pub fn same_loop_groups(maps: &[Cellmap]) -> Vec<Vec<usize>> {
    let mut remaining: Vec<usize> = (0..maps.len()).collect();
    let mut out = Vec::new();
    for a in maps {
        let mut list = Vec::new();
        remaining.retain(|&i| {
            if is_same(a, &maps[i], false).unwrap_or(false) {
                list.push(i);
                false
            } else {
                true
            }
        });
        if !list.is_empty() {
            out.push(list);
        }
        if remaining.is_empty() {
            break;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::{dimension_points, engine_view};
    use crate::drawing::Drawing;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;

    fn loops_of(bodies: Vec<cw_brep::BRepBody>) -> LoopData {
        let mut model = StaticModel::new("Part");
        for (i, body) in bodies.into_iter().enumerate() {
            model = model.with_body(ModelBody::new(format!("b{i}"), "c", body));
        }
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 160.0)));
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        let ev = engine_view(&d, v).unwrap().unwrap();
        let dims = dimension_points(&ev);
        generate_loops(&ev, &dims)
    }

    #[test]
    fn a_block_seen_from_the_front_is_one_symmetric_rectangle() {
        let data = loops_of(vec![crate::test_support::block(10.0, 6.0, 2.0)]);
        assert!((data.resolution - 100.0 / 512.0).abs() < 1e-9);
        assert_eq!(data.loops.len(), 1);
        assert_eq!(data.loops[0].points.len(), 4);
        assert_eq!(data.loops[0].curves.len(), 4);
        assert_eq!(data.loops[0].shape, CanonicalShapeType::TwoPointRectangle);
        assert_eq!(data.same_loops, vec![vec![0]]);
        assert_eq!(data.symmetry, vec![3]);
    }

    #[test]
    fn a_boss_circle_is_its_own_circle_loop() {
        let data = loops_of(crate::test_support::block_and_boss(10.0, 6.0, 2.0, 1.0));
        let shapes: Vec<CanonicalShapeType> = data.loops.iter().map(|l| l.shape).collect();
        assert!(
            shapes.contains(&CanonicalShapeType::TwoPointRectangle),
            "{shapes:?}"
        );
        assert!(shapes.contains(&CanonicalShapeType::Circle), "{shapes:?}");
        assert_eq!(data.loops.len(), data.cellmaps.len());
        assert_eq!(data.loops.len(), data.symmetry.len());
    }
}
