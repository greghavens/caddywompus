//! The automatic dimensioning engine: the view model it works on, built from a drawing view,
//! and the steps that run on it.
//!
//! A view hands the engine every model edge it shows, whole and placed on the sheet: lines and
//! circular arcs as such (by the shape they take on the sheet) and every other edge as a general
//! curve, each with the sheet points that can carry a dimension. The views projected from it
//! come along as child views.

use cw_math::{Point2, Vector3};

use crate::drawing::Drawing;
use crate::drawing::ViewId;
use crate::enums::{ViewOrientationTypes, ViewTypes};
use crate::error::DrawingResult;
use crate::geometry2d::ViewGeometry;
use crate::projection::{CurveOrigin, EdgeCurve3};

/// The tolerance the engine compares sheet points with.
pub const POINT_TOLERANCE: f64 = 1e-6;

/// The tolerance two view directions are perpendicular or parallel within.
const DIRECTION_TOLERANCE: f64 = 1e-10;

/// Where on its curve a sheet point lies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PointRole {
    /// The start of the curve.
    Start,
    /// The end of the curve.
    End,
    /// The centre of a circular arc.
    Center,
}

/// A sheet point of an edge that can carry a dimension.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewPoint {
    /// Position on the sheet (paper millimetres; `z` toward the viewer).
    pub position: [f64; 3],
    /// The curve the point belongs to (index into [`EngineView::curves`]).
    pub curve: usize,
    /// Where on the curve.
    pub role: PointRole,
    /// The model vertex at a start or end point (raw index), none for a centre.
    pub vertex: Option<u32>,
}

/// The shape an edge takes on the sheet.
#[derive(Clone, Debug, PartialEq)]
pub enum CurveShape {
    /// A straight segment.
    Line {
        /// Start point.
        start: Point2,
        /// End point.
        end: Point2,
    },
    /// A circular arc or a full circle.
    CircArc {
        /// Centre.
        center: Point2,
        /// Radius.
        radius: f64,
        /// Start point.
        start: Point2,
        /// End point.
        end: Point2,
        /// A full circle.
        closed: bool,
    },
    /// Any other curve.
    General(ViewGeometry),
}

/// One model edge as the engine sees it.
#[derive(Clone, Debug, PartialEq)]
pub struct ViewCurve {
    /// The source: a model edge or the silhouette of a face.
    pub origin: CurveOrigin,
    /// Its shape on the sheet.
    pub shape: CurveShape,
    /// The whole edge in 3D, placed on the sheet.
    pub model: EdgeCurve3,
    /// At least one piece of the edge is visible.
    pub visible: bool,
    /// The centre point of an arc (kept with the arc; in the view's point list only for a
    /// full circle).
    pub center: Option<ViewPoint>,
    /// The hole or thread feature the edge belongs to.
    pub feature: Option<CurveFeature>,
}

/// A feature a view edge can belong to, with the feature's identity (edges of one feature
/// share it; features are ordered by it).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum CurveFeature {
    /// A hole.
    Hole(u32),
    /// A thread.
    Thread(u32),
}

impl CurveFeature {
    /// The feature's identity.
    #[must_use]
    pub fn id(self) -> u32 {
        match self {
            CurveFeature::Hole(i) | CurveFeature::Thread(i) => i,
        }
    }
}

/// How a hole is shaped at its mouth.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HoleType {
    /// A plain hole.
    Simple = 0,
    /// A counterbored hole.
    Counterbore = 1,
    /// A countersunk hole.
    Countersink = 2,
}

/// The thread a hole or thread feature carries.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadSpec {
    /// The thread's number in its table.
    pub id: i32,
    /// Its designation, for example `M6x1`.
    pub designation: String,
    /// Its class, for example `6H`.
    pub class: String,
    /// Its hand.
    pub direction: String,
    /// The threaded depth.
    pub depth: f64,
    /// Whether it runs the full length.
    pub full_length: bool,
    /// Whether it is modelled in the geometry.
    pub modeled: bool,
}

/// What a hole feature records.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleFeatureData {
    /// The mouth shape.
    pub hole_type: HoleType,
    /// The hole's diameter.
    pub diameter: f64,
    /// Its depth (unused when it goes through).
    pub depth: f64,
    /// The counterbore's diameter.
    pub counterbore_diameter: f64,
    /// The counterbore's depth.
    pub counterbore_depth: f64,
    /// The countersink's diameter.
    pub countersink_diameter: f64,
    /// The countersink's angle.
    pub countersink_angle: f64,
    /// Whether it goes through.
    pub through: bool,
    /// Whether its thread is a feature of its own.
    pub separate_thread_feature: bool,
    /// Whether it is threaded.
    pub threaded: bool,
    /// The thread, when threaded.
    pub thread: ThreadSpec,
}

/// What a hole or thread feature records.
#[derive(Clone, Debug, PartialEq)]
pub enum FeatureData {
    /// A hole.
    Hole(HoleFeatureData),
    /// A thread.
    Thread(ThreadSpec),
}

/// Two lengths equal within 1e-6, compared strictly.
fn close(a: f64, b: f64) -> bool {
    let d = a - b;
    d < 1e-6 && -1e-6 < d
}

impl ThreadSpec {
    /// Whether two threads are alike: designation, class, hand and full-length flag. The depth
    /// is compared with itself, so it never tells two threads apart.
    #[must_use]
    pub fn is_similar(&self, other: &ThreadSpec) -> bool {
        self.designation == other.designation
            && self.class == other.class
            && self.direction == other.direction
            && self.full_length == other.full_length
            && (self.full_length || close(self.depth, self.depth))
    }
}

impl FeatureData {
    /// Whether two features are alike: both holes or both threads, of the same shape and
    /// sizes.
    #[must_use]
    pub fn is_similar(&self, other: &FeatureData) -> bool {
        match (self, other) {
            (FeatureData::Thread(a), FeatureData::Thread(b)) => a.is_similar(b),
            (FeatureData::Hole(a), FeatureData::Hole(b)) => {
                if a.hole_type != b.hole_type
                    || !close(a.diameter, b.diameter)
                    || a.through != b.through
                    || (!a.through && !close(a.depth, b.depth))
                {
                    return false;
                }
                let mouth = match a.hole_type {
                    HoleType::Counterbore => {
                        close(a.counterbore_diameter, b.counterbore_diameter)
                            && close(a.counterbore_depth, b.counterbore_depth)
                    }
                    HoleType::Countersink => {
                        close(a.countersink_diameter, b.countersink_diameter)
                            && close(a.countersink_angle, b.countersink_angle)
                    }
                    HoleType::Simple => true,
                };
                mouth && a.threaded == b.threaded && (!a.threaded || a.thread.is_similar(&b.thread))
            }
            _ => false,
        }
    }
}

/// The kind of a view geometry, as the engine numbers it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeometryType {
    /// A point.
    Point = 0,
    /// A straight segment.
    Line = 1,
    /// A circular arc or circle.
    CircArc = 2,
    /// An elliptical arc.
    EllipticalArc = 3,
    /// A spline.
    Spline = 4,
    /// A conic.
    Conic = 5,
    /// Any other curve.
    Generic = 6,
}

fn angle_of(center: Point2, p: Point2) -> f64 {
    (p.y - center.y).atan2(p.x - center.x)
}

impl ViewCurve {
    /// The kind the engine takes the edge for: lines and circular arcs as such, every other
    /// edge as a generic curve.
    #[must_use]
    pub fn geometry_type(&self) -> GeometryType {
        match self.shape {
            CurveShape::Line { .. } => GeometryType::Line,
            CurveShape::CircArc { .. } => GeometryType::CircArc,
            CurveShape::General(_) => GeometryType::Generic,
        }
    }

    /// The sweep of a circular arc: start angle and counter-clockwise sweep (a full turn for
    /// a circle).
    pub(crate) fn arc_sweep(&self) -> Option<(Point2, f64, f64, f64)> {
        if let CurveShape::CircArc {
            center,
            radius,
            start,
            end,
            closed,
        } = self.shape
        {
            let a0 = angle_of(center, start);
            let sweep = if closed {
                std::f64::consts::TAU
            } else {
                let mut s = angle_of(center, end) - a0;
                while s <= 0.0 {
                    s += std::f64::consts::TAU;
                }
                s
            };
            Some((center, radius, a0, sweep))
        } else {
            None
        }
    }

    /// The point at the normalised parameter `t` (0 = start, 1 = end).
    #[must_use]
    pub fn point_at(&self, t: f64) -> Point2 {
        match &self.shape {
            CurveShape::Line { start, end } => *start + (*end - *start) * t,
            CurveShape::CircArc { .. } => {
                let (c, r, a0, sweep) = self.arc_sweep().unwrap_or_default();
                let a = a0 + sweep * t;
                Point2::new(c.x + r * a.cos(), c.y + r * a.sin())
            }
            CurveShape::General(g) => g.point_at(t).unwrap_or(Point2::new(0.0, 0.0)),
        }
    }

    /// The start point, where the curve has one.
    #[must_use]
    pub fn start_point(&self) -> Option<Point2> {
        match &self.shape {
            CurveShape::Line { start, .. } | CurveShape::CircArc { start, .. } => Some(*start),
            CurveShape::General(g) => g.start_point(),
        }
    }

    /// The end point, where the curve has one.
    #[must_use]
    pub fn end_point(&self) -> Option<Point2> {
        match &self.shape {
            CurveShape::Line { end, .. } | CurveShape::CircArc { end, .. } => Some(*end),
            CurveShape::General(g) => g.end_point(),
        }
    }

    /// The length along the curve.
    #[must_use]
    pub fn length(&self) -> f64 {
        match &self.shape {
            CurveShape::Line { start, end } => start.distance_to(*end),
            CurveShape::CircArc { .. } => {
                let (_, r, _, sweep) = self.arc_sweep().unwrap_or_default();
                r * sweep
            }
            CurveShape::General(g) => g.length(),
        }
    }

    /// `n` points evenly spaced in parameter from the start to the end.
    #[must_use]
    pub fn sample_points(&self, n: usize) -> Vec<Point2> {
        match n {
            0 => Vec::new(),
            1 => vec![self.point_at(0.0)],
            _ => (0..n)
                .map(|i| self.point_at(i as f64 / (n - 1) as f64))
                .collect(),
        }
    }

    /// Whether the curve returns to its start.
    #[must_use]
    pub fn is_closed(&self) -> bool {
        match &self.shape {
            CurveShape::Line { .. } => false,
            CurveShape::CircArc { closed, .. } => *closed,
            CurveShape::General(g) => g.is_closed(),
        }
    }

    /// The axis-aligned box around the curve.
    #[must_use]
    pub fn ortho_extents(&self) -> (Point2, Point2) {
        match &self.shape {
            CurveShape::Line { start, end } => (
                Point2::new(start.x.min(end.x), start.y.min(end.y)),
                Point2::new(start.x.max(end.x), start.y.max(end.y)),
            ),
            CurveShape::CircArc { .. } => {
                let (c, r, a0, sweep) = self.arc_sweep().unwrap_or_default();
                let mut pts = vec![self.point_at(0.0), self.point_at(1.0)];
                for k in 0..8 {
                    let q = k as f64 * std::f64::consts::FRAC_PI_2;
                    let mut d = q - a0;
                    while d < 0.0 {
                        d += std::f64::consts::TAU;
                    }
                    if d <= sweep {
                        pts.push(Point2::new(c.x + r * q.cos(), c.y + r * q.sin()));
                    }
                }
                crate::geometry2d::extent_of(&pts).unwrap_or((c, c))
            }
            CurveShape::General(g) => g
                .extent()
                .unwrap_or((Point2::new(0.0, 0.0), Point2::new(0.0, 0.0))),
        }
    }

    /// The cell bits that mark the kind of curve in a cell map: lines 0x200, polylines
    /// 0x400, circles 0x800, open circular arcs 0x1000, splines 0x2000, others none.
    #[must_use]
    pub fn cell_bits(&self) -> u64 {
        match &self.shape {
            CurveShape::Line { .. } => 0x200,
            CurveShape::CircArc { start, end, .. } => {
                if start.distance_to(*end) <= 1e-10 {
                    0x800
                } else {
                    0x1000
                }
            }
            CurveShape::General(g) => match g {
                ViewGeometry::Polyline { .. } => 0x400,
                ViewGeometry::Spline { .. } => 0x2000,
                ViewGeometry::Line { .. } => 0x200,
                _ => 0,
            },
        }
    }

    /// The direction of a straight curve.
    #[must_use]
    pub fn line_direction(&self) -> Option<cw_math::Vector2> {
        match &self.shape {
            CurveShape::Line { start, end } => Some(*end - *start),
            _ => None,
        }
    }

    /// Whether a point lies on the curve within a tolerance.
    #[must_use]
    pub fn is_on(&self, p: Point2, tol: f64) -> bool {
        match &self.shape {
            CurveShape::Line { start, end } => {
                let d = *end - *start;
                let l2 = d.x * d.x + d.y * d.y;
                let t = if l2 > 0.0 {
                    (((p - *start).x * d.x + (p - *start).y * d.y) / l2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let q = Point2::new(start.x + d.x * t, start.y + d.y * t);
                q.distance_to(p) <= tol
            }
            CurveShape::CircArc { .. } => {
                let Some((c, r, a0, sweep)) = self.arc_sweep() else {
                    return false;
                };
                if ((p - c).length() - r).abs() > tol {
                    return false;
                }
                if self.is_closed() {
                    return true;
                }
                let mut a = (p.y - c.y).atan2(p.x - c.x) - a0;
                while a < 0.0 {
                    a += std::f64::consts::TAU;
                }
                a <= sweep
                    || self.point_at(0.0).distance_to(p) <= tol
                    || self.point_at(1.0).distance_to(p) <= tol
            }
            CurveShape::General(g) => g
                .point_at(g.nearest_parameter(p))
                .is_some_and(|q| q.distance_to(p) <= tol),
        }
    }

    /// The tangent the engine takes at a point: none unless the point lies on the curve
    /// within 1e-6.
    #[must_use]
    pub fn tangent_on(&self, p: Point2) -> Option<cw_math::Vector2> {
        if self.is_on(p, 1e-6) {
            self.tangent_at(p)
        } else {
            None
        }
    }

    /// The unit tangent at a point of the curve (along the curve's direction).
    #[must_use]
    pub fn tangent_at(&self, p: Point2) -> Option<cw_math::Vector2> {
        match &self.shape {
            CurveShape::Line { start, end } => {
                let d = *end - *start;
                let l = d.length();
                (l > 0.0).then(|| d / l)
            }
            CurveShape::CircArc { center, .. } => {
                let r = p - *center;
                let l = r.length();
                (l > 0.0).then(|| cw_math::Vector2::new(-r.y / l, r.x / l))
            }
            CurveShape::General(g) => {
                let t = g.nearest_parameter(p);
                let (a, b) = (
                    g.point_at((t - 1e-6).max(0.0))?,
                    g.point_at((t + 1e-6).min(1.0))?,
                );
                let d = b - a;
                let l = d.length();
                (l > 0.0).then(|| d / l)
            }
        }
    }
}

/// A view as the engine sees it.
#[derive(Clone, Debug, PartialEq)]
pub struct EngineView {
    /// The drawing view.
    pub view: ViewId,
    /// The views projected from it that the engine takes in.
    pub children: Vec<EngineView>,
    /// Its edges.
    pub curves: Vec<ViewCurve>,
    /// Its sheet points, in the order the edges give them.
    pub points: Vec<ViewPoint>,
    /// The direction the view looks along (from the eye to the target).
    pub direction: Vector3,
    /// What each hole or thread feature its edges belong to records, by feature id.
    pub features: std::collections::BTreeMap<u32, FeatureData>,
    /// The view's axes in the model.
    pub frame: crate::projection::ViewFrame,
    /// How the view's coordinates sit on the sheet.
    pub placement: crate::geometry2d::Placement,
    /// The box around its curves, once measured.
    pub extent_cache: ExtentCache,
}

/// The box around a view's curves, kept with the number of curves it was measured over
/// (curves are only ever added). Views compare equal whatever it holds.
#[derive(Clone, Debug, Default)]
pub struct ExtentCache(std::cell::Cell<Option<MeasuredExtent>>);

/// A curve count with the box's low and high corners measured over that many curves.
type MeasuredExtent = (usize, [f64; 3], [f64; 3]);

impl PartialEq for ExtentCache {
    fn eq(&self, _: &ExtentCache) -> bool {
        true
    }
}

impl ExtentCache {
    /// The box measured over `count` curves, or `measure`'s result, kept for next time.
    pub fn get_or(
        &self,
        count: usize,
        measure: impl FnOnce() -> ([f64; 3], [f64; 3]),
    ) -> ([f64; 3], [f64; 3]) {
        if let Some((n, lo, hi)) = self.0.get()
            && n == count
        {
            return (lo, hi);
        }
        let (lo, hi) = measure();
        self.0.set(Some((count, lo, hi)));
        (lo, hi)
    }
}

impl EngineView {
    /// A sheet point (with its depth, in paper units) in model coordinates.
    #[must_use]
    pub fn sheet_to_model(&self, p: [f64; 3]) -> [f64; 3] {
        let q = self.placement.unmap(Point2::new(p[0], p[1]));
        let z = p[2] / self.placement.k;
        let f = &self.frame;
        let m = f.x * q.x + f.y * q.y + f.z * z;
        [m.x, m.y, m.z]
    }

    /// A model point on the sheet (with its depth, in paper units).
    #[must_use]
    pub fn model_to_sheet(&self, m: [f64; 3]) -> [f64; 3] {
        let v = Vector3::new(m[0], m[1], m[2]);
        let f = &self.frame;
        let q = self.placement.map(Point2::new(v.dot(f.x), v.dot(f.y)));
        [q.x, q.y, v.dot(f.z) * self.placement.k]
    }
}

/// Whether a view is left out of the engine: an isometric view, or a view projected from
/// another along a direction neither perpendicular nor parallel to its parent's.
///
/// # Errors
/// An unknown view.
pub fn is_left_out(drawing: &Drawing, view: ViewId) -> DrawingResult<bool> {
    let v = drawing.view(view)?;
    if matches!(
        v.orientation,
        ViewOrientationTypes::IsoTopRight
            | ViewOrientationTypes::IsoTopLeft
            | ViewOrientationTypes::IsoBottomRight
            | ViewOrientationTypes::IsoBottomLeft
    ) {
        return Ok(true);
    }
    if v.view_type() == ViewTypes::Base {
        return Ok(false);
    }
    let Some(parent) = v.parent() else {
        return Ok(false);
    };
    let a = -v.frame().z;
    let b = -drawing.view(parent)?.frame().z;
    let perpendicular = a.dot(b).abs() <= DIRECTION_TOLERANCE;
    let parallel = a.cross(b).length() <= DIRECTION_TOLERANCE;
    Ok(!(perpendicular || parallel))
}

/// Builds the engine's view of a drawing view and of the views projected from it; none when
/// the view is left out (see [`is_left_out`]).
///
/// # Errors
/// An unknown view.
pub fn engine_view(drawing: &Drawing, view: ViewId) -> DrawingResult<Option<EngineView>> {
    if is_left_out(drawing, view)? {
        return Ok(None);
    }
    let v = drawing.view(view)?;
    let mut out = EngineView {
        view,
        children: Vec::new(),
        curves: Vec::new(),
        points: Vec::new(),
        direction: -v.frame().z,
        features: std::collections::BTreeMap::new(),
        frame: v.frame(),
        placement: crate::geometry2d::Placement {
            anchor: v.anchor,
            origin: v.center,
            k: 10.0 * v.effective_scale(),
        },
        extent_cache: ExtentCache::default(),
    };
    for e in &v.edges {
        // Tangent edges carry no dimension.
        if e.tangent {
            continue;
        }
        let index = out.curves.len();
        let point = |p: Point2, z: f64, role: PointRole, vertex: Option<u32>| ViewPoint {
            position: [p.x, p.y, z],
            curve: index,
            role,
            vertex,
        };
        let (start_z, end_z, center_z) = match &e.curve {
            EdgeCurve3::Line { start, end } | EdgeCurve3::Other { start, end } => {
                (start[2], end[2], 0.0)
            }
            EdgeCurve3::Arc {
                center, start, end, ..
            } => (start[2], end[2], center[2]),
        };
        let (shape, points, center) = match &e.geometry {
            ViewGeometry::Line { start, end } => (
                CurveShape::Line {
                    start: *start,
                    end: *end,
                },
                vec![
                    point(*start, start_z, PointRole::Start, e.start_vertex),
                    point(*end, end_z, PointRole::End, e.end_vertex),
                ],
                None,
            ),
            ViewGeometry::Circle { center, radius } => {
                let c = point(*center, center_z, PointRole::Center, None);
                let on = Point2::new(center.x + radius, center.y);
                (
                    CurveShape::CircArc {
                        center: *center,
                        radius: *radius,
                        start: on,
                        end: on,
                        closed: true,
                    },
                    vec![c],
                    Some(c),
                )
            }
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => {
                let at =
                    |t: f64| Point2::new(center.x + radius * t.cos(), center.y + radius * t.sin());
                let (s, en) = (at(*start_angle), at(*end_angle));
                let c = point(*center, center_z, PointRole::Center, None);
                (
                    CurveShape::CircArc {
                        center: *center,
                        radius: *radius,
                        start: s,
                        end: en,
                        closed: false,
                    },
                    vec![
                        point(s, start_z, PointRole::Start, e.start_vertex),
                        point(en, end_z, PointRole::End, e.end_vertex),
                    ],
                    Some(c),
                )
            }
            other => (CurveShape::General(other.clone()), Vec::new(), None),
        };
        out.curves.push(ViewCurve {
            origin: e.origin,
            shape,
            model: e.curve.clone(),
            visible: e.visible,
            center,
            feature: None,
        });
        out.points.extend(points);
    }
    let children: Vec<ViewId> = drawing
        .sheets
        .iter()
        .flat_map(|s| s.content.views.iter())
        .filter(|c| c.parent == Some(view))
        .map(|c| c.id)
        .collect();
    for c in children {
        if let Some(child) = engine_view(drawing, c)? {
            out.children.push(child);
        }
    }
    Ok(Some(out))
}

/// Orders two sheet points the engine's way: by `x`, then `y`, then `z`, each coordinate
/// counting as equal within `tol`.
#[must_use]
pub fn point_order(a: &[f64; 3], b: &[f64; 3], tol: f64) -> std::cmp::Ordering {
    for i in 0..3 {
        if (a[i] - b[i]).abs() > tol {
            return a[i].total_cmp(&b[i]);
        }
    }
    std::cmp::Ordering::Equal
}

/// A dimension point: the sheet points of a view that coincide.
#[derive(Clone, Debug, PartialEq)]
pub struct DimensionPoint {
    /// The position of the first point met.
    pub position: [f64; 3],
    /// The coinciding points (indices into [`EngineView::points`]), in list order.
    pub points: Vec<usize>,
    /// The ends of the center marks centred on it, once the center-mark data step has run.
    pub center_marks: Vec<crate::ade_center_mark::CenterMarkPoint>,
}

/// The first engine step: the dimension points of a view, one per set of coinciding sheet
/// points, in point order.
#[must_use]
pub fn dimension_points(view: &EngineView) -> Vec<DimensionPoint> {
    let mut out: Vec<DimensionPoint> = Vec::new();
    for (i, p) in view.points.iter().enumerate() {
        match out.binary_search_by(|d| point_order(&d.position, &p.position, POINT_TOLERANCE)) {
            Ok(k) => out[k].points.push(i),
            Err(k) => out.insert(
                k,
                DimensionPoint {
                    position: p.position,
                    points: vec![i],
                    center_marks: Vec::new(),
                },
            ),
        }
    }
    out
}

/// The front view frame on an unscaled placement at the origin, for building engine views by
/// hand in tests.
#[cfg(test)]
pub(crate) fn identity_frame() -> (crate::projection::ViewFrame, crate::geometry2d::Placement) {
    (
        crate::projection::ViewFrame {
            x: Vector3::new(1.0, 0.0, 0.0),
            y: Vector3::new(0.0, 1.0, 0.0),
            z: Vector3::new(0.0, 0.0, 1.0),
        },
        crate::geometry2d::Placement {
            anchor: Point2::ORIGIN,
            origin: Point2::ORIGIN,
            k: 1.0,
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::SheetId;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes};
    use crate::model::{ModelBody, StaticModel};
    use crate::view::DrawingPoint;

    fn drawing(
        bodies: Vec<cw_brep::BRepBody>,
        orientation: ViewOrientationTypes,
    ) -> (Drawing, SheetId, ViewId) {
        let mut model = StaticModel::new("Part");
        for (i, body) in bodies.into_iter().enumerate() {
            model = model.with_body(ModelBody::new(format!("b{i}"), "c", body));
        }
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 160.0)));
        input.view_parameters.set_orientation(orientation).unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        (d, s, v)
    }

    #[test]
    fn block_front_view_gives_four_corner_points_of_two_edges_each() {
        let (d, _, v) = drawing(
            vec![crate::test_support::block(10.0, 6.0, 2.0)],
            ViewOrientationTypes::Front,
        );
        let ev = engine_view(&d, v).unwrap().unwrap();
        let lines = ev
            .curves
            .iter()
            .filter(|c| matches!(c.shape, CurveShape::Line { .. }))
            .count();
        assert_eq!(lines, ev.curves.len());
        assert_eq!(ev.points.len(), 2 * ev.curves.len());
        let dp = dimension_points(&ev);
        assert_eq!(dp.len(), 4);
        for p in &dp {
            assert_eq!(p.points.len(), 2);
        }
        for w in dp.windows(2) {
            assert_eq!(
                point_order(&w[0].position, &w[1].position, POINT_TOLERANCE),
                std::cmp::Ordering::Less
            );
        }
        let (dx, dy) = (
            dp[3].position[0] - dp[0].position[0],
            dp[3].position[1] - dp[0].position[1],
        );
        assert!(
            (dx - 100.0).abs() < 1e-6 && (dy - 60.0).abs() < 1e-6,
            "{dx} {dy}"
        );
    }

    #[test]
    fn a_full_circle_gives_only_its_centre_and_an_arc_keeps_its_centre_off_the_list() {
        let (d, _, v) = drawing(
            crate::test_support::block_and_boss(10.0, 6.0, 2.0, 1.0),
            ViewOrientationTypes::Front,
        );
        let ev = engine_view(&d, v).unwrap().unwrap();
        let circles: Vec<&ViewCurve> = ev
            .curves
            .iter()
            .filter(|c| matches!(c.shape, CurveShape::CircArc { closed: true, .. }))
            .collect();
        assert!(!circles.is_empty());
        for c in circles {
            let centre = c.center.unwrap();
            assert_eq!(centre.role, PointRole::Center);
            assert!(ev.points.contains(&centre));
        }
        assert!(ev.points.iter().all(|p| {
            p.role != PointRole::Center
                || matches!(
                    ev.curves[p.curve].shape,
                    CurveShape::CircArc { closed: true, .. }
                )
        }));
    }

    #[test]
    fn isometric_views_are_left_out() {
        let (d, _, v) = drawing(
            vec![crate::test_support::block(10.0, 6.0, 2.0)],
            ViewOrientationTypes::IsoTopRight,
        );
        assert!(engine_view(&d, v).unwrap().is_none());
    }

    #[test]
    fn points_within_the_tolerance_are_one_dimension_point() {
        let mk = |x: f64, y: f64| ViewPoint {
            position: [x, y, 0.0],
            curve: 0,
            role: PointRole::Start,
            vertex: None,
        };
        let ev = EngineView {
            view: ViewId(1),
            children: Vec::new(),
            curves: Vec::new(),
            points: vec![
                mk(1.0, 2.0),
                mk(0.0, 5.0),
                mk(1.0 + 5e-7, 2.0),
                mk(1.0, 1.0),
            ],
            direction: Vector3::new(0.0, 0.0, -1.0),
            features: std::collections::BTreeMap::new(),
            frame: crate::ade::identity_frame().0,
            placement: crate::ade::identity_frame().1,
            extent_cache: Default::default(),
        };
        let dp = dimension_points(&ev);
        let groups: Vec<Vec<usize>> = dp.iter().map(|p| p.points.clone()).collect();
        assert_eq!(groups, vec![vec![1], vec![3], vec![0, 2]]);
    }
}
