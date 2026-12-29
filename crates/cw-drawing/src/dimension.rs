//! Drawing dimensions (drawing spec §13): creation from view curves, the measured value, and
//! the geometry a dimension is drawn with.
//!
//! A dimension keeps references to the view curves it measures, not copies of them: every
//! read re-evaluates it on the current curves, so it follows the design when the views are
//! regenerated. When a referenced curve is gone the last measured value is kept.
//!
//! Measured lengths are model sizes in the drawing length unit (millimetres on ISO drawings,
//! inches on ASME drawings): the paper distance divided by the view's scale. Angles are in
//! radians.

use cw_math::{Point2, Vector2};
use serde::{Deserialize, Serialize};

use crate::drawing::{Drawing, EntityId, SheetId, ViewId};
use crate::enums::{DrawingDimensionTypes, DrawingStandardTypes, ViewCurveTypes};
use crate::error::{DrawingError, DrawingResult, EngineStatus, check_status, rejected_index};
use crate::geometry2d::ViewGeometry;
use crate::view::{CurveRef, DrawingPoint};

/// How a dimension end sits on its view curve.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum AttachRole {
    /// The curve's start point.
    Start,
    /// The curve's end point.
    End,
    /// The curve's mid point.
    Mid,
    /// The curve's centre.
    Center,
    /// The point at a normalised parameter of the curve.
    Parameter(f64),
    /// The centre of the paper extent of the curve's view: where its vertical and horizontal
    /// centre lines cross. Symmetric automatic dimensions measure to it.
    ViewCenter,
    /// An end of the lines of the center mark on the curve: 0 leftmost, 1 rightmost, 2
    /// lowest, 3 highest. Automatic dimensions to a marked centre start there.
    CenterMarkEnd(u8),
}

/// One end of a dimension: a curve and a point role on it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Attachment {
    /// The curve.
    pub curve: CurveRef,
    /// Where on the curve.
    pub role: AttachRole,
}

/// What a dimension measures.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum DimensionKind {
    /// Distance between two curve points: horizontal or vertical, or along their line when
    /// aligned.
    Linear {
        /// First point.
        start: Attachment,
        /// Second point.
        end: Attachment,
        /// Measured along the line through the points.
        aligned: bool,
        /// Measures the horizontal distance (otherwise the vertical one); unused when aligned.
        horizontal: bool,
    },
    /// Angle between two straight curves.
    Angular {
        /// First line.
        first: CurveRef,
        /// Second line.
        second: CurveRef,
    },
    /// Radius of a circle, arc or arc-like spline.
    Radius {
        /// The curve.
        curve: CurveRef,
    },
    /// Diameter of a circle, arc or arc-like spline.
    Diameter {
        /// The curve.
        curve: CurveRef,
    },
    /// Radius drawn with a jogged leader from an overridden centre.
    JoggedRadius {
        /// The curve.
        curve: CurveRef,
        /// The shown centre (paper mm).
        #[serde(with = "crate::serde_util::p2")]
        center_override: Point2,
        /// The jog location (paper mm).
        #[serde(with = "crate::serde_util::p2")]
        jog: Point2,
    },
    /// Length along an arc or arc-like spline.
    ArcLength {
        /// The curve.
        curve: CurveRef,
    },
    /// Minimum or maximum distance between two curves, at least one not a line.
    CurveMinMax {
        /// First curve.
        first: CurveRef,
        /// Second curve.
        second: CurveRef,
    },
    /// Distance of a point from a datum along one axis (auto-dimension only).
    Ordinate {
        /// The measured point.
        point: Attachment,
        /// The datum point.
        datum: Attachment,
        /// Measures along X (otherwise along Y).
        along_x: bool,
    },
}

/// A dimension on a sheet.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Dimension {
    pub(crate) id: EntityId,
    pub(crate) view: ViewId,
    pub(crate) kind: DimensionKind,
    /// Placement point (paper mm): where the dimension line or text goes.
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) placement: Point2,
    /// Placed by auto-dimension (tidy-up may move it).
    pub(crate) automatic: bool,
    /// Moved by hand after placement (tidy-up leaves it alone).
    pub(crate) user_placed: bool,
    /// The last value measured (kept when the curves are gone).
    pub(crate) last_value: f64,
    /// The text shown in place of the measurement, `<>` standing for it (auto-dimension
    /// sets `\u{2205}<>` on diameters seen edge-on).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(crate) text_override: Option<String>,
    /// The drawn piece of each measured curve the dimension was picked on (in the order the
    /// curves are measured): the index of the piece among those the view's breaks leave of
    /// the curve, so the dimension stays on that piece when the view moves or is scaled.
    /// Empty when the dimension was made without picks.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub(crate) pieces: Vec<Option<usize>>,
}

impl Dimension {
    /// The id.
    #[must_use]
    pub fn id(&self) -> EntityId {
        self.id
    }

    /// The view whose curves the dimension measures.
    #[must_use]
    pub fn view(&self) -> ViewId {
        self.view
    }

    /// The drawn piece each measured curve was picked on (its index among the pieces the
    /// view's breaks leave of it), in measuring order; empty when the dimension was made
    /// without picks.
    #[must_use]
    pub fn picked_pieces(&self) -> &[Option<usize>] {
        &self.pieces
    }

    /// What it measures.
    #[must_use]
    pub fn kind(&self) -> &DimensionKind {
        &self.kind
    }

    /// The dimension type.
    #[must_use]
    pub fn dimension_type(&self) -> DrawingDimensionTypes {
        match &self.kind {
            DimensionKind::Linear { aligned: false, .. } => DrawingDimensionTypes::Linear,
            DimensionKind::Linear { aligned: true, .. } => DrawingDimensionTypes::Aligned,
            DimensionKind::Angular { .. } => DrawingDimensionTypes::Angular,
            DimensionKind::Radius { .. } => DrawingDimensionTypes::Radius,
            DimensionKind::Diameter { .. } => DrawingDimensionTypes::Diameter,
            DimensionKind::JoggedRadius { .. } => DrawingDimensionTypes::JoggedRadius,
            DimensionKind::ArcLength { .. } => DrawingDimensionTypes::ArcLength,
            DimensionKind::CurveMinMax { .. } => DrawingDimensionTypes::CurveMinMax,
            DimensionKind::Ordinate { .. } => DrawingDimensionTypes::Ordinate,
        }
    }

    /// The placement point (paper mm).
    #[must_use]
    pub fn placement_mm(&self) -> Point2 {
        self.placement
    }

    /// True for a dimension placed by auto-dimension.
    #[must_use]
    pub fn is_automatic(&self) -> bool {
        self.automatic
    }

    /// The curves the dimension refers to.
    #[must_use]
    pub fn curves(&self) -> Vec<CurveRef> {
        match &self.kind {
            DimensionKind::Linear { start, end, .. } => vec![start.curve, end.curve],
            DimensionKind::Angular { first, second }
            | DimensionKind::CurveMinMax { first, second } => vec![*first, *second],
            DimensionKind::Radius { curve }
            | DimensionKind::Diameter { curve }
            | DimensionKind::JoggedRadius { curve, .. }
            | DimensionKind::ArcLength { curve } => vec![*curve],
            DimensionKind::Ordinate { point, datum, .. } => vec![point.curve, datum.curve],
        }
    }

    pub(crate) fn remap_view(&mut self, map: &dyn Fn(ViewId) -> ViewId) {
        self.view = map(self.view);
        let fix = |c: &mut CurveRef| c.view = map(c.view);
        match &mut self.kind {
            DimensionKind::Linear { start, end, .. } => {
                fix(&mut start.curve);
                fix(&mut end.curve);
            }
            DimensionKind::Angular { first, second }
            | DimensionKind::CurveMinMax { first, second } => {
                fix(first);
                fix(second);
            }
            DimensionKind::Radius { curve }
            | DimensionKind::Diameter { curve }
            | DimensionKind::JoggedRadius { curve, .. }
            | DimensionKind::ArcLength { curve } => fix(curve),
            DimensionKind::Ordinate { point, datum, .. } => {
                fix(&mut point.curve);
                fix(&mut datum.curve);
            }
        }
    }
}

/// Dimension appearance of a drawing standard. Lengths are in paper millimetres: the ISO
/// style is defined in millimetres, the ASME style in inches (converted here).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DimensionStyle {
    /// Arrowhead length (ISO 3.5 mm, ASME 0.12 in).
    pub arrow: f64,
    /// Text height (ISO 3.5 mm, ASME 0.12 in).
    pub text_height: f64,
    /// How far extension lines run past the dimension line (ISO 2 mm, ASME 0.1 in).
    pub extension_beyond: f64,
    /// Gap between the measured geometry and the start of an extension line (ISO 2 mm,
    /// ASME 0.05 in).
    pub extension_offset: f64,
    /// Gap around the text (ISO 1.5 mm, ASME 0.06 in).
    pub text_gap: f64,
    /// Distance between the measured geometry and the first dimension line, and between
    /// baseline rows (ISO 10 mm, ASME 0.5 in), before the dimension scale is applied.
    pub baseline_spacing: f64,
    /// Dimension scale (1 for both standards); 0 means "use the viewport scale".
    pub scale: f64,
    /// Text sits above the dimension line, aligned with it (ISO); otherwise it is centred
    /// in a break of the line and always horizontal (ASME).
    pub text_above: bool,
    /// Decimal places of linear values (ISO 2, ASME 4).
    pub decimals: u32,
    /// Decimal places of angular values (2 for both).
    pub angular_decimals: u32,
    /// Height of tolerance text relative to the value text (ISO 0.714, ASME 1).
    pub tolerance_text_scale: f64,
    /// Factor from the primary to the alternate unit (ISO 0.0393701 to inches, ASME 25.4 to
    /// millimetres).
    pub alternate_unit_factor: f64,
}

impl DimensionStyle {
    /// The style of a standard.
    #[must_use]
    pub fn of(standard: DrawingStandardTypes) -> Self {
        match standard {
            DrawingStandardTypes::Iso => Self {
                arrow: 3.5,
                text_height: 3.5,
                extension_beyond: 2.0,
                extension_offset: 2.0,
                text_gap: 1.5,
                baseline_spacing: 10.0,
                scale: 1.0,
                text_above: true,
                decimals: 2,
                angular_decimals: 2,
                tolerance_text_scale: 0.714,
                alternate_unit_factor: 0.039_370_1,
            },
            DrawingStandardTypes::Asme => Self {
                arrow: 0.12 * 25.4,
                text_height: 0.12 * 25.4,
                extension_beyond: 0.1 * 25.4,
                extension_offset: 0.05 * 25.4,
                text_gap: 0.06 * 25.4,
                baseline_spacing: 0.5 * 25.4,
                scale: 1.0,
                text_above: false,
                decimals: 4,
                angular_decimals: 2,
                tolerance_text_scale: 1.0,
                alternate_unit_factor: 25.4,
            },
        }
    }

    /// The dimension scale in effect: the style's own, or when that is 0 the viewport
    /// scale, or 1 when neither is set.
    #[must_use]
    pub fn effective_scale(&self, viewport_scale: f64) -> f64 {
        if self.scale > 0.0 {
            self.scale
        } else if viewport_scale > 0.0 {
            viewport_scale
        } else {
            1.0
        }
    }

    /// The spacing (paper mm) between the measured geometry and the first dimension line:
    /// the baseline spacing times the effective dimension scale.
    #[must_use]
    pub fn spacing(&self, viewport_scale: f64) -> f64 {
        self.baseline_spacing * self.effective_scale(viewport_scale)
    }
}

/// Distance below which two coordinates count as equal when choosing horizontal or vertical
/// (paper mm).
const AXIS_TOLERANCE: f64 = 1e-6;

/// Horizontal or vertical for a non-aligned linear dimension from its two points and the
/// placement point: horizontal when the placement lies strictly between the points in X
/// but not in Y, or when the points share their Y; vertical when it lies between them in Y
/// but not in X, or when they share their X; otherwise horizontal.
#[must_use]
pub fn linear_is_horizontal(p1: Point2, p2: Point2, q: Point2) -> bool {
    let between = |v: f64, a: f64, b: f64| v > a.min(b) && v < a.max(b);
    let in_x = between(q.x, p1.x, p2.x);
    let in_y = between(q.y, p1.y, p2.y);
    if (in_x && !in_y) || (p2.y - p1.y).abs() < AXIS_TOLERANCE {
        return true;
    }
    if (in_y && !in_x) || (p2.x - p1.x).abs() < AXIS_TOLERANCE {
        return false;
    }
    true
}

/// The point of a role on a curve.
fn role_point(g: &ViewGeometry, role: AttachRole) -> Option<Point2> {
    match role {
        AttachRole::Start => g.start_point(),
        AttachRole::End => g.end_point(),
        AttachRole::Mid => g.mid_point(),
        AttachRole::Center => g.center(),
        AttachRole::Parameter(t) => g.point_at(t),
        // Depend on the whole view or on a center mark, not on the curve alone.
        AttachRole::ViewCenter | AttachRole::CenterMarkEnd(_) => None,
    }
}

/// The role a point read from a curve plays on it.
fn role_of(g: &ViewGeometry, p: Point2) -> AttachRole {
    let tol = 1e-6;
    let near = |q: Option<Point2>| q.is_some_and(|q| q.distance_to(p) <= tol);
    if near(g.start_point()) && !matches!(g, ViewGeometry::Circle { .. }) {
        AttachRole::Start
    } else if near(g.end_point()) && !matches!(g, ViewGeometry::Circle { .. }) {
        AttachRole::End
    } else if near(g.center()) {
        AttachRole::Center
    } else if near(g.mid_point()) {
        AttachRole::Mid
    } else {
        AttachRole::Parameter(g.nearest_parameter(p))
    }
}

/// Unit direction and a point of a straight curve.
fn line_of(g: &ViewGeometry) -> Option<(Point2, Vector2)> {
    match g {
        ViewGeometry::Line { start, end } => Some((*start, (*end - *start).try_normalized()?)),
        _ => None,
    }
}

/// Distance from `q` to the infinite line through `a` along `u`.
fn line_distance(q: Point2, a: Point2, u: Vector2) -> f64 {
    let d = q - a;
    (d.x * u.y - d.y * u.x).abs()
}

/// The angle between two lines measured in the sector that holds `q`.
pub(crate) fn sector_angle(l1: (Point2, Vector2), l2: (Point2, Vector2), q: Point2) -> Option<f64> {
    let (a1, u1) = l1;
    let (a2, u2) = l2;
    let cross = u1.x * u2.y - u1.y * u2.x;
    if cross.abs() < 1e-12 {
        return None;
    }
    // Intersection of the two infinite lines.
    let d = a2 - a1;
    let t = (d.x * u2.y - d.y * u2.x) / cross;
    let x = a1 + u1 * t;
    // q - x = alpha u1 + beta u2.
    let w = q - x;
    let alpha = (w.x * u2.y - w.y * u2.x) / cross;
    let beta = (u1.x * w.y - u1.y * w.x) / cross;
    let s1 = if alpha < 0.0 { -1.0 } else { 1.0 };
    let s2 = if beta < 0.0 { -1.0 } else { 1.0 };
    Some((u1 * s1).dot(u2 * s2).clamp(-1.0, 1.0).acos())
}

/// The minimum- and maximum-distance point pairs of two curves; a line counts as infinite
/// (its points are the feet of the perpendiculars).
fn min_max_pairs(
    a: &ViewGeometry,
    b: &ViewGeometry,
) -> Option<((Point2, Point2), (Point2, Point2))> {
    const N: usize = 720;
    let sample = |g: &ViewGeometry| -> Vec<Point2> {
        (0..=N)
            .filter_map(|i| g.point_at(i as f64 / N as f64))
            .collect()
    };
    let foot = |q: Point2, (o, u): (Point2, Vector2)| o + u * (q - o).dot(u);
    let refine = |g: &ViewGeometry, t0: f64, f: &dyn Fn(Point2) -> f64, maximise: bool| -> Point2 {
        let sign = if maximise { -1.0 } else { 1.0 };
        let h = |t: f64| g.point_at(t).map_or(f64::INFINITY, |p| sign * f(p));
        let (mut lo, mut hi) = (
            (t0 - 1.0 / N as f64).max(0.0),
            (t0 + 1.0 / N as f64).min(1.0),
        );
        let gr = 0.618_033_988_749_895;
        for _ in 0..60 {
            let x1 = hi - gr * (hi - lo);
            let x2 = lo + gr * (hi - lo);
            if h(x1) < h(x2) {
                hi = x2;
            } else {
                lo = x1;
            }
        }
        let t = 0.5 * (lo + hi);
        let best = if h(t) <= h(t0) { t } else { t0 };
        g.point_at(best).unwrap_or(Point2::ORIGIN)
    };
    match (line_of(a), line_of(b)) {
        (Some(_), Some(_)) => None,
        (Some(l), None) | (None, Some(l)) => {
            let (other, line_first) = if line_of(a).is_some() {
                (b, true)
            } else {
                (a, false)
            };
            let pts = sample(other);
            let dist = |q: Point2| line_distance(q, l.0, l.1);
            let (mut imin, mut imax) = (0, 0);
            for (i, q) in pts.iter().enumerate() {
                if dist(*q) < dist(pts[imin]) {
                    imin = i;
                }
                if dist(*q) > dist(pts[imax]) {
                    imax = i;
                }
            }
            let pmin = refine(other, imin as f64 / N as f64, &dist, false);
            let pmax = refine(other, imax as f64 / N as f64, &dist, true);
            let pair = |q: Point2| {
                if line_first {
                    (foot(q, l), q)
                } else {
                    (q, foot(q, l))
                }
            };
            Some((pair(pmin), pair(pmax)))
        }
        (None, None) => {
            let pa = sample(a);
            let pb = sample(b);
            let mut min = (f64::INFINITY, 0, 0);
            let mut max = (f64::NEG_INFINITY, 0, 0);
            for (i, p) in pa.iter().enumerate() {
                for (j, q) in pb.iter().enumerate() {
                    let d = p.distance_to(*q);
                    if d < min.0 {
                        min = (d, i, j);
                    }
                    if d > max.0 {
                        max = (d, i, j);
                    }
                }
            }
            // Alternate refinement of each side against the other.
            let polish = |(_, i, j): (f64, usize, usize), maximise: bool| {
                let mut p = pa[i];
                let mut q = pb[j];
                for _ in 0..4 {
                    p = refine(a, a.nearest_parameter(p), &|x| x.distance_to(q), maximise);
                    q = refine(b, b.nearest_parameter(q), &|x| x.distance_to(p), maximise);
                }
                (p, q)
            };
            Some((polish(min, false), polish(max, true)))
        }
    }
}

/// The chosen points of a curve min-max dimension: per curve, the minimum or maximum
/// candidate nearer the curve's mid-parameter point (a tie takes the maximum).
fn min_max_points(a: &ViewGeometry, b: &ViewGeometry) -> Option<(Point2, Point2)> {
    let (min, max) = min_max_pairs(a, b)?;
    let pick = |g: &ViewGeometry, pmin: Point2, pmax: Point2| {
        let Some(sel) = g.point_at(0.5) else {
            return pmax;
        };
        if pmin.distance_to(sel) < pmax.distance_to(sel) {
            pmin
        } else {
            pmax
        }
    };
    Some((pick(a, min.0, max.0), pick(b, min.1, max.1)))
}

/// The measured paper quantity of a dimension: (length in paper mm or angle in radians,
/// is an angle).
pub(crate) struct Measured {
    pub(crate) value: f64,
    pub(crate) angle: bool,
}

impl Drawing {
    fn geometry_of(&self, c: CurveRef) -> Option<&ViewGeometry> {
        self.view(c.view).ok()?.attached(c.handle).map(|(g, _)| g)
    }

    pub(crate) fn attachment_point(&self, a: &Attachment) -> Option<Point2> {
        let g = self.geometry_of(a.curve)?;
        if a.role == AttachRole::ViewCenter {
            let (lo, hi) = self.view(a.curve.view).ok()?.extent_mm()?;
            return Some(lo.midpoint(hi));
        }
        if let AttachRole::CenterMarkEnd(i) = a.role {
            return self
                .center_mark_ends(a.curve)
                .and_then(|(_, ends)| ends.get(usize::from(i)).copied());
        }
        role_point(g, a.role)
    }

    /// Paper measurement of a dimension on the current curves.
    pub(crate) fn measure(&self, d: &Dimension) -> Option<Measured> {
        let len = |v: f64| {
            Some(Measured {
                value: v,
                angle: false,
            })
        };
        match &d.kind {
            DimensionKind::Linear {
                start,
                end,
                aligned,
                horizontal,
            } => {
                let p = self.attachment_point(start)?;
                let q = self.attachment_point(end)?;
                if *aligned {
                    len(p.distance_to(q))
                } else if *horizontal {
                    len((q.x - p.x).abs())
                } else {
                    len((q.y - p.y).abs())
                }
            }
            DimensionKind::Angular { first, second } => {
                let l1 = line_of(self.geometry_of(*first)?)?;
                let l2 = line_of(self.geometry_of(*second)?)?;
                Some(Measured {
                    value: sector_angle(l1, l2, d.placement)?,
                    angle: true,
                })
            }
            DimensionKind::Radius { curve } | DimensionKind::JoggedRadius { curve, .. } => {
                len(round_radius(self.geometry_of(*curve)?)?)
            }
            DimensionKind::Diameter { curve } => {
                len(2.0 * round_radius(self.geometry_of(*curve)?)?)
            }
            DimensionKind::ArcLength { curve } => {
                let g = self.geometry_of(*curve)?;
                match g {
                    ViewGeometry::Arc {
                        radius,
                        start_angle,
                        end_angle,
                        ..
                    } => len(radius * (end_angle - start_angle)),
                    ViewGeometry::Spline {
                        center: Some(_), ..
                    } => len(g.length()),
                    _ => None,
                }
            }
            DimensionKind::CurveMinMax { first, second } => {
                let a = self.geometry_of(*first)?;
                let b = self.geometry_of(*second)?;
                let (p, q) = min_max_points(a, b)?;
                match (line_of(a), line_of(b)) {
                    (Some(l), None) => len(line_distance(q, l.0, l.1)),
                    (None, Some(l)) => len(line_distance(p, l.0, l.1)),
                    _ => len(p.distance_to(q)),
                }
            }
            DimensionKind::Ordinate {
                point,
                datum,
                along_x,
            } => {
                let p = self.attachment_point(point)?;
                let o = self.attachment_point(datum)?;
                len(if *along_x {
                    (p.x - o.x).abs()
                } else {
                    (p.y - o.y).abs()
                })
            }
        }
    }

    /// The value a dimension reports: lengths as model size in the drawing length unit
    /// (paper length over the view scale), angles in radians. The last value is kept when the
    /// curves are gone.
    pub(crate) fn dimension_value_of(&self, d: &Dimension) -> f64 {
        let Some(m) = self.measure(d) else {
            return d.last_value;
        };
        if m.angle {
            return m.value;
        }
        let scale = self.view(d.view).map_or(1.0, |v| v.effective_scale);
        let scale = if scale > 0.0 { scale } else { 1.0 };
        m.value / scale / crate::units::drawing_length_unit_mm(self.standard())
    }

    fn refresh_last_value(&mut self, id: EntityId) {
        let value = self.dimension(id).map(|d| self.dimension_value_of(d));
        if let (Ok(v), Ok(d)) = (value, self.dimension_mut(id)) {
            d.last_value = v;
        }
    }

    /// Records the current values of every dimension (after views were regenerated).
    pub(crate) fn refresh_dimension_values(&mut self) {
        let ids: Vec<EntityId> = self
            .sheets
            .iter()
            .flat_map(|s| s.content.dimensions.iter().map(|d| d.id))
            .collect();
        for id in ids {
            self.refresh_last_value(id);
        }
    }

    /// Number of dimensions on a sheet.
    pub fn dimension_count(&self, sheet: SheetId) -> DrawingResult<usize> {
        Ok(self.sheet(sheet)?.content.dimensions.len())
    }

    /// The dimension at an index.
    pub fn dimension_item(&self, sheet: SheetId, index: usize) -> DrawingResult<EntityId> {
        self.sheet(sheet)?
            .content
            .dimensions
            .get(index)
            .map(|d| d.id)
            .ok_or_else(rejected_index)
    }

    /// A dimension by id.
    pub fn dimension(&self, id: EntityId) -> DrawingResult<&Dimension> {
        self.sheets
            .iter()
            .flat_map(|s| s.content.dimensions.iter())
            .find(|d| d.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    /// Records where a dimension's curves were picked on the sheet (paper mm, in the order
    /// the dimension measures them): on a broken view each curve is measured on the drawn
    /// piece the pick was on.
    ///
    /// # Errors
    /// When there is no such dimension.
    pub fn set_dimension_picks(&mut self, id: EntityId, picks: &[Point2]) -> DrawingResult<()> {
        let d = self.dimension(id)?;
        let breaks = self
            .view(d.view)
            .map(crate::view::View::break_mapper)
            .unwrap_or_default();
        let curves = d.curves();
        let pieces = picks
            .iter()
            .enumerate()
            .map(|(k, pick)| {
                let g = self.geometry_of(*curves.get(k)?)?;
                nearest_piece(g, &breaks, *pick).map(|(i, _, _)| i)
            })
            .collect();
        self.dimension_mut(id)?.pieces = pieces;
        Ok(())
    }

    pub(crate) fn dimension_mut(&mut self, id: EntityId) -> DrawingResult<&mut Dimension> {
        self.sheets
            .iter_mut()
            .flat_map(|s| s.content.dimensions.iter_mut())
            .find(|d| d.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    /// The dimension's type.
    pub fn dimension_type(&self, id: EntityId) -> DrawingResult<DrawingDimensionTypes> {
        Ok(self.dimension(id)?.dimension_type())
    }

    /// The measured value (see [`dimension_value_of`](Self::dimension_value_of)).
    pub fn dimension_value(&self, id: EntityId) -> DrawingResult<f64> {
        Ok(self.dimension_value_of(self.dimension(id)?))
    }

    /// Moves a dimension's placement point (document unit). A moved dimension is left in
    /// place by tidy-up.
    pub fn set_dimension_placement(&mut self, id: EntityId, point: Point2) -> DrawingResult<()> {
        let p = self.to_paper(point);
        let d = self.dimension_mut(id)?;
        d.placement = p;
        d.user_placed = true;
        Ok(())
    }

    /// Deletes a dimension. An automatic dimension deleted this way is remembered on its
    /// sheet: later auto-dimension runs exclude it. Returns true.
    pub fn delete_dimension(&mut self, id: EntityId) -> DrawingResult<bool> {
        let sheet = self
            .sheets
            .iter_mut()
            .find(|s| s.content.dimensions.iter().any(|d| d.id == id))
            .ok_or_else(DrawingError::deleted)?;
        let at = sheet
            .content
            .dimensions
            .iter()
            .position(|d| d.id == id)
            .ok_or_else(DrawingError::deleted)?;
        let d = sheet.content.dimensions.remove(at);
        if d.automatic {
            sheet.content.deleted_automatic.push(d);
        }
        Ok(true)
    }

    /// The curve behind a curve argument; a reference to a missing curve counts as no curve.
    fn curve_arg(&self, c: Option<CurveRef>, message: &str) -> DrawingResult<CurveRef> {
        match c {
            Some(c) if self.geometry_of(c).is_some() => Ok(c),
            _ => Err(DrawingError::bad_call(message)),
        }
    }

    fn point_arg(p: Option<&DrawingPoint>, message: &str) -> DrawingResult<DrawingPoint> {
        p.copied().ok_or_else(|| DrawingError::bad_call(message))
    }

    /// A curve of another sheet reaches the dimension engine and fails there.
    fn check_on_sheet(&self, sheet: SheetId, c: CurveRef, op: &str) -> DrawingResult<()> {
        if self.view_sheet(c.view)? != sheet {
            return check_status(EngineStatus::Failed, op);
        }
        Ok(())
    }

    pub(crate) fn push_dimension(
        &mut self,
        sheet: SheetId,
        view: ViewId,
        kind: DimensionKind,
        placement: Point2,
        automatic: bool,
    ) -> DrawingResult<EntityId> {
        let id = EntityId(self.next());
        let mut d = Dimension {
            id,
            view,
            kind,
            placement,
            automatic,
            user_placed: false,
            last_value: 0.0,
            text_override: None,
            pieces: Vec::new(),
        };
        d.last_value = self.dimension_value_of(&d);
        self.sheet_mut(sheet)?.content.dimensions.push(d);
        Ok(id)
    }

    /// Adds a linear (or, with `aligned`, an aligned) dimension between two curve points of
    /// one view. Non-aligned dimensions measure horizontally or vertically per
    /// [`linear_is_horizontal`].
    pub fn add_linear_dimension(
        &mut self,
        sheet: SheetId,
        start: Option<&DrawingPoint>,
        end: Option<&DrawingPoint>,
        placement: Option<&DrawingPoint>,
        aligned: bool,
    ) -> DrawingResult<EntityId> {
        let start = Self::point_arg(start, "the start point is missing")?;
        let end = Self::point_arg(end, "the end point is missing")?;
        let placement = Self::point_arg(placement, "the placement point is missing")?;
        let which = if aligned { "aligned" } else { "linear" };
        let curves = match (start.parent_curve(), end.parent_curve()) {
            (Some(a), Some(b)) if a.view == b.view => Some((a, b)),
            _ => None,
        };
        let Some((ca, cb)) = curves else {
            return Err(DrawingError::bad_call(format!(
                "{which} dimension: the start and end points must lie on curves of one view"
            )));
        };
        self.sheet(sheet)?;
        let op = format!("{which} dimension creation");
        let ga = self.geometry_of(ca).cloned();
        let gb = self.geometry_of(cb).cloned();
        let (Some(ga), Some(gb)) = (ga, gb) else {
            return check_status(EngineStatus::InvalidViewCurve, &op).map(|()| EntityId(0));
        };
        self.check_on_sheet(sheet, ca, &op)?;
        let p1 = self.to_paper(start.coordinate());
        let p2 = self.to_paper(end.coordinate());
        let q = self.to_paper(placement.coordinate());
        if p1.distance_to(p2) < AXIS_TOLERANCE {
            return check_status(EngineStatus::Failed, &op).map(|()| EntityId(0));
        }
        let kind = DimensionKind::Linear {
            start: Attachment {
                curve: ca,
                role: role_of(&ga, p1),
            },
            end: Attachment {
                curve: cb,
                role: role_of(&gb, p2),
            },
            aligned,
            horizontal: linear_is_horizontal(p1, p2, q),
        };
        self.push_dimension(sheet, ca.view, kind, q, false)
    }

    /// Adds an angular dimension between two different straight curves of one view; the
    /// placement point picks the sector measured.
    pub fn add_angular_dimension(
        &mut self,
        sheet: SheetId,
        first: Option<CurveRef>,
        second: Option<CurveRef>,
        placement: Option<&DrawingPoint>,
    ) -> DrawingResult<EntityId> {
        let a = self.curve_arg(first, "the first line is missing or not a view curve")?;
        let b = self.curve_arg(second, "the second line is missing or not a view curve")?;
        let placement = Self::point_arg(placement, "the placement point is missing")?;
        let lines = self.curve_type(a)? == ViewCurveTypes::Line
            && self.curve_type(b)? == ViewCurveTypes::Line;
        if a.view != b.view || a.handle == b.handle || !lines {
            return Err(DrawingError::bad_call(
                "angular dimension: both curves must be different straight lines of one view",
            ));
        }
        let op = "angular dimension creation";
        self.check_on_sheet(sheet, a, op)?;
        let q = self.to_paper(placement.coordinate());
        let kind = DimensionKind::Angular {
            first: a,
            second: b,
        };
        let probe = Dimension {
            id: EntityId(0),
            view: a.view,
            kind: kind.clone(),
            placement: q,
            automatic: false,
            user_placed: false,
            last_value: 0.0,
            text_override: None,
            pieces: Vec::new(),
        };
        if self.measure(&probe).is_none() {
            // Parallel lines have no angle.
            return check_status(EngineStatus::Failed, op).map(|()| EntityId(0));
        }
        self.push_dimension(sheet, a.view, kind, q, false)
    }

    /// Checks a round curve (circle, arc, or a spline with a centre) for a radius-like
    /// dimension.
    fn round_curve(
        &self,
        sheet: SheetId,
        curve: Option<CurveRef>,
        placement: Option<&DrawingPoint>,
        what: &str,
        allow_circle: bool,
    ) -> DrawingResult<(CurveRef, Point2)> {
        let c = self.curve_arg(
            curve,
            &format!("{what} dimension: the curve is missing or not a view curve"),
        )?;
        let placement = Self::point_arg(placement, "the placement point is missing")?;
        let t = self.curve_type(c)?;
        let ok = match t {
            ViewCurveTypes::Arc | ViewCurveTypes::Spline => true,
            ViewCurveTypes::Circle => allow_circle,
            _ => false,
        };
        if !ok {
            return Err(DrawingError::bad_call(if allow_circle {
                format!("{what} dimension: the curve must be a circle, an arc or a circular spline")
            } else {
                format!("{what} dimension: the curve must be an arc or an arc-like spline")
            }));
        }
        let op = format!("{what} dimension creation");
        self.check_on_sheet(sheet, c, &op)?;
        if let Some(ViewGeometry::Spline { center: None, .. }) = self.geometry_of(c) {
            return Err(DrawingError::bad_call(format!(
                "{what} dimension: the spline has no circular or arc shape"
            )));
        }
        Ok((c, self.to_paper(placement.coordinate())))
    }

    /// Adds a radius dimension to a circle, arc or arc-like spline.
    pub fn add_radial_dimension(
        &mut self,
        sheet: SheetId,
        curve: Option<CurveRef>,
        placement: Option<&DrawingPoint>,
    ) -> DrawingResult<EntityId> {
        let (c, q) = self.round_curve(sheet, curve, placement, "radius", true)?;
        self.push_dimension(sheet, c.view, DimensionKind::Radius { curve: c }, q, false)
    }

    /// Adds a diameter dimension to a circle, arc or arc-like spline.
    pub fn add_diameter_dimension(
        &mut self,
        sheet: SheetId,
        curve: Option<CurveRef>,
        placement: Option<&DrawingPoint>,
    ) -> DrawingResult<EntityId> {
        let (c, q) = self.round_curve(sheet, curve, placement, "diameter", true)?;
        self.push_dimension(
            sheet,
            c.view,
            DimensionKind::Diameter { curve: c },
            q,
            false,
        )
    }

    /// Adds an arc-length dimension to an arc or arc-like spline (a circle is refused).
    pub fn add_arc_length_dimension(
        &mut self,
        sheet: SheetId,
        curve: Option<CurveRef>,
        placement: Option<&DrawingPoint>,
    ) -> DrawingResult<EntityId> {
        let (c, q) = self.round_curve(sheet, curve, placement, "arc length", false)?;
        self.push_dimension(
            sheet,
            c.view,
            DimensionKind::ArcLength { curve: c },
            q,
            false,
        )
    }

    /// Adds a jogged radius dimension: the leader starts at the overridden centre and jogs
    /// at the jog point.
    pub fn add_jogged_radius_dimension(
        &mut self,
        sheet: SheetId,
        curve: Option<CurveRef>,
        center_override: Option<&DrawingPoint>,
        placement: Option<&DrawingPoint>,
        jog: Option<&DrawingPoint>,
    ) -> DrawingResult<EntityId> {
        let c = self.curve_arg(
            curve,
            "jogged radius dimension: the curve is missing or not a view curve",
        )?;
        let center = Self::point_arg(center_override, "the centre override point is missing")?;
        let placement = Self::point_arg(placement, "the placement point is missing")?;
        let jog = Self::point_arg(jog, "the jog point is missing")?;
        if !matches!(
            self.curve_type(c)?,
            ViewCurveTypes::Arc | ViewCurveTypes::Circle | ViewCurveTypes::Spline
        ) {
            return Err(DrawingError::bad_call(
                "jogged radius dimension: the curve must be a circle, an arc or a circular spline",
            ));
        }
        let op = "jogged radius dimension creation";
        self.check_on_sheet(sheet, c, op)?;
        if let Some(ViewGeometry::Spline { center: None, .. }) = self.geometry_of(c) {
            return check_status(EngineStatus::InvalidViewCurve, op).map(|()| EntityId(0));
        }
        let kind = DimensionKind::JoggedRadius {
            curve: c,
            center_override: self.to_paper(center.coordinate()),
            jog: self.to_paper(jog.coordinate()),
        };
        let q = self.to_paper(placement.coordinate());
        self.push_dimension(sheet, c.view, kind, q, false)
    }

    /// Adds a curve min-max dimension between two different curves of one view that are not
    /// both lines. Each curve takes its minimum- or maximum-distance point, whichever is
    /// nearer its mid-parameter point. With a line involved the value is the distance of the
    /// other curve's point from that line; otherwise the distance between the two points.
    pub fn add_curve_min_max_dimension(
        &mut self,
        sheet: SheetId,
        first: Option<CurveRef>,
        second: Option<CurveRef>,
        placement: Option<&DrawingPoint>,
    ) -> DrawingResult<EntityId> {
        let a = self.curve_arg(first, "the first curve is missing or not a view curve")?;
        let b = self.curve_arg(second, "the second curve is missing or not a view curve")?;
        let placement = Self::point_arg(placement, "the placement point is missing")?;
        let both_lines = self.curve_type(a)? == ViewCurveTypes::Line
            && self.curve_type(b)? == ViewCurveTypes::Line;
        if a.view != b.view || a.handle == b.handle || both_lines {
            return Err(DrawingError::bad_call(
                "curve min-max dimension: the curves must be different curves of one view, not two lines",
            ));
        }
        let op = "curve min-max dimension creation";
        self.check_on_sheet(sheet, a, op)?;
        let q = self.to_paper(placement.coordinate());
        let kind = DimensionKind::CurveMinMax {
            first: a,
            second: b,
        };
        self.push_dimension(sheet, a.view, kind, q, false)
    }

    /// Whether two dimension ends lie on the two silhouette edges of one cylindrical face
    /// (the dimension then measures a diameter seen from the side).
    pub(crate) fn ends_on_one_cylinder(&self, start: Attachment, end: Attachment) -> bool {
        use crate::projection::CurveOrigin;
        if start.curve.view != end.curve.view || start.curve.handle == end.curve.handle {
            return false;
        }
        let Ok(view) = self.view(start.curve.view) else {
            return false;
        };
        let origin = |a: Attachment| view.attached(a.curve.handle).map(|(_, o)| o);
        let (
            Some(CurveOrigin::Silhouette { body, face }),
            Some(CurveOrigin::Silhouette {
                body: body2,
                face: face2,
            }),
        ) = (origin(start), origin(end))
        else {
            return false;
        };
        if body != body2 || face != face2 {
            return false;
        }
        self.view_bodies(view).get(body).is_some_and(|(b, _)| {
            b.topology()
                .face(face)
                .is_some_and(|f| matches!(f.surface, cw_geom::Surface::Cylinder(_)))
        })
    }

    /// The text a dimension shows.
    pub fn dimension_text(&self, id: EntityId) -> DrawingResult<String> {
        let d = self.dimension(id)?;
        let value = self.dimension_value_of(d);
        if matches!(d.kind, DimensionKind::Angular { .. }) {
            let shown = self.settings.format_angle(value);
            return Ok(match &d.text_override {
                Some(t) => t.replace("<>", &shown),
                None => shown,
            });
        }
        // Model size in mm, then the document unit.
        let mm = value * crate::units::drawing_length_unit_mm(self.standard());
        let shown = self.settings.format_paper_length(mm);
        if let Some(t) = &d.text_override {
            return Ok(t.replace("<>", &shown));
        }
        Ok(match d.kind {
            DimensionKind::Diameter { .. } => format!("\u{2300}{shown}"),
            DimensionKind::Linear { start, end, .. } if self.ends_on_one_cylinder(start, end) => {
                format!("\u{2300}{shown}")
            }
            DimensionKind::Radius { .. } | DimensionKind::JoggedRadius { .. } => {
                format!("R{shown}")
            }
            _ => shown,
        })
    }
}

/// The closest point of a round curve to a point: on a circle the point at the placement's
/// angle; on an arc the same point when that angle lies in its sweep, otherwise the nearer
/// end; on an arc-like spline the closest point of its drawn points.
fn chord_point(g: &ViewGeometry, c: Point2, r: f64, p: Point2) -> Point2 {
    let u = (p - c).try_normalized().unwrap_or(Vector2::X);
    match g {
        ViewGeometry::Arc {
            start_angle,
            end_angle,
            ..
        } => {
            use std::f64::consts::TAU;
            let a = u.y.atan2(u.x);
            let into = (a - start_angle).rem_euclid(TAU);
            if into <= end_angle - start_angle {
                return c + u * r;
            }
            let at = |t: f64| c + Vector2::new(t.cos(), t.sin()) * r;
            let (s, e) = (at(*start_angle), at(*end_angle));
            if p.distance_to(s) <= p.distance_to(e) {
                s
            } else {
                e
            }
        }
        ViewGeometry::Spline { points, .. } if points.len() >= 2 => {
            let mut best = points[0];
            for w in points.windows(2) {
                let (a, b) = (w[0], w[1]);
                let ab = b - a;
                let l = ab.dot(ab);
                let t = if l > 0.0 {
                    ((p - a).dot(ab) / l).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let q = a + ab * t;
                if p.distance_to(q) < p.distance_to(best) {
                    best = q;
                }
            }
            best
        }
        _ => c + u * r,
    }
}

/// A piece the view's breaks leave of a curve, moved to where it is drawn, with its shift.
fn placed_piece(
    g: &ViewGeometry,
    breaks: &crate::view::BreakMap,
    index: usize,
) -> Option<(ViewGeometry, Vector2)> {
    placed_piece_of(crate::render::apply_breaks(g, breaks).get(index)?, breaks)
}

/// The drawn piece of a curve nearest a sheet point: its index among the pieces the breaks
/// leave, the piece where it is drawn, and its shift.
fn nearest_piece(
    g: &ViewGeometry,
    breaks: &crate::view::BreakMap,
    near: Point2,
) -> Option<(usize, ViewGeometry, Vector2)> {
    let pieces = crate::render::apply_breaks(g, breaks);
    (0..pieces.len())
        .filter_map(|i| {
            let (placed, shift) = placed_piece_of(&pieces[i], breaks)?;
            Some((placed.distance_to(near), i, placed, shift))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, i, p, s)| (i, p, s))
}

fn placed_piece_of(
    piece: &ViewGeometry,
    breaks: &crate::view::BreakMap,
) -> Option<(ViewGeometry, Vector2)> {
    let on = piece.point_at(0.5)?;
    let shift = breaks.map(on) - on;
    Some((piece.translated(shift), shift))
}

/// The radius (paper mm) of a round curve: arcs and circles exactly, an arc-like spline by
/// the mean distance of its points from its centre.
fn round_radius(g: &ViewGeometry) -> Option<f64> {
    match g {
        ViewGeometry::Arc { radius, .. } | ViewGeometry::Circle { radius, .. } => Some(*radius),
        ViewGeometry::Spline {
            points,
            center: Some(c),
            ..
        } if !points.is_empty() => {
            Some(points.iter().map(|p| p.distance_to(*c)).sum::<f64>() / points.len() as f64)
        }
        _ => None,
    }
}

/// Primitives of one dimension (paper mm).
pub(crate) fn dimension_shapes(
    drawing: &Drawing,
    d: &Dimension,
    style: &DimensionStyle,
    painter: &crate::render::Painter<'_>,
    breaks: &crate::view::BreakMap,
) -> Vec<crate::render::Primitive> {
    use crate::render::{Primitive, TextAnchor, angle_of, arrowhead, line, readable};
    // What a dimension measures is taken where its view draws it: points through the
    // view's breaks, curves moved with the shift at a point on them. The placement point is
    // where the dimension was put on the sheet, as it is.
    let attachment = |a| drawing.attachment_point(a).map(|p| breaks.map(p));
    // a curve cut by breaks is measured on one drawn piece: the one nearest where the curve
    // was picked (or, with no pick, the placement point), and moves with that piece's shift
    // the drawn piece itself (moved to where it is drawn) and the whole curve moved with it
    let drawn = |c, k: usize| {
        drawing.geometry_of(c).map(|g| {
            if breaks.is_empty() {
                return (g.clone(), g.clone());
            }
            // the piece picked, while the breaks still leave it; otherwise the piece
            // nearest the placement point
            let picked = d
                .pieces
                .get(k)
                .copied()
                .flatten()
                .and_then(|i| placed_piece(g, breaks, i));
            picked
                .or_else(|| nearest_piece(g, breaks, d.placement).map(|(_, p, s)| (p, s)))
                .map_or_else(
                    || (g.clone(), g.clone()),
                    |(placed, shift)| (placed, g.translated(shift)),
                )
        })
    };
    let geometry = |c, k: usize| drawn(c, k).map(|(_, whole)| whole);
    let ds = &drawing.settings.annotation_settings.dimension_settings;
    let stroke = painter.stroke(&ds.all_dimension);
    let ext_stroke = painter.stroke(&ds.edge_extension);
    let color = ds.all_dimension.color;
    let gap = ds.gap_distance() * crate::units::drawing_length_unit_mm(drawing.standard());
    let text = drawing.dimension_text(d.id).unwrap_or_default();
    let th = style.text_height;
    let mut out = Vec::new();
    let label = |out: &mut Vec<Primitive>, at: Point2, along: f64| {
        let (angle, pos) = if style.text_above {
            let a = readable(along);
            let n = Vector2::new(-a.sin(), a.cos());
            (a, at + n * style.text_gap)
        } else {
            (0.0, at - Vector2::new(0.0, th / 2.0))
        };
        out.push(painter.text(pos, th, angle, text.clone(), color, TextAnchor::Center));
    };
    // A dimension line between a and b with arrows pointing outward at both ends.
    let dim_line = |out: &mut Vec<Primitive>, a: Point2, b: Point2| {
        let dir = (b - a).try_normalized().unwrap_or(Vector2::X);
        out.push(line(a, b, &stroke));
        out.push(arrowhead(a, -dir, style.arrow, color));
        out.push(arrowhead(b, dir, style.arrow, color));
    };
    let ext = |out: &mut Vec<Primitive>, from: Point2, to: Point2| {
        let v = to - from;
        let len = v.length();
        if len <= gap {
            return;
        }
        let u = v / len;
        out.push(line(
            from + u * gap,
            to + u * style.extension_beyond,
            &ext_stroke,
        ));
    };
    match &d.kind {
        DimensionKind::Linear {
            start,
            end,
            aligned,
            horizontal,
        } => {
            let (Some(p), Some(q)) = (attachment(start), attachment(end)) else {
                return out;
            };
            let dir = if *aligned {
                (q - p).try_normalized().unwrap_or(Vector2::X)
            } else if *horizontal {
                Vector2::X
            } else {
                Vector2::Y
            };
            let n = dir.perp();
            let off = |x: Point2| n * (d.placement - x).dot(n);
            let a = p + off(p);
            let b = q + off(q);
            ext(&mut out, p, a);
            ext(&mut out, q, b);
            dim_line(&mut out, a, b);
            label(&mut out, a.midpoint(b), angle_of(dir));
        }
        DimensionKind::Ordinate { point, along_x, .. } => {
            let Some(p) = attachment(point) else {
                return out;
            };
            let end = if *along_x {
                Point2::new(p.x, d.placement.y)
            } else {
                Point2::new(d.placement.x, p.y)
            };
            ext(&mut out, p, end);
            let along = if *along_x {
                std::f64::consts::FRAC_PI_2
            } else {
                0.0
            };
            label(&mut out, end, along);
        }
        DimensionKind::Angular { first, second } => {
            let (Some(g1), Some(g2)) = (geometry(*first, 0), geometry(*second, 1)) else {
                return out;
            };
            let (Some((a1, u1)), Some((a2, u2))) = (line_of(&g1), line_of(&g2)) else {
                return out;
            };
            let cross = u1.x * u2.y - u1.y * u2.x;
            if cross.abs() < 1e-12 {
                return out;
            }
            let dd = a2 - a1;
            let x = a1 + u1 * ((dd.x * u2.y - dd.y * u2.x) / cross);
            let r = x.distance_to(d.placement).max(style.arrow * 2.0);
            let w = d.placement - x;
            let s1 = if (w.x * u2.y - w.y * u2.x) / cross < 0.0 {
                -1.0
            } else {
                1.0
            };
            let s2 = if (u1.x * w.y - u1.y * w.x) / cross < 0.0 {
                -1.0
            } else {
                1.0
            };
            let (d1, d2) = (u1 * s1, u2 * s2);
            let (t1, t2) = (angle_of(d1), angle_of(d2));
            // Counter-clockwise from the smaller-sweep side.
            let sweep = (t2 - t1).rem_euclid(std::f64::consts::TAU);
            let (sa, ea) = if sweep <= std::f64::consts::PI {
                (t1, t1 + sweep)
            } else {
                (t2, t2 + std::f64::consts::TAU - sweep)
            };
            out.push(Primitive::Shape {
                geometry: ViewGeometry::Arc {
                    center: x,
                    radius: r,
                    start_angle: sa,
                    end_angle: ea,
                },
                stroke: stroke.clone(),
            });
            let at = |t: f64| x + Vector2::new(t.cos(), t.sin()) * r;
            let tangent = |t: f64| Vector2::new(-t.sin(), t.cos());
            out.push(arrowhead(at(sa), -tangent(sa), style.arrow, color));
            out.push(arrowhead(at(ea), tangent(ea), style.arrow, color));
            let mid = 0.5 * (sa + ea);
            label(&mut out, at(mid), mid + std::f64::consts::FRAC_PI_2);
        }
        DimensionKind::Radius { curve }
        | DimensionKind::Diameter { curve }
        | DimensionKind::ArcLength { curve }
        | DimensionKind::JoggedRadius { curve, .. } => {
            let Some(g) = geometry(*curve, 0) else {
                return out;
            };
            let Some(c) = g.center() else {
                return out;
            };
            let Some(r) = round_radius(&g) else {
                return out;
            };
            let u = (d.placement - c).try_normalized().unwrap_or(Vector2::X);
            // the chord point is the selected curve's closest point to the placement, so
            // it stays on an arc's own sweep; a diameter's far point is its mirror through
            // the centre
            let piece = drawn(*curve, 0).map_or_else(|| g.clone(), |(piece, _)| piece);
            let chord = chord_point(&piece, c, r, d.placement);
            match &d.kind {
                DimensionKind::Diameter { .. } => {
                    let b = chord;
                    let a = c - (chord - c);
                    dim_line(&mut out, a, b);
                    if d.placement.distance_to(c) > r {
                        out.push(line(b, d.placement, &stroke));
                    }
                    label(&mut out, d.placement, angle_of(u));
                }
                DimensionKind::Radius { .. } => {
                    let tip = chord;
                    let tail = if d.placement.distance_to(c) > r {
                        d.placement
                    } else {
                        c
                    };
                    out.push(line(tail, tip, &stroke));
                    out.push(line(c, tip, &stroke));
                    // the arrow lies along the radial line from the centre to the tip (the
                    // tip may be an arc's end, off the line toward the label)
                    let along = (tip - c).try_normalized().unwrap_or(u);
                    out.push(arrowhead(tip, along, style.arrow, color));
                    label(&mut out, d.placement, angle_of(u));
                }
                DimensionKind::JoggedRadius {
                    center_override,
                    jog,
                    ..
                } => {
                    let u = (d.placement - c).try_normalized().unwrap_or(Vector2::X);
                    let tip = c + u * r;
                    // Override centre to the jog, a 45 degree jog, then on to the curve.
                    let (c45, s45) = (
                        std::f64::consts::FRAC_1_SQRT_2,
                        std::f64::consts::FRAC_1_SQRT_2,
                    );
                    let slant = Vector2::new(u.x * c45 - u.y * s45, u.x * s45 + u.y * c45);
                    let j2 = *jog + slant * style.arrow;
                    out.push(line(*center_override, *jog, &stroke));
                    out.push(line(*jog, j2, &stroke));
                    out.push(line(j2, tip, &stroke));
                    out.push(arrowhead(tip, u, style.arrow, color));
                    label(&mut out, d.placement, angle_of(u));
                }
                _ => {
                    // Arc length: a concentric arc through the placement point, with
                    // extension lines from the arc ends and the arc symbol with the text.
                    let rr = d.placement.distance_to(c);
                    if let (Some(s), Some(e)) = (g.start_point(), g.end_point()) {
                        let us = (s - c).try_normalized().unwrap_or(Vector2::X);
                        let ue = (e - c).try_normalized().unwrap_or(Vector2::X);
                        ext(&mut out, s, c + us * rr);
                        ext(&mut out, e, c + ue * rr);
                        let (sa, ea) = (angle_of(us), angle_of(ue));
                        let ea = sa + (ea - sa).rem_euclid(std::f64::consts::TAU);
                        out.push(Primitive::Shape {
                            geometry: ViewGeometry::Arc {
                                center: c,
                                radius: rr,
                                start_angle: sa,
                                end_angle: ea,
                            },
                            stroke: stroke.clone(),
                        });
                        let tangent = |t: f64| Vector2::new(-t.sin(), t.cos());
                        out.push(arrowhead(c + us * rr, -tangent(sa), style.arrow, color));
                        out.push(arrowhead(c + ue * rr, tangent(ea), style.arrow, color));
                    }
                    label(
                        &mut out,
                        d.placement,
                        angle_of(u) + std::f64::consts::FRAC_PI_2,
                    );
                    // The arc symbol: before the text on ISO, above it on ASME.
                    let w = crate::render::text_width_mm(&painter.font(), false, false, &text, th);
                    let center = if style.text_above {
                        d.placement - Vector2::new(w / 2.0 + th * 0.6, -th * 0.6)
                    } else {
                        d.placement + Vector2::new(0.0, th * 0.9)
                    };
                    out.push(Primitive::Shape {
                        geometry: ViewGeometry::Arc {
                            center,
                            radius: th * 0.4,
                            start_angle: 0.0,
                            end_angle: std::f64::consts::PI,
                        },
                        stroke: stroke.clone(),
                    });
                }
            }
        }
        DimensionKind::CurveMinMax { first, second } => {
            let (Some(a), Some(b)) = (geometry(*first, 0), geometry(*second, 1)) else {
                return out;
            };
            let Some((p, q)) = min_max_points(&a, &b) else {
                return out;
            };
            let (from, to) = match (line_of(&a), line_of(&b)) {
                (Some(l), None) => (l.0 + l.1 * (q - l.0).dot(l.1), q),
                (None, Some(l)) => (p, l.0 + l.1 * (p - l.0).dot(l.1)),
                _ => (p, q),
            };
            let dir = (to - from).try_normalized().unwrap_or(Vector2::X);
            let n = dir.perp();
            let off = n * (d.placement - from).dot(n);
            ext(&mut out, from, from + off);
            ext(&mut out, to, to + off);
            dim_line(&mut out, from + off, to + off);
            label(&mut out, (from + off).midpoint(to + off), angle_of(dir));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{DrawingUnitTypes, ViewOrientationTypes};
    use crate::model::{ModelBody, StaticModel};

    fn plate_drawing() -> (Drawing, SheetId, ViewId) {
        // A 10 x 6 x 2 cm block with a round boss of radius 1 cm on its front face.
        let mut model = StaticModel::new("Plate");
        for (i, body) in crate::test_support::block_and_boss(10.0, 6.0, 2.0, 1.0)
            .into_iter()
            .enumerate()
        {
            model = model.with_body(ModelBody::new(format!("b{i}"), "c", body));
        }
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(150.0, 150.0)));
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        (d, s, v)
    }

    fn lines(d: &Drawing, v: ViewId) -> Vec<CurveRef> {
        d.view_curves(v)
            .unwrap()
            .into_iter()
            .filter(|c| d.curve_type(*c).unwrap() == ViewCurveTypes::Line)
            .collect()
    }

    /// The radial dimension tip drawn for a circle cut by a break: placed at x 150, picked
    /// where `picks` says.
    #[test]
    fn the_chord_point_stays_on_the_selected_arc() {
        let c = Point2::new(10.0, 10.0);
        let quarter = ViewGeometry::Arc {
            center: c,
            radius: 5.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::FRAC_PI_2,
        };
        // directly left of the centre: no arc there, the nearer end (90 degrees) is closest
        let q = chord_point(&quarter, c, 5.0, Point2::new(0.0, 10.0));
        assert!(q.distance_to(Point2::new(10.0, 15.0)) < 1e-12, "{q:?}");
        // below and to the right: the 0 degree end
        let q = chord_point(&quarter, c, 5.0, Point2::new(20.0, 0.0));
        assert!(q.distance_to(Point2::new(15.0, 10.0)) < 1e-12, "{q:?}");
        // inside the sweep: the point at the placement's angle
        let q = chord_point(&quarter, c, 5.0, Point2::new(20.0, 20.0));
        let h = 5.0 * std::f64::consts::FRAC_1_SQRT_2;
        assert!(
            q.distance_to(Point2::new(10.0 + h, 10.0 + h)) < 1e-12,
            "{q:?}"
        );
        // a whole circle: always at the placement's angle
        let circle = ViewGeometry::Circle {
            center: c,
            radius: 5.0,
        };
        let q = chord_point(&circle, c, 5.0, Point2::new(0.0, 10.0));
        assert!(q.distance_to(Point2::new(5.0, 10.0)) < 1e-12, "{q:?}");
    }

    fn radial_tip_on_a_broken_circle(picks: &[Point2]) -> Point2 {
        radial_tip_on_a_broken_circle_placed(picks, Point2::new(150.0, 150.0), Vector2::ZERO)
    }

    fn radial_tip_on_a_broken_circle_placed(
        picks: &[Point2],
        placement: Point2,
        moved: Vector2,
    ) -> Point2 {
        radial_leader_on_a_broken_circle(picks, placement, moved).0
    }

    /// The radial dimension's tip, the start of its centre-to-tip line, and the direction
    /// its arrowhead points (from its base to its tip).
    fn radial_leader_on_a_broken_circle(
        picks: &[Point2],
        placement: Point2,
        moved: Vector2,
    ) -> (Point2, Point2, Vector2) {
        // a cylinder of radius 9 cm seen along its axis at 1:1: a circle of 90 mm about x 200
        let cylinder = cw_brep::TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                cw_math::Point3::new(0.0, 0.0, 0.0),
                9.0,
                cw_math::Point3::new(0.0, 0.0, 1.0),
                9.0,
            )
            .unwrap();
        let model = StaticModel::new("Disc").with_body(ModelBody::new("b", "c", cylinder));
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 150.0)));
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        let circle = d
            .view_curves(v)
            .unwrap()
            .into_iter()
            .find(|c| d.curve_type(*c).unwrap() == ViewCurveTypes::Circle)
            .unwrap();
        let (lo, hi) = d.view(v).unwrap().extent_mm().unwrap();
        assert!((lo.x - 110.0).abs() < 1e-6 && (hi.x - 290.0).abs() < 1e-6);
        let view = d.view_mut(v).unwrap();
        view.set_break_windows(&[(120.0, 280.0)], true);
        view.break_gap = 6.0;
        let id = d
            .add_radial_dimension(s, Some(circle), Some(&DrawingPoint::create(placement)))
            .unwrap();
        d.set_dimension_picks(id, picks).unwrap();
        if moved != Vector2::ZERO {
            d.move_view_by(v, moved).unwrap();
        }
        let pic = d.render_sheet(s).unwrap();
        let dims = pic
            .layers
            .iter()
            .find(|l| l.name == crate::render::layers::DIMENSIONS)
            .unwrap();
        // the leader runs from the centre to the tip on the curve: the tip is the end of the
        // line that is not the centre, 90 mm from it
        let (centre, tip) = dims
            .primitives
            .iter()
            .find_map(|p| match p {
                crate::render::Primitive::Shape {
                    geometry: ViewGeometry::Line { start, end },
                    ..
                } if (start.distance_to(*end) - 90.0).abs() < 1e-6 => Some((*start, *end)),
                _ => None,
            })
            .unwrap();
        let arrow = dims
            .primitives
            .iter()
            .find_map(|p| match p {
                crate::render::Primitive::Fill { points, .. }
                    if points.len() == 3 && points[0].distance_to(tip) < 1e-9 =>
                {
                    Some(points[0] - points[1].midpoint(points[2]))
                }
                _ => None,
            })
            .unwrap();
        (tip, centre, arrow)
    }

    #[test]
    fn a_radial_dimension_measures_the_piece_of_a_broken_circle_it_was_picked_on() {
        // the right arc, drawn at x 126..136: its tip is drawn at 136
        let tip = radial_tip_on_a_broken_circle(&[Point2::new(136.0, 150.0)]);
        assert!(tip.distance_to(Point2::new(136.0, 150.0)) < 1e-6, "{tip:?}");
        // picked on the left arc instead: the leader leaves the uncut centre for x 110
        let tip = radial_tip_on_a_broken_circle(&[Point2::new(110.0, 150.0)]);
        assert!(tip.distance_to(Point2::new(110.0, 150.0)) < 1e-6, "{tip:?}");
        // no pick: the piece nearest the placement point, the right arc
        let tip = radial_tip_on_a_broken_circle(&[]);
        assert!(tip.distance_to(Point2::new(136.0, 150.0)) < 1e-6, "{tip:?}");
    }

    #[test]
    fn a_radial_dimension_stays_on_its_piece_when_the_view_moves() {
        // picked on the right arc (drawn at x 126..136) and placed at x 100, nearer the left
        // arc; the view and the dimension move 40 mm right: the tip is still the right
        // arc's, now at x 176 (the old pick point, 136, is now nearer the left arc at 150)
        let tip = radial_tip_on_a_broken_circle_placed(
            &[Point2::new(136.0, 150.0)],
            Point2::new(100.0, 150.0),
            Vector2::new(40.0, 0.0),
        );
        assert!(tip.distance_to(Point2::new(176.0, 150.0)) < 1e-6, "{tip:?}");
    }

    #[test]
    fn a_radial_tip_placed_beyond_its_arc_sits_on_the_arc_end() {
        // the right arc, drawn at x 126..136, is the circle about x 46 (once shifted) from
        // about -27 to 27 degrees; placed straight above that centre, the closest point of
        // the arc is its upper end, at x 126 and 150 + sqrt(90^2 - 80^2)
        let tip = radial_tip_on_a_broken_circle_placed(
            &[Point2::new(136.0, 150.0)],
            Point2::new(46.0, 300.0),
            Vector2::ZERO,
        );
        let up = (90.0f64 * 90.0 - 80.0 * 80.0).sqrt();
        // the arrow lies along the radial line from the centre to that end, not along the
        // vertical from the centre to the label
        let (_, centre, arrow) = radial_leader_on_a_broken_circle(
            &[Point2::new(136.0, 150.0)],
            Point2::new(46.0, 300.0),
            Vector2::ZERO,
        );
        let radial = (tip - centre).try_normalized().unwrap();
        let arrow = arrow.try_normalized().unwrap();
        assert!((arrow - radial).length() < 1e-9, "{arrow:?} {radial:?}");
        assert!(
            tip.distance_to(Point2::new(126.0, 150.0 + up)) < 1e-6,
            "{tip:?}"
        );
    }

    #[test]
    fn dimension_styles_of_the_standards() {
        let iso = DimensionStyle::of(DrawingStandardTypes::Iso);
        assert_eq!(
            (
                iso.baseline_spacing,
                iso.extension_offset,
                iso.extension_beyond,
                iso.text_height,
                iso.arrow,
                iso.text_gap,
                iso.scale
            ),
            (10.0, 2.0, 2.0, 3.5, 3.5, 1.5, 1.0)
        );
        assert!(iso.text_above);
        assert_eq!((iso.decimals, iso.angular_decimals), (2, 2));
        assert_eq!(iso.tolerance_text_scale, 0.714);
        assert_eq!(iso.alternate_unit_factor, 0.039_370_1);
        let asme = DimensionStyle::of(DrawingStandardTypes::Asme);
        let inch = |mm: f64| mm / 25.4;
        for (mm, inches) in [
            (asme.baseline_spacing, 0.5),
            (asme.extension_offset, 0.05),
            (asme.extension_beyond, 0.1),
            (asme.text_height, 0.12),
            (asme.arrow, 0.12),
            (asme.text_gap, 0.06),
        ] {
            assert!((inch(mm) - inches).abs() < 1e-12);
        }
        assert!(!asme.text_above);
        assert_eq!((asme.decimals, asme.angular_decimals), (4, 2));
        assert_eq!(asme.tolerance_text_scale, 1.0);
        assert_eq!(asme.alternate_unit_factor, 25.4);
        assert_eq!(asme.scale, 1.0);
    }

    #[test]
    fn horizontal_or_vertical_follows_the_placement() {
        let p1 = Point2::new(0.0, 0.0);
        let p2 = Point2::new(10.0, 5.0);
        assert!(linear_is_horizontal(p1, p2, Point2::new(5.0, 20.0)));
        assert!(!linear_is_horizontal(p1, p2, Point2::new(20.0, 2.0)));
        // Between on both axes or outside on both: horizontal.
        assert!(linear_is_horizontal(p1, p2, Point2::new(5.0, 2.0)));
        assert!(linear_is_horizontal(p1, p2, Point2::new(20.0, 20.0)));
        // Shared coordinates decide when the placement does not.
        assert!(!linear_is_horizontal(
            p1,
            Point2::new(0.0, 5.0),
            Point2::new(5.0, 2.0)
        ));
        assert!(linear_is_horizontal(
            p1,
            Point2::new(10.0, 0.0),
            Point2::new(20.0, 2.0)
        ));
        // Equal to an endpoint is not between: x = 10 is outside, y = 2 between, so
        // vertical; y = 5 is outside too, which leaves the default.
        assert!(!linear_is_horizontal(p1, p2, Point2::new(10.0, 2.0)));
        assert!(linear_is_horizontal(p1, p2, Point2::new(10.0, 5.0)));
    }

    #[test]
    fn linear_dimensions_measure_model_size_and_follow_the_view() {
        let (mut d, s, v) = plate_drawing();
        let ls = lines(&d, v);
        // The bottom edge of the front view: 100 mm long at 1:1.
        let bottom = ls
            .iter()
            .copied()
            .find(|c| {
                let a = d.curve_start_point(*c).unwrap().coordinate();
                let b = d.curve_end_point(*c).unwrap().coordinate();
                (a.y - b.y).abs() < 1e-9 && (b.x - a.x).abs() > 90.0 && a.y < 150.0
            })
            .unwrap();
        let a = d.curve_start_point(bottom).unwrap();
        let b = d.curve_end_point(bottom).unwrap();
        let place = DrawingPoint::create(Point2::new(150.0, 100.0));
        let id = d
            .add_linear_dimension(s, Some(&a), Some(&b), Some(&place), false)
            .unwrap();
        assert_eq!(d.dimension_type(id).unwrap(), DrawingDimensionTypes::Linear);
        assert!((d.dimension_value(id).unwrap() - 100.0).abs() < 1e-6);
        assert_eq!(d.dimension_text(id).unwrap(), "100");
        // At 1:2 the paper is half the size, the value is still the model size.
        d.set_view_scale(v, 0.5).unwrap();
        assert!((d.dimension_value(id).unwrap() - 100.0).abs() < 1e-6);
        // Standalone points are refused for the ends.
        let free = DrawingPoint::create(Point2::new(1.0, 1.0));
        let e = d
            .add_linear_dimension(s, Some(&free), Some(&b), Some(&place), true)
            .unwrap_err();
        assert!(e.message().starts_with("aligned dimension"));
        assert!(
            d.add_linear_dimension(s, None, Some(&b), Some(&place), false)
                .is_err()
        );
        assert!(
            d.add_linear_dimension(s, Some(&a), Some(&b), None, false)
                .is_err()
        );
        assert_eq!(d.dimension_count(s).unwrap(), 1);
        assert!(d.dimension_item(s, 1).is_err());
    }

    #[test]
    fn round_and_angular_dimensions() {
        let (mut d, s, v) = plate_drawing();
        let circle = d
            .view_curves(v)
            .unwrap()
            .into_iter()
            .find(|c| d.curve_type(*c).unwrap() == ViewCurveTypes::Circle)
            .unwrap();
        let place = DrawingPoint::create(Point2::new(200.0, 200.0));
        let r = d
            .add_radial_dimension(s, Some(circle), Some(&place))
            .unwrap();
        assert!((d.dimension_value(r).unwrap() - 10.0).abs() < 1e-6);
        assert_eq!(d.dimension_text(r).unwrap(), "R10");
        let dia = d
            .add_diameter_dimension(s, Some(circle), Some(&place))
            .unwrap();
        assert!((d.dimension_value(dia).unwrap() - 20.0).abs() < 1e-6);
        assert_eq!(d.dimension_text(dia).unwrap(), "\u{2300}20");
        let e = d
            .add_arc_length_dimension(s, Some(circle), Some(&place))
            .unwrap_err();
        assert!(e.message().contains("arc"));
        let ls = lines(&d, v);
        assert!(
            d.add_radial_dimension(s, Some(ls[0]), Some(&place))
                .is_err()
        );
        let missing = CurveRef {
            view: v,
            handle: 9_999_999,
        };
        assert!(
            d.add_radial_dimension(s, Some(missing), Some(&place))
                .unwrap_err()
                .message()
                .contains("not a view curve")
        );
        // Two perpendicular edges: a right angle in the sector of the placement.
        let horizontal = |c: &CurveRef| {
            let a = d.curve_start_point(*c).unwrap().coordinate();
            let b = d.curve_end_point(*c).unwrap().coordinate();
            (a.y - b.y).abs() < 1e-9
        };
        let h = ls.iter().copied().find(|c| horizontal(c)).unwrap();
        let vline = ls.iter().copied().find(|c| !horizontal(c)).unwrap();
        let other_h = ls
            .iter()
            .copied()
            .find(|c| horizontal(c) && *c != h)
            .unwrap();
        let ang = d
            .add_angular_dimension(
                s,
                Some(h),
                Some(vline),
                Some(&DrawingPoint::create(Point2::new(150.0, 150.0))),
            )
            .unwrap();
        assert!((d.dimension_value(ang).unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert!(
            d.add_angular_dimension(s, Some(h), Some(h), Some(&place))
                .is_err()
        );
        assert!(
            d.add_angular_dimension(s, Some(h), Some(circle), Some(&place))
                .is_err()
        );
        // Parallel lines have no angle.
        assert!(
            d.add_angular_dimension(s, Some(h), Some(other_h), Some(&place))
                .is_err()
        );
    }

    #[test]
    fn curve_min_max_picks_the_candidate_near_each_midpoint() {
        let (mut d, s, v) = plate_drawing();
        let circle = d
            .view_curves(v)
            .unwrap()
            .into_iter()
            .find(|c| d.curve_type(*c).unwrap() == ViewCurveTypes::Circle)
            .unwrap();
        let ls = lines(&d, v);
        let left = ls
            .iter()
            .copied()
            .find(|c| {
                let a = d.curve_start_point(*c).unwrap().coordinate();
                let b = d.curve_end_point(*c).unwrap().coordinate();
                (a.x - b.x).abs() < 1e-9 && a.x < 150.0
            })
            .unwrap();
        let place = DrawingPoint::create(Point2::new(120.0, 200.0));
        let id = d
            .add_curve_min_max_dimension(s, Some(left), Some(circle), Some(&place))
            .unwrap();
        // The circle's mid-parameter point is its leftmost point, which is the minimum
        // candidate: 50 - 10 = 40 mm from the left edge.
        assert!((d.dimension_value(id).unwrap() - 40.0).abs() < 1e-3);
        assert!(
            d.add_curve_min_max_dimension(s, Some(left), Some(ls[1]), Some(&place))
                .is_err()
        );
        assert!(
            d.add_curve_min_max_dimension(s, Some(circle), Some(circle), Some(&place))
                .is_err()
        );
    }

    #[test]
    fn dimensions_follow_design_changes_and_keep_the_last_value() {
        let (mut d, s, v) = plate_drawing();
        let circle = d
            .view_curves(v)
            .unwrap()
            .into_iter()
            .find(|c| d.curve_type(*c).unwrap() == ViewCurveTypes::Circle)
            .unwrap();
        let place = DrawingPoint::create(Point2::new(200.0, 200.0));
        let r = d
            .add_radial_dimension(s, Some(circle), Some(&place))
            .unwrap();
        // A bigger boss in the design: an edit bumps the revision.
        let mut m = StaticModel::new("Plate");
        m.edit_bodies(
            crate::test_support::block_and_boss(10.0, 6.0, 2.0, 1.5)
                .into_iter()
                .enumerate()
                .map(|(i, b)| ModelBody::new(format!("b{i}"), "c", b))
                .collect(),
        );
        d.reference.as_mut().unwrap().model = m.into_ref();
        d.update_all_references().unwrap();
        assert!((d.dimension_value(r).unwrap() - 15.0).abs() < 1e-6);
    }

    #[test]
    fn every_kind_draws_with_its_text() {
        let (mut d, s, v) = plate_drawing();
        let circle = d
            .view_curves(v)
            .unwrap()
            .into_iter()
            .find(|c| d.curve_type(*c).unwrap() == ViewCurveTypes::Circle)
            .unwrap();
        let ls = lines(&d, v);
        let a = d.curve_start_point(ls[0]).unwrap();
        let b = d.curve_end_point(ls[0]).unwrap();
        let place = DrawingPoint::create(Point2::new(230.0, 230.0));
        d.add_linear_dimension(s, Some(&a), Some(&b), Some(&place), true)
            .unwrap();
        d.add_diameter_dimension(s, Some(circle), Some(&place))
            .unwrap();
        d.add_radial_dimension(s, Some(circle), Some(&place))
            .unwrap();
        let c = DrawingPoint::create(Point2::new(140.0, 140.0));
        let j = DrawingPoint::create(Point2::new(170.0, 170.0));
        d.add_jogged_radius_dimension(s, Some(circle), Some(&c), Some(&place), Some(&j))
            .unwrap();
        let pic = d.render_sheet(s).unwrap();
        let layer = pic
            .layers
            .iter()
            .find(|l| l.name == crate::render::layers::DIMENSIONS)
            .unwrap();
        let texts: Vec<&str> = layer
            .primitives
            .iter()
            .filter_map(|p| match p {
                crate::render::Primitive::Text { text, .. } => Some(text.as_str()),
                _ => None,
            })
            .collect();
        assert_eq!(texts.len(), 4);
        assert!(texts.contains(&"\u{2300}20") && texts.contains(&"R10"));
        let arrows = layer
            .primitives
            .iter()
            .filter(|p| matches!(p, crate::render::Primitive::Fill { .. }))
            .count();
        // Two each on the aligned and diameter dimensions, one each on the radii.
        assert_eq!(arrows, 6);
    }
}
