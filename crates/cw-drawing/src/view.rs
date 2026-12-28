//! Drawing views, their curves and sheet points (drawing spec §11, §12).
//!
//! A view projects the referenced design with [`crate::projection`] and places the result on
//! the sheet: the centre of the view's 2D extent sits on the view's placement point, scaled by
//! the view scale (model centimetres to paper millimetres times the scale). Curves keep their
//! handle across regeneration when they come from the same source edge or face.

use std::collections::HashMap;

use cw_brep::BRepBody;
use cw_geom::{Curve3D, Surface};
use cw_math::{Matrix4, Point2, Point3, Vector2, Vector3};

use crate::drawing::{Drawing, SheetId, ViewId};
use crate::enums::{
    DrawingViewStyleTypes, PerspectiveLensLengthTypes, ProjectionAngleTypes, SheetOrientationTypes,
    SheetSizes, TangentEdgeDisplayTypes, ViewCurveTypes, ViewOrientationTypes, ViewTypes,
};
use crate::error::{
    DrawingError, DrawingResult, EngineStatus, check_status, rejected_index, rejected_value,
};
use crate::geometry2d::{Placement, ViewGeometry, extent_of};
use crate::projection::{
    CurveOrigin, HlrOptions, ProjectedCurve, ProjectedEdge, Projector, ViewFrame, bodies_extent,
    project_bodies_with_edges,
};
use crate::settings::{CenterLineOptions, CenterMarkOptions};

/// The scales an automatic scale snaps to on the A0..A4 sheets.
pub const ISO_SCALES: [f64; 13] = [
    0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0,
];

/// The extra scales offered on every other sheet (A..E and custom sizes), whatever the
/// drawing standard.
pub const ANSI_EXTRA_SCALES: [f64; 8] = [
    1.0 / 40.0,
    1.0 / 30.0,
    1.0 / 16.0,
    1.0 / 8.0,
    1.0 / 4.0,
    4.0,
    8.0,
    16.0,
];

/// The sheet reach `R` of the automatic scale: a model whose bounding-box diagonal is `R`
/// centimetres is drawn at 1:1. Portrait and landscape differ; a custom sheet takes its
/// shorter side in whole millimetres converted to inches.
#[must_use]
pub fn auto_scale_reach(
    size: SheetSizes,
    orientation: SheetOrientationTypes,
    paper_mm: (f64, f64),
) -> f64 {
    let (portrait, landscape) = match size {
        SheetSizes::A0Iso => (33.11, 38.7),
        SheetSizes::A1Iso => (23.39, 26.35),
        SheetSizes::A2Iso => (16.54, 17.65),
        SheetSizes::A3Iso => (11.69, 11.5),
        SheetSizes::A4Iso => (9.0, 7.15),
        SheetSizes::AAsme => (9.8298, 6.65),
        SheetSizes::BAsme => (11.0, 9.28),
        SheetSizes::CAsme => (17.0, 16.51),
        SheetSizes::DAsme => (22.0, 23.5),
        SheetSizes::EAsme => (34.0, 37.46),
        SheetSizes::Custom => {
            return paper_mm.0.min(paper_mm.1).trunc() * CUSTOM_REACH_PER_MM;
        }
    };
    if orientation == SheetOrientationTypes::Portrait {
        portrait
    } else {
        landscape
    }
}

/// The reach (per whole millimetre of the shorter side) of a custom sheet.
pub const CUSTOM_REACH_PER_MM: f64 = 0.039_370_1;

/// What a base view shows, as far as the automatic scale is concerned: the reach is
/// multiplied by [`AutoScaleSource::reach_factor`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AutoScaleSource {
    /// A design (factor 1).
    Design,
    /// A sheet-metal flat pattern (factor 2).
    FlatPattern,
    /// An animation storyboard (factor 2.5).
    Animation,
}

impl AutoScaleSource {
    /// The reach multiplier.
    #[must_use]
    pub fn reach_factor(self) -> f64 {
        match self {
            Self::Design => 1.0,
            Self::FlatPattern => 2.0,
            Self::Animation => 2.5,
        }
    }
}

/// Whether a sheet size snaps automatic scales to the longer list ([`ANSI_EXTRA_SCALES`]
/// added): every size but A0..A4.
#[must_use]
pub fn auto_scale_uses_ansi_list(size: SheetSizes) -> bool {
    !matches!(
        size,
        SheetSizes::A0Iso
            | SheetSizes::A1Iso
            | SheetSizes::A2Iso
            | SheetSizes::A3Iso
            | SheetSizes::A4Iso
    )
}

/// The automatic scale for a model whose bounding-box diagonal is `diag_cm`, with the sheet
/// reach `reach` ([`auto_scale_reach`]): the raw ratio `reach / diag` is rounded (below 1 up
/// to the next hundredth, from 1 down to a whole number, only between 0.007 and 130) and
/// snapped to the largest offered scale not above it. A ratio below every offered scale is
/// kept, rounded to six decimals. A zero reach or an empty model gives 1:1.
#[must_use]
pub fn auto_scale(diag_cm: f64, reach: f64, ansi: bool) -> f64 {
    if diag_cm <= 0.0 || !diag_cm.is_finite() || reach <= 0.0 || !reach.is_finite() {
        return 1.0;
    }
    let mut s = reach / diag_cm;
    if (0.007..=130.0).contains(&s) {
        s = if s < 1.0 {
            (s * 100.0).ceil() / 100.0
        } else {
            s.trunc()
        };
    }
    let mut candidates: Vec<f64> = ISO_SCALES.to_vec();
    if ansi {
        candidates.extend_from_slice(&ANSI_EXTRA_SCALES);
    }
    candidates
        .into_iter()
        .filter(|c| *c <= s + 1e-12)
        .fold(None, |best: Option<f64>, c| {
            Some(best.map_or(c, |b| b.max(c)))
        })
        .unwrap_or_else(|| (s * 1e6).round() / 1e6)
}

/// A reference to one view curve: the view and the curve's handle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub struct CurveRef {
    /// The owning view.
    pub view: ViewId,
    /// The curve handle within the drawing.
    pub handle: u64,
}

impl CurveRef {
    /// Two references name the same curve when both the view and the curve handle match.
    #[must_use]
    pub fn is_same(&self, other: Option<&CurveRef>) -> bool {
        other.is_some_and(|o| o == self)
    }
}

/// A sheet-space point in the document dimension unit, optionally tied to the view curve it
/// was read from (§12.4).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DrawingPoint {
    #[serde(with = "crate::serde_util::p2")]
    coordinate: Point2,
    parent: Option<CurveRef>,
}

impl DrawingPoint {
    /// A standalone point.
    #[must_use]
    pub fn create(point: Point2) -> Self {
        Self {
            coordinate: point,
            parent: None,
        }
    }

    pub(crate) fn on_curve(point: Point2, curve: CurveRef) -> Self {
        Self {
            coordinate: point,
            parent: Some(curve),
        }
    }

    /// The coordinates (document unit).
    #[must_use]
    pub fn coordinate(&self) -> Point2 {
        self.coordinate
    }

    /// The curve the point was read from.
    #[must_use]
    pub fn parent_curve(&self) -> Option<CurveRef> {
        self.parent
    }
}

/// What a round view curve shows (automatic center marks).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RoundKind {
    /// The end-on circle of a concave cylinder or cone: a hole or round cut.
    Hole,
    /// The end-on circle of a convex cylinder or cone: a round extrusion.
    Boss,
    /// A torus edge or an arc of less than half a turn: a fillet.
    Fillet,
}

/// One curve of a view.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ViewCurveRecord {
    pub(crate) handle: u64,
    /// Placed geometry (paper millimetres).
    pub(crate) geometry: ViewGeometry,
    pub(crate) visible: bool,
    pub(crate) tangent: bool,
    pub(crate) origin: CurveOrigin,
    /// Round-feature class and model radius (cm) of a circular edge.
    pub(crate) round: Option<(RoundKind, f64)>,
}

impl ViewCurveRecord {
    /// The curve handle.
    #[must_use]
    pub fn handle(&self) -> u64 {
        self.handle
    }

    /// The placed geometry (paper millimetres).
    #[must_use]
    pub fn geometry(&self) -> &ViewGeometry {
        &self.geometry
    }

    /// False for a hidden curve.
    #[must_use]
    pub fn is_visible(&self) -> bool {
        self.visible
    }

    /// True for a tangent edge.
    #[must_use]
    pub fn is_tangent(&self) -> bool {
        self.tangent
    }
}

/// View-creation parameters for base and auxiliary views (§11.2).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ViewParameters {
    orientation: ViewOrientationTypes,
    scale: f64,
    style: DrawingViewStyleTypes,
    tangent: TangentEdgeDisplayTypes,
    /// Interference edges.
    pub is_show_interference_edges: bool,
    /// Thread edges.
    pub is_show_thread_edges: bool,
    /// Automatic center marks (all off by default).
    pub center_mark_options: CenterMarkOptions,
    /// Automatic center lines (all off by default).
    pub center_line_options: CenterLineOptions,
}

impl ViewParameters {
    fn new(style: DrawingViewStyleTypes) -> Self {
        Self {
            orientation: ViewOrientationTypes::Front,
            scale: 0.0,
            style,
            tangent: TangentEdgeDisplayTypes::Off,
            is_show_interference_edges: true,
            is_show_thread_edges: true,
            center_mark_options: CenterMarkOptions::default(),
            center_line_options: CenterLineOptions::default(),
        }
    }

    /// Orientation (ignored for auxiliary views).
    #[must_use]
    pub fn orientation(&self) -> ViewOrientationTypes {
        self.orientation
    }

    /// Sets the orientation (`Unknown` is rejected).
    pub fn set_orientation(&mut self, value: ViewOrientationTypes) -> DrawingResult<()> {
        if value == ViewOrientationTypes::Unknown {
            return Err(rejected_value());
        }
        self.orientation = value;
        Ok(())
    }

    /// Scale (0 = automatic, or the parent's scale for an auxiliary view).
    #[must_use]
    pub fn scale_value(&self) -> f64 {
        self.scale
    }

    /// Sets the scale; it must not be negative.
    pub fn set_scale_value(&mut self, value: f64) -> DrawingResult<()> {
        check_scale(value)?;
        self.scale = value;
        Ok(())
    }

    /// Display style.
    #[must_use]
    pub fn style(&self) -> DrawingViewStyleTypes {
        self.style
    }

    /// Sets the style (`Unknown` is rejected; from-parent is accepted here).
    pub fn set_style(&mut self, value: DrawingViewStyleTypes) -> DrawingResult<()> {
        if value == DrawingViewStyleTypes::Unknown {
            return Err(rejected_value());
        }
        self.style = value;
        Ok(())
    }

    /// Tangent-edge display.
    #[must_use]
    pub fn tangent_edges_type(&self) -> TangentEdgeDisplayTypes {
        self.tangent
    }

    /// Sets the tangent-edge display (`Unknown` is rejected).
    pub fn set_tangent_edges_type(&mut self, value: TangentEdgeDisplayTypes) -> DrawingResult<()> {
        if value == TangentEdgeDisplayTypes::Unknown {
            return Err(rejected_value());
        }
        self.tangent = value;
        Ok(())
    }
}

fn check_scale(value: f64) -> DrawingResult<()> {
    if value < 0.0 || value.is_nan() {
        return Err(DrawingError::bad_call(
            "the view scale must not be negative",
        ));
    }
    Ok(())
}

/// Perspective-view parameters (§11.2).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PerspectiveViewParameters {
    orientation: ViewOrientationTypes,
    /// Lens length.
    pub lens_length: PerspectiveLensLengthTypes,
    scale: f64,
    style: DrawingViewStyleTypes,
    tangent: TangentEdgeDisplayTypes,
    /// Interference edges.
    pub is_show_interference_edges: bool,
    /// Thread edges.
    pub is_show_thread_edges: bool,
}

impl Default for PerspectiveViewParameters {
    fn default() -> Self {
        Self {
            orientation: ViewOrientationTypes::IsoTopRight,
            lens_length: PerspectiveLensLengthTypes::Lens90mm,
            scale: 0.0,
            style: DrawingViewStyleTypes::VisibleEdges,
            tangent: TangentEdgeDisplayTypes::Off,
            is_show_interference_edges: false,
            is_show_thread_edges: false,
        }
    }
}

impl PerspectiveViewParameters {
    /// Orientation.
    #[must_use]
    pub fn orientation(&self) -> ViewOrientationTypes {
        self.orientation
    }

    /// Sets the orientation (`Unknown` is rejected).
    pub fn set_orientation(&mut self, value: ViewOrientationTypes) -> DrawingResult<()> {
        if value == ViewOrientationTypes::Unknown {
            return Err(rejected_value());
        }
        self.orientation = value;
        Ok(())
    }

    /// Scale (0 = automatic).
    #[must_use]
    pub fn scale_value(&self) -> f64 {
        self.scale
    }

    /// Sets the scale; it must not be negative.
    pub fn set_scale_value(&mut self, value: f64) -> DrawingResult<()> {
        check_scale(value)?;
        self.scale = value;
        Ok(())
    }

    /// Display style.
    #[must_use]
    pub fn style(&self) -> DrawingViewStyleTypes {
        self.style
    }

    /// Sets the style: the four concrete styles only.
    pub fn set_style(&mut self, value: DrawingViewStyleTypes) -> DrawingResult<()> {
        if matches!(
            value,
            DrawingViewStyleTypes::FromParent | DrawingViewStyleTypes::Unknown
        ) {
            return Err(rejected_value());
        }
        self.style = value;
        Ok(())
    }

    /// Tangent-edge display.
    #[must_use]
    pub fn tangent_edges_type(&self) -> TangentEdgeDisplayTypes {
        self.tangent
    }

    /// Sets the tangent-edge display (`Unknown` is rejected).
    pub fn set_tangent_edges_type(&mut self, value: TangentEdgeDisplayTypes) -> DrawingResult<()> {
        if value == TangentEdgeDisplayTypes::Unknown {
            return Err(rejected_value());
        }
        self.tangent = value;
        Ok(())
    }
}

/// Input of a base view.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BaseViewInput {
    /// View centre on the sheet; required.
    pub placement_point: Option<DrawingPoint>,
    /// Orientation, scale, style and options.
    pub view_parameters: ViewParameters,
}

/// Input of a projected view.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ProjectedViewInput {
    parent: ViewId,
    /// View centre on the sheet; required, outside the parent's border.
    pub placement_point: Option<DrawingPoint>,
}

impl ProjectedViewInput {
    /// The parent view.
    #[must_use]
    pub fn parent(&self) -> ViewId {
        self.parent
    }
}

/// Input of a perspective view.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PerspectiveViewInput {
    /// View centre on the sheet; required.
    pub placement_point: Option<DrawingPoint>,
    /// Orientation, lens, scale and style.
    pub view_parameters: PerspectiveViewParameters,
}

/// Input of an auxiliary view.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AuxiliaryViewInput {
    parent: ViewId,
    orientation_edge: Option<CurveRef>,
    /// View centre on the sheet; required.
    pub placement_point: Option<DrawingPoint>,
    /// Scale, style and options (orientation is ignored).
    pub view_parameters: ViewParameters,
}

impl AuxiliaryViewInput {
    /// The parent view.
    #[must_use]
    pub fn parent(&self) -> ViewId {
        self.parent
    }

    /// The straight curve of the parent the view looks across.
    #[must_use]
    pub fn orientation_edge(&self) -> Option<CurveRef> {
        self.orientation_edge
    }
}

/// How a view's direction was defined (kept for regeneration).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) enum ViewDirection {
    /// A standard orientation.
    Standard,
    /// Projected from the parent toward a sheet side.
    Projected { sx: i32, sy: i32 },
    /// Across a parent line (direction and side in the parent's view plane).
    Auxiliary {
        /// Edge direction on the parent's sheet plane.
        #[serde(with = "crate::serde_util::v2")]
        line: Vector2,
        /// Side the auxiliary view lies on.
        #[serde(with = "crate::serde_util::v2")]
        toward: Vector2,
    },
    /// The flat pattern seen from above.
    FlatPattern,
}

/// A view's breaks in paper terms: the windows (mm along the break axis) cut out of the
/// view and the gap drawn in their place.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BreakMap {
    /// The cut windows, paper mm along the break axis.
    pub windows: Vec<(f64, f64)>,
    /// The paper gap drawn in place of each window (mm).
    pub gap: f64,
    /// True when the windows run along the paper X axis.
    pub horizontal: bool,
}

impl BreakMap {
    /// True when nothing is cut.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.windows.is_empty()
    }

    /// The coordinate of a paper point along the break axis.
    #[must_use]
    pub fn along(&self, p: Point2) -> f64 {
        if self.horizontal { p.x } else { p.y }
    }

    /// Where an unbroken paper point is drawn once the breaks are applied: the part beyond
    /// each window moves back so that only the gap remains, a point inside a window is
    /// squeezed into the gap. The cut comes out and the paper gap goes in, whatever their
    /// sizes: a cut narrower than the gap moves the halves apart.
    #[must_use]
    pub fn map(&self, p: Point2) -> Point2 {
        if self.windows.is_empty() {
            return p;
        }
        let c = self.along(p);
        let mut shift = 0.0;
        for (a, b) in &self.windows {
            let removed = b - a - self.gap;
            if c >= *b {
                shift += removed;
            } else if c > *a {
                shift += (c - a) * removed / (b - a);
            }
        }
        if self.horizontal {
            Point2::new(p.x - shift, p.y)
        } else {
            Point2::new(p.x, p.y - shift)
        }
    }
}

/// One drawing view.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct View {
    pub(crate) id: ViewId,
    pub(crate) kind: ViewTypes,
    pub(crate) parent: Option<ViewId>,
    pub(crate) direction: ViewDirection,
    pub(crate) orientation: ViewOrientationTypes,
    pub(crate) frame: ViewFrame,
    /// Placement point (paper mm).
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) center: Point2,
    pub(crate) scale: f64,
    pub(crate) effective_scale: f64,
    /// The named scale the view editor set the scale from: an index into the drawing's
    /// scale list ([`Drawing::view_scales`]). Unset for a
    /// typed scale, a scale set any other way and a view that takes its parent's scale.
    #[serde(default)]
    pub(crate) scale_id: Option<u16>,
    pub(crate) style: DrawingViewStyleTypes,
    pub(crate) tangent: TangentEdgeDisplayTypes,
    pub(crate) interference: bool,
    pub(crate) thread: bool,
    pub(crate) center_marks: CenterMarkOptions,
    pub(crate) center_lines: CenterLineOptions,
    pub(crate) lens: PerspectiveLensLengthTypes,
    pub(crate) curves: Vec<ViewCurveRecord>,
    /// Every model edge the view shows, whole, placed on the sheet (paper millimetres).
    #[serde(default)]
    pub(crate) edges: Vec<ProjectedEdge>,
    /// Model-space anchor of the placement (centre of the view's 2D model extent).
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) anchor: Point2,
    /// Center lines of cylinders seen from the side (paper mm).
    #[serde(with = "crate::serde_util::vec_seg")]
    pub(crate) axis_lines: Vec<(Point2, Point2)>,
    /// Break windows: (start, end) as shares (0 to 1) of the view's extent along its break
    /// axis, as the reference keeps a break's start and end percentages. Their paper
    /// positions follow the view through moves, scale changes and redraws.
    #[serde(default, rename = "break_shares")]
    pub(crate) breaks: Vec<(f64, f64)>,
    /// Break windows in paper mm, as files from before shares were kept hold them; turned
    /// into shares when the file is opened, or, for a view that drew nothing then, the
    /// first time it draws again (kept in the file until then).
    #[serde(default, rename = "breaks", skip_serializing_if = "Vec::is_empty")]
    pub(crate) legacy_breaks: Vec<(f64, f64)>,
    /// Gap (paper mm) left between the two halves of each break.
    #[serde(default)]
    pub(crate) break_gap: f64,
    /// The paper axis the breaks run along, recorded when the view is broken (true: X).
    /// Unset in files from before it was kept: the view's longer side.
    #[serde(default)]
    pub(crate) break_axis: Option<bool>,
    /// The design components the view shows (all visible bodies when unset).
    #[serde(default)]
    pub(crate) components: Option<Vec<String>>,
    /// The kind of design a root view shows, recorded when the view is made or limited to
    /// components (dependent views show what their root shows). Templates read it to decide
    /// what each of their sheets is for.
    #[serde(default)]
    pub(crate) source: Option<crate::auto_dimension::AutoDimensionModelType>,
    pub(crate) label: String,
    /// The geometry a view of a drawing whose design is not loaded was opened with: every
    /// change of scale draws it again from this, never from an earlier preview's rounding.
    /// Not saved; the projected geometry replaces it once the design is read.
    #[serde(skip)]
    pub(crate) opened: Option<Box<OpenedGeometry>>,
    /// The shaded image of a view in a shaded style, drawn under its lines.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(crate) shade: Option<crate::shade::ShadedImage>,
}

/// A reopened view's geometry as opened (see [`View::opened`]): the shapes by handle, at
/// the scale and about the view center they were opened with.
#[derive(Clone, Debug)]
pub(crate) struct OpenedGeometry {
    curves: Vec<(u64, ViewGeometry)>,
    edges: Vec<(u64, ViewGeometry, crate::projection::EdgeCurve3)>,
    axis_lines: Vec<(Point2, Point2)>,
    shade: Option<crate::shade::ShadedImage>,
    scale: f64,
    center: Point2,
}

impl OpenedGeometry {
    /// The geometry a view holds now.
    pub(crate) fn of(view: &View) -> Self {
        Self {
            curves: view
                .curves
                .iter()
                .map(|c| (c.handle, c.geometry.clone()))
                .collect(),
            edges: view
                .edges
                .iter()
                .map(|e| (e.handle, e.geometry.clone(), e.curve.clone()))
                .collect(),
            axis_lines: view.axis_lines.clone(),
            shade: view.shade.clone(),
            scale: view.effective_scale,
            center: view.center,
        }
    }
}

impl View {
    /// The id.
    #[must_use]
    pub fn id(&self) -> ViewId {
        self.id
    }

    /// The view type.
    #[must_use]
    pub fn view_type(&self) -> ViewTypes {
        self.kind
    }

    /// The parent view of a projected or auxiliary view.
    #[must_use]
    pub fn parent(&self) -> Option<ViewId> {
        self.parent
    }

    /// The view frame.
    #[must_use]
    pub fn frame(&self) -> ViewFrame {
        self.frame
    }

    /// The placement point (paper mm).
    #[must_use]
    pub fn center_mm(&self) -> Point2 {
        self.center
    }

    /// The scale setting as stored: 0 for an automatic scale, or on a projected or auxiliary
    /// view for the parent's.
    #[must_use]
    pub fn scale_setting(&self) -> f64 {
        self.scale
    }

    /// The named scale the scale setting was picked from in the view editor, as an index into
    /// the drawing template's scale list.
    #[must_use]
    pub fn scale_id(&self) -> Option<u16> {
        self.scale_id
    }

    /// The scale in use (the automatic or inherited value when the setting is 0).
    #[must_use]
    pub fn effective_scale(&self) -> f64 {
        self.effective_scale
    }

    /// The curves.
    #[must_use]
    pub fn curves(&self) -> &[ViewCurveRecord] {
        &self.curves
    }

    /// Cylinder center lines (paper mm).
    #[must_use]
    pub fn axis_lines(&self) -> &[(Point2, Point2)] {
        &self.axis_lines
    }

    /// Break windows along the break axis (paper mm), from their shares of the view's
    /// current extent; none while the view draws nothing.
    #[must_use]
    pub fn breaks(&self) -> Vec<(f64, f64)> {
        self.break_mapper().windows
    }

    /// The view's breaks in paper terms, worked out once to map many points.
    #[must_use]
    pub fn break_mapper(&self) -> BreakMap {
        let horizontal = self.breaks_horizontal();
        let windows = match self.extent_mm() {
            Some((lo, hi)) if !self.breaks.is_empty() => {
                let (a, b) = if horizontal {
                    (lo.x, hi.x)
                } else {
                    (lo.y, hi.y)
                };
                self.breaks
                    .iter()
                    .map(|(s, e)| (a + s * (b - a), a + e * (b - a)))
                    .collect()
            }
            _ => Vec::new(),
        };
        BreakMap {
            windows,
            gap: self.break_gap,
            horizontal,
        }
    }

    /// Breaks the view at paper windows (mm) along an axis: kept as shares of its current
    /// extent.
    pub(crate) fn set_break_windows(&mut self, windows: &[(f64, f64)], horizontal: bool) {
        self.break_axis = Some(horizontal);
        self.breaks = match self.extent_mm() {
            Some((lo, hi)) => {
                let (a, b) = if horizontal {
                    (lo.x, hi.x)
                } else {
                    (lo.y, hi.y)
                };
                if b > a {
                    windows
                        .iter()
                        .map(|(s, e)| ((s - a) / (b - a), (e - a) / (b - a)))
                        .collect()
                } else {
                    Vec::new()
                }
            }
            None => Vec::new(),
        };
    }

    /// Turns paper break windows read from an older file into shares, along the view's
    /// longer side as such files broke it. A view that draws nothing keeps them as they are
    /// until it draws again.
    pub(crate) fn adopt_legacy_breaks(&mut self) {
        if self.legacy_breaks.is_empty() || self.extent_mm().is_none() {
            return;
        }
        let windows = std::mem::take(&mut self.legacy_breaks);
        if self.breaks.is_empty() {
            let horizontal = self
                .break_axis
                .unwrap_or_else(|| self.longer_side_horizontal());
            self.set_break_windows(&windows, horizontal);
        }
    }

    /// The gap (paper mm) drawn between the two halves of each break.
    #[must_use]
    pub fn break_gap(&self) -> f64 {
        self.break_gap
    }

    /// True when the view is at least as wide as tall: the axis a new break runs along.
    #[must_use]
    pub(crate) fn longer_side_horizontal(&self) -> bool {
        self.extent_mm()
            .is_none_or(|(lo, hi)| hi.x - lo.x >= hi.y - lo.y)
    }

    /// True when breaks run along the paper X axis: the axis recorded when the view was
    /// broken, else whether the view is at least as wide as tall.
    #[must_use]
    pub fn breaks_horizontal(&self) -> bool {
        self.break_axis
            .unwrap_or_else(|| self.longer_side_horizontal())
    }

    /// Where an unbroken paper point of the view is drawn once its breaks are applied (see
    /// [`BreakMap::map`]).
    #[must_use]
    pub fn break_map(&self, p: Point2) -> Point2 {
        self.break_mapper().map(p)
    }

    /// The view label text.
    #[must_use]
    pub fn label(&self) -> &str {
        &self.label
    }

    /// The paper extent of the view's curves.
    #[must_use]
    pub fn extent_mm(&self) -> Option<(Point2, Point2)> {
        let mut pts = Vec::new();
        for c in &self.curves {
            if let Some((lo, hi)) = c.geometry.extent() {
                pts.push(lo);
                pts.push(hi);
            }
        }
        extent_of(&pts)
    }

    pub(crate) fn curve(&self, handle: u64) -> Option<&ViewCurveRecord> {
        self.curves.iter().find(|c| c.handle == handle)
    }

    /// A whole model edge of the view by its handle.
    pub(crate) fn edge(&self, handle: u64) -> Option<&ProjectedEdge> {
        self.edges.iter().find(|e| e.handle == handle)
    }

    /// What a dimension attached through `handle` sees: a drawn piece's geometry and source,
    /// else a whole edge's.
    pub(crate) fn attached(&self, handle: u64) -> Option<(&ViewGeometry, CurveOrigin)> {
        self.curve(handle)
            .map(|c| (&c.geometry, c.origin))
            .or_else(|| self.edge(handle).map(|e| (&e.geometry, e.origin)))
    }
}

/// Source key of a curve piece, for stable handles across regeneration.
type PieceKey = ((u8, usize, u64), usize);

fn origin_key(o: &CurveOrigin) -> (u8, usize, u64) {
    match o {
        CurveOrigin::Edge { body, edge } => (0, *body, u64::from(edge.index())),
        CurveOrigin::Silhouette { body, face } => (1, *body, u64::from(face.index())),
    }
}

/// Whether the material of a body lies outside a round face at a point of its edge: the
/// face is concave (a hole or cut) when a point just beyond its radius, moved slightly into
/// the face along the axis, is inside the body.
fn round_face_is_concave(
    body: &(BRepBody, Matrix4),
    on_edge: Point3,
    origin: Point3,
    axis: Vector3,
    face_mid: f64,
    radius: f64,
) -> Option<bool> {
    let d = (on_edge - origin).dot(axis);
    let radial = ((on_edge - origin) - axis * d).try_normalized()?;
    let step = (radius * 1e-3).max(1e-7);
    let along = if face_mid >= d { step } else { -step };
    let q = on_edge + radial * step + axis * along;
    Some(crate::projection::point_in_solids(
        std::slice::from_ref(body),
        q,
    ))
}

/// Classifies a round view curve for automatic center marks. Only circles seen end-on
/// count: a full circle bounding a cylindrical or conical face whose axis runs along the
/// view direction is a hole or cut when that face is concave and a boss (round extrude)
/// when it is convex; a torus face or an arc of less than half a turn is a fillet. The
/// radius is in model centimetres.
fn classify_round(
    body: &(BRepBody, Matrix4),
    curve: &ProjectedCurve,
    view_dir: Vector3,
) -> Option<(RoundKind, f64)> {
    let CurveOrigin::Edge { edge, .. } = curve.origin else {
        return None;
    };
    let (b, m) = body;
    let topo = b.topology();
    let e = topo.edge(edge)?;
    let mut c3 = e.curve.clone()?;
    if *m != Matrix4::IDENTITY {
        c3.transform_proper(m).ok()?;
    }
    let (full, radius) = match &c3 {
        Curve3D::Circle(c) => (true, c.radius()),
        Curve3D::Arc(a) => (false, a.radius()),
        _ => return None,
    };
    let r = cw_math::eval::CurveEvaluator::parameter_range(&c3);
    let on_edge = cw_math::eval::CurveEvaluator::point_at(&c3, r.start).ok()?;
    let mut torus = false;
    let mut round: Option<bool> = None;
    for ce in topo.edge_coedges(edge) {
        let Some(c) = topo.coedge(*ce) else { continue };
        let Some(lp) = c.in_loop().and_then(|l| topo.loop_(l)) else {
            continue;
        };
        let Some(face) = topo.face(lp.face) else {
            continue;
        };
        let mut surface = face.surface.clone();
        if *m != Matrix4::IDENTITY && surface.transform_proper(m).is_err() {
            continue;
        }
        let (origin, axis) = match &surface {
            Surface::Torus(_) => {
                torus = true;
                continue;
            }
            Surface::Cylinder(c) => (c.origin(), c.axis()),
            Surface::Cone(c) => (c.origin(), c.axis()),
            _ => continue,
        };
        let Some(axis) = axis.try_normalized() else {
            continue;
        };
        if axis.dot(view_dir).abs() < 1.0 - 1e-6 {
            continue;
        }
        // The face's middle along its axis, from its loop vertices.
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for lid in &face.loops {
            let Some(l) = topo.loop_(*lid) else { continue };
            for ce2 in &l.coedges {
                let Some(c2) = topo.coedge(*ce2) else {
                    continue;
                };
                let Some(e2) = topo.edge(c2.edge) else {
                    continue;
                };
                let Some(mut k) = e2.curve.clone() else {
                    continue;
                };
                if *m != Matrix4::IDENTITY && k.transform_proper(m).is_err() {
                    continue;
                }
                let kr = cw_math::eval::CurveEvaluator::parameter_range(&k);
                for t in [kr.start, 0.5 * (kr.start + kr.end), kr.end] {
                    if let Ok(p) = cw_math::eval::CurveEvaluator::point_at(&k, t) {
                        let d = (p - origin).dot(axis);
                        lo = lo.min(d);
                        hi = hi.max(d);
                    }
                }
            }
        }
        if !(lo.is_finite() && hi > lo) {
            continue;
        }
        round = round_face_is_concave(body, on_edge, origin, axis, 0.5 * (lo + hi), radius);
        if round.is_some() {
            break;
        }
    }
    if torus {
        return Some((RoundKind::Fillet, radius));
    }
    if !full {
        let half_turn = match curve.geometry {
            ViewGeometry::Arc {
                start_angle,
                end_angle,
                ..
            } => end_angle - start_angle < std::f64::consts::PI,
            _ => false,
        };
        return half_turn.then_some((RoundKind::Fillet, radius));
    }
    match round? {
        true => Some((RoundKind::Hole, radius)),
        false => Some((RoundKind::Boss, radius)),
    }
}

/// Margin (mm) added around a parent view's curves to form the box a projected view's
/// placement point is compared with.
pub const PROJECTION_BOX_MARGIN_MM: f64 = 3.25;

/// The side of a box a projected view goes to, `(sx, sy)` with each -1, 0 or 1. Outside the
/// box (edges count as inside), the point's position gives one of eight directions. Inside,
/// the box's diagonals split it: above both diagonals is top, above only the rising one is
/// left, above only the falling one is right, otherwise bottom (so a point on a diagonal
/// falls to the side below it); the exact centre gives none.
fn projection_side(p: Point2, lo: Point2, hi: Point2) -> Option<(i32, i32)> {
    let sx = if p.x > hi.x {
        1
    } else if p.x < lo.x {
        -1
    } else {
        0
    };
    let sy = if p.y > hi.y {
        1
    } else if p.y < lo.y {
        -1
    } else {
        0
    };
    if (sx, sy) != (0, 0) {
        return Some((sx, sy));
    }
    let c = lo.midpoint(hi);
    let k = (hi.y - lo.y) / (hi.x - lo.x).max(1e-12);
    let (dx, dy) = (p.x - c.x, p.y - c.y);
    if dx == 0.0 && dy == 0.0 {
        return None;
    }
    let over_rising = dy > k * dx;
    let over_falling = dy > -k * dx;
    Some(match (over_rising, over_falling) {
        (true, true) => (0, 1),
        (true, false) => (-1, 0),
        (false, true) => (1, 0),
        (false, false) => (0, -1),
    })
}

impl Drawing {
    // -----------------------------------------------------------------------------------
    // Lookup
    // -----------------------------------------------------------------------------------

    /// The sheet holding a view.
    pub fn view_sheet(&self, id: ViewId) -> DrawingResult<SheetId> {
        self.sheets
            .iter()
            .find(|s| s.content.views.iter().any(|v| v.id == id))
            .map(|s| s.id)
            .ok_or_else(DrawingError::deleted)
    }

    /// A view.
    pub fn view(&self, id: ViewId) -> DrawingResult<&View> {
        self.sheets
            .iter()
            .flat_map(|s| s.content.views.iter())
            .find(|v| v.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    pub(crate) fn view_mut(&mut self, id: ViewId) -> DrawingResult<&mut View> {
        self.sheets
            .iter_mut()
            .flat_map(|s| s.content.views.iter_mut())
            .find(|v| v.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    /// Number of views on a sheet.
    pub fn view_count(&self, sheet: SheetId) -> DrawingResult<usize> {
        Ok(self.sheet(sheet)?.content.views.len())
    }

    /// The view at a position (`None` out of range, without error).
    pub fn view_item(&self, sheet: SheetId, index: usize) -> DrawingResult<Option<ViewId>> {
        Ok(self.sheet(sheet)?.content.views.get(index).map(|v| v.id))
    }

    // -----------------------------------------------------------------------------------
    // Inputs
    // -----------------------------------------------------------------------------------

    /// A base-view input with the defaults of §11.2.
    #[must_use]
    pub fn create_base_view_input(&self) -> BaseViewInput {
        BaseViewInput {
            placement_point: None,
            view_parameters: ViewParameters::new(DrawingViewStyleTypes::VisibleEdges),
        }
    }

    /// A projected-view input bound to its parent.
    pub fn create_projected_view_input(&self, parent: ViewId) -> DrawingResult<ProjectedViewInput> {
        self.view(parent)
            .map_err(|_| DrawingError::bad_call("the parent view is not valid"))?;
        Ok(ProjectedViewInput {
            parent,
            placement_point: None,
        })
    }

    /// A perspective-view input.
    #[must_use]
    pub fn create_perspective_view_input(&self) -> PerspectiveViewInput {
        PerspectiveViewInput {
            placement_point: None,
            view_parameters: PerspectiveViewParameters::default(),
        }
    }

    /// An auxiliary-view input bound to its parent (style from the parent by default).
    pub fn create_auxiliary_view_input(&self, parent: ViewId) -> DrawingResult<AuxiliaryViewInput> {
        self.view(parent)
            .map_err(|_| DrawingError::bad_call("the parent view is not valid"))?;
        Ok(AuxiliaryViewInput {
            parent,
            orientation_edge: None,
            placement_point: None,
            view_parameters: ViewParameters::new(DrawingViewStyleTypes::FromParent),
        })
    }

    /// Sets an auxiliary input's orientation edge: a straight curve of the input's parent.
    pub fn set_auxiliary_orientation_edge(
        &self,
        input: &mut AuxiliaryViewInput,
        edge: CurveRef,
    ) -> DrawingResult<()> {
        let Ok(view) = self.view(edge.view) else {
            return Err(DrawingError::bad_call(
                "the edge is not a view curve of this drawing",
            ));
        };
        let Some(curve) = view.curve(edge.handle) else {
            return Err(DrawingError::bad_call(
                "the edge is not a view curve of this drawing",
            ));
        };
        if self.view(input.parent).is_err() {
            return Err(DrawingError::bad_call("the input has no parent view"));
        }
        if edge.view != input.parent {
            return Err(DrawingError::bad_call("the edge is not on the parent view"));
        }
        if curve.geometry.curve_type() != ViewCurveTypes::Line {
            return Err(DrawingError::bad_call(
                "the edge is not a straight line of the parent view",
            ));
        }
        input.orientation_edge = Some(edge);
        Ok(())
    }

    // -----------------------------------------------------------------------------------
    // Creation
    // -----------------------------------------------------------------------------------

    fn require_placement(p: Option<DrawingPoint>) -> DrawingResult<Point2> {
        p.map(|p| p.coordinate())
            .ok_or_else(|| DrawingError::bad_call("the placement point is required"))
    }

    fn third_angle(&self) -> bool {
        self.settings.projection_angle() == ProjectionAngleTypes::ThirdAngle
    }

    /// Adds a base view of the referenced design.
    pub fn add_base_view(
        &mut self,
        sheet: SheetId,
        input: &BaseViewInput,
    ) -> DrawingResult<ViewId> {
        let at = Self::require_placement(input.placement_point)?;
        check_scale(input.view_parameters.scale)?;
        self.sheet(sheet)?;
        let p = &input.view_parameters;
        let frame = ViewFrame::for_orientation(p.orientation).ok_or_else(rejected_value)?;
        let style = if p.style == DrawingViewStyleTypes::FromParent {
            DrawingViewStyleTypes::VisibleEdges
        } else {
            p.style
        };
        let view = View {
            id: ViewId(0),
            kind: ViewTypes::Base,
            parent: None,
            direction: ViewDirection::Standard,
            orientation: p.orientation,
            frame,
            center: self.to_paper(at),
            scale: p.scale,
            effective_scale: p.scale,
            scale_id: None,
            style,
            tangent: p.tangent,
            interference: p.is_show_interference_edges,
            thread: p.is_show_thread_edges,
            center_marks: p.center_mark_options,
            center_lines: p.center_line_options,
            lens: PerspectiveLensLengthTypes::Lens90mm,
            curves: Vec::new(),
            edges: Vec::new(),
            anchor: Point2::ORIGIN,
            axis_lines: Vec::new(),
            breaks: Vec::new(),
            legacy_breaks: Vec::new(),
            break_gap: 0.0,
            break_axis: None,
            components: None,
            source: None,
            label: String::new(),
            opened: None,
            shade: None,
        };
        self.insert_view(sheet, view, "base view creation")
    }

    /// Adds a perspective view of the referenced design.
    pub fn add_perspective_view(
        &mut self,
        sheet: SheetId,
        input: &PerspectiveViewInput,
    ) -> DrawingResult<ViewId> {
        let at = Self::require_placement(input.placement_point)?;
        check_scale(input.view_parameters.scale)?;
        self.sheet(sheet)?;
        let p = &input.view_parameters;
        let frame = ViewFrame::for_orientation(p.orientation).ok_or_else(rejected_value)?;
        let view = View {
            id: ViewId(0),
            kind: ViewTypes::Perspective,
            parent: None,
            direction: ViewDirection::Standard,
            orientation: p.orientation,
            frame,
            center: self.to_paper(at),
            scale: p.scale,
            effective_scale: p.scale,
            scale_id: None,
            style: p.style,
            tangent: p.tangent,
            interference: p.is_show_interference_edges,
            thread: p.is_show_thread_edges,
            center_marks: CenterMarkOptions::default(),
            center_lines: CenterLineOptions::default(),
            lens: p.lens_length,
            curves: Vec::new(),
            edges: Vec::new(),
            anchor: Point2::ORIGIN,
            axis_lines: Vec::new(),
            breaks: Vec::new(),
            legacy_breaks: Vec::new(),
            break_gap: 0.0,
            break_axis: None,
            components: None,
            source: None,
            label: String::new(),
            opened: None,
            shade: None,
        };
        self.insert_view(sheet, view, "perspective view creation")
    }

    fn check_parent_kind(&self, parent: ViewId) -> DrawingResult<&View> {
        let v = self.view(parent)?;
        if !matches!(v.kind, ViewTypes::Base | ViewTypes::Projected) {
            return Err(DrawingError::bad_call(
                "the parent must be a base or projected view",
            ));
        }
        Ok(v)
    }

    /// Adds a projected view: the side of the parent's box (its curves grown by
    /// [`PROJECTION_BOX_MARGIN_MM`]) the placement point lies on chooses the direction
    /// (left/right/above/below: orthographic; a diagonal: isometric). Orthographic
    /// projections are snapped into line with the parent's centre. Scale and style come from
    /// the parent.
    pub fn add_projected_view(
        &mut self,
        sheet: SheetId,
        input: &ProjectedViewInput,
    ) -> DrawingResult<ViewId> {
        let at = Self::require_placement(input.placement_point)?;
        let parent = self.check_parent_kind(input.parent)?.clone();
        self.sheet(sheet)?;
        let at = self.to_paper(at);
        let Some((lo, hi)) = parent.extent_mm() else {
            return check_status(EngineStatus::InvalidInput, "projected view creation")
                .map(|()| ViewId(0));
        };
        let m = Vector2::new(PROJECTION_BOX_MARGIN_MM, PROJECTION_BOX_MARGIN_MM);
        let (lo, hi) = (lo - m, hi + m);
        let Some((sx, sy)) = projection_side(at, lo, hi) else {
            return check_status(EngineStatus::InvalidInput, "projected view creation")
                .map(|()| ViewId(0));
        };
        self.insert_projected(sheet, &parent, (sx, sy), at)
    }

    /// Adds a view projected from `parent` toward a known sheet side `(sx, sy)` (automatic
    /// creation, which knows the zone of each view): placed at the paper point `at_mm`,
    /// snapped into line with the parent for an orthographic side. A flat-pattern view may
    /// be the parent here.
    pub(crate) fn add_projected_view_toward(
        &mut self,
        sheet: SheetId,
        parent: ViewId,
        side: (i32, i32),
        at_mm: Point2,
    ) -> DrawingResult<ViewId> {
        let parent = self.view(parent)?.clone();
        if !matches!(
            parent.kind,
            ViewTypes::Base | ViewTypes::Projected | ViewTypes::FlatPattern
        ) {
            return Err(DrawingError::bad_call(
                "the parent must be a base, projected or flat-pattern view",
            ));
        }
        self.sheet(sheet)?;
        self.insert_projected(sheet, &parent, side, at_mm)
    }

    fn insert_projected(
        &mut self,
        sheet: SheetId,
        parent: &View,
        (sx, sy): (i32, i32),
        at: Point2,
    ) -> DrawingResult<ViewId> {
        let frame = parent
            .frame
            .projected(sx, sy, self.third_angle())
            .ok_or_else(rejected_value)?;
        let center = match (sx, sy) {
            (_, 0) => Point2::new(at.x, parent.center.y),
            (0, _) => Point2::new(parent.center.x, at.y),
            _ => at,
        };
        let kind_orientation = if sx != 0 && sy != 0 {
            ViewOrientationTypes::Unknown
        } else {
            parent.orientation
        };
        let view = View {
            id: ViewId(0),
            kind: ViewTypes::Projected,
            parent: Some(parent.id),
            direction: ViewDirection::Projected { sx, sy },
            orientation: kind_orientation,
            frame,
            center,
            scale: 0.0,
            effective_scale: parent.effective_scale,
            scale_id: None,
            style: DrawingViewStyleTypes::FromParent,
            tangent: parent.tangent,
            interference: parent.interference,
            thread: parent.thread,
            center_marks: parent.center_marks,
            center_lines: parent.center_lines,
            lens: PerspectiveLensLengthTypes::Lens90mm,
            curves: Vec::new(),
            edges: Vec::new(),
            anchor: Point2::ORIGIN,
            axis_lines: Vec::new(),
            breaks: Vec::new(),
            legacy_breaks: Vec::new(),
            break_gap: 0.0,
            break_axis: None,
            components: None,
            source: None,
            label: String::new(),
            opened: None,
            shade: None,
        };
        self.insert_view(sheet, view, "projected view creation")
    }

    /// Adds an auxiliary view looking across a straight parent curve from the placement side.
    pub fn add_auxiliary_view(
        &mut self,
        sheet: SheetId,
        input: &AuxiliaryViewInput,
    ) -> DrawingResult<ViewId> {
        let at = Self::require_placement(input.placement_point)?;
        let edge = input
            .orientation_edge
            .ok_or_else(|| DrawingError::bad_call("the orientation edge is required"))?;
        let parent_view = self
            .view(input.parent)
            .map_err(|_| DrawingError::bad_call("the auxiliary view input is not valid"))?;
        let curve = parent_view
            .curve(edge.handle)
            .ok_or_else(|| DrawingError::bad_call("the orientation edge is not valid"))?;
        if edge.view != input.parent {
            return Err(DrawingError::bad_call("the edge is not on the parent view"));
        }
        let ViewGeometry::Line { start, end } = curve.geometry else {
            return Err(DrawingError::bad_call("the orientation edge is not valid"));
        };
        check_scale(input.view_parameters.scale)?;
        let parent = self.check_parent_kind(input.parent)?.clone();
        self.sheet(sheet)?;
        let at = self.to_paper(at);
        let mid = start.midpoint(end);
        let line = end - start;
        let toward = at - mid;
        let frame = parent
            .frame
            .auxiliary(line, toward, self.third_angle())
            .ok_or_else(|| DrawingError::bad_call("the orientation edge is not valid"))?;
        let p = &input.view_parameters;
        let style = if p.style == DrawingViewStyleTypes::FromParent {
            DrawingViewStyleTypes::FromParent
        } else {
            p.style
        };
        let view = View {
            id: ViewId(0),
            kind: ViewTypes::Auxiliary,
            parent: Some(parent.id),
            direction: ViewDirection::Auxiliary { line, toward },
            orientation: ViewOrientationTypes::Unknown,
            frame,
            center: at,
            scale: p.scale,
            effective_scale: if p.scale > 0.0 {
                p.scale
            } else {
                parent.effective_scale
            },
            scale_id: None,
            style,
            tangent: p.tangent,
            interference: p.is_show_interference_edges,
            thread: p.is_show_thread_edges,
            center_marks: p.center_mark_options,
            center_lines: p.center_line_options,
            lens: PerspectiveLensLengthTypes::Lens90mm,
            curves: Vec::new(),
            edges: Vec::new(),
            anchor: Point2::ORIGIN,
            axis_lines: Vec::new(),
            breaks: Vec::new(),
            legacy_breaks: Vec::new(),
            break_gap: 0.0,
            break_axis: None,
            components: None,
            source: None,
            label: String::new(),
            opened: None,
            shade: None,
        };
        self.insert_view(sheet, view, "auxiliary view creation")
    }

    /// Adds the flat pattern of a sheet-metal design (or, with `component`, of one
    /// sheet-metal component of it) as a view (automatic creation), drawn with a sheet
    /// kind's view preferences.
    pub(crate) fn add_flat_pattern_view(
        &mut self,
        sheet: SheetId,
        center_mm: Point2,
        scale: f64,
        prefs: &crate::preferences::DrawingViewPreferences,
        component: Option<String>,
    ) -> DrawingResult<ViewId> {
        let frame =
            ViewFrame::for_orientation(ViewOrientationTypes::Top).ok_or_else(rejected_value)?;
        let view = View {
            id: ViewId(0),
            kind: ViewTypes::FlatPattern,
            parent: None,
            direction: ViewDirection::FlatPattern,
            orientation: ViewOrientationTypes::Top,
            frame,
            center: center_mm,
            scale,
            effective_scale: scale,
            scale_id: None,
            style: prefs.style(),
            tangent: prefs.tangent_edges_type(),
            interference: false,
            thread: false,
            center_marks: prefs.center_mark_options,
            center_lines: prefs.center_line_options,
            lens: PerspectiveLensLengthTypes::Lens90mm,
            curves: Vec::new(),
            edges: Vec::new(),
            anchor: Point2::ORIGIN,
            axis_lines: Vec::new(),
            breaks: Vec::new(),
            legacy_breaks: Vec::new(),
            break_gap: 0.0,
            break_axis: None,
            components: component.map(|c| vec![c]),
            source: None,
            label: String::new(),
            opened: None,
            shade: None,
        };
        self.insert_view(sheet, view, "flat pattern view creation")
    }

    /// Removes a view with every view that depends on it, and their dimensions and center
    /// marks (automatic creation drops repeated projections this way).
    pub(crate) fn remove_view_chain(&mut self, id: ViewId) -> DrawingResult<()> {
        let sheet = self.view_sheet(id)?;
        let mut ids = vec![id];
        let mut i = 0;
        while i < ids.len() {
            let parent = ids[i];
            ids.extend(
                self.sheet(sheet)?
                    .content
                    .views
                    .iter()
                    .filter(|v| v.parent == Some(parent))
                    .map(|v| v.id),
            );
            i += 1;
        }
        let content = &mut self.sheet_mut(sheet)?.content;
        content.views.retain(|v| !ids.contains(&v.id));
        content.dimensions.retain(|d| !ids.contains(&d.view));
        content
            .center_marks
            .retain(|m| !ids.contains(&m.curve.view));
        Ok(())
    }

    /// The root of a view's chain (the view itself when it has no parent).
    pub(crate) fn root_of<'a>(&'a self, view: &'a View) -> &'a View {
        let mut root = view;
        let mut guard = 0;
        while let Some(parent) = root.parent.and_then(|p| self.view(p).ok()) {
            root = parent;
            guard += 1;
            if guard > 64 {
                break;
            }
        }
        root
    }

    /// The flat pattern a view's chain shows: that of the root's single component when the
    /// root is limited to one, otherwise the design's. `None` when the chain's root is not a
    /// flat-pattern view or there is no such flat pattern.
    pub(crate) fn view_flat_pattern(&self, view: &View) -> Option<crate::model::ModelFlatPattern> {
        let root = self.root_of(view);
        if root.kind != ViewTypes::FlatPattern {
            return None;
        }
        let r = self.reference.as_ref()?;
        match root.components.as_deref() {
            Some([one]) => r.model.component_flat_pattern(one),
            _ => r.model.flat_pattern(),
        }
    }

    /// The kind of design a root view of a kind shows when limited to some components (all
    /// of them with `None`): a flat-pattern view shows a flat pattern; one component is a
    /// folded model when it is sheet metal and otherwise a component; several are a
    /// sub-assembly; the whole design is the folded model of a sheet-metal design, the main
    /// assembly of a design with components, and otherwise a component.
    pub(crate) fn design_kind_of(
        &self,
        kind: ViewTypes,
        components: Option<&[String]>,
    ) -> crate::auto_dimension::AutoDimensionModelType {
        use crate::auto_dimension::AutoDimensionModelType as K;
        if kind == ViewTypes::FlatPattern {
            return K::FlatPattern;
        }
        let Some(r) = &self.reference else {
            return K::Component;
        };
        match components {
            Some([one]) if r.model.component_flat_pattern(one).is_some() => K::FoldedModel,
            Some(list) if list.len() > 1 => K::SubAssembly,
            Some(_) => K::Component,
            None if r.model.flat_pattern().is_some() => K::FoldedModel,
            None if !r.model.components(r.configuration.as_deref()).is_empty() => K::MainAssembly,
            None => K::Component,
        }
    }

    fn insert_view(&mut self, sheet: SheetId, mut view: View, op: &str) -> DrawingResult<ViewId> {
        if self.reference.is_none() {
            check_status(EngineStatus::DocumentRejected, op)?;
        }
        if view.kind == ViewTypes::FlatPattern && self.view_flat_pattern(&view).is_none() {
            check_status(EngineStatus::InvalidInput, op)?;
        }
        if view.parent.is_none() {
            view.source = Some(self.design_kind_of(view.kind, view.components.as_deref()));
        }
        view.id = ViewId(self.next());
        // Auxiliary views take the next letter not used by another auxiliary view; other
        // view kinds carry no label.
        if view.kind == ViewTypes::Auxiliary {
            let used: Vec<String> = self
                .sheets
                .iter()
                .flat_map(|s| s.content.views.iter())
                .filter(|v| v.kind == ViewTypes::Auxiliary)
                .map(|v| v.label.clone())
                .collect();
            view.label = (0..)
                .map(view_label)
                .find(|l| !used.contains(l))
                .unwrap_or_default();
        }
        let id = view.id;
        self.sheet_mut(sheet)?.content.views.push(view);
        if let Err(e) = self.regenerate_view(id) {
            self.sheet_mut(sheet)?.content.views.retain(|v| v.id != id);
            return Err(e);
        }
        if self.view(id)?.curves.is_empty() {
            self.sheet_mut(sheet)?.content.views.retain(|v| v.id != id);
            check_status(EngineStatus::NoResultHandle, op)?;
        }
        Ok(id)
    }

    // -----------------------------------------------------------------------------------
    // Regeneration
    // -----------------------------------------------------------------------------------

    fn effective_style(&self, view: &View) -> DrawingViewStyleTypes {
        let mut v = view;
        let mut guard = 0;
        while v.style == DrawingViewStyleTypes::FromParent && guard < 64 {
            match v.parent.and_then(|p| self.view(p).ok()) {
                Some(p) => v = p,
                None => return DrawingViewStyleTypes::VisibleEdges,
            }
            guard += 1;
        }
        if v.style == DrawingViewStyleTypes::FromParent {
            DrawingViewStyleTypes::VisibleEdges
        } else {
            v.style
        }
    }

    pub(crate) fn effective_style_of(&self, view: &View) -> DrawingViewStyleTypes {
        self.effective_style(view)
    }

    /// The style a view draws with (a from-parent style resolved through its parents).
    pub fn view_effective_style(&self, id: ViewId) -> DrawingResult<DrawingViewStyleTypes> {
        let v = self.view(id)?;
        Ok(self.effective_style(v))
    }

    /// The scale a new base view of the whole design gets on a sheet when it is placed at the
    /// automatic scale.
    pub fn automatic_base_view_scale(&self, sheet: SheetId) -> DrawingResult<f64> {
        let s = self.sheet(sheet)?;
        let bodies: Vec<(BRepBody, Matrix4)> = self
            .model_bodies()
            .into_iter()
            .map(|b| (b.body, b.transform))
            .collect();
        let diag = bodies_extent(&bodies).map_or(0.0, |(a, b)| a.distance_to(b));
        let reach = auto_scale_reach(s.size, s.orientation, s.paper_mm)
            * AutoScaleSource::Design.reach_factor();
        Ok(auto_scale(diag, reach, auto_scale_uses_ansi_list(s.size)))
    }

    /// The name the base view command gives the automatic scale of a new base view on a
    /// sheet ([`Drawing::automatic_base_view_scale`]):
    /// [`crate::view_scale::automatic_scale_text`] on the sheet's list of automatic scales.
    pub fn automatic_base_view_scale_name(&self, sheet: SheetId) -> DrawingResult<String> {
        let ansi = auto_scale_uses_ansi_list(self.sheet(sheet)?.size);
        Ok(crate::view_scale::automatic_scale_text(
            self.automatic_base_view_scale(sheet)?,
            ansi,
        ))
    }

    pub(crate) fn view_bodies(&self, view: &View) -> Vec<(BRepBody, Matrix4)> {
        // Dependent views show what their root view shows.
        let root = self.root_of(view);
        if root.kind == ViewTypes::FlatPattern {
            return self
                .view_flat_pattern(view)
                .map(|f| vec![(f.body.body, f.body.transform)])
                .unwrap_or_default();
        }
        let components = root.components.clone();
        self.model_bodies()
            .into_iter()
            .filter(|b| components.as_ref().is_none_or(|c| c.contains(&b.component)))
            .map(|b| (b.body, b.transform))
            .collect()
    }

    /// The display colours of the bodies [`Self::view_bodies`] gives, in the same order.
    pub(crate) fn view_body_colors(&self, view: &View) -> Vec<Option<[f32; 3]>> {
        let root = self.root_of(view);
        if root.kind == ViewTypes::FlatPattern {
            return self
                .view_flat_pattern(view)
                .map(|f| vec![f.body.color])
                .unwrap_or_default();
        }
        let components = root.components.clone();
        self.model_bodies()
            .into_iter()
            .filter(|b| components.as_ref().is_none_or(|c| c.contains(&b.component)))
            .map(|b| b.color)
            .collect()
    }

    /// The shaded image a view in a shaded style draws under its lines.
    pub fn view_shaded_image(
        &self,
        id: ViewId,
    ) -> DrawingResult<Option<&crate::shade::ShadedImage>> {
        Ok(self.view(id)?.shade.as_ref())
    }

    /// Restricts a view (and the views projected from it) to some design components, then
    /// recomputes it. A root view records the kind of design it now shows.
    pub(crate) fn set_view_components(
        &mut self,
        id: ViewId,
        components: Option<Vec<String>>,
    ) -> DrawingResult<()> {
        let (kind, root) = {
            let v = self.view(id)?;
            (v.kind, v.parent.is_none())
        };
        self.require_design(self.view(id)?.components != components, "view's components")?;
        let source = root.then(|| self.design_kind_of(kind, components.as_deref()));
        let v = self.view_mut(id)?;
        v.components = components;
        if root {
            v.source = source;
        }
        self.regenerate_view(id)
    }

    /// The shaded image of a view's bodies under its projector and placement, for the two
    /// shaded styles; `None` for the others.
    fn shade_view(
        &self,
        view: &View,
        style: DrawingViewStyleTypes,
        bodies: &[(BRepBody, Matrix4)],
        projector: &Projector,
        placement: &Placement,
    ) -> Option<crate::shade::ShadedImage> {
        if !matches!(
            style,
            DrawingViewStyleTypes::ShadedVisibleEdges | DrawingViewStyleTypes::ShadedAndHiddenEdges
        ) {
            return None;
        }
        let colors = self.view_body_colors(view);
        crate::shade::shade(bodies, &colors, projector, placement)
    }

    /// Gives every shaded view that has no image (a file saved before images were kept) its
    /// image from the bound design, leaving its lines as saved. Only for a design at the
    /// revision the drawing was saved from.
    pub(crate) fn restore_missing_shading(&mut self) {
        if self.reference.is_none() {
            return;
        }
        let ids: Vec<ViewId> = self
            .sheets
            .iter()
            .flat_map(|s| s.content.views.iter().map(|v| v.id))
            .collect();
        for id in ids {
            let Ok(view) = self.view(id).cloned() else {
                continue;
            };
            if view.shade.is_some() || !view.effective_scale.is_finite() {
                continue;
            }
            let style = self.effective_style(&view);
            let bodies = self.view_bodies(&view);
            let projector = match view.kind {
                ViewTypes::Perspective => match bodies_extent(&bodies) {
                    Some(ext) => Projector::perspective(view.frame, ext, view.lens),
                    None => Projector::Orthographic(view.frame),
                },
                _ => Projector::Orthographic(view.frame),
            };
            let placement = Placement {
                anchor: view.anchor,
                origin: view.center,
                k: 10.0 * view.effective_scale,
            };
            let shade = self
                .shade_view(&view, style, &bodies, &projector, &placement)
                .filter(crate::shade::ShadedImage::is_finite);
            if let Ok(v) = self.view_mut(id) {
                v.shade = shade;
            }
        }
    }

    /// Recomputes a view's curves from the design, then its dependants (children that
    /// inherit, automatic center marks).
    pub(crate) fn regenerate_view(&mut self, id: ViewId) -> DrawingResult<()> {
        let view = self.view(id)?.clone();
        let sheet = self.view_sheet(id)?;
        let (paper, size, orientation) = {
            let s = self.sheet(sheet)?;
            (s.paper_mm, s.size, s.orientation)
        };
        // Frame of a dependent view follows its parent.
        let mut frame = view.frame;
        let mut parent_scale = None;
        if let Some(pid) = view.parent {
            let parent = self.view(pid)?;
            parent_scale = Some(parent.effective_scale);
            frame = match view.direction {
                ViewDirection::Projected { sx, sy } => parent
                    .frame
                    .projected(sx, sy, self.third_angle())
                    .unwrap_or(frame),
                ViewDirection::Auxiliary { line, toward } => parent
                    .frame
                    .auxiliary(line, toward, self.third_angle())
                    .unwrap_or(frame),
                _ => frame,
            };
        }
        // a scale that is no number cannot be drawn or saved
        if !view.scale.is_finite() {
            return Err(too_large());
        }
        if self.reference.is_none() {
            return self.rescale_cached_view(id, &view, parent_scale);
        }
        let bodies = self.view_bodies(&view);
        let style = self.effective_style(&view);
        let options = HlrOptions {
            hidden: style.shows_hidden(),
            tangent: view.tangent,
        };
        let projector = match view.kind {
            ViewTypes::Perspective => match bodies_extent(&bodies) {
                Some(ext) => Projector::perspective(frame, ext, view.lens),
                None => Projector::Orthographic(frame),
            },
            _ => Projector::Orthographic(frame),
        };
        let (projected, projected_edges) = project_bodies_with_edges(&bodies, &projector, &options);
        let model_pts: Vec<Point2> = projected
            .iter()
            .filter_map(|c| c.geometry.extent())
            .flat_map(|(a, b)| [a, b])
            .collect();
        let Some((lo, hi)) = extent_of(&model_pts) else {
            let v = self.view_mut(id)?;
            v.frame = frame;
            v.curves.clear();
            v.edges.clear();
            v.axis_lines.clear();
            v.shade = None;
            return Ok(());
        };
        let anchor = lo.midpoint(hi);
        let effective = if view.scale > 0.0 {
            view.scale
        } else if let Some(s) = parent_scale {
            s
        } else {
            let diag = bodies_extent(&bodies).map_or(0.0, |(a, b)| a.distance_to(b));
            let source = if view.kind == ViewTypes::FlatPattern {
                AutoScaleSource::FlatPattern
            } else {
                AutoScaleSource::Design
            };
            let reach = auto_scale_reach(size, orientation, paper) * source.reach_factor();
            auto_scale(diag, reach, auto_scale_uses_ansi_list(size))
        };
        // Stable handles: reuse the handle of the same source piece.
        let mut previous: HashMap<PieceKey, u64> = HashMap::new();
        {
            let mut ordinal: HashMap<(u8, usize, u64), usize> = HashMap::new();
            for c in &view.curves {
                let k = origin_key(&c.origin);
                let n = ordinal.entry(k).or_insert(0);
                previous.insert((k, *n), c.handle);
                *n += 1;
            }
        }
        let placement = Placement {
            anchor,
            origin: view.center,
            k: 10.0 * effective,
        };
        let mut ordinal: HashMap<(u8, usize, u64), usize> = HashMap::new();
        let mut curves = Vec::with_capacity(projected.len());
        for c in &projected {
            let k = origin_key(&c.origin);
            let n = ordinal.entry(k).or_insert(0);
            let key = (k, *n);
            *n += 1;
            let handle = match previous.get(&key) {
                Some(h) => *h,
                None => self.next(),
            };
            let body_index = match c.origin {
                CurveOrigin::Edge { body, .. } | CurveOrigin::Silhouette { body, .. } => body,
            };
            let round = bodies
                .get(body_index)
                .and_then(|b| classify_round(b, c, frame.z));
            curves.push(ViewCurveRecord {
                handle,
                geometry: c.geometry.placed(&placement),
                visible: c.visible,
                tangent: c.tangent,
                origin: c.origin,
                round,
            });
        }
        // Edge handles stay with the same source edge across regeneration, like curves'.
        let mut previous_edges: HashMap<PieceKey, u64> = HashMap::new();
        {
            let mut ordinal: HashMap<(u8, usize, u64), usize> = HashMap::new();
            for e in &view.edges {
                let k = origin_key(&e.origin);
                let n = ordinal.entry(k).or_insert(0);
                previous_edges.insert((k, *n), e.handle);
                *n += 1;
            }
        }
        let mut ordinal: HashMap<(u8, usize, u64), usize> = HashMap::new();
        let mut edges: Vec<ProjectedEdge> = Vec::with_capacity(projected_edges.len());
        for e in projected_edges {
            let k = origin_key(&e.origin);
            let n = ordinal.entry(k).or_insert(0);
            let key = (k, *n);
            *n += 1;
            let handle = match previous_edges.get(&key) {
                Some(&h) if h != 0 => h,
                _ => self.next(),
            };
            edges.push(ProjectedEdge {
                geometry: e.geometry.placed(&placement),
                curve: e.curve.placed(&placement),
                handle,
                ..e
            });
        }
        let axis_lines = if view.center_lines.any() {
            axis_lines(
                &bodies,
                &projector,
                &placement,
                &view.center_lines,
                center_extension_mm(self.standard()),
            )
        } else {
            Vec::new()
        };
        if !geometry_is_finite(&curves, &edges, &axis_lines) || !effective.is_finite() {
            return Err(too_large());
        }
        let shade = self.shade_view(&view, style, &bodies, &projector, &placement);
        if shade.as_ref().is_some_and(|i| !i.is_finite()) {
            return Err(too_large());
        }
        {
            let v = self.view_mut(id)?;
            v.frame = frame;
            v.anchor = anchor;
            v.effective_scale = effective;
            v.curves = curves;
            v.edges = edges;
            v.axis_lines = axis_lines;
            v.shade = shade;
            v.opened = None;
            v.adopt_legacy_breaks();
        }
        self.refresh_automatic_center_marks(id)?;
        // Children that depend on this view.
        let children: Vec<ViewId> = self
            .sheets
            .iter()
            .flat_map(|s| s.content.views.iter())
            .filter(|v| v.parent == Some(id))
            .map(|v| v.id)
            .collect();
        for c in children {
            self.regenerate_view(c)?;
        }
        Ok(())
    }

    /// Refuses a change that only the design can draw (orientation, style, tangent edges,
    /// components, center lines, lens) while the drawing's design is not loaded: the saved
    /// geometry can be rescaled, never re-projected. A setting set to its own value passes.
    fn require_design(&self, changed: bool, what: &str) -> DrawingResult<()> {
        if changed && self.reference.is_none() {
            return Err(DrawingError::bad_call(format!(
                "the drawing's design is not loaded: the {what} cannot change"
            )));
        }
        Ok(())
    }

    /// Redraws a view of a drawing whose design is not loaded (a drawing reopened before
    /// its design is bound): the saved geometry is kept, scaled about the view's center to
    /// the view's new scale, and an automatic scale is the one the view was opened at
    /// (whatever scales were shown before it). Dependants follow.
    fn rescale_cached_view(
        &mut self,
        id: ViewId,
        view: &View,
        parent_scale: Option<f64>,
    ) -> DrawingResult<()> {
        let opened_scale = view
            .opened
            .as_deref()
            .map_or(view.effective_scale, |o| o.scale);
        let effective = if view.scale > 0.0 {
            view.scale
        } else {
            parent_scale.unwrap_or(opened_scale)
        };
        // drawn again from the geometry as opened, at the view's scale and about its
        // center now: never from an earlier preview's rounding, and wherever the view moved
        let opened = view
            .opened
            .as_deref()
            .cloned()
            .unwrap_or_else(|| OpenedGeometry::of(view));
        let factor = effective / opened.scale;
        if !(factor.is_finite() && factor > 0.0) {
            return Err(too_large());
        }
        let placement = Placement {
            anchor: opened.center,
            origin: view.center,
            k: factor,
        };
        let mut curves = view.curves.clone();
        let mut edges = view.edges.clone();
        for c in &mut curves {
            if let Some((_, g)) = opened.curves.iter().find(|(h, _)| *h == c.handle) {
                c.geometry = g.placed(&placement);
            }
        }
        for e in &mut edges {
            if let Some((_, g, curve)) = opened.edges.iter().find(|(h, ..)| *h == e.handle) {
                e.geometry = g.placed(&placement);
                e.curve = curve.placed(&placement);
            }
        }
        let axis_lines: Vec<(Point2, Point2)> = opened
            .axis_lines
            .iter()
            .map(|(a, b)| (placement.map(*a), placement.map(*b)))
            .collect();
        let shade = opened.shade.as_ref().map(|i| i.placed(&placement));
        if !geometry_is_finite(&curves, &edges, &axis_lines)
            || shade.as_ref().is_some_and(|i| !i.is_finite())
        {
            return Err(too_large());
        }
        {
            let v = self.view_mut(id)?;
            v.curves = curves;
            v.edges = edges;
            v.axis_lines = axis_lines;
            v.shade = shade;
            v.effective_scale = effective;
            v.opened.get_or_insert_with(|| Box::new(opened));
            v.adopt_legacy_breaks();
        }
        self.refresh_automatic_center_marks(id)?;
        let children: Vec<ViewId> = self
            .sheets
            .iter()
            .flat_map(|s| s.content.views.iter())
            .filter(|v| v.parent == Some(id))
            .map(|v| v.id)
            .collect();
        for c in children {
            self.regenerate_view(c)?;
        }
        Ok(())
    }

    // -----------------------------------------------------------------------------------
    // View members
    // -----------------------------------------------------------------------------------

    /// The view type.
    pub fn view_type(&self, id: ViewId) -> DrawingResult<ViewTypes> {
        Ok(self.view(id)?.kind)
    }

    fn require_orientable(&self, id: ViewId) -> DrawingResult<&View> {
        let v = self.view(id)?;
        if !matches!(v.kind, ViewTypes::Base | ViewTypes::Perspective) {
            return Err(DrawingError::bad_call(
                "the orientation applies only to base and perspective views",
            ));
        }
        Ok(v)
    }

    /// The orientation of a base or perspective view.
    pub fn view_orientation(&self, id: ViewId) -> DrawingResult<ViewOrientationTypes> {
        Ok(self.require_orientable(id)?.orientation)
    }

    /// Re-orients a base or perspective view.
    pub fn set_view_orientation(
        &mut self,
        id: ViewId,
        orientation: ViewOrientationTypes,
    ) -> DrawingResult<()> {
        self.require_orientable(id)?;
        let frame = ViewFrame::for_orientation(orientation).ok_or_else(|| {
            crate::error::status_error(EngineStatus::InvalidInput, "view orientation update")
                .unwrap_or_else(rejected_value)
        })?;
        self.require_design(
            self.view(id)?.orientation != orientation,
            "view orientation",
        )?;
        {
            let v = self.view_mut(id)?;
            v.orientation = orientation;
            v.frame = frame;
        }
        self.regenerate_view(id)
    }

    /// The scale setting of a view as stored: 0 for an automatic (or, on dependent views,
    /// inherited) scale. [`view_effective_scale`](Self::view_effective_scale) gives the scale
    /// the view is drawn at.
    pub fn view_scale(&self, id: ViewId) -> DrawingResult<f64> {
        let v = self.view(id)?;
        // Base views report 0 while automatically scaled; views that inherit their
        // parent's scale report the scale in use.
        Ok(
            if v.scale <= 0.0 && matches!(v.kind, ViewTypes::Projected | ViewTypes::Auxiliary) {
                v.effective_scale
            } else {
                v.scale
            },
        )
    }

    /// The scale the view is drawn at (an automatic or inherited scale resolved).
    pub fn view_effective_scale(&self, id: ViewId) -> DrawingResult<f64> {
        Ok(self.view(id)?.effective_scale)
    }

    /// The scale curve measurements divide by: the scale setting, inherited through parents
    /// for 0 on projected and auxiliary views; an automatic scale counts as 1 (on-sheet
    /// sizes).
    pub(crate) fn measuring_scale(&self, id: ViewId) -> DrawingResult<f64> {
        let mut v = self.view(id)?;
        for _ in 0..64 {
            if v.scale > 0.0 {
                return Ok(v.scale);
            }
            match v.parent {
                Some(p) => v = self.view(p)?,
                None => return Ok(1.0),
            }
        }
        Ok(1.0)
    }

    /// Sets a view's scale (0 = automatic, or the parent's for projected/auxiliary views).
    /// The scale is set as a value of its own, not one of the named scales.
    pub fn set_view_scale(&mut self, id: ViewId, scale: f64) -> DrawingResult<()> {
        check_scale(scale)?;
        self.or_restored(|d| {
            let view = d.view_mut(id)?;
            view.scale = scale;
            view.scale_id = None;
            d.regenerate_view(id)
        })
    }

    /// Runs a change, putting the drawing back as it was when the change fails part way
    /// (a scale too large to draw fails only once some views are redrawn).
    pub(crate) fn or_restored<T>(
        &mut self,
        change: impl FnOnce(&mut Self) -> DrawingResult<T>,
    ) -> DrawingResult<T> {
        let saved = self.clone();
        change(self).inspect_err(|_| *self = saved)
    }

    /// The display style (from-parent as set; see [`view_effective_style`](Self::view_effective_style)).
    pub fn view_style(&self, id: ViewId) -> DrawingResult<DrawingViewStyleTypes> {
        Ok(self.view(id)?.style)
    }

    /// Sets the display style. From-parent is refused on base views.
    pub fn set_view_style(
        &mut self,
        id: ViewId,
        style: DrawingViewStyleTypes,
    ) -> DrawingResult<()> {
        let kind = self.view(id)?.kind;
        if style == DrawingViewStyleTypes::Unknown {
            return Err(DrawingError::bad_call(
                "the unknown view style cannot be set",
            ));
        }
        if style == DrawingViewStyleTypes::FromParent && kind == ViewTypes::Base {
            return Err(DrawingError::bad_call(
                "an inherited style needs a parent view",
            ));
        }
        if style == DrawingViewStyleTypes::FromParent
            && !matches!(kind, ViewTypes::Projected | ViewTypes::Auxiliary)
        {
            check_status(EngineStatus::InvalidInput, "view style update")?;
        }
        // the saved geometry holds only the edges its style showed
        self.require_design(self.view(id)?.style != style, "view style")?;
        self.view_mut(id)?.style = style;
        self.regenerate_view(id)
    }

    /// Tangent-edge display.
    pub fn view_tangent_edges(&self, id: ViewId) -> DrawingResult<TangentEdgeDisplayTypes> {
        Ok(self.view(id)?.tangent)
    }

    /// Sets the tangent-edge display.
    pub fn set_view_tangent_edges(
        &mut self,
        id: ViewId,
        value: TangentEdgeDisplayTypes,
    ) -> DrawingResult<()> {
        if value == TangentEdgeDisplayTypes::Unknown {
            return Err(DrawingError::bad_call(
                "the unknown tangent edge display cannot be set",
            ));
        }
        self.require_design(self.view(id)?.tangent != value, "tangent edge display")?;
        self.view_mut(id)?.tangent = value;
        self.regenerate_view(id)
    }

    /// Interference-edge display.
    pub fn view_show_interference_edges(&self, id: ViewId) -> DrawingResult<bool> {
        Ok(self.view(id)?.interference)
    }

    /// Sets the interference-edge display.
    pub fn set_view_show_interference_edges(&mut self, id: ViewId, on: bool) -> DrawingResult<()> {
        self.view_mut(id)?.interference = on;
        Ok(())
    }

    /// Thread-edge display.
    pub fn view_show_thread_edges(&self, id: ViewId) -> DrawingResult<bool> {
        Ok(self.view(id)?.thread)
    }

    /// Sets the thread-edge display.
    pub fn set_view_show_thread_edges(&mut self, id: ViewId, on: bool) -> DrawingResult<()> {
        self.view_mut(id)?.thread = on;
        Ok(())
    }

    fn require_center_options(&self, id: ViewId) -> DrawingResult<&View> {
        let v = self.view(id)?;
        if !matches!(
            v.kind,
            ViewTypes::Base | ViewTypes::Projected | ViewTypes::Auxiliary
        ) {
            return Err(DrawingError::bad_call(
                "center options apply only to base, projected and auxiliary views",
            ));
        }
        Ok(v)
    }

    /// A detached copy of a view's automatic center-mark options.
    pub fn view_center_mark_options(&self, id: ViewId) -> DrawingResult<CenterMarkOptions> {
        Ok(self.require_center_options(id)?.center_marks)
    }

    /// Applies automatic center-mark options and regenerates the marks.
    pub fn set_view_center_mark_options(
        &mut self,
        id: ViewId,
        options: CenterMarkOptions,
    ) -> DrawingResult<()> {
        self.require_center_options(id)?;
        self.view_mut(id)?.center_marks = options;
        self.refresh_automatic_center_marks(id)
    }

    /// A detached copy of a view's automatic center-line options.
    pub fn view_center_line_options(&self, id: ViewId) -> DrawingResult<CenterLineOptions> {
        Ok(self.require_center_options(id)?.center_lines)
    }

    /// Applies automatic center-line options.
    pub fn set_view_center_line_options(
        &mut self,
        id: ViewId,
        options: CenterLineOptions,
    ) -> DrawingResult<()> {
        self.require_center_options(id)?;
        self.require_design(
            self.view(id)?.center_lines != options,
            "center line options",
        )?;
        self.view_mut(id)?.center_lines = options;
        self.regenerate_view(id)
    }

    /// Lens length of a perspective view.
    pub fn view_lens_length(&self, id: ViewId) -> DrawingResult<PerspectiveLensLengthTypes> {
        let v = self.view(id)?;
        if v.kind != ViewTypes::Perspective {
            return Err(DrawingError::bad_call(
                "the lens length applies only to perspective views",
            ));
        }
        Ok(v.lens)
    }

    /// Sets the lens length of a perspective view.
    pub fn set_view_lens_length(
        &mut self,
        id: ViewId,
        lens: PerspectiveLensLengthTypes,
    ) -> DrawingResult<()> {
        self.view_lens_length(id)?;
        self.require_design(self.view(id)?.lens != lens, "lens length")?;
        self.view_mut(id)?.lens = lens;
        self.regenerate_view(id)
    }

    // -----------------------------------------------------------------------------------
    // View curves
    // -----------------------------------------------------------------------------------

    /// The curves of a view, in generation order.
    pub fn view_curves(&self, id: ViewId) -> DrawingResult<Vec<CurveRef>> {
        Ok(self
            .view(id)?
            .curves
            .iter()
            .map(|c| CurveRef {
                view: id,
                handle: c.handle,
            })
            .collect())
    }

    /// The curve at a position of a view's curve list.
    pub fn view_curve_item(&self, id: ViewId, index: usize) -> DrawingResult<CurveRef> {
        let v = self.view(id)?;
        v.curves
            .get(index)
            .map(|c| CurveRef {
                view: id,
                handle: c.handle,
            })
            .ok_or_else(rejected_index)
    }

    pub(crate) fn curve_record(&self, c: CurveRef) -> DrawingResult<&ViewCurveRecord> {
        self.view(c.view)?
            .curve(c.handle)
            .ok_or_else(|| DrawingError::bad_call("the view curve has no geometry"))
    }

    /// The curve type.
    pub fn curve_type(&self, c: CurveRef) -> DrawingResult<ViewCurveTypes> {
        Ok(self
            .curve_record(c)
            .map_or(ViewCurveTypes::Unknown, |r| r.geometry.curve_type()))
    }

    fn curve_point(&self, c: CurveRef, p: Option<Point2>) -> DrawingResult<DrawingPoint> {
        let p = p.ok_or_else(|| DrawingError::bad_call("the view curve has no geometry"))?;
        Ok(DrawingPoint::on_curve(self.from_paper(p), c))
    }

    /// Start point (lines, arcs, splines, polylines).
    pub fn curve_start_point(&self, c: CurveRef) -> DrawingResult<DrawingPoint> {
        let g = &self.curve_record(c)?.geometry;
        self.curve_point(c, g.start_point())
    }

    /// End point (lines, arcs, splines, polylines).
    pub fn curve_end_point(&self, c: CurveRef) -> DrawingResult<DrawingPoint> {
        let g = &self.curve_record(c)?.geometry;
        self.curve_point(c, g.end_point())
    }

    /// Mid point (lines).
    pub fn curve_mid_point(&self, c: CurveRef) -> DrawingResult<DrawingPoint> {
        let g = &self.curve_record(c)?.geometry;
        self.curve_point(c, g.mid_point())
    }

    /// Centre (arcs, circles, arc-like splines). A spline without a centre gives `None`.
    pub fn curve_center_point(&self, c: CurveRef) -> DrawingResult<Option<DrawingPoint>> {
        let g = &self.curve_record(c)?.geometry;
        if let ViewGeometry::Spline { center, .. } = g {
            return Ok(center.map(|p| DrawingPoint::on_curve(self.from_paper(p), c)));
        }
        self.curve_point(c, g.center()).map(Some)
    }

    fn model_size(&self, c: CurveRef, paper: f64) -> DrawingResult<f64> {
        let scale = self.measuring_scale(c.view)?;
        Ok(self.units().paper_to_document(paper / scale))
    }

    /// Length of a line curve: model size in the document unit (paper length over scale).
    pub fn curve_length(&self, c: CurveRef) -> DrawingResult<f64> {
        let r = self.curve_record(c)?;
        let ViewGeometry::Line { start, end } = r.geometry else {
            return Err(DrawingError::bad_call("the length applies only to lines"));
        };
        self.model_size(c, start.distance_to(end))
    }

    /// Radius of an arc or circle curve: model size in the document unit.
    pub fn curve_radius(&self, c: CurveRef) -> DrawingResult<f64> {
        let r = self.curve_record(c)?;
        match r.geometry {
            ViewGeometry::Arc { radius, .. } | ViewGeometry::Circle { radius, .. } => {
                self.model_size(c, radius)
            }
            _ => Err(DrawingError::bad_call(
                "the radius applies only to arcs and circles",
            )),
        }
    }
}

/// View labels: A, B, ... Z, AA, AB, ...
fn view_label(index: usize) -> String {
    crate::settings::alpha_label(index)
}

/// Paper length (mm) a center mark arm or center line runs past its feature: 3.5 mm on
/// ISO drawings, 0.12 inch on ASME drawings.
#[must_use]
pub fn center_extension_mm(standard: crate::enums::DrawingStandardTypes) -> f64 {
    match standard {
        crate::enums::DrawingStandardTypes::Iso => 3.5,
        crate::enums::DrawingStandardTypes::Asme => 0.12 * 25.4,
    }
}

/// Center lines of the cylinders and cones seen side-on (axis in the view plane): concave
/// faces (holes, cuts) when holes or cuts are asked for, convex faces (round extrudes) when
/// extrudes are. Each line spans the face along its axis and runs `overshoot` mm past both
/// ends.
fn axis_lines(
    bodies: &[(BRepBody, Matrix4)],
    projector: &Projector,
    placement: &Placement,
    options: &CenterLineOptions,
    overshoot: f64,
) -> Vec<(Point2, Point2)> {
    let frame = projector.frame();
    let mut out: Vec<(Point2, Point2)> = Vec::new();
    for (body, m) in bodies {
        let topo = body.topology();
        for fid in body.faces() {
            let Some(face) = topo.face(fid) else { continue };
            let mut s = face.surface.clone();
            if *m != Matrix4::IDENTITY && s.transform_proper(m).is_err() {
                continue;
            }
            let (origin, axis) = match &s {
                Surface::Cylinder(c) => (c.origin(), c.axis()),
                Surface::Cone(c) => (c.origin(), c.axis()),
                _ => continue,
            };
            let Some(axis) = axis.try_normalized() else {
                continue;
            };
            if axis.dot(frame.z).abs() > 1e-6 {
                continue;
            }
            // Extent of the face along the axis from its loop vertices, and a boundary point.
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            let mut boundary: Option<Point3> = None;
            for lid in &face.loops {
                let Some(lp) = topo.loop_(*lid) else { continue };
                for ce in &lp.coedges {
                    let Some(c) = topo.coedge(*ce) else { continue };
                    let Some(e) = topo.edge(c.edge) else { continue };
                    let Some(mut curve) = e.curve.clone() else {
                        continue;
                    };
                    if *m != Matrix4::IDENTITY && curve.transform_proper(m).is_err() {
                        continue;
                    }
                    let r = cw_math::eval::CurveEvaluator::parameter_range(&curve);
                    for t in [r.start, 0.5 * (r.start + r.end), r.end] {
                        if let Ok(p) = cw_math::eval::CurveEvaluator::point_at(&curve, t) {
                            let d = (p - origin).dot(axis);
                            lo = lo.min(d);
                            hi = hi.max(d);
                            boundary.get_or_insert(p);
                        }
                    }
                }
            }
            if !(lo.is_finite() && hi > lo) {
                continue;
            }
            let Some(edge_point) = boundary else { continue };
            let radius = ((edge_point - origin) - axis * (edge_point - origin).dot(axis)).length();
            let concave = round_face_is_concave(
                &(body.clone(), *m),
                edge_point,
                origin,
                axis,
                0.5 * (lo + hi),
                radius,
            );
            let wanted = match concave {
                Some(true) => options.is_applied_to_holes || options.is_applied_to_round_cuts,
                Some(false) => options.is_applied_to_round_extrudes,
                None => false,
            };
            if !wanted {
                continue;
            }
            let a0 = placement.map(projector.project(origin + axis * lo));
            let b0 = placement.map(projector.project(origin + axis * hi));
            let Some(dir) = (b0 - a0).try_normalized() else {
                continue;
            };
            let a = a0 - dir * overshoot;
            let b = b0 + dir * overshoot;
            let duplicate = out.iter().any(|(p, q)| {
                (p.distance_to(a) < 1e-6 && q.distance_to(b) < 1e-6)
                    || (p.distance_to(b) < 1e-6 && q.distance_to(a) < 1e-6)
            });
            if !duplicate && a.distance_to(b) > 1e-9 {
                out.push((a, b));
            }
        }
    }
    out
}

/// Whether a view's drawn geometry holds only finite numbers, so it can be saved and read
/// back.
fn geometry_is_finite(
    curves: &[ViewCurveRecord],
    edges: &[ProjectedEdge],
    axis_lines: &[(Point2, Point2)],
) -> bool {
    let p = |q: &Point2| q.x.is_finite() && q.y.is_finite();
    curves.iter().all(|c| c.geometry.is_finite())
        && edges
            .iter()
            .all(|e| e.geometry.is_finite() && e.curve.is_finite())
        && axis_lines.iter().all(|(a, b)| p(a) && p(b))
}

/// The error of a view whose scale makes its geometry too large to hold.
fn too_large() -> DrawingError {
    DrawingError::bad_call("the view's scale makes its geometry too large to draw")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes};
    use crate::model::{ModelBody, StaticModel};
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Point3, Vector3};

    fn block(l: f64, w: f64, h: f64) -> BRepBody {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::X,
            Vector3::Y,
            l,
            w,
            h,
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&obb).unwrap()
    }

    fn drawing_with_block() -> Drawing {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let model = StaticModel::new("Block")
            .with_body(ModelBody::new("Body1", "Block", block(10.0, 6.0, 4.0)))
            .into_ref();
        d.set_model_reference(model, None);
        d
    }

    fn base(d: &mut Drawing, x: f64, y: f64, scale: f64) -> ViewId {
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(x, y)));
        input.view_parameters.set_scale_value(scale).unwrap();
        let sheet = d.active_sheet();
        d.add_base_view(sheet, &input).unwrap()
    }

    #[test]
    fn base_view_places_and_scales_the_model() {
        let mut d = drawing_with_block();
        let v = base(&mut d, 100.0, 120.0, 1.0);
        let view = d.view(v).unwrap();
        assert_eq!(view.curves().len(), 4);
        let (lo, hi) = view.extent_mm().unwrap();
        // 10 x 6 cm at 1:1 is 100 x 60 mm centred on the placement point.
        assert!((lo.x - 50.0).abs() < 1e-6 && (hi.x - 150.0).abs() < 1e-6);
        assert!((lo.y - 90.0).abs() < 1e-6 && (hi.y - 150.0).abs() < 1e-6);
        let c = d.view_curves(v).unwrap()[0];
        assert_eq!(d.curve_type(c).unwrap(), ViewCurveTypes::Line);
        let len = d.curve_length(c).unwrap();
        assert!((len - 100.0).abs() < 1e-6 || (len - 60.0).abs() < 1e-6);
        // Scale 2: lengths still report model size.
        d.set_view_scale(v, 2.0).unwrap();
        let c = d.view_curves(v).unwrap()[0];
        let len2 = d.curve_length(c).unwrap();
        assert!((len2 - len).abs() < 1e-6);
        let p = d.curve_start_point(c).unwrap();
        assert_eq!(p.parent_curve(), Some(c));
    }

    #[test]
    fn automatic_scale_picks_a_standard_ratio() {
        let mut d = drawing_with_block();
        let v = base(&mut d, 100.0, 120.0, 0.0);
        // A 10 x 6 x 4 cm block has a 12.33 cm diagonal; A3 landscape reaches 11.5 cm:
        // 0.933 rounds up to 0.94 and snaps down to 1:2.
        assert_eq!(d.view_scale(v).unwrap(), 0.0);
        assert_eq!(d.view_effective_scale(v).unwrap(), 0.5);
        // Measurements of an automatically scaled view are on-sheet sizes.
        let c = d.view_curves(v).unwrap()[0];
        let len = d.curve_length(c).unwrap();
        assert!(
            (len - 50.0).abs() < 1e-6 || (len - 30.0).abs() < 1e-6,
            "{len}"
        );
        assert_eq!(auto_scale(152f64.sqrt(), 11.5, false), 0.5);
        assert_eq!(auto_scale(1.0, 11.5, false), 10.0);
        assert_eq!(auto_scale(1.0, 9.28, true), 8.0);
        assert_eq!(auto_scale(3.0, 9.28, true), 2.0);
        assert_eq!(auto_scale(10_000.0, 11.5, false), 0.00115);
        // a ratio is rounded up to the next hundredth with no allowance: a hair above 0.04
        // rounds to 0.05
        assert_eq!(auto_scale(1.0, 0.040_000_000_005, false), 0.05);
        assert_eq!(auto_scale(30_000.0, 11.5, false), 0.000383);
        assert_eq!(auto_scale(0.0, 11.5, false), 1.0);
        assert_eq!(auto_scale(10.0, 0.0, false), 1.0);
        assert_eq!(auto_scale(0.05, 11.5, false), 100.0);
        // A 0.2625 ratio rounds up to 0.27 and snaps to 1:4 on the longer list.
        assert_eq!(auto_scale(30.0, 7.875, true), 0.25);
        assert_eq!(auto_scale(30.0, 7.875, false), 0.2);
        assert_eq!(
            auto_scale_reach(
                SheetSizes::Custom,
                SheetOrientationTypes::Landscape,
                (300.0, 200.7)
            ),
            200.0 * CUSTOM_REACH_PER_MM
        );
        assert_eq!(
            auto_scale_reach(
                SheetSizes::AAsme,
                SheetOrientationTypes::Portrait,
                (215.9, 279.4)
            ),
            9.8298
        );
        assert!(auto_scale_uses_ansi_list(SheetSizes::Custom));
        assert!(auto_scale_uses_ansi_list(SheetSizes::BAsme));
        assert!(!auto_scale_uses_ansi_list(SheetSizes::A4Iso));
        assert_eq!(AutoScaleSource::Animation.reach_factor(), 2.5);
        assert_eq!(AutoScaleSource::FlatPattern.reach_factor(), 2.0);
        assert_eq!(
            auto_scale_reach(
                SheetSizes::A3Iso,
                SheetOrientationTypes::Portrait,
                (297.0, 420.0)
            ),
            11.69
        );
    }

    /// Builds a drawing of the given standard holding one body, sized and oriented before the
    /// base view is placed, and returns the automatic scale the view received.
    fn auto_scaled(
        standard: DrawingStandardTypes,
        units: DrawingUnitTypes,
        body: BRepBody,
        sheet: impl FnOnce(&mut Drawing, SheetId),
        orientation: ViewOrientationTypes,
    ) -> f64 {
        let mut d = Drawing::new(standard, units);
        let model = StaticModel::new("Part")
            .with_body(ModelBody::new("Body1", "Part", body))
            .into_ref();
        d.set_model_reference(model, None);
        let s = d.active_sheet();
        sheet(&mut d, s);
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(50.0, 50.0)));
        input.view_parameters.set_orientation(orientation).unwrap();
        input.view_parameters.set_scale_value(0.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        assert_eq!(d.view_scale(v).unwrap(), 0.0);
        d.view_effective_scale(v).unwrap()
    }

    #[test]
    fn automatic_scale_across_sheets_orientations_and_shapes() {
        use crate::drawing::CustomSheetSize;
        use crate::enums::ViewOrientationTypes as O;
        let iso = |size: SheetSizes, o: SheetOrientationTypes| {
            move |d: &mut Drawing, s: SheetId| {
                d.set_sheet_size(s, size).unwrap();
                d.set_sheet_orientation(s, o).unwrap();
            }
        };
        let (land, port) = (
            SheetOrientationTypes::Landscape,
            SheetOrientationTypes::Portrait,
        );
        let iso_mm = (DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let asme_in = (DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        // Each case: standard, block size (cm), sheet, view orientation, expected scale.
        // Expected values are worked by hand from the sheet reach and the block diagonal.
        type SheetSetup = Box<dyn FnOnce(&mut Drawing, SheetId)>;
        type Case = (
            (DrawingStandardTypes, DrawingUnitTypes),
            (f64, f64, f64),
            SheetSetup,
            O,
            f64,
        );
        let cases: Vec<Case> = vec![
            // diag 12.33: 38.7 / 12.33 = 3.14 -> 3 -> 2:1.
            (
                iso_mm,
                (10.0, 6.0, 4.0),
                Box::new(iso(SheetSizes::A0Iso, land)),
                O::Front,
                2.0,
            ),
            // 9.0 / 12.33 = 0.73 -> 1:2.
            (
                iso_mm,
                (10.0, 6.0, 4.0),
                Box::new(iso(SheetSizes::A4Iso, port)),
                O::Front,
                0.5,
            ),
            // 23.39 / 12.33 = 1.90 -> 1 -> 1:1.
            (
                iso_mm,
                (10.0, 6.0, 4.0),
                Box::new(iso(SheetSizes::A1Iso, port)),
                O::Top,
                1.0,
            ),
            // The view orientation does not change the scale (3D diagonal).
            (
                iso_mm,
                (10.0, 6.0, 4.0),
                Box::new(iso(SheetSizes::A0Iso, land)),
                O::IsoTopRight,
                2.0,
            ),
            // diag 2.45: 11.69 / 2.45 = 4.77 -> 4 -> ISO offers 2:1.
            (
                iso_mm,
                (2.0, 1.0, 1.0),
                Box::new(iso(SheetSizes::A3Iso, port)),
                O::Right,
                2.0,
            ),
            // 11.0 / 2.45 = 4.49 -> 4 -> ASME offers 4:1.
            (
                asme_in,
                (2.0, 1.0, 1.0),
                Box::new(iso(SheetSizes::BAsme, port)),
                O::Front,
                4.0,
            ),
            // 37.46 / 2.45 = 15.29 -> 15 -> 10:1 (16:1 is too large).
            (
                asme_in,
                (2.0, 1.0, 1.0),
                Box::new(iso(SheetSizes::EAsme, land)),
                O::Front,
                10.0,
            ),
            // diag 45.83: 6.65 / 45.83 = 0.145 -> 0.15 -> ASME offers 1:8.
            (
                asme_in,
                (40.0, 20.0, 10.0),
                Box::new(iso(SheetSizes::AAsme, land)),
                O::Front,
                0.125,
            ),
            // 7.15 / 45.83 = 0.156 -> 0.16 -> ISO offers 1:10.
            (
                iso_mm,
                (40.0, 20.0, 10.0),
                Box::new(iso(SheetSizes::A4Iso, land)),
                O::Front,
                0.1,
            ),
            // Custom 200 x 150 mm: reach 150 * 0.0393701 = 5.906; / 12.33 = 0.479 -> 0.48 ->
            // custom sheets take the longer list, which offers 1:4.
            (
                iso_mm,
                (10.0, 6.0, 4.0),
                Box::new(|d: &mut Drawing, s: SheetId| {
                    let mut c = CustomSheetSize::default();
                    c.set_width(200.0).unwrap();
                    c.set_height(150.0).unwrap();
                    d.set_sheet_custom_size(s, &c).unwrap();
                }),
                O::Front,
                0.25,
            ),
        ];
        for (i, ((std, units), (l, w, h), sheet, o, expected)) in cases.into_iter().enumerate() {
            let got = auto_scaled(std, units, block(l, w, h), sheet, o);
            assert!(
                (got - expected).abs() < 1e-12,
                "case {i}: {got} != {expected}"
            );
        }
        // A non-box shape: a sphere of radius 2 cm has a 6.93 cm box diagonal;
        // 11.5 / 6.93 = 1.66 -> 1 -> 1:1 on A3 landscape.
        let sphere = TemporaryBRepManager::get()
            .create_sphere(Point3::new(0.0, 0.0, 0.0), 2.0)
            .unwrap();
        let got = auto_scaled(
            DrawingStandardTypes::Iso,
            DrawingUnitTypes::Millimeter,
            sphere,
            iso(SheetSizes::A3Iso, land),
            O::Front,
        );
        assert_eq!(got, 1.0);
    }

    #[test]
    fn projected_views_follow_the_projection_angle() {
        let mut d = drawing_with_block();
        let v = base(&mut d, 100.0, 120.0, 1.0);
        let sheet = d.active_sheet();
        let mut input = d.create_projected_view_input(v).unwrap();
        input.placement_point = Some(DrawingPoint::create(Point2::new(250.0, 100.0)));
        let right = d.add_projected_view(sheet, &input).unwrap();
        let rv = d.view(right).unwrap();
        // Aligned horizontally with the parent.
        assert!((rv.center_mm().y - 120.0).abs() < 1e-9);
        // ISO is first angle: the view placed on the right shows the left side (depth 4 cm
        // across, height 6 cm).
        let (lo, hi) = rv.extent_mm().unwrap();
        assert!(((hi.x - lo.x) - 40.0).abs() < 1e-6, "{lo:?} {hi:?}");
        assert!(((hi.y - lo.y) - 60.0).abs() < 1e-6);
        assert!(rv.frame().z.x < 0.0);
        assert_eq!(
            d.view_effective_style(right).unwrap(),
            DrawingViewStyleTypes::VisibleEdges
        );
        assert!(d.view_orientation(right).is_err());
        // The exact centre of the parent gives no direction.
        input.placement_point = Some(DrawingPoint::create(Point2::new(100.0, 120.0)));
        assert!(d.add_projected_view(sheet, &input).is_err());
        // Inside the box the diagonals decide: this point is in the right-hand triangle.
        input.placement_point = Some(DrawingPoint::create(Point2::new(140.0, 125.0)));
        let inner = d.add_projected_view(sheet, &input).unwrap();
        assert!((d.view(inner).unwrap().center_mm().y - 120.0).abs() < 1e-9);
        assert!(d.view(inner).unwrap().frame().z.x < 0.0);
        // The box edge (curves grown by 3.25 mm) still counts as inside: below the centre
        // line of the box but within its height, the triangle gives "right" again.
        assert_eq!(
            projection_side(
                Point2::new(153.25, 120.0),
                Point2::new(46.75, 86.75),
                Point2::new(153.25, 153.25)
            ),
            Some((1, 0))
        );
        assert_eq!(
            projection_side(
                Point2::new(153.26, 153.26),
                Point2::new(46.75, 86.75),
                Point2::new(153.25, 153.25)
            ),
            Some((1, 1))
        );
        // A point on a diagonal of the box falls to the side below that diagonal.
        let (lo, hi) = (Point2::new(0.0, 0.0), Point2::new(20.0, 10.0));
        assert_eq!(
            projection_side(Point2::new(14.0, 7.0), lo, hi),
            Some((1, 0))
        );
        assert_eq!(
            projection_side(Point2::new(6.0, 7.0), lo, hi),
            Some((-1, 0))
        );
        assert_eq!(
            projection_side(Point2::new(6.0, 3.0), lo, hi),
            Some((0, -1))
        );
        assert_eq!(
            projection_side(Point2::new(10.0, 9.0), lo, hi),
            Some((0, 1))
        );
        // Diagonal: an isometric view.
        input.placement_point = Some(DrawingPoint::create(Point2::new(250.0, 250.0)));
        let iso = d.add_projected_view(sheet, &input).unwrap();
        assert_eq!(
            d.view(iso)
                .unwrap()
                .curves()
                .iter()
                .filter(|c| c.is_visible())
                .count(),
            9
        );
        assert_eq!(d.view_count(sheet).unwrap(), 4);
    }

    #[test]
    fn view_setters_check_the_view_type() {
        let mut d = drawing_with_block();
        let v = base(&mut d, 100.0, 120.0, 1.0);
        assert!(
            d.set_view_style(v, DrawingViewStyleTypes::FromParent)
                .is_err()
        );
        assert!(d.set_view_style(v, DrawingViewStyleTypes::Unknown).is_err());
        assert!(d.set_view_scale(v, -1.0).is_err());
        assert!(d.view_lens_length(v).is_err());
        assert!(
            d.set_view_tangent_edges(v, TangentEdgeDisplayTypes::Unknown)
                .is_err()
        );
        d.set_view_style(v, DrawingViewStyleTypes::VisibleAndHiddenEdges)
            .unwrap();
        assert_eq!(d.view(v).unwrap().curves().len(), 4);
        d.set_view_orientation(v, ViewOrientationTypes::IsoTopRight)
            .unwrap();
        let view = d.view(v).unwrap();
        assert_eq!(view.curves().iter().filter(|c| !c.is_visible()).count(), 3);
        let mut p = d.create_perspective_view_input();
        assert!(
            p.view_parameters
                .set_style(DrawingViewStyleTypes::FromParent)
                .is_err()
        );
        p.placement_point = Some(DrawingPoint::create(Point2::new(300.0, 200.0)));
        let sheet = d.active_sheet();
        let pv = d.add_perspective_view(sheet, &p).unwrap();
        assert_eq!(
            d.view_lens_length(pv).unwrap(),
            PerspectiveLensLengthTypes::Lens90mm
        );
        assert!(d.view_center_mark_options(pv).is_err());
    }

    #[test]
    fn auxiliary_view_looks_across_an_edge() {
        let mut d = drawing_with_block();
        let v = base(&mut d, 100.0, 120.0, 1.0);
        let sheet = d.active_sheet();
        let mut input = d.create_auxiliary_view_input(v).unwrap();
        let curves = d.view_curves(v).unwrap();
        // The top edge of the front view.
        let top = *curves
            .iter()
            .find(|c| {
                let a = d.curve_start_point(**c).unwrap().coordinate();
                let b = d.curve_end_point(**c).unwrap().coordinate();
                (a.y - 150.0).abs() < 1e-6 && (b.y - 150.0).abs() < 1e-6
            })
            .unwrap();
        d.set_auxiliary_orientation_edge(&mut input, top).unwrap();
        input.placement_point = Some(DrawingPoint::create(Point2::new(100.0, 230.0)));
        let aux = d.add_auxiliary_view(sheet, &input).unwrap();
        let av = d.view(aux).unwrap();
        // Looking down onto the top face: 10 x 4 cm.
        let (lo, hi) = av.extent_mm().unwrap();
        assert!(((hi.x - lo.x) - 100.0).abs() < 1e-6, "{lo:?} {hi:?}");
        assert!(((hi.y - lo.y) - 40.0).abs() < 1e-6);
        // An inherited scale reports the scale in use.
        assert_eq!(d.view_scale(aux).unwrap(), 1.0);
        assert_eq!(d.view_effective_scale(aux).unwrap(), 1.0);
        assert_eq!(av.label(), "A");
        assert_eq!(d.view(v).unwrap().label(), "");
        // An edge from another view is refused.
        let mut other = d.create_auxiliary_view_input(aux).unwrap();
        assert!(d.set_auxiliary_orientation_edge(&mut other, top).is_err());
    }

    #[test]
    fn views_need_a_design() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let mut input = d.create_base_view_input();
        let sheet = d.active_sheet();
        assert!(d.add_base_view(sheet, &input).is_err());
        input.placement_point = Some(DrawingPoint::create(Point2::new(1.0, 1.0)));
        let e = d.add_base_view(sheet, &input).unwrap_err();
        assert!(e.message().ends_with("base view creation."), "{e}");
    }

    #[test]
    fn curves_keep_their_handles_across_regeneration() {
        let mut d = drawing_with_block();
        let v = base(&mut d, 100.0, 120.0, 1.0);
        let before = d.view_curves(v).unwrap();
        d.set_view_scale(v, 0.5).unwrap();
        let after = d.view_curves(v).unwrap();
        assert_eq!(before, after);
        assert!(before[0].is_same(Some(&after[0])));
        assert!(!before[0].is_same(None));
    }

    #[test]
    fn concavity_looks_for_material_beyond_the_radius() {
        let cyl = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                2.0,
                Point3::new(0.0, 0.0, 3.0),
                2.0,
            )
            .unwrap();
        let body = (cyl, Matrix4::IDENTITY);
        let on_edge = Point3::new(2.0, 0.0, 0.0);
        // About its own axis the cylinder face is convex.
        assert_eq!(
            round_face_is_concave(&body, on_edge, Point3::ORIGIN, Vector3::Z, 1.5, 2.0),
            Some(false)
        );
        // Seen from an axis outside the body, the material lies beyond the radius: concave.
        assert_eq!(
            round_face_is_concave(
                &body,
                on_edge,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::Z,
                1.5,
                3.0
            ),
            Some(true)
        );
    }

    #[test]
    fn center_lines_overshoot_side_on_cylinders() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let cyl = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 0.0, 3.0),
                1.0,
            )
            .unwrap();
        let model = StaticModel::new("Pin")
            .with_body(ModelBody::new("Body1", "Pin", cyl))
            .into_ref();
        d.set_model_reference(model, None);
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(100.0, 100.0)));
        input.view_parameters.set_scale_value(1.0).unwrap();
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Top)
            .unwrap();
        input
            .view_parameters
            .center_line_options
            .is_applied_to_holes = true;
        let sheet = d.active_sheet();
        let v = d.add_base_view(sheet, &input).unwrap();
        // A boss is not a hole: no line.
        assert!(d.view(v).unwrap().axis_lines().is_empty());
        let mut o = d.view_center_line_options(v).unwrap();
        o.is_applied_to_round_extrudes = true;
        d.set_view_center_line_options(v, o).unwrap();
        let lines = d.view(v).unwrap().axis_lines().to_vec();
        assert_eq!(lines.len(), 1);
        // 30 mm long axis plus 3.5 mm past each end.
        assert!((lines[0].0.distance_to(lines[0].1) - 37.0).abs() < 1e-6);
    }
}
