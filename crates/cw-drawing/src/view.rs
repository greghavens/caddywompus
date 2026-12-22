//! Drawing views, their curves and sheet points (drawing spec §11, §12).
//!
//! A view projects the referenced design with [`crate::projection`] and places the result on
//! the sheet: the centre of the view's 2D extent sits on the view's placement point, scaled by
//! the view scale (model centimetres to paper millimetres times the scale). Curves keep their
//! handle across regeneration when they come from the same source edge or face.

use std::collections::HashMap;

use cw_brep::BRepBody;
use cw_geom::{Curve3D, Surface};
use cw_math::{Matrix4, Point2, Vector2};

use crate::drawing::{Drawing, SheetId, ViewId};
use crate::enums::{
    DrawingViewStyleTypes, PerspectiveLensLengthTypes, ProjectionAngleTypes,
    TangentEdgeDisplayTypes, ViewCurveTypes, ViewOrientationTypes, ViewTypes,
};
use crate::error::{
    DrawingError, DrawingResult, EngineStatus, check_status, rejected_index, rejected_value,
};
use crate::geometry2d::{Placement, ViewGeometry, extent_of};
use crate::projection::{
    CurveOrigin, HlrOptions, ProjectedCurve, Projector, ViewFrame, bodies_extent, project_bodies,
};
use crate::settings::{CenterLineOptions, CenterMarkOptions};

/// The standard view scales offered for automatic scaling (ISO 5455 ratios).
pub const STANDARD_SCALES: [f64; 19] = [
    0.001, 0.002, 0.005, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0,
    200.0, 500.0, 1000.0,
];

/// Fraction of the sheet width and height an automatically scaled base view may span.
pub const AUTO_SCALE_FILL: f64 = 0.35;

/// The automatic scale for a model extent (centimetres) on a paper size (mm): the largest
/// standard scale whose view spans at most [`AUTO_SCALE_FILL`] of the sheet in both
/// directions.
#[must_use]
pub fn auto_scale(extent_cm: (f64, f64), paper_mm: (f64, f64)) -> f64 {
    let (w, h) = (extent_cm.0 * 10.0, extent_cm.1 * 10.0);
    let limit = (paper_mm.0 * AUTO_SCALE_FILL, paper_mm.1 * AUTO_SCALE_FILL);
    STANDARD_SCALES
        .iter()
        .rev()
        .copied()
        .find(|s| w * s <= limit.0 + 1e-9 && h * s <= limit.1 + 1e-9)
        .unwrap_or(STANDARD_SCALES[0])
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
    /// A circular edge bounding a hole or round cut (an inner loop of a planar face).
    Hole,
    /// The circular edge of a round extrusion (the outer loop of a planar face).
    Boss,
    /// A partial arc on a cylindrical face (fillet).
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
    pub(crate) style: DrawingViewStyleTypes,
    pub(crate) tangent: TangentEdgeDisplayTypes,
    pub(crate) interference: bool,
    pub(crate) thread: bool,
    pub(crate) center_marks: CenterMarkOptions,
    pub(crate) center_lines: CenterLineOptions,
    pub(crate) lens: PerspectiveLensLengthTypes,
    pub(crate) curves: Vec<ViewCurveRecord>,
    /// Model-space anchor of the placement (centre of the view's 2D model extent).
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) anchor: Point2,
    /// Center lines of cylinders seen from the side (paper mm).
    #[serde(with = "crate::serde_util::vec_seg")]
    pub(crate) axis_lines: Vec<(Point2, Point2)>,
    /// Break windows: (start, end) along the view's longer paper axis (paper mm).
    pub(crate) breaks: Vec<(f64, f64)>,
    pub(crate) label: String,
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

    /// Break windows along the longer axis (paper mm).
    #[must_use]
    pub fn breaks(&self) -> &[(f64, f64)] {
        &self.breaks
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

    pub(crate) fn placement(&self) -> Placement {
        Placement {
            anchor: self.anchor,
            origin: self.center,
            k: 10.0 * self.effective_scale,
        }
    }

    pub(crate) fn curve(&self, handle: u64) -> Option<&ViewCurveRecord> {
        self.curves.iter().find(|c| c.handle == handle)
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

fn classify_round(body: &BRepBody, curve: &ProjectedCurve) -> Option<(RoundKind, f64)> {
    let CurveOrigin::Edge { edge, .. } = curve.origin else {
        return None;
    };
    let topo = body.topology();
    let e = topo.edge(edge)?;
    let (full, radius) = match &e.curve {
        Curve3D::Circle(c) => (true, c.radius()),
        Curve3D::Arc(a) => (false, a.radius()),
        _ => return None,
    };
    let mut inner = false;
    let mut outer_disk = false;
    let mut cylinder = false;
    for ce in topo.edge_coedges(edge) {
        let Some(c) = topo.coedge(*ce) else { continue };
        let Some(lp) = topo.loop_(c.in_loop) else {
            continue;
        };
        let Some(face) = topo.face(lp.face) else {
            continue;
        };
        match face.surface {
            Surface::Plane(_) => {
                let index = face.loops.iter().position(|l| *l == c.in_loop).unwrap_or(0);
                if index > 0 {
                    inner = true;
                } else if lp.coedges.len() == 1 {
                    outer_disk = true;
                }
            }
            Surface::Cylinder(_) | Surface::Cone(_) => cylinder = true,
            _ => {}
        }
    }
    if !full {
        return cylinder.then_some((RoundKind::Fillet, radius));
    }
    if inner {
        Some((RoundKind::Hole, radius))
    } else if outer_disk {
        Some((RoundKind::Boss, radius))
    } else {
        None
    }
}

/// Paper-space side of `p` relative to a box: (-1, 0, 1) per axis, 0 inside the span.
fn side_of(p: Point2, lo: Point2, hi: Point2) -> (i32, i32) {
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
    (sx, sy)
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
            style,
            tangent: p.tangent,
            interference: p.is_show_interference_edges,
            thread: p.is_show_thread_edges,
            center_marks: p.center_mark_options,
            center_lines: p.center_line_options,
            lens: PerspectiveLensLengthTypes::Lens90mm,
            curves: Vec::new(),
            anchor: Point2::ORIGIN,
            axis_lines: Vec::new(),
            breaks: Vec::new(),
            label: String::new(),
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
            style: p.style,
            tangent: p.tangent,
            interference: p.is_show_interference_edges,
            thread: p.is_show_thread_edges,
            center_marks: CenterMarkOptions::default(),
            center_lines: CenterLineOptions::default(),
            lens: p.lens_length,
            curves: Vec::new(),
            anchor: Point2::ORIGIN,
            axis_lines: Vec::new(),
            breaks: Vec::new(),
            label: String::new(),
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

    /// Adds a projected view: the side of the parent the placement point lies on chooses the
    /// direction (left/right/above/below: orthographic; a diagonal: isometric). Orthographic
    /// projections stay aligned with the parent. Scale and style come from the parent.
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
        let (sx, sy) = side_of(at, lo, hi);
        if (sx, sy) == (0, 0) {
            check_status(EngineStatus::InvalidInput, "projected view creation")?;
        }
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
            style: DrawingViewStyleTypes::FromParent,
            tangent: parent.tangent,
            interference: parent.interference,
            thread: parent.thread,
            center_marks: parent.center_marks,
            center_lines: parent.center_lines,
            lens: PerspectiveLensLengthTypes::Lens90mm,
            curves: Vec::new(),
            anchor: Point2::ORIGIN,
            axis_lines: Vec::new(),
            breaks: Vec::new(),
            label: String::new(),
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
            .auxiliary(line, toward)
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
            style,
            tangent: p.tangent,
            interference: p.is_show_interference_edges,
            thread: p.is_show_thread_edges,
            center_marks: p.center_mark_options,
            center_lines: p.center_line_options,
            lens: PerspectiveLensLengthTypes::Lens90mm,
            curves: Vec::new(),
            anchor: Point2::ORIGIN,
            axis_lines: Vec::new(),
            breaks: Vec::new(),
            label: String::new(),
        };
        self.insert_view(sheet, view, "auxiliary view creation")
    }

    /// Adds the flat pattern of a sheet-metal design as a view (automatic creation).
    pub(crate) fn add_flat_pattern_view(
        &mut self,
        sheet: SheetId,
        center_mm: Point2,
        scale: f64,
        style: DrawingViewStyleTypes,
        tangent: TangentEdgeDisplayTypes,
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
            style,
            tangent,
            interference: false,
            thread: false,
            center_marks: CenterMarkOptions::with_flag(true),
            center_lines: CenterLineOptions::default(),
            lens: PerspectiveLensLengthTypes::Lens90mm,
            curves: Vec::new(),
            anchor: Point2::ORIGIN,
            axis_lines: Vec::new(),
            breaks: Vec::new(),
            label: String::new(),
        };
        self.insert_view(sheet, view, "flat pattern view creation")
    }

    fn insert_view(&mut self, sheet: SheetId, mut view: View, op: &str) -> DrawingResult<ViewId> {
        if self.reference.is_none() {
            check_status(EngineStatus::DocumentRejected, op)?;
        }
        if view.kind == ViewTypes::FlatPattern {
            let has_flat = self
                .reference
                .as_ref()
                .is_some_and(|r| r.model.flat_pattern().is_some());
            if !has_flat {
                check_status(EngineStatus::InvalidInput, op)?;
            }
        }
        view.id = ViewId(self.next());
        let count = self
            .sheets
            .iter()
            .map(|s| s.content.views.len())
            .sum::<usize>();
        view.label = view_label(count);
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

    /// The style a view draws with (a from-parent style resolved through its parents).
    pub fn view_effective_style(&self, id: ViewId) -> DrawingResult<DrawingViewStyleTypes> {
        let v = self.view(id)?;
        Ok(self.effective_style(v))
    }

    fn view_bodies(&self, view: &View) -> Vec<(BRepBody, Matrix4)> {
        if view.kind == ViewTypes::FlatPattern {
            return self
                .reference
                .as_ref()
                .and_then(|r| r.model.flat_pattern())
                .map(|f| vec![(f.body.body, f.body.transform)])
                .unwrap_or_default();
        }
        self.model_bodies()
            .into_iter()
            .map(|b| (b.body, b.transform))
            .collect()
    }

    /// Recomputes a view's curves from the design, then its dependants (children that
    /// inherit, automatic center marks).
    pub(crate) fn regenerate_view(&mut self, id: ViewId) -> DrawingResult<()> {
        let view = self.view(id)?.clone();
        let sheet = self.view_sheet(id)?;
        let paper = self.sheet(sheet)?.paper_mm;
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
                ViewDirection::Auxiliary { line, toward } => {
                    parent.frame.auxiliary(line, toward).unwrap_or(frame)
                }
                _ => frame,
            };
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
        let projected = project_bodies(&bodies, &projector, &options);
        let model_pts: Vec<Point2> = projected
            .iter()
            .filter_map(|c| c.geometry.extent())
            .flat_map(|(a, b)| [a, b])
            .collect();
        let Some((lo, hi)) = extent_of(&model_pts) else {
            let v = self.view_mut(id)?;
            v.frame = frame;
            v.curves.clear();
            v.axis_lines.clear();
            return Ok(());
        };
        let anchor = lo.midpoint(hi);
        let effective = if view.scale > 0.0 {
            view.scale
        } else if let Some(s) = parent_scale {
            s
        } else {
            auto_scale((hi.x - lo.x, hi.y - lo.y), paper)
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
                .and_then(|(b, _)| classify_round(b, c));
            curves.push(ViewCurveRecord {
                handle,
                geometry: c.geometry.placed(&placement),
                visible: c.visible,
                tangent: c.tangent,
                origin: c.origin,
                round,
            });
        }
        let axis_lines = if view.center_lines.any() {
            axis_lines(&bodies, &projector, &placement, &view.center_lines)
        } else {
            Vec::new()
        };
        {
            let v = self.view_mut(id)?;
            v.frame = frame;
            v.anchor = anchor;
            v.effective_scale = effective;
            v.curves = curves;
            v.axis_lines = axis_lines;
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
        {
            let v = self.view_mut(id)?;
            v.orientation = orientation;
            v.frame = frame;
        }
        self.regenerate_view(id)
    }

    /// The scale setting of a view as reported: the effective scale (the automatic or
    /// inherited value when the setting is 0).
    pub fn view_scale(&self, id: ViewId) -> DrawingResult<f64> {
        Ok(self.view(id)?.effective_scale)
    }

    /// The stored scale setting (0 = automatic / inherit).
    pub fn view_scale_setting(&self, id: ViewId) -> DrawingResult<f64> {
        Ok(self.view(id)?.scale)
    }

    /// Sets a view's scale (0 = automatic, or the parent's for projected/auxiliary views).
    pub fn set_view_scale(&mut self, id: ViewId, scale: f64) -> DrawingResult<()> {
        check_scale(scale)?;
        self.view_mut(id)?.scale = scale;
        self.regenerate_view(id)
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
        let scale = self.view(c.view)?.effective_scale;
        let v = if scale > 0.0 { paper / scale } else { paper };
        Ok(self.units().paper_to_document(v))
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
    let mut n = index;
    let mut s = Vec::new();
    loop {
        s.push(b'A' + (n % 26) as u8);
        if n < 26 {
            break;
        }
        n = n / 26 - 1;
    }
    s.reverse();
    String::from_utf8(s).unwrap_or_default()
}

/// Center lines of the cylinders and cones whose axis lies in the view plane.
fn axis_lines(
    bodies: &[(BRepBody, Matrix4)],
    projector: &Projector,
    placement: &Placement,
    options: &CenterLineOptions,
) -> Vec<(Point2, Point2)> {
    let frame = projector.frame();
    let mut out: Vec<(Point2, Point2)> = Vec::new();
    for (body, m) in bodies {
        let topo = body.topology();
        for fid in body.faces() {
            let Some(face) = topo.face(fid) else { continue };
            let mut s = face.surface.clone();
            if *m != Matrix4::IDENTITY && s.transform_by(m).is_err() {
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
            // Holes and cuts are concave (inner loops); extrudes convex. Without a face sense,
            // the loop structure of the neighbours decides like for center marks.
            let wanted = options.is_applied_to_holes
                || options.is_applied_to_round_cuts
                || options.is_applied_to_round_extrudes;
            if !wanted {
                continue;
            }
            // Extent of the face along the axis from its loop vertices.
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for lid in &face.loops {
                let Some(lp) = topo.loop_(*lid) else { continue };
                for ce in &lp.coedges {
                    let Some(c) = topo.coedge(*ce) else { continue };
                    let Some(e) = topo.edge(c.edge) else { continue };
                    let mut curve = e.curve.clone();
                    if *m != Matrix4::IDENTITY && curve.transform_by(m).is_err() {
                        continue;
                    }
                    let r = cw_math::eval::CurveEvaluator::parameter_range(&curve);
                    for t in [r.start, 0.5 * (r.start + r.end), r.end] {
                        if let Ok(p) = cw_math::eval::CurveEvaluator::point_at(&curve, t) {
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
            let overshoot = 0.1 * (hi - lo);
            let a = placement.map(projector.project(origin + axis * (lo - overshoot)));
            let b = placement.map(projector.project(origin + axis * (hi + overshoot)));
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
        // 100 x 60 mm model; 35 % of A3 landscape is 147 x 103.95 mm: 1:1.
        assert_eq!(d.view_scale(v).unwrap(), 1.0);
        assert_eq!(d.view_scale_setting(v).unwrap(), 0.0);
        assert_eq!(auto_scale((100.0, 1.0), (420.0, 297.0)), 0.1);
        assert_eq!(auto_scale((1.0, 1.0), (420.0, 297.0)), 10.0);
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
        // Inside the parent's border: refused by the engine.
        input.placement_point = Some(DrawingPoint::create(Point2::new(100.0, 120.0)));
        assert!(d.add_projected_view(sheet, &input).is_err());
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
        // A projected view of an isometric view is refused? No: parents must be base or
        // projected, which the iso projected view is.
        assert_eq!(d.view_count(sheet).unwrap(), 3);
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
        assert_eq!(d.view_scale(aux).unwrap(), 1.0);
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
}
