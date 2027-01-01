//! Paper-space interaction and rendering, using the same display list as export.
pub(super) fn available(id: &str) -> bool {
    matches!(
        id,
        "FusionDrawingViewPerspectiveCommand" | "FusionDrawingViewAuxiliaryCommand"
    ) || trace(id).is_some()
        || matches!(
            id,
            "FusionDrawingViewSketchCommand"
                | "FusionDrawingViewSketchCloseCommand"
                | "FusionDrawingSketchCloseCommand"
                | "FusionDrawingMoveCmd"
                | "FusionDrawingRevisionTableCommand"
        )
        || measure(id).is_some()
        || matches!(
            id,
            "FusionDrawingCreatePartsListCommand"
                | "FusionDrawingPartsListTableCommand"
                | "FusionDrawingExportPartsListCommand"
        )
        || crate::chrome::DRAWING_FROM.contains(&id)
        || matches!(
            id,
            "DrawingReloadDocumentCommand"
                | "DrawingUndoCommand"
                | "DrawingRedoCommand"
                | "FusionDrawingUndoCommand"
                | "FusionDrawingRedoCommand"
                | "FusionDrawingExportPDFCommand"
                | "FusionDrawingExportDXFCommand"
                | "ExportFusionDrawingDocumentCommand"
                | "FusionDrawingFitCmd"
                | "FusionDrawingViewBaseCommand"
                | "FusionDrawingViewProjectCommand"
                | "FusionDrawingMTextCommand"
                | "FusionDrawingAutoDimensionCommand"
                | "FusionDrawingTidyUpCommand"
        )
}
use crate::{
    drafting::Product,
    error::{AppError, AppResult},
    shell::Shell,
};
use cw_drawing::{
    curve_display::DisplayedCurve,
    drawing::{Drawing, SheetId, SheetInput, ViewId},
    enums::{DrawingViewStyleTypes as Style, ViewOrientationTypes as Look},
    export::DrawingExportOptions as Options,
    geometry2d::ViewGeometry,
    render::{Primitive, SheetPicture, TextAnchor},
    settings::Color,
    table::TableType,
    view::{CurveRef, DrawingPoint},
};
use cw_math::Point2;
use eframe::egui::{self, Color32, Pos2, Rect, Ui, Vec2};
use std::path::Path;

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum MeasureKind {
    Linear,
    Aligned,
    Angle,
    Diameter,
    Radius,
    Arc,
    Mark,
    Single,
}

fn measure(id: &str) -> Option<MeasureKind> {
    let key = id.strip_prefix("FusionDrawing")?;
    Some(match key {
        "LinearDimensionCmd" => MeasureKind::Linear,
        "AlignedDimensionCmd" => MeasureKind::Aligned,
        "AngularDimensionCmd" => MeasureKind::Angle,
        "DiameterDimensionCmd" => MeasureKind::Diameter,
        "RadialDimensionCmd" => MeasureKind::Radius,
        "ArcDimensionCmd" => MeasureKind::Arc,
        "CentermarkCommand" => MeasureKind::Mark,
        "SingleDimensionCmd" => MeasureKind::Single,
        _ => return None,
    })
}

pub(crate) struct Measurement {
    first: Option<CurveRef>,
    second: Option<CurveRef>,
    /// Where the measured curves were picked on the sheet, in order.
    picks: Vec<Point2>,
    start: Option<DrawingPoint>,
    end: Option<DrawingPoint>,
    kind: MeasureKind,
}

fn pick(d: &Drawing, at: Point2, tolerance: f64) -> AppResult<CurveRef> {
    let mut best = None;
    let mut radius = tolerance;
    for view in d.sheet(d.active_sheet())?.content().views() {
        // the view's breaks are worked out once; each curve is measured as it is drawn
        let breaks = view.break_mapper();
        for curve in view.curves().iter().filter(|c| c.is_visible()) {
            let distance = if breaks.is_empty() {
                let g = curve.geometry();
                g.point_at(g.nearest_parameter(at))
                    .map_or(f64::INFINITY, |p| (p - at).length())
            } else {
                cw_drawing::render::drawn_pieces(curve.geometry(), &breaks)
                    .iter()
                    .map(|piece| piece.distance_to(at))
                    .fold(f64::INFINITY, f64::min)
            };
            if distance < radius {
                radius = distance;
                best = Some(CurveRef {
                    view: view.id(),
                    handle: curve.handle(),
                });
            }
        }
    }
    best.ok_or_else(|| AppError::bad_call("pick a visible edge"))
}

impl Measurement {
    fn prompt(&self) -> &str {
        if self.first.is_none() {
            return "Select a view curve.";
        }
        match self.kind {
            MeasureKind::Angle if self.second.is_none() => "Select the other line.",
            MeasureKind::Linear | MeasureKind::Aligned if self.end.is_none() => {
                "Select the second end point."
            }
            _ => "Place the dimension.",
        }
    }
    fn pick(&mut self, d: &Drawing, at: Point2, tolerance: f64) -> AppResult<bool> {
        let curve = pick(d, at, tolerance)?;
        // the end nearest the click where the ends are drawn; an end cut away by a break is
        // not drawn and cannot be taken
        let near = || -> AppResult<DrawingPoint> {
            let breaks = d.view(curve.view)?.break_mapper();
            let drawn = |p: DrawingPoint| {
                let paper = d.to_paper(p.coordinate());
                let x = breaks.along(paper);
                let cut = breaks.windows.iter().any(|(a, b)| x > *a && x < *b);
                (!cut).then(|| (breaks.map(paper) - at).length())
            };
            let ends = [d.curve_start_point(curve)?, d.curve_end_point(curve)?];
            ends.into_iter()
                .filter_map(|p| drawn(p).map(|dist| (dist, p)))
                .min_by(|x, y| x.0.total_cmp(&y.0))
                .map(|(_, p)| p)
                .ok_or_else(|| AppError::bad_call("pick an edge near a visible end"))
        };
        let first = self.first.is_none();
        match self.kind {
            MeasureKind::Mark => {
                self.first = Some(curve);
                self.picks = vec![at];
                return Ok(true);
            }
            MeasureKind::Angle if !first => {
                self.second = Some(curve);
                self.picks.push(at);
            }
            MeasureKind::Linear | MeasureKind::Aligned => {
                let point = near()?;
                if first {
                    self.start = Some(point);
                } else {
                    self.end = Some(point);
                }
            }
            MeasureKind::Single => {
                self.kind = if d.curve_radius(curve).is_ok() {
                    MeasureKind::Diameter
                } else {
                    self.start = Some(d.curve_start_point(curve)?);
                    self.end = Some(d.curve_end_point(curve)?);
                    MeasureKind::Aligned
                };
            }
            _ => {}
        }
        if first {
            self.first = Some(curve);
            self.picks = vec![at];
        }
        Ok(false)
    }
}

fn csv(d: &Drawing, path: &Path) -> AppResult<()> {
    let id = d
        .table_item(d.active_sheet(), TableType::PartsList, 0)?
        .ok_or_else(|| AppError::bad_call("insert a parts list first"))?;
    let (_, rows) = d.table_cells(id)?;
    let mut data = String::new();
    for row in rows {
        let fields: Vec<_> = row
            .into_iter()
            .map(|s| format!("\"{}\"", s.replace('"', "\"\"")))
            .collect();
        data.push_str(&fields.join(","));
        data.push_str("\r\n");
    }
    std::fs::write(path, data).map_err(|e| AppError::failed(e.to_string()))
}

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Trace {
    Line,
    Rectangle,
    Arc,
    Circle,
    Ellipse,
}
fn trace(id: &str) -> Option<Trace> {
    Some(match id.strip_prefix("FusionDrawing")? {
        "LineCommand" => Trace::Line,
        "RectangleCommand" => Trace::Rectangle,
        "ArcCommand" => Trace::Arc,
        "CircleCommand" => Trace::Circle,
        "EllipseCommand" => Trace::Ellipse,
        _ => return None,
    })
}

impl Trace {
    fn insert(
        self,
        d: &mut Drawing,
        sheet: SheetId,
        existing: Option<String>,
        points: &[Point2],
    ) -> cw_drawing::error::DrawingResult<String> {
        let name = if let Some(name) = existing {
            name
        } else {
            d.add_sketch(sheet, "")?
        };
        let owner = cw_drawing::sketch::SketchOwner::Sketch(sheet, name.clone());
        match self {
            Self::Line => d.add_sketch_lines(&owner, points)?,
            Self::Rectangle => d.add_sketch_rectangle(&owner, points[0], points[1])?,
            Self::Circle => {
                d.add_sketch_circle(&owner, points[0], (points[1] - points[0]).length())?
            }
            Self::Arc => d.add_sketch_arc(&owner, points[0], points[1], points[2])?,
            Self::Ellipse => d.add_sketch_ellipse(&owner, points[0], points[1], points[2])?,
        }
        Ok(name)
    }
}

#[derive(Default)]
pub(crate) enum Placement {
    #[default]
    Select,
    Base,
    Perspective,
    Auxiliary(Option<CurveRef>),
    Projected,
    Text(String),
    Sketch(Trace, Vec<Point2>),
    Move(ViewId),
    Revision(cw_drawing::table::RevisionTableRow),
    Measure(Measurement),
}
pub(crate) struct Paper {
    zoom: f32,
    pan: Vec2,
    pub selected: Option<ViewId>,
    mode: Placement,
    orientation: Look,
    pick_mm: f64,
    sketch: Option<String>,
    style: Style,
    cache: Option<(SheetId, u64, u64, SheetPicture)>,
    images: Vec<(std::sync::Arc<Vec<u8>>, egui::TextureHandle)>,
    /// The picture's NURBS curves, by primitive, each with the sampling kept for it.
    curves: Curves,
    /// The curve deviation the sheet viewer is configured with (see
    /// [`cw_drawing::curve_display::tessellation_deviation`]).
    pub(crate) configured_deviation: f64,
    /// The view being edited in the view editor.
    pub(crate) edit: Option<ViewEdit>,
    /// Counts changes shown while a view is edited, which are not yet a revision.
    preview: u64,
    /// The scale field of the base and perspective view commands.
    place_field: ScaleField,
    /// The scale those commands place views at, from a named scale or not; unset until the
    /// command works it out from the design.
    place_scale: Option<(f64, Option<u16>)>,
    /// The name of the design's automatic scale, which the command adds to the drawing's
    /// scale list (when no scale has that name) as it places a view.
    place_auto: Option<String>,
    /// A sheet click of the base or perspective view command, placed by the application
    /// once it has checked the design is still the one the drawing shows.
    pub(crate) place_click: Option<Point2>,
}

/// A scale field: its text, and whether the text reads as no scale.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct ScaleField {
    pub text: String,
    pub error: bool,
}

/// The view editor's state while a view is edited. Every change shows at once; finishing
/// the edit makes all of them one undo step, cancelling it restores `before`.
pub(crate) struct ViewEdit {
    pub view: ViewId,
    pub(super) before: Drawing,
    changed: bool,
    pub scale: ScaleField,
}

/// The four styles of a view command's style list, in the reference's order.
const STYLE_CHOICES: [(Style, &str); 4] = [
    (Style::VisibleEdges, "Visible Edges"),
    (Style::VisibleAndHiddenEdges, "Visible and Hidden Edges"),
    (Style::ShadedVisibleEdges, "Shaded"),
    (Style::ShadedAndHiddenEdges, "Shaded with Hidden Edges"),
];

/// A style list as a drop-down; returns the style picked.
fn style_dropdown(
    ui: &mut Ui,
    salt: impl std::hash::Hash + std::fmt::Debug,
    current: Style,
    choices: &[(Style, &'static str)],
) -> Option<Style> {
    let shown = choices
        .iter()
        .find(|(s, _)| *s == current)
        .map_or("", |(_, label)| *label);
    let mut picked = None;
    egui::ComboBox::from_id_salt(salt)
        .selected_text(shown)
        .show_ui(ui, |ui| {
            for (style, label) in choices {
                if ui.selectable_label(*style == current, *label).clicked() && *style != current {
                    picked = Some(*style);
                }
            }
        });
    picked
}

/// The key every view command's scale field keeps its recently used values under: the
/// base, perspective and edit commands share one list.
const SCALE_MRU: &str = "DrawingViewScale";

/// The entry of a scale field that leaves a view of a drawing template at the automatic
/// scale.
pub(crate) const AUTOMATIC: &str = "Automatic";

/// The right-click menu of a scale field, `None` standing for a separator: the values used
/// recently (oldest first), a separator, then the command's entries: [`AUTOMATIC`] when
/// `automatic`, then the scale list, with a separator after `100:1` (unless the annotations
/// are ANSI) and after the last architectural scale when another entry follows.
fn scale_field_menu(
    key: &str,
    list: &[cw_drawing::view_scale::EditorScale],
    ansi: bool,
    automatic: bool,
) -> Vec<Option<String>> {
    let mut out: Vec<Option<String>> = crate::mru::recent(key).into_iter().map(Some).collect();
    if !out.is_empty() && (automatic || !list.is_empty()) {
        out.push(None);
    }
    if automatic {
        out.push(Some(AUTOMATIC.to_owned()));
    }
    let mut divider = false;
    for entry in list {
        if divider {
            out.push(None);
        }
        divider = cw_drawing::view_scale::scale_menu_divider_after(&entry.name, ansi);
        out.push(Some(entry.name.clone()));
    }
    out
}

/// Whether a drawing's annotations are formatted to ANSI: the annotation format of the
/// drawing's document options, which its annotation settings set.
fn ansi_annotations(d: &Drawing) -> bool {
    d.document_settings().annotation_format() == "ANSI"
}

/// Shows a scale field with its right-click menu. Returns the text when it was typed or
/// picked from the menu, and the field's rectangle.
fn scale_field_ui(
    ui: &mut Ui,
    salt: impl std::hash::Hash + std::fmt::Debug,
    field: &mut ScaleField,
    menu: &[Option<String>],
) -> (Option<String>, Rect) {
    let mut out = None;
    let mut edit = egui::TextEdit::singleline(&mut field.text)
        .id_salt(salt)
        .desired_width(110.);
    if field.error {
        edit = edit.text_color(ui.visuals().error_fg_color);
    }
    let response = ui.add(edit);
    if response.changed() {
        out = Some(field.text.clone());
    }
    response.context_menu(|ui| {
        for entry in menu {
            match entry {
                None => {
                    ui.separator();
                }
                Some(name) => {
                    if ui.button(name).clicked() {
                        out = Some(name.clone());
                        ui.close();
                    }
                }
            }
        }
    });
    if let Some(text) = &out {
        field.text.clone_from(text);
    }
    (out, response.rect)
}
impl Paper {
    /// Drops the cached sheet picture, so the sheet is drawn again from the drawing.
    pub(super) fn redraw(&mut self) {
        self.cache = None;
    }

    pub(super) fn after_history(&mut self, drawing: &Drawing, previous: SheetId) {
        let sheet = drawing.active_sheet();
        if sheet != previous {
            *self = Self::default();
            return;
        }
        // Picks and partial line chains refer to the outgoing geometry.
        // Keep independent input, viewport settings and surviving owners.
        if matches!(
            self.mode,
            Placement::Sketch(..)
                | Placement::Move(_)
                | Placement::Measure(_)
                | Placement::Auxiliary(_)
                | Placement::Projected
        ) {
            self.mode = Placement::Select;
        }
        self.selected = self
            .selected
            .filter(|&id| drawing.view_sheet(id).ok() == Some(sheet));
        if self
            .sketch
            .as_deref()
            .is_some_and(|name| !matches!(drawing.sketch_by_name(sheet, name), Ok(Some(_))))
        {
            self.sketch = None;
        }
        // the drawing's scale list may have changed: the placement field is read again
        if self.place_scale.is_some_and(|(v, _)| v > 0.0) && !self.place_field.error {
            self.place_scale = Some(self.read_place_text(drawing, &self.place_field.text));
        }
    }

    /// The scale the placement field's `text` names: a scale of the drawing's list by its
    /// name, the pending automatic scale's name (which joins the list as a view is placed),
    /// else the text read as a scale of no name.
    fn read_place_text(&self, drawing: &Drawing, text: &str) -> (f64, Option<u16>) {
        use cw_drawing::view_scale::{ScaleEntry, parse_view_scale};
        let scales = drawing.view_scales();
        if let Some(i) = scales
            .iter()
            .position(|(n, _)| n == text && Drawing::listed_scale_name(n))
        {
            return (scales[i].1, u16::try_from(i).ok());
        }
        let value = match parse_view_scale(text) {
            Some(ScaleEntry::Explicit(v)) => v,
            _ => return self.place_scale.map_or((1.0, None), |(v, _)| (v, None)),
        };
        let pending = self.place_auto.as_deref().is_some_and(|a| {
            a == text
                && !scales
                    .iter()
                    .any(|(n, _)| n.to_lowercase() == a.to_lowercase())
        });
        (
            value,
            pending.then(|| u16::try_from(scales.len()).ok()).flatten(),
        )
    }
}
impl Default for Paper {
    fn default() -> Self {
        Self {
            zoom: 1.,
            pan: Vec2::ZERO,
            selected: None,
            mode: Placement::Select,
            orientation: Look::Front,
            pick_mm: 2.,
            sketch: None,
            style: Style::VisibleEdges,
            cache: None,
            images: Vec::new(),
            curves: Curves::new(),
            configured_deviation: cw_drawing::curve_display::CONFIGURED_DEVIATION,
            edit: None,
            preview: 0,
            place_field: ScaleField::default(),
            place_scale: None,
            place_click: None,
            place_auto: None,
        }
    }
}

fn rgb(c: Color) -> Color32 {
    Color32::from_rgba_unmultiplied(c.r, c.g, c.b, c.a)
}

#[derive(Clone, Copy)]
struct Map {
    origin: Pos2,
    scale: f32,
}
impl Map {
    fn screen(self, p: Point2) -> Pos2 {
        self.origin + egui::vec2(p.x as f32, -p.y as f32) * self.scale
    }
    fn paper(self, at: Pos2) -> Point2 {
        let delta = (at - self.origin) / self.scale;
        Point2::new(f64::from(delta.x), -f64::from(delta.y))
    }
}

type Images = Vec<(std::sync::Arc<Vec<u8>>, egui::TextureHandle)>;
type Curves = std::collections::HashMap<usize, DisplayedCurve>;

/// The points of a NURBS curve as the drawing viewer samples it at the painter's zoom: the
/// curve's sampling to the deviation of a device pixel there (see
/// [`cw_drawing::curve_display`]).
fn curve_points(
    p: &egui::Painter,
    map: Map,
    curve: &mut DisplayedCurve,
    configured: f64,
) -> Vec<Pos2> {
    let ppp = f64::from(p.pixels_per_point());
    let scale = f64::from(map.scale) * ppp;
    let device = [
        [scale, 0.0, 0.0, f64::from(map.origin.x) * ppp],
        [0.0, -scale, 0.0, f64::from(map.origin.y) * ppp],
    ];
    let clip = p.clip_rect();
    let viewport = [
        (f64::from(clip.min.x) * ppp) as i32,
        (f64::from(clip.min.y) * ppp) as i32,
        (f64::from(clip.max.x) * ppp) as i32,
        (f64::from(clip.max.y) * ppp) as i32,
    ];
    curve
        .samples(&device, viewport, configured)
        .iter()
        .map(|(_, q)| map.screen(Point2::new(q[0], q[1])))
        .collect()
}

fn paint(
    p: &egui::Painter,
    map: Map,
    pic: &SheetPicture,
    textures: &mut Images,
    curves: &mut Curves,
    configured: f64,
) {
    for (index, shape) in pic.primitives().enumerate() {
        match shape {
            Primitive::Shape { geometry, stroke } => {
                let points: Vec<_> = match geometry {
                    ViewGeometry::Spline { nurbs: Some(n), .. } => {
                        let curve = curves
                            .entry(index)
                            .or_insert_with(|| DisplayedCurve::new(n));
                        curve_points(p, map, curve, configured)
                    }
                    _ => geometry
                        .samples(64)
                        .into_iter()
                        .map(|q| map.screen(q))
                        .collect(),
                };
                let color = rgb(stroke.color);
                let width = (stroke.width as f32 * map.scale).max(0.65);
                let pen = egui::Stroke::new(width, color);
                let dashes = stroke.dashes();
                if dashes.len() < 2 {
                    p.add(egui::Shape::line(points, pen));
                } else {
                    let pattern: Vec<_> = dashes
                        .iter()
                        .map(|x| (x.abs() as f32 * map.scale).max(0.6))
                        .collect();
                    let mut at = 0;
                    let mut left = pattern[0];
                    for pair in points.windows(2) {
                        let edge = pair[1] - pair[0];
                        let length = edge.length();
                        if !length.is_finite() || length <= 0. {
                            continue;
                        }
                        let mut start = 0.;
                        while start < length {
                            let end = (start + left).min(length);
                            if end <= start {
                                break;
                            }
                            if at % 2 == 0 {
                                p.line_segment(
                                    [start, end].map(|s| pair[0] + edge * (s / length)),
                                    pen,
                                );
                            }
                            left -= end - start;
                            if left <= 0.0001 {
                                at = (at + 1) % pattern.len();
                                left = pattern[at];
                            }
                            start = end;
                        }
                    }
                }
            }
            Primitive::Fill { points, color } => {
                if points.len() >= 3 {
                    p.add(egui::Shape::convex_polygon(
                        points.iter().map(|&q| map.screen(q)).collect(),
                        rgb(*color),
                        egui::Stroke::NONE,
                    ));
                }
            }
            Primitive::Text {
                position,
                angle,
                height,
                text,
                anchor,
                color,
                underline,
                italic,
                bold,
                ..
            } => {
                let size = *height as f32 * map.scale;
                if size < 0.65 || size > 4096. {
                    continue;
                }
                let ink = rgb(*color);
                let mut job = egui::text::LayoutJob::simple_singleline(
                    text.clone(),
                    egui::FontId::proportional(size * 1.35),
                    ink,
                );
                for section in &mut job.sections {
                    section.format.italics = *italic;
                }
                let galley = p.layout_job(job);
                let width = galley.size().x;
                let x = match anchor {
                    TextAnchor::Left => 0.,
                    TextAnchor::Center => width / 2.,
                    TextAnchor::Right => width,
                };
                let rotation = egui::emath::Rot2::from_angle(-*angle as f32);
                let baseline = map.screen(*position) - rotation * egui::vec2(x, 0.);
                let label = egui::epaint::TextShape::new(
                    baseline - rotation * egui::vec2(0., size * 1.07),
                    galley,
                    ink,
                )
                .with_angle(-*angle as f32);
                if *bold {
                    let mut extra = label.clone();
                    extra.pos += rotation * egui::vec2(size * 0.035, 0.);
                    p.add(extra);
                }
                p.add(label);
                if *underline {
                    p.line_segment(
                        [0., width].map(|x| baseline + rotation * egui::vec2(x, size * 0.12)),
                        egui::Stroke::new(0.7, ink),
                    );
                }
            }
            Primitive::Image {
                data,
                origin,
                u,
                v,
                name,
                ..
            } => {
                let texture = if let Some((_, t)) = textures
                    .iter()
                    .find(|(bytes, _)| std::sync::Arc::ptr_eq(bytes, data))
                {
                    t.id()
                } else {
                    let Ok(r) = cw_translators::formats::raster::decode(data) else {
                        continue;
                    };
                    let pixels = egui::ColorImage::from_rgba_unmultiplied(
                        [r.width as usize, r.height as usize],
                        &r.rgba,
                    );
                    let handle = p.ctx().load_texture(name, pixels, Default::default());
                    let id = handle.id();
                    textures.push((data.clone(), handle));
                    id
                };
                let mut mesh = egui::Mesh::with_texture(texture);
                for (point, uv) in [
                    (*origin, [0., 1.]),
                    (*origin + *u, [1., 1.]),
                    (*origin + *u + *v, [1., 0.]),
                    (*origin + *v, [0., 0.]),
                ] {
                    mesh.vertices.push(egui::epaint::Vertex {
                        pos: map.screen(point),
                        uv: uv.into(),
                        color: Color32::WHITE,
                    });
                }
                mesh.indices.extend([0, 1, 2, 0, 2, 3]);
                p.add(egui::Shape::mesh(mesh));
            }
        }
    }
}

impl Product {
    pub(super) fn place(&mut self, at: Point2) -> AppResult<()> {
        let sheet = self.drawing.active_sheet();
        let point = Some(DrawingPoint::create(self.drawing.from_paper(at)));
        if let Placement::Measure(measuring) = &mut self.paper.mode {
            let complete = measuring.first.is_some()
                && match measuring.kind {
                    MeasureKind::Linear | MeasureKind::Aligned => measuring.end.is_some(),
                    MeasureKind::Angle => measuring.second.is_some(),
                    _ => true,
                };
            if !complete && !measuring.pick(&self.drawing, at, self.paper.pick_mm)? {
                return Ok(());
            }
            let Measurement {
                first,
                second,
                start,
                end,
                kind,
                ..
            } = *measuring;
            let picks = std::mem::take(&mut measuring.picks);
            self.edit("Dimension", |d| {
                let id = match kind {
                    MeasureKind::Mark => d.add_center_mark(
                        sheet,
                        first.ok_or_else(|| {
                            cw_drawing::error::DrawingError::bad_call("pick a circle")
                        })?,
                    ),
                    MeasureKind::Linear | MeasureKind::Aligned => d.add_linear_dimension(
                        sheet,
                        start.as_ref(),
                        end.as_ref(),
                        point.as_ref(),
                        kind == MeasureKind::Aligned,
                    ),
                    MeasureKind::Angle => {
                        d.add_angular_dimension(sheet, first, second, point.as_ref())
                    }
                    MeasureKind::Radius => d.add_radial_dimension(sheet, first, point.as_ref()),
                    MeasureKind::Arc => d.add_arc_length_dimension(sheet, first, point.as_ref()),
                    _ => d.add_diameter_dimension(sheet, first, point.as_ref()),
                }?;
                // the linear kinds measure picked points; the curve kinds keep their picks
                if !matches!(
                    kind,
                    MeasureKind::Mark | MeasureKind::Linear | MeasureKind::Aligned
                ) {
                    d.set_dimension_picks(id, &picks)?;
                }
                Ok(id)
            })?;
            self.paper.mode = Placement::Select;
            return Ok(());
        }
        if let Placement::Sketch(kind, points) = &mut self.paper.mode {
            let target = self.drawing.from_paper(at);
            let count = if matches!(kind, Trace::Arc | Trace::Ellipse) {
                3
            } else {
                2
            };
            if points.len() + 1 < count {
                points.push(target);
                return Ok(());
            }
            let mut vertices = points.clone();
            vertices.push(target);
            let existing = self.paper.sketch.clone();
            let shape = *kind;
            let name = self.edit("Drawing sketch", |d| {
                shape.insert(d, sheet, existing, &vertices)
            })?;
            self.paper.sketch = Some(name);
            self.paper.mode = if shape == Trace::Line {
                Placement::Sketch(shape, vec![target])
            } else {
                Placement::Select
            };
            return Ok(());
        }
        if matches!(self.paper.mode, Placement::Base | Placement::Perspective)
            && self.paper.place_scale.is_none()
        {
            self.start_placement_scale()?;
        }
        if matches!(self.paper.mode, Placement::Base | Placement::Perspective)
            && self.paper.place_field.error
        {
            // the scale field holds no scale: nothing is placed
            return Ok(());
        }
        let state = &self.paper;
        let (place_value, place_named) = state.place_scale.unwrap_or((1.0, None));
        let place_auto = state.place_auto.clone();
        let created = match &state.mode {
            Placement::Measure(_) | Placement::Sketch(..) => unreachable!(),
            Placement::Move(view) => {
                let id = *view;
                let delta = at - self.drawing.view(id)?.center_mm();
                self.edit("Move view", |d| d.move_view_by(id, delta))?;
                id
            }
            Placement::Revision(row) => {
                let row = row.clone();
                self.edit("Revision history", |d| {
                    if let Some(id) = d.revision_table(sheet)? {
                        d.add_revision(id, Some(&row))?;
                    } else {
                        let mut input = d.create_revision_table_input();
                        input.set_placement_point(point)?;
                        input.set_revision_table_rows(&[Some(row)])?;
                        d.add_revision_table(sheet, Some(&input))?;
                    }
                    Ok(())
                })?;
                self.paper.mode = Placement::Select;
                return Ok(());
            }
            Placement::Select => {
                // the view editor keeps its view
                if self.paper.edit.is_some() {
                    return Ok(());
                }
                let views = self.drawing.sheet(sheet)?.content().views();
                self.paper.selected = views
                    .iter()
                    .filter(|v| {
                        v.extent_mm().is_some_and(|(a, b)| {
                            at.x >= a.x - 2.
                                && at.x <= b.x + 2.
                                && at.y >= a.y - 2.
                                && at.y <= b.y + 2.
                        })
                    })
                    .min_by(|a, b| {
                        (a.center_mm() - at)
                            .length()
                            .total_cmp(&(b.center_mm() - at).length())
                    })
                    .map(|v| v.id());
                return Ok(());
            }
            Placement::Perspective => {
                let mut input = self.drawing.create_perspective_view_input();
                input.placement_point = point;
                input.view_parameters.set_orientation(state.orientation)?;
                input.view_parameters.set_scale_value(place_value)?;
                input.view_parameters.set_style(state.style)?;
                self.edit("Perspective view", |d| {
                    if let Some(name) = &place_auto {
                        d.add_view_scale(name);
                    }
                    let created = d.add_perspective_view(sheet, &input)?;
                    d.set_view_named_scale(created, place_named)?;
                    Ok(created)
                })?
            }
            Placement::Auxiliary(edge) => {
                if let Some(edge) = *edge {
                    let mut input = self.drawing.create_auxiliary_view_input(edge.view)?;
                    self.drawing
                        .set_auxiliary_orientation_edge(&mut input, edge)?;
                    input.placement_point = point;
                    self.edit("Auxiliary view", |d| d.add_auxiliary_view(sheet, &input))?
                } else {
                    let curve = pick(&self.drawing, at, state.pick_mm)?;
                    let mut input = self.drawing.create_auxiliary_view_input(curve.view)?;
                    self.drawing
                        .set_auxiliary_orientation_edge(&mut input, curve)?;
                    self.paper.mode = Placement::Auxiliary(Some(curve));
                    self.paper.selected = Some(curve.view);
                    return Ok(());
                }
            }
            Placement::Base => {
                let mut input = self.drawing.create_base_view_input();
                input.placement_point = point;
                input.view_parameters.set_orientation(state.orientation)?;
                input.view_parameters.set_scale_value(place_value)?;
                input.view_parameters.set_style(state.style)?;
                self.edit("Base view", |d| {
                    if let Some(name) = &place_auto {
                        d.add_view_scale(name);
                    }
                    let created = d.add_base_view(sheet, &input)?;
                    d.set_view_named_scale(created, place_named)?;
                    Ok(created)
                })?
            }
            Placement::Projected => {
                let parent = state
                    .selected
                    .ok_or_else(|| AppError::bad_call("select a parent view"))?;
                let mut input = self.drawing.create_projected_view_input(parent)?;
                input.placement_point = point;
                self.edit("Projected view", |d| d.add_projected_view(sheet, &input))?
            }
            Placement::Text(text) => {
                let mut input = self.drawing.create_text_input();
                input.placement_point = point;
                input.text_value.append_text(text);
                self.edit("Text", |d| d.add_text(sheet, &input))?;
                self.paper.mode = Placement::Select;
                return Ok(());
            }
        };
        if matches!(self.paper.mode, Placement::Base | Placement::Perspective) {
            // the command ending well keeps its scale field's text among recent values
            crate::mru::push(SCALE_MRU, &self.paper.place_field.text);
        }
        self.paper.selected = Some(created);
        self.paper.mode = Placement::Select;
        Ok(())
    }

    /// Whether the drawing is a drawing template.
    pub(super) fn is_template(&self) -> bool {
        self.template
    }

    /// The base and perspective view commands' scale list: the drawing's named scales, then
    /// the name of the design's automatic scale when the drawing has no scale of that name.
    pub(super) fn placement_scales(&self) -> Vec<cw_drawing::view_scale::EditorScale> {
        let mut list = cw_drawing::view_scale::placement_scale_list(&self.drawing);
        if let Some(name) = &self.paper.place_auto {
            let lower = name.to_lowercase();
            if !list.iter().any(|e| e.name.to_lowercase() == lower)
                && let Some(cw_drawing::view_scale::ScaleEntry::Explicit(value)) =
                    cw_drawing::view_scale::parse_view_scale(name)
            {
                // appended after every stored scale, listed or not
                let id = u16::try_from(self.drawing.view_scales().len()).ok();
                list.push(cw_drawing::view_scale::EditorScale {
                    name: name.clone(),
                    value,
                    id,
                });
            }
        }
        list
    }

    /// Works out the scale the base and perspective view commands start at: the design's
    /// automatic scale on the active sheet, by its name ([`Drawing::automatic_base_view_scale_name`]),
    /// read back as the scale field reads text. The name joins the command's scale list when
    /// no scale has it, and the field starts at the list's scale of that name.
    pub(super) fn start_placement_scale(&mut self) -> AppResult<()> {
        let sheet = self.drawing.active_sheet();
        let name = self.drawing.automatic_base_view_scale_name(sheet)?;
        self.paper.place_auto = Some(name.clone());
        let lower = name.to_lowercase();
        let entry = self
            .placement_scales()
            .into_iter()
            .find(|e| e.name.to_lowercase() == lower);
        let (text, scale) = match entry {
            Some(e) => (e.name, Some((e.value, e.id))),
            // a name that reads as no scale leaves the command at 1:1
            None => (name, None),
        };
        self.paper.place_field = ScaleField {
            error: scale.is_none(),
            text,
        };
        self.paper.place_scale = Some(scale.unwrap_or((1.0, None)));
        Ok(())
    }

    /// Reads text typed or picked in the base view command's scale field: [`AUTOMATIC`] in a
    /// drawing template, an entry of the scale list by its name, else a scale read as the
    /// view editor reads it. Text that is no scale of the view's own marks the field and
    /// keeps the scale.
    pub(super) fn type_placement_scale(&mut self, text: &str) {
        use cw_drawing::view_scale::{ScaleEntry, parse_view_scale};
        let read = if self.is_template() && text == AUTOMATIC {
            Some((0.0, None))
        } else {
            self.placement_scales()
                .into_iter()
                .find(|e| e.name == text)
                .map(|e| (e.value, e.id))
                .or_else(|| match parse_view_scale(text) {
                    Some(ScaleEntry::Explicit(v)) if v.is_finite() => Some((v, None)),
                    _ => None,
                })
        };
        let field = &mut self.paper.place_field;
        field.text = text.to_owned();
        field.error = read.is_none();
        if read.is_some() {
            self.paper.place_scale = read;
        }
    }

    /// Whether the view editor offers [`AUTOMATIC`] for a view: a base view of a drawing
    /// template.
    pub(super) fn edit_offers_automatic(&self, id: ViewId) -> bool {
        self.is_template()
            && self.drawing.view(id).is_ok_and(|v| {
                v.parent().is_none() && v.view_type() == cw_drawing::enums::ViewTypes::Base
            })
    }

    /// Opens the view editor on a view (ending any edit in progress). The scale field shows
    /// the view's scale, and keeps it among its recently used values unless it is the
    /// parent's.
    pub(super) fn begin_view_edit(&mut self, id: ViewId) -> AppResult<()> {
        self.cancel_view_edit();
        let text =
            if self.edit_offers_automatic(id) && self.drawing.view(id)?.scale_setting() <= 0.0 {
                AUTOMATIC.to_owned()
            } else {
                cw_drawing::view_scale::view_scale_text(&self.drawing, id)?
            };
        // the field keeps its text among its recently used values only while the view's
        // scale reads as unset: the parent's entry
        if text.contains('(') {
            crate::mru::push(SCALE_MRU, &text);
        }
        self.paper.mode = Placement::Select;
        self.paper.selected = Some(id);
        self.paper.edit = Some(ViewEdit {
            view: id,
            before: self.drawing.clone(),
            changed: false,
            scale: ScaleField { text, error: false },
        });
        Ok(())
    }

    /// Ends a view edit in progress and restores the drawing as it was before it.
    pub(super) fn cancel_view_edit(&mut self) {
        if let Some(edit) = self.paper.edit.take() {
            self.drawing = edit.before;
            self.paper.preview += 1;
        }
    }

    /// Ends a view edit in progress, keeping its changes as one undo step. The command
    /// ending well keeps the scale field's text among its recently used values.
    pub(super) fn finish_view_edit(&mut self) {
        if let Some(edit) = self.paper.edit.take() {
            crate::mru::push(SCALE_MRU, &edit.scale.text);
            if edit.changed {
                self.record_step("Edit View", edit.before);
            }
        }
    }

    /// Reads text typed or picked in the view editor's scale field and shows the view at
    /// that scale: an entry of the scale list by its name (the parent's entry making the
    /// view follow its parent), else a scale read by the editor's parser. Text that is no
    /// scale marks the field and leaves the view as it is.
    pub(super) fn type_view_scale(&mut self, text: &str) -> AppResult<()> {
        let Some(edit) = self.paper.edit.as_mut() else {
            return Ok(());
        };
        edit.scale.text = text.to_owned();
        let id = edit.view;
        let read = if text == AUTOMATIC && self.edit_offers_automatic(id) {
            Some((0.0, None))
        } else {
            cw_drawing::view_scale::read_editor_scale(&self.drawing, id, text)?
                .filter(|(v, _)| !v.is_infinite())
        };
        let applied = match read {
            // a scale too large to draw leaves the view as it was and marks the field
            Some((value, named)) => self
                .drawing
                .set_view_scale_from_editor(id, value, named)
                .ok(),
            None => None,
        };
        let edit = self.paper.edit.as_mut().expect("view edit");
        edit.scale.error = applied.is_none();
        if applied == Some(true) {
            edit.changed = true;
            self.paper.preview += 1;
        }
        Ok(())
    }

    /// Whether a sheet click would place a base or perspective view: one of those commands
    /// is running and its scale field holds a scale.
    pub(super) fn placement_ready(&self) -> bool {
        matches!(self.paper.mode, Placement::Base | Placement::Perspective)
            && !self.paper.place_field.error
    }

    /// Shows the edited view in a style picked from its style list.
    pub(super) fn set_edited_style(&mut self, style: Style) -> AppResult<()> {
        let Some(edit) = self.paper.edit.as_mut() else {
            return Ok(());
        };
        if self.drawing.view_style(edit.view)? == style {
            return Ok(());
        }
        self.drawing.set_view_style(edit.view, style)?;
        edit.changed = true;
        self.paper.preview += 1;
        Ok(())
    }

    /// The styles a view's style list offers, as the reference's view commands list them:
    /// the parent's (on a view that can inherit it) first, then the four styles.
    pub(super) fn style_choices(&self, id: Option<ViewId>) -> Vec<(Style, &'static str)> {
        let inherits = id
            .and_then(|id| self.drawing.view(id).ok())
            .is_some_and(|v| {
                v.parent().is_some()
                    && matches!(
                        v.view_type(),
                        cw_drawing::enums::ViewTypes::Projected
                            | cw_drawing::enums::ViewTypes::Auxiliary
                    )
            });
        inherits
            .then_some((Style::FromParent, "From Parent"))
            .into_iter()
            .chain(STYLE_CHOICES)
            .collect()
    }

    /// The controls of the selected view, or the view editor while the view is edited: its
    /// scale field (typed text is read at once; the right-click menu offers recently used
    /// values and the scale list), its style list, OK and Cancel. Escape cancels. Returns the
    /// scale field's rectangle while editing.
    fn view_controls(&mut self, ui: &mut Ui, id: ViewId) -> AppResult<Option<Rect>> {
        if self.paper.edit.as_ref().is_none_or(|e| e.view != id) {
            let mut edit = false;
            let mut move_it = false;
            ui.horizontal(|ui| {
                edit = ui.button("Edit View").clicked();
                move_it = ui.button("Move").clicked();
            });
            if move_it {
                self.cancel_view_edit();
                self.paper.mode = Placement::Move(id);
            }
            if edit {
                self.begin_view_edit(id)?;
            }
            return Ok(None);
        }
        let list = cw_drawing::view_scale::editor_scale_list(&self.drawing, id)?;
        let menu = scale_field_menu(
            SCALE_MRU,
            &list,
            ansi_annotations(&self.drawing),
            self.edit_offers_automatic(id),
        );
        let style = self.drawing.view_style(id)?;
        let styles = self.style_choices(Some(id));
        let mut field = self.paper.edit.as_ref().expect("view edit").scale.clone();
        let (mut typed, mut styled, mut ok, mut cancel) = (None, None, false, false);
        let row = ui.horizontal(|ui| {
            ui.label("Scale");
            let (text, rect) = scale_field_ui(ui, ("view scale", id), &mut field, &menu);
            typed = text;
            ui.label("Style");
            styled = style_dropdown(ui, ("view style", id), style, &styles);
            // text that reads as no scale holds the editor open
            ok = ui
                .add_enabled(!field.error, egui::Button::new("OK"))
                .clicked();
            cancel = ui.button("Cancel").clicked();
            rect
        });
        cancel |= ui.input(|i| i.key_pressed(egui::Key::Escape));
        if let Some(text) = typed {
            self.type_view_scale(&text)?;
        }
        if let Some(style) = styled {
            self.set_edited_style(style)?;
        }
        let invalid = self.paper.edit.as_ref().is_some_and(|e| e.scale.error);
        if cancel {
            self.cancel_view_edit();
        } else if ok && !invalid {
            self.finish_view_edit();
        }
        Ok(Some(row.inner))
    }

    fn sheets(&mut self, ui: &mut Ui) -> AppResult<()> {
        let current = self.drawing.active_sheet();
        let mut activate = None;
        let mut action = None;
        ui.horizontal_wrapped(|ui| {
            for id in self.drawing.sheet_ids() {
                if let Ok(s) = self.drawing.sheet(id) {
                    let response = ui.selectable_label(id == current, s.name());
                    if response.clicked() {
                        activate = Some(id);
                    }
                    response.context_menu(|ui| {
                        for label in ["Duplicate sheet", "Delete sheet"] {
                            if ui.button(label).clicked() {
                                action = Some((id, label));
                                ui.close();
                            }
                        }
                    });
                }
            }
            if ui.button("+").on_hover_text("New sheet").clicked() {
                action = Some((current, "New sheet"));
            }
        });
        if action.is_some() || activate.is_some_and(|id| id != current) {
            // another sheet ends a view edit in progress, discarding it
            self.cancel_view_edit();
        }
        if let Some((id, label)) = action {
            self.edit(label, |d| {
                match label {
                    "New sheet" => {
                        let added = d.add_sheet(&SheetInput::default())?;
                        d.activate_sheet(added)?;
                    }
                    "Duplicate sheet" => {
                        let copy = d.copy_sheet(id, "", false)?;
                        d.activate_sheet(copy)?;
                    }
                    _ => {
                        d.delete_sheet(id)?;
                    }
                }
                Ok(())
            })?;
        }
        if let Some(id) = activate {
            self.drawing.activate_sheet(id)?;
        }
        if current != self.drawing.active_sheet() {
            self.paper = Paper::default();
        }
        Ok(())
    }

    pub(super) fn show(&mut self, ui: &mut Ui) -> AppResult<()> {
        self.sheets(ui)?;
        let sheet = self.drawing.active_sheet();
        self.paper.selected = self
            .paper
            .selected
            .filter(|&v| self.drawing.view_sheet(v) == Ok(sheet));
        match &mut self.paper.mode {
            Placement::Base | Placement::Perspective => {
                if self.paper.place_scale.is_none() {
                    self.start_placement_scale()?;
                }
                let list = self.placement_scales();
                let menu = scale_field_menu(
                    SCALE_MRU,
                    &list,
                    ansi_annotations(&self.drawing),
                    self.is_template(),
                );
                let mut typed = None;
                ui.horizontal(|ui| {
                    ui.label("Orientation");
                    egui::ComboBox::from_id_salt("view-orientation")
                        .selected_text(format!("{:?}", self.paper.orientation))
                        .show_ui(ui, |ui| {
                            for view in [
                                Look::Front,
                                Look::Top,
                                Look::Right,
                                Look::Back,
                                Look::Left,
                                Look::Bottom,
                                Look::IsoTopRight,
                                Look::IsoTopLeft,
                            ] {
                                ui.selectable_value(
                                    &mut self.paper.orientation,
                                    view,
                                    format!("{view:?}"),
                                );
                            }
                        });
                    ui.label("Scale");
                    typed = scale_field_ui(ui, "place scale", &mut self.paper.place_field, &menu).0;
                    ui.label("Style");
                    let styles = self.style_choices(None);
                    if let Some(style) =
                        style_dropdown(ui, "place style", self.paper.style, &styles)
                    {
                        self.paper.style = style;
                    }
                });
                if let Some(text) = typed {
                    self.type_placement_scale(&text);
                }
            }
            Placement::Auxiliary(edge) => {
                ui.label(if edge.is_none() {
                    "Select a straight edge."
                } else {
                    "Place the auxiliary view."
                });
            }
            Placement::Projected => {
                ui.label("Pick the location of the projected view.");
            }
            Placement::Text(text) => {
                ui.horizontal(|ui| {
                    ui.label("Text");
                    ui.text_edit_singleline(text);
                });
            }
            Placement::Measure(measuring) => {
                ui.label(measuring.prompt());
            }
            Placement::Sketch(kind, points) => {
                let next = match (kind, points.len()) {
                    (Trace::Line, _) => "Next point",
                    (Trace::Rectangle, 0) => "First corner",
                    (Trace::Rectangle, _) => "Opposite corner",
                    (Trace::Circle | Trace::Ellipse, 0) => "Center",
                    (Trace::Circle, _) => "Radius point",
                    (Trace::Ellipse, 1) => "Major axis point",
                    (Trace::Ellipse, _) => "Minor axis point",
                    (_, 0) => "Start point",
                    (_, 1) => "Point on arc",
                    _ => "End point",
                };
                ui.label(next);
            }
            Placement::Move(_) => {
                ui.label("Place the view center.");
            }
            Placement::Revision(row) => {
                ui.horizontal_wrapped(|ui| {
                    for (name, field) in [
                        ("Revision", &mut row.rev),
                        ("Zone", &mut row.zone),
                        ("Sheet", &mut row.sht),
                        ("Description", &mut row.description),
                        ("Date", &mut row.date),
                        ("Approved", &mut row.approved),
                    ] {
                        ui.label(name);
                        ui.add(egui::TextEdit::singleline(field).desired_width(102.));
                    }
                });
            }
            Placement::Select => {
                if let Some(id) = self.paper.selected {
                    self.view_controls(ui, id)?;
                }
            }
        }
        if self
            .paper
            .cache
            .as_ref()
            .is_none_or(|(id, rev, preview, _)| {
                *id != sheet || *rev != self.revision || *preview != self.paper.preview
            })
        {
            self.paper.cache = Some((
                sheet,
                self.revision,
                self.paper.preview,
                self.drawing.render_sheet(sheet)?,
            ));
            self.paper.images.clear();
            self.paper.curves.clear();
        }
        let (response, painter) =
            ui.allocate_painter(ui.available_size(), egui::Sense::click_and_drag());
        let rect = response.rect;
        let state = &mut self.paper;
        if response.double_clicked() {
            state.zoom = 1.;
            state.pan = Vec2::ZERO;
        }
        if response.dragged() {
            state.pan += response.drag_delta();
        }
        if let Some(cursor) = response.hover_pos() {
            let delta = ui.input(|i| i.smooth_scroll_delta.y);
            if delta != 0. {
                let next = (state.zoom * (delta * 0.002).exp()).clamp(0.15, 40.);
                state.pan += (cursor - rect.center() - state.pan) * (1. - next / state.zoom);
                state.zoom = next;
            }
        }
        let (_, _, _, pic) = state.cache.as_ref().expect("sheet");
        let size = egui::vec2(pic.width as f32, pic.height as f32);
        let scale = ((rect.width() - 26.) / size.x)
            .min((rect.height() - 26.) / size.y)
            .max(0.01)
            * state.zoom;
        state.pick_mm = f64::from(7. / scale);
        let page = Rect::from_center_size(rect.center() + state.pan, size * scale);
        let map = Map {
            origin: page.left_bottom(),
            scale,
        };
        painter.rect_filled(page, 0., Color32::WHITE);
        paint(
            &painter,
            map,
            pic,
            &mut state.images,
            &mut state.curves,
            state.configured_deviation,
        );
        if let Some(id) = state.selected
            && let Ok(view) = self.drawing.view(id)
            && let Some((lo, hi)) = view.extent_mm()
        {
            let bounds = Rect::from_two_pos(map.screen(lo), map.screen(hi)).expand(3.);
            painter.rect_stroke(
                bounds,
                0.,
                egui::Stroke::new(1., ui.visuals().selection.stroke.color),
                egui::StrokeKind::Outside,
            );
        }
        if let Placement::Measure(measuring) = &state.mode {
            for c in [measuring.first, measuring.second].into_iter().flatten() {
                if let Ok(view) = self.drawing.view(c.view)
                    && let Some(curve) = view.curves().iter().find(|v| v.handle() == c.handle)
                {
                    // the pieces the sheet draws, so nothing is lit across a break's gap
                    let breaks = view.break_mapper();
                    for piece in cw_drawing::render::drawn_pieces(curve.geometry(), &breaks) {
                        let line = piece
                            .samples(64)
                            .into_iter()
                            .map(|p| map.screen(p))
                            .collect();
                        painter.add(egui::Shape::line(
                            line,
                            egui::Stroke::new(2., ui.visuals().selection.stroke.color),
                        ));
                    }
                }
            }
        }
        if let Placement::Sketch(_, points) = &state.mode {
            let mut trace: Vec<_> = points
                .iter()
                .map(|&p| map.screen(self.drawing.to_paper(p)))
                .collect();
            if let Some(cursor) = response.hover_pos() {
                trace.push(cursor);
            }
            if trace.len() > 1 {
                painter.add(egui::Shape::line(
                    trace,
                    egui::Stroke::new(1., ui.visuals().selection.stroke.color),
                ));
            }
        }
        if response.clicked()
            && let Some(pos) = response
                .interact_pointer_pos()
                .filter(|p| page.contains(*p))
        {
            if matches!(self.paper.mode, Placement::Base | Placement::Perspective) {
                // the design is checked again at the click, as it may have changed since
                // the command started
                self.paper.place_click = Some(map.paper(pos));
            } else {
                self.place(map.paper(pos))?;
            }
        }
        Ok(())
    }
}

pub(super) fn export(d: &Drawing, path: &Path) -> AppResult<()> {
    if path
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("csv"))
    {
        return csv(d, path);
    }
    let opts = match path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or_default()
        .to_ascii_lowercase()
        .as_str()
    {
        "pdf" => Options::Pdf(d.create_pdf_export_options(path.to_str())?),
        "dxf" => Options::Dxf(d.create_dxf_export_options(path.to_str())?),
        "dwg" => Options::Dwg(d.create_dwg_export_options(path.to_str())?),
        _ => return Err(AppError::bad_call("choose PDF, DXF or DWG")),
    };
    d.execute_export_with(
        Some(&opts),
        Some(&cw_translators::formats::drawing_cad::DrawingDwgWriter),
    )?;
    Ok(())
}
impl Shell {
    pub(crate) fn in_drawing(&self) -> bool {
        self.app
            .documents
            .active()
            .is_some_and(|d| d.drawing.is_some())
    }

    pub(crate) fn drawing_canvas(&mut self, ui: &mut Ui) {
        let configured = cw_drawing::curve_display::tessellation_deviation(
            crate::preferences::drawing_curve_tessellation(
                self.app.preferences.drawing_graphics.as_ref(),
            ),
        );
        if let Some(p) = self
            .app
            .documents
            .active_mut()
            .and_then(|d| d.drawing.as_deref_mut())
        {
            p.paper.configured_deviation = configured;
        }
        if let Some(p) = self
            .app
            .documents
            .active_mut()
            .and_then(|d| d.drawing.as_deref_mut())
            && let Err(error) = p.show(ui)
        {
            self.status = error.message().to_string();
        }
        let click = self
            .app
            .documents
            .active_mut()
            .and_then(|d| d.drawing.as_deref_mut())
            .and_then(|p| p.paper.place_click.take());
        if let Some(at) = click {
            let r = self
                .app
                .place_view_at(at, &mut crate::shell::DesktopPrompter);
            self.report_result("Drawing", r);
        }
    }

    pub(crate) fn run_drawing(&mut self, id: &str, arg: &str) -> bool {
        if crate::chrome::DRAWING_FROM.contains(&id) {
            let frame = (id == crate::chrome::DRAWING_FROM[1])
                .then(|| {
                    self.app
                        .documents
                        .active_id()
                        .and_then(|key| self.animations.get(&key))
                })
                .flatten()
                .map(|a| a.manager.active_storyboard());
            let answer = self.app.present_design(frame);
            self.report_result("Drawing", answer);
            return true;
        }
        if !self.in_drawing() {
            return false;
        }
        if matches!(
            id,
            "DrawingReloadDocumentCommand"
                | "FusionDrawingExportPDFCommand"
                | "FusionDrawingExportPartsListCommand"
                | "FusionDrawingExportDXFCommand"
                | "ExportFusionDrawingDocumentCommand"
                | "ExportCommand"
        ) && let Some(p) = self
            .app
            .documents
            .active_mut()
            .and_then(|d| d.drawing.as_deref_mut())
        {
            // another command ends a view edit in progress, discarding it
            p.cancel_view_edit();
        }
        match id {
            "DrawingReloadDocumentCommand" => {
                let r = self.app.update_drawing();
                self.report_result("Get latest", r);
            }
            "FusionDrawingUndoCommand" | "DrawingUndoCommand" => {
                let result = self.app.undo();
                self.report_result("Undo", result);
            }
            "FusionDrawingRedoCommand" | "DrawingRedoCommand" => {
                let result = self.app.redo();
                self.report_result("Redo", result);
            }
            "FusionDrawingExportPDFCommand"
            | "FusionDrawingExportPartsListCommand"
            | "FusionDrawingExportDXFCommand"
            | "ExportFusionDrawingDocumentCommand"
            | "ExportCommand" => {
                let ext = match id {
                    "FusionDrawingExportPartsListCommand" => "csv",
                    "FusionDrawingExportDXFCommand" => "dxf",
                    "ExportFusionDrawingDocumentCommand" => "dwg",
                    _ => "pdf",
                };
                if let Some(doc) = self.app.documents.active()
                    && let Some(drawing) = doc.drawing()
                {
                    let target = if arg.is_empty() {
                        rfd::FileDialog::new()
                            .set_file_name(format!("{}.{ext}", doc.name()))
                            .add_filter(ext, &[ext])
                            .save_file()
                    } else {
                        Some(arg.into())
                    };
                    if let Some(path) = target {
                        let target = crate::saving::Target::from(path).renamed(|path| {
                            if path.extension().is_none() {
                                path.with_extension(ext)
                            } else {
                                path
                            }
                        });
                        let path = target.path.clone();
                        let mut ask = |files: &[std::path::PathBuf]| {
                            arg.is_empty() && crate::saving::confirm(files)
                        };
                        let outcome = target
                            .write(&mut ask, |p| export(drawing, p))
                            .map_err(AppError::failed);
                        if self.report_result("Export", outcome).is_some() {
                            self.status = format!("Exported {}", path.display());
                        }
                    }
                }
            }
            _ => {
                // a view placed from a design changed since the drawing read it asks to Get
                // Latest first
                if matches!(
                    id,
                    "FusionDrawingViewBaseCommand" | "FusionDrawingViewPerspectiveCommand"
                ) {
                    match self
                        .app
                        .prepare_view_placement(&mut crate::shell::DesktopPrompter)
                    {
                        Ok(true) => {}
                        Ok(false) => return true,
                        Err(e) => {
                            self.report_result::<()>("Drawing", Err(e));
                            return true;
                        }
                    }
                }
                let Some(p) = self
                    .app
                    .documents
                    .active_mut()
                    .and_then(|d| d.drawing.as_deref_mut())
                else {
                    return false;
                };
                let Some(result) = p.command(id) else {
                    return false;
                };
                self.report_result("Drawing", result);
            }
        }
        true
    }
}
impl Product {
    fn command(&mut self, id: &str) -> Option<AppResult<()>> {
        let sheet = self.drawing.active_sheet();
        // Another drawing command ends a view edit in progress, discarding it.
        if id != "FusionDrawingFitCmd" && (id.starts_with("FusionDrawing") || id == "CancelCommand")
        {
            self.cancel_view_edit();
        }
        match id {
            "FusionDrawingViewEditCommand" => {
                let Some(view) = self.paper.selected else {
                    return Some(Err(AppError::bad_call("select a drawing view first")));
                };
                return Some(self.begin_view_edit(view));
            }
            "FusionDrawingFitCmd" => {
                self.paper.zoom = 1.;
                self.paper.pan = Vec2::ZERO;
            }
            _ if trace(id).is_some() => self.paper.mode = Placement::Sketch(trace(id)?, Vec::new()),
            "FusionDrawingViewSketchCommand" => {
                self.paper.sketch = None;
                self.paper.mode = Placement::Sketch(Trace::Line, Vec::new());
            }
            "FusionDrawingViewSketchCloseCommand" | "FusionDrawingSketchCloseCommand" => {
                self.paper.sketch = None;
                self.paper.mode = Placement::Select;
            }
            "FusionDrawingRevisionTableCommand" => {
                self.paper.mode = Placement::Revision(cw_drawing::table::RevisionTableRow::create())
            }
            "FusionDrawingMoveCmd" => {
                let Some(id) = self.paper.selected else {
                    return Some(Err(AppError::bad_call("select a drawing view first")));
                };
                self.paper.mode = Placement::Move(id);
            }
            "FusionDrawingViewPerspectiveCommand" => {
                self.paper.orientation = Look::IsoTopRight;
                self.paper.mode = Placement::Perspective;
                return Some(self.start_placement_scale());
            }
            "FusionDrawingViewAuxiliaryCommand" => self.paper.mode = Placement::Auxiliary(None),
            "FusionDrawingViewBaseCommand" => {
                self.paper.mode = Placement::Base;
                return Some(self.start_placement_scale());
            }
            "FusionDrawingViewProjectCommand" => {
                if self.paper.selected.is_none() {
                    self.paper.selected = self.drawing.view_item(sheet, 0).ok().flatten();
                }
                if self.paper.selected.is_none() {
                    return Some(Err(AppError::bad_call("create a base view first")));
                }
                self.paper.mode = Placement::Projected;
            }
            "FusionDrawingCreatePartsListCommand" | "FusionDrawingPartsListTableCommand" => {
                return Some(self.edit("Parts list", |d| {
                    d.add_parts_list(
                        sheet,
                        cw_drawing::enums::TableLocationTypes::TopRight,
                        true,
                        false,
                    )
                    .map(|_| ())
                }));
            }
            _ if measure(id).is_some() => {
                let kind = measure(id)?;
                self.paper.mode = Placement::Measure(Measurement {
                    kind,
                    first: None,
                    second: None,
                    picks: Vec::new(),
                    start: None,
                    end: None,
                });
            }
            "FusionDrawingMTextCommand" => self.paper.mode = Placement::Text(String::new()),
            "FusionDrawingAutoDimensionCommand" => {
                let view = self.paper.selected;
                return Some(self.edit("Auto dimension", |d| {
                    let mut input = d.create_auto_dimension_input(sheet)?;
                    input.set_view(view)?;
                    d.auto_dimension(sheet, Some(&input)).map(|_| ())
                }));
            }
            "FusionDrawingTidyUpCommand" => {
                return Some(self.edit("Tidy up", |d| d.tidy_up(sheet).map(|_| ())));
            }
            "CancelCommand" => {
                self.paper.mode = Placement::Select;
                self.paper.selected = None;
            }
            _ => return None,
        }
        Some(Ok(()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::geometry::{PrimitiveShape, SketchPlane};
    #[test]
    fn undoing_the_first_line_releases_the_removed_sketch_and_pending_points() {
        use cw_drawing::enums::{DrawingStandardTypes, DrawingUnitTypes};
        let mut product = Product::new(
            Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter),
            None,
            None,
        );
        let sheet = product.drawing.active_sheet();
        let line = |p: &mut Product| {
            p.command("FusionDrawingLineCommand").unwrap().unwrap();
            p.place(Point2::new(11., 17.)).unwrap();
            p.place(Point2::new(43., 23.)).unwrap();
        };
        product.paper.zoom = 2.;
        line(&mut product);
        assert!(product.paper.sketch.is_some());
        assert!(product.history(true));
        assert_eq!(product.drawing.sketch_count(sheet).unwrap(), 0);
        line(&mut product);
        assert_eq!(
            product.drawing.sketches(sheet).unwrap()[0].entities().len(),
            1
        );
        assert!(product.history(true));
        assert!(matches!(product.paper.mode, Placement::Select));
        assert!(product.paper.sketch.is_none());
        product
            .command("FusionDrawingLineCommand")
            .unwrap()
            .unwrap();
        product.place(Point2::new(9., 14.)).unwrap();
        assert!(product.history(false));
        assert!(matches!(product.paper.mode, Placement::Select));
        assert!(product.paper.sketch.is_none());
        assert_eq!(product.paper.zoom, 2.);
        assert_eq!(
            product.drawing.sketches(sheet).unwrap()[0].entities().len(),
            1
        );
    }

    fn paper(shell: &mut Shell) -> &mut Paper {
        &mut shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .drawing
            .as_mut()
            .unwrap()
            .paper
    }

    #[test]
    fn sheet_splines_are_sampled_by_zoom() {
        let mut shell = Shell::new(crate::app::Application::start(None));
        shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["37 mm", "22 mm", "11 mm"],
                3,
            )
            .unwrap();
        let mut prompt = crate::shell::DesktopPrompter;
        shell.run_command(crate::chrome::DRAWING_FROM[0], "", &mut prompt);
        assert!(shell.in_drawing());
        let p = shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .drawing
            .as_mut()
            .unwrap();
        let sheet = p.drawing.active_sheet();
        p.drawing.add_sketch(sheet, "").unwrap();
        let name = p.drawing.sketches(sheet).unwrap()[0].name().to_string();
        p.drawing
            .add_sketch_spline(
                &cw_drawing::sketch::SketchOwner::Sketch(sheet, name),
                cw_drawing::geometry2d::PlaneNurbs {
                    degree: 3,
                    knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                    control_points: vec![
                        Point2::new(40.0, 40.0),
                        Point2::new(40.0, 120.0),
                        Point2::new(120.0, 120.0),
                        Point2::new(120.0, 40.0),
                    ],
                    weights: Vec::new(),
                    periodic: false,
                    entity: None,
                },
            )
            .unwrap();
        p.paper.redraw();
        let frame = |shell: &mut Shell| {
            let context = egui::Context::default();
            let mut output = context.run_ui(
                egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(1280., 800.))),
                    ..Default::default()
                },
                |ui| shell.draw(ui),
            );
            output.textures_delta.clear();
        };
        // The first frame lays the shell out; the sheet takes its size from the second.
        frame(&mut shell);
        paper(&mut shell).redraw();
        frame(&mut shell);
        let first = paper(&mut shell)
            .curves
            .values()
            .map(|c| c.kept().len())
            .collect::<Vec<_>>();
        assert_eq!(first.len(), 1, "one sheet spline");
        // Zoomed in forty times, the spline is sampled finer.
        paper(&mut shell).zoom = 40.;
        frame(&mut shell);
        let zoomed = paper(&mut shell)
            .curves
            .values()
            .map(|c| c.kept().len())
            .collect::<Vec<_>>();
        assert!(zoomed[0] > first[0], "{first:?} {zoomed:?}");
        // Back out by less than a hundred times: the finer sampling is kept.
        paper(&mut shell).zoom = 1.;
        frame(&mut shell);
        let back = paper(&mut shell)
            .curves
            .values()
            .map(|c| c.kept().len())
            .collect::<Vec<_>>();
        assert_eq!(back, zoomed);
        // A new picture starts the curves afresh.
        paper(&mut shell).redraw();
        frame(&mut shell);
        let fresh = paper(&mut shell)
            .curves
            .values()
            .map(|c| c.kept().len())
            .collect::<Vec<_>>();
        assert_eq!(fresh, first);
        // A graphics profile setting the curve tessellation to 100 percent configures a
        // fortieth of the default deviation: the same zoom samples finer.
        assert_eq!(paper(&mut shell).configured_deviation, 10.0);
        shell.app.preferences.drawing_graphics = Some(crate::preferences::DrawingGraphicsProfile {
            curve_tessellation_tol: Some(100),
        });
        paper(&mut shell).redraw();
        frame(&mut shell);
        assert_eq!(paper(&mut shell).configured_deviation, 0.25);
        let finer = paper(&mut shell)
            .curves
            .values()
            .map(|c| c.kept().len())
            .collect::<Vec<_>>();
        assert!(finer[0] > first[0], "{first:?} {finer:?}");
    }

    #[test]
    fn the_drawing_curve_tessellation_comes_from_the_graphics_profile() {
        use crate::preferences::{DrawingGraphicsProfile, Preferences, drawing_curve_tessellation};
        // No profile: the viewer keeps its initial 0 percent.
        assert_eq!(drawing_curve_tessellation(None), 0);
        // A profile without the value: its default for a missing unsigned value.
        let empty = DrawingGraphicsProfile::default();
        assert_eq!(drawing_curve_tessellation(Some(&empty)), u32::MAX);
        let set = DrawingGraphicsProfile {
            curve_tessellation_tol: Some(100),
        };
        assert_eq!(drawing_curve_tessellation(Some(&set)), 100);
        // The options file keeps the profile, and keeps an empty one distinct from none.
        let mut prefs = Preferences::default();
        assert!(prefs.to_json().get("drawingGraphics").is_none());
        prefs.drawing_graphics = Some(set.clone());
        let back = Preferences::from_json(&prefs.to_json());
        assert_eq!(back.drawing_graphics, Some(set));
        prefs.drawing_graphics = Some(empty.clone());
        let back = Preferences::from_json(&prefs.to_json());
        assert_eq!(back.drawing_graphics, Some(empty));
        // A value outside 32 bits is not a stored value.
        let odd = Preferences::from_json(
            &serde_json::json!({ "drawingGraphics": { "CurveTessellationTol": 4_294_967_296_u64 } }),
        );
        assert_eq!(
            odd.drawing_graphics,
            Some(DrawingGraphicsProfile::default())
        );
    }

    #[test]
    fn from_design_enters_paper_space_and_saves_the_edited_sheet_in_all_print_formats() {
        let mut shell = Shell::new(crate::app::Application::start(None));
        shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["37 mm", "22 mm", "11 mm"],
                3,
            )
            .unwrap();
        let mut prompt = crate::shell::DesktopPrompter;
        let from = crate::chrome::DRAWING_FROM[0];
        assert!(shell.is_available(from));
        shell.run_command(from, "", &mut prompt);
        assert!(shell.in_drawing());
        let context = egui::Context::default();
        let mut output = context.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(1280., 800.))),
                ..Default::default()
            },
            |ui| shell.draw(ui),
        );
        output.textures_delta.clear();
        assert!(output.shapes.len() > 80);
        let p = shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .drawing
            .as_mut()
            .unwrap();
        let sheet = p.drawing.active_sheet();
        assert!(p.paper.cache.is_some());
        let before = p.drawing.view_count(sheet).unwrap();
        for (shape, count) in [
            ("Rectangle", 2),
            ("Circle", 2),
            ("Line", 2),
            ("Arc", 3),
            ("Ellipse", 3),
        ] {
            p.command(&format!("FusionDrawing{shape}Command"))
                .unwrap()
                .unwrap();
            for q in [
                Point2::new(10., 15.),
                Point2::new(25., 32.),
                Point2::new(35., 24.),
            ]
            .into_iter()
            .take(count)
            {
                p.place(q).unwrap();
            }
        }
        assert_eq!(p.drawing.sketch_count(sheet).unwrap(), 1);
        assert_eq!(p.drawing.sketches(sheet).unwrap()[0].entities().len(), 5);
        p.command("FusionDrawingViewSketchCloseCommand")
            .unwrap()
            .unwrap();
        p.command("FusionDrawingRevisionTableCommand")
            .unwrap()
            .unwrap();
        p.place(Point2::new(340., 256.)).unwrap();
        assert!(p.drawing.revision_table(sheet).unwrap().is_some());
        let view = p.drawing.view_item(sheet, 0).unwrap().unwrap();
        let original = p.drawing.view_scale(view).unwrap();
        let start = p.revision;
        let steps = p.undo_depth();
        let controls = egui::Context::default();
        // one frame of the view controls; returns the scale field's rectangle
        let frame = |p: &mut Product, events| {
            let mut field = None;
            let mut output = controls.run_ui(
                egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(700., 80.))),
                    events,
                    ..Default::default()
                },
                |ui| {
                    field = p.view_controls(ui, view).unwrap();
                },
            );
            // headless frames have no painter to apply font texture updates
            output.textures_delta.clear();
            field
        };
        let key = |key, modifiers| egui::Event::Key {
            key,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers,
        };
        // types into the scale field of the open view editor, replacing its text
        let typed = |p: &mut Product, text: &str| {
            let at = frame(p, vec![]).expect("view editor").center();
            let button = |pressed| egui::Event::PointerButton {
                pos: at,
                pressed,
                button: egui::PointerButton::Primary,
                modifiers: egui::Modifiers::default(),
            };
            frame(
                p,
                vec![egui::Event::PointerMoved(at), button(true), button(false)],
            );
            frame(
                p,
                vec![
                    key(egui::Key::A, egui::Modifiers::COMMAND),
                    egui::Event::Text(text.to_owned()),
                ],
            );
        };
        p.paper.selected = Some(view);
        assert_eq!(frame(p, vec![]), None);
        p.command("FusionDrawingViewEditCommand").unwrap().unwrap();
        // typed text is read at once and shown, but is no step until the edit is finished
        typed(p, "1:4");
        assert_eq!(p.drawing.view_scale(view).unwrap(), 0.25);
        assert_eq!(p.undo_depth(), steps);
        assert_eq!(p.revision, start);
        // text that is no scale above zero marks the field and leaves the view alone
        for text in ["0", "abc", "1:0", "-2"] {
            typed(p, text);
            assert_eq!(p.drawing.view_scale(view).unwrap(), 0.25, "{text}");
            assert!(p.paper.edit.as_ref().unwrap().scale.error, "{text}");
        }
        typed(p, "1/2\" = 1'-0\"");
        assert!((p.drawing.view_scale(view).unwrap() - 0.5 / 12.).abs() < 1e-15);
        assert!(!p.paper.edit.as_ref().unwrap().scale.error);
        // the scale and the hidden-edge change of one edit are one step
        p.set_edited_style(Style::VisibleAndHiddenEdges).unwrap();
        p.finish_view_edit();
        assert!(p.paper.edit.is_none());
        assert_eq!(p.undo_depth(), steps + 1);
        assert_eq!(p.label(true).as_deref(), Some("Edit View"));
        // an edit that changes nothing is no step
        p.begin_view_edit(view).unwrap();
        typed(p, "1/2\" = 1'-0\"");
        p.finish_view_edit();
        assert_eq!(p.undo_depth(), steps + 1);
        // Escape cancels the edit and its changes
        p.begin_view_edit(view).unwrap();
        typed(p, "1:8");
        assert_eq!(p.drawing.view_scale(view).unwrap(), 0.125);
        frame(p, vec![key(egui::Key::Escape, egui::Modifiers::NONE)]);
        assert!(p.paper.edit.is_none());
        assert!((p.drawing.view_scale(view).unwrap() - 0.5 / 12.).abs() < 1e-15);
        assert_eq!(p.undo_depth(), steps + 1);
        // Undo during an edit discards the edit, then undoes the step before it
        p.begin_view_edit(view).unwrap();
        typed(p, "1:8");
        assert!(p.history(true));
        assert!(p.paper.edit.is_none());
        assert_eq!(p.revision, start);
        assert_eq!(p.drawing.view_scale(view).unwrap(), original);
        assert!(p.history(false));
        assert!((p.drawing.view_scale(view).unwrap() - 0.5 / 12.).abs() < 1e-15);
        assert!(p.history(true));
        let edge = p
            .drawing
            .view(view)
            .unwrap()
            .curves()
            .iter()
            .find(|c| c.is_visible())
            .unwrap();
        let mid = edge.geometry().point_at(0.5).unwrap();
        p.command("FusionDrawingViewAuxiliaryCommand")
            .unwrap()
            .unwrap();
        p.place(mid).unwrap();
        p.place(Point2::new(280., 180.)).unwrap();
        assert_eq!(p.drawing.view_count(sheet).unwrap(), before + 1);
        assert!(p.history(true));
        p.command("FusionDrawingViewPerspectiveCommand")
            .unwrap()
            .unwrap();
        p.place(Point2::new(250., 200.)).unwrap();
        assert_eq!(p.drawing.view_count(sheet).unwrap(), before + 1);
        assert!(p.history(true));
        let n = p.drawing.dimension_count(sheet).unwrap();
        p.command("FusionDrawingSingleDimensionCmd")
            .unwrap()
            .unwrap();
        p.place(mid).unwrap();
        p.place(Point2::new(mid.x, mid.y + 15.)).unwrap();
        assert_eq!(p.drawing.dimension_count(sheet).unwrap(), n + 1);
        let center = p.drawing.view(view).unwrap().center_mm();
        p.paper.selected = Some(view);
        p.command("FusionDrawingMoveCmd").unwrap().unwrap();
        let dest = Point2::new(center.x + 10., center.y + 10.);
        p.place(dest).unwrap();
        assert_eq!(p.drawing.view(view).unwrap().center_mm(), dest);
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        p.place(Point2::new(90., 85.)).unwrap();
        p.command("FusionDrawingViewProjectCommand")
            .unwrap()
            .unwrap();
        p.place(Point2::new(210., 85.)).unwrap();
        assert_eq!(p.drawing.view_count(sheet).unwrap(), before + 2);
        p.command("FusionDrawingMTextCommand").unwrap().unwrap();
        let Placement::Text(text) = &mut p.paper.mode else {
            panic!()
        };
        "SECTION α".clone_into(text);
        p.place(Point2::new(45., 225.)).unwrap();
        assert_eq!(p.drawing.text_count(sheet).unwrap(), 1);
        shell.run_command("DrawingUndoCommand", "", &mut prompt);
        assert_eq!(
            shell
                .app
                .documents
                .active()
                .unwrap()
                .drawing()
                .unwrap()
                .text_count(sheet)
                .unwrap(),
            0
        );
        shell.run_command("DrawingRedoCommand", "", &mut prompt);
        let folder = tempfile::tempdir().unwrap();
        for (command, ext, prefix) in [
            ("FusionDrawingExportPDFCommand", "pdf", b"%PDF".as_slice()),
            ("FusionDrawingExportDXFCommand", "dxf", b"".as_slice()),
            (
                "ExportFusionDrawingDocumentCommand",
                "dwg",
                b"AC".as_slice(),
            ),
        ] {
            let dest = folder.path().join(format!("drawing.{ext}"));
            shell.run_command(command, dest.to_str().unwrap(), &mut prompt);
            let data = std::fs::read(&dest).unwrap_or_else(|_| panic!("{}", shell.status));
            assert!(data.len() > 500 && data.starts_with(prefix), "{ext}");
            if ext == "dxf" {
                assert!(String::from_utf8_lossy(&data).contains("ENTITIES"));
            }
        }
    }

    /// A drawing of a 37 x 22 x 11 mm box in a fresh application.
    fn box_drawing() -> crate::app::Application {
        let mut app = crate::app::Application::start(None);
        app.documents
            .active_mut()
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["37 mm", "22 mm", "11 mm"],
                3,
            )
            .unwrap();
        app.drawing_from_design().unwrap();
        app
    }

    fn product(app: &mut crate::app::Application) -> &mut Product {
        app.documents
            .active_mut()
            .unwrap()
            .drawing
            .as_mut()
            .unwrap()
    }

    #[test]
    fn a_broken_view_s_curves_are_picked_where_they_are_drawn() {
        use cw_drawing::enums::ViewTypes;
        use cw_drawing::render::{Primitive, layers};
        let mut app = crate::app::Application::start(None);
        app.documents
            .active_mut()
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["400 mm", "10 mm", "10 mm"],
                3,
            )
            .unwrap();
        app.drawing_from_design().unwrap();
        let p = product(&mut app);
        let base = view_of(p, ViewTypes::Base);
        let sheet = p.drawing.active_sheet();
        assert!(p.drawing.auto_break(sheet, Some(&[Some(base)])).unwrap());
        let view = p.drawing.view(base).unwrap();
        let (gap_lo, gap_hi) = {
            let map = view.break_mapper();
            assert!(map.horizontal && !map.is_empty());
            let lo = map.map(Point2::new(map.windows[0].0, 0.0)).x;
            (lo, lo + map.gap)
        };
        let (vlo, vhi) = view.extent_mm().unwrap();
        let pic = p.drawing.render_sheet(sheet).unwrap();
        let visible = pic
            .layers
            .iter()
            .find(|l| l.name == layers::VISIBLE)
            .unwrap();
        let mut beyond = 0;
        for prim in &visible.primitives {
            let Primitive::Shape { geometry, .. } = prim else {
                continue;
            };
            let Some((lo, hi)) = geometry.extent() else {
                continue;
            };
            let mid = lo.midpoint(hi);
            // the view's own straight lines along X, as drawn
            if (hi.x - lo.x) < 1.0
                || geometry.distance_to(mid) > 1e-9
                || lo.y < vlo.y - 1e-6
                || hi.y > vhi.y + 1e-6
                || lo.x < vlo.x - 1e-6
                || hi.x > vhi.x + 1e-6
            {
                continue;
            }
            if lo.x >= gap_hi - 1e-9 {
                beyond += 1;
            }
            let picked = super::pick(&p.drawing, mid, 0.5)
                .unwrap_or_else(|_| panic!("nothing picked at {mid:?} ({gap_lo}..{gap_hi})"));
            assert_eq!(picked.view, base);
        }
        assert!(beyond >= 2, "{beyond} lines past the gap");
        // a linear dimension on an edge running across the cut: a click just inside each
        // drawn end takes that end
        let map = view.break_mapper();
        let (left, right) = view
            .curves()
            .iter()
            .filter(|c| c.is_visible())
            .find_map(|c| {
                let pieces = cw_drawing::render::drawn_pieces(c.geometry(), &map);
                (pieces.len() == 2).then(|| {
                    let (l, _) = pieces[0].extent().unwrap();
                    let (_, r) = pieces[1].extent().unwrap();
                    (
                        l + cw_math::Vector2::new(0.3, 0.0),
                        r - cw_math::Vector2::new(0.3, 0.0),
                    )
                })
            })
            .expect("an edge across the cut");
        let mut m = super::Measurement {
            first: None,
            second: None,
            picks: Vec::new(),
            start: None,
            end: None,
            kind: super::MeasureKind::Linear,
        };
        assert!(!m.pick(&p.drawing, left, 0.5).unwrap());
        assert!(!m.pick(&p.drawing, right, 0.5).unwrap());
        let drawn = |q: cw_drawing::view::DrawingPoint| map.map(p.drawing.to_paper(q.coordinate()));
        assert!((drawn(m.start.unwrap()) - left).length() < 0.5);
        assert!((drawn(m.end.unwrap()) - right).length() < 0.5);
        // an aligned dimension on the bar's right end edge, placed in the drawn right half:
        // its dimension line is drawn where it was placed
        let (top, bottom) = view
            .curves()
            .iter()
            .filter(|c| c.is_visible())
            .filter_map(|c| {
                let pieces = cw_drawing::render::drawn_pieces(c.geometry(), &map);
                let (lo, hi) = pieces.first()?.extent()?;
                (pieces.len() == 1 && hi.x - lo.x < 1e-9 && hi.y - lo.y > 1.0).then_some((hi, lo))
            })
            .max_by(|a, b| a.0.x.total_cmp(&b.0.x))
            .unwrap();
        let place = Point2::new(top.x - 5.0, 0.5 * (top.y + bottom.y));
        p.paper.mode = Placement::Measure(super::Measurement {
            first: None,
            second: None,
            picks: Vec::new(),
            start: None,
            end: None,
            kind: super::MeasureKind::Aligned,
        });
        p.place(top - cw_math::Vector2::new(0.0, 0.3)).unwrap();
        p.place(bottom + cw_math::Vector2::new(0.0, 0.3)).unwrap();
        p.place(place).unwrap();
        assert!(matches!(p.paper.mode, Placement::Select));
        let pic = p.drawing.render_sheet(sheet).unwrap();
        let dims = pic
            .layers
            .iter()
            .find(|l| l.name == layers::DIMENSIONS)
            .unwrap();
        let on_place = dims.primitives.iter().any(|prim| {
            matches!(prim, Primitive::Shape { geometry: cw_drawing::geometry2d::ViewGeometry::Line { start, end }, .. }
                if (start.x - place.x).abs() < 1e-6 && (end.x - place.x).abs() < 1e-6 && (start.y - end.y).abs() > 1.0)
        });
        assert!(on_place, "no dimension line at x {}", place.x);
    }

    #[test]
    fn a_radius_dimension_keeps_where_its_circle_was_picked() {
        use cw_drawing::geometry2d::ViewGeometry;
        let mut app = crate::app::Application::start(None);
        app.documents
            .active_mut()
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Cylinder,
                SketchPlane::XY,
                &["60 mm", "10 mm"],
                3,
            )
            .unwrap();
        app.drawing_from_design().unwrap();
        let p = product(&mut app);
        let sheet = p.drawing.active_sheet();
        // a point on a circle some view draws
        let (center, radius) = p
            .drawing
            .sheet(sheet)
            .unwrap()
            .content()
            .views()
            .iter()
            .flat_map(|v| v.curves().iter())
            .find_map(|c| match c.geometry() {
                ViewGeometry::Circle { center, radius } => Some((*center, *radius)),
                _ => None,
            })
            .expect("a circle");
        let on = center + cw_math::Vector2::new(radius, 0.0);
        let before = p.drawing.sheet(sheet).unwrap().content().dimensions().len();
        p.paper.mode = Placement::Measure(super::Measurement {
            first: None,
            second: None,
            picks: Vec::new(),
            start: None,
            end: None,
            kind: super::MeasureKind::Radius,
        });
        p.place(on).unwrap();
        p.place(center + cw_math::Vector2::new(radius + 10.0, 0.0))
            .unwrap();
        let dims = p.drawing.sheet(sheet).unwrap().content().dimensions();
        assert_eq!(dims.len(), before + 1);
        // an unbroken circle is one piece: the pick is on piece 0
        assert_eq!(dims[before].picked_pieces(), [Some(0)]);
    }

    #[test]
    fn binding_a_drawing_draws_its_sheet_again() {
        use cw_drawing::enums::ViewTypes;
        let mut app = box_drawing();
        let p = product(&mut app);
        let base = view_of(p, ViewTypes::Base);
        p.begin_view_edit(base).unwrap();
        p.set_edited_style(Style::ShadedVisibleEdges).unwrap();
        p.finish_view_edit();
        let model = p.drawing.model_reference().unwrap().model.clone();
        // as reopened with its design closed: no binding, and the sheet already drawn
        let bytes = p
            .drawing
            .to_bytes(cw_drawing::persistence::FileKind::Drawing)
            .unwrap();
        p.drawing = Drawing::from_bytes(&bytes).unwrap().0;
        let sheet = p.drawing.active_sheet();
        p.paper.cache = Some((
            sheet,
            p.revision,
            p.paper.preview,
            p.drawing.render_sheet(sheet).unwrap(),
        ));
        // the design opens: binding restores nothing visible until the sheet is drawn again
        p.bind(&model);
        assert!(p.drawing.model_reference().is_some());
        assert!(p.paper.cache.is_none());
    }

    #[test]
    fn the_view_editor_offers_the_reference_style_list() {
        use cw_drawing::enums::ViewTypes;
        let mut app = box_drawing();
        let p = product(&mut app);
        let base = view_of(p, ViewTypes::Base);
        let child = view_of(p, ViewTypes::Projected);
        let labels = |c: Vec<(Style, &'static str)>| c.into_iter().map(|x| x.1).collect::<Vec<_>>();
        let four = [
            "Visible Edges",
            "Visible and Hidden Edges",
            "Shaded",
            "Shaded with Hidden Edges",
        ];
        // a base view (and the placement commands) list the four styles
        assert_eq!(labels(p.style_choices(Some(base))), four);
        assert_eq!(labels(p.style_choices(None)), four);
        // a projected view lists its parent's style first
        let mut inherited = vec!["From Parent"];
        inherited.extend(four);
        assert_eq!(labels(p.style_choices(Some(child))), inherited);

        // a projected view set to its own style can be set back to its parent's
        p.begin_view_edit(child).unwrap();
        p.set_edited_style(Style::ShadedAndHiddenEdges).unwrap();
        assert_eq!(
            p.drawing.view_style(child).unwrap(),
            Style::ShadedAndHiddenEdges
        );
        p.finish_view_edit();
        p.begin_view_edit(child).unwrap();
        p.set_edited_style(Style::FromParent).unwrap();
        p.finish_view_edit();
        assert_eq!(p.drawing.view_style(child).unwrap(), Style::FromParent);
        assert_eq!(
            p.drawing.view_effective_style(child).unwrap(),
            p.drawing.view_effective_style(base).unwrap()
        );
        // and picking the style it already has records no step
        assert!(p.history(true));
        assert_eq!(
            p.drawing.view_style(child).unwrap(),
            Style::ShadedAndHiddenEdges
        );
        assert!(p.history(false));
        let before = p.label(true);
        p.begin_view_edit(child).unwrap();
        p.set_edited_style(Style::FromParent).unwrap();
        assert!(!p.paper.edit.as_ref().unwrap().changed);
        p.finish_view_edit();
        assert_eq!(p.label(true), before);
    }

    /// The first view of a type on the active sheet.
    fn view_of(p: &Product, kind: cw_drawing::enums::ViewTypes) -> ViewId {
        let sheet = p.drawing.active_sheet();
        (0..p.drawing.view_count(sheet).unwrap())
            .filter_map(|i| p.drawing.view_item(sheet, i).unwrap())
            .find(|v| p.drawing.view_type(*v).unwrap() == kind)
            .unwrap()
    }

    #[test]
    fn a_projected_view_takes_its_parents_scale_or_one_of_its_own() {
        use cw_drawing::enums::ViewTypes;
        use cw_drawing::view_scale::{editor_scale_list, view_scale_text};
        let mut app = box_drawing();
        let p = product(&mut app);
        let base = view_of(p, ViewTypes::Base);
        let child = view_of(p, ViewTypes::Projected);
        edit_scale(p, base, "1:2");
        assert_eq!(p.drawing.view(child).unwrap().scale_setting(), 0.);
        assert_eq!(
            view_scale_text(&p.drawing, child).unwrap(),
            "1:2 (From parent)"
        );
        let steps = p.undo_depth();

        // the parent's own ratio typed on the child is a setting of its own
        edit_scale(p, child, "1:2");
        assert_eq!(p.drawing.view(child).unwrap().scale_setting(), 0.5);
        assert_eq!(view_scale_text(&p.drawing, child).unwrap(), "1:2");
        assert_eq!(p.undo_depth(), steps + 1);
        edit_scale(p, base, "1:4");
        assert_eq!(p.drawing.view_effective_scale(child).unwrap(), 0.5);

        // the list offers the parent's scale first, then the template's
        let list = editor_scale_list(&p.drawing, child).unwrap();
        assert_eq!(list[0].name, "1:4 (From parent)");
        assert_eq!(list.len(), 18);
        edit_scale(p, child, &list[0].name);
        assert_eq!(p.drawing.view(child).unwrap().scale_setting(), 0.);
        assert_eq!(p.drawing.view_effective_scale(child).unwrap(), 0.25);
        assert_eq!(p.undo_depth(), steps + 3);

        // a base view has no parent to follow
        let before = p.revision;
        edit_scale(p, base, "1:2 (From parent)");
        assert_eq!(p.revision, before);
        assert_eq!(editor_scale_list(&p.drawing, base).unwrap().len(), 17);
        assert!(p.history(true));
        assert_eq!(p.drawing.view(child).unwrap().scale_setting(), 0.5);
    }

    #[test]
    fn other_commands_sheets_and_saving_discard_a_view_edit() {
        use cw_drawing::enums::ViewTypes;
        let mut app = box_drawing();
        let p = product(&mut app);
        let base = view_of(p, ViewTypes::Base);
        let original = p.drawing.view_scale(base).unwrap();
        let steps = p.undo_depth();
        let start = p.revision;
        let discarded = |p: &mut Product| {
            assert!(p.paper.edit.is_none());
            assert_eq!(p.drawing.view_scale(base).unwrap(), original);
            assert_eq!(p.undo_depth(), steps);
            assert_eq!(p.revision, start);
        };
        // clicking the paper while editing keeps the edited view
        p.begin_view_edit(base).unwrap();
        p.type_view_scale("1:8").unwrap();
        p.place(Point2::new(1., 1.)).unwrap();
        assert_eq!(p.paper.selected, Some(base));
        assert_eq!(p.drawing.view_scale(base).unwrap(), 0.125);
        // fitting the sheet keeps the edit; another command ends it
        p.command("FusionDrawingFitCmd").unwrap().unwrap();
        assert!(p.paper.edit.is_some());
        p.command("FusionDrawingMTextCommand").unwrap().unwrap();
        discarded(p);
        p.begin_view_edit(base).unwrap();
        p.type_view_scale("1:8").unwrap();
        p.command("CancelCommand").unwrap().unwrap();
        discarded(p);
        // saving writes the drawing as it was before the edit
        p.begin_view_edit(base).unwrap();
        p.type_view_scale("1:8").unwrap();
        let dir = std::env::temp_dir().join(format!("cw-app-view-edit-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("edited.f2d");
        let _ = p.save(&file, true, None);
        assert!(p.paper.edit.is_none());
        assert_eq!(p.drawing.view_scale(base).unwrap(), original);
        assert_eq!(p.undo_depth(), steps);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Opens the view editor on a view, enters a scale and finishes the edit.
    fn edit_scale(p: &mut Product, view: ViewId, text: &str) {
        p.begin_view_edit(view).unwrap();
        p.type_view_scale(text).unwrap();
        p.finish_view_edit();
    }

    #[test]
    fn named_scales_keep_their_identity_and_other_scales_show_their_value() {
        use cw_drawing::enums::{DrawingStandardTypes, DrawingUnitTypes};
        use cw_drawing::model::{ModelBody, StaticModel};
        use cw_drawing::view_scale::view_scale_text;
        let obb = cw_brep::OrientedBoundingBox3D::create(
            cw_math::Point3::new(5., 3., 1.),
            cw_math::Vector3::X,
            cw_math::Vector3::Y,
            10.,
            6.,
            2.,
        )
        .unwrap();
        let block = cw_brep::TemporaryBRepManager::get()
            .create_box(&obb)
            .unwrap();
        let mut d = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let model = StaticModel::new("P").with_body(ModelBody::new("b", "c", block));
        d.set_model_reference(model.into_ref(), None);
        let sheet = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(cw_drawing::view::DrawingPoint::create(Point2::new(
            200., 150.,
        )));
        input.view_parameters.set_scale_value(1.).unwrap();
        let base = d.add_base_view(sheet, &input).unwrap();
        let mut product = Product::new(d, None, None);
        let p = &mut product;
        edit_scale(p, base, "1:1");
        assert_eq!(view_scale_text(&p.drawing, base).unwrap(), "1:1");
        let steps = p.undo_depth();
        // the architectural unity scale is the same ratio but another named scale
        edit_scale(p, base, "1'-0\" = 1'-0\"");
        assert_eq!(
            view_scale_text(&p.drawing, base).unwrap(),
            "1'-0\" = 1'-0\""
        );
        assert_eq!(p.undo_depth(), steps + 1);
        // the same ratio typed another way is no named scale
        edit_scale(p, base, "2:2");
        assert_eq!(view_scale_text(&p.drawing, base).unwrap(), "1");
        assert_eq!(p.undo_depth(), steps + 2);
        // a scale that is no named scale shows its value in drawing units
        edit_scale(p, base, "0.3");
        assert_eq!(view_scale_text(&p.drawing, base).unwrap(), "0.3");
        edit_scale(p, base, "1:3");
        assert_eq!(view_scale_text(&p.drawing, base).unwrap(), "0.3333");
        // within 1e-6 of the scale, from no named scale either, changes nothing
        let steps = p.undo_depth();
        edit_scale(p, base, "0.3333336");
        assert_eq!(p.undo_depth(), steps);
    }

    #[test]
    fn the_scale_menu_lists_recent_values_then_the_scale_list() {
        use cw_drawing::enums::DrawingStandardTypes;
        use cw_drawing::enums::DrawingUnitTypes;
        use cw_drawing::view_scale::{available_view_scales, placement_scale_list};
        let key = "test.scale.menu";
        crate::mru::clear(key);
        let iso_drawing = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let asme_drawing = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let iso = placement_scale_list(&iso_drawing);
        let menu = scale_field_menu(key, &iso, false, false);
        // no recent values: the list; 100:1 is last, so no separator follows it
        assert_eq!(
            available_view_scales(DrawingStandardTypes::Iso).last(),
            Some(&"100:1")
        );
        assert_eq!(menu.len(), iso.len());
        assert!(menu.iter().all(Option::is_some));
        // ASME without ANSI annotations: after 100:1, before the architectural scales
        let asme = placement_scale_list(&asme_drawing);
        let menu = scale_field_menu(key, &asme, false, false);
        assert_eq!(menu[17], None);
        assert_eq!(menu.len(), asme.len() + 1);
        crate::mru::push(key, "0.3");
        crate::mru::push(key, "1:2");
        let menu = scale_field_menu(key, &iso, false, false);
        assert_eq!(menu[..3], [Some("0.3".into()), Some("1:2".into()), None]);
        // a drawing template's command: Automatic heads the command's entries, with no
        // separator before the scale list
        let menu = scale_field_menu(key, &iso, false, true);
        assert_eq!(
            menu[..5],
            [
                Some("0.3".into()),
                Some("1:2".into()),
                None,
                Some(AUTOMATIC.into()),
                Some("1:1".into())
            ]
        );
        // ASME with ANSI annotations: only after the architectural unity scale
        crate::mru::clear(key);
        let menu = scale_field_menu(key, &asme, true, false);
        let unity = asme
            .iter()
            .position(|e| e.name == "1'-0\" = 1'-0\"")
            .unwrap();
        let separators: Vec<usize> = menu
            .iter()
            .enumerate()
            .filter_map(|(i, e)| e.is_none().then_some(i))
            .collect();
        let expected = if unity + 1 < asme.len() {
            vec![unity + 1]
        } else {
            vec![]
        };
        assert_eq!(separators, expected);
    }

    #[test]
    fn base_views_are_placed_at_the_scale_typed_or_worked_out() {
        use cw_drawing::enums::ViewTypes;
        use cw_drawing::view_scale::view_scale_text;
        let mut app = box_drawing();
        let p = product(&mut app);
        let sheet = p.drawing.active_sheet();
        let auto = p.drawing.automatic_base_view_scale(sheet).unwrap();
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        assert_eq!(p.paper.place_scale.map(|s| s.0), Some(auto));
        p.type_placement_scale("nonsense");
        assert!(p.paper.place_field.error);
        assert_eq!(p.paper.place_scale.map(|s| s.0), Some(auto));
        p.type_placement_scale("1:5");
        assert!(!p.paper.place_field.error);
        p.place(Point2::new(60., 60.)).unwrap();
        let placed = p.paper.selected.unwrap();
        assert_eq!(p.drawing.view(placed).unwrap().view_type(), ViewTypes::Base);
        assert_eq!(p.drawing.view_scale(placed).unwrap(), 0.2);
        assert_eq!(view_scale_text(&p.drawing, placed).unwrap(), "1:5");
    }

    #[test]
    fn placement_refuses_text_that_is_no_scale() {
        let mut app = box_drawing();
        let p = product(&mut app);
        let sheet = p.drawing.active_sheet();
        let views = p.drawing.view_count(sheet).unwrap();
        let steps = p.undo_depth();
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        p.type_placement_scale("1:5");
        p.type_placement_scale("0");
        assert!(p.paper.place_field.error);
        // the field shows no scale: a click places nothing, at the last scale or any other
        p.place(Point2::new(60., 60.)).unwrap();
        assert_eq!(p.drawing.view_count(sheet).unwrap(), views);
        assert_eq!(p.undo_depth(), steps);
        p.type_placement_scale("1:4");
        p.place(Point2::new(60., 60.)).unwrap();
        assert_eq!(p.drawing.view_count(sheet).unwrap(), views + 1);
    }

    #[test]
    fn the_automatic_scales_name_joins_the_drawings_scales_when_a_view_is_placed() {
        let mut app = box_drawing();
        let p = product(&mut app);
        let sheet = p.drawing.active_sheet();
        let stock = p.drawing.view_scales().len();
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        let name = p.drawing.automatic_base_view_scale_name(sheet).unwrap();
        assert_eq!(p.paper.place_field.text, name);
        // a stock name is already a scale of the drawing: the list is unchanged
        assert_eq!(p.placement_scales().len(), stock);
        // a name no scale has (a scale below every automatic one) joins the list...
        p.paper.place_auto = Some("0.001150".into());
        let list = p.placement_scales();
        assert_eq!(list.len(), stock + 1);
        assert_eq!(list[stock].name, "0.001150");
        assert_eq!(list[stock].value, 0.00115);
        // ...and the drawing's, with the view placed from it, in the same undo step
        p.type_placement_scale("0.001150");
        assert_eq!(
            p.paper.place_scale,
            Some((0.00115, u16::try_from(stock).ok()))
        );
        let steps = p.undo_depth();
        p.place(Point2::new(60., 60.)).unwrap();
        let placed = p.paper.selected.unwrap();
        assert_eq!(p.undo_depth(), steps + 1);
        assert_eq!(p.drawing.view_scales().len(), stock + 1);
        assert_eq!(
            cw_drawing::view_scale::view_scale_text(&p.drawing, placed).unwrap(),
            "0.001150"
        );
        // the same name, case aside, is not added twice
        p.paper.place_auto = Some("0.001150".into());
        assert_eq!(p.placement_scales().len(), stock + 1);
    }

    #[test]
    fn drawing_templates_offer_the_automatic_scale() {
        use cw_drawing::enums::ViewTypes;
        let mut app = box_drawing();
        let p = product(&mut app);
        let base = view_of(p, ViewTypes::Base);
        let child = p
            .drawing
            .sheet(p.drawing.active_sheet())
            .unwrap()
            .content()
            .views()
            .iter()
            .find(|v| v.parent() == Some(base))
            .map(|v| v.id());
        // a drawing: Automatic is no scale
        assert!(!p.edit_offers_automatic(base));
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        p.type_placement_scale(AUTOMATIC);
        assert!(p.paper.place_field.error);
        // a template: Automatic places the view at the automatic scale
        p.template = true;
        p.type_placement_scale(AUTOMATIC);
        assert!(!p.paper.place_field.error);
        assert_eq!(p.paper.place_scale, Some((0.0, None)));
        p.place(Point2::new(60., 60.)).unwrap();
        let placed = p.paper.selected.unwrap();
        assert_eq!(p.drawing.view(placed).unwrap().scale_setting(), 0.0);
        // the view editor offers it for a base view, and shows it for one at that scale
        assert!(p.edit_offers_automatic(placed));
        p.begin_view_edit(placed).unwrap();
        assert_eq!(p.paper.edit.as_ref().unwrap().scale.text, AUTOMATIC);
        p.cancel_view_edit();
        edit_scale(p, base, AUTOMATIC);
        assert_eq!(p.drawing.view(base).unwrap().scale_setting(), 0.0);
        // not for a dependent view
        if let Some(child) = child {
            assert!(!p.edit_offers_automatic(child));
        }
    }

    #[test]
    fn the_view_editor_keeps_only_the_parents_entry_among_recent_values() {
        use cw_drawing::enums::ViewTypes;
        let mut app = box_drawing();
        let p = product(&mut app);
        let base = view_of(p, ViewTypes::Base);
        let child = view_of(p, ViewTypes::Projected);
        edit_scale(p, base, "1:16");
        crate::mru::clear(SCALE_MRU);
        // a scale of the view's own is not kept
        p.begin_view_edit(base).unwrap();
        p.cancel_view_edit();
        assert!(!crate::mru::recent(SCALE_MRU).contains(&"1:16".to_owned()));
        // the parent's entry is
        p.begin_view_edit(child).unwrap();
        let text = p.paper.edit.as_ref().unwrap().scale.text.clone();
        p.cancel_view_edit();
        assert_eq!(text, "1:16 (From parent)");
        assert!(crate::mru::recent(SCALE_MRU).contains(&text));
    }

    #[test]
    fn get_latest_discards_a_view_edit_before_it_reads_the_drawing() {
        use cw_drawing::enums::ViewTypes;
        let mut app = box_drawing();
        let p = product(&mut app);
        let base = view_of(p, ViewTypes::Base);
        let original = p.drawing.view_scale(base).unwrap();
        p.begin_view_edit(base).unwrap();
        p.type_view_scale("1:16").unwrap();
        // the design changes, so Get Latest has something to read
        let source = p.source.unwrap();
        app.documents
            .get_mut(source)
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["5 mm", "5 mm", "50 mm"],
                3,
            )
            .unwrap();
        // called directly, not from the toolbar
        app.update_drawing().unwrap();
        let p = product(&mut app);
        assert!(p.paper.edit.is_none());
        assert_eq!(p.drawing.view_scale(base).unwrap(), original);
        // the step Get Latest recorded holds the drawing without the preview
        assert_eq!(p.label(true).as_deref(), Some("Get latest"));
        assert!(p.history(true));
        assert_eq!(p.drawing.view_scale(base).unwrap(), original);
        assert!(p.label(true).is_none());
    }

    #[test]
    fn saving_the_design_as_during_a_view_edit_keeps_the_new_link_either_way() {
        use cw_drawing::enums::ViewTypes;
        let dir = tempfile::tempdir().unwrap();
        for keep in [false, true] {
            let mut app = crate::app::Application::start(None);
            let source = app.documents.active_id().unwrap();
            app.documents
                .active_mut()
                .unwrap()
                .design_mut()
                .add_primitive(
                    PrimitiveShape::Box,
                    SketchPlane::XY,
                    &["37 mm", "22 mm", "11 mm"],
                    3,
                )
                .unwrap();
            let sheet = app.drawing_from_design().unwrap();
            let p = product(&mut app);
            let base = view_of(p, ViewTypes::Base);
            p.begin_view_edit(base).unwrap();
            p.type_view_scale("1:16").unwrap();
            let name = format!("Renamed{keep}");
            app.save_as(source, &dir.path().join(format!("{name}.c3d")), "")
                .unwrap();
            app.documents.activate(sheet).unwrap();
            let p = product(&mut app);
            if keep {
                p.finish_view_edit();
                assert_eq!(p.drawing.model_source_name(), Some(name.as_str()));
                // undo returns to the drawing as it was before the edit: with the new link
                assert!(p.history(true));
            } else {
                p.cancel_view_edit();
            }
            assert_eq!(p.drawing.model_source_name(), Some(name.as_str()));
        }
    }

    #[test]
    fn a_template_opened_from_its_file_offers_automatic_and_stays_a_template() {
        use cw_drawing::enums::ViewTypes;
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("format.f2t");
        let mut app = box_drawing();
        let sheet = app.documents.active_id().unwrap();
        app.save_as(sheet, &file, "").unwrap();
        app.close(sheet, &mut crate::shell::DesktopPrompter)
            .unwrap();
        app.open(&file).unwrap();
        let p = product(&mut app);
        assert!(p.is_template());
        let base = view_of(p, ViewTypes::Base);
        assert!(p.edit_offers_automatic(base));
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        p.type_placement_scale(AUTOMATIC);
        assert!(!p.paper.place_field.error);
        // saved as a drawing it is a template no longer
        let id = app.documents.active_id().unwrap();
        app.save_as(id, &dir.path().join("sheet.f2d"), "").unwrap();
        assert!(!product(&mut app).is_template());
    }

    #[test]
    fn a_backup_skips_a_drawing_while_a_view_edit_is_open() {
        use cw_drawing::enums::ViewTypes;
        let tmp = tempfile::tempdir().unwrap();
        let mut shell = crate::shell::Shell::new(box_drawing());
        shell.start_recovery(Some(crate::recovery::Recovery::start(tmp.path()).unwrap()));
        let id = shell.app.documents.active_id().unwrap();
        let p = product(&mut shell.app);
        let base = view_of(p, ViewTypes::Base);
        edit_scale(p, base, "1:4");
        p.begin_view_edit(base).unwrap();
        p.type_view_scale("1:16").unwrap();
        shell.backup_now();
        let key = crate::recovery_ui::backup_key(id);
        let file = |shell: &crate::shell::Shell| {
            shell
                .recovery
                .as_ref()
                .unwrap()
                .backup_file(&key)
                .map(std::path::Path::to_path_buf)
        };
        // the preview is never backed up
        assert!(file(&shell).is_none());
        product(&mut shell.app).cancel_view_edit();
        shell.backup_now();
        let (back, _) = Drawing::open(&file(&shell).unwrap()).unwrap();
        assert_eq!(back.view_scale(base).unwrap(), 0.25);
    }

    #[test]
    fn a_new_automatic_scale_takes_its_place_after_an_external_references_scale() {
        let mut app = box_drawing();
        let p = product(&mut app);
        // a file holding an external reference's scale after the template's
        let bytes = p
            .drawing
            .to_bytes(cw_drawing::persistence::FileKind::Drawing)
            .unwrap();
        let archive = cw_zip::ZipArchive::new(&bytes).unwrap();
        let entry = archive
            .by_name(cw_drawing::persistence::DOCUMENT_MEMBER)
            .unwrap();
        let mut json: serde_json::Value =
            serde_json::from_slice(&archive.read(entry).unwrap()).unwrap();
        json["added_scales"] = serde_json::json!([["1:3_XREF", 1.0 / 3.0]]);
        let text = serde_json::to_vec(&json).unwrap();
        let mut builder = cw_zip::ArchiveBuilder::new();
        builder
            .add_file(cw_drawing::persistence::DOCUMENT_MEMBER, &text)
            .unwrap();
        let file = builder.to_vec(cw_zip::WriterOptions::default()).unwrap();
        let model = p.drawing.model_reference().unwrap().model.clone();
        p.drawing = Drawing::from_bytes(&file).unwrap().0;
        p.drawing.rebind_model_reference(model);
        let stored = p.drawing.view_scales().len();
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        // an automatic scale no stored scale names (below every automatic one)
        let auto = "0.001150".to_owned();
        p.paper.place_auto = Some(auto.clone());
        let entry = p
            .placement_scales()
            .into_iter()
            .find(|e| e.name == auto)
            .unwrap();
        assert_eq!(entry.id, u16::try_from(stored).ok());
        p.type_placement_scale(&auto);
        p.place(Point2::new(60., 60.)).unwrap();
        let placed = p.paper.selected.unwrap();
        assert_eq!(p.drawing.view(placed).unwrap().scale_id(), entry.id);
        assert_eq!(p.drawing.view_scales()[stored].0, auto);
        // the editor shows the view's scale by that name
        p.begin_view_edit(placed).unwrap();
        assert_eq!(p.paper.edit.as_ref().unwrap().scale.text, auto);
        p.cancel_view_edit();
    }

    #[test]
    fn a_reopened_drawing_is_bound_to_its_open_design() {
        use cw_drawing::enums::ViewTypes;
        let dir = tempfile::tempdir().unwrap();
        let mut app = crate::app::Application::start(None);
        let source = app.documents.active_id().unwrap();
        app.documents
            .active_mut()
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["37 mm", "22 mm", "11 mm"],
                3,
            )
            .unwrap();
        app.save_as(source, &dir.path().join("Part.c3d"), "")
            .unwrap();
        let sheet = app.drawing_from_design().unwrap();
        let file = dir.path().join("Part.f2d");
        app.save_as(sheet, &file, "").unwrap();
        app.close(sheet, &mut crate::shell::DesktopPrompter)
            .unwrap();
        app.open(&file).unwrap();
        let p = product(&mut app);
        assert!(p.drawing.model_reference().is_some());
        // the hidden edges can be shown: the design draws them
        let base = view_of(p, ViewTypes::Base);
        p.begin_view_edit(base).unwrap();
        p.set_edited_style(Style::VisibleAndHiddenEdges).unwrap();
        p.finish_view_edit();
        assert_eq!(
            p.drawing.view_style(base).unwrap(),
            cw_drawing::enums::DrawingViewStyleTypes::VisibleAndHiddenEdges
        );
        // Get Latest finds nothing new and the binding holds
        assert!(app.update_drawing().is_err());
        assert!(product(&mut app).drawing.model_reference().is_some());
        let id = app.documents.active_id().unwrap();
        app.documents.save(id, "").unwrap();

        // a recovered copy of the drawing is bound the same way
        let backup = crate::recovery::RecoveryEntry {
            file: file.clone(),
            name: "Part".into(),
            original: None,
            saved: std::time::SystemTime::now(),
        };
        let recovered = app.recover(&backup).unwrap();
        app.documents.activate(recovered).unwrap();
        assert!(product(&mut app).drawing.model_reference().is_some());

        // a design changed since the drawing was saved waits for Get Latest
        struct Discard;
        impl crate::documents::Prompter for Discard {
            fn save_changes(&mut self, _: &str) -> crate::documents::SaveChoice {
                crate::documents::SaveChoice::DontSave
            }
            fn save_recovered_changes(&mut self, _: &str) -> crate::documents::SaveChoice {
                crate::documents::SaveChoice::DontSave
            }
            fn save_path(&mut self, _: &str) -> Option<std::path::PathBuf> {
                None
            }
        }
        app.close(id, &mut Discard).unwrap();
        app.close(recovered, &mut Discard).unwrap();
        app.documents
            .get_mut(source)
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["5 mm", "5 mm", "50 mm"],
                3,
            )
            .unwrap();
        app.open(&file).unwrap();
        let p = product(&mut app);
        assert!(p.drawing.model_reference().is_none());
        p.begin_view_edit(base).unwrap();
        assert!(p.set_edited_style(Style::VisibleEdges).is_err());
        p.cancel_view_edit();
        app.update_drawing().unwrap();
        assert!(product(&mut app).drawing.model_reference().is_some());
    }

    #[test]
    fn placing_a_view_from_a_changed_design_asks_to_get_latest_first() {
        struct Answer(Option<bool>, usize);
        impl crate::documents::Prompter for Answer {
            fn save_changes(&mut self, _: &str) -> crate::documents::SaveChoice {
                crate::documents::SaveChoice::DontSave
            }
            fn save_path(&mut self, _: &str) -> Option<std::path::PathBuf> {
                None
            }
            fn get_latest_for_view_placement(&mut self) -> bool {
                self.1 += 1;
                self.0.expect("not asked when the design is unchanged")
            }
        }
        let dir = tempfile::tempdir().unwrap();
        let mut app = crate::app::Application::start(None);
        let source = app.documents.active_id().unwrap();
        let add = |app: &mut crate::app::Application, size: &str| {
            app.documents
                .get_mut(source)
                .unwrap()
                .design_mut()
                .add_primitive(
                    PrimitiveShape::Box,
                    SketchPlane::XY,
                    &[size, "22 mm", "11 mm"],
                    3,
                )
                .unwrap();
        };
        add(&mut app, "37 mm");
        app.save_as(source, &dir.path().join("Part.c3d"), "")
            .unwrap();
        let sheet = app.drawing_from_design().unwrap();
        // the design as the drawing shows it: placed without a question
        assert!(app.prepare_view_placement(&mut Answer(None, 0)).unwrap());
        let file = dir.path().join("Part.f2d");
        app.save_as(sheet, &file, "").unwrap();
        app.close(sheet, &mut Answer(None, 0)).unwrap();
        add(&mut app, "60 mm");
        app.open(&file).unwrap();
        // Cancel: nothing is placed and the drawing still shows the older design
        let mut no = Answer(Some(false), 0);
        assert!(!app.prepare_view_placement(&mut no).unwrap());
        assert_eq!(no.1, 1);
        assert!(product(&mut app).drawing.model_reference().is_none());
        // OK: Get Latest runs, then the view is placed
        let mut yes = Answer(Some(true), 0);
        assert!(app.prepare_view_placement(&mut yes).unwrap());
        assert_eq!(yes.1, 1);
        let p = product(&mut app);
        assert!(p.drawing.model_reference().is_some());
        assert_eq!(p.label(true).as_deref(), Some("Get latest"));
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        p.place(Point2::new(60., 60.)).unwrap();
        // and asks no more
        assert!(app.prepare_view_placement(&mut Answer(None, 0)).unwrap());

        // reopened while the design was changed, then the change is undone: the design is
        // back at the revision the drawing shows, so the drawing is bound and placement
        // goes ahead without a question
        let file2 = dir.path().join("Part2.f2d");
        let sheet = app.documents.active_id().unwrap();
        app.save_as(sheet, &file2, "").unwrap();
        app.close(sheet, &mut Answer(None, 0)).unwrap();
        add(&mut app, "70 mm");
        app.open(&file2).unwrap();
        assert!(product(&mut app).drawing.model_reference().is_none());
        assert!(app.documents.get_mut(source).unwrap().undo().unwrap());
        assert!(app.prepare_view_placement(&mut Answer(None, 0)).unwrap());
        let p = product(&mut app);
        assert!(p.drawing.model_reference().is_some());
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        p.place(Point2::new(80., 80.)).unwrap();
    }

    #[test]
    fn a_design_changed_after_placement_starts_is_checked_again_at_the_click() {
        struct Answer(usize);
        impl crate::documents::Prompter for Answer {
            fn save_changes(&mut self, _: &str) -> crate::documents::SaveChoice {
                crate::documents::SaveChoice::DontSave
            }
            fn save_path(&mut self, _: &str) -> Option<std::path::PathBuf> {
                None
            }
            fn get_latest_for_view_placement(&mut self) -> bool {
                self.0 += 1;
                false
            }
        }
        let mut app = box_drawing();
        let sheet = app.documents.active_id().unwrap();
        let source = product(&mut app).source.unwrap();
        // the command starts on the design the drawing shows
        assert!(app.prepare_view_placement(&mut Answer(0)).unwrap());
        let p = product(&mut app);
        let views = p.drawing.view_count(p.drawing.active_sheet()).unwrap();
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        // the design changes in its own tab before the click
        app.documents.activate(source).unwrap();
        assert!(app.documents.get_mut(source).unwrap().undo().unwrap());
        app.documents.activate(sheet).unwrap();
        // a field that holds no scale places nothing and asks nothing
        product(&mut app).type_placement_scale("0");
        let before = product(&mut app).label(true);
        let mut ask = Answer(0);
        assert!(!app.place_view_at(Point2::new(60., 60.), &mut ask).unwrap());
        assert_eq!(ask.0, 0);
        assert_eq!(product(&mut app).label(true), before);
        // a scale: the changed design is asked about, and Cancel places nothing
        product(&mut app).type_placement_scale("1:1");
        let mut ask = Answer(0);
        assert!(!app.place_view_at(Point2::new(60., 60.), &mut ask).unwrap());
        assert_eq!(ask.0, 1);
        let p = product(&mut app);
        assert_eq!(
            p.drawing.view_count(p.drawing.active_sheet()).unwrap(),
            views
        );
    }

    #[test]
    fn a_reopened_drawing_is_bound_when_its_design_is_back_at_its_revision() {
        let dir = tempfile::tempdir().unwrap();
        let mut app = box_drawing();
        let sheet = app.documents.active_id().unwrap();
        let source = product(&mut app).source.unwrap();
        app.save_as(source, &dir.path().join("Part.c3d"), "")
            .unwrap();
        let file = dir.path().join("Part.f2d");
        app.save_as(sheet, &file, "").unwrap();
        struct Discard;
        impl crate::documents::Prompter for Discard {
            fn save_changes(&mut self, _: &str) -> crate::documents::SaveChoice {
                crate::documents::SaveChoice::DontSave
            }
            fn save_path(&mut self, _: &str) -> Option<std::path::PathBuf> {
                None
            }
        }
        app.close(sheet, &mut Discard).unwrap();
        app.documents
            .get_mut(source)
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["5 mm", "5 mm", "50 mm"],
                3,
            )
            .unwrap();
        let sheet = app.open(&file).unwrap();
        assert!(product(&mut app).drawing.model_reference().is_none());
        // the change is undone in the design's tab, then the drawing's tab is chosen again
        app.documents.activate(source).unwrap();
        app.sync_workspace();
        assert!(app.undo().unwrap());
        app.documents.activate(sheet).unwrap();
        app.sync_workspace();
        let p = product(&mut app);
        assert!(p.drawing.model_reference().is_some());
        let base = view_of(p, cw_drawing::enums::ViewTypes::Base);
        p.begin_view_edit(base).unwrap();
        p.set_edited_style(Style::VisibleAndHiddenEdges).unwrap();
        p.finish_view_edit();

        // reopened at A while the design is at B; Get Latest reads B; the design goes back
        // to A; undoing Get Latest brings back the drawing at A, bound to the open design
        app.close(sheet, &mut Discard).unwrap();
        app.documents
            .get_mut(source)
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["5 mm", "5 mm", "50 mm"],
                3,
            )
            .unwrap();
        let sheet = app.open(&file).unwrap();
        app.update_drawing().unwrap();
        app.documents.activate(source).unwrap();
        app.sync_workspace();
        assert!(app.undo().unwrap());
        app.documents.activate(sheet).unwrap();
        app.sync_workspace();
        assert!(app.undo().unwrap());
        let p = product(&mut app);
        assert!(p.drawing.model_reference().is_some());
        let base = view_of(p, cw_drawing::enums::ViewTypes::Base);
        p.begin_view_edit(base).unwrap();
        p.set_edited_style(Style::VisibleAndHiddenEdges).unwrap();
        p.finish_view_edit();
    }

    #[test]
    fn a_design_whose_bodies_are_undone_has_changed_for_view_placement() {
        struct Answer(usize);
        impl crate::documents::Prompter for Answer {
            fn save_changes(&mut self, _: &str) -> crate::documents::SaveChoice {
                crate::documents::SaveChoice::DontSave
            }
            fn save_path(&mut self, _: &str) -> Option<std::path::PathBuf> {
                None
            }
            fn get_latest_for_view_placement(&mut self) -> bool {
                self.0 += 1;
                false
            }
        }
        let mut app = crate::app::Application::start(None);
        let source = app.documents.active_id().unwrap();
        app.documents
            .get_mut(source)
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["37 mm", "22 mm", "11 mm"],
                3,
            )
            .unwrap();
        app.drawing_from_design().unwrap();
        assert!(app.documents.get_mut(source).unwrap().undo().unwrap());
        let mut ask = Answer(0);
        assert!(!app.prepare_view_placement(&mut ask).unwrap());
        assert_eq!(ask.0, 1);
    }

    #[test]
    fn a_scale_too_large_to_draw_marks_the_field_and_leaves_the_view() {
        use cw_drawing::enums::ViewTypes;
        let mut app = box_drawing();
        let p = product(&mut app);
        let base = view_of(p, ViewTypes::Base);
        let original = p.drawing.view_effective_scale(base).unwrap();
        p.begin_view_edit(base).unwrap();
        p.type_view_scale("1e308").unwrap();
        let edit = p.paper.edit.as_ref().unwrap();
        assert!(edit.scale.error);
        assert_eq!(p.drawing.view_effective_scale(base).unwrap(), original);
        // a scale that can be drawn clears the mark
        p.type_view_scale("1:2").unwrap();
        assert!(!p.paper.edit.as_ref().unwrap().scale.error);
        p.cancel_view_edit();
    }

    #[test]
    fn undo_reads_a_pending_placement_scale_against_the_drawings_list_again() {
        let mut app = box_drawing();
        let p = product(&mut app);
        let stock = p.drawing.view_scales().len();
        // a placement that adds a scale of the drawing's own
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        p.paper.place_auto = Some("0.001150".into());
        p.type_placement_scale("0.001150");
        p.place(Point2::new(60., 60.)).unwrap();
        assert_eq!(p.drawing.view_scales().len(), stock + 1);
        // another placement picks that scale, then the first is undone
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        p.paper.place_auto = Some("1:1".into());
        p.type_placement_scale("0.001150");
        assert_eq!(
            p.paper.place_scale,
            Some((0.00115, u16::try_from(stock).ok()))
        );
        assert!(p.history(true));
        assert_eq!(p.drawing.view_scales().len(), stock);
        // the scale is no longer one of the drawing's: no name is recorded for it
        assert_eq!(p.paper.place_scale, Some((0.00115, None)));
        p.place(Point2::new(120., 60.)).unwrap();
        let placed = p.paper.selected.unwrap();
        assert_eq!(p.drawing.view(placed).unwrap().scale_id(), None);
        assert_eq!(
            cw_drawing::view_scale::view_scale_text(&p.drawing, placed).unwrap(),
            "0.0011"
        );
    }

    #[test]
    fn accepted_scale_text_joins_the_view_commands_shared_recent_values() {
        use cw_drawing::enums::ViewTypes;
        let mut app = box_drawing();
        let p = product(&mut app);
        let base = view_of(p, ViewTypes::Base);
        crate::mru::clear(SCALE_MRU);
        // a cancelled edit keeps nothing; one ended with OK keeps its text
        p.begin_view_edit(base).unwrap();
        p.type_view_scale("1:40").unwrap();
        p.cancel_view_edit();
        assert!(!crate::mru::recent(SCALE_MRU).contains(&"1:40".to_owned()));
        edit_scale(p, base, "1:40");
        assert!(crate::mru::recent(SCALE_MRU).contains(&"1:40".to_owned()));
        // a placed view keeps the placement field's text, in the same list
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        p.type_placement_scale("1:30");
        p.place(Point2::new(60., 60.)).unwrap();
        assert!(crate::mru::recent(SCALE_MRU).contains(&"1:30".to_owned()));
    }

    #[test]
    fn the_menu_reads_the_drawings_annotation_format() {
        use cw_drawing::enums::{DrawingStandardTypes, DrawingUnitTypes};
        let key = "test.scale.menu.format";
        crate::mru::clear(key);
        let asme = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let iso = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        assert!(ansi_annotations(&asme));
        assert!(!ansi_annotations(&iso));
        let list = cw_drawing::view_scale::placement_scale_list(&asme);
        let menu = scale_field_menu(key, &list, ansi_annotations(&asme), false);
        let after = menu
            .iter()
            .position(|e| e.as_deref() == Some("100:1"))
            .unwrap();
        assert!(menu[after + 1].is_some());

        // the document's own option decides, not the standard: an ISO drawing whose
        // option reads ANSI gets the ANSI menu, and an ASME one set to ISO does not
        let mut iso_ansi = iso.clone();
        iso_ansi
            .document_settings_mut()
            .set_annotation_format("ANSI");
        assert!(ansi_annotations(&iso_ansi));
        let mut asme_iso = asme.clone();
        asme_iso
            .document_settings_mut()
            .set_annotation_format("ISO");
        assert!(!ansi_annotations(&asme_iso));
        // the comparison is exact, as the reference's is
        asme_iso
            .document_settings_mut()
            .set_annotation_format("ansi");
        assert!(!ansi_annotations(&asme_iso));
    }

    #[test]
    fn undo_keeps_surviving_selections_and_drops_picks_on_replaced_geometry() {
        use cw_drawing::enums::ViewTypes;
        let mut app = box_drawing();
        let p = product(&mut app);
        let sheet = p.drawing.active_sheet();
        let base = view_of(p, ViewTypes::Base);
        let views = p.drawing.view_count(sheet).unwrap();

        // a selected view that an undone step removes is released
        p.command("FusionDrawingViewBaseCommand").unwrap().unwrap();
        p.place(Point2::new(60., 60.)).unwrap();
        assert_eq!(p.drawing.view_count(sheet).unwrap(), views + 1);
        let added = p.drawing.view_item(sheet, views).unwrap().unwrap();
        p.paper.selected = Some(added);
        assert!(p.history(true));
        assert_eq!(p.paper.selected, None);
        // redo brings the view back but not the selection
        assert!(p.history(false));
        assert_eq!(p.drawing.view_count(sheet).unwrap(), views + 1);
        assert_eq!(p.paper.selected, None);

        // a selection that survives the undone step stays
        p.paper.selected = Some(base);
        assert!(p.history(true));
        assert_eq!(p.paper.selected, Some(base));

        // a half-placed auxiliary view drops its picked edge; typed text stays
        edit_scale(p, base, "1:4");
        let edge = p
            .drawing
            .view(base)
            .unwrap()
            .curves()
            .iter()
            .find(|c| c.is_visible())
            .unwrap()
            .geometry()
            .point_at(0.5)
            .unwrap();
        p.command("FusionDrawingViewAuxiliaryCommand")
            .unwrap()
            .unwrap();
        p.place(edge).unwrap();
        assert!(matches!(p.paper.mode, Placement::Auxiliary(Some(_))));
        assert!(p.history(true));
        assert!(matches!(p.paper.mode, Placement::Select));
        p.command("FusionDrawingMTextCommand").unwrap().unwrap();
        if let Placement::Text(text) = &mut p.paper.mode {
            "NOTE".clone_into(text);
        }
        p.edit("View scale", |d| d.set_view_scale(base, 0.5))
            .unwrap();
        assert!(p.history(true));
        assert!(matches!(&p.paper.mode, Placement::Text(t) if t == "NOTE"));

        // a sketch that still has a line stays active
        p.paper.mode = Placement::Select;
        for (a, b) in [((11., 17.), (43., 23.)), ((50., 50.), (70., 60.))] {
            p.command("FusionDrawingLineCommand").unwrap().unwrap();
            p.place(Point2::new(a.0, a.1)).unwrap();
            p.place(Point2::new(b.0, b.1)).unwrap();
            p.paper.mode = Placement::Select;
        }
        let name = p.paper.sketch.clone();
        assert!(name.is_some());
        assert!(p.history(true));
        assert_eq!(p.paper.sketch, name);

        // replaying onto another sheet starts the sheet's view afresh
        p.paper.zoom = 3.;
        p.paper.selected = Some(base);
        p.edit("New sheet", |d| {
            d.add_sheet(&cw_drawing::drawing::SheetInput::default())
        })
        .unwrap();
        assert_ne!(p.drawing.active_sheet(), sheet);
        assert!(p.history(true));
        assert_eq!(p.drawing.active_sheet(), sheet);
        assert_eq!(p.paper.zoom, 1.);
        assert_eq!(p.paper.selected, None);
    }
}
