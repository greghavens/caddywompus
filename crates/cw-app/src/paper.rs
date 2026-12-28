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
    drawing::{Drawing, SheetId, SheetInput, ViewId},
    enums::{DrawingViewStyleTypes as Style, ViewOrientationTypes as Look},
    export::DrawingExportOptions as Options,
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
    start: Option<DrawingPoint>,
    end: Option<DrawingPoint>,
    kind: MeasureKind,
}

fn pick(d: &Drawing, at: Point2, tolerance: f64) -> AppResult<CurveRef> {
    let mut best = None;
    let mut radius = tolerance;
    for view in d.sheet(d.active_sheet())?.content().views() {
        for curve in view.curves().iter().filter(|c| c.is_visible()) {
            let g = curve.geometry();
            if let Some(p) = g.point_at(g.nearest_parameter(at)) {
                let distance = (view.break_map(p) - at).length();
                if distance < radius {
                    radius = distance;
                    best = Some(CurveRef {
                        view: view.id(),
                        handle: curve.handle(),
                    });
                }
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
        let near = || -> AppResult<DrawingPoint> {
            let a = d.curve_start_point(curve)?;
            let b = d.curve_end_point(curve)?;
            let dist = |p: DrawingPoint| (d.to_paper(p.coordinate()) - at).length();
            Ok(if dist(a) <= dist(b) { a } else { b })
        };
        let first = self.first.is_none();
        match self.kind {
            MeasureKind::Mark => {
                self.first = Some(curve);
                return Ok(true);
            }
            MeasureKind::Angle if !first => self.second = Some(curve),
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
    scale: f64,
    pick_mm: f64,
    sketch: Option<String>,
    style: Style,
    cache: Option<(SheetId, u64, SheetPicture)>,
    images: Vec<(std::sync::Arc<Vec<u8>>, egui::TextureHandle)>,
    /// The scale field's text while it is being edited, with its view.
    scale_text: Option<(ViewId, String)>,
}
/// Whether a view can take its parent's scale.
fn is_dependent(d: &Drawing, id: ViewId) -> AppResult<bool> {
    Ok(matches!(
        d.view(id)?.view_type(),
        cw_drawing::enums::ViewTypes::Projected | cw_drawing::enums::ViewTypes::Auxiliary
    ))
}

/// The template's name for a scale, else its ratio.
fn scale_name(standard: cw_drawing::enums::DrawingStandardTypes, scale: f64) -> String {
    use cw_drawing::view_scale::{ScaleEntry, available_view_scales, parse_view_scale};
    available_view_scales(standard)
        .iter()
        .find(|name| {
            matches!(parse_view_scale(name), Some(ScaleEntry::Explicit(v))
                if (v - scale).abs() <= 1e-9 * scale.abs().max(1.0))
        })
        .map_or_else(
            || cw_drawing::title_block::format_scale(scale),
            |name| (*name).to_owned(),
        )
}

/// The scale menu of a view, `None` standing for a separator: on a projected or auxiliary
/// view first its parent's scale, then the scales of the drawing's template.
fn scale_menu(d: &Drawing, id: ViewId) -> AppResult<Vec<Option<String>>> {
    use cw_drawing::view_scale::{FROM_PARENT, available_view_scales, scale_menu_separator_after};
    let standard = d.standard();
    let mut out = Vec::new();
    if is_dependent(d, id)?
        && let Some(parent) = d.view(id)?.parent()
    {
        let scale = d.view(parent)?.effective_scale();
        out.push(Some(format!(
            "{} ({FROM_PARENT})",
            scale_name(standard, scale)
        )));
    }
    let separator =
        scale_menu_separator_after(standard == cw_drawing::enums::DrawingStandardTypes::Asme);
    let mut after = false;
    for name in available_view_scales(standard) {
        if after {
            out.push(None);
        }
        after = *name == separator;
        out.push(Some((*name).to_owned()));
    }
    Ok(out)
}

/// The text the scale field shows for a view: its scale's name, marked when the view follows
/// its parent.
fn scale_label(d: &Drawing, id: ViewId) -> AppResult<String> {
    let v = d.view(id)?;
    let name = scale_name(d.standard(), v.effective_scale());
    Ok(if is_dependent(d, id)? && v.scale_setting() <= 0.0 {
        format!("{name} ({})", cw_drawing::view_scale::FROM_PARENT)
    } else {
        name
    })
}

impl Paper {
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
        // text typed for a view's scale is dropped with the view, and otherwise kept
        self.scale_text = self
            .scale_text
            .take()
            .filter(|(id, _)| drawing.view_sheet(*id).ok() == Some(sheet));
        if self
            .sketch
            .as_deref()
            .is_some_and(|name| !matches!(drawing.sketch_by_name(sheet, name), Ok(Some(_))))
        {
            self.sketch = None;
        }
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
            scale: 0.,
            pick_mm: 2.,
            sketch: None,
            style: Style::VisibleEdges,
            cache: None,
            images: Vec::new(),
            scale_text: None,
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
fn paint(p: &egui::Painter, map: Map, pic: &SheetPicture, textures: &mut Images) {
    for shape in pic.primitives() {
        match shape {
            Primitive::Shape { geometry, stroke } => {
                let points: Vec<_> = geometry
                    .samples(64)
                    .into_iter()
                    .map(|q| map.screen(q))
                    .collect();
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
            } = *measuring;
            self.edit("Dimension", |d| match kind {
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
                MeasureKind::Angle => d.add_angular_dimension(sheet, first, second, point.as_ref()),
                MeasureKind::Radius => d.add_radial_dimension(sheet, first, point.as_ref()),
                MeasureKind::Arc => d.add_arc_length_dimension(sheet, first, point.as_ref()),
                _ => d.add_diameter_dimension(sheet, first, point.as_ref()),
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
        let state = &self.paper;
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
                input.view_parameters.set_scale_value(state.scale)?;
                input.view_parameters.set_style(state.style)?;
                self.edit("Perspective view", |d| {
                    d.add_perspective_view(sheet, &input)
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
                input.view_parameters.set_scale_value(state.scale)?;
                input.view_parameters.set_style(state.style)?;
                self.edit("Base view", |d| d.add_base_view(sheet, &input))?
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
        self.paper.selected = Some(created);
        self.paper.mode = Placement::Select;
        Ok(())
    }

    /// The scale field of the selected view: typed text, or a pick from the scales the
    /// drawing's template offers, is read as the view editor reads it and applied as one
    /// step when accepted. Text that is not a scale leaves the view as it was.
    fn view_controls(&mut self, ui: &mut Ui, id: ViewId) -> AppResult<Rect> {
        let d = &self.drawing;
        let mut hidden = d.view_effective_style(id)?.shows_hidden();
        let shown = scale_label(d, id)?;
        let menu = scale_menu(d, id)?;
        let mut text = match &self.paper.scale_text {
            Some((view, t)) if *view == id => t.clone(),
            _ => shown,
        };
        let mut accepted = None;
        let mut editing = false;
        let mut styled = false;
        let mut move_it = false;
        let row = ui.horizontal(|ui| {
            ui.label("Scale");
            let field = ui.add(
                egui::TextEdit::singleline(&mut text)
                    .id_salt(("view scale", id))
                    .desired_width(110.),
            );
            editing = field.has_focus();
            if field.lost_focus() {
                accepted = Some(text.clone());
            }
            ui.menu_button("\u{25be}", |ui| {
                for entry in &menu {
                    match entry {
                        None => {
                            ui.separator();
                        }
                        Some(name) => {
                            if ui.button(name).clicked() {
                                accepted = Some(name.clone());
                                ui.close();
                            }
                        }
                    }
                }
            });
            styled = ui.checkbox(&mut hidden, "Hidden edges").changed();
            move_it = ui.button("Move").clicked();
            field.rect
        });
        self.paper.scale_text = editing.then_some((id, text));
        if move_it {
            self.paper.mode = Placement::Move(id);
        }
        if let Some(text) = accepted {
            self.accept_scale(id, &text)?;
        }
        if styled {
            let value = if hidden {
                Style::VisibleAndHiddenEdges
            } else {
                Style::VisibleEdges
            };
            self.edit("View style", |d| d.set_view_style(id, value))?;
        }
        Ok(row.inner)
    }

    /// Applies scale text accepted in the view editor. A scale of the view's own replaces
    /// its setting; the parent's scale, offered on projected and auxiliary views, makes the
    /// view follow its parent. Anything else changes nothing.
    pub(super) fn accept_scale(&mut self, id: ViewId, text: &str) -> AppResult<()> {
        use cw_drawing::view_scale::{ScaleEntry, parse_view_scale};
        let setting = self.drawing.view(id)?.scale_setting();
        let target = match parse_view_scale(text) {
            Some(ScaleEntry::Explicit(v)) if v.is_finite() => v,
            Some(ScaleEntry::FromParent(_)) if is_dependent(&self.drawing, id)? => 0.0,
            _ => return Ok(()),
        };
        if target != setting {
            self.edit("View scale", |d| d.set_view_scale(id, target))?;
        }
        Ok(())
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
                    ui.add(
                        egui::DragValue::new(&mut self.paper.scale)
                            .speed(0.01)
                            .range(0.0..=100.),
                    );
                    let mut hidden = self.paper.style == Style::VisibleAndHiddenEdges;
                    if ui.checkbox(&mut hidden, "Hidden edges").changed() {
                        self.paper.style = if hidden {
                            Style::VisibleAndHiddenEdges
                        } else {
                            Style::VisibleEdges
                        };
                    }
                });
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
            .is_none_or(|(id, rev, _)| *id != sheet || *rev != self.revision)
        {
            self.paper.cache = Some((sheet, self.revision, self.drawing.render_sheet(sheet)?));
            self.paper.images.clear();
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
        let (_, _, pic) = state.cache.as_ref().expect("sheet");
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
        paint(&painter, map, pic, &mut state.images);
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
                    let line = curve
                        .geometry()
                        .samples(64)
                        .into_iter()
                        .map(|p| map.screen(view.break_map(p)))
                        .collect();
                    painter.add(egui::Shape::line(
                        line,
                        egui::Stroke::new(2., ui.visuals().selection.stroke.color),
                    ));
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
            self.place(map.paper(pos))?;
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
        if let Some(p) = self
            .app
            .documents
            .active_mut()
            .and_then(|d| d.drawing.as_deref_mut())
            && let Err(error) = p.show(ui)
        {
            self.status = error.message().to_string();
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
                        let path = if path.extension().is_none() {
                            path.with_extension(ext)
                        } else {
                            path
                        };
                        let outcome = export(drawing, &path);
                        if self.report_result("Export", outcome).is_some() {
                            self.status = format!("Exported {}", path.display());
                        }
                    }
                }
            }
            _ => {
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
        match id {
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
            }
            "FusionDrawingViewAuxiliaryCommand" => self.paper.mode = Placement::Auxiliary(None),
            "FusionDrawingViewBaseCommand" => self.paper.mode = Placement::Base,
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
            let mut field = Rect::NOTHING;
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
        let typed = |p: &mut Product, text: &str| {
            let at = frame(p, vec![]).center();
            let button = |pressed| egui::Event::PointerButton {
                pos: at,
                pressed,
                button: egui::PointerButton::Primary,
                modifiers: egui::Modifiers::default(),
            };
            let key = |key, modifiers| egui::Event::Key {
                key,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers,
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
            // the scale is only read once the text is accepted
            assert_eq!(p.undo_depth(), steps + usize::from(p.revision != start));
            frame(p, vec![key(egui::Key::Enter, egui::Modifiers::NONE)]);
            frame(p, vec![]);
        };
        typed(p, "1:4");
        assert_eq!(p.drawing.view_scale(view).unwrap(), 0.25);
        assert_eq!(p.undo_depth(), steps + 1);
        assert!(p.paper.scale_text.is_none());
        // text that is no scale above zero leaves the view and the history alone
        for text in ["0", "abc", "1:0", "-2"] {
            typed(p, text);
            assert_eq!(p.drawing.view_scale(view).unwrap(), 0.25, "{text}");
            assert_eq!(p.undo_depth(), steps + 1, "{text}");
        }
        // the same scale again is no change
        typed(p, "1/4");
        assert_eq!(p.undo_depth(), steps + 1);
        typed(p, "1/2\" = 1'-0\"");
        assert!((p.drawing.view_scale(view).unwrap() - 0.5 / 12.).abs() < 1e-15);
        assert_eq!(p.undo_depth(), steps + 2);
        assert!(p.history(true));
        assert_eq!(p.drawing.view_scale(view).unwrap(), 0.25);
        assert!(p.history(true));
        assert_eq!(p.revision, start);
        assert_eq!(p.drawing.view_scale(view).unwrap(), original);
        assert!(p.history(false));
        assert_eq!(p.drawing.view_scale(view).unwrap(), 0.25);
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
        let mut app = box_drawing();
        let p = product(&mut app);
        let base = view_of(p, ViewTypes::Base);
        let child = view_of(p, ViewTypes::Projected);
        p.accept_scale(base, "1:2").unwrap();
        assert_eq!(p.drawing.view(child).unwrap().scale_setting(), 0.);
        assert_eq!(scale_label(&p.drawing, child).unwrap(), "1:2 (From parent)");
        let steps = p.undo_depth();

        // the parent's own ratio typed on the child is a setting of its own
        p.accept_scale(child, "1:2").unwrap();
        assert_eq!(p.drawing.view(child).unwrap().scale_setting(), 0.5);
        assert_eq!(scale_label(&p.drawing, child).unwrap(), "1:2");
        assert_eq!(p.undo_depth(), steps + 1);
        p.accept_scale(base, "1:4").unwrap();
        assert_eq!(p.drawing.view_effective_scale(child).unwrap(), 0.5);

        // the menu offers the parent's scale first, then the template's
        let menu = scale_menu(&p.drawing, child).unwrap();
        assert_eq!(menu[0].as_deref(), Some("1:4 (From parent)"));
        assert_eq!(menu.len(), 18);
        assert!(menu.iter().all(Option::is_some));
        p.accept_scale(child, menu[0].as_deref().unwrap()).unwrap();
        assert_eq!(p.drawing.view(child).unwrap().scale_setting(), 0.);
        assert_eq!(p.drawing.view_effective_scale(child).unwrap(), 0.25);
        assert_eq!(p.undo_depth(), steps + 3);

        // a base view has no parent to follow
        let before = p.revision;
        p.accept_scale(base, "1:2 (From parent)").unwrap();
        assert_eq!(p.revision, before);
        assert_eq!(scale_menu(&p.drawing, base).unwrap().len(), 17);
        assert!(p.history(true));
        assert_eq!(p.drawing.view(child).unwrap().scale_setting(), 0.5);
    }

    #[test]
    fn asme_drawings_offer_the_architectural_scales_too() {
        use cw_drawing::enums::{DrawingStandardTypes, DrawingUnitTypes};
        let drawing = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let names: Vec<&str> =
            cw_drawing::view_scale::available_view_scales(drawing.standard()).to_vec();
        assert_eq!(names.len(), 33);
        assert_eq!(names[17], "1/128\" = 1'-0\"");
        assert_eq!(scale_name(drawing.standard(), 0.25 / 12.), "1/4\" = 1'-0\"");
        assert_eq!(scale_name(drawing.standard(), 0.3), "1:3.333333");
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
        p.accept_scale(base, "1:4").unwrap();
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
        p.accept_scale(base, "1:2").unwrap();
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
