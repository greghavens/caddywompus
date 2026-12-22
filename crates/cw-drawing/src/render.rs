//! The display list of a sheet: everything that is printed, as shapes, filled areas, text
//! and images in paper millimetres, grouped into named layers. PDF and DXF output both
//! consume it.

use std::f64::consts::FRAC_PI_2;

use cw_math::{Point2, Vector2};

use crate::drawing::{Drawing, SheetId};
use crate::enums::{DrawingStandardTypes, LineTypes, LineWidthTypes};
use crate::error::DrawingResult;
use crate::geometry2d::ViewGeometry;
use crate::settings::{Color, LineAppearance};

/// Length (mm) of a center mark's cross: the short dash of the CENTER2 line type at the
/// default line-type scale of 0.75 (0.09375 inch).
pub const CENTER_MARK_CROSS_MM: f64 = 2.38125;
/// Gap (mm) between a center mark's cross and its arms.
pub const CENTER_MARK_GAP_MM: f64 = 2.38125;

/// Paper margin between the sheet edge and the border frame (mm).
#[must_use]
pub fn border_margin_mm(standard: DrawingStandardTypes) -> f64 {
    match standard {
        DrawingStandardTypes::Iso => 10.0,
        DrawingStandardTypes::Asme => 12.7,
    }
}

/// The dash pattern of a line type in paper millimetres at line-type scale 1: positive
/// values are dashes, negative gaps, zero dots. Empty for a continuous line.
#[must_use]
pub fn dash_pattern_mm(line_type: LineTypes) -> &'static [f64] {
    match line_type {
        LineTypes::Continuous => &[],
        LineTypes::Center => &[31.75, -6.35, 6.35, -6.35],
        LineTypes::Center2 => &[19.05, -3.175, 3.175, -3.175],
        LineTypes::Hidden => &[6.35, -3.175],
        LineTypes::Hidden2 => &[3.175, -1.5875],
        LineTypes::Phantom2 => &[15.875, -3.175, 3.175, -3.175, 3.175, -3.175],
    }
}

/// How a shape is stroked.
#[derive(Clone, Debug, PartialEq)]
pub struct Stroke {
    /// Line width (mm).
    pub width: f64,
    /// Colour.
    pub color: Color,
    /// Line type (its dash pattern scaled by `dash_scale`).
    pub line_type: LineTypes,
    /// Dash scale (document line-type scale).
    pub dash_scale: f64,
}

impl Stroke {
    /// The dash pattern (mm) of this stroke.
    #[must_use]
    pub fn dashes(&self) -> Vec<f64> {
        dash_pattern_mm(self.line_type)
            .iter()
            .map(|d| d * self.dash_scale)
            .collect()
    }
}

/// Horizontal anchoring of a text run at its position.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextAnchor {
    /// The position is the start of the baseline.
    Left,
    /// The position is the middle of the baseline.
    Center,
    /// The position is the end of the baseline.
    Right,
}

/// One printed item.
#[derive(Clone, Debug, PartialEq)]
pub enum Primitive {
    /// A stroked curve.
    Shape {
        /// Geometry (paper mm).
        geometry: ViewGeometry,
        /// Stroke.
        stroke: Stroke,
    },
    /// A filled closed polygon (arrowheads, markers).
    Fill {
        /// Vertices (paper mm).
        points: Vec<Point2>,
        /// Fill colour.
        color: Color,
    },
    /// A single line of text.
    Text {
        /// Baseline anchor point (paper mm).
        position: Point2,
        /// Cap height (mm).
        height: f64,
        /// Baseline direction, radians from +X.
        angle: f64,
        /// Plain text (Unicode).
        text: String,
        /// Font family name.
        font: String,
        /// Colour.
        color: Color,
        /// Anchoring.
        anchor: TextAnchor,
        /// Bold face.
        bold: bool,
        /// Italic face.
        italic: bool,
        /// Underlined.
        underline: bool,
    },
    /// A raster image mapped onto a parallelogram.
    Image {
        /// Encoded image file content.
        data: std::sync::Arc<Vec<u8>>,
        /// Lower-left corner (paper mm).
        origin: Point2,
        /// Image x-axis on the sheet (full width, mm).
        u: Vector2,
        /// Image y-axis on the sheet (full height, mm).
        v: Vector2,
    },
}

/// A named group of primitives.
#[derive(Clone, Debug, PartialEq)]
pub struct Layer {
    /// The layer name.
    pub name: String,
    /// The primitives in drawing order.
    pub primitives: Vec<Primitive>,
}

/// The display list of one sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct SheetPicture {
    /// The sheet name.
    pub name: String,
    /// Paper width (mm).
    pub width: f64,
    /// Paper height (mm).
    pub height: f64,
    /// Layers in drawing order.
    pub layers: Vec<Layer>,
}

impl SheetPicture {
    /// The layer with a name, created on first use.
    pub fn layer(&mut self, name: &str) -> &mut Vec<Primitive> {
        if let Some(i) = self.layers.iter().position(|l| l.name == name) {
            return &mut self.layers[i].primitives;
        }
        self.layers.push(Layer {
            name: name.to_string(),
            primitives: Vec::new(),
        });
        let last = self.layers.len() - 1;
        &mut self.layers[last].primitives
    }

    /// Every primitive of every layer.
    pub fn primitives(&self) -> impl Iterator<Item = &Primitive> {
        self.layers.iter().flat_map(|l| l.primitives.iter())
    }
}

/// Layer names used by the drawing.
pub mod layers {
    /// Sheet border, zones.
    pub const BORDER: &str = "Border";
    /// Title block.
    pub const TITLE_BLOCK: &str = "Titleblock";
    /// Visible view geometry.
    pub const VISIBLE: &str = "Visible";
    /// Hidden view geometry.
    pub const HIDDEN: &str = "Hidden";
    /// Tangent edges.
    pub const TANGENT: &str = "Tangent";
    /// Center marks and center lines.
    pub const CENTER: &str = "Center";
    /// View labels.
    pub const LABELS: &str = "Labels";
    /// Dimensions.
    pub const DIMENSIONS: &str = "Dimensions";
    /// Text blocks.
    pub const TEXT: &str = "Text";
    /// Drawing sketches and sketch symbols.
    pub const SKETCH: &str = "Sketch";
    /// Drawing symbols.
    pub const SYMBOLS: &str = "Symbols";
    /// Tables.
    pub const TABLES: &str = "Tables";
    /// Images.
    pub const IMAGES: &str = "Images";
}

/// Builds strokes and text from the document settings.
#[derive(Debug)]
pub(crate) struct Painter<'a> {
    pub(crate) drawing: &'a Drawing,
}

impl<'a> Painter<'a> {
    pub(crate) fn new(drawing: &'a Drawing) -> Self {
        Self { drawing }
    }

    pub(crate) fn width(&self, kind: LineWidthTypes) -> f64 {
        // Output always carries the weights; the display switch only affects the screen.
        self.drawing.settings.line_width_settings.line_width(kind)
    }

    pub(crate) fn stroke(&self, a: &LineAppearance) -> Stroke {
        Stroke {
            width: self.width(a.width),
            color: a.color,
            line_type: a.line_type,
            dash_scale: self.drawing.settings.line_width_settings.line_type_scale(),
        }
    }

    pub(crate) fn plain(&self, kind: LineWidthTypes, color: Color) -> Stroke {
        Stroke {
            width: self.width(kind),
            color,
            line_type: LineTypes::Continuous,
            dash_scale: 1.0,
        }
    }

    /// Default annotation text height (mm).
    pub(crate) fn text_height(&self) -> f64 {
        let s = &self.drawing.settings;
        s.text_settings
            .text_height(crate::enums::TextHeightTypes::Medium)
            * s.drawing_length_unit_mm()
    }

    pub(crate) fn font(&self) -> String {
        self.drawing.settings.text_settings.font.clone()
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn text(
        &self,
        position: Point2,
        height: f64,
        angle: f64,
        text: impl Into<String>,
        color: Color,
        anchor: TextAnchor,
    ) -> Primitive {
        Primitive::Text {
            position,
            height,
            angle,
            text: text.into(),
            font: self.font(),
            color,
            anchor,
            bold: false,
            italic: false,
            underline: false,
        }
    }
}

pub(crate) fn line(a: Point2, b: Point2, stroke: &Stroke) -> Primitive {
    Primitive::Shape {
        geometry: ViewGeometry::Line { start: a, end: b },
        stroke: stroke.clone(),
    }
}

pub(crate) fn rect(lo: Point2, hi: Point2, stroke: &Stroke) -> Primitive {
    Primitive::Shape {
        geometry: ViewGeometry::Polyline {
            points: vec![lo, Point2::new(hi.x, lo.y), hi, Point2::new(lo.x, hi.y), lo],
        },
        stroke: stroke.clone(),
    }
}

/// A closed filled arrowhead with its tip at `tip`, pointing along `dir`.
pub(crate) fn arrowhead(tip: Point2, dir: Vector2, size: f64, color: Color) -> Primitive {
    let d = dir.try_normalized().unwrap_or(Vector2::X);
    let n = d.perp();
    let back = tip - d * size;
    Primitive::Fill {
        points: vec![tip, back + n * (size / 6.0), back - n * (size / 6.0)],
        color,
    }
}

fn zone_letter(i: i32) -> String {
    // Letters skip I and O.
    const LETTERS: &[u8] = b"ABCDEFGHJKLMNPQRSTUVWXYZ";
    let n = LETTERS.len() as i32;
    let mut s = String::new();
    let mut k = i;
    loop {
        s.insert(0, LETTERS[(k % n) as usize] as char);
        if k < n {
            break;
        }
        k = k / n - 1;
    }
    s
}

impl Drawing {
    /// The display list of a sheet.
    pub fn render_sheet(&self, sheet: SheetId) -> DrawingResult<SheetPicture> {
        let s = self.sheet(sheet)?;
        let mut pic = SheetPicture {
            name: s.name.clone(),
            width: s.paper_mm.0,
            height: s.paper_mm.1,
            layers: Vec::new(),
        };
        let painter = Painter::new(self);
        self.render_border(sheet, &painter, &mut pic)?;
        self.render_title_block(sheet, &painter, &mut pic)?;
        self.render_views(sheet, &painter, &mut pic)?;
        self.render_sketches(sheet, &painter, &mut pic)?;
        self.render_texts(sheet, &painter, &mut pic)?;
        Ok(pic)
    }

    fn render_sketches(
        &self,
        sheet: SheetId,
        p: &Painter<'_>,
        pic: &mut SheetPicture,
    ) -> DrawingResult<()> {
        let stroke = p.stroke(
            &self
                .settings
                .annotation_settings
                .sketch_settings
                .drawing_sketch,
        );
        let shapes: Vec<Primitive> = self
            .sheet_sketch_geometry(sheet)?
            .into_iter()
            .map(|geometry| Primitive::Shape {
                geometry,
                stroke: stroke.clone(),
            })
            .collect();
        if !shapes.is_empty() {
            pic.layer(layers::SKETCH).extend(shapes);
        }
        Ok(())
    }

    fn render_texts(
        &self,
        sheet: SheetId,
        p: &Painter<'_>,
        pic: &mut SheetPicture,
    ) -> DrawingResult<()> {
        let mut out = Vec::new();
        for t in &self.sheet(sheet)?.content.texts {
            let style = self.text_effective_style(t.id)?;
            let height = self.text_height_mm(t);
            let color = style.color().unwrap_or(Color::BLACK);
            for line in self.text_layout(t.id)? {
                out.push(Primitive::Text {
                    position: line.baseline,
                    height,
                    angle: 0.0,
                    text: line.text,
                    font: if style.font_name().is_empty() {
                        p.font()
                    } else {
                        style.font_name().to_string()
                    },
                    color,
                    anchor: line.anchor,
                    bold: style.is_bold(),
                    italic: style.is_italic(),
                    underline: style.is_underlined(),
                });
            }
        }
        if !out.is_empty() {
            pic.layer(layers::TEXT).extend(out);
        }
        Ok(())
    }

    fn render_border(
        &self,
        sheet: SheetId,
        p: &Painter<'_>,
        pic: &mut SheetPicture,
    ) -> DrawingResult<()> {
        let s = self.sheet(sheet)?;
        let b = &self.settings.border;
        let border = Stroke {
            width: b.line_width(),
            color: b.color,
            line_type: b.line_type,
            dash_scale: self.settings.line_width_settings.line_type_scale(),
        };
        let m = border_margin_mm(self.standard());
        let (w, h) = s.paper_mm;
        let lo = Point2::new(m, m);
        let hi = Point2::new(w - m, h - m);
        let out = pic.layer(layers::BORDER);
        out.push(rect(lo, hi, &border));
        let thin = p.plain(LineWidthTypes::Thin, b.color);
        let (zh, zv) = s.zones;
        let th = (m * 0.35).min(3.5);
        if zh > 0 {
            let step = (hi.x - lo.x) / f64::from(zh);
            for i in 0..zh {
                let x0 = lo.x + step * f64::from(i);
                if i > 0 {
                    out.push(line(
                        Point2::new(x0, 0.0 + m * 0.5),
                        Point2::new(x0, m),
                        &thin,
                    ));
                    out.push(line(
                        Point2::new(x0, h - m),
                        Point2::new(x0, h - m * 0.5),
                        &thin,
                    ));
                }
                let label = (i + 1).to_string();
                let cx = x0 + step / 2.0;
                out.push(p.text(
                    Point2::new(cx, m * 0.5 - th / 2.0),
                    th,
                    0.0,
                    label.clone(),
                    b.color,
                    TextAnchor::Center,
                ));
                out.push(p.text(
                    Point2::new(cx, h - m * 0.5 - th / 2.0),
                    th,
                    0.0,
                    label,
                    b.color,
                    TextAnchor::Center,
                ));
            }
        }
        if zv > 0 {
            let step = (hi.y - lo.y) / f64::from(zv);
            for i in 0..zv {
                let y0 = hi.y - step * f64::from(i);
                if i > 0 {
                    out.push(line(Point2::new(m * 0.5, y0), Point2::new(m, y0), &thin));
                    out.push(line(
                        Point2::new(w - m, y0),
                        Point2::new(w - m * 0.5, y0),
                        &thin,
                    ));
                }
                let label = zone_letter(i);
                let cy = y0 - step / 2.0 - th / 2.0;
                out.push(p.text(
                    Point2::new(m * 0.5, cy),
                    th,
                    0.0,
                    label.clone(),
                    b.color,
                    TextAnchor::Center,
                ));
                out.push(p.text(
                    Point2::new(w - m * 0.5, cy),
                    th,
                    0.0,
                    label,
                    b.color,
                    TextAnchor::Center,
                ));
            }
        }
        Ok(())
    }

    fn render_title_block(
        &self,
        sheet: SheetId,
        p: &Painter<'_>,
        pic: &mut SheetPicture,
    ) -> DrawingResult<()> {
        let Some(def) = self.sheet_title_block(sheet)? else {
            return Ok(());
        };
        let origin = self.title_block_origin(sheet, def)?;
        let color = Color::BLACK;
        let thick = p.plain(LineWidthTypes::Thick, color);
        let thin = p.plain(LineWidthTypes::Thin, color);
        let out_lines: Vec<Primitive> = {
            let mut v = Vec::new();
            let hi = Point2::new(origin.x + def.size.0, origin.y + def.size.1);
            v.push(rect(origin, hi, &thick));
            for c in def.cells() {
                let lo = origin + c.origin.as_vector();
                let chi = Point2::new(lo.x + c.size.0, lo.y + c.size.1);
                v.push(rect(lo, chi, &thin));
                // Field caption in small text at the top of the cell.
                let caption = c.tag.replace('_', " ");
                v.push(p.text(
                    Point2::new(lo.x + 1.0, chi.y - 2.5),
                    1.6,
                    0.0,
                    caption,
                    color,
                    TextAnchor::Left,
                ));
            }
            v
        };
        let value_height = p.text_height().min(
            def.cells()
                .iter()
                .map(|c| c.size.1)
                .fold(f64::INFINITY, f64::min)
                * 0.45,
        );
        let texts: Vec<Primitive> = def
            .attributes()
            .iter()
            .filter_map(|a| {
                let value = self.title_block_value(sheet, a.tag());
                (!value.is_empty()).then(|| {
                    p.text(
                        origin + a.offset_mm().as_vector(),
                        value_height,
                        0.0,
                        value,
                        color,
                        TextAnchor::Left,
                    )
                })
            })
            .collect();
        let out = pic.layer(layers::TITLE_BLOCK);
        out.extend(out_lines);
        out.extend(texts);
        Ok(())
    }

    fn render_views(
        &self,
        sheet: SheetId,
        p: &Painter<'_>,
        pic: &mut SheetPicture,
    ) -> DrawingResult<()> {
        let s = self.sheet(sheet)?;
        let vs = &self.settings.view_settings;
        let visible = p.stroke(&vs.visible_outer_line);
        let hidden = p.stroke(&vs.hidden_line);
        let tangent = p.stroke(&vs.tangent_edge);
        let center = p.stroke(&vs.center_line_and_mark);
        let th = p.text_height();
        for v in &s.content.views {
            let breaks = &v.breaks;
            let shows_hidden = self.effective_style_of(v).shows_hidden();
            for c in &v.curves {
                if !c.visible && !shows_hidden {
                    continue;
                }
                let (layer, stroke) = if !c.visible {
                    (layers::HIDDEN, &hidden)
                } else if c.tangent {
                    (layers::TANGENT, &tangent)
                } else {
                    (layers::VISIBLE, &visible)
                };
                let pieces = crate::render::apply_breaks(&c.geometry, breaks, v);
                let out = pic.layer(layer);
                for g in pieces {
                    out.push(Primitive::Shape {
                        geometry: g,
                        stroke: stroke.clone(),
                    });
                }
            }
            let out = pic.layer(layers::CENTER);
            for (a, b) in &v.axis_lines {
                out.push(line(*a, *b, &center));
            }
            // Only auxiliary views carry a label: the letter with the scale under it.
            if !v.label.is_empty()
                && let Some((lo, _)) = v.extent_mm()
            {
                let color = self
                    .settings
                    .annotation_settings
                    .label_settings
                    .view_label_color;
                let pos = Point2::new(v.center.x, lo.y - 2.0 * th);
                let scale = crate::title_block::format_scale(v.effective_scale);
                let out = pic.layer(layers::LABELS);
                out.push(p.text(pos, th, 0.0, v.label.clone(), color, TextAnchor::Center));
                out.push(p.text(
                    Point2::new(pos.x, pos.y - 1.6 * th),
                    th,
                    0.0,
                    scale,
                    color,
                    TextAnchor::Center,
                ));
            }
        }
        // Center marks: a small solid cross, then four arms from past a gap out beyond the
        // circle. Arms are left out on circles smaller than the cross plus the gap.
        let extension = crate::view::center_extension_mm(self.standard());
        let solid = Stroke {
            line_type: LineTypes::Continuous,
            ..center.clone()
        };
        let out_marks: Vec<Primitive> = s
            .content
            .center_marks
            .iter()
            .flat_map(|m| {
                let c = m.center;
                let half = CENTER_MARK_CROSS_MM / 2.0;
                let mut v = Vec::new();
                for dir in [Vector2::X, Vector2::Y] {
                    v.push(line(c - dir * half, c + dir * half, &solid));
                    if m.radius >= half + CENTER_MARK_GAP_MM {
                        let from = half + CENTER_MARK_GAP_MM;
                        let to = m.radius + extension;
                        v.push(line(c + dir * from, c + dir * to, &solid));
                        v.push(line(c - dir * from, c - dir * to, &solid));
                    }
                }
                v
            })
            .collect();
        pic.layer(layers::CENTER).extend(out_marks);
        Ok(())
    }
}

/// Removes the break windows of a view from one placed curve. Windows run along the view's
/// longer paper axis; geometry inside a window is cut out (sampled shapes are cut as
/// polylines, lines exactly).
pub(crate) fn apply_breaks(
    g: &ViewGeometry,
    breaks: &[(f64, f64)],
    view: &crate::view::View,
) -> Vec<ViewGeometry> {
    if breaks.is_empty() {
        return vec![g.clone()];
    }
    let Some((lo, hi)) = view.extent_mm() else {
        return vec![g.clone()];
    };
    let horizontal = hi.x - lo.x >= hi.y - lo.y;
    let coord = |p: Point2| if horizontal { p.x } else { p.y };
    let inside = |t: f64| breaks.iter().any(|(a, b)| t > *a && t < *b);
    let points = match g {
        ViewGeometry::Line { start, end } => vec![*start, *end],
        other => other.samples(96),
    };
    // Split each segment at window boundaries.
    let mut runs: Vec<Vec<Point2>> = Vec::new();
    let mut current: Vec<Point2> = Vec::new();
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let mut cuts = vec![0.0, 1.0];
        let (ca, cb) = (coord(a), coord(b));
        for (x0, x1) in breaks {
            for x in [*x0, *x1] {
                if (ca - x) * (cb - x) < 0.0 {
                    cuts.push((x - ca) / (cb - ca));
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        for pair in cuts.windows(2) {
            let p0 = a + (b - a) * pair[0];
            let p1 = a + (b - a) * pair[1];
            let mid = coord(p0.midpoint(p1));
            if inside(mid) {
                if current.len() >= 2 {
                    runs.push(std::mem::take(&mut current));
                }
                current.clear();
            } else {
                if current.is_empty() {
                    current.push(p0);
                }
                current.push(p1);
            }
        }
    }
    if current.len() >= 2 {
        runs.push(current);
    }
    if runs.len() == 1 && runs[0].len() == points.len() {
        return vec![g.clone()];
    }
    runs.into_iter()
        .map(|r| {
            if r.len() == 2 {
                ViewGeometry::Line {
                    start: r[0],
                    end: r[1],
                }
            } else {
                ViewGeometry::Polyline { points: r }
            }
        })
        .collect()
}

/// Width (mm) of a run of text drawn at a cap height of `height` mm in a font family,
/// measured with the metrics of the closest standard PDF face.
#[must_use]
pub fn text_width_mm(family: &str, bold: bool, italic: bool, text: &str, height: f64) -> f64 {
    let face = crate::pdf::StandardFont::for_family(family, bold, italic);
    let size = height * 1000.0 / face.cap_height();
    face.text_width(text, size)
}

/// Angle of a direction, radians.
pub(crate) fn angle_of(v: Vector2) -> f64 {
    v.y.atan2(v.x)
}

/// Text reads left to right: flip a baseline angle into (-90°, 90°].
pub(crate) fn readable(angle: f64) -> f64 {
    let mut a = angle;
    while a > FRAC_PI_2 + 1e-9 {
        a -= std::f64::consts::PI;
    }
    while a <= -FRAC_PI_2 + 1e-9 {
        a += std::f64::consts::PI;
    }
    a
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::DrawingUnitTypes;

    #[test]
    fn empty_sheet_has_border_zones_and_title_block() {
        let d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let pic = d.render_sheet(d.active_sheet()).unwrap();
        assert_eq!((pic.width, pic.height), (420.0, 297.0));
        let border = &pic
            .layers
            .iter()
            .find(|l| l.name == layers::BORDER)
            .unwrap()
            .primitives;
        // Frame, 7 + 7 vertical ticks, 5 + 5 horizontal ticks, 16 + 12 labels.
        let shapes = border
            .iter()
            .filter(|p| matches!(p, Primitive::Shape { .. }))
            .count();
        assert_eq!(shapes, 1 + 14 + 10);
        let tb = &pic
            .layers
            .iter()
            .find(|l| l.name == layers::TITLE_BLOCK)
            .unwrap()
            .primitives;
        assert!(
            tb.iter()
                .any(|p| matches!(p, Primitive::Text { text, .. } if text == "1 / 1"))
        );
        assert_eq!(zone_letter(0), "A");
        assert_eq!(zone_letter(8), "J");
    }

    #[test]
    fn dash_patterns_scale() {
        let s = Stroke {
            width: 0.25,
            color: Color::BLACK,
            line_type: LineTypes::Hidden2,
            dash_scale: 2.0,
        };
        assert_eq!(s.dashes(), vec![6.35, -3.175]);
        assert!(dash_pattern_mm(LineTypes::Continuous).is_empty());
        assert!((readable(3.0) - (3.0 - std::f64::consts::PI)).abs() < 1e-12);
    }

    #[test]
    fn texts_and_sketches_are_drawn() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        let mut input = d.create_text_input();
        input.text_value.append_text("NOTE 1");
        input.placement_point = Some(crate::view::DrawingPoint::create(Point2::new(30.0, 250.0)));
        d.add_text(s, &input).unwrap();
        d.add_sketch(s, "").unwrap();
        d.add_sketch_circle(
            &crate::sketch::SketchOwner::Sketch(s, "Sketch1".into()),
            Point2::new(50.0, 50.0),
            5.0,
        )
        .unwrap();
        let pic = d.render_sheet(s).unwrap();
        let text = &pic.layers.iter().find(|l| l.name == layers::TEXT).unwrap();
        assert!(
            text.primitives
                .iter()
                .any(|p| matches!(p, Primitive::Text { text, .. } if text == "NOTE"))
        );
        let sketch = &pic
            .layers
            .iter()
            .find(|l| l.name == layers::SKETCH)
            .unwrap();
        assert!(matches!(
            sketch.primitives[0],
            Primitive::Shape {
                geometry: ViewGeometry::Circle { .. },
                ..
            }
        ));
    }
}
