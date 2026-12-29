//! The display list of a sheet: everything that is printed, as shapes, filled areas, text
//! and images in paper millimetres, grouped into named layers. PDF and DXF output both
//! consume it.

use std::f64::consts::FRAC_PI_2;

use cw_math::{Point2, Vector2};

use crate::drawing::{Drawing, SheetId};
use crate::enums::{
    DrawingStandardTypes, LineTypes, LineWidthTypes, SheetOrientationTypes, SheetSizes,
};
use crate::error::DrawingResult;
use crate::geometry2d::ViewGeometry;
use crate::settings::{Color, LineAppearance};

/// Length (mm) of a center mark's cross: the short dash of the CENTER2 line type at the
/// default line-type scale of 0.75 (0.09375 inch).
pub const CENTER_MARK_CROSS_MM: f64 = 2.38125;
/// Gap (mm) between a center mark's cross and its arms.
pub const CENTER_MARK_GAP_MM: f64 = 2.38125;

/// Width (mm) of the zone band outside the frame of an ISO sheet.
pub const ISO_ZONE_BAND_MM: f64 = 5.0;

/// The border frame of a sheet and its zone layout, in paper millimetres from the paper's
/// bottom-left corner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SheetFrame {
    /// Inner frame, lower-left corner.
    pub frame_lo: Point2,
    /// Inner frame, upper-right corner.
    pub frame_hi: Point2,
    /// The rectangle the zones divide evenly (lower-left).
    pub zones_lo: Point2,
    /// The rectangle the zones divide evenly (upper-right).
    pub zones_hi: Point2,
    /// Zone ticks and labels are drawn (otherwise only centring marks).
    pub labelled: bool,
    /// Zone numbers count from the right (ASME) instead of the left (ISO).
    pub numbers_from_right: bool,
    /// Zone letters count from the bottom (ASME) instead of the top (ISO).
    pub letters_from_bottom: bool,
    /// Outer end of the zone ticks (lower-left); labels sit between it and the frame.
    pub outer_lo: Point2,
    /// Outer end of the zone ticks (upper-right).
    pub outer_hi: Point2,
    /// Length (mm) of the corner marks along the paper edges (custom sheets), 0 for none.
    pub corner_mark: f64,
}

/// Frame margins (left, right, bottom, top) in mm of a standard size in an orientation.
#[must_use]
pub fn frame_margins_mm(
    standard: DrawingStandardTypes,
    size: SheetSizes,
    orientation: SheetOrientationTypes,
) -> (f64, f64, f64, f64) {
    const IN: f64 = 25.4;
    let asme = |lr: f64, tb: f64| {
        let (lr, tb) = if orientation == SheetOrientationTypes::Portrait {
            (tb, lr)
        } else {
            (lr, tb)
        };
        (lr * IN, lr * IN, tb * IN, tb * IN)
    };
    match size {
        SheetSizes::AAsme => asme(0.25, 0.38),
        SheetSizes::BAsme => asme(0.62, 0.38),
        SheetSizes::CAsme => asme(0.5, 0.75),
        SheetSizes::DAsme => asme(1.0, 0.5),
        SheetSizes::EAsme => asme(0.5, 1.0),
        // Custom ASME sheets take 0.5 in on every side, whatever their orientation.
        SheetSizes::Custom if standard == DrawingStandardTypes::Asme => {
            (0.5 * IN, 0.5 * IN, 0.5 * IN, 0.5 * IN)
        }
        // ISO sizes: a 20 mm filing margin on the left, 10 mm elsewhere.
        _ => (20.0, 10.0, 10.0, 10.0),
    }
}

/// The frame of a sheet of a size, orientation and paper size.
#[must_use]
pub fn sheet_frame(
    standard: DrawingStandardTypes,
    size: SheetSizes,
    orientation: SheetOrientationTypes,
    paper_mm: (f64, f64),
) -> SheetFrame {
    let (l, r, b, t) = frame_margins_mm(standard, size, orientation);
    let (w, h) = paper_mm;
    let frame_lo = Point2::new(l, b);
    let frame_hi = Point2::new(w - r, h - t);
    if size == SheetSizes::Custom {
        // A custom border: zones divide the frame itself, ticks and labels sit in a band
        // outside it, and L-shaped marks run along the paper edges at each corner.
        let iso = standard == DrawingStandardTypes::Iso;
        let band = if iso { ISO_ZONE_BAND_MM } else { 0.25 * 25.4 };
        let v = Vector2::new(band, band);
        return SheetFrame {
            frame_lo,
            frame_hi,
            zones_lo: frame_lo,
            zones_hi: frame_hi,
            labelled: true,
            numbers_from_right: !iso,
            letters_from_bottom: !iso,
            outer_lo: frame_lo - v,
            outer_hi: frame_hi + v,
            corner_mark: if iso { 15.0 } else { 12.7 },
        };
    }
    let iso_style = !size.is_asme();
    if iso_style {
        let band = Vector2::new(ISO_ZONE_BAND_MM, ISO_ZONE_BAND_MM);
        SheetFrame {
            frame_lo,
            frame_hi,
            zones_lo: frame_lo - band,
            zones_hi: frame_hi + band,
            labelled: size != SheetSizes::A4Iso,
            numbers_from_right: false,
            letters_from_bottom: false,
            outer_lo: frame_lo - band,
            outer_hi: frame_hi + band,
            corner_mark: 0.0,
        }
    } else {
        SheetFrame {
            frame_lo,
            frame_hi,
            zones_lo: Point2::ORIGIN,
            zones_hi: Point2::new(w, h),
            labelled: !matches!(size, SheetSizes::AAsme | SheetSizes::BAsme),
            numbers_from_right: true,
            letters_from_bottom: true,
            outer_lo: Point2::ORIGIN,
            outer_hi: Point2::new(w, h),
            corner_mark: 0.0,
        }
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
        /// The file name (no folder) the image was inserted from, or that a generated
        /// image is exported as.
        name: String,
        /// The full path the image was inserted from (empty for a generated image, or one
        /// kept by a file that did not record it): a CAD export's image definition names
        /// this path, and the export copies the file found there next to the drawing.
        source: std::path::PathBuf,
        /// Whether the drawing made the image (a shaded view's) rather than a user
        /// placing it: shown with transparency, and needed by every export of the sheet.
        generated: bool,
    },
}

impl Primitive {
    /// The primitive with its points sent through `f`: shapes as
    /// [`ViewGeometry::mapped_points`] does, filled marks, texts and images moved as a whole
    /// with their first point.
    #[must_use]
    pub fn mapped(&self, f: &dyn Fn(Point2) -> Point2) -> Primitive {
        match self {
            Primitive::Shape { geometry, stroke } => Primitive::Shape {
                geometry: geometry.mapped_points(f),
                stroke: stroke.clone(),
            },
            Primitive::Fill { points, color } => {
                let delta = points.first().map_or(Vector2::ZERO, |p| f(*p) - *p);
                Primitive::Fill {
                    points: points.iter().map(|p| *p + delta).collect(),
                    color: *color,
                }
            }
            Primitive::Text { position, .. } => {
                let mut t = self.clone();
                if let Primitive::Text { position: at, .. } = &mut t {
                    *at = f(*position);
                }
                t
            }
            Primitive::Image {
                data,
                origin,
                u,
                v,
                name,
                source,
                generated,
            } => Primitive::Image {
                data: data.clone(),
                origin: f(*origin),
                u: *u,
                v: *v,
                name: name.clone(),
                source: source.clone(),
                generated: *generated,
            },
        }
    }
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

/// Layer names used by the drawing, as the product names them.
pub mod layers {
    use crate::enums::DrawingStandardTypes;

    /// Visible outer edges.
    pub const VISIBLE: &str = "Visible";
    /// Visible tangent edges.
    pub const VISIBLE_NARROW: &str = "Visible Narrow";
    /// Hidden edges.
    pub const HIDDEN: &str = "Hidden";
    /// Hidden tangent edges.
    pub const HIDDEN_NARROW: &str = "Hidden Narrow";
    /// Center marks and center lines.
    pub const SMART_CENTERS: &str = "Smart Centers";
    /// View labels.
    pub const VIEW_LABELS: &str = "View Labels";
    /// Dimensions.
    pub const DIMENSIONS: &str = "FD_Dimensions";
    /// Plain texts.
    pub const NOTES: &str = "Notes";
    /// Drawing symbols with their leaders.
    pub const SYMBOLS: &str = "GD&T Symbols";
    /// Custom tables.
    pub const CUSTOM_TABLES: &str = "Custom Tables";
    /// Parts lists.
    pub const PARTS_LISTS: &str = "Parts Lists";
    /// Hole tables.
    pub const HOLE_TABLES: &str = "Hole Tables";
    /// The hole-table origin marker.
    pub const ORIGIN_MARKER: &str = "Origin Marker";
    /// Revision tables.
    pub const REVISION_TABLES: &str = "Revision Tables";
    /// Bend tables.
    pub const BEND_TABLES: &str = "Bend Tables";
    /// Configuration tables.
    pub const CONFIGURATION_TABLES: &str = "Configuration Tables";
    /// The current layer of a fresh drawing: images and placed sketch symbols.
    pub const ZERO: &str = "0";

    /// The border layer, spelled as the standard's template spells it.
    #[must_use]
    pub fn border(standard: DrawingStandardTypes) -> &'static str {
        match standard {
            DrawingStandardTypes::Iso => "BORDER",
            DrawingStandardTypes::Asme => "Border",
        }
    }

    /// The title-block layer, spelled as the standard's template spells it.
    #[must_use]
    pub fn title_block(standard: DrawingStandardTypes) -> &'static str {
        match standard {
            DrawingStandardTypes::Iso => "TITLEBLOCK",
            DrawingStandardTypes::Asme => "Titleblock",
        }
    }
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

/// Zone row letter `i` (0 = A); no letters are skipped, past Z come AA, AB, ...
pub fn zone_letter(i: i32) -> String {
    const LETTERS: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZ";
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
        self.render_images(sheet, &mut pic)?;
        self.render_views(sheet, &painter, &mut pic)?;
        self.render_sketches(sheet, &painter, &mut pic)?;
        self.render_texts(sheet, &painter, &mut pic)?;
        self.render_dimensions(sheet, &painter, &mut pic)?;
        self.render_tables(sheet, &painter, &mut pic)?;
        self.render_symbols(sheet, &painter, &mut pic)?;
        Ok(pic)
    }

    /// The display list of a sheet without its views and images: the border, the title
    /// block, sketches, texts, dimensions, tables and symbols. Nesting reads what these
    /// occupy.
    pub(crate) fn render_sheet_items(&self, sheet: SheetId) -> DrawingResult<SheetPicture> {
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
        self.render_sketches(sheet, &painter, &mut pic)?;
        self.render_texts(sheet, &painter, &mut pic)?;
        self.render_dimensions(sheet, &painter, &mut pic)?;
        self.render_tables(sheet, &painter, &mut pic)?;
        self.render_symbols(sheet, &painter, &mut pic)?;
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
        // Each sheet sketch on its own layer, named like the sketch; placed sketch
        // symbols on their symbol's layer.
        for (layer, geometry) in self.sheet_sketch_geometry(sheet)? {
            if geometry.is_empty() {
                continue;
            }
            pic.layer(&layer)
                .extend(geometry.into_iter().map(|geometry| Primitive::Shape {
                    geometry,
                    stroke: stroke.clone(),
                }));
        }
        Ok(())
    }

    fn render_dimensions(
        &self,
        sheet: SheetId,
        p: &Painter<'_>,
        pic: &mut SheetPicture,
    ) -> DrawingResult<()> {
        let style = crate::dimension::DimensionStyle::of(self.standard());
        let out: Vec<Primitive> = self
            .sheet(sheet)?
            .content
            .dimensions
            .iter()
            .flat_map(|d| {
                let breaks = self
                    .view(d.view)
                    .map(crate::view::View::break_mapper)
                    .unwrap_or_default();
                crate::dimension::dimension_shapes(self, d, &style, p, &breaks)
            })
            .collect();
        if !out.is_empty() {
            pic.layer(layers::DIMENSIONS).extend(out);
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
            pic.layer(layers::NOTES).extend(out);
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
        if !s.bordered {
            return Ok(());
        }
        let b = &self.settings.border;
        let border = Stroke {
            width: b.line_width(),
            color: b.color,
            line_type: b.line_type,
            dash_scale: self.settings.line_width_settings.line_type_scale(),
        };
        let f = self.sheet_frame(sheet)?;
        let out = pic.layer(layers::border(self.standard()));
        out.push(rect(f.frame_lo, f.frame_hi, &border));
        let thin = p.plain(LineWidthTypes::Thin, b.color);
        let (zh, zv) = s.zones;
        // Width of the strip between the zone rectangle and the frame on each side.
        let strip_x = (f.frame_lo.x - f.outer_lo.x).min(f.outer_hi.x - f.frame_hi.x);
        let strip_y = (f.frame_lo.y - f.outer_lo.y).min(f.outer_hi.y - f.frame_hi.y);
        let th = if f.corner_mark > 0.0 {
            strip_x.min(strip_y) / 2.0
        } else {
            (strip_x.min(strip_y) * 0.6).min(3.5)
        };
        if f.corner_mark > 0.0 {
            let (w, h) = s.paper_mm;
            let m = f.corner_mark;
            for (c, dx, dy) in [
                (Point2::new(0.0, 0.0), 1.0, 1.0),
                (Point2::new(w, 0.0), -1.0, 1.0),
                (Point2::new(0.0, h), 1.0, -1.0),
                (Point2::new(w, h), -1.0, -1.0),
            ] {
                out.push(line(c, c + Vector2::new(dx * m, 0.0), &thin));
                out.push(line(c, c + Vector2::new(0.0, dy * m), &thin));
            }
        }
        if !f.labelled || zh < 1 || zv < 1 {
            // Centring marks at the middle of each side.
            let mid = f.frame_lo.midpoint(f.frame_hi);
            let (w, h) = s.paper_mm;
            out.push(line(
                Point2::new(mid.x, 0.0),
                Point2::new(mid.x, f.frame_lo.y),
                &thin,
            ));
            out.push(line(
                Point2::new(mid.x, f.frame_hi.y),
                Point2::new(mid.x, h),
                &thin,
            ));
            out.push(line(
                Point2::new(0.0, mid.y),
                Point2::new(f.frame_lo.x, mid.y),
                &thin,
            ));
            out.push(line(
                Point2::new(f.frame_hi.x, mid.y),
                Point2::new(w, mid.y),
                &thin,
            ));
            return Ok(());
        }
        let step_x = (f.zones_hi.x - f.zones_lo.x) / f64::from(zh);
        for i in 0..zh {
            let x0 = f.zones_lo.x + step_x * f64::from(i);
            if i > 0 {
                out.push(line(
                    Point2::new(x0, f.outer_lo.y),
                    Point2::new(x0, f.frame_lo.y),
                    &thin,
                ));
                out.push(line(
                    Point2::new(x0, f.frame_hi.y),
                    Point2::new(x0, f.outer_hi.y),
                    &thin,
                ));
            }
            let number = if f.numbers_from_right { zh - i } else { i + 1 };
            let cx = x0 + step_x / 2.0;
            for cy in [
                (f.outer_lo.y + f.frame_lo.y) / 2.0,
                (f.frame_hi.y + f.outer_hi.y) / 2.0,
            ] {
                out.push(p.text(
                    Point2::new(cx, cy - th / 2.0),
                    th,
                    0.0,
                    number.to_string(),
                    b.color,
                    TextAnchor::Center,
                ));
            }
        }
        let step_y = (f.zones_hi.y - f.zones_lo.y) / f64::from(zv);
        for i in 0..zv {
            let y0 = f.zones_lo.y + step_y * f64::from(i);
            if i > 0 {
                out.push(line(
                    Point2::new(f.outer_lo.x, y0),
                    Point2::new(f.frame_lo.x, y0),
                    &thin,
                ));
                out.push(line(
                    Point2::new(f.frame_hi.x, y0),
                    Point2::new(f.outer_hi.x, y0),
                    &thin,
                ));
            }
            let row = if f.letters_from_bottom { i } else { zv - 1 - i };
            let cy = y0 + step_y / 2.0 - th / 2.0;
            for cx in [
                (f.outer_lo.x + f.frame_lo.x) / 2.0,
                (f.frame_hi.x + f.outer_hi.x) / 2.0,
            ] {
                out.push(p.text(
                    Point2::new(cx, cy),
                    th,
                    0.0,
                    zone_letter(row),
                    b.color,
                    TextAnchor::Center,
                ));
            }
        }
        Ok(())
    }

    /// The border frame of a sheet.
    pub fn sheet_frame(&self, sheet: SheetId) -> DrawingResult<SheetFrame> {
        let s = self.sheet(sheet)?;
        Ok(sheet_frame(
            self.standard(),
            s.size,
            s.orientation,
            s.paper_mm,
        ))
    }

    /// The zone (letter and number, e.g. `C4`) a paper point lies in, `None` outside the
    /// zone rectangle or on a sheet without zone labels.
    pub fn zone_at(&self, sheet: SheetId, p: Point2) -> DrawingResult<Option<String>> {
        let s = self.sheet(sheet)?;
        let f = self.sheet_frame(sheet)?;
        let (zh, zv) = s.zones;
        if !f.labelled
            || zh < 1
            || zv < 1
            || p.x < f.zones_lo.x
            || p.x > f.zones_hi.x
            || p.y < f.zones_lo.y
            || p.y > f.zones_hi.y
        {
            return Ok(None);
        }
        let fx = (p.x - f.zones_lo.x) / (f.zones_hi.x - f.zones_lo.x);
        let fy = (p.y - f.zones_lo.y) / (f.zones_hi.y - f.zones_lo.y);
        let col = ((fx * f64::from(zh)) as i32).min(zh - 1);
        let rowb = ((fy * f64::from(zv)) as i32).min(zv - 1);
        let number = if f.numbers_from_right {
            zh - col
        } else {
            col + 1
        };
        let row = if f.letters_from_bottom {
            rowb
        } else {
            zv - 1 - rowb
        };
        Ok(Some(format!("{}{number}", zone_letter(row))))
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
        let out = pic.layer(layers::title_block(self.standard()));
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
        let hidden_narrow = p.stroke(&vs.hidden_line_narrow);
        let tangent = p.stroke(&vs.tangent_edge);
        let center = p.stroke(&vs.center_line_and_mark);
        let th = p.text_height();
        // shaded images go on the Visible layer, so it comes before every other view layer:
        // a later view's hidden and tangent lines are then drawn over its image
        if s.content.views.iter().any(|v| {
            v.shade.is_some()
                && matches!(
                    self.effective_style_of(v),
                    crate::enums::DrawingViewStyleTypes::ShadedVisibleEdges
                        | crate::enums::DrawingViewStyleTypes::ShadedAndHiddenEdges
                )
        }) {
            pic.layer(layers::VISIBLE);
        }
        for v in &s.content.views {
            let breaks = v.break_mapper();
            let style = self.effective_style_of(v);
            let shows_hidden = style.shows_hidden();
            // a shaded view's image lies under its lines
            if matches!(
                style,
                crate::enums::DrawingViewStyleTypes::ShadedVisibleEdges
                    | crate::enums::DrawingViewStyleTypes::ShadedAndHiddenEdges
            ) && let Some(image) = &v.shade
            {
                // cut and moved with the view's breaks, as its lines are
                for (name, piece) in image.pieces(v) {
                    pic.layer(layers::VISIBLE).push(Primitive::Image {
                        data: piece.data,
                        origin: piece.origin,
                        u: piece.u,
                        v: piece.v,
                        name,
                        source: std::path::PathBuf::new(),
                        generated: true,
                    });
                }
            }
            for c in &v.curves {
                if !c.visible && !shows_hidden {
                    continue;
                }
                let (layer, stroke) = match (c.visible, c.tangent) {
                    (false, false) => (layers::HIDDEN, &hidden),
                    (false, true) => (layers::HIDDEN_NARROW, &hidden_narrow),
                    (true, true) => (layers::VISIBLE_NARROW, &tangent),
                    (true, false) => (layers::VISIBLE, &visible),
                };
                let out = pic.layer(layer);
                for geometry in drawn_pieces(&c.geometry, &breaks) {
                    out.push(Primitive::Shape {
                        geometry,
                        stroke: stroke.clone(),
                    });
                }
            }
            let out = pic.layer(layers::SMART_CENTERS);
            for (a, b) in &v.axis_lines {
                out.push(line(breaks.map(*a), breaks.map(*b), &center));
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
                let out = pic.layer(layers::VIEW_LABELS);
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
                let c = s
                    .content
                    .views
                    .iter()
                    .find(|v| v.id == m.curve.view)
                    .map_or(m.center, |v| v.break_map(m.center));
                crate::center_mark::mark_lines(c, m.radius, extension)
                    .into_iter()
                    .map(|(a, b)| line(a, b, &solid))
                    .collect::<Vec<_>>()
            })
            .collect();
        pic.layer(layers::SMART_CENTERS).extend(out_marks);
        Ok(())
    }
}

/// The pieces of one placed curve of a view as the sheet draws them: its break windows cut
/// out and each remaining piece moved to its drawn place. Every piece lies between two
/// windows, so it moves as a whole by the shift at a point on it (never at a centre that
/// may lie in a window). Picking and highlighting use the same pieces, so what is picked
/// is what is drawn.
#[must_use]
pub fn drawn_pieces(g: &ViewGeometry, map: &crate::view::BreakMap) -> Vec<ViewGeometry> {
    if map.is_empty() {
        return vec![g.clone()];
    }
    apply_breaks(g, map)
        .into_iter()
        .map(|piece| match piece.point_at(0.5) {
            Some(on) => piece.translated(map.map(on) - on),
            None => piece,
        })
        .collect()
}

/// Removes the break windows of a view from one placed curve. Windows run along the view's
/// break axis. Lines and chains are cut exactly where their segments cross a window edge;
/// arcs, circles and ellipses are cut in their own parameter where they meet a window edge,
/// so what is kept of them stays round.
pub(crate) fn apply_breaks(g: &ViewGeometry, map: &crate::view::BreakMap) -> Vec<ViewGeometry> {
    if map.windows.is_empty() {
        return vec![g.clone()];
    }
    match g {
        ViewGeometry::Arc { .. } | ViewGeometry::Circle { .. } | ViewGeometry::Ellipse { .. } => {
            cut_conic(g, map)
        }
        ViewGeometry::Spline { fit: Some(fit), .. } => {
            // each kept piece of a spline carries the matching piece of its fitted shape:
            // the fitted shape is cut by the same windows, and a piece of it belongs to the
            // spline piece whose two ends it shares
            let pieces = cut_chain(g, map);
            // untouched by every window: the spline and its whole fit as they are
            if pieces.len() == 1 && pieces[0] == *g {
                return pieces;
            }
            let fits = apply_breaks(fit, map);
            pieces
                .into_iter()
                .map(|piece| match piece {
                    ViewGeometry::Spline {
                        points,
                        center,
                        fit: _,
                        nurbs,
                    } => {
                        let fit = matching_piece(&points, &fits).map(Box::new);
                        ViewGeometry::Spline {
                            points,
                            center,
                            fit,
                            nurbs,
                        }
                    }
                    other => other,
                })
                .collect()
        }
        _ => cut_chain(g, map),
    }
}

/// The piece of a cut fitted shape whose two ends are the ends of a kept spline piece, in
/// either direction (the cut spline and its fit meet the same window edges at the same
/// points, up to the spline's sampling).
fn matching_piece(points: &[Point2], fits: &[ViewGeometry]) -> Option<ViewGeometry> {
    let (first, last) = (*points.first()?, *points.last()?);
    let span = first.distance_to(last).max(
        points
            .iter()
            .map(|p| p.distance_to(first))
            .fold(0.0, f64::max),
    );
    let tol = (span * 1e-3).max(1e-9);
    fits.iter()
        .find(|f| {
            let ends = f.start_point().zip(f.end_point());
            ends.is_some_and(|(a, b)| {
                (a.distance_to(first) <= tol && b.distance_to(last) <= tol)
                    || (a.distance_to(last) <= tol && b.distance_to(first) <= tol)
            })
        })
        .cloned()
}

/// The parts of an arc, circle or ellipse outside every window, as arcs or elliptical arcs.
fn cut_conic(g: &ViewGeometry, map: &crate::view::BreakMap) -> Vec<ViewGeometry> {
    use std::f64::consts::TAU;
    // the shape is centre + a cos t + b sin t for t in start..end
    let (center, a, b, start, end) = match g {
        ViewGeometry::Arc {
            center,
            radius,
            start_angle,
            end_angle,
        } => (
            *center,
            Vector2::new(*radius, 0.0),
            Vector2::new(0.0, *radius),
            *start_angle,
            *end_angle,
        ),
        ViewGeometry::Circle { center, radius } => (
            *center,
            Vector2::new(*radius, 0.0),
            Vector2::new(0.0, *radius),
            0.0,
            TAU,
        ),
        ViewGeometry::Ellipse {
            center,
            major,
            ratio,
            start,
            end,
        } => (
            *center,
            *major,
            Vector2::new(-major.y, major.x) * *ratio,
            *start,
            *end,
        ),
        _ => return cut_chain(g, map),
    };
    let along = |v: Vector2| if map.horizontal { v.x } else { v.y };
    let (c0, p, q) = (map.along(center), along(a), along(b));
    // the coordinate along the axis: c0 + p cos t + q sin t = c0 + r cos(t - phi)
    let (r, phi) = (p.hypot(q), q.atan2(p));
    let coord = |t: f64| c0 + p * t.cos() + q * t.sin();
    let mut ts = vec![start, end];
    if r > 0.0 {
        for x in map.windows.iter().flat_map(|(w0, w1)| [*w0, *w1]) {
            let k = (x - c0) / r;
            if k.abs() > 1.0 {
                continue;
            }
            let d = k.acos();
            for base in [phi + d, phi - d] {
                // every turn of `base` strictly inside start..end
                let mut t = base + ((start - base) / TAU).ceil() * TAU;
                while t < end {
                    if t > start {
                        ts.push(t);
                    }
                    t += TAU;
                }
            }
        }
    }
    ts.sort_by(f64::total_cmp);
    ts.dedup();
    let inside = |x: f64| map.windows.iter().any(|(w0, w1)| x > *w0 && x < *w1);
    // the kept parameter spans, neighbours joined
    let mut kept: Vec<(f64, f64)> = Vec::new();
    let mut joined = false;
    let mut dropped = false;
    for w in ts.windows(2) {
        let (t0, t1) = (w[0], w[1]);
        if inside(coord(0.5 * (t0 + t1))) {
            joined = false;
            dropped = true;
            continue;
        }
        match kept.last_mut() {
            Some(last) if joined => last.1 = t1,
            _ => kept.push((t0, t1)),
        }
        joined = true;
    }
    if !dropped {
        return vec![g.clone()];
    }
    // a closed shape kept across its seam is one piece
    let closed = end - start >= TAU - 1e-12;
    if closed && kept.len() >= 2 {
        let starts_kept = !inside(coord(start + (ts[1] - start) * 0.5));
        let ends_kept = !inside(coord(end - (end - ts[ts.len() - 2]) * 0.5));
        if starts_kept && ends_kept {
            let first = kept.remove(0);
            if let Some(last) = kept.last_mut() {
                last.1 = first.1 + TAU;
            }
        }
    }
    kept.into_iter()
        .map(|(t0, t1)| match g {
            ViewGeometry::Ellipse { major, ratio, .. } => ViewGeometry::Ellipse {
                center,
                major: *major,
                ratio: *ratio,
                start: t0,
                end: t1,
            },
            _ => ViewGeometry::Arc {
                center,
                radius: a.x,
                start_angle: t0,
                end_angle: t1,
            },
        })
        .collect()
}

/// The parts of a line, spline or polyline outside every window: each segment between its
/// points is cut where it crosses a window edge.
fn cut_chain(g: &ViewGeometry, map: &crate::view::BreakMap) -> Vec<ViewGeometry> {
    if let ViewGeometry::Spline {
        points,
        center,
        nurbs: Some(n),
        ..
    } = g
        && let Some(pieces) = cut_spline(g, n, *center, points.len(), map)
    {
        return pieces;
    }
    let breaks = &map.windows;
    let inside = |t: f64| breaks.iter().any(|(a, b)| t > *a && t < *b);
    let mut cut = false;
    let points = match g {
        ViewGeometry::Line { start, end } => vec![*start, *end],
        other => other.samples(96),
    };
    let coord = |p: Point2| map.along(p);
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
                cut = true;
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
    // untouched by any window: the curve as it is (a shortened line is a new line)
    if !cut && runs.len() == 1 {
        return vec![g.clone()];
    }
    // what is kept of a spline stays a spline through its points (so an export that keeps
    // splines keeps it); of a line, a line; of a polyline, a polyline
    runs.into_iter()
        .map(|r| match g {
            ViewGeometry::Spline { center, .. } => ViewGeometry::Spline {
                points: r,
                center: *center,
                fit: None,
                nurbs: None,
            },
            _ if r.len() == 2 => ViewGeometry::Line {
                start: r[0],
                end: r[1],
            },
            _ => ViewGeometry::Polyline { points: r },
        })
        .collect()
}

/// A spline that carries its curve, cut by the break windows at the curve's own
/// crossings of the window edges (as the CAD clipper intersects the curve itself): the
/// parameter range is split at every crossing, a part whose middle lies inside a window is
/// dropped, and neighbouring kept parts join again (a curve that only touches an edge is
/// not split). Each kept part is drawn through points on itself, as many per parameter as
/// the whole curve had. `None` when the curve cannot be evaluated.
///
/// A curve whose parameter cannot tell its crossings apart (a span only a few
/// representable parameters long) is cut in its normalized form, the same shape in Bézier
/// spans of one unit each; its parts then carry that parameter.
fn cut_spline(
    g: &ViewGeometry,
    n: &crate::geometry2d::PlaneNurbs,
    center: Option<Point2>,
    drawn: usize,
    map: &crate::view::BreakMap,
) -> Option<Vec<ViewGeometry>> {
    // a periodic curve is cut in its ordinary (clamped) form; its parts are not periodic
    let ordinary = n.ordinary()?;
    let n = &*ordinary;
    let axis = usize::from(!map.horizontal);
    // every edge's crossings resolved on their own, and no two found at different places
    // (on different edges) sharing one parameter
    let mut resolved = true;
    let mut found: Vec<(f64, usize, f64, f64)> = Vec::new();
    for e in map.windows.iter().flat_map(|(a, b)| [*a, *b]) {
        let (roots, ok) = n.crossings_located(axis, e);
        resolved &= ok;
        found.extend(roots);
    }
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    // one place: the same interval, or the end of one span and the start of the next
    let same_place = |a: &(f64, usize, f64, f64), b: &(f64, usize, f64, f64)| {
        (a.1 == b.1 && a.2 <= b.3 && b.2 <= a.3)
            || (b.1 == a.1 + 1 && a.3 >= 1.0 && b.2 <= 0.0)
            || (a.1 == b.1 + 1 && b.3 >= 1.0 && a.2 <= 0.0)
    };
    #[allow(clippy::float_cmp)]
    let collided = found
        .windows(2)
        .any(|w| w[0].0 == w[1].0 && !same_place(&w[0], &w[1]));
    resolved &= !collided;
    match (!resolved).then(|| n.normalized()).flatten() {
        Some(bezier) => cut_spline_in(g, &bezier, center, drawn, map),
        None => cut_spline_in(g, n, center, drawn, map),
    }
}

fn cut_spline_in(
    g: &ViewGeometry,
    n: &crate::geometry2d::PlaneNurbs,
    center: Option<Point2>,
    drawn: usize,
    map: &crate::view::BreakMap,
) -> Option<Vec<ViewGeometry>> {
    let c = n.curve()?;
    let range = c.parameter_range();
    let (t0, t1) = (range.start, range.end);
    if t1.is_nan() || t0.is_nan() || t1 <= t0 {
        return None;
    }
    let axis = usize::from(!map.horizontal);
    let inside = |v: f64| map.windows.iter().any(|(a, b)| v > *a && v < *b);
    let at = |t: f64| {
        let q = c.eval_at(t, 0)[0];
        Point2::new(q[0], q[1])
    };
    let mut cuts = vec![t0, t1];
    for (a, b) in &map.windows {
        for e in [*a, *b] {
            cuts.extend(
                n.crossings(axis, e)
                    .into_iter()
                    .filter(|t| *t > t0 && *t < t1),
            );
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let mut kept: Vec<(f64, f64)> = Vec::new();
    let mut dropped = false;
    for w in cuts.windows(2) {
        let (lo, hi) = (w[0], w[1]);
        let middle = n.middle(lo, hi).unwrap_or_else(|| at(0.5 * (lo + hi)));
        if inside(map.along(middle)) {
            dropped = true;
            continue;
        }
        match kept.last_mut() {
            Some(last) if last.1 == lo => last.1 = hi,
            _ => kept.push((lo, hi)),
        }
    }
    if !dropped {
        return Some(vec![g.clone()]);
    }
    let per = drawn.saturating_sub(1).max(1) as f64 / (t1 - t0);
    Some(
        kept.into_iter()
            .filter_map(|(lo, hi)| {
                let part = n.piece(lo, hi)?;
                let segments = ((hi - lo) * per).ceil().max(1.0) as usize;
                let points = (0..=segments)
                    .map(|i| at(lo + (hi - lo) * i as f64 / segments as f64))
                    .collect();
                Some(ViewGeometry::Spline {
                    points,
                    center,
                    fit: None,
                    nurbs: Some(Box::new(part)),
                })
            })
            .collect(),
    )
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

    /// The highest point along the axis of every piece, sampled finely.
    fn reach(pieces: &[ViewGeometry], horizontal: bool) -> f64 {
        pieces
            .iter()
            .flat_map(|g| g.samples(20_000))
            .map(|p| if horizontal { p.x } else { p.y })
            .fold(f64::NEG_INFINITY, f64::max)
    }

    #[test]
    fn what_is_kept_of_a_cut_spline_stays_a_spline() {
        let points: Vec<Point2> = (0..=20)
            .map(|i| {
                let x = f64::from(i) * 5.0;
                Point2::new(x, (x / 15.0).sin() * 8.0)
            })
            .collect();
        let spline = ViewGeometry::Spline {
            points,
            center: None,
            fit: None,
            nurbs: None,
        };
        let pieces = apply_breaks(&spline, &across_x(vec![(32.0, 61.0)]));
        assert_eq!(pieces.len(), 2);
        for piece in &pieces {
            let ViewGeometry::Spline { points, center, .. } = piece else {
                panic!("{piece:?}");
            };
            assert!(center.is_none() && points.len() >= 2);
            assert!(
                points
                    .iter()
                    .all(|p| p.x <= 32.0 + 1e-9 || p.x >= 61.0 - 1e-9)
            );
        }
        // the DXF keeps them as splines when asked to
        let mut pic = SheetPicture {
            name: "S".into(),
            width: 100.0,
            height: 100.0,
            layers: Vec::new(),
        };
        let stroke = Stroke {
            width: 0.35,
            color: Color {
                r: 0,
                g: 0,
                b: 0,
                a: 255,
            },
            line_type: LineTypes::Continuous,
            dash_scale: 1.0,
        };
        for geometry in pieces {
            pic.layer(layers::VISIBLE).push(Primitive::Shape {
                geometry,
                stroke: stroke.clone(),
            });
        }
        let text = crate::dxf::write_dxf(
            &pic,
            &crate::dxf::DxfOptions {
                splines_as_splines: true,
                units: crate::dxf::DxfUnits::Millimeters,
                line_type_scale: 1.0,
            },
        )
        .replace("\r\n", "\n");
        assert_eq!(text.matches("\nSPLINE\n").count(), 2);
    }

    fn across_x(windows: Vec<(f64, f64)>) -> crate::view::BreakMap {
        crate::view::BreakMap {
            windows,
            gap: 6.0,
            horizontal: true,
        }
    }

    #[test]
    fn each_kept_piece_of_a_spline_is_cut_from_its_curve() {
        // a cubic arch from (0, 0) to (100, 0) through its curve, drawn by its points; a
        // window across x 40..60 cuts its top
        let n = crate::geometry2d::PlaneNurbs {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            control_points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(25.0, 50.0),
                Point2::new(75.0, 50.0),
                Point2::new(100.0, 0.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        let c = n.curve().unwrap();
        let points: Vec<Point2> = (0..=96)
            .map(|i| {
                let q = c.eval_at(f64::from(i) / 96.0, 0)[0];
                Point2::new(q[0], q[1])
            })
            .collect();
        let spline = ViewGeometry::Spline {
            points,
            center: None,
            fit: None,
            nurbs: Some(Box::new(n)),
        };
        let pieces = apply_breaks(&spline, &across_x(vec![(40.0, 60.0)]));
        assert_eq!(pieces.len(), 2);
        for piece in &pieces {
            let ViewGeometry::Spline {
                points,
                nurbs: Some(n),
                ..
            } = piece
            else {
                panic!("{piece:?}");
            };
            // the cut curve runs between the drawn piece's own ends (the piece is drawn
            // through points on the cut curve), meets the window edge exactly, and stays a
            // cubic
            let (s, e) = n.curve().unwrap().end_points();
            assert!(s.distance_to(points[0]) < 1e-9, "{s:?}");
            assert!(e.distance_to(*points.last().unwrap()) < 1e-9, "{e:?}");
            let on_edge = |p: Point2| (p.x - 40.0).abs() < 1e-9 || (p.x - 60.0).abs() < 1e-9;
            let at_end = |p: Point2| p.x.abs() < 1e-9 || (p.x - 100.0).abs() < 1e-9;
            assert!(
                (at_end(s) && on_edge(e)) || (on_edge(s) && at_end(e)),
                "{s:?} {e:?}"
            );
            assert_eq!(n.degree, 3);
        }
    }

    #[test]
    fn a_spline_kept_between_two_close_crossings_is_cut_at_both() {
        // x = 100 (t - 1/2)^2, y = 100 t: a window from x 0.0001 to 30 leaves the span
        // around the turning point, between y 49.9 and 50.1
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            control_points: vec![
                Point2::new(25.0, 0.0),
                Point2::new(-25.0, 50.0),
                Point2::new(25.0, 100.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        let points: Vec<Point2> = (0..=64)
            .map(|i| {
                let t = f64::from(i) / 64.0;
                Point2::new(100.0 * (t - 0.5) * (t - 0.5), 100.0 * t)
            })
            .collect();
        let spline = ViewGeometry::Spline {
            points,
            center: None,
            fit: None,
            nurbs: Some(Box::new(n)),
        };
        let pieces = apply_breaks(&spline, &across_x(vec![(0.0001, 30.0)]));
        let middle = pieces
            .iter()
            .find_map(|p| match p {
                ViewGeometry::Spline {
                    points,
                    nurbs: Some(n),
                    ..
                } if points.iter().all(|q| q.x < 0.0001 + 1e-9) => Some(n.clone()),
                _ => None,
            })
            .expect("the span around the turning point");
        let (s, e) = middle.curve().unwrap().end_points();
        let (lo, hi) = (s.y.min(e.y), s.y.max(e.y));
        assert!(
            (lo - 49.9).abs() < 1e-9 && (hi - 50.1).abs() < 1e-9,
            "{s:?} {e:?}"
        );
    }

    #[test]
    fn a_spline_crossing_a_window_between_its_drawn_points_is_still_cut() {
        // x = 100 (t - 65/128)^2, y = 100 t, drawn by 65 points: the nearest drawn point to
        // the turning point has x 0.0061, so every drawn segment stays outside a window
        // from x -10 to 0.004, yet the curve itself crosses it
        let c = 65.0 / 128.0;
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            control_points: vec![
                Point2::new(100.0 * c * c, 0.0),
                Point2::new(100.0 * c * c - 100.0 * c, 50.0),
                Point2::new(100.0 * (1.0 - c) * (1.0 - c), 100.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        let points: Vec<Point2> = (0..=64)
            .map(|i| {
                let t = f64::from(i) / 64.0;
                Point2::new(100.0 * (t - c) * (t - c), 100.0 * t)
            })
            .collect();
        assert!(points.iter().all(|q| q.x >= 0.006));
        let spline = ViewGeometry::Spline {
            points,
            center: None,
            fit: None,
            nurbs: Some(Box::new(n)),
        };
        let pieces = apply_breaks(&spline, &across_x(vec![(-10.0, 0.004)]));
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        let half = (0.004f64 / 100.0).sqrt();
        let mut cut_ends: Vec<f64> = Vec::new();
        for piece in &pieces {
            let ViewGeometry::Spline {
                points,
                nurbs: Some(n),
                ..
            } = piece
            else {
                panic!("{piece:?}");
            };
            let (s, e) = n.curve().unwrap().end_points();
            assert!(s.distance_to(points[0]) < 1e-9);
            assert!(e.distance_to(*points.last().unwrap()) < 1e-9);
            for p in [s, e] {
                if (p.x - 0.004).abs() < 1e-9 {
                    cut_ends.push(p.y);
                }
            }
        }
        cut_ends.sort_by(f64::total_cmp);
        assert_eq!(cut_ends.len(), 2, "{cut_ends:?}");
        assert!(
            (cut_ends[0] - 100.0 * (c - half)).abs() < 1e-9,
            "{cut_ends:?}"
        );
        assert!(
            (cut_ends[1] - 100.0 * (c + half)).abs() < 1e-9,
            "{cut_ends:?}"
        );
    }

    #[test]
    fn a_spline_span_lying_on_a_window_edge_is_cut_without_endless_search() {
        // a degree-1 spline through (0, 0), (0, 10), (20, 20): its first span lies on the
        // edge x = 0 of a window from x 0 to 10, which the second span crosses
        let n = crate::geometry2d::PlaneNurbs {
            degree: 1,
            knots: vec![0.0, 0.0, 0.5, 1.0, 1.0],
            control_points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(0.0, 10.0),
                Point2::new(20.0, 20.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        let crossings = n.crossings(0, 0.0);
        assert!(crossings.len() <= 4, "{crossings:?}");
        assert!(crossings.iter().any(|t| t.abs() < 1e-12));
        assert!(crossings.iter().any(|t| (t - 0.5).abs() < 1e-12));
        let spline = ViewGeometry::Spline {
            points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(0.0, 10.0),
                Point2::new(20.0, 20.0),
            ],
            center: None,
            fit: None,
            nurbs: Some(Box::new(n)),
        };
        let pieces = apply_breaks(&spline, &across_x(vec![(0.0, 10.0)]));
        // the span on the edge is kept; the second span is kept from x = 10 on
        let ends: Vec<(Point2, Point2)> = pieces
            .iter()
            .map(|p| match p {
                ViewGeometry::Spline { nurbs: Some(n), .. } => n.curve().unwrap().end_points(),
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(ends.len(), 2, "{ends:?}");
        assert!(ends[0].0.distance_to(Point2::new(0.0, 0.0)) < 1e-9);
        assert!(ends[0].1.distance_to(Point2::new(0.0, 10.0)) < 1e-9);
        assert!(ends[1].0.distance_to(Point2::new(10.0, 15.0)) < 1e-9);
        assert!(ends[1].1.distance_to(Point2::new(20.0, 20.0)) < 1e-9);
    }

    #[test]
    fn each_kept_piece_of_a_fitted_spline_keeps_its_piece_of_the_fit() {
        // a half circle of radius 10 about (50, 0) through its points, fitted as its arc;
        // a window across x 47..53 cuts its top
        let center = Point2::new(50.0, 0.0);
        let points: Vec<Point2> = (0..=64)
            .map(|i| {
                let a = std::f64::consts::PI * f64::from(i) / 64.0;
                Point2::new(center.x + 10.0 * a.cos(), 10.0 * a.sin())
            })
            .collect();
        let arc = ViewGeometry::Arc {
            center,
            radius: 10.0,
            start_angle: 0.0,
            end_angle: std::f64::consts::PI,
        };
        let spline = ViewGeometry::Spline {
            points,
            center: None,
            fit: Some(Box::new(arc.clone())),
            nurbs: None,
        };
        // untouched: the whole fit stays
        let whole = apply_breaks(&spline, &across_x(vec![(70.0, 80.0)]));
        assert_eq!(whole, vec![spline.clone()]);
        let pieces = apply_breaks(&spline, &across_x(vec![(47.0, 53.0)]));
        assert_eq!(pieces.len(), 2);
        for piece in &pieces {
            let ViewGeometry::Spline {
                points,
                fit: Some(fit),
                ..
            } = piece
            else {
                panic!("{piece:?}");
            };
            let ViewGeometry::Arc {
                radius,
                start_angle,
                end_angle,
                ..
            } = **fit
            else {
                panic!("{fit:?}");
            };
            assert!((radius - 10.0).abs() < 1e-12);
            // the fit piece runs between the spline piece's own ends
            let (a, b) = (fit.start_point().unwrap(), fit.end_point().unwrap());
            let (first, last) = (points[0], *points.last().unwrap());
            let near = |p: Point2, q: Point2| p.distance_to(q) < 1e-2;
            assert!((near(a, first) && near(b, last)) || (near(a, last) && near(b, first)));
            assert!(end_angle > start_angle);
        }
    }

    #[test]
    fn an_arc_beyond_a_cut_moves_with_its_own_points_not_its_centre() {
        // the sweep lies at x 288.633..290, right of the cut; its centre (200) is inside it
        let arc = ViewGeometry::Arc {
            center: Point2::new(200.0, 0.0),
            radius: 90.0,
            start_angle: (-10f64).to_radians(),
            end_angle: 10f64.to_radians(),
        };
        let pieces = drawn_pieces(&arc, &across_x(vec![(120.0, 280.0)]));
        assert_eq!(pieces.len(), 1);
        assert!(matches!(pieces[0], ViewGeometry::Arc { .. }));
        let (lo, hi) = pieces[0].extent().unwrap();
        assert!((lo.x - (200.0 + 90.0 * 10f64.to_radians().cos() - 154.0)).abs() < 1e-9);
        assert!((hi.x - 136.0).abs() < 1e-9, "{hi:?}");
    }

    #[test]
    fn what_is_kept_of_a_cut_circle_or_ellipse_stays_round() {
        let circle = ViewGeometry::Circle {
            center: Point2::ORIGIN,
            radius: 100.0,
        };
        let map = across_x(vec![(-10.0, 10.0)]);
        let pieces = apply_breaks(&circle, &map);
        assert_eq!(pieces.len(), 2);
        for piece in &pieces {
            assert!(matches!(piece, ViewGeometry::Arc { radius, .. } if *radius == 100.0));
            for p in piece.samples(500) {
                assert!((p.x.hypot(p.y) - 100.0).abs() < 1e-9);
                assert!(p.x <= -10.0 + 1e-9 || p.x >= 10.0 - 1e-9, "{p:?}");
            }
        }
        // cut away from its seam: one arc across the seam
        let pieces = apply_breaks(&circle, &across_x(vec![(-200.0, -90.0)]));
        assert_eq!(pieces.len(), 1);
        let ViewGeometry::Arc {
            start_angle,
            end_angle,
            ..
        } = pieces[0]
        else {
            panic!("{pieces:?}");
        };
        let d = 0.9f64.acos();
        assert!((start_angle - (std::f64::consts::PI + d)).abs() < 1e-12);
        assert!((end_angle - (3.0 * std::f64::consts::PI - d)).abs() < 1e-12);
        let ellipse = ViewGeometry::Ellipse {
            center: Point2::ORIGIN,
            major: Vector2::new(80.0, 30.0),
            ratio: 0.4,
            start: 0.0,
            end: std::f64::consts::TAU,
        };
        let pieces = apply_breaks(&ellipse, &map);
        assert_eq!(pieces.len(), 2);
        for piece in &pieces {
            assert!(matches!(piece, ViewGeometry::Ellipse { ratio, .. } if *ratio == 0.4));
            for p in piece.samples(500) {
                assert!(p.x <= -10.0 + 1e-9 || p.x >= 10.0 - 1e-9, "{p:?}");
            }
        }
    }

    #[test]
    fn a_curve_whose_peak_lies_between_samples_is_still_cut() {
        // radius 10 from 10 to 190 degrees: the top (10 mm) lies between even samples
        let arc = ViewGeometry::Arc {
            center: Point2::ORIGIN,
            radius: 10.0,
            start_angle: 10f64.to_radians(),
            end_angle: 190f64.to_radians(),
        };
        let map = crate::view::BreakMap {
            windows: vec![(9.9998, 20.0)],
            gap: 6.0,
            horizontal: false,
        };
        let pieces = apply_breaks(&arc, &map);
        assert!(!pieces.contains(&arc));
        assert!(reach(&pieces, false) <= 9.9998 + 1e-12);
        // a turned ellipse across X, cut just below its true extreme
        let ellipse = ViewGeometry::Ellipse {
            center: Point2::ORIGIN,
            major: Vector2::new(8.0, 6.0),
            ratio: 0.3,
            start: -1.0,
            end: 2.0,
        };
        // x = 8 cos t - 1.8 sin t peaks at sqrt(64 + 3.24), near t = -0.2213: between the
        // even samples -0.25 and -0.21875
        let top = (64.0f64 + 3.24).sqrt();
        let map = crate::view::BreakMap {
            windows: vec![(top - 1e-6, top + 5.0)],
            gap: 6.0,
            horizontal: true,
        };
        let pieces = apply_breaks(&ellipse, &map);
        assert!(!pieces.contains(&ellipse));
        assert!(reach(&pieces, true) <= top - 1e-6 + 1e-12);
    }

    /// A spline carrying its curve, drawn through `n` points on it.
    fn carried(nurbs: crate::geometry2d::PlaneNurbs, n: usize) -> ViewGeometry {
        let c = nurbs.curve().unwrap();
        let r = c.parameter_range();
        let points = (0..=n)
            .map(|i| {
                let q = c.eval_at(r.start + (r.end - r.start) * i as f64 / n as f64, 0)[0];
                Point2::new(q[0], q[1])
            })
            .collect();
        ViewGeometry::Spline {
            points,
            center: None,
            fit: None,
            nurbs: Some(Box::new(nurbs)),
        }
    }

    #[test]
    fn a_crossing_after_many_spans_on_a_window_edge_is_still_cut() {
        // 2,048 unit spans along x = 0 (on the window's edge), then 0 -> -1 -> +1: the last
        // half-span lies inside the window and must go
        let mut control_points: Vec<Point2> =
            (0..=2048).map(|i| Point2::new(0.0, f64::from(i))).collect();
        control_points.push(Point2::new(-1.0, 2049.0));
        control_points.push(Point2::new(1.0, 2050.0));
        let mut knots = vec![0.0];
        knots.extend((0..=2050).map(f64::from));
        knots.push(2050.0);
        let n = crate::geometry2d::PlaneNurbs {
            degree: 1,
            knots,
            control_points,
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        let spline = carried(n, 4100);
        let map = crate::view::BreakMap {
            windows: vec![(0.0, 10.0)],
            gap: 6.0,
            horizontal: true,
        };
        let pieces = apply_breaks(&spline, &map);
        assert!(!pieces.contains(&spline));
        assert!(reach(&pieces, true) <= 1e-9, "{}", reach(&pieces, true));
        for g in &pieces {
            let ViewGeometry::Spline { nurbs: Some(n), .. } = g else {
                panic!("a spline piece: {g:?}");
            };
            assert!(n.control_points.iter().all(|q| q.x <= 1e-9));
        }
    }

    #[test]
    fn a_cut_near_the_end_of_a_short_domain_moves_the_exported_curve() {
        // the domain is 1e-6 long; the window cuts at x = 0.05, parameter 5e-10 from the start
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 1e-6, 1e-6, 1e-6],
            control_points: vec![
                Point2::ORIGIN,
                Point2::new(50.0, 50.0),
                Point2::new(100.0, 0.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        let spline = carried(n, 64);
        let map = crate::view::BreakMap {
            windows: vec![(-1.0, 0.05)],
            gap: 6.0,
            horizontal: true,
        };
        let pieces = apply_breaks(&spline, &map);
        assert_eq!(pieces.len(), 1);
        let ViewGeometry::Spline {
            points,
            nurbs: Some(n),
            ..
        } = &pieces[0]
        else {
            panic!("a spline piece");
        };
        // the exported curve starts where the drawn piece does, on the window's edge
        let first = n.control_points[0];
        assert!((first.x - 0.05).abs() < 1e-6, "{first:?}");
        assert!(
            first.distance_to(points[0]) < 1e-9,
            "{first:?} {:?}",
            points[0]
        );
        assert!(n.knots[0] > 0.0 && n.knots[0] < 1e-9, "{:?}", n.knots);
    }

    #[test]
    fn a_cut_a_hair_into_a_short_first_span_moves_the_exported_curve() {
        // the first span is 2^-20 long; the window's edge cuts it about 2^-31 from the start,
        // within 1e-9 of the start but 0.0488 mm along the curve
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 2f64.powi(-20), 2f64.powi(-20), 1.0, 1.0, 1.0],
            control_points: vec![
                Point2::ORIGIN,
                Point2::new(50.0, 50.0),
                Point2::new(100.0, 0.0),
                Point2::new(150.0, -50.0),
                Point2::new(200.0, 0.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        let spline = carried(n, 256);
        let map = crate::view::BreakMap {
            windows: vec![(-50.0, 0.048_828_125)],
            gap: 6.0,
            horizontal: true,
        };
        let pieces = apply_breaks(&spline, &map);
        assert_eq!(pieces.len(), 1);
        let ViewGeometry::Spline {
            points,
            nurbs: Some(n),
            ..
        } = &pieces[0]
        else {
            panic!("a spline piece");
        };
        let first = n.control_points[0];
        assert!((first.x - 0.048_828_125).abs() < 1e-6, "{first:?}");
        assert!(
            first.distance_to(points[0]) < 1e-9,
            "{first:?} {:?}",
            points[0]
        );
        // the rest of the curve is unchanged
        assert_eq!(*n.control_points.last().unwrap(), Point2::new(200.0, 0.0));
        assert_eq!(*n.knots.last().unwrap(), 1.0);
    }

    #[test]
    fn crossings_close_in_parameter_on_a_far_domain_stay_apart() {
        // domain [2^28, 2^28 + 2^-10]: the two crossings of x = 1 are 2^-12 apart in the
        // parameter and 25 mm apart on the sheet
        let m = 2f64.powi(28);
        let e = m + 2f64.powi(-10);
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![m, m, m, e, e, e],
            control_points: vec![
                Point2::new(4.0, 0.0),
                Point2::new(-12.0, 50.0),
                Point2::new(36.0, 100.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        assert_eq!(n.crossings(0, 1.0).len(), 2);
        let spline = carried(n, 256);
        let map = crate::view::BreakMap {
            windows: vec![(-50.0, 1.0)],
            gap: 6.0,
            horizontal: true,
        };
        let pieces = apply_breaks(&spline, &map);
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        let low = pieces
            .iter()
            .flat_map(|g| g.samples(20_000))
            .map(|q| q.x)
            .fold(f64::INFINITY, f64::min);
        assert!(low >= 1.0 - 1e-6, "{low}");
    }

    #[test]
    fn crossings_on_a_huge_domain_are_not_merged_by_its_size() {
        // the domain runs to 2^40, but the crossings of x = 1 lie at 0.125 and 0.375 in the
        // first span, 25 mm apart on the sheet
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![
                0.0,
                0.0,
                0.0,
                1.0,
                1.0,
                2f64.powi(40),
                2f64.powi(40),
                2f64.powi(40),
            ],
            control_points: vec![
                Point2::new(4.0, 0.0),
                Point2::new(-12.0, 50.0),
                Point2::new(36.0, 100.0),
                Point2::new(52.0, 150.0),
                Point2::new(68.0, 200.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        let xs = n.crossings(0, 1.0);
        assert_eq!(xs.len(), 2, "{xs:?}");
        assert!(
            (xs[0] - 0.125).abs() < 1e-12 && (xs[1] - 0.375).abs() < 1e-12,
            "{xs:?}"
        );
        let spline = carried(n, 4096);
        let map = crate::view::BreakMap {
            windows: vec![(-50.0, 1.0)],
            gap: 6.0,
            horizontal: true,
        };
        let pieces = apply_breaks(&spline, &map);
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        let low = pieces
            .iter()
            .flat_map(|g| g.samples(20_000))
            .map(|q| q.x)
            .fold(f64::INFINITY, f64::min);
        assert!(low >= 1.0 - 1e-6, "{low}");
    }

    #[test]
    fn a_part_only_a_few_parameters_long_is_kept_whole() {
        // domain [2^28, 2^28 + 2^-21]: eight representable steps; the crossings of x = 1
        // lie exactly one and three steps from the start. The part before the first, from
        // y = 0 to 12.5 mm, is outside the break and stays.
        let m = 2f64.powi(28);
        let step = 2f64.powi(-24);
        let e = m + 8.0 * step;
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![m, m, m, e, e, e],
            control_points: vec![
                Point2::new(4.0, 0.0),
                Point2::new(-12.0, 50.0),
                Point2::new(36.0, 100.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        assert_eq!(n.crossings(0, 1.0), vec![m + step, m + 3.0 * step]);
        // the middle of the part between them lies inside the break, of the first outside
        assert!(n.middle(m, m + step).unwrap().x > 1.0);
        assert!(n.middle(m + step, m + 3.0 * step).unwrap().x < 1.0);
        let spline = carried(n.clone(), 256);
        let map = crate::view::BreakMap {
            windows: vec![(-50.0, 1.0)],
            gap: 6.0,
            horizontal: true,
        };
        let pieces = apply_breaks(&spline, &map);
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        let ends: Vec<(f64, f64)> = pieces
            .iter()
            .map(|g| match g {
                ViewGeometry::Spline { nurbs: Some(c), .. } => {
                    (c.knots[0], *c.knots.last().unwrap())
                }
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(ends, [(m, m + step), (m + 3.0 * step, e)]);
        // crossings one step apart (x - 1 = 32s^2 - 12s + 1, roots 1/8 and 1/4): the part
        // between them, whose parameter middle rounds onto a crossing, still goes
        let n = crate::geometry2d::PlaneNurbs {
            control_points: vec![
                Point2::new(2.0, 0.0),
                Point2::new(-4.0, 50.0),
                Point2::new(22.0, 100.0),
            ],
            ..n
        };
        assert_eq!(n.crossings(0, 1.0), vec![m + step, m + 2.0 * step]);
        let pieces = apply_breaks(&carried(n, 256), &map);
        let ends: Vec<(f64, f64)> = pieces
            .iter()
            .map(|g| match g {
                ViewGeometry::Spline { nurbs: Some(c), .. } => {
                    (c.knots[0], *c.knots.last().unwrap())
                }
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(ends, [(m, m + step), (m + 2.0 * step, e)]);
    }

    #[test]
    fn a_span_one_parameter_step_wide_is_cut_in_its_normalized_form() {
        // domain [2^28, 2^28 + 1 step]: the crossings of x = 1 at s = 1/8 and 3/8 both map
        // onto the start; the curve is cut in its normalized form instead
        let m = 2f64.powi(28);
        let e = m + 2f64.powi(-24);
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![m, m, m, e, e, e],
            control_points: vec![
                Point2::new(4.0, 0.0),
                Point2::new(-12.0, 50.0),
                Point2::new(36.0, 100.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        assert!(!n.crossings_resolved(0, 1.0).1);
        let norm = n.normalized().unwrap();
        assert_eq!(norm.knots, [0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
        let (xs, ok) = norm.crossings_resolved(0, 1.0);
        assert!(ok);
        assert!(
            xs.len() == 2 && (xs[0] - 0.125).abs() < 1e-12 && (xs[1] - 0.375).abs() < 1e-12,
            "{xs:?}"
        );
        let map = crate::view::BreakMap {
            windows: vec![(-50.0, 1.0)],
            gap: 6.0,
            horizontal: true,
        };
        let pieces = apply_breaks(&carried(n, 256), &map);
        let ends: Vec<(f64, f64)> = pieces
            .iter()
            .map(|g| match g {
                ViewGeometry::Spline { nurbs: Some(c), .. } => {
                    (c.knots[0], *c.knots.last().unwrap())
                }
                other => panic!("{other:?}"),
            })
            .collect();
        assert!(
            ends.len() == 2
                && ends[0].0 == 0.0
                && (ends[0].1 - 0.125).abs() < 1e-12
                && (ends[1].0 - 0.375).abs() < 1e-12
                && ends[1].1 == 1.0,
            "{ends:?}"
        );
        let low = pieces
            .iter()
            .flat_map(|g| g.samples(20_000))
            .map(|q| q.x)
            .fold(f64::INFINITY, f64::min);
        assert!(low >= 1.0 - 1e-6, "{low}");
    }

    #[test]
    fn a_one_step_span_after_a_long_one_keeps_its_cut() {
        // knots [-m,-m,-m,m,m,e,e,e] with e one step above m = 2^28: the last span crosses
        // x = 1 at s = 1/8 and 3/8, both of which its own parameter rounds onto m. Mapping
        // the whole domain onto [0, 1] would collapse that span; the Bézier form gives it a
        // unit of its own.
        let m = 2f64.powi(28);
        let e = m + 2f64.powi(-24);
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![-m, -m, -m, m, m, e, e, e],
            control_points: vec![
                Point2::new(52.0, -100.0),
                Point2::new(36.0, -50.0),
                Point2::new(4.0, 0.0),
                Point2::new(-12.0, 50.0),
                Point2::new(36.0, 100.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        assert!(!n.crossings_resolved(0, 1.0).1);
        let bezier = n.normalized().unwrap();
        assert_eq!(bezier.knots, [0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0]);
        let map = crate::view::BreakMap {
            windows: vec![(-50.0, 1.0)],
            gap: 6.0,
            horizontal: true,
        };
        let pieces = apply_breaks(&carried(n, 256), &map);
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        let low = pieces
            .iter()
            .flat_map(|g| g.samples(20_000))
            .map(|q| q.x)
            .fold(f64::INFINITY, f64::min);
        assert!(low >= 1.0 - 1e-6, "{low}");
    }

    #[test]
    fn two_window_edges_whose_crossings_share_a_parameter_still_cut() {
        // domain [m, m + 4 steps], m = 2^28: x = 100 s, so the edges x = 30 and x = 37 cross
        // at s = 0.30 and 0.37, both of which the curve's parameter rounds onto m + 1 step.
        // Each edge alone looks resolved; together they collide, and the curve is cut in its
        // Bézier form.
        let m = 2f64.powi(28);
        let e = m + 4.0 * 2f64.powi(-24);
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![m, m, m, e, e, e],
            control_points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(50.0, 50.0),
                Point2::new(100.0, 0.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        let (a, b) = (n.crossings(0, 30.0), n.crossings(0, 37.0));
        assert_eq!(a, b);
        let map = crate::view::BreakMap {
            windows: vec![(30.0, 37.0)],
            gap: 6.0,
            horizontal: true,
        };
        let pieces = apply_breaks(&carried(n, 256), &map);
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        let inside = pieces
            .iter()
            .flat_map(|g| g.samples(20_000))
            .any(|q| q.x > 30.0 + 1e-6 && q.x < 37.0 - 1e-6);
        assert!(!inside);
    }

    #[test]
    fn crossings_rounded_off_their_edges_still_cut_where_asked() {
        // the fixture above with the window x = 30..40: the crossings round onto m + 1 and
        // m + 2 steps, distinct, but at x = 25 and 50; cut there, 25..30 and 40..50 would go
        let m = 2f64.powi(28);
        let e = m + 4.0 * 2f64.powi(-24);
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![m, m, m, e, e, e],
            control_points: vec![
                Point2::new(0.0, 0.0),
                Point2::new(50.0, 50.0),
                Point2::new(100.0, 0.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        assert!(!n.crossings_resolved(0, 30.0).1);
        let map = crate::view::BreakMap {
            windows: vec![(30.0, 40.0)],
            gap: 6.0,
            horizontal: true,
        };
        let pieces = apply_breaks(&carried(n, 256), &map);
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        let xs: Vec<f64> = pieces
            .iter()
            .flat_map(|g| g.samples(20_000))
            .map(|q| q.x)
            .collect();
        assert!(!xs.iter().any(|x| *x > 30.0 + 1e-6 && *x < 40.0 - 1e-6));
        // what lies outside the break stays: points up to 30 and from 40
        assert!(xs.iter().any(|x| (*x - 30.0).abs() < 1e-6));
        assert!(xs.iter().any(|x| (*x - 40.0).abs() < 1e-6));
    }

    #[test]
    fn crossings_a_few_representable_steps_apart_stay_apart() {
        // domain [2^28, 2^28 + 2^-20]: sixteen representable parameters in all, the two
        // crossings of x = 1 four of them apart
        let m = 2f64.powi(28);
        let e = m + 2f64.powi(-20);
        let n = crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![m, m, m, e, e, e],
            control_points: vec![
                Point2::new(4.0, 0.0),
                Point2::new(-12.0, 50.0),
                Point2::new(36.0, 100.0),
            ],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        };
        assert_eq!(n.crossings(0, 1.0).len(), 2, "{:?}", n.crossings(0, 1.0));
    }

    #[test]
    fn empty_sheet_has_border_zones_and_title_block() {
        let d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let pic = d.render_sheet(d.active_sheet()).unwrap();
        assert_eq!((pic.width, pic.height), (420.0, 297.0));
        let border = &pic
            .layers
            .iter()
            .find(|l| l.name == layers::border(DrawingStandardTypes::Iso))
            .unwrap()
            .primitives;
        // Frame, 7 + 7 vertical ticks, 5 + 5 horizontal ticks, 16 + 12 labels.
        let shapes = border
            .iter()
            .filter(|p| matches!(p, Primitive::Shape { .. }))
            .count();
        assert_eq!(shapes, 1 + 14 + 10);
        let f = d.sheet_frame(d.active_sheet()).unwrap();
        assert_eq!(
            (f.frame_lo, f.frame_hi),
            (Point2::new(20.0, 10.0), Point2::new(410.0, 287.0))
        );
        // Zones split the band 5 mm outside the frame: 50 x 47.83 mm on A3 landscape.
        assert!(((f.zones_hi.x - f.zones_lo.x) / 8.0 - 50.0).abs() < 1e-9);
        assert!(((f.zones_hi.y - f.zones_lo.y) / 6.0 - 287.0 / 6.0).abs() < 1e-9);
        // ISO: 1 at the left, A at the top.
        let s = d.active_sheet();
        assert_eq!(
            d.zone_at(s, Point2::new(20.0, 280.0)).unwrap().as_deref(),
            Some("A1")
        );
        assert_eq!(
            d.zone_at(s, Point2::new(400.0, 12.0)).unwrap().as_deref(),
            Some("F8")
        );
        let tb = &pic
            .layers
            .iter()
            .find(|l| l.name == layers::title_block(DrawingStandardTypes::Iso))
            .unwrap()
            .primitives;
        assert!(
            tb.iter()
                .any(|p| matches!(p, Primitive::Text { text, .. } if text == "1/1"))
        );
        assert_eq!(zone_letter(0), "A");
        assert_eq!(zone_letter(8), "I");
        assert_eq!(zone_letter(26), "AA");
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
        let text = &pic.layers.iter().find(|l| l.name == layers::NOTES).unwrap();
        assert!(
            text.primitives
                .iter()
                .any(|p| matches!(p, Primitive::Text { text, .. } if text == "NOTE"))
        );
        let sketch = &pic.layers.iter().find(|l| l.name == "Sketch1").unwrap();
        assert!(matches!(
            sketch.primitives[0],
            Primitive::Shape {
                geometry: ViewGeometry::Circle { .. },
                ..
            }
        ));
    }

    #[test]
    fn asme_frames_use_the_size_margins_and_count_zones_from_the_bottom_right() {
        let mut d = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let s = d.active_sheet();
        // B: no zone labels, only centring marks.
        let f = d.sheet_frame(s).unwrap();
        assert!(!f.labelled);
        assert!(
            (f.frame_lo.x - 0.62 * 25.4).abs() < 1e-9 && (f.frame_lo.y - 0.38 * 25.4).abs() < 1e-9
        );
        assert_eq!(d.zone_at(s, Point2::new(10.0, 10.0)).unwrap(), None);
        d.set_sheet_size(s, SheetSizes::DAsme).unwrap();
        let f = d.sheet_frame(s).unwrap();
        assert!(f.labelled);
        assert!((f.frame_lo.x - 25.4).abs() < 1e-9 && (f.frame_lo.y - 12.7).abs() < 1e-9);
        let (w, _) = d.sheet(s).unwrap().paper_mm;
        assert_eq!(
            d.zone_at(s, Point2::new(w - 1.0, 1.0)).unwrap().as_deref(),
            Some("A1")
        );
        assert_eq!(
            d.zone_at(s, Point2::new(1.0, 1.0)).unwrap().as_deref(),
            Some("A8")
        );
        d.set_sheet_orientation(s, SheetOrientationTypes::Portrait)
            .unwrap();
        let f = d.sheet_frame(s).unwrap();
        assert!((f.frame_lo.x - 12.7).abs() < 1e-9 && (f.frame_lo.y - 25.4).abs() < 1e-9);
    }

    #[test]
    fn custom_frames_use_fixed_margins_and_divide_the_frame() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        let c = crate::drawing::CustomSheetSize::raw(420.0, 297.0, (4, 2));
        d.set_sheet_custom_size(s, &c).unwrap();
        assert_eq!(d.sheet(s).unwrap().sheet_size(), SheetSizes::Custom);
        let f = d.sheet_frame(s).unwrap();
        assert_eq!(
            (f.frame_lo, f.frame_hi),
            (Point2::new(20.0, 10.0), Point2::new(410.0, 287.0))
        );
        assert_eq!((f.zones_lo, f.zones_hi), (f.frame_lo, f.frame_hi));
        assert_eq!(f.outer_lo, Point2::new(15.0, 5.0));
        assert_eq!(f.corner_mark, 15.0);
        // Zones split the frame: 390 / 4 wide.
        assert_eq!(
            d.zone_at(s, Point2::new(20.0 + 97.0, 286.0))
                .unwrap()
                .as_deref(),
            Some("A1")
        );
        assert_eq!(
            d.zone_at(s, Point2::new(20.0 + 98.0, 286.0))
                .unwrap()
                .as_deref(),
            Some("A2")
        );
        let mut a = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let s = a.active_sheet();
        let c = crate::drawing::CustomSheetSize::raw(20.0, 10.0, (2, 2));
        a.set_sheet_custom_size(s, &c).unwrap();
        let f = a.sheet_frame(s).unwrap();
        assert!((f.frame_lo.x - 12.7).abs() < 1e-9 && (f.frame_lo.y - 12.7).abs() < 1e-9);
        assert!((f.frame_lo.x - f.outer_lo.x - 6.35).abs() < 1e-9);
        assert!(f.labelled && f.numbers_from_right);
        // The title block sits on the custom frame's inner bottom-right corner.
        let def = a.title_block_item(0).unwrap();
        let o = a.title_block_origin(s, def).unwrap();
        assert!((o.x + def.size_mm().0 - (20.0 * 25.4 - 12.7)).abs() < 1e-9);
        assert!((o.y - 12.7).abs() < 1e-9);
    }
}
