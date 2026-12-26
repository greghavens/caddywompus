//! A self-contained PDF writer for vector documents: pages of paths, text and images, with
//! optional-content layers and a bookmark per page.
//!
//! The writer is independent of drawings: any producer builds a [`PdfDocument`] page by page
//! through [`Canvas`] and calls [`PdfDocument::to_bytes`]. Coordinates are PDF points
//! (1/72 inch) with the origin at the lower-left page corner; [`mm`] converts millimetres.
//!
//! Text uses the standard Type 1 faces (Helvetica, Times, Courier and their bold/italic
//! variants) in WinAnsi encoding, so no font program is embedded; characters outside that
//! encoding are replaced (see [`win_ansi`]). Images are PNG (8 or 16 bits per channel, any
//! colour type, not interlaced; alpha becomes a soft mask) or baseline/progressive JPEG,
//! which is passed through unchanged.

use std::fmt::Write as _;

/// Points per millimetre.
pub const POINTS_PER_MM: f64 = 72.0 / 25.4;

/// Millimetres to points.
#[must_use]
pub fn mm(v: f64) -> f64 {
    v * POINTS_PER_MM
}

/// Errors of the PDF writer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PdfError {
    /// An image could not be decoded (the reason in our own words).
    Image(String),
    /// Compression failed.
    Compression,
    /// A page or layer index was out of range.
    BadIndex,
}

impl std::fmt::Display for PdfError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            PdfError::Image(why) => write!(f, "image not supported: {why}"),
            PdfError::Compression => f.write_str("stream compression failed"),
            PdfError::BadIndex => f.write_str("page or layer index out of range"),
        }
    }
}

impl std::error::Error for PdfError {}

/// The standard faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum StandardFont {
    /// Helvetica (metric-compatible with Arial).
    Helvetica,
    /// Helvetica bold.
    HelveticaBold,
    /// Helvetica oblique.
    HelveticaOblique,
    /// Helvetica bold oblique.
    HelveticaBoldOblique,
    /// Times roman.
    TimesRoman,
    /// Times bold.
    TimesBold,
    /// Times italic.
    TimesItalic,
    /// Times bold italic.
    TimesBoldItalic,
    /// Courier.
    Courier,
    /// Courier bold.
    CourierBold,
    /// Courier oblique.
    CourierOblique,
    /// Courier bold oblique.
    CourierBoldOblique,
}

impl StandardFont {
    /// The PostScript base font name.
    #[must_use]
    pub fn base_name(self) -> &'static str {
        match self {
            StandardFont::Helvetica => "Helvetica",
            StandardFont::HelveticaBold => "Helvetica-Bold",
            StandardFont::HelveticaOblique => "Helvetica-Oblique",
            StandardFont::HelveticaBoldOblique => "Helvetica-BoldOblique",
            StandardFont::TimesRoman => "Times-Roman",
            StandardFont::TimesBold => "Times-Bold",
            StandardFont::TimesItalic => "Times-Italic",
            StandardFont::TimesBoldItalic => "Times-BoldItalic",
            StandardFont::Courier => "Courier",
            StandardFont::CourierBold => "Courier-Bold",
            StandardFont::CourierOblique => "Courier-Oblique",
            StandardFont::CourierBoldOblique => "Courier-BoldOblique",
        }
    }

    /// The face closest to a font family name and style: serif families map to Times,
    /// monospaced ones to Courier, everything else to Helvetica.
    #[must_use]
    pub fn for_family(family: &str, bold: bool, italic: bool) -> Self {
        let f = family.to_ascii_lowercase();
        let serif = ["times", "serif", "georgia", "garamond", "cambria", "roman"]
            .iter()
            .any(|k| f.contains(k))
            && !f.contains("sans");
        let mono = ["courier", "mono", "consol", "typewriter"]
            .iter()
            .any(|k| f.contains(k));
        match (mono, serif, bold, italic) {
            (true, _, false, false) => StandardFont::Courier,
            (true, _, true, false) => StandardFont::CourierBold,
            (true, _, false, true) => StandardFont::CourierOblique,
            (true, _, true, true) => StandardFont::CourierBoldOblique,
            (false, true, false, false) => StandardFont::TimesRoman,
            (false, true, true, false) => StandardFont::TimesBold,
            (false, true, false, true) => StandardFont::TimesItalic,
            (false, true, true, true) => StandardFont::TimesBoldItalic,
            (false, false, false, false) => StandardFont::Helvetica,
            (false, false, true, false) => StandardFont::HelveticaBold,
            (false, false, false, true) => StandardFont::HelveticaOblique,
            (false, false, true, true) => StandardFont::HelveticaBoldOblique,
        }
    }

    /// Advance width of a WinAnsi code in 1/1000 em.
    #[must_use]
    pub fn char_width(self, code: u8) -> u16 {
        match self {
            StandardFont::Courier
            | StandardFont::CourierBold
            | StandardFont::CourierOblique
            | StandardFont::CourierBoldOblique => 600,
            StandardFont::Helvetica | StandardFont::HelveticaOblique => {
                ascii_width(&HELVETICA, code)
            }
            StandardFont::HelveticaBold | StandardFont::HelveticaBoldOblique => {
                ascii_width(&HELVETICA_BOLD, code)
            }
            StandardFont::TimesRoman | StandardFont::TimesItalic => ascii_width(&TIMES, code),
            StandardFont::TimesBold | StandardFont::TimesBoldItalic => {
                ascii_width(&TIMES_BOLD, code)
            }
        }
    }

    /// Width of a text in points at a font size.
    #[must_use]
    pub fn text_width(self, text: &str, size: f64) -> f64 {
        let units: u32 = win_ansi(text)
            .iter()
            .map(|c| u32::from(self.char_width(*c)))
            .sum();
        f64::from(units) * size / 1000.0
    }

    /// Cap height in 1/1000 em.
    #[must_use]
    pub fn cap_height(self) -> f64 {
        match self {
            StandardFont::Helvetica
            | StandardFont::HelveticaBold
            | StandardFont::HelveticaOblique
            | StandardFont::HelveticaBoldOblique => 718.0,
            StandardFont::TimesRoman
            | StandardFont::TimesBold
            | StandardFont::TimesItalic
            | StandardFont::TimesBoldItalic => 662.0,
            _ => 571.0,
        }
    }
}

/// Widths of codes 32..=126.
type AsciiWidths = [u16; 95];

const HELVETICA: AsciiWidths = [
    278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556,
    556, 556, 556, 556, 556, 556, 556, 278, 278, 584, 584, 584, 556, 1015, 667, 667, 722, 722, 667,
    611, 778, 722, 278, 500, 667, 556, 833, 722, 778, 667, 778, 722, 667, 611, 722, 667, 944, 667,
    667, 611, 278, 278, 278, 469, 556, 333, 556, 556, 500, 556, 556, 278, 556, 556, 222, 222, 500,
    222, 833, 556, 556, 556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334, 260, 334, 584,
];

const HELVETICA_BOLD: AsciiWidths = [
    278, 333, 474, 556, 556, 889, 722, 238, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556,
    556, 556, 556, 556, 556, 556, 556, 333, 333, 584, 584, 584, 611, 975, 722, 722, 722, 722, 667,
    611, 778, 722, 278, 556, 722, 611, 833, 722, 778, 667, 778, 722, 667, 611, 722, 667, 944, 667,
    667, 611, 333, 278, 333, 584, 556, 333, 556, 611, 556, 611, 556, 333, 611, 611, 278, 278, 556,
    278, 889, 611, 611, 611, 611, 389, 556, 333, 611, 556, 778, 556, 556, 500, 389, 280, 389, 584,
];

const TIMES: AsciiWidths = [
    250, 333, 408, 500, 500, 833, 778, 180, 333, 333, 500, 564, 250, 333, 250, 278, 500, 500, 500,
    500, 500, 500, 500, 500, 500, 500, 278, 278, 564, 564, 564, 444, 921, 722, 667, 667, 722, 611,
    556, 722, 722, 333, 389, 722, 611, 889, 722, 722, 556, 722, 667, 556, 611, 722, 722, 944, 722,
    722, 611, 333, 278, 333, 469, 500, 333, 444, 500, 444, 500, 444, 333, 500, 500, 278, 278, 500,
    278, 778, 500, 500, 500, 500, 333, 389, 278, 500, 500, 722, 500, 500, 444, 480, 200, 480, 541,
];

const TIMES_BOLD: AsciiWidths = [
    250, 333, 555, 500, 500, 1000, 833, 278, 333, 333, 500, 570, 250, 333, 250, 278, 500, 500, 500,
    500, 500, 500, 500, 500, 500, 500, 333, 333, 570, 570, 570, 500, 930, 722, 667, 722, 722, 667,
    611, 778, 778, 389, 500, 778, 667, 944, 722, 778, 611, 778, 722, 556, 667, 722, 722, 1000, 722,
    722, 667, 333, 278, 333, 581, 500, 333, 500, 556, 444, 556, 444, 333, 500, 556, 278, 333, 556,
    278, 833, 556, 500, 556, 556, 444, 389, 333, 556, 500, 722, 500, 500, 444, 394, 220, 394, 520,
];

fn ascii_width(table: &AsciiWidths, code: u8) -> u16 {
    match code {
        32..=126 => table[usize::from(code - 32)],
        // Letters with diacritics take the width of their base letter's typical value.
        0xB0 => 400,                                  // degree
        0xB1 => table[usize::from(b'+' - 32)],        // plus-minus
        0xD7 => table[usize::from(b'+' - 32)],        // multiplication
        0xD8 | 0xF8 => table[usize::from(b'O' - 32)], // slashed O
        _ => table[usize::from(b'n' - 32)],
    }
}

/// Encodes text in WinAnsi (Windows-1252). Characters outside the encoding are mapped to a
/// close look-alike where one exists (the diameter sign to a slashed O, the minus sign to a
/// hyphen) and otherwise to `?`.
#[must_use]
pub fn win_ansi(text: &str) -> Vec<u8> {
    text.chars()
        .map(|c| {
            let u = c as u32;
            match u {
                0x20..=0x7E | 0xA0..=0xFF => u as u8,
                0x2300 => 0xD8, // diameter sign
                0x2212 => b'-', // minus sign
                0x2014 => 0x97, // em dash
                0x2013 => 0x96, // en dash
                0x2018 => 0x91,
                0x2019 => 0x92,
                0x201C => 0x93,
                0x201D => 0x94,
                0x2022 => 0x95, // bullet
                0x2026 => 0x85, // ellipsis
                0x20AC => 0x80, // euro
                0x2122 => 0x99, // trade mark
                0x2030 => 0x89, // per mille
                0x0152 => 0x8C,
                0x0153 => 0x9C,
                0x0160 => 0x8A,
                0x0161 => 0x9A,
                0x0178 => 0x9F,
                0x017D => 0x8E,
                0x017E => 0x9E,
                0x0192 => 0x83,
                0x02C6 => 0x88,
                0x02DC => 0x98,
                0x09 => b' ',
                _ => b'?',
            }
        })
        .collect()
}

/// Line cap style.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineCap {
    /// Butt ends.
    Butt = 0,
    /// Round ends.
    Round = 1,
    /// Projecting square ends.
    Square = 2,
}

/// Line join style.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineJoin {
    /// Mitered.
    Miter = 0,
    /// Round.
    Round = 1,
    /// Bevelled.
    Bevel = 2,
}

/// An image registered with a document.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ImageId(usize);

/// Document information entries.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DocumentInfo {
    /// Title.
    pub title: String,
    /// Author.
    pub author: String,
    /// Subject.
    pub subject: String,
    /// Creating application.
    pub creator: String,
    /// Producer.
    pub producer: String,
}

#[derive(Clone, Debug)]
struct Page {
    width: f64,
    height: f64,
    content: String,
    fonts: Vec<StandardFont>,
    images: Vec<ImageId>,
    layers: Vec<usize>,
    bookmark: Option<String>,
}

#[derive(Clone, Debug)]
struct Image {
    width: u32,
    height: u32,
    kind: ImageData,
}

#[derive(Clone, Debug)]
enum ImageData {
    Jpeg {
        data: Vec<u8>,
        components: u8,
    },
    Raw {
        color: Vec<u8>,
        components: u8,
        alpha: Option<Vec<u8>>,
    },
}

/// A PDF document under construction.
#[derive(Clone, Debug, Default)]
pub struct PdfDocument {
    /// Information dictionary.
    pub info: DocumentInfo,
    pages: Vec<Page>,
    layers: Vec<String>,
    images: Vec<Image>,
    /// Compress content streams (on by default through [`PdfDocument::new`]).
    pub compress: bool,
    /// Ask the viewer to show the bookmarks panel when opened.
    pub show_bookmarks: bool,
}

impl PdfDocument {
    /// An empty document with compressed streams.
    #[must_use]
    pub fn new() -> Self {
        Self {
            compress: true,
            ..Self::default()
        }
    }

    /// The number of pages.
    #[must_use]
    pub fn page_count(&self) -> usize {
        self.pages.len()
    }

    /// The layer (optional-content group) with a name, created on first use.
    pub fn layer(&mut self, name: &str) -> usize {
        if let Some(i) = self.layers.iter().position(|l| l == name) {
            return i;
        }
        self.layers.push(name.to_string());
        self.layers.len() - 1
    }

    /// Layer names in creation order.
    #[must_use]
    pub fn layers(&self) -> &[String] {
        &self.layers
    }

    /// Registers an image from an encoded PNG or JPEG file.
    pub fn add_image(&mut self, encoded: &[u8]) -> Result<ImageId, PdfError> {
        let image = if encoded.starts_with(&[0xFF, 0xD8]) {
            decode_jpeg_header(encoded)?
        } else if encoded.starts_with(b"\x89PNG\r\n\x1a\n") {
            decode_png(encoded)?
        } else {
            return Err(PdfError::Image("unknown format".into()));
        };
        self.images.push(image);
        Ok(ImageId(self.images.len() - 1))
    }

    /// The pixel size of a registered image.
    #[must_use]
    pub fn image_size(&self, id: ImageId) -> Option<(u32, u32)> {
        self.images.get(id.0).map(|i| (i.width, i.height))
    }

    /// Adds a page of a size in points and returns a canvas drawing on it.
    pub fn add_page(&mut self, width: f64, height: f64) -> Canvas<'_> {
        self.pages.push(Page {
            width,
            height,
            content: String::new(),
            fonts: Vec::new(),
            images: Vec::new(),
            layers: Vec::new(),
            bookmark: None,
        });
        let index = self.pages.len() - 1;
        Canvas { doc: self, index }
    }

    /// A canvas on an existing page.
    pub fn page(&mut self, index: usize) -> Result<Canvas<'_>, PdfError> {
        if index >= self.pages.len() {
            return Err(PdfError::BadIndex);
        }
        Ok(Canvas { doc: self, index })
    }

    /// The complete file.
    pub fn to_bytes(&self) -> Result<Vec<u8>, PdfError> {
        Writer::new(self).write()
    }
}

/// Draws on one page. Every method appends PDF operators to the page content.
#[derive(Debug)]
pub struct Canvas<'a> {
    doc: &'a mut PdfDocument,
    index: usize,
}

fn num(out: &mut String, v: f64) {
    let v = if v.is_finite() { v } else { 0.0 };
    let r = (v * 10000.0).round() / 10000.0;
    if r == r.trunc() && r.abs() < 1e15 {
        let _ = write!(out, "{}", r as i64);
    } else {
        let s = format!("{r:.4}");
        out.push_str(s.trim_end_matches('0'));
    }
}

impl Canvas<'_> {
    fn page(&mut self) -> &mut Page {
        &mut self.doc.pages[self.index]
    }

    fn op(&mut self, values: &[f64], operator: &str) {
        let c = &mut self.doc.pages[self.index].content;
        for v in values {
            num(c, *v);
            c.push(' ');
        }
        c.push_str(operator);
        c.push('\n');
    }

    /// The page index.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// Sets the page's bookmark title (one outline entry per page that has one).
    pub fn set_bookmark(&mut self, title: &str) {
        self.page().bookmark = Some(title.to_string());
    }

    /// Saves the graphics state.
    pub fn save(&mut self) {
        self.op(&[], "q");
    }

    /// Restores the graphics state.
    pub fn restore(&mut self) {
        self.op(&[], "Q");
    }

    /// Concatenates a transform `[a b c d e f]`.
    pub fn transform(&mut self, m: [f64; 6]) {
        self.op(&m, "cm");
    }

    /// Stroke colour (components 0..=1).
    pub fn set_stroke_rgb(&mut self, r: f64, g: f64, b: f64) {
        self.op(&[r, g, b], "RG");
    }

    /// Fill colour (components 0..=1).
    pub fn set_fill_rgb(&mut self, r: f64, g: f64, b: f64) {
        self.op(&[r, g, b], "rg");
    }

    /// Line width in points (0 is the thinnest line the device can draw).
    pub fn set_line_width(&mut self, w: f64) {
        self.op(&[w.max(0.0)], "w");
    }

    /// Dash pattern: alternating dash and gap lengths in points; empty for solid lines.
    pub fn set_dash(&mut self, pattern: &[f64], phase: f64) {
        let c = &mut self.doc.pages[self.index].content;
        c.push('[');
        for (i, v) in pattern.iter().enumerate() {
            if i > 0 {
                c.push(' ');
            }
            num(c, v.abs());
        }
        c.push_str("] ");
        num(c, phase);
        c.push_str(" d\n");
    }

    /// Line cap.
    pub fn set_line_cap(&mut self, cap: LineCap) {
        self.op(&[f64::from(cap as u8)], "J");
    }

    /// Line join.
    pub fn set_line_join(&mut self, join: LineJoin) {
        self.op(&[f64::from(join as u8)], "j");
    }

    /// Starts a subpath.
    pub fn move_to(&mut self, x: f64, y: f64) {
        self.op(&[x, y], "m");
    }

    /// Straight segment.
    pub fn line_to(&mut self, x: f64, y: f64) {
        self.op(&[x, y], "l");
    }

    /// Cubic Bezier segment.
    pub fn curve_to(&mut self, c1: (f64, f64), c2: (f64, f64), to: (f64, f64)) {
        self.op(&[c1.0, c1.1, c2.0, c2.1, to.0, to.1], "c");
    }

    /// Closes the subpath.
    pub fn close(&mut self) {
        self.op(&[], "h");
    }

    /// Rectangle subpath.
    pub fn rect(&mut self, x: f64, y: f64, w: f64, h: f64) {
        self.op(&[x, y, w, h], "re");
    }

    /// Intersect the current clip with the path using nonzero winding.
    pub fn clip(&mut self) {
        self.op(&[], "W");
        self.end_path();
    }

    /// Strokes the path.
    pub fn stroke(&mut self) {
        self.op(&[], "S");
    }

    /// Fills the path (non-zero winding).
    pub fn fill(&mut self) {
        self.op(&[], "f");
    }

    /// Fills then strokes the path.
    pub fn fill_stroke(&mut self) {
        self.op(&[], "B");
    }

    /// Ends the path without painting.
    pub fn end_path(&mut self) {
        self.op(&[], "n");
    }

    /// Circular arc from angle `a0` to `a1` (radians, counter-clockwise when `a1 > a0`) as
    /// Bezier segments of at most a quarter turn. Starts a new subpath when `start` is true,
    /// otherwise continues the current one with a line to the arc start.
    pub fn arc(&mut self, cx: f64, cy: f64, r: f64, a0: f64, a1: f64, start: bool) {
        let sweep = a1 - a0;
        let n = ((sweep.abs() / std::f64::consts::FRAC_PI_2).ceil() as usize).max(1);
        let step = sweep / n as f64;
        let k = 4.0 / 3.0 * (step / 4.0).tan();
        let p = |a: f64| (cx + r * a.cos(), cy + r * a.sin());
        let (sx, sy) = p(a0);
        if start {
            self.move_to(sx, sy);
        } else {
            self.line_to(sx, sy);
        }
        for i in 0..n {
            let t0 = a0 + step * i as f64;
            let t1 = t0 + step;
            let (x0, y0) = p(t0);
            let (x1, y1) = p(t1);
            let c1 = (x0 - k * r * t0.sin(), y0 + k * r * t0.cos());
            let c2 = (x1 + k * r * t1.sin(), y1 - k * r * t1.cos());
            self.curve_to(c1, c2, (x1, y1));
        }
    }

    /// Elliptical arc `center + major·cos t + minor·sin t` for `t` in `t0..t1`.
    pub fn ellipse_arc(
        &mut self,
        center: (f64, f64),
        major: (f64, f64),
        minor: (f64, f64),
        t0: f64,
        t1: f64,
        start: bool,
    ) {
        let sweep = t1 - t0;
        let n = ((sweep.abs() / std::f64::consts::FRAC_PI_2).ceil() as usize).max(1);
        let step = sweep / n as f64;
        let k = 4.0 / 3.0 * (step / 4.0).tan();
        let p = |t: f64| {
            (
                center.0 + major.0 * t.cos() + minor.0 * t.sin(),
                center.1 + major.1 * t.cos() + minor.1 * t.sin(),
            )
        };
        let d = |t: f64| {
            (
                -major.0 * t.sin() + minor.0 * t.cos(),
                -major.1 * t.sin() + minor.1 * t.cos(),
            )
        };
        let (sx, sy) = p(t0);
        if start {
            self.move_to(sx, sy);
        } else {
            self.line_to(sx, sy);
        }
        for i in 0..n {
            let a = t0 + step * i as f64;
            let b = a + step;
            let (x0, y0) = p(a);
            let (x1, y1) = p(b);
            let (dx0, dy0) = d(a);
            let (dx1, dy1) = d(b);
            self.curve_to(
                (x0 + k * dx0, y0 + k * dy0),
                (x1 - k * dx1, y1 - k * dy1),
                (x1, y1),
            );
        }
    }

    /// One line of text with its baseline start at `(x, y)`, rotated by `angle` radians.
    pub fn text(&mut self, font: StandardFont, size: f64, x: f64, y: f64, angle: f64, text: &str) {
        let fi = {
            let page = self.page();
            match page.fonts.iter().position(|f| *f == font) {
                Some(i) => i,
                None => {
                    page.fonts.push(font);
                    page.fonts.len() - 1
                }
            }
        };
        let (s, c) = angle.sin_cos();
        let content = &mut self.doc.pages[self.index].content;
        let _ = write!(content, "BT /F{fi} ");
        num(content, size);
        content.push_str(" Tf ");
        for v in [c, s, -s, c, x, y] {
            num(content, v);
            content.push(' ');
        }
        content.push_str("Tm ");
        push_literal(content, &win_ansi(text));
        content.push_str(" Tj ET\n");
    }

    /// Draws an image into the parallelogram with lower-left corner `origin` and edges `u`
    /// (image x-axis) and `v` (image y-axis), in points.
    pub fn image(&mut self, id: ImageId, origin: (f64, f64), u: (f64, f64), v: (f64, f64)) {
        if id.0 >= self.doc.images.len() {
            return;
        }
        let page = self.page();
        if !page.images.contains(&id) {
            page.images.push(id);
        }
        self.save();
        self.transform([u.0, u.1, v.0, v.1, origin.0, origin.1]);
        let content = &mut self.doc.pages[self.index].content;
        let _ = writeln!(content, "/Im{} Do", id.0);
        self.restore();
    }

    /// Starts content belonging to a layer (ends with [`end_layer`](Self::end_layer)).
    pub fn begin_layer(&mut self, layer: usize) {
        let page = self.page();
        if !page.layers.contains(&layer) {
            page.layers.push(layer);
        }
        let content = &mut self.doc.pages[self.index].content;
        let _ = writeln!(content, "/OC /OC{layer} BDC");
    }

    /// Ends layer content.
    pub fn end_layer(&mut self) {
        self.op(&[], "EMC");
    }
}

fn push_literal(out: &mut String, bytes: &[u8]) {
    out.push('(');
    for &b in bytes {
        match b {
            b'(' | b')' | b'\\' => {
                out.push('\\');
                out.push(b as char);
            }
            0x20..=0x7E => out.push(b as char),
            _ => {
                let _ = write!(out, "\\{b:03o}");
            }
        }
    }
    out.push(')');
}

/// A text string for metadata: ASCII literal or UTF-16BE hex with byte-order mark.
fn text_string(s: &str) -> String {
    if s.chars().all(|c| (' '..='~').contains(&c)) {
        let mut out = String::new();
        push_literal(&mut out, s.as_bytes());
        out
    } else {
        let mut out = String::from("<FEFF");
        for u in s.encode_utf16() {
            let _ = write!(out, "{u:04X}");
        }
        out.push('>');
        out
    }
}

fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for chunk in data.chunks(5552) {
        for &x in chunk {
            a += u32::from(x);
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    (b << 16) | a
}

/// zlib-wrapped deflate (FlateDecode).
fn zlib(data: &[u8]) -> Result<Vec<u8>, PdfError> {
    let mut out = vec![0x78, 0x9C];
    cw_zip::Deflater::new()
        .compress_into(data, &mut out)
        .map_err(|_| PdfError::Compression)?;
    out.extend_from_slice(&adler32(data).to_be_bytes());
    Ok(out)
}

fn unzlib(data: &[u8], expected: usize) -> Result<Vec<u8>, PdfError> {
    if data.len() < 6 || data[0] & 0x0F != 8 {
        return Err(PdfError::Image("bad compressed data".into()));
    }
    let mut out = Vec::new();
    cw_zip::Inflater::new()
        .inflate_into(&data[2..data.len() - 4], expected, &mut out)
        .map_err(|_| PdfError::Image("bad compressed data".into()))?;
    Ok(out)
}

fn decode_jpeg_header(data: &[u8]) -> Result<Image, PdfError> {
    let mut i = 2;
    while i + 4 <= data.len() {
        if data[i] != 0xFF {
            return Err(PdfError::Image("bad JPEG marker".into()));
        }
        let marker = data[i + 1];
        if marker == 0xFF {
            i += 1;
            continue;
        }
        let len = usize::from(u16::from_be_bytes([data[i + 2], data[i + 3]]));
        let sof = matches!(marker, 0xC0..=0xCF) && !matches!(marker, 0xC4 | 0xC8 | 0xCC);
        if sof {
            if i + 9 >= data.len() {
                break;
            }
            let height = u32::from(u16::from_be_bytes([data[i + 5], data[i + 6]]));
            let width = u32::from(u16::from_be_bytes([data[i + 7], data[i + 8]]));
            let components = data[i + 9];
            if !matches!(components, 1 | 3 | 4) || width == 0 || height == 0 {
                return Err(PdfError::Image("unsupported JPEG layout".into()));
            }
            return Ok(Image {
                width,
                height,
                kind: ImageData::Jpeg {
                    data: data.to_vec(),
                    components,
                },
            });
        }
        i += 2 + len;
    }
    Err(PdfError::Image("JPEG size not found".into()))
}

fn decode_png(data: &[u8]) -> Result<Image, PdfError> {
    let bad = |w: &str| PdfError::Image(w.to_string());
    let mut i = 8;
    let (mut width, mut height, mut depth, mut ctype) = (0u32, 0u32, 0u8, 0u8);
    let mut idat = Vec::new();
    let mut palette: Vec<u8> = Vec::new();
    let mut trns: Vec<u8> = Vec::new();
    while i + 8 <= data.len() {
        let len = u32::from_be_bytes([data[i], data[i + 1], data[i + 2], data[i + 3]]) as usize;
        let kind = &data[i + 4..i + 8];
        let body = data
            .get(i + 8..i + 8 + len)
            .ok_or_else(|| bad("truncated PNG"))?;
        match kind {
            b"IHDR" => {
                if len < 13 {
                    return Err(bad("short PNG header"));
                }
                width = u32::from_be_bytes([body[0], body[1], body[2], body[3]]);
                height = u32::from_be_bytes([body[4], body[5], body[6], body[7]]);
                depth = body[8];
                ctype = body[9];
                if body[12] != 0 {
                    return Err(bad("interlaced PNG"));
                }
            }
            b"PLTE" => palette = body.to_vec(),
            b"tRNS" => trns = body.to_vec(),
            b"IDAT" => idat.extend_from_slice(body),
            b"IEND" => break,
            _ => {}
        }
        i += 12 + len;
    }
    if width == 0 || height == 0 {
        return Err(bad("PNG size missing"));
    }
    let channels: usize = match ctype {
        0 | 3 => 1,
        2 => 3,
        4 => 2,
        6 => 4,
        _ => return Err(bad("PNG colour type")),
    };
    let valid_depth = match ctype {
        0 => matches!(depth, 1 | 2 | 4 | 8 | 16),
        3 => matches!(depth, 1 | 2 | 4 | 8),
        _ => matches!(depth, 8 | 16),
    };
    if !valid_depth {
        return Err(bad("PNG bit depth"));
    }
    let (w, h) = (width as usize, height as usize);
    let bits_per_pixel = channels * usize::from(depth);
    let row = (w * bits_per_pixel).div_ceil(8);
    let bpp = bits_per_pixel.div_ceil(8).max(1);
    let raw = unzlib(&idat, (row + 1) * h)?;
    // Undo the row filters.
    let mut pixels = vec![0u8; row * h];
    for y in 0..h {
        let filter = raw[y * (row + 1)];
        let src = &raw[y * (row + 1) + 1..(y + 1) * (row + 1)];
        let (done, rest) = pixels.split_at_mut(y * row);
        let prev = if y > 0 {
            &done[(y - 1) * row..]
        } else {
            &[][..]
        };
        let cur = &mut rest[..row];
        for x in 0..row {
            let a = if x >= bpp { cur[x - bpp] } else { 0 };
            let b = if y > 0 { prev[x] } else { 0 };
            let c = if y > 0 && x >= bpp { prev[x - bpp] } else { 0 };
            let v = src[x];
            cur[x] = match filter {
                0 => v,
                1 => v.wrapping_add(a),
                2 => v.wrapping_add(b),
                3 => v.wrapping_add(((u16::from(a) + u16::from(b)) / 2) as u8),
                4 => v.wrapping_add(paeth(a, b, c)),
                _ => return Err(bad("PNG filter")),
            };
        }
    }
    // Expand to 8-bit samples.
    let sample = |y: usize, x: usize, ch: usize| -> u8 {
        let r = &pixels[y * row..(y + 1) * row];
        match depth {
            8 => r[x * channels + ch],
            16 => r[(x * channels + ch) * 2],
            d => {
                let bit = x * usize::from(d);
                let byte = r[bit / 8];
                let shift = 8 - usize::from(d) - bit % 8;
                let v = (byte >> shift) & ((1u8 << d) - 1);
                if ctype == 3 {
                    v
                } else {
                    (u16::from(v) * 255 / ((1u16 << d) - 1)) as u8
                }
            }
        }
    };
    let gray = matches!(ctype, 0 | 4);
    let comps = if gray { 1 } else { 3 };
    let mut color = Vec::with_capacity(w * h * comps);
    let mut alpha: Vec<u8> = Vec::new();
    let has_alpha = matches!(ctype, 4 | 6) || !trns.is_empty();
    for y in 0..h {
        for x in 0..w {
            match ctype {
                0 => {
                    let g = sample(y, x, 0);
                    color.push(g);
                    if has_alpha {
                        // The key is compared at 8 bits (high byte for 16-bit images).
                        let key = trns.get(1).copied().unwrap_or(0);
                        alpha.push(if trns.len() >= 2 && g == key { 0 } else { 255 });
                    }
                }
                4 => {
                    color.push(sample(y, x, 0));
                    alpha.push(sample(y, x, 1));
                }
                2 => {
                    for ch in 0..3 {
                        color.push(sample(y, x, ch));
                    }
                    if has_alpha {
                        let px = [sample(y, x, 0), sample(y, x, 1), sample(y, x, 2)];
                        let key = [
                            trns.get(1).copied().unwrap_or(0),
                            trns.get(3).copied().unwrap_or(0),
                            trns.get(5).copied().unwrap_or(0),
                        ];
                        alpha.push(if trns.len() >= 6 && px == key { 0 } else { 255 });
                    }
                }
                6 => {
                    for ch in 0..3 {
                        color.push(sample(y, x, ch));
                    }
                    alpha.push(sample(y, x, 3));
                }
                _ => {
                    let idx = usize::from(sample(y, x, 0));
                    let p = palette
                        .get(idx * 3..idx * 3 + 3)
                        .ok_or_else(|| bad("PNG palette index"))?;
                    color.extend_from_slice(p);
                    if has_alpha {
                        alpha.push(trns.get(idx).copied().unwrap_or(255));
                    }
                }
            }
        }
    }
    let alpha = (has_alpha && alpha.iter().any(|a| *a != 255)).then_some(alpha);
    Ok(Image {
        width,
        height,
        kind: ImageData::Raw {
            color,
            components: comps as u8,
            alpha,
        },
    })
}

fn paeth(a: u8, b: u8, c: u8) -> u8 {
    let p = i16::from(a) + i16::from(b) - i16::from(c);
    let pa = (p - i16::from(a)).abs();
    let pb = (p - i16::from(b)).abs();
    let pc = (p - i16::from(c)).abs();
    if pa <= pb && pa <= pc {
        a
    } else if pb <= pc {
        b
    } else {
        c
    }
}

struct Writer<'a> {
    doc: &'a PdfDocument,
    out: Vec<u8>,
    offsets: Vec<usize>,
}

impl<'a> Writer<'a> {
    fn new(doc: &'a PdfDocument) -> Self {
        Self {
            doc,
            out: Vec::new(),
            offsets: Vec::new(),
        }
    }

    fn reserve(&mut self) -> usize {
        self.offsets.push(0);
        self.offsets.len()
    }

    fn object(&mut self, id: usize, body: &str) {
        self.offsets[id - 1] = self.out.len();
        self.out
            .extend_from_slice(format!("{id} 0 obj\n{body}\nendobj\n").as_bytes());
    }

    fn stream(
        &mut self,
        id: usize,
        dict: &str,
        data: &[u8],
        compress: bool,
    ) -> Result<(), PdfError> {
        let (data, filter) = if compress {
            (zlib(data)?, " /Filter /FlateDecode")
        } else {
            (data.to_vec(), "")
        };
        self.offsets[id - 1] = self.out.len();
        self.out.extend_from_slice(
            format!(
                "{id} 0 obj\n<< {dict}{filter} /Length {} >>\nstream\n",
                data.len()
            )
            .as_bytes(),
        );
        self.out.extend_from_slice(&data);
        self.out.extend_from_slice(b"\nendstream\nendobj\n");
        Ok(())
    }

    fn write(mut self) -> Result<Vec<u8>, PdfError> {
        let doc = self.doc;
        self.out.extend_from_slice(b"%PDF-1.7\n%\xE2\xE3\xCF\xD3\n");
        let catalog = self.reserve();
        let pages_id = self.reserve();
        let info_id = self.reserve();
        // Fonts used anywhere.
        let mut fonts: Vec<StandardFont> = Vec::new();
        for p in &doc.pages {
            for f in &p.fonts {
                if !fonts.contains(f) {
                    fonts.push(*f);
                }
            }
        }
        let font_ids: Vec<usize> = fonts.iter().map(|_| self.reserve()).collect();
        for (f, id) in fonts.iter().zip(&font_ids) {
            self.object(
                *id,
                &format!(
                    "<< /Type /Font /Subtype /Type1 /BaseFont /{} /Encoding /WinAnsiEncoding >>",
                    f.base_name()
                ),
            );
        }
        let layer_ids: Vec<usize> = doc.layers.iter().map(|_| self.reserve()).collect();
        for (name, id) in doc.layers.iter().zip(&layer_ids) {
            self.object(
                *id,
                &format!("<< /Type /OCG /Name {} >>", text_string(name)),
            );
        }
        let mut image_ids = Vec::new();
        for img in &doc.images {
            let id = self.reserve();
            image_ids.push(id);
            match &img.kind {
                ImageData::Jpeg { data, components } => {
                    let cs = match components {
                        1 => "/DeviceGray",
                        4 => "/DeviceCMYK",
                        _ => "/DeviceRGB",
                    };
                    let decode = if *components == 4 {
                        " /Decode [1 0 1 0 1 0 1 0]"
                    } else {
                        ""
                    };
                    self.offsets[id - 1] = self.out.len();
                    self.out.extend_from_slice(
                        format!(
                            "{id} 0 obj\n<< /Type /XObject /Subtype /Image /Width {} /Height {} /ColorSpace {cs} /BitsPerComponent 8{decode} /Filter /DCTDecode /Length {} >>\nstream\n",
                            img.width,
                            img.height,
                            data.len()
                        )
                        .as_bytes(),
                    );
                    self.out.extend_from_slice(data);
                    self.out.extend_from_slice(b"\nendstream\nendobj\n");
                }
                ImageData::Raw {
                    color,
                    components,
                    alpha,
                } => {
                    let smask = match alpha {
                        Some(a) => {
                            let sid = self.reserve();
                            self.stream(
                                sid,
                                &format!(
                                    "/Type /XObject /Subtype /Image /Width {} /Height {} /ColorSpace /DeviceGray /BitsPerComponent 8",
                                    img.width, img.height
                                ),
                                a,
                                true,
                            )?;
                            format!(" /SMask {sid} 0 R")
                        }
                        None => String::new(),
                    };
                    let cs = if *components == 1 {
                        "/DeviceGray"
                    } else {
                        "/DeviceRGB"
                    };
                    self.stream(
                        id,
                        &format!(
                            "/Type /XObject /Subtype /Image /Width {} /Height {} /ColorSpace {cs} /BitsPerComponent 8{smask}",
                            img.width, img.height
                        ),
                        color,
                        true,
                    )?;
                }
            }
        }
        // Pages.
        let mut page_ids = Vec::new();
        for page in &doc.pages {
            let content_id = self.reserve();
            self.stream(content_id, "", page.content.as_bytes(), doc.compress)?;
            let page_id = self.reserve();
            page_ids.push(page_id);
            let mut res = String::from("<< /ProcSet [/PDF /Text /ImageB /ImageC]");
            if !page.fonts.is_empty() {
                res.push_str(" /Font <<");
                for (i, f) in page.fonts.iter().enumerate() {
                    let gi = fonts.iter().position(|g| g == f).unwrap_or(0);
                    let _ = write!(res, " /F{i} {} 0 R", font_ids[gi]);
                }
                res.push_str(" >>");
            }
            if !page.images.is_empty() {
                res.push_str(" /XObject <<");
                for im in &page.images {
                    let _ = write!(res, " /Im{} {} 0 R", im.0, image_ids[im.0]);
                }
                res.push_str(" >>");
            }
            if !page.layers.is_empty() {
                res.push_str(" /Properties <<");
                for l in &page.layers {
                    let _ = write!(res, " /OC{l} {} 0 R", layer_ids[*l]);
                }
                res.push_str(" >>");
            }
            res.push_str(" >>");
            let mut body = format!("<< /Type /Page /Parent {pages_id} 0 R /MediaBox [0 0 ");
            num(&mut body, page.width);
            body.push(' ');
            num(&mut body, page.height);
            let _ = write!(body, "] /Resources {res} /Contents {content_id} 0 R >>");
            self.object(page_id, &body);
        }
        let kids: Vec<String> = page_ids.iter().map(|id| format!("{id} 0 R")).collect();
        self.object(
            pages_id,
            &format!(
                "<< /Type /Pages /Kids [{}] /Count {} >>",
                kids.join(" "),
                page_ids.len()
            ),
        );
        // Outlines: one entry per bookmarked page.
        let marked: Vec<(usize, &str)> = doc
            .pages
            .iter()
            .enumerate()
            .filter_map(|(i, p)| p.bookmark.as_deref().map(|b| (i, b)))
            .collect();
        let mut extra = String::new();
        if !marked.is_empty() {
            let outlines = self.reserve();
            let items: Vec<usize> = marked.iter().map(|_| self.reserve()).collect();
            for (k, ((page, title), id)) in marked.iter().zip(&items).enumerate() {
                let mut body = format!(
                    "<< /Title {} /Parent {outlines} 0 R /Dest [{} 0 R /Fit]",
                    text_string(title),
                    page_ids[*page]
                );
                if k > 0 {
                    let _ = write!(body, " /Prev {} 0 R", items[k - 1]);
                }
                if k + 1 < items.len() {
                    let _ = write!(body, " /Next {} 0 R", items[k + 1]);
                }
                body.push_str(" >>");
                self.object(*id, &body);
            }
            self.object(
                outlines,
                &format!(
                    "<< /Type /Outlines /First {} 0 R /Last {} 0 R /Count {} >>",
                    items[0],
                    items[items.len() - 1],
                    items.len()
                ),
            );
            let _ = write!(extra, " /Outlines {outlines} 0 R");
            if doc.show_bookmarks {
                extra.push_str(" /PageMode /UseOutlines");
            }
        }
        if !doc.layers.is_empty() {
            let refs: Vec<String> = layer_ids.iter().map(|id| format!("{id} 0 R")).collect();
            let refs = refs.join(" ");
            let _ = write!(
                extra,
                " /OCProperties << /OCGs [{refs}] /D << /Order [{refs}] /ON [{refs}] /BaseState /ON >> >>"
            );
        }
        self.object(
            catalog,
            &format!("<< /Type /Catalog /Pages {pages_id} 0 R{extra} >>"),
        );
        let i = &doc.info;
        let mut info = String::from("<<");
        for (k, v) in [
            ("Title", &i.title),
            ("Author", &i.author),
            ("Subject", &i.subject),
            ("Creator", &i.creator),
            ("Producer", &i.producer),
        ] {
            if !v.is_empty() {
                let _ = write!(info, " /{k} {}", text_string(v));
            }
        }
        info.push_str(" >>");
        self.object(info_id, &info);
        let xref = self.out.len();
        let mut tail = format!("xref\n0 {}\n0000000000 65535 f \n", self.offsets.len() + 1);
        for o in &self.offsets {
            let _ = writeln!(tail, "{o:010} 00000 n ");
        }
        let _ = write!(
            tail,
            "trailer\n<< /Size {} /Root {catalog} 0 R /Info {info_id} 0 R >>\nstartxref\n{xref}\n%%EOF\n",
            self.offsets.len() + 1
        );
        self.out.extend_from_slice(tail.as_bytes());
        Ok(self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn find(hay: &[u8], needle: &[u8]) -> Option<usize> {
        hay.windows(needle.len()).position(|w| w == needle)
    }

    #[test]
    fn writes_pages_layers_bookmarks_and_a_valid_xref() {
        let mut doc = PdfDocument::new();
        doc.compress = false;
        doc.info.title = "Bracket".into();
        let visible = doc.layer("Visible");
        let mut page = doc.add_page(mm(420.0), mm(297.0));
        page.set_bookmark("Sheet1");
        page.begin_layer(visible);
        page.set_line_width(0.5);
        page.set_dash(&[3.0, -1.5], 0.0);
        page.move_to(10.0, 10.0);
        page.line_to(100.0, 10.0);
        page.stroke();
        page.end_layer();
        page.text(StandardFont::Helvetica, 10.0, 20.0, 20.0, 0.0, "R5 (ø10)");
        let mut p2 = doc.add_page(mm(297.0), mm(210.0));
        p2.set_bookmark("Détail");
        p2.arc(50.0, 50.0, 10.0, 0.0, std::f64::consts::TAU, true);
        p2.stroke();
        let bytes = doc.to_bytes().unwrap();
        assert!(bytes.starts_with(b"%PDF-1.7"));
        assert!(find(&bytes, b"/Count 2").is_some());
        assert!(find(&bytes, b"[3 1.5] 0 d").is_some());
        assert!(find(&bytes, b"/OC /OC0 BDC").is_some());
        assert!(find(&bytes, b"/Title (Sheet1)").is_some());
        assert!(find(&bytes, b"<FEFF0044").is_some());
        assert!(find(&bytes, b"(R5 \\(\\37010\\)) Tj").is_some());
        assert!(find(&bytes, b"/MediaBox [0 0 1190.5512 841.8898]").is_some());
        // Every xref offset points at its object header.
        let start = find(&bytes, b"startxref\n").unwrap() + 10;
        let end = start + bytes[start..].iter().position(|b| *b == b'\n').unwrap();
        let xref: usize = std::str::from_utf8(&bytes[start..end])
            .unwrap()
            .parse()
            .unwrap();
        let table = std::str::from_utf8(&bytes[xref..]).unwrap();
        for (k, line) in table
            .lines()
            .skip(3)
            .take_while(|l| l.ends_with(" n "))
            .enumerate()
        {
            let off: usize = line[..10].parse().unwrap();
            let header = format!("{} 0 obj", k + 1);
            assert!(
                bytes[off..].starts_with(header.as_bytes()),
                "object {}",
                k + 1
            );
        }
    }

    #[test]
    fn compressed_streams_round_trip() {
        let data = b"0 0 m 10 10 l S\n".repeat(50);
        let z = zlib(&data).unwrap();
        assert_eq!(&z[..2], &[0x78, 0x9C]);
        assert_eq!(unzlib(&z, data.len()).unwrap(), data);
        assert_eq!(adler32(b"Wikipedia"), 0x11E6_0398);
    }

    #[test]
    fn text_metrics_and_encoding() {
        assert_eq!(
            StandardFont::Helvetica.text_width("AB", 10.0),
            (667.0 + 667.0) / 100.0
        );
        assert_eq!(StandardFont::Courier.text_width("abc", 10.0), 18.0);
        assert_eq!(win_ansi("⌀5−1°"), vec![0xD8, b'5', b'-', b'1', 0xB0]);
        assert_eq!(win_ansi("✓"), vec![b'?']);
        assert_eq!(
            StandardFont::for_family("Arial", true, false),
            StandardFont::HelveticaBold
        );
        assert_eq!(
            StandardFont::for_family("Times New Roman", false, true),
            StandardFont::TimesItalic
        );
        assert_eq!(
            StandardFont::for_family("Courier New", false, false),
            StandardFont::Courier
        );
    }

    fn png(
        width: u32,
        height: u32,
        ctype: u8,
        depth: u8,
        rows: &[Vec<u8>],
        extra: &[(&[u8; 4], Vec<u8>)],
    ) -> Vec<u8> {
        fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], body: &[u8]) {
            out.extend_from_slice(&(body.len() as u32).to_be_bytes());
            out.extend_from_slice(kind);
            out.extend_from_slice(body);
            out.extend_from_slice(&[0, 0, 0, 0]); // CRC is not checked by the decoder.
        }
        let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
        let mut ihdr = Vec::new();
        ihdr.extend_from_slice(&width.to_be_bytes());
        ihdr.extend_from_slice(&height.to_be_bytes());
        ihdr.extend_from_slice(&[depth, ctype, 0, 0, 0]);
        chunk(&mut out, b"IHDR", &ihdr);
        for (k, b) in extra {
            chunk(&mut out, k, b);
        }
        let raw: Vec<u8> = rows.concat();
        chunk(&mut out, b"IDAT", &zlib(&raw).unwrap());
        chunk(&mut out, b"IEND", &[]);
        out
    }

    #[test]
    fn png_filters_palette_and_alpha_decode() {
        // 2x2 RGBA: first row unfiltered, second row Sub-filtered.
        let rows = vec![
            vec![0, 255, 0, 0, 255, 0, 255, 0, 128],
            vec![1, 10, 20, 30, 255, 5, 5, 5, 0],
        ];
        let img = decode_png(&png(2, 2, 6, 8, &rows, &[])).unwrap();
        let ImageData::Raw {
            color,
            alpha,
            components,
        } = img.kind
        else {
            panic!()
        };
        assert_eq!(components, 3);
        assert_eq!(color, vec![255, 0, 0, 0, 255, 0, 10, 20, 30, 15, 25, 35]);
        assert_eq!(alpha.unwrap(), vec![255, 128, 255, 255]);
        // 1-bit palette image, 3 pixels wide, with one transparent entry.
        let rows = vec![vec![0, 0b1010_0000]];
        let img = decode_png(&png(
            3,
            1,
            3,
            1,
            &rows,
            &[(b"PLTE", vec![1, 2, 3, 4, 5, 6]), (b"tRNS", vec![0])],
        ))
        .unwrap();
        let ImageData::Raw { color, alpha, .. } = img.kind else {
            panic!()
        };
        assert_eq!(color, vec![4, 5, 6, 1, 2, 3, 4, 5, 6]);
        assert_eq!(alpha.unwrap(), vec![255, 0, 255]);
        // Opaque grey: no soft mask; interlaced refused.
        let img = decode_png(&png(1, 1, 0, 8, &[vec![0, 77]], &[])).unwrap();
        assert!(matches!(
            img.kind,
            ImageData::Raw {
                alpha: None,
                components: 1,
                ..
            }
        ));
        let mut bad = png(1, 1, 0, 8, &[vec![0, 77]], &[]);
        bad[8 + 8 + 12] = 1;
        assert!(decode_png(&bad).is_err());
    }

    #[test]
    fn jpeg_header_and_image_placement() {
        // SOI, APP0 (len 4), SOF0 for 3x2 RGB, EOI.
        let jpeg = [
            0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x04, 0x00, 0x00, 0xFF, 0xC0, 0x00, 0x11, 0x08, 0x00,
            0x02, 0x00, 0x03, 0x03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xFF, 0xD9,
        ];
        let mut doc = PdfDocument::new();
        let id = doc.add_image(&jpeg).unwrap();
        assert_eq!(doc.image_size(id), Some((3, 2)));
        assert!(doc.add_image(b"GIF89a").is_err());
        let mut p = doc.add_page(100.0, 100.0);
        p.image(id, (10.0, 10.0), (30.0, 0.0), (0.0, 20.0));
        let bytes = doc.to_bytes().unwrap();
        assert!(find(&bytes, b"/Filter /DCTDecode").is_some());
        assert!(find(&bytes, b"/Im0 ").is_some());
    }
}
