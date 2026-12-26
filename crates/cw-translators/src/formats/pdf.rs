//! Drawing PDF export (translators-and-derivatives.md §8, drawing.md §20): sheet
//! selection, page setup and a vector PDF writer.
//!
//! The drawing model lives in the drawing crate; this module reads sheets through the
//! [`DrawingSource`] interface, which any drawing model implements by handing over each
//! sheet's size, frame, layers and flattened 2D content in millimetres. Output follows
//! the settled publication settings: one multi-sheet PDF, one bookmark per sheet, layers
//! as optional content when layer information is included, TrueType text kept as real
//! text with the font embedded, geometry never rasterised, vector coordinates on the
//! vector resolution grid and raster images limited to the preset's raster resolution.
//!
//! Page setup per sheet: zero-margin media of the sheet's size, the orientation of the
//! sheet, a plot window of the sheet frame plus the X/Y offsets, at 1:1 by default or
//! scaled to fit and centred.

use std::fmt::Write as _;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use super::pc3::{PdfPreset, PlotterSettings};
use super::ttf::TrueTypeFont;
use crate::error::{FileErrorCode, Result, TranslatorError};
pub use cw_drawing::pdf::StandardFont;

/// Message id: the sheet range names a sheet the drawing does not have or cannot be read.
pub const INVALID_SHEET_RANGE_MESSAGE: &str = "PDFExportInvalidSheetRange";
/// Message id: a rejected argument (a sheet mode outside 0–3, a missing file name).
pub const REJECTED_ARGUMENT_MESSAGE: &str = "PDFExportRejectedArgument";

/// The vector resolution of the output (dpi): coordinates are written on this grid.
pub const VECTOR_RESOLUTION: u32 = 4800;

/// Points per millimetre.
const PT_PER_MM: f64 = 72.0 / 25.4;

/// `PDFSheetsExport`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum PdfSheetsExport {
    /// All sheets in one PDF (0).
    #[default]
    All,
    /// The selected sheets; the selection always holds the active sheet (1).
    Selected,
    /// The active sheet (2).
    Current,
    /// The sheets of [`PdfExportOptions::sheet_range`] (3).
    Range,
}

impl PdfSheetsExport {
    /// The mode of an API value; values outside 0–3 are rejected.
    ///
    /// # Errors
    /// A value outside 0–3.
    pub fn from_value(v: i32) -> Result<Self> {
        match v {
            0 => Ok(Self::All),
            1 => Ok(Self::Selected),
            2 => Ok(Self::Current),
            3 => Ok(Self::Range),
            _ => Err(TranslatorError::invalid(format!("sheet export mode {v}"))
                .with_message_id(REJECTED_ARGUMENT_MESSAGE)),
        }
    }
}

/// `PDFExportOptions`.
#[derive(Clone, Debug, PartialEq)]
pub struct PdfExportOptions {
    /// The target file.
    pub filename: PathBuf,
    /// Which sheets to export.
    pub sheets_to_export: PdfSheetsExport,
    /// The range text (`1-3`, `1-2,5`), used by [`PdfSheetsExport::Range`].
    pub sheet_range: String,
    /// Open the file in the system viewer afterwards (left to the caller).
    pub open_pdf: bool,
    /// Draw lines with their line weights (true); otherwise every line is the thinnest
    /// line the viewer draws.
    pub use_line_weights: bool,
}

impl PdfExportOptions {
    /// Options for a target file.
    ///
    /// # Errors
    /// An empty file name.
    pub fn new(filename: impl Into<PathBuf>) -> Result<Self> {
        let filename = filename.into();
        if filename.as_os_str().is_empty() {
            return Err(TranslatorError::invalid("empty PDF file name")
                .with_message_id(REJECTED_ARGUMENT_MESSAGE));
        }
        Ok(Self {
            filename,
            sheets_to_export: PdfSheetsExport::All,
            sheet_range: String::new(),
            open_pdf: false,
            use_line_weights: true,
        })
    }

    /// Sets the sheet range after checking it against a drawing of `sheet_count`
    /// sheets; a valid range also selects [`PdfSheetsExport::Range`].
    ///
    /// # Errors
    /// A range that does not parse or names a missing sheet.
    pub fn set_sheet_range(&mut self, range: &str, sheet_count: usize) -> Result<()> {
        parse_sheet_range(range, sheet_count)?;
        range.clone_into(&mut self.sheet_range);
        self.sheets_to_export = PdfSheetsExport::Range;
        Ok(())
    }
}

/// Parses a sheet range: comma-separated 1-based sheet numbers and inclusive ranges
/// `a-b`. Returns the 0-based sheet indices in sheet order without repeats.
///
/// # Errors
/// Empty text, a malformed item, a reversed range or a number outside
/// `1..=sheet_count`.
pub fn parse_sheet_range(text: &str, sheet_count: usize) -> Result<Vec<usize>> {
    let fail = || {
        TranslatorError::invalid(format!("sheet range {text:?}"))
            .with_message_id(INVALID_SHEET_RANGE_MESSAGE)
    };
    let num = |s: &str| -> Result<usize> {
        let s = s.trim();
        if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
            return Err(fail());
        }
        let n: usize = s.parse().map_err(|_| fail())?;
        if n == 0 || n > sheet_count {
            return Err(fail());
        }
        Ok(n - 1)
    };
    if text.trim().is_empty() {
        return Err(fail());
    }
    let mut picked = vec![false; sheet_count];
    for item in text.split(',') {
        if let Some((a, b)) = item.split_once('-') {
            let (a, b) = (num(a)?, num(b)?);
            if a > b {
                return Err(fail());
            }
            picked[a..=b].iter_mut().for_each(|p| *p = true);
        } else {
            picked[num(item)?] = true;
        }
    }
    Ok((0..sheet_count).filter(|&i| picked[i]).collect())
}

/// One 2D shape of a sheet, in sheet millimetres.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    /// An open or closed polyline.
    Polyline {
        /// The vertices.
        points: Vec<[f64; 2]>,
        /// Joins the last vertex to the first.
        closed: bool,
    },
    /// A circular arc, counter-clockwise from `start` to `end` (radians); a full circle
    /// when the sweep is a whole turn.
    Arc {
        /// The centre.
        center: [f64; 2],
        /// The radius.
        radius: f64,
        /// Start angle.
        start: f64,
        /// End angle.
        end: f64,
    },
    /// A filled region: an outer ring and holes (even-odd).
    Fill {
        /// The rings.
        rings: Vec<Vec<[f64; 2]>>,
    },
    /// A line of text.
    Text {
        /// The baseline start.
        origin: [f64; 2],
        /// The cap height (mm).
        height: f64,
        /// Counter-clockwise rotation (radians).
        rotation: f64,
        /// The text.
        text: String,
        /// The font.
        font: TextFont,
    },
    /// An RGB raster image mapped onto a parallelogram: its lower-left pixel corner at
    /// `origin`, its bottom edge along `u` and its left edge along `v`.
    Image {
        /// The lower-left corner.
        origin: [f64; 2],
        /// The image's x axis on the sheet (its full width, mm).
        u: [f64; 2],
        /// The image's y axis on the sheet (its full height, mm).
        v: [f64; 2],
        /// Pixel columns.
        px_width: usize,
        /// Pixel rows.
        px_height: usize,
        /// Row-major RGB bytes, top row first.
        rgb: Vec<u8>,
        /// Row-major opacity bytes (255 opaque), when the image has transparency.
        alpha: Option<Vec<u8>>,
    },
}

/// The font of a text shape.
#[derive(Clone, Debug, PartialEq)]
pub enum TextFont {
    /// One of the standard faces every PDF viewer has (not embedded).
    Standard(StandardFont),
    /// A TrueType font, embedded.
    Embedded(Arc<TrueTypeFont>),
}

impl Default for TextFont {
    fn default() -> Self {
        Self::Standard(StandardFont::Helvetica)
    }
}

/// A shape with its drawing attributes.
#[derive(Clone, Debug, PartialEq)]
pub struct SheetItem {
    /// The layer index into [`Sheet::layers`], when on a layer.
    pub layer: Option<usize>,
    /// The colour.
    pub color: [u8; 3],
    /// The line weight (mm).
    pub line_weight: f64,
    /// The dash pattern of a stroked shape (mm): positive values are dashes, negative
    /// values gaps, zeros dots; empty for a continuous line.
    pub dashes: Vec<f64>,
    /// The shape.
    pub shape: Shape,
}

/// A layer of a sheet.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SheetLayer {
    /// The layer name.
    pub name: String,
    /// Shown when the file opens.
    pub visible: bool,
}

/// One drawing sheet as the PDF writer reads it.
#[derive(Clone, Debug, PartialEq)]
pub struct Sheet {
    /// The sheet (layout) name: the bookmark title.
    pub name: String,
    /// Sheet width (mm).
    pub width: f64,
    /// Sheet height (mm).
    pub height: f64,
    /// The sheet frame's box: x min, y min, x max, y max (mm); the whole sheet when
    /// absent.
    pub frame: Option<[f64; 4]>,
    /// The layers.
    pub layers: Vec<SheetLayer>,
    /// The content in drawing order.
    pub items: Vec<SheetItem>,
}

/// The interface the drawing model offers the PDF export.
pub trait DrawingSource {
    /// The number of sheets.
    fn sheet_count(&self) -> usize;
    /// One sheet's content.
    ///
    /// # Errors
    /// A sheet that cannot be produced.
    fn sheet(&self, index: usize) -> Result<Sheet>;
    /// The active sheet's index.
    fn active_sheet(&self) -> usize;
    /// The sheets selected in the interface.
    fn selected_sheets(&self) -> Vec<usize> {
        Vec::new()
    }
}

/// The sheets an export writes, in sheet order.
///
/// # Errors
/// An invalid range.
pub fn sheets_to_write(
    source: &dyn DrawingSource,
    options: &PdfExportOptions,
) -> Result<Vec<usize>> {
    let n = source.sheet_count();
    let active = source.active_sheet().min(n.saturating_sub(1));
    Ok(match options.sheets_to_export {
        PdfSheetsExport::All => (0..n).collect(),
        PdfSheetsExport::Current => vec![active],
        PdfSheetsExport::Selected => {
            let mut s: Vec<usize> = source
                .selected_sheets()
                .into_iter()
                .filter(|&i| i < n)
                .chain([active])
                .collect();
            s.sort_unstable();
            s.dedup();
            s
        }
        PdfSheetsExport::Range => parse_sheet_range(&options.sheet_range, n)?,
    })
}

/// How the plot window maps onto the page.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlotScale {
    /// 1:1 (the default).
    OneToOne,
    /// Paper units per drawing unit.
    Ratio(f64),
    /// Scaled to fit the page and centred.
    Fit,
}

/// The page setup of one sheet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PageSetup {
    /// The scale.
    pub scale: PlotScale,
    /// Shift of the plot window on the page (mm).
    pub offset: [f64; 2],
    /// Draw with line weights.
    pub line_weights: bool,
}

impl Default for PageSetup {
    fn default() -> Self {
        Self {
            scale: PlotScale::OneToOne,
            offset: [0.0, 0.0],
            line_weights: false,
        }
    }
}

/// The writer's settings: the plotter preset and publication switches.
#[derive(Clone, Debug, PartialEq)]
pub struct PdfSettings {
    /// The plotter settings (resolution, raster limits, layers, bookmarks).
    pub plotter: PlotterSettings,
    /// The document title (the `Title` entry); none when empty.
    pub title: String,
}

impl Default for PdfSettings {
    fn default() -> Self {
        Self {
            plotter: PdfPreset::HighQualityPrint.settings(),
            title: String::new(),
        }
    }
}

/// A PDF object store.
#[derive(Default)]
struct Doc {
    objects: Vec<Option<Vec<u8>>>,
}

impl Doc {
    fn reserve(&mut self) -> usize {
        self.objects.push(None);
        self.objects.len()
    }

    fn set(&mut self, id: usize, body: impl Into<Vec<u8>>) {
        self.objects[id - 1] = Some(body.into());
    }

    fn add(&mut self, body: impl Into<Vec<u8>>) -> usize {
        let id = self.reserve();
        self.set(id, body);
        id
    }

    fn stream(&mut self, dict: &str, data: &[u8]) -> usize {
        let z = deflate(data);
        let mut body =
            format!("<<{dict}/Filter/FlateDecode/Length {}>>\nstream\n", z.len()).into_bytes();
        body.extend_from_slice(&z);
        body.extend_from_slice(b"\nendstream");
        self.add(body)
    }

    fn finish(self, root: usize, info: usize) -> Vec<u8> {
        let mut out = b"%PDF-1.6\n%\xE2\xE3\xCF\xD3\n".to_vec();
        let mut offsets = Vec::with_capacity(self.objects.len());
        for (i, o) in self.objects.iter().enumerate() {
            offsets.push(out.len());
            let _ = writeln!(out, "{} 0 obj", i + 1);
            out.extend_from_slice(o.as_deref().unwrap_or(b"null"));
            out.extend_from_slice(b"\nendobj\n");
        }
        let xref = out.len();
        let _ = write!(
            out,
            "xref\n0 {}\n0000000000 65535 f \n",
            self.objects.len() + 1
        );
        for o in offsets {
            let _ = writeln!(out, "{o:010} 00000 n ");
        }
        let _ = write!(
            out,
            "trailer\n<</Size {}/Root {root} 0 R/Info {info} 0 R>>\nstartxref\n{xref}\n%%EOF\n",
            self.objects.len() + 1
        );
        out
    }
}

fn deflate(data: &[u8]) -> Vec<u8> {
    let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
    let _ = z.write_all(data);
    z.finish().unwrap_or_default()
}

/// A PDF text string: literal when printable ASCII, else UTF-16BE with a byte order mark.
fn text_string(s: &str) -> String {
    if s.chars().all(|c| (' '..='~').contains(&c)) {
        let mut out = String::from("(");
        for c in s.chars() {
            if matches!(c, '(' | ')' | '\\') {
                out.push('\\');
            }
            out.push(c);
        }
        out.push(')');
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

/// A PDF name with the characters a name cannot hold written as `#xx`.
fn name(s: &str) -> String {
    let mut out = String::from("/");
    for b in s.bytes() {
        if b.is_ascii_alphanumeric() || b"-_.+".contains(&b) {
            out.push(char::from(b));
        } else {
            let _ = write!(out, "#{b:02X}");
        }
    }
    out
}

/// The Windows-1252 codes 0x80–0x9F that hold characters.
const WIN_ANSI_HIGH: [(u8, char); 27] = [
    (0x80, '€'),
    (0x82, '‚'),
    (0x83, 'ƒ'),
    (0x84, '„'),
    (0x85, '…'),
    (0x86, '†'),
    (0x87, '‡'),
    (0x88, 'ˆ'),
    (0x89, '‰'),
    (0x8A, 'Š'),
    (0x8B, '‹'),
    (0x8C, 'Œ'),
    (0x8E, 'Ž'),
    (0x91, '\u{2018}'),
    (0x92, '\u{2019}'),
    (0x93, '\u{201C}'),
    (0x94, '\u{201D}'),
    (0x95, '•'),
    (0x96, '–'),
    (0x97, '—'),
    (0x98, '˜'),
    (0x99, '™'),
    (0x9A, 'š'),
    (0x9B, '›'),
    (0x9C, 'œ'),
    (0x9E, 'ž'),
    (0x9F, 'Ÿ'),
];

/// The Windows-1252 code of a character (`?` when it has none).
fn win_ansi(c: char) -> u8 {
    let u = u32::from(c);
    if (0x20..0x7F).contains(&u) || (0xA0..=0xFF).contains(&u) {
        return u as u8;
    }
    WIN_ANSI_HIGH
        .iter()
        .find(|(_, ch)| *ch == c)
        .map_or(b'?', |(b, _)| *b)
}

/// The character of a Windows-1252 code (`?` for codes without one).
fn from_win_ansi(b: u8) -> char {
    match b {
        0x20..=0x7E | 0xA0..=0xFF => char::from(b),
        _ => WIN_ANSI_HIGH
            .iter()
            .find(|(x, _)| *x == b)
            .map_or('?', |(_, c)| *c),
    }
}

/// Writes a number in points rounded to the vector resolution grid.
fn coord(v: f64) -> String {
    let step = 72.0 / f64::from(VECTOR_RESOLUTION);
    let q = (v / step).round() * step;
    let s = format!("{q:.4}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.into() }
}

fn num(v: f64) -> String {
    let s = format!("{v:.4}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.into() }
}

/// Font resources of one document: the standard faces used and the embedded TrueType
/// fonts.
#[derive(Default)]
struct Fonts {
    standard: Vec<(StandardFont, usize)>,
    embedded: Vec<(Arc<TrueTypeFont>, usize)>,
}

impl Fonts {
    /// The resource name and object of a text shape's font.
    fn get(&mut self, doc: &mut Doc, font: &TextFont) -> (String, usize) {
        let f = match font {
            TextFont::Standard(face) => {
                let i = match self.standard.iter().position(|(g, _)| g == face) {
                    Some(i) => i,
                    None => {
                        let id = doc.add(format!(
                            "<</Type/Font/Subtype/Type1/BaseFont/{}/Encoding/WinAnsiEncoding>>",
                            face.base_name()
                        ));
                        self.standard.push((*face, id));
                        self.standard.len() - 1
                    }
                };
                return (format!("S{i}"), self.standard[i].1);
            }
            TextFont::Embedded(f) => f,
        };
        if let Some(i) = self
            .embedded
            .iter()
            .position(|(g, _)| Arc::ptr_eq(g, f) || **g == **f)
        {
            return (format!("F{}", i + 1), self.embedded[i].1);
        }
        let file = doc.stream(&format!("/Length1 {}", f.data.len()), &f.data);
        let s = |v: i16| num(f.scale_1000(v));
        let flags = 32 + if f.italic_angle == 0.0 { 0 } else { 64 };
        let desc = doc.add(format!(
            "<</Type/FontDescriptor/FontName{}/Flags {flags}/FontBBox[{} {} {} {}]/ItalicAngle {}/Ascent {}/Descent {}/CapHeight {}/StemV 80/FontFile2 {file} 0 R>>",
            name(&f.postscript_name),
            s(f.bbox[0]),
            s(f.bbox[1]),
            s(f.bbox[2]),
            s(f.bbox[3]),
            num(f.italic_angle),
            s(f.ascent),
            s(f.descent),
            s(f.cap_height),
        ));
        let widths: Vec<String> = (32u8..=255)
            .map(|b| num(f.width_1000(from_win_ansi(b))))
            .collect();
        let id = doc.add(format!(
            "<</Type/Font/Subtype/TrueType/BaseFont{}/FirstChar 32/LastChar 255/Widths[{}]/Encoding/WinAnsiEncoding/FontDescriptor {desc} 0 R>>",
            name(&f.postscript_name),
            widths.join(" ")
        ));
        self.embedded.push((Arc::clone(f), id));
        (format!("F{}", self.embedded.len()), id)
    }
}

/// The page transform: page point = (sheet mm − window origin) × scale + offset.
#[derive(Clone, Copy, Debug)]
struct Placement {
    origin: [f64; 2],
    scale: f64,
    shift: [f64; 2],
}

impl Placement {
    fn pt(&self, p: [f64; 2]) -> [f64; 2] {
        [
            ((p[0] - self.origin[0]) * self.scale + self.shift[0]) * PT_PER_MM,
            ((p[1] - self.origin[1]) * self.scale + self.shift[1]) * PT_PER_MM,
        ]
    }

    fn len(&self, mm: f64) -> f64 {
        mm * self.scale * PT_PER_MM
    }
}

fn placement(sheet: &Sheet, setup: &PageSetup) -> Placement {
    let [x0, y0, x1, y1] = sheet.frame.unwrap_or([0.0, 0.0, sheet.width, sheet.height]);
    let (ww, wh) = ((x1 - x0).max(1e-9), (y1 - y0).max(1e-9));
    match setup.scale {
        PlotScale::OneToOne => Placement {
            origin: [x0, y0],
            scale: 1.0,
            shift: setup.offset,
        },
        PlotScale::Ratio(s) => Placement {
            origin: [x0, y0],
            scale: if s > 0.0 && s.is_finite() { s } else { 1.0 },
            shift: setup.offset,
        },
        PlotScale::Fit => {
            let s = (sheet.width / ww).min(sheet.height / wh);
            Placement {
                origin: [x0, y0],
                scale: s,
                shift: [
                    (sheet.width - ww * s) / 2.0 + setup.offset[0],
                    (sheet.height - wh * s) / 2.0 + setup.offset[1],
                ],
            }
        }
    }
}

/// Appends Bézier segments for a counter-clockwise arc (at most a quarter turn each).
fn arc_path(out: &mut String, pl: &Placement, c: [f64; 2], r: f64, a0: f64, a1: f64, first: bool) {
    let sweep = a1 - a0;
    let n = (sweep.abs() / std::f64::consts::FRAC_PI_2).ceil().max(1.0) as usize;
    let d = sweep / n as f64;
    let k = 4.0 / 3.0 * (d / 4.0).tan();
    let at = |a: f64| [c[0] + r * a.cos(), c[1] + r * a.sin()];
    let p0 = pl.pt(at(a0));
    let _ = writeln!(
        out,
        "{} {} {}",
        coord(p0[0]),
        coord(p0[1]),
        if first { "m" } else { "l" }
    );
    for i in 0..n {
        let (s, e) = (a0 + d * i as f64, a0 + d * (i + 1) as f64);
        let (ps, pe) = (at(s), at(e));
        let c1 = [ps[0] - k * r * s.sin(), ps[1] + k * r * s.cos()];
        let c2 = [pe[0] + k * r * e.sin(), pe[1] - k * r * e.cos()];
        let (c1, c2, pe) = (pl.pt(c1), pl.pt(c2), pl.pt(pe));
        let _ = writeln!(
            out,
            "{} {} {} {} {} {} c",
            coord(c1[0]),
            coord(c1[1]),
            coord(c2[0]),
            coord(c2[1]),
            coord(pe[0]),
            coord(pe[1])
        );
    }
}

/// The dash operator of a pattern in sheet millimetres: dashes and gaps by length, dots
/// as zero-length dashes (round caps draw them).
fn dash_op(pl: &Placement, dashes: &[f64]) -> String {
    let lengths: Vec<String> = dashes.iter().map(|d| num(pl.len(d.abs()))).collect();
    if lengths.is_empty() || dashes.iter().all(|d| *d == 0.0) {
        "[] 0 d".into()
    } else {
        format!("[{}] 0 d", lengths.join(" "))
    }
}

/// Box-filters an image of `channels` bytes per pixel down by an integer factor.
fn downsample(px: &[u8], w: usize, h: usize, channels: usize, f: usize) -> (Vec<u8>, usize, usize) {
    if f <= 1 {
        return (px[..w * h * channels].to_vec(), w, h);
    }
    let (nw, nh) = (w.div_ceil(f), h.div_ceil(f));
    let mut out = Vec::with_capacity(nw * nh * channels);
    for y in 0..nh {
        for x in 0..nw {
            let mut sum = vec![0u32; channels];
            let mut n = 0u32;
            for yy in y * f..((y + 1) * f).min(h) {
                for xx in x * f..((x + 1) * f).min(w) {
                    let i = (yy * w + xx) * channels;
                    for (c, s) in sum.iter_mut().enumerate() {
                        *s += u32::from(px.get(i + c).copied().unwrap_or(0));
                    }
                    n += 1;
                }
            }
            for s in sum {
                out.push((s / n.max(1)) as u8);
            }
        }
    }
    (out, nw, nh)
}

/// Writes sheets (with their page setups) as one PDF document.
///
/// # Errors
/// None at present beyond an empty sheet list.
pub fn write_pdf(sheets: &[(Sheet, PageSetup)], settings: &PdfSettings) -> Result<Vec<u8>> {
    if sheets.is_empty() {
        return Err(TranslatorError::invalid("no sheets to write"));
    }
    let p = &settings.plotter;
    let mut doc = Doc::default();
    let catalog = doc.reserve();
    let pages = doc.reserve();
    let mut fonts = Fonts::default();
    // Optional content groups, one per distinct layer name across sheets.
    let mut ocg_names: Vec<(String, bool)> = Vec::new();
    if p.include_layer {
        for (s, _) in sheets {
            for l in &s.layers {
                if !ocg_names.iter().any(|(n, _)| *n == l.name) {
                    ocg_names.push((l.name.clone(), l.visible));
                }
            }
        }
    }
    let ocgs: Vec<usize> = ocg_names
        .iter()
        .map(|(n, _)| doc.add(format!("<</Type/OCG/Name{}>>", text_string(n))))
        .collect();
    let mut page_ids = Vec::new();
    for (sheet, setup) in sheets {
        let pl = placement(sheet, setup);
        // Round caps and joins: dots of a dash pattern show as round dots.
        let mut content = String::from("1 J 1 j\n");
        let mut xobjects = String::new();
        let mut font_res = std::collections::BTreeMap::new();
        let mut props = String::new();
        let mut current_layer: Option<usize> = None;
        let close_layer = |content: &mut String, cur: &mut Option<usize>| {
            if cur.take().is_some() {
                content.push_str("EMC\n");
            }
        };
        for (k, item) in sheet.items.iter().enumerate() {
            let layer = item.layer.filter(|_| p.include_layer).and_then(|li| {
                let n = &sheet.layers.get(li)?.name;
                ocg_names.iter().position(|(m, _)| m == n)
            });
            if layer != current_layer {
                close_layer(&mut content, &mut current_layer);
                if let Some(g) = layer {
                    let _ = writeln!(content, "/OC /L{g} BDC");
                    if !props.contains(&format!("/L{g} ")) {
                        let _ = write!(props, "/L{g} {} 0 R", ocgs[g]);
                    }
                    current_layer = Some(g);
                }
            }
            let [r, g, b] = item.color.map(|c| num(f64::from(c) / 255.0));
            let lw = if setup.line_weights {
                pl.len(item.line_weight.max(0.0))
            } else {
                0.0
            };
            match &item.shape {
                Shape::Polyline { points, closed } => {
                    if points.len() < 2 {
                        continue;
                    }
                    let _ = writeln!(
                        content,
                        "{r} {g} {b} RG {} w {}",
                        num(lw),
                        dash_op(&pl, &item.dashes)
                    );
                    for (i, q) in points.iter().enumerate() {
                        let q = pl.pt(*q);
                        let _ = writeln!(
                            content,
                            "{} {} {}",
                            coord(q[0]),
                            coord(q[1]),
                            if i == 0 { "m" } else { "l" }
                        );
                    }
                    content.push_str(if *closed { "s\n" } else { "S\n" });
                }
                Shape::Arc {
                    center,
                    radius,
                    start,
                    end,
                } => {
                    let mut e = *end;
                    while e <= *start {
                        e += std::f64::consts::TAU;
                    }
                    let _ = writeln!(
                        content,
                        "{r} {g} {b} RG {} w {}",
                        num(lw),
                        dash_op(&pl, &item.dashes)
                    );
                    arc_path(&mut content, &pl, *center, *radius, *start, e, true);
                    content.push_str("S\n");
                }
                Shape::Fill { rings } => {
                    let _ = writeln!(content, "{r} {g} {b} rg");
                    for ring in rings.iter().filter(|r| r.len() >= 3) {
                        for (i, q) in ring.iter().enumerate() {
                            let q = pl.pt(*q);
                            let _ = writeln!(
                                content,
                                "{} {} {}",
                                coord(q[0]),
                                coord(q[1]),
                                if i == 0 { "m" } else { "l" }
                            );
                        }
                        content.push_str("h\n");
                    }
                    content.push_str("f*\n");
                }
                Shape::Text {
                    origin,
                    height,
                    rotation,
                    text,
                    font,
                } => {
                    if text.is_empty() {
                        continue;
                    }
                    let (fname, fid) = fonts.get(&mut doc, font);
                    font_res.insert(fname.clone(), fid);
                    // The text height is the cap height.
                    let cap_1000 = match font {
                        TextFont::Embedded(f) if f.cap_height > 0 => f.scale_1000(f.cap_height),
                        TextFont::Embedded(_) => 718.0,
                        TextFont::Standard(face) => face.cap_height(),
                    };
                    let size = pl.len(*height) * 1000.0 / cap_1000;
                    let o = pl.pt(*origin);
                    let (s, c) = rotation.sin_cos();
                    let mut bytes = String::new();
                    for ch in text.chars() {
                        let b = win_ansi(ch);
                        match b {
                            b'(' | b')' | b'\\' => {
                                bytes.push('\\');
                                bytes.push(char::from(b));
                            }
                            0x20..=0x7E => bytes.push(char::from(b)),
                            _ => {
                                let _ = write!(bytes, "\\{b:03o}");
                            }
                        }
                    }
                    let _ = writeln!(
                        content,
                        "BT {r} {g} {b} rg /{fname} {} Tf {} {} {} {} {} {} Tm ({bytes}) Tj ET",
                        num(size),
                        num(c),
                        num(s),
                        num(-s),
                        num(c),
                        coord(o[0]),
                        coord(o[1])
                    );
                }
                Shape::Image {
                    origin,
                    u,
                    v,
                    px_width,
                    px_height,
                    rgb,
                    alpha,
                } => {
                    let pixels = px_width * px_height;
                    if pixels == 0
                        || rgb.len() < pixels * 3
                        || alpha.as_ref().is_some_and(|a| a.len() < pixels)
                    {
                        continue;
                    }
                    // Limit the effective resolution to the raster limit, along the
                    // image's more finely sampled axis.
                    let (wu, wv) = (pl.len(u[0].hypot(u[1])), pl.len(v[0].hypot(v[1])));
                    let dpi = (*px_width as f64 / (wu / 72.0).max(1e-9))
                        .max(*px_height as f64 / (wv / 72.0).max(1e-9));
                    let limit = f64::from(p.raster_limit.max(1));
                    let f = if dpi > limit {
                        (dpi / limit).ceil() as usize
                    } else {
                        1
                    };
                    let (data, w, h) = downsample(rgb, *px_width, *px_height, 3, f);
                    let mask = alpha.as_ref().map(|a| {
                        let (m, _, _) = downsample(a, *px_width, *px_height, 1, f);
                        doc.stream(
                            &format!(
                                "/Type/XObject/Subtype/Image/Width {w}/Height {h}/ColorSpace/DeviceGray/BitsPerComponent 8"
                            ),
                            &m,
                        )
                    });
                    let smask = mask.map(|m| format!("/SMask {m} 0 R")).unwrap_or_default();
                    let im = doc.stream(
                        &format!(
                            "/Type/XObject/Subtype/Image/Width {w}/Height {h}/ColorSpace/DeviceRGB/BitsPerComponent 8{smask}"
                        ),
                        &data,
                    );
                    let _ = write!(xobjects, "/Im{k} {im} 0 R");
                    let o = pl.pt(*origin);
                    let _ = writeln!(
                        content,
                        "q {} {} {} {} {} {} cm /Im{k} Do Q",
                        num(pl.len(u[0])),
                        num(pl.len(u[1])),
                        num(pl.len(v[0])),
                        num(pl.len(v[1])),
                        coord(o[0]),
                        coord(o[1])
                    );
                }
            }
        }
        close_layer(&mut content, &mut current_layer);
        let stream = doc.stream("", content.as_bytes());
        let mut res = String::from("<<");
        if !font_res.is_empty() {
            res.push_str("/Font<<");
            for (n, id) in &font_res {
                let _ = write!(res, "/{n} {id} 0 R");
            }
            res.push_str(">>");
        }
        if !xobjects.is_empty() {
            let _ = write!(res, "/XObject<<{xobjects}>>");
        }
        if !props.is_empty() {
            let _ = write!(res, "/Properties<<{props}>>");
        }
        res.push_str(">>");
        let page = doc.add(format!(
            "<</Type/Page/Parent {pages} 0 R/MediaBox[0 0 {} {}]/Resources{res}/Contents {stream} 0 R>>",
            num(sheet.width * PT_PER_MM),
            num(sheet.height * PT_PER_MM)
        ));
        page_ids.push(page);
    }
    let kids: Vec<String> = page_ids.iter().map(|i| format!("{i} 0 R")).collect();
    doc.set(
        pages,
        format!(
            "<</Type/Pages/Kids[{}]/Count {}>>",
            kids.join(" "),
            page_ids.len()
        ),
    );
    let mut cat = format!("<</Type/Catalog/Pages {pages} 0 R");
    if p.create_bookmarks {
        let outlines = doc.reserve();
        let items: Vec<usize> = page_ids.iter().map(|_| doc.reserve()).collect();
        for (i, (&item, (sheet, _))) in items.iter().zip(sheets).enumerate() {
            let mut d = format!(
                "<</Title{}/Parent {outlines} 0 R/Dest[{} 0 R/Fit]",
                text_string(&sheet.name),
                page_ids[i]
            );
            if i > 0 {
                let _ = write!(d, "/Prev {} 0 R", items[i - 1]);
            }
            if let Some(n) = items.get(i + 1) {
                let _ = write!(d, "/Next {n} 0 R");
            }
            d.push_str(">>");
            doc.set(item, d);
        }
        doc.set(
            outlines,
            format!(
                "<</Type/Outlines/First {} 0 R/Last {} 0 R/Count {}>>",
                items[0],
                items[items.len() - 1],
                items.len()
            ),
        );
        let _ = write!(cat, "/Outlines {outlines} 0 R/PageMode/UseOutlines");
    }
    if !ocgs.is_empty() {
        let all: Vec<String> = ocgs.iter().map(|i| format!("{i} 0 R")).collect();
        let off: Vec<String> = ocgs
            .iter()
            .zip(&ocg_names)
            .filter(|(_, (_, v))| !v)
            .map(|(i, _)| format!("{i} 0 R"))
            .collect();
        let _ = write!(
            cat,
            "/OCProperties<</OCGs[{0}]/D<</Order[{0}]/OFF[{1}]>>>>",
            all.join(" "),
            off.join(" ")
        );
    }
    cat.push_str(">>");
    doc.set(catalog, cat);
    let mut info = format!("<</Producer{}", text_string(super::TOOLKIT));
    if !settings.title.is_empty() {
        let _ = write!(info, "/Title{}", text_string(&settings.title));
    }
    info.push_str(">>");
    let info = doc.add(info);
    Ok(doc.finish(catalog, info))
}

/// Exports a drawing to PDF: the sheets the options select, each on zero-margin media of
/// its own size, with the options' line-weight choice, as one file.
///
/// # Errors
/// An invalid range, a sheet the source cannot produce, or a write failure (file error
/// 6, not writable).
pub fn export(
    source: &dyn DrawingSource,
    options: &PdfExportOptions,
    settings: &PdfSettings,
) -> Result<PathBuf> {
    let picked = sheets_to_write(source, options)?;
    let setup = PageSetup {
        line_weights: options.use_line_weights,
        ..PageSetup::default()
    };
    let sheets = picked
        .into_iter()
        .map(|i| source.sheet(i).map(|s| (s, setup)))
        .collect::<Result<Vec<_>>>()?;
    let bytes = write_pdf(&sheets, settings)?;
    write_file(&options.filename, &bytes)?;
    Ok(options.filename.clone())
}

fn write_file(path: &Path, bytes: &[u8]) -> Result<()> {
    std::fs::write(path, bytes).map_err(|e| {
        TranslatorError::file(
            FileErrorCode::NotWritable,
            format!("{}: {e}", path.display()),
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Fixture(Vec<Sheet>, usize, Vec<usize>);

    impl DrawingSource for Fixture {
        fn sheet_count(&self) -> usize {
            self.0.len()
        }
        fn sheet(&self, i: usize) -> Result<Sheet> {
            self.0
                .get(i)
                .cloned()
                .ok_or_else(|| TranslatorError::invalid("sheet"))
        }
        fn active_sheet(&self) -> usize {
            self.1
        }
        fn selected_sheets(&self) -> Vec<usize> {
            self.2.clone()
        }
    }

    fn sheet(name: &str) -> Sheet {
        let font = Arc::new(TrueTypeFont::parse(super::super::ttf::test_font()).unwrap());
        Sheet {
            name: name.into(),
            width: 279.4,
            height: 215.9,
            frame: None,
            layers: vec![
                SheetLayer {
                    name: "Visible Edges".into(),
                    visible: true,
                },
                SheetLayer {
                    name: "Hidden".into(),
                    visible: false,
                },
            ],
            items: vec![
                SheetItem {
                    layer: Some(0),
                    color: [0, 0, 0],
                    line_weight: 0.35,
                    dashes: Vec::new(),
                    shape: Shape::Polyline {
                        points: vec![[10.0, 10.0], [100.0, 10.0], [100.0, 50.0]],
                        closed: true,
                    },
                },
                SheetItem {
                    layer: Some(1),
                    color: [255, 0, 0],
                    line_weight: 0.18,
                    dashes: vec![6.35, -3.175, 0.0, -3.175],
                    shape: Shape::Arc {
                        center: [150.0, 100.0],
                        radius: 20.0,
                        start: 0.0,
                        end: std::f64::consts::TAU,
                    },
                },
                SheetItem {
                    layer: None,
                    color: [0, 0, 255],
                    line_weight: 0.0,
                    dashes: Vec::new(),
                    shape: Shape::Fill {
                        rings: vec![vec![[200.0, 20.0], [240.0, 20.0], [220.0, 60.0]]],
                    },
                },
                SheetItem {
                    layer: Some(0),
                    color: [0, 0, 0],
                    line_weight: 0.0,
                    dashes: Vec::new(),
                    shape: Shape::Text {
                        origin: [20.0, 180.0],
                        height: 5.0,
                        rotation: 0.0,
                        text: format!("{name} (A)"),
                        font: TextFont::default(),
                    },
                },
                SheetItem {
                    layer: Some(0),
                    color: [0, 0, 0],
                    line_weight: 0.0,
                    dashes: Vec::new(),
                    shape: Shape::Text {
                        origin: [20.0, 160.0],
                        height: 5.0,
                        rotation: 0.3,
                        text: "AB".into(),
                        font: TextFont::Embedded(font),
                    },
                },
                SheetItem {
                    layer: None,
                    color: [0, 0, 0],
                    line_weight: 0.0,
                    dashes: Vec::new(),
                    shape: Shape::Image {
                        origin: [200.0, 150.0],
                        u: [25.4, 0.0],
                        v: [0.0, 25.4],
                        px_width: 1000,
                        px_height: 2,
                        rgb: vec![128; 6000],
                        alpha: Some(vec![255; 2000]),
                    },
                },
            ],
        }
    }

    /// The decompressed streams of a file, in object order.
    fn streams(pdf: &[u8]) -> Vec<Vec<u8>> {
        let mut out = Vec::new();
        let mut at = 0;
        while let Some(i) = find(&pdf[at..], b">>\nstream\n") {
            let start = at + i + 10;
            let dict_len = rfind(&pdf[..start], b"/Length ").unwrap() + 8;
            let digits: String = pdf[dict_len..]
                .iter()
                .take_while(|b| b.is_ascii_digit())
                .map(|&b| char::from(b))
                .collect();
            let len: usize = digits.parse().unwrap();
            let mut z = Vec::new();
            std::io::Read::read_to_end(
                &mut flate2::read::ZlibDecoder::new(&pdf[start..start + len]),
                &mut z,
            )
            .unwrap();
            out.push(z);
            at = start + len;
        }
        out
    }

    fn rfind(h: &[u8], n: &[u8]) -> Option<usize> {
        h.windows(n.len()).rposition(|w| w == n)
    }

    fn find(h: &[u8], n: &[u8]) -> Option<usize> {
        h.windows(n.len()).position(|w| w == n)
    }

    #[test]
    fn sheet_ranges() {
        assert_eq!(parse_sheet_range("1-3", 5).unwrap(), vec![0, 1, 2]);
        assert_eq!(parse_sheet_range("1-2,5", 5).unwrap(), vec![0, 1, 4]);
        assert_eq!(parse_sheet_range("5, 1 ,1", 5).unwrap(), vec![0, 4]);
        for bad in ["", "0", "6", "3-1", "a", "1-", "1,,2", "-2"] {
            let e = parse_sheet_range(bad, 5).unwrap_err();
            assert_eq!(e.message_id, Some(INVALID_SHEET_RANGE_MESSAGE), "{bad}");
        }
        let mut o = PdfExportOptions::new("x.pdf").unwrap();
        assert!(o.use_line_weights && !o.open_pdf);
        assert_eq!(o.sheets_to_export, PdfSheetsExport::All);
        assert!(o.set_sheet_range("9", 2).is_err());
        assert_eq!(o.sheets_to_export, PdfSheetsExport::All);
        o.set_sheet_range("2", 2).unwrap();
        assert_eq!(o.sheets_to_export, PdfSheetsExport::Range);
        assert!(PdfSheetsExport::from_value(4).is_err());
        assert_eq!(
            PdfSheetsExport::from_value(2).unwrap(),
            PdfSheetsExport::Current
        );
        assert!(PdfExportOptions::new("").is_err());
    }

    #[test]
    fn sheet_selection_modes() {
        let f = Fixture(vec![sheet("S1"), sheet("S2"), sheet("S3")], 1, vec![2]);
        let mut o = PdfExportOptions::new("x.pdf").unwrap();
        assert_eq!(sheets_to_write(&f, &o).unwrap(), vec![0, 1, 2]);
        o.sheets_to_export = PdfSheetsExport::Current;
        assert_eq!(sheets_to_write(&f, &o).unwrap(), vec![1]);
        o.sheets_to_export = PdfSheetsExport::Selected;
        // The active sheet is always part of the selection.
        assert_eq!(sheets_to_write(&f, &o).unwrap(), vec![1, 2]);
        o.set_sheet_range("1,3", 3).unwrap();
        assert_eq!(sheets_to_write(&f, &o).unwrap(), vec![0, 2]);
    }

    #[test]
    fn document_structure() {
        let pdf = write_pdf(
            &[
                (
                    sheet("Sheet1"),
                    PageSetup {
                        line_weights: true,
                        ..PageSetup::default()
                    },
                ),
                (sheet("Sheet2"), PageSetup::default()),
            ],
            &PdfSettings::default(),
        )
        .unwrap();
        let text = String::from_utf8_lossy(&pdf);
        assert!(text.starts_with("%PDF-1.6"));
        assert_eq!(text.matches("/Type/Page/").count(), 2);
        assert!(text.contains("/Count 2"));
        // One bookmark per sheet, titled after the sheet.
        assert!(text.contains("/Title(Sheet1)") && text.contains("/Title(Sheet2)"));
        assert!(text.contains("/PageMode/UseOutlines"));
        // Layers as optional content; the hidden layer starts off.
        assert_eq!(text.matches("/Type/OCG").count(), 2);
        let off = text.split("/OFF[").nth(1).unwrap();
        assert!(off.starts_with(|c: char| c.is_ascii_digit()));
        // ANSI A landscape media.
        assert!(text.contains("/MediaBox[0 0 792 612]"));
        // Real text: the standard font and the embedded TrueType font.
        assert!(text.contains("/BaseFont/Helvetica"));
        assert!(text.contains("/Subtype/TrueType/BaseFont/TestSans"));
        assert!(text.contains("/FontFile2"));
        let s = streams(&pdf);
        let page1 = s
            .iter()
            .map(|b| String::from_utf8_lossy(b).into_owned())
            .find(|c| c.contains("(Sheet1 \\(A\\)) Tj"))
            .unwrap();
        assert!(page1.contains("/OC /L0 BDC") && page1.contains("/OC /L1 BDC"));
        assert!(page1.contains("EMC"));
        // Line weights on page 1: 0.35 mm = 0.9921 pt.
        assert!(page1.contains("0 0 0 RG 0.9921 w"), "{page1}");
        // Standard faces are referenced, not embedded.
        assert!(page1.contains("/S0 "));
        // Full circle as four Bézier segments.
        assert_eq!(page1.matches(" c\n").count(), 4);
        assert!(page1.contains("f*"));
        let page2 = s
            .iter()
            .map(|b| String::from_utf8_lossy(b).into_owned())
            .find(|c| c.contains("(Sheet2 \\(A\\)) Tj"))
            .unwrap();
        assert!(page2.contains("0 0 0 RG 0 w"));
        // The 1000 px image over one inch is limited to 600 dpi: 2× reduction to 500 px,
        // with its opacity as a soft mask of the same size.
        assert!(text.contains("/Width 500/Height 1/ColorSpace/DeviceRGB/BitsPerComponent 8/SMask"));
        assert!(text.contains("/Width 500/Height 1/ColorSpace/DeviceGray"));
        assert!(
            page1.contains("q 72 0 0 72 566.925 425.19 cm /Im5 Do Q"),
            "{page1}"
        );
        // Dash patterns: dashes and gaps by length, dots as zero-length dashes with round
        // caps; continuous lines reset the pattern.
        assert!(page1.starts_with("1 J 1 j\n"));
        assert!(
            page1.contains("1 0 0 RG 0.5102 w [18 9 0 9] 0 d"),
            "{page1}"
        );
        assert!(page1.contains("0 0 0 RG 0.9921 w [] 0 d"));
    }

    #[test]
    fn page_placement() {
        let mut s = sheet("S");
        s.frame = Some([10.0, 10.0, 110.0, 60.0]);
        let one = placement(&s, &PageSetup::default());
        assert_eq!(one.pt([10.0, 10.0]), [0.0, 0.0]);
        let fit = placement(
            &s,
            &PageSetup {
                scale: PlotScale::Fit,
                ..PageSetup::default()
            },
        );
        // 100 × 50 window on 279.4 × 215.9: scale 2.794, centred vertically.
        assert!((fit.scale - 2.794).abs() < 1e-9);
        let c = fit.pt([60.0, 35.0]);
        assert!((c[0] / PT_PER_MM - 139.7).abs() < 1e-9);
        assert!((c[1] / PT_PER_MM - 107.95).abs() < 1e-9);
        // Coordinates are on the vector grid.
        assert_eq!(coord(0.0151), "0.015");
        assert_eq!(coord(-0.001), "0");
    }

    #[test]
    fn win_ansi_round_trip() {
        for b in 0x20u8..=0xFF {
            let c = from_win_ansi(b);
            if c != '?' {
                assert_eq!(win_ansi(c), b, "{b:#x}");
            }
        }
        assert_eq!(win_ansi('€'), 0x80);
        assert_eq!(win_ansi('Ω'), b'?');
        assert_eq!(text_string("a(b)"), "(a\\(b\\))");
        assert_eq!(text_string("Ω"), "<FEFF03A9>");
        assert_eq!(name("Visible Edges"), "/Visible#20Edges");
    }

    #[test]
    fn export_writes_the_selected_sheets() {
        let dir = std::env::temp_dir().join(format!("cw-pdf-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let f = Fixture(vec![sheet("S1"), sheet("S2"), sheet("S3")], 0, vec![]);
        let mut o = PdfExportOptions::new(dir.join("d.pdf")).unwrap();
        o.set_sheet_range("2-3", 3).unwrap();
        let p = export(&f, &o, &PdfSettings::default()).unwrap();
        let bytes = std::fs::read(&p).unwrap();
        let text = String::from_utf8_lossy(&bytes);
        assert_eq!(text.matches("/Type/Page/").count(), 2);
        assert!(text.contains("/Title(S2)") && !text.contains("/Title(S1)"));
        let bad = PdfExportOptions::new(dir.join("missing").join("d.pdf")).unwrap();
        let e = export(&f, &bad, &PdfSettings::default()).unwrap_err();
        assert_eq!(
            e.kind,
            crate::error::ErrorKind::File(FileErrorCode::NotWritable)
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
