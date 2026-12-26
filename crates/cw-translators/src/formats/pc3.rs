//! Plotter configuration files (`.pc3`, translators-and-derivatives.md §8.2): the
//! compressed version-2 container, the JSON version-3 form, the brace-structured body and
//! the three PDF presets with their resolution and raster settings.
//!
//! Version 2 layout: a CRLF-terminated header line naming the version, the codec tag
//! (48 bytes together), the Adler-32 of the compressed bytes (offset 48), the
//! uncompressed size (52) and the compressed size (56), all little-endian, then a zlib
//! stream from offset 60 to the end of the file. The body is a tree of `key=value` lines
//! and `name{ … }` blocks with CRLF line ends.

use std::io::{Read, Write};

use crate::error::{FileErrorCode, Result, TranslatorError};

/// The header line of a compressed version-2 file.
pub const V2_HEADER: &str = "PIAFILEVERSION_2.0,PC3VER1,compress";
/// The codec tag after the header line.
pub const V2_CODEC: &str = "pmzlibcodec";
/// The header line of the JSON version-3 form.
pub const V3_HEADER: &str = "PIAFILEVERSION_3.0,json";
/// Where the zlib stream of a version-2 file starts.
pub const V2_DATA_OFFSET: usize = 60;

/// Adler-32 of `data` (RFC 1950).
#[must_use]
pub fn adler32(data: &[u8]) -> u32 {
    const MOD: u32 = 65_521;
    let (mut a, mut b) = (1u32, 0u32);
    // 5552 bytes is the longest run whose sums cannot overflow before the reduction.
    for chunk in data.chunks(5552) {
        for &x in chunk {
            a += u32::from(x);
            b += a;
        }
        a %= MOD;
        b %= MOD;
    }
    (b << 16) | a
}

/// One value of the body tree.
#[derive(Clone, Debug, PartialEq)]
pub enum Pc3Value {
    /// A `key=value` line; the text after `=` as written (quotes kept).
    Scalar(String),
    /// A `name{ … }` block.
    Block(Vec<(String, Pc3Value)>),
}

impl Pc3Value {
    /// A quoted string scalar.
    #[must_use]
    pub fn string(s: &str) -> Self {
        Self::Scalar(format!("\"{s}\""))
    }

    /// A `TRUE`/`FALSE` scalar.
    #[must_use]
    pub fn boolean(b: bool) -> Self {
        Self::Scalar(if b { "TRUE" } else { "FALSE" }.into())
    }

    /// A number scalar.
    #[must_use]
    pub fn number(v: impl std::fmt::Display) -> Self {
        Self::Scalar(v.to_string())
    }

    /// The entries of a block (empty for a scalar).
    #[must_use]
    pub fn entries(&self) -> &[(String, Pc3Value)] {
        match self {
            Self::Block(e) => e,
            Self::Scalar(_) => &[],
        }
    }

    /// The first entry named `key` of a block.
    #[must_use]
    pub fn get(&self, key: &str) -> Option<&Pc3Value> {
        self.entries()
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v)
    }

    /// The value at a `/`-separated path of block names.
    #[must_use]
    pub fn at(&self, path: &str) -> Option<&Pc3Value> {
        path.split('/').try_fold(self, |v, k| v.get(k))
    }

    /// A scalar's text with surrounding quotes removed.
    #[must_use]
    pub fn text(&self) -> Option<&str> {
        match self {
            Self::Scalar(s) => Some(
                s.strip_prefix('"')
                    .and_then(|t| t.strip_suffix('"'))
                    .unwrap_or(s),
            ),
            Self::Block(_) => None,
        }
    }

    /// A scalar read as a number.
    #[must_use]
    pub fn as_f64(&self) -> Option<f64> {
        self.text()?.trim().parse().ok()
    }

    /// A `TRUE`/`FALSE` scalar.
    #[must_use]
    pub fn as_bool(&self) -> Option<bool> {
        match self.text()? {
            "TRUE" => Some(true),
            "FALSE" => Some(false),
            _ => None,
        }
    }
}

/// Writes a body tree as CRLF text, one space of indent per level.
#[must_use]
pub fn write_body(entries: &[(String, Pc3Value)]) -> String {
    fn go(out: &mut String, entries: &[(String, Pc3Value)], depth: usize) {
        for (k, v) in entries {
            out.push_str(&" ".repeat(depth));
            match v {
                Pc3Value::Scalar(s) => {
                    out.push_str(k);
                    out.push('=');
                    out.push_str(s);
                    out.push_str("\r\n");
                }
                Pc3Value::Block(e) => {
                    out.push_str(k);
                    out.push_str("{\r\n");
                    go(out, e, depth + 1);
                    out.push_str(&" ".repeat(depth));
                    out.push_str("}\r\n");
                }
            }
        }
    }
    let mut out = String::new();
    go(&mut out, entries, 0);
    out
}

fn bad(msg: &str) -> TranslatorError {
    TranslatorError::file(FileErrorCode::InvalidFile, msg)
}

/// Parses a body tree (CRLF or LF line ends; indentation is not significant).
///
/// # Errors
/// An unbalanced brace or a line that is neither `key=value`, `name{` nor `}`.
pub fn parse_body(text: &str) -> Result<Vec<(String, Pc3Value)>> {
    let mut stack: Vec<(String, Vec<(String, Pc3Value)>)> = vec![(String::new(), Vec::new())];
    for raw in text.lines() {
        let line = raw.trim();
        if line.is_empty() {
            continue;
        }
        if line == "}" {
            if stack.len() < 2 {
                return Err(bad("unbalanced closing brace in a plotter configuration"));
            }
            let (name, entries) = stack.pop().unwrap_or_default();
            if let Some(top) = stack.last_mut() {
                top.1.push((name, Pc3Value::Block(entries)));
            }
        } else if let Some(name) = line.strip_suffix('{') {
            stack.push((name.trim().to_string(), Vec::new()));
        } else if let Some((k, v)) = line.split_once('=') {
            if let Some(top) = stack.last_mut() {
                top.1
                    .push((k.trim().to_string(), Pc3Value::Scalar(v.to_string())));
            }
        } else {
            return Err(bad("unreadable line in a plotter configuration"));
        }
    }
    if stack.len() != 1 {
        return Err(bad("unclosed block in a plotter configuration"));
    }
    Ok(stack.pop().map(|t| t.1).unwrap_or_default())
}

/// Writes a compressed version-2 file around a body text.
///
/// # Errors
/// A compression failure.
pub fn write_v2(body: &str) -> Result<Vec<u8>> {
    let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
    z.write_all(body.as_bytes())
        .map_err(|e| TranslatorError::failed(e.to_string()))?;
    let compressed = z
        .finish()
        .map_err(|e| TranslatorError::failed(e.to_string()))?;
    let size = |n: usize| {
        u32::try_from(n).map_err(|_| TranslatorError::failed("plotter configuration too large"))
    };
    let mut out = Vec::with_capacity(V2_DATA_OFFSET + compressed.len());
    out.extend_from_slice(V2_HEADER.as_bytes());
    out.extend_from_slice(b"\r\n");
    out.extend_from_slice(V2_CODEC.as_bytes());
    debug_assert_eq!(out.len(), 48);
    out.extend_from_slice(&adler32(&compressed).to_le_bytes());
    out.extend_from_slice(&size(body.len())?.to_le_bytes());
    out.extend_from_slice(&size(compressed.len())?.to_le_bytes());
    out.extend_from_slice(&compressed);
    Ok(out)
}

/// A read plotter configuration.
#[derive(Clone, Debug, PartialEq)]
pub enum Pc3File {
    /// A compressed version-2 file and its body tree.
    V2(Vec<(String, Pc3Value)>),
    /// A JSON version-3 file.
    V3(serde_json::Value),
}

fn le32(b: &[u8], at: usize) -> Result<u32> {
    b.get(at..at + 4)
        .and_then(|s| <[u8; 4]>::try_from(s).ok())
        .map(u32::from_le_bytes)
        .ok_or_else(|| bad("truncated plotter configuration header"))
}

/// Reads a plotter configuration of either version. The version-2 checksum and both
/// sizes are checked.
///
/// # Errors
/// An unknown header, a checksum or size mismatch, a broken zlib stream or body.
pub fn read(bytes: &[u8]) -> Result<Pc3File> {
    if let Some(rest) = bytes.strip_prefix(V3_HEADER.as_bytes()) {
        let json = serde_json::from_slice(rest.trim_ascii_start())
            .map_err(|e| bad(&format!("plotter configuration JSON: {e}")))?;
        return Ok(Pc3File::V3(json));
    }
    let mut head = Vec::from(V2_HEADER.as_bytes());
    head.extend_from_slice(b"\r\n");
    head.extend_from_slice(V2_CODEC.as_bytes());
    if !bytes.starts_with(&head) {
        return Err(TranslatorError::file(
            FileErrorCode::VersionNotSupported,
            "not a version-2 or version-3 plotter configuration",
        ));
    }
    let (sum, usize_, csize) = (le32(bytes, 48)?, le32(bytes, 52)?, le32(bytes, 56)?);
    let data = &bytes[V2_DATA_OFFSET.min(bytes.len())..];
    if data.len() != csize as usize {
        return Err(bad("compressed size does not match the file length"));
    }
    if adler32(data) != sum {
        return Err(bad("plotter configuration checksum mismatch"));
    }
    let mut body = String::new();
    flate2::read::ZlibDecoder::new(data)
        .read_to_string(&mut body)
        .map_err(|e| bad(&format!("plotter configuration stream: {e}")))?;
    if body.len() != usize_ as usize {
        return Err(bad("uncompressed size mismatch"));
    }
    Ok(Pc3File::V2(parse_body(&body)?))
}

/// The three PDF presets (§8.2 table).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PdfPreset {
    /// The general PDF preset: 600 dpi.
    DwgToPdf,
    /// The documentation preset: 1200 dpi.
    GeneralDocumentation,
    /// The print preset: 2400 dpi; the one sheet page setups use.
    HighQualityPrint,
}

/// The settings a preset carries (§8.2 `custom` table and common content).
#[derive(Clone, Debug, PartialEq)]
pub struct PlotterSettings {
    /// `Hardcopy_Resolution`, the physical and effective resolutions (dpi).
    pub resolution: u32,
    /// `Gradient_Limit` (dpi).
    pub gradient_limit: u32,
    /// `Raster_Limit` (dpi).
    pub raster_limit: u32,
    /// `Monochrome_Raster_Limit` (dpi).
    pub monochrome_raster_limit: u32,
    /// `Create_Bookmarks`.
    pub create_bookmarks: bool,
    /// `Thumbnail_Title`.
    pub thumbnail_title: bool,
    /// `Sheet_Links`.
    pub sheet_links: bool,
    /// `Rasterize_Geometry`.
    pub rasterize_geometry: bool,
    /// `View_New_File`.
    pub view_new_file: bool,
    /// `All_As_Geometry`.
    pub all_as_geometry: bool,
    /// `Capture`.
    pub capture: u32,
    /// `Font_Capture`.
    pub font_capture: bool,
    /// `Include_Layer`.
    pub include_layer: bool,
    /// `Resolution` (the index entry of the custom table).
    pub resolution_index: u32,
    /// `truetype_as_text`.
    pub truetype_as_text: bool,
    /// The default sheet: width and height in mm (landscape ANSI A).
    pub media_mm: (f64, f64),
    /// The printable bounds in mm: lower left and upper right.
    pub printable_mm: [f64; 4],
}

/// ANSI A, 11 × 8.5 in, in mm.
pub const ANSI_A_MM: (f64, f64) = (279.4, 215.9);
/// The printable bounds of the presets' default sheet.
pub const PRESET_PRINTABLE_MM: [f64; 4] = [5.79375, 17.79375, 273.60623, 198.10625];

impl PdfPreset {
    /// All three presets.
    pub const ALL: [Self; 3] = [
        Self::DwgToPdf,
        Self::GeneralDocumentation,
        Self::HighQualityPrint,
    ];

    /// The preset's file name.
    #[must_use]
    pub const fn file_name(self) -> &'static str {
        match self {
            Self::DwgToPdf => "DWG To PDF.pc3",
            Self::GeneralDocumentation => "PDF (General Documentation).pc3",
            Self::HighQualityPrint => "PDF (High Quality Print).pc3",
        }
    }

    /// The preset's settings.
    #[must_use]
    pub fn settings(self) -> PlotterSettings {
        let (resolution, gradient_limit, raster_limit) = match self {
            Self::DwgToPdf => (600, 600, 400),
            Self::GeneralDocumentation => (1200, 1200, 400),
            Self::HighQualityPrint => (2400, 2400, 600),
        };
        PlotterSettings {
            resolution,
            gradient_limit,
            raster_limit,
            monochrome_raster_limit: raster_limit,
            create_bookmarks: true,
            thumbnail_title: true,
            sheet_links: true,
            rasterize_geometry: false,
            view_new_file: true,
            all_as_geometry: false,
            capture: 2,
            font_capture: true,
            include_layer: true,
            resolution_index: 14,
            truetype_as_text: true,
            media_mm: ANSI_A_MM,
            printable_mm: PRESET_PRINTABLE_MM,
        }
    }
}

/// This crate's driver identity in the `meta` block.
pub const DRIVER_FAMILY: &str = "caddywompus PDF";

impl PlotterSettings {
    /// The body tree of a configuration with these settings: `meta`, `media` (with the
    /// sheet's size, description and bounds), `io`, `res_color_mem` and `custom`, in
    /// that order.
    #[must_use]
    pub fn body(&self) -> Vec<(String, Pc3Value)> {
        let e = |k: &str, v: Pc3Value| (k.to_string(), v);
        let b = |k: &str, v: Vec<(String, Pc3Value)>| (k.to_string(), Pc3Value::Block(v));
        let custom: Vec<(&str, Pc3Value)> = vec![
            ("Create_Bookmarks", Pc3Value::boolean(self.create_bookmarks)),
            ("Thumbnail_Title", Pc3Value::boolean(self.thumbnail_title)),
            ("Sheet_Links", Pc3Value::boolean(self.sheet_links)),
            (
                "Rasterize_Geometry",
                Pc3Value::boolean(self.rasterize_geometry),
            ),
            ("View_New_File", Pc3Value::boolean(self.view_new_file)),
            ("Custom_Raster_Resolution", Pc3Value::boolean(false)),
            ("Custom_DWF_Resolution", Pc3Value::boolean(false)),
            ("Custom_Monochrome_Resolution", Pc3Value::boolean(false)),
            ("Custom_Gradient_Resolution", Pc3Value::boolean(false)),
            ("Gradient_Limit", Pc3Value::number(self.gradient_limit)),
            (
                "Monochrome_Raster_Limit",
                Pc3Value::number(self.monochrome_raster_limit),
            ),
            ("Raster_Limit", Pc3Value::number(self.raster_limit)),
            ("All_As_Geometry", Pc3Value::boolean(self.all_as_geometry)),
            ("Capture", Pc3Value::number(self.capture)),
            ("Font_Capture", Pc3Value::boolean(self.font_capture)),
            ("Hardcopy_Resolution", Pc3Value::number(self.resolution)),
            ("Include_Layer", Pc3Value::boolean(self.include_layer)),
            ("Resolution", Pc3Value::number(self.resolution_index)),
        ];
        let custom = custom
            .into_iter()
            .enumerate()
            .map(|(i, (k, v))| {
                b(
                    &i.to_string(),
                    vec![e("name", Pc3Value::string(k)), e("value", v)],
                )
            })
            .collect();
        let [llx, lly, urx, ury] = self.printable_mm;
        vec![
            b(
                "meta",
                vec![
                    e("canonical_family_name", Pc3Value::string(DRIVER_FAMILY)),
                    e("canonical_model_name", Pc3Value::string("pdf")),
                    e("file_only", Pc3Value::boolean(true)),
                    e("truetype_as_text", Pc3Value::boolean(self.truetype_as_text)),
                ],
            ),
            b(
                "media",
                vec![b(
                    "size",
                    vec![
                        e("name", Pc3Value::string("ANSI_A")),
                        e("landscape_mode", Pc3Value::boolean(true)),
                        b(
                            "media_description",
                            vec![
                                b(
                                    "media_bounds",
                                    vec![
                                        e("urx", Pc3Value::number(self.media_mm.0)),
                                        e("ury", Pc3Value::number(self.media_mm.1)),
                                    ],
                                ),
                                b(
                                    "printable_bounds",
                                    vec![
                                        e("llx", Pc3Value::number(llx)),
                                        e("lly", Pc3Value::number(lly)),
                                        e("urx", Pc3Value::number(urx)),
                                        e("ury", Pc3Value::number(ury)),
                                    ],
                                ),
                            ],
                        ),
                    ],
                )],
            ),
            b(
                "io",
                vec![
                    e("type", Pc3Value::number(2)),
                    e("pathname", Pc3Value::string("")),
                    e("allsysvalid", Pc3Value::boolean(false)),
                    e("plot_to_file", Pc3Value::boolean(true)),
                ],
            ),
            b(
                "res_color_mem",
                vec![
                    e("color_depth", Pc3Value::number(24)),
                    e("color_mode", Pc3Value::string("RGB")),
                    b(
                        "resolution",
                        vec![
                            e("phys_resolution_x", Pc3Value::number(self.resolution)),
                            e("phys_resolution_y", Pc3Value::number(self.resolution)),
                            e("effective_resolution_x", Pc3Value::number(self.resolution)),
                            e("effective_resolution_y", Pc3Value::number(self.resolution)),
                        ],
                    ),
                ],
            ),
            b("custom", custom),
        ]
    }

    /// Reads the settings back from a body tree. Absent entries keep the values of
    /// `fallback`.
    #[must_use]
    pub fn from_body(body: &[(String, Pc3Value)], fallback: &Self) -> Self {
        let root = Pc3Value::Block(body.to_vec());
        let mut s = fallback.clone();
        for (_, entry) in root
            .get("custom")
            .map(Pc3Value::entries)
            .unwrap_or_default()
        {
            let (Some(name), Some(v)) = (
                entry.get("name").and_then(Pc3Value::text),
                entry.get("value"),
            ) else {
                continue;
            };
            let num = || v.as_f64().map(|x| x as u32);
            match name {
                "Create_Bookmarks" => {
                    s.create_bookmarks = v.as_bool().unwrap_or(s.create_bookmarks)
                }
                "Thumbnail_Title" => s.thumbnail_title = v.as_bool().unwrap_or(s.thumbnail_title),
                "Sheet_Links" => s.sheet_links = v.as_bool().unwrap_or(s.sheet_links),
                "Rasterize_Geometry" => {
                    s.rasterize_geometry = v.as_bool().unwrap_or(s.rasterize_geometry);
                }
                "View_New_File" => s.view_new_file = v.as_bool().unwrap_or(s.view_new_file),
                "Gradient_Limit" => s.gradient_limit = num().unwrap_or(s.gradient_limit),
                "Monochrome_Raster_Limit" => {
                    s.monochrome_raster_limit = num().unwrap_or(s.monochrome_raster_limit);
                }
                "Raster_Limit" => s.raster_limit = num().unwrap_or(s.raster_limit),
                "All_As_Geometry" => s.all_as_geometry = v.as_bool().unwrap_or(s.all_as_geometry),
                "Capture" => s.capture = num().unwrap_or(s.capture),
                "Font_Capture" => s.font_capture = v.as_bool().unwrap_or(s.font_capture),
                "Hardcopy_Resolution" => s.resolution = num().unwrap_or(s.resolution),
                "Include_Layer" => s.include_layer = v.as_bool().unwrap_or(s.include_layer),
                "Resolution" => s.resolution_index = num().unwrap_or(s.resolution_index),
                _ => {}
            }
        }
        if let Some(t) = root.at("meta/truetype_as_text").and_then(Pc3Value::as_bool) {
            s.truetype_as_text = t;
        }
        let mb = |k: &str| root.at(&format!("media/size/media_description/media_bounds/{k}"));
        if let (Some(w), Some(h)) = (
            mb("urx").and_then(Pc3Value::as_f64),
            mb("ury").and_then(Pc3Value::as_f64),
        ) {
            s.media_mm = (w, h);
        }
        s
    }
}

/// Media sizes for page setups (§8.2 runtime notes): width and height in mm in the
/// sheet's own orientation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SheetMedia {
    /// ANSI A (8.5 × 11 in).
    AnsiA,
    /// ANSI B (11 × 17 in).
    AnsiB,
    /// ANSI C (17 × 22 in).
    AnsiC,
    /// ANSI D (22 × 34 in).
    AnsiD,
    /// ANSI E (34 × 44 in).
    AnsiE,
    /// ISO A0.
    IsoA0,
    /// ISO A1.
    IsoA1,
    /// ISO A2.
    IsoA2,
    /// ISO A3.
    IsoA3,
    /// ISO A4.
    IsoA4,
}

impl SheetMedia {
    /// All sizes.
    pub const ALL: [Self; 10] = [
        Self::AnsiA,
        Self::AnsiB,
        Self::AnsiC,
        Self::AnsiD,
        Self::AnsiE,
        Self::IsoA0,
        Self::IsoA1,
        Self::IsoA2,
        Self::IsoA3,
        Self::IsoA4,
    ];

    /// Short and long side in mm.
    #[must_use]
    pub const fn sides_mm(self) -> (f64, f64) {
        match self {
            Self::AnsiA => (215.9, 279.4),
            Self::AnsiB => (279.4, 431.8),
            Self::AnsiC => (431.8, 558.8),
            Self::AnsiD => (558.8, 863.6),
            Self::AnsiE => (863.6, 1117.6),
            Self::IsoA0 => (841.0, 1189.0),
            Self::IsoA1 => (594.0, 841.0),
            Self::IsoA2 => (420.0, 594.0),
            Self::IsoA3 => (297.0, 420.0),
            Self::IsoA4 => (210.0, 297.0),
        }
    }

    /// The size whose sides match `w` × `h` mm (either orientation) within 0.5 mm, with
    /// the landscape flag.
    #[must_use]
    pub fn matching(w: f64, h: f64) -> Option<(Self, bool)> {
        Self::ALL.into_iter().find_map(|m| {
            let (s, l) = m.sides_mm();
            let close = |a: f64, b: f64| (a - b).abs() <= 0.5;
            if close(w, l) && close(h, s) {
                Some((m, true))
            } else if close(w, s) && close(h, l) {
                Some((m, false))
            } else {
                None
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorKind;

    #[test]
    fn adler32_known_values() {
        assert_eq!(adler32(b""), 1);
        assert_eq!(adler32(b"Wikipedia"), 0x11E6_0398);
        // Long input exercises the deferred reduction.
        let long = vec![0xFFu8; 100_000];
        let (mut a, mut b) = (1u64, 0u64);
        for &x in &long {
            a = (a + u64::from(x)) % 65_521;
            b = (b + a) % 65_521;
        }
        assert_eq!(adler32(&long), u32::try_from((b << 16) | a).unwrap());
    }

    #[test]
    fn v2_container_layout_and_round_trip() {
        for preset in PdfPreset::ALL {
            let s = preset.settings();
            let text = write_body(&s.body());
            assert!(text.contains("\r\n") && !text.replace("\r\n", "").contains('\n'));
            let bytes = write_v2(&text).unwrap();
            assert_eq!(&bytes[..37], b"PIAFILEVERSION_2.0,PC3VER1,compress\r\n");
            assert_eq!(&bytes[37..48], b"pmzlibcodec");
            let csize = u32::from_le_bytes(bytes[56..60].try_into().unwrap()) as usize;
            assert_eq!(bytes.len(), 60 + csize);
            assert_eq!(
                u32::from_le_bytes(bytes[52..56].try_into().unwrap()) as usize,
                text.len()
            );
            assert_eq!(
                u32::from_le_bytes(bytes[48..52].try_into().unwrap()),
                adler32(&bytes[60..])
            );
            let Pc3File::V2(body) = read(&bytes).unwrap() else {
                panic!()
            };
            let back = PlotterSettings::from_body(&body, &PdfPreset::DwgToPdf.settings());
            assert_eq!(back, s);
            // Section order.
            let names: Vec<&str> = body.iter().map(|(k, _)| k.as_str()).collect();
            assert_eq!(names, ["meta", "media", "io", "res_color_mem", "custom"]);
        }
        let hq = PdfPreset::HighQualityPrint.settings();
        assert_eq!(
            (
                hq.resolution,
                hq.gradient_limit,
                hq.raster_limit,
                hq.monochrome_raster_limit
            ),
            (2400, 2400, 600, 600)
        );
        let gd = PdfPreset::GeneralDocumentation.settings();
        assert_eq!(
            (gd.resolution, gd.gradient_limit, gd.raster_limit),
            (1200, 1200, 400)
        );
    }

    #[test]
    fn corrupt_files_are_rejected() {
        let mut bytes = write_v2(&write_body(&PdfPreset::DwgToPdf.settings().body())).unwrap();
        let last = bytes.len() - 1;
        bytes[last] ^= 1;
        assert!(read(&bytes).is_err());
        bytes.pop();
        assert!(read(&bytes).is_err());
        assert_eq!(
            read(b"PIAFILEVERSION_9.9").unwrap_err().kind,
            ErrorKind::File(FileErrorCode::VersionNotSupported)
        );
        assert!(parse_body("a{\r\nb=1\r\n").is_err());
        assert!(parse_body("}\r\n").is_err());
    }

    #[test]
    fn v3_json_form() {
        let mut b = Vec::from(V3_HEADER.as_bytes());
        b.extend_from_slice(b"\r\n{\"resolution\":1200}");
        let Pc3File::V3(v) = read(&b).unwrap() else {
            panic!()
        };
        assert_eq!(v["resolution"], 1200);
    }

    #[test]
    fn media_matching() {
        assert_eq!(
            SheetMedia::matching(279.4, 215.9),
            Some((SheetMedia::AnsiA, true))
        );
        assert_eq!(
            SheetMedia::matching(297.0, 420.0),
            Some((SheetMedia::IsoA3, false))
        );
        assert_eq!(SheetMedia::matching(100.0, 100.0), None);
    }
}
