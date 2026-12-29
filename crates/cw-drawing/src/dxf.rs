//! A DXF writer for sheet display lists (release 2013, AC1027, text format, six decimal places).
//!
//! Everything goes to model space at 1:1 paper coordinates, in millimetres for ISO drawings
//! and inches for ASME drawings; paper space holds only the default empty layout. Each
//! display-list layer becomes a DXF layer, and each entity carries the stroke's line type,
//! true colour and the nearest standard line weight. Lines, arcs, circles and ellipses keep
//! their exact form; polylines become lightweight polylines, and splines become either
//! fit-point splines or polylines. Filled marks become solids (a fan of triangles beyond
//! four corners) and texts single-line texts. Raster images become image entities that
//! reference their file by name only; the caller copies each file next to the DXF
//! ([`image_files`]).

use std::collections::BTreeSet;
use std::fmt::Write as _;

use cw_math::Point2;

use crate::enums::LineTypes;
use crate::geometry2d::ViewGeometry;
use crate::render::{Primitive, SheetPicture, Stroke, TextAnchor, dash_pattern_mm};
use crate::settings::Color;

/// The length unit of a DXF file.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DxfUnits {
    /// Millimetres (ISO drawings).
    #[default]
    Millimeters,
    /// Inches (ASME drawings).
    Inches,
}

impl DxfUnits {
    /// Paper millimetres per file unit.
    #[must_use]
    pub fn mm_per_unit(self) -> f64 {
        match self {
            Self::Millimeters => 1.0,
            Self::Inches => 25.4,
        }
    }
}

/// DXF writer options.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DxfOptions {
    /// Write splines as spline entities (otherwise as polylines).
    pub splines_as_splines: bool,
    /// The file's length unit.
    pub units: DxfUnits,
    /// The drawing's line-type scale (`$LTSCALE`).
    pub line_type_scale: f64,
}

impl Default for DxfOptions {
    fn default() -> Self {
        Self {
            splines_as_splines: false,
            units: DxfUnits::Millimeters,
            line_type_scale: 1.0,
        }
    }
}

/// The name an image's CAD definition gives its file: the full path the image was inserted
/// from, as the reference saves its image definitions, or the file name for an image with
/// no recorded path (a generated one, or one kept by an older file).
#[must_use]
pub fn image_definition_name<'a>(
    name: &'a str,
    source: &'a std::path::Path,
) -> std::borrow::Cow<'a, str> {
    if source.as_os_str().is_empty() {
        name.into()
    } else {
        source.to_string_lossy()
    }
}

/// What tells one image definition from another: a placed image's exact source path, kept
/// as the path itself so that two paths whose bytes differ stay two definitions even when
/// they read alike as text (the reference's paths are wide strings, which never merge);
/// otherwise the image's name.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ImageDefKey {
    /// A placed image's source path.
    Source(std::path::PathBuf),
    /// An image without a recorded source, by its name.
    Name(String),
}

/// The identity of the image definition an image refers to.
#[must_use]
pub fn image_definition_key(name: &str, source: &std::path::Path) -> ImageDefKey {
    if source.as_os_str().is_empty() {
        ImageDefKey::Name(name.to_string())
    } else {
        ImageDefKey::Source(source.to_path_buf())
    }
}

/// One image definition a display list references.
#[derive(Clone, Debug)]
pub struct ImageDefinition {
    /// What makes it distinct from other definitions.
    pub key: ImageDefKey,
    /// The file name the definition records, as text.
    pub name: String,
    /// The image's bytes.
    pub data: std::sync::Arc<Vec<u8>>,
    /// Whether the drawing generated the image.
    pub generated: bool,
}

/// The image definitions a display list references, each distinct definition once (see
/// [`ImageDefKey`]), in the order the images first appear.
#[must_use]
pub fn image_definitions(pic: &SheetPicture) -> Vec<ImageDefinition> {
    let mut out: Vec<ImageDefinition> = Vec::new();
    for p in pic.primitives() {
        if let Primitive::Image {
            data,
            name,
            source,
            generated,
            ..
        } = p
            && !name.is_empty()
        {
            let key = image_definition_key(name, source);
            if !out.iter().any(|d| d.key == key) {
                out.push(ImageDefinition {
                    key,
                    name: image_definition_name(name, source).into_owned(),
                    data: data.clone(),
                    generated: *generated,
                });
            }
        }
    }
    out
}

/// The image definitions a display list references (see [`image_definitions`]): each
/// one's recorded file name, bytes and whether the drawing generated it.
#[must_use]
pub fn image_files(pic: &SheetPicture) -> Vec<(String, std::sync::Arc<Vec<u8>>, bool)> {
    image_definitions(pic)
        .into_iter()
        .map(|d| (d.name, d.data, d.generated))
        .collect()
}

/// A file an export puts next to the drawing for an image.
#[derive(Clone, Debug, PartialEq)]
pub enum Sidecar {
    /// An image's bytes written under its name: a generated image (written with the
    /// drawing), or a placed one kept by a file that did not record its source.
    Write {
        /// The file name.
        name: String,
        /// The bytes.
        data: std::sync::Arc<Vec<u8>>,
        /// Whether the drawing generated the image.
        generated: bool,
    },
    /// A placed image's source file copied under its own name.
    Copy {
        /// The file name in the export's folder.
        name: String,
        /// The source path.
        source: std::path::PathBuf,
    },
}

/// The files an export puts next to the drawing for its images, one per image definition
/// in the order the image dictionary walks its keys (see
/// [`crate::image::dictionary_order`]), as the reference copies them while iterating it: an image with a recorded source path has that file
/// copied under its own file name, as the reference copies each definition's source; an
/// image without one has its bytes written under its name. Copies are made one after
/// another by [`write_placed_sidecars`], so of two going to one file name the later
/// replaces the earlier.
#[must_use]
pub fn image_sidecars(pics: &[SheetPicture]) -> Vec<Sidecar> {
    let mut out: Vec<Option<Sidecar>> = Vec::new();
    let mut seen: Vec<ImageDefKey> = Vec::new();
    let mut seen_defs: Vec<String> = Vec::new();
    for pic in pics {
        for p in pic.primitives() {
            let Primitive::Image {
                data,
                name,
                source,
                generated,
                ..
            } = p
            else {
                continue;
            };
            if name.is_empty() {
                continue;
            }
            let key = image_definition_key(name, source);
            if seen.contains(&key) {
                continue;
            }
            seen.push(key);
            seen_defs.push(image_definition_name(name, source).into_owned());
            if source.as_os_str().is_empty() {
                out.push(Some(Sidecar::Write {
                    name: name.clone(),
                    data: data.clone(),
                    generated: *generated,
                }));
            } else {
                out.push(source.file_name().map(|file| Sidecar::Copy {
                    name: file.to_string_lossy().into_owned(),
                    source: source.clone(),
                }));
            }
        }
    }
    // the reference walks the image dictionary, so the files go in its key order
    let keys = crate::image::image_dictionary_keys(&seen_defs);
    crate::image::dictionary_order(&keys)
        .into_iter()
        .filter_map(|i| out[i].take())
        .collect()
}

/// Copies or writes the placed images' files into `folder` one after another, each
/// replacing the contents of a file of the same name, as the reference copies each image
/// definition's source with an overwriting copy: a source is read when its copy is made
/// (so an earlier copy into the folder is what a later source there holds), a link at the
/// target has the file it points to rewritten, a source that is the destination itself
/// (also through a link or a hard link) is left as it is, the copy keeps the source's
/// last-modified time, and a source that is not a readable regular file, a target that is not a
/// regular file (a pipe or a device could block), or a copy that fails is skipped.
/// Generated images are left to the caller, which writes them with the drawing.
pub fn write_placed_sidecars(sidecars: &[Sidecar], folder: &std::path::Path) {
    for s in sidecars {
        let target = match s {
            Sidecar::Write {
                generated: true, ..
            } => continue,
            Sidecar::Write { name, .. } | Sidecar::Copy { name, .. } => folder.join(name),
        };
        // the copy writes through what is at the target, as the reference's overwriting
        // copy does: a link's own file is rewritten. Anything there that is not a regular
        // file once links are followed (a pipe, a device) is left alone: opening it could
        // block.
        if std::fs::metadata(&target).is_ok_and(|m| !m.is_file()) {
            continue;
        }
        match s {
            Sidecar::Write { data, .. } => {
                let _ = std::fs::write(&target, data.as_slice());
            }
            Sidecar::Copy { source, .. } => copy_over(source, &target),
        }
    }
}

/// Copies `source` over `target` as the reference's overwriting copy does. The source is
/// opened first, then the target is opened for writing without truncating it (following a
/// link there, and without blocking on a pipe or device), and the opened target itself is
/// checked before anything is changed: it is left as it is when it is not a regular file,
/// when it is read-only (a read-only destination refuses the reference's copy, even for a
/// user whose rights would allow the write), or when it is the opened source file (the
/// same path, a link to it or a hard link to it, however it came to be so). Otherwise it is
/// truncated and filled by a streamed copy, so a source of any size goes through without
/// being held in memory. The target keeps its owner and permissions, except that a
/// read-only source makes the copy read-only too; and it takes the source's last-modified
/// time. A source that is not a regular file, or a copy that fails, is skipped.
fn copy_over(source: &std::path::Path, target: &std::path::Path) {
    let mut read = std::fs::OpenOptions::new();
    read.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt as _;
        read.custom_flags(libc_nonblock());
    }
    let Ok(mut from) = read.open(source) else {
        return;
    };
    let Ok(meta) = from.metadata() else {
        return;
    };
    if !meta.is_file() {
        return;
    }
    #[cfg(not(unix))]
    if same_path(source, target) {
        return;
    }
    // a file this copy creates is its own, whatever mode the process's file-creation mask
    // gives it (also the missing file a dangling link at the target names); only a
    // destination that was already there is checked for read-only
    let fresh = std::fs::metadata(target).is_err();
    let mut options = std::fs::OpenOptions::new();
    options.write(true).create(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt as _;
        options.custom_flags(libc_nonblock());
    }
    let Ok(mut to) = options.open(target) else {
        return;
    };
    let Ok(tmeta) = to.metadata() else {
        return;
    };
    if !tmeta.is_file() || (!fresh && tmeta.permissions().readonly()) || same_file(&meta, &tmeta) {
        return;
    }
    if to.set_len(0).is_err() || std::io::copy(&mut from, &mut to).is_err() {
        return;
    }
    if let Ok(modified) = meta.modified() {
        let _ = to.set_modified(modified);
    }
    if meta.permissions().readonly() {
        let mut p = tmeta.permissions();
        p.set_readonly(true);
        let _ = to.set_permissions(p);
    }
}

/// The open flag that keeps opening a pipe or a device from blocking.
#[cfg(unix)]
fn libc_nonblock() -> i32 {
    #[cfg(any(target_os = "linux", target_os = "android"))]
    {
        0o4000
    }
    #[cfg(not(any(target_os = "linux", target_os = "android")))]
    {
        0x0004
    }
}

/// Whether two opened files are one file.
#[cfg(unix)]
fn same_file(a: &std::fs::Metadata, b: &std::fs::Metadata) -> bool {
    use std::os::unix::fs::MetadataExt as _;
    a.dev() == b.dev() && a.ino() == b.ino()
}

/// Whether two opened files are one file (compared by path elsewhere).
#[cfg(not(unix))]
fn same_file(_a: &std::fs::Metadata, _b: &std::fs::Metadata) -> bool {
    false
}

/// Whether `source` and `target` name one file, for systems without file identities.
#[cfg(not(unix))]
fn same_path(source: &std::path::Path, target: &std::path::Path) -> bool {
    std::fs::canonicalize(source)
        .ok()
        .zip(std::fs::canonicalize(target).ok())
        .is_some_and(|(a, b)| a == b)
}

/// Gives every distinct image without a recorded source path a file name of its own across
/// the pictures an export writes (one with a source path is defined by that path):
/// an image whose name an earlier image with different contents already holds is renamed
/// with the first free suffix `_1`, `_2`, … before the extension (names compared without
/// regard to case); images with the same contents keep sharing one name. A suffixed name
/// is shortened to stay within a file name's 255 bytes. Files already in the folder the
/// export writes to are not consulted: as the reference export copies each image next to
/// the drawing under its own file name, an export replaces a file of that name.
pub fn unique_image_names(pics: &mut [SheetPicture]) {
    // every name an image already uses, so a new name never takes another image's
    let mut used: Vec<String> = Vec::new();
    for pic in pics.iter() {
        for p in pic.primitives() {
            if let Primitive::Image { name, .. } = p
                && !used.iter().any(|u| u.eq_ignore_ascii_case(name))
            {
                used.push(name.clone());
            }
        }
    }
    // (original name, contents) -> name in the export
    let mut seen: Vec<(String, std::sync::Arc<Vec<u8>>, String)> = Vec::new();
    for pic in pics.iter_mut() {
        for layer in &mut pic.layers {
            for p in &mut layer.primitives {
                let Primitive::Image {
                    name, data, source, ..
                } = p
                else {
                    continue;
                };
                // an image with a recorded source path is defined by that path
                if name.is_empty() || !source.is_empty() {
                    continue;
                }
                if let Some((_, _, given)) = seen.iter().find(|(n, d, _)| {
                    n.eq_ignore_ascii_case(name)
                        && (std::sync::Arc::ptr_eq(d, data) || d.as_slice() == data.as_slice())
                }) {
                    *name = given.clone();
                    continue;
                }
                let original = name.clone();
                if seen
                    .iter()
                    .any(|(n, _, _)| n.eq_ignore_ascii_case(&original))
                {
                    let mut k = 1u32;
                    let mut fresh = suffixed(&original, k);
                    while used.iter().any(|u| u.eq_ignore_ascii_case(&fresh)) {
                        k += 1;
                        fresh = suffixed(&original, k);
                    }
                    used.push(fresh.clone());
                    *name = fresh;
                }
                seen.push((original, data.clone(), name.clone()));
            }
        }
    }
}

/// `name` with `_k` before its extension, its stem (then, if that is not enough, its
/// extension) shortened at a character boundary so the file name stays within 255 bytes; a
/// folder part before the last `/` is kept.
fn suffixed(name: &str, k: u32) -> String {
    const LIMIT: usize = 255;
    let (dir, file) = match name.rfind('/') {
        Some(i) => (&name[..=i], &name[i + 1..]),
        None => ("", name),
    };
    let (stem, ext) = match file.rfind('.') {
        Some(i) if i > 0 => (&file[..i], &file[i..]),
        _ => (file, ""),
    };
    let mark = format!("_{k}");
    // the stem gives way first; an extension too long to leave room for the mark gives
    // way after it, from its end
    let room = LIMIT.saturating_sub(mark.len());
    let ext = floor(ext, room);
    let stem = floor(stem, room - ext.len());
    format!("{dir}{stem}{mark}{ext}")
}

/// The longest start of `s` at most `n` bytes long that ends at a character boundary.
fn floor(s: &str, n: usize) -> &str {
    let mut keep = s.len().min(n);
    while !s.is_char_boundary(keep) {
        keep -= 1;
    }
    &s[..keep]
}

/// The standard line weights of the format (hundredths of a millimetre).
const LINE_WEIGHTS: &[i32] = &[
    0, 5, 9, 13, 15, 18, 20, 25, 30, 35, 40, 50, 53, 60, 70, 80, 90, 100, 106, 120, 140, 158, 200,
    211,
];

/// The standard line weight closest to a width in millimetres.
#[must_use]
pub fn nearest_line_weight(width_mm: f64) -> i32 {
    let w = width_mm * 100.0;
    LINE_WEIGHTS
        .iter()
        .copied()
        .min_by(|a, b| {
            (f64::from(*a) - w)
                .abs()
                .total_cmp(&(f64::from(*b) - w).abs())
        })
        .unwrap_or(0)
}

/// The fixed line type and line weight (hundredths of a millimetre, -3 for the default) of
/// a drawing layer before any setting styles it. Every layer is colour 7.
#[must_use]
pub fn default_layer_style(name: &str) -> (&'static str, i32) {
    match name {
        "Visible" | "Bend Extents" => ("Continuous", 50),
        "Overlay" => ("ACAD_ISO04W100", 50),
        "Hidden" | "Hidden Narrow" => ("HIDDEN2", 25),
        "Smart Centers" | "Bend Center" => ("CENTER2", 25),
        "Reference" | "Tweak Trail" => ("PHANTOM2", 25),
        "Crop Outlines" => ("ZIGZAG", 25),
        "Visible Narrow"
        | "Hatching"
        | "Breakout Section"
        | "Annotations"
        | "HoleIds"
        | "View Labels"
        | "Notes"
        | "Leaders"
        | "Bend Notes"
        | "Hole Notes"
        | "Detail Boundary"
        | "Section Lines"
        | "Break Lines"
        | "Custom Tables"
        | "Hole Tables"
        | "Origin Marker"
        | "Revision Tables"
        | "Revision Markers"
        | "Revision Clouds"
        | "BendIds"
        | "Parts Lists"
        | "Balloons"
        | "Bend Tables"
        | "FD_Dimensions"
        | "Edge Extensions"
        | "Crop Window"
        | "Crop Preview"
        | "Configuration Tables"
        | "GD&T Symbols" => ("Continuous", 25),
        // Exact spellings only: the templates' BORDER, TITLEBLOCK and Titleblock keep the
        // default weight.
        "Border" => ("Continuous", 25),
        "TitleBlock" => ("Continuous", 35),
        _ => ("Continuous", -3),
    }
}

/// Layer names may not hold `<>/\":;?*|=,` characters: they become underscores.
pub fn layer_name(name: &str) -> String {
    name.chars()
        .map(|c| {
            if "<>/\\\":;?*|=,`".contains(c) {
                '_'
            } else {
                c
            }
        })
        .collect()
}

fn true_color(c: Color) -> u32 {
    (u32::from(c.r) << 16) | (u32::from(c.g) << 8) | u32::from(c.b)
}

/// An image entity written to the entities section: its handle, its reactor's handle and
/// the handle of its definition.
struct PlacedImage {
    entity: String,
    reactor: String,
    definition: String,
}

struct Writer {
    out: String,
    next_handle: u64,
    /// File units per paper millimetre.
    k: f64,
    images: Vec<PlacedImage>,
}

/// A spline's knot tolerance, and its control-point and fit tolerance, as the reference's
/// own spline export writes them (groups 42, 43 and 44).
const KNOT_TOLERANCE: f64 = 1e-9;
const POINT_TOLERANCE: f64 = 1e-10;

/// The precision the reference export writes its drawings at: `dxfOut` with 6 places.
const FILE_PRECISION: i32 = 6;

/// The precision the reference writes a spline's knots, weights, tolerances and points at.
const SPLINE_PRECISION: i32 = 16;

/// A small positive tolerance at the spline precision: 1e-9 is `0.000000001`.
fn format_tolerance(v: f64) -> String {
    crate::dxf_real::format(v, SPLINE_PRECISION)
}

/// A real number at the file's precision of six places, trailing zeros dropped (one kept
/// after the point).
fn format_real(v: f64) -> String {
    crate::dxf_real::format(v, FILE_PRECISION)
}

/// A value as an ASCII DXF file holds it: a control character (U+0001 to U+001F) as `^`
/// followed by the character plus 0x40 (a line break as `^J`), and `^` itself as `^ `, as
/// DXF writers write string values. Numbers hold neither, so every value can pass
/// through this.
#[must_use]
pub fn escape_text(value: &str) -> std::borrow::Cow<'_, str> {
    if !value
        .chars()
        .any(|c| c == '^' || ('\u{1}'..='\u{1f}').contains(&c))
    {
        return value.into();
    }
    let mut out = String::with_capacity(value.len() + 2);
    for c in value.chars() {
        match c {
            '^' => out.push_str("^ "),
            '\u{1}'..='\u{1f}' => {
                out.push('^');
                out.push(char::from(c as u8 + 0x40));
            }
            _ => out.push(c),
        }
    }
    out.into()
}

pub use crate::mif::convert_from_mif_cif;

/// The factor DXF angles (codes 50–59) are converted by: the writer multiplies radians by
/// it and the reader divides degrees by it, so an angle read back has the bits written.
pub const DEGREES_PER_RADIAN: f64 = 57.295_779_513_082_32;

/// True for the group codes whose values are strings, which a DXF reader decodes
/// with [`unescape_text`] and then [`convert_from_mif_cif`]: 0 to 9, 100 to 109, 300 to
/// 369, 390 to 399, 410 to 419, 430 to 439, 470 to 479 and 1000 to 1009.
#[must_use]
pub fn is_text_group(code: i32) -> bool {
    matches!(code / 10, 0 | 10 | 30..=36 | 39 | 41 | 43 | 47 | 100) && code >= 0
}

/// A string value as a DXF reader decodes it: `^ ` is `^`, and `^` followed by any
/// other character is that character minus 0x40. `None` when the value ends in a lone `^`,
/// which the reader refuses.
#[must_use]
pub fn unescape_text(value: &str) -> Option<std::borrow::Cow<'_, str>> {
    if !value.contains('^') {
        return Some(value.into());
    }
    let mut out = String::with_capacity(value.len());
    let mut chars = value.chars();
    while let Some(c) = chars.next() {
        if c != '^' {
            out.push(c);
            continue;
        }
        let next = chars.next()?;
        out.push(if next == ' ' {
            '^'
        } else {
            char::from_u32(u32::from(next).wrapping_sub(0x40) & 0xffff).unwrap_or(next)
        });
    }
    Some(out.into())
}

impl Writer {
    fn new(next_handle: u64, k: f64) -> Self {
        Self {
            out: String::new(),
            next_handle,
            k,
            images: Vec::new(),
        }
    }

    fn pair(&mut self, code: i32, value: impl std::fmt::Display) {
        let value = value.to_string();
        // an ASCII DXF file ends every line with a carriage return and a line feed
        let _ = write!(self.out, "{code:>3}\r\n{}\r\n", escape_text(&value));
    }

    fn tolerance(&mut self, code: i32, v: f64) {
        self.pair(code, format_tolerance(v));
    }

    fn real(&mut self, code: i32, v: f64) {
        self.pair(code, format_real(v));
    }

    /// A length given in paper millimetres, written in file units.
    fn len(&mut self, code: i32, v: f64) {
        self.real(code, v * self.k);
    }

    /// A point given in paper millimetres, written in file units.
    fn point(&mut self, code: i32, p: Point2) {
        self.len(code, p.x);
        self.len(code + 10, p.y);
        self.real(code + 20, 0.0);
    }

    /// A real at the spline precision.
    fn real16(&mut self, code: i32, v: f64) {
        self.pair(code, crate::dxf_real::format(v, SPLINE_PRECISION));
    }

    /// A point already in file units, at the spline precision.
    fn file_point16(&mut self, code: i32, p: [f64; 3]) {
        self.real16(code, p[0]);
        self.real16(code + 10, p[1]);
        self.real16(code + 20, p[2]);
    }

    /// A point given in paper millimetres, in file units at the spline precision.
    fn point16(&mut self, code: i32, p: Point2) {
        self.real16(code, p.x * self.k);
        self.real16(code + 10, p.y * self.k);
        self.real16(code + 20, 0.0);
    }

    fn handle(&mut self) -> String {
        let h = format!("{:X}", self.next_handle);
        self.next_handle += 1;
        h
    }
}

/// Handles fixed by the writer for the objects other objects point at.
struct Fixed {
    model_record: String,
    paper_record: String,
    model_layout: String,
    paper_layout: String,
    root_dict: String,
    layout_dict: String,
    group_dict: String,
    image_dict: String,
    raster_vars: String,
    /// One definition per distinct image file name: name, handle, pixel size.
    image_defs: Vec<(String, String, (u32, u32), ImageDefKey)>,
}

/// Writes one display list as a DXF document.
#[must_use]
pub fn write_dxf(pic: &SheetPicture, options: &DxfOptions) -> String {
    let k = 1.0 / options.units.mm_per_unit();
    let mut w = Writer::new(0x20, k);
    let mut fixed = Fixed {
        model_record: w.handle(),
        paper_record: w.handle(),
        model_layout: w.handle(),
        paper_layout: w.handle(),
        root_dict: w.handle(),
        layout_dict: w.handle(),
        group_dict: w.handle(),
        image_dict: w.handle(),
        raster_vars: w.handle(),
        image_defs: Vec::new(),
    };
    for d in image_definitions(pic) {
        if let Some(size) = crate::image::image_pixel_size(&d.data) {
            let h = w.handle();
            fixed.image_defs.push((d.name, h, size, d.key));
        }
    }
    let mut line_types: BTreeSet<&'static str> = BTreeSet::new();
    let mut patterns: Vec<(&'static str, &'static [f64])> = Vec::new();
    for p in pic.primitives() {
        if let Primitive::Shape { stroke, .. } = p
            && stroke.line_type != LineTypes::Continuous
            && line_types.insert(stroke.line_type.engine_name())
        {
            patterns.push((
                stroke.line_type.engine_name(),
                dash_pattern_mm(stroke.line_type),
            ));
        }
    }
    // Line types the layer defaults name, for layers that carry no stroke.
    for l in &pic.layers {
        if let Some(t) = LineTypes::from_engine_name(default_layer_style(&layer_name(&l.name)).0)
            && t != LineTypes::Continuous
            && line_types.insert(t.engine_name())
        {
            patterns.push((t.engine_name(), dash_pattern_mm(t)));
        }
    }
    let mut entities = Writer::new(0, k);
    let mut handles = w.next_handle;
    for layer in &pic.layers {
        let name = layer_name(&layer.name);
        for p in &layer.primitives {
            entities.next_handle = handles;
            write_entity(&mut entities, &fixed, &name, p, options);
            handles = entities.next_handle;
        }
    }
    w.next_handle = handles;
    let placed = std::mem::take(&mut entities.images);
    let inches = options.units == DxfUnits::Inches;

    // Header.
    w.pair(0, "SECTION");
    w.pair(2, "HEADER");
    w.pair(9, "$ACADVER");
    w.pair(1, "AC1027");
    w.pair(9, "$DWGCODEPAGE");
    w.pair(3, "ANSI_1252");
    w.pair(9, "$INSUNITS");
    w.pair(70, if inches { 1 } else { 4 });
    w.pair(9, "$MEASUREMENT");
    w.pair(70, i32::from(!inches));
    w.pair(9, "$LUNITS");
    w.pair(70, 2);
    w.pair(9, "$LUPREC");
    w.pair(70, 4);
    w.pair(9, "$AUPREC");
    w.pair(70, 0);
    w.pair(9, "$LTSCALE");
    w.real(40, options.line_type_scale);
    w.pair(9, "$CELTSCALE");
    w.real(40, 1.0);
    w.pair(9, "$MSLTSCALE");
    w.pair(70, 1);
    w.pair(9, "$PSLTSCALE");
    w.pair(70, 1);
    w.pair(9, "$TILEMODE");
    w.pair(70, 1);
    w.pair(9, "$THICKNESS");
    w.real(40, 0.0);
    w.pair(9, "$EXTMIN");
    w.point(10, Point2::ORIGIN);
    w.pair(9, "$EXTMAX");
    w.point(10, Point2::new(pic.width, pic.height));
    w.pair(9, "$LIMMIN");
    w.len(10, 0.0);
    w.len(20, 0.0);
    w.pair(9, "$LIMMAX");
    w.len(10, pic.width);
    w.len(20, pic.height);
    w.pair(9, "$LWDISPLAY");
    w.pair(290, 1);
    // The seed is fixed after the tables are counted; reserve enough room below.
    let seed_at = w.out.len();
    w.pair(0, "ENDSEC");
    w.pair(0, "SECTION");
    w.pair(2, "CLASSES");
    if !placed.is_empty() {
        let n_images = placed.len();
        for (name, class, flags, count, entity) in [
            ("IMAGE", "AcDbRasterImage", 127, n_images, 1),
            (
                "IMAGEDEF",
                "AcDbRasterImageDef",
                0,
                fixed.image_defs.len(),
                0,
            ),
            (
                "IMAGEDEF_REACTOR",
                "AcDbRasterImageDefReactor",
                1,
                n_images,
                0,
            ),
            ("RASTERVARIABLES", "AcDbRasterVariables", 0, 1, 0),
        ] {
            w.pair(0, "CLASS");
            w.pair(1, name);
            w.pair(2, class);
            w.pair(3, "ISM");
            w.pair(90, flags);
            w.pair(91, count);
            w.pair(280, 0);
            w.pair(281, entity);
        }
    }
    w.pair(0, "ENDSEC");

    // Tables.
    w.pair(0, "SECTION");
    w.pair(2, "TABLES");
    let table = |w: &mut Writer, name: &str, count: usize, dim: bool| -> String {
        let h = w.handle();
        w.pair(0, "TABLE");
        w.pair(2, name);
        w.pair(5, &h);
        w.pair(330, 0);
        w.pair(100, "AcDbSymbolTable");
        w.pair(70, count);
        if dim {
            w.pair(100, "AcDbDimStyleTable");
        }
        h
    };
    let record = |w: &mut Writer, kind: &str, owner: &str, class: &str| {
        let h = w.handle();
        w.pair(0, kind);
        w.pair(if kind == "DIMSTYLE" { 105 } else { 5 }, &h);
        w.pair(330, owner);
        w.pair(100, "AcDbSymbolTableRecord");
        w.pair(100, class);
    };
    let t = table(&mut w, "VPORT", 1, false);
    record(&mut w, "VPORT", &t, "AcDbViewportTableRecord");
    w.pair(2, "*Active");
    w.pair(70, 0);
    w.real(10, 0.0);
    w.real(20, 0.0);
    w.real(11, 1.0);
    w.real(21, 1.0);
    w.len(12, pic.width / 2.0);
    w.len(22, pic.height / 2.0);
    w.len(40, pic.height);
    w.real(41, pic.width / pic.height.max(1e-9));
    w.pair(0, "ENDTAB");

    let t = table(&mut w, "LTYPE", 3 + patterns.len(), false);
    for name in ["ByBlock", "ByLayer", "Continuous"] {
        record(&mut w, "LTYPE", &t, "AcDbLinetypeTableRecord");
        w.pair(2, name);
        w.pair(70, 0);
        w.pair(
            3,
            if name == "Continuous" {
                "Solid line"
            } else {
                ""
            },
        );
        w.pair(72, 65);
        w.pair(73, 0);
        w.real(40, 0.0);
    }
    for (name, pattern) in &patterns {
        record(&mut w, "LTYPE", &t, "AcDbLinetypeTableRecord");
        w.pair(2, name);
        w.pair(70, 0);
        w.pair(3, name);
        w.pair(72, 65);
        w.pair(73, pattern.len());
        w.len(40, pattern.iter().map(|d| d.abs()).sum());
        for d in *pattern {
            w.len(49, *d);
            w.pair(74, 0);
        }
    }
    w.pair(0, "ENDTAB");

    let names: Vec<String> = std::iter::once("0".to_string())
        .chain(pic.layers.iter().map(|l| layer_name(&l.name)))
        .collect();
    let t = table(&mut w, "LAYER", names.len(), false);
    for name in &names {
        // A layer a setting styles takes the stroke drawn on it; others keep their fixed
        // defaults.
        let stroke = pic
            .layers
            .iter()
            .find(|l| &layer_name(&l.name) == name)
            .and_then(|l| {
                l.primitives.iter().find_map(|p| match p {
                    Primitive::Shape { stroke, .. } => Some(stroke),
                    _ => None,
                })
            });
        record(&mut w, "LAYER", &t, "AcDbLayerTableRecord");
        w.pair(2, name);
        w.pair(70, 0);
        match stroke {
            Some(s) => {
                w.pair(62, 7);
                w.pair(420, true_color(s.color));
                w.pair(6, s.line_type.engine_name());
                w.pair(370, nearest_line_weight(s.width));
            }
            None => {
                let (line_type, weight) = default_layer_style(name);
                // A line type the writer has no pattern for is drawn continuous.
                let line_type = if line_types.contains(line_type) {
                    line_type
                } else {
                    "Continuous"
                };
                w.pair(62, 7);
                w.pair(6, line_type);
                w.pair(370, weight);
            }
        }
    }
    w.pair(0, "ENDTAB");

    let t = table(&mut w, "STYLE", 1, false);
    record(&mut w, "STYLE", &t, "AcDbTextStyleTableRecord");
    w.pair(2, "Standard");
    w.pair(70, 0);
    w.real(40, 0.0);
    w.real(41, 1.0);
    w.real(50, 0.0);
    w.pair(71, 0);
    w.real(42, 2.5);
    w.pair(3, "arial.ttf");
    w.pair(4, "");
    w.pair(0, "ENDTAB");

    for name in ["VIEW", "UCS"] {
        table(&mut w, name, 0, false);
        w.pair(0, "ENDTAB");
    }
    let t = table(&mut w, "APPID", 1, false);
    record(&mut w, "APPID", &t, "AcDbRegAppTableRecord");
    w.pair(2, "ACAD");
    w.pair(70, 0);
    w.pair(0, "ENDTAB");

    let t = table(&mut w, "DIMSTYLE", 1, true);
    record(&mut w, "DIMSTYLE", &t, "AcDbDimStyleTableRecord");
    w.pair(2, "Standard");
    w.pair(70, 0);
    w.pair(0, "ENDTAB");

    let t = table(&mut w, "BLOCK_RECORD", 2, false);
    for (h, name, layout) in [
        (&fixed.model_record, "*Model_Space", &fixed.model_layout),
        (&fixed.paper_record, "*Paper_Space", &fixed.paper_layout),
    ] {
        w.pair(0, "BLOCK_RECORD");
        w.pair(5, h);
        w.pair(330, &t);
        w.pair(100, "AcDbSymbolTableRecord");
        w.pair(100, "AcDbBlockTableRecord");
        w.pair(2, name);
        w.pair(340, layout);
    }
    w.pair(0, "ENDTAB");
    w.pair(0, "ENDSEC");

    // Blocks.
    w.pair(0, "SECTION");
    w.pair(2, "BLOCKS");
    for (owner, name) in [
        (&fixed.model_record, "*Model_Space"),
        (&fixed.paper_record, "*Paper_Space"),
    ] {
        let h = w.handle();
        w.pair(0, "BLOCK");
        w.pair(5, &h);
        w.pair(330, owner);
        w.pair(100, "AcDbEntity");
        if name == "*Paper_Space" {
            w.pair(67, 1);
        }
        w.pair(8, "0");
        w.pair(100, "AcDbBlockBegin");
        w.pair(2, name);
        w.pair(70, 0);
        w.point(10, Point2::ORIGIN);
        w.pair(3, name);
        w.pair(1, "");
        let h = w.handle();
        w.pair(0, "ENDBLK");
        w.pair(5, &h);
        w.pair(330, owner);
        w.pair(100, "AcDbEntity");
        if name == "*Paper_Space" {
            w.pair(67, 1);
        }
        w.pair(8, "0");
        w.pair(100, "AcDbBlockEnd");
    }
    w.pair(0, "ENDSEC");

    // Entities.
    w.pair(0, "SECTION");
    w.pair(2, "ENTITIES");
    w.out.push_str(&entities.out);
    w.pair(0, "ENDSEC");

    // Objects: the root dictionary with the group and layout dictionaries and the two
    // layouts.
    w.pair(0, "SECTION");
    w.pair(2, "OBJECTS");
    w.pair(0, "DICTIONARY");
    w.pair(5, &fixed.root_dict);
    w.pair(330, 0);
    w.pair(100, "AcDbDictionary");
    w.pair(281, 1);
    w.pair(3, "ACAD_GROUP");
    w.pair(350, &fixed.group_dict);
    if !placed.is_empty() {
        w.pair(3, "ACAD_IMAGE_DICT");
        w.pair(350, &fixed.image_dict);
        w.pair(3, "ACAD_IMAGE_VARS");
        w.pair(350, &fixed.raster_vars);
    }
    w.pair(3, "ACAD_LAYOUT");
    w.pair(350, &fixed.layout_dict);
    w.pair(0, "DICTIONARY");
    w.pair(5, &fixed.group_dict);
    w.pair(330, &fixed.root_dict);
    w.pair(100, "AcDbDictionary");
    w.pair(281, 1);
    w.pair(0, "DICTIONARY");
    w.pair(5, &fixed.layout_dict);
    w.pair(330, &fixed.root_dict);
    w.pair(100, "AcDbDictionary");
    w.pair(281, 1);
    // entries in the dictionary's key order, as the CAD engine writes them
    w.pair(3, "Layout1");
    w.pair(350, &fixed.paper_layout);
    w.pair(3, "Model");
    w.pair(350, &fixed.model_layout);
    for (h, name, order, record) in [
        (&fixed.model_layout, "Model", 0, &fixed.model_record),
        (&fixed.paper_layout, "Layout1", 1, &fixed.paper_record),
    ] {
        w.pair(0, "LAYOUT");
        w.pair(5, h);
        w.pair(330, &fixed.layout_dict);
        w.pair(100, "AcDbPlotSettings");
        w.pair(1, "");
        w.pair(2, "none_device");
        w.pair(4, "");
        w.pair(6, "");
        for code in [40, 41, 42, 43] {
            w.real(code, 0.0);
        }
        w.real(44, pic.width);
        w.real(45, pic.height);
        for code in [46, 47, 48, 49] {
            w.real(code, 0.0);
        }
        w.real(140, 0.0);
        w.real(141, 0.0);
        w.real(142, 1.0);
        w.real(143, 1.0);
        w.pair(70, 688);
        w.pair(72, 1);
        w.pair(73, 0);
        w.pair(74, 5);
        w.pair(7, "");
        w.pair(75, 16);
        w.real(147, 1.0);
        w.real(148, 0.0);
        w.real(149, 0.0);
        w.pair(100, "AcDbLayout");
        w.pair(1, name);
        w.pair(70, 1);
        w.pair(71, order);
        w.len(10, 0.0);
        w.len(20, 0.0);
        w.len(11, pic.width);
        w.len(21, pic.height);
        w.point(12, Point2::ORIGIN);
        w.point(14, Point2::ORIGIN);
        w.point(15, Point2::new(pic.width, pic.height));
        w.real(146, 0.0);
        w.point(13, Point2::ORIGIN);
        w.real(16, 1.0);
        w.real(26, 0.0);
        w.real(36, 0.0);
        w.real(17, 0.0);
        w.real(27, 1.0);
        w.real(37, 0.0);
        w.pair(76, 0);
        w.pair(330, record);
    }
    if !placed.is_empty() {
        w.pair(0, "DICTIONARY");
        w.pair(5, &fixed.image_dict);
        w.pair(330, &fixed.root_dict);
        w.pair(100, "AcDbDictionary");
        w.pair(281, 1);
        let keys = crate::image::image_dictionary_keys(
            &fixed
                .image_defs
                .iter()
                .map(|(n, _, _, _)| n.as_str())
                .collect::<Vec<_>>(),
        );
        for i in crate::image::dictionary_order(&keys) {
            w.pair(3, &keys[i]);
            w.pair(350, &fixed.image_defs[i].1);
        }
        for (name, h, (pw, ph), _) in &fixed.image_defs {
            w.pair(0, "IMAGEDEF");
            w.pair(5, h);
            w.pair(102, "{ACAD_REACTORS");
            w.pair(330, &fixed.image_dict);
            for p in placed.iter().filter(|p| &p.definition == h) {
                w.pair(330, &p.reactor);
            }
            w.pair(102, "}");
            w.pair(330, &fixed.image_dict);
            w.pair(100, "AcDbRasterImageDef");
            w.pair(90, 0);
            w.pair(1, name);
            w.real(10, f64::from(*pw));
            w.real(20, f64::from(*ph));
            w.real(11, 1.0);
            w.real(21, 1.0);
            w.pair(280, 1);
            w.pair(281, 0);
        }
        for p in &placed {
            w.pair(0, "IMAGEDEF_REACTOR");
            w.pair(5, &p.reactor);
            w.pair(330, &p.entity);
            w.pair(100, "AcDbRasterImageDefReactor");
            w.pair(90, 2);
            w.pair(330, &p.entity);
        }
        w.pair(0, "RASTERVARIABLES");
        w.pair(5, &fixed.raster_vars);
        w.pair(330, &fixed.root_dict);
        w.pair(100, "AcDbRasterVariables");
        w.pair(90, 0);
        w.pair(70, 1);
        w.pair(71, 1);
        w.pair(72, 0);
    }
    w.pair(0, "ENDSEC");
    w.pair(0, "EOF");

    let seed = format!("  9\r\n$HANDSEED\r\n  5\r\n{:X}\r\n", w.next_handle);
    w.out.insert_str(seed_at, &seed);
    w.out
}

fn common(w: &mut Writer, f: &Fixed, kind: &str, layer: &str) {
    let h = w.handle();
    w.pair(0, kind);
    w.pair(5, &h);
    w.pair(330, &f.model_record);
    w.pair(100, "AcDbEntity");
    w.pair(8, layer);
}

fn styled(w: &mut Writer, f: &Fixed, kind: &str, layer: &str, s: &Stroke) {
    common(w, f, kind, layer);
    w.pair(6, s.line_type.engine_name());
    w.pair(62, 7);
    w.pair(420, true_color(s.color));
    w.pair(370, nearest_line_weight(s.width));
    if s.dash_scale != 1.0 {
        w.real(48, s.dash_scale);
    }
}

fn polyline(w: &mut Writer, f: &Fixed, layer: &str, s: &Stroke, pts: &[Point2], closed: bool) {
    styled(w, f, "LWPOLYLINE", layer, s);
    w.pair(100, "AcDbPolyline");
    w.pair(90, pts.len());
    w.pair(70, i32::from(closed));
    for p in pts {
        w.len(10, p.x);
        w.len(20, p.y);
    }
}

fn write_entity(w: &mut Writer, f: &Fixed, layer: &str, p: &Primitive, o: &DxfOptions) {
    match p {
        Primitive::Shape { geometry, stroke } => match match geometry {
            // without splines the drawing is flattened: a spline edge that fits a circle,
            // an arc or a line is written as that shape
            ViewGeometry::Spline { fit: Some(fit), .. } if !o.splines_as_splines => &**fit,
            g => g,
        } {
            ViewGeometry::Line { start, end } => {
                styled(w, f, "LINE", layer, stroke);
                w.pair(100, "AcDbLine");
                w.point(10, *start);
                w.point(11, *end);
            }
            ViewGeometry::Circle { center, radius } => {
                styled(w, f, "CIRCLE", layer, stroke);
                w.pair(100, "AcDbCircle");
                w.point(10, *center);
                w.len(40, *radius);
            }
            ViewGeometry::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => {
                styled(w, f, "ARC", layer, stroke);
                w.pair(100, "AcDbCircle");
                w.point(10, *center);
                w.len(40, *radius);
                w.pair(100, "AcDbArc");
                w.real(50, start_angle * DEGREES_PER_RADIAN);
                w.real(51, end_angle * DEGREES_PER_RADIAN);
            }
            ViewGeometry::Ellipse {
                center,
                major,
                ratio,
                start,
                end,
            } => {
                styled(w, f, "ELLIPSE", layer, stroke);
                w.pair(100, "AcDbEllipse");
                w.point(10, *center);
                w.len(11, major.x);
                w.len(21, major.y);
                w.real(31, 0.0);
                w.real(210, 0.0);
                w.real(220, 0.0);
                w.real(230, 1.0);
                w.real(40, *ratio);
                w.real(41, *start);
                w.real(42, *end);
            }
            ViewGeometry::Spline { nurbs: Some(n), .. } => {
                if n.curve().is_none() {
                    return;
                }
                // the spline as the database holds it, in file units: its curve with the
                // heights of an entity off the sheet's plane, and the fit data it keeps; the
                // writer derives the plane, flags and clamped data from them
                let k = w.k;
                let entity = n.entity.as_deref();
                let heights = entity.and_then(|e| e.heights.as_ref());
                let curve = crate::curve_display::library_curve_in(n, k);
                let fit = entity
                    .and_then(|e| e.fit.as_ref())
                    .filter(|f| !f.points.is_empty())
                    .map(|f| {
                        let fz = |i: usize| heights.and_then(|h| h.fit.get(i)).copied();
                        let tz = |i: usize| heights.map_or(0.0, |h| h.tangents[i]);
                        cw_geom::spline_out::FitData {
                            points: f
                                .points
                                .iter()
                                .enumerate()
                                .map(|(i, q)| [q.x * k, q.y * k, fz(i).unwrap_or(0.0) * k])
                                .collect(),
                            start_tangent: [
                                f.start_tangent.x * k,
                                f.start_tangent.y * k,
                                tz(0) * k,
                            ],
                            end_tangent: [f.end_tangent.x * k, f.end_tangent.y * k, tz(1) * k],
                            tolerance: f.tolerance * k,
                            parameterization: f.parameterization,
                        }
                    });
                let out = cw_geom::spline_out::spline_out(
                    &curve,
                    fit.as_ref(),
                    entity.is_some_and(|e| e.control_hull),
                );
                styled(w, f, "SPLINE", layer, stroke);
                w.pair(100, "AcDbSpline");
                if let Some(v) = out.normal {
                    w.real(210, v[0]);
                    w.real(220, v[1]);
                    w.real(230, v[2]);
                }
                w.pair(70, out.flags);
                w.pair(71, out.degree);
                w.pair(72, out.knots.len());
                w.pair(73, out.control_points.len());
                w.pair(74, out.fit.as_ref().map_or(0, |f| f.points.len()));
                w.tolerance(42, out.knot_tolerance);
                w.tolerance(43, out.control_point_tolerance);
                if let Some(f) = &out.fit {
                    w.real16(44, f.tolerance);
                    if let Some(t) = f.start_tangent {
                        w.file_point16(12, t);
                    }
                    if let Some(t) = f.end_tangent {
                        w.file_point16(13, t);
                    }
                }
                for k in &out.knots {
                    w.real16(40, *k);
                }
                // each control point followed by its weight
                for (i, q) in out.control_points.iter().enumerate() {
                    w.file_point16(10, *q);
                    if let Some(wt) = out.weights.get(i) {
                        w.real16(41, *wt);
                    }
                }
                if let Some(f) = &out.fit {
                    for q in &f.points {
                        w.file_point16(11, *q);
                    }
                }
            }
            ViewGeometry::Spline { points, .. } if o.splines_as_splines && points.len() >= 2 => {
                styled(w, f, "SPLINE", layer, stroke);
                w.pair(100, "AcDbSpline");
                w.real(210, 0.0);
                w.real(220, 0.0);
                w.real(230, 1.0);
                w.pair(70, 8);
                w.pair(71, 3);
                w.pair(72, 0);
                w.pair(73, 0);
                w.pair(74, points.len());
                w.tolerance(42, KNOT_TOLERANCE);
                w.tolerance(43, POINT_TOLERANCE);
                w.tolerance(44, POINT_TOLERANCE);
                for q in points {
                    w.point16(11, *q);
                }
            }
            ViewGeometry::Spline { .. } => {
                polyline(w, f, layer, stroke, &geometry.samples(64), false);
            }
            ViewGeometry::Polyline { points } => polyline(w, f, layer, stroke, points, false),
        },
        Primitive::Fill { points, color } => {
            if points.len() < 3 {
                return;
            }
            let solid = |w: &mut Writer, a: Point2, b: Point2, c: Point2, d: Point2| {
                common(w, f, "SOLID", layer);
                w.pair(62, 7);
                w.pair(420, true_color(*color));
                w.pair(100, "AcDbTrace");
                w.point(10, a);
                w.point(11, b);
                // Solid corners run in a Z order: the third and fourth swap places.
                w.point(12, d);
                w.point(13, c);
            };
            if points.len() == 4 {
                solid(w, points[0], points[1], points[2], points[3]);
            } else {
                for i in 1..points.len() - 1 {
                    solid(w, points[0], points[i], points[i + 1], points[i + 1]);
                }
            }
        }
        Primitive::Text {
            position,
            height,
            angle,
            text,
            color,
            anchor,
            ..
        } => {
            common(w, f, "TEXT", layer);
            w.pair(62, 7);
            w.pair(420, true_color(*color));
            w.pair(100, "AcDbText");
            w.point(10, *position);
            w.len(40, *height);
            w.pair(1, text.replace(['\n', '\r'], " "));
            w.real(50, angle * DEGREES_PER_RADIAN);
            w.pair(7, "Standard");
            let h = match anchor {
                TextAnchor::Left => 0,
                TextAnchor::Center => 1,
                TextAnchor::Right => 2,
            };
            if h != 0 {
                w.pair(72, h);
                w.point(11, *position);
            }
            w.pair(100, "AcDbText");
        }
        Primitive::Image {
            origin,
            u,
            v,
            name,
            source,
            generated,
            ..
        } => {
            let key = image_definition_key(name, source);
            let Some((_, def, (pw, ph), _)) = f.image_defs.iter().find(|(_, _, _, k)| *k == key)
            else {
                return;
            };
            let (pw, ph) = (f64::from(*pw), f64::from(*ph));
            let entity = w.handle();
            let reactor = w.handle();
            w.pair(0, "IMAGE");
            w.pair(5, &entity);
            w.pair(330, &f.model_record);
            w.pair(100, "AcDbEntity");
            w.pair(8, layer);
            w.pair(100, "AcDbRasterImage");
            w.pair(90, 0);
            w.point(10, *origin);
            w.len(11, u.x / pw);
            w.len(21, u.y / pw);
            w.real(31, 0.0);
            w.len(12, v.x / ph);
            w.len(22, v.y / ph);
            w.real(32, 0.0);
            w.real(13, pw);
            w.real(23, ph);
            w.pair(340, def);
            // shown, shown unaligned, clipped; a generated shaded image is also transparent
            // outside the bodies
            w.pair(70, if *generated { 15 } else { 7 });
            w.pair(280, 0);
            w.pair(281, 50);
            w.pair(282, 50);
            w.pair(283, 0);
            w.pair(360, &reactor);
            w.pair(71, 1);
            w.pair(91, 2);
            w.real(14, -0.5);
            w.real(24, -0.5);
            w.real(14, pw - 0.5);
            w.real(24, ph - 0.5);
            w.images.push(PlacedImage {
                entity,
                reactor,
                definition: def.clone(),
            });
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn strings_escape_and_unescape_as_dxf_writes_them() {
        assert_eq!(super::escape_text("a\nb^c\u{1f}"), "a^Jb^ c^_");
        assert_eq!(super::escape_text("plain 1.5"), "plain 1.5");
        assert_eq!(
            super::unescape_text("a^Jb^ c^_").as_deref(),
            Some("a\nb^c\u{1f}")
        );
        assert_eq!(super::unescape_text("ends^"), None);
        assert!(super::is_text_group(1) && super::is_text_group(1005));
        assert!(super::is_text_group(330) && !super::is_text_group(40));
        assert!(!super::is_text_group(70) && !super::is_text_group(-1));
    }

    use super::*;

    #[test]
    fn suffixed_names_stay_within_the_file_name_limit() {
        let long_stem = format!("{}.png", "n".repeat(251));
        assert_eq!(
            suffixed(&long_stem, 1),
            format!("{}_1.png", "n".repeat(249))
        );
        // an extension too long to leave room for the mark gives way after the stem
        let long_ext = format!("a.{}", "x".repeat(253));
        let out = suffixed(&long_ext, 1);
        assert!(out.len() <= 255, "{}", out.len());
        assert!(out.starts_with("_1.x"), "{out}");
        assert_eq!(suffixed("logo.png", 2), "logo_2.png");
        assert_eq!(suffixed("shaded-views/ab.png", 1), "shaded-views/ab_1.png");
    }
    use crate::render::Layer;

    fn pic() -> SheetPicture {
        let stroke = Stroke {
            width: 0.35,
            color: Color::BLACK,
            line_type: LineTypes::Hidden2,
            dash_scale: 1.0,
        };
        SheetPicture {
            name: "Sheet1".into(),
            width: 420.0,
            height: 297.0,
            layers: vec![Layer {
                name: "Visible".into(),
                primitives: vec![
                    Primitive::Shape {
                        geometry: ViewGeometry::Line {
                            start: Point2::ORIGIN,
                            end: Point2::new(10.0, 0.0),
                        },
                        stroke: stroke.clone(),
                    },
                    Primitive::Shape {
                        geometry: ViewGeometry::Spline {
                            points: vec![
                                Point2::ORIGIN,
                                Point2::new(1.0, 1.0),
                                Point2::new(2.0, 0.0),
                            ],
                            center: None,
                            fit: None,
                            nurbs: None,
                        },
                        stroke,
                    },
                    Primitive::Fill {
                        points: vec![Point2::ORIGIN, Point2::new(1.0, 0.0), Point2::new(0.0, 1.0)],
                        color: Color::BLACK,
                    },
                ],
            }],
        }
    }

    #[test]
    fn writes_sections_and_entities() {
        let raw = write_dxf(&pic(), &DxfOptions::default());
        // every line ends with a carriage return and a line feed
        assert!(raw.starts_with("  0\r\nSECTION\r\n  2\r\nHEADER\r\n"));
        assert!(!raw.replace("\r\n", "").contains('\n'));
        let text = raw.replace("\r\n", "\n");
        for needle in [
            "AC1027",
            "$HANDSEED",
            "HIDDEN2",
            "LINE",
            "LWPOLYLINE",
            "SOLID",
            "*Model_Space",
            "ACAD_LAYOUT",
        ] {
            assert!(text.contains(needle), "{needle}");
        }
        assert!(!text.contains("\nSPLINE\n"));
        let text = write_dxf(
            &pic(),
            &DxfOptions {
                splines_as_splines: true,
                ..DxfOptions::default()
            },
        )
        .replace("\r\n", "\n");
        assert!(text.contains("\nSPLINE\n"));
        // Group codes and values alternate: an even number of lines.
        assert_eq!(text.lines().count() % 2, 0);
        assert!(text.trim_end().ends_with("EOF"));
    }

    #[test]
    fn without_splines_a_fitted_spline_is_written_as_its_fit() {
        let mut p = pic();
        let Primitive::Shape { geometry, .. } = &mut p.layers[0].primitives[1] else {
            panic!()
        };
        let ViewGeometry::Spline { fit, .. } = geometry else {
            panic!()
        };
        *fit = Some(Box::new(ViewGeometry::Circle {
            center: Point2::new(1.0, 0.0),
            radius: 1.0,
        }));
        let flat = write_dxf(&p, &DxfOptions::default()).replace("\r\n", "\n");
        assert!(flat.contains("\nCIRCLE\n"));
        assert!(!flat.contains("\nSPLINE\n"));
        // the spline's own points are no longer written as a polyline either: only the
        // 10 mm line remains apart from the circle and the fill
        assert!(!flat.contains("\nLWPOLYLINE\n"));
        let kept = write_dxf(
            &p,
            &DxfOptions {
                splines_as_splines: true,
                ..DxfOptions::default()
            },
        )
        .replace("\r\n", "\n");
        assert!(kept.contains("\nSPLINE\n"));
        assert!(!kept.contains("\nCIRCLE\n"));
    }

    #[test]
    fn a_spline_with_its_curve_is_written_as_that_curve_with_or_without_splines() {
        let mut p = pic();
        let Primitive::Shape { geometry, .. } = &mut p.layers[0].primitives[1] else {
            panic!()
        };
        let ViewGeometry::Spline { nurbs, .. } = geometry else {
            panic!()
        };
        *nurbs = Some(Box::new(crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            control_points: vec![Point2::ORIGIN, Point2::new(1.0, 1.0), Point2::new(2.0, 0.0)],
            weights: vec![1.0, 0.5, 1.0],
            periodic: false,
            entity: None,
        }));
        for splines_as_splines in [false, true] {
            let text = write_dxf(
                &p,
                &DxfOptions {
                    splines_as_splines,
                    ..DxfOptions::default()
                },
            )
            .replace("\r\n", "\n");
            let at = text.find("\nSPLINE\n").expect("a spline");
            let rest = &text[at + 1..];
            let spline = &rest[..rest.find("\n  0\n").unwrap_or(rest.len())];
            // planar and rational, degree 2, six knots, three control points, no fit points
            for pair in [" 70\n12\n", " 71\n2\n", " 72\n6\n", " 73\n3\n", " 74\n0\n"] {
                assert!(spline.contains(pair), "{pair}");
            }
            assert!(spline.contains(" 41\n0.5\n"));
            assert!(!spline.contains(" 11\n"));
            assert!(!text.contains("\nLWPOLYLINE\n"));
        }
    }

    #[test]
    fn a_spline_on_one_line_is_flagged_linear_and_tolerances_are_written_in_full() {
        let mut p = pic();
        let Primitive::Shape { geometry, .. } = &mut p.layers[0].primitives[1] else {
            panic!()
        };
        let ViewGeometry::Spline { nurbs, .. } = geometry else {
            panic!()
        };
        *nurbs = Some(Box::new(crate::geometry2d::PlaneNurbs {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            control_points: vec![Point2::ORIGIN, Point2::new(1.0, 1.0), Point2::new(2.0, 2.0)],
            weights: Vec::new(),
            periodic: false,
            entity: None,
        }));
        let text = write_dxf(&p, &DxfOptions::default()).replace("\r\n", "\n");
        let at = text.find("\nSPLINE\n").expect("a spline");
        let rest = &text[at + 1..];
        let spline = &rest[..rest.find("\n  0\n").unwrap_or(rest.len())];
        // open, not rational: planar 8 and linear 16
        assert!(spline.contains(" 70\n24\n"), "{spline}");
        assert!(spline.contains(" 42\n0.000000001\n"), "{spline}");
        assert!(spline.contains(" 43\n0.0000000001\n"), "{spline}");
    }

    /// A drawing's own spline entity writes what it keeps: its control hull (512), its fit
    /// data's flags (1024, and the parameterization's bit, or the kinked one with 256), its
    /// knot tolerance, and its fit tolerance, nonzero tangents and fit points only when
    /// chord-parameterized without kinks.
    #[test]
    fn a_spline_entity_writes_its_fit_data_and_hull() {
        use crate::geometry2d::{PlaneFit, PlaneNurbs, SplineEntityData};
        let with_units = |knots: Vec<f64>, parameterization: i32, units: DxfUnits| {
            let mut p = pic();
            let Primitive::Shape { geometry, .. } = &mut p.layers[0].primitives[1] else {
                panic!()
            };
            let ViewGeometry::Spline { nurbs, .. } = geometry else {
                panic!()
            };
            *nurbs = Some(Box::new(PlaneNurbs {
                degree: 3,
                control_points: [
                    Point2::ORIGIN,
                    Point2::new(1.0, 2.0),
                    Point2::new(3.0, 1.0),
                    Point2::new(4.0, 3.0),
                    Point2::new(5.0, 2.0),
                    Point2::new(6.0, 0.0),
                ][6 + 4 - knots.len()..]
                    .to_vec(),
                knots,
                weights: Vec::new(),
                periodic: false,
                entity: Some(Box::new(SplineEntityData {
                    fit: Some(PlaneFit {
                        points: vec![Point2::ORIGIN, Point2::new(3.0, 1.5), Point2::new(6.0, 0.0)],
                        start_tangent: cw_math::Vector2::new(0.5, 0.25),
                        end_tangent: cw_math::Vector2::new(0.0, 0.0),
                        tolerance: 0.25,
                        parameterization,
                    }),
                    control_hull: true,
                    knot_tolerance: 2e-9,
                    heights: None,
                })),
            }));
            let options = DxfOptions {
                units,
                ..DxfOptions::default()
            };
            let text = write_dxf(&p, &options).replace("\r\n", "\n");
            let at = text.find("\nSPLINE\n").expect("a spline");
            let rest = &text[at + 1..];
            rest[..rest.find("\n  0\n").unwrap_or(rest.len())].to_owned()
        };
        let with =
            |knots, parameterization| with_units(knots, parameterization, DxfUnits::Millimeters);
        let smooth = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0];
        // planar 8, chord 32, hull 512, fit data 1024
        let spline = with(smooth.clone(), 0);
        assert!(spline.contains(" 70\n1576\n"), "{spline}");
        assert!(spline.contains(" 74\n3\n"), "{spline}");
        assert!(spline.contains(" 42\n0.000000002\n"), "{spline}");
        assert!(spline.contains(" 44\n0.25\n"), "{spline}");
        assert!(
            spline.contains(" 12\n0.5\n 22\n0.25\n 32\n0.0\n"),
            "{spline}"
        );
        assert!(!spline.contains(" 13\n"), "{spline}");
        assert_eq!(spline.matches(" 11\n").count(), 3, "{spline}");
        let (fit, knots) = (spline.find(" 11\n").unwrap(), spline.find(" 40\n").unwrap());
        assert!(knots < fit, "{spline}");
        // in inches, the fit tolerance and tangents are lengths in file units
        let spline = with_units(smooth.clone(), 0, DxfUnits::Inches);
        let inch = |v: f64| crate::dxf_real::format(v * (1.0 / 25.4), SPLINE_PRECISION);
        assert!(
            spline.contains(&format!(" 44\n{}\n", inch(0.25))),
            "{spline}"
        );
        assert!(
            spline.contains(&format!(" 12\n{}\n", inch(0.5))),
            "{spline}"
        );
        // square-root chord 64: flags only
        let spline = with(smooth, 1);
        assert!(spline.contains(" 70\n1608\n"), "{spline}");
        assert!(spline.contains(" 74\n0\n"), "{spline}");
        assert!(
            !spline.contains(" 11\n") && !spline.contains(" 12\n"),
            "{spline}"
        );
        // a double interior knot is a kink: chord kinked 4096 with 256, no fit points
        let kinked = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
        let mut spline = with(kinked.clone(), 0);
        assert!(spline.contains(" 70\n5896\n"), "{spline}");
        assert!(spline.contains(" 74\n0\n"), "{spline}");
        // uniform kinked 16384, square-root chord kinked 8192, anything else 256 alone
        spline = with(kinked.clone(), 2);
        assert!(spline.contains(" 70\n18184\n"), "{spline}");
        spline = with(kinked.clone(), 1);
        assert!(spline.contains(" 70\n9992\n"), "{spline}");
        spline = with(kinked, 15);
        assert!(spline.contains(" 70\n1800\n"), "{spline}");
    }

    /// A spline entity off the sheet's plane writes its heights: each control point's and
    /// fit point's Z, the tangents' Z, and no planar flag or normal.
    #[test]
    fn a_spline_entity_off_the_plane_writes_its_heights() {
        use crate::geometry2d::{PlaneFit, PlaneNurbs, SplineEntityData, SplineHeights};
        let write = |heights: Option<SplineHeights>| {
            let mut p = pic();
            let Primitive::Shape { geometry, .. } = &mut p.layers[0].primitives[1] else {
                panic!()
            };
            let ViewGeometry::Spline { nurbs, .. } = geometry else {
                panic!()
            };
            *nurbs = Some(Box::new(PlaneNurbs {
                degree: 3,
                control_points: vec![
                    Point2::ORIGIN,
                    Point2::new(10.0, 0.0),
                    Point2::new(10.0, 10.0),
                    Point2::new(20.0, 10.0),
                ],
                knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                weights: Vec::new(),
                periodic: false,
                entity: Some(Box::new(SplineEntityData {
                    fit: Some(PlaneFit {
                        points: vec![Point2::ORIGIN, Point2::new(20.0, 10.0)],
                        start_tangent: cw_math::Vector2::new(1.0, 0.0),
                        end_tangent: cw_math::Vector2::new(1.0, 0.0),
                        tolerance: 0.0,
                        parameterization: 0,
                    }),
                    control_hull: false,
                    knot_tolerance: 1e-9,
                    heights,
                })),
            }));
            let text = write_dxf(&p, &DxfOptions::default()).replace("\r\n", "\n");
            let at = text.find("\nSPLINE\n").expect("a spline");
            let rest = &text[at + 1..];
            rest[..rest.find("\n  0\n").unwrap_or(rest.len())].to_owned()
        };
        let flat = write(None);
        // flat: planar (8) with chord fit data (32 | 1024) and the +Z normal
        assert!(flat.contains(" 70\n1064\n"), "{flat}");
        assert!(flat.contains("210\n"), "{flat}");
        let raised = write(Some(SplineHeights {
            control: vec![0.0, 0.0, 5.0, 0.0],
            fit: vec![0.0, 2.0],
            tangents: [0.5, -0.25],
        }));
        // off the plane: no planar flag and no normal
        assert!(raised.contains(" 70\n1056\n"), "{raised}");
        assert!(!raised.contains("210\n"), "{raised}");
        let zs: Vec<&str> = raised
            .split('\n')
            .collect::<Vec<_>>()
            .windows(2)
            .filter(|w| w[0] == " 30")
            .map(|w| w[1])
            .collect();
        assert_eq!(zs, ["0.0", "0.0", "5.0", "0.0"], "{raised}");
        let fz: Vec<&str> = raised
            .split('\n')
            .collect::<Vec<_>>()
            .windows(2)
            .filter(|w| w[0] == " 31")
            .map(|w| w[1])
            .collect();
        assert_eq!(fz, ["0.0", "2.0"], "{raised}");
        assert!(raised.contains(" 32\n0.5\n"), "{raised}");
        assert!(raised.contains(" 33\n-0.25\n"), "{raised}");
    }

    #[test]
    fn a_spline_through_its_points_writes_every_tolerance() {
        let text = write_dxf(
            &pic(),
            &DxfOptions {
                splines_as_splines: true,
                ..DxfOptions::default()
            },
        )
        .replace("\r\n", "\n");
        let at = text.find("\nSPLINE\n").expect("a spline");
        let rest = &text[at + 1..];
        let spline = &rest[..rest.find("\n  0\n").unwrap_or(rest.len())];
        for pair in [
            " 42\n0.000000001\n",
            " 43\n0.0000000001\n",
            " 44\n0.0000000001\n",
        ] {
            assert!(spline.contains(pair), "{pair} in {spline}");
        }
        assert_eq!(format_tolerance(1e-9), "0.000000001");
        assert_eq!(format_tolerance(1e-10), "0.0000000001");
    }

    #[test]
    fn a_closed_spline_is_written_closed_and_periodic() {
        let mut p = pic();
        let Primitive::Shape { geometry, .. } = &mut p.layers[0].primitives[1] else {
            panic!()
        };
        let ViewGeometry::Spline { nurbs, .. } = geometry else {
            panic!()
        };
        *nurbs = Some(Box::new(crate::geometry2d::tests::plane_circle()));
        let text = write_dxf(&p, &DxfOptions::default()).replace("\r\n", "\n");
        let at = text.find("\nSPLINE\n").expect("a spline");
        let rest = &text[at + 1..];
        let spline = &rest[..rest.find("\n  0\n").unwrap_or(rest.len())];
        // closed 1, periodic 2, rational 4, planar 8
        assert!(spline.contains(" 70\n15\n"), "{spline}");
        // each control point is followed by its own weight, as the database writer has it
        let codes: Vec<&str> = spline
            .lines()
            .skip(1)
            .step_by(2)
            .map(str::trim)
            .filter(|c| ["10", "20", "30", "41"].contains(c))
            .collect();
        assert_eq!(codes.len(), 9 * 4, "{spline}");
        for q in codes.chunks(4) {
            assert_eq!(q, ["10", "20", "30", "41"], "{spline}");
        }
    }

    /// A periodic spline goes out as the database's DXF writer writes one: from a copy
    /// made non-periodic (its clamped form, the ordinary layout), still flagged closed and
    /// periodic.
    #[test]
    fn a_periodic_spline_is_written_clamped_and_flagged() {
        let mut p = pic();
        let Primitive::Shape { geometry, .. } = &mut p.layers[0].primitives[1] else {
            panic!()
        };
        let ViewGeometry::Spline { nurbs, .. } = geometry else {
            panic!()
        };
        let q: Vec<cw_math::Point2> = (0..5)
            .map(|i| cw_math::Point2::new(f64::from(i), f64::from(i * i)))
            .collect();
        let c = cw_geom::NurbsCurve2::create_non_rational(&q, 2, &[0.0, 1.0, 2.0, 3.0, 4.0], true)
            .unwrap();
        *nurbs = Some(Box::new(crate::geometry2d::PlaneNurbs::of(&c)));
        let text = write_dxf(&p, &DxfOptions::default()).replace("\r\n", "\n");
        let at = text.find("\nSPLINE\n").expect("a spline");
        let rest = &text[at + 1..];
        let spline = &rest[..rest.find("\n  0\n").unwrap_or(rest.len())];
        let clamped = crate::geometry2d::PlaneNurbs::of(&c.to_clamped());
        let (k, n) = (clamped.knots.len(), clamped.control_points.len());
        assert_eq!(k, n + 3);
        assert!(spline.contains(&format!(" 72\n{k}\n")), "{spline}");
        assert!(spline.contains(&format!(" 73\n{n}\n")), "{spline}");
        assert_eq!(spline.matches(" 10\n").count(), n, "{spline}");
        // closed 1, periodic 2, planar 8, stored periodic 2048
        assert!(spline.contains(" 70\n2059\n"), "{spline}");
    }

    #[test]
    fn inch_files_scale_every_length() {
        let text = write_dxf(
            &pic(),
            &DxfOptions {
                units: DxfUnits::Inches,
                line_type_scale: 2.0,
                ..DxfOptions::default()
            },
        )
        .replace("\r\n", "\n");
        // The 10 mm line ends at 10 / 25.4 inches; limits are the sheet in inches.
        assert!(text.contains(" 11\n0.393701\n"), "{text}");
        assert!(text.contains("$INSUNITS\n 70\n1\n"));
        assert!(text.contains("$MEASUREMENT\n 70\n0\n"));
        assert!(text.contains("$LTSCALE\n 40\n2.0\n"));
        assert!(text.contains("$LIMMAX\n 10\n16.535433\n 20\n11.692913\n"));
        let mm = write_dxf(&pic(), &DxfOptions::default()).replace("\r\n", "\n");
        assert!(mm.contains("$INSUNITS\n 70\n4\n") && mm.contains("$MEASUREMENT\n 70\n1\n"));
        assert!(
            mm.contains("$LUNITS\n 70\n2\n$LUPREC") || mm.contains("$LUNITS\n 70\n2\n  9\n$LUPREC")
        );
        assert!(mm.contains("$TILEMODE\n 70\n1\n"));
        assert_eq!(format_real(1.0), "1.0");
        assert_eq!(format_real(0.1234567), "0.123457");
        assert_eq!(format_real(-1e-9), "0.0");
        // a spline's knots go out at 16 places: a short domain keeps its end
        assert_eq!(format_tolerance(4e-7), "0.0000004");
        assert_eq!(format_real(4e-7), "0.0");
    }

    #[test]
    fn images_reference_their_file_by_name() {
        let mut p = pic();
        let png = std::sync::Arc::new(crate::image::tests::tiny_png());
        for _ in 0..2 {
            p.layers[0].primitives.push(Primitive::Image {
                data: png.clone(),
                origin: Point2::new(5.0, 5.0),
                u: cw_math::Vector2::new(20.0, 0.0),
                v: cw_math::Vector2::new(0.0, 10.0),
                name: "logo.png".into(),
                source: std::path::PathBuf::new(),
                generated: false,
            });
        }
        let files = image_files(&p);
        assert_eq!(files.len(), 1);
        assert_eq!(files[0].0, "logo.png");
        let text = write_dxf(&p, &DxfOptions::default()).replace("\r\n", "\n");
        assert_eq!(text.matches("  0\nIMAGE\n").count(), 2);
        assert_eq!(text.matches("  0\nIMAGEDEF\n").count(), 1);
        assert_eq!(text.matches("  0\nIMAGEDEF_REACTOR\n").count(), 2);
        assert!(text.contains("  1\nlogo.png\n"));
        assert!(text.contains("ACAD_IMAGE_DICT") && text.contains("RASTERVARIABLES"));
        // Two pixels across 20 mm: 10 mm per pixel.
        assert!(text.contains(" 11\n10.0\n"));
        assert_eq!(text.lines().count() % 2, 0);
    }

    #[test]
    fn layer_table_takes_drawn_strokes_or_fixed_defaults() {
        let mut p = pic();
        p.layers.push(Layer {
            name: "Hidden Narrow".into(),
            primitives: Vec::new(),
        });
        let text = write_dxf(&p, &DxfOptions::default()).replace("\r\n", "\n");
        // The drawn hidden stroke styles the Visible layer of this picture.
        assert!(text.contains("  2\nVisible\n 70\n0\n 62\n7\n420\n0\n  6\nHIDDEN2\n370\n35\n"));
        assert!(text.contains("  2\nHidden Narrow\n 70\n0\n 62\n7\n  6\nHIDDEN2\n370\n25\n"));
        assert_eq!(default_layer_style("Visible"), ("Continuous", 50));
        assert_eq!(default_layer_style("Visible Narrow"), ("Continuous", 25));
        assert_eq!(default_layer_style("Hidden"), ("HIDDEN2", 25));
        assert_eq!(default_layer_style("Smart Centers"), ("CENTER2", 25));
        assert_eq!(default_layer_style("Crop Outlines"), ("ZIGZAG", 25));
        assert_eq!(default_layer_style("FD_Dimensions"), ("Continuous", 25));
        assert_eq!(default_layer_style("BORDER"), ("Continuous", -3));
        assert_eq!(default_layer_style("Border"), ("Continuous", 25));
    }

    #[test]
    fn line_weights_snap() {
        assert_eq!(nearest_line_weight(0.35), 35);
        assert_eq!(nearest_line_weight(0.7), 70);
        assert_eq!(nearest_line_weight(0.09), 9);
        assert_eq!(layer_name("a/b:c"), "a_b_c");
    }
}
