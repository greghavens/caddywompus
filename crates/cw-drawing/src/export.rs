//! Drawing export (drawing spec §20): PDF and DXF files written locally, and the export
//! options with their checks.
//!
//! Sheets are first turned into display lists ([`crate::render::SheetPicture`]);
//! [`draw_picture`] paints one display list on a PDF page and [`crate::dxf`] writes one as
//! DXF. Both are public so that other producers (translators) can reuse them.
//!
//! DWG output is written by the translators layer, which owns the DWG writer: the caller
//! supplies it as a [`DwgWriter`] to [`Drawing::execute_export_with`]. Executing DWG
//! options without one fails.

use std::path::{Path, PathBuf};

use crate::drawing::{Drawing, SheetId};
use crate::enums::{DWGFormats, PDFSheetsExport};
use crate::error::{DrawingError, DrawingResult};
use crate::geometry2d::ViewGeometry;
use crate::pdf::{Canvas, LineCap, LineJoin, PdfDocument, StandardFont, mm};
use crate::render::{Primitive, SheetPicture, Stroke, TextAnchor};

/// Checks an export file name: not empty, with a file-name part, and an existing,
/// accessible parent folder.
pub fn check_export_filename(name: Option<&str>) -> DrawingResult<PathBuf> {
    let name = name.ok_or_else(|| DrawingError::bad_call("the file name is missing"))?;
    if name.is_empty() {
        return Err(DrawingError::bad_call("the file name is empty"));
    }
    if name.contains('\0') {
        return Err(DrawingError::bad_call("the file name is not a valid path"));
    }
    let path = PathBuf::from(name);
    if name.ends_with('/')
        || path
            .file_name()
            .is_none_or(|f| f.is_empty() || f == "." || f == "..")
    {
        return Err(DrawingError::bad_call("the path has no file name"));
    }
    let parent = match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p.to_path_buf(),
        _ => PathBuf::from("."),
    };
    match std::fs::metadata(&parent) {
        Ok(m) if m.is_dir() => {}
        Ok(_) => return Err(DrawingError::bad_call("the parent folder does not exist")),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            return Err(DrawingError::bad_call("the parent folder does not exist"));
        }
        Err(_) => {
            return Err(DrawingError::bad_call(
                "the parent folder cannot be accessed",
            ));
        }
    }
    Ok(path)
}

/// Parses a sheet range such as `1-3,5` against a sheet count: 1-based numbers and
/// inclusive ranges separated by commas. Returns the 0-based sheet indices in order of
/// appearance, without repeats.
pub fn parse_sheet_range(text: &str, sheet_count: usize) -> DrawingResult<Vec<usize>> {
    let bad = || DrawingError::bad_call("the sheet range is not valid");
    let number = |s: &str| -> DrawingResult<usize> {
        let s = s.trim();
        if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
            return Err(bad());
        }
        let n: usize = s.parse().map_err(|_| bad())?;
        if n == 0 || n > sheet_count {
            return Err(bad());
        }
        Ok(n - 1)
    };
    if text.trim().is_empty() {
        return Err(bad());
    }
    let mut out = Vec::new();
    for part in text.split(',') {
        let (a, b) = match part.split_once('-') {
            Some((a, b)) => (number(a)?, number(b)?),
            None => {
                let n = number(part)?;
                (n, n)
            }
        };
        if a > b {
            return Err(bad());
        }
        for i in a..=b {
            if !out.contains(&i) {
                out.push(i);
            }
        }
    }
    Ok(out)
}

/// PDF export options.
#[derive(Clone, Debug, PartialEq)]
pub struct PdfExportOptions {
    filename: PathBuf,
    sheets_to_export: PDFSheetsExport,
    sheet_range: String,
    /// Open the file in the system viewer afterwards.
    pub open_pdf: bool,
    /// Print with the line weights (otherwise every line is as thin as the device allows).
    pub use_line_weights: bool,
}

impl PdfExportOptions {
    /// The file name.
    #[must_use]
    pub fn filename(&self) -> &Path {
        &self.filename
    }

    /// Sets the file name (checked).
    pub fn set_filename(&mut self, name: Option<&str>) -> DrawingResult<()> {
        self.filename = check_export_filename(name)?;
        Ok(())
    }

    /// Which sheets are written.
    #[must_use]
    pub fn sheets_to_export(&self) -> PDFSheetsExport {
        self.sheets_to_export
    }

    /// Sets which sheets are written from the raw value (0..=3). `Selected` writes the
    /// active sheet: a drawing has no other sheet selection here.
    pub fn set_sheets_to_export(&mut self, value: i32) -> DrawingResult<()> {
        self.sheets_to_export = PDFSheetsExport::from_raw(value)
            .ok_or_else(|| DrawingError::bad_call("the sheet selection is not valid"))?;
        Ok(())
    }

    /// The sheet range text.
    #[must_use]
    pub fn sheet_range(&self) -> &str {
        &self.sheet_range
    }

    /// Sets the sheet range, checked against the drawing's sheets; it also selects the
    /// range mode.
    pub fn set_sheet_range(&mut self, drawing: &Drawing, range: Option<&str>) -> DrawingResult<()> {
        let range = range.ok_or_else(|| DrawingError::bad_call("the sheet range is missing"))?;
        parse_sheet_range(range, drawing.sheet_count())?;
        range.clone_into(&mut self.sheet_range);
        self.sheets_to_export = PDFSheetsExport::Range;
        Ok(())
    }
}

/// DWG export options.
#[derive(Clone, Debug, PartialEq)]
pub struct DwgExportOptions {
    filename: PathBuf,
    format: DWGFormats,
}

impl DwgExportOptions {
    /// The file name.
    #[must_use]
    pub fn filename(&self) -> &Path {
        &self.filename
    }

    /// Sets the file name (checked).
    pub fn set_filename(&mut self, name: Option<&str>) -> DrawingResult<()> {
        self.filename = check_export_filename(name)?;
        Ok(())
    }

    /// The DWG flavour.
    #[must_use]
    pub fn format(&self) -> DWGFormats {
        self.format
    }

    /// Sets the flavour from its raw value (0 or 1).
    pub fn set_format(&mut self, value: i32) -> DrawingResult<()> {
        self.format = match value {
            0 => DWGFormats::Simplified,
            1 => DWGFormats::AutoCad,
            _ => return Err(DrawingError::bad_call("the DWG format is not valid")),
        };
        Ok(())
    }
}

/// DXF export options.
#[derive(Clone, Debug, PartialEq)]
pub struct DxfExportOptions {
    filename: PathBuf,
    /// Keep splines as spline entities instead of polylines.
    pub export_splines_as_splines: bool,
}

impl DxfExportOptions {
    /// The file name.
    #[must_use]
    pub fn filename(&self) -> &Path {
        &self.filename
    }

    /// Sets the file name (checked).
    pub fn set_filename(&mut self, name: Option<&str>) -> DrawingResult<()> {
        self.filename = check_export_filename(name)?;
        Ok(())
    }
}

/// The writer of a drawing's DWG file, supplied by the layer that owns the DWG format.
pub trait DwgWriter {
    /// Writes the drawing as the options ask (file, flavour), the file whole or not at
    /// all.
    fn write_dwg(&self, drawing: &Drawing, options: &DwgExportOptions) -> DrawingResult<()>;
}

/// Any export options.
#[derive(Clone, Debug, PartialEq)]
pub enum DrawingExportOptions {
    /// PDF.
    Pdf(PdfExportOptions),
    /// DWG.
    Dwg(DwgExportOptions),
    /// DXF.
    Dxf(DxfExportOptions),
}

fn rgb(c: crate::settings::Color) -> (f64, f64, f64) {
    (
        f64::from(c.r) / 255.0,
        f64::from(c.g) / 255.0,
        f64::from(c.b) / 255.0,
    )
}

fn path_of(canvas: &mut Canvas<'_>, g: &ViewGeometry) {
    let p = |q: cw_math::Point2| (mm(q.x), mm(q.y));
    match g {
        ViewGeometry::Line { start, end } => {
            let (a, b) = (p(*start), p(*end));
            canvas.move_to(a.0, a.1);
            canvas.line_to(b.0, b.1);
        }
        ViewGeometry::Arc {
            center,
            radius,
            start_angle,
            end_angle,
        } => canvas.arc(
            mm(center.x),
            mm(center.y),
            mm(*radius),
            *start_angle,
            *end_angle,
            true,
        ),
        ViewGeometry::Circle { center, radius } => {
            canvas.arc(
                mm(center.x),
                mm(center.y),
                mm(*radius),
                0.0,
                std::f64::consts::TAU,
                true,
            );
            canvas.close();
        }
        ViewGeometry::Ellipse {
            center,
            major,
            ratio,
            start,
            end,
        } => {
            let minor = major.perp() * *ratio;
            canvas.ellipse_arc(
                p(*center),
                (mm(major.x), mm(major.y)),
                (mm(minor.x), mm(minor.y)),
                *start,
                *end,
                true,
            );
        }
        ViewGeometry::Spline { .. } | ViewGeometry::Polyline { .. } => {
            let pts = g.samples(64);
            if let Some((first, rest)) = pts.split_first() {
                let f = p(*first);
                canvas.move_to(f.0, f.1);
                for q in rest {
                    let q = p(*q);
                    canvas.line_to(q.0, q.1);
                }
            }
        }
    }
}

fn apply_stroke(canvas: &mut Canvas<'_>, s: &Stroke, use_line_weights: bool) {
    let (r, g, b) = rgb(s.color);
    canvas.set_stroke_rgb(r, g, b);
    canvas.set_line_width(if use_line_weights { mm(s.width) } else { 0.0 });
    let dashes: Vec<f64> = s.dashes().iter().map(|d| mm(d.abs())).collect();
    canvas.set_dash(&dashes, 0.0);
}

/// Paints a display list on a new page of a PDF document (paper millimetres map to the
/// page's points; one optional-content layer per display-list layer; the page bookmark is
/// the sheet name).
pub fn draw_picture(doc: &mut PdfDocument, pic: &SheetPicture, use_line_weights: bool) {
    let layer_ids: Vec<usize> = pic.layers.iter().map(|l| doc.layer(&l.name)).collect();
    let mut images = Vec::new();
    for l in &pic.layers {
        for p in &l.primitives {
            if let Primitive::Image { data, .. } = p {
                images.push(doc.add_image(data).ok());
            }
        }
    }
    let mut canvas = doc.add_page(mm(pic.width), mm(pic.height));
    canvas.set_bookmark(&pic.name);
    canvas.set_line_cap(LineCap::Round);
    canvas.set_line_join(LineJoin::Round);
    let mut image_index = 0;
    for (layer, id) in pic.layers.iter().zip(layer_ids) {
        canvas.begin_layer(id);
        for p in &layer.primitives {
            match p {
                Primitive::Shape { geometry, stroke } => {
                    apply_stroke(&mut canvas, stroke, use_line_weights);
                    path_of(&mut canvas, geometry);
                    canvas.stroke();
                }
                Primitive::Fill { points, color } => {
                    let (r, g, b) = rgb(*color);
                    canvas.set_fill_rgb(r, g, b);
                    if let Some((first, rest)) = points.split_first() {
                        canvas.move_to(mm(first.x), mm(first.y));
                        for q in rest {
                            canvas.line_to(mm(q.x), mm(q.y));
                        }
                        canvas.close();
                        canvas.fill();
                    }
                }
                Primitive::Text {
                    position,
                    height,
                    angle,
                    text,
                    font,
                    color,
                    anchor,
                    bold,
                    italic,
                    underline,
                } => {
                    let face = StandardFont::for_family(font, *bold, *italic);
                    let size_mm = height * 1000.0 / face.cap_height();
                    let width = face.text_width(text, size_mm);
                    let shift = match anchor {
                        TextAnchor::Left => 0.0,
                        TextAnchor::Center => width / 2.0,
                        TextAnchor::Right => width,
                    };
                    let dir = cw_math::Vector2::new(angle.cos(), angle.sin());
                    let start = *position - dir * shift;
                    let (r, g, b) = rgb(*color);
                    canvas.set_fill_rgb(r, g, b);
                    canvas.text(face, mm(size_mm), mm(start.x), mm(start.y), *angle, text);
                    if *underline {
                        let below = start - dir.perp() * (0.15 * height);
                        let end = below + dir * width;
                        canvas.set_stroke_rgb(r, g, b);
                        canvas.set_dash(&[], 0.0);
                        canvas.set_line_width(mm(0.07 * height));
                        canvas.move_to(mm(below.x), mm(below.y));
                        canvas.line_to(mm(end.x), mm(end.y));
                        canvas.stroke();
                    }
                }
                Primitive::Image { origin, u, v, .. } => {
                    if let Some(Some(img)) = images.get(image_index) {
                        canvas.image(
                            *img,
                            (mm(origin.x), mm(origin.y)),
                            (mm(u.x), mm(u.y)),
                            (mm(v.x), mm(v.y)),
                        );
                    }
                    image_index += 1;
                }
            }
        }
        canvas.end_layer();
    }
}

impl Drawing {
    /// PDF options for a file name (checked).
    pub fn create_pdf_export_options(
        &self,
        filename: Option<&str>,
    ) -> DrawingResult<PdfExportOptions> {
        Ok(PdfExportOptions {
            filename: check_export_filename(filename)?,
            sheets_to_export: PDFSheetsExport::All,
            sheet_range: String::new(),
            open_pdf: false,
            use_line_weights: true,
        })
    }

    /// DWG options for a file name (checked).
    pub fn create_dwg_export_options(
        &self,
        filename: Option<&str>,
    ) -> DrawingResult<DwgExportOptions> {
        Ok(DwgExportOptions {
            filename: check_export_filename(filename)?,
            format: DWGFormats::AutoCad,
        })
    }

    /// DXF options for a file name (checked).
    pub fn create_dxf_export_options(
        &self,
        filename: Option<&str>,
    ) -> DrawingResult<DxfExportOptions> {
        Ok(DxfExportOptions {
            filename: check_export_filename(filename)?,
            export_splines_as_splines: false,
        })
    }

    /// The sheets a PDF export writes, always in sheet order. `Selected` names no sheets,
    /// which exports every sheet like `All`; `Current` is the active sheet; a range lists its
    /// sheets once each, skipping numbers past the current sheet count.
    pub fn pdf_export_sheets(&self, options: &PdfExportOptions) -> DrawingResult<Vec<SheetId>> {
        let ids = self.sheet_ids();
        Ok(match options.sheets_to_export {
            PDFSheetsExport::All | PDFSheetsExport::Selected => ids,
            PDFSheetsExport::Current => vec![self.active_sheet()],
            PDFSheetsExport::Range => {
                let mut picked: Vec<usize> = parse_sheet_range(&options.sheet_range, usize::MAX)?
                    .into_iter()
                    .filter(|i| *i < ids.len())
                    .collect();
                picked.sort_unstable();
                picked.dedup();
                picked.into_iter().map(|i| ids[i]).collect()
            }
        })
    }

    /// The PDF bytes of some sheets.
    pub fn pdf_bytes(&self, sheets: &[SheetId], use_line_weights: bool) -> DrawingResult<Vec<u8>> {
        let mut doc = PdfDocument::new();
        doc.info.title = self.name().to_string();
        doc.info.author = self.author().to_string();
        doc.info.creator = "caddywompus".to_string();
        doc.info.producer = "caddywompus".to_string();
        doc.show_bookmarks = true;
        for s in sheets {
            let pic = self.render_sheet(*s)?;
            draw_picture(&mut doc, &pic, use_line_weights);
        }
        doc.to_bytes()
            .map_err(|_| DrawingError::bad_call("the export failed"))
    }

    /// The length unit of DXF and DWG files: millimetres for ISO drawings, inches for ASME
    /// drawings.
    #[must_use]
    pub fn export_units(&self) -> crate::dxf::DxfUnits {
        match self.standard() {
            crate::enums::DrawingStandardTypes::Iso => crate::dxf::DxfUnits::Millimeters,
            crate::enums::DrawingStandardTypes::Asme => crate::dxf::DxfUnits::Inches,
        }
    }

    /// Runs an export without a DWG writer (DWG options fail); see
    /// [`Drawing::execute_export_with`].
    pub fn execute_export(&self, options: Option<&DrawingExportOptions>) -> DrawingResult<bool> {
        self.execute_export_with(options, None)
    }

    /// Runs an export, DWG through `dwg`. Restricted drawings refuse every export; the
    /// file is written whole or not at all.
    pub fn execute_export_with(
        &self,
        options: Option<&DrawingExportOptions>,
        dwg: Option<&dyn DwgWriter>,
    ) -> DrawingResult<bool> {
        let options =
            options.ok_or_else(|| DrawingError::bad_call("the export options are missing"))?;
        if self.export_restricted {
            return Err(DrawingError::bad_call(
                "exporting this drawing is restricted",
            ));
        }
        let failed = || DrawingError::bad_call("the export failed");
        match options {
            DrawingExportOptions::Pdf(o) => {
                let sheets = self.pdf_export_sheets(o)?;
                let bytes = self.pdf_bytes(&sheets, o.use_line_weights)?;
                std::fs::write(&o.filename, bytes).map_err(|_| failed())?;
                if o.open_pdf {
                    // The viewer is a convenience: failing to start it does not fail the export.
                    let _ = std::process::Command::new("xdg-open")
                        .arg(&o.filename)
                        .spawn();
                }
                Ok(true)
            }
            DrawingExportOptions::Dxf(o) => {
                // The active sheet only, flattened into model space; ASME drawings are
                // written in inches. Image files are copied next to the DXF, replacing files
                // of the same name.
                let folder = o.filename.parent().unwrap_or_else(|| Path::new("."));
                let mut pics = [self.render_sheet(self.active_sheet())?];
                crate::dxf::unique_image_names(&mut pics);
                let [pic] = pics;
                let units = self.export_units();
                let text = crate::dxf::write_dxf(
                    &pic,
                    &crate::dxf::DxfOptions {
                        splines_as_splines: o.export_splines_as_splines,
                        units,
                        line_type_scale: self.settings.line_width_settings.line_type_scale(),
                    },
                );
                // as the reference's layout export: the drawing is written first, with the
                // generated images it needs (a generated image or the DXF that cannot be
                // written fails the export with no earlier file changed); each placed image
                // is then copied beside it on its own, a failed copy skipped
                let sidecars = crate::dxf::image_sidecars(std::slice::from_ref(&pic));
                let mut files = StagedFiles::default();
                for s in &sidecars {
                    if let crate::dxf::Sidecar::Write {
                        name,
                        data,
                        generated: true,
                    } = s
                        && files.stage(&folder.join(name), data).is_err()
                    {
                        return Err(failed());
                    }
                }
                files
                    .stage(&o.filename, text.as_bytes())
                    .and_then(|()| files.commit())
                    .map_err(|_| failed())?;
                crate::dxf::write_placed_sidecars(&sidecars, folder);
                Ok(true)
            }
            DrawingExportOptions::Dwg(o) => {
                let writer = dwg.ok_or_else(|| {
                    DrawingError::bad_call("no DWG writer was supplied for the export")
                })?;
                writer.write_dwg(self, o)?;
                Ok(true)
            }
        }
    }
}

/// The files of one export, written together: each is first written to a new temporary
/// file beside its target, and only when every file is staged are they renamed over their
/// targets, in the order staged. Before that, every target that exists is copied aside;
/// if any rename fails, the targets already replaced are put back from those copies. So an
/// export that fails, while staging or while renaming, leaves every earlier file as it was.
#[derive(Debug, Default)]
pub struct StagedFiles {
    staged: Vec<(PathBuf, PathBuf)>,
    backups: Vec<PathBuf>,
}

/// The number of the next temporary file this process names.
static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// A new, empty temporary file beside `dir`'s other files, never one that already exists:
/// short whatever the target's name, so a target of the longest valid name works.
fn new_temporary(dir: &Path) -> std::io::Result<(PathBuf, std::fs::File)> {
    loop {
        let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let path = dir.join(format!(".cw-export-{}-{n}.tmp", std::process::id()));
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&path)
        {
            Ok(file) => return Ok((path, file)),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(e) => return Err(e),
        }
    }
}

/// A new symbolic link beside `dir`'s other files pointing at `to`, under a name no file
/// already has.
fn new_link(dir: &Path, to: &Path) -> std::io::Result<PathBuf> {
    loop {
        let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let path = dir.join(format!(".cw-export-{}-{n}.tmp", std::process::id()));
        match std::os::unix::fs::symlink(to, &path) {
            Ok(()) => return Ok(path),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(e) => return Err(e),
        }
    }
}

/// A second name beside `dir`'s other files for the entry at `target`, under a name no file
/// already has.
fn new_hard_link(dir: &Path, target: &Path) -> std::io::Result<PathBuf> {
    loop {
        let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let path = dir.join(format!(".cw-export-{}-{n}.tmp", std::process::id()));
        match std::fs::hard_link(target, &path) {
            Ok(()) => return Ok(path),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(e) => return Err(e),
        }
    }
}

/// The folder of a file path ("." when it has none).
fn folder_of(target: &Path) -> &Path {
    match target.parent() {
        Some(dir) if !dir.as_os_str().is_empty() => dir,
        _ => Path::new("."),
    }
}

impl StagedFiles {
    /// Stages the bytes of a file, creating its folder. A file that already holds exactly
    /// these bytes is left alone.
    ///
    /// # Errors
    /// When the target is a folder, or the folder or the temporary file cannot be written.
    pub fn stage(&mut self, target: &Path, bytes: &[u8]) -> std::io::Result<()> {
        use std::io::Write as _;
        if target.is_dir() {
            return Err(std::io::Error::other("the target is a folder"));
        }
        // only a regular file is read to compare: reading a pipe or a device could block
        if std::fs::metadata(target).is_ok_and(|m| m.is_file())
            && std::fs::read(target).is_ok_and(|old| old == bytes)
        {
            return Ok(());
        }
        let dir = folder_of(target);
        std::fs::create_dir_all(dir)?;
        let (tmp, mut file) = new_temporary(dir)?;
        if let Err(e) = file.write_all(bytes).and_then(|()| file.sync_all()) {
            drop(file);
            let _ = std::fs::remove_file(&tmp);
            return Err(e);
        }
        self.staged.push((tmp, target.to_path_buf()));
        Ok(())
    }

    /// Renames every staged file over its target; on a failure, puts back the targets
    /// already replaced.
    ///
    /// # Errors
    /// When a target cannot be copied aside or a rename fails; no target is then changed.
    pub fn commit(mut self) -> std::io::Result<()> {
        // each existing target copied aside first (None: the target did not exist)
        let mut aside: Vec<Option<PathBuf>> = Vec::with_capacity(self.staged.len());
        for (_, target) in &self.staged {
            match std::fs::symlink_metadata(target) {
                // a link is set aside as a link to the same place, so putting it back
                // restores the link and not a copy of what it points to
                Ok(meta) if meta.file_type().is_symlink() => {
                    let copy = new_link(folder_of(target), &std::fs::read_link(target)?)?;
                    self.backups.push(copy.clone());
                    aside.push(Some(copy));
                }
                // anything not a regular file (a pipe, a socket) is set aside as a second
                // name for it, never read: reading a pipe with no writer blocks
                Ok(meta) if !meta.is_file() => {
                    let copy = new_hard_link(folder_of(target), target)?;
                    self.backups.push(copy.clone());
                    aside.push(Some(copy));
                }
                Ok(_) => {
                    let (copy, file) = new_temporary(folder_of(target))?;
                    drop(file);
                    self.backups.push(copy.clone());
                    std::fs::copy(target, &copy)?;
                    aside.push(Some(copy));
                }
                Err(_) => aside.push(None),
            }
        }
        for i in 0..self.staged.len() {
            let (tmp, target) = &self.staged[i];
            if let Err(e) = std::fs::rename(tmp, target) {
                for j in (0..i).rev() {
                    let target = &self.staged[j].1;
                    match &aside[j] {
                        Some(copy) => {
                            let _ = std::fs::rename(copy, target);
                        }
                        None => {
                            let _ = std::fs::remove_file(target);
                        }
                    }
                }
                return Err(e);
            }
        }
        // done: nothing staged is left to remove; the copies go in drop
        self.staged.clear();
        Ok(())
    }
}

impl Drop for StagedFiles {
    fn drop(&mut self) {
        for path in self.staged.iter().map(|(tmp, _)| tmp).chain(&self.backups) {
            let _ = std::fs::remove_file(path);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::SheetInput;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes};

    fn scratch(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("cw-drawing-export-{}-{name}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn a_staged_file_with_the_same_bytes_is_left_untouched() {
        use std::os::unix::fs::MetadataExt;
        let dir = scratch("same-image");
        let file = dir.join("img/a.png");
        let write = |bytes: &[u8]| {
            let mut f = StagedFiles::default();
            f.stage(&file, bytes).unwrap();
            f.commit().unwrap();
        };
        write(b"one");
        let ino = std::fs::metadata(&file).unwrap().ino();
        write(b"one");
        assert_eq!(std::fs::metadata(&file).unwrap().ino(), ino);
        write(b"two");
        assert_eq!(std::fs::read(&file).unwrap(), b"two");
        assert_ne!(std::fs::metadata(&file).unwrap().ino(), ino);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_failed_export_changes_none_of_its_files() {
        let dir = scratch("staged");
        let image = dir.join("logo.png");
        std::fs::write(&image, b"earlier logo").unwrap();
        // the drawing file cannot be replaced: its name is taken by a folder
        let cad = dir.join("out.dxf");
        std::fs::create_dir_all(&cad).unwrap();
        let mut f = StagedFiles::default();
        f.stage(&image, b"later logo").unwrap();
        assert!(f.stage(&cad, b"drawing").is_err());
        drop(f);
        assert_eq!(std::fs::read(&image).unwrap(), b"earlier logo");
        let left: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().file_name())
            .collect();
        assert_eq!(left.len(), 2, "{left:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_rename_that_fails_puts_back_the_files_already_replaced() {
        let dir = scratch("rollback");
        let image = dir.join("logo.png");
        let fresh = dir.join("new.png");
        let cad = dir.join("out.dxf");
        std::fs::write(&image, b"earlier logo").unwrap();
        std::fs::write(&cad, b"earlier drawing").unwrap();
        let mut f = StagedFiles::default();
        f.stage(&image, b"later logo").unwrap();
        f.stage(&fresh, b"new image").unwrap();
        f.stage(&cad, b"later drawing").unwrap();
        // the drawing file's staged copy goes missing: every target is copied aside, the
        // images are renamed in, then the drawing's rename fails
        std::fs::remove_file(&f.staged[2].0).unwrap();
        assert!(f.commit().is_err());
        assert_eq!(std::fs::read(&image).unwrap(), b"earlier logo");
        assert_eq!(std::fs::read(&cad).unwrap(), b"earlier drawing");
        assert!(!fresh.exists());
        let mut left: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        left.sort();
        assert_eq!(left, ["logo.png", "out.dxf"]);
        // the first rename fails: the files staged after it are removed too
        let mut f = StagedFiles::default();
        f.stage(&image, b"later logo").unwrap();
        f.stage(&fresh, b"new image").unwrap();
        f.stage(&cad, b"later drawing").unwrap();
        std::fs::remove_file(&f.staged[0].0).unwrap();
        assert!(f.commit().is_err());
        let mut left: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        left.sort();
        assert_eq!(left, ["logo.png", "out.dxf"]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_failed_export_puts_back_an_image_link_as_a_link() {
        let dir = scratch("link");
        let elsewhere = dir.join("library");
        std::fs::create_dir_all(&elsewhere).unwrap();
        let real = elsewhere.join("logo.png");
        std::fs::write(&real, b"linked logo").unwrap();
        let image = dir.join("logo.png");
        std::os::unix::fs::symlink(&real, &image).unwrap();
        let cad = dir.join("out.dxf");
        std::fs::write(&cad, b"earlier drawing").unwrap();
        let mut f = StagedFiles::default();
        f.stage(&image, b"later logo").unwrap();
        f.stage(&cad, b"later drawing").unwrap();
        std::fs::remove_file(&f.staged[1].0).unwrap();
        assert!(f.commit().is_err());
        assert!(
            std::fs::symlink_metadata(&image)
                .unwrap()
                .file_type()
                .is_symlink()
        );
        assert_eq!(std::fs::read_link(&image).unwrap(), real);
        assert_eq!(std::fs::read(&real).unwrap(), b"linked logo");
        assert_eq!(std::fs::read(&cad).unwrap(), b"earlier drawing");
        let mut left: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        left.sort();
        assert_eq!(left, ["library", "logo.png", "out.dxf"]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn staging_never_writes_over_an_existing_file() {
        let dir = scratch("taken");
        // the next temporary names already exist, as files left by an earlier process
        let from = NEXT.load(std::sync::atomic::Ordering::Relaxed);
        let taken: Vec<PathBuf> = (from..from + 64)
            .map(|k| dir.join(format!(".cw-export-{}-{k}.tmp", std::process::id())))
            .collect();
        for t in &taken {
            std::fs::write(t, b"keep").unwrap();
        }
        let mut f = StagedFiles::default();
        f.stage(&dir.join("a.dxf"), b"drawing").unwrap();
        drop(f);
        for t in &taken {
            assert_eq!(std::fs::read(t).unwrap(), b"keep");
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_file_of_the_longest_valid_name_is_staged() {
        let dir = scratch("long");
        let file = dir.join(format!("{}.dxf", "a".repeat(251)));
        let mut f = StagedFiles::default();
        f.stage(&file, b"drawing").unwrap();
        f.commit().unwrap();
        assert_eq!(std::fs::read(&file).unwrap(), b"drawing");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn filenames_are_checked() {
        let dir = scratch("names");
        assert!(check_export_filename(None).is_err());
        assert!(check_export_filename(Some("")).is_err());
        assert!(check_export_filename(Some(&format!("{}/", dir.display()))).is_err());
        assert!(check_export_filename(Some(&format!("{}/nope/a.pdf", dir.display()))).is_err());
        assert!(check_export_filename(Some(&format!("{}/a.pdf", dir.display()))).is_ok());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn ranges() {
        assert_eq!(parse_sheet_range("1-3,5", 5).unwrap(), vec![0, 1, 2, 4]);
        assert_eq!(parse_sheet_range("2,1-2", 2).unwrap(), vec![1, 0]);
        for bad in ["", "0", "6", "3-1", "1-", "a", "1,,2", "1 - x"] {
            assert!(parse_sheet_range(bad, 5).is_err(), "{bad}");
        }
    }

    #[test]
    fn pdf_and_dxf_files_are_written() {
        let dir = scratch("files");
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.add_sheet(&SheetInput::default()).unwrap();
        d.add_sheet(&SheetInput::default()).unwrap();
        let file = dir.join("out.pdf");
        let mut o = d.create_pdf_export_options(file.to_str()).unwrap();
        assert!(o.use_line_weights && !o.open_pdf);
        assert_eq!(o.sheets_to_export(), PDFSheetsExport::All);
        assert!(o.set_sheet_range(&d, Some("1-4")).is_err());
        o.set_sheet_range(&d, Some("1,3")).unwrap();
        assert_eq!(o.sheets_to_export(), PDFSheetsExport::Range);
        assert!(o.set_sheets_to_export(4).is_err());
        assert_eq!(d.pdf_export_sheets(&o).unwrap().len(), 2);
        // Ranges come out in sheet order and skip sheets deleted since.
        let ids = d.sheet_ids();
        o.set_sheet_range(&d, Some("3,1-2")).unwrap();
        assert_eq!(d.pdf_export_sheets(&o).unwrap(), ids);
        let mut gone = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        gone.add_sheet(&SheetInput::default()).unwrap();
        let last = gone.add_sheet(&SheetInput::default()).unwrap();
        let mut g = gone.create_pdf_export_options(file.to_str()).unwrap();
        g.set_sheet_range(&gone, Some("3,1")).unwrap();
        gone.delete_sheet(last).unwrap();
        assert_eq!(
            gone.pdf_export_sheets(&g).unwrap(),
            vec![gone.sheet_ids()[0]]
        );
        o.set_sheet_range(&d, Some("2")).unwrap();
        assert_eq!(d.pdf_export_sheets(&o).unwrap(), vec![ids[1]]);
        o.set_sheets_to_export(PDFSheetsExport::Selected.to_raw())
            .unwrap();
        assert_eq!(d.pdf_export_sheets(&o).unwrap(), ids);
        o.set_sheets_to_export(PDFSheetsExport::Current.to_raw())
            .unwrap();
        assert_eq!(d.pdf_export_sheets(&o).unwrap(), vec![d.active_sheet()]);
        o.set_sheet_range(&d, Some("1,3")).unwrap();
        assert!(d.execute_export(None).is_err());
        assert!(
            d.execute_export(Some(&DrawingExportOptions::Pdf(o.clone())))
                .unwrap()
        );
        let bytes = std::fs::read(&file).unwrap();
        assert!(bytes.starts_with(b"%PDF-"));
        let dxf = dir.join("out.dxf");
        let x = d.create_dxf_export_options(dxf.to_str()).unwrap();
        assert!(!x.export_splines_as_splines);
        d.execute_export(Some(&DrawingExportOptions::Dxf(x)))
            .unwrap();
        let text = std::fs::read_to_string(&dxf).unwrap().replace("\r\n", "\n");
        assert!(text.contains("ENTITIES") && text.trim_end().ends_with("EOF"));
        let mut w = d
            .create_dwg_export_options(dir.join("a.dwg").to_str())
            .unwrap();
        assert!(w.set_format(2).is_err());
        w.set_format(0).unwrap();
        assert!(
            d.execute_export(Some(&DrawingExportOptions::Dwg(w.clone())))
                .is_err()
        );
        struct Recorder(std::cell::RefCell<Vec<DWGFormats>>);
        impl DwgWriter for Recorder {
            fn write_dwg(&self, _: &Drawing, o: &DwgExportOptions) -> DrawingResult<()> {
                self.0.borrow_mut().push(o.format());
                Ok(())
            }
        }
        let rec = Recorder(std::cell::RefCell::new(Vec::new()));
        assert!(
            d.execute_export_with(Some(&DrawingExportOptions::Dwg(w.clone())), Some(&rec))
                .unwrap()
        );
        assert_eq!(*rec.0.borrow(), [DWGFormats::Simplified]);
        d.set_export_restricted(true);
        assert!(
            d.execute_export(Some(&DrawingExportOptions::Pdf(o)))
                .is_err()
        );
        assert!(
            d.execute_export_with(Some(&DrawingExportOptions::Dwg(w)), Some(&rec))
                .is_err()
        );
        assert_eq!(
            rec.0.borrow().len(),
            1,
            "a restricted drawing writes nothing"
        );
        std::fs::remove_dir_all(dir).unwrap();
    }
}
