//! Vector printing on letter paper with per-sheet scaling and tiling.
use super::{
    DrawingKind, EagleFile,
    export::{ExportManager, ExportOptions},
    plot::{Plot, Point, Shape, flatten},
};
use crate::{
    error::{EcadError, EngineStatus},
    layers::PALETTE,
};
use cw_drawing::pdf::{Canvas, LineCap, POINTS_PER_MM, PdfDocument, StandardFont};
use std::{collections::BTreeMap, path::PathBuf};
/// Print settings for a board or schematic.
#[derive(Clone, Debug)]
pub struct PdfExportOptions {
    /// Destination, including the extension.
    pub output_path: PathBuf,
    scale: f64,
    limit: u32,
    /// Rotate the paper to landscape.
    pub is_landscape: bool,
    /// Print the file and timestamp in the lower margin.
    pub show_caption: bool,
    /// Include module sheets and inactive sheets.
    pub all_sheets: bool,
    /// Zero-based selected sheet when printing a single sheet.
    pub active_sheet: usize,
    kind: DrawingKind,
}
impl ExportManager<'_> {
    /// Libraries have no printable sheets.
    pub fn create_pdf_export_options(&self, path: impl Into<PathBuf>) -> Option<PdfExportOptions> {
        let kind = self.0.kind()?;
        (kind != DrawingKind::Library).then(|| PdfExportOptions {
            kind,
            output_path: path.into(),
            scale: 1.,
            limit: 1,
            is_landscape: false,
            show_caption: true,
            all_sheets: true,
            active_sheet: 0,
        })
    }
}
impl PdfExportOptions {
    /// Requested print scale before page fitting.
    pub fn scale_factor(&self) -> f64 {
        self.scale
    }
    /// Set true size (1) or a magnification.
    pub fn set_scale_factor(&mut self, v: f64) -> Result<(), EcadError> {
        if !(0.001..=1000.).contains(&v) {
            return Err(EcadError::validation("invalid scale"));
        }
        self.scale = v;
        Ok(())
    }
    /// Maximum pages per sheet, zero for unlimited.
    pub fn page_limit(&self) -> u32 {
        self.limit
    }
    /// Limit the page count by shrinking the drawing if needed.
    pub fn set_page_limit(&mut self, v: i32) -> Result<(), EcadError> {
        self.limit = v
            .try_into()
            .map_err(|_| EcadError::validation("negative page limit"))?;
        Ok(())
    }
}
fn error(e: impl ToString) -> EcadError {
    EcadError::engine(EngineStatus::GenericException as i32, Some(&e.to_string()))
}
impl ExportOptions for PdfExportOptions {
    fn write(&self, file: &EagleFile) -> Result<(), EcadError> {
        if self.output_path.as_os_str().is_empty() {
            return Err(EcadError::validation("missing PDF destination"));
        }
        let doc = self.render(file)?;
        std::fs::write(&self.output_path, doc.to_bytes().map_err(error)?).map_err(error)
    }
}
type Layers = BTreeMap<usize, Option<u32>>;
const FONT: StandardFont = StandardFont::Helvetica;
fn bounds(plot: &Plot) -> (Point, Point) {
    let mut lo = (f64::INFINITY, f64::INFINITY);
    let mut hi = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut add = |(x, y): Point, r: f64| {
        lo.0 = lo.0.min(x - r);
        lo.1 = lo.1.min(y - r);
        hi.0 = hi.0.max(x + r);
        hi.1 = hi.1.max(y + r)
    };
    for (_, s) in plot {
        match s {
            Shape::Path(v, w, _) => {
                for &p in v {
                    add(p, w / 2.)
                }
            }
            Shape::Disk(p, r, w) => add(*p, r + w / 2.),
            Shape::Drill(p, d, _) => add(*p, d / 2.),
            Shape::Text((x, y), h, a, t) => {
                let (s, c) = a.sin_cos();
                let w = t
                    .lines()
                    .map(|line| FONT.text_width(line, *h * 1000. / FONT.cap_height()))
                    .fold(0., f64::max);
                let height = *h * (1. + 1.5 * t.lines().count().saturating_sub(1) as f64);
                for u in [0., w] {
                    for v in [0., height] {
                        add((x + c * u - s * v, y + s * u + c * v), 0.)
                    }
                }
            }
        }
    }
    if plot.is_empty() {
        ((0., 0.), (0., 0.))
    } else {
        (lo, hi)
    }
}
fn paint(c: &mut Canvas<'_>, plot: &Plot, layers: &Layers) {
    c.set_line_cap(LineCap::Round);
    for (l, shape) in plot {
        let color = layers.get(l).copied().flatten().unwrap_or_default();
        let [_, r, g, b] = color.to_be_bytes();
        let (r, g, b) = if r.min(g).min(b) > 190 {
            (0., 0., 0.)
        } else {
            (r as f64 / 255., g as f64 / 255., b as f64 / 255.)
        };
        c.set_stroke_rgb(r, g, b);
        c.set_fill_rgb(r, g, b);
        match shape {
            Shape::Path(v, w, fill) => {
                if let Some(&(x, y)) = v.first() {
                    c.move_to(x, y);
                    for &(x, y) in &v[1..] {
                        c.line_to(x, y)
                    }
                    c.set_line_width(*w);
                    if *fill {
                        c.close();
                        if *w > 0. { c.fill_stroke() } else { c.fill() }
                    } else {
                        c.stroke()
                    }
                }
            }
            Shape::Disk((x, y), r, w) => {
                c.arc(*x, *y, *r, 0., std::f64::consts::TAU, true);
                if *w > 0. {
                    c.set_line_width(*w);
                    c.stroke()
                } else {
                    c.fill()
                }
            }
            Shape::Drill((x, y), d, plated) => {
                c.set_fill_rgb(1., 1., 1.);
                c.arc(*x, *y, d / 2., 0., std::f64::consts::TAU, true);
                if *plated {
                    c.fill()
                } else {
                    c.set_line_width(0.1);
                    c.fill_stroke()
                }
            }
            Shape::Text((x, y), h, a, t) => {
                for (i, line) in t.lines().rev().enumerate() {
                    let offset = -(i as f64) * h * 1.5;
                    c.text(
                        FONT,
                        h * 1000. / FONT.cap_height(),
                        x + offset * a.sin(),
                        y - offset * a.cos(),
                        *a,
                        line,
                    )
                }
            }
        }
    }
}
impl PdfExportOptions {
    fn render(&self, file: &EagleFile) -> Result<PdfDocument, EcadError> {
        if file.kind() != Some(self.kind) {
            return Err(EcadError::validation("wrong drawing type"));
        }
        let mut layers = Layers::new();
        if let Some(list) = file.drawing().and_then(|d| d.child("layers")) {
            for l in list.children_named("layer") {
                if let Some(id) = l.attr("number").and_then(|s| s.parse().ok()) {
                    let color = l
                        .attr("color")
                        .and_then(|s| s.parse::<usize>().ok())
                        .and_then(|i| PALETTE.get(i))
                        .copied()
                        .unwrap_or_default();
                    layers.insert(
                        id,
                        (l.attr("visible") != Some("no") && l.attr("active") != Some("no"))
                            .then_some(color),
                    );
                }
            }
        }
        let mut doc = PdfDocument::new();
        if let Some(board) = file.board() {
            self.print(&mut doc, flatten(board, board, board), &layers)?
        } else if let Some(root) = file.schematic() {
            let scopes = std::iter::once(root)
                .chain(root.child("modules").into_iter().flat_map(|m| m.elements()));
            let mut index = 0;
            for scope in scopes {
                if let Some(sheets) = scope.child("sheets") {
                    for sheet in sheets.children_named("sheet") {
                        if self.all_sheets || index == self.active_sheet {
                            self.print(&mut doc, flatten(root, scope, sheet), &layers)?
                        }
                        index += 1;
                    }
                }
            }
        }
        if doc.page_count() == 0 {
            return Err(EcadError::validation("no printable sheet"));
        }
        Ok(doc)
    }
    fn print(
        &self,
        doc: &mut PdfDocument,
        mut plot: Plot,
        layers: &Layers,
    ) -> Result<(), EcadError> {
        plot.retain(|(l, s)| {
            !matches!(layers.get(l), Some(None)) || matches!(s, Shape::Drill(_, _, true))
        });
        plot.sort_by_key(|(_, s)| match s {
            Shape::Path(_, _, true) => 0,
            Shape::Drill(..) => 2,
            Shape::Text(..) => 3,
            _ => 1,
        });
        let ((x, y), (right, top)) = bounds(&plot);
        let (w, h) = if self.is_landscape {
            (792., 612.)
        } else {
            (612., 792.)
        };
        let footer = if self.show_caption { 14. } else { 0. };
        let (pw, ph) = (w - 24., h - 24. - footer);
        let (dx, dy) = (right - x, top - y);
        if !dx.is_finite() || !dy.is_finite() {
            return Err(error("invalid drawing bounds"));
        }
        let tiles = |f: f64| {
            (
                ((dx / pw * f - 1e-10).ceil() as usize).max(1),
                ((dy / ph * f - 1e-10).ceil() as usize).max(1),
            )
        };
        let count = |f| {
            let (a, b) = tiles(f);
            a.saturating_mul(b)
        };
        let mut f = self.scale * POINTS_PER_MM;
        if self.limit != 0 && count(f) > self.limit as usize {
            let mut high = f;
            f = 0.;
            for _ in 0..64 {
                let mid = (high + f) / 2.;
                if count(mid) > self.limit as usize {
                    high = mid
                } else {
                    f = mid
                }
            }
        }
        if f == 0. || count(f) > 10000 {
            return Err(error("print job too large"));
        }
        let (cols, rows) = tiles(f);
        let scale = if f == POINTS_PER_MM {
            String::new()
        } else {
            format!(" f={:.2}", f / POINTS_PER_MM)
        };
        let caption = format!(
            "{}{scale} {}",
            chrono::Local::now().format("%-m/%-d/%Y %-I:%M %p"),
            self.output_path.display()
        );
        for j in 0..rows {
            for i in 0..cols {
                let mut page = doc.add_page(w, h);
                if self.show_caption {
                    page.text(FONT, 8., 12., 14., 0., &caption)
                }
                page.save();
                page.rect(12., 12. + footer, pw, ph);
                page.clip();
                let tx = 12. + (pw * cols as f64 - dx * f) / 2. - x * f - pw * i as f64;
                let ty = 12. + footer + (ph * rows as f64 - dy * f) / 2.
                    - y * f
                    - ph * (rows - 1 - j) as f64;
                page.transform([f, 0., 0., f, tx, ty]);
                paint(&mut page, &plot, layers);
                page.restore();
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn limits_and_unlimited_tiles() {
        let f=EagleFile::parse(r#"<eagle><drawing><board><plain><wire x1="0" y1="0" x2="540" y2="400" layer="20"/></plain></board></drawing></eagle>"#).unwrap();
        let mut o = f
            .export_manager()
            .create_pdf_export_options("board.pdf")
            .unwrap();
        for v in [0., 0.00099, 1000.1, f64::NAN] {
            assert!(o.set_scale_factor(v).is_err())
        }
        assert!(o.set_page_limit(-1).is_err());
        assert_eq!((o.scale_factor(), o.page_limit()), (1., 1));
        assert_eq!(o.render(&f).unwrap().page_count(), 1);
        o.show_caption = false;
        o.set_page_limit(0).unwrap();
        assert_eq!(o.render(&f).unwrap().page_count(), 6);
        o.is_landscape = true;
        let d = o.render(&f).unwrap();
        assert_eq!(d.page_count(), 4);
        assert!(d.to_bytes().unwrap().starts_with(b"%PDF-"));
        o.set_page_limit(2).unwrap();
        assert!(o.render(&f).unwrap().page_count() <= 2);
        o.set_scale_factor(0.001).unwrap();
        assert_eq!(o.render(&f).unwrap().page_count(), 1);
    }
    #[test]
    fn module_sheets_and_hidden_layers() {
        let f=EagleFile::parse(r#"<eagle><drawing><layers><layer number="93" visible="no"/></layers><schematic><modules><module><sheets><sheet/></sheets></module></modules><sheets><sheet/><sheet><plain><wire x1="0" x2="2000" layer="93"/></plain></sheet></sheets></schematic></drawing></eagle>"#).unwrap();
        let mut o = f
            .export_manager()
            .create_pdf_export_options("circuit.pdf")
            .unwrap();
        o.set_page_limit(0).unwrap();
        assert_eq!(o.render(&f).unwrap().page_count(), 3);
        o.all_sheets = false;
        o.active_sheet = 2;
        assert_eq!(o.render(&f).unwrap().page_count(), 1);
        o.active_sheet = 3;
        assert!(o.render(&f).is_err());
    }
}
