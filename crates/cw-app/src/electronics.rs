//! Local electronics documents. Edits run against the actual file tree so an
//! unrelated edit retains vendor attributes, unknown children and library data.
use crate::error::{AppError, AppResult};
use cw_electronics::eagle::{DrawingKind, EagleFile, REFERENCE_EOL};
use std::path::{Path, PathBuf};

pub(super) fn extension(kind: DrawingKind) -> &'static str {
    match kind {
        DrawingKind::Schematic => "sch",
        DrawingKind::Board => "brd",
        DrawingKind::Library => "lbr",
    }
}
pub(super) fn kind(path: &Path) -> Option<DrawingKind> {
    let ext = path.extension()?;
    [
        DrawingKind::Board,
        DrawingKind::Schematic,
        DrawingKind::Library,
    ]
    .into_iter()
    .find(|k| ext.eq_ignore_ascii_case(extension(*k)))
}
pub(super) struct Product {
    pub file: EagleFile,
    pub path: Option<PathBuf>,
    pub kind: DrawingKind,
    pub sheet: usize,
    paired: Option<crate::documents::DocId>,
    pub ui: Editor,
    revision: u64,
    serial: u64,
    saved: Option<u64>,
    undo: Vec<Step>,
    redo: Vec<Step>,
}
struct Step {
    label: String,
    file: EagleFile,
    sheet: usize,
    revision: u64,
}
impl Product {
    pub fn new(kind: DrawingKind) -> Self {
        Self {
            file: EagleFile::blank(kind),
            kind,
            path: None,
            sheet: 0,
            paired: None,
            ui: Editor {
                params: tools::OptionsBar::new(kind),
                ..Default::default()
            },
            revision: 0,
            serial: 0,
            saved: None,
            undo: vec![],
            redo: vec![],
        }
    }
    pub fn open(path: &Path, recovering: bool) -> AppResult<Self> {
        let expected = kind(path)
            .ok_or_else(|| AppError::bad_call("choose a schematic, board or library file"))?;
        let file = EagleFile::load(path).map_err(|e| AppError::failed(e.to_string()))?;
        if file.kind() != Some(expected) {
            return Err(AppError::bad_call(
                "electronics file type and extension disagree",
            ));
        }
        let mut product = Self::new(expected);
        product.file = file;
        if !recovering {
            product.saved = Some(0);
            product.path = Some(path.to_owned());
        }
        Ok(product)
    }
    pub fn modified(&self) -> bool {
        self.saved != Some(self.revision)
    }
    pub fn label(&self, back: bool) -> Option<String> {
        (if back { &self.undo } else { &self.redo })
            .last()
            .map(|s| s.label.clone())
    }
    pub fn history(&mut self, back: bool) -> bool {
        let (from, to) = if back {
            (&mut self.undo, &mut self.redo)
        } else {
            (&mut self.redo, &mut self.undo)
        };
        let Some(mut step) = from.pop() else {
            return false;
        };
        std::mem::swap(&mut self.file, &mut step.file);
        std::mem::swap(&mut self.sheet, &mut step.sheet);
        std::mem::swap(&mut self.revision, &mut step.revision);
        self.ui.reset();
        to.push(step);
        true
    }
    fn edit<T>(
        &mut self,
        label: &str,
        job: impl FnOnce(&mut EagleFile) -> AppResult<T>,
    ) -> AppResult<T> {
        let mut next = self.file.clone();
        let data = job(&mut next)?;
        if next != self.file {
            self.undo.push(Step {
                label: label.into(),
                file: std::mem::replace(&mut self.file, next),
                sheet: self.sheet,
                revision: self.revision,
            });
            self.redo.clear();
            self.serial += 1;
            self.revision = self.serial;
            self.ui.reset();
        }
        Ok(data)
    }
    pub fn bytes(&self) -> Vec<u8> {
        self.file.to_text(REFERENCE_EOL).into_bytes()
    }
    pub fn save(&mut self, path: &Path, fresh: bool) -> AppResult<()> {
        use std::io::Write;
        if kind(path) != Some(self.kind) {
            return Err(AppError::bad_call(format!(
                "choose a .{} file",
                extension(self.kind)
            )));
        }
        let fail = |e: std::io::Error| AppError::failed(e.to_string());
        let mut staged = tempfile::NamedTempFile::new_in(
            path.parent()
                .ok_or_else(|| AppError::bad_call("select a folder"))?,
        )
        .map_err(fail)?;
        staged.write_all(&self.bytes()).map_err(fail)?;
        staged.flush().map_err(fail)?;
        if fresh {
            staged.persist_noclobber(path)
        } else {
            staged.persist(path)
        }
        .map_err(|e| fail(e.error))?;
        self.saved = Some(self.revision);
        self.path = Some(path.to_owned());
        Ok(())
    }
}

use crate::saving::{Target, confirm};
use crate::shell::Shell;
mod jobs;
mod parts;
mod tools;
use cw_electronics::eagle::{
    Page,
    plot::{Plot, Point, Shape},
    xml::{Element, Node},
};
use eframe::egui::{self, Color32, Pos2, Rect, Ui, Vec2};
use std::collections::BTreeSet;

const NEW: &str = "NewElectronDesignDocumentCommand";
const NEW_LIBRARY: &str = "NewElectronLbrDocumentCommand";
const SCHEMATIC: &str = "SwitchSchDocCmd";
const PCB: &str = "SwitchPcbDocCmd";
pub(super) fn available(id: &str) -> bool {
    matches!(id, NEW | NEW_LIBRARY | SCHEMATIC | PCB)
}

#[derive(Default)]
pub(super) struct Editor {
    plot: Option<Plot>,
    hidden: BTreeSet<usize>,
    zoom: f32,
    pan: Vec2,
    layers: bool,
    layers_initialized: bool,
    pages: Vec<String>,
    status: String,
    notice: String,
    frame: Option<(Point, Point)>,
    params: tools::OptionsBar,
    browser: parts::Browser,
}
impl Editor {
    fn reset(&mut self) {
        self.plot = None;
        self.notice.clear();
        self.browser.reset();
        self.pages.clear();
    }
}

#[derive(Clone, Copy)]
struct Map {
    origin: Pos2,
    scale: f32,
}
impl Map {
    fn pos(self, (x, y): Point) -> Pos2 {
        self.origin + egui::vec2(x as f32, -y as f32) * self.scale
    }
    fn mm(self, p: Pos2) -> Point {
        let delta = (p - self.origin) / self.scale;
        (f64::from(delta.x), -f64::from(delta.y))
    }
    fn view(ui: &Ui, response: &egui::Response, editor: &mut Editor) -> Self {
        let rect = response.rect;
        if response.double_clicked() {
            editor.frame = None;
        }
        let (mut a, mut b) = *editor
            .frame
            .get_or_insert_with(|| Page::bounds(editor.plot.as_ref().expect("page")));
        if (a.0 - b.0).abs().max((a.1 - b.1).abs()) < 0.01 {
            a = (-10., -10.);
            b = (100., 75.);
        }
        let center = egui::vec2((a.0 + b.0) as f32 * 0.5, -(a.1 + b.1) as f32 * 0.5);
        let scale = 0.90
            * (rect.width() / (b.0 - a.0).max(4.) as f32)
                .min(rect.height() / (b.1 - a.1).max(4.) as f32);
        if editor.zoom <= 0. || response.double_clicked() {
            editor.zoom = 1.;
            editor.pan = Vec2::ZERO;
        }
        if response.dragged() {
            editor.pan += response.drag_delta();
        }
        if let Some(cursor) = response.hover_pos() {
            let wheel = ui.input(|i| i.smooth_scroll_delta.y);
            if wheel != 0. {
                let next = (editor.zoom * (wheel * 0.002).exp()).clamp(0.02, 512.);
                editor.pan += (cursor - rect.center() - editor.pan) * (1. - next / editor.zoom);
                editor.zoom = next;
            }
        }
        let scale = (scale * editor.zoom).clamp(0.001, 100000.);
        Self {
            scale,
            origin: rect.center() + editor.pan - center * scale,
        }
    }
}
fn color(layer: usize) -> Color32 {
    match layer {
        1 => Color32::from_rgb(240, 77, 61),
        16 => Color32::from_rgb(79, 135, 247),
        17 | 18 | 91 => Color32::from_rgb(71, 202, 126),
        20 | 21 | 94 => Color32::from_rgb(226, 230, 232),
        22 | 92 => Color32::from_rgb(115, 209, 218),
        25 | 27 | 95 | 96 => Color32::from_rgb(217, 222, 226),
        _ => Color32::from_rgb(183, 151, 213),
    }
}
fn paint(p: &egui::Painter, map: Map, items: &Plot, hidden: &BTreeSet<usize>) {
    for (layer, item) in items {
        if hidden.contains(layer) {
            continue;
        }
        let ink = color(*layer);
        let stroke = |width: f64| egui::Stroke::new((width as f32 * map.scale).max(1.), ink);
        match item {
            Shape::Path(points, width, fill) => {
                let vertices: Vec<_> = points.iter().copied().map(|at| map.pos(at)).collect();
                if *fill && vertices.len() > 2 {
                    let coords: Vec<_> = points.iter().flat_map(|&(x, y)| [x, y]).collect();
                    if let Ok(indices) = earcutr::earcut(&coords, &[], 2) {
                        let mut mesh = egui::Mesh::default();
                        for &q in &vertices {
                            mesh.colored_vertex(q, ink);
                        }
                        mesh.indices.extend(indices.into_iter().map(|i| i as u32));
                        p.add(egui::Shape::mesh(mesh));
                    }
                    if *width > 0. {
                        p.add(egui::Shape::closed_line(vertices, stroke(*width)));
                    }
                } else if vertices.len() >= 2 {
                    p.add(egui::Shape::line(vertices, stroke(*width)));
                }
            }
            Shape::Disk(at, radius, w) => {
                let center = map.pos(*at);
                let size = *radius as f32 * map.scale;
                if *w > 0. {
                    p.circle_stroke(center, size, stroke(*w));
                } else {
                    p.circle_filled(center, size, ink);
                }
            }
            Shape::Drill(at, diameter, _) => {
                p.circle_filled(
                    map.pos(*at),
                    *diameter as f32 * 0.5 * map.scale,
                    Color32::BLACK,
                );
            }
            Shape::Text(at, h, a, text) => {
                let height = *h as f32 * map.scale;
                if (0.7..=4096.).contains(&height) {
                    let point = map.pos(*at)
                        - egui::emath::Rot2::from_angle(-*a as f32) * egui::vec2(0., height);
                    let galley = p.layout_no_wrap(
                        text.clone(),
                        egui::FontId::proportional(height * 1.3),
                        ink,
                    );
                    p.add(egui::epaint::TextShape::new(point, galley, ink).with_angle(-*a as f32));
                }
            }
        }
    }
}

impl Product {
    fn load_page(&mut self) {
        if self.ui.plot.is_some() {
            return;
        }
        if !self.ui.layers_initialized {
            self.ui.layers_initialized = true;
            self.ui.hidden = self
                .file
                .layers()
                .into_iter()
                .filter(|e| e.attr("visible") == Some("no") || e.attr("active") == Some("no"))
                .filter_map(|e| e.attr("number")?.parse().ok())
                .collect();
        }
        let pages = self.file.pages();
        self.sheet = self.sheet.min(pages.len().saturating_sub(1));
        self.ui.pages = pages
            .iter()
            .enumerate()
            .map(|(i, p)| {
                if let Some(name) = p.element.attr("name") {
                    format!("{} · {name}", p.element.name)
                } else {
                    format!("{} {}", p.element.name, i + 1)
                }
            })
            .collect();
        self.ui.plot = Some(
            pages
                .get(self.sheet)
                .map(Page::geometry)
                .unwrap_or_default(),
        );
    }
    fn change_sheet(&mut self, n: usize) {
        self.sheet = n;
        self.ui.reset();
        self.ui.zoom = 0.;
        self.ui.frame = None;
        self.load_page();
    }
    fn pdf(&self, dest: &Path) -> AppResult<()> {
        let mgr = self.file.export_manager();
        let opts = mgr
            .create_pdf_export_options(dest)
            .ok_or_else(|| AppError::bad_call("select a schematic or board"))?;
        mgr.execute(&opts)
            .map_err(|e| AppError::failed(e.to_string()))?;
        Ok(())
    }
    fn show(&mut self, ui: &mut Ui) -> AppResult<()> {
        self.load_page();
        let mut page = self.sheet;
        self.exports(ui)?;
        ui.horizontal_wrapped(|ui| {
            let title = self.ui.pages.get(page).map_or("Library", String::as_str);
            egui::ComboBox::from_id_salt("electronics-page")
                .selected_text(title)
                .show_ui(ui, |ui| {
                    for (index, name) in self.ui.pages.iter().enumerate() {
                        ui.selectable_value(&mut page, index, name);
                    }
                });
            ui.toggle_value(&mut self.ui.layers, "Layers");
            if ui.button("Fit").clicked() {
                self.ui.zoom = 0.;
                self.ui.frame = None;
            }
        });
        if page != self.sheet {
            self.change_sheet(page);
            self.ui.params.cancel();
        }
        self.parts(ui)?;
        self.tools(ui)?;
        if self.ui.layers {
            egui::ScrollArea::vertical()
                .max_height(125.)
                .show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        for layer in self.file.layers() {
                            let Some(n) = layer.attr("number").and_then(|s| s.parse().ok()) else {
                                continue;
                            };
                            let mut on = !self.ui.hidden.contains(&n);
                            let label = format!("{n} {}", layer.attr("name").unwrap_or_default());
                            if ui
                                .checkbox(&mut on, egui::RichText::new(label).color(color(n)))
                                .changed()
                            {
                                if on {
                                    self.ui.hidden.remove(&n);
                                } else {
                                    self.ui.hidden.insert(n);
                                }
                            }
                        }
                    });
                });
        }
        let (response, painter) =
            ui.allocate_painter(ui.available_size(), egui::Sense::click_and_drag());
        painter.rect_filled(response.rect, 0., Color32::from_rgb(26, 31, 36));
        let map = Map::view(ui, &response, &mut self.ui);
        if let Some(plot) = self.ui.plot.as_ref() {
            paint(&painter, map, plot, &self.ui.hidden);
        }
        self.pointer(map, &response, &painter)
    }
}

impl Shell {
    pub(crate) fn in_electronics(&self) -> bool {
        self.app
            .documents
            .active()
            .is_some_and(|d| d.electronics.is_some())
    }
    fn counterpart(&self, kind: DrawingKind) -> Option<crate::documents::DocId> {
        let doc = self.app.documents.active()?;
        let source = doc.id();
        let counterpart = doc.path().map(|p| p.with_extension(extension(kind)));
        let associated = doc.electronics.as_ref().and_then(|p| p.paired);
        associated
            .filter(|&id| {
                self.app
                    .documents
                    .get(id)
                    .is_some_and(|d| d.electronics.as_ref().is_some_and(|e| e.kind == kind))
            })
            .or_else(|| {
                self.app
                    .documents
                    .iter()
                    .find(|d| {
                        d.electronics.as_ref().is_some_and(|e| {
                            e.kind == kind
                                && (e.paired == Some(source)
                                    || (d.path().is_some() && d.path() == counterpart.as_deref()))
                        })
                    })
                    .map(|d| d.id())
            })
    }
    fn annotate_layout(&mut self, source: crate::documents::DocId) -> AppResult<()> {
        let drawing = self
            .app
            .documents
            .get(source)
            .and_then(|doc| doc.electronics.as_ref())
            .ok_or_else(|| AppError::bad_call("open the schematic"))?;
        let layout = self
            .app
            .documents
            .active()
            .and_then(|doc| doc.electronics.as_ref())
            .ok_or_else(|| AppError::bad_call("open the board"))?;
        let result = layout
            .file
            .updated_from_schematic(&drawing.file)
            .map_err(|e| AppError::failed(e.to_string()))?;
        let dest = self
            .app
            .documents
            .active_mut()
            .and_then(|doc| doc.electronics.as_mut())
            .ok_or_else(|| AppError::bad_call("open the board"))?;
        dest.edit("Update board", |tree| {
            *tree = result;
            Ok(())
        })?;
        dest.ui.frame = None;
        dest.ui.zoom = 0.;
        Ok(())
    }
    pub(crate) fn electronics_bar(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            if self.app.documents.active().is_some_and(|d| {
                d.electronics
                    .as_ref()
                    .is_some_and(|p| p.kind == DrawingKind::Board)
            }) && let Some(source) = self.counterpart(DrawingKind::Schematic)
                && ui.button("Update from schematic").clicked()
            {
                let result = self.annotate_layout(source);
                self.report_result("Update board", result);
            }
            for id in [
                SCHEMATIC,
                PCB,
                NEW_LIBRARY,
                "UndoCommand",
                "RedoCommand",
                "SaveDocumentCommand",
                "OpenDocumentCommand",
            ] {
                if ui.button(crate::labels::label(id)).clicked() {
                    self.run_command(id, "", &mut crate::shell::DesktopPrompter);
                }
            }
        });
    }
    pub(crate) fn electronics_canvas(&mut self, ui: &mut Ui) {
        if let Some(product) = self
            .app
            .documents
            .active_mut()
            .and_then(|d| d.electronics.as_mut())
        {
            match product.show(ui) {
                Ok(()) => self.status.clone_from(&product.ui.status),
                Err(e) => self.status = e.message().to_owned(),
            }
        }
    }
    pub(crate) fn run_electronics(&mut self, id: &str, argument: &str) -> bool {
        let new = match id {
            NEW => Some((DrawingKind::Schematic, "Schematic")),
            NEW_LIBRARY => Some((DrawingKind::Library, "Library")),
            PCB => Some((DrawingKind::Board, "Board")),
            SCHEMATIC => Some((DrawingKind::Schematic, "Schematic")),
            _ => None,
        };
        if let Some((kind, label)) = new {
            if matches!(id, PCB | SCHEMATIC)
                && let Some(doc) = self.app.documents.active()
            {
                if doc.electronics.as_ref().is_some_and(|e| e.kind == kind) {
                    return true;
                }
                let source = doc.id();
                let base = doc.name().to_owned();
                let sibling = self.counterpart(kind);
                if let Some(found) = sibling {
                    let answer = self.app.documents.activate(found);
                    self.report_result(label, answer);
                } else if let Some(file) = doc
                    .path()
                    .map(|p| p.with_extension(extension(kind)))
                    .filter(|p| p.is_file())
                {
                    let answer = self.app.open(&file);
                    self.report_result(label, answer);
                } else {
                    let mut tab = Product::new(kind);
                    if kind == DrawingKind::Board
                        && let Some(source) = doc
                            .electronics
                            .as_ref()
                            .filter(|e| e.kind == DrawingKind::Schematic)
                    {
                        match source.file.new_board_from_schematic() {
                            Ok(f) => tab.file = f,
                            Err(e) => {
                                self.status = e.to_string();
                                return true;
                            }
                        }
                    }
                    tab.paired = Some(source);
                    let created = self.app.documents.add_electronics(tab, &base);
                    if let Some(e) = self
                        .app
                        .documents
                        .get_mut(source)
                        .and_then(|d| d.electronics.as_mut())
                    {
                        e.paired = Some(created);
                    }
                }
            } else {
                self.app
                    .documents
                    .add_electronics(Product::new(kind), label);
            }
            self.app.sync_workspace();
            return true;
        }
        if !self.in_electronics() {
            return false;
        }
        if id == "ExportCommand" {
            if let Some(d) = self.app.documents.active()
                && let Some(e) = &d.electronics
            {
                let target = if argument.is_empty() {
                    rfd::FileDialog::new()
                        .set_file_name(format!("{}.pdf", d.name()))
                        .add_filter("PDF", &["pdf"])
                        .save_file()
                        .map(|p| Target::from(p).renamed(|p| p.with_extension("pdf")))
                } else {
                    Some(PathBuf::from(argument).into())
                };
                if let Some(target) = target {
                    let mut ask = |files: &[PathBuf]| argument.is_empty() && confirm(files);
                    let answer = target
                        .write(&mut ask, |p| e.pdf(p))
                        .map(drop)
                        .map_err(AppError::failed);
                    self.report_result("Export", answer);
                }
            }
            return true;
        }
        false
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Application;

    #[test]
    fn desktop_switches_electronics_views_and_exports_the_same_sheet() {
        let mut shell = Shell::new(Application::start(None));
        let mut prompt = crate::shell::DesktopPrompter;
        shell.run_command(NEW, "", &mut prompt);
        let schematic = shell.app.documents.active_id().unwrap();
        assert!(shell.in_electronics());
        shell.run_command(PCB, "", &mut prompt);
        let board = shell.app.documents.active_id().unwrap();
        assert_ne!(schematic, board);
        let doc = shell.app.documents.active_mut().unwrap();
        let product = doc.electronics.as_mut().unwrap();
        product
            .edit("Hole", |f| {
                f.drawing_mut()
                    .unwrap()
                    .path_mut(&["board", "plain"])
                    .unwrap()
                    .children
                    .push(Node::Element(
                        Element::new("hole")
                            .with_attr("x", "40")
                            .with_attr("y", "21")
                            .with_attr("drill", "1.2"),
                    ));
                Ok(())
            })
            .unwrap();
        product.load_page();
        assert_eq!(product.ui.plot.as_ref().unwrap().len(), 1);
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(1200., 800.))),
                ..Default::default()
            },
            |ui| shell.draw(ui),
        );
        output.textures_delta.clear();
        assert!(!output.shapes.is_empty());
        let dir = tempfile::tempdir().unwrap();
        shell
            .app
            .save_as(board, &dir.path().join("renamed.brd"), "")
            .unwrap();
        let dest = dir.path().join("board.pdf");
        shell.run_command("ExportCommand", dest.to_str().unwrap(), &mut prompt);
        assert!(std::fs::read(dest).unwrap().starts_with(b"%PDF"));
        shell.run_command(SCHEMATIC, "", &mut prompt);
        assert_eq!(shell.app.documents.active_id(), Some(schematic));
        shell.run_command(PCB, "", &mut prompt);
        assert_eq!(shell.app.documents.active_id(), Some(board));
    }
    #[test]
    fn electronics_documents_persist_undo_redo_and_preserve_unknown_metadata() {
        let folder = tempfile::tempdir().unwrap();
        let mut app = Application::start(None);
        for ty in [
            DrawingKind::Board,
            DrawingKind::Schematic,
            DrawingKind::Library,
        ] {
            let id = app.documents.add_electronics(Product::new(ty), "Circuit");
            let file = folder.path().join(format!("control.{}", extension(ty)));
            app.save_as(id, &file, "").unwrap();
            assert!(!app.documents.active().unwrap().is_modified());
            let d = app.documents.active_mut().unwrap();
            let e = d.electronics.as_mut().unwrap();
            let failed: AppResult<()> = e.edit("Broken", |tree| {
                tree.doc.root.name = "invalid".into();
                Err(AppError::failed("invalid change"))
            });
            assert!(failed.is_err());
            assert!(!e.modified());
            e.edit("Metadata", |tree| {
                tree.drawing_mut().unwrap().children.push(Node::Element(
                    Element::new("extension").with_attr("key", "A&B"),
                ));
                Ok(())
            })
            .unwrap();
            assert!(app.undo().unwrap());
            assert!(!app.documents.active().unwrap().is_modified());
            assert!(app.redo().unwrap());
            app.documents.save(id, "").unwrap();
            assert_eq!(app.open(&file).unwrap(), id);
            let mut reopened = Application::start(None);
            reopened.open(&file).unwrap();
            let tab = reopened.documents.active().unwrap();
            assert_eq!(tab.path(), Some(file.as_path()));
            assert_eq!(tab.electronics().unwrap().kind(), Some(ty));
            assert_eq!(
                tab.electronics()
                    .unwrap()
                    .drawing()
                    .unwrap()
                    .child("extension")
                    .unwrap()
                    .attr("key"),
                Some("A&B")
            );
            assert!(!tab.is_modified());
        }
    }
}
