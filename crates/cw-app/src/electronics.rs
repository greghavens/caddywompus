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
            ui: Editor::default(),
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

#[derive(Default)]
pub(super) struct Editor {
    plot: Option<cw_electronics::eagle::plot::Plot>,
}
impl Editor {
    fn reset(&mut self) {
        self.plot = None;
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Application;
    use cw_electronics::eagle::xml::{Element, Node};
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
