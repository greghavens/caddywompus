//! Local drawing documents and their placed source geometry.
use crate::{
    app::Application,
    documents::{DocId, OpenDocument},
    error::{AppError, AppResult},
};
use cw_drawing::{
    creation::DrawingManager,
    datafile::DataFile,
    drawing::Drawing,
    error::DrawingResult,
    model::{ModelBody, ModelComponent, ModelRef, StaticModel},
};
use cw_math::Matrix4;
use std::path::{Path, PathBuf};

impl From<cw_drawing::error::DrawingError> for AppError {
    fn from(error: cw_drawing::error::DrawingError) -> Self {
        Self::failed(error.message())
    }
}

fn snapshot(doc: &OpenDocument) -> AppResult<ModelRef> {
    if doc.drawing.is_some() {
        return Err(AppError::bad_call("select a source design"));
    }
    let design = doc.design();
    let root = design.root_component_key();
    let mut model = StaticModel::new(doc.name()).with_revision(design.state_revision());
    let mut placed = vec![(root, Matrix4::IDENTITY, true)];
    let mut rows: Vec<ModelComponent> = Vec::new();
    for path in design.component_all_occurrences(root)? {
        let component = design.occurrence_component(&path)?;
        let transform = Matrix4::from_array(&design.occurrence_transform2(&path)?)
            .map_err(|_| AppError::failed("invalid occurrence placement"))?;
        let visible = design.occurrence_is_visible(&path)?;
        placed.push((component, transform, visible));
        let name = design.component_name(component)?;
        if let Some(row) = rows.iter_mut().find(|r| r.name == name) {
            row.quantity += 1;
            row.visible |= visible;
        } else {
            rows.push(ModelComponent {
                name,
                occurrence: design.occurrence_full_path_name(&path)?,
                quantity: 1,
                level: u32::try_from(path.indices().len()).unwrap_or(u32::MAX),
                visible,
                ..Default::default()
            });
        }
    }
    for row in rows {
        model = model.with_component(row);
    }
    let keys = design.solid_body_keys();
    let owners = design.solid_body_components();
    let mut any = false;
    for (i, body) in design.solid_bodies().iter().enumerate() {
        let Some(&owner) = owners.get(i) else {
            continue;
        };
        let component = design.component_name(owner)?;
        let key = keys.get(&i).copied();
        let name = key
            .map(|b| design.body_name(b))
            .transpose()?
            .unwrap_or_else(|| format!("Body {}", i + 1));
        let visible = key
            .map(|b| design.body_is_visible(b))
            .transpose()?
            .unwrap_or(true);
        for &(id, placement, shown) in &placed {
            if id != owner {
                continue;
            }
            let mut source = ModelBody::new(&name, &component, body.clone());
            source.transform = placement;
            source.visible = visible && shown;
            any |= source.visible;
            model = model.with_body(source);
        }
    }
    if !any {
        return Err(AppError::bad_call(
            "select a design containing visible bodies",
        ));
    }
    Ok(model.into_ref())
}

pub(super) struct Product {
    pub paper: crate::paper::Paper,
    pub drawing: Drawing,
    pub source: Option<DocId>,
    pub path: Option<PathBuf>,
    serial: u64,
    pub(super) revision: u64,
    saved: Option<u64>,
    undo: Vec<Step>,
    redo: Vec<Step>,
}
struct Step {
    name: String,
    drawing: Drawing,
    revision: u64,
}
impl Product {
    pub fn new(drawing: Drawing, source: Option<DocId>, path: Option<PathBuf>) -> Self {
        Self {
            drawing,
            source,
            saved: path.as_ref().map(|_| 0),
            path,
            paper: crate::paper::Paper::default(),
            serial: 0,
            revision: 0,
            undo: Vec::new(),
            redo: Vec::new(),
        }
    }
    pub fn modified(&self) -> bool {
        Some(self.revision) != self.saved
    }
    pub fn label(&self, undo: bool) -> Option<String> {
        (if undo { &self.undo } else { &self.redo })
            .last()
            .map(|s| s.name.clone())
    }
    pub fn history(&mut self, undo: bool) -> bool {
        let (from, to) = if undo {
            (&mut self.undo, &mut self.redo)
        } else {
            (&mut self.redo, &mut self.undo)
        };
        let Some(mut step) = from.pop() else {
            return false;
        };
        std::mem::swap(&mut self.drawing, &mut step.drawing);
        std::mem::swap(&mut self.revision, &mut step.revision);
        to.push(step);
        true
    }
    pub fn edit<T>(
        &mut self,
        label: &str,
        change: impl FnOnce(&mut Drawing) -> DrawingResult<T>,
    ) -> AppResult<T> {
        let mut next = self.drawing.clone();
        let out = change(&mut next)?;
        self.undo.push(Step {
            name: label.to_owned(),
            revision: self.revision,
            drawing: std::mem::replace(&mut self.drawing, next),
        });
        self.redo.clear();
        self.serial += 1;
        self.revision = self.serial;
        Ok(out)
    }
    pub fn save(&mut self, path: &Path, new: bool) -> AppResult<()> {
        if !native(path) {
            return Err(AppError::bad_call(
                "save the drawing as an .f2d or .f2t file",
            ));
        }
        let folder = path
            .parent()
            .ok_or_else(|| AppError::bad_call("missing output directory"))?;
        let mut next = self.drawing.clone();
        let name = path.file_stem().unwrap_or_default().to_string_lossy();
        next.set_name(name.as_ref());
        let file = tempfile::Builder::new()
            .suffix(if template(path) { ".f2t" } else { ".f2d" })
            .tempfile_in(folder)
            .map_err(|e| AppError::failed(e.to_string()))?;
        next.save(file.path())?;
        if new {
            file.persist_noclobber(path)
        } else {
            file.persist(path)
        }
        .map_err(|e| AppError::failed(e.error.to_string()))?;
        self.drawing = next;
        self.saved = Some(self.revision);
        self.path = Some(path.into());
        Ok(())
    }
}

pub(super) fn template(path: &Path) -> bool {
    path.extension()
        .is_some_and(|v| v.eq_ignore_ascii_case("f2t"))
}
pub(super) fn native(path: &Path) -> bool {
    template(path)
        || path
            .extension()
            .is_some_and(|v| v.eq_ignore_ascii_case("f2d"))
}

impl Application {
    /// Refresh sheet geometry from the open design associated with this drawing.
    ///
    /// # Errors
    /// Missing design, no change, or a projection failure.
    pub fn update_drawing(&mut self) -> AppResult<()> {
        let product = self
            .documents
            .active()
            .and_then(|tab| tab.drawing.as_deref())
            .ok_or_else(|| AppError::bad_call("open a drawing first"))?;
        let source = product
            .source
            .or_else(|| {
                let name = &product.drawing.stored_model()?.0;
                let mut candidates = self
                    .documents
                    .iter()
                    .filter(|d| d.drawing.is_none() && d.name() == name);
                let id = candidates.next()?.id();
                candidates.next().is_none().then_some(id)
            })
            .ok_or_else(|| AppError::bad_call("open the source design first"))?;
        let doc = self
            .documents
            .get(source)
            .ok_or_else(|| AppError::bad_call("the source design is closed"))?;
        let model = snapshot(doc)?;
        let target = self
            .documents
            .active_mut()
            .and_then(|d| d.drawing.as_mut())
            .ok_or_else(|| AppError::bad_call("open the drawing first"))?;
        target.source = Some(source);
        target.edit("Get latest", |drawing| {
            drawing.rebind_model_reference(model);
            drawing.update_all_references()
        })
    }

    /// Create a drawing of the active design at the current timeline position.
    ///
    /// # Errors
    /// No model, invalid geometry or failed projection.
    pub fn drawing_from_design(&mut self) -> AppResult<DocId> {
        let doc = self
            .documents
            .active()
            .ok_or_else(|| AppError::bad_call("open a design first"))?;
        let id = doc.id();
        let model = snapshot(doc)?;
        let name = format!("{} Drawing", doc.name());
        let manager = DrawingManager::get();
        let data = DataFile::new(format!("{}.f3d", doc.name()));
        let input = manager.create_drawing_input(Some(&data), 0)?;
        let mut drawing = manager
            .create_drawing(Some(&input), &|_: &DataFile| Some(model.clone()))?
            .drawing;
        drawing.set_name(&name);
        let drawing = self
            .documents
            .add_drawing(Product::new(drawing, Some(id), None), &name);
        self.sync_workspace();
        Ok(drawing)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::geometry::{PrimitiveShape, SketchPlane};

    #[test]
    fn drawing_is_a_separate_local_document_with_save_points() {
        let mut app = Application::start(None);
        let source = app.documents.active_id().unwrap();
        assert!(app.drawing_from_design().is_err());
        app.documents
            .active_mut()
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["37 mm", "22 mm", "11 mm"],
                3,
            )
            .unwrap();
        let id = app.drawing_from_design().unwrap();
        assert_ne!(id, source);
        let doc = app.documents.active_mut().unwrap();
        assert!(doc.is_modified());
        let product = doc.drawing.as_mut().unwrap();
        let paper = product.drawing.active_sheet();
        assert!(product.drawing.view_count(paper).unwrap() >= 2);
        assert!(product.drawing.dimension_count(paper).unwrap() >= 2);
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("Detail.f2d");
        app.save_as(id, &file, "").unwrap();
        let doc = app.documents.active_mut().unwrap();
        assert!(!doc.is_modified());
        doc.drawing
            .as_mut()
            .unwrap()
            .edit("Rename sheet", |d| d.set_sheet_name(paper, "Side"))
            .unwrap();
        assert!(doc.is_modified());
        assert!(doc.undo().unwrap());
        assert!(!doc.is_modified());
        assert!(doc.redo().unwrap());
        assert!(doc.is_modified());
        app.documents.save(id, "").unwrap();
        assert!(!app.documents.active().unwrap().is_modified());
        assert_eq!(app.open(&file).unwrap(), id);
        let mut second = Application::start(None);
        second.open(&file).unwrap();
        let d = second.documents.active().unwrap();
        assert!(d.is_saved() && !d.is_modified());
        assert_eq!(d.path(), Some(file.as_path()));
        let sheet = d.drawing().unwrap();
        assert_eq!(sheet.sheet(paper).unwrap().name(), "Side");
        assert!(sheet.view_count(paper).unwrap() >= 2);
        assert!(sheet.stored_model().is_some());
        let backup = crate::recovery::RecoveryEntry {
            file: file.clone(),
            name: "Detail".into(),
            original: None,
            saved: std::time::SystemTime::now(),
        };
        let recovered = second.recover(&backup).unwrap();
        let tab = second.documents.get(recovered).unwrap();
        assert!(tab.recovered && tab.is_modified() && !tab.is_saved());
        assert_eq!(tab.drawing().unwrap().sheet(paper).unwrap().name(), "Side");
    }

    #[test]
    fn refresh_projects_source_changes_and_history_restores_the_old_snapshot() {
        let mut app = Application::start(None);
        let source = app.documents.active_id().unwrap();
        app.documents
            .active_mut()
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["20 mm", "15 mm", "10 mm"],
                3,
            )
            .unwrap();
        app.drawing_from_design().unwrap();
        let first = app
            .documents
            .active()
            .unwrap()
            .drawing()
            .unwrap()
            .active_sheet();
        let picture = |a: &Application| {
            a.documents
                .active()
                .unwrap()
                .drawing()
                .unwrap()
                .render_sheet(first)
                .unwrap()
        };
        let original = picture(&app);
        app.documents
            .get_mut(source)
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["50 mm", "42 mm", "10 mm"],
                3,
            )
            .unwrap();
        app.update_drawing().unwrap();
        assert_ne!(picture(&app), original);
        assert!(app.undo().unwrap());
        assert_eq!(picture(&app), original);
    }
}
