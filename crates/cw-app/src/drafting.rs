//! Local drawing documents and their placed source geometry.
use crate::{
    app::Application,
    documents::{DocId, OpenDocument},
    error::{AppError, AppResult},
};
use cw_drawing::{
    creation::DrawingManager,
    datafile::DataFile,
    drawing::{Drawing, ModelSourceKey},
    error::DrawingResult,
    model::{ModelBody, ModelComponent, ModelRef, PresentationPose, StaticModel},
};
use cw_math::Matrix4;
use std::path::{Path, PathBuf};

impl From<cw_drawing::error::DrawingError> for AppError {
    fn from(error: cw_drawing::error::DrawingError) -> Self {
        Self::failed(error.message())
    }
}

fn capture(
    doc: &OpenDocument,
    board: &cw_render::animation::Storyboard,
) -> AppResult<Vec<PresentationPose>> {
    let design = doc.design();
    let view = crate::animation::DesignView::of(design, &crate::bodies::BodyMeshes::default());
    let now = board.playhead();
    Ok(design
        .component_all_occurrences(design.root_component_key())?
        .into_iter()
        .map(|path| {
            let key = cw_render::host::OccurrencePath(path.indices().to_vec());
            PresentationPose {
                offset: board.animation_transform(&key, now).as_array(),
                visible: board.visibility_at(&view, &key, now),
                path: key.0,
            }
        })
        .collect())
}

fn snapshot(doc: &OpenDocument, frame: &[PresentationPose]) -> AppResult<ModelRef> {
    if doc.drawing.is_some() {
        return Err(AppError::bad_call("select a source design"));
    }
    let design = doc.design();
    let root = design.root_component_key();
    // Drawings outlive the process. The in-memory geometry cache revision
    // can repeat in a later session and changes on an unchanged replay.
    let mut digest = blake3::Hasher::new();
    serde_json::to_writer(&mut digest, &(design.seed(), design.history()))
        .map_err(|e| AppError::failed(e.to_string()))?;
    let revision = u64::from_le_bytes(digest.finalize().as_bytes()[..8].try_into().unwrap());
    let mut model = StaticModel::new(doc.name()).with_revision(revision);
    let poses: std::collections::HashMap<_, _> =
        frame.iter().map(|p| (p.path.as_slice(), p)).collect();
    let mut placed = vec![(root, Matrix4::IDENTITY, true)];
    let mut rows: Vec<ModelComponent> = Vec::new();
    for path in design.component_all_occurrences(root)? {
        let component = design.occurrence_component(&path)?;
        let transform = Matrix4::from_array(&design.occurrence_transform2(&path)?)
            .map_err(|_| AppError::failed("invalid occurrence placement"))?;
        let (transform, visible) = if let Some(entry) = poses.get(path.indices()) {
            let delta = Matrix4::from_array(&entry.offset)
                .map_err(|_| AppError::failed("invalid storyboard transform"))?;
            (delta * transform, entry.visible)
        } else {
            (transform, design.occurrence_is_visible(&path)?)
        };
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
                part_number: design.component_part_number(component)?,
                description: design.component_description(component)?,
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
    // shaded views show each body as the canvas does: its own appearance, else the root
    // component's appearance or material
    let root_color = {
        let material = design.component_material(root).unwrap_or_default();
        let appearance = design
            .appearance(&cw_design::assets::AppearanceOwner::Root)
            .ok()
            .flatten();
        crate::materials::libraries().body_color(&material, appearance.as_deref())
    };
    let overrides: std::collections::BTreeMap<_, _> = design
        .solid_body_appearances()
        .into_iter()
        .filter_map(|(i, name)| Some((i, crate::materials::recipe_color(name)?.0)))
        .collect();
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
            .map(|b| design.body_shown_in_component(b))
            .transpose()?
            .unwrap_or(true);
        for &(id, placement, shown) in &placed {
            if id != owner {
                continue;
            }
            let mut source = ModelBody::new(&name, &component, body.clone());
            source.transform = placement;
            source.visible = visible && shown;
            source.color = overrides.get(&i).copied().or(root_color);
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

// Only open document paths reach the filesystem. A drawing stores a
// fingerprint for the complete path and opaque relative components.
fn location(path: &Path, id: &str) -> Vec<String> {
    let absolute = path
        .canonicalize()
        .or_else(|_| std::path::absolute(path))
        .unwrap_or_else(|_| path.to_owned());
    let mut seed = blake3::Hasher::new();
    seed.update(id.as_bytes());
    absolute
        .iter()
        .map(|part| {
            seed.clone()
                .update(part.as_encoded_bytes())
                .finalize()
                .to_hex()
                .to_string()
        })
        .collect()
}

fn path_fingerprint(parts: &[String]) -> String {
    blake3::hash(parts.concat().as_bytes()).to_hex().to_string()
}

fn sheet_folder(sheet: &Path, id: &str) -> Option<Vec<String>> {
    sheet.parent().map(|dir| {
        location(
            if dir.as_os_str().is_empty() {
                Path::new(".")
            } else {
                dir
            },
            id,
        )
    })
}

fn relative_path(source: &[String], sheet: &Path, id: &str) -> Option<(usize, Vec<String>)> {
    let folder = sheet_folder(sheet, id)?;
    let common = source
        .iter()
        .zip(&folder)
        .take_while(|(a, b)| a == b)
        .count();
    Some((folder.len() - common, source[common..].to_vec()))
}

pub(super) fn source_key(doc: &OpenDocument, sheet: Option<&Path>) -> ModelSourceKey {
    let id = doc.creation_id();
    let design = doc.path().map(|p| location(p, id));
    ModelSourceKey {
        creation_id: id.to_owned(),
        design: design.as_deref().map(path_fingerprint),
        relative: sheet.and_then(|p| relative_path(design.as_deref()?, p, id)),
        pending_location: if sheet.is_none() { design } else { None },
    }
}

fn project_location(key: &ModelSourceKey, sheet: Option<&Path>) -> Option<Vec<String>> {
    let (up, tail) = key.relative.as_ref()?;
    let mut target = sheet_folder(sheet?, &key.creation_id)?;
    target.truncate(target.len().checked_sub(*up)?);
    target.extend_from_slice(tail);
    Some(target)
}

fn resolve_source(
    drawing: &Drawing,
    sheet: Option<&Path>,
    docs: &crate::documents::Documents,
) -> Option<DocId> {
    let key = drawing.model_source_key();
    let local = key.and_then(|k| project_location(k, sheet));
    let mut best = None;
    let mut rank = 0;
    for doc in docs
        .iter()
        .filter(|d| d.drawing.is_none() && d.electronics.is_none())
    {
        let priority = if let Some(k) = key {
            if k.creation_id.is_empty() || k.creation_id != doc.creation_id() {
                continue;
            }
            if let Some(saved) = &k.design {
                let Some(current) = doc.path().map(|path| location(path, doc.creation_id())) else {
                    continue;
                };
                if local.as_ref() == Some(&current) {
                    2
                } else if *saved == path_fingerprint(&current) {
                    1
                } else {
                    continue;
                }
            } else {
                1
            }
        } else {
            // Legacy files only have a display name. Exclude unsaved tabs
            // and accept only an unambiguous, non-default name.
            if !doc.is_saved()
                || doc.name() == crate::documents::DEFAULT_DOCUMENT_NAME
                || doc.name() != drawing.stored_model()?.0
            {
                continue;
            }
            1
        };
        if priority > rank {
            rank = priority;
            best = Some(doc.id());
        } else if priority == rank {
            best = None;
        }
    }
    best
}

pub(super) struct Product {
    pub paper: crate::paper::Paper,
    pub drawing: Drawing,
    pub source: Option<DocId>,
    pub path: Option<PathBuf>,
    /// Whether the document is a drawing template: read from the file it was opened from
    /// (an unsaved template keeps it) and set again by each Save As.
    pub template: bool,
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
            template: path.as_deref().is_some_and(template),
            path,
            paper: crate::paper::Paper::default(),
            serial: 0,
            revision: 0,
            undo: Vec::new(),
            redo: Vec::new(),
        }
    }
    pub(super) fn linked_source(&self, docs: &crate::documents::Documents) -> Option<DocId> {
        self.source
            .filter(|id| docs.get(*id).is_some())
            .or_else(|| {
                self.drawing.model_source_key()?;
                resolve_source(&self.drawing, self.path.as_deref(), docs)
            })
    }
    pub(super) fn save_link(
        &self,
        docs: &crate::documents::Documents,
        path: &Path,
    ) -> Option<(ModelSourceKey, String)> {
        let mut key = self.drawing.model_source_key()?.clone();
        let local = project_location(&key, self.path.as_deref()).or(key.pending_location.take());
        if let Some(source) = self.linked_source(docs).and_then(|id| docs.get(id)) {
            let actual = source_key(source, Some(path));
            // An open original is a useful fallback for a moved sheet. Its
            // presence alone must not permanently retarget a project copy.
            if self.source == Some(source.id())
                || local
                    .as_deref()
                    .is_none_or(|p| actual.design == Some(path_fingerprint(p)))
            {
                return Some((actual, source.name().to_owned()));
            }
        }
        // Rebase the candidate, never overwrite the confirmed absolute
        // location with a guess made while the model was closed.
        key.relative = local
            .as_deref()
            .and_then(|parts| relative_path(parts, path, &key.creation_id));
        Some((key, self.drawing.model_source_name()?.to_owned()))
    }
    /// Binds the drawing, its undo steps and an open view edit's snapshot to a design that
    /// none of them holds yet.
    pub(super) fn bind(&mut self, model: &ModelRef) {
        let drawings = std::iter::once(&mut self.drawing)
            .chain(
                self.undo
                    .iter_mut()
                    .chain(&mut self.redo)
                    .map(|s| &mut s.drawing),
            )
            .chain(self.paper.edit.as_mut().map(|e| &mut e.before));
        for d in drawings {
            if d.model_reference().is_none() {
                d.rebind_model_reference(model.clone());
            }
        }
        // binding can restore views' shaded images without a new revision, so the sheet
        // picture is drawn again
        self.paper.redraw();
    }
    pub(super) fn source_saved_as(&mut self, key: &ModelSourceKey, name: &str) {
        self.drawing.set_model_source(key, name);
        // Undo restores projected geometry but never the previous file name.
        for step in self.undo.iter_mut().chain(&mut self.redo) {
            step.drawing.set_model_source(key, name);
        }
        // nor does ending a view edit open meanwhile, kept or cancelled
        if let Some(edit) = self.paper.edit.as_mut() {
            edit.before.set_model_source(key, name);
        }
        self.saved = None;
    }
    pub fn modified(&self) -> bool {
        Some(self.revision) != self.saved
    }
    pub fn label(&self, undo: bool) -> Option<String> {
        (if undo { &self.undo } else { &self.redo })
            .last()
            .map(|s| s.name.clone())
    }
    /// The number of steps Undo can take.
    #[cfg(test)]
    pub(super) fn undo_depth(&self) -> usize {
        self.undo.len()
    }
    pub fn history(&mut self, undo: bool) -> bool {
        // Undo and Redo end a view edit in progress, discarding it.
        self.cancel_view_edit();
        let (from, to) = if undo {
            (&mut self.undo, &mut self.redo)
        } else {
            (&mut self.redo, &mut self.undo)
        };
        let Some(mut step) = from.pop() else {
            return false;
        };
        let sheet = self.drawing.active_sheet();
        std::mem::swap(&mut self.drawing, &mut step.drawing);
        std::mem::swap(&mut self.revision, &mut step.revision);
        self.paper.after_history(&self.drawing, sheet);
        to.push(step);
        true
    }
    /// Records a change already made to the drawing as one undo step, `before` being the
    /// drawing as it was.
    pub(super) fn record_step(&mut self, label: &str, before: Drawing) {
        self.undo.push(Step {
            name: label.to_owned(),
            revision: self.revision,
            drawing: before,
        });
        self.redo.clear();
        self.serial += 1;
        self.revision = self.serial;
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
    pub fn save(
        &mut self,
        path: &Path,
        new: bool,
        link: Option<(ModelSourceKey, String)>,
    ) -> AppResult<()> {
        // Saving ends a view edit in progress, discarding it.
        self.cancel_view_edit();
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
        if let Some((key, name)) = &link {
            next.set_model_source(key, name);
        }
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
        if let Some((key, name)) = link {
            self.source_saved_as(&key, &name);
        }
        self.saved = Some(self.revision);
        self.template = template(path);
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
        // another command ends a view edit in progress, discarding it, before it reads
        // the drawing
        if let Some(p) = self
            .documents
            .active_mut()
            .and_then(|d| d.drawing.as_deref_mut())
        {
            p.cancel_view_edit();
        }
        // a reopened drawing is bound to its open design even when the design is unchanged
        self.bind_open_sources();
        let product = self
            .documents
            .active()
            .and_then(|tab| tab.drawing.as_deref())
            .ok_or_else(|| AppError::bad_call("open a drawing first"))?;
        let source = product
            .source
            .filter(|id| self.documents.get(*id).is_some())
            .or_else(|| resolve_source(&product.drawing, product.path.as_deref(), &self.documents))
            .ok_or_else(|| AppError::bad_call("open the source design first"))?;
        let doc = self.documents.get(source).expect("open source");
        let key = source_key(doc, product.path.as_deref());
        let name = doc.name().to_owned();
        let model = snapshot(doc, product.drawing.presentation())?;
        let target = self
            .documents
            .active_mut()
            .and_then(|d| d.drawing.as_mut())
            .ok_or_else(|| AppError::bad_call("open the drawing first"))?;
        target.edit("Get latest", |drawing| {
            drawing.rebind_model_reference(model);
            drawing.set_model_source(&key, &name);
            drawing.update_all_references()
        })?;
        target.source = Some(source);
        Ok(())
    }

    /// Binds every open drawing that holds no design (one reopened from its file) to its
    /// source design when that design is open at the revision the drawing shows. A design
    /// changed since stays unbound until Get Latest reads it, so no edit draws one view
    /// from a newer design than the rest. Undo steps and an open view edit hold the same
    /// binding.
    pub(super) fn bind_open_sources(&mut self) {
        let unbound: Vec<DocId> = self
            .documents
            .iter()
            .filter(|d| {
                d.drawing
                    .as_ref()
                    .is_some_and(|p| p.drawing.model_reference().is_none())
            })
            .map(OpenDocument::id)
            .collect();
        for id in unbound {
            let Some(p) = self.documents.get(id).and_then(|d| d.drawing.as_deref()) else {
                continue;
            };
            let Some(source) = p
                .source
                .filter(|s| self.documents.get(*s).is_some())
                .or_else(|| resolve_source(&p.drawing, p.path.as_deref(), &self.documents))
            else {
                continue;
            };
            let Some(Ok(model)) = self
                .documents
                .get(source)
                .map(|doc| snapshot(doc, p.drawing.presentation()))
            else {
                continue;
            };
            // only the design revision the drawing shows: a changed design waits for Get
            // Latest, which the reference application requires before the views change
            if p.drawing
                .stored_model()
                .is_none_or(|(_, _, revision)| *revision != model.revision())
            {
                continue;
            }
            // only the views' design: the link itself is confirmed by Get Latest, so a
            // moved copy's saved link is not retargeted to whichever design is open
            if let Some(p) = self.documents.get_mut(id).and_then(|d| d.drawing.as_mut()) {
                p.bind(&model);
            }
        }
    }

    /// Before a base or perspective view is placed on the active drawing: when its design is
    /// open and has changed since the drawing read it, asks whether to Get Latest. OK runs
    /// Get Latest and the placement goes ahead; Cancel (or a Get Latest that fails) stops
    /// it. Returns whether to place the view.
    ///
    /// # Errors
    /// Get Latest's error after OK.
    pub fn prepare_view_placement(
        &mut self,
        prompter: &mut dyn crate::documents::Prompter,
    ) -> AppResult<bool> {
        // a drawing reopened while its design was changed becomes bound once the design
        // is back at the revision the drawing shows
        self.bind_open_sources();
        if !self.placement_design_changed() {
            return Ok(true);
        }
        if !prompter.get_latest_for_view_placement() {
            return Ok(false);
        }
        self.update_drawing()?;
        Ok(true)
    }

    /// A sheet click of the base or perspective view command on the active drawing: when
    /// the design has changed since the drawing read it (also since the command started),
    /// asks whether to Get Latest first; Cancel places nothing and the command stays.
    /// Returns whether a view was placed.
    ///
    /// # Errors
    /// Get Latest's or the placement's error.
    pub fn place_view_at(
        &mut self,
        at: cw_math::Point2,
        prompter: &mut dyn crate::documents::Prompter,
    ) -> AppResult<bool> {
        // a scale field that holds no scale places nothing, before any question
        if self
            .documents
            .active()
            .and_then(|d| d.drawing.as_deref())
            .is_none_or(|p| !p.placement_ready())
        {
            return Ok(false);
        }
        if !self.prepare_view_placement(prompter)? {
            return Ok(false);
        }
        let Some(p) = self
            .documents
            .active_mut()
            .and_then(|d| d.drawing.as_deref_mut())
        else {
            return Ok(false);
        };
        p.place(at)?;
        Ok(true)
    }

    /// Whether the active drawing's design is open at another revision than the one its
    /// views show.
    fn placement_design_changed(&self) -> bool {
        let Some(p) = self.documents.active().and_then(|d| d.drawing.as_deref()) else {
            return false;
        };
        let shown = p
            .drawing
            .model_reference()
            .map(cw_drawing::drawing::ModelReference::revision)
            .or_else(|| p.drawing.stored_model().map(|(_, _, r)| *r));
        let Some(source) = p
            .source
            .filter(|s| self.documents.get(*s).is_some())
            .or_else(|| resolve_source(&p.drawing, p.path.as_deref(), &self.documents))
        else {
            return false;
        };
        let Some(doc) = self.documents.get(source) else {
            return false;
        };
        let Some(shown) = shown else {
            return false;
        };
        // a design that no longer yields a model (its bodies undone or hidden) differs from
        // the one the views show
        snapshot(doc, p.drawing.presentation()).map_or(true, |model| shown != model.revision())
    }

    /// Create a drawing of the active design at the current timeline position.
    ///
    /// # Errors
    /// No model, invalid geometry or failed projection.
    pub fn drawing_from_design(&mut self) -> AppResult<DocId> {
        self.present_design(None)
    }

    pub(super) fn present_design(
        &mut self,
        story: Option<&cw_render::animation::Storyboard>,
    ) -> AppResult<DocId> {
        let doc = self
            .documents
            .active()
            .ok_or_else(|| AppError::bad_call("open a design first"))?;
        let id = doc.id();
        let frame = story
            .map(|s| capture(doc, s))
            .transpose()?
            .unwrap_or_default();
        let model = snapshot(doc, &frame)?;
        let name = format!("{} Drawing", doc.name());
        let manager = DrawingManager::get();
        let data = DataFile::new(format!("{}.f3d", doc.name()));
        let input = manager.create_drawing_input(Some(&data), 0)?;
        let mut drawing = manager
            .create_drawing(Some(&input), &|_: &DataFile| Some(model.clone()))?
            .drawing;
        drawing.set_model_source(&source_key(doc, None), doc.name());
        drawing.set_presentation(frame);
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
    fn a_recovered_template_is_a_template() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("format.f2t");
        let mut app = Application::start(None);
        add_box(&mut app, "20 mm");
        let sheet = app.drawing_from_design().unwrap();
        app.documents
            .get(sheet)
            .unwrap()
            .drawing()
            .unwrap()
            .clone()
            .save(&file)
            .unwrap();
        let backup = crate::recovery::RecoveryEntry {
            file,
            name: "Format".into(),
            original: None,
            saved: std::time::SystemTime::now(),
        };
        let recovered = app.recover(&backup).unwrap();
        assert!(app.documents.get(recovered).unwrap().is_drawing_template());
        assert!(!app.documents.get(sheet).unwrap().is_drawing_template());
    }

    #[test]
    fn presentation_tracks_the_exploded_occurrence_independently_of_the_playhead() {
        use cw_design::types::translation;
        use cw_render::{animation::AnimationManager, host::OccurrencePath};
        let mut app = Application::start(None);
        let doc = app.documents.active_mut().unwrap();
        let design = doc.design_mut();
        let root = design.root_component_key();
        let occurrence = design
            .add_new_component(root, translation(3., 2., 0.))
            .unwrap();
        design.activate_occurrence(occurrence).unwrap();
        design
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["37 mm", "15 mm", "9 mm"],
                3,
            )
            .unwrap();
        design.activate_root_component().unwrap();
        let placed = design.component_all_occurrences(root).unwrap();
        let path = OccurrencePath(placed[0].indices().to_vec());
        let mut manager = AnimationManager::new();
        let id = manager.active_storyboard().id().to_owned();
        let view = crate::animation::DesignView::of(design, &crate::bodies::BodyMeshes::default());
        manager
            .move_component(
                &id,
                &view,
                Some(&path),
                cw_math::Vector3::new(8., 0., 0.),
                0.,
                2.,
                false,
            )
            .unwrap();
        manager.set_playhead(&id, 1.).unwrap();
        let story = manager.active_storyboard();
        let expected = story.transform_at(&view, &path, story.playhead());
        app.present_design(Some(story)).unwrap();
        manager.set_playhead(&id, 0.).unwrap();
        let sheet = app.documents.active().unwrap().drawing().unwrap();
        assert_eq!(
            sheet.model_reference().unwrap().model.bodies(None)[0].transform,
            expected
        );
        let bytes = sheet
            .to_bytes(cw_drawing::persistence::FileKind::Drawing)
            .unwrap();
        let restored = Drawing::from_bytes(&bytes).unwrap().0;
        assert_eq!(restored.presentation(), sheet.presentation());
        assert_ne!(
            expected,
            manager.active_storyboard().transform_at(&view, &path, 0.)
        );
    }

    fn add_box(app: &mut Application, width: &str) {
        app.documents
            .active_mut()
            .unwrap()
            .design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &[width, "15 mm", "10 mm"],
                3,
            )
            .unwrap();
    }

    #[test]
    fn get_latest_follows_a_reopened_source_and_rejects_a_different_copy() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("Bracket.c3d");
        let copy = dir.path().join("copy.c3d");
        let mut app = Application::start(None);
        let source = app.documents.active_id().unwrap();
        add_box(&mut app, "20 mm");
        app.save_as(source, &path, "").unwrap();
        let drawing = app.drawing_from_design().unwrap();
        app.close(source, &mut crate::shell::DesktopPrompter)
            .unwrap();
        std::fs::copy(&path, &copy).unwrap();
        app.open(&copy).unwrap();
        add_box(&mut app, "60 mm");
        app.documents.activate(drawing).unwrap();
        assert!(app.update_drawing().is_err());
        assert!(
            app.documents
                .active()
                .unwrap()
                .drawing
                .as_ref()
                .unwrap()
                .undo
                .is_empty()
        );
        let reopened = app.open(&path).unwrap();
        assert_ne!(source, reopened);
        app.documents.activate(drawing).unwrap();
        let error = app.update_drawing().unwrap_err();
        assert!(error.message().contains("already shows the current design"));
        app.documents.activate(reopened).unwrap();
        add_box(&mut app, "40 mm");
        app.documents.activate(drawing).unwrap();
        app.update_drawing().unwrap();
        let product = app.documents.active().unwrap().drawing.as_ref().unwrap();
        assert_eq!(product.source, Some(reopened));
        assert_eq!(
            product
                .drawing
                .model_reference()
                .unwrap()
                .model
                .bodies(None)
                .len(),
            2
        );
    }

    #[test]
    fn saving_a_moved_drawing_keeps_absolute_and_project_locations_independent() {
        let tmp = tempfile::tempdir().unwrap();
        let project = tmp.path().join("Project");
        let moved = tmp.path().join("Moved");
        std::fs::create_dir_all(&project).unwrap();
        std::fs::create_dir_all(&moved).unwrap();
        let model = project.join("Base.c3d");
        let sheet = project.join("Detail.f2d");
        let dest = moved.join("Detail.f2d");
        let mut app = Application::start(None);
        let source = app.documents.active_id().unwrap();
        add_box(&mut app, "20 mm");
        app.save_as(source, &model, "").unwrap();
        let id = app.drawing_from_design().unwrap();
        app.save_as(id, &sheet, "").unwrap();
        drop(app);

        for original_open in [false, true] {
            std::fs::copy(&sheet, &dest).unwrap();
            let mut app = Application::start(None);
            if original_open {
                app.open(&model).unwrap();
            }
            let id = app.open(&dest).unwrap();
            let p = app
                .documents
                .active_mut()
                .unwrap()
                .drawing
                .as_mut()
                .unwrap();
            p.edit("Rename sheet", |d| {
                d.set_sheet_name(d.active_sheet(), "Side")
            })
            .unwrap();
            app.documents.save(id, "").unwrap();
            drop(app);

            let mut app = Application::start(None);
            let original = app.open(&model).unwrap();
            add_box(&mut app, "30 mm");
            let expected = if original_open {
                let local = moved.join("Base.c3d");
                std::fs::copy(&model, &local).unwrap();
                let id = app.open(&local).unwrap();
                add_box(&mut app, "40 mm");
                id
            } else {
                original
            };
            app.open(&dest).unwrap();
            app.update_drawing().unwrap();
            assert_eq!(
                app.documents
                    .active()
                    .unwrap()
                    .drawing
                    .as_ref()
                    .unwrap()
                    .source,
                Some(expected)
            );
        }
    }

    #[test]
    fn copied_drawing_prefers_the_local_model_and_rebases_closed_links() {
        let tmp = tempfile::tempdir().unwrap();
        let project = tmp.path().join("Project");
        let copy = tmp.path().join("Copy");
        let moved = tmp.path().join("Moved");
        std::fs::create_dir_all(&project).unwrap();
        std::fs::create_dir_all(copy.join("Sheets")).unwrap();
        let model = project.join("Base.c3d");
        let sheet = project.join("Detail.f2d");
        let mut app = Application::start(None);
        let source = app.documents.active_id().unwrap();
        add_box(&mut app, "20 mm");
        app.save_as(source, &model, "").unwrap();
        let id = app.drawing_from_design().unwrap();
        app.save_as(id, &sheet, "").unwrap();
        drop(app);
        for file in ["Base.c3d", "Detail.f2d"] {
            std::fs::copy(project.join(file), copy.join(file)).unwrap();
        }
        let mut app = Application::start(None);
        app.open(&model).unwrap();
        let local = app.open(&copy.join("Base.c3d")).unwrap();
        add_box(&mut app, "50 mm");
        app.open(&copy.join("Detail.f2d")).unwrap();
        app.update_drawing().unwrap();
        assert_eq!(
            app.documents
                .active()
                .unwrap()
                .drawing
                .as_ref()
                .unwrap()
                .source,
            Some(local)
        );
        drop(app);

        let mut app = Application::start(None);
        let sheet = app.open(&copy.join("Detail.f2d")).unwrap();
        app.save_as(sheet, &copy.join("Sheets/Detail.f2d"), "")
            .unwrap();
        drop(app);
        std::fs::copy(copy.join("Base.c3d"), copy.join("Sheets/Base.c3d")).unwrap();
        std::fs::rename(&copy, &moved).unwrap();
        let mut app = Application::start(None);
        app.open(&moved.join("Sheets/Base.c3d")).unwrap();
        add_box(&mut app, "60 mm");
        let sheet = app.open(&moved.join("Sheets/Detail.f2d")).unwrap();
        assert!(app.update_drawing().is_err());
        let local = app.open(&moved.join("Base.c3d")).unwrap();
        add_box(&mut app, "40 mm");
        app.documents.activate(sheet).unwrap();
        app.update_drawing().unwrap();
        assert_eq!(
            app.documents
                .active()
                .unwrap()
                .drawing
                .as_ref()
                .unwrap()
                .source,
            Some(local)
        );
    }

    #[test]
    fn drawing_opened_before_its_design_follows_save_as_and_a_project_move() {
        let temp = tempfile::tempdir().unwrap();
        let project = temp.path().join("Project");
        let moved = temp.path().join("Moved");
        std::fs::create_dir_all(project.join("Models")).unwrap();
        let path = project.join("Models/Base.c3d");
        let sheet = project.join("Detail.f2d");
        let revised = project.join("Models/Bracket.c3d");
        let mut app = Application::start(None);
        let source = app.documents.active_id().unwrap();
        add_box(&mut app, "20 mm");
        app.save_as(source, &path, "").unwrap();
        let id = app.drawing_from_design().unwrap();
        app.save_as(id, &sheet, "").unwrap();
        drop(app);

        let mut app = Application::start(None);
        let id = app.open(&sheet).unwrap();
        let source = app.open(&path).unwrap();
        app.documents.activate(id).unwrap();
        assert!(
            app.update_drawing()
                .unwrap_err()
                .message()
                .contains("already shows")
        );
        assert!(!app.documents.active().unwrap().is_modified());
        app.save_as(source, &revised, "").unwrap();
        assert!(app.documents.get(id).unwrap().is_modified());
        app.documents.save(id, "").unwrap();
        drop(app);
        std::fs::rename(&project, &moved).unwrap();

        let mut app = Application::start(None);
        let drawing = app.open(&moved.join("Detail.f2d")).unwrap();
        let stored = app.documents.active().unwrap().drawing().unwrap();
        assert_eq!(stored.stored_model().unwrap().0, "Bracket");
        app.open(&moved.join("Models/Base.c3d")).unwrap();
        add_box(&mut app, "80 mm");
        app.documents.activate(drawing).unwrap();
        assert!(app.update_drawing().is_err());
        let source = app.open(&moved.join("Models/Bracket.c3d")).unwrap();
        add_box(&mut app, "30 mm");
        app.documents.activate(drawing).unwrap();
        app.update_drawing().unwrap();
        assert_eq!(
            app.documents
                .active()
                .unwrap()
                .drawing
                .as_ref()
                .unwrap()
                .source,
            Some(source)
        );
    }

    #[test]
    fn updating_a_legacy_drawing_upgrades_its_name_only_reference() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("Plate.c3d");
        let sheet = dir.path().join("Detail.f2d");
        let mut app = Application::start(None);
        let source = app.documents.active_id().unwrap();
        add_box(&mut app, "20 mm");
        app.save_as(source, &path, "").unwrap();
        app.drawing_from_design().unwrap();
        let mut legacy = app.documents.active().unwrap().drawing().unwrap().clone();
        let model = legacy.model_reference().unwrap().model.clone();
        legacy.set_model_reference(model, None);
        legacy.save(&sheet).unwrap();
        drop(app);
        let mut app = Application::start(None);
        let model = app.open(&path).unwrap();
        add_box(&mut app, "40 mm");
        let id = app.open(&sheet).unwrap();
        assert!(
            app.documents
                .active()
                .unwrap()
                .drawing()
                .unwrap()
                .model_source_key()
                .is_none()
        );
        app.update_drawing().unwrap();
        app.documents.save(id, "").unwrap();
        let (saved, _) = Drawing::open(&sheet).unwrap();
        assert_eq!(
            saved.model_source_key().unwrap().creation_id,
            app.documents.get(model).unwrap().creation_id()
        );
    }

    #[test]
    fn saved_drawing_tracks_a_renamed_source_instead_of_an_unrelated_untitled_design() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("Bracket.c3d");
        let sheet = dir.path().join("Detail.f2d");
        let mut app = Application::start(None);
        let source = app.documents.active_id().unwrap();
        add_box(&mut app, "20 mm");
        let drawing = app.drawing_from_design().unwrap();
        app.save_as(source, &path, "").unwrap();
        app.close(source, &mut crate::shell::DesktopPrompter)
            .unwrap();
        app.save_as(drawing, &sheet, "").unwrap();
        drop(app);
        let moved = dir.path().join("Moved");
        std::fs::create_dir(&moved).unwrap();
        std::fs::rename(path, moved.join("Bracket.c3d")).unwrap();
        std::fs::rename(sheet, moved.join("Detail.f2d")).unwrap();
        let path = moved.join("Bracket.c3d");
        let sheet = moved.join("Detail.f2d");

        let mut app = Application::start(None);
        add_box(&mut app, "80 mm");
        let drawing = app.open(&sheet).unwrap();
        assert_eq!(
            app.documents
                .active()
                .unwrap()
                .drawing()
                .unwrap()
                .stored_model()
                .unwrap()
                .0,
            "Bracket"
        );
        assert!(app.update_drawing().is_err());
        assert!(!app.documents.active().unwrap().is_modified());
        let source = app.open(&path).unwrap();
        add_box(&mut app, "30 mm");
        app.documents.activate(drawing).unwrap();
        app.update_drawing().unwrap();
        let product = app.documents.active().unwrap().drawing.as_ref().unwrap();
        assert_eq!(product.source, Some(source));
        assert_eq!(
            product.drawing.model_reference().unwrap().model.name(),
            "Bracket"
        );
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
