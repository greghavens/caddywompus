//! Open documents: creation, local open and save, close with the save prompt, activation,
//! and the undo history of command steps (core-app-ui.md §5.2, §5.4, §10A).
//!
//! A new design is named "Untitled" (every new document has that name; there is no number
//! suffix); a saved or opened document takes its file name without the extension. A name can
//! be set only while the document was never saved.
//!
//! Files: `.c3d` is the native format (every save appends a version); `.f3d` is imported into
//! a new, unsaved, modified document and written by export.
//!
//! Notices follow the reference order. Adding a document: Created, then the activation
//! switch. Opening a file: Opening twice (no document yet), the activation switch, Opened.
//! Closing: Closing, the switch to the next document, Closed. The activation switch is
//! Deactivating, Deactivated, Activating, Activated, Deactivated, Activated.
//!
//! Undo: everything a command commits is one step; an edit made outside a command is a step
//! of its own. Undo takes the latest step, redo the latest undone one; new work clears redo.

use std::path::{Path, PathBuf};

use cw_cam::{
    document::{CamDocument, Manufacturing},
    model::InMemoryModel,
};
use cw_design::export::place::{Allowed, Consent, PlaceError, place};
use cw_design::{Design, Document};

use crate::camera::{Camera, SceneOrientation};
use crate::commands::CommandHost;
use crate::error::{AppError, AppResult, ErrorCode, api};
use crate::selection::Selections;

/// The name of every new, never-saved document.
pub const DEFAULT_DOCUMENT_NAME: &str = "Untitled";

/// The workspace a design opens in when nothing else applies.
pub const DEFAULT_WORKSPACE: &str = "FusionSolidEnvironment";

/// The render workspace, the only one a design remembers.
pub const RENDER_WORKSPACE: &str = "FusionRenderEnvironment";

/// A handle on an open document, stable while it is open.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct DocId(pub u64);

/// A document notice, in firing order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum DocumentNotice {
    /// `documentOpening` (no document yet): the file.
    Opening(PathBuf),
    /// `documentOpened`.
    Opened(DocId),
    /// `documentCreated`.
    Created(DocId),
    /// `documentClosing`.
    Closing(DocId),
    /// `documentClosed`.
    Closed(DocId),
    /// `documentSaving`.
    Saving(DocId),
    /// `documentSaved`.
    Saved(DocId),
    /// `documentActivating`.
    Activating(DocId),
    /// `documentActivated`.
    Activated(DocId),
    /// `documentDeactivating`.
    Deactivating(DocId),
    /// `documentDeactivated`.
    Deactivated(DocId),
}

/// The answer to the save prompt of a modified document being closed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SaveChoice {
    /// Save, then close.
    Save,
    /// Discard the changes and close.
    DontSave,
    /// Keep the document open.
    Cancel,
}

/// The user's answers during a close or save.
pub trait Prompter {
    /// The save prompt for a modified document.
    fn save_changes(&mut self, name: &str) -> SaveChoice;
    /// The file for a first save; `None` when the dialog is cancelled.
    fn save_path(&mut self, suggested_name: &str) -> Option<PathBuf>;
    /// Destination of an unsaved drawing.
    fn drawing_path(&mut self, name: &str) -> Option<PathBuf> {
        self.save_path(name)
    }
    /// Destination for a local schematic, board or component library.
    fn electronics_path(&mut self, name: &str, extension: &str) -> Option<PathBuf> {
        self.save_path(name).map(|p| p.with_extension(extension))
    }
    /// Asked as a base or perspective view is about to be placed while the drawing's design
    /// has changed since the drawing read it: OK (true) runs Get Latest and places the
    /// view; Cancel places nothing.
    fn get_latest_for_view_placement(&mut self) -> bool {
        false
    }
    /// The save prompt for a modified recovered document (not saving deletes its recovery
    /// copy).
    fn save_recovered_changes(&mut self, name: &str) -> SaveChoice {
        self.save_changes(name)
    }
    /// Asked when a file being opened has a recovered document: true opens the recovered
    /// document instead; false deletes it and opens the file.
    fn open_recovered_instead(&mut self, _name: &str) -> bool {
        false
    }
    /// Asked when a recovered document's file is open: true closes the open document so
    /// the recovered one can open on its file.
    fn close_conflicting_document(&mut self, _name: &str) -> bool {
        false
    }
    /// Asked before recovered documents are deleted.
    fn confirm_delete_recovered(&mut self, _names: &[String]) -> bool {
        true
    }
}

/// One undo step of a command: its label and how many design transactions it spans, with
/// the position in the undoable history it ends at.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Step {
    label: String,
    count: usize,
    end: usize,
}

/// One open document.
pub struct OpenDocument {
    id: DocId,
    /// The design and its file.
    pub doc: Document,
    pub(crate) drawing: Option<Box<crate::drafting::Product>>,
    pub(crate) electronics: Option<Box<crate::electronics::Product>>,
    pub(crate) manufacturing: Manufacturing,
    /// The nest sheet's manufacturing model the Manufacture workspace shows instead of the
    /// design.
    pub(crate) shown_model: Option<crate::manufacturing::sheet_models::Shown>,
    pub(crate) simulation: crate::simulation::Product,
    name: String,
    creation_id: String,
    /// The active workspace of this document.
    pub workspace: String,
    pub(crate) graphics: std::collections::BTreeMap<
        cw_design::types::ComponentKey,
        std::rc::Rc<cw_render::graphics::CustomGraphicsGroups>,
    >,
    /// Scene settings, environments and lights for this design.
    pub render: cw_render::render::RenderManager,
    /// The current camera.
    pub camera: Camera,
    /// The home view.
    pub home: Camera,
    /// The scene orientation.
    pub scene: SceneOrientation,
    /// The active selection.
    pub selection: Selections,
    /// Opened from a recovery backup and not saved since.
    pub recovered: bool,
    /// The file a recovered copy came from, when it could not be reopened there: its
    /// first save writes to that file instead of asking.
    pub recovered_from: Option<std::path::PathBuf>,
    pub(crate) form: Option<crate::modeling::forms::Session>,
    steps: Vec<Step>,
    redo_steps: Vec<Step>,
}

impl std::fmt::Debug for OpenDocument {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("OpenDocument")
            .field("id", &self.id)
            .field("name", &self.name)
            .field("path", &self.path())
            .finish_non_exhaustive()
    }
}

fn file_name(path: &Path) -> String {
    path.file_stem()
        .map_or_else(String::new, |s| s.to_string_lossy().into_owned())
}

impl OpenDocument {
    fn new(id: DocId, doc: Document, scene: SceneOrientation) -> Self {
        let root = doc.design().root_component_key();
        let creation_id = doc.design().component_id(root).unwrap_or_default();
        let name = doc
            .path()
            .map_or_else(|| DEFAULT_DOCUMENT_NAME.to_owned(), file_name);
        let camera = Camera::new_design(&scene, 1.0);
        Self {
            id,
            doc,
            drawing: None,
            electronics: None,
            manufacturing: Manufacturing::default(),
            shown_model: None,
            simulation: crate::simulation::Product::default(),
            name,
            creation_id,
            workspace: DEFAULT_WORKSPACE.to_owned(),
            graphics: Default::default(),
            render: cw_render::render::RenderManager::new(
                &cw_render::render::RenderPreferences::factory(),
                cw_render::render::RenderEnvironments::builtin(),
                scene.up,
            ),
            camera,
            home: camera,
            scene,
            selection: Selections::new(),
            recovered: false,
            recovered_from: None,
            form: None,
            steps: Vec::new(),
            redo_steps: Vec::new(),
        }
    }

    /// The handle.
    #[must_use]
    pub const fn id(&self) -> DocId {
        self.id
    }

    /// The display name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The unique id made when the design was created (kept by copies).
    #[must_use]
    pub fn creation_id(&self) -> &str {
        &self.creation_id
    }

    /// The design.
    #[must_use]
    pub const fn design(&self) -> &Design {
        self.doc.design()
    }

    /// The design, for editing.
    pub const fn design_mut(&mut self) -> &mut Design {
        self.doc.design_mut()
    }

    /// The manufacturing product of this document and the current setup geometry.
    /// Build the placed geometry on first use and refresh it after a design
    /// transaction, including rollback, undo and redo.
    ///
    /// # Errors
    /// A selected component or assembly placement cannot be evaluated.
    pub fn manufacturing(&mut self) -> cw_design::DesignResult<(&mut CamDocument, &InMemoryModel)> {
        self.manufacturing.resolve(&self.doc)
    }

    pub(crate) fn manufacturing_data(&self) -> AppResult<Option<std::borrow::Cow<'_, [u8]>>> {
        self.manufacturing
            .data(&self.doc)
            .map_err(|e| AppError::internal(e.message))
    }

    pub(crate) fn finish_form(&mut self) -> Result<(), String> {
        if let Some(form) = self.form.take() {
            let mark = self.mark();
            if let Err(e) = form.finish(self.design_mut()) {
                self.form = Some(form);
                return Err(e);
            }
            self.commit_since(mark, &crate::labels::label(crate::modeling::forms::FINISH));
            self.selection.clear();
        }
        Ok(())
    }

    fn stage_products(&mut self) -> AppResult<()> {
        self.finish_form().map_err(AppError::bad_call)?;
        if let Some(std::borrow::Cow::Owned(data)) = self.manufacturing_data()? {
            self.doc.set_manufacturing_data(Some(data));
        }
        self.simulation.stage(&mut self.doc)
    }

    /// Whether any product changed since the document was saved or opened.
    #[must_use]
    pub fn is_modified(&self) -> bool {
        if let Some(p) = &self.electronics {
            return p.modified();
        }
        if let Some(p) = &self.drawing {
            return p.modified();
        }
        self.form.as_ref().is_some_and(|s| s.modified())
            || self.doc.is_dirty()
            || self.simulation.studies.edited
            || self.manufacturing.modified(&self.doc)
    }

    /// Whether the document has a file.
    #[must_use]
    pub fn is_saved(&self) -> bool {
        self.path().is_some()
    }

    /// The native path of the active product.
    #[must_use]
    pub fn path(&self) -> Option<&Path> {
        if let Some(e) = &self.electronics {
            return e.path.as_deref();
        }
        self.drawing
            .as_ref()
            .map_or_else(|| self.doc.path(), |d| d.path.as_deref())
    }

    /// Local electronics data, for a schematic, board or library tab.
    #[must_use]
    pub fn electronics(&self) -> Option<&cw_electronics::eagle::EagleFile> {
        self.electronics.as_ref().map(|e| &e.file)
    }

    pub(crate) fn suggested_path(&self, prompter: &mut dyn Prompter) -> Option<PathBuf> {
        if let Some(e) = &self.electronics {
            prompter.electronics_path(&self.name, crate::electronics::extension(e.kind))
        } else if self.drawing.is_some() {
            prompter.drawing_path(&self.name)
        } else {
            prompter.save_path(&self.name)
        }
    }

    /// The paper-space document, when this tab holds a drawing.
    #[must_use]
    pub fn drawing(&self) -> Option<&cw_drawing::drawing::Drawing> {
        self.drawing.as_ref().map(|d| &d.drawing)
    }

    /// Whether this tab holds a drawing with a view edit open (an edit session).
    #[must_use]
    pub fn drawing_edit_open(&self) -> bool {
        self.drawing
            .as_ref()
            .is_some_and(|d| d.paper.edit.is_some())
    }

    /// Whether this tab holds a drawing template.
    #[must_use]
    pub fn is_drawing_template(&self) -> bool {
        self.drawing.as_ref().is_some_and(|d| d.template)
    }

    /// `Document.name` setter: only while never saved.
    ///
    /// # Errors
    /// Code 3 for an empty name or a saved document.
    pub fn set_name(&mut self, name: &str) -> AppResult<bool> {
        api(|| {
            if name.is_empty() {
                return Err(AppError::bad_call("the name is empty"));
            }
            if self.is_saved() {
                return Err(AppError::bad_call("a saved document takes its file name"));
            }
            name.clone_into(&mut self.name);
            Ok(true)
        })
    }

    fn undoable_len(&self) -> usize {
        self.design().undo_labels().len()
    }

    /// The label of the step undo would take.
    #[must_use]
    pub fn undo_label(&self) -> Option<String> {
        if let Some(p) = &self.electronics {
            return p.label(true);
        }
        if let Some(p) = &self.drawing {
            return p.label(true);
        }
        if let Some(form) = &self.form {
            return form.history_label(true);
        }
        let top = self.undoable_len();
        if top == 0 {
            return None;
        }
        match self.steps.last() {
            Some(s) if s.end == top => Some(s.label.clone()),
            _ => self.design().undo_labels().last().cloned(),
        }
    }

    /// The label of the step redo would take.
    #[must_use]
    pub fn redo_label(&self) -> Option<String> {
        if let Some(p) = &self.electronics {
            return p.label(false);
        }
        if let Some(p) = &self.drawing {
            return p.label(false);
        }
        if let Some(form) = &self.form {
            return form.history_label(false);
        }
        self.redo_steps.last().map(|s| s.label.clone())
    }

    /// Undoes the latest step. False when there is nothing to undo.
    ///
    /// # Errors
    /// The design's failure when the remaining history does not replay.
    pub fn undo(&mut self) -> AppResult<bool> {
        api(|| {
            if let Some(p) = &mut self.electronics {
                return Ok(p.history(true));
            }
            if let Some(p) = &mut self.drawing {
                return Ok(p.history(true));
            }
            if let Some(form) = &mut self.form {
                self.selection.clear();
                return Ok(form.history(true));
            }
            let top = self.undoable_len();
            if top == 0 {
                return Ok(false);
            }
            let step = match self.steps.last() {
                Some(s) if s.end == top => self.steps.pop().unwrap_or_else(|| unreachable!()),
                _ => Step {
                    label: self
                        .design()
                        .undo_labels()
                        .last()
                        .cloned()
                        .unwrap_or_default(),
                    count: 1,
                    end: top,
                },
            };
            for _ in 0..step.count {
                if !self.design_mut().undo()? {
                    break;
                }
            }
            self.redo_steps.push(step);
            Ok(true)
        })
    }

    /// Redoes the latest undone step. False when there is nothing to redo (new work since
    /// the undo cleared it).
    ///
    /// # Errors
    /// The design's failure when a transaction no longer applies.
    pub fn redo(&mut self) -> AppResult<bool> {
        api(|| {
            if let Some(p) = &mut self.electronics {
                return Ok(p.history(false));
            }
            if let Some(p) = &mut self.drawing {
                return Ok(p.history(false));
            }
            if let Some(form) = &mut self.form {
                self.selection.clear();
                return Ok(form.history(false));
            }
            let Some(step) = self.redo_steps.pop() else {
                return Ok(false);
            };
            for _ in 0..step.count {
                if !self.design_mut().redo()? {
                    self.redo_steps.clear();
                    return Ok(false);
                }
            }
            if step.count > 1 {
                let end = self.undoable_len();
                self.steps.push(Step { end, ..step });
            }
            Ok(true)
        })
    }
}

impl CommandHost for OpenDocument {
    fn mark(&mut self) -> usize {
        self.design().history().len()
    }

    fn rollback_to(&mut self, mark: usize) {
        while self.design().history().len() > mark {
            if !matches!(self.design_mut().undo(), Ok(true)) {
                break;
            }
        }
    }

    fn commit_since(&mut self, mark: usize, label: &str) {
        let count = self.design().history().len().saturating_sub(mark);
        if count == 0 {
            return;
        }
        self.redo_steps.clear();
        let end = self.undoable_len();
        self.steps.push(Step {
            label: label.to_owned(),
            count,
            end,
        });
    }

    fn input_settings(&self) -> (cw_units::UnitContext, cw_units::DisplaySettings) {
        (
            self.design().unit_context(),
            cw_units::DisplaySettings::default(),
        )
    }
}

/// Every open document and the active one.
#[derive(Debug, Default)]
pub struct Documents {
    docs: Vec<OpenDocument>,
    active: Option<DocId>,
    next_id: u64,
    notices: Vec<DocumentNotice>,
    /// The units of designs made from exchange files.
    pub new_units: cw_design::units::DefaultUnitsPreferences,
    /// What the file opened last holds and its design lacks, until the user is told.
    pub(crate) missing: Vec<String>,
    /// The scene orientation new designs get.
    pub new_scene: Option<SceneOrientation>,
    /// The documents that remember the render workspace, by creation id.
    pub render_documents: Vec<String>,
    /// A `documentSaving` hook: returning true cancels the save.
    saving_hook: Option<fn(DocId) -> bool>,
}

impl Documents {
    /// No documents.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The number of open documents.
    #[must_use]
    pub fn count(&self) -> usize {
        self.docs.len()
    }

    /// The documents in opening order.
    pub fn iter(&self) -> impl Iterator<Item = &OpenDocument> {
        self.docs.iter()
    }

    /// The document at `index`.
    ///
    /// # Errors
    /// Code 3 for an index at or beyond the count.
    pub fn item(&self, index: usize) -> AppResult<&OpenDocument> {
        api(|| {
            self.docs
                .get(index)
                .ok_or_else(|| AppError::bad_call("the index is out of range"))
        })
    }

    /// The document with `id`.
    #[must_use]
    pub fn get(&self, id: DocId) -> Option<&OpenDocument> {
        self.docs.iter().find(|d| d.id == id)
    }

    /// The document with `id`, for editing.
    /// Saving ends a drawing's view edit in progress, discarding it, before anything is
    /// read for the save.
    fn end_view_edit(&mut self, id: DocId) {
        if let Some(p) = self.get_mut(id).and_then(|d| d.drawing.as_deref_mut()) {
            p.cancel_view_edit();
        }
    }

    pub fn get_mut(&mut self, id: DocId) -> Option<&mut OpenDocument> {
        self.docs.iter_mut().find(|d| d.id == id)
    }

    /// The active document.
    #[must_use]
    pub fn active(&self) -> Option<&OpenDocument> {
        self.active.and_then(|id| self.get(id))
    }

    /// The active document, for editing.
    pub fn active_mut(&mut self) -> Option<&mut OpenDocument> {
        let id = self.active?;
        self.get_mut(id)
    }

    /// The active document's handle.
    #[must_use]
    pub const fn active_id(&self) -> Option<DocId> {
        self.active
    }

    /// Takes the notices recorded since the last call.
    pub fn take_notices(&mut self) -> Vec<DocumentNotice> {
        std::mem::take(&mut self.notices)
    }

    /// Installs the `documentSaving` hook (returning true cancels the save).
    pub fn set_saving_hook(&mut self, hook: fn(DocId) -> bool) {
        self.saving_hook = Some(hook);
    }

    fn scene(&self) -> SceneOrientation {
        self.new_scene.unwrap_or_else(SceneOrientation::z_up)
    }

    fn push(&mut self, doc: Document) -> DocId {
        self.next_id += 1;
        let id = DocId(self.next_id);
        let mut open = OpenDocument::new(id, doc, self.scene());
        if self.render_documents.contains(&open.creation_id) {
            RENDER_WORKSPACE.clone_into(&mut open.workspace);
        }
        self.docs.push(open);
        id
    }

    fn switch_to(&mut self, new: Option<DocId>) {
        let old = self.active;
        if old == new {
            return;
        }
        match (old, new) {
            (Some(o), Some(n)) => {
                self.notices.extend([
                    DocumentNotice::Deactivating(o),
                    DocumentNotice::Deactivated(o),
                    DocumentNotice::Activating(n),
                    DocumentNotice::Activated(n),
                    DocumentNotice::Deactivated(o),
                    DocumentNotice::Activated(n),
                ]);
            }
            (Some(o), None) => {
                self.notices.extend([
                    DocumentNotice::Deactivating(o),
                    DocumentNotice::Deactivated(o),
                ]);
            }
            (None, Some(n)) => {
                self.notices
                    .extend([DocumentNotice::Activating(n), DocumentNotice::Activated(n)]);
            }
            (None, None) => {}
        }
        self.active = new;
    }

    /// `Documents.add`: a new design (direct when `direct`), made active.
    pub fn add(&mut self, design: Design) -> DocId {
        let id = self.push(Document::new(design));
        self.notices.push(DocumentNotice::Created(id));
        self.switch_to(Some(id));
        id
    }

    pub(crate) fn add_electronics(
        &mut self,
        product: crate::electronics::Product,
        name: &str,
    ) -> DocId {
        let opened = product.path.is_some();
        let id = self.push(Document::new(Design::new_parametric()));
        let doc = self.get_mut(id).expect("new electronics tab");
        name.clone_into(&mut doc.name);
        doc.electronics = Some(Box::new(product));
        if !opened {
            self.notices.push(DocumentNotice::Created(id));
        }
        self.switch_to(Some(id));
        if opened {
            self.notices.push(DocumentNotice::Opened(id));
        }
        id
    }

    pub(crate) fn add_drawing(&mut self, product: crate::drafting::Product, name: &str) -> DocId {
        let opened = product.path.is_some();
        let id = self.push(Document::new(Design::new_parametric()));
        let doc = self.get_mut(id).expect("new drawing tab");
        name.clone_into(&mut doc.name);
        crate::chrome::DRAWING_WORKSPACE.clone_into(&mut doc.workspace);
        doc.drawing = Some(Box::new(product));
        if !opened {
            self.notices.push(DocumentNotice::Created(id));
        }
        self.switch_to(Some(id));
        if opened {
            self.notices.push(DocumentNotice::Opened(id));
        }
        id
    }

    /// A document opened from a recovery backup: unsaved, named as it was, made active.
    pub fn add_recovered(&mut self, doc: Document, name: &str) -> DocId {
        let id = self.push(doc);
        if let Some(d) = self.get_mut(id) {
            if !name.is_empty() {
                name.clone_into(&mut d.name);
            }
            d.recovered = true;
        }
        self.notices.push(DocumentNotice::Created(id));
        self.switch_to(Some(id));
        id
    }

    /// `Document.activate`.
    ///
    /// # Errors
    /// Code 4 for a closed document.
    pub fn activate(&mut self, id: DocId) -> AppResult<bool> {
        api(|| {
            if self.get(id).is_none() {
                return Err(AppError::deleted("the document is closed"));
            }
            self.switch_to(Some(id));
            Ok(true)
        })
    }

    /// Opens a local file: `.f3d` and exchange files are imported as a new unsaved document,
    /// anything else is opened as a design file. A file already open is activated instead. Returns the
    /// document and whether a new one was opened.
    ///
    /// # Errors
    /// Code 200 (`DocumentNotFoundError`) for a missing file; the design layer's error when
    /// the file cannot be read.
    pub fn open(&mut self, path: &Path) -> AppResult<(DocId, bool)> {
        api(|| {
            if !path.is_file() {
                return Err(AppError::new(
                    ErrorCode::DocumentNotFound,
                    "the file does not exist",
                ));
            }
            if let Some(d) = self.docs.iter().find(|d| d.path() == Some(path)) {
                let id = d.id;
                self.switch_to(Some(id));
                return Ok((id, false));
            }
            self.notices
                .push(DocumentNotice::Opening(path.to_path_buf()));
            self.notices
                .push(DocumentNotice::Opening(path.to_path_buf()));
            if crate::electronics::kind(path).is_some() {
                let file = crate::electronics::Product::open(path, false)?;
                let id = self.add_electronics(file, &file_name(path));
                return Ok((id, true));
            }
            if crate::drafting::native(path) {
                let (drawing, kind) = cw_drawing::drawing::Drawing::open(path)?;
                let file =
                    (kind == cw_drawing::persistence::FileKind::Drawing).then(|| path.to_owned());
                let mut product = crate::drafting::Product::new(drawing, None, file);
                product.template = kind == cw_drawing::persistence::FileKind::Template;
                let id = self.add_drawing(product, &file_name(path));
                return Ok((id, true));
            }
            let is_f3d = path
                .extension()
                .is_some_and(|e| e.eq_ignore_ascii_case("f3d"));
            let exchange = crate::exchange::opens(path);
            let doc = if exchange {
                let (design, missing) = crate::exchange::open_design(path, self.new_units)?;
                self.missing = missing;
                Document::new(design)
            } else if is_f3d {
                Document::import_f3d(path)?
            } else {
                Document::open(path)?
            };
            let id = self.push(doc);
            if (is_f3d || exchange)
                && let Some(d) = self.get_mut(id)
            {
                d.name = file_name(path);
            }
            self.switch_to(Some(id));
            self.notices.push(DocumentNotice::Opened(id));
            Ok((id, true))
        })
    }

    fn fire_saving(&mut self, id: DocId) -> bool {
        self.notices.push(DocumentNotice::Saving(id));
        self.saving_hook.is_some_and(|h| h(id))
    }

    /// `Document.save`: a new version of a saved document. An unchanged document returns
    /// true without saving.
    ///
    /// # Errors
    /// Code 4 for a closed document; code 3 for a never-saved document or a save cancelled
    /// by `documentSaving`; the design layer's error when writing fails.
    pub fn save(&mut self, id: DocId, description: &str) -> AppResult<bool> {
        api(|| {
            self.end_view_edit(id);
            let d = self
                .get(id)
                .ok_or_else(|| AppError::deleted("the document is closed"))?;
            if !d.is_saved() {
                return Err(AppError::bad_call(
                    "the document was never saved; save it as a file first",
                ));
            }
            let drawing_link = d
                .drawing
                .as_ref()
                .and_then(|p| p.save_link(self, d.path()?));
            let changed_link = d
                .drawing
                .as_ref()
                .zip(drawing_link.as_ref())
                .is_some_and(|(p, (key, _))| p.drawing.model_source_key() != Some(key));
            if !d.is_modified() && !changed_link {
                return Ok(true);
            }
            if self.fire_saving(id) {
                return Err(AppError::bad_call("the save was cancelled"));
            }
            let d = self
                .get_mut(id)
                .ok_or_else(|| AppError::deleted("the document is closed"))?;
            if let Some(file) = &mut d.electronics {
                let path = file.path.clone().ok_or_else(|| {
                    AppError::bad_call("save the electronics document as a file first")
                })?;
                file.save(&path, false)?;
            } else if let Some(p) = &mut d.drawing {
                let path = p
                    .path
                    .clone()
                    .ok_or_else(|| AppError::bad_call("save the drawing as a file first"))?;
                p.save(&path, false, drawing_link)?;
            } else {
                d.stage_products()?;
                d.doc.save(description)?;
            }
            d.recovered = false;
            self.notices.push(DocumentNotice::Saved(id));
            Ok(true)
        })
    }

    /// Save as: writes the design into a new `.c3d` file, which the document then uses; or
    /// exports an `.f3d` archive (the document keeps its file). Returns whether the document
    /// now has a new file (what adds a recent entry).
    ///
    /// # Errors
    /// Code 4 for a closed document; code 3 for a save cancelled by `documentSaving`; the
    /// design layer's error when writing fails (code 3 when the file exists).
    pub fn save_as(&mut self, id: DocId, path: &Path, description: &str) -> AppResult<bool> {
        api(|| {
            self.end_view_edit(id);
            if self.get(id).is_none() {
                return Err(AppError::deleted("the document is closed"));
            }
            if self.fire_saving(id) {
                return Err(AppError::bad_call("the save was cancelled"));
            }
            // Resolve links before changing either end of the relationship.
            // An opened drawing may not have refreshed the design yet.
            let drawing_link = self
                .get(id)
                .and_then(|d| d.drawing.as_ref())
                .and_then(|p| p.save_link(self, path));
            let linked: Vec<_> = self
                .iter()
                .filter_map(|tab| {
                    let p = tab.drawing.as_ref()?;
                    (p.linked_source(self) == Some(id)).then_some(tab.id())
                })
                .collect();
            let d = self
                .get_mut(id)
                .ok_or_else(|| AppError::deleted("the document is closed"))?;
            let is_f3d = path
                .extension()
                .is_some_and(|e| e.eq_ignore_ascii_case("f3d"));
            if let Some(file) = &mut d.electronics {
                file.save(path, true)?;
                d.name = file_name(path);
                d.recovered = false;
                self.notices.push(DocumentNotice::Saved(id));
                return Ok(true);
            }
            if let Some(p) = &mut d.drawing {
                p.save(path, true, drawing_link)?;
                d.name = file_name(path);
                d.recovered = false;
                self.notices.push(DocumentNotice::Saved(id));
                return Ok(true);
            }
            if crate::drafting::native(path) || crate::electronics::kind(path).is_some() {
                return Err(AppError::bad_call("choose a design file extension"));
            }
            d.stage_products()?;
            if is_f3d {
                // As a design file, an archive is saved under a free name.
                let none = Consent::default();
                place(path, Allowed::Consent(&none), |p| d.doc.export_f3d(p)).map_err(
                    |e| match e {
                        PlaceError::Write(e) => AppError::from(e),
                        PlaceError::InTheWay(_) => AppError::bad_call("the file already exists"),
                        e => AppError::bad_call(format!("cannot write the file: {e}")),
                    },
                )?;
                self.notices.push(DocumentNotice::Saved(id));
                return Ok(false);
            }
            d.doc.save_as(path, description)?;
            d.name = file_name(path);
            d.recovered = false;
            let name = d.name.clone();
            for tab in linked {
                let sheet = self.get(tab).and_then(OpenDocument::path);
                let key = crate::drafting::source_key(self.get(id).expect("saved design"), sheet);
                if let Some(product) = self.get_mut(tab).and_then(|tab| tab.drawing.as_mut()) {
                    product.source = Some(id);
                    product.source_saved_as(&key, &name);
                }
            }
            self.notices.push(DocumentNotice::Saved(id));
            Ok(true)
        })
    }

    /// Opens version `ordinal` of a design's file as a new, unsaved document.
    ///
    /// # Errors
    /// Code 4 for a closed document; code 3 for a document without a file or a version the
    /// file does not hold.
    pub fn open_version(&mut self, id: DocId, ordinal: usize) -> AppResult<DocId> {
        api(|| {
            let source = self
                .get(id)
                .ok_or_else(|| AppError::deleted("the document is closed"))?;
            let copy = source.doc.copy_of_version(ordinal)?;
            let name = format!("{} v{ordinal}", source.name);
            let new = self.push(copy);
            if let Some(d) = self.get_mut(new) {
                d.name = name;
            }
            self.notices.push(DocumentNotice::Created(new));
            self.switch_to(Some(new));
            Ok(new)
        })
    }

    /// Makes version `ordinal` of a design's file current again, as a new version. Returns
    /// the new version's number. Undo goes on in that version's own history.
    ///
    /// # Errors
    /// Code 4 for a closed document; code 3 for a document that is modified or has no
    /// file, or a version the file does not hold.
    pub fn restore_version(&mut self, id: DocId, ordinal: usize) -> AppResult<usize> {
        api(|| {
            let d = self
                .get_mut(id)
                .ok_or_else(|| AppError::deleted("the document is closed"))?;
            if d.is_modified() {
                return Err(AppError::bad_call(
                    "save or undo the changes before restoring a version",
                ));
            }
            let version = d.doc.restore_version(ordinal)?;
            d.manufacturing = Manufacturing::default();
            d.shown_model = None;
            d.simulation = crate::simulation::Product::default();
            d.graphics.clear();
            d.selection.clear();
            d.form = None;
            d.steps.clear();
            d.redo_steps.clear();
            self.notices.push(DocumentNotice::Saved(id));
            Ok(version)
        })
    }

    /// `Document.close(save_changes)`: an unmodified document closes; a modified one is
    /// discarded when `save_changes` is false and prompts otherwise. Closing the last
    /// document leaves a new empty design. Returns the path of a first save made through the
    /// prompt, if any.
    ///
    /// # Errors
    /// Code 4 for a closed document; code 3 when the user cancels (the document stays open).
    pub fn close(
        &mut self,
        id: DocId,
        save_changes: bool,
        prompter: &mut dyn Prompter,
        new_design: &dyn Fn() -> Design,
    ) -> AppResult<Option<PathBuf>> {
        api(|| {
            let d = self
                .get(id)
                .ok_or_else(|| AppError::deleted("the document is closed"))?;
            let mut first_save = None;
            if save_changes && d.is_modified() {
                // The document is brought to the front before the prompt.
                self.switch_to(Some(id));
                let (name, recovered) = self
                    .get(id)
                    .map(|d| (d.name.clone(), d.recovered))
                    .unwrap_or_default();
                let choice = if recovered {
                    prompter.save_recovered_changes(&name)
                } else {
                    prompter.save_changes(&name)
                };
                match choice {
                    SaveChoice::Cancel => {
                        return Err(AppError::bad_call("the user cancelled the close"));
                    }
                    SaveChoice::DontSave => {}
                    SaveChoice::Save => {
                        if self.get(id).is_some_and(OpenDocument::is_saved) {
                            self.save(id, "")?;
                        } else {
                            let dest = self.get(id).and_then(|d| d.suggested_path(prompter));
                            let Some(path) = dest else {
                                return Err(AppError::bad_call("the user cancelled the close"));
                            };
                            self.save_as(id, &path, "")?;
                            first_save = Some(path);
                        }
                    }
                }
            }
            self.notices.push(DocumentNotice::Closing(id));
            let at = self
                .docs
                .iter()
                .position(|d| d.id == id)
                .ok_or_else(|| AppError::deleted("the document is closed"))?;
            if self.active == Some(id) {
                let next = self
                    .docs
                    .iter()
                    .enumerate()
                    .filter(|(k, _)| *k != at)
                    .map(|(_, d)| d.id)
                    .next_back();
                self.switch_to(next);
            }
            self.docs.remove(at);
            self.notices.push(DocumentNotice::Closed(id));
            if self.docs.is_empty() {
                self.add(new_design());
            }
            Ok(first_save)
        })
    }

    /// Records the workspace of a document (activating Render remembers it for the
    /// design; any other workspace forgets it).
    pub fn set_workspace(&mut self, id: DocId, workspace: &str) {
        let Some(d) = self.get_mut(id) else {
            return;
        };
        workspace.clone_into(&mut d.workspace);
        let creation = d.creation_id.clone();
        let remembered = self.render_documents.contains(&creation);
        if workspace == RENDER_WORKSPACE && !remembered {
            self.render_documents.push(creation);
        } else if workspace != RENDER_WORKSPACE && remembered {
            self.render_documents.retain(|c| *c != creation);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::last_error;
    use cw_design::types::Entity;

    struct Answers {
        choice: SaveChoice,
        path: Option<PathBuf>,
        asked: usize,
    }

    impl Prompter for Answers {
        fn save_changes(&mut self, _: &str) -> SaveChoice {
            self.asked += 1;
            self.choice
        }
        fn save_path(&mut self, _: &str) -> Option<PathBuf> {
            self.path.clone()
        }
    }

    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("cw-app-docs-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join(name);
        let _ = std::fs::remove_file(&p);
        p
    }

    fn edit(d: &mut OpenDocument) {
        let name = format!("len{}", d.design().user_parameters().len());
        d.design_mut()
            .add_user_parameter(&name, &cw_design::ValueInput::Real(1.0), "cm", "")
            .unwrap();
    }

    #[test]
    fn add_names_and_activation_notices() {
        let mut docs = Documents::new();
        let a = docs.add(Design::new_parametric());
        assert_eq!(
            docs.take_notices(),
            [
                DocumentNotice::Created(a),
                DocumentNotice::Activating(a),
                DocumentNotice::Activated(a)
            ]
        );
        let b = docs.add(Design::new_parametric());
        assert_eq!(
            docs.take_notices(),
            [
                DocumentNotice::Created(b),
                DocumentNotice::Deactivating(a),
                DocumentNotice::Deactivated(a),
                DocumentNotice::Activating(b),
                DocumentNotice::Activated(b),
                DocumentNotice::Deactivated(a),
                DocumentNotice::Activated(b),
            ]
        );
        assert_eq!(docs.get(a).unwrap().name(), DEFAULT_DOCUMENT_NAME);
        assert_eq!(docs.get(b).unwrap().name(), DEFAULT_DOCUMENT_NAME);
        assert_eq!(docs.active_id(), Some(b));
        assert!(!docs.get(a).unwrap().creation_id().is_empty());
        assert_ne!(
            docs.get(a).unwrap().creation_id(),
            docs.get(b).unwrap().creation_id()
        );
        assert!(docs.get_mut(a).unwrap().set_name("").is_err());
        assert!(docs.get_mut(a).unwrap().set_name("Bracket").unwrap());
        assert_eq!(docs.get(a).unwrap().name(), "Bracket");
        assert!(docs.item(2).is_err());
        assert_eq!(docs.get(a).unwrap().workspace, DEFAULT_WORKSPACE);
        let _ = Entity::Occurrence;
    }

    #[test]
    fn manufacturing_selections_follow_design_history_and_document_activation() {
        use cw_cam::{
            enums::OperationTypes,
            model::{DesignModel, EntityKind},
            params::GeometryValue,
        };
        use cw_design::geometry::{PrimitiveShape, SketchPlane};
        let mut design = Design::new_parametric();
        let block = design
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["3 cm", "4 cm", "2 cm"],
                3,
            )
            .unwrap();
        let length = design.entry_parameters(block)[0];
        let mut docs = Documents::new();
        let first = docs.add(design);
        let doc = docs.active_mut().unwrap();
        let (cam, model) = doc.manufacturing().unwrap();
        let mut input = cam.create_setup_input(OperationTypes::MillingOperation);
        input.models = model
            .entities_of_kind(EntityKind::BRepBody)
            .cloned()
            .collect();
        assert_eq!(input.models.len(), 1);
        let setup = cam.add_setup(input).unwrap();
        let top = model
            .entities_of_kind(EntityKind::BRepFace)
            .find(|id| model.planar_normal(id).is_some_and(|n| n.z > 0.99))
            .unwrap()
            .clone();
        let mut op = cam.create_operation_input("pocket2d").unwrap();
        let GeometryValue::Contours(curves) = op.parameters.geometry_mut("contours").unwrap()
        else {
            panic!()
        };
        curves
            .create_new_face_contour_selection()
            .set_input_geometry(vec![top])
            .unwrap();
        let id = cam.add_operation(setup, op, model).unwrap();
        cam.generate_toolpath(&[id], model).unwrap();
        assert!(cam.is_toolpath_valid(id));
        let distance = cam.toolpath(id).unwrap().feed_distance();
        doc.design_mut().set_parameter_value(length, 5.).unwrap();
        let (cam, model) = doc.manufacturing().unwrap();
        assert!(!cam.is_toolpath_valid(id));
        cam.generate_toolpath(&[id], model).unwrap();
        assert!(cam.toolpath(id).unwrap().feed_distance() > distance);
        docs.add(Design::new_parametric());
        assert!(
            docs.active_mut()
                .unwrap()
                .manufacturing()
                .unwrap()
                .0
                .setups()
                .is_empty()
        );
        docs.activate(first).unwrap();
        let doc = docs.active_mut().unwrap();
        assert!(doc.design_mut().undo().unwrap());
        let (cam, model) = doc.manufacturing().unwrap();
        assert!(!cam.is_toolpath_valid(id));
        cam.generate_toolpath(&[id], model).unwrap();
        assert!((cam.toolpath(id).unwrap().feed_distance() - distance).abs() < 1e-8);
    }

    #[test]
    fn native_versions_and_archives_preserve_cam_only_edits() {
        use cw_cam::enums::OperationTypes;
        let path = scratch("job.c3d");
        let archive = scratch("job.f3d");
        let mut docs = Documents::new();
        let id = docs.add(Design::new_parametric());
        docs.save_as(id, &path, "empty").unwrap();
        let d = docs.active_mut().unwrap();
        assert!(d.manufacturing().unwrap().0.setups().is_empty());
        assert!(!d.is_modified());
        let cam = d.manufacturing().unwrap().0;
        let setup = cam
            .add_setup(cam.create_setup_input(OperationTypes::MillingOperation))
            .unwrap();
        cam.set_name(setup, "Outer contour").unwrap();
        assert!(d.is_modified());
        docs.save(id, "fixture").unwrap();
        let d = docs.active_mut().unwrap();
        assert!(!d.is_modified());
        d.manufacturing()
            .unwrap()
            .0
            .set_name(setup, "Inside")
            .unwrap();
        assert!(!docs.save_as(id, &archive, "copy").unwrap());
        assert!(docs.active().unwrap().is_modified());
        docs.save(id, "rename").unwrap();
        drop(docs);
        for (ordinal, expected) in [(1, None), (2, Some("Outer contour")), (3, Some("Inside"))] {
            let doc = Document::open_version(&path, ordinal).unwrap();
            let mut d = OpenDocument::new(DocId(7), doc, SceneOrientation::z_up());
            let cam = d.manufacturing().unwrap().0;
            assert_eq!(cam.object(setup).ok().map(|o| o.name.as_str()), expected);
            assert!(!d.is_modified());
        }
        for file in [&path, &archive] {
            let mut docs = Documents::new();
            docs.open(file).unwrap();
            let (cam, _) = docs.active_mut().unwrap().manufacturing().unwrap();
            assert_eq!(cam.object(setup).unwrap().name, "Inside");
        }
    }

    #[test]
    fn save_open_and_close_flow() {
        let path = scratch("flow.c3d");
        let mut docs = Documents::new();
        let a = docs.add(Design::new_parametric());
        assert!(docs.save(a, "").is_err());
        assert_eq!(last_error().0, 3);
        edit(docs.get_mut(a).unwrap());
        assert!(docs.get(a).unwrap().is_modified());
        docs.take_notices();
        assert!(docs.save_as(a, &path, "first").unwrap());
        assert_eq!(
            docs.take_notices(),
            [DocumentNotice::Saving(a), DocumentNotice::Saved(a)]
        );
        assert_eq!(docs.get(a).unwrap().name(), "flow");
        assert!(!docs.get(a).unwrap().is_modified());
        assert!(docs.get_mut(a).unwrap().set_name("x").is_err());
        // An unchanged save returns true without notices.
        assert!(docs.save(a, "").unwrap());
        assert!(docs.take_notices().is_empty());
        let mut answers = Answers {
            choice: SaveChoice::Cancel,
            path: None,
            asked: 0,
        };
        // Unmodified: closes without asking; the last document leaves a new design.
        docs.close(a, true, &mut answers, &Design::new_parametric)
            .unwrap();
        assert_eq!(answers.asked, 0);
        assert_eq!(docs.count(), 1);
        assert_eq!(docs.active().unwrap().name(), DEFAULT_DOCUMENT_NAME);
        docs.take_notices();
        let (b, fresh) = docs.open(&path).unwrap();
        assert!(fresh);
        let n = docs.take_notices();
        assert_eq!(n[0], DocumentNotice::Opening(path.clone()));
        assert_eq!(n[1], DocumentNotice::Opening(path.clone()));
        assert_eq!(n.last(), Some(&DocumentNotice::Opened(b)));
        assert_eq!(n.len(), 9);
        assert_eq!(docs.get(b).unwrap().name(), "flow");
        // Opening it again activates the open document.
        let (again, fresh) = docs.open(&path).unwrap();
        assert_eq!(again, b);
        assert!(!fresh);
        assert!(docs.open(Path::new("no-such-file.c3d")).is_err());
        assert_eq!(last_error().0, 200);
        // Modified + cancel keeps it open with code 3.
        edit(docs.get_mut(b).unwrap());
        assert!(
            docs.close(b, true, &mut answers, &Design::new_parametric)
                .is_err()
        );
        assert_eq!(last_error().0, 3);
        assert!(docs.get(b).is_some());
        // Save from the prompt saves in place, then closes.
        answers.choice = SaveChoice::Save;
        docs.close(b, true, &mut answers, &Design::new_parametric)
            .unwrap();
        assert!(docs.get(b).is_none());
        let (c, _) = docs.open(&path).unwrap();
        let c_doc = docs.get(c).unwrap();
        assert!(
            c_doc
                .design()
                .user_parameter_by_name(Some("len0"))
                .unwrap()
                .is_some()
        );
        assert_eq!(c_doc.doc.versions().unwrap().len(), 2);
    }

    #[test]
    fn prompt_first_save_and_discard() {
        let path = scratch("prompted.c3d");
        let mut docs = Documents::new();
        let a = docs.add(Design::new_parametric());
        edit(docs.get_mut(a).unwrap());
        let mut answers = Answers {
            choice: SaveChoice::Save,
            path: None,
            asked: 0,
        };
        // Cancelling the file dialog cancels the close.
        assert!(
            docs.close(a, true, &mut answers, &Design::new_parametric)
                .is_err()
        );
        answers.path = Some(path.clone());
        let saved = docs
            .close(a, true, &mut answers, &Design::new_parametric)
            .unwrap();
        assert_eq!(saved, Some(path.clone()));
        assert!(path.is_file());
        let b = docs.active_id().unwrap();
        edit(docs.get_mut(b).unwrap());
        answers.choice = SaveChoice::DontSave;
        docs.close(b, true, &mut answers, &Design::new_parametric)
            .unwrap();
        // close(false) discards without asking.
        let c = docs.active_id().unwrap();
        edit(docs.get_mut(c).unwrap());
        let asked = answers.asked;
        docs.close(c, false, &mut answers, &Design::new_parametric)
            .unwrap();
        assert_eq!(answers.asked, asked);
    }

    #[test]
    fn command_steps_undo_as_one() {
        let mut docs = Documents::new();
        let a = docs.add(Design::new_parametric());
        let d = docs.get_mut(a).unwrap();
        let mark = d.mark();
        edit(d);
        d.design_mut()
            .add_user_parameter("len_q", &cw_design::ValueInput::Real(2.0), "cm", "")
            .unwrap();
        d.commit_since(mark, "Two parameters");
        // An edit outside a command is a step of its own.
        d.design_mut()
            .add_user_parameter("len_r", &cw_design::ValueInput::Real(3.0), "cm", "")
            .unwrap();
        assert_eq!(d.design().user_parameters().len(), 3);
        assert!(d.undo().unwrap());
        assert_eq!(d.design().user_parameters().len(), 2);
        assert_eq!(d.undo_label().as_deref(), Some("Two parameters"));
        assert!(d.undo().unwrap());
        assert_eq!(d.design().user_parameters().len(), 0);
        assert!(!d.undo().unwrap());
        assert_eq!(d.redo_label().as_deref(), Some("Two parameters"));
        assert!(d.redo().unwrap());
        assert_eq!(d.design().user_parameters().len(), 2);
        assert_eq!(d.undo_label().as_deref(), Some("Two parameters"));
        // New work clears redo.
        let m = d.mark();
        d.design_mut()
            .add_user_parameter("len_s", &cw_design::ValueInput::Real(4.0), "cm", "")
            .unwrap();
        d.commit_since(m, "One more");
        assert!(!d.redo().unwrap());
        // A preview rolled back leaves nothing.
        let m = d.mark();
        edit_named(d, "len_t");
        d.rollback_to(m);
        assert_eq!(d.design().user_parameters().len(), 3);
    }

    fn edit_named(d: &mut OpenDocument, name: &str) {
        d.design_mut()
            .add_user_parameter(name, &cw_design::ValueInput::Real(1.0), "cm", "")
            .unwrap();
    }

    #[test]
    fn render_workspace_is_remembered_per_design() {
        let path = scratch("render.c3d");
        let mut docs = Documents::new();
        let a = docs.add(Design::new_parametric());
        docs.set_workspace(a, RENDER_WORKSPACE);
        docs.save_as(a, &path, "").unwrap();
        let mut answers = Answers {
            choice: SaveChoice::DontSave,
            path: None,
            asked: 0,
        };
        docs.close(a, false, &mut answers, &Design::new_parametric)
            .unwrap();
        let (b, _) = docs.open(&path).unwrap();
        assert_eq!(docs.get(b).unwrap().workspace, RENDER_WORKSPACE);
        docs.set_workspace(b, DEFAULT_WORKSPACE);
        assert!(docs.render_documents.is_empty());
    }
}
