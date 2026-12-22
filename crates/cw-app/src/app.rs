//! The application: open documents, recent files, preferences, the user-interface layout,
//! shortcuts and commands, and the local file workflow that joins them (core-app-ui.md §5.1,
//! §5.2; ui-commands-file-io.md §3, §11.1).
//!
//! Start-up reads the preferences and the recent-files list from the configuration folder,
//! builds the default layout and shortcuts, and opens one new design. The user's options are
//! written back when they change and when the application closes.
//!
//! What adds a recent entry: opening a file, the first save of a never-saved document and
//! every save-as (§5.2). The entry id is the design's creation id.

use std::path::{Path, PathBuf};

use serde_json::{Value, json};

use cw_design::{Design, DesignType, NewDesignOptions};

use crate::camera::SceneOrientation;
use crate::commands::{CommandDefinitions, CommandManager};
use crate::documents::{DEFAULT_WORKSPACE, DocId, Documents, OpenDocument, Prompter, RENDER_WORKSPACE};
use crate::error::{AppError, AppResult, api};
use crate::preferences::{self, Preferences, Z_UP_ORIENTATION};
use crate::recent::{RecentEntry, RecentFiles};
use crate::shortcuts::HotKeys;
use crate::toolbars::Layout;
use crate::uitree::{DEFAULT_LAYOUT, parse};

/// The name of the recent-files list in the configuration folder.
pub const RECENT_FILE: &str = "recent.json";

/// The native workspaces: (environment id, name, product type, asset toolbar).
pub const NATIVE_WORKSPACES: [(&str, &str, &str, &str); 4] = [
    (DEFAULT_WORKSPACE, "Design", "DesignProductType", "FusionAssetType"),
    (RENDER_WORKSPACE, "Render", "DesignProductType", "FusionAssetType"),
    ("CAMEnvironment", "Manufacture", "CAMProductType", "CAMAssetType"),
    ("FusionDocumentationEnvironment", "Drawing", "FusionDrawingProductType", "FusionDrawingAssetType"),
];

/// Where the application keeps the user's files.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UserFiles {
    /// The options file.
    pub preferences: PathBuf,
    /// The recent-files list.
    pub recent: PathBuf,
}

impl UserFiles {
    /// The files inside a configuration folder.
    #[must_use]
    pub fn in_dir(dir: &Path) -> Self {
        Self {
            preferences: dir.join(preferences::OPTIONS_FILE),
            recent: dir.join(RECENT_FILE),
        }
    }
}

/// Reads a recent-files list; a missing or unreadable file gives an empty list.
#[must_use]
pub fn load_recent(path: &Path) -> RecentFiles {
    let Some(v) = std::fs::read_to_string(path)
        .ok()
        .and_then(|s| serde_json::from_str::<Value>(&s).ok())
    else {
        return RecentFiles::new();
    };
    let entries = v
        .as_array()
        .map(|a| {
            a.iter()
                .filter_map(|e| {
                    Some(RecentEntry {
                        id: e.get("id")?.as_str()?.to_owned(),
                        path: PathBuf::from(e.get("path")?.as_str()?),
                        display_name: e.get("name")?.as_str()?.to_owned(),
                        pinned: e.get("pinned").and_then(Value::as_bool).unwrap_or(false),
                    })
                })
                .collect()
        })
        .unwrap_or_default();
    RecentFiles::from_entries(entries)
}

/// Writes a recent-files list.
///
/// # Errors
/// The I/O error when the file cannot be written.
pub fn store_recent(recent: &RecentFiles, path: &Path) -> std::io::Result<()> {
    let list: Vec<Value> = recent
        .entries()
        .iter()
        .map(|e| {
            json!({
                "id": e.id,
                "path": e.path.to_string_lossy(),
                "name": e.display_name,
                "pinned": e.pinned,
            })
        })
        .collect();
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    let text = serde_json::to_string_pretty(&Value::Array(list)).map_err(std::io::Error::other)?;
    std::fs::write(path, text)
}

/// The application.
pub struct Application {
    /// The open documents.
    pub documents: Documents,
    /// The recent-files list.
    pub recent: RecentFiles,
    /// The preferences.
    pub preferences: Preferences,
    /// Workspaces, tabs, panels and toolbars.
    pub layout: Layout,
    /// Keyboard shortcuts.
    pub hotkeys: HotKeys,
    /// Every command definition.
    pub definitions: CommandDefinitions<OpenDocument>,
    /// The command runner.
    pub commands: CommandManager<OpenDocument>,
    files: Option<UserFiles>,
}

impl std::fmt::Debug for Application {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Application")
            .field("documents", &self.documents)
            .field("files", &self.files)
            .finish_non_exhaustive()
    }
}

fn new_design_of(direct: bool) -> Design {
    Design::new(NewDesignOptions {
        design_type: if direct { DesignType::Direct } else { DesignType::Parametric },
        ..NewDesignOptions::default()
    })
}

/// The default layout with the native workspaces.
#[must_use]
pub fn default_layout() -> Layout {
    let mut layout = Layout::from_layout(&parse(DEFAULT_LAYOUT), &[]);
    for (id, name, product, asset) in NATIVE_WORKSPACES {
        layout.add_native_workspace(id, name, product, asset);
    }
    layout
}

impl Application {
    /// Starts the application with the user's files (none: defaults, nothing written) and
    /// one new design.
    #[must_use]
    pub fn start(files: Option<UserFiles>) -> Self {
        let (preferences, recent) = files.as_ref().map_or_else(
            || (Preferences::default(), RecentFiles::new()),
            |f| (Preferences::load(&f.preferences), load_recent(&f.recent)),
        );
        let mut app = Self {
            documents: Documents::new(),
            recent,
            preferences,
            layout: default_layout(),
            hotkeys: HotKeys::defaults(),
            definitions: CommandDefinitions::new(),
            commands: CommandManager::new(),
            files,
        };
        app.apply_preferences();
        app.new_design();
        app
    }

    /// Applies the preferences that shape new documents.
    pub fn apply_preferences(&mut self) {
        self.documents.new_scene = Some(
            if self.preferences.general.default_modeling_orientation() == Z_UP_ORIENTATION {
                SceneOrientation::z_up()
            } else {
                SceneOrientation::y_up()
            },
        );
    }

    fn new_designs_are_direct(&self) -> bool {
        self.preferences.design.default_design_type
            == cw_design::preferences::DefaultDesignTypeOption::Direct
    }

    /// A new design with the default design type of the design preferences.
    #[must_use]
    pub fn new_design_value(&self) -> Design {
        new_design_of(self.new_designs_are_direct())
    }

    /// File → New Design: a new design, made active in the Design workspace.
    pub fn new_design(&mut self) -> DocId {
        let design = self.new_design_value();
        let id = self.documents.add(design);
        self.sync_workspace();
        id
    }

    /// Activates the workspace the active document uses.
    pub fn sync_workspace(&mut self) {
        let ws = self
            .documents
            .active()
            .map_or_else(|| DEFAULT_WORKSPACE.to_owned(), |d| d.workspace.clone());
        let _ = self.layout.activate_workspace(&ws, &|_| true);
    }

    /// Switches the active document's workspace.
    ///
    /// # Errors
    /// Code 4 for an unknown workspace; code 3 with no active document.
    pub fn activate_workspace(&mut self, id: &str) -> AppResult<bool> {
        api(|| {
            let doc = self
                .documents
                .active_id()
                .ok_or_else(|| AppError::bad_call("no document is open"))?;
            self.layout.activate_workspace(id, &|_| true)?;
            self.documents.set_workspace(doc, id);
            Ok(true)
        })
    }

    /// File → Open: opens a local file and records it in the recent list.
    ///
    /// # Errors
    /// As [`Documents::open`].
    pub fn open(&mut self, path: &Path) -> AppResult<DocId> {
        api(|| {
            let (id, _) = self.documents.open(path)?;
            self.remember(id);
            self.sync_workspace();
            Ok(id)
        })
    }

    fn remember(&mut self, id: DocId) {
        if let Some(d) = self.documents.get(id)
            && let Some(path) = d.doc.path()
        {
            let (cid, name, path) = (d.creation_id().to_owned(), d.name().to_owned(), path.to_path_buf());
            self.recent.add(&cid, &path, &name);
            self.write_recent();
        }
    }

    /// File → Save: a saved document gets a new version; a never-saved one asks for a file
    /// (`None` from `prompter` cancels with code 3).
    ///
    /// # Errors
    /// As [`Documents::save`] and [`Documents::save_as`].
    pub fn save(&mut self, id: DocId, description: &str, prompter: &mut dyn Prompter) -> AppResult<bool> {
        api(|| {
            let d = self
                .documents
                .get(id)
                .ok_or_else(|| AppError::deleted("the document is closed"))?;
            if d.is_saved() {
                return self.documents.save(id, description);
            }
            let name = d.name().to_owned();
            let path = prompter
                .save_path(&name)
                .ok_or_else(|| AppError::bad_call("the save was cancelled"))?;
            self.save_as(id, &path, description)
        })
    }

    /// File → Save As (or Export for `.f3d`).
    ///
    /// # Errors
    /// As [`Documents::save_as`].
    pub fn save_as(&mut self, id: DocId, path: &Path, description: &str) -> AppResult<bool> {
        api(|| {
            if self.documents.save_as(id, path, description)? {
                self.remember(id);
            }
            Ok(true)
        })
    }

    /// File → Close: closes the document (prompting when modified); a first save made by
    /// the prompt adds a recent entry. The last document closed leaves a new design.
    ///
    /// # Errors
    /// As [`Documents::close`].
    pub fn close(&mut self, id: DocId, prompter: &mut dyn Prompter) -> AppResult<bool> {
        api(|| {
            let creation = self.documents.get(id).map(|d| d.creation_id().to_owned());
            let direct = self.new_designs_are_direct();
            let first = self
                .documents
                .close(id, true, prompter, &move || new_design_of(direct))?;
            if let (Some(path), Some(cid)) = (first, creation) {
                let name = path
                    .file_stem()
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_default();
                self.recent.add(&cid, &path, &name);
                self.write_recent();
            }
            self.sync_workspace();
            Ok(true)
        })
    }

    /// Edit → Undo on the active document.
    ///
    /// # Errors
    /// Code 3 with no active document; the design's failure otherwise.
    pub fn undo(&mut self) -> AppResult<bool> {
        api(|| {
            self.documents
                .active_mut()
                .ok_or_else(|| AppError::bad_call("no document is open"))?
                .undo()
        })
    }

    /// Edit → Redo on the active document.
    ///
    /// # Errors
    /// Code 3 with no active document; the design's failure otherwise.
    pub fn redo(&mut self) -> AppResult<bool> {
        api(|| {
            self.documents
                .active_mut()
                .ok_or_else(|| AppError::bad_call("no document is open"))?
                .redo()
        })
    }

    /// The recent files the menu shows.
    pub fn recent_shown(&mut self) -> Vec<RecentEntry> {
        self.recent.shown(&Path::exists)
    }

    fn write_recent(&mut self) {
        if let Some(f) = &self.files
            && store_recent(&self.recent, &f.recent).is_ok()
        {
            self.recent.dirty = false;
        }
    }

    /// Writes the preferences and the recent list.
    ///
    /// # Errors
    /// The I/O error when a file cannot be written.
    pub fn store_user_files(&mut self) -> std::io::Result<()> {
        if let Some(f) = &self.files {
            self.preferences.store(&f.preferences)?;
            store_recent(&self.recent, &f.recent)?;
            self.recent.dirty = false;
        }
        Ok(())
    }

    /// The modified documents (what quitting asks about).
    #[must_use]
    pub fn modified_documents(&self) -> Vec<DocId> {
        self.documents
            .iter()
            .filter(|d| d.is_modified())
            .map(OpenDocument::id)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::documents::SaveChoice;

    struct Ask(Option<PathBuf>);

    impl Prompter for Ask {
        fn save_changes(&mut self, _: &str) -> SaveChoice {
            SaveChoice::Save
        }
        fn save_path(&mut self, _: &str) -> Option<PathBuf> {
            self.0.clone()
        }
    }

    fn dir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("cw-app-app-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn start_has_one_new_design_in_design_workspace() {
        let app = Application::start(None);
        assert_eq!(app.documents.count(), 1);
        assert_eq!(app.layout.active_workspace(), Some(DEFAULT_WORKSPACE));
        assert!(app.layout.workspace("CAMEnvironment").is_some());
        assert!(app.modified_documents().is_empty());
    }

    #[test]
    fn save_open_and_recent_round_trip() {
        let d = dir("recent");
        let files = UserFiles::in_dir(&d);
        let mut app = Application::start(Some(files.clone()));
        let id = app.documents.active_id().unwrap();
        app.documents
            .get_mut(id)
            .unwrap()
            .design_mut()
            .add_user_parameter("len", &cw_design::ValueInput::Real(1.0), "cm", "")
            .unwrap();
        assert_eq!(app.modified_documents(), [id]);
        assert!(app.save(id, "", &mut Ask(None)).is_err());
        let path = d.join("part.c3d");
        assert!(app.save(id, "first", &mut Ask(Some(path.clone()))).unwrap());
        assert_eq!(app.recent.entries().len(), 1);
        // A plain save adds nothing.
        assert!(app.save(id, "", &mut Ask(None)).unwrap());
        assert_eq!(app.recent.entries().len(), 1);
        assert!(app.close(id, &mut Ask(None)).unwrap());
        assert_eq!(app.documents.count(), 1);
        app.activate_workspace(RENDER_WORKSPACE).unwrap();
        let again = Application::start(Some(files));
        assert_eq!(again.recent.entries().len(), 1);
        assert_eq!(again.recent.entries()[0].display_name, "part");
        let mut app = again;
        let opened = app.open(&path).unwrap();
        assert_eq!(app.documents.active_id(), Some(opened));
        assert_eq!(app.recent_shown().len(), 1);
        assert!(app.undo().is_ok());
        app.store_user_files().unwrap();
        assert!(d.join(preferences::OPTIONS_FILE).is_file());
    }

    #[test]
    fn workspace_follows_the_active_document() {
        let mut app = Application::start(None);
        let a = app.documents.active_id().unwrap();
        app.activate_workspace(RENDER_WORKSPACE).unwrap();
        let b = app.new_design();
        assert_eq!(app.layout.active_workspace(), Some(DEFAULT_WORKSPACE));
        app.documents.activate(a).unwrap();
        app.sync_workspace();
        assert_eq!(app.layout.active_workspace(), Some(RENDER_WORKSPACE));
        assert!(app.activate_workspace("NoSuchEnvironment").is_err());
        assert_eq!(crate::error::last_error().0, 4);
        let _ = b;
    }
}
