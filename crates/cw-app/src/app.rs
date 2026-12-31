//! The application: open documents, recent files, preferences, the user-interface layout,
//! shortcuts and commands, and the local file workflow that joins them (core-app-ui.md §5.1,
//! §5.2; ui-commands-file-io.md §3, §11.1).
//!
//! Start-up reads the preferences and the recent-files list from the configuration folder,
//! builds the default layout and shortcuts, and opens one new design. The user's options are
//! written back when they change and when the application closes.
//!
//! What adds a recent entry: opening a file, the first save of a never-saved document and
//! every save-as (§5.2). The entry id is the design's creation id. The list is written when
//! the application closes ([`Application::store_user_files`]).
//!
//! The recent list is `MRU.xml` in the data folder: a `Documents` root with one `Document`
//! element per entry, most recent first, carrying `Path`, `Pinned`, `DisplayName` and
//! `DocumentGUID` (the id) in that order. On reading, `DisplayName` and `DocumentGUID` may be
//! missing.

use std::path::{Path, PathBuf};

use cw_design::{Design, DesignType, NewDesignOptions};

use crate::camera::SceneOrientation;
use crate::commands::{CommandDefinitions, CommandManager};
use crate::documents::{
    DEFAULT_WORKSPACE, DocId, Documents, OpenDocument, Prompter, RENDER_WORKSPACE,
};
use crate::error::{AppError, AppResult, api};
use crate::preferences::{self, Preferences, Z_UP_ORIENTATION};
use crate::recent::{RecentEntry, RecentFiles};
use crate::shortcuts::HotKeys;
use crate::toolbars::Layout;
use crate::uitree::{DEFAULT_LAYOUT, parse};

/// The name of the recent-files list in the data folder.
pub const RECENT_FILE: &str = "MRU.xml";

/// The nesting settings file, in the data folder.
pub const NESTING_SETTINGS_FILE: &str = "nesting-settings.json";

/// The native workspaces: (environment id, name, product type, asset toolbar).
pub const NATIVE_WORKSPACES: [(&str, &str, &str, &str); 6] = [
    (
        DEFAULT_WORKSPACE,
        "Design",
        "DesignProductType",
        "FusionAssetType",
    ),
    (
        RENDER_WORKSPACE,
        "Render",
        "DesignProductType",
        "FusionAssetType",
    ),
    (
        "CAMEnvironment",
        "Manufacture",
        "CAMProductType",
        "CAMAssetType",
    ),
    (
        "FusionDocumentationEnvironment",
        "Drawing",
        "FusionDrawingProductType",
        "FusionDrawingAssetType",
    ),
    (
        "Publisher3DEnvironment",
        "Animation",
        "AnimationProductType",
        "AnimationAssetType",
    ),
    (
        "SimulationEnvironment",
        "Simulation",
        "SimStudiesProductType",
        "SimulationToolbar",
    ),
];

/// Where the application keeps the user's files.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UserFiles {
    /// The options file.
    pub preferences: PathBuf,
    /// The recent-files list.
    pub recent: PathBuf,
    /// The nesting settings: remembered property values and entered quantities.
    pub nesting: PathBuf,
}

impl UserFiles {
    /// The files inside one folder (for tests and portable setups).
    #[must_use]
    pub fn in_dir(dir: &Path) -> Self {
        Self {
            preferences: dir.join(preferences::OPTIONS_FILE),
            recent: dir.join(RECENT_FILE),
            nesting: dir.join(NESTING_SETTINGS_FILE),
        }
    }

    /// The user's files: the options in the configuration folder, the recent list and the
    /// nesting settings in the data folder. `None` when neither folder can be found.
    #[must_use]
    pub fn for_user() -> Option<Self> {
        let data = preferences::data_dir()?;
        Some(Self {
            preferences: preferences::config_dir()?.join(preferences::OPTIONS_FILE),
            recent: data.join(RECENT_FILE),
            nesting: data.join(NESTING_SETTINGS_FILE),
        })
    }
}

/// Reads a recent-files list; a missing or unreadable file gives an empty list.
#[must_use]
pub fn load_recent(path: &Path) -> RecentFiles {
    use xml::reader::{EventReader, XmlEvent};
    let Ok(file) = std::fs::File::open(path) else {
        return RecentFiles::new();
    };
    let mut newest_first = Vec::new();
    for event in EventReader::new(std::io::BufReader::new(file)) {
        match event {
            Ok(XmlEvent::StartElement {
                name, attributes, ..
            }) if name.local_name == "Document" => {
                let get = |key: &str| {
                    attributes
                        .iter()
                        .find(|a| a.name.local_name == key)
                        .map(|a| a.value.clone())
                };
                let Some(path) = get("Path") else {
                    continue;
                };
                newest_first.push(RecentEntry {
                    id: get("DocumentGUID").unwrap_or_default(),
                    display_name: get("DisplayName").unwrap_or_default(),
                    pinned: get("Pinned")
                        .is_some_and(|v| v.eq_ignore_ascii_case("true") || v == "1"),
                    path: PathBuf::from(path),
                });
            }
            Ok(_) => {}
            Err(_) => break,
        }
    }
    newest_first.reverse();
    RecentFiles::from_entries(newest_first)
}

fn xml_attr(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            '\n' => out.push_str("&#10;"),
            '\r' => out.push_str("&#13;"),
            '\t' => out.push_str("&#9;"),
            c => out.push(c),
        }
    }
    out
}

/// Writes a recent-files list (the whole list, most recent first).
///
/// # Errors
/// The I/O error when the file cannot be written.
pub fn store_recent(recent: &RecentFiles, path: &Path) -> std::io::Result<()> {
    let mut text = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Documents>\n");
    for e in recent.entries().iter().rev() {
        text.push_str(&format!(
            "  <Document Path=\"{}\" Pinned=\"{}\" DisplayName=\"{}\" DocumentGUID=\"{}\"/>\n",
            xml_attr(&e.path.to_string_lossy()),
            e.pinned,
            xml_attr(&e.display_name),
            xml_attr(&e.id),
        ));
    }
    text.push_str("</Documents>\n");
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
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

fn new_design_of(direct: bool, units: cw_design::units::DefaultUnitsPreferences) -> Design {
    Design::new(NewDesignOptions {
        design_type: if direct {
            DesignType::Direct
        } else {
            DesignType::Parametric
        },
        units,
        ..NewDesignOptions::default()
    })
}

/// The layout files left out by default: the newer toolbar set, which the application
/// keeps switched off (the classic toolbars are the ones shown).
pub const SKIPPED_LAYOUT_FILES: [&str; 1] = ["Commands/Toolbars-new"];

/// The default layout with the native workspaces.
#[must_use]
pub fn default_layout() -> Layout {
    let mut layout = Layout::from_layout(&parse(DEFAULT_LAYOUT), &SKIPPED_LAYOUT_FILES);
    for (id, name, product, asset) in NATIVE_WORKSPACES {
        layout.add_native_workspace(id, name, product, asset);
    }
    layout
}

impl Application {
    /// Starts the application with the user's files (none: defaults, nothing written) and
    /// one new design. With files, the nesting settings are loaded from and kept in theirs.
    #[must_use]
    pub fn start(files: Option<UserFiles>) -> Self {
        let (preferences, recent) = files.as_ref().map_or_else(
            || (Preferences::default(), RecentFiles::new()),
            |f| (Preferences::load(&f.preferences), load_recent(&f.recent)),
        );
        if let Some(f) = &files {
            cw_cam::nesting::settings::attach(Some(f.nesting.clone()));
        }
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
        self.documents.new_units = self.preferences.default_units;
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
        new_design_of(
            self.new_designs_are_direct(),
            self.preferences.default_units,
        )
    }

    /// File → New Design: a new design, made active in the Design workspace.
    pub fn new_design(&mut self) -> DocId {
        let design = self.new_design_value();
        let id = self.documents.add(design);
        self.sync_workspace();
        id
    }

    /// Activates the workspace the active document uses, and binds reopened drawings to
    /// open designs back at the revision they show.
    pub fn sync_workspace(&mut self) {
        let ws = self
            .documents
            .active()
            .map_or_else(|| DEFAULT_WORKSPACE.to_owned(), |d| d.workspace.clone());
        let _ = self.layout.activate_workspace(&ws, &|_| true);
        // a reopened drawing whose design is now back at the revision it shows is bound to
        // it, whichever document became active
        self.bind_open_sources();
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
            if self
                .documents
                .active()
                .is_some_and(|d| d.electronics.is_some())
            {
                return Err(AppError::bad_call("select the electronics tab directly"));
            }
            if self
                .documents
                .active()
                .is_some_and(|doc| doc.drawing.is_some())
                != (id == crate::chrome::DRAWING_WORKSPACE)
            {
                return Err(AppError::bad_call(
                    "activate a document of the requested workspace",
                ));
            }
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
            self.bind_open_sources();
            self.remember(id);
            self.sync_workspace();
            Ok(id)
        })
    }

    /// Opens a recovered document, named as it was: on its own file when that file still
    /// exists and is not open (saving writes a new version there), otherwise unsaved.
    ///
    /// # Errors
    /// The design layer's error when the backup cannot be read.
    pub fn recover(&mut self, entry: &crate::recovery::RecoveryEntry) -> AppResult<DocId> {
        api(|| {
            if crate::electronics::kind(&entry.file).is_some() {
                let mut file = crate::electronics::Product::open(&entry.file, true)?;
                file.path = entry
                    .original
                    .as_ref()
                    .filter(|p| {
                        p.is_file() && !self.documents.iter().any(|d| d.path() == Some(p.as_path()))
                    })
                    .cloned();
                let id = self.documents.add_electronics(file, &entry.name);
                if let Some(d) = self.documents.get_mut(id) {
                    d.recovered = true;
                }
                self.sync_workspace();
                return Ok(id);
            }
            if crate::drafting::native(&entry.file) {
                let (drawing, kind) = cw_drawing::drawing::Drawing::open(&entry.file)?;
                let mut product = crate::drafting::Product::new(drawing, None, None);
                product.template = kind == cw_drawing::persistence::FileKind::Template;
                product.path = entry
                    .original
                    .as_ref()
                    .filter(|p| {
                        p.is_file() && !self.documents.iter().any(|d| d.path() == Some(p.as_path()))
                    })
                    .cloned();
                let id = self.documents.add_drawing(product, &entry.name);
                if let Some(tab) = self.documents.get_mut(id) {
                    tab.recovered = true;
                }
                // bound to its design when that is open, as on Open
                self.bind_open_sources();
                self.sync_workspace();
                return Ok(id);
            }
            let mut doc = crate::recovery::Recovery::load(entry)?;
            // A recovered copy of a file opens on that file, so saving it writes a new
            // version there; a file that is gone or already open leaves it unsaved.
            if let Some(path) = entry.original.as_deref()
                && path.is_file()
                && !self.documents.iter().any(|d| d.path() == Some(path))
                && let Ok(mut on_file) = cw_design::Document::open(path)
            {
                on_file.restore_contents(doc);
                doc = on_file;
            }
            let reopened = doc.path().is_some();
            let id = self.documents.add_recovered(doc, &entry.name);
            if !reopened && let Some(d) = self.documents.get_mut(id) {
                d.recovered_from.clone_from(&entry.original);
            }
            self.sync_workspace();
            Ok(id)
        })
    }

    fn remember(&mut self, id: DocId) {
        if let Some(d) = self.documents.get(id)
            && let Some(path) = d.path()
        {
            let (cid, name, path) = (
                d.creation_id().to_owned(),
                d.name().to_owned(),
                path.to_path_buf(),
            );
            self.recent.add(&cid, &path, &name);
        }
    }

    /// File → Save: a saved document gets a new version; a never-saved one asks for a file
    /// (`None` from `prompter` cancels with code 3).
    ///
    /// # Errors
    /// As [`Documents::save`] and [`Documents::save_as`].
    pub fn save(
        &mut self,
        id: DocId,
        description: &str,
        prompter: &mut dyn Prompter,
    ) -> AppResult<bool> {
        api(|| {
            let d = self
                .documents
                .get(id)
                .ok_or_else(|| AppError::deleted("the document is closed"))?;
            if d.is_saved() {
                return self.documents.save(id, description);
            }
            let path = d
                .recovered_from
                .clone()
                .or_else(|| d.suggested_path(prompter))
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
            let units = self.preferences.default_units;
            let first = self
                .documents
                .close(id, true, prompter, &move || new_design_of(direct, units))?;
            if let (Some(path), Some(cid)) = (first, creation) {
                let name = path
                    .file_stem()
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_default();
                self.recent.add(&cid, &path, &name);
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
            let done = self
                .documents
                .active_mut()
                .ok_or_else(|| AppError::bad_call("no document is open"))?
                .undo()?;
            // a drawing step that brings back a reopened state is bound again when its
            // design is open at the revision it shows
            self.bind_open_sources();
            Ok(done)
        })
    }

    /// Edit → Redo on the active document.
    ///
    /// # Errors
    /// Code 3 with no active document; the design's failure otherwise.
    pub fn redo(&mut self) -> AppResult<bool> {
        api(|| {
            let done = self
                .documents
                .active_mut()
                .ok_or_else(|| AppError::bad_call("no document is open"))?
                .redo()?;
            // a drawing step that brings back a reopened state is bound again when its
            // design is open at the revision it shows
            self.bind_open_sources();
            Ok(done)
        })
    }

    /// The recent files the menu shows.
    pub fn recent_shown(&mut self) -> Vec<RecentEntry> {
        self.recent.shown(&Path::exists)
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
    fn default_layout_uses_the_classic_toolbars() {
        let layout = default_layout();
        let qat = layout.toolbar("QAT").unwrap();
        assert_eq!(qat.controls.item(0).unwrap().id(), "ShowFusionHomeCmd");
        let right = layout.toolbar("QATRight").unwrap();
        assert!(
            right
                .controls
                .item_by_id("UserDisplayNameCommand")
                .is_some()
        );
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
        let first = app.recent.entries()[0].id.clone();
        app.recent.set_pinned(&first, true);
        app.store_user_files().unwrap();
        let again = Application::start(Some(files));
        assert!(again.recent.entries()[0].pinned);
        assert_eq!(again.recent.entries().len(), 1);
        assert_eq!(again.recent.entries()[0].display_name, "part");
        let mut app = again;
        let opened = app.open(&path).unwrap();
        assert_eq!(app.documents.active_id(), Some(opened));
        assert_eq!(app.recent_shown().len(), 1);
        assert!(app.undo().is_ok());
        app.store_user_files().unwrap();
        assert!(d.join(preferences::OPTIONS_FILE).is_file());
        // the nesting settings are kept in the user's files
        let mut props = std::collections::BTreeMap::new();
        cw_cam::nesting::model::write_double(&mut props, false, "AppTest", "kept", 4.5);
        let stored = std::fs::read_to_string(d.join(NESTING_SETTINGS_FILE)).unwrap();
        assert!(stored.contains("\"AppTest.kept\": 4.5"), "{stored}");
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

    #[test]
    fn recent_list_file_layout() {
        let d = dir("mru");
        let path = d.join(RECENT_FILE);
        let mut r = RecentFiles::new();
        r.add("id-a", Path::new("a&b.c3d"), "A \"quoted\"");
        r.add("id-b", Path::new("b.c3d"), "B");
        r.set_pinned("id-a", true);
        store_recent(&r, &path).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        let b_at = text.find("id-b").unwrap();
        let a_at = text.find("id-a").unwrap();
        assert!(b_at < a_at, "most recent first");
        assert!(text.contains(
            "<Document Path=\"b.c3d\" Pinned=\"false\" DisplayName=\"B\" DocumentGUID=\"id-b\"/>"
        ));
        let back = load_recent(&path);
        assert_eq!(back.entries(), r.entries());
        std::fs::write(&path, "<Documents><Document Path=\"x.c3d\"/></Documents>").unwrap();
        let bare = load_recent(&path);
        assert_eq!(bare.entries().len(), 1);
        assert_eq!(bare.entries()[0].id, "");
        assert!(load_recent(&d.join("missing.xml")).entries().is_empty());
    }
}
