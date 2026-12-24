//! The script-management API objects: `Scripts`, `Script` and `APIPreferences`.
//!
//! Every member runs at the API boundary: an outermost call clears the last error, and a
//! failure records it (code 3 for a bad argument or a wrong state, code 2 for an internal
//! inconsistency) before returning the error.
//!
//! **`Scripts`** lists every known program, hidden ones included, in ascending entry-path
//! order. `item` past the end is a code-3 error naming the index. `itemsByName` rejects an
//! empty name and matches names ignoring case. `itemByPath` takes the program folder (not
//! the entry file), compares it as a path with each record's folder, and gives null for no
//! match, the empty path included; only a missing argument is an error.
//!
//! **`Script`** reads its program's record by entry path. `run` never fails: a running
//! program is left alone; otherwise the run context is stored and the program runs now
//! (`waitForFinish`) or at the next idle turn, and the result is true either way. `stop` on
//! a program that is not running is true; otherwise it is the host's stop result.

use std::path::Path;
use std::rc::Rc;

use crate::context::RunStopContext;
use crate::enums::{
    LocationType, OperatingSystem, ProgrammingLanguage, ScriptKind, ScriptSourceLocation,
};
use crate::error::{AddinError, AddinResult, api};
use crate::manager::{ScriptManager, ScriptRecord};
use crate::paths::EntryPath;

pub use crate::manager::SharedManager;

/// `cw.core.Scripts`.
#[derive(Clone, Debug)]
pub struct Scripts {
    manager: SharedManager,
}

impl Scripts {
    /// The collection over a manager.
    #[must_use]
    pub fn new(manager: SharedManager) -> Self {
        Self { manager }
    }

    /// The shared manager.
    #[must_use]
    pub fn manager(&self) -> &SharedManager {
        &self.manager
    }

    fn script(&self, entry: EntryPath) -> Script {
        Script {
            manager: Rc::clone(&self.manager),
            entry,
        }
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.manager.borrow().count()
    }

    /// `item(index)`: an index at or past `count` is a code-3 error naming the index.
    pub fn item(&self, index: usize) -> AddinResult<Script> {
        api(|| {
            let entry = self
                .manager
                .borrow()
                .records()
                .nth(index)
                .map(|record| record.entry.clone())
                .ok_or_else(|| {
                    AddinError::bad_call(format!("there is no program at index {index}"))
                })?;
            Ok(self.script(entry))
        })
    }

    /// `itemsByName(name)`: every program whose name equals `name` ignoring case; an
    /// empty name is a code-3 error.
    pub fn items_by_name(&self, name: &str) -> AddinResult<Vec<Script>> {
        api(|| {
            if name.is_empty() {
                return Err(AddinError::bad_call("the program name is empty"));
            }
            let wanted = name.to_lowercase();
            let entries: Vec<EntryPath> = self
                .manager
                .borrow()
                .records()
                .filter(|record| record.name().to_lowercase() == wanted)
                .map(|record| record.entry.clone())
                .collect();
            Ok(entries
                .into_iter()
                .map(|entry| self.script(entry))
                .collect())
        })
    }

    /// `itemByPath(folderPath)`: the program whose folder is `folder_path`; `None` as the
    /// argument (a null) is a code-3 error, no match is `Ok(None)`.
    pub fn item_by_path(&self, folder_path: Option<&str>) -> AddinResult<Option<Script>> {
        api(|| {
            let folder = folder_path
                .ok_or_else(|| AddinError::bad_call("the program folder path is missing"))?;
            if folder.is_empty() {
                return Ok(None);
            }
            let wanted = Path::new(folder);
            let entry = self
                .manager
                .borrow()
                .records()
                .find(|record| record.entry.folder() == wanted)
                .map(|record| record.entry.clone());
            Ok(entry.map(|entry| self.script(entry)))
        })
    }

    /// `addExisting(scriptFolderPath)`: links the program in a folder; a null argument is
    /// a code-3 error (see [`ScriptManager::add_existing`] for the rest).
    pub fn add_existing(&self, folder_path: Option<&str>) -> AddinResult<Script> {
        api(|| {
            let folder = folder_path
                .ok_or_else(|| AddinError::bad_call("the program folder path is missing"))?;
            let entry = self.manager.borrow_mut().add_existing(Path::new(folder))?;
            Ok(self.script(entry))
        })
    }
}

/// `cw.core.Script`.
#[derive(Clone, Debug)]
pub struct Script {
    manager: SharedManager,
    entry: EntryPath,
}

impl PartialEq for Script {
    fn eq(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.manager, &other.manager) && self.entry == other.entry
    }
}

/// The code-3 error of a `Script` whose program is not in the table (it was unlinked,
/// unloaded or never re-registered). The object keeps only the entry path, so it works
/// again once that path is registered again.
fn missing(entry: &EntryPath) -> AddinError {
    AddinError::bad_call(format!(
        "the program at {entry} could not be found; it may have been deleted"
    ))
}

impl Script {
    /// The program at `entry` of a manager.
    #[must_use]
    pub fn new(manager: SharedManager, entry: EntryPath) -> Self {
        Self { manager, entry }
    }

    /// The program's entry path.
    #[must_use]
    pub fn entry(&self) -> &EntryPath {
        &self.entry
    }

    fn read<R>(&self, member: impl FnOnce(&ScriptRecord) -> AddinResult<R>) -> AddinResult<R> {
        api(|| {
            let manager = self.manager.borrow();
            let record = manager
                .record(&self.entry)
                .ok_or_else(|| missing(&self.entry))?;
            member(record)
        })
    }

    /// `name`: the stored name.
    pub fn name(&self) -> AddinResult<String> {
        self.read(|record| Ok(record.name().to_owned()))
    }

    /// `id`: the manifest `id`, verbatim.
    pub fn id(&self) -> AddinResult<String> {
        self.read(|record| Ok(record.manifest.id.clone()))
    }

    /// `folder`: the program folder's full path, the parent of the stored entry path. It
    /// needs no table lookup, so it keeps working after the program left the table.
    pub fn folder(&self) -> AddinResult<String> {
        api(|| Ok(self.entry.folder().to_string_lossy().into_owned()))
    }

    /// `description`.
    pub fn description(&self) -> AddinResult<String> {
        self.read(|record| Ok(record.manifest.description.clone()))
    }

    /// `author`.
    pub fn author(&self) -> AddinResult<String> {
        self.read(|record| Ok(record.manifest.author.clone()))
    }

    /// `version`.
    pub fn version(&self) -> AddinResult<String> {
        self.read(|record| Ok(record.manifest.version.clone()))
    }

    /// `isAddIn`.
    pub fn is_add_in(&self) -> AddinResult<bool> {
        self.read(|record| Ok(record.kind() == ScriptKind::AddIn))
    }

    /// `isRunOnStartup`.
    pub fn is_run_on_startup(&self) -> AddinResult<bool> {
        self.read(|record| Ok(record.run_on_startup))
    }

    /// `isRunOnStartup = value`: add-ins only; always rewrites the per-user list.
    pub fn set_is_run_on_startup(&self, value: bool) -> AddinResult<()> {
        api(|| {
            self.manager
                .borrow_mut()
                .set_run_on_startup(&self.entry, value)
        })
    }

    /// `isRunning`.
    pub fn is_running(&self) -> AddinResult<bool> {
        api(|| Ok(self.manager.borrow().is_running(&self.entry)))
    }

    /// `run(waitForFinish)`: always true (see the module documentation). The table lookup
    /// comes first, so a program that left the table is a code-3 error even while it
    /// still runs.
    pub fn run(&self, wait_for_finish: bool) -> AddinResult<bool> {
        api(|| {
            {
                let mut manager = self.manager.borrow_mut();
                if manager.record(&self.entry).is_none() {
                    return Err(missing(&self.entry));
                }
                if manager.is_running(&self.entry) {
                    return Ok(true);
                }
                manager.set_context(RunStopContext::api_run());
                if !wait_for_finish {
                    manager.queue_run(self.entry.clone());
                    return Ok(true);
                }
            }
            // The program runs without the manager held, so its own code can use the API.
            ScriptManager::run_shared(&self.manager, &self.entry);
            Ok(true)
        })
    }

    /// `stop()`: true when not running, otherwise the host's stop result.
    pub fn stop(&self) -> AddinResult<bool> {
        api(|| {
            {
                let mut manager = self.manager.borrow_mut();
                if !manager.is_running(&self.entry) {
                    return Ok(true);
                }
                manager.set_context(RunStopContext::api_stop());
            }
            Ok(ScriptManager::stop_shared(&self.manager, &self.entry))
        })
    }

    /// `isVisible`: the inverse of the removed flag.
    pub fn is_visible(&self) -> AddinResult<bool> {
        self.read(|record| Ok(!record.is_removed))
    }

    /// `isVisible = value`.
    pub fn set_is_visible(&self, value: bool) -> AddinResult<()> {
        api(|| ScriptManager::set_visible_shared(&self.manager, &self.entry, value))
    }

    /// `edit()`.
    pub fn edit(&self) -> AddinResult<bool> {
        api(|| self.manager.borrow().edit(&self.entry))
    }

    /// `programmingLanguage`.
    pub fn programming_language(&self) -> AddinResult<ProgrammingLanguage> {
        self.read(|record| Ok(record.host_type.language()))
    }

    /// `targetOperatingSystem`: the manifest `supportedOS` mapped by
    /// [`OperatingSystem::from_supported_os`]; an unknown text (the empty one included) is
    /// a code-3 error.
    pub fn target_operating_system(&self) -> AddinResult<OperatingSystem> {
        self.read(|record| OperatingSystem::from_supported_os(&record.manifest.supported_os))
    }

    /// `isInternal`: delivered with the application (location type 4).
    pub fn is_internal(&self) -> AddinResult<bool> {
        self.read(|record| Ok(record.location == LocationType::INTERNAL))
    }

    /// `isEditable`: the manifest `editEnabled`; see [`ScriptManager::is_editable`] for a
    /// program that left the table (never an error).
    pub fn is_editable(&self) -> AddinResult<bool> {
        api(|| Ok(self.manager.borrow().is_editable(&self.entry)))
    }

    /// `manifestContent`: the text of the `.manifest` file beside the stored entry path,
    /// read from disk on every call and returned unchanged. It needs no table lookup; a
    /// missing, unreadable or empty file is a code-3 error.
    pub fn manifest_content(&self) -> AddinResult<String> {
        api(|| {
            let path = self
                .entry
                .folder()
                .join(format!("{}.manifest", self.entry.name()));
            match std::fs::read_to_string(&path) {
                Ok(text) if !text.is_empty() => Ok(text),
                _ => Err(AddinError::bad_call(format!(
                    "the manifest {} could not be read",
                    path.display()
                ))),
            }
        })
    }

    /// `isFavorite`.
    pub fn is_favorite(&self) -> AddinResult<bool> {
        self.read(|record| Ok(record.is_favorite))
    }

    /// `isFavorite = value`: rewrites the per-user list only on a change; true.
    pub fn set_is_favorite(&self, value: bool) -> AddinResult<bool> {
        api(|| self.manager.borrow_mut().set_favorite(&self.entry, value))
    }

    /// `location`; an unknown stored location is a code-2 error.
    pub fn location(&self) -> AddinResult<ScriptSourceLocation> {
        self.read(|record| record.location.api_location())
    }

    /// `unlink()`: linked programs only.
    pub fn unlink(&self) -> AddinResult<bool> {
        api(|| self.manager.borrow_mut().unlink(&self.entry))
    }

    /// `iconFilename`.
    pub fn icon_filename(&self) -> AddinResult<String> {
        self.read(|record| Ok(record.manifest.icon_filename.clone()))
    }

    /// `helpFilename`.
    pub fn help_filename(&self) -> AddinResult<String> {
        self.read(|record| Ok(record.manifest.help_filename.clone()))
    }

    /// `appStoreURL`: the product answers the store page from the online store service,
    /// but only for a program that lives in a store bundle (stored location 1); every
    /// other program answers with an empty string and no fetch. This build has no store
    /// service, so the answer is empty for every program.
    pub fn app_store_url(&self) -> AddinResult<String> {
        self.read(|record| {
            // The product fetches the store page from the online store service only for
            // a store-bundle program; this build has no store service, so no program
            // has a page.
            let _ = record.location == LocationType::APP_STORE_BUNDLE;
            Ok(String::new())
        })
    }
}

/// `cw.core.APIPreferences`. Languages are kept as their stored numbers so that a value
/// outside the enum (a damaged settings file) is reported by the getter.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ApiPreferences {
    default_script_language: i32,
    default_add_in_language: i32,
    default_path: String,
    debugging_port: i32,
    developer_tools_enabled: bool,
}

impl ApiPreferences {
    /// The defaults: both languages `PromptForLanguage`, the programs folder `default_path`,
    /// port 9000, developer tools off.
    #[must_use]
    pub fn new(default_path: impl Into<String>) -> Self {
        Self {
            default_script_language: ProgrammingLanguage::PromptForLanguage.value(),
            default_add_in_language: ProgrammingLanguage::PromptForLanguage.value(),
            default_path: default_path.into(),
            debugging_port: crate::manager::DEFAULT_DEBUG_PORT,
            developer_tools_enabled: false,
        }
    }

    /// Preferences restored from stored values, kept as they are.
    #[must_use]
    pub fn from_stored(
        default_script_language: i32,
        default_add_in_language: i32,
        default_path: impl Into<String>,
        debugging_port: i32,
        developer_tools_enabled: bool,
    ) -> Self {
        Self {
            default_script_language,
            default_add_in_language,
            default_path: default_path.into(),
            debugging_port,
            developer_tools_enabled,
        }
    }

    fn language(value: i32) -> AddinResult<ProgrammingLanguage> {
        api(|| {
            ProgrammingLanguage::from_value(value).ok_or_else(|| {
                AddinError::bad_call(format!("the stored language {value} is not a language"))
            })
        })
    }

    fn checked_language(value: i32) -> AddinResult<i32> {
        api(|| {
            ProgrammingLanguage::from_value(value)
                .map(ProgrammingLanguage::value)
                .ok_or_else(|| AddinError::bad_call(format!("{value} is not a language")))
        })
    }

    /// `defaultScriptLanguage`.
    pub fn default_script_language(&self) -> AddinResult<ProgrammingLanguage> {
        Self::language(self.default_script_language)
    }

    /// `defaultScriptLanguage = value`: 0 to 3; anything else is code 3.
    pub fn set_default_script_language(&mut self, value: i32) -> AddinResult<()> {
        self.default_script_language = Self::checked_language(value)?;
        Ok(())
    }

    /// `defaultAddInLanguage`.
    pub fn default_add_in_language(&self) -> AddinResult<ProgrammingLanguage> {
        Self::language(self.default_add_in_language)
    }

    /// `defaultAddInLanguage = value`: 0 to 3; anything else is code 3.
    pub fn set_default_add_in_language(&mut self, value: i32) -> AddinResult<()> {
        self.default_add_in_language = Self::checked_language(value)?;
        Ok(())
    }

    /// `defaultPathForScriptsAndAddIns`.
    #[must_use]
    pub fn default_path_for_scripts_and_add_ins(&self) -> &str {
        &self.default_path
    }

    /// `defaultPathForScriptsAndAddIns = path`: a missing argument, a path that does not
    /// exist and a path that is not a folder are code 3; nothing is created. The manager's
    /// programs folder follows the new value.
    pub fn set_default_path_for_scripts_and_add_ins(
        &mut self,
        path: Option<&str>,
        manager: &mut ScriptManager,
    ) -> AddinResult<()> {
        api(|| {
            let path = path.ok_or_else(|| AddinError::bad_call("the folder path is missing"))?;
            if !Path::new(path).is_dir() {
                return Err(AddinError::bad_call(format!(
                    "{path} is not an existing folder"
                )));
            }
            self.default_path = path.to_owned();
            let mut paths = manager.paths().clone();
            paths.default_programs = path.into();
            manager.set_paths(paths);
            Ok(())
        })
    }

    /// `debuggingPort`.
    #[must_use]
    pub const fn debugging_port(&self) -> i32 {
        self.debugging_port
    }

    /// `debuggingPort = value`: a negative value is code 3; there is no upper bound. The
    /// manager's launch configurations follow the new value.
    pub fn set_debugging_port(
        &mut self,
        value: i32,
        manager: &mut ScriptManager,
    ) -> AddinResult<()> {
        api(|| {
            if value < 0 {
                return Err(AddinError::bad_call(
                    "the debugging port cannot be negative",
                ));
            }
            self.debugging_port = value;
            manager.set_debug_port(value);
            Ok(())
        })
    }

    /// `isDeveloperToolsEnabled`.
    #[must_use]
    pub const fn is_developer_tools_enabled(&self) -> bool {
        self.developer_tools_enabled
    }

    /// `isDeveloperToolsEnabled = value`.
    pub fn set_is_developer_tools_enabled(&mut self, value: bool) {
        self.developer_tools_enabled = value;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::discovery::ScanScope;
    use crate::error::{ErrorCode, last_error};
    use crate::manager::tests::{Fixture, Script as Behaviour};

    fn shared(fixture: Fixture) -> (tempfile::TempDir, Scripts) {
        let Fixture { dir, manager, .. } = fixture;
        (dir, Scripts::new(Rc::new(std::cell::RefCell::new(manager))))
    }

    #[test]
    fn collection_order_index_errors_and_names() {
        let mut fixture = Fixture::new();
        fixture.add_program("Beta", "addin", Behaviour::default());
        fixture.add_program("alpha", "script", Behaviour::default());
        fixture.write_program(
            &fixture.dir.path().join("other"),
            "BETA",
            r#"{"product": "Fusion", "type": "script"}"#,
            Behaviour::default(),
        );
        let other_root = fixture.dir.path().join("other");
        fixture.scan(&other_root, LocationType::USER);
        let (_dir, scripts) = shared(fixture);
        assert_eq!(scripts.count(), 3);
        let names: Vec<String> = (0..3)
            .map(|index| scripts.item(index).unwrap().name().unwrap())
            .collect();
        // Ascending entry path: the `other` folder sorts before `programs`; upper case
        // before lower case.
        assert_eq!(names, ["BETA", "Beta", "alpha"]);
        let error = scripts.item(3).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        assert!(error.message().contains('3'));
        assert_eq!(last_error().0, 3);
        assert_eq!(scripts.items_by_name("beta").unwrap().len(), 2);
        assert!(scripts.items_by_name("gamma").unwrap().is_empty());
        assert_eq!(
            scripts.items_by_name("").unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    #[test]
    fn item_by_path_takes_the_folder() {
        let mut fixture = Fixture::new();
        let entry = fixture.add_program("Panel", "addin", Behaviour::default());
        let (_dir, scripts) = shared(fixture);
        let folder = entry.folder().to_string_lossy().into_owned();
        let found = scripts.item_by_path(Some(&folder)).unwrap().unwrap();
        assert_eq!(found.entry(), &entry);
        assert_eq!(
            scripts
                .item_by_path(Some(&format!("{folder}/")))
                .unwrap()
                .unwrap()
                .entry(),
            &entry
        );
        assert!(
            scripts
                .item_by_path(Some(entry.as_str()))
                .unwrap()
                .is_none()
        );
        assert!(scripts.item_by_path(Some("")).unwrap().is_none());
        assert_eq!(
            scripts.item_by_path(None).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            scripts.add_existing(None).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    #[test]
    fn script_members() {
        let mut fixture = Fixture::new();
        let root = fixture.manager.paths().user_addins();
        fixture.write_program(
            &root,
            "Panel",
            r#"{"product": "Fusion", "type": "addin", "id": "{X}", "author": "Ann",
                "version": "2.0", "description": {"": "Shows a panel"},
                "supportedOS": "windows|mac|linux", "editEnabled": false}"#,
            Behaviour::default(),
        );
        fixture.manager.load(ScanScope::Full);
        let (_dir, scripts) = shared(fixture);
        let script = scripts.item(0).unwrap();
        assert_eq!(script.name().unwrap(), "Panel");
        assert_eq!(script.id().unwrap(), "{X}");
        assert_eq!(script.author().unwrap(), "Ann");
        assert_eq!(script.version().unwrap(), "2.0");
        assert_eq!(script.description().unwrap(), "Shows a panel");
        assert!(script.is_add_in().unwrap());
        assert!(!script.is_editable().unwrap());
        assert!(!script.is_internal().unwrap());
        assert_eq!(
            script.target_operating_system().unwrap(),
            OperatingSystem::WindowsAndMac
        );
        assert_eq!(
            script.programming_language().unwrap(),
            ProgrammingLanguage::Python
        );
        assert_eq!(
            script.location().unwrap(),
            ScriptSourceLocation::UserDefined
        );
        assert!(
            script
                .manifest_content()
                .unwrap()
                .contains("\"id\": \"{X}\"")
        );
        assert!(script.folder().unwrap().ends_with("/AddIns/Panel"));
        assert_eq!(script.app_store_url().unwrap(), "");
        assert!(script.is_visible().unwrap());
        assert!(!script.is_favorite().unwrap());
        assert_eq!(script.set_is_favorite(true), Ok(true));
        assert!(script.is_favorite().unwrap());
        script.set_is_run_on_startup(true).unwrap();
        assert!(script.is_run_on_startup().unwrap());
        assert_eq!(script.icon_filename().unwrap(), "");
        assert_eq!(script.help_filename().unwrap(), "");
        assert_eq!(script.unlink().unwrap_err().code(), ErrorCode::BadApiCall);
    }

    #[test]
    fn a_store_bundle_program_answers_an_empty_store_page_in_this_build() {
        let mut fixture = Fixture::new();
        // A program under the App Store root carries the store-bundle location: the one
        // location the product fetches a store page for.
        let store = fixture.manager.paths().app_store.clone();
        std::fs::create_dir_all(&store).unwrap();
        fixture.write_program(
            &store,
            "BundleTool",
            r#"{"product": "Fusion", "type": "addin"}"#,
            Behaviour::default(),
        );
        fixture.scan(&store, LocationType::APP_STORE_BUNDLE);
        let (_dir, scripts) = shared(fixture);
        let script = scripts.item(0).unwrap();
        assert_eq!(script.location().unwrap(), ScriptSourceLocation::AppStore);
        // The product answers the store page of such a program from the online store
        // service; this build has no service, so the answer is empty.
        assert_eq!(script.app_store_url().unwrap(), "");
    }

    #[test]
    fn a_missing_supported_os_raises() {
        let mut fixture = Fixture::new();
        fixture.add_program("Tool", "script", Behaviour::default());
        let (_dir, scripts) = shared(fixture);
        let script = scripts.item(0).unwrap();
        assert_eq!(
            script.target_operating_system().unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(
            script.set_is_run_on_startup(true).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
    }

    #[test]
    fn run_is_always_true_and_queues_by_default() {
        let mut fixture = Fixture::new();
        let entry = fixture.add_program(
            "Broken",
            "addin",
            Behaviour {
                fail_run: true,
                ..Behaviour::default()
            },
        );
        fixture.add_program("Panel", "addin", Behaviour::default());
        let (_dir, scripts) = shared(fixture);
        let broken = scripts.item(0).unwrap();
        assert_eq!(broken.entry(), &entry);
        assert_eq!(broken.run(true), Ok(true));
        assert!(!broken.is_running().unwrap());
        let panel = scripts.item(1).unwrap();
        assert_eq!(panel.run(false), Ok(true));
        assert!(!panel.is_running().unwrap());
        scripts.manager().borrow_mut().process_idle();
        assert!(panel.is_running().unwrap());
        // Already running: nothing happens, still true.
        assert_eq!(panel.run(true), Ok(true));
        assert_eq!(scripts.manager().borrow().last_run().len(), 2);
        assert_eq!(panel.stop(), Ok(true));
        assert!(!panel.is_running().unwrap());
        assert_eq!(panel.stop(), Ok(true));
    }

    #[test]
    fn hidden_programs_stay_listed_and_unlinked_ones_vanish() {
        let fixture = Fixture::new();
        let elsewhere = fixture.dir.path().join("elsewhere");
        let entry = fixture.write_program(
            &elsewhere,
            "Linked",
            r#"{"product": "Fusion", "type": "script"}"#,
            Behaviour::default(),
        );
        let (_dir, scripts) = shared(fixture);
        let folder = entry.folder().to_string_lossy().into_owned();
        let script = scripts.add_existing(Some(&folder)).unwrap();
        assert_eq!(script.location().unwrap(), ScriptSourceLocation::Linked);
        script.set_is_visible(false).unwrap();
        assert!(!script.is_visible().unwrap());
        assert_eq!(scripts.count(), 1);
        assert_eq!(script.unlink(), Ok(true));
        assert_eq!(scripts.count(), 0);
        assert_eq!(script.name().unwrap_err().code(), ErrorCode::BadApiCall);
    }

    #[test]
    fn a_script_that_left_the_table_keeps_its_path_members() {
        let fixture = Fixture::new();
        let elsewhere = fixture.dir.path().join("elsewhere");
        let manifest = r#"{"product": "Fusion", "type": "addin"}"#;
        let entry = fixture.write_program(&elsewhere, "Roamer", manifest, Behaviour::default());
        let (_dir, scripts) = shared(fixture);
        let folder = entry.folder().to_string_lossy().into_owned();
        let script = scripts.add_existing(Some(&folder)).unwrap();
        assert_eq!(script.run(true), Ok(true));
        assert!(script.is_running().unwrap());
        // Unlinking leaves the program running.
        assert_eq!(script.unlink(), Ok(true));
        let code = |result: AddinResult<String>| result.unwrap_err().code();
        assert_eq!(code(script.name()), ErrorCode::BadApiCall);
        assert_eq!(code(script.version()), ErrorCode::BadApiCall);
        assert_eq!(script.run(true).unwrap_err().code(), ErrorCode::BadApiCall);
        assert_eq!(script.unlink().unwrap_err().code(), ErrorCode::BadApiCall);
        assert_eq!(
            script.set_is_favorite(true).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // Members that work by path keep working.
        assert_eq!(script.folder().unwrap(), folder);
        assert!(script.is_running().unwrap());
        assert_eq!(script.manifest_content().unwrap(), manifest);
        // The live host answers isEditable; edit then fails the lookup.
        assert_eq!(script.is_editable(), Ok(true));
        assert_eq!(script.edit().unwrap_err().code(), ErrorCode::BadApiCall);
        assert_eq!(script.stop(), Ok(true));
        assert!(!script.is_running().unwrap());
        // Not running and not in the table: not editable, so edit is refused as such.
        assert_eq!(script.is_editable(), Ok(false));
        assert!(
            script
                .edit()
                .unwrap_err()
                .message()
                .contains("not editable")
        );
        assert_eq!(script.stop(), Ok(true));
        // manifestContent reads the file every time: empty or missing is an error.
        let manifest_path = entry.folder().join("Roamer.manifest");
        std::fs::write(&manifest_path, "").unwrap();
        assert_eq!(code(script.manifest_content()), ErrorCode::BadApiCall);
        std::fs::write(&manifest_path, manifest).unwrap();
        // Registering the path again revives the same object.
        scripts.add_existing(Some(&folder)).unwrap();
        assert_eq!(script.name().unwrap(), "Roamer");
        std::fs::remove_file(&manifest_path).unwrap();
        assert_eq!(code(script.manifest_content()), ErrorCode::BadApiCall);
    }

    #[test]
    fn preferences() {
        let mut fixture = Fixture::new();
        let mut preferences = ApiPreferences::new("/api");
        assert_eq!(
            preferences.default_script_language(),
            Ok(ProgrammingLanguage::PromptForLanguage)
        );
        preferences.set_default_add_in_language(3).unwrap();
        assert_eq!(
            preferences.default_add_in_language(),
            Ok(ProgrammingLanguage::TypeScript)
        );
        assert_eq!(
            preferences
                .set_default_script_language(4)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        let damaged = ApiPreferences::from_stored(9, 1, "/api", 9000, false);
        assert_eq!(
            damaged.default_script_language().unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert_eq!(preferences.debugging_port(), 9000);
        preferences
            .set_debugging_port(70_000, &mut fixture.manager)
            .unwrap();
        assert_eq!(fixture.manager.debug_port(), 70_000);
        assert!(
            preferences
                .set_debugging_port(-1, &mut fixture.manager)
                .is_err()
        );
        let folder = fixture.dir.path().join("mine");
        assert!(
            preferences
                .set_default_path_for_scripts_and_add_ins(
                    Some(&folder.to_string_lossy()),
                    &mut fixture.manager
                )
                .is_err()
        );
        assert!(!folder.exists());
        assert!(
            preferences
                .set_default_path_for_scripts_and_add_ins(None, &mut fixture.manager)
                .is_err()
        );
        std::fs::create_dir_all(&folder).unwrap();
        preferences
            .set_default_path_for_scripts_and_add_ins(
                Some(&folder.to_string_lossy()),
                &mut fixture.manager,
            )
            .unwrap();
        assert_eq!(
            preferences.default_path_for_scripts_and_add_ins(),
            folder.to_string_lossy()
        );
        assert_eq!(fixture.manager.paths().user_addins(), folder.join("AddIns"));
        assert!(!preferences.is_developer_tools_enabled());
        preferences.set_is_developer_tools_enabled(true);
        assert!(preferences.is_developer_tools_enabled());
    }
}
