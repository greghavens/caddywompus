//! The script manager: the table of known programs, the running table and the lifecycle.
//!
//! The manager is keyed by entry path (see [`EntryPath`]). It owns:
//!
//! * the record of every known program (manifest data, location, per-user flags);
//! * one host factory per host type and the running table of live hosts;
//! * the stored run/stop context, the active-program stack and the event hub;
//! * the idle task queue (queued runs) and the "last run" list (at most 10 entries).
//!
//! **Building the table** scans the roots (see [`crate::discovery`]), keeps the first
//! registration of each entry path, drops records whose entry file is gone, and then applies
//! the per-user list (see [`crate::store`]): a listed program the scan found takes the
//! stored `name`, `isRemoved`, `runOnStartup` and `isFavorite` (each only when stored; the
//! stored location is ignored); a listed program the scan did not find is read afresh and
//! added with the token's location, else the stored one, else 0, unless that location is
//! the internal or the samples one. Linked programs come back this way.
//!
//! **Run** (the worker behind every entry point): a program named exactly
//! `NativeTrackpad` never runs. When the program is not running, a host is made by the
//! factory for its host type (none registered: the run fails), its `run` is called, and the
//! host enters the running table only when the run succeeded and the program did not end
//! during it; the path joins the last-run list either way and the host's result is
//! returned. When the program is already running, the handlers it registered are released,
//! the existing host's `run` is called again, and a failure removes it from the table.
//!
//! **Stop**: a running program's host `stop` is called, the host leaves the running table
//! and every handler the program registered is released; the result is the host's result.
//! A program not in the table stops trivially (its handlers are released, the result is
//! true).
//!
//! **Start-up** reads and deletes the crash marker, then runs every program with
//! run-on-startup set in entry-path order. The program named by the marker (the one that
//! was starting when the application last died) is skipped instead: its flag is cleared
//! and saved at once and a skip notification is queued. Every other program has its path
//! written to the marker for the length of its run. The per-user list is saved at the end.
//!
//! **Shutdown** stores the closing context, takes the whole running table, calls every
//! host's `stop` in ascending entry-path order, and reports true only when every `stop`
//! returned true.

use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};
use std::fmt;
use std::path::Path;
use std::rc::Rc;

use crate::context::RunStopContext;
use crate::discovery::{BundleInfo, ScanContext, ScanReport, ScanScope, scan_all};
use crate::enums::{ENTRY_EXTENSIONS, HostType, LocationType, ScriptKind};
use crate::error::{AddinError, AddinResult, ErrorCode};
use crate::events::{CustomEvents, Event, EventHub};
use crate::hosts::{
    Console, HostEnvironment, InterpretedHost, ModuleLoader, NativeHost, ProgramSpec, RunOutcome,
    ScriptHost,
};
use crate::json::{JsonValue, to_formatted};
use crate::manifest::{Manifest, ReaderSettings, manifest_path_for, probe_manifest_file};
use crate::paths::{EntryPath, HostPaths};
use crate::store::{self, StoreLine};

/// The program name that is never run.
pub const NEVER_RUN_NAME: &str = "NativeTrackpad";

/// The number of entries the last-run list keeps.
pub const LAST_RUN_CAPACITY: usize = 10;

/// The Python debugging port used when no preference changed it.
pub const DEFAULT_DEBUG_PORT: i32 = 9000;

/// The TypeScript debugging port used when no machine option changed it.
pub const DEFAULT_TS_DEBUG_PORT: i32 = 9229;

/// What the manager knows about one program.
#[derive(Clone, Debug, PartialEq)]
pub struct ScriptRecord {
    /// The entry file.
    pub entry: EntryPath,
    /// The host type from the entry extension.
    pub host_type: HostType,
    /// The manifest.
    pub manifest: Manifest,
    /// The internal location type.
    pub location: LocationType,
    /// The store bundle it came from.
    pub bundle: Option<BundleInfo>,
    /// The stored name: the entry stem, unless the per-user list overrides it.
    pub name: String,
    /// The run-on-startup flag.
    pub run_on_startup: bool,
    /// The favourite flag.
    pub is_favorite: bool,
    /// The removed (hidden) flag.
    pub is_removed: bool,
}

impl ScriptRecord {
    /// A record for a newly found program, with the manifest's initial flags.
    #[must_use]
    pub fn new(
        entry: EntryPath,
        manifest: Manifest,
        location: LocationType,
        bundle: Option<BundleInfo>,
    ) -> Self {
        let host_type = HostType::from_extension(&entry.extension());
        let run_on_startup = manifest.run_on_startup;
        Self {
            name: entry.name(),
            entry,
            host_type,
            manifest,
            location,
            bundle,
            run_on_startup,
            is_favorite: false,
            is_removed: false,
        }
    }

    /// The program kind.
    #[must_use]
    pub fn kind(&self) -> ScriptKind {
        self.manifest.kind
    }

    /// The program name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// What a host needs to know.
    #[must_use]
    pub fn spec(&self) -> ProgramSpec {
        ProgramSpec {
            entry: self.entry.clone(),
            kind: self.kind(),
            host_type: self.host_type,
        }
    }

    fn store_line(&self) -> StoreLine {
        StoreLine {
            name: self.name.clone(),
            entry: self.entry.clone(),
            location: self.location,
            host_type: self.host_type,
            is_removed: self.is_removed,
            is_favorite: self.is_favorite,
            run_on_startup: self.run_on_startup,
        }
    }
}

/// The arguments of an application event (`ApplicationEventArgs`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ApplicationEventArgs {
    /// The name of the event that fired.
    pub event_name: String,
}

/// The manager shared by the API objects and the application.
pub type SharedManager = Rc<std::cell::RefCell<ScriptManager>>;

/// A run between its two halves.
struct PendingRun {
    host: Box<dyn ScriptHost>,
    context: RunStopContext,
    debug: bool,
    /// For a freshly made host, the editable flag it starts with.
    fresh: Option<bool>,
}

/// Makes a host for one program.
pub type HostFactory = Rc<dyn Fn(HostEnvironment) -> Box<dyn ScriptHost>>;

/// Opens programs for editing.
pub trait Editor {
    /// The generic edit: opens the program's entry file in the configured code editor.
    fn edit(&self, entry: &Path) -> Result<(), String>;

    /// Opens a file with the desktop's default application.
    fn open_file(&self, file: &Path) -> Result<(), String>;
}

/// A queued idle task.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum IdleTask {
    /// Run a program (the default asynchronous `Script.run`).
    Run(EntryPath),
}

/// The script manager.
pub struct ScriptManager {
    sheet_library: std::cell::OnceCell<cw_design::sheet_rules::RuleLibraryStore>,
    plastic_store: std::cell::OnceCell<cw_design::plastic_rules::PlasticRuleLibraryStore>,
    paths: HostPaths,
    settings: ReaderSettings,
    records: BTreeMap<EntryPath, ScriptRecord>,
    running: BTreeMap<EntryPath, Box<dyn ScriptHost>>,
    /// The editable flag each running program's host started with; it answers
    /// `isEditable` once the program has left the table while still running.
    running_editable: BTreeMap<EntryPath, bool>,
    factories: HashMap<HostType, HostFactory>,
    loaders: HashMap<HostType, Rc<dyn ModuleLoader>>,
    context: RunStopContext,
    hub: EventHub,
    custom_events: Rc<CustomEvents>,
    console: Console,
    tasks: VecDeque<IdleTask>,
    last_run: VecDeque<EntryPath>,
    stopping: BTreeSet<EntryPath>,
    unloaded: Vec<EntryPath>,
    startup_skipped: Vec<EntryPath>,
    running_startup: bool,
    stop_notifications: Rc<Cell<usize>>,
    debug_mode: bool,
    ui_available: bool,
    debug_port: i32,
    ts_debug_port: i32,
    editor: Option<Rc<dyn Editor>>,
    startup_complete: bool,
    startup_completed: Event<ApplicationEventArgs>,
    startup_completed_fired: bool,
}

impl fmt::Debug for ScriptManager {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ScriptManager")
            .field("paths", &self.paths)
            .field("records", &self.records.keys().collect::<Vec<_>>())
            .field("running", &self.running.keys().collect::<Vec<_>>())
            .field("tasks", &self.tasks)
            .finish_non_exhaustive()
    }
}

impl ScriptManager {
    /// A manager over these folders reading manifests with `settings`, with the standard
    /// hosts registered for every host type that has a loader. The session has a UI.
    #[must_use]
    pub fn new(
        paths: HostPaths,
        settings: ReaderSettings,
        loaders: HashMap<HostType, Rc<dyn ModuleLoader>>,
    ) -> Self {
        let hub = EventHub::new();
        let stop_notifications = Rc::new(Cell::new(0));
        let mut manager = Self {
            sheet_library: std::cell::OnceCell::new(),
            plastic_store: std::cell::OnceCell::new(),
            paths,
            settings,
            records: BTreeMap::new(),
            running: BTreeMap::new(),
            running_editable: BTreeMap::new(),
            factories: HashMap::new(),
            loaders,
            context: RunStopContext::new(),
            custom_events: Rc::new(CustomEvents::new(hub.clone())),
            startup_completed: hub.create_event("startupCompleted"),
            hub,
            console: Console::new(),
            tasks: VecDeque::new(),
            last_run: VecDeque::new(),
            stopping: BTreeSet::new(),
            unloaded: Vec::new(),
            startup_skipped: Vec::new(),
            running_startup: false,
            stop_notifications,
            debug_mode: false,
            ui_available: true,
            debug_port: DEFAULT_DEBUG_PORT,
            ts_debug_port: DEFAULT_TS_DEBUG_PORT,
            editor: None,
            startup_complete: false,
            startup_completed_fired: false,
        };
        manager.register_standard_factories();
        manager
    }

    fn register_standard_factories(&mut self) {
        for host_type in [HostType::Python, HostType::TypeScript] {
            if self.loaders.contains_key(&host_type) {
                self.factories.insert(
                    host_type,
                    Rc::new(|environment| Box::new(InterpretedHost::new(environment))),
                );
            }
        }
        if self.loaders.contains_key(&HostType::Cpp) {
            let notifications = Rc::clone(&self.stop_notifications);
            self.factories.insert(
                HostType::Cpp,
                Rc::new(move |environment| {
                    Box::new(NativeHost::new(environment, Rc::clone(&notifications)))
                }),
            );
        }
    }

    /// Registers (or replaces) the host factory of a host type.
    pub fn register_host_factory(&mut self, host_type: HostType, factory: HostFactory) {
        self.factories.insert(host_type, factory);
    }

    /// The folders.
    #[must_use]
    pub fn paths(&self) -> &HostPaths {
        &self.paths
    }

    /// Desktop commands and add-ins share the current local profile.
    ///
    /// # Errors
    /// The profile directory or its rule file is unreadable.
    pub fn sheet_library(&self) -> Result<cw_design::sheet_rules::SheetMetalRules, String> {
        use cw_design::sheet_rules::{RuleLibraryStore, SheetMetalRules};
        if let Some(store) = self.sheet_library.get() {
            return Ok(SheetMetalRules::open_library(store));
        }
        let dir = &self.paths.user_data;
        let store = if dir.as_os_str().is_empty() {
            RuleLibraryStore::new()
        } else {
            std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
            RuleLibraryStore::open(&dir.join("sheet-metal.rules")).map_err(|e| e.to_string())?
        };
        let rules = SheetMetalRules::open_library(&store);
        let _ = self.sheet_library.set(store);
        Ok(rules)
    }

    /// Open the profile's plastic definitions as viewed from a design.
    ///
    /// # Errors
    /// The profile rule file could not be opened.
    pub fn plastic_library(
        &self,
        name: &str,
    ) -> Result<cw_design::plastic_rules::PlasticRules, String> {
        use cw_design::plastic_rules::{PlasticRuleLibraryStore, PlasticRules};
        if let Some(store) = self.plastic_store.get() {
            return Ok(PlasticRules::library(store, name));
        }
        let dir = &self.paths.user_data;
        let store = if dir.as_os_str().is_empty() {
            PlasticRuleLibraryStore::new()
        } else {
            std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
            PlasticRuleLibraryStore::open(&dir.join("plastic.rules")).map_err(|e| e.to_string())?
        };
        let book = PlasticRules::library(&store, name);
        let _ = self.plastic_store.set(store);
        Ok(book)
    }

    /// Changes the folders (a new programs preference); the table is not rebuilt.
    pub fn set_paths(&mut self, paths: HostPaths) {
        if paths.user_data != self.paths.user_data {
            self.sheet_library.take();
            self.plastic_store.take();
        }
        self.paths = paths;
    }

    /// The manifest reader settings.
    #[must_use]
    pub fn settings(&self) -> &ReaderSettings {
        &self.settings
    }

    /// The event hub (handler ownership, the active-program stack).
    #[must_use]
    pub fn hub(&self) -> &EventHub {
        &self.hub
    }

    /// The custom-event table.
    #[must_use]
    pub fn custom_events(&self) -> &CustomEvents {
        &self.custom_events
    }

    /// The custom-event table, shared: deliveries can run without holding the manager.
    #[must_use]
    pub fn custom_events_shared(&self) -> Rc<CustomEvents> {
        Rc::clone(&self.custom_events)
    }

    /// The console.
    #[must_use]
    pub fn console(&self) -> &Console {
        &self.console
    }

    /// The stored run/stop context.
    #[must_use]
    pub fn context(&self) -> &RunStopContext {
        &self.context
    }

    /// Stores the run/stop context.
    pub fn set_context(&mut self, context: RunStopContext) {
        self.context = context;
    }

    /// Sets whether runs go through the debugger (the mode string `Debug`).
    pub fn set_debug_mode(&mut self, debug: bool) {
        self.debug_mode = debug;
    }

    /// Whether the session has a UI.
    #[must_use]
    pub const fn ui_available(&self) -> bool {
        self.ui_available
    }

    /// Sets whether the session has a UI.
    pub fn set_ui_available(&mut self, available: bool) {
        self.ui_available = available;
    }

    /// The Python debugging port new launch configurations carry (when a UI exists).
    #[must_use]
    pub const fn debug_port(&self) -> i32 {
        self.debug_port
    }

    /// Sets the Python debugging port.
    pub fn set_debug_port(&mut self, port: i32) {
        self.debug_port = port;
    }

    /// The TypeScript debugging port (a machine option) that new TypeScript launch
    /// configurations carry.
    #[must_use]
    pub const fn ts_debug_port(&self) -> i32 {
        self.ts_debug_port
    }

    /// Sets the TypeScript debugging port.
    pub fn set_ts_debug_port(&mut self, port: i32) {
        self.ts_debug_port = port;
    }

    /// Installs the editor `edit` uses.
    pub fn set_editor(&mut self, editor: Rc<dyn Editor>) {
        self.editor = Some(editor);
    }

    /// How many C++ stop notifications fired.
    #[must_use]
    pub fn stop_notifications(&self) -> usize {
        self.stop_notifications.get()
    }

    /// Adds the programs of a scan, the first registration of an entry path winning.
    /// Returns how many records were added.
    pub fn add_scan(&mut self, report: ScanReport) -> usize {
        let mut added = 0;
        for rejection in report.rejected {
            self.console.write(format!("program rejected: {rejection}"));
        }
        for found in report.found {
            if self.records.contains_key(&found.entry) {
                continue;
            }
            let record = ScriptRecord::new(
                found.entry.clone(),
                found.manifest,
                found.location,
                found.bundle,
            );
            self.records.insert(found.entry, record);
            added += 1;
        }
        added
    }

    /// Builds (`Full`) or refreshes (`Refresh`) the table: records whose entry file is
    /// gone are dropped, the roots are scanned, then the per-user list is applied.
    pub fn load(&mut self, scope: ScanScope) {
        self.records.retain(|entry, _| entry.path().is_file());
        let report = scan_all(
            scope,
            ScanContext {
                paths: &self.paths,
                settings: &self.settings,
            },
        );
        self.add_scan(report);
        self.apply_store();
    }

    /// Applies the per-user list to the table.
    pub fn apply_store(&mut self) {
        for stored in store::read_store(&self.paths) {
            if !stored.path.is_file() {
                continue;
            }
            let entry = EntryPath::new(&stored.path);
            if !self.records.contains_key(&entry) {
                let location = stored.restored_location();
                if location == LocationType::INTERNAL || location == LocationType::SAMPLES {
                    continue;
                }
                let in_addin_folder = self.paths.is_in_addin_folder(&stored.path);
                let Ok(manifest) = Manifest::read(&stored.path, &self.settings, in_addin_folder)
                else {
                    continue;
                };
                self.records.insert(
                    entry.clone(),
                    ScriptRecord::new(entry.clone(), manifest, location, None),
                );
            }
            let Some(record) = self.records.get_mut(&entry) else {
                continue;
            };
            if let Some(name) = stored.name {
                record.name = name;
            }
            if let Some(flag) = stored.is_removed {
                record.is_removed = flag;
            }
            if let Some(flag) = stored.run_on_startup {
                record.run_on_startup = flag;
            }
            if let Some(flag) = stored.is_favorite {
                record.is_favorite = flag;
            }
        }
    }

    /// Writes the per-user list; a failure is reported on the console.
    pub fn save_state(&self) {
        let lines: Vec<StoreLine> = self
            .records
            .values()
            .map(ScriptRecord::store_line)
            .collect();
        if let Err(error) = store::write_store(&lines, &self.paths) {
            self.console
                .write(format!("the program list could not be saved: {error}"));
        }
    }

    /// Inserts a record unless its entry path is known; true when inserted.
    pub fn insert_record(&mut self, record: ScriptRecord) -> bool {
        if self.records.contains_key(&record.entry) {
            return false;
        }
        self.records.insert(record.entry.clone(), record);
        true
    }

    /// Removes a record (stopping nothing); true when it existed.
    pub fn remove_record(&mut self, entry: &EntryPath) -> bool {
        self.records.remove(entry).is_some()
    }

    /// Every record in entry-path order.
    pub fn records(&self) -> impl Iterator<Item = &ScriptRecord> {
        self.records.values()
    }

    /// The number of known programs.
    #[must_use]
    pub fn count(&self) -> usize {
        self.records.len()
    }

    /// One record.
    #[must_use]
    pub fn record(&self, entry: &EntryPath) -> Option<&ScriptRecord> {
        self.records.get(entry)
    }

    /// One record, mutable.
    pub fn record_mut(&mut self, entry: &EntryPath) -> Option<&mut ScriptRecord> {
        self.records.get_mut(entry)
    }

    fn known(&self, entry: &EntryPath) -> AddinResult<&ScriptRecord> {
        self.records
            .get(entry)
            .ok_or_else(|| AddinError::bad_call(format!("there is no program at {entry}")))
    }

    fn known_mut(&mut self, entry: &EntryPath) -> AddinResult<&mut ScriptRecord> {
        self.records
            .get_mut(entry)
            .ok_or_else(|| AddinError::bad_call(format!("there is no program at {entry}")))
    }

    /// `Script.isEditable`: the manifest's `editEnabled` of a known program. A program that
    /// left the table answers through its live host when it still runs (the flag it
    /// started with) and is otherwise not editable.
    #[must_use]
    pub fn is_editable(&self, entry: &EntryPath) -> bool {
        self.records.get(entry).map_or_else(
            || self.running_editable.get(entry).copied().unwrap_or(false),
            |record| record.manifest.edit_enabled,
        )
    }

    /// Whether a program is in the running table.
    #[must_use]
    pub fn is_running(&self, entry: &EntryPath) -> bool {
        self.running.contains_key(entry)
    }

    /// The running programs in entry-path order.
    #[must_use]
    pub fn running(&self) -> Vec<EntryPath> {
        self.running.keys().cloned().collect()
    }

    /// The last-run list, oldest first.
    #[must_use]
    pub fn last_run(&self) -> Vec<EntryPath> {
        self.last_run.iter().cloned().collect()
    }

    /// The linked programs unlinked in this session.
    #[must_use]
    pub fn unloaded(&self) -> &[EntryPath] {
        &self.unloaded
    }

    /// Whether the start-up pass is running.
    #[must_use]
    pub const fn is_running_startup(&self) -> bool {
        self.running_startup
    }

    /// Marks the end of the start-up routine (after the run-on-startup pass and the rest of
    /// the set-up). Until then `isStartupComplete` reads false, so it is false inside every
    /// start-up program's `run`.
    pub fn finish_startup(&mut self) {
        self.startup_complete = true;
    }

    /// `Application.isStartupComplete`; without a UI it is a code-2 error.
    pub fn is_startup_complete(&self) -> AddinResult<bool> {
        crate::error::api(|| {
            if self.ui_available {
                Ok(self.startup_complete)
            } else {
                Err(AddinError::internal(
                    "the start-up state needs a user interface",
                ))
            }
        })
    }

    /// `Application.startupCompleted`.
    #[must_use]
    pub fn startup_completed(&self) -> &Event<ApplicationEventArgs> {
        &self.startup_completed
    }

    /// The user interface became ready: `startupCompleted` fires, the first time only; a
    /// handler added later never receives it. Returns whether it fired now.
    pub fn fire_ui_ready(&mut self) -> bool {
        if self.startup_completed_fired {
            return false;
        }
        self.startup_completed_fired = true;
        self.startup_completed.fire(&ApplicationEventArgs {
            event_name: "startupCompleted".to_owned(),
        });
        true
    }

    /// Takes the queued start-up skip notifications (one per program the crash guard
    /// disabled).
    pub fn take_startup_skipped(&mut self) -> Vec<EntryPath> {
        std::mem::take(&mut self.startup_skipped)
    }

    /// The pending idle tasks.
    #[must_use]
    pub fn pending_tasks(&self) -> Vec<IdleTask> {
        self.tasks.iter().cloned().collect()
    }

    /// Queues a run for the next idle turn.
    pub fn queue_run(&mut self, entry: EntryPath) {
        self.tasks.push_back(IdleTask::Run(entry));
    }

    fn remember_run(&mut self, entry: &EntryPath) {
        if self.last_run.len() == LAST_RUN_CAPACITY {
            self.last_run.pop_front();
        }
        self.last_run.push_back(entry.clone());
    }

    fn environment(&self, record: &ScriptRecord) -> Option<HostEnvironment> {
        let loader = self.loaders.get(&record.host_type)?;
        Some(HostEnvironment {
            program: record.spec(),
            loader: Rc::clone(loader),
            console: self.console.clone(),
            active: self.hub.active_scripts().clone(),
        })
    }

    /// The run worker for a known program; false when the program is unknown.
    pub fn run_script(&mut self, entry: &EntryPath) -> bool {
        let Some(mut pending) = self.begin_run(entry) else {
            return false;
        };
        let outcome = pending.host.run(&pending.context, pending.debug);
        self.end_run(entry, pending, outcome)
    }

    /// The first half of a run: the host the program runs in (the running one, whose
    /// handlers are released, or a fresh one from the factory). `None` when the program
    /// is unknown, never runs, or has no host.
    fn begin_run(&mut self, entry: &EntryPath) -> Option<PendingRun> {
        let record = self.records.get(entry).cloned()?;
        if record.name() == NEVER_RUN_NAME {
            return None;
        }
        let debug = self.debug_mode;
        let context = self.context.clone();
        if let Some(host) = self.running.remove(entry) {
            self.hub.release_all_handlers(entry.as_str());
            return Some(PendingRun {
                host,
                context,
                debug,
                fresh: None,
            });
        }
        let factory = self.factories.get(&record.host_type).cloned()?;
        let environment = self.environment(&record)?;
        let host = factory(environment);
        if record.kind() == ScriptKind::AddIn {
            self.console
                .write(format!("starting add-in {}", record.name()));
        }
        Some(PendingRun {
            host,
            context,
            debug,
            fresh: Some(record.manifest.edit_enabled),
        })
    }

    /// The second half of a run: the host enters the running table when the program
    /// keeps running.
    fn end_run(&mut self, entry: &EntryPath, pending: PendingRun, outcome: RunOutcome) -> bool {
        let PendingRun { host, fresh, .. } = pending;
        match fresh {
            None => {
                if outcome.success && !outcome.ended {
                    self.running.insert(entry.clone(), host);
                } else {
                    self.running_editable.remove(entry);
                }
            }
            Some(edit_enabled) => {
                if outcome.success && !outcome.ended {
                    self.running.insert(entry.clone(), host);
                    self.running_editable.insert(entry.clone(), edit_enabled);
                }
                self.remember_run(entry);
            }
        }
        outcome.success
    }

    /// [`ScriptManager::run_script`] on a shared manager, without holding the manager
    /// while the program runs: the program's own code can then reach every API object
    /// that uses the manager (the scripts collection, custom events, ...).
    pub fn run_shared(manager: &SharedManager, entry: &EntryPath) -> bool {
        let Some(mut pending) = manager.borrow_mut().begin_run(entry) else {
            return false;
        };
        let outcome = pending.host.run(&pending.context, pending.debug);
        manager.borrow_mut().end_run(entry, pending, outcome)
    }

    /// Stops a program. A program in the running table gets its host's `stop`, leaves the
    /// table, and loses every handler it registered; the result is the host's. Any other
    /// program only loses its handlers, and the result is true.
    pub fn stop_script(&mut self, entry: &EntryPath) -> bool {
        let Some((mut host, context)) = self.begin_stop(entry) else {
            return true;
        };
        let result = host.stop(&context);
        self.end_stop(entry);
        result
    }

    fn begin_stop(&mut self, entry: &EntryPath) -> Option<(Box<dyn ScriptHost>, RunStopContext)> {
        let Some(host) = self.running.remove(entry) else {
            self.hub.release_all_handlers(entry.as_str());
            return None;
        };
        self.running_editable.remove(entry);
        self.stopping.insert(entry.clone());
        if self
            .records
            .get(entry)
            .is_some_and(|record| record.kind() == ScriptKind::AddIn)
        {
            self.console
                .write(format!("stopping add-in {}", entry.name()));
        }
        Some((host, self.context.clone()))
    }

    fn end_stop(&mut self, entry: &EntryPath) {
        self.stopping.remove(entry);
        self.hub.release_all_handlers(entry.as_str());
    }

    /// [`ScriptManager::stop_script`] on a shared manager, without holding the manager
    /// while the program's `stop` runs.
    pub fn stop_shared(manager: &SharedManager, entry: &EntryPath) -> bool {
        let Some((mut host, context)) = manager.borrow_mut().begin_stop(entry) else {
            return true;
        };
        let result = host.stop(&context);
        manager.borrow_mut().end_stop(entry);
        result
    }

    /// Application shutdown: every running program is stopped in ascending entry-path
    /// order with the closing context; true only when every `stop` returned true.
    pub fn fire_closing_down(&mut self) -> bool {
        self.context = RunStopContext::closing();
        let running = std::mem::take(&mut self.running);
        self.running_editable.clear();
        let mut all = true;
        for (_entry, mut host) in running {
            all &= host.stop(&self.context);
        }
        all
    }

    /// The start-up pass (see the module documentation). Returns how many programs ran.
    pub fn run_scripts_on_startup(&mut self) -> usize {
        let marker = store::take_marker(&self.paths);
        self.context = RunStopContext::startup();
        self.running_startup = true;
        let candidates: Vec<EntryPath> = self
            .records
            .values()
            .filter(|record| record.run_on_startup)
            .map(|record| record.entry.clone())
            .collect();
        let mut ran = 0;
        for entry in candidates {
            if !marker.is_empty() && entry.as_str() == marker {
                if let Some(record) = self.records.get_mut(&entry) {
                    record.run_on_startup = false;
                }
                self.save_state();
                self.console.write(format!(
                    "{} was not started: it was starting when the application last closed \
                     unexpectedly",
                    entry.name()
                ));
                self.startup_skipped.push(entry);
                continue;
            }
            if let Err(error) = store::write_marker(&self.paths, &entry) {
                self.console
                    .write(format!("the start-up marker could not be written: {error}"));
            }
            let started = std::time::Instant::now();
            self.run_script(&entry);
            self.console.write(format!(
                "{} started in {} ms",
                entry.name(),
                started.elapsed().as_millis()
            ));
            store::clear_marker(&self.paths);
            ran += 1;
        }
        self.save_state();
        self.running_startup = false;
        ran
    }

    /// Runs one idle turn: queued runs in queue order, then custom-event deliveries, then
    /// the programs that asked to terminate. Returns how many tasks ran.
    pub fn process_idle(&mut self) -> usize {
        let tasks: Vec<IdleTask> = self.tasks.drain(..).collect();
        let mut ran = 0;
        for task in tasks {
            match task {
                IdleTask::Run(entry) => {
                    if !self.is_running(&entry) {
                        self.run_script(&entry);
                    }
                    ran += 1;
                }
            }
        }
        ran += self.custom_events.process_idle();
        self.stop_terminated();
        ran
    }

    /// Stops every running program whose code called `cw.terminate()`.
    pub fn stop_terminated(&mut self) {
        for entry in self.terminate_requests() {
            self.stop_script(&entry);
        }
    }

    /// [`ScriptManager::process_idle`] on a shared manager: no program code runs while the
    /// manager is held.
    pub fn process_idle_shared(manager: &SharedManager) -> usize {
        let tasks: Vec<IdleTask> = manager.borrow_mut().tasks.drain(..).collect();
        let mut ran = 0;
        for task in tasks {
            match task {
                IdleTask::Run(entry) => {
                    let running = manager.borrow().is_running(&entry);
                    if !running {
                        Self::run_shared(manager, &entry);
                    }
                    ran += 1;
                }
            }
        }
        let events = Rc::clone(&manager.borrow().custom_events);
        ran += events.process_idle();
        ran += crate::javascript::poll_timers(manager);
        Self::stop_terminated_shared(manager);
        ran
    }

    fn terminate_requests(&self) -> Vec<EntryPath> {
        self.running
            .iter()
            .filter(|(_, host)| {
                host.runtime()
                    .is_some_and(|runtime| runtime.take_terminate_request())
            })
            .map(|(entry, _)| entry.clone())
            .collect()
    }

    /// [`ScriptManager::stop_terminated`] on a shared manager.
    pub fn stop_terminated_shared(manager: &SharedManager) {
        let requested = manager.borrow().terminate_requests();
        for entry in requested {
            Self::stop_shared(manager, &entry);
        }
    }

    /// [`ScriptManager::fire_closing_down`] on a shared manager.
    pub fn fire_closing_down_shared(manager: &SharedManager) -> bool {
        let (running, context) = {
            let mut this = manager.borrow_mut();
            this.context = RunStopContext::closing();
            this.running_editable.clear();
            (std::mem::take(&mut this.running), this.context.clone())
        };
        let mut all = true;
        for (_entry, mut host) in running {
            all &= host.stop(&context);
        }
        all
    }

    /// The runtime state of a running program.
    #[must_use]
    pub fn runtime(&self, entry: &EntryPath) -> Option<Rc<crate::hosts::ProgramRuntime>> {
        self.running.get(entry).and_then(|host| host.runtime())
    }

    /// `Script.isRunOnStartup = value`: add-ins only (code 3 otherwise); the flag is set and
    /// the per-user list rewritten, also when the value did not change.
    pub fn set_run_on_startup(&mut self, entry: &EntryPath, value: bool) -> AddinResult<()> {
        let record = self.known_mut(entry)?;
        if record.kind() != ScriptKind::AddIn {
            return Err(AddinError::bad_call(
                "only add-ins can be set to run on startup",
            ));
        }
        record.run_on_startup = value;
        self.save_state();
        Ok(())
    }

    /// `Script.isFavorite = value`: a change is stored and the per-user list rewritten;
    /// the same value changes nothing. Always true.
    pub fn set_favorite(&mut self, entry: &EntryPath, value: bool) -> AddinResult<bool> {
        let record = self.known_mut(entry)?;
        if record.is_favorite != value {
            record.is_favorite = value;
            self.save_state();
        }
        Ok(true)
    }

    /// `Script.isVisible = value`. The same value changes nothing. Hiding marks the record
    /// removed, clears an add-in's run-on-startup, stops the program when it runs and
    /// rewrites the list; showing clears the mark and rewrites the list (run-on-startup is
    /// not restored and nothing runs).
    pub fn set_visible(&mut self, entry: &EntryPath, value: bool) -> AddinResult<()> {
        match self.begin_set_visible(entry, value)? {
            None => return Ok(()),
            Some(true) => {
                self.context = RunStopContext::api_stop();
                self.stop_script(entry);
            }
            Some(false) => {}
        }
        self.save_state();
        Ok(())
    }

    /// The flag changes of `isVisible = value`: `None` when nothing changes, otherwise
    /// whether the running program must stop.
    fn begin_set_visible(&mut self, entry: &EntryPath, value: bool) -> AddinResult<Option<bool>> {
        let record = self.known_mut(entry)?;
        if record.is_removed != value {
            return Ok(None);
        }
        record.is_removed = !value;
        if value {
            return Ok(Some(false));
        }
        if record.kind() == ScriptKind::AddIn {
            record.run_on_startup = false;
        }
        Ok(Some(self.is_running(entry)))
    }

    /// [`ScriptManager::set_visible`] on a shared manager: the program's `stop` runs
    /// without the manager held.
    pub fn set_visible_shared(
        manager: &SharedManager,
        entry: &EntryPath,
        value: bool,
    ) -> AddinResult<()> {
        let change = manager.borrow_mut().begin_set_visible(entry, value)?;
        match change {
            None => return Ok(()),
            Some(true) => {
                manager.borrow_mut().context = RunStopContext::api_stop();
                Self::stop_shared(manager, entry);
            }
            Some(false) => {}
        }
        manager.borrow().save_state();
        Ok(())
    }

    /// `Script.unlink()`: linked programs only (code 3 otherwise). The record leaves the
    /// table (a running program keeps running), and the list is rewritten without it.
    pub fn unlink(&mut self, entry: &EntryPath) -> AddinResult<bool> {
        let record = self.known(entry)?;
        if !record.location.is_linked() {
            return Err(AddinError::bad_call("only linked programs can be unlinked"));
        }
        self.records.remove(entry);
        self.unloaded.push(entry.clone());
        self.save_state();
        Ok(true)
    }

    /// `Scripts.addExisting(folder)`: registers the program in `folder` as linked and
    /// returns its entry path (see the steps in the code).
    pub fn add_existing(&mut self, folder: &Path) -> AddinResult<EntryPath> {
        // The folder is listed for an entry file whose stem is the folder name and that
        // has a manifest beside it; a missing folder or a file is a failure of the listing
        // itself.
        if folder.as_os_str().is_empty() {
            return Err(AddinError::bad_call("the program folder path is empty"));
        }
        let listing = std::fs::read_dir(folder).map_err(|error| {
            AddinError::new(
                ErrorCode::Unexpected,
                format!(
                    "the folder {} could not be listed: {error}",
                    folder.display()
                ),
            )
        })?;
        let folder_name = folder.file_name().map(|name| name.to_os_string());
        let mut candidates: Vec<std::path::PathBuf> = listing
            .filter_map(|item| Some(item.ok()?.path()))
            .filter(|path| {
                path.extension()
                    .and_then(|extension| extension.to_str())
                    .is_some_and(|extension| ENTRY_EXTENSIONS.contains(&extension))
                    && path.file_stem().map(std::ffi::OsStr::to_os_string) == folder_name
                    && manifest_path_for(path).is_file()
            })
            .collect();
        candidates.sort();
        let Some(entry_file) = candidates.into_iter().next() else {
            return Err(AddinError::bad_call(format!(
                "{} holds no program with a manifest",
                folder.display()
            )));
        };
        let entry = EntryPath::new(&entry_file);
        let probed = probe_manifest_file(&manifest_path_for(&entry_file)).probe_as_registered();
        let in_addin_folder = self.paths.is_in_addin_folder(&entry_file);
        if let Some(record) = self.records.get_mut(&entry) {
            if record.kind() != probed {
                return Err(AddinError::bad_call(format!(
                    "the manifest type of {entry} does not match the program"
                )));
            }
            record.is_removed = false;
        } else {
            let manifest = Manifest::read(&entry_file, &self.settings, in_addin_folder)
                .map_err(|rejection| AddinError::bad_call(rejection.to_string()))?;
            if manifest.kind != probed {
                return Err(AddinError::bad_call(format!(
                    "the manifest type of {entry} does not match the program"
                )));
            }
            self.records.insert(
                entry.clone(),
                ScriptRecord::new(entry.clone(), manifest, LocationType::LINKED, None),
            );
        }
        self.finish_linking(&entry)?;
        self.save_state();
        Ok(entry)
    }

    /// The tail both `addExisting` and `APIDebug.loadScript` share: the record becomes
    /// linked (overwriting any earlier location) and a Python program gets its editor
    /// launch file with the debugging-port preference (0 without a UI).
    fn finish_linking(&mut self, entry: &EntryPath) -> AddinResult<()> {
        let host_type = match self.records.get_mut(entry) {
            Some(record) => {
                record.location = LocationType::LINKED;
                record.host_type
            }
            None => return Err(AddinError::internal("the linked program was not recorded")),
        };
        if host_type == HostType::Python {
            let port = if self.ui_available {
                self.debug_port
            } else {
                0
            };
            self.write_launch_config(&entry.folder(), port);
        }
        Ok(())
    }

    /// `APIDebug.loadScript`: registers the program whose entry file is `entry_file` with
    /// the kind the command chose. A path already known with that kind is registered again
    /// (its removed mark is cleared); a known path of the other kind fails. A new path must
    /// pass the manifest reader, and the manifest's own kind (exactly `script` is a script)
    /// must match. The record becomes linked either way. The per-user list is not
    /// rewritten.
    pub fn load_script(&mut self, entry_file: &Path, kind: ScriptKind) -> AddinResult<EntryPath> {
        let entry = EntryPath::new(entry_file);
        if let Some(record) = self.records.get_mut(&entry) {
            if record.kind() != kind {
                return Err(AddinError::bad_call(format!(
                    "{entry} is already known as another kind of program"
                )));
            }
            record.is_removed = false;
        } else {
            let in_addin_folder = self.paths.is_in_addin_folder(entry_file);
            let manifest = Manifest::read(entry_file, &self.settings, in_addin_folder)
                .map_err(|rejection| AddinError::bad_call(rejection.to_string()))?;
            if probe_manifest_file(&manifest_path_for(entry_file)) != kind {
                return Err(AddinError::bad_call(format!(
                    "the manifest type of {entry} does not match the program"
                )));
            }
            self.records.insert(
                entry.clone(),
                ScriptRecord::new(entry.clone(), manifest, LocationType::LINKED, None),
            );
        }
        self.finish_linking(&entry)?;
        Ok(entry)
    }

    /// `APIDebug.stopScript /unload`: the record leaves the table and its path joins the
    /// in-memory list of unloaded paths; the per-user list is not rewritten. An unknown
    /// path is a failure.
    pub fn unload_script(&mut self, entry: &EntryPath) -> AddinResult<()> {
        if self.records.remove(entry).is_none() {
            return Err(AddinError::bad_call(format!(
                "there is no program at {entry}"
            )));
        }
        self.unloaded.push(entry.clone());
        Ok(())
    }

    /// The Python editor launch template: `<templates>/Python/vscode/launch.json`.
    #[must_use]
    pub fn launch_template(&self) -> std::path::PathBuf {
        self.paths
            .templates
            .join("Python")
            .join("vscode")
            .join("launch.json")
    }

    /// Writes `<folder>/.vscode/launch.json` unless it exists: the Python launch template
    /// with only the `port` of its first configuration set. A missing or unparsable
    /// template writes nothing.
    pub fn write_launch_config(&self, folder: &Path, port: i32) {
        let target = folder.join(".vscode").join("launch.json");
        if target.exists() {
            return;
        }
        let Some(mut template) = std::fs::read_to_string(self.launch_template())
            .ok()
            .and_then(|text| JsonValue::parse(&text).ok())
        else {
            return;
        };
        if let Some(first) = template
            .as_object_mut()
            .and_then(|root| root.get_mut("configurations"))
            .and_then(JsonValue::as_array_mut)
            .and_then(|configurations| configurations.first_mut())
            .and_then(JsonValue::as_object_mut)
        {
            first.set("port", port);
        }
        let text = to_formatted(&template);
        let written = std::fs::create_dir_all(folder.join(".vscode"))
            .and_then(|()| std::fs::write(&target, text));
        if let Err(error) = written {
            self.console.write(format!(
                "the launch configuration could not be written: {error}"
            ));
        }
    }

    /// `Script.edit()`: a non-editable program is code 3. Python and TypeScript programs
    /// open in the code editor; a C++ program tries that first, then opens the first of
    /// `<Name>.vcxproj`, `<Name>.cpp`, `<Name>.cxx` that exists. A failure is code 3 with
    /// the editor's text.
    pub fn edit(&self, entry: &EntryPath) -> AddinResult<bool> {
        // Editability is checked before the lookup, so a program that left the table is
        // normally refused as not editable; one still running and editable then fails
        // the lookup.
        if !self.is_editable(entry) {
            return Err(AddinError::bad_call(format!(
                "{} is not editable",
                entry.name()
            )));
        }
        let record = self.known(entry)?;
        let Some(editor) = self.editor.as_ref() else {
            return Err(AddinError::bad_call("no code editor is configured"));
        };
        let generic = editor.edit(entry.path());
        if generic.is_ok() {
            return Ok(true);
        }
        if record.host_type != HostType::Cpp {
            return Err(AddinError::bad_call(generic.unwrap_err_or_default()));
        }
        let folder = entry.folder();
        let stem = entry.name();
        let file = ["vcxproj", "cpp", "cxx"]
            .iter()
            .map(|extension| folder.join(format!("{stem}.{extension}")))
            .find(|file| file.is_file());
        let Some(file) = file else {
            return Err(AddinError::bad_call(format!(
                "no project or source file was found for {stem}"
            )));
        };
        editor
            .open_file(&file)
            .map(|()| true)
            .map_err(AddinError::bad_call)
    }
}

trait ErrText {
    fn unwrap_err_or_default(self) -> String;
}

impl ErrText for Result<(), String> {
    fn unwrap_err_or_default(self) -> String {
        self.err().unwrap_or_default()
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use std::cell::RefCell;

    use super::*;
    use crate::discovery::scan_root;
    use crate::hosts::{
        ContextArgument, ProgramFailure, ProgramModule, ProgramRuntime, RegistryLoader,
    };

    /// How a test program behaves.
    #[derive(Clone, Debug, Default)]
    pub(crate) struct Script {
        pub(crate) fail_run: bool,
        pub(crate) fail_stop: bool,
        pub(crate) stay_loaded: bool,
        pub(crate) stop_result: Option<bool>,
        pub(crate) terminate_in_run: bool,
    }

    pub(crate) struct TestModule {
        name: String,
        script: Script,
        log: Rc<RefCell<Vec<String>>>,
    }

    impl ProgramModule for TestModule {
        fn run(
            &mut self,
            context: &ContextArgument,
            runtime: &Rc<ProgramRuntime>,
        ) -> Result<bool, ProgramFailure> {
            self.log.borrow_mut().push(format!(
                "run {} startup={}",
                self.name,
                context.flag("IsApplicationStartup").unwrap_or(false)
            ));
            if self.script.stay_loaded {
                runtime.set_auto_terminate(false);
            }
            if self.script.terminate_in_run {
                runtime.request_terminate();
            }
            if self.script.fail_run {
                return Err(ProgramFailure::new("raised in run"));
            }
            Ok(true)
        }

        fn has_stop(&self) -> bool {
            true
        }

        fn stop(
            &mut self,
            context: &ContextArgument,
            _runtime: &Rc<ProgramRuntime>,
        ) -> Result<bool, ProgramFailure> {
            self.log.borrow_mut().push(format!(
                "stop {} closing={}",
                self.name,
                context.flag("IsApplicationClosing").unwrap_or(false)
            ));
            if self.script.fail_stop {
                return Err(ProgramFailure::new("raised in stop"));
            }
            Ok(self.script.stop_result.unwrap_or(true))
        }
    }

    /// A manager over a temporary root with one registry loader for all host types.
    pub(crate) struct Fixture {
        pub(crate) dir: tempfile::TempDir,
        pub(crate) manager: ScriptManager,
        pub(crate) loader: Rc<RegistryLoader>,
        pub(crate) log: Rc<RefCell<Vec<String>>>,
    }

    impl Fixture {
        pub(crate) fn new() -> Self {
            let dir = tempfile::tempdir().unwrap();
            let loader = Rc::new(RegistryLoader::new());
            let mut loaders: HashMap<HostType, Rc<dyn ModuleLoader>> = HashMap::new();
            for host_type in [HostType::Python, HostType::TypeScript, HostType::Cpp] {
                loaders.insert(host_type, loader.clone());
            }
            let mut paths = HostPaths::under(dir.path());
            paths.templates = Path::new(env!("CARGO_MANIFEST_DIR")).join("templates");
            for folder in [
                &paths.user_data,
                &paths.internal_addins,
                &paths.standard_installed,
            ] {
                std::fs::create_dir_all(folder).unwrap();
            }
            std::fs::create_dir_all(paths.user_addins()).unwrap();
            std::fs::create_dir_all(paths.user_scripts()).unwrap();
            for root in paths.samples.scan_order() {
                std::fs::create_dir_all(root).unwrap();
            }
            Self {
                manager: ScriptManager::new(paths, ReaderSettings::default(), loaders),
                dir,
                loader,
                log: Rc::new(RefCell::new(Vec::new())),
            }
        }

        /// Writes a program folder under `root` and registers its module behaviour.
        pub(crate) fn write_program(
            &self,
            root: &Path,
            name: &str,
            manifest: &str,
            script: Script,
        ) -> EntryPath {
            let folder = root.join(name);
            std::fs::create_dir_all(&folder).unwrap();
            let entry = folder.join(format!("{name}.py"));
            std::fs::write(&entry, "# program").unwrap();
            std::fs::write(folder.join(format!("{name}.manifest")), manifest).unwrap();
            let entry = EntryPath::new(entry);
            self.register_module(&entry, script);
            entry
        }

        pub(crate) fn register_module(&self, entry: &EntryPath, script: Script) {
            let log = Rc::clone(&self.log);
            let name = entry.name();
            self.loader.register(entry.clone(), move || {
                Box::new(TestModule {
                    name: name.clone(),
                    script: script.clone(),
                    log: Rc::clone(&log),
                })
            });
        }

        pub(crate) fn scan(&mut self, root: &Path, location: LocationType) {
            let report = scan_root(
                root,
                location,
                ScanContext {
                    paths: self.manager.paths(),
                    settings: self.manager.settings(),
                },
            );
            self.manager.add_scan(report);
        }

        pub(crate) fn add_program(&mut self, name: &str, kind: &str, script: Script) -> EntryPath {
            let root = self.manager.paths().user_addins();
            let manifest = format!(r#"{{"product": "Fusion", "type": "{kind}"}}"#);
            let entry = self.write_program(&root, name, &manifest, script);
            self.scan(&root, LocationType::USER);
            entry
        }

        pub(crate) fn log(&self) -> Vec<String> {
            self.log.borrow().clone()
        }

        pub(crate) fn store_text(&self) -> String {
            std::fs::read_to_string(store::store_path(self.manager.paths())).unwrap()
        }

        /// Replaces the Python host with one that keeps every program loaded and whose
        /// `stop` reports false for the programs named in `refusing`.
        pub(crate) fn use_refusing_hosts(&mut self, refusing: &[&str]) {
            let refusing: Vec<String> = refusing.iter().map(|&name| name.to_owned()).collect();
            let log = Rc::clone(&self.log);
            self.manager.register_host_factory(
                HostType::Python,
                Rc::new(move |environment| {
                    let name = environment.program.entry.name();
                    Box::new(RefusingHost {
                        refuse: refusing.contains(&name),
                        name,
                        log: Rc::clone(&log),
                    })
                }),
            );
        }
    }

    /// A host whose `stop` result the test chooses.
    pub(crate) struct RefusingHost {
        name: String,
        refuse: bool,
        log: Rc<RefCell<Vec<String>>>,
    }

    impl ScriptHost for RefusingHost {
        fn run(&mut self, _context: &RunStopContext, _debug: bool) -> crate::hosts::RunOutcome {
            self.log.borrow_mut().push(format!("run {}", self.name));
            crate::hosts::RunOutcome {
                success: true,
                ended: false,
            }
        }

        fn stop(&mut self, context: &RunStopContext) -> bool {
            self.log.borrow_mut().push(format!(
                "stop {} closing={}",
                self.name,
                context
                    .stored()
                    .get(crate::context::IS_APPLICATION_CLOSING)
                    .and_then(serde_json::Value::as_bool)
                    .unwrap_or(false)
            ));
            !self.refuse
        }

        fn is_loaded(&self) -> bool {
            true
        }

        fn runtime(&self) -> Option<Rc<ProgramRuntime>> {
            None
        }
    }

    const STARTUP_ADDIN: &str = r#"{"product": "Fusion", "type": "addin", "runOnStartup": true}"#;

    #[test]
    fn scripts_run_and_end_addins_stay_running() {
        let mut fixture = Fixture::new();
        let script = fixture.add_program("Tool", "script", Script::default());
        let addin = fixture.add_program("Panel", "addin", Script::default());
        fixture.manager.set_context(RunStopContext::api_run());
        assert!(fixture.manager.run_script(&script));
        assert!(!fixture.manager.is_running(&script));
        assert!(fixture.manager.run_script(&addin));
        assert!(fixture.manager.is_running(&addin));
        fixture.manager.set_context(RunStopContext::api_stop());
        assert!(fixture.manager.stop_script(&addin));
        assert!(!fixture.manager.is_running(&addin));
        assert_eq!(
            fixture.log(),
            [
                "run Tool startup=false",
                "stop Tool closing=false",
                "run Panel startup=false",
                "stop Panel closing=false"
            ]
        );
        assert_eq!(fixture.manager.last_run(), [script, addin]);
    }

    #[test]
    fn a_raising_addin_is_not_running_and_gets_no_stop() {
        let mut fixture = Fixture::new();
        let addin = fixture.add_program(
            "Broken",
            "addin",
            Script {
                fail_run: true,
                ..Script::default()
            },
        );
        assert!(!fixture.manager.run_script(&addin));
        assert!(!fixture.manager.is_running(&addin));
        assert!(fixture.manager.stop_script(&addin));
        assert_eq!(fixture.log(), ["run Broken startup=false"]);
        assert!(
            fixture
                .manager
                .console()
                .lines()
                .iter()
                .any(|line| line.starts_with("SCRIPT ERROR"))
        );
    }

    #[test]
    fn the_never_run_name_and_missing_factories_fail() {
        let mut fixture = Fixture::new();
        let trackpad = fixture.add_program(NEVER_RUN_NAME, "addin", Script::default());
        assert!(!fixture.manager.run_script(&trackpad));
        assert!(fixture.log().is_empty());
        let mut bare = ScriptManager::new(
            fixture.manager.paths().clone(),
            ReaderSettings::default(),
            HashMap::new(),
        );
        let root = fixture.manager.paths().user_addins();
        bare.add_scan(scan_root(
            &root,
            LocationType::USER,
            ScanContext {
                paths: fixture.manager.paths(),
                settings: fixture.manager.settings(),
            },
        ));
        assert!(!bare.run_script(&trackpad));
        assert!(!bare.run_script(&EntryPath::new("/nowhere/x.py")));
    }

    #[test]
    fn last_run_list_keeps_ten() {
        let mut fixture = Fixture::new();
        let mut entries = Vec::new();
        for index in 0..12 {
            entries.push(fixture.add_program(&format!("S{index:02}"), "script", Script::default()));
        }
        for entry in &entries {
            fixture.manager.run_script(entry);
        }
        assert_eq!(fixture.manager.last_run(), entries[2..]);
    }

    #[test]
    fn shutdown_stops_in_entry_order_and_reports_failures() {
        let mut fixture = Fixture::new();
        let b = fixture.add_program("Bee", "addin", Script::default());
        let a = fixture.add_program(
            "Ant",
            "addin",
            Script {
                fail_stop: true,
                ..Script::default()
            },
        );
        fixture.manager.run_script(&b);
        fixture.manager.run_script(&a);
        fixture.log.borrow_mut().clear();
        // A raising Python `stop` does not fail the host's stop.
        assert!(fixture.manager.fire_closing_down());
        assert!(fixture.manager.running().is_empty());
        assert_eq!(
            fixture.log(),
            ["stop Ant closing=true", "stop Bee closing=true"]
        );
        // A host whose stop fails makes the whole shutdown report failure, after every
        // program got its stop.
        fixture.use_refusing_hosts(&["Ant"]);
        fixture.manager.run_script(&b);
        fixture.manager.run_script(&a);
        fixture.log.borrow_mut().clear();
        assert!(!fixture.manager.fire_closing_down());
        assert!(fixture.manager.running().is_empty());
        assert_eq!(
            fixture.log(),
            ["stop Ant closing=true", "stop Bee closing=true"]
        );
    }

    #[test]
    fn rerun_of_a_running_program_releases_its_handlers_first() {
        use crate::events::{CustomEventArgs, EventHandler};
        struct Noop;
        impl EventHandler<CustomEventArgs> for Noop {
            fn notify(&self, _args: &CustomEventArgs) {}
        }
        let mut fixture = Fixture::new();
        let addin = fixture.add_program("Panel", "addin", Script::default());
        assert!(fixture.manager.run_script(&addin));
        let event = fixture.manager.custom_events().register("e").unwrap();
        let handler: Rc<dyn EventHandler<CustomEventArgs>> = Rc::new(Noop);
        fixture
            .manager
            .hub()
            .active_scripts()
            .with(addin.as_str(), "run", || event.add(&handler));
        assert_eq!(event.handler_count(), 1);
        assert!(fixture.manager.run_script(&addin));
        assert_eq!(event.handler_count(), 0);
        assert!(fixture.manager.is_running(&addin));
        assert_eq!(fixture.log().len(), 2);
    }

    #[test]
    fn queued_runs_start_at_idle_and_terminate_requests_stop() {
        let mut fixture = Fixture::new();
        let addin = fixture.add_program("Panel", "addin", Script::default());
        fixture.manager.queue_run(addin.clone());
        assert!(!fixture.manager.is_running(&addin));
        assert_eq!(fixture.manager.process_idle(), 1);
        assert!(fixture.manager.is_running(&addin));
        fixture.manager.runtime(&addin).unwrap().request_terminate();
        fixture.manager.process_idle();
        assert!(!fixture.manager.is_running(&addin));
        assert_eq!(fixture.log().last().unwrap(), "stop Panel closing=false");
    }

    #[test]
    fn an_add_in_terminating_inside_run_runs_until_the_next_idle_turn() {
        let mut fixture = Fixture::new();
        let addin = fixture.add_program(
            "Quitter",
            "addin",
            Script {
                terminate_in_run: true,
                ..Script::default()
            },
        );
        assert!(fixture.manager.run_script(&addin));
        assert!(fixture.manager.is_running(&addin));
        assert_eq!(fixture.log().last().unwrap(), "run Quitter startup=false");
        fixture.manager.process_idle();
        assert!(!fixture.manager.is_running(&addin));
        assert_eq!(fixture.log().last().unwrap(), "stop Quitter closing=false");
    }

    #[test]
    fn the_store_restores_flags_names_and_linked_programs() {
        let mut fixture = Fixture::new();
        let root = fixture.manager.paths().user_addins();
        let found = fixture.write_program(
            &root,
            "Found",
            r#"{"product": "Fusion", "type": "addin", "runOnStartup": true}"#,
            Script::default(),
        );
        let elsewhere = fixture.dir.path().join("elsewhere");
        let linked = fixture.write_program(
            &elsewhere,
            "Linked",
            r#"{"product": "Fusion", "type": "script"}"#,
            Script::default(),
        );
        let gone = elsewhere.join("Gone/Gone.py");
        let internal = fixture.write_program(
            &elsewhere,
            "Inside",
            r#"{"product": "Fusion"}"#,
            Script::default(),
        );
        let text = format!(
            r#"{{"loadedScripts": [
                {{"name": "Renamed", "path": "{found}", "location": 2, "runOnStartup": false,
                  "isFavorite": true}},
                {{"path": "{linked}", "location": 6, "isRemoved": true}},
                {{"path": "{gone}", "location": 6}},
                {{"path": "_INTERNAL_ADDINS_PATH_/../elsewhere/Inside/Inside.py"}},
                {{"path": "{internal}", "location": 5}}
            ]}}"#,
            gone = gone.display()
        );
        std::fs::write(store::store_path(fixture.manager.paths()), text).unwrap();
        fixture.manager.load(ScanScope::Full);
        let record = fixture.manager.record(&found).unwrap();
        assert_eq!(record.name(), "Renamed");
        assert!(!record.run_on_startup);
        assert!(record.is_favorite);
        // The scan's location wins over the stored one.
        assert_eq!(record.location, LocationType::USER);
        let restored = fixture.manager.record(&linked).unwrap();
        assert_eq!(restored.location, LocationType::LINKED);
        assert!(restored.is_removed);
        assert_eq!(restored.kind(), ScriptKind::Script);
        assert!(fixture.manager.record(&EntryPath::new(&gone)).is_none());
        // Internal and sample locations are never restored from the list alone.
        assert!(fixture.manager.record(&internal).is_none());
        assert_eq!(fixture.manager.count(), 2);
        fixture.manager.save_state();
        let saved = fixture.store_text();
        assert!(saved.contains("\"name\":\t\"Renamed\""));
        assert!(!saved.contains("Gone"));
    }

    #[test]
    fn a_restored_record_without_location_reads_as_linked() {
        let mut fixture = Fixture::new();
        let elsewhere = fixture.dir.path().join("elsewhere");
        let entry = fixture.write_program(
            &elsewhere,
            "Bare",
            r#"{"product": "Fusion", "type": "script"}"#,
            Script::default(),
        );
        std::fs::write(
            store::store_path(fixture.manager.paths()),
            format!(r#"{{"loadedScripts": [{{"path": "{entry}"}}]}}"#),
        )
        .unwrap();
        fixture.manager.load(ScanScope::Refresh);
        let record = fixture.manager.record(&entry).unwrap();
        assert_eq!(record.location, LocationType::UNSET);
        assert!(record.location.is_linked());
    }

    #[test]
    fn startup_runs_flagged_programs_in_order_with_the_marker() {
        let mut fixture = Fixture::new();
        let root = fixture.manager.paths().user_addins();
        let b = fixture.write_program(&root, "Bravo", STARTUP_ADDIN, Script::default());
        let a = fixture.write_program(&root, "Alpha", STARTUP_ADDIN, Script::default());
        fixture.write_program(
            &root,
            "Manual",
            r#"{"product": "Fusion", "type": "addin"}"#,
            Script::default(),
        );
        fixture.manager.load(ScanScope::Full);
        // The marker holds the entry path while the program runs.
        let marker = store::marker_path(fixture.manager.paths());
        let seen = Rc::new(RefCell::new(Vec::new()));
        for entry in [&a, &b] {
            let seen = Rc::clone(&seen);
            let marker = marker.clone();
            let name = entry.name();
            fixture.loader.register(entry.clone(), move || {
                seen.borrow_mut()
                    .push((name.clone(), std::fs::read_to_string(&marker).unwrap()));
                Box::new(TestModule {
                    name: name.clone(),
                    script: Script::default(),
                    log: Rc::new(RefCell::new(Vec::new())),
                })
            });
        }
        assert_eq!(fixture.manager.run_scripts_on_startup(), 2);
        assert_eq!(
            *seen.borrow(),
            [
                ("Alpha".to_owned(), a.as_str().to_owned()),
                ("Bravo".to_owned(), b.as_str().to_owned())
            ]
        );
        assert!(!marker.exists());
        assert!(fixture.manager.is_running(&a) && fixture.manager.is_running(&b));
        assert!(!fixture.manager.is_running_startup());
        assert!(fixture.store_text().contains("\"runOnStartup\":\ttrue"));
    }

    #[test]
    fn the_crash_guard_skips_only_the_marked_program() {
        let mut fixture = Fixture::new();
        let root = fixture.manager.paths().user_addins();
        let crashed = fixture.write_program(&root, "Crashy", STARTUP_ADDIN, Script::default());
        let fine = fixture.write_program(&root, "Fine", STARTUP_ADDIN, Script::default());
        fixture.manager.load(ScanScope::Full);
        store::write_marker(fixture.manager.paths(), &crashed).unwrap();
        assert_eq!(fixture.manager.run_scripts_on_startup(), 1);
        assert_eq!(fixture.log(), ["run Fine startup=true"]);
        assert!(!fixture.manager.record(&crashed).unwrap().run_on_startup);
        assert!(fixture.manager.record(&fine).unwrap().run_on_startup);
        assert_eq!(
            fixture.manager.take_startup_skipped(),
            std::slice::from_ref(&crashed)
        );
        // The next launch runs neither the skipped program nor reads a stale marker.
        let mut next = Fixture::new();
        next.manager.set_paths(fixture.manager.paths().clone());
        next.register_module(&crashed, Script::default());
        next.register_module(&fine, Script::default());
        next.manager.load(ScanScope::Full);
        assert!(!next.manager.record(&crashed).unwrap().run_on_startup);
        assert_eq!(next.manager.run_scripts_on_startup(), 1);
    }

    #[test]
    fn startup_completion_flag_and_event() {
        use crate::events::EventHandler;
        struct Count(Rc<Cell<usize>>);
        impl EventHandler<ApplicationEventArgs> for Count {
            fn notify(&self, args: &ApplicationEventArgs) {
                assert_eq!(args.event_name, "startupCompleted");
                self.0.set(self.0.get() + 1);
            }
        }
        let mut fixture = Fixture::new();
        let root = fixture.manager.paths().user_addins();
        fixture.write_program(&root, "Early", STARTUP_ADDIN, Script::default());
        fixture.manager.load(ScanScope::Full);
        let calls = Rc::new(Cell::new(0));
        let early: Rc<dyn EventHandler<ApplicationEventArgs>> = Rc::new(Count(Rc::clone(&calls)));
        fixture.manager.startup_completed().add(&early);
        assert_eq!(fixture.manager.is_startup_complete(), Ok(false));
        fixture.manager.run_scripts_on_startup();
        assert_eq!(fixture.manager.is_startup_complete(), Ok(false));
        fixture.manager.finish_startup();
        assert_eq!(fixture.manager.is_startup_complete(), Ok(true));
        assert!(fixture.manager.fire_ui_ready());
        assert_eq!(calls.get(), 1);
        let late: Rc<dyn EventHandler<ApplicationEventArgs>> = Rc::new(Count(Rc::clone(&calls)));
        fixture.manager.startup_completed().add(&late);
        assert!(!fixture.manager.fire_ui_ready());
        assert_eq!(calls.get(), 1);
        fixture.manager.set_ui_available(false);
        assert_eq!(
            fixture.manager.is_startup_complete().unwrap_err().code(),
            ErrorCode::InternalValidation
        );
    }

    #[test]
    fn run_on_startup_is_for_addins_and_always_saves() {
        let mut fixture = Fixture::new();
        let script = fixture.add_program("Tool", "script", Script::default());
        let addin = fixture.add_program("Panel", "addin", Script::default());
        let error = fixture
            .manager
            .set_run_on_startup(&script, true)
            .unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        let store_file = store::store_path(fixture.manager.paths());
        assert!(!store_file.exists());
        fixture.manager.set_run_on_startup(&addin, false).unwrap();
        assert!(store_file.exists());
        std::fs::remove_file(&store_file).unwrap();
        fixture.manager.set_run_on_startup(&addin, false).unwrap();
        assert!(store_file.exists());
        assert!(
            fixture
                .manager
                .set_run_on_startup(&EntryPath::new("/x/X.py"), true)
                .is_err()
        );
    }

    #[test]
    fn favorite_saves_only_on_change() {
        let mut fixture = Fixture::new();
        let addin = fixture.add_program("Panel", "addin", Script::default());
        let store_file = store::store_path(fixture.manager.paths());
        assert_eq!(fixture.manager.set_favorite(&addin, false), Ok(true));
        assert!(!store_file.exists());
        assert_eq!(fixture.manager.set_favorite(&addin, true), Ok(true));
        assert!(fixture.store_text().contains("\"isFavorite\":\ttrue"));
    }

    #[test]
    fn hiding_stops_clears_startup_and_saves() {
        let mut fixture = Fixture::new();
        let root = fixture.manager.paths().user_addins();
        let addin = fixture.write_program(&root, "Panel", STARTUP_ADDIN, Script::default());
        fixture.manager.load(ScanScope::Full);
        assert!(fixture.manager.run_script(&addin));
        let store_file = store::store_path(fixture.manager.paths());
        fixture.manager.set_visible(&addin, true).unwrap();
        assert!(!store_file.exists());
        fixture.manager.set_visible(&addin, false).unwrap();
        let record = fixture.manager.record(&addin).unwrap();
        assert!(record.is_removed);
        assert!(!record.run_on_startup);
        assert!(!fixture.manager.is_running(&addin));
        assert!(fixture.store_text().contains("\"isRemoved\":\ttrue"));
        // Hidden programs stay in the table and can still run.
        assert_eq!(fixture.manager.count(), 1);
        fixture.manager.set_visible(&addin, true).unwrap();
        let record = fixture.manager.record(&addin).unwrap();
        assert!(!record.is_removed);
        assert!(!record.run_on_startup);
        assert!(!fixture.manager.is_running(&addin));
        assert!(
            fixture
                .manager
                .set_visible(&EntryPath::new("/x/X.py"), false)
                .is_err()
        );
    }

    #[test]
    fn add_existing_links_and_unlink_removes() {
        let mut fixture = Fixture::new();
        let elsewhere = fixture.dir.path().join("elsewhere");
        let entry = fixture.write_program(
            &elsewhere,
            "Linked",
            r#"{"product": "Fusion", "type": "addin"}"#,
            Script::default(),
        );
        let folder = entry.folder();
        assert_eq!(fixture.manager.add_existing(&folder), Ok(entry.clone()));
        let record = fixture.manager.record(&entry).unwrap();
        assert_eq!(record.location, LocationType::LINKED);
        assert_eq!(record.kind(), ScriptKind::AddIn);
        let launch = std::fs::read_to_string(folder.join(".vscode/launch.json")).unwrap();
        assert!(launch.contains("\"port\":\t9000"));
        assert!(fixture.store_text().contains("\"location\":\t6"));
        // The launch file is never overwritten.
        fixture.manager.set_debug_port(1234);
        fixture.manager.add_existing(&folder).unwrap();
        assert_eq!(
            std::fs::read_to_string(folder.join(".vscode/launch.json")).unwrap(),
            launch
        );
        // A running linked program keeps running after unlink.
        fixture.manager.run_script(&entry);
        assert_eq!(fixture.manager.unlink(&entry), Ok(true));
        assert!(fixture.manager.record(&entry).is_none());
        assert!(fixture.manager.is_running(&entry));
        assert_eq!(fixture.manager.unloaded(), std::slice::from_ref(&entry));
        assert!(!fixture.store_text().contains("Linked"));
    }

    #[test]
    fn add_existing_relinks_known_programs_and_checks_kind() {
        let mut fixture = Fixture::new();
        let user = fixture.add_program("Mine", "addin", Script::default());
        fixture.manager.set_visible(&user, false).unwrap();
        fixture.manager.set_ui_available(false);
        assert_eq!(
            fixture.manager.add_existing(&user.folder()),
            Ok(user.clone())
        );
        let record = fixture.manager.record(&user).unwrap();
        assert!(!record.is_removed);
        assert_eq!(record.location, LocationType::LINKED);
        let launch = std::fs::read_to_string(user.folder().join(".vscode/launch.json")).unwrap();
        assert!(launch.contains("\"port\":\t0"));
        // A user program can now be unlinked.
        assert_eq!(fixture.manager.unlink(&user), Ok(true));
        let other = fixture.add_program("Other", "script", Script::default());
        assert_eq!(
            fixture.manager.unlink(&other).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        // A `type` the probe reads as an add-in but the reader as a script fails.
        let odd = fixture.write_program(
            &fixture.dir.path().join("odd"),
            "Odd",
            r#"{"product": "Fusion", "type": "AddIn"}"#,
            Script::default(),
        );
        assert_eq!(
            fixture
                .manager
                .add_existing(&odd.folder())
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
    }

    #[test]
    fn launch_configuration_follows_the_template() {
        let mut fixture = Fixture::new();
        let folder = fixture.dir.path().join("P");
        std::fs::create_dir_all(&folder).unwrap();
        fixture.manager.write_launch_config(&folder, 4321);
        let written = std::fs::read_to_string(folder.join(".vscode/launch.json")).unwrap();
        let value = JsonValue::parse(&written).unwrap();
        let root = value.as_object().unwrap();
        assert_eq!(
            root.keys().collect::<Vec<_>>(),
            ["version", "configurations"]
        );
        assert!(written.contains("\"port\":\t4321,\n\t\t\t\"host\""));
        assert!(!written.ends_with('\n'));
        let mut paths = fixture.manager.paths().clone();
        paths.templates = fixture.dir.path().join("no-templates");
        fixture.manager.set_paths(paths);
        let other = fixture.dir.path().join("Q");
        std::fs::create_dir_all(&other).unwrap();
        fixture.manager.write_launch_config(&other, 1);
        assert!(!other.join(".vscode").exists());
    }

    #[test]
    fn add_existing_failures() {
        let mut fixture = Fixture::new();
        assert_eq!(
            fixture
                .manager
                .add_existing(Path::new(""))
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        let missing = fixture.dir.path().join("missing");
        assert_eq!(
            fixture.manager.add_existing(&missing).unwrap_err().code(),
            ErrorCode::Unexpected
        );
        let empty = fixture.dir.path().join("Empty");
        std::fs::create_dir_all(&empty).unwrap();
        assert_eq!(
            fixture.manager.add_existing(&empty).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        let foreign = fixture.write_program(
            &fixture.dir.path().join("f"),
            "Foreign",
            r#"{"product": "Inventor", "type": "script"}"#,
            Script::default(),
        );
        assert_eq!(
            fixture
                .manager
                .add_existing(&foreign.folder())
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        // An entry-file path is not a folder.
        assert_eq!(
            fixture
                .manager
                .add_existing(foreign.path())
                .unwrap_err()
                .code(),
            ErrorCode::Unexpected
        );
    }

    struct RecordingEditor {
        generic_fails: bool,
        opened: RefCell<Vec<String>>,
    }

    impl Editor for RecordingEditor {
        fn edit(&self, entry: &Path) -> Result<(), String> {
            self.opened
                .borrow_mut()
                .push(format!("edit {}", entry.display()));
            if self.generic_fails {
                Err("no editor".to_owned())
            } else {
                Ok(())
            }
        }

        fn open_file(&self, file: &Path) -> Result<(), String> {
            self.opened.borrow_mut().push(format!(
                "open {}",
                file.file_name().unwrap().to_string_lossy()
            ));
            Ok(())
        }
    }

    #[test]
    fn edit_rules() {
        let mut fixture = Fixture::new();
        let root = fixture.manager.paths().user_scripts();
        let locked = fixture.write_program(
            &root,
            "Locked",
            r#"{"product": "Fusion", "type": "script", "editEnabled": false}"#,
            Script::default(),
        );
        let open = fixture.write_program(
            &root,
            "Open",
            r#"{"product": "Fusion", "type": "script"}"#,
            Script::default(),
        );
        let native_folder = root.join("Native");
        std::fs::create_dir_all(&native_folder).unwrap();
        let native = native_folder.join(format!("Native.{}", HostType::Cpp.entry_extension()));
        std::fs::write(&native, "binary").unwrap();
        std::fs::write(
            native_folder.join("Native.manifest"),
            r#"{"product": "Fusion", "type": "script"}"#,
        )
        .unwrap();
        std::fs::write(native_folder.join("Native.cxx"), "").unwrap();
        std::fs::write(native_folder.join("Native.cpp"), "").unwrap();
        fixture.scan(&root, LocationType::USER);
        let native = EntryPath::new(native);
        assert_eq!(
            fixture.manager.edit(&open).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        let editor = Rc::new(RecordingEditor {
            generic_fails: true,
            opened: RefCell::new(Vec::new()),
        });
        fixture.manager.set_editor(editor.clone());
        assert_eq!(
            fixture.manager.edit(&locked).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        assert!(editor.opened.borrow().is_empty());
        assert_eq!(
            fixture.manager.edit(&open).unwrap_err().message(),
            "no editor"
        );
        assert_eq!(fixture.manager.edit(&native), Ok(true));
        assert_eq!(
            editor.opened.borrow().last().map(String::as_str),
            Some("open Native.cpp")
        );
        let working = Rc::new(RecordingEditor {
            generic_fails: false,
            opened: RefCell::new(Vec::new()),
        });
        fixture.manager.set_editor(working.clone());
        assert_eq!(fixture.manager.edit(&native), Ok(true));
        assert_eq!(working.opened.borrow().len(), 1);
    }
}
