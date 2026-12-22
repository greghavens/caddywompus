//! The script manager: the table of known programs, the running table and the lifecycle.
//!
//! The manager is keyed by entry path (see [`EntryPath`]). It owns:
//!
//! * the record of every known program (manifest data, location, per-user flags);
//! * one host factory per host type and the running table of live hosts;
//! * the stored run/stop context, the active-program stack and the event hub;
//! * the idle task queue (queued runs) and the "last run" list (at most 10 entries).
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
//! **Shutdown** stores the closing context, takes the whole running table, calls every
//! host's `stop` in ascending entry-path order, and reports true only when every `stop`
//! returned true.

use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};
use std::fmt;
use std::rc::Rc;

use crate::context::RunStopContext;
use crate::discovery::{BundleInfo, ScanReport};
use crate::enums::{HostType, LocationType, ScriptKind};
use crate::events::{CustomEvents, EventHub};
use crate::hosts::{
    Console, HostEnvironment, InterpretedHost, ModuleLoader, NativeHost, ProgramSpec, ScriptHost,
};
use crate::manifest::Manifest;
use crate::paths::{EntryPath, HostPaths};

/// The program name that is never run.
pub const NEVER_RUN_NAME: &str = "NativeTrackpad";

/// The number of entries the last-run list keeps.
pub const LAST_RUN_CAPACITY: usize = 10;

/// What the manager knows about one program.
#[derive(Clone, Debug, PartialEq)]
pub struct ScriptRecord {
    /// The entry file.
    pub entry: EntryPath,
    /// The host type from the entry extension.
    pub host_type: HostType,
    /// The manifest.
    pub manifest: Manifest,
    /// The location type the scan registered it with.
    pub location: LocationType,
    /// Whether it was registered as a linked folder.
    pub linked: bool,
    /// The store bundle it came from.
    pub bundle: Option<BundleInfo>,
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
            entry,
            host_type,
            manifest,
            location,
            linked: false,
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

    /// The program name (the folder name).
    #[must_use]
    pub fn name(&self) -> String {
        self.entry.name()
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
}

/// Makes a host for one program.
pub type HostFactory = Rc<dyn Fn(HostEnvironment) -> Box<dyn ScriptHost>>;

/// A queued idle task.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum IdleTask {
    /// Run a program (the default asynchronous `Script.run`).
    Run(EntryPath),
}

/// The script manager.
pub struct ScriptManager {
    paths: HostPaths,
    language: String,
    records: BTreeMap<EntryPath, ScriptRecord>,
    running: BTreeMap<EntryPath, Box<dyn ScriptHost>>,
    factories: HashMap<HostType, HostFactory>,
    loaders: HashMap<HostType, Rc<dyn ModuleLoader>>,
    context: RunStopContext,
    hub: EventHub,
    custom_events: CustomEvents,
    console: Console,
    tasks: VecDeque<IdleTask>,
    last_run: VecDeque<EntryPath>,
    stopping: BTreeSet<EntryPath>,
    running_startup: bool,
    stop_notifications: Rc<Cell<usize>>,
    debug_mode: bool,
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
    /// A manager over these folders for a user whose language id is `language`, with the
    /// standard hosts registered for every host type that has a loader.
    #[must_use]
    pub fn new(
        paths: HostPaths,
        language: impl Into<String>,
        loaders: HashMap<HostType, Rc<dyn ModuleLoader>>,
    ) -> Self {
        let hub = EventHub::new();
        let stop_notifications = Rc::new(Cell::new(0));
        let mut manager = Self {
            paths,
            language: language.into(),
            records: BTreeMap::new(),
            running: BTreeMap::new(),
            factories: HashMap::new(),
            loaders,
            context: RunStopContext::new(),
            custom_events: CustomEvents::new(hub.clone()),
            hub,
            console: Console::new(),
            tasks: VecDeque::new(),
            last_run: VecDeque::new(),
            stopping: BTreeSet::new(),
            running_startup: false,
            stop_notifications,
            debug_mode: false,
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

    /// The user's language id.
    #[must_use]
    pub fn language(&self) -> &str {
        &self.language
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

    /// Whether the start-up pass is running.
    #[must_use]
    pub const fn is_running_startup(&self) -> bool {
        self.running_startup
    }

    pub(crate) fn set_running_startup(&mut self, value: bool) {
        self.running_startup = value;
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
        let Some(record) = self.records.get(entry).cloned() else {
            return false;
        };
        if record.name() == NEVER_RUN_NAME {
            return false;
        }
        let debug = self.debug_mode;
        if let Some(mut host) = self.running.remove(entry) {
            self.hub.release_all_handlers(entry.as_str());
            let outcome = host.run(&self.context, debug);
            if outcome.success && !outcome.ended {
                self.running.insert(entry.clone(), host);
            }
            return outcome.success;
        }
        let Some(factory) = self.factories.get(&record.host_type).cloned() else {
            return false;
        };
        let Some(environment) = self.environment(&record) else {
            return false;
        };
        let mut host = factory(environment);
        if record.kind() == ScriptKind::AddIn {
            self.console
                .write(format!("starting add-in {}", record.name()));
        }
        let outcome = host.run(&self.context, debug);
        if outcome.success && !outcome.ended {
            self.running.insert(entry.clone(), host);
        }
        self.remember_run(entry);
        outcome.success
    }

    /// Stops a program. A program in the running table gets its host's `stop`, leaves the
    /// table, and loses every handler it registered; the result is the host's. Any other
    /// program only loses its handlers, and the result is true.
    pub fn stop_script(&mut self, entry: &EntryPath) -> bool {
        let Some(mut host) = self.running.remove(entry) else {
            self.hub.release_all_handlers(entry.as_str());
            return true;
        };
        self.stopping.insert(entry.clone());
        if self
            .records
            .get(entry)
            .is_some_and(|record| record.kind() == ScriptKind::AddIn)
        {
            self.console
                .write(format!("stopping add-in {}", entry.name()));
        }
        let result = host.stop(&self.context);
        self.stopping.remove(entry);
        self.hub.release_all_handlers(entry.as_str());
        result
    }

    /// Application shutdown: every running program is stopped in ascending entry-path
    /// order with the closing context; true only when every `stop` returned true.
    pub fn fire_closing_down(&mut self) -> bool {
        self.context = RunStopContext::closing();
        let running = std::mem::take(&mut self.running);
        let mut all = true;
        for (_entry, mut host) in running {
            all &= host.stop(&self.context);
        }
        all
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
        let requested: Vec<EntryPath> = self
            .running
            .iter()
            .filter(|(_, host)| {
                host.runtime()
                    .is_some_and(|runtime| runtime.take_terminate_request())
            })
            .map(|(entry, _)| entry.clone())
            .collect();
        for entry in requested {
            self.stop_script(&entry);
        }
    }

    /// The runtime state of a running program.
    #[must_use]
    pub fn runtime(&self, entry: &EntryPath) -> Option<Rc<crate::hosts::ProgramRuntime>> {
        self.running.get(entry).and_then(|host| host.runtime())
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use std::cell::RefCell;
    use std::path::Path;

    use super::*;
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
            runtime: &ProgramRuntime,
        ) -> Result<bool, ProgramFailure> {
            self.log.borrow_mut().push(format!(
                "run {} startup={}",
                self.name,
                context.flag("IsApplicationStartup").unwrap_or(false)
            ));
            if self.script.stay_loaded {
                runtime.set_auto_terminate(false);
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
            _runtime: &ProgramRuntime,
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
            let paths = HostPaths::under(dir.path());
            for folder in [
                &paths.user_data,
                &paths.internal_addins,
                &paths.standard_installed,
            ] {
                std::fs::create_dir_all(folder).unwrap();
            }
            std::fs::create_dir_all(paths.user_addins()).unwrap();
            std::fs::create_dir_all(paths.user_scripts()).unwrap();
            for root in &paths.sample_roots {
                std::fs::create_dir_all(root).unwrap();
            }
            Self {
                manager: ScriptManager::new(paths, "en-US", loaders),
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
            let log = Rc::clone(&self.log);
            let name = name.to_owned();
            self.loader.register(entry.clone(), move || {
                Box::new(TestModule {
                    name: name.clone(),
                    script: script.clone(),
                    log: Rc::clone(&log),
                })
            });
            entry
        }

        pub(crate) fn add_program(&mut self, name: &str, kind: &str, script: Script) -> EntryPath {
            let root = self.manager.paths().user_addins();
            let manifest = format!(r#"{{"product": "Fusion", "type": "{kind}"}}"#);
            let entry = self.write_program(&root, name, &manifest, script);
            let report = crate::discovery::scan_root(&root, LocationType::User, "en-US");
            self.manager.add_scan(report);
            entry
        }

        pub(crate) fn log(&self) -> Vec<String> {
            self.log.borrow().clone()
        }
    }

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
        let mut bare = ScriptManager::new(fixture.manager.paths().clone(), "en-US", HashMap::new());
        let root = fixture.manager.paths().user_addins();
        bare.add_scan(crate::discovery::scan_root(
            &root,
            LocationType::User,
            "en-US",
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
}
