//! The language hosts and the contract a program module meets.
//!
//! The manager runs every program through a host made by the factory registered for the
//! program's host type. A host loads the program's module through a [`ModuleLoader`] (the
//! embedded interpreter, the native module loader, or an in-process registry of programs
//! written in Rust) and calls its entry points:
//!
//! * **Python** calls `run(context)` with the context as a `dict`; a raised exception is
//!   written to the console as a script error and the run fails, so the program never
//!   counts as running and never receives `stop`. A successful script with auto-terminate
//!   set ends at once. A raising `stop` is written to the console too, yet the host's stop
//!   still reports success and the program is unloaded.
//! * **TypeScript** refuses to run a program whose transpile reported an error; otherwise
//!   it evaluates the main module, then `stop()` is called for add-ins when they stop.
//!   The host's stop always reports success: a missing `stop` is skipped, a throwing one
//!   is reported as a warning, and the program is unloaded either way.
//! * **C++** needs an exported `run`; a missing export unloads the module and fails. A
//!   `run` that returns false is followed at once by a full stop (the `stop` export if
//!   present, the unload, the stop notification), and the host still reports success.
//!   The result of `stop` is ignored.

use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::fmt;
use std::rc::Rc;

use crate::context::{ContextCall, RunStopContext};
use crate::enums::{HostType, ScriptKind};
use crate::events::ActiveScriptStack;
use crate::paths::EntryPath;

/// What a host knows about the program it runs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ProgramSpec {
    /// The entry path (also the program's id for ownership).
    pub entry: EntryPath,
    /// The program kind.
    pub kind: ScriptKind,
    /// The host type.
    pub host_type: HostType,
}

impl ProgramSpec {
    /// The default of the auto-terminate flag: true for scripts, false otherwise.
    #[must_use]
    pub const fn default_auto_terminate(&self) -> bool {
        matches!(self.kind, ScriptKind::Script)
    }

    /// The name of the module the program's entry file is executed in (see
    /// [`sandbox_module_name`]).
    #[must_use]
    pub fn module_name(&self) -> String {
        sandbox_module_name(self.entry.as_str())
    }
}

/// The module name an interpreted program runs under: `__main__` followed directly by the
/// entry file's full path, URL-encoded byte by byte over its UTF-8 form. The bytes `0-9`,
/// `A-Z`, `a-z`, `-`, `_`, `.` and `~` stay; every other byte (separators, spaces, colons
/// and each byte of a non-ASCII character) becomes `%` and two upper-case hex digits. The
/// path is used as given, without separator conversion. So inside a program `__name__` is
/// neither `"__main__"` nor the folder name.
#[must_use]
pub fn sandbox_module_name(entry: &str) -> String {
    let mut name = String::from("__main__");
    for byte in entry.bytes() {
        if byte.is_ascii_alphanumeric() || matches!(byte, b'-' | b'_' | b'.' | b'~') {
            name.push(char::from(byte));
        } else {
            name.push_str(&format!("%{byte:02X}"));
        }
    }
    name
}

/// The per-program runtime state a module can reach (`cw.autoTerminate`,
/// `cw.terminate()`).
#[derive(Debug)]
pub struct ProgramRuntime {
    auto_terminate: Cell<bool>,
    terminate_requested: Cell<bool>,
}

impl ProgramRuntime {
    /// A runtime with the given auto-terminate default.
    #[must_use]
    pub fn new(auto_terminate: bool) -> Self {
        Self {
            auto_terminate: Cell::new(auto_terminate),
            terminate_requested: Cell::new(false),
        }
    }

    /// The auto-terminate flag.
    #[must_use]
    pub fn auto_terminate(&self) -> bool {
        self.auto_terminate.get()
    }

    /// Sets the auto-terminate flag.
    pub fn set_auto_terminate(&self, value: bool) {
        self.auto_terminate.set(value);
    }

    /// `cw.terminate()`: nothing stops during the call. The manager stops the program at
    /// its next idle turn, so an add-in that calls it from inside `run` is first entered as
    /// running and then stopped.
    pub fn request_terminate(&self) {
        self.terminate_requested.set(true);
    }

    /// Whether termination was requested (and clears the request).
    pub fn take_terminate_request(&self) -> bool {
        self.terminate_requested.replace(false)
    }

    /// Whether termination is pending.
    #[must_use]
    pub fn is_terminate_requested(&self) -> bool {
        self.terminate_requested.get()
    }
}

/// A failure raised by a program's entry point: the message and, for Python, the
/// formatted traceback lines.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ProgramFailure {
    /// The failure text written to the console.
    pub message: String,
}

impl ProgramFailure {
    /// A failure with this text.
    #[must_use]
    pub fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
        }
    }
}

/// A loaded program module.
pub trait ProgramModule {
    /// The program's `run`. Python and TypeScript modules return `Ok(true)` when the entry
    /// point returned normally; a C++ module returns the `bool` its export returned.
    fn run(
        &mut self,
        context: &ContextArgument,
        runtime: &Rc<ProgramRuntime>,
    ) -> Result<bool, ProgramFailure>;

    /// Whether the module defines `stop`.
    fn has_stop(&self) -> bool;

    /// The program's `stop`, called only when [`ProgramModule::has_stop`] is true.
    fn stop(
        &mut self,
        context: &ContextArgument,
        runtime: &Rc<ProgramRuntime>,
    ) -> Result<bool, ProgramFailure>;

    /// Whether the module defines `run` (a C++ module without the export fails to start).
    fn has_run(&self) -> bool {
        true
    }

    /// Transpile errors (TypeScript): a non-empty list refuses the run.
    fn transpile_errors(&self) -> Vec<String> {
        Vec::new()
    }
}

/// The context argument in the form the language receives it.
#[derive(Clone, Debug, PartialEq)]
pub enum ContextArgument {
    /// Python and TypeScript: the JSON object.
    Object(serde_json::Map<String, serde_json::Value>),
    /// C++: the rewritten JSON text.
    Text(String),
}

impl ContextArgument {
    /// The JSON object (decoding the C++ text when needed).
    #[must_use]
    pub fn flag(&self, key: &str) -> Option<bool> {
        match self {
            Self::Object(object) => object.get(key).and_then(serde_json::Value::as_bool),
            Self::Text(text) => serde_json::from_str::<serde_json::Value>(text)
                .ok()
                .and_then(|value| value.get(key).and_then(serde_json::Value::as_bool)),
        }
    }
}

/// Loads program modules.
pub trait ModuleLoader {
    /// Loads the module of a program; `None` when it cannot be loaded.
    fn load(&self, program: &ProgramSpec) -> Option<Box<dyn ProgramModule>>;
}

/// The text-command console (the TEXT COMMANDS window): lines in write order.
#[derive(Clone, Debug, Default)]
pub struct Console {
    lines: Rc<RefCell<Vec<String>>>,
}

impl Console {
    /// An empty console.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Writes a line.
    pub fn write(&self, line: impl Into<String>) {
        self.lines.borrow_mut().push(line.into());
    }

    /// Every line so far.
    #[must_use]
    pub fn lines(&self) -> Vec<String> {
        self.lines.borrow().clone()
    }

    /// Removes and returns every line.
    pub fn take(&self) -> Vec<String> {
        std::mem::take(&mut *self.lines.borrow_mut())
    }
}

/// The result tag a failed program run reports on the console.
pub const SCRIPT_ERROR: &str = "SCRIPT ERROR";

/// What a host's `run` reports to the manager.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RunOutcome {
    /// The host's success result.
    pub success: bool,
    /// Whether the program ended during the run (an auto-terminating script, or a
    /// termination requested inside `run`).
    pub ended: bool,
}

/// What every host offers the manager.
pub trait ScriptHost {
    /// Runs the program.
    fn run(&mut self, context: &RunStopContext, debug: bool) -> RunOutcome;

    /// Stops the program: calls its `stop` where the language has one and unloads it.
    /// Returns the host's stop result.
    fn stop(&mut self, context: &RunStopContext) -> bool;

    /// Whether the program's module is loaded.
    fn is_loaded(&self) -> bool;

    /// The program's runtime state, while loaded.
    fn runtime(&self) -> Option<Rc<ProgramRuntime>>;
}

/// Everything a host needs from its surroundings.
#[derive(Clone)]
pub struct HostEnvironment {
    /// The program.
    pub program: ProgramSpec,
    /// The module loader for this host type.
    pub loader: Rc<dyn ModuleLoader>,
    /// The console.
    pub console: Console,
    /// The active-program stack.
    pub active: ActiveScriptStack,
}

impl fmt::Debug for HostEnvironment {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("HostEnvironment")
            .field("program", &self.program)
            .finish_non_exhaustive()
    }
}

struct Loaded {
    module: Box<dyn ProgramModule>,
    runtime: Rc<ProgramRuntime>,
}

/// The host of the interpreted languages (Python and TypeScript).
pub struct InterpretedHost {
    environment: HostEnvironment,
    loaded: Option<Loaded>,
}

impl fmt::Debug for InterpretedHost {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("InterpretedHost")
            .field("environment", &self.environment)
            .field("loaded", &self.loaded.is_some())
            .finish()
    }
}

impl InterpretedHost {
    /// A host for one program.
    #[must_use]
    pub fn new(environment: HostEnvironment) -> Self {
        Self {
            environment,
            loaded: None,
        }
    }

    fn argument(&self, context: &RunStopContext, call: ContextCall) -> ContextArgument {
        ContextArgument::Object(context.argument(call))
    }

    fn report_failure(&self, failure: &ProgramFailure) {
        self.environment.console.write(format!(
            "{SCRIPT_ERROR}: {}: {}",
            self.environment.program.entry, failure.message
        ));
    }

    fn unload(&mut self) {
        self.loaded = None;
    }

    fn end(&mut self, context: &RunStopContext) -> bool {
        let argument = self.argument(context, ContextCall::Stop);
        if let Some(loaded) = self.loaded.as_mut()
            && loaded.module.has_stop()
        {
            let id = self.environment.program.entry.to_string();
            let outcome = self.environment.active.with(&id, "stop", || {
                loaded.module.stop(&argument, &loaded.runtime)
            });
            if let Err(failure) = outcome {
                // A raising `stop` (Python or TypeScript) is only reported: the host's stop
                // still succeeds and the program is unloaded.
                self.report_failure(&failure);
            }
        }
        self.unload();
        true
    }
}

impl ScriptHost for InterpretedHost {
    fn run(&mut self, context: &RunStopContext, _debug: bool) -> RunOutcome {
        let failed = RunOutcome {
            success: false,
            ended: true,
        };
        if self.loaded.is_none() {
            let Some(module) = self.environment.loader.load(&self.environment.program) else {
                self.report_failure(&ProgramFailure::new("the program could not be loaded"));
                return failed;
            };
            let runtime = Rc::new(ProgramRuntime::new(
                self.environment.program.default_auto_terminate(),
            ));
            self.loaded = Some(Loaded { module, runtime });
        }
        let errors = self
            .loaded
            .as_ref()
            .map(|loaded| loaded.module.transpile_errors())
            .unwrap_or_default();
        if !errors.is_empty() {
            self.report_failure(&ProgramFailure::new(errors.join("\n")));
            self.unload();
            return failed;
        }
        let argument = self.argument(context, ContextCall::Run);
        let id = self.environment.program.entry.to_string();
        let outcome = {
            let loaded = self.loaded.as_mut().expect("module loaded above");
            self.environment
                .active
                .with(&id, "run", || loaded.module.run(&argument, &loaded.runtime))
        };
        if let Err(failure) = outcome {
            self.report_failure(&failure);
            self.unload();
            return failed;
        }
        let runtime = self
            .loaded
            .as_ref()
            .map(|loaded| Rc::clone(&loaded.runtime))
            .expect("module loaded above");
        if runtime.auto_terminate() {
            self.end(context);
            return RunOutcome {
                success: true,
                ended: true,
            };
        }
        RunOutcome {
            success: true,
            ended: false,
        }
    }

    fn stop(&mut self, context: &RunStopContext) -> bool {
        if self.loaded.is_none() {
            return true;
        }
        self.end(context)
    }

    fn is_loaded(&self) -> bool {
        self.loaded.is_some()
    }

    fn runtime(&self) -> Option<Rc<ProgramRuntime>> {
        self.loaded
            .as_ref()
            .map(|loaded| Rc::clone(&loaded.runtime))
    }
}

/// The host of native (C++) programs.
pub struct NativeHost {
    environment: HostEnvironment,
    loaded: Option<Loaded>,
    stop_notifications: Rc<Cell<usize>>,
}

impl fmt::Debug for NativeHost {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("NativeHost")
            .field("environment", &self.environment)
            .field("loaded", &self.loaded.is_some())
            .finish_non_exhaustive()
    }
}

impl NativeHost {
    /// A host for one program; `stop_notifications` counts the stop notifications it fires.
    #[must_use]
    pub fn new(environment: HostEnvironment, stop_notifications: Rc<Cell<usize>>) -> Self {
        Self {
            environment,
            loaded: None,
            stop_notifications,
        }
    }

    fn full_stop(&mut self, context: &RunStopContext) {
        let argument = ContextArgument::Text(context.cpp_argument_text(ContextCall::Stop));
        if let Some(loaded) = self.loaded.as_mut()
            && loaded.module.has_stop()
        {
            let id = self.environment.program.entry.to_string();
            // The export's bool is ignored, and so is a failure.
            let _ignored = self.environment.active.with(&id, "stop", || {
                loaded.module.stop(&argument, &loaded.runtime)
            });
        }
        self.loaded = None;
        self.stop_notifications
            .set(self.stop_notifications.get() + 1);
    }
}

impl ScriptHost for NativeHost {
    fn run(&mut self, context: &RunStopContext, _debug: bool) -> RunOutcome {
        let failed = RunOutcome {
            success: false,
            ended: true,
        };
        if self.loaded.is_none() {
            let Some(module) = self.environment.loader.load(&self.environment.program) else {
                return failed;
            };
            let runtime = Rc::new(ProgramRuntime::new(
                self.environment.program.default_auto_terminate(),
            ));
            self.loaded = Some(Loaded { module, runtime });
        }
        if !self
            .loaded
            .as_ref()
            .is_some_and(|loaded| loaded.module.has_run())
        {
            self.loaded = None;
            return failed;
        }
        let argument = ContextArgument::Text(context.cpp_argument_text(ContextCall::Run));
        let id = self.environment.program.entry.to_string();
        let returned = {
            let loaded = self.loaded.as_mut().expect("module loaded above");
            self.environment
                .active
                .with(&id, "run", || loaded.module.run(&argument, &loaded.runtime))
        };
        let returned = returned.unwrap_or(false);
        if !returned {
            self.full_stop(context);
            return RunOutcome {
                success: true,
                ended: true,
            };
        }
        let runtime = self.runtime().expect("module loaded above");
        if runtime.auto_terminate() {
            self.full_stop(context);
            return RunOutcome {
                success: true,
                ended: true,
            };
        }
        RunOutcome {
            success: true,
            ended: false,
        }
    }

    fn stop(&mut self, context: &RunStopContext) -> bool {
        if self.loaded.is_some() {
            self.full_stop(context);
        }
        true
    }

    fn is_loaded(&self) -> bool {
        self.loaded.is_some()
    }

    fn runtime(&self) -> Option<Rc<ProgramRuntime>> {
        self.loaded
            .as_ref()
            .map(|loaded| Rc::clone(&loaded.runtime))
    }
}

/// A function that makes a fresh program module.
pub type ModuleFactory = Rc<dyn Fn() -> Box<dyn ProgramModule>>;

/// A loader backed by an in-process table of program factories, keyed by entry path: the
/// way programs written in Rust (and test programs) plug into the host.
#[derive(Default)]
pub struct RegistryLoader {
    factories: RefCell<BTreeMap<EntryPath, ModuleFactory>>,
}

impl fmt::Debug for RegistryLoader {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RegistryLoader")
            .field(
                "programs",
                &self.factories.borrow().keys().collect::<Vec<_>>(),
            )
            .finish()
    }
}

impl RegistryLoader {
    /// An empty registry.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers the module factory for an entry path.
    pub fn register(
        &self,
        entry: EntryPath,
        factory: impl Fn() -> Box<dyn ProgramModule> + 'static,
    ) {
        self.factories.borrow_mut().insert(entry, Rc::new(factory));
    }
}

impl ModuleLoader for RegistryLoader {
    fn load(&self, program: &ProgramSpec) -> Option<Box<dyn ProgramModule>> {
        let factory = self.factories.borrow().get(&program.entry).cloned()?;
        Some(factory())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::context::{IS_APPLICATION_CLOSING, IS_APPLICATION_STARTUP};

    #[derive(Default)]
    struct Behaviour {
        run_result: Option<Result<bool, ProgramFailure>>,
        stop_result: Option<Result<bool, ProgramFailure>>,
        has_stop: bool,
        has_run: bool,
        keep_alive: bool,
        terminate_in_run: bool,
        errors: Vec<String>,
    }

    struct Probe {
        behaviour: Rc<Behaviour>,
        log: Rc<RefCell<Vec<String>>>,
        active: ActiveScriptStack,
    }

    impl ProgramModule for Probe {
        fn run(
            &mut self,
            context: &ContextArgument,
            runtime: &Rc<ProgramRuntime>,
        ) -> Result<bool, ProgramFailure> {
            self.log.borrow_mut().push(format!(
                "run startup={:?} active={:?}",
                context.flag(IS_APPLICATION_STARTUP),
                self.active.active()
            ));
            if self.behaviour.keep_alive {
                runtime.set_auto_terminate(false);
            }
            if self.behaviour.terminate_in_run {
                runtime.request_terminate();
            }
            self.behaviour.run_result.clone().unwrap_or(Ok(true))
        }

        fn has_stop(&self) -> bool {
            self.behaviour.has_stop
        }

        fn stop(
            &mut self,
            context: &ContextArgument,
            _runtime: &Rc<ProgramRuntime>,
        ) -> Result<bool, ProgramFailure> {
            self.log.borrow_mut().push(format!(
                "stop closing={:?}",
                context.flag(IS_APPLICATION_CLOSING)
            ));
            self.behaviour.stop_result.clone().unwrap_or(Ok(true))
        }

        fn has_run(&self) -> bool {
            self.behaviour.has_run
        }

        fn transpile_errors(&self) -> Vec<String> {
            self.behaviour.errors.clone()
        }
    }

    fn environment(
        kind: ScriptKind,
        host_type: HostType,
        behaviour: Behaviour,
    ) -> (HostEnvironment, Rc<RefCell<Vec<String>>>) {
        let entry = EntryPath::new(format!("/p/Demo/Demo.{}", host_type.entry_extension()));
        let loader = RegistryLoader::new();
        let log = Rc::new(RefCell::new(Vec::new()));
        let behaviour = Rc::new(Behaviour {
            has_run: true,
            ..behaviour
        });
        let active = ActiveScriptStack::new();
        {
            let log = Rc::clone(&log);
            let active = active.clone();
            loader.register(entry.clone(), move || {
                Box::new(Probe {
                    behaviour: Rc::clone(&behaviour),
                    log: Rc::clone(&log),
                    active: active.clone(),
                })
            });
        }
        (
            HostEnvironment {
                program: ProgramSpec {
                    entry,
                    kind,
                    host_type,
                },
                loader: Rc::new(loader),
                console: Console::new(),
                active,
            },
            log,
        )
    }

    #[test]
    fn module_names_encode_the_entry_path() {
        assert_eq!(
            sandbox_module_name("/p/My Tool/My Tool.py"),
            "__main__%2Fp%2FMy%20Tool%2FMy%20Tool.py"
        );
        assert_eq!(
            sandbox_module_name(r"C:\a+b\é~_-.ts"),
            "__main__C%3A%5Ca%2Bb%5C%C3%A9~_-.ts"
        );
        let spec = ProgramSpec {
            entry: EntryPath::new("/x/A/A.py"),
            kind: ScriptKind::AddIn,
            host_type: HostType::Python,
        };
        assert_eq!(spec.module_name(), "__main__%2Fx%2FA%2FA.py");
    }

    #[test]
    fn python_script_runs_and_auto_terminates() {
        let (env, log) = environment(
            ScriptKind::Script,
            HostType::Python,
            Behaviour {
                has_stop: true,
                ..Behaviour::default()
            },
        );
        let mut host = InterpretedHost::new(env);
        let outcome = host.run(&RunStopContext::api_run(), false);
        assert_eq!(
            outcome,
            RunOutcome {
                success: true,
                ended: true
            }
        );
        assert!(!host.is_loaded());
        assert_eq!(
            *log.borrow(),
            [
                "run startup=Some(false) active=Some(\"/p/Demo/Demo.py\")",
                "stop closing=Some(false)"
            ]
        );
    }

    #[test]
    fn python_addin_keeps_running_until_stopped() {
        let (env, log) = environment(
            ScriptKind::AddIn,
            HostType::Python,
            Behaviour {
                has_stop: true,
                ..Behaviour::default()
            },
        );
        let mut host = InterpretedHost::new(env);
        let outcome = host.run(&RunStopContext::startup(), false);
        assert!(outcome.success && !outcome.ended);
        assert!(host.is_loaded());
        assert!(!host.runtime().unwrap().auto_terminate());
        assert!(host.stop(&RunStopContext::closing()));
        assert!(!host.is_loaded());
        assert_eq!(log.borrow()[1], "stop closing=Some(true)");
    }

    #[test]
    fn a_raising_run_fails_and_is_reported() {
        let (env, log) = environment(
            ScriptKind::AddIn,
            HostType::Python,
            Behaviour {
                run_result: Some(Err(ProgramFailure::new("Traceback: boom"))),
                has_stop: true,
                ..Behaviour::default()
            },
        );
        let console = env.console.clone();
        let mut host = InterpretedHost::new(env);
        let outcome = host.run(&RunStopContext::api_run(), false);
        assert!(!outcome.success);
        assert!(!host.is_loaded());
        // No stop for a program whose run raised.
        assert_eq!(log.borrow().len(), 1);
        assert_eq!(
            console.lines(),
            ["SCRIPT ERROR: /p/Demo/Demo.py: Traceback: boom"]
        );
    }

    #[test]
    fn a_script_can_stay_loaded_and_terminate_later() {
        let (env, _log) = environment(
            ScriptKind::Script,
            HostType::Python,
            Behaviour {
                keep_alive: true,
                ..Behaviour::default()
            },
        );
        let mut host = InterpretedHost::new(env);
        let outcome = host.run(&RunStopContext::api_run(), false);
        assert!(outcome.success && !outcome.ended);
        assert!(host.is_loaded());
        let (env, _log) = environment(
            ScriptKind::AddIn,
            HostType::Python,
            Behaviour {
                terminate_in_run: true,
                ..Behaviour::default()
            },
        );
        let mut host = InterpretedHost::new(env);
        let outcome = host.run(&RunStopContext::api_run(), false);
        assert!(outcome.success && !outcome.ended);
        assert!(host.is_loaded());
        assert!(host.runtime().unwrap().is_terminate_requested());
    }

    #[test]
    fn interpreted_stop_reports_success_whatever_stop_does() {
        for host_type in [HostType::Python, HostType::TypeScript] {
            // A throwing stop is reported, the program is unloaded, the result is true.
            let (env, log) = environment(
                ScriptKind::AddIn,
                host_type,
                Behaviour {
                    has_stop: true,
                    stop_result: Some(Err(ProgramFailure::new("stop broke"))),
                    ..Behaviour::default()
                },
            );
            let console = env.console.clone();
            let mut host = InterpretedHost::new(env);
            assert!(host.run(&RunStopContext::api_run(), false).success);
            assert!(host.stop(&RunStopContext::api_stop()));
            assert!(!host.is_loaded());
            assert_eq!(log.borrow().len(), 2);
            assert_eq!(console.lines().len(), 1);
            assert!(console.lines()[0].contains("stop broke"));
            // No stop export: nothing is called and the result is still true.
            let (env, log) = environment(ScriptKind::AddIn, host_type, Behaviour::default());
            let mut host = InterpretedHost::new(env);
            assert!(host.run(&RunStopContext::api_run(), false).success);
            assert!(host.stop(&RunStopContext::api_stop()));
            assert!(!host.is_loaded());
            assert_eq!(log.borrow().len(), 1);
            // A host that is not running answers true without doing anything.
            assert!(host.stop(&RunStopContext::api_stop()));
        }
    }

    #[test]
    fn typescript_transpile_errors_refuse_the_run() {
        let (env, log) = environment(
            ScriptKind::Script,
            HostType::TypeScript,
            Behaviour {
                errors: vec!["first".into(), "second".into()],
                ..Behaviour::default()
            },
        );
        let console = env.console.clone();
        let mut host = InterpretedHost::new(env);
        assert!(!host.run(&RunStopContext::api_run(), false).success);
        assert!(log.borrow().is_empty());
        assert_eq!(
            console.lines(),
            ["SCRIPT ERROR: /p/Demo/Demo.ts: first\nsecond"]
        );
    }

    #[test]
    fn cpp_false_run_stops_at_once_but_reports_success() {
        let (env, log) = environment(
            ScriptKind::AddIn,
            HostType::Cpp,
            Behaviour {
                run_result: Some(Ok(false)),
                has_stop: true,
                ..Behaviour::default()
            },
        );
        let notifications = Rc::new(Cell::new(0));
        let mut host = NativeHost::new(env, Rc::clone(&notifications));
        let outcome = host.run(&RunStopContext::api_run(), false);
        assert_eq!(
            outcome,
            RunOutcome {
                success: true,
                ended: true
            }
        );
        assert!(!host.is_loaded());
        assert_eq!(notifications.get(), 1);
        assert_eq!(log.borrow()[1], "stop closing=Some(false)");
    }

    #[test]
    fn cpp_stop_result_is_ignored_and_missing_run_fails() {
        let (env, _log) = environment(
            ScriptKind::AddIn,
            HostType::Cpp,
            Behaviour {
                has_stop: true,
                stop_result: Some(Ok(false)),
                ..Behaviour::default()
            },
        );
        let notifications = Rc::new(Cell::new(0));
        let mut host = NativeHost::new(env, Rc::clone(&notifications));
        assert!(!host.run(&RunStopContext::api_run(), false).ended);
        assert!(host.stop(&RunStopContext::api_stop()));
        assert!(!host.is_loaded());
        assert!(host.stop(&RunStopContext::api_stop()));
        assert_eq!(notifications.get(), 1);

        let entry = EntryPath::new(format!(
            "/p/NoRun/NoRun.{}",
            HostType::Cpp.entry_extension()
        ));
        let loader = RegistryLoader::new();
        loader.register(entry.clone(), || {
            Box::new(Probe {
                behaviour: Rc::new(Behaviour::default()),
                log: Rc::new(RefCell::new(Vec::new())),
                active: ActiveScriptStack::new(),
            })
        });
        let mut host = NativeHost::new(
            HostEnvironment {
                program: ProgramSpec {
                    entry,
                    kind: ScriptKind::AddIn,
                    host_type: HostType::Cpp,
                },
                loader: Rc::new(loader),
                console: Console::new(),
                active: ActiveScriptStack::new(),
            },
            Rc::new(Cell::new(0)),
        );
        assert!(!host.run(&RunStopContext::api_run(), false).success);
        assert!(!host.is_loaded());
    }

    #[test]
    fn cpp_context_text_is_rewritten() {
        let mut object = serde_json::Map::new();
        object.insert("n".into(), serde_json::Value::from("a'b\nc"));
        let context = RunStopContext::from_object(object);
        assert_eq!(
            ContextArgument::Text(context.cpp_argument_text(ContextCall::Run)),
            ContextArgument::Text(r#"{"IsApplicationStartup":false,"n":"a\'b\nc"}"#.to_owned())
        );
    }
}
