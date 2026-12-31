//! The application services that run beside the window: the script and add-in manager with
//! its language hosts, the local MCP server, and the compute backend.
//!
//! [`Services::start`] runs once when the window opens:
//!
//! 1. The compute backend is selected for automatic targets and reported in the log.
//! 2. The embedded Python interpreter starts, the API class table and the host session are
//!    installed, and the script manager is built with the Python, JavaScript and native
//!    hosts (a failed interpreter start leaves Python programs unloadable and is logged).
//! 3. The program table is built from every root, the run-on-startup pass runs, start-up
//!    is marked complete and the UI-ready notification fires.
//! 4. The MCP server settings are read from their file, the command-line switches are
//!    applied on top, and the listener starts when the server is enabled.
//!
//! [`Services::idle`] runs on every frame: the manager's idle tasks (queued runs, custom
//! events, terminations), then the MCP requests queued since the last frame. A request
//! works on the active document itself: the document is lent to the server for the
//! request and handed back afterwards, so the user interface, scripts and the MCP tools
//! share one document and one history.
//!
//! Dropping the services stops every running program (the closing-down pass), stops the
//! MCP listener and shuts the interpreter down.

use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use cw_addins::core_api::{HostSession, LogSink, core_schema, install_session};
use cw_addins::discovery::ScanScope;
use cw_addins::dispatch::install_schema;
use cw_addins::enums::{HostType, LogLevel};
use cw_addins::error::AddinError;
use cw_addins::hosts::ModuleLoader;
use cw_addins::javascript::{self, JavaScriptLoader};
use cw_addins::manager::{ScriptManager, SharedManager};
use cw_addins::manifest::ReaderSettings;
use cw_addins::native::native_loaders;
use cw_addins::paths::{HostPaths, SampleRoots};
use cw_addins::python::commands::RunScriptFolders;
use cw_addins::python::{self, PythonLayout, PythonLoader};
use cw_ai_automation::server::Server;
use cw_ai_automation::settings::{MCPServerSettings, apply_command_line};
use cw_ai_automation::text_command::DesignSource;
use cw_ai_automation::transport;
use cw_design::{Design, Document};
use cw_textcmd::{CommandResult, CommandSpec, Origin, Parameters, TextCommandProcessor};
use serde_json::{Value, json};

use crate::documents::Documents;

/// The file the MCP server settings are kept in, in the configuration folder.
pub const MCP_SETTINGS_FILE: &str = "mcp-server.json";
/// The Python-mode line the palette runs as a text command rather than as Python.
pub const PYTHON_OFF_LINE: &str = "Options.Set WantToRunPythonInTCW OFF";
/// The application log file, in the data folder.
pub const LOG_FILE: &str = "caddywompus.log";

/// The folders the services use.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ServiceFolders {
    /// The installation folder (the executable's folder).
    pub install: PathBuf,
    /// The per-user data folder.
    pub data: PathBuf,
    /// The per-user configuration folder.
    pub config: PathBuf,
}

impl ServiceFolders {
    /// The folders of the running executable and the current user; `None` when the user's
    /// folders cannot be determined.
    #[must_use]
    pub fn for_user() -> Option<Self> {
        let install = std::env::current_exe()
            .ok()
            .and_then(|exe| exe.parent().map(Path::to_path_buf))?;
        Some(Self {
            install,
            data: crate::preferences::data_dir()?,
            config: crate::preferences::config_dir()?,
        })
    }

    /// The script manager's folders: the user's programs and bookkeeping under the data
    /// folder, the delivered programs, samples and templates under the installation.
    #[must_use]
    pub fn host_paths(&self) -> HostPaths {
        let api = self.install.join("API");
        let samples = api.join("Samples");
        let programs = self.data.join("API");
        HostPaths {
            user_data: self.data.clone(),
            api_data: programs.clone(),
            default_programs: programs,
            internal_addins: api.join("InternalAddins"),
            app_store: self.data.join("ApplicationPlugins"),
            standard_installed: api.join("AddIns"),
            samples: SampleRoots {
                python_scripts: samples.join("Python").join("Scripts"),
                python_addins: samples.join("Python").join("AddIns"),
                cpp_scripts: samples.join("CPP").join("Scripts"),
                cpp_addins: samples.join("CPP").join("AddIns"),
                typescript: samples.join("TypeScript"),
            },
            test_data: self.data.join("TestData"),
            templates: api.join("Templates"),
            typescript_api: api.join("TypeScript"),
        }
    }

    /// The interpreter layout: the installed interpreter when the installation carries one
    /// (`<install>/Python`), otherwise the interpreter the build bundles.
    #[must_use]
    pub fn python_layout(&self, argv: Vec<String>) -> PythonLayout {
        let installed = self.install.join("Python");
        let mut layout = if installed.is_dir() {
            PythonLayout {
                home: installed,
                executable_dir: self.install.clone(),
                resources_dir: self.install.join("resources"),
                core_addin_dir: self.install.join("API").join("AddIns"),
                api_packages_dir: self.install.join("API").join("Python").join("packages"),
                argv: Vec::new(),
            }
        } else {
            PythonLayout::development(&self.install)
        };
        layout.argv = argv;
        layout
    }
}

/// Appends one line to the application log file.
fn append_log(path: &Path, level: LogLevel, message: &str) {
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    if let Ok(mut file) = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)
    {
        let _ = writeln!(file, "[{level:?}] {message}");
    }
}

/// Reads the MCP server settings; a missing or unreadable file gives the defaults
/// (server off, port 27182), and each member keeps its default when it is absent or of the
/// wrong type or range.
#[must_use]
pub fn read_mcp_settings(path: &Path) -> MCPServerSettings {
    let mut settings = MCPServerSettings::default();
    let Some(object) = std::fs::read_to_string(path)
        .ok()
        .and_then(|text| serde_json::from_str::<Value>(&text).ok())
    else {
        return settings;
    };
    if let Some(enabled) = object.get("MCPServerEnabled").and_then(Value::as_bool) {
        settings.enabled = enabled;
    }
    if let Some(port) = object
        .get("MCPServerPort")
        .and_then(Value::as_u64)
        .and_then(|port| u32::try_from(port).ok())
        .filter(|port| *port <= cw_ai_automation::settings::MCP_PORT_MAX)
    {
        settings.port = port;
    }
    settings
}

/// Writes the MCP server settings.
///
/// # Errors
/// The file system's error.
pub fn write_mcp_settings(path: &Path, settings: &MCPServerSettings) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let text = serde_json::to_string_pretty(&json!({
        "MCPServerEnabled": settings.enabled,
        "MCPServerPort": settings.port,
    }))
    .map_err(std::io::Error::other)?;
    std::fs::write(path, text)
}

/// The document the services work on while a call runs: the active document, lent out of
/// the document list for the duration of the call.
pub type LentDocument = Rc<RefCell<Option<Arc<Mutex<Document>>>>>;

/// The running services.
pub struct Services {
    /// The script and add-in manager.
    pub manager: SharedManager,
    /// The local MCP server.
    pub mcp: Rc<RefCell<Server>>,
    /// The text-command processor.
    pub processor: Rc<TextCommandProcessor>,
    /// The Text Commands palette's mode, which `Python.Enable` and `Python.Disable` switch.
    pub palette_mode: Rc<Cell<PaletteMode>>,
    /// Whether exported files carry the design's sketches, as the text command sets it;
    /// the shell keeps it in the preferences.
    pub export_sketches: Rc<Cell<bool>>,
    typescript_prompt: javascript::repl::Prompt,
    /// The backend automatic compute targets resolve to, or why selection failed.
    pub compute: Result<cw_compute::Backend, cw_compute::ComputeError>,
    /// Whether the embedded interpreter started, or why not.
    pub python: Result<(), String>,
    lent: LentDocument,
    folders: ServiceFolders,
    log: LogSink,
}

impl std::fmt::Debug for Services {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Services")
            .field("mcp", &self.mcp.borrow().settings)
            .field("compute", &self.compute)
            .field("python", &self.python)
            .field("folders", &self.folders)
            .finish_non_exhaustive()
    }
}

impl Services {
    /// Starts the services (see the module documentation). `args` are the process
    /// arguments after the program name; `wake` is called from other threads when work
    /// for the idle loop arrives.
    #[must_use]
    pub fn start(
        folders: ServiceFolders,
        args: &[String],
        wake: Option<Arc<dyn Fn() + Send + Sync>>,
    ) -> Self {
        let log_path = folders.data.join("logs").join(LOG_FILE);
        let log: LogSink =
            Rc::new(move |message: &str, level| append_log(&log_path, level, message));

        let compute = cw_compute::select(cw_compute::Target::Auto).map(|selected| selected.backend);
        match &compute {
            Ok(backend) => log(&format!("compute backend: {backend}"), LogLevel::Info),
            Err(error) => log(
                &format!("compute backend selection failed: {error}"),
                LogLevel::Warning,
            ),
        }

        let mut argv = vec!["caddywompus".to_owned()];
        argv.extend(args.iter().cloned());
        let python = python::start(&folders.python_layout(argv));
        if let Err(error) = &python {
            log(
                &format!("the Python interpreter did not start: {error}"),
                LogLevel::Error,
            );
        }
        let mut loaders: HashMap<HostType, Rc<dyn ModuleLoader>> = native_loaders();
        if python.is_ok() {
            loaders.insert(HostType::Python, Rc::new(PythonLoader));
        }
        loaders.insert(HostType::TypeScript, Rc::new(JavaScriptLoader));
        let manager: SharedManager = Rc::new(RefCell::new(ScriptManager::new(
            folders.host_paths(),
            ReaderSettings::default(),
            loaders,
        )));

        let mcp = Rc::new(RefCell::new(Server::new()));
        let lent: LentDocument = Rc::new(RefCell::new(None));
        let processor = TextCommandProcessor::new();
        let palette_mode = Rc::new(Cell::new(PaletteMode::Text));
        let export_sketches = Rc::new(Cell::new(false));
        register_text_commands(
            &processor,
            &manager,
            &mcp,
            &lent,
            &palette_mode,
            &folders,
            Rc::clone(&log),
        );

        register_translator_commands(&processor, &export_sketches);

        install_schema(core_schema());
        let mut session = HostSession::new(Rc::clone(&manager), env!("CARGO_PKG_VERSION"));
        session.document = Rc::clone(&lent);
        session.simulation_material = crate::materials::simulation_material;
        session.log_file = Some(Rc::clone(&log));
        let weak = Rc::downgrade(&processor);
        session.text_commands = Some(Rc::new(move |line: &str| {
            let Some(processor) = weak.upgrade() else {
                return Err(AddinError::bad_call("text commands are not available"));
            };
            let result = processor.execute(line, Origin::External);
            if result.is_ok() {
                Ok(result.text)
            } else {
                Err(AddinError::bad_call(result.text))
            }
        }));
        install_session(session);
        if python.is_ok() {
            let console = manager.borrow().console().clone();
            python::native::set_report(Some(Rc::new(move |text: &str| console.write(text))));
        }
        let console = manager.borrow().console().clone();
        javascript::set_report(Some(Rc::new(move |text: &str| console.write(text))));

        manager.borrow_mut().load(ScanScope::Full);
        let ran = manager.borrow_mut().run_scripts_on_startup();
        log(&format!("{ran} programs ran on start-up"), LogLevel::Info);
        manager.borrow_mut().finish_startup();
        manager.borrow_mut().fire_ui_ready();

        let settings_path = folders.config.join(MCP_SETTINGS_FILE);
        let mut settings = read_mcp_settings(&settings_path);
        for line in apply_command_line(&mut settings, args) {
            log(&line, LogLevel::Info);
        }
        {
            let mut server = mcp.borrow_mut();
            server.state.transport.set_waker(wake);
            for event in server.apply_settings(settings) {
                log(&format!("MCP server: {event:?}"), LogLevel::Info);
            }
        }

        Self {
            manager,
            mcp,
            processor,
            palette_mode,
            export_sketches,
            typescript_prompt: javascript::repl::Prompt::default(),
            compute,
            python,
            lent,
            folders,
            log,
        }
    }

    /// Changes the MCP server settings: they are stored and applied to the listener.
    pub fn set_mcp_settings(&mut self, settings: MCPServerSettings) {
        let path = self.folders.config.join(MCP_SETTINGS_FILE);
        if let Err(error) = write_mcp_settings(&path, &settings) {
            (self.log)(
                &format!("the MCP server settings could not be saved: {error}"),
                LogLevel::Error,
            );
        }
        for event in self.mcp.borrow_mut().apply_settings(settings) {
            (self.log)(&format!("MCP server: {event:?}"), LogLevel::Info);
        }
    }

    /// One idle turn: the manager's idle tasks, then the queued MCP requests, with the
    /// active document lent to both. Returns the number of MCP requests run.
    pub fn idle(&mut self, documents: &mut Documents) -> usize {
        let manager = Rc::clone(&self.manager);
        let mcp = Rc::clone(&self.mcp);
        lend_active(&self.lent, documents, |lent| {
            ScriptManager::process_idle_shared(&manager);
            ScriptManager::stop_terminated_shared(&manager);
            let Ok(mut server) = mcp.try_borrow_mut() else {
                return 0;
            };
            server.state.design.clone_from(&lent.borrow());
            let count = transport::poll(&mut server);
            server.state.design = None;
            count
        })
    }

    /// Runs a line typed into the Text Commands palette, with the active document lent.
    pub fn execute_palette_line(&mut self, line: &str, documents: &mut Documents) -> CommandResult {
        let processor = Rc::clone(&self.processor);
        lend_active(&self.lent, documents, |_| {
            processor.execute(line, Origin::Palette)
        })
    }

    /// The folders the services use.
    #[must_use]
    pub fn folders(&self) -> &ServiceFolders {
        &self.folders
    }

    /// Runs one line queued by the Text Commands palette in `mode`, with the active document
    /// lent. Text lines go through the processor. Python lines go to the palette's Python
    /// prompt, except the line that switches the palette back to text commands, which runs
    /// as a text command. The result reaches the palette through the processor's result
    /// event.
    pub fn run_palette_task(&mut self, line: &str, mode: PaletteMode, documents: &mut Documents) {
        let processor = Rc::clone(&self.processor);
        lend_active(&self.lent, documents, |_| match mode {
            PaletteMode::Text => {
                processor.execute(line, Origin::Palette);
            }
            PaletteMode::TypeScript if line.eq_ignore_ascii_case("cls") => {
                self.typescript_prompt = javascript::repl::Prompt::default();
            }
            PaletteMode::TypeScript => {
                self.typescript_prompt.execute_line(line, Some(&processor));
            }
            PaletteMode::Python if line == PYTHON_OFF_LINE => {
                processor.execute(line, Origin::Palette);
            }
            PaletteMode::Python => {
                python::repl::execute_line(line, true, Some(&processor));
            }
        });
    }

    /// Runs a text command from outside the palette (the command line's `--execute`), with
    /// the active document lent.
    pub fn execute_external(&mut self, line: &str, documents: &mut Documents) -> CommandResult {
        let processor = Rc::clone(&self.processor);
        lend_active(&self.lent, documents, |_| {
            processor.execute(line, Origin::External)
        })
    }

    /// The lines programs and the host wrote to the console since `from`, and the new
    /// position.
    #[must_use]
    pub fn console_since(&self, from: usize) -> (Vec<String>, usize) {
        let lines = self.manager.borrow().console().lines();
        let new = lines
            .get(from..)
            .map(<[String]>::to_vec)
            .unwrap_or_default();
        (new, lines.len())
    }
}

/// Lends the active document to `slot` while `body` runs, and takes it back afterwards
/// (also when a tool kept a reference to it). Without an active document the slot stays
/// empty. A slot that is already filled (a nested call) is used as it is.
pub fn lend_active<R>(
    slot: &LentDocument,
    documents: &mut Documents,
    body: impl FnOnce(&LentDocument) -> R,
) -> R {
    if slot.borrow().is_some() {
        return body(slot);
    }
    let Some(active) = documents.active_mut() else {
        return body(slot);
    };
    let host = cw_addins::core_api::session().filter(|h| Rc::ptr_eq(&h.document, slot));
    if let Some(h) = &host {
        std::mem::swap(
            &mut *h.simulation.borrow_mut(),
            &mut active.simulation.studies,
        );
        h.machining_workspace
            .set(active.workspace == "CAMEnvironment");
        std::mem::swap(
            &mut *h.manufacturing.borrow_mut(),
            &mut active.manufacturing,
        );
    }
    let placeholder = Document::new(Design::default());
    let lent = std::mem::replace(&mut active.doc, placeholder);
    #[allow(clippy::arc_with_non_send_sync)]
    let shared = Arc::new(Mutex::new(lent));
    *slot.borrow_mut() = Some(Arc::clone(&shared));
    let result = body(slot);
    *slot.borrow_mut() = None;
    if let Some(h) = &host {
        std::mem::swap(
            &mut *h.simulation.borrow_mut(),
            &mut active.simulation.studies,
        );
        std::mem::swap(
            &mut *h.manufacturing.borrow_mut(),
            &mut active.manufacturing,
        );
        active.simulation.returned_from_host();
        h.machining_workspace.set(false);
    }
    match Arc::try_unwrap(shared) {
        Ok(mutex) => {
            active.doc = mutex
                .into_inner()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
        }
        Err(shared) => {
            // A tool kept a reference to the document: take its contents back out.
            let mut guard = shared
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            active.doc = std::mem::replace(&mut *guard, Document::new(Design::default()));
        }
    }
    result
}

/// Runs the queued MCP requests with the active document lent to the server; without an
/// active document the server has no design and its tools report that.
pub fn serve_mcp(server: &mut Server, documents: &mut Documents) -> usize {
    let slot: LentDocument = Rc::new(RefCell::new(None));
    lend_active(&slot, documents, |lent| {
        server.state.design.clone_from(&lent.borrow());
        let count = transport::poll(server);
        server.state.design = None;
        count
    })
}

/// The mode of the Text Commands palette: text commands, Python or TypeScript.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PaletteMode {
    /// Lines are text commands.
    Text,
    /// Lines are Python source.
    Python,
    /// Lines share a TypeScript prompt context.
    TypeScript,
}

/// Registers every text command the services provide.
fn register_text_commands(
    processor: &Rc<TextCommandProcessor>,
    manager: &SharedManager,
    mcp: &Rc<RefCell<Server>>,
    lent: &LentDocument,
    palette_mode: &Rc<Cell<PaletteMode>>,
    folders: &ServiceFolders,
    log: LogSink,
) {
    processor.observe(Rc::new(move |line: &str, origin| {
        log(
            &format!("text command ({origin:?}): {line}"),
            LogLevel::Info,
        );
    }));
    cw_addins::textcmd::register(processor, manager, Duration::from_millis(100));
    let source = Rc::clone(lent);
    let design: DesignSource = Rc::new(move || source.borrow().clone());
    cw_ai_automation::text_command::register(processor, mcp, &design);
    let paths = folders.host_paths();
    python::commands::register(
        processor,
        RunScriptFolders {
            executable: folders.install.clone(),
            user_data: folders.data.clone(),
            scripts: vec![
                paths.default_programs.clone(),
                paths.samples.python_scripts.clone(),
                paths.samples.python_addins.clone(),
                paths.standard_installed.clone(),
                paths.app_store.clone(),
            ],
            test_data: paths.test_data.clone(),
        },
        folders.data.join("tmp"),
    );
    register_palette_python_commands(processor, palette_mode);
}

/// `TranslatorOptions.ExportSketches [/on] [/off]`: whether exported files carry the
/// design's sketches. It answers with the setting.
fn register_translator_commands(
    processor: &Rc<TextCommandProcessor>,
    export_sketches: &Rc<Cell<bool>>,
) {
    let setting = Rc::clone(export_sketches);
    processor.register(
        CommandSpec::new(
            "TranslatorOptions",
            "ExportSketches",
            "[/on] [/off] Turns sketches in exported files on or off.",
        ),
        Rc::new(move |parameters: &Parameters| {
            if parameters.has_flag("on") {
                setting.set(true);
            } else if parameters.has_flag("off") {
                setting.set(false);
            }
            let state = if setting.get() { "on" } else { "off" };
            CommandResult::ok(format!("Sketches in exported files are {state}"))
        }),
    );
}

/// The palette's own `Python` commands: `Python.Run`, `Python.Enable`, `Python.Disable` and
/// `Python.CheckTkinterEnv` (palette commands, not exported).
///
/// `Python.Run <file or source>` fails with its help text without a parameter. A parameter
/// that holds a line break or names no existing file is run as Python source in the
/// interpreter's main module; otherwise the file runs in its own sandbox module without a
/// `run` call. The output is what the code printed, followed by the error report when it
/// failed (the command then fails).
fn register_palette_python_commands(
    processor: &Rc<TextCommandProcessor>,
    palette_mode: &Rc<Cell<PaletteMode>>,
) {
    const RUN_HELP: &str = "Runs Python: give either a script file name or a script string.";
    processor.register(
        CommandSpec::new("Python", "Run", RUN_HELP)
            .access(false, false)
            .raw(),
        Rc::new(|parameters: &Parameters| {
            let Some(parameter) = parameters.get(0) else {
                return CommandResult::failed(RUN_HELP);
            };
            let parameter = cw_addins::textcmd::unquote(parameter);
            let path = Path::new(parameter);
            let run = if parameter.contains('\n') || !path.is_file() {
                python::execute_source(parameter)
            } else {
                python::execute_script_file(path)
            };
            match run.error {
                Some(error) => CommandResult::failed(format!("{}{error}", run.output)),
                None => CommandResult::ok(run.output),
            }
        }),
    );
    let mode = Rc::clone(palette_mode);
    processor.register(
        CommandSpec::new(
            "Python",
            "Enable",
            "Makes the Text Commands palette take Python.",
        )
        .access(false, false),
        Rc::new(move |_: &Parameters| {
            mode.set(PaletteMode::Python);
            CommandResult::ok("")
        }),
    );
    let mode = Rc::clone(palette_mode);
    processor.register(
        CommandSpec::new(
            "Python",
            "Disable",
            "Makes the Text Commands palette take text commands.",
        )
        .access(false, false),
        Rc::new(move |_: &Parameters| {
            mode.set(PaletteMode::Text);
            CommandResult::ok("")
        }),
    );
    processor.register(
        CommandSpec::new(
            "Python",
            "CheckTkinterEnv",
            "Reports true when the Tcl/Tk environment tkinter needs is set; otherwise says \
             how to set it.",
        )
        .access(false, false),
        Rc::new(|_: &Parameters| {
            let set = |name: &str| std::env::var_os(name).is_some_and(|v| Path::new(&v).is_dir());
            if set("TCL_LIBRARY") && set("TK_LIBRARY") {
                CommandResult::ok("true")
            } else {
                CommandResult::failed(
                    "tkinter needs TCL_LIBRARY and TK_LIBRARY to name the Tcl and Tk \
                     library folders.",
                )
            }
        }),
    );
}

impl Drop for Services {
    fn drop(&mut self) {
        ScriptManager::fire_closing_down_shared(&self.manager);
        {
            let mut server = self.mcp.borrow_mut();
            let settings = MCPServerSettings {
                enabled: false,
                ..server.settings.clone()
            };
            server.apply_settings(settings);
        }
        cw_addins::core_api::clear_session();
        if self.python.is_ok() {
            python::native::set_report(None);
        }
        javascript::set_report(None);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_text_command_switches_sketches_in_exported_files() {
        let processor = TextCommandProcessor::new();
        let setting = Rc::new(Cell::new(false));
        register_translator_commands(&processor, &setting);
        // Without a flag the command only answers.
        for (flags, on) in [("", false), (" /on", true), ("", true), (" /off", false)] {
            let line = format!("TranslatorOptions.ExportSketches{flags}");
            let answer = processor.execute(&line, cw_textcmd::Origin::Palette);
            assert_eq!(setting.get(), on, "{line}: {}", answer.text);
            assert!(answer.text.ends_with(if on { "on" } else { "off" }));
        }
    }

    #[test]
    fn script_studies_and_desktop_share_meshes_and_persisted_cases() {
        use cw_addins::{
            core_api::{application, clear_session},
            dispatch::{ApiValue as V, ObjRef},
        };
        use cw_design::geometry::{PrimitiveShape, SketchPlane};
        let dir = tempfile::tempdir().unwrap();
        let manager = Rc::new(RefCell::new(ScriptManager::new(
            HostPaths::under(dir.path()),
            ReaderSettings::default(),
            Default::default(),
        )));
        let mut session = HostSession::new(manager, "test");
        session.simulation_material = crate::materials::simulation_material;
        let slot = Rc::clone(&session.document);
        install_session(session);
        let schema = core_schema();
        let mut docs = Documents::new();
        let mut design = Design::new_parametric();
        design
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["4 cm", "2 cm", "1 cm"],
                3,
            )
            .unwrap();
        let first = docs.add(design);
        let app = application();
        let object = |v: V| v.as_object().unwrap().clone();
        let get = |o: &ObjRef, key: &str| object(schema.get(o, key).unwrap());
        let call = |o: &ObjRef, key: &str, args: &[V]| object(schema.call(o, key, args).unwrap());
        let study = lend_active(&slot, &mut docs, |_| {
            let doc = get(&app, "activeDocument");
            let product = object(
                schema
                    .call_static("cw::sim::Simulations", "get", &[V::Object(doc)])
                    .unwrap(),
            );
            let models = get(&product, "simulationModels");
            assert_eq!(schema.get(&models, "count").unwrap(), V::Int(1));
            let model = call(&models, "item", &[V::Int(0)]);
            let scoped = get(&model, "studies");
            let all = get(&product, "studies");
            assert!(
                schema
                    .call(&all, "add", &[V::Int(1), V::Str("invalid".into())])
                    .is_err()
            );
            let study = call(&scoped, "add", &[V::Int(1), V::Str("Load test".into())]);
            assert_eq!(schema.get(&all, "count").unwrap(), V::Int(1));
            assert_eq!(call(&all, "item", &[V::Int(0)]), study);
            let cases = get(&study, "loadCases");
            let original = call(&cases, "item", &[V::Int(0)]);
            let case = call(&cases, "add", &[V::Str("Reverse".into())]);
            schema
                .set(&original, "isSuppressed", V::Bool(true))
                .unwrap();
            assert_eq!(schema.call(&case, "activate", &[]).unwrap(), V::Bool(true));
            assert_eq!(schema.get(&case, "isActive").unwrap(), V::Bool(true));
            assert_eq!(schema.get(&cases, "count").unwrap(), V::Int(2));
            let copy = call(&study, "clone", &[]);
            assert_ne!(copy, study);
            assert_eq!(schema.call(&copy, "deleteMe", &[]).unwrap(), V::Bool(true));
            assert!(!copy.object().is_valid());
            assert!(study.object().is_valid());
            schema.call(&study, "activate", &[]).unwrap();
            let estimate = call(&study, "solveCost", &[]);
            assert_eq!(schema.get(&estimate, "cost").unwrap(), V::Int(0));
            assert!(schema.call(&study, "showResults", &[]).is_err());
            let initial = get(&study, "settings");
            let config = get(&study, "settings");
            let options = get(&config, "meshSettings");
            schema
                .set(&options, "elementSizeDeterminationType", V::Int(2))
                .unwrap();
            schema
                .set(&options, "absoluteElementSize", V::Float(0.5))
                .unwrap();
            assert_ne!(
                schema
                    .get(
                        &get(&initial, "meshSettings"),
                        "elementSizeDeterminationType"
                    )
                    .unwrap(),
                V::Int(2)
            );
            assert!(
                schema
                    .set(&options, "elementSizeDeterminationType", V::Int(99))
                    .is_err()
            );
            schema.set(&study, "settings", V::Object(config)).unwrap();
            assert_eq!(
                schema
                    .get(
                        &get(&get(&study, "settings"), "meshSettings"),
                        "absoluteElementSize"
                    )
                    .unwrap(),
                V::Float(0.5)
            );
            assert!(schema.get(&study, "precheckMessages").is_ok());
            let component = get(&get(&app, "activeProduct"), "rootComponent");
            let solid = call(&get(&component, "bRepBodies"), "item", &[V::Int(0)]);
            let faces = get(&solid, "faces");
            let supports = get(&case, "constraints");
            let selected = |i| V::List(vec![V::Object(call(&faces, "item", &[V::Int(i)]))]);
            let controls = get(&study, "localMeshControls");
            let refine = |face| {
                call(
                    &controls,
                    "createByEntitiesLocalMeshControlInput",
                    &[selected(face), V::Float(0.45), V::Int(1)],
                )
            };
            let input = refine(1);
            assert!(schema.set(&input, "meshSize", V::Float(0.)).is_err());
            let a = call(&controls, "add", &[V::Object(input)]);
            let b = call(&controls, "add", &[V::Object(refine(2))]);
            schema
                .set(&b, "name", V::Str("Support face".into()))
                .unwrap();
            assert_eq!(
                call(&controls, "itemByName", &[V::Str("Support face".into())]),
                b
            );
            assert_eq!(schema.call(&a, "deleteMe", &[]).unwrap(), V::Bool(true));
            assert!(!a.object().is_valid());
            assert_eq!(call(&controls, "item", &[V::Int(0)]), b);
            schema.set(&b, "entities", selected(0)).unwrap();
            assert_eq!(schema.get(&b, "entities").unwrap(), selected(0));
            schema.set(&b, "meshSize", V::Float(0.4)).unwrap();
            let masses = get(&study, "pointMasses");
            let auto = call(
                &masses,
                "createAutomaticPointMassInput",
                &[V::List(vec![V::Object(solid.clone())]), selected(0)],
            );
            assert!(schema.get(&auto, "mass").unwrap().as_float() > 0.);
            let temp = call(&masses, "add", &[V::Object(auto)]);
            let targets = schema.get(&temp, "entities").unwrap();
            assert_eq!(targets, selected(0));
            schema.set(&temp, "entities", targets).unwrap();
            assert!(schema.set(&temp, "bodies", selected(1)).is_err());
            assert!(schema.set(&temp, "bodies", V::List(Vec::new())).is_err());
            assert_eq!(
                schema.get(&temp, "bodies").unwrap(),
                V::List(vec![V::Object(solid.clone())])
            );
            let kg = schema.get(&temp, "mass").unwrap();
            schema.set(&temp, "mass", V::Float(2.)).unwrap();
            assert_eq!(
                schema.get(&temp, "isMassOverridden").unwrap(),
                V::Bool(true)
            );
            schema
                .set(&temp, "isMassOverridden", V::Bool(false))
                .unwrap();
            assert_eq!(schema.get(&temp, "mass").unwrap(), kg);
            assert_eq!(schema.call(&temp, "deleteMe", &[]).unwrap(), V::Bool(true));
            let request = call(
                &masses,
                "createManualPointMassInput",
                &[selected(2), V::Float(0.125)],
            );
            let reference = call(&faces, "item", &[V::Int(1)]);
            schema
                .set(&request, "reference", V::Object(reference.clone()))
                .unwrap();
            let m = call(&masses, "add", &[V::Object(request)]);
            assert_eq!(get(&m, "reference"), reference);
            schema.set(&m, "entities", selected(1)).unwrap();
            schema.set(&m, "name", V::Str("Tip".into())).unwrap();
            assert_eq!(call(&masses, "itemByName", &[V::Str("Tip".into())]), m);
            assert_eq!(call(&masses, "item", &[V::Int(0)]), m);
            assert!(schema.set(&m, "mass", V::Float(-2.)).is_err());
            assert_eq!(schema.get(&m, "mass").unwrap(), V::Float(0.125));
            let vertices = get(&solid, "vertices");
            assert_eq!(schema.get(&vertices, "count").unwrap(), V::Int(8));
            let corner = call(&vertices, "item", &[V::Int(3)]);
            assert_eq!(get(&corner, "body"), solid);
            let _point = get(&corner, "geometry");
            let corners = V::List(vec![V::Object(corner)]);
            let fixed = call(
                &supports,
                "createFixedConstraintInput",
                std::slice::from_ref(&corners),
            );
            assert_eq!(schema.get(&fixed, "entities").unwrap(), corners);
            let fixed = call(&supports, "add", &[V::Object(fixed)]);
            assert_eq!(schema.get(&fixed, "entities").unwrap(), corners);
            schema.set(&fixed, "entities", selected(0)).unwrap();
            assert_eq!(schema.get(&fixed, "entities").unwrap(), selected(0));
            schema.set(&fixed, "name", V::Str("Base".into())).unwrap();
            assert_eq!(
                call(&supports, "itemByName", &[V::Str("Base".into())]),
                fixed
            );
            let loads = get(&case, "loads");
            let request = call(
                &loads,
                "createPressureLoadInput",
                &[selected(1), V::Float(-25.)],
            );
            let applied = call(&loads, "add", &[V::Object(request)]);
            schema.set(&applied, "pressure", V::Float(-1000.)).unwrap();
            assert_eq!(schema.get(&applied, "pressure").unwrap(), V::Float(-1000.));
            let V::List(refs) = schema.get(&applied, "entities").unwrap() else {
                panic!()
            };
            assert_eq!(refs.len(), 1);
            assert_eq!(refs[0], V::Object(call(&faces, "item", &[V::Int(1)])));
            assert!(
                schema
                    .set(&applied, "entities", V::List(Vec::new()))
                    .is_err()
            );
            assert_eq!(schema.get(&applied, "entities").unwrap(), V::List(refs));
            let mesh = call(&study, "generateMesh", &[]);
            assert_eq!(schema.get(&mesh, "isComplete").unwrap(), V::Bool(true));
            assert_eq!(
                schema.get(&mesh, "isSucceeded").unwrap(),
                V::Bool(true),
                "{:?}",
                schema.get(&mesh, "errors")
            );
            let job = object(schema.call(&study, "solve", &[]).unwrap_or_else(|e| {
                let check = schema.get(&study, "precheckMessages").unwrap();
                if let V::Vector(messages) = check {
                    for message in &messages.items {
                        eprintln!("{:?}", schema.get(message.as_object().unwrap(), "message"));
                    }
                }
                panic!("{e:?}")
            }));
            assert_eq!(
                schema.get(&job, "isSucceeded").unwrap(),
                V::Bool(true),
                "{:?}",
                schema.get(&job, "errors")
            );
            assert_eq!(schema.get(&study, "resultState").unwrap(), V::Int(2));
            schema.set(&fixed, "name", V::Str("Foot".into())).unwrap();
            schema.set(&loads, "isVisible", V::Bool(false)).unwrap();
            schema.set(&applied, "isVisible", V::Bool(false)).unwrap();
            schema
                .set(&b, "name", V::Str("Loaded face".into()))
                .unwrap();
            schema.set(&m, "name", V::Str("Payload".into())).unwrap();
            assert!(schema.set(&case, "isSuppressed", V::Bool(true)).is_err());
            assert_eq!(schema.get(&study, "resultState").unwrap(), V::Int(2));
            assert_eq!(schema.get(&study, "meshState").unwrap(), V::Int(2));
            let heat = call(&scoped, "add", &[V::Int(4), V::Str("Heat flow".into())]);
            let settings = get(&heat, "settings");
            let mesh = get(&settings, "meshSettings");
            schema
                .set(&mesh, "elementSizeDeterminationType", V::Int(2))
                .unwrap();
            schema
                .set(&mesh, "absoluteElementSize", V::Float(0.5))
                .unwrap();
            schema.set(&heat, "settings", V::Object(settings)).unwrap();
            let case = call(&get(&heat, "loadCases"), "item", &[V::Int(0)]);
            let thermal = get(&case, "loads");
            let init = call(
                &thermal,
                "createThermalInternalHeatLoadInput",
                &[V::List(vec![V::Object(solid.clone())]), V::Float(1000.)],
            );
            let heat_source = call(&thermal, "add", &[V::Object(init)]);
            assert_eq!(
                schema.get(&heat_source, "heatPower").unwrap(),
                V::Float(1000.)
            );
            let faces = V::List(
                (0..6)
                    .map(|i| V::Object(call(&faces, "item", &[V::Int(i)])))
                    .collect(),
            );
            let cool = call(
                &thermal,
                "createThermalConvectionLoadInput",
                &[faces, V::Float(100.), V::Float(300.)],
            );
            let film = call(&thermal, "add", &[V::Object(cool)]);
            assert!(
                schema
                    .set(&film, "convectionCoefficient", V::Float(-0.5))
                    .is_err()
            );
            assert_eq!(
                schema.get(&film, "convectionCoefficient").unwrap(),
                V::Float(100.)
            );
            let job = call(&heat, "solve", &[]);
            assert_eq!(
                schema.get(&job, "isSucceeded").unwrap(),
                V::Bool(true),
                "{:?}",
                schema.get(&job, "errors")
            );
            assert_eq!(schema.get(&heat, "resultState").unwrap(), V::Int(2));
            schema
                .set(&heat_source, "heatPower", V::Float(2000.))
                .unwrap();
            assert_eq!(schema.get(&heat, "resultState").unwrap(), V::Int(3));
            assert_eq!(schema.get(&study, "resultState").unwrap(), V::Int(2));
            assert_eq!(
                schema.call(&study, "showResults", &[]).unwrap(),
                V::Bool(true)
            );
            study
        });
        assert!(docs.active().unwrap().simulation.has_plot());
        lend_active(&slot, &mut docs, |_| {
            let cases = get(&study, "loadCases");
            let second = call(&cases, "item", &[V::Int(1)]);
            schema.set(&second, "isVisible", V::Bool(false)).unwrap();
            schema.set(&second, "isSuppressed", V::Bool(false)).unwrap();
            let pressure = call(&get(&second, "loads"), "item", &[V::Int(1)]);
            schema.set(&pressure, "pressure", V::Float(-1000.)).unwrap();
            let gravity = call(&get(&second, "loads"), "item", &[V::Int(0)]);
            assert_eq!(
                schema.call(&gravity, "deleteMe", &[]).unwrap(),
                V::Bool(false)
            );
            assert_eq!(schema.get(&study, "resultState").unwrap(), V::Int(2));
        });
        assert!(docs.active().unwrap().simulation.has_plot());
        lend_active(&slot, &mut docs, |_| {
            assert_eq!(
                schema.call(&study, "exitResults", &[]).unwrap(),
                V::Bool(true)
            );
        });
        let active = docs.active_mut().unwrap();
        assert!(!active.simulation.has_plot());
        assert!(active.is_modified());
        let sims = active.simulations().unwrap();
        let t = sims.studies().item(sims, 0).unwrap();
        assert_eq!(t.name(), "Load test");
        assert_eq!(t.load_cases().count(), 2);
        assert_eq!(t.mesh_state().api_value(), 2);
        assert!(!t.mesh_db().fields().is_empty());
        docs.save_as(first, &dir.path().join("study.c3d"), "")
            .unwrap();
        let bytes = docs.active().unwrap().simulation_data().unwrap().unwrap();
        let saved = cw_simulation::persist::load_product(&bytes).unwrap();
        let controls = saved
            .studies()
            .item(&saved, 0)
            .unwrap()
            .local_mesh_controls();
        let masses = saved
            .studies()
            .item(&saved, 0)
            .unwrap()
            .point_masses()
            .unwrap();
        assert_eq!(masses.count(), 1);
        assert_eq!(masses.item(0).unwrap().mass().unwrap(), 0.125);
        assert_eq!(controls.count(), 1);
        assert_eq!(controls.item(0).unwrap().mesh_size(), 0.4);
        lend_active(&slot, &mut docs, |_| {
            let b = call(&get(&study, "localMeshControls"), "item", &[V::Int(0)]);
            assert!(schema.set(&b, "meshSize", V::Float(-1.)).is_err());
            assert_eq!(schema.get(&study, "resultState").unwrap(), V::Int(2));
            schema.set(&b, "isSuppressed", V::Bool(true)).unwrap();
            assert_eq!(schema.get(&study, "resultState").unwrap(), V::Int(3));
        });
        // Reload the same solved revision for each independent case operation.
        for action in ["isSuppressed", "add", "clone", "deleteMe"] {
            docs.active_mut().unwrap().simulation = Default::default();
            lend_active(&slot, &mut docs, |_| {
                assert_eq!(schema.get(&study, "resultState").unwrap(), V::Int(2));
                let cases = get(&study, "loadCases");
                let original = call(&cases, "item", &[V::Int(0)]);
                let second = call(&cases, "item", &[V::Int(1)]);
                match action {
                    "isSuppressed" => schema.set(&original, action, V::Bool(false)).unwrap(),
                    "add" => {
                        call(&cases, action, &[V::Str("Extra".into())]);
                    }
                    "clone" => {
                        call(&second, action, &[]);
                    }
                    _ => {
                        assert_eq!(schema.call(&original, action, &[]).unwrap(), V::Bool(true));
                        assert_eq!(schema.get(&study, "resultState").unwrap(), V::Int(3));
                        // The second case now occupies live index zero, raw index one.
                        let copy = call(&second, "clone", &[]);
                        assert_eq!(
                            schema.get(&copy, "name").unwrap(),
                            V::Str("Reverse (1)".into())
                        );
                    }
                }
                assert_eq!(schema.get(&study, "resultState").unwrap(), V::Int(3));
                assert!(schema.call(&study, "showResults", &[]).is_err());
            });
        }
        assert_eq!(
            saved
                .studies()
                .item(&saved, 0)
                .unwrap()
                .load_cases()
                .count(),
            2
        );
        docs.add(Design::new_parametric());
        lend_active(&slot, &mut docs, |_| assert!(!study.object().is_valid()));
        docs.activate(first).unwrap();
        lend_active(&slot, &mut docs, |_| assert!(study.object().is_valid()));
        clear_session();
    }

    #[test]
    fn scripted_machining_edits_share_the_active_browser_and_toolpaths() {
        use cw_addins::{
            core_api::{application, clear_session},
            dispatch::{ApiValue as V, ObjRef},
        };
        use cw_design::geometry::{PrimitiveShape, SketchPlane};
        let dir = tempfile::tempdir().unwrap();
        let manager = Rc::new(RefCell::new(ScriptManager::new(
            HostPaths::under(dir.path()),
            ReaderSettings::default(),
            Default::default(),
        )));
        let session = HostSession::new(manager, "test");
        let slot = Rc::clone(&session.document);
        install_session(session);
        let schema = core_schema();
        let mut docs = Documents::new();
        let mut design = Design::new_parametric();
        design
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["4 cm", "2 cm", "1 cm"],
                3,
            )
            .unwrap();
        let first = docs.add(design);
        let app = application();
        let object = |v: V| v.as_object().unwrap().clone();
        let get = |o: &ObjRef, key: &str| object(schema.get(o, key).unwrap());
        let call = |o: &ObjRef, key: &str, args: &[V]| object(schema.call(o, key, args).unwrap());
        let operation = lend_active(&slot, &mut docs, |_| {
            let doc = get(&app, "activeDocument");
            let products = get(&doc, "products");
            let cam = call(
                &products,
                "itemByProductType",
                &[V::Str("CAMProductType".into())],
            );
            let design = get(&app, "activeProduct");
            let root = get(&design, "rootComponent");
            let setups = get(&cam, "setups");
            let input = call(&setups, "createInput", &[V::Int(0)]);
            schema
                .set(&input, "models", V::List(vec![V::Object(root)]))
                .unwrap();
            schema.set(&input, "name", V::Str("Plate".into())).unwrap();
            let setup = call(&setups, "add", &[V::Object(input)]);
            assert_eq!(schema.get(&setups, "count").unwrap(), V::Int(1));
            let ops = get(&setup, "operations");
            let op = call(&ops, "createInput", &[V::Str("face".into())]);
            let id = call(&ops, "add", &[V::Object(op)]);
            assert_eq!(schema.get(&doc, "isModified").unwrap(), V::Bool(true));
            let f = call(&cam, "generateToolpath", &[V::Object(id.clone())]);
            assert_eq!(
                schema.get(&f, "isGenerationCompleted").unwrap(),
                V::Bool(true)
            );
            assert_eq!(schema.get(&f, "numberOfCompleted").unwrap(), V::Int(1));
            assert_eq!(schema.get(&id, "isToolpathValid").unwrap(), V::Bool(true));
            id
        });
        let cam = docs.active_mut().unwrap().manufacturing().unwrap().0;
        assert_eq!(cam.setups().len(), 1);
        assert!(cam.is_toolpath_valid(cam.all_operations(None)[0]));
        docs.set_workspace(first, "CAMEnvironment");
        lend_active(&slot, &mut docs, |_| {
            let cam = get(&app, "activeProduct");
            assert_eq!(cam.object_type(), "cw::cam::CAM");
            let setups = get(&cam, "setups");
            assert_eq!(schema.get(&setups, "count").unwrap(), V::Int(1));
            let setup = call(&setups, "item", &[V::Int(0)]);
            let ops = get(&setup, "operations");
            assert_eq!(call(&ops, "item", &[V::Int(0)]), operation);
            assert_eq!(
                schema.get(&operation, "isToolpathValid").unwrap(),
                V::Bool(true)
            );
        });
        docs.add(Design::new_parametric());
        lend_active(&slot, &mut docs, |_| {
            assert!(!operation.object().is_valid())
        });
        docs.activate(first).unwrap();
        lend_active(&slot, &mut docs, |_| {
            assert!(operation.object().is_valid());
            assert_eq!(
                schema.call(&operation, "deleteMe", &[]).unwrap(),
                V::Bool(true)
            );
            assert!(!operation.object().is_valid());
        });
        clear_session();
    }

    #[test]
    fn script_objects_follow_the_lent_design_without_crossing_documents() {
        use cw_addins::{
            core_api::{application, clear_session},
            dispatch::ApiValue,
        };
        let dir = tempfile::tempdir().unwrap();
        let manager = Rc::new(RefCell::new(ScriptManager::new(
            HostPaths::under(dir.path()),
            ReaderSettings::default(),
            Default::default(),
        )));
        let session = HostSession::new(manager, "test");
        let slot = Rc::clone(&session.document);
        install_session(session);
        let schema = core_schema();
        let app = application();
        let mut docs = Documents::new();
        assert!(matches!(
            schema.get(&app, "activeProduct").unwrap(),
            ApiValue::None
        ));
        let first = docs.add(Design::new_parametric());
        let root = lend_active(&slot, &mut docs, |_| {
            let design = schema.get(&app, "activeProduct").unwrap();
            let root = schema
                .get(design.as_object().unwrap(), "rootComponent")
                .unwrap();
            let attrs = schema.get(root.as_object().unwrap(), "attributes").unwrap();
            schema
                .call(
                    attrs.as_object().unwrap(),
                    "add",
                    &["body", "id", "first"].map(|s| ApiValue::Str(s.into())),
                )
                .unwrap();
            root
        });
        let handle = root.as_object().unwrap();
        let d = docs.get(first).unwrap().design();
        assert!(
            d.attribute_by_name(
                &cw_design::attributes::AttributeTarget::Component(d.root_component_key()),
                "body",
                "id"
            )
            .unwrap()
            .is_some()
        );
        lend_active(&slot, &mut docs, |_| {
            assert!(schema.get(handle, "name").is_ok())
        });
        docs.add(Design::new_parametric());
        lend_active(&slot, &mut docs, |_| {
            assert!(!handle.object().is_valid());
            assert!(schema.get(handle, "name").is_err());
        });
        clear_session();
    }

    #[test]
    fn mcp_settings_round_trip_and_fall_back_member_by_member() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join(MCP_SETTINGS_FILE);
        assert_eq!(read_mcp_settings(&path), MCPServerSettings::default());
        let settings = MCPServerSettings {
            enabled: true,
            port: 0,
        };
        write_mcp_settings(&path, &settings).unwrap();
        assert_eq!(read_mcp_settings(&path), settings);
        std::fs::write(
            &path,
            r#"{"MCPServerEnabled": "yes", "MCPServerPort": 70000}"#,
        )
        .unwrap();
        assert_eq!(read_mcp_settings(&path), MCPServerSettings::default());
        std::fs::write(&path, r#"{"MCPServerPort": 1234}"#).unwrap();
        assert_eq!(read_mcp_settings(&path).port, 1234);
    }

    #[test]
    fn host_paths_put_user_programs_in_the_data_folder() {
        let folders = ServiceFolders {
            install: PathBuf::from("/opt/cw"),
            data: PathBuf::from("/data"),
            config: PathBuf::from("/config"),
        };
        let paths = folders.host_paths();
        assert_eq!(paths.default_programs, PathBuf::from("/data/API"));
        assert_eq!(
            paths.internal_addins,
            PathBuf::from("/opt/cw/API/InternalAddins")
        );
    }

    /// One HTTP request to the MCP endpoint on its own connection; returns the response
    /// headers (lower-cased names) and the body.
    fn request(port: u32, session: Option<&str>, body: &str) -> (Vec<(String, String)>, Value) {
        use std::io::{BufRead, BufReader, Read};
        let mut stream =
            std::net::TcpStream::connect(("127.0.0.1", u16::try_from(port).unwrap())).unwrap();
        stream
            .set_read_timeout(Some(std::time::Duration::from_secs(20)))
            .unwrap();
        let mut text = format!("POST /mcp HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n");
        if let Some(session) = session {
            text.push_str(&format!("Mcp-Session-Id: {session}\r\n"));
        }
        text.push_str("Content-Type: application/json\r\nAccept: application/json\r\n");
        text.push_str(&format!("Content-Length: {}\r\n\r\n{body}", body.len()));
        stream.write_all(text.as_bytes()).unwrap();
        let mut reader = BufReader::new(stream);
        let mut line = String::new();
        reader.read_line(&mut line).unwrap();
        let mut headers = Vec::new();
        loop {
            line.clear();
            if reader.read_line(&mut line).unwrap() == 0 || line.trim().is_empty() {
                break;
            }
            if let Some((name, value)) = line.split_once(':') {
                headers.push((name.trim().to_lowercase(), value.trim().to_owned()));
            }
        }
        let length: usize = headers
            .iter()
            .find(|(name, _)| name == "content-length")
            .map_or(0, |(_, value)| value.parse().unwrap());
        let mut body = vec![0u8; length];
        reader.read_exact(&mut body).unwrap();
        let value = if body.is_empty() {
            Value::Null
        } else {
            serde_json::from_slice(&body).unwrap()
        };
        (headers, value)
    }

    #[test]
    fn mcp_requests_work_on_the_active_document_and_hand_it_back() {
        let mut documents = Documents::new();
        // Nothing queued and nothing open: nothing runs.
        let mut server = Server::new();
        assert_eq!(serve_mcp(&mut server, &mut documents), 0);
        assert!(server.state.design.is_none());

        let id = documents.add(Design::default());
        let port = server.state.transport.bind(0).unwrap();
        let client = std::thread::spawn(move || {
            let (headers, _) = request(
                port,
                None,
                r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18"}}"#,
            );
            let session = headers
                .into_iter()
                .find(|(name, _)| name == "mcp-session-id")
                .unwrap()
                .1;
            request(
                port,
                Some(&session),
                r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#,
            );
            request(
                port,
                Some(&session),
                r#"{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"fusion_mcp_create","arguments":{"featureType":"userParameter","object":{"parameters":[{"name":"width","expression":"12mm","comment":""}]}}}}"#,
            )
            .1
        });
        let mut served = 0;
        while !client.is_finished() {
            served += serve_mcp(&mut server, &mut documents);
            std::thread::yield_now();
        }
        let reply = client.join().unwrap();
        assert_eq!(served, 1);
        assert!(server.state.design.is_none());
        let text = reply["result"]["content"][0]["text"].as_str().unwrap();
        assert!(text.contains("width"), "{reply}");
        let design = documents.get(id).unwrap().design();
        let names: Vec<String> = design
            .user_parameters()
            .into_iter()
            .filter_map(|key| design.parameter_name(key).ok())
            .collect();
        assert_eq!(names, ["width"]);
    }
}
