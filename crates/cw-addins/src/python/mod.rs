//! The embedded Python interpreter and the Python language host.
//!
//! The interpreter is the pinned CPython 3.14.7 the build bundles. It starts once per
//! process ([`start`]) and is configured the way programs observe it:
//!
//! * **Configuration.** The non-isolated preset, but `PYTHON*` environment variables are
//!   ignored. The home folder is the bundled interpreter's prefix. The module search path is
//!   set explicitly to exactly four entries, in this order: the standard library folder, the
//!   executable's folder, the standard library's `site-packages`, and the folder of the
//!   standard extension modules. A failed configuration step ends the process, as an
//!   interpreter that cannot start leaves no Python host to fall back to.
//! * **Arguments.** `sys.argv` is set from the process arguments.
//! * **Search path additions.** After start-up the core add-in folder, the library archive in
//!   it, and the folder holding the `cw` package are appended to `sys.path`.
//! * **Environment.** `SSL_CERT_FILE` names the certificate bundle in the resources folder
//!   before the interpreter starts; `TCL_LIBRARY` and `TK_LIBRARY` are set through
//!   `os.environ` at the end of start-up.
//! * **Output.** `sys.stdout` and `sys.stderr` are string buffers with a `resetContent()`
//!   method; what a program writes is moved to the text-command console after each entry
//!   point and event delivery.
//!
//! A program's entry file is executed in a module of its own whose name is `__main__`
//! followed by the URL-encoded path of the file ([`crate::hosts::sandbox_module_name`]); the
//! module's `__path__` is the program folder, so relative imports of sibling modules work.
//! `run(context)` and `stop(context)` receive the context as a `dict`. While a debug session
//! is active (`sys.debugging is True`) and its debugger is not yet running, entry points are
//! called through the debugger bridge module's `debug_callback(function, context)`.
//! Stopping a program removes its module, and every module imported relative to it, from
//! `sys.modules`.

pub mod commands;
pub mod native;
pub mod repl;

use std::ffi::{CString, c_int};
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::OnceLock;

use cw_features::error::outside_member_calls;
use pyo3::ffi;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyModule};

use crate::hosts::{
    ContextArgument, ModuleLoader, ProgramFailure, ProgramModule, ProgramRuntime, ProgramSpec,
    sandbox_module_name,
};

/// The interpreter version the host embeds.
pub const PYTHON_VERSION: (u8, u8, u8) = (3, 14, 7);

/// The `major.minor` folder name of the standard library.
pub const LIBRARY_FOLDER: &str = "python3.14";

/// The module the host calls entry points through while a debug session is starting.
pub const DEBUG_BRIDGE: &str = "cw_debug_ipc";

/// The library archive appended after the core add-in folder.
pub const LIBRARY_ARCHIVE: &str = "cwpylib.zip";

/// Where the interpreter and the files around it live.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PythonLayout {
    /// The interpreter's home folder (its installation prefix).
    pub home: PathBuf,
    /// The application executable's folder.
    pub executable_dir: PathBuf,
    /// The application's resources folder (`certs.pem` lives here).
    pub resources_dir: PathBuf,
    /// The core add-in folder.
    pub core_addin_dir: PathBuf,
    /// The folder holding the `cw` package.
    pub api_packages_dir: PathBuf,
    /// The process arguments (`sys.argv`).
    pub argv: Vec<String>,
}

impl PythonLayout {
    /// The layout of a development build: the interpreter the build bundles, and the `cw`
    /// package from this crate's source tree. The other folders are under `root`.
    #[must_use]
    pub fn development(root: &Path) -> Self {
        Self {
            home: PathBuf::from(env!("CW_PYTHON_HOME")),
            executable_dir: root.to_path_buf(),
            resources_dir: root.join("resources"),
            core_addin_dir: root.join("AddIns"),
            api_packages_dir: api_packages_source_dir(),
            argv: Vec::new(),
        }
    }

    /// The standard library folder.
    #[must_use]
    pub fn library_dir(&self) -> PathBuf {
        self.home.join("lib").join(LIBRARY_FOLDER)
    }

    /// The four entries of the module search path, in order.
    #[must_use]
    pub fn search_path(&self) -> [PathBuf; 4] {
        let library = self.library_dir();
        [
            library.clone(),
            self.executable_dir.clone(),
            library.join("site-packages"),
            library.join("lib-dynload"),
        ]
    }

    /// The entries appended to `sys.path` after start-up, in order.
    #[must_use]
    pub fn appended_paths(&self) -> [PathBuf; 3] {
        [
            self.core_addin_dir.clone(),
            self.core_addin_dir.join(LIBRARY_ARCHIVE),
            self.api_packages_dir.clone(),
        ]
    }

    /// The certificate bundle named by `SSL_CERT_FILE`.
    #[must_use]
    pub fn certificate_file(&self) -> PathBuf {
        self.resources_dir.join("certs.pem")
    }

    /// The `TCL_LIBRARY` and `TK_LIBRARY` values.
    #[must_use]
    pub fn tcl_tk_libraries(&self) -> (PathBuf, PathBuf) {
        let tcl = self.home.join("tcl");
        (tcl.join("tcl8.6"), tcl.join("tk8.6"))
    }
}

/// The folder in this crate's source tree that holds the `cw` package.
#[must_use]
pub fn api_packages_source_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("python")
        .join("packages")
}

static STARTED: OnceLock<Result<(), String>> = OnceLock::new();

/// Starts the interpreter (once per process; later calls return the first result).
pub fn start(layout: &PythonLayout) -> Result<(), String> {
    STARTED
        .get_or_init(|| {
            // SAFETY: the interpreter is started exactly once, before any other use of it.
            unsafe { initialize(layout) }?;
            Python::attach(|py| after_start(py, layout)).map_err(|error| error.to_string())
        })
        .clone()
}

/// Whether the interpreter was started successfully.
#[must_use]
pub fn is_started() -> bool {
    matches!(STARTED.get(), Some(Ok(())))
}

fn wide(text: &str) -> Vec<Wide> {
    text.chars()
        .map(|c| Wide::try_from(u32::from(c)).unwrap_or(0xFFFD))
        .chain(std::iter::once(0))
        .collect()
}

/// The platform's `wchar_t` (32-bit on Linux and macOS).
type Wide = c_int;

fn path_text(path: &Path) -> String {
    path.to_string_lossy().into_owned()
}

/// Ends the process after a failed configuration step, as an interpreter that cannot start
/// leaves the host nothing to run Python programs with.
unsafe fn check(status: ffi::PyStatus, step: &str) -> Result<(), String> {
    // SAFETY: the status comes straight from the configuration call.
    if unsafe { ffi::PyStatus_Exception(status) } != 0 {
        eprintln!("Python initialization failed: {step}");
        // SAFETY: as above; this does not return.
        unsafe { ffi::Py_ExitStatusException(status) };
    }
    Ok(())
}

unsafe fn initialize(layout: &PythonLayout) -> Result<(), String> {
    // SAFETY: set before the interpreter (and any other thread reading the environment)
    // starts.
    unsafe { std::env::set_var("SSL_CERT_FILE", layout.certificate_file()) };
    let mut config = std::mem::MaybeUninit::<ffi::PyConfig>::uninit();
    // SAFETY: the configuration is initialised by the preset before any field is used, and
    // every string handed over is a NUL-terminated wide string that outlives the call.
    unsafe {
        ffi::PyConfig_InitPythonConfig(config.as_mut_ptr());
        let config = config.assume_init_mut();
        let home = wide(&path_text(&layout.home));
        check(
            ffi::PyConfig_SetString(config, &raw mut config.home, home.as_ptr()),
            "home",
        )?;
        config.use_environment = 0;
        config.module_search_paths_set = 1;
        for entry in layout.search_path() {
            let entry = wide(&path_text(&entry));
            check(
                ffi::PyWideStringList_Append(&raw mut config.module_search_paths, entry.as_ptr()),
                "module search path",
            )?;
        }
        let status = ffi::Py_InitializeFromConfig(config);
        ffi::PyConfig_Clear(config);
        check(status, "start")?;
        set_argv(&layout.argv);
        // Hand the interpreter lock back so that any thread can attach.
        ffi::PyEval_SaveThread();
    }
    Ok(())
}

unsafe fn set_argv(argv: &[String]) {
    let mut storage: Vec<Vec<Wide>> = argv.iter().map(|arg| wide(arg)).collect();
    if storage.is_empty() {
        return;
    }
    let mut pointers: Vec<*mut Wide> = storage.iter_mut().map(|arg| arg.as_mut_ptr()).collect();
    let count = c_int::try_from(pointers.len()).unwrap_or(c_int::MAX);
    // SAFETY: the pointers stay valid for the call; the interpreter copies the strings.
    #[allow(deprecated)]
    unsafe {
        ffi::PySys_SetArgv(count, pointers.as_mut_ptr());
    }
}

/// The output buffer class `sys.stdout` and `sys.stderr` are replaced with.
const OUTPUT_CLASS: &str = r#"
import io
class StdOutputRedirect(io.StringIO):
    def resetContent(self):
        self.seek(0)
        self.truncate(0)
"#;

fn after_start(py: Python<'_>, layout: &PythonLayout) -> PyResult<()> {
    let sys = py.import("sys")?;
    let modules = sys.getattr("modules")?;
    modules.set_item("cw._core", native::make_module(py)?)?;
    let path = sys.getattr("path")?.cast_into::<PyList>()?;
    for entry in layout.appended_paths() {
        path.append(path_text(&entry))?;
    }
    let output = PyModule::from_code(
        py,
        CString::new(OUTPUT_CLASS).unwrap_or_default().as_c_str(),
        c"<cw output>",
        c"cw_output",
    )?;
    let class = output.getattr("StdOutputRedirect")?;
    sys.setattr("stdout", class.call0()?)?;
    sys.setattr("stderr", class.call0()?)?;
    let environ = py.import("os")?.getattr("environ")?;
    let (tcl, tk) = layout.tcl_tk_libraries();
    environ.set_item("TCL_LIBRARY", path_text(&tcl))?;
    environ.set_item("TK_LIBRARY", path_text(&tk))?;
    Ok(())
}

/// Moves what programs wrote to `sys.stdout` and `sys.stderr` to the console.
pub fn flush_output(py: Python<'_>) {
    let Ok(sys) = py.import("sys") else {
        return;
    };
    for stream in ["stdout", "stderr"] {
        let Ok(buffer) = sys.getattr(stream) else {
            continue;
        };
        let Ok(text) = buffer
            .call_method0("getvalue")
            .and_then(|v| v.extract::<String>())
        else {
            continue;
        };
        if !text.is_empty() {
            native::report(text.strip_suffix('\n').unwrap_or(&text));
            let _ = buffer.call_method0("resetContent");
        }
    }
}

/// Stops the interpreter at application exit: debugger threads become daemons, every
/// monitoring tool is released, then the interpreter finalises. Threads a program left
/// running are waited for.
pub fn shutdown() {
    if !is_started() {
        return;
    }
    Python::attach(|py| {
        let _ = py.run(
            cr#"
import sys, threading
for t in threading.enumerate():
    if not t.daemon and ('pydevd' in t.name or 'debugpy' in t.name):
        try:
            t.daemon = True
        except RuntimeError:
            t._daemonic = True
for tool in (0, 1, 2, 5):
    try:
        if sys.monitoring.get_tool(tool) is not None:
            sys.monitoring.free_tool_id(tool)
    except Exception:
        pass
"#,
            None,
            None,
        );
    });
    // SAFETY: the interpreter was started by this module; this thread attaches to finalise.
    unsafe {
        ffi::PyGILState_Ensure();
        ffi::Py_FinalizeEx();
    }
}

/// The running interpreter's version as (major, minor, micro).
#[must_use]
pub fn running_version() -> (u8, u8, u8) {
    Python::attach(|py| {
        let info = py.version_info();
        (info.major, info.minor, info.patch)
    })
}

/// Creates the sandbox module `name` for the file `entry` and enters it in `sys.modules`:
/// its `__builtins__` is the `builtins` module, `__file__` the entry path, `__name__` the
/// module name and `__path__` the entry's folder.
fn sandbox_module<'py>(
    py: Python<'py>,
    name: &str,
    entry: &Path,
) -> PyResult<Bound<'py, PyModule>> {
    let module = PyModule::new(py, name)?;
    let folder = entry.parent().map(path_text).unwrap_or_default();
    module.setattr("__builtins__", py.import("builtins")?)?;
    module.setattr("__file__", path_text(entry))?;
    module.setattr("__name__", name)?;
    module.setattr("__path__", PyList::new(py, [folder])?)?;
    py.import("sys")?
        .getattr("modules")?
        .set_item(name, &module)?;
    Ok(module)
}

/// Compiles the file `entry` and executes it in `module`'s namespace.
fn execute_file(py: Python<'_>, module: &Bound<'_, PyModule>, entry: &Path) -> PyResult<()> {
    let source = std::fs::read(entry)
        .map_err(|error| pyo3::exceptions::PyOSError::new_err(error.to_string()))?;
    let builtins = py.import("builtins")?;
    let code = builtins.call_method1(
        "compile",
        (
            pyo3::types::PyBytes::new(py, &source),
            path_text(entry),
            "exec",
        ),
    )?;
    builtins.call_method1("exec", (code, module.dict()))?;
    Ok(())
}

/// Takes what was written to `sys.stdout` and `sys.stderr` since the last take, in that
/// order, and empties both.
#[must_use]
pub fn take_output(py: Python<'_>) -> String {
    let Ok(sys) = py.import("sys") else {
        return String::new();
    };
    let mut output = String::new();
    for stream in ["stdout", "stderr"] {
        let Ok(buffer) = sys.getattr(stream) else {
            continue;
        };
        if let Ok(text) = buffer
            .call_method0("getvalue")
            .and_then(|v| v.extract::<String>())
        {
            output.push_str(&text);
            let _ = buffer.call_method0("resetContent");
        }
    }
    output
}

/// What one direct run (a text command's) produced: the program's output and its error
/// report, if it failed.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DirectRun {
    /// What the program wrote to standard output and standard error.
    pub output: String,
    /// The formatted error, when the program failed.
    pub error: Option<String>,
    /// Seconds spent executing the module body.
    pub execute_seconds: f64,
    /// Seconds spent in `run`.
    pub run_seconds: f64,
}

fn direct(body: impl FnOnce(Python<'_>, &mut DirectRun) -> PyResult<()>) -> DirectRun {
    let mut result = DirectRun::default();
    if !is_started() {
        result.error = Some("the Python interpreter is not running".to_owned());
        return result;
    }
    let runtime = Rc::new(ProgramRuntime::new(true));
    native::with_runtime(runtime, || {
        outside_member_calls(|| {
            Python::attach(|py| {
                if let Err(error) = body(py, &mut result) {
                    result.error = Some(native::format_exception(py, &error));
                }
                result.output.push_str(&take_output(py));
            });
        });
    });
    result
}

/// Executes the file `entry` in its own sandbox module (no `run` call), as `Python.Run`
/// does with a file.
#[must_use]
pub fn execute_script_file(entry: &Path) -> DirectRun {
    direct(|py, result| {
        let module = sandbox_module(py, &sandbox_module_name(&path_text(entry)), entry)?;
        let started = std::time::Instant::now();
        let outcome = execute_file(py, &module, entry);
        result.execute_seconds = started.elapsed().as_secs_f64();
        outcome
    })
}

/// Executes source text in the interpreter's `__main__` module, as `Python.Run` does with
/// a script string.
#[must_use]
pub fn execute_source(source: &str) -> DirectRun {
    direct(|py, result| {
        let main = py.import("__main__")?;
        let builtins = py.import("builtins")?;
        let started = std::time::Instant::now();
        let code = builtins.call_method1("compile", (source, "<string>", "exec"))?;
        builtins.call_method1("exec", (code, main.dict()))?;
        result.execute_seconds = started.elapsed().as_secs_f64();
        Ok(())
    })
}

/// Executes the file `entry` in its own sandbox module and calls its `run` with `context`
/// (a JSON object; `IsApplicationStartup` is added as false when absent), as
/// `Python.RunScript` does. A file without `run` only executes.
#[must_use]
pub fn run_script_file(
    entry: &Path,
    context: &serde_json::Map<String, serde_json::Value>,
) -> DirectRun {
    direct(|py, result| {
        let module = sandbox_module(py, &sandbox_module_name(&path_text(entry)), entry)?;
        let started = std::time::Instant::now();
        let executed = execute_file(py, &module, entry);
        result.execute_seconds = started.elapsed().as_secs_f64();
        executed?;
        let Some(run) = module.dict().get_item("run")? else {
            return Ok(());
        };
        let mut context = context.clone();
        context
            .entry("IsApplicationStartup")
            .or_insert(serde_json::Value::Bool(false));
        let text = serde_json::Value::Object(context).to_string();
        let argument = py.import("json")?.call_method1("loads", (text,))?;
        let started = std::time::Instant::now();
        let ran = run.call1((argument,)).map(|_| ());
        result.run_seconds = started.elapsed().as_secs_f64();
        ran
    })
}

/// Loads Python programs into the embedded interpreter.
#[derive(Debug, Default)]
pub struct PythonLoader;

impl ModuleLoader for PythonLoader {
    fn load(&self, program: &ProgramSpec) -> Option<Box<dyn ProgramModule>> {
        if !is_started() {
            return None;
        }
        Some(Box::new(PythonProgram {
            name: program.module_name(),
            entry: PathBuf::from(program.entry.as_str()),
            module: None,
            runtime: None,
        }))
    }
}

/// One loaded Python program.
struct PythonProgram {
    name: String,
    entry: PathBuf,
    module: Option<Py<PyModule>>,
    runtime: Option<Rc<ProgramRuntime>>,
}

impl PythonProgram {
    /// Creates the sandbox module and executes the entry file in it (once).
    fn ensure_executed<'py>(&mut self, py: Python<'py>) -> PyResult<Bound<'py, PyModule>> {
        if let Some(module) = &self.module {
            return Ok(module.bind(py).clone());
        }
        let module = sandbox_module(py, &self.name, &self.entry)?;
        self.module = Some(module.clone().unbind());
        execute_file(py, &module, &self.entry)?;
        Ok(module)
    }

    /// Calls `run` or `stop` with the context; `Ok(false)` when the function is missing.
    fn call_entry(
        &mut self,
        function: &str,
        context: &ContextArgument,
    ) -> Result<bool, ProgramFailure> {
        let outcome = Python::attach(|py| -> PyResult<bool> {
            let module = self.ensure_executed(py)?;
            let Some(entry_point) = module.dict().get_item(function)? else {
                return Ok(false);
            };
            let text = match context {
                ContextArgument::Object(object) => {
                    serde_json::Value::Object(object.clone()).to_string()
                }
                ContextArgument::Text(text) => text.clone(),
            };
            let argument = py.import("json")?.call_method1("loads", (text,))?;
            let sys = py.import("sys")?;
            let flag = |name: &str| {
                sys.getattr(name)
                    .is_ok_and(|value| value.is(pyo3::types::PyBool::new(py, true).to_owned()))
            };
            if flag("debugging")
                && !flag("debugger_running")
                && let Ok(bridge) = py.import(DEBUG_BRIDGE)
                && let Ok(callback) = bridge.getattr("debug_callback")
            {
                callback.call1((entry_point, argument))?;
                return Ok(true);
            }
            entry_point.call1((argument,))?;
            Ok(true)
        });
        Python::attach(flush_output);
        match outcome {
            Ok(true) => Ok(true),
            Ok(false) => Err(ProgramFailure::new(format!(
                "{}: the program has no {function} function",
                path_text(&self.entry)
            ))),
            Err(error) => Err(ProgramFailure::new(Python::attach(|py| {
                native::format_exception(py, &error)
            }))),
        }
    }

    fn unload(&mut self) {
        let name = self.name.clone();
        Python::attach(|py| {
            if let Ok(modules) = py.import("sys").and_then(|sys| sys.getattr("modules"))
                && let Ok(modules) = modules.cast_into::<PyDict>()
            {
                let prefix = format!("{name}.");
                let keys: Vec<String> = modules
                    .keys()
                    .iter()
                    .filter_map(|key| key.extract::<String>().ok())
                    .filter(|key| *key == name || key.starts_with(&prefix))
                    .collect();
                for key in keys {
                    let _ = modules.del_item(key);
                }
            }
            self.module = None;
        });
    }
}

impl ProgramModule for PythonProgram {
    fn run(
        &mut self,
        context: &ContextArgument,
        runtime: &Rc<ProgramRuntime>,
    ) -> Result<bool, ProgramFailure> {
        self.runtime = Some(Rc::clone(runtime));
        native::with_runtime(Rc::clone(runtime), || {
            outside_member_calls(|| self.call_entry("run", context))
        })
    }

    fn has_stop(&self) -> bool {
        Python::attach(|py| {
            self.module
                .as_ref()
                .is_some_and(|module| module.bind(py).dict().contains("stop").unwrap_or(false))
        })
    }

    fn stop(
        &mut self,
        context: &ContextArgument,
        runtime: &Rc<ProgramRuntime>,
    ) -> Result<bool, ProgramFailure> {
        native::with_runtime(Rc::clone(runtime), || {
            outside_member_calls(|| self.call_entry("stop", context))
        })
    }
}

impl Drop for PythonProgram {
    fn drop(&mut self) {
        if self.module.is_some() && is_started() {
            self.unload();
        }
    }
}
