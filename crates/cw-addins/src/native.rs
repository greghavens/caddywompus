//! The native module loader the C++ host runs programs through.
//!
//! A C++ program is a shared library whose entry file carries the native entry extension
//! discovery recognises (on Linux the file is an ordinary shared object). The loader opens
//! the library and looks up two exported C functions, each taking the context text as a
//! NUL-terminated string and returning a C `bool`:
//!
//! * `run`, required: without it the host unloads the library and the run fails;
//! * `stop`, optional (scripts usually have none).
//!
//! A library that cannot be opened is not loaded and the run fails. Closing happens when
//! the host drops the module, after `stop`.

use std::collections::HashMap;
use std::ffi::{CString, c_char};
use std::rc::Rc;

use libloading::Library;

use crate::enums::HostType;
use crate::hosts::{
    ContextArgument, ModuleLoader, ProgramFailure, ProgramModule, ProgramRuntime, ProgramSpec,
};

/// The signature of the `run` and `stop` exports.
type EntryPoint = unsafe extern "C" fn(*const c_char) -> bool;

/// Loads C++ programs from their shared libraries.
#[derive(Clone, Copy, Debug, Default)]
pub struct NativeLoader;

impl NativeLoader {
    /// The loader.
    #[must_use]
    pub const fn new() -> Self {
        Self
    }
}

impl ModuleLoader for NativeLoader {
    fn load(&self, program: &ProgramSpec) -> Option<Box<dyn ProgramModule>> {
        // SAFETY: opening a program's library runs its initialisers; the user installed
        // the program to be run by this host, which is the contract of a native add-in.
        let library = unsafe { Library::new(program.entry.path()) }.ok()?;
        // SAFETY: the symbols are looked up with the signature the add-in contract
        // declares for both exports.
        let run = unsafe { library.get::<EntryPoint>(b"run\0") }
            .ok()
            .map(|symbol| *symbol);
        // SAFETY: as above.
        let stop = unsafe { library.get::<EntryPoint>(b"stop\0") }
            .ok()
            .map(|symbol| *symbol);
        Some(Box::new(NativeModule {
            run,
            stop,
            _library: library,
        }))
    }
}

/// The loader map entry for C++ programs, ready to pass to
/// [`ScriptManager::new`](crate::manager::ScriptManager::new).
#[must_use]
pub fn native_loaders() -> HashMap<HostType, Rc<dyn ModuleLoader>> {
    let mut loaders: HashMap<HostType, Rc<dyn ModuleLoader>> = HashMap::new();
    loaders.insert(HostType::Cpp, Rc::new(NativeLoader::new()));
    loaders
}

/// An open program library and its entry points. The function pointers stay valid while
/// the library is open, and the library is closed only when the module is dropped.
struct NativeModule {
    run: Option<EntryPoint>,
    stop: Option<EntryPoint>,
    _library: Library,
}

impl std::fmt::Debug for NativeModule {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NativeModule")
            .field("run", &self.run.is_some())
            .field("stop", &self.stop.is_some())
            .finish_non_exhaustive()
    }
}

/// The context as the C string the exports receive. A context carrying a NUL byte cannot
/// be passed; it is cut at that byte.
fn context_text(context: &ContextArgument) -> CString {
    let text = match context {
        ContextArgument::Text(text) => text.clone(),
        ContextArgument::Object(object) => serde_json::Value::Object(object.clone()).to_string(),
    };
    let cut = text.split('\0').next().unwrap_or_default().to_owned();
    CString::new(cut).unwrap_or_default()
}

fn call(
    entry: Option<EntryPoint>,
    name: &str,
    context: &ContextArgument,
) -> Result<bool, ProgramFailure> {
    let entry =
        entry.ok_or_else(|| ProgramFailure::new(format!("the library exports no {name}")))?;
    let text = context_text(context);
    // SAFETY: the pointer comes from the open library and the argument is a valid
    // NUL-terminated string that outlives the call.
    Ok(unsafe { entry(text.as_ptr()) })
}

impl ProgramModule for NativeModule {
    fn run(
        &mut self,
        context: &ContextArgument,
        _runtime: &Rc<ProgramRuntime>,
    ) -> Result<bool, ProgramFailure> {
        call(self.run, "run", context)
    }

    fn has_stop(&self) -> bool {
        self.stop.is_some()
    }

    fn stop(
        &mut self,
        context: &ContextArgument,
        _runtime: &Rc<ProgramRuntime>,
    ) -> Result<bool, ProgramFailure> {
        call(self.stop, "stop", context)
    }

    fn has_run(&self) -> bool {
        self.run.is_some()
    }
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::path::{Path, PathBuf};

    use super::*;
    use crate::context::{ContextCall, RunStopContext};
    use crate::enums::ScriptKind;
    use crate::events::ActiveScriptStack;
    use crate::hosts::{Console, HostEnvironment, NativeHost, ScriptHost};
    use crate::paths::EntryPath;

    /// Compiles a C library into `<root>/<name>/<name>.<entry extension>` whose exports
    /// append what they receive to `log` (`run` returns `run_result`).
    fn library(root: &Path, name: &str, log: &Path, run_result: bool, exports: &[&str]) -> PathBuf {
        let folder = root.join(name);
        std::fs::create_dir_all(&folder).unwrap();
        let mut source = String::from("#include <stdbool.h>\n#include <stdio.h>\n");
        for export in exports {
            let result = if *export == "run" { run_result } else { true };
            source.push_str(&format!(
                "bool {export}(const char* context) {{\n\
                 FILE* f = fopen(\"{}\", \"a\");\n\
                 fprintf(f, \"{export} %s\\n\", context);\n\
                 fclose(f);\n\
                 return {result};\n}}\n",
                log.display()
            ));
        }
        let c_file = folder.join(format!("{name}.c"));
        std::fs::write(&c_file, source).unwrap();
        let output = folder.join(format!("{name}.{}", HostType::Cpp.entry_extension()));
        let status = std::process::Command::new("cc")
            .args(["-shared", "-fPIC", "-o"])
            .arg(&output)
            .arg(&c_file)
            .status()
            .unwrap();
        assert!(status.success(), "the C fixture did not compile");
        output
    }

    fn native_host(entry: &Path, kind: ScriptKind) -> (NativeHost, Console, Rc<Cell<usize>>) {
        let console = Console::new();
        let notifications = Rc::new(Cell::new(0));
        let environment = HostEnvironment {
            program: ProgramSpec {
                entry: EntryPath::new(entry),
                kind,
                host_type: HostType::Cpp,
            },
            loader: native_loaders()[&HostType::Cpp].clone(),
            console: console.clone(),
            active: ActiveScriptStack::new(),
        };
        (
            NativeHost::new(environment, Rc::clone(&notifications)),
            console,
            notifications,
        )
    }

    fn log_lines(log: &Path) -> Vec<String> {
        std::fs::read_to_string(log)
            .unwrap_or_default()
            .lines()
            .map(str::to_owned)
            .collect()
    }

    #[test]
    fn native_add_in_runs_and_stops_with_the_context_text() {
        let dir = tempfile::tempdir().unwrap();
        let log = dir.path().join("calls.log");
        let entry = library(dir.path(), "Gear", &log, true, &["run", "stop"]);
        let (mut host, _console, notifications) = native_host(&entry, ScriptKind::AddIn);
        let run = RunStopContext::startup();
        let outcome = host.run(&run, false);
        assert!(outcome.success && !outcome.ended);
        assert!(host.is_loaded());
        let stop = RunStopContext::closing();
        assert!(host.stop(&stop));
        assert!(!host.is_loaded());
        assert_eq!(notifications.get(), 1);
        assert_eq!(
            log_lines(&log),
            [
                format!("run {}", run.cpp_argument_text(ContextCall::Run)),
                format!("stop {}", stop.cpp_argument_text(ContextCall::Stop)),
            ]
        );
    }

    #[test]
    fn native_run_false_stops_at_once_and_missing_pieces_fail() {
        let dir = tempfile::tempdir().unwrap();
        let log = dir.path().join("calls.log");
        // `run` returns false: the host stops and unloads at once yet reports success.
        let entry = library(dir.path(), "Refuse", &log, false, &["run", "stop"]);
        let (mut host, _console, _notifications) = native_host(&entry, ScriptKind::AddIn);
        let outcome = host.run(&RunStopContext::api_run(), false);
        assert!(outcome.success);
        assert!(!host.is_loaded());
        assert_eq!(log_lines(&log).len(), 2);
        // No `run` export: the library is unloaded and the run fails.
        let entry = library(dir.path(), "NoRun", &log, true, &["stop"]);
        let (mut host, _console, _notifications) = native_host(&entry, ScriptKind::AddIn);
        assert!(!host.run(&RunStopContext::api_run(), false).success);
        assert!(!host.is_loaded());
        // A file that is not a library is not loaded.
        let bogus = dir
            .path()
            .join("Bogus")
            .join(format!("Bogus.{}", HostType::Cpp.entry_extension()));
        std::fs::create_dir_all(bogus.parent().unwrap()).unwrap();
        std::fs::write(&bogus, "not a library").unwrap();
        let (mut host, _console, _notifications) = native_host(&bogus, ScriptKind::Script);
        assert!(!host.run(&RunStopContext::api_run(), false).success);
        // A script without `stop` ends with its run: only `run` is called and the
        // library is unloaded.
        let entry = library(dir.path(), "Once", &log, true, &["run"]);
        let (mut host, _console, _notifications) = native_host(&entry, ScriptKind::Script);
        let before = log_lines(&log).len();
        let outcome = host.run(&RunStopContext::api_run(), false);
        assert!(outcome.success && outcome.ended);
        assert!(!host.is_loaded());
        assert_eq!(log_lines(&log).len(), before + 1);
    }
}
