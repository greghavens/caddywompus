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
        _runtime: &ProgramRuntime,
    ) -> Result<bool, ProgramFailure> {
        call(self.run, "run", context)
    }

    fn has_stop(&self) -> bool {
        self.stop.is_some()
    }

    fn stop(
        &mut self,
        context: &ContextArgument,
        _runtime: &ProgramRuntime,
    ) -> Result<bool, ProgramFailure> {
        call(self.stop, "stop", context)
    }

    fn has_run(&self) -> bool {
        self.run.is_some()
    }
}
