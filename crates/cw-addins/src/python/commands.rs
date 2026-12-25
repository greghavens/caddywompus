//! The text commands of the `Python` subject area that belong to the language host.
//!
//! **`Python.RunScript <file> [<json file>]`** (exported) executes a script file in its own
//! sandbox module and calls its `run` with a context object:
//!
//! 1. Without a parameter the command fails.
//! 2. The file is looked for as given, then under the executable's folder, the user data
//!    folder and each script folder ([`RunScriptFolders`]); a relative path that exists
//!    under the test-data folder is taken from there first. None found: failure.
//! 3. With `/ignoreError` the script runs with an empty context and the command succeeds
//!    whatever the script did.
//! 4. Otherwise, with exactly two parameters, the second is the context: a path ending in
//!    `.json` must exist and its object is the context; any other path is wrapped in a
//!    generated object `{"fileName": <path>, "overwriteFile": "true"}` (`"false"` with
//!    `/dontOverwriteFile`). With any other number of parameters the context is empty.
//! 5. `IsApplicationStartup` is false in the context. A failure of the module body or of
//!    `run` fails the command with the formatted error; otherwise the output is what the
//!    script printed.
//!
//! **`Python.Execute <text command>`** runs its parameter as a text command line.
//! **`Python.Background [/On | /Off]`** switches whether background threads may run
//! Python work and reports the state; **`Python.Stats`** reports the background task
//! counts. These three are palette commands (not exported).

use std::cell::Cell;
use std::path::{Path, PathBuf};
use std::rc::{Rc, Weak};

use cw_textcmd::{CommandResult, CommandSpec, Parameters, TextCommandProcessor};
use serde_json::{Map, Value};

use crate::textcmd::unquote;

/// The folders `Python.RunScript` looks for a relative script file in, after the path as
/// given.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RunScriptFolders {
    /// The executable's folder.
    pub executable: PathBuf,
    /// The per-user data folder.
    pub user_data: PathBuf,
    /// The script folders, in search order.
    pub scripts: Vec<PathBuf>,
    /// The test-data folder relative paths may name.
    pub test_data: PathBuf,
}

impl RunScriptFolders {
    /// Finds the script file `name`.
    #[must_use]
    pub fn find(&self, name: &str) -> Option<PathBuf> {
        let path = Path::new(name);
        if path.is_relative() {
            let under_test_data = self.test_data.join(path);
            if under_test_data.exists() {
                return Some(under_test_data);
            }
        }
        std::iter::once(PathBuf::new())
            .chain([self.executable.clone(), self.user_data.clone()])
            .chain(self.scripts.iter().cloned())
            .map(|folder| folder.join(path))
            .find(|candidate| candidate.exists())
    }

    fn test_relative(&self, name: &str) -> PathBuf {
        let path = Path::new(name);
        if path.is_relative() {
            let under_test_data = self.test_data.join(path);
            if under_test_data.exists() {
                return under_test_data;
            }
        }
        path.to_path_buf()
    }
}

/// The background-processing state `Python.Background` and `Python.Stats` report.
#[derive(Debug, Default)]
pub struct Background {
    enabled: Cell<bool>,
    created: Cell<u64>,
    deleted: Cell<u64>,
    worked: Cell<u64>,
    failed: Cell<u64>,
}

impl Background {
    /// Whether background threads may run Python work.
    #[must_use]
    pub fn enabled(&self) -> bool {
        self.enabled.get()
    }

    fn state_line(&self) -> String {
        if self.enabled.get() {
            "Background threads are enabled for Python processing.".to_owned()
        } else {
            "Background threads are disabled for Python processing.".to_owned()
        }
    }

    fn stats_line(&self) -> String {
        format!(
            "Background Python tasks created {}; deleted {}; worked {}; failed {}",
            self.created.get(),
            self.deleted.get(),
            self.worked.get(),
            self.failed.get()
        )
    }
}

/// The context `Python.RunScript` passes to `run` (step 4 of the module documentation).
///
/// # Errors
/// The failure message: a missing `.json` file, or a generated file that cannot be written.
pub fn run_script_context(
    parameters: &[String],
    dont_overwrite: bool,
    folders: &RunScriptFolders,
    scratch: &Path,
) -> Result<Map<String, Value>, String> {
    if parameters.len() != 2 {
        return Ok(Map::new());
    }
    let second = folders.test_relative(&parameters[1]);
    let text = second.to_string_lossy();
    let json_file = if text.len() >= 5 && text[text.len() - 5..].eq_ignore_ascii_case(".json") {
        if !second.exists() {
            return Err(format!(
                "The JSON file {} does not exist.",
                second.display()
            ));
        }
        second
    } else {
        let generated = serde_json::json!({
            "fileName": text,
            "overwriteFile": if dont_overwrite { "false" } else { "true" },
        });
        std::fs::create_dir_all(scratch).map_err(|e| e.to_string())?;
        let file = scratch.join("python-run-script-arguments.json");
        std::fs::write(&file, generated.to_string())
            .map_err(|e| format!("The arguments file could not be written: {e}"))?;
        file
    };
    Ok(std::fs::read_to_string(&json_file)
        .ok()
        .and_then(|text| serde_json::from_str::<Value>(&text).ok())
        .and_then(|value| match value {
            Value::Object(object) => Some(object),
            _ => None,
        })
        .unwrap_or_default())
}

/// Adds the host's `Python` commands to `processor`.
pub fn register(
    processor: &Rc<TextCommandProcessor>,
    folders: RunScriptFolders,
    scratch: PathBuf,
) -> Rc<Background> {
    processor.register_area("Python", false, "The Python language host");
    let background = Rc::new(Background::default());
    processor.register(
        CommandSpec::new(
            "Python",
            "RunScript",
            "<file> [<json file>] runs a Python script file; a JSON file gives run's context, \
             any other file is passed by name. /dontOverwriteFile asks the script to append \
             to that file; /ignoreError runs the script and ignores its result.",
        ),
        Rc::new(move |parameters: &Parameters| run_script(parameters, &folders, &scratch)),
    );
    let weak: Weak<TextCommandProcessor> = Rc::downgrade(processor);
    processor.register(
        CommandSpec::new(
            "Python",
            "Execute",
            "<text command> parses a text and runs it as a text command.",
        )
        .access(false, false),
        Rc::new(move |parameters: &Parameters| {
            let Some(line) = parameters.get(0) else {
                return CommandResult::failed("A text command is needed.");
            };
            match weak.upgrade() {
                Some(processor) => processor.execute(line, parameters.origin),
                None => CommandResult::failed("The text-command processor has gone."),
            }
        }),
    );
    let state = Rc::clone(&background);
    processor.register(
        CommandSpec::new(
            "Python",
            "Background",
            "/On /Off changes whether background threads can run Python work.",
        )
        .access(false, false),
        Rc::new(move |parameters: &Parameters| {
            if parameters.has_flag("On") {
                state.enabled.set(true);
            } else if parameters.has_flag("Off") {
                state.enabled.set(false);
            }
            CommandResult::ok(state.state_line())
        }),
    );
    let state = Rc::clone(&background);
    processor.register(
        CommandSpec::new(
            "Python",
            "Stats",
            "Reports the background processing counts.",
        )
        .access(false, false),
        Rc::new(move |_: &Parameters| CommandResult::ok(state.stats_line())),
    );
    background
}

fn run_script(
    parameters: &Parameters,
    folders: &RunScriptFolders,
    scratch: &Path,
) -> CommandResult {
    let arguments: Vec<String> = parameters
        .all()
        .into_iter()
        .map(|p| unquote(p).to_owned())
        .collect();
    let Some(name) = arguments.first() else {
        return CommandResult::failed("A Python script file is needed.");
    };
    let Some(file) = folders.find(name) else {
        return CommandResult::failed(format!("The script file {name} does not exist."));
    };
    if parameters.has_flag("ignoreError") {
        let run = super::run_script_file(&file, &Map::new());
        return CommandResult::ok(run.output);
    }
    let context = match run_script_context(
        &arguments,
        parameters.has_flag("dontOverwriteFile"),
        folders,
        scratch,
    ) {
        Ok(context) => context,
        Err(message) => return CommandResult::failed(message),
    };
    let run = super::run_script_file(&file, &context);
    match run.error {
        Some(error) => CommandResult::failed(format!("{}{error}", run.output)),
        None => CommandResult::ok(run.output),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn folders_search_in_order() {
        let dir = tempfile::tempdir().unwrap();
        let scripts = dir.path().join("scripts");
        let test_data = dir.path().join("test");
        std::fs::create_dir_all(&scripts).unwrap();
        std::fs::create_dir_all(&test_data).unwrap();
        std::fs::write(scripts.join("a.py"), "").unwrap();
        std::fs::write(test_data.join("b.py"), "").unwrap();
        let folders = RunScriptFolders {
            executable: dir.path().join("bin"),
            user_data: dir.path().join("data"),
            scripts: vec![scripts.clone()],
            test_data: test_data.clone(),
        };
        assert_eq!(folders.find("a.py"), Some(scripts.join("a.py")));
        assert_eq!(folders.find("b.py"), Some(test_data.join("b.py")));
        assert_eq!(folders.find("c.py"), None);
        let absolute = scripts.join("a.py");
        assert_eq!(folders.find(&absolute.to_string_lossy()), Some(absolute));
    }

    #[test]
    fn contexts() {
        let dir = tempfile::tempdir().unwrap();
        let folders = RunScriptFolders::default();
        let json = dir.path().join("in.JSON");
        std::fs::write(&json, r#"{"a": 1}"#).unwrap();
        let one = |second: &str, dont: bool| {
            run_script_context(
                &["x.py".to_owned(), second.to_owned()],
                dont,
                &folders,
                dir.path(),
            )
        };
        assert_eq!(one(&json.to_string_lossy(), false).unwrap()["a"], 1);
        assert!(one("/no/such.json", false).is_err());
        let generated = one("/some/out.txt", true).unwrap();
        assert_eq!(generated["fileName"], "/some/out.txt");
        assert_eq!(generated["overwriteFile"], "false");
        assert_eq!(
            one("/some/out.txt", false).unwrap()["overwriteFile"],
            "true"
        );
        assert!(
            run_script_context(&["x.py".to_owned()], false, &folders, dir.path())
                .unwrap()
                .is_empty()
        );
    }
}
