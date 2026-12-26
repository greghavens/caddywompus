//! The text commands of the `Scripts`, `APIDebug` and `APIData` subject areas.
//!
//! [`register`] adds them to the application's text-command processor, which does the
//! lookup and the tokenizing. The commands work on the shared script manager and never hold
//! it while a program's own code runs, so a program can run text commands itself.
//!
//! **Arguments** are the command's parameters in order (positional and flag parameters
//! alike). A path wrapped in one pair of double quotes loses them. A program path is used as
//! given when absolute and otherwise resolved against the configured test-data folder; it
//! names the entry file.
//!
//! **Results** are the exact words `OK`, `SCRIPT ERROR`, `Stopped`, `Failed`,
//! `All stopped`, `Running` and `Done`; failures (a missing argument, an unknown program, a
//! timeout) are errors with a message in our own words.
//!
//! **`APIDebug.loadScript <path> [/run]`** succeeds with an empty output. It fails, in
//! this order, without a path, with an empty path, when the path does not exist, when no
//! `.manifest` sits beside the entry file, when the manifest is not JSON or has no `type`
//! key, when registration fails (reported only when exactly one parameter was given;
//! otherwise the command goes on) and, with `/run`, when the program already runs.
//! The kind is add-in only for a `type` of exactly `addin`. `/run` queues an asynchronous
//! run with the API run context, so the command returns before the program starts.
//!
//! **`APIDebug.stopScript <path> [/unload]`** makes the same first three checks, then stops
//! the program synchronously with the API stop context (true for a program that is not
//! running) and, with `/unload`, takes the record out of the table (an unknown path
//! fails). It succeeds with an empty output.
//!
//! **`APIDebug.Objects`** takes no argument and dumps every alive API object's class
//! type. The host tracks no API object instances, so the dump is empty — the words the
//! product writes while no API object is alive.
//!
//! **`APIDebug.RecordType <type>`** records a type: `<type>` is a signed 32-bit number,
//! and a missing, empty, non-numeric or out-of-range argument fails. The command stores
//! the number in a thread-local record slot — the product's analytics record slot, which
//! this host has no subsystem for — and succeeds with an empty output. Further
//! arguments are ignored.
//!
//! **`APIData.Dump`** takes no argument and dumps the API data into the app xml file:
//! the product requires the file to exist and hold a `RuntimeInformation` node, then
//! writes an `APIObjects` node (holding the `live_instances` count) and an `APIScripts`
//! node (holding the active, running and last-run scripts) into it. This host has no
//! app xml file, so the dump fails the way the product fails without the file.

use std::cell::Cell;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::time::{Duration, Instant};

use cw_textcmd::{CommandSpec, Parameters, TextCommandProcessor};
use serde_json::Value;

use crate::context::RunStopContext;
use crate::enums::ScriptKind;
use crate::manager::{ScriptManager, SharedManager};
use crate::manifest::manifest_path_for;
use crate::paths::EntryPath;

/// A text command of this crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextCommand {
    /// `Scripts.Run <path>`.
    Run,
    /// `Scripts.Stop <path>`.
    Stop,
    /// `Scripts.StopAll`.
    StopAll,
    /// `Scripts.WaitUntilRunning <path> [seconds]`.
    WaitUntilRunning,
    /// `Scripts.WaitUntilStopped <path> [seconds]`.
    WaitUntilStopped,
    /// `APIDebug.EventHandlers` (an argument is accepted and ignored).
    EventHandlers,
    /// `APIDebug.ReleaseEventHandlers <owner>`.
    ReleaseEventHandlers,
    /// `APIDebug.loadScript <path> [/run]`.
    LoadScript,
    /// `APIDebug.stopScript <path> [/unload]`.
    StopScript,
    /// `APIDebug.Objects` (dumps the alive API objects; this host tracks none).
    Objects,
    /// `APIDebug.RecordType <type>` (further arguments are ignored).
    RecordType,
    /// `APIData.Dump` (dumps the API data into the app xml file).
    Dump,
}

impl TextCommand {
    /// Every command with its subject area, name and help text.
    pub const ALL: [(Self, &'static str, &'static str, &'static str); 12] = [
        (
            Self::Run,
            "Scripts",
            "Run",
            "<path> runs the program whose entry file is <path>.",
        ),
        (
            Self::Stop,
            "Scripts",
            "Stop",
            "<path> stops the program whose entry file is <path>.",
        ),
        (
            Self::StopAll,
            "Scripts",
            "StopAll",
            "Stops every running program.",
        ),
        (
            Self::WaitUntilRunning,
            "Scripts",
            "WaitUntilRunning",
            "<path> [seconds] waits until the program runs (10 seconds by default).",
        ),
        (
            Self::WaitUntilStopped,
            "Scripts",
            "WaitUntilStopped",
            "<path> [seconds] waits until the program has stopped (10 seconds by default).",
        ),
        (
            Self::EventHandlers,
            "APIDebug",
            "EventHandlers",
            "Lists the connected event handlers with the programs that own them.",
        ),
        (
            Self::ReleaseEventHandlers,
            "APIDebug",
            "ReleaseEventHandlers",
            "<owner> disconnects every event handler the program <owner> connected.",
        ),
        (
            Self::LoadScript,
            "APIDebug",
            "loadScript",
            "<path> [/run] adds the program at <path>; /run also runs it.",
        ),
        (
            Self::StopScript,
            "APIDebug",
            "stopScript",
            "<path> [/unload] stops the program at <path>; /unload also removes it.",
        ),
        (
            Self::Objects,
            "APIDebug",
            "Objects",
            "Lists the alive API objects.",
        ),
        (
            Self::RecordType,
            "APIDebug",
            "RecordType",
            "<type> records a type number.",
        ),
        (
            Self::Dump,
            "APIData",
            "Dump",
            "Writes the API data into the application data file.",
        ),
    ];

    /// The full command name, `<Area>.<Command>`.
    #[must_use]
    pub fn full_name(self) -> String {
        Self::ALL
            .iter()
            .find(|(command, ..)| *command == self)
            .map(|(_, area, name, _)| format!("{area}.{name}"))
            .unwrap_or_default()
    }
}

/// The result of a text command: its output, or an error message.
pub type CommandResult = Result<String, String>;

/// Removes one pair of double quotes around `text`.
#[must_use]
pub fn unquote(text: &str) -> &str {
    text.strip_prefix('"')
        .and_then(|inner| inner.strip_suffix('"'))
        .unwrap_or(text)
}

/// Adds the subject areas and commands of this crate to `processor`; `poll_interval` is
/// how often the wait commands look at the program.
pub fn register(
    processor: &TextCommandProcessor,
    manager: &SharedManager,
    poll_interval: Duration,
) {
    processor.register_area("Scripts", false, "Running and stopping programs");
    processor.register_area(
        "APIDebug",
        false,
        "Diagnostics of the programming interface",
    );
    processor.register_area("APIData", false, "Data of the programming interface");
    for (command, area, name, help) in TextCommand::ALL {
        let commands = TextCommands {
            manager: Rc::clone(manager),
            poll_interval,
        };
        processor.register(
            CommandSpec::new(area, name, help),
            Rc::new(move |parameters: &Parameters| {
                let arguments: Vec<String> = parameters
                    .all()
                    .into_iter()
                    .map(|p| unquote(p).to_owned())
                    .collect();
                commands
                    .run(command, &arguments, |flag| parameters.has_flag(flag))
                    .into()
            }),
        );
    }
}

/// Runs text commands against a shared manager.
#[derive(Debug, Clone)]
pub struct TextCommands {
    manager: SharedManager,
    poll_interval: Duration,
}

impl TextCommands {
    /// Commands over `manager`, polling every 100 ms while waiting.
    #[must_use]
    pub fn new(manager: SharedManager) -> Self {
        Self {
            manager,
            poll_interval: Duration::from_millis(100),
        }
    }

    /// Changes the wait poll interval.
    #[must_use]
    pub const fn with_poll_interval(mut self, interval: Duration) -> Self {
        self.poll_interval = interval;
        self
    }

    fn resolve(&self, argument: &str) -> EntryPath {
        let path = Path::new(argument);
        if path.is_absolute() {
            EntryPath::new(path)
        } else {
            EntryPath::new(self.manager.borrow().paths().test_data.join(path))
        }
    }

    fn known_program(&self, arguments: &[String]) -> Result<EntryPath, String> {
        let argument = arguments
            .first()
            .ok_or_else(|| "a program path is needed".to_owned())?;
        let entry = self.resolve(argument);
        if self.manager.borrow().record(&entry).is_none() {
            return Err(format!("no program is known at {entry}"));
        }
        Ok(entry)
    }

    /// Runs one command with its arguments (the parameters, unquoted) and its flags.
    pub fn run(
        &self,
        command: TextCommand,
        arguments: &[String],
        has_flag: impl Fn(&str) -> bool,
    ) -> CommandResult {
        match command {
            TextCommand::Run => {
                let entry = self.known_program(arguments)?;
                self.manager
                    .borrow_mut()
                    .set_context(RunStopContext::api_run());
                Ok(if ScriptManager::run_shared(&self.manager, &entry) {
                    "OK".to_owned()
                } else {
                    crate::hosts::SCRIPT_ERROR.to_owned()
                })
            }
            TextCommand::Stop => {
                let argument = arguments
                    .first()
                    .ok_or_else(|| "a program path is needed".to_owned())?;
                let entry = self.resolve(argument);
                self.manager
                    .borrow_mut()
                    .set_context(RunStopContext::api_stop());
                Ok(if ScriptManager::stop_shared(&self.manager, &entry) {
                    "Stopped".to_owned()
                } else {
                    "Failed".to_owned()
                })
            }
            TextCommand::StopAll => {
                if ScriptManager::fire_closing_down_shared(&self.manager) {
                    Ok("All stopped".to_owned())
                } else {
                    Err("at least one program reported a failed stop".to_owned())
                }
            }
            TextCommand::WaitUntilRunning | TextCommand::WaitUntilStopped => {
                let want_running = command == TextCommand::WaitUntilRunning;
                let argument = arguments
                    .first()
                    .ok_or_else(|| "a program path is needed".to_owned())?;
                let entry = self.resolve(argument);
                let seconds: u64 = match arguments.get(1) {
                    Some(text) => text
                        .parse()
                        .map_err(|_| format!("{text} is not a number of seconds"))?,
                    None => 10,
                };
                self.wait(&entry, want_running, seconds)
            }
            TextCommand::EventHandlers => Ok(event_handler_report(&self.manager.borrow())),
            TextCommand::ReleaseEventHandlers => {
                let owner = arguments
                    .first()
                    .ok_or_else(|| "a program entry path is needed".to_owned())?;
                self.manager.borrow().hub().release_all_handlers(owner);
                Ok("Done".to_owned())
            }
            TextCommand::LoadScript => self.load_script(arguments, has_flag("run")),
            TextCommand::StopScript => self.stop_script(arguments, has_flag("unload")),
            TextCommand::Objects => {
                // The product walks the alive API objects and writes each one's class
                // type into its output. The host tracks no API object instances, so the
                // dump is what the product writes while none is alive: empty.
                Ok(String::new())
            }
            TextCommand::RecordType => {
                let argument = arguments
                    .first()
                    .ok_or_else(|| "a record type is needed".to_owned())?;
                let value: i32 = argument
                    .parse()
                    .map_err(|_| format!("{argument} is not a valid record type"))?;
                RECORDED_TYPE.with(|slot| slot.set(Some(value)));
                Ok(String::new())
            }
            TextCommand::Dump => {
                // The product writes the API data into the app xml file: it must exist
                // and hold a RuntimeInformation node, then gains an APIObjects node
                // (live_instances) and an APIScripts node (active, running and last-run
                // scripts). This host has no app xml file, so the dump fails the way the
                // product fails without the file.
                Err("the app xml file does not exist".to_owned())
            }
        }
    }

    /// The first three checks of `loadScript` and `stopScript`: the path is given, not
    /// empty, and exists on disk once resolved.
    fn existing_path(&self, arguments: &[String]) -> Result<EntryPath, String> {
        let argument = arguments
            .first()
            .ok_or_else(|| "a program path is needed".to_owned())?;
        if argument.is_empty() {
            return Err("the program path is not valid".to_owned());
        }
        let entry = self.resolve(argument);
        if !entry.path().exists() {
            return Err(format!("{entry} does not exist"));
        }
        Ok(entry)
    }

    fn load_script(&self, arguments: &[String], run: bool) -> CommandResult {
        let entry = self.existing_path(arguments)?;
        let manifest = manifest_path_for(entry.path());
        if !manifest.is_file() {
            return Err(format!("no manifest exists at {}", manifest.display()));
        }
        let type_value = std::fs::read_to_string(&manifest)
            .ok()
            .and_then(|text| serde_json::from_str::<Value>(&text).ok())
            .and_then(|value| value.get("type").cloned())
            .ok_or_else(|| format!("the manifest {} names no type", manifest.display()))?;
        let kind = if type_value.as_str() == Some("addin") {
            ScriptKind::AddIn
        } else {
            ScriptKind::Script
        };
        let mut manager = self.manager.borrow_mut();
        if manager.load_script(entry.path(), kind).is_err() && arguments.len() == 1 {
            return Err(format!("{entry} could not be added"));
        }
        if run {
            if manager.is_running(&entry) {
                return Err(format!("{entry} could not be run"));
            }
            manager.set_context(RunStopContext::api_run());
            manager.queue_run(entry);
        }
        Ok(String::new())
    }

    fn stop_script(&self, arguments: &[String], unload: bool) -> CommandResult {
        let entry = self.existing_path(arguments)?;
        self.manager
            .borrow_mut()
            .set_context(RunStopContext::api_stop());
        if !ScriptManager::stop_shared(&self.manager, &entry) {
            return Err(format!("{entry} could not be stopped"));
        }
        if unload && self.manager.borrow_mut().unload_script(&entry).is_err() {
            return Err(format!("{entry} could not be unloaded"));
        }
        Ok(String::new())
    }

    fn wait(&self, entry: &EntryPath, want_running: bool, seconds: u64) -> CommandResult {
        // A timeout too large for the clock waits without a deadline instead of overflowing.
        let deadline = Instant::now().checked_add(Duration::from_secs(seconds));
        loop {
            if self.manager.borrow().is_running(entry) == want_running {
                return Ok(if want_running { "Running" } else { "Stopped" }.to_owned());
            }
            if deadline.is_some_and(|deadline| Instant::now() >= deadline) {
                return Err(if want_running {
                    format!("the program was still not running after {seconds} seconds")
                } else {
                    format!("the program was still running after {seconds} seconds")
                });
            }
            ScriptManager::process_idle_shared(&self.manager);
            std::thread::sleep(self.poll_interval);
        }
    }
}

/// The output of `APIDebug.EventHandlers`. Any argument is ignored: every connected handler
/// is listed. With none the output is `None`; otherwise a header `<count> EventHandlers:`,
/// a blank line, then per event object with handlers: its name on a line, one line per
/// handler holding a tab and the owning program's key (`null` when no program was active
/// when it was added), and a blank line.
#[must_use]
pub fn event_handler_report(manager: &ScriptManager) -> String {
    let groups = manager.hub().handler_groups();
    let total: usize = groups.iter().map(|(_, owners)| owners.len()).sum();
    if total == 0 {
        return "None".to_owned();
    }
    let mut report = format!("{total} EventHandlers:\n\n");
    for (event, owners) in groups {
        report.push_str(&event);
        report.push('\n');
        for owner in owners {
            report.push('\t');
            report.push_str(owner.as_deref().unwrap_or("null"));
            report.push('\n');
        }
        report.push('\n');
    }
    report
}

// The record slot `APIDebug.RecordType` writes. The product stores the recorded type in
// a thread-local analytics record slot; this host has no analytics subsystem, so the
// slot is the whole record.
thread_local! {
    static RECORDED_TYPE: Cell<Option<i32>> = const { Cell::new(None) };
}

/// The type the last `APIDebug.RecordType` recorded on this thread, or `None` when this
/// thread has recorded none.
#[must_use]
pub fn recorded_type() -> Option<i32> {
    RECORDED_TYPE.with(|slot| slot.get())
}

/// The test-data folder relative command paths resolve against.
#[must_use]
pub fn test_data_root(manager: &ScriptManager) -> PathBuf {
    manager.paths().test_data.clone()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::LocationType;
    use crate::manager::tests::{Fixture, Script};

    use cw_textcmd::Origin;
    use std::cell::RefCell;

    /// The commands registered in a processor over a fixture's manager.
    struct Harness {
        processor: Rc<TextCommandProcessor>,
        manager: SharedManager,
        _dir: tempfile::TempDir,
    }

    impl Harness {
        fn execute(&self, line: &str) -> CommandResult {
            let result = self.processor.execute(line, Origin::External);
            if result.is_ok() {
                Ok(result.text)
            } else {
                Err(result.text)
            }
        }
    }

    fn share_polling(fixture: Fixture, poll_interval: Duration) -> Harness {
        let Fixture { dir, manager, .. } = fixture;
        let manager = Rc::new(RefCell::new(manager));
        let processor = TextCommandProcessor::new();
        register(&processor, &manager, poll_interval);
        Harness {
            processor,
            manager,
            _dir: dir,
        }
    }

    fn share(fixture: Fixture) -> Harness {
        share_polling(fixture, Duration::from_millis(100))
    }

    #[test]
    fn commands_are_registered_in_their_areas() {
        let commands = share(Fixture::new());
        for (command, area, name, _) in TextCommand::ALL {
            let found = commands
                .processor
                .find(&format!("{area}.{name}"), false)
                .unwrap();
            assert_eq!(found.spec.full_name(), command.full_name());
            assert!(found.spec.exported);
        }
        assert_eq!(
            commands
                .processor
                .find("scripts.waituntilr", true)
                .unwrap()
                .spec
                .name,
            "WaitUntilRunning"
        );
        assert!(commands.processor.find("Scripts.Wait", true).is_none());
        assert_eq!(unquote("\"a b\""), "a b");
        assert_eq!(unquote("\"\""), "");
        assert_eq!(unquote("\"a"), "\"a");
    }

    #[test]
    fn run_stop_and_results() {
        let mut fixture = Fixture::new();
        let addin = fixture.add_program("Panel", "addin", Script::default());
        let broken = fixture.add_program(
            "Broken",
            "addin",
            Script {
                fail_run: true,
                ..Script::default()
            },
        );
        let commands = share(fixture);
        assert_eq!(
            commands.execute(&format!("Scripts.Run \"{addin}\"")),
            Ok("OK".to_owned())
        );
        assert_eq!(
            commands.execute(&format!("scripts.run \"{broken}\"")),
            Ok("SCRIPT ERROR".to_owned())
        );
        assert!(commands.execute("Scripts.Run").is_err());
        let unknown = commands
            .execute("Scripts.Run \"/nowhere/X/X.py\"")
            .unwrap_err();
        assert!(unknown.contains("/nowhere/X/X.py"));
        assert_eq!(
            commands.execute(&format!("Scripts.Stop \"{addin}\"")),
            Ok("Stopped".to_owned())
        );
        assert_eq!(
            commands.execute("Scripts.StopAll"),
            Ok("All stopped".to_owned())
        );
        assert!(commands.execute("Scripts.Nope").is_err());
    }

    #[test]
    fn stop_reports_failed_and_stop_all_reports_failures() {
        let mut fixture = Fixture::new();
        let stubborn = fixture.add_program("Stubborn", "addin", Script::default());
        let other = fixture.add_program("Other", "addin", Script::default());
        fixture.use_refusing_hosts(&["Stubborn", "Other"]);
        fixture.manager.run_script(&stubborn);
        fixture.manager.run_script(&other);
        let commands = share(fixture);
        assert_eq!(
            commands.execute(&format!("Scripts.Stop \"{stubborn}\"")),
            Ok("Failed".to_owned())
        );
        assert!(commands.execute("Scripts.StopAll").is_err());
    }

    #[test]
    fn relative_paths_resolve_against_the_test_data_folder() {
        let mut fixture = Fixture::new();
        let root = fixture.manager.paths().test_data.clone();
        let entry = fixture.write_program(
            &root,
            "Rel",
            r#"{"product": "Fusion", "type": "addin"}"#,
            Script::default(),
        );
        fixture.scan(&root, crate::enums::LocationType::USER);
        let commands = share(fixture);
        assert_eq!(
            commands.execute("Scripts.Run Rel/Rel.py"),
            Ok("OK".to_owned())
        );
        assert_eq!(test_data_root(&commands.manager.borrow()), root);
        assert!(commands.manager.borrow().is_running(&entry));
    }

    #[test]
    fn waits_pump_idle_work_and_time_out() {
        let mut fixture = Fixture::new();
        let addin = fixture.add_program("Panel", "addin", Script::default());
        fixture.manager.queue_run(addin.clone());
        let commands = share_polling(fixture, Duration::from_millis(1));
        assert_eq!(
            commands.execute(&format!("Scripts.WaitUntilRunning \"{addin}\" 5")),
            Ok("Running".to_owned())
        );
        let timeout = commands
            .execute(&format!("Scripts.WaitUntilStopped \"{addin}\" 0"))
            .unwrap_err();
        assert!(timeout.contains('0'));
        commands
            .manager
            .borrow()
            .runtime(&addin)
            .unwrap()
            .request_terminate();
        assert_eq!(
            commands.execute(&format!("Scripts.WaitUntilStopped \"{addin}\"")),
            Ok("Stopped".to_owned())
        );
        assert!(
            commands
                .execute(&format!("Scripts.WaitUntilRunning \"{addin}\" x"))
                .is_err()
        );
    }

    #[test]
    fn handler_listing_and_release() {
        use crate::events::{CustomEventArgs, EventHandler};
        use std::rc::Rc;
        struct Noop;
        impl EventHandler<CustomEventArgs> for Noop {
            fn notify(&self, _args: &CustomEventArgs) {}
        }
        let fixture = Fixture::new();
        let event = fixture.manager.custom_events().register("tick").unwrap();
        let handler: Rc<dyn EventHandler<CustomEventArgs>> = Rc::new(Noop);
        let anonymous: Rc<dyn EventHandler<CustomEventArgs>> = Rc::new(Noop);
        let other = fixture.manager.custom_events().register("tock").unwrap();
        let unused = fixture.manager.custom_events().register("idle").unwrap();
        fixture
            .manager
            .hub()
            .active_scripts()
            .with("/p/A/A.py", "run", || event.add(&handler));
        event.add(&anonymous);
        fixture
            .manager
            .hub()
            .active_scripts()
            .with("/p/B/B.py", "run", || other.add(&handler));
        let commands = share(fixture);
        let listing = commands.execute("APIDebug.EventHandlers").unwrap();
        assert_eq!(
            listing,
            "3 EventHandlers:\n\ntick\n\t/p/A/A.py\n\tnull\n\ntock\n\t/p/B/B.py\n\n"
        );
        // The argument does not filter.
        assert_eq!(
            commands.execute("APIDebug.EventHandlers \"/p/B/B.py\""),
            Ok(listing)
        );
        drop(unused);
        drop(anonymous);
        commands
            .execute("APIDebug.ReleaseEventHandlers \"/p/B/B.py\"")
            .unwrap();
        assert!(commands.execute("APIDebug.ReleaseEventHandlers").is_err());
        assert_eq!(
            commands.execute("APIDebug.ReleaseEventHandlers \"/p/A/A.py\""),
            Ok("Done".to_owned())
        );
        assert_eq!(
            commands.execute("APIDebug.EventHandlers"),
            Ok("None".to_owned())
        );
        assert_eq!(TextCommand::StopAll.full_name(), "Scripts.StopAll");
    }

    fn store(commands: &Harness) -> Option<String> {
        std::fs::read_to_string(crate::store::store_path(commands.manager.borrow().paths())).ok()
    }

    #[test]
    fn load_script_registers_linked_and_queues_the_run() {
        let fixture = Fixture::new();
        let elsewhere = fixture.dir.path().join("elsewhere");
        let entry = fixture.write_program(
            &elsewhere,
            "Loose",
            r#"{"product": "Fusion", "type": "addin"}"#,
            Script::default(),
        );
        let commands = share(fixture);
        let before = store(&commands);
        assert_eq!(
            commands.execute(&format!("APIDebug.loadScript \"{entry}\" /run")),
            Ok(String::new())
        );
        // Queued, not yet running; running again is refused once it runs.
        assert!(!commands.manager.borrow().is_running(&entry));
        ScriptManager::process_idle_shared(&commands.manager);
        assert!(commands.manager.borrow().is_running(&entry));
        assert_eq!(
            commands.execute(&format!("apidebug.loadscript \"{entry}\" /RUN")),
            Err(format!("{entry} could not be run"))
        );
        // Registering the same path again without /run succeeds.
        assert_eq!(
            commands.execute(&format!("APIDebug.loadScript \"{entry}\"")),
            Ok(String::new())
        );
        let record = commands.manager.borrow().record(&entry).unwrap().clone();
        assert_eq!(record.location, LocationType::LINKED);
        assert_eq!(record.kind(), ScriptKind::AddIn);
        assert!(entry.folder().join(".vscode/launch.json").is_file());
        // Stop, then unload; a second unload fails while the stop still succeeds.
        assert_eq!(
            commands.execute(&format!("APIDebug.stopScript \"{entry}\" /unload")),
            Ok(String::new())
        );
        assert!(!commands.manager.borrow().is_running(&entry));
        assert!(commands.manager.borrow().record(&entry).is_none());
        assert_eq!(
            commands.execute(&format!("APIDebug.stopScript \"{entry}\" /unload")),
            Err(format!("{entry} could not be unloaded"))
        );
        assert_eq!(
            commands.execute(&format!("APIDebug.stopScript \"{entry}\"")),
            Ok(String::new())
        );
        assert!(commands.manager.borrow().unloaded().contains(&entry));
        // Neither command rewrites the per-user list.
        assert_eq!(store(&commands), before);
    }

    #[test]
    fn load_script_failures_in_order() {
        let mut fixture = Fixture::new();
        let elsewhere = fixture.dir.path().join("elsewhere");
        let wrong_case = fixture.write_program(
            &elsewhere,
            "WrongCase",
            r#"{"product": "Fusion", "type": "Script"}"#,
            Script::default(),
        );
        let untyped = fixture.write_program(
            &elsewhere,
            "Untyped",
            r#"{"product": "Fusion"}"#,
            Script::default(),
        );
        let bare = elsewhere.join("Bare").join("Bare.py");
        std::fs::create_dir_all(bare.parent().unwrap()).unwrap();
        std::fs::write(&bare, "# no manifest").unwrap();
        let sample = fixture.add_program("Sample", "addin", Script::default());
        let missing = elsewhere.join("Gone").join("Gone.py");
        let commands = share(fixture);
        let load = |commands: &Harness, rest: &str| {
            commands.execute(&format!("APIDebug.loadScript {rest}"))
        };
        assert_eq!(
            load(&commands, ""),
            Err("a program path is needed".to_owned())
        );
        assert_eq!(
            load(&commands, "\"\""),
            Err("the program path is not valid".to_owned())
        );
        assert!(
            load(&commands, &format!("\"{}\"", missing.display()))
                .unwrap_err()
                .ends_with("does not exist")
        );
        assert!(
            load(&commands, &format!("\"{}\"", bare.display()))
                .unwrap_err()
                .starts_with("no manifest exists")
        );
        assert!(
            load(&commands, &format!("\"{untyped}\""))
                .unwrap_err()
                .ends_with("names no type")
        );
        // `Script` is a script to the command but an add-in to the manifest's own kind.
        assert_eq!(
            load(&commands, &format!("\"{wrong_case}\"")),
            Err(format!("{wrong_case} could not be added"))
        );
        // With a second positional argument the failure is not reported.
        assert_eq!(
            load(&commands, &format!("\"{wrong_case}\" extra")),
            Ok(String::new())
        );
        assert!(commands.manager.borrow().record(&wrong_case).is_none());
        // A known program of another kind fails; one of the same kind becomes linked.
        std::fs::write(
            sample.folder().join("Sample.manifest"),
            r#"{"product": "Fusion", "type": "script"}"#,
        )
        .unwrap();
        assert_eq!(
            load(&commands, &format!("\"{sample}\"")),
            Err(format!("{sample} could not be added"))
        );
        std::fs::write(
            sample.folder().join("Sample.manifest"),
            r#"{"product": "Fusion", "type": "addin"}"#,
        )
        .unwrap();
        assert_eq!(
            commands.manager.borrow().record(&sample).unwrap().location,
            LocationType::USER
        );
        assert_eq!(load(&commands, &format!("\"{sample}\"")), Ok(String::new()));
        assert_eq!(
            commands.manager.borrow().record(&sample).unwrap().location,
            LocationType::LINKED
        );
        // stopScript makes the same first checks.
        assert_eq!(
            commands.execute("APIDebug.stopScript"),
            Err("a program path is needed".to_owned())
        );
        assert!(
            commands
                .execute(&format!("APIDebug.stopScript \"{}\"", missing.display()))
                .unwrap_err()
                .ends_with("does not exist")
        );
    }

    #[test]
    fn objects_record_type_and_dump() {
        let fixture = Fixture::new();
        let commands = share(fixture);
        // Objects takes no argument and dumps nothing: no API object instance is tracked.
        assert_eq!(commands.execute("APIDebug.Objects"), Ok(String::new()));
        assert_eq!(
            commands.execute("APIDebug.Objects /extra"),
            Ok(String::new())
        );
        // RecordType stores the number and outputs nothing.
        assert_eq!(commands.execute("APIDebug.RecordType 2"), Ok(String::new()));
        assert_eq!(recorded_type(), Some(2));
        assert_eq!(
            commands.execute("apidebug.RecordType -2147483648"),
            Ok(String::new())
        );
        assert_eq!(recorded_type(), Some(i32::MIN));
        assert_eq!(
            commands.execute("APIDebug.RecordType +7 extra"),
            Ok(String::new())
        );
        assert_eq!(recorded_type(), Some(7));
        // A missing, empty, non-numeric or out-of-range type fails and keeps the last one.
        assert_eq!(
            commands.execute("APIDebug.RecordType"),
            Err("a record type is needed".to_owned())
        );
        assert!(commands.execute("APIDebug.RecordType \"\"").is_err());
        assert!(commands.execute("APIDebug.RecordType x").is_err());
        assert!(commands.execute("APIDebug.RecordType 2147483648").is_err());
        assert!(commands.execute("APIDebug.RecordType -2147483649").is_err());
        assert_eq!(recorded_type(), Some(7));
        // Dump: this host has no app xml file.
        assert_eq!(
            commands.execute("APIData.Dump"),
            Err("the app xml file does not exist".to_owned())
        );
        assert_eq!(TextCommand::Objects.full_name(), "APIDebug.Objects");
        assert_eq!(TextCommand::RecordType.full_name(), "APIDebug.RecordType");
        assert_eq!(TextCommand::Dump.full_name(), "APIData.Dump");
    }

    #[test]
    fn the_two_api_debug_areas_stay_separate_for_prefixes() {
        let commands = share(Fixture::new());
        let found = |name: &str| {
            commands
                .processor
                .find(name, true)
                .map(|info| info.spec.full_name())
        };
        // Two areas start with `apid`, so only an exact area name or a longer prefix
        // finds a command; within APIDebug `o` is unique but `r` is not.
        assert_eq!(found("apid.dump"), None);
        assert_eq!(found("apidata.dump").as_deref(), Some("APIData.Dump"));
        assert_eq!(found("apidebug.o").as_deref(), Some("APIDebug.Objects"));
        assert_eq!(found("apidebug.r"), None);
    }
}
