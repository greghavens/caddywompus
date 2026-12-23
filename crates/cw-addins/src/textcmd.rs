//! The text commands of the `Scripts` and `APIDebug` subject areas.
//!
//! **Lookup** ignores case. The full text is first matched exactly against every
//! `<Area>.<Command>` name. Otherwise it is split at its first `.`: the subject area is
//! matched exactly, else by a unique prefix among the visible areas (two candidates: no
//! match); within that area the command is matched by a unique prefix (two candidates: no
//! match). So `scripts.waituntilr` finds `Scripts.WaitUntilRunning` and `Scripts.Wait`
//! finds nothing.
//!
//! **Arguments** are separated by white space; a double-quoted argument may contain spaces.
//! A program path is used as given when absolute and otherwise resolved against the
//! configured test-data folder; it names the entry file.
//!
//! **Results** are the exact words `OK`, `SCRIPT ERROR`, `Stopped`, `Failed`,
//! `All stopped`, `Running` and `Done`; failures (a missing argument, an unknown program, a
//! timeout) are errors with a message in our own words.
//!
//! **`APIDebug.loadScript <path> [/run]`** succeeds with an empty output. It fails, in
//! this order, without a path, with an empty path, when the path does not exist, when no
//! `.manifest` sits beside the entry file, when the manifest is not JSON or has no `type`
//! key, when registration fails (reported only when exactly one positional argument was
//! given; otherwise the command goes on) and, with `/run`, when the program already runs.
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
use std::time::{Duration, Instant};

use serde_json::Value;

use crate::context::RunStopContext;
use crate::enums::ScriptKind;
use crate::manager::ScriptManager;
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
    /// Every command with its subject area and name.
    pub const ALL: [(Self, &'static str, &'static str); 12] = [
        (Self::Run, "Scripts", "Run"),
        (Self::Stop, "Scripts", "Stop"),
        (Self::StopAll, "Scripts", "StopAll"),
        (Self::WaitUntilRunning, "Scripts", "WaitUntilRunning"),
        (Self::WaitUntilStopped, "Scripts", "WaitUntilStopped"),
        (Self::EventHandlers, "APIDebug", "EventHandlers"),
        (
            Self::ReleaseEventHandlers,
            "APIDebug",
            "ReleaseEventHandlers",
        ),
        (Self::LoadScript, "APIDebug", "loadScript"),
        (Self::StopScript, "APIDebug", "stopScript"),
        (Self::Objects, "APIDebug", "Objects"),
        (Self::RecordType, "APIDebug", "RecordType"),
        (Self::Dump, "APIData", "Dump"),
    ];

    /// The full command name, `<Area>.<Command>`.
    #[must_use]
    pub fn full_name(self) -> String {
        Self::ALL
            .iter()
            .find(|(command, _, _)| *command == self)
            .map(|(_, area, name)| format!("{area}.{name}"))
            .unwrap_or_default()
    }
}

/// A command table entry for lookup: subject area, command name, and whether the area is
/// hidden from prefix matching.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CommandName<'a> {
    /// The subject area.
    pub area: &'a str,
    /// The command name.
    pub name: &'a str,
    /// Whether the area is hidden (it still matches by its exact name).
    pub hidden_area: bool,
}

/// Looks a command up by the rules in the module documentation; returns its index in
/// `table`.
#[must_use]
pub fn lookup(text: &str, table: &[CommandName<'_>]) -> Option<usize> {
    let wanted = text.to_lowercase();
    if let Some(index) = table
        .iter()
        .position(|entry| format!("{}.{}", entry.area, entry.name).to_lowercase() == wanted)
    {
        return Some(index);
    }
    let (area_part, command_part) = wanted.split_once('.')?;
    let mut areas: Vec<&str> = Vec::new();
    for entry in table {
        if !areas.contains(&entry.area) {
            areas.push(entry.area);
        }
    }
    let area = match areas.iter().find(|area| area.to_lowercase() == area_part) {
        Some(area) => *area,
        None => {
            let visible = |area: &&str| {
                table
                    .iter()
                    .any(|entry| entry.area == *area && !entry.hidden_area)
            };
            let mut hits = areas
                .iter()
                .filter(|area| visible(area) && area.to_lowercase().starts_with(area_part));
            let first = hits.next()?;
            if hits.next().is_some() {
                return None;
            }
            *first
        }
    };
    let mut hits = table.iter().enumerate().filter(|(_, entry)| {
        entry.area == area && entry.name.to_lowercase().starts_with(command_part)
    });
    let (index, _) = hits.next()?;
    if hits.next().is_some() {
        return None;
    }
    Some(index)
}

/// Splits command arguments at white space, keeping double-quoted runs together.
#[must_use]
pub fn split_arguments(text: &str) -> Vec<String> {
    let mut arguments = Vec::new();
    let mut current = String::new();
    let mut quoted = false;
    let mut started = false;
    for character in text.chars() {
        match character {
            '"' => {
                quoted = !quoted;
                started = true;
            }
            c if c.is_whitespace() && !quoted => {
                if started {
                    arguments.push(std::mem::take(&mut current));
                    started = false;
                }
            }
            c => {
                current.push(c);
                started = true;
            }
        }
    }
    if started {
        arguments.push(current);
    }
    arguments
}

/// The result of a text command: its output, or an error message.
pub type CommandResult = Result<String, String>;

/// Runs text commands against a manager.
#[derive(Debug)]
pub struct TextCommands<'a> {
    manager: &'a mut ScriptManager,
    poll_interval: Duration,
}

impl<'a> TextCommands<'a> {
    /// Commands over `manager`, polling every 100 ms while waiting.
    pub fn new(manager: &'a mut ScriptManager) -> Self {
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
            EntryPath::new(self.manager.paths().test_data.join(path))
        }
    }

    fn known_program(&self, arguments: &[String]) -> Result<EntryPath, String> {
        let argument = arguments
            .first()
            .ok_or_else(|| "a program path is needed".to_owned())?;
        let entry = self.resolve(argument);
        if self.manager.record(&entry).is_none() {
            return Err(format!("no program is known at {entry}"));
        }
        Ok(entry)
    }

    /// Runs one command line: the command name, then its arguments. An unknown command is
    /// an error.
    pub fn execute(&mut self, line: &str) -> CommandResult {
        let line = line.trim();
        let (name, rest) = line.split_once(char::is_whitespace).unwrap_or((line, ""));
        let table: Vec<CommandName<'_>> = TextCommand::ALL
            .iter()
            .map(|(_, area, name)| CommandName {
                area,
                name,
                hidden_area: false,
            })
            .collect();
        let index = lookup(name, &table).ok_or_else(|| format!("{name} is not a command"))?;
        let command = TextCommand::ALL[index].0;
        self.run(command, &split_arguments(rest))
    }

    /// Runs one command with its arguments.
    pub fn run(&mut self, command: TextCommand, arguments: &[String]) -> CommandResult {
        match command {
            TextCommand::Run => {
                let entry = self.known_program(arguments)?;
                self.manager.set_context(RunStopContext::api_run());
                Ok(if self.manager.run_script(&entry) {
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
                self.manager.set_context(RunStopContext::api_stop());
                Ok(if self.manager.stop_script(&entry) {
                    "Stopped".to_owned()
                } else {
                    "Failed".to_owned()
                })
            }
            TextCommand::StopAll => {
                if self.manager.fire_closing_down() {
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
            TextCommand::EventHandlers => Ok(event_handler_report(self.manager)),
            TextCommand::ReleaseEventHandlers => {
                let owner = arguments
                    .first()
                    .ok_or_else(|| "a program entry path is needed".to_owned())?;
                self.manager.hub().release_all_handlers(owner);
                Ok("Done".to_owned())
            }
            TextCommand::LoadScript => self.load_script(arguments),
            TextCommand::StopScript => self.stop_script(arguments),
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

    /// The positional arguments (those that are not a `/` switch) and whether `switch`
    /// was given (compared ignoring case).
    fn positional_and_switch<'s>(arguments: &'s [String], switch: &str) -> (Vec<&'s str>, bool) {
        let mut positional = Vec::new();
        let mut on = false;
        for argument in arguments {
            if argument.eq_ignore_ascii_case(switch) {
                on = true;
            } else {
                positional.push(argument.as_str());
            }
        }
        (positional, on)
    }

    /// The first three checks of `loadScript` and `stopScript`: the path is given, not
    /// empty, and exists on disk once resolved.
    fn existing_path(&self, positional: &[&str]) -> Result<EntryPath, String> {
        let argument = positional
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

    fn load_script(&mut self, arguments: &[String]) -> CommandResult {
        let (positional, run) = Self::positional_and_switch(arguments, "/run");
        let entry = self.existing_path(&positional)?;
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
        if self.manager.load_script(entry.path(), kind).is_err() && positional.len() == 1 {
            return Err(format!("{entry} could not be added"));
        }
        if run {
            if self.manager.is_running(&entry) {
                return Err(format!("{entry} could not be run"));
            }
            self.manager.set_context(RunStopContext::api_run());
            self.manager.queue_run(entry);
        }
        Ok(String::new())
    }

    fn stop_script(&mut self, arguments: &[String]) -> CommandResult {
        let (positional, unload) = Self::positional_and_switch(arguments, "/unload");
        let entry = self.existing_path(&positional)?;
        self.manager.set_context(RunStopContext::api_stop());
        if !self.manager.stop_script(&entry) {
            return Err(format!("{entry} could not be stopped"));
        }
        if unload && self.manager.unload_script(&entry).is_err() {
            return Err(format!("{entry} could not be unloaded"));
        }
        Ok(String::new())
    }

    fn wait(&mut self, entry: &EntryPath, want_running: bool, seconds: u64) -> CommandResult {
        // A timeout too large for the clock waits without a deadline instead of overflowing.
        let deadline = Instant::now().checked_add(Duration::from_secs(seconds));
        loop {
            if self.manager.is_running(entry) == want_running {
                return Ok(if want_running { "Running" } else { "Stopped" }.to_owned());
            }
            if deadline.is_some_and(|deadline| Instant::now() >= deadline) {
                return Err(if want_running {
                    format!("the program was still not running after {seconds} seconds")
                } else {
                    format!("the program was still running after {seconds} seconds")
                });
            }
            self.manager.process_idle();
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

    fn table() -> Vec<CommandName<'static>> {
        vec![
            CommandName {
                area: "Scripts",
                name: "Run",
                hidden_area: false,
            },
            CommandName {
                area: "Scripts",
                name: "Stop",
                hidden_area: false,
            },
            CommandName {
                area: "Scripts",
                name: "StopAll",
                hidden_area: false,
            },
            CommandName {
                area: "Python",
                name: "RunScript",
                hidden_area: false,
            },
            CommandName {
                area: "Sketch",
                name: "Show",
                hidden_area: false,
            },
            CommandName {
                area: "Secret",
                name: "Do",
                hidden_area: true,
            },
        ]
    }

    #[test]
    fn lookup_rules() {
        let table = table();
        assert_eq!(lookup("scripts.stop", &table), Some(1));
        assert_eq!(lookup("SCRIPTS.STOPALL", &table), Some(2));
        // `Stop` is a prefix of `StopAll`, so only the exact full name finds it.
        assert_eq!(lookup("Scripts.Sto", &table), None);
        assert_eq!(lookup("Python.Run", &table), Some(3));
        assert_eq!(lookup("py.r", &table), Some(3));
        assert_eq!(lookup("Scr.Run", &table), Some(0));
        // Two areas start with `S`.
        assert_eq!(lookup("S.Run", &table), None);
        // A hidden area matches only by its exact name.
        assert_eq!(lookup("Sec.Do", &table), None);
        assert_eq!(lookup("secret.d", &table), Some(5));
        assert_eq!(lookup("Scripts", &table), None);
        assert_eq!(lookup("Scripts.Nope", &table), None);
    }

    #[test]
    fn arguments_split_and_quote() {
        assert_eq!(
            split_arguments(r#"  "/a b/c.py"  5 x"#),
            ["/a b/c.py", "5", "x"]
        );
        assert_eq!(split_arguments(r#""""#), [""]);
        assert!(split_arguments("   ").is_empty());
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
        let mut commands = TextCommands::new(&mut fixture.manager);
        assert_eq!(
            commands.execute(&format!("Scripts.Run \"{addin}\"")),
            Ok("OK".to_owned())
        );
        assert_eq!(
            commands.execute(&format!("scripts.run {broken}")),
            Ok("SCRIPT ERROR".to_owned())
        );
        assert!(commands.execute("Scripts.Run").is_err());
        let unknown = commands.execute("Scripts.Run /nowhere/X/X.py").unwrap_err();
        assert!(unknown.contains("/nowhere/X/X.py"));
        assert_eq!(
            commands.execute(&format!("Scripts.Stop {addin}")),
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
        let mut commands = TextCommands::new(&mut fixture.manager);
        assert_eq!(
            commands.execute(&format!("Scripts.Stop {stubborn}")),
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
        let mut commands = TextCommands::new(&mut fixture.manager);
        assert_eq!(
            commands.execute("Scripts.Run Rel/Rel.py"),
            Ok("OK".to_owned())
        );
        assert_eq!(test_data_root(commands.manager), root);
        assert!(commands.manager.is_running(&entry));
    }

    #[test]
    fn waits_pump_idle_work_and_time_out() {
        let mut fixture = Fixture::new();
        let addin = fixture.add_program("Panel", "addin", Script::default());
        fixture.manager.queue_run(addin.clone());
        let mut commands =
            TextCommands::new(&mut fixture.manager).with_poll_interval(Duration::from_millis(1));
        assert_eq!(
            commands.execute(&format!("Scripts.WaitUntilRunning {addin} 5")),
            Ok("Running".to_owned())
        );
        let timeout = commands
            .execute(&format!("Scripts.WaitUntilStopped {addin} 0"))
            .unwrap_err();
        assert!(timeout.contains('0'));
        commands
            .manager
            .runtime(&addin)
            .unwrap()
            .request_terminate();
        assert_eq!(
            commands.execute(&format!("Scripts.WaitUntilStopped {addin}")),
            Ok("Stopped".to_owned())
        );
        assert!(
            commands
                .execute(&format!("Scripts.WaitUntilRunning {addin} x"))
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
        let mut fixture = Fixture::new();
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
        let mut commands = TextCommands::new(&mut fixture.manager);
        let listing = commands.execute("APIDebug.EventHandlers").unwrap();
        assert_eq!(
            listing,
            "3 EventHandlers:\n\ntick\n\t/p/A/A.py\n\tnull\n\ntock\n\t/p/B/B.py\n\n"
        );
        // The argument does not filter.
        assert_eq!(
            commands.execute("APIDebug.EventHandlers /p/B/B.py"),
            Ok(listing)
        );
        drop(unused);
        drop(anonymous);
        commands
            .execute("APIDebug.ReleaseEventHandlers /p/B/B.py")
            .unwrap();
        assert!(commands.execute("APIDebug.ReleaseEventHandlers").is_err());
        assert_eq!(
            commands.execute("APIDebug.ReleaseEventHandlers /p/A/A.py"),
            Ok("Done".to_owned())
        );
        assert_eq!(
            commands.execute("APIDebug.EventHandlers"),
            Ok("None".to_owned())
        );
        assert_eq!(TextCommand::StopAll.full_name(), "Scripts.StopAll");
    }

    fn store(fixture: &Fixture) -> Option<String> {
        std::fs::read_to_string(crate::store::store_path(fixture.manager.paths())).ok()
    }

    #[test]
    fn load_script_registers_linked_and_queues_the_run() {
        let mut fixture = Fixture::new();
        let elsewhere = fixture.dir.path().join("elsewhere");
        let entry = fixture.write_program(
            &elsewhere,
            "Loose",
            r#"{"product": "Fusion", "type": "addin"}"#,
            Script::default(),
        );
        let before = store(&fixture);
        let mut commands = TextCommands::new(&mut fixture.manager);
        assert_eq!(
            commands.execute(&format!("APIDebug.loadScript \"{entry}\" /run")),
            Ok(String::new())
        );
        // Queued, not yet running; running again is refused once it runs.
        assert!(!commands.manager.is_running(&entry));
        commands.manager.process_idle();
        assert!(commands.manager.is_running(&entry));
        assert_eq!(
            commands.execute(&format!("apidebug.loadscript {entry} /RUN")),
            Err(format!("{entry} could not be run"))
        );
        // Registering the same path again without /run succeeds.
        assert_eq!(
            commands.execute(&format!("APIDebug.loadScript {entry}")),
            Ok(String::new())
        );
        let record = commands.manager.record(&entry).unwrap();
        assert_eq!(record.location, LocationType::LINKED);
        assert_eq!(record.kind(), ScriptKind::AddIn);
        assert!(entry.folder().join(".vscode/launch.json").is_file());
        // Stop, then unload; a second unload fails while the stop still succeeds.
        assert_eq!(
            commands.execute(&format!("APIDebug.stopScript {entry} /unload")),
            Ok(String::new())
        );
        assert!(!commands.manager.is_running(&entry));
        assert!(commands.manager.record(&entry).is_none());
        assert_eq!(
            commands.execute(&format!("APIDebug.stopScript {entry} /unload")),
            Err(format!("{entry} could not be unloaded"))
        );
        assert_eq!(
            commands.execute(&format!("APIDebug.stopScript {entry}")),
            Ok(String::new())
        );
        assert!(commands.manager.unloaded().contains(&entry));
        // Neither command rewrites the per-user list.
        assert_eq!(store(&fixture), before);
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
        let mut commands = TextCommands::new(&mut fixture.manager);
        let load = |commands: &mut TextCommands<'_>, rest: &str| {
            commands.execute(&format!("APIDebug.loadScript {rest}"))
        };
        assert_eq!(
            load(&mut commands, ""),
            Err("a program path is needed".to_owned())
        );
        assert_eq!(
            load(&mut commands, "\"\""),
            Err("the program path is not valid".to_owned())
        );
        assert!(
            load(&mut commands, &missing.to_string_lossy())
                .unwrap_err()
                .ends_with("does not exist")
        );
        assert!(
            load(&mut commands, &bare.to_string_lossy())
                .unwrap_err()
                .starts_with("no manifest exists")
        );
        assert!(
            load(&mut commands, untyped.as_str())
                .unwrap_err()
                .ends_with("names no type")
        );
        // `Script` is a script to the command but an add-in to the manifest's own kind.
        assert_eq!(
            load(&mut commands, wrong_case.as_str()),
            Err(format!("{wrong_case} could not be added"))
        );
        // With a second positional argument the failure is not reported.
        assert_eq!(
            load(&mut commands, &format!("{wrong_case} extra")),
            Ok(String::new())
        );
        assert!(commands.manager.record(&wrong_case).is_none());
        // A known program of another kind fails; one of the same kind becomes linked.
        std::fs::write(
            sample.folder().join("Sample.manifest"),
            r#"{"product": "Fusion", "type": "script"}"#,
        )
        .unwrap();
        assert_eq!(
            load(&mut commands, sample.as_str()),
            Err(format!("{sample} could not be added"))
        );
        std::fs::write(
            sample.folder().join("Sample.manifest"),
            r#"{"product": "Fusion", "type": "addin"}"#,
        )
        .unwrap();
        assert_eq!(
            commands.manager.record(&sample).unwrap().location,
            LocationType::USER
        );
        assert_eq!(load(&mut commands, sample.as_str()), Ok(String::new()));
        assert_eq!(
            commands.manager.record(&sample).unwrap().location,
            LocationType::LINKED
        );
        // stopScript makes the same first checks.
        assert_eq!(
            commands.execute("APIDebug.stopScript"),
            Err("a program path is needed".to_owned())
        );
        assert!(
            commands
                .execute(&format!("APIDebug.stopScript {}", missing.display()))
                .unwrap_err()
                .ends_with("does not exist")
        );
    }

    #[test]
    fn objects_record_type_and_dump() {
        let mut fixture = Fixture::new();
        let mut commands = TextCommands::new(&mut fixture.manager);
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
        let table: Vec<CommandName<'_>> = TextCommand::ALL
            .iter()
            .map(|(_, area, name)| CommandName {
                area,
                name,
                hidden_area: false,
            })
            .collect();
        // Two areas start with `apid`, so only an exact area name or a longer prefix
        // finds a command; within APIDebug `o` is unique but `r` is not.
        assert_eq!(lookup("apid.dump", &table), None);
        assert_eq!(lookup("apidata.dump", &table), Some(11));
        assert_eq!(lookup("apidebug.o", &table), Some(9));
        assert_eq!(lookup("apidebug.r", &table), None);
    }
}
