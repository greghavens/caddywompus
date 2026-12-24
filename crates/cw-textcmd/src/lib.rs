//! The text-command processor.
//!
//! A text command is a named action typed as `<Group>.<Command>` followed by its arguments:
//! into the Text Commands palette, through `Application.executeTextCommand`, or with
//! `--execute` on the command line. Every part of the product registers its own commands in
//! one [`TextCommandProcessor`].
//!
//! **Registration.** A command has a group, a name, a help text, a parameter format and four
//! switches: *exported* (callable from outside the palette), *scriptable*, its MCP type
//! (non-zero exposes it to the MCP interface) and *raw* (it takes the rest of the line as
//! one parameter). Commands are kept under their lower-cased full name `<group>.<name>`;
//! the first registration of a name wins and later ones are ignored. Subject areas are
//! registered separately, with a *hidden* switch; a command joins the area whose name equals
//! its group, and a command whose group has no area is reachable by its full name only.
//!
//! **Lookup** ([`TextCommandProcessor::find`]) ignores case. The exact full name is tried
//! first (a command that reports itself unavailable is not found). With partial matching,
//! a name of exactly two `.`-separated parts finds its area by exact name, else by a unique
//! prefix among the visible areas, and then the one available command of that area whose
//! name starts with the second part; two candidates at either step mean no match.
//!
//! **Execution** ([`TextCommandProcessor::execute`]), in order:
//!
//! 1. An empty line fails at once.
//! 2. The line goes to the observers (log, transcript recording) and is tokenized
//!    ([`tokenizer`]).
//! 3. No command token is result code 2. More than one is allowed only when the first
//!    command starts with one of the test-runner prefixes ([`MULTI_COMMAND_PREFIXES`]).
//! 4. One trailing `.` is dropped from the command name.
//! 5. `?` prints the basic help; `ls <text>` lists the commands whose full name contains the
//!    text (no text fails).
//! 6. The command is looked up with partial matching. A call from outside the palette may
//!    not run a command that is not exported.
//! 7. Not found: a subject-area name (exact or unique prefix) prints the area's help (`/brief`
//!    gives the names only); with `/?` the commands starting with the typed text are listed;
//!    otherwise the result is "no such command".
//! 8. Found with `/?`: the command's help text, without running it.
//! 9. Found: the parameters are checked against the format ([`format`]), the command runs,
//!    and with timing on the elapsed seconds are put before the result text.
//! 10. With an output file the result text replaces the file's content; a file that cannot
//!     be written turns the result into a failure, success adds a line naming the file.
//!
//! The processor also completes names ([`TextCommandProcessor::complete`], hidden areas
//! skipped) and keeps the history of the lines run from the palette.

pub mod format;
pub mod tokenizer;

use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::fmt;
use std::rc::Rc;
use std::time::Instant;

pub use tokenizer::{Token, TokenKind, Tokens};

/// The first command names that allow further commands on the same line (test runners).
pub const MULTI_COMMAND_PREFIXES: [&str; 5] = [
    "Diagnostics.RunTests",
    "NTest.RunTests",
    "Smoke.",
    "NTestAutomation.RunProject",
    "NTestAutomation.ExportTestNTP",
];

/// The number of lines the history keeps.
pub const HISTORY_LIMIT: usize = 500;

/// The result code of a text command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResultCode {
    /// The command succeeded.
    Success = 0,
    /// The command failed.
    Failure = 1,
    /// The line had no command, or an invalid one.
    NoCommand = 2,
}

/// The result of a text command: its code and its text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CommandResult {
    /// The code.
    pub code: ResultCode,
    /// The text: the output on success, the message on failure.
    pub text: String,
}

impl CommandResult {
    /// A success with output `text`.
    #[must_use]
    pub fn ok(text: impl Into<String>) -> Self {
        Self {
            code: ResultCode::Success,
            text: text.into(),
        }
    }

    /// A failure with message `text`.
    #[must_use]
    pub fn failed(text: impl Into<String>) -> Self {
        Self {
            code: ResultCode::Failure,
            text: text.into(),
        }
    }

    /// A missing or invalid command with message `text`.
    #[must_use]
    pub fn no_command(text: impl Into<String>) -> Self {
        Self {
            code: ResultCode::NoCommand,
            text: text.into(),
        }
    }

    /// Whether the command succeeded.
    #[must_use]
    pub fn is_ok(&self) -> bool {
        self.code == ResultCode::Success
    }
}

impl From<Result<String, String>> for CommandResult {
    fn from(result: Result<String, String>) -> Self {
        match result {
            Ok(text) => Self::ok(text),
            Err(text) => Self::failed(text),
        }
    }
}

/// Where a line comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Origin {
    /// Typed into the Text Commands palette.
    Palette,
    /// From a script, an add-in, the command line or another caller outside the palette.
    External,
}

/// How a command is exposed to the MCP interface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum McpType {
    /// Not exposed.
    #[default]
    None = 0,
    /// An MCP tool.
    Tool = 1,
    /// An MCP resource.
    Resource = 2,
}

/// The description of a text command.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CommandSpec {
    /// The group (subject-area name).
    pub group: String,
    /// The command name.
    pub name: String,
    /// The help text.
    pub help: String,
    /// The parameter format: empty (no check), a JSON object (checked elsewhere) or `%`
    /// separated type names (see [`format`]).
    pub format: String,
    /// Whether the command can be run from outside the palette.
    pub exported: bool,
    /// Whether the command can be recorded and replayed by scripts.
    pub scriptable: bool,
    /// The MCP exposure.
    pub mcp: McpType,
    /// Whether the command takes the rest of the line as one raw parameter.
    pub raw: bool,
}

impl CommandSpec {
    /// An exported, scriptable command with no format, not exposed to MCP, not raw.
    #[must_use]
    pub fn new(group: &str, name: &str, help: &str) -> Self {
        Self {
            group: group.to_owned(),
            name: name.to_owned(),
            help: help.to_owned(),
            format: String::new(),
            exported: true,
            scriptable: true,
            mcp: McpType::None,
            raw: false,
        }
    }

    /// Sets the parameter format.
    #[must_use]
    pub fn format(mut self, format: &str) -> Self {
        self.format = format.to_owned();
        self
    }

    /// Sets the exported and scriptable switches.
    #[must_use]
    pub const fn access(mut self, exported: bool, scriptable: bool) -> Self {
        self.exported = exported;
        self.scriptable = scriptable;
        self
    }

    /// Sets the MCP exposure.
    #[must_use]
    pub const fn mcp(mut self, mcp: McpType) -> Self {
        self.mcp = mcp;
        self
    }

    /// Makes the command take its parameter raw.
    #[must_use]
    pub const fn raw(mut self) -> Self {
        self.raw = true;
        self
    }

    /// The full name, `<group>.<name>`.
    #[must_use]
    pub fn full_name(&self) -> String {
        format!("{}.{}", self.group, self.name)
    }
}

/// What a command receives when it runs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Parameters {
    /// The command's own full name.
    pub command: String,
    /// The tokens of the line (the first command token replaced by the full name).
    pub tokens: Tokens,
    /// Where the line came from.
    pub origin: Origin,
}

impl Parameters {
    /// The number of parameters (positional and of flags).
    #[must_use]
    pub fn count(&self) -> usize {
        self.tokens.parameters().len()
    }

    /// Parameter `index`, counting positional and flag parameters in order.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<&str> {
        self.tokens.parameters().get(index).copied()
    }

    /// All parameters in order.
    #[must_use]
    pub fn all(&self) -> Vec<&str> {
        self.tokens.parameters()
    }

    /// Whether the line has the flag `name` (any case).
    #[must_use]
    pub fn has_flag(&self, name: &str) -> bool {
        self.tokens.has_flag(name)
    }

    /// The parameters of the flag `name`.
    #[must_use]
    pub fn flag_parameters(&self, name: &str) -> Vec<&str> {
        self.tokens.flag_parameters(name)
    }

    /// The parameters and flags in order of appearance, each flag written `/name`, for
    /// commands that read their switches as words.
    #[must_use]
    pub fn words(&self) -> Vec<String> {
        self.tokens
            .tokens
            .iter()
            .filter_map(|token| match token.kind {
                TokenKind::Parameter => Some(token.text.clone()),
                TokenKind::Flag => Some(format!("/{}", token.text)),
                TokenKind::Command | TokenKind::OutputFile => None,
            })
            .collect()
    }
}

/// Runs a command.
pub type Handler = Rc<dyn Fn(&Parameters) -> CommandResult>;
/// Says whether a command is available in the current context.
pub type Availability = Rc<dyn Fn() -> bool>;
/// Sees every line run.
pub type LineObserver = Rc<dyn Fn(&str, Origin)>;

struct Command {
    spec: CommandSpec,
    handler: Handler,
    available: Option<Availability>,
}

impl Command {
    fn is_available(&self) -> bool {
        self.available.as_ref().is_none_or(|available| available())
    }
}

/// A subject area.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SubjectArea {
    /// The name.
    pub name: String,
    /// Whether the area is left out of prefix matching, completion and the main help list.
    pub hidden: bool,
    /// The area's description.
    pub help: String,
}

/// What [`TextCommandProcessor::find`] returns.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CommandInfo {
    /// The command's description.
    pub spec: CommandSpec,
}

#[derive(Default)]
struct State {
    commands: BTreeMap<String, Rc<Command>>,
    areas: BTreeMap<String, SubjectArea>,
    history: Vec<String>,
    observers: Vec<LineObserver>,
}

/// The text-command processor. It is shared (`Rc`) and may be re-entered: a command can run
/// further text commands, as scripts started by `Scripts.Run` do.
#[derive(Default)]
pub struct TextCommandProcessor {
    state: RefCell<State>,
    display_timing: Cell<bool>,
    running: Cell<usize>,
}

impl fmt::Debug for TextCommandProcessor {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let state = self.state.borrow();
        f.debug_struct("TextCommandProcessor")
            .field("commands", &state.commands.len())
            .field("areas", &state.areas.len())
            .finish_non_exhaustive()
    }
}

impl TextCommandProcessor {
    /// An empty processor.
    #[must_use]
    pub fn new() -> Rc<Self> {
        Rc::new(Self::default())
    }

    /// Registers a command; `false` when a command of that full name already exists (the
    /// first registration stays).
    pub fn register(&self, spec: CommandSpec, handler: Handler) -> bool {
        self.register_with_availability(spec, handler, None)
    }

    /// Registers a command whose availability depends on the context.
    pub fn register_with_availability(
        &self,
        spec: CommandSpec,
        handler: Handler,
        available: Option<Availability>,
    ) -> bool {
        let key = spec.full_name().to_lowercase();
        let mut state = self.state.borrow_mut();
        if state.commands.contains_key(&key) {
            return false;
        }
        state.commands.insert(
            key,
            Rc::new(Command {
                spec,
                handler,
                available,
            }),
        );
        true
    }

    /// Registers a subject area; an existing area of that name stays.
    pub fn register_area(&self, name: &str, hidden: bool, help: &str) {
        self.state
            .borrow_mut()
            .areas
            .entry(name.to_lowercase())
            .or_insert_with(|| SubjectArea {
                name: name.to_owned(),
                hidden,
                help: help.to_owned(),
            });
    }

    /// Adds an observer that sees every line before it runs.
    pub fn observe(&self, observer: LineObserver) {
        self.state.borrow_mut().observers.push(observer);
    }

    /// Turns the display of each command's elapsed time on or off.
    pub fn set_display_timing(&self, on: bool) {
        self.display_timing.set(on);
    }

    /// Whether a command is running.
    #[must_use]
    pub fn is_running(&self) -> bool {
        self.running.get() > 0
    }

    /// The registered commands' descriptions, ordered by lower-cased full name.
    #[must_use]
    pub fn commands(&self) -> Vec<CommandSpec> {
        self.state
            .borrow()
            .commands
            .values()
            .map(|c| c.spec.clone())
            .collect()
    }

    /// The registered subject areas, ordered by lower-cased name.
    #[must_use]
    pub fn areas(&self) -> Vec<SubjectArea> {
        self.state.borrow().areas.values().cloned().collect()
    }

    /// The commands of area `area` (exact lower-cased name), ordered by name.
    fn area_commands(&self, area: &str) -> Vec<Rc<Command>> {
        let state = self.state.borrow();
        state
            .commands
            .values()
            .filter(|c| c.spec.group.to_lowercase() == area)
            .cloned()
            .collect()
    }

    /// The area named `text`: exact name first, then a unique prefix among the visible
    /// areas.
    fn find_area(&self, text: &str) -> Option<SubjectArea> {
        let wanted = text.to_lowercase();
        let state = self.state.borrow();
        if let Some(area) = state.areas.get(&wanted) {
            return Some(area.clone());
        }
        let mut hits = state
            .areas
            .iter()
            .filter(|(key, area)| !area.hidden && key.starts_with(&wanted));
        let (_, first) = hits.next()?;
        if hits.next().is_some() {
            return None;
        }
        Some(first.clone())
    }

    fn find_command(&self, name: &str, partial: bool) -> Option<Rc<Command>> {
        let wanted = name.to_lowercase();
        let exact = self.state.borrow().commands.get(&wanted).cloned();
        if let Some(command) = exact {
            return command.is_available().then_some(command);
        }
        if !partial {
            return None;
        }
        let parts: Vec<&str> = wanted.split('.').collect();
        let [area_part, command_part] = parts[..] else {
            return None;
        };
        let area = self.find_area(area_part)?;
        let area_key = area.name.to_lowercase();
        let mut hits = self
            .area_commands(&area_key)
            .into_iter()
            .filter(|c| c.spec.name.to_lowercase().starts_with(command_part) && c.is_available());
        let first = hits.next()?;
        if hits.next().is_some() {
            return None;
        }
        Some(first)
    }

    /// Looks a command up by the rules in the crate documentation.
    #[must_use]
    pub fn find(&self, name: &str, partial: bool) -> Option<CommandInfo> {
        self.find_command(name, partial).map(|c| CommandInfo {
            spec: c.spec.clone(),
        })
    }

    /// The names that complete `text`: area names (visible areas only) when `text` has no
    /// `.`, else the full names of the commands of that area that start with the rest.
    #[must_use]
    pub fn complete(&self, text: &str) -> Vec<String> {
        let wanted = text.to_lowercase();
        let state = self.state.borrow();
        match wanted.split_once('.') {
            None => state
                .areas
                .iter()
                .filter(|(key, area)| !area.hidden && key.starts_with(&wanted))
                .map(|(_, area)| area.name.clone())
                .collect(),
            Some((area_part, command_part)) => {
                let Some(area) = state.areas.get(area_part).filter(|a| !a.hidden) else {
                    return Vec::new();
                };
                let area_key = area.name.to_lowercase();
                state
                    .commands
                    .values()
                    .filter(|c| {
                        c.spec.group.to_lowercase() == area_key
                            && c.spec.name.to_lowercase().starts_with(command_part)
                    })
                    .map(|c| format!("{}.{}", area.name, c.spec.name))
                    .collect()
            }
        }
    }

    /// Adds a line to the history (consecutive repeats are kept once).
    pub fn append_to_history(&self, line: &str) {
        let mut state = self.state.borrow_mut();
        if state.history.last().map(String::as_str) == Some(line) {
            return;
        }
        state.history.push(line.to_owned());
        let excess = state.history.len().saturating_sub(HISTORY_LIMIT);
        state.history.drain(..excess);
    }

    /// The last `count` lines of the history, oldest first.
    #[must_use]
    pub fn recent_history(&self, count: usize) -> Vec<String> {
        let state = self.state.borrow();
        let start = state.history.len().saturating_sub(count);
        state.history[start..].to_vec()
    }

    /// Clears the history.
    pub fn clear_history(&self) {
        self.state.borrow_mut().history.clear();
    }

    /// The basic help: the visible areas, then the hidden ones marked, then the usage notes.
    #[must_use]
    pub fn basic_help(&self) -> String {
        let areas = self.areas();
        let mut text = String::from("Subject areas:\n");
        for area in areas.iter().filter(|a| !a.hidden) {
            text.push_str(&area_line(area));
        }
        for area in areas.iter().filter(|a| a.hidden) {
            text.push_str(&area_line(area));
        }
        text.push_str(
            "\nType <Area> to list an area's commands, <Area.Command> /? for a command's \
             help, ls <text> to search the command names. TAB completes a name. \
             > <file> writes the output to a file.",
        );
        text
    }

    /// The help of area `area`: one line per command with its help text; `brief` gives the
    /// names only.
    #[must_use]
    pub fn area_help(&self, area: &SubjectArea, brief: bool) -> String {
        let mut text = format!(
            "{}{}{}\n",
            area.name,
            if area.hidden { " (hidden)" } else { "" },
            if area.help.is_empty() {
                String::new()
            } else {
                format!(": {}", area.help)
            }
        );
        for command in self.area_commands(&area.name.to_lowercase()) {
            if brief {
                text.push_str(&format!("  {}\n", command.spec.full_name()));
            } else {
                text.push_str(&format!(
                    "  {}  {}\n",
                    command.spec.full_name(),
                    command.spec.help
                ));
            }
        }
        text
    }

    /// The full names of the commands that contain `text` (any case).
    #[must_use]
    pub fn search(&self, text: &str) -> Vec<String> {
        let wanted = text.to_lowercase();
        self.state
            .borrow()
            .commands
            .iter()
            .filter(|(key, _)| key.contains(&wanted))
            .map(|(_, c)| c.spec.full_name())
            .collect()
    }

    /// The full names of the commands that start with `text` (any case).
    fn starting_with(&self, text: &str) -> Vec<String> {
        let wanted = text.to_lowercase();
        self.state
            .borrow()
            .commands
            .iter()
            .filter(|(key, _)| key.starts_with(&wanted))
            .map(|(_, c)| c.spec.full_name())
            .collect()
    }

    /// Runs one line without the output redirection and history of the palette.
    pub fn execute_without_output(&self, line: &str, origin: Origin) -> CommandResult {
        self.run_line(line, origin, false)
    }

    /// Runs one line (see the crate documentation). Lines from the palette go into the
    /// history.
    pub fn execute(&self, line: &str, origin: Origin) -> CommandResult {
        if origin == Origin::Palette && !line.trim().is_empty() {
            self.append_to_history(line);
        }
        self.run_line(line, origin, true)
    }

    fn run_line(&self, line: &str, origin: Origin, redirect: bool) -> CommandResult {
        if line.trim().is_empty() {
            return CommandResult::failed("Empty command; type /? for help.");
        }
        let observers = self.state.borrow().observers.clone();
        for observer in observers {
            observer(line, origin);
        }
        let tokens = tokenizer::parse(line, &|word| {
            self.find_command(word, true)
                .is_some_and(|command| command.spec.raw)
        });
        let commands = tokens.commands();
        let Some(&typed) = commands.first() else {
            return CommandResult::no_command("The line has no command.");
        };
        if commands.len() > 1 {
            let lower = typed.to_lowercase();
            if !MULTI_COMMAND_PREFIXES
                .iter()
                .any(|prefix| lower.starts_with(&prefix.to_lowercase()))
            {
                return CommandResult::failed("Only one command can be run per line.");
            }
        }
        let name = typed.strip_suffix('.').unwrap_or(typed).to_owned();
        let help_wanted = tokens.has_flag("?");
        let result = self.dispatch(&name, &tokens, origin, help_wanted);
        if redirect {
            redirect_output(result, tokens.output_file())
        } else {
            result
        }
    }

    fn dispatch(
        &self,
        name: &str,
        tokens: &Tokens,
        origin: Origin,
        help_wanted: bool,
    ) -> CommandResult {
        if name == "?" {
            return CommandResult::ok(self.basic_help());
        }
        if name.eq_ignore_ascii_case("ls") {
            return match tokens.parameters().first() {
                Some(text) => CommandResult::ok(self.search(text).join("\n")),
                None => CommandResult::failed("ls needs the text to search for."),
            };
        }
        let Some(command) = self.find_command(name, true) else {
            if let Some(area) = self.find_area(name) {
                return CommandResult::ok(self.area_help(&area, tokens.has_flag("brief")));
            }
            if help_wanted {
                return CommandResult::ok(self.starting_with(name).join("\n"));
            }
            return CommandResult::failed(format!("{name} is not a command."));
        };
        if origin == Origin::External && !command.spec.exported {
            return CommandResult::failed(format!(
                "{} cannot be run from outside the Text Commands palette.",
                command.spec.full_name()
            ));
        }
        if help_wanted {
            return CommandResult::ok(command.spec.help.clone());
        }
        let mut tokens = tokens.clone();
        if let Some(first) = tokens
            .tokens
            .iter_mut()
            .find(|t| t.kind == TokenKind::Command)
        {
            first.text = command.spec.full_name();
        }
        let parameters = Parameters {
            command: command.spec.full_name(),
            tokens,
            origin,
        };
        if let Err(message) = format::validate(&command.spec.format, &parameters.all()) {
            return CommandResult::failed(message);
        }
        self.running.set(self.running.get() + 1);
        let started = Instant::now();
        let mut result = (command.handler)(&parameters);
        self.running.set(self.running.get() - 1);
        if self.display_timing.get() {
            result.text = format!("{:.3} s\n{}", started.elapsed().as_secs_f64(), result.text);
        }
        result
    }
}

fn area_line(area: &SubjectArea) -> String {
    format!(
        "  {}{}\n",
        area.name,
        if area.hidden { " (hidden)" } else { "" }
    )
}

fn redirect_output(result: CommandResult, file: Option<&str>) -> CommandResult {
    let Some(file) = file else {
        return result;
    };
    if result.text.is_empty() {
        return result;
    }
    match std::fs::write(file, &result.text) {
        Ok(()) => CommandResult {
            code: result.code,
            text: format!("{}\nThe output was written to {file}.", result.text),
        },
        Err(error) => CommandResult::failed(format!("Cannot write the output to {file}: {error}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn echo() -> Handler {
        Rc::new(|p: &Parameters| CommandResult::ok(format!("{}|{}", p.command, p.all().join(","))))
    }

    fn processor() -> Rc<TextCommandProcessor> {
        let p = TextCommandProcessor::new();
        p.register_area("Scripts", false, "Running programs");
        p.register_area("Secret", true, "");
        p.register(CommandSpec::new("Scripts", "Run", "run it"), echo());
        p.register(CommandSpec::new("Scripts", "Stop", "stop it"), echo());
        p.register(CommandSpec::new("Scripts", "StopAll", "stop all"), echo());
        p.register(CommandSpec::new("Secret", "Thing", "hidden"), echo());
        p.register(
            CommandSpec::new("Loose", "Cmd", "no area").access(false, false),
            echo(),
        );
        p
    }

    #[test]
    fn first_registration_wins() {
        let p = processor();
        assert!(!p.register(CommandSpec::new("scripts", "run", "again"), echo()));
        assert_eq!(p.find("SCRIPTS.RUN", false).unwrap().spec.help, "run it");
    }

    #[test]
    fn lookup_exact_then_unique_prefixes() {
        let p = processor();
        assert!(p.find("scripts.stopall", false).is_some());
        assert_eq!(
            p.find("scr.stopa", true).unwrap().spec.name,
            "StopAll".to_owned()
        );
        // `Stop` is exact; `Sto` is ambiguous.
        assert_eq!(p.find("Scripts.Stop", true).unwrap().spec.name, "Stop");
        assert!(p.find("Scripts.Sto", true).is_none());
        // Hidden areas match by exact name only.
        assert!(p.find("Secret.Th", true).is_some());
        assert!(p.find("Secr.Th", true).is_none());
        // A command whose group has no area is reachable by its full name only.
        assert!(p.find("Loose.Cmd", true).is_some());
        assert!(p.find("Loose.C", true).is_none());
    }

    #[test]
    fn unavailable_commands_are_not_found() {
        let p = TextCommandProcessor::new();
        p.register_area("A", false, "");
        p.register_with_availability(
            CommandSpec::new("A", "B", ""),
            echo(),
            Some(Rc::new(|| false)),
        );
        assert!(p.find("A.B", true).is_none());
    }

    #[test]
    fn execution_paths() {
        let p = processor();
        assert_eq!(p.execute("", Origin::Palette).code, ResultCode::Failure);
        assert_eq!(
            p.execute("Scripts.Run a b", Origin::Palette).text,
            "Scripts.Run|a,b"
        );
        assert_eq!(
            p.execute("scripts.run. x", Origin::Palette).text,
            "Scripts.Run|x"
        );
        assert!(
            p.execute("Scripts", Origin::Palette)
                .text
                .contains("Scripts.StopAll")
        );
        assert!(p.execute("Scripts.Run /?", Origin::Palette).text == "run it");
        assert_eq!(
            p.execute("Scripts.S /?", Origin::Palette).text,
            "Scripts.Stop\nScripts.StopAll"
        );
        assert_eq!(
            p.execute("No.Such", Origin::Palette).code,
            ResultCode::Failure
        );
        assert_eq!(
            p.execute("ls stop", Origin::Palette).text,
            "Scripts.Stop\nScripts.StopAll"
        );
        assert_eq!(p.execute("ls", Origin::Palette).code, ResultCode::Failure);
        assert!(
            p.execute("?", Origin::Palette)
                .text
                .contains("Secret (hidden)")
        );
        assert_eq!(
            p.execute("Scripts.Run -Scripts.Stop", Origin::Palette).code,
            ResultCode::Failure
        );
        // Not exported: refused from outside the palette.
        assert!(p.execute("Loose.Cmd", Origin::Palette).is_ok());
        assert_eq!(
            p.execute("Loose.Cmd", Origin::External).code,
            ResultCode::Failure
        );
        assert_eq!(
            p.recent_history(2),
            ["Scripts.Run -Scripts.Stop", "Loose.Cmd"]
        );
    }

    #[test]
    fn output_redirection_replaces_the_file() {
        let p = processor();
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("out.txt");
        std::fs::write(&file, "old content that is longer").unwrap();
        let line = format!("Scripts.Run a > {}", file.display());
        let result = p.execute(&line, Origin::Palette);
        assert!(result.is_ok());
        assert!(result.text.contains("out.txt"));
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "Scripts.Run|a");
        let bad = format!("Scripts.Run a > {}", dir.path().join("no/such/f").display());
        assert_eq!(p.execute(&bad, Origin::Palette).code, ResultCode::Failure);
    }

    #[test]
    fn reentrant_commands() {
        let p = processor();
        let weak = Rc::downgrade(&p);
        p.register(
            CommandSpec::new("Scripts", "Nested", ""),
            Rc::new(move |_| {
                let p = weak.upgrade().unwrap();
                assert!(p.is_running());
                p.execute("Scripts.Run inner", Origin::External)
            }),
        );
        assert_eq!(
            p.execute("Scripts.Nested", Origin::Palette).text,
            "Scripts.Run|inner"
        );
        assert!(!p.is_running());
    }

    #[test]
    fn completion_skips_hidden_areas() {
        let p = processor();
        assert_eq!(p.complete("s"), ["Scripts"]);
        assert_eq!(
            p.complete("scripts.st"),
            ["Scripts.Stop", "Scripts.StopAll"]
        );
        assert!(p.complete("secret.").is_empty());
    }
}
