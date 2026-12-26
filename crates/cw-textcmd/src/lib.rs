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
//! 2. The line goes to the observers (log) and is tokenized ([`tokenizer`]) after trailing
//!    white space is removed.
//! 3. No command token is result code 2. More than one is allowed only when the first
//!    command starts with one of the test-runner prefixes ([`MULTI_COMMAND_PREFIXES`]).
//! 4. One trailing `.` is dropped from the command name; nothing left is result code 2.
//! 5. `?` gives the basic help of the visible areas (result code 1); `ls <text>` (exactly
//!    `ls`) lists the commands whose full name contains the text (no text fails).
//! 6. The command is looked up with partial matching. A call from outside the palette may
//!    not run a command that is not exported.
//! 7. Not found: a subject-area name (exact or unique prefix) gives the area's help
//!    (`/brief` keeps each help text's first line); with `/?` the commands starting with
//!    the typed text are listed; otherwise the result is "no such command".
//! 8. Found with `/?`: the command's help text, without running it.
//! 9. Found: the parameters are checked against the format ([`format`]), the command runs,
//!    and with timing on the elapsed seconds are put before the result text.
//! 10. With an output file and a non-empty result text, the text replaces the file's
//!     content and the result text becomes a note naming the file; a file that cannot be
//!     written turns the result into a failure.
//! 11. An outermost line is recorded in the history (when switched on) and its result goes
//!     to the result observers (the Text Commands palette); a nested line's text is kept
//!     as nested output instead.
//!
//! The processor also completes names ([`TextCommandProcessor::complete`], hidden areas
//! skipped). The `TextCommands` area ([`builtin`]) manages areas, timing and listings.

pub mod builtin;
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

/// The number of entries the history keeps.
pub const HISTORY_LIMIT: usize = 256;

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
/// Sees every line run through [`TextCommandProcessor::execute`], before it runs.
pub type LineObserver = Rc<dyn Fn(&str, Origin)>;
/// Sees the result of every outermost line run through [`TextCommandProcessor::execute`]
/// (the Text Commands palette shows them).
pub type ResultObserver = Rc<dyn Fn(&CommandEvent)>;
/// Replays a transcript file for `TextCommands.Run`; the error is the failure text.
pub type TranscriptReplayer = Rc<dyn Fn(&str) -> Result<(), String>>;

/// A finished line, as the result observers see it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CommandEvent {
    /// The full name of the command that ran (empty when no command was found), or the whole
    /// line for lines a language host ran.
    pub command: String,
    /// The text after the first space of the line.
    pub arguments: String,
    /// The result.
    pub result: CommandResult,
}

impl CommandEvent {
    /// The text the Text Commands palette appends for the event: the command and its
    /// arguments, then the result text on a new line when there is one.
    #[must_use]
    pub fn palette_text(&self) -> String {
        let mut text = format!("{} {}", self.command, self.arguments);
        if !self.result.text.is_empty() {
            text.push_str("\r\n");
            text.push_str(&self.result.text);
        }
        text
    }
}

/// One entry of the command history.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HistoryEntry {
    /// The line as run.
    pub line: String,
    /// The line up to its first space.
    pub command: String,
    /// The result code recorded with the entry.
    pub code: u32,
    /// The flag recorded with the entry.
    pub flag: bool,
    /// Milliseconds on a monotonic clock when the entry was added.
    pub millis: u64,
}

/// The line prefixes (any case) the history never records.
pub const SENSITIVE_HISTORY_PREFIXES: [&str; 2] = ["Login.", "Auth."];

/// The environment variable that switches the command history on (value `1`).
pub const HISTORY_ENV: &str = "CW_NTESTGEN_MCP";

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
    history: std::collections::VecDeque<HistoryEntry>,
    session_boundaries: Vec<String>,
    observers: Vec<LineObserver>,
    result_observers: Vec<ResultObserver>,
    nested_output: String,
    replayer: Option<TranscriptReplayer>,
}

/// The text-command processor. It is shared (`Rc`) and may be re-entered: a command can run
/// further text commands, as scripts started by `Scripts.Run` do.
#[derive(Default)]
pub struct TextCommandProcessor {
    state: RefCell<State>,
    display_timing: Cell<bool>,
    show_all_commands: Cell<bool>,
    history_enabled: Cell<Option<bool>>,
    running: Cell<usize>,
    depth: Cell<usize>,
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

/// The message of an empty line.
const EMPTY_LINE: &str = "Use '/?' to get help on available commands";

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

    /// Hides or shows every area whose name equals `name` (any case); `false` when none
    /// does.
    pub fn set_area_hidden(&self, name: &str, hidden: bool) -> bool {
        let wanted = name.to_lowercase();
        let mut found = false;
        for area in self.state.borrow_mut().areas.values_mut() {
            if area.name.to_lowercase() == wanted {
                area.hidden = hidden;
                found = true;
            }
        }
        found
    }

    /// Shows every area.
    pub fn show_all_areas(&self) {
        for area in self.state.borrow_mut().areas.values_mut() {
            area.hidden = false;
        }
    }

    /// Adds an observer that sees every line before it runs.
    pub fn observe(&self, observer: LineObserver) {
        self.state.borrow_mut().observers.push(observer);
    }

    /// Adds an observer of the results of outermost lines.
    pub fn observe_results(&self, observer: ResultObserver) {
        self.state.borrow_mut().result_observers.push(observer);
    }

    /// Sends `event` to the result observers (language hosts report the lines they ran
    /// this way).
    pub fn fire_result(&self, event: &CommandEvent) {
        let observers = self.state.borrow().result_observers.clone();
        for observer in observers {
            observer(event);
        }
    }

    /// Turns the display of each command's elapsed time on or off.
    pub fn set_display_timing(&self, on: bool) {
        self.display_timing.set(on);
    }

    /// Whether each command's elapsed time is displayed.
    #[must_use]
    pub fn display_timing(&self) -> bool {
        self.display_timing.get()
    }

    /// Sets the general option that lets `TextCommands.List /Hidden` list hidden areas.
    pub fn set_show_all_commands(&self, on: bool) {
        self.show_all_commands.set(on);
    }

    /// Sets what `TextCommands.Run` replays transcripts with.
    pub fn set_transcript_replayer(&self, replayer: Option<TranscriptReplayer>) {
        self.state.borrow_mut().replayer = replayer;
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

    /// Whether the area of `command` is hidden (a command without an area is not).
    fn in_hidden_area(&self, command: &Command) -> bool {
        self.state
            .borrow()
            .areas
            .get(&command.spec.group.to_lowercase())
            .is_some_and(|area| area.hidden)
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

    /// Completion number `index` of `text` (TAB completion). Without a `.` in `text` the
    /// candidates are the visible areas whose name starts with it (any case), each given as
    /// `<area>.`; with a `.` they are the full names of the commands of visible areas that
    /// start with it. An index past the candidates wraps around; no candidate gives an
    /// empty string.
    #[must_use]
    pub fn complete(&self, text: &str, index: usize) -> String {
        let wanted = text.to_lowercase();
        let state = self.state.borrow();
        let candidates: Vec<String> = if wanted.contains('.') {
            state
                .commands
                .values()
                .filter(|c| {
                    !state
                        .areas
                        .get(&c.spec.group.to_lowercase())
                        .is_some_and(|a| a.hidden)
                        && c.spec.full_name().to_lowercase().starts_with(&wanted)
                })
                .map(|c| c.spec.full_name())
                .collect()
        } else {
            state
                .areas
                .values()
                .filter(|a| !a.hidden && a.name.to_lowercase().starts_with(&wanted))
                .map(|a| format!("{}.", a.name))
                .collect()
        };
        if candidates.is_empty() {
            return String::new();
        }
        candidates[index % candidates.len()].clone()
    }

    /// Whether the history records lines: the environment variable [`HISTORY_ENV`] is `1`
    /// (read once), unless set otherwise with [`Self::set_history_enabled`].
    #[must_use]
    pub fn history_enabled(&self) -> bool {
        if let Some(on) = self.history_enabled.get() {
            return on;
        }
        let on = std::env::var_os(HISTORY_ENV).is_some_and(|v| v == "1");
        self.history_enabled.set(Some(on));
        on
    }

    /// Switches the history on or off, overriding the environment.
    pub fn set_history_enabled(&self, on: bool) {
        self.history_enabled.set(Some(on));
    }

    /// Sets the commands that start a new session: a line starting with one of them (any
    /// case) clears the history before it is recorded.
    pub fn set_session_boundary_commands(&self, commands: Vec<String>) {
        self.state.borrow_mut().session_boundaries = commands;
    }

    /// Records `line` in the history (when enabled): lines starting with a sensitive prefix
    /// are not recorded, session-boundary lines clear the history first, and the oldest
    /// entry goes when [`HISTORY_LIMIT`] entries are kept.
    pub fn append_to_history(&self, line: &str, command: &str, code: u32, flag: bool) {
        if !self.history_enabled() {
            return;
        }
        let lower = line.to_lowercase();
        if SENSITIVE_HISTORY_PREFIXES
            .iter()
            .any(|p| lower.starts_with(&p.to_lowercase()))
        {
            return;
        }
        let mut state = self.state.borrow_mut();
        if state
            .session_boundaries
            .iter()
            .any(|p| lower.starts_with(&p.to_lowercase()))
        {
            state.history.clear();
        }
        if state.history.len() >= HISTORY_LIMIT {
            state.history.pop_front();
        }
        state.history.push_back(HistoryEntry {
            line: line.to_owned(),
            command: command.to_owned(),
            code,
            flag,
            millis: monotonic_millis(),
        });
    }

    /// The last `count` history entries, oldest first.
    #[must_use]
    pub fn recent_history(&self, count: usize) -> Vec<HistoryEntry> {
        let state = self.state.borrow();
        let start = state.history.len().saturating_sub(count);
        state.history.iter().skip(start).cloned().collect()
    }

    /// Clears the history.
    pub fn clear_history(&self) {
        self.state.borrow_mut().history.clear();
    }

    /// Takes the text nested and quiet lines produced (joined with line breaks).
    pub fn take_nested_output(&self) -> String {
        std::mem::take(&mut self.state.borrow_mut().nested_output)
    }

    /// The basic help (`?`): the commonly used (visible) areas when `common_only`, else all
    /// areas with the hidden ones marked `(H)`.
    #[must_use]
    pub fn basic_help(&self, common_only: bool) -> String {
        let mut text = String::from(
            "This is a DOS box like command window. Command names are split into Subject \
             Areas and Operations (e.g. 'Document.Open').",
        );
        text.push_str(if common_only {
            " Commonly used Subject Areas are..."
        } else {
            " All Subject Areas (hidden - i.e. infrequently used - ones are followed by (H)) are..."
        });
        text.push_str("\r\n");
        for area in self.areas() {
            if common_only && area.hidden {
                continue;
            }
            text.push_str(&area.name);
            if area.hidden {
                text.push_str(" (H)");
            }
            text.push_str("    ");
        }
        text.push_str("\r\n");
        text.push_str(
            "Use '/?' to get help on a Subject Area or specific Command (e.g. 'Document /?' or \
             'Document.Open /?'). ",
        );
        text.push_str("Use <TAB> to auto-complete a Subject Area or Command. ");
        text.push_str("You can pipe output to a file using the normal convention.");
        text
    }

    /// The help of area `area`: its name and description, then one line per available
    /// command with its help text (`brief`: the help text's first line only).
    #[must_use]
    pub fn area_help(&self, area: &SubjectArea, brief: bool) -> String {
        let mut text = if area.hidden {
            format!("{} (hidden) - {}", area.name, area.help)
        } else {
            format!("{} - {}", area.name, area.help)
        };
        text.push_str("\r\n");
        for command in self.area_commands(&area.name.to_lowercase()) {
            if !command.is_available() {
                continue;
            }
            let mut line = format!("    {} - {}", command.spec.name, command.spec.help);
            if brief && let Some(cut) = line.find(['\r', '\n']) {
                line.truncate(cut);
            }
            text.push_str(&line);
            text.push_str("\r\n");
        }
        text
    }

    /// The commands whose full name contains `text` (any case), for `ls`.
    #[must_use]
    pub fn search(&self, text: &str) -> String {
        let trimmed = text.trim();
        let wanted = text.to_lowercase();
        let mut out = format!("Commands contain {trimmed}\r\n");
        let mut count = 0;
        for command in self
            .state
            .borrow()
            .commands
            .values()
            .cloned()
            .collect::<Vec<_>>()
        {
            if !command.is_available() || !command.spec.full_name().to_lowercase().contains(&wanted)
            {
                continue;
            }
            out.push_str(&command.spec.full_name());
            out.push_str(if self.in_hidden_area(&command) {
                " (H)  "
            } else {
                "  "
            });
            count += 1;
        }
        if count == 0 {
            return format!("There are no commands contain {trimmed}");
        }
        out
    }

    /// The commands whose full name starts with `text` (any case), for `<text> /?`.
    #[must_use]
    pub fn command_list(&self, text: &str) -> String {
        let wanted = text.to_lowercase();
        let mut out = format!("Commands starting with {text}\r\n");
        let mut visible = 0;
        let mut hidden = 0;
        for command in self
            .state
            .borrow()
            .commands
            .values()
            .cloned()
            .collect::<Vec<_>>()
        {
            if !command.is_available()
                || !command.spec.full_name().to_lowercase().starts_with(&wanted)
            {
                continue;
            }
            if self.in_hidden_area(&command) {
                hidden += 1;
            } else {
                out.push_str(&command.spec.full_name());
                out.push_str("    ");
                visible += 1;
            }
        }
        if visible > 0 {
            out
        } else if hidden > 0 {
            format!("There are commands starting with {text}")
        } else {
            format!("There are no commands starting with {text}")
        }
    }

    /// Runs one line without observers, history, events or output redirection.
    pub fn execute_without_output(&self, line: &str, origin: Origin) -> CommandResult {
        if line.is_empty() {
            return CommandResult::failed(EMPTY_LINE);
        }
        let tokens = self.tokenize(line);
        self.run_tokens(&tokens, origin).0
    }

    /// Runs one line (see the crate documentation).
    pub fn execute(&self, line: &str, origin: Origin) -> CommandResult {
        self.execute_with(line, origin, false)
    }

    /// Runs one line; a `quiet` line fires no result event and its text goes to the nested
    /// output instead.
    pub fn execute_with(&self, line: &str, origin: Origin, quiet: bool) -> CommandResult {
        if line.is_empty() {
            return CommandResult::failed(EMPTY_LINE);
        }
        let outermost = self.depth.get() == 0;
        let observers = self.state.borrow().observers.clone();
        for observer in observers {
            observer(line, origin);
        }
        let tokens = self.tokenize(line);
        self.depth.set(self.depth.get() + 1);
        let (result, full_name) = self.run_tokens(&tokens, origin);
        self.depth.set(self.depth.get() - 1);
        if outermost {
            let command = line.split(' ').next().unwrap_or_default();
            self.append_to_history(line, command, 0, false);
        }
        if outermost && !quiet {
            let trimmed = line.trim();
            let arguments = trimmed
                .split_once(' ')
                .map(|(_, rest)| rest.to_owned())
                .unwrap_or_default();
            self.fire_result(&CommandEvent {
                command: full_name,
                arguments,
                result: result.clone(),
            });
        } else if !result.text.is_empty() {
            let mut state = self.state.borrow_mut();
            if !state.nested_output.is_empty() {
                state.nested_output.push('\n');
            }
            state.nested_output.push_str(&result.text);
        }
        result
    }

    fn tokenize(&self, line: &str) -> Tokens {
        tokenizer::parse(line.trim_end(), &|word| {
            self.find_command(word, true)
                .is_some_and(|command| command.spec.raw)
        })
    }

    /// Runs a tokenized line; also returns the full name of the command that ran.
    fn run_tokens(&self, tokens: &Tokens, origin: Origin) -> (CommandResult, String) {
        let commands = tokens.commands();
        let Some(&typed) = commands.first() else {
            return (
                CommandResult::no_command(
                    "No command specified or not a valid command, Use '/?' to get help on \
                     available commands",
                ),
                String::new(),
            );
        };
        if commands.len() > 1 {
            let lower = typed.to_lowercase();
            if !MULTI_COMMAND_PREFIXES
                .iter()
                .any(|prefix| lower.starts_with(&prefix.to_lowercase()))
            {
                return (
                    CommandResult::failed("Multiple commands are specified in a single line"),
                    String::new(),
                );
            }
        }
        let name = typed.strip_suffix('.').unwrap_or(typed).to_owned();
        if name.is_empty() {
            return (
                CommandResult::no_command(
                    "No command specified or not a valid command. Use '/?' to get help on \
                     available commands",
                ),
                String::new(),
            );
        }
        if name == "?" {
            return (CommandResult::failed(self.basic_help(true)), String::new());
        }
        if name == "ls" {
            return match tokens.parameters().first() {
                Some(text) => (CommandResult::ok(self.search(text)), String::new()),
                None => (
                    CommandResult::failed("No searched string specified"),
                    String::new(),
                ),
            };
        }
        let help_wanted = tokens.has_flag("?");
        let Some(command) = self.find_command(&name, true) else {
            let result = if let Some(area) = self.find_area(&name) {
                CommandResult::ok(self.area_help(&area, tokens.has_flag("brief")))
            } else if help_wanted {
                CommandResult::ok(self.command_list(&name))
            } else {
                CommandResult::failed(format!(
                    "There is no command {name}. Use ? to get help on available commands"
                ))
            };
            return (result, String::new());
        };
        if origin == Origin::External && !command.spec.exported {
            return (
                CommandResult::failed(format!(
                    "Command {name} is not executed for it is not external command. Use '/?' \
                     to get help on available commands"
                )),
                String::new(),
            );
        }
        let full_name = command.spec.full_name();
        if help_wanted {
            return (CommandResult::ok(command.spec.help.clone()), full_name);
        }
        let mut tokens = tokens.clone();
        if let Some(first) = tokens
            .tokens
            .iter_mut()
            .find(|t| t.kind == TokenKind::Command)
        {
            first.text.clone_from(&full_name);
        }
        let parameters = Parameters {
            command: full_name.clone(),
            tokens,
            origin,
        };
        if let Err(message) = format::validate(&command.spec.format, &parameters.all()) {
            return (CommandResult::failed(message), full_name);
        }
        self.running.set(self.running.get() + 1);
        let started = Instant::now();
        let mut result = (command.handler)(&parameters);
        self.running.set(self.running.get() - 1);
        if self.display_timing.get() {
            result.text = format!(
                "<< {} seconds >>  {}",
                format_general(started.elapsed().as_secs_f64()),
                result.text
            );
        }
        (
            redirect_output(result, parameters.tokens.output_file()),
            full_name,
        )
    }
}

/// Milliseconds on a monotonic clock (since the first call in the process).
fn monotonic_millis() -> u64 {
    static START: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    u64::try_from(START.get_or_init(Instant::now).elapsed().as_millis()).unwrap_or(u64::MAX)
}

/// `value` as a C++ output stream writes a double by default: six significant digits,
/// trailing zeros dropped, scientific notation (two-digit exponent at least) when the
/// exponent is below -4 or at least 6.
#[must_use]
pub fn format_general(value: f64) -> String {
    if value == 0.0 {
        return "0".to_owned();
    }
    if !value.is_finite() {
        return if value.is_nan() {
            "nan".to_owned()
        } else if value > 0.0 {
            "inf".to_owned()
        } else {
            "-inf".to_owned()
        };
    }
    let scientific = format!("{value:.5e}");
    let (mantissa, exponent) = scientific.split_once('e').unwrap_or((&scientific, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    let trim = |s: &str| -> String {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_owned()
        } else {
            s.to_owned()
        }
    };
    if !(-4..6).contains(&exponent) {
        let sign = if exponent < 0 { '-' } else { '+' };
        format!("{}e{sign}{:02}", trim(mantissa), exponent.abs())
    } else {
        let decimals = usize::try_from(5 - exponent).unwrap_or(0);
        trim(&format!("{value:.decimals$}"))
    }
}

/// Writes a non-empty result text to the output file of the line: the file is replaced by
/// the text and a line break, and the result text becomes a note naming the file.
fn redirect_output(result: CommandResult, file: Option<&str>) -> CommandResult {
    let Some(file) = file.filter(|f| !f.is_empty()) else {
        return result;
    };
    if result.text.is_empty() {
        return result;
    }
    match std::fs::write(file, format!("{}\n", result.text)) {
        Ok(()) => CommandResult {
            code: result.code,
            text: format!("Results were written into file {file}"),
        },
        Err(_) => CommandResult::failed(format!("Failed to open {file}")),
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
        let empty = p.execute("", Origin::Palette);
        assert_eq!(empty.code, ResultCode::Failure);
        assert_eq!(empty.text, "Use '/?' to get help on available commands");
        assert_eq!(
            p.execute("Scripts.Run a b", Origin::Palette).text,
            "Scripts.Run|a,b"
        );
        assert_eq!(
            p.execute("scripts.run. x", Origin::Palette).text,
            "Scripts.Run|x"
        );
        assert_eq!(
            p.execute("Scripts", Origin::Palette).text,
            "Scripts - Running programs\r\n    Run - run it\r\n    Stop - stop it\r\n    \
             StopAll - stop all\r\n"
        );
        assert_eq!(p.execute("Scripts.Run /?", Origin::Palette).text, "run it");
        assert_eq!(
            p.execute("Scripts.S /?", Origin::Palette).text,
            "Commands starting with Scripts.S\r\nScripts.Stop    Scripts.StopAll    "
        );
        assert_eq!(
            p.execute("Secre /?", Origin::Palette).text,
            "There are commands starting with Secre"
        );
        assert_eq!(
            p.execute("Zz.T /?", Origin::Palette).text,
            "There are no commands starting with Zz.T"
        );
        let missing = p.execute("No.Such", Origin::Palette);
        assert_eq!(missing.code, ResultCode::Failure);
        assert_eq!(
            missing.text,
            "There is no command No.Such. Use ? to get help on available commands"
        );
        assert_eq!(
            p.execute("ls stop", Origin::Palette).text,
            "Commands contain stop\r\nScripts.Stop  Scripts.StopAll  "
        );
        assert_eq!(
            p.execute("ls thing", Origin::Palette).text,
            "Commands contain thing\r\nSecret.Thing (H)  "
        );
        assert_eq!(
            p.execute("ls zzz", Origin::Palette).text,
            "There are no commands contain zzz"
        );
        assert_eq!(
            p.execute("ls", Origin::Palette).text,
            "No searched string specified"
        );
        // `LS` is not the search command.
        assert!(
            p.execute("LS stop", Origin::Palette)
                .text
                .starts_with("There is no command LS.")
        );
        let help = p.execute("?", Origin::Palette);
        assert_eq!(help.code, ResultCode::Failure);
        assert!(
            help.text
                .contains("Commonly used Subject Areas are...\r\nScripts    \r\n")
        );
        assert!(!help.text.contains("Secret"));
        assert_eq!(
            p.execute("Scripts.Run -Scripts.Stop", Origin::Palette).text,
            "Multiple commands are specified in a single line"
        );
        assert_eq!(p.execute(".", Origin::Palette).code, ResultCode::NoCommand);
        // Not exported: refused from outside the palette.
        assert!(p.execute("Loose.Cmd", Origin::Palette).is_ok());
        assert_eq!(
            p.execute("loose.cmd", Origin::External).text,
            "Command loose.cmd is not executed for it is not external command. Use '/?' to get \
             help on available commands"
        );
    }

    #[test]
    fn events_and_nested_output() {
        let p = processor();
        let events = Rc::new(RefCell::new(Vec::new()));
        let seen = Rc::clone(&events);
        p.observe_results(Rc::new(move |e: &CommandEvent| {
            seen.borrow_mut().push(e.clone())
        }));
        let weak = Rc::downgrade(&p);
        p.register(
            CommandSpec::new("Scripts", "Outer", ""),
            Rc::new(move |_| {
                let p = weak.upgrade().unwrap();
                p.execute("Scripts.Run in1", Origin::External);
                p.execute("Scripts.Run in2", Origin::External);
                CommandResult::ok(p.take_nested_output())
            }),
        );
        // The arguments are what follows the first space, so a second space stays.
        p.execute("scripts.outer  a b ", Origin::Palette);
        let events = events.borrow();
        assert_eq!(events.len(), 1);
        assert_eq!(events[0].command, "Scripts.Outer");
        assert_eq!(events[0].arguments, " a b");
        assert_eq!(events[0].result.text, "Scripts.Run|in1\nScripts.Run|in2");
        assert_eq!(
            events[0].palette_text(),
            "Scripts.Outer  a b\r\nScripts.Run|in1\nScripts.Run|in2"
        );
    }

    #[test]
    fn history_rules() {
        let p = processor();
        p.execute("Scripts.Run", Origin::Palette);
        assert!(p.recent_history(10).is_empty());
        p.set_history_enabled(true);
        p.set_session_boundary_commands(vec!["Scripts.Stop".to_owned()]);
        p.execute("Scripts.Run a", Origin::Palette);
        p.execute("login.user x", Origin::Palette);
        assert_eq!(p.recent_history(10).len(), 1);
        assert_eq!(p.recent_history(10)[0].command, "Scripts.Run");
        p.execute("Scripts.StopAll", Origin::Palette);
        let entries = p.recent_history(10);
        assert_eq!(entries.len(), 1);
        assert_eq!(entries[0].line, "Scripts.StopAll");
        for k in 0..300 {
            p.execute(&format!("Scripts.Run {k}"), Origin::Palette);
        }
        assert_eq!(p.recent_history(1000).len(), HISTORY_LIMIT);
    }

    #[test]
    fn general_number_format() {
        assert_eq!(format_general(0.5), "0.5");
        assert_eq!(format_general(0.000_123_456_7), "0.000123457");
        assert_eq!(format_general(0.000_012_3), "1.23e-05");
        assert_eq!(format_general(123_456.7), "123457");
        assert_eq!(format_general(1_234_567.0), "1.23457e+06");
        assert_eq!(format_general(2.0), "2");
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
        assert_eq!(
            result.text,
            format!("Results were written into file {}", file.display())
        );
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "Scripts.Run|a\n");
        let bad_path = dir.path().join("no/such/f");
        let bad = format!("Scripts.Run a > {}", bad_path.display());
        let failed = p.execute(&bad, Origin::Palette);
        assert_eq!(failed.code, ResultCode::Failure);
        assert_eq!(
            failed.text,
            format!("Failed to open {}", bad_path.display())
        );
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
    fn completion_skips_hidden_areas_and_wraps() {
        let p = processor();
        assert_eq!(p.complete("s", 0), "Scripts.");
        assert_eq!(p.complete("s", 1), "Scripts.");
        assert_eq!(p.complete("scripts.st", 0), "Scripts.Stop");
        assert_eq!(p.complete("scripts.st", 1), "Scripts.StopAll");
        assert_eq!(p.complete("scripts.st", 2), "Scripts.Stop");
        assert_eq!(p.complete("secret.", 0), "");
        assert_eq!(p.complete("zz", 0), "");
    }
}
