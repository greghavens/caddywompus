//! Command batches (§6).
//!
//! An [`EcadCommandInput`] is an ordered list of command-line strings (the same syntax
//! as script files) plus two flags, both on by default:
//!
//! - `stopOnError`: after the first failing command the rest are not run and report
//!   `NotExecuted`;
//! - `rollbackOnError`: when the batch fails after it changed the drawing, every change
//!   of the batch is discarded and `rolledBack` reads true.
//!
//! [`execute_batch`] runs a batch against a drawing through a [`CommandInterpreter`]
//! that executes one command at a time. Before a command runs, its text is trimmed and
//! gets a trailing `;` when it has none; an entry that is empty after trimming is a
//! no-op that succeeds without messages. A command fails exactly when it produces a
//! message of severity Error (an interpreter `Err` is reported as such a message).
//! Each input entry gets one [`EcadCommandResult`], in input order:
//!
//! - not started → `NotExecuted`;
//! - any Error message → `Failed`;
//! - otherwise any Warning message → `SucceededWithWarning`;
//! - otherwise `Succeeded`.
//!
//! An empty batch does nothing and fails: `success` false, no command started, and
//! one batch-level Error message (command index −1). A successful batch is one undo
//! step of the drawing.

use crate::enums::{EcadCommandMessageSeverities, EcadCommandStatuses};
use crate::error::EcadError;

/// `EcadCommandInput` (§6.1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EcadCommandInput {
    commands: Vec<String>,
    stop_on_error: bool,
    rollback_on_error: bool,
}

impl Default for EcadCommandInput {
    fn default() -> Self {
        Self::new()
    }
}

impl EcadCommandInput {
    /// An empty input with `stopOnError` and `rollbackOnError` on.
    #[must_use]
    pub fn new() -> Self {
        Self {
            commands: Vec::new(),
            stop_on_error: true,
            rollback_on_error: true,
        }
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.commands.len()
    }

    /// `item(i)`; `None` out of range.
    #[must_use]
    pub fn item(&self, i: usize) -> Option<&str> {
        self.commands.get(i).map(String::as_str)
    }

    /// The commands in order.
    #[must_use]
    pub fn commands(&self) -> &[String] {
        &self.commands
    }

    /// `add(cmd)`: appends without parsing or validating; text after an embedded NUL
    /// character is dropped.
    pub fn add(&mut self, cmd: &str) {
        self.commands.push(up_to_nul(cmd));
    }

    /// `addRange(cmds)`: appends every command in order.
    pub fn add_range(&mut self, cmds: &[&str]) {
        self.commands.extend(cmds.iter().map(|c| up_to_nul(c)));
    }

    /// `clear()`.
    pub fn clear(&mut self) {
        self.commands.clear();
    }

    /// `stopOnError`.
    #[must_use]
    pub fn stop_on_error(&self) -> bool {
        self.stop_on_error
    }

    /// Sets `stopOnError`.
    pub fn set_stop_on_error(&mut self, value: bool) {
        self.stop_on_error = value;
    }

    /// `rollbackOnError`.
    #[must_use]
    pub fn rollback_on_error(&self) -> bool {
        self.rollback_on_error
    }

    /// Sets `rollbackOnError`.
    pub fn set_rollback_on_error(&mut self, value: bool) {
        self.rollback_on_error = value;
    }
}

fn up_to_nul(cmd: &str) -> String {
    cmd.split('\0').next().unwrap_or("").to_owned()
}

/// The text a command entry runs as: trimmed, with a trailing `;` added when
/// missing; `None` for an entry that is empty after trimming.
#[must_use]
pub fn normalize_command(cmd: &str) -> Option<String> {
    let t = cmd.trim();
    if t.is_empty() {
        None
    } else if t.ends_with(';') {
        Some(t.to_owned())
    } else {
        Some(format!("{t};"))
    }
}

/// One message a command produced.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CommandOutput {
    /// The severity.
    pub severity: EcadCommandMessageSeverities,
    /// The text.
    pub text: String,
}

impl CommandOutput {
    /// An Error message.
    #[must_use]
    pub fn error(text: impl Into<String>) -> Self {
        Self {
            severity: EcadCommandMessageSeverities::ErrorEcadCommandMessageSeverity,
            text: text.into(),
        }
    }

    /// A Warning message.
    #[must_use]
    pub fn warning(text: impl Into<String>) -> Self {
        Self {
            severity: EcadCommandMessageSeverities::WarningEcadCommandMessageSeverity,
            text: text.into(),
        }
    }

    /// An Info message.
    #[must_use]
    pub fn info(text: impl Into<String>) -> Self {
        Self {
            severity: EcadCommandMessageSeverities::InfoEcadCommandMessageSeverity,
            text: text.into(),
        }
    }
}

/// Executes single commands against a drawing of type `D`.
pub trait CommandInterpreter<D> {
    /// Runs one normalized command. `Ok` carries the messages it produced (it failed
    /// if one of them is an Error); `Err` is a failure reported as an Error message.
    fn run(&mut self, drawing: &mut D, command: &str) -> Result<Vec<CommandOutput>, EcadError>;
}

/// One command's result (§6.2).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EcadCommandResult {
    /// The 0-based input index.
    pub command_index: usize,
    /// The command as submitted.
    pub command: String,
    /// The status.
    pub status: EcadCommandStatuses,
    /// This command's messages.
    pub messages: Vec<EcadCommandMessage>,
}

/// One message of a batch (§6.2).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EcadCommandMessage {
    /// The command index; −1 for a batch-level message.
    pub command_index: i32,
    /// The command as submitted (`""` for a batch-level message).
    pub command: String,
    /// The severity.
    pub severity: EcadCommandMessageSeverities,
    /// The text.
    pub text: String,
}

/// The batch result (§6.2).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EcadCommandBatchResult {
    /// True when every command succeeded (warnings count as success).
    pub success: bool,
    /// True when the batch failed after changing the drawing and its changes were
    /// discarded.
    pub rolled_back: bool,
    /// The number of commands started.
    pub started_command_count: usize,
    /// One result per input entry, in order.
    pub command_results: Vec<EcadCommandResult>,
    /// Every message, in the order produced.
    pub messages: Vec<EcadCommandMessage>,
}

/// Runs `input` against `drawing` (§6.2); see the module documentation.
pub fn execute_batch<D: Clone + PartialEq>(
    drawing: &mut D,
    interpreter: &mut impl CommandInterpreter<D>,
    input: &EcadCommandInput,
) -> EcadCommandBatchResult {
    if input.commands.is_empty() {
        return EcadCommandBatchResult {
            success: false,
            rolled_back: false,
            started_command_count: 0,
            command_results: Vec::new(),
            messages: vec![EcadCommandMessage {
                command_index: -1,
                command: String::new(),
                severity: EcadCommandMessageSeverities::ErrorEcadCommandMessageSeverity,
                text: "the command list is empty".to_owned(),
            }],
        };
    }
    let before = drawing.clone();
    let mut messages: Vec<EcadCommandMessage> = Vec::new();
    let mut results: Vec<EcadCommandResult> = Vec::with_capacity(input.commands.len());
    let mut started = 0usize;
    let mut failed = false;
    for (i, cmd) in input.commands.iter().enumerate() {
        if failed && input.stop_on_error {
            results.push(EcadCommandResult {
                command_index: i,
                command: cmd.clone(),
                status: EcadCommandStatuses::NotExecutedEcadCommandStatus,
                messages: Vec::new(),
            });
            continue;
        }
        started += 1;
        let outputs = match normalize_command(cmd) {
            None => Vec::new(),
            Some(text) => match interpreter.run(drawing, &text) {
                Ok(out) => out,
                Err(e) => vec![CommandOutput::error(e.text())],
            },
        };
        let index = i32::try_from(i).unwrap_or(i32::MAX);
        let own: Vec<EcadCommandMessage> = outputs
            .into_iter()
            .map(|o| EcadCommandMessage {
                command_index: index,
                command: cmd.clone(),
                severity: o.severity,
                text: o.text,
            })
            .collect();
        let has = |s: EcadCommandMessageSeverities| own.iter().any(|m| m.severity == s);
        let status = if has(EcadCommandMessageSeverities::ErrorEcadCommandMessageSeverity) {
            failed = true;
            EcadCommandStatuses::FailedEcadCommandStatus
        } else if has(EcadCommandMessageSeverities::WarningEcadCommandMessageSeverity) {
            EcadCommandStatuses::SucceededWithWarningEcadCommandStatus
        } else {
            EcadCommandStatuses::SucceededEcadCommandStatus
        };
        messages.extend(own.iter().cloned());
        results.push(EcadCommandResult {
            command_index: i,
            command: cmd.clone(),
            status,
            messages: own,
        });
    }
    let mut rolled_back = false;
    if failed && input.rollback_on_error && *drawing != before {
        *drawing = before;
        rolled_back = true;
    }
    EcadCommandBatchResult {
        success: !failed,
        rolled_back,
        started_command_count: started,
        command_results: results,
        messages,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use EcadCommandStatuses as St;

    /// A toy interpreter over a list of strings: `ADD x;` appends x, `WARN;` warns,
    /// `ERRMSG;` reports an Error message after appending, `FAIL;` fails with `Err`
    /// without changing anything, anything else is an unknown command.
    struct Toy {
        seen: Vec<String>,
    }

    impl CommandInterpreter<Vec<String>> for Toy {
        fn run(&mut self, d: &mut Vec<String>, cmd: &str) -> Result<Vec<CommandOutput>, EcadError> {
            self.seen.push(cmd.to_owned());
            if let Some(x) = cmd.strip_prefix("ADD ").and_then(|r| r.strip_suffix(';')) {
                d.push(x.to_owned());
                return Ok(vec![CommandOutput::info("added")]);
            }
            match cmd {
                "WARN;" => Ok(vec![CommandOutput::warning("careful")]),
                "ERRMSG;" => {
                    d.push("partial".to_owned());
                    Ok(vec![CommandOutput::error("half done")])
                }
                "FAIL;" => Err(EcadError::caller("refused")),
                _ => Ok(vec![CommandOutput::error("unknown command")]),
            }
        }
    }

    fn input(cmds: &[&str]) -> EcadCommandInput {
        let mut i = EcadCommandInput::new();
        i.add_range(cmds);
        i
    }

    fn statuses(r: &EcadCommandBatchResult) -> Vec<St> {
        r.command_results.iter().map(|c| c.status).collect()
    }

    #[test]
    fn input_defaults_and_editing() {
        let mut i = EcadCommandInput::new();
        assert!(i.stop_on_error() && i.rollback_on_error());
        i.add("GRID MM 1;\0junk");
        i.add_range(&["A", "B"]);
        assert_eq!(i.count(), 3);
        assert_eq!(i.item(0), Some("GRID MM 1;"));
        assert_eq!(i.item(3), None);
        i.set_stop_on_error(false);
        i.set_rollback_on_error(false);
        assert!(!i.stop_on_error() && !i.rollback_on_error());
        i.clear();
        assert_eq!(i.count(), 0);
    }

    #[test]
    fn normalization() {
        assert_eq!(normalize_command("  ADD a  ").as_deref(), Some("ADD a;"));
        assert_eq!(normalize_command("ADD a;").as_deref(), Some("ADD a;"));
        assert_eq!(normalize_command(" \t "), None);
    }

    #[test]
    fn success_with_warnings_and_empty_entries() {
        let mut d = Vec::new();
        let mut t = Toy { seen: Vec::new() };
        let r = execute_batch(&mut d, &mut t, &input(&[" ADD a ", "", "WARN"]));
        assert!(r.success && !r.rolled_back);
        assert_eq!(r.started_command_count, 3);
        assert_eq!(
            statuses(&r),
            [
                St::SucceededEcadCommandStatus,
                St::SucceededEcadCommandStatus,
                St::SucceededWithWarningEcadCommandStatus
            ]
        );
        assert_eq!(t.seen, ["ADD a;", "WARN;"], "the empty entry never runs");
        assert!(r.command_results[1].messages.is_empty());
        assert_eq!(r.messages.len(), 2);
        assert_eq!(
            r.command_results[0].command, " ADD a ",
            "reported as submitted"
        );
        assert_eq!(d, ["a"]);
    }

    #[test]
    fn stop_and_rollback() {
        let mut d = Vec::new();
        let mut t = Toy { seen: Vec::new() };
        let r = execute_batch(&mut d, &mut t, &input(&["ADD a", "ERRMSG", "ADD b"]));
        assert!(!r.success && r.rolled_back);
        assert_eq!(r.started_command_count, 2);
        assert_eq!(
            statuses(&r),
            [
                St::SucceededEcadCommandStatus,
                St::FailedEcadCommandStatus,
                St::NotExecutedEcadCommandStatus
            ]
        );
        assert!(d.is_empty(), "the batch's changes were discarded");
    }

    #[test]
    fn no_rollback_when_nothing_changed() {
        let mut d = vec!["x".to_owned()];
        let mut t = Toy { seen: Vec::new() };
        let r = execute_batch(&mut d, &mut t, &input(&["FAIL", "ADD b"]));
        assert!(!r.success && !r.rolled_back);
        assert_eq!(r.command_results[0].messages[0].text, "refused");
        assert_eq!(d, ["x"]);
    }

    #[test]
    fn without_stop_the_rest_runs_and_without_rollback_changes_stay() {
        let mut d = Vec::new();
        let mut t = Toy { seen: Vec::new() };
        let mut i = input(&["ADD a", "BOGUS", "ADD b"]);
        i.set_stop_on_error(false);
        let r = execute_batch(&mut d, &mut t, &i);
        assert_eq!(
            statuses(&r),
            [
                St::SucceededEcadCommandStatus,
                St::FailedEcadCommandStatus,
                St::SucceededEcadCommandStatus
            ]
        );
        assert!(r.rolled_back && d.is_empty());
        i.set_rollback_on_error(false);
        let r = execute_batch(&mut d, &mut t, &i);
        assert!(!r.success && !r.rolled_back);
        assert_eq!(d, ["a", "b"]);
    }

    #[test]
    fn empty_batch_fails_with_one_batch_message() {
        let mut d: Vec<String> = Vec::new();
        let mut t = Toy { seen: Vec::new() };
        let r = execute_batch(&mut d, &mut t, &EcadCommandInput::new());
        assert!(!r.success && !r.rolled_back);
        assert_eq!(r.started_command_count, 0);
        assert!(r.command_results.is_empty());
        assert_eq!(r.messages.len(), 1);
        assert_eq!(r.messages[0].command_index, -1);
        assert_eq!(
            r.messages[0].severity,
            EcadCommandMessageSeverities::ErrorEcadCommandMessageSeverity
        );
        assert!(t.seen.is_empty());
    }
}
