//! The Python prompt of the Text Commands palette.
//!
//! The palette sends each line it reads in Python mode to [`execute_line`]. The prompt keeps
//! one block level and one source buffer per process:
//!
//! * **Level 0.** A line ending with `:` opens a block: the level becomes 1, the buffer holds
//!   the line, and the result is the continuation prompt. Any other line runs at once. A
//!   buffer left over from a closed block runs instead of the line.
//! * **Inside a block.** An empty line closes it (level 0) and runs the buffer. Any other line
//!   is appended to the buffer, preceded by one tab per level when auto-indent is on; a line
//!   ending with `:` opens a nested block (the level goes up by one).
//! * **Continuation prompt.** `"<level>..."` with auto-indent, `"..."` without.
//!
//! Code runs in `__main__` compiled as one interactive statement, so the values of expression
//! statements are printed. The result text is what the code wrote to standard output and
//! standard error; when the code raises, it is the formatted exception instead (empty for
//! `SystemExit`), and the output stays in the buffers. Every line fires a result event whose
//! command is the line itself.

use std::cell::RefCell;
use std::rc::Rc;

use cw_features::error::outside_member_calls;
use cw_textcmd::{CommandEvent, CommandResult, TextCommandProcessor};
use pyo3::prelude::*;

use super::{is_started, native, take_output};
use crate::hosts::ProgramRuntime;

/// The block level and the source collected so far.
#[derive(Debug, Default)]
struct Prompt {
    level: u32,
    buffer: String,
}

thread_local! {
    static PROMPT: RefCell<Prompt> = RefCell::new(Prompt::default());
}

/// Runs one line typed at the palette's Python prompt (see the module documentation) and
/// fires its result event on `processor`, when one is given.
pub fn execute_line(
    line: &str,
    auto_indent: bool,
    processor: Option<&Rc<TextCommandProcessor>>,
) -> CommandResult {
    let source = PROMPT.with_borrow_mut(|prompt| next_source(prompt, line, auto_indent));
    let result = match source {
        Step::Continue(level) => CommandResult::ok(continuation(level, auto_indent)),
        Step::Run(source) => run_interactive(&source),
    };
    if let Some(processor) = processor {
        processor.fire_result(&CommandEvent {
            command: line.to_owned(),
            arguments: String::new(),
            result: result.clone(),
        });
    }
    result
}

/// The current block level (0 outside a block).
#[must_use]
pub fn level() -> u32 {
    PROMPT.with_borrow(|prompt| prompt.level)
}

/// Forgets an unfinished block.
pub fn reset() {
    PROMPT.with_borrow_mut(|prompt| *prompt = Prompt::default());
}

enum Step {
    /// The block is still open at this level.
    Continue(u32),
    /// This source is complete and runs.
    Run(String),
}

fn next_source(prompt: &mut Prompt, line: &str, auto_indent: bool) -> Step {
    if prompt.level >= 1 {
        if line.is_empty() {
            prompt.level = 0;
        } else {
            if auto_indent {
                for _ in 0..prompt.level {
                    prompt.buffer.push('\t');
                }
            }
            prompt.buffer.push_str(line);
            prompt.buffer.push('\n');
            if line.ends_with(':') {
                prompt.level += 1;
            }
        }
        if prompt.level != 0 {
            return Step::Continue(prompt.level);
        }
    } else if prompt.buffer.is_empty() && line.ends_with(':') {
        prompt.level = 1;
        prompt.buffer.push_str(line);
        prompt.buffer.push('\n');
        return Step::Continue(prompt.level);
    }
    if prompt.buffer.is_empty() {
        Step::Run(line.to_owned())
    } else {
        Step::Run(std::mem::take(&mut prompt.buffer))
    }
}

fn continuation(level: u32, auto_indent: bool) -> String {
    if auto_indent {
        format!("{level}...")
    } else {
        "...".to_owned()
    }
}

/// Compiles `source` as one interactive statement and runs it in `__main__`.
fn run_interactive(source: &str) -> CommandResult {
    if !is_started() {
        return CommandResult::failed("the Python interpreter is not running");
    }
    let runtime = Rc::new(ProgramRuntime::new(true));
    native::with_runtime(runtime, || {
        outside_member_calls(|| {
            Python::attach(|py| {
                let outcome = (|| -> PyResult<()> {
                    let main = py.import("__main__")?;
                    let builtins = py.import("builtins")?;
                    let code = builtins.call_method1("compile", (source, "<string>", "single"))?;
                    builtins.call_method1("exec", (code, main.dict()))?;
                    Ok(())
                })();
                match outcome {
                    Ok(()) => CommandResult::ok(take_output(py)),
                    Err(error) => {
                        let text = if error.is_instance_of::<pyo3::exceptions::PySystemExit>(py) {
                            String::new()
                        } else {
                            native::format_exception(py, &error)
                        };
                        CommandResult::failed(text)
                    }
                }
            })
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steps(lines: &[&str], auto_indent: bool) -> (Vec<String>, Prompt) {
        let mut prompt = Prompt::default();
        let out = lines
            .iter()
            .map(|line| match next_source(&mut prompt, line, auto_indent) {
                Step::Continue(level) => continuation(level, auto_indent),
                Step::Run(source) => format!("run:{source}"),
            })
            .collect();
        (out, prompt)
    }

    #[test]
    fn single_lines_run_at_once() {
        let (out, prompt) = steps(&["x = 1", "x"], true);
        assert_eq!(out, ["run:x = 1", "run:x"]);
        assert_eq!(prompt.level, 0);
    }

    #[test]
    fn blocks_collect_with_tabs_and_run_on_an_empty_line() {
        let (out, prompt) = steps(&["for i in range(2):", "if i:", "print(i)", ""], true);
        assert_eq!(
            out,
            [
                "1...",
                "2...",
                "2...",
                "run:for i in range(2):\n\tif i:\n\t\tprint(i)\n"
            ]
        );
        assert_eq!(prompt.level, 0);
        assert!(prompt.buffer.is_empty());
    }

    #[test]
    fn without_auto_indent_lines_are_kept_as_typed() {
        let (out, _) = steps(&["if True:", "  y = 2", ""], false);
        assert_eq!(out, ["...", "...", "run:if True:\n  y = 2\n"]);
    }
}
