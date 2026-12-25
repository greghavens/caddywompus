//! The palette's Python prompt against the embedded interpreter.

use std::cell::RefCell;
use std::rc::Rc;

use cw_addins::python::{self, PythonLayout, repl};
use cw_textcmd::{CommandEvent, ResultCode, TextCommandProcessor};

#[test]
fn the_prompt_runs_lines_and_blocks_in_main() {
    let dir = tempfile::tempdir().unwrap();
    python::start(&PythonLayout::development(dir.path())).unwrap();
    let processor = TextCommandProcessor::new();
    let events: Rc<RefCell<Vec<CommandEvent>>> = Rc::default();
    let seen = Rc::clone(&events);
    processor.observe_results(Rc::new(move |event: &CommandEvent| {
        seen.borrow_mut().push(event.clone());
    }));

    // An expression statement prints its value; names persist in __main__.
    let result = repl::execute_line("x = 20 + 1", true, Some(&processor));
    assert_eq!(
        (result.code, result.text.as_str()),
        (ResultCode::Success, "")
    );
    assert_eq!(
        repl::execute_line("x * 2", true, Some(&processor)).text,
        "42\n"
    );

    // A block collects with tabs and runs on the empty line.
    assert_eq!(
        repl::execute_line("for i in range(3):", true, None).text,
        "1..."
    );
    assert_eq!(repl::execute_line("if i != 1:", true, None).text, "2...");
    assert_eq!(repl::execute_line("print(i)", true, None).text, "2...");
    assert_eq!(repl::level(), 2);
    assert_eq!(repl::execute_line("", true, None).text, "0\n2\n");
    assert_eq!(repl::level(), 0);

    // An exception becomes the failure text; SystemExit leaves it empty.
    let failed = repl::execute_line("1/0", true, Some(&processor));
    assert_eq!(failed.code, ResultCode::Failure);
    assert!(failed.text.contains("ZeroDivisionError"), "{}", failed.text);
    let exit = repl::execute_line("raise SystemExit(3)", true, None);
    assert_eq!((exit.code, exit.text.as_str()), (ResultCode::Failure, ""));

    let events = events.borrow();
    assert_eq!(events.len(), 3);
    assert_eq!(events[1].command, "x * 2");
    assert_eq!(events[1].palette_text(), "x * 2 \r\n42\n");
}
