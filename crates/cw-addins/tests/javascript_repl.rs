//! Prompt inputs share a V8 context but compile independently.
use cw_addins::javascript::repl::Prompt;
use cw_textcmd::{ResultCode, TextCommandProcessor};
use std::{cell::RefCell, rc::Rc};

#[test]
fn prompt_keeps_accepted_bindings_and_emits_results() {
    cw_addins::dispatch::install_schema(cw_addins::core_api::core_schema());
    let processor = TextCommandProcessor::new();
    let events = Rc::new(RefCell::new(Vec::new()));
    let output = events.clone();
    processor.observe_results(Rc::new(move |e: &cw_textcmd::CommandEvent| {
        output.borrow_mut().push(e.clone())
    }));
    let mut prompt = Prompt::default();
    let mut run = |input| prompt.execute_line(input, Some(&processor));
    let first = run("let total: number = 20; total += 1;");
    assert_eq!(first.text, "21");
    assert_eq!(run("cw.log('value'); total * 2").text, "value\n42");
    let help = run("help(total)");
    assert!(help.text.contains("total: number"), "{}", help.text);
    assert_eq!(run("total = 'bad'").code, ResultCode::Failure);
    assert_eq!(run("total").text, "21");
    assert_eq!(run("import fs from 'fs'").code, ResultCode::Failure);
    let error = run("throw new Error('test failure')");
    assert!(
        error.text.contains("test failure") && !error.text.contains("repl/"),
        "{}",
        error.text
    );
    assert_eq!(run("setTimeout(()=>{},1)").code, ResultCode::Failure);
    assert_eq!(events.borrow().len(), 8);
    assert_eq!(events.borrow()[1].command, "cw.log('value'); total * 2");
    assert_eq!(
        Prompt::default().execute_line("total", None).code,
        ResultCode::Failure
    );
}
