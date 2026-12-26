//! The TypeScript prompt retains one context and the source of accepted lines.
use super::*;
use cw_textcmd::{CommandEvent, CommandResult, TextCommandProcessor};

/// A single Text Commands palette session.
#[derive(Default)]
pub struct Prompt {
    program: Option<JavaScriptProgram>,
    history: String,
}
impl std::fmt::Debug for Prompt {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Prompt")
            .field("loaded", &self.program.is_some())
            .finish_non_exhaustive()
    }
}
impl Prompt {
    /// Execute one input and publish its output through the palette's result observer.
    pub fn execute_line(
        &mut self,
        line: &str,
        processor: Option<&TextCommandProcessor>,
    ) -> CommandResult {
        let result = match self.evaluate(line) {
            Ok(output) => CommandResult::ok(output),
            Err(message) => CommandResult::failed(message),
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
    fn evaluate(&mut self, line: &str) -> Result<String, String> {
        if line.trim().is_empty() {
            return Ok(String::new());
        }
        let emitted = compiler::prompt(self.history.clone(), line.to_owned())?;
        if let Some(error) = emitted["error"].as_str() {
            return Err(error.into());
        }
        if let Some(help) = emitted["help"].as_str() {
            return Ok(help.into());
        }
        let code = emitted["code"].as_str().ok_or("Missing prompt code")?;
        let program = self.program.get_or_insert_with(|| {
            let entry = PathBuf::from("repl/session.ts");
            let mut output = compiler::Output::default();
            output.sources.insert(entry.clone(), String::new());
            JavaScriptProgram {
                state: Rc::new(ProgramState {
                    entry,
                    output: Rc::new(output),
                    parameters: RefCell::new("{}".into()),
                    result: RefCell::new("{}".into()),
                    ..Default::default()
                }),
            }
        });
        program.ensure_loaded()?;
        let state = &program.state;
        let context = state
            .hooks
            .borrow()
            .as_ref()
            .ok_or("Missing prompt context")?
            .context
            .clone();
        let isolate = isolate();
        v8::scope!(let scope,isolate);
        let context = v8::Local::new(scope, context);
        let scope = &mut v8::ContextScope::new(scope, context);
        let catch = std::pin::pin!(v8::TryCatch::new(scope));
        let scope = &mut catch.init();
        let source = v8::String::new(scope, code).ok_or("Prompt input too large")?;
        let previous = state.result.borrow().clone();
        state.prompt_log.replace(Some(Vec::new()));
        let value = with_active(state, || {
            let result = v8::Script::compile(scope, source, None)?.run(scope)?;
            scope.perform_microtask_checkpoint();
            if let Ok(promise) = v8::Local::<v8::Promise>::try_from(result) {
                if promise.state() == v8::PromiseState::Rejected {
                    let reason = promise.result(scope);
                    scope.throw_exception(reason);
                    return None;
                }
                if promise.state() == v8::PromiseState::Pending {
                    throw_script(
                        scope,
                        &ScriptException::Type(
                            "Background execution is unavailable in the prompt".into(),
                        ),
                    );
                    return None;
                }
            }
            if result.is_undefined() {
                let text = state.result.borrow();
                Some(if *text == previous {
                    String::new()
                } else {
                    text.clone()
                })
            } else {
                result
                    .to_string(scope)
                    .map(|s| s.to_rust_string_lossy(scope))
            }
        });
        let mut lines = state.prompt_log.take().unwrap_or_default();
        let Some(value) = value else {
            if scope.has_terminated() {
                scope.cancel_terminate_execution();
            }
            lines.push(
                describe_exception(scope, None)
                    .lines()
                    .next()
                    .unwrap_or_default()
                    .to_owned(),
            );
            return Err(lines.join("\n"));
        };
        if !value.is_empty() {
            lines.push(value)
        }
        self.history.push_str(line);
        self.history.push_str("\n;\n");
        Ok(lines.join("\n"))
    }
}
