//! The `context` argument handed to a program's `run` and `stop`.
//!
//! The manager stores one run/stop context before it starts or stops programs: a JSON object
//! holding `IsApplicationStartup` (when running) or `IsApplicationClosing` (when stopping).
//! A run from the API or the dialog stores `false`; the start-up pass stores
//! `IsApplicationStartup = true` and the shutdown pass `IsApplicationClosing = true`.
//!
//! Each language receives it in its own form: Python gets a `dict` (the JSON object loaded),
//! TypeScript the object, and C++ the compact JSON text after three global rewrites (each
//! single quote becomes backslash + quote, each carriage return is deleted, each line feed
//! becomes a space; existing backslashes are left as they are).

use serde_json::{Map, Value};

/// The key a run context carries.
pub const IS_APPLICATION_STARTUP: &str = "IsApplicationStartup";
/// The key a stop context carries.
pub const IS_APPLICATION_CLOSING: &str = "IsApplicationClosing";

/// Which call a context is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContextCall {
    /// The program's `run`.
    Run,
    /// The program's `stop`.
    Stop,
}

impl ContextCall {
    /// The key this call adds to the context.
    #[must_use]
    pub const fn key(self) -> &'static str {
        match self {
            Self::Run => IS_APPLICATION_STARTUP,
            Self::Stop => IS_APPLICATION_CLOSING,
        }
    }
}

/// The stored run/stop context: the caller's JSON object.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RunStopContext {
    stored: Map<String, Value>,
}

impl RunStopContext {
    /// An empty stored context.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The context a dialog or API run stores: `IsApplicationStartup` false.
    #[must_use]
    pub fn api_run() -> Self {
        Self::with_flag(IS_APPLICATION_STARTUP, false)
    }

    /// The context the start-up pass stores: `IsApplicationStartup` true.
    #[must_use]
    pub fn startup() -> Self {
        Self::with_flag(IS_APPLICATION_STARTUP, true)
    }

    /// The context a dialog or API stop stores: `IsApplicationClosing` false.
    #[must_use]
    pub fn api_stop() -> Self {
        Self::with_flag(IS_APPLICATION_CLOSING, false)
    }

    /// The context the shutdown pass stores: `IsApplicationClosing` true.
    #[must_use]
    pub fn closing() -> Self {
        Self::with_flag(IS_APPLICATION_CLOSING, true)
    }

    fn with_flag(key: &str, value: bool) -> Self {
        let mut stored = Map::new();
        stored.insert(key.to_owned(), Value::Bool(value));
        Self { stored }
    }

    /// A context from a caller's JSON object.
    #[must_use]
    pub fn from_object(stored: Map<String, Value>) -> Self {
        Self { stored }
    }

    /// The stored object.
    #[must_use]
    pub fn stored(&self) -> &Map<String, Value> {
        &self.stored
    }

    /// The object passed to `run` or `stop`: the stored object plus the call's key, copied
    /// from the stored context when it holds a boolean there, otherwise `false`.
    #[must_use]
    pub fn argument(&self, call: ContextCall) -> Map<String, Value> {
        let mut object = self.stored.clone();
        let flag = self
            .stored
            .get(call.key())
            .and_then(Value::as_bool)
            .unwrap_or(false);
        object.insert(call.key().to_owned(), Value::Bool(flag));
        sorted_object(object)
    }

    /// The compact JSON text of the argument.
    #[must_use]
    pub fn argument_text(&self, call: ContextCall) -> String {
        Value::Object(self.argument(call)).to_string()
    }

    /// The text a C++ program's `run` or `stop` export receives.
    #[must_use]
    pub fn cpp_argument_text(&self, call: ContextCall) -> String {
        cpp_context_text(&self.argument_text(call))
    }
}

/// The object with its keys in sorted order at every level, whatever order the map type
/// keeps, so the context text is the same in every build.
fn sorted_object(object: Map<String, Value>) -> Map<String, Value> {
    let mut entries: Vec<(String, Value)> = object.into_iter().collect();
    entries.sort_by(|a, b| a.0.cmp(&b.0));
    entries
        .into_iter()
        .map(|(key, value)| (key, sorted_value(value)))
        .collect()
}

fn sorted_value(value: Value) -> Value {
    match value {
        Value::Object(object) => Value::Object(sorted_object(object)),
        Value::Array(items) => Value::Array(items.into_iter().map(sorted_value).collect()),
        other => other,
    }
}

/// The three global rewrites applied to the context text before a C++ export sees it.
#[must_use]
pub fn cpp_context_text(text: &str) -> String {
    text.replace('\'', "\\'")
        .replace('\r', "")
        .replace('\n', " ")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn run_and_stop_contexts_carry_their_key() {
        assert_eq!(
            RunStopContext::api_run().argument_text(ContextCall::Run),
            r#"{"IsApplicationStartup":false}"#
        );
        assert_eq!(
            RunStopContext::startup().argument_text(ContextCall::Run),
            r#"{"IsApplicationStartup":true}"#
        );
        assert_eq!(
            RunStopContext::closing().argument_text(ContextCall::Stop),
            r#"{"IsApplicationClosing":true}"#
        );
        assert_eq!(
            RunStopContext::api_stop().argument_text(ContextCall::Stop),
            r#"{"IsApplicationClosing":false}"#
        );
    }

    #[test]
    fn missing_or_non_boolean_flag_reads_false() {
        let empty = RunStopContext::new();
        assert_eq!(
            empty.argument(ContextCall::Run).get(IS_APPLICATION_STARTUP),
            Some(&Value::Bool(false))
        );
        // A start-up context does not leak into a stop call's key.
        let startup = RunStopContext::startup();
        let stop = startup.argument(ContextCall::Stop);
        assert_eq!(stop.get(IS_APPLICATION_CLOSING), Some(&Value::Bool(false)));
        assert_eq!(stop.get(IS_APPLICATION_STARTUP), Some(&Value::Bool(true)));
        let mut odd = Map::new();
        odd.insert(IS_APPLICATION_STARTUP.to_owned(), Value::from("yes"));
        odd.insert("extra".to_owned(), Value::from(7));
        let context = RunStopContext::from_object(odd);
        let argument = context.argument(ContextCall::Run);
        assert_eq!(
            argument.get(IS_APPLICATION_STARTUP),
            Some(&Value::Bool(false))
        );
        assert_eq!(argument.get("extra"), Some(&Value::from(7)));
    }

    #[test]
    fn cpp_text_rewrites_quotes_and_line_breaks_only() {
        assert_eq!(cpp_context_text("it's"), "it\\'s");
        assert_eq!(cpp_context_text("a\r\nb"), "a b");
        assert_eq!(cpp_context_text("a\nb\rc"), "a bc");
        // An existing backslash is not doubled, so an escaped quote gains a second one.
        assert_eq!(cpp_context_text("x\\'y"), "x\\\\'y");
        let mut object = Map::new();
        object.insert("note".to_owned(), Value::from("o'k"));
        let context = RunStopContext::from_object(object);
        assert_eq!(
            context.cpp_argument_text(ContextCall::Run),
            r#"{"IsApplicationStartup":false,"note":"o\'k"}"#
        );
    }
}
