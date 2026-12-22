//! §2.4, §15.4: the MCP tools, the compute commands and the script override as text
//! commands.
//!
//! A text command line is `<Namespace.Command> <parameters>`. The design tools
//! (`MCP.Read`, `MCP.Create`, `MCP.Update`, `MCP.Delete`, `MCP.Execute`) and the
//! electronics tool (`MCP.ElectronicsRead`) take exactly one parameter, the JSON object of
//! the tool call; the compute commands (`Fusion.*`, `Compute.*`)
//! take flags and values. The command runs through the server without a listener.
//!
//! Tokenizing ([`tokenize`]): four kinds of span are protected from splitting — a
//! triple-double-quoted span, a single quote wrapping a double-quoted span (`'"…"'`), a
//! double-quoted span with backslash escapes, and a parenthesised span; everything else
//! splits on space, tab and carriage return. Inside a double-quoted or parenthesised span
//! every unescaped `"` is removed and `\"` becomes `"` (the parentheses stay); a
//! `'"…"'` or `"""…"""` span loses its outer quote characters and keeps its inside as is.
//! So a bare `{"a":"b"}` loses its quotes and is not JSON any more, while `'"{"a": "b"}"'`
//! reaches the tool intact.

use serde_json::{Value, json};

use crate::compute::ComputeServer;
use crate::electronics::{self, ElectronicsError};
use crate::registry::ToolKind;
use crate::server::Server;

/// The namespace of the MCP text commands (§2.4).
pub const NAMESPACE: &str = "MCP";

/// The outcome of one text command: the status the command reports and its result
/// (a tool's JSON, or the printed lines of the other commands as one string).
#[derive(Clone, Debug, PartialEq)]
pub struct TextCommandResult {
    /// Whether the command reported success.
    pub ok: bool,
    /// The result value.
    pub value: Value,
    /// Whether the JSON keeps its own key order when written (the electronics
    /// payload); a design tool's JSON is written with its keys in ascending order.
    pub keeps_key_order: bool,
}

impl TextCommandResult {
    fn ok(value: Value) -> Self {
        Self {
            ok: true,
            value,
            keeps_key_order: false,
        }
    }

    fn failed(message: impl Into<String>) -> Self {
        Self {
            ok: false,
            value: Value::String(message.into()),
            keeps_key_order: false,
        }
    }

    /// The text the command writes: a string result as is, a tool's JSON formatted
    /// the way the protocol carries it (keys in ascending order, 4-space indents).
    #[must_use]
    pub fn text(&self) -> String {
        match &self.value {
            Value::String(text) => text.clone(),
            other if self.keeps_key_order => crate::transport::pretty(other),
            other => crate::transport::format_tool_output(other),
        }
    }
}

/// Splits a text command line into its tokens (see the module documentation).
#[must_use]
pub fn tokenize(line: &str) -> Vec<String> {
    let chars: Vec<char> = line.chars().collect();
    let mut tokens = Vec::new();
    let mut current = String::new();
    let mut in_token = false;
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        if matches!(c, ' ' | '\t' | '\r') {
            if in_token {
                tokens.push(std::mem::take(&mut current));
                in_token = false;
            }
            i += 1;
            continue;
        }
        in_token = true;
        if starts_with(&chars, i, &['"', '"', '"']) {
            // A triple-quoted span: the outer quotes go, the inside stays.
            let start = i + 3;
            let end = find(&chars, start, &['"', '"', '"']).unwrap_or(chars.len());
            current.extend(&chars[start..end]);
            i = (end + 3).min(chars.len());
        } else if starts_with(&chars, i, &['\'', '"']) {
            // `'"…"'`: the two outer characters on each side go, the inside stays.
            let start = i + 2;
            let end = find(&chars, start, &['"', '\'']).unwrap_or(chars.len());
            current.extend(&chars[start..end]);
            i = (end + 2).min(chars.len());
        } else if c == '"' {
            // A double-quoted span with backslash escapes.
            i += 1;
            while i < chars.len() && chars[i] != '"' {
                if chars[i] == '\\' && chars.get(i + 1) == Some(&'"') {
                    current.push('"');
                    i += 2;
                } else {
                    current.push(chars[i]);
                    i += 1;
                }
            }
            i += 1;
        } else if c == '(' {
            // A parenthesised span: the parentheses stay, unescaped quotes go.
            let mut depth = 0_usize;
            while i < chars.len() {
                let ch = chars[i];
                if ch == '\\' && chars.get(i + 1) == Some(&'"') {
                    current.push('"');
                    i += 2;
                    continue;
                }
                if ch == '(' {
                    depth += 1;
                } else if ch == ')' {
                    depth = depth.saturating_sub(1);
                }
                if ch != '"' {
                    current.push(ch);
                }
                i += 1;
                if depth == 0 {
                    break;
                }
            }
        } else {
            current.push(c);
            i += 1;
        }
    }
    if in_token {
        tokens.push(current);
    }
    tokens
}

fn starts_with(chars: &[char], at: usize, pattern: &[char]) -> bool {
    chars.get(at..at + pattern.len()) == Some(pattern)
}

fn find(chars: &[char], from: usize, pattern: &[char]) -> Option<usize> {
    (from..chars.len()).find(|&i| starts_with(chars, i, pattern))
}

/// The argument check every design tool runs first (§2.4): exactly one parameter, valid
/// JSON, and an object (`null` counts as the empty object). A failure is a failed
/// command status, not a tool result.
pub fn design_tool_argument(tool: &str, parameters: &[String]) -> Result<Value, String> {
    if parameters.len() != 1 {
        return Err(format!("{tool} takes exactly one JSON parameter."));
    }
    parse_object_argument(&parameters[0])
}

/// The JSON-object check of a tool argument: `null` becomes the empty object, any other
/// non-object value is refused.
pub fn parse_object_argument(text: &str) -> Result<Value, String> {
    let value: Value =
        serde_json::from_str(text).map_err(|_| "The parameter is not valid JSON.".to_owned())?;
    object_argument(value)
}

/// The object check of an already parsed tool argument.
pub fn object_argument(value: Value) -> Result<Value, String> {
    match value {
        Value::Null => Ok(json!({})),
        Value::Object(_) => Ok(value),
        _ => Err("The parameter must be a JSON object.".to_owned()),
    }
}

/// Runs one text command line (§2.4, §15.4).
pub fn run(server: &mut Server, line: &str) -> TextCommandResult {
    let mut tokens = tokenize(line);
    if tokens.is_empty() {
        return TextCommandResult::failed("Empty command.");
    }
    let name = tokens.remove(0);
    let parameters = tokens;
    if let Some(kind) = ToolKind::from_tool_id(&name) {
        return match design_tool_argument(&name, &parameters) {
            Ok(arguments) => TextCommandResult::ok(server.dispatch(kind.tool_id(), &arguments)),
            Err(message) => TextCommandResult::failed(message),
        };
    }
    if name == electronics::TOOL_ELECTRONICS_READ {
        return electronics_command(server, &parameters);
    }
    if ComputeServer::handles(&name) {
        let output = match server.state.design.clone() {
            Some(document) => {
                let mut document = document.lock().unwrap_or_else(|e| e.into_inner());
                server
                    .state
                    .compute
                    .run(&name, &parameters, Some(document.design_mut()))
            }
            None => server.state.compute.run(&name, &parameters, None),
        };
        return TextCommandResult {
            ok: output.ok,
            value: Value::String(output.lines.join("\n")),
            keeps_key_order: false,
        };
    }
    TextCommandResult::failed(format!("Unknown command {name}."))
}

/// `MCP.ElectronicsRead` (§8.3): the parameter count (the message carries it), then the
/// JSON check; a non-object falls through to the missing `entity_type` error. Every
/// failure is an error tool result.
fn electronics_command(server: &mut Server, parameters: &[String]) -> TextCommandResult {
    if parameters.len() != 1 {
        return electronics_error(&ElectronicsError::WrongParameterCount(parameters.len()));
    }
    let Ok(input) = serde_json::from_str::<Value>(&parameters[0]) else {
        return electronics_error(&ElectronicsError::NotValidJson);
    };
    let value = server.dispatch(electronics::TOOL_ELECTRONICS_READ, &input);
    TextCommandResult {
        ok: value.get("error").is_none(),
        value,
        keeps_key_order: true,
    }
}

fn electronics_error(error: &ElectronicsError) -> TextCommandResult {
    TextCommandResult {
        ok: false,
        value: json!({"error": error.message()}),
        keeps_key_order: true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::settings::MCPServerSettings;
    use cw_design::{Design, NewDesignOptions};

    fn test_server() -> Server {
        Server::with_design(
            MCPServerSettings::default(),
            Design::new(NewDesignOptions::default()),
        )
    }

    #[test]
    fn tokenizer_spans() {
        assert_eq!(tokenize("A.B  x\ty\rz"), ["A.B", "x", "y", "z"]);
        // A double-quoted span keeps its spaces and loses its quotes.
        assert_eq!(tokenize(r#"A "x y" z"#), ["A", "x y", "z"]);
        // Escaped quotes survive as quotes.
        assert_eq!(tokenize(r#"A "{\"k\": 1}""#), ["A", r#"{"k": 1}"#]);
        // `'"…"'` keeps its inside as is.
        assert_eq!(tokenize(r#"A '"{"k": "v w"}"'"#), ["A", r#"{"k": "v w"}"#]);
        // A triple-quoted span keeps its inside as is.
        assert_eq!(tokenize(r#"A """{"k": 2}""""#), ["A", r#"{"k": 2}"#]);
        // Parentheses protect spaces and stay; unescaped quotes go.
        assert_eq!(tokenize(r#"A (x "y" z) b"#), ["A", "(x y z)", "b"]);
        // A bare JSON object loses its quotes.
        assert_eq!(tokenize(r#"A {"a":"b"}"#), ["A", "{a:b}"]);
    }

    #[test]
    fn the_single_json_parameter_dispatches_the_tool() {
        let mut server = test_server();
        let result = run(&mut server, r#"MCP.Read '"{"queryType": "timeline"}"'"#);
        assert!(result.ok);
        assert!(result.value.get("error").is_none(), "{:?}", result.value);
        assert!(result.value["timeline"].is_array());
        // Escaped quotes work too.
        let result = run(&mut server, r#"MCP.Read "{\"queryType\":\"timeline\"}""#);
        assert!(result.ok);
        assert!(result.value["timeline"].is_array());
    }

    #[test]
    fn argument_checks_fail_the_command() {
        let mut server = test_server();
        let result = run(&mut server, "MCP.Read");
        assert!(!result.ok);
        assert_eq!(result.value, "MCP.Read takes exactly one JSON parameter.");
        let result = run(&mut server, r#"MCP.Read {"queryType":"timeline"}"#);
        assert!(!result.ok);
        assert_eq!(result.value, "The parameter is not valid JSON.");
        let result = run(&mut server, "MCP.Delete [1]");
        assert!(!result.ok);
        assert_eq!(result.value, "The parameter must be a JSON object.");
        // `null` is the empty object: the tool itself reports the missing names.
        let result = run(&mut server, "MCP.Delete null");
        assert!(result.ok);
        assert_eq!(result.value["success"], false);
    }

    #[test]
    fn unknown_commands_fail() {
        let mut server = test_server();
        let result = run(&mut server, "Other.Command x");
        assert!(!result.ok);
        assert_eq!(result.value, "Unknown command Other.Command.");
    }

    #[test]
    fn compute_commands_run_against_the_active_design() {
        let mut server = test_server();
        let result = run(&mut server, "Fusion.ComputeAll");
        assert!(result.ok, "{:?}", result.value);
        let result = run(&mut server, "Fusion.MinimumComputeTime 0.5");
        assert!(result.ok);
        assert_eq!(server.state.compute.preview.minimum_compute_time, 0.5);
        let mut empty = Server::new();
        let result = run(&mut empty, "Fusion.ComputeAll");
        assert!(!result.ok);
    }

    #[test]
    fn the_electronics_tool_checks_count_then_json() {
        let mut server = test_server();
        server.state.electronics = Some(electronics::electronics_test_backend());
        let result = run(&mut server, "MCP.ElectronicsRead");
        assert!(!result.ok);
        assert_eq!(
            result.value["error"],
            ElectronicsError::WrongParameterCount(0).message()
        );
        let result = run(&mut server, "MCP.ElectronicsRead x");
        assert_eq!(
            result.value["error"],
            ElectronicsError::NotValidJson.message()
        );
        // A non-object falls through to the missing entity_type error.
        let result = run(&mut server, "MCP.ElectronicsRead 5");
        assert_eq!(
            result.value["error"],
            ElectronicsError::MissingEntityType.message()
        );
    }

    #[test]
    fn the_electronics_tool_routes_through_the_seam() {
        let mut server = test_server();
        server.state.electronics = Some(electronics::electronics_test_backend());
        let result = run(
            &mut server,
            r#"MCP.ElectronicsRead '"{"entity_type": "electronics.Wire"}"'"#,
        );
        assert!(result.ok, "{:?}", result.value);
        assert!(result.value["items"].is_array());
        server.state.electronics = None;
        let result = run(
            &mut server,
            r#"MCP.ElectronicsRead '"{"entity_type": "electronics.Wire"}"'"#,
        );
        assert!(!result.ok);
        assert_eq!(
            result.value["error"],
            ElectronicsError::NoActiveDocument.message()
        );
    }
}
