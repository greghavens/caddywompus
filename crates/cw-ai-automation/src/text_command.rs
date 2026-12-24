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

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::{Arc, Mutex};

use cw_design::Document;
use cw_textcmd::{
    CommandResult, CommandSpec, McpType, Parameters, ResultCode, TextCommandProcessor,
};
use serde_json::{Value, json};

use crate::compute::ComputeServer;
use crate::electronics::{self, ElectronicsError};
use crate::registry::{self, ToolKind};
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
    run_command(server, &name, tokens)
}

/// Runs the command `name` with its parameters, already split.
pub fn run_command(server: &mut Server, name: &str, parameters: Vec<String>) -> TextCommandResult {
    let name = name.to_owned();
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

/// Supplies the document the commands work on when they run outside a request (the
/// application's active document, lent for the duration of the call).
pub type DesignSource = Rc<dyn Fn() -> Option<Arc<Mutex<Document>>>>;

/// The text-command areas of this crate: the MCP tools and resources, and the compute
/// commands.
const AREAS: [(&str, &str); 3] = [
    ("MCP", "The local MCP tools and resources"),
    ("Fusion", "Design compute options and commands"),
    ("Compute", "Design compute switches"),
];

/// Adds the MCP tools and resources and the compute commands to `processor`. Each command
/// runs through `server` with the design from `design` when the server has none of its
/// own; while the server is busy with another request the command reports the active
/// command conflict.
pub fn register(
    processor: &TextCommandProcessor,
    server: &Rc<RefCell<Server>>,
    design: &DesignSource,
) {
    for (area, help) in AREAS {
        processor.register_area(area, false, help);
    }
    let mut commands: Vec<(String, String, McpType)> = vec![
        (
            registry::TOOL_READ.to_owned(),
            "<json> reads from the active design.".to_owned(),
            McpType::Tool,
        ),
        (
            registry::TOOL_CREATE.to_owned(),
            "<json> creates in the active design.".to_owned(),
            McpType::Tool,
        ),
        (
            registry::TOOL_UPDATE.to_owned(),
            "<json> changes the active design.".to_owned(),
            McpType::Tool,
        ),
        (
            registry::TOOL_DELETE.to_owned(),
            "<json> deletes from the active design.".to_owned(),
            McpType::Tool,
        ),
        (
            registry::TOOL_EXECUTE.to_owned(),
            "<json> runs a script or a document action.".to_owned(),
            McpType::Tool,
        ),
        (
            electronics::TOOL_ELECTRONICS_READ.to_owned(),
            "<json> reads electronics entities from the open electronics document.".to_owned(),
            McpType::Tool,
        ),
        (
            electronics::RESOURCE_ENTITY_TYPES.to_owned(),
            "Lists the electronics entity types.".to_owned(),
            McpType::Resource,
        ),
    ];
    for class in crate::electronics_catalog::CLASSES {
        commands.push((
            format!("{}{}", electronics::RESOURCE_SCHEMA, class.name),
            format!("The queryable properties of {}.", class.name),
            McpType::Resource,
        ));
    }
    for name in crate::compute::COMMANDS {
        commands.push((
            name.to_owned(),
            compute_help(name).to_owned(),
            McpType::None,
        ));
    }
    for (full_name, help, mcp) in commands {
        let Some((group, name)) = full_name.split_once('.') else {
            continue;
        };
        let server = Rc::clone(server);
        let design = Rc::clone(design);
        let command = full_name.clone();
        processor.register(
            CommandSpec::new(group, name, &help).mcp(mcp),
            Rc::new(move |parameters: &Parameters| {
                let words: Vec<String> = parameters
                    .words()
                    .iter()
                    .flat_map(|word| tokenize(word))
                    .collect();
                let result = run_registered(&server, &design, &command, mcp, words);
                CommandResult {
                    code: if result.ok {
                        ResultCode::Success
                    } else {
                        ResultCode::Failure
                    },
                    text: result.text(),
                }
            }),
        );
    }
}

fn run_registered(
    server: &Rc<RefCell<Server>>,
    design: &DesignSource,
    command: &str,
    mcp: McpType,
    parameters: Vec<String>,
) -> TextCommandResult {
    let Ok(mut server) = server.try_borrow_mut() else {
        return TextCommandResult {
            ok: false,
            value: crate::server::failure(crate::server::BlockReason::ActiveCommandConflict),
            keeps_key_order: false,
        };
    };
    let lent = server.state.design.is_none();
    if lent {
        server.state.design = design();
    }
    let result = if mcp == McpType::Resource {
        resource_command(&server, command)
    } else {
        run_command(&mut server, command, parameters)
    };
    if lent {
        server.state.design = None;
    }
    result
}

/// A resource command: the resource's JSON, read from the open electronics document.
fn resource_command(server: &Server, command: &str) -> TextCommandResult {
    let Some(backend) = server.state.electronics.as_deref() else {
        return electronics_error(&ElectronicsError::NoActiveDocument);
    };
    let (uri, _) = registry::mcp_resource_names(command);
    match electronics::read_resource(&uri, backend)
        .and_then(|text| serde_json::from_str::<Value>(&text).ok())
    {
        Some(value) => TextCommandResult {
            ok: true,
            value,
            keeps_key_order: true,
        },
        None => TextCommandResult::failed(format!("{command} is not a resource.")),
    }
}

/// The help text of a compute command.
fn compute_help(name: &str) -> &'static str {
    use crate::compute as c;
    match name {
        c::CMD_ENABLE_COMPUTE_MIN_FOR_EDITING => "/on | /off computes only what an edit needs.",
        c::CMD_ENABLE_SHOW_COMPUTED_FEATURE => "/on | /off lists each computed feature.",
        c::CMD_COMPUTE_IN_PREVIEW => "/on | /off computes while a command previews.",
        c::CMD_COMPUTE_IN_MOUSE_DRAG => "/on | /off computes while the mouse drags.",
        c::CMD_COMPUTE_IN_THREAD => "/on | /off computes in a background thread.",
        c::CMD_PARALLEL_COMPUTING => "/on | /off computes independent features in parallel.",
        c::CMD_XREF_PLACE => "/on | /off places referenced designs while computing.",
        c::CMD_PARALLEL_COMPUTING_STATE => "Shows whether parallel computing is on.",
        c::CMD_MINIMUM_COMPUTE_TIME => "[seconds] shows or sets the minimum compute time.",
        c::CMD_MINIMUM_SPEED_UP_RATIO => "[ratio] shows or sets the minimum parallel speed-up.",
        c::CMD_COMPUTE_ALL => "Computes the whole active design.",
        c::CMD_COMPUTE_MINIMUM => "Computes only what is out of date in the active design.",
        c::CMD_COMPUTE_TIME => "Computes the active design and reports the time taken.",
        c::CMD_CHECK_NO_EDITED_NODES => {
            "Checks that no feature of the active design waits for a compute."
        }
        c::CMD_DUMP_FEATURES_BY_COMPUTE_TIME => "Lists the features by their compute time.",
        c::CMD_ENABLE_COMPUTE_EARLIEST => {
            "/on | /off computes the earliest feature for a projected face."
        }
        _ => "",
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

    #[test]
    fn registered_commands_run_through_the_processor() {
        use cw_textcmd::Origin;
        let processor = TextCommandProcessor::new();
        let server = Rc::new(RefCell::new(Server::new()));
        #[allow(clippy::arc_with_non_send_sync)]
        let document = Arc::new(Mutex::new(Document::new(Design::new(
            NewDesignOptions::default(),
        ))));
        let lent = Arc::clone(&document);
        let source: DesignSource = Rc::new(move || Some(Arc::clone(&lent)));
        register(&processor, &server, &source);
        let read = processor.execute(
            r#"MCP.Read '"{"queryType": "document"}"'"#,
            Origin::External,
        );
        assert!(read.is_ok(), "{}", read.text);
        // The design is lent only for the call.
        assert!(server.borrow().state.design.is_none());
        // Compute switches read their flags as words.
        let preview = processor.execute("Fusion.ComputeInPreview /off", Origin::Palette);
        assert!(preview.is_ok());
        assert!(!server.borrow().state.compute.preview.compute_in_preview);
        // Resources need the open electronics document.
        let types = processor.execute("MCP.ElectronicsEntityTypes", Origin::Palette);
        assert!(!types.is_ok());
        server.borrow_mut().state.electronics = Some(electronics::electronics_test_backend());
        let types = processor.execute("MCP.ElectronicsEntityTypes", Origin::Palette);
        assert!(types.is_ok(), "{}", types.text);
        assert!(processor.find("MCP.ElectronicsSchemaWire", false).is_some());
        // While the server is held, the commands report the conflict.
        let held = server.borrow_mut();
        let busy = processor.execute("MCP.Read {}", Origin::External);
        assert!(busy.text.contains("ActiveCommandConflict"));
        drop(held);
    }
}
