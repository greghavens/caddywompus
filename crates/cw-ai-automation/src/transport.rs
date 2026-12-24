//! §2.3 The local MCP HTTP transport: the MCP session layer over plain HTTP/1.1.
//!
//! The listener binds `127.0.0.1:<MCPServerPort>` and serves the path `/mcp`.
//!
//! A `POST /mcp` passes three checks in order: the `Host` and `Origin` headers (403),
//! a `Content-Type` naming `application/json` (400), then the session (a missing
//! `MCP-Session-Id` is a 400, an unknown one a 404; `initialize` and `ping` need none).
//! Bodies over 1 MiB are refused with a 413. A batch (a JSON array) is one message
//! without a method: JSON-RPC `-32600`.
//!
//! `initialize` echoes a supported protocol revision (otherwise the latest), reports
//! the `tools` and `resources` capabilities and issues the `MCP-Session-Id` header.
//! The session counts as initialized only after `notifications/initialized`; until then
//! every method but `initialize` and `ping` is answered with `-32600`. A message
//! without an `id` is a notification: `notifications/initialized` and
//! `notifications/cancelled` get a 202, any other a 204, never a body.
//!
//! `GET /mcp` is a 405 (no server-sent event stream); `DELETE /mcp` ends the session
//! (`{}` on success). An `Accept` header asking for `text/event-stream` only is
//! answered with one SSE `message` event; otherwise the response is
//! `application/json`.
//!
//! Threading: the accept thread spawns one thread per connection; each connection
//! thread parses the request and answers the methods that need no server state. The
//! work that needs the state — `tools/list`, `tools/call` and the two resource
//! methods — is handed to the owner thread together with the client stream, because
//! the design types are not `Send`; the owner runs it through `pump`.

use std::collections::HashMap;
use std::io::{BufRead, BufReader, ErrorKind, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, UNIX_EPOCH};

use serde_json::{Value, json};

use crate::electronics;
use crate::registry;
use crate::server::Server;
use crate::text_command;

/// The endpoint path (§2.3).
pub const MCP_PATH: &str = "/mcp";
/// The session header the manager issues and expects back (§2.3).
pub const SESSION_HEADER: &str = "MCP-Session-Id";
/// The protocol revisions `initialize` accepts; a requested revision in this list is
/// echoed back.
pub const PROTOCOL_VERSIONS: [&str; 4] = ["2024-11-05", "2025-03-26", "2025-06-18", "2025-11-25"];
/// The revision `initialize` answers when the client asks for one it does not know.
pub const LATEST_PROTOCOL_VERSION: &str = "2025-11-25";
/// The server name the `initialize` result carries.
pub const SERVER_NAME: &str = "caddywompus";
/// The environment variable holding the comma-separated `Host` values accepted besides
/// `127.0.0.1:<port>`; when set, only its entries are accepted.
pub const ALLOWED_HOSTS_ENV: &str = "CW_MCP_ALLOWED_HOSTS";
/// The environment variable holding the comma-separated `Origin` values accepted; a
/// request without an `Origin` is always accepted.
pub const ALLOWED_ORIGINS_ENV: &str = "CW_MCP_ALLOWED_ORIGINS";
/// The largest request body accepted.
pub const MAX_BODY: usize = 1 << 20;

/// The JSON-RPC parse-error code.
const PARSE_ERROR: i64 = -32700;
/// The JSON-RPC invalid-request code.
const INVALID_REQUEST: i64 = -32600;
/// The JSON-RPC method-not-found code.
const METHOD_NOT_FOUND: i64 = -32601;
/// The JSON-RPC invalid-params code.
const INVALID_PARAMS: i64 = -32602;
/// The hand-off window `pump` waits for the first queued request: it covers the
/// connection threads handing the work over.
const HANDOFF_WINDOW: Duration = Duration::from_millis(250);

/// The live sessions: the session id and whether `notifications/initialized` arrived.
type Sessions = Mutex<HashMap<String, bool>>;

/// One request the owner thread must run (§2.3): the methods that need the server
/// state, which is not `Send`, so the connection thread hands the work — and the client
/// stream — to the owner.
struct OwnerWork {
    /// The client stream the response is written to.
    stream: TcpStream,
    /// The JSON-RPC request id.
    id: Value,
    /// Whether the response is an SSE event.
    sse: bool,
    /// The method to run.
    method: OwnerMethod,
}

/// The state-bound methods.
enum OwnerMethod {
    /// `tools/list`.
    ToolsList,
    /// `tools/call` with the tool name and its arguments.
    ToolCall { name: String, arguments: Value },
    /// `resources/list`.
    ResourcesList,
    /// `resources/read` with the resource URI.
    ResourcesRead { uri: String },
}

/// The local MCP server (§2.3): the listener, the session set and the owner-work
/// queue.
pub struct McpServer {
    /// The port the running listener is bound to, `None` when stopped.
    bound_port: Option<u32>,
    /// The accept thread, joined on stop.
    accept: Option<JoinHandle<()>>,
    /// The stop flag the accept thread reads.
    shutdown: Arc<AtomicBool>,
    /// The live sessions.
    sessions: Arc<Sessions>,
    /// The owner-work queue the connection threads send into.
    queue_tx: Sender<OwnerWork>,
    /// Called after a connection thread queues work, so the owner can service it.
    waker: Arc<Mutex<Option<Waker>>>,
    /// The owner end of the queue.
    queue_rx: Receiver<OwnerWork>,
}

impl std::fmt::Debug for OwnerWork {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("OwnerWork").field("id", &self.id).finish()
    }
}

impl std::fmt::Debug for McpServer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("McpServer")
            .field("bound_port", &self.bound_port)
            .field("running", &self.accept.is_some())
            .finish_non_exhaustive()
    }
}

impl Default for McpServer {
    fn default() -> Self {
        let (queue_tx, queue_rx) = mpsc::channel();
        Self {
            bound_port: None,
            accept: None,
            shutdown: Arc::new(AtomicBool::new(false)),
            sessions: Arc::new(Mutex::new(HashMap::new())),
            queue_tx,
            queue_rx,
            waker: Arc::new(Mutex::new(None)),
        }
    }
}

impl McpServer {
    /// A stopped transport (§2.3).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Binds the listener on `127.0.0.1:<port>` and starts serving (§2.3): the
    /// accept thread spawns one thread per connection. Port 0 binds an ephemeral
    /// port; the return value is the port actually bound. Any previous listener is
    /// stopped first and every session drops.
    ///
    /// # Errors
    /// The bind error, or `InvalidInput` for a port above 65535.
    pub fn bind(&mut self, port: u32) -> std::io::Result<u32> {
        self.stop();
        let port = u16::try_from(port).map_err(|_| ErrorKind::InvalidInput)?;
        let listener = TcpListener::bind(("127.0.0.1", port))?;
        let bound = u32::from(listener.local_addr()?.port());
        self.bound_port = Some(bound);
        self.shutdown.store(false, Ordering::Relaxed);
        lock(&self.sessions).clear();
        let shutdown = Arc::clone(&self.shutdown);
        let sessions = Arc::clone(&self.sessions);
        let queue_tx = WorkSender {
            tx: self.queue_tx.clone(),
            waker: Arc::clone(&self.waker),
        };
        let accept = std::thread::Builder::new()
            .name("mcp-accept".to_owned())
            .spawn(move || accept_loop(listener, bound, shutdown, sessions, queue_tx))?;
        self.accept = Some(accept);
        Ok(bound)
    }

    /// Sets the function connection threads call after queueing work for the owner (the
    /// application uses it to wake its idle loop); `None` removes it.
    pub fn set_waker(&mut self, waker: Option<Waker>) {
        *self
            .waker
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = waker;
    }

    /// The port the running listener is bound to, `None` when stopped.
    #[must_use]
    pub const fn port(&self) -> Option<u32> {
        self.bound_port
    }

    /// Stops the listener (§2.2): the accept thread is woken with one loopback
    /// connection, joined, and every session drops.
    pub fn stop(&mut self) {
        self.shutdown.store(true, Ordering::Relaxed);
        if let Some(port) = self.bound_port.and_then(|p| u16::try_from(p).ok()) {
            let _ = TcpStream::connect(("127.0.0.1", port));
        }
        if let Some(accept) = self.accept.take() {
            let _ = accept.join();
        }
        self.bound_port = None;
        lock(&self.sessions).clear();
    }

    /// Takes the queued owner work out: the first wait window covers the connection
    /// threads' hand-off, then the queue drains until it runs dry.
    fn drain_queue(&self) -> Vec<OwnerWork> {
        let mut works = Vec::new();
        while let Ok(work) = self.queue_rx.recv_timeout(HANDOFF_WINDOW) {
            works.push(work);
        }
        works
    }

    /// Takes the queued owner work out without waiting when nothing is queued: an empty
    /// queue returns at once; otherwise the queue drains until it runs dry.
    fn poll_queue(&self) -> Vec<OwnerWork> {
        let mut works = Vec::new();
        while let Ok(work) = self.queue_rx.try_recv() {
            works.push(work);
        }
        works
    }
}

impl Drop for McpServer {
    fn drop(&mut self) {
        // A dropped transport stops its listener and drops every session (§2.2).
        self.stop();
    }
}

/// Locks the session map, recovering from a poisoned lock.
fn lock(sessions: &Sessions) -> std::sync::MutexGuard<'_, HashMap<String, bool>> {
    sessions
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// Runs the queued owner work against `server` (§2.3). Returns the number of requests
/// run.
pub fn pump(server: &mut Server) -> usize {
    let works = server.state.transport.drain_queue();
    run_owner_work(server, works)
}

/// Runs the owner work queued so far against `server`, without waiting when none is
/// queued: the form an application's idle loop calls. Returns the number of requests run.
pub fn poll(server: &mut Server) -> usize {
    let works = server.state.transport.poll_queue();
    run_owner_work(server, works)
}

fn run_owner_work(server: &mut Server, works: Vec<OwnerWork>) -> usize {
    let count = works.len();
    for work in works {
        let OwnerWork {
            mut stream,
            id,
            sse,
            method,
        } = work;
        let response = match method {
            OwnerMethod::ToolsList => rpc_result(
                &id,
                json!({"tools": tool_catalog(server).into_iter().map(|t| t.entry).collect::<Vec<_>>()}),
            ),
            OwnerMethod::ToolCall { name, arguments } => {
                rpc_result(&id, call_tool(server, &name, arguments))
            }
            OwnerMethod::ResourcesList => {
                let resources = server
                    .state
                    .electronics
                    .as_deref()
                    .map(electronics::resource_list)
                    .unwrap_or_default();
                rpc_result(&id, json!({"resources": resources}))
            }
            OwnerMethod::ResourcesRead { uri } => {
                let text = server
                    .state
                    .electronics
                    .as_deref()
                    .and_then(|backend| electronics::read_resource(&uri, backend));
                match text {
                    Some(text) => rpc_result(
                        &id,
                        json!({"contents": [{
                            "uri": uri,
                            "mimeType": registry::RESOURCE_MIME,
                            "text": text,
                        }]}),
                    ),
                    None => rpc_error(&id, INVALID_PARAMS, &format!("Unknown resource: {uri}")),
                }
            }
        };
        write_rpc(&mut stream, sse, &[], &response);
    }
    count
}

/// One advertised tool: its advertised name, the text command behind it and its
/// `tools/list` entry.
#[derive(Clone, Debug)]
pub struct AdvertisedTool {
    /// The advertised name (§2.5).
    pub name: String,
    /// The text command the call runs.
    pub command: &'static str,
    /// The `tools/list` entry.
    pub entry: Value,
}

/// The tools the external client sees (§2.1, §2.5), sorted by name: all five design
/// tools with their full schemas, plus the electronics tool while an electronics back
/// end is attached (§8.1).
#[must_use]
pub fn tool_catalog(server: &Server) -> Vec<AdvertisedTool> {
    let mut tools: Vec<AdvertisedTool> = registry::ToolKind::ALL
        .into_iter()
        .map(|kind| AdvertisedTool {
            name: kind.mcp_name(),
            command: kind.tool_id(),
            entry: json!({
                "name": kind.mcp_name(),
                "description": tool_description(kind),
                "inputSchema": tool_schema(kind),
            }),
        })
        .collect();
    if server.state.electronics.is_some() {
        let name = registry::mcp_tool_name(electronics::TOOL_ELECTRONICS_READ);
        tools.push(AdvertisedTool {
            entry: json!({
                "name": name,
                "description": "Query the entities of the open electronics document.",
                "inputSchema": electronics_schema(),
            }),
            name,
            command: electronics::TOOL_ELECTRONICS_READ,
        });
    }
    tools.sort_by(|a, b| a.name.cmp(&b.name));
    tools
}

/// One `tools/call` (§2.3, §2.4): the exact advertised name selects the tool; an
/// unknown name, or arguments that are not a JSON object (`null` counts as `{}`), is a
/// failed call (`isError`). The tool's own JSON — errors included — is a successful
/// call carried as one text item, pretty-printed with 4-space indents; a result
/// carrying `mimeType` and `base64Data` (the screenshot) is carried as one image item.
/// The electronics tool reports its own errors as failed calls.
pub fn call_tool(server: &mut Server, name: &str, arguments: Value) -> Value {
    let Some(tool) = tool_catalog(server).into_iter().find(|t| t.name == name) else {
        return failed_call(&format!("Tool not found: {name}"));
    };
    let arguments = match text_command::object_argument(arguments) {
        Ok(arguments) => arguments,
        Err(message) => return failed_call(&message),
    };
    let result = server.dispatch(tool.command, &arguments);
    if tool.command == electronics::TOOL_ELECTRONICS_READ {
        if let Some(error) = result.get("error").and_then(Value::as_str) {
            return failed_call(error);
        }
        // The electronics payload keeps its own key order.
        return json!({"content": [{"type": "text", "text": pretty(&result)}]});
    }
    json!({"content": [content_item(&result)]})
}

/// The text a design tool's result is carried as (§2.6): the JSON with every
/// object's keys in ascending byte order, pretty-printed with 4-space indents.
#[must_use]
pub fn format_tool_output(result: &Value) -> String {
    pretty(&sorted(result))
}

/// A copy of `value` with every object's keys in ascending byte order, the order the
/// original's JSON objects keep.
#[must_use]
pub fn sorted(value: &Value) -> Value {
    match value {
        Value::Object(map) => {
            let mut keys: Vec<&String> = map.keys().collect();
            keys.sort();
            Value::Object(
                keys.into_iter()
                    .map(|k| (k.clone(), sorted(&map[k])))
                    .collect(),
            )
        }
        Value::Array(items) => Value::Array(items.iter().map(sorted).collect()),
        other => other.clone(),
    }
}

/// The content item of a successful call: an image item for a result carrying
/// `mimeType` and `base64Data` (the other keys are dropped), otherwise the result as
/// pretty-printed JSON text.
fn content_item(result: &Value) -> Value {
    if let (Some(mime), Some(data)) = (
        result.get("mimeType").and_then(Value::as_str),
        result.get("base64Data").and_then(Value::as_str),
    ) {
        return json!({"type": "image", "data": data, "mimeType": mime});
    }
    json!({"type": "text", "text": format_tool_output(result)})
}

/// A failed call: `isError`, a top-level `error` and the message as the text item.
fn failed_call(message: &str) -> Value {
    json!({
        "content": [{"type": "text", "text": message}],
        "isError": true,
        "error": message,
    })
}

/// A JSON value pretty-printed with 4-space indents.
pub(crate) fn pretty(value: &Value) -> String {
    let mut out = Vec::new();
    let formatter = serde_json::ser::PrettyFormatter::with_indent(b"    ");
    let mut serializer = serde_json::Serializer::with_formatter(&mut out, formatter);
    serde::Serialize::serialize(value, &mut serializer).expect("JSON values serialize");
    String::from_utf8(out).expect("JSON is UTF-8")
}

/// The description of one design tool (§2.5).
fn tool_description(kind: registry::ToolKind) -> String {
    match kind {
        registry::ToolKind::Read => "Read-only queries on the active design and on session state.",
        registry::ToolKind::Create => "Create features in the root component of the active design.",
        registry::ToolKind::Update => "Update features of the active design.",
        registry::ToolKind::Delete => "Delete features of the active design.",
        registry::ToolKind::Execute => "Execute operations on the active design.",
    }
    .to_owned()
}

/// The input schema of one design tool.
fn tool_schema(kind: registry::ToolKind) -> Value {
    match kind {
        registry::ToolKind::Read => json!({
            "type": "object",
            "required": ["queryType"],
            "properties": {"queryType": {"type": "string"}},
        }),
        registry::ToolKind::Create | registry::ToolKind::Update => json!({"type": "object"}),
        registry::ToolKind::Delete => json!({
            "type": "object",
            "properties": {"featureNames": {"type": "array", "items": {"type": "string"}}},
        }),
        registry::ToolKind::Execute => json!({
            "type": "object",
            "properties": {"featureType": {"type": "string"}},
        }),
    }
}

/// The input schema of the electronics tool (§8.2).
fn electronics_schema() -> Value {
    json!({
        "type": "object",
        "required": ["entity_type"],
        "properties": {
            "entity_type": {"type": "string"},
            "fields": {"type": "array", "items": {"type": "string"}},
            "filters": {"type": "array", "items": {"type": "object"}},
            "offset": {"type": "integer"},
            "limit": {"type": "integer"},
            "eagleUnit": {"type": "string"},
        },
    })
}

/// The accept loop: one thread per connection; the wake connection of a stop is
/// dropped without a handler.
/// A function the owner registers to be woken when work is queued.
pub type Waker = Arc<dyn Fn() + Send + Sync>;

/// The connection threads' end of the owner-work queue: each send wakes the owner.
#[derive(Clone)]
struct WorkSender {
    tx: Sender<OwnerWork>,
    waker: Arc<Mutex<Option<Waker>>>,
}

impl WorkSender {
    /// Queues the work and wakes the owner; work for an owner that has gone is dropped.
    fn send(&self, work: OwnerWork) {
        if self.tx.send(work).is_err() {
            return;
        }
        let waker = self
            .waker
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone();
        if let Some(waker) = waker {
            waker();
        }
    }
}

fn accept_loop(
    listener: TcpListener,
    port: u32,
    shutdown: Arc<AtomicBool>,
    sessions: Arc<Sessions>,
    queue_tx: WorkSender,
) {
    while !shutdown.load(Ordering::Relaxed) {
        match listener.accept() {
            Ok((stream, _addr)) => {
                if shutdown.load(Ordering::Relaxed) {
                    continue;
                }
                let sessions = Arc::clone(&sessions);
                let queue_tx = queue_tx.clone();
                let _ = std::thread::Builder::new()
                    .name("mcp-conn".to_owned())
                    .spawn(move || handle_connection(stream, port, &sessions, &queue_tx));
            }
            Err(error) if error.kind() == ErrorKind::Interrupted => {}
            Err(_) => break,
        }
    }
}

/// One parsed HTTP request.
struct ParsedRequest {
    /// The request method.
    method: String,
    /// The request path.
    path: String,
    /// The request headers, names lowercased.
    headers: Vec<(String, String)>,
    /// The request body; `None` when it is over the limit.
    body: Option<Vec<u8>>,
    /// Whether the `Accept` header asks for `text/event-stream` only.
    sse: bool,
}

impl ParsedRequest {
    fn header(&self, name: &str) -> Option<&str> {
        self.headers
            .iter()
            .find(|(key, _)| key == name)
            .map(|(_, value)| value.as_str())
    }
}

/// Reads one request off the connection: the request line, the headers and the
/// `Content-Length` body (refused past [`MAX_BODY`]).
fn read_request(stream: &TcpStream) -> std::io::Result<ParsedRequest> {
    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    reader.read_line(&mut line)?;
    let mut parts = line.split_whitespace();
    let method = parts.next().unwrap_or_default().to_owned();
    let path = parts.next().unwrap_or_default().to_owned();
    let mut headers = Vec::new();
    loop {
        line.clear();
        let read = reader.read_line(&mut line)?;
        if read == 0 || line.trim().is_empty() {
            break;
        }
        if let Some((name, value)) = line.split_once(':') {
            headers.push((name.trim().to_lowercase(), value.trim().to_owned()));
        }
    }
    let content_length = headers
        .iter()
        .find(|(key, _)| key == "content-length")
        .and_then(|(_, value)| value.parse::<usize>().ok())
        .unwrap_or_default();
    let body = if content_length > MAX_BODY {
        None
    } else {
        let mut body = vec![0u8; content_length];
        reader.read_exact(&mut body)?;
        Some(body)
    };
    let accept = headers
        .iter()
        .find(|(key, _)| key == "accept")
        .map(|(_, value)| value.as_str())
        .unwrap_or_default();
    let sse = accept.contains("text/event-stream") && !accept.contains("application/json");
    Ok(ParsedRequest {
        method,
        path,
        headers,
        body,
        sse,
    })
}

/// Handles one connection: parse, route, answer (or hand the work to the owner
/// thread).
fn handle_connection(mut stream: TcpStream, port: u32, sessions: &Sessions, queue_tx: &WorkSender) {
    let Ok(request) = read_request(&stream) else {
        return;
    };
    if request.path != MCP_PATH {
        http_error(&mut stream, 404, &[], "Not found");
        return;
    }
    if !host_allowed(request.header("host"), port) || !origin_allowed(request.header("origin")) {
        http_error(&mut stream, 403, &[], "Forbidden");
        return;
    }
    match request.method.as_str() {
        "POST" => route_post(&request, &mut stream, sessions, queue_tx),
        "DELETE" => route_delete(&request, &mut stream, sessions),
        _ => http_error(
            &mut stream,
            405,
            &[("Allow".to_owned(), "POST, DELETE, OPTIONS".to_owned())],
            "Method not allowed",
        ),
    }
}

/// The comma-separated entries of an allowlist variable, `None` when unset.
fn allowlist(variable: &str) -> Option<Vec<String>> {
    std::env::var(variable).ok().map(|text| {
        text.split(',')
            .map(|entry| entry.trim().to_owned())
            .filter(|entry| !entry.is_empty())
            .collect()
    })
}

/// The `Host` check: exactly `127.0.0.1:<port>`, or an entry of the allowlist when it
/// is set.
fn host_allowed(host: Option<&str>, port: u32) -> bool {
    let Some(host) = host else {
        return false;
    };
    allowlist(ALLOWED_HOSTS_ENV).map_or_else(
        || host == format!("127.0.0.1:{port}"),
        |entries| entries.iter().any(|entry| entry == host),
    )
}

/// The `Origin` check: a missing or empty origin passes; any other must be in the
/// allowlist (none passes without one).
fn origin_allowed(origin: Option<&str>) -> bool {
    match origin {
        None | Some("") => true,
        Some(origin) => allowlist(ALLOWED_ORIGINS_ENV)
            .is_some_and(|entries| entries.iter().any(|entry| entry == origin)),
    }
}

/// `DELETE /mcp`: the session id ends the session; without one, 400; an unknown one,
/// 404.
fn route_delete(request: &ParsedRequest, stream: &mut TcpStream, sessions: &Sessions) {
    let Some(id) = request.header("mcp-session-id") else {
        http_error(stream, 400, &[], "Missing session id");
        return;
    };
    if lock(sessions).remove(id).is_some() {
        let _ = write_response(stream, 200, "application/json", &[], b"{}");
    } else {
        http_error(stream, 404, &[], "Unknown session id");
    }
}

/// `POST /mcp`: the body limit, the content type, the session gate, then the JSON-RPC
/// dispatch.
fn route_post(
    request: &ParsedRequest,
    stream: &mut TcpStream,
    sessions: &Sessions,
    queue_tx: &WorkSender,
) {
    let Some(body) = request.body.as_deref() else {
        http_error(stream, 413, &[], "Request body too large");
        return;
    };
    if !request
        .header("content-type")
        .is_some_and(|value| value.contains("application/json"))
    {
        http_error(stream, 400, &[], "Content-Type must be application/json");
        return;
    }
    let parsed = serde_json::from_slice::<Value>(body);
    let method = parsed
        .as_ref()
        .ok()
        .and_then(|value| value.get("method"))
        .and_then(Value::as_str)
        .unwrap_or_default()
        .to_owned();
    let session = request.header("mcp-session-id");
    let initialized = if method == "initialize" || method == "ping" {
        true
    } else {
        let Some(session) = session else {
            http_error(stream, 400, &[], "Missing session id");
            return;
        };
        match lock(sessions).get(session) {
            Some(&initialized) => initialized,
            None => {
                http_error(stream, 404, &[], "Unknown session id");
                return;
            }
        }
    };
    let Ok(value) = parsed else {
        write_rpc(
            stream,
            request.sse,
            &[],
            &rpc_error(&Value::Null, PARSE_ERROR, "Parse error"),
        );
        return;
    };
    let Some(id) = value.get("id").cloned() else {
        // A notification (or a batch, which carries no method either).
        if value.is_array() || method.is_empty() {
            write_rpc(
                stream,
                request.sse,
                &[],
                &rpc_error(&Value::Null, INVALID_REQUEST, "Invalid request"),
            );
            return;
        }
        let status = match method.as_str() {
            "notifications/initialized" => {
                if let Some(session) = session {
                    lock(sessions).insert(session.to_owned(), true);
                }
                202
            }
            "notifications/cancelled" => 202,
            _ => 204,
        };
        let _ = write_response(stream, status, "", &[], b"");
        return;
    };
    if method.is_empty() {
        write_rpc(
            stream,
            request.sse,
            &[],
            &rpc_error(&id, INVALID_REQUEST, "Invalid request"),
        );
        return;
    }
    if !initialized {
        write_rpc(
            stream,
            request.sse,
            &[],
            &rpc_error(&id, INVALID_REQUEST, "The session is not initialized"),
        );
        return;
    }
    let params = value.get("params").cloned().unwrap_or_else(|| json!({}));
    let owner = |method| OwnerWork {
        stream: stream.try_clone().expect("cloned stream"),
        id: id.clone(),
        sse: request.sse,
        method,
    };
    match method.as_str() {
        "initialize" => {
            let requested = params.get("protocolVersion").and_then(Value::as_str);
            let version = requested
                .filter(|v| PROTOCOL_VERSIONS.contains(v))
                .unwrap_or(LATEST_PROTOCOL_VERSION);
            let session = new_session_id();
            lock(sessions).insert(session.clone(), false);
            let result = json!({
                "protocolVersion": version,
                "capabilities": {
                    "tools": {"listChanged": false},
                    "resources": {"subscribe": false, "listChanged": false},
                },
                "serverInfo": {"name": SERVER_NAME, "version": env!("CARGO_PKG_VERSION")},
            });
            let headers = vec![(SESSION_HEADER.to_owned(), session)];
            write_rpc(stream, request.sse, &headers, &rpc_result(&id, result));
        }
        "ping" => write_rpc(stream, request.sse, &[], &rpc_result(&id, json!({}))),
        "tools/list" => {
            queue_tx.send(owner(OwnerMethod::ToolsList));
        }
        "tools/call" => {
            let Some(name) = params.get("name").and_then(Value::as_str) else {
                write_rpc(
                    stream,
                    request.sse,
                    &[],
                    &rpc_error(&id, INVALID_PARAMS, "Missing tool name"),
                );
                return;
            };
            let arguments = params.get("arguments").cloned().unwrap_or(Value::Null);
            queue_tx.send(owner(OwnerMethod::ToolCall {
                name: name.to_owned(),
                arguments,
            }));
        }
        "resources/list" => {
            queue_tx.send(owner(OwnerMethod::ResourcesList));
        }
        "resources/read" => {
            let uri = params
                .get("uri")
                .and_then(Value::as_str)
                .unwrap_or_default()
                .to_owned();
            queue_tx.send(owner(OwnerMethod::ResourcesRead { uri }));
        }
        // No tool runs as a background task, so every task id is unknown.
        "tasks/get" | "tasks/cancel" | "tasks/update" => write_rpc(
            stream,
            request.sse,
            &[],
            &rpc_error(&id, INVALID_PARAMS, "Unknown task"),
        ),
        _ => write_rpc(
            stream,
            request.sse,
            &[],
            &rpc_error(&id, METHOD_NOT_FOUND, "Method not found"),
        ),
    }
}

/// A fresh session id: the epoch nanoseconds and a counter, both in hex.
fn new_session_id() -> String {
    static SESSION_COUNTER: AtomicU64 = AtomicU64::new(0);
    let nanos = UNIX_EPOCH
        .elapsed()
        .map(|elapsed| u64::try_from(elapsed.as_nanos() & u128::from(u64::MAX)).unwrap_or_default())
        .unwrap_or_default();
    let count = SESSION_COUNTER.fetch_add(1, Ordering::Relaxed);
    format!("{nanos:016x}{count:016x}")
}

/// Builds one JSON-RPC result envelope.
fn rpc_result(id: &Value, result: Value) -> Value {
    json!({"jsonrpc": "2.0", "id": id, "result": result})
}

/// Builds one JSON-RPC error envelope.
fn rpc_error(id: &Value, code: i64, message: &str) -> Value {
    json!({"jsonrpc": "2.0", "id": id, "error": {"code": code, "message": message}})
}

/// Writes an HTTP-level error with a JSON error body.
fn http_error(stream: &mut TcpStream, status: u16, headers: &[(String, String)], message: &str) {
    let body = sorted(&json!({"error": message})).to_string();
    let _ = write_response(stream, status, "application/json", headers, body.as_bytes());
}

/// Writes one JSON-RPC response, as one SSE `message` event when the client asked
/// for `text/event-stream` only.
fn write_rpc(
    stream: &mut TcpStream,
    sse: bool,
    extra_headers: &[(String, String)],
    response: &Value,
) {
    let body = serde_json::to_vec(&sorted(response)).unwrap_or_default();
    if sse {
        let mut event = b"event: message\ndata: ".to_vec();
        event.extend_from_slice(&body);
        event.extend_from_slice(b"\n\n");
        let _ = write_response(stream, 200, "text/event-stream", extra_headers, &event);
    } else {
        let _ = write_response(stream, 200, "application/json", extra_headers, &body);
    }
}

/// Writes one HTTP/1.1 response with `Connection: close`.
fn write_response(
    stream: &mut TcpStream,
    status: u16,
    content_type: &str,
    extra_headers: &[(String, String)],
    body: &[u8],
) -> std::io::Result<()> {
    let mut head = format!("HTTP/1.1 {} {}\r\n", status, reason(status));
    for (name, value) in extra_headers {
        head.push_str(&format!("{name}: {value}\r\n"));
    }
    if !content_type.is_empty() {
        head.push_str(&format!("Content-Type: {content_type}\r\n"));
    }
    head.push_str(&format!(
        "Content-Length: {}\r\nConnection: close\r\n\r\n",
        body.len()
    ));
    stream.write_all(head.as_bytes())?;
    stream.write_all(body)?;
    stream.flush()
}

/// The reason phrase of the statuses this transport writes.
const fn reason(status: u16) -> &'static str {
    match status {
        200 => "OK",
        202 => "Accepted",
        204 => "No Content",
        400 => "Bad Request",
        403 => "Forbidden",
        404 => "Not Found",
        405 => "Method Not Allowed",
        413 => "Payload Too Large",
        _ => "Unknown",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server::Server;
    use crate::settings::MCPServerSettings;
    use cw_design::NewDesignOptions;

    fn test_server() -> Server {
        Server::with_design(
            MCPServerSettings {
                enabled: true,
                ..Default::default()
            },
            cw_design::Design::new(NewDesignOptions::default()),
        )
    }

    /// A std `TcpStream` client: the transport closes every connection after the
    /// answer, so each request gets a fresh connection.
    struct Client {
        port: u32,
        stream: Option<TcpStream>,
    }

    type Response = (u16, Vec<(String, String)>, Vec<u8>);

    impl Client {
        const fn connect(port: u32) -> Self {
            Self { port, stream: None }
        }

        fn send(&mut self, request: &[u8]) {
            let stream =
                TcpStream::connect(("127.0.0.1", u16::try_from(self.port).unwrap())).unwrap();
            stream
                .set_read_timeout(Some(Duration::from_secs(5)))
                .unwrap();
            let mut writer = stream.try_clone().unwrap();
            writer.write_all(request).unwrap();
            writer.flush().unwrap();
            self.stream = Some(stream);
        }

        fn host(&self) -> String {
            format!("127.0.0.1:{}", self.port)
        }

        /// A POST with the given extra header lines.
        fn post_with(&mut self, body: &str, session: Option<&str>, extra: &str) {
            let mut request = format!("POST {MCP_PATH} HTTP/1.1\r\nHost: {}\r\n", self.host());
            if let Some(session) = session {
                request.push_str(&format!("{SESSION_HEADER}: {session}\r\n"));
            }
            request.push_str(extra);
            request.push_str(&format!("Content-Length: {}\r\n\r\n{body}", body.len()));
            self.send(request.as_bytes());
        }

        fn post(&mut self, body: &str, session: Option<&str>) {
            self.post_with(
                body,
                session,
                "Content-Type: application/json\r\nAccept: application/json, text/event-stream\r\n",
            );
        }

        fn delete(&mut self, session: Option<&str>) {
            let mut request = format!("DELETE {MCP_PATH} HTTP/1.1\r\nHost: {}\r\n", self.host());
            if let Some(session) = session {
                request.push_str(&format!("{SESSION_HEADER}: {session}\r\n"));
            }
            request.push_str("Content-Length: 0\r\n\r\n");
            self.send(request.as_bytes());
        }

        fn read_response(&mut self) -> Response {
            let stream = self.stream.take().expect("a request was sent");
            let mut reader = BufReader::new(stream);
            let mut line = String::new();
            reader.read_line(&mut line).unwrap();
            let status: u16 = line.split_whitespace().nth(1).unwrap().parse().unwrap();
            let mut headers = Vec::new();
            loop {
                line.clear();
                if reader.read_line(&mut line).unwrap() == 0 || line.trim().is_empty() {
                    break;
                }
                if let Some((name, value)) = line.split_once(':') {
                    headers.push((name.trim().to_lowercase(), value.trim().to_owned()));
                }
            }
            let length: usize = headers
                .iter()
                .find(|(name, _)| name == "content-length")
                .map_or(0, |(_, value)| value.parse().unwrap());
            let mut body = vec![0u8; length];
            reader.read_exact(&mut body).unwrap();
            (status, headers, body)
        }

        fn json(&mut self) -> Value {
            let (status, _, body) = self.read_response();
            assert_eq!(status, 200);
            serde_json::from_slice(&body).unwrap()
        }

        /// `initialize` followed by `notifications/initialized`; returns the session.
        fn open_session(&mut self) -> String {
            self.post(
                r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18"}}"#,
                None,
            );
            let (status, headers, body) = self.read_response();
            assert_eq!(status, 200);
            let value: Value = serde_json::from_slice(&body).unwrap();
            assert_eq!(value["result"]["protocolVersion"], "2025-06-18");
            assert_eq!(
                value["result"]["capabilities"],
                json!({"tools": {"listChanged": false}, "resources": {"subscribe": false, "listChanged": false}})
            );
            assert_eq!(value["result"]["serverInfo"]["name"], SERVER_NAME);
            let session = headers
                .iter()
                .find(|(name, _)| name == "mcp-session-id")
                .expect("session header")
                .1
                .clone();
            self.post(
                r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#,
                Some(&session),
            );
            let (status, _, body) = self.read_response();
            assert_eq!(status, 202);
            assert!(body.is_empty());
            session
        }
    }

    #[test]
    fn poll_returns_at_once_and_the_waker_announces_queued_work() {
        let mut server = test_server();
        let woken = Arc::new(AtomicU64::new(0));
        let counter = Arc::clone(&woken);
        server.state.transport.set_waker(Some(Arc::new(move || {
            counter.fetch_add(1, Ordering::SeqCst);
        })));
        let port = server.state.transport.bind(0).unwrap();
        let started = std::time::Instant::now();
        assert_eq!(poll(&mut server), 0);
        assert!(started.elapsed() < HANDOFF_WINDOW);
        let mut client = Client::connect(port);
        let session = client.open_session();
        client.post(
            r#"{"jsonrpc":"2.0","id":4,"method":"tools/list"}"#,
            Some(&session),
        );
        while woken.load(Ordering::SeqCst) == 0 {
            std::thread::yield_now();
        }
        assert_eq!(poll(&mut server), 1);
        assert!(client.json()["result"]["tools"].is_array());
    }

    #[test]
    fn initialize_negotiates_the_protocol_revision() {
        let mut server = test_server();
        let port = server.state.transport.bind(0).unwrap();
        let mut client = Client::connect(port);
        client.post(
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05"}}"#,
            None,
        );
        assert_eq!(client.json()["result"]["protocolVersion"], "2024-11-05");
        client.post(
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"1999-01-01"}}"#,
            None,
        );
        assert_eq!(
            client.json()["result"]["protocolVersion"],
            LATEST_PROTOCOL_VERSION
        );
    }

    #[test]
    fn methods_wait_for_the_initialized_notification() {
        let mut server = test_server();
        let port = server.state.transport.bind(0).unwrap();
        let mut client = Client::connect(port);
        client.post(
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}"#,
            None,
        );
        let (_, headers, _) = client.read_response();
        let session = headers
            .iter()
            .find(|(name, _)| name == "mcp-session-id")
            .unwrap()
            .1
            .clone();
        client.post(
            r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#,
            Some(&session),
        );
        assert_eq!(client.json()["error"]["code"], -32600);
        // `ping` needs neither a session nor the notification.
        client.post(r#"{"jsonrpc":"2.0","id":3,"method":"ping"}"#, None);
        assert_eq!(client.json()["result"], json!({}));
        client.post(
            r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#,
            Some(&session),
        );
        assert_eq!(client.read_response().0, 202);
        client.post(
            r#"{"jsonrpc":"2.0","id":4,"method":"tools/list"}"#,
            Some(&session),
        );
        assert_eq!(pump(&mut server), 1);
        assert_eq!(
            client.json()["result"]["tools"].as_array().unwrap().len(),
            5
        );
    }

    #[test]
    fn tools_list_lists_all_five_sorted_by_name() {
        let mut server = test_server();
        let port = server.state.transport.bind(0).unwrap();
        let mut client = Client::connect(port);
        let session = client.open_session();
        // Every design tool is always listed: no switch narrows the set (§2.5).
        client.post(
            r#"{"jsonrpc":"2.0","id":4,"method":"tools/list"}"#,
            Some(&session),
        );
        assert_eq!(pump(&mut server), 1);
        let value = client.json();
        let tools = value["result"]["tools"].as_array().unwrap();
        let names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
        assert_eq!(
            names,
            [
                "fusion_mcp_create",
                "fusion_mcp_delete",
                "fusion_mcp_execute",
                "fusion_mcp_read",
                "fusion_mcp_update"
            ]
        );
        assert!(tools.iter().all(|t| t["inputSchema"].is_object()));
    }

    #[test]
    fn tools_call_runs_the_advertised_tool() {
        let mut server = test_server();
        let port = server.state.transport.bind(0).unwrap();
        let mut client = Client::connect(port);
        let session = client.open_session();
        client.post(
            r#"{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"fusion_mcp_read","arguments":{"queryType":"timeline"}}}"#,
            Some(&session),
        );
        assert_eq!(pump(&mut server), 1);
        let value = client.json();
        assert!(value["result"].get("isError").is_none());
        let text = value["result"]["content"][0]["text"].as_str().unwrap();
        // Pretty-printed with 4-space indents.
        assert!(text.contains("\n    \""));
        let tool_result: Value = serde_json::from_str(text).unwrap();
        assert!(tool_result.get("error").is_none());
        // The text-command name is not an advertised name: a failed call, not an
        // RPC error.
        client.post(
            r#"{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"MCP.Read","arguments":{}}}"#,
            Some(&session),
        );
        assert_eq!(pump(&mut server), 1);
        let value = client.json();
        assert_eq!(value["result"]["isError"], true);
        // A missing name is an RPC error.
        client.post(
            r#"{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{}}"#,
            Some(&session),
        );
        assert_eq!(client.json()["error"]["code"], -32602);
    }

    #[test]
    fn tool_errors_are_results_but_bad_arguments_fail_the_call() {
        let mut server = test_server();
        // The tool's own error is carried as a successful call (§2.6).
        let value = call_tool(&mut server, "fusion_mcp_read", json!({"queryType": "nope"}));
        assert!(value.get("isError").is_none());
        let text = value["content"][0]["text"].as_str().unwrap();
        assert!(serde_json::from_str::<Value>(text).unwrap()["error"].is_string());
        // Arguments that are not an object fail the call; `null` is the empty object.
        let value = call_tool(&mut server, "fusion_mcp_read", json!([1]));
        assert_eq!(value["isError"], true);
        assert!(value["error"].is_string());
        let value = call_tool(&mut server, "fusion_mcp_delete", Value::Null);
        assert!(value.get("isError").is_none());
    }

    #[test]
    fn image_results_become_image_items() {
        let item = content_item(&json!({
            "type": "image",
            "mimeType": "image/png",
            "base64Data": "AAAA",
            "width": 4,
        }));
        assert_eq!(
            item,
            json!({"type": "image", "data": "AAAA", "mimeType": "image/png"})
        );
        let item = content_item(&json!({"success": true}));
        assert_eq!(item["type"], "text");
    }

    #[test]
    fn session_gate_rejects_missing_and_unknown_sessions() {
        let mut server = test_server();
        let port = server.state.transport.bind(0).unwrap();
        let mut client = Client::connect(port);
        let session = client.open_session();
        client.post(r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#, None);
        let (status, _, body) = client.read_response();
        assert_eq!(status, 400);
        assert!(serde_json::from_slice::<Value>(&body).unwrap()["error"].is_string());
        client.post(
            r#"{"jsonrpc":"2.0","id":3,"method":"tools/list"}"#,
            Some("deadbeefdeadbeef"),
        );
        assert_eq!(client.read_response().0, 404);
        // Notifications pass the same gate.
        client.post(r#"{"jsonrpc":"2.0","method":"notifications/other"}"#, None);
        assert_eq!(client.read_response().0, 400);
        client.post(
            r#"{"jsonrpc":"2.0","method":"notifications/other"}"#,
            Some(&session),
        );
        let (status, _, body) = client.read_response();
        assert_eq!(status, 204);
        assert!(body.is_empty());
        client.post(
            r#"{"jsonrpc":"2.0","method":"notifications/cancelled","params":{"requestId":3}}"#,
            Some(&session),
        );
        assert_eq!(client.read_response().0, 202);
    }

    #[test]
    fn host_origin_and_content_type_checks() {
        let mut server = test_server();
        let port = server.state.transport.bind(0).unwrap();
        let mut client = Client::connect(port);
        let ping = r#"{"jsonrpc":"2.0","id":1,"method":"ping"}"#;
        // `localhost` is not the bound host.
        client.send(
            format!(
                "POST {MCP_PATH} HTTP/1.1\r\nHost: localhost:{port}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{ping}",
                ping.len()
            )
            .as_bytes(),
        );
        assert_eq!(client.read_response().0, 403);
        // Any origin is refused without an allowlist.
        client.post_with(
            ping,
            None,
            "Content-Type: application/json\r\nOrigin: http://example.test\r\n",
        );
        assert_eq!(client.read_response().0, 403);
        // A body that is not declared JSON.
        client.post_with(ping, None, "Content-Type: text/plain\r\n");
        assert_eq!(client.read_response().0, 400);
        client.post_with(
            ping,
            None,
            "Content-Type: application/json; charset=utf-8\r\n",
        );
        assert_eq!(client.read_response().0, 200);
    }

    #[test]
    fn oversized_bodies_are_refused() {
        let mut server = test_server();
        let port = server.state.transport.bind(0).unwrap();
        let mut client = Client::connect(port);
        client.send(
            format!(
                "POST {MCP_PATH} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n",
                MAX_BODY + 1
            )
            .as_bytes(),
        );
        assert_eq!(client.read_response().0, 413);
    }

    #[test]
    fn delete_ends_the_session() {
        let mut server = test_server();
        let port = server.state.transport.bind(0).unwrap();
        let mut client = Client::connect(port);
        let session = client.open_session();
        client.delete(None);
        assert_eq!(client.read_response().0, 400);
        client.delete(Some("feedfeed"));
        assert_eq!(client.read_response().0, 404);
        client.delete(Some(&session));
        let (status, _, body) = client.read_response();
        assert_eq!(status, 200);
        assert_eq!(body, b"{}");
        client.post(
            r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#,
            Some(&session),
        );
        assert_eq!(client.read_response().0, 404);
    }

    #[test]
    fn get_unknown_path_unknown_method_batch_and_bad_json() {
        let mut server = test_server();
        let port = server.state.transport.bind(0).unwrap();
        let mut client = Client::connect(port);
        let session = client.open_session();
        client.send(format!("GET /nope HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n\r\n").as_bytes());
        assert_eq!(client.read_response().0, 404);
        client
            .send(format!("GET {MCP_PATH} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n\r\n").as_bytes());
        let (status, headers, body) = client.read_response();
        assert_eq!(status, 405);
        assert!(headers.contains(&("allow".to_owned(), "POST, DELETE, OPTIONS".to_owned())));
        assert!(serde_json::from_slice::<Value>(&body).unwrap()["error"].is_string());
        client.post(
            r#"{"jsonrpc":"2.0","id":2,"method":"nope/list"}"#,
            Some(&session),
        );
        assert_eq!(client.json()["error"]["code"], -32601);
        client.post(
            r#"[{"jsonrpc":"2.0","id":3,"method":"ping"}]"#,
            Some(&session),
        );
        let value = client.json();
        assert_eq!(value["error"]["code"], -32600);
        assert_eq!(value["id"], Value::Null);
        client.post("{not json", Some(&session));
        assert_eq!(client.json()["error"]["code"], -32700);
    }

    #[test]
    fn sse_only_accept_is_answered_with_one_event() {
        let mut server = test_server();
        let port = server.state.transport.bind(0).unwrap();
        let mut client = Client::connect(port);
        client.post_with(
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}"#,
            None,
            "Content-Type: application/json\r\nAccept: text/event-stream\r\n",
        );
        let (status, headers, body) = client.read_response();
        assert_eq!(status, 200);
        assert!(headers.contains(&("content-type".to_owned(), "text/event-stream".to_owned())));
        let text = String::from_utf8_lossy(&body);
        assert!(text.starts_with("event: message\ndata: "));
        assert!(text.ends_with("\n\n"));
        let json: Value =
            serde_json::from_str(text.trim_start_matches("event: message\ndata: ")).unwrap();
        assert!(json["result"]["serverInfo"].is_object());
    }

    #[test]
    fn occupied_port_start_fails() {
        let mut server = Server::new();
        let mut blocker = McpServer::new();
        let occupied = blocker.bind(0).unwrap();
        let on = MCPServerSettings {
            enabled: true,
            port: occupied,
        };
        let events = server.apply_settings(on.clone());
        assert_eq!(
            events,
            vec![crate::settings::ListenerEvent::StartFailed(occupied)]
        );
        assert_eq!(server.state.listener.running_port, None);
        blocker.stop();
        let events = server.apply_settings(on);
        assert_eq!(
            events,
            vec![crate::settings::ListenerEvent::Started(occupied)]
        );
        assert_eq!(server.state.transport.port(), Some(occupied));
    }

    #[test]
    fn live_port_change_stops_and_restarts() {
        let mut first_server = McpServer::new();
        let first = first_server.bind(0).unwrap();
        let mut second_server = McpServer::new();
        let second = second_server.bind(0).unwrap();
        first_server.stop();
        second_server.stop();
        let mut server = Server::new();
        let events = server.apply_settings(MCPServerSettings {
            enabled: true,
            port: first,
        });
        assert_eq!(events, vec![crate::settings::ListenerEvent::Started(first)]);
        let events = server.apply_settings(MCPServerSettings {
            enabled: true,
            port: second,
        });
        assert_eq!(
            events,
            vec![
                crate::settings::ListenerEvent::Stopped,
                crate::settings::ListenerEvent::Started(second)
            ]
        );
        assert_eq!(server.state.transport.port(), Some(second));
        assert!(TcpStream::connect(("127.0.0.1", u16::try_from(first).unwrap())).is_err());
        let mut client = Client::connect(second);
        client.open_session();
        let events = server.apply_settings(MCPServerSettings::default());
        assert_eq!(events, vec![crate::settings::ListenerEvent::Stopped]);
        assert_eq!(server.state.transport.port(), None);
    }

    #[test]
    fn resources_and_the_electronics_tool_follow_the_back_end() {
        let mut server = test_server();
        let port = server.state.transport.bind(0).unwrap();
        let mut client = Client::connect(port);
        let session = client.open_session();
        client.post(
            r#"{"jsonrpc":"2.0","id":2,"method":"resources/list"}"#,
            Some(&session),
        );
        assert_eq!(pump(&mut server), 1);
        assert_eq!(client.json()["result"]["resources"], json!([]));
        server.state.electronics = Some(crate::electronics::electronics_test_backend());
        client.post(
            r#"{"jsonrpc":"2.0","id":3,"method":"resources/list"}"#,
            Some(&session),
        );
        assert_eq!(pump(&mut server), 1);
        let value = client.json();
        let resources = value["result"]["resources"].as_array().unwrap();
        assert_eq!(resources.len(), 61);
        assert_eq!(resources[0]["uri"], electronics::ENTITY_TYPES_URI);
        assert_eq!(resources[1]["uri"], "resource://mcp.electronics_schema_bus");
        client.post(
            r#"{"jsonrpc":"2.0","id":4,"method":"resources/read","params":{"uri":"resource://mcp.electronics_entity_types"}}"#,
            Some(&session),
        );
        assert_eq!(pump(&mut server), 1);
        let value = client.json();
        assert_eq!(
            value["result"]["contents"][0]["mimeType"],
            "application/json"
        );
        let text = value["result"]["contents"][0]["text"].as_str().unwrap();
        assert!(serde_json::from_str::<Value>(text).unwrap()["entity_types"].is_array());
        client.post(
            r#"{"jsonrpc":"2.0","id":5,"method":"resources/read","params":{"uri":"resource://nope"}}"#,
            Some(&session),
        );
        assert_eq!(pump(&mut server), 1);
        assert_eq!(client.json()["error"]["code"], -32602);
        // The electronics tool is listed with the back end and reports its own errors
        // as failed calls (§8.3).
        let names: Vec<String> = tool_catalog(&server).into_iter().map(|t| t.name).collect();
        assert!(names.iter().any(|n| n == "fusion_mcp_electronics_read"));
        assert_eq!(names.len(), 6);
        let value = call_tool(&mut server, "fusion_mcp_electronics_read", json!({}));
        assert_eq!(value["isError"], true);
    }
}
