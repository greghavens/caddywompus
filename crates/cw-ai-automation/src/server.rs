//! The MCP server core (§2): request dispatch, the active-command guard and the
//! result shapes every tool uses.
//!
//! The manager owns the settings, the token cache, the TokenBuffer store and the
//! active design; `dispatch` routes one tool call to its handler. The server URL is
//! `http://127.0.0.1:<port>/mcp` and the listener lifecycle follows the settings
//! (§2.2).
//!
//! Every modifying operation is one undo transaction (§2.6). While another command is
//! active, modifying calls are rejected with `blockReason: ActiveCommandConflict`
//! (§2.6). Read results carry single-object payloads as
//! `{"<prop>": v}`, batch results as `{"results": [...]}` with `entityToken`, list
//! results as `{"<type>": [...]}`, success as `{"success": true, ...}` and failure as
//! `{"error"}` for Read or `{"success": false, "error"}` for the others (§2.6).

use std::sync::{Arc, Mutex};

use serde_json::{Value, json};

use crate::compute::ComputeServer;
use crate::create;
use crate::delete;
use crate::electronics;
use crate::execute;
use crate::geometry::GeometrySeam;
use crate::read;
use crate::registry;
use crate::screenshot::GraphicsView;
use crate::settings::{ListenerAction, ListenerEvent, ListenerState, MCPServerSettings};
use crate::tokens::{TokenBufferStore, TokenCache};
use crate::transport::McpServer;
use crate::update;
use cw_design::Document;

/// What blocks a call: the reason string is what the wire carries (§2.6).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BlockReason {
    /// Another command holds the design (§2.6).
    ActiveCommandConflict,
}

impl BlockReason {
    /// The wire string for the reason.
    #[must_use]
    pub const fn wire(&self) -> &'static str {
        match self {
            Self::ActiveCommandConflict => "ActiveCommandConflict",
        }
    }
}

/// The shared server state behind the tool handlers (§2). The seam fields are trait
/// objects without a `Debug` bound, so the state prints its own summary.
#[derive(Default)]
pub struct ServerState {
    /// The active local design and its document (§2.6, §7.2); tools act on it.
    pub design: Option<Arc<Mutex<Document>>>,
    /// The measurement seam for the geometry Read queries (§3.2, §3.3); `None` until
    /// a geometry kernel is attached.
    pub geometry: Option<Arc<dyn GeometrySeam>>,
    /// The graphics-view seam for the `screenshot` Read query (§3.10); `None` until a
    /// graphics view is present. The capture mutates the camera, so the seam is
    /// held by value, not behind a shared reference.
    pub graphics: Option<Box<dyn GraphicsView>>,
    /// The open electronics document the electronics tool and its resources read
    /// (§8): the active document when it is electronics, otherwise the first open
    /// electronics document; `None` when none is open.
    pub electronics: Option<Box<dyn electronics::ElectronicsBackend>>,
    /// The handle cache (§2.6).
    pub tokens: TokenCache,
    /// The server-side TokenBuffers (§3.5).
    pub buffers: TokenBufferStore,
    /// The listener lifecycle (§2.2).
    pub listener: ListenerState,
    /// The local MCP HTTP transport (§2.3): the listener, the sessions and the
    /// owner-work queue; the settings apply starts and stops it (§2.2).
    pub transport: McpServer,
    /// Whether another command currently holds the design (§2.6).
    pub active_command: bool,
    /// The design compute server: its options, switches and text commands (§12).
    pub compute: ComputeServer,
    /// The scripting layer the Execute `script` type runs scripts in (§7.1).
    pub scripting: Option<Box<dyn execute::ScriptRuntime>>,
    /// The scripting API catalog the `apiDocumentation` query searches (§3.8), supplied
    /// by the scripting host.
    pub api_catalog: crate::apidoc::ApiCatalog,
    /// The number of undone transactions that can be redone (§5.10): an undo adds one,
    /// a redo takes one, and any new transaction clears the redo history.
    pub redo_depth: usize,
}

/// The MCP server core: dispatches tool calls and owns the shared state (§2).
pub struct Server {
    /// The persisted settings (§2.2).
    pub settings: MCPServerSettings,
    /// The shared state the handlers work on.
    pub state: ServerState,
}

impl std::fmt::Debug for ServerState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        // The seam trait objects carry no Debug bound; they print their presence only.
        f.debug_struct("ServerState")
            .field("design", &self.design.is_some())
            .field("geometry", &self.geometry.is_some())
            .field("graphics", &self.graphics.is_some())
            .field("electronics", &self.electronics.is_some())
            .field("tokens", &self.tokens.len())
            .field("buffers", &self.buffers.len())
            .field("listener", &self.listener)
            .field("transport", &self.transport)
            .field("active_command", &self.active_command)
            .field("compute", &self.compute)
            .field("scripting", &self.scripting.is_some())
            .field("redo_depth", &self.redo_depth)
            .finish()
    }
}

impl std::fmt::Debug for Server {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Server")
            .field("settings", &self.settings)
            .field("state", &self.state)
            .finish()
    }
}

impl Default for Server {
    fn default() -> Self {
        Self::new()
    }
}

impl Server {
    /// A server with default settings (off, port 27182) (§2.2).
    #[must_use]
    pub fn new() -> Self {
        Self {
            settings: MCPServerSettings::default(),
            state: ServerState::default(),
        }
    }

    /// A server bound to `settings`, with `design` as the active design wrapped in a
    /// new, unsaved document (§7.2).
    // cw-design types are not `Send`/`Sync` (interior mutability); the server is a
    // single-process local MCP server, so the shared state stays on one thread.
    #[allow(clippy::arc_with_non_send_sync)]
    #[must_use]
    pub fn with_design(settings: MCPServerSettings, design: cw_design::Design) -> Self {
        Self {
            settings,
            state: ServerState {
                design: Some(Arc::new(Mutex::new(Document::new(design)))),
                ..Default::default()
            },
        }
    }

    /// The shared state, for the tool handlers.
    #[must_use]
    pub const fn state(&self) -> &ServerState {
        &self.state
    }

    /// The shared state mutably.
    pub fn state_mut(&mut self) -> &mut ServerState {
        &mut self.state
    }

    /// Whether a modifying call may run (§2.6): no other command holds the design.
    /// The server-running check is the transport's (§2.2): the listener only runs
    /// while the settings are on, and the text-command path (§2.4, §15.4) needs no
    /// listener.
    fn guard(&self) -> Result<(), BlockReason> {
        if self.state.active_command {
            return Err(BlockReason::ActiveCommandConflict);
        }
        Ok(())
    }

    /// Applies the settings to the listener (§2.2): the transport (§2.3) starts and
    /// stops with the listener; a start that fails (an occupied port, for one) is
    /// reported as `ListenerEvent::StartFailed`.
    pub fn apply_settings(&mut self, settings: MCPServerSettings) -> Vec<ListenerEvent> {
        let transport = &mut self.state.transport;
        let events = self.state.listener.apply(&settings, |action| match action {
            ListenerAction::Stop => {
                transport.stop();
                Ok(())
            }
            ListenerAction::Start(port) => transport.bind(port).map(|_| ()).map_err(|_| ()),
        });
        self.settings = settings;
        events
    }

    /// The running server's URL, `http://127.0.0.1:<bound port>/mcp`; empty when the
    /// listener is stopped (§2.1).
    #[must_use]
    pub fn server_url(&self) -> String {
        self.state
            .transport
            .port()
            .map(|port| crate::settings::URL_PATTERN.replace("%1", &port.to_string()))
            .unwrap_or_default()
    }

    /// One tool call (§2.6): the tool id and its argument object. Returns the JSON
    /// result the protocol carries.
    pub fn dispatch(&mut self, tool: &str, arguments: &Value) -> Value {
        match tool {
            registry::TOOL_READ => self.read(arguments),
            registry::TOOL_CREATE => self.create(arguments),
            registry::TOOL_UPDATE => self.update(arguments),
            registry::TOOL_DELETE => self.delete(arguments),
            registry::TOOL_EXECUTE => self.execute(arguments),
            electronics::TOOL_ELECTRONICS_READ => self.electronics_read(arguments),
            other => error_value(format!("unknown tool {other}")),
        }
    }

    // Rebuild under the document lock since earlier queued requests can
    // change the geometry. Explicit host backends retain precedence.
    fn geometry_for(
        &self,
        design: &cw_design::Design,
        kind: Option<&str>,
    ) -> Option<Arc<dyn GeometrySeam>> {
        if let Some(custom) = &self.state.geometry {
            return Some(Arc::clone(custom));
        }
        match kind? {
            "volume" | "area" | "length" | "edges" | "centroid" | "similar" | "faces"
            | "bodies" | "edgesByType" | "selectionSets" | "selectionSet" => Some(Arc::new(
                crate::brep_geometry::BrepGeometry::from_design(design),
            )),
            _ => None,
        }
    }

    fn read(&mut self, arguments: &Value) -> Value {
        if arguments.get("queryType").and_then(Value::as_str) == Some("apiDocumentation") {
            return crate::apidoc::run(arguments, &self.state.api_catalog);
        }
        let Some(document) = self.state.design.clone() else {
            return error_value("no active design");
        };
        let document = document.lock().expect("design lock poisoned");
        if arguments.get("queryType").and_then(Value::as_str) == Some("document") {
            return read::document_query(&document, arguments);
        }
        let design = document.design();
        let geometry =
            self.geometry_for(design, arguments.get("queryType").and_then(Value::as_str));
        // The graphics seam (§3.10) is borrowed mutably for the screenshot query; the
        // `Box` derefs to the `dyn GraphicsView` the capture methods need. The seam is
        // 'static-owned, so the borrow carries the `'static` object bound.
        read::run(
            design,
            arguments,
            &mut self.state.tokens,
            &mut self.state.buffers,
            geometry.as_deref(),
            self.state.graphics.as_deref_mut(),
        )
    }

    fn create(&mut self, arguments: &Value) -> Value {
        if let Err(reason) = self.guard() {
            return failure(reason);
        }
        let Some(document) = self.state.design.clone() else {
            return failure_object("no active design");
        };
        let mut document = document.lock().expect("design lock poisoned");
        let before = document.design().undo_labels().len();
        let geometry = self.geometry_for(
            document.design(),
            arguments.get("featureType").and_then(Value::as_str),
        );
        document.design_mut().begin_transaction(LABEL_CREATE);
        let value = create::run_with_geometry(
            document.design_mut(),
            arguments,
            &mut self.state.tokens,
            &self.state.buffers,
            geometry.as_deref(),
        );
        end_transaction(document.design_mut(), value["success"] == true);
        self.track_new_transactions(document.design(), before);
        value
    }

    /// A call that committed a transaction clears the redo history (§5.10).
    fn track_new_transactions(&mut self, design: &cw_design::Design, undo_count_before: usize) {
        if design.undo_labels().len() != undo_count_before {
            self.state.redo_depth = 0;
        }
    }

    fn update(&mut self, arguments: &Value) -> Value {
        if let Err(reason) = self.guard() {
            return failure(reason);
        }
        let Some(document) = self.state.design.clone() else {
            return failure_object("no active design");
        };
        let mut document = document.lock().expect("design lock poisoned");
        let before = document.design().undo_labels().len();
        let feature_type = arguments.get("featureType").and_then(Value::as_str);
        let geometry = self.geometry_for(document.design(), feature_type);
        let grouped = !feature_type.is_some_and(|t| UPDATE_UNGROUPED.contains(&t));
        if grouped {
            document.design_mut().begin_transaction(LABEL_UPDATE);
        }
        let mut value = update::run_with_geometry(
            document.design_mut(),
            arguments,
            &mut self.state.tokens,
            &self.state.buffers,
            geometry.as_deref(),
        );
        // The update tool keeps what a call did whether or not it succeeded.
        if grouped {
            end_transaction(document.design_mut(), true);
        }
        // §5.10: `canRedo` reports the redo history after the call.
        match arguments.get("featureType").and_then(Value::as_str) {
            Some("undo") => {
                if value["success"] == true {
                    self.state.redo_depth += 1;
                }
                value["canRedo"] = json!(self.state.redo_depth > 0);
            }
            Some("redo") => {
                if value["success"] == true {
                    self.state.redo_depth = self.state.redo_depth.saturating_sub(1);
                }
                value["canRedo"] = json!(self.state.redo_depth > 0);
            }
            _ => self.track_new_transactions(document.design(), before),
        }
        value
    }

    fn delete(&mut self, arguments: &Value) -> Value {
        if let Err(reason) = self.guard() {
            return failure(reason);
        }
        let Some(document) = self.state.design.clone() else {
            return failure_object("no active design");
        };
        let mut document = document.lock().expect("design lock poisoned");
        let before = document.design().undo_labels().len();
        // The delete tool keeps what a call did whether or not it succeeded.
        document.design_mut().begin_transaction(LABEL_DELETE);
        let value = delete::run(document.design_mut(), arguments);
        end_transaction(document.design_mut(), true);
        self.track_new_transactions(document.design(), before);
        value
    }

    fn execute(&mut self, arguments: &Value) -> Value {
        // §7.1: `readOnly: true` lifts the interactive command check; the other
        // modifying calls stay blocked while a command holds the design.
        let read_only_script = arguments.get("featureType").and_then(Value::as_str)
            == Some("script")
            && arguments
                .pointer("/object/readOnly")
                .and_then(Value::as_bool)
                .unwrap_or(false);
        if self.state.active_command && !read_only_script {
            return failure(BlockReason::ActiveCommandConflict);
        }
        let Some(document) = self.state.design.clone() else {
            return failure_object("no active design");
        };
        let mut document = document.lock().expect("design lock poisoned");
        let grouped = !arguments
            .get("featureType")
            .and_then(Value::as_str)
            .is_some_and(|t| EXECUTE_UNGROUPED.contains(&t));
        if grouped {
            document.design_mut().begin_transaction(LABEL_EXECUTE);
        }
        let value = execute::run(
            &mut document,
            arguments,
            self.state.scripting.as_deref_mut(),
        );
        if grouped {
            end_transaction(document.design_mut(), value["success"] == true);
        }
        // §7.2: a successful close releases the active design.
        if value["success"] == true
            && arguments.get("featureType").and_then(Value::as_str) == Some("document")
            && arguments
                .pointer("/object/operation")
                .and_then(Value::as_str)
                == Some("close")
        {
            self.state.design = None;
        }
        value
    }

    /// The electronics tool (§8): it reads the open electronics document.
    fn electronics_read(&mut self, arguments: &Value) -> Value {
        electronics::run_tool(arguments, self.state.electronics.as_deref())
    }
}

/// The undo labels of the modifying tools: each call is one undo step.
const LABEL_CREATE: &str = "MCP Create";
/// See [`LABEL_CREATE`].
const LABEL_UPDATE: &str = "MCP Update";
/// See [`LABEL_CREATE`].
const LABEL_DELETE: &str = "MCP Delete";
/// See [`LABEL_CREATE`].
const LABEL_EXECUTE: &str = "MCP Execute";

/// The update types that run outside the call's transaction: the component operations
/// keep their own, and undo and redo act on the history itself.
const UPDATE_UNGROUPED: [&str; 5] = [
    "replaceComponent",
    "componentDelete",
    "componentInsert",
    "undo",
    "redo",
];

/// The execute types that run outside the call's transaction.
const EXECUTE_UNGROUPED: [&str; 6] = [
    "document",
    "purchase",
    "editImage",
    "generatePowerpoint",
    "powerpointSchema",
    "previewImage",
];

/// Ends a tool call's transaction: kept when `keep`, otherwise withdrawn.
fn end_transaction(design: &mut cw_design::Design, keep: bool) {
    if keep {
        design.commit_transaction();
    } else {
        // A history that no longer replays leaves the design as the call left it; the
        // call's own failure is what the caller is told.
        let _ = design.abort_transaction();
    }
}

/// The failure shape Read uses (§2.6).
#[must_use]
pub fn error_value(error: impl Into<String>) -> Value {
    json!({"error": error.into()})
}

/// The failure shape the other tools use (§2.6).
#[must_use]
pub fn failure(reason: BlockReason) -> Value {
    failure_object(reason.wire())
}

/// The failure shape the other tools use, from a wire string.
#[must_use]
pub fn failure_object(error: impl Into<String>) -> Value {
    json!({"success": false, "error": error.into()})
}

/// The success shape the other tools use (§2.6).
#[must_use]
pub fn success(message: impl Into<String>) -> Value {
    json!({"success": true, "message": message.into()})
}

/// The active-command flag around one handler run (§2.6): while the closure runs the
/// server reports an active command; afterwards the flag returns to false.
#[must_use]
pub fn guard_run(state: &mut ServerState, run: impl FnOnce() -> Value) -> Value {
    state.active_command = true;
    let value = run();
    state.active_command = false;
    value
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::NewDesignOptions;

    fn test_server() -> Server {
        let mut server = Server::with_design(
            MCPServerSettings {
                enabled: true,
                ..Default::default()
            },
            cw_design::Design::new(NewDesignOptions::default()),
        );
        // The manager reports a running URL when the server is on (§2.2).
        server.state.listener.running_port = Some(server.settings.port);
        server
    }

    #[test]
    fn read_rebuilds_measurements_after_design_changes() {
        use cw_design::geometry::{PrimitiveShape, SketchPlane};
        let mut server = test_server();
        let doc = server.state.design.clone().unwrap();
        for n in 0..=2 {
            if n > 0 {
                doc.lock()
                    .unwrap()
                    .design_mut()
                    .add_primitive(
                        PrimitiveShape::Box,
                        SketchPlane::XY,
                        &["2 cm", "3 cm", "4 cm"],
                        3,
                    )
                    .unwrap();
            }
            let volume = server.dispatch(registry::TOOL_READ, &json!({"queryType":"volume"}));
            assert!((volume["volume"].as_f64().unwrap() - 24. * n as f64).abs() < 1e-8);
            let list = server.dispatch(registry::TOOL_READ, &json!({"queryType":"bodies"}));
            assert_eq!(list["bodies"].as_array().unwrap().len(), n);
            if n > 0 {
                let token = &list["bodies"][0]["entityToken"];
                let single = server.dispatch(
                    registry::TOOL_READ,
                    &json!({"queryType":"volume","entityToken":token}),
                );
                assert!((single["volume"].as_f64().unwrap() - 24.).abs() < 1e-8);
            }
        }
    }

    #[test]
    fn dispatch_unknown_tool_errors() {
        let mut server = test_server();
        let value = server.dispatch("MCP.Nope", &json!({}));
        assert_eq!(value["error"], "unknown tool MCP.Nope");
    }

    #[test]
    fn dispatch_runs_with_the_listener_off() {
        // §2.6: the ServerNotRunning gate is the transport's (§2.2); dispatch — and
        // with it the text-command path (§2.4, §15.4) — runs with the listener off,
        // so the call reaches the design check instead.
        let mut server = Server::new();
        let value = server.dispatch(registry::TOOL_DELETE, &json!({"featureNames": []}));
        assert_ne!(value["error"], "MCPServerNotRunning");
        assert_eq!(value["error"], "no active design");
    }

    #[test]
    fn active_command_conflicts_block_modifying_calls() {
        let mut server = test_server();
        server.state.active_command = true;
        let value = server.dispatch(registry::TOOL_DELETE, &json!({"featureNames": []}));
        assert_eq!(value["success"], false);
        assert_eq!(value["error"], "ActiveCommandConflict");
        // Read is not blocked by the guard (§2.6: the guard applies to modifying ops).
        let value = server.dispatch(registry::TOOL_READ, &json!({"queryType": "timeline"}));
        assert!(value.get("error").is_none() || value["error"].is_null() || value["error"] == "");
    }

    #[test]
    fn guard_run_clears_the_flag() {
        let mut state = ServerState::default();
        let value = guard_run(&mut state, || json!({"ok": true}));
        assert_eq!(value, json!({"ok": true}));
        assert!(!state.active_command);
    }

    #[test]
    fn wire_strings_match_the_spec() {
        assert_eq!(
            BlockReason::ActiveCommandConflict.wire(),
            "ActiveCommandConflict"
        );
    }

    #[test]
    fn read_only_script_lifts_the_command_gate() {
        let mut server = test_server();
        server.state.active_command = true;
        // readOnly: true lifts the interactive command check (§7.1): the call reaches
        // the script runtime instead of the conflict.
        let value = server.dispatch(
            registry::TOOL_EXECUTE,
            &json!({
                "featureType": "script",
                "object": {"script": "def run(_context: str):\n    pass", "readOnly": true}
            }),
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("no scripting runtime")
        );
        // Without the flag, the conflict blocks the call (§2.6).
        let value = server.dispatch(
            registry::TOOL_EXECUTE,
            &json!({"featureType": "script", "object": {"script": "def run(_context: str):\n    pass"}}),
        );
        assert_eq!(value["error"], "ActiveCommandConflict");
    }

    #[test]
    fn undo_and_redo_report_the_redo_history() {
        let mut server = test_server();
        let created = server.dispatch(
            registry::TOOL_CREATE,
            &json!({"featureType": "box", "object": {"length": "10cm", "width": "10cm", "height": "10cm"}}),
        );
        assert_eq!(created["success"], true, "{created}");
        let value = server.dispatch(registry::TOOL_UPDATE, &json!({"featureType": "undo"}));
        assert_eq!(value["success"], true);
        assert_eq!(value["canRedo"], true);
        // The call was one undo step: its sketches, extrude and dimensions all go.
        {
            let document = server.state.design.clone().unwrap();
            let document = document.lock().unwrap();
            assert!(document.design().entries().is_empty());
            assert_eq!(value["canUndo"], false);
        }
        let value = server.dispatch(registry::TOOL_UPDATE, &json!({"featureType": "redo"}));
        assert_eq!(value["success"], true);
        assert_eq!(value["canRedo"], false);
        assert_eq!(value["canUndo"], true);
        // Nothing left to redo: a failure with the unchanged state.
        let value = server.dispatch(registry::TOOL_UPDATE, &json!({"featureType": "redo"}));
        assert_eq!(value["success"], false);
        assert_eq!(value["canRedo"], false);
        assert_eq!(value["canUndo"], true);
        // A new transaction after an undo clears the redo history.
        server.dispatch(registry::TOOL_UPDATE, &json!({"featureType": "undo"}));
        server.dispatch(
            registry::TOOL_CREATE,
            &json!({"featureType": "box", "object": {"length": "5cm", "width": "5cm", "height": "5cm"}}),
        );
        let value = server.dispatch(registry::TOOL_UPDATE, &json!({"featureType": "redo"}));
        assert_eq!(value["canRedo"], false);
    }

    #[test]
    fn open_documents_query_lists_the_active_document() {
        let mut server = test_server();
        let value = server.dispatch(
            registry::TOOL_READ,
            &json!({"queryType": "document", "operation": "open"}),
        );
        let entry = &value["results"][0];
        assert_eq!(entry["name"], "Untitled");
        assert_eq!(entry["isActive"], true);
        assert_eq!(entry["isSaved"], false);
        assert_eq!(entry["isModified"], false);
        // A never-saved document has no id.
        assert!(entry.get("id").is_none());
    }

    #[test]
    fn successful_close_releases_the_design() {
        let mut server = test_server();
        // A clean document closes without confirmation (§7.2).
        let value = server.dispatch(
            registry::TOOL_EXECUTE,
            &json!({"featureType": "document", "object": {"operation": "close"}}),
        );
        assert_eq!(value["success"], true);
        assert!(server.state.design.is_none());
        // A later call reports the missing design.
        let value = server.dispatch(registry::TOOL_DELETE, &json!({"featureNames": []}));
        assert_eq!(value["error"], "no active design");
    }
}
