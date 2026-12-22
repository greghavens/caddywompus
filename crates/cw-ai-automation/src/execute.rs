//! The Execute tool (§7): `script` runs a source text through the Python or TypeScript
//! runtime (§7.1); `document` opens, closes and saves the active document (§7.2); the
//! store and media types (`purchase`, `editImage`, `generatePowerpoint`,
//! `powerpointSchema`, `previewImage`) are cloud features and excluded (§7.3, §7.4,
//! §1.5).
//!
//! Input: `{"featureType": <enum>, "object": {...}}`, both required, with every type
//! open to every caller (§7). The script runtimes (module set, API globals,
//! TypeScript transpilation) live in the scripting layer, which the server reaches
//! through [`ScriptRuntime`]; this entry point checks the arguments, completes the
//! program, and turns what the run wrote into the tool result.

use serde_json::{Map, Value, json};

use cw_design::Document;

use crate::server::failure_object;

/// The `featureType` enum (§7).
pub const EXECUTE_FEATURE_TYPES: [&str; 7] = [
    "script",
    "document",
    "purchase",
    "editImage",
    "generatePowerpoint",
    "powerpointSchema",
    "previewImage",
];

/// The output budget of a script call (§7.1): 1 MiB, counted in UTF-8 bytes.
pub const OUTPUT_BUDGET_BYTES: usize = 1024 * 1024;

/// The line that ends output cut at the budget (§7.1).
pub const TRUNCATION_MARKER: &str = "\n[output cut: more than 1 MiB was written]";

/// The error a failed TypeScript run reports when it gave no text of its own (§7.1).
pub const SCRIPT_FAILED: &str = "The script failed.";

/// The script languages (§7.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScriptLanguage {
    /// Python: the source is completed into a program that calls `run(None)`.
    Python,
    /// TypeScript: the source runs as written; the runtime prints its JSON report.
    TypeScript,
}

/// What one script run wrote and whether the run command reported success (§7.1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScriptRun {
    /// Everything the run wrote, as text.
    pub output: String,
    /// Whether the run command reported success.
    pub succeeded: bool,
}

/// The scripting layer (§7.1): it runs one program text in one language, the way the
/// script run text commands do, under the `mcp` script id.
pub trait ScriptRuntime {
    /// Runs `program`; `read_only` makes design modifications through the API fail.
    /// `Err` carries the reason the program could not be handed to the runtime (the
    /// script file could not be written).
    fn run(
        &mut self,
        language: ScriptLanguage,
        program: &str,
        read_only: bool,
    ) -> Result<ScriptRun, String>;
}

/// The Python program for a source (§7.1): a preamble that caps each of the standard
/// output and error streams at [`OUTPUT_BUDGET_BYTES`], the source, then a call of
/// `run(None)`.
#[must_use]
pub fn python_program(source: &str) -> String {
    format!("{}{source}\nrun(None)", python_preamble())
}

/// The preamble of every Python program (§7.1). Each of standard output and standard
/// error gets its own budget: every write drops NUL characters and is counted in UTF-8
/// bytes (invalid sequences replaced); a write that would pass the budget is dropped
/// whole and returns 0, and the first such write emits the truncation marker.
#[must_use]
pub fn python_preamble() -> String {
    let marker = TRUNCATION_MARKER.replace('\n', "\\n");
    format!(
        "import sys as _cw_sys\n\
class _CwCappedStream:\n\
    _LIMIT = {OUTPUT_BUDGET_BYTES}\n\
    def __init__(self, inner):\n\
        self._inner = inner\n\
        self._count = 0\n\
        self._cut = False\n\
    def write(self, text):\n\
        if isinstance(text, bytes):\n\
            text = text.decode('utf-8', errors='replace')\n\
        text = text.replace('\\x00', '')\n\
        data = text.encode('utf-8', errors='replace')\n\
        text = data.decode('utf-8', errors='replace')\n\
        if self._count + len(data) > self._LIMIT:\n\
            if not self._cut:\n\
                self._inner.write('{marker}\\n')\n\
                self._cut = True\n\
            return 0\n\
        self._count += len(data)\n\
        return self._inner.write(text)\n\
    def flush(self):\n\
        return self._inner.flush()\n\
    def __getattr__(self, name):\n\
        return getattr(self._inner, name)\n\
_cw_sys.stdout = _CwCappedStream(_cw_sys.stdout)\n\
_cw_sys.stderr = _CwCappedStream(_cw_sys.stderr)\n"
    )
}

/// Drops NUL characters (§7.1).
fn strip_nul(text: &str) -> String {
    text.replace('\0', "")
}

/// Cuts a text longer than the budget so that the text plus the marker is exactly the
/// budget, then appends the marker (§7.1). The cut lands on a character boundary.
fn cut_to_budget(text: &mut String) {
    if text.len() > OUTPUT_BUDGET_BYTES {
        let mut keep = OUTPUT_BUDGET_BYTES - TRUNCATION_MARKER.len();
        while !text.is_char_boundary(keep) {
            keep -= 1;
        }
        text.truncate(keep);
        text.push_str(TRUNCATION_MARKER);
    }
}

/// The shared budget of a TypeScript result (§7.1): when the message plus the compact
/// JSON of `result` pass the budget, the message is cut and ends with the marker, and
/// `result` is dropped.
fn share_budget(message: &mut String, extra: &mut Map<String, Value>) {
    let result_len = extra.get("result").map_or(0, |r| r.to_string().len());
    if message.len() + result_len > OUTPUT_BUDGET_BYTES {
        let mut keep = (OUTPUT_BUDGET_BYTES - TRUNCATION_MARKER.len()).min(message.len());
        while !message.is_char_boundary(keep) {
            keep -= 1;
        }
        message.truncate(keep);
        message.push_str(TRUNCATION_MARKER);
        extra.remove("result");
    }
}

/// The tool result of a Python run (§7.1): the output, NULs dropped and cut at the
/// budget, as the message or, on failure, as the error.
#[must_use]
pub fn python_result(run: &ScriptRun) -> Value {
    let mut text = strip_nul(&run.output);
    cut_to_budget(&mut text);
    if run.succeeded {
        crate::server::success(text)
    } else {
        failure_object(text)
    }
}

/// The tool result of a TypeScript run (§7.1). The output is read as the runtime's
/// JSON report: `logs` (its string lines joined by newlines) is the message, `result`
/// (a string as is, anything else as compact JSON) is appended to the message on its
/// own line and also returned as `result`, and `success: false` or a failed run makes
/// the call fail with the report's string `error`, else the raw output, else
/// [`SCRIPT_FAILED`]. Output that is not JSON is the message itself on success.
#[must_use]
pub fn typescript_result(run: &ScriptRun) -> Value {
    let report = serde_json::from_str::<Value>(&run.output).ok();
    let reported_failure = report
        .as_ref()
        .and_then(|r| r.get("success"))
        .and_then(Value::as_bool)
        == Some(false);
    let failed = !run.succeeded || reported_failure;
    if failed {
        let error = report
            .as_ref()
            .and_then(|r| r.get("error"))
            .and_then(Value::as_str)
            .map(str::to_owned)
            .unwrap_or_else(|| {
                if run.output.is_empty() {
                    SCRIPT_FAILED.to_owned()
                } else {
                    run.output.clone()
                }
            });
        return failure_object(strip_nul(&error));
    }
    let mut extra = Map::new();
    let mut message = match &report {
        None => run.output.clone(),
        Some(report) => {
            let mut message = report
                .get("logs")
                .and_then(Value::as_array)
                .map(|lines| {
                    lines
                        .iter()
                        .filter_map(Value::as_str)
                        .collect::<Vec<_>>()
                        .join("\n")
                })
                .unwrap_or_default();
            if let Some(result) = report.get("result") {
                extra.insert("result".to_owned(), result.clone());
                let text = strip_nul(&match result {
                    Value::String(text) => text.clone(),
                    other => other.to_string(),
                });
                if !text.is_empty() {
                    if !message.is_empty() {
                        message.push('\n');
                    }
                    message.push_str(&text);
                }
            }
            message
        }
    };
    message = strip_nul(&message);
    share_budget(&mut message, &mut extra);
    if extra.is_empty() {
        return crate::server::success(message);
    }
    let mut value = Map::new();
    value.insert("success".to_owned(), Value::Bool(true));
    if !message.is_empty() {
        value.insert("message".to_owned(), Value::String(message));
    }
    value.extend(extra);
    Value::Object(value)
}

/// Runs one Execute call (§7).
pub fn run(
    document: &mut Document,
    args: &Value,
    runtime: Option<&mut (dyn ScriptRuntime + 'static)>,
) -> Value {
    let Some(feature_type) = args.get("featureType").and_then(Value::as_str) else {
        return failure_object("missing required property featureType");
    };
    if !EXECUTE_FEATURE_TYPES.contains(&feature_type) {
        return failure_object(format!("unknown featureType {feature_type}"));
    }
    let object = match args.get("object").and_then(Value::as_object) {
        Some(map) => map.clone(),
        None => return failure_object("missing required property object"),
    };
    match feature_type {
        "script" => script(&object, runtime),
        "document" => document_operation(document, &object),
        // §7.3: cloud features, excluded (§1.5).
        "purchase" | "editImage" | "generatePowerpoint" | "powerpointSchema" => failure_object(
            format!("{feature_type} is a cloud feature and is excluded (§1.5)"),
        ),
        // §7.4: the URL-based operation is cloud (excluded, §1.5).
        "previewImage" => {
            failure_object("previewImage is URL-based (cloud) and is excluded (§1.5)")
        }
        _ => unreachable!("featureType checked against EXECUTE_FEATURE_TYPES"),
    }
}

/// §7.1: the script entry point. `object.script` is required; `object.language`
/// (lower-cased, default `python`) must be a string naming `python` or `typescript`.
fn script(
    object: &Map<String, Value>,
    runtime: Option<&mut (dyn ScriptRuntime + 'static)>,
) -> Value {
    let Some(source) = object.get("script") else {
        return failure_object("object.script is required");
    };
    let Some(source) = source.as_str() else {
        return failure_object("object.script must be a string");
    };
    let language = match object.get("language") {
        None => ScriptLanguage::Python,
        Some(Value::String(name)) => match name.to_lowercase().as_str() {
            "python" => ScriptLanguage::Python,
            "typescript" => ScriptLanguage::TypeScript,
            _ => return failure_object("object.language must be python or typescript"),
        },
        Some(_) => return failure_object("object.language must be a string"),
    };
    let Some(runtime) = runtime else {
        return failure_object("script execution is unavailable: no scripting runtime is attached");
    };
    // `readOnly: true` lifts the interactive command gate (§7.1, enforced by the
    // server) and makes design modifications through the API fail.
    let read_only = object
        .get("readOnly")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let program = match language {
        ScriptLanguage::Python => python_program(source),
        ScriptLanguage::TypeScript => source.to_owned(),
    };
    match runtime.run(language, &program, read_only) {
        Err(reason) => failure_object(reason),
        Ok(run) => match language {
            ScriptLanguage::Python => python_result(&run),
            ScriptLanguage::TypeScript => typescript_result(&run),
        },
    }
}

/// §7.2: the document operations.
fn document_operation(document: &mut Document, object: &Map<String, Value>) -> Value {
    let Some(operation) = object.get("operation").and_then(Value::as_str) else {
        return failure_object("missing required property operation");
    };
    match operation {
        // Open takes a cloud `fileId` (§7.2): excluded (§1.5).
        "open" => failure_object("document open is a cloud feature and is excluded (§1.5)"),
        "close" => close(document, object),
        "save" => save(document),
        other => failure_object(format!("unknown document operation {other}")),
    }
}

/// §7.2 close: when the document has unsaved changes and neither confirmation flag is
/// true the tool refuses; non-boolean confirmation fields do not count; the save flag
/// wins when both are true.
fn close(document: &mut Document, object: &Map<String, Value>) -> Value {
    let confirmed = |key: &str| object.get(key).and_then(Value::as_bool).unwrap_or(false);
    let save_and_close = confirmed("userConfirmedSaveAndClose");
    let close_without_save = confirmed("userConfirmedCloseWithoutSave");
    if document.is_dirty() && !save_and_close && !close_without_save {
        // The refusal: obtain a decision from the user first (§7.2).
        return failure_object(
            "the document has unsaved changes; confirm save-and-close or close-without-save",
        );
    }
    if save_and_close {
        // The save flag wins (§7.2): save first, and a failed save aborts the close.
        let saved = save(document);
        if saved["success"] != true {
            return saved;
        }
    }
    // The close itself: the server releases the active design (the wire shape carries
    // `operation` so the server can do it); the upload of the saved version is cloud.
    json!({
        "success": true,
        "message": "Closed the document.",
        "operation": "close",
    })
}

/// §7.2 save: a never-saved document returns an error requiring an initial user save;
/// an unchanged saved document returns a distinct error; otherwise the local write runs
/// (a successful write clears the modified flag and adds a version to the `.c3d` file;
/// the hub upload is cloud, excluded).
fn save(document: &mut Document) -> Value {
    if document.path().is_none() {
        return failure_object("the document has never been saved; perform an initial save");
    }
    if !document.is_dirty() {
        return failure_object("the document has no changes to save");
    }
    match document.save("MCP Execute save") {
        Ok(version) => json!({
            "success": true,
            "message": format!("Saved the document as version {version}."),
            "version": version,
        }),
        Err(error) => failure_object(format!("the save failed: {error}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::{Design, NewDesignOptions};

    fn exec(document: &mut Document, args: &Value) -> Value {
        run(document, args, None)
    }

    fn document() -> Document {
        Document::new(Design::new(NewDesignOptions::default()))
    }

    #[test]
    fn type_list_matches_the_schema() {
        assert_eq!(EXECUTE_FEATURE_TYPES.len(), 7);
    }

    #[test]
    fn missing_feature_type_errors() {
        let value = exec(&mut document(), &json!({}));
        assert_eq!(value["error"], "missing required property featureType");
    }

    #[test]
    fn unknown_feature_type_errors() {
        let value = exec(
            &mut document(),
            &json!({"featureType": "nope", "object": {}}),
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("unknown featureType")
        );
    }

    #[test]
    fn missing_object_errors() {
        let value = exec(&mut document(), &json!({"featureType": "script"}));
        assert_eq!(value["error"], "missing required property object");
    }

    #[test]
    fn script_checks_source_then_language() {
        let doc = &mut document();
        let value = exec(doc, &json!({"featureType": "script", "object": {}}));
        assert_eq!(value["error"], "object.script is required");
        let value = exec(
            doc,
            &json!({"featureType": "script", "object": {"script": 1}}),
        );
        assert_eq!(value["error"], "object.script must be a string");
        let value = exec(
            doc,
            &json!({"featureType": "script", "object": {"script": "x", "language": 3}}),
        );
        assert_eq!(value["error"], "object.language must be a string");
        let value = exec(
            doc,
            &json!({"featureType": "script", "object": {"script": "x", "language": "ruby"}}),
        );
        assert_eq!(
            value["error"],
            "object.language must be python or typescript"
        );
    }

    #[derive(Default)]
    struct FakeRuntime {
        runs: Vec<(ScriptLanguage, String, bool)>,
        reply: Option<ScriptRun>,
    }

    impl ScriptRuntime for FakeRuntime {
        fn run(
            &mut self,
            language: ScriptLanguage,
            program: &str,
            read_only: bool,
        ) -> Result<ScriptRun, String> {
            self.runs.push((language, program.to_owned(), read_only));
            self.reply.clone().ok_or_else(|| "no file".to_owned())
        }
    }

    #[test]
    fn python_runs_the_completed_program_and_reports_its_output() {
        let mut runtime = FakeRuntime {
            reply: Some(ScriptRun {
                output: "a\0b".to_owned(),
                succeeded: true,
            }),
            ..FakeRuntime::default()
        };
        let value = run(
            &mut document(),
            &json!({"featureType": "script", "object": {"script": "print(1)", "language": "PYTHON"}}),
            Some(&mut runtime),
        );
        assert_eq!(value, json!({"success": true, "message": "ab"}));
        let (language, program, read_only) = &runtime.runs[0];
        assert_eq!(*language, ScriptLanguage::Python);
        assert!(program.starts_with(&python_preamble()));
        assert!(program.ends_with("print(1)\nrun(None)"));
        assert!(!read_only);
        runtime.reply = Some(ScriptRun {
            output: "Traceback".to_owned(),
            succeeded: false,
        });
        let value = run(
            &mut document(),
            &json!({"featureType": "script", "object": {"script": "x", "readOnly": true}}),
            Some(&mut runtime),
        );
        assert_eq!(value, json!({"success": false, "error": "Traceback"}));
        assert!(runtime.runs[1].2);
        // A program that cannot be handed over fails with the runtime's reason.
        runtime.reply = None;
        let value = run(
            &mut document(),
            &json!({"featureType": "script", "object": {"script": "x"}}),
            Some(&mut runtime),
        );
        assert_eq!(value["error"], "no file");
    }

    #[test]
    fn python_output_is_cut_at_the_budget() {
        let run = ScriptRun {
            output: "x".repeat(OUTPUT_BUDGET_BYTES + 10),
            succeeded: true,
        };
        let text = python_result(&run)["message"].as_str().unwrap().to_owned();
        assert_eq!(text.len(), OUTPUT_BUDGET_BYTES);
        assert!(text.ends_with(TRUNCATION_MARKER));
        let exact = ScriptRun {
            output: "x".repeat(OUTPUT_BUDGET_BYTES),
            succeeded: true,
        };
        assert_eq!(
            python_result(&exact)["message"].as_str().unwrap().len(),
            OUTPUT_BUDGET_BYTES
        );
    }

    fn ts(output: &str, succeeded: bool) -> Value {
        typescript_result(&ScriptRun {
            output: output.to_owned(),
            succeeded,
        })
    }

    #[test]
    fn typescript_report_becomes_message_and_result() {
        // Logs only: a message result.
        assert_eq!(
            ts(r#"{"success": true, "logs": ["a", 1, "b"]}"#, true),
            json!({"success": true, "message": "a\nb"})
        );
        // A result is appended to the message and returned as `result`.
        assert_eq!(
            ts(
                r#"{"success": true, "logs": ["a"], "result": {"k": 1}}"#,
                true
            ),
            json!({"success": true, "message": "a\n{\"k\":1}", "result": {"k": 1}})
        );
        assert_eq!(
            ts(r#"{"result": ""}"#, true),
            json!({"success": true, "result": ""})
        );
        // Output that is not JSON is the message.
        assert_eq!(
            ts("plain", true),
            json!({"success": true, "message": "plain"})
        );
    }

    #[test]
    fn typescript_failures_prefer_the_reported_error() {
        assert_eq!(
            ts(
                r#"{"success": false, "error": "boom", "logs": ["a"]}"#,
                true
            ),
            json!({"success": false, "error": "boom"})
        );
        // A failed run without a string error reports the raw output.
        assert_eq!(
            ts(r#"{"error": 5}"#, false),
            json!({"success": false, "error": "{\"error\": 5}"})
        );
        assert_eq!(
            ts("", false),
            json!({"success": false, "error": SCRIPT_FAILED})
        );
    }

    #[test]
    fn typescript_budget_drops_the_result() {
        let big = "y".repeat(OUTPUT_BUDGET_BYTES);
        let output = json!({"logs": ["z"], "result": big}).to_string();
        let value = ts(&output, true);
        assert!(value.get("result").is_none());
        let message = value["message"].as_str().unwrap();
        assert_eq!(message.len(), OUTPUT_BUDGET_BYTES);
        assert!(message.ends_with(TRUNCATION_MARKER));
    }

    #[test]
    fn cloud_types_are_excluded() {
        let mut doc = document();
        for qt in [
            "purchase",
            "editImage",
            "generatePowerpoint",
            "powerpointSchema",
            "previewImage",
        ] {
            let value = exec(&mut doc, &json!({"featureType": qt, "object": {}}));
            assert!(
                value["error"].as_str().unwrap().contains("excluded"),
                "{qt}"
            );
        }
    }

    #[test]
    fn document_open_is_cloud() {
        let value = exec(
            &mut document(),
            &json!({"featureType": "document", "object": {"operation": "open", "fileId": "x"}}),
        );
        assert!(value["error"].as_str().unwrap().contains("excluded"));
    }

    #[test]
    fn save_never_saved_errors() {
        // A design created in memory has no file: the initial-save error (§7.2).
        let value = exec(
            &mut document(),
            &json!({"featureType": "document", "object": {"operation": "save"}}),
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("never been saved")
        );
    }

    #[test]
    fn close_dirty_without_confirmation_refuses() {
        let mut doc = document();
        doc.design_mut()
            .add_feature(cw_features::FeatureClass::Box, &[])
            .unwrap();
        // The document is dirty (it has history); no confirmation flags: refusal.
        let value = exec(
            &mut doc,
            &json!({"featureType": "document", "object": {"operation": "close"}}),
        );
        assert_eq!(value["success"], false);
        assert!(value["error"].as_str().unwrap().contains("unsaved changes"));
        // Non-boolean confirmation fields do not count (§7.2).
        let value = exec(
            &mut doc,
            &json!({
                "featureType": "document",
                "object": {"operation": "close", "userConfirmedCloseWithoutSave": "yes"}
            }),
        );
        assert!(value["error"].as_str().unwrap().contains("unsaved changes"));
        // A boolean flag closes it.
        let value = exec(
            &mut doc,
            &json!({
                "featureType": "document",
                "object": {"operation": "close", "userConfirmedCloseWithoutSave": true}
            }),
        );
        assert_eq!(value["success"], true);
        assert_eq!(value["operation"], "close");
    }

    #[test]
    fn close_clean_succeeds_without_flags() {
        let mut doc = document();
        // No history: not dirty; close needs no confirmation.
        let value = exec(
            &mut doc,
            &json!({"featureType": "document", "object": {"operation": "close"}}),
        );
        assert_eq!(value["success"], true);
    }

    #[test]
    fn save_flag_wins_when_both_true() {
        let mut doc = document();
        doc.design_mut()
            .add_feature(cw_features::FeatureClass::Box, &[])
            .unwrap();
        // Both flags true: the save path runs first (§7.2); it fails (never saved), so
        // the close aborts with the save's error.
        let value = exec(
            &mut doc,
            &json!({
                "featureType": "document",
                "object": {
                    "operation": "close",
                    "userConfirmedSaveAndClose": true,
                    "userConfirmedCloseWithoutSave": true
                }
            }),
        );
        assert_eq!(value["success"], false);
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("never been saved")
        );
    }

    #[test]
    fn unknown_document_operation_errors() {
        let value = exec(
            &mut document(),
            &json!({"featureType": "document", "object": {"operation": "print"}}),
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("unknown document operation")
        );
    }
}
