//! The Execute tool (§7): `script` runs a source text through the Python or TypeScript
//! runtime (§7.1); `document` opens, closes and saves the active document (§7.2); the
//! store and media types (`purchase`, `editImage`, `generatePowerpoint`,
//! `powerpointSchema`, `previewImage`) are cloud features and excluded (§7.3, §7.4,
//! §1.5).
//!
//! Input: `{"featureType": <enum>, "object": {...}}`, both required, with every type
//! open to every caller (§7). The script runtimes (module set, API globals,
//! TypeScript transpilation) live in the scripting layer, which the server reaches
//! through [`ScriptRuntime`]; this entry point validates the source shape and hands the
//! script to the runtime.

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

/// The shared output budget (§7.1): one MiB for the printed/logged text plus the
/// serialised result. U-44 (bytes vs UTF-16 units vs characters) stays open.
pub const OUTPUT_BUDGET_BYTES: usize = 1024 * 1024;

/// Whether a Python source defines the `run(_context: str)` entry point (§7.1). The
/// check is textual: the runtime parses the real definition.
#[must_use]
pub fn defines_run(source: &str) -> bool {
    source.contains("def run(") && source.contains("_context")
}

/// The scripting layer (§7.1): it names the API module scripts import and runs them.
pub trait ScriptRuntime {
    /// The name of the API root module scripts import.
    fn module_name(&self) -> &str;

    /// The TypeScript package the API module is imported from.
    fn typescript_package(&self) -> &str;

    /// Runs a validated script; `read_only` makes design modifications through the API
    /// fail. Returns the tool result.
    fn run(&mut self, language: &str, source: &str, read_only: bool) -> Value;
}

/// Whether a TypeScript source imports the API module from its package (§7.1).
#[must_use]
pub fn imports_api(source: &str, module: &str, package: &str) -> bool {
    source.contains(package) && source.contains(module)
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

/// §7.1: the script entry point. Validation runs here; the runtime runs the script.
fn script(
    object: &Map<String, Value>,
    runtime: Option<&mut (dyn ScriptRuntime + 'static)>,
) -> Value {
    let Some(source) = object.get("script").and_then(Value::as_str) else {
        return failure_object("missing required property script");
    };
    let language = object
        .get("language")
        .and_then(Value::as_str)
        .unwrap_or("python");
    if !matches!(language, "python" | "typescript") {
        return failure_object(format!("invalid language {language}"));
    }
    // The entry-point shape (§7.1): Python must define `run(_context: str)`; the
    // TypeScript source must import the API module from its package.
    if language == "python" && !defines_run(source) {
        return failure_object("the script must define run(_context: str)");
    }
    let Some(runtime) = runtime else {
        return failure_object("script execution is unavailable: no scripting runtime is attached");
    };
    if language == "typescript"
        && !imports_api(source, runtime.module_name(), runtime.typescript_package())
    {
        return failure_object(format!(
            "the script must import {} from {}",
            runtime.module_name(),
            runtime.typescript_package()
        ));
    }
    // `readOnly: true` lifts the interactive command gate (§7.1, enforced by the
    // server) and makes design modifications through the API fail.
    let read_only = object
        .get("readOnly")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    runtime.run(language, source, read_only)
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
    fn script_requires_source() {
        let value = exec(
            &mut document(),
            &json!({"featureType": "script", "object": {}}),
        );
        assert_eq!(value["error"], "missing required property script");
    }

    #[test]
    fn script_validates_the_language() {
        let value = exec(
            &mut document(),
            &json!({"featureType": "script", "object": {"script": "x", "language": "ruby"}}),
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("invalid language")
        );
    }

    #[test]
    fn python_entry_point_check() {
        assert!(defines_run("def run(_context: str):\n    print('hi')"));
        assert!(!defines_run("def other(ctx):\n    pass"));
        let value = exec(
            &mut document(),
            &json!({
                "featureType": "script",
                "object": {"script": "def other(ctx):\n    pass"}
            }),
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("run(_context: str)")
        );
        // A well-formed source reaches the runtime pin.
        let value = exec(
            &mut document(),
            &json!({
                "featureType": "script",
                "object": {"script": "def run(_context: str):\n    pass"}
            }),
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("no scripting runtime")
        );
    }

    #[test]
    fn typescript_entry_point_check() {
        assert!(imports_api("import api from 'pkg/api';", "api", "pkg/api"));
        assert!(!imports_api("console.log('hi');", "api", "pkg/api"));
        // Without a runtime the script cannot run at all.
        let value = exec(
            &mut document(),
            &json!({
                "featureType": "script",
                "object": {"script": "console.log(1);", "language": "typescript"}
            }),
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("no scripting runtime")
        );
        // With one, the import names come from the runtime.
        let mut runtime = FakeRuntime::default();
        let value = run(
            &mut document(),
            &json!({
                "featureType": "script",
                "object": {"script": "console.log(1);", "language": "typescript"}
            }),
            Some(&mut runtime),
        );
        assert_eq!(value["error"], "the script must import api from pkg/api");
        assert!(runtime.runs.is_empty());
        let value = run(
            &mut document(),
            &json!({
                "featureType": "script",
                "object": {
                    "script": "import api from 'pkg/api';",
                    "language": "typescript",
                    "readOnly": true
                }
            }),
            Some(&mut runtime),
        );
        assert_eq!(value["success"], true);
        assert_eq!(runtime.runs, vec![("typescript".to_owned(), true)]);
    }

    #[derive(Default)]
    struct FakeRuntime {
        runs: Vec<(String, bool)>,
    }

    impl ScriptRuntime for FakeRuntime {
        fn module_name(&self) -> &str {
            "api"
        }
        fn typescript_package(&self) -> &str {
            "pkg/api"
        }
        fn run(&mut self, language: &str, _source: &str, read_only: bool) -> Value {
            self.runs.push((language.to_owned(), read_only));
            json!({"success": true})
        }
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
