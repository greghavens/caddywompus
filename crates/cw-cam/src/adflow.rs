//! The ADFlow plug-in contract: plug-in identification and the parameter schema a node
//! publishes.
//!
//! ADFlow is a dataflow graph whose nodes produce and consume typed streams. A plug-in reports
//! its name, the framework version it was built against and its own version; the host loads it
//! only when the framework major version is 1. Each node describes its parameters with a JSON
//! schema: an array of entries with a name, a type (`float`, `int`, `bool`, `string`,
//! `handle`), an optional default and bounds, and presentation metadata. Lengths are in
//! centimetres and angles in radians; values are kept as given.

use serde_json::Value;

/// A semantic version triple.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Version {
    /// Major.
    pub major: i32,
    /// Minor.
    pub minor: i32,
    /// Patch.
    pub patch: i32,
}

/// What a plug-in reports about itself.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PluginInfo {
    /// Plug-in name (for example `TorpedoNodes`).
    pub name: String,
    /// Framework version the plug-in was built against.
    pub framework: Version,
    /// The plug-in's own version.
    pub plugin: Version,
}

/// Why a plug-in is not loaded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PluginLoadError {
    /// The framework major version is not 1.
    FrameworkMajor(i32),
    /// The framework minor version is negative.
    FrameworkMinor(i32),
}

impl std::fmt::Display for PluginLoadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            PluginLoadError::FrameworkMajor(v) => {
                write!(f, "framework major version {v} is not supported")
            }
            PluginLoadError::FrameworkMinor(v) => {
                write!(f, "framework minor version {v} is not supported")
            }
        }
    }
}

impl std::error::Error for PluginLoadError {}

impl PluginInfo {
    /// The host's load check: framework major 1 and minor at least 0. The framework patch and
    /// the plug-in version are kept but not checked.
    ///
    /// # Errors
    /// See [`PluginLoadError`].
    pub fn check_loadable(&self) -> Result<(), PluginLoadError> {
        if self.framework.major != 1 {
            return Err(PluginLoadError::FrameworkMajor(self.framework.major));
        }
        if self.framework.minor < 0 {
            return Err(PluginLoadError::FrameworkMinor(self.framework.minor));
        }
        Ok(())
    }
}

/// Type of a schema entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EntryType {
    /// Floating point.
    Float,
    /// Integer.
    Int,
    /// Boolean.
    Bool,
    /// Text.
    String,
    /// An opaque handle.
    Handle,
}

impl EntryType {
    fn parse(text: &str) -> Option<EntryType> {
        Some(match text {
            "float" => EntryType::Float,
            "int" => EntryType::Int,
            "bool" => EntryType::Bool,
            "string" => EntryType::String,
            "handle" => EntryType::Handle,
            _ => return None,
        })
    }
}

/// One parameter of a node schema. Keys absent from the JSON stay `None` (or empty).
#[derive(Clone, Debug, PartialEq)]
pub struct SchemaEntry {
    /// Parameter name.
    pub name: String,
    /// Value type.
    pub entry_type: EntryType,
    /// Default value as written.
    pub default: Option<Value>,
    /// Lower bound (`minimum`; other spellings are not read).
    pub minimum: Option<f64>,
    /// Upper bound (`maximum`).
    pub maximum: Option<f64>,
    /// Categories (`category`, a string or an array of strings).
    pub category: Vec<String>,
    /// Physical quantity (`length`, `angle`, `speed`, `time`, `temperature`, ...).
    pub measurement: Option<String>,
    /// Unit type.
    pub unit_type: Option<String>,
    /// Shown in the user interface (`display`).
    pub display: Option<bool>,
    /// View level (`show`, `normal`, `advanced`, `expert`, `internal`).
    pub view_level: Option<String>,
    /// Allowed string values.
    pub enumerations: Vec<String>,
    /// The value is a list.
    pub is_list: Option<bool>,
    /// Smallest list length.
    pub list_min_length: Option<i64>,
    /// Largest list length.
    pub list_max_length: Option<i64>,
    /// In use.
    pub in_use: Option<bool>,
    /// Only meaningful with several extruders.
    pub multi_extrusion_only: Option<bool>,
    /// A platform (machine) setting.
    pub platform_setting: Option<bool>,
    /// Display name.
    pub display_name: Option<String>,
    /// Description.
    pub description: Option<String>,
    /// User-facing name.
    pub user_name: Option<String>,
}

/// Why a schema is rejected.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SchemaError {
    /// Not JSON.
    Json(String),
    /// The top level is not an array.
    NotAnArray,
    /// The entry at this index lacks a string `name` or a known `type`.
    BadEntry(usize),
}

impl std::fmt::Display for SchemaError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SchemaError::Json(e) => write!(f, "not valid JSON: {e}"),
            SchemaError::NotAnArray => f.write_str("a node schema must be an array"),
            SchemaError::BadEntry(i) => write!(f, "schema entry {i} needs a name and a known type"),
        }
    }
}

impl std::error::Error for SchemaError {}

fn opt_str(o: &serde_json::Map<String, Value>, key: &str) -> Option<String> {
    o.get(key).and_then(Value::as_str).map(str::to_string)
}

fn opt_bool(o: &serde_json::Map<String, Value>, key: &str) -> Option<bool> {
    o.get(key).and_then(Value::as_bool)
}

fn strings(v: Option<&Value>) -> Vec<String> {
    match v {
        Some(Value::String(s)) => vec![s.clone()],
        Some(Value::Array(a)) => a
            .iter()
            .filter_map(Value::as_str)
            .map(str::to_string)
            .collect(),
        _ => Vec::new(),
    }
}

/// Parses a node schema.
///
/// # Errors
/// See [`SchemaError`].
pub fn parse_schema(text: &str) -> Result<Vec<SchemaEntry>, SchemaError> {
    let v: Value = serde_json::from_str(text).map_err(|e| SchemaError::Json(e.to_string()))?;
    let items = v.as_array().ok_or(SchemaError::NotAnArray)?;
    items
        .iter()
        .enumerate()
        .map(|(i, item)| {
            let o = item.as_object().ok_or(SchemaError::BadEntry(i))?;
            let name = opt_str(o, "name").ok_or(SchemaError::BadEntry(i))?;
            let entry_type = o
                .get("type")
                .and_then(Value::as_str)
                .and_then(EntryType::parse)
                .ok_or(SchemaError::BadEntry(i))?;
            Ok(SchemaEntry {
                name,
                entry_type,
                default: o.get("default").cloned(),
                minimum: o.get("minimum").and_then(Value::as_f64),
                maximum: o.get("maximum").and_then(Value::as_f64),
                category: strings(o.get("category")),
                measurement: opt_str(o, "measurement"),
                unit_type: opt_str(o, "unit_type"),
                display: opt_bool(o, "display"),
                view_level: opt_str(o, "viewLevel"),
                enumerations: strings(o.get("enumerations")),
                is_list: opt_bool(o, "is_list"),
                list_min_length: o.get("list_min_length").and_then(Value::as_i64),
                list_max_length: o.get("list_max_length").and_then(Value::as_i64),
                in_use: opt_bool(o, "in_use"),
                multi_extrusion_only: opt_bool(o, "multi_extrusion_only"),
                platform_setting: opt_bool(o, "platform_setting"),
                display_name: opt_str(o, "display_name"),
                description: opt_str(o, "description"),
                user_name: opt_str(o, "user_name"),
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn info(major: i32, minor: i32) -> PluginInfo {
        PluginInfo {
            name: "Nodes".into(),
            framework: Version {
                major,
                minor,
                patch: 9,
            },
            plugin: Version {
                major: 7,
                minor: -3,
                patch: 0,
            },
        }
    }

    #[test]
    fn only_framework_major_one_loads() {
        assert_eq!(info(1, 0).check_loadable(), Ok(()));
        assert_eq!(info(1, 12).check_loadable(), Ok(()));
        assert_eq!(
            info(2, 0).check_loadable(),
            Err(PluginLoadError::FrameworkMajor(2))
        );
        assert_eq!(
            info(0, 5).check_loadable(),
            Err(PluginLoadError::FrameworkMajor(0))
        );
        assert_eq!(
            info(1, -1).check_loadable(),
            Err(PluginLoadError::FrameworkMinor(-1))
        );
    }

    #[test]
    fn schema_entries_keep_their_metadata() {
        let s = parse_schema(
            r#"[
              {"name": "angle", "type": "float", "default": 0.785398163, "minumum": 0,
               "maximum": 3.14159265359, "measurement": "angle", "category": "Infill"},
              {"name": "pattern", "type": "string", "default": "Rectilinear",
               "enumerations": ["Rectilinear", "Honeycomb"], "display": false},
              {"name": "bounds", "type": "float", "is_list": true, "list_min_length": 6,
               "list_max_length": 6, "category": ["A", "B"], "viewLevel": "internal",
               "in_use": true, "multi_extrusion_only": false, "platform_setting": false},
              {"name": "h", "type": "handle"}
            ]"#,
        )
        .unwrap();
        assert_eq!(s.len(), 4);
        assert_eq!(s[0].entry_type, EntryType::Float);
        // The misspelt lower-bound key is not read as a minimum.
        assert_eq!(s[0].minimum, None);
        assert_eq!(s[0].maximum, Some(3.141_592_653_59));
        assert_eq!(s[0].category, vec!["Infill"]);
        assert_eq!(s[1].enumerations, vec!["Rectilinear", "Honeycomb"]);
        assert_eq!(s[1].display, Some(false));
        assert_eq!(s[2].category, vec!["A", "B"]);
        assert_eq!(
            (s[2].list_min_length, s[2].list_max_length),
            (Some(6), Some(6))
        );
        assert_eq!(s[2].default, None);
        assert_eq!(s[2].view_level.as_deref(), Some("internal"));
        assert_eq!(s[3].entry_type, EntryType::Handle);
    }

    #[test]
    fn malformed_schemas_are_rejected() {
        assert!(matches!(parse_schema("["), Err(SchemaError::Json(_))));
        assert_eq!(parse_schema("{}"), Err(SchemaError::NotAnArray));
        assert_eq!(
            parse_schema(r#"[{"type": "int"}]"#),
            Err(SchemaError::BadEntry(0))
        );
        assert_eq!(
            parse_schema(r#"[{"name": "a", "type": "int"}, {"name": "b", "type": "double"}]"#),
            Err(SchemaError::BadEntry(1))
        );
        assert_eq!(parse_schema("[]").unwrap().len(), 0);
    }
}
