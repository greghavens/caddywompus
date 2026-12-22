//! Product-data schemas: the record shape of forge-data schema definitions, their type ids,
//! and a JSON Schema (draft-07) validator for checking generated JSON (inspection reports,
//! PMI exports) against schema files the user supplies.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use serde_json::Value;

/// One forge-data schema definition. Only `typeid` is always present.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SchemaRecord {
    /// `<namespace>:<name>-<semver>[-<prerelease>]`.
    pub typeid: String,
    /// Parent type ids.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inherits: Option<Vec<String>>,
    /// A prose annotation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub annotation: Option<RecordAnnotation>,
    /// The property definitions.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub properties: Option<Vec<RecordProperty>>,
    /// The constant definitions.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub constants: Option<Vec<RecordConstant>>,
    /// Components by name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub components: Option<BTreeMap<String, TypeIdRef>>,
    /// Attributes by name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub attributes: Option<BTreeMap<String, TypeIdRef>>,
    /// `component`, `entity` or `enum`.
    #[serde(
        rename = "schemaType",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub schema_type: Option<String>,
    /// The forge-data-schema specification version; one known definition spells the key
    /// with a capital S.
    #[serde(
        rename = "schemaSpecification",
        alias = "SchemaSpecification",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub schema_specification: Option<String>,
    /// Enumeration values.
    #[serde(rename = "enum", default, skip_serializing_if = "Option::is_none")]
    pub enumeration: Option<Value>,
}

/// A prose annotation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RecordAnnotation {
    /// The description.
    #[serde(default)]
    pub description: String,
}

/// A property definition. One known definition misspells `optional` as `optionsl`; both
/// spellings are read.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RecordProperty {
    /// The property id.
    pub id: String,
    /// The property type id.
    #[serde(rename = "typeid")]
    pub type_id: String,
    /// `array` or `map`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub context: Option<String>,
    /// The key type of a map.
    #[serde(
        rename = "contextkeyType",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub context_key_type: Option<String>,
    /// A fixed length.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub length: Option<Value>,
    /// Whether the property may be absent.
    #[serde(default, alias = "optionsl", skip_serializing_if = "Option::is_none")]
    pub optional: Option<bool>,
    /// A default or fixed value.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub value: Option<Value>,
    /// An annotation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub annotation: Option<Value>,
    /// Nested properties.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub properties: Option<Vec<RecordProperty>>,
}

/// A constant definition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RecordConstant {
    /// The constant id.
    pub id: String,
    /// The constant type id.
    #[serde(rename = "typeid")]
    pub type_id: String,
    /// The value.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub value: Option<Value>,
    /// A typed value.
    #[serde(
        rename = "typedValue",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub typed_value: Option<Value>,
    /// `array` or `map`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub context: Option<String>,
    /// The key type of a map.
    #[serde(
        rename = "contextKeyType",
        default,
        skip_serializing_if = "Option::is_none"
    )]
    pub context_key_type: Option<String>,
    /// An annotation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub annotation: Option<Value>,
}

/// A `{typeid}` reference.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TypeIdRef {
    /// The referenced type id.
    #[serde(rename = "typeid")]
    pub type_id: String,
}

/// The primitive property type ids.
pub const PRIMITIVE_TYPE_IDS: &[&str] = &[
    "String", "Enum", "Float64", "Float32", "Bool", "Int8", "Int16", "Int32", "Int64", "Uint8",
    "Uint16", "Uint32", "DateTime",
];

/// A type id split into its parts.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParsedTypeId<'t> {
    /// The namespace, before the first `:`.
    pub namespace: &'t str,
    /// The name, between `:` and the version.
    pub name: &'t str,
    /// The dotted numeric version.
    pub semver: &'t str,
    /// The pre-release tag after the version, without its `-`.
    pub prerelease: Option<&'t str>,
}

/// Splits `<namespace>:<name>-<semver>[-<prerelease>]`; `None` for anything else. The
/// version starts at the first `-` followed by a digit.
pub fn parse_typeid(typeid: &str) -> Option<ParsedTypeId<'_>> {
    let (namespace, rest) = typeid.split_once(':')?;
    if namespace.is_empty() {
        return None;
    }
    let bytes = rest.as_bytes();
    let split = (0..bytes.len().saturating_sub(1))
        .find(|&i| bytes[i] == b'-' && bytes[i + 1].is_ascii_digit())?;
    let name = &rest[..split];
    let version = &rest[split + 1..];
    if name.is_empty() {
        return None;
    }
    let (semver, prerelease) = match version.split_once('-') {
        Some((v, pre)) => (v, Some(pre)),
        None => (version, None),
    };
    if !semver.bytes().all(|b| b.is_ascii_digit() || b == b'.')
        || prerelease.is_some_and(str::is_empty)
    {
        return None;
    }
    Some(ParsedTypeId {
        namespace,
        name,
        semver,
        prerelease,
    })
}

// ---------------------------------------------------------------------------
// JSON Schema validation
// ---------------------------------------------------------------------------

/// One validation failure.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ValidationError {
    /// JSON pointer of the failing value in the document.
    pub path: String,
    /// What failed.
    pub message: String,
}

/// A JSON Schema document validated with draft-07 semantics: `$ref` (pointers into the same
/// document), `type`, `enum`, `const`, `properties`, `required`, `additionalProperties`,
/// `items`, `additionalItems`,
/// `minItems`/`maxItems`, `minLength`/`maxLength`, `minimum`/`maximum` (and the exclusive
/// forms), `anyOf`, `allOf`, `oneOf`, `not` and boolean schemas. `patternProperties`,
/// `pattern` and `format` are not checked.
#[derive(Clone, Debug)]
pub struct JsonSchema {
    root: Value,
}

impl JsonSchema {
    /// A schema from its JSON value.
    pub fn new(root: Value) -> Self {
        Self { root }
    }

    /// A schema from JSON text (for example a schema file the user points to).
    pub fn parse(text: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(text).map(Self::new)
    }

    /// Validates a document; every failure is listed.
    pub fn validate(&self, document: &Value) -> Result<(), Vec<ValidationError>> {
        let mut errors = Vec::new();
        self.check(&self.root, document, "", &mut errors, 0);
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    /// Whether a document is valid.
    pub fn is_valid(&self, document: &Value) -> bool {
        self.validate(document).is_ok()
    }

    fn resolve(&self, reference: &str) -> Option<&Value> {
        let pointer = reference.strip_prefix('#')?;
        if pointer.is_empty() {
            return Some(&self.root);
        }
        self.root.pointer(pointer)
    }

    fn check(
        &self,
        schema: &Value,
        value: &Value,
        path: &str,
        errors: &mut Vec<ValidationError>,
        depth: usize,
    ) {
        let mut fail = |message: String| {
            errors.push(ValidationError {
                path: path.to_string(),
                message,
            })
        };
        if depth > 256 {
            fail("schema reference depth exceeded".into());
            return;
        }
        let schema = match schema {
            Value::Bool(true) => return,
            Value::Bool(false) => {
                fail("no value is allowed here".into());
                return;
            }
            Value::Object(map) => map,
            _ => return,
        };
        // In draft-07 a `$ref` replaces every sibling keyword.
        if let Some(Value::String(reference)) = schema.get("$ref") {
            match self.resolve(reference) {
                Some(target) => self.check(target, value, path, errors, depth + 1),
                None => fail(format!("unresolved reference {reference}")),
            }
            return;
        }
        if let Some(types) = schema.get("type") {
            let allowed: Vec<&str> = match types {
                Value::String(t) => vec![t.as_str()],
                Value::Array(list) => list.iter().filter_map(Value::as_str).collect(),
                _ => Vec::new(),
            };
            if !allowed.iter().any(|t| type_matches(t, value)) {
                fail(format!("expected type {}", allowed.join(" or ")));
            }
        }
        if let Some(Value::Array(options)) = schema.get("enum")
            && !options.iter().any(|o| json_equal(o, value))
        {
            fail("value is not one of the allowed values".into());
        }
        if let Some(constant) = schema.get("const")
            && !json_equal(constant, value)
        {
            fail("value differs from the required constant".into());
        }
        let sub = |s: &Value, v: &Value, p: &str, e: &mut Vec<ValidationError>| {
            self.check(s, v, p, e, depth + 1)
        };
        match value {
            Value::Object(object) => {
                if let Some(Value::Array(required)) = schema.get("required") {
                    for key in required.iter().filter_map(Value::as_str) {
                        if !object.contains_key(key) {
                            errors.push(ValidationError {
                                path: path.to_string(),
                                message: format!("missing required key {key}"),
                            });
                        }
                    }
                }
                let properties = schema.get("properties").and_then(Value::as_object);
                for (key, item) in object {
                    let item_path = format!("{path}/{}", escape_pointer(key));
                    match properties.and_then(|p| p.get(key)) {
                        Some(property_schema) => sub(property_schema, item, &item_path, errors),
                        None => {
                            if let Some(extra) = schema.get("additionalProperties") {
                                if extra == &Value::Bool(false) {
                                    errors.push(ValidationError {
                                        path: item_path,
                                        message: format!("key {key} is not allowed"),
                                    });
                                } else {
                                    sub(extra, item, &item_path, errors);
                                }
                            }
                        }
                    }
                }
            }
            Value::Array(items) => {
                if let Some(n) = schema.get("minItems").and_then(Value::as_u64)
                    && (items.len() as u64) < n
                {
                    errors.push(ValidationError {
                        path: path.to_string(),
                        message: format!("fewer than {n} items"),
                    });
                }
                if let Some(n) = schema.get("maxItems").and_then(Value::as_u64)
                    && (items.len() as u64) > n
                {
                    errors.push(ValidationError {
                        path: path.to_string(),
                        message: format!("more than {n} items"),
                    });
                }
                match schema.get("items") {
                    Some(Value::Array(tuple)) => {
                        for (i, item) in items.iter().enumerate() {
                            let item_path = format!("{path}/{i}");
                            match tuple.get(i) {
                                Some(s) => sub(s, item, &item_path, errors),
                                None => {
                                    if let Some(extra) = schema.get("additionalItems") {
                                        sub(extra, item, &item_path, errors);
                                    }
                                }
                            }
                        }
                    }
                    Some(each) => {
                        for (i, item) in items.iter().enumerate() {
                            sub(each, item, &format!("{path}/{i}"), errors);
                        }
                    }
                    None => {}
                }
            }
            Value::String(text) => {
                let len = text.chars().count() as u64;
                if let Some(n) = schema.get("minLength").and_then(Value::as_u64)
                    && len < n
                {
                    errors.push(ValidationError {
                        path: path.to_string(),
                        message: format!("shorter than {n} characters"),
                    });
                }
                if let Some(n) = schema.get("maxLength").and_then(Value::as_u64)
                    && len > n
                {
                    errors.push(ValidationError {
                        path: path.to_string(),
                        message: format!("longer than {n} characters"),
                    });
                }
            }
            Value::Number(number) => {
                let x = number.as_f64().unwrap_or(f64::NAN);
                let bound = |k: &str| schema.get(k).and_then(Value::as_f64);
                let below = bound("minimum").is_some_and(|m| x < m)
                    || bound("exclusiveMinimum").is_some_and(|m| x <= m);
                let above = bound("maximum").is_some_and(|m| x > m)
                    || bound("exclusiveMaximum").is_some_and(|m| x >= m);
                if below || above {
                    errors.push(ValidationError {
                        path: path.to_string(),
                        message: "number out of range".into(),
                    });
                }
            }
            _ => {}
        }
        if let Some(Value::Array(all)) = schema.get("allOf") {
            for s in all {
                sub(s, value, path, errors);
            }
        }
        let passes = |s: &Value| {
            let mut scratch = Vec::new();
            self.check(s, value, path, &mut scratch, depth + 1);
            scratch.is_empty()
        };
        if let Some(Value::Array(any)) = schema.get("anyOf")
            && !any.iter().any(passes)
        {
            errors.push(ValidationError {
                path: path.to_string(),
                message: "value matches none of the alternatives".into(),
            });
        }
        if let Some(Value::Array(one)) = schema.get("oneOf") {
            let matches = one.iter().filter(|s| passes(s)).count();
            if matches != 1 {
                errors.push(ValidationError {
                    path: path.to_string(),
                    message: format!("value matches {matches} alternatives, not exactly one"),
                });
            }
        }
        if let Some(not) = schema.get("not")
            && passes(not)
        {
            errors.push(ValidationError {
                path: path.to_string(),
                message: "value matches a forbidden schema".into(),
            });
        }
    }
}

fn type_matches(name: &str, value: &Value) -> bool {
    match name {
        "object" => value.is_object(),
        "array" => value.is_array(),
        "string" => value.is_string(),
        "boolean" => value.is_boolean(),
        "null" => value.is_null(),
        "number" => value.is_number(),
        "integer" => match value {
            Value::Number(n) => {
                n.is_i64() || n.is_u64() || n.as_f64().is_some_and(|f| f.fract() == 0.0)
            }
            _ => false,
        },
        _ => false,
    }
}

fn json_equal(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(x), Value::Number(y)) => x.as_f64() == y.as_f64(),
        (Value::Array(x), Value::Array(y)) => {
            x.len() == y.len() && x.iter().zip(y).all(|(p, q)| json_equal(p, q))
        }
        (Value::Object(x), Value::Object(y)) => {
            x.len() == y.len()
                && x.iter()
                    .all(|(k, v)| y.get(k).is_some_and(|w| json_equal(v, w)))
        }
        _ => a == b,
    }
}

fn escape_pointer(key: &str) -> String {
    key.replace('~', "~0").replace('/', "~1")
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn records_read_both_known_misspellings() {
        let record: SchemaRecord = serde_json::from_str(
            r#"{
                "typeid": "example.ns:thing-2.0.0",
                "SchemaSpecification": "forge-data-schema-2.0.0",
                "properties": [{"id": "p", "typeid": "String", "optionsl": true}],
                "enum": [1, 2]
            }"#,
        )
        .unwrap();
        assert_eq!(
            record.schema_specification.as_deref(),
            Some("forge-data-schema-2.0.0")
        );
        assert_eq!(record.properties.unwrap()[0].optional, Some(true));
        assert!(record.enumeration.is_some());
    }

    #[test]
    fn typeids_split_into_parts() {
        let p = parse_typeid("example.config:assets.table-1.0.0-alpha.4").unwrap();
        assert_eq!(
            (p.namespace, p.name, p.semver, p.prerelease),
            ("example.config", "assets.table", "1.0.0", Some("alpha.4"))
        );
        let p = parse_typeid("example.data:asset-2.0.0").unwrap();
        assert_eq!((p.name, p.prerelease), ("asset", None));
        let p = parse_typeid("example:multi-part-name-1.2.3").unwrap();
        assert_eq!(p.name, "multi-part-name");
        for bad in [
            "no-colon-1.0.0",
            "ns:-1.0.0",
            "ns:name",
            "ns:name-v1",
            ":n-1.0",
            "ns:n-1.0-",
        ] {
            assert!(parse_typeid(bad).is_none(), "{bad}");
        }
    }

    fn report_schema() -> JsonSchema {
        JsonSchema::new(json!({
            "$schema": "http://json-schema.org/draft-07/schema#",
            "$ref": "#/definitions/Report",
            "definitions": {
                "Report": {
                    "type": "object",
                    "properties": {
                        "design": {"type": "string"},
                        "byConfiguration": {"$ref": "#/definitions/ConfigMap"}
                    },
                    "additionalProperties": false
                },
                "ConfigMap": {
                    "type": "object",
                    "additionalProperties": {"$ref": "#/definitions/Graph"}
                },
                "Graph": {
                    "type": "object",
                    "properties": {
                        "count": {"type": "integer", "minimum": 0},
                        "kind": {"enum": ["pass", "fail"]}
                    },
                    "required": ["count"],
                    "additionalProperties": false
                }
            }
        }))
    }

    #[test]
    fn closed_objects_maps_and_refs() {
        let s = report_schema();
        assert!(s.is_valid(&json!({})));
        assert!(s.is_valid(&json!({"design": "d", "byConfiguration": {"Small": {"count": 2}}})));
        let errors = s.validate(&json!({"extra": 1})).unwrap_err();
        assert_eq!(errors[0].path, "/extra");
        let errors = s
            .validate(&json!({"byConfiguration": {"A/B": {"count": "2", "kind": "maybe"}}}))
            .unwrap_err();
        let paths: Vec<&str> = errors.iter().map(|e| e.path.as_str()).collect();
        assert_eq!(
            paths,
            vec!["/byConfiguration/A~1B/count", "/byConfiguration/A~1B/kind"]
        );
        assert!(!s.is_valid(&json!({"byConfiguration": {"A": {}}})));
        assert!(!s.is_valid(&json!({"byConfiguration": {"A": {"count": -1}}})));
        assert!(!s.is_valid(&json!([])));
    }

    fn root_array_schema() -> JsonSchema {
        JsonSchema::new(json!({
            "$ref": "#/definitions/Root",
            "definitions": {
                "Root": {"type": "array", "items": {"anyOf": [
                    {"$ref": "#/definitions/Note"},
                    {"$ref": "#/definitions/Size"}
                ]}},
                "Note": {"type": "object", "properties": {
                    "kind": {"const": "note"}, "text": {"type": "string", "maxLength": 5}
                }, "required": ["kind"], "additionalProperties": false},
                "Size": {"type": "object", "properties": {
                    "kind": {"const": "size"}, "value": {"type": "number", "exclusiveMinimum": 0}
                }, "required": ["kind", "value"], "additionalProperties": false}
            }
        }))
    }

    #[test]
    fn root_array_items_must_match_an_alternative() {
        let s = root_array_schema();
        assert!(s.is_valid(&json!([])));
        assert!(
            s.is_valid(&json!([{"kind": "note", "text": "hi"}, {"kind": "size", "value": 1.5}]))
        );
        let errors = s
            .validate(&json!([{"kind": "size", "value": 0}]))
            .unwrap_err();
        assert_eq!(errors[0].path, "/0");
        assert!(!s.is_valid(&json!([{"kind": "note", "text": "too long"}])));
        assert!(!s.is_valid(&json!([{"kind": "other"}])));
    }

    #[test]
    fn combinators_types_and_boolean_schemas() {
        let s = JsonSchema::new(json!({
            "type": ["integer", "null"],
            "oneOf": [{"maximum": 10}, {"minimum": 5}],
            "not": {"const": 7}
        }));
        assert!(s.is_valid(&json!(3)));
        assert!(s.is_valid(&json!(3.0)));
        assert!(!s.is_valid(&json!(3.5)));
        assert!(!s.is_valid(&json!(6)));
        assert!(s.is_valid(&json!(11)));
        assert!(!s.is_valid(&json!("3")));
        assert!(!JsonSchema::new(json!(false)).is_valid(&json!(1)));
        assert!(JsonSchema::new(json!(true)).is_valid(&json!({"a": [1]})));
        let tuple = JsonSchema::new(json!({
            "items": [{"type": "string"}], "additionalItems": false, "minItems": 1
        }));
        assert!(tuple.is_valid(&json!(["a"])));
        assert!(!tuple.is_valid(&json!(["a", 1])));
        assert!(!tuple.is_valid(&json!([])));
        let broken = JsonSchema::new(json!({"$ref": "#/definitions/Missing"}));
        assert_eq!(
            broken.validate(&json!(1)).unwrap_err()[0].message,
            "unresolved reference #/definitions/Missing"
        );
        let looping = JsonSchema::new(json!({"$ref": "#"}));
        assert!(!looping.is_valid(&json!(1)));
    }

    #[test]
    fn schema_text_parses() {
        let s = JsonSchema::parse(r#"{"type": "object", "required": ["a"]}"#).unwrap();
        assert!(s.is_valid(&json!({"a": 1})));
        assert!(!s.is_valid(&json!({})));
        assert!(JsonSchema::parse("{").is_err());
    }
}
