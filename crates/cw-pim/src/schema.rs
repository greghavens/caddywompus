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

/// A JSON Schema document validated with draft-07 semantics: every draft-07 assertion
/// keyword (`$ref` into the same document, `type`, `enum`, `const`, `properties`,
/// `patternProperties`, `additionalProperties`, `required`, `propertyNames`,
/// `dependencies`, `minProperties`/`maxProperties`, `items`, `additionalItems`,
/// `contains`, `uniqueItems`, `minItems`/`maxItems`, `pattern`, `minLength`/`maxLength`,
/// `format`, `multipleOf`, `minimum`/`maximum` and their exclusive forms, `anyOf`, `allOf`,
/// `oneOf`, `not`, `if`/`then`/`else`) and boolean schemas. Formats are asserted for the
/// draft-07 names (`date-time`, `date`, `time`, `email`, `hostname`, `ipv4`, `ipv6`, `uri`,
/// `uri-reference`, `json-pointer`, `regex`); other format names are not asserted. A
/// pattern the regular-expression engine cannot compile is reported as a failure.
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
                let count = object.len() as u64;
                if let Some(n) = schema.get("minProperties").and_then(Value::as_u64)
                    && count < n
                {
                    errors.push(ValidationError {
                        path: path.to_string(),
                        message: format!("fewer than {n} keys"),
                    });
                }
                if let Some(n) = schema.get("maxProperties").and_then(Value::as_u64)
                    && count > n
                {
                    errors.push(ValidationError {
                        path: path.to_string(),
                        message: format!("more than {n} keys"),
                    });
                }
                let properties = schema.get("properties").and_then(Value::as_object);
                let patterns: Vec<(Option<regex::Regex>, &String, &Value)> = schema
                    .get("patternProperties")
                    .and_then(Value::as_object)
                    .map(|m| m.iter().map(|(p, s)| (compile(p), p, s)).collect())
                    .unwrap_or_default();
                for (key, item) in object {
                    let item_path = format!("{path}/{}", escape_pointer(key));
                    let mut matched = false;
                    if let Some(property_schema) = properties.and_then(|p| p.get(key)) {
                        matched = true;
                        sub(property_schema, item, &item_path, errors);
                    }
                    for (re, source, pattern_schema) in &patterns {
                        match re {
                            Some(re) if re.is_match(key) => {
                                matched = true;
                                sub(pattern_schema, item, &item_path, errors);
                            }
                            Some(_) => {}
                            None => errors.push(ValidationError {
                                path: item_path.clone(),
                                message: format!("unsupported pattern {source}"),
                            }),
                        }
                    }
                    if !matched && let Some(extra) = schema.get("additionalProperties") {
                        if extra == &Value::Bool(false) {
                            errors.push(ValidationError {
                                path: item_path.clone(),
                                message: format!("key {key} is not allowed"),
                            });
                        } else {
                            sub(extra, item, &item_path, errors);
                        }
                    }
                    if let Some(names) = schema.get("propertyNames") {
                        sub(names, &Value::String(key.clone()), &item_path, errors);
                    }
                }
                if let Some(Value::Object(dependencies)) = schema.get("dependencies") {
                    for (key, dependency) in dependencies {
                        if !object.contains_key(key) {
                            continue;
                        }
                        match dependency {
                            Value::Array(needed) => {
                                for other in needed.iter().filter_map(Value::as_str) {
                                    if !object.contains_key(other) {
                                        errors.push(ValidationError {
                                            path: path.to_string(),
                                            message: format!("key {key} requires key {other}"),
                                        });
                                    }
                                }
                            }
                            dependent_schema => sub(dependent_schema, value, path, errors),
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
                if schema.get("uniqueItems") == Some(&Value::Bool(true))
                    && items
                        .iter()
                        .enumerate()
                        .any(|(i, a)| items[i + 1..].iter().any(|b| json_equal(a, b)))
                {
                    errors.push(ValidationError {
                        path: path.to_string(),
                        message: "items are not unique".into(),
                    });
                }
                if let Some(contains) = schema.get("contains")
                    && !items.iter().any(|item| {
                        let mut scratch = Vec::new();
                        self.check(contains, item, path, &mut scratch, depth + 1);
                        scratch.is_empty()
                    })
                {
                    errors.push(ValidationError {
                        path: path.to_string(),
                        message: "no item matches the required schema".into(),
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
                if let Some(Value::String(source)) = schema.get("pattern") {
                    match compile(source) {
                        Some(re) if re.is_match(text) => {}
                        Some(_) => errors.push(ValidationError {
                            path: path.to_string(),
                            message: format!("does not match pattern {source}"),
                        }),
                        None => errors.push(ValidationError {
                            path: path.to_string(),
                            message: format!("unsupported pattern {source}"),
                        }),
                    }
                }
                if let Some(Value::String(name)) = schema.get("format")
                    && format_matches(name, text) == Some(false)
                {
                    errors.push(ValidationError {
                        path: path.to_string(),
                        message: format!("not a valid {name}"),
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
                if let Some(step) = schema.get("multipleOf").and_then(Value::as_f64)
                    && step > 0.0
                {
                    let q = x / step;
                    if (q - q.round()).abs() > 1e-9 * q.abs().max(1.0) {
                        errors.push(ValidationError {
                            path: path.to_string(),
                            message: format!("not a multiple of {step}"),
                        });
                    }
                }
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
        if let Some(condition) = schema.get("if") {
            let branch = if passes(condition) {
                schema.get("then")
            } else {
                schema.get("else")
            };
            if let Some(branch) = branch {
                self.check(branch, value, path, errors, depth + 1);
            }
        }
    }
}

/// Compiles a schema regular expression; patterns are unanchored, as in JSON Schema.
fn compile(source: &str) -> Option<regex::Regex> {
    regex::Regex::new(source).ok()
}

fn is_hostname(text: &str) -> bool {
    !text.is_empty()
        && text.len() <= 253
        && text.split('.').all(|label| {
            !label.is_empty()
                && label.len() <= 63
                && !label.starts_with('-')
                && !label.ends_with('-')
                && label
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b == b'-')
        })
}

/// Checks a string against a draft-07 `format`; `None` for a format name draft-07 does not
/// define here (such formats are not asserted).
fn format_matches(name: &str, text: &str) -> Option<bool> {
    let ok = match name {
        "date-time" => chrono::DateTime::parse_from_rfc3339(text).is_ok(),
        "date" => text.len() == 10 && chrono::NaiveDate::parse_from_str(text, "%Y-%m-%d").is_ok(),
        "time" => chrono::DateTime::parse_from_rfc3339(&format!("2000-01-01T{text}")).is_ok(),
        "email" => match text.split_once('@') {
            Some((local, domain)) => {
                !local.is_empty()
                    && !domain.contains('@')
                    && !local.chars().any(|c| c.is_whitespace() || c.is_control())
                    && is_hostname(domain)
            }
            None => false,
        },
        "hostname" => is_hostname(text),
        "ipv4" => text.parse::<std::net::Ipv4Addr>().is_ok(),
        "ipv6" => text.parse::<std::net::Ipv6Addr>().is_ok(),
        "uri" => match text.split_once(':') {
            Some((scheme, _)) => {
                scheme
                    .bytes()
                    .next()
                    .is_some_and(|b| b.is_ascii_alphabetic())
                    && scheme
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b"+-.".contains(&b))
                    && !text.chars().any(|c| c.is_whitespace() || c.is_control())
            }
            None => false,
        },
        "uri-reference" | "iri-reference" => {
            !text.chars().any(|c| c.is_whitespace() || c.is_control())
        }
        "json-pointer" => {
            (text.is_empty() || text.starts_with('/'))
                && text
                    .split('~')
                    .skip(1)
                    .all(|rest| rest.starts_with('0') || rest.starts_with('1'))
        }
        "regex" => compile(text).is_some(),
        _ => return None,
    };
    Some(ok)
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

    #[test]
    fn patterns_and_pattern_properties() {
        let s = JsonSchema::new(json!({
            "type": "object",
            "properties": {"id": {"type": "string", "pattern": "^[A-Z]{2}-[0-9]+$"}},
            "patternProperties": {"^x-": {"type": "integer"}, "^n_": {"type": "string"}},
            "additionalProperties": false
        }));
        assert!(s.is_valid(&json!({"id": "PN-12", "x-a": 1, "n_b": "t"})));
        assert!(!s.is_valid(&json!({"id": "pn-12"})));
        assert!(!s.is_valid(&json!({"x-a": "1"})));
        let errors = s.validate(&json!({"other": 1})).unwrap_err();
        assert_eq!(errors[0].path, "/other");
        // Patterns are unanchored.
        let loose = JsonSchema::new(json!({"pattern": "b+"}));
        assert!(loose.is_valid(&json!("abbc")));
        assert!(!loose.is_valid(&json!("ac")));
        assert!(loose.is_valid(&json!(5)), "pattern applies to strings only");
        let broken = JsonSchema::new(json!({"pattern": "(?=x)"}));
        assert!(
            broken.validate(&json!("x")).unwrap_err()[0]
                .message
                .starts_with("unsupported")
        );
    }

    #[test]
    fn formats() {
        let ok = |f: &str, v: &str| JsonSchema::new(json!({"format": f})).is_valid(&json!(v));
        assert!(ok("date-time", "2026-12-22T10:11:12.5+01:00"));
        assert!(!ok("date-time", "2026-12-22 10:11:12"));
        assert!(ok("date", "2026-02-28"));
        assert!(!ok("date", "2026-02-30"));
        assert!(ok("time", "23:59:59Z"));
        assert!(!ok("time", "24:00:00Z"));
        assert!(ok("email", "a.b@example.com"));
        assert!(!ok("email", "a b@example.com"));
        assert!(!ok("email", "nobody"));
        assert!(ok("hostname", "host-1.example"));
        assert!(!ok("hostname", "-bad.example"));
        assert!(ok("ipv4", "192.168.0.1"));
        assert!(!ok("ipv4", "256.1.1.1"));
        assert!(ok("ipv6", "::1"));
        assert!(ok("uri", "https://example.com/a?b"));
        assert!(!ok("uri", "relative/path"));
        assert!(ok("uri-reference", "relative/path"));
        assert!(ok("json-pointer", "/a/~1b"));
        assert!(!ok("json-pointer", "/a~2"));
        assert!(ok("regex", "^a+$"));
        assert!(!ok("regex", "("));
        assert!(
            ok("color-name", "anything"),
            "unknown formats are not asserted"
        );
    }

    #[test]
    fn remaining_object_array_and_number_keywords() {
        let s = JsonSchema::new(json!({
            "type": "object",
            "propertyNames": {"maxLength": 3},
            "minProperties": 1,
            "maxProperties": 3,
            "dependencies": {"a": ["b"], "c": {"required": ["d"]}}
        }));
        assert!(s.is_valid(&json!({"a": 1, "b": 2})));
        assert!(!s.is_valid(&json!({})));
        assert!(!s.is_valid(&json!({"a": 1})));
        assert!(!s.is_valid(&json!({"c": 1})));
        assert!(!s.is_valid(&json!({"long": 1})));
        assert!(!s.is_valid(&json!({"a": 1, "b": 2, "e": 3, "f": 4})));
        let arr = JsonSchema::new(json!({"uniqueItems": true, "contains": {"const": 2}}));
        assert!(arr.is_valid(&json!([1, 2])));
        assert!(!arr.is_valid(&json!([1, 1.0, 2])));
        assert!(!arr.is_valid(&json!([1, 3])));
        let num = JsonSchema::new(json!({"multipleOf": 0.1}));
        assert!(num.is_valid(&json!(0.3)));
        assert!(!num.is_valid(&json!(0.35)));
        let cond = JsonSchema::new(json!({
            "if": {"properties": {"kind": {"const": "hole"}}},
            "then": {"required": ["diameter"]},
            "else": {"required": ["name"]}
        }));
        assert!(cond.is_valid(&json!({"kind": "hole", "diameter": 1})));
        assert!(!cond.is_valid(&json!({"kind": "hole"})));
        assert!(cond.is_valid(&json!({"kind": "note", "name": "n"})));
        assert!(!cond.is_valid(&json!({"kind": "note"})));
    }
}
