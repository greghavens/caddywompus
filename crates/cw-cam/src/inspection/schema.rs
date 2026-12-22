//! Validation of inspection and PMI documents against their JSON schemas (draft-07).
//!
//! The schemas are read from the user's installation at run time; this module implements the
//! draft-07 keywords they use: `$ref` to `#/definitions/<name>` (and any JSON pointer into
//! the schema), `type` (one name or a list), `properties`, `required`,
//! `additionalProperties` (false rejects unknown keys, a schema validates every extra
//! value), `items` (one schema or a tuple), `additionalItems`, `anyOf` (at least one
//! alternative, no exclusivity), `oneOf`, `allOf`, `not`, `enum`, `const`, `minimum`,
//! `maximum`, `exclusiveMinimum`, `exclusiveMaximum`, `multipleOf`, `minItems`,
//! `maxItems`, `uniqueItems`, `minLength`, `maxLength` (counted in characters), `pattern`,
//! `minProperties`, `maxProperties` and `propertyNames`. Unknown keywords and `format` are
//! annotations and do not validate. An `integer` is any number with no fractional part.

use serde_json::Value;

/// One validation failure: the JSON pointer of the failing value and the keyword.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SchemaError {
    /// JSON pointer of the instance value (`""` for the root).
    pub instance_path: String,
    /// The failing keyword (`$ref` failures report the keyword inside the target).
    pub keyword: String,
}

/// A compiled schema document.
#[derive(Clone, Debug)]
pub struct Schema {
    root: Value,
}

fn type_matches(name: &str, v: &Value) -> bool {
    match name {
        "null" => v.is_null(),
        "boolean" => v.is_boolean(),
        "object" => v.is_object(),
        "array" => v.is_array(),
        "string" => v.is_string(),
        "number" => v.is_number(),
        "integer" => {
            v.as_f64()
                .is_some_and(|f| f.fract() == 0.0 && f.is_finite())
                || v.is_i64()
                || v.is_u64()
        }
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

fn escape_pointer(token: &str) -> String {
    token.replace('~', "~0").replace('/', "~1")
}

impl Schema {
    /// Parses a schema document.
    ///
    /// # Errors
    /// The JSON parse error text.
    pub fn parse(text: &str) -> Result<Schema, String> {
        serde_json::from_str(text)
            .map(|root| Schema { root })
            .map_err(|e| e.to_string())
    }

    /// Wraps an already parsed schema.
    #[must_use]
    pub fn from_value(root: Value) -> Schema {
        Schema { root }
    }

    /// Validates an instance; an empty list means valid.
    #[must_use]
    pub fn validate(&self, instance: &Value) -> Vec<SchemaError> {
        let mut errors = Vec::new();
        self.check(&self.root, instance, "", &mut errors, 0);
        errors
    }

    /// True when the instance is valid.
    #[must_use]
    pub fn is_valid(&self, instance: &Value) -> bool {
        self.validate(instance).is_empty()
    }

    fn resolve(&self, reference: &str) -> Option<&Value> {
        let pointer = reference.strip_prefix('#')?;
        if pointer.is_empty() {
            return Some(&self.root);
        }
        self.root.pointer(pointer)
    }

    #[allow(clippy::too_many_lines)]
    fn check(&self, schema: &Value, v: &Value, path: &str, out: &mut Vec<SchemaError>, depth: u32) {
        let mut fail = |kw: &str, out: &mut Vec<SchemaError>| {
            out.push(SchemaError {
                instance_path: path.to_string(),
                keyword: kw.to_string(),
            });
        };
        if depth > 256 {
            fail("$ref", out);
            return;
        }
        let s = match schema {
            Value::Bool(true) => return,
            Value::Bool(false) => {
                fail("false", out);
                return;
            }
            Value::Object(o) => o,
            _ => return,
        };
        // In draft-07 a `$ref` replaces every sibling keyword.
        if let Some(r) = s.get("$ref").and_then(Value::as_str) {
            match self.resolve(r) {
                Some(target) => self.check(target, v, path, out, depth + 1),
                None => fail("$ref", out),
            }
            return;
        }
        if let Some(t) = s.get("type") {
            let ok = match t {
                Value::String(n) => type_matches(n, v),
                Value::Array(ns) => ns
                    .iter()
                    .filter_map(Value::as_str)
                    .any(|n| type_matches(n, v)),
                _ => true,
            };
            if !ok {
                fail("type", out);
            }
        }
        if let Some(Value::Array(options)) = s.get("enum") {
            if !options.iter().any(|o| json_equal(o, v)) {
                fail("enum", out);
            }
        }
        if let Some(c) = s.get("const") {
            if !json_equal(c, v) {
                fail("const", out);
            }
        }
        if let Some(Value::Array(all)) = s.get("allOf") {
            for sub in all {
                self.check(sub, v, path, out, depth + 1);
            }
        }
        if let Some(Value::Array(any)) = s.get("anyOf") {
            if !any.iter().any(|sub| self.valid_against(sub, v, depth)) {
                fail("anyOf", out);
            }
        }
        if let Some(Value::Array(one)) = s.get("oneOf") {
            if one
                .iter()
                .filter(|sub| self.valid_against(sub, v, depth))
                .count()
                != 1
            {
                fail("oneOf", out);
            }
        }
        if let Some(not) = s.get("not") {
            if self.valid_against(not, v, depth) {
                fail("not", out);
            }
        }
        if let Some(x) = v.as_f64().filter(|_| v.is_number()) {
            let num = |k: &str| s.get(k).and_then(Value::as_f64);
            if num("minimum").is_some_and(|m| x < m) {
                fail("minimum", out);
            }
            if num("maximum").is_some_and(|m| x > m) {
                fail("maximum", out);
            }
            if num("exclusiveMinimum").is_some_and(|m| x <= m) {
                fail("exclusiveMinimum", out);
            }
            if num("exclusiveMaximum").is_some_and(|m| x >= m) {
                fail("exclusiveMaximum", out);
            }
            if let Some(m) = num("multipleOf").filter(|m| *m > 0.0) {
                let q = x / m;
                if (q - q.round()).abs() > 1e-9 * q.abs().max(1.0) {
                    fail("multipleOf", out);
                }
            }
        }
        if let Some(text) = v.as_str() {
            let len = text.chars().count() as u64;
            if s.get("minLength")
                .and_then(Value::as_u64)
                .is_some_and(|m| len < m)
            {
                fail("minLength", out);
            }
            if s.get("maxLength")
                .and_then(Value::as_u64)
                .is_some_and(|m| len > m)
            {
                fail("maxLength", out);
            }
            if let Some(p) = s.get("pattern").and_then(Value::as_str) {
                match regex_lite::Regex::new(p) {
                    Ok(re) if re.is_match(text) => {}
                    _ => fail("pattern", out),
                }
            }
        }
        if let Some(items) = v.as_array() {
            let n = items.len() as u64;
            if s.get("minItems")
                .and_then(Value::as_u64)
                .is_some_and(|m| n < m)
            {
                fail("minItems", out);
            }
            if s.get("maxItems")
                .and_then(Value::as_u64)
                .is_some_and(|m| n > m)
            {
                fail("maxItems", out);
            }
            if s.get("uniqueItems") == Some(&Value::Bool(true)) {
                let dup = (0..items.len())
                    .any(|i| (i + 1..items.len()).any(|j| json_equal(&items[i], &items[j])));
                if dup {
                    fail("uniqueItems", out);
                }
            }
            match s.get("items") {
                Some(Value::Array(tuple)) => {
                    for (i, item) in items.iter().enumerate() {
                        let p = format!("{path}/{i}");
                        if let Some(sub) = tuple.get(i) {
                            self.check(sub, item, &p, out, depth + 1);
                        } else if let Some(extra) = s.get("additionalItems") {
                            self.check(extra, item, &p, out, depth + 1);
                        }
                    }
                }
                Some(sub) => {
                    for (i, item) in items.iter().enumerate() {
                        self.check(sub, item, &format!("{path}/{i}"), out, depth + 1);
                    }
                }
                None => {}
            }
        }
        if let Some(obj) = v.as_object() {
            let n = obj.len() as u64;
            if s.get("minProperties")
                .and_then(Value::as_u64)
                .is_some_and(|m| n < m)
            {
                fail("minProperties", out);
            }
            if s.get("maxProperties")
                .and_then(Value::as_u64)
                .is_some_and(|m| n > m)
            {
                fail("maxProperties", out);
            }
            if let Some(Value::Array(req)) = s.get("required") {
                for r in req.iter().filter_map(Value::as_str) {
                    if !obj.contains_key(r) {
                        fail("required", out);
                    }
                }
            }
            let props = s.get("properties").and_then(Value::as_object);
            if let Some(names) = s.get("propertyNames") {
                for k in obj.keys() {
                    let key = Value::String(k.clone());
                    self.check(
                        names,
                        &key,
                        &format!("{path}/{}", escape_pointer(k)),
                        out,
                        depth + 1,
                    );
                }
            }
            for (k, item) in obj {
                let p = format!("{path}/{}", escape_pointer(k));
                if let Some(sub) = props.and_then(|ps| ps.get(k)) {
                    self.check(sub, item, &p, out, depth + 1);
                } else if let Some(extra) = s.get("additionalProperties") {
                    self.check(extra, item, &p, out, depth + 1);
                }
            }
        }
    }

    fn valid_against(&self, schema: &Value, v: &Value, depth: u32) -> bool {
        let mut tmp = Vec::new();
        self.check(schema, v, "", &mut tmp, depth + 1);
        tmp.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn schema() -> Schema {
        Schema::from_value(json!({
            "$ref": "#/definitions/Root",
            "definitions": {
                "Root": {
                    "type": "object",
                    "properties": {
                        "design": {"$ref": "#/definitions/Graph"},
                        "configuredDesign": {
                            "type": "object",
                            "additionalProperties": {"$ref": "#/definitions/Graph"}
                        }
                    },
                    "additionalProperties": false
                },
                "Graph": {
                    "type": "object",
                    "properties": {
                        "parts": {
                            "type": "object",
                            "additionalProperties": {"$ref": "#/definitions/Part"}
                        },
                        "results": {
                            "type": "object",
                            "additionalProperties": {"$ref": "#/definitions/Result"}
                        }
                    },
                    "additionalProperties": false
                },
                "Part": {
                    "type": "object",
                    "properties": {"name": {"type": "string"}},
                    "required": ["name"],
                    "additionalProperties": false
                },
                "Result": {"anyOf": [
                    {"$ref": "#/definitions/PassFail"},
                    {"$ref": "#/definitions/Text"}
                ]},
                "PassFail": {
                    "type": "object",
                    "properties": {"type": {"type": "string"}, "pass": {"type": "boolean"},
                                   "featureStatus": {"$ref": "#/definitions/FeatureStatus"}},
                    "required": ["type", "pass"],
                    "additionalProperties": false
                },
                "Text": {
                    "type": "object",
                    "properties": {"type": {"type": "string"}, "text": {"type": "string"}},
                    "required": ["type"],
                    "additionalProperties": false
                },
                "FeatureStatus": {"type": "number", "enum": [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]}
            }
        }))
    }

    #[test]
    fn closed_objects_reject_unknown_keys() {
        let s = schema();
        assert!(s.is_valid(&json!({"design": {"parts": {"p1": {"name": "A"}}}})));
        let e = s.validate(&json!({"design": {"parts": {"p1": {"name": "A", "x": 1}}}}));
        assert_eq!(e.len(), 1);
        assert_eq!(e[0].instance_path, "/design/parts/p1/x");
        assert_eq!(e[0].keyword, "false");
        assert!(!s.is_valid(&json!({"other": {}})));
    }

    #[test]
    fn open_map_of_configurations() {
        let s = schema();
        assert!(s.is_valid(&json!({"configuredDesign": {"cfg-1": {}, "cfg/2": {"parts": {}}}})));
        let e = s.validate(&json!({"configuredDesign": {"a/b": {"parts": 3}}}));
        assert_eq!(e[0].instance_path, "/configuredDesign/a~1b/parts");
        assert_eq!(e[0].keyword, "type");
    }

    #[test]
    fn any_of_accepts_overlapping_alternatives() {
        let s = schema();
        // Matches both alternatives: accepted (no exclusivity).
        assert!(s.is_valid(&json!({"design": {"results": {"r": {"type": "t", "pass": true}}}})));
        assert!(s.is_valid(&json!({"design": {"results": {"r": {"type": "t"}}}})));
        let e = s.validate(&json!({"design": {"results": {"r": {"pass": true}}}}));
        assert_eq!(e[0].keyword, "anyOf");
        assert!(s.is_valid(&json!({"design": {"results": {"r": {"type": "t", "pass": false, "featureStatus": 9.0}}}})));
        assert!(!s.is_valid(&json!({"design": {"results": {"r": {"type": "t", "pass": false, "featureStatus": 10}}}})));
    }

    #[test]
    fn numeric_string_and_array_keywords() {
        let s = Schema::from_value(json!({
            "type": "array",
            "items": {"type": "integer", "minimum": 0, "exclusiveMaximum": 4},
            "minItems": 1, "maxItems": 3, "uniqueItems": true
        }));
        assert!(s.is_valid(&json!([0, 1.0, 3])));
        assert!(!s.is_valid(&json!([])));
        assert!(!s.is_valid(&json!([1, 1])));
        assert!(!s.is_valid(&json!([4])));
        assert!(!s.is_valid(&json!([0.5])));
        assert!(!s.is_valid(&json!([0, 1, 2, 3])));
        let t =
            Schema::from_value(json!({"type": "string", "minLength": 2, "pattern": "^H[0-9]+$"}));
        assert!(t.is_valid(&json!("H12")));
        assert!(!t.is_valid(&json!("H")));
        assert!(!t.is_valid(&json!("X12")));
        let u = Schema::from_value(json!({"type": ["number", "null"], "multipleOf": 0.5}));
        assert!(u.is_valid(&json!(null)));
        assert!(u.is_valid(&json!(1.5)));
        assert!(!u.is_valid(&json!(1.2)));
        assert!(!u.is_valid(&json!("1")));
    }

    #[test]
    fn missing_reference_fails() {
        let s = Schema::from_value(json!({"$ref": "#/definitions/Nope"}));
        assert_eq!(s.validate(&json!(1))[0].keyword, "$ref");
        assert!(Schema::parse("{").is_err());
    }
}
