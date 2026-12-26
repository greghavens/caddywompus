//! The ordered JSON values the host writes, and the formatted layout it writes them in.
//!
//! The per-user program list, new manifests and new editor launch files all share one
//! layout:
//!
//! * an object opens with `{` and a newline; every member sits on its own line, indented
//!   with one tab per nesting level, with a tab after the colon; members end with `,` and a
//!   newline except the last, which ends with a newline; the closing `}` is indented one
//!   tab less than the members (an empty object is `{`, a newline, then that indent and
//!   `}`);
//! * an array stays on one line: `[`, the elements separated by `, `, then `]`; an opening
//!   `[` still counts as a nesting level for the objects inside it;
//! * `true`, `false`, `null` and integers are bare;
//! * strings escape `"`, `\` and `\b \f \n \r \t`; any other byte below 0x20 becomes
//!   `\u00xx` with lower-case hex; `/` and non-ASCII text are written as they are;
//! * nothing follows the final closing bracket: no newline, no byte-order mark.
//!
//! Member order is the order of insertion, which is why this module has its own value type.

use std::fmt::Write as _;

/// A JSON value whose object members keep their insertion order.
#[derive(Clone, Debug, PartialEq)]
pub enum JsonValue {
    /// `null`.
    Null,
    /// A boolean.
    Bool(bool),
    /// An integer.
    Int(i64),
    /// A string.
    Str(String),
    /// An array.
    Array(Vec<JsonValue>),
    /// An object, members in order.
    Object(JsonObject),
}

impl From<bool> for JsonValue {
    fn from(value: bool) -> Self {
        Self::Bool(value)
    }
}

impl From<i64> for JsonValue {
    fn from(value: i64) -> Self {
        Self::Int(value)
    }
}

impl From<i32> for JsonValue {
    fn from(value: i32) -> Self {
        Self::Int(i64::from(value))
    }
}

impl From<&str> for JsonValue {
    fn from(value: &str) -> Self {
        Self::Str(value.to_owned())
    }
}

impl From<String> for JsonValue {
    fn from(value: String) -> Self {
        Self::Str(value)
    }
}

impl From<JsonObject> for JsonValue {
    fn from(value: JsonObject) -> Self {
        Self::Object(value)
    }
}

/// An object whose members keep their insertion order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct JsonObject {
    members: Vec<(String, JsonValue)>,
}

impl JsonObject {
    /// An empty object.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Builder form of [`JsonObject::set`].
    #[must_use]
    pub fn with(mut self, key: &str, value: impl Into<JsonValue>) -> Self {
        self.set(key, value);
        self
    }

    /// Sets a member: an existing key keeps its position and takes the new value, a new key
    /// is appended.
    pub fn set(&mut self, key: &str, value: impl Into<JsonValue>) {
        let value = value.into();
        match self.members.iter_mut().find(|(name, _)| name == key) {
            Some((_, slot)) => *slot = value,
            None => self.members.push((key.to_owned(), value)),
        }
    }

    /// A member's value.
    #[must_use]
    pub fn get(&self, key: &str) -> Option<&JsonValue> {
        self.members
            .iter()
            .find(|(name, _)| name == key)
            .map(|(_, value)| value)
    }

    /// A member's value, mutable.
    pub fn get_mut(&mut self, key: &str) -> Option<&mut JsonValue> {
        self.members
            .iter_mut()
            .find(|(name, _)| name == key)
            .map(|(_, value)| value)
    }

    /// The member names in order.
    pub fn keys(&self) -> impl Iterator<Item = &str> {
        self.members.iter().map(|(name, _)| name.as_str())
    }

    /// The number of members.
    #[must_use]
    pub fn len(&self) -> usize {
        self.members.len()
    }

    /// Whether the object has no members.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.members.is_empty()
    }
}

impl JsonValue {
    /// Parses JSON text, keeping object members in document order (a repeated key keeps
    /// its first position and its last value). Non-integer numbers are not part of the
    /// files the host reads and are refused.
    pub fn parse(text: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(text)
    }

    /// The object, when this is one.
    #[must_use]
    pub const fn as_object(&self) -> Option<&JsonObject> {
        match self {
            Self::Object(object) => Some(object),
            _ => None,
        }
    }

    /// The object, mutable, when this is one.
    pub fn as_object_mut(&mut self) -> Option<&mut JsonObject> {
        match self {
            Self::Object(object) => Some(object),
            _ => None,
        }
    }

    /// The array, mutable, when this is one.
    pub fn as_array_mut(&mut self) -> Option<&mut Vec<Self>> {
        match self {
            Self::Array(items) => Some(items),
            _ => None,
        }
    }
}

struct ValueVisitor;

impl<'de> serde::de::Visitor<'de> for ValueVisitor {
    type Value = JsonValue;

    fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("a JSON value with integer numbers")
    }

    fn visit_unit<E>(self) -> Result<JsonValue, E> {
        Ok(JsonValue::Null)
    }

    fn visit_bool<E>(self, value: bool) -> Result<JsonValue, E> {
        Ok(JsonValue::Bool(value))
    }

    fn visit_i64<E>(self, value: i64) -> Result<JsonValue, E> {
        Ok(JsonValue::Int(value))
    }

    fn visit_u64<E: serde::de::Error>(self, value: u64) -> Result<JsonValue, E> {
        i64::try_from(value)
            .map(JsonValue::Int)
            .map_err(|_| E::custom("an integer is too large"))
    }

    fn visit_str<E>(self, value: &str) -> Result<JsonValue, E> {
        Ok(JsonValue::Str(value.to_owned()))
    }

    fn visit_string<E>(self, value: String) -> Result<JsonValue, E> {
        Ok(JsonValue::Str(value))
    }

    fn visit_seq<A: serde::de::SeqAccess<'de>>(self, mut seq: A) -> Result<JsonValue, A::Error> {
        let mut items = Vec::new();
        while let Some(item) = seq.next_element::<JsonValue>()? {
            items.push(item);
        }
        Ok(JsonValue::Array(items))
    }

    fn visit_map<A: serde::de::MapAccess<'de>>(self, mut map: A) -> Result<JsonValue, A::Error> {
        let mut object = JsonObject::new();
        while let Some((key, value)) = map.next_entry::<String, JsonValue>()? {
            object.set(&key, value);
        }
        Ok(JsonValue::Object(object))
    }
}

impl<'de> serde::Deserialize<'de> for JsonValue {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        deserializer.deserialize_any(ValueVisitor)
    }
}

/// Writes a value in the formatted layout.
#[must_use]
pub fn to_formatted(value: &JsonValue) -> String {
    let mut out = String::new();
    write_value(value, 0, &mut out);
    out
}

fn indent(depth: usize, out: &mut String) {
    for _ in 0..depth {
        out.push('\t');
    }
}

fn write_value(value: &JsonValue, depth: usize, out: &mut String) {
    match value {
        JsonValue::Null => out.push_str("null"),
        JsonValue::Bool(true) => out.push_str("true"),
        JsonValue::Bool(false) => out.push_str("false"),
        JsonValue::Int(number) => {
            let _ = write!(out, "{number}");
        }
        JsonValue::Str(text) => write_string(text, out),
        JsonValue::Array(items) => {
            out.push('[');
            for (index, item) in items.iter().enumerate() {
                if index > 0 {
                    out.push_str(", ");
                }
                write_value(item, depth + 1, out);
            }
            out.push(']');
        }
        JsonValue::Object(object) => {
            let depth = depth + 1;
            out.push_str("{\n");
            let last = object.members.len().saturating_sub(1);
            for (index, (key, member)) in object.members.iter().enumerate() {
                indent(depth, out);
                write_string(key, out);
                out.push_str(":\t");
                write_value(member, depth, out);
                if index != last {
                    out.push(',');
                }
                out.push('\n');
            }
            indent(depth - 1, out);
            out.push('}');
        }
    }
}

fn write_string(text: &str, out: &mut String) {
    out.push('"');
    for character in text.chars() {
        match character {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{8}' => out.push_str("\\b"),
            '\u{c}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            control if u32::from(control) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", u32::from(control));
            }
            other => out.push(other),
        }
    }
    out.push('"');
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_containers() {
        assert_eq!(to_formatted(&JsonValue::Object(JsonObject::new())), "{\n}");
        let nested = JsonObject::new().with("inner", JsonObject::new());
        assert_eq!(to_formatted(&nested.into()), "{\n\t\"inner\":\t{\n\t}\n}");
        let list = JsonObject::new().with("loadedScripts", JsonValue::Array(Vec::new()));
        assert_eq!(to_formatted(&list.into()), "{\n\t\"loadedScripts\":\t[]\n}");
    }

    #[test]
    fn objects_inside_arrays_indent_past_the_bracket() {
        let record = |name: &str, run: bool| {
            JsonValue::Object(
                JsonObject::new()
                    .with("name", name)
                    .with("location", 6)
                    .with("runOnStartup", run),
            )
        };
        let root = JsonObject::new().with(
            "loadedScripts",
            JsonValue::Array(vec![record("A", true), record("B", false)]),
        );
        assert_eq!(
            to_formatted(&root.into()),
            "{\n\t\"loadedScripts\":\t[{\n\t\t\t\"name\":\t\"A\",\n\t\t\t\"location\":\t6,\n\t\t\t\
             \"runOnStartup\":\ttrue\n\t\t}, {\n\t\t\t\"name\":\t\"B\",\n\t\t\t\"location\":\t6,\
             \n\t\t\t\"runOnStartup\":\tfalse\n\t\t}]\n}"
        );
    }

    #[test]
    fn nested_objects_and_scalars() {
        let manifest = JsonObject::new()
            .with("product", "Fusion")
            .with("description", JsonObject::new().with("", "text"))
            .with("editEnabled", true)
            .with("missing", JsonValue::Null);
        assert_eq!(
            to_formatted(&manifest.into()),
            "{\n\t\"product\":\t\"Fusion\",\n\t\"description\":\t{\n\t\t\"\":\t\"text\"\n\t},\
             \n\t\"editEnabled\":\ttrue,\n\t\"missing\":\tnull\n}"
        );
    }

    #[test]
    fn string_escapes() {
        let text = "q\" b\\ /é \u{8}\u{c}\n\r\t\u{1}\u{1f}";
        assert_eq!(
            to_formatted(&JsonValue::from(text)),
            "\"q\\\" b\\\\ /é \\b\\f\\n\\r\\t\\u0001\\u001f\""
        );
    }

    #[test]
    fn parsing_keeps_member_order() {
        let text = r#"{"zeta": 1, "alpha": {"b": [true, null, "x"], "a": -2}, "mid": "m"}"#;
        let value = JsonValue::parse(text).unwrap();
        let object = value.as_object().unwrap();
        assert_eq!(object.keys().collect::<Vec<_>>(), ["zeta", "alpha", "mid"]);
        let inner = object.get("alpha").unwrap().as_object().unwrap();
        assert_eq!(inner.keys().collect::<Vec<_>>(), ["b", "a"]);
        assert_eq!(inner.get("a"), Some(&JsonValue::Int(-2)));
        assert_eq!(
            inner.get("b"),
            Some(&JsonValue::Array(vec![
                JsonValue::Bool(true),
                JsonValue::Null,
                JsonValue::from("x")
            ]))
        );
        let repeated = JsonValue::parse(r#"{"a": 1, "b": 2, "a": 3}"#).unwrap();
        let repeated = repeated.as_object().unwrap();
        assert_eq!(repeated.keys().collect::<Vec<_>>(), ["a", "b"]);
        assert_eq!(repeated.get("a"), Some(&JsonValue::Int(3)));
        assert!(JsonValue::parse("1.5").is_err());
        assert!(JsonValue::parse("18446744073709551615").is_err());
        assert!(JsonValue::parse("{").is_err());
        let mut list = JsonValue::parse("[1]").unwrap();
        list.as_array_mut().unwrap().push(JsonValue::Int(2));
        assert_eq!(to_formatted(&list), "[1, 2]");
        let mut root = JsonValue::parse(r#"{"k": 0}"#).unwrap();
        root.as_object_mut().unwrap().set("k", 9);
        assert_eq!(to_formatted(&root), "{\n\t\"k\":\t9\n}");
        assert!(JsonValue::Null.as_object().is_none());
    }

    #[test]
    fn set_keeps_positions_and_appends_new_keys() {
        let mut object = JsonObject::new().with("a", 1).with("b", 2).with("c", 3);
        object.set("b", "two");
        object.set("d", false);
        assert_eq!(object.keys().collect::<Vec<_>>(), ["a", "b", "c", "d"]);
        assert_eq!(object.get("b"), Some(&JsonValue::from("two")));
        assert_eq!(object.len(), 4);
        if let Some(JsonValue::Int(value)) = object.get_mut("a") {
            *value = 10;
        }
        assert_eq!(object.get("a"), Some(&JsonValue::Int(10)));
        assert!(!object.is_empty());
    }
}
