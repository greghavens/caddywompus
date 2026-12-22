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
