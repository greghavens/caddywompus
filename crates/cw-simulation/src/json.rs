//! A minimal lossless JSON reader and writer: object member order, string
//! literals (escapes included) and number literals are preserved verbatim,
//! so a parsed document writes back byte-for-byte apart from inter-token
//! whitespace. Object keys are re-encoded with the standard minimal
//! escapes. The material document (§22.4) and the Scalaris project
//! documents (ext §4) both rely on that.

use crate::error::{ErrorCode, SimError};

/// A malformed JSON document (code 1).
fn config_err(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::Unexpected, message)
}

/// Nesting deeper than this is rejected; the material document is
/// three levels deep.
pub const MAX_DEPTH: usize = 64;

/// A parsed JSON value.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Json {
    /// The null literal.
    Null,
    /// A boolean.
    Bool(bool),
    /// A number, kept as the literal text.
    Number(String),
    /// A string, kept as the literal source including quotes and
    /// escapes.
    StringLit(String),
    /// An array.
    Array(Vec<Json>),
    /// An object, members in document order.
    Object(Vec<(String, Json)>),
}

impl Json {
    /// A string value, encoded with the standard minimal escapes.
    #[must_use]
    pub fn string(text: &str) -> Self {
        Json::StringLit(encode_key(text))
    }

    /// A number value from a finite `f64`, in Rust's shortest round-trip
    /// form; a non-finite value becomes `null`.
    #[must_use]
    pub fn number(value: f64) -> Self {
        if value.is_finite() {
            Json::Number(format!("{value:?}"))
        } else {
            Json::Null
        }
    }

    /// An integer number value.
    #[must_use]
    pub fn integer(value: i64) -> Self {
        Json::Number(value.to_string())
    }

    /// The object members when this is an object.
    #[must_use]
    pub fn as_object(&self) -> Option<&[(String, Json)]> {
        match self {
            Json::Object(members) => Some(members),
            _ => None,
        }
    }

    /// The boolean when this is a boolean.
    #[must_use]
    pub const fn as_bool(&self) -> Option<bool> {
        match self {
            Json::Bool(b) => Some(*b),
            _ => None,
        }
    }

    /// Sets an object member, replacing an existing member of that key in
    /// place or appending a new one. Does nothing on a non-object.
    pub fn set(&mut self, key: &str, value: Json) {
        if let Json::Object(members) = self {
            if let Some(slot) = members.iter_mut().find(|(k, _)| k == key) {
                slot.1 = value;
            } else {
                members.push((key.to_owned(), value));
            }
        }
    }
    /// Object member lookup by key.
    #[must_use]
    pub fn get(&self, key: &str) -> Option<&Json> {
        match self {
            Json::Object(members) => members.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }

    /// The array items when this is an array.
    #[must_use]
    pub fn as_array(&self) -> Option<&[Json]> {
        match self {
            Json::Array(items) => Some(items),
            _ => None,
        }
    }

    /// The decoded text of a string literal.
    #[must_use]
    pub fn text(&self) -> Option<String> {
        match self {
            Json::StringLit(literal) => Some(decode_string_literal(literal)),
            _ => None,
        }
    }

    /// The value as `i64` when the number literal is an integer.
    #[must_use]
    pub fn as_i64(&self) -> Option<i64> {
        match self {
            Json::Number(literal) => literal.parse().ok(),
            _ => None,
        }
    }

    /// The value as `f64`.
    #[must_use]
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Json::Number(literal) => literal.parse().ok(),
            _ => None,
        }
    }
}

/// Decode a string literal's escapes (`\"`, `\\`, `\/`, `\b`, `\f`,
/// `\n`, `\r`, `\t` and `\uXXXX` with surrogate pairs); unknown
/// escapes pass through as written.
fn decode_string_literal(literal: &str) -> String {
    let bytes = literal.as_bytes();
    let mut out = String::with_capacity(literal.len());
    let mut i = 1; // skip the opening quote
    while i < bytes.len() {
        match bytes[i] {
            b'"' => break,
            b'\\' => {
                i += 1;
                if i >= bytes.len() {
                    break;
                }
                match bytes[i] {
                    b'"' => out.push('"'),
                    b'\\' => out.push('\\'),
                    b'/' => out.push('/'),
                    b'b' => out.push('\u{8}'),
                    b'f' => out.push('\u{c}'),
                    b'n' => out.push('\n'),
                    b'r' => out.push('\r'),
                    b't' => out.push('\t'),
                    b'u' => {
                        if let Some((c, consumed)) = decode_unicode_escape(bytes, i + 1) {
                            out.push(c);
                            i += consumed;
                        }
                    }
                    _ => {
                        out.push('\\');
                        out.push(bytes[i] as char);
                    }
                }
            }
            // Raw UTF-8: copy the whole sequence (continuation bytes
            // are >= 0x80).
            _ if bytes[i] >= 0x80 => {
                let start = i;
                i += 1;
                while i < bytes.len() && bytes[i] >= 0x80 {
                    i += 1;
                }
                if let Ok(slice) = std::str::from_utf8(&bytes[start..i]) {
                    out.push_str(slice);
                }
            }
            _ => out.push(bytes[i] as char),
        }
        i += 1;
    }
    out
}

/// Decode the `\uXXXX` escape starting at `pos` (the four hex
/// digits), joining a surrogate pair when one follows; the returned
/// count is the number of escape bytes consumed after the `u`.
fn decode_unicode_escape(bytes: &[u8], pos: usize) -> Option<(char, usize)> {
    let hi = hex4(bytes, pos)?;
    let lo = hex4(bytes, pos + 6).filter(|&lo| {
        (0xD800..0xDC00).contains(&hi)
            && bytes.get(pos + 4) == Some(&b'\\')
            && bytes.get(pos + 5) == Some(&b'u')
            && (0xDC00..0xE000).contains(&lo)
    });
    if let Some(lo) = lo {
        let combined = 0x10000 + ((u32::from(hi) - 0xD800) << 10) + (u32::from(lo) - 0xDC00);
        return char::from_u32(combined).map(|c| (c, 10));
    }
    Some((char::from_u32(u32::from(hi)).unwrap_or('\u{fffd}'), 4))
}

fn hex4(bytes: &[u8], pos: usize) -> Option<u16> {
    let mut value = 0u16;
    for &b in bytes.get(pos..pos + 4)? {
        let digit = match b {
            b'0'..=b'9' => b - b'0',
            b'a'..=b'f' => b - b'a' + 10,
            b'A'..=b'F' => b - b'A' + 10,
            _ => return None,
        };
        value = value * 16 + u16::from(digit);
    }
    Some(value)
}

/// Encode an object key with the standard minimal escapes.
pub(crate) fn encode_key(key: &str) -> String {
    let mut out = String::with_capacity(key.len() + 2);
    out.push('"');
    for c in key.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{8}' => out.push_str("\\b"),
            '\u{c}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if u32::from(c) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// Serialize a value; string and number literals are written
/// verbatim.
#[must_use]
pub fn to_text(value: &Json) -> String {
    let mut out = String::new();
    write_value(value, &mut out);
    out
}

fn write_value(value: &Json, out: &mut String) {
    match value {
        Json::Null => out.push_str("null"),
        Json::Bool(true) => out.push_str("true"),
        Json::Bool(false) => out.push_str("false"),
        Json::Number(literal) => out.push_str(literal),
        Json::StringLit(literal) => out.push_str(literal),
        Json::Array(items) => {
            out.push('[');
            for (i, item) in items.iter().enumerate() {
                if i > 0 {
                    out.push(',');
                }
                write_value(item, out);
            }
            out.push(']');
        }
        Json::Object(members) => {
            out.push('{');
            for (i, (key, item)) in members.iter().enumerate() {
                if i > 0 {
                    out.push(',');
                }
                out.push_str(&encode_key(key));
                out.push(':');
                write_value(item, out);
            }
            out.push('}');
        }
    }
}

struct Scanner<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl Scanner<'_> {
    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn skip_ws(&mut self) {
        while matches!(
            self.peek(),
            Some(b' ') | Some(b'\t') | Some(b'\r') | Some(b'\n')
        ) {
            self.pos += 1;
        }
    }

    fn literal(&mut self, word: &str) -> Result<(), SimError> {
        if self.bytes[self.pos..].starts_with(word.as_bytes()) {
            self.pos += word.len();
            Ok(())
        } else {
            Err(config_err("invalid JSON literal"))
        }
    }

    fn value(&mut self, depth: usize) -> Result<Json, SimError> {
        if depth > MAX_DEPTH {
            return Err(config_err("nesting deeper than the supported maximum"));
        }
        match self.peek() {
            Some(b'{') => self.object(depth),
            Some(b'[') => self.array(depth),
            Some(b'"') => Ok(Json::StringLit(self.string_literal()?)),
            Some(b't') => {
                self.literal("true")?;
                Ok(Json::Bool(true))
            }
            Some(b'f') => {
                self.literal("false")?;
                Ok(Json::Bool(false))
            }
            Some(b'n') => {
                self.literal("null")?;
                Ok(Json::Null)
            }
            Some(b'-') | Some(b'0'..=b'9') => self.number(),
            _ => Err(config_err(
                "unexpected character where a JSON value belongs",
            )),
        }
    }

    fn object(&mut self, depth: usize) -> Result<Json, SimError> {
        self.pos += 1; // '{'
        let mut members = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Ok(Json::Object(members));
        }
        loop {
            self.skip_ws();
            if self.peek() != Some(b'"') {
                return Err(config_err("object key must be a string"));
            }
            let key = decode_string_literal(&self.string_literal()?);
            self.skip_ws();
            if self.peek() != Some(b':') {
                return Err(config_err("expected ':' between object key and value"));
            }
            self.pos += 1;
            self.skip_ws();
            let value = self.value(depth + 1)?;
            members.push((key, value));
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b'}') => {
                    self.pos += 1;
                    return Ok(Json::Object(members));
                }
                _ => return Err(config_err("expected ',' or '}' in object")),
            }
        }
    }

    fn array(&mut self, depth: usize) -> Result<Json, SimError> {
        self.pos += 1; // '['
        let mut items = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Ok(Json::Array(items));
        }
        loop {
            self.skip_ws();
            items.push(self.value(depth + 1)?);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b']') => {
                    self.pos += 1;
                    return Ok(Json::Array(items));
                }
                _ => return Err(config_err("expected ',' or ']' in array")),
            }
        }
    }

    fn number(&mut self) -> Result<Json, SimError> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        while let Some(c) = self.peek() {
            let continues = c.is_ascii_digit()
                || c == b'.'
                || matches!(c, b'e' | b'E')
                || (matches!(c, b'+' | b'-')
                    && matches!(self.bytes.get(self.pos - 1), Some(b'e' | b'E')));
            if !continues {
                break;
            }
            self.pos += 1;
        }
        let text = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|_| config_err("invalid JSON number"))?;
        text.parse::<f64>()
            .map(|_| Json::Number(text.to_owned()))
            .map_err(|_| config_err("invalid JSON number"))
    }

    /// Scan one string literal, keeping the source slice including
    /// the quotes and escapes.
    fn string_literal(&mut self) -> Result<String, SimError> {
        let start = self.pos;
        self.pos += 1; // opening quote
        loop {
            let c = self
                .peek()
                .ok_or_else(|| config_err("unterminated JSON string"))?;
            self.pos += 1;
            match c {
                b'"' => {
                    return std::str::from_utf8(&self.bytes[start..self.pos])
                        .map(str::to_owned)
                        .map_err(|_| config_err("invalid JSON string"));
                }
                b'\\' => {
                    let e = self
                        .peek()
                        .ok_or_else(|| config_err("unterminated escape"))?;
                    self.pos += 1;
                    if e == b'u' {
                        for _ in 0..4 {
                            let digit = self
                                .peek()
                                .ok_or_else(|| config_err("truncated \\u escape"))?;
                            if !digit.is_ascii_hexdigit() {
                                return Err(config_err("invalid hex digit in \\u escape"));
                            }
                            self.pos += 1;
                        }
                    }
                }
                _ => {}
            }
        }
    }
}

/// Parse a JSON document.
pub fn parse(text: &str) -> Result<Json, SimError> {
    let mut scanner = Scanner {
        bytes: text.as_bytes(),
        pos: 0,
    };
    scanner.skip_ws();
    let value = scanner.value(0)?;
    scanner.skip_ws();
    if scanner.pos != scanner.bytes.len() {
        return Err(config_err("content after the JSON document"));
    }
    Ok(value)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_keeps_order_and_literals() {
        let text = r#"{"b":1.50,"a":"x\u0041","c":[true,null,-0]}"#;
        assert_eq!(to_text(&parse(text).unwrap()), text);
    }

    #[test]
    fn constructors_and_set() {
        let mut obj = Json::Object(Vec::new());
        obj.set("name", Json::string("a\"b"));
        obj.set("n", Json::number(2.5));
        obj.set("i", Json::integer(-3));
        obj.set("name", Json::string("c"));
        assert_eq!(to_text(&obj), r#"{"name":"c","n":2.5,"i":-3}"#);
        assert_eq!(Json::number(f64::NAN), Json::Null);
        assert_eq!(obj.get("name").and_then(Json::text).as_deref(), Some("c"));
        assert_eq!(Json::Bool(true).as_bool(), Some(true));
        assert_eq!(obj.as_object().map(<[_]>::len), Some(3));
    }

    #[test]
    fn malformed_documents_fail_with_code_1() {
        for bad in ["", "{", "[1,]", "{\"a\" 1}", "1 2", "\"abc"] {
            let err = parse(bad).unwrap_err();
            assert_eq!(err.code(), ErrorCode::Unexpected, "{bad}");
        }
    }
}
