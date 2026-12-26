//! Value semantics of the generators' data: numbers, text and the formats the
//! generated library data uses.
//!
//! The generator input is a keyed record whose values keep the distinction
//! between whole numbers and decimals (a count `2` and a length `0.39` are
//! written differently), and the outputs format numbers with the shortest
//! round-trip text (`0.1`, `1.0`, `5e-05`), with correctly rounded fixed
//! decimals, and as JSON and XML text in one exact layout. This module holds
//! those rules.

use std::fmt::Write as _;

/// One value of a generator record.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// Absent value (`null`).
    None,
    /// Truth value.
    Bool(bool),
    /// Whole number.
    Int(i64),
    /// Decimal number.
    Float(f64),
    /// Text.
    Str(String),
    /// Ordered list.
    List(Vec<Value>),
    /// Ordered keyed record.
    Map(Vec<(String, Value)>),
}

impl Value {
    /// The number as a decimal (whole numbers and truth values convert).
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Float(v) => Some(*v),
            Self::Int(v) => Some(*v as f64),
            Self::Bool(b) => Some(f64::from(u8::from(*b))),
            _ => None,
        }
    }

    /// The value as a whole number (decimals are not converted).
    pub fn as_i64(&self) -> Option<i64> {
        match self {
            Self::Int(v) => Some(*v),
            Self::Bool(b) => Some(i64::from(*b)),
            _ => None,
        }
    }

    /// The text, when the value is text.
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s),
            _ => None,
        }
    }

    /// Truth of the value: false for `None`, `false`, zero, empty text and empty
    /// collections.
    pub fn truthy(&self) -> bool {
        match self {
            Self::None => false,
            Self::Bool(b) => *b,
            Self::Int(v) => *v != 0,
            Self::Float(v) => *v != 0.0,
            Self::Str(s) => !s.is_empty(),
            Self::List(l) => !l.is_empty(),
            Self::Map(m) => !m.is_empty(),
        }
    }

    /// The text form (`str()` of the value): numbers in shortest form, truth
    /// values as `True`/`False`.
    pub fn to_text(&self) -> String {
        match self {
            Self::None => "None".into(),
            Self::Bool(true) => "True".into(),
            Self::Bool(false) => "False".into(),
            Self::Int(v) => v.to_string(),
            Self::Float(v) => repr(*v),
            Self::Str(s) => s.clone(),
            Self::List(_) | Self::Map(_) => {
                let mut out = String::new();
                write_repr(self, &mut out);
                out
            }
        }
    }
}

fn write_repr(v: &Value, out: &mut String) {
    match v {
        Value::Str(s) => {
            let q = if s.contains('\'') && !s.contains('"') {
                '"'
            } else {
                '\''
            };
            out.push(q);
            for c in s.chars() {
                match c {
                    '\\' => out.push_str("\\\\"),
                    '\n' => out.push_str("\\n"),
                    '\r' => out.push_str("\\r"),
                    '\t' => out.push_str("\\t"),
                    c if c == q => {
                        out.push('\\');
                        out.push(c);
                    }
                    c => out.push(c),
                }
            }
            out.push(q);
        }
        Value::List(items) => {
            out.push('[');
            for (i, x) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                write_repr(x, out);
            }
            out.push(']');
        }
        Value::Map(items) => {
            out.push('{');
            for (i, (k, x)) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                write_repr(&Value::Str(k.clone()), out);
                out.push_str(": ");
                write_repr(x, out);
            }
            out.push('}');
        }
        other => out.push_str(&other.to_text()),
    }
}

/// A number that keeps whole numbers and decimals apart, with the arithmetic
/// rules of the generator data: whole numbers stay whole under `+`, `-`, `*`
/// and floor division, any decimal operand makes a decimal, true division is
/// always decimal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Num {
    /// Whole number.
    Int(i64),
    /// Decimal number.
    Float(f64),
}

impl Num {
    /// The value as a decimal.
    pub fn f(self) -> f64 {
        match self {
            Self::Int(v) => v as f64,
            Self::Float(v) => v,
        }
    }

    /// True for a whole number.
    pub fn is_int(self) -> bool {
        matches!(self, Self::Int(_))
    }

    /// Text form: whole numbers plainly, decimals in shortest round-trip form.
    pub fn text(self) -> String {
        match self {
            Self::Int(v) => v.to_string(),
            Self::Float(v) => repr(v),
        }
    }

    /// Rounds to `ndigits` decimals; a whole number stays whole (and is
    /// rounded only for negative `ndigits`).
    pub fn round(self, ndigits: i32) -> Num {
        match self {
            Self::Int(v) => {
                if ndigits >= 0 {
                    Self::Int(v)
                } else {
                    let p = 10i64.pow((-ndigits) as u32);
                    let q = v.div_euclid(p);
                    let r = v.rem_euclid(p);
                    let twice = 2 * r;
                    let q = if twice > p || (twice == p && q % 2 != 0) {
                        q + 1
                    } else {
                        q
                    };
                    Self::Int(q * p)
                }
            }
            Self::Float(v) => Self::Float(round(v, ndigits)),
        }
    }

    /// Smaller of two numbers; the first wins ties (keeps its kind).
    pub fn min(self, o: Num) -> Num {
        if o.f() < self.f() { o } else { self }
    }

    /// Larger of two numbers; the first wins ties (keeps its kind).
    pub fn max(self, o: Num) -> Num {
        if o.f() > self.f() { o } else { self }
    }

    /// Truth: non-zero.
    pub fn truthy(self) -> bool {
        self.f() != 0.0
    }

    fn bin(self, o: Num, i: fn(i64, i64) -> i64, f: fn(f64, f64) -> f64) -> Num {
        match (self, o) {
            (Self::Int(a), Self::Int(b)) => Self::Int(i(a, b)),
            (a, b) => Self::Float(f(a.f(), b.f())),
        }
    }
}

impl From<f64> for Num {
    fn from(v: f64) -> Self {
        Self::Float(v)
    }
}

impl From<i64> for Num {
    fn from(v: i64) -> Self {
        Self::Int(v)
    }
}

impl std::ops::Add for Num {
    type Output = Num;
    fn add(self, o: Num) -> Num {
        self.bin(o, |a, b| a + b, |a, b| a + b)
    }
}

impl std::ops::Sub for Num {
    type Output = Num;
    fn sub(self, o: Num) -> Num {
        self.bin(o, |a, b| a - b, |a, b| a - b)
    }
}

impl std::ops::Mul for Num {
    type Output = Num;
    fn mul(self, o: Num) -> Num {
        self.bin(o, |a, b| a * b, |a, b| a * b)
    }
}

impl std::ops::Div for Num {
    type Output = Num;
    fn div(self, o: Num) -> Num {
        Self::Float(self.f() / o.f())
    }
}

impl std::ops::Neg for Num {
    type Output = Num;
    fn neg(self) -> Num {
        match self {
            Self::Int(v) => Self::Int(-v),
            Self::Float(v) => Self::Float(-v),
        }
    }
}

impl Value {
    /// The value as a number (truth values count as whole numbers).
    pub fn as_num(&self) -> Option<Num> {
        match self {
            Self::Int(v) => Some(Num::Int(*v)),
            Self::Float(v) => Some(Num::Float(*v)),
            Self::Bool(b) => Some(Num::Int(i64::from(*b))),
            _ => None,
        }
    }
}

impl From<&str> for Value {
    fn from(v: &str) -> Self {
        Self::Str(v.into())
    }
}

impl From<String> for Value {
    fn from(v: String) -> Self {
        Self::Str(v)
    }
}

impl From<bool> for Value {
    fn from(v: bool) -> Self {
        Self::Bool(v)
    }
}

impl From<f64> for Value {
    fn from(v: f64) -> Self {
        Self::Float(v)
    }
}

impl From<i64> for Value {
    fn from(v: i64) -> Self {
        Self::Int(v)
    }
}

impl From<Num> for Value {
    fn from(n: Num) -> Self {
        match n {
            Num::Int(v) => Self::Int(v),
            Num::Float(v) => Self::Float(v),
        }
    }
}

/// Shortest round-trip text of a decimal: fixed form for exponents −4 to 15
/// (always with a fractional part, `1.0`), exponent form otherwise (`5e-05`,
/// `1.5e+16`); `nan`, `inf`, `-inf`; negative zero is `-0.0`.
pub fn repr(v: f64) -> String {
    if v.is_nan() {
        return "nan".into();
    }
    if v.is_infinite() {
        return if v > 0.0 { "inf".into() } else { "-inf".into() };
    }
    if v == 0.0 {
        return if v.is_sign_negative() {
            "-0.0".into()
        } else {
            "0.0".into()
        };
    }
    // Shortest digits and decimal exponent.
    let e = format!("{:e}", v);
    let (mant, exp) = e.split_once('e').unwrap_or((&e, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let neg = mant.starts_with('-');
    let digits: String = mant.chars().filter(char::is_ascii_digit).collect();
    let mut out = String::new();
    if neg {
        out.push('-');
    }
    if (-4..16).contains(&exp) {
        let point = exp + 1;
        if point <= 0 {
            out.push_str("0.");
            for _ in 0..(-point) {
                out.push('0');
            }
            out.push_str(&digits);
        } else {
            let p = point as usize;
            if digits.len() <= p {
                out.push_str(&digits);
                for _ in digits.len()..p {
                    out.push('0');
                }
                out.push_str(".0");
            } else {
                out.push_str(&digits[..p]);
                out.push('.');
                out.push_str(&digits[p..]);
            }
        }
    } else {
        out.push_str(&digits[..1]);
        if digits.len() > 1 {
            out.push('.');
            out.push_str(&digits[1..]);
        }
        let _ = write!(out, "e{}{:02}", if exp < 0 { '-' } else { '+' }, exp.abs());
    }
    out
}

/// Rounds to `ndigits` decimals, ties to even on the exact binary value (the
/// nearest decimal is found exactly, then converted back).
pub fn round(v: f64, ndigits: i32) -> f64 {
    if !v.is_finite() {
        return v;
    }
    if ndigits >= 0 {
        let s = format!("{:.*}", ndigits as usize, v);
        s.parse().unwrap_or(v)
    } else {
        let p = 10f64.powi(-ndigits);
        let q = round(v / p, 0);
        q * p
    }
}

/// Rounds to a whole number, ties to even.
pub fn round_int(v: f64) -> i64 {
    round(v, 0) as i64
}

/// Fixed-point text with `decimals` places, correctly rounded (ties to even on
/// the exact binary value).
pub fn fixed(v: f64, decimals: usize) -> String {
    format!("{:.*}", decimals, v)
}

/// Fixed text of a value first rounded to `decimals` places, as the library
/// writers produce coordinates.
pub fn fixed_rounded(v: f64, decimals: usize) -> String {
    fixed(round(v, decimals as i32), decimals)
}

/// Writes a value as JSON text with `", "` and `": "` separators, non-ASCII
/// escaped as `\uXXXX`.
pub fn json_dumps(v: &Value) -> String {
    let mut out = String::new();
    json_write(v, &mut out);
    out
}

fn json_write(v: &Value, out: &mut String) {
    match v {
        Value::None => out.push_str("null"),
        Value::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        Value::Int(i) => {
            let _ = write!(out, "{i}");
        }
        Value::Float(f) => {
            if f.is_nan() {
                out.push_str("NaN");
            } else if f.is_infinite() {
                out.push_str(if *f > 0.0 { "Infinity" } else { "-Infinity" });
            } else {
                out.push_str(&repr(*f));
            }
        }
        Value::Str(s) => json_string(s, out),
        Value::List(items) => {
            out.push('[');
            for (i, x) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                json_write(x, out);
            }
            out.push(']');
        }
        Value::Map(items) => {
            out.push('{');
            for (i, (k, x)) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                json_string(k, out);
                out.push_str(": ");
                json_write(x, out);
            }
            out.push('}');
        }
    }
}

fn json_string(s: &str, out: &mut String) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{8}' => out.push_str("\\b"),
            '\u{c}' => out.push_str("\\f"),
            c if (c as u32) < 0x20 || (c as u32) > 0x7e => {
                let mut buf = [0u16; 2];
                for u in c.encode_utf16(&mut buf) {
                    let _ = write!(out, "\\u{:04x}", u);
                }
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

/// A JSON reading failure with the byte position.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct JsonError {
    /// Byte offset where reading stopped.
    pub pos: usize,
    /// What was expected.
    pub message: String,
}

impl std::fmt::Display for JsonError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} at {}", self.message, self.pos)
    }
}

impl std::error::Error for JsonError {}

/// Reads JSON text: numbers with a fraction or exponent are decimals, others
/// whole numbers; `NaN`, `Infinity` and `-Infinity` are accepted; object keys
/// keep their order (a repeated key keeps its first position and the last value).
pub fn json_loads(text: &str) -> Result<Value, JsonError> {
    let mut p = JsonReader {
        s: text.as_bytes(),
        i: 0,
    };
    p.ws();
    let v = p.value()?;
    p.ws();
    if p.i != p.s.len() {
        return Err(p.err("extra data"));
    }
    Ok(v)
}

struct JsonReader<'a> {
    s: &'a [u8],
    i: usize,
}

impl JsonReader<'_> {
    fn err(&self, m: &str) -> JsonError {
        JsonError {
            pos: self.i,
            message: m.into(),
        }
    }

    fn ws(&mut self) {
        while self.i < self.s.len() && matches!(self.s[self.i], b' ' | b'\t' | b'\n' | b'\r') {
            self.i += 1;
        }
    }

    fn lit(&mut self, w: &str) -> bool {
        if self.s[self.i..].starts_with(w.as_bytes()) {
            self.i += w.len();
            true
        } else {
            false
        }
    }

    fn value(&mut self) -> Result<Value, JsonError> {
        let Some(&c) = self.s.get(self.i) else {
            return Err(self.err("expecting value"));
        };
        match c {
            b'{' => {
                self.i += 1;
                let mut items: Vec<(String, Value)> = Vec::new();
                self.ws();
                if self.s.get(self.i) == Some(&b'}') {
                    self.i += 1;
                    return Ok(Value::Map(items));
                }
                loop {
                    self.ws();
                    if self.s.get(self.i) != Some(&b'"') {
                        return Err(self.err("expecting property name enclosed in double quotes"));
                    }
                    let k = self.string()?;
                    self.ws();
                    if self.s.get(self.i) != Some(&b':') {
                        return Err(self.err("expecting ':' delimiter"));
                    }
                    self.i += 1;
                    self.ws();
                    let v = self.value()?;
                    match items.iter_mut().find(|(n, _)| *n == k) {
                        Some(slot) => slot.1 = v,
                        None => items.push((k, v)),
                    }
                    self.ws();
                    match self.s.get(self.i) {
                        Some(b',') => self.i += 1,
                        Some(b'}') => {
                            self.i += 1;
                            return Ok(Value::Map(items));
                        }
                        _ => return Err(self.err("expecting ',' delimiter")),
                    }
                }
            }
            b'[' => {
                self.i += 1;
                let mut items = Vec::new();
                self.ws();
                if self.s.get(self.i) == Some(&b']') {
                    self.i += 1;
                    return Ok(Value::List(items));
                }
                loop {
                    self.ws();
                    items.push(self.value()?);
                    self.ws();
                    match self.s.get(self.i) {
                        Some(b',') => self.i += 1,
                        Some(b']') => {
                            self.i += 1;
                            return Ok(Value::List(items));
                        }
                        _ => return Err(self.err("expecting ',' delimiter")),
                    }
                }
            }
            b'"' => Ok(Value::Str(self.string()?)),
            _ => {
                if self.lit("null") {
                    return Ok(Value::None);
                }
                if self.lit("true") {
                    return Ok(Value::Bool(true));
                }
                if self.lit("false") {
                    return Ok(Value::Bool(false));
                }
                if self.lit("NaN") {
                    return Ok(Value::Float(f64::NAN));
                }
                if self.lit("Infinity") {
                    return Ok(Value::Float(f64::INFINITY));
                }
                if self.lit("-Infinity") {
                    return Ok(Value::Float(f64::NEG_INFINITY));
                }
                self.number()
            }
        }
    }

    fn number(&mut self) -> Result<Value, JsonError> {
        let start = self.i;
        let b = self.s;
        let mut i = self.i;
        if b.get(i) == Some(&b'-') {
            i += 1;
        }
        match b.get(i) {
            Some(b'0') => i += 1,
            Some(c) if c.is_ascii_digit() => {
                while b.get(i).is_some_and(u8::is_ascii_digit) {
                    i += 1;
                }
            }
            _ => return Err(self.err("expecting value")),
        }
        let mut float = false;
        if b.get(i) == Some(&b'.') && b.get(i + 1).is_some_and(u8::is_ascii_digit) {
            float = true;
            i += 1;
            while b.get(i).is_some_and(u8::is_ascii_digit) {
                i += 1;
            }
        }
        if matches!(b.get(i), Some(b'e' | b'E')) {
            let mut j = i + 1;
            if matches!(b.get(j), Some(b'+' | b'-')) {
                j += 1;
            }
            if b.get(j).is_some_and(u8::is_ascii_digit) {
                float = true;
                while b.get(j).is_some_and(u8::is_ascii_digit) {
                    j += 1;
                }
                i = j;
            }
        }
        self.i = i;
        let t = std::str::from_utf8(&b[start..i]).unwrap_or("0");
        if float {
            Ok(Value::Float(t.parse().map_err(|_| self.err("bad number"))?))
        } else {
            match t.parse::<i64>() {
                Ok(v) => Ok(Value::Int(v)),
                Err(_) => Ok(Value::Float(t.parse().map_err(|_| self.err("bad number"))?)),
            }
        }
    }

    fn string(&mut self) -> Result<String, JsonError> {
        self.i += 1;
        let mut out: Vec<u16> = Vec::new();
        let mut text = String::new();
        loop {
            let Some(&c) = self.s.get(self.i) else {
                return Err(self.err("unterminated string"));
            };
            match c {
                b'"' => {
                    self.i += 1;
                    flush_utf16(&mut out, &mut text);
                    return Ok(text);
                }
                b'\\' => {
                    let Some(&e) = self.s.get(self.i + 1) else {
                        return Err(self.err("unterminated string"));
                    };
                    self.i += 2;
                    let ch = match e {
                        b'"' => '"',
                        b'\\' => '\\',
                        b'/' => '/',
                        b'b' => '\u{8}',
                        b'f' => '\u{c}',
                        b'n' => '\n',
                        b'r' => '\r',
                        b't' => '\t',
                        b'u' => {
                            let h = self
                                .s
                                .get(self.i..self.i + 4)
                                .and_then(|h| std::str::from_utf8(h).ok())
                                .and_then(|h| u16::from_str_radix(h, 16).ok())
                                .ok_or_else(|| self.err("invalid \\uXXXX escape"))?;
                            self.i += 4;
                            out.push(h);
                            continue;
                        }
                        _ => return Err(self.err("invalid \\escape")),
                    };
                    flush_utf16(&mut out, &mut text);
                    text.push(ch);
                }
                c if c < 0x20 => return Err(self.err("invalid control character")),
                _ => {
                    flush_utf16(&mut out, &mut text);
                    let rest = std::str::from_utf8(&self.s[self.i..])
                        .map_err(|_| self.err("invalid text"))?;
                    let ch = rest.chars().next().unwrap_or('\0');
                    text.push(ch);
                    self.i += ch.len_utf8();
                }
            }
        }
    }
}

fn flush_utf16(units: &mut Vec<u16>, text: &mut String) {
    if !units.is_empty() {
        text.push_str(&String::from_utf16_lossy(units));
        units.clear();
    }
}

/// Escapes XML text content (`&`, `<`, `>`).
pub fn xml_text(s: &str, out: &mut String) {
    for c in s.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            c => out.push(c),
        }
    }
}

/// Escapes an XML attribute value (`&`, `<`, `>`, `"`, line breaks and tabs as
/// character references).
pub fn xml_attr(s: &str, out: &mut String) {
    for c in s.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\r' => out.push_str("&#13;"),
            '\n' => out.push_str("&#10;"),
            '\t' => out.push_str("&#09;"),
            c => out.push(c),
        }
    }
}

/// A small XML element written in the compact layout of the library data:
/// attributes in insertion order, `<tag a="v" />` when it has no text and no
/// children, no line breaks.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct XmlNode {
    /// Tag name.
    pub tag: String,
    /// Attributes in order.
    pub attrs: Vec<(String, String)>,
    /// Text content (`None` or empty: none).
    pub text: Option<String>,
    /// Child elements.
    pub children: Vec<XmlNode>,
}

impl XmlNode {
    /// A new element.
    pub fn new(tag: &str) -> Self {
        Self {
            tag: tag.into(),
            ..Default::default()
        }
    }

    /// Sets an attribute (replacing an existing one in place).
    pub fn set(&mut self, k: &str, v: impl Into<String>) {
        let v = v.into();
        match self.attrs.iter_mut().find(|(n, _)| n == k) {
            Some(slot) => slot.1 = v,
            None => self.attrs.push((k.into(), v)),
        }
    }

    /// The attribute value.
    pub fn get(&self, k: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(n, _)| n == k)
            .map(|(_, v)| v.as_str())
    }

    /// The element as text.
    pub fn to_xml(&self) -> String {
        let mut out = String::new();
        self.write(&mut out);
        out
    }

    fn write(&self, out: &mut String) {
        out.push('<');
        out.push_str(&self.tag);
        for (k, v) in &self.attrs {
            out.push(' ');
            out.push_str(k);
            out.push_str("=\"");
            xml_attr(v, out);
            out.push('"');
        }
        let text = self.text.as_deref().unwrap_or("");
        if text.is_empty() && self.children.is_empty() {
            out.push_str(" />");
            return;
        }
        out.push('>');
        xml_text(text, out);
        for c in &self.children {
            c.write(out);
        }
        out.push_str("</");
        out.push_str(&self.tag);
        out.push('>');
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repr_matches_shortest_text() {
        let cases = [
            (0.1, "0.1"),
            (1.0, "1.0"),
            (-0.0, "-0.0"),
            (5e-05, "5e-05"),
            (0.0001, "0.0001"),
            (1e16, "1e+16"),
            (123456789012345.6, "123456789012345.6"),
            (2.0 / 3.0, "0.6666666666666666"),
            (1.5e-7, "1.5e-07"),
            (0.30000000000000004, "0.30000000000000004"),
        ];
        for (v, s) in cases {
            assert_eq!(repr(v), s, "{v}");
        }
    }

    #[test]
    fn rounding_and_fixed() {
        assert_eq!(round(2.675, 2), 2.67);
        assert_eq!(round(0.125, 2), 0.12);
        assert_eq!(round(0.375, 2), 0.38);
        assert_eq!(fixed_rounded(-0.00001, 4), "-0.0000");
        assert_eq!(round_int(2.5), 2);
        assert_eq!(round_int(3.5), 4);
    }

    #[test]
    fn json_round_trip_layout() {
        let v = Value::Map(vec![
            ("type".into(), Value::Str("sod".into())),
            ("n".into(), Value::Int(2)),
            ("x".into(), Value::Float(0.39)),
            ("ok".into(), Value::Bool(false)),
            ("u".into(), Value::Str("\u{3bc}m".into())),
        ]);
        let t = json_dumps(&v);
        assert_eq!(
            t,
            r#"{"type": "sod", "n": 2, "x": 0.39, "ok": false, "u": "\u03bcm"}"#
        );
        assert_eq!(json_loads(&t).unwrap(), v);
    }

    #[test]
    fn xml_layout() {
        let mut n = XmlNode::new("package");
        n.set("name", "A&B");
        let mut d = XmlNode::new("description");
        d.text = Some("x <p>".into());
        n.children.push(d);
        n.children.push(XmlNode::new("hole"));
        assert_eq!(
            n.to_xml(),
            "<package name=\"A&amp;B\"><description>x &lt;p&gt;</description><hole /></package>"
        );
    }
}
