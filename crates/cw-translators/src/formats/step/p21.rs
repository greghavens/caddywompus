//! ISO 10303-21 exchange structure: an entity writer and a parser of the clear-text
//! encoding (header and data sections, simple and complex instances, all parameter
//! kinds, the `\X\`, `\X2\`, `\X4\` and `\S\` string escapes).

use std::collections::HashMap;
use std::fmt::Write as _;

use crate::error::{Result, TranslatorError};

/// A parameter of an entity instance.
#[derive(Clone, Debug, PartialEq)]
pub enum Param {
    /// `$`: unset.
    Unset,
    /// `*`: derived.
    Derived,
    /// An integer.
    Int(i64),
    /// A real.
    Real(f64),
    /// A string (unescaped).
    Str(String),
    /// An enumeration (without the dots).
    Enum(String),
    /// A reference `#n`.
    Ref(u64),
    /// A list.
    List(Vec<Param>),
    /// A typed parameter `NAME(value)`.
    Typed(String, Box<Param>),
    /// A binary literal (the hex digits).
    Binary(String),
}

impl Param {
    /// The value as a real (integers widen).
    #[must_use]
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Real(r) => Some(*r),
            Self::Int(i) => Some(*i as f64),
            Self::Typed(_, v) => v.as_f64(),
            _ => None,
        }
    }

    /// The value as an integer.
    #[must_use]
    pub fn as_i64(&self) -> Option<i64> {
        match self {
            Self::Int(i) => Some(*i),
            Self::Real(r) if r.fract() == 0.0 => Some(*r as i64),
            Self::Typed(_, v) => v.as_i64(),
            _ => None,
        }
    }

    /// The referenced instance.
    #[must_use]
    pub fn as_ref(&self) -> Option<u64> {
        match self {
            Self::Ref(r) => Some(*r),
            _ => None,
        }
    }

    /// The list items.
    #[must_use]
    pub fn as_list(&self) -> Option<&[Param]> {
        match self {
            Self::List(l) => Some(l),
            _ => None,
        }
    }

    /// The string.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s),
            Self::Typed(_, v) => v.as_str(),
            _ => None,
        }
    }

    /// The enumeration value.
    #[must_use]
    pub fn as_enum(&self) -> Option<&str> {
        match self {
            Self::Enum(s) => Some(s),
            _ => None,
        }
    }

    /// A logical/boolean: `.T.` true, `.F.` false, anything else `None`.
    #[must_use]
    pub fn as_bool(&self) -> Option<bool> {
        match self.as_enum()? {
            "T" => Some(true),
            "F" => Some(false),
            _ => None,
        }
    }
}

/// One record of an instance: an entity name and its parameters. A complex instance has
/// several (in the order written).
#[derive(Clone, Debug, PartialEq)]
pub struct Record {
    /// The entity name, upper case.
    pub name: String,
    /// The parameters.
    pub params: Vec<Param>,
}

/// A parsed exchange structure.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Exchange {
    /// The header entities (`FILE_DESCRIPTION`, `FILE_NAME`, `FILE_SCHEMA`, ...).
    pub header: Vec<Record>,
    /// The data instances by number; a simple instance has one record.
    pub instances: HashMap<u64, Vec<Record>>,
    /// The instance numbers in file order.
    pub order: Vec<u64>,
}

impl Exchange {
    /// The records of an instance.
    #[must_use]
    pub fn get(&self, id: u64) -> Option<&[Record]> {
        self.instances.get(&id).map(Vec::as_slice)
    }

    /// The record named `name` of an instance (a simple instance of that type, or that
    /// part of a complex one).
    #[must_use]
    pub fn record(&self, id: u64, name: &str) -> Option<&Record> {
        self.get(id)?.iter().find(|r| r.name == name)
    }

    /// The entity name of a simple instance.
    #[must_use]
    pub fn name(&self, id: u64) -> Option<&str> {
        match self.get(id)? {
            [r] => Some(&r.name),
            _ => None,
        }
    }

    /// True when the instance has a record named `name`.
    #[must_use]
    pub fn is(&self, id: u64, name: &str) -> bool {
        self.record(id, name).is_some()
    }

    /// The instances with a record named `name`, in file order.
    #[must_use]
    pub fn all(&self, name: &str) -> Vec<u64> {
        self.order
            .iter()
            .copied()
            .filter(|&i| self.is(i, name))
            .collect()
    }

    /// The schema names of `FILE_SCHEMA`.
    #[must_use]
    pub fn schemas(&self) -> Vec<String> {
        self.header
            .iter()
            .find(|r| r.name == "FILE_SCHEMA")
            .and_then(|r| r.params.first())
            .and_then(Param::as_list)
            .map(|l| {
                l.iter()
                    .filter_map(|p| p.as_str().map(str::to_string))
                    .collect()
            })
            .unwrap_or_default()
    }
}

/// Formats a real so that it always reads back as a real (`1.`, `1.5`, `1.E-07`).
#[must_use]
pub fn real(v: f64) -> String {
    if !v.is_finite() {
        return "0.".into();
    }
    let v = if v == 0.0 { 0.0 } else { v };
    let a = v.abs();
    let s = if a != 0.0 && !(1e-4..1e15).contains(&a) {
        format!("{v:E}")
    } else {
        format!("{v}")
    };
    let (mant, exp) = match s.split_once('E') {
        Some((m, e)) => (m.to_string(), Some(e.to_string())),
        None => (s, None),
    };
    let mant = if mant.contains('.') {
        mant
    } else {
        format!("{mant}.")
    };
    match exp {
        Some(e) => {
            let (sign, digits) = e.strip_prefix('-').map_or(("", e.as_str()), |d| ("-", d));
            format!("{mant}E{sign}{digits:0>2}")
        }
        None => mant,
    }
}

/// Encodes a string literal: quotes doubled, backslashes doubled, characters outside
/// printable ASCII as `\X2\` (or `\X4\`) runs.
#[must_use]
pub fn string(s: &str) -> String {
    let mut o = String::from("'");
    let mut wide = String::new();
    let mut wide4 = false;
    let flush = |o: &mut String, w: &mut String, four: bool| {
        if !w.is_empty() {
            let _ = write!(o, "\\X{}\\{w}\\X0\\", if four { 4 } else { 2 });
            w.clear();
        }
    };
    for c in s.chars() {
        if (' '..='~').contains(&c) {
            flush(&mut o, &mut wide, wide4);
            match c {
                '\'' => o.push_str("''"),
                '\\' => o.push_str("\\\\"),
                _ => o.push(c),
            }
        } else {
            let four = u32::from(c) > 0xFFFF;
            if four != wide4 {
                flush(&mut o, &mut wide, wide4);
                wide4 = four;
            }
            let _ = if four {
                write!(wide, "{:08X}", u32::from(c))
            } else {
                write!(wide, "{:04X}", u32::from(c))
            };
        }
    }
    flush(&mut o, &mut wide, wide4);
    o.push('\'');
    o
}

/// Builds the data section: instances are numbered in the order they are added.
#[derive(Debug, Default)]
pub struct Writer {
    lines: Vec<String>,
}

impl Writer {
    /// Adds an instance given as its text after `#n=` (without the semicolon) and returns
    /// its number.
    pub fn add(&mut self, body: impl Into<String>) -> u64 {
        self.lines.push(body.into());
        self.lines.len() as u64
    }

    /// The number the next instance will get.
    #[must_use]
    pub fn next_id(&self) -> u64 {
        self.lines.len() as u64 + 1
    }

    /// Replaces the text of an instance already added.
    pub fn set(&mut self, id: u64, body: impl Into<String>) {
        if let Some(l) = self.lines.get_mut(id as usize - 1) {
            *l = body.into();
        }
    }

    /// The whole file with the given header entities.
    #[must_use]
    pub fn finish(&self, header: &[String]) -> String {
        let mut s = String::from("ISO-10303-21;\nHEADER;\n");
        for h in header {
            let _ = writeln!(s, "{h};");
        }
        s.push_str("ENDSEC;\nDATA;\n");
        for (i, l) in self.lines.iter().enumerate() {
            let _ = writeln!(s, "#{}={l};", i + 1);
        }
        s.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
        s
    }
}

/// `#n` of an instance number.
#[must_use]
pub fn r(id: u64) -> String {
    format!("#{id}")
}

/// A list of references `(#a,#b)`.
#[must_use]
pub fn refs(ids: &[u64]) -> String {
    let v: Vec<String> = ids.iter().map(|i| r(*i)).collect();
    format!("({})", v.join(","))
}

/// A list of reals `(a,b,c)`.
#[must_use]
pub fn reals(v: &[f64]) -> String {
    let v: Vec<String> = v.iter().map(|x| real(*x)).collect();
    format!("({})", v.join(","))
}

/// A logical `.T.` / `.F.`.
#[must_use]
pub const fn logical(b: bool) -> &'static str {
    if b { ".T." } else { ".F." }
}

/// The deepest nesting of parameters a file may have.
const MAX_NESTING: usize = 128;

struct Lexer<'a> {
    s: &'a [u8],
    i: usize,
    /// How many parameters hold the one being read.
    depth: usize,
}

fn perr(msg: impl Into<String>) -> TranslatorError {
    TranslatorError::parse(msg.into())
}

impl Lexer<'_> {
    /// Skips white space and comments.
    fn ws(&mut self) {
        loop {
            while self.i < self.s.len() && self.s[self.i].is_ascii_whitespace() {
                self.i += 1;
            }
            if self.s[self.i..].starts_with(b"/*") {
                match self.s[self.i + 2..].windows(2).position(|w| w == b"*/") {
                    Some(p) => self.i += p + 4,
                    None => self.i = self.s.len(),
                }
            } else {
                return;
            }
        }
    }

    fn peek(&mut self) -> Option<u8> {
        self.ws();
        self.s.get(self.i).copied()
    }

    fn expect(&mut self, c: u8) -> Result<()> {
        if self.peek() == Some(c) {
            self.i += 1;
            Ok(())
        } else {
            Err(perr(format!("expected '{}' at byte {}", c as char, self.i)))
        }
    }

    fn keyword(&mut self) -> Result<String> {
        self.ws();
        let st = self.i;
        while self.i < self.s.len()
            && (self.s[self.i].is_ascii_alphanumeric()
                || matches!(self.s[self.i], b'_' | b'-' | b'!'))
        {
            self.i += 1;
        }
        if st == self.i {
            return Err(perr(format!("expected a keyword at byte {st}")));
        }
        Ok(String::from_utf8_lossy(&self.s[st..self.i]).to_ascii_uppercase())
    }

    fn string(&mut self) -> Result<String> {
        self.expect(b'\'')?;
        let mut raw = Vec::new();
        loop {
            let c = *self
                .s
                .get(self.i)
                .ok_or_else(|| perr("unterminated string"))?;
            self.i += 1;
            if c == b'\'' {
                if self.s.get(self.i) == Some(&b'\'') {
                    raw.push(b'\'');
                    self.i += 1;
                    continue;
                }
                break;
            }
            if c != b'\n' && c != b'\r' {
                raw.push(c);
            }
        }
        decode_string(&raw)
    }

    /// One parameter. Lists and typed values nest a few deep in any real file; a file that
    /// nests without end is refused before the stack is used up.
    fn param(&mut self) -> Result<Param> {
        if self.depth >= MAX_NESTING {
            return Err(perr(format!("lists nest too deeply at byte {}", self.i)));
        }
        self.depth += 1;
        let read = self.param_inside();
        self.depth -= 1;
        read
    }

    fn param_inside(&mut self) -> Result<Param> {
        match self.peek().ok_or_else(|| perr("unexpected end of data"))? {
            b'$' => {
                self.i += 1;
                Ok(Param::Unset)
            }
            b'*' => {
                self.i += 1;
                Ok(Param::Derived)
            }
            b'\'' => Ok(Param::Str(self.string()?)),
            b'.' => {
                self.i += 1;
                let st = self.i;
                while self.s.get(self.i).is_some_and(|&c| c != b'.') {
                    self.i += 1;
                }
                let v = String::from_utf8_lossy(&self.s[st..self.i]).to_ascii_uppercase();
                self.expect(b'.')?;
                Ok(Param::Enum(v))
            }
            b'#' => {
                self.i += 1;
                let st = self.i;
                while self.s.get(self.i).is_some_and(u8::is_ascii_digit) {
                    self.i += 1;
                }
                std::str::from_utf8(&self.s[st..self.i])
                    .ok()
                    .and_then(|t| t.parse().ok())
                    .map(Param::Ref)
                    .ok_or_else(|| perr(format!("bad reference at byte {st}")))
            }
            b'"' => {
                self.i += 1;
                let st = self.i;
                while self.s.get(self.i).is_some_and(|&c| c != b'"') {
                    self.i += 1;
                }
                let v = String::from_utf8_lossy(&self.s[st..self.i]).into_owned();
                self.expect(b'"')?;
                Ok(Param::Binary(v))
            }
            b'(' => Ok(Param::List(self.list()?)),
            c if c == b'-' || c == b'+' || c.is_ascii_digit() => {
                let st = self.i;
                self.i += 1;
                let mut is_real = false;
                while let Some(&c) = self.s.get(self.i) {
                    if c.is_ascii_digit() {
                    } else if c == b'.' || c == b'E' || c == b'e' {
                        is_real = true;
                    } else if (c == b'-' || c == b'+') && matches!(self.s[self.i - 1], b'E' | b'e')
                    {
                    } else {
                        break;
                    }
                    self.i += 1;
                }
                let t = std::str::from_utf8(&self.s[st..self.i]).unwrap_or("");
                if is_real {
                    // `1.E5` and `1.` are valid reals.
                    t.parse::<f64>()
                        .or_else(|_| t.replace(".E", ".0E").replace(".e", ".0e").parse())
                        .map(Param::Real)
                        .map_err(|_| perr(format!("bad real '{t}'")))
                } else {
                    t.parse()
                        .map(Param::Int)
                        .map_err(|_| perr(format!("bad integer '{t}'")))
                }
            }
            c if c.is_ascii_alphabetic() || c == b'!' => {
                let name = self.keyword()?;
                self.expect(b'(')?;
                let v = self.param()?;
                self.expect(b')')?;
                Ok(Param::Typed(name, Box::new(v)))
            }
            c => Err(perr(format!(
                "unexpected '{}' at byte {}",
                c as char, self.i
            ))),
        }
    }

    fn list(&mut self) -> Result<Vec<Param>> {
        self.expect(b'(')?;
        let mut v = Vec::new();
        if self.peek() == Some(b')') {
            self.i += 1;
            return Ok(v);
        }
        loop {
            v.push(self.param()?);
            match self.peek() {
                Some(b',') => self.i += 1,
                Some(b')') => {
                    self.i += 1;
                    return Ok(v);
                }
                _ => return Err(perr(format!("expected ',' or ')' at byte {}", self.i))),
            }
        }
    }

    fn record(&mut self) -> Result<Record> {
        let name = self.keyword()?;
        let params = self.list()?;
        Ok(Record { name, params })
    }

    /// A simple `NAME(...)` or a complex `(A(...)B(...))` instance body.
    fn instance(&mut self) -> Result<Vec<Record>> {
        if self.peek() == Some(b'(') {
            self.i += 1;
            let mut v = Vec::new();
            while self.peek() != Some(b')') {
                v.push(self.record()?);
            }
            self.i += 1;
            Ok(v)
        } else {
            Ok(vec![self.record()?])
        }
    }
}

fn hex(b: &[u8]) -> Option<u32> {
    u32::from_str_radix(std::str::from_utf8(b).ok()?, 16).ok()
}

/// Decodes the control directives of a string literal.
fn decode_string(raw: &[u8]) -> Result<String> {
    let mut out = String::new();
    let mut i = 0;
    let bad = || perr("bad string escape");
    while i < raw.len() {
        let c = raw[i];
        if c != b'\\' {
            // Plain bytes: UTF-8 when valid, else Latin-1.
            let st = i;
            while i < raw.len() && raw[i] != b'\\' {
                i += 1;
            }
            match std::str::from_utf8(&raw[st..i]) {
                Ok(t) => out.push_str(t),
                Err(_) => out.extend(raw[st..i].iter().map(|&b| char::from(b))),
            }
            continue;
        }
        let rest = &raw[i..];
        if rest.starts_with(b"\\\\") {
            out.push('\\');
            i += 2;
        } else if rest.starts_with(b"\\X2\\") || rest.starts_with(b"\\X4\\") {
            let w = if rest[2] == b'2' { 4 } else { 8 };
            i += 4;
            while !raw[i..].starts_with(b"\\X0\\") {
                let d = raw.get(i..i + w).ok_or_else(bad)?;
                let cp = hex(d).ok_or_else(bad)?;
                // UTF-16 surrogate pairs inside `\X2\`.
                if w == 4 && (0xD800..0xDC00).contains(&cp) {
                    let lo = raw.get(i + 4..i + 8).and_then(hex).ok_or_else(bad)?;
                    let lo = lo.checked_sub(0xDC00).ok_or_else(bad)?;
                    let full = 0x10000 + ((cp - 0xD800) << 10) + lo;
                    out.push(char::from_u32(full).ok_or_else(bad)?);
                    i += 8;
                } else {
                    out.push(char::from_u32(cp).ok_or_else(bad)?);
                    i += w;
                }
            }
            i += 4;
        } else if rest.starts_with(b"\\X\\") {
            let cp = raw.get(i + 3..i + 5).and_then(hex).ok_or_else(bad)?;
            out.push(char::from_u32(cp).ok_or_else(bad)?);
            i += 5;
        } else if rest.starts_with(b"\\S\\") {
            let b = *raw.get(i + 3).ok_or_else(bad)?;
            out.push(char::from(b | 128));
            i += 4;
        } else if rest.len() > 3 && rest[1] == b'P' && rest[3] == b'\\' {
            // Code-page selection: the following `\S\` runs use it; Latin-1 assumed.
            i += 4;
        } else {
            out.push('\\');
            i += 1;
        }
    }
    Ok(out)
}

/// Parses an exchange structure.
///
/// # Errors
/// Text that is not a clear-text exchange structure.
pub fn parse(text: &[u8]) -> Result<Exchange> {
    let mut lx = Lexer {
        s: text,
        i: 0,
        depth: 0,
    };
    let kw = lx.keyword()?;
    if kw != "ISO-10303-21" {
        return Err(perr("not an ISO 10303-21 file"));
    }
    lx.expect(b';')?;
    let mut ex = Exchange::default();
    loop {
        let section = lx.keyword()?;
        lx.expect(b';')?;
        match section.as_str() {
            "HEADER" => loop {
                if lx.peek() == Some(b'E') && lx.s[lx.i..].starts_with(b"ENDSEC") {
                    lx.keyword()?;
                    lx.expect(b';')?;
                    break;
                }
                ex.header.push(lx.record()?);
                lx.expect(b';')?;
            },
            "DATA" => {
                // An optional data-section name list.
                if lx.peek() == Some(b'(') {
                    lx.list()?;
                }
                loop {
                    match lx.peek() {
                        Some(b'#') => {
                            lx.i += 1;
                            let st = lx.i;
                            while lx.s.get(lx.i).is_some_and(u8::is_ascii_digit) {
                                lx.i += 1;
                            }
                            let id: u64 = std::str::from_utf8(&lx.s[st..lx.i])
                                .ok()
                                .and_then(|t| t.parse().ok())
                                .ok_or_else(|| perr(format!("bad instance name at byte {st}")))?;
                            lx.expect(b'=')?;
                            let recs = lx.instance()?;
                            lx.expect(b';')?;
                            if ex.instances.insert(id, recs).is_none() {
                                ex.order.push(id);
                            }
                        }
                        _ => {
                            let k = lx.keyword()?;
                            if k != "ENDSEC" {
                                return Err(perr(format!("unexpected '{k}' in the data section")));
                            }
                            lx.expect(b';')?;
                            break;
                        }
                    }
                }
            }
            "END-ISO-10303-21" => return Ok(ex),
            other => return Err(perr(format!("unknown section '{other}'"))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reals_and_strings() {
        assert_eq!(real(1.0), "1.");
        assert_eq!(real(-0.5), "-0.5");
        assert_eq!(real(0.0), "0.");
        assert_eq!(real(-0.0), "0.");
        assert_eq!(real(1e-7), "1.E-07");
        assert_eq!(real(2.5e20), "2.5E20");
        assert_eq!(real(123.25), "123.25");
        assert_eq!(string("it's a\\b"), "'it''s a\\\\b'");
        assert_eq!(string("Größe"), "'Gr\\X2\\00F600DF\\X0\\e'");
        assert_eq!(string("😀"), "'\\X4\\0001F600\\X0\\'");
        for s in ["it's", "a\\b", "Größe", "x😀y", "plain"] {
            assert_eq!(
                decode_string(string(s).trim_matches('\'').replace("''", "'").as_bytes()).unwrap(),
                s
            );
        }
        assert_eq!(decode_string(b"\\X\\E9t\\S\\i").unwrap(), "\u{e9}t\u{e9}");
        // Directives cut short, and half of a pair with something else after it.
        for cut in ["\\P\\", "\\X2\\D83D", "\\X2\\D83D0041\\X0\\", "\\S\\"] {
            let _ = decode_string(cut.as_bytes());
        }
        assert_eq!(decode_string(b"\\P\\").unwrap(), "\\P\\");
        assert!(decode_string(b"\\X2\\D83D0041\\X0\\").is_err());
        assert!(parse(b"ISO-10303-21;DATA;#1=A(.B").is_err());
        assert_eq!(decode_string(b"\\X2\\D83DDE00\\X0\\").unwrap(), "😀");
    }

    #[test]
    fn parse_simple_and_complex_instances() {
        let text = b"ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\n/* c */FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 }'));\nENDSEC;\nDATA;\n#1=CARTESIAN_POINT('',(0.,1.5,-2.E-03));\n#2=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n#3=MEASURE_REPRESENTATION_ITEM('m',LENGTH_MEASURE(25.4),#2);\n#10 = ADVANCED_FACE ( '', ( #1 ), $, .T. ) ;\nENDSEC;\nEND-ISO-10303-21;\n";
        let ex = parse(text).unwrap();
        assert_eq!(ex.schemas(), ["AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 }"]);
        assert_eq!(ex.order, [1, 2, 3, 10]);
        let p = ex.record(1, "CARTESIAN_POINT").unwrap();
        let xs: Vec<f64> = p.params[1]
            .as_list()
            .unwrap()
            .iter()
            .filter_map(Param::as_f64)
            .collect();
        assert_eq!(xs, [0.0, 1.5, -0.002]);
        assert!(ex.is(2, "SI_UNIT") && ex.is(2, "LENGTH_UNIT"));
        assert_eq!(ex.name(2), None);
        assert_eq!(
            ex.record(2, "SI_UNIT").unwrap().params[0].as_enum(),
            Some("MILLI")
        );
        assert_eq!(
            ex.record(3, "MEASURE_REPRESENTATION_ITEM").unwrap().params[1].as_f64(),
            Some(25.4)
        );
        assert_eq!(
            ex.record(10, "ADVANCED_FACE").unwrap().params[3].as_bool(),
            Some(true)
        );
        assert_eq!(ex.all("ADVANCED_FACE"), [10]);
        assert!(parse(b"nonsense").is_err());
        let mut w = Writer::default();
        let a = w.add("CARTESIAN_POINT('',(0.,0.,0.))");
        let b = w.add(format!("VERTEX_POINT('',{})", r(a)));
        assert_eq!(b, 2);
        let back = parse(
            w.finish(&["FILE_DESCRIPTION((''),'2;1')".into()])
                .as_bytes(),
        )
        .unwrap();
        assert_eq!(
            back.record(2, "VERTEX_POINT").unwrap().params[1].as_ref(),
            Some(1)
        );
    }
}
