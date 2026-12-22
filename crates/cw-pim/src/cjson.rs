//! JSON read and written exactly as the original's platform JSON layer (cJSON 1.7.15)
//! does, for the product-data asset JSON.
//!
//! Reading: one UTF-8 byte-order mark is skipped when the text is longer than four bytes;
//! every byte up to 32 counts as whitespace; text after the first complete value is
//! ignored; strings are raw bytes (invalid UTF-8 and raw control characters pass through)
//! with the escapes `\b \f \n \r \t \" \\ \/ \uXXXX` (surrogates must pair); a number is the
//! longest prefix C `strtod` accepts of up to 63 characters drawn from `0-9 + - e E .`;
//! object members keep their order and duplicates are all kept; nesting deeper than 1000
//! fails; comments are not accepted. Member lookups ignore ASCII letter case and take the
//! first match.
//!
//! Writing is compact. Every number is a double printed with `%1.15g`, or `%1.17g` when the
//! shorter text does not read back within one machine epsilon (relative to the larger
//! magnitude); NaN and infinities print as `null`. Strings escape `"`, `\`, `\b`, `\f`,
//! `\n`, `\r`, `\t` and the other bytes below 32 (`\u00xx`, lower-case hex), and stop at an
//! embedded zero byte.

/// A value.
#[derive(Clone, Debug, PartialEq)]
pub enum CJson {
    /// `null`.
    Null,
    /// `true` or `false`.
    Bool(bool),
    /// A number (always a double).
    Number(f64),
    /// A string, as raw bytes.
    Str(Vec<u8>),
    /// An array.
    Array(Vec<CJson>),
    /// An object; members in order, duplicates kept.
    Object(Vec<(Vec<u8>, CJson)>),
}

const NESTING_LIMIT: usize = 1000;

/// Compares two keys ignoring ASCII letter case.
pub fn eq_ignore_case(a: &[u8], b: &[u8]) -> bool {
    a.eq_ignore_ascii_case(b)
}

impl CJson {
    /// The first member whose key equals `key` ignoring ASCII case.
    pub fn get(&self, key: &str) -> Option<&CJson> {
        match self {
            CJson::Object(m) => m
                .iter()
                .find(|(k, _)| eq_ignore_case(k, key.as_bytes()))
                .map(|(_, v)| v),
            _ => None,
        }
    }

    /// The string bytes of a string value.
    pub fn as_bytes(&self) -> Option<&[u8]> {
        match self {
            CJson::Str(s) => Some(s),
            _ => None,
        }
    }

    /// Parses text; `None` when it is not valid.
    pub fn parse(bytes: &[u8]) -> Option<CJson> {
        let mut p = Parser { b: bytes, pos: 0 };
        if bytes.len() > 4 && bytes.starts_with(&[0xEF, 0xBB, 0xBF]) {
            p.pos = 3;
        }
        p.ws();
        p.value(0)
    }

    /// The compact text.
    pub fn print(&self) -> Vec<u8> {
        let mut out = Vec::new();
        self.write(&mut out);
        out
    }

    fn write(&self, out: &mut Vec<u8>) {
        match self {
            CJson::Null => out.extend_from_slice(b"null"),
            CJson::Bool(true) => out.extend_from_slice(b"true"),
            CJson::Bool(false) => out.extend_from_slice(b"false"),
            CJson::Number(d) => out.extend_from_slice(print_number(*d).as_bytes()),
            CJson::Str(s) => write_string(s, out),
            CJson::Array(items) => {
                out.push(b'[');
                for (i, v) in items.iter().enumerate() {
                    if i > 0 {
                        out.push(b',');
                    }
                    v.write(out);
                }
                out.push(b']');
            }
            CJson::Object(members) => {
                out.push(b'{');
                for (i, (k, v)) in members.iter().enumerate() {
                    if i > 0 {
                        out.push(b',');
                    }
                    write_string(k, out);
                    out.push(b':');
                    v.write(out);
                }
                out.push(b'}');
            }
        }
    }
}

fn write_string(s: &[u8], out: &mut Vec<u8>) {
    out.push(b'"');
    for &b in s.iter().take_while(|&&b| b != 0) {
        match b {
            b'"' => out.extend_from_slice(b"\\\""),
            b'\\' => out.extend_from_slice(b"\\\\"),
            0x08 => out.extend_from_slice(b"\\b"),
            0x0C => out.extend_from_slice(b"\\f"),
            b'\n' => out.extend_from_slice(b"\\n"),
            b'\r' => out.extend_from_slice(b"\\r"),
            b'\t' => out.extend_from_slice(b"\\t"),
            b if b < 32 => out.extend_from_slice(format!("\\u{b:04x}").as_bytes()),
            b => out.push(b),
        }
    }
    out.push(b'"');
}

/// C `printf("%1.<precision>g", value)` for a finite value.
pub fn c_format_g(value: f64, precision: usize) -> String {
    let p = precision.max(1);
    let sci = format!("{:.*e}", p - 1, value);
    let (mantissa, exp) = sci.split_once('e').unwrap_or((&sci, "0"));
    let x: i32 = exp.parse().unwrap_or(0);
    let negative = mantissa.starts_with('-');
    let digits: String = mantissa.chars().filter(char::is_ascii_digit).collect();
    let mut out = String::new();
    if negative {
        out.push('-');
    }
    if x < -4 || x >= p as i32 {
        let (first, rest) = digits.split_at(1);
        out.push_str(first);
        let rest = rest.trim_end_matches('0');
        if !rest.is_empty() {
            out.push('.');
            out.push_str(rest);
        }
        out.push('e');
        out.push(if x < 0 { '-' } else { '+' });
        out.push_str(&format!("{:02}", x.unsigned_abs()));
    } else if x >= 0 {
        let int_len = x as usize + 1;
        out.push_str(&digits[..int_len]);
        let frac = digits[int_len..].trim_end_matches('0');
        if !frac.is_empty() {
            out.push('.');
            out.push_str(frac);
        }
    } else {
        out.push_str("0.");
        out.extend(std::iter::repeat_n('0', (-x - 1) as usize));
        out.push_str(digits.trim_end_matches('0'));
        if out.ends_with('.') {
            out.pop();
        }
    }
    out
}

/// A number as cJSON prints it.
pub fn print_number(d: f64) -> String {
    if !d.is_finite() {
        return "null".into();
    }
    let short = c_format_g(d, 15);
    let test: f64 = short.parse().unwrap_or(f64::NAN);
    let max = test.abs().max(d.abs());
    if (test - d).abs() <= max * f64::EPSILON {
        short
    } else {
        c_format_g(d, 17)
    }
}

/// The longest prefix of `s` that C `strtod` converts, given that `s` holds only
/// `0-9 + - e E .`: the value and the bytes used, or `None` when nothing converts.
pub fn strtod_prefix(s: &[u8]) -> Option<(f64, usize)> {
    let mut i = 0;
    let negative = match s.first() {
        Some(b'-') => {
            i += 1;
            true
        }
        Some(b'+') => {
            i += 1;
            false
        }
        _ => false,
    };
    let int_start = i;
    while s.get(i).is_some_and(u8::is_ascii_digit) {
        i += 1;
    }
    let int_digits = &s[int_start..i];
    let mut frac_digits: &[u8] = &[];
    if s.get(i) == Some(&b'.') {
        let f = i + 1;
        let mut j = f;
        while s.get(j).is_some_and(u8::is_ascii_digit) {
            j += 1;
        }
        if !int_digits.is_empty() || j > f {
            frac_digits = &s[f..j];
            i = j;
        }
    }
    if int_digits.is_empty() && frac_digits.is_empty() {
        return None;
    }
    let mut exp = String::new();
    if let Some(b'e' | b'E') = s.get(i) {
        let mut j = i + 1;
        let mut sign = "";
        if let Some(c @ (b'+' | b'-')) = s.get(j) {
            sign = if *c == b'-' { "-" } else { "" };
            j += 1;
        }
        let d = j;
        while s.get(j).is_some_and(u8::is_ascii_digit) {
            j += 1;
        }
        if j > d {
            exp = format!("e{sign}{}", String::from_utf8_lossy(&s[d..j]));
            i = j;
        }
    }
    let text = format!(
        "{}{}.{}{exp}",
        if negative { "-" } else { "" },
        if int_digits.is_empty() {
            "0".into()
        } else {
            String::from_utf8_lossy(int_digits)
        },
        if frac_digits.is_empty() {
            "0".into()
        } else {
            String::from_utf8_lossy(frac_digits)
        },
    );
    text.parse::<f64>().ok().map(|v| (v, i))
}

struct Parser<'a> {
    b: &'a [u8],
    pos: usize,
}

impl Parser<'_> {
    fn ws(&mut self) {
        while self.b.get(self.pos).is_some_and(|&c| c <= 32) {
            self.pos += 1;
        }
    }

    fn starts(&self, word: &[u8]) -> bool {
        self.b[self.pos..].starts_with(word)
    }

    fn value(&mut self, depth: usize) -> Option<CJson> {
        if self.starts(b"null") {
            self.pos += 4;
            return Some(CJson::Null);
        }
        if self.starts(b"false") {
            self.pos += 5;
            return Some(CJson::Bool(false));
        }
        if self.starts(b"true") {
            self.pos += 4;
            return Some(CJson::Bool(true));
        }
        match *self.b.get(self.pos)? {
            b'"' => self.string().map(CJson::Str),
            b'-' | b'0'..=b'9' => self.number(),
            b'[' => self.array(depth),
            b'{' => self.object(depth),
            _ => None,
        }
    }

    fn number(&mut self) -> Option<CJson> {
        let rest = &self.b[self.pos..];
        let len = rest
            .iter()
            .take(63)
            .take_while(|c| matches!(c, b'0'..=b'9' | b'+' | b'-' | b'e' | b'E' | b'.'))
            .count();
        let (v, used) = strtod_prefix(&rest[..len])?;
        self.pos += used;
        Some(CJson::Number(v))
    }

    fn hex4(&self, at: usize) -> Option<u32> {
        let h = self.b.get(at..at + 4)?;
        let mut v = 0u32;
        for &c in h {
            v = v * 16 + (c as char).to_digit(16)?;
        }
        Some(v)
    }

    fn string(&mut self) -> Option<Vec<u8>> {
        let start = self.pos + 1;
        let mut end = start;
        loop {
            match self.b.get(end)? {
                b'"' => break,
                b'\\' => {
                    self.b.get(end + 1)?;
                    end += 2;
                }
                _ => end += 1,
            }
        }
        let mut out = Vec::new();
        let mut i = start;
        while i < end {
            let c = self.b[i];
            if c != b'\\' {
                out.push(c);
                i += 1;
                continue;
            }
            let e = self.b[i + 1];
            i += 2;
            let simple = match e {
                b'b' => Some(0x08),
                b'f' => Some(0x0C),
                b'n' => Some(b'\n'),
                b'r' => Some(b'\r'),
                b't' => Some(b'\t'),
                b'"' | b'\\' | b'/' => Some(e),
                b'u' => None,
                _ => return None,
            };
            if let Some(s) = simple {
                out.push(s);
                continue;
            }
            if i + 4 > end {
                return None;
            }
            let first = self.hex4(i)?;
            i += 4;
            let code = if (0xDC00..=0xDFFF).contains(&first) {
                return None;
            } else if (0xD800..=0xDBFF).contains(&first) {
                if i + 6 > end || self.b[i] != b'\\' || self.b[i + 1] != b'u' {
                    return None;
                }
                let second = self.hex4(i + 2)?;
                if !(0xDC00..=0xDFFF).contains(&second) {
                    return None;
                }
                i += 6;
                0x10000 + (((first & 0x3FF) << 10) | (second & 0x3FF))
            } else {
                first
            };
            let ch = char::from_u32(code)?;
            let mut tmp = [0u8; 4];
            out.extend_from_slice(ch.encode_utf8(&mut tmp).as_bytes());
        }
        self.pos = end + 1;
        Some(out)
    }

    fn array(&mut self, depth: usize) -> Option<CJson> {
        if depth >= NESTING_LIMIT {
            return None;
        }
        self.pos += 1;
        self.ws();
        let mut items = Vec::new();
        if self.b.get(self.pos) == Some(&b']') {
            self.pos += 1;
            return Some(CJson::Array(items));
        }
        loop {
            self.ws();
            items.push(self.value(depth + 1)?);
            self.ws();
            match self.b.get(self.pos)? {
                b',' => self.pos += 1,
                b']' => {
                    self.pos += 1;
                    return Some(CJson::Array(items));
                }
                _ => return None,
            }
        }
    }

    fn object(&mut self, depth: usize) -> Option<CJson> {
        if depth >= NESTING_LIMIT {
            return None;
        }
        self.pos += 1;
        self.ws();
        let mut members = Vec::new();
        if self.b.get(self.pos) == Some(&b'}') {
            self.pos += 1;
            return Some(CJson::Object(members));
        }
        loop {
            self.ws();
            if self.b.get(self.pos) != Some(&b'"') {
                return None;
            }
            let key = self.string()?;
            self.ws();
            if self.b.get(self.pos) != Some(&b':') {
                return None;
            }
            self.pos += 1;
            self.ws();
            let v = self.value(depth + 1)?;
            members.push((key, v));
            self.ws();
            match self.b.get(self.pos)? {
                b',' => self.pos += 1,
                b'}' => {
                    self.pos += 1;
                    return Some(CJson::Object(members));
                }
                _ => return None,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `%1.15g` and `%1.17g` of doubles as C (via Python's identical formatting) prints
    /// them: `bits %1.15g %1.17g` per line.
    #[test]
    fn g_format_matches_c() {
        let fixture = include_str!("../testdata/c_printf_g.txt");
        let mut n = 0;
        for line in fixture.lines() {
            let f: Vec<&str> = line.split(' ').collect();
            let v = f64::from_bits(u64::from_str_radix(f[0], 16).unwrap());
            assert_eq!(c_format_g(v, 15), f[1], "{line}");
            assert_eq!(c_format_g(v, 17), f[2], "{line}");
            n += 1;
        }
        assert!(n > 7000);
    }

    #[test]
    fn numbers_print_as_cjson_does() {
        assert_eq!(print_number(4.0), "4");
        assert_eq!(print_number(-0.0), "-0");
        assert_eq!(print_number(1e20), "1e+20");
        assert_eq!(print_number(1e15), "1e+15");
        assert_eq!(print_number(3_000_000_000.0), "3000000000");
        assert_eq!(print_number(0.1), "0.1");
        assert_eq!(print_number(1.0 / 3.0), "0.33333333333333331");
        assert_eq!(print_number(f64::NAN), "null");
        assert_eq!(print_number(f64::INFINITY), "null");
    }

    #[test]
    fn strtod_prefixes() {
        assert_eq!(strtod_prefix(b"12"), Some((12.0, 2)));
        assert_eq!(strtod_prefix(b"1."), Some((1.0, 2)));
        assert_eq!(strtod_prefix(b"1.e5"), Some((1e5, 4)));
        assert_eq!(strtod_prefix(b"1e"), Some((1.0, 1)));
        assert_eq!(strtod_prefix(b"1e+"), Some((1.0, 1)));
        assert_eq!(strtod_prefix(b"-.5"), Some((-0.5, 3)));
        assert_eq!(strtod_prefix(b"01"), Some((1.0, 2)));
        assert_eq!(strtod_prefix(b"1-2"), Some((1.0, 1)));
        assert_eq!(strtod_prefix(b"-"), None);
        assert_eq!(strtod_prefix(b"."), None);
    }

    #[test]
    fn parses_leniently_and_keeps_duplicates() {
        let v = CJson::parse(b"\xEF\xBB\xBF {\"A\":1,\"a\":2,\"s\":\"x\\u00e9\xff\x01\"} trailing")
            .unwrap();
        let CJson::Object(m) = &v else { panic!() };
        assert_eq!(m.len(), 3);
        assert_eq!(v.get("a"), Some(&CJson::Number(1.0)));
        assert_eq!(
            v.get("S").and_then(CJson::as_bytes),
            Some(&b"x\xc3\xa9\xff\x01"[..])
        );
        assert_eq!(CJson::parse(b"[01, -0, 1.]").unwrap().print(), b"[1,-0,1]");
        assert_eq!(CJson::parse(b"\x01\x02 true").unwrap(), CJson::Bool(true));
    }

    #[test]
    fn rejects_what_cjson_rejects() {
        for bad in [
            &b""[..],
            b"[1,]",
            b"{\"a\":1,}",
            b"// c\n{}",
            b"\"\\ud800\"",
            b"\"\\udc00\"",
            b"\"\\x\"",
            b"\"open",
            b"+1",
            b".5",
            b"{a:1}",
        ] {
            assert!(
                CJson::parse(bad).is_none(),
                "{:?}",
                String::from_utf8_lossy(bad)
            );
        }
        let deep = format!("{}{}", "[".repeat(1001), "]".repeat(1001));
        assert!(CJson::parse(deep.as_bytes()).is_none());
        let ok = format!("{}{}", "[".repeat(1000), "]".repeat(1000));
        assert!(CJson::parse(ok.as_bytes()).is_some());
    }

    #[test]
    fn strings_print_with_cjson_escapes() {
        let s = CJson::Str(b"a\"\\/\x08\x0c\n\r\t\x01\x7f\xc3\xa9\0cut".to_vec());
        assert_eq!(
            s.print(),
            b"\"a\\\"\\\\/\\b\\f\\n\\r\\t\\u0001\x7f\xc3\xa9\""
        );
    }
}
