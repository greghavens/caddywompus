//! Field encodings of the `.sim` text stream: C `%.17g` reals, escaped strings, and the
//! lenient number conversions the reader uses.

/// Formats `v` exactly like C `printf("%.17g", v)` in the C locale.
#[must_use]
pub fn format_g17(v: f64) -> String {
    format_g(v, 17)
}

/// Formats `v` exactly like C `printf("%.<precision>g", v)` in the C locale.
#[must_use]
pub fn format_g(v: f64, precision: usize) -> String {
    if v.is_nan() {
        return if v.is_sign_negative() { "-nan" } else { "nan" }.to_string();
    }
    if v.is_infinite() {
        return if v < 0.0 { "-inf" } else { "inf" }.to_string();
    }
    let p = precision.max(1);
    // Scientific rendering with p significant digits gives the decimal exponent after rounding.
    let sci = format!("{:.*e}", p - 1, v);
    let (mantissa, exp) = sci.split_once('e').unwrap_or((&sci, "0"));
    let x: i32 = exp.parse().unwrap_or(0);
    if x < -4 || x >= p as i32 {
        let m = trim_zeros(mantissa);
        let sign = if x < 0 { '-' } else { '+' };
        format!("{m}e{sign}{:02}", x.unsigned_abs())
    } else {
        let decimals = (p as i32 - 1 - x).max(0) as usize;
        trim_zeros(&format!("{v:.decimals$}")).to_string()
    }
}

fn trim_zeros(s: &str) -> &str {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.')
    } else {
        s
    }
}

/// Writes `text` as a double-quoted string with the writer's escapes: the nine named escapes,
/// printable ASCII as is, and every other byte as a backslash and three octal digits.
#[must_use]
pub fn escape(text: &[u8]) -> String {
    let mut s = String::with_capacity(text.len() + 2);
    s.push('"');
    for &b in text {
        match b {
            0x07 => s.push_str("\\a"),
            0x08 => s.push_str("\\b"),
            0x0C => s.push_str("\\f"),
            0x0A => s.push_str("\\n"),
            0x0D => s.push_str("\\r"),
            0x09 => s.push_str("\\t"),
            0x0B => s.push_str("\\v"),
            b'\\' => s.push_str("\\\\"),
            b'"' => s.push_str("\\\""),
            0x20..=0x7E => s.push(b as char),
            _ => s.push_str(&format!("\\{b:03o}")),
        }
    }
    s.push('"');
    s
}

/// A cursor over one line of the stream (without its LF).
#[derive(Debug)]
pub struct LineCursor<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> LineCursor<'a> {
    /// A cursor at the start of `line`.
    #[must_use]
    pub fn new(line: &'a [u8]) -> Self {
        LineCursor {
            bytes: line,
            pos: 0,
        }
    }

    fn skip_blanks(&mut self) {
        while self.pos < self.bytes.len()
            && matches!(self.bytes[self.pos], 0x09 | 0x0B | 0x0D | b' ')
        {
            self.pos += 1;
        }
    }

    /// Reads a string field: a quoted string with escapes, or a bare token up to the next space,
    /// TAB, VT or CR. Leading TAB, VT, CR and spaces are skipped (LF and FF are not).
    pub fn read_string(&mut self) -> Vec<u8> {
        self.skip_blanks();
        let b = self.bytes;
        let mut out = Vec::new();
        if self.pos < b.len() && b[self.pos] == b'"' {
            self.pos += 1;
            while self.pos < b.len() {
                let c = b[self.pos];
                self.pos += 1;
                match c {
                    b'"' => return out,
                    b'\\' => {
                        if self.pos >= b.len() {
                            return out;
                        }
                        let e = b[self.pos];
                        self.pos += 1;
                        match e {
                            b'a' => out.push(0x07),
                            b'b' => out.push(0x08),
                            b'f' => out.push(0x0C),
                            b'n' => out.push(0x0A),
                            b'r' => out.push(0x0D),
                            b't' => out.push(0x09),
                            b'v' => out.push(0x0B),
                            b'e' => out.push(0x1B),
                            b'\\' => out.push(b'\\'),
                            b'"' => out.push(b'"'),
                            b'0'..=b'7' => {
                                let mut v = u32::from(e - b'0');
                                let mut n = 1;
                                while n < 3
                                    && self.pos < b.len()
                                    && (b'0'..=b'7').contains(&b[self.pos])
                                {
                                    v = v * 8 + u32::from(b[self.pos] - b'0');
                                    self.pos += 1;
                                    n += 1;
                                }
                                out.push((v % 256) as u8);
                            }
                            other => {
                                out.push(b'\\');
                                out.push(other);
                            }
                        }
                    }
                    _ => out.push(c),
                }
            }
            out
        } else {
            while self.pos < b.len() && !matches!(b[self.pos], b' ' | 0x09 | 0x0B | 0x0D) {
                out.push(b[self.pos]);
                self.pos += 1;
            }
            out
        }
    }

    /// Reads a string field as text (bytes decoded lossily as UTF-8).
    pub fn read_text(&mut self) -> String {
        String::from_utf8_lossy(&self.read_string()).into_owned()
    }

    /// Reads a real with `strtod` semantics: the longest numeric prefix of the next token, 0
    /// when there is none.
    pub fn read_f64(&mut self) -> f64 {
        let tok = self.read_string();
        strtod_prefix(&String::from_utf8_lossy(&tok)).0
    }

    /// Reads an integer with `strtoll` semantics (0 when there is no digit), truncated to i64.
    pub fn read_i64(&mut self) -> i64 {
        let tok = self.read_string();
        strtoll_prefix(&String::from_utf8_lossy(&tok))
    }

    /// True when nothing but blanks is left.
    pub fn at_end(&mut self) -> bool {
        self.skip_blanks();
        self.pos >= self.bytes.len()
    }
}

/// `strtod` on a prefix: returns the value and the number of bytes consumed (0 when no number).
#[must_use]
pub fn strtod_prefix(s: &str) -> (f64, usize) {
    let t = s.trim_start();
    let lead = s.len() - t.len();
    let lower = t.to_ascii_lowercase();
    for (word, v) in [
        ("-infinity", f64::NEG_INFINITY),
        ("+infinity", f64::INFINITY),
        ("infinity", f64::INFINITY),
        ("-inf", f64::NEG_INFINITY),
        ("+inf", f64::INFINITY),
        ("inf", f64::INFINITY),
        ("-nan", -f64::NAN),
        ("+nan", f64::NAN),
        ("nan", f64::NAN),
    ] {
        if lower.starts_with(word) {
            return (v, lead + word.len());
        }
    }
    let b = t.as_bytes();
    let mut i = 0;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        i += 1;
    }
    let digits_start = i;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    let mut mantissa_digits = i - digits_start;
    if i < b.len() && b[i] == b'.' {
        i += 1;
        let f = i;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
        mantissa_digits += i - f;
    }
    if mantissa_digits == 0 {
        return (0.0, 0);
    }
    let mut end = i;
    if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
        let mut j = i + 1;
        if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
            j += 1;
        }
        let ds = j;
        while j < b.len() && b[j].is_ascii_digit() {
            j += 1;
        }
        if j > ds {
            end = j;
        }
    }
    let text = &t[..end];
    let text = if text.ends_with('.') && text.len() > 1 {
        &text[..text.len() - 1]
    } else {
        text
    };
    let v = text
        .parse::<f64>()
        .or_else(|_| format!("{text}0").parse::<f64>())
        .unwrap_or(0.0);
    (v, lead + end)
}

/// `strtoll` (base 10) on a prefix, saturating like the C function.
#[must_use]
pub fn strtoll_prefix(s: &str) -> i64 {
    let t = s.trim_start().as_bytes();
    let mut i = 0;
    let neg = if i < t.len() && (t[i] == b'+' || t[i] == b'-') {
        i += 1;
        t[i - 1] == b'-'
    } else {
        false
    };
    let mut v: i128 = 0;
    while i < t.len() && t[i].is_ascii_digit() {
        v = (v * 10 + i128::from(t[i] - b'0')).min(i128::from(i64::MAX) + 1);
        i += 1;
    }
    let v = if neg { -v } else { v };
    v.clamp(i128::from(i64::MIN), i128::from(i64::MAX)) as i64
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn g17_matches_c() {
        assert_eq!(format_g17(0.0), "0");
        assert_eq!(format_g17(-0.0), "-0");
        assert_eq!(format_g17(1.0), "1");
        assert_eq!(format_g17(0.1), "0.10000000000000001");
        assert_eq!(format_g17(100.0), "100");
        assert_eq!(format_g17(1e17), "1e+17");
        assert_eq!(format_g17(1e16), "10000000000000000");
        assert_eq!(format_g17(1e-5), "1.0000000000000001e-05");
        assert_eq!(format_g17(0.0001), "0.0001");
        assert_eq!(format_g17(-2.5), "-2.5");
        assert_eq!(format_g17(1.5e300), "1.5000000000000001e+300");
        assert_eq!(format_g17(f64::INFINITY), "inf");
        assert_eq!(format_g(123456.0, 3), "1.23e+05");
        for v in [0.1, 1.0 / 3.0, 12345.678, -9.87e-12, 6.02e23] {
            assert_eq!(strtod_prefix(&format_g17(v)).0, v);
        }
    }

    #[test]
    fn escaping_round_trips() {
        let raw = "a\"b\\c\n\t\u{7}é~\u{7f}".as_bytes();
        let e = escape(raw);
        assert_eq!(e, "\"a\\\"b\\\\c\\n\\t\\a\\303\\251~\\177\"");
        assert_eq!(LineCursor::new(e.as_bytes()).read_string(), raw);
    }

    #[test]
    fn reader_string_rules() {
        let mut c = LineCursor::new(b" \t\"x\\e\\7\\q\" bare\tnext \"open");
        assert_eq!(c.read_string(), b"x\x1b\x07\\q");
        assert_eq!(c.read_string(), b"bare");
        assert_eq!(c.read_string(), b"next");
        assert_eq!(c.read_string(), b"open");
        assert!(c.at_end());
        // A backslash at the end of the line ends the string; octal is taken modulo 256.
        assert_eq!(LineCursor::new(b"\"ab\\").read_string(), b"ab");
        assert_eq!(
            LineCursor::new(b"\"\\777\"").read_string(),
            vec![0o777u32 as u8]
        );
    }

    #[test]
    fn lenient_numbers() {
        assert_eq!(strtod_prefix("12.5abc"), (12.5, 4));
        assert_eq!(strtod_prefix("abc"), (0.0, 0));
        assert_eq!(strtod_prefix("1e"), (1.0, 1));
        assert_eq!(strtod_prefix("5."), (5.0, 2));
        assert_eq!(strtoll_prefix("-12x"), -12);
        assert_eq!(strtoll_prefix(""), 0);
        assert_eq!(strtoll_prefix("99999999999999999999"), i64::MAX);
    }
}
