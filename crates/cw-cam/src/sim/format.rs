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
        // The C runtime of the original writes a negative NaN as "-nan(ind)".
        return if v.is_sign_negative() {
            "-nan(ind)"
        } else {
            "nan"
        }
        .to_string();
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

    fn rest(&self) -> String {
        String::from_utf8_lossy(&self.bytes[self.pos..]).into_owned()
    }

    /// Reads a real with C `strtod` at the current position: leading white space is skipped,
    /// the longest number is taken (hex floats included); with no number the value is 0 and the
    /// position does not move, so every later number on the line reads 0 too.
    pub fn read_f64(&mut self) -> f64 {
        let rest = self.rest();
        let (v, n) = strtod_prefix(&rest);
        self.pos += rest[..n].len();
        v
    }

    fn read_integer(&mut self) -> Option<(bool, u128)> {
        let b = self.bytes;
        let mut i = self.pos;
        while i < b.len() && matches!(b[i], b' ' | 0x09..=0x0D) {
            i += 1;
        }
        let neg = if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
            i += 1;
            b[i - 1] == b'-'
        } else {
            false
        };
        let start = i;
        let mut v: u128 = 0;
        while i < b.len() && b[i].is_ascii_digit() {
            v = (v * 10 + u128::from(b[i] - b'0')).min(u128::from(u64::MAX) * 4);
            i += 1;
        }
        if i == start {
            return None;
        }
        self.pos = i;
        Some((neg, v))
    }

    /// Reads a 32-bit `long` with C `strtol` (base 10) semantics: saturates at the 32-bit
    /// limits; 0 without moving when there is no digit.
    pub fn read_long(&mut self) -> i32 {
        match self.read_integer() {
            None => 0,
            Some((neg, v)) => {
                let v = if neg { -(v as i128) } else { v as i128 };
                v.clamp(i128::from(i32::MIN), i128::from(i32::MAX)) as i32
            }
        }
    }

    /// Reads a 32-bit `unsigned long` with C `strtoul` semantics: saturates at the 32-bit
    /// maximum; a minus sign negates modulo 2³²; 0 without moving when there is no digit.
    pub fn read_ulong(&mut self) -> u32 {
        match self.read_integer() {
            None => 0,
            Some((_, v)) if v > u128::from(u32::MAX) => u32::MAX,
            Some((neg, v)) => {
                let v = v as u32;
                if neg { v.wrapping_neg() } else { v }
            }
        }
    }

    /// Reads an integer with C `strtoll` semantics (saturating at the 64-bit limits; 0 without
    /// moving when there is no digit).
    pub fn read_i64(&mut self) -> i64 {
        match self.read_integer() {
            None => 0,
            Some((neg, v)) => {
                let v = if neg { -(v as i128) } else { v as i128 };
                v.clamp(i128::from(i64::MIN), i128::from(i64::MAX)) as i64
            }
        }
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
    let t = s.trim_start_matches([' ', '\t', '\n', '\x0b', '\x0c', '\r']);
    let lead = s.len() - t.len();
    let lower = t.to_ascii_lowercase();
    let (neg, body) = match lower.as_bytes().first() {
        Some(b'-') => (true, &lower[1..]),
        Some(b'+') => (false, &lower[1..]),
        _ => (false, &lower[..]),
    };
    let sign_len = lower.len() - body.len();
    let signed = |v: f64| if neg { -v } else { v };
    if body.starts_with("infinity") {
        return (signed(f64::INFINITY), lead + sign_len + 8);
    }
    if body.starts_with("inf") {
        return (signed(f64::INFINITY), lead + sign_len + 3);
    }
    if let Some(after) = body.strip_prefix("nan") {
        let mut n = 3;
        // An optional "(chars)" of letters, digits and underscores.
        if let Some(inner) = after.strip_prefix('(')
            && let Some(close) = inner.find(')')
            && inner[..close]
                .bytes()
                .all(|c| c.is_ascii_alphanumeric() || c == b'_')
        {
            n += close + 2;
        }
        return (signed(f64::NAN), lead + sign_len + n);
    }
    if body.starts_with("0x") {
        let hb = body.as_bytes();
        let mut i = 2;
        let mut mant: f64 = 0.0;
        let mut digits = 0;
        let mut exp: i64 = 0;
        while i < hb.len() && hb[i].is_ascii_hexdigit() {
            mant = mant * 16.0 + f64::from((hb[i] as char).to_digit(16).unwrap_or(0));
            digits += 1;
            i += 1;
        }
        if i < hb.len() && hb[i] == b'.' {
            i += 1;
            while i < hb.len() && hb[i].is_ascii_hexdigit() {
                mant = mant * 16.0 + f64::from((hb[i] as char).to_digit(16).unwrap_or(0));
                exp -= 4;
                digits += 1;
                i += 1;
            }
        }
        if digits == 0 {
            // Only the leading 0 is a number.
            return (signed(0.0), lead + sign_len + 1);
        }
        if i < hb.len() && hb[i] == b'p' {
            let mut j = i + 1;
            let eneg = j < hb.len() && hb[j] == b'-';
            if j < hb.len() && (hb[j] == b'+' || hb[j] == b'-') {
                j += 1;
            }
            let ds = j;
            let mut e: i64 = 0;
            while j < hb.len() && hb[j].is_ascii_digit() {
                e = (e * 10 + i64::from(hb[j] - b'0')).min(100_000);
                j += 1;
            }
            if j > ds {
                exp += if eneg { -e } else { e };
                i = j;
            }
        }
        let v = mant * 2f64.powi(exp.clamp(-2000, 2000) as i32);
        return (signed(v), lead + sign_len + i);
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
        assert_eq!(strtod_prefix("0x1p3"), (8.0, 5));
        assert_eq!(strtod_prefix("-0x.8"), (-0.5, 5));
        assert_eq!(strtod_prefix("0xg"), (0.0, 1));
        assert!(strtod_prefix("-nan(ind) 1").0.is_nan());
        assert_eq!(strtod_prefix("-nan(ind) 1").1, 9);
        assert_eq!(strtod_prefix("\x0c 2"), (2.0, 3));
    }

    #[test]
    fn cursor_numbers_read_from_the_position() {
        // "1.5x" stops at the x: every later number on the line reads 0.
        let mut c = LineCursor::new(b" 1.5x 2 3");
        assert_eq!(c.read_f64(), 1.5);
        assert_eq!(c.read_f64(), 0.0);
        assert_eq!(c.read_long(), 0);
        let mut c = LineCursor::new(b"99999999999 -99999999999 7");
        assert_eq!(c.read_long(), i32::MAX);
        assert_eq!(c.read_long(), i32::MIN);
        assert_eq!(c.read_ulong(), 7);
        let mut c = LineCursor::new(b"99999999999 -1");
        assert_eq!(c.read_ulong(), u32::MAX);
        assert_eq!(c.read_ulong(), u32::MAX);
        assert_eq!(format_g17(-f64::NAN), "-nan(ind)");
        assert_eq!(format_g17(f64::NAN.copysign(1.0)), "nan");
    }
}
