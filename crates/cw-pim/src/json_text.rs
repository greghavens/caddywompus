//! JSON text read and written exactly as the original's JSON library (nlohmann json 3.x)
//! does, for the files whose bytes must match: the assembly-relationship export and the
//! product-data blob.
//!
//! Writing is compact: no whitespace, no trailing newline. Strings are written as UTF-8
//! with only `"`, `\`, `\b`, `\f`, `\n`, `\r`, `\t` and the other control characters
//! (`\u00xx`, lower-case hex) escaped. Integers are written as decimal. Doubles use the
//! library's grisu2 shortest form: whole values get `.0`, plain notation is used while the
//! decimal point falls within 15 digits left of the first digit or 4 zeros right of it, and
//! otherwise scientific notation with a signed exponent of at least two digits (`1e-05`,
//! `1.5e+16`); zero is `0.0` or `-0.0`; NaN and infinities are `null`.
//!
//! Reading follows the library's strict parser: whitespace is space, tab, line feed and
//! carriage return; one leading UTF-8 byte-order mark is skipped; no comments or trailing
//! commas; strings must be valid UTF-8 without raw control characters and surrogate escapes
//! must pair; numbers without fraction or exponent are integers (unsigned when not
//! negative) unless they overflow 64 bits, in which case they are doubles; nothing may
//! follow the value. A repeated object key keeps its first position and takes the last
//! value.

/// A JSON value.
#[derive(Clone, Debug, PartialEq)]
pub enum Json {
    /// `null`.
    Null,
    /// `true` or `false`.
    Bool(bool),
    /// A negative integer, or any integer built as signed.
    Int(i64),
    /// A non-negative integer as parsed.
    UInt(u64),
    /// A double.
    Float(f64),
    /// A string.
    Str(String),
    /// An array.
    Array(Vec<Json>),
    /// An object; entries are written in the order held.
    Object(Vec<(String, Json)>),
}

impl Json {
    /// An object whose keys keep the given order. A repeated key keeps its first position
    /// and takes the last value.
    pub fn ordered(entries: Vec<(&str, Json)>) -> Self {
        let mut out: Vec<(String, Json)> = Vec::with_capacity(entries.len());
        for (k, v) in entries {
            insert_keep_position(&mut out, k.to_string(), v);
        }
        Json::Object(out)
    }

    /// An object whose keys are written sorted byte-wise, as the library's default object
    /// type keeps them. Objects nested inside it are sorted too, as they are when an
    /// insertion-ordered object is stored into a sorted one.
    pub fn sorted(entries: Vec<(&str, Json)>) -> Self {
        Json::ordered(entries).into_sorted()
    }

    /// This value with every object, at every depth, sorted byte-wise by key.
    pub fn into_sorted(self) -> Self {
        match self {
            Json::Array(items) => Json::Array(items.into_iter().map(Json::into_sorted).collect()),
            Json::Object(mut entries) => {
                entries.sort_by(|a, b| a.0.as_bytes().cmp(b.0.as_bytes()));
                Json::Object(
                    entries
                        .into_iter()
                        .map(|(k, v)| (k, v.into_sorted()))
                        .collect(),
                )
            }
            other => other,
        }
    }

    /// A string value.
    pub fn str(text: &str) -> Self {
        Json::Str(text.to_string())
    }

    /// A string array.
    pub fn strs<S: AsRef<str>>(items: &[S]) -> Self {
        Json::Array(items.iter().map(|s| Json::str(s.as_ref())).collect())
    }

    /// A double array.
    pub fn floats(items: &[f64]) -> Self {
        Json::Array(items.iter().map(|&x| Json::Float(x)).collect())
    }

    /// A double, or `null` when absent.
    pub fn opt_float(value: Option<f64>) -> Self {
        value.map_or(Json::Null, Json::Float)
    }

    /// The compact text of the value.
    pub fn dump(&self) -> String {
        let mut out = String::new();
        self.write(&mut out);
        out
    }

    fn write(&self, out: &mut String) {
        match self {
            Json::Null => out.push_str("null"),
            Json::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
            Json::Int(i) => out.push_str(&i.to_string()),
            Json::UInt(u) => out.push_str(&u.to_string()),
            Json::Float(x) => write_double(*x, out),
            Json::Str(s) => write_string(s, out),
            Json::Array(items) => {
                out.push('[');
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    item.write(out);
                }
                out.push(']');
            }
            Json::Object(entries) => {
                out.push('{');
                for (i, (k, v)) in entries.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    write_string(k, out);
                    out.push(':');
                    v.write(out);
                }
                out.push('}');
            }
        }
    }

    /// Parses JSON text with the library's strict rules, objects keeping document order.
    pub fn parse(bytes: &[u8]) -> Result<Json, ParseError> {
        let mut p = Parser { bytes, pos: 0 };
        if p.bytes.starts_with(&[0xEF, 0xBB, 0xBF]) {
            p.pos = 3;
        }
        p.skip_ws();
        let value = p.value()?;
        p.skip_ws();
        if p.pos != p.bytes.len() {
            return Err(ParseError(p.pos));
        }
        Ok(value)
    }
}

fn insert_keep_position(entries: &mut Vec<(String, Json)>, key: String, value: Json) {
    match entries.iter_mut().find(|(k, _)| *k == key) {
        Some(slot) => slot.1 = value,
        None => entries.push((key, value)),
    }
}

/// A parse failure at a byte offset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ParseError(pub usize);

fn write_string(s: &str, out: &mut String) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0C}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
}

/// Writes a double the way the library does (see the module documentation).
pub fn write_double(x: f64, out: &mut String) {
    if !x.is_finite() {
        out.push_str("null");
        return;
    }
    if x.is_sign_negative() {
        out.push('-');
    }
    let v = x.abs();
    if v == 0.0 {
        out.push_str("0.0");
        return;
    }
    let (digits, exponent) = grisu2(v);
    format_digits(&digits, exponent, out);
}

/// Places shortest digits `d` (value `d × 10^e`) as the library's formatter does, with
/// plain notation for decimal-point positions in (-4, 15].
fn format_digits(d: &[u8], e: i32, out: &mut String) {
    const MIN_EXP: i32 = -4;
    const MAX_EXP: i32 = 15;
    let k = d.len() as i32;
    let n = k + e;
    let digits = std::str::from_utf8(d).unwrap_or("0");
    if k <= n && n <= MAX_EXP {
        out.push_str(digits);
        out.extend(std::iter::repeat_n('0', (n - k) as usize));
        out.push_str(".0");
    } else if 0 < n && n <= MAX_EXP {
        out.push_str(&digits[..n as usize]);
        out.push('.');
        out.push_str(&digits[n as usize..]);
    } else if MIN_EXP < n && n <= 0 {
        out.push_str("0.");
        out.extend(std::iter::repeat_n('0', (-n) as usize));
        out.push_str(digits);
    } else {
        out.push_str(&digits[..1]);
        if k > 1 {
            out.push('.');
            out.push_str(&digits[1..]);
        }
        let exp = n - 1;
        out.push('e');
        out.push(if exp < 0 { '-' } else { '+' });
        let a = exp.unsigned_abs();
        if a < 10 {
            out.push('0');
        }
        out.push_str(&a.to_string());
    }
}

#[derive(Clone, Copy)]
struct DiyFp {
    f: u64,
    e: i32,
}

impl DiyFp {
    fn sub(self, y: DiyFp) -> DiyFp {
        DiyFp {
            f: self.f - y.f,
            e: self.e,
        }
    }

    fn mul(self, y: DiyFp) -> DiyFp {
        let p = u128::from(self.f) * u128::from(y.f) + (1u128 << 63);
        DiyFp {
            f: (p >> 64) as u64,
            e: self.e + y.e + 64,
        }
    }

    fn normalize(self) -> DiyFp {
        let s = self.f.leading_zeros();
        DiyFp {
            f: self.f << s,
            e: self.e - s as i32,
        }
    }

    fn normalize_to(self, target_e: i32) -> DiyFp {
        let delta = self.e - target_e;
        DiyFp {
            f: self.f << delta,
            e: target_e,
        }
    }
}

/// Powers of ten `10^k ≈ f × 2^e` for `k = -300, -292, …, 324`, `f` rounded to 64 bits.
const CACHED_POWERS: [(u64, i32, i32); 79] = [
    (0xAB70FE17C79AC6CA, -1060, -300),
    (0xFF77B1FCBEBCDC4F, -1034, -292),
    (0xBE5691EF416BD60C, -1007, -284),
    (0x8DD01FAD907FFC3C, -980, -276),
    (0xD3515C2831559A83, -954, -268),
    (0x9D71AC8FADA6C9B5, -927, -260),
    (0xEA9C227723EE8BCB, -901, -252),
    (0xAECC49914078536D, -874, -244),
    (0x823C12795DB6CE57, -847, -236),
    (0xC21094364DFB5637, -821, -228),
    (0x9096EA6F3848984F, -794, -220),
    (0xD77485CB25823AC7, -768, -212),
    (0xA086CFCD97BF97F4, -741, -204),
    (0xEF340A98172AACE5, -715, -196),
    (0xB23867FB2A35B28E, -688, -188),
    (0x84C8D4DFD2C63F3B, -661, -180),
    (0xC5DD44271AD3CDBA, -635, -172),
    (0x936B9FCEBB25C996, -608, -164),
    (0xDBAC6C247D62A584, -582, -156),
    (0xA3AB66580D5FDAF6, -555, -148),
    (0xF3E2F893DEC3F126, -529, -140),
    (0xB5B5ADA8AAFF80B8, -502, -132),
    (0x87625F056C7C4A8B, -475, -124),
    (0xC9BCFF6034C13053, -449, -116),
    (0x964E858C91BA2655, -422, -108),
    (0xDFF9772470297EBD, -396, -100),
    (0xA6DFBD9FB8E5B88F, -369, -92),
    (0xF8A95FCF88747D94, -343, -84),
    (0xB94470938FA89BCF, -316, -76),
    (0x8A08F0F8BF0F156B, -289, -68),
    (0xCDB02555653131B6, -263, -60),
    (0x993FE2C6D07B7FAC, -236, -52),
    (0xE45C10C42A2B3B06, -210, -44),
    (0xAA242499697392D3, -183, -36),
    (0xFD87B5F28300CA0E, -157, -28),
    (0xBCE5086492111AEB, -130, -20),
    (0x8CBCCC096F5088CC, -103, -12),
    (0xD1B71758E219652C, -77, -4),
    (0x9C40000000000000, -50, 4),
    (0xE8D4A51000000000, -24, 12),
    (0xAD78EBC5AC620000, 3, 20),
    (0x813F3978F8940984, 30, 28),
    (0xC097CE7BC90715B3, 56, 36),
    (0x8F7E32CE7BEA5C70, 83, 44),
    (0xD5D238A4ABE98068, 109, 52),
    (0x9F4F2726179A2245, 136, 60),
    (0xED63A231D4C4FB27, 162, 68),
    (0xB0DE65388CC8ADA8, 189, 76),
    (0x83C7088E1AAB65DB, 216, 84),
    (0xC45D1DF942711D9A, 242, 92),
    (0x924D692CA61BE758, 269, 100),
    (0xDA01EE641A708DEA, 295, 108),
    (0xA26DA3999AEF774A, 322, 116),
    (0xF209787BB47D6B85, 348, 124),
    (0xB454E4A179DD1877, 375, 132),
    (0x865B86925B9BC5C2, 402, 140),
    (0xC83553C5C8965D3D, 428, 148),
    (0x952AB45CFA97A0B3, 455, 156),
    (0xDE469FBD99A05FE3, 481, 164),
    (0xA59BC234DB398C25, 508, 172),
    (0xF6C69A72A3989F5C, 534, 180),
    (0xB7DCBF5354E9BECE, 561, 188),
    (0x88FCF317F22241E2, 588, 196),
    (0xCC20CE9BD35C78A5, 614, 204),
    (0x98165AF37B2153DF, 641, 212),
    (0xE2A0B5DC971F303A, 667, 220),
    (0xA8D9D1535CE3B396, 694, 228),
    (0xFB9B7CD9A4A7443C, 720, 236),
    (0xBB764C4CA7A44410, 747, 244),
    (0x8BAB8EEFB6409C1A, 774, 252),
    (0xD01FEF10A657842C, 800, 260),
    (0x9B10A4E5E9913129, 827, 268),
    (0xE7109BFBA19C0C9D, 853, 276),
    (0xAC2820D9623BF429, 880, 284),
    (0x80444B5E7AA7CF85, 907, 292),
    (0xBF21E44003ACDD2D, 933, 300),
    (0x8E679C2F5E44FF8F, 960, 308),
    (0xD433179D9C8CB841, 986, 316),
    (0x9E19DB92B4E31BA9, 1013, 324),
];

/// Shortest digits and decimal exponent of a positive finite double (grisu2 with the
/// library's boundaries, cached powers and rounding).
fn grisu2(value: f64) -> (Vec<u8>, i32) {
    const HIDDEN: u64 = 1 << 52;
    const BIAS: i32 = 1075;
    let bits = value.to_bits();
    let be = (bits >> 52) as i32;
    let bf = bits & (HIDDEN - 1);
    let v = if be == 0 {
        DiyFp { f: bf, e: 1 - BIAS }
    } else {
        DiyFp {
            f: bf + HIDDEN,
            e: be - BIAS,
        }
    };
    let lower_closer = bf == 0 && be > 1;
    let m_plus = DiyFp {
        f: 2 * v.f + 1,
        e: v.e - 1,
    }
    .normalize();
    let m_minus = if lower_closer {
        DiyFp {
            f: 4 * v.f - 1,
            e: v.e - 2,
        }
    } else {
        DiyFp {
            f: 2 * v.f - 1,
            e: v.e - 1,
        }
    }
    .normalize_to(m_plus.e);
    let w = v.normalize();

    const ALPHA: i32 = -60;
    let f = ALPHA - m_plus.e - 1;
    let k = (f * 78913) / (1 << 18) + i32::from(f > 0);
    let index = ((300 + k + 7) / 8) as usize;
    let (cf, ce, ck) = CACHED_POWERS[index];
    let c = DiyFp { f: cf, e: ce };
    let w = w.mul(c);
    let w_minus = m_minus.mul(c);
    let w_plus = m_plus.mul(c);
    let lo = DiyFp {
        f: w_minus.f + 1,
        e: w_minus.e,
    };
    let hi = DiyFp {
        f: w_plus.f - 1,
        e: w_plus.e,
    };
    let mut exponent = -ck;
    let digits = digit_gen(&mut exponent, lo, w, hi);
    (digits, exponent)
}

fn digit_gen(exponent: &mut i32, m_minus: DiyFp, w: DiyFp, m_plus: DiyFp) -> Vec<u8> {
    let mut buf = Vec::with_capacity(17);
    let mut delta = m_plus.sub(m_minus).f;
    let mut dist = m_plus.sub(w).f;
    let shift = (-m_plus.e) as u32;
    let one = 1u64 << shift;
    let mut p1 = (m_plus.f >> shift) as u32;
    let mut p2 = m_plus.f & (one - 1);

    let (mut n, mut pow10) = match p1 {
        1_000_000_000.. => (10, 1_000_000_000u32),
        100_000_000.. => (9, 100_000_000),
        10_000_000.. => (8, 10_000_000),
        1_000_000.. => (7, 1_000_000),
        100_000.. => (6, 100_000),
        10_000.. => (5, 10_000),
        1_000.. => (4, 1_000),
        100.. => (3, 100),
        10.. => (2, 10),
        _ => (1, 1),
    };
    while n > 0 {
        let d = p1 / pow10;
        p1 %= pow10;
        buf.push(b'0' + d as u8);
        n -= 1;
        let rest = (u64::from(p1) << shift) + p2;
        if rest <= delta {
            *exponent += n;
            round(&mut buf, dist, delta, rest, u64::from(pow10) << shift);
            return buf;
        }
        pow10 /= 10;
    }
    let mut m = 0;
    loop {
        p2 *= 10;
        let d = p2 >> shift;
        p2 &= one - 1;
        buf.push(b'0' + d as u8);
        m += 1;
        delta *= 10;
        dist *= 10;
        if p2 <= delta {
            break;
        }
    }
    *exponent -= m;
    round(&mut buf, dist, delta, p2, one);
    buf
}

fn round(buf: &mut [u8], dist: u64, delta: u64, mut rest: u64, ten_k: u64) {
    while rest < dist
        && delta - rest >= ten_k
        && (rest + ten_k < dist || dist - rest > rest + ten_k - dist)
    {
        if let Some(last) = buf.last_mut() {
            *last -= 1;
        }
        rest += ten_k;
    }
}

struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl Parser<'_> {
    fn err<T>(&self) -> Result<T, ParseError> {
        Err(ParseError(self.pos))
    }

    fn skip_ws(&mut self) {
        while let Some(b' ' | b'\t' | b'\n' | b'\r') = self.bytes.get(self.pos) {
            self.pos += 1;
        }
    }

    fn literal(&mut self, word: &[u8], value: Json) -> Result<Json, ParseError> {
        if self.bytes[self.pos..].starts_with(word) {
            self.pos += word.len();
            Ok(value)
        } else {
            self.err()
        }
    }

    fn value(&mut self) -> Result<Json, ParseError> {
        match self.bytes.get(self.pos) {
            Some(b'{') => {
                self.pos += 1;
                let mut entries = Vec::new();
                self.skip_ws();
                if self.bytes.get(self.pos) == Some(&b'}') {
                    self.pos += 1;
                    return Ok(Json::Object(entries));
                }
                loop {
                    self.skip_ws();
                    if self.bytes.get(self.pos) != Some(&b'"') {
                        return self.err();
                    }
                    let key = self.string()?;
                    self.skip_ws();
                    if self.bytes.get(self.pos) != Some(&b':') {
                        return self.err();
                    }
                    self.pos += 1;
                    self.skip_ws();
                    let v = self.value()?;
                    insert_keep_position(&mut entries, key, v);
                    self.skip_ws();
                    match self.bytes.get(self.pos) {
                        Some(b',') => self.pos += 1,
                        Some(b'}') => {
                            self.pos += 1;
                            return Ok(Json::Object(entries));
                        }
                        _ => return self.err(),
                    }
                }
            }
            Some(b'[') => {
                self.pos += 1;
                let mut items = Vec::new();
                self.skip_ws();
                if self.bytes.get(self.pos) == Some(&b']') {
                    self.pos += 1;
                    return Ok(Json::Array(items));
                }
                loop {
                    self.skip_ws();
                    items.push(self.value()?);
                    self.skip_ws();
                    match self.bytes.get(self.pos) {
                        Some(b',') => self.pos += 1,
                        Some(b']') => {
                            self.pos += 1;
                            return Ok(Json::Array(items));
                        }
                        _ => return self.err(),
                    }
                }
            }
            Some(b'"') => Ok(Json::Str(self.string()?)),
            Some(b't') => self.literal(b"true", Json::Bool(true)),
            Some(b'f') => self.literal(b"false", Json::Bool(false)),
            Some(b'n') => self.literal(b"null", Json::Null),
            Some(b'-' | b'0'..=b'9') => self.number(),
            _ => self.err(),
        }
    }

    fn hex4(&mut self) -> Result<u32, ParseError> {
        let Some(chunk) = self.bytes.get(self.pos..self.pos + 4) else {
            return self.err();
        };
        let text = std::str::from_utf8(chunk).map_err(|_| ParseError(self.pos))?;
        if !text.bytes().all(|b| b.is_ascii_hexdigit()) {
            return self.err();
        }
        self.pos += 4;
        u32::from_str_radix(text, 16).map_err(|_| ParseError(self.pos))
    }

    fn string(&mut self) -> Result<String, ParseError> {
        self.pos += 1;
        let mut out: Vec<u8> = Vec::new();
        loop {
            let Some(&b) = self.bytes.get(self.pos) else {
                return self.err();
            };
            match b {
                b'"' => {
                    self.pos += 1;
                    return String::from_utf8(out).map_err(|_| ParseError(self.pos));
                }
                b'\\' => {
                    self.pos += 1;
                    let Some(&e) = self.bytes.get(self.pos) else {
                        return self.err();
                    };
                    self.pos += 1;
                    let c = match e {
                        b'"' => '"',
                        b'\\' => '\\',
                        b'/' => '/',
                        b'b' => '\u{08}',
                        b'f' => '\u{0C}',
                        b'n' => '\n',
                        b'r' => '\r',
                        b't' => '\t',
                        b'u' => {
                            let first = self.hex4()?;
                            let code = if (0xD800..0xDC00).contains(&first) {
                                if self.bytes.get(self.pos..self.pos + 2) != Some(b"\\u") {
                                    return self.err();
                                }
                                self.pos += 2;
                                let second = self.hex4()?;
                                if !(0xDC00..0xE000).contains(&second) {
                                    return self.err();
                                }
                                0x10000 + ((first - 0xD800) << 10) + (second - 0xDC00)
                            } else if (0xDC00..0xE000).contains(&first) {
                                return self.err();
                            } else {
                                first
                            };
                            char::from_u32(code).ok_or(ParseError(self.pos))?
                        }
                        _ => return self.err(),
                    };
                    let mut tmp = [0u8; 4];
                    out.extend_from_slice(c.encode_utf8(&mut tmp).as_bytes());
                }
                0x00..=0x1F => return self.err(),
                _ => {
                    out.push(b);
                    self.pos += 1;
                }
            }
        }
    }

    fn number(&mut self) -> Result<Json, ParseError> {
        let start = self.pos;
        let digits = |p: &mut Self| {
            let s = p.pos;
            while p.bytes.get(p.pos).is_some_and(u8::is_ascii_digit) {
                p.pos += 1;
            }
            p.pos - s
        };
        let negative = self.bytes[self.pos] == b'-';
        if negative {
            self.pos += 1;
        }
        match self.bytes.get(self.pos) {
            Some(b'0') => self.pos += 1,
            Some(b'1'..=b'9') => {
                digits(self);
            }
            _ => return self.err(),
        }
        let mut is_float = false;
        if self.bytes.get(self.pos) == Some(&b'.') {
            self.pos += 1;
            if digits(self) == 0 {
                return self.err();
            }
            is_float = true;
        }
        if let Some(b'e' | b'E') = self.bytes.get(self.pos) {
            self.pos += 1;
            if let Some(b'+' | b'-') = self.bytes.get(self.pos) {
                self.pos += 1;
            }
            if digits(self) == 0 {
                return self.err();
            }
            is_float = true;
        }
        let text = std::str::from_utf8(&self.bytes[start..self.pos]).unwrap_or("0");
        if !is_float {
            if negative {
                if let Ok(i) = text.parse::<i64>() {
                    return Ok(Json::Int(i));
                }
            } else if let Ok(u) = text.parse::<u64>() {
                return Ok(Json::UInt(u));
            }
        }
        text.parse::<f64>()
            .map(Json::Float)
            .map_err(|_| ParseError(start))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn d(x: f64) -> String {
        Json::Float(x).dump()
    }

    #[test]
    fn doubles_use_the_library_forms() {
        assert_eq!(d(1.0), "1.0");
        assert_eq!(d(0.0), "0.0");
        assert_eq!(d(-0.0), "-0.0");
        assert_eq!(d(0.1), "0.1");
        assert_eq!(d(-2.5), "-2.5");
        assert_eq!(d(0.0001), "0.0001");
        assert_eq!(d(0.00001), "1e-05");
        assert_eq!(d(0.000015), "1.5e-05");
        assert_eq!(d(1e14), "100000000000000.0");
        assert_eq!(d(1e15), "1e+15");
        assert_eq!(d(1e16), "1e+16");
        assert_eq!(d(1.5e16), "1.5e+16");
        assert_eq!(d(123456.789), "123456.789");
        assert_eq!(d(1e100), "1e+100");
        assert_eq!(d(5e-324), "5e-324");
        assert_eq!(d(f64::MAX), "1.7976931348623157e+308");
        assert_eq!(d(std::f64::consts::PI), "3.141592653589793");
        assert_eq!(d(f64::NAN), "null");
        assert_eq!(d(f64::NEG_INFINITY), "null");
    }

    /// Doubles written by the library itself (every hundredth of 200 000 pseudo-random bit
    /// patterns), one `bits text` pair per line.
    #[test]
    fn doubles_match_the_library_output() {
        let reference = include_str!("../testdata/json_doubles.txt");
        let mut count = 0;
        for line in reference.lines() {
            let (bits, want) = line.split_once(' ').unwrap();
            let v = f64::from_bits(u64::from_str_radix(bits, 16).unwrap());
            assert_eq!(d(v), want, "{bits}");
            assert_eq!(want.parse::<f64>().unwrap().to_bits(), v.to_bits());
            count += 1;
        }
        assert!(count > 1500);
        // grisu2 is not always shortest; the library keeps the longer digits.
        assert_eq!(d(4.78739818996405e106), "4.7873981899640504e+106");
    }

    #[test]
    fn strings_escape_only_what_the_library_escapes() {
        let s = Json::str("a\"b\\c/\u{08}\u{0C}\n\r\t\u{01}\u{1f}\u{7f}é✓");
        assert_eq!(
            s.dump(),
            "\"a\\\"b\\\\c/\\b\\f\\n\\r\\t\\u0001\\u001f\u{7f}é✓\""
        );
    }

    #[test]
    fn objects_ordered_and_sorted() {
        let o = Json::ordered(vec![
            ("z", Json::Int(1)),
            (
                "a",
                Json::sorted(vec![("y", Json::Null), ("b", Json::Null)]),
            ),
        ]);
        assert_eq!(o.dump(), r#"{"z":1,"a":{"b":null,"y":null}}"#);
        let nested = Json::sorted(vec![
            (
                "b",
                Json::ordered(vec![("z", Json::Null), ("a", Json::Null)]),
            ),
            ("B", Json::Array(vec![])),
            ("a", Json::Bool(true)),
        ]);
        assert_eq!(
            nested.dump(),
            r#"{"B":[],"a":true,"b":{"a":null,"z":null}}"#
        );
    }

    #[test]
    fn parse_then_dump_reformats_like_the_library() {
        let text = "\u{feff}{ \"zeta\" : 1, \"alpha\": \"a\\/b\\u0041\\ud83d\\ude00\",\n\
                    \"n\": [1.50, 2e3, -0, -7, 18446744073709551615, 18446744073709551616] ,\
                    \"zeta\": true }";
        let v = Json::parse(text.as_bytes()).unwrap();
        assert_eq!(
            v.dump(),
            "{\"zeta\":true,\"alpha\":\"a/bA\u{1F600}\",\"n\":[1.5,2000.0,0,-7,\
             18446744073709551615,1.8446744073709552e+19]}"
        );
    }

    #[test]
    fn parser_rejects_what_the_strict_parser_rejects() {
        for bad in [
            &b""[..],
            b"   ",
            b"{\"a\":1,}",
            b"[1,]",
            b"// c\n{}",
            b"{} x",
            b"01",
            b"1.",
            b"-",
            b"\"\\ud800\"",
            b"\"\\udc00\"",
            b"\"tab\there\"",
            b"\"\xff\"",
            b"'a'",
            b"tru",
        ] {
            assert!(
                Json::parse(bad).is_err(),
                "{:?}",
                String::from_utf8_lossy(bad)
            );
        }
        assert_eq!(Json::parse(b" null ").unwrap(), Json::Null);
    }
}
