//! Reading a DXF file's groups as the reference reader reads them.
//!
//! **Lines.** A text file is read line by line, a line ending at a carriage return or a line
//! feed; a carriage return and line feed in either order end one line. A byte above 0x7F is
//! decoded in the file's encoding as it is met: by the code page in force (a lead byte takes
//! the next byte with it, whatever it is), or as UTF-8 in files of release 2007 and later
//! (a lead byte gathers the bytes its form calls for, and the run must decode to exactly
//! one UTF-16 unit; a byte that leads no form ends the line, and a run that decodes to
//! anything else stops the read). Nothing marks a byte-order mark.
//!
//! **Encoding.** Before reading, the reader walks the groups from the start to the first
//! `ENDSEC`, decoding with the system code page: `$ACADVER` sets the release (an unknown one
//! fails the read; releases after 2004 switch to UTF-8 at once), `$DWGCODEPAGE` names the
//! code page (matched case-blind as a prefix of the names, searched from the last), and
//! `$HANDSEED` with handles on and a zero seed fails the read. The groups are then read again
//! from the start.
//!
//! **Groups.** A text group is a code line, read as an integer, then a value line. Code 999
//! is a comment, skipped with its line. A code whose decade the reader has no type for
//! fails the read before its value is read. Strings lose a caret escape (`^ ` is `^`, `^`
//! and any other character is that character less 0x40; `^` at the end of the line fails),
//! end at their first zero character, and have their `\U+` and `\M+` escapes decoded. Reals
//! and integers are read by the reader's own number routines ([`fast_real`],
//! [`fast_int`], [`scan`]), and a value they cannot read fails the read.
//!
//! **Binary.** A file whose first 18 bytes are `AutoCAD Binary DXF` is binary from byte 22.
//! Codes are two bytes when the first two bytes there are zero, otherwise one byte, with 255
//! escaping a two-byte code. Values take their type from the code's decade; strings end at a
//! zero byte and are decoded as in text; binary chunks (310–319, 1004) are at most 127
//! bytes; 16-bit integers are read unsigned; booleans must be 0 or 1.
//!
//! **Objects.** The groups of objects (everything but the header and the thumbnail image)
//! then go through the filer that hands them to the objects: a code with no type fails, a
//! point's X group must be followed at once by its Y group, and 16-bit values become signed
//! (see [`read_groups`]).

use super::dxf::DxfPair;

/// The reader's release numbers for the `$ACADVER` names it knows.
const RELEASES: &[(&str, i32)] = &[
    ("MC0.0", 0),
    ("AC1.2", 1),
    ("AC1.40", 2),
    ("AC1.50", 3),
    ("AC2.10", 5),
    ("AC2.20", 4),
    ("AC2.21", 6),
    ("AC2.22", 7),
    ("AC1001", 8),
    ("AC1002", 9),
    ("AC1003", 10),
    ("AC1004", 11),
    ("AC1005", 12),
    ("AC1006", 13),
    ("AC1007", 14),
    ("AC1008", 15),
    ("AC1009", 16),
    ("AC1010", 17),
    ("AC1011", 18),
    ("AC1012", 19),
    ("AC1013", 20),
    ("AC1014", 21),
    ("AC1500", 22),
    ("AC1015", 23),
    ("AC402a", 24),
    ("AC402b", 25),
    ("AC1018", 25),
    ("AC701a", 26),
    ("AC1021", 27),
    ("AC802@", 28),
    ("AC1024", 29),
    ("AC901@", 30),
    ("AC1027", 31),
    ("AC111@", 32),
    ("AC1032", 33),
];

/// The release number an unknown `$ACADVER` gives.
const UNKNOWN_RELEASE: i32 = 0xfe;

/// The last release whose strings are in a code page; later ones are UTF-8.
const LAST_CODE_PAGE_RELEASE: i32 = 25;

/// The code page names `$DWGCODEPAGE` is matched against, by id, with the Windows code page
/// each stands for (0 for none the reader can decode).
const CODE_PAGES: &[(&str, u16)] = &[
    ("undefined", 0),
    ("ascii", 0),
    ("iso8859-1", 1252),
    ("iso8859-2", 1250),
    ("iso8859-3", 0),
    ("iso8859-4", 0),
    ("iso8859-5", 0),
    ("iso8859-6", 0),
    ("iso8859-7", 1253),
    ("iso8859-8", 0),
    ("iso8859-9", 1254),
    ("dos437", 437),
    ("dos850", 850),
    ("dos852", 852),
    ("dos855", 855),
    ("dos857", 857),
    ("dos860", 860),
    ("dos861", 861),
    ("dos863", 863),
    ("dos864", 864),
    ("dos865", 865),
    ("dos869", 869),
    ("dos932_m", 932),
    ("mac-roman", 0),
    ("big5_m", 950),
    ("ksc5601_m", 949),
    ("johab_m", 1361),
    ("dos866", 866),
    ("ANSI_1250", 1250),
    ("ANSI_1251", 1251),
    ("ANSI_1252", 1252),
    ("gb2312_m", 936),
    ("ANSI_1253", 1253),
    ("ANSI_1254", 1254),
    ("ANSI_1255", 1255),
    ("ANSI_1256", 1256),
    ("ANSI_1257", 1257),
    ("ANSI_874", 874),
    ("ANSI_932", 932),
    ("ANSI_936", 936),
    ("ANSI_949", 949),
    ("ANSI_950", 950),
    ("ANSI_1361", 1361),
    ("ANSI_1200", 0),
    ("ANSI_1258", 1258),
];

/// The id the system's ANSI code page `cp` stands for.
fn system_code_page_id(cp: u16) -> u8 {
    match cp {
        874 => 37,
        932 => 38,
        936 => 39,
        949 => 40,
        950 => 41,
        1250 => 28,
        1251 => 29,
        1253 => 32,
        1254 => 33,
        1255 => 34,
        1256 => 35,
        1257 => 36,
        1258 => 44,
        1361 => 42,
        _ => 30,
    }
}

/// The byte-to-character tables of the code pages, as the reader's conversion gives them:
/// per code page its number, its lead bytes, the characters of bytes 0x80–0xFF that lead
/// nothing, and the characters of each lead byte followed by each byte.
static TABLES: &[u8] = include_bytes!("dxf_code_pages.bin");

struct CodePage {
    leads: [bool; 128],
    single: [u16; 128],
    /// Per lead byte, 256 characters.
    double: Vec<[u16; 256]>,
    lead_index: [u8; 128],
}

fn code_page(cp: u16) -> Option<&'static CodePage> {
    use std::collections::HashMap;
    use std::sync::OnceLock;
    static PAGES: OnceLock<HashMap<u16, CodePage>> = OnceLock::new();
    PAGES
        .get_or_init(|| {
            let mut out = HashMap::new();
            let mut at = 0;
            let u16_at = |i: usize| u16::from_le_bytes([TABLES[i], TABLES[i + 1]]);
            while at < TABLES.len() {
                let cp = u16_at(at);
                let n = usize::from(TABLES[at + 2]);
                at += 3;
                let mut page = CodePage {
                    leads: [false; 128],
                    single: [0; 128],
                    double: Vec::with_capacity(n),
                    lead_index: [0; 128],
                };
                for (k, &b) in TABLES[at..at + n].iter().enumerate() {
                    page.leads[usize::from(b - 0x80)] = true;
                    page.lead_index[usize::from(b - 0x80)] = k as u8;
                }
                at += n;
                for slot in &mut page.single {
                    *slot = u16_at(at);
                    at += 2;
                }
                for _ in 0..n {
                    let mut row = [0u16; 256];
                    for slot in &mut row {
                        *slot = u16_at(at);
                        at += 2;
                    }
                    page.double.push(row);
                }
                out.insert(cp, page);
            }
            out
        })
        .get(&cp)
}

/// The characters the reader's C library calls white space.
pub(crate) fn is_space(c: u16) -> bool {
    matches!(
        c,
        0x09..=0x0d | 0x20 | 0x85 | 0xa0 | 0x1680 | 0x2000..=0x200a | 0x2028 | 0x2029 | 0x202f
            | 0x205f | 0x3000
    )
}

fn digit(c: u16) -> Option<u32> {
    cw_drawing::mif::decimal_digit(c).map(u32::from)
}

const NEWLINE: u16 = 10;

/// The character at `i`, or zero past the end (the string's terminator).
fn at(s: &[u16], i: usize) -> u16 {
    s.get(i).copied().unwrap_or(0)
}

/// Skips white space other than a line feed, as the reader's number routines do first.
fn skip_space(s: &[u16]) -> usize {
    let mut i = 0;
    while is_space(at(s, i)) && at(s, i) != NEWLINE {
        i += 1;
    }
    i
}

/// The reader's own routine for a real: digits with at most one decimal point, read as a
/// running `value * 10 + digit` and divided by powers of ten for the decimals, when the
/// number is followed by white space; anything else goes to [`scan`] with `%le`.
pub(crate) fn fast_real(s: &[u16]) -> Option<f64> {
    let mut i = skip_space(s);
    let negative = at(s, i) == u16::from(b'-');
    if negative {
        i += 1;
    }
    let Some(first) = digit(at(s, i)) else {
        return scan(s, Conversion::Real).map(Scanned::real);
    };
    let mut value = f64::from(first);
    let mut seen_point = false;
    let mut count;
    loop {
        count = 0u32;
        loop {
            i += 1;
            let Some(d) = digit(at(s, i)) else { break };
            count += 1;
            value = value * 10.0 + f64::from(d);
        }
        if at(s, i) != u16::from(b'.') || seen_point {
            break;
        }
        seen_point = true;
    }
    let c = at(s, i);
    if !(is_space(c) || c == NEWLINE) {
        return scan(s, Conversion::Real).map(Scanned::real);
    }
    if seen_point {
        let mut power = 10.0f64;
        let mut n = count;
        while n != 0 {
            if n & 1 != 0 {
                value /= power;
            }
            power *= power;
            n >>= 1;
        }
    }
    Some(if negative { -value } else { value })
}

/// The reader's own routine for a 32-bit integer: leading digits read with wrapping
/// arithmetic, whatever follows them; anything that does not start with a digit goes to
/// [`scan`] with `%d`.
pub(crate) fn fast_int(s: &[u16]) -> Option<i32> {
    let mut i = skip_space(s);
    let negative = at(s, i) == u16::from(b'-');
    if negative {
        i += 1;
    }
    let Some(first) = digit(at(s, i)) else {
        return scan(s, Conversion::Int).map(|v| v.int() as i32);
    };
    let mut value = first as i32;
    i += 1;
    while let Some(d) = digit(at(s, i)) {
        value = (d as i32).wrapping_add(value.wrapping_mul(10));
        i += 1;
    }
    Some(if negative {
        value.wrapping_neg()
    } else {
        value
    })
}

/// The same for a 64-bit integer, going to [`scan`] with `%I64d`.
pub(crate) fn fast_int64(s: &[u16]) -> Option<i64> {
    let mut i = skip_space(s);
    let negative = at(s, i) == u16::from(b'-');
    if negative {
        i += 1;
    }
    let Some(first) = digit(at(s, i)) else {
        return scan(s, Conversion::Int64).map(Scanned::int);
    };
    let mut value = i64::from(first);
    i += 1;
    while let Some(d) = digit(at(s, i)) {
        value = i64::from(d).wrapping_add(value.wrapping_mul(10));
        i += 1;
    }
    Some(if negative {
        value.wrapping_neg()
    } else {
        value
    })
}

/// The conversions the reader asks its scanner for.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Conversion {
    /// `%le`
    Real,
    /// `%d`
    Int,
    /// `%I64d`
    Int64,
}

#[derive(Clone, Copy)]
pub(crate) enum Scanned {
    Real(f64),
    Int(i64),
}

impl Scanned {
    fn real(self) -> f64 {
        match self {
            Scanned::Real(v) => v,
            Scanned::Int(v) => v as f64,
        }
    }
    fn int(self) -> i64 {
        match self {
            Scanned::Int(v) => v,
            Scanned::Real(v) => v as i64,
        }
    }
}

const EOF: i32 = -1;

/// The reader's own scanner, for one conversion over a whole string: white space skipped
/// first; for a real an optional sign that a digit or point must follow, digits (no more
/// once the value passes 1.7976931348623158e307) with at most one point, then `e` or `E`, an
/// optional sign and exponent digits (no more once the exponent passes 9), the value scaled
/// by squaring powers of ten; for an integer an optional sign that a digit must follow and
/// digits, read with wrapping 64-bit arithmetic and cut to 32 bits for `%d`. `None` when
/// it converts nothing.
pub(crate) fn scan(s: &[u16], conversion: Conversion) -> Option<Scanned> {
    let mut pos = 0usize;
    let mut next = || -> i32 {
        let c = at(s, pos);
        pos += 1;
        if c == 0 { EOF } else { i32::from(c) }
    };
    let space = |c: i32| c != EOF && is_space(c as u16);
    let digit_of = |c: i32| if c == EOF { None } else { digit(c as u16) };
    let mut c = next();
    while space(c) {
        c = next();
    }
    match conversion {
        Conversion::Real => {
            let mut width: u32 = 0xffff;
            let mut negative = false;
            if c == i32::from(b'+') || c == i32::from(b'-') {
                negative = c == i32::from(b'-');
                c = next();
                if digit_of(c).is_some() || c == i32::from(b'.') {
                    width -= 1;
                } else {
                    return None;
                }
            }
            let mut value = 0.0f64;
            let mut have = false;
            let mut before_point = true;
            let mut adjust: i32 = 0;
            let mut left: u32;
            loop {
                width = width.wrapping_sub(1);
                left = width;
                match digit_of(c) {
                    None => {
                        if c != i32::from(b'.') || !before_point {
                            break;
                        }
                        adjust = 0;
                        before_point = false;
                    }
                    Some(d) => {
                        if value > 1.797_693_134_862_315_8e307 {
                            break;
                        }
                        value = value * 10.0 + f64::from(d);
                        have = true;
                    }
                }
                adjust -= 1;
                c = next();
                if width == 0 {
                    left = u32::MAX;
                    break;
                }
            }
            let mut exponent: i32 = if before_point { 0 } else { adjust + 1 };
            if negative {
                value = -value;
            }
            let mut scale = true;
            if (c == i32::from(b'e') || c == i32::from(b'E')) && left != 0 {
                c = next();
                let mut remaining = left.wrapping_sub(1);
                if remaining != 0 {
                    let mut minus = false;
                    if c == i32::from(b'-') {
                        minus = true;
                        remaining = left.wrapping_sub(2);
                        c = next();
                    } else if c == i32::from(b'+') {
                        remaining = left.wrapping_sub(2);
                        c = next();
                    }
                    let mut e: i64 = 0;
                    while remaining != 0 {
                        let Some(d) = digit_of(c) else { break };
                        if e > 9 {
                            break;
                        }
                        e = i64::from(d) + e * 10;
                        c = next();
                        remaining = remaining.wrapping_sub(1);
                    }
                    let e = e as i32;
                    exponent = if minus {
                        exponent.wrapping_sub(e)
                    } else {
                        exponent.wrapping_add(e)
                    };
                } else {
                    scale = false;
                }
            }
            if scale {
                let mut power = 10.0f64;
                let mut n = exponent.unsigned_abs();
                while n != 0 {
                    if n & 1 != 0 {
                        if exponent < 0 {
                            value /= power;
                        } else {
                            value *= power;
                        }
                    }
                    power *= power;
                    n >>= 1;
                }
            }
            have.then_some(Scanned::Real(value))
        }
        Conversion::Int | Conversion::Int64 => {
            let mut width: u32 = 0xffff;
            let mut negative = false;
            if c == i32::from(b'+') || c == i32::from(b'-') {
                negative = c == i32::from(b'-');
                c = next();
                if digit_of(c).is_some() {
                    width -= 1;
                } else {
                    return None;
                }
            }
            let mut value: i64 = 0;
            let mut have = false;
            while width != 0 {
                width -= 1;
                let Some(d) = digit_of(c) else { break };
                value = i64::from(d).wrapping_add(value.wrapping_mul(10));
                c = next();
                have = true;
            }
            if !have {
                return None;
            }
            if negative {
                value = value.wrapping_neg();
            }
            Some(Scanned::Int(if conversion == Conversion::Int {
                i64::from(value as i32)
            } else {
                value
            }))
        }
    }
}

/// How bytes above 0x7F are read.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Encoding {
    /// A code page, by id.
    CodePage(u8),
    Utf8,
}

/// What a decoder gives for one character.
enum Decoded {
    Char(u16),
    /// No character: the line (or string) ends here.
    End,
    /// The input is broken: every later read fails.
    Broken,
}

struct Input<'a> {
    bytes: &'a [u8],
    pos: usize,
    encoding: Encoding,
    broken: bool,
}

/// The UTF-16 units of one UTF-8 run as the reader's conversion gives them: a lead byte's
/// form decides how many bytes follow; a form cut short by the end consumes the rest as one
/// replacement character.
fn decode_utf8(b: &[u8]) -> Vec<u16> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let ch = b[i];
        if ch < 0x80 {
            out.push(u16::from(ch));
            i += 1;
            continue;
        }
        let len = match ch {
            0xc2..=0xdf => 1,
            0xe0..=0xef => 2,
            0xf0..=0xf4 => 3,
            _ => 0,
        };
        let mask = [0x7fu32, 0x1f, 0x0f, 0x07][len];
        let mut res = u32::from(ch) & mask;
        let end = i + 1 + len;
        let mut last = i;
        let value = if end > b.len() {
            last = end - 1;
            None
        } else {
            let tail = |k: usize| u32::from(b[end - k]) ^ 0x80;
            let mut step = len;
            let mut got = None;
            'decode: {
                if step == 3 {
                    let x = tail(3);
                    if x >= 0x40 {
                        break 'decode;
                    }
                    res = (res << 6) | x;
                    last += 1;
                    if res < 0x10 {
                        break 'decode;
                    }
                    step = 2;
                }
                if step == 2 {
                    let x = tail(2);
                    if x >= 0x40 {
                        break 'decode;
                    }
                    res = (res << 6) | x;
                    if res >= 0x11_0000 >> 6 {
                        break 'decode;
                    }
                    last += 1;
                    if res < 0x20 {
                        break 'decode;
                    }
                    if (0xd800 >> 6..=0xdfff >> 6).contains(&res) {
                        break 'decode;
                    }
                    step = 1;
                }
                if step == 1 {
                    let x = tail(1);
                    if x >= 0x40 {
                        break 'decode;
                    }
                    res = (res << 6) | x;
                    last += 1;
                    if res < 0x80 {
                        break 'decode;
                    }
                    got = Some(res);
                }
            }
            got
        };
        match value {
            None => out.push(0xfffd),
            Some(v) if v >= 0x1_0000 => {
                let v = v - 0x1_0000;
                out.push(0xd800 | (v >> 10) as u16);
                out.push(0xdc00 | (v & 0x3ff) as u16);
            }
            Some(v) => out.push(v as u16),
        }
        i = last + 1;
    }
    out
}

impl Input<'_> {
    fn at_end(&self) -> bool {
        self.pos >= self.bytes.len()
    }

    /// Decodes the character a byte above 0x7F starts.
    fn decode_high(&mut self) -> Decoded {
        match self.encoding {
            Encoding::CodePage(id) => {
                let b = self.bytes[self.pos];
                self.pos += 1;
                let Some(page) = code_page(CODE_PAGES[usize::from(id)].1) else {
                    return Decoded::Char(u16::from(b'?'));
                };
                let k = usize::from(b - 0x80);
                if page.leads[k] {
                    let Some(&t) = self.bytes.get(self.pos) else {
                        return Decoded::End;
                    };
                    self.pos += 1;
                    Decoded::Char(page.double[usize::from(page.lead_index[k])][usize::from(t)])
                } else {
                    Decoded::Char(page.single[k])
                }
            }
            Encoding::Utf8 => {
                let lead = self.bytes[self.pos];
                self.pos += 1;
                let want = match lead {
                    0xc0..=0xdf => 2,
                    0xe0..=0xef => 3,
                    0xf0..=0xf7 => 4,
                    _ => return Decoded::End,
                };
                let mut run = vec![lead];
                while run.len() < want {
                    let Some(&b) = self.bytes.get(self.pos) else {
                        return Decoded::End;
                    };
                    self.pos += 1;
                    run.push(b);
                }
                let cut = run.iter().position(|&b| b == 0).unwrap_or(run.len());
                let units = decode_utf8(&run[..cut]);
                if let [one] = units[..] {
                    Decoded::Char(one)
                } else {
                    self.broken = true;
                    Decoded::Broken
                }
            }
        }
    }

    /// One text line, its ending kept as a line feed: `None` when nothing is left to read or
    /// the input is broken. With `grow` false a line stops at `limit - 1` characters.
    fn line(&mut self, limit: usize, grow: bool) -> Option<Vec<u16>> {
        let mut out: Vec<u16> = Vec::new();
        let mut cap = limit - 1;
        loop {
            if self.at_end() {
                break;
            }
            let b = self.bytes[self.pos];
            if b == b'\r' || b == b'\n' {
                self.pos += 1;
                out.push(NEWLINE);
                if self.bytes.get(self.pos) == Some(&(b ^ 7)) {
                    self.pos += 1;
                }
                return (!self.broken).then_some(out);
            }
            if b >= 0x80 {
                match self.decode_high() {
                    Decoded::Char(c) => out.push(c),
                    Decoded::End | Decoded::Broken => break,
                }
            } else {
                out.push(u16::from(b));
                self.pos += 1;
            }
            if out.len() == cap {
                if !grow {
                    break;
                }
                cap += limit;
            }
        }
        (!self.broken && !out.is_empty()).then_some(out)
    }
}

/// The longest code line the reader takes, less its terminator.
const CODE_LINE: usize = 0x803;

/// The decades the reader reads at all.
fn decade_is_read(code: i32) -> bool {
    matches!(
        code / 10,
        0..=7 | 9..=14 | 16 | 17 | 21..=23 | 27..=47 | 100..=104 | 107
    )
}

fn is_string_decade(d: i32) -> bool {
    matches!(d, 0 | 10 | 30..=36 | 39 | 41 | 43 | 47 | 100)
}

/// Whether a group holds a 16-bit integer: the integer decades but the 32-bit ones (90–99,
/// 420–429, 440–459, 1071), the 64-bit one (160–169) and the Booleans (290–299).
fn is_short(code: i32) -> bool {
    matches!(code / 10, 6 | 7 | 17 | 27 | 28 | 37 | 38 | 40 | 107) && code != 1071
}

/// A value as the reader keeps it.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Value {
    Text(Vec<u16>),
    Chunk(Vec<u8>),
    Real(f64),
    Int(i64),
}

pub(crate) struct Reader<'a> {
    input: Input<'a>,
    binary: bool,
    wide: bool,
    start: usize,
}

impl<'a> Reader<'a> {
    pub(crate) fn new(bytes: &'a [u8], system_code_page: u16) -> Self {
        let binary = bytes.len() >= 18 && &bytes[..18] == b"AutoCAD Binary DXF";
        let start = if binary { 22 } else { 0 };
        let wide = binary && bytes.get(22) == Some(&0) && bytes.get(23) == Some(&0);
        Reader {
            input: Input {
                bytes,
                pos: start,
                encoding: Encoding::CodePage(system_code_page_id(system_code_page)),
                broken: false,
            },
            binary,
            wide,
            start,
        }
    }

    fn rewind(&mut self) {
        self.input.pos = self.start;
    }

    /// The next group, or `None` when the reader cannot read one (the end of the input
    /// among them).
    pub(crate) fn group(&mut self) -> Option<(i32, Value)> {
        if self.binary {
            self.binary_group()
        } else {
            self.text_group()
        }
    }

    fn text_group(&mut self) -> Option<(i32, Value)> {
        let code = loop {
            let line = self.input.line(CODE_LINE, false)?;
            let code = fast_int(&line)?;
            if code != 999 {
                if !decade_is_read(code) {
                    return None;
                }
                break code;
            }
            self.input.line(CODE_LINE, true)?;
        };
        let line = self.input.line(CODE_LINE, true)?;
        let decade = code / 10;
        let value = if is_string_decade(decade) {
            Value::Text(decode_text(&line)?)
        } else {
            match decade {
                1..=5 | 11..=14 | 21..=23 | 46 | 101..=104 => Value::Real(fast_real(&line)?),
                16 => Value::Int(fast_int64(&line)?),
                29 => {
                    let v = fast_int(&line)?;
                    if v != 0 && v != 1 {
                        return None;
                    }
                    Value::Int(i64::from(v))
                }
                _ => Value::Int(i64::from(fast_int(&line)?)),
            }
        };
        Some((code, value))
    }

    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let s = self.input.bytes.get(self.input.pos..self.input.pos + n)?;
        self.input.pos += n;
        Some(s)
    }

    fn binary_group(&mut self) -> Option<(i32, Value)> {
        let code = if self.wide {
            let b = self.take(2)?;
            i32::from(u16::from_le_bytes([b[0], b[1]]))
        } else {
            let c = self.take(1)?[0];
            if c == 255 {
                let b = self.take(2)?;
                i32::from(u16::from_le_bytes([b[0], b[1]]))
            } else {
                i32::from(c)
            }
        };
        if !decade_is_read(code) {
            return None;
        }
        let decade = code / 10;
        let value = if is_string_decade(decade) {
            if code == 1004 || (310..=319).contains(&code) {
                let n = usize::from(*self.take(1)?.first()?);
                if n > 0x7f {
                    return None;
                }
                let end = (self.input.pos + n).min(self.input.bytes.len());
                let data = self.input.bytes[self.input.pos..end].to_vec();
                self.input.pos = end;
                Value::Chunk(data)
            } else {
                let mut units = Vec::new();
                loop {
                    if self.input.at_end() {
                        return None;
                    }
                    let b = self.input.bytes[self.input.pos];
                    let c = if b < 0x80 {
                        self.input.pos += 1;
                        u16::from(b)
                    } else {
                        match self.input.decode_high() {
                            Decoded::Char(c) => c,
                            Decoded::End | Decoded::Broken => return None,
                        }
                    };
                    if c == 0 {
                        break;
                    }
                    units.push(c);
                }
                Value::Text(mif(&units))
            }
        } else {
            match decade {
                1..=5 | 11..=14 | 21..=23 | 46 | 101..=104 => {
                    let b = self.take(8)?;
                    Value::Real(f64::from_le_bytes(b.try_into().ok()?))
                }
                9 | 42 | 44 | 45 => {
                    let b = self.take(4)?;
                    Value::Int(i64::from(i32::from_le_bytes(b.try_into().ok()?)))
                }
                107 if code == 1071 => {
                    let b = self.take(4)?;
                    Value::Int(i64::from(i32::from_le_bytes(b.try_into().ok()?)))
                }
                16 => {
                    let b = self.take(8)?;
                    Value::Int(i64::from_le_bytes(b.try_into().ok()?))
                }
                29 => {
                    let v = *self.take(1)?.first()?;
                    if v > 1 {
                        return None;
                    }
                    Value::Int(i64::from(v))
                }
                _ => {
                    let b = self.take(2)?;
                    Value::Int(i64::from(u16::from_le_bytes([b[0], b[1]])))
                }
            }
        };
        Some((code, value))
    }
}

/// A text string's caret escapes undone, cut at its first zero or line feed, then its `\U+`
/// and `\M+` escapes decoded; `None` for a caret at the end.
fn decode_text(line: &[u16]) -> Option<Vec<u16>> {
    let mut out = Vec::with_capacity(line.len());
    let mut i = 0;
    loop {
        let c = at(line, i);
        if c == 0 || c == NEWLINE {
            break;
        }
        if c == u16::from(b'^') {
            let n = at(line, i + 1);
            if n == 0 || n == NEWLINE {
                return None;
            }
            out.push(if n == u16::from(b' ') {
                u16::from(b'^')
            } else {
                n.wrapping_sub(0x40)
            });
            i += 2;
        } else {
            out.push(c);
            i += 1;
        }
    }
    Some(mif(&out))
}

/// A string cut at its first zero character with its `\U+` and `\M+` escapes decoded.
fn mif(units: &[u16]) -> Vec<u16> {
    let cut = units.iter().position(|&u| u == 0).unwrap_or(units.len());
    let text = String::from_utf16_lossy(&units[..cut]);
    cw_drawing::dxf::convert_from_mif_cif(&text)
        .encode_utf16()
        .collect()
}

/// Why the walk before reading stopped the read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PreHeaderError {
    /// A group could not be read, or a header variable's value had the wrong code.
    Read,
    /// `$ACADVER` names no release the reader knows.
    UnknownRelease,
    /// Handles are on and `$HANDSEED` is zero.
    ZeroHandleSeed,
}

/// What the walk before reading finds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PreHeader {
    pub release: i32,
}

fn upper_ascii(units: &[u16]) -> Vec<u16> {
    units
        .iter()
        .map(|&c| {
            if (u16::from(b'a')..=u16::from(b'z')).contains(&c) {
                c - 0x20
            } else {
                c
            }
        })
        .collect()
}

fn units(s: &str) -> Vec<u16> {
    s.encode_utf16().collect()
}

/// The handle a hexadecimal string gives: leading spaces skipped; more than 16 characters,
/// or any that is not a digit or a hexadecimal letter, give zero.
fn handle(text: &[u16]) -> u64 {
    let s: &[u16] = {
        let skip = text.iter().take_while(|&&c| c == u16::from(b' ')).count();
        &text[skip..]
    };
    if s.len() > 16 {
        return 0;
    }
    let mut out = 0u64;
    for (k, &c) in s.iter().enumerate() {
        let v = if let Some(d) = digit(c) {
            u64::from(d)
        } else if (u16::from(b'A')..=u16::from(b'F')).contains(&c) {
            u64::from(c - 0x37)
        } else if (u16::from(b'a')..=u16::from(b'f')).contains(&c) {
            u64::from(c - 0x57)
        } else {
            return 0;
        };
        out |= v << ((s.len() - 1 - k) * 4);
    }
    out
}

impl Reader<'_> {
    /// The walk before reading: finds the release, the code page and the handle seed, then
    /// rewinds.
    pub(crate) fn pre_header(&mut self) -> Result<PreHeader, PreHeaderError> {
        let system = match self.input.encoding {
            Encoding::CodePage(id) => id,
            Encoding::Utf8 => 30,
        };
        let mut release = UNKNOWN_RELEASE;
        let (mut have_release, mut have_page, mut have_handling, mut have_seed) =
            (false, false, false, false);
        let mut handling = true;
        let mut seed = 0u64;
        let endsec = units("ENDSEC");
        loop {
            if have_release && have_page && have_handling && have_seed {
                if handling && seed == 0 {
                    return Err(PreHeaderError::ZeroHandleSeed);
                }
                break;
            }
            let (code, value) = self.group().ok_or(PreHeaderError::Read)?;
            if code != 0 && code != 9 {
                continue;
            }
            let Value::Text(text) = value else { continue };
            let name = upper_ascii(&text);
            if code == 0 && name == endsec {
                if have_seed && have_handling && handling && seed == 0 {
                    return Err(PreHeaderError::ZeroHandleSeed);
                }
                break;
            }
            let rest = name.get(1..).unwrap_or(&[]);
            if rest == units("ACADVER") {
                have_release = true;
                match self.group() {
                    Some((1, Value::Text(v))) => {
                        let v = String::from_utf16_lossy(&v);
                        release = RELEASES
                            .iter()
                            .find(|(n, _)| *n == v)
                            .map_or(UNKNOWN_RELEASE, |&(_, r)| r);
                    }
                    _ => return Err(PreHeaderError::Read),
                }
                if release == UNKNOWN_RELEASE {
                    return Err(PreHeaderError::UnknownRelease);
                }
                if release > LAST_CODE_PAGE_RELEASE {
                    have_page = true;
                    self.input.encoding = Encoding::Utf8;
                }
            } else if rest == units("ACADMAINTVER") {
                match self.group() {
                    Some((70 | 90, _)) => {}
                    _ => return Err(PreHeaderError::Read),
                }
            } else if rest == units("DWGCODEPAGE") {
                let (code, value) = self.group().ok_or(PreHeaderError::Read)?;
                have_page = true;
                let mut id: u8 = 0;
                let mut found = false;
                if code == 3
                    && let Value::Text(v) = value
                {
                    let lower: Vec<u16> = v
                        .iter()
                        .map(|&c| {
                            if (u16::from(b'A')..=u16::from(b'Z')).contains(&c) {
                                c + 0x20
                            } else {
                                c
                            }
                        })
                        .collect();
                    id = 1;
                    for (k, (n, _)) in CODE_PAGES.iter().enumerate().rev() {
                        let n: Vec<u16> = n.to_ascii_lowercase().encode_utf16().collect();
                        if n.len() >= lower.len() && n[..lower.len()] == lower[..]
                            || lower.is_empty()
                        {
                            id = k as u8;
                            found = true;
                            break;
                        }
                    }
                }
                let readable = CODE_PAGES[usize::from(id)].1 != 0;
                if found && (readable || id == 1) {
                    let chosen = if ((system == 0x16 || (0x18..=0x1a).contains(&system))
                        && id == 0xc)
                        || (system == 0x1b && id == 0x18)
                        || id == 1
                    {
                        system
                    } else {
                        id
                    };
                    // A UTF-8 file keeps reading as UTF-8 whatever page it names.
                    if self.input.encoding != Encoding::Utf8 {
                        self.input.encoding = Encoding::CodePage(chosen);
                    }
                }
            } else if rest == units("HANDLING") {
                have_handling = true;
                match self.group() {
                    Some((70, Value::Int(v))) => handling = v != 0,
                    _ => return Err(PreHeaderError::Read),
                }
            } else if rest == units("HANDSEED") {
                have_seed = true;
                have_handling = true;
                match self.group() {
                    Some((5, Value::Text(v))) => seed = handle(&v),
                    _ => return Err(PreHeaderError::Read),
                }
            }
        }
        if release == 0x11 {
            return Err(PreHeaderError::UnknownRelease);
        }
        if !have_release {
            release = 0x10;
        }
        self.rewind();
        Ok(PreHeader { release })
    }
}

/// A real written back so that parsing it gives the same bits.
fn real_text(v: f64) -> String {
    if v.is_nan() {
        if v.is_sign_negative() {
            "-NaN".into()
        } else {
            "NaN".into()
        }
    } else {
        format!("{v:?}")
    }
}

/// The type the database gives a group code (`-9` to `1099`, the codes the reader takes):
/// 0 no value, 1 real, 2 32-bit, 3 16-bit, 4 8-bit, 5 string, 6 binary chunk, 8 to 11
/// handles, 12 point, 13 64-bit, 19 none (a point's Y and Z codes among them).
fn group_type(code: i32) -> u8 {
    match code {
        -6 | -5 | -3 => 0,
        -4
        | 0..=9
        | 100..=102
        | 105
        | 300..=309
        | 320..=329
        | 410..=419
        | 430..=439
        | 470..=479
        | 999..=1003
        | 1005 => 5,
        -2 | 340..=349 | 390..=399 => 10,
        -1 | 330..=339 => 11,
        10..=17 | 110..=112 | 210..=219 | 1010..=1013 => 12,
        38..=59 | 140..=149 | 460..=469 | 1040..=1042 => 1,
        60..=79 | 170..=179 | 270..=279 | 370..=389 | 400..=409 | 1070 => 3,
        90..=99 | 420..=429 | 440..=459 | 1071 => 2,
        160..=169 => 13,
        280..=299 => 4,
        310..=319 | 1004 => 6,
        350..=359 => 9,
        360..=369 => 8,
        _ => 19,
    }
}

/// Whether a text file's binary chunk is hexadecimal as the filer decodes it: fewer than
/// 65,535 UTF-16 units, each a digit the C library knows (valued as it reads one alone) or
/// a letter `a`-`f` or `A`-`F`. The filer measures the chunk as a C string; the value holds
/// no NUL, being cut at its first when read ([`decode_text`]).
fn hex_chunk(text: &str) -> bool {
    let units = || text.encode_utf16();
    units().count() < 0xffff
        && units().all(|c| {
            cw_drawing::mif::decimal_digit(c).is_some() || matches!(c, 0x41..=0x46 | 0x61..=0x66)
        })
}

/// Checks the groups as the filer that reads objects takes them: a code with no type fails
/// the read, and a point's X group must be followed at once by its Y group (an
/// extended-data point's need not, its Y and Z then being zero); its Z group, if not next,
/// is taken as zero, and a Y or Z group out of place has no type. In a text file a binary
/// chunk must be hexadecimal ([`hex_chunk`]). The header and the thumbnail image are read
/// without the filer, as are the groups that open a section.
fn filer_check(pairs: &[DxfPair], binary: bool) -> Result<(), String> {
    let mut i = 0;
    let mut raw = false;
    while let Some(p) = pairs.get(i) {
        let code = p.code;
        if code == 0 && p.value == "SECTION" {
            raw = pairs
                .get(i + 1)
                .is_some_and(|q| q.value == "HEADER" || q.value == "THUMBNAILIMAGE");
            i += 2;
            continue;
        }
        if raw {
            i += 1;
            continue;
        }
        match group_type(code) {
            12 => {
                if pairs.get(i + 1).map(|q| q.code) == Some(code + 10) {
                    i += 2;
                    if pairs.get(i).map(|q| q.code) == Some(code + 20) {
                        i += 1;
                    }
                    continue;
                }
                if !(1010..=1019).contains(&code) {
                    return Err(format!(
                        "DXF group {}: point group {code} is not followed by its Y group",
                        i + 1
                    ));
                }
            }
            6 if !binary && !hex_chunk(&p.value) => {
                return Err(format!(
                    "DXF group {}: binary chunk {code} is not hexadecimal",
                    i + 1
                ));
            }
            t if t > 13 => {
                return Err(format!(
                    "DXF group {}: group code {code} has no type",
                    i + 1
                ));
            }
            _ => {}
        }
        i += 1;
    }
    Ok(())
}

/// Every group of a DXF file as the reader reads them, up to and including the `EOF` group,
/// with the release the walk before reading found; an error when the reader fails or the
/// filer would (see [`filer_check`]).
pub(crate) fn read_groups(
    bytes: &[u8],
    system_code_page: u16,
) -> Result<(PreHeader, Vec<DxfPair>), String> {
    let mut reader = Reader::new(bytes, system_code_page);
    let pre = reader
        .pre_header()
        .map_err(|e| format!("the DXF header cannot be read ({e:?})"))?;
    let mut out = Vec::new();
    loop {
        let Some((code, value)) = reader.group() else {
            return Err(format!("DXF group {} cannot be read", out.len() + 1));
        };
        let text = match value {
            Value::Text(u) => String::from_utf16_lossy(&u),
            Value::Chunk(b) => b.iter().map(|b| format!("{b:02X}")).collect(),
            Value::Real(v) => real_text(v),
            // A 16-bit group's value reaches the database as a `short`, whatever the
            // reader held (it keeps a binary group's two bytes unsigned and a text group's
            // number whole).
            Value::Int(v) if is_short(code) => (v as i16).to_string(),
            Value::Int(v) => v.to_string(),
        };
        let eof = code == 0 && text == "EOF";
        out.push(DxfPair { code, value: text });
        if eof {
            filer_check(&out, reader.binary)?;
            return Ok((pre, out));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn units(s: &str) -> Vec<u16> {
        s.encode_utf16().collect()
    }

    /// The number routines against what the reference reader's own routines gave for the
    /// same strings (a sample of a million: every thousandth, and some edge cases).
    #[test]
    fn number_routines_match_recorded_results() {
        let mut checked = 0;
        for line in include_str!("dxf_number_vectors.txt").lines() {
            let f: Vec<&str> = line.split(' ').collect();
            let s: Vec<u16> = if f[0] == "-" {
                Vec::new()
            } else {
                (0..f[0].len() / 4)
                    .map(|i| u16::from_str_radix(&f[0][4 * i..4 * i + 4], 16).unwrap())
                    .collect()
            };
            let real =
                |ok: &str, bits: &str| (ok == "1").then(|| u64::from_str_radix(bits, 16).unwrap());
            let int = |ok: &str, v: &str| (ok == "1").then(|| v.parse::<i64>().unwrap());
            assert_eq!(fast_real(&s).map(f64::to_bits), real(f[1], f[2]), "{line}");
            assert_eq!(fast_int(&s).map(i64::from), int(f[3], f[4]), "{line}");
            assert_eq!(
                scan(&s, Conversion::Real).map(|v| v.real().to_bits()),
                real(f[5], f[6]),
                "{line}"
            );
            assert_eq!(
                scan(&s, Conversion::Int).map(|v| i64::from(v.int() as i32)),
                int(f[7], f[8]),
                "{line}"
            );
            assert_eq!(
                scan(&s, Conversion::Int64).map(Scanned::int),
                int(f[9], f[10]),
                "{line}"
            );
            checked += 1;
        }
        assert_eq!(checked, 1015);
    }

    #[test]
    fn a_decimal_is_read_as_the_reader_reads_it() {
        // 123 divided by 10 and then by 100, not the nearest double to 0.123.
        assert_eq!(
            fast_real(&units("0.123")).unwrap().to_bits(),
            0x3fbf_7ced_9168_72b1
        );
        assert!(fast_real(&units("oops")).is_none());
    }

    fn text_file(groups: &[(i32, &[u8])]) -> Vec<u8> {
        let mut out = Vec::new();
        for (code, value) in groups {
            out.extend_from_slice(format!("{code:3}\n").as_bytes());
            out.extend_from_slice(value);
            out.push(b'\n');
        }
        out
    }

    enum B<'a> {
        S(&'a [u8]),
        I16(u16),
        F(f64),
        Bool(u8),
        Chunk(u8, &'a [u8]),
    }

    fn binary_file(groups: &[(u16, B)]) -> Vec<u8> {
        let mut out = b"AutoCAD Binary DXF\r\n\x1a\0".to_vec();
        for (code, value) in groups {
            out.extend_from_slice(&code.to_le_bytes());
            match value {
                B::S(s) => {
                    out.extend_from_slice(s);
                    out.push(0);
                }
                B::I16(v) => out.extend_from_slice(&v.to_le_bytes()),
                B::F(v) => out.extend_from_slice(&v.to_le_bytes()),
                B::Bool(v) => out.push(*v),
                B::Chunk(n, data) => {
                    out.push(*n);
                    out.extend_from_slice(data);
                }
            }
        }
        out
    }

    const NAME: &[u8] = b"\xd2\xe5\xf1\xf2";

    fn layer_file(release: &[u8], page: &[u8], name: &[u8], extra: &[(i32, &[u8])]) -> Vec<u8> {
        let mut g: Vec<(i32, &[u8])> = vec![
            (0, b"SECTION"),
            (2, b"HEADER"),
            (9, b"$ACADVER"),
            (1, release),
            (9, b"$DWGCODEPAGE"),
            (3, page),
            (0, b"ENDSEC"),
            (0, b"SECTION"),
            (2, b"TABLES"),
            (0, b"TABLE"),
            (2, b"LAYER"),
            (0, b"LAYER"),
            (2, name),
            (70, b"0"),
            (62, b"7"),
        ];
        if page.is_empty() {
            g.drain(4..6);
        }
        g.extend_from_slice(extra);
        g.extend_from_slice(&[(0, b"ENDTAB"), (0, b"ENDSEC"), (0, b"EOF")]);
        text_file(&g)
    }

    fn value_of(pairs: &[DxfPair], code: i32, after: &str) -> String {
        // The object of that type: its own groups, after its group 0.
        let from = pairs
            .iter()
            .position(|p| p.code == 0 && p.value == after)
            .unwrap();
        pairs[from + 1..]
            .iter()
            .find(|p| p.code == code)
            .unwrap()
            .value
            .clone()
    }

    #[test]
    fn a_declared_code_page_decodes_strings() {
        let (_, p) = read_groups(&layer_file(b"AC1015", b"ANSI_1251", NAME, &[]), 1252).unwrap();
        assert_eq!(value_of(&p, 2, "LAYER"), "\u{422}\u{435}\u{441}\u{442}");
        // Without a declaration the system code page decodes them.
        let (_, p) = read_groups(&layer_file(b"AC1015", b"", NAME, &[]), 1252).unwrap();
        assert_eq!(value_of(&p, 2, "LAYER"), "\u{d2}\u{e5}\u{f1}\u{f2}");
        // A UTF-8 release keeps UTF-8 whatever page it names.
        let (_, p) = read_groups(
            &layer_file(b"AC1021", b"ANSI_1251", "Тест".as_bytes(), &[]),
            1252,
        )
        .unwrap();
        assert_eq!(value_of(&p, 2, "LAYER"), "Тест");
        // The binary form decodes the same way.
        let bin = binary_file(&[
            (0, B::S(b"SECTION")),
            (2, B::S(b"HEADER")),
            (9, B::S(b"$ACADVER")),
            (1, B::S(b"AC1015")),
            (9, B::S(b"$DWGCODEPAGE")),
            (3, B::S(b"ANSI_1251")),
            (0, B::S(b"ENDSEC")),
            (0, B::S(b"SECTION")),
            (2, B::S(b"TABLES")),
            (0, B::S(b"TABLE")),
            (2, B::S(b"LAYER")),
            (0, B::S(b"LAYER")),
            (2, B::S(NAME)),
            (0, B::S(b"ENDTAB")),
            (0, B::S(b"ENDSEC")),
            (0, B::S(b"EOF")),
        ]);
        let (_, p) = read_groups(&bin, 1252).unwrap();
        assert_eq!(value_of(&p, 2, "LAYER"), "\u{422}\u{435}\u{441}\u{442}");
    }

    #[test]
    fn group_width_comes_from_the_first_group() {
        // Two-byte groups with the release named past the first kilobyte.
        let pad = vec![b'x'; 1100];
        let bin = binary_file(&[
            (0, B::S(b"SECTION")),
            (2, B::S(b"HEADER")),
            (9, B::S(b"$PROJECTNAME")),
            (1, B::S(&pad)),
            (9, B::S(b"$ACADVER")),
            (1, B::S(b"AC1015")),
            (0, B::S(b"ENDSEC")),
            (0, B::S(b"EOF")),
        ]);
        let (_, p) = read_groups(&bin, 1252).unwrap();
        assert_eq!(p[0].value, "SECTION");
        assert_eq!(p.len(), 8);
    }

    #[test]
    fn values_out_of_range_fail_the_read() {
        let ok = layer_file(b"AC1015", b"ANSI_1252", b"L", &[(290, b"1")]);
        assert!(read_groups(&ok, 1252).is_ok());
        let bad = layer_file(b"AC1015", b"ANSI_1252", b"L", &[(290, b"2")]);
        assert!(read_groups(&bad, 1252).is_err());
        let header: Vec<(u16, B)> = vec![
            (0, B::S(b"SECTION")),
            (2, B::S(b"HEADER")),
            (9, B::S(b"$ACADVER")),
            (1, B::S(b"AC1015")),
            (0, B::S(b"ENDSEC")),
            (0, B::S(b"SECTION")),
            (2, B::S(b"OBJECTS")),
        ];
        let with = |extra: Vec<(u16, B<'static>)>| {
            let mut g: Vec<(u16, B)> = header
                .iter()
                .map(|(c, v)| {
                    (
                        *c,
                        match v {
                            B::S(s) => B::S(s),
                            _ => unreachable!(),
                        },
                    )
                })
                .collect();
            g.extend(extra);
            g.extend([(0, B::S(b"ENDSEC")), (0, B::S(b"EOF"))]);
            read_groups(&binary_file(&g), 1252)
        };
        assert!(with(vec![(290, B::Bool(1))]).is_ok());
        assert!(with(vec![(290, B::Bool(2))]).is_err());
        static CHUNK: [u8; 128] = [7; 128];
        assert!(with(vec![(310, B::Chunk(127, &CHUNK[..127]))]).is_ok());
        assert!(with(vec![(310, B::Chunk(128, &CHUNK))]).is_err());
        // A 16-bit group reaches the database as a signed 16-bit value.
        let (_, p) = with(vec![(62, B::I16(0xfff9)), (40, B::F(0.5))]).unwrap();
        assert_eq!(p.iter().find(|g| g.code == 62).unwrap().value, "-7");
        let (_, p) = read_groups(
            &layer_file(b"AC1015", b"ANSI_1252", b"L", &[(370, b"65529")]),
            1252,
        )
        .unwrap();
        assert_eq!(value_of(&p, 370, "LAYER"), "-7");
    }

    #[test]
    fn a_caret_zero_ends_a_string() {
        let (_, p) = read_groups(&layer_file(b"AC1015", b"ANSI_1252", b"A^@B", &[]), 1252).unwrap();
        assert_eq!(value_of(&p, 2, "LAYER"), "A");
    }

    #[test]
    fn point_groups_are_checked_as_objects_are_read() {
        let read = |extra: &[(i32, &[u8])]| {
            read_groups(&layer_file(b"AC1015", b"ANSI_1252", b"L", extra), 1252)
        };
        assert!(read(&[(10, b"1"), (20, b"2"), (30, b"3")]).is_ok());
        // Z may be left out.
        assert!(read(&[(10, b"1"), (20, b"2")]).is_ok());
        // Y may not, nor may a Y or Z group stand alone.
        assert!(read(&[(10, b"1"), (30, b"3")]).is_err());
        assert!(read(&[(20, b"2")]).is_err());
        assert!(read(&[(10, b"1"), (20, b"2"), (70, b"0"), (30, b"3")]).is_err());
        // An extended-data point needs no Y.
        assert!(read(&[(1001, b"APP"), (1010, b"1"), (1070, b"3")]).is_ok());
        // A code with no type fails, in an object; the header is read without that check.
        assert!(read(&[(1050, b"1")]).is_err());
        let mut header = layer_file(b"AC1015", b"ANSI_1252", b"L", &[]);
        let at = header.windows(6).position(|w| w == b"ENDSEC").unwrap() - 4;
        header.splice(at..at, b" 20\n5\n".iter().copied());
        assert!(read_groups(&header, 1252).is_ok());
    }

    /// In a text file the filer decodes a binary chunk's hexadecimal and fails on anything
    /// else; a digit of another script is a digit to it.
    #[test]
    fn binary_chunks_in_text_must_be_hexadecimal() {
        let read = |release: &[u8], chunk: &[u8]| {
            read_groups(
                &layer_file(release, b"ANSI_1252", b"L", &[(310, chunk)]),
                1252,
            )
        };
        assert!(read(b"AC1015", b"AB").is_ok());
        assert!(read(b"AC1015", b"0f9Ac").is_ok());
        assert!(read(b"AC1015", b"").is_ok());
        assert!(read(b"AC1015", b"AG").is_err());
        assert!(read(b"AC1015", b"A B").is_err());
        // ARABIC-INDIC DIGIT ONE, in a UTF-8 file.
        assert!(read(b"AC1021", "A\u{661}".as_bytes()).is_ok());
        // The length limit, in UTF-16 units.
        assert!(read(b"AC1015", &[b'A'; 0xfffe]).is_ok());
        assert!(read(b"AC1015", &[b'A'; 0xffff]).is_err());
        assert!(read(b"AC1021", "\u{661}".repeat(0xffff).as_bytes()).is_err());
        // A value ends at its first NUL, so nothing after one is looked at.
        assert!(read(b"AC1015", b"AB\0G").is_ok());
        let mut long = vec![b'A'; 0xfffe];
        long.extend_from_slice(b"\0AAAA");
        assert!(read(b"AC1015", &long).is_ok());
    }
}
