//! Typed reads: values read as the kernel reads a field of a known type.
//!
//! A [`Tokenizer`] reads whatever token comes next. Where the kernel expects a value of a
//! given type it reads differently, and [`TypedReader`] does the same:
//!
//! * a read accepts only certain tags, and some accept more than the type's own (an integer
//!   may be written with a string tag, a logical with an integer tag); any other tag fails
//!   with the read's own error kind;
//! * an embedded text block (tag 0x12) that is empty or holds only whitespace is skipped
//!   before any typed value; a block with text in it supplies the typed values that follow,
//!   parsed from its text, until only whitespace is left. Binary tokens are read again from
//!   the first typed read after that.

use crate::error::{ErrorKind, Result, SabError};
use crate::read::Tokenizer;
use crate::token::{MAX_WIDE_LEN, Str, StrForm, tag};

/// The longest joined type name the kernel reads is one byte shorter than this.
pub const TYPE_NAME_LIMIT: usize = 255;

/// A unit vector read whose squared length is below this is the zero vector.
pub const UNIT_VECTOR_MIN_SQUARED: f64 = 1e-20;

/// A transform as a typed read returns it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transform {
    /// The rotation part, by rows.
    pub matrix: [[f64; 3]; 3],
    /// The translation.
    pub translation: [f64; 3],
    /// The scale factor.
    pub scale: f64,
    /// Whether the transform rotates.
    pub rotate: bool,
    /// Whether the transform reflects.
    pub reflect: bool,
    /// Whether the transform shears.
    pub shear: bool,
}

/// The value [`TypedReader::enumeration_in`] gives for a word that names no value of the
/// field: the end marker of the kernel's enumeration tables.
pub const UNDEFINED_ENUM: i64 = -9999;

/// The C whitespace set the kernel skips in text: space, tab, line feed, vertical tab, form
/// feed and carriage return.
pub(crate) const fn is_space(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\n' | 0x0B | 0x0C | b'\r')
}

/// The text block a typed read is parsing from. The kernel ends the block's bytes with a zero
/// byte; a zero byte (that one or one inside the block) ends a number or word being parsed.
#[derive(Debug, Clone, Copy)]
struct Text<'a> {
    block: &'a [u8],
    /// Offset of the block's first byte in the stream.
    offset: usize,
    pos: usize,
}

impl<'a> Text<'a> {
    /// The byte at the cursor, or the appended zero at (and past) the end.
    fn at(&self) -> u8 {
        self.block.get(self.pos).copied().unwrap_or(0)
    }

    fn skip_space(&mut self) {
        while is_space(self.at()) {
            self.pos += 1;
        }
    }

    /// Whether the block is used up: after skipping whitespace, the cursor is at or past the
    /// zero byte appended after the block. A zero byte inside the block does not end it: the
    /// reads that follow meet it as they meet any other byte.
    fn is_blank(&mut self) -> bool {
        self.skip_space();
        self.pos >= self.block.len()
    }

    /// Stream offset of the cursor (the appended zero lies one past the block).
    fn offset(&self) -> usize {
        self.offset + self.pos.min(self.block.len())
    }

    fn error(&self, kind: ErrorKind) -> SabError {
        SabError::new(kind, self.offset())
    }

    /// Skips the rest of the word the cursor is in, then the whitespace after it.
    fn skip_word(&mut self) {
        while !matches!(self.at(), 0) && !is_space(self.at()) {
            self.pos += 1;
        }
        self.skip_space();
    }

    /// Parses a decimal integer as the C runtime's 64-bit conversion does (optional sign,
    /// clamped to the 64-bit range), then skips the rest of its word.
    fn long(&mut self, missing: ErrorKind) -> Result<i64> {
        self.skip_space();
        if self.at() == 0 {
            return Err(self.error(ErrorKind::UnexpectedEof));
        }
        let start = self.pos;
        let negative = match self.at() {
            b'-' => {
                self.pos += 1;
                true
            }
            b'+' => {
                self.pos += 1;
                false
            }
            _ => false,
        };
        let digits = self.pos;
        let mut value: i64 = 0;
        let mut clamped = false;
        while self.at().is_ascii_digit() {
            let d = i64::from(self.at() - b'0');
            if !clamped {
                match value.checked_mul(10).and_then(|v| {
                    if negative {
                        v.checked_sub(d)
                    } else {
                        v.checked_add(d)
                    }
                }) {
                    Some(v) => value = v,
                    None => {
                        clamped = true;
                        value = if negative { i64::MIN } else { i64::MAX };
                    }
                }
            }
            self.pos += 1;
        }
        if self.pos == digits {
            self.pos = start;
            return Err(self.error(missing));
        }
        self.skip_word();
        Ok(value)
    }

    /// Parses a double as the C runtime's conversion does, then skips the rest of its word.
    fn double(&mut self) -> Result<f64> {
        self.skip_space();
        if self.at() == 0 {
            return Err(self.error(ErrorKind::UnexpectedEof));
        }
        let rest = &self.block[self.pos..];
        let Some((value, len)) = parse_c_double(rest) else {
            return Err(self.error(ErrorKind::MissingReal));
        };
        self.pos += len;
        self.skip_word();
        Ok(value)
    }
}

/// The longest prefix of `s` the C runtime's double conversion accepts, with its value and
/// length: an optional sign, then a decimal number with optional fraction and exponent, a
/// hexadecimal one (`0x1.8p1`), `inf`, `infinity` or `nan` with an optional `(...)` (letters
/// case-insensitive). A zero byte ends the text.
fn parse_c_double(s: &[u8]) -> Option<(f64, usize)> {
    let end = s.iter().position(|&b| b == 0).unwrap_or(s.len());
    let s = &s[..end];
    let mut i = 0;
    let negative = match s.first() {
        Some(b'-') => {
            i = 1;
            true
        }
        Some(b'+') => {
            i = 1;
            false
        }
        _ => false,
    };
    let sign = |v: f64| if negative { -v } else { v };
    let rest = &s[i..];
    let starts =
        |word: &[u8]| rest.len() >= word.len() && rest[..word.len()].eq_ignore_ascii_case(word);
    if starts(b"infinity") {
        return Some((sign(f64::INFINITY), i + 8));
    }
    if starts(b"inf") {
        return Some((sign(f64::INFINITY), i + 3));
    }
    if starts(b"nan") {
        let mut n = i + 3;
        if s.get(n) == Some(&b'(') {
            let inner = s[n + 1..]
                .iter()
                .take_while(|b| b.is_ascii_alphanumeric() || **b == b'_')
                .count();
            if s.get(n + 1 + inner) == Some(&b')') {
                n += inner + 2;
            }
        }
        return Some((f64::NAN, n));
    }
    if (starts(b"0x"))
        && let Some((v, n)) = parse_hex(&rest[2..])
    {
        return Some((sign(v), i + 2 + n));
    }
    // Decimal: digits, optional point and digits (at least one digit in all), optional
    // exponent with at least one digit.
    let int_digits = rest.iter().take_while(|b| b.is_ascii_digit()).count();
    let mut n = int_digits;
    let mut frac_digits = 0;
    if rest.get(n) == Some(&b'.') {
        frac_digits = rest[n + 1..]
            .iter()
            .take_while(|b| b.is_ascii_digit())
            .count();
        if int_digits + frac_digits > 0 {
            n += 1 + frac_digits;
        }
    }
    if int_digits + frac_digits == 0 {
        // "0x" with no hexadecimal digits converts its "0".
        return None;
    }
    if matches!(rest.get(n), Some(b'e' | b'E')) {
        let mut e = n + 1;
        if matches!(rest.get(e), Some(b'+' | b'-')) {
            e += 1;
        }
        let exp_digits = rest[e.min(rest.len())..]
            .iter()
            .take_while(|b| b.is_ascii_digit())
            .count();
        if exp_digits > 0 {
            n = e + exp_digits;
        }
    }
    // The prefix is a valid Rust float literal apart from a bare trailing point, which Rust
    // also accepts.
    let text = std::str::from_utf8(&rest[..n]).ok()?;
    let v: f64 = text.parse().ok()?;
    Some((sign(v), i + n))
}

/// A hexadecimal float after its `0x`: hex digits with an optional point (at least one digit),
/// then an optional binary exponent `p[+-]digits`. Rounds to nearest, ties to even.
fn parse_hex(s: &[u8]) -> Option<(f64, usize)> {
    let hex = |b: u8| (b as char).to_digit(16);
    let mut i = 0;
    // Up to 60 significant bits are kept exactly; later non-zero digits set `sticky`.
    let mut mant: u64 = 0;
    let mut exp: i64 = 0;
    let mut sticky = false;
    let mut digits = 0;
    let mut seen_point = false;
    loop {
        match s.get(i) {
            Some(b'.') if !seen_point => seen_point = true,
            Some(&b) if hex(b).is_some() => {
                let d = u64::from(hex(b).unwrap_or(0));
                digits += 1;
                if mant >> 56 == 0 {
                    mant = (mant << 4) | d;
                    if seen_point {
                        exp -= 4;
                    }
                } else {
                    sticky |= d != 0;
                    if !seen_point {
                        exp += 4;
                    }
                }
            }
            _ => break,
        }
        i += 1;
    }
    if digits == 0 {
        return None;
    }
    if matches!(s.get(i), Some(b'p' | b'P')) {
        let mut e = i + 1;
        let negative = match s.get(e) {
            Some(b'-') => {
                e += 1;
                true
            }
            Some(b'+') => {
                e += 1;
                false
            }
            _ => false,
        };
        let n = s[e.min(s.len())..]
            .iter()
            .take_while(|b| b.is_ascii_digit())
            .count();
        if n > 0 {
            let mut v: i64 = 0;
            for &b in &s[e..e + n] {
                v = (v * 10 + i64::from(b - b'0')).min(1 << 40);
            }
            exp += if negative { -v } else { v };
            i = e + n;
        }
    }
    Some((compose(mant, exp, sticky), i))
}

/// `mant × 2^exp` (plus a sticky fraction below `mant`'s last bit) rounded to the nearest
/// double, ties to even.
fn compose(mant: u64, exp: i64, sticky: bool) -> f64 {
    if mant == 0 {
        return 0.0;
    }
    // Normalise so bit 63 is set.
    let shift = mant.leading_zeros();
    let m = mant << shift;
    let e = exp - i64::from(shift) + 63; // value = 1.xxx × 2^e
    if e > 1023 {
        return f64::INFINITY;
    }
    // Bits kept: 53 for normal numbers, fewer below 2^-1022.
    let keep: i64 = if e >= -1022 { 53 } else { 53 - (-1022 - e) };
    if keep < 0 {
        return 0.0;
    }
    let drop = 64 - keep; // 11 or more
    let (kept, half, rest_nonzero) = if drop >= 64 {
        (0u64, m >> 63 == 1 && keep == 0, (m << 1) != 0 || sticky)
    } else {
        let kept = m >> drop;
        let half = (m >> (drop - 1)) & 1 == 1;
        let rest = m & ((1u64 << (drop - 1)) - 1) != 0 || sticky;
        (kept, half, rest)
    };
    let round_up = half && (rest_nonzero || kept & 1 == 1);
    let mut kept = kept + u64::from(round_up);
    let mut e = e;
    if e >= -1022 {
        if kept >> 53 == 1 {
            kept >>= 1;
            e += 1;
            if e > 1023 {
                return f64::INFINITY;
            }
        }
        let bits = (((e + 1023) as u64) << 52) | (kept & ((1u64 << 52) - 1));
        f64::from_bits(bits)
    } else {
        // Subnormal (or rounded up into the smallest normal): the kept bits are the fraction.
        f64::from_bits(kept)
    }
}

/// Reads typed values from a stream as the kernel reads the fields of a known type.
#[derive(Debug, Clone)]
pub struct TypedReader<'a> {
    t: Tokenizer<'a>,
    text: Option<Text<'a>>,
}

/// Where the next typed value comes from.
enum Source {
    /// Text of the active text block.
    Text,
    /// A binary token with this tag, which has been consumed; the error offset is the tag's.
    Binary(u8, usize),
}

impl<'a> TypedReader<'a> {
    /// A reader that continues from `t`'s position.
    pub const fn new(t: Tokenizer<'a>) -> Self {
        Self { t, text: None }
    }

    /// The tokenizer at the reader's binary position (after the active text block, if any).
    pub const fn tokenizer(&self) -> &Tokenizer<'a> {
        &self.t
    }

    /// The tokenizer, to read raw tokens; the active text block stays active.
    pub const fn tokenizer_mut(&mut self) -> &mut Tokenizer<'a> {
        &mut self.t
    }

    /// Byte offset of the next binary token.
    pub const fn offset(&self) -> usize {
        self.t.offset()
    }

    /// Whether an active text block still holds text other than whitespace.
    pub fn has_pending_text(&self) -> bool {
        self.text.is_some_and(|mut t| !t.is_blank())
    }

    /// Drops the active text block when only whitespace is left in it; returns whether text
    /// is still pending.
    fn settle_text(&mut self) -> bool {
        if self.text.as_mut().is_some_and(|text| !text.is_blank()) {
            return true;
        }
        self.text = None;
        false
    }

    /// Opens the text block whose tag has just been consumed (tag at `at`).
    fn open_block(&mut self, at: usize) -> Result<()> {
        let len = self.t.text_len().map_err(|e| self.fix_eof(e, at))?;
        let offset = self.t.offset();
        let block = self
            .t
            .take_bytes(len)
            .map_err(|e| SabError::new(e.kind, at))?;
        self.text = Some(Text {
            block,
            offset,
            pos: 0,
        });
        Ok(())
    }

    fn fix_eof(&self, e: SabError, at: usize) -> SabError {
        if e.kind == ErrorKind::UnexpectedEof {
            SabError::new(e.kind, at)
        } else {
            e
        }
    }

    /// Finds the next typed value: text left in the active block, or the next binary tag
    /// (consumed) after any text blocks that hold only whitespace.
    fn source(&mut self) -> Result<Source> {
        loop {
            if self.settle_text() {
                return Ok(Source::Text);
            }
            let at = self.t.offset();
            let Some(tag) = self.t.peek_tag() else {
                return Err(SabError::new(ErrorKind::UnexpectedEof, at));
            };
            self.t.advance(1);
            if tag == tag::TEXT {
                self.open_block(at)?;
                continue;
            }
            return Ok(Source::Binary(tag, at));
        }
    }

    /// Fails as a type name read does when an active text block still holds text (a name
    /// cannot come from text); drops a block that holds only whitespace.
    pub(crate) fn refuse_pending_text(&mut self) -> Result<()> {
        if self.settle_text() {
            return Err(self.text_mut().error(ErrorKind::MissingTypeName));
        }
        Ok(())
    }

    fn text_mut(&mut self) -> &mut Text<'a> {
        // Only called after `source` returned `Source::Text`.
        self.text.as_mut().expect("an active text block")
    }

    /// A signed integer of the stream's width after its tag (8-byte values must fit 32 bits).
    fn width_int(&mut self, at: usize) -> Result<i64> {
        self.t.raw_int().map_err(|e| self.fix_eof(e, at))
    }

    /// An integer: tag 0x04 or 0x09 (a value of the stream's width), 0x07 (one unsigned byte)
    /// or 0x08 (a signed 2-byte value) — the string tags carry only what would be a string's
    /// length, and no string bytes follow. From text: a decimal integer, its low 32 bits.
    ///
    /// # Errors
    /// [`ErrorKind::MissingInteger`] for any other tag or text that does not start with a
    /// number; [`ErrorKind::UnexpectedEof`]; [`ErrorKind::IntegerOutOfRange`] for an 8-byte
    /// value outside the 32-bit range.
    pub fn integer(&mut self) -> Result<i32> {
        match self.source()? {
            // The C runtime's conversion to a 32-bit integer keeps the low 32 bits.
            Source::Text => Ok(self.text_mut().long(ErrorKind::MissingInteger)? as i32),
            Source::Binary(tag::INT | tag::STR_LONG, at) => Ok(self.width_int(at)? as i32),
            Source::Binary(tag::STR_SHORT, at) => Ok(i32::from(
                self.t.take_u8().map_err(|e| self.fix_eof(e, at))?,
            )),
            Source::Binary(tag::STR_MEDIUM, at) => Ok(i32::from(
                self.t.take_i16().map_err(|e| self.fix_eof(e, at))?,
            )),
            Source::Binary(_, at) => Err(SabError::new(ErrorKind::MissingInteger, at)),
        }
    }

    /// A pointer: tag 0x0C only, a value of the stream's width. It cannot come from text.
    ///
    /// # Errors
    /// [`ErrorKind::MissingInteger`] for any other tag or for text;
    /// [`ErrorKind::UnexpectedEof`]; [`ErrorKind::IntegerOutOfRange`].
    pub fn pointer(&mut self) -> Result<i64> {
        match self.source()? {
            Source::Text => Err(self.text_mut().error(ErrorKind::MissingInteger)),
            Source::Binary(tag::POINTER, at) => self.width_int(at),
            Source::Binary(_, at) => Err(SabError::new(ErrorKind::MissingInteger, at)),
        }
    }

    /// A logical: tag 0x0A (true), 0x0B (false) or 0x04 (true when not zero). From text: an
    /// integer when the text starts with a digit or `-` (true when not zero), otherwise a
    /// word that must begin `false_word` or `true_word` (case as written); an empty word, at a
    /// zero byte inside the block, is false.
    ///
    /// # Errors
    /// [`ErrorKind::MissingLogical`] for any other tag or word; [`ErrorKind::MissingInteger`]
    /// for a `-` without digits;
    /// [`ErrorKind::IdentifierTooLong`] for a word of 50 bytes or more;
    /// [`ErrorKind::UnexpectedEof`]; [`ErrorKind::IntegerOutOfRange`].
    pub fn logical_with(&mut self, false_word: &[u8], true_word: &[u8]) -> Result<bool> {
        match self.source()? {
            Source::Text => {
                let text = self.text_mut();
                if text.at().is_ascii_digit() || text.at() == b'-' {
                    // Read as an integer: a `-` without digits fails as an integer read does.
                    return Ok(text.long(ErrorKind::MissingInteger)? as i32 != 0);
                }
                let start = text.pos;
                while text.at() != 0 && !is_space(text.at()) {
                    text.pos += 1;
                }
                let word = &text.block[start..text.pos];
                if word.len() >= 50 {
                    text.pos = start;
                    return Err(text.error(ErrorKind::IdentifierTooLong));
                }
                // The word must begin one of the two words; the empty word (at a zero byte
                // inside the block) begins the false word, and the zero byte is consumed.
                let prefix = |kw: &[u8]| kw.starts_with(word);
                let value = if prefix(false_word) {
                    false
                } else if prefix(true_word) {
                    true
                } else {
                    text.pos = start;
                    return Err(text.error(ErrorKind::MissingLogical));
                };
                if word.is_empty() {
                    text.pos += 1;
                }
                text.skip_space();
                Ok(value)
            }
            Source::Binary(tag::TRUE, _) => Ok(true),
            Source::Binary(tag::FALSE, _) => Ok(false),
            Source::Binary(tag::INT, at) => Ok(self.width_int(at)? != 0),
            Source::Binary(_, at) => Err(SabError::new(ErrorKind::MissingLogical, at)),
        }
    }

    /// A logical with the kernel's default words, `F` and `T` ([`TypedReader::logical_with`]).
    ///
    /// # Errors
    /// As [`TypedReader::logical_with`].
    pub fn logical(&mut self) -> Result<bool> {
        self.logical_with(b"F", b"T")
    }

    /// An enumeration value: tag 0x04 or 0x15, a value of the stream's width. From text: a
    /// decimal integer. Whether the value is defined is the caller's check.
    ///
    /// # Errors
    /// [`ErrorKind::MissingEnum`] for any other tag or text that is not a number;
    /// [`ErrorKind::UnexpectedEof`]; [`ErrorKind::IntegerOutOfRange`].
    pub fn enumeration(&mut self) -> Result<i64> {
        match self.source()? {
            Source::Text => Ok(i64::from(
                self.text_mut().long(ErrorKind::MissingEnum)? as i32
            )),
            Source::Binary(tag::INT | tag::ENUM, at) => self.width_int(at),
            Source::Binary(_, at) => Err(SabError::new(ErrorKind::MissingEnum, at)),
        }
    }

    /// An enumeration value of the field whose names and values are `table`: tag 0x04 or
    /// 0x15, a value of the stream's width. From text, a value starting with a digit or `-`
    /// is a decimal integer; any other is a word, ended (and consumed) by whitespace or a zero
    /// byte, looked up by exact name, the first match winning. A name not in the table gives
    /// [`UNDEFINED_ENUM`]. Whether the value is defined is the caller's check.
    ///
    /// # Errors
    /// [`ErrorKind::MissingEnum`] for any other tag; [`ErrorKind::MissingInteger`] for a `-`
    /// without digits; [`ErrorKind::IdentifierTooLong`] for a word of 50 bytes or more;
    /// [`ErrorKind::UnexpectedEof`]; [`ErrorKind::IntegerOutOfRange`].
    pub fn enumeration_in(&mut self, table: &[(&str, i64)]) -> Result<i64> {
        match self.source()? {
            Source::Text => {
                let text = self.text_mut();
                if text.at().is_ascii_digit() || text.at() == b'-' {
                    return Ok(i64::from(text.long(ErrorKind::MissingInteger)? as i32));
                }
                let start = text.pos;
                while text.at() != 0 && !is_space(text.at()) {
                    text.pos += 1;
                }
                let word = &text.block[start..text.pos];
                if word.len() >= 50 {
                    text.pos = start;
                    return Err(text.error(ErrorKind::IdentifierTooLong));
                }
                // The byte that ends the word is consumed.
                text.pos += 1;
                Ok(table
                    .iter()
                    .find(|(name, _)| name.as_bytes() == word)
                    .map_or(UNDEFINED_ENUM, |&(_, v)| v))
            }
            Source::Binary(tag::INT | tag::ENUM, at) => self.width_int(at),
            Source::Binary(_, at) => Err(SabError::new(ErrorKind::MissingEnum, at)),
        }
    }

    /// A double: tag 0x06 only. From text: the C runtime's conversion. A non-finite value is a
    /// problem: kept when the restore carries on.
    ///
    /// # Errors
    /// [`ErrorKind::MissingReal`] for any other tag or text that is not a number;
    /// [`ErrorKind::Inconsistent`] for a non-finite value when problems stop the restore;
    /// [`ErrorKind::UnexpectedEof`].
    pub fn double(&mut self) -> Result<f64> {
        let (v, at) = match self.source()? {
            Source::Text => {
                let text = self.text_mut();
                let at = text.offset();
                (text.double()?, at)
            }
            Source::Binary(tag::DOUBLE, at) => {
                (self.t.take_f64().map_err(|e| self.fix_eof(e, at))?, at)
            }
            Source::Binary(_, at) => return Err(SabError::new(ErrorKind::MissingReal, at)),
        };
        self.finite(v, at)
    }

    /// A floating value read as a field must be finite: a non-finite one is a problem, an
    /// error when problems stop the restore and kept as read when it carries on.
    fn finite(&mut self, v: f64, at: usize) -> Result<f64> {
        if !v.is_finite() {
            self.t.problem(true, "non-finite number", at)?;
        }
        Ok(v)
    }

    /// Reports a problem the restore can carry on from (see [`Tokenizer::problem_found`]):
    /// an [`ErrorKind::Inconsistent`] error when problems stop the restore.
    pub(crate) fn problem(
        &mut self,
        recoverable: bool,
        what: &'static str,
        at: usize,
    ) -> Result<()> {
        self.t.problem(recoverable, what, at)
    }

    /// `N` doubles: tag `want` then `N` doubles, or `N` doubles parsed from the same text
    /// block (text and binary are never mixed in one value). Each is checked as
    /// [`TypedReader::double`] checks one.
    fn doubles<const N: usize>(&mut self, want: u8) -> Result<[f64; N]> {
        let mut v = [0.0; N];
        let at = match self.source()? {
            Source::Text => {
                let text = self.text_mut();
                let at = text.offset();
                for c in &mut v {
                    *c = text.double()?;
                }
                at
            }
            Source::Binary(t, at) if t == want => {
                for c in &mut v {
                    *c = self.t.take_f64().map_err(|e| self.fix_eof(e, at))?;
                }
                at
            }
            Source::Binary(_, at) => return Err(SabError::new(ErrorKind::MissingReal, at)),
        };
        for c in v {
            self.finite(c, at)?;
        }
        Ok(v)
    }

    /// A position: tag 0x13 and three doubles, or three numbers from text.
    ///
    /// # Errors
    /// As [`TypedReader::double`], for the tag and for each coordinate.
    pub fn position(&mut self) -> Result<[f64; 3]> {
        self.doubles(tag::POSITION)
    }

    /// A vector: tag 0x14 and three doubles, or three numbers from text.
    ///
    /// # Errors
    /// As [`TypedReader::double`], for the tag and for each component.
    pub fn vector(&mut self) -> Result<[f64; 3]> {
        self.doubles(tag::VECTOR)
    }

    /// A parameter-space position: tag 0x16 and two doubles, or two numbers from text.
    ///
    /// # Errors
    /// As [`TypedReader::double`], for the tag and for each coordinate.
    pub fn param_position(&mut self) -> Result<[f64; 2]> {
        self.doubles(tag::PARAM_POSITION)
    }

    /// A unit vector: read as a [`TypedReader::vector`], then scaled to unit length when the
    /// sum of the squared components (added in order) is at least [`UNIT_VECTOR_MIN_SQUARED`];
    /// otherwise (a NaN sum too) it is the zero vector. An infinite component (kept when the
    /// restore carries on) makes the finite ones zero and the infinite ones NaN.
    ///
    /// # Errors
    /// As [`TypedReader::vector`].
    pub fn unit_vector(&mut self) -> Result<[f64; 3]> {
        let [x, y, z] = self.vector()?;
        let s = x * x + y * y + z * z;
        if s >= UNIT_VECTOR_MIN_SQUARED {
            let l = s.sqrt();
            Ok([x / l, y / l, z / l])
        } else {
            Ok([0.0; 3])
        }
    }

    /// A matrix: three [`TypedReader::vector`]s, its rows.
    ///
    /// # Errors
    /// As [`TypedReader::vector`].
    pub fn matrix(&mut self) -> Result<[[f64; 3]; 3]> {
        Ok([self.vector()?, self.vector()?, self.vector()?])
    }

    /// A transform: a [`TypedReader::matrix`], a translation [`TypedReader::vector`], a scale
    /// [`TypedReader::double`], then three logicals with the words `no_rotate`/`rotate`,
    /// `no_reflect`/`reflect` and `no_shear`/`shear`.
    ///
    /// # Errors
    /// As the reads it is made of.
    pub fn transform(&mut self) -> Result<Transform> {
        Ok(Transform {
            matrix: self.matrix()?,
            translation: self.vector()?,
            scale: self.double()?,
            rotate: self.logical_with(b"no_rotate", b"rotate")?,
            reflect: self.logical_with(b"no_reflect", b"reflect")?,
            shear: self.logical_with(b"no_shear", b"shear")?,
        })
    }

    /// A single-precision value: tag 0x05 and four bytes, or a number from text rounded to
    /// single precision. Not checked for finiteness.
    ///
    /// # Errors
    /// [`ErrorKind::MissingReal`] for any other tag or text that is not a number;
    /// [`ErrorKind::UnexpectedEof`].
    pub fn float(&mut self) -> Result<f32> {
        match self.source()? {
            Source::Text => Ok(self.text_mut().double()? as f32),
            Source::Binary(tag::FLOAT, at) => self.t.take_f32().map_err(|e| self.fix_eof(e, at)),
            Source::Binary(_, at) => Err(SabError::new(ErrorKind::MissingReal, at)),
        }
    }

    /// A 64-bit integer: tag 0x17 and eight bytes, or tag 0x04 and a value of the stream's
    /// width (which must fit 32 bits on an 8-byte stream). From text: a decimal integer,
    /// clamped to the 64-bit range.
    ///
    /// # Errors
    /// [`ErrorKind::MissingInt64`] for any other tag or text that does not start with a
    /// number; [`ErrorKind::UnexpectedEof`]; [`ErrorKind::IntegerOutOfRange`].
    pub fn int64(&mut self) -> Result<i64> {
        match self.source()? {
            Source::Text => self.text_mut().long(ErrorKind::MissingInt64),
            Source::Binary(tag::INT64, at) => self.t.take_i64().map_err(|e| self.fix_eof(e, at)),
            Source::Binary(tag::INT, at) => self.width_int(at),
            Source::Binary(_, at) => Err(SabError::new(ErrorKind::MissingInt64, at)),
        }
    }

    /// A short integer: tag 0x03 and a signed 2-byte value. From text: a decimal integer, its
    /// low 16 bits.
    ///
    /// # Errors
    /// [`ErrorKind::MissingInteger`] for any other tag (0x04 and the string tags too) or text
    /// that does not start with a number; [`ErrorKind::UnexpectedEof`].
    pub fn short(&mut self) -> Result<i16> {
        match self.source()? {
            Source::Text => Ok(self.text_mut().long(ErrorKind::MissingInteger)? as i16),
            Source::Binary(tag::SHORT, at) => self.t.take_i16().map_err(|e| self.fix_eof(e, at)),
            Source::Binary(_, at) => Err(SabError::new(ErrorKind::MissingInteger, at)),
        }
    }

    /// A character: tag 0x02 and one byte of any value. From text: the byte at the cursor,
    /// consumed.
    ///
    /// # Errors
    /// [`ErrorKind::MissingInteger`] for any other tag (0x01 too);
    /// [`ErrorKind::UnexpectedEof`] at the end of the data, or from text at a zero byte or a
    /// 0xFF byte.
    pub fn character(&mut self) -> Result<u8> {
        match self.source()? {
            Source::Text => {
                let text = self.text_mut();
                let b = text.at();
                if b == 0 || b == 0xFF {
                    return Err(text.error(ErrorKind::UnexpectedEof));
                }
                text.pos += 1;
                Ok(b)
            }
            Source::Binary(tag::CHAR, at) => self.t.take_u8().map_err(|e| self.fix_eof(e, at)),
            Source::Binary(_, at) => Err(SabError::new(ErrorKind::MissingInteger, at)),
        }
    }

    /// The byte that opens or closes a subtype where a typed restore expects one: the next
    /// tag, of any value, consumed. It is found as every typed value is: with text pending in
    /// the active block nothing is consumed, and a text block (tag 0x12) is opened (one that
    /// holds only whitespace is dropped and the next tag read instead).
    ///
    /// # Errors
    /// [`ErrorKind::UnexpectedEof`] at the end of the data; the errors of a text block's
    /// length.
    pub fn subtype_mark(&mut self) -> Result<()> {
        self.source().map(|_| ())
    }

    /// A string: tag 0x07, 0x08 or 0x09 with its length and bytes. From text: a decimal
    /// length, then that many bytes from the first non-blank byte after it (the zero byte
    /// that ends the block may be the last of them).
    ///
    /// # Errors
    /// [`ErrorKind::MissingInteger`] for any other tag or text that does not start with a
    /// number; [`ErrorKind::Inconsistent`] for a negative length or one above
    /// [`MAX_WIDE_LEN`] when problems stop the restore (carrying on, a negative length is
    /// [`ErrorKind::IdentifierTooLong`] and a large one is read); [`ErrorKind::UnexpectedEof`];
    /// [`ErrorKind::IntegerOutOfRange`].
    pub fn string(&mut self) -> Result<Str<'a>> {
        let check = |t: &mut Tokenizer<'a>, len: i64, at: usize| -> Result<usize> {
            if len < 0 {
                t.problem(false, "negative string length", at)?;
                Err(SabError::new(ErrorKind::IdentifierTooLong, at))
            } else {
                if len > MAX_WIDE_LEN as i64 {
                    t.problem(false, "string length too large", at)?;
                }
                Ok(len as usize)
            }
        };
        match self.source()? {
            Source::Text => {
                let text = self.text_mut();
                let at = text.offset();
                let n = text.long(ErrorKind::MissingInteger)? as i32;
                let len = check(&mut self.t, i64::from(n), at)?;
                let text = self.text_mut();
                // The block's bytes plus the appended zero byte.
                let available = text.block.len() + 1 - text.pos.min(text.block.len() + 1);
                if len > available {
                    return Err(text.error(ErrorKind::UnexpectedEof));
                }
                let start = text.pos;
                text.pos += len;
                let nul = text.pos > text.block.len();
                let bytes = &text.block[start..text.pos.min(text.block.len())];
                text.skip_space();
                Ok(Str {
                    form: StrForm::Text { nul },
                    bytes,
                })
            }
            Source::Binary(t @ (tag::STR_SHORT | tag::STR_MEDIUM | tag::STR_LONG), at) => {
                let (form, len) = match t {
                    tag::STR_SHORT => (
                        StrForm::Short,
                        i64::from(self.t.take_u8().map_err(|e| self.fix_eof(e, at))?),
                    ),
                    tag::STR_MEDIUM => (
                        StrForm::Medium,
                        i64::from(self.t.take_i16().map_err(|e| self.fix_eof(e, at))?),
                    ),
                    _ => (StrForm::Long, self.width_int(at)?),
                };
                let len = check(&mut self.t, len, at)?;
                let bytes = self
                    .t
                    .take_bytes(len)
                    .map_err(|e| SabError::new(e.kind, at))?;
                Ok(Str { form, bytes })
            }
            Source::Binary(_, at) => Err(SabError::new(ErrorKind::MissingInteger, at)),
        }
    }

    /// A type name: sub-identifier tokens (0x0E) then an identifier token (0x0D); returns the
    /// encoded name tokens, with any text blocks between them. Text blocks holding only
    /// whitespace before it and between its parts are skipped; text cannot supply a name.
    ///
    /// # Errors
    /// [`ErrorKind::MissingTypeName`] for pending text, a block with text in it, or a token
    /// that is not a name part; [`ErrorKind::IdentifierTooLong`] when the parts joined by `-`
    /// are [`TYPE_NAME_LIMIT`] bytes or longer; [`ErrorKind::UnexpectedEof`].
    pub fn type_name(&mut self) -> Result<&'a [u8]> {
        let start = loop {
            if self.settle_text() {
                return Err(self.text_mut().error(ErrorKind::MissingTypeName));
            }
            let at = self.t.offset();
            match self.t.peek_tag() {
                None => return Err(SabError::new(ErrorKind::UnexpectedEof, at)),
                Some(tag::TEXT) => {
                    self.t.advance(1);
                    self.open_block(at)?;
                }
                Some(_) => break at,
            }
        };
        let data = self.t.data();
        let mut joined = 0usize;
        let mut parts = 0usize;
        loop {
            let at = self.t.offset();
            let Some(t) = self.t.peek_tag() else {
                return Err(SabError::new(ErrorKind::UnexpectedEof, at));
            };
            if t == tag::TEXT {
                // A block between the parts must hold only whitespace.
                self.t.advance(1);
                self.open_block(at)?;
                if self.settle_text() {
                    return Err(self.text_mut().error(ErrorKind::MissingTypeName));
                }
                continue;
            }
            if t != tag::SUB_IDENT && t != tag::IDENT {
                return Err(SabError::new(ErrorKind::MissingTypeName, at));
            }
            self.t.advance(1);
            let len = usize::from(self.t.take_u8().map_err(|e| self.fix_eof(e, at))?);
            self.t
                .take_bytes(len)
                .map_err(|e| SabError::new(e.kind, at))?;
            // A `-` joins each part after the first.
            joined += len + usize::from(parts > 0);
            parts += 1;
            if joined >= TYPE_NAME_LIMIT {
                return Err(SabError::new(ErrorKind::IdentifierTooLong, start));
            }
            if t == tag::IDENT {
                return Ok(&data[start..self.t.offset()]);
            }
        }
    }
}
