//! Tags and custom attributes persisted in body files: the binary item encoding, the four
//! attribute definitions Fusion bodies carry and the record framing that wraps them.
//!
//! Every custom attribute is stored as a custom-attribute entity record whose custom part
//! is: the definition type name, the definition version (the "outer" version), the
//! definition's own save stream, then the end-of-record byte. Readers of older layouts are
//! steered by that outer version, not by any version the definition stores itself.
//!
//! All lengths are in centimetres, the body files' model unit.

use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use crate::asm_interface::TextIn;
use crate::restore_context::RestoreContext;
use crate::tag_info::TagInfo;

use cw_math::Point3;

/// Type name of the feature-face tag definition.
pub const FEATURE_ATTRIB_DEF: &str = "FDM_feature_attrib_def";
/// Type name of the pattern tag definition.
pub const PATTERN_ATTRIB_DEF: &str = "FDM_pattern_attrib_def";
/// Type name of the face material tag definition.
pub const MATERIAL_ATTRIB_DEF: &str = "NEUTRON_Material_attrib_def";
/// Type name of the persistent-naming tag definition.
pub const GENERIC_TAG_ATTRIB_DEF: &str = "generic_tag_attrib_def";

/// Current version of the feature-face tag definition.
pub const FEATURE_ATTRIB_DEF_VERSION: i32 = 2;
/// Current version of the feature-data payloads.
pub const FEATURE_PAYLOAD_VERSION: i32 = 3;
/// Current version of the thread-face payload.
pub const THREAD_FACE_PAYLOAD_VERSION: i32 = 3;
/// Current version of the naming tag definition.
pub const GENERIC_TAG_ATTRIB_DEF_VERSION: i32 = 3;
/// The outer version written for the material definition, which has no version of its own.
pub const MATERIAL_OUTER_VERSION: i32 = 1;
/// The version a pattern definition gets when the first pattern face is tagged.
pub const PATTERN_ATTRIB_DEF_NEW_VERSION: i32 = 1;

/// Payload type name of the plain feature-face payload.
pub const PAYLOAD_FEATURE_DATA: &str = "feature_data";
/// Payload type name of the whole-feature thread payload.
pub const PAYLOAD_THREAD_FEATURE_DATA: &str = "thread_feature_data";
/// Payload type name of the per-face thread payload.
pub const PAYLOAD_THREAD_FACE_DATA: &str = "thread_face_data";
/// Payload type name of the user-defined feature payload.
pub const PAYLOAD_USER_DEFINED_DATA: &str = "user_defined_data";

/// The shared string written by the naming tag base when none is set.
pub const TAG_BASE_SHARED_STRING: &str = "tag_attrib_def";
/// The shared string a naming tag gives itself before saving when it has none (the type
/// name followed by one space).
pub const GENERIC_TAG_SHARED_STRING: &str = "generic_tag_attrib_def ";

/// Unsigned byte (read only; written back as [`TAG_BYTE`]).
pub const TAG_BYTE_ALT: u8 = 0x01;
/// Unsigned byte.
pub const TAG_BYTE: u8 = 0x02;
/// Signed 16-bit integer.
pub const TAG_SHORT: u8 = 0x03;
/// Integer in the stream's integer width (4 bytes in Fusion bodies).
pub const TAG_INT: u8 = 0x04;
/// 4-byte float.
pub const TAG_FLOAT: u8 = 0x05;
/// Double, 8 bytes IEEE-754.
pub const TAG_DOUBLE: u8 = 0x06;
/// Short string (length 0–254): 1 length byte, then the bytes, no terminator.
pub const TAG_SHORT_STR: u8 = 0x07;
/// Medium string (length 255–32766): signed 2-byte length, then the bytes.
pub const TAG_MEDIUM_STR: u8 = 0x08;
/// Long string (length 32767 and up): a length in the integer width, then the bytes.
pub const TAG_LONG_STR: u8 = 0x09;
/// Logical value, no payload.
pub const TAG_LOGICAL_A: u8 = 0x0a;
/// Logical value, no payload.
pub const TAG_LOGICAL_B: u8 = 0x0b;
/// Entity pointer (an entity index) in the integer width; [`ENTITY_PTR_NULL`] is null.
pub const TAG_ENTITY_PTR: u8 = 0x0c;
/// Identifier (an entity type token): 1 length byte, then the bytes.
pub const TAG_ID: u8 = 0x0d;
/// Sub-identifier (an entity type token): 1 length byte, then the bytes.
pub const TAG_SUB_ID: u8 = 0x0e;
/// Start of a nested subtype.
pub const TAG_SUBTYPE_START: u8 = 0x0f;
/// End of a nested subtype.
pub const TAG_SUBTYPE_END: u8 = 0x10;
/// End of record.
pub const TAG_END: u8 = 0x11;
/// Literal text block: a raw length in the integer width (no tag), then the bytes.
pub const TAG_TEXT: u8 = 0x12;
/// Position: 3 doubles (24 bytes).
pub const TAG_POSITION: u8 = 0x13;
/// Vector: 3 doubles (24 bytes).
pub const TAG_VECTOR: u8 = 0x14;
/// Enumeration value in the integer width (written back as [`TAG_INT`]).
pub const TAG_ENUM: u8 = 0x15;
/// Parameter-space position: 2 doubles (16 bytes).
pub const TAG_PARAM_POSITION: u8 = 0x16;
/// Signed 64-bit integer.
pub const TAG_INT64: u8 = 0x17;
/// The null entity pointer.
pub const ENTITY_PTR_NULL: i32 = -1;
/// Strings of this many bytes or more cannot be written.
pub const MAX_STRING_BYTES: usize = 256 * 1024 * 1024;

/// The integer width and byte order of a body stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StreamFormat {
    /// Bytes per integer: 4 or 8 (0 when undetermined, which fails every integer read).
    pub int_width: u8,
    /// Whether multi-byte values are stored in the opposite byte order to little-endian.
    pub swap: bool,
}

impl StreamFormat {
    /// The format of Fusion bodies: 4-byte little-endian integers.
    pub const FUSION: Self = Self {
        int_width: 4,
        swap: false,
    };

    /// The format named by the digit after `ASM BinaryFile`: `'0'` plus the width, plus 1
    /// for swapped byte order; only `4`, `5`, `8` and `9` are accepted.
    pub fn from_header_digit(digit: u8) -> Option<Self> {
        match digit {
            b'4' | b'5' | b'8' | b'9' => Some(Self {
                int_width: (digit - b'0') & !1,
                swap: (digit - b'0') & 1 == 1,
            }),
            _ => None,
        }
    }

    /// The format of a stream starting with the 15-byte magic `ASM BinaryFile<digit>`.
    pub fn from_header(bytes: &[u8]) -> Option<Self> {
        let magic = bytes.get(..15)?;
        if &magic[..14] != b"ASM BinaryFile" {
            return None;
        }
        Self::from_header_digit(magic[14])
    }

    /// The header digit of this format.
    pub fn header_digit(self) -> u8 {
        b'0' + self.int_width + u8::from(self.swap)
    }

    /// The integer width a kernel save option selects: 5 and 6 give 8 bytes, 1–4 give 4,
    /// anything else is an error.
    pub fn int_width_for_save_option(option: i32) -> Option<u8> {
        match option {
            1..=4 => Some(4),
            5 | 6 => Some(8),
            _ => None,
        }
    }
}

/// The string tag chosen by byte length: below 255 short, below 32767 medium, otherwise long.
pub const fn string_tag_for_len(len: usize) -> u8 {
    if len < 255 {
        TAG_SHORT_STR
    } else if len < 32767 {
        TAG_MEDIUM_STR
    } else {
        TAG_LONG_STR
    }
}

/// The bytes of `s` up to its first zero byte.
pub fn until_zero(s: &[u8]) -> &[u8] {
    match s.iter().position(|&b| b == 0) {
        Some(i) => &s[..i],
        None => s,
    }
}

/// Errors of the tag codec.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TagError {
    /// The stream ended inside an item.
    Truncated,
    /// The next tag byte is not one the reader accepts here.
    UnexpectedTag {
        /// The tag byte the reader expected.
        expected: u8,
        /// The tag byte found.
        got: u8,
    },
    /// A string or text length is negative.
    NegativeLength,
    /// A count that sizes an allocation is negative, so the load fails.
    NegativeCount,
    /// An 8-byte integer is outside the 32-bit range, or the integer width is undetermined.
    IntOutOfRange,
    /// A value in a text block could not be read.
    BadText,
    /// A subtype reference names no restored subtype: negative, past the end of the
    /// stream's subtype table, or a slot whose subtype is still being read.
    BadSubtypeRef(i32),
    /// A subtype that must close here (a null subtype or a reference) has no end byte.
    MissingSubtypeEnd,
    /// A feature-face tag names a payload type this reader does not know. The original
    /// crashes on such a record; it is rejected here.
    UnknownPayload(Vec<u8>),
    /// A string that must be written is absent (a material tag with no GUID). Saving such a
    /// body fails.
    MissingString,
    /// A string of [`MAX_STRING_BYTES`] or more cannot be written.
    StringTooLong,
    /// An identifier component is longer than 255 bytes.
    TokenTooLong,
    /// The record has no end-of-record byte.
    MissingEnd,
    /// The record kind has no stream form (the association tag).
    NotSavable,
}

/// One item of the binary encoding, as kept for attributes this reader cannot interpret.
/// Writing an item uses the canonical form noted on each kind.
#[derive(Clone, Debug, PartialEq)]
pub enum TagItem {
    /// An unsigned byte (tags 1 and 2; written as tag 2).
    Byte(u8),
    /// A signed 16-bit integer.
    Short(i16),
    /// An integer.
    Int(i32),
    /// A 4-byte float.
    Float(f32),
    /// A double.
    Double(f64),
    /// A string, cut at its first zero byte (written with the tag its length selects).
    Str(Vec<u8>),
    /// A logical value with its tag byte (0x0a or 0x0b).
    Logical(u8),
    /// An entity pointer; a body writer remaps these when it renumbers entities.
    EntityPtr(i32),
    /// An identifier or sub-identifier token, with its tag byte (written back through the
    /// identifier writer, which splits it at every `-`).
    Token(u8, Vec<u8>),
    /// A subtype object. A reference read from the stream points at the same object as
    /// the subtype it refers to.
    Subtype(Rc<Subtype>),
    /// A null subtype (its name starts with `null`). Written back as start, `null`, end.
    NullSubtype,
    /// A subtype end that closed the list it was read in. Saves skip it: the subtype writer
    /// writes its own end.
    SubtypeEnd,
    /// A literal text block (a stray subtype end is kept as the text `}`).
    Text(Vec<u8>),
    /// A position.
    Position(Point3),
    /// A vector.
    Vector(Point3),
    /// An enumeration value (written as tag 4).
    Enum(i32),
    /// A parameter-space position.
    ParamPosition(f64, f64),
    /// A 64-bit integer.
    Int64(i64),
}

/// A subtype whose name has no reader here: its name and the items read for it.
#[derive(Clone, Debug, PartialEq)]
pub struct Subtype {
    /// The subtype name (an identifier, sub-identifier parts joined by `-`).
    pub name: Vec<u8>,
    /// Its items, read by the same list routine as a record's items.
    pub items: Vec<TagItem>,
}

/// The longest subtype identifier a reader accepts.
pub const MAX_SUBTYPE_ID_BYTES: usize = 256;

/// A writer for the binary item encoding. One writer is one save: the subtypes it has
/// written are numbered in write order, and writing one again writes a reference.
#[derive(Clone, Debug)]
pub struct TagWriter {
    buf: Vec<u8>,
    format: StreamFormat,
    subtypes: Vec<Rc<Subtype>>,
}

impl Default for TagWriter {
    fn default() -> Self {
        Self::with_format(StreamFormat::FUSION)
    }
}

impl TagWriter {
    /// An empty writer in the Fusion format.
    pub fn new() -> Self {
        Self::default()
    }

    /// An empty writer in the given format.
    pub fn with_format(format: StreamFormat) -> Self {
        Self {
            buf: Vec::new(),
            format,
            subtypes: Vec::new(),
        }
    }

    /// The bytes written so far.
    pub fn as_slice(&self) -> &[u8] {
        &self.buf
    }

    /// Consumes the writer and returns its bytes.
    pub fn into_bytes(self) -> Vec<u8> {
        self.buf
    }

    fn raw(&mut self, le: &[u8]) {
        if self.format.swap {
            self.buf.extend(le.iter().rev());
        } else {
            self.buf.extend_from_slice(le);
        }
    }

    fn raw_width_int(&mut self, value: i32) {
        if self.format.int_width == 8 {
            self.raw(&i64::from(value).to_le_bytes());
        } else {
            self.raw(&value.to_le_bytes());
        }
    }

    /// Writes a signed integer in the stream's integer width (sign-extended to 8 bytes).
    pub fn write_int(&mut self, value: i32) {
        self.buf.push(TAG_INT);
        self.raw_width_int(value);
    }

    /// Writes a double.
    pub fn write_double(&mut self, value: f64) {
        self.buf.push(TAG_DOUBLE);
        self.raw(&value.to_le_bytes());
    }

    /// Writes a string up to its first zero byte, with the tag and length width chosen by
    /// that length. Strings of [`MAX_STRING_BYTES`] or more fail.
    pub fn write_str(&mut self, value: &[u8]) -> Result<(), TagError> {
        let bytes = until_zero(value);
        if bytes.len() >= MAX_STRING_BYTES {
            return Err(TagError::StringTooLong);
        }
        let tag = string_tag_for_len(bytes.len());
        self.buf.push(tag);
        match tag {
            TAG_SHORT_STR => self.buf.push(bytes.len() as u8),
            TAG_MEDIUM_STR => self.raw(&(bytes.len() as i16).to_le_bytes()),
            _ => self.raw_width_int(bytes.len() as i32),
        }
        self.buf.extend_from_slice(bytes);
        Ok(())
    }

    /// Writes a position.
    pub fn write_position(&mut self, point: Point3) {
        self.write_triple(TAG_POSITION, point);
    }

    fn write_triple(&mut self, tag: u8, p: Point3) {
        self.buf.push(tag);
        self.raw(&p.x.to_le_bytes());
        self.raw(&p.y.to_le_bytes());
        self.raw(&p.z.to_le_bytes());
    }

    /// Writes an entity pointer.
    pub fn write_entity_ptr(&mut self, index: i32) {
        self.buf.push(TAG_ENTITY_PTR);
        self.raw_width_int(index);
    }

    /// Writes an identifier at a nesting level: the text is split at every `-`; each
    /// component before a `-` is written as a sub-identifier, the last one as an identifier
    /// at level 1 or a sub-identifier at level 2 and above. A component over 255 bytes
    /// fails.
    pub fn write_identifier(&mut self, value: &[u8], level: u32) -> Result<(), TagError> {
        let parts: Vec<&[u8]> = value.split(|&b| b == b'-').collect();
        if parts.iter().any(|p| p.len() > 255) {
            return Err(TagError::TokenTooLong);
        }
        let last = parts.len() - 1;
        for (i, part) in parts.iter().enumerate() {
            let tag = if i == last && level <= 1 {
                TAG_ID
            } else {
                TAG_SUB_ID
            };
            self.buf.push(tag);
            self.buf.push(part.len() as u8);
            self.buf.extend_from_slice(part);
        }
        Ok(())
    }

    /// Writes one kept item in its canonical form.
    pub fn write_item(&mut self, item: &TagItem) -> Result<(), TagError> {
        match item {
            TagItem::Byte(b) => self.buf.extend_from_slice(&[TAG_BYTE, *b]),
            TagItem::Short(v) => {
                self.buf.push(TAG_SHORT);
                self.raw(&v.to_le_bytes());
            }
            TagItem::Int(v) | TagItem::Enum(v) => self.write_int(*v),
            TagItem::Float(v) => {
                self.buf.push(TAG_FLOAT);
                self.raw(&v.to_le_bytes());
            }
            TagItem::Double(v) => self.write_double(*v),
            TagItem::Str(s) => self.write_str(s)?,
            TagItem::Logical(tag) => self.buf.push(*tag),
            TagItem::EntityPtr(p) => self.write_entity_ptr(*p),
            TagItem::Token(tag, s) => {
                self.write_identifier(s, if *tag == TAG_ID { 1 } else { 2 })?
            }
            TagItem::Subtype(subtype) => {
                self.buf.push(TAG_SUBTYPE_START);
                match self.subtypes.iter().position(|s| Rc::ptr_eq(s, subtype)) {
                    Some(index) => {
                        self.write_identifier(b"ref", 1)?;
                        self.write_int(index as i32);
                    }
                    None => {
                        self.subtypes.push(Rc::clone(subtype));
                        self.write_identifier(&subtype.name, 1)?;
                        for i in &subtype.items {
                            self.write_item(i)?;
                        }
                    }
                }
                self.buf.push(TAG_SUBTYPE_END);
            }
            TagItem::NullSubtype => {
                self.buf.push(TAG_SUBTYPE_START);
                self.write_identifier(b"null", 1)?;
                self.buf.push(TAG_SUBTYPE_END);
            }
            TagItem::SubtypeEnd => {}
            TagItem::Text(t) => {
                let t = until_zero(t);
                self.buf.push(TAG_TEXT);
                self.raw_width_int(t.len() as i32);
                self.buf.extend_from_slice(t);
            }
            TagItem::Position(p) => self.write_triple(TAG_POSITION, *p),
            TagItem::Vector(p) => self.write_triple(TAG_VECTOR, *p),
            TagItem::ParamPosition(u, v) => {
                self.buf.push(TAG_PARAM_POSITION);
                self.raw(&u.to_le_bytes());
                self.raw(&v.to_le_bytes());
            }
            TagItem::Int64(v) => {
                self.buf.push(TAG_INT64);
                self.raw(&v.to_le_bytes());
            }
        }
        Ok(())
    }

    /// Writes the end-of-record byte.
    pub fn end(&mut self) {
        self.buf.push(TAG_END);
    }
}

/// The six whitespace characters of text blocks.
fn is_text_space(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\n' | 0x0B | 0x0C | b'\r')
}

#[derive(Clone, Debug)]
struct TextBlock {
    bytes: Vec<u8>,
    pos: usize,
}

impl TextBlock {
    fn skip_space(&mut self) {
        while self.bytes.get(self.pos).copied().is_some_and(is_text_space) {
            self.pos += 1;
        }
    }

    fn at_value(&mut self) -> Result<&[u8], TagError> {
        self.skip_space();
        match self.bytes.get(self.pos) {
            None | Some(0) => Err(TagError::BadText),
            Some(_) => Ok(&self.bytes[self.pos..]),
        }
    }

    /// After a value: to the next whitespace and past it.
    fn finish_value(&mut self) {
        while self
            .bytes
            .get(self.pos)
            .is_some_and(|&b| !is_text_space(b) && b != 0)
        {
            self.pos += 1;
        }
        self.skip_space();
    }

    fn long(&mut self) -> Result<i32, TagError> {
        let s = self.at_value()?;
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
        let start = i;
        let mut v: i64 = 0;
        while s.get(i).is_some_and(u8::is_ascii_digit) {
            v = (v * 10 + i64::from(s[i] - b'0')).min(i64::from(i32::MAX) + 1);
            i += 1;
        }
        if i == start {
            return Err(TagError::BadText);
        }
        let v = if negative { -v } else { v };
        self.pos += i;
        self.finish_value();
        Ok(v.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32)
    }

    fn double(&mut self) -> Result<f64, TagError> {
        let s = self.at_value()?;
        let (v, used) = scan_double(s).ok_or(TagError::BadText)?;
        self.pos += used;
        self.finish_value();
        Ok(v)
    }

    fn string(&mut self) -> Result<Vec<u8>, TagError> {
        let len = self.long()?;
        let len = usize::try_from(len).map_err(|_| TagError::BadText)?;
        let bytes = self
            .bytes
            .get(self.pos..self.pos + len)
            .ok_or(TagError::BadText)?
            .to_vec();
        self.pos += len;
        self.finish_value();
        Ok(until_zero(&bytes).to_vec())
    }
}

/// The double a C `%lg` scan reads at the start of `s` (after whitespace was skipped):
/// infinity and NaN spellings, hexadecimal floats and decimal numbers; with the bytes used.
pub fn scan_double(s: &[u8]) -> Option<(f64, usize)> {
    let (negative, sign_len) = match s.first() {
        Some(b'-') => (true, 1),
        Some(b'+') => (false, 1),
        _ => (false, 0),
    };
    let body = &s[sign_len..];
    let lower: Vec<u8> = body.iter().take(8).map(u8::to_ascii_lowercase).collect();
    let signed = |v: f64| if negative { -v } else { v };
    if lower.starts_with(b"infinity") {
        return Some((signed(f64::INFINITY), sign_len + 8));
    }
    if lower.starts_with(b"inf") {
        return Some((signed(f64::INFINITY), sign_len + 3));
    }
    if lower.starts_with(b"nan") {
        let mut used = 3;
        if body.get(3) == Some(&b'(')
            && let Some(close) = body[4..].iter().position(|&b| b == b')')
            && body[4..4 + close]
                .iter()
                .all(|b| b.is_ascii_alphanumeric() || *b == b'_')
        {
            used = 4 + close + 1;
        }
        return Some((signed(f64::NAN), sign_len + used));
    }
    if (lower.starts_with(b"0x"))
        && let Some((v, used)) = scan_hex(&body[2..])
    {
        return Some((signed(v), sign_len + 2 + used));
    }
    crate::cjson::strtod_prefix(s)
}

fn scan_hex(s: &[u8]) -> Option<(f64, usize)> {
    let mut i = 0;
    let mut mantissa: f64 = 0.0;
    let mut exp: i32 = 0;
    let mut digits = 0;
    while let Some(d) = s.get(i).and_then(|&b| (b as char).to_digit(16)) {
        mantissa = mantissa * 16.0 + f64::from(d);
        digits += 1;
        i += 1;
    }
    if s.get(i) == Some(&b'.') {
        let mut j = i + 1;
        while let Some(d) = s.get(j).and_then(|&b| (b as char).to_digit(16)) {
            mantissa = mantissa * 16.0 + f64::from(d);
            exp -= 4;
            digits += 1;
            j += 1;
        }
        if digits > 0 {
            i = j;
        }
    }
    if digits == 0 {
        return None;
    }
    if let Some(b'p' | b'P') = s.get(i) {
        let mut j = i + 1;
        let neg = match s.get(j) {
            Some(b'-') => {
                j += 1;
                true
            }
            Some(b'+') => {
                j += 1;
                false
            }
            _ => false,
        };
        let start = j;
        let mut e: i32 = 0;
        while s.get(j).is_some_and(u8::is_ascii_digit) {
            e = e.saturating_mul(10).saturating_add(i32::from(s[j] - b'0'));
            j += 1;
        }
        if j > start {
            exp = exp.saturating_add(if neg { -e } else { e });
            i = j;
        }
    }
    Some((mantissa * 2f64.powi(exp), i))
}

/// A reader for the binary item encoding. Typed reads also accept values from a literal
/// text block (tag 0x12) that precedes them: blank blocks are skipped, and a non-blank
/// block feeds the following typed reads until it is used up.
///
/// One reader is one restore: it keeps the table of subtypes restored so far, which
/// references (`ref` subtypes) index.
#[derive(Clone, Debug)]
pub struct TagReader<'a> {
    buf: &'a [u8],
    pos: usize,
    format: StreamFormat,
    text: Option<TextBlock>,
    subtypes: Vec<Option<Rc<Subtype>>>,
}

impl<'a> TagReader<'a> {
    /// A reader over `bytes` in the Fusion format.
    pub fn new(bytes: &'a [u8]) -> Self {
        Self::with_format(bytes, StreamFormat::FUSION)
    }

    /// A reader over `bytes` in the given format.
    pub fn with_format(bytes: &'a [u8], format: StreamFormat) -> Self {
        Self {
            buf: bytes,
            pos: 0,
            format,
            text: None,
            subtypes: Vec::new(),
        }
    }

    /// The bytes consumed so far.
    pub fn position(&self) -> usize {
        self.pos
    }

    /// The bytes not yet consumed.
    pub fn remaining(&self) -> usize {
        self.buf.len() - self.pos
    }

    /// The next tag byte without consuming it.
    pub fn peek_tag(&self) -> Option<u8> {
        self.buf.get(self.pos).copied()
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], TagError> {
        let end = self.pos.checked_add(n).ok_or(TagError::Truncated)?;
        if end > self.buf.len() {
            return Err(TagError::Truncated);
        }
        let slice = &self.buf[self.pos..end];
        self.pos = end;
        Ok(slice)
    }

    fn take_le<const N: usize>(&mut self) -> Result<[u8; N], TagError> {
        let mut out = [0u8; N];
        out.copy_from_slice(self.take(N)?);
        if self.format.swap {
            out.reverse();
        }
        Ok(out)
    }

    fn raw_width_int(&mut self) -> Result<i32, TagError> {
        match self.format.int_width {
            4 => Ok(i32::from_le_bytes(self.take_le()?)),
            8 => i32::try_from(i64::from_le_bytes(self.take_le()?))
                .map_err(|_| TagError::IntOutOfRange),
            _ => Err(TagError::IntOutOfRange),
        }
    }

    fn raw_f64(&mut self) -> Result<f64, TagError> {
        Ok(f64::from_le_bytes(self.take_le()?))
    }

    fn tag(&mut self) -> Result<u8, TagError> {
        let t = self.peek_tag().ok_or(TagError::Truncated)?;
        self.pos += 1;
        Ok(t)
    }

    fn text_block(&mut self) -> Result<Vec<u8>, TagError> {
        let len = self.raw_width_int()?;
        let len = usize::try_from(len).map_err(|_| TagError::NegativeLength)?;
        Ok(self.take(len)?.to_vec())
    }

    /// Before a typed read: whether a text block supplies the value. A used-up block is
    /// dropped; blank blocks in the stream are skipped.
    fn text_mode(&mut self) -> Result<bool, TagError> {
        if let Some(t) = &mut self.text {
            t.skip_space();
            if t.pos >= t.bytes.len() {
                self.text = None;
            } else {
                return Ok(true);
            }
        }
        while self.peek_tag() == Some(TAG_TEXT) {
            self.pos += 1;
            let mut block = TextBlock {
                bytes: self.text_block()?,
                pos: 0,
            };
            block.skip_space();
            if block.pos < block.bytes.len() {
                self.text = Some(block);
                return Ok(true);
            }
        }
        Ok(false)
    }

    fn text_value<T>(
        &mut self,
        f: impl FnOnce(&mut TextBlock) -> Result<T, TagError>,
    ) -> Result<T, TagError> {
        let t = self.text.as_mut().ok_or(TagError::BadText)?;
        let v = f(t)?;
        if t.pos >= t.bytes.len() {
            self.text = None;
        }
        Ok(v)
    }

    /// Reads an integer: tag 4 in the integer width, tag 7 with an unsigned byte, tag 8
    /// with a signed 16-bit value or tag 9 in the integer width; or from a text block.
    pub fn read_int(&mut self) -> Result<i32, TagError> {
        if self.text_mode()? {
            return self.text_value(TextBlock::long);
        }
        match self.tag()? {
            TAG_INT | TAG_LONG_STR => self.raw_width_int(),
            TAG_SHORT_STR => Ok(i32::from(self.take(1)?[0])),
            TAG_MEDIUM_STR => Ok(i32::from(i16::from_le_bytes(self.take_le()?))),
            got => Err(TagError::UnexpectedTag {
                expected: TAG_INT,
                got,
            }),
        }
    }

    /// Reads a double, or one from a text block.
    pub fn read_double(&mut self) -> Result<f64, TagError> {
        if self.text_mode()? {
            return self.text_value(TextBlock::double);
        }
        match self.tag()? {
            TAG_DOUBLE => self.raw_f64(),
            got => Err(TagError::UnexpectedTag {
                expected: TAG_DOUBLE,
                got,
            }),
        }
    }

    fn read_string_body(&mut self, tag: u8) -> Result<Vec<u8>, TagError> {
        let len = match tag {
            TAG_SHORT_STR => usize::from(self.take(1)?[0]),
            TAG_MEDIUM_STR => usize::try_from(i16::from_le_bytes(self.take_le()?))
                .map_err(|_| TagError::NegativeLength)?,
            _ => usize::try_from(self.raw_width_int()?).map_err(|_| TagError::NegativeLength)?,
        };
        Ok(until_zero(self.take(len)?).to_vec())
    }

    /// Reads a string in any of the three length forms (a negative length fails), or from
    /// a text block (a length, then that many raw characters). The stream advances by the
    /// stored length; the value stops at the first zero byte.
    pub fn read_str(&mut self) -> Result<Vec<u8>, TagError> {
        if self.text_mode()? {
            return self.text_value(TextBlock::string);
        }
        match self.tag()? {
            t @ (TAG_SHORT_STR | TAG_MEDIUM_STR | TAG_LONG_STR) => self.read_string_body(t),
            got => Err(TagError::UnexpectedTag {
                expected: TAG_SHORT_STR,
                got,
            }),
        }
    }

    /// Reads a position, or three numbers from a text block.
    pub fn read_position(&mut self) -> Result<Point3, TagError> {
        if self.text_mode()? {
            let x = self.text_value(TextBlock::double)?;
            let y = self.read_double()?;
            let z = self.read_double()?;
            return Ok(Point3 { x, y, z });
        }
        match self.tag()? {
            TAG_POSITION => Ok(Point3 {
                x: self.raw_f64()?,
                y: self.raw_f64()?,
                z: self.raw_f64()?,
            }),
            got => Err(TagError::UnexpectedTag {
                expected: TAG_POSITION,
                got,
            }),
        }
    }

    /// Reads an entity pointer; pointers never come from text.
    pub fn read_entity_ptr(&mut self) -> Result<i32, TagError> {
        let got = self.peek_tag().ok_or(TagError::Truncated)?;
        if got != TAG_ENTITY_PTR || self.text.is_some() {
            return Err(TagError::UnexpectedTag {
                expected: TAG_ENTITY_PTR,
                got: if self.text.is_some() { TAG_TEXT } else { got },
            });
        }
        self.pos += 1;
        self.raw_width_int()
    }

    /// Reads an identifier or sub-identifier token with the given tag byte.
    pub fn read_token(&mut self, tag: u8) -> Result<Vec<u8>, TagError> {
        let got = self.tag()?;
        if got != tag {
            return Err(TagError::UnexpectedTag { expected: tag, got });
        }
        let len = usize::from(self.take(1)?[0]);
        Ok(until_zero(self.take(len)?).to_vec())
    }

    fn triple(&mut self) -> Result<Point3, TagError> {
        Ok(Point3 {
            x: self.raw_f64()?,
            y: self.raw_f64()?,
            z: self.raw_f64()?,
        })
    }

    /// Reads an identifier: sub-identifier parts joined by `-`, ending with an identifier.
    /// Longer than [`MAX_SUBTYPE_ID_BYTES`] fails.
    fn read_id(&mut self) -> Result<Vec<u8>, TagError> {
        let mut id = Vec::new();
        loop {
            let tag = self.tag()?;
            if tag != TAG_ID && tag != TAG_SUB_ID {
                return Err(TagError::UnexpectedTag {
                    expected: TAG_ID,
                    got: tag,
                });
            }
            let len = usize::from(self.take(1)?[0]);
            id.extend_from_slice(until_zero(self.take(len)?));
            if id.len() > MAX_SUBTYPE_ID_BYTES {
                return Err(TagError::TokenTooLong);
            }
            if tag == TAG_ID {
                return Ok(id);
            }
            id.push(b'-');
        }
    }

    fn subtype_end(&mut self) -> Result<(), TagError> {
        match self.tag()? {
            TAG_SUBTYPE_END => Ok(()),
            _ => Err(TagError::MissingSubtypeEnd),
        }
    }

    /// Reads the subtype after a start byte: a `null` name closes at once and yields no
    /// object; `ref` reads an index into this restore's subtype table and closes; any other
    /// name reserves the next table slot, then reads its items with the list routine (which
    /// reads no separate end).
    fn dispatch_subtype(&mut self) -> Result<TagItem, TagError> {
        let name = self.read_id()?;
        if name.starts_with(b"null") {
            self.subtype_end()?;
            return Ok(TagItem::NullSubtype);
        }
        if name == b"ref" {
            let index = self.read_int()?;
            self.subtype_end()?;
            let found = usize::try_from(index)
                .ok()
                .and_then(|i| self.subtypes.get(i))
                .and_then(Option::clone);
            return found
                .map(TagItem::Subtype)
                .ok_or(TagError::BadSubtypeRef(index));
        }
        let slot = self.subtypes.len();
        self.subtypes.push(None);
        let items = self.read_list()?;
        let subtype = Rc::new(Subtype { name, items });
        self.subtypes[slot] = Some(Rc::clone(&subtype));
        Ok(TagItem::Subtype(subtype))
    }

    /// Reads one item. `None` when the byte ends the item list: the end-of-record byte or
    /// any byte the reader does not know (0 or above 0x17), which is consumed all the same.
    /// A subtype end is returned as [`TagItem::SubtypeEnd`]; the list routine decides what
    /// it means.
    fn generic_item(&mut self) -> Result<Option<TagItem>, TagError> {
        let tag = self.tag()?;
        Ok(Some(match tag {
            TAG_BYTE_ALT | TAG_BYTE => TagItem::Byte(self.take(1)?[0]),
            TAG_SHORT => TagItem::Short(i16::from_le_bytes(self.take_le()?)),
            TAG_INT => TagItem::Int(self.raw_width_int()?),
            TAG_FLOAT => TagItem::Float(f32::from_le_bytes(self.take_le()?)),
            TAG_DOUBLE => TagItem::Double(self.raw_f64()?),
            TAG_SHORT_STR | TAG_MEDIUM_STR | TAG_LONG_STR => {
                TagItem::Str(self.read_string_body(tag)?)
            }
            TAG_LOGICAL_A | TAG_LOGICAL_B => TagItem::Logical(tag),
            TAG_ENTITY_PTR => TagItem::EntityPtr(self.raw_width_int()?),
            TAG_ID | TAG_SUB_ID => {
                let len = usize::from(self.take(1)?[0]);
                TagItem::Token(tag, until_zero(self.take(len)?).to_vec())
            }
            TAG_SUBTYPE_START => self.dispatch_subtype()?,
            TAG_SUBTYPE_END => TagItem::SubtypeEnd,
            TAG_TEXT => TagItem::Text(until_zero(&self.text_block()?).to_vec()),
            TAG_POSITION => TagItem::Position(self.triple()?),
            TAG_VECTOR => TagItem::Vector(self.triple()?),
            TAG_ENUM => TagItem::Enum(self.raw_width_int()?),
            TAG_PARAM_POSITION => TagItem::ParamPosition(self.raw_f64()?, self.raw_f64()?),
            TAG_INT64 => TagItem::Int64(i64::from_le_bytes(self.take_le()?)),
            _ => return Ok(None),
        }))
    }

    /// Reads whatever item comes next; `None` when the byte ends the item list.
    pub fn read_item(&mut self) -> Result<Option<TagItem>, TagError> {
        self.generic_item()
    }

    /// The list routine: reads items until the byte that ends the list (the end-of-record
    /// byte or an unknown byte, consumed). It counts the subtype starts and ends it meets:
    /// an end that does not outnumber the starts is kept as [`TagItem::SubtypeEnd`] and
    /// stops the list; any other end becomes the text `}` and reading goes on.
    fn read_list(&mut self) -> Result<Vec<TagItem>, TagError> {
        let mut items = Vec::new();
        let (mut starts, mut ends) = (0usize, 0usize);
        loop {
            if self.peek_tag().is_none() {
                return Err(TagError::MissingEnd);
            }
            if self.peek_tag() == Some(TAG_SUBTYPE_START) {
                starts += 1;
            }
            match self.generic_item()? {
                None => return Ok(items),
                Some(TagItem::SubtypeEnd) => {
                    ends += 1;
                    if ends <= starts {
                        items.push(TagItem::SubtypeEnd);
                        return Ok(items);
                    }
                    items.push(TagItem::Text(b"}".to_vec()));
                }
                Some(item) => items.push(item),
            }
        }
    }

    /// Reads a record's remaining items with the list routine.
    pub fn read_items_to_end(&mut self) -> Result<Vec<TagItem>, TagError> {
        self.text = None;
        self.read_list()
    }
}

// ---------------------------------------------------------------------------
// Feature-face payloads
// ---------------------------------------------------------------------------

/// The plain feature-face payload: which feature made the face and in what role.
///
/// Save always writes the current payload version, whatever version was loaded, and writes
/// the operation type before the face tag type.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureData {
    /// The payload version as loaded (writing ignores it).
    pub version: i32,
    /// Integer id of the creating feature; −1 when none.
    pub feature_id: i32,
    /// [`crate::enums::FeatureType`] code; 0 by default.
    pub feature_type: i32,
    /// [`crate::enums::FeatureFaceTagType`] code; 0 (general) by default.
    pub face_tag_type: i32,
    /// [`crate::enums::OperationType`] code; 6 (unspecified) by default.
    pub operation_type: i32,
}

impl Default for FeatureData {
    fn default() -> Self {
        Self {
            version: FEATURE_PAYLOAD_VERSION,
            feature_id: -1,
            feature_type: 0,
            face_tag_type: 0,
            operation_type: crate::enums::OperationType::Unspecified.code(),
        }
    }
}

impl FeatureData {
    /// A payload with the given values and the current version.
    pub fn new(
        feature_id: i32,
        feature_type: i32,
        face_tag_type: i32,
        operation_type: i32,
    ) -> Self {
        Self {
            version: FEATURE_PAYLOAD_VERSION,
            feature_id,
            feature_type,
            face_tag_type,
            operation_type,
        }
    }

    /// Whether the face is a lateral face (extrude, revolve or sweep side).
    pub fn is_lateral_face(&self) -> bool {
        crate::enums::FeatureFaceTagType::is_lateral_code(self.face_tag_type)
    }

    /// Writes the current payload version, the feature id, the feature type, the operation
    /// type and the face tag type.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_int(FEATURE_PAYLOAD_VERSION);
        writer.write_int(self.feature_id);
        writer.write_int(self.feature_type);
        writer.write_int(self.operation_type);
        writer.write_int(self.face_tag_type);
    }

    /// Reads the payload. With an outer version below 2 there is no version item and the
    /// payload version is taken as 1; otherwise the version comes first.
    pub fn restore(
        &mut self,
        reader: &mut TagReader<'_>,
        outer_version: i32,
    ) -> Result<(), TagError> {
        self.version = if outer_version < 2 {
            1
        } else {
            reader.read_int()?
        };
        self.feature_id = reader.read_int()?;
        self.feature_type = reader.read_int()?;
        self.operation_type = reader.read_int()?;
        self.face_tag_type = reader.read_int()?;
        Ok(())
    }
}

/// The whole-feature thread payload, written by the thread feature when it tags its faces.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadFeatureData {
    /// The plain feature-face part (thread feature type; cosmetic or modeled thread face).
    pub base: FeatureData,
    /// Thread start point on the face's axis line.
    pub start_point: Point3,
    /// Thread end point: the start plus the thread length along the thread direction, not
    /// clipped to the face.
    pub end_point: Point3,
    /// Thread end point clipped to the face extent (equal to `end_point` when it fits).
    pub clipped_end_point: Point3,
    /// The thread runs the full length of the face.
    pub full_length: bool,
    /// The thread is external (false: internal).
    pub external: bool,
    /// Major diameter.
    pub major_diameter: f64,
    /// Pitch diameter.
    pub pitch_diameter: f64,
    /// Minor diameter.
    pub minor_diameter: f64,
    /// Taper angle (payload version 3 and later, as are the other taper values).
    pub taper_angle: f64,
    /// Tap drill diameter of a tapered thread.
    pub taper_tap_drill_diameter: f64,
    /// Useful thread length of a tapered thread.
    pub taper_useful_length: f64,
    /// Internal diameter at wrench make-up of a tapered thread.
    pub taper_wrench_makeup_diameter: f64,
    /// Thread height of a tapered thread.
    pub taper_thread_height: f64,
}

impl Default for ThreadFeatureData {
    fn default() -> Self {
        Self {
            base: FeatureData::default(),
            start_point: Point3::ORIGIN,
            end_point: Point3::ORIGIN,
            clipped_end_point: Point3::ORIGIN,
            full_length: true,
            external: true,
            major_diameter: 0.0,
            pitch_diameter: 0.0,
            minor_diameter: 0.0,
            taper_angle: 0.0,
            taper_tap_drill_diameter: 0.0,
            taper_useful_length: 0.0,
            taper_wrench_makeup_diameter: 0.0,
            taper_thread_height: 0.0,
        }
    }
}

impl ThreadFeatureData {
    /// Writes the plain part, the three points, the full-length then the external flag (as
    /// int 1/0), then the eight doubles.
    pub fn save(&self, writer: &mut TagWriter) {
        self.base.save(writer);
        writer.write_position(self.start_point);
        writer.write_position(self.end_point);
        writer.write_position(self.clipped_end_point);
        writer.write_int(i32::from(self.full_length));
        writer.write_int(i32::from(self.external));
        for value in self.doubles() {
            writer.write_double(value);
        }
    }

    fn doubles(&self) -> [f64; 8] {
        [
            self.major_diameter,
            self.pitch_diameter,
            self.minor_diameter,
            self.taper_angle,
            self.taper_tap_drill_diameter,
            self.taper_useful_length,
            self.taper_wrench_makeup_diameter,
            self.taper_thread_height,
        ]
    }

    /// Reads the same items. A flag is true only when its stored integer is exactly 1. The
    /// five taper values are present only from payload version 3.
    pub fn restore(
        &mut self,
        reader: &mut TagReader<'_>,
        outer_version: i32,
    ) -> Result<(), TagError> {
        self.base.restore(reader, outer_version)?;
        self.start_point = reader.read_position()?;
        self.end_point = reader.read_position()?;
        self.clipped_end_point = reader.read_position()?;
        self.full_length = reader.read_int()? == 1;
        self.external = reader.read_int()? == 1;
        self.major_diameter = reader.read_double()?;
        self.pitch_diameter = reader.read_double()?;
        self.minor_diameter = reader.read_double()?;
        if self.base.version >= 3 {
            self.taper_angle = reader.read_double()?;
            self.taper_tap_drill_diameter = reader.read_double()?;
            self.taper_useful_length = reader.read_double()?;
            self.taper_wrench_makeup_diameter = reader.read_double()?;
            self.taper_thread_height = reader.read_double()?;
        }
        Ok(())
    }
}

/// The per-face thread payload.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadFaceData {
    /// The plain feature-face part.
    pub base: FeatureData,
    /// Thread bottom point.
    pub bottom_point: Point3,
    /// Thread end point.
    pub end_point: Point3,
    /// The point the thread is offset from (payload version 3 and later).
    pub start_offset_point: Point3,
    /// Nonzero when the thread offset is measured locally on the face (payload version 3
    /// and later).
    pub local_offset_flag: i32,
}

impl Default for ThreadFaceData {
    fn default() -> Self {
        Self {
            base: FeatureData::default(),
            bottom_point: Point3::ORIGIN,
            end_point: Point3::ORIGIN,
            start_offset_point: Point3::ORIGIN,
            local_offset_flag: 0,
        }
    }
}

impl ThreadFaceData {
    /// Writes the plain part, the bottom, end and offset-start points, then the local-offset
    /// integer.
    pub fn save(&self, writer: &mut TagWriter) {
        self.base.save(writer);
        writer.write_position(self.bottom_point);
        writer.write_position(self.end_point);
        writer.write_position(self.start_offset_point);
        writer.write_int(self.local_offset_flag);
    }

    /// Reads the bottom and end points. Below payload version 3 it stops there and upgrades
    /// the version to the current one; otherwise it also reads the offset start and the
    /// local-offset integer.
    pub fn restore(
        &mut self,
        reader: &mut TagReader<'_>,
        outer_version: i32,
    ) -> Result<(), TagError> {
        self.base.restore(reader, outer_version)?;
        self.bottom_point = reader.read_position()?;
        self.end_point = reader.read_position()?;
        if self.base.version < 3 {
            self.base.version = THREAD_FACE_PAYLOAD_VERSION;
            return Ok(());
        }
        self.start_offset_point = reader.read_position()?;
        self.local_offset_flag = reader.read_int()?;
        Ok(())
    }
}

/// The user-defined feature payload: an optional user name.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct UserDefinedData {
    /// The stored user name.
    pub user_name: Option<Vec<u8>>,
}

impl UserDefinedData {
    /// Stores the name only when it is non-empty; an empty name leaves the field as it was.
    pub fn set_user_name(&mut self, name: &[u8]) {
        if !name.is_empty() {
            self.user_name = Some(name.to_vec());
        }
    }

    /// Writes int 1 and the name when one is present, int 0 alone otherwise.
    pub fn save(&self, writer: &mut TagWriter) -> Result<(), TagError> {
        match &self.user_name {
            Some(name) => {
                writer.write_int(1);
                writer.write_str(name)?;
            }
            None => writer.write_int(0),
        }
        Ok(())
    }

    /// Reads the flag: any nonzero flag is followed by a string that replaces the stored
    /// name; a zero flag reads nothing and leaves the stored name unchanged.
    pub fn restore(&mut self, reader: &mut TagReader<'_>) -> Result<(), TagError> {
        if reader.read_int()? != 0 {
            self.user_name = Some(reader.read_str()?);
        }
        Ok(())
    }
}

/// The payload of a feature-face tag.
#[derive(Clone, Debug, PartialEq)]
pub enum FeaturePayload {
    /// Plain feature-face data.
    Feature(FeatureData),
    /// Whole-feature thread data.
    ThreadFeature(ThreadFeatureData),
    /// Per-face thread data.
    ThreadFace(ThreadFaceData),
    /// User-defined feature data.
    UserDefined(UserDefinedData),
}

impl FeaturePayload {
    /// The payload type name written into the record.
    pub fn type_name(&self) -> &'static str {
        match self {
            Self::Feature(_) => PAYLOAD_FEATURE_DATA,
            Self::ThreadFeature(_) => PAYLOAD_THREAD_FEATURE_DATA,
            Self::ThreadFace(_) => PAYLOAD_THREAD_FACE_DATA,
            Self::UserDefined(_) => PAYLOAD_USER_DEFINED_DATA,
        }
    }

    /// An empty payload of the named type, or `None` for an unknown name.
    pub fn empty_of_type(type_name: &[u8]) -> Option<Self> {
        let type_name = std::str::from_utf8(type_name).ok()?;
        Some(match type_name {
            PAYLOAD_FEATURE_DATA => Self::Feature(FeatureData::default()),
            PAYLOAD_THREAD_FEATURE_DATA => Self::ThreadFeature(ThreadFeatureData::default()),
            PAYLOAD_THREAD_FACE_DATA => Self::ThreadFace(ThreadFaceData::default()),
            PAYLOAD_USER_DEFINED_DATA => Self::UserDefined(UserDefinedData::default()),
            _ => return None,
        })
    }

    /// Writes the payload's own stream.
    pub fn save(&self, writer: &mut TagWriter) -> Result<(), TagError> {
        match self {
            Self::Feature(d) => d.save(writer),
            Self::ThreadFeature(d) => d.save(writer),
            Self::ThreadFace(d) => d.save(writer),
            Self::UserDefined(d) => return d.save(writer),
        }
        Ok(())
    }

    /// Reads the payload's own stream, steered by the outer version.
    pub fn restore(
        &mut self,
        reader: &mut TagReader<'_>,
        outer_version: i32,
    ) -> Result<(), TagError> {
        match self {
            Self::Feature(d) => d.restore(reader, outer_version),
            Self::ThreadFeature(d) => d.restore(reader, outer_version),
            Self::ThreadFace(d) => d.restore(reader, outer_version),
            Self::UserDefined(d) => d.restore(reader),
        }
    }
}

/// The feature-face tag definition: a version and one payload.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureAttribDef {
    /// The definition version; the current version after construction or restore.
    pub version: i32,
    /// The payload.
    pub payload: FeaturePayload,
}

impl FeatureAttribDef {
    /// A definition at the current version holding `payload`.
    pub fn new(payload: FeaturePayload) -> Self {
        Self {
            version: FEATURE_ATTRIB_DEF_VERSION,
            payload,
        }
    }

    /// Writes the definition version, the payload type name, then the payload.
    pub fn save(&self, writer: &mut TagWriter) -> Result<(), TagError> {
        writer.write_int(self.version);
        writer.write_str(self.payload.type_name().as_bytes())?;
        self.payload.save(writer)
    }

    /// Reads the stored definition version, the payload type name and the payload, then
    /// resets the version to the current one so the definition is written back in the
    /// current layout. The payload layout is chosen by the outer version, not by the stored
    /// definition version. An unknown payload type name rejects the record.
    pub fn restore(reader: &mut TagReader<'_>, outer_version: i32) -> Result<Self, TagError> {
        let _stored_version = reader.read_int()?;
        let type_name = reader.read_str()?;
        let mut payload =
            FeaturePayload::empty_of_type(&type_name).ok_or(TagError::UnknownPayload(type_name))?;
        payload.restore(reader, outer_version)?;
        Ok(Self::new(payload))
    }
}

// ---------------------------------------------------------------------------
// Pattern tags
// ---------------------------------------------------------------------------

/// One pattern entry of a pattern tag.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PatternEntry {
    /// The pattern id.
    pub pattern_id: i32,
    /// The face association id.
    pub face_association_id: i32,
    /// The occurrence ids; may hold duplicates after a load.
    pub occurrence_ids: Vec<i32>,
}

impl PatternEntry {
    /// The first occurrence id; `None` for an empty list.
    pub fn occurrence_id(&self) -> Option<i32> {
        self.occurrence_ids.first().copied()
    }

    /// Replaces the whole list with the single id.
    pub fn set_occurrence_id(&mut self, id: i32) {
        self.occurrence_ids.clear();
        self.occurrence_ids.push(id);
    }

    /// Appends the id only when it is not already present.
    pub fn merge_occurrence_id(&mut self, id: i32) {
        if !self.occurrence_ids.contains(&id) {
            self.occurrence_ids.push(id);
        }
    }

    /// Whether the id is in the list.
    pub fn contains(&self, id: i32) -> bool {
        self.occurrence_ids.contains(&id)
    }

    /// Whether the list has more than one entry.
    pub fn multi_occurrences(&self) -> bool {
        self.occurrence_ids.len() > 1
    }

    /// Writes the pattern id, the face association id, the count, then each occurrence id.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_int(self.pattern_id);
        writer.write_int(self.face_association_id);
        writer.write_int(self.occurrence_ids.len() as i32);
        for id in &self.occurrence_ids {
            writer.write_int(*id);
        }
    }

    /// Reads the same items, keeping the ids in stream order with duplicates. A count of
    /// zero or below reads no ids.
    pub fn restore(reader: &mut TagReader<'_>) -> Result<Self, TagError> {
        let pattern_id = reader.read_int()?;
        let face_association_id = reader.read_int()?;
        let count = reader.read_int()?;
        let mut occurrence_ids = Vec::new();
        for _ in 0..count.max(0) {
            occurrence_ids.push(reader.read_int()?);
        }
        Ok(Self {
            pattern_id,
            face_association_id,
            occurrence_ids,
        })
    }
}

/// The pattern tag definition: a version, a pattern type and entries keyed by pattern id.
///
/// Unlike the feature-face tag, restore keeps the version it read; that version is the one
/// written back.
#[derive(Clone, Debug, PartialEq)]
pub struct PatternAttribDef {
    /// The version.
    pub version: i32,
    /// The [`crate::enums::PatternType`] code; −1 until set.
    pub pattern_type: i32,
    entries: Vec<PatternEntry>,
}

impl PatternAttribDef {
    /// An empty definition with the given version and pattern type −1.
    pub fn new(version: i32) -> Self {
        Self {
            version,
            pattern_type: -1,
            entries: Vec::new(),
        }
    }

    /// The entries in ascending pattern-id order.
    pub fn entries(&self) -> &[PatternEntry] {
        &self.entries
    }

    /// Whether any entry exists.
    pub fn has_pattern_data(&self) -> bool {
        !self.entries.is_empty()
    }

    /// The entry for a pattern id.
    pub fn entry(&self, pattern_id: i32) -> Option<&PatternEntry> {
        self.entries.iter().find(|e| e.pattern_id == pattern_id)
    }

    /// The mutable entry for a pattern id.
    pub fn entry_mut(&mut self, pattern_id: i32) -> Option<&mut PatternEntry> {
        self.entries.iter_mut().find(|e| e.pattern_id == pattern_id)
    }

    /// The face association id of a pattern id's entry.
    pub fn face_association_id(&self, pattern_id: i32) -> Option<i32> {
        self.entry(pattern_id).map(|e| e.face_association_id)
    }

    /// Inserts an entry when its pattern id is not yet present; returns whether it was
    /// inserted (an existing entry wins).
    pub fn insert_if_absent(&mut self, entry: PatternEntry) -> bool {
        match self
            .entries
            .binary_search_by_key(&entry.pattern_id, |e| e.pattern_id)
        {
            Ok(_) => false,
            Err(at) => {
                self.entries.insert(at, entry);
                true
            }
        }
    }

    /// Removes the entry of a pattern id; returns whether one was removed.
    pub fn remove_entry(&mut self, pattern_id: i32) -> bool {
        let before = self.entries.len();
        self.entries.retain(|e| e.pattern_id != pattern_id);
        self.entries.len() != before
    }

    /// Writes the version, the pattern type, the entry count, then each entry in ascending
    /// pattern-id order.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_int(self.version);
        writer.write_int(self.pattern_type);
        writer.write_int(self.entries.len() as i32);
        for entry in &self.entries {
            entry.save(writer);
        }
    }

    /// Reads the version, the pattern type and the entries. A later entry whose pattern id
    /// is already present is dropped: the first one wins.
    pub fn restore(reader: &mut TagReader<'_>) -> Result<Self, TagError> {
        let mut def = Self::new(reader.read_int()?);
        def.pattern_type = reader.read_int()?;
        let count = reader.read_int()?;
        for _ in 0..count.max(0) {
            def.insert_if_absent(PatternEntry::restore(reader)?);
        }
        Ok(def)
    }
}

// ---------------------------------------------------------------------------
// Material tags
// ---------------------------------------------------------------------------

/// The face material tag: the GUID of the material a face carries.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MaterialAttribDef {
    /// The material GUID; `None` when cleared.
    pub guid: Option<Vec<u8>>,
}

impl MaterialAttribDef {
    /// A tag holding `guid`.
    pub fn new(guid: &[u8]) -> Self {
        Self {
            guid: Some(guid.to_vec()),
        }
    }

    /// Writes the GUID as one string. A cleared GUID cannot be written: saving fails.
    pub fn save(&self, writer: &mut TagWriter) -> Result<(), TagError> {
        let guid = self.guid.as_deref().ok_or(TagError::MissingString)?;
        writer.write_str(guid)
    }

    /// Reads one string; an empty string is kept as an empty GUID, not cleared.
    pub fn restore(reader: &mut TagReader<'_>) -> Result<Self, TagError> {
        Ok(Self {
            guid: Some(reader.read_str()?),
        })
    }
}

// ---------------------------------------------------------------------------
// Naming tags
// ---------------------------------------------------------------------------

/// One naming entry of a naming tag.
///
/// Equality compares the stored ids and operations; the partial-matching mark is not
/// part of it.
#[derive(Clone, Debug, Default)]
pub struct TagData {
    /// The name bytes as kept: never past the first zero byte of what was read.
    pub primary_id: Vec<u8>,
    /// The stored length of the name, written back as it is. It may exceed the bytes
    /// kept (the original's extra buffer bytes are undefined and never reach the file).
    pub primary_id_len: i32,
    /// The secondary id.
    pub secondary_id: i32,
    /// The ids of the operations that touched the entity.
    pub operation_ids: Vec<i32>,
    /// The approach id.
    pub approach_id: i32,
    /// Set on a survivor entry when an optimised pattern merge folds a partial match into
    /// it. It lives only in memory: copies carry it, but it is never saved, restored,
    /// compared or ordered on, and nothing reads it.
    pub partial_matching: bool,
}

/// The process-wide reparent operation ids naming entries are compared with.
static REPARENT_OPERATION_IDS: std::sync::RwLock<BTreeSet<u64>> =
    std::sync::RwLock::new(BTreeSet::new());

impl PartialEq for TagData {
    /// Equal secondary ids, approach ids and names, and either equal operation lists or
    /// one reparent operation id present (as a non-negative id) in both lists.
    fn eq(&self, other: &Self) -> bool {
        if self.secondary_id != other.secondary_id
            || self.approach_id != other.approach_id
            || self.primary_id_len != other.primary_id_len
            || self.primary_id != other.primary_id
        {
            return false;
        }
        if self.operation_ids == other.operation_ids {
            return true;
        }
        let reparent = REPARENT_OPERATION_IDS
            .read()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let holds = |ops: &[i32], id: u64| ops.iter().any(|&op| op >= 0 && op as u64 == id);
        reparent
            .iter()
            .any(|&id| holds(&self.operation_ids, id) && holds(&other.operation_ids, id))
    }
}

/// Sets the reparent operation ids for as long as it lives, and clears them when dropped.
#[derive(Debug)]
pub struct ReparentOperationIdsScope(());

impl ReparentOperationIdsScope {
    /// Sets the reparent operation ids to `ids`.
    pub fn new(ids: &BTreeSet<u64>) -> Self {
        TagData::set_reparent_operation_ids(ids);
        Self(())
    }
}

impl Drop for ReparentOperationIdsScope {
    fn drop(&mut self) {
        TagData::clear_reparent_operation_ids();
    }
}

/// Converts the version-1 double form of a primary id to its integer: truncation toward
/// zero; values from 2⁶³ up to 2⁶⁴ wrap into the negative range as an unsigned 64-bit value
/// read as signed would. NaN, infinities and larger magnitudes give −2⁶³.
pub fn double_to_primary_id(value: f64) -> i64 {
    const TWO_POW_63: f64 = 9_223_372_036_854_775_808.0;
    if !value.is_finite() {
        return i64::MIN;
    }
    let t = value.trunc();
    if (TWO_POW_63..TWO_POW_63 * 2.0).contains(&t) {
        ((t - TWO_POW_63) as i64).wrapping_add(i64::MIN)
    } else if (-TWO_POW_63..TWO_POW_63).contains(&t) {
        t as i64
    } else {
        i64::MIN
    }
}

impl TagData {
    /// An entry whose stored length is the name's length.
    pub fn new(
        primary_id: &[u8],
        secondary_id: i32,
        operation_ids: Vec<i32>,
        approach_id: i32,
    ) -> Self {
        Self {
            primary_id: primary_id.to_vec(),
            primary_id_len: primary_id.len() as i32,
            secondary_id,
            operation_ids,
            approach_id,
            partial_matching: false,
        }
    }

    /// Replaces the process-wide reparent operation ids.
    pub fn set_reparent_operation_ids(ids: &BTreeSet<u64>) {
        *REPARENT_OPERATION_IDS
            .write()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = ids.clone();
    }

    /// Clears the process-wide reparent operation ids.
    pub fn clear_reparent_operation_ids() {
        REPARENT_OPERATION_IDS
            .write()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clear();
    }

    /// Whether any reparent operation ids are set.
    pub fn has_reparent_operation_ids() -> bool {
        !REPARENT_OPERATION_IDS
            .read()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .is_empty()
    }

    /// The primary id.
    pub fn get_primary_id(&self) -> &[u8] {
        &self.primary_id
    }

    /// Replaces the primary id; the stored length becomes its length.
    pub fn set_primary_id(&mut self, id: &[u8]) {
        self.primary_id = id.to_vec();
        self.primary_id_len = id.len() as i32;
    }

    /// The secondary id.
    pub fn get_secondary_id(&self) -> i32 {
        self.secondary_id
    }

    /// Sets the secondary id.
    pub fn set_secondary_id(&mut self, id: i32) {
        self.secondary_id = id;
    }

    /// The approach id.
    pub fn get_approach_id(&self) -> i32 {
        self.approach_id
    }

    /// Sets the approach id.
    pub fn set_approach_id(&mut self, id: i32) {
        self.approach_id = id;
    }

    /// The operation ids.
    pub fn get_operation_ids(&self) -> &[i32] {
        &self.operation_ids
    }

    /// Replaces the operation ids.
    pub fn set_operation_id(&mut self, ids: &[i32]) {
        self.operation_ids = ids.to_vec();
    }

    /// Whether the partial-matching mark is set.
    pub fn is_partial_matching_on(&self) -> bool {
        self.partial_matching
    }

    /// Sets the partial-matching mark.
    pub fn set_partial_matching(&mut self, on: bool) {
        self.partial_matching = on;
    }

    /// Adds an operation id at the end of the list (despite the name).
    pub fn prepend_operation_id(&mut self, id: i32) {
        self.operation_ids.push(id);
    }

    /// Removes the first occurrence of an operation id.
    pub fn strip_operation_id(&mut self, id: i32) {
        if let Some(i) = self.operation_ids.iter().position(|&op| op == id) {
            self.operation_ids.remove(i);
        }
    }

    /// Replaces every occurrence of `from` with `to`.
    pub fn update_operation_id(&mut self, from: i32, to: i32) {
        for op in &mut self.operation_ids {
            if *op == from {
                *op = to;
            }
        }
    }

    /// Maps each operation id by its magnitude, keeping its sign; ids with no mapping are
    /// left as they are.
    pub fn update_operation_ids(&mut self, map: &BTreeMap<i32, i32>) {
        for op in &mut self.operation_ids {
            if let Some(&to) = map.get(&op.wrapping_abs()) {
                *op = if *op < 0 { to.wrapping_neg() } else { to };
            }
        }
    }

    /// Replaces the primary id with `to` when it equals `from`.
    pub fn update_primary_id(&mut self, from: &[u8], to: &[u8]) {
        if self.primary_id_len as usize == from.len() && self.primary_id == from {
            self.set_primary_id(to);
        }
    }

    /// Replaces the primary id by the first pair whose first part equals it.
    pub fn update_primary_id_pairs(&mut self, pairs: &[(Vec<u8>, Vec<u8>)]) {
        let len = self.primary_id_len as usize;
        if let Some((_, to)) = pairs
            .iter()
            .find(|(from, _)| from.len() == len && *from == self.primary_id)
        {
            self.set_primary_id(&to.clone());
        }
    }

    /// The entry order: name length, the name's bytes as signed values, the secondary id,
    /// the approach id, the operation-id count, then the operation ids in turn.
    pub fn less_than(&self, other: &Self) -> bool {
        if self.primary_id_len != other.primary_id_len {
            return (self.primary_id_len as u32) < (other.primary_id_len as u32);
        }
        for (x, y) in self.primary_id.iter().zip(&other.primary_id) {
            if (*x as i8) != (*y as i8) {
                return (*x as i8) < (*y as i8);
            }
        }
        if self.secondary_id != other.secondary_id {
            return self.secondary_id < other.secondary_id;
        }
        if self.approach_id != other.approach_id {
            return self.approach_id < other.approach_id;
        }
        let (a, b) = (&self.operation_ids, &other.operation_ids);
        if a.len() != b.len() {
            return a.len() < b.len();
        }
        for (x, y) in a.iter().zip(b) {
            if x != y {
                return x < y;
            }
        }
        false
    }

    /// Neither equal nor ordered before.
    pub fn greater_than(&self, other: &Self) -> bool {
        self != other && !self.less_than(other)
    }

    /// Writes the stored primary id length, the primary id (up to its first zero byte),
    /// the secondary id, the operation-id count and ids, then the approach id.
    pub fn save(&self, writer: &mut TagWriter) -> Result<(), TagError> {
        writer.write_int(self.primary_id_len);
        writer.write_str(&self.primary_id)?;
        writer.write_int(self.secondary_id);
        writer.write_int(self.operation_ids.len() as i32);
        for id in &self.operation_ids {
            writer.write_int(*id);
        }
        writer.write_int(self.approach_id);
        Ok(())
    }

    /// Reads one entry, steered by the outer version:
    ///
    /// - outer version exactly 1: the primary id is a double, turned into decimal text by
    ///   [`double_to_primary_id`], and one extra integer after the operation ids is read and
    ///   dropped;
    /// - otherwise: a length and a string. A negative length fails the load; a shorter
    ///   length keeps exactly that many bytes; a longer one keeps the string and the stored
    ///   length;
    /// - a negative operation-id count fails the load;
    /// - the approach id is present only for outer versions above 2.
    pub fn restore(reader: &mut TagReader<'_>, outer_version: i32) -> Result<Self, TagError> {
        let mut tag = Self::default();
        if outer_version == 1 {
            let text = double_to_primary_id(reader.read_double()?).to_string();
            tag.primary_id_len = text.len() as i32;
            tag.primary_id = text.into_bytes();
        } else {
            let len = reader.read_int()?;
            let kept = usize::try_from(len).map_err(|_| TagError::NegativeCount)?;
            let mut full = reader.read_str()?;
            full.truncate(kept);
            tag.primary_id = full;
            tag.primary_id_len = len;
        }
        tag.secondary_id = reader.read_int()?;
        let count = usize::try_from(reader.read_int()?).map_err(|_| TagError::NegativeCount)?;
        for _ in 0..count {
            tag.operation_ids.push(reader.read_int()?);
        }
        if outer_version == 1 {
            reader.read_int()?;
        } else if outer_version > 2 {
            tag.approach_id = reader.read_int()?;
        }
        Ok(tag)
    }

    /// A diagnostic description: the primary id, secondary id, approach id and operation
    /// ids, one per line.
    pub fn debug(&self) -> String {
        let ops: Vec<String> = self.operation_ids.iter().map(i32::to_string).collect();
        format!(
            "\tprimary id: {}\n\tsecondary id: {}\n\tapproach id: {}\n\toperations: [ {} ]\n",
            String::from_utf8_lossy(&self.primary_id),
            self.secondary_id,
            self.approach_id,
            ops.join(" ")
        )
    }

    /// Appends a one-line description: the primary id's bytes, the secondary id, the
    /// approach id and each operation id followed by a comma, ending in a line break.
    pub fn debug_output(&self, out: &mut String) {
        out.push_str("primary=");
        out.push_str(&String::from_utf8_lossy(&self.primary_id));
        out.push_str(&format!(
            " secondary={} approach={} ops=[",
            self.secondary_id, self.approach_id
        ));
        for op in &self.operation_ids {
            out.push_str(&format!("{op},"));
        }
        out.push_str("]\n");
    }

    /// Appends the text form: the name length, each name byte as it is, the secondary id,
    /// the operation-id count, each operation id, then the approach id, every value led
    /// by a space. Always succeeds.
    pub fn save_to_string(&self, out: &mut Vec<u8>) -> bool {
        out.extend_from_slice(format!(" {}", self.primary_id.len()).as_bytes());
        for &b in &self.primary_id {
            out.push(b' ');
            out.push(b);
        }
        out.extend_from_slice(
            format!(" {} {}", self.secondary_id, self.operation_ids.len()).as_bytes(),
        );
        for op in &self.operation_ids {
            out.extend_from_slice(format!(" {op}").as_bytes());
        }
        out.extend_from_slice(format!(" {}", self.approach_id).as_bytes());
        true
    }

    /// Reads the text form written with a format version into this entry, by the rules of
    /// a C++ input stream.
    ///
    /// - version 1: an unsigned 64-bit id, whose decimal text becomes the name, then the
    ///   secondary id;
    /// - otherwise: a name length (starting from the current one; a negative length is an
    ///   error), that many bytes, each after skipped whitespace, then the secondary id;
    /// - an operation-id count (starting from the current one) and, when above zero, that
    ///   many ids. When the context asks for repair, an id below 300 in magnitude marks
    ///   the context and is joined with the next separator and number as `id × 1000 +
    ///   number`;
    /// - version 1 then reads and drops one integer; version 3 and up read the approach id.
    ///
    /// Always succeeds otherwise.
    pub fn restore_from_string(
        &mut self,
        t: &mut TextIn<'_>,
        version: i32,
        ctx: &mut RestoreContext,
    ) -> Result<bool, TagError> {
        if version == 1 {
            let mut id = 0u64;
            t.read_u64(&mut id);
            t.read_i32(&mut self.secondary_id);
            self.set_primary_id(id.to_string().as_bytes());
        } else {
            let mut len = self.primary_id.len() as i32;
            t.read_i32(&mut len);
            let len = usize::try_from(len).map_err(|_| TagError::NegativeCount)?;
            self.primary_id.resize(len, 0);
            self.primary_id_len = len as i32;
            let mut c = 0u8;
            for slot in &mut self.primary_id {
                t.read_char(&mut c);
                *slot = c;
            }
            t.read_i32(&mut self.secondary_id);
        }
        let mut count = self.operation_ids.len() as i32;
        t.read_i32(&mut count);
        if count > 0 {
            self.operation_ids.resize(count as usize, 0);
            for slot in &mut self.operation_ids {
                let mut op = 0i32;
                t.read_i32(&mut op);
                if ctx.need_repair_oper_id_on_load() && op.wrapping_abs() < 300 {
                    ctx.set_detected_bad_oper_id(true);
                    let mut sep = 0u8;
                    t.read_char(&mut sep);
                    let mut low = 0i32;
                    t.read_i32(&mut low);
                    op = op.wrapping_mul(1000).wrapping_add(low);
                }
                *slot = op;
            }
        }
        if version == 1 {
            let mut dropped = 0i32;
            t.read_i32(&mut dropped);
        } else if version >= 3 {
            t.read_i32(&mut self.approach_id);
        }
        Ok(true)
    }

    /// Writes the entry to a recipe stream: the name length, the name as raw bytes, the
    /// secondary id, the operation-id count, the operation ids as one raw block
    /// (little-endian, only when there are any), then the approach id.
    pub fn save_recipe(&self, stream: &mut dyn IRecipeStream) {
        stream.write_int(self.primary_id.len() as i32);
        stream.write_bytes(&self.primary_id);
        stream.write_int(self.secondary_id);
        let count = self.operation_ids.len() as i32;
        stream.write_int(count);
        if count > 0 {
            let raw: Vec<u8> = self
                .operation_ids
                .iter()
                .flat_map(|id| id.to_le_bytes())
                .collect();
            stream.write_bytes(&raw);
        }
        stream.write_int(self.approach_id);
    }

    /// Reads the entry from a recipe stream into this one: a name length (zero or below
    /// reads an empty name) and that many raw bytes, the secondary id, the operation-id
    /// count (zero or below clears the list) and that many ids as one raw block, then the
    /// approach id when the stream's version is above 2.
    pub fn restore_recipe(&mut self, stream: &mut dyn IRecipeStream) {
        let mut len = 0i32;
        stream.read_int(&mut len);
        let len = len.max(0) as usize;
        self.primary_id = vec![0; len];
        stream.read_bytes(&mut self.primary_id);
        self.primary_id_len = len as i32;
        stream.read_int(&mut self.secondary_id);
        let mut count = 0i32;
        stream.read_int(&mut count);
        if count < 1 {
            self.operation_ids.clear();
        } else {
            let mut raw = vec![0u8; count as usize * 4];
            stream.read_bytes(&mut raw);
            self.operation_ids = raw
                .as_chunks::<4>()
                .0
                .iter()
                .map(|c| i32::from_le_bytes(*c))
                .collect();
        }
        if stream.version() > 2 {
            stream.read_int(&mut self.approach_id);
        }
    }
}

/// The stream tracking recipes are saved to and restored from. The design data model
/// supplies it; each read leaves its target unchanged when it fails.
pub trait IRecipeStream {
    /// Reads a signed 32-bit value.
    fn read_int(&mut self, value: &mut i32);
    /// Writes a signed 32-bit value.
    fn write_int(&mut self, value: i32);
    /// Reads raw bytes into the buffer; whether all were read.
    fn read_bytes(&mut self, buf: &mut [u8]) -> bool;
    /// Writes raw bytes; whether all were written.
    fn write_bytes(&mut self, bytes: &[u8]) -> bool;
    /// The version of the recipe being read.
    fn version(&self) -> u32;
    /// Reads a version value.
    fn read_version(&mut self, version: &mut i32) -> bool {
        self.read_int(version);
        true
    }
}

/// The persistent-naming tag, by far the most common attribute in bodies.
///
/// Its stream is the base part (the version field, the base tag id and the shared string)
/// followed by the naming entries.
#[derive(Clone, Debug, PartialEq)]
pub struct GenericTagAttribDef {
    /// The version field; the current version after construction or restore.
    pub version: i32,
    /// The base tag id; −1 by default.
    pub base_tag_id: i32,
    /// The shared string; `None` until set or generated.
    pub shared_string: Option<Vec<u8>>,
    /// The naming entries.
    pub tag_info: TagInfo,
}

impl Default for GenericTagAttribDef {
    fn default() -> Self {
        Self {
            version: GENERIC_TAG_ATTRIB_DEF_VERSION,
            base_tag_id: -1,
            shared_string: None,
            tag_info: TagInfo::new(),
        }
    }
}

impl GenericTagAttribDef {
    /// The definition's type name.
    pub fn name() -> &'static str {
        GENERIC_TAG_ATTRIB_DEF
    }

    /// The version a new or restored definition carries.
    pub fn get_latest_version() -> i32 {
        GENERIC_TAG_ATTRIB_DEF_VERSION
    }

    /// The check sum: the version plus the base tag id.
    pub fn check_sum(&self) -> i32 {
        self.version.wrapping_add(self.base_tag_id)
    }

    /// The naming information.
    pub fn get_tag_info(&self) -> &TagInfo {
        &self.tag_info
    }

    /// Replaces the naming information.
    pub fn set_tag_info(&mut self, info: TagInfo) {
        self.tag_info = info;
    }

    /// The first entry's primary id; empty without entries.
    pub fn get_first_primary_id(&self) -> Vec<u8> {
        self.tag_info
            .first()
            .map(|e| e.primary_id.clone())
            .unwrap_or_default()
    }

    /// The first entry's primary id, secondary id, approach id and operation ids. Without
    /// entries only the secondary id is set, to −1; the others keep what they held.
    pub fn get_first_ids(
        &self,
        primary_id: &mut Vec<u8>,
        secondary_id: &mut i32,
        approach_id: &mut i32,
        operation_ids: &mut Vec<i32>,
    ) {
        *secondary_id = -1;
        if let Some(e) = self.tag_info.first() {
            primary_id.clone_from(&e.primary_id);
            *secondary_id = e.secondary_id;
            *approach_id = e.approach_id;
            operation_ids.clone_from(&e.operation_ids);
        }
    }

    /// Adds `id` (negated with `negate`) at the end of every entry's operation ids;
    /// `false`, changing nothing, unless `id` is positive.
    pub fn prepend_operation_id(&mut self, id: i32, negate: bool) -> bool {
        if id < 1 {
            return false;
        }
        self.tag_info
            .prepend_operation_id(if negate { -id } else { id });
        true
    }

    /// Whether the tag is copied when the kernel copies its owner; the installed copy
    /// callback decides, and without one it is.
    pub fn copyable(&self) -> bool {
        crate::copy_callback::naming_tag_copyable()
    }

    /// Moves each of `ids` to the end of every entry's operation ids, negated first when
    /// `negate` is set. `false` when `ids` is empty.
    pub fn prepend_operation_ids(&mut self, ids: &[i32], negate: bool) -> bool {
        if ids.is_empty() {
            return false;
        }
        if negate {
            let negated: Vec<i32> = ids.iter().map(|id| id.wrapping_neg()).collect();
            self.tag_info.prepend_operation_ids(&negated);
        } else {
            self.tag_info.prepend_operation_ids(ids);
        }
        true
    }

    /// Sets the shared string to [`GENERIC_TAG_SHARED_STRING`] when it is missing or empty;
    /// an existing shared string is kept.
    pub fn generate_shared_string(&mut self) {
        if self.shared_string.as_deref().is_none_or(<[u8]>::is_empty) {
            self.shared_string = Some(GENERIC_TAG_SHARED_STRING.as_bytes().to_vec());
        }
    }

    /// The shared string a save writes: the definition generates its own before saving, so
    /// a missing or empty one is written as [`GENERIC_TAG_SHARED_STRING`].
    pub fn shared_string_for_save(&self) -> &[u8] {
        match self.shared_string.as_deref() {
            Some(s) if !s.is_empty() => s,
            _ => GENERIC_TAG_SHARED_STRING.as_bytes(),
        }
    }

    /// Writes the version, the base tag id, the shared string, the entry count, then each
    /// entry.
    pub fn save(&self, writer: &mut TagWriter) -> Result<(), TagError> {
        writer.write_int(self.version);
        writer.write_int(self.base_tag_id);
        writer.write_str(self.shared_string_for_save())?;
        writer.write_int(self.tag_info.len() as i32);
        for tag in &self.tag_info {
            tag.save(writer)?;
        }
        Ok(())
    }

    /// Reads the base part and the entries, keeping the shared string exactly as stored
    /// (including the base literal [`TAG_BASE_SHARED_STRING`]), then sets the version to the
    /// current one. A negative entry count fails the load.
    pub fn restore(reader: &mut TagReader<'_>, outer_version: i32) -> Result<Self, TagError> {
        let _stored_version = reader.read_int()?;
        let base_tag_id = reader.read_int()?;
        let shared_string = Some(reader.read_str()?);
        let count = usize::try_from(reader.read_int()?).map_err(|_| TagError::NegativeCount)?;
        let mut tag_info = TagInfo::new();
        for _ in 0..count {
            tag_info.push(TagData::restore(reader, outer_version)?);
        }
        Ok(Self {
            version: GENERIC_TAG_ATTRIB_DEF_VERSION,
            base_tag_id,
            shared_string,
            tag_info,
        })
    }
}

// ---------------------------------------------------------------------------
// Timestamp, tracked and association tags
// ---------------------------------------------------------------------------

/// The outer version written for the timestamp and tracked tags, which have none of their
/// own; restore ignores the stored one.
pub const PLAIN_OUTER_VERSION: i32 = 1;

/// Converts the stored double of a timestamp tag to its unsigned 64-bit stamp: below 2⁶³
/// (negatives included) truncation toward zero as a signed value, keeping the bit pattern;
/// from 2⁶³ below 2⁶⁴ exactly; NaN, infinities and anything else 2⁶³.
pub fn double_to_stamp(d: f64) -> u64 {
    const TWO_POW_63: f64 = 9_223_372_036_854_775_808.0;
    if d.is_nan() || d < -TWO_POW_63 || d >= TWO_POW_63 * 2.0 {
        return 1 << 63;
    }
    if d < TWO_POW_63 {
        d.trunc() as i64 as u64
    } else {
        d as u64
    }
}

/// The double a timestamp tag writes for its stamp: a stamp with the top bit clear goes
/// through a signed conversion, one with it set through an unsigned (nearest) conversion.
pub fn stamp_to_double(stamp: u64) -> f64 {
    if stamp >> 63 == 0 {
        stamp as i64 as f64
    } else {
        stamp as f64
    }
}

/// A timestamp tag: an unsigned 64-bit stamp.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TimestampAttribDef {
    /// The stamp.
    pub stamp: u64,
}

impl TimestampAttribDef {
    /// Writes the stamp as one double.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_double(stamp_to_double(self.stamp));
    }

    /// Reads one double.
    pub fn restore(reader: &mut TagReader<'_>) -> Result<Self, TagError> {
        Ok(Self {
            stamp: double_to_stamp(reader.read_double()?),
        })
    }
}

/// A tracked tag: the id of a tracked tag.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TrackedAttribDef {
    /// The tracked tag id; −1 in a new object.
    pub tag_id: i32,
}

impl Default for TrackedAttribDef {
    fn default() -> Self {
        Self { tag_id: -1 }
    }
}

impl TrackedAttribDef {
    /// Writes the tag id.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_int(self.tag_id);
    }

    /// Reads the tag id.
    pub fn restore(reader: &mut TagReader<'_>) -> Result<Self, TagError> {
        Ok(Self {
            tag_id: reader.read_int()?,
        })
    }
}

/// An association tag: five integers kept in memory only. It has no stream form, so a
/// body never contains it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AssociationAttribDef {
    /// The first integer, reported as the definition's version.
    pub version: i32,
    /// The four values the creator passes.
    pub values: [i32; 4],
}

impl AssociationAttribDef {
    /// The form the tag utility creates: version 0 and the four values.
    pub fn new(values: [i32; 4]) -> Self {
        Self { version: 0, values }
    }

    /// The single-value form: the version set, the four values −1.
    pub fn with_version(version: i32) -> Self {
        Self {
            version,
            values: [-1; 4],
        }
    }
}

// ---------------------------------------------------------------------------
// Record framing
// ---------------------------------------------------------------------------

/// Type name of the timestamp tag definition.
pub const TIMESTAMP_ATTRIB_DEF: &str = "Timestamp_attrib_def";
/// Type name of the tracked tag definition.
pub const TRACKED_ATTRIB_DEF: &str = "FPM_tracked_attrib_def";
/// Type name of the association tag definition.
pub const ASSOCIATION_ATTRIB_DEF: &str = "Association_attrib_def";

/// The custom part of one custom-attribute record.
#[derive(Clone, Debug, PartialEq)]
pub enum CustomAttribute {
    /// A feature-face tag.
    Feature(FeatureAttribDef),
    /// A pattern tag.
    Pattern(PatternAttribDef),
    /// A face material tag.
    Material(MaterialAttribDef),
    /// A persistent-naming tag.
    GenericTag(GenericTagAttribDef),
    /// A timestamp tag.
    Timestamp(TimestampAttribDef),
    /// A tracked tag.
    Tracked(TrackedAttribDef),
    /// An association tag (in memory only; never saved).
    Association(AssociationAttribDef),
    /// An attribute whose type name has no reader here. Everything after the name (the
    /// outer version and the payload) is kept item by item and written back in each item's
    /// canonical form.
    Unregistered {
        /// The definition type name.
        name: Vec<u8>,
        /// The items between the name and the byte that ended the list.
        items: Vec<TagItem>,
    },
}

impl CustomAttribute {
    /// The definition type name.
    pub fn type_name(&self) -> &[u8] {
        match self {
            Self::Feature(_) => FEATURE_ATTRIB_DEF.as_bytes(),
            Self::Pattern(_) => PATTERN_ATTRIB_DEF.as_bytes(),
            Self::Material(_) => MATERIAL_ATTRIB_DEF.as_bytes(),
            Self::GenericTag(_) => GENERIC_TAG_ATTRIB_DEF.as_bytes(),
            Self::Timestamp(_) => TIMESTAMP_ATTRIB_DEF.as_bytes(),
            Self::Tracked(_) => TRACKED_ATTRIB_DEF.as_bytes(),
            Self::Association(_) => ASSOCIATION_ATTRIB_DEF.as_bytes(),
            Self::Unregistered { name, .. } => name,
        }
    }

    /// The outer version written after the name. `None` for kept records, whose items
    /// carry it, and for the association tag, which is never written.
    pub fn outer_version(&self) -> Option<i32> {
        match self {
            Self::Feature(d) => Some(d.version),
            Self::Pattern(d) => Some(d.version),
            Self::Material(_) => Some(MATERIAL_OUTER_VERSION),
            Self::GenericTag(d) => Some(d.version),
            Self::Timestamp(_) | Self::Tracked(_) => Some(PLAIN_OUTER_VERSION),
            Self::Association(_) | Self::Unregistered { .. } => None,
        }
    }

    /// Whether a body save writes the record: every kind but the association tag.
    pub fn savable(&self) -> bool {
        !matches!(self, Self::Association(_))
    }

    /// Writes the custom part: name, outer version, the definition stream, end-of-record.
    /// The association tag cannot be written (a body save leaves it out).
    pub fn write(&self, writer: &mut TagWriter) -> Result<(), TagError> {
        let mut body = TagWriter::with_format(writer.format);
        body.subtypes = std::mem::take(&mut writer.subtypes);
        let result = self.write_body(&mut body);
        writer.subtypes = std::mem::take(&mut body.subtypes);
        result?;
        writer.buf.extend_from_slice(body.as_slice());
        Ok(())
    }

    fn write_body(&self, body: &mut TagWriter) -> Result<(), TagError> {
        match self {
            Self::Association(_) => return Err(TagError::NotSavable),
            Self::Unregistered { name, items } => {
                body.write_str(name)?;
                for i in items {
                    body.write_item(i)?;
                }
            }
            registered => {
                body.write_str(registered.type_name())?;
                body.write_int(registered.outer_version().unwrap_or_default());
                match registered {
                    Self::Feature(d) => d.save(body)?,
                    Self::Pattern(d) => d.save(body),
                    Self::Material(d) => d.save(body)?,
                    Self::GenericTag(d) => d.save(body)?,
                    Self::Timestamp(d) => d.save(body),
                    Self::Tracked(d) => d.save(body),
                    Self::Association(_) | Self::Unregistered { .. } => {}
                }
            }
        }
        body.end();
        Ok(())
    }

    /// The custom part as bytes.
    pub fn to_bytes(&self) -> Result<Vec<u8>, TagError> {
        let mut writer = TagWriter::new();
        self.write(&mut writer)?;
        Ok(writer.into_bytes())
    }

    /// Reads one custom part up to and including the byte that ends it. The name is always
    /// a string. Items a registered reader leaves unread are read and dropped.
    pub fn read(reader: &mut TagReader<'_>) -> Result<Self, TagError> {
        let name = reader.read_str()?;
        let attribute = match std::str::from_utf8(&name).unwrap_or("") {
            FEATURE_ATTRIB_DEF => {
                let outer = reader.read_int()?;
                Self::Feature(FeatureAttribDef::restore(reader, outer)?)
            }
            PATTERN_ATTRIB_DEF => {
                reader.read_int()?;
                Self::Pattern(PatternAttribDef::restore(reader)?)
            }
            MATERIAL_ATTRIB_DEF => {
                reader.read_int()?;
                Self::Material(MaterialAttribDef::restore(reader)?)
            }
            _ if GenericTagAttribDefSavres::is_registered(&name) => {
                let outer = reader.read_int()?;
                Self::GenericTag(GenericTagAttribDef::restore(reader, outer)?)
            }
            TIMESTAMP_ATTRIB_DEF => {
                reader.read_int()?;
                Self::Timestamp(TimestampAttribDef::restore(reader)?)
            }
            TRACKED_ATTRIB_DEF => {
                reader.read_int()?;
                Self::Tracked(TrackedAttribDef::restore(reader)?)
            }
            _ => {
                return Ok(Self::Unregistered {
                    name,
                    items: reader.read_items_to_end()?,
                });
            }
        };
        reader.read_items_to_end()?;
        Ok(attribute)
    }

    /// Reads one custom part from bytes in the Fusion format.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self, TagError> {
        Self::read(&mut TagReader::new(bytes))
    }
}

/// The names the naming-tag reader is registered under, beyond its own type name, which
/// the interface registers at start-up.
static SAVRES_NAMES: std::sync::Mutex<BTreeSet<Vec<u8>>> = std::sync::Mutex::new(BTreeSet::new());

/// The reader and writer of naming tags in body files.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GenericTagAttribDefSavres;

impl GenericTagAttribDefSavres {
    /// Registers the naming-tag reader under `name`; earlier names stay registered.
    pub fn set_savres_def(name: &[u8]) {
        SAVRES_NAMES
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .insert(name.to_vec());
    }

    /// Whether the naming-tag reader is registered under `name`.
    pub fn is_registered(name: &[u8]) -> bool {
        name == GENERIC_TAG_ATTRIB_DEF.as_bytes()
            || SAVRES_NAMES
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .contains(name)
    }

    /// Restores a naming tag for the attribute on `owner` and reports it as added. Without
    /// an owning attribute nothing is read and the answer is `None`.
    pub fn restore(
        reader: &mut TagReader<'_>,
        outer_version: i32,
        owner: Option<crate::topology::EntityId>,
        notify: &mut dyn crate::topology::TagNotifications,
    ) -> Result<Option<GenericTagAttribDef>, TagError> {
        let Some(owner) = owner else {
            return Ok(None);
        };
        let def = GenericTagAttribDef::restore(reader, outer_version)?;
        notify.naming_added(owner, Some(&def));
        Ok(Some(def))
    }

    /// Saves `attribute` when it is a naming tag; `false`, writing nothing, otherwise.
    pub fn save(attribute: &CustomAttribute, writer: &mut TagWriter) -> Result<bool, TagError> {
        match attribute {
            CustomAttribute::GenericTag(def) => {
                def.save(writer)?;
                Ok(true)
            }
            _ => Ok(false),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_partial_matching_mark_is_not_compared_or_saved() {
        let plain = TagData::new(b"7", 2, vec![1, -3], 0);
        let mut marked = plain.clone();
        marked.partial_matching = true;
        assert_eq!(plain, marked);
        assert!(marked.clone().partial_matching, "copies carry the mark");
        let bytes = |t: &TagData| {
            let mut w = TagWriter::new();
            t.save(&mut w).unwrap();
            w.into_bytes()
        };
        assert_eq!(bytes(&plain), bytes(&marked));
    }

    fn ints(values: &[i32]) -> Vec<u8> {
        let mut w = TagWriter::new();
        values.iter().for_each(|v| w.write_int(*v));
        w.into_bytes()
    }

    fn le(v: i32) -> [u8; 4] {
        v.to_le_bytes()
    }

    #[test]
    fn string_tag_and_length_width_follow_the_byte_length() {
        for (len, tag, header) in [
            (0usize, TAG_SHORT_STR, 2usize),
            (254, TAG_SHORT_STR, 2),
            (255, TAG_MEDIUM_STR, 3),
            (32766, TAG_MEDIUM_STR, 3),
            (32767, TAG_LONG_STR, 5),
        ] {
            let mut w = TagWriter::new();
            let text = vec![b'g'; len];
            w.write_str(&text).unwrap();
            let bytes = w.into_bytes();
            assert_eq!(bytes[0], tag, "length {len}");
            assert_eq!(bytes.len(), header + len, "length {len}");
            assert_eq!(TagReader::new(&bytes).read_str().unwrap(), text);
        }
    }

    #[test]
    fn strings_of_256_mib_cannot_be_written() {
        let mut w = TagWriter::new();
        assert_eq!(
            w.write_str(&vec![b'a'; MAX_STRING_BYTES]),
            Err(TagError::StringTooLong)
        );
    }

    #[test]
    fn medium_string_length_is_signed() {
        let mut bytes = vec![TAG_MEDIUM_STR];
        bytes.extend_from_slice(&0x8000u16.to_le_bytes());
        bytes.extend(std::iter::repeat_n(b'a', 0x8000));
        assert_eq!(
            TagReader::new(&bytes).read_str(),
            Err(TagError::NegativeLength)
        );
    }

    #[test]
    fn strings_are_raw_bytes_cut_at_the_first_zero() {
        let bytes = [TAG_SHORT_STR, 4, 0xff, 0, b'z', 0xfe, TAG_INT, 9, 0, 0, 0];
        let mut r = TagReader::new(&bytes);
        assert_eq!(r.read_str().unwrap(), vec![0xff]);
        // The stream advanced by the full stored length.
        assert_eq!(r.read_int().unwrap(), 9);
        let mut w = TagWriter::new();
        w.write_str(b"ab\0cd").unwrap();
        assert_eq!(w.into_bytes(), vec![TAG_SHORT_STR, 2, b'a', b'b']);
    }

    #[test]
    fn integers_are_read_from_int_and_all_three_string_length_tags() {
        let mut bytes = vec![TAG_INT];
        bytes.extend_from_slice(&le(-3));
        bytes.extend_from_slice(&[TAG_SHORT_STR, 200]);
        bytes.push(TAG_MEDIUM_STR);
        bytes.extend_from_slice(&(-2i16).to_le_bytes());
        bytes.push(TAG_LONG_STR);
        bytes.extend_from_slice(&le(70_000));
        let mut r = TagReader::new(&bytes);
        assert_eq!(r.read_int().unwrap(), -3);
        assert_eq!(r.read_int().unwrap(), 200);
        assert_eq!(r.read_int().unwrap(), -2);
        assert_eq!(r.read_int().unwrap(), 70_000);
        assert_eq!(r.remaining(), 0);
    }

    #[test]
    fn exact_bytes_of_the_basic_items() {
        let mut w = TagWriter::new();
        w.write_int(-2);
        w.write_str(b"ab").unwrap();
        w.write_entity_ptr(ENTITY_PTR_NULL);
        w.end();
        assert_eq!(
            w.into_bytes(),
            vec![
                0x04, 0xfe, 0xff, 0xff, 0xff, 0x07, 2, b'a', b'b', 0x0c, 0xff, 0xff, 0xff, 0xff,
                0x11
            ]
        );
    }

    #[test]
    fn truncated_and_mistyped_items_are_errors_and_unknown_bytes_end_the_list() {
        let bytes = ints(&[7]);
        assert_eq!(
            TagReader::new(&bytes[..3]).read_int(),
            Err(TagError::Truncated)
        );
        assert_eq!(
            TagReader::new(&bytes).read_double(),
            Err(TagError::UnexpectedTag {
                expected: TAG_DOUBLE,
                got: TAG_INT
            })
        );
        for unknown in [0x00, 0x18, 0x42, 0xff] {
            let bytes = [unknown, 7];
            let mut r = TagReader::new(&bytes);
            assert_eq!(r.read_item(), Ok(None));
            assert_eq!(r.position(), 1);
        }
    }

    #[test]
    fn stream_header_digit_selects_width_and_byte_order() {
        let f = StreamFormat::from_header(b"ASM BinaryFile4xyz").unwrap();
        assert_eq!(f, StreamFormat::FUSION);
        let f = StreamFormat::from_header(b"ASM BinaryFile9").unwrap();
        assert_eq!((f.int_width, f.swap), (8, true));
        assert_eq!(f.header_digit(), b'9');
        assert_eq!(StreamFormat::from_header(b"ASM BinaryFile6"), None);
        assert_eq!(StreamFormat::from_header(b"ACIS BinaryFile"), None);
        assert_eq!(StreamFormat::int_width_for_save_option(4), Some(4));
        assert_eq!(StreamFormat::int_width_for_save_option(6), Some(8));
        assert_eq!(StreamFormat::int_width_for_save_option(7), None);
    }

    #[test]
    fn eight_byte_integers_are_sign_extended_and_range_checked() {
        let wide = StreamFormat::from_header_digit(b'8').unwrap();
        let mut w = TagWriter::with_format(wide);
        w.write_int(-2);
        w.write_entity_ptr(3);
        let bytes = w.into_bytes();
        assert_eq!(
            &bytes[..9],
            &[4, 0xfe, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff]
        );
        let mut r = TagReader::with_format(&bytes, wide);
        assert_eq!(r.read_int().unwrap(), -2);
        assert_eq!(r.read_entity_ptr().unwrap(), 3);
        let big = [4, 0, 0, 0, 0x80, 0, 0, 0, 0];
        assert_eq!(
            TagReader::with_format(&big, wide).read_int(),
            Err(TagError::IntOutOfRange)
        );
        let undetermined = StreamFormat {
            int_width: 0,
            swap: false,
        };
        assert_eq!(
            TagReader::with_format(&ints(&[1]), undetermined).read_int(),
            Err(TagError::IntOutOfRange)
        );
    }

    #[test]
    fn swapped_streams_store_values_big_endian() {
        let swapped = StreamFormat::from_header_digit(b'5').unwrap();
        let mut w = TagWriter::with_format(swapped);
        w.write_int(1);
        w.write_double(1.0);
        let bytes = w.into_bytes();
        assert_eq!(&bytes[..5], &[4, 0, 0, 0, 1]);
        assert_eq!(&bytes[5..7], &[6, 0x3f]);
        let mut r = TagReader::with_format(&bytes, swapped);
        assert_eq!(r.read_int().unwrap(), 1);
        assert_eq!(r.read_double().unwrap(), 1.0);
    }

    #[test]
    fn identifiers_split_at_dashes() {
        let mut w = TagWriter::new();
        w.write_identifier(b"a-bc", 1).unwrap();
        w.write_identifier(b"d", 2).unwrap();
        w.write_identifier(b"e-", 1).unwrap();
        assert_eq!(
            w.into_bytes(),
            vec![
                TAG_SUB_ID, 1, b'a', TAG_ID, 2, b'b', b'c', TAG_SUB_ID, 1, b'd', TAG_SUB_ID, 1,
                b'e', TAG_ID, 0
            ]
        );
        let mut w = TagWriter::new();
        assert!(w.write_identifier(&[b'x'; 255], 1).is_ok());
        let mut long = vec![b'x'; 256];
        long.extend_from_slice(b"-y");
        assert_eq!(w.write_identifier(&long, 1), Err(TagError::TokenTooLong));
    }

    #[test]
    fn text_blocks_feed_typed_reads() {
        let block = |text: &[u8]| {
            let mut v = vec![TAG_TEXT];
            v.extend_from_slice(&le(text.len() as i32));
            v.extend_from_slice(text);
            v
        };
        // A blank block is skipped and the binary value read.
        let mut bytes = block(b" \t\r\n");
        bytes.extend(ints(&[7]));
        assert_eq!(TagReader::new(&bytes).read_int().unwrap(), 7);

        // A non-blank block supplies the following values; trailing junk is ignored.
        let mut bytes = block(b" 12abc 3.5 3 abc ");
        bytes.extend(ints(&[8]));
        let mut r = TagReader::new(&bytes);
        assert_eq!(r.read_int().unwrap(), 12);
        assert_eq!(r.read_double().unwrap(), 3.5);
        assert_eq!(r.read_str().unwrap(), b"abc");
        assert_eq!(r.read_int().unwrap(), 8);

        // Whitespace then a zero byte is not blank, and cannot be read.
        let bytes = block(b" \0");
        assert_eq!(TagReader::new(&bytes).read_int(), Err(TagError::BadText));

        // Pointers never come from text.
        let mut bytes = block(b"5");
        bytes.extend_from_slice(&[TAG_ENTITY_PTR, 1, 0, 0, 0]);
        let mut r = TagReader::new(&bytes);
        assert!(r.text_mode().unwrap());
        assert!(r.read_entity_ptr().is_err());
    }

    #[test]
    fn scanning_doubles_follows_c() {
        assert_eq!(scan_double(b"-2.5e1x"), Some((-25.0, 6)));
        assert_eq!(scan_double(b"0x1.8p1"), Some((3.0, 7)));
        assert_eq!(scan_double(b"INFINITY"), Some((f64::INFINITY, 8)));
        assert!(scan_double(b"nan(abc)").unwrap().0.is_nan());
        assert_eq!(scan_double(b"nan(abc)").unwrap().1, 8);
        assert_eq!(scan_double(b"x"), None);
        // Only one sign is accepted.
        assert_eq!(scan_double(b"--5"), None);
        assert_eq!(scan_double(b"+-5"), None);
    }

    #[test]
    fn kept_items_are_written_back_in_canonical_form() {
        let mut input = vec![TAG_SHORT_STR, 1, b'x'];
        input.extend_from_slice(&[TAG_BYTE_ALT, 0x80]);
        input.extend_from_slice(&[TAG_SHORT, 0xfe, 0xff]);
        input.push(TAG_FLOAT);
        input.extend_from_slice(&1.5f32.to_le_bytes());
        input.extend_from_slice(&[TAG_LOGICAL_A, TAG_LOGICAL_B]);
        input.extend_from_slice(&[TAG_ENTITY_PTR, 5, 0, 0, 0]);
        input.extend_from_slice(&[TAG_ID, 3, b'a', b'-', b'b']);
        input.extend_from_slice(&[TAG_SUB_ID, 1, b'c']);
        input.extend_from_slice(&[TAG_TEXT, 2, 0, 0, 0, b'h', b'i']);
        input.push(TAG_VECTOR);
        for d in [1.0f64, 2.0, 3.0] {
            input.extend_from_slice(&d.to_le_bytes());
        }
        input.extend_from_slice(&[TAG_ENUM, 9, 0, 0, 0]);
        input.push(TAG_PARAM_POSITION);
        for d in [0.25f64, 0.5] {
            input.extend_from_slice(&d.to_le_bytes());
        }
        input.push(TAG_INT64);
        input.extend_from_slice(&(-7i64).to_le_bytes());
        input.extend_from_slice(&[TAG_MEDIUM_STR, 3, 0, b'a', b'b', b'c']);
        input.push(TAG_END);

        let back = CustomAttribute::from_bytes(&input).unwrap();
        let CustomAttribute::Unregistered { name, items } = &back else {
            panic!("not kept")
        };
        assert_eq!(name, b"x");
        assert_eq!(items.len(), 14);

        let mut expected = vec![TAG_SHORT_STR, 1, b'x'];
        expected.extend_from_slice(&[TAG_BYTE, 0x80]);
        expected.extend_from_slice(&[TAG_SHORT, 0xfe, 0xff]);
        expected.push(TAG_FLOAT);
        expected.extend_from_slice(&1.5f32.to_le_bytes());
        expected.extend_from_slice(&[TAG_LOGICAL_A, TAG_LOGICAL_B]);
        expected.extend_from_slice(&[TAG_ENTITY_PTR, 5, 0, 0, 0]);
        expected.extend_from_slice(&[TAG_SUB_ID, 1, b'a', TAG_ID, 1, b'b']);
        expected.extend_from_slice(&[TAG_SUB_ID, 1, b'c']);
        expected.extend_from_slice(&[TAG_TEXT, 2, 0, 0, 0, b'h', b'i']);
        expected.push(TAG_VECTOR);
        for d in [1.0f64, 2.0, 3.0] {
            expected.extend_from_slice(&d.to_le_bytes());
        }
        expected.extend_from_slice(&[TAG_INT, 9, 0, 0, 0]);
        expected.push(TAG_PARAM_POSITION);
        for d in [0.25f64, 0.5] {
            expected.extend_from_slice(&d.to_le_bytes());
        }
        expected.push(TAG_INT64);
        expected.extend_from_slice(&(-7i64).to_le_bytes());
        expected.extend_from_slice(&[TAG_SHORT_STR, 3, b'a', b'b', b'c']);
        expected.push(TAG_END);
        assert_eq!(back.to_bytes().unwrap(), expected);
    }

    fn id(name: &[u8]) -> Vec<u8> {
        let mut w = TagWriter::new();
        w.write_identifier(name, 1).unwrap();
        w.into_bytes()
    }

    #[test]
    fn a_named_subtype_reads_its_items_with_the_list_routine() {
        // Its own end outnumbers the starts in its list, so it becomes the text `}` and
        // the subtype's list runs on to the record end, which it consumes.
        let mut bytes = vec![TAG_SHORT_STR, 1, b'x', TAG_SUBTYPE_START];
        bytes.extend(id(b"cone-surface"));
        bytes.extend(ints(&[4]));
        bytes.push(TAG_SUBTYPE_END);
        bytes.extend(ints(&[5]));
        bytes.push(TAG_END);
        bytes.push(TAG_END);
        let back = CustomAttribute::from_bytes(&bytes).unwrap();
        let CustomAttribute::Unregistered { items, .. } = &back else {
            panic!("not kept")
        };
        let [TagItem::Subtype(sub)] = items.as_slice() else {
            panic!("{items:?}")
        };
        assert_eq!(sub.name, b"cone-surface");
        assert_eq!(
            sub.items,
            vec![
                TagItem::Int(4),
                TagItem::Text(b"}".to_vec()),
                TagItem::Int(5)
            ]
        );
        // Written back: start, name, items (the `}` as a text item), end.
        let mut expected = vec![TAG_SHORT_STR, 1, b'x', TAG_SUBTYPE_START];
        expected.extend(id(b"cone-surface"));
        expected.extend(ints(&[4]));
        expected.extend_from_slice(&[TAG_TEXT, 1, 0, 0, 0, b'}']);
        expected.extend(ints(&[5]));
        expected.extend_from_slice(&[TAG_SUBTYPE_END, TAG_END]);
        assert_eq!(back.to_bytes().unwrap(), expected);
    }

    #[test]
    fn an_end_matching_a_start_closes_the_list_and_is_skipped_on_save() {
        let mut bytes = vec![TAG_SHORT_STR, 1, b'x', TAG_SUBTYPE_START];
        bytes.extend(id(b"null"));
        bytes.push(TAG_SUBTYPE_END);
        bytes.push(TAG_SUBTYPE_END);
        bytes.extend(ints(&[9]));
        let mut r = TagReader::new(&bytes);
        let back = CustomAttribute::read(&mut r).unwrap();
        let CustomAttribute::Unregistered { items, .. } = &back else {
            panic!()
        };
        assert_eq!(items, &vec![TagItem::NullSubtype, TagItem::SubtypeEnd]);
        assert_eq!(r.read_int().unwrap(), 9);
        let mut expected = vec![TAG_SHORT_STR, 1, b'x', TAG_SUBTYPE_START];
        expected.extend(id(b"null"));
        expected.extend_from_slice(&[TAG_SUBTYPE_END, TAG_END]);
        assert_eq!(back.to_bytes().unwrap(), expected);
    }

    #[test]
    fn references_index_the_restore_and_renumber_on_save() {
        let mut bytes = vec![TAG_SHORT_STR, 1, b'a', TAG_SUBTYPE_START];
        bytes.extend(id(b"s1"));
        bytes.extend(ints(&[7]));
        bytes.push(TAG_END);
        bytes.push(TAG_END);
        bytes.extend_from_slice(&[TAG_SHORT_STR, 1, b'b', TAG_SUBTYPE_START]);
        bytes.extend(id(b"ref"));
        bytes.extend(ints(&[0]));
        bytes.push(TAG_SUBTYPE_END);
        bytes.push(TAG_END);
        let mut r = TagReader::new(&bytes);
        let first = CustomAttribute::read(&mut r).unwrap();
        let second = CustomAttribute::read(&mut r).unwrap();
        let (
            CustomAttribute::Unregistered { items: a, .. },
            CustomAttribute::Unregistered { items: b, .. },
        ) = (&first, &second)
        else {
            panic!()
        };
        let (TagItem::Subtype(x), TagItem::Subtype(y)) = (&a[0], &b[0]) else {
            panic!()
        };
        assert!(Rc::ptr_eq(x, y));

        // One save: the second occurrence is written as a reference to save index 0.
        let mut w = TagWriter::new();
        first.write(&mut w).unwrap();
        let split = w.as_slice().len();
        second.write(&mut w).unwrap();
        let mut expected = vec![TAG_SHORT_STR, 1, b'b', TAG_SUBTYPE_START];
        expected.extend(id(b"ref"));
        expected.extend(ints(&[0]));
        expected.extend_from_slice(&[TAG_SUBTYPE_END, TAG_END]);
        assert_eq!(&w.as_slice()[split..], &expected[..]);

        // A reference past the table fails the load.
        let mut bad = vec![TAG_SHORT_STR, 1, b'c', TAG_SUBTYPE_START];
        bad.extend(id(b"ref"));
        bad.extend(ints(&[3]));
        bad.extend_from_slice(&[TAG_SUBTYPE_END, TAG_END]);
        assert_eq!(
            CustomAttribute::from_bytes(&bad),
            Err(TagError::BadSubtypeRef(3))
        );
        // A null subtype without its end byte fails too.
        let mut open = vec![TAG_SHORT_STR, 1, b'c', TAG_SUBTYPE_START];
        open.extend(id(b"null"));
        open.extend(ints(&[1]));
        assert_eq!(
            CustomAttribute::from_bytes(&open),
            Err(TagError::MissingSubtypeEnd)
        );
    }

    #[test]
    fn an_unknown_byte_completes_a_kept_record() {
        let mut bytes = vec![TAG_SHORT_STR, 1, b'x', TAG_INT, 1, 0, 0, 0, 0x42];
        bytes.extend(ints(&[2]));
        let mut r = TagReader::new(&bytes);
        let back = CustomAttribute::read(&mut r).unwrap();
        assert_eq!(
            back,
            CustomAttribute::Unregistered {
                name: b"x".to_vec(),
                items: vec![TagItem::Int(1)]
            }
        );
        // The next record starts after the unknown byte.
        assert_eq!(r.read_int().unwrap(), 2);
        assert_eq!(*back.to_bytes().unwrap().last().unwrap(), TAG_END);
    }

    fn thread_face_sample() -> CustomAttribute {
        CustomAttribute::Feature(FeatureAttribDef::new(FeaturePayload::ThreadFace(
            ThreadFaceData {
                base: FeatureData::new(303, 0x200000, 0x76d, 6),
                bottom_point: Point3::new(0.0, 0.0, 0.15),
                end_point: Point3::new(0.0, 0.0, -1.165),
                start_offset_point: Point3::ORIGIN,
                local_offset_flag: 0,
            },
        )))
    }

    #[test]
    fn feature_record_layout_writes_outer_then_inner_version() {
        let bytes = thread_face_sample().to_bytes().unwrap();
        let mut r = TagReader::new(&bytes);
        assert_eq!(r.read_str().unwrap(), FEATURE_ATTRIB_DEF.as_bytes());
        assert_eq!(r.read_int().unwrap(), 2);
        assert_eq!(r.read_int().unwrap(), 2);
        assert_eq!(r.read_str().unwrap(), PAYLOAD_THREAD_FACE_DATA.as_bytes());
        assert_eq!(r.read_int().unwrap(), 3);
        assert_eq!(r.read_int().unwrap(), 303);
        assert_eq!(r.read_int().unwrap(), 0x200000);
        // Operation type comes before face tag type.
        assert_eq!(r.read_int().unwrap(), 6);
        assert_eq!(r.read_int().unwrap(), 0x76d);
        assert_eq!(r.read_position().unwrap().z, 0.15);
        assert_eq!(r.read_position().unwrap().z, -1.165);
        r.read_position().unwrap();
        assert_eq!(r.read_int().unwrap(), 0);
        assert_eq!(r.peek_tag(), Some(TAG_END));
        assert_eq!(r.remaining(), 1);
    }

    #[test]
    fn records_round_trip_byte_for_byte() {
        let mut pattern = PatternAttribDef::new(5);
        pattern.pattern_type = 0x800;
        pattern.insert_if_absent(PatternEntry {
            pattern_id: 2,
            face_association_id: 7,
            occurrence_ids: vec![3, 3, 4],
        });
        let generic = GenericTagAttribDef {
            shared_string: Some(GENERIC_TAG_SHARED_STRING.as_bytes().to_vec()),
            tag_info: vec![TagData::new(b"4", 0, vec![313], 0)].into(),
            ..Default::default()
        };
        let mut user = UserDefinedData::default();
        user.set_user_name(b"bracket");
        for attribute in [
            thread_face_sample(),
            CustomAttribute::Feature(FeatureAttribDef::new(FeaturePayload::ThreadFeature(
                ThreadFeatureData {
                    major_diameter: 0.6,
                    taper_angle: 0.03,
                    external: false,
                    ..Default::default()
                },
            ))),
            CustomAttribute::Feature(FeatureAttribDef::new(FeaturePayload::UserDefined(user))),
            CustomAttribute::Pattern(pattern),
            CustomAttribute::Material(MaterialAttribDef::new(b"PrismMaterial-018")),
            CustomAttribute::GenericTag(generic),
            CustomAttribute::Timestamp(TimestampAttribDef { stamp: 12345 }),
            CustomAttribute::Tracked(TrackedAttribDef { tag_id: 77 }),
        ] {
            let bytes = attribute.to_bytes().unwrap();
            let back = CustomAttribute::from_bytes(&bytes).unwrap();
            assert_eq!(back, attribute);
            assert_eq!(back.to_bytes().unwrap(), bytes);
        }
    }

    #[test]
    fn feature_payload_without_version_item_is_upgraded_on_rewrite() {
        // Outer version 1: no payload version item.
        let mut w = TagWriter::new();
        w.write_str(FEATURE_ATTRIB_DEF.as_bytes()).unwrap();
        w.write_int(1);
        w.write_int(1);
        w.write_str(PAYLOAD_FEATURE_DATA.as_bytes()).unwrap();
        w.write_raw_ints(&[12, 1, 1, 4]);
        w.end();
        let back = CustomAttribute::from_bytes(w.as_slice()).unwrap();
        let CustomAttribute::Feature(def) = &back else {
            panic!("not a feature tag")
        };
        assert_eq!(def.version, 2);
        let FeaturePayload::Feature(data) = &def.payload else {
            panic!("wrong payload")
        };
        assert_eq!(data.version, 1);
        assert_eq!(data.face_tag_type, 4);
        assert!(data.is_lateral_face());
        let rewritten = back.to_bytes().unwrap();
        let mut r = TagReader::new(&rewritten);
        r.read_str().unwrap();
        assert_eq!(r.read_int().unwrap(), 2);
        assert_eq!(r.read_int().unwrap(), 2);
        r.read_str().unwrap();
        assert_eq!(r.read_int().unwrap(), 3);
    }

    #[test]
    fn outer_version_not_inner_selects_the_payload_layout() {
        // Outer 2, inner 1: the payload version item is present.
        let mut w = TagWriter::new();
        w.write_str(FEATURE_ATTRIB_DEF.as_bytes()).unwrap();
        w.write_int(2);
        w.write_int(1);
        w.write_str(PAYLOAD_FEATURE_DATA.as_bytes()).unwrap();
        w.write_raw_ints(&[3, 9, 1, 2, 3]);
        w.end();
        let CustomAttribute::Feature(def) = CustomAttribute::from_bytes(w.as_slice()).unwrap()
        else {
            panic!()
        };
        let FeaturePayload::Feature(data) = def.payload else {
            panic!()
        };
        assert_eq!(
            (data.feature_id, data.operation_type, data.face_tag_type),
            (9, 2, 3)
        );
    }

    #[test]
    fn thread_face_below_version_3_stops_after_two_points() {
        let mut w = TagWriter::new();
        w.write_raw_ints(&[2, 303, 0x200000, 6, 0x76d]);
        w.write_position(Point3::new(0.0, 0.0, 0.15));
        w.write_position(Point3::new(0.0, 0.0, -1.165));
        let bytes = w.into_bytes();
        let mut d = ThreadFaceData::default();
        let mut r = TagReader::new(&bytes);
        d.restore(&mut r, 2).unwrap();
        assert_eq!(r.remaining(), 0);
        assert_eq!(d.base.version, 3);
        assert_eq!(d.end_point.z, -1.165);
    }

    #[test]
    fn thread_feature_flags_are_true_only_for_one_and_taper_needs_version_3() {
        let mut w = TagWriter::new();
        w.write_raw_ints(&[2, -1, 0x200000, 6, 0x76e]);
        for _ in 0..3 {
            w.write_position(Point3::ORIGIN);
        }
        w.write_raw_ints(&[1, 2]);
        for d in [0.6, 0.55, 0.5] {
            w.write_double(d);
        }
        let bytes = w.into_bytes();
        let mut d = ThreadFeatureData::default();
        let mut r = TagReader::new(&bytes);
        d.restore(&mut r, 2).unwrap();
        assert_eq!(r.remaining(), 0);
        assert!(d.full_length);
        assert!(!d.external);
        assert_eq!(d.minor_diameter, 0.5);
        assert_eq!(d.taper_angle, 0.0);
    }

    #[test]
    fn unknown_payload_type_rejects_the_record() {
        let mut w = TagWriter::new();
        w.write_str(FEATURE_ATTRIB_DEF.as_bytes()).unwrap();
        w.write_int(2);
        w.write_int(2);
        w.write_str(b"mystery_data").unwrap();
        w.end();
        assert_eq!(
            CustomAttribute::from_bytes(w.as_slice()),
            Err(TagError::UnknownPayload(b"mystery_data".to_vec()))
        );
    }

    #[test]
    fn user_name_flag_any_nonzero_reads_a_string_and_zero_keeps_the_name() {
        let mut w = TagWriter::new();
        w.write_int(2);
        w.write_str(b"bob").unwrap();
        w.write_int(0);
        let bytes = w.into_bytes();
        let mut r = TagReader::new(&bytes);
        let mut d = UserDefinedData::default();
        d.restore(&mut r).unwrap();
        d.restore(&mut r).unwrap();
        assert_eq!(d.user_name.as_deref(), Some(&b"bob"[..]));
        d.set_user_name(b"");
        assert_eq!(d.user_name.as_deref(), Some(&b"bob"[..]));
    }

    #[test]
    fn pattern_restore_keeps_duplicate_ids_first_entry_wins_and_version_is_kept() {
        let mut w = TagWriter::new();
        w.write_raw_ints(&[5, 0x400, 3]);
        w.write_raw_ints(&[1, 10, 3, 1, 2, 1]);
        w.write_raw_ints(&[1, 20, 0]);
        w.write_raw_ints(&[0, 30, -1]);
        let bytes = w.into_bytes();
        let mut r = TagReader::new(&bytes);
        let def = PatternAttribDef::restore(&mut r).unwrap();
        assert_eq!(r.remaining(), 0);
        assert_eq!(def.version, 5);
        assert_eq!(def.face_association_id(1), Some(10));
        assert_eq!(def.entry(1).unwrap().occurrence_ids, vec![1, 2, 1]);
        assert!(def.entry(0).unwrap().occurrence_ids.is_empty());
        // Saved in ascending pattern-id order with the version as read.
        let mut out = TagWriter::new();
        def.save(&mut out);
        let mut r = TagReader::new(out.as_slice());
        assert_eq!(r.read_int().unwrap(), 5);
        r.read_int().unwrap();
        assert_eq!(r.read_int().unwrap(), 2);
        assert_eq!(r.read_int().unwrap(), 0);
    }

    #[test]
    fn material_tag_writes_outer_version_1_and_no_inner_version() {
        let bytes = CustomAttribute::Material(MaterialAttribDef::new(b"G"))
            .to_bytes()
            .unwrap();
        let mut r = TagReader::new(&bytes);
        assert_eq!(r.read_str().unwrap(), MATERIAL_ATTRIB_DEF.as_bytes());
        assert_eq!(r.read_int().unwrap(), 1);
        assert_eq!(r.read_str().unwrap(), b"G");
        assert_eq!(r.remaining(), 1);
    }

    #[test]
    fn material_tag_without_guid_cannot_be_saved_and_empty_guid_is_kept() {
        assert_eq!(
            CustomAttribute::Material(MaterialAttribDef::default()).to_bytes(),
            Err(TagError::MissingString)
        );
        let bytes = CustomAttribute::Material(MaterialAttribDef::new(b""))
            .to_bytes()
            .unwrap();
        let CustomAttribute::Material(m) = CustomAttribute::from_bytes(&bytes).unwrap() else {
            panic!()
        };
        assert_eq!(m.guid.as_deref(), Some(&b""[..]));
    }

    #[test]
    fn naming_tag_sample_record_decodes() {
        let mut w = TagWriter::new();
        w.write_str(GENERIC_TAG_ATTRIB_DEF.as_bytes()).unwrap();
        w.write_int(3);
        w.write_int(3);
        w.write_int(-1);
        w.write_str(GENERIC_TAG_SHARED_STRING.as_bytes()).unwrap();
        w.write_raw_ints(&[1, 1]);
        w.write_str(b"4").unwrap();
        w.write_raw_ints(&[0, 1, 313, 0]);
        w.end();
        let bytes = w.into_bytes();
        let back = CustomAttribute::from_bytes(&bytes).unwrap();
        let CustomAttribute::GenericTag(def) = &back else {
            panic!()
        };
        assert_eq!(def.base_tag_id, -1);
        assert_eq!(def.tag_info[0].primary_id, b"4");
        assert_eq!(def.tag_info[0].operation_ids, vec![313]);
        assert_eq!(back.to_bytes().unwrap(), bytes);
    }

    #[test]
    fn naming_tag_keeps_the_base_literal_and_generates_only_when_missing() {
        let mut def = GenericTagAttribDef::default();
        assert_eq!(
            def.shared_string_for_save(),
            GENERIC_TAG_SHARED_STRING.as_bytes()
        );
        def.shared_string = Some(TAG_BASE_SHARED_STRING.as_bytes().to_vec());
        let bytes = CustomAttribute::GenericTag(def.clone()).to_bytes().unwrap();
        let CustomAttribute::GenericTag(back) = CustomAttribute::from_bytes(&bytes).unwrap() else {
            panic!()
        };
        assert_eq!(
            back.shared_string.as_deref(),
            Some(TAG_BASE_SHARED_STRING.as_bytes())
        );
        def.shared_string = Some(Vec::new());
        def.generate_shared_string();
        assert_eq!(
            def.shared_string.as_deref(),
            Some(GENERIC_TAG_SHARED_STRING.as_bytes())
        );
    }

    #[test]
    fn naming_tag_version_1_double_primary_id_is_rewritten_as_text() {
        let mut w = TagWriter::new();
        w.write_str(GENERIC_TAG_ATTRIB_DEF.as_bytes()).unwrap();
        w.write_int(1);
        w.write_int(1);
        w.write_int(-1);
        w.write_str(TAG_BASE_SHARED_STRING.as_bytes()).unwrap();
        w.write_int(1);
        w.write_double(4.75);
        w.write_raw_ints(&[0, 1, 313, 99]);
        w.end();
        let back = CustomAttribute::from_bytes(w.as_slice()).unwrap();
        let CustomAttribute::GenericTag(def) = &back else {
            panic!()
        };
        assert_eq!(def.version, 3);
        assert_eq!(def.tag_info[0].primary_id, b"4");
        assert_eq!(def.tag_info[0].primary_id_len, 1);
        assert_eq!(def.tag_info[0].approach_id, 0);
        let rewritten = back.to_bytes().unwrap();
        let mut r = TagReader::new(&rewritten);
        r.read_str().unwrap();
        assert_eq!(r.read_int().unwrap(), 3);
        r.read_int().unwrap();
        r.read_int().unwrap();
        r.read_str().unwrap();
        r.read_int().unwrap();
        assert_eq!(r.read_int().unwrap(), 1);
        assert_eq!(r.read_str().unwrap(), b"4");
    }

    #[test]
    fn naming_entry_length_prefix_rules() {
        // Shorter: exactly that many bytes, and no approach id below version 3.
        let mut w = TagWriter::new();
        w.write_int(2);
        w.write_str(b"abcdef").unwrap();
        w.write_raw_ints(&[5, 0]);
        let bytes = w.into_bytes();
        let mut r = TagReader::new(&bytes);
        let tag = TagData::restore(&mut r, 2).unwrap();
        assert_eq!(r.remaining(), 0);
        assert_eq!(tag.primary_id, b"ab");
        assert_eq!(tag.secondary_id, 5);

        // Longer: the string is kept and the stored length written back as it was.
        let mut w = TagWriter::new();
        w.write_int(10);
        w.write_str(&[b'a', 0xff]).unwrap();
        w.write_raw_ints(&[0, 0, 4]);
        let bytes = w.into_bytes();
        let tag = TagData::restore(&mut TagReader::new(&bytes), 3).unwrap();
        assert_eq!(tag.primary_id, vec![b'a', 0xff]);
        assert_eq!(tag.primary_id_len, 10);
        let mut out = TagWriter::new();
        tag.save(&mut out).unwrap();
        assert_eq!(out.into_bytes(), bytes);

        // Negative length and negative operation count fail the load.
        let bytes = ints(&[-1]);
        assert_eq!(
            TagData::restore(&mut TagReader::new(&bytes), 3),
            Err(TagError::NegativeCount)
        );
        let mut w = TagWriter::new();
        w.write_int(1);
        w.write_str(b"a").unwrap();
        w.write_raw_ints(&[0, -1]);
        assert_eq!(
            TagData::restore(&mut TagReader::new(w.as_slice()), 3),
            Err(TagError::NegativeCount)
        );
    }

    #[test]
    fn negative_naming_entry_count_fails_the_load() {
        let mut w = TagWriter::new();
        w.write_str(GENERIC_TAG_ATTRIB_DEF.as_bytes()).unwrap();
        w.write_raw_ints(&[3, 3, -1]);
        w.write_str(b"s").unwrap();
        w.write_int(-1);
        w.end();
        assert_eq!(
            CustomAttribute::from_bytes(w.as_slice()),
            Err(TagError::NegativeCount)
        );
    }

    #[test]
    fn double_primary_id_conversion() {
        assert_eq!(double_to_primary_id(4.75), 4);
        assert_eq!(double_to_primary_id(-4.75), -4);
        let two_63 = 9_223_372_036_854_775_808.0;
        assert_eq!(double_to_primary_id(two_63), i64::MIN);
        assert_eq!(double_to_primary_id(two_63 * 1.5), i64::MIN + (1i64 << 62));
        assert_eq!(double_to_primary_id(f64::NAN), i64::MIN);
        assert_eq!(double_to_primary_id(f64::NEG_INFINITY), i64::MIN);
        assert_eq!(double_to_primary_id(two_63 * 4.0), i64::MIN);
    }

    /// A recipe stream over bytes: values little-endian, bytes as they are.
    #[derive(Default)]
    struct ByteRecipe {
        bytes: Vec<u8>,
        pos: usize,
        version: u32,
    }

    impl IRecipeStream for ByteRecipe {
        fn read_int(&mut self, value: &mut i32) {
            if let Some(b) = self.bytes.get(self.pos..self.pos + 4) {
                *value = i32::from_le_bytes([b[0], b[1], b[2], b[3]]);
                self.pos += 4;
            }
        }
        fn write_int(&mut self, value: i32) {
            self.bytes.extend_from_slice(&value.to_le_bytes());
        }
        fn read_bytes(&mut self, buf: &mut [u8]) -> bool {
            match self.bytes.get(self.pos..self.pos + buf.len()) {
                Some(b) => {
                    buf.copy_from_slice(b);
                    self.pos += buf.len();
                    true
                }
                None => false,
            }
        }
        fn write_bytes(&mut self, bytes: &[u8]) -> bool {
            self.bytes.extend_from_slice(bytes);
            true
        }
        fn version(&self) -> u32 {
            self.version
        }
    }

    #[test]
    fn recipe_form_always_writes_the_approach_id_and_reads_it_from_version_3() {
        let tag = TagData::new(b"17", 2, vec![5, 6], 9);
        let mut out = ByteRecipe::default();
        tag.save_recipe(&mut out);
        assert_eq!(out.bytes.len(), 4 + 2 + 4 + 4 + 8 + 4);
        let mut v3 = ByteRecipe {
            bytes: out.bytes.clone(),
            version: 3,
            ..Default::default()
        };
        let mut back = TagData::default();
        back.restore_recipe(&mut v3);
        assert_eq!(back, tag);
        let mut v2 = ByteRecipe {
            bytes: out.bytes,
            version: 2,
            ..Default::default()
        };
        let mut old = TagData::default();
        old.restore_recipe(&mut v2);
        assert_eq!(old.approach_id, 0);
        assert_eq!(v2.pos, 4 + 2 + 4 + 4 + 8);
        let mut negative = ByteRecipe {
            bytes: vec![0xff, 0xff, 0xff, 0xff, 1, 0, 0, 0, 0, 0, 0, 0],
            ..Default::default()
        };
        let mut empty = TagData::new(b"x", 0, vec![4], 0);
        empty.restore_recipe(&mut negative);
        assert!(empty.primary_id.is_empty());
        assert!(empty.operation_ids.is_empty());
        assert_eq!(empty.secondary_id, 1);
    }

    #[test]
    fn naming_entries_match_through_a_shared_reparent_operation_id() {
        let a = TagData::new(b"3", 1, vec![10, 987_654], 0);
        let b = TagData::new(b"3", 1, vec![30, 987_654], 0);
        let c = TagData::new(b"3", 1, vec![30, -987_654], 0);
        assert_ne!(a, b);
        {
            let _scope = ReparentOperationIdsScope::new(&BTreeSet::from([987_654]));
            assert!(TagData::has_reparent_operation_ids());
            assert_eq!(a, b);
            assert_ne!(a, c);
        }
        assert!(!TagData::has_reparent_operation_ids());
        assert_ne!(a, b);
    }

    #[test]
    fn naming_entry_order_and_edits() {
        let a = TagData::new(b"12", 0, vec![], 0);
        let b = TagData::new(b"3", 9, vec![], 0);
        assert!(b.less_than(&a));
        assert!(a.greater_than(&b));
        assert!(!a.less_than(&a) && !a.greater_than(&a));
        let hi = TagData::new(&[0x80], 0, vec![], 0);
        let lo = TagData::new(b"1", 0, vec![], 0);
        assert!(hi.less_than(&lo));
        let mut ops = TagData::new(b"1", 0, vec![1], 0);
        let more = TagData::new(b"1", 0, vec![1, 0], 0);
        assert!(ops.less_than(&more));

        ops.set_operation_id(&[4, -7, 4]);
        ops.prepend_operation_id(9);
        assert_eq!(ops.get_operation_ids(), &[4, -7, 4, 9]);
        ops.strip_operation_id(4);
        assert_eq!(ops.get_operation_ids(), &[-7, 4, 9]);
        ops.update_operation_id(4, 5);
        ops.update_operation_ids(&BTreeMap::from([(7, 70), (9, 90)]));
        assert_eq!(ops.get_operation_ids(), &[-70, 5, 90]);
        ops.update_primary_id(b"2", b"x");
        assert_eq!(ops.get_primary_id(), b"1");
        ops.update_primary_id_pairs(&[
            (b"1".to_vec(), b"44".to_vec()),
            (b"1".to_vec(), b"z".to_vec()),
        ]);
        assert_eq!(ops.get_primary_id(), b"44");
        assert_eq!(ops.primary_id_len, 2);
    }

    #[test]
    fn timestamp_stamp_conversions() {
        let two_63 = 9_223_372_036_854_775_808.0f64;
        assert_eq!(double_to_stamp(4.9), 4);
        assert_eq!(double_to_stamp(-5.0), u64::MAX - 4);
        assert_eq!(double_to_stamp(two_63), 1 << 63);
        assert_eq!(double_to_stamp(two_63 * 1.5), 3 << 62);
        assert_eq!(double_to_stamp(f64::NAN), 1 << 63);
        assert_eq!(double_to_stamp(f64::INFINITY), 1 << 63);
        assert_eq!(double_to_stamp(two_63 * 2.0), 1 << 63);
        assert_eq!(double_to_stamp(-two_63 * 2.0), 1 << 63);
        assert_eq!(stamp_to_double(4), 4.0);
        // −5 comes back as 2⁶⁴ − 5 rounded: 2⁶⁴.
        assert_eq!(stamp_to_double(u64::MAX - 4), 18_446_744_073_709_551_616.0);
        assert_eq!(stamp_to_double(1 << 63), two_63);
    }

    #[test]
    fn timestamp_and_tracked_records_ignore_the_stored_outer_version() {
        let mut w = TagWriter::new();
        w.write_str(TIMESTAMP_ATTRIB_DEF.as_bytes()).unwrap();
        w.write_int(7);
        w.write_double(-5.5);
        w.write_int(99);
        w.end();
        let back = CustomAttribute::from_bytes(w.as_slice()).unwrap();
        assert_eq!(
            back,
            CustomAttribute::Timestamp(TimestampAttribDef {
                stamp: u64::MAX - 4
            })
        );
        let rewritten = back.to_bytes().unwrap();
        let mut r = TagReader::new(&rewritten);
        r.read_str().unwrap();
        assert_eq!(r.read_int().unwrap(), 1);

        let mut w = TagWriter::new();
        w.write_str(TRACKED_ATTRIB_DEF.as_bytes()).unwrap();
        w.write_raw_ints(&[4, 31]);
        w.end();
        assert_eq!(
            CustomAttribute::from_bytes(w.as_slice()).unwrap(),
            CustomAttribute::Tracked(TrackedAttribDef { tag_id: 31 })
        );
        assert_eq!(TrackedAttribDef::default().tag_id, -1);
    }

    #[test]
    fn association_tags_have_no_stream_form() {
        let a = CustomAttribute::Association(AssociationAttribDef::new([1, 2, 3, 4]));
        assert!(!a.savable());
        assert_eq!(a.outer_version(), None);
        assert_eq!(a.to_bytes(), Err(TagError::NotSavable));
        assert_eq!(AssociationAttribDef::with_version(3).values, [-1; 4]);
        // Its name read from a body is just an unregistered record.
        let mut w = TagWriter::new();
        w.write_str(ASSOCIATION_ATTRIB_DEF.as_bytes()).unwrap();
        w.write_int(0);
        w.end();
        assert!(matches!(
            CustomAttribute::from_bytes(w.as_slice()).unwrap(),
            CustomAttribute::Unregistered { .. }
        ));
    }

    #[test]
    fn unregistered_attribute_survives_load_and_save_unchanged() {
        let mut w = TagWriter::new();
        w.write_str(b"sketch_attrib_def").unwrap();
        w.write_int(4);
        w.write_entity_ptr(12);
        w.write_str(b"payload").unwrap();
        w.write_double(1.5);
        w.write_identifier(b"edge", 1).unwrap();
        w.end();
        let bytes = w.into_bytes();
        let back = CustomAttribute::from_bytes(&bytes).unwrap();
        assert_eq!(back.type_name(), b"sketch_attrib_def");
        assert_eq!(back.outer_version(), None);
        assert_eq!(back.to_bytes().unwrap(), bytes);
    }

    #[test]
    fn surplus_items_after_a_registered_reader_are_dropped() {
        let mut w = TagWriter::new();
        w.write_str(MATERIAL_ATTRIB_DEF.as_bytes()).unwrap();
        w.write_int(1);
        w.write_str(b"G").unwrap();
        w.write_int(77);
        w.end();
        w.write_int(5);
        let bytes = w.into_bytes();
        let mut r = TagReader::new(&bytes);
        let back = CustomAttribute::read(&mut r).unwrap();
        assert_eq!(r.read_int().unwrap(), 5);
        assert_eq!(
            back,
            CustomAttribute::Material(MaterialAttribDef::new(b"G"))
        );
    }

    #[test]
    fn a_record_must_start_with_a_name_and_end_with_an_end_byte() {
        let mut w = TagWriter::new();
        w.write_int(0);
        w.write_int(8);
        w.end();
        assert_eq!(
            CustomAttribute::from_bytes(w.as_slice()),
            Err(TagError::UnexpectedTag {
                expected: TAG_SHORT_STR,
                got: TAG_INT
            })
        );
        let mut w = TagWriter::new();
        w.write_str(b"x").unwrap();
        w.write_int(8);
        assert_eq!(
            CustomAttribute::from_bytes(w.as_slice()),
            Err(TagError::MissingEnd)
        );
    }

    impl TagWriter {
        fn write_raw_ints(&mut self, values: &[i32]) {
            values.iter().for_each(|v| self.write_int(*v));
        }
    }

    #[test]
    fn naming_definition_accessors_follow_the_first_entry() {
        assert_eq!(GenericTagAttribDef::name(), "generic_tag_attrib_def");
        assert_eq!(
            GenericTagAttribDef::get_latest_version(),
            GENERIC_TAG_ATTRIB_DEF_VERSION
        );
        let mut d = GenericTagAttribDef::default();
        assert_eq!(d.check_sum(), GENERIC_TAG_ATTRIB_DEF_VERSION - 1);
        d.base_tag_id = i32::MAX;
        assert_eq!(
            d.check_sum(),
            i32::MAX.wrapping_add(GENERIC_TAG_ATTRIB_DEF_VERSION)
        );
        assert!(d.get_first_primary_id().is_empty());
        let (mut p, mut s, mut a, mut o) = (b"keep".to_vec(), 5, 6, vec![7]);
        d.get_first_ids(&mut p, &mut s, &mut a, &mut o);
        assert_eq!(
            (p.as_slice(), s, a, o.as_slice()),
            (&b"keep"[..], -1, 6, &[7][..])
        );
        d.set_tag_info(TagInfo::from(vec![
            TagData::new(b"12", 3, vec![1, 2], 4),
            TagData::new(b"13", 9, vec![], 0),
        ]));
        assert_eq!(d.get_first_primary_id(), b"12");
        d.get_first_ids(&mut p, &mut s, &mut a, &mut o);
        assert_eq!(
            (p.as_slice(), s, a, o.as_slice()),
            (&b"12"[..], 3, 4, &[1, 2][..])
        );
        assert!(!d.prepend_operation_id(0, false));
        assert!(d.prepend_operation_id(5, true));
        assert_eq!(d.get_tag_info()[1].operation_ids, vec![-5]);
    }

    #[test]
    fn the_naming_reader_serves_every_registered_name_and_reports_restores() {
        let def = GenericTagAttribDef {
            tag_info: TagInfo::from(vec![TagData::new(b"5", 1, vec![2], 0)]),
            shared_string: Some(GENERIC_TAG_SHARED_STRING.as_bytes().to_vec()),
            ..GenericTagAttribDef::default()
        };
        let bytes = CustomAttribute::GenericTag(def.clone()).to_bytes().unwrap();
        let mut own_name = TagWriter::new();
        own_name
            .write_str(GENERIC_TAG_ATTRIB_DEF.as_bytes())
            .unwrap();
        let body = &bytes[own_name.into_bytes().len()..];
        let alias = b"naming_alias_for_test";
        let mut aliased = TagWriter::new();
        aliased.write_str(alias).unwrap();
        let mut aliased = aliased.into_bytes();
        aliased.extend_from_slice(body);
        assert!(matches!(
            CustomAttribute::from_bytes(&aliased).unwrap(),
            CustomAttribute::Unregistered { .. }
        ));
        GenericTagAttribDefSavres::set_savres_def(alias);
        assert!(GenericTagAttribDefSavres::is_registered(alias));
        assert_eq!(
            CustomAttribute::from_bytes(&aliased).unwrap(),
            CustomAttribute::GenericTag(def.clone())
        );

        #[derive(Default)]
        struct Seen(Vec<(u64, bool)>);
        impl crate::topology::TagNotifications for Seen {
            fn naming_added(&mut self, entity: u64, tag: Option<&GenericTagAttribDef>) {
                self.0.push((entity, tag.is_some()));
            }
        }
        let mut seen = Seen::default();
        let mut payload = TagWriter::new();
        def.save(&mut payload).unwrap();
        let payload = payload.into_bytes();
        let mut r = TagReader::new(&payload);
        assert_eq!(
            GenericTagAttribDefSavres::restore(
                &mut r,
                GENERIC_TAG_ATTRIB_DEF_VERSION,
                None,
                &mut seen
            )
            .unwrap(),
            None
        );
        assert_eq!(r.remaining(), payload.len());
        let mut r = TagReader::new(&payload);
        let back = GenericTagAttribDefSavres::restore(
            &mut r,
            GENERIC_TAG_ATTRIB_DEF_VERSION,
            Some(9),
            &mut seen,
        )
        .unwrap();
        assert_eq!(back, Some(def.clone()));
        assert_eq!(seen.0, vec![(9, true)]);

        let mut w = TagWriter::new();
        let material = CustomAttribute::Material(MaterialAttribDef::new(b"G"));
        assert!(!GenericTagAttribDefSavres::save(&material, &mut w).unwrap());
        assert!(w.as_slice().is_empty());
        assert!(
            GenericTagAttribDefSavres::save(&CustomAttribute::GenericTag(def), &mut w).unwrap()
        );
        assert_eq!(w.into_bytes(), payload);
    }
}
