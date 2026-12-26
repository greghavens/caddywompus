//! A minimal proto3 wire-format codec for the extension-data payloads (§5): varints,
//! 64-bit doubles, length-delimited strings, bytes, nested messages and packed arrays.
//!
//! Proto3 rules followed by the writer: a scalar field holding its default (0, false,
//! empty) is not written unless the field is `optional` (explicit presence), and fields
//! are written in field-number order by the message encoders.

use crate::error::{Result, TranslatorError};

/// Wire type 0: varint.
pub const VARINT: u8 = 0;
/// Wire type 1: 64-bit.
pub const FIXED64: u8 = 1;
/// Wire type 2: length-delimited.
pub const LEN: u8 = 2;
/// Wire type 5: 32-bit.
pub const FIXED32: u8 = 5;

/// A message writer.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Writer {
    buf: Vec<u8>,
}

impl Writer {
    /// An empty writer.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The encoded bytes.
    #[must_use]
    pub fn finish(self) -> Vec<u8> {
        self.buf
    }

    fn varint(&mut self, mut v: u64) {
        while v >= 0x80 {
            self.buf.push((v as u8 & 0x7f) | 0x80);
            v >>= 7;
        }
        self.buf.push(v as u8);
    }

    fn tag(&mut self, field: u32, wire: u8) {
        self.varint((u64::from(field) << 3) | u64::from(wire));
    }

    /// A `uint32`/`uint64`/enum field, skipped when zero.
    pub fn uint(&mut self, field: u32, v: u64) {
        if v != 0 {
            self.uint_always(field, v);
        }
    }

    /// A varint field written even when zero (explicit presence).
    pub fn uint_always(&mut self, field: u32, v: u64) {
        self.tag(field, VARINT);
        self.varint(v);
    }

    /// An `int32` field (negative values sign-extend to ten bytes), skipped when zero.
    pub fn int32(&mut self, field: u32, v: i32) {
        if v != 0 {
            self.int32_always(field, v);
        }
    }

    /// An `int32` field written even when zero.
    pub fn int32_always(&mut self, field: u32, v: i32) {
        self.tag(field, VARINT);
        self.varint(i64::from(v) as u64);
    }

    /// A `bool` field, skipped when false.
    pub fn boolean(&mut self, field: u32, v: bool) {
        if v {
            self.uint_always(field, 1);
        }
    }

    /// A `bool` field written even when false.
    pub fn boolean_always(&mut self, field: u32, v: bool) {
        self.uint_always(field, u64::from(v));
    }

    /// A `double` field, skipped when +0.0.
    pub fn double(&mut self, field: u32, v: f64) {
        if v.to_bits() != 0 {
            self.double_always(field, v);
        }
    }

    /// A `double` field written even when zero.
    pub fn double_always(&mut self, field: u32, v: f64) {
        self.tag(field, FIXED64);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    /// A `string` field, skipped when empty.
    pub fn string(&mut self, field: u32, v: &str) {
        if !v.is_empty() {
            self.bytes_always(field, v.as_bytes());
        }
    }

    /// A `bytes` field, skipped when empty.
    pub fn bytes(&mut self, field: u32, v: &[u8]) {
        if !v.is_empty() {
            self.bytes_always(field, v);
        }
    }

    /// A length-delimited field written even when empty (repeated elements, messages).
    pub fn bytes_always(&mut self, field: u32, v: &[u8]) {
        self.tag(field, LEN);
        self.varint(v.len() as u64);
        self.buf.extend_from_slice(v);
    }

    /// A nested message (always written: presence is the point of a message field).
    pub fn message(&mut self, field: u32, m: &[u8]) {
        self.bytes_always(field, m);
    }

    /// A packed repeated varint field, skipped when empty.
    pub fn packed_uint(&mut self, field: u32, vs: &[u64]) {
        if vs.is_empty() {
            return;
        }
        let mut inner = Writer::new();
        for &v in vs {
            inner.varint(v);
        }
        self.bytes_always(field, &inner.buf);
    }

    /// A packed repeated double field, skipped when empty.
    pub fn packed_double(&mut self, field: u32, vs: &[f64]) {
        if vs.is_empty() {
            return;
        }
        let mut b = Vec::with_capacity(vs.len() * 8);
        for v in vs {
            b.extend_from_slice(&v.to_le_bytes());
        }
        self.bytes_always(field, &b);
    }
}

/// One decoded field value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Value<'a> {
    /// Wire type 0.
    Varint(u64),
    /// Wire type 1.
    Fixed64(u64),
    /// Wire type 2.
    Len(&'a [u8]),
    /// Wire type 5.
    Fixed32(u32),
}

impl<'a> Value<'a> {
    /// The value as an unsigned integer.
    ///
    /// # Errors
    /// A wire-type mismatch.
    pub fn as_u64(self) -> Result<u64> {
        match self {
            Value::Varint(v) => Ok(v),
            _ => Err(mismatch()),
        }
    }

    /// The value as `int32` (the low 32 bits of the varint).
    ///
    /// # Errors
    /// A wire-type mismatch.
    pub fn as_i32(self) -> Result<i32> {
        Ok(self.as_u64()? as i64 as i32)
    }

    /// The value as `bool`.
    ///
    /// # Errors
    /// A wire-type mismatch.
    pub fn as_bool(self) -> Result<bool> {
        Ok(self.as_u64()? != 0)
    }

    /// The value as `double`.
    ///
    /// # Errors
    /// A wire-type mismatch.
    pub fn as_f64(self) -> Result<f64> {
        match self {
            Value::Fixed64(v) => Ok(f64::from_bits(v)),
            _ => Err(mismatch()),
        }
    }

    /// The value as bytes (strings, messages, packed arrays).
    ///
    /// # Errors
    /// A wire-type mismatch.
    pub fn as_bytes(self) -> Result<&'a [u8]> {
        match self {
            Value::Len(b) => Ok(b),
            _ => Err(mismatch()),
        }
    }

    /// The value as a UTF-8 string.
    ///
    /// # Errors
    /// A wire-type mismatch or invalid UTF-8.
    pub fn as_str(self) -> Result<&'a str> {
        std::str::from_utf8(self.as_bytes()?)
            .map_err(|_| TranslatorError::parse("protobuf string is not UTF-8"))
    }

    /// A packed (or single unpacked) varint list.
    ///
    /// # Errors
    /// A malformed packed array.
    pub fn as_packed_u64(self) -> Result<Vec<u64>> {
        match self {
            Value::Varint(v) => Ok(vec![v]),
            Value::Len(b) => {
                let mut r = Reader::new(b);
                let mut out = Vec::new();
                while !r.at_end() {
                    out.push(r.varint()?);
                }
                Ok(out)
            }
            _ => Err(mismatch()),
        }
    }

    /// A packed (or single unpacked) double list.
    ///
    /// # Errors
    /// A malformed packed array.
    pub fn as_packed_f64(self) -> Result<Vec<f64>> {
        match self {
            Value::Fixed64(v) => Ok(vec![f64::from_bits(v)]),
            Value::Len(b) => {
                if b.len() % 8 != 0 {
                    return Err(TranslatorError::parse("packed double length"));
                }
                Ok(b.as_chunks::<8>()
                    .0
                    .iter()
                    .map(|c| f64::from_le_bytes(*c))
                    .collect())
            }
            _ => Err(mismatch()),
        }
    }
}

fn mismatch() -> TranslatorError {
    TranslatorError::parse("protobuf wire type mismatch")
}

/// A message reader yielding `(field, value)` pairs.
#[derive(Clone, Debug)]
pub struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    /// A reader over `buf`.
    #[must_use]
    pub fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    /// True at the end of the buffer.
    #[must_use]
    pub fn at_end(&self) -> bool {
        self.pos >= self.buf.len()
    }

    fn varint(&mut self) -> Result<u64> {
        let mut v = 0u64;
        for shift in (0..64).step_by(7) {
            let b = *self
                .buf
                .get(self.pos)
                .ok_or_else(|| TranslatorError::parse("truncated protobuf varint"))?;
            self.pos += 1;
            v |= u64::from(b & 0x7f) << shift;
            if b & 0x80 == 0 {
                return Ok(v);
            }
        }
        Err(TranslatorError::parse("overlong protobuf varint"))
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self
            .pos
            .checked_add(n)
            .filter(|&e| e <= self.buf.len())
            .ok_or_else(|| TranslatorError::parse("truncated protobuf field"))?;
        let s = &self.buf[self.pos..end];
        self.pos = end;
        Ok(s)
    }

    /// The next field, or `None` at the end.
    ///
    /// # Errors
    /// Truncated input or an unsupported wire type (groups).
    pub fn next_field(&mut self) -> Result<Option<(u32, Value<'a>)>> {
        if self.at_end() {
            return Ok(None);
        }
        let key = self.varint()?;
        let field = u32::try_from(key >> 3).map_err(|_| TranslatorError::parse("field number"))?;
        let v = match (key & 7) as u8 {
            VARINT => Value::Varint(self.varint()?),
            FIXED64 => {
                let b = self.take(8)?;
                Value::Fixed64(u64::from_le_bytes(b.try_into().unwrap_or([0; 8])))
            }
            LEN => {
                let n = usize::try_from(self.varint()?)
                    .map_err(|_| TranslatorError::parse("length"))?;
                Value::Len(self.take(n)?)
            }
            FIXED32 => {
                let b = self.take(4)?;
                Value::Fixed32(u32::from_le_bytes(b.try_into().unwrap_or([0; 4])))
            }
            w => {
                return Err(TranslatorError::parse(format!(
                    "unsupported protobuf wire type {w}"
                )));
            }
        };
        Ok(Some((field, v)))
    }

    /// Every field of the message, in order.
    ///
    /// # Errors
    /// As [`next_field`](Self::next_field).
    pub fn fields(mut self) -> Result<Vec<(u32, Value<'a>)>> {
        let mut out = Vec::new();
        while let Some(f) = self.next_field()? {
            out.push(f);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn varints_and_defaults() {
        let mut w = Writer::new();
        w.uint(1, 0);
        w.uint(1, 150);
        w.int32(2, -1);
        w.boolean(3, false);
        w.string(4, "");
        w.double(5, 0.0);
        let b = w.finish();
        // 150 = 0x96 0x01 (the protobuf documentation example).
        assert_eq!(&b[..3], &[0x08, 0x96, 0x01]);
        // -1 as int32 is ten bytes of varint.
        assert_eq!(b.len(), 3 + 1 + 10);
        let f = Reader::new(&b).fields().unwrap();
        assert_eq!(f[0].1.as_u64().unwrap(), 150);
        assert_eq!(f[1].1.as_i32().unwrap(), -1);
    }

    #[test]
    fn packed_and_nested_round_trip() {
        let mut inner = Writer::new();
        inner.packed_uint(1, &[1, 300, 5]);
        let mut w = Writer::new();
        w.message(2, &inner.finish());
        w.packed_double(3, &[1.5, -2.0]);
        w.double_always(4, 0.0);
        let b = w.finish();
        let f = Reader::new(&b).fields().unwrap();
        let nested = Reader::new(f[0].1.as_bytes().unwrap()).fields().unwrap();
        assert_eq!(nested[0].1.as_packed_u64().unwrap(), vec![1, 300, 5]);
        assert_eq!(f[1].1.as_packed_f64().unwrap(), vec![1.5, -2.0]);
        assert_eq!(f[2].1.as_f64().unwrap(), 0.0);
        assert!(Reader::new(&[0x0a, 0x05, 1]).fields().is_err());
    }
}
