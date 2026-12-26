//! The byte-exact writer.

use std::io;

use crate::error::{ErrorKind, Result, SabError};
use crate::format::{Endian, Format};
use crate::header::Header;
use crate::token::{Str, StrForm, Token, tag, written_len};

/// Appends tokens to a byte buffer in a given format.
///
/// The writer encodes exactly what it is given: it does not check record structure. Writing
/// the header and the tokens of a stream read by [`crate::Tokenizer`] reproduces it byte for
/// byte.
#[derive(Debug, Clone)]
pub struct Writer {
    out: Vec<u8>,
    format: Format,
}

impl Writer {
    /// A writer with an empty buffer.
    pub const fn new(format: Format) -> Self {
        Self::with_buffer(Vec::new(), format)
    }

    /// A writer that appends to `out` (which may already hold data, and whose capacity is
    /// reused).
    pub const fn with_buffer(out: Vec<u8>, format: Format) -> Self {
        Self { out, format }
    }

    /// A writer whose buffer starts with `header`, in the header's format.
    pub fn for_header(header: &Header<'_>) -> Result<Self> {
        let mut w = Self::with_buffer(Vec::with_capacity(header.encoded_len()), header.format);
        w.header(header)?;
        Ok(w)
    }

    /// The format in use.
    pub const fn format(&self) -> Format {
        self.format
    }

    /// The bytes written so far.
    pub fn as_bytes(&self) -> &[u8] {
        &self.out
    }

    /// Number of bytes written so far.
    pub const fn len(&self) -> usize {
        self.out.len()
    }

    /// Whether nothing has been written.
    pub const fn is_empty(&self) -> bool {
        self.out.is_empty()
    }

    /// The buffer.
    pub fn into_inner(self) -> Vec<u8> {
        self.out
    }

    /// Drops everything written after the first `len` bytes.
    pub(crate) fn truncate(&mut self, len: usize) {
        self.out.truncate(len);
    }

    /// Writes a header. Its format must be this writer's, and a magic that fixes a format must
    /// fix that one. The block of strings and doubles is written only when the header carries
    /// it ([`Header::has_block`]).
    pub fn header(&mut self, header: &Header<'_>) -> Result<()> {
        if header.format != self.format || header.magic.format().is_some_and(|f| f != self.format) {
            return Err(self.error(ErrorKind::BadMagic));
        }
        let start = self.out.len();
        let result = self.header_inner(header);
        if result.is_err() {
            self.out.truncate(start);
        }
        result
    }

    fn header_inner(&mut self, h: &Header<'_>) -> Result<()> {
        self.out.extend_from_slice(&h.magic.bytes());
        for v in [h.version, h.record_count, h.entity_count, h.flags] {
            self.int(v)?;
        }
        if !h.has_block() {
            return Ok(());
        }
        for s in [h.product_id, h.kernel_version, h.save_date] {
            self.str(s)?;
        }
        for v in [h.units, h.resabs, h.resnor] {
            self.out.push(tag::DOUBLE);
            self.f64(v);
        }
        Ok(())
    }

    fn error(&self, kind: ErrorKind) -> SabError {
        SabError::new(kind, self.out.len())
    }

    #[inline]
    fn int(&mut self, v: i64) -> Result<()> {
        let le = self.format.endian() == Endian::Little;
        // The kernel reads only signed 32-bit values, on 8-byte streams too.
        let v32 = i32::try_from(v).map_err(|_| self.error(ErrorKind::IntegerOutOfRange(v)))?;
        if self.format.width() == 8 {
            let b = if le { v.to_le_bytes() } else { v.to_be_bytes() };
            self.out.extend_from_slice(&b);
        } else {
            let b = if le {
                v32.to_le_bytes()
            } else {
                v32.to_be_bytes()
            };
            self.out.extend_from_slice(&b);
        }
        Ok(())
    }

    #[inline]
    fn f64(&mut self, v: f64) {
        let b = match self.format.endian() {
            Endian::Little => v.to_bits().to_le_bytes(),
            Endian::Big => v.to_bits().to_be_bytes(),
        };
        self.out.extend_from_slice(&b);
    }

    /// Writes a string token as the kernel's writer does: no limit on the length, which it
    /// takes as its low 32 bits ([`written_len`]), so a string of 2^31 bytes or more is cut
    /// short, or fails when that value is negative ([`StrForm::written_count`]).
    #[inline]
    fn str(&mut self, s: Str<'_>) -> Result<()> {
        let len = s.bytes.len();
        if matches!(s.form, StrForm::Text { .. }) {
            return Err(self.error(ErrorKind::Misplaced("a string read from a text block")));
        }
        let Some(count) = s.form.written_count(len) else {
            return Err(self.error(ErrorKind::StringTooLong {
                tag: s.form.tag(),
                len,
            }));
        };
        self.out.push(s.form.tag());
        // The length prefix holds the low bits of the length.
        match s.form {
            StrForm::Short => self.out.push(len as u8),
            StrForm::Medium => self.u16(len as u16),
            StrForm::Long | StrForm::Text { .. } => {
                self.int(i64::from(written_len(len)))?;
            }
        }
        self.out.extend_from_slice(&s.bytes[..count]);
        Ok(())
    }

    #[inline]
    fn u16(&mut self, n: u16) {
        let b = match self.format.endian() {
            Endian::Little => n.to_le_bytes(),
            Endian::Big => n.to_be_bytes(),
        };
        self.out.extend_from_slice(&b);
    }

    /// Writes an embedded text block: tag, stream-width length, bytes. The length is a signed
    /// 32-bit value on every stream, so a block may hold up to `i32::MAX` bytes (a restore that
    /// carries on past problems reads blocks above [`crate::token::MAX_WIDE_LEN`]).
    fn text(&mut self, bytes: &[u8]) -> Result<()> {
        let len = bytes.len();
        if len > i32::MAX as usize {
            return Err(self.error(ErrorKind::StringTooLong {
                tag: tag::TEXT,
                len,
            }));
        }
        self.out.push(tag::TEXT);
        self.int(len as i64)?;
        self.out.extend_from_slice(bytes);
        Ok(())
    }

    #[inline]
    fn name(&mut self, t: u8, name: &[u8]) -> Result<()> {
        let len = u8::try_from(name.len()).map_err(|_| {
            self.error(ErrorKind::StringTooLong {
                tag: t,
                len: name.len(),
            })
        })?;
        self.out.push(t);
        self.out.push(len);
        self.out.extend_from_slice(name);
        Ok(())
    }

    /// Writes one token. On error nothing is written.
    #[inline]
    pub fn token(&mut self, token: &Token<'_>) -> Result<()> {
        match *token {
            Token::Int(v) | Token::Pointer(v) | Token::Enum(v) => {
                self.out.push(token.tag());
                let r = self.int(v);
                if r.is_err() {
                    self.out.pop();
                }
                r
            }
            Token::Float(v) => {
                let b = match self.format.endian() {
                    Endian::Little => v.to_bits().to_le_bytes(),
                    Endian::Big => v.to_bits().to_be_bytes(),
                };
                self.out.push(tag::FLOAT);
                self.out.extend_from_slice(&b);
                Ok(())
            }
            Token::Double(v) => {
                self.out.push(tag::DOUBLE);
                self.f64(v);
                Ok(())
            }
            Token::Str(s) => self.str(s),
            Token::Text(bytes) => self.text(bytes),
            Token::Byte(b) | Token::Char(b) => {
                self.out.extend_from_slice(&[token.tag(), b]);
                Ok(())
            }
            Token::Short(v) => {
                self.out.push(tag::SHORT);
                self.u16(v.cast_unsigned());
                Ok(())
            }
            Token::Unknown(t) if (tag::BYTE..=tag::INT64).contains(&t) => {
                Err(self.error(ErrorKind::Misplaced("an unknown token with a token tag")))
            }
            Token::Unknown(t) => {
                self.out.push(t);
                Ok(())
            }
            Token::Int64(v) => {
                self.out.push(tag::INT64);
                let b = match self.format.endian() {
                    Endian::Little => v.to_le_bytes(),
                    Endian::Big => v.to_be_bytes(),
                };
                self.out.extend_from_slice(&b);
                Ok(())
            }
            Token::ParamPosition(v) => {
                self.out.push(tag::PARAM_POSITION);
                for c in v {
                    self.f64(c);
                }
                Ok(())
            }
            Token::Ident(name) => self.name(tag::IDENT, name),
            Token::SubIdent(name) => self.name(tag::SUB_IDENT, name),
            Token::Bool(_) | Token::SubtypeOpen | Token::SubtypeClose | Token::EndRecord => {
                self.out.push(token.tag());
                Ok(())
            }
            Token::Position(v) | Token::Vector(v) => {
                self.out.push(token.tag());
                for c in v {
                    self.f64(c);
                }
                Ok(())
            }
        }
    }

    /// Writes every token of `tokens`, stopping at the first error.
    pub fn tokens<'t, I>(&mut self, tokens: I) -> Result<()>
    where
        I: IntoIterator<Item = Token<'t>>,
    {
        tokens.into_iter().try_for_each(|t| self.token(&t))
    }

    /// Writes an entity type name: one sub-identifier per leading part, then an identifier for
    /// the last part (`["ATTRIB_CUSTOM", "attrib"]` for `ATTRIB_CUSTOM-attrib`). On error
    /// nothing is written.
    pub fn type_name<'n, I>(&mut self, parts: I) -> Result<()>
    where
        I: IntoIterator<Item = &'n [u8]>,
    {
        let mut parts = parts.into_iter().peekable();
        if parts.peek().is_none() {
            return Err(self.error(ErrorKind::MissingTypeName));
        }
        let start = self.out.len();
        while let Some(part) = parts.next() {
            let t = if parts.peek().is_some() {
                Token::SubIdent(part)
            } else {
                Token::Ident(part)
            };
            if let Err(e) = self.token(&t) {
                self.out.truncate(start);
                return Err(e);
            }
        }
        Ok(())
    }

    /// Appends already-encoded tokens in this writer's format (for example the bytes of a
    /// record from [`crate::Record::bytes`]) without checking them.
    pub fn raw(&mut self, bytes: &[u8]) {
        self.out.extend_from_slice(bytes);
    }

    /// Writes the marker that ends every stream: sub-identifiers `End`, `of`, the product
    /// `word` ([`Header::marker_word`]) and the identifier `data`.
    pub fn end_marker(&mut self, word: &[u8]) -> Result<()> {
        self.type_name(crate::record::end_marker_parts(word))
    }

    /// Copies the buffer to `out`.
    pub fn write_to<W: io::Write>(&self, mut out: W) -> io::Result<()> {
        out.write_all(&self.out)
    }
}

/// Encodes `token` in `format` and appends it to `out`.
pub fn encode_token(token: &Token<'_>, format: Format, out: &mut Vec<u8>) -> Result<()> {
    let mut w = Writer::with_buffer(std::mem::take(out), format);
    let r = w.token(token);
    *out = w.into_inner();
    r
}
