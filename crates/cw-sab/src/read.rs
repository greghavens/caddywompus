//! The zero-copy tokenizer.

use crate::error::{ErrorKind, Result, SabError};
use crate::format::{Endian, Format};
use crate::token::{MAX_WIDE_LEN, Str, StrForm, Token, tag};

/// Reads tokens from a byte slice without copying or allocating.
///
/// Strings and names in the returned tokens borrow from the slice. The tokenizer stops at the
/// end of the slice; it does not interpret records or markers (see [`crate::Items`] for
/// that). As an [`Iterator`] it yields `Err` once and then ends.
#[derive(Debug, Clone)]
pub struct Tokenizer<'a> {
    data: &'a [u8],
    pos: usize,
    format: Format,
}

impl<'a> Tokenizer<'a> {
    /// A tokenizer over `data`, a sequence of whole tokens in `format`.
    pub const fn new(data: &'a [u8], format: Format) -> Self {
        Self {
            data,
            pos: 0,
            format,
        }
    }

    /// A tokenizer over `data` starting at byte `pos`; error offsets are positions in `data`.
    pub const fn at(data: &'a [u8], pos: usize, format: Format) -> Self {
        Self { data, pos, format }
    }

    /// The integer width and byte order in use.
    pub const fn format(&self) -> Format {
        self.format
    }

    /// Byte offset of the next token in the underlying slice.
    pub const fn offset(&self) -> usize {
        self.pos
    }

    /// Whether every byte has been consumed.
    pub const fn is_empty(&self) -> bool {
        self.pos >= self.data.len()
    }

    /// The bytes not yet consumed.
    pub fn remaining(&self) -> &'a [u8] {
        &self.data[self.pos.min(self.data.len())..]
    }

    /// The underlying slice.
    pub const fn data(&self) -> &'a [u8] {
        self.data
    }

    /// The tag of the next token, without consuming it.
    #[inline]
    pub fn peek_tag(&self) -> Option<u8> {
        self.data.get(self.pos).copied()
    }

    /// The next token, without consuming it.
    pub fn peek(&self) -> Option<Result<Token<'a>>> {
        self.clone().next_token().transpose()
    }

    #[inline]
    fn eof(&self) -> SabError {
        SabError::new(ErrorKind::UnexpectedEof, self.pos)
    }

    #[inline]
    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self.pos.checked_add(n).ok_or_else(|| self.eof())?;
        let bytes = self.data.get(self.pos..end).ok_or_else(|| self.eof())?;
        self.pos = end;
        Ok(bytes)
    }

    #[inline]
    fn take_array<const N: usize>(&mut self) -> Result<[u8; N]> {
        let bytes = self.take(N)?;
        // `take` returned exactly N bytes.
        Ok(bytes.try_into().unwrap_or([0; N]))
    }

    #[inline]
    fn u8(&mut self) -> Result<u8> {
        Ok(self.take_array::<1>()?[0])
    }

    #[inline]
    fn u16(&mut self) -> Result<u16> {
        let b = self.take_array()?;
        Ok(match self.format.endian() {
            Endian::Little => u16::from_le_bytes(b),
            Endian::Big => u16::from_be_bytes(b),
        })
    }

    #[inline]
    fn u32(&mut self) -> Result<u32> {
        let b = self.take_array()?;
        Ok(match self.format.endian() {
            Endian::Little => u32::from_le_bytes(b),
            Endian::Big => u32::from_be_bytes(b),
        })
    }

    #[inline]
    fn f32(&mut self) -> Result<f32> {
        self.u32().map(f32::from_bits)
    }

    #[inline]
    fn f64(&mut self) -> Result<f64> {
        let b = self.take_array()?;
        Ok(f64::from_bits(match self.format.endian() {
            Endian::Little => u64::from_le_bytes(b),
            Endian::Big => u64::from_be_bytes(b),
        }))
    }

    #[inline]
    fn f64x2(&mut self) -> Result<[f64; 2]> {
        Ok([self.f64()?, self.f64()?])
    }

    #[inline]
    fn f64x3(&mut self) -> Result<[f64; 3]> {
        Ok([self.f64()?, self.f64()?, self.f64()?])
    }

    /// Reads a raw (untagged) signed integer of the stream's width, as the header stores them.
    /// On an 8-byte stream the value must lie in the signed 32-bit range, as the kernel
    /// requires; otherwise the read fails with [`ErrorKind::IntegerOutOfRange`].
    #[inline]
    pub fn raw_int(&mut self) -> Result<i64> {
        if self.format.width() == 8 {
            let at = self.pos;
            let v = self.i64()?;
            if i32::try_from(v).is_err() {
                self.pos = at;
                return Err(SabError::new(ErrorKind::IntegerOutOfRange(v), at));
            }
            Ok(v)
        } else {
            Ok(i64::from(self.u32()?.cast_signed()))
        }
    }

    #[inline]
    fn i64(&mut self) -> Result<i64> {
        let b = self.take_array()?;
        Ok(match self.format.endian() {
            Endian::Little => i64::from_le_bytes(b),
            Endian::Big => i64::from_be_bytes(b),
        })
    }

    /// Reads a signed length prefix of the stream's integer width for a token with tag `t`; a
    /// negative value or one above [`MAX_WIDE_LEN`] fails.
    #[inline]
    fn wide_len(&mut self, t: u8) -> Result<usize> {
        let at = self.pos;
        let len = self.raw_int()?;
        let len =
            usize::try_from(len).map_err(|_| SabError::new(ErrorKind::NegativeLength(len), at))?;
        if len > MAX_WIDE_LEN {
            return Err(SabError::new(ErrorKind::StringTooLong { tag: t, len }, at));
        }
        Ok(len)
    }

    #[inline]
    fn str(&mut self, form: StrForm) -> Result<Str<'a>> {
        let len = match form {
            StrForm::Short => usize::from(self.u8()?),
            StrForm::Medium => {
                let at = self.pos;
                let len = self.u16()?.cast_signed();
                usize::try_from(len)
                    .map_err(|_| SabError::new(ErrorKind::NegativeLength(i64::from(len)), at))?
            }
            StrForm::Long => self.wide_len(tag::STR_LONG)?,
        };
        Ok(Str {
            form,
            bytes: self.take(len)?,
        })
    }

    #[inline]
    fn name(&mut self) -> Result<&'a [u8]> {
        let len = usize::from(self.u8()?);
        self.take(len)
    }

    /// Reads the next token; `Ok(None)` at the end of the data. On error the position is left
    /// at the start of the offending token.
    #[inline]
    pub fn next_token(&mut self) -> Result<Option<Token<'a>>> {
        let start = self.pos;
        let Some(&t) = self.data.get(start) else {
            return Ok(None);
        };
        self.pos += 1;
        let token = match t {
            tag::BYTE => self.u8().map(Token::Byte),
            tag::CHAR => self.u8().map(Token::Char),
            tag::SHORT => self.u16().map(|v| Token::Short(v.cast_signed())),
            tag::INT => self.raw_int().map(Token::Int),
            tag::FLOAT => self.f32().map(Token::Float),
            tag::DOUBLE => self.f64().map(Token::Double),
            tag::STR_SHORT => self.str(StrForm::Short).map(Token::Str),
            tag::STR_MEDIUM => self.str(StrForm::Medium).map(Token::Str),
            tag::TRUE => Ok(Token::Bool(true)),
            tag::FALSE => Ok(Token::Bool(false)),
            tag::POINTER => self.raw_int().map(Token::Pointer),
            tag::IDENT => self.name().map(Token::Ident),
            tag::SUB_IDENT => self.name().map(Token::SubIdent),
            tag::SUBTYPE_OPEN => Ok(Token::SubtypeOpen),
            tag::SUBTYPE_CLOSE => Ok(Token::SubtypeClose),
            tag::END_RECORD => Ok(Token::EndRecord),
            tag::STR_LONG => self.str(StrForm::Long).map(Token::Str),
            tag::TEXT => self
                .wide_len(tag::TEXT)
                .and_then(|len| self.take(len))
                .map(Token::Text),
            tag::POSITION => self.f64x3().map(Token::Position),
            tag::VECTOR => self.f64x3().map(Token::Vector),
            tag::ENUM => self.raw_int().map(Token::Enum),
            tag::PARAM_POSITION => self.f64x2().map(Token::ParamPosition),
            tag::INT64 => self.i64().map(Token::Int64),
            other => Err(SabError::new(ErrorKind::UnknownTag(other), start)),
        };
        match token {
            Ok(token) => Ok(Some(token)),
            Err(mut e) => {
                if e.kind == ErrorKind::UnexpectedEof {
                    e.offset = start;
                }
                self.pos = start;
                Err(e)
            }
        }
    }

    /// Skips the next token without decoding its value; returns its tag, or `None` at the end.
    #[inline]
    pub fn skip_token(&mut self) -> Result<Option<u8>> {
        let start = self.pos;
        let Some(&t) = self.data.get(start) else {
            return Ok(None);
        };
        // Integers of 8-byte streams are range-checked, so only 4-byte ones skip unread.
        let narrow = self.format.width() == 4;
        let fixed = match t {
            tag::INT | tag::POINTER | tag::ENUM if narrow => Some(4),
            tag::BYTE | tag::CHAR => Some(1),
            tag::SHORT => Some(2),
            tag::FLOAT => Some(4),
            tag::DOUBLE | tag::INT64 => Some(8),
            tag::TRUE | tag::FALSE | tag::SUBTYPE_OPEN | tag::SUBTYPE_CLOSE | tag::END_RECORD => {
                Some(0)
            }
            tag::PARAM_POSITION => Some(16),
            tag::POSITION | tag::VECTOR => Some(24),
            _ => None,
        };
        if let Some(n) = fixed {
            self.pos += 1;
            if let Err(e) = self.take(n) {
                self.pos = start;
                return Err(SabError::new(e.kind, start));
            }
            return Ok(Some(t));
        }
        self.next_token().map(|_| Some(t))
    }
}

/// The signed integer encoded in `bytes` (4 or 8 bytes, as [`Format::width`]) in `format`'s
/// byte order.
pub(crate) fn int_value(bytes: &[u8], format: Format) -> i64 {
    Tokenizer::new(bytes, format).raw_int().unwrap_or(0)
}

impl<'a> Iterator for Tokenizer<'a> {
    type Item = Result<Token<'a>>;

    #[inline]
    fn next(&mut self) -> Option<Self::Item> {
        match self.next_token() {
            Ok(token) => token.map(Ok),
            Err(e) => {
                self.pos = self.data.len();
                Some(Err(e))
            }
        }
    }
}

impl std::iter::FusedIterator for Tokenizer<'_> {}
