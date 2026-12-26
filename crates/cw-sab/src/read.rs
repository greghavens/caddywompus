//! The zero-copy tokenizer.

use crate::error::{ErrorKind, Result, SabError};
use crate::format::{Endian, Format};
use crate::restore::Problems;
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
    problems: Problems,
    /// The first problem met, and whether it was recoverable (a later non-recoverable one
    /// replaces a recoverable one).
    first_problem: Option<bool>,
}

impl<'a> Tokenizer<'a> {
    /// A tokenizer over `data`, a sequence of whole tokens in `format`, that stops on
    /// problems ([`Problems::Stop`]).
    pub const fn new(data: &'a [u8], format: Format) -> Self {
        Self::at(data, 0, format)
    }

    /// A tokenizer over `data` starting at byte `pos`; error offsets are positions in `data`.
    pub const fn at(data: &'a [u8], pos: usize, format: Format) -> Self {
        Self {
            data,
            pos,
            format,
            problems: Problems::Stop,
            first_problem: None,
        }
    }

    /// This tokenizer, treating problems (lengths out of bounds, non-finite numbers) as
    /// `problems` says: with [`Problems::Continue`] a non-finite number is kept, a length of
    /// a billion or more is read as it is, and a negative string length fails only as an
    /// over-long identifier.
    #[must_use]
    pub const fn with_problems(mut self, problems: Problems) -> Self {
        self.problems = problems;
        self
    }

    /// How problems are treated.
    pub const fn problems(&self) -> Problems {
        self.problems
    }

    /// Whether a problem has been met (and carried on from) since the tokenizer was made.
    pub const fn problem_found(&self) -> bool {
        self.first_problem.is_some()
    }

    /// Reports a problem: it is recorded (the first one, or a non-recoverable one after a
    /// recoverable one), then it is an [`ErrorKind::Inconsistent`] error when problems stop
    /// the restore and nothing when it carries on.
    pub(crate) fn problem(
        &mut self,
        recoverable: bool,
        what: &'static str,
        at: usize,
    ) -> Result<()> {
        match self.first_problem {
            None => self.first_problem = Some(recoverable),
            Some(true) if !recoverable => self.first_problem = Some(false),
            Some(_) => {}
        }
        if self.problems.carry_on() {
            Ok(())
        } else {
            Err(SabError::new(ErrorKind::Inconsistent(what), at))
        }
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

    /// Moves past `n` bytes the caller has looked at.
    pub(crate) const fn advance(&mut self, n: usize) {
        self.pos += n;
    }

    /// The next `len` bytes.
    pub(crate) fn take_bytes(&mut self, len: usize) -> Result<&'a [u8]> {
        self.take(len)
    }

    /// One byte.
    pub(crate) fn take_u8(&mut self) -> Result<u8> {
        self.u8()
    }

    /// A signed 2-byte value in the stream's byte order.
    pub(crate) fn take_i16(&mut self) -> Result<i16> {
        self.u16().map(u16::cast_signed)
    }

    /// A double in the stream's byte order, unchecked.
    pub(crate) fn take_f64(&mut self) -> Result<f64> {
        self.f64()
    }

    /// A single-precision value in the stream's byte order, unchecked.
    pub(crate) fn take_f32(&mut self) -> Result<f32> {
        self.f32()
    }

    /// A signed 8-byte value in the stream's byte order.
    pub(crate) fn take_i64(&mut self) -> Result<i64> {
        self.i64()
    }

    #[inline]
    fn f64x2(&mut self) -> Result<[f64; 2]> {
        Ok([self.finite()?, self.finite()?])
    }

    #[inline]
    fn f64x3(&mut self) -> Result<[f64; 3]> {
        Ok([self.finite()?, self.finite()?, self.finite()?])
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

    /// Reads the length of a string token: one unsigned byte, a signed 2-byte value or a
    /// signed integer of the stream's width. The kernel bounds the length plus one when it
    /// reads a string token whole: a length of -1 passes and is
    /// [`ErrorKind::IdentifierTooLong`]; one of -2 or less, or of [`MAX_WIDE_LEN`] or more, is a
    /// problem, [`ErrorKind::Inconsistent`] when problems stop the restore. Carrying on, a
    /// negative length then fails as [`ErrorKind::IdentifierTooLong`] and a large one is read.
    #[inline]
    fn str_len(&mut self, form: StrForm) -> Result<usize> {
        let at = self.pos;
        let len = match form {
            StrForm::Short => return Ok(usize::from(self.u8()?)),
            StrForm::Medium => i64::from(self.u16()?.cast_signed()),
            StrForm::Long | StrForm::Text { .. } => self.raw_int()?,
        };
        match len {
            -1 => Err(SabError::new(ErrorKind::IdentifierTooLong, at)),
            ..-1 => {
                self.problem(false, "negative string length", at)?;
                Err(SabError::new(ErrorKind::IdentifierTooLong, at))
            }
            _ if len >= MAX_WIDE_LEN as i64 => {
                self.problem(false, "string length too large", at)?;
                Ok(len as usize)
            }
            // Non-negative; a 4-byte or checked 8-byte value fits `usize`.
            _ => Ok(len as usize),
        }
    }

    /// Reads the length of a text block: a signed integer of the stream's width. A negative
    /// length or one above [`MAX_WIDE_LEN`] is a problem, [`ErrorKind::Inconsistent`] when
    /// problems stop the restore; carrying on, a negative length then fails as
    /// [`ErrorKind::IdentifierTooLong`] and a large one is read as it is.
    #[inline]
    pub(crate) fn text_len(&mut self) -> Result<usize> {
        let at = self.pos;
        let len = self.raw_int()?;
        if len < 0 {
            self.problem(false, "negative text block length", at)?;
            return Err(SabError::new(ErrorKind::IdentifierTooLong, at));
        }
        if len > MAX_WIDE_LEN as i64 {
            self.problem(false, "text block length too large", at)?;
        }
        Ok(len as usize)
    }

    #[inline]
    fn str(&mut self, form: StrForm) -> Result<Str<'a>> {
        let len = self.str_len(form)?;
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

    /// A double that must be finite, as every double the kernel reads (a problem).
    #[inline]
    fn finite(&mut self) -> Result<f64> {
        let at = self.pos;
        let v = self.f64()?;
        if !v.is_finite() {
            self.problem(true, "non-finite number", at)?;
        }
        Ok(v)
    }

    /// Reads the next token as the kernel reads one whole token: `Ok(None)` at the end of the
    /// data. A byte that is not a token tag is a token of its own ([`Token::Unknown`]). The
    /// kernel's checks apply: lengths (see [`Tokenizer::str_len`]), the 32-bit range of the
    /// integers of 8-byte streams, finite numbers. On error the position is left at the start
    /// of the offending token.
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
            tag::FLOAT => {
                let at = self.pos;
                self.f32().and_then(|v| {
                    if !v.is_finite() {
                        self.problem(true, "non-finite number", at)?;
                    }
                    Ok(Token::Float(v))
                })
            }
            tag::DOUBLE => self.finite().map(Token::Double),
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
                .text_len()
                .and_then(|len| self.take(len))
                .map(Token::Text),
            tag::POSITION => self.f64x3().map(Token::Position),
            tag::VECTOR => self.f64x3().map(Token::Vector),
            tag::ENUM => self.raw_int().map(Token::Enum),
            tag::PARAM_POSITION => self.f64x2().map(Token::ParamPosition),
            tag::INT64 => self.i64().map(Token::Int64),
            other => Ok(Token::Unknown(other)),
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

    /// Skips the next token, with the checks of [`Tokenizer::next_token`]; returns its tag, or
    /// `None` at the end.
    #[inline]
    pub fn skip_token(&mut self) -> Result<Option<u8>> {
        let start = self.pos;
        let Some(&t) = self.data.get(start) else {
            return Ok(None);
        };
        // Integers of 8-byte streams are range-checked and numbers must be finite, so only
        // these skip unread.
        let narrow = self.format.width() == 4;
        let fixed = match t {
            tag::INT | tag::POINTER | tag::ENUM if narrow => Some(4),
            tag::BYTE | tag::CHAR => Some(1),
            tag::SHORT => Some(2),
            tag::INT64 => Some(8),
            tag::TRUE | tag::FALSE | tag::SUBTYPE_OPEN | tag::SUBTYPE_CLOSE | tag::END_RECORD => {
                Some(0)
            }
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
