//! Token tags and the [`Token`] value type.

use std::fmt;

/// Token tag bytes. Every token starts with one of these.
pub mod tag {
    /// One raw byte.
    pub const BYTE: u8 = 0x01;
    /// One character byte.
    pub const CHAR: u8 = 0x02;
    /// Signed 2-byte integer.
    pub const SHORT: u8 = 0x03;
    /// Signed integer of the stream's width.
    pub const INT: u8 = 0x04;
    /// Single-precision value, 4 bytes.
    pub const FLOAT: u8 = 0x05;
    /// Double, 8 bytes.
    pub const DOUBLE: u8 = 0x06;
    /// String with a 1-byte length.
    pub const STR_SHORT: u8 = 0x07;
    /// String with a signed 2-byte length.
    pub const STR_MEDIUM: u8 = 0x08;
    /// String with a signed length of the stream's integer width.
    pub const STR_LONG: u8 = 0x09;
    /// Logical true, no payload.
    pub const TRUE: u8 = 0x0A;
    /// Logical false, no payload.
    pub const FALSE: u8 = 0x0B;
    /// Pointer (record index, -1 for null) of the stream's width.
    pub const POINTER: u8 = 0x0C;
    /// Identifier: an entity type name, or the last part of a compound one; 1-byte length.
    pub const IDENT: u8 = 0x0D;
    /// Sub-identifier: a leading part of a compound type name or of a marker; 1-byte length.
    pub const SUB_IDENT: u8 = 0x0E;
    /// Opens a subtype block, no payload.
    pub const SUBTYPE_OPEN: u8 = 0x0F;
    /// Closes a subtype block, no payload.
    pub const SUBTYPE_CLOSE: u8 = 0x10;
    /// Ends a record, no payload.
    pub const END_RECORD: u8 = 0x11;
    /// Embedded text block: a signed length of the stream's integer width, then that many
    /// bytes of whitespace-separated text tokens.
    pub const TEXT: u8 = 0x12;
    /// Position: three doubles.
    pub const POSITION: u8 = 0x13;
    /// Vector: three doubles.
    pub const VECTOR: u8 = 0x14;
    /// Enumeration value of the stream's width.
    pub const ENUM: u8 = 0x15;
    /// Parameter-space position: two doubles.
    pub const PARAM_POSITION: u8 = 0x16;
    /// Signed integer, always 8 bytes.
    pub const INT64: u8 = 0x17;

    /// Whether `t` ends a record where the kernel reads the tokens after a record's fields:
    /// the end-of-record tag, and every byte that is no token tag (0x00, and 0x18 and above).
    pub const fn ends_record(t: u8) -> bool {
        t == END_RECORD || t == 0 || t > INT64
    }
}

/// The bound on the lengths of the stream-width forms (their lengths are signed 32-bit values,
/// on 8-byte streams too): a string read as a typed value or a text block may be this long, a
/// string token read whole must be shorter.
pub const MAX_WIDE_LEN: usize = 1_000_000_000;

/// The encodings of a string: the three string tokens, which differ only in the size of the
/// length prefix, and the text block a typed string read may take it from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StrForm {
    /// Tag 0x07, unsigned 1-byte length (the only form seen in the sample corpus).
    Short,
    /// Tag 0x08, signed 2-byte length in the stream's byte order (0 to 32,767).
    Medium,
    /// Tag 0x09, signed length of the stream's integer width in its byte order (0 to
    /// [`MAX_WIDE_LEN`], on 8-byte streams too).
    Long,
    /// Read from an embedded text block (tag 0x12) by a typed string read: a length, then that
    /// many bytes of the block. When `nul` is set the string ends with one more byte, a zero,
    /// that the kernel appends to the block and counts as part of the string. A string in this
    /// form cannot be written as a token.
    Text {
        /// Whether a zero byte follows the borrowed bytes.
        nul: bool,
    },
}

impl StrForm {
    /// The tag byte of this form.
    pub const fn tag(self) -> u8 {
        match self {
            Self::Short => tag::STR_SHORT,
            Self::Medium => tag::STR_MEDIUM,
            Self::Long => tag::STR_LONG,
            Self::Text { .. } => tag::TEXT,
        }
    }

    /// The longest string a read of this form accepts.
    pub const fn max_len(self) -> usize {
        match self {
            Self::Short => u8::MAX as usize,
            Self::Medium => i16::MAX as usize,
            Self::Long | Self::Text { .. } => MAX_WIDE_LEN,
        }
    }

    /// The form the kernel's writer uses for a new string of `len` bytes, chosen from the
    /// length it works with ([`written_len`]): the 1-byte form below 255, the 2-byte form from
    /// 255 to 32,766, and the stream-width form from 32,767 on. A string of exactly 255 bytes
    /// therefore takes the 2-byte form, although the 1-byte form could hold it; a length whose
    /// low 32 bits read as a negative value takes the 1-byte form.
    pub const fn for_len(len: usize) -> Self {
        let t = written_len(len);
        if t < u8::MAX as i32 {
            Self::Short
        } else if t < i16::MAX as i32 {
            Self::Medium
        } else {
            Self::Long
        }
    }

    /// The longest string a write of this form encodes whole: 255 bytes, 32,767 bytes, or
    /// `i32::MAX` bytes for the stream-width form (the writer has no other limit).
    pub const fn max_written_len(self) -> usize {
        match self {
            Self::Short => u8::MAX as usize,
            Self::Medium => i16::MAX as usize,
            Self::Long | Self::Text { .. } => i32::MAX as usize,
        }
    }

    /// How many of a string's `len` bytes a write in this form puts out: all of them when the
    /// form holds `len`; otherwise, in the form the kernel picks for `len` ([`StrForm::for_len`]),
    /// the kernel's [`written_len`] when it is not negative (the string is cut short). `None`
    /// when the write fails: another form too small for `len`, or a negative written length
    /// (the kernel's output stream then fails and none of the string is written).
    pub const fn written_count(self, len: usize) -> Option<usize> {
        if len <= self.max_written_len() {
            return Some(len);
        }
        let t = written_len(len);
        if t >= 0
            && matches!(
                (self, Self::for_len(len)),
                (Self::Short, Self::Short)
                    | (Self::Medium, Self::Medium)
                    | (Self::Long, Self::Long)
            )
        {
            Some(t as usize)
        } else {
            None
        }
    }
}

/// The length the kernel's writer works with for a string of `len` bytes: the low 32 bits of
/// `len`, read as a signed value. It differs from `len` only from 2^31 bytes on.
pub const fn written_len(len: usize) -> i32 {
    len as u32 as i32
}

/// A string token's bytes (borrowed from the stream) and the form it is encoded in.
///
/// The content is a byte string: every string seen is ASCII, but nothing in the format
/// requires it.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct Str<'a> {
    /// Encoding of the length prefix.
    pub form: StrForm,
    /// The string's bytes, without prefix or terminator (for [`StrForm::Text`] with `nul`, without
    /// the trailing zero byte).
    pub bytes: &'a [u8],
}

impl<'a> Str<'a> {
    /// A string in the form [`StrForm::for_len`] picks for its length.
    pub const fn new(bytes: &'a [u8]) -> Self {
        Self {
            form: StrForm::for_len(bytes.len()),
            bytes,
        }
    }

    /// The content as `&str` when it is valid UTF-8.
    pub fn as_str(&self) -> Option<&'a str> {
        std::str::from_utf8(self.bytes).ok()
    }
}

impl fmt::Debug for Str<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{:?}{:?}",
            self.form,
            self.bytes.escape_ascii().to_string()
        )
    }
}

impl<'a> From<&'a str> for Str<'a> {
    fn from(s: &'a str) -> Self {
        Self::new(s.as_bytes())
    }
}

/// One token. Strings and names borrow from the stream; numbers are decoded (doubles keep
/// their exact bit patterns, so encoding a token reproduces its bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Token<'a> {
    /// Tag 0x01: one raw byte.
    Byte(u8),
    /// Tag 0x02: one character byte.
    Char(u8),
    /// Tag 0x03: a signed 2-byte integer in the stream's byte order.
    Short(i16),
    /// Tag 0x04: a signed integer of the stream's width. Its value must fit 32 bits even on
    /// 8-byte streams: the kernel refuses to read a wider one, so the reader and writer refuse it
    /// too ([`Token::Int64`] carries 64-bit values).
    Int(i64),
    /// Tag 0x05: a single-precision value.
    Float(f32),
    /// Tag 0x06: a double.
    Double(f64),
    /// Tags 0x07, 0x08, 0x09: a string.
    Str(Str<'a>),
    /// Tag 0x0A (`true`) or 0x0B (`false`).
    Bool(bool),
    /// Tag 0x0C: a pointer, the index of a record, or negative for null; 32-bit like
    /// [`Token::Int`].
    Pointer(i64),
    /// Tag 0x0D: an identifier (entity type name or its last part).
    Ident(&'a [u8]),
    /// Tag 0x0E: a sub-identifier (leading part of a compound name or of a marker).
    SubIdent(&'a [u8]),
    /// Tag 0x0F: opens a subtype block.
    SubtypeOpen,
    /// Tag 0x10: closes a subtype block.
    SubtypeClose,
    /// Tag 0x11: ends a record.
    EndRecord,
    /// Tag 0x12: an embedded text block, kept as its bytes. The kernel parses the typed
    /// values that follow from the block's whitespace-separated text until only whitespace
    /// remains, then resumes reading binary tokens after it.
    Text(&'a [u8]),
    /// Tag 0x13: a position.
    Position([f64; 3]),
    /// Tag 0x14: a vector.
    Vector([f64; 3]),
    /// Tag 0x15: an enumeration value, 32-bit like [`Token::Int`].
    Enum(i64),
    /// Tag 0x16: a position in parameter space, two doubles.
    ParamPosition([f64; 2]),
    /// Tag 0x17: a signed integer that is 8 bytes wide whatever the stream's width.
    Int64(i64),
    /// A byte that is not a token tag (0x00 or 0x18 to 0xFF): the kernel reads it as a token
    /// of its own, without payload. Where it ends a record it stands for the end-of-record
    /// token.
    Unknown(u8),
}

impl Token<'_> {
    /// The tag byte this token is encoded with.
    pub const fn tag(&self) -> u8 {
        match self {
            Self::Byte(_) => tag::BYTE,
            Self::Char(_) => tag::CHAR,
            Self::Short(_) => tag::SHORT,
            Self::Int(_) => tag::INT,
            Self::Float(_) => tag::FLOAT,
            Self::Double(_) => tag::DOUBLE,
            Self::Str(s) => s.form.tag(),
            Self::Bool(true) => tag::TRUE,
            Self::Bool(false) => tag::FALSE,
            Self::Pointer(_) => tag::POINTER,
            Self::Ident(_) => tag::IDENT,
            Self::SubIdent(_) => tag::SUB_IDENT,
            Self::SubtypeOpen => tag::SUBTYPE_OPEN,
            Self::SubtypeClose => tag::SUBTYPE_CLOSE,
            Self::EndRecord => tag::END_RECORD,
            Self::Text(_) => tag::TEXT,
            Self::Position(_) => tag::POSITION,
            Self::Vector(_) => tag::VECTOR,
            Self::Enum(_) => tag::ENUM,
            Self::ParamPosition(_) => tag::PARAM_POSITION,
            Self::Int64(_) => tag::INT64,
            Self::Unknown(t) => *t,
        }
    }

    /// Number of bytes the token occupies (tag included) in a stream whose integers are
    /// `width` bytes wide.
    pub const fn encoded_len(&self, width: u8) -> usize {
        1 + match self {
            Self::Byte(_) | Self::Char(_) => 1,
            Self::Short(_) => 2,
            Self::Int(_) | Self::Pointer(_) | Self::Enum(_) => width as usize,
            Self::Float(_) => 4,
            Self::Double(_) | Self::Int64(_) => 8,
            // The bytes a write puts out (all of them, unless the write cuts or fails).
            Self::Str(s) => {
                let count = match s.form.written_count(s.bytes.len()) {
                    Some(n) => n,
                    None => s.bytes.len(),
                };
                count
                    + match s.form {
                        StrForm::Short => 1,
                        StrForm::Medium => 2,
                        StrForm::Long | StrForm::Text { .. } => width as usize,
                    }
            }
            Self::Text(b) => width as usize + b.len(),
            Self::Ident(b) | Self::SubIdent(b) => 1 + b.len(),
            Self::Bool(_)
            | Self::SubtypeOpen
            | Self::SubtypeClose
            | Self::EndRecord
            | Self::Unknown(_) => 0,
            Self::ParamPosition(_) => 16,
            Self::Position(_) | Self::Vector(_) => 24,
        }
    }

    /// Bit-exact equality: like `==`, but doubles and floats compare by bit pattern (so a NaN
    /// equals itself and `0.0` differs from `-0.0`).
    pub fn bit_eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Float(a), Self::Float(b)) => a.to_bits() == b.to_bits(),
            (Self::Double(a), Self::Double(b)) => a.to_bits() == b.to_bits(),
            (Self::Position(a), Self::Position(b)) | (Self::Vector(a), Self::Vector(b)) => {
                a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits())
            }
            (Self::ParamPosition(a), Self::ParamPosition(b)) => {
                a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits())
            }
            _ => self == other,
        }
    }
}
