//! Stream variants: the magic string, integer width and byte order.

/// Length in bytes of every magic string.
pub const MAGIC_LEN: usize = 15;

/// The 14-byte prefix of the current magic strings; a width digit follows it.
pub const MAGIC_PREFIX: &[u8; 14] = b"ASM BinaryFile";

/// The legacy magic string, which carries no width digit.
pub const LEGACY_MAGIC: &[u8; MAGIC_LEN] = b"ACIS BinaryFile";

/// Byte order of the multi-byte numbers in a stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Endian {
    /// Least significant byte first (the byte order of every stream in the recovered corpus).
    Little,
    /// Most significant byte first.
    Big,
}

/// The magic string at the start of a stream, which fixes its integer width and byte order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Magic {
    /// `ASM BinaryFile` followed by one of the digits `4`, `5`, `8` or `9`. Clearing bit 0 of
    /// the digit gives the width in bytes of integer, pointer and enumeration tokens; bit 0
    /// set means big-endian.
    Asm(u8),
    /// The legacy `ACIS BinaryFile`, without a width digit (see [`LEGACY_FORMAT`]).
    Legacy,
}

/// Integer width and byte order of a stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Format {
    width: u8,
    endian: Endian,
}

impl Format {
    /// 4-byte little-endian integers (`ASM BinaryFile4`, the usual form).
    pub const LE4: Self = Self {
        width: 4,
        endian: Endian::Little,
    };
    /// 8-byte little-endian integers (`ASM BinaryFile8`).
    pub const LE8: Self = Self {
        width: 8,
        endian: Endian::Little,
    };

    /// A format with `width`-byte integers; `None` unless `width` is 4 or 8.
    pub const fn new(width: u8, endian: Endian) -> Option<Self> {
        match width {
            4 | 8 => Some(Self { width, endian }),
            _ => None,
        }
    }

    /// Width in bytes (4 or 8) of the header integers and of integer, pointer and enumeration
    /// tokens.
    pub const fn width(self) -> u8 {
        self.width
    }

    /// Byte order of every multi-byte number.
    pub const fn endian(self) -> Endian {
        self.endian
    }
}

/// The format the legacy magic reads as: 4-byte little-endian integers, even though the magic
/// states neither width nor byte order. No recovered sample uses this magic (UNCERTAIN item 2).
pub const LEGACY_FORMAT: Format = Format::LE4;

impl Magic {
    /// `ASM BinaryFile4`: 4-byte little-endian integers (the usual form).
    pub const ASM4: Self = Self::Asm(b'4');
    /// `ASM BinaryFile8`: 8-byte little-endian integers.
    pub const ASM8: Self = Self::Asm(b'8');

    /// Recognise the first [`MAGIC_LEN`] bytes of a stream.
    pub fn parse(bytes: &[u8]) -> Option<Self> {
        let bytes: &[u8; MAGIC_LEN] = bytes.get(..MAGIC_LEN)?.try_into().ok()?;
        if bytes == LEGACY_MAGIC {
            return Some(Self::Legacy);
        }
        let digit = bytes[MAGIC_LEN - 1];
        (bytes.starts_with(MAGIC_PREFIX) && matches!(digit, b'4' | b'5' | b'8' | b'9'))
            .then_some(Self::Asm(digit))
    }

    /// The current magic for a format: `ASM BinaryFile` plus the matching digit.
    pub const fn for_format(format: Format) -> Self {
        Self::Asm(match (format.width, format.endian) {
            (4, Endian::Little) => b'4',
            (4, Endian::Big) => b'5',
            (8, Endian::Little) => b'8',
            _ => b'9',
        })
    }

    /// The 15 bytes of the magic string. An `Asm` digit other than `4`, `5`, `8`, `9` is
    /// written as given; [`Magic::format`] rejects it.
    pub fn bytes(self) -> [u8; MAGIC_LEN] {
        match self {
            Self::Legacy => *LEGACY_MAGIC,
            Self::Asm(digit) => {
                let mut out = [0; MAGIC_LEN];
                out[..MAGIC_PREFIX.len()].copy_from_slice(MAGIC_PREFIX);
                out[MAGIC_LEN - 1] = digit;
                out
            }
        }
    }

    /// The integer width and byte order this magic stands for, or `None` for an `Asm` digit
    /// other than `4`, `5`, `8`, `9`.
    pub fn format(self) -> Option<Format> {
        match self {
            Self::Legacy => Some(LEGACY_FORMAT),
            Self::Asm(digit @ (b'4' | b'5' | b'8' | b'9')) => {
                let digit = digit - b'0';
                Some(Format {
                    width: digit & !1,
                    endian: if digit & 1 == 1 {
                        Endian::Big
                    } else {
                        Endian::Little
                    },
                })
            }
            Self::Asm(_) => None,
        }
    }
}
