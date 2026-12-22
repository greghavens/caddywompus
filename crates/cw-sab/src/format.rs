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

/// The magic string at the start of a stream. The digits `4`, `5`, `8` and `9` fix the integer
/// width and byte order; the other magics leave them to be detected from the header integers
/// (see [`crate::Header::parse`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Magic {
    /// `ASM BinaryFile` followed by any byte. For the digits `4`, `5`, `8` and `9`, clearing
    /// bit 0 of the digit gives the width in bytes of integer, pointer and enumeration tokens
    /// and bit 0 set means big-endian; any other byte reads like the legacy magic.
    Asm(u8),
    /// The legacy `ACIS BinaryFile`, without a width digit.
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

impl Magic {
    /// `ASM BinaryFile4`: 4-byte little-endian integers (the usual form).
    pub const ASM4: Self = Self::Asm(b'4');
    /// `ASM BinaryFile8`: 8-byte little-endian integers.
    pub const ASM8: Self = Self::Asm(b'8');

    /// Recognise the first [`MAGIC_LEN`] bytes of a stream: the legacy magic, or
    /// [`MAGIC_PREFIX`] followed by any byte (only the prefix is compared, as the kernel does).
    pub fn parse(bytes: &[u8]) -> Option<Self> {
        let bytes: &[u8; MAGIC_LEN] = bytes.get(..MAGIC_LEN)?.try_into().ok()?;
        if bytes == LEGACY_MAGIC {
            return Some(Self::Legacy);
        }
        bytes
            .starts_with(MAGIC_PREFIX)
            .then_some(Self::Asm(bytes[MAGIC_LEN - 1]))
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

    /// The 15 bytes of the magic string. An `Asm` byte other than `4`, `5`, `8`, `9` is
    /// written as given.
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

    /// The integer width and byte order this magic fixes, or `None` for the legacy magic and an
    /// `Asm` byte other than `4`, `5`, `8`, `9`, whose format is detected from the header.
    pub fn format(self) -> Option<Format> {
        match self {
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
            Self::Legacy | Self::Asm(_) => None,
        }
    }
}
