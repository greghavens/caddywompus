//! The stream header.

use crate::error::{ErrorKind, Result, SabError};
use crate::format::{Format, MAGIC_LEN, Magic};
use crate::read::Tokenizer;
use crate::token::{Str, Token};

/// Bit of [`Header::flags`] that is set when the stream carries modelling history.
pub const HISTORY_FLAG: i64 = 1;

/// Bits of [`Header::flags`] holding the file-format revision (bits 1 to 7).
pub const REVISION_MASK: i64 = 0xFE;

/// The product id observed in the recovered streams; this crate's writer stores it in new
/// headers.
pub const FUSION_PRODUCT_ID: &str = "Autodesk Neutron";

/// The save version (divided by 100) [`version_for_kernel`] falls back to for a kernel version
/// string it cannot parse — the crate's current default, not a confirmed universal value.
pub const FUSION_VERSION: i64 = 22700;

/// Header versions (save version divided by 100) at or below this value carry no file-format
/// revision: the writer stores the revision in flags bits 1-7 only for save versions above
/// 2,100,000.
pub const UNREVISED_MAX_VERSION: i64 = 21000;

/// The file-format revision written by the 226.x and 227.x kernels (the shipped samples carry
/// it: flags 4 without history, 5 with).
pub const LEGACY_FORMAT_REVISION: i64 = 2;

/// The file-format revision written by the 229.x and 232.x kernels (the recovered 229.10
/// members and the current build's 232.8 members carry it: flags 2 without history, 3 with).
pub const CURRENT_FORMAT_REVISION: i64 = 1;

/// The first header version this crate's writer gives [`CURRENT_FORMAT_REVISION`]. Kernels
/// 228.x have not been observed, so where between 227 and 229 the revision changes is open
/// (UNCERTAIN item 6); the crate places it at 228.
pub const CURRENT_REVISION_MIN_VERSION: i64 = 22800;

/// Millimetres per model unit this crate's writer stores in the header of a body without
/// history: Fusion's model unit is the centimetre.
pub const FUSION_UNITS: f64 = 10.0;

/// The history-body units value [`history_units`] falls back to for a kernel version string
/// whose minor version it cannot parse: 30.0, the value the 227.3 kernel writes (the kernel
/// behind [`FUSION_VERSION`]).
pub const FALLBACK_HISTORY_UNITS: f64 = 30.0;

/// The absolute resolution observed in the recovered headers; this crate's writer stores it
/// in new headers.
pub const FUSION_RESABS: f64 = 1e-6;

/// The normal resolution observed in the recovered headers; this crate's writer stores it
/// in new headers.
pub const FUSION_RESNOR: f64 = 1e-10;

/// The units value this crate's writer stores in the header of a body with modelling history:
/// the writing kernel's minor version × 10.0 (20.0 for `ASM 227.2.x`, 30.0 for `227.3.x` and
/// `226.3.x`, 100.0 for `229.10.x`, 80.0 for `232.8.x`), or [`FALLBACK_HISTORY_UNITS`] when
/// the string is not `ASM <major>.<minor>…`.
///
/// It is not the model unit: never rescale the model from the history header.
pub fn history_units(kernel_version: &[u8]) -> f64 {
    match kernel_major_minor(kernel_version) {
        // A minor of at most nine digits converts to f64 exactly.
        #[allow(clippy::cast_precision_loss)]
        Some((_, minor)) => minor as f64 * 10.0,
        None => FALLBACK_HISTORY_UNITS,
    }
}

/// The file-format revision this crate's writer stores in flags bits 1-7 for a header
/// `version` (the save version divided by 100): none (0) up to [`UNREVISED_MAX_VERSION`],
/// [`LEGACY_FORMAT_REVISION`] below [`CURRENT_REVISION_MIN_VERSION`], and
/// [`CURRENT_FORMAT_REVISION`] from there on.
pub const fn format_revision_for_version(version: i64) -> i64 {
    if version <= UNREVISED_MAX_VERSION {
        0
    } else if version < CURRENT_REVISION_MIN_VERSION {
        LEGACY_FORMAT_REVISION
    } else {
        CURRENT_FORMAT_REVISION
    }
}

/// The header version (the save version divided by 100) for a kernel version string: the major
/// version times 100 (22600 for `ASM 226.3.0.65535 OSX`, 22700 for `ASM 227.3.1.65535 NT`),
/// or [`FUSION_VERSION`] when the string does not start with `ASM ` and a major version.
pub fn version_for_kernel(kernel_version: &[u8]) -> i64 {
    let Some((major, rest)) = kernel_major(kernel_version) else {
        return FUSION_VERSION;
    };
    if rest.first() != Some(&b'.') {
        return FUSION_VERSION;
    }
    major * 100
}

/// Parses a decimal field of one to nine digits at the start of `bytes`; returns it with the
/// bytes after it.
fn leading_number(bytes: &[u8]) -> Option<(i64, &[u8])> {
    let digits = bytes.iter().take_while(|b| b.is_ascii_digit()).count();
    if digits == 0 || digits > 9 {
        return None;
    }
    let value = bytes[..digits]
        .iter()
        .fold(0i64, |v, d| v * 10 + i64::from(d - b'0'));
    Some((value, &bytes[digits..]))
}

/// The major version of an `ASM <major>…` kernel string, with the bytes after it.
fn kernel_major(kernel_version: &[u8]) -> Option<(i64, &[u8])> {
    leading_number(kernel_version.strip_prefix(b"ASM ")?)
}

/// The major and minor version of an `ASM <major>.<minor>…` kernel string; the minor must
/// end the string or be followed by `.` or a space.
fn kernel_major_minor(kernel_version: &[u8]) -> Option<(i64, i64)> {
    let (major, rest) = kernel_major(kernel_version)?;
    let (minor, rest) = leading_number(rest.strip_prefix(b".")?)?;
    match rest.first() {
        None | Some(b'.' | b' ') => Some((major, minor)),
        Some(_) => None,
    }
}

/// The header that opens every stream: magic, four raw integers, then three string tokens and
/// three double tokens.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Header<'a> {
    /// The magic string, which fixes the integer width and byte order.
    pub magic: Magic,
    /// The save version divided by 100 (22700 for kernel 227.x).
    pub version: i64,
    /// Number of records; 0 when the end marker alone terminates the stream (always the case
    /// in the recovered corpus).
    pub record_count: i64,
    /// Number of entities in the top-level list that was saved.
    pub entity_count: i64,
    /// Bit 0: history present ([`HISTORY_FLAG`]); bits 1 to 7: file-format revision.
    pub flags: i64,
    /// Product id string ([`FUSION_PRODUCT_ID`] in the recovered files).
    pub product_id: Str<'a>,
    /// Kernel version string, for example `ASM 227.3.1.65535 NT`.
    pub kernel_version: Str<'a>,
    /// Local time of the save in `ctime` style without the newline, or empty.
    pub save_date: Str<'a>,
    /// Millimetres per model unit: 10.0 for bodies without history (Fusion's model unit is the
    /// centimetre); for bodies with history the writing kernel's minor version × 10.0
    /// ([`history_units`]), which is not a model unit.
    pub units: f64,
    /// Absolute (distance) resolution at save time.
    pub resabs: f64,
    /// Normal (angular) resolution at save time.
    pub resnor: f64,
}

impl<'a> Header<'a> {
    /// A header as this crate's writer builds it for the kernel named by `kernel_version`:
    /// `ASM BinaryFile4`, that kernel's version ([`version_for_kernel`]), record count 0, flags
    /// with that version's file-format revision ([`format_revision_for_version`]) and the
    /// history bit, product id [`FUSION_PRODUCT_ID`], and units [`FUSION_UNITS`] (or
    /// [`history_units`] with history). A header that was read is written back as it was
    /// stored; this constructor only builds new ones.
    pub fn fusion(
        kernel_version: &'a str,
        save_date: &'a str,
        entity_count: i64,
        history: bool,
    ) -> Self {
        let units = if history {
            history_units(kernel_version.as_bytes())
        } else {
            FUSION_UNITS
        };
        let version = version_for_kernel(kernel_version.as_bytes());
        Self {
            magic: Magic::ASM4,
            version,
            record_count: 0,
            entity_count,
            flags: format_revision_for_version(version) << 1 | i64::from(history),
            product_id: Str::from(FUSION_PRODUCT_ID),
            kernel_version: Str::from(kernel_version),
            save_date: Str::from(save_date),
            units,
            resabs: FUSION_RESABS,
            resnor: FUSION_RESNOR,
        }
    }

    /// The integer width and byte order of the stream.
    ///
    /// # Panics
    /// If `magic` is an `Asm` magic with a digit other than `4`, `5`, `8`, `9` (never the case
    /// for a parsed header).
    pub fn format(&self) -> Format {
        self.magic.format().expect("invalid magic digit")
    }

    /// Whether the history flag is set.
    pub const fn has_history(&self) -> bool {
        self.flags & HISTORY_FLAG != 0
    }

    /// Sets or clears the history flag.
    pub const fn set_history(&mut self, on: bool) {
        if on {
            self.flags |= HISTORY_FLAG;
        } else {
            self.flags &= !HISTORY_FLAG;
        }
    }

    /// The file-format revision (flags bits 1 to 7).
    pub const fn format_revision(&self) -> i64 {
        (self.flags & REVISION_MASK) >> 1
    }

    /// The full save version: `version` × 100 plus the format revision (2270002 for a
    /// 227.x stream at revision 2). Saturates for a version too large to scale.
    pub const fn full_version(&self) -> i64 {
        self.version
            .saturating_mul(100)
            .saturating_add(self.format_revision())
    }

    /// Parses the header at the start of `data`; returns it with the offset of the first byte
    /// after it.
    pub fn parse(data: &'a [u8]) -> Result<(Self, usize)> {
        let magic = Magic::parse(data).ok_or(if data.len() < MAGIC_LEN {
            SabError::new(ErrorKind::UnexpectedEof, 0)
        } else {
            SabError::new(ErrorKind::BadMagic, 0)
        })?;
        // `parse` only returns magics with a known format.
        let format = magic
            .format()
            .ok_or(SabError::new(ErrorKind::BadMagic, 0))?;
        let mut t = Tokenizer::at(data, MAGIC_LEN, format);
        let version = t.raw_int()?;
        let record_count = t.raw_int()?;
        let entity_count = t.raw_int()?;
        let flags = t.raw_int()?;
        let product_id = header_str(&mut t, "product id")?;
        let kernel_version = header_str(&mut t, "kernel version")?;
        let save_date = header_str(&mut t, "save date")?;
        let units = header_double(&mut t, "units")?;
        let resabs = header_double(&mut t, "resabs")?;
        let resnor = header_double(&mut t, "resnor")?;
        let header = Self {
            magic,
            version,
            record_count,
            entity_count,
            flags,
            product_id,
            kernel_version,
            save_date,
            units,
            resabs,
            resnor,
        };
        Ok((header, t.offset()))
    }

    /// Number of bytes the header occupies.
    pub fn encoded_len(&self) -> usize {
        let w = self.format().width();
        let strs = [self.product_id, self.kernel_version, self.save_date]
            .iter()
            .map(|s| Token::Str(*s).encoded_len(w))
            .sum::<usize>();
        MAGIC_LEN + 4 * usize::from(w) + strs + 3 * 9
    }

    /// Bit-exact equality: like `==`, but the doubles compare by bit pattern.
    pub fn bit_eq(&self, other: &Self) -> bool {
        let a = (self.units, self.resabs, self.resnor);
        let b = (other.units, other.resabs, other.resnor);
        Self {
            units: 0.0,
            resabs: 0.0,
            resnor: 0.0,
            ..*self
        } == Self {
            units: 0.0,
            resabs: 0.0,
            resnor: 0.0,
            ..*other
        } && a.0.to_bits() == b.0.to_bits()
            && a.1.to_bits() == b.1.to_bits()
            && a.2.to_bits() == b.2.to_bits()
    }
}

fn header_str<'a>(t: &mut Tokenizer<'a>, field: &'static str) -> Result<Str<'a>> {
    let offset = t.offset();
    match t.next_token()? {
        Some(Token::Str(s)) => Ok(s),
        Some(other) => Err(SabError::new(
            ErrorKind::BadHeaderToken {
                field,
                tag: other.tag(),
            },
            offset,
        )),
        None => Err(SabError::new(ErrorKind::UnexpectedEof, offset)),
    }
}

fn header_double(t: &mut Tokenizer<'_>, field: &'static str) -> Result<f64> {
    let offset = t.offset();
    match t.next_token()? {
        Some(Token::Double(v)) => Ok(v),
        Some(other) => Err(SabError::new(
            ErrorKind::BadHeaderToken {
                field,
                tag: other.tag(),
            },
            offset,
        )),
        None => Err(SabError::new(ErrorKind::UnexpectedEof, offset)),
    }
}
