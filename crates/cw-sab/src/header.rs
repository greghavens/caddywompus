//! The stream header.
//!
//! The header stores the save version divided by 100 (the *header version*, `major × 100 +
//! minor` of the target kernel) and, in flags bits 1-7, the file-format revision of that
//! kernel. Together they give the *full version* (`header version × 100 + revision`), which
//! decides what else the stream holds: the header block of strings and doubles, the history
//! flag, the product word of the markers and the magic the writer uses.

use crate::error::{ErrorKind, Result, SabError};
use crate::format::{Endian, Format, MAGIC_LEN, Magic};
use crate::read::Tokenizer;
use crate::token::{Str, Token};
use crate::typed::TypedReader;

/// Bit of [`Header::flags`] that is set when the stream carries modelling history.
pub const HISTORY_FLAG: i64 = 1;

/// Bits of [`Header::flags`] holding the file-format revision (bits 1 to 7).
pub const REVISION_MASK: i64 = 0xFE;

/// The product id this crate's writer stores in new headers. No reader checks the product id
/// (any string is accepted, an empty one too); a stream that was read keeps its own.
pub const PRODUCT_ID: &str = "caddywompus";

/// The major version of the newest kernel: newer save versions are refused.
pub const CURRENT_KERNEL_MAJOR: i64 = 232;

/// The minor version of the newest kernel. When saving for a kernel from 223 on, a minor up
/// to this value is stored as 0.
pub const CURRENT_KERNEL_MINOR: i64 = 8;

/// The file-format revision of the newest kernel (flags 2 without history, 3 with).
pub const CURRENT_FORMAT_REVISION: i64 = 1;

/// The newest full version the reader accepts: the newest kernel's version with its revision.
pub const MAX_FULL_VERSION: i64 = 2_320_801;

/// The first header version whose flags carry a file-format revision: the reader adds the
/// revision to the full version from this header version on.
pub const REVISED_MIN_VERSION: i64 = 21000;

/// The first full version whose header carries the block of three strings and three doubles.
pub const BLOCK_MIN_FULL_VERSION: i64 = 20000;

/// The first save version (header version times 100) whose flags carry the history bit.
pub const HISTORY_BIT_MIN_FULL_VERSION: i64 = 10700;

/// The first full version whose markers name the product `ASM` rather than `ACIS`.
pub const ASM_MARKER_MIN_FULL_VERSION: i64 = 2_180_005;

/// The first full version the writer gives an `ASM BinaryFile` magic; older streams get the
/// legacy `ACIS BinaryFile`.
pub const ASM_MAGIC_MIN_FULL_VERSION: i64 = 2_190_003;

/// The largest header version the header check accepts.
pub const MAX_HEADER_VERSION: i64 = 32000;

/// Flags at or above this value fail the header check.
pub const FLAGS_LIMIT: i64 = 200;

/// From this header version on, the flags must carry a revision (be at least 2).
pub const REVISION_REQUIRED_MIN_VERSION: i64 = 22000;

/// The record and entity counts must stay below this value.
pub const COUNT_LIMIT: i64 = 1 << 28;

/// Millimetres per model unit this crate's writer stores in the header of a body without
/// history: Fusion's model unit is the centimetre.
pub const FUSION_UNITS: f64 = 10.0;

/// The history-body units value [`history_units`] falls back to for a kernel version string
/// whose minor version it cannot parse: 30.0, the value the 227.3 kernel writes.
pub const FALLBACK_HISTORY_UNITS: f64 = 30.0;

/// The kernel's absolute resolution, which Fusion never changes: a restore compares the
/// stored value with it, and this crate's writer stores it in new headers.
pub const FUSION_RESABS: f64 = 1e-6;

/// The kernel's normal resolution, which Fusion never changes: a restore compares the stored
/// value with it, and this crate's writer stores it in new headers.
pub const FUSION_RESNOR: f64 = 1e-10;

/// How far a stored resolution may differ from the kernel's before a restore warns
/// ([`Header::tolerance_mismatch`]); a difference of exactly this much does not warn.
pub const TOLERANCE_MISMATCH_LIMIT: f64 = 1e-11;

/// The code of the warning [`Header::tolerance_mismatch`] reports; the restore continues.
pub const TOLERANCE_MISMATCH_CODE: u32 = 65014;

/// The units value Fusion stores in the header of a body with modelling history: the writing
/// kernel's own minor version × 10.0 (20.0 for `ASM 227.2.x`, 30.0 for `227.3.x` and
/// `226.3.x`, 100.0 for `229.10.x`, 80.0 for `232.8.x`), or [`FALLBACK_HISTORY_UNITS`] when
/// the string is not `ASM <major>.<minor>…`. Fusion hands the kernel its minor version where
/// the units value goes and the kernel stores ten times what it is given.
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

/// The file-format revision of kernel `major`: 0 below 210, then a fixed value per major (the
/// table is not monotonic: 224 has 1 and 225 has 3). `None` above [`CURRENT_KERNEL_MAJOR`]
/// or for a negative major.
pub const fn format_revision_for_major(major: i64) -> Option<i64> {
    Some(match major {
        0..=209 => 0,
        210 => 2,
        211 => 5,
        212 => 13,
        213 => 9,
        214 => 4,
        215 => 12,
        216 => 4,
        217 => 2,
        218 => 6,
        219 => 4,
        220..=223 => 2,
        224 => 1,
        225 => 3,
        226 | 227 => 2,
        228..=CURRENT_KERNEL_MAJOR => 1,
        _ => return None,
    })
}

/// The file-format revision written for header `version` (the save version divided by 100):
/// that of its major version, `version / 100` ([`format_revision_for_major`]). `None` for a
/// negative version or one past the newest kernel.
pub const fn format_revision_for_version(version: i64) -> Option<i64> {
    if version < 0 {
        return None;
    }
    format_revision_for_major(version / 100)
}

/// The largest minor a save version of kernel `major` may name, or `None` when the major has
/// no limit; `Err` for a major the kernel cannot save for at all.
const fn minor_limit(major: i64) -> Result<Option<(i64, i64)>, ()> {
    Ok(match major {
        1 => Some((5, 8)),
        2 | 3 => Some((0, 1)),
        4..=7 => Some((0, 0)),
        208..=219 => None,
        220 => Some((0, 3)),
        221 => Some((0, 4)),
        222 => Some((0, 3)),
        223 => Some((0, 23)),
        224 => Some((0, 6)),
        225 => Some((0, 8)),
        226 => Some((0, 6)),
        227 | 228 | 230 => Some((0, 7)),
        229 => Some((0, 10)),
        231 => Some((0, 6)),
        232 => Some((0, 8)),
        _ => return Err(()),
    })
}

/// The header version the kernel writes when asked to save for kernel `major.minor`.
///
/// `0.0` asks for the current kernel and saves like 232.8. The version is encoded as
/// `major × 100 + minor`, so a minor of 100 or more spills into the major (215.100 saves and
/// is checked as 216.0). The minor is checked against the major's range and stored as 0 for
/// majors 220 to 222 and, from 223 on, whenever it is at most [`CURRENT_KERNEL_MINOR`] (so
/// 227.8 saves as 22700, while 229.10 keeps its minor: 22910). Majors 208 to 219 have no
/// minor limit and keep it.
///
/// # Errors
/// [`ErrorKind::UnsupportedVersion`] (with `major × 100 + minor`) for a major the kernel
/// cannot save for (0 with a minor other than 0, 8 to 207, or past [`CURRENT_KERNEL_MAJOR`])
/// or a minor outside its range.
pub fn save_version(major: i64, minor: i64) -> Result<i64> {
    let requested = major.saturating_mul(100).saturating_add(minor);
    let unsupported = SabError::new(ErrorKind::UnsupportedVersion(requested), 0);
    if major == 0 && minor == 0 {
        return save_version(CURRENT_KERNEL_MAJOR, CURRENT_KERNEL_MINOR);
    }
    if major < 0 || minor < 0 || requested >= i64::from(i32::MAX) {
        return Err(unsupported);
    }
    let (major, minor) = (requested / 100, requested % 100);
    let limit = minor_limit(major).map_err(|()| unsupported)?;
    // From 223 on a minor up to the current kernel's is stored as 0 before any check; 220 to
    // 222 check the minor, then store 0.
    let current = major >= 223 && minor <= CURRENT_KERNEL_MINOR;
    if let Some((low, high)) = limit
        && !current
        && (minor < low || minor > high)
    {
        return Err(unsupported);
    }
    let collapsed = current || (220..=222).contains(&major);
    Ok(major * 100 + if collapsed { 0 } else { minor })
}

/// The header version Fusion saves with for the kernel named by `kernel_version`: Fusion
/// asks for the kernel's major with minor 0, so the header version is the major × 100
/// (22600 for `ASM 226.3.0.65535 OSX`, 22900 for `ASM 229.10.0.65535 NT`).
///
/// # Errors
/// [`ErrorKind::BadKernelVersion`] when the string is not `ASM <major>.…`, and the errors of
/// [`save_version`].
pub fn version_for_kernel(kernel_version: &[u8]) -> Result<i64> {
    let Some((major, rest)) = kernel_major(kernel_version) else {
        return Err(SabError::new(ErrorKind::BadKernelVersion, 0));
    };
    if rest.first() != Some(&b'.') {
        return Err(SabError::new(ErrorKind::BadKernelVersion, 0));
    }
    save_version(major, 0)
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

/// The last time a save date is written for: the end of the year 3000, in seconds since
/// 1970 (UTC).
pub const LAST_DATED_TIME: i64 = 32_535_215_999;

/// The save date a new header carries: the local time `unix_time + utc_offset` (seconds) in
/// the 24-character form `Www Mmm DD hh:mm:ss yyyy`, the day of the month padded with a zero.
/// The kernel writes an empty date when its timestamp option is off (pass `""` then) or when
/// the time cannot be formatted: a negative `unix_time` or one after [`LAST_DATED_TIME`].
pub fn save_date(unix_time: i64, utc_offset: i64) -> String {
    const DAYS: [&str; 7] = ["Thu", "Fri", "Sat", "Sun", "Mon", "Tue", "Wed"];
    const MONTHS: [&str; 12] = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ];
    if !(0..=LAST_DATED_TIME).contains(&unix_time) {
        return String::new();
    }
    let Some(local) = unix_time.checked_add(utc_offset) else {
        return String::new();
    };
    let days = local.div_euclid(86_400);
    let secs = local.rem_euclid(86_400);
    // Civil date from days since 1970-01-01 (proleptic Gregorian).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!(
        "{} {} {:02} {:02}:{:02}:{:02} {}",
        DAYS[days.rem_euclid(7) as usize],
        MONTHS[(month - 1) as usize],
        day,
        secs / 3600,
        secs % 3600 / 60,
        secs % 60,
        year
    )
}

/// The full version of header `version` with `flags`: `version × 100`, plus the revision
/// (flags bits 1-7) from [`REVISED_MIN_VERSION`] on. Saturates for a version too large to
/// scale.
pub const fn full_version(version: i64, flags: i64) -> i64 {
    let base = version.saturating_mul(100);
    if version >= REVISED_MIN_VERSION {
        base.saturating_add((flags & REVISION_MASK) >> 1)
    } else {
        base
    }
}

/// The kernel's check of the four header integers.
fn check_header_ints(
    version: i64,
    records: i64,
    entities: i64,
    flags: i64,
) -> Result<(), &'static str> {
    if !(1..=MAX_HEADER_VERSION).contains(&version) {
        return Err("version out of range");
    }
    if !(0..FLAGS_LIMIT).contains(&flags) {
        return Err("flags out of range");
    }
    if version >= REVISION_REQUIRED_MIN_VERSION && flags < 2 {
        return Err("flags carry no format revision");
    }
    if !(0..COUNT_LIMIT).contains(&records) || !(0..COUNT_LIMIT).contains(&entities) {
        return Err("record or entity count out of range");
    }
    Ok(())
}

/// The full-version checks the kernel applies after reading the header integers, in its
/// order: too old, then the old range it does not read, then newer than the kernel.
fn check_full_version(full: i64) -> Result<(), ErrorKind> {
    if full < 10_500 {
        Err(ErrorKind::SaveVersionTooOld(full))
    } else if (80_000..2_080_000).contains(&full) {
        Err(ErrorKind::IncompatibleSaveVersion(full))
    } else if full > MAX_FULL_VERSION {
        Err(ErrorKind::SaveVersionTooNew(full))
    } else {
        Ok(())
    }
}

/// The reason given when the data ends inside the magic or the header integers.
const HEADER_CUT_SHORT: &str = "data ends inside the header";

/// The four header integers and the format they were read in.
struct HeaderInts {
    format: Format,
    version: i64,
    records: i64,
    entities: i64,
    flags: i64,
    /// Offset of the first byte after them.
    end: usize,
}

/// Reads `N` little-endian 32-bit words at `at`.
fn words<const N: usize>(data: &[u8], at: usize) -> Result<[u32; N]> {
    let bytes = data
        .get(at..at + 4 * N)
        .ok_or(SabError::new(ErrorKind::BadHeader(HEADER_CUT_SHORT), at))?;
    let mut out = [0; N];
    for (w, b) in out.iter_mut().zip(bytes.as_chunks::<4>().0) {
        *w = u32::from_le_bytes(*b);
    }
    Ok(out)
}

/// Detects the integer format of a header whose magic does not fix it, as the kernel does:
/// 4-byte little-endian first (unless 8-byte little-endian also fits and its full header
/// passes the check), then 4-byte big-endian, then 8-byte little-endian, then 8-byte
/// big-endian. An 8-byte value whose high word is not zero reads as -1.
fn detect(data: &[u8]) -> Result<HeaderInts> {
    let at = MAGIC_LEN;
    let w = words::<4>(data, at)?;
    let int = |v: u32| i64::from(v.cast_signed());
    let swap = u32::swap_bytes;
    let in_version = |v: u32| (1..=MAX_HEADER_VERSION).contains(&i64::from(v));
    let in_count = |v: u32| i64::from(v) < COUNT_LIMIT;
    let p8le = w[1] == 0 && in_version(w[0]) && w[3] == 0 && in_count(w[2]);
    let p8be = w[0] == 0 && in_version(swap(w[1])) && w[2] == 0 && in_count(swap(w[3]));
    let le = [int(w[0]), int(w[1]), int(w[2]), int(w[3])];
    let be = le.map(|v| int(swap(v as u32)));
    let p4le = check_header_ints(le[0], le[1], le[2], le[3]).is_ok();
    let p4be = check_header_ints(be[0], be[1], be[2], be[3]).is_ok();
    let narrow = |format, v: [i64; 4]| HeaderInts {
        format,
        version: v[0],
        records: v[1],
        entities: v[2],
        flags: v[3],
        end: at + 16,
    };
    // The four 8-byte values from eight words; `big` swaps each word and puts the high word
    // first.
    let wide = |big: bool| -> Result<Option<HeaderInts>> {
        let w = words::<8>(data, at)?;
        let v: [i64; 4] = std::array::from_fn(|i| {
            let (hi, lo) = if big {
                (swap(w[2 * i]), swap(w[2 * i + 1]))
            } else {
                (w[2 * i + 1], w[2 * i])
            };
            if hi == 0 { i64::from(lo) } else { -1 }
        });
        let format = Format::new(8, if big { Endian::Big } else { Endian::Little });
        Ok(check_header_ints(v[0], v[1], v[2], v[3])
            .is_ok()
            .then(|| HeaderInts {
                format: format.unwrap_or(Format::LE8),
                version: v[0],
                records: v[1],
                entities: v[2],
                flags: v[3],
                end: at + 32,
            }))
    };
    let mut p8le = p8le;
    if p8le && p4le {
        if let Ok(Some(h)) = wide(false) {
            return Ok(h);
        }
        p8le = false;
    }
    if p4le {
        return Ok(narrow(Format::LE4, le));
    }
    if p4be {
        let be4 = Format::new(4, Endian::Big).unwrap_or(Format::LE4);
        return Ok(narrow(be4, be));
    }
    for (plausible, big) in [(p8le, false), (p8be, true)] {
        if plausible {
            return wide(big)?.ok_or(SabError::new(
                ErrorKind::BadHeader("no integer format fits the header"),
                at,
            ));
        }
    }
    Err(SabError::new(
        ErrorKind::BadHeader("no integer format fits the header"),
        at,
    ))
}

/// Reads the four header integers in the format `magic` fixes. Data that ends inside them, or
/// an 8-byte value outside the signed 32-bit range, fails the header like the checks do.
fn fixed(data: &[u8], format: Format) -> Result<HeaderInts> {
    let mut t = Tokenizer::at(data, MAGIC_LEN, format);
    let mut int = || {
        t.raw_int().map_err(|e| {
            let why = match e.kind {
                ErrorKind::IntegerOutOfRange(_) => "header integer outside the 32-bit range",
                _ => HEADER_CUT_SHORT,
            };
            SabError::new(ErrorKind::BadHeader(why), e.offset)
        })
    };
    let version = int()?;
    let records = int()?;
    let entities = int()?;
    let flags = int()?;
    check_header_ints(version, records, entities, flags)
        .map_err(|why| SabError::new(ErrorKind::BadHeader(why), MAGIC_LEN))?;
    Ok(HeaderInts {
        format,
        version,
        records,
        entities,
        flags,
        end: t.offset(),
    })
}

/// The header that opens every stream: magic, four raw integers, then (from full version
/// [`BLOCK_MIN_FULL_VERSION`] on) three string tokens and three double tokens.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Header<'a> {
    /// The magic string.
    pub magic: Magic,
    /// The integer width and byte order of the stream: the one the magic fixes, or the one
    /// detected from the header integers.
    pub format: Format,
    /// The save version divided by 100 (22700 for kernel 227.x).
    pub version: i64,
    /// Number of records; 0 when the end marker alone terminates the stream (always the case
    /// in the sample corpus).
    pub record_count: i64,
    /// Number of entities in the top-level list that was saved.
    pub entity_count: i64,
    /// Bit 0: history present ([`HISTORY_FLAG`]); bits 1 to 7: file-format revision.
    pub flags: i64,
    /// Product id string ([`PRODUCT_ID`] in new headers; never checked by a reader). Empty and not
    /// written when the header has no block ([`Header::has_block`]); so are the strings and
    /// doubles below.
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
    /// A header as Fusion builds it for the kernel named by `kernel_version`: that kernel's
    /// header version ([`version_for_kernel`]), record count 0, flags with that version's
    /// file-format revision ([`format_revision_for_version`]) above save version 2,100,000
    /// (the header version times 100, without the revision) and the history bit from save
    /// version [`HISTORY_BIT_MIN_FULL_VERSION`], product id
    /// [`PRODUCT_ID`], and units [`FUSION_UNITS`] (or [`history_units`] with history).
    /// The magic is `ASM BinaryFile4` (4-byte little-endian integers), or the legacy magic
    /// in the same format below [`ASM_MAGIC_MIN_FULL_VERSION`]. A header that was read is
    /// written back as it was stored; this constructor only builds new ones.
    ///
    /// # Errors
    /// The errors of [`version_for_kernel`].
    pub fn fusion(
        kernel_version: &'a str,
        save_date: &'a str,
        entity_count: i64,
        history: bool,
    ) -> Result<Self> {
        let version = version_for_kernel(kernel_version.as_bytes())?;
        let revision = format_revision_for_version(version)
            .ok_or(SabError::new(ErrorKind::UnsupportedVersion(version), 0))?;
        let full = version * 100 + revision;
        // The flags depend on the save version: the header version without the revision.
        let save = version * 100;
        let mut flags = if save > 2_100_000 { revision << 1 } else { 0 };
        if history && save >= HISTORY_BIT_MIN_FULL_VERSION {
            flags |= HISTORY_FLAG;
        }
        let units = if history {
            history_units(kernel_version.as_bytes())
        } else {
            FUSION_UNITS
        };
        Ok(Self {
            magic: if full < ASM_MAGIC_MIN_FULL_VERSION {
                Magic::Legacy
            } else {
                Magic::ASM4
            },
            format: Format::LE4,
            version,
            record_count: 0,
            entity_count,
            flags,
            product_id: Str::from(PRODUCT_ID),
            kernel_version: Str::from(kernel_version),
            save_date: Str::from(save_date),
            units,
            resabs: FUSION_RESABS,
            resnor: FUSION_RESNOR,
        })
    }

    /// The integer width and byte order of the stream.
    pub const fn format(&self) -> Format {
        self.format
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

    /// The full save version ([`full_version`]): `version` × 100 plus, from header version
    /// [`REVISED_MIN_VERSION`] on, the format revision (2270002 for a 227.x stream at
    /// revision 2).
    pub const fn full_version(&self) -> i64 {
        full_version(self.version, self.flags)
    }

    /// Whether the header carries the block of three strings and three doubles: from full
    /// version [`BLOCK_MIN_FULL_VERSION`] on.
    pub const fn has_block(&self) -> bool {
        self.full_version() >= BLOCK_MIN_FULL_VERSION
    }

    /// Whether a restore warns that the stored resolutions differ from the kernel's own
    /// ([`FUSION_RESABS`], [`FUSION_RESNOR`]): a header with the block whose resabs, or else
    /// resnor, differs from it by more than [`TOLERANCE_MISMATCH_LIMIT`]. The warning carries
    /// code [`TOLERANCE_MISMATCH_CODE`] and the restore continues.
    pub fn tolerance_mismatch(&self) -> bool {
        self.has_block()
            && ((self.resabs - FUSION_RESABS).abs() > TOLERANCE_MISMATCH_LIMIT
                || (self.resnor - FUSION_RESNOR).abs() > TOLERANCE_MISMATCH_LIMIT)
    }

    /// The word that names the product in the stream's markers
    /// ([`crate::record::marker_word`]).
    pub const fn marker_word(&self) -> &'static [u8] {
        crate::record::marker_word(self.full_version())
    }

    /// Parses the header at the start of `data`; returns it with the offset of the first byte
    /// after it.
    ///
    /// The magic must be the legacy one or start with `ASM BinaryFile`. The digits `4`, `5`,
    /// `8`, `9` fix the integer format; for the other magics it is detected from the header
    /// integers. The integers must pass the kernel's checks (version 1 to 32000, flags below
    /// 200 and carrying a revision from version 22000 on, counts below 2^28) and the full
    /// version must be one the kernel reads.
    pub fn parse(data: &'a [u8]) -> Result<(Self, usize)> {
        let magic = Magic::parse(data).ok_or(if data.len() < MAGIC_LEN {
            SabError::new(ErrorKind::BadHeader(HEADER_CUT_SHORT), 0)
        } else {
            SabError::new(ErrorKind::BadMagic, 0)
        })?;
        let ints = match magic.format() {
            Some(format) => fixed(data, format)?,
            None => detect(data)?,
        };
        let full = full_version(ints.version, ints.flags);
        check_full_version(full).map_err(|kind| SabError::new(kind, MAGIC_LEN))?;
        let mut t = TypedReader::new(Tokenizer::at(data, ints.end, ints.format));
        let empty = Str::from("");
        let mut header = Self {
            magic,
            format: ints.format,
            version: ints.version,
            record_count: ints.records,
            entity_count: ints.entities,
            flags: ints.flags,
            product_id: empty,
            kernel_version: empty,
            save_date: empty,
            units: 0.0,
            resabs: 0.0,
            resnor: 0.0,
        };
        if header.has_block() {
            // Typed reads: a string takes tag 0x07, 0x08 or 0x09 (else the integer mismatch),
            // a double tag 0x06 (else the real mismatch); an embedded text block may supply
            // any of them, and binary tokens the rest once its text runs out.
            header.product_id = t.string()?;
            header.kernel_version = t.string()?;
            header.save_date = t.string()?;
            header.units = t.double()?;
            header.resabs = t.double()?;
            header.resnor = t.double()?;
        }
        // Without a record count the stream ends with a marker, which 1.05 did not write.
        if ints.records == 0 && full < 10_600 {
            return Err(SabError::new(
                ErrorKind::BadHeader("no record count before version 1.06"),
                MAGIC_LEN,
            ));
        }
        // Text a block still holds after the header carries into the first name read, which
        // cannot take it.
        t.refuse_pending_text()?;
        Ok((header, t.offset()))
    }

    /// Number of bytes the header occupies.
    pub fn encoded_len(&self) -> usize {
        let w = self.format.width();
        let block = if self.has_block() {
            [self.product_id, self.kernel_version, self.save_date]
                .iter()
                .map(|s| Token::Str(*s).encoded_len(w))
                .sum::<usize>()
                + 3 * 9
        } else {
            0
        };
        MAGIC_LEN + 4 * usize::from(w) + block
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
