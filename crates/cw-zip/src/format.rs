//! Record layouts, field constants and the field value types of the ZIP format.
//!
//! The constants whose names start with `VERSION_`, `DEFAULT_` and `DOS_` are the values Fusion
//! writes into its design archives.

use crate::error::{Result, ZipError};

/// Signature of a local file header.
pub const LOCAL_HEADER_SIGNATURE: u32 = 0x0403_4b50;
/// Signature of a central directory file header.
pub const CENTRAL_HEADER_SIGNATURE: u32 = 0x0201_4b50;
/// Signature of the end-of-central-directory record.
pub const END_OF_CENTRAL_DIRECTORY_SIGNATURE: u32 = 0x0605_4b50;
/// Signature of the ZIP64 end-of-central-directory locator.
pub const ZIP64_LOCATOR_SIGNATURE: u32 = 0x0706_4b50;
/// Signature of the ZIP64 end-of-central-directory record.
pub const ZIP64_END_SIGNATURE: u32 = 0x0606_4b50;

/// Length of the fixed part of a local file header.
pub const LOCAL_HEADER_LEN: usize = 30;
/// Length of the fixed part of a central directory file header.
pub const CENTRAL_HEADER_LEN: usize = 46;
/// Length of the end-of-central-directory record without its comment.
pub const END_OF_CENTRAL_DIRECTORY_LEN: usize = 22;
/// Length of the ZIP64 end-of-central-directory locator.
pub const ZIP64_LOCATOR_LEN: usize = 20;
/// Length of the fixed part of the ZIP64 end-of-central-directory record.
pub const ZIP64_END_LEN: usize = 56;
/// Longest stretch at the end of an archive searched for the end-of-central-directory
/// record: the record and the longest comment.
pub const END_SEARCH_LEN: usize = END_OF_CENTRAL_DIRECTORY_LEN + MAX_COMMENT_LEN;

/// Header id of the ZIP64 extended information extra field.
pub const ZIP64_EXTRA_ID: u16 = 0x0001;
/// Header id of the WinZip AES extra field.
pub const AES_EXTRA_ID: u16 = 0x9901;
/// Method code of an AES-encrypted entry; the real method is in its AES extra field.
pub const METHOD_AES: u16 = 99;
/// Longest archive comment the format allows.
pub const MAX_COMMENT_LEN: usize = u16::MAX as usize;

/// Host system code for Unix in the high byte of "version made by".
pub const HOST_UNIX: u8 = 3;
/// ZIP specification version (4.6) in the low byte of "version made by".
pub const SPEC_VERSION: u8 = 46;
/// "Version made by" written on every entry: Unix host, specification 4.6.
pub const VERSION_MADE_BY: u16 = ((HOST_UNIX as u16) << 8) | SPEC_VERSION as u16;
/// "Version needed to extract" written for directory entries (1.0).
pub const VERSION_NEEDED_DIRECTORY: u16 = 10;
/// "Version needed to extract" written for file entries, Stored ones included (2.0).
pub const VERSION_NEEDED_FILE: u16 = 20;

/// General-purpose flag bit: the entry is encrypted.
pub const FLAG_ENCRYPTED: u16 = 1 << 0;
/// General-purpose flag bit: sizes and CRC follow the data in a data descriptor.
pub const FLAG_DATA_DESCRIPTOR: u16 = 1 << 3;
/// General-purpose flag bit: the name and comment are UTF-8.
pub const FLAG_UTF8: u16 = 1 << 11;
/// The general-purpose flag bits a local header must share with the central directory (bits 0
/// to 3: encryption, the method options and the data descriptor).
pub const LOCAL_FLAG_MASK: u16 = 0x000f;

/// Optional signature at the start of a data descriptor.
pub const DATA_DESCRIPTOR_SIGNATURE: u32 = 0x0807_4b50;
/// Length of a data descriptor without its optional signature: CRC-32, compressed size, size.
pub const DATA_DESCRIPTOR_LEN: usize = 12;
/// Longest data descriptor a reader looks at: the signature and the three fields.
pub const DATA_DESCRIPTOR_MAX_LEN: usize = 4 + DATA_DESCRIPTOR_LEN;

/// MS-DOS "directory" attribute, set in the low byte of the external attributes of directories.
pub const DOS_DIRECTORY_ATTRIBUTE: u32 = 0x10;
/// Unix mode written for directories by default (`drwxrwxr-x`).
pub const DEFAULT_DIRECTORY_MODE: u32 = 0o040_775;
/// Unix mode written for files by default (`-rw-rw-r--`).
pub const DEFAULT_FILE_MODE: u32 = 0o100_664;

/// Compression method of an entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Method {
    /// Method 0: the data is stored as is.
    Stored,
    /// Method 8: raw deflate.
    Deflated,
    /// Method 12: bzip2. Read, never written.
    Bzip2,
    /// Method 93: Zstandard (APPNOTE 6.3.41), as written by Fusion for many of its members.
    Zstd,
}

impl Method {
    /// The method code written in the headers.
    #[must_use]
    pub const fn code(self) -> u16 {
        match self {
            Self::Stored => 0,
            Self::Deflated => 8,
            Self::Bzip2 => 12,
            Self::Zstd => 93,
        }
    }

    /// The method for a header code, or `None` for a method this crate does not handle.
    #[must_use]
    pub const fn from_code(code: u16) -> Option<Self> {
        match code {
            0 => Some(Self::Stored),
            8 => Some(Self::Deflated),
            12 => Some(Self::Bzip2),
            93 => Some(Self::Zstd),
            _ => None,
        }
    }
}

/// An MS-DOS date and time as stored in ZIP headers (two-second resolution).
///
/// Fusion writes each entry's write time in UTC (see [`Self::from_unix_seconds`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct DosDateTime {
    /// Date field: bits 15–9 year since 1980, 8–5 month, 4–0 day.
    pub date: u16,
    /// Time field: bits 15–11 hour, 10–5 minute, 4–0 second / 2.
    pub time: u16,
}

impl Default for DosDateTime {
    /// 1980-01-01 00:00:00, the earliest representable time.
    fn default() -> Self {
        Self::from_raw(0x21, 0)
    }
}

impl DosDateTime {
    /// A timestamp from the raw header fields.
    #[must_use]
    pub const fn from_raw(date: u16, time: u16) -> Self {
        Self { date, time }
    }

    /// A timestamp from calendar fields. The year must be in 1980..=2107; an odd second is
    /// rounded down, as the format only stores even seconds.
    ///
    /// # Errors
    ///
    /// [`ZipError::InvalidDateTime`] when a field is out of range or the day does not exist.
    pub fn new(year: u16, month: u8, day: u8, hour: u8, minute: u8, second: u8) -> Result<Self> {
        if !(1980..=2107).contains(&year)
            || !(1..=12).contains(&month)
            || day == 0
            || day > days_in_month(year, month)
            || hour > 23
            || minute > 59
            || second > 59
        {
            return Err(ZipError::InvalidDateTime);
        }
        let date = ((year - 1980) << 9) | (u16::from(month) << 5) | u16::from(day);
        let time = (u16::from(hour) << 11) | (u16::from(minute) << 5) | u16::from(second / 2);
        Ok(Self { date, time })
    }

    /// The timestamp written for the UTC instant `seconds` after the Unix epoch, as Fusion's
    /// writer encodes it: the second is halved and truncated; the date is
    /// `((year - 1980) << 9) + (month << 5) + day` in 16-bit arithmetic, so a year after 2107
    /// wraps modulo 128 (2108 is stored as 1980); a year before 1980 stores a year field of 0
    /// and keeps its month and day. Never fails.
    #[must_use]
    pub const fn from_unix_seconds(seconds: i64) -> Self {
        let days = seconds.div_euclid(86_400);
        let second_of_day = seconds.rem_euclid(86_400);
        let (year, month, day) = civil_from_days(days);
        let year_field = if year <= 1980 {
            0
        } else {
            (year - 1980) as u16
        };
        let date = (year_field << 9)
            .wrapping_add((month as u16) << 5)
            .wrapping_add(day as u16);
        let hour = (second_of_day / 3600) as u16;
        let minute = ((second_of_day / 60) % 60) as u16;
        let second = (second_of_day % 60) as u16;
        let time = (hour << 11) + (minute << 5) + second / 2;
        Self { date, time }
    }

    /// The timestamp written for the UTC instant `time` (see [`Self::from_unix_seconds`]);
    /// fractions of a second are dropped.
    #[must_use]
    pub fn from_system_time(time: std::time::SystemTime) -> Self {
        let seconds = match time.duration_since(std::time::UNIX_EPOCH) {
            Ok(after) => i64::try_from(after.as_secs()).unwrap_or(i64::MAX),
            // Before the epoch: round towards earlier, so the dropped fraction never adds a
            // second.
            Err(before) => {
                let d = before.duration();
                let whole = i64::try_from(d.as_secs()).unwrap_or(i64::MAX);
                -whole - i64::from(d.subsec_nanos() != 0)
            }
        };
        Self::from_unix_seconds(seconds)
    }

    /// Calendar year.
    #[must_use]
    pub const fn year(self) -> u16 {
        1980 + (self.date >> 9)
    }

    /// Month, 1–12 in a valid timestamp.
    #[must_use]
    pub const fn month(self) -> u8 {
        ((self.date >> 5) & 0x0f) as u8
    }

    /// Day of the month, 1–31 in a valid timestamp.
    #[must_use]
    pub const fn day(self) -> u8 {
        (self.date & 0x1f) as u8
    }

    /// Hour, 0–23 in a valid timestamp.
    #[must_use]
    pub const fn hour(self) -> u8 {
        (self.time >> 11) as u8
    }

    /// Minute, 0–59 in a valid timestamp.
    #[must_use]
    pub const fn minute(self) -> u8 {
        ((self.time >> 5) & 0x3f) as u8
    }

    /// Second (always even), 0–58 in a valid timestamp.
    #[must_use]
    pub const fn second(self) -> u8 {
        ((self.time & 0x1f) * 2) as u8
    }
}

/// Proleptic Gregorian year, month and day of the day `days` after 1970-01-01.
const fn civil_from_days(days: i64) -> (i64, u32, u32) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let year = yoe + era * 400 + if month <= 2 { 1 } else { 0 };
    (year, month, day)
}

const fn days_in_month(year: u16, month: u8) -> u8 {
    match month {
        2 if year.is_multiple_of(4) && (!year.is_multiple_of(100) || year.is_multiple_of(400)) => {
            29
        }
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        _ => 31,
    }
}

#[inline]
pub(crate) fn u16_at(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}

#[inline]
pub(crate) fn u64_at(b: &[u8], at: usize) -> u64 {
    u64::from(u32_at(b, at)) | (u64::from(u32_at(b, at + 4)) << 32)
}

#[inline]
pub(crate) fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}
