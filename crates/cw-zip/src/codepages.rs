//! Windows code pages, for decoding member names stored in the system ANSI or OEM code page.
//!
//! The ANSI and OEM pages come from the system locale, so a reader must be told which ones
//! apply ([`CodePages`]); the default is the pair of an English-language system, Windows-1252
//! and code page 437. Every page a Windows system locale can select is available: the OEM pages
//! 437, 720, 737, 775, 850, 852, 855, 857, 858, 860–866 and 869, the ANSI pages 874 and
//! 1250–1258, the double-byte pages 932, 936, 949 and 950 (both ANSI and OEM for their
//! locales), and 65001 (UTF-8, when the system-wide UTF-8 option is on).
//!
//! Decoding follows the Windows conversion without error flags: every byte of a single-byte page
//! maps to one character (bytes the page leaves unassigned map to the C1 control or private-use
//! character Windows gives them); in a double-byte page a lead byte and the byte after it map
//! together, an unassigned pair to the page's default character, and a lead byte that ends the
//! input or is followed by a NUL byte maps alone to the default character. UTF-8 that is not
//! well formed decodes with U+FFFD for each maximal invalid subsequence.
//!
//! The tables are the Windows code page tables as Microsoft publishes them (the best-fit tables
//! for the ANSI and double-byte pages, the PC tables for the OEM pages); code page 858 is 850
//! with the euro sign at 0xD5. Each table file holds, little-endian: the default character, the
//! number of lead bytes `n`, the 256 single-byte characters, then for a double-byte page a
//! 256-byte index (0 for a byte that is not a lead byte, else its 1-based subtable) and `n`
//! subtables of 256 characters, one per lead byte, indexed by the byte that follows it.

use std::borrow::Cow;
use std::fmt;

/// Number of the UTF-8 code page.
pub const UTF8: u16 = 65001;

/// The code pages that can be decoded, in increasing order (UTF-8 included).
pub const SUPPORTED: [u16; 32] = [
    437, 720, 737, 775, 850, 852, 855, 857, 858, 860, 861, 862, 863, 864, 865, 866, 869, 874, 932,
    936, 949, 950, 1250, 1251, 1252, 1253, 1254, 1255, 1256, 1257, 1258, UTF8,
];

macro_rules! tables {
    ($($cp:literal),* $(,)?) => {
        fn table(number: u16) -> Option<&'static [u8]> {
            match number {
                $($cp => Some(include_bytes!(concat!("codepages/cp", $cp, ".bin"))),)*
                _ => None,
            }
        }
    };
}

/// The encoding side of an ANSI page: `count`, the default byte, `count` `(character, bytes)`
/// pairs in increasing character order (bytes above 0xFF are a lead byte and a trail byte), a
/// 256-bit set of the single bytes that decode without error, and one 256-bit set of valid
/// trail bytes per lead byte, in increasing lead byte order.
fn encoding_table(number: u16) -> Option<&'static [u8]> {
    macro_rules! wc {
        ($($cp:literal),*) => {
            match number {
                $($cp => Some(include_bytes!(concat!("codepages/cp", $cp, ".wc.bin"))),)*
                _ => None,
            }
        };
    }
    wc!(
        874, 932, 936, 949, 950, 1250, 1251, 1252, 1253, 1254, 1255, 1256, 1257, 1258
    )
}

tables!(
    437, 720, 737, 775, 850, 852, 855, 857, 858, 860, 861, 862, 863, 864, 865, 866, 869, 874, 932,
    936, 949, 950, 1250, 1251, 1252, 1253, 1254, 1255, 1256, 1257, 1258,
);

/// One Windows code page.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct CodePage {
    number: u16,
    /// The table file, or `None` for UTF-8.
    table: Option<&'static [u8]>,
}

impl fmt::Debug for CodePage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "CodePage({})", self.number)
    }
}

impl CodePage {
    /// Code page 437, the OEM page of an English-language system.
    pub const OEM_US: Self = Self {
        number: 437,
        table: Some(include_bytes!("codepages/cp437.bin")),
    };
    /// Windows-1252, the ANSI page of an English-language system.
    pub const ANSI_LATIN1: Self = Self {
        number: 1252,
        table: Some(include_bytes!("codepages/cp1252.bin")),
    };
    /// UTF-8 (65001).
    pub const UTF8: Self = Self {
        number: UTF8,
        table: None,
    };

    /// The code page with Windows number `number`, or `None` when it is not one of
    /// [`SUPPORTED`].
    #[must_use]
    pub fn new(number: u16) -> Option<Self> {
        if number == UTF8 {
            return Some(Self::UTF8);
        }
        table(number).map(|table| Self {
            number,
            table: Some(table),
        })
    }

    /// The Windows code page number.
    #[must_use]
    pub const fn number(self) -> u16 {
        self.number
    }

    /// True for a double-byte page (932, 936, 949 or 950).
    #[must_use]
    pub fn is_double_byte(self) -> bool {
        self.table.is_some_and(|t| word(t, 1) != 0)
    }

    /// Decode `bytes` (see the module docs).
    #[must_use]
    pub fn decode(self, bytes: &[u8]) -> Cow<'_, str> {
        let Some(table) = self.table else {
            return String::from_utf8_lossy(bytes);
        };
        // Every table character is a single UTF-16 unit outside the surrogate range.
        Cow::Owned(
            char::decode_utf16(Self::decode_units(table, bytes))
                .map(|c| c.unwrap_or('\u{fffd}'))
                .collect(),
        )
    }

    /// True when `byte` starts a multi-byte character: the lead bytes of a double-byte page,
    /// or 0xC2–0xF4 in UTF-8.
    #[must_use]
    pub fn is_lead_byte(self, byte: u8) -> bool {
        match self.table {
            None => (0xC2..=0xF4).contains(&byte),
            Some(t) => word(t, 1) != 0 && t[2 * 258 + usize::from(byte)] != 0,
        }
    }

    /// The UTF-16 units of `bytes`, decoded as [`Self::decode`] does.
    pub(crate) fn decode_lossy_units(self, bytes: &[u8]) -> Vec<u16> {
        match self.table {
            None => String::from_utf8_lossy(bytes).encode_utf16().collect(),
            Some(table) => Self::decode_units(table, bytes),
        }
    }

    /// Decode `bytes` as Windows does when asked to fail on invalid input: `None` when a byte
    /// or pair is not assigned in the page, a lead byte is not followed by a valid trail byte,
    /// or (UTF-8) the bytes are not well formed. Only the ANSI pages and UTF-8 are supported.
    #[must_use]
    pub fn decode_strict(self, bytes: &[u8]) -> Option<Vec<u16>> {
        let Some(table) = self.table else {
            return std::str::from_utf8(bytes)
                .ok()
                .map(|s| s.encode_utf16().collect());
        };
        let wc = encoding_table(self.number)?;
        let count = usize::from(word(wc, 0));
        let sets = &wc[4 + 4 * count..];
        let has = |set: &[u8], b: u8| set[usize::from(b >> 3)] & (1 << (b & 7)) != 0;
        let mut i = 0;
        let mut lead_rank = [0usize; 256];
        let mut rank = 0;
        for b in 0..=255u8 {
            if self.is_lead_byte(b) {
                rank += 1;
                lead_rank[usize::from(b)] = rank;
            }
        }
        // A sequence that decodes to the default character is invalid unless it is that
        // character's own encoding.
        let default = word(table, 0);
        let own = self.encode(&[default]);
        while i < bytes.len() {
            let b = bytes[i];
            let r = lead_rank[usize::from(b)];
            let len = if r == 0 { 1 } else { 2 };
            if r == 0 {
                if !has(&sets[..32], b) {
                    return None;
                }
            } else {
                let &trail = bytes.get(i + 1)?;
                if !has(&sets[32 * r..32 * (r + 1)], trail) {
                    return None;
                }
            }
            let sequence = &bytes[i..i + len];
            if Self::decode_units(table, sequence) == [default] && sequence != own.as_slice() {
                return None;
            }
            i += len;
        }
        Some(Self::decode_units(table, bytes))
    }

    /// Encode UTF-16 `units` as Windows does without flags: each character in the page's
    /// table (best-fit mappings included), anything else as the default character. Only the
    /// ANSI pages and UTF-8 (lone surrogates as U+FFFD) are supported.
    #[must_use]
    pub fn encode(self, units: &[u16]) -> Vec<u8> {
        if self.table.is_none() {
            return String::from_utf16_lossy(units).into_bytes();
        }
        let Some(wc) = encoding_table(self.number) else {
            return Vec::new();
        };
        let count = usize::from(word(wc, 0));
        let default = wc[2];
        let pair = |i: usize| (word(wc, 2 + 2 * i), word(wc, 3 + 2 * i));
        let mut out = Vec::with_capacity(units.len());
        for &u in units {
            let (mut lo, mut hi) = (0, count);
            let mut found = None;
            while lo < hi {
                let mid = (lo + hi) / 2;
                let (c, bytes) = pair(mid);
                match c.cmp(&u) {
                    std::cmp::Ordering::Less => lo = mid + 1,
                    std::cmp::Ordering::Greater => hi = mid,
                    std::cmp::Ordering::Equal => {
                        found = Some(bytes);
                        break;
                    }
                }
            }
            match found {
                Some(b) if b > 0xFF => out.extend_from_slice(&b.to_be_bytes()),
                Some(b) => out.push(b as u8),
                None => out.push(default),
            }
        }
        out
    }

    /// The UTF-16 units of `bytes` in the page whose decoding table is `table`.
    fn decode_units(table: &[u8], bytes: &[u8]) -> Vec<u16> {
        let default = word(table, 0);
        let single = |b: u8| word(table, 2 + usize::from(b));
        let mut units = Vec::with_capacity(bytes.len());
        if word(table, 1) == 0 {
            units.extend(bytes.iter().map(|&b| single(b)));
        } else {
            let index = &table[2 * 258..2 * 258 + 256];
            let subtables = 2 * 258 + 256;
            let mut i = 0;
            while i < bytes.len() {
                let b = bytes[i];
                let sub = usize::from(index[usize::from(b)]);
                if sub == 0 {
                    units.push(single(b));
                    i += 1;
                } else if let Some(&trail) = bytes.get(i + 1)
                    && trail != 0
                {
                    let at = subtables + 2 * ((sub - 1) * 256 + usize::from(trail));
                    units.push(u16::from_le_bytes([table[at], table[at + 1]]));
                    i += 2;
                } else {
                    units.push(default);
                    i += 1;
                }
            }
        }
        units
    }
}

/// The 16-bit little-endian word `at` (in words) of a table file.
fn word(table: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([table[2 * at], table[2 * at + 1]])
}

/// The system ANSI and OEM code pages a reader decodes names with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CodePages {
    /// The ANSI page, for hosts other than MS-DOS, OS/2 and the UTF-8 hosts.
    pub ansi: CodePage,
    /// The OEM page, for MS-DOS (host 0) and OS/2 HPFS (host 11).
    pub oem: CodePage,
}

impl Default for CodePages {
    /// Windows-1252 and code page 437, the pages of an English-language system.
    fn default() -> Self {
        Self {
            ansi: CodePage::ANSI_LATIN1,
            oem: CodePage::OEM_US,
        }
    }
}

impl CodePages {
    /// The pages with Windows numbers `ansi` and `oem`, or `None` when either is not one of
    /// [`SUPPORTED`].
    #[must_use]
    pub fn new(ansi: u16, oem: u16) -> Option<Self> {
        Some(Self {
            ansi: CodePage::new(ansi)?,
            oem: CodePage::new(oem)?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_supported_page_loads_with_a_well_formed_table() {
        for number in SUPPORTED {
            let page = CodePage::new(number).unwrap();
            assert_eq!(page.number(), number);
            let Some(table) = page.table else {
                assert_eq!(number, UTF8);
                continue;
            };
            let leads = usize::from(word(table, 1));
            let expected = if leads == 0 {
                2 * 258
            } else {
                2 * 258 + 256 + 2 * 256 * leads
            };
            assert_eq!(table.len(), expected, "{number}");
            assert_eq!(
                page.is_double_byte(),
                [932, 936, 949, 950].contains(&number)
            );
        }
        assert!(CodePage::new(1361).is_none());
        assert!(CodePage::new(0).is_none());
        assert_eq!(CodePage::OEM_US, CodePage::new(437).unwrap());
        assert_eq!(CodePage::ANSI_LATIN1, CodePage::new(1252).unwrap());
    }
}
