//! Member names: how Fusion writes names outside ASCII, and how its reader decodes names.
//!
//! Writing: a name is stored as its UTF-8 bytes (the code page of a Unix host) with the
//! general-purpose flags unchanged — the UTF-8 flag is never set. When a name holds any
//! character outside ASCII, the entry also carries an Info-ZIP Unicode Path extra field
//! (APPNOTE 4.6.9, header id `0x7075`) in both its local and its central header: version 1,
//! the CRC-32 of the stored name bytes, then the name in UTF-8. All-ASCII names get no extra
//! field. Backslashes in a name are written as `/`.
//!
//! Reading ([`decode_name`]): a version-1 Unicode Path field in the central header whose CRC-32
//! matches the stored name bytes gives the name, whatever the flags say. Otherwise a set UTF-8
//! flag means UTF-8; otherwise the host system byte of "version made by" picks the code page:
//! UTF-8 for hosts 3 (Unix), 7 and 20, the OEM code page for hosts 0 (MS-DOS) and 11, and the
//! ANSI code page for every other host (10 and 19 included). Fusion takes the OEM and ANSI
//! pages from the system locale; this crate uses those of an English-language system, code
//! page 437 and Windows-1252.

use std::borrow::Cow;

use crate::format::{FLAG_UTF8, u16_at, u32_at};

/// Header id of the Info-ZIP Unicode Path extra field.
pub const UNICODE_PATH_EXTRA_ID: u16 = 0x7075;

/// Version of the Unicode Path extra field Fusion writes and reads.
pub const UNICODE_PATH_VERSION: u8 = 1;

/// Bytes the Unicode Path extra field adds before the UTF-8 name: header id, data length,
/// version and CRC-32.
pub const UNICODE_PATH_OVERHEAD: usize = 9;

/// Host system bytes (high byte of "version made by") whose names are UTF-8.
const UTF8_HOSTS: [u8; 3] = [3, 7, 20];

/// Host system bytes whose names use the OEM code page.
const OEM_HOSTS: [u8; 2] = [0, 11];

/// The Unicode Path extra field for `name`, or nothing when the name is all ASCII.
#[must_use]
pub fn unicode_path_extra(name: &str) -> Vec<u8> {
    if name.is_ascii() {
        return Vec::new();
    }
    let mut extra = Vec::with_capacity(UNICODE_PATH_OVERHEAD + name.len());
    extra.extend_from_slice(&UNICODE_PATH_EXTRA_ID.to_le_bytes());
    // The caller bounds the name so that the field fits its 16-bit length.
    extra.extend_from_slice(&((name.len() + 5) as u16).to_le_bytes());
    extra.push(UNICODE_PATH_VERSION);
    extra.extend_from_slice(&crc32fast::hash(name.as_bytes()).to_le_bytes());
    extra.extend_from_slice(name.as_bytes());
    extra
}

/// The UTF-8 name the first Unicode Path field in `extra` gives for the stored name bytes
/// `raw`: only when that field is version 1, its CRC-32 matches `raw` and it carries a
/// non-empty name. Later Unicode Path fields are never looked at. The name is not checked for
/// valid UTF-8: invalid sequences become U+FFFD, as Fusion's reader converts them.
fn unicode_path(extra: &[u8], raw: &[u8]) -> Option<Cow<'static, str>> {
    let mut rest = extra;
    while rest.len() >= 4 {
        let id = u16_at(rest, 0);
        let len = usize::from(u16_at(rest, 2));
        let data = rest.get(4..4 + len)?;
        if id == UNICODE_PATH_EXTRA_ID {
            let usable = data.len() > 5
                && data[0] == UNICODE_PATH_VERSION
                && u32_at(data, 1) == crc32fast::hash(raw);
            return usable.then(|| Cow::Owned(String::from_utf8_lossy(&data[5..]).into_owned()));
        }
        rest = &rest[4 + len..];
    }
    None
}

/// Decode the stored name bytes `raw` of an entry with central extra field `extra`, flags
/// `flags` and host system `host`, as Fusion's reader does (see the module docs). Byte
/// sequences that are not valid UTF-8 where UTF-8 is expected become U+FFFD.
#[must_use]
pub fn decode_name<'a>(raw: &'a [u8], extra: &[u8], flags: u16, host: u8) -> Cow<'a, str> {
    if let Some(name) = unicode_path(extra, raw) {
        return name;
    }
    if flags & FLAG_UTF8 != 0 || UTF8_HOSTS.contains(&host) || raw.is_ascii() {
        return String::from_utf8_lossy(raw);
    }
    let table = if OEM_HOSTS.contains(&host) {
        &CP437_HIGH
    } else {
        &CP1252_HIGH
    };
    Cow::Owned(
        raw.iter()
            .map(|&b| {
                if b < 0x80 {
                    char::from(b)
                } else {
                    table[usize::from(b - 0x80)]
                }
            })
            .collect(),
    )
}

/// Code page 437, bytes 0x80 to 0xFF.
const CP437_HIGH: [char; 128] = [
    'Ç', 'ü', 'é', 'â', 'ä', 'à', 'å', 'ç', 'ê', 'ë', 'è', 'ï', 'î', 'ì', 'Ä', 'Å', //
    'É', 'æ', 'Æ', 'ô', 'ö', 'ò', 'û', 'ù', 'ÿ', 'Ö', 'Ü', '¢', '£', '¥', '₧', 'ƒ', //
    'á', 'í', 'ó', 'ú', 'ñ', 'Ñ', 'ª', 'º', '¿', '⌐', '¬', '½', '¼', '¡', '«', '»', //
    '░', '▒', '▓', '│', '┤', '╡', '╢', '╖', '╕', '╣', '║', '╗', '╝', '╜', '╛', '┐', //
    '└', '┴', '┬', '├', '─', '┼', '╞', '╟', '╚', '╔', '╩', '╦', '╠', '═', '╬', '╧', //
    '╨', '╤', '╥', '╙', '╘', '╒', '╓', '╫', '╪', '┘', '┌', '█', '▄', '▌', '▐', '▀', //
    'α', 'ß', 'Γ', 'π', 'Σ', 'σ', 'µ', 'τ', 'Φ', 'Θ', 'Ω', 'δ', '∞', 'φ', 'ε', '∩', //
    '≡', '±', '≥', '≤', '⌠', '⌡', '÷', '≈', '°', '∙', '·', '√', 'ⁿ', '²', '■', '\u{a0}',
];

/// Windows-1252, bytes 0x80 to 0xFF. The five bytes the code page leaves undefined map to the
/// C1 control of the same value, as Windows does.
const CP1252_HIGH: [char; 128] = {
    let mut table = ['\0'; 128];
    let mut i = 0;
    while i < 128 {
        // 0xA0 to 0xFF equal Latin-1; 0x80 to 0x9F are overwritten below.
        table[i] = match char::from_u32(0x80 + i as u32) {
            Some(c) => c,
            None => '\0',
        };
        i += 1;
    }
    let c1 = [
        '€', '\u{81}', '‚', 'ƒ', '„', '…', '†', '‡', 'ˆ', '‰', 'Š', '‹', 'Œ', '\u{8d}', 'Ž',
        '\u{8f}', '\u{90}', '\u{2018}', '\u{2019}', '\u{201c}', '\u{201d}', '•', '–', '—', '˜',
        '™', 'š', '›', 'œ', '\u{9d}', 'ž', 'Ÿ',
    ];
    let mut j = 0;
    while j < 32 {
        table[j] = c1[j];
        j += 1;
    }
    table
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ascii_names_get_no_extra_field() {
        assert!(unicode_path_extra("Design[Active]/Manifest.dat").is_empty());
    }

    #[test]
    fn the_extra_field_carries_version_crc_and_name() {
        let name = "Bücher/x";
        let extra = unicode_path_extra(name);
        assert_eq!(extra.len(), UNICODE_PATH_OVERHEAD + name.len());
        assert_eq!(u16_at(&extra, 0), 0x7075);
        assert_eq!(usize::from(u16_at(&extra, 2)), name.len() + 5);
        assert_eq!(extra[4], 1);
        assert_eq!(u32_at(&extra, 5), crc32fast::hash(name.as_bytes()));
        assert_eq!(&extra[9..], name.as_bytes());
        assert_eq!(decode_name(name.as_bytes(), &extra, 0, 0), name);
    }

    #[test]
    fn code_pages_by_host() {
        // 0x81 0x82: "üé" in code page 437, "\u{81}‚" in Windows-1252, invalid UTF-8.
        let raw = [b'a', 0x81, 0x82];
        assert_eq!(decode_name(&raw, &[], 0, 0), "aüé");
        assert_eq!(decode_name(&raw, &[], 0, 11), "aüé");
        assert_eq!(decode_name(&raw, &[], 0, 10), "a\u{81}‚");
        assert_eq!(decode_name(&raw, &[], 0, 3), "a\u{fffd}\u{fffd}");
        assert_eq!(decode_name(&raw, &[], FLAG_UTF8, 0), "a\u{fffd}\u{fffd}");
        assert_eq!(decode_name("é".as_bytes(), &[], 0, 7), "é");
        assert_eq!(decode_name("é".as_bytes(), &[], 0, 20), "é");
        // Hosts 10 and 19 use the ANSI code page.
        assert_eq!(decode_name(&raw, &[], 0, 19), "a\u{81}‚");
        assert_eq!(decode_name(&[0xFF], &[], 0, 0), "\u{a0}");
        assert_eq!(decode_name(&[0x80, 0xFF], &[], 0, 14), "€ÿ");
    }

    #[test]
    fn a_unicode_path_field_with_a_wrong_crc_is_ignored() {
        let mut extra = unicode_path_extra("é");
        extra[5] ^= 1;
        assert_eq!(decode_name(&[0x82], &extra, 0, 0), "é");
        assert_eq!(decode_name(&[0x82], &extra, 0, 10), "‚");
        // A field of another version is ignored too.
        let mut extra = unicode_path_extra("é");
        extra[4] = 2;
        assert_eq!(decode_name(&[0x82], &extra, 0, 10), "‚");
    }

    #[test]
    fn a_matching_field_overrides_flags_and_host() {
        let raw = [0x82];
        let mut extra = unicode_path_extra("Ω");
        // Point the CRC at the stored bytes, not at the UTF-8 name.
        extra[5..9].copy_from_slice(&crc32fast::hash(&raw).to_le_bytes());
        assert_eq!(decode_name(&raw, &extra, FLAG_UTF8, 3), "Ω");
        assert_eq!(decode_name(&raw, &extra, 0, 0), "Ω");
    }

    #[test]
    fn only_the_first_usable_field_names_the_entry() {
        let raw = [0x82];
        let field = |name: &[u8], version: u8| {
            let mut f = UNICODE_PATH_EXTRA_ID.to_le_bytes().to_vec();
            f.extend_from_slice(&((name.len() + 5) as u16).to_le_bytes());
            f.push(version);
            f.extend_from_slice(&crc32fast::hash(&raw).to_le_bytes());
            f.extend_from_slice(name);
            f
        };
        // Invalid UTF-8 in a matching field is still used, with replacement characters.
        assert_eq!(decode_name(&raw, &field(b"a\xffb", 1), 0, 0), "a\u{fffd}b");
        // A field with an empty name keeps the stored name.
        assert_eq!(decode_name(&raw, &field(b"", 1), 0, 0), "é");
        // Only the first Unicode Path field is looked at, even when it is not usable.
        let both = [field("Ω".as_bytes(), 2), field("Ψ".as_bytes(), 1)].concat();
        assert_eq!(decode_name(&raw, &both, 0, 0), "é");
        let both = [field("Ω".as_bytes(), 1), field("Ψ".as_bytes(), 1)].concat();
        assert_eq!(decode_name(&raw, &both, 0, 0), "Ω");
        // Other fields before it are skipped.
        let other = [&[0x55, 0x54, 1, 0, 9][..], &field("Ω".as_bytes(), 1)].concat();
        assert_eq!(decode_name(&raw, &other, 0, 0), "Ω");
    }
}
