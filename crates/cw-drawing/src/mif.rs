//! AutoCAD's reading of the escapes it writes for characters a file's code page cannot hold:
//! `\U+XXXX` for a UTF-16 unit and `\M+nXXXX` for a multibyte character of an East Asian
//! code page. The DXF reader applies this to every string group after its caret escapes.

use std::borrow::Cow;

#[path = "mif_digits.rs"]
mod digits;

/// The double-byte code pages `\M+n` names, by `n` (`1`-`5`): Japanese (932), Traditional
/// Chinese (950), Korean (949), Korean Johab (1361) and Simplified Chinese (936). Each table
/// lists `(bytes, character)` sorted by bytes, the two hexadecimal bytes as written
/// (`0x00XX` for a single byte), for every escape the reader turns into one character,
/// as AutoCAD's reading gives them.
static TABLES: &[u8] = include_bytes!("mif_tables.bin");

/// The value of a hexadecimal digit as the reader takes it, `None` when it refuses it.
fn digit(c: u16) -> Option<u16> {
    digits::HEX_DIGITS
        .binary_search_by_key(&c, |&(d, _)| d)
        .ok()
        .map(|i| u16::from(digits::HEX_DIGITS[i].1))
}

/// The value of a character the C library calls a decimal digit, as it reads one alone
/// (`iswdigit`, then `wcstol` or `wcstod` of the character by itself, which agree): 0 to 9
/// for the ASCII digits and for most other scripts' digits, 0 for some (superscripts among
/// them); `None` for anything it does not call a digit.
#[must_use]
pub fn decimal_digit(c: u16) -> Option<u8> {
    if matches!(c, 0x41..=0x46 | 0x61..=0x66) {
        return None;
    }
    digits::HEX_DIGITS
        .binary_search_by_key(&c, |&(d, _)| d)
        .ok()
        .map(|i| digits::HEX_DIGITS[i].1)
}

/// The character the `n`th code page (`1`-`5`) gives the escape's two bytes.
fn multibyte(n: u16, bytes: u16) -> Option<u16> {
    let mut at = 0usize;
    for page in 1..=5u16 {
        let count = u32::from_le_bytes(TABLES.get(at..at + 4)?.try_into().ok()?) as usize;
        at += 4;
        let table = TABLES.get(at..at + count * 4)?;
        if page == n {
            let entry = |i: usize| u16::from_le_bytes([table[i * 4], table[i * 4 + 1]]);
            let (mut lo, mut hi) = (0usize, count);
            while lo < hi {
                let mid = (lo + hi) / 2;
                match entry(mid).cmp(&bytes) {
                    std::cmp::Ordering::Less => lo = mid + 1,
                    std::cmp::Ordering::Greater => hi = mid,
                    std::cmp::Ordering::Equal => {
                        return Some(u16::from_le_bytes([table[mid * 4 + 2], table[mid * 4 + 3]]));
                    }
                }
            }
            return None;
        }
        at += count * 4;
    }
    None
}

/// The text with its `\U+` and `\M+` escapes read, as AutoCAD's DXF reader reads
/// them, unit by unit over the UTF-16 text:
/// - `\U+` (or `\u+`) and four hexadecimal digits giving a nonzero value is that unit;
/// - `\M+` (or `\m+`), a code-page digit `1`-`5` and four hexadecimal digits (two bytes;
///   one byte when the first is zero) is the one character that code page gives them;
/// - anything else, including an escape whose digits or character are refused, is kept.
///
/// The units are joined back into text with an unpaired surrogate as U+FFFD.
#[must_use]
pub fn convert_from_mif_cif(text: &str) -> Cow<'_, str> {
    if !text.contains('\\') {
        return Cow::Borrowed(text);
    }
    let src: Vec<u16> = text.encode_utf16().collect();
    let at = |i: usize| src.get(i).copied().unwrap_or(0);
    let mut out = Vec::with_capacity(src.len());
    let mut i = 0;
    while i < src.len() {
        let c = src[i];
        if c == u16::from(b'\\') && at(i + 1) != 0 && at(i + 2) == u16::from(b'+') {
            let kind = at(i + 1) | 0x20;
            if kind == u16::from(b'u') {
                let mut v = 0u16;
                let ok = (0..4).all(|k| {
                    digit(at(i + 3 + k)).is_some_and(|d| {
                        v |= d << (12 - 4 * k);
                        true
                    })
                });
                if ok && v != 0 {
                    out.push(v);
                    i += 7;
                    continue;
                }
            }
            if kind == u16::from(b'm') {
                let page = at(i + 3).wrapping_sub(u16::from(b'0'));
                if (1..=5).contains(&page) {
                    let mut b = [0u16; 2];
                    let ok = (0..4).all(|k| {
                        digit(at(i + 4 + k)).is_some_and(|d| {
                            b[k / 2] |= d << if k % 2 == 0 { 4 } else { 0 };
                            true
                        })
                    });
                    if let Some(ch) = ok
                        .then(|| multibyte(page, ((b[0] & 0xFF) << 8) | (b[1] & 0xFF)))
                        .flatten()
                    {
                        out.push(ch);
                        i += 8;
                        continue;
                    }
                }
            }
        }
        out.push(c);
        i += 1;
    }
    Cow::Owned(String::from_utf16_lossy(&out))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What the reader itself gives (recorded by calling it): `Caf\U+00E9` is `Café`, the
    /// lower-case forms are read, short or bad digits are kept, a doubled backslash keeps
    /// one, and full-width and Arabic-Indic digits count as digits.
    #[test]
    fn escapes_read_as_the_reader_reads_them() {
        assert_eq!(convert_from_mif_cif("Caf\\U+00E9"), "Café");
        assert_eq!(convert_from_mif_cif("\\u+00e9"), "é");
        assert_eq!(convert_from_mif_cif("\\m+18260"), "Ａ");
        assert_eq!(convert_from_mif_cif("\\U+12"), "\\U+12");
        assert_eq!(convert_from_mif_cif("\\U+12G4"), "\\U+12G4");
        assert_eq!(convert_from_mif_cif("\\\\U+0041"), "\\A");
        assert_eq!(convert_from_mif_cif("\\X+0041"), "\\X+0041");
        assert_eq!(
            convert_from_mif_cif("\\U+\u{FF10}\u{FF10}\u{FF14}\u{FF11}"),
            "A"
        );
        assert_eq!(
            convert_from_mif_cif("\\U+\u{0660}\u{0660}\u{0664}\u{0661}"),
            "A"
        );
        assert_eq!(convert_from_mif_cif("\\U+0000x"), "\\U+0000x");
        assert_eq!(convert_from_mif_cif("\\M+0826A"), "\\M+0826A");
        assert_eq!(convert_from_mif_cif("\\M+6826A"), "\\M+6826A");
        // a pair of escaped surrogates is one character
        assert_eq!(convert_from_mif_cif("\\U+D83D\\U+DE00"), "\u{1F600}");
    }

    /// The five code pages give their characters: `82A0` in Japanese is あ, `A4A4` in
    /// Traditional Chinese is 中, `B0A1` in Korean and `8861` in Johab are 가, `D6D0` in
    /// Simplified Chinese is 中, and a single byte `00A4` in Japanese is half-width ､.
    #[test]
    fn multibyte_escapes_follow_their_code_page() {
        assert_eq!(convert_from_mif_cif("\\M+182A0"), "あ");
        assert_eq!(convert_from_mif_cif("\\M+2A4A4"), "中");
        assert_eq!(convert_from_mif_cif("\\M+3B0A1"), "가");
        assert_eq!(convert_from_mif_cif("\\M+48861"), "가");
        assert_eq!(convert_from_mif_cif("\\M+5D6D0"), "中");
        assert_eq!(convert_from_mif_cif("\\M+100A4"), "\u{FF64}");
    }
}
