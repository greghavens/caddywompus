//! Name decoding in every system code page a Windows locale can select.

use cw_zip::codepages::{SUPPORTED, UTF8};
use cw_zip::names::decode_name_with;
use cw_zip::{ArchiveBuilder, Clock, CodePage, CodePages, DosDateTime, WriterOptions, ZipArchive};

fn decode(page: u16, bytes: &[u8]) -> String {
    CodePage::new(page).unwrap().decode(bytes).into_owned()
}

#[test]
fn single_byte_pages() {
    let cases: &[(u16, &[u8], &str)] = &[
        // OEM pages.
        (437, &[0x81, 0x82, 0xE1], "üéß"),
        (720, &[0x82], "é"),
        (737, &[0x80], "Α"),
        (775, &[0x80], "Ć"),
        (850, &[0xD5, 0x9B], "ıø"),
        (852, &[0xA5], "ą"),
        (855, &[0x80], "ђ"),
        (857, &[0x8D], "ı"),
        (858, &[0xD5, 0x9B], "€ø"),
        (860, &[0x84], "ã"),
        (861, &[0x8B], "Ð"),
        (862, &[0x80], "א"),
        (863, &[0x84], "Â"),
        (864, &[0x25], "%"),
        (865, &[0x9B], "ø"),
        (866, &[0x80, 0xAF], "Ап"),
        // ANSI pages.
        (874, &[0xA1], "ก"),
        (1250, &[0x8A], "Š"),
        (1251, &[0xC0, 0xFF], "Ая"),
        (1252, &[0x80, 0xFF], "€ÿ"),
        (1253, &[0xC1], "Α"),
        (1254, &[0xD0], "Ğ"),
        (1255, &[0xE0], "א"),
        (1256, &[0xC7], "ا"),
        (1257, &[0xC0], "Ą"),
        (1258, &[0xC3], "Ă"),
    ];
    for &(page, bytes, expected) in cases {
        assert_eq!(decode(page, bytes), expected, "code page {page}");
    }
}

#[test]
fn unassigned_single_bytes_map_as_windows_maps_them() {
    // Windows-1252 leaves five bytes unassigned: they become the C1 control of the same value.
    assert_eq!(
        decode(1252, &[0x81, 0x8D, 0x8F, 0x90, 0x9D]),
        "\u{81}\u{8d}\u{8f}\u{90}\u{9d}"
    );
    // Others map into the private use area.
    assert_eq!(decode(1253, &[0xAA]), "\u{f8f9}");
    assert_eq!(decode(857, &[0xD5, 0xE7, 0xF2]), "\u{f8bb}\u{f8bc}\u{f8bd}");
    assert_eq!(decode(932, &[0x80, 0xA0, 0xFD]), "\u{80}\u{f8f0}\u{f8f1}");
}

#[test]
fn double_byte_pages() {
    assert_eq!(decode(932, &[0x82, 0xA0, b'a', 0xB1]), "あaｱ");
    assert_eq!(decode(932, &[0x81, 0x40]), "\u{3000}");
    assert_eq!(decode(936, &[0xC4, 0xE3, 0xBA, 0xC3]), "你好");
    assert_eq!(decode(949, &[0xC7, 0xD1]), "한");
    assert_eq!(decode(950, &[0xA4, 0xA4]), "中");
}

#[test]
fn incomplete_and_unassigned_pairs_give_the_default_character() {
    // A lead byte that ends the input, or one followed by NUL, decodes alone to the page's
    // default character (U+30FB in 932, '?' in the others); the NUL is kept.
    assert_eq!(decode(932, &[b'a', 0x82]), "a\u{30fb}");
    assert_eq!(decode(932, &[0x82, 0x00, b'b']), "\u{30fb}\0b");
    assert_eq!(decode(936, &[0xC4]), "?");
    assert_eq!(decode(949, &[0xC7]), "?");
    assert_eq!(decode(950, &[0xA4]), "?");
    // An unassigned pair consumes both bytes and gives the default character once.
    assert_eq!(decode(932, &[0x82, 0x20, b'c']), "\u{30fb}c");
    assert_eq!(decode(950, &[0xA4, 0x20, b'c']), "?c");
}

#[test]
fn utf8_pages_replace_each_maximal_invalid_subsequence() {
    assert_eq!(decode(UTF8, "é".as_bytes()), "é");
    assert_eq!(
        decode(UTF8, &[b'a', 0xE2, 0x82, b'b', 0xFF]),
        "a\u{fffd}b\u{fffd}"
    );
}

#[test]
fn every_page_maps_ascii_to_itself() {
    let ascii: Vec<u8> = (0..0x80).collect();
    let expected: String = ascii.iter().map(|&b| char::from(b)).collect();
    for page in SUPPORTED {
        assert_eq!(decode(page, &ascii), expected, "code page {page}");
    }
}

#[test]
fn names_use_the_oem_page_for_dos_hosts_and_the_ansi_page_for_others() {
    let pages = CodePages::new(1251, 866).unwrap();
    // 0x80 is "А" in 866 and "Ђ" in 1251.
    let raw = [0x80];
    assert_eq!(decode_name_with(&raw, &[], 0, 0, pages), "А");
    assert_eq!(decode_name_with(&raw, &[], 0, 11, pages), "А");
    assert_eq!(decode_name_with(&raw, &[], 0, 10, pages), "Ђ");
    assert_eq!(decode_name_with(&raw, &[], 0, 19, pages), "Ђ");
    assert_eq!(decode_name_with(&raw, &[], 0, 3, pages), "\u{fffd}");
    assert_eq!(decode_name_with(&raw, &[], 0x0800, 0, pages), "\u{fffd}");
    // A system with the UTF-8 option on uses UTF-8 for both.
    let utf8 = CodePages::new(UTF8, UTF8).unwrap();
    assert_eq!(decode_name_with("ж".as_bytes(), &[], 0, 0, utf8), "ж");
    assert_eq!(decode_name_with("ж".as_bytes(), &[], 0, 10, utf8), "ж");
    // A Japanese system decodes Shift-JIS names from DOS hosts.
    let japanese = CodePages::new(932, 932).unwrap();
    assert_eq!(decode_name_with(&[0x82, 0xA0], &[], 0, 0, japanese), "あ");
    assert!(CodePages::new(1252, 12345).is_none());
    assert_eq!(CodePages::default(), CodePages::new(1252, 437).unwrap());
}

#[test]
fn a_unicode_path_field_wins_over_every_code_page() {
    let options = WriterOptions {
        clock: Clock::Fixed(DosDateTime::new(2026, 12, 22, 12, 0, 0).unwrap()),
        ..WriterOptions::default()
    };
    let mut builder = ArchiveBuilder::new();
    builder.add_file("日本/図面.dat", b"drawing data").unwrap();
    let bytes = builder.to_vec(options).unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    for e in archive.entries() {
        for page in SUPPORTED {
            let pages = CodePages::new(page, page).unwrap();
            assert_eq!(
                e.decoded_name_with(pages),
                e.name().unwrap(),
                "code page {page}"
            );
        }
    }
}
