//! Choices the samples support but Fusion's current behavior has not confirmed (see
//! `UNCERTAIN.md`). Each test pins the current choice and is ignored until a differential run
//! against Fusion confirms it.

use cw_sab::format::LEGACY_FORMAT;
use cw_sab::header::history_units;
use cw_sab::record::{HISTORY_HAS_OWN_INDEX_SPACE, marker_word};
use cw_sab::{Endian, Format, Magic, StrForm};

/// Compare: open in Fusion streams with each magic (`ASM BinaryFile4/5/8/9`, `ACIS
/// BinaryFile`) and check which are accepted.
#[test]
#[ignore = "needs differential confirmation"]
fn accepted_magic_variants() {
    for digit in [b'4', b'5', b'8', b'9'] {
        let mut magic = *b"ASM BinaryFile0";
        magic[14] = digit;
        assert_eq!(Magic::parse(&magic), Some(Magic::Asm(digit)));
    }
    assert_eq!(Magic::parse(b"ACIS BinaryFile"), Some(Magic::Legacy));
}

/// Compare: a stream with the legacy magic as Fusion's kernel reads it (integer width, byte
/// order, marker spelling).
#[test]
#[ignore = "needs differential confirmation"]
fn legacy_magic_format_and_markers() {
    assert_eq!(LEGACY_FORMAT, Format::new(4, Endian::Little).unwrap());
    assert_eq!(marker_word(Magic::Legacy), b"ACIS");
    assert_eq!(marker_word(Magic::ASM4), b"ASM");
}

/// Compare: the header units value of `.smbh` members saved by the current build, with and
/// without history-heavy designs.
#[test]
#[ignore = "needs differential confirmation"]
fn history_units_value() {
    assert_eq!(history_units(b"ASM 227.2.0.65535 NT"), 20.0);
    assert_eq!(history_units(b"ASM 227.3.1.65535 NT"), 30.0);
    assert_eq!(history_units(b"ASM 226.3.0.65535 OSX"), 30.0);
}

/// Compare: save a design whose body carries a string longer than 255 bytes (for example a
/// long attribute name) and inspect the tag used.
#[test]
#[ignore = "needs differential confirmation"]
fn string_form_for_long_strings() {
    assert_eq!(StrForm::for_len(255), Some(StrForm::Short));
    assert_eq!(StrForm::for_len(256), Some(StrForm::Medium));
    assert_eq!(StrForm::for_len(65_536), Some(StrForm::Long));
}

/// Compare: load an `.smbh` member in Fusion after renumbering its history records, and check
/// which pointers must change with them.
#[test]
#[ignore = "needs differential confirmation"]
fn history_index_space() {
    const { assert!(HISTORY_HAS_OWN_INDEX_SPACE) };
}
