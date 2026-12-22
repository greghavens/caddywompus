//! Choices the samples support where Fusion's exact behavior was not confirmed when the item
//! was raised (see `UNCERTAIN.md`). Each test pins the current choice; the active tests are
//! resolved against the kernel's checked behaviour and the observed members, and the ignored
//! ones record settled divergences or open questions.

use cw_sab::Writer;
use cw_sab::format::LEGACY_FORMAT;
use cw_sab::header::{
    CURRENT_FORMAT_REVISION, CURRENT_REVISION_MIN_VERSION, FALLBACK_HISTORY_UNITS, HISTORY_FLAG,
    Header, LEGACY_FORMAT_REVISION, REVISION_MASK, UNREVISED_MAX_VERSION,
    format_revision_for_version, history_units,
};
use cw_sab::record::{HISTORY_HAS_OWN_INDEX_SPACE, marker_word};
use cw_sab::{Endian, Format, Magic, StrForm};

/// Compare: open in Fusion streams with each magic (`ASM BinaryFile4/5/8/9`, `ACIS
/// BinaryFile`) and check which are accepted.
#[test]
fn accepted_magic_variants() {
    for digit in *b"4589" {
        let mut magic = *b"ASM BinaryFile0";
        magic[14] = digit;
        assert_eq!(Magic::parse(&magic), Some(Magic::Asm(digit)));
    }
    assert_eq!(Magic::parse(b"ACIS BinaryFile"), Some(Magic::Legacy));
}

/// Compare: a stream with the legacy magic as Fusion's kernel reads it (integer width, byte
/// order, marker spelling). What the kernel keys the marker word off is not confirmed
/// (UNCERTAIN item 2); this pin checks the magic-based helper, so its parity claim covers
/// only the cases where the two readings agree.
#[test]
fn legacy_magic_format_and_markers() {
    assert_eq!(LEGACY_FORMAT, Format::new(4, Endian::Little).unwrap());
    assert_eq!(marker_word(Magic::Legacy), b"ACIS");
    assert_eq!(marker_word(Magic::ASM4), b"ASM");
}

/// The header units value of history bodies is the writing kernel's minor version × 10.0
/// (UNCERTAIN item 3): every observed kernel agrees — 226.3 and 227.3 store 30.0, 227.2
/// stores 20.0, 229.10 stores 100.0 and 232.8 stores 80.0.
#[test]
fn history_units_value() {
    assert_eq!(history_units(b"ASM 227.2.0.65535 NT"), 20.0);
    assert_eq!(history_units(b"ASM 227.3.1.65535 NT"), 30.0);
    assert_eq!(history_units(b"ASM 226.3.0.65535 OSX"), 30.0);
    assert_eq!(history_units(b"ASM 229.10.0.65535 NT"), 100.0);
    assert_eq!(history_units(b"ASM 232.8.1.65535 NT"), 80.0);
    // A string without a parseable minor falls back to the 227.3 value.
    for odd in [
        &b""[..],
        b"ASM 232",
        b"ASM 232.",
        b"ASM 232.x",
        b"ASM 232.8x.1",
        b"ACIS 232.8.1",
        b"ASM 232.1234567890.1",
    ] {
        assert_eq!(
            history_units(odd),
            FALLBACK_HISTORY_UNITS,
            "{}",
            odd.escape_ascii()
        );
    }
    assert_eq!(history_units(b"ASM 9.4"), 40.0);
    assert_eq!(history_units(b"ASM 232.8 NT"), 80.0);
}

/// Compare: save a design whose body carries a string longer than 255 bytes (for example a
/// long attribute name) and inspect the tag used.
#[test]
#[ignore = "settled with divergence — re-checked 2026-12-22: the kernel's long-string forms are tags 7/8/9 with a stream-width length on tag 9; the crate uses tag 0x12 with a u32 length and thresholds ≤255/≤65535, and its reader rejects the kernel's tag-9 form with UnknownTag(9), pin stands"]
fn string_form_for_long_strings() {
    assert_eq!(StrForm::for_len(255), Some(StrForm::Short));
    assert_eq!(StrForm::for_len(256), Some(StrForm::Medium));
    assert_eq!(StrForm::for_len(65_536), Some(StrForm::Long));
}

/// Compare: load an `.smbh` member in Fusion after renumbering its history records, and check
/// which pointers must change with them.
#[test]
fn history_index_space() {
    const { assert!(HISTORY_HAS_OWN_INDEX_SPACE) };
}

/// Writes the header `Header::fusion` builds for `kernel` and returns the serialized version,
/// flags and units fields, read straight from the bytes (`ASM BinaryFile4` layout: version at
/// 15, flags at 27, units the first of the three trailing double tokens).
fn serialized_fields(kernel: &str, history: bool) -> (i32, i32, f64) {
    let header = Header::fusion(kernel, "", 1, history);
    let bytes = Writer::for_header(&header).unwrap().into_inner();
    assert_eq!(bytes.len(), header.encoded_len());
    let int_at = |at: usize| i32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
    let units_at = bytes.len() - 3 * 9;
    let units = f64::from_le_bytes(bytes[units_at + 1..units_at + 9].try_into().unwrap());
    (int_at(15), int_at(27), units)
}

/// The writer stores the target kernel's file-format revision in flags bits 1-7 and its
/// history units (UNCERTAIN items 3 and 6): revision 1 for the current kernels (229.10 and
/// the current build's 232.8: flags 2 and 3), revision 2 for the 226.x and 227.x kernels
/// (flags 4 and 5), and no revision at or below version 21000.
#[test]
fn writer_header_fields_follow_the_target_kernel() {
    // The current build's kernel: flags 2 / 3, history units 80.0.
    assert_eq!(
        serialized_fields("ASM 232.8.1.65535 NT", false),
        (23200, 2, 10.0)
    );
    assert_eq!(
        serialized_fields("ASM 232.8.1.65535 NT", true),
        (23200, 3, 80.0)
    );
    // The recovered corpus kernel: flags 2 / 3, history units 100.0.
    assert_eq!(
        serialized_fields("ASM 229.10.0.65535 NT", false),
        (22900, 2, 10.0)
    );
    assert_eq!(
        serialized_fields("ASM 229.10.0.65535 NT", true),
        (22900, 3, 100.0)
    );
    // The shipped samples' kernels: flags 4 / 5.
    assert_eq!(
        serialized_fields("ASM 227.3.1.65535 NT", false),
        (22700, 4, 10.0)
    );
    assert_eq!(
        serialized_fields("ASM 227.3.1.65535 NT", true),
        (22700, 5, 30.0)
    );
    assert_eq!(
        serialized_fields("ASM 227.2.0.65535 NT", true),
        (22700, 5, 20.0)
    );
    assert_eq!(
        serialized_fields("ASM 226.3.0.65535 OSX", true),
        (22600, 5, 30.0)
    );
    // Old save versions carry no revision; an unparseable kernel takes the fallback version.
    assert_eq!(serialized_fields("ASM 210.4.0 NT", true), (21000, 1, 40.0));
    assert_eq!(serialized_fields("ASM 211.4.0 NT", true), (21100, 5, 40.0));
    assert_eq!(
        serialized_fields("unknown", true),
        (22700, 5, FALLBACK_HISTORY_UNITS)
    );

    assert_eq!(format_revision_for_version(UNREVISED_MAX_VERSION), 0);
    assert_eq!(
        format_revision_for_version(UNREVISED_MAX_VERSION + 1),
        LEGACY_FORMAT_REVISION
    );
    assert_eq!(
        format_revision_for_version(CURRENT_REVISION_MIN_VERSION - 1),
        LEGACY_FORMAT_REVISION
    );
    assert_eq!(
        format_revision_for_version(CURRENT_REVISION_MIN_VERSION),
        CURRENT_FORMAT_REVISION
    );

    // The history bit (bit 0) stays independent of the revision field.
    let with_history = Header::fusion("ASM 232.8.1.65535 NT", "", 0, true);
    assert_eq!(with_history.format_revision(), CURRENT_FORMAT_REVISION);
    assert_eq!(with_history.flags & !REVISION_MASK, HISTORY_FLAG);
    assert_eq!(with_history.full_version(), 2_320_001);
}

/// A header that was read is written back with its stored version, flags and units, whatever
/// the writer would choose for a new header of that kernel.
#[test]
fn stored_header_fields_survive_a_round_trip() {
    for (kernel, flags, units) in [
        ("ASM 232.8.1.65535 NT", 3, 80.0),
        ("ASM 232.8.1.65535 NT", 5, 30.0),
        ("ASM 227.3.1.65535 NT", 3, 100.0),
        ("ASM 227.3.1.65535 NT", 5, 30.0),
    ] {
        let stored = Header {
            flags,
            units,
            ..Header::fusion(kernel, "", 1, true)
        };
        let bytes = Writer::for_header(&stored).unwrap().into_inner();
        let (back, _) = Header::parse(&bytes).unwrap();
        assert!(back.bit_eq(&stored), "{kernel} flags {flags}");
        assert_eq!(
            Writer::for_header(&back).unwrap().into_inner(),
            bytes,
            "{kernel} flags {flags}"
        );
    }
}

/// Compare: save a body from a design whose kernel is 228.x (never observed) and inspect the
/// file-format revision in the header flags. The crate gives 228.x the current revision 1
/// (UNCERTAIN item 6); the 227.x kernels write 2 and 229.x writes 1.
#[test]
#[ignore = "needs differential confirmation"]
fn revision_for_unobserved_kernel_228() {
    assert_eq!(
        Header::fusion("ASM 228.0.0.65535 NT", "", 0, false).format_revision(),
        CURRENT_FORMAT_REVISION
    );
}
