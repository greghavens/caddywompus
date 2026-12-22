//! Choices the samples support where Fusion's exact behavior was not confirmed when the item
//! was raised (see `UNCERTAIN.md`). Each test pins the current choice; the active tests are
//! resolved against the native kernel and the recovered corpus, and the ignored ones record
//! settled divergences or open questions.

use cw_sab::format::LEGACY_FORMAT;
use cw_sab::header::{FUSION_FORMAT_REVISION, HISTORY_FLAG, Header, REVISION_MASK, history_units};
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
/// order, marker spelling). The kernel's marker selection input is recorded in the registry
/// (UNCERTAIN item 2); this pin checks the magic-based helper, so its parity claim covers
/// only the cases where the two readings agree.
#[test]
fn legacy_magic_format_and_markers() {
    assert_eq!(LEGACY_FORMAT, Format::new(4, Endian::Little).unwrap());
    assert_eq!(marker_word(Magic::Legacy), b"ACIS");
    assert_eq!(marker_word(Magic::ASM4), b"ASM");
}

/// Compare: the header units value of `.smbh` members saved by the current build, with and
/// without history-heavy designs. The ignore string below states the settled divergence.
/// Evidence separation (UNCERTAIN item 3): the × 10.0 history multiplier and the 10.0
/// ordinary-body value are registry-backed relationships, not observations across kernels;
/// the corpus evidence is separate — the recovered 229.10 members store 100.0 (history
/// bodies) and 10.0 (ordinary ones), where the crate's rule gives 30.0 for that kernel.
#[test]
#[ignore = "settled with divergence — re-checked 2026-12-22: the true units value is the kernel minor version × 10.0 for history bodies (samples by kernel 229.10 store 100.0, the crate rule says 30.0) and 10.0 for ordinary bodies; the 227.2.x→20.0/else-30.0 rule is a coarse approximation that only holds for 226.x/227.x-era kernels, pin stands"]
fn history_units_value() {
    assert_eq!(history_units(b"ASM 227.2.0.65535 NT"), 20.0);
    assert_eq!(history_units(b"ASM 227.3.1.65535 NT"), 30.0);
    assert_eq!(history_units(b"ASM 226.3.0.65535 OSX"), 30.0);
}

/// Compare: save a design whose body carries a string longer than 255 bytes (for example a
/// long attribute name) and inspect the tag used.
#[test]
#[ignore = "settled with divergence — re-checked 2026-12-22: the native long-string form is tag 9 with a stream-width length (native thresholds in the registry); the crate uses tag 0x12 with a u32 length and thresholds ≤255/≤65535, and its reader rejects the native tag-9 form, pin stands"]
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

/// Compare: save a body with the current build and inspect the file-format revision the writer
/// puts in the header flags. The writer stores `FUSION_FORMAT_REVISION` (2) in flags bits 1-7;
/// every recovered ground-truth member (kernel 229.10) carries revision 1, and the native
/// kernel writes its own save-file-format version there — a value computed from the writing
/// kernel's packed save version (the arithmetic is in the registry; UNCERTAIN item 6). This
/// pin records the current contract: the revision lands in bits 1-7 of flags and is
/// independent of the history bit.
#[test]
#[ignore = "needs differential confirmation"]
fn writer_revision_contract() {
    let header = Header::fusion("ASM 229.10.0.65535 NT", "", 0, false);
    // The revision lands in flags bits 1-7 exactly as FUSION_FORMAT_REVISION.
    assert_eq!(header.format_revision(), FUSION_FORMAT_REVISION);
    // With no history, nothing outside the revision field is set.
    assert_eq!(header.flags & !REVISION_MASK, 0);
    // The history bit (bit 0) is independent of the revision field.
    let with_history = Header::fusion("ASM 229.10.0.65535 NT", "", 0, true);
    assert_eq!(with_history.format_revision(), FUSION_FORMAT_REVISION);
    assert_eq!(with_history.flags & !REVISION_MASK, HISTORY_FLAG);
    assert!(with_history.has_history());
}
