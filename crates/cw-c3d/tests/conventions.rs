//! Conventions whose exact form is not confirmed against the design's alternatives.
//!
//! Each item mirrors an entry in `UNCERTAIN.md`. Items 1–6 and 9 are ignored pins
//! (re-checked 2026-12-21; see the private registry, §4): every pin stands with an
//! annotation in the ignore string; the doc comment states what to compare against.
//! Items 7, 8 and 10 are settled by the design draft (blob-reference rule §3,
//! verify-on-read default §6, non-destructive re-point restore §12.5) and run as active
//! regression tests.

use std::fs;
use std::path::PathBuf;

use cw_c3d::chunk;
use cw_c3d::{COMMIT_FLAG_RESTORED, Container, HEADER_SIZE, RECORD_GROUP, ZSTD_LEVEL};

/// Scratch directory under the maintainer's sanctioned scratch area (never `/tmp`).
fn scratch(name: &str) -> PathBuf {
    let home = std::env::var("HOME").unwrap_or_default();
    let dir = PathBuf::from(home).join("tmp/caddywompus-test/cw-c3d-tests");
    let _ = fs::create_dir_all(&dir);
    dir.join(name)
}

/// Item 1. Record groups split by size only: 256 KiB boundaries, no record counting.
///
/// Compare against: a mapping layer that splits at record boundaries instead; the
/// "or N records" alternative.
#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-1): container stays content-agnostic, so bytes-only splitting is forced and record alignment is the mapping layer's job"]
fn record_group_split_by_size_only() {
    let data = vec![0xABu8; RECORD_GROUP * 2 + 17];
    let pieces = chunk::split_section("segment/2/records", &data);
    assert_eq!(pieces.len(), 3);
    assert_eq!(pieces[0].len(), RECORD_GROUP);
    assert_eq!(pieces[2].len(), 17);
}

/// Item 2. Versions are addressed by 1-based ordinal, oldest first.
///
/// Compare against: addressing by commit hash (stable across compaction).
#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-2): design permits ordinal and/or hash addressing; ordinal chosen"]
fn address_by_ordinal() {
    let path = scratch("address_by_ordinal.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"v1").unwrap();
    c.save("first").unwrap();
    c.set_section("index/main", b"v2").unwrap();
    c.save("second").unwrap();
    let versions = c.versions().unwrap();
    assert_eq!(versions[0].message, "first");
    assert_eq!(versions[1].message, "second");
    assert_eq!(versions[1].ordinal, 2);
    assert!(c.commit_at(0).is_err());
    assert!(c.commit_at(3).is_err());
    let _ = fs::remove_file(&path);
}

/// Item 3. Wall time is u64 milliseconds since the Unix epoch.
///
/// Compare against: epoch seconds or a structured timestamp.
#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-3): design requires wall time plus a monotonic counter but fixes no unit"]
fn wall_time_is_epoch_millis() {
    let path = scratch("wall_time.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"x").unwrap();
    let commit = c.save("stamp").unwrap();
    // Anything after 2001-09-09 in ms is > 1e12; seconds would be < 1e9.
    assert!(commit.wall_ms > 1_000_000_000_000);
    let _ = fs::remove_file(&path);
}

/// Item 4. zstd frames follow the locked libzstd (1.5.7 via Cargo.lock).
///
/// The compression path's level is checked explicitly (`ZSTD_LEVEL`, design section 12.2:
/// level 3). The emitted frame is then compared byte-for-byte against a golden frame
/// captured from the locked stack, which covers the emitted bytes for this input — the
/// golden frame alone cannot detect a level change, because this easy input emits the same
/// bytes at many levels. Compare against: frames emitted by another libzstd build (still
/// valid, different bytes) — provenance beyond the locked build stays untested.
#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-4): level asserted explicitly and BLAKE3 identity settled by design; the golden frame pins the locked stack's emitted bytes; frame provenance against another libzstd build stays unconfirmed"]
fn zstd_frames_follow_the_lock() {
    // The compression path compresses at crate::ZSTD_LEVEL (chunk.rs); the design-required
    // level is 3 (design section 12.2). The golden-frame comparison below covers the
    // emitted bytes, not the level: for this input the same bytes arise at many levels,
    // so the level itself needs this explicit check.
    assert_eq!(ZSTD_LEVEL, 3);
    let data: Vec<u8> = (0..10_000u32).map(|i| (i % 251) as u8).collect();
    let (comp, flags) = chunk::compress_chunk(&data).unwrap();
    assert_eq!(flags, 0);
    // Golden frame: the 271 bytes the locked zstd stack (libzstd 1.5.7, level 3) emitted
    // for this exact input on 2026-12-21. A stack change that alters the emitted bytes
    // breaks the byte comparison below; a level change can leave them unchanged (hence
    // the explicit level check above).
    const GOLDEN_HEX: &str = concat!(
        "28b52ffd6010262d0800b40f000102030405060708090a0b0c0d0e",
        "0f101112131415161718191a1b1c1d1e1f20212223242526272829",
        "2a2b2c2d2e2f303132333435363738393a3b3c3d3e3f4041424344",
        "45464748494a4b4c4d4e4f505152535455565758595a5b5c5d5e5f",
        "606162636465666768696a6b6c6d6e6f707172737475767778797a",
        "7b7c7d7e7f808182838485868788898a8b8c8d8e8f909192939495",
        "969798999a9b9c9d9e9fa0a1a2a3a4a5a6a7a8a9aaabacadaeafb0",
        "b1b2b3b4b5b6b7b8b9babbbcbdbebfc0c1c2c3c4c5c6c7c8c9cacb",
        "cccdcecfd0d1d2d3d4d5d6d7d8d9dadbdcdddedfe0e1e2e3e4e5e6",
        "e7e8e9eaebecedeeeff0f1f2f3f4f5f6f7f8f9fa01007b09e3e78d",
        "14",
    );
    let golden: Vec<u8> = (0..GOLDEN_HEX.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&GOLDEN_HEX[i..i + 2], 16).unwrap())
        .collect();
    assert_eq!(comp.len(), golden.len());
    assert_eq!(comp, golden);
    let hash = *blake3::hash(&data).as_bytes();
    let out = chunk::decompress_chunk(&comp, data.len() as u64, flags, &hash).unwrap();
    assert_eq!(out, data);
}

/// Item 5. `header.commit_count` is informational and never enforced on read.
///
/// Compare against: a reader that rejects a file whose count disagrees with the chain.
#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-5): the design's recovery model never consumes the header count; an enforcement policy is unsettled"]
fn commit_count_is_not_enforced() {
    let path = scratch("commit_count.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"x").unwrap();
    c.save("one").unwrap();
    let bytes = c.bytes().to_vec();
    // Corrupt only the count field: header magic 5 + version 4 + header size 4 +
    // arena start 8 = 21, so the commit hint is bytes 21..29 and the count is bytes
    // 29..33. Byte 29 is the count's low byte.
    let mut bad = bytes.clone();
    bad[29] = 0xFF;
    let bad_path = scratch("commit_count_bad.c3d");
    fs::write(&bad_path, &bad).unwrap();
    let reopened = Container::open(&bad_path).unwrap();
    assert_eq!(reopened.versions().unwrap().len(), 1);
    let _ = fs::remove_file(&path);
    let _ = fs::remove_file(&bad_path);
}

/// Item 6. One writer per file, enforced by an advisory lock taken at open.
///
/// Compare against: a file with no lock, where concurrent writers interleave arena
/// appends and the torn-tail truncation recovers only the common crash cases.
#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-6): the one-writer advisory-lock model is settled by design; the fail-fast Locked enforcement detail is this crate's"]
fn writer_lock_is_taken() {
    let path = scratch("no_lock.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"x").unwrap();
    c.save("one").unwrap();
    // A second handle on the same path is refused while the first is alive.
    assert!(matches!(Container::open(&path), Err(cw_c3d::Error::Locked)));
    drop(c);
    let second = Container::open(&path).unwrap();
    assert!(second.versions().is_ok());
    drop(second);
    let _ = fs::remove_file(&path);
}

/// Item 7. Blob references are enforced at least once, not exactly once.
///
/// Settled by the design draft §3 (blob-reference rule): a save checks that every `blob/*`
/// section is referenced at least once and rejects the rest; exactly-once is the mapping
/// layer's rule, so a duplicate reference is accepted here. Compare against: a save that
/// also rejects a blob referenced twice, or a mapping layer that counts references itself.
#[test]
fn blob_refs_are_at_least_once() {
    let path = scratch("blob_refs.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("blob/body", b"data").unwrap();
    c.set_section("segment/2/records", b"records").unwrap();
    // Referencing the same blob twice is accepted (at-least-once, not exactly-once).
    c.reference_blob("blob/body").unwrap();
    c.reference_blob("blob/body").unwrap();
    assert!(c.save("dup ref").is_ok());
    // An unreferenced blob is rejected.
    drop(c);
    let mut c2 = Container::open(&path).unwrap();
    c2.set_section("blob/orphan", b"orphan").unwrap();
    assert!(matches!(
        c2.save("orphan"),
        Err(cw_c3d::Error::UnreferencedBlob(_))
    ));
    let _ = fs::remove_file(&path);
}

/// Item 8. Chunks are verified when read, not at open; `verify_all` is the full check.
///
/// Settled by the design draft §6: verify-on-read for the chunks actually accessed is the
/// default integrity policy, the full-file check stays an explicit operation, and
/// [`cw_c3d::Container::open_strict`] is the optional strict mode. Compare against: a reader
/// that verifies every chunk at open (slow but stricter).
#[test]
fn chunks_verified_on_read() {
    let path = scratch("verify_on_read.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"x").unwrap();
    c.save("one").unwrap();
    c.verify_all().unwrap();
    // Corrupt one arena byte after the record was written: open still succeeds (records
    // are intact), but reading the section fails on the hash.
    let bytes = fs::read(&path).unwrap();
    let mut bad = bytes;
    let chunk_off = 256usize;
    bad[chunk_off] ^= 0xFF;
    let bad_path = scratch("verify_on_read_bad.c3d");
    fs::write(&bad_path, &bad).unwrap();
    let reopened = Container::open(&bad_path).unwrap();
    let head = reopened.head().unwrap().clone();
    assert!(reopened.read_section(&head, "index/main").is_err());
    let _ = fs::remove_file(&path);
    let _ = fs::remove_file(&bad_path);
}

/// Item 9. An empty section has zero chunk references.
///
/// Compare against: one stored empty chunk per empty section.
#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-9): design silent; the mapping layer must distinguish no-content from content"]
fn empty_section_has_no_chunks() {
    assert!(chunk::split_section("index/main", b"").is_empty());
    let path = scratch("empty_section.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"").unwrap();
    let commit = c.save("empty").unwrap();
    assert!(commit.sections["index/main"].refs.is_empty());
    assert!(c.read_section(&commit, "index/main").unwrap().is_empty());
    let _ = fs::remove_file(&path);
}

/// Item 10. Restore re-points by copying the target's exact references, not by
/// re-chunking.
///
/// Settled by the design decision of 2026-12-20 (design draft §12.5 "non-destructive
/// re-point restore", with §2 and §7): this test is an active regression, not a pin.
/// Compare against: a restore that re-chunks the content (same hashes, possibly
/// different arena placement) or rewrites earlier records in place.
#[test]
fn restore_appends_without_rewriting() {
    let path = scratch("restore.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"original").unwrap();
    c.save("v1").unwrap();
    c.set_section("index/main", b"changed").unwrap();
    c.save("v2").unwrap();
    let len_before_restore = c.file_len();
    // Snapshot the on-disk image before the restore: everything from the end of the
    // mutable header to the current EOF must come back byte-identical afterwards.
    let disk_before = fs::read(&path).unwrap();
    assert_eq!(disk_before.len() as u64, len_before_restore);
    let restored = c.restore(1).unwrap();
    assert_eq!(restored.flags & COMMIT_FLAG_RESTORED, COMMIT_FLAG_RESTORED);
    // The arena grew only by the new commit record: the restored commit starts exactly
    // where the file ended before the restore, and points at the target's references.
    assert_eq!(restored.offset, len_before_restore);
    assert_eq!(
        restored.sections["index/main"].refs,
        c.commit_at(1).unwrap().sections["index/main"].refs
    );
    assert_eq!(
        c.read_section(&restored, "index/main").unwrap(),
        b"original".to_vec()
    );
    assert_eq!(c.versions().unwrap().len(), 3);
    // On-disk regression: the restore appended one commit record and rewrote nothing.
    // Every byte from the end of the mutable header to the pre-restore EOF is unchanged
    // (the header's latest-commit hint moves, so the header itself is excluded), and the
    // new record sits exactly after the old EOF.
    let disk_after = fs::read(&path).unwrap();
    assert_eq!(disk_after.len() as u64, restored.end);
    assert_eq!(
        &disk_after[HEADER_SIZE..len_before_restore as usize],
        &disk_before[HEADER_SIZE..len_before_restore as usize]
    );
    // Reopen from disk: every version is still readable, including the two originals.
    drop(c);
    let reopened = Container::open(&path).unwrap();
    let versions = reopened.versions().unwrap();
    assert_eq!(versions.len(), 3);
    assert_eq!(
        reopened.read_section(&versions[0], "index/main").unwrap(),
        b"original".to_vec()
    );
    assert_eq!(
        reopened.read_section(&versions[1], "index/main").unwrap(),
        b"changed".to_vec()
    );
    assert_eq!(
        reopened.read_section(&versions[2], "index/main").unwrap(),
        b"original".to_vec()
    );
    let _ = fs::remove_file(&path);
}
