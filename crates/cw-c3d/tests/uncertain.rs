//! Conventions whose exact form is not confirmed against the design's alternatives.
//!
//! Each item mirrors an entry in `UNCERTAIN.md`. Items 1–9 are ignored pins: re-examined
//! 2026-12-21 against the cited decompiled targets (registry §4), every pin stands with an
//! annotation in the ignore string; the doc comment states what to compare against. Item 10
//! is settled by the design decision of 2026-12-20 and runs as an active regression test.

use std::fs;
use std::path::PathBuf;

use cw_c3d::chunk;
use cw_c3d::{COMMIT_FLAG_RESTORED, Container, RECORD_GROUP};

/// Scratch directory under the maintainer's sanctioned scratch area (never `/tmp`).
fn scratch(name: &str) -> PathBuf {
    let home = std::env::var("HOME").unwrap_or_default();
    let dir = PathBuf::from(home).join("tmp/fusion-re/cw-c3d-tests");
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
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-2): design permits ordinal and/or hash addressing; ordinal chosen; no container addressing body exists in the cited targets"]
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
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-3): design requires wall time plus a monotonic counter but fixes no unit; no timestamp-unit evidence in the cited targets"]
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
/// Compare against: frames emitted by another libzstd build (still valid, different bytes).
#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-4): level and BLAKE3 identity are settled by design; frame provenance is a construction fact of this crate's zstd stack"]
fn zstd_frames_follow_the_lock() {
    let data: Vec<u8> = (0..10_000u32).map(|i| (i % 251) as u8).collect();
    let (comp, flags) = chunk::compress_chunk(&data).unwrap();
    assert_eq!(flags, 0);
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
/// Compare against: a save that also rejects a blob referenced twice, or a mapping layer that
/// counts references itself.
#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-7): the design states the existence-check rule verbatim; duplicate acceptance follows from that wording"]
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
/// Compare against: a reader that verifies every chunk at open (slow but stricter).
#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (registry cw-c3d-8): open verifies records not chunks matches the design default; verify_all stays the explicit full-file check"]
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
/// different arena placement).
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
    let _ = fs::remove_file(&path);
}
