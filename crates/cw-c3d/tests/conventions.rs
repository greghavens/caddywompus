//! Container conventions: how sections are split, how versions are addressed and stamped,
//! how chunks are framed, which header fields are hints, how the writer lock behaves, how
//! blob references and empty sections are represented, and how restore re-points history.

use std::fs;
use std::io::Write;
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

use cw_c3d::chunk::{self, ChunkCodec};
use cw_c3d::{
    COMMIT_FLAG_RESTORED, Container, Error, FileView, HEADER_SIZE, RECORD_GROUP, ZSTD_LEVEL,
};

/// Scratch directory under the maintainer's sanctioned scratch area (never `/tmp`).
fn scratch(name: &str) -> PathBuf {
    let home = std::env::var("HOME").unwrap_or_default();
    let dir = PathBuf::from(home).join("tmp/caddywompus-test/cw-c3d-tests");
    let _ = fs::create_dir_all(&dir);
    dir.join(name)
}

fn now_ms() -> u64 {
    u64::try_from(
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_millis(),
    )
    .unwrap()
}

/// Byte offset of the little-endian u32 commit count in the header: magic 5 + version 4 +
/// header size 4 + arena start 8 + latest-commit hint 8.
const COUNT_AT: usize = 29;

fn header_count(bytes: &[u8]) -> u32 {
    u32::from_le_bytes(bytes[COUNT_AT..COUNT_AT + 4].try_into().unwrap())
}

/// Record sections split by size only, at 256 KiB, with the remainder last; the container
/// never counts records.
#[test]
fn record_group_split_by_size_only() {
    let data = vec![0xABu8; RECORD_GROUP * 2 + 17];
    let pieces = chunk::split_section("segment/2/records", &data);
    assert_eq!(pieces.len(), 3);
    assert_eq!(pieces[0].len(), RECORD_GROUP);
    assert_eq!(pieces[1].len(), RECORD_GROUP);
    assert_eq!(pieces[2].len(), 17);
}

/// Record alignment is the mapping layer's: pieces passed through `set_section_chunks` are
/// stored exactly as given, in order.
#[test]
fn caller_pieces_are_kept_as_given() {
    let path = scratch("caller_pieces.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    let pieces: Vec<Vec<u8>> = vec![vec![1u8; 10], vec![2u8; 20], vec![3u8; 30]];
    c.set_section_chunks(
        "segment/2/records",
        pieces
            .iter()
            .map(|p| (p.clone(), ChunkCodec::Default))
            .collect(),
    )
    .unwrap();
    let commit = c.save("pieces").unwrap();
    let refs = &commit.sections["segment/2/records"].refs;
    let lens: Vec<u64> = refs.iter().map(|r| r.uncomp_len).collect();
    assert_eq!(lens, vec![10, 20, 30]);
    assert_eq!(
        c.read_section(&commit, "segment/2/records").unwrap(),
        pieces.concat()
    );
    drop(c);
    let _ = fs::remove_file(&path);
}

/// Versions are addressed by a 1-based ordinal, oldest first. Saves and restores append
/// ordinal n+1, ordinals survive reopen, and only compaction renumbers (to a single 1).
#[test]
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
    assert_eq!(versions[0].ordinal, 1);
    assert_eq!(versions[1].message, "second");
    assert_eq!(versions[1].ordinal, 2);
    assert!(matches!(
        c.commit_at(0),
        Err(Error::NoSuchVersion { ordinal: 0 })
    ));
    assert!(matches!(
        c.commit_at(3),
        Err(Error::NoSuchVersion { ordinal: 3 })
    ));

    let restored = c.restore(1).unwrap();
    assert_eq!(restored.ordinal, 3);
    assert_eq!(c.head().unwrap().ordinal, 3);
    let after_restore = c.versions().unwrap();
    assert_eq!(&after_restore[..2], &versions[..]);

    drop(c);
    let mut c = Container::open(&path).unwrap();
    let reopened = c.versions().unwrap();
    assert_eq!(reopened, after_restore);

    let compacted = c.compact(3).unwrap();
    assert_eq!(compacted.ordinal, 1);
    let after_compact = c.versions().unwrap();
    assert_eq!(after_compact.len(), 1);
    assert_eq!(after_compact[0].ordinal, 1);
    assert!(matches!(
        c.commit_at(2),
        Err(Error::NoSuchVersion { ordinal: 2 })
    ));
    assert_eq!(
        c.read_section(&after_compact[0], "index/main").unwrap(),
        b"v1".to_vec()
    );
    drop(c);
    let _ = fs::remove_file(&path);
}

/// Wall time is u64 milliseconds since the Unix epoch (UTC); order comes from `seq`.
#[test]
fn wall_time_is_epoch_millis() {
    let path = scratch("wall_time.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"x").unwrap();
    let before = now_ms();
    let first = c.save("stamp").unwrap();
    let after = now_ms();
    assert!(before <= first.wall_ms && first.wall_ms <= after);
    c.set_section("index/main", b"y").unwrap();
    let second = c.save("stamp again").unwrap();
    assert!(second.seq > first.seq);
    assert!(second.wall_ms >= first.wall_ms);
    drop(c);
    let _ = fs::remove_file(&path);
}

/// Chunks compress in one shot at level 3; with the locked zstd stack the frame bytes are
/// fixed, which the golden frame below records. A deliberate dependency bump that changes
/// them updates the golden frame; identity is the BLAKE3 hash, not the frame bytes.
#[test]
fn zstd_frames_follow_the_lock() {
    // The golden frame cannot detect a level change on its own (this input emits the same
    // bytes at many levels), so the level is checked explicitly.
    assert_eq!(ZSTD_LEVEL, 3);
    let data: Vec<u8> = (0..10_000u32).map(|i| (i % 251) as u8).collect();
    let (comp, flags) = chunk::compress_chunk(&data).unwrap();
    assert_eq!(flags, 0);
    // The 271 bytes the locked zstd stack (libzstd 1.5.7, level 3) emits for this input.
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
    assert_eq!(comp, golden);
    let hash = *blake3::hash(&data).as_bytes();
    let out = chunk::decompress_chunk(&comp, data.len() as u64, flags, &hash).unwrap();
    assert_eq!(out, data);
}

/// The reader accepts any valid single zstd frame, including a streamed one with a content
/// checksum and no declared content size.
#[test]
fn reader_accepts_streamed_frames() {
    let data: Vec<u8> = (0..50_000u32).map(|i| (i * 7 % 253) as u8).collect();
    let mut enc = zstd::stream::Encoder::new(Vec::new(), 3).unwrap();
    enc.include_checksum(true).unwrap();
    enc.include_contentsize(false).unwrap();
    enc.write_all(&data).unwrap();
    let frame = enc.finish().unwrap();
    let hash = *blake3::hash(&data).as_bytes();
    let out = chunk::decompress_chunk(&frame, data.len() as u64, 0, &hash).unwrap();
    assert_eq!(out, data);
}

/// `header.commit_count` is a hint: readers never enforce it, history comes from the
/// verified commit chain, and the next save rewrites it with the head's ordinal.
#[test]
fn commit_count_is_not_enforced() {
    let path = scratch("commit_count.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"x").unwrap();
    c.save("one").unwrap();
    let bytes = c.bytes().to_vec();
    drop(c);
    assert_eq!(header_count(&bytes), 1);
    for (name, value) in [
        ("commit_count_high.c3d", 0xFFu8),
        ("commit_count_zero.c3d", 0),
    ] {
        let mut bad = bytes.clone();
        bad[COUNT_AT] = value;
        let bad_path = scratch(name);
        let _ = fs::remove_file(&bad_path);
        fs::write(&bad_path, &bad).unwrap();
        let mut reopened = Container::open(&bad_path).unwrap();
        assert_eq!(reopened.versions().unwrap().len(), 1);
        reopened.set_section("index/main", b"y").unwrap();
        reopened.save("two").unwrap();
        drop(reopened);
        assert_eq!(header_count(&fs::read(&bad_path).unwrap()), 2);
        let _ = fs::remove_file(&bad_path);
    }
    let _ = fs::remove_file(&path);
}

/// One writer per file: a second open fails with `Locked` while a handle lives (also after
/// compaction re-locks the replaced file); lock-free readers are never blocked.
#[test]
fn writer_lock_is_taken() {
    let path = scratch("writer_lock.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"x").unwrap();
    c.save("one").unwrap();
    assert!(matches!(Container::open(&path), Err(Error::Locked)));

    let image = fs::read(&path).unwrap();
    let view = FileView::parse(&image).unwrap();
    assert_eq!(view.versions().unwrap().len(), 1);
    assert_eq!(&view.latest().unwrap(), c.head().unwrap());

    c.set_section("index/main", b"y").unwrap();
    c.save("two").unwrap();
    c.compact(2).unwrap();
    assert!(matches!(Container::open(&path), Err(Error::Locked)));

    drop(c);
    let second = Container::open(&path).unwrap();
    assert_eq!(second.versions().unwrap().len(), 1);
    drop(second);
    let _ = fs::remove_file(&path);
}

/// Blob references are enforced at least once: a duplicate reference is accepted, an
/// unreferenced blob rejects the save. Exactly-once is the mapping layer's rule.
#[test]
fn blob_refs_are_at_least_once() {
    let path = scratch("blob_refs.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("blob/body", b"data").unwrap();
    c.set_section("segment/2/records", b"records").unwrap();
    c.reference_blob("blob/body").unwrap();
    c.reference_blob("blob/body").unwrap();
    assert!(c.save("dup ref").is_ok());
    drop(c);
    let mut c2 = Container::open(&path).unwrap();
    c2.set_section("blob/orphan", b"orphan").unwrap();
    assert!(matches!(c2.save("orphan"), Err(Error::UnreferencedBlob(_))));
    drop(c2);
    let _ = fs::remove_file(&path);
}

/// Chunks are verified when read, not at open; `verify_all` is the full check.
#[test]
fn chunks_verified_on_read() {
    let path = scratch("verify_on_read.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"x").unwrap();
    c.save("one").unwrap();
    c.verify_all().unwrap();
    drop(c);
    // Corrupt the first arena byte (the chunk): open still succeeds because the commit
    // record is intact, but reading the section fails on the hash.
    let mut bad = fs::read(&path).unwrap();
    bad[256] ^= 0xFF;
    let bad_path = scratch("verify_on_read_bad.c3d");
    let _ = fs::remove_file(&bad_path);
    fs::write(&bad_path, &bad).unwrap();
    let reopened = Container::open(&bad_path).unwrap();
    let head = reopened.head().unwrap().clone();
    assert!(reopened.read_section(&head, "index/main").is_err());
    assert!(reopened.verify_all().is_err());
    drop(reopened);
    let _ = fs::remove_file(&path);
    let _ = fs::remove_file(&bad_path);
}

/// An empty section is present with zero chunk references and reads back empty; an absent
/// section is not in the commit and reading it fails. Both survive reopen and restore.
#[test]
fn empty_section_has_no_chunks() {
    assert!(chunk::split_section("index/main", b"").is_empty());
    let path = scratch("empty_section.c3d");
    let _ = fs::remove_file(&path);
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"content").unwrap();
    c.set_section("index/gone", b"soon removed").unwrap();
    c.save("full").unwrap();

    let len_before = c.file_len();
    c.set_section("index/empty", b"").unwrap();
    c.remove_section("index/gone");
    let commit = c.save("empty").unwrap();
    // Nothing but the commit record was appended: an empty section stores no chunk.
    assert_eq!(commit.offset, len_before);
    assert!(commit.sections["index/empty"].refs.is_empty());
    assert!(c.read_section(&commit, "index/empty").unwrap().is_empty());
    assert!(!commit.sections.contains_key("index/gone"));
    assert!(c.read_section(&commit, "index/gone").is_err());

    c.set_section("index/main", b"changed").unwrap();
    c.save("changed").unwrap();
    let restored = c.restore(2).unwrap();
    assert!(restored.sections["index/empty"].refs.is_empty());
    assert!(!restored.sections.contains_key("index/gone"));

    drop(c);
    let reopened = Container::open(&path).unwrap();
    let head = reopened.head().unwrap().clone();
    assert!(head.sections["index/empty"].refs.is_empty());
    assert!(
        reopened
            .read_section(&head, "index/empty")
            .unwrap()
            .is_empty()
    );
    assert!(reopened.read_section(&head, "index/gone").is_err());
    drop(reopened);
    let _ = fs::remove_file(&path);
}

/// Restore appends one commit (flagged restored) holding the target's exact ordered chunk
/// references: nothing is decoded, re-chunked or rewritten.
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
    let disk_before = fs::read(&path).unwrap();
    assert_eq!(disk_before.len() as u64, len_before_restore);
    let restored = c.restore(1).unwrap();
    assert_eq!(restored.flags & COMMIT_FLAG_RESTORED, COMMIT_FLAG_RESTORED);
    // The arena grew only by the new commit record, which points at the target's refs.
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
    // Every byte after the mutable header and before the old EOF is unchanged.
    let disk_after = fs::read(&path).unwrap();
    assert_eq!(disk_after.len() as u64, restored.end);
    assert_eq!(
        &disk_after[HEADER_SIZE..len_before_restore as usize],
        &disk_before[HEADER_SIZE..len_before_restore as usize]
    );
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
    drop(reopened);
    let _ = fs::remove_file(&path);
}
