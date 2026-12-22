//! Behaviour tests for the read-write container: saves, history, restore, compaction, dedup,
//! chunking rules, the mmap read path and hostile-tail recovery.

use std::fs;
use std::path::PathBuf;

use cw_c3d::{
    ARENA_START, BLOB_SUBCHUNK, COMMIT_FLAG_COMPACTED, COMMIT_FLAG_RESTORED, COMMIT_MAGIC,
    Container, Error, FLAG_STORED, FORMAT_VERSION, FileView, HEADER_SIZE, MAGIC, RECORD_GROUP,
};

/// Scratch directory under the maintainer's sanctioned scratch area (never `/tmp`).
fn scratch_dir() -> PathBuf {
    let home = std::env::var("HOME").unwrap_or_default();
    let dir = PathBuf::from(home).join("tmp/caddywompus-test/cw-c3d-container");
    let _ = fs::create_dir_all(&dir);
    dir
}

fn scratch(name: &str) -> PathBuf {
    let path = scratch_dir().join(name);
    let _ = fs::remove_file(&path);
    path
}

#[test]
fn create_then_open_is_empty() {
    let path = scratch("empty.c3d");
    let c = Container::create(&path).unwrap();
    assert!(c.head().is_none());
    assert!(matches!(c.versions(), Err(Error::BadHeader(_))));
    drop(c);
    let reopened = Container::open(&path).unwrap();
    assert!(reopened.head().is_none());
    let _ = fs::remove_file(&path);
}

/// One writer per file: while a handle lives, a second open on the same path is refused
/// with [`Error::Locked`]; once the handle drops, the next open succeeds.
#[test]
fn second_writer_is_locked_out() {
    let path = scratch("lock.c3d");
    let c = Container::create(&path).unwrap();
    assert!(matches!(Container::open(&path), Err(Error::Locked)));
    drop(c);
    let reopened = Container::open(&path).unwrap();
    assert!(reopened.head().is_none());
    let _ = fs::remove_file(&path);
}

/// The byte layout of a fresh file: header only, commit hint and everything after the
/// fixed fields zero, no arena yet. After the first save the hint points at the first
/// commit record.
#[test]
fn fresh_file_byte_layout() {
    let path = scratch("fresh_layout.c3d");
    let mut c = Container::create(&path).unwrap();
    assert_eq!(c.file_len(), HEADER_SIZE as u64);
    let on_disk = fs::read(&path).unwrap();
    assert_eq!(on_disk.len(), HEADER_SIZE);
    assert_eq!(&on_disk[..MAGIC.len()], MAGIC);
    assert_eq!(
        u32::from_le_bytes(on_disk[5..9].try_into().unwrap()),
        FORMAT_VERSION
    );
    assert_eq!(
        u32::from_le_bytes(on_disk[9..13].try_into().unwrap()),
        HEADER_SIZE as u32
    );
    assert_eq!(
        u64::from_le_bytes(on_disk[13..21].try_into().unwrap()),
        ARENA_START
    );
    // Hint, commit count, header flags and the reserved region are all zero.
    assert!(on_disk[21..HEADER_SIZE].iter().all(|&b| b == 0));
    c.set_section("index/a", b"x").unwrap();
    c.save("first").unwrap();
    let saved = fs::read(&path).unwrap();
    let hint = u64::from_le_bytes(saved[21..29].try_into().unwrap());
    assert!(hint >= ARENA_START);
    assert_eq!(&saved[hint as usize..hint as usize + 8], COMMIT_MAGIC);
    let _ = fs::remove_file(&path);
}

#[test]
fn save_and_reopen_round_trip() {
    let path = scratch("round_trip.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"hello").unwrap();
    c.set_section("index/other", b"world").unwrap();
    let commit = c.save("first save").unwrap();
    assert_eq!(commit.message, "first save");
    assert_eq!(commit.seq, 1);
    assert_eq!(commit.ordinal, 1);
    assert_eq!(commit.tool, cw_c3d::container::TOOL_STAMP);

    drop(c);
    let reopened = Container::open(&path).unwrap();
    let head = reopened.head().unwrap().clone();
    assert_eq!(head.message, "first save");
    assert_eq!(
        reopened.read_section(&head, "index/main").unwrap(),
        b"hello"
    );
    assert_eq!(
        reopened.read_section(&head, "index/other").unwrap(),
        b"world"
    );
    assert!(reopened.verify_all().is_ok());

    // The section is unknown to the commit.
    assert!(matches!(
        reopened.read_section(&head, "index/missing"),
        Err(Error::NoSuchSection(_))
    ));
    let _ = fs::remove_file(&path);
}

#[test]
fn history_is_append_only_and_ordered() {
    let path = scratch("history.c3d");
    let mut c = Container::create(&path).unwrap();
    for (i, msg) in ["one", "two", "three"].iter().enumerate() {
        c.set_section("index/main", format!("v{}", i + 1).as_bytes())
            .unwrap();
        c.save(msg).unwrap();
    }
    let versions = c.versions().unwrap();
    assert_eq!(versions.len(), 3);
    assert_eq!(versions[0].message, "one");
    assert_eq!(versions[1].message, "two");
    assert_eq!(versions[2].message, "three");
    for (i, v) in versions.iter().enumerate() {
        assert_eq!(v.ordinal, i + 1);
        assert_eq!(v.seq, (i + 1) as u64);
    }
    // Older versions stay readable.
    assert_eq!(c.read_section(&versions[0], "index/main").unwrap(), b"v1");
    assert_eq!(c.read_section(&versions[2], "index/main").unwrap(), b"v3");
    assert!(matches!(
        c.commit_at(4),
        Err(Error::NoSuchVersion { ordinal: 4 })
    ));
    let _ = fs::remove_file(&path);
}

#[test]
fn restore_repoints_without_destroying() {
    let path = scratch("restore.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"original").unwrap();
    c.save("v1").unwrap();
    let v1_refs = c.head().unwrap().sections["index/main"].refs.clone();
    c.set_section("index/main", b"changed").unwrap();
    c.save("v2").unwrap();
    let len_before = c.file_len();
    let arena_before = c.bytes()[ARENA_START as usize..].to_vec();

    let restored = c.restore(1).unwrap();
    assert_eq!(restored.flags & COMMIT_FLAG_RESTORED, COMMIT_FLAG_RESTORED);
    // The restored commit starts exactly where the pre-restore file ended: restore
    // appends the commit record alone, never chunk payloads.
    assert_eq!(restored.offset, len_before);
    // The restored section points at the target's exact ordered references.
    assert_eq!(restored.sections["index/main"].refs, v1_refs);
    assert_eq!(
        c.read_section(&restored, "index/main").unwrap(),
        b"original"
    );
    // History grew; nothing was rewritten: every arena byte before the new record is
    // unchanged, and the file on disk matches the in-memory image.
    assert_eq!(c.versions().unwrap().len(), 3);
    let after = c.bytes();
    assert_eq!(
        &after[ARENA_START as usize..len_before as usize],
        &arena_before[..(len_before - ARENA_START) as usize]
    );
    assert_eq!(fs::read(&path).unwrap(), after);
    // The v2 commit still reads its own content.
    let versions = c.versions().unwrap();
    assert_eq!(
        c.read_section(&versions[1], "index/main").unwrap(),
        b"changed"
    );

    assert!(matches!(
        c.restore(9),
        Err(Error::NoSuchVersion { ordinal: 9 })
    ));
    let _ = fs::remove_file(&path);
}

/// A save that crashed between the append and the header move: the new record is fully
/// on disk but the hint still names the previous head. Open resolves the hint — the
/// orphan record is never walked — and the next save truncates it away.
#[test]
fn interrupted_publication_orphan_is_ignored_and_truncated() {
    let path = scratch("orphan.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"v1").unwrap();
    c.save("v1").unwrap();
    let rec1_off = c.head().unwrap().offset;
    c.set_section("index/main", b"v2").unwrap();
    c.save("v2").unwrap();
    // Simulate the crash: the v2 append is on disk, the header move never landed, so
    // the hint still points at v1.
    let mut bytes = fs::read(&path).unwrap();
    bytes[21..29].copy_from_slice(&rec1_off.to_le_bytes());
    fs::write(&path, &bytes).unwrap();
    drop(c);

    let reopened = Container::open(&path).unwrap();
    // The hint's chain verifies, so the orphan v2 record is ignored.
    assert_eq!(reopened.versions().unwrap().len(), 1);
    assert_eq!(reopened.head().unwrap().offset, rec1_off);

    // The next save truncates the orphan and appends a fresh commit.
    let mut reopened = reopened;
    reopened.set_section("index/main", b"v3").unwrap();
    reopened.save("v3").unwrap();
    assert_eq!(reopened.versions().unwrap().len(), 2);
    let head = reopened.head().unwrap().clone();
    assert_eq!(reopened.read_section(&head, "index/main").unwrap(), b"v3");
    let disk = fs::read(&path).unwrap();
    assert_eq!(disk.len(), reopened.file_len() as usize);
    assert_eq!(
        u64::from_le_bytes(disk[21..29].try_into().unwrap()),
        head.offset
    );
    let _ = fs::remove_file(&path);
}

#[test]
fn compact_keeps_only_the_target() {
    let path = scratch("compact.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"v1").unwrap();
    c.save("v1").unwrap();
    c.set_section("index/main", b"v2").unwrap();
    c.save("v2").unwrap();
    c.set_section("index/main", b"v3").unwrap();
    c.save("v3").unwrap();
    let len_before = c.file_len();

    let compacted = c.compact(2).unwrap();
    assert_eq!(
        compacted.flags & COMMIT_FLAG_COMPACTED,
        COMMIT_FLAG_COMPACTED
    );
    assert_eq!(compacted.ordinal, 1);
    assert_eq!(compacted.seq, 1);
    assert_eq!(c.file_len(), compacted.end); // the file is exactly header + commit
    assert!(c.file_len() < len_before);
    let versions = c.versions().unwrap();
    assert_eq!(versions.len(), 1);
    assert_eq!(c.read_section(&compacted, "index/main").unwrap(), b"v2");
    // The file on disk matches the in-memory image.
    assert_eq!(fs::read(&path).unwrap(), c.bytes());
    let _ = fs::remove_file(&path);
}

/// A compaction whose target holds a corrupted chunk fails before anything is written:
/// the original file is untouched and no temporary file survives.
#[test]
fn compaction_failure_leaves_the_original_intact() {
    let path = scratch("compact_fail.c3d");
    let mut c = Container::create(&path).unwrap();
    // A stored chunk (below the 64-byte threshold): its arena bytes are the content
    // itself, so one flipped byte must fail the content hash deterministically.
    c.set_section("index/main", b"small content").unwrap();
    c.save("v1").unwrap();
    let mut bytes = fs::read(&path).unwrap();
    let chunk_off = c.head().unwrap().sections["index/main"].refs[0].offset as usize;
    bytes[chunk_off] ^= 0xFF;
    fs::write(&path, &bytes).unwrap();
    let corrupted = bytes;
    drop(c);

    // Open succeeds (the commit record is intact; chunk contents are verified lazily)...
    let mut c = Container::open(&path).unwrap();
    // ...but compaction verifies every chunk it keeps and fails before writing.
    assert!(matches!(c.compact(1), Err(Error::BadHash(_))));
    // The original is untouched: same bytes, same head, one version, no stray temp.
    assert_eq!(fs::read(&path).unwrap(), corrupted);
    assert_eq!(c.head().unwrap().offset, c.commit_at(1).unwrap().offset);
    assert_eq!(c.versions().unwrap().len(), 1);
    let leftovers = fs::read_dir(scratch_dir())
        .unwrap()
        .filter_map(Result::ok)
        .map(|e| e.file_name())
        .filter(|n| n.to_string_lossy().starts_with("compact_fail"))
        .count();
    assert_eq!(leftovers, 1); // only the original file
    let _ = fs::remove_file(&path);
}

#[test]
fn identical_content_dedups_to_one_chunk() {
    let path = scratch("dedup.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/a", b"same content").unwrap();
    c.set_section("index/b", b"same content").unwrap();
    let commit = c.save("dedup").unwrap();
    let a = &commit.sections["index/a"].refs[0];
    let b = &commit.sections["index/b"].refs[0];
    assert_eq!(a.hash, b.hash);
    assert_eq!(a.offset, b.offset);
    // An unchanged section added again writes no new chunk bytes.
    let len_after = c.file_len();
    c.save("again").unwrap();
    assert!(c.file_len() > len_after); // the commit record grew
    drop(c);
    let reopened = Container::open(&path).unwrap();
    let head = reopened.head().unwrap().clone();
    let again = &head.sections["index/a"].refs[0];
    assert_eq!(again.offset, a.offset);
    let _ = fs::remove_file(&path);
}

#[test]
fn stored_threshold_at_64_bytes() {
    let path = scratch("stored.c3d");
    let mut c = Container::create(&path).unwrap();
    let small = vec![7u8; 63];
    let large: Vec<u8> = (0..64u32).map(|i| (i % 251) as u8).collect();
    c.set_section("index/small", &small).unwrap();
    c.set_section("index/large", &large).unwrap();
    let commit = c.save("threshold").unwrap();
    let small_ref = &commit.sections["index/small"].refs[0];
    assert_eq!(small_ref.flags & FLAG_STORED, FLAG_STORED);
    assert_eq!(small_ref.comp_len, 63);
    assert_eq!(small_ref.uncomp_len, 63);
    let large_ref = &commit.sections["index/large"].refs[0];
    assert_eq!(large_ref.flags, 0);
    assert_eq!(
        c.read_section(&commit, "index/small").unwrap(),
        small,
        "stored chunk"
    );
    assert_eq!(
        c.read_section(&commit, "index/large").unwrap(),
        large,
        "compressed chunk"
    );
    let _ = fs::remove_file(&path);
}

#[test]
fn blob_and_record_sections_split_by_size() {
    let path = scratch("split.c3d");
    let mut c = Container::create(&path).unwrap();
    let blob: Vec<u8> = (0..(BLOB_SUBCHUNK as u32 + 100))
        .map(|i| (i % 251) as u8)
        .collect();
    c.set_section("blob/body", &blob).unwrap();
    c.reference_blob("blob/body").unwrap();
    let records: Vec<u8> = (0..(RECORD_GROUP as u32 * 2 + 5))
        .map(|i| (i % 251) as u8)
        .collect();
    c.set_section("segment/2/records", &records).unwrap();
    let commit = c.save("split").unwrap();
    assert_eq!(commit.sections["blob/body"].refs.len(), 2);
    assert_eq!(commit.sections["segment/2/records"].refs.len(), 3);
    // The first blob piece is a full sub-chunk; the tail is the remainder.
    assert_eq!(
        commit.sections["blob/body"].refs[0].uncomp_len,
        BLOB_SUBCHUNK as u64
    );
    assert_eq!(commit.sections["blob/body"].refs[1].uncomp_len, 100u64);
    assert_eq!(c.read_section(&commit, "blob/body").unwrap(), blob);
    assert_eq!(
        c.read_section(&commit, "segment/2/records").unwrap(),
        records
    );
    let _ = fs::remove_file(&path);
}

#[test]
fn empty_section_has_no_chunks() {
    let path = scratch("empty_section.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"").unwrap();
    let commit = c.save("empty").unwrap();
    assert!(commit.sections["index/main"].refs.is_empty());
    assert!(c.read_section(&commit, "index/main").unwrap().is_empty());
    let _ = fs::remove_file(&path);
}

#[test]
fn remove_section_drops_it_from_the_next_commit() {
    let path = scratch("remove.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/a", b"keep").unwrap();
    c.set_section("index/b", b"drop").unwrap();
    c.save("both").unwrap();
    c.remove_section("index/b");
    let commit = c.save("a only").unwrap();
    assert_eq!(commit.sections.len(), 1);
    assert!(commit.sections.contains_key("index/a"));
    // The removed section is still readable in the older commit.
    let older = c.commit_at(1).unwrap();
    assert_eq!(c.read_section(&older, "index/b").unwrap(), b"drop");
    let _ = fs::remove_file(&path);
}

#[test]
fn blob_references_are_enforced() {
    let path = scratch("blob_refs.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("blob/body", b"data").unwrap();
    assert!(matches!(
        c.save("orphan"),
        Err(Error::UnreferencedBlob(id)) if id == "blob/body"
    ));
    // A reference to a non-blob id is rejected.
    assert!(matches!(
        c.reference_blob("index/main"),
        Err(Error::BadName(_))
    ));
    // A reference to a section that is not staged is rejected at save. (Reference the real
    // blob too, so the unreferenced-blob check passes and the dangling check is what fires.)
    c.reference_blob("blob/body").unwrap();
    c.reference_blob("blob/missing").unwrap();
    assert!(matches!(c.save("dangling"), Err(Error::BadName(_))));
    // Dropping the dangling reference lets the save through.
    c.remove_section("blob/missing");
    assert!(c.save("ok").is_ok());
    let _ = fs::remove_file(&path);
}

#[test]
fn torn_tail_is_truncated_on_the_next_save() {
    let path = scratch("torn.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"v1").unwrap();
    c.save("v1").unwrap();
    // Simulate a crash mid-save: garbage appended past the verified head.
    let mut bytes = fs::read(&path).unwrap();
    bytes.extend_from_slice(b"\xDE\xAD\xBE\xEF garbage tail");
    fs::write(&path, &bytes).unwrap();

    // Open ignores the torn tail: the hint still points at the verified head.
    drop(c);
    let reopened = Container::open(&path).unwrap();
    assert_eq!(reopened.versions().unwrap().len(), 1);
    assert_eq!(reopened.file_len(), bytes.len() as u64);

    // The next save truncates the tail and extends the history.
    let mut reopened = reopened;
    reopened.set_section("index/main", b"v2").unwrap();
    reopened.save("v2").unwrap();
    reopened.save("v3").unwrap();
    assert_eq!(reopened.versions().unwrap().len(), 3);
    // On disk the garbage is gone.
    let disk = fs::read(&path).unwrap();
    assert!(!disk.windows(4).any(|w| w == b"\xDE\xAD\xBE\xEF"));
    let _ = fs::remove_file(&path);
}

#[test]
fn corrupt_commit_record_is_rejected_at_open() {
    let path = scratch("corrupt.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"v1").unwrap();
    c.save("v1").unwrap();
    let mut bytes = c.bytes().to_vec();
    // Flip a bit inside the commit record's tool stamp.
    let head_off = c.head().unwrap().offset as usize;
    bytes[head_off + 24 + 1] ^= 0x01;
    fs::write(&path, &bytes).unwrap();
    drop(c);
    assert!(matches!(
        Container::open(&path),
        Err(Error::BadHash("commit record"))
    ));
    let _ = fs::remove_file(&path);
}

#[test]
fn mmap_read_path() {
    use memmap2::Mmap;
    let path = scratch("mmap.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"mapped").unwrap();
    c.set_section("index/other", b"content").unwrap();
    c.save("mmap").unwrap();
    drop(c);

    let file = fs::File::open(&path).unwrap();
    let mmap = unsafe { Mmap::map(&file).unwrap() };
    let view = FileView::parse(&mmap).unwrap();
    let commit = view.latest().unwrap();
    assert_eq!(commit.ordinal, 1);
    assert_eq!(view.read_section(&commit, "index/main").unwrap(), b"mapped");
    assert_eq!(
        view.read_section(&commit, "index/other").unwrap(),
        b"content"
    );
    assert_eq!(view.versions().unwrap().len(), 1);
    let _ = fs::remove_file(&path);
}

#[test]
fn file_view_rejects_broken_files() {
    assert!(FileView::parse(b"not a c3d file at all").is_err());
    assert!(FileView::parse(&[]).is_err());
    // A valid header with no commits.
    let mut data = vec![0u8; 256];
    cw_c3d::layout::encode_header(
        &cw_c3d::layout::Header {
            format_version: 1,
            header_size: 256,
            arena_start: 256,
            latest_commit: 0,
            commit_count: 0,
            flags: 0,
        },
        data.first_chunk_mut().unwrap(),
    );
    let view = FileView::parse(&data).unwrap();
    assert!(matches!(view.latest(), Err(Error::BadHeader(_))));
    assert!(matches!(view.versions(), Err(Error::BadHeader(_))));
}

#[test]
fn verify_all_catches_corrupted_chunks() {
    let path = scratch("verify.c3d");
    let mut c = Container::create(&path).unwrap();
    // A stored chunk (below the 64-byte threshold): its arena bytes are the content itself,
    // so a flipped byte must surface as a content hash mismatch.
    let small: Vec<u8> = (0..40u32).map(|i| (i % 251) as u8).collect();
    c.set_section("index/main", &small).unwrap();
    c.save("v1").unwrap();
    assert!(c.verify_all().is_ok());
    let mut bytes = c.bytes().to_vec();
    let chunk_off = c.head().unwrap().sections["index/main"].refs[0].offset as usize;
    bytes[chunk_off] ^= 0xFF;
    fs::write(&path, &bytes).unwrap();
    drop(c);
    let reopened = Container::open(&path).unwrap();
    assert!(matches!(reopened.verify_all(), Err(Error::BadHash(_))));
    drop(reopened);

    // A compressed chunk: a flipped byte may break the frame (decode error) or slip through
    // it (hash mismatch); either way the corruption must be caught. On a fresh file:
    // creation never replaces an existing one.
    fs::remove_file(&path).unwrap();
    let mut c2 = Container::create(&path).unwrap();
    let big: Vec<u8> = (0..4096u32).map(|i| (i % 251) as u8).collect();
    c2.set_section("index/big", &big).unwrap();
    c2.save("v2").unwrap();
    let mut bytes = c2.bytes().to_vec();
    let chunk_off = c2.head().unwrap().sections["index/big"].refs[0].offset as usize;
    bytes[chunk_off] ^= 0xFF;
    fs::write(&path, &bytes).unwrap();
    drop(c2);
    let reopened = Container::open(&path).unwrap();
    assert!(reopened.verify_all().is_err());
    let _ = fs::remove_file(&path);
}

#[test]
fn section_id_bounds() {
    let path = scratch("ids.c3d");
    let mut c = Container::create(&path).unwrap();
    assert!(matches!(
        c.set_section("", b"x"),
        Err(Error::BadName("section id length"))
    ));
    let long = "i".repeat(513);
    assert!(matches!(c.set_section(&long, b"x"), Err(Error::BadName(_))));
    let ok = "i".repeat(512);
    assert!(c.set_section(&ok, b"x").is_ok());
    let _ = fs::remove_file(&path);
}

#[test]
fn save_message_bound() {
    let path = scratch("msg.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"x").unwrap();
    let long = "m".repeat(cw_c3d::MAX_MESSAGE_LEN + 1);
    assert!(c.save(&long).is_err());
    let exact = "m".repeat(cw_c3d::MAX_MESSAGE_LEN);
    assert!(c.save(&exact).is_ok());
    let _ = fs::remove_file(&path);
}

#[test]
fn staged_sections_survive_without_changes() {
    // A save commits the full staged state: untouched head sections come along.
    let path = scratch("staged.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/a", b"a").unwrap();
    c.save("a").unwrap();
    drop(c);
    let mut c2 = Container::open(&path).unwrap();
    c2.set_section("index/b", b"b").unwrap();
    let commit = c2.save("a+b").unwrap();
    assert_eq!(commit.sections.len(), 2);
    assert_eq!(c2.read_section(&commit, "index/a").unwrap(), b"a");
    assert_eq!(c2.read_section(&commit, "index/b").unwrap(), b"b");
    let _ = fs::remove_file(&path);
}
