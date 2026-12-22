//! Hostile-input tests: every truncation and every bit flip of a valid file must produce a
//! clean error (or a clean accept), never a panic, plus proptest fuzzing of the read paths and
//! a randomised save/read round trip.

use std::fs;
use std::path::PathBuf;

use cw_c3d::{
    COMMIT_MAGIC, Container, Error, FLAG_STORED, FileView, MAX_CHUNK_DECOMP, MAX_MESSAGE_LEN,
    inflate_bound,
};
use proptest::prelude::*;

/// Scratch directory under the maintainer's sanctioned scratch area (never `/tmp`).
fn scratch_dir() -> PathBuf {
    let home = std::env::var("HOME").unwrap_or_default();
    let dir = PathBuf::from(home).join("tmp/caddywompus-test/cw-c3d-hostile");
    let _ = fs::create_dir_all(&dir);
    dir
}

/// Unique scratch path: tests in this binary run in parallel and several of them call the
/// same fixture builder, so a shared name would race (one test deleting the file another
/// test is writing).
fn scratch(name: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static SEQ: AtomicU64 = AtomicU64::new(0);
    let n = SEQ.fetch_add(1, Ordering::Relaxed);
    let path = scratch_dir().join(format!("{}-{n}.{name}", std::process::id()));
    let _ = fs::remove_file(&path);
    path
}

fn valid_file() -> Vec<u8> {
    let path = scratch("valid.c3d");
    let mut c = Container::create(&path).unwrap();
    c.set_section("index/main", b"a chunk of content worth hashing")
        .unwrap();
    c.set_section("blob/body", b"blob bytes").unwrap();
    c.reference_blob("blob/body").unwrap();
    c.save("valid").unwrap();
    let bytes = c.bytes().to_vec();
    let _ = fs::remove_file(&path);
    bytes
}

/// Every truncation of a valid file must be rejected: the header hint always points at a
/// commit that no longer fits.
#[test]
fn every_truncation_is_rejected() {
    let bytes = valid_file();
    for len in 0..bytes.len() {
        let path = scratch("truncated.c3d");
        fs::write(&path, &bytes[..len]).unwrap();
        let result = Container::open(&path);
        assert!(
            result.is_err(),
            "truncation to {len} bytes parsed: {result:?}"
        );
        let _ = fs::remove_file(&path);
    }
}

/// Every single-bit flip must be handled without panicking, by both read paths: the pure
/// view exercises the header, the commit chain and every section/chunk read the decoded
/// metadata points at; the file path the full open. A clean error or a clean accept, never
/// a panic.
#[test]
fn every_bit_flip_is_handled() {
    let bytes = valid_file();
    for pos in 0..bytes.len() {
        for bit in 0..8 {
            let mut flipped = bytes.clone();
            flipped[pos] ^= 1 << bit;
            // The pure read path never panics on any image: parse the header, resolve the
            // head, then read every section the decoded metadata points at (chunk decode
            // and hash verification included).
            if let Ok(view) = FileView::parse(&flipped)
                && let Ok(commit) = view.latest()
            {
                for id in commit.sections.keys() {
                    let _ = view.read_section(&commit, id);
                }
            }
            // The file path is checked on a sample of positions.
            if pos.is_multiple_of(97) {
                let path = scratch("bitflip.c3d");
                fs::write(&path, &flipped).unwrap();
                let _ = Container::open(&path);
                let _ = fs::remove_file(&path);
            }
        }
    }
}

/// A file whose header is valid but whose commit hint points anywhere: parse must stay in
/// bounds whatever the hint says.
#[test]
fn arbitrary_commit_hints_stay_in_bounds() {
    let base = valid_file();
    for hint in [0u64, 1, 255, 256, 257, 1 << 20, u64::MAX / 2, u64::MAX] {
        let mut data = base.clone();
        data[21..29].copy_from_slice(&hint.to_le_bytes());
        let result = FileView::parse(&data).and_then(|v| v.latest());
        let _ = result;
    }
}

proptest! {
    /// The read path must never panic on arbitrary bytes.
    #[test]
    fn file_view_never_panics(bytes in prop::collection::vec(any::<u8>(), 0..8192)) {
        let _ = FileView::parse(&bytes);
    }

    /// Opening a file of arbitrary bytes must never panic.
    #[test]
    fn open_never_panics(bytes in prop::collection::vec(any::<u8>(), 0..8192)) {
        let path = scratch("fuzz.c3d");
        fs::write(&path, &bytes).unwrap();
        let _ = Container::open(&path);
        let _ = fs::remove_file(&path);
    }
}

// Random sections must survive the save/read round trip unchanged, including blob and
// record-group ids (which exercise the chunking rules) and the 64-byte stored threshold.
proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]
    #[test]
    fn sections_round_trip(
        sections in prop::collection::vec(
            (
                prop::sample::select(vec![
                    "index/a".to_string(),
                    "index/b".to_string(),
                    "segment/2/records".to_string(),
                    "blob/body".to_string(),
                ]),
                prop::collection::vec(any::<u8>(), 0..600),
            ),
            0..4
        )
    ) {
        let path = scratch("round_trip.c3d");
        let mut c = Container::create(&path).unwrap();
        let mut want = Vec::new();
        for (id, data) in &sections {
            if c.set_section(id, data).is_err() {
                continue; // duplicate id: the second set replaces the first
            }
            if id.starts_with("blob/") {
                c.reference_blob(id).unwrap();
            }
            want.push((id.clone(), data.clone()));
        }
        // Duplicate ids: keep only the last staged content per id.
        let mut deduped: Vec<(String, Vec<u8>)> = Vec::new();
        for (id, data) in want {
            match deduped.iter_mut().find(|(seen, _)| *seen == id) {
                Some(slot) => slot.1 = data,
                None => deduped.push((id, data)),
            }
        }
        // Every generated state is valid (ids pass the id rules, sizes are tiny), so the
        // save must succeed: discarding an unexpected save error would hide a real failure.
        let saved = c.save("round trip");
        prop_assert!(
            saved.is_ok(),
            "save failed on a valid generated state: {:?}",
            saved.err()
        );
        let commit = saved.unwrap();
        drop(c);
        let reopened = Container::open(&path).unwrap();
        let head = reopened.head().unwrap().clone();
        for (id, data) in &deduped {
            prop_assert_eq!(reopened.read_section(&head, id).unwrap(), data.clone());
        }
        prop_assert_eq!(commit.sections.len(), deduped.len());
        let _ = fs::remove_file(&path);
    }

    /// Chunk codec round trip across sizes around the stored threshold.
    #[test]
    fn chunk_round_trip(data in prop::collection::vec(any::<u8>(), 0..300)) {
        let (comp, flags) = cw_c3d::chunk::compress_chunk(&data).unwrap();
        if data.len() < cw_c3d::STORED_MAX {
            prop_assert_eq!(flags, cw_c3d::FLAG_STORED);
            prop_assert!(comp == data);
        } else {
            prop_assert_eq!(flags, 0);
        }
        let hash = *blake3::hash(&data).as_bytes();
        let out = cw_c3d::chunk::decompress_chunk(&comp, data.len() as u64, flags, &hash).unwrap();
        prop_assert_eq!(out, data);
    }
}

/// The offsets of every record field the reader validates, computed from the valid image
/// rather than hard-coded (the tool stamp carries the crate version).
struct RecordOffsets {
    rec: usize,
    msg_len_at: usize,
    flags_at: usize,
    section_count_at: usize,
    /// One offset per section, in decode order, of that section's chunk-count field.
    ref_count_ats: Vec<usize>,
    blob_ref_count_at: usize,
}

fn record_field_offsets(bytes: &[u8]) -> RecordOffsets {
    let rec = bytes
        .windows(COMMIT_MAGIC.len())
        .position(|w| w == COMMIT_MAGIC)
        .expect("the valid image holds a commit record");
    // magic(8) parent(8) seq(8) wall(8) tool_len(1) tool msg_len(4) msg flags(4) counts...
    let tool_len = usize::from(bytes[rec + 32]);
    let msg_len_at = rec + 33 + tool_len;
    let msg_len =
        u32::from_le_bytes(bytes[msg_len_at..msg_len_at + 4].try_into().unwrap()) as usize;
    let flags_at = msg_len_at + 4 + msg_len;
    let section_count_at = flags_at + 4;
    let section_count = u32::from_le_bytes(
        bytes[section_count_at..section_count_at + 4]
            .try_into()
            .unwrap(),
    );
    let mut pos = section_count_at + 4;
    let mut ref_count_ats = Vec::new();
    for _ in 0..section_count {
        // Per section: id_len(2) id ref_count(4) refs of 57 bytes each.
        let id_len = u16::from_le_bytes(bytes[pos..pos + 2].try_into().unwrap()) as usize;
        pos += 2 + id_len;
        ref_count_ats.push(pos);
        let refs = u32::from_le_bytes(bytes[pos..pos + 4].try_into().unwrap());
        pos += 4 + 57 * refs as usize;
    }
    RecordOffsets {
        rec,
        msg_len_at,
        flags_at,
        section_count_at,
        ref_count_ats,
        blob_ref_count_at: pos,
    }
}

/// A targeted-mutation case: name, patched image, and the check the reader must pass.
type MutationCase = (&'static str, Vec<u8>, fn(&Error) -> bool);

/// Structurally valid metadata with one targeted field patched to an invalid value: each
/// mutation lands on a field the reader validates, so the deep checks run on every case
/// (uniform random bytes almost always fail at the header and never reach them).
#[test]
fn targeted_field_mutations_reach_validation() {
    let base = valid_file();
    let f = record_field_offsets(&base);
    // Positive control: the untouched image resolves and reads back both sections.
    {
        let view = FileView::parse(&base).unwrap();
        let commit = view.latest().unwrap();
        assert_eq!(commit.sections.len(), 2);
        assert_eq!(
            view.read_section(&commit, "index/main").unwrap(),
            b"a chunk of content worth hashing"
        );
        assert_eq!(
            view.read_section(&commit, "blob/body").unwrap(),
            b"blob bytes"
        );
    }
    // Header fields: each is checked by parse before the hint is resolved.
    let cases: Vec<MutationCase> = vec![
        (
            "magic",
            {
                let mut d = base.clone();
                d[0] ^= 0xFF;
                d
            },
            |e| matches!(e, Error::InvalidMagic),
        ),
        (
            "format version",
            {
                let mut d = base.clone();
                d[5..9].copy_from_slice(&2u32.to_le_bytes());
                d
            },
            |e| matches!(e, Error::UnsupportedVersion { found: 2 }),
        ),
        (
            "arena start",
            {
                let mut d = base.clone();
                d[13..21].copy_from_slice(&0u64.to_le_bytes());
                d
            },
            |e| matches!(e, Error::BadHeader("arena start")),
        ),
        (
            "header flags",
            {
                let mut d = base.clone();
                d[33..37].copy_from_slice(&1u32.to_le_bytes());
                d
            },
            |e| matches!(e, Error::BadFlags { what: "header", .. }),
        ),
        // Commit record fields: the reader checks each before the trailing hash.
        (
            "record magic",
            {
                let mut d = base.clone();
                d[f.rec + 1] ^= 0xFF;
                d
            },
            |e| matches!(e, Error::Corrupt("commit record magic")),
        ),
        (
            "save counter",
            {
                let mut d = base.clone();
                d[f.rec + 16..f.rec + 24].copy_from_slice(&0u64.to_le_bytes());
                d
            },
            |e| matches!(e, Error::Corrupt("commit save counter is zero")),
        ),
        (
            "commit flags",
            {
                let mut d = base.clone();
                d[f.flags_at..f.flags_at + 4].copy_from_slice(&(1u32 << 16).to_le_bytes());
                d
            },
            |e| {
                matches!(
                    e,
                    Error::BadFlags {
                        what: "commit",
                        flags: 65_536
                    }
                )
            },
        ),
        (
            "message length",
            {
                let mut d = base.clone();
                d[f.msg_len_at..f.msg_len_at + 4]
                    .copy_from_slice(&(MAX_MESSAGE_LEN as u32 + 1).to_le_bytes());
                d
            },
            |e| {
                matches!(
                    e,
                    Error::TooMany {
                        what: "save message",
                        ..
                    }
                )
            },
        ),
        (
            "section count past the absolute bound",
            {
                let mut d = base.clone();
                d[f.section_count_at..f.section_count_at + 4]
                    .copy_from_slice(&(1u32 << 16).to_le_bytes()); // MAX_SECTIONS + 1
                d
            },
            |e| {
                matches!(
                    e,
                    Error::TooMany {
                        what: "sections",
                        ..
                    }
                )
            },
        ),
        (
            "chunk count past the absolute bound",
            {
                let mut d = base.clone();
                let at = f.ref_count_ats[0];
                d[at..at + 4].copy_from_slice(&((1u32 << 20) + 1).to_le_bytes()); // +1 past MAX_REFS_PER_SECTION
                d
            },
            |e| {
                matches!(
                    e,
                    Error::TooMany {
                        what: "chunk references",
                        ..
                    }
                )
            },
        ),
        (
            "blob reference count past the absolute bound",
            {
                let mut d = base.clone();
                d[f.blob_ref_count_at..f.blob_ref_count_at + 4]
                    .copy_from_slice(&((1u32 << 16) + 1).to_le_bytes()); // +1 past MAX_BLOB_REFS
                d
            },
            |e| {
                matches!(
                    e,
                    Error::TooMany {
                        what: "blob references",
                        ..
                    }
                )
            },
        ),
        (
            "parent past the file (hash repaired: the chain walk sees the impossible parent)",
            {
                let mut d = base.clone();
                d[f.rec + 8..f.rec + 16].copy_from_slice(&u64::MAX.to_le_bytes());
                // Repair the trailing hash so the record parses on its own; the chain
                // walk is then the first check to meet the impossible parent offset.
                let mut pos = f.blob_ref_count_at;
                let blob_refs = u32::from_le_bytes(d[pos..pos + 4].try_into().unwrap()) as usize;
                pos += 4;
                for _ in 0..blob_refs {
                    let id_len = u16::from_le_bytes(d[pos..pos + 2].try_into().unwrap()) as usize;
                    pos += 2 + id_len;
                }
                let digest = *blake3::hash(&d[f.rec..pos]).as_bytes();
                d[pos..pos + 32].copy_from_slice(&digest);
                d
            },
            |e| {
                matches!(
                    e,
                    Error::OffsetOutOfRange {
                        what: "commit record",
                        ..
                    }
                )
            },
        ),
    ];
    for (name, data, check) in cases {
        let result = FileView::parse(&data).and_then(|v| v.latest());
        match result {
            Err(e) => assert!(check(&e), "{name}: unexpected error {e:?}"),
            Ok(_) => panic!("{name}: the mutation was accepted"),
        }
    }
    // Counts past what the remaining record bytes can hold: the room check fires before
    // any vector is reserved.
    let room_cases: Vec<(&str, Vec<u8>, &'static str)> = vec![
        (
            "section count past the room",
            {
                let mut d = base.clone();
                d[f.section_count_at..f.section_count_at + 4]
                    .copy_from_slice(&1000u32.to_le_bytes());
                d
            },
            "sections",
        ),
        (
            "chunk count past the room",
            {
                let mut d = base.clone();
                let at = f.ref_count_ats[0];
                d[at..at + 4].copy_from_slice(&100_000u32.to_le_bytes());
                d
            },
            "chunk references",
        ),
        (
            "blob reference count past the room",
            {
                let mut d = base.clone();
                d[f.blob_ref_count_at..f.blob_ref_count_at + 4]
                    .copy_from_slice(&1000u32.to_le_bytes());
                d
            },
            "blob references",
        ),
    ];
    for (name, data, what) in room_cases {
        match FileView::parse(&data).and_then(|v| v.latest()) {
            Err(Error::TooMany {
                what: found_what, ..
            }) => assert_eq!(found_what, what, "{name}"),
            other => panic!("{name}: expected TooMany({what}), got {other:?}"),
        }
    }
    // A torn but in-range hint recovers by scanning the arena: the record is still found
    // and the sections still read back. An out-of-range hint is rejected at parse instead.
    for hint in [0u64, f.rec as u64 + 8] {
        let mut d = base.clone();
        d[21..29].copy_from_slice(&hint.to_le_bytes());
        let view = FileView::parse(&d).expect("the header stays valid");
        let commit = view.latest().expect("the arena scan recovers the head");
        assert_eq!(commit.offset, f.rec as u64);
        assert_eq!(
            view.read_section(&commit, "index/main").unwrap(),
            b"a chunk of content worth hashing"
        );
    }
    let mut d = base.clone();
    d[21..29].copy_from_slice(&u64::MAX.to_le_bytes());
    assert!(matches!(
        FileView::parse(&d),
        Err(Error::OffsetOutOfRange {
            what: "latest-commit offset",
            ..
        })
    ));
}

/// The decompression bounds fire in order: the absolute per-chunk cap, the expansion bound
/// of the compressed bytes, the declared-length decode cap, the length check, the content
/// hash.
#[test]
fn decompression_bounds_fire_in_order() {
    // Past the absolute cap: rejected before anything is decoded.
    assert!(matches!(
        cw_c3d::chunk::decompress_chunk(b"x", MAX_CHUNK_DECOMP + 1, 0, &[0; 32]),
        Err(Error::TooMany {
            what: "chunk content",
            ..
        })
    ));
    // Past the provable expansion bound: rejected before decoding starts.
    let junk = vec![0u8; 10];
    assert!(matches!(
        cw_c3d::chunk::decompress_chunk(&junk, inflate_bound(junk.len()) as u64 + 1, 0, &[0; 32]),
        Err(Error::Corrupt(
            "declared size exceeds the decompression bound"
        ))
    ));
    // A frame whose real content is larger than declared fails the declared-length cap
    // instead of allocating past it.
    let data = vec![7u8; 4096];
    let (comp, flags) = cw_c3d::chunk::compress_chunk(&data).unwrap();
    assert_eq!(flags, 0);
    assert!(comp.len() < data.len());
    let hash = *blake3::hash(&data).as_bytes();
    assert!(matches!(
        cw_c3d::chunk::decompress_chunk(&comp, 2048, flags, &hash),
        Err(Error::Corrupt("zstd chunk"))
    ));
    // A stored chunk whose lengths disagree, and a wrong content hash.
    assert!(matches!(
        cw_c3d::chunk::decompress_chunk(b"abc", 4, FLAG_STORED, &[0; 32]),
        Err(Error::SizeMismatch { .. })
    ));
    assert!(matches!(
        cw_c3d::chunk::decompress_chunk(&comp, data.len() as u64, flags, &[0xAA; 32]),
        Err(Error::BadHash("chunk content"))
    ));
}
