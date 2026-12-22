//! Golden-byte and strictness tests for the record codecs: header, chunk references and
//! commit records, plus the commit-chain walk.

use cw_c3d::layout::{self, ChunkRef, Commit, Header, Section};
use cw_c3d::{
    ARENA_START, COMMIT_FLAG_RESTORED, COMMIT_MAGIC, Error, FLAG_STORED, HEADER_SIZE,
    MAX_BLOB_REFS, MAX_COMMIT_DEPTH, MAX_REFS_PER_SECTION, MAX_SECTIONS, inflate_bound,
};

fn header() -> Header {
    Header {
        format_version: 1,
        header_size: HEADER_SIZE as u32,
        arena_start: ARENA_START,
        latest_commit: 0,
        commit_count: 0,
        flags: 0,
    }
}

fn chunk_ref(hash: u8, offset: u64, comp_len: u64, uncomp_len: u64, flags: u8) -> ChunkRef {
    ChunkRef {
        hash: [hash; 32],
        offset,
        comp_len,
        uncomp_len,
        flags,
    }
}

fn commit(sections: Vec<(&str, Vec<ChunkRef>)>, blob_refs: Vec<&str>, flags: u32) -> Commit {
    Commit {
        ordinal: 0,
        offset: 0,
        end: 0,
        hash: [0; 32],
        parent: 0,
        seq: 1,
        wall_ms: 1_700_000_000_000,
        tool: "cw-c3d/test".to_string(),
        message: "golden".to_string(),
        flags,
        sections: sections
            .into_iter()
            .map(|(id, refs)| (id.to_string(), Section { refs }))
            .collect(),
        blob_refs: blob_refs.into_iter().map(String::from).collect(),
    }
}

/// A file image: header, then `parts` appended at [`ARENA_START`], with the offsets given.
fn image(parts: &[&[u8]]) -> Vec<u8> {
    let mut data = vec![0u8; HEADER_SIZE];
    layout::encode_header(&header(), data.first_chunk_mut().unwrap());
    for p in parts {
        data.extend_from_slice(p);
    }
    data
}

#[test]
fn header_round_trip() {
    // The hint must point inside the image, so the file needs some arena bytes.
    let mut data = vec![0u8; HEADER_SIZE + 1024];
    let h = Header {
        latest_commit: 300,
        commit_count: 7,
        ..header()
    };
    layout::encode_header(&h, data.first_chunk_mut().unwrap());
    assert_eq!(layout::parse_header(&data).unwrap(), h);
    // Reserved region is zero.
    assert!(data[37..].iter().all(|&b| b == 0));
}

#[test]
fn header_strictness() {
    let mut data = image(&[]);
    // Bad magic.
    data[0] = b'X';
    assert!(matches!(
        layout::parse_header(&data),
        Err(Error::InvalidMagic)
    ));
    // Wrong version.
    data[0] = b'C';
    data[5..9].copy_from_slice(&2u32.to_le_bytes());
    assert!(matches!(
        layout::parse_header(&data),
        Err(Error::UnsupportedVersion { found: 2 })
    ));
    // Wrong header size.
    data[5..9].copy_from_slice(&1u32.to_le_bytes());
    data[9..13].copy_from_slice(&255u32.to_le_bytes());
    assert!(matches!(
        layout::parse_header(&data),
        Err(Error::BadHeader(_))
    ));
    // Wrong arena start.
    data[9..13].copy_from_slice(&(HEADER_SIZE as u32).to_le_bytes());
    data[13..21].copy_from_slice(&0u64.to_le_bytes());
    assert!(matches!(
        layout::parse_header(&data),
        Err(Error::BadHeader(_))
    ));
    // Header flags.
    data[13..21].copy_from_slice(&ARENA_START.to_le_bytes());
    data[33..37].copy_from_slice(&1u32.to_le_bytes());
    assert!(matches!(
        layout::parse_header(&data),
        Err(Error::BadFlags {
            what: "header",
            flags: 1
        })
    ));
    // Truncated header.
    assert!(matches!(
        layout::parse_header(&data[..100]),
        Err(Error::Truncated("header"))
    ));
    // Hint past the end of the image.
    data[33..37].copy_from_slice(&0u32.to_le_bytes());
    data[21..29].copy_from_slice(&((HEADER_SIZE as u64) + 1).to_le_bytes());
    assert!(matches!(
        layout::parse_header(&data),
        Err(Error::OffsetOutOfRange { .. })
    ));
    // Hint inside the reserved header region.
    data[21..29].copy_from_slice(&100u64.to_le_bytes());
    assert!(matches!(
        layout::parse_header(&data),
        Err(Error::BadHeader(_))
    ));
}

#[test]
fn commit_round_trip() {
    let refs = vec![
        chunk_ref(0xAA, ARENA_START, 100, 4096, 0),
        chunk_ref(0xBB, ARENA_START + 100, 50, 50, FLAG_STORED),
    ];
    let c = commit(
        vec![("index/main", refs.clone()), ("blob/body", vec![])],
        vec!["blob/body"],
        0,
    );
    let (record, digest) = layout::encode_commit(&c).unwrap();
    let data = image(&[&record]);
    let (parsed, end) = layout::parse_commit(&data, ARENA_START).unwrap();
    assert_eq!(end as usize, HEADER_SIZE + record.len());
    assert_eq!(parsed.parent, 0);
    assert_eq!(parsed.seq, 1);
    assert_eq!(parsed.wall_ms, 1_700_000_000_000);
    assert_eq!(parsed.tool, "cw-c3d/test");
    assert_eq!(parsed.message, "golden");
    assert_eq!(parsed.flags, 0);
    assert_eq!(parsed.sections.len(), 2);
    assert_eq!(parsed.sections["index/main"].refs, refs);
    assert_eq!(parsed.blob_refs, vec!["blob/body".to_string()]);
    assert_eq!(parsed.hash, digest);
    assert_eq!(
        parsed.hash,
        *blake3::hash(&record[..record.len() - 32]).as_bytes()
    );
    // The record starts with the framing magic.
    assert_eq!(&record[..COMMIT_MAGIC.len()], COMMIT_MAGIC);
}

#[test]
fn commit_bad_hash() {
    let mut c = commit(vec![("index/main", vec![])], vec![], 0);
    c.message = "a message long enough to flip".to_string();
    let mut record = layout::encode_commit(&c).unwrap().0;
    // Flip a byte inside the message, keeping it valid UTF-8 ('a' -> '`'), so the hash is
    // what fails.
    let at = record
        .windows(29)
        .position(|w| w == b"a message long enough to flip")
        .unwrap();
    record[at] ^= 0x01;
    let data = image(&[&record]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::BadHash("commit record"))
    ));
}

#[test]
fn commit_truncated() {
    let c = commit(vec![("index/main", vec![])], vec![], 0);
    let record = layout::encode_commit(&c).unwrap().0;
    for cut in [0usize, 1, 8, record.len() / 2, record.len() - 1] {
        let data = image(&[&record[..cut]]);
        let result = layout::parse_commit(&data, ARENA_START);
        assert!(result.is_err(), "cut {cut} parsed: {result:?}");
    }
}

#[test]
fn commit_bad_flags_and_counts() {
    // Unknown commit flag bits: the encoder rejects them (below), so place a valid record
    // and patch its flag word. The reader checks flags before the hash, so no reseal needed.
    let c = commit(vec![], vec![], 0);
    let mut record = layout::encode_commit(&c).unwrap().0;
    // magic(8) parent(8) seq(8) wall(8) tool_len(1) tool msg_len(4) msg, then flags(4).
    let flags_at = 8 + 8 + 8 + 8 + 1 + c.tool.len() + 4 + c.message.len();
    record[flags_at..flags_at + 4].copy_from_slice(&(1u32 << 16).to_le_bytes());
    let data = image(&[&record]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::BadFlags {
            what: "commit",
            flags: 65_536
        })
    ));
    // The encoder rejects unknown flags as well.
    let c = commit(vec![], vec![], 1 << 16);
    assert!(matches!(
        layout::encode_commit(&c),
        Err(Error::BadFlags {
            what: "commit",
            flags: 65_536
        })
    ));
    // Known flags pass.
    let c = commit(vec![], vec![], COMMIT_FLAG_RESTORED);
    let record = layout::encode_commit(&c).unwrap().0;
    let data = image(&[&record]);
    assert!(layout::parse_commit(&data, ARENA_START).is_ok());
}

/// Encode `c` and patch one u32 field at `at`: the record stays otherwise valid, so the
/// patched field is the first thing its check sees.
fn patched_record(c: &Commit, at: usize, value: u32) -> Vec<u8> {
    let mut record = layout::encode_commit(c).unwrap().0;
    record[at..at + 4].copy_from_slice(&value.to_le_bytes());
    record
}

/// Counts are bounded twice: by the format's absolute bound and by what the record's
/// remaining bytes can hold, so a forged count never reserves a vector larger than the
/// record itself can justify.
#[test]
fn commit_counts_bounded_twice() {
    let c = commit(
        vec![("index/main", vec![chunk_ref(0xAA, ARENA_START, 10, 10, 0)])],
        vec![],
        0,
    );
    // magic(8) parent(8) seq(8) wall(8) tool_len(1) tool msg_len(4) msg, then flags(4)
    // section_count(4), then per section: id_len(2) id ref_count(4) refs.
    let flags_at = 8 + 8 + 8 + 8 + 1 + c.tool.len() + 4 + c.message.len();
    let section_count_at = flags_at + 4;
    let ref_count_at = section_count_at + 4 + 2 + "index/main".len();
    // Absolute bounds: the format's maximum, plus one.
    let record = patched_record(&c, section_count_at, MAX_SECTIONS + 1);
    let data = image(&[&record]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::TooMany {
            what: "sections",
            found,
            max
        }) if found == u64::from(MAX_SECTIONS) + 1 && max == u64::from(MAX_SECTIONS)
    ));
    let record = patched_record(&c, ref_count_at, MAX_REFS_PER_SECTION + 1);
    let data = image(&[&record]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::TooMany {
            what: "chunk references",
            found,
            max
        }) if found == u64::from(MAX_REFS_PER_SECTION) + 1
            && max == u64::from(MAX_REFS_PER_SECTION)
    ));
    // Room bounds: a count the remaining bytes cannot hold is rejected before the vector
    // is reserved (the record holds one section and no blob references).
    let record = patched_record(&c, section_count_at, 1000);
    let data = image(&[&record]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::TooMany {
            what: "sections",
            found: 1000,
            max
        }) if max < 1000
    ));
    let record = patched_record(&c, ref_count_at, 100_000);
    let data = image(&[&record]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::TooMany {
            what: "chunk references",
            found: 100_000,
            max
        }) if max < 100_000
    ));
    // Blob-reference counts, bounded the same way: no sections, one blob reference.
    let c = commit(vec![], vec!["blob/body"], 0);
    let blob_ref_count_at = flags_at + 8;
    let record = patched_record(&c, blob_ref_count_at, MAX_BLOB_REFS + 1);
    let data = image(&[&record]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::TooMany {
            what: "blob references",
            found,
            max
        }) if found == u64::from(MAX_BLOB_REFS) + 1 && max == u64::from(MAX_BLOB_REFS)
    ));
    let record = patched_record(&c, blob_ref_count_at, 1000);
    let data = image(&[&record]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::TooMany {
            what: "blob references",
            found: 1000,
            max
        }) if max < 1000
    ));
}

/// A chain deeper than [`crate::MAX_COMMIT_DEPTH`] is rejected instead of walked without
/// bound; one record shallower is accepted.
#[test]
fn chain_depth_capped() {
    let mut data = vec![0u8; HEADER_SIZE];
    layout::encode_header(&header(), data.first_chunk_mut().unwrap());
    // Minimal records: magic, parent, seq, wall, empty tool and message, no flags, no
    // sections, no blob references, then the hash (81 bytes each).
    let mut offsets: Vec<u64> = Vec::with_capacity(MAX_COMMIT_DEPTH + 1);
    for seq in 1..=MAX_COMMIT_DEPTH as u64 + 1 {
        let parent = if seq == 1 {
            0
        } else {
            offsets[seq as usize - 2]
        };
        let mut rec = Vec::with_capacity(81);
        rec.extend_from_slice(&COMMIT_MAGIC);
        rec.extend_from_slice(&parent.to_le_bytes());
        rec.extend_from_slice(&seq.to_le_bytes());
        rec.extend_from_slice(&0u64.to_le_bytes());
        rec.push(0);
        rec.extend_from_slice(&0u32.to_le_bytes());
        rec.extend_from_slice(&0u32.to_le_bytes());
        rec.extend_from_slice(&0u32.to_le_bytes());
        rec.extend_from_slice(&0u32.to_le_bytes());
        let digest = *blake3::hash(&rec).as_bytes();
        rec.extend_from_slice(&digest);
        offsets.push(data.len() as u64);
        data.extend_from_slice(&rec);
    }
    let head = *offsets.last().unwrap();
    assert!(matches!(
        layout::chain(&data, head),
        Err(Error::TooMany {
            what: "commit depth",
            ..
        })
    ));
    // Drop the head: exactly MAX_COMMIT_DEPTH commits is within the bound.
    data.truncate(data.len() - 81);
    assert!(matches!(
        layout::chain(&data, offsets[MAX_COMMIT_DEPTH - 1]),
        Ok(commits) if commits.len() == MAX_COMMIT_DEPTH
    ));
}

/// A zero save counter is rejected by the encoder and by the reader.
#[test]
fn commit_zero_seq() {
    let mut c = commit(vec![], vec![], 0);
    c.seq = 0;
    assert!(matches!(
        layout::encode_commit(&c),
        Err(Error::Corrupt("commit save counter is zero"))
    ));
    // A placed record patched to seq 0 (re-sealed) is rejected too.
    c.seq = 1;
    let mut record = layout::encode_commit(&c).unwrap().0;
    record[16..24].copy_from_slice(&0u64.to_le_bytes());
    let body_len = record.len() - 32;
    let digest = *blake3::hash(&record[..body_len]).as_bytes();
    record[body_len..].copy_from_slice(&digest);
    let data = image(&[&record]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::Corrupt("commit save counter is zero"))
    ));
}

/// A record position without the framing magic is rejected before any other decode.
#[test]
fn commit_missing_magic() {
    let junk = vec![0u8; 64];
    let data = image(&[&junk]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::Corrupt("commit record magic"))
    ));
}

/// A hand-built record with two identical section ids.
#[test]
fn commit_duplicate_section() {
    let mut rec = Vec::new();
    rec.extend_from_slice(&COMMIT_MAGIC);
    rec.extend_from_slice(&0u64.to_le_bytes()); // parent
    rec.extend_from_slice(&1u64.to_le_bytes()); // seq
    rec.extend_from_slice(&0u64.to_le_bytes()); // wall
    rec.push(0); // tool length
    rec.extend_from_slice(&0u32.to_le_bytes()); // message length
    rec.extend_from_slice(&0u32.to_le_bytes()); // flags
    rec.extend_from_slice(&2u32.to_le_bytes()); // section count
    for id in ["a", "a"] {
        rec.extend_from_slice(&(id.len() as u16).to_le_bytes());
        rec.extend_from_slice(id.as_bytes());
        rec.extend_from_slice(&0u32.to_le_bytes());
    }
    rec.extend_from_slice(&0u32.to_le_bytes()); // blob reference count
    let hash = blake3::hash(&rec);
    rec.extend_from_slice(hash.as_bytes());
    let data = image(&[&rec]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::DuplicateSection(id)) if id == "a"
    ));
}

/// A chunk reference pointing outside the file image.
#[test]
fn commit_chunk_out_of_range() {
    let bad = chunk_ref(0xAA, ARENA_START + 100_000, 100, 100, 0);
    let c = commit(vec![("index/main", vec![bad])], vec![], 0);
    let record = layout::encode_commit(&c).unwrap().0;
    let data = image(&[&record]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::OffsetOutOfRange { .. })
    ));
}

/// A stored chunk whose compressed and uncompressed lengths disagree, and unknown chunk flag
/// bits.
#[test]
fn commit_chunk_flag_strictness() {
    // The chunk bytes sit at the arena start; the record follows them, so the record is
    // parsed at `ARENA_START + 10`.
    let chunk = vec![0u8; 10];
    let rec_off = ARENA_START + chunk.len() as u64;

    let bad = chunk_ref(0xAA, ARENA_START, 10, 20, FLAG_STORED);
    let c = commit(vec![("index/main", vec![bad])], vec![], 0);
    let record = layout::encode_commit(&c).unwrap().0;
    let data = image(&[&chunk, &record]);
    assert!(matches!(
        layout::parse_commit(&data, rec_off),
        Err(Error::Corrupt("stored chunk lengths disagree"))
    ));

    let bad = chunk_ref(0xAA, ARENA_START, 10, 10, 1 << 3);
    let c = commit(vec![("index/main", vec![bad])], vec![], 0);
    let record = layout::encode_commit(&c).unwrap().0;
    let data = image(&[&chunk, &record]);
    assert!(matches!(
        layout::parse_commit(&data, rec_off),
        Err(Error::BadFlags {
            what: "chunk",
            flags: 8
        })
    ));
}

/// A declared uncompressed size past the provable expansion bound.
#[test]
fn commit_declared_size_past_bound() {
    let chunk = vec![0u8; 10];
    let rec_off = ARENA_START + chunk.len() as u64;
    let bad = chunk_ref(0xAA, ARENA_START, 10, inflate_bound(10) as u64 + 1, 0);
    let c = commit(vec![("index/main", vec![bad])], vec![], 0);
    let record = layout::encode_commit(&c).unwrap().0;
    let data = image(&[&chunk, &record]);
    assert!(matches!(
        layout::parse_commit(&data, rec_off),
        Err(Error::Corrupt(
            "declared size exceeds the decompression bound"
        ))
    ));
}

/// The chain walk catches a cycle between two records.
#[test]
fn chain_cycle() {
    let a = layout::encode_commit(&commit(vec![], vec![], 0)).unwrap().0;
    let b = layout::encode_commit(&commit(vec![], vec![], 0)).unwrap().0;
    let mut data = image(&[&a, &b]);
    let b_off = (ARENA_START + a.len() as u64) as usize;
    // A points at B, B points back at A (the parent field is at record bytes [8, 16)).
    data[ARENA_START as usize + 8..ARENA_START as usize + 16]
        .copy_from_slice(&(ARENA_START + a.len() as u64).to_le_bytes());
    data[b_off + 8..b_off + 16].copy_from_slice(&ARENA_START.to_le_bytes());
    // Reseal both hashes.
    for (start, rec) in [(ARENA_START as usize, &a), (b_off, &b)] {
        let hash = blake3::hash(&data[start..start + rec.len() - 32]);
        data[start + rec.len() - 32..start + rec.len()].copy_from_slice(hash.as_bytes());
    }
    assert!(matches!(
        layout::chain_offsets(&data, ARENA_START),
        Err(Error::Corrupt("commit chain cycle"))
    ));
}

/// The chain walk returns offsets oldest first for a linear history.
#[test]
fn chain_order() {
    let mut c1 = commit(vec![], vec![], 0);
    c1.seq = 1;
    let mut c2 = commit(vec![], vec![], 0);
    c2.seq = 2;
    let mut c3 = commit(vec![], vec![], 0);
    c3.seq = 3;
    let rec1 = layout::encode_commit(&c1).unwrap().0;
    let rec2 = layout::encode_commit(&c2).unwrap().0;
    let rec3 = layout::encode_commit(&c3).unwrap().0;
    let mut data = image(&[&rec1, &rec2, &rec3]);
    let off2 = ARENA_START + rec1.len() as u64;
    let off3 = off2 + rec2.len() as u64;
    data[off2 as usize + 8..off2 as usize + 16].copy_from_slice(&ARENA_START.to_le_bytes());
    data[off3 as usize + 8..off3 as usize + 16].copy_from_slice(&off2.to_le_bytes());
    for (start, rec) in [(off2 as usize, &rec2), (off3 as usize, &rec3)] {
        let hash = blake3::hash(&data[start..start + rec.len() - 32]);
        data[start + rec.len() - 32..start + rec.len()].copy_from_slice(hash.as_bytes());
    }
    let offsets = layout::chain_offsets(&data, off3).unwrap();
    assert_eq!(offsets, vec![ARENA_START, off2, off3]);
}

/// The chain walk rejects a parent record that extends past its child's start: the child is
/// placed *before* the parent in the arena, so the parent's end is past the child's offset.
#[test]
fn chain_parent_extends_past_child() {
    let mut child = commit(vec![], vec![], 0);
    child.seq = 2;
    let mut parent = commit(vec![], vec![], 0);
    parent.seq = 1;
    let rec_child = layout::encode_commit(&child).unwrap().0;
    let rec_parent = layout::encode_commit(&parent).unwrap().0;
    // Child first, parent after: the child's parent pointer points forwards, so the walk
    // reaches the parent, whose end is past the child's offset.
    let parent_off = ARENA_START + rec_child.len() as u64;
    let mut data = image(&[&rec_child, &rec_parent]);
    // rec_child.parent = parent_off (the parent record follows it in the arena);
    // rec_parent stays a root (parent 0).
    data[ARENA_START as usize + 8..ARENA_START as usize + 16]
        .copy_from_slice(&parent_off.to_le_bytes());
    let hash =
        blake3::hash(&data[ARENA_START as usize..ARENA_START as usize + rec_child.len() - 32]);
    data[ARENA_START as usize + rec_child.len() - 32..ARENA_START as usize + rec_child.len()]
        .copy_from_slice(hash.as_bytes());
    assert!(matches!(
        layout::chain(&data, ARENA_START),
        Err(Error::BadHeader("commit parent extends past its child"))
    ));
}

/// The chain walk rejects a save counter that does not strictly increase from root to head.
#[test]
fn chain_seq_not_monotonic() {
    let mut c1 = commit(vec![], vec![], 0);
    c1.seq = 2;
    let mut c2 = commit(vec![], vec![], 0);
    c2.seq = 1;
    let rec1 = layout::encode_commit(&c1).unwrap().0;
    let rec2 = layout::encode_commit(&c2).unwrap().0;
    let mut data = image(&[&rec1, &rec2]);
    let off2 = ARENA_START + rec1.len() as u64;
    data[off2 as usize + 8..off2 as usize + 16].copy_from_slice(&ARENA_START.to_le_bytes());
    let hash = blake3::hash(&data[off2 as usize..off2 as usize + rec2.len() - 32]);
    data[off2 as usize + rec2.len() - 32..off2 as usize + rec2.len()]
        .copy_from_slice(hash.as_bytes());
    assert!(matches!(
        layout::chain(&data, off2),
        Err(Error::Corrupt("commit save counter is not monotonic"))
    ));
}

/// A chunk reference that ends inside (or past) its owning record is rejected by the chain
/// walk: chunks never live inside commit metadata.
#[test]
fn chain_chunk_ref_inside_owning_record() {
    let bad = chunk_ref(0xAA, ARENA_START, 100, 100, 0);
    let c = commit(vec![("index/main", vec![bad])], vec![], 0);
    let record = layout::encode_commit(&c).unwrap().0;
    // Pad so the reference is inside the file image: only the record-extent rule fails.
    let mut data = image(&[&record]);
    data.resize(data.len() + 512, 0);
    assert!(matches!(
        layout::chain(&data, ARENA_START),
        Err(Error::OffsetOutOfRange {
            what: "chunk beyond the commit's arena extent",
            ..
        })
    ));
}

/// The expansion bound: 32768x plus slack, saturating.
#[test]
fn inflate_bound_sanity() {
    assert_eq!(inflate_bound(0), 1024);
    assert_eq!(inflate_bound(1), 33_792);
    assert_eq!(inflate_bound(usize::MAX), usize::MAX);
}

/// A two-record history: rec1 (seq 1, root) at the arena start, rec2 (seq 2) chained to it.
/// Returns the image plus the two record offsets.
fn two_record_chain() -> (Vec<u8>, u64, u64) {
    let mut c1 = commit(vec![], vec![], 0);
    c1.seq = 1;
    let mut c2 = commit(vec![], vec![], 0);
    c2.seq = 2;
    let rec1 = layout::encode_commit(&c1).unwrap().0;
    let rec2 = layout::encode_commit(&c2).unwrap().0;
    let mut data = image(&[&rec1, &rec2]);
    let off2 = ARENA_START + rec1.len() as u64;
    // The parent field sits at record bytes [8, 16), right after the magic.
    data[off2 as usize + 8..off2 as usize + 16].copy_from_slice(&ARENA_START.to_le_bytes());
    let hash = blake3::hash(&data[off2 as usize..off2 as usize + rec2.len() - 32]);
    data[off2 as usize + rec2.len() - 32..off2 as usize + rec2.len()]
        .copy_from_slice(hash.as_bytes());
    (data, ARENA_START, off2)
}

/// A torn hint falls back to the arena scan: the newest record whose whole chain verifies
/// wins, so a head whose record is damaged recovers the commit below it.
#[test]
fn open_chain_torn_hint() {
    let (mut data, off1, off2) = two_record_chain();
    // Damage rec2's body without resealing: its hash no longer verifies.
    data[off2 as usize + 16] ^= 0xFF;
    let (head, commits) = layout::open_chain(&data, off2).unwrap();
    assert_eq!(head, off1);
    assert_eq!(commits.len(), 1);
    assert_eq!(commits[0].offset, off1);
}

/// A zero hint with arena bytes recovers the newest verifiable record by scanning.
#[test]
fn open_chain_zero_hint() {
    let (data, off1, off2) = two_record_chain();
    let (head, commits) = layout::open_chain(&data, 0).unwrap();
    assert_eq!(head, off2);
    assert_eq!(commits.len(), 2);
    assert_eq!(commits[0].offset, off1);
    assert_eq!(commits[1].offset, off2);
}

/// A file with no hint and nothing appended past the header holds no commits.
#[test]
fn open_chain_no_commits() {
    let data = image(&[]);
    assert!(matches!(
        layout::open_chain(&data, 0),
        Err(Error::BadHeader(msg)) if msg == "no commit record found"
    ));
}

/// When the scan finds nothing verifiable, the hint chain's own error surfaces.
#[test]
fn open_chain_surfaces_hint_error() {
    let (mut data, _off1, off2) = two_record_chain();
    // Damage the only record in the arena: rec1 is what the scan would find, but it is
    // intact; damage rec2 (the hint) and rec1 stays the fallback. To exercise the
    // hint-error path, damage every record instead.
    data[off2 as usize + 16] ^= 0xFF;
    data[ARENA_START as usize + 16] ^= 0xFF;
    // Both records damaged: the scan finds no candidate, so the hint's error wins.
    assert!(matches!(
        layout::open_chain(&data, off2),
        Err(Error::BadHash("commit record"))
    ));
}
