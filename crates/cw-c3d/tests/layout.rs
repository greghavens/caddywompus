//! Golden-byte and strictness tests for the record codecs: header, chunk references and
//! commit records, plus the commit-chain walk.

use cw_c3d::layout::{self, ChunkRef, Commit, Header, Section};
use cw_c3d::{ARENA_START, COMMIT_FLAG_RESTORED, Error, FLAG_STORED, HEADER_SIZE, inflate_bound};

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
    layout::encode_header(&header(), &mut data);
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
    layout::encode_header(&h, &mut data);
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
    let record = layout::encode_commit(&c);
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
    assert_eq!(
        parsed.hash,
        *blake3::hash(&record[..record.len() - 32]).as_bytes()
    );
}

#[test]
fn commit_bad_hash() {
    let mut c = commit(vec![("index/main", vec![])], vec![], 0);
    c.message = "a message long enough to flip".to_string();
    let mut record = layout::encode_commit(&c);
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
    let record = layout::encode_commit(&c);
    for cut in [0usize, 1, 8, record.len() / 2, record.len() - 1] {
        let data = image(&[&record[..cut]]);
        let result = layout::parse_commit(&data, ARENA_START);
        assert!(result.is_err(), "cut {cut} parsed: {result:?}");
    }
}

#[test]
fn commit_bad_flags_and_counts() {
    // Unknown commit flag bits.
    let c = commit(vec![], vec![], 1 << 16);
    let record = layout::encode_commit(&c);
    let data = image(&[&record]);
    assert!(matches!(
        layout::parse_commit(&data, ARENA_START),
        Err(Error::BadFlags {
            what: "commit",
            flags: 65_536
        })
    ));
    // Known flags pass.
    let c = commit(vec![], vec![], COMMIT_FLAG_RESTORED);
    let record = layout::encode_commit(&c);
    let data = image(&[&record]);
    assert!(layout::parse_commit(&data, ARENA_START).is_ok());
}

/// A hand-built record with two identical section ids.
#[test]
fn commit_duplicate_section() {
    let mut rec = Vec::new();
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
    rec.extend_from_slice(blake3::hash(&rec).as_bytes());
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
    let record = layout::encode_commit(&c);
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
    let record = layout::encode_commit(&c);
    let data = image(&[&chunk, &record]);
    assert!(matches!(
        layout::parse_commit(&data, rec_off),
        Err(Error::Corrupt("stored chunk lengths disagree"))
    ));

    let bad = chunk_ref(0xAA, ARENA_START, 10, 10, 1 << 3);
    let c = commit(vec![("index/main", vec![bad])], vec![], 0);
    let record = layout::encode_commit(&c);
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
    let record = layout::encode_commit(&c);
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
    let a = layout::encode_commit(&commit(vec![], vec![], 0));
    let b = layout::encode_commit(&commit(vec![], vec![], 0));
    let mut data = image(&[&a, &b]);
    let b_off = (ARENA_START + a.len() as u64) as usize;
    // A points at B, B points back at A.
    data[ARENA_START as usize..ARENA_START as usize + 8]
        .copy_from_slice(&(ARENA_START + a.len() as u64).to_le_bytes());
    data[b_off..b_off + 8].copy_from_slice(&ARENA_START.to_le_bytes());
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
    let rec1 = layout::encode_commit(&commit(vec![], vec![], 0));
    let rec2 = layout::encode_commit(&commit(vec![], vec![], 0));
    let rec3 = layout::encode_commit(&commit(vec![], vec![], 0));
    let mut data = image(&[&rec1, &rec2, &rec3]);
    let off2 = ARENA_START + rec1.len() as u64;
    let off3 = off2 + rec2.len() as u64;
    data[off2 as usize..off2 as usize + 8].copy_from_slice(&ARENA_START.to_le_bytes());
    data[off3 as usize..off3 as usize + 8].copy_from_slice(&off2.to_le_bytes());
    for (start, rec) in [(off2 as usize, &rec2), (off3 as usize, &rec3)] {
        let hash = blake3::hash(&data[start..start + rec.len() - 32]);
        data[start + rec.len() - 32..start + rec.len()].copy_from_slice(hash.as_bytes());
    }
    let offsets = layout::chain_offsets(&data, off3).unwrap();
    assert_eq!(offsets, vec![ARENA_START, off2, off3]);
}

/// The expansion bound: 32768x plus slack, saturating.
#[test]
fn inflate_bound_sanity() {
    assert_eq!(inflate_bound(0), 1024);
    assert_eq!(inflate_bound(1), 33_792);
    assert_eq!(inflate_bound(usize::MAX), usize::MAX);
}
