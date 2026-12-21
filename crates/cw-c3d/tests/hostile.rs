//! Hostile-input tests: every truncation and every bit flip of a valid file must produce a
//! clean error (or a clean accept), never a panic, plus proptest fuzzing of the read paths and
//! a randomised save/read round trip.

use std::fs;
use std::path::PathBuf;

use cw_c3d::{Container, FileView};
use proptest::prelude::*;

/// Scratch directory under the maintainer's sanctioned scratch area (never `/tmp`).
fn scratch_dir() -> PathBuf {
    let home = std::env::var("HOME").unwrap_or_default();
    let dir = PathBuf::from(home).join("tmp/fusion-re/cw-c3d-hostile");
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

/// Every single-bit flip must be handled without panicking, by both read paths.
#[test]
fn every_bit_flip_is_handled() {
    let bytes = valid_file();
    for pos in 0..bytes.len() {
        for bit in 0..8 {
            let mut flipped = bytes.clone();
            flipped[pos] ^= 1 << bit;
            // The pure read path never panics on any image.
            let _ = FileView::parse(&flipped);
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
        let saved = c.save("round trip");
        prop_assume!(saved.is_ok());
        let commit = saved.unwrap();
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
