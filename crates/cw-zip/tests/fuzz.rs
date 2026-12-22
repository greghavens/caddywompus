//! No input makes the readers panic: sample archives (and a generated one) with random bytes
//! overwritten, truncated or extended are opened and every member is read in every way.

mod common;

use std::io::{Cursor, Read};
use std::sync::OnceLock;

use cw_zip::{
    ArchiveBuilder, Clock, DosDateTime, Inflater, SeekArchive, WriterOptions, ZipArchive,
};
use proptest::prelude::*;

/// A small archive shaped like a design archive, so the test has seeds without the samples.
fn generated() -> Vec<u8> {
    let mut b = ArchiveBuilder::new();
    let manifest = b"manifest ".repeat(30);
    b.add_file("Manifest.dat", &manifest).unwrap();
    b.add_file("Properties.dat", b"\0\0\0\0").unwrap();
    b.add_file("S[Active]/Manifest.dat", b"sub-asset").unwrap();
    let bulk = (0..2000u32)
        .flat_map(|i| (i % 251).to_le_bytes())
        .collect::<Vec<u8>>();
    b.add_file("S[Active]/Design1/BulkStream.dat", &bulk)
        .unwrap();
    b.add_folder("S[Active]/Images.BlobParts/").unwrap();
    let options = WriterOptions {
        clock: Clock::Fixed(DosDateTime::new(2026, 1, 2, 3, 4, 6).unwrap()),
        ..WriterOptions::default()
    };
    b.to_vec(options).unwrap()
}

fn seeds() -> &'static [Vec<u8>] {
    static SEEDS: OnceLock<Vec<Vec<u8>>> = OnceLock::new();
    SEEDS.get_or_init(|| {
        let mut seeds = vec![generated()];
        if let Some((_, paths)) = common::samples() {
            seeds.extend(paths.iter().map(|p| std::fs::read(p).unwrap()));
        }
        seeds
    })
}

/// Where a mutation lands: anywhere, or in the regions where the structure is (the first local
/// header, the central directory and the end record at the tail).
#[derive(Clone, Copy, Debug)]
enum Place {
    Anywhere(usize),
    Head(usize),
    Tail(usize),
}

impl Place {
    fn resolve(self, len: usize) -> usize {
        match self {
            Self::Anywhere(x) => x % len,
            Self::Head(x) => x % len.min(64),
            Self::Tail(x) => len - 1 - x % len.min(4096),
        }
    }
}

fn place() -> impl Strategy<Value = Place> {
    prop_oneof![
        1 => any::<usize>().prop_map(Place::Anywhere),
        1 => any::<usize>().prop_map(Place::Head),
        3 => any::<usize>().prop_map(Place::Tail),
    ]
}

#[derive(Clone, Debug)]
enum Mutation {
    Set(Place, u8),
    /// Write a little-endian value that is typical of sizes, counts and offsets.
    Word(Place, u32),
    Truncate(Place),
    Append(Vec<u8>),
}

fn mutation() -> impl Strategy<Value = Mutation> {
    let word = prop_oneof![
        Just(0u32),
        Just(1),
        Just(0xffff),
        Just(0xffff_ffff),
        Just(0x7fff_ffff),
        any::<u32>()
    ];
    prop_oneof![
        6 => (place(), any::<u8>()).prop_map(|(p, b)| Mutation::Set(p, b)),
        4 => (place(), word).prop_map(|(p, w)| Mutation::Word(p, w)),
        1 => place().prop_map(Mutation::Truncate),
        1 => prop::collection::vec(any::<u8>(), 0..64).prop_map(Mutation::Append),
    ]
}

fn mutate(mut bytes: Vec<u8>, mutations: &[Mutation]) -> Vec<u8> {
    for m in mutations {
        if bytes.is_empty() {
            break;
        }
        let len = bytes.len();
        match m {
            Mutation::Set(p, b) => bytes[p.resolve(len)] = *b,
            Mutation::Word(p, w) => {
                let at = p.resolve(len).min(len.saturating_sub(4));
                let end = (at + 4).min(len);
                bytes[at..end].copy_from_slice(&w.to_le_bytes()[..end - at]);
            }
            Mutation::Truncate(p) => bytes.truncate(p.resolve(len)),
            Mutation::Append(tail) => bytes.extend_from_slice(tail),
        }
    }
    bytes
}

/// Open and read everything; errors are fine, panics are not. Output per member is capped so
/// that a member whose recorded size was raised cannot make the test slow.
fn exercise(bytes: &[u8]) {
    if let Ok(archive) = ZipArchive::new(bytes) {
        let mut inflater = Inflater::new();
        let mut out = Vec::new();
        for e in archive.entries() {
            let _ = e.name();
            let _ = archive.by_name(e.name().unwrap_or(""));
            let _ = archive.raw_data(e);
            let _ = archive.read(e);
            out.clear();
            let _ = archive.read_into(e, &mut inflater, &mut out);
            if let Ok(r) = archive.reader(e) {
                let _ = r.take(1 << 20).read_to_end(&mut Vec::new());
            }
        }
    }
    if let Ok(mut seek) = SeekArchive::new(Cursor::new(bytes)) {
        for i in 0..seek.len() {
            let name = seek.entry(i).name().map(str::to_owned);
            let _ = seek.index_of(name.as_deref().unwrap_or(""));
            let mut out = Vec::new();
            let _ = seek.read_into(i, &mut out);
            if let Ok(r) = seek.reader(i) {
                let _ = r.take(1 << 20).read_to_end(&mut Vec::new());
            }
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(512))]

    #[test]
    fn mutated_archives_never_panic(
        seed in any::<prop::sample::Index>(),
        mutations in prop::collection::vec(mutation(), 1..8),
    ) {
        let seeds = seeds();
        let bytes = mutate(seed.get(seeds).clone(), &mutations);
        exercise(&bytes);
    }

    #[test]
    fn arbitrary_bytes_never_panic(bytes in prop::collection::vec(any::<u8>(), 0..600)) {
        exercise(&bytes);
        // Also as the tail of something that looks like an end record.
        let mut with_end = bytes;
        with_end.extend_from_slice(b"PK\x05\x06\0\0\0\0\x01\0\x01\0\x2e\0\0\0\0\0\0\0\0\0");
        exercise(&with_end);
    }
}
