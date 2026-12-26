//! No input makes the reader panic: sample bodies (and generated ones) with random bytes
//! overwritten, truncated or extended are parsed, and everything a parsed stream offers is used.

mod common;

use std::sync::OnceLock;

use cw_sab::{Header, Item, Restore, SabFile, Token, Tokenizer, Writer};
use proptest::prelude::*;

/// Two small bodies, one with history, so the test has seeds without the samples.
fn generated() -> Vec<Vec<u8>> {
    [false, true]
        .into_iter()
        .map(|history| {
            let h = Header::fusion(
                "ASM 227.3.1.65535 NT",
                "Sun Dec 20 18:30:00 2026",
                1,
                history,
            )
            .unwrap();
            let mut w = Writer::for_header(&h).unwrap();
            w.record(
                [&b"asmheader"[..]],
                [
                    Token::Pointer(-1),
                    Token::Int(-1),
                    Token::Str("227.3.1.65535".into()),
                ],
            )
            .unwrap();
            w.record(
                [&b"body"[..]],
                [
                    Token::Pointer(-1),
                    Token::Int(-1),
                    Token::Pointer(2),
                    Token::Pointer(0),
                ],
            )
            .unwrap();
            w.record(
                [&b"ATTRIB_CUSTOM"[..], b"attrib"],
                [
                    Token::Pointer(1),
                    Token::SubtypeOpen,
                    Token::Ident(b"null_law"),
                    Token::SubtypeClose,
                    Token::Double(0.5),
                ],
            )
            .unwrap();
            if history {
                common::history::write_history_attrib(&mut w, 1);
                common::history::write_history_section(&mut w, h.marker_word(), 3, 1, 2, true);
            }
            w.end_marker(h.marker_word()).unwrap();
            w.into_inner()
        })
        .collect()
}

#[test]
fn generated_seeds_are_valid() {
    for (bytes, history) in generated().iter().zip([false, true]) {
        let file = SabFile::parse(bytes, Restore::FUSION_HISTORY).unwrap();
        assert_eq!(file.has_history_section(), history);
        assert_eq!(file.history_record_count(), if history { 2 } else { 0 });
    }
}

fn seeds() -> &'static [Vec<u8>] {
    static SEEDS: OnceLock<Vec<Vec<u8>>> = OnceLock::new();
    SEEDS.get_or_init(|| {
        let mut seeds = generated();
        common::for_each_member(|m| seeds.push(m.data.clone()));
        seeds
    })
}

/// Where a mutation lands: anywhere, in the header, or in the end marker and the records
/// before it.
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
            Self::Head(x) => x % len.min(160),
            Self::Tail(x) => len - 1 - x % len.min(256),
        }
    }
}

fn place() -> impl Strategy<Value = Place> {
    prop_oneof![
        2 => any::<usize>().prop_map(Place::Anywhere),
        1 => any::<usize>().prop_map(Place::Head),
        1 => any::<usize>().prop_map(Place::Tail),
    ]
}

#[derive(Clone, Debug)]
enum Mutation {
    Set(Place, u8),
    /// A little-endian value typical of counts, lengths and pointers.
    Word(Place, u32),
    Truncate(Place),
    Append(Vec<u8>),
}

fn mutation() -> impl Strategy<Value = Mutation> {
    let word = prop_oneof![
        Just(0u32),
        Just(u32::MAX),
        Just(u32::MAX - 1),
        Just(0x7fff_ffff),
        Just(0x8000_0000),
        Just(0xff),
        any::<u32>()
    ];
    // Token tags are small; aim some byte mutations at them.
    let byte = prop_oneof![3 => 0u8..0x18, 1 => any::<u8>()];
    prop_oneof![
        6 => (place(), byte).prop_map(|(p, b)| Mutation::Set(p, b)),
        3 => (place(), word).prop_map(|(p, w)| Mutation::Word(p, w)),
        1 => place().prop_map(Mutation::Truncate),
        1 => prop::collection::vec(any::<u8>(), 0..32).prop_map(Mutation::Append),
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

/// Parse and use everything; errors are fine, panics are not.
fn exercise(bytes: &[u8]) {
    if let Ok((h, end)) = Header::parse(bytes) {
        let _ = (
            h.full_version(),
            h.format_revision(),
            h.has_history(),
            h.encoded_len(),
        );
        let mut t = Tokenizer::at(bytes, end, h.format());
        while let Ok(Some(_)) = t.skip_token() {}
        let _ = Tokenizer::at(bytes, end, h.format()).count();
    }
    let Ok(file) = SabFile::parse(bytes, Restore::FUSION_HISTORY) else {
        return;
    };
    let h = file.header();
    let _ = (h.full_version(), h.encoded_len(), file.end_marker_offset());
    let index = file.index();
    for r in file.records() {
        let _ = r.type_name().to_string();
        let _ = r.type_name().base();
        for token in r.fields() {
            // A restore takes any byte as a subtype's open or close mark, so a kept
            // record's fields need not read as tokens; an error is fine.
            if let Ok(Token::Pointer(p)) = token {
                let _ = (
                    index.entity(p),
                    index.history_stream(p),
                    index.delta_state(p),
                );
            }
        }
    }
    // Writing back what was read reproduces it, by tokens and by items.
    assert_eq!(file.to_vec().unwrap(), bytes);
    let mut w = Writer::for_header(h).unwrap();
    for item in file.items() {
        let item = item.unwrap();
        w.item(&item, h.marker_word()).unwrap();
        if let Item::Stop(_) | Item::End(_) = item {
            w.raw(file.ignored_tail());
        }
    }
    assert_eq!(w.as_bytes(), bytes);
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(512))]

    #[test]
    fn mutated_bodies_never_panic(
        seed in any::<prop::sample::Index>(),
        mutations in prop::collection::vec(mutation(), 1..8),
    ) {
        let seeds = seeds();
        exercise(&mutate(seed.get(seeds).clone(), &mutations));
    }
}

#[test]
fn unmutated_seeds_parse() {
    for seed in seeds() {
        SabFile::parse(seed, Restore::FUSION_HISTORY).unwrap();
        exercise(seed);
    }
}
