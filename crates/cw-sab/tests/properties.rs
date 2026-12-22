//! Property tests: writing then reading gives back the same tokens and records, and any byte
//! string that tokenizes re-encodes to itself.

mod common;

use common::history::{delta_state_fields, history_stream_fields, write_history_section};
use cw_sab::{
    Endian, Format, Header, Item, Magic, Restore, SabFile, Section, Str, StrForm, Token, Tokenizer,
    Writer,
};
use proptest::prelude::*;

/// An owned description of a token, turned into a borrowing [`Token`] by [`Raw::token`].
#[derive(Debug, Clone)]
struct Raw {
    kind: u8,
    int: i64,
    bits: [u64; 3],
    bytes: Vec<u8>,
    form: StrForm,
}

impl Raw {
    fn token(&self) -> Token<'_> {
        let d = |i: usize| finite(self.bits[i]);
        match self.kind {
            0 => Token::Int(self.int),
            1 => Token::Float({
                // The kernel refuses non-finite values: clearing the top exponent bit of an
                // all-ones exponent keeps the other bits.
                let v = f32::from_bits(self.bits[0] as u32);
                if v.is_finite() {
                    v
                } else {
                    f32::from_bits(self.bits[0] as u32 & !(1 << 30))
                }
            }),
            2 => Token::Double(d(0)),
            3 => Token::Str(Str {
                form: self.form,
                bytes: &self.bytes,
            }),
            4 => Token::Bool(self.int & 1 == 1),
            5 => Token::Pointer(self.int),
            6 => Token::Ident(&self.bytes),
            7 => Token::SubIdent(&self.bytes),
            8 => Token::SubtypeOpen,
            9 => Token::SubtypeClose,
            10 => Token::Position([d(0), d(1), d(2)]),
            11 => Token::Vector([d(0), d(1), d(2)]),
            12 => Token::Enum(self.int),
            13 => Token::Byte(self.int as u8),
            14 => Token::Char(self.int as u8),
            15 => Token::Short(self.int as i16),
            16 => Token::Text(&self.bytes),
            17 => Token::ParamPosition([d(0), d(1)]),
            18 => Token::Int64(self.bits[0] as i64),
            _ => Token::EndRecord,
        }
    }
}

/// The double with bit pattern `bits`, or (the kernel refuses non-finite values) that pattern
/// with the top exponent bit cleared when it is not finite.
fn finite(bits: u64) -> f64 {
    let v = f64::from_bits(bits);
    if v.is_finite() {
        v
    } else {
        f64::from_bits(bits & !(1 << 62))
    }
}

fn format() -> impl Strategy<Value = Format> {
    (prop::bool::ANY, prop::bool::ANY).prop_map(|(wide, big)| {
        let endian = if big { Endian::Big } else { Endian::Little };
        Format::new(if wide { 8 } else { 4 }, endian).unwrap()
    })
}

/// Tokens valid in a stream of `format`; `kinds` limits the token kinds (19 = end of record).
/// Integers are signed 32-bit values whatever the width, as the kernel requires.
fn raw(_format: Format, kinds: std::ops::Range<u8>) -> impl Strategy<Value = Raw> {
    let int = any::<i32>().prop_map(i64::from);
    let form = prop_oneof![
        Just(StrForm::Short),
        Just(StrForm::Medium),
        Just(StrForm::Long)
    ];
    (
        kinds,
        int,
        any::<[u64; 3]>(),
        prop::collection::vec(any::<u8>(), 0..40),
        form,
    )
        .prop_map(|(kind, int, bits, bytes, form)| Raw {
            kind,
            int,
            bits,
            bytes,
            form,
        })
}

fn format_and_tokens() -> impl Strategy<Value = (Format, Vec<Raw>)> {
    format().prop_flat_map(|f| (Just(f), prop::collection::vec(raw(f, 0..20), 0..64)))
}

/// Base types the kernel knows, for the last part of generated record names.
const ROOTS: [&str; 4] = ["attrib", "body", "curve", "vertex"];

/// A record: name parts (lower-case, so never a marker name; the last one a type the kernel
/// knows) and field tokens.
#[derive(Debug, Clone)]
struct RawRecord {
    name: Vec<Vec<u8>>,
    fields: Vec<Raw>,
}

fn record(f: Format) -> impl Strategy<Value = RawRecord> {
    let part = prop::collection::vec(b'a'..=b'z', 1..12);
    (
        (
            prop::collection::vec(part, 0..3),
            prop::sample::select(&ROOTS[..]),
        ),
        // Field tokens: everything but the end-of-record token.
        prop::collection::vec(raw(f, 0..19), 0..12),
    )
        .prop_map(|((mut name, root), fields)| {
            name.push(root.as_bytes().to_vec());
            RawRecord { name, fields }
        })
}

/// A stream: format, entity records, and optionally a history section (one
/// `history_stream` and one `delta_state` record) followed by more entity records.
type RawStream = (Format, Vec<RawRecord>, Option<Vec<RawRecord>>);

fn stream() -> impl Strategy<Value = RawStream> {
    format().prop_flat_map(|f| {
        let records = move || prop::collection::vec(record(f), 0..8);
        (Just(f), records(), prop::option::of(records()))
    })
}

/// Make generated records valid where the reader checks structure: every subtype opens with
/// its name, subtype blocks balance inside each record (the kernel does not require it, but
/// writing a record's fields keeps them), and every pointer is negative (null) or below
/// `entities`.
fn make_valid(records: &mut [RawRecord], entities: usize) {
    const POINTER: u8 = 5;
    const IDENT: u8 = 6;
    const OPEN: u8 = 8;
    const CLOSE: u8 = 9;
    for r in records {
        let mut depth = 0usize;
        for field in &mut r.fields {
            match field.kind {
                OPEN => depth += 1,
                CLOSE if depth == 0 => {
                    field.kind = OPEN;
                    depth += 1;
                }
                CLOSE => depth -= 1,
                // Negative values stay (null); others land in 0..entities, or -1.
                POINTER if field.int >= 0 => {
                    field.int %= entities as i64 + 1;
                    if field.int == entities as i64 {
                        field.int = -1;
                    }
                }
                _ => {}
            }
        }
        let close = Raw {
            kind: CLOSE,
            int: 0,
            bits: [0; 3],
            bytes: Vec::new(),
            form: StrForm::Short,
        };
        r.fields.extend(std::iter::repeat_n(close, depth));
        let mut named = Vec::with_capacity(r.fields.len());
        for field in r.fields.drain(..) {
            let open = field.kind == OPEN;
            named.push(field);
            if open {
                named.push(Raw {
                    kind: IDENT,
                    int: 0,
                    bits: [0; 3],
                    bytes: b"subtype".to_vec(),
                    form: StrForm::Short,
                });
            }
        }
        r.fields = named;
    }
}

fn write_records(w: &mut Writer, records: &[RawRecord]) {
    for r in records {
        w.record(
            r.name.iter().map(Vec::as_slice),
            r.fields.iter().map(Raw::token),
        )
        .unwrap();
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(512))]

    #[test]
    fn tokens_round_trip((format, raws) in format_and_tokens()) {
        let mut w = Writer::new(format);
        let tokens: Vec<_> = raws.iter().map(Raw::token).collect();
        w.tokens(tokens.iter().copied()).unwrap();
        let bytes = w.into_inner();
        prop_assert_eq!(
            bytes.len(),
            tokens.iter().map(|t| t.encoded_len(format.width())).sum::<usize>()
        );
        let mut t = Tokenizer::new(&bytes, format);
        for expected in &tokens {
            let got = t.next_token().unwrap().unwrap();
            prop_assert!(got.bit_eq(expected), "{:?} != {:?}", got, expected);
        }
        prop_assert!(t.is_empty());
        let mut again = Writer::new(format);
        for token in Tokenizer::new(&bytes, format) {
            again.token(&token.unwrap()).unwrap();
        }
        prop_assert_eq!(again.into_inner(), bytes);
    }

    #[test]
    fn streams_round_trip((format, mut entities, mut history) in stream(), units in any::<u64>()) {
        // Records before the history section point below their own count; the others below
        // the number of all entity records.
        let before = entities.len();
        let entity_count = before + history.as_ref().map_or(0, Vec::len);
        make_valid(&mut entities, if history.is_some() { before } else { entity_count });
        if let Some(after) = &mut history {
            make_valid(after, entity_count);
        }
        let header = Header {
            magic: Magic::for_format(format),
            format,
            units: finite(units),
            ..Header::fusion("ASM 227.3.1.65535 NT", "", 1, history.is_some()).unwrap()
        };
        let word = header.marker_word();
        let mut w = Writer::for_header(&header).unwrap();
        write_records(&mut w, &entities);
        let mut expected_history = 0;
        let mut expected_entities = entities.len();
        // The bulletin links the first and last entity records (null without any).
        let last = entity_count as i64 - 1;
        let first = if entity_count > 0 { 0 } else { -1 };
        if let Some(after) = &history {
            write_history_section(&mut w, word, -1, first, last, true);
            write_records(&mut w, after);
            expected_history = 2;
            expected_entities += after.len();
        }
        w.end_marker(word).unwrap();
        let bytes = w.into_inner();

        let file = SabFile::parse(&bytes, Restore::FUSION_HISTORY).unwrap();
        prop_assert!(file.header().bit_eq(&header));
        prop_assert_eq!(file.has_history_section(), history.is_some());
        prop_assert_eq!(file.entity_record_count(), expected_entities);
        prop_assert_eq!(file.history_record_count(), expected_history);
        prop_assert_eq!(file.to_vec().unwrap(), bytes.clone());

        let stream = RawRecord {
            name: vec![b"history_stream".to_vec()],
            fields: Vec::new(),
        };
        let delta = RawRecord {
            name: vec![b"delta_state".to_vec()],
            fields: Vec::new(),
        };
        let mut all: Vec<(&RawRecord, Section)> =
            entities.iter().map(|r| (r, Section::Entities)).collect();
        if let Some(after) = &history {
            all.push((&stream, Section::HistoryStreams));
            all.push((&delta, Section::DeltaStates));
            all.extend(after.iter().map(|r| (r, Section::Entities)));
        }
        let records: Vec<_> = file.records().collect();
        prop_assert_eq!(records.len(), all.len());
        let mut next = [0usize; 3];
        for (got, (want, section)) in records.iter().zip(&all) {
            prop_assert_eq!(got.section, *section);
            let space = *section as usize;
            prop_assert_eq!(got.index, next[space]);
            next[space] += 1;
            let parts: Vec<_> = got.type_name().parts().collect();
            let want_parts: Vec<_> = want.name.iter().map(Vec::as_slice).collect();
            prop_assert_eq!(parts, want_parts);
            let joined = want
                .name
                .iter()
                .map(|p| String::from_utf8(p.clone()).unwrap())
                .collect::<Vec<_>>()
                .join("-");
            prop_assert!(got.type_name().is(&joined));
            prop_assert_eq!(got.type_name().to_string(), joined);
            let fields: Vec<_> = got.fields().map(Result::unwrap).collect();
            let want_fields: Vec<Token<'_>> = match section {
                Section::Entities => want.fields.iter().map(Raw::token).collect(),
                Section::HistoryStreams => history_stream_fields(-1, true),
                Section::DeltaStates => delta_state_fields(0, first, last, true),
                Section::Unread => unreachable!("read with history"),
            };
            prop_assert_eq!(fields.len(), want_fields.len());
            for (a, b) in fields.iter().zip(&want_fields) {
                prop_assert!(a.bit_eq(b));
            }
        }

        let mut copy = Writer::for_header(file.header()).unwrap();
        for item in file.items() {
            let item = item.unwrap();
            if let Item::Record(r) = item {
                prop_assert_eq!(&bytes[r.offset..][..r.bytes().len()], r.bytes());
            }
            copy.item(&item, word).unwrap();
        }
        prop_assert_eq!(copy.into_inner(), bytes);
    }

    #[test]
    fn any_tokenizable_bytes_reencode_to_themselves(
        format in format(),
        bytes in prop::collection::vec(any::<u8>(), 0..256),
    ) {
        let mut tokens = Vec::new();
        let mut t = Tokenizer::new(&bytes, format);
        let ok = loop {
            match t.next_token() {
                Ok(Some(token)) => tokens.push(token),
                Ok(None) => break true,
                Err(_) => break false,
            }
        };
        let mut w = Writer::new(format);
        w.tokens(tokens).unwrap();
        if ok {
            prop_assert_eq!(w.as_bytes(), &bytes[..]);
        } else {
            prop_assert_eq!(w.as_bytes(), &bytes[..t.offset()]);
        }
    }

    #[test]
    fn arbitrary_streams_never_panic(
        prefix in prop::sample::select(vec![&b"ASM BinaryFile4"[..], b"ASM BinaryFile9"]),
        rest in prop::collection::vec(any::<u8>(), 0..512),
    ) {
        let mut data = prefix.to_vec();
        data.extend_from_slice(&rest);
        if let Ok(file) = SabFile::parse(&data, Restore::FUSION_HISTORY) {
            prop_assert_eq!(file.to_vec().unwrap(), data);
        }
    }
}
