//! Stream structure the reader enforces, the writer's all-or-nothing records, and new bodies
//! checked byte for byte against streams written out by hand.

mod common;

use common::history::{
    delta_state_fields, history_stream_fields, write_history_attrib, write_history_section,
};
use cw_sab::header::version_for_kernel;
use cw_sab::{
    ErrorKind, Format, Header, Item, Magic, Marker, Problems, Restore, SabFile, Section, StreamEnd,
    Token, Writer,
};

const KERNEL: &str = "ASM 227.3.1.65535 NT";
const DATE: &str = "Sun Dec 20 18:30:00 2026";

fn header(history: bool, entities: i64) -> Header<'static> {
    Header::fusion(KERNEL, DATE, entities, history).unwrap()
}

/// A tagged name: identifier (0x0D) or sub-identifier (0x0E).
fn name(out: &mut Vec<u8>, tag: u8, text: &str) {
    out.push(tag);
    out.push(text.len() as u8);
    out.extend_from_slice(text.as_bytes());
}

fn int(out: &mut Vec<u8>, tag: u8, v: i32) {
    out.push(tag);
    out.extend_from_slice(&v.to_le_bytes());
}

fn double(out: &mut Vec<u8>, v: f64) {
    out.push(0x06);
    out.extend_from_slice(&v.to_le_bytes());
}

/// The header of a `BinaryFile4` stream, written out by hand with the crate's current writer
/// defaults (version 22700, revision 2).
fn hand_header(out: &mut Vec<u8>, entities: i32, flags: i32, units: f64) {
    out.extend_from_slice(b"ASM BinaryFile4");
    for v in [22700, 0, entities, flags] {
        out.extend_from_slice(&v.to_le_bytes());
    }
    for s in ["caddywompus", KERNEL, DATE] {
        name(out, 0x07, s);
    }
    double(out, units);
    double(out, 1e-6);
    double(out, 1e-10);
}

fn hand_asmheader(out: &mut Vec<u8>) {
    name(out, 0x0d, "asmheader");
    int(out, 0x0c, -1);
    int(out, 0x04, -1);
    name(out, 0x07, "227.3.1.65535");
    out.push(0x11);
}

fn hand_end(out: &mut Vec<u8>) {
    for part in ["End", "of", "ASM"] {
        name(out, 0x0e, part);
    }
    name(out, 0x0d, "data");
}

fn write_asmheader(w: &mut Writer) {
    w.record(
        [&b"asmheader"[..]],
        [
            Token::Pointer(-1),
            Token::Int(-1),
            Token::Str("227.3.1.65535".into()),
        ],
    )
    .unwrap();
}

#[test]
fn new_body_matches_hand_written_bytes() {
    let h = header(false, 1);
    let mut w = Writer::for_header(&h).unwrap();
    write_asmheader(&mut w);
    w.record(
        [&b"body"[..]],
        [
            Token::Pointer(-1),
            Token::Int(-1),
            Token::Pointer(0),
            Token::Bool(false),
            Token::Position([1.0, -2.5, 0.0]),
        ],
    )
    .unwrap();
    w.end_marker(h.marker_word()).unwrap();
    let ours = w.into_inner();

    let mut expected = Vec::new();
    hand_header(&mut expected, 1, 4, 10.0);
    hand_asmheader(&mut expected);
    name(&mut expected, 0x0d, "body");
    int(&mut expected, 0x0c, -1);
    int(&mut expected, 0x04, -1);
    int(&mut expected, 0x0c, 0);
    expected.push(0x0b);
    expected.push(0x13);
    for c in [1.0f64, -2.5, 0.0] {
        expected.extend_from_slice(&c.to_le_bytes());
    }
    expected.push(0x11);
    hand_end(&mut expected);
    assert_eq!(ours, expected);

    let file = SabFile::parse(&ours, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(file.entity_record_count(), 2);
    assert!(!file.has_history_section());
}

#[test]
fn new_history_body_matches_hand_written_bytes() {
    let h = header(true, 1);
    assert_eq!((h.flags, h.units), (5, 30.0));
    let mut w = Writer::for_header(&h).unwrap();
    write_asmheader(&mut w);
    write_history_attrib(&mut w, 0);
    write_history_section(&mut w, h.marker_word(), 1, 0, 1, true);
    w.end_marker(h.marker_word()).unwrap();
    let ours = w.into_inner();

    let mut expected = Vec::new();
    hand_header(&mut expected, 1, 5, 30.0);
    hand_asmheader(&mut expected);
    name(&mut expected, 0x0e, "history");
    name(&mut expected, 0x0d, "attrib");
    int(&mut expected, 0x0c, -1);
    int(&mut expected, 0x0c, -1);
    int(&mut expected, 0x0c, 0);
    expected.push(0x11);
    for part in ["Begin", "of", "ASM", "History"] {
        name(&mut expected, 0x0e, part);
    }
    name(&mut expected, 0x0d, "Data");
    // history_stream: four integers, three delta pointers, the history attribute.
    name(&mut expected, 0x0d, "history_stream");
    for v in [1, 0, 0, -1] {
        int(&mut expected, 0x04, v);
    }
    for p in [0, 0, -1, 1] {
        int(&mut expected, 0x0c, p);
    }
    expected.push(0x11);
    // delta_state: three integers, four delta pointers, the stream, its name, one board with
    // one bulletin, no further boards, one listed delta.
    name(&mut expected, 0x0d, "delta_state");
    for v in [1, 0, 1] {
        int(&mut expected, 0x04, v);
    }
    for p in [-1, -1, 0, -1, 0] {
        int(&mut expected, 0x0c, p);
    }
    expected.push(0x0a);
    name(&mut expected, 0x07, "step");
    int(&mut expected, 0x04, 1);
    int(&mut expected, 0x0c, 0);
    int(&mut expected, 0x04, 2);
    int(&mut expected, 0x04, 1);
    int(&mut expected, 0x0c, 0);
    int(&mut expected, 0x0c, 1);
    int(&mut expected, 0x04, 0);
    int(&mut expected, 0x04, 0);
    int(&mut expected, 0x04, 1);
    int(&mut expected, 0x0c, 0);
    expected.push(0x11);
    for part in ["End", "of", "ASM", "History"] {
        name(&mut expected, 0x0e, part);
    }
    name(&mut expected, 0x0d, "Section");
    hand_end(&mut expected);
    assert_eq!(ours, expected);

    let file = SabFile::parse(&ours, Restore::FUSION_HISTORY).unwrap();
    assert!(file.has_history_section() && file.header().has_history());
    assert_eq!(
        (
            file.entity_record_count(),
            file.history_stream_count(),
            file.delta_state_count()
        ),
        (2, 1, 1)
    );
    let index = file.index();
    assert!(index.entity(1).unwrap().type_name().is("history-attrib"));
    let stream = index.history_stream(0).unwrap();
    assert_eq!((stream.section, stream.index), (Section::HistoryStreams, 0));
    assert!(stream.type_name().is("history_stream"));
    let delta = index.delta_state(0).unwrap();
    assert_eq!((delta.section, delta.index), (Section::DeltaStates, 0));
    // Each kind counts from 0 in its own space; out-of-range values resolve to nothing.
    assert!(index.delta_state(1).is_none() && index.history_stream(-1).is_none());
}

#[test]
fn history_records_before_version_seven_name_their_boards_and_bulletins() {
    // Kernel 6.0: full version 60000, legacy magic, `ACIS` markers, three integers in a
    // history stream, and the board and bulletin names inside a delta state.
    let h = Header::fusion("ASM 6.0", "", 1, true).unwrap();
    assert_eq!(
        (h.magic, h.version, h.flags, h.full_version()),
        (Magic::Legacy, 600, 1, 60_000)
    );
    assert_eq!(h.marker_word(), b"ACIS");
    let mut w = Writer::for_header(&h).unwrap();
    write_asmheader(&mut w);
    write_history_attrib(&mut w, 0);
    write_history_section(&mut w, h.marker_word(), 1, 0, 1, false);
    w.end_marker(h.marker_word()).unwrap();
    let old = w.into_inner();
    let file = SabFile::parse(&old, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(file.history_record_count(), 2);
    let fields: Vec<_> = file.index().history_stream(0).unwrap().fields().collect();
    assert_eq!(fields.len(), 7);

    // The modern layout does not fit an old stream, nor the old one a modern stream.
    let mut w = Writer::for_header(&h).unwrap();
    write_asmheader(&mut w);
    write_history_attrib(&mut w, 0);
    write_history_section(&mut w, h.marker_word(), 1, 0, 1, true);
    w.end_marker(h.marker_word()).unwrap();
    // The fourth integer of the modern layout is read where the first pointer belongs.
    assert_eq!(parse_error(&w.into_inner()).0, ErrorKind::MissingInteger);
    let modern = header(true, 1);
    let mut w = Writer::for_header(&modern).unwrap();
    write_asmheader(&mut w);
    write_history_attrib(&mut w, 0);
    write_history_section(&mut w, modern.marker_word(), 1, 0, 1, false);
    w.end_marker(modern.marker_word()).unwrap();
    // A pointer is read where the modern layout's fourth integer belongs.
    assert_eq!(parse_error(&w.into_inner()).0, ErrorKind::MissingInteger);
}

/// A stream with history: `asmheader`, a history attribute, `extra` more entity records
/// written by `before`, the history section written by `section`, then `after`.
fn history_stream_with(
    before: impl FnOnce(&mut Writer),
    section: impl FnOnce(&mut Writer, &[u8]),
    after: impl FnOnce(&mut Writer),
) -> Vec<u8> {
    let h = header(true, 1);
    let mut w = Writer::for_header(&h).unwrap();
    write_asmheader(&mut w);
    write_history_attrib(&mut w, 0);
    before(&mut w);
    w.marker(Marker::BeginHistory, h.marker_word()).unwrap();
    section(&mut w, h.marker_word());
    w.marker(Marker::EndHistory, h.marker_word()).unwrap();
    after(&mut w);
    w.end_marker(h.marker_word()).unwrap();
    w.into_inner()
}

fn body(w: &mut Writer, p: i64) {
    w.record([&b"body"[..]], [Token::Pointer(p)]).unwrap();
}

#[test]
fn entity_pointers_before_the_history_section_stay_below_it() {
    // Records 0 and 1 come before the section, 2 after it: record 1 may not point at 2,
    // record 2 may.
    let bad = history_stream_with(|w| body(w, 3), |_, _| {}, |w| body(w, 0));
    let (kind, offset) = parse_error(&bad);
    assert_eq!(kind, ErrorKind::PointerOutOfRange(3));
    assert_eq!(bad[offset], 0x0c);
    let ok = history_stream_with(|w| body(w, 2), |_, _| {}, |w| body(w, 3));
    let file = SabFile::parse(&ok, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(file.entity_record_count(), 4);
    let bad = history_stream_with(|_| {}, |_, _| {}, |w| body(w, 3));
    assert_eq!(parse_error(&bad).0, ErrorKind::PointerOutOfRange(3));
    // Any negative pointer is null.
    let ok = history_stream_with(|w| body(w, -7), |_, _| {}, |w| body(w, i64::from(i32::MIN)));
    SabFile::parse(&ok, Restore::FUSION_HISTORY).unwrap();
}

#[test]
fn history_records_are_checked_against_their_layouts() {
    let stream = |fields: Vec<Token<'static>>| {
        history_stream_with(
            |_| {},
            move |w, _| w.record([&b"history_stream"[..]], fields).unwrap(),
            |_| {},
        )
    };
    let delta = |fields: Vec<Token<'static>>| {
        history_stream_with(
            |_| {},
            move |w, _| w.record([&b"delta_state"[..]], fields).unwrap(),
            |_| {},
        )
    };
    SabFile::parse(
        &stream(history_stream_fields(1, true)),
        Restore::FUSION_HISTORY,
    )
    .unwrap();
    SabFile::parse(
        &delta(delta_state_fields(0, 0, 1, true)),
        Restore::FUSION_HISTORY,
    )
    .unwrap();

    // A field of the wrong kind or a missing field: the typed read's mismatch.
    let mut f = history_stream_fields(1, true);
    f[0] = Token::Double(1.0);
    assert_eq!(parse_error(&stream(f)).0, ErrorKind::MissingInteger);
    let mut f = history_stream_fields(1, true);
    f.pop();
    assert_eq!(parse_error(&stream(f)).0, ErrorKind::MissingInteger);
    // An extra field is the one token that ends the record; the end-of-record token after
    // it is then no name.
    let mut f = history_stream_fields(1, true);
    f.push(Token::Int(0));
    let bad = stream(f);
    let (kind, offset) = parse_error(&bad);
    assert_eq!((kind, bad[offset]), (ErrorKind::MissingTypeName, 0x11));
    // Any one token ends a history record.
    let mut tail = history_stream_with(
        |_| {},
        |w, _| {
            w.type_name([&b"history_stream"[..]]).unwrap();
            w.tokens(history_stream_fields(1, true)).unwrap();
            w.token(&Token::Str("AB".into())).unwrap();
        },
        |_| {},
    );
    let file = SabFile::parse(&tail, Restore::FUSION_HISTORY).unwrap();
    let r = file.index().history_stream(0).copied().unwrap();
    assert_eq!(r.end_bytes(), b"\x07\x02AB");
    assert_eq!(r.fields().count(), 8);
    assert_eq!(file.to_vec().unwrap(), tail);
    // Data that ends inside that token.
    let at = tail.windows(4).position(|w| w == b"\x07\x02AB").unwrap();
    tail.truncate(at + 3);
    assert_eq!(parse_error(&tail).0, ErrorKind::UnexpectedEof);

    // Delta and stream pointers out of range read as null.
    let mut f = delta_state_fields(0, 0, 1, true);
    f[3] = Token::Pointer(40);
    f[7] = Token::Pointer(9);
    SabFile::parse(&delta(f), Restore::FUSION_HISTORY).unwrap();
    // A logical may be written as an integer; without a name no string follows.
    let mut f = delta_state_fields(0, 0, 1, true);
    f[8] = Token::Int(0);
    f.remove(9);
    SabFile::parse(&delta(f), Restore::FUSION_HISTORY).unwrap();
    // Continuation integers: any non-zero value continues; the board type may be an
    // enumeration.
    let mut f = delta_state_fields(0, 0, 1, true);
    f[10] = Token::Int(-4);
    f[12] = Token::Enum(3);
    f[13] = Token::Int(9);
    SabFile::parse(&delta(f), Restore::FUSION_HISTORY).unwrap();
    // A board belongs to the state that holds it: a problem.
    let mut f = delta_state_fields(0, 0, 1, true);
    f[11] = Token::Pointer(1);
    let bad = delta(f);
    SabFile::parse(&bad, Restore::FUSION_HISTORY).unwrap();
    let (kind, offset) = parse_error_with(&bad, STOPPING);
    assert_eq!(kind.restore_code(), Some(75015));
    assert_eq!(bad[offset], 0x0c);
    // A board state outside the four the kernel defines: a problem.
    let mut f = delta_state_fields(0, 0, 1, true);
    f[12] = Token::Enum(4);
    let bad = delta(f);
    SabFile::parse(&bad, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(
        parse_error_with(&bad, STOPPING).0,
        ErrorKind::Inconsistent("undefined bulletin board state")
    );
    // Bulletin pointers name entity records.
    let f = delta_state_fields(0, 0, 2, true);
    assert_eq!(parse_error(&delta(f)).0, ErrorKind::PointerOutOfRange(2));
    // A negative list count reads pointers until one is missing: the integer mismatch.
    let mut f = delta_state_fields(0, 0, 1, true);
    let n = f.len() - 2;
    f[n] = Token::Int(-1);
    assert_eq!(parse_error(&delta(f)).0, ErrorKind::MissingInteger);
    // Two listed deltas.
    let mut f = delta_state_fields(0, 0, 1, true);
    f[n] = Token::Int(2);
    f.push(Token::Pointer(-1));
    SabFile::parse(&delta(f), Restore::FUSION_HISTORY).unwrap();
}

#[test]
fn a_history_stream_points_to_a_history_attribute() {
    let stream = |p: i64| {
        history_stream_with(
            |_| {},
            move |w, _| {
                w.record([&b"history_stream"[..]], history_stream_fields(p, true))
                    .unwrap();
            },
            |_| {},
        )
    };
    SabFile::parse(&stream(1), Restore::FUSION_HISTORY).unwrap();
    SabFile::parse(&stream(-1), Restore::FUSION_HISTORY).unwrap();
    // Record 0 is the `asmheader`, not a history attribute.
    let bad = stream(0);
    let (kind, offset) = parse_error(&bad);
    assert_eq!(kind, ErrorKind::WrongEntityType(0));
    assert_eq!(kind.restore_code(), Some(65000));
    assert_eq!(bad[offset], 0x0c);
    // Past the two records but inside the kernel's 128-entry array: null.
    SabFile::parse(&stream(2), Restore::FUSION_HISTORY).unwrap();
    SabFile::parse(&stream(127), Restore::FUSION_HISTORY).unwrap();
    assert_eq!(
        parse_error(&stream(128)).0,
        ErrorKind::PointerOutOfRange(128)
    );
}

#[test]
fn the_history_entity_array_doubles_as_records_are_read() {
    // 128 entity records: the array has grown to 256.
    let bytes = |p: i64| {
        history_stream_with(
            |w| {
                for _ in 0..126 {
                    body(w, -1);
                }
            },
            move |w, _| {
                w.record([&b"history_stream"[..]], history_stream_fields(p, true))
                    .unwrap();
            },
            |_| {},
        )
    };
    SabFile::parse(&bytes(255), Restore::FUSION_HISTORY).unwrap();
    assert_eq!(
        parse_error(&bytes(256)).0,
        ErrorKind::PointerOutOfRange(256)
    );
}

#[test]
fn other_names_in_the_history_section_are_skipped() {
    let bytes = history_stream_with(
        |_| {},
        |w, word| {
            w.type_name([&b"bulletin"[..]]).unwrap();
            w.type_name(cw_sab::record::end_marker_parts(word)).unwrap();
            w.marker(Marker::BeginHistory, word).unwrap();
            w.record([&b"history_stream"[..]], history_stream_fields(1, true))
                .unwrap();
        },
        |_| {},
    );
    let file = SabFile::parse(&bytes, Restore::FUSION_HISTORY).unwrap();
    let skipped: Vec<String> = file
        .items()
        .filter_map(|i| match i.unwrap() {
            Item::Skipped(name, _) => Some(name.to_string()),
            _ => None,
        })
        .collect();
    assert_eq!(
        skipped,
        ["bulletin", "End-of-ASM-data", "Begin-of-ASM-History-Data"]
    );
    assert_eq!(file.history_record_count(), 1);
    assert_eq!(file.to_vec().unwrap(), bytes);

    // A skipped name is read alone: the next name read meets the field after it.
    let bad = history_stream_with(
        |_| {},
        |w, _| w.record([&b"bulletin"[..]], [Token::Int(1)]).unwrap(),
        |_| {},
    );
    let (kind, offset) = parse_error(&bad);
    assert_eq!((kind, bad[offset]), (ErrorKind::MissingTypeName, 0x04));
}

/// A stream with an `asmheader`, then `body` records with the given fields, then whatever
/// `tail` writes, then the end marker.
fn stream(format: Format, bodies: &[&[Token<'_>]], tail: impl FnOnce(&mut Writer)) -> Vec<u8> {
    let h = Header {
        magic: Magic::for_format(format),
        format,
        ..header(false, 1)
    };
    let mut w = Writer::for_header(&h).unwrap();
    write_asmheader(&mut w);
    for fields in bodies {
        // Raw tokens: the writer does not check structure, so malformed streams can be built.
        w.type_name([&b"body"[..]]).unwrap();
        w.tokens(fields.iter().copied()).unwrap();
        w.token(&Token::EndRecord).unwrap();
    }
    tail(&mut w);
    w.end_marker(h.marker_word()).unwrap();
    w.into_inner()
}

fn parse_error(bytes: &[u8]) -> (ErrorKind, usize) {
    parse_error_with(bytes, Restore::FUSION_HISTORY)
}

fn parse_error_with(bytes: &[u8], restore: Restore) -> (ErrorKind, usize) {
    let e = SabFile::parse(bytes, restore).unwrap_err();
    (e.kind, e.offset)
}

/// A restore with history that stops on problems.
const STOPPING: Restore = Restore {
    history: true,
    problems: Problems::Stop,
};

#[test]
fn subtypes_in_records_are_read_as_the_kernels_tagged_list() {
    use Token::{Ident, Int, SubtypeClose, SubtypeOpen};
    // A close before any subtype has opened in the record is data like any other token.
    let unmatched = stream(Format::LE4, &[&[SubtypeClose]], |_| {});
    let file = SabFile::parse(&unmatched, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(file.to_vec().unwrap(), unmatched);

    // A subtype opens with its name, read like a record's name: anything else is the
    // integer mismatch.
    let bad = stream(Format::LE4, &[&[SubtypeOpen, Int(1)]], |_| {});
    let (kind, offset) = parse_error(&bad);
    assert_eq!(kind, ErrorKind::MissingTypeName);
    assert_eq!(kind.restore_code(), Some(75005));
    assert_eq!(bad[offset], 0x04);

    // A name starting with `null` stands for no subtype; the byte after it closes it,
    // whatever it is.
    let null = stream(
        Format::LE4,
        &[&[SubtypeOpen, Ident(b"nullbs"), Token::Bool(true), Int(3)]],
        |_| {},
    );
    let file = SabFile::parse(&null, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(file.entity_record_count(), 2);

    // `ref` names a subtype read before in the restore; none has been here.
    let dangling = stream(
        Format::LE4,
        &[&[SubtypeOpen, Ident(b"ref"), Int(0), SubtypeClose]],
        |_| {},
    );
    let kind = parse_error(&dangling).0;
    assert_eq!(kind, ErrorKind::UnknownSubtype(0));
    assert_eq!(kind.restore_code(), Some(65011));

    // An unknown subtype's data is a tagged list of its own, in which its close is data:
    // it runs to the end of the record, and the record's list then reads on into the next
    // record. The unknown subtype takes slot 0, which a later `ref` may name.
    let unknown = stream(
        Format::LE4,
        &[
            &[SubtypeOpen, Ident(b"my_data"), Int(1), SubtypeClose],
            &[Int(2)],
            &[SubtypeOpen, Ident(b"ref"), Int(0), SubtypeClose],
        ],
        |_| {},
    );
    let file = SabFile::parse(&unknown, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(file.entity_record_count(), 3);
    assert_eq!(file.to_vec().unwrap(), unknown);

    // After a subtype the record's list ends at the next close, not at its end token: what
    // follows is read as the next record's name.
    let early = stream(
        Format::LE4,
        &[&[
            SubtypeOpen,
            Ident(b"null_law"),
            SubtypeClose,
            SubtypeClose,
            Int(4),
        ]],
        |_| {},
    );
    assert_eq!(parse_error(&early).0, ErrorKind::MissingTypeName);

    // A byte that is no token tag ends a record, like the end-of-record token.
    let mut odd = stream(Format::LE4, &[&[Int(7)]], |_| {});
    let end = odd
        .windows(6)
        .position(|w| w == [0x04, 7, 0, 0, 0, 0x11])
        .unwrap()
        + 5;
    odd[end] = 0x42;
    let file = SabFile::parse(&odd, Restore::FUSION_HISTORY).unwrap();
    let body = file.records().nth(1).unwrap();
    assert_eq!(body.bytes().last(), Some(&0x42));
    assert_eq!(file.to_vec().unwrap(), odd);
}

#[test]
fn history_markers_and_records_keep_their_places() {
    let word = b"ASM";
    let cases: [&dyn Fn(&mut Writer); 4] = [
        // The section is never closed: the end marker inside it is skipped, then the data ends.
        &|w| w.marker(Marker::BeginHistory, word).unwrap(),
        &|w| w.marker(Marker::EndHistory, word).unwrap(),
        &|w| {
            w.record([&b"history_stream"[..]], history_stream_fields(-1, true))
                .unwrap();
        },
        &|w| {
            w.record([&b"delta_state"[..]], delta_state_fields(0, -1, -1, true))
                .unwrap();
        },
    ];
    for (i, tail) in cases.into_iter().enumerate() {
        let bad = stream(Format::LE4, &[], tail);
        let kind = parse_error(&bad).0;
        if i == 0 {
            assert_eq!(kind, ErrorKind::UnexpectedEof);
        } else {
            // Outside the section these are records of unknown types: stopping, that is the
            // error; carrying on, the pointer every entity starts with is missing.
            assert_eq!(kind, ErrorKind::MissingInteger, "{i}");
            assert_eq!(
                parse_error_with(&bad, STOPPING).0,
                ErrorKind::UnknownEntityType,
                "{i}"
            );
        }
    }
    // A second section is never read: reading stops at its marker and the rest is ignored.
    let two = stream(Format::LE4, &[], |w| {
        for _ in 0..2 {
            w.marker(Marker::BeginHistory, word).unwrap();
            w.marker(Marker::EndHistory, word).unwrap();
        }
        w.raw(b"\xff\xff anything");
    });
    let file = SabFile::parse(&two, Restore::FUSION_HISTORY).unwrap();
    let second = file.end_marker_offset();
    assert_eq!(second, None);
    let StreamEnd::Stop(at) = file.end() else {
        panic!("no stop")
    };
    assert_eq!(&two[at..at + 7], b"\x0e\x05Begin");
    assert_eq!(file.ignored_tail(), &two[at..]);
    assert_eq!(file.to_vec().unwrap(), two);
}

#[test]
fn a_record_count_ends_the_stream() {
    let counted = |count: i64, history: bool, bodies: usize| {
        let h = Header {
            record_count: count,
            ..header(history, 1)
        };
        let mut w = Writer::for_header(&h).unwrap();
        write_asmheader(&mut w);
        write_history_attrib(&mut w, 0);
        if history {
            write_history_section(&mut w, h.marker_word(), 1, 0, 1, true);
        }
        for _ in 0..bodies {
            body(&mut w, 0);
        }
        w.raw(b"ignored");
        w.into_inner()
    };
    // Two records before the section, the section, one after: the count is 3.
    let bytes = counted(3, true, 1);
    let file = SabFile::parse(&bytes, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(file.entity_record_count(), 3);
    assert_eq!(file.history_record_count(), 2);
    assert_eq!(file.ignored_tail(), b"ignored");
    assert_eq!(file.to_vec().unwrap(), bytes);
    // Reached at the begin marker: the section is not read.
    let at_marker = counted(2, true, 0);
    let file = SabFile::parse(&at_marker, Restore::FUSION_HISTORY).unwrap();
    assert!(!file.has_history_section());
    assert_eq!(file.history_record_count(), 0);
    // The array is exactly the count: a history stream pointing past it fails.
    let h = Header {
        record_count: 3,
        ..header(true, 1)
    };
    let mut w = Writer::for_header(&h).unwrap();
    write_asmheader(&mut w);
    write_history_attrib(&mut w, 0);
    w.marker(Marker::BeginHistory, h.marker_word()).unwrap();
    w.record([&b"history_stream"[..]], history_stream_fields(3, true))
        .unwrap();
    w.marker(Marker::EndHistory, h.marker_word()).unwrap();
    body(&mut w, 0);
    assert_eq!(
        parse_error(&w.into_inner()).0,
        ErrorKind::PointerOutOfRange(3)
    );
    // The end marker is not recognised before the count is reached.
    let h = Header {
        record_count: 5,
        ..header(false, 1)
    };
    let mut w = Writer::for_header(&h).unwrap();
    write_asmheader(&mut w);
    w.end_marker(h.marker_word()).unwrap();
    // Its name is then of an unknown type: stopping, that is the error; carrying on, the
    // pointer every entity starts with is missing.
    let bad = w.into_inner();
    assert_eq!(parse_error(&bad).0, ErrorKind::UnexpectedEof);
    assert_eq!(
        parse_error_with(&bad, STOPPING).0,
        ErrorKind::UnknownEntityType
    );
    // Data that ends before the count is reached.
    let short = counted(9, false, 1);
    assert_eq!(parse_error(&short).0, ErrorKind::MissingTypeName);
}

#[test]
fn entity_pointers_must_name_an_entity_record() {
    for format in [Format::LE4, Format::LE8] {
        // Records 0 (asmheader), 1 and 2: forward and backward references are fine.
        let ok = stream(
            format,
            &[
                &[Token::Pointer(2)],
                &[Token::Pointer(-1), Token::Pointer(0)],
            ],
            |_| {},
        );
        SabFile::parse(&ok, Restore::FUSION_HISTORY).unwrap();

        let bad = stream(
            format,
            &[&[Token::Pointer(1)], &[Token::Pointer(3)]],
            |_| {},
        );
        let (kind, offset) = parse_error(&bad);
        assert_eq!(kind, ErrorKind::PointerOutOfRange(3));
        assert_eq!(bad[offset], 0x0c);

        // Every negative pointer is null.
        let ok = stream(format, &[&[Token::Pointer(-2)]], |_| {});
        SabFile::parse(&ok, Restore::FUSION_HISTORY).unwrap();
    }
    // Integers and enumerations are not pointers.
    let ok = stream(Format::LE4, &[&[Token::Int(99), Token::Enum(-5)]], |_| {});
    SabFile::parse(&ok, Restore::FUSION_HISTORY).unwrap();
}

#[test]
fn failed_records_and_names_write_nothing() {
    let mut w = Writer::new(Format::LE4);
    w.token(&Token::Bool(true)).unwrap();
    let e = w
        .record(
            [&b"body"[..]],
            [Token::Int(1), Token::EndRecord, Token::Int(2)],
        )
        .unwrap_err();
    assert!(matches!(e.kind, ErrorKind::Misplaced(_)));
    let long = [b'x'; 300];
    w.record([&b"body"[..]], [Token::Int(1), Token::Ident(&long)])
        .unwrap_err();
    w.record([&b"body"[..]], [Token::Int(1 << 40)]).unwrap_err();
    w.type_name([&b"ATTRIB_CUSTOM"[..], &long]).unwrap_err();
    w.record([&b"ok"[..], &long[..]], [Token::Int(1)])
        .unwrap_err();
    assert_eq!(w.as_bytes(), [0x0a]);
}

#[test]
fn copied_records_must_match_the_writer_format() {
    let wide = stream(Format::LE8, &[&[Token::Pointer(0)]], |_| {});
    let file = SabFile::parse(&wide, Restore::FUSION_HISTORY).unwrap();
    let mut narrow = Writer::new(Format::LE4);
    let mut big = Writer::new(Format::new(8, cw_sab::Endian::Big).unwrap());
    let mut same = Writer::new(Format::LE8);
    for item in file.items() {
        let item = item.unwrap();
        if let Item::Record(_) = item {
            assert!(matches!(
                narrow.item(&item, b"ASM").unwrap_err().kind,
                ErrorKind::Misplaced(_)
            ));
            assert!(big.item(&item, b"ASM").is_err());
        }
        same.item(&item, b"ASM").unwrap();
    }
    assert!(narrow.is_empty() && big.is_empty());
    assert_eq!(same.as_bytes(), &wide[file.body_offset()..]);
}

#[test]
fn header_helpers_do_not_panic() {
    // A magic fixing another format than the header's.
    let bad = Header {
        magic: Magic::Asm(b'9'),
        ..header(false, 1)
    };
    assert_eq!(
        Writer::for_header(&bad).unwrap_err().kind,
        ErrorKind::BadMagic
    );

    let mut h = header(false, 1);
    h.version = i64::MAX;
    assert_eq!(h.full_version(), i64::MAX);
    h.version = i64::MIN;
    assert_eq!(h.full_version(), i64::MIN);
    h.version = 22600;
    assert_eq!(h.full_version(), 2_260_002);
}

#[test]
fn new_headers_take_their_version_from_the_kernel() {
    assert_eq!(version_for_kernel(b"ASM 227.3.1.65535 NT"), Ok(22700));
    assert_eq!(version_for_kernel(b"ASM 226.3.0.65535 OSX"), Ok(22600));
    assert_eq!(version_for_kernel(b"ASM 229.10.0.65535 NT"), Ok(22900));
    assert_eq!(version_for_kernel(b"ASM 7.0"), Ok(700));
    for odd in [
        &b""[..],
        b"ASM",
        b"ASM .1",
        b"ACIS 227.0",
        b"ASM 227",
        b"ASM 99999999999.1",
    ] {
        assert_eq!(
            version_for_kernel(odd).unwrap_err().kind,
            ErrorKind::BadKernelVersion,
            "{}",
            odd.escape_ascii()
        );
    }
    // Kernels the kernel cannot save for.
    for (kernel, version) in [("ASM 233.0", 23300), ("ASM 9.0", 900), ("ASM 1.0", 100)] {
        assert_eq!(
            version_for_kernel(kernel.as_bytes()).unwrap_err().kind,
            ErrorKind::UnsupportedVersion(version)
        );
        assert!(Header::fusion(kernel, "", 1, false).is_err());
    }
    let h = Header::fusion("ASM 226.3.0.65535 OSX", "", 1, true).unwrap();
    assert_eq!((h.version, h.units, h.flags), (22600, 30.0, 5));
}

#[test]
fn records_of_unknown_types_stop_the_restore_or_are_read_past() {
    // Records: 0 `asmheader`, 1 of an unknown type (its pointers are never resolved), 2 a
    // body pointing at it.
    let bytes = stream(Format::LE4, &[], |w| {
        w.record(
            [&b"mystery"[..]],
            [Token::Pointer(99), Token::Int(5), Token::Pointer(77)],
        )
        .unwrap();
        body(w, 1);
    });
    let file = SabFile::parse(&bytes, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(file.entity_record_count(), 3);
    let discarded: Vec<_> = file
        .items()
        .filter_map(|i| match i.unwrap() {
            Item::Discarded(r) => Some((r.section, r.index, r.is_restored())),
            _ => None,
        })
        .collect();
    assert_eq!(discarded, [(Section::Entities, 1, false)]);
    let index = file.index();
    assert!(index.entity(1).is_none());
    assert!(index.entity(2).unwrap().type_name().is("body"));
    assert_eq!(file.records().count(), 2);
    assert_eq!(file.to_vec().unwrap(), bytes);
    // Stopping on problems, the unknown type is the error, at its name.
    let (kind, offset) = parse_error_with(&bytes, STOPPING);
    assert_eq!(kind, ErrorKind::UnknownEntityType);
    assert_eq!(kind.restore_code(), Some(65010));
    assert_eq!(&bytes[offset..offset + 9], b"\x0d\x07mystery");
    // Read past, it must still start with the pointer and integer every entity starts with.
    let bad = stream(Format::LE4, &[], |w| {
        w.record([&b"mystery"[..]], [Token::Int(5)]).unwrap();
    });
    assert_eq!(parse_error(&bad).0, ErrorKind::MissingInteger);
    // Only the last part names the base type: unknown leading parts are no problem.
    let derived = stream(Format::LE4, &[], |w| {
        w.record([&b"mystery"[..], b"body"], [Token::Pointer(-1)])
            .unwrap();
    });
    let file = SabFile::parse(&derived, STOPPING).unwrap();
    assert_eq!(file.records().count(), 2);
}

#[test]
fn without_history_the_section_and_what_follows_it_are_read_past() {
    let bytes = history_stream_with(
        |_| {},
        |w, _| {
            w.record([&b"history_stream"[..]], history_stream_fields(1, true))
                .unwrap();
            w.record([&b"delta_state"[..]], delta_state_fields(0, 0, 1, true))
                .unwrap();
        },
        // Never resolved without history.
        |w| body(w, 99),
    );
    let file = SabFile::parse(&bytes, Restore::FUSION_BODY).unwrap();
    assert!(file.has_history_section());
    assert_eq!(file.entity_record_count(), 2);
    assert_eq!(file.history_record_count(), 0);
    let unread: Vec<String> = file
        .items()
        .filter_map(|i| match i.unwrap() {
            Item::Discarded(r) if r.section == Section::Unread => Some(r.type_name().to_string()),
            _ => None,
        })
        .collect();
    assert_eq!(unread, ["history_stream", "delta_state", "body"]);
    assert_eq!(file.to_vec().unwrap(), bytes);
    // With history the record after the section is resolved.
    assert_eq!(parse_error(&bytes).0, ErrorKind::PointerOutOfRange(99));

    // The records before the section are resolved before anything after its marker is read.
    let bad = history_stream_with(|w| body(w, 5), |w, _| w.raw(b"\x0d\x01x\x04\x01"), |_| {});
    assert_eq!(
        parse_error_with(&bad, Restore::FUSION_BODY).0,
        ErrorKind::PointerOutOfRange(5)
    );
    // A begin marker in the section has no fields of its own: reading past it takes the
    // next record's tokens with it.
    let swallowed = history_stream_with(
        |_| {},
        |w, word| {
            w.marker(Marker::BeginHistory, word).unwrap();
            w.record([&b"history_stream"[..]], history_stream_fields(1, true))
                .unwrap();
        },
        |_| {},
    );
    let file = SabFile::parse(&swallowed, Restore::FUSION_BODY).unwrap();
    let unread: Vec<String> = file
        .items()
        .filter_map(|i| match i.unwrap() {
            Item::Discarded(r) => Some(r.type_name().to_string()),
            _ => None,
        })
        .collect();
    assert_eq!(unread, ["Begin-of-ASM-History-Data"]);
}

/// The fields of `delta_state` record `index` (see `delta_state_fields`) heading a ring of
/// partners when `ring`, with first link `first` and third link `third`.
fn delta_fields(index: i64, ring: bool, first: i64, third: i64) -> Vec<Token<'static>> {
    let mut f = delta_state_fields(index, -1, 1, true);
    f[1] = Token::Int(i64::from(ring));
    f[3] = Token::Pointer(first);
    f[5] = Token::Pointer(third);
    f
}

fn deltas(fields: Vec<Vec<Token<'static>>>) -> Vec<u8> {
    history_stream_with(
        |_| {},
        move |w, _| {
            w.record([&b"history_stream"[..]], history_stream_fields(1, true))
                .unwrap();
            for f in fields {
                w.record([&b"delta_state"[..]], f).unwrap();
            }
        },
        |_| {},
    )
}

#[test]
fn rings_of_partner_states_close() {
    // A state whose third link is itself, and two states linking each other with the same
    // (null) first link.
    SabFile::parse(&deltas(vec![delta_fields(0, true, -1, 0)]), STOPPING).unwrap();
    SabFile::parse(
        &deltas(vec![
            delta_fields(0, true, -1, 1),
            delta_fields(1, false, -1, 0),
        ]),
        STOPPING,
    )
    .unwrap();
    // A third link to nothing, a partner with another first link, a partner met twice: the
    // history is broken whatever the restore does with problems.
    for bad in [
        deltas(vec![delta_fields(0, true, -1, -1)]),
        deltas(vec![
            delta_fields(0, true, -1, 1),
            delta_fields(1, false, 0, 0),
        ]),
        deltas(vec![
            delta_fields(0, true, -1, 1),
            delta_fields(1, false, -1, 1),
        ]),
    ] {
        let kind = parse_error(&bad).0;
        assert_eq!(kind, ErrorKind::BrokenHistory);
        assert_eq!(kind.restore_code(), Some(81004));
    }
}

#[test]
fn bulletins_link_entities_of_one_type_and_one_history() {
    let section = |old: i64, new: i64, second_stream: Option<i64>| {
        history_stream_with(
            |_| {},
            move |w, _| {
                for _ in 0..2 {
                    w.record([&b"history_stream"[..]], history_stream_fields(1, true))
                        .unwrap();
                }
                w.record([&b"delta_state"[..]], delta_state_fields(0, old, new, true))
                    .unwrap();
                if let Some(stream) = second_stream {
                    let mut f = delta_state_fields(1, -1, new, true);
                    f[7] = Token::Pointer(stream);
                    w.record([&b"delta_state"[..]], f).unwrap();
                }
            },
            |_| {},
        )
    };
    // One entity changed into itself: one type, one history.
    SabFile::parse(&section(1, 1, Some(0)), STOPPING).unwrap();
    // Old and new entities of different types: a problem.
    let mixed = section(0, 1, None);
    SabFile::parse(&mixed, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(
        parse_error_with(&mixed, STOPPING).0,
        ErrorKind::Inconsistent("bulletin links entities of different types")
    );
    // An entity in bulletins of two history streams (or of one and of none): a problem.
    for other in [1, -1] {
        let two = section(-1, 1, Some(other));
        SabFile::parse(&two, Restore::FUSION_HISTORY).unwrap();
        assert_eq!(
            parse_error_with(&two, STOPPING).0,
            ErrorKind::Inconsistent("entity in the bulletins of two histories")
        );
    }
}

#[test]
fn a_file_is_restored_stream_after_stream() {
    let one = stream(Format::LE4, &[&[Token::Pointer(-1)]], |_| {});
    let mut two = one.clone();
    two.extend_from_slice(&one);
    let files = SabFile::parse_all(&two, Restore::FUSION_BODY).unwrap();
    assert_eq!(files.len(), 2);
    assert_eq!(files[0].ignored_tail(), &one[..]);
    // Each stream numbers its records from 0.
    assert!(
        files[1]
            .index()
            .entity(0)
            .unwrap()
            .type_name()
            .is("asmheader")
    );
    // Nothing after a stream ends the list.
    assert_eq!(
        SabFile::parse_all(&one, Restore::FUSION_BODY)
            .unwrap()
            .len(),
        1
    );
    // Bytes after a stream that are no stream end the list.
    let mut tail = one.clone();
    tail.extend_from_slice(b"no stream");
    assert_eq!(
        SabFile::parse_all(&tail, Restore::FUSION_BODY)
            .unwrap()
            .len(),
        1
    );
    // A second stream that fails is dropped.
    let mut broken = one.clone();
    broken.extend_from_slice(&one[..one.len() - 3]);
    assert_eq!(
        SabFile::parse_all(&broken, Restore::FUSION_BODY)
            .unwrap()
            .len(),
        1
    );
    // The first must succeed.
    assert!(SabFile::parse_all(b"no stream", Restore::FUSION_BODY).is_err());
}

#[test]
fn record_fields_are_read_with_the_restore_problem_choice() {
    let fields = [Token::Pointer(-1), Token::Int(0), Token::Double(f64::NAN)];
    let bytes = stream(Format::LE4, &[&fields], |_| {});
    // Carrying on, the record is kept and its fields read back with the NaN in them.
    let file = SabFile::parse(&bytes, Restore::FUSION_HISTORY).unwrap();
    let body = file.records().nth(1).unwrap();
    let read: Vec<_> = body.fields().map(Result::unwrap).collect();
    assert_eq!(read.len(), 3);
    assert!(matches!(read[2], Token::Double(v) if v.is_nan()));
    // Stopping on problems, the same stream fails at the double.
    let (kind, _) = parse_error_with(&bytes, STOPPING);
    assert!(matches!(kind, ErrorKind::Inconsistent(_)), "{kind:?}");
}

#[test]
fn type_names_are_read_as_their_joined_text() {
    // Each name is restored as a `face` when problems stop the restore: the kernel joins the
    // parts with `-`, ends the text at the first zero byte, and takes the last segment.
    for parts in [
        &[&b"x-face"[..]][..],
        &[&b"face\0zz"[..]],
        &[&b"foo"[..], b"face"],
        &[&b"foo"[..], b"bar", b"face"],
        &[&b"face\0"[..], b"zz"],
    ] {
        let bytes = stream(Format::LE4, &[], |w| {
            w.record(parts.iter().copied(), [Token::Pointer(-1)])
                .unwrap();
        });
        let file = SabFile::parse(&bytes, STOPPING).unwrap();
        let r = file.records().nth(1).unwrap();
        assert_eq!(r.type_name().base(), b"face", "{parts:?}");
        assert!(r.is_restored());
    }
    // A zero byte in a leading part ends the whole text there.
    let bytes = stream(Format::LE4, &[], |w| {
        w.record([&b"fa\0ce"[..], b"zz"], [Token::Pointer(-1)])
            .unwrap();
    });
    assert_eq!(
        parse_error_with(&bytes, STOPPING).0,
        ErrorKind::UnknownEntityType
    );
    // A whole name in one token is a marker too.
    let mut bytes = stream(Format::LE4, &[], |w| {
        w.type_name([&b"End-of-ASM-data"[..]]).unwrap();
    });
    let file = SabFile::parse(&bytes, STOPPING).unwrap();
    let end = file.end_marker_offset().unwrap();
    assert_eq!(&bytes[end..end + 2], &[0x0D, 15]);
    assert!(!file.ignored_tail().is_empty());
    bytes.truncate(end + 17);
    assert_eq!(
        SabFile::parse(&bytes, STOPPING)
            .unwrap()
            .end_marker_offset(),
        Some(end)
    );
}

#[test]
fn every_root_type_is_restored_by_its_name() {
    for name in cw_sab::restore::ROOT_TYPES {
        let bytes = stream(Format::LE4, &[], |w| {
            w.record([name.as_bytes()], [Token::Pointer(-1), Token::Int(0)])
                .unwrap();
        });
        let file = SabFile::parse(&bytes, STOPPING).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        assert!(file.records().nth(1).unwrap().type_name().is(name));
    }
}

#[test]
fn streams_are_copied_back_exactly_even_where_typed_reads_accept_more() {
    // A typed integer also takes a string tag carrying only the value: here the first
    // integer of a `delta_state` record, -5 as a 2-byte length. Read as whole tokens, those
    // bytes would open a string that swallows what follows.
    let bytes = history_stream_with(
        |_| {},
        |w, _| {
            w.type_name([&b"delta_state"[..]]).unwrap();
            w.raw(&[0x08, 0xfb, 0xff]);
            w.tokens(delta_state_fields(0, 0, 1, true).into_iter().skip(1))
                .unwrap();
            w.token(&Token::EndRecord).unwrap();
        },
        |_| {},
    );
    let file = SabFile::parse(&bytes, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(file.delta_state_count(), 1);
    assert!(file.tokens().any(|t| t.is_err()));
    assert_eq!(file.to_vec().unwrap(), bytes);
    // A marker spelled as one name token is copied as read too.
    let h = header(false, 1);
    let mut w = Writer::for_header(&h).unwrap();
    write_asmheader(&mut w);
    w.type_name([&b"End-of-ASM-data"[..]]).unwrap();
    let bytes = w.into_inner();
    let file = SabFile::parse(&bytes, STOPPING).unwrap();
    assert!(file.end_marker_offset().is_some());
    assert_eq!(file.to_vec().unwrap(), bytes);
}
