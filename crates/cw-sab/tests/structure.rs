//! Stream structure the reader enforces, the writer's all-or-nothing records, and new bodies
//! checked byte for byte against streams written out by hand.

use cw_sab::header::version_for_kernel;
use cw_sab::{ErrorKind, Format, Header, Item, Magic, Marker, SabFile, Token, Writer};

const KERNEL: &str = "ASM 227.3.1.65535 NT";
const DATE: &str = "Sun Dec 20 18:30:00 2026";

fn header(history: bool, entities: i64) -> Header<'static> {
    Header::fusion(KERNEL, DATE, entities, history)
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
    for s in ["Autodesk Neutron", KERNEL, DATE] {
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
    w.end_marker(h.magic).unwrap();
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

    let file = SabFile::parse(&ours).unwrap();
    assert_eq!(file.entity_record_count(), 2);
    assert!(!file.has_history_section());
}

#[test]
fn new_history_body_matches_hand_written_bytes() {
    let h = header(true, 1);
    assert_eq!((h.flags, h.units), (5, 30.0));
    let mut w = Writer::for_header(&h).unwrap();
    write_asmheader(&mut w);
    w.record([&b"ATTRIB_CUSTOM"[..], b"attrib"], [Token::Pointer(0)])
        .unwrap();
    w.marker(Marker::BeginHistory, h.magic).unwrap();
    w.record(
        [&b"history_stream"[..]],
        [
            Token::Int(7),
            Token::Pointer(5),
            Token::SubtypeOpen,
            Token::Enum(2),
            Token::SubtypeClose,
        ],
    )
    .unwrap();
    w.marker(Marker::EndHistory, h.magic).unwrap();
    w.end_marker(h.magic).unwrap();
    let ours = w.into_inner();

    let mut expected = Vec::new();
    hand_header(&mut expected, 1, 5, 30.0);
    hand_asmheader(&mut expected);
    name(&mut expected, 0x0e, "ATTRIB_CUSTOM");
    name(&mut expected, 0x0d, "attrib");
    int(&mut expected, 0x0c, 0);
    expected.push(0x11);
    for part in ["Begin", "of", "ASM", "History"] {
        name(&mut expected, 0x0e, part);
    }
    name(&mut expected, 0x0d, "Data");
    name(&mut expected, 0x0d, "history_stream");
    int(&mut expected, 0x04, 7);
    int(&mut expected, 0x0c, 5);
    expected.push(0x0f);
    int(&mut expected, 0x15, 2);
    expected.push(0x10);
    expected.push(0x11);
    for part in ["End", "of", "ASM", "History"] {
        name(&mut expected, 0x0e, part);
    }
    name(&mut expected, 0x0d, "Section");
    hand_end(&mut expected);
    assert_eq!(ours, expected);

    // The history record's pointer is outside the entity space, which only entity records
    // are held to.
    let file = SabFile::parse(&ours).unwrap();
    assert!(file.has_history_section() && file.header().has_history());
    assert_eq!(
        (file.entity_record_count(), file.history_record_count()),
        (2, 1)
    );
    let index = file.index();
    assert!(
        index
            .entity(1)
            .unwrap()
            .type_name()
            .is("ATTRIB_CUSTOM-attrib")
    );
    assert!(index.history(0).unwrap().type_name().is("history_stream"));
}

/// A stream with an `asmheader`, then `body` records with the given fields, then whatever
/// `tail` writes, then the end marker.
fn stream(format: Format, bodies: &[&[Token<'_>]], tail: impl FnOnce(&mut Writer)) -> Vec<u8> {
    let h = Header {
        magic: Magic::for_format(format),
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
    w.end_marker(h.magic).unwrap();
    w.into_inner()
}

fn parse_error(bytes: &[u8]) -> (ErrorKind, usize) {
    let e = SabFile::parse(bytes).unwrap_err();
    (e.kind, e.offset)
}

#[test]
fn subtype_blocks_must_balance_inside_a_record() {
    let ok = stream(
        Format::LE4,
        &[&[
            Token::SubtypeOpen,
            Token::SubtypeOpen,
            Token::SubtypeClose,
            Token::SubtypeClose,
        ]],
        |_| {},
    );
    SabFile::parse(&ok).unwrap();

    let bad = stream(Format::LE4, &[&[Token::SubtypeClose]], |_| {});
    let (kind, offset) = parse_error(&bad);
    assert!(matches!(kind, ErrorKind::Misplaced(_)));
    assert_eq!(bad[offset], 0x10);

    let bad = stream(Format::LE4, &[&[Token::SubtypeOpen, Token::Int(1)]], |_| {});
    let (kind, offset) = parse_error(&bad);
    assert!(matches!(kind, ErrorKind::Misplaced(_)));
    assert_eq!(bad[offset], 0x11);
}

#[test]
fn history_markers_must_alternate() {
    let magic = Magic::ASM4;
    let cases: [&dyn Fn(&mut Writer); 3] = [
        &|w| {
            w.marker(Marker::BeginHistory, magic).unwrap();
            w.marker(Marker::BeginHistory, magic).unwrap();
        },
        &|w| w.marker(Marker::EndHistory, magic).unwrap(),
        &|w| w.marker(Marker::BeginHistory, magic).unwrap(),
    ];
    for tail in cases {
        let bad = stream(Format::LE4, &[], tail);
        assert!(matches!(parse_error(&bad).0, ErrorKind::Misplaced(_)));
    }
    // Two sections one after the other are fine.
    let ok = stream(Format::LE4, &[], |w| {
        for _ in 0..2 {
            w.marker(Marker::BeginHistory, magic).unwrap();
            w.marker(Marker::EndHistory, magic).unwrap();
        }
    });
    SabFile::parse(&ok).unwrap();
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
        SabFile::parse(&ok).unwrap();

        let bad = stream(
            format,
            &[&[Token::Pointer(1)], &[Token::Pointer(3)]],
            |_| {},
        );
        let (kind, offset) = parse_error(&bad);
        assert_eq!(kind, ErrorKind::PointerOutOfRange(3));
        assert_eq!(bad[offset], 0x0c);

        let bad = stream(format, &[&[Token::Pointer(-2)]], |_| {});
        assert_eq!(parse_error(&bad).0, ErrorKind::PointerOutOfRange(-2));
    }
    let wide = stream(Format::LE8, &[&[Token::Pointer(1 << 40)]], |_| {});
    assert_eq!(parse_error(&wide).0, ErrorKind::PointerOutOfRange(1 << 40));
    // Integers and enumerations are not pointers.
    let ok = stream(Format::LE4, &[&[Token::Int(99), Token::Enum(-5)]], |_| {});
    SabFile::parse(&ok).unwrap();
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
    let file = SabFile::parse(&wide).unwrap();
    let mut narrow = Writer::new(Format::LE4);
    let mut big = Writer::new(Format::new(8, cw_sab::Endian::Big).unwrap());
    let mut same = Writer::new(Format::LE8);
    for item in file.items() {
        let item = item.unwrap();
        if let Item::Record(_) = item {
            assert!(matches!(
                narrow.item(&item, Magic::ASM4).unwrap_err().kind,
                ErrorKind::Misplaced(_)
            ));
            assert!(big.item(&item, Magic::Asm(b'9')).is_err());
        }
        same.item(&item, Magic::ASM8).unwrap();
    }
    assert!(narrow.is_empty() && big.is_empty());
    assert_eq!(same.as_bytes(), &wide[file.body_offset()..]);
}

#[test]
fn header_helpers_do_not_panic() {
    let bad = Header {
        magic: Magic::Asm(b'7'),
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
    assert_eq!(h.full_version(), i64::MIN + 2);
    h.version = 22600;
    assert_eq!(h.full_version(), 2_260_002);
}

#[test]
fn new_headers_take_their_version_from_the_kernel() {
    assert_eq!(version_for_kernel(b"ASM 227.3.1.65535 NT"), 22700);
    assert_eq!(version_for_kernel(b"ASM 226.3.0.65535 OSX"), 22600);
    assert_eq!(version_for_kernel(b"ASM 9.0"), 900);
    for odd in [
        &b""[..],
        b"ASM",
        b"ASM .1",
        b"ACIS 227.0",
        b"ASM 227",
        b"ASM 99999999999.1",
    ] {
        assert_eq!(version_for_kernel(odd), 22700, "{}", odd.escape_ascii());
    }
    let h = Header::fusion("ASM 226.3.0.65535 OSX", "", 1, true);
    assert_eq!((h.version, h.units, h.flags), (22600, 30.0, 5));
}
