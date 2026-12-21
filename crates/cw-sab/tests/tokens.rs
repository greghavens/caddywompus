//! Token, header and record encoding, and the errors of the reader and writer.

use cw_sab::format::{LEGACY_MAGIC, MAGIC_LEN};
use cw_sab::header::{FUSION_PRODUCT_ID, FUSION_VERSION};
use cw_sab::record::{BEGIN_HISTORY_MARKER, END_HISTORY_MARKER, END_MARKER};
use cw_sab::token::tag;
use cw_sab::{
    Endian, ErrorKind, Format, Header, Item, Magic, Marker, SabFile, Section, Str, StrForm, Token,
    Tokenizer, Writer, encode_token,
};

const BE4: Format = Format::new(4, Endian::Big).unwrap();
const BE8: Format = Format::new(8, Endian::Big).unwrap();
const FORMATS: [Format; 4] = [Format::LE4, BE4, Format::LE8, BE8];

fn encode(token: Token<'_>, format: Format) -> Vec<u8> {
    let mut out = Vec::new();
    encode_token(&token, format, &mut out).unwrap();
    out
}

fn decode_one(bytes: &[u8], format: Format) -> Token<'_> {
    let mut t = Tokenizer::new(bytes, format);
    let token = t.next_token().unwrap().unwrap();
    assert!(t.is_empty(), "token did not consume all of {bytes:02x?}");
    token
}

#[test]
fn every_token_encodes_as_specified_little_endian_4() {
    let f = Format::LE4;
    let cases: Vec<(Token<'_>, Vec<u8>)> = vec![
        (Token::Int(-2), vec![0x04, 0xfe, 0xff, 0xff, 0xff]),
        (Token::Float(1.0), vec![0x05, 0, 0, 0x80, 0x3f]),
        (Token::Double(1.0), vec![0x06, 0, 0, 0, 0, 0, 0, 0xf0, 0x3f]),
        (
            Token::Str(Str {
                form: StrForm::Short,
                bytes: b"ab",
            }),
            vec![0x07, 2, b'a', b'b'],
        ),
        (
            Token::Str(Str {
                form: StrForm::Medium,
                bytes: b"ab",
            }),
            vec![0x08, 2, 0, b'a', b'b'],
        ),
        (Token::Bool(true), vec![0x0a]),
        (Token::Bool(false), vec![0x0b]),
        (Token::Pointer(-1), vec![0x0c, 0xff, 0xff, 0xff, 0xff]),
        (Token::Ident(b"body"), vec![0x0d, 4, b'b', b'o', b'd', b'y']),
        (Token::SubIdent(b"of"), vec![0x0e, 2, b'o', b'f']),
        (Token::SubtypeOpen, vec![0x0f]),
        (Token::SubtypeClose, vec![0x10]),
        (Token::EndRecord, vec![0x11]),
        (
            Token::Str(Str {
                form: StrForm::Long,
                bytes: b"ab",
            }),
            vec![0x12, 2, 0, 0, 0, b'a', b'b'],
        ),
        (Token::Enum(3), vec![0x15, 3, 0, 0, 0]),
    ];
    for (token, bytes) in &cases {
        assert_eq!(&encode(*token, f), bytes, "{token:?}");
        assert_eq!(token.encoded_len(4), bytes.len(), "{token:?}");
        assert!(decode_one(bytes, f).bit_eq(token), "{token:?}");
    }
    for (token, t) in [
        (Token::Position([1.0, 2.0, 3.0]), tag::POSITION),
        (Token::Vector([1.0, 2.0, 3.0]), tag::VECTOR),
    ] {
        let mut bytes = vec![t];
        for v in [1.0f64, 2.0, 3.0] {
            bytes.extend_from_slice(&v.to_le_bytes());
        }
        assert_eq!(encode(token, f), bytes);
        assert_eq!(decode_one(&bytes, f), token);
    }
}

#[test]
fn width_and_byte_order_apply_to_every_number() {
    assert_eq!(
        encode(Token::Int(1), Format::LE8),
        [0x04, 1, 0, 0, 0, 0, 0, 0, 0]
    );
    assert_eq!(encode(Token::Pointer(1), BE4), [0x0c, 0, 0, 0, 1]);
    assert_eq!(
        encode(Token::Enum(-1), BE8),
        [0x15, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff]
    );
    assert_eq!(
        encode(Token::Double(1.0), BE4),
        [0x06, 0x3f, 0xf0, 0, 0, 0, 0, 0, 0]
    );
    assert_eq!(encode(Token::Float(1.0), BE8), [0x05, 0x3f, 0x80, 0, 0]);
    let medium = Token::Str(Str {
        form: StrForm::Medium,
        bytes: b"x",
    });
    assert_eq!(encode(medium, BE4), [0x08, 0, 1, b'x']);
    let long = Token::Str(Str {
        form: StrForm::Long,
        bytes: b"x",
    });
    assert_eq!(encode(long, BE8), [0x12, 0, 0, 0, 1, b'x']);
    // 8-byte integers keep their full range.
    let big = Token::Int(i64::MIN);
    assert_eq!(decode_one(&encode(big, Format::LE8), Format::LE8), big);
}

#[test]
fn doubles_keep_their_bit_patterns() {
    for bits in [
        0x8000_0000_0000_0000u64,
        0x7ff8_0000_0000_0001,
        0xfff0_0000_0000_0000,
        1,
    ] {
        let token = Token::Double(f64::from_bits(bits));
        for f in FORMATS {
            let bytes = encode(token, f);
            let back = decode_one(&bytes, f);
            assert!(back.bit_eq(&token), "{bits:x}");
            assert_eq!(encode(back, f), bytes);
        }
    }
}

#[test]
fn magic_strings() {
    for (bytes, width, endian) in [
        (b"ASM BinaryFile4", 4, Endian::Little),
        (b"ASM BinaryFile5", 4, Endian::Big),
        (b"ASM BinaryFile8", 8, Endian::Little),
        (b"ASM BinaryFile9", 8, Endian::Big),
    ] {
        let magic = Magic::parse(bytes).unwrap();
        let format = magic.format().unwrap();
        assert_eq!((format.width(), format.endian()), (width, endian));
        assert_eq!(&magic.bytes(), bytes);
        assert_eq!(Magic::for_format(format), magic);
    }
    assert_eq!(Magic::parse(LEGACY_MAGIC), Some(Magic::Legacy));
    assert_eq!(Magic::Legacy.bytes(), *LEGACY_MAGIC);
    for bad in [
        &b"ASM BinaryFile6"[..],
        b"ASM BinaryFile",
        b"ASM binaryFile4",
        b"",
    ] {
        assert_eq!(Magic::parse(bad), None, "{bad:?}");
    }
    assert_eq!(Magic::Asm(b'7').format(), None);
    assert_eq!(Format::new(2, Endian::Little), None);
}

fn sample_header(history: bool) -> Header<'static> {
    Header::fusion(
        "ASM 227.3.1.65535 NT",
        "Sun Dec 20 18:30:00 2026",
        3,
        history,
    )
}

#[test]
fn header_layout() {
    let h = sample_header(false);
    let mut w = Writer::for_header(&h).unwrap();
    let bytes = w.as_bytes().to_vec();
    assert_eq!(&bytes[..MAGIC_LEN], b"ASM BinaryFile4");
    assert_eq!(&bytes[15..19], &22700i32.to_le_bytes());
    assert_eq!(&bytes[19..23], &0i32.to_le_bytes());
    assert_eq!(&bytes[23..27], &3i32.to_le_bytes());
    assert_eq!(&bytes[27..31], &4i32.to_le_bytes());
    assert_eq!(bytes[31], tag::STR_SHORT);
    assert_eq!(usize::from(bytes[32]), FUSION_PRODUCT_ID.len());
    assert_eq!(bytes.len(), h.encoded_len());
    let (back, len) = Header::parse(&bytes).unwrap();
    assert_eq!(len, bytes.len());
    assert!(back.bit_eq(&h));
    assert_eq!(back.version, FUSION_VERSION);
    assert_eq!(back.full_version(), 2_270_002);
    assert!(!back.has_history());

    let mut hh = sample_header(true);
    assert_eq!((hh.flags, hh.units), (5, 30.0));
    assert!(hh.has_history());
    hh.set_history(false);
    assert_eq!(hh.flags, 4);
    hh.set_history(true);
    assert_eq!(hh.flags, 5);

    // A header written with another magic must match the writer's format.
    assert_eq!(
        w.header(&Header {
            magic: Magic::ASM8,
            ..h
        })
        .unwrap_err()
        .kind,
        ErrorKind::BadMagic
    );
}

#[test]
fn header_in_every_format_round_trips() {
    for format in FORMATS {
        let h = Header {
            magic: Magic::for_format(format),
            version: -7,
            record_count: 12,
            entity_count: i64::from(i32::MAX),
            flags: 0x55,
            ..sample_header(false)
        };
        let bytes = Writer::for_header(&h).unwrap().into_inner();
        let (back, len) = Header::parse(&bytes).unwrap();
        assert_eq!(len, bytes.len());
        assert!(back.bit_eq(&h));
        assert_eq!(back.format_revision(), 0x2a);
    }
}

#[test]
fn header_errors() {
    let bytes = Writer::for_header(&sample_header(false))
        .unwrap()
        .into_inner();
    assert_eq!(
        Header::parse(b"ASM Binary").unwrap_err().kind,
        ErrorKind::UnexpectedEof
    );
    assert_eq!(
        Header::parse(b"NOT A BODY FILE AT ALL").unwrap_err().kind,
        ErrorKind::BadMagic
    );
    for cut in [MAGIC_LEN + 2, 31, 40, bytes.len() - 1] {
        assert_eq!(
            Header::parse(&bytes[..cut]).unwrap_err().kind,
            ErrorKind::UnexpectedEof,
            "cut at {cut}"
        );
    }
    let mut wrong = bytes.clone();
    wrong[31] = tag::DOUBLE;
    let e = Header::parse(&wrong).unwrap_err();
    assert_eq!(
        e.kind,
        ErrorKind::BadHeaderToken {
            field: "product id",
            tag: tag::DOUBLE
        }
    );
    assert_eq!(e.offset, 31);
    let mut wrong = bytes;
    let n = wrong.len();
    wrong[n - 9] = tag::INT;
    assert!(matches!(
        Header::parse(&wrong).unwrap_err().kind,
        ErrorKind::BadHeaderToken {
            field: "resnor",
            ..
        }
    ));
}

#[test]
fn tokenizer_errors_point_at_the_token() {
    let f = Format::LE4;
    let mut t = Tokenizer::new(&[0x0a, 0x99, 0x0b], f);
    assert_eq!(t.next(), Some(Ok(Token::Bool(true))));
    let e = t.next().unwrap().unwrap_err();
    assert_eq!((e.kind, e.offset), (ErrorKind::UnknownTag(0x99), 1));
    assert_eq!(t.next(), None);

    for bad in [
        &[0x04, 1, 2][..],
        &[0x06, 0, 0, 0],
        &[0x07, 3, b'a'],
        &[0x08, 1],
        &[0x12, 5, 0, 0, 0, b'a'],
        &[0x0d],
        &[0x13, 0, 0],
        &[0x15],
    ] {
        let mut data = vec![0x11];
        data.extend_from_slice(bad);
        let mut t = Tokenizer::new(&data, f);
        assert_eq!(t.next_token(), Ok(Some(Token::EndRecord)));
        let e = t.next_token().unwrap_err();
        assert_eq!(
            (e.kind, e.offset),
            (ErrorKind::UnexpectedEof, 1),
            "{bad:02x?}"
        );
        assert_eq!(t.offset(), 1, "position stays at the bad token");
        assert_eq!(t.skip_token().unwrap_err().kind, ErrorKind::UnexpectedEof);
    }
    for t in [0x00, 0x01, 0x02, 0x03, 0x09, 0x16, 0xff] {
        assert_eq!(
            Tokenizer::new(&[t], f).next_token().unwrap_err().kind,
            ErrorKind::UnknownTag(t)
        );
    }
}

#[test]
fn skip_and_peek_agree_with_next() {
    let mut w = Writer::new(Format::LE8);
    let tokens = [
        Token::Int(5),
        Token::Str("abc".into()),
        Token::Position([0.0; 3]),
        Token::Ident(b"x"),
        Token::Float(2.5),
        Token::EndRecord,
    ];
    w.tokens(tokens).unwrap();
    let bytes = w.into_inner();
    let mut a = Tokenizer::new(&bytes, Format::LE8);
    let mut b = a.clone();
    for token in tokens {
        assert_eq!(a.peek_tag(), Some(token.tag()));
        assert_eq!(a.peek(), Some(Ok(token)));
        assert_eq!(a.next_token(), Ok(Some(token)));
        assert_eq!(b.skip_token(), Ok(Some(token.tag())));
        assert_eq!(a.offset(), b.offset());
    }
    assert_eq!(a.next_token(), Ok(None));
    assert_eq!(b.skip_token(), Ok(None));
    assert!(a.remaining().is_empty());
}

#[test]
fn writer_errors_leave_the_buffer_unchanged() {
    let mut w = Writer::new(Format::LE4);
    w.token(&Token::Bool(true)).unwrap();
    let e = w.token(&Token::Int(1 << 31)).unwrap_err();
    assert_eq!(e.kind, ErrorKind::IntegerOutOfRange(1 << 31));
    w.token(&Token::Pointer(i64::from(i32::MIN))).unwrap();
    assert_eq!(
        w.token(&Token::Enum(i64::from(i32::MIN) - 1))
            .unwrap_err()
            .kind,
        ErrorKind::IntegerOutOfRange(i64::from(i32::MIN) - 1)
    );
    let long = [b'a'; 256];
    assert_eq!(
        w.token(&Token::Ident(&long)).unwrap_err().kind,
        ErrorKind::StringTooLong {
            tag: tag::IDENT,
            len: 256
        }
    );
    assert_eq!(
        w.token(&Token::Str(Str {
            form: StrForm::Short,
            bytes: &long
        }))
        .unwrap_err()
        .kind,
        ErrorKind::StringTooLong {
            tag: tag::STR_SHORT,
            len: 256
        }
    );
    assert_eq!(
        w.type_name(std::iter::empty()).unwrap_err().kind,
        ErrorKind::MissingTypeName
    );
    assert_eq!(w.len(), 6);
    let mut w8 = Writer::new(Format::LE8);
    w8.token(&Token::Int(1 << 40)).unwrap();
}

#[test]
fn string_forms() {
    assert_eq!(StrForm::for_len(0), Some(StrForm::Short));
    assert_eq!(StrForm::for_len(255), Some(StrForm::Short));
    assert_eq!(StrForm::for_len(256), Some(StrForm::Medium));
    assert_eq!(StrForm::for_len(65_535), Some(StrForm::Medium));
    assert_eq!(StrForm::for_len(65_536), Some(StrForm::Long));
    let s = Str::from("plain");
    assert_eq!(s.form, StrForm::Short);
    assert_eq!(s.as_str(), Some("plain"));
    assert_eq!(
        Str {
            form: StrForm::Short,
            bytes: &[0xff]
        }
        .as_str(),
        None
    );
}

/// A small stream with a history section, written through the record-level API.
fn small_stream(format: Format) -> Vec<u8> {
    let header = Header {
        magic: Magic::for_format(format),
        ..sample_header(true)
    };
    let magic = header.magic;
    let mut w = Writer::for_header(&header).unwrap();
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
        [Token::Pointer(-1), Token::Int(-1), Token::Pointer(2)],
    )
    .unwrap();
    w.record(
        [&b"ATTRIB_CUSTOM"[..], b"attrib"],
        [
            Token::SubtypeOpen,
            Token::Ident(b"nubs"),
            Token::SubtypeClose,
            Token::Pointer(1),
        ],
    )
    .unwrap();
    w.marker(Marker::BeginHistory, magic).unwrap();
    w.record([&b"history_stream"[..]], [Token::Pointer(0)])
        .unwrap();
    w.record(
        [&b"delta_state"[..]],
        [Token::Pointer(1), Token::Bool(false)],
    )
    .unwrap();
    w.marker(Marker::EndHistory, magic).unwrap();
    w.record(
        [&b"straight"[..], b"curve"],
        [Token::Vector([0.0, 0.0, 1.0])],
    )
    .unwrap();
    w.end_marker(magic).unwrap();
    w.into_inner()
}

#[test]
fn records_markers_and_index_spaces() {
    for format in FORMATS {
        let bytes = small_stream(format);
        let file = SabFile::parse(&bytes).unwrap();
        assert!(file.has_history_section());
        assert_eq!(file.entity_record_count(), 4);
        assert_eq!(file.history_record_count(), 2);
        assert_eq!(file.to_vec().unwrap(), bytes);

        let items: Vec<_> = file.items().map(Result::unwrap).collect();
        assert_eq!(items.len(), 9);
        assert!(matches!(items[3], Item::Marker(Marker::BeginHistory, _)));
        assert!(matches!(items[6], Item::Marker(Marker::EndHistory, _)));
        assert!(matches!(items[8], Item::End(o) if o == file.end_marker_offset()));

        let summary: Vec<_> = file
            .records()
            .map(|r| (r.type_name().to_string(), r.section, r.index))
            .collect();
        assert_eq!(
            summary,
            [
                ("asmheader".to_owned(), Section::Entities, 0),
                ("body".to_owned(), Section::Entities, 1),
                ("ATTRIB_CUSTOM-attrib".to_owned(), Section::Entities, 2),
                ("history_stream".to_owned(), Section::History, 0),
                ("delta_state".to_owned(), Section::History, 1),
                ("straight-curve".to_owned(), Section::Entities, 3),
            ]
        );
        let index = file.index();
        let attrib = index.entity(2).unwrap();
        assert!(attrib.type_name().is("ATTRIB_CUSTOM-attrib"));
        assert!(!attrib.type_name().is("ATTRIB_CUSTOM"));
        assert!(!attrib.type_name().is("ATTRIB_CUSTOM-attribx"));
        assert!(!attrib.type_name().is("ATTRIB_CUSTOMattrib"));
        assert_eq!(attrib.type_name().base(), b"attrib");
        assert_eq!(
            attrib.type_name().parts().collect::<Vec<_>>(),
            [&b"ATTRIB_CUSTOM"[..], b"attrib"]
        );
        assert_eq!(
            attrib.fields().map(Result::unwrap).collect::<Vec<_>>(),
            [
                Token::SubtypeOpen,
                Token::Ident(b"nubs"),
                Token::SubtypeClose,
                Token::Pointer(1)
            ]
        );
        assert_eq!(attrib.bytes()[attrib.bytes().len() - 1], tag::END_RECORD);
        assert_eq!(
            &bytes[attrib.offset..][..attrib.bytes().len()],
            attrib.bytes()
        );
        assert!(index.history(1).unwrap().type_name().is("delta_state"));
        assert!(index.entity(-1).is_none());
        assert!(index.entity(4).is_none());
        assert_eq!(
            format!("{:?}", attrib.type_name()),
            "TypeName(ATTRIB_CUSTOM-attrib)"
        );
    }
}

#[test]
fn marker_constants_match_the_written_markers() {
    let magic = Magic::ASM4;
    assert_eq!(Marker::BeginHistory.parts(magic), BEGIN_HISTORY_MARKER);
    assert_eq!(Marker::EndHistory.parts(magic), END_HISTORY_MARKER);
    assert_eq!(cw_sab::record::end_marker_parts(magic), END_MARKER);
}

#[test]
fn stream_structure_errors() {
    let bytes = small_stream(Format::LE4);
    let file = SabFile::parse(&bytes).unwrap();
    let end = file.end_marker_offset();

    // Missing end marker.
    let e = SabFile::parse(&bytes[..end]).unwrap_err();
    assert_eq!(e.kind, ErrorKind::UnexpectedEof);
    // Truncated end marker: the name stops early.
    assert_eq!(
        SabFile::parse(&bytes[..bytes.len() - 1]).unwrap_err().kind,
        ErrorKind::UnexpectedEof
    );
    // Data after the end marker.
    let mut trailing = bytes.clone();
    trailing.push(tag::END_RECORD);
    let e = SabFile::parse(&trailing).unwrap_err();
    assert_eq!((e.kind, e.offset), (ErrorKind::TrailingData, bytes.len()));
    // A record that does not start with a name.
    let mut no_name = bytes[..file.body_offset()].to_vec();
    no_name.push(tag::TRUE);
    let e = SabFile::parse(&no_name).unwrap_err();
    assert_eq!(
        (e.kind, e.offset),
        (ErrorKind::MissingTypeName, file.body_offset())
    );
    // A record without its end-of-record token.
    let mut open = bytes[..file.body_offset()].to_vec();
    open.extend_from_slice(&[tag::IDENT, 1, b'x', tag::TRUE]);
    assert_eq!(
        SabFile::parse(&open).unwrap_err().kind,
        ErrorKind::UnexpectedEof
    );
    // An error inside a record's fields.
    let mut bad = bytes[..file.body_offset()].to_vec();
    bad.extend_from_slice(&[tag::IDENT, 1, b'x', 0x42, tag::END_RECORD]);
    let e = SabFile::parse(&bad).unwrap_err();
    assert_eq!(
        (e.kind, e.offset),
        (ErrorKind::UnknownTag(0x42), file.body_offset() + 3)
    );
    // The items iterator stops after its first error.
    let mut items = cw_sab::Items::new(&bad, file.body_offset(), Magic::ASM4, Format::LE4);
    assert!(items.next().unwrap().is_err());
    assert!(items.next().is_none());
}

#[test]
fn legacy_magic_uses_its_own_marker_word() {
    let header = Header {
        magic: Magic::Legacy,
        ..sample_header(false)
    };
    let mut w = Writer::for_header(&header).unwrap();
    w.record([&b"body"[..]], [Token::Pointer(-1)]).unwrap();
    w.end_marker(Magic::Legacy).unwrap();
    let bytes = w.into_inner();
    assert!(bytes.ends_with(b"\x0e\x04ACIS\x0d\x04data"));
    let file = SabFile::parse(&bytes).unwrap();
    assert_eq!(file.entity_record_count(), 1);
    assert_eq!(file.to_vec().unwrap(), bytes);
}

#[test]
fn errors_display_their_offset() {
    let e = Tokenizer::new(&[0x99], Format::LE4)
        .next_token()
        .unwrap_err();
    assert_eq!(e.to_string(), "unknown token tag 0x99 at byte offset 0");
    let io: std::io::Error = e.into();
    assert_eq!(io.kind(), std::io::ErrorKind::InvalidData);
}
