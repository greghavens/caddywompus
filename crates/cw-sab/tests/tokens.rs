//! Token, header and record encoding, and the errors of the reader and writer.

mod common;

use common::history::{delta_state_fields, history_stream_fields};
use cw_sab::format::{LEGACY_MAGIC, MAGIC_LEN};
use cw_sab::header::PRODUCT_ID;
use cw_sab::record::{BEGIN_HISTORY_MARKER, END_HISTORY_MARKER, END_MARKER};
use cw_sab::token::{MAX_WIDE_LEN, tag, written_len};
use cw_sab::{
    Endian, ErrorKind, Format, Header, Item, Magic, Marker, Problems, Restore, SabFile, Section,
    Str, StrForm, Token, Tokenizer, Writer, encode_token,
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
        (Token::Byte(0x9c), vec![0x01, 0x9c]),
        (Token::Char(b'q'), vec![0x02, b'q']),
        (Token::Short(-2), vec![0x03, 0xfe, 0xff]),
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
            vec![0x09, 2, 0, 0, 0, b'a', b'b'],
        ),
        (
            Token::Text(b"1 2"),
            vec![0x12, 3, 0, 0, 0, b'1', b' ', b'2'],
        ),
        (Token::Enum(3), vec![0x15, 3, 0, 0, 0]),
        (
            Token::Int64(-2),
            vec![0x17, 0xfe, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff],
        ),
    ];
    for (token, bytes) in &cases {
        assert_eq!(&encode(*token, f), bytes, "{token:?}");
        assert_eq!(token.encoded_len(4), bytes.len(), "{token:?}");
        assert!(decode_one(bytes, f).bit_eq(token), "{token:?}");
    }
    let mut bytes = vec![tag::PARAM_POSITION];
    for v in [1.0f64, 2.0] {
        bytes.extend_from_slice(&v.to_le_bytes());
    }
    let token = Token::ParamPosition([1.0, 2.0]);
    assert_eq!(encode(token, f), bytes);
    assert_eq!(token.encoded_len(4), bytes.len());
    assert_eq!(decode_one(&bytes, f), token);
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
    // The stream-width string and text-block lengths follow the integer width.
    assert_eq!(encode(long, BE8), [0x09, 0, 0, 0, 0, 0, 0, 0, 1, b'x']);
    assert_eq!(encode(long, BE4), [0x09, 0, 0, 0, 1, b'x']);
    assert_eq!(long.encoded_len(8), 10);
    assert_eq!(
        encode(Token::Text(b"x"), Format::LE8),
        [0x12, 1, 0, 0, 0, 0, 0, 0, 0, b'x']
    );
    assert_eq!(Token::Text(b"x").encoded_len(8), 10);
    assert_eq!(encode(Token::Short(1), BE4), [0x03, 0, 1]);
    assert_eq!(encode(Token::Int64(1), BE4), [0x17, 0, 0, 0, 0, 0, 0, 0, 1]);
    for f in FORMATS {
        for token in [
            long,
            Token::Text(b"x"),
            Token::Short(i16::MIN),
            Token::Int64(i64::MIN),
            Token::ParamPosition([-0.0, 1.5]),
        ] {
            assert!(decode_one(&encode(token, f), f).bit_eq(&token), "{token:?}");
        }
    }
    // 8-byte streams carry signed 32-bit values only.
    let edge = Token::Int(i64::from(i32::MIN));
    assert_eq!(decode_one(&encode(edge, Format::LE8), Format::LE8), edge);
    let wide = [0x04, 0, 0, 0, 0x80, 0, 0, 0, 0];
    let e = Tokenizer::new(&wide, Format::LE8).next_token().unwrap_err();
    assert_eq!(
        (e.kind, e.offset),
        (ErrorKind::IntegerOutOfRange(1 << 31), 1)
    );
    let mut t = Tokenizer::new(&wide, Format::LE8);
    assert_eq!(
        t.skip_token().unwrap_err().kind,
        ErrorKind::IntegerOutOfRange(1 << 31)
    );
    assert_eq!(t.offset(), 0);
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
        let finite = f64::from_bits(bits).is_finite();
        for f in FORMATS {
            let bytes = encode(token, f);
            // Carrying on past problems, a non-finite value is kept as read.
            let mut t = Tokenizer::new(&bytes, f).with_problems(Problems::Continue);
            let back = t.next_token().unwrap().unwrap();
            assert!(back.bit_eq(&token), "{bits:x}");
            assert_eq!(encode(back, f), bytes);
            // Stopping on them, it is inconsistent data.
            let stopped = Tokenizer::new(&bytes, f).next_token();
            if finite {
                assert!(stopped.unwrap().unwrap().bit_eq(&token));
            } else {
                let e = stopped.unwrap_err();
                assert_eq!(e.kind.restore_code(), Some(75015), "{bits:x}");
            }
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
    // Only the prefix is compared: any last byte is accepted, and the bytes other than the
    // four digits leave the format to detection, like the legacy magic.
    for last in *b"670 X" {
        let mut bytes = *b"ASM BinaryFile0";
        bytes[14] = last;
        assert_eq!(Magic::parse(&bytes), Some(Magic::Asm(last)));
        assert_eq!(Magic::Asm(last).format(), None);
        assert_eq!(Magic::Asm(last).bytes(), bytes);
    }
    assert_eq!(Magic::Legacy.format(), None);
    for bad in [
        &b"ASM BinaryFile"[..],
        b"ASM binaryFile4",
        b"ASN BinaryFile4",
        b"",
    ] {
        assert_eq!(Magic::parse(bad), None, "{bad:?}");
    }
    assert_eq!(Format::new(2, Endian::Little), None);
}

fn sample_header(history: bool) -> Header<'static> {
    Header::fusion(
        "ASM 227.3.1.65535 NT",
        "Sun Dec 20 18:30:00 2026",
        3,
        history,
    )
    .unwrap()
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
    assert_eq!(usize::from(bytes[32]), PRODUCT_ID.len());
    assert_eq!(bytes.len(), h.encoded_len());
    let (back, len) = Header::parse(&bytes).unwrap();
    assert_eq!(len, bytes.len());
    assert!(back.bit_eq(&h));
    assert_eq!(back.version, 22700);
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
            format,
            version: 22700,
            record_count: 12,
            entity_count: (1 << 28) - 1,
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
    // Data that ends inside the magic or the header integers fails the header itself; the
    // restore reports its general failure code.
    for cut in [&b"ASM Binary"[..], &bytes[..MAGIC_LEN + 2]] {
        let e = Header::parse(cut).unwrap_err();
        assert!(matches!(e.kind, ErrorKind::BadHeader(_)), "{e}");
        assert_eq!(e.kind.restore_code(), Some(58000));
    }
    let e = Header::parse(b"NOT A BODY FILE AT ALL").unwrap_err();
    assert_eq!(
        (e.kind, e.kind.restore_code()),
        (ErrorKind::BadMagic, Some(58000))
    );
    // The block after the integers is read token by token: running out there is a token read
    // running out.
    for cut in [31, 40, bytes.len() - 1] {
        assert_eq!(
            Header::parse(&bytes[..cut]).unwrap_err().kind,
            ErrorKind::UnexpectedEof,
            "cut at {cut}"
        );
    }
    // A header string read meets another tag: the integer mismatch.
    let mut wrong = bytes.clone();
    wrong[31] = tag::DOUBLE;
    let e = Header::parse(&wrong).unwrap_err();
    assert_eq!((e.kind, e.offset), (ErrorKind::MissingInteger, 31));
    assert_eq!(e.kind.restore_code(), Some(75005));
    // A header double read meets another tag: the real mismatch.
    let mut wrong = bytes;
    let n = wrong.len();
    wrong[n - 9] = tag::INT;
    let e = Header::parse(&wrong).unwrap_err();
    assert_eq!((e.kind, e.offset), (ErrorKind::MissingReal, n - 9));
    assert_eq!(e.kind.restore_code(), Some(75007));
}

#[test]
fn tokenizer_errors_point_at_the_token() {
    let f = Format::LE4;
    // A byte that is no token tag is a token of its own.
    let mut t = Tokenizer::new(&[0x0a, 0x99, 0x0b], f);
    assert_eq!(t.next(), Some(Ok(Token::Bool(true))));
    assert_eq!(t.next(), Some(Ok(Token::Unknown(0x99))));
    assert_eq!(t.next(), Some(Ok(Token::Bool(false))));
    assert_eq!(t.next(), None);

    for bad in [
        &[0x01][..],
        &[0x03, 1],
        &[0x04, 1, 2],
        &[0x06, 0, 0, 0],
        &[0x07, 3, b'a'],
        &[0x08, 1],
        &[0x09, 5, 0, 0, 0, b'a'],
        &[0x12, 5, 0, 0, 0, b'a'],
        &[0x16, 0, 0, 0, 0, 0, 0, 0, 0],
        &[0x17, 0, 0, 0],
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
    for t in [0x00, 0x18, 0x20, 0xff] {
        assert_eq!(
            Tokenizer::new(&[t], f).next_token(),
            Ok(Some(Token::Unknown(t)))
        );
        assert!(tag::ends_record(t));
    }
    // A string token read whole bounds its length plus one: -1 passes that bound and fails
    // as an over-long identifier, -2 and below and 1,000,000,000 and above are inconsistent.
    for (bad, kind, code) in [
        (
            &[0x08, 0x00, 0x80][..],
            ErrorKind::Inconsistent("negative string length"),
            75015,
        ),
        (
            &[0x08, 0xfe, 0xff][..],
            ErrorKind::Inconsistent("negative string length"),
            75015,
        ),
        (&[0x08, 0xff, 0xff][..], ErrorKind::IdentifierTooLong, 75001),
        (
            &[0x09, 0xff, 0xff, 0xff, 0xff][..],
            ErrorKind::IdentifierTooLong,
            75001,
        ),
        (
            &[0x09, 0x00, 0x00, 0x00, 0x80][..],
            ErrorKind::Inconsistent("negative string length"),
            75015,
        ),
        (
            &[0x09, 0x00, 0xca, 0x9a, 0x3b][..],
            ErrorKind::Inconsistent("string length too large"),
            75015,
        ),
    ] {
        let e = Tokenizer::new(bad, f).next_token().unwrap_err();
        assert_eq!((e.kind, e.offset), (kind, 1), "{bad:02x?}");
        assert_eq!(e.kind.restore_code(), Some(code));
    }
    // 999,999,999 passes the bound: the data then runs out.
    let e = Tokenizer::new(&[0x09, 0xff, 0xc9, 0x9a, 0x3b], f)
        .next_token()
        .unwrap_err();
    assert_eq!(e.kind, ErrorKind::UnexpectedEof);
    // A text block bounds the length itself: negative is inconsistent, 1,000,000,000 passes.
    for (bad, kind) in [
        (
            &[0x12, 0xff, 0xff, 0xff, 0xff][..],
            ErrorKind::Inconsistent("negative text block length"),
        ),
        (
            &[0x12, 0xfe, 0xff, 0xff, 0xff][..],
            ErrorKind::Inconsistent("negative text block length"),
        ),
        (
            &[0x12, 0x01, 0xca, 0x9a, 0x3b][..],
            ErrorKind::Inconsistent("text block length too large"),
        ),
        (
            &[0x12, 0x00, 0xca, 0x9a, 0x3b][..],
            ErrorKind::UnexpectedEof,
        ),
    ] {
        let e = Tokenizer::new(bad, f).next_token().unwrap_err();
        assert_eq!(e.kind, kind, "{bad:02x?}");
    }
    // A text block is not a string: its bytes are kept as a text block.
    assert_eq!(
        decode_one(b"\x12\x05\x00\x00\x00hello", f),
        Token::Text(b"hello")
    );
}

#[test]
fn skip_and_peek_agree_with_next() {
    let mut w = Writer::new(Format::LE8);
    let tokens = [
        Token::Int(5),
        Token::Byte(7),
        Token::Char(b'c'),
        Token::Short(-3),
        Token::Int64(-9),
        Token::ParamPosition([1.0, 2.0]),
        Token::Text(b"7 8"),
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
    // The kernel reads only signed 32-bit integers, on 8-byte streams too.
    let mut w8 = Writer::new(Format::LE8);
    assert_eq!(
        w8.token(&Token::Int(1 << 40)).unwrap_err().kind,
        ErrorKind::IntegerOutOfRange(1 << 40)
    );
    assert!(w8.is_empty());
    w8.token(&Token::Int64(1 << 40)).unwrap();
    // Values are 32-bit and sign-extended to the 8-byte width; 2^31 does not fit.
    let mut w8 = Writer::new(Format::LE8);
    for t in [Token::Int(-1), Token::Pointer(-1), Token::Enum(-1)] {
        w8.token(&t).unwrap();
    }
    assert_eq!(
        w8.as_bytes(),
        [
            [&[tag::INT][..], &[0xFF; 8]].concat(),
            [&[tag::POINTER][..], &[0xFF; 8]].concat(),
            [&[tag::ENUM][..], &[0xFF; 8]].concat(),
        ]
        .concat()
    );
    assert_eq!(
        w8.token(&Token::Pointer(1 << 31)).unwrap_err().kind,
        ErrorKind::IntegerOutOfRange(1 << 31)
    );
}

#[test]
fn string_forms() {
    assert_eq!(StrForm::for_len(0), StrForm::Short);
    assert_eq!(StrForm::for_len(254), StrForm::Short);
    assert_eq!(StrForm::for_len(255), StrForm::Medium);
    assert_eq!(StrForm::for_len(32_766), StrForm::Medium);
    assert_eq!(StrForm::for_len(32_767), StrForm::Long);
    // The writer has no limit: a length above the reader's bound still takes the wide form.
    assert_eq!(StrForm::for_len(MAX_WIDE_LEN + 1), StrForm::Long);
    assert_eq!(
        StrForm::Long.written_count(MAX_WIDE_LEN + 1),
        Some(MAX_WIDE_LEN + 1)
    );
    // From 2^31 bytes on the writer works with the low 32 bits of the length, as a signed
    // value: the form follows that value and only that many bytes are written; a negative
    // value takes the 1-byte form and the write fails.
    let gib = 1usize << 30;
    for (len, form, written, count) in [
        (4 * gib + 3, StrForm::Short, 3, Some(3)),
        (4 * gib + 300, StrForm::Medium, 300, Some(300)),
        (4 * gib + 40_000, StrForm::Long, 40_000, Some(40_000)),
        (2 * gib, StrForm::Short, i32::MIN, None),
        (3 * gib + 5, StrForm::Short, i32::MIN + gib as i32 + 5, None),
        (2 * gib - 1, StrForm::Long, i32::MAX, Some(2 * gib - 1)),
    ] {
        assert_eq!(written_len(len), written, "{len}");
        assert_eq!(StrForm::for_len(len), form, "{len}");
        assert_eq!(form.written_count(len), count, "{len}");
    }
    // A form other than the writer's that cannot hold the length fails.
    assert_eq!(StrForm::Short.written_count(256), None);
    assert_eq!(StrForm::Medium.written_count(4 * gib + 3), None);
    // The reader refuses a stream-width length above the kernel's limit: the data is
    // inconsistent.
    for (t, why) in [
        (tag::STR_LONG, "string length too large"),
        (tag::TEXT, "text block length too large"),
    ] {
        let mut bytes = vec![t];
        bytes.extend_from_slice(&1_000_000_001i32.to_le_bytes());
        let e = Tokenizer::new(&bytes, Format::LE4)
            .next_token()
            .unwrap_err();
        assert_eq!((e.kind, e.offset), (ErrorKind::Inconsistent(why), 1));
        assert_eq!(e.kind.restore_code(), Some(75015));
    }
    assert_eq!(StrForm::Medium.max_len(), 32_767);
    // A new string takes the kernel's form for its length.
    let at = |n: usize| {
        let bytes = vec![b'a'; n];
        let mut out = encode(Token::Str(Str::new(&bytes)), Format::LE4);
        out.truncate(5);
        out
    };
    assert_eq!(at(254)[..2], [0x07, 0xfe]);
    assert_eq!(at(255)[..3], [0x08, 0xff, 0x00]);
    assert_eq!(at(32_766)[..3], [0x08, 0xfe, 0x7f]);
    assert_eq!(at(32_767), [0x09, 0xff, 0x7f, 0, 0]);
    let wide = vec![b'a'; 32_767];
    let mut out = encode(Token::Str(Str::new(&wide)), Format::LE8);
    out.truncate(9);
    assert_eq!(out, [0x09, 0xff, 0x7f, 0, 0, 0, 0, 0, 0]);
    let mut out = encode(Token::Str(Str::new(&[b'a'; 255])), BE4);
    out.truncate(3);
    assert_eq!(out, [0x08, 0x00, 0xff]);
    // The largest 2-byte length reads back.
    let mut max = vec![0x08, 0xff, 0x7f];
    max.extend_from_slice(&[b'a'; 32_767]);
    assert_eq!(decode_one(&max, Format::LE4).encoded_len(4), max.len());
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
        format,
        ..sample_header(true)
    };
    let word = header.marker_word();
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
            Token::Ident(b"nullbs"),
            Token::SubtypeClose,
            Token::Pointer(1),
        ],
    )
    .unwrap();
    w.marker(Marker::BeginHistory, word).unwrap();
    w.record([&b"history_stream"[..]], history_stream_fields(-1, true))
        .unwrap();
    w.record([&b"delta_state"[..]], delta_state_fields(0, 1, 2, true))
        .unwrap();
    w.marker(Marker::EndHistory, word).unwrap();
    w.record(
        [&b"straight"[..], b"curve"],
        [Token::Vector([0.0, 0.0, 1.0])],
    )
    .unwrap();
    w.end_marker(word).unwrap();
    w.into_inner()
}

#[test]
fn records_markers_and_index_spaces() {
    for format in FORMATS {
        let bytes = small_stream(format);
        let file = SabFile::parse(&bytes, Restore::FUSION_HISTORY).unwrap();
        assert!(file.has_history_section());
        assert_eq!(file.entity_record_count(), 4);
        assert_eq!(file.history_record_count(), 2);
        assert_eq!(file.to_vec().unwrap(), bytes);

        let items: Vec<_> = file.items().map(Result::unwrap).collect();
        assert_eq!(items.len(), 9);
        assert!(matches!(items[3], Item::Marker(Marker::BeginHistory, _)));
        assert!(matches!(items[6], Item::Marker(Marker::EndHistory, _)));
        assert!(matches!(items[8], Item::End(o) if Some(o) == file.end_marker_offset()));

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
                ("history_stream".to_owned(), Section::HistoryStreams, 0),
                ("delta_state".to_owned(), Section::DeltaStates, 0),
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
                Token::Ident(b"nullbs"),
                Token::SubtypeClose,
                Token::Pointer(1)
            ]
        );
        assert_eq!(attrib.bytes()[attrib.bytes().len() - 1], tag::END_RECORD);
        assert_eq!(
            &bytes[attrib.offset..][..attrib.bytes().len()],
            attrib.bytes()
        );
        assert!(index.delta_state(0).unwrap().type_name().is("delta_state"));
        assert!(
            index
                .history_stream(0)
                .unwrap()
                .type_name()
                .is("history_stream")
        );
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
    let word = sample_header(false).marker_word();
    assert_eq!(Marker::BeginHistory.parts(word), BEGIN_HISTORY_MARKER);
    assert_eq!(Marker::EndHistory.parts(word), END_HISTORY_MARKER);
    assert_eq!(cw_sab::record::end_marker_parts(word), END_MARKER);
}

#[test]
fn stream_structure_errors() {
    let bytes = small_stream(Format::LE4);
    let file = SabFile::parse(&bytes, Restore::FUSION_HISTORY).unwrap();
    let end = file.end_marker_offset().unwrap();

    // Missing end marker.
    let e = SabFile::parse(&bytes[..end], Restore::FUSION_HISTORY).unwrap_err();
    assert_eq!(e.kind, ErrorKind::UnexpectedEof);
    // Truncated end marker: the name stops early.
    assert_eq!(
        SabFile::parse(&bytes[..bytes.len() - 1], Restore::FUSION_HISTORY)
            .unwrap_err()
            .kind,
        ErrorKind::UnexpectedEof
    );
    // Data after the end marker is never read: it is kept as the ignored tail.
    let mut trailing = bytes.clone();
    trailing.extend_from_slice(&[tag::END_RECORD, 0x99, tag::INT]);
    let file2 = SabFile::parse(&trailing, Restore::FUSION_HISTORY).unwrap();
    assert_eq!(file2.body_end(), bytes.len());
    assert_eq!(file2.ignored_tail(), [tag::END_RECORD, 0x99, tag::INT]);
    assert_eq!(file2.to_vec().unwrap(), trailing);
    // A record that does not start with a name.
    let mut no_name = bytes[..file.body_offset()].to_vec();
    no_name.push(tag::TRUE);
    let e = SabFile::parse(&no_name, Restore::FUSION_HISTORY).unwrap_err();
    assert_eq!(
        (e.kind, e.offset),
        (ErrorKind::MissingTypeName, file.body_offset())
    );
    // A record without its end-of-record token.
    let mut open = bytes[..file.body_offset()].to_vec();
    open.extend_from_slice(&[tag::IDENT, 4, b'b', b'o', b'd', b'y', tag::TRUE]);
    assert_eq!(
        SabFile::parse(&open, Restore::FUSION_HISTORY)
            .unwrap_err()
            .kind,
        ErrorKind::UnexpectedEof
    );
    // An error inside a record's fields.
    let mut bad = bytes[..file.body_offset()].to_vec();
    bad.extend_from_slice(&[tag::IDENT, 4, b'b', b'o', b'd', b'y', tag::INT, 1]);
    let e = SabFile::parse(&bad, Restore::FUSION_HISTORY).unwrap_err();
    assert_eq!(
        (e.kind, e.offset),
        (ErrorKind::UnexpectedEof, file.body_offset() + 6)
    );
    // The items iterator stops after its first error.
    let mut items = cw_sab::Items::new(
        &bad,
        file.body_offset(),
        file.header(),
        Restore::FUSION_HISTORY,
    );
    assert!(items.next().unwrap().is_err());
    assert!(items.next().is_none());
}

#[test]
fn the_marker_word_follows_the_full_version() {
    // From full version 2,180,005 on the markers name `ASM`, before it `ACIS`, whatever the
    // magic says.
    for (version, flags, word) in [
        (22700, 4, &b"ASM"[..]),
        (21800, 12, b"ASM"),
        (21800, 8, b"ACIS"),
        (21700, 4, b"ACIS"),
    ] {
        let header = Header {
            magic: Magic::Legacy,
            version,
            flags,
            ..sample_header(false)
        };
        assert_eq!(header.marker_word(), word, "{version} {flags}");
        let mut w = Writer::for_header(&header).unwrap();
        w.record([&b"body"[..]], [Token::Pointer(-1)]).unwrap();
        w.end_marker(header.marker_word()).unwrap();
        let bytes = w.into_inner();
        let mut end = vec![0x0e, word.len() as u8];
        end.extend_from_slice(word);
        end.extend_from_slice(b"\x0d\x04data");
        assert!(bytes.ends_with(&end));
        let file = SabFile::parse(&bytes, Restore::FUSION_HISTORY).unwrap();
        assert_eq!(file.entity_record_count(), 1);
        assert_eq!(file.to_vec().unwrap(), bytes);
        // The other word is not a marker: it reads as a record name without its fields.
        let other: &[u8] = if word == b"ASM" { b"ACIS" } else { b"ASM" };
        let mut w = Writer::for_header(&header).unwrap();
        w.end_marker(other).unwrap();
        assert!(SabFile::parse(&w.into_inner(), Restore::FUSION_HISTORY).is_err());
    }
}

#[test]
fn errors_display_their_offset() {
    let e = Tokenizer::new(&[0x0a, tag::INT, 1], Format::LE4)
        .nth(1)
        .unwrap()
        .unwrap_err();
    assert_eq!(e.to_string(), "unexpected end of data at byte offset 1");
    let io: std::io::Error = e.into();
    assert_eq!(io.kind(), std::io::ErrorKind::InvalidData);
}

#[test]
fn the_root_types_are_sorted_for_lookup() {
    use cw_sab::restore::{ROOT_TYPES, is_root_type};
    assert!(
        ROOT_TYPES
            .windows(2)
            .all(|w| w[0].as_bytes() < w[1].as_bytes())
    );
    for t in ROOT_TYPES {
        assert!(is_root_type(t.as_bytes()));
    }
    for t in [
        "history_stream",
        "delta_state",
        "Section",
        "data",
        "at_mesh_convert",
        "Body",
    ] {
        assert!(!is_root_type(t.as_bytes()), "{t}");
    }
}

#[test]
fn text_block_lengths_carried_on_past() {
    let f = Format::LE4;
    // Stopping on problems, a negative or oversized length is inconsistent data; carrying
    // on, a negative one is an over-long identifier and an oversized one is read as it is.
    let negative = [0x12, 0xfe, 0xff, 0xff, 0xff];
    let large = [0x12, 0x01, 0xca, 0x9a, 0x3b];
    let stop = |b: &[u8]| Tokenizer::new(b, f).next_token().unwrap_err().kind;
    let carry = |b: &[u8]| {
        Tokenizer::new(b, f)
            .with_problems(Problems::Continue)
            .next_token()
            .unwrap_err()
            .kind
    };
    assert_eq!(stop(&negative).restore_code(), Some(75015));
    assert_eq!(stop(&large).restore_code(), Some(75015));
    assert_eq!(carry(&negative), ErrorKind::IdentifierTooLong);
    assert_eq!(carry(&large), ErrorKind::UnexpectedEof);
    // The same for string tokens read whole.
    let negative = [0x09, 0xfe, 0xff, 0xff, 0xff];
    let large = [0x09, 0x00, 0xca, 0x9a, 0x3b];
    assert_eq!(stop(&negative).restore_code(), Some(75015));
    assert_eq!(carry(&negative), ErrorKind::IdentifierTooLong);
    assert_eq!(stop(&large).restore_code(), Some(75015));
    assert_eq!(carry(&large), ErrorKind::UnexpectedEof);
}

#[test]
fn header_text_carries_into_the_first_name() {
    // The product id and the rest of the block come from one text block; text left after
    // the block's last double cannot be the first record's name.
    let mut bytes = b"ASM BinaryFile4".to_vec();
    for v in [22700i32, 0, 1, 4] {
        bytes.extend_from_slice(&v.to_le_bytes());
    }
    let text = |extra: &str| {
        let block = format!("2 id 3 ver 4 date 10 1e-6 1e-10{extra}");
        let mut b = vec![tag::TEXT];
        b.extend_from_slice(&(block.len() as i32).to_le_bytes());
        b.extend_from_slice(block.as_bytes());
        b
    };
    let mut ok = bytes.clone();
    ok.extend(text("  "));
    let (h, end) = Header::parse(&ok).unwrap();
    assert_eq!(h.product_id.bytes, b"id");
    assert_eq!((h.units, h.resnor), (10.0, 1e-10));
    assert_eq!(end, ok.len());
    let mut bad = bytes;
    bad.extend(text(" body"));
    let e = Header::parse(&bad).unwrap_err();
    assert_eq!(e.kind, ErrorKind::MissingTypeName);
    assert_eq!(e.kind.restore_code(), Some(75005));
}

#[test]
fn text_blocks_above_the_stop_limit_round_trip_when_carrying_on() {
    let len = 1_000_000_001usize;
    let mut bytes = Vec::with_capacity(len + 5);
    bytes.push(tag::TEXT);
    bytes.extend_from_slice(&(len as i32).to_le_bytes());
    bytes.resize(len + 5, b' ');
    let token = Tokenizer::new(&bytes, Format::LE4)
        .with_problems(Problems::Continue)
        .next_token()
        .unwrap()
        .unwrap();
    assert!(matches!(token, Token::Text(t) if t.len() == len));
    let mut w = Writer::with_buffer(Vec::with_capacity(len + 5), Format::LE4);
    w.token(&token).unwrap();
    assert!(w.as_bytes() == bytes.as_slice());
}
