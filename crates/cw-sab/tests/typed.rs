//! Typed reads: the tags each read accepts, values from embedded text blocks, and the error
//! each reports.

use cw_sab::token::tag;
use cw_sab::{ErrorKind, Format, Problems, Tokenizer, TypedReader};

/// A reader over `bytes` (4-byte little-endian) with the given problem choice.
fn reader(bytes: &[u8], problems: Problems) -> TypedReader<'_> {
    TypedReader::new(Tokenizer::new(bytes, Format::LE4).with_problems(problems))
}

fn stop(bytes: &[u8]) -> TypedReader<'_> {
    reader(bytes, Problems::Stop)
}

/// An embedded text block holding `text`.
fn block(text: &[u8]) -> Vec<u8> {
    let mut out = vec![tag::TEXT];
    out.extend_from_slice(&(text.len() as i32).to_le_bytes());
    out.extend_from_slice(text);
    out
}

/// Tag `t` then `payload`.
fn tagged(t: u8, payload: &[u8]) -> Vec<u8> {
    let mut out = vec![t];
    out.extend_from_slice(payload);
    out
}

fn doubles(t: u8, v: &[f64]) -> Vec<u8> {
    let mut out = vec![t];
    for x in v {
        out.extend_from_slice(&x.to_le_bytes());
    }
    out
}

/// The restore code of a failed read.
fn code<T: std::fmt::Debug>(r: cw_sab::Result<T>) -> u32 {
    r.unwrap_err().kind.restore_code().unwrap()
}

#[test]
fn integers_take_the_integer_and_string_tags() {
    assert_eq!(
        stop(&tagged(tag::INT, &(-7i32).to_le_bytes()))
            .integer()
            .unwrap(),
        -7
    );
    assert_eq!(
        stop(&tagged(tag::STR_SHORT, &[200])).integer().unwrap(),
        200
    );
    assert_eq!(
        stop(&tagged(tag::STR_MEDIUM, &(-5i16).to_le_bytes()))
            .integer()
            .unwrap(),
        -5
    );
    assert_eq!(
        stop(&tagged(tag::STR_LONG, &9i32.to_le_bytes()))
            .integer()
            .unwrap(),
        9
    );
    assert_eq!(code(stop(&tagged(tag::SHORT, &[1, 0])).integer()), 75005);
    assert_eq!(stop(&block(b"  42 ")).integer().unwrap(), 42);
    assert_eq!(code(stop(&block(b"x")).integer()), 75005);
    assert_eq!(code(stop(&tagged(tag::INT, &[1, 2])).integer()), 75003);
}

#[test]
fn int64_reads_take_eight_bytes_or_the_stream_width() {
    let big = 1i64 << 40;
    assert_eq!(
        stop(&tagged(tag::INT64, &big.to_le_bytes()))
            .int64()
            .unwrap(),
        big
    );
    assert_eq!(
        stop(&tagged(tag::INT, &(-3i32).to_le_bytes()))
            .int64()
            .unwrap(),
        -3
    );
    assert_eq!(code(stop(&tagged(tag::SHORT, &[1, 0])).int64()), 75006);
    assert_eq!(code(stop(&tagged(tag::STR_SHORT, &[1])).int64()), 75006);
    assert_eq!(
        stop(&block(b"-9000000000")).int64().unwrap(),
        -9_000_000_000
    );
    assert_eq!(code(stop(&block(b"z")).int64()), 75006);
    // On an 8-byte stream the width form must fit 32 bits.
    let mut wide = vec![tag::INT];
    wide.extend_from_slice(&(1i64 << 33).to_le_bytes());
    let mut r = TypedReader::new(Tokenizer::new(&wide, Format::LE8));
    assert_eq!(code(r.int64()), 75008);
}

#[test]
fn shorts_take_only_the_short_tag() {
    assert_eq!(
        stop(&tagged(tag::SHORT, &(-5i16).to_le_bytes()))
            .short()
            .unwrap(),
        -5
    );
    assert_eq!(
        code(stop(&tagged(tag::INT, &1i32.to_le_bytes())).short()),
        75005
    );
    assert_eq!(code(stop(&tagged(tag::STR_SHORT, &[1])).short()), 75005);
    // From text, the low 16 bits of the number.
    assert_eq!(stop(&block(b"70000")).short().unwrap(), 70000i32 as i16);
}

#[test]
fn characters_take_one_byte() {
    assert_eq!(stop(&tagged(tag::CHAR, &[0xFF])).character().unwrap(), 0xFF);
    assert_eq!(code(stop(&tagged(tag::BYTE, &[1])).character()), 75005);
    // From text, byte by byte; whitespace is skipped before each value.
    let bytes = block(b"  a b");
    let mut r = stop(&bytes);
    assert_eq!(r.character().unwrap(), b'a');
    assert_eq!(r.character().unwrap(), b'b');
    // A zero byte or 0xFF in the text is the end of the data.
    assert_eq!(code(stop(&block(b"\0x")).character()), 75003);
    assert_eq!(code(stop(&block(b"\xFFx")).character()), 75003);
}

#[test]
fn floats_take_the_single_precision_tag_unchecked() {
    assert_eq!(
        stop(&tagged(tag::FLOAT, &1.5f32.to_le_bytes()))
            .float()
            .unwrap(),
        1.5
    );
    assert_eq!(code(stop(&doubles(tag::DOUBLE, &[1.0])).float()), 75007);
    assert_eq!(stop(&block(b"0.1")).float().unwrap(), 0.1f32);
    // No finiteness check, even when problems stop the restore.
    let nan = stop(&tagged(tag::FLOAT, &f32::NAN.to_le_bytes()))
        .float()
        .unwrap();
    assert!(nan.is_nan());
}

#[test]
fn doubles_must_be_finite_when_problems_stop() {
    assert_eq!(stop(&doubles(tag::DOUBLE, &[2.5])).double().unwrap(), 2.5);
    assert_eq!(code(stop(&tagged(tag::FLOAT, &[0; 4])).double()), 75007);
    let nan = doubles(tag::DOUBLE, &[f64::NAN]);
    assert_eq!(code(stop(&nan).double()), 75015);
    assert!(reader(&nan, Problems::Continue).double().unwrap().is_nan());
    assert_eq!(stop(&block(b"0x1.8p1")).double().unwrap(), 3.0);
}

#[test]
fn positions_vectors_and_parameter_positions() {
    let p = doubles(tag::POSITION, &[1.0, 2.0, 3.0]);
    assert_eq!(stop(&p).position().unwrap(), [1.0, 2.0, 3.0]);
    assert_eq!(code(stop(&p).vector()), 75007);
    let v = doubles(tag::VECTOR, &[4.0, 5.0, 6.0]);
    assert_eq!(stop(&v).vector().unwrap(), [4.0, 5.0, 6.0]);
    assert_eq!(code(stop(&v).position()), 75007);
    let pp = doubles(tag::PARAM_POSITION, &[0.25, 0.5]);
    assert_eq!(stop(&pp).param_position().unwrap(), [0.25, 0.5]);
    assert_eq!(code(stop(&pp).position()), 75007);
    // From one text block; running out of text is the end of the data.
    assert_eq!(stop(&block(b"1 2 3")).position().unwrap(), [1.0, 2.0, 3.0]);
    assert_eq!(code(stop(&block(b"1 2")).position()), 75003);
    // Each component is checked.
    let bad = doubles(tag::VECTOR, &[1.0, f64::INFINITY, 0.0]);
    assert_eq!(code(stop(&bad).vector()), 75015);
    let kept = reader(&bad, Problems::Continue).vector().unwrap();
    assert_eq!(kept[1], f64::INFINITY);
    // A truncated payload is the end of the data.
    assert_eq!(code(stop(&p[..20]).position()), 75003);
}

#[test]
fn unit_vectors_are_scaled_to_unit_length_or_zero() {
    let v = doubles(tag::VECTOR, &[3.0, 0.0, 4.0]);
    assert_eq!(stop(&v).unit_vector().unwrap(), [0.6, 0.0, 0.8]);
    let tiny = doubles(tag::VECTOR, &[1e-11, 0.0, 0.0]);
    assert_eq!(stop(&tiny).unit_vector().unwrap(), [0.0; 3]);
    // Either side of the bound on the squared length, 1e-20.
    let above = doubles(tag::VECTOR, &[1e-10, 0.0, 0.0]);
    assert_eq!(stop(&above).unit_vector().unwrap(), [1.0, 0.0, 0.0]);
    let below = doubles(tag::VECTOR, &[0.99e-10, 0.0, 0.0]);
    assert_eq!(stop(&below).unit_vector().unwrap(), [0.0; 3]);
    let nan = doubles(tag::VECTOR, &[f64::NAN, 1.0, 0.0]);
    assert_eq!(
        reader(&nan, Problems::Continue).unit_vector().unwrap(),
        [0.0; 3]
    );
    let inf = doubles(tag::VECTOR, &[f64::INFINITY, 1.0, 0.0]);
    let u = reader(&inf, Problems::Continue).unit_vector().unwrap();
    assert!(u[0].is_nan() && u[1] == 0.0 && u[2] == 0.0);
    let p = doubles(tag::POSITION, &[1.0, 0.0, 0.0]);
    assert_eq!(code(stop(&p).unit_vector()), 75007);
}

#[test]
fn transforms_read_a_matrix_a_translation_a_scale_and_three_logicals() {
    let mut bytes = Vec::new();
    for row in [
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [5.0, 6.0, 7.0],
    ] {
        bytes.extend(doubles(tag::VECTOR, &row));
    }
    bytes.extend(doubles(tag::DOUBLE, &[2.0]));
    bytes.extend(block(b"rotate no_reflect"));
    bytes.push(tag::TRUE);
    let t = stop(&bytes).transform().unwrap();
    assert_eq!(
        t.matrix,
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    );
    assert_eq!(t.translation, [5.0, 6.0, 7.0]);
    assert_eq!(t.scale, 2.0);
    assert_eq!((t.rotate, t.reflect, t.shear), (true, false, true));
}

#[test]
fn logicals_from_text() {
    assert!(stop(&block(b"T")).logical().unwrap());
    assert!(!stop(&block(b" F ")).logical().unwrap());
    assert!(stop(&block(b"12")).logical().unwrap());
    assert_eq!(code(stop(&block(b"maybe")).logical()), 75004);
    // A minus without digits fails as an integer read does.
    assert_eq!(code(stop(&block(b"-")).logical()), 75005);
    assert_eq!(code(stop(&block(&[b'x'; 50])).logical()), 75001);
    // A zero byte inside the block does not end it: the empty word there is false, and the
    // zero byte is consumed.
    let bytes = block(b"  \0 5");
    let mut r = stop(&bytes);
    assert!(!r.logical().unwrap());
    assert_eq!(r.integer().unwrap(), 5);
}

#[test]
fn a_zero_byte_inside_a_text_block_is_met_by_the_reads() {
    let bytes = [block(b"1 \0"), tagged(tag::INT, &7i32.to_le_bytes())].concat();
    let mut r = stop(&bytes);
    assert_eq!(r.integer().unwrap(), 1);
    // The block is not used up: the next read meets its zero byte.
    assert!(r.has_pending_text());
    assert_eq!(code(r.integer()), 75003);
    assert_eq!(code(stop(&block(b" \0 ")).double()), 75003);
}

#[test]
fn blank_text_blocks_are_skipped_before_a_value() {
    let bytes = [
        block(b"   "),
        block(b""),
        tagged(tag::INT, &3i32.to_le_bytes()),
    ]
    .concat();
    assert_eq!(stop(&bytes).integer().unwrap(), 3);
}

#[test]
fn subtype_marks_consume_one_byte_of_any_value() {
    for b in [
        tag::SUBTYPE_OPEN,
        tag::SUBTYPE_CLOSE,
        tag::END_RECORD,
        0x00,
        0xFF,
    ] {
        let bytes = [b, tag::INT];
        let mut r = stop(&bytes);
        r.subtype_mark().unwrap();
        assert_eq!(r.offset(), 1);
    }
    assert_eq!(code(stop(&[]).subtype_mark()), 75003);
    // A text block in its place is opened: with text in it, nothing more is consumed; a blank
    // one is dropped and the next tag consumed.
    let opened = [block(b" 7"), vec![tag::SUBTYPE_CLOSE]].concat();
    let mut r = stop(&opened);
    r.subtype_mark().unwrap();
    assert_eq!(r.integer().unwrap(), 7);
    let blank = [block(b"  "), vec![tag::SUBTYPE_CLOSE, tag::INT, 2, 0, 0, 0]].concat();
    let mut r = stop(&blank);
    r.subtype_mark().unwrap();
    assert_eq!(r.integer().unwrap(), 2);
    // With text pending nothing is consumed.
    let bytes = [block(b"5"), vec![tag::SUBTYPE_CLOSE]].concat();
    let mut r = stop(&bytes);
    assert_eq!(r.integer().unwrap_or_default(), 5);
    let pending = [block(b"5 6"), vec![tag::SUBTYPE_CLOSE]].concat();
    let mut r = stop(&pending);
    assert_eq!(r.integer().unwrap(), 5);
    let at = r.offset();
    r.subtype_mark().unwrap();
    assert_eq!(r.offset(), at);
    assert_eq!(r.integer().unwrap(), 6);
}

#[test]
fn type_names_allow_blank_text_blocks_between_their_parts() {
    let mut bytes = vec![tag::SUB_IDENT, 2, b'm', b'y'];
    bytes.extend(block(b"  "));
    bytes.extend([tag::IDENT, 4, b'f', b'a', b'c', b'e']);
    let mut r = stop(&bytes);
    assert_eq!(r.type_name().unwrap(), &bytes[..]);
    // A block with text in it is no name.
    let mut bad = vec![tag::SUB_IDENT, 2, b'm', b'y'];
    bad.extend(block(b" x"));
    bad.extend([tag::IDENT, 1, b'f']);
    let e = stop(&bad).type_name().unwrap_err();
    assert_eq!(e.kind, ErrorKind::MissingTypeName);
    assert_eq!(e.kind.restore_code(), Some(75005));
}

#[test]
fn pointers_never_come_from_text() {
    assert_eq!(
        stop(&tagged(tag::POINTER, &4i32.to_le_bytes()))
            .pointer()
            .unwrap(),
        4
    );
    assert_eq!(code(stop(&block(b"4")).pointer()), 75005);
    assert_eq!(
        code(stop(&tagged(tag::INT, &4i32.to_le_bytes())).pointer()),
        75005
    );
}
