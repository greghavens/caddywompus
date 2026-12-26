//! Subtypes read by their layouts: slots and `ref`, the checks of the fields that hold
//! subtypes, and the problems and errors inside their data.

use Token::{Bool, Double, Enum, Ident, Int, SubtypeClose, SubtypeOpen};
use cw_sab::{ErrorKind, Header, Problems, Restore, SabFile, Token, Writer};

/// A header for kernel 227.3 (restore version 2,270,00x): every version threshold is met.
fn header() -> Header<'static> {
    Header::fusion("ASM 227.3.1.65535 NT", "Sun Dec 20 18:30:00 2026", 1, false).unwrap()
}

/// A stream with an `asmheader` and one `spline-surface` record per entry of `records`,
/// each holding the given field tokens.
fn stream(records: &[Vec<Token<'static>>]) -> Vec<u8> {
    let h = header();
    let mut w = Writer::for_header(&h).unwrap();
    w.record(
        [&b"asmheader"[..]],
        [
            Token::Pointer(-1),
            Int(-1),
            Token::Str("227.3.1.65535".into()),
        ],
    )
    .unwrap();
    for fields in records {
        w.type_name([&b"spline"[..], b"surface"]).unwrap();
        w.tokens(fields.iter().copied()).unwrap();
        w.token(&Token::EndRecord).unwrap();
    }
    w.end_marker(h.marker_word()).unwrap();
    w.into_inner()
}

const STOP: Restore = Restore {
    history: false,
    problems: Problems::Stop,
};

fn error(bytes: &[u8], restore: Restore) -> ErrorKind {
    SabFile::parse(bytes, restore).unwrap_err().kind
}

/// An interval with both ends finite.
fn interval(lo: f64, hi: f64) -> [Token<'static>; 4] {
    [Bool(true), Double(lo), Bool(true), Double(hi)]
}

/// 2D spline data of degree 1 with one span.
fn bs2() -> Vec<Token<'static>> {
    vec![
        Ident(b"nubs"),
        Int(1),
        Enum(0),
        Int(2),
        Double(0.0),
        Int(1),
        Double(1.0),
        Int(1),
        Double(0.0),
        Double(0.0),
        Double(1.0),
        Double(0.0),
    ]
}

/// Spline surface data of degree 1 by 1 with one span each way.
fn bs3_surface() -> Vec<Token<'static>> {
    let mut f = vec![
        Ident(b"nubs"),
        Int(1),
        Int(1),
        Enum(0),
        Enum(0),
        Enum(0),
        Enum(0),
        Int(2),
        Int(2),
    ];
    for _ in 0..2 {
        f.extend([Double(0.0), Int(1), Double(1.0), Int(1)]);
    }
    for _ in 0..4 {
        f.extend([Double(0.0), Double(0.0), Double(0.0)]);
    }
    f
}

/// Exact spline surface data, approximated in full (`level` 0) or not at all (2).
fn exactsur(level: i64) -> Vec<Token<'static>> {
    let mut f = vec![SubtypeOpen, Ident(b"exactsur"), Int(0), Enum(level)];
    if level == 0 {
        f.extend(bs3_surface());
        f.push(Double(1e-6));
    } else {
        f.extend(interval(0.0, 1.0));
        f.extend(interval(0.0, 1.0));
        f.extend([Enum(0), Enum(0), Enum(0), Enum(0)]);
    }
    // Discontinuities in u and v, no regions.
    f.extend([Int(0), Int(0), Int(0), Int(0), Int(0), Int(0), Bool(false)]);
    f.extend(interval(0.0, 1.0));
    f.extend(interval(0.0, 1.0));
    f.extend([Enum(0), SubtypeClose]);
    f
}

/// An explicit parameter curve's data on the surface `surface` (field tokens).
fn exppc(spline: Vec<Token<'static>>, surface: Vec<Token<'static>>) -> Vec<Token<'static>> {
    let mut f = vec![SubtypeOpen, Ident(b"exp_par_cur")];
    f.extend(spline);
    f.push(Double(1e-6));
    f.extend(surface);
    f.push(SubtypeClose);
    f
}

/// A plane's data as an embedded surface.
fn plane() -> Vec<Token<'static>> {
    let mut f = vec![
        Ident(b"plane"),
        Token::Position([0.0; 3]),
        Token::Vector([0.0, 0.0, 1.0]),
        Token::Vector([1.0, 0.0, 0.0]),
        Bool(false),
    ];
    f.extend([Bool(false), Bool(false), Bool(false), Bool(false)]);
    f
}

#[test]
fn subtypes_take_slots_that_ref_names_later() {
    let ok = stream(&[
        exactsur(0),
        vec![SubtypeOpen, Ident(b"ref"), Int(0), SubtypeClose],
    ]);
    let file = SabFile::parse(&ok, STOP).unwrap();
    assert_eq!(file.entity_record_count(), 3);
    assert_eq!(file.to_vec().unwrap(), ok);
    // One subtype read: slot 1 is not there.
    let bad = stream(&[
        exactsur(0),
        vec![SubtypeOpen, Ident(b"ref"), Int(1), SubtypeClose],
    ]);
    assert_eq!(error(&bad, STOP), ErrorKind::UnknownSubtype(1));
}

#[test]
fn exact_surface_data_needs_its_approximation() {
    let kind = error(&stream(&[exactsur(2)]), Restore::FUSION_BODY);
    assert_eq!(kind.restore_code(), Some(65001));
}

#[test]
fn a_surface_field_takes_only_spline_surface_data() {
    // The parameter curve's surface is a spline whose data is a parameter curve's.
    let mut spline = vec![Ident(b"spline"), Bool(false)];
    spline.extend(exppc(bs2(), plane()));
    spline.extend([Bool(false), Bool(false), Bool(false), Bool(false)]);
    let kind = error(&stream(&[exppc(bs2(), spline)]), Restore::FUSION_BODY);
    assert_eq!(kind.restore_code(), Some(78000));
    // On a plane it reads.
    SabFile::parse(&stream(&[exppc(bs2(), plane())]), STOP).unwrap();
}

#[test]
fn embedded_kinds_and_spline_data_are_checked() {
    let mut planar = plane();
    planar[0] = Ident(b"planar");
    let kind = error(&stream(&[exppc(bs2(), planar)]), Restore::FUSION_BODY);
    assert_eq!(kind.restore_code(), Some(73006));
    // One knot is a hard error; an unknown spline kind too.
    let mut one_knot = bs2();
    one_knot[3] = Int(1);
    let kind = error(&stream(&[exppc(one_knot, plane())]), Restore::FUSION_BODY);
    assert_eq!(kind.restore_code(), Some(90000));
    let mut odd = bs2();
    odd[0] = Ident(b"nurb");
    let kind = error(&stream(&[exppc(odd, plane())]), Restore::FUSION_BODY);
    assert_eq!(kind.restore_code(), Some(89001));
}

#[test]
fn problems_in_subtype_data_follow_the_restore() {
    // No surface under a parameter curve is a problem: the restore stops on it or carries
    // on with it.
    let null = stream(&[exppc(bs2(), vec![Ident(b"null_surface")])]);
    let kind = error(&null, STOP);
    assert_eq!(kind.restore_code(), Some(75015));
    let file = SabFile::parse(&null, Restore::FUSION_BODY).unwrap();
    assert_eq!(file.to_vec().unwrap(), null);
    // Decreasing knots likewise.
    let mut back = bs2();
    back[6] = Double(-1.0);
    let back = stream(&[exppc(back, plane())]);
    assert_eq!(error(&back, STOP).restore_code(), Some(75015));
    SabFile::parse(&back, Restore::FUSION_BODY).unwrap();
}

#[test]
fn data_the_kernel_cannot_read_on_past_fails_in_every_restore() {
    // A subset surface over a plane.
    let mut sub = vec![SubtypeOpen, Ident(b"subsur"), Int(0)];
    sub.extend(interval(0.0, 1.0));
    sub.extend(interval(0.0, 1.0));
    sub.extend(plane());
    sub.push(SubtypeClose);
    let bytes = stream(&[sub]);
    for restore in [STOP, Restore::FUSION_BODY] {
        assert_eq!(error(&bytes, restore).restore_code(), Some(75015));
    }
}

#[test]
fn a_plane_needs_a_normal_or_an_axis() {
    // A zero normal (a unit vector read from a tiny vector) with a zero axis leaves no U
    // axis to build: a hard error in every restore.
    let mut flat = plane();
    flat[2] = Token::Vector([1e-11, 0.0, 0.0]);
    flat[3] = Token::Vector([0.0; 3]);
    let kind = error(&stream(&[exppc(bs2(), flat.clone())]), Restore::FUSION_BODY);
    assert_eq!(kind.restore_code(), Some(73007));
    // With an axis it reads, and a slanted axis on a real normal is only replaced.
    flat[3] = Token::Vector([1.0, 0.0, 0.0]);
    SabFile::parse(&stream(&[exppc(bs2(), flat)]), STOP).unwrap();
    let mut slanted = plane();
    slanted[3] = Token::Vector([1.0, 0.0, 1.0]);
    SabFile::parse(&stream(&[exppc(bs2(), slanted)]), STOP).unwrap();
}
