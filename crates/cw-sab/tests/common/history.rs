//! Building well-formed history sections for synthetic streams.

use cw_sab::{Marker, Token, Writer};

/// The fields of a `history_stream` record whose history attribute is entity `attrib`; the
/// fourth integer is present from version 7.0 on (`modern`).
pub fn history_stream_fields(attrib: i64, modern: bool) -> Vec<Token<'static>> {
    let mut f = vec![Token::Int(1), Token::Int(0), Token::Int(0)];
    if modern {
        f.push(Token::Int(-1));
    }
    f.extend([
        Token::Pointer(0),
        Token::Pointer(0),
        Token::Pointer(-1),
        Token::Pointer(attrib),
    ]);
    f
}

/// The fields of `delta_state` record `index` with one bulletin board holding one bulletin
/// between entities `old` and `new`; boards and bulletins are named before version 7.0
/// (`modern` false).
pub fn delta_state_fields(index: i64, old: i64, new: i64, modern: bool) -> Vec<Token<'static>> {
    let mut f = vec![
        Token::Int(1),
        Token::Int(0),
        Token::Int(1),
        Token::Pointer(-1),
        Token::Pointer(-1),
        Token::Pointer(index),
        Token::Pointer(-1),
        Token::Pointer(0),
        Token::Bool(true),
        Token::Str("step".into()),
        Token::Int(1),
    ];
    if !modern {
        f.push(Token::Ident(b"bulletin_board"));
    }
    f.extend([Token::Pointer(index), Token::Int(2), Token::Int(1)]);
    if !modern {
        f.push(Token::Ident(b"bulletin"));
    }
    f.extend([
        Token::Pointer(old),
        Token::Pointer(new),
        Token::Int(0),
        Token::Int(0),
        Token::Int(1),
        Token::Pointer(index),
    ]);
    f
}

/// Writes a history section with one `history_stream` record (history attribute `attrib`)
/// and one `delta_state` record whose bulletin links entities `old` and `new`.
pub fn write_history_section(
    w: &mut Writer,
    word: &[u8],
    attrib: i64,
    old: i64,
    new: i64,
    modern: bool,
) {
    w.marker(Marker::BeginHistory, word).unwrap();
    w.record(
        [&b"history_stream"[..]],
        history_stream_fields(attrib, modern),
    )
    .unwrap();
    w.record(
        [&b"delta_state"[..]],
        delta_state_fields(0, old, new, modern),
    )
    .unwrap();
    w.marker(Marker::EndHistory, word).unwrap();
}

/// Writes a history attribute record owned by entity `owner`.
pub fn write_history_attrib(w: &mut Writer, owner: i64) {
    w.record(
        [&b"history"[..], b"attrib"],
        [
            Token::Pointer(-1),
            Token::Pointer(-1),
            Token::Pointer(owner),
        ],
    )
    .unwrap();
}
