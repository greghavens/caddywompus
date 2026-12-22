//! The binary encoding (SAB), through cw-sab's tokenizer and writer.

use cw_sab::{Format, Header as SabHeader, Magic, Str, Token, Tokenizer, Writer};

use super::model::{Decoded, Field, Header, RawRecord, Record, Tok, bad};
use crate::error::Result;

fn sab_err(e: &cw_sab::SabError) -> crate::error::TranslatorError {
    bad(format!("binary stream: {e}"))
}

/// Whether `data` starts with a binary signature.
#[must_use]
pub fn is_binary(data: &[u8]) -> bool {
    Magic::parse(data).is_some()
}

/// Encodes `records` after `header`. `legacy` selects the `ACIS BinaryFile` signature
/// (otherwise `ASM BinaryFile4`); `end_word` is the product word of the end marker
/// (`ACIS` or `ASM`).
///
/// # Errors
/// A value the stream cannot hold (an integer beyond 32 bits).
pub fn encode(
    header: &Header,
    records: &[Record],
    legacy: bool,
    end_word: &str,
) -> Result<Vec<u8>> {
    let h = SabHeader {
        magic: if legacy { Magic::Legacy } else { Magic::ASM4 },
        format: Format::LE4,
        version: header.version,
        record_count: header.records,
        entity_count: header.entities,
        flags: header.flags,
        product_id: Str::from(header.product.as_str()),
        kernel_version: Str::from(header.kernel.as_str()),
        save_date: Str::from(header.date.as_str()),
        units: header.units,
        resabs: header.resabs,
        resnor: header.resnor,
    };
    let mut w = Writer::for_header(&h).map_err(|e| sab_err(&e))?;
    for r in records {
        let parts: Vec<&[u8]> = r.name.split('-').map(str::as_bytes).collect();
        let fields: Vec<Token<'_>> = r
            .fields
            .iter()
            .filter(|f| !matches!(f, Field::Newline))
            .map(|f| match f {
                Field::Ptr(p) => Token::Pointer(*p),
                Field::Int(v) => Token::Int(*v),
                Field::Real(v) => Token::Double(*v),
                Field::Str(s) => Token::Str(Str::from(s.as_str())),
                Field::Bool(b, _, _) => Token::Bool(*b),
                Field::Enum(v, _) => Token::Enum(*v),
                Field::Pos(v) => Token::Position(*v),
                Field::Dir(v) => Token::Vector(*v),
                Field::Word(s) => Token::Ident(s.as_bytes()),
                Field::Open => Token::SubtypeOpen,
                Field::Close | Field::Newline => Token::SubtypeClose,
            })
            .collect();
        w.record(parts, fields).map_err(|e| sab_err(&e))?;
    }
    w.type_name([&b"End"[..], b"of", end_word.as_bytes(), b"data"])
        .map_err(|e| sab_err(&e))?;
    Ok(w.into_inner())
}

/// Decodes a binary stream: the header and every record before the end marker or the
/// history section.
///
/// # Errors
/// A stream that does not tokenise, or a record cut short.
pub fn decode(data: &[u8]) -> Result<Decoded> {
    let (h, start) = SabHeader::parse(data).map_err(|e| sab_err(&e))?;
    let text = |s: Str<'_>| String::from_utf8_lossy(s.bytes).into_owned();
    let header = Header {
        version: h.version,
        records: h.record_count,
        entities: h.entity_count,
        flags: h.flags,
        product: text(h.product_id),
        kernel: text(h.kernel_version),
        date: text(h.save_date),
        units: h.units,
        resabs: h.resabs,
        resnor: h.resnor,
    };
    let records = decode_records(&mut Tokenizer::at(data, start, h.format()))?;
    Ok(Decoded { header, records })
}

fn next<'a>(t: &mut Tokenizer<'a>) -> Result<Option<Token<'a>>> {
    t.next_token().map_err(|e| sab_err(&e))
}

fn decode_records(t: &mut Tokenizer<'_>) -> Result<Vec<RawRecord>> {
    let mut records = Vec::new();
    loop {
        // The type name: sub-identifiers then an identifier.
        let mut parts: Vec<String> = Vec::new();
        loop {
            match next(t)? {
                Some(Token::SubIdent(n)) => parts.push(String::from_utf8_lossy(n).into_owned()),
                Some(Token::Ident(n)) => {
                    parts.push(String::from_utf8_lossy(n).into_owned());
                    break;
                }
                None => return Err(bad("binary stream ends without an end marker")),
                Some(other) => {
                    return Err(bad(format!("binary record starts with {other:?}")));
                }
            }
        }
        let name = parts.join("-");
        if name.starts_with("End-of-") || name.starts_with("Begin-of-") {
            return Ok(records);
        }
        let mut toks = Vec::new();
        loop {
            let tok = match next(t)? {
                None => return Err(bad(format!("record {name} cut short"))),
                // A byte that is no tag ends the record as the end token does.
                Some(Token::EndRecord | Token::Unknown(_)) => break,
                Some(Token::Byte(v) | Token::Char(v)) => Tok::Int(i64::from(v)),
                Some(Token::Short(v)) => Tok::Int(i64::from(v)),
                Some(Token::Int(v) | Token::Int64(v)) => Tok::Int(v),
                Some(Token::Float(v)) => Tok::Real(f64::from(v)),
                Some(Token::Double(v)) => Tok::Real(v),
                Some(Token::Str(s)) => Tok::Str(String::from_utf8_lossy(s.bytes).into_owned()),
                Some(Token::Bool(b)) => Tok::Bool(b),
                Some(Token::Pointer(p)) => Tok::Ptr(p),
                Some(Token::Ident(n) | Token::SubIdent(n)) => {
                    Tok::Ident(String::from_utf8_lossy(n).into_owned())
                }
                Some(Token::SubtypeOpen) => Tok::Open,
                Some(Token::SubtypeClose) => Tok::Close,
                Some(Token::Position(v)) => Tok::Pos(v),
                Some(Token::Vector(v)) => Tok::Dir(v),
                Some(Token::Enum(v)) => Tok::Enum(v),
                Some(Token::ParamPosition([u, v])) => {
                    toks.push(Tok::Real(u));
                    Tok::Real(v)
                }
                // An embedded text block holds values in their text spelling.
                Some(Token::Text(b)) => {
                    let words: Vec<String> = String::from_utf8_lossy(b)
                        .split_whitespace()
                        .map(str::to_string)
                        .collect();
                    toks.extend(words.into_iter().map(Tok::Word));
                    continue;
                }
            };
            toks.push(tok);
        }
        records.push(RawRecord { name, toks });
    }
}
