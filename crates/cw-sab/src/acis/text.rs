//! The text encoding (SAT): three header lines, one record per line ending in `#`, and
//! the end marker.

use super::Result;
use super::model::{Decoded, Field, Header, RawRecord, Record, Tok, bad, parse_real};

/// Whether `data` looks like text records (its first word is the version number).
#[must_use]
pub fn is_text(data: &[u8]) -> bool {
    let head = &data[..data.len().min(64)];
    let s = String::from_utf8_lossy(head);
    s.split_whitespace()
        .next()
        .is_some_and(|w| w.parse::<i64>().is_ok())
}

/// Splits the words of a text body into tokens, cutting counted strings (`@n text`) out
/// whole. The counts are in bytes, and a string may end inside a multibyte character, so
/// the body is taken as bytes throughout. Returns the tokens with `None` standing for a
/// record end (`#`).
fn tokens(b: &[u8]) -> Vec<Option<Tok>> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        if b[i].is_ascii_whitespace() {
            i += 1;
            continue;
        }
        let start = i;
        while i < b.len() && !b[i].is_ascii_whitespace() {
            i += 1;
        }
        let word = String::from_utf8_lossy(&b[start..i]);
        let word = word.as_ref();
        if let Some(n) = word.strip_prefix('@').and_then(|n| n.parse::<usize>().ok()) {
            // One separator, then exactly n bytes.
            let s = (i + 1).min(b.len());
            let e = s.saturating_add(n).min(b.len());
            out.push(Some(Tok::Str(
                String::from_utf8_lossy(&b[s..e]).into_owned(),
            )));
            i = e;
            continue;
        }
        match word {
            "#" => out.push(None),
            "{" => out.push(Some(Tok::Open)),
            "}" => out.push(Some(Tok::Close)),
            _ => {
                if let Some(w) = word.strip_suffix('#') {
                    out.push(Some(Tok::Word(w.to_string())));
                    out.push(None);
                } else {
                    out.push(Some(Tok::Word(word.to_string())));
                }
            }
        }
    }
    out
}

/// The strings of the second header line: counted (`@n text` or `n text`) fields.
fn header_strings(b: &[u8]) -> Vec<String> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        while i < b.len() && b[i].is_ascii_whitespace() {
            i += 1;
        }
        if i < b.len() && b[i] == b'@' {
            i += 1;
        }
        let start = i;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
        let digits = String::from_utf8_lossy(&b[start..i]);
        let Ok(n) = digits.parse::<usize>() else {
            break;
        };
        let s = (i + 1).min(b.len());
        let e = s.saturating_add(n).min(b.len());
        out.push(String::from_utf8_lossy(&b[s..e]).into_owned());
        i = e;
    }
    out
}

/// Decodes text records.
///
/// # Errors
/// A missing header line, or records that do not end.
pub fn decode(data: &[u8]) -> Result<Decoded> {
    let mut lines = data.splitn(4, |b| *b == b'\n');
    let first = String::from_utf8_lossy(lines.next().unwrap_or_default());
    let ints: Vec<i64> = first
        .split_whitespace()
        .map(|w| w.parse().map_err(|_| bad("header line 1")))
        .collect::<Result<_>>()?;
    let version = *ints.first().ok_or_else(|| bad("empty header line"))?;
    let strings = header_strings(lines.next().ok_or_else(|| bad("missing header line 2"))?);
    let third = lines.next().ok_or_else(|| bad("missing header line 3"))?;
    let third = String::from_utf8_lossy(third);
    // Each value has its place: one that cannot be read leaves the others in theirs.
    let reals: Vec<Option<f64>> = third.split_whitespace().map(parse_real).collect();
    let real = |k: usize| reals.get(k).copied().flatten();
    let header = Header {
        version,
        records: ints.get(1).copied().unwrap_or(0),
        entities: ints.get(2).copied().unwrap_or(0),
        flags: ints.get(3).copied().unwrap_or(0),
        product: strings.first().cloned().unwrap_or_default(),
        kernel: strings.get(1).cloned().unwrap_or_default(),
        date: strings.get(2).cloned().unwrap_or_default(),
        // Not a number is no usable unit.
        units: real(0).unwrap_or(f64::NAN),
        resabs: real(1).unwrap_or(1e-6),
        resnor: real(2).unwrap_or(1e-10),
    };
    let body = lines.next().unwrap_or_default();
    let mut records = Vec::new();
    let mut it = tokens(body).into_iter().peekable();
    loop {
        let Some(first) = it.next() else {
            return Err(bad("text records end without an end marker"));
        };
        let Some(Tok::Word(mut name)) = first else {
            return Err(bad("a text record does not start with its name"));
        };
        // An optional sequence number before the name.
        if name.len() > 1 && name.starts_with('-') && name[1..].bytes().all(|c| c.is_ascii_digit())
        {
            match it.next() {
                Some(Some(Tok::Word(n))) => name = n,
                _ => return Err(bad("a sequence number without a record")),
            }
        }
        if name.starts_with("End-of-") || name.starts_with("Begin-of-") {
            break;
        }
        let mut toks = Vec::new();
        loop {
            match it.next() {
                None => return Err(bad(format!("record {name} does not end"))),
                Some(None) => break,
                Some(Some(t)) => toks.push(t),
            }
        }
        records.push(RawRecord { name, toks });
    }
    Ok(Decoded { header, records })
}

/// A real as the kernel prints it: C `%.19g` with the exact decimal expansion rounded to
/// 19 significant digits, trailing zeros removed, the exponent form for exponents below
/// -4 or from 19 on (at least two exponent digits).
#[must_use]
pub fn real(v: f64) -> String {
    if v.is_nan() {
        return "nan".into();
    }
    if v.is_infinite() {
        return if v > 0.0 { "inf".into() } else { "-inf".into() };
    }
    if v == 0.0 {
        return if v.is_sign_negative() {
            "-0".into()
        } else {
            "0".into()
        };
    }
    const P: i32 = 19;
    let e = format!("{v:.18e}");
    let (mant, exp) = e.split_once('e').unwrap_or((&e, "0"));
    let x: i32 = exp.parse().unwrap_or(0);
    let trim = |s: &str| -> String {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_string()
        } else {
            s.to_string()
        }
    };
    if !(-4..P).contains(&x) {
        format!(
            "{}e{}{:02}",
            trim(mant),
            if x < 0 { '-' } else { '+' },
            x.unsigned_abs()
        )
    } else {
        let decimals = usize::try_from(P - 1 - x).unwrap_or(0);
        trim(&format!("{v:.decimals$}"))
    }
}

/// A header line-2 string: its length, a space, the text (no `@`).
fn header_string(s: &str) -> String {
    format!("{} {s} ", s.len())
}

/// Encodes a header and records as text. `counted` selects the `@`-counted string form
/// of records (save version 7.0 and later).
#[must_use]
pub fn encode(header: &Header, records: &[Record], end_marker: &str, counted: bool) -> String {
    let mut out = format!(
        "{} {} {} {} ",
        header.version, header.records, header.entities, header.flags
    );
    if header.records == 0 {
        // Room the kernel keeps for rewriting the record count.
        out.push_str("          ");
    }
    out.push('\n');
    out.push_str(&header_string(&header.product));
    out.push_str(&header_string(&header.kernel));
    out.push_str(&header_string(&header.date));
    out.push('\n');
    for v in [header.units, header.resabs, header.resnor] {
        out.push_str(&real(v));
        out.push(' ');
    }
    out.push('\n');
    for r in records {
        out.push_str(&r.name);
        out.push(' ');
        for f in &r.fields {
            match f {
                Field::Ptr(p) => out.push_str(&format!("${p} ")),
                Field::Int(v) => out.push_str(&format!("{v} ")),
                Field::Real(v) => {
                    out.push_str(&real(*v));
                    out.push(' ');
                }
                Field::Str(s) if counted => out.push_str(&format!("@{} {s} ", s.len())),
                Field::Str(s) => out.push_str(&format!("{} {s} ", s.len())),
                Field::Bool(b, f, t) => {
                    out.push_str(if *b { t } else { f });
                    out.push(' ');
                }
                Field::Enum(_, w) | Field::Word(w) => {
                    out.push_str(w);
                    out.push(' ');
                }
                Field::Pos(v) | Field::Dir(v) => {
                    for x in v {
                        out.push_str(&real(*x));
                        out.push(' ');
                    }
                }
                Field::Open => out.push_str("{ "),
                Field::Close => out.push_str("} "),
                Field::Newline => out.push_str("\n\t"),
            }
        }
        out.push_str("#\n");
    }
    out.push_str(end_marker);
    out.push(' ');
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Counts are bytes: one that ends inside a character, or far past the data, cuts the
    /// string there and the rest still reads.
    #[test]
    fn a_counted_string_may_end_inside_a_character() {
        let file = |body: &str| {
            format!("700 0 1 0\n@1 \u{e4} @99999999999999999999 x\n10 1e-06 1e-10\n{body}")
        };
        let d = decode(file("name @2 a\u{e4} 7 #\nEnd-of-ACIS-data ").as_bytes()).unwrap();
        let toks = &d.records[0].toks;
        assert!(
            matches!(&toks[0], Tok::Str(s) if s.starts_with('a')),
            "{toks:?}"
        );
        assert_eq!(toks.last(), Some(&Tok::Word("7".into())));
        let huge = file("name @18446744073709551615 a\u{e4} 7 #\nEnd-of-ACIS-data ");
        assert!(decode(huge.as_bytes()).is_err());
    }
}
