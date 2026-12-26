//! Tokens of User Language source text.
//!
//! The source is read as bytes. A backslash directly before a line end joins the
//! two lines (inside and outside string constants). Blanks, tabs, line ends and
//! both comment forms (`/* ... */`, not nested, and `// ...` to the line end) separate
//! tokens. Directives (`#include`, `#require`, `#usage`) are recognised at the start
//! of a line (after blanks) and become directive tokens.

use super::error::{UlpError, UlpResult};

/// A token with the line it starts on (1-based) and the source file index.
#[derive(Clone, Debug, PartialEq)]
pub struct Token {
    /// What the token is.
    pub kind: Tok,
    /// Line number, 1-based.
    pub line: u32,
    /// Index of the source file the token came from.
    pub file: u16,
}

/// Token kinds.
#[derive(Clone, Debug, PartialEq)]
pub enum Tok {
    /// Identifier or keyword.
    Ident(String),
    /// Integer constant (already reduced to 32 bits).
    Int(i32),
    /// Real constant.
    Real(f64),
    /// Character constant.
    Char(u8),
    /// String constant (one literal; adjacent literals are joined by the parser).
    Str(Vec<u8>),
    /// Operator or punctuator.
    Punct(&'static str),
    /// `#include "file"`.
    Include(Vec<u8>),
    /// `#require <real>`.
    Require(f64),
    /// `#usage "text"[, "text" ...]` (each text already joined from adjacent literals).
    Usage(Vec<Vec<u8>>),
    /// End of the source.
    Eof,
}

const PUNCTS: &[&str] = &[
    "<<=", ">>=", "++", "--", "<<", ">>", "<=", ">=", "==", "!=", "&&", "||", "+=", "-=", "*=",
    "/=", "%=", "&=", "^=", "|=", "(", ")", "[", "]", "{", "}", ",", ";", ":", "?", "=", "+", "-",
    "*", "/", "%", "<", ">", "!", "~", "&", "^", "|", ".",
];

/// Removes backslash-newline pairs (also backslash-CR-LF) while keeping a map from
/// output positions to original line numbers.
fn splice_lines(src: &[u8]) -> (Vec<u8>, Vec<u32>) {
    let mut out = Vec::with_capacity(src.len());
    let mut lines = Vec::with_capacity(src.len());
    let mut line = 1u32;
    let mut i = 0;
    while i < src.len() {
        let c = src[i];
        if c == b'\\' {
            if src.get(i + 1) == Some(&b'\n') {
                i += 2;
                line += 1;
                continue;
            }
            if src.get(i + 1) == Some(&b'\r') && src.get(i + 2) == Some(&b'\n') {
                i += 3;
                line += 1;
                continue;
            }
        }
        out.push(c);
        lines.push(line);
        if c == b'\n' {
            line += 1;
        }
        i += 1;
    }
    (out, lines)
}

/// Reads one escape sequence after the backslash at `s[*i]`; advances `*i`.
fn escape(s: &[u8], i: &mut usize) -> u8 {
    let c = s.get(*i).copied().unwrap_or(b'\\');
    *i += 1;
    match c {
        b'a' => 7,
        b'b' => 8,
        b'f' => 12,
        b'n' => b'\n',
        b'r' => b'\r',
        b't' => b'\t',
        b'v' => 11,
        b'0'..=b'7' => {
            let mut v: u32 = u32::from(c - b'0');
            let mut n = 1;
            while n < 3 {
                match s.get(*i) {
                    Some(d @ b'0'..=b'7') => {
                        v = v * 8 + u32::from(d - b'0');
                        *i += 1;
                        n += 1;
                    }
                    _ => break,
                }
            }
            (v & 0xff) as u8
        }
        b'x' => {
            let mut v: u32 = 0;
            let mut n = 0;
            while n < 2 {
                match s.get(*i).and_then(|d| (*d as char).to_digit(16)) {
                    Some(d) => {
                        v = v * 16 + d;
                        *i += 1;
                        n += 1;
                    }
                    None => break,
                }
            }
            v as u8
        }
        other => other,
    }
}

fn is_ident_start(c: u8) -> bool {
    c.is_ascii_alphabetic() || c == b'_'
}

fn is_ident(c: u8) -> bool {
    c.is_ascii_alphanumeric() || c == b'_'
}

/// Tokenises one source file.
pub fn tokenize(src: &[u8], file: u16, file_name: &str) -> UlpResult<Vec<Token>> {
    scan(src, file, file_name, true)
}
fn scan(src: &[u8], file: u16, file_name: &str, directives: bool) -> UlpResult<Vec<Token>> {
    let (s, lines) = splice_lines(src);
    let mut out = Vec::new();
    let mut i = 0;
    let mut at_line_start = true;
    let line_of = |i: usize| -> u32 {
        lines
            .get(i)
            .copied()
            .unwrap_or_else(|| lines.last().copied().unwrap_or(1))
    };
    let err = |i: usize, msg: &str| UlpError::syntax(file_name, line_of(i), msg);
    while i < s.len() {
        let c = s[i];
        if c == b'\n' {
            at_line_start = true;
            i += 1;
            continue;
        }
        if c == b' ' || c == b'\t' || c == b'\r' || c == 0x0b || c == 0x0c {
            i += 1;
            continue;
        }
        if c == b'/' && s.get(i + 1) == Some(&b'*') {
            let start = i;
            i += 2;
            loop {
                if i + 1 >= s.len() {
                    return Err(err(start, "unterminated comment"));
                }
                if s[i] == b'*' && s[i + 1] == b'/' {
                    i += 2;
                    break;
                }
                i += 1;
            }
            continue;
        }
        if c == b'/' && s.get(i + 1) == Some(&b'/') {
            while i < s.len() && s[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        let line = line_of(i);
        if directives && c == b'#' && at_line_start {
            let start = i;
            i += 1;
            while i < s.len() && (s[i] == b' ' || s[i] == b'\t') {
                i += 1;
            }
            let ws = i;
            while i < s.len() && is_ident(s[i]) {
                i += 1;
            }
            let word = String::from_utf8_lossy(&s[ws..i]).to_string();
            // The rest of the directive is tokenised normally; the directive's
            // arguments are collected from the following tokens.
            let rest_start = i;
            match word.as_str() {
                "include" | "require" | "usage" => {}
                _ => return Err(err(start, &format!("unknown directive '#{word}'"))),
            }
            // Collect the argument tokens: for #include and #require up to the end
            // of the line; for #usage the string list may span lines (until a token
            // that cannot continue it).
            let mut sub = Vec::new();
            let mut j = rest_start;

            if word == "usage" {
                // Tokenise greedily: strings and commas.
                let mut texts: Vec<Vec<u8>> = vec![Vec::new()];
                let mut expect_str = true;
                let mut last_end = rest_start;
                loop {
                    // skip whitespace and comments
                    loop {
                        while j < s.len() && s[j].is_ascii_whitespace() {
                            j += 1;
                        }
                        if j + 1 < s.len() && s[j] == b'/' && s[j + 1] == b'*' {
                            j += 2;
                            while j + 1 < s.len() && !(s[j] == b'*' && s[j + 1] == b'/') {
                                j += 1;
                            }
                            j += 2;
                            continue;
                        }
                        if j + 1 < s.len() && s[j] == b'/' && s[j + 1] == b'/' {
                            while j < s.len() && s[j] != b'\n' {
                                j += 1;
                            }
                            continue;
                        }
                        break;
                    }
                    if j < s.len() && s[j] == b'"' {
                        j += 1;
                        let last = texts.last_mut().unwrap();
                        loop {
                            match s.get(j) {
                                None | Some(b'\n') => return Err(err(j, "unterminated string")),
                                Some(b'"') => {
                                    j += 1;
                                    break;
                                }
                                Some(b'\\') => {
                                    j += 1;
                                    last.push(escape(&s, &mut j));
                                }
                                Some(&b) => {
                                    last.push(b);
                                    j += 1;
                                }
                            }
                        }
                        last_end = j;
                        expect_str = false;
                        continue;
                    }
                    if !expect_str && j < s.len() && s[j] == b',' {
                        j += 1;
                        texts.push(Vec::new());
                        expect_str = true;
                        continue;
                    }
                    break;
                }
                if expect_str {
                    return Err(err(start, "string constant expected after #usage"));
                }
                out.push(Token {
                    kind: Tok::Usage(texts),
                    line,
                    file,
                });
                i = last_end;
                at_line_start = false;
                continue;
            }
            while j < s.len() && s[j] != b'\n' {
                j += 1;
            }
            let tok_end = j;
            sub.extend_from_slice(&s[rest_start..tok_end]);
            let toks = scan(&sub, file, file_name, false).map_err(|mut e| {
                e.line = line;
                e
            })?;
            match word.as_str() {
                "include" => match toks.first().map(|t| &t.kind) {
                    Some(Tok::Str(name)) => out.push(Token {
                        kind: Tok::Include(name.clone()),
                        line,
                        file,
                    }),
                    _ => return Err(err(start, "file name expected after #include")),
                },
                _ => {
                    let v = match toks.first().map(|t| &t.kind) {
                        Some(Tok::Real(r)) => *r,
                        Some(Tok::Int(n)) => f64::from(*n),
                        _ => return Err(err(start, "version number expected after #require")),
                    };
                    out.push(Token {
                        kind: Tok::Require(v),
                        line,
                        file,
                    });
                }
            }
            i = tok_end;
            continue;
        }
        at_line_start = false;
        if is_ident_start(c) {
            let st = i;
            while i < s.len() && is_ident(s[i]) {
                i += 1;
            }
            out.push(Token {
                kind: Tok::Ident(String::from_utf8_lossy(&s[st..i]).into_owned()),
                line,
                file,
            });
            continue;
        }
        if c.is_ascii_digit() || (c == b'.' && s.get(i + 1).is_some_and(u8::is_ascii_digit)) {
            let st = i;
            // Hexadecimal.
            if c == b'0' && matches!(s.get(i + 1), Some(b'x') | Some(b'X')) {
                i += 2;
                let ds = i;
                while i < s.len() && s[i].is_ascii_hexdigit() {
                    i += 1;
                }
                let txt = std::str::from_utf8(&s[ds..i]).unwrap_or("0");
                let v = u64::from_str_radix(if txt.is_empty() { "0" } else { txt }, 16)
                    .unwrap_or(u64::MAX);
                out.push(Token {
                    kind: Tok::Int(v as u32 as i32),
                    line,
                    file,
                });
                continue;
            }
            while i < s.len() && s[i].is_ascii_digit() {
                i += 1;
            }
            let mut real = false;
            if i < s.len() && s[i] == b'.' {
                real = true;
                i += 1;
                while i < s.len() && s[i].is_ascii_digit() {
                    i += 1;
                }
            }
            if i < s.len() && (s[i] == b'e' || s[i] == b'E') {
                let mut k = i + 1;
                if k < s.len() && (s[k] == b'+' || s[k] == b'-') {
                    k += 1;
                }
                if k < s.len() && s[k].is_ascii_digit() {
                    real = true;
                    while k < s.len() && s[k].is_ascii_digit() {
                        k += 1;
                    }
                    i = k;
                }
            }
            let txt = std::str::from_utf8(&s[st..i]).unwrap_or("0");
            if real {
                let v: f64 = txt.parse().map_err(|_| err(st, "invalid real constant"))?;
                out.push(Token {
                    kind: Tok::Real(v),
                    line,
                    file,
                });
            } else {
                let v = if txt.len() > 1 && txt.starts_with('0') {
                    let mut v: u64 = 0;
                    for b in txt.bytes() {
                        if !(b'0'..=b'7').contains(&b) {
                            return Err(err(st, "invalid octal constant"));
                        }
                        v = v.wrapping_mul(8).wrapping_add(u64::from(b - b'0'));
                    }
                    v
                } else {
                    let mut v: u64 = 0;
                    for b in txt.bytes() {
                        v = v.wrapping_mul(10).wrapping_add(u64::from(b - b'0'));
                    }
                    v
                };
                out.push(Token {
                    kind: Tok::Int(v as u32 as i32),
                    line,
                    file,
                });
            }
            continue;
        }
        if c == b'\'' {
            i += 1;
            let v = match s.get(i) {
                Some(b'\\') => {
                    i += 1;
                    escape(&s, &mut i)
                }
                Some(&b) if b != b'\n' => {
                    i += 1;
                    b
                }
                _ => return Err(err(i, "invalid character constant")),
            };
            if s.get(i) != Some(&b'\'') {
                return Err(err(i, "invalid character constant"));
            }
            i += 1;
            out.push(Token {
                kind: Tok::Char(v),
                line,
                file,
            });
            continue;
        }
        if c == b'"' {
            i += 1;
            let mut v = Vec::new();
            loop {
                match s.get(i) {
                    None | Some(b'\n') => return Err(err(i, "unterminated string")),
                    Some(b'"') => {
                        i += 1;
                        break;
                    }
                    Some(b'\\') => {
                        i += 1;
                        v.push(escape(&s, &mut i));
                    }
                    Some(&b) => {
                        v.push(b);
                        i += 1;
                    }
                }
            }
            out.push(Token {
                kind: Tok::Str(v),
                line,
                file,
            });
            continue;
        }
        let mut matched = None;
        for p in PUNCTS {
            if s[i..].starts_with(p.as_bytes()) {
                matched = Some(*p);
                break;
            }
        }
        match matched {
            Some(p) => {
                out.push(Token {
                    kind: Tok::Punct(p),
                    line,
                    file,
                });
                i += p.len();
            }
            None => return Err(err(i, &format!("invalid character '{}'", c as char))),
        }
    }
    let line = lines.last().copied().unwrap_or(1);
    out.push(Token {
        kind: Tok::Eof,
        line,
        file,
    });
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn kinds(src: &str) -> Vec<Tok> {
        tokenize(src.as_bytes(), 0, "t")
            .unwrap()
            .into_iter()
            .map(|t| t.kind)
            .collect()
    }

    #[test]
    fn constants_and_escapes() {
        assert_eq!(
            kinds("16 020 0x10 .5 5. 2e-5 'a' '\\n' '\\101' '\\x41' '\\q'"),
            vec![
                Tok::Int(16),
                Tok::Int(16),
                Tok::Int(16),
                Tok::Real(0.5),
                Tok::Real(5.0),
                Tok::Real(2e-5),
                Tok::Char(b'a'),
                Tok::Char(b'\n'),
                Tok::Char(b'A'),
                Tok::Char(b'A'),
                Tok::Char(b'q'),
                Tok::Eof
            ]
        );
        assert_eq!(
            kinds("\"a\\tb\" \"x\\\ny\""),
            vec![
                Tok::Str(b"a\tb".to_vec()),
                Tok::Str(b"xy".to_vec()),
                Tok::Eof
            ]
        );
        assert_eq!(
            kinds("a<<=b/*c*/// d\n"),
            vec![
                Tok::Ident("a".into()),
                Tok::Punct("<<="),
                Tok::Ident("b".into()),
                Tok::Eof
            ]
        );
    }

    #[test]
    fn directives() {
        let k = kinds(
            "#usage \"en: a\\n\"\n  \"b\",\n \"de: c\"\n#require 6.0503\n#include \"x.ulp\"\nint",
        );
        assert_eq!(
            k[0],
            Tok::Usage(vec![b"en: a\nb".to_vec(), b"de: c".to_vec()])
        );
        assert_eq!(k[1], Tok::Require(6.0503));
        assert_eq!(k[2], Tok::Include(b"x.ulp".to_vec()));
        assert_eq!(k[3], Tok::Ident("int".into()));
    }
}
