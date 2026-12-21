//! Lexer: expression text to tokens.

use cw_units::{SimpleUnit, Spelling, UnitFactor};

use crate::error::{ErrorKind, ExprError};
use crate::policy;

/// A token kind.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Tok {
    /// A non-negative number literal.
    Num(f64),
    /// A name: parameter, unit, function, constant or `true` / `false`.
    Name,
    /// A unit written with a symbol character (`"`, `°`, `$`, a percent sign after a number).
    UnitSym(UnitFactor),
    Plus,
    Minus,
    Modulo,
    Star,
    Slash,
    Caret,
    Gt,
    Lt,
    Ge,
    Le,
    EqEq,
    Ne,
    Assign,
    And,
    Or,
    LParen,
    RParen,
    LBrace,
    RBrace,
    Semi,
    Comma,
    /// Quoted text, unescaped.
    Text(Box<str>),
    End,
}

/// A token with its byte span.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Token {
    pub tok: Tok,
    pub start: u32,
    pub end: u32,
}

/// Character index of a byte offset.
pub(crate) fn char_index(s: &str, byte: usize) -> usize {
    s[..byte.min(s.len())].chars().count()
}

fn unit_sym(unit: SimpleUnit, spelling: Spelling) -> Tok {
    Tok::UnitSym(UnitFactor {
        unit,
        prefix: None,
        power: 1,
        spelling,
    })
}

/// Whether the text at `rest` (after optional whitespace) starts an operand other than a
/// signed one.
fn operand_follows(rest: &str) -> bool {
    let rest = rest.trim_start();
    match rest.chars().next() {
        Some(c) if policy::is_name_start(c) => {
            // `and` / `or` are operators, not operands (`50% and true`).
            let word_len: usize = rest
                .chars()
                .take_while(|&c| policy::is_name_continue(c))
                .map(char::len_utf8)
                .sum();
            !matches!(&rest[..word_len], "and" | "or")
        }
        Some(c) => c.is_ascii_digit() || c == '.' || c == '(' || c == '\'',
        None => false,
    }
}

/// Scans a quoted text starting after the opening quote. Returns the unescaped text and the
/// byte length consumed including the closing quote.
fn scan_text(rest: &str, quote: char) -> Option<(String, usize)> {
    let mut out = String::new();
    let mut it = rest.char_indices();
    while let Some((i, c)) = it.next() {
        if c == policy::ESCAPE_CHAR {
            match it.next() {
                Some((_, n)) if n == quote || n == policy::ESCAPE_CHAR => out.push(n),
                Some((_, n)) => {
                    out.push(c);
                    out.push(n);
                }
                None => return None,
            }
        } else if c == quote {
            return Some((out, i + c.len_utf8()));
        } else {
            out.push(c);
        }
    }
    None
}

/// Length of a number literal at the start of `s` (which starts with a digit or `.digit`).
pub(crate) fn scan_number(s: &str) -> usize {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    if i < b.len() && b[i] == b'.' {
        i += 1;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
    }
    // Exponent: `e` or `E`, an optional sign, then at least one digit. Otherwise the letter
    // starts a unit (`1Em` is one exametre).
    if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
        let mut j = i + 1;
        if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
            j += 1;
        }
        if j < b.len() && b[j].is_ascii_digit() {
            while j < b.len() && b[j].is_ascii_digit() {
                j += 1;
            }
            i = j;
        }
    }
    i
}

/// Tokenizes an expression. The last token is always [`Tok::End`].
pub(crate) fn tokenize(src: &str) -> Result<Vec<Token>, ExprError> {
    // Token spans are 32-bit byte offsets; longer text cannot be represented.
    if u32::try_from(src.len()).is_err() {
        return Err(ExprError::at(ErrorKind::FailedToParse, 0));
    }
    // Reserve for typical text only: huge text (mostly blanks) must not reserve gigabytes.
    let mut toks: Vec<Token> = Vec::with_capacity((src.len() / 2 + 2).min(4096));
    let mut pos = 0usize;
    let bytes = src.as_bytes();
    while pos < src.len() {
        let rest = &src[pos..];
        let c = rest.chars().next().unwrap_or(' ');
        if c.is_whitespace() {
            pos += c.len_utf8();
            continue;
        }
        let start = pos;
        let prev_num = matches!(
            toks.last(),
            Some(Token {
                tok: Tok::Num(_),
                ..
            })
        );
        let (tok, len) = if c.is_ascii_digit()
            || (c == '.' && bytes.get(pos + 1).is_some_and(u8::is_ascii_digit))
        {
            let n = scan_number(rest);
            let v: f64 = rest[..n]
                .parse()
                .map_err(|_| ExprError::at(ErrorKind::FailedToParse, char_index(src, start)))?;
            (Tok::Num(v), n)
        } else if policy::is_name_start(c) {
            let n: usize = rest
                .chars()
                .take_while(|&c| policy::is_name_continue(c))
                .map(char::len_utf8)
                .sum();
            let t = match &rest[..n] {
                "and" => Tok::And,
                "or" => Tok::Or,
                _ => Tok::Name,
            };
            (t, n)
        } else {
            match c {
                '\'' => {
                    let (t, n) = scan_text(&rest[1..], '\'').ok_or_else(|| {
                        ExprError::at(ErrorKind::AbruptTermination, src.chars().count())
                    })?;
                    (Tok::Text(t.into()), 1 + n)
                }
                '"' => {
                    if policy::double_quote_is_inch(prev_num) {
                        (unit_sym(SimpleUnit::Inch, Spelling::Alternative), 1)
                    } else {
                        let (t, n) = scan_text(&rest[1..], '"').ok_or_else(|| {
                            ExprError::at(ErrorKind::AbruptTermination, src.chars().count())
                        })?;
                        (Tok::Text(t.into()), 1 + n)
                    }
                }
                '°' => (
                    unit_sym(SimpleUnit::Degree, Spelling::Alternative),
                    c.len_utf8(),
                ),
                '$' => (unit_sym(SimpleUnit::Dollar, Spelling::Alternative), 1),
                '%' => {
                    if policy::percent_sign_is_unit(prev_num, operand_follows(&rest[1..])) {
                        (unit_sym(SimpleUnit::Percentage, Spelling::Symbol), 1)
                    } else {
                        (Tok::Modulo, 1)
                    }
                }
                '+' => (Tok::Plus, 1),
                '-' => (Tok::Minus, 1),
                '*' => (Tok::Star, 1),
                '/' => (Tok::Slash, 1),
                '^' => (Tok::Caret, 1),
                '>' => {
                    if rest[1..].starts_with('=') {
                        (Tok::Ge, 2)
                    } else {
                        (Tok::Gt, 1)
                    }
                }
                '<' => {
                    if rest[1..].starts_with('=') {
                        (Tok::Le, 2)
                    } else if rest[1..].starts_with('>') {
                        (Tok::Ne, 2)
                    } else {
                        (Tok::Lt, 1)
                    }
                }
                '=' => {
                    if rest[1..].starts_with('=') {
                        (Tok::EqEq, 2)
                    } else {
                        (Tok::Assign, 1)
                    }
                }
                '(' => (Tok::LParen, 1),
                ')' => (Tok::RParen, 1),
                '{' => (Tok::LBrace, 1),
                '}' => (Tok::RBrace, 1),
                ';' => (Tok::Semi, 1),
                ',' => (Tok::Comma, 1),
                _ => {
                    return Err(ExprError::at(
                        ErrorKind::FailedToParse,
                        char_index(src, start),
                    ));
                }
            }
        };
        pos += len;
        toks.push(Token {
            tok,
            start: start as u32,
            end: pos as u32,
        });
    }
    toks.push(Token {
        tok: Tok::End,
        start: src.len() as u32,
        end: src.len() as u32,
    });
    Ok(toks)
}
