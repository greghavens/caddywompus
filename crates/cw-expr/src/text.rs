//! Curly-brace text: literal text with embedded `{expression}` parts, and its conversion to and
//! from the expression form (`'Width: ' + (d1)`).
//!
//! A literal part runs to the next `{` and is taken as it is (a backslash or a `}` there is an
//! ordinary character). A braced part runs to the first `}` outside single-quoted text; it is
//! wrapped in parentheses unless it is a single token, a number with its unit, already
//! parenthesised, or one function call. The parts are joined with `+`, and `{}` adds nothing.

use crate::ast::{NodeId, NodeKind};
use crate::compile::{CompileOptions, Expected, Expression, VariableResolver, lookup_in};
use crate::error::ExprError;
use crate::format::{write_concatenated_number, write_text_literal};
use crate::lexer::{LexOptions, Tok, Token, scan_text, tokenize};
use crate::parser::{parse, parse_tokens};
use crate::vm::VariableValues;

/// One part of curly-brace text.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TextPart {
    /// Literal text, as written.
    Literal(String),
    /// The source of a braced expression, without the braces.
    Expression(String),
    /// Text that cannot be read (an open brace without its close, an unclosed quote inside
    /// braces, or braced text with characters the language does not read), from this byte
    /// offset to the end.
    Unreadable(usize),
}

/// Splits curly-brace text into its parts (see the module documentation).
#[must_use]
pub fn split_curly_braces(text: &str) -> Vec<TextPart> {
    pieces(text)
        .into_iter()
        .map(|p| match p {
            Piece::Literal(a, b) => TextPart::Literal(text[a..b].to_owned()),
            Piece::Braced(a, b) => TextPart::Expression(text[a..b].to_owned()),
            Piece::Unreadable(a) | Piece::Unclosed(_, a) => TextPart::Unreadable(a),
        })
        .collect()
}

enum Piece {
    /// Byte range of a literal part.
    Literal(usize, usize),
    /// Byte range of a braced part's content.
    Braced(usize, usize),
    /// An unreadable rest from this byte offset.
    Unreadable(usize),
    /// A braced part without its closing brace: the content's start and the offset just
    /// after its last token, where the unreadable rest starts.
    Unclosed(usize, usize),
}

fn pieces(text: &str) -> Vec<Piece> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < text.len() {
        if !text[i..].starts_with('{') {
            let end = text[i..].find('{').map_or(text.len(), |k| i + k);
            out.push(Piece::Literal(i, end));
            i = end;
            continue;
        }
        let start = i + 1;
        let mut j = start;
        let mut close = None;
        while j < text.len() {
            let c = text[j..].chars().next().unwrap_or(' ');
            if c == '\'' {
                match scan_text(&text[j..]) {
                    Some((_, n)) => j += n,
                    None => break,
                }
            } else if c == '}' {
                close = Some(j);
                break;
            } else {
                j += c.len_utf8();
            }
        }
        match close {
            Some(k) => {
                if !text[start..k].trim().is_empty() {
                    let toks = tokenize(&text[start..k], LexOptions::default());
                    if toks.iter().any(|t| t.tok == Tok::Unknown) {
                        out.push(Piece::Unreadable(i));
                        return out;
                    }
                    out.push(Piece::Braced(start, k));
                }
                i = k + 1;
            }
            None if j < text.len() => {
                // An unclosed quote: the content before it, then the rest from the quote.
                if !text[start..j].trim().is_empty() {
                    out.push(Piece::Unclosed(start, j));
                } else {
                    out.push(Piece::Unreadable(j));
                }
                return out;
            }
            None => {
                let content = &text[start..];
                if content.trim().is_empty() {
                    out.push(Piece::Unreadable(i));
                } else {
                    let toks = tokenize(content, LexOptions::default());
                    let last_end = toks
                        .iter()
                        .rev()
                        .find(|t| t.tok != Tok::End)
                        .map_or(0, |t| t.end as usize);
                    out.push(Piece::Unclosed(start, start + last_end));
                }
                return out;
            }
        }
    }
    out
}

/// Whether a braced part is used without added parentheses: a single token, a number with its
/// unit, text already starting with `(` and ending with `)`, or one function call.
fn keeps_bare(content: &str, toks: &[Token]) -> bool {
    let real: Vec<&Token> = toks.iter().filter(|t| t.tok != Tok::End).collect();
    if real.len() <= 1 {
        return true;
    }
    if real.first().is_some_and(|t| t.tok == Tok::LParen)
        && real.last().is_some_and(|t| t.tok == Tok::RParen)
    {
        return true;
    }
    match parse(content) {
        Ok(ast) => matches!(
            ast.node(ast.root()).kind,
            NodeKind::Number { .. } | NodeKind::Call { .. }
        ),
        Err(_) => false,
    }
}

fn shifted(content_start: usize, toks: Vec<Token>) -> impl Iterator<Item = Token> {
    let off = content_start as u32;
    toks.into_iter()
        .filter(|t| t.tok != Tok::End)
        .map(move |t| Token {
            start: t.start + off,
            end: t.end + off,
            ..t
        })
}

/// The token stream of curly-brace text: literal parts as text tokens, braced parts (wrapped
/// in parentheses where needed), `+` between parts. Inserted tokens carry position 0.
fn curly_token_stream(text: &str) -> Vec<Token> {
    let inserted = |tok| Token {
        tok,
        start: 0,
        end: 0,
    };
    let mut out = Vec::new();
    for p in pieces(text) {
        if !out.is_empty() {
            out.push(inserted(Tok::Plus));
        }
        match p {
            Piece::Literal(a, b) => out.push(Token {
                tok: Tok::Text(text[a..b].into()),
                start: a as u32,
                end: b as u32,
            }),
            Piece::Braced(a, b) => {
                let content = &text[a..b];
                let toks = tokenize(content, LexOptions::default());
                let bare = keeps_bare(content, &toks);
                if !bare {
                    out.push(inserted(Tok::LParen));
                }
                out.extend(shifted(a, toks));
                if !bare {
                    out.push(inserted(Tok::RParen));
                }
            }
            Piece::Unclosed(a, rest) => {
                let toks = tokenize(&text[a..rest], LexOptions::default());
                out.extend(shifted(a, toks));
                out.push(Token {
                    tok: Tok::Unknown,
                    start: rest as u32,
                    end: text.len() as u32,
                });
            }
            Piece::Unreadable(a) => out.push(Token {
                tok: Tok::Unknown,
                start: a as u32,
                end: text.len() as u32,
            }),
        }
    }
    out.push(Token {
        tok: Tok::End,
        start: text.len() as u32,
        end: text.len() as u32,
    });
    out
}

/// Converts curly-brace text to expression text: literal parts as quoted text, braced parts
/// (in parentheses where needed), joined with ` + `. Unreadable text is kept as it is, so the
/// result does not parse.
#[must_use]
pub fn curly_braces_to_expression(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 8);
    for p in pieces(text) {
        if !out.is_empty() {
            out.push_str(" + ");
        }
        match p {
            Piece::Literal(a, b) => write_text_literal(&mut out, &text[a..b]),
            Piece::Braced(a, b) => {
                let content = text[a..b].trim();
                let toks = tokenize(content, LexOptions::default());
                if keeps_bare(content, &toks) {
                    out.push_str(content);
                } else {
                    out.push('(');
                    out.push_str(content);
                    out.push(')');
                }
            }
            Piece::Unclosed(a, _) => out.push_str(&text[a..]),
            Piece::Unreadable(a) => out.push_str(&text[a..]),
        }
    }
    out
}

/// Converts a compiled expression to curly-brace text: a `+` writes its left then its right
/// part converted the same way; text writes its value (a `{` as `{'{'}`); any other part
/// writes `{`, its rebuilt text, `}` (one enclosing `( ` and ` )` removed).
#[must_use]
pub fn expression_to_curly_braces(e: &Expression) -> String {
    let mut out = String::new();
    write_curly(e, e.ast().root(), &mut out);
    out
}

fn write_curly(e: &Expression, id: NodeId, out: &mut String) {
    match &e.ast().node(id).kind {
        NodeKind::Binary {
            op: crate::ast::BinOp::Add,
            lhs,
            rhs,
        } => {
            write_curly(e, *lhs, out);
            write_curly(e, *rhs, out);
        }
        NodeKind::Text(s) => {
            for c in s.chars() {
                if c == '{' {
                    out.push_str("{'{'}");
                } else {
                    out.push(c);
                }
            }
        }
        _ => {
            let mut t = String::new();
            e.write_node_standardized(&mut t, id);
            let inner = if t.len() > 3 && t.starts_with("( ") && t.ends_with(" )") {
                &t[2..t.len() - 2]
            } else {
                &t[..]
            };
            out.push('{');
            out.push_str(inner);
            out.push('}');
        }
    }
}

/// Converts plain text to the expression that evaluates to it (a quoted literal).
#[must_use]
pub fn literal_text_to_expression(text: &str) -> String {
    let mut s = String::with_capacity(text.len() + 2);
    write_text_literal(&mut s, text);
    s
}

/// The text of an expression that is a single quoted literal; `None` for any other expression.
#[must_use]
pub fn expression_to_literal_text(expression: &str) -> Option<String> {
    let ast = parse(expression).ok()?;
    match &ast.node(ast.root()).kind {
        NodeKind::Text(s) => Some(s.to_string()),
        _ => None,
    }
}

/// Compiles curly-brace text. Error positions are UTF-16 indexes in `text`; an error at an
/// inserted `+` or parenthesis is at 0.
///
/// # Errors
/// Parse and compile errors.
pub fn compile_curly_braces<S: VariableResolver + ?Sized>(
    text: &str,
    context: &cw_units::UnitContext,
    scope: &S,
) -> Result<Expression, ExprError> {
    let opts = CompileOptions {
        context: context.clone(),
        expected: Expected::Any,
        ..CompileOptions::default()
    };
    let ast = parse_tokens(
        text,
        curly_token_stream(text),
        &opts.parse_options(),
        &mut |name| lookup_in(scope, None, name),
    )?;
    Expression::from_ast(ast, &opts, scope)
}

/// Evaluates curly-brace text: text results as they are, a number joined like a number joined
/// to text, a boolean as `true` or `false`.
///
/// # Errors
/// Parse, compile and evaluation errors (see [`compile_curly_braces`]).
pub fn evaluate_curly_braces<S: VariableResolver + VariableValues + ?Sized>(
    text: &str,
    context: &cw_units::UnitContext,
    scope: &S,
) -> Result<String, ExprError> {
    let e = compile_curly_braces(text, context, scope)?;
    Ok(match e.evaluate_value(scope)? {
        crate::Value::Text(s) => s,
        crate::Value::Boolean(b) => (if b { "true" } else { "false" }).to_owned(),
        crate::Value::Number(v) => {
            let mut s = String::new();
            write_concatenated_number(
                &mut s,
                v,
                &e.unit().unwrap_or(cw_units::ComplexUnit::UNITLESS),
            );
            s
        }
    })
}
