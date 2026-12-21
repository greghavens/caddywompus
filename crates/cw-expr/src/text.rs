//! Curly-brace text: literal text with embedded `{expression}` parts, and its conversion to and
//! from the expression form (`'Width: ' + (d1)`).
//!
//! In curly-brace text the escape character makes the next `{`, `}` or escape character
//! literal. Inside a braced part, braces within quoted text do not end the part.

use crate::ast::{Ast, NodeId, NodeKind};
use crate::compile::{CompileOptions, Expected, Expression, VariableResolver};
use crate::error::{ErrorKind, ExprError};
use crate::format::write_text_literal;
use crate::parser::parse;
use crate::policy;
use crate::vm::VariableValues;

/// One part of curly-brace text.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TextPart {
    /// Literal text, unescaped.
    Literal(String),
    /// The source of a braced expression, without the braces.
    Expression(String),
}

/// Splits curly-brace text into literal and expression parts. Empty literal parts are
/// dropped.
///
/// # Errors
/// [`ErrorKind::AbruptTermination`] for an unclosed `{` or a trailing escape character;
/// [`ErrorKind::FailedToParse`] for a stray `}` or an empty `{}` (positions are character
/// indexes in the text).
pub fn split_curly_braces(text: &str) -> Result<Vec<TextPart>, ExprError> {
    Ok(split_with_positions(text)?
        .into_iter()
        .map(|(p, _)| p)
        .collect())
}

/// [`split_curly_braces`], with the character index in `text` where each part's text starts
/// (for an expression part, the character after its `{`).
fn split_with_positions(text: &str) -> Result<Vec<(TextPart, usize)>, ExprError> {
    let mut parts = Vec::new();
    let mut lit_start = 0;
    let mut lit = String::new();
    let mut it = text.chars().enumerate().peekable();
    let total = text.chars().count();
    while let Some((i, c)) = it.next() {
        if lit.is_empty() && c != '{' {
            lit_start = i;
        }
        if c == policy::ESCAPE_CHAR {
            match it.next() {
                Some((_, n)) if n == '{' || n == '}' || n == policy::ESCAPE_CHAR => lit.push(n),
                Some((_, n)) => {
                    lit.push(c);
                    lit.push(n);
                }
                None => return Err(ExprError::at(ErrorKind::AbruptTermination, total)),
            }
        } else if c == '}' {
            return Err(ExprError::at(ErrorKind::FailedToParse, i));
        } else if c == '{' {
            let mut expr = String::new();
            // The number literal (if any) that the part's text ends with, for the inch rule.
            let mut tail = NumberTail::default();
            let mut quote: Option<char> = None;
            let mut closed = false;
            while let Some((_, d)) = it.next() {
                match quote {
                    Some(q) => {
                        expr.push(d);
                        if d == policy::ESCAPE_CHAR {
                            if let Some((_, e)) = it.next() {
                                expr.push(e);
                            }
                        } else if d == q {
                            quote = None;
                        }
                        tail.clear(&expr);
                    }
                    None => {
                        if d == '}' {
                            closed = true;
                            break;
                        }
                        // `"` right after a number is the inch symbol, as in the lexer.
                        if d == '\''
                            || (d == '"' && !policy::double_quote_is_inch(tail.is_number(&expr)))
                        {
                            quote = Some(d);
                        }
                        tail.push(&expr, d);
                        expr.push(d);
                    }
                }
            }
            if !closed {
                return Err(ExprError::at(ErrorKind::AbruptTermination, total));
            }
            if expr.trim().is_empty() {
                return Err(ExprError::at(ErrorKind::FailedToParse, i));
            }
            if !lit.is_empty() {
                parts.push((TextPart::Literal(core::mem::take(&mut lit)), lit_start));
            }
            parts.push((TextPart::Expression(expr), i + 1));
        } else {
            lit.push(c);
        }
    }
    if !lit.is_empty() {
        parts.push((TextPart::Literal(lit), lit_start));
    }
    Ok(parts)
}

/// Tracks, while a braced part is read, where its trailing run of name and number characters
/// starts, so that "does the text end with a number literal" is answered without re-reading
/// the whole part (which would make splitting quadratic).
#[derive(Default)]
struct NumberTail {
    /// Byte offset in the part's text where the trailing run starts.
    run_start: usize,
    /// Whether the part's text ends with blanks after the run.
    blanks_after: bool,
}

impl NumberTail {
    fn in_run(c: char) -> bool {
        policy::is_name_continue(c) || c == '.'
    }

    /// Records that `c` is appended to `expr`.
    fn push(&mut self, expr: &str, c: char) {
        if Self::in_run(c) {
            let continues =
                !self.blanks_after && expr.chars().next_back().is_some_and(Self::in_run);
            if !continues {
                self.run_start = expr.len();
            }
            self.blanks_after = false;
        } else if c.is_whitespace() {
            self.blanks_after = true;
        } else {
            self.run_start = expr.len() + c.len_utf8();
            self.blanks_after = false;
        }
    }

    /// Records that quoted text was appended to `expr`: no number ends it.
    fn clear(&mut self, expr: &str) {
        self.run_start = expr.len();
        self.blanks_after = false;
    }

    /// Whether `expr`, ignoring trailing blanks, ends with a number literal (as the lexer reads
    /// it: `5`, `.5`, `1e3`, the `3` of `1e-3`; not `x1` or `1mm`).
    fn is_number(&self, expr: &str) -> bool {
        let run = expr[self.run_start..].trim_end();
        let mut cs = run.chars();
        let starts = match cs.next() {
            Some(c) if c.is_ascii_digit() => true,
            Some('.') => cs.next().is_some_and(|c| c.is_ascii_digit()),
            _ => false,
        };
        starts && crate::lexer::scan_number(run) == run.len()
    }
}

/// Converts curly-brace text to a text expression: literal parts become quoted text, each
/// braced part is wrapped in parentheses, and the parts are joined with ` + `. The result
/// always starts with quoted text so that it is a text expression (`{d1}` becomes
/// `'' + (d1)`); empty text becomes `''`.
///
/// # Errors
/// As [`split_curly_braces`].
pub fn curly_braces_to_expression(text: &str) -> Result<String, ExprError> {
    Ok(convert_with_map(text)?.0)
}

/// Where a braced part's text sits in the converted expression and in the curly-brace text
/// (character indexes), and its length in characters.
#[derive(Debug, Clone, Copy)]
struct PartMap {
    expression_start: usize,
    text_start: usize,
    len: usize,
}

/// [`curly_braces_to_expression`], with the position of every braced part.
fn convert_with_map(text: &str) -> Result<(String, Vec<PartMap>), ExprError> {
    let parts = split_with_positions(text)?;
    let mut out = String::with_capacity(text.len() + 8);
    let mut map = Vec::new();
    if !matches!(parts.first(), Some((TextPart::Literal(_), _))) {
        write_text_literal(&mut out, "");
    }
    for (p, start) in &parts {
        if !out.is_empty() {
            out.push_str(" + ");
        }
        match p {
            TextPart::Literal(s) => write_text_literal(&mut out, s),
            TextPart::Expression(e) => {
                out.push('(');
                let trimmed = e.trim();
                let leading = e[..e.len() - e.trim_start().len()].chars().count();
                map.push(PartMap {
                    expression_start: out.chars().count(),
                    text_start: start + leading,
                    len: trimmed.chars().count(),
                });
                out.push_str(trimmed);
                out.push(')');
            }
        }
    }
    Ok((out, map))
}

/// Moves an error position from the converted expression to the curly-brace text: a position
/// inside a braced part maps to the same character of that part; any other position maps to
/// the start of the nearest braced part before it (or 0).
fn map_position(map: &[PartMap], position: usize) -> usize {
    map.iter()
        .rev()
        .find(|m| m.expression_start <= position)
        .map_or(0, |m| {
            m.text_start + (position - m.expression_start).min(m.len)
        })
}

fn escape_braces(out: &mut String, s: &str) {
    for c in s.chars() {
        if c == '{' || c == '}' || c == policy::ESCAPE_CHAR {
            out.push(policy::ESCAPE_CHAR);
        }
        out.push(c);
    }
}

enum Part {
    Lit(NodeId),
    Expr(NodeId),
}

/// The parts of a `+` chain that is text from its first text literal on.
fn chain(ast: &Ast, id: NodeId) -> Option<Vec<Part>> {
    let leaf = |r: NodeId| match ast.node(r).kind {
        NodeKind::Text(_) => Part::Lit(r),
        _ => Part::Expr(r),
    };
    match &ast.node(id).kind {
        NodeKind::Text(_) => Some(vec![Part::Lit(id)]),
        NodeKind::Binary {
            op: crate::ast::BinOp::Add,
            lhs,
            rhs,
            juxtaposed: false,
        } => {
            if let Some(mut p) = chain(ast, *lhs) {
                p.push(leaf(*rhs));
                Some(p)
            } else if matches!(ast.node(*rhs).kind, NodeKind::Text(_)) {
                Some(vec![Part::Expr(*lhs), Part::Lit(*rhs)])
            } else {
                None
            }
        }
        _ => None,
    }
}

/// Converts a text expression to curly-brace text: quoted text in a `+` chain becomes literal
/// text and every other operand becomes a braced part (one layer of parentheses removed). An
/// expression that is not such a chain becomes one braced part.
///
/// # Errors
/// Parse errors of the expression.
pub fn expression_to_curly_braces(expression: &str) -> Result<String, ExprError> {
    let ast = parse(expression)?;
    let parts = chain(&ast, ast.root).unwrap_or_else(|| vec![Part::Expr(ast.root)]);
    let mut out = String::with_capacity(expression.len());
    for p in parts {
        match p {
            Part::Lit(id) => {
                if let NodeKind::Text(s) = &ast.node(id).kind {
                    escape_braces(&mut out, s);
                }
            }
            Part::Expr(id) => {
                let inner = match ast.node(id).kind {
                    NodeKind::Paren(a) => a,
                    _ => id,
                };
                out.push('{');
                out.push_str(ast.text(inner));
                out.push('}');
            }
        }
    }
    Ok(out)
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
    match &ast.node(ast.root).kind {
        NodeKind::Text(s) => Some(s.to_string()),
        _ => None,
    }
}

/// Evaluates curly-brace text: each braced part is evaluated and inserted (numbers formatted in
/// their unit with the display settings).
///
/// # Errors
/// Splitting, parse, compile and evaluation errors. Positions are character indexes in `text`
/// (an error inside a braced part points into that part).
pub fn evaluate_curly_braces<S: VariableResolver + VariableValues + ?Sized>(
    text: &str,
    context: &cw_units::UnitContext,
    scope: &S,
    settings: &cw_units::DisplaySettings,
) -> Result<String, ExprError> {
    let (expr, map) = convert_with_map(text)?;
    let opts = CompileOptions {
        context: *context,
        expected: Expected::Text,
        ..CompileOptions::default()
    };
    Expression::compile(&expr, &opts, scope)
        .and_then(|e| e.evaluate_text(scope, settings))
        .map_err(|mut e| {
            e.position = map_position(&map, e.position);
            e
        })
}
