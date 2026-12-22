//! Recursive-descent parser.
//!
//! Grammar, lowest precedence first:
//!
//! ```text
//! expr     := and ('or' and)*
//! and      := eq ('and' eq)*
//! eq       := rel (('==' | '<>') rel)*
//! rel      := add (('<' | '>' | '<=' | '>=') add)*
//! add      := mul (('+' | '-') mul)*
//! mul      := pow (('*' | '/' | '%') pow)*
//! pow      := unary ['^' pow]            right-associative (legacy: unary ('^' unary)*)
//! unary    := ('-' | '+') unary | primary  (legacy: no unary plus)
//! primary  := number [unit] | constant | 'true' | 'false' | text | name | unit
//!           | function '(' [expr (';' expr)*] ')' | '(' expr ')'
//! unit     := factor (('*' | '/' | ) factor)*     stops at the first thing that is not a unit
//! factor   := (unit-name | '(' unit ')') ['^' whole-number]
//! ```
//!
//! Every function takes a fixed number of arguments. After the expression, one leftover token
//! is a syntax error at that token; two or more leave no result and no error
//! ([`ErrorKind::NoResult`]).

use cw_units::{ComplexUnit, SimpleUnit, UnitFactor, resolve_name};

use crate::ast::{Ast, BinOp, Node, NodeId, NodeKind, NumberForm};
use crate::error::{ErrorKind, ExprError};
use crate::functions::{Constant, Function};
use crate::lexer::{LexOptions, SpecialUnit, Tok, Token, tokenize, utf16_index};
use crate::policy;

/// Options of a parse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParseOptions {
    /// The expression-language version (see [`policy::CURRENT_VERSION`]).
    pub version: u32,
    /// Lengths are displayed as fractions: a lone `N/D` is one number.
    pub fractional_lengths: bool,
}

impl Default for ParseOptions {
    fn default() -> Self {
        Self {
            version: policy::CURRENT_VERSION,
            fractional_lengths: false,
        }
    }
}

/// What a name lookup during the parse found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Lookup {
    /// The name is a parameter (it hides a constant, boolean or unit of the same name).
    Parameter,
    /// The name is not a parameter.
    NotParameter,
    /// No parameter table is consulted: names that are not built in stay names.
    Unchecked,
}

/// Parses expression text into a syntax tree with the current version, without consulting a
/// parameter table.
///
/// # Errors
/// [`ErrorKind::ExpressionIsEmpty`] for blank text, [`ErrorKind::FailedToParse`] and
/// [`ErrorKind::IncompleteExpression`] at an index for syntax errors,
/// [`ErrorKind::NoResult`] when more than one token is left over.
pub fn parse(src: &str) -> Result<Ast, ExprError> {
    parse_with(src, &ParseOptions::default(), &mut |_| {
        Ok(Lookup::Unchecked)
    })
}

/// Parses expression text, looking names up as they are met: a name that is not a parameter,
/// function, constant, boolean or unit fails at once with [`ErrorKind::InvalidVariable`], so
/// a name error found early hides syntax errors later in the text.
///
/// # Errors
/// As [`parse`], and the errors `lookup` returns.
pub fn parse_with(
    src: &str,
    opts: &ParseOptions,
    lookup: &mut dyn FnMut(&str) -> Result<Lookup, ExprError>,
) -> Result<Ast, ExprError> {
    if src.trim().is_empty() {
        return Err(ExprError::new(ErrorKind::ExpressionIsEmpty));
    }
    let toks = tokenize(
        src,
        LexOptions {
            fractional_lengths: opts.fractional_lengths,
        },
    );
    parse_tokens(src, toks, opts, lookup)
}

/// Parses an already tokenized text (the last token must be [`Tok::End`]). Token spans index
/// `src`; tokens inserted by a conversion may carry position 0.
pub(crate) fn parse_tokens(
    src: &str,
    toks: Vec<Token>,
    opts: &ParseOptions,
    lookup: &mut dyn FnMut(&str) -> Result<Lookup, ExprError>,
) -> Result<Ast, ExprError> {
    if toks.first().is_none_or(|t| t.tok == Tok::End) {
        return Err(ExprError::new(ErrorKind::ExpressionIsEmpty));
    }
    let mut p = Parser {
        src,
        toks,
        i: 0,
        nodes: Vec::new(),
        heights: Vec::new(),
        args: Vec::new(),
        depth: 0,
        legacy: policy::uses_legacy_parser(opts.version),
        lends: policy::parameter_lends_unit(opts.version),
        lookup,
    };
    let root = match p.expr() {
        Ok(r) => r,
        Err(Fail::Hard(e)) => return Err(e),
        // A legacy parse whose first operand fails reports the second token.
        Err(Fail::Silent) => {
            let at = p.toks.get(1).map_or(src.len(), |t| t.start as usize);
            return Err(ExprError::at(
                ErrorKind::FailedToParse,
                utf16_index(src, at),
            ));
        }
    };
    p.leftover()?;
    Ok(Ast {
        source: src.into(),
        nodes: p.nodes,
        args: p.args,
        root,
    })
}

/// A failed parse step: a reported error, or (legacy parser) a failed operand that records
/// no error.
enum Fail {
    Hard(ExprError),
    Silent,
}

impl From<ExprError> for Fail {
    fn from(e: ExprError) -> Self {
        Fail::Hard(e)
    }
}

type PResult<T> = Result<T, Fail>;

struct Parser<'a, 'l> {
    src: &'a str,
    toks: Vec<Token>,
    i: usize,
    nodes: Vec<Node>,
    /// Height of each node's subtree (1 for a leaf).
    heights: Vec<u32>,
    args: Vec<NodeId>,
    depth: u32,
    legacy: bool,
    lends: bool,
    lookup: &'l mut dyn FnMut(&str) -> Result<Lookup, ExprError>,
}

/// A parser position to return to.
#[derive(Clone, Copy)]
struct Mark {
    i: usize,
    nodes: usize,
    args: usize,
}

impl Parser<'_, '_> {
    #[inline]
    fn peek(&self) -> &Tok {
        &self.toks[self.i].tok
    }

    #[inline]
    fn peek_at(&self, k: usize) -> &Tok {
        &self.toks[(self.i + k).min(self.toks.len() - 1)].tok
    }

    #[inline]
    fn tok(&self) -> &Token {
        &self.toks[self.i]
    }

    fn bump(&mut self) -> Token {
        let t = self.toks[self.i].clone();
        if self.i + 1 < self.toks.len() {
            self.i += 1;
        }
        t
    }

    fn mark(&self) -> Mark {
        Mark {
            i: self.i,
            nodes: self.nodes.len(),
            args: self.args.len(),
        }
    }

    fn reset(&mut self, m: Mark) {
        self.i = m.i;
        self.nodes.truncate(m.nodes);
        self.heights.truncate(m.nodes);
        self.args.truncate(m.args);
    }

    fn index_of(&self, byte: u32) -> usize {
        utf16_index(self.src, byte as usize)
    }

    /// A syntax error at the current token.
    fn hard_here(&self) -> ExprError {
        ExprError::at(ErrorKind::FailedToParse, self.index_of(self.tok().start))
    }

    /// The failure of a syntax error at the current token: an error, or for the legacy parser
    /// a failure without error.
    fn fail_here(&self) -> Fail {
        if self.legacy {
            Fail::Silent
        } else {
            Fail::Hard(self.hard_here())
        }
    }

    fn expect(&mut self, t: &Tok) -> PResult<Token> {
        if self.peek() == t {
            Ok(self.bump())
        } else {
            Err(self.fail_here())
        }
    }

    /// The rule for what follows a complete expression.
    fn leftover(&self) -> Result<(), ExprError> {
        let t = self.tok();
        match &t.tok {
            Tok::End => Ok(()),
            Tok::Unknown => Err(self.hard_here()),
            tok if *self.peek_at(1) == Tok::End => {
                let flagged = *tok == Tok::LParen
                    || (self.legacy && (is_operator(tok) || self.is_function_name(t)));
                let kind = if flagged {
                    ErrorKind::IncompleteExpression
                } else {
                    ErrorKind::FailedToParse
                };
                Err(ExprError::at(kind, self.index_of(t.start)))
            }
            _ => Err(ExprError::new(ErrorKind::NoResult)),
        }
    }

    fn is_function_name(&self, t: &Token) -> bool {
        t.tok == Tok::Name
            && Function::from_name(&self.src[t.start as usize..t.end as usize]).is_some()
    }

    /// Adds a node. Fails when the tree would get deeper than [`policy::MAX_TREE_DEPTH`], so
    /// that the recursive passes over the tree (type inference, code generation, formatting)
    /// cannot exhaust the stack on long operator chains such as `1+1+...+1`.
    fn push(&mut self, kind: NodeKind, start: u32, end: u32) -> PResult<NodeId> {
        let d = |p: &Self, id: NodeId| p.heights[id as usize];
        let height = 1 + match &kind {
            NodeKind::Neg(a) | NodeKind::Paren(a) => d(self, *a),
            NodeKind::Binary { lhs, rhs, .. } => d(self, *lhs).max(d(self, *rhs)),
            NodeKind::Call { first, count, .. } => self.args
                [*first as usize..(*first + *count) as usize]
                .iter()
                .map(|&a| d(self, a))
                .max()
                .unwrap_or(0),
            _ => 0,
        };
        if height > policy::MAX_TREE_DEPTH {
            return Err(Fail::Hard(ExprError::at(
                ErrorKind::FailedToParse,
                self.index_of(start),
            )));
        }
        self.nodes.push(Node { kind, start, end });
        self.heights.push(height);
        Ok((self.nodes.len() - 1) as NodeId)
    }

    fn span(&self, id: NodeId) -> (u32, u32) {
        let n = &self.nodes[id as usize];
        (n.start, n.end)
    }

    fn binary(&mut self, op: BinOp, lhs: NodeId, rhs: NodeId) -> PResult<NodeId> {
        let (s, _) = self.span(lhs);
        let (_, e) = self.span(rhs);
        self.push(NodeKind::Binary { op, lhs, rhs }, s, e)
    }

    fn enter(&mut self) -> PResult<()> {
        self.depth += 1;
        if self.depth > policy::MAX_NESTING {
            return Err(Fail::Hard(self.hard_here()));
        }
        Ok(())
    }

    /// A left-associative chain of one precedence level. In the legacy parser a failed right
    /// operand ends the chain at the last good operand.
    fn chain(
        &mut self,
        next: fn(&mut Self) -> PResult<NodeId>,
        op_of: fn(&Tok) -> Option<BinOp>,
    ) -> PResult<NodeId> {
        let mut lhs = next(self)?;
        while let Some(op) = op_of(self.peek()) {
            let m = self.mark();
            self.bump();
            match next(self) {
                Ok(rhs) => lhs = self.binary(op, lhs, rhs)?,
                Err(Fail::Silent) => {
                    self.reset(m);
                    break;
                }
                Err(e) => return Err(e),
            }
        }
        Ok(lhs)
    }

    fn expr(&mut self) -> PResult<NodeId> {
        self.enter()?;
        let r = self.chain(Self::and, |t| (*t == Tok::Or).then_some(BinOp::Or));
        self.depth -= 1;
        r
    }

    fn and(&mut self) -> PResult<NodeId> {
        self.chain(Self::eq, |t| (*t == Tok::And).then_some(BinOp::And))
    }

    fn eq(&mut self) -> PResult<NodeId> {
        self.chain(Self::rel, |t| match t {
            Tok::EqEq => Some(BinOp::Eq),
            Tok::Ne => Some(BinOp::Ne),
            _ => None,
        })
    }

    fn rel(&mut self) -> PResult<NodeId> {
        self.chain(Self::add, |t| match t {
            Tok::Gt => Some(BinOp::Gt),
            Tok::Lt => Some(BinOp::Lt),
            Tok::Ge => Some(BinOp::Ge),
            Tok::Le => Some(BinOp::Le),
            _ => None,
        })
    }

    fn add(&mut self) -> PResult<NodeId> {
        self.chain(Self::mul, |t| match t {
            Tok::Plus => Some(BinOp::Add),
            Tok::Minus => Some(BinOp::Sub),
            _ => None,
        })
    }

    fn mul(&mut self) -> PResult<NodeId> {
        self.chain(Self::pow, |t| match t {
            Tok::Star => Some(BinOp::Mul),
            Tok::Slash => Some(BinOp::Div),
            Tok::Modulo => Some(BinOp::Mod),
            _ => None,
        })
    }

    fn pow(&mut self) -> PResult<NodeId> {
        if self.legacy {
            return self.chain(Self::unary, |t| (*t == Tok::Caret).then_some(BinOp::Pow));
        }
        let base = self.unary()?;
        if self.peek() != &Tok::Caret {
            return Ok(base);
        }
        self.bump();
        self.enter()?;
        let exp = self.pow()?;
        self.depth -= 1;
        self.binary(BinOp::Pow, base, exp)
    }

    fn unary(&mut self) -> PResult<NodeId> {
        match self.peek() {
            Tok::Minus => {
                let t = self.bump();
                self.enter()?;
                let inner = self.unary()?;
                self.depth -= 1;
                self.negate(inner, t.start)
            }
            Tok::Plus if !self.legacy => {
                self.bump();
                self.enter()?;
                let r = self.unary();
                self.depth -= 1;
                r
            }
            _ => self.primary(),
        }
    }

    /// Unary minus; folded into a number literal written right after it (`-20 C` is minus
    /// twenty degrees Celsius).
    fn negate(&mut self, inner: NodeId, start: u32) -> PResult<NodeId> {
        let end = self.nodes[inner as usize].end;
        if let NodeKind::Number { negative, .. } = &mut self.nodes[inner as usize].kind {
            *negative = !*negative;
            self.nodes[inner as usize].start = start;
            return Ok(inner);
        }
        self.push(NodeKind::Neg(inner), start, end)
    }

    fn primary(&mut self) -> PResult<NodeId> {
        let t = self.tok().clone();
        match t.tok {
            Tok::Num { .. } => self.number(),
            Tok::Text(s) => {
                self.bump();
                self.push(NodeKind::Text(s), t.start, t.end)
            }
            Tok::LParen => {
                self.bump();
                let inner = self.expr()?;
                let close = self.expect(&Tok::RParen)?;
                self.push(NodeKind::Paren(inner), t.start, close.end)
            }
            Tok::Name => self.name(),
            _ => Err(self.fail_here()),
        }
    }

    fn name(&mut self) -> PResult<NodeId> {
        let t = self.tok().clone();
        let name = &self.src[t.start as usize..t.end as usize];
        if let Some(f) = Function::from_name(name) {
            return self.call(f);
        }
        let found = (self.lookup)(name)?;
        if found == Lookup::Parameter {
            self.bump();
            return self.push(NodeKind::Name, t.start, t.end);
        }
        let kind = if let Some(c) = Constant::from_name(name) {
            NodeKind::Constant(c)
        } else if name == "true" || name == "false" {
            NodeKind::Bool(name == "true")
        } else if unit_name(name).is_some() {
            let (unit, factors, end) = self.unit()?.ok_or_else(|| Fail::Hard(self.hard_here()))?;
            return self.push(
                NodeKind::Unit {
                    unit,
                    factors: factors.into(),
                },
                t.start,
                end,
            );
        } else if found == Lookup::Unchecked {
            NodeKind::Name
        } else {
            return Err(Fail::Hard(ExprError::named(
                ErrorKind::InvalidVariable,
                name,
            )));
        };
        self.bump();
        self.push(kind, t.start, t.end)
    }

    fn call(&mut self, func: Function) -> PResult<NodeId> {
        let name_tok = self.bump();
        self.expect(&Tok::LParen)?;
        self.enter()?;
        let (n, _) = func.arity();
        let mut list: Vec<NodeId> = Vec::with_capacity(n);
        let close = if n == 0 {
            self.expect(&Tok::RParen)?
        } else {
            let mut close = None;
            for k in 0..n {
                list.push(self.expr()?);
                if k + 1 < n {
                    self.expect(&Tok::Semi)?;
                } else {
                    close = Some(self.expect(&Tok::RParen)?);
                }
            }
            close.unwrap_or_else(|| self.tok().clone())
        };
        self.depth -= 1;
        let first = self.args.len() as u32;
        let count = list.len() as u32;
        self.args.extend_from_slice(&list);
        self.push(
            NodeKind::Call { func, first, count },
            name_tok.start,
            close.end,
        )
    }

    /// A number literal with the unit written after it.
    fn number(&mut self) -> PResult<NodeId> {
        let t = self.bump();
        let Tok::Num {
            value,
            details,
            unit: special,
        } = t.tok
        else {
            return Err(self.fail_here());
        };
        let mut end = t.end;
        let mut unit = special.map(|s| {
            ComplexUnit::simple(match s {
                SpecialUnit::Inch => SimpleUnit::Inch,
                SpecialUnit::Foot => SimpleUnit::Foot,
                SpecialUnit::Degree => SimpleUnit::Degree,
            })
        });
        let mut lent_unit = None;
        let mut unit_factors = Vec::new();
        if unit.is_none() {
            if let Some((u, factors, e)) = self.unit()? {
                unit = Some(u);
                unit_factors = factors;
                end = e;
            } else if *self.peek() == Tok::Name {
                // A name right after a number that is not a unit.
                let nt = self.tok().clone();
                if self.lends && matches!(details.form, NumberForm::Decimal { .. }) {
                    self.bump();
                    lent_unit = Some((nt.start, nt.end));
                    end = nt.end;
                } else {
                    return Err(Fail::Hard(self.hard_here()));
                }
            }
        }
        self.push(
            NodeKind::Number {
                value,
                negative: false,
                unit,
                unit_factors: unit_factors.into(),
                details,
                lent_unit,
            },
            t.start,
            end,
        )
    }

    /// A unit expression at the current token, with its factors as written and the byte
    /// offset after it; `None` (and nothing consumed) when no unit starts here.
    fn unit(&mut self) -> PResult<Option<(ComplexUnit, Vec<UnitFactor>, u32)>> {
        let Some((mut u, mut factors)) = self.unit_factor()? else {
            return Ok(None);
        };
        let mut end = self.toks[self.i - 1].end;
        loop {
            let m = self.mark();
            let divide = match self.peek() {
                Tok::Star => Some(false),
                Tok::Slash => Some(true),
                _ => None,
            };
            if divide.is_some() {
                self.bump();
            }
            let at = self.tok().start;
            let Some((f, mut more)) = self.unit_factor()? else {
                self.reset(m);
                break;
            };
            let combined = if divide == Some(true) {
                for g in &mut more {
                    g.power = -g.power;
                }
                u.divide_by(&f)
            } else {
                u.multiply_by(&f)
            };
            if combined.is_err() {
                return Err(Fail::Hard(ExprError::at(
                    ErrorKind::FailedToParse,
                    self.index_of(at),
                )));
            }
            factors.extend(more);
            end = self.toks[self.i - 1].end;
        }
        Ok(Some((u, factors, end)))
    }

    /// One unit factor: a unit name or a parenthesised unit expression, with an optional
    /// power `^n` (n a whole number from 1).
    fn unit_factor(&mut self) -> PResult<Option<(ComplexUnit, Vec<UnitFactor>)>> {
        let t = self.tok().clone();
        let (mut u, mut factors) = match t.tok {
            Tok::Name => {
                let Some(f) = unit_name(&self.src[t.start as usize..t.end as usize]) else {
                    return Ok(None);
                };
                self.bump();
                (factor_unit(f), vec![f])
            }
            Tok::LParen => {
                let m = self.mark();
                self.bump();
                match self.unit()? {
                    Some((u, factors, _)) if *self.peek() == Tok::RParen => {
                        self.bump();
                        (u, factors)
                    }
                    _ => {
                        self.reset(m);
                        return Ok(None);
                    }
                }
            }
            _ => return Ok(None),
        };
        if *self.peek() == Tok::Caret {
            match self.peek_at(1) {
                // A `^` at the end is the power operator (its operand is missing).
                Tok::End => {}
                Tok::Num {
                    value,
                    details:
                        crate::ast::NumericDetails {
                            form: NumberForm::Decimal { .. },
                            ..
                        },
                    unit: None,
                } if value.fract() == 0.0 && (1.0..=127.0).contains(value) => {
                    let n = *value as i32;
                    let caret = self.tok().start;
                    self.bump();
                    self.bump();
                    let too_big = || {
                        Fail::Hard(ExprError::at(
                            ErrorKind::FailedToParse,
                            utf16_index(self.src, caret as usize),
                        ))
                    };
                    if u.powi(n).is_err() {
                        return Err(too_big());
                    }
                    for f in &mut factors {
                        f.power = i8::try_from(i32::from(f.power) * n).map_err(|_| too_big())?;
                    }
                }
                _ => return Err(Fail::Hard(self.hard_here())),
            }
        }
        Ok(Some((u, factors)))
    }
}

/// Whether a token is an operator.
fn is_operator(t: &Tok) -> bool {
    matches!(
        t,
        Tok::Plus
            | Tok::Minus
            | Tok::Star
            | Tok::Slash
            | Tok::Modulo
            | Tok::Caret
            | Tok::Gt
            | Tok::Lt
            | Tok::Ge
            | Tok::Le
            | Tok::EqEq
            | Tok::Ne
            | Tok::And
            | Tok::Or
    )
}

fn factor_unit(f: UnitFactor) -> ComplexUnit {
    let mut u = ComplexUnit::UNITLESS;
    // A single factor always fits.
    let _ = u.push(f);
    u
}

/// The unit factor a name spells, if the name is a unit (`°` is the degree, `$` the dollar).
#[must_use]
pub fn unit_name(name: &str) -> Option<UnitFactor> {
    let simple = |unit| UnitFactor {
        unit,
        prefix: None,
        power: 1,
        spelling: cw_units::Spelling::Alternative,
    };
    match name {
        "°" => Some(simple(SimpleUnit::Degree)),
        "$" => Some(simple(SimpleUnit::Dollar)),
        _ => resolve_name(name),
    }
}

/// Parses the text of a value input, which may define a new parameter: `name = expression`
/// records `name` (it must be a valid name for a new parameter: see `is_new_name`) and parses
/// the expression after the `=`. Text starting with `=` is empty. Creating the parameter is
/// the caller's work.
///
/// # Errors
/// [`ErrorKind::ExpressionIsEmpty`] for blank text or text starting with `=`;
/// [`ErrorKind::FailedToParse`] at the name when it is not a valid new name; the errors of
/// [`parse_with`] for the expression (positions are indexes in the whole text).
pub fn parse_value_input(
    src: &str,
    opts: &ParseOptions,
    is_new_name: &dyn Fn(&str) -> bool,
    lookup: &mut dyn FnMut(&str) -> Result<Lookup, ExprError>,
) -> Result<(Option<String>, Ast), ExprError> {
    let toks = tokenize(
        src,
        LexOptions {
            fractional_lengths: opts.fractional_lengths,
        },
    );
    if toks.first().is_some_and(|t| t.tok == Tok::Assign) {
        return Err(ExprError::new(ErrorKind::ExpressionIsEmpty));
    }
    if let (Some(name), Some(eq)) = (toks.first(), toks.get(1))
        && eq.tok == Tok::Assign
    {
        let text = &src[name.start as usize..name.end as usize];
        if !is_new_name(text) {
            return Err(ExprError::at(
                ErrorKind::FailedToParse,
                utf16_index(src, name.start as usize),
            ));
        }
        let offset = utf16_index(src, eq.end as usize);
        let ast = parse_with(&src[eq.end as usize..], opts, lookup).map_err(|mut e| {
            if e.kind.is_positional() {
                e.position += offset;
            }
            e
        })?;
        return Ok((Some(text.to_owned()), ast));
    }
    Ok((None, parse_with(src, opts, lookup)?))
}
