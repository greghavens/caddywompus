//! Recursive-descent parser.
//!
//! Grammar, lowest precedence first (see [`crate::policy`] for the unconfirmed choices):
//!
//! ```text
//! expr     := and ('or' and)*
//! and      := cmp ('and' cmp)*
//! cmp      := add (('>' | '<' | '>=' | '<=' | '==' | '<>') add)*
//! add      := mul (('+' | '-') mul)*
//! mul      := pow (('*' | '/' | '%') pow)*
//! pow      := unary ('^' unary)*               left-associative
//! unary    := ('-' | '+') unary | primary
//! primary  := quantity | constant | 'true' | 'false' | text | name
//!           | function '(' [expr (';' expr)*] ')' | '(' expr ')'
//! quantity := number [unit] (number unit)*      side-by-side quantities add
//! unit     := (unit-name | '"' | '°' | '$' | '%') ['^' ['-' | '+'] digits]
//! ```

use cw_units::{UnitFactor, resolve_name};

use crate::ast::{Ast, BinOp, Node, NodeId, NodeKind, NumericDetails};
use crate::error::{ErrorKind, ExprError};
use crate::functions::{Constant, Function};
use crate::lexer::{Tok, Token, char_index, tokenize};
use crate::policy;

/// Parses expression text into a syntax tree.
///
/// # Errors
/// [`ErrorKind::ExpressionIsEmpty`] for blank text, [`ErrorKind::AbruptTermination`] when the
/// text ends inside a construct, [`ErrorKind::IncompleteExpression`] for an operator without an
/// operand and [`ErrorKind::FailedToParse`] for any other syntax error.
pub fn parse(src: &str) -> Result<Ast, ExprError> {
    if src.trim().is_empty() {
        return Err(ExprError::new(ErrorKind::ExpressionIsEmpty));
    }
    let toks = tokenize(src)?;
    let mut p = Parser {
        src,
        toks,
        i: 0,
        nodes: Vec::new(),
        heights: Vec::new(),
        args: Vec::new(),
        open: 0,
        depth: 0,
    };
    let root = p.expr()?;
    if p.peek() != &Tok::End {
        return Err(p.unexpected());
    }
    Ok(Ast {
        source: src.into(),
        nodes: p.nodes,
        args: p.args,
        root,
    })
}

struct Parser<'a> {
    src: &'a str,
    toks: Vec<Token>,
    i: usize,
    nodes: Vec<Node>,
    /// Height of each node's subtree (1 for a leaf).
    heights: Vec<u32>,
    args: Vec<NodeId>,
    /// Number of open parentheses / calls.
    open: u32,
    depth: u32,
}

impl Parser<'_> {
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

    fn err_here(&self, kind: ErrorKind) -> ExprError {
        ExprError::at(kind, char_index(self.src, self.tok().start as usize))
    }

    /// The error for a token that cannot appear here.
    fn unexpected(&self) -> ExprError {
        match self.peek() {
            Tok::End if self.open > 0 => self.err_here(ErrorKind::AbruptTermination),
            _ => self.err_here(ErrorKind::FailedToParse),
        }
    }

    /// The error for a missing operand: an operator without its operand is an incomplete
    /// expression, also when a closing delimiter follows the operator (`(1 +)`, `max(1 +; 2)`).
    fn missing_operand(&self) -> ExprError {
        let after_operator = self.i > 0 && is_operator(&self.toks[self.i - 1].tok);
        match self.peek() {
            Tok::End if self.open > 0 => self.err_here(ErrorKind::AbruptTermination),
            t if *t == Tok::End || is_operator(t) => self.err_here(ErrorKind::IncompleteExpression),
            Tok::RParen | Tok::Semi | Tok::Comma | Tok::RBrace if after_operator => {
                self.err_here(ErrorKind::IncompleteExpression)
            }
            _ => self.err_here(ErrorKind::FailedToParse),
        }
    }

    /// Adds a node. Fails when the tree would get deeper than [`policy::MAX_TREE_DEPTH`], so
    /// that the recursive passes over the tree (type inference, code generation, formatting)
    /// cannot exhaust the stack on long operator chains such as `1+1+...+1`.
    fn push(&mut self, kind: NodeKind, start: u32, end: u32) -> Result<NodeId, ExprError> {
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
            return Err(ExprError::at(
                ErrorKind::FailedToParse,
                char_index(self.src, start as usize),
            ));
        }
        self.nodes.push(Node { kind, start, end });
        self.heights.push(height);
        Ok((self.nodes.len() - 1) as NodeId)
    }

    fn span(&self, id: NodeId) -> (u32, u32) {
        let n = &self.nodes[id as usize];
        (n.start, n.end)
    }

    fn binary(
        &mut self,
        op: BinOp,
        lhs: NodeId,
        rhs: NodeId,
        juxtaposed: bool,
    ) -> Result<NodeId, ExprError> {
        let (s, _) = self.span(lhs);
        let (_, e) = self.span(rhs);
        self.push(
            NodeKind::Binary {
                op,
                lhs,
                rhs,
                juxtaposed,
            },
            s,
            e,
        )
    }

    fn enter(&mut self) -> Result<(), ExprError> {
        self.depth += 1;
        if self.depth > policy::MAX_NESTING {
            return Err(self.err_here(ErrorKind::FailedToParse));
        }
        Ok(())
    }

    fn expr(&mut self) -> Result<NodeId, ExprError> {
        self.enter()?;
        let mut lhs = self.and()?;
        while self.peek() == &Tok::Or {
            self.bump();
            let rhs = self.and()?;
            lhs = self.binary(BinOp::Or, lhs, rhs, false)?;
        }
        self.depth -= 1;
        Ok(lhs)
    }

    fn and(&mut self) -> Result<NodeId, ExprError> {
        let mut lhs = self.cmp()?;
        while self.peek() == &Tok::And {
            self.bump();
            let rhs = self.cmp()?;
            lhs = self.binary(BinOp::And, lhs, rhs, false)?;
        }
        Ok(lhs)
    }

    fn cmp(&mut self) -> Result<NodeId, ExprError> {
        let mut lhs = self.add()?;
        loop {
            let op = match self.peek() {
                Tok::Gt => BinOp::Gt,
                Tok::Lt => BinOp::Lt,
                Tok::Ge => BinOp::Ge,
                Tok::Le => BinOp::Le,
                Tok::EqEq => BinOp::Eq,
                Tok::Ne => BinOp::Ne,
                _ => return Ok(lhs),
            };
            self.bump();
            let rhs = self.add()?;
            lhs = self.binary(op, lhs, rhs, false)?;
        }
    }

    fn add(&mut self) -> Result<NodeId, ExprError> {
        let mut lhs = self.mul()?;
        loop {
            let op = match self.peek() {
                Tok::Plus => BinOp::Add,
                Tok::Minus => BinOp::Sub,
                _ => return Ok(lhs),
            };
            self.bump();
            let rhs = self.mul()?;
            lhs = self.binary(op, lhs, rhs, false)?;
        }
    }

    fn mul(&mut self) -> Result<NodeId, ExprError> {
        let mut lhs = self.pow()?;
        loop {
            let op = match self.peek() {
                Tok::Star => BinOp::Mul,
                Tok::Slash => BinOp::Div,
                Tok::Modulo => BinOp::Mod,
                _ => return Ok(lhs),
            };
            self.bump();
            let rhs = self.pow()?;
            lhs = self.binary(op, lhs, rhs, false)?;
        }
    }

    fn pow(&mut self) -> Result<NodeId, ExprError> {
        let mut base = if policy::UNARY_MINUS_ABOVE_POWER {
            self.unary()?
        } else {
            self.primary()?
        };
        // Fusion's power level is a do-while left fold: the accumulator is the
        // left operand of each new power node (the fold's construction is recorded
        // at registry r2 item 1), so `2^3^2` is `(2^3)^2`.
        while self.peek() == &Tok::Caret {
            self.bump();
            self.enter()?;
            let exp = self.unary()?;
            self.depth -= 1;
            base = self.binary(BinOp::Pow, base, exp, false)?;
        }
        Ok(base)
    }

    fn unary(&mut self) -> Result<NodeId, ExprError> {
        match self.peek() {
            Tok::Minus => {
                let t = self.bump();
                self.enter()?;
                let inner = self.unary()?;
                self.depth -= 1;
                self.negate(inner, t.start)
            }
            Tok::Plus if policy::UNARY_PLUS_ACCEPTED => {
                self.bump();
                self.enter()?;
                let r = self.unary();
                self.depth -= 1;
                r
            }
            _ => {
                if policy::UNARY_MINUS_ABOVE_POWER {
                    self.primary()
                } else {
                    self.pow()
                }
            }
        }
    }

    /// Unary minus; folded into a number literal written right after it.
    fn negate(&mut self, inner: NodeId, start: u32) -> Result<NodeId, ExprError> {
        let end = self.nodes[inner as usize].end;
        if let NodeKind::Number { negative, .. } = &mut self.nodes[inner as usize].kind {
            *negative = !*negative;
            self.nodes[inner as usize].start = start;
            return Ok(inner);
        }
        self.push(NodeKind::Neg(inner), start, end)
    }

    fn primary(&mut self) -> Result<NodeId, ExprError> {
        let t = self.tok().clone();
        match t.tok {
            Tok::Num(_) => self.quantity(),
            Tok::Text(s) => {
                self.bump();
                self.push(NodeKind::Text(s), t.start, t.end)
            }
            Tok::LParen => {
                self.bump();
                self.open += 1;
                let inner = self.expr()?;
                if self.peek() != &Tok::RParen {
                    return Err(self.unexpected());
                }
                let close = self.bump();
                self.open -= 1;
                self.push(NodeKind::Paren(inner), t.start, close.end)
            }
            Tok::Name => {
                let name = &self.src[t.start as usize..t.end as usize];
                if self.peek_at(1) == &Tok::LParen
                    && let Some(f) = Function::from_name(name)
                {
                    return self.call(f);
                }
                self.bump();
                let kind = match name {
                    "true" => NodeKind::Bool(true),
                    "false" => NodeKind::Bool(false),
                    _ => match Constant::from_name(name) {
                        Some(c) => NodeKind::Constant(c),
                        None => NodeKind::Name,
                    },
                };
                self.push(kind, t.start, t.end)
            }
            _ => Err(self.missing_operand()),
        }
    }

    fn call(&mut self, func: Function) -> Result<NodeId, ExprError> {
        let name_tok = self.bump();
        self.bump(); // `(`
        self.open += 1;
        let mut list: Vec<NodeId> = Vec::new();
        if self.peek() != &Tok::RParen {
            loop {
                list.push(self.expr()?);
                match self.peek() {
                    Tok::Semi => {
                        self.bump();
                    }
                    Tok::Comma if policy::COMMA_ACCEPTED => {
                        self.bump();
                    }
                    Tok::RParen => break,
                    _ => return Err(self.unexpected()),
                }
            }
        }
        let close = self.bump();
        self.open -= 1;
        let (min, max) = func.arity();
        if list.len() < min || max.is_some_and(|m| list.len() > m) {
            return Err(ExprError::at(
                ErrorKind::FailedToParse,
                char_index(self.src, name_tok.start as usize),
            ));
        }
        let first = self.args.len() as u32;
        let count = list.len() as u32;
        self.args.extend_from_slice(&list);
        self.push(
            NodeKind::Call { func, first, count },
            name_tok.start,
            close.end,
        )
    }

    /// A number with an optional unit, followed by further side-by-side quantities.
    fn quantity(&mut self) -> Result<NodeId, ExprError> {
        let mut lhs = self.number()?;
        let has_unit = |p: &Self, id: NodeId| {
            matches!(
                p.nodes[id as usize].kind,
                NodeKind::Number { unit: Some(_), .. }
            )
        };
        // The last quantity of the chain decides whether another one may follow
        // (`1 ft 2 in 3 in`).
        let mut last = lhs;
        while policy::JUXTAPOSED_QUANTITIES_ADD
            && has_unit(self, last)
            && matches!(self.peek(), Tok::Num(_))
        {
            let rhs = self.number()?;
            if !has_unit(self, rhs) {
                let n = &self.nodes[rhs as usize];
                return Err(ExprError::at(
                    ErrorKind::FailedToParse,
                    char_index(self.src, n.end as usize),
                ));
            }
            lhs = self.binary(BinOp::Add, lhs, rhs, true)?;
            last = rhs;
        }
        Ok(lhs)
    }

    fn number(&mut self) -> Result<NodeId, ExprError> {
        let t = self.bump();
        let Tok::Num(value) = t.tok else {
            return Err(self.unexpected());
        };
        let text = &self.src[t.start as usize..t.end as usize];
        let details = numeric_details(text);
        let mut end = t.end;
        let mut unit = None;
        match self.peek().clone() {
            Tok::UnitSym(f) => {
                end = self.bump().end;
                unit = Some(f);
            }
            Tok::Name => {
                let nt = self.tok().clone();
                let name = &self.src[nt.start as usize..nt.end as usize];
                let is_call =
                    self.peek_at(1) == &Tok::LParen && Function::from_name(name).is_some();
                if !is_call && let Some(f) = resolve_name(name) {
                    self.bump();
                    end = nt.end;
                    unit = Some(f);
                }
            }
            _ => {}
        }
        if let Some(f) = &mut unit
            && self.peek() == &Tok::Caret
            && let Some((power, e)) = self.unit_power()
        {
            f.power = power;
            end = e;
        }
        self.push(
            NodeKind::Number {
                value,
                negative: false,
                unit,
                details,
            },
            t.start,
            end,
        )
    }

    /// `^` followed by an optionally signed whole number binds to the unit before it
    /// (`10 mm^2` is ten square millimetres). Consumes the tokens only when they match.
    fn unit_power(&mut self) -> Option<(i8, u32)> {
        let mut k = 1;
        let neg = match self.peek_at(k) {
            Tok::Minus => {
                k += 1;
                true
            }
            Tok::Plus => {
                k += 1;
                false
            }
            _ => false,
        };
        let tok = &self.toks[(self.i + k).min(self.toks.len() - 1)];
        let Tok::Num(_) = tok.tok else {
            return None;
        };
        let digits = &self.src[tok.start as usize..tok.end as usize];
        if !digits.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
        let v: i8 = digits.parse().ok()?;
        if v == 0 {
            return None;
        }
        let end = tok.end;
        // A unit power followed by a unit (`m^2 s`) is not a unit power.
        if matches!(self.peek_at(k + 1), Tok::UnitSym(_)) {
            return None;
        }
        for _ in 0..=k {
            self.bump();
        }
        Some((if neg { -v } else { v }, end))
    }
}

/// Whether a token is a unary or binary operator.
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

fn numeric_details(text: &str) -> NumericDetails {
    let lower = text.find(['e', 'E']);
    let mantissa = &text[..lower.unwrap_or(text.len())];
    let precision = mantissa
        .find('.')
        .map_or(0, |d| (mantissa.len() - d - 1).min(u8::MAX as usize) as u8);
    NumericDetails {
        precision,
        scientific: lower.is_some(),
    }
}

/// Parses `name = expression`. Returns the name's byte range and the expression's syntax tree.
///
/// # Errors
/// [`ErrorKind::FailedToParse`] when the text does not start with a name and `=`; the errors of
/// [`parse`] for the expression. Error positions are character indexes in the whole equation
/// text; node positions in the returned tree are relative to the expression part.
pub fn parse_equation(src: &str) -> Result<(core::ops::Range<usize>, Ast), ExprError> {
    let toks = tokenize(src)?;
    match (toks.first(), toks.get(1)) {
        (
            Some(Token {
                tok: Tok::Name,
                start,
                end,
            }),
            Some(Token {
                tok: Tok::Assign,
                end: eq_end,
                ..
            }),
        ) => {
            let offset = char_index(src, *eq_end as usize);
            let ast = parse(&src[*eq_end as usize..]).map_err(|mut e| {
                e.position += offset;
                e
            })?;
            Ok((*start as usize..*end as usize, ast))
        }
        _ => Err(ExprError::at(ErrorKind::FailedToParse, 0)),
    }
}

/// The unit factor of a resolved standalone unit name, if the name is a unit.
#[inline]
pub(crate) fn unit_name(name: &str) -> Option<UnitFactor> {
    resolve_name(name)
}
