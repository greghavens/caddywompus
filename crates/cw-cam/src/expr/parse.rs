//! Scanner and syntax tree of the CAM expression language.
//!
//! Lexical rules: whitespace separates tokens; integer literals accumulate in a wrapping 32-bit
//! int; `.` and `,` are both decimal separators (the comma is never a list separator); a
//! fraction accumulates digit by digit; `e`/`E` directly followed by a digit, `(`, `+` or `-`
//! becomes `* 10 ^ ...` with an internal multiply that binds tighter than `/`; letters (or the
//! inch mark) after a number are a unit suffix; strings use single quotes with backslash
//! escapes; names may contain dots; `;` separates list elements and call arguments.
//!
//! Precedence: the operator code is the precedence (lower binds tighter): `^` 0, internal `*`
//! 1, `/` 2, `*` 3, `-` 4, `+` 5, `<` 6, `<=` 7, `>` 8, `>=` 9, `==` 10, `!=` 11, `&&` 12,
//! `||` 13. Equal codes associate to the right, except `/` and `-`, which associate to the
//! left. Unary `-`, `+` and `!` apply to the operand that follows and bind tighter than every
//! binary operator.

use super::units::{self, Unit};
use super::value::ExprCode;

/// A binary operator, identified by its code (which is its precedence).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BinOp {
    /// `^` (code 0).
    Pow,
    /// Internal `*` from exponent notation (code 1).
    ExpMul,
    /// `/` (code 2).
    Div,
    /// `*` (code 3).
    Mul,
    /// `-` (code 4).
    Sub,
    /// `+` (code 5).
    Add,
    /// `<` (code 6).
    Lt,
    /// `<=` (code 7).
    Le,
    /// `>` (code 8).
    Gt,
    /// `>=` (code 9).
    Ge,
    /// `==` (code 10).
    Eq,
    /// `!=` (code 11).
    Ne,
    /// `&&` (code 12).
    And,
    /// `||` (code 13).
    Or,
}

impl BinOp {
    /// The operator code, which is also its precedence (lower binds tighter).
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            BinOp::Pow => 0,
            BinOp::ExpMul => 1,
            BinOp::Div => 2,
            BinOp::Mul => 3,
            BinOp::Sub => 4,
            BinOp::Add => 5,
            BinOp::Lt => 6,
            BinOp::Le => 7,
            BinOp::Gt => 8,
            BinOp::Ge => 9,
            BinOp::Eq => 10,
            BinOp::Ne => 11,
            BinOp::And => 12,
            BinOp::Or => 13,
        }
    }

    /// The printed token (the internal multiply prints as `*`).
    #[must_use]
    pub const fn token(self) -> &'static str {
        match self {
            BinOp::Pow => "^",
            BinOp::ExpMul | BinOp::Mul => "*",
            BinOp::Div => "/",
            BinOp::Sub => "-",
            BinOp::Add => "+",
            BinOp::Lt => "<",
            BinOp::Le => "<=",
            BinOp::Gt => ">",
            BinOp::Ge => ">=",
            BinOp::Eq => "==",
            BinOp::Ne => "!=",
            BinOp::And => "&&",
            BinOp::Or => "||",
        }
    }

    /// `/` after `/` and `-` after `-` associate to the left; every other tie to the right.
    const fn left_associative(self) -> bool {
        matches!(self, BinOp::Div | BinOp::Sub)
    }
}

/// A numeric literal before unit conversion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Number {
    /// Integer literal.
    Int(i32),
    /// Decimal literal.
    Double(f64),
}

/// Syntax tree node.
#[derive(Clone, Debug, PartialEq)]
pub enum Node {
    /// Numeric literal with an optional unit.
    Number {
        /// The literal.
        value: Number,
        /// Its unit (explicit suffix or the default unit).
        unit: Option<Unit>,
    },
    /// String literal.
    Str(String),
    /// A (possibly dotted) name.
    Name(String),
    /// A method call; `name` may be dotted (`Math.sin`) or bare (`sin`, resolved on `Math`).
    Call {
        /// The called name as written.
        name: String,
        /// Arguments.
        args: Vec<Node>,
    },
    /// Binary operator.
    Binary {
        /// Operator.
        op: BinOp,
        /// Left operand.
        left: Box<Node>,
        /// Right operand.
        right: Box<Node>,
    },
    /// Unary sign (`negative` for `-`).
    Sign {
        /// True for `-`.
        negative: bool,
        /// Operand.
        operand: Box<Node>,
    },
    /// Logical not.
    Not(Box<Node>),
    /// `cond ? a : b`.
    IfThenElse {
        /// Condition.
        cond: Box<Node>,
        /// Value when true.
        then: Box<Node>,
        /// Value when false.
        otherwise: Box<Node>,
    },
    /// `[a; b; ...]`.
    List(Vec<Node>),
}

impl Node {
    /// Gives every numeric literal of the tree `unit`, replacing explicit units.
    pub fn set_literal_units(&mut self, unit: Unit) {
        match self {
            Node::Number { unit: u, .. } => *u = Some(unit),
            Node::Str(_) | Node::Name(_) => {}
            Node::Call { args, .. } | Node::List(args) => {
                for a in args {
                    a.set_literal_units(unit);
                }
            }
            Node::Binary { left, right, .. } => {
                left.set_literal_units(unit);
                right.set_literal_units(unit);
            }
            Node::Sign { operand, .. } | Node::Not(operand) => operand.set_literal_units(unit),
            Node::IfThenElse {
                cond,
                then,
                otherwise,
            } => {
                cond.set_literal_units(unit);
                then.set_literal_units(unit);
                otherwise.set_literal_units(unit);
            }
        }
    }

    /// Collects every name the tree reads (variables, not called methods).
    pub fn names(&self, out: &mut Vec<String>) {
        match self {
            Node::Name(n) => out.push(n.clone()),
            Node::Call { args, .. } | Node::List(args) => args.iter().for_each(|a| a.names(out)),
            Node::Binary { left, right, .. } => {
                left.names(out);
                right.names(out);
            }
            Node::Sign { operand, .. } | Node::Not(operand) => operand.names(out),
            Node::IfThenElse {
                cond,
                then,
                otherwise,
            } => {
                cond.names(out);
                then.names(out);
                otherwise.names(out);
            }
            Node::Number { .. } | Node::Str(_) => {}
        }
    }

    /// Prints the tree in the language's own notation (fully parenthesized binary operators,
    /// `(cond) ? (a) : (b)` for the conditional).
    #[must_use]
    pub fn to_expression(&self) -> String {
        match self {
            Node::Number { value, unit } => {
                let v = match value {
                    Number::Int(i) => i.to_string(),
                    Number::Double(d) => format!("{d:?}"),
                };
                match unit {
                    Some(u) => format!("{v}{}", u.short_name()),
                    None => v,
                }
            }
            Node::Str(s) => format!("'{s}'"),
            Node::Name(n) => n.clone(),
            Node::Call { name, args } => {
                let parts: Vec<String> = args.iter().map(Node::to_expression).collect();
                format!("{name}({})", parts.join("; "))
            }
            Node::Binary { op, left, right } => format!(
                "({} {} {})",
                left.to_expression(),
                op.token(),
                right.to_expression()
            ),
            Node::Sign { negative, operand } => {
                format!(
                    "{}{}",
                    if *negative { "-" } else { "+" },
                    operand.to_expression()
                )
            }
            Node::Not(o) => format!("!{}", o.to_expression()),
            Node::IfThenElse {
                cond,
                then,
                otherwise,
            } => format!(
                "({}) ? ({}) : ({})",
                cond.to_expression(),
                then.to_expression(),
                otherwise.to_expression()
            ),
            Node::List(items) => {
                let parts: Vec<String> = items.iter().map(Node::to_expression).collect();
                format!("[{}]", parts.join("; "))
            }
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
enum Tok {
    Num(Number, Option<Unit>),
    Str(String),
    Name(String),
    LParen,
    RParen,
    LBracket,
    RBracket,
    Semi,
    Question,
    Colon,
    Not,
    Op(BinOp),
    /// Whitespace then `+`/`-` after a closing parenthesis: the group before it takes the
    /// default unit in every literal.
    PushUnit,
}

/// Parse failure: the error code of the result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ParseError(pub ExprCode);

struct Scanner {
    chars: Vec<char>,
    pos: usize,
    default_unit: Option<Unit>,
    /// After an exponent rewrite: the index of the mantissa token. The exponent literal never
    /// takes the default unit; the unit decision made at its end goes to the mantissa.
    in_exponent: Option<usize>,
}

impl Scanner {
    fn peek(&self) -> Option<char> {
        self.chars.get(self.pos).copied()
    }

    fn peek_at(&self, off: usize) -> Option<char> {
        self.chars.get(self.pos + off).copied()
    }

    fn skip_ws(&mut self) {
        while self.peek().is_some_and(char::is_whitespace) {
            self.pos += 1;
        }
    }

    /// Tokens, plus for each `;` in order whether whitespace preceded it.
    fn scan(mut self) -> Result<(Vec<Tok>, Vec<bool>), ParseError> {
        let mut out = Vec::new();
        let mut spaced_semis = Vec::new();
        loop {
            let spaced = self.peek().is_some_and(char::is_whitespace);
            self.skip_ws();
            let Some(c) = self.peek() else { break };
            if c.is_ascii_digit()
                || ((c == '.' || c == ',') && self.peek_at(1).is_some_and(|d| d.is_ascii_digit()))
            {
                self.number(&mut out)?;
                continue;
            }
            self.pos += 1;
            let tok = match c {
                '.' | ',' => return Err(ParseError(ExprCode::SyntaxError)),
                '\'' => Tok::Str(self.string()?),
                '(' => Tok::LParen,
                ')' => {
                    if self.default_unit.is_some() && self.ws_then_sign() {
                        out.push(Tok::RParen);
                        Tok::PushUnit
                    } else {
                        Tok::RParen
                    }
                }
                '[' => Tok::LBracket,
                ']' => Tok::RBracket,
                ';' => {
                    spaced_semis.push(spaced);
                    Tok::Semi
                }
                '?' => Tok::Question,
                ':' => Tok::Colon,
                '^' => Tok::Op(BinOp::Pow),
                '*' => Tok::Op(BinOp::Mul),
                '/' => Tok::Op(BinOp::Div),
                '-' => Tok::Op(BinOp::Sub),
                '+' => Tok::Op(BinOp::Add),
                '<' => self.with_eq(BinOp::Lt, BinOp::Le),
                '>' => self.with_eq(BinOp::Gt, BinOp::Ge),
                '!' => {
                    if self.peek() == Some('=') {
                        self.pos += 1;
                        Tok::Op(BinOp::Ne)
                    } else {
                        Tok::Not
                    }
                }
                '=' => {
                    if self.peek() == Some('=') {
                        self.pos += 1;
                        Tok::Op(BinOp::Eq)
                    } else {
                        return Err(ParseError(ExprCode::SyntaxError));
                    }
                }
                '&' => self.doubled('&', BinOp::And)?,
                '|' => self.doubled('|', BinOp::Or)?,
                c if c.is_alphabetic() || c == '_' => {
                    let start = self.pos - 1;
                    while self
                        .peek()
                        .is_some_and(|d| d.is_alphanumeric() || d == '_' || d == '.')
                    {
                        self.pos += 1;
                    }
                    Tok::Name(self.chars[start..self.pos].iter().collect())
                }
                _ => return Err(ParseError(ExprCode::SyntaxError)),
            };
            out.push(tok);
        }
        Ok((out, spaced_semis))
    }

    fn with_eq(&mut self, plain: BinOp, eq: BinOp) -> Tok {
        if self.peek() == Some('=') {
            self.pos += 1;
            Tok::Op(eq)
        } else {
            Tok::Op(plain)
        }
    }

    fn doubled(&mut self, c: char, op: BinOp) -> Result<Tok, ParseError> {
        if self.peek() == Some(c) {
            self.pos += 1;
            Ok(Tok::Op(op))
        } else {
            Err(ParseError(ExprCode::SyntaxError))
        }
    }

    fn string(&mut self) -> Result<String, ParseError> {
        let mut s = String::new();
        loop {
            let Some(c) = self.peek() else {
                return Err(ParseError(ExprCode::SyntaxString));
            };
            self.pos += 1;
            match c {
                '\'' => return Ok(s),
                '\\' => {
                    let Some(e) = self.peek() else {
                        return Err(ParseError(ExprCode::SyntaxString));
                    };
                    self.pos += 1;
                    s.push(match e {
                        '"' | '\'' | '\\' => e,
                        'b' => '\u{8}',
                        'f' => '\u{c}',
                        'n' => '\n',
                        'r' => '\r',
                        't' => '\t',
                        'v' => '\u{b}',
                        _ => return Err(ParseError(ExprCode::SyntaxString)),
                    });
                }
                _ => s.push(c),
            }
        }
    }

    fn number(&mut self, out: &mut Vec<Tok>) -> Result<(), ParseError> {
        let mantissa = self.in_exponent.take();
        let mut int: i32 = 0;
        while let Some(d) = self.peek().and_then(|c| c.to_digit(10)) {
            int = int.wrapping_mul(10).wrapping_add(d as i32);
            self.pos += 1;
        }
        let mut value = Number::Int(int);
        if matches!(self.peek(), Some('.') | Some(',')) {
            if !self.peek_at(1).is_some_and(|d| d.is_ascii_digit()) {
                return Err(ParseError(ExprCode::SyntaxError));
            }
            self.pos += 1;
            let mut v = f64::from(int);
            let mut scale = 1.0f64;
            while let Some(d) = self.peek().and_then(|c| c.to_digit(10)) {
                scale *= 10.0;
                v += f64::from(d) / scale;
                self.pos += 1;
            }
            value = Number::Double(v);
        }
        // Exponent: `e`/`E` immediately followed by a digit, `(`, `+` or `-`.
        if matches!(self.peek(), Some('e') | Some('E'))
            && matches!(self.peek_at(1), Some(c) if c.is_ascii_digit() || matches!(c, '(' | '+' | '-'))
        {
            self.pos += 1;
            out.push(Tok::Num(value, None));
            self.in_exponent = Some(mantissa.unwrap_or(out.len() - 1));
            out.push(Tok::Op(BinOp::ExpMul));
            out.push(Tok::Num(Number::Int(10), None));
            out.push(Tok::Op(BinOp::Pow));
            return Ok(());
        }
        // Unit suffix, with or without spaces.
        let save = self.pos;
        self.skip_ws();
        if self.peek() == Some('%') {
            return Err(ParseError(ExprCode::SyntaxError));
        }
        if self.peek().is_some_and(units::starts_unit) {
            let start = self.pos;
            let mut end = start;
            while self
                .chars
                .get(end)
                .copied()
                .is_some_and(units::continues_unit)
            {
                end += 1;
            }
            // Longest prefix that is a known spelling; otherwise the letters read are an
            // unknown unit.
            for stop in (start + 1..=end).rev() {
                let spelling: String = self.chars[start..stop].iter().collect();
                if let Some(u) = units::to_unit(&spelling) {
                    self.pos = stop;
                    out.push(Tok::Num(value, Some(u)));
                    return Ok(());
                }
            }
            return Err(ParseError(ExprCode::UnitExists));
        }
        self.pos = save;
        if self.peek() == Some('?') {
            return Err(ParseError(ExprCode::SyntaxError));
        }
        let unit = self
            .default_unit
            .filter(|_| self.takes_default_unit(matches!(value, Number::Int(_))));
        match mantissa {
            Some(i) => {
                if let Tok::Num(v, None) = &out[i] {
                    out[i] = Tok::Num(*v, unit);
                }
                out.push(Tok::Num(value, None));
            }
            None => out.push(Tok::Num(value, unit)),
        }
        Ok(())
    }

    /// True when whitespace is followed by `+` or `-`.
    fn ws_then_sign(&self) -> bool {
        let mut i = self.pos;
        if !self.chars.get(i).is_some_and(|c| c.is_whitespace()) {
            return false;
        }
        while self.chars.get(i).is_some_and(|c| c.is_whitespace()) {
            i += 1;
        }
        matches!(self.chars.get(i), Some('+' | '-'))
    }

    /// Whether a unit-less literal that just ended takes the default unit, decided by what
    /// ends it: the end of the text or `)`, `]`, `:` always; `+`/`-` directly or after
    /// whitespace always; another operator directly after a whole number; nothing else (a
    /// `;`, `?`, or an operator after whitespace or after a decimal number).
    fn takes_default_unit(&self, whole: bool) -> bool {
        let direct = self.peek();
        let mut i = self.pos;
        while self.chars.get(i).is_some_and(|c| c.is_whitespace()) {
            i += 1;
        }
        let next = self.chars.get(i).copied();
        match next {
            None | Some(')' | ']' | ':' | '+' | '-') => true,
            _ if direct.is_some_and(char::is_whitespace) => false,
            Some('*' | '/' | '^' | '<' | '>' | '=' | '!' | '&' | '|') => whole,
            _ => false,
        }
    }
}

struct Parser {
    toks: Vec<Tok>,
    pos: usize,
    default_unit: Option<Unit>,
    /// For each `;` in order, whether whitespace preceded it.
    spaced_semis: Vec<bool>,
}

impl Parser {
    fn skip_markers(&self, mut i: usize) -> usize {
        while self.toks.get(i) == Some(&Tok::PushUnit) {
            i += 1;
        }
        i
    }

    fn peek(&self) -> Option<&Tok> {
        self.toks.get(self.skip_markers(self.pos))
    }

    fn next(&mut self) -> Option<Tok> {
        self.pos = self.skip_markers(self.pos);
        let t = self.toks.get(self.pos).cloned();
        self.pos += 1;
        t
    }

    /// The error of a `;` outside a list or call at the cursor: directly after a number it is
    /// a list error, otherwise (after whitespace or another token) a syntax error.
    fn stray_semicolon(&self) -> ParseError {
        let at = self.skip_markers(self.pos);
        let index = self.toks[..at].iter().filter(|t| **t == Tok::Semi).count();
        let after_number = at > 0
            && matches!(self.toks[at - 1], Tok::Num(..))
            && !self.spaced_semis.get(index).copied().unwrap_or(false);
        ParseError(if after_number {
            ExprCode::SyntaxList
        } else {
            ExprCode::SyntaxError
        })
    }

    /// Consumes a [`Tok::PushUnit`] marker right at the cursor.
    fn take_push_unit(&mut self) -> bool {
        if self.toks.get(self.pos) == Some(&Tok::PushUnit) {
            self.pos += 1;
            true
        } else {
            false
        }
    }

    fn expression(&mut self) -> Result<Node, ParseError> {
        let cond = self.binary(None)?;
        if self.peek() == Some(&Tok::Question) {
            self.pos += 1;
            let then = self.expression()?;
            if self.next() != Some(Tok::Colon) {
                return Err(ParseError(ExprCode::SyntaxBracket));
            }
            let otherwise = self.expression()?;
            return Ok(Node::IfThenElse {
                cond: Box::new(cond),
                then: Box::new(then),
                otherwise: Box::new(otherwise),
            });
        }
        Ok(cond)
    }

    fn binary(&mut self, limit: Option<BinOp>) -> Result<Node, ParseError> {
        let mut lhs = self.unary()?;
        while let Some(Tok::Op(op)) = self.peek() {
            let op = *op;
            if let Some(outer) = limit {
                let tighter = op.code() < outer.code();
                let tie_right = op.code() == outer.code() && !op.left_associative();
                if !(tighter || tie_right) {
                    break;
                }
            }
            self.pos += 1;
            let rhs = self.binary(Some(op))?;
            lhs = Node::Binary {
                op,
                left: Box::new(lhs),
                right: Box::new(rhs),
            };
        }
        Ok(lhs)
    }

    fn unary(&mut self) -> Result<Node, ParseError> {
        match self.peek() {
            Some(Tok::Op(BinOp::Sub)) | Some(Tok::Op(BinOp::Add)) => {
                let negative = self.peek() == Some(&Tok::Op(BinOp::Sub));
                self.pos += 1;
                Ok(Node::Sign {
                    negative,
                    operand: Box::new(self.unary()?),
                })
            }
            Some(Tok::Not) => {
                self.pos += 1;
                Ok(Node::Not(Box::new(self.unary()?)))
            }
            _ => self.atom(),
        }
    }

    fn atom(&mut self) -> Result<Node, ParseError> {
        match self.next() {
            None => Err(ParseError(ExprCode::SyntaxExpression)),
            Some(Tok::Num(value, unit)) => Ok(Node::Number { value, unit }),
            Some(Tok::Str(s)) => Ok(Node::Str(s)),
            Some(Tok::Name(name)) => {
                if self.peek() == Some(&Tok::LParen) {
                    self.pos += 1;
                    let args = self.items(Tok::RParen)?;
                    Ok(Node::Call { name, args })
                } else {
                    Ok(Node::Name(name))
                }
            }
            Some(Tok::LParen) => {
                if self.peek() == Some(&Tok::RParen) {
                    return Err(ParseError(ExprCode::SyntaxError));
                }
                let mut inner = self.expression()?;
                if self.peek() == Some(&Tok::Semi) {
                    return Err(self.stray_semicolon());
                }
                match self.next() {
                    Some(Tok::RParen) => {
                        if self.take_push_unit() {
                            if let Some(u) = self.default_unit {
                                inner.set_literal_units(u);
                            }
                        }
                        Ok(inner)
                    }
                    None => Err(ParseError(ExprCode::SyntaxBracket)),
                    Some(_) => Err(ParseError(ExprCode::SyntaxBracket)),
                }
            }
            Some(Tok::LBracket) => Ok(Node::List(self.items(Tok::RBracket)?)),
            Some(Tok::RParen) | Some(Tok::RBracket) | Some(Tok::Colon) => {
                Err(ParseError(ExprCode::SyntaxBracket))
            }
            Some(Tok::Semi) | Some(Tok::PushUnit) => Err(ParseError(ExprCode::SyntaxError)),
            Some(Tok::Op(_)) | Some(Tok::Question) | Some(Tok::Not) => {
                Err(ParseError(ExprCode::SyntaxExpression))
            }
        }
    }

    /// `;`-separated items up to `close`. A closing bracket where an item is expected (empty
    /// brackets, a trailing `;`) is a syntax error; a missing closing bracket is a bracket
    /// error.
    fn items(&mut self, close: Tok) -> Result<Vec<Node>, ParseError> {
        if self.peek() == Some(&close) {
            return Err(ParseError(ExprCode::SyntaxError));
        }
        let mut items = vec![self.expression()?];
        loop {
            match self.next() {
                Some(Tok::Semi) => {
                    if self.peek() == Some(&close) {
                        return Err(ParseError(ExprCode::SyntaxError));
                    }
                    items.push(self.expression()?);
                }
                Some(t) if t == close => return Ok(items),
                _ => return Err(ParseError(ExprCode::SyntaxBracket)),
            }
        }
    }
}

/// Parses an expression. `default_unit` goes to a unit-less numeric literal according to what
/// ends the literal (see `Scanner::takes_default_unit`); a parenthesised group followed by
/// whitespace and `+`/`-` has the unit pushed into all of its literals, replacing explicit
/// units. Explicit units are otherwise kept.
///
/// # Errors
/// The error code of the failed parse (syntax, string, bracket, list, expression or unit).
pub fn parse(source: &str, default_unit: Option<Unit>) -> Result<Node, ParseError> {
    let scanner = Scanner {
        chars: source.chars().collect(),
        pos: 0,
        default_unit,
        in_exponent: None,
    };
    let (toks, spaced_semis) = scanner.scan()?;
    if toks.is_empty() {
        return Err(ParseError(ExprCode::SyntaxExpression));
    }
    let mut p = Parser {
        toks,
        pos: 0,
        default_unit,
        spaced_semis,
    };
    let node = p.expression()?;
    match p.peek() {
        None => Ok(node),
        Some(Tok::RParen) | Some(Tok::RBracket) | Some(Tok::Colon) => {
            Err(ParseError(ExprCode::SyntaxBracket))
        }
        Some(Tok::Semi) => Err(p.stray_semicolon()),
        Some(_) => Err(ParseError(ExprCode::SyntaxError)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(s: &str) -> String {
        parse(s, None).unwrap().to_expression()
    }

    fn code(s: &str) -> ExprCode {
        parse(s, None).unwrap_err().0
    }

    #[test]
    fn precedence_and_associativity() {
        assert_eq!(p("a*b/c"), "(a * (b / c))");
        assert_eq!(p("a+b-c"), "(a + (b - c))");
        assert_eq!(p("a/b*c"), "((a / b) * c)");
        assert_eq!(p("a-b+c"), "((a - b) + c)");
        assert_eq!(p("a^b^c"), "(a ^ (b ^ c))");
        assert_eq!(p("a+b+c"), "(a + (b + c))");
        assert_eq!(p("a*b*c"), "(a * (b * c))");
        assert_eq!(p("a-b-c"), "((a - b) - c)");
        assert_eq!(p("a/b/c"), "((a / b) / c)");
        assert_eq!(p("a-b/c-d"), "((a - (b / c)) - d)");
        assert_eq!(p("a<b||c&&d"), "((a < b) || (c && d))");
    }

    #[test]
    fn unary_binds_tighter_than_pow() {
        assert_eq!(p("-2^2"), "(-2 ^ 2)");
        assert_eq!(p("a*-b^c"), "(a * (-b ^ c))");
        assert_eq!(p("!a && b"), "(!a && b)");
    }

    #[test]
    fn exponent_rewrite() {
        assert_eq!(p("1.5e3"), "(1.5 * (10 ^ 3))");
        assert_eq!(p("2e-3"), "(2 * (10 ^ -3))");
        // `e` not followed by a digit, sign or bracket is a unit name (unknown here).
        assert_eq!(code("2ex"), ExprCode::UnitExists);
    }

    #[test]
    fn comma_is_a_decimal_separator() {
        assert_eq!(p("[1;2]"), "[1; 2]");
        assert_eq!(p("[1,2]"), "[1.2]");
        assert_eq!(p(",5"), "0.5");
        assert_eq!(p("min(1;2)"), "min(1; 2)");
        assert_eq!(code("."), ExprCode::SyntaxError);
        assert_eq!(code("1."), ExprCode::SyntaxError);
    }

    #[test]
    fn units() {
        assert_eq!(p("2mm"), "2mm");
        assert_eq!(p("2 mm"), "2mm");
        assert_eq!(p("3\""), "3in");
        assert_eq!(p("100mm/min"), "100mm/min");
        assert_eq!(p("2mm/2"), "(2mm / 2)");
        assert_eq!(code("2 bogus"), ExprCode::UnitExists);
        assert_eq!(code("50%"), ExprCode::SyntaxError);
        assert_eq!(
            parse("2", Some(Unit::In)).unwrap(),
            Node::Number {
                value: Number::Int(2),
                unit: Some(Unit::In)
            }
        );
    }

    fn units_of(s: &str, u: Unit) -> Vec<Option<Unit>> {
        fn walk(n: &Node, out: &mut Vec<Option<Unit>>) {
            match n {
                Node::Number { unit, .. } => out.push(*unit),
                Node::Call { args, .. } | Node::List(args) => {
                    args.iter().for_each(|a| walk(a, out))
                }
                Node::Binary { left, right, .. } => {
                    walk(left, out);
                    walk(right, out);
                }
                Node::Sign { operand, .. } | Node::Not(operand) => walk(operand, out),
                Node::IfThenElse {
                    cond,
                    then,
                    otherwise,
                } => {
                    walk(cond, out);
                    walk(then, out);
                    walk(otherwise, out);
                }
                Node::Str(_) | Node::Name(_) => {}
            }
        }
        let mut out = Vec::new();
        walk(&parse(s, Some(u)).unwrap(), &mut out);
        out
    }

    #[test]
    fn default_unit_placement() {
        let i = Some(Unit::In);
        assert_eq!(units_of("2*3", Unit::In), vec![i, i]);
        assert_eq!(units_of("2 * 3", Unit::In), vec![None, i]);
        assert_eq!(units_of("2.0*3", Unit::In), vec![None, i]);
        assert_eq!(units_of("2.5+1", Unit::In), vec![i, i]);
        assert_eq!(units_of("2 + 1", Unit::In), vec![i, i]);
        assert_eq!(units_of("min(1;2)", Unit::In), vec![None, i]);
        assert_eq!(units_of("2<3", Unit::In), vec![i, i]);
        assert_eq!(units_of("2.5<3", Unit::In), vec![None, i]);
        assert_eq!(units_of("c ? 1 : 2", Unit::In), vec![i, i]);
        assert_eq!(units_of("c?1:2", Unit::In), vec![i, i]);
        assert_eq!(units_of("1 ? 2 : 3", Unit::In), vec![None, i, i]);
        assert_eq!(units_of("(2 )", Unit::In), vec![i]);
        assert_eq!(units_of("2 ", Unit::In), vec![i]);
        assert_eq!(units_of("1*2 + 3", Unit::In), vec![i, i, i]);
        assert_eq!(units_of("1 * 2 + 3", Unit::In), vec![None, i, i]);
        assert_eq!(
            parse("1?2:3", Some(Unit::In)).unwrap_err().0,
            ExprCode::SyntaxError
        );
        assert_eq!(parse("2.5?a:b", None).unwrap_err().0, ExprCode::SyntaxError);
        assert_eq!(units_of("2mm*3", Unit::In), vec![Some(Unit::Mm), i]);
        // A group followed by whitespace and a sign takes the unit in every literal.
        assert_eq!(units_of("(2mm) + 1", Unit::In), vec![i, i]);
        assert_eq!(units_of("(2mm)+1", Unit::In), vec![Some(Unit::Mm), i]);
        // The unit decided at the end of an exponent goes to the mantissa.
        assert_eq!(units_of("1.5e3", Unit::In), vec![i, None, None]);
        assert_eq!(units_of("1.5e3*2", Unit::In), vec![i, None, None, i]);
        assert_eq!(units_of("2", Unit::In), vec![i]);
        assert_eq!(parse("2 * 3", None).unwrap().to_expression(), "(2 * 3)");
    }

    #[test]
    fn strings_and_escapes() {
        assert_eq!(parse(r"'a\'b\n'", None).unwrap(), Node::Str("a'b\n".into()));
        assert_eq!(code("'abc"), ExprCode::SyntaxString);
        assert_eq!(code(r"'\q'"), ExprCode::SyntaxString);
        assert_eq!(code("\"x\""), ExprCode::SyntaxError);
    }

    #[test]
    fn syntax_errors() {
        assert_eq!(code(""), ExprCode::SyntaxExpression);
        assert_eq!(code("1 +"), ExprCode::SyntaxExpression);
        assert_eq!(code("()"), ExprCode::SyntaxError);
        assert_eq!(code("[]"), ExprCode::SyntaxError);
        assert_eq!(code("[1;]"), ExprCode::SyntaxError);
        assert_eq!(code("[;1]"), ExprCode::SyntaxError);
        assert_eq!(code("[1;;2]"), ExprCode::SyntaxError);
        assert_eq!(code("[1;2"), ExprCode::SyntaxBracket);
        assert_eq!(code("[1;2)"), ExprCode::SyntaxBracket);
        assert_eq!(code("1 ;2"), ExprCode::SyntaxError);
        assert_eq!(code("(1 ;2)"), ExprCode::SyntaxError);
        assert_eq!(code("(1;2)"), ExprCode::SyntaxList);
        assert_eq!(p("[[1;2];3]"), "[[1; 2]; 3]");
        assert_eq!(p("[5]"), "[5]");
        assert_eq!(code("(1"), ExprCode::SyntaxBracket);
        assert_eq!(code("1)"), ExprCode::SyntaxBracket);
        assert_eq!(code("a ? b"), ExprCode::SyntaxBracket);
        assert_eq!(code("a = b"), ExprCode::SyntaxError);
        assert_eq!(code("a & b"), ExprCode::SyntaxError);
        assert_eq!(code("a | b"), ExprCode::SyntaxError);
        assert_eq!(code("1;2"), ExprCode::SyntaxList);
        assert_eq!(code("a;2"), ExprCode::SyntaxError);
    }

    #[test]
    fn names_and_calls() {
        assert_eq!(p("stock.xLow + 1"), "(stock.xLow + 1)");
        assert_eq!(p("Math.sin(x)"), "Math.sin(x)");
        assert_eq!(p("c ? a : b"), "(c) ? (a) : (b)");
        let mut names = Vec::new();
        parse("a + f(b; c.d)", None).unwrap().names(&mut names);
        assert_eq!(names, vec!["a", "b", "c.d"]);
    }

    #[test]
    fn integer_literal_wraps() {
        assert_eq!(
            parse("4294967297", None).unwrap(),
            Node::Number {
                value: Number::Int(1),
                unit: None
            }
        );
    }
}
