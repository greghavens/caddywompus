//! Reading law expression text.
//!
//! The text is first normalised: whitespace is removed, letters are made upper case, and a `*`
//! is put between a digit and a letter that follows it (`2X` reads as `2*X`), except before
//! `O`, `AND`, `OR`, or an exponent (`2E+3`); a `*` written between a digit and an exponent
//! (`2*E-3`) is dropped.
//!
//! The parser then splits the text at its loosest operator: the one at the shallowest bracket
//! depth with the lowest precedence, the rightmost of equals after an operand (left
//! associative) and the leftmost otherwise. Each side is read again; a text with no operator
//! is a single operand. Operands are numbers, inputs (`X`, `Y`, `Z`, `T`, `U`, `V`, or a letter
//! and a number such as `A3`), `LAW` with a number (the law of that data item), and classes
//! with their arguments.
//!
//! Text the parser cannot read gives no law. Some malformed text is a problem
//! ([`Problems::problem`]); some only gives no law. The parser follows the kernel's, including
//! where it reads past what a careful parser would: the text after an argument's closing
//! bracket, or a missing bracket, is often just ignored.

use crate::data::{DataKind, LawData};
use crate::law::{Kind, Law};
use crate::make;
use crate::problem::{LawError, Problems, Result, safe_int};
use crate::registry::{CLASSES, Category, Class, DATA_SYMBOLS};

/// Reads `text` (its part before any zero byte) as a law over `data`.
///
/// `Ok(None)` is text that gives no law.
pub fn str_to_law(
    text: &[u8],
    data: &[Option<LawData>],
    problems: &mut dyn Problems,
) -> Result<Option<Law>> {
    let text = text.split(|&b| b == 0).next().unwrap_or_default();
    let buf = normalise(text, problems)?;
    let mut p = Parser {
        buf: &buf,
        data,
        problems,
        number: 0.0,
    };
    let len = buf.len() as i32;
    p.parse(Sub {
        start: Some(0),
        len,
    })
}

/// A piece of the normalised text: where it starts (`None`: the kernel's null pointer) and
/// how long it is.
#[derive(Debug, Clone, Copy)]
struct Sub {
    start: Option<usize>,
    len: i32,
}

const NULL_SUB: Sub = Sub {
    start: None,
    len: 0,
};

fn is_space(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r')
}

fn normalise(text: &[u8], problems: &mut dyn Problems) -> Result<Vec<u8>> {
    if text.iter().any(|&c| c >= 0x80) {
        problems.problem()?;
    }
    let s: Vec<u8> = text
        .iter()
        .filter(|&&c| !is_space(c))
        .map(u8::to_ascii_uppercase)
        .collect();
    if s.is_empty() {
        return Ok(s);
    }
    let at = |i: usize| s.get(i).copied().unwrap_or(0);
    let mut out: Vec<u8> = vec![s[0]];
    for i in 1..s.len() {
        let (prev, c) = (s[i - 1], s[i]);
        if prev.is_ascii_digit() && c == b'E' && matches!(at(i + 1), b'+' | b'-') {
            out.push(c);
        } else if prev.is_ascii_digit()
            && c == b'*'
            && at(i + 1) == b'E'
            && matches!(at(i + 2), b'+' | b'-')
            && at(i + 3).is_ascii_digit()
        {
            // The `*` is dropped.
        } else {
            if prev.is_ascii_digit()
                && c.is_ascii_uppercase()
                && c != b'O'
                && !s[i..].starts_with(b"AND")
                && !s[i..].starts_with(b"OR")
            {
                out.push(b'*');
            }
            out.push(c);
        }
    }
    Ok(out)
}

/// What a token is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Tok {
    None,
    Open,
    Close,
    /// An input coordinate.
    Input,
    /// `LAW` with a number.
    DataLaw,
    Number,
    Class(Class),
    Comma,
    /// A data symbol with a number.
    DataRef,
}

struct Token {
    len: i32,
    tok: Tok,
    /// The input index, or the zero-based data position.
    index: i32,
    letter: u8,
}

struct Parser<'a, 'p> {
    buf: &'a [u8],
    data: &'a [Option<LawData>],
    problems: &'p mut dyn Problems,
    /// The number the last number scan read (the kernel keeps it across scans of one level).
    number: f64,
}

impl Parser<'_, '_> {
    fn ch(&self, s: Sub, i: i32) -> u8 {
        match s.start {
            Some(st) => self.buf.get(st + i as usize).copied().unwrap_or(0),
            None => 0,
        }
    }

    /// The piece of `s` from `from` on, as the kernel's checked sub-string.
    fn tail(&mut self, s: Sub, from: i32) -> Result<Sub> {
        if from < 0 || s.len < from {
            self.problems.problem()?;
            Ok(NULL_SUB)
        } else {
            Ok(Sub {
                start: s.start.map(|st| st + from as usize),
                len: s.len - from,
            })
        }
    }

    /// The piece of `s` from `from` of length `len`.
    fn piece(&mut self, s: Sub, from: i32, len: i32) -> Result<Sub> {
        if from < 0 || len < 0 {
            self.problems.problem()?;
            Ok(NULL_SUB)
        } else {
            Ok(Sub {
                start: s.start.map(|st| st + from as usize),
                len,
            })
        }
    }

    /// The first character, as the kernel reads it: a problem when the piece is empty.
    fn first(&mut self, s: Sub) -> Result<u8> {
        if s.len < 1 {
            self.problems.problem()?;
            Ok(0)
        } else {
            Ok(self.ch(s, 0))
        }
    }

    fn safe_int(&mut self, x: f64) -> Result<i32> {
        safe_int(self.problems, x)
    }

    /// Scans a number at the start of `s`. Returns whether there is one and how many
    /// characters it spans; the value goes to `self.number`.
    fn scan_number(&mut self, s: Sub) -> Result<(bool, i32)> {
        if s.len == 0 {
            return Ok((false, 0));
        }
        let c0 = self.first(s)?;
        if c0 == b'e' || c0 == b'E' {
            return Ok((false, 0));
        }
        let mut c = c0;
        let mut n = 0i32;
        if 0 < s.len {
            let mut idx = 0i32;
            loop {
                if !(c == 0 || b".0123456789eE".contains(&c)) {
                    break;
                }
                let step = if c == b'e' || c == b'E' { 2 } else { 1 };
                idx += step;
                n += step;
                if s.len <= n {
                    break;
                }
                c = self.ch(s, idx);
                if n >= s.len {
                    break;
                }
            }
            if 0 < n {
                if 0x20 < n {
                    self.problems.problem()?;
                }
                let copied = s.len.min(32);
                if 0x20 < n {
                    return Err(LawError::Crash("a number longer than 32 characters"));
                }
                let take = n.min(copied) as usize;
                let st = s.start.unwrap_or(0);
                let text: Vec<u8> = (0..take)
                    .map(|i| self.buf.get(st + i).copied().unwrap_or(0))
                    .collect();
                if let Some(v) = scan_double(&text) {
                    self.number = v;
                }
                return Ok((true, n));
            }
        }
        Ok((false, n))
    }

    /// Reads the token at the start of `s`. `index` is what the index is when the token sets
    /// none (the kernel leaves its variable as it was).
    fn tokenize(&mut self, s: Sub, operand: bool, index: i32) -> Result<Token> {
        let mut t = Token {
            len: 0,
            tok: Tok::None,
            index,
            letter: 0,
        };
        for (c, tok) in [(b',', Tok::Comma), (b'(', Tok::Open), (b')', Tok::Close)] {
            if s.len < 1 {
                self.problems.problem()?;
            } else if self.ch(s, 0) == c {
                t.tok = tok;
                t.len = 1;
            }
        }
        // X, U, T.
        let xut = if s.len < 1 {
            self.problems.problem()?;
            self.problems.problem()?;
            self.problems.problem()?;
            false
        } else {
            matches!(self.ch(s, 0), b'X' | b'U' | b'T')
        };
        if xut {
            self.input(s, &mut t, 0)?;
        }
        // Y, V.
        let yv = if s.len < 1 {
            self.problems.problem()?;
            self.problems.problem()?;
            false
        } else {
            matches!(self.ch(s, 0), b'Y' | b'V')
        };
        if yv {
            self.input(s, &mut t, 1)?;
        }
        if s.len < 1 {
            self.problems.problem()?;
        } else if self.ch(s, 0) == b'Z' {
            self.input(s, &mut t, 2)?;
        }
        // A letter with a number.
        let c = self.first(s)?;
        if c.is_ascii_uppercase() {
            let rest = if s.len < 1 {
                self.problems.problem()?;
                NULL_SUB
            } else {
                Sub {
                    start: s.start.map(|st| st + 1),
                    len: s.len - 1,
                }
            };
            let (ok, n) = self.scan_number(rest)?;
            if ok {
                t.index = self.safe_int(self.number)?.wrapping_sub(1);
                t.len = n + 1;
                t.tok = Tok::Input;
                t.letter = self.first(s)?;
            }
        }
        // A number.
        let (ok, n) = self.scan_number(s)?;
        if ok {
            t.tok = Tok::Number;
            t.len = n;
        }
        // LAW with a number.
        let mut law_checked = false;
        if 0 < s.len {
            if self.ch(s, 0) != b'L' {
                law_checked = true;
            } else if 1 < s.len {
                if self.ch(s, 1) != b'A' {
                    law_checked = true;
                } else if 2 < s.len {
                    law_checked = true;
                    if self.ch(s, 2) == b'W' {
                        let rest = Sub {
                            start: s.start.map(|st| st + 3),
                            len: s.len - 3,
                        };
                        let (ok, n) = self.scan_number(rest)?;
                        if ok {
                            t.len = n + 3;
                            t.index = self.safe_int(self.number)?.wrapping_sub(1);
                        } else {
                            t.len = 3;
                            t.index = 0;
                        }
                        t.tok = Tok::DataLaw;
                    }
                }
            }
        }
        if !law_checked {
            self.problems.problem()?;
        }
        // Data symbols with a number.
        for sym in DATA_SYMBOLS {
            let slen = sym.len() as i32;
            if slen <= s.len && self.starts_with(s, sym.as_bytes()) && t.len < slen {
                let rest = self.tail(s, slen)?;
                let (ok, _) = self.scan_number(rest)?;
                if ok {
                    t.index = self.safe_int(self.number)?.wrapping_sub(1);
                    t.tok = Tok::DataRef;
                    t.len = slen;
                }
            }
        }
        // Classes.
        for info in CLASSES {
            let slen = info.symbol.len() as i32;
            if slen <= s.len && self.starts_with(s, info.symbol.as_bytes()) {
                let fits = if operand {
                    info.category != Category::Binary
                } else {
                    info.category == Category::Binary
                };
                if fits && t.len < slen {
                    t.tok = Tok::Class(info.class);
                    t.len = slen;
                }
            }
        }
        Ok(t)
    }

    fn input(&mut self, s: Sub, t: &mut Token, index: i32) -> Result<()> {
        t.index = index;
        t.len = 1;
        t.tok = Tok::Input;
        t.letter = self.first(s)?;
        Ok(())
    }

    fn starts_with(&self, s: Sub, sym: &[u8]) -> bool {
        sym.iter()
            .enumerate()
            .all(|(i, &b)| self.ch(s, i as i32) == b)
    }

    /// Whether the text from `s` to the end of the whole text is `NULL`.
    fn is_null_text(&self, s: Sub) -> Result<bool> {
        match s.start {
            None => Err(LawError::Crash(
                "the parser reads text it has no pointer to",
            )),
            Some(st) => Ok(self.buf.get(st..) == Some(b"NULL")),
        }
    }

    /// Reads `s` as a law. Each reading keeps its own last-read number, as each call of the
    /// kernel's parser has its own (not set before the first number: taken as zero).
    fn parse(&mut self, s: Sub) -> Result<Option<Law>> {
        let outer = self.number;
        self.number = 0.0;
        let r = self.parse_frame(s);
        self.number = outer;
        r
    }

    fn parse_frame(&mut self, s: Sub) -> Result<Option<Law>> {
        if self.is_null_text(s)? {
            return Ok(None);
        }
        if s.len == 0 {
            return Ok(Some(Law::constant(0.0)));
        }
        let mut operand = true;
        let mut depth = 0i32;
        let (mut best_depth, mut best_prec) = (i32::MAX, i32::MAX);
        let (mut best, mut best_operand) = (0i32, false);
        let mut pos = 0i32;
        while pos < s.len {
            let piece = Sub {
                start: s.start.map(|st| st + pos as usize),
                len: s.len - pos,
            };
            let t = self.tokenize(piece, operand, 0)?;
            if t.len == 0 {
                return Ok(None);
            }
            let prec = match t.tok {
                Tok::Class(c) => Some(c.precedence()),
                Tok::Open | Tok::Close => None,
                _ => Some(9),
            };
            if let Some(prec) = prec {
                let take = depth < best_depth
                    || (depth == best_depth
                        && if operand {
                            prec < best_prec
                        } else {
                            prec <= best_prec
                        });
                if take {
                    best = pos;
                    best_prec = prec;
                    best_depth = depth;
                    best_operand = operand;
                }
            }
            match t.tok {
                Tok::Open => {
                    operand = true;
                    depth += 1;
                }
                Tok::Close => {
                    operand = false;
                    depth -= 1;
                }
                Tok::Class(c) => {
                    operand = c.category() == Category::Binary || c == Class::Negate;
                }
                Tok::Comma => operand = true,
                _ => operand = false,
            }
            pos += t.len;
        }
        let at = if best <= s.len {
            Sub {
                start: s.start.map(|st| st + best as usize),
                len: s.len - best,
            }
        } else {
            self.problems.problem()?;
            NULL_SUB
        };
        let t = self.tokenize(at, best_operand, 0)?;
        match t.tok {
            Tok::Class(class) => self.class(s, best, t.len, class),
            Tok::Input => {
                if t.index < 0 {
                    self.problems.problem()?;
                }
                Ok(Some(Law::identity(t.index, t.letter)))
            }
            Tok::DataLaw => {
                if (self.data.len() as i32) < t.index.wrapping_add(1) {
                    return Ok(None);
                }
                let item = usize::try_from(t.index)
                    .ok()
                    .and_then(|i| self.data.get(i))
                    .ok_or(LawError::Crash("a data position before the first"))?;
                match item {
                    None => Err(LawError::Crash("the law of a missing data item")),
                    Some(d) if d.kind() == DataKind::Law => Ok(d.held_law().cloned()),
                    Some(_) => Ok(Some(Law::new(Kind::Foreign))),
                }
            }
            Tok::Number => Ok(Some(Law::constant(self.number))),
            _ => Ok(None),
        }
    }

    /// A class at `pos` of `s`, with a symbol `sym_len` long.
    fn class(&mut self, s: Sub, pos: i32, sym_len: i32, class: Class) -> Result<Option<Law>> {
        match class.category() {
            Category::Binary => {
                let mut left_depth = 0;
                for i in 0..pos {
                    match self.ch(s, i) {
                        b'(' => left_depth += 1,
                        b')' => left_depth -= 1,
                        _ => {}
                    }
                }
                let mut right_depth = 0;
                for j in pos + 1..s.len {
                    match self.ch(s, j) {
                        b'(' => right_depth += 1,
                        b')' => right_depth -= 1,
                        _ => {}
                    }
                }
                let u = i32::from(left_depth != 0);
                let left_len = (pos - u).min(s.len - u);
                let left = self.piece(s, u, left_len)?;
                let right_start = pos + sym_len;
                let u6 = i32::from(right_depth != 0);
                let right_len = s.len - right_start.max(u6);
                let right = if right_start < 0 || right_len < 0 {
                    self.problems.problem()?;
                    NULL_SUB
                } else {
                    Sub {
                        start: s.start.map(|st| st + right_start as usize),
                        len: right_len,
                    }
                };
                let a = self.parse(left)?;
                let b = self.parse(right)?;
                make::binary(self.problems, class, a, b)
            }
            Category::Unary => {
                let after = pos + sym_len;
                let c = if after < s.len && after >= 0 {
                    self.ch(s, after)
                } else {
                    self.problems.problem()?;
                    0
                };
                let start = if c == b'(' { after + 1 } else { after };
                let mut u = start;
                let mut d = 0;
                loop {
                    if s.len <= u {
                        break;
                    }
                    match self.ch(s, u) {
                        b'(' => d += 1,
                        b')' => d -= 1,
                        _ => {}
                    }
                    u += 1;
                    if d < 0 {
                        break;
                    }
                }
                let end = if d >= 0 { u } else { u - 1 };
                let len = (end - start).min(s.len - start);
                let arg = self.piece(s, start, len)?;
                let a = self.parse(arg)?;
                make::unary(self.problems, class, a)
            }
            Category::Multiple => {
                let pieces = self.arguments(s, pos, sym_len)?;
                let mut laws = Vec::with_capacity(pieces.len());
                for p in pieces {
                    laws.push(self.parse(p)?);
                }
                make::multiple(self.problems, class, laws)
            }
            Category::UnaryData => {
                let from = pos + 1 + sym_len;
                let arg = self.tail(s, from)?;
                let outer = self.number;
                self.number = 0.0;
                let t = self.tokenize(arg, false, -1);
                self.number = outer;
                let t = t?;
                let idx = t.index;
                let n = self.data.len() as i32;
                let present = (0..n).contains(&idx) && self.data[idx as usize].is_some();
                if !present {
                    self.problems.problem()?;
                }
                // The kernel builds the class it found last in the argument, which is only
                // this class when the argument read as no binary operator.
                if matches!(t.tok, Tok::Class(c) if c.category() == Category::Binary) {
                    return Ok(None);
                }
                if !(0..n).contains(&idx) {
                    return Ok(None);
                }
                make::unary_data(self.problems, class, self.data[idx as usize].clone())
            }
            Category::MultipleData => {
                let pieces = self.arguments(s, pos, sym_len)?;
                let mut items = Vec::with_capacity(pieces.len());
                let outer = self.number;
                self.number = 0.0;
                for p in pieces {
                    let t = self.tokenize(p, false, 0)?;
                    if t.tok == Tok::DataRef {
                        let idx = t.index;
                        let n = self.data.len() as i32;
                        let item = if (0..n).contains(&idx) {
                            self.data[idx as usize].clone()
                        } else {
                            None
                        };
                        match item {
                            Some(d) => items.push(d),
                            None => {
                                self.problems.problem()?;
                                return Err(LawError::Crash("a data reference out of range"));
                            }
                        }
                    } else {
                        let law = self.parse(p)?;
                        if law.is_none() {
                            self.problems.problem()?;
                        }
                        items.push(LawData::law(law));
                    }
                }
                self.number = outer;
                make::multiple_data(self.problems, class, items)
            }
            Category::Constant => Ok(Some(make::constant_class(class))),
        }
    }

    /// The comma-separated arguments in the brackets after the symbol at `pos`.
    fn arguments(&mut self, s: Sub, pos: i32, sym_len: i32) -> Result<Vec<Sub>> {
        let start = sym_len + 1 + pos;
        let mut depth = 1;
        let mut u = start;
        loop {
            if s.len <= u {
                break;
            }
            match self.ch(s, u) {
                b'(' => depth += 1,
                b')' => depth -= 1,
                _ => {}
            }
            u += 1;
            if depth == 0 {
                break;
            }
        }
        let inner_len = (u - pos - sym_len - 2).min(s.len - start);
        let inner = if start < 0 || inner_len < 0 {
            self.problems.problem()?;
            NULL_SUB
        } else {
            Sub {
                start: s.start.map(|st| st + start as usize),
                len: inner_len,
            }
        };
        let mut pieces = Vec::new();
        let mut prev = 0;
        let mut d = 0;
        for k in 0..inner.len {
            match self.ch(inner, k) {
                b'(' => d += 1,
                b')' => d -= 1,
                b',' if d == 0 => {
                    pieces.push(Sub {
                        start: inner.start.map(|st| st + prev as usize),
                        len: k - prev,
                    });
                    prev = k + 1;
                }
                _ => {}
            }
        }
        if inner.len != 0 && (prev < 0 || inner.len < prev) {
            self.problems.problem()?;
            pieces.push(NULL_SUB);
        } else {
            pieces.push(Sub {
                start: inner.start.map(|st| st + prev as usize),
                len: inner.len - prev,
            });
        }
        Ok(pieces)
    }
}

/// Reads a double from the start of `text` as the runtime's `%lf` does: the longest prefix
/// that is a number (digits with an optional fraction and exponent). `None` when no prefix is.
fn scan_double(text: &[u8]) -> Option<f64> {
    let digits = |from: usize| {
        text[from..]
            .iter()
            .take_while(|c| c.is_ascii_digit())
            .count()
    };
    let mut i = digits(0);
    let mut mantissa = i;
    if text.get(i) == Some(&b'.') {
        let f = digits(i + 1);
        mantissa += f;
        i += 1 + f;
    }
    if mantissa == 0 {
        return None;
    }
    let mut end = i;
    if matches!(text.get(i), Some(b'e' | b'E')) {
        let mut j = i + 1;
        if matches!(text.get(j), Some(b'+' | b'-')) {
            j += 1;
        }
        let e = digits(j);
        if e > 0 {
            end = j + e;
        }
    }
    std::str::from_utf8(&text[..end]).ok()?.parse().ok()
}
