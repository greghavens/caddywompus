//! The record form shared by the text (SAT) and binary (SAB) encodings.
//!
//! Writing builds [`Record`]s of typed [`Field`]s, which each encoding prints its own way
//! (a logical is a word in text and a tag in binary, a position is three numbers in text
//! and one token in binary). Reading turns either encoding into [`Tok`] lists; a
//! [`Cursor`] then reads typed values from them, accepting the text spelling and the
//! binary token alike.

use crate::error::{Result, TranslatorError};

/// One field of a record being written.
#[derive(Clone, Debug, PartialEq)]
pub enum Field {
    /// A pointer: a record index, or -1 for none.
    Ptr(i64),
    /// An integer.
    Int(i64),
    /// A real number.
    Real(f64),
    /// A string.
    Str(String),
    /// A logical with its words for false and for true.
    Bool(bool, &'static str, &'static str),
    /// An enumeration value with its text word.
    Enum(i64, &'static str),
    /// A position (three reals).
    Pos([f64; 3]),
    /// A vector (three reals).
    Dir([f64; 3]),
    /// A bare identifier inside a record (a subtype class or a nested item name).
    Word(&'static str),
    /// Opens a subtype block.
    Open,
    /// Closes a subtype block.
    Close,
    /// A line break inside subtype data (text only: a newline and a tab).
    Newline,
}

/// One record being written: its type name (parts joined by `-`, as text spells it) and
/// its fields, starting with the attribute pointer.
#[derive(Clone, Debug, PartialEq)]
pub struct Record {
    /// The type name, for example `plane-surface`.
    pub name: String,
    /// The fields.
    pub fields: Vec<Field>,
}

/// The file header.
#[derive(Clone, Debug, PartialEq)]
pub struct Header {
    /// The save version divided by 100 (700, 21800, … 23200).
    pub version: i64,
    /// The record count field.
    pub records: i64,
    /// The entity count field.
    pub entities: i64,
    /// The flags field (history bit and format revision).
    pub flags: i64,
    /// The product id.
    pub product: String,
    /// The kernel version string.
    pub kernel: String,
    /// The save date, or empty.
    pub date: String,
    /// Millimetres per model unit.
    pub units: f64,
    /// Distance resolution.
    pub resabs: f64,
    /// Normal resolution.
    pub resnor: f64,
}

/// One token of a record being read.
#[derive(Clone, Debug, PartialEq)]
pub enum Tok {
    /// A text word not yet interpreted (a number, a logical or enumeration word, a name).
    Word(String),
    /// A pointer.
    Ptr(i64),
    /// A binary integer.
    Int(i64),
    /// A binary real.
    Real(f64),
    /// A string.
    Str(String),
    /// A binary logical.
    Bool(bool),
    /// A binary enumeration value.
    Enum(i64),
    /// A binary position.
    Pos([f64; 3]),
    /// A binary vector.
    Dir([f64; 3]),
    /// A binary identifier.
    Ident(String),
    /// Opens a subtype block.
    Open,
    /// Closes a subtype block.
    Close,
}

/// One record being read: its type name (parts joined by `-`) and its tokens.
#[derive(Clone, Debug, PartialEq)]
pub struct RawRecord {
    /// The type name.
    pub name: String,
    /// The tokens after the name.
    pub toks: Vec<Tok>,
}

/// A decoded file: the header and the records outside any history section.
#[derive(Clone, Debug, PartialEq)]
pub struct Decoded {
    /// The header.
    pub header: Header,
    /// The records, by index.
    pub records: Vec<RawRecord>,
}

pub(crate) fn bad(msg: impl Into<String>) -> TranslatorError {
    TranslatorError::parse(format!("ACIS: {}", msg.into()))
}

/// Reads typed values from a record's tokens.
#[derive(Clone, Debug)]
pub struct Cursor<'a> {
    toks: &'a [Tok],
    pos: usize,
    what: &'a str,
}

impl<'a> Cursor<'a> {
    /// A cursor over `toks`; `what` names the record in messages.
    #[must_use]
    pub fn new(toks: &'a [Tok], what: &'a str) -> Self {
        Self { toks, pos: 0, what }
    }

    /// The tokens not yet read.
    #[must_use]
    pub fn rest(&self) -> &'a [Tok] {
        &self.toks[self.pos.min(self.toks.len())..]
    }

    /// The next token, not consumed.
    #[must_use]
    pub fn peek(&self) -> Option<&'a Tok> {
        self.toks.get(self.pos)
    }

    /// Whether every token has been read.
    #[must_use]
    pub fn at_end(&self) -> bool {
        self.pos >= self.toks.len()
    }

    fn err(&self, expected: &str) -> TranslatorError {
        bad(format!(
            "{}: expected {expected}, found {:?}",
            self.what,
            self.peek()
        ))
    }

    fn next(&mut self) -> Option<&'a Tok> {
        let t = self.toks.get(self.pos);
        self.pos += 1;
        t
    }

    /// A pointer.
    ///
    /// # Errors
    /// Any other token.
    pub fn ptr(&mut self) -> Result<i64> {
        let v = match self.peek() {
            Some(Tok::Ptr(p)) => *p,
            Some(Tok::Word(w)) => w
                .strip_prefix('$')
                .and_then(|n| n.parse().ok())
                .ok_or_else(|| self.err("a pointer"))?,
            _ => return Err(self.err("a pointer")),
        };
        self.pos += 1;
        Ok(v)
    }

    /// An integer.
    ///
    /// # Errors
    /// Any other token.
    pub fn int(&mut self) -> Result<i64> {
        let v = match self.peek() {
            Some(Tok::Int(v) | Tok::Enum(v)) => *v,
            Some(Tok::Word(w)) => w.parse().map_err(|_| self.err("an integer"))?,
            _ => return Err(self.err("an integer")),
        };
        self.pos += 1;
        Ok(v)
    }

    /// Whether the next token is a plain integer (not a pointer).
    #[must_use]
    pub fn is_int(&self) -> bool {
        match self.peek() {
            Some(Tok::Int(_)) => true,
            Some(Tok::Word(w)) => w.parse::<i64>().is_ok(),
            _ => false,
        }
    }

    /// A real.
    ///
    /// # Errors
    /// Any other token.
    pub fn real(&mut self) -> Result<f64> {
        let v = match self.peek() {
            Some(Tok::Real(v)) => *v,
            #[allow(clippy::cast_precision_loss)]
            Some(Tok::Int(v)) => *v as f64,
            Some(Tok::Word(w)) => parse_real(w).ok_or_else(|| self.err("a number"))?,
            _ => return Err(self.err("a number")),
        };
        self.pos += 1;
        Ok(v)
    }

    /// A position or vector: one binary token or three numbers.
    ///
    /// # Errors
    /// Anything else.
    pub fn vec3(&mut self) -> Result<[f64; 3]> {
        if let Some(Tok::Pos(v) | Tok::Dir(v)) = self.peek() {
            self.pos += 1;
            return Ok(*v);
        }
        Ok([self.real()?, self.real()?, self.real()?])
    }

    /// A logical spelled `f` (false) or `t` (true) in text.
    ///
    /// # Errors
    /// Any other token.
    pub fn logical(&mut self, f: &str, t: &str) -> Result<bool> {
        let v = match self.peek() {
            Some(Tok::Bool(b)) => *b,
            Some(Tok::Word(w)) if w == f => false,
            Some(Tok::Word(w)) if w == t => true,
            _ => return Err(self.err(&format!("'{f}' or '{t}'"))),
        };
        self.pos += 1;
        Ok(v)
    }

    /// An enumeration: its binary value, or the index of its text word in `words`.
    ///
    /// # Errors
    /// Any other token or word.
    pub fn enumeration(&mut self, words: &[(&str, i64)]) -> Result<i64> {
        let v = match self.peek() {
            Some(Tok::Enum(v) | Tok::Int(v)) => *v,
            Some(Tok::Word(w)) => words
                .iter()
                .find(|(s, _)| s == w)
                .map(|(_, v)| *v)
                .ok_or_else(|| self.err("an enumeration word"))?,
            _ => return Err(self.err("an enumeration")),
        };
        self.pos += 1;
        Ok(v)
    }

    /// A string.
    ///
    /// # Errors
    /// Any other token.
    pub fn string(&mut self) -> Result<String> {
        match self.peek() {
            Some(Tok::Str(s)) => {
                self.pos += 1;
                Ok(s.clone())
            }
            // Before counted strings: a plain length, then the text as words.
            Some(Tok::Word(w)) if w.parse::<usize>().is_ok() => {
                let n: usize = w.parse().unwrap_or(0);
                self.pos += 1;
                let mut s = String::new();
                while s.len() < n {
                    match self.next() {
                        Some(Tok::Word(w)) => {
                            if !s.is_empty() {
                                s.push(' ');
                            }
                            s.push_str(w);
                        }
                        _ => return Err(bad(format!("{}: string cut short", self.what))),
                    }
                }
                Ok(s)
            }
            _ => Err(self.err("a string")),
        }
    }

    /// An identifier (a name inside a record).
    ///
    /// # Errors
    /// Any other token.
    pub fn ident(&mut self) -> Result<&'a str> {
        match self.peek() {
            Some(Tok::Ident(s) | Tok::Word(s)) => {
                self.pos += 1;
                Ok(s)
            }
            _ => Err(self.err("a name")),
        }
    }

    /// The opening of a subtype block.
    ///
    /// # Errors
    /// Any other token.
    pub fn open(&mut self) -> Result<()> {
        match self.peek() {
            Some(Tok::Open) => {
                self.pos += 1;
                Ok(())
            }
            _ => Err(self.err("'{'")),
        }
    }

    /// Skips tokens up to and including the close of the block the cursor is in
    /// (nested blocks are skipped whole).
    ///
    /// # Errors
    /// A block that never closes.
    pub fn close_block(&mut self) -> Result<()> {
        let mut depth = 0usize;
        while let Some(t) = self.next() {
            match t {
                Tok::Open => depth += 1,
                Tok::Close if depth == 0 => return Ok(()),
                Tok::Close => depth -= 1,
                _ => {}
            }
        }
        Err(bad(format!("{}: unclosed subtype block", self.what)))
    }

    /// Skips one token.
    pub fn skip(&mut self) {
        self.pos += 1;
    }
}

/// A real as text spells it (C `strtod` forms, `inf`/`nan` included).
#[must_use]
pub fn parse_real(w: &str) -> Option<f64> {
    w.parse()
        .ok()
        .or_else(|| match w.to_ascii_lowercase().as_str() {
            "inf" | "+inf" | "infinity" => Some(f64::INFINITY),
            "-inf" | "-infinity" => Some(f64::NEG_INFINITY),
            _ => None,
        })
}
