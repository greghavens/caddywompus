//! Unit-string parsing for the parameter unit system.
//!
//! A unit string is read with the expression tokenizer ([`crate::lex`]) and this grammar:
//!
//! ```text
//! units  := term (('*' | '/') term)*        each '/' divides by the next term only
//! term   := factor power? (factor power?)*  juxtaposed factors multiply
//! power  := '^' number                      a whole number above zero
//! factor := '(' units ')' | name
//! ```
//!
//! Parsing stops at the first token the grammar cannot take, and what was read so far is the
//! unit: `km/h` is `km` (there is no unit `h`), `m%` is `m`, `m^-1` is `m` (the power must be a
//! whole number above zero). It fails only when the first term cannot be read: `1/s`, `%` and
//! blank text are not unit strings. A name resolves through [`resolve_name`].

use crate::complex::{ComplexUnit, Spelling, UnitFactor};
use crate::error::UnitError;
use crate::lex::{LexOptions, Tok, Token, tokenize};
use crate::prefix::Prefix;
use crate::simple::SimpleUnit;

/// The spellings of every simple unit, one table per kind, each sorted by bytes. The lookups
/// try the names, the abbreviations, the display symbols and the alternative names, in this
/// order; no two units share a spelling.
static SPELLING_TABLES: std::sync::LazyLock<[Vec<(&'static str, SimpleUnit)>; 4]> =
    std::sync::LazyLock::new(|| {
        let mut t: [Vec<(&'static str, SimpleUnit)>; 4] = Default::default();
        for u in SimpleUnit::ALL {
            let d = u.def();
            t[0].push((d.name, u));
            t[1].push((d.abbreviation, u));
            if let Some(s) = d.symbol {
                t[2].push((s, u));
            }
            if let Some(a) = d.alternative {
                t[3].push((a, u));
            }
        }
        for v in &mut t {
            v.sort_unstable_by(|a, b| a.0.cmp(b.0));
        }
        t
    });

const TABLE_SPELLINGS: [Spelling; 4] = [
    Spelling::Name,
    Spelling::Symbol,
    Spelling::Alternative,
    Spelling::Alternative,
];

/// A prefixed unit the session has resolved, with its spellings per table: the long prefix
/// and the name, the short prefix and the abbreviation, no display symbol (no unit with a
/// symbol takes prefixes) and, when the unit has an alternative name, the long prefix and it.
struct PrefixedUnit {
    unit: SimpleUnit,
    prefix: Prefix,
    spellings: [Option<String>; 4],
}

/// The prefixed units resolved so far in this process, in the order they were first
/// resolved. Their spellings join the lookup tables: once `fT` has been read, `fT` is found
/// directly and `FT` matches two units case-insensitively.
static PREFIXED_UNITS: std::sync::RwLock<Vec<PrefixedUnit>> = std::sync::RwLock::new(Vec::new());

fn prefixed_units() -> std::sync::RwLockReadGuard<'static, Vec<PrefixedUnit>> {
    PREFIXED_UNITS
        .read()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// The prefixed unit `prefix` + `unit`, recorded in the session's lookup tables the first time
/// it is resolved.
fn register_prefixed(unit: SimpleUnit, prefix: Prefix) {
    if prefixed_units()
        .iter()
        .any(|p| p.unit == unit && p.prefix == prefix)
    {
        return;
    }
    let mut all = PREFIXED_UNITS
        .write()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    if all.iter().any(|p| p.unit == unit && p.prefix == prefix) {
        return;
    }
    let d = unit.def();
    all.push(PrefixedUnit {
        unit,
        prefix,
        spellings: [
            Some(format!("{}{}", prefix.long(), d.name)),
            Some(format!("{}{}", prefix.short(), d.abbreviation)),
            None,
            d.alternative.map(|a| format!("{}{a}", prefix.long())),
        ],
    });
}

/// A unit found in the lookup tables: a simple unit, prefixed when the session resolved it so
/// before.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Found {
    unit: SimpleUnit,
    prefix: Option<Prefix>,
}

/// Exact lookup in one table: the simple units first, then the prefixed units in the order
/// they were resolved (a spelling already in a table keeps its first unit).
fn lookup_in(table: usize, s: &str) -> Option<Found> {
    let t = &SPELLING_TABLES[table];
    if let Ok(k) = t.binary_search_by(|e| e.0.cmp(s)) {
        return Some(Found {
            unit: t[k].1,
            prefix: None,
        });
    }
    prefixed_units()
        .iter()
        .find(|p| p.spellings[table].as_deref() == Some(s))
        .map(|p| Found {
            unit: p.unit,
            prefix: Some(p.prefix),
        })
}

fn lookup_found(s: &str) -> Option<(Found, Spelling)> {
    (0..4).find_map(|i| lookup_in(i, s).map(|f| (f, TABLE_SPELLINGS[i])))
}

/// Looks up an exact (case-sensitive) spelling of an unprefixed simple unit: its name, its
/// abbreviation, its display symbol (`°`, `$`, `"`, `µ`) or its alternative name.
#[must_use]
pub fn lookup_spelling(s: &str) -> Option<(SimpleUnit, Spelling)> {
    (0..4).find_map(|i| {
        let t = &SPELLING_TABLES[i];
        t.binary_search_by(|e| e.0.cmp(s))
            .ok()
            .map(|k| (t[k].1, TABLE_SPELLINGS[i]))
    })
}

/// The case-insensitive fallback: the one unit with a spelling equal to `s` when both are
/// upper-cased (ASCII letters only), provided the unit takes no magnitude prefix. The prefixed
/// units resolved so far count as units of their own. A spelling shared by two units, or a
/// unit that takes prefixes, gives nothing: `INCH` is the inch; `MM` is nothing; `FT` is the
/// foot until `fT` has been read, and nothing after.
fn case_insensitive(s: &str) -> Option<SimpleUnit> {
    let mut found: Option<Found> = None;
    let mut offer = |f: Found| -> bool {
        match found {
            None => {
                found = Some(f);
                true
            }
            Some(g) => g == f,
        }
    };
    let prefixed = prefixed_units();
    for (i, t) in SPELLING_TABLES.iter().enumerate() {
        for &(spelling, u) in t {
            if spelling.eq_ignore_ascii_case(s)
                && !offer(Found {
                    unit: u,
                    prefix: None,
                })
            {
                return None;
            }
        }
        for p in prefixed.iter() {
            if p.spellings[i]
                .as_deref()
                .is_some_and(|sp| sp.eq_ignore_ascii_case(s))
                && !offer(Found {
                    unit: p.unit,
                    prefix: Some(p.prefix),
                })
            {
                return None;
            }
        }
    }
    // A prefixed unit takes prefixes too, so only an unprefixed unit can be the answer.
    found
        .filter(|f| f.prefix.is_none() && !f.unit.def().supports_magnitude)
        .map(|f| f.unit)
}

/// Resolves one unit name to a factor with power 1.
///
/// The whole name is looked up first; then leading characters move one at a time into a
/// prospective prefix until the rest is a spelling. A prefix must be a short or long magnitude
/// prefix (`k`, `kilo`, `micro`) and the unit must take prefixes, so `kilom`, `kmeter` and
/// `kmps` are prefixed units while `um` and `krad` are not. When that fails the
/// case-insensitive fallback applies (`INCH`, `Grad` and `hR` resolve; `MM` does not).
///
/// Every prefixed unit resolved joins the lookup tables for the rest of the process, under its
/// long-prefixed name, its short-prefixed abbreviation and its long-prefixed alternative name:
/// it is then found as a whole spelling, a name whose rest is such a spelling resolves to
/// nothing (`kmm` once `mm` has been read), and it can make the case-insensitive fallback
/// ambiguous.
#[must_use]
pub fn resolve_name(s: &str) -> Option<UnitFactor> {
    let factor = |unit, prefix, spelling| UnitFactor {
        unit,
        prefix,
        power: 1,
        spelling,
    };
    let hit = s
        .char_indices()
        .find_map(|(i, _)| lookup_found(&s[i..]).map(|(f, sp)| (i, f, sp)));
    let fallback = || case_insensitive(s).map(|u| factor(u, None, Spelling::Symbol));
    match hit {
        None => fallback(),
        Some((0, f, sp)) => Some(factor(f.unit, f.prefix, sp)),
        Some((i, f, sp)) => {
            if !f.unit.def().supports_magnitude {
                return fallback();
            }
            // A unit that already carries a prefix takes no second one.
            if f.prefix.is_some() {
                return None;
            }
            match Prefix::from_text(&s[..i]) {
                Some(p) => {
                    register_prefixed(f.unit, p);
                    Some(factor(f.unit, Some(p), sp))
                }
                None => fallback(),
            }
        }
    }
}

/// Parses a unit string into a complex unit. Empty text is the unitless unit.
///
/// # Errors
/// [`UnitError::BadUnitString`] when the text does not start with a unit (blank text, `%`,
/// `1/s`), [`UnitError::TooComplex`] when the unit does not fit.
pub fn parse_unit(s: &str) -> Result<ComplexUnit, UnitError> {
    if s.is_empty() {
        return Ok(ComplexUnit::UNITLESS);
    }
    let mut p = UnitParser::new(s);
    let mut out = None;
    // As in the reference, the read position starts on the token after the first one.
    let mut cur = p.next(1).unwrap_or(1);
    p.units(1, &mut cur, &mut out)?;
    out.ok_or(UnitError::BadUnitString { position: 0 })
}

/// Token kinds as the unit grammar sees them. `Dead` is a token the grammar has marked as an
/// error: no rule takes it afterwards.
#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Dead,
    End,
    LParen,
    RParen,
    Star,
    Slash,
    Caret,
    Num(f64),
    Name,
    Other,
}

/// The unit grammar over the token list of a unit string or of an expression. Positions are
/// token indexes; `cur` is the last token read. Every rule returns how many tokens it read
/// (0 when it failed) and multiplies what it read into `out`.
#[derive(Debug)]
pub struct UnitParser<'a> {
    src: &'a str,
    toks: Vec<Token>,
    dead: Vec<bool>,
}

fn mul_into(out: &mut Option<ComplexUnit>, u: &ComplexUnit) -> Result<(), UnitError> {
    match out {
        None => *out = Some(u.clone()),
        Some(o) => o.multiply_by(u)?,
    }
    Ok(())
}

/// Multiplies `u` into `out` `n − 1` more times, as the power `^n` after a factor `u` already
/// multiplied in once. A one-factor `u` merges with the factor it just added each time, so its
/// power grows by `p·(n − 1)` at once ([`UnitError::TooComplex`] past the power range); a
/// longer `u` is multiplied in that many times.
fn repeat_into(out: &mut Option<ComplexUnit>, u: &ComplexUnit, n: f64) -> Result<(), UnitError> {
    if let [f] = u.factors() {
        let extra = i64::from(f.power) as f64 * (n - 1.0);
        if extra == 0.0 {
            return Ok(());
        }
        if extra.abs() > f64::from(crate::complex::MAX_POWER) {
            return Err(UnitError::TooComplex);
        }
        let mut g = *f;
        g.power = extra as i32;
        let mut step = ComplexUnit::UNITLESS;
        step.push(g)?;
        return mul_into(out, &step);
    }
    let mut k = 1.0;
    while k < n {
        mul_into(out, u)?;
        k += 1.0;
    }
    Ok(())
}

impl<'a> UnitParser<'a> {
    /// A parser over the tokens of `src`. Token 0 stands for the start of the text: the first
    /// token of `src` is token 1.
    #[must_use]
    pub fn new(src: &'a str) -> Self {
        let mut toks = vec![Token {
            tok: Tok::Unknown,
            start: 0,
            end: 0,
        }];
        toks.extend(tokenize(src, LexOptions::default()));
        let dead = vec![false; toks.len()];
        Self { src, toks, dead }
    }

    fn kind(&self, i: usize) -> Kind {
        if self.dead[i] {
            return Kind::Dead;
        }
        if i == 0 {
            return Kind::Other;
        }
        match &self.toks[i].tok {
            Tok::End => Kind::End,
            Tok::LParen => Kind::LParen,
            Tok::RParen => Kind::RParen,
            Tok::Star => Kind::Star,
            Tok::Slash => Kind::Slash,
            Tok::Caret => Kind::Caret,
            Tok::Num { value, .. } => Kind::Num(*value),
            Tok::Name => Kind::Name,
            _ => Kind::Other,
        }
    }

    fn next(&self, i: usize) -> Option<usize> {
        (i + 1 < self.toks.len()).then_some(i + 1)
    }

    /// `units := term (('*' | '/') term)*`, starting at token `i`.
    ///
    /// # Errors
    /// [`UnitError::TooComplex`] when the unit does not fit.
    pub fn units(
        &mut self,
        i: usize,
        cur: &mut usize,
        out: &mut Option<ComplexUnit>,
    ) -> Result<u32, UnitError> {
        let mut first = None;
        let mut n = self.term(i, cur, &mut first)?;
        if n == 0 {
            return Ok(0);
        }
        if let Some(u) = &first {
            mul_into(out, u)?;
        }
        let mut t = self.next(*cur);
        while let Some(op) = t {
            let divide = match self.kind(op) {
                Kind::Star => false,
                Kind::Slash => true,
                _ => break,
            };
            let Some(next) = self.next(op) else { break };
            let mut part = None;
            let k = self.term(next, cur, &mut part)?;
            if k < 1 {
                break;
            }
            t = self.next(*cur);
            if let Some(mut u) = part {
                if divide {
                    u.invert();
                }
                mul_into(out, &u)?;
            }
            n += 1 + k;
        }
        Ok(n)
    }

    /// The optional `^ n` after a factor read into `unit`: on a whole `n` above zero the
    /// factor is multiplied in `n - 1` more times and the two tokens are read; otherwise the
    /// `^` is marked as an error and nothing is read.
    fn power(
        &mut self,
        cur: &mut usize,
        acc: &mut Option<ComplexUnit>,
        factor: &Option<ComplexUnit>,
    ) -> Result<u32, UnitError> {
        let Some(caret) = self.next(*cur) else {
            return Ok(0);
        };
        if self.kind(caret) != Kind::Caret {
            return Ok(0);
        }
        let Some(num) = self.next(caret) else {
            return Ok(0);
        };
        match self.kind(num) {
            Kind::Num(v) if v > 0.0 && v.floor() == v => {
                if let Some(f) = factor {
                    repeat_into(acc, f, v)?;
                }
                *cur = num;
                Ok(2)
            }
            _ => {
                self.dead[caret] = true;
                Ok(0)
            }
        }
    }

    /// `term := factor power? (factor power?)*`.
    fn term(
        &mut self,
        i: usize,
        cur: &mut usize,
        out: &mut Option<ComplexUnit>,
    ) -> Result<u32, UnitError> {
        let mut factor = None;
        let mut n = self.factor(i, cur, &mut factor)?;
        if n == 0 {
            return Ok(0);
        }
        let mut acc = factor.clone();
        n += self.power(cur, &mut acc, &factor)?;
        if let Some(u) = &acc {
            mul_into(out, u)?;
        }
        let mut t = self.next(*cur);
        while let Some(j) = t {
            let mut factor = None;
            let k = self.factor(j, cur, &mut factor)?;
            if k == 0 {
                break;
            }
            let mut acc = factor.clone();
            let k = k + self.power(cur, &mut acc, &factor)?;
            n += 1 + k;
            t = self.next(*cur);
            if let Some(u) = &acc {
                mul_into(out, u)?;
            }
        }
        Ok(n)
    }

    /// `factor := '(' units ')' | name`.
    fn factor(
        &mut self,
        i: usize,
        cur: &mut usize,
        out: &mut Option<ComplexUnit>,
    ) -> Result<u32, UnitError> {
        match self.kind(i) {
            Kind::LParen => {
                let saved = *cur;
                let inner = match self.next(i) {
                    Some(j) => self.units(j, cur, out)?,
                    None => 0,
                };
                if inner == 0 {
                    *cur = saved;
                    return Ok(0);
                }
                if self.kind(*cur) != Kind::End
                    && let Some(close) = self.next(*cur)
                    && self.kind(close) == Kind::RParen
                {
                    *cur = close;
                    return Ok(inner + 2);
                }
                *cur = saved;
                if self.kind(saved) != Kind::End
                    && let Some(j) = self.next(saved)
                    && self.kind(j) != Kind::End
                {
                    self.dead[j] = true;
                }
                Ok(0)
            }
            Kind::Name => {
                let t = &self.toks[i];
                let name = &self.src[t.start as usize..t.end as usize];
                match resolve_name(name) {
                    Some(f) => {
                        let mut u = ComplexUnit::UNITLESS;
                        u.push(f)?;
                        *out = Some(u);
                        *cur = i;
                        Ok(1)
                    }
                    None => Ok(0),
                }
            }
            _ => Ok(0),
        }
    }
}
