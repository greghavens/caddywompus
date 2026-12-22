//! Unit-string parsing for the parameter unit system.
//!
//! Grammar (whitespace allowed between tokens):
//!
//! ```text
//! units  := term (('*' | '/') term)*        left-associative
//! term   := factor ('^' exponent)?
//! factor := name | '1' | '(' units ')'
//! exponent := ['+' | '-'] digits  |  '(' ['+' | '-'] digits ')'
//! ```
//!
//! A name is a run of characters other than whitespace, operators and parentheses. It resolves
//! to a simple unit by exact spelling (symbol, spelled-out name or alternative), or else to a
//! magnitude prefix followed by a unit that accepts prefixes: a short prefix with the unit's
//! symbol (`mm`, `kN`, `MPa`) or a long prefix with the spelled-out name (`millimeter`).

use crate::complex::{ComplexUnit, Spelling, UnitFactor};
use crate::error::UnitError;
use crate::prefix::Prefix;
use crate::simple::SimpleUnit;

/// Whether unit names are matched case-sensitively. Case matters (`m` milli versus `M` mega,
/// `K` kelvin versus `k` kilo), so lookups are exact. The decoded reference's main search is
/// exact too, but a second fallback uppercases the whole spelling via a locale facet (registry):
/// a second distinct match fails as ambiguous and a unique match fails if the unit supports
/// magnitudes, so `INCH` and `FT` parse there but `MM` does not. This port is fully
/// case-sensitive — a settled divergence (UNCERTAIN.md item 4).
pub const UNIT_NAMES_CASE_SENSITIVE: bool = true;

/// Whether plural spellings (`inches`, `meters`) are accepted. They are not — confirmed: the
/// decoded reference's main name search is exact and performs no plural removal (UNCERTAIN.md
/// item 4).
pub const ACCEPTS_PLURALS: bool = false;

/// Every exact spelling, sorted by bytes for binary search.
#[rustfmt::skip]
pub static SPELLINGS: [(&str, SimpleUnit, Spelling); 144] = [
    ("\"", SimpleUnit::Inch, Spelling::Alternative),
    ("$", SimpleUnit::Dollar, Spelling::Alternative),
    ("%", SimpleUnit::Percentage, Spelling::Symbol),
    ("A", SimpleUnit::Amp, Spelling::Symbol),
    ("Btu", SimpleUnit::Btu, Spelling::Symbol),
    ("C", SimpleUnit::Celsius, Spelling::Symbol),
    ("CCS", SimpleUnit::Ccs, Spelling::Symbol),
    ("CFM", SimpleUnit::Cfm, Spelling::Symbol),
    ("CIS", SimpleUnit::Cis, Spelling::Symbol),
    ("CMH", SimpleUnit::Cmh, Spelling::Symbol),
    ("EV", SimpleUnit::ExposureValue, Spelling::Symbol),
    ("F", SimpleUnit::Fahrenheit, Spelling::Symbol),
    ("GPM", SimpleUnit::Gpm, Spelling::Symbol),
    ("H", SimpleUnit::Henry, Spelling::Symbol),
    ("Hz", SimpleUnit::Hertz, Spelling::Symbol),
    ("J", SimpleUnit::Joule, Spelling::Symbol),
    ("K", SimpleUnit::Kelvin, Spelling::Symbol),
    ("Knots", SimpleUnit::Knot, Spelling::Name),
    ("LPH", SimpleUnit::Lph, Spelling::Symbol),
    ("Mole", SimpleUnit::Mole, Spelling::Name),
    ("N", SimpleUnit::Newton, Spelling::Symbol),
    ("Pa", SimpleUnit::Pascal, Spelling::Symbol),
    ("R", SimpleUnit::Rankine, Spelling::Symbol),
    ("S", SimpleUnit::Siemens, Spelling::Symbol),
    ("T", SimpleUnit::Tesla, Spelling::Symbol),
    ("V", SimpleUnit::Volt, Spelling::Symbol),
    ("W", SimpleUnit::Watt, Spelling::Symbol),
    ("Wb", SimpleUnit::Weber, Spelling::Symbol),
    ("acre", SimpleUnit::Acre, Spelling::Symbol),
    ("ampere", SimpleUnit::Amp, Spelling::Name),
    ("atm", SimpleUnit::Atm, Spelling::Symbol),
    ("bar", SimpleUnit::Bar, Spelling::Symbol),
    ("calorie", SimpleUnit::Calorie, Spelling::Symbol),
    ("candela", SimpleUnit::Candela, Spelling::Name),
    ("ccs", SimpleUnit::Ccs, Spelling::Name),
    ("cd", SimpleUnit::Candela, Spelling::Symbol),
    ("celsius", SimpleUnit::Celsius, Spelling::Name),
    ("cfm", SimpleUnit::Cfm, Spelling::Name),
    ("circularmil", SimpleUnit::CircularMil, Spelling::Name),
    ("cis", SimpleUnit::Cis, Spelling::Name),
    ("cmh", SimpleUnit::Cmh, Spelling::Name),
    ("cmil", SimpleUnit::CircularMil, Spelling::Symbol),
    ("coulomb", SimpleUnit::Coulomb, Spelling::Symbol),
    ("cup", SimpleUnit::Cup, Spelling::Symbol),
    ("deg", SimpleUnit::Degree, Spelling::Symbol),
    ("degree", SimpleUnit::Degree, Spelling::Name),
    ("dol", SimpleUnit::Dollar, Spelling::Symbol),
    ("dollar", SimpleUnit::Dollar, Spelling::Name),
    ("dyne", SimpleUnit::Dyne, Spelling::Symbol),
    ("erg", SimpleUnit::Erg, Spelling::Symbol),
    ("fahrenheit", SimpleUnit::Fahrenheit, Spelling::Name),
    ("farad", SimpleUnit::Farad, Spelling::Symbol),
    ("fl_oz", SimpleUnit::OunceVolume, Spelling::Symbol),
    ("foot", SimpleUnit::Foot, Spelling::Name),
    ("fps", SimpleUnit::FeetPerSecond, Spelling::Symbol),
    ("ft", SimpleUnit::Foot, Spelling::Symbol),
    ("ftH2O", SimpleUnit::FtH2O, Spelling::Symbol),
    ("ftpm", SimpleUnit::FtPerMin, Spelling::Symbol),
    ("g", SimpleUnit::Gram, Spelling::Symbol),
    ("gal", SimpleUnit::Gallon, Spelling::Symbol),
    ("gallon", SimpleUnit::Gallon, Spelling::Name),
    ("gamma", SimpleUnit::Gamma, Spelling::Symbol),
    ("gauss", SimpleUnit::Gauss, Spelling::Symbol),
    ("gpm", SimpleUnit::Gpm, Spelling::Name),
    ("grad", SimpleUnit::Grad, Spelling::Symbol),
    ("gram", SimpleUnit::Gram, Spelling::Name),
    ("henry", SimpleUnit::Henry, Spelling::Name),
    ("hertz", SimpleUnit::Hertz, Spelling::Name),
    ("horsepower", SimpleUnit::HorsePower, Spelling::Name),
    ("hour", SimpleUnit::Hour, Spelling::Name),
    ("hp", SimpleUnit::HorsePower, Spelling::Symbol),
    ("hr", SimpleUnit::Hour, Spelling::Symbol),
    ("in", SimpleUnit::Inch, Spelling::Symbol),
    ("inH2O", SimpleUnit::InH2O, Spelling::Symbol),
    ("inHg", SimpleUnit::InHg, Spelling::Symbol),
    ("inch", SimpleUnit::Inch, Spelling::Name),
    ("inpm", SimpleUnit::InPerMin, Spelling::Symbol),
    ("joule", SimpleUnit::Joule, Spelling::Name),
    ("kelvin", SimpleUnit::Kelvin, Spelling::Name),
    ("knots", SimpleUnit::Knot, Spelling::Symbol),
    ("ksi", SimpleUnit::Ksi, Spelling::Symbol),
    ("l", SimpleUnit::Liter, Spelling::Symbol),
    ("lbforce", SimpleUnit::LbForce, Spelling::Symbol),
    ("lbmass", SimpleUnit::PoundMass, Spelling::Symbol),
    ("liter", SimpleUnit::Liter, Spelling::Name),
    ("lm", SimpleUnit::Lumen, Spelling::Symbol),
    ("lph", SimpleUnit::Lph, Spelling::Name),
    ("lumen", SimpleUnit::Lumen, Spelling::Name),
    ("lux", SimpleUnit::Lux, Spelling::Name),
    ("lx", SimpleUnit::Lux, Spelling::Symbol),
    ("m", SimpleUnit::Meter, Spelling::Symbol),
    ("mH2O", SimpleUnit::MH2O, Spelling::Symbol),
    ("maxwell", SimpleUnit::Maxwell, Spelling::Symbol),
    ("meter", SimpleUnit::Meter, Spelling::Name),
    ("mho", SimpleUnit::Mho, Spelling::Symbol),
    ("mi", SimpleUnit::Mile, Spelling::Symbol),
    ("micron", SimpleUnit::Micron, Spelling::Symbol),
    ("mil", SimpleUnit::Mil, Spelling::Symbol),
    ("mile", SimpleUnit::Mile, Spelling::Name),
    ("min", SimpleUnit::Minute, Spelling::Symbol),
    ("minute", SimpleUnit::Minute, Spelling::Name),
    ("mmHg", SimpleUnit::MmHg, Spelling::Symbol),
    ("mmpm", SimpleUnit::MmPerMin, Spelling::Symbol),
    ("mole", SimpleUnit::Mole, Spelling::Symbol),
    ("mph", SimpleUnit::MilesPerHour, Spelling::Symbol),
    ("mpm", SimpleUnit::MPerMin, Spelling::Symbol),
    ("mps", SimpleUnit::MetersPerSecond, Spelling::Symbol),
    ("nauticalmile", SimpleUnit::NauticalMile, Spelling::Name),
    ("newton", SimpleUnit::Newton, Spelling::Name),
    ("nmi", SimpleUnit::NauticalMile, Spelling::Symbol),
    ("oersted", SimpleUnit::Oersted, Spelling::Symbol),
    ("ohm", SimpleUnit::Ohm, Spelling::Symbol),
    ("ounceforce", SimpleUnit::OunceForce, Spelling::Symbol),
    ("ouncemass", SimpleUnit::OunceMass, Spelling::Symbol),
    ("pascal", SimpleUnit::Pascal, Spelling::Name),
    ("pcs", SimpleUnit::Pieces, Spelling::Symbol),
    ("percent", SimpleUnit::Percentage, Spelling::Name),
    ("pieces", SimpleUnit::Pieces, Spelling::Name),
    ("pint", SimpleUnit::Pint, Spelling::Name),
    ("poise", SimpleUnit::Poise, Spelling::Symbol),
    ("psf", SimpleUnit::Psf, Spelling::Symbol),
    ("psi", SimpleUnit::Psi, Spelling::Symbol),
    ("pt", SimpleUnit::Pint, Spelling::Symbol),
    ("qt", SimpleUnit::Quart, Spelling::Symbol),
    ("quart", SimpleUnit::Quart, Spelling::Name),
    ("rad", SimpleUnit::Radian, Spelling::Symbol),
    ("radian", SimpleUnit::Radian, Spelling::Name),
    ("rankine", SimpleUnit::Rankine, Spelling::Name),
    ("rpm", SimpleUnit::Rpm, Spelling::Symbol),
    ("s", SimpleUnit::Second, Spelling::Symbol),
    ("second", SimpleUnit::Second, Spelling::Name),
    ("siemens", SimpleUnit::Siemens, Spelling::Name),
    ("slug", SimpleUnit::Slug, Spelling::Symbol),
    ("sr", SimpleUnit::Steradian, Spelling::Symbol),
    ("steradian", SimpleUnit::Steradian, Spelling::Name),
    ("tesla", SimpleUnit::Tesla, Spelling::Name),
    ("tonforce", SimpleUnit::TonForce, Spelling::Symbol),
    ("tonmass", SimpleUnit::TonMass, Spelling::Symbol),
    ("volt", SimpleUnit::Volt, Spelling::Name),
    ("watt", SimpleUnit::Watt, Spelling::Name),
    ("weber", SimpleUnit::Weber, Spelling::Name),
    ("yard", SimpleUnit::Yard, Spelling::Name),
    ("yd", SimpleUnit::Yard, Spelling::Symbol),
    ("°", SimpleUnit::Degree, Spelling::Alternative),
];

/// Looks up an exact spelling.
#[inline]
#[must_use]
pub fn lookup_spelling(s: &str) -> Option<(SimpleUnit, Spelling)> {
    if UNIT_NAMES_CASE_SENSITIVE {
        SPELLINGS
            .binary_search_by(|e| e.0.cmp(s))
            .ok()
            .map(|i| (SPELLINGS[i].1, SPELLINGS[i].2))
    } else {
        SPELLINGS
            .iter()
            .find(|e| e.0.eq_ignore_ascii_case(s))
            .map(|e| (e.1, e.2))
    }
}

/// Whether a prefix written in the given form may combine with a unit written in the given
/// spelling: short prefixes go with symbols, long prefixes with spelled-out names. A unit whose
/// name and symbol are the same string takes either form. The decoded reference has NO binding
/// rule between prefix form and unit form: it matches the complete input first, then probes the
/// prefix table with leading characters and matches the residual against the spelling tables
/// (step order in the registry), so `kilom` and `kmeter` parse there. This port enforces the
/// binding — a settled divergence (UNCERTAIN.md item 3).
#[inline]
#[must_use]
pub const fn prefix_combination_allowed(long_prefix: bool, unit_spelling: Spelling) -> bool {
    match unit_spelling {
        Spelling::Symbol => !long_prefix,
        Spelling::Name => long_prefix,
        Spelling::Alternative => false,
    }
}

/// Resolves one unit name to a factor with power 1.
#[must_use]
pub fn resolve_name(s: &str) -> Option<UnitFactor> {
    if let Some((unit, spelling)) = lookup_spelling(s) {
        return Some(UnitFactor {
            unit,
            prefix: None,
            power: 1,
            spelling,
        });
    }
    // Long forms before short forms. `micro` has no short form of its own: its short slot
    // holds `micro` again, so `microm` (the canonical text of a micrometre) parses while `um`
    // and `µm` do not.
    for long in [true, false] {
        for p in Prefix::ALL {
            let text = if long { p.long() } else { p.short() };
            let Some(rest) = s.strip_prefix(text) else {
                continue;
            };
            if rest.is_empty() {
                continue;
            }
            if let Some((unit, spelling)) = lookup_spelling(rest)
                && unit.def().supports_magnitude
                && (prefix_combination_allowed(long, spelling)
                    || unit.name() == unit.abbreviation())
            {
                let spelling = if long {
                    Spelling::Name
                } else {
                    Spelling::Symbol
                };
                return Some(UnitFactor {
                    unit,
                    prefix: Some(p),
                    power: 1,
                    spelling,
                });
            }
        }
    }
    None
}

struct Lexer<'a> {
    s: &'a str,
    pos: usize,
}

impl Lexer<'_> {
    fn skip_ws(&mut self) {
        while let Some(c) = self.s[self.pos..].chars().next() {
            if c.is_whitespace() {
                self.pos += c.len_utf8();
            } else {
                break;
            }
        }
    }

    fn peek(&mut self) -> Option<char> {
        self.skip_ws();
        self.s[self.pos..].chars().next()
    }

    fn eat(&mut self, c: char) -> bool {
        if self.peek() == Some(c) {
            self.pos += c.len_utf8();
            true
        } else {
            false
        }
    }
}

#[inline]
fn is_name_char(c: char) -> bool {
    !(c.is_whitespace() || matches!(c, '*' | '/' | '^' | '(' | ')'))
}

/// Parses a unit string into a complex unit. An empty or blank string is the unitless unit.
///
/// # Errors
/// [`UnitError::BadUnitString`] for malformed text, [`UnitError::UnknownUnit`] for an unknown
/// name, [`UnitError::TooComplex`] when the unit does not fit.
pub fn parse_unit(s: &str) -> Result<ComplexUnit, UnitError> {
    let mut lx = Lexer { s, pos: 0 };
    if lx.peek().is_none() {
        return Ok(ComplexUnit::UNITLESS);
    }
    let u = parse_units(&mut lx, 0)?;
    if lx.peek().is_some() {
        return Err(UnitError::BadUnitString { position: lx.pos });
    }
    Ok(u)
}

const MAX_DEPTH: u32 = 32;

fn parse_units(lx: &mut Lexer<'_>, depth: u32) -> Result<ComplexUnit, UnitError> {
    let mut acc = parse_term(lx, depth)?;
    loop {
        if lx.eat('*') {
            let t = parse_term(lx, depth)?;
            acc.multiply_by(&t)?;
        } else if lx.eat('/') {
            let t = parse_term(lx, depth)?;
            acc.divide_by(&t)?;
        } else {
            return Ok(acc);
        }
    }
}

fn parse_term(lx: &mut Lexer<'_>, depth: u32) -> Result<ComplexUnit, UnitError> {
    let mut u = parse_factor(lx, depth)?;
    if lx.eat('^') {
        let n = parse_exponent(lx)?;
        u.powi(n)?;
    }
    Ok(u)
}

fn parse_exponent(lx: &mut Lexer<'_>) -> Result<i32, UnitError> {
    let paren = lx.eat('(');
    let neg = if lx.eat('-') {
        true
    } else {
        lx.eat('+');
        false
    };
    lx.skip_ws();
    let start = lx.pos;
    let digits = lx.s[start..].bytes().take_while(u8::is_ascii_digit).count();
    if digits == 0 {
        return Err(UnitError::BadUnitString { position: start });
    }
    lx.pos += digits;
    // A fractional exponent is not an integer power.
    if lx.s[lx.pos..].starts_with('.') {
        return Err(UnitError::BadUnitString { position: lx.pos });
    }
    let v: i32 = lx.s[start..lx.pos]
        .parse()
        .map_err(|_| UnitError::TooComplex)?;
    if paren && !lx.eat(')') {
        return Err(UnitError::BadUnitString { position: lx.pos });
    }
    Ok(if neg { -v } else { v })
}

fn parse_factor(lx: &mut Lexer<'_>, depth: u32) -> Result<ComplexUnit, UnitError> {
    match lx.peek() {
        None => Err(UnitError::BadUnitString { position: lx.pos }),
        Some('(') => {
            if depth >= MAX_DEPTH {
                return Err(UnitError::TooComplex);
            }
            lx.pos += 1;
            let u = parse_units(lx, depth + 1)?;
            if !lx.eat(')') {
                return Err(UnitError::BadUnitString { position: lx.pos });
            }
            Ok(u)
        }
        Some(c) if is_name_char(c) => {
            let start = lx.pos;
            let len: usize = lx.s[start..]
                .chars()
                .take_while(|&c| is_name_char(c))
                .map(char::len_utf8)
                .sum();
            lx.pos += len;
            let name = &lx.s[start..lx.pos];
            if name == "1" {
                return Ok(ComplexUnit::UNITLESS);
            }
            let f = resolve_name(name).ok_or(UnitError::UnknownUnit { position: start })?;
            let mut u = ComplexUnit::UNITLESS;
            u.push(f)?;
            Ok(u)
        }
        Some(_) => Err(UnitError::BadUnitString { position: lx.pos }),
    }
}
