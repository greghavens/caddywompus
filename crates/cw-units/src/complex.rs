//! Complex units: products of simple units with integer powers.

use core::fmt;

use crate::dims::Dimensions;
use crate::error::UnitError;
use crate::prefix::Prefix;
use crate::simple::SimpleUnit;

/// Maximum number of distinct factors in a [`ComplexUnit`].
pub const MAX_FACTORS: usize = 16;

/// Largest magnitude of a factor's power. Powers lie in `-MAX_POWER..=MAX_POWER`, so negating
/// a power (inverting a unit) can never overflow.
pub const MAX_POWER: i8 = i8::MAX;

/// How a factor was written in the source text.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Spelling {
    /// The symbol / abbreviation (`in`), with a short prefix.
    #[default]
    Symbol,
    /// The spelled-out name (`inch`), with a long prefix.
    Name,
    /// The alternative spelling (`"`).
    Alternative,
}

/// One factor of a complex unit: an optionally prefixed simple unit raised to a non-zero power.
/// Positive powers belong to the numerator, negative ones to the denominator.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct UnitFactor {
    /// The simple unit.
    pub unit: SimpleUnit,
    /// Optional magnitude prefix.
    pub prefix: Option<Prefix>,
    /// Power (never 0, magnitude at most [`MAX_POWER`]).
    pub power: i8,
    /// How the factor was written.
    pub spelling: Spelling,
}

impl UnitFactor {
    /// Internal units per one of the prefixed unit (power ignored).
    #[inline]
    #[must_use]
    pub fn base_factor(&self) -> f64 {
        let c = self.unit.conversion();
        match self.prefix {
            Some(p) => c * p.value(),
            None => c,
        }
    }

    #[inline]
    fn same_base(&self, other: &UnitFactor) -> bool {
        self.unit == other.unit && self.prefix == other.prefix
    }
}

const EMPTY_FACTOR: UnitFactor = UnitFactor {
    unit: SimpleUnit::Meter,
    prefix: None,
    power: 0,
    spelling: Spelling::Symbol,
};

/// A product of simple units with integer powers, held as one ordered list in which positive
/// powers form the numerator and negative powers the denominator. Repeated factors of the same
/// (prefixed) unit on the same side collapse into one factor with a summed power; a numerator
/// factor and a denominator factor of the same unit are kept apart (no cancellation).
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct ComplexUnit {
    factors: [UnitFactor; MAX_FACTORS],
    len: u8,
}

impl fmt::Debug for ComplexUnit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_list().entries(self.factors()).finish()
    }
}

impl Default for ComplexUnit {
    fn default() -> Self {
        Self::UNITLESS
    }
}

impl ComplexUnit {
    /// The unitless (empty) unit.
    pub const UNITLESS: Self = Self {
        factors: [EMPTY_FACTOR; MAX_FACTORS],
        len: 0,
    };

    /// A single simple unit to the first power.
    #[inline]
    #[must_use]
    pub const fn simple(unit: SimpleUnit) -> Self {
        Self::prefixed(unit, None)
    }

    /// A single, optionally prefixed, simple unit to the first power.
    #[inline]
    #[must_use]
    pub const fn prefixed(unit: SimpleUnit, prefix: Option<Prefix>) -> Self {
        let mut u = Self::UNITLESS;
        u.factors[0] = UnitFactor {
            unit,
            prefix,
            power: 1,
            spelling: Spelling::Symbol,
        };
        u.len = 1;
        u
    }

    /// The factors in order.
    #[inline]
    #[must_use]
    pub fn factors(&self) -> &[UnitFactor] {
        &self.factors[..self.len as usize]
    }

    /// The numerator factors (positive powers).
    pub fn numerator(&self) -> impl Iterator<Item = &UnitFactor> {
        self.factors().iter().filter(|f| f.power > 0)
    }

    /// The denominator factors (negative powers).
    pub fn denominator(&self) -> impl Iterator<Item = &UnitFactor> {
        self.factors().iter().filter(|f| f.power < 0)
    }

    /// Multiplies by one factor (merging with an existing factor of the same unit, prefix and
    /// side).
    ///
    /// # Errors
    /// [`UnitError::TooComplex`] when the factor list is full or a power leaves
    /// `-MAX_POWER..=MAX_POWER`; the unit is then unchanged.
    pub fn push(&mut self, f: UnitFactor) -> Result<(), UnitError> {
        if f.power == 0 {
            return Ok(());
        }
        if f.power < -MAX_POWER {
            return Err(UnitError::TooComplex);
        }
        let n = self.len as usize;
        for e in &mut self.factors[..n] {
            if e.same_base(&f) && (e.power > 0) == (f.power > 0) {
                let p = e.power.checked_add(f.power).ok_or(UnitError::TooComplex)?;
                if p < -MAX_POWER {
                    return Err(UnitError::TooComplex);
                }
                e.power = p;
                return Ok(());
            }
        }
        if n == MAX_FACTORS {
            return Err(UnitError::TooComplex);
        }
        self.factors[n] = f;
        self.len += 1;
        Ok(())
    }

    /// `self * other`.
    ///
    /// # Errors
    /// [`UnitError::TooComplex`] on overflow; the unit is then unchanged.
    pub fn multiply_by(&mut self, other: &ComplexUnit) -> Result<(), UnitError> {
        let mut r = *self;
        for f in other.factors() {
            r.push(*f)?;
        }
        *self = r;
        Ok(())
    }

    /// `self / other`.
    ///
    /// # Errors
    /// [`UnitError::TooComplex`] on overflow; the unit is then unchanged.
    pub fn divide_by(&mut self, other: &ComplexUnit) -> Result<(), UnitError> {
        let mut inv = *other;
        inv.invert();
        self.multiply_by(&inv)
    }

    /// Swaps numerator and denominator.
    pub fn invert(&mut self) {
        for f in &mut self.factors[..self.len as usize] {
            // Powers never reach `i8::MIN`, so this cannot overflow.
            f.power = f.power.saturating_neg();
        }
    }

    /// Raises the unit to an integer power (0 gives the unitless unit; a negative power
    /// inverts).
    ///
    /// # Errors
    /// [`UnitError::TooComplex`] when a power leaves `-MAX_POWER..=MAX_POWER`; the unit is
    /// then unchanged.
    pub fn powi(&mut self, n: i32) -> Result<(), UnitError> {
        if n == 0 {
            *self = Self::UNITLESS;
            return Ok(());
        }
        let mut r = *self;
        for f in &mut r.factors[..r.len as usize] {
            let p = i64::from(f.power) * i64::from(n);
            if p.abs() > i64::from(MAX_POWER) {
                return Err(UnitError::TooComplex);
            }
            f.power = p as i8;
        }
        *self = r;
        Ok(())
    }

    /// Whether the unit has no factors.
    #[inline]
    #[must_use]
    pub fn is_unitless(&self) -> bool {
        self.len == 0
    }

    /// Whether the unit is one simple unit to the first power (prefix allowed).
    #[inline]
    #[must_use]
    pub fn is_simple_unit(&self) -> bool {
        self.len == 1 && self.factors[0].power == 1
    }

    /// The single simple unit, when [`is_simple_unit`](Self::is_simple_unit).
    #[inline]
    #[must_use]
    pub fn as_simple(&self) -> Option<&UnitFactor> {
        self.is_simple_unit().then(|| &self.factors[0])
    }

    /// The dimension vector.
    #[must_use]
    pub fn dimensions(&self) -> Dimensions {
        self.factors().iter().fold(Dimensions::NONE, |d, f| {
            d.add_scaled(f.unit.quantity().dimensions(), f.power)
        })
    }

    /// Same base dimensions.
    #[inline]
    #[must_use]
    pub fn is_dimensionally_equivalent(&self, other: &ComplexUnit) -> bool {
        self.dimensions() == other.dimensions()
    }

    /// Same simplified unit: equal net power for every (prefixed) simple unit, regardless of
    /// order and spelling.
    #[must_use]
    pub fn is_equivalent(&self, other: &ComplexUnit) -> bool {
        let net = |u: &ComplexUnit, f: &UnitFactor| -> i32 {
            u.factors()
                .iter()
                .filter(|g| g.same_base(f))
                .map(|g| i32::from(g.power))
                .sum()
        };
        self.factors()
            .iter()
            .chain(other.factors())
            .all(|f| net(self, f) == net(other, f))
    }

    /// Same written form: same factors in the same order with the same spellings.
    #[inline]
    #[must_use]
    pub fn is_identical(&self, other: &ComplexUnit) -> bool {
        self.factors() == other.factors()
    }

    /// Internal units per one of this unit: the product of each factor's (prefixed) conversion
    /// value raised to its power.
    #[must_use]
    pub fn conversion_factor(&self) -> f64 {
        let mut num = 1.0;
        for f in self.factors() {
            let b = f.base_factor();
            let mut p = 1.0;
            for _ in 0..f.power.unsigned_abs() {
                p *= b;
            }
            if f.power > 0 {
                num *= p;
            } else {
                num /= p;
            }
        }
        num
    }

    /// The offset to internal units: non-zero only when the unit is a single unprefixed simple
    /// unit to the first power whose unit has an offset (Celsius, Fahrenheit).
    #[inline]
    #[must_use]
    pub fn offset(&self) -> f64 {
        if offset_applies(self) {
            self.factors[0].unit.offset()
        } else {
            0.0
        }
    }

    /// Converts a value in this unit to internal units.
    #[inline]
    #[must_use]
    pub fn to_internal(&self, v: f64) -> f64 {
        v * self.conversion_factor() + self.offset()
    }

    /// Converts an internal value to this unit.
    #[inline]
    #[must_use]
    pub fn from_internal(&self, v: f64) -> f64 {
        (v - self.offset()) / self.conversion_factor()
    }

    /// Writes the canonical text (abbreviations, short prefixes, repeated factors collapsed to
    /// `^n`), as used by `formatUnits`.
    ///
    /// # Errors
    /// Propagates writer errors.
    pub fn write_canonical<W: fmt::Write>(&self, out: &mut W) -> fmt::Result {
        write_canonical(self, out)
    }
}

/// Whether the offset of a unit applies in a conversion: only a lone unprefixed simple unit to
/// the first power carries it. Inside a compound unit (`C/s`) the unit acts as a difference.
/// Confirmed: the decoded reference takes its offset path exactly when the numerator is a
/// single factor and the denominator is empty; otherwise it converts through a product chain of
/// the no-offset factors starting at 1.0 (numerator factors multiplied in, denominator factors
/// divided out, in written order) — no cancelling, powers expanded to repeated entries, offset
/// units unprefixed. This predicate is equivalent (UNCERTAIN.md item 6, resolved).
#[inline]
#[must_use]
pub fn offset_applies(u: &ComplexUnit) -> bool {
    u.len == 1 && u.factors[0].power == 1 && u.factors[0].prefix.is_none()
}

/// Separator between numerator factors in canonical text. The ` * ` / ` / ` spacing, the `^n`
/// power form with the exponent omitted when 1, and the recorded `formatUnits` outputs
/// (`cm^3 / s`, `m^3 / s`, `mm / s`, `in^2`, `m / s^2`) are confirmed; the paren form of a
/// multi-factor denominator and the empty-numerator form below are not recorded
/// (UNCERTAIN.md item 5).
pub const CANONICAL_MULTIPLY: &str = " * ";
/// Separator between numerator and denominator in canonical text.
pub const CANONICAL_DIVIDE: &str = " / ";

fn write_factor<W: fmt::Write>(out: &mut W, f: &UnitFactor) -> fmt::Result {
    if let Some(p) = f.prefix {
        out.write_str(p.short())?;
    }
    out.write_str(f.unit.abbreviation())?;
    let p = f.power.unsigned_abs();
    if p != 1 {
        write!(out, "^{p}")?;
    }
    Ok(())
}

/// Canonical layout: `a * b^2 / c` for one denominator factor, `a / (c * d)` for several,
/// `1 / s` when the numerator is empty, empty text for the unitless unit.
fn write_canonical<W: fmt::Write>(u: &ComplexUnit, out: &mut W) -> fmt::Result {
    let mut first = true;
    for f in u.numerator() {
        if !first {
            out.write_str(CANONICAL_MULTIPLY)?;
        }
        write_factor(out, f)?;
        first = false;
    }
    let den = u.denominator().count();
    if den == 0 {
        return Ok(());
    }
    if first {
        out.write_char('1')?;
    }
    out.write_str(CANONICAL_DIVIDE)?;
    if den > 1 {
        out.write_char('(')?;
    }
    let mut first = true;
    for f in u.denominator() {
        if !first {
            out.write_str(CANONICAL_MULTIPLY)?;
        }
        write_factor(out, f)?;
        first = false;
    }
    if den > 1 {
        out.write_char(')')?;
    }
    Ok(())
}

impl fmt::Display for ComplexUnit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write_canonical(self, f)
    }
}
