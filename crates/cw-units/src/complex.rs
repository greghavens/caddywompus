//! Complex units: products of simple units with integer powers.

use core::fmt;

use crate::dims::Dimensions;
use crate::error::UnitError;
use crate::prefix::Prefix;
use crate::simple::SimpleUnit;

/// Largest magnitude of a factor's power. Powers lie in `-MAX_POWER..=MAX_POWER`, so negating
/// a power (inverting a unit) can never overflow. A power is held as a 32-bit integer; the
/// canonical text prints it narrowed to 16 bits, as the reference does (`m^32768` prints as
/// `m^-32768`, `m^65536` as `m^0`, while the unit keeps its whole power for conversions).
pub const MAX_POWER: i32 = i32::MAX;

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
    pub power: i32,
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

/// A product of simple units with integer powers, held as one ordered list in which positive
/// powers form the numerator and negative powers the denominator. Adjacent factors of the same
/// (prefixed) unit on the same side collapse into one factor with a summed power; a numerator
/// factor and a denominator factor of the same unit are kept apart (no cancellation). The list
/// has no length limit.
#[derive(Clone, PartialEq, Eq, Hash)]
pub struct ComplexUnit {
    factors: Vec<UnitFactor>,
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
        factors: Vec::new(),
    };

    /// A single simple unit to the first power.
    #[inline]
    #[must_use]
    pub fn simple(unit: SimpleUnit) -> Self {
        Self::prefixed(unit, None)
    }

    /// A single, optionally prefixed, simple unit to the first power.
    #[inline]
    #[must_use]
    pub fn prefixed(unit: SimpleUnit, prefix: Option<Prefix>) -> Self {
        Self {
            factors: vec![UnitFactor {
                unit,
                prefix,
                power: 1,
                spelling: Spelling::Symbol,
            }],
        }
    }

    /// The factors in order.
    #[inline]
    #[must_use]
    pub fn factors(&self) -> &[UnitFactor] {
        &self.factors
    }

    /// The numerator factors (positive powers).
    pub fn numerator(&self) -> impl Iterator<Item = &UnitFactor> {
        self.factors().iter().filter(|f| f.power > 0)
    }

    /// The denominator factors (negative powers).
    pub fn denominator(&self) -> impl Iterator<Item = &UnitFactor> {
        self.factors().iter().filter(|f| f.power < 0)
    }

    /// Multiplies by one factor (merging with the last factor on its side when that factor has
    /// the same unit and prefix).
    ///
    /// # Errors
    /// [`UnitError::TooComplex`] when a power leaves `-MAX_POWER..=MAX_POWER`; the unit is
    /// then unchanged.
    pub fn push(&mut self, f: UnitFactor) -> Result<(), UnitError> {
        if f.power == 0 {
            return Ok(());
        }
        if f.power < -MAX_POWER {
            return Err(UnitError::TooComplex);
        }
        // Repeats of a unit are kept in order: a factor merges only with the last factor on
        // its side, so `m*kg*m` keeps three factors while `m*m*kg` has two.
        if let Some(e) = self
            .factors
            .iter_mut()
            .rev()
            .find(|e| (e.power > 0) == (f.power > 0))
            && e.same_base(&f)
        {
            let p = e.power.checked_add(f.power).ok_or(UnitError::TooComplex)?;
            if p < -MAX_POWER {
                return Err(UnitError::TooComplex);
            }
            e.power = p;
            return Ok(());
        }
        self.factors.push(f);
        Ok(())
    }

    /// `self * other`.
    ///
    /// # Errors
    /// [`UnitError::TooComplex`] on overflow; the unit is then unchanged.
    pub fn multiply_by(&mut self, other: &ComplexUnit) -> Result<(), UnitError> {
        let mut r = self.clone();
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
        let mut inv = other.clone();
        inv.invert();
        self.multiply_by(&inv)
    }

    /// Swaps numerator and denominator.
    pub fn invert(&mut self) {
        for f in &mut self.factors {
            // Powers never reach `i32::MIN`, so this cannot overflow.
            f.power = f.power.saturating_neg();
        }
    }

    /// Raises the unit to an integer power (0 gives the unitless unit; a negative power
    /// inverts).
    ///
    /// # Errors
    /// [`UnitError::TooComplex`] on overflow or excessive expansion. The unit is unchanged.
    pub fn powi(&mut self, n: i32) -> Result<(), UnitError> {
        if n == 0 {
            *self = Self::UNITLESS;
            return Ok(());
        }
        // A single factor on either side coalesces on every repetition. Longer
        // products retain their order and may merge only across copy boundaries.
        let top = self.numerator().count();
        let bottom = self.factors.len() - top;
        let repeats = |f: &UnitFactor| if f.power > 0 { top > 1 } else { bottom > 1 };
        let mut r = self.clone();
        for f in &mut r.factors {
            if !repeats(f) {
                let p = i64::from(f.power) * i64::from(n).abs();
                if p.abs() > i64::from(MAX_POWER) {
                    return Err(UnitError::TooComplex);
                }
                f.power = p as i32;
            }
        }
        if top > 1 || bottom > 1 {
            // Bound work from a tiny exponent token without restricting compact powers.
            const MAX_EXTRA_FACTORS: usize = 1 << 20;
            let copies = n.unsigned_abs() as usize - 1;
            if copies > MAX_EXTRA_FACTORS / self.factors.len() {
                return Err(UnitError::TooComplex);
            }
            for _ in 0..copies {
                for f in &self.factors {
                    if repeats(f) {
                        r.push(*f)?;
                    }
                }
            }
        }
        if n < 0 {
            r.invert();
        }
        *self = r;
        Ok(())
    }

    /// Whether the unit has no factors.
    #[inline]
    #[must_use]
    pub fn is_unitless(&self) -> bool {
        self.factors.is_empty()
    }

    /// Whether the unit is one simple unit to the first power (prefix allowed).
    #[inline]
    #[must_use]
    pub fn is_simple_unit(&self) -> bool {
        self.factors.len() == 1 && self.factors[0].power == 1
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
                .map(|g| g.power)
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

    /// Internal units per one of this unit: starting at 1, multiplied by each numerator
    /// unit's (prefixed) conversion value in order, once per power, then divided by each
    /// denominator unit's the same way.
    #[must_use]
    pub fn conversion_factor(&self) -> f64 {
        let mut v = 1.0;
        for f in self.numerator() {
            let b = f.base_factor();
            for _ in 0..f.power {
                v *= b;
            }
        }
        for f in self.denominator() {
            let b = f.base_factor();
            for _ in 0..f.power.unsigned_abs() {
                v /= b;
            }
        }
        v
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
/// Confirmed result: 1.0 C/s converts to 1.0 K/s by difference while 1.0 C converts to 274.15 K.
/// This port's
/// predicate implements that rule (UNCERTAIN.md item 6, resolved).
#[inline]
#[must_use]
pub fn offset_applies(u: &ComplexUnit) -> bool {
    u.factors.len() == 1 && u.factors[0].power == 1 && u.factors[0].prefix.is_none()
}

/// Separator between units in canonical text.
pub const CANONICAL_MULTIPLY: &str = " ";
/// Separator between numerator and denominator in canonical text.
pub const CANONICAL_DIVIDE: &str = " / ";

/// One side of a unit in canonical order: derived units first, then base units (each group in
/// written order), as `(factor, count)` runs of the same prefixed unit.
pub(crate) fn side_runs(factors: &[UnitFactor]) -> Vec<(UnitFactor, u32)> {
    let derived = factors.iter().filter(|f| !f.unit.def().base);
    let base = factors.iter().filter(|f| f.unit.def().base);
    let mut runs: Vec<(UnitFactor, u32)> = Vec::new();
    for f in derived.chain(base) {
        let (f, n) = (*f, f.power.unsigned_abs());
        match runs.last_mut() {
            Some((g, m)) if g.same_base(&f) => *m += n,
            _ => runs.push((f, n)),
        }
    }
    runs
}

fn write_runs<W: fmt::Write>(out: &mut W, runs: &[(UnitFactor, u32)]) -> fmt::Result {
    for (i, (f, n)) in runs.iter().enumerate() {
        if i > 0 {
            out.write_str(CANONICAL_MULTIPLY)?;
        }
        if let Some(p) = f.prefix {
            out.write_str(p.short())?;
        }
        out.write_str(f.unit.abbreviation())?;
        if *n > 1 {
            // The reference prints the count narrowed to 16 bits.
            write!(out, "^{}", *n as i16)?;
        }
    }
    Ok(())
}

/// Canonical layout: units joined by blanks, derived units before base units, repeats next to
/// each other collapsed to `^n`; then ` / ` and the denominator, in parentheses when it has
/// more than one distinct unit: `N m / s^2`, `kg / (m s)`. An empty numerator leaves `/ s`;
/// the unitless unit is empty text.
fn write_canonical<W: fmt::Write>(u: &ComplexUnit, out: &mut W) -> fmt::Result {
    let num: Vec<UnitFactor> = u.numerator().copied().collect();
    let num = side_runs(&num);
    write_runs(out, &num)?;
    let den: Vec<UnitFactor> = u.denominator().copied().collect();
    let den = side_runs(&den);
    if den.is_empty() {
        return Ok(());
    }
    if !num.is_empty() {
        out.write_char(' ')?;
    }
    out.write_str("/ ")?;
    if den.len() > 1 {
        out.write_char('(')?;
        write_runs(out, &den)?;
        out.write_char(')')
    } else {
        write_runs(out, &den)
    }
}

impl fmt::Display for ComplexUnit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write_canonical(self, f)
    }
}
