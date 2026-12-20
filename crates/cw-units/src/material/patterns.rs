//! Fraction rendering and the feet-inch / degree-minute-second symbol patterns.
//!
//! The exact layout of these renderings is not confirmed against the reference; every choice is
//! isolated here (see `UNCERTAIN.md`).

use core::fmt::Write as _;

/// Denominator used by the fraction renderings for a decimal precision: `2^precision`, with the
/// precision capped at 10 (1/1024).
#[inline]
#[must_use]
pub(crate) const fn fraction_denominator(precision: u32) -> u64 {
    let p = if precision > 10 { 10 } else { precision };
    1u64 << p
}

const fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        let t = a % b;
        a = b;
        b = t;
    }
    a
}

/// Splits a non-negative value into `(whole, numerator, denominator)` rounded to the nearest
/// multiple of `1/den` (ties up), with the fraction reduced.
pub(crate) fn split_fraction(a: f64, den: u64) -> (u64, u64, u64) {
    let s = a * den as f64;
    let (c, f) = (s.ceil(), s.floor());
    let total = (if c - s <= s - f { c } else { f }).max(0.0) as u64;
    let whole = total / den;
    let num = total % den;
    if num == 0 {
        return (whole, 0, 1);
    }
    let g = gcd(num, den);
    (whole, num / g, den / g)
}

/// Writes integer digits mapped to native digits.
pub(crate) fn write_native_int<W: core::fmt::Write>(
    out: &mut W,
    v: u64,
    native: &[char; 10],
) -> core::fmt::Result {
    let mut tmp = super::number::StackBuf::<24>::new();
    write!(tmp, "{v}")?;
    for b in tmp.as_str().bytes() {
        out.write_char(native[(b - b'0') as usize])?;
    }
    Ok(())
}

/// Writes `whole[sep]num/den` (or just `whole`, or just `num/den` when whole is 0 and a fraction
/// remains).
pub(crate) fn write_mixed<W: core::fmt::Write>(
    out: &mut W,
    whole: u64,
    num: u64,
    den: u64,
    sep: &str,
    native: &[char; 10],
) -> core::fmt::Result {
    if num == 0 {
        return write_native_int(out, whole, native);
    }
    if whole != 0 {
        write_native_int(out, whole, native)?;
        out.write_str(sep)?;
    }
    write_native_int(out, num, native)?;
    out.write_char('/')?;
    write_native_int(out, den, native)
}

/// The known symbol patterns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Pattern {
    /// `x′x″`: major′minor″ with a decimal minor part.
    PrimeDouble,
    /// `x′–x″`.
    PrimeDashDouble,
    /// `x′x x/2″`: major′whole fraction″.
    PrimeFraction,
    /// `x′–x x/2″`.
    PrimeDashFraction,
    /// `x x/2″`: whole fraction″ (no major part).
    Fraction,
    /// `x-x/2″`.
    DashFraction,
    /// `x°x′x″`.
    DegreeMinuteSecond,
    /// `N x°x′x″ E`: surveyor bearing.
    Bearing,
    /// `xdx′x″`.
    DegreeLetter,
}

impl Pattern {
    pub(crate) fn from_text(s: &str) -> Option<Self> {
        Some(match s {
            "x′x″" => Self::PrimeDouble,
            "x′–x″" => Self::PrimeDashDouble,
            "x′x x/2″" => Self::PrimeFraction,
            "x′–x x/2″" => Self::PrimeDashFraction,
            "x x/2″" => Self::Fraction,
            "x-x/2″" => Self::DashFraction,
            "x°x′x″" => Self::DegreeMinuteSecond,
            "N x°x′x″ E" => Self::Bearing,
            "xdx′x″" => Self::DegreeLetter,
            _ => return None,
        })
    }
}

/// How many minor units make one major unit for a pattern on a given unit: 12 inches per foot
/// for an inch value, 60 for minute/second and degree/minute splits.
#[inline]
pub(crate) const fn minor_per_major(unit_is_inch: bool) -> f64 {
    if unit_is_inch { 12.0 } else { 60.0 }
}
