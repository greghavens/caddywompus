//! Number formats and the numeric formatting core of the material engine.
//!
//! A value is first rendered in the C locale like the C `printf` pattern (exact pattern and
//! locale rules in the registry), then run through the post-processing pipeline (stage order
//! and rules in the registry).

use core::fmt::Write as _;

/// Number formats, with their numeric ids.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum NumberFormat {
    /// Scientific with an upper-case exponent letter (`%E`).
    Exponential = 0,
    /// Scientific with a lower-case exponent letter (`%e`).
    ExponentialLower = 1,
    /// Fixed point (`%f`), no digit grouping.
    FixedPoint = 2,
    /// General (`%G`).
    General = 3,
    /// General with a lower-case exponent letter (`%g`).
    GeneralLower = 4,
    /// Fixed point with digit grouping (`%f`).
    Number = 5,
    /// Fraction, rendered by the fraction formatter.
    Fraction = 6,
}

impl NumberFormat {
    /// The format for a numeric id, `None` for ids outside 0..=6.
    #[inline]
    #[must_use]
    pub const fn from_id(id: i32) -> Option<Self> {
        Some(match id {
            0 => Self::Exponential,
            1 => Self::ExponentialLower,
            2 => Self::FixedPoint,
            3 => Self::General,
            4 => Self::GeneralLower,
            5 => Self::Number,
            6 => Self::Fraction,
            _ => return None,
        })
    }

    /// The numeric id.
    #[inline]
    #[must_use]
    pub const fn id(self) -> i32 {
        self as i32
    }

    /// The global name of the format (`Exponential`, `exponential`, `FixedPoint`, `General`,
    /// `general`, `Number`, `Fraction`).
    #[must_use]
    pub const fn global_name(self) -> &'static str {
        match self {
            Self::Exponential => "Exponential",
            Self::ExponentialLower => "exponential",
            Self::FixedPoint => "FixedPoint",
            Self::General => "General",
            Self::GeneralLower => "general",
            Self::Number => "Number",
            Self::Fraction => "Fraction",
        }
    }

    /// The `printf` conversion letter, `None` for [`NumberFormat::Fraction`].
    #[inline]
    #[must_use]
    pub const fn conversion_letter(self) -> Option<u8> {
        match self {
            Self::Exponential => Some(b'E'),
            Self::ExponentialLower => Some(b'e'),
            Self::FixedPoint | Self::Number => Some(b'f'),
            Self::General => Some(b'G'),
            Self::GeneralLower => Some(b'g'),
            Self::Fraction => None,
        }
    }
}

/// Whether a format inserts group separators into the integer digits.
///
/// Only [`NumberFormat::Number`] groups; it is the only difference between `Number` and
/// `FixedPoint`.
#[inline]
#[must_use]
pub const fn format_uses_grouping(format: NumberFormat) -> bool {
    matches!(format, NumberFormat::Number)
}

/// Minimum number of exponent digits after post-processing: 2 when two-digit exponents are
/// allowed, else 3.
#[inline]
#[must_use]
pub const fn minimum_exponent_digits(allow_two_digit_exponent: bool) -> usize {
    if allow_two_digit_exponent { 2 } else { 3 }
}

/// Fixed-capacity text buffer used for intermediate rendering without heap allocation.
#[derive(Debug)]
pub(crate) struct StackBuf<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> StackBuf<N> {
    pub(crate) const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
        }
    }

    pub(crate) fn as_str(&self) -> &str {
        // Only `write_str` fills the buffer, with whole UTF-8 strings.
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}

impl<const N: usize> core::fmt::Write for StackBuf<N> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let b = s.as_bytes();
        if self.len + b.len() > N {
            return Err(core::fmt::Error);
        }
        self.buf[self.len..self.len + b.len()].copy_from_slice(b);
        self.len += b.len();
        Ok(())
    }
}

/// Largest rendering the formatting core handles (the longest `%f` of a finite double with a
/// small precision fits easily).
pub(crate) const RAW_CAPACITY: usize = 1100;

/// Renders `v` as C `printf("%+.*<letter>", precision, v)` would in the C locale.
///
/// Supports the letters `f`, `e`, `E`, `g`, `G`. Infinity and NaN render as `+inf`, `-inf`,
/// `+nan` (upper case for `E` and `G`).
pub(crate) fn c_printf<W: core::fmt::Write>(
    out: &mut W,
    v: f64,
    letter: u8,
    precision: usize,
) -> core::fmt::Result {
    let neg = v.is_sign_negative() && !v.is_nan();
    out.write_char(if neg { '-' } else { '+' })?;
    let a = v.abs();
    let upper = letter == b'E' || letter == b'G';
    if a.is_infinite() {
        return out.write_str(if upper { "INF" } else { "inf" });
    }
    if a.is_nan() {
        return out.write_str(if upper { "NAN" } else { "nan" });
    }
    match letter {
        b'f' => write!(out, "{a:.precision$}"),
        b'e' | b'E' => write_exp(out, a, precision, letter),
        _ => {
            let p = if precision == 0 { 1 } else { precision };
            let x = decimal_exponent(a, p - 1)?;
            let mut tmp = StackBuf::<RAW_CAPACITY>::new();
            if (x as i64) < p as i64 && x >= -4 {
                let fp = (p as i64 - 1 - x as i64) as usize;
                write!(tmp, "{a:.fp$}")?;
                out.write_str(strip_fraction_zeros(tmp.as_str()))
            } else {
                let e = if upper { b'E' } else { b'e' };
                write_exp(&mut tmp, a, p - 1, e)?;
                let s = tmp.as_str();
                let pos = s.find(['e', 'E']).unwrap_or(s.len());
                out.write_str(strip_fraction_zeros(&s[..pos]))?;
                out.write_str(&s[pos..])
            }
        }
    }
}

/// The decimal exponent of `a` after rounding to `digits + 1` significant digits.
///
/// # Errors
/// When the rendering does not fit the internal buffer (a precision of about a thousand
/// digits); the caller then fails like an overlong rendering.
fn decimal_exponent(a: f64, digits: usize) -> Result<i32, core::fmt::Error> {
    if a == 0.0 {
        return Ok(0);
    }
    let mut tmp = StackBuf::<RAW_CAPACITY>::new();
    write!(tmp, "{a:.digits$e}")?;
    let s = tmp.as_str();
    s.find('e')
        .and_then(|i| s[i + 1..].parse::<i32>().ok())
        .ok_or(core::fmt::Error)
}

fn write_exp<W: core::fmt::Write>(
    out: &mut W,
    a: f64,
    precision: usize,
    letter: u8,
) -> core::fmt::Result {
    let mut tmp = StackBuf::<RAW_CAPACITY>::new();
    write!(tmp, "{a:.precision$e}")?;
    let s = tmp.as_str();
    let i = s.find('e').unwrap_or(s.len());
    let exp: i32 = s.get(i + 1..).and_then(|e| e.parse().ok()).unwrap_or(0);
    out.write_str(&s[..i])?;
    out.write_char(letter as char)?;
    out.write_char(if exp < 0 { '-' } else { '+' })?;
    write!(out, "{:02}", exp.unsigned_abs())
}

fn strip_fraction_zeros(s: &str) -> &str {
    if !s.contains('.') {
        return s;
    }
    let t = s.trim_end_matches('0');
    t.strip_suffix('.').unwrap_or(t)
}

/// Punctuation and sign settings used by the post-processing step.
#[derive(Debug, Clone, Copy)]
pub(crate) struct NumberStyle<'a> {
    pub positive_sign: &'a str,
    pub negative_sign: &'a str,
    pub group_separator: &'a str,
    pub decimal_separator: &'a str,
    pub group_sizes: &'a [u32],
    pub native_digits: &'a [char; 10],
    pub allow_two_digit_exponent: bool,
    pub include_positive_sign_in_number: bool,
    pub include_negative_sign_in_number: bool,
    pub include_positive_sign_in_exponent: bool,
    pub include_negative_sign_in_exponent: bool,
    pub grouping: bool,
}

/// Rewrites raw `printf` text (`[+-]digits[.digits][(e|E)[+-]digits]`, or an infinity / NaN
/// word) with the style's signs, separators, grouping and native digits. The decoded defaults
/// (precision 2, positive sign not included in the exponent, two-digit exponents allowed)
/// fully determine the asserted case: `12345.678` in the Exponential format renders
/// `1.23E04`. The remaining sign and exponent edge cases are not decoded (UNCERTAIN.md item 18,
/// resolved for the asserted case).
pub(crate) fn post_process<W: core::fmt::Write>(
    out: &mut W,
    raw: &str,
    style: &NumberStyle<'_>,
) -> core::fmt::Result {
    let (neg, body) = match raw.as_bytes().first() {
        Some(b'-') => (true, &raw[1..]),
        Some(b'+') => (false, &raw[1..]),
        _ => (false, raw),
    };
    if neg {
        if style.include_negative_sign_in_number {
            out.write_str(style.negative_sign)?;
        }
    } else if style.include_positive_sign_in_number {
        out.write_str(style.positive_sign)?;
    }
    if !body.as_bytes().first().is_some_and(u8::is_ascii_digit) {
        // inf / nan words are passed through.
        return out.write_str(body);
    }
    let epos = body.find(['e', 'E']);
    let mantissa = epos.map_or(body, |i| &body[..i]);
    let (int_part, frac_part) = match mantissa.find('.') {
        Some(i) => (&mantissa[..i], Some(&mantissa[i + 1..])),
        None => (mantissa, None),
    };
    write_grouped(out, int_part, style)?;
    if let Some(frac) = frac_part {
        out.write_str(style.decimal_separator)?;
        write_digits(out, frac, style.native_digits)?;
    }
    if let Some(i) = epos {
        out.write_str(&body[i..=i])?;
        let rest = &body[i + 1..];
        let (eneg, digits) = match rest.as_bytes().first() {
            Some(b'-') => (true, &rest[1..]),
            Some(b'+') => (false, &rest[1..]),
            _ => (false, rest),
        };
        if eneg {
            if style.include_negative_sign_in_exponent {
                out.write_str(style.negative_sign)?;
            }
        } else if style.include_positive_sign_in_exponent {
            out.write_str(style.positive_sign)?;
        }
        let min = minimum_exponent_digits(style.allow_two_digit_exponent);
        let trimmed = digits.trim_start_matches('0');
        let sig = if trimmed.is_empty() { "0" } else { trimmed };
        for _ in sig.len()..min {
            out.write_char(style.native_digits[0])?;
        }
        write_digits(out, sig, style.native_digits)?;
    }
    Ok(())
}

fn write_digits<W: core::fmt::Write>(
    out: &mut W,
    digits: &str,
    native: &[char; 10],
) -> core::fmt::Result {
    for b in digits.bytes() {
        if b.is_ascii_digit() {
            out.write_char(native[(b - b'0') as usize])?;
        }
    }
    Ok(())
}

/// Writes integer digits with group separators. Group sizes apply from the decimal point
/// leftward; the last size repeats, and a last size of 0 stops grouping.
fn write_grouped<W: core::fmt::Write>(
    out: &mut W,
    int_part: &str,
    style: &NumberStyle<'_>,
) -> core::fmt::Result {
    if !style.grouping || style.group_sizes.is_empty() || style.group_separator.is_empty() {
        return write_digits(out, int_part, style.native_digits);
    }
    // Compute separator positions (counted from the right) without allocating: walk digits
    // left to right and ask, for each position, whether a separator follows it.
    let n = int_part.len();
    let bytes = int_part.as_bytes();
    for (i, &b) in bytes.iter().enumerate() {
        out.write_char(style.native_digits[(b - b'0') as usize])?;
        let remaining = n - i - 1;
        if remaining > 0 && is_group_boundary(remaining, style.group_sizes) {
            out.write_str(style.group_separator)?;
        }
    }
    Ok(())
}

/// Whether a separator goes before the last `remaining` integer digits.
fn is_group_boundary(remaining: usize, sizes: &[u32]) -> bool {
    let mut acc = 0usize;
    let mut idx = 0usize;
    loop {
        let size = sizes[idx.min(sizes.len() - 1)] as usize;
        if size == 0 {
            return false;
        }
        acc += size;
        if acc == remaining {
            return true;
        }
        if acc > remaining {
            return false;
        }
        idx += 1;
    }
}
