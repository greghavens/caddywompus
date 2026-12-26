//! Value and unit display for the parameter unit system.
//!
//! All writers append to a caller-provided `String`.

use core::fmt::Write as _;

use crate::complex::{CANONICAL_DIVIDE, CANONICAL_MULTIPLY, ComplexUnit, UnitFactor};
use crate::convert::{UnitSpec, resolve_units};
use crate::error::UnitError;
use crate::parse::parse_unit;
use crate::simple::SimpleUnit;
use crate::system::UnitContext;

/// Degree display formats, with their API values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum DegreeDisplay {
    /// Decimal degrees.
    #[default]
    Decimal = 0,
    /// Degrees, minutes and seconds.
    MinutesAndSeconds = 1,
}

/// Foot-and-inch display formats, with their API values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum FootAndInchDisplay {
    /// Decimal value in the unit.
    #[default]
    Decimal = 0,
    /// Whole and fractional part (`1 1/2 in`).
    Fractional = 1,
    /// Feet and fractional inches (`5' 3 1/2"`).
    Architectural = 2,
}

/// Value display preferences.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DisplaySettings {
    /// Decimals for non-angle values.
    pub general_precision: u32,
    /// Decimals for angle values.
    pub angular_precision: u32,
    /// Fewest decimals kept when trailing zeros are hidden.
    pub minimum_precision: u32,
    /// Hide trailing zeros.
    pub hide_trailing_zeros: bool,
    /// Hide the leading zero of values below 1 (`.5`).
    pub hide_leading_zeros: bool,
    /// Use scientific notation for very large or small values.
    pub scientific_notation: bool,
    /// Decimals of the scientific mantissa.
    pub scientific_precision: u32,
    /// Scientific notation is used above this many whole digits.
    pub scientific_above_digits: u32,
    /// Scientific notation is used when this many decimals are zero before the first non-zero
    /// digit.
    pub scientific_below_digits: u32,
    /// Decimal point is a full stop (else a comma).
    pub decimal_point_is_full_stop: bool,
    /// Degree display format.
    pub degree_display: DegreeDisplay,
    /// Foot-and-inch display format.
    pub length_display: FootAndInchDisplay,
    /// Display unit abbreviations (else spelled-out names).
    pub display_abbreviated: bool,
    /// Display unit symbols (`"`, `°`) where a unit has one.
    pub display_symbol: bool,
    /// Merge repeated factors into powers. Powers outside the positive 16-bit display
    /// range stay compressed to avoid expanding very large inputs.
    pub compress_units: bool,
}

impl Default for DisplaySettings {
    /// The default preferences: general precision 3, angular precision 1, minimum precision 2,
    /// trailing zeros hidden, scientific notation on (3 decimals, above 99999.9999 or below
    /// 0.0001), decimal degrees and lengths, abbreviations on, symbols off, units compressed.
    fn default() -> Self {
        Self {
            general_precision: 3,
            angular_precision: 1,
            minimum_precision: 2,
            hide_trailing_zeros: true,
            hide_leading_zeros: false,
            scientific_notation: true,
            scientific_precision: 3,
            scientific_above_digits: 5,
            scientific_below_digits: 4,
            decimal_point_is_full_stop: true,
            degree_display: DegreeDisplay::Decimal,
            length_display: FootAndInchDisplay::Decimal,
            display_abbreviated: true,
            display_symbol: false,
            compress_units: true,
        }
    }
}

/// Magnitudes at or below this value are never shown in scientific notation (zero included).
pub const SCIENTIFIC_FLOOR: f64 = 1e-10;

/// Magnitudes at or above this value are always shown in scientific notation, whatever the
/// preference: they do not fit the 32-bit whole part of the fixed-point layout.
pub const FORCED_SCIENTIFIC: f64 = 2_147_483_646.0;

/// Largest precision `formatValue` accepts; larger requests clamp to it.
pub const MAX_PRECISION: u32 = 9;
/// Largest minimum precision; larger requests clamp to it.
pub const MAX_MINIMUM_PRECISION: u32 = 8;
/// Separator between a value and its unit text.
pub const VALUE_UNIT_SEPARATOR: &str = " ";

/// General precision `formatInternalValue` forces for a non-empty unit string (trailing zeros
/// hidden).
pub const INTERNAL_VALUE_PRECISION: u32 = 7;

/// Significant digits of the bare number `formatInternalValue` prints for an empty unit
/// string (C `%.17g`).
pub const INTERNAL_VALUE_BARE_DIGITS: usize = 17;

/// Whether an explicit `precision` argument of `formatValue` also replaces the angular
/// precision. In this crate the explicit precision replaces only the general precision of the
/// display settings; angle values are shown with the angular precision
/// and an explicit precision does not reach angle values (recorded:
/// formatting pi/4 degrees with general precision 4 and angular precision 1 gives `45.0 deg`,
/// not `45.000 deg`). Resolved (UNCERTAIN.md item 13). Precision is clamped to [`MAX_PRECISION`], minimum precision to
/// [`MAX_MINIMUM_PRECISION`], and -1 means "use the preference".
pub const EXPLICIT_PRECISION_APPLIES_TO_ANGLES: bool = false;

/// Per-call options of [`format_value`]. -1 and `None` mean "use the preference"; precisions
/// below -1 are invalid arguments.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FormatOptions {
    /// Decimals; -1 for the preference, values above 9 clamp to 9. It replaces the general
    /// precision (see [`EXPLICIT_PRECISION_APPLIES_TO_ANGLES`]).
    pub precision: i32,
    /// Show trailing zeros; `None` for the preference.
    pub show_trailing_zeros: Option<bool>,
    /// Fewest decimals when trailing zeros are hidden; -1 for the preference, above 8 clamps to
    /// 8.
    pub minimum_precision: i32,
    /// Append the unit text.
    pub show_units: bool,
}

impl Default for FormatOptions {
    fn default() -> Self {
        Self {
            precision: -1,
            show_trailing_zeros: None,
            minimum_precision: -1,
            show_units: true,
        }
    }
}

/// The display symbol of a unit, where it has one distinct from its abbreviation.
#[must_use]
pub const fn unit_display_symbol(unit: SimpleUnit) -> Option<&'static str> {
    match unit {
        SimpleUnit::Inch => Some("\""),
        SimpleUnit::Degree => Some("°"),
        SimpleUnit::Dollar => Some("$"),
        SimpleUnit::Micron => Some("µ"),
        _ => None,
    }
}

/// Whether a unit text is written without the value-unit separator.
#[must_use]
pub fn unit_text_is_attached(text: &str) -> bool {
    matches!(text, "\"" | "°")
}

fn write_side(out: &mut String, runs: &[(UnitFactor, u32)], settings: &DisplaySettings) {
    for (index, (factor, count)) in runs.iter().enumerate() {
        let mut symbol = None;
        if settings.display_symbol && factor.prefix.is_none() {
            symbol = unit_display_symbol(factor.unit);
        }
        let expanded = !settings.compress_units && *count <= i16::MAX as u32;
        let copies = if expanded { *count } else { 1 };
        for copy in 0..copies {
            if index != 0 || copy != 0 {
                out.push_str(CANONICAL_MULTIPLY);
            }
            if let Some(text) = symbol {
                out.push_str(text);
            } else {
                if let Some(prefix) = factor.prefix {
                    out.push_str(if settings.display_abbreviated {
                        prefix.short()
                    } else {
                        prefix.long()
                    });
                }
                out.push_str(if settings.display_abbreviated {
                    factor.unit.abbreviation()
                } else {
                    factor.unit.name()
                });
            }
        }
        if !expanded && *count > 1 {
            let _ = write!(out, "^{}", *count as i16);
        }
    }
}

/// Appends unit text, choosing symbols, names and compression for each factor.
pub fn write_unit_text(out: &mut String, unit: &ComplexUnit, settings: &DisplaySettings) {
    if unit.dimensions() == crate::Dimensions::NONE {
        return;
    }
    if settings.compress_units && settings.display_abbreviated && !settings.display_symbol {
        let _ = unit.write_canonical(out);
        return;
    }
    let num = crate::complex::side_runs(&unit.numerator().copied().collect::<Vec<_>>());
    let den = crate::complex::side_runs(&unit.denominator().copied().collect::<Vec<_>>());
    write_side(out, &num, settings);
    if !den.is_empty() {
        out.push_str(if num.is_empty() {
            "/ "
        } else {
            CANONICAL_DIVIDE
        });
        let brackets = den.len() > 1
            || (!settings.compress_units && (2..=i16::MAX as u32).contains(&den[0].1));
        if brackets {
            out.push('(');
        }
        write_side(out, &den, settings);
        if brackets {
            out.push(')');
        }
    }
}

/// The current default length unit as displayed (`defaultLengthUnits`).
///
/// # Errors
/// [`UnitError::Internal`] when the context has no default length unit (the unit is
/// unitless).
pub fn default_length_units(
    ctx: &UnitContext,
    settings: &DisplaySettings,
) -> Result<String, UnitError> {
    if ctx.length.is_unitless() {
        return Err(UnitError::Internal);
    }
    let mut s = String::new();
    write_unit_text(&mut s, &ctx.length, settings);
    Ok(s)
}

/// Canonical unit text (`formatUnits`): abbreviations, short prefixes, repeated factors
/// collapsed to `^n`, normalized spacing.
///
/// # Errors
/// [`UnitError::InvalidArgument`] (API code 3) for empty text, which names no unit here;
/// parse errors of the unit string.
pub fn format_units(units: &str, out: &mut String) -> Result<(), UnitError> {
    format_units_with(units, &DisplaySettings::default(), None, out)
}

/// Formats unit text with explicit display preferences and optional document units.
///
/// # Errors
/// Empty text is invalid, `Text` gives an internal error and `DefaultLength` needs a
/// document context. Other names must parse as units.
pub fn format_units_with(
    units: &str,
    settings: &DisplaySettings,
    ctx: Option<&UnitContext>,
    out: &mut String,
) -> Result<(), UnitError> {
    if units.is_empty() {
        return Err(UnitError::InvalidArgument);
    }
    if units.eq_ignore_ascii_case("Text") {
        return Err(UnitError::Internal);
    }
    if units.eq_ignore_ascii_case("DefaultLength") {
        write_unit_text(out, &ctx.ok_or(UnitError::NoContext)?.length, settings);
    } else {
        write_unit_text(out, &parse_unit(units)?, settings);
    }
    Ok(())
}

/// Formats an internal value in display units (`formatValue`), appending to `out`.
///
/// Examples with general precision 4, angular precision 1, trailing zeros hidden, minimum
/// precision 2 and inches as default length: 1.5 cm gives `0.5906 in`; π/4 rad in `deg` gives
/// `45.0 deg`; 1.5 cm in `mm` with precision 8 and trailing zeros shown gives `15.00000000 mm`.
///
/// # Errors
/// [`UnitError::InvalidArgument`] when `precision` or `minimum_precision` is below -1 (API
/// code 3); unit parse errors. The API then returns an empty string.
pub fn format_value(
    value: f64,
    units: &str,
    opts: &FormatOptions,
    settings: &DisplaySettings,
    ctx: &UnitContext,
    out: &mut String,
) -> Result<(), UnitError> {
    if opts.precision < -1 || opts.minimum_precision < -1 {
        return Err(UnitError::InvalidArgument);
    }
    if units.eq_ignore_ascii_case("Text") {
        return Err(UnitError::Internal);
    }
    let spec = resolve_units(units, Some(ctx))?;
    let unit = match spec {
        UnitSpec::Units(u) => u,
        UnitSpec::Internal => {
            write_number(
                out,
                value,
                resolve_precision(opts, settings, false),
                settings,
            );
            return Ok(());
        }
    };
    format_value_in(value, &unit, opts, settings, out);
    Ok(())
}

/// [`format_value`] with an already parsed unit. Cannot fail: every negative precision in
/// `opts` means "use the preference" here.
pub fn format_value_in(
    value: f64,
    unit: &ComplexUnit,
    opts: &FormatOptions,
    settings: &DisplaySettings,
    out: &mut String,
) {
    let v = unit.from_internal(value);
    let simple = unit
        .as_simple()
        .filter(|f| f.prefix.is_none())
        .map(|f| f.unit);
    let is_angle = unit.dimensions().is_angle();
    let prec = resolve_precision(opts, settings, is_angle);

    // The degree-minute-second, fractional and architectural layouts are chosen before the
    // scientific-notation check, so every value (non-finite ones included) reaches them.
    if simple == Some(SimpleUnit::Degree)
        && settings.degree_display == DegreeDisplay::MinutesAndSeconds
    {
        write_dms(out, v, prec, settings);
        return;
    }
    if matches!(simple, Some(SimpleUnit::Inch | SimpleUnit::Foot)) {
        match settings.length_display {
            FootAndInchDisplay::Decimal => {}
            FootAndInchDisplay::Fractional => {
                write_fractional(out, v);
                if opts.show_units {
                    if simple == Some(SimpleUnit::Inch) {
                        // The inch mark is attached, whatever the symbol preference.
                        out.push('"');
                    } else {
                        append_units(out, unit, opts, settings);
                    }
                }
                return;
            }
            FootAndInchDisplay::Architectural => {
                let inches = if simple == Some(SimpleUnit::Foot) {
                    v * 12.0
                } else {
                    v
                };
                write_architectural(out, inches, prec.keep_trailing);
                return;
            }
        }
    }
    write_number(out, v, prec, settings);
    append_units(out, unit, opts, settings);
}

fn append_units(
    out: &mut String,
    unit: &ComplexUnit,
    opts: &FormatOptions,
    settings: &DisplaySettings,
) {
    if !opts.show_units || unit.dimensions() == crate::Dimensions::NONE {
        return;
    }
    let start = out.len();
    out.push_str(VALUE_UNIT_SEPARATOR);
    let text_start = out.len();
    write_unit_text(out, unit, settings);
    if out.len() == text_start {
        out.truncate(start);
    }
}

/// Formats an internal value without the user's precision preferences (`formatInternalValue`,
/// a retired call whose precision handling is preserved).
///
/// With a non-empty unit string the value is formatted with the user's display settings,
/// except that the general precision is forced to [`INTERNAL_VALUE_PRECISION`] (7) and trailing
/// zeros are hidden; `show_units` false suppresses the unit text. With an empty unit string the
/// bare internal value is written like C `%.17g` (`nan`, `-nan`, `inf`, `-inf` for non-finite
/// values) and the call cannot fail.
///
/// # Errors
/// Unit parse errors (the API then returns an empty string).
pub fn format_internal_value(
    value: f64,
    units: &str,
    show_units: bool,
    settings: &DisplaySettings,
    ctx: &UnitContext,
    out: &mut String,
) -> Result<(), UnitError> {
    if units.is_empty() {
        write_bare_internal_value(out, value);
        return Ok(());
    }
    let s = DisplaySettings {
        general_precision: INTERNAL_VALUE_PRECISION,
        hide_trailing_zeros: true,
        ..*settings
    };
    let opts = FormatOptions {
        show_units,
        ..FormatOptions::default()
    };
    format_value(value, units, &opts, &s, ctx, out)
}

/// Writes `v` like C `printf("%.17g", v)`, with `nan` / `-nan` and `inf` / `-inf` for
/// non-finite values.
fn write_bare_internal_value(out: &mut String, v: f64) {
    if v.is_nan() {
        out.push_str(if v.is_sign_negative() { "-nan" } else { "nan" });
        return;
    }
    if v.is_infinite() {
        out.push_str(if v < 0.0 { "-inf" } else { "inf" });
        return;
    }
    let start = out.len();
    // `c_printf` always writes a sign; `%g` writes only a minus.
    let _ = crate::material::number::c_printf(out, v, b'g', INTERNAL_VALUE_BARE_DIGITS);
    if out[start..].starts_with('+') {
        out.remove(start);
    }
}

#[derive(Debug, Clone, Copy)]
struct Precision {
    decimals: u32,
    keep_trailing: bool,
    minimum: u32,
}

fn resolve_precision(
    opts: &FormatOptions,
    settings: &DisplaySettings,
    is_angle: bool,
) -> Precision {
    // The explicit precision replaces the general precision only.
    let explicit = (opts.precision >= 0).then_some(opts.precision as u32);
    let decimals = if is_angle {
        match explicit {
            Some(p) if EXPLICIT_PRECISION_APPLIES_TO_ANGLES => p,
            _ => settings.angular_precision,
        }
    } else {
        explicit.unwrap_or(settings.general_precision)
    }
    .min(MAX_PRECISION);
    let keep_trailing = opts
        .show_trailing_zeros
        .unwrap_or(!settings.hide_trailing_zeros);
    let min_pref = if opts.minimum_precision < 0 {
        settings.minimum_precision
    } else {
        opts.minimum_precision as u32
    };
    let minimum = min_pref.min(MAX_MINIMUM_PRECISION).min(decimals);
    Precision {
        decimals,
        keep_trailing,
        minimum,
    }
}

/// Power-of-two denominator for an explicit precision. Value layouts use [`FRACTION_RESOLUTION`].
#[inline]
#[must_use]
pub const fn fraction_denominator(precision: u32) -> u64 {
    1u64 << if precision > MAX_PRECISION {
        MAX_PRECISION
    } else {
        precision
    }
}

/// Whether a value is shown in scientific notation under the settings: always for magnitudes
/// of at least [`FORCED_SCIENTIFIC`] (infinities included); otherwise, with the preference on,
/// for magnitudes above [`SCIENTIFIC_FLOOR`] that are strictly greater than the "above"
/// threshold or strictly smaller than the "below" threshold.
#[must_use]
pub fn uses_scientific(v: f64, settings: &DisplaySettings) -> bool {
    let a = v.abs();
    if a >= FORCED_SCIENTIFIC {
        return true;
    }
    settings.scientific_notation
        && a > SCIENTIFIC_FLOOR
        && (a > 10f64.powi(settings.scientific_above_digits.min(400) as i32) - 0.0001
            || a < 10f64.powi(-(settings.scientific_below_digits.min(400) as i32)))
}

/// The rounding nudge added before a value is rounded to `decimals` places:
/// `min(10^-decimals / 1000 + 2.22e-16, 1e-8)`.
#[must_use]
pub fn rounding_epsilon(decimals: u32) -> f64 {
    let e = 1.0 / (10f64.powi(decimals as i32) * 1000.0) + 2.22e-16;
    e.min(1e-8)
}

/// The fixed-point text of a NaN: the whole part reads as the most negative 32-bit integer,
/// the fraction rounds up into it, and the fraction text is the tail of `nan`.
fn write_nan(out: &mut String, decimals: u32) {
    out.push_str("-2147483647");
    if decimals > 0 {
        out.push_str(".n");
    }
}

/// Writes `v` like C `%.{p}E`: mantissa, `E`, exponent sign, at least two exponent digits;
/// infinities as `INF` / `-INF`.
fn write_scientific(out: &mut String, v: f64, p: usize) {
    if v.is_infinite() {
        out.push_str(if v < 0.0 { "-INF" } else { "INF" });
        return;
    }
    let start = out.len();
    let _ = write!(out, "{v:.p$e}");
    if let Some(epos) = out[start..].find('e').map(|i| start + i) {
        let exp: i32 = out[epos + 1..].parse().unwrap_or(0);
        out.truncate(epos);
        let _ = write!(
            out,
            "E{}{:02}",
            if exp < 0 { '-' } else { '+' },
            exp.unsigned_abs()
        );
    }
}

fn write_number(out: &mut String, v: f64, prec: Precision, settings: &DisplaySettings) {
    if uses_scientific(v, settings) {
        // The mantissa keeps its trailing zeros and always uses a full stop.
        write_scientific(
            out,
            v,
            settings.scientific_precision.min(MAX_PRECISION) as usize,
        );
        return;
    }
    let start = out.len();
    if v.is_nan() {
        write_nan(out, prec.decimals);
    } else {
        write_fixed(out, v, prec.decimals);
        trim_fraction(out, start, prec.keep_trailing, prec.minimum);
        if settings.hide_leading_zeros {
            let i = start + usize::from(out[start..].starts_with('-'));
            if out[i..].starts_with("0.") {
                out.remove(i);
            }
        }
    }
    if !settings.decimal_point_is_full_stop
        && let Some(dot) = out[start..].find('.').map(|i| start + i)
    {
        out.replace_range(dot..=dot, ",");
    }
}

/// Fixed-point text with `decimals` places: the whole part is truncated, the fraction is
/// rounded after adding [`rounding_epsilon`] and carries into the whole part when it rounds to
/// one. A value that rounds to zero has no minus sign.
fn write_fixed(out: &mut String, v: f64, decimals: u32) {
    let d = decimals as usize;
    let a = v.abs();
    let mut whole = a.trunc();
    let mut frac = String::new();
    let _ = write!(frac, "{:.d$}", a - whole + rounding_epsilon(decimals));
    if !frac.starts_with('0') {
        whole += 1.0;
    }
    let digits = frac.get(2..).unwrap_or("");
    if v < 0.0 && (whole != 0.0 || digits.bytes().any(|b| b != b'0')) {
        out.push('-');
    }
    let _ = write!(out, "{whole:.0}");
    if d > 0 {
        out.push('.');
        out.push_str(digits);
    }
}

/// Hides trailing zeros down to `minimum` decimals (dropping the point when none remain).
fn trim_fraction(out: &mut String, start: usize, keep_trailing: bool, minimum: u32) {
    if keep_trailing {
        return;
    }
    let Some(dot) = out[start..].find('.').map(|i| start + i) else {
        return;
    };
    let min_end = dot + 1 + minimum as usize;
    let mut end = out.len();
    while end > min_end && out.as_bytes()[end - 1] == b'0' {
        end -= 1;
    }
    if end == dot + 1 {
        end = dot;
    }
    out.truncate(end);
}

/// Finest fraction of the fractional and architectural layouts: 1/128.
pub const FRACTION_RESOLUTION: u64 = 128;

/// Splits a non-negative value into its whole part and a fraction `num/den` of the layouts:
/// a remainder that rounds to a whole at 1/64 resolution carries into the whole part;
/// otherwise the remainder is counted in 128ths, rounded up when twice the leftover plus 1/256
/// reaches one, and reduced by powers of two (down to halves). `num` is 0 when there is no
/// fraction.
#[must_use]
pub fn split_fraction(a: f64) -> (u64, u64, u64) {
    let whole = a.floor();
    let r = a - whole;
    if (r * 64.0).round() >= 64.0 {
        return (whole as u64 + 1, 0, 1);
    }
    let scaled = r * FRACTION_RESOLUTION as f64;
    let mut num = scaled.floor() as u64;
    if 2.0 * (scaled - num as f64) + 1.0 / 256.0 >= 1.0 {
        num += 1;
    }
    let mut den = FRACTION_RESOLUTION;
    if num == den {
        return (whole as u64 + 1, 0, 1);
    }
    for _ in 0..6 {
        if num == 0 || !num.is_multiple_of(2) {
            break;
        }
        num /= 2;
        den /= 2;
    }
    (whole as u64, num, den)
}

/// The whole part the layouts print for a value that has no integer form (an infinity or a
/// NaN): the most negative 32-bit integer.
const NON_FINITE_WHOLE: &str = "-2147483648";

/// Appends ` num/den` (or `num/den` when nothing precedes it) when there is a fraction.
fn push_fraction(out: &mut String, start: usize, n: u64, d: u64) {
    if n != 0 {
        if out.len() > start {
            out.push(' ');
        }
        let _ = write!(out, "{n}/{d}");
    }
}

/// The fractional layout: `[-][whole][ num/den]`, `0` when neither part is printed. A minus
/// sign counts as printed text, so `-0.25` is `- 1/4`. Infinities and NaN print no number,
/// only the sign of a negative infinity.
fn write_fractional(out: &mut String, v: f64) {
    let start = out.len();
    if v < 0.0 {
        out.push('-');
    }
    if !v.is_finite() {
        return;
    }
    let (w, n, d) = split_fraction(v.abs());
    if w > 0 {
        let _ = write!(out, "{w}");
    }
    push_fraction(out, start, n, d);
    if w == 0 && n == 0 {
        out.push('0');
    }
}

/// The architectural layout of a length in inches: `[-]feet'` then, when the inches or a
/// fraction are non-zero or trailing zeros are shown, `-[inches] num/den"`. The inch count is
/// omitted when it is zero and trailing zeros are hidden.
fn write_architectural(out: &mut String, inches: f64, keep_trailing: bool) {
    if inches < 0.0 {
        out.push('-');
    }
    if !inches.is_finite() {
        // The feet and inch counts read as the most negative 32-bit integer; the fraction is
        // empty, and a zero-free inch count is shown only with trailing zeros.
        let _ = write!(out, "{NON_FINITE_WHOLE}'-");
        if keep_trailing {
            out.push_str(NON_FINITE_WHOLE);
        }
        out.push('"');
        return;
    }
    let a = inches.abs();
    let mut feet = (a / 12.0).floor() as u64;
    let (mut ins, n, d) = split_fraction(a - feet as f64 * 12.0);
    if ins >= 12 {
        feet = feet.saturating_add(ins / 12);
        ins %= 12;
    }
    let _ = write!(out, "{feet}'");
    if ins == 0 && n == 0 && !keep_trailing {
        return;
    }
    out.push('-');
    if ins != 0 || keep_trailing {
        let _ = write!(out, "{ins}");
    }
    if n != 0 {
        let _ = write!(out, " {n}/{d}");
    }
    out.push('"');
}

/// The degree mark of the degree-minute-second layout: the symbol, the abbreviation or the
/// name, per the settings.
fn degree_mark(settings: &DisplaySettings) -> &'static str {
    let deg = SimpleUnit::Degree;
    if settings.display_symbol {
        unit_display_symbol(deg).unwrap_or(deg.abbreviation())
    } else if settings.display_abbreviated {
        deg.abbreviation()
    } else {
        deg.name()
    }
}

/// The degree-minute-second layout at angular precision `p`: degrees with the degree mark,
/// then minutes (`p >= 1`), then seconds (`p >= 2`) with `p - 2` decimals (`p >= 3`). Values
/// are nudged by [`rounding_epsilon`] first; dropped seconds of 30 or more round the minutes
/// up, dropped minutes of 30 or more round the degrees up, and full minutes and seconds carry.
fn write_dms(out: &mut String, deg: f64, prec: Precision, settings: &DisplaySettings) {
    let p = prec.decimals;
    if !deg.is_finite() {
        write_dms_non_finite(out, deg, p, settings);
        return;
    }
    let x = deg + rounding_epsilon(p);
    let a = x.abs();
    let mut d = a.floor();
    let minutes = (a - d) * 60.0;
    let mut m = minutes.floor();
    let s = (minutes - m) * 60.0;
    let mut s_whole = s.floor();
    let mut s_frac = String::new();
    if p >= 3 {
        let digits = (p - 2) as usize;
        let _ = write!(s_frac, "{:.digits$}", s - s_whole);
        if !s_frac.starts_with('0') {
            s_whole += 1.0;
        }
        s_frac.replace_range(..1, "");
    } else if p == 2 {
        s_whole = (s + 0.5).floor();
    } else if s >= 30.0 {
        m += 1.0;
    }
    if s_whole >= 60.0 {
        s_whole -= 60.0;
        m += 1.0;
    }
    if p == 0 && m >= 30.0 {
        d += 1.0;
        m = 0.0;
    }
    if m >= 60.0 {
        m -= 60.0;
        d += 1.0;
    }
    if x < 0.0 {
        out.push('-');
    }
    let _ = write!(out, "{d:.0}{}", degree_mark(settings));
    if p >= 1 {
        let _ = write!(out, " {m:.0}'");
    }
    if p >= 2 {
        let _ = write!(out, " {s_whole:.0}");
        if !s_frac.is_empty() {
            let start = out.len();
            out.push_str(&s_frac);
            trim_fraction(out, start, prec.keep_trailing, 0);
            if !settings.decimal_point_is_full_stop
                && let Some(dot) = out[start..].find('.').map(|i| start + i)
            {
                out.replace_range(dot..=dot, ",");
            }
        }
        out.push('"');
    }
}

/// The degree-minute-second layout of an infinity or a NaN: every count reads as the most
/// negative 32-bit integer; with seconds decimals, the seconds read one higher followed by the
/// tail of the runtime's not-a-number text (`n` for a NaN, `an(ind)` for an infinity, whose
/// parts subtract to an indefinite NaN).
fn write_dms_non_finite(out: &mut String, deg: f64, p: u32, settings: &DisplaySettings) {
    if deg < 0.0 {
        out.push('-');
    }
    let _ = write!(out, "{NON_FINITE_WHOLE}{}", degree_mark(settings));
    if p >= 1 {
        let _ = write!(out, " {NON_FINITE_WHOLE}'");
    }
    if p == 2 {
        let _ = write!(out, " {NON_FINITE_WHOLE}\"");
    } else if p >= 3 {
        let point = if settings.decimal_point_is_full_stop {
            '.'
        } else {
            ','
        };
        let tail = if deg.is_nan() { "n" } else { "an(ind)" };
        let _ = write!(out, " -2147483647{point}{tail}\"");
    }
}
