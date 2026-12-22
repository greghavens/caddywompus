//! Value and unit display for the parameter unit system.
//!
//! All writers append to a caller-provided `String`, so a reused buffer formats without heap
//! allocation once it has grown.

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
}

impl Default for DisplaySettings {
    /// The default preferences. The field list and the 0..9 precision range are confirmed
    /// against the decoded reference, but no default values are recorded anywhere, so these
    /// values are the port's choice (UNCERTAIN.md item 9).
    fn default() -> Self {
        Self {
            general_precision: 3,
            angular_precision: 1,
            minimum_precision: 0,
            hide_trailing_zeros: false,
            hide_leading_zeros: false,
            scientific_notation: false,
            scientific_precision: 3,
            scientific_above_digits: 6,
            scientific_below_digits: 4,
            decimal_point_is_full_stop: true,
            degree_display: DegreeDisplay::Decimal,
            length_display: FootAndInchDisplay::Decimal,
            display_abbreviated: true,
            display_symbol: false,
        }
    }
}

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
/// precision. The call replaces only the general, trailing-minimum and minimum fields of a copy
/// of the display settings (field list in the registry), and angle values are shown with the
/// angular precision, so an explicit precision does not reach angle values (recorded proof:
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
        _ => None,
    }
}

/// Whether a unit text is written without the value-unit separator.
#[must_use]
pub fn unit_text_is_attached(text: &str) -> bool {
    matches!(text, "\"" | "°")
}

fn write_factor_named<W: core::fmt::Write>(out: &mut W, f: &UnitFactor) -> core::fmt::Result {
    if let Some(p) = f.prefix {
        out.write_str(p.long())?;
    }
    out.write_str(f.unit.name())?;
    let p = f.power.unsigned_abs();
    if p != 1 {
        write!(out, "^{p}")?;
    }
    Ok(())
}

fn write_named<W: core::fmt::Write>(u: &ComplexUnit, out: &mut W) -> core::fmt::Result {
    let mut first = true;
    for f in u.numerator() {
        if !first {
            out.write_str(CANONICAL_MULTIPLY)?;
        }
        write_factor_named(out, f)?;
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
        write_factor_named(out, f)?;
        first = false;
    }
    if den > 1 {
        out.write_char(')')?;
    }
    Ok(())
}

/// Appends the display text of a unit per the settings: the symbol (`"`) when symbols are on
/// and the unit has one, else the abbreviation (`in`) or the spelled-out name (`inch`).
pub fn write_unit_text(out: &mut String, unit: &ComplexUnit, settings: &DisplaySettings) {
    if settings.display_symbol
        && let Some(f) = unit.as_simple()
        && f.prefix.is_none()
        && let Some(sym) = unit_display_symbol(f.unit)
    {
        out.push_str(sym);
        return;
    }
    // Writing into a String cannot fail.
    let _ = if settings.display_abbreviated {
        unit.write_canonical(out)
    } else {
        write_named(unit, out)
    };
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
/// Parse errors of the unit string.
pub fn format_units(units: &str, out: &mut String) -> Result<(), UnitError> {
    let u = parse_unit(units)?;
    let _ = u.write_canonical(out);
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

    // Non-finite values have no degree-minute-second or fractional form; they are written as
    // plain numbers.
    let finite = v.is_finite();
    if finite
        && simple == Some(SimpleUnit::Degree)
        && settings.degree_display == DegreeDisplay::MinutesAndSeconds
    {
        write_dms(out, v, prec, settings);
        return;
    }
    if finite && matches!(simple, Some(SimpleUnit::Inch | SimpleUnit::Foot)) {
        match settings.length_display {
            FootAndInchDisplay::Decimal => {}
            FootAndInchDisplay::Fractional => {
                write_fractional(out, v, prec.decimals);
                append_units(out, unit, opts, settings);
                return;
            }
            FootAndInchDisplay::Architectural => {
                let inches = if simple == Some(SimpleUnit::Foot) {
                    v * 12.0
                } else {
                    v
                };
                write_architectural(out, inches, prec.decimals);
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
    if !opts.show_units || unit.is_unitless() {
        return;
    }
    let start = out.len();
    out.push_str(VALUE_UNIT_SEPARATOR);
    let text_start = out.len();
    write_unit_text(out, unit, settings);
    if unit_text_is_attached(&out[text_start..]) {
        out.replace_range(start..text_start, "");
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

/// Whether a value is shown in scientific notation under the settings. The threshold fields
/// (more whole digits than the "above" setting, or a value below `10^-below`) are confirmed
/// against the decoded reference, but the units-manager scientific layout was never recorded —
/// it is a different engine from the decoded number formatter — so the `E+06` rendering below
/// is the port's choice (UNCERTAIN.md item 11).
#[must_use]
pub fn uses_scientific(v: f64, settings: &DisplaySettings) -> bool {
    if !settings.scientific_notation || v == 0.0 || !v.is_finite() {
        return false;
    }
    let a = v.abs();
    let whole_digits = if a >= 1.0 {
        a.log10().floor() as i64 + 1
    } else {
        0
    };
    if whole_digits > i64::from(settings.scientific_above_digits) {
        return true;
    }
    // Thresholds beyond the double range behave like the largest meaningful one.
    let below = settings.scientific_below_digits.min(400) as i32;
    a < 1.0 && a < 10f64.powi(-below)
}

fn write_number(out: &mut String, v: f64, prec: Precision, settings: &DisplaySettings) {
    let start = out.len();
    if uses_scientific(v, settings) {
        let p = settings.scientific_precision.min(MAX_PRECISION) as usize;
        let _ = write!(out, "{v:.p$e}");
        // Rust writes `1.235e6`; rewrite the exponent as `E+06`.
        if let Some(epos) = out[start..].find('e').map(|i| start + i) {
            let exp: i32 = out[epos + 1..].parse().unwrap_or(0);
            out.truncate(epos);
            trim_fraction(out, start, prec.keep_trailing, prec.minimum.min(p as u32));
            let _ = write!(
                out,
                "E{}{:02}",
                if exp < 0 { '-' } else { '+' },
                exp.unsigned_abs()
            );
        }
    } else {
        let d = prec.decimals as usize;
        let _ = write!(out, "{v:.d$}");
        trim_fraction(out, start, prec.keep_trailing, prec.minimum);
    }
    finish_number(out, start, settings);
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

/// Drops a minus sign on a value that rounded to zero, applies the leading-zero and decimal
/// point preferences.
fn finish_number(out: &mut String, start: usize, settings: &DisplaySettings) {
    let s = &out[start..];
    if s.starts_with('-') && s[1..].bytes().all(|b| b == b'0' || b == b'.') {
        out.remove(start);
    }
    if settings.hide_leading_zeros {
        let neg = out[start..].starts_with('-');
        let i = start + usize::from(neg);
        if out[i..].starts_with("0.") {
            out.remove(i);
        }
    }
    if !settings.decimal_point_is_full_stop
        && let Some(dot) = out[start..].find('.').map(|i| start + i)
    {
        out.replace_range(dot..=dot, ",");
    }
}

/// Denominator of fractional displays for a precision: `2^precision`.
#[inline]
#[must_use]
pub const fn fraction_denominator(precision: u32) -> u64 {
    1u64 << if precision > MAX_PRECISION {
        MAX_PRECISION
    } else {
        precision
    }
}

fn split_fraction(a: f64, den: u64) -> (u64, u64, u64) {
    let s = a * den as f64;
    let total = s.round().max(0.0) as u64;
    let (whole, num) = (total / den, total % den);
    if num == 0 {
        return (whole, 0, 1);
    }
    let mut g = num;
    let mut b = den;
    while b != 0 {
        (g, b) = (b, g % b);
    }
    (whole, num / g, den / g)
}

fn write_mixed(out: &mut String, whole: u64, num: u64, den: u64) {
    if num == 0 {
        let _ = write!(out, "{whole}");
    } else if whole == 0 {
        let _ = write!(out, "{num}/{den}");
    } else {
        let _ = write!(out, "{whole} {num}/{den}");
    }
}

fn write_fractional(out: &mut String, v: f64, precision: u32) {
    let (w, n, d) = split_fraction(v.abs(), fraction_denominator(precision));
    if v < 0.0 && (w != 0 || n != 0) {
        out.push('-');
    }
    write_mixed(out, w, n, d);
}

fn write_architectural(out: &mut String, inches: f64, precision: u32) {
    let den = fraction_denominator(precision);
    let (w, n, d) = split_fraction(inches.abs(), den);
    if inches < 0.0 && (w != 0 || n != 0) {
        out.push('-');
    }
    let feet = w / 12;
    let rest = w % 12;
    let _ = write!(out, "{feet}' ");
    write_mixed(out, rest, n, d);
    out.push('"');
}

fn write_dms(out: &mut String, deg: f64, prec: Precision, settings: &DisplaySettings) {
    let neg = deg < 0.0;
    let a = deg.abs();
    let scale = 10f64.powi(prec.decimals as i32);
    let mut d = a.floor();
    let mut m = ((a - d) * 60.0).floor();
    let mut s = ((a - d) * 60.0 - m) * 60.0;
    if (s * scale).round() / scale >= 60.0 {
        s = 0.0;
        m += 1.0;
    }
    if m >= 60.0 {
        m -= 60.0;
        d += 1.0;
    }
    if neg {
        out.push('-');
    }
    let _ = write!(out, "{}° {}' ", d as u64, m as u64);
    write_number(out, s, prec, settings);
    out.push('"');
}
