//! Value formatter and parser of the material engine.
//!
//! A [`UnitsFormatter`] carries number punctuation, the numeric format and precision, per-group
//! default units, per-unit default symbols and per-symbol display/parse string overrides. The
//! punctuation does not come from the locale: every formatter starts from the same fixed
//! defaults whatever locale name it is created with.

use core::fmt::Write as _;
use std::sync::OnceLock;

use super::converter::{ErrorCode, find_converter};
use super::ids::{GroupId, SymbolId, is_group, is_unit};
use super::number::{
    NumberFormat, NumberStyle, RAW_CAPACITY, StackBuf, c_printf, format_uses_grouping, post_process,
};
use super::patterns::{self, Pattern};
use super::{DIMENSIONLESS_TAG, DimTag, symbol_rows, unit, unit_index, unit_rows};

/// Bit 0 of the formatting flags: render with zero decimals instead of the formatter's
/// precision.
pub const FLAG_ZERO_PRECISION: u32 = 1;

/// Text placed between a formatted number and its unit symbol, except for the symbols listed
/// in [`ATTACHED_SYMBOLS`].
pub const VALUE_SYMBOL_SEPARATOR: &str = " ";

/// Symbols written directly after the number, as `(unit id, symbol kind)`: the inch, foot,
/// minute and second marks, the degree sign, the one-letter grad and radian, the arc minute
/// and second marks, the degree-sign temperatures and temperature rates, and the empty
/// unitless symbol.
pub const ATTACHED_SYMBOLS: [(u32, u32); 23] = [
    (0x1001, 1),
    (0x2016, 4),
    (0x2017, 3),
    (0x2018, 3),
    (0x2019, 3),
    (0x201a, 3),
    (0x201b, 3),
    (0x201c, 3),
    (0x8001, 4),
    (0x8002, 2),
    (0x8004, 3),
    (0x8008, 5),
    (0x8009, 3),
    (0x2a002, 2),
    (0x2a002, 4),
    (0x2a003, 2),
    (0x2a003, 4),
    (0x2a004, 2),
    (0x2a004, 3),
    (0x2b001, 2),
    (0x2b002, 2),
    (0x2c001, 4),
    (0x2c016, 3),
];

/// Whether a catalog symbol is written without the value-symbol separator.
#[must_use]
pub fn symbol_is_attached(symbol: SymbolId) -> bool {
    ATTACHED_SYMBOLS.contains(&(symbol & 0xfffff, symbol >> 20))
}

/// Maximum number of parse symbols one input may produce.
const MAX_TOKENS: usize = 64;

/// The fixed defaults every formatter starts from.
pub mod defaults {
    /// Positive sign (empty).
    pub const POSITIVE_SIGN: &str = "";
    /// Negative sign.
    pub const NEGATIVE_SIGN: &str = "-";
    /// Group separator.
    pub const GROUP_SEPARATOR: &str = ",";
    /// Decimal separator.
    pub const DECIMAL_SEPARATOR: &str = ".";
    /// Numeric format.
    pub const NUMERIC_FORMAT: super::NumberFormat = super::NumberFormat::Number;
    /// Decimal precision.
    pub const DECIMAL_PRECISION: u32 = 2;
    /// Group sizes.
    pub const GROUP_SIZES: [u32; 1] = [3];
    /// Native digits.
    pub const NATIVE_DIGITS: [char; 10] = ['0', '1', '2', '3', '4', '5', '6', '7', '8', '9'];
    /// Two-digit exponents allowed.
    pub const ALLOW_TWO_DIGIT_EXPONENT: bool = true;
    /// Positive sign written in numbers.
    pub const INCLUDE_POSITIVE_SIGN_IN_NUMBER: bool = true;
    /// Negative sign written in numbers.
    pub const INCLUDE_NEGATIVE_SIGN_IN_NUMBER: bool = true;
    /// Positive sign written in exponents.
    pub const INCLUDE_POSITIVE_SIGN_IN_EXPONENT: bool = false;
    /// Negative sign written in exponents.
    pub const INCLUDE_NEGATIVE_SIGN_IN_EXPONENT: bool = true;
}

/// Formats and parses values of the material engine's units.
#[derive(Debug, Clone)]
pub struct UnitsFormatter {
    locale: String,
    positive_sign: String,
    negative_sign: String,
    group_separator: String,
    decimal_separator: String,
    numeric_format: NumberFormat,
    decimal_precision: u32,
    group_sizes: Vec<u32>,
    native_digits: [char; 10],
    allow_two_digit_exponent: bool,
    include_positive_sign_in_number: bool,
    include_negative_sign_in_number: bool,
    include_positive_sign_in_exponent: bool,
    include_negative_sign_in_exponent: bool,
    default_units: Vec<(GroupId, u32)>,
    default_symbols: Vec<(u32, SymbolId)>,
    formatting_strings: Vec<(SymbolId, String)>,
    parsing_strings: Vec<(SymbolId, String)>,
}

impl Default for UnitsFormatter {
    fn default() -> Self {
        Self::new("en-US")
    }
}

macro_rules! accessors {
    ($( $(#[$m:meta])* $get:ident, $set:ident : $field:ident ),* $(,)?) => {
        $(
            $(#[$m])*
            #[inline]
            #[must_use]
            pub fn $get(&self) -> bool {
                self.$field
            }

            #[doc = concat!("Sets the flag read by [`", stringify!($get), "`](Self::", stringify!($get), ").")]
            #[inline]
            pub fn $set(&mut self, value: bool) {
                self.$field = value;
            }
        )*
    };
}

impl UnitsFormatter {
    /// Creates a formatter. The locale name selects symbol translations only; number
    /// punctuation always starts from the fixed [`defaults`]. Only en-US symbol texts are built
    /// in, so every locale currently uses them.
    #[must_use]
    pub fn new(locale: &str) -> Self {
        Self {
            locale: locale.to_owned(),
            positive_sign: defaults::POSITIVE_SIGN.to_owned(),
            negative_sign: defaults::NEGATIVE_SIGN.to_owned(),
            group_separator: defaults::GROUP_SEPARATOR.to_owned(),
            decimal_separator: defaults::DECIMAL_SEPARATOR.to_owned(),
            numeric_format: defaults::NUMERIC_FORMAT,
            decimal_precision: defaults::DECIMAL_PRECISION,
            group_sizes: defaults::GROUP_SIZES.to_vec(),
            native_digits: defaults::NATIVE_DIGITS,
            allow_two_digit_exponent: defaults::ALLOW_TWO_DIGIT_EXPONENT,
            include_positive_sign_in_number: defaults::INCLUDE_POSITIVE_SIGN_IN_NUMBER,
            include_negative_sign_in_number: defaults::INCLUDE_NEGATIVE_SIGN_IN_NUMBER,
            include_positive_sign_in_exponent: defaults::INCLUDE_POSITIVE_SIGN_IN_EXPONENT,
            include_negative_sign_in_exponent: defaults::INCLUDE_NEGATIVE_SIGN_IN_EXPONENT,
            default_units: Vec::new(),
            default_symbols: Vec::new(),
            formatting_strings: Vec::new(),
            parsing_strings: Vec::new(),
        }
    }

    /// The locale name the formatter was created with.
    #[must_use]
    pub fn locale(&self) -> &str {
        &self.locale
    }

    /// Positive sign text.
    #[must_use]
    pub fn positive_sign(&self) -> &str {
        &self.positive_sign
    }
    /// Sets the positive sign text.
    pub fn set_positive_sign(&mut self, s: &str) {
        s.clone_into(&mut self.positive_sign);
    }
    /// Negative sign text.
    #[must_use]
    pub fn negative_sign(&self) -> &str {
        &self.negative_sign
    }
    /// Sets the negative sign text.
    pub fn set_negative_sign(&mut self, s: &str) {
        s.clone_into(&mut self.negative_sign);
    }
    /// Decimal separator.
    #[must_use]
    pub fn number_decimal_separator(&self) -> &str {
        &self.decimal_separator
    }
    /// Sets the decimal separator.
    pub fn set_number_decimal_separator(&mut self, s: &str) {
        s.clone_into(&mut self.decimal_separator);
    }
    /// Group separator.
    #[must_use]
    pub fn number_group_separator(&self) -> &str {
        &self.group_separator
    }
    /// Sets the group separator.
    pub fn set_number_group_separator(&mut self, s: &str) {
        s.clone_into(&mut self.group_separator);
    }
    /// Group sizes, from the decimal point leftward; the last size repeats.
    #[must_use]
    pub fn number_group_sizes(&self) -> &[u32] {
        &self.group_sizes
    }
    /// Sets the group sizes.
    pub fn set_number_group_sizes(&mut self, sizes: &[u32]) {
        self.group_sizes.clear();
        self.group_sizes.extend_from_slice(sizes);
    }
    /// Numeric format.
    #[must_use]
    pub fn numeric_format(&self) -> NumberFormat {
        self.numeric_format
    }
    /// Sets the numeric format.
    pub fn set_numeric_format(&mut self, f: NumberFormat) {
        self.numeric_format = f;
    }
    /// Decimal precision.
    #[must_use]
    pub fn number_decimal_precision(&self) -> u32 {
        self.decimal_precision
    }
    /// Sets the decimal precision.
    pub fn set_number_decimal_precision(&mut self, p: u32) {
        self.decimal_precision = p;
    }
    /// Native digits `0` to `9`.
    #[must_use]
    pub fn native_digits(&self) -> [char; 10] {
        self.native_digits
    }
    /// Sets the native digits.
    pub fn set_native_digits(&mut self, digits: [char; 10]) {
        self.native_digits = digits;
    }

    accessors! {
        /// Whether two-digit exponents are allowed (else exponents are padded to three digits).
        allow_two_digit_exponent, set_allow_two_digit_exponent: allow_two_digit_exponent,
        /// Whether the positive sign is written in front of positive numbers.
        include_positive_sign_in_number, set_include_positive_sign_in_number: include_positive_sign_in_number,
        /// Whether the negative sign is written in front of negative numbers.
        include_negative_sign_in_number, set_include_negative_sign_in_number: include_negative_sign_in_number,
        /// Whether the positive sign is written in front of positive exponents.
        include_positive_sign_in_exponent, set_include_positive_sign_in_exponent: include_positive_sign_in_exponent,
        /// Whether the negative sign is written in front of negative exponents.
        include_negative_sign_in_exponent, set_include_negative_sign_in_exponent: include_negative_sign_in_exponent,
    }

    /// The default unit set for a group, if any.
    #[must_use]
    pub fn default_unit(&self, group: GroupId) -> Option<u32> {
        self.default_units
            .iter()
            .find(|(g, _)| *g == group)
            .map(|&(_, u)| u)
    }

    /// Sets the default unit of a group (used for bare numbers).
    pub fn set_default_unit(&mut self, group: GroupId, unit_id: u32) {
        match self.default_units.iter_mut().find(|(g, _)| *g == group) {
            Some(e) => e.1 = unit_id,
            None => self.default_units.push((group, unit_id)),
        }
    }

    /// The default symbol set for a unit, if any.
    #[must_use]
    pub fn default_symbol(&self, unit_id: u32) -> Option<SymbolId> {
        self.default_symbols
            .iter()
            .find(|(u, _)| *u == unit_id)
            .map(|&(_, s)| s)
    }

    /// Sets the default symbol of a unit (used for display and for bare numbers).
    pub fn set_default_symbol(&mut self, unit_id: u32, symbol: SymbolId) {
        match self.default_symbols.iter_mut().find(|(u, _)| *u == unit_id) {
            Some(e) => e.1 = symbol,
            None => self.default_symbols.push((unit_id, symbol)),
        }
    }

    /// The display override of a symbol.
    ///
    /// # Errors
    /// [`ErrorCode::NotFound`] when no override is set for the symbol; the catalog text is
    /// never returned here.
    pub fn symbol_formatting_string(&self, symbol: SymbolId) -> Result<&str, ErrorCode> {
        self.formatting_strings
            .iter()
            .find(|(id, _)| *id == symbol)
            .map(|(_, s)| s.as_str())
            .ok_or(ErrorCode::NotFound)
    }

    /// Overrides the display string of a symbol.
    pub fn set_symbol_formatting_string(&mut self, symbol: SymbolId, text: &str) {
        set_override(&mut self.formatting_strings, symbol, text);
    }

    /// The parse override of a symbol.
    ///
    /// # Errors
    /// [`ErrorCode::NotFound`] when no override is set for the symbol; the catalog text is
    /// never returned here.
    pub fn symbol_parsing_string(&self, symbol: SymbolId) -> Result<&str, ErrorCode> {
        self.parsing_strings
            .iter()
            .find(|(id, _)| *id == symbol)
            .map(|(_, s)| s.as_str())
            .ok_or(ErrorCode::NotFound)
    }

    /// Adds a parse string for a symbol. The catalog text keeps parsing as the symbol too.
    pub fn set_symbol_parsing_string(&mut self, symbol: SymbolId, text: &str) {
        set_override(&mut self.parsing_strings, symbol, text);
    }

    fn style(&self, format: NumberFormat) -> NumberStyle<'_> {
        NumberStyle {
            positive_sign: &self.positive_sign,
            negative_sign: &self.negative_sign,
            group_separator: &self.group_separator,
            decimal_separator: &self.decimal_separator,
            group_sizes: &self.group_sizes,
            native_digits: &self.native_digits,
            allow_two_digit_exponent: self.allow_two_digit_exponent,
            include_positive_sign_in_number: self.include_positive_sign_in_number,
            include_negative_sign_in_number: self.include_negative_sign_in_number,
            include_positive_sign_in_exponent: self.include_positive_sign_in_exponent,
            include_negative_sign_in_exponent: self.include_negative_sign_in_exponent,
            grouping: format_uses_grouping(format),
        }
    }

    /// Formats a bare number with the formatter's numeric format and precision, appending to
    /// `out`. A negative zero is formatted as +0. Bit 0 of `flags`
    /// ([`FLAG_ZERO_PRECISION`]) forces zero decimals.
    ///
    /// # Errors
    /// [`ErrorCode::ParseFailure`] when the rendering does not fit the internal buffer.
    pub fn format_number(&self, value: f64, flags: u32, out: &mut String) -> Result<(), ErrorCode> {
        self.format_number_as(value, self.numeric_format, flags, out)
    }

    /// [`format_number`](Self::format_number) into a caller buffer. Returns the number of bytes
    /// written, or `None` (the reference -1) when `buf` is shorter than the rendering plus one.
    #[must_use]
    pub fn format_number_bounded(&self, value: f64, flags: u32, buf: &mut [u8]) -> Option<usize> {
        let mut w = SliceWriter { buf, len: 0 };
        self.write_number(&mut w, value, self.numeric_format, flags)
            .ok()?;
        let n = w.len;
        // `SliceWriter` always leaves room for the terminator.
        w.buf[n] = 0;
        Some(n)
    }

    fn format_number_as(
        &self,
        value: f64,
        format: NumberFormat,
        flags: u32,
        out: &mut String,
    ) -> Result<(), ErrorCode> {
        self.write_number(out, value, format, flags)
            .map_err(|_| ErrorCode::ParseFailure)
    }

    fn precision(&self, flags: u32) -> u32 {
        if flags & FLAG_ZERO_PRECISION != 0 {
            0
        } else {
            self.decimal_precision
        }
    }

    fn write_number<W: core::fmt::Write>(
        &self,
        out: &mut W,
        value: f64,
        format: NumberFormat,
        flags: u32,
    ) -> core::fmt::Result {
        self.write_number_p(out, value, format, self.precision(flags))
    }

    /// Writes `value` in `format` at `precision` decimals (the fraction format reads the
    /// precision as the power of two of its denominator). A negative zero is written as +0.
    fn write_number_p<W: core::fmt::Write>(
        &self,
        out: &mut W,
        value: f64,
        format: NumberFormat,
        precision: u32,
    ) -> core::fmt::Result {
        let v = if value == 0.0 { 0.0 } else { value };
        let Some(letter) = format.conversion_letter() else {
            let den = 2f64.powi(precision as i32);
            return self.write_fraction(
                out,
                away_from_zero(v, 0.5 / den),
                den,
                " ",
                "",
                NumberFormat::Number,
            );
        };
        let mut raw = StackBuf::<RAW_CAPACITY>::new();
        c_printf(&mut raw, v, letter, precision as usize)?;
        post_process(out, raw.as_str(), &self.style(format))
    }

    /// Writes a whole number of a mixed layout in the current numeric format with no decimals;
    /// `negative_zero` writes a zero as `-0`.
    fn write_whole<W: core::fmt::Write>(
        &self,
        out: &mut W,
        x: f64,
        negative_zero: bool,
    ) -> core::fmt::Result {
        if negative_zero && x == 0.0 {
            out.write_str(&self.negative_sign)?;
        }
        self.write_number_p(out, x, self.numeric_format, 0)
    }

    /// Writes an already shifted value as `whole sep num/den` followed by `mark`: the whole
    /// part is truncated and the numerator truncated to sixteenths (or whatever `den` is), then
    /// reduced by powers of two. A whole-only value is written as the whole number and `mark`;
    /// a value below one has no whole part and carries its sign on the numerator.
    fn write_fraction<W: core::fmt::Write>(
        &self,
        out: &mut W,
        v: f64,
        den: f64,
        sep: &str,
        mark: &str,
        whole_format: NumberFormat,
    ) -> core::fmt::Result {
        let whole = v.trunc();
        let mut num = ((v - whole) * den).trunc();
        let mut den = den;
        if num == 0.0 || whole != 0.0 {
            self.write_number_p(out, whole, whole_format, 0)?;
            if num == 0.0 {
                return out.write_str(mark);
            }
            out.write_str(sep)?;
        }
        if whole < 0.0 && num < 0.0 {
            num = -num;
        }
        while num % 2.0 == 0.0 && den > 1.0 {
            num /= 2.0;
            den /= 2.0;
        }
        self.write_number_p(out, num, NumberFormat::Number, 0)?;
        out.write_char('/')?;
        self.write_number_p(out, den, NumberFormat::Number, 0)?;
        out.write_str(mark)
    }

    /// Formats `value` (expressed in `unit_id`) with the unit's symbol, appending to `out`.
    ///
    /// The symbol is the unit's default symbol if set, else symbol kind 1 (the unit's long
    /// name). A user formatting override is written literally right after the number. A
    /// catalog symbol is written after one space, or directly after the number when it is one
    /// of the [`ATTACHED_SYMBOLS`]. Pattern symbols (feet-inch, degree-minute-second,
    /// bearings) render the value in their own layout.
    ///
    /// # Errors
    /// [`ErrorCode::NotFound`] for an unknown unit; [`ErrorCode::ParseFailure`] when the
    /// rendering does not fit.
    pub fn format(
        &self,
        value: f64,
        unit_id: u32,
        flags: u32,
        out: &mut String,
    ) -> Result<(), ErrorCode> {
        let base = unit_id & 0xfffff;
        let info = unit(base).ok_or(ErrorCode::NotFound)?;
        let symbol = self.default_symbol(base).unwrap_or((1 << 20) | base);
        if let Ok(text) = self.symbol_formatting_string(symbol) {
            self.format_number(value, flags, out)?;
            out.push_str(text);
            return Ok(());
        }
        let text = super::symbol_text(symbol).map_or(info.global_name(), |t| t.as_str());
        if let Some(p) = Pattern::from_text(text) {
            return self
                .write_pattern(out, value, p, info.global_name(), flags)
                .map_err(|_| ErrorCode::ParseFailure);
        }
        self.format_number(value, flags, out)?;
        if !symbol_is_attached(symbol) {
            out.push_str(VALUE_SYMBOL_SEPARATOR);
        }
        out.push_str(text);
        Ok(())
    }

    fn write_pattern<W: core::fmt::Write>(
        &self,
        out: &mut W,
        value: f64,
        p: Pattern,
        unit_name: &str,
        flags: u32,
    ) -> core::fmt::Result {
        let precision = self.precision(flags);
        match p {
            Pattern::PrimeDouble => {
                self.write_feet_inch(out, value, unit_name, true, false, false, precision)
            }
            Pattern::PrimeDashDouble => {
                self.write_feet_inch(out, value, unit_name, true, true, false, precision)
            }
            Pattern::PrimeFraction => {
                self.write_feet_inch(out, value, unit_name, true, false, true, precision)
            }
            Pattern::PrimeDashFraction => {
                self.write_feet_inch(out, value, unit_name, true, true, true, precision)
            }
            Pattern::Fraction => {
                self.write_feet_inch(out, value, unit_name, false, false, true, precision)
            }
            Pattern::DashFraction => {
                self.write_feet_inch(out, value, unit_name, false, true, true, precision)
            }
            Pattern::DegreeMinuteSecond => self.write_dms(out, value, '°', precision),
            Pattern::DegreeLetter => self.write_dms(out, value, 'd', precision),
            Pattern::Bearing => {
                let mut a = value % 360.0;
                if a > 180.0 {
                    a -= 360.0;
                } else if a <= -180.0 {
                    a += 360.0;
                }
                #[allow(clippy::float_cmp)]
                let exact = if a == 0.0 {
                    Some("E")
                } else if a == 90.0 {
                    Some("N")
                } else if a == -90.0 {
                    Some("S")
                } else if a == 180.0 {
                    Some("W")
                } else {
                    None
                };
                if let Some(e) = exact {
                    return out.write_str(e);
                }
                let (prefix, angle, suffix) = if a > 0.0 && a < 90.0 {
                    ("N ", 90.0 - a, " E")
                } else if a > 90.0 && a < 180.0 {
                    ("N ", a - 90.0, " W")
                } else if a > -90.0 && a < 0.0 {
                    ("S ", a + 90.0, " E")
                } else {
                    ("S ", -90.0 - a, " W")
                };
                out.write_str(prefix)?;
                self.write_dms(out, angle, '°', precision)?;
                out.write_str(suffix)
            }
        }
    }

    /// The feet-inch layouts (minutes-seconds for a time value): an optional major part
    /// followed by a prime and an optional dash, then the minor part as a decimal or a
    /// fraction, closed by a double prime. Nothing carries from the minor into the major part.
    #[allow(clippy::too_many_arguments)]
    fn write_feet_inch<W: core::fmt::Write>(
        &self,
        out: &mut W,
        value: f64,
        unit_name: &str,
        feet: bool,
        dash: bool,
        fraction: bool,
        precision: u32,
    ) -> core::fmt::Result {
        let den = 2f64.powi(precision as i32);
        let v = if fraction {
            away_from_zero(value, 0.5 / den)
        } else {
            away_from_zero(value, rounding_nudge(precision))
        };
        let rem = if feet {
            let per = patterns::minor_per_major(unit_name == "Inch");
            let major = (v / per).trunc();
            self.write_whole(out, major, v < 0.0)?;
            out.write_char('\'')?;
            if dash {
                out.write_char('-')?;
            }
            (v - major * per).abs()
        } else {
            v
        };
        if !fraction {
            self.write_number_p(out, rem, self.numeric_format, precision)?;
            return out.write_char('"');
        }
        self.write_fraction(
            out,
            rem,
            den,
            if dash { "-" } else { " " },
            "\"",
            self.numeric_format,
        )
    }

    /// The degree-minute-second layout. Precision 0 shows whole degrees, 1 and 2 add whole
    /// minutes, 3 and 4 add whole seconds, and from 5 on the seconds carry `precision - 4`
    /// decimals. Each dropped part rounds half up into the part before it.
    fn write_dms<W: core::fmt::Write>(
        &self,
        out: &mut W,
        value: f64,
        mark: char,
        precision: u32,
    ) -> core::fmt::Result {
        let a = away_from_zero(value, rounding_nudge(precision));
        let mut deg = a.trunc();
        let minutes = (a - deg).abs() * 60.0;
        let mut m = minutes.floor();
        let mut s = (minutes - m) * 60.0;
        let seconds_precision = precision.saturating_sub(4);
        match precision {
            0 => {
                if m >= 30.0 {
                    deg += 1.0;
                }
            }
            1 | 2 => {
                if s >= 30.0 {
                    m += 1.0;
                }
            }
            3 | 4 => {
                s = if s.fract() >= 0.5 {
                    s.floor() + 1.0
                } else {
                    s.floor()
                }
            }
            _ => {
                let scale = 10f64.powi(seconds_precision as i32);
                s = (s * scale + 0.5).floor() / scale;
            }
        }
        if s >= 60.0 {
            s -= 60.0;
            m += 1.0;
        }
        if m >= 60.0 {
            m -= 60.0;
            deg += 1.0;
        }
        self.write_whole(out, deg, a < 0.0)?;
        out.write_char(mark)?;
        if precision == 0 {
            return Ok(());
        }
        self.write_number_p(out, m, self.numeric_format, 0)?;
        out.write_char('\'')?;
        if precision <= 2 {
            return Ok(());
        }
        self.write_number_p(out, s, self.numeric_format, seconds_precision)?;
        out.write_char('"')
    }

    /// Parses `text` as a quantity and returns it in `unit_id`.
    ///
    /// The text is split into numbers and symbols, then read in one of three shapes: a
    /// feet-inch, minute-second or degree-minute-second value written with the fixed marks
    /// (with an optional surveyor bearing for an angle target), a number followed by a unit
    /// expression, or a number alone. Separate `number unit` parts are never added together.
    ///
    /// # Errors
    /// [`ErrorCode::ParseFailure`] for any failure (including an unknown target unit).
    pub fn parse(&self, text: &str, unit_id: u32) -> Result<f64, ErrorCode> {
        let conv = find_converter(unit_id).ok_or(ErrorCode::ParseFailure)?;
        let tag = *conv.tag();
        let si = self
            .parse_core(text, &tag, unit_id & 0xff000)
            .map_err(|()| ErrorCode::ParseFailure)?;
        conv.convert_to(si, &tag)
            .map_err(|_| ErrorCode::ParseFailure)
    }

    /// Parses `text` against a raw dimension tag and returns the SI value. A bare number takes
    /// its group from [`find_unit_group`](super::find_unit_group) on the tag.
    ///
    /// # Errors
    /// [`ErrorCode::ParseFailure`] for any failure.
    pub fn parse_si(&self, text: &str, tag: &DimTag) -> Result<f64, ErrorCode> {
        self.parse_core(text, tag, super::find_unit_group(tag))
            .map_err(|()| ErrorCode::ParseFailure)
    }

    /// The symbol parser. Returns the SI value.
    fn parse_core(&self, text: &str, tag: &DimTag, group: GroupId) -> Result<f64, ()> {
        let mut raw = TokBuf::new();
        self.tokenize(text, tag, &mut raw)?;
        if raw.is_empty() {
            return Err(());
        }
        let angle = *tag == DIMENSIONLESS_TAG;

        // The compass letters of a surveyor bearing (angle targets only).
        let mut bearing: Option<(bool, bool)> = None;
        if angle {
            match raw.last() {
                Some(Tok::Letter('N')) => return Ok(arc_seconds_to_si(QUARTER_TURN_SECONDS)),
                Some(Tok::Letter('S')) => return Ok(arc_seconds_to_si(-QUARTER_TURN_SECONDS)),
                _ => {}
            }
            if raw.len() == 1 {
                match raw.last() {
                    Some(Tok::Letter('E')) => return Ok(0.0),
                    Some(Tok::Letter('W')) => {
                        return Ok(arc_seconds_to_si(2.0 * QUARTER_TURN_SECONDS));
                    }
                    _ => {}
                }
            }
            let mut north = false;
            if let Some(i) = raw.position(|t| matches!(t, Tok::Letter('N' | 'S'))) {
                north = matches!(raw.get(i), Some(Tok::Letter('N')));
                raw.remove(i);
                if !matches!(raw.last(), Some(Tok::Letter('E' | 'W'))) {
                    return Err(());
                }
            }
            if let Some(Tok::Letter(c @ ('E' | 'W'))) = raw.last() {
                bearing = Some((c == 'E', north));
                raw.pop();
            }
            if raw
                .position(|t| matches!(t, Tok::Letter('N' | 'S' | 'E' | 'W')))
                .is_some()
            {
                return Err(());
            }
        }

        // Letters become units or the degree mark by target; a space between two unit
        // operands multiplies, any other space is dropped.
        let mut toks = TokBuf::new();
        for i in 0..raw.len() {
            let t = match raw.get(i) {
                Some(Tok::Letter(c)) => letter_token(c, angle)?,
                Some(Tok::Space) => {
                    let left = toks.left_operand();
                    let right = matches!(raw.get(i + 1), Some(Tok::Unit(_) | Tok::LParen));
                    if !(left && right) {
                        continue;
                    }
                    Tok::Mul
                }
                Some(Tok::Dash)
                    if matches!(toks.last(), Some(Tok::Prime))
                        && matches!(raw.get(i + 1), Some(Tok::Number(_))) =>
                {
                    continue;
                }
                Some(t) => t,
                None => return Err(()),
            };
            toks.push(t)?;
        }

        let has_marks = toks
            .position(|t| matches!(t, Tok::Degree | Tok::Prime | Tok::DoublePrime))
            .is_some();
        if has_marks || bearing.is_some() {
            let kind = if angle {
                MarkKind::Angle
            } else if group == LENGTH_GROUP {
                MarkKind::Length
            } else if group == TIME_GROUP {
                MarkKind::Time
            } else {
                return Err(());
            };
            let minor = read_marks(&mut toks, kind)?;
            let Some((east, north)) = bearing else {
                return Ok(minor * kind.minor_factor());
            };
            if !(0.0..=QUARTER_TURN_SECONDS).contains(&minor) {
                return Err(());
            }
            let q = QUARTER_TURN_SECONDS;
            let s = match (east, north) {
                (true, true) => q - minor,
                (true, false) => minor - q,
                (false, true) => minor + q,
                (false, false) => -q - minor,
            };
            return Ok(arc_seconds_to_si(s));
        }

        if toks.position(|t| matches!(t, Tok::Dash)).is_some() {
            return Err(());
        }
        let first_unit = toks.position(|t| matches!(t, Tok::Unit(_) | Tok::LParen));
        let Some(u) = first_unit else {
            // A number alone takes the default symbol; a fraction or mixed number is read in
            // the SI unit of the target dimension.
            if let (1, Some(Tok::Number(n))) = (toks.len(), toks.get(0)) {
                return self.parse_bare_number(n.value, tag, group);
            }
            return read_amount(toks.slice(0, toks.len()));
        };
        let amount = read_amount(toks.slice(0, u))?;
        let mut c = Cursor {
            toks: toks.slice(u, toks.len()),
            pos: 0,
        };
        let unit = read_unit_expr(&mut c)?;
        if c.pos != c.toks.len() || unit.tag != widen(tag) {
            return Err(());
        }
        Ok(match unit.lone.map(|i| unit_rows()[i as usize]) {
            Some(row) => match row.offset {
                Some(o) => amount * row.factor + o,
                None => amount * row.factor,
            },
            None => amount * unit.factor,
        })
    }

    /// A lone number: the target group's default unit with its default symbol (else the
    /// unit's kind-1 symbol) is appended. An explicitly chosen default symbol must be a parse
    /// symbol.
    fn parse_bare_number(&self, v: f64, tag: &DimTag, group: GroupId) -> Result<f64, ()> {
        if group == 0 && *tag == DIMENSIONLESS_TAG {
            return Ok(v);
        }
        let unit_id = self.default_unit(group).unwrap_or(group | 1);
        let explicit = self.default_symbol(unit_id);
        let symbol = explicit.unwrap_or(unit_id | 0x10_0000);
        if explicit.is_some()
            && super::symbol_text(symbol).is_none()
            && self.symbol_parsing_string(symbol).is_err()
        {
            return Err(());
        }
        let row = unit_rows()[unit_index(symbol & 0xfffff).ok_or(())? as usize];
        if row.tag != *tag {
            return Err(());
        }
        Ok(match row.offset {
            Some(o) => v * row.factor + o,
            None => v * row.factor,
        })
    }

    /// Splits `text` into numbers and symbols. At each position a number is tried first, then
    /// the longest symbol; a fixed symbol wins over a catalog symbol of the same text.
    fn tokenize(&self, text: &str, tag: &DimTag, out: &mut TokBuf) -> Result<(), ()> {
        let mut i = 0usize;
        while i < text.len() {
            let rest = &text[i..];
            if let Some((len, n)) = self.lex_number(rest) {
                out.push(Tok::Number(n))?;
                i += len;
                continue;
            }
            let c = rest.chars().next().ok_or(())?;
            let fixed = fixed_symbol(c);
            let fixed_len = if fixed.is_some() { c.len_utf8() } else { 0 };
            match self.longest_unit(rest, tag) {
                Some((len, idx)) if len > fixed_len => {
                    out.push(Tok::Unit(idx))?;
                    i += len;
                }
                _ => {
                    out.push(fixed.ok_or(())?)?;
                    i += fixed_len;
                }
            }
        }
        Ok(())
    }

    /// A number at the start of `s`: an optional sign (only when digits follow),
    /// digits with group separators after the first digit, an optional decimal separator with
    /// digits, and an exponent letter with an optional sign, taken only when digits
    /// follow it.
    fn lex_number(&self, s: &str) -> Option<(usize, Num)> {
        let pos = self.positive_sign.as_str();
        let neg = self.negative_sign.as_str();
        let dec = self.decimal_separator.as_str();
        let grp = self.group_separator.as_str();
        let starts_digit = |r: &str| {
            r.chars()
                .next()
                .is_some_and(|c| self.digit_value(c).is_some())
        };
        let starts_number = |r: &str| {
            starts_digit(r)
                || (!dec.is_empty() && r.starts_with(dec) && starts_digit(&r[dec.len()..]))
        };
        let mut i = 0usize;
        let mut minus = false;
        if !neg.is_empty() && s.starts_with(neg) {
            if !starts_number(&s[neg.len()..]) {
                return None;
            }
            minus = true;
            i = neg.len();
        } else if !pos.is_empty() && s.starts_with(pos) {
            i = pos.len();
        }
        if !starts_number(&s[i..]) {
            return None;
        }
        let mut buf = StackBuf::<RAW_CAPACITY>::new();
        if minus {
            buf.write_char('-').ok()?;
        }
        let mut digits = 0usize;
        let mut point = false;
        loop {
            let rest = &s[i..];
            if let Some(c) = rest.chars().next()
                && let Some(d) = self.digit_value(c)
            {
                buf.write_char(char::from_digit(d, 10)?).ok()?;
                i += c.len_utf8();
                digits += 1;
            } else if !point && !dec.is_empty() && rest.starts_with(dec) {
                buf.write_char('.').ok()?;
                point = true;
                i += dec.len();
            } else if digits > 0 && !point && !grp.is_empty() && rest.starts_with(grp) {
                i += grp.len();
            } else {
                break;
            }
        }
        let rest = &s[i..];
        if rest.starts_with(['e', 'E']) {
            let mut j = 1usize;
            let mut exp_minus = false;
            if !neg.is_empty() && rest[1..].starts_with(neg) {
                j += neg.len();
                exp_minus = true;
            } else if !pos.is_empty() && rest[1..].starts_with(pos) {
                j += pos.len();
            }
            if starts_digit(&rest[j..]) {
                buf.write_char('e').ok()?;
                if exp_minus {
                    buf.write_char('-').ok()?;
                }
                while let Some(c) = rest[j..].chars().next()
                    && let Some(d) = self.digit_value(c)
                {
                    buf.write_char(char::from_digit(d, 10)?).ok()?;
                    j += c.len_utf8();
                }
                i += j;
            }
        }
        let value = buf.as_str().parse::<f64>().ok()?;
        Some((
            i,
            Num {
                value,
                minus,
                point,
            },
        ))
    }

    fn digit_value(&self, c: char) -> Option<u32> {
        self.native_digits
            .iter()
            .position(|&d| d == c)
            .map(|p| p as u32)
    }

    /// The longest unit symbol at the start of `s` (a parse override or a catalog text), as
    /// `(byte_len, unit_index)`. Among catalog symbols with the same text the one whose unit's
    /// tag equals `tag` is taken, else the first in table order.
    fn longest_unit(&self, s: &str, tag: &DimTag) -> Option<(usize, u16)> {
        let index = symbol_index();
        let mut best: Option<(usize, u16)> = None;
        for (sym, text) in &self.parsing_strings {
            if !text.is_empty()
                && s.starts_with(text.as_str())
                && best.is_none_or(|(l, _)| text.len() > l)
                && let Some(idx) = unit_index(sym & 0xfffff)
            {
                best = Some((text.len(), idx));
            }
        }
        let mut len = index.max_len.min(s.len());
        while len > 0 && best.is_none_or(|(l, _)| len > l) {
            if s.is_char_boundary(len) {
                let cand = &s[..len];
                if let Some(idx) = lookup_exact(index, cand, tag) {
                    best = Some((len, idx));
                    break;
                }
            }
            len -= 1;
        }
        best
    }

    /// The display name of a unit, unit group or symbol id (the product `GetDisplayName`),
    /// written into `buf` as UTF-16 code units followed by a NUL terminator; `buf.len()` is
    /// the capacity in code units. Group and unit table names truncate silently and a miss
    /// reads as an empty name; only the symbol branch can fail, requiring catalog text that
    /// fits with its terminator. The product also errors on a null buffer, which a Rust
    /// reference cannot express.
    ///
    /// # Errors
    /// [`ErrorCode::NotFound`] when a symbol id has no catalog text, or its text plus the
    /// terminator does not fit `buf`.
    pub fn display_name(&self, id: u32, buf: &mut [u16]) -> Result<(), ErrorCode> {
        if is_group(id) {
            string_to_wchar(
                lookup_display_name(&GROUP_DISPLAY_NAMES, id),
                buf,
                buf.len() as i32,
            );
        } else if is_unit(id) {
            string_to_wchar(
                lookup_display_name(&UNIT_DISPLAY_NAMES, id),
                buf,
                buf.len() as i32,
            );
        } else {
            return symbol_display_name(id, buf);
        }
        Ok(())
    }

    /// The number of UTF-16 code units the display name of a unit, unit group or symbol id
    /// needs (the product `GetDisplayNameLength`): the name length, plus one for the NUL
    /// terminator when the name is non-empty. Group and unit table misses read as an empty
    /// name (length 0); only the symbol branch can fail.
    ///
    /// # Errors
    /// [`ErrorCode::NotFound`] when a symbol id has no catalog text.
    pub fn display_name_length(&self, id: u32) -> Result<u64, ErrorCode> {
        let name = if is_group(id) {
            lookup_display_name(&GROUP_DISPLAY_NAMES, id)
        } else if is_unit(id) {
            lookup_display_name(&UNIT_DISPLAY_NAMES, id)
        } else {
            return symbol_display_name_length(id);
        };
        Ok(display_len(name))
    }

    /// The display name of a numeric format (the product `GetNumberFormatDisplayName`),
    /// written into `buf` as UTF-16 code units followed by a NUL terminator. Returns whether
    /// the name did not fit completely: true when `buf.len()` is below the name length plus
    /// one — the flag the product's exported status carries. The product answers "fits" for a
    /// null buffer, which a Rust reference cannot express.
    pub fn number_format_display_name(&self, format: NumberFormat, buf: &mut [u16]) -> bool {
        let name = lookup_display_name(&NUMBER_FORMAT_DISPLAY_NAMES, format.id());
        string_to_wchar(name, buf, buf.len() as i32);
        buf.len() as u64 <= name.encode_utf16().count() as u64
    }

    /// The number of UTF-16 code units the display name of a numeric format needs (the
    /// product `GetNumberFormatDisplayNameLength`): the name length, plus one for the NUL
    /// terminator when the name is non-empty.
    #[must_use]
    pub fn number_format_display_name_length(&self, format: NumberFormat) -> u64 {
        display_len(lookup_display_name(
            &NUMBER_FORMAT_DISPLAY_NAMES,
            format.id(),
        ))
    }
}

fn set_override(list: &mut Vec<(SymbolId, String)>, symbol: SymbolId, text: &str) {
    match list.iter_mut().find(|(id, _)| *id == symbol) {
        Some(e) => text.clone_into(&mut e.1),
        None => list.push((symbol, text.to_owned())),
    }
}

/// Moves `v` by `d` away from zero; zero itself moves down.
#[inline]
fn away_from_zero(v: f64, d: f64) -> f64 {
    if v <= 0.0 { v - d } else { v + d }
}

/// The nudge that settles values sitting just below a rounding edge before the decimal and
/// sexagesimal layouts split them: `1 / (10^precision * 200000)`.
#[inline]
fn rounding_nudge(precision: u32) -> f64 {
    1.0 / (10f64.powi(precision as i32) * 2e5)
}

fn lookup_exact(index: &SymbolIndex, text: &str, tag: &DimTag) -> Option<u16> {
    let entries = &index.entries;
    let lo = entries.partition_point(|e| e.0 < text);
    let mut first: Option<u16> = None;
    for e in entries[lo..].iter().take_while(|e| e.0 == text) {
        let row = &symbol_rows()[e.1 as usize];
        if unit_rows()[row.unit as usize].tag == *tag {
            return Some(row.unit);
        }
        first.get_or_insert(row.unit);
    }
    first
}

/// The length unit group: the prime and double prime are feet and inches.
const LENGTH_GROUP: GroupId = 0x2000;
/// The time unit group: the prime and double prime are minutes and seconds.
const TIME_GROUP: GroupId = 0x2c000;
/// Arc seconds in a quarter turn.
const QUARTER_TURN_SECONDS: f64 = 324_000.0;

/// Units the letters stand for outside an angle target, and the grad inside one.
const GRAM_ID: u32 = 0x5002;
const DAY_ID: u32 = 0x2c018;
const GRAD_ID: u32 = 0x8004;
const NEWTON_ID: u32 = 0x1_7001;
const SIEMENS_ID: u32 = 0x2_7001;
const WATT_ID: u32 = 0x1_d001;
const INCH_ID: u32 = 0x2016;
const ARC_SECOND_ID: u32 = 0x8009;

fn unit_factor(id: u32) -> f64 {
    unit(id).map_or(f64::NAN, |u| u.factor())
}

fn arc_seconds_to_si(s: f64) -> f64 {
    s * unit_factor(ARC_SECOND_ID)
}

/// A number token: its value (sign included), whether it was written with a leading minus,
/// and whether it has a decimal separator.
#[derive(Debug, Clone, Copy)]
struct Num {
    value: f64,
    minus: bool,
    point: bool,
}

#[derive(Debug, Clone, Copy)]
enum Tok {
    Number(Num),
    Unit(u16),
    Space,
    Dash,
    Mul,
    Div,
    Caret,
    Square,
    Cube,
    LParen,
    RParen,
    Prime,
    DoublePrime,
    Degree,
    /// `N`, `E`, `S`, `W`, `d` or `g`: read by target.
    Letter(char),
}

/// The fixed parse symbols, registered ahead of the catalog symbols.
fn fixed_symbol(c: char) -> Option<Tok> {
    Some(match c {
        ' ' => Tok::Space,
        '/' => Tok::Div,
        '·' => Tok::Mul,
        '^' => Tok::Caret,
        '²' => Tok::Square,
        '³' => Tok::Cube,
        '(' | '（' => Tok::LParen,
        ')' | '）' => Tok::RParen,
        '′' | '\'' | 'ʹ' | '’' | 'ʼ' | '‘' => Tok::Prime,
        '″' | '"' | 'ʺ' | '”' | '“' => Tok::DoublePrime,
        '‐' | '‒' | '–' | '—' | '―' | '-' | '⁃' => Tok::Dash,
        '°' => Tok::Degree,
        'N' | 'E' | 'S' | 'W' | 'd' | 'g' => Tok::Letter(c),
        _ => return None,
    })
}

/// What a letter stands for: in an angle target `g` is the grad and `d` the degree mark;
/// elsewhere `g` is the gram, `d` the day, `N` the newton, `S` the siemens and `W` the watt.
fn letter_token(c: char, angle: bool) -> Result<Tok, ()> {
    let id = match (c, angle) {
        ('d', true) => return Ok(Tok::Degree),
        ('g', true) => GRAD_ID,
        ('g', false) => GRAM_ID,
        ('d', false) => DAY_ID,
        ('N', false) => NEWTON_ID,
        ('S', false) => SIEMENS_ID,
        ('W', false) => WATT_ID,
        _ => return Err(()),
    };
    unit_index(id).map(Tok::Unit).ok_or(())
}

/// Parse symbols of one input.
struct TokBuf {
    toks: [Tok; MAX_TOKENS],
    len: usize,
}

impl TokBuf {
    fn new() -> Self {
        Self {
            toks: [Tok::Space; MAX_TOKENS],
            len: 0,
        }
    }
    fn len(&self) -> usize {
        self.len
    }
    fn is_empty(&self) -> bool {
        self.len == 0
    }
    fn get(&self, i: usize) -> Option<Tok> {
        self.toks[..self.len].get(i).copied()
    }
    fn last(&self) -> Option<Tok> {
        self.len.checked_sub(1).and_then(|i| self.get(i))
    }
    fn slice(&self, a: usize, b: usize) -> &[Tok] {
        &self.toks[a..b]
    }
    fn push(&mut self, t: Tok) -> Result<(), ()> {
        if self.len >= MAX_TOKENS {
            return Err(());
        }
        self.toks[self.len] = t;
        self.len += 1;
        Ok(())
    }
    fn pop(&mut self) {
        self.len = self.len.saturating_sub(1);
    }
    fn remove(&mut self, i: usize) {
        self.toks.copy_within(i + 1..self.len, i);
        self.len -= 1;
    }
    fn position(&self, f: impl Fn(Tok) -> bool) -> Option<usize> {
        self.toks[..self.len].iter().position(|&t| f(t))
    }
    /// Whether the last symbol ends a unit operand: a unit, a closing bracket, a power mark
    /// or the exponent of a `^`.
    fn left_operand(&self) -> bool {
        match self.last() {
            Some(Tok::Unit(_) | Tok::RParen | Tok::Square | Tok::Cube) => true,
            Some(Tok::Number(_)) => {
                self.len >= 2 && matches!(self.get(self.len - 2), Some(Tok::Caret))
            }
            _ => false,
        }
    }
}

/// What the prime and double prime stand for.
#[derive(Debug, Clone, Copy)]
enum MarkKind {
    /// Feet and inches.
    Length,
    /// Minutes and seconds.
    Time,
    /// Arc minutes and arc seconds.
    Angle,
}

impl MarkKind {
    /// Minor units per major unit.
    fn per(self) -> f64 {
        match self {
            Self::Length => 12.0,
            Self::Time | Self::Angle => 60.0,
        }
    }
    /// SI value of one minor unit.
    fn minor_factor(self) -> f64 {
        match self {
            Self::Length => unit_factor(INCH_ID),
            Self::Time => 1.0,
            Self::Angle => unit_factor(ARC_SECOND_ID),
        }
    }
}

fn num_at(t: &TokBuf, i: usize) -> Option<Num> {
    match t.get(i) {
        Some(Tok::Number(n)) => Some(n),
        _ => None,
    }
}

/// Reads a value written with the degree, prime and double-prime marks and returns it in
/// minor units (inches, seconds or arc seconds).
///
/// `D°` is whole degrees and `D°M′…` folds into `D·60 ± M` minutes. `P′` alone (or `C/P′`) is
/// a major unit; `P′A…` turns `P` into minor units and needs a double prime (appended when
/// missing). The double prime closes `A`, `B A`, `C/A`, `W C/A` or `X W C/A`; only the first
/// number's minus sign subtracts the parts after it.
fn read_marks(t: &mut TokBuf, kind: MarkKind) -> Result<f64, ()> {
    if let Some(d) = t.position(|x| matches!(x, Tok::Degree)) {
        if !matches!(kind, MarkKind::Angle) || d != 1 {
            return Err(());
        }
        let deg = num_at(t, 0).ok_or(())?;
        if d + 1 == t.len() {
            return Ok(deg.value * 3600.0);
        }
        let m = num_at(t, d + 1).ok_or(())?;
        if m.minus || !matches!(t.get(d + 2), Some(Tok::Prime)) {
            return Err(());
        }
        let folded = if deg.minus {
            deg.value * 60.0 - m.value
        } else {
            deg.value * 60.0 + m.value
        };
        t.remove(0);
        t.remove(0);
        t.toks[0] = Tok::Number(Num {
            value: folded,
            minus: deg.minus,
            point: false,
        });
    }
    if let Some(p) = t.position(|x| matches!(x, Tok::Prime)) {
        let major = num_at(t, p.checked_sub(1).ok_or(())?).ok_or(())?;
        if p + 1 == t.len() {
            return match p {
                1 => Ok(major.value * kind.per()),
                3 if major.value != 0.0 && matches!(t.get(1), Some(Tok::Div)) => {
                    let c = num_at(t, 0).ok_or(())?;
                    Ok(c.value / major.value * kind.per())
                }
                _ => Err(()),
            };
        }
        if p != 1 {
            return Err(());
        }
        let tail_ok = match (t.get(2), t.get(3), t.get(4), t.get(5), t.get(6)) {
            (Some(Tok::Number(_)), None | Some(Tok::DoublePrime), _, _, _) => t.len() <= 4,
            (
                Some(Tok::Number(_)),
                Some(Tok::Number(_)),
                Some(Tok::Div),
                Some(Tok::Number(_)),
                None | Some(Tok::DoublePrime),
            ) => t.len() <= 7,
            _ => false,
        };
        if !tail_ok {
            return Err(());
        }
        t.toks[0] = Tok::Number(Num {
            value: major.value * kind.per(),
            ..major
        });
        t.remove(1);
        if !matches!(t.last(), Some(Tok::DoublePrime)) {
            t.push(Tok::DoublePrime)?;
        }
    }
    let q = t.len().checked_sub(1).ok_or(())?;
    if !matches!(t.get(q), Some(Tok::DoublePrime))
        || t.position(|x| matches!(x, Tok::DoublePrime)) != Some(q)
    {
        return Err(());
    }
    let n = |i: usize| num_at(t, i).ok_or(());
    let is_div = |i: usize| matches!(t.get(i), Some(Tok::Div));
    let add = |first: Num, v: f64| {
        if first.minus {
            first.value - v
        } else {
            first.value + v
        }
    };
    match q {
        1 => Ok(n(0)?.value),
        2 => Ok(add(n(0)?, n(1)?.value.abs())),
        3 if is_div(1) => {
            let a = n(2)?.value;
            if a == 0.0 {
                return Err(());
            }
            Ok(n(0)?.value / a)
        }
        4 if is_div(2) => {
            let a = n(3)?.value;
            if a == 0.0 {
                return Err(());
            }
            Ok(add(n(0)?, n(1)?.value.abs() / a))
        }
        5 if is_div(3) => {
            let a = n(4)?.value;
            if a == 0.0 {
                return Err(());
            }
            Ok(add(n(0)?, n(2)?.value.abs() / a + n(1)?.value.abs()))
        }
        _ => Err(()),
    }
}

/// The number in front of a unit (or alone): `a`, `a/b` with `b > 0`, or `w a/b` with
/// `a >= 0`, where only `w`'s minus sign subtracts the fraction.
fn read_amount(t: &[Tok]) -> Result<f64, ()> {
    match *t {
        [Tok::Number(a)] => Ok(a.value),
        [Tok::Number(a), Tok::Div, Tok::Number(b)] if b.value > 0.0 => Ok(a.value / b.value),
        [Tok::Number(w), Tok::Number(a), Tok::Div, Tok::Number(b)]
            if a.value >= 0.0 && b.value > 0.0 =>
        {
            let f = a.value / b.value;
            Ok(if w.minus { w.value - f } else { w.value + f })
        }
        _ => Err(()),
    }
}

struct SymbolIndex {
    /// `(parse text, symbol row)` sorted by text, then table order.
    entries: Vec<(&'static str, u16)>,
    max_len: usize,
}

fn symbol_index() -> &'static SymbolIndex {
    static INDEX: OnceLock<SymbolIndex> = OnceLock::new();
    INDEX.get_or_init(|| {
        let mut entries: Vec<(&'static str, u16)> = symbol_rows()
            .iter()
            .enumerate()
            .filter(|(_, r)| r.text.is_literal())
            .map(|(i, r)| (r.text.parse_str(), i as u16))
            .collect();
        entries.sort_by(|a, b| a.0.cmp(b.0).then(a.1.cmp(&b.1)));
        let max_len = entries.iter().map(|e| e.0.len()).max().unwrap_or(0);
        SymbolIndex { entries, max_len }
    })
}

/// A unit expression's accumulated factor and tag, plus the single linear converter it
/// consists of, if any (offsets apply only to a lone unit to the first power).
#[derive(Debug, Clone, Copy)]
struct UnitAcc {
    factor: f64,
    tag: WideTag,
    lone: Option<u16>,
}

struct Cursor<'a> {
    toks: &'a [Tok],
    pos: usize,
}

impl Cursor<'_> {
    fn peek(&self) -> Option<Tok> {
        self.toks.get(self.pos).copied()
    }
    fn bump(&mut self) -> Option<Tok> {
        let t = self.peek();
        self.pos += 1;
        t
    }
}

/// `term (('·' | '/' | space) term)*`, left to right.
fn read_unit_expr(c: &mut Cursor<'_>) -> Result<UnitAcc, ()> {
    let mut acc = read_unit_term(c)?;
    loop {
        let sign = match c.peek() {
            Some(Tok::Mul) => 1,
            Some(Tok::Div) => -1,
            _ => return Ok(acc),
        };
        c.bump();
        let t = read_unit_term(c)?;
        acc = UnitAcc {
            factor: if sign > 0 {
                acc.factor * t.factor
            } else {
                acc.factor / t.factor
            },
            tag: add_tag(&acc.tag, &t.tag, sign)?,
            lone: None,
        };
    }
}

/// A unit or a bracketed expression with optional positive integer powers.
fn read_unit_term(c: &mut Cursor<'_>) -> Result<UnitAcc, ()> {
    let mut acc = match c.bump() {
        Some(Tok::Unit(i)) => {
            let row = &unit_rows()[i as usize];
            UnitAcc {
                factor: row.factor,
                tag: widen(&row.tag),
                lone: Some(i),
            }
        }
        Some(Tok::LParen) => {
            let inner = read_unit_expr(c)?;
            if !matches!(c.bump(), Some(Tok::RParen)) {
                return Err(());
            }
            UnitAcc {
                lone: None,
                ..inner
            }
        }
        _ => return Err(()),
    };
    loop {
        let power: i32 = match c.peek() {
            Some(Tok::Square) => 2,
            Some(Tok::Cube) => 3,
            Some(Tok::Caret) => {
                c.bump();
                match c.peek() {
                    Some(Tok::Number(p))
                        if !p.point
                            && !p.minus
                            && p.value >= 1.0
                            && p.value <= f64::from(i32::MAX) =>
                    {
                        p.value as i32
                    }
                    _ => return Err(()),
                }
            }
            _ => return Ok(acc),
        };
        c.bump();
        let mut tag = [0i32; 7];
        for (t, b) in tag.iter_mut().zip(acc.tag) {
            *t = b.checked_mul(power).ok_or(())?;
        }
        check_tag(&tag)?;
        acc = UnitAcc {
            factor: acc.factor.powi(power),
            tag,
            lone: None,
        };
    }
}

/// A dimension tag accumulated while parsing. Its components are wider than a stored tag so an
/// intermediate exponent never wraps or saturates into a false match.
type WideTag = [i32; 7];

/// Largest exponent magnitude an intermediate tag may reach; beyond it the parse fails.
const MAX_TAG_EXPONENT: i32 = i16::MAX as i32;

#[inline]
fn widen(t: &DimTag) -> WideTag {
    t.map(i32::from)
}

fn check_tag(t: &WideTag) -> Result<(), ()> {
    if t.iter()
        .all(|x| x.unsigned_abs() <= MAX_TAG_EXPONENT as u32)
    {
        Ok(())
    } else {
        Err(())
    }
}

fn add_tag(a: &WideTag, b: &WideTag, sign: i32) -> Result<WideTag, ()> {
    let mut r = *a;
    for (x, y) in r.iter_mut().zip(b) {
        *x += y * sign;
    }
    check_tag(&r)?;
    Ok(r)
}

/// Writes into a caller buffer, always keeping one byte free for a terminator; a write that
/// does not fit fails.
struct SliceWriter<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl core::fmt::Write for SliceWriter<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let b = s.as_bytes();
        let end = self.len + b.len();
        if end >= self.buf.len() {
            return Err(core::fmt::Error);
        }
        self.buf[self.len..end].copy_from_slice(b);
        self.len = end;
        Ok(())
    }
}

/// The embedded en-US display names of the unit groups (the product `UnitGroup` catalogue),
/// keyed by group id.
static GROUP_DISPLAY_NAMES: [(u32, &str); 79] = [
    (0x1000, "Dimensionless"),
    (0x2000, "Length"),
    (0x3000, "Area"),
    (0x4000, "Volume"),
    (0x5000, "Mass"),
    (0x6000, "Linear Weight"),
    (0x7000, "Amount of Substance"),
    (0x8000, "Angle"),
    (0x9000, "Solid Angle"),
    (0xa000, "Area Density"),
    (0xb000, "Concentration"),
    (0xc000, "Parts‐per"),
    (0xd000, "Electric Current"),
    (0xe000, "Electric Charge"),
    (0xf000, "Capacitance"),
    (0x10000, "Bit Rate"),
    (0x11000, "Density"),
    (0x12000, "Unit Weight"),
    (0x13000, "Energy"),
    (0x14000, "Volumetric Flow Rate"),
    (0x15000, "Mass Flow Rate"),
    (0x16000, "Flow Rate per Stroke"),
    (0x17000, "Force"),
    (0x18000, "Linear Force"),
    (0x19000, "Frequency"),
    (0x1a000, "Inductance"),
    (0x1b000, "Magnetic Flux Density"),
    (0x1c000, "Magnetic Flux"),
    (0x1d000, "Power"),
    (0x1e000, "Power per Unit of Volume"),
    (0x1f000, "Power per Unit of Mass"),
    (0x20000, "Power per Unit of Area"),
    (0x21000, "Pressure"),
    (0x22000, "Force Scale"),
    (0x23000, "Linear Force Scale"),
    (0x24000, "Area Force Scale"),
    (0x25000, "Linear Moment"),
    (0x26000, "Electrical Resistance"),
    (0x27000, "Electric Conductance"),
    (0x28000, "Velocity"),
    (0x29000, "Computer Storage"),
    (0x2a000, "Temperature"),
    (0x2b000, "Temperature Rate"),
    (0x2c000, "Time"),
    (0x2d000, "Torque"),
    (0x2e000, "Dynamic Viscosity"),
    (0x2f000, "Kinematic Viscosity"),
    (0x30000, "Acceleration"),
    (0x31000, "Voltage"),
    (0x32000, "Electric Potential"),
    (0x33000, "Luminous Intensity"),
    (0x34000, "Illuminance"),
    (0x35000, "Luminous Energy"),
    (0x36000, "Luminous Flux"),
    (0x37000, "Luminance"),
    (0x38000, "Luminous Emittance"),
    (0x39000, "Luminous Efficacy"),
    (0x3a000, "Friction"),
    (0x3b000, "Rotational Point Spring Coefficient"),
    (0x3c000, "Rotational Line Spring Coefficient"),
    (0x3d000, "Heat Transfer Coefficient"),
    (0x3e000, "Airflow Density"),
    (0x3f000, "Airflow Divided by Volume"),
    (0x40000, "Airflow Divided by Power"),
    (0x41000, "Area Divided by Power"),
    (0x42000, "Moment Scale"),
    (0x43000, "Coefficient of Thermal Expansion"),
    (0x44000, "Magnetic Field Intensity"),
    (0x45000, "Thermal Conductivity"),
    (0x46000, "Specific Heat"),
    (0x47000, "Permeability"),
    (0x48000, "Electrical Resistivity"),
    (0x49000, "Specific Heat of Vaporization"),
    (0x4a000, "Carbon Dioxide per length"),
    (0x4b000, "Carbon Dioxide per area"),
    (0x4c000, "Carbon Dioxide per volume"),
    (0x4d000, "Carbon Dioxide per energy"),
    (0x4e000, "Carbon Dioxide per mass"),
    (0x4f000, "Carbon Dioxide per item"),
];

/// The embedded en-US display names of the numeric formats (the product `NumberFormat`
/// catalogue), keyed by format id.
static NUMBER_FORMAT_DISPLAY_NAMES: [(i32, &str); 7] = [
    (0x0, "Exponential"),
    (0x1, "exponential"),
    (0x2, "Fixed Point"),
    (0x3, "General"),
    (0x4, "general"),
    (0x5, "Number"),
    (0x6, "Fraction"),
];

/// The embedded en-US display names of the units (the product `UnitType` catalogue), keyed by
/// unit id. The engine lists 835 units but the catalogue names 834 of them: `MetricTon`
/// (0x502c) has no display name.
pub(super) static UNIT_DISPLAY_NAMES: [(u32, &str); 834] = [
    (0x1001, "unitless"),
    (0x2001, "meter"),
    (0x2002, "yottameter"),
    (0x2003, "zettameter"),
    (0x2004, "exameter"),
    (0x2005, "petameter"),
    (0x2006, "terameter"),
    (0x2007, "gigameter"),
    (0x2008, "megameter"),
    (0x2009, "kilometer"),
    (0x200a, "hectometer"),
    (0x200b, "decameter"),
    (0x200c, "decimeter"),
    (0x200d, "centimeter"),
    (0x200e, "millimeter"),
    (0x200f, "micrometer"),
    (0x2010, "nanometer"),
    (0x2011, "picometer"),
    (0x2012, "femtometer"),
    (0x2013, "attometer"),
    (0x2014, "zeptometer"),
    (0x2015, "yoctometer"),
    (0x2016, "inch"),
    (0x2017, "foot"),
    (0x2018, "foot (Benoît)"),
    (0x2019, "foot (Clarke's; Cape)"),
    (0x201a, "foot (Indian)"),
    (0x201b, "foot (Sear's)"),
    (0x201c, "foot (U.S. Survey)"),
    (0x201d, "yard"),
    (0x201e, "chain"),
    (0x201f, "chain (Ramsden's; Engineer's)"),
    (0x2020, "furlong"),
    (0x2021, "mile"),
    (0x2022, "geographical mile"),
    (0x2023, "mile (U.S. Survey)"),
    (0x2024, "nautical mile"),
    (0x2025, "statute mile"),
    (0x2026, "nautical mile (admiralty)"),
    (0x2027, "micron"),
    (0x2028, "microinch"),
    (0x2029, "ångström"),
    (0x202a, "astronomical unit"),
    (0x202b, "cable"),
    (0x202c, "cubit"),
    (0x202d, "fathom"),
    (0x202e, "hand"),
    (0x202f, "light‐year"),
    (0x2030, "span"),
    (0x2031, "span (cloth)"),
    (0x2032, "parsec"),
    (0x2033, "nautical league"),
    (0x2034, "league"),
    (0x2035, "mil"),
    (0x2036, "mil (Sweden and Norway)"),
    (0x2037, "link"),
    (0x2038, "link (Ramsden's; Engineer's)"),
    (0x2039, "pace"),
    (0x203a, "palm"),
    (0x203b, "rod"),
    (0x203c, "rope"),
    (0x203d, "skein"),
    (0x203e, "caliber"),
    (0x203f, "survey inch"),
    (0x2040, "survey yard"),
    (0x2041, "survey rod"),
    (0x2042, "bolt"),
    (0x3001, "square meter"),
    (0x3002, "square inch"),
    (0x3003, "square foot"),
    (0x3004, "square yard"),
    (0x3005, "acre"),
    (0x3006, "section"),
    (0x3007, "township"),
    (0x3008, "hectare"),
    (0x3009, "square kilometer"),
    (0x300a, "square mile"),
    (0x300b, "square centimeter"),
    (0x300c, "square millimeter"),
    (0x300d, "circular mil"),
    (0x300e, "kilo‐circular mil"),
    (0x300f, "are"),
    (0x3010, "barn"),
    (0x3011, "centare"),
    (0x3012, "square angstrom"),
    (0x3013, "square bolt"),
    (0x3014, "square cable"),
    (0x3015, "square caliber"),
    (0x3016, "square cubit"),
    (0x3017, "square decimeter"),
    (0x3018, "square fathom"),
    (0x3019, "square furlong"),
    (0x301a, "square gigameter"),
    (0x301b, "square hand"),
    (0x301c, "square nautical league"),
    (0x301d, "square league (statute)"),
    (0x301e, "square light‐year"),
    (0x301f, "square link"),
    (0x3020, "square micron"),
    (0x3021, "square mile (UK nautical)"),
    (0x3022, "square mile (statute)"),
    (0x3023, "square millimicron"),
    (0x3024, "square pace"),
    (0x3025, "square palm"),
    (0x3026, "square parsec"),
    (0x3027, "square perch"),
    (0x3028, "square rope"),
    (0x3029, "square skein"),
    (0x302a, "square span"),
    (0x302b, "square survey foot"),
    (0x302c, "square chain"),
    (0x302d, "square mil"),
    (0x302e, "square astronomical unit"),
    (0x302f, "survey acre"),
    (0x3030, "square survey yard"),
    (0x3031, "board"),
    (0x3032, "cord"),
    (0x3033, "square microinch"),
    (0x3034, "square micrometer"),
    (0x4001, "liter"),
    (0x4002, "cubic centimeter"),
    (0x4003, "tablespoon"),
    (0x4004, "tablespoon (Canadian)"),
    (0x4005, "tablespoon (U.S.)"),
    (0x4006, "fluid ounce (imperial)"),
    (0x4007, "fluid ounce (U.S.)"),
    (0x4008, "cup"),
    (0x4009, "cup (Canadian)"),
    (0x400a, "cup (U.S.)"),
    (0x400b, "quart (imperial)"),
    (0x400c, "quart (U.S. fluid)"),
    (0x400d, "quart (U.S. dry)"),
    (0x400e, "gallon (imperial)"),
    (0x400f, "gallon (U.S. fluid; Wine)"),
    (0x4010, "gallon (U.S. dry)"),
    (0x4011, "beer gallon"),
    (0x4012, "bushel (imperial)"),
    (0x4013, "bushel (U.S. dry level)"),
    (0x4014, "bushel (U.S. dry heaped)"),
    (0x4015, "centiliter"),
    (0x4016, "cubic foot"),
    (0x4017, "cubic inch"),
    (0x4018, "cubic meter"),
    (0x4019, "cubic yard"),
    (0x401a, "fluid dram"),
    (0x401b, "microliter"),
    (0x401c, "milliliter"),
    (0x401d, "pint (imperial)"),
    (0x401e, "pint (U.S. fluid)"),
    (0x401f, "pint (U.S. dry)"),
    (0x4020, "teaspoon"),
    (0x4021, "teaspoon (Canadian)"),
    (0x4022, "teaspoon (U.S.)"),
    (0x4023, "teaspoon (imperial)"),
    (0x4024, "cubic millimeter"),
    (0x4025, "barrel (imperial)"),
    (0x4026, "barrel (petroleum)"),
    (0x4027, "barrel (U.S. dry)"),
    (0x4028, "barrel (U.S. fluid)"),
    (0x4029, "board‐foot"),
    (0x402a, "decistere"),
    (0x402b, "dekaliter"),
    (0x402c, "dekastere"),
    (0x402d, "dram"),
    (0x402e, "firkin"),
    (0x402f, "cubic ångström"),
    (0x4030, "cubic astronomical unit"),
    (0x4031, "cubic bolt"),
    (0x4032, "cubic cable"),
    (0x4033, "cubic caliber"),
    (0x4034, "cubic chain"),
    (0x4035, "cubic cubit"),
    (0x4036, "cubic fathom"),
    (0x4037, "cubic furlong"),
    (0x4038, "cubic gigameter"),
    (0x4039, "cubic hand"),
    (0x403a, "cubic hectometer"),
    (0x403b, "cubic nautical league"),
    (0x403c, "cubic league (statute)"),
    (0x403d, "cubic light‐year"),
    (0x403e, "cubic link"),
    (0x403f, "cubic mil"),
    (0x4040, "cubic mile (UK nautical)"),
    (0x4041, "cubic mile"),
    (0x4042, "cubic nautical mile"),
    (0x4043, "cubic mile (statute)"),
    (0x4044, "cubic millimicron"),
    (0x4045, "cubic pace"),
    (0x4046, "cubic palm"),
    (0x4047, "cubic parsec"),
    (0x4048, "cubic perch"),
    (0x4049, "cubic rope"),
    (0x404a, "cubic skein"),
    (0x404b, "cubic span"),
    (0x404c, "cubic survey foot"),
    (0x404d, "cubic decimeter"),
    (0x404e, "tun"),
    (0x404f, "peck"),
    (0x4050, "peck (U.S. dry)"),
    (0x4051, "peck (imperial)"),
    (0x4052, "minim (imperial)"),
    (0x4053, "minim (U.S.)"),
    (0x4054, "kiloliter"),
    (0x4055, "hogshead (U.S.)"),
    (0x4056, "hogshead (imperial)"),
    (0x4057, "gill (imperial)"),
    (0x4058, "gill (U.S.)"),
    (0x4059, "cubic survey yard"),
    (0x405a, "cord‐foot"),
    (0x405b, "cord (firewood)"),
    (0x405c, "register ton"),
    (0x405d, "acre‐foot"),
    (0x405e, "acre‐inch"),
    (0x405f, "cubic microinch"),
    (0x4060, "cubic micrometer"),
    (0x4061, "cubic kilometer"),
    (0x5001, "kilogram"),
    (0x5002, "gram"),
    (0x5003, "yottagram"),
    (0x5004, "zettagram"),
    (0x5005, "exagram"),
    (0x5006, "petagram"),
    (0x5007, "teragram"),
    (0x5008, "gigagram"),
    (0x5009, "megagram"),
    (0x500a, "hectogram"),
    (0x500b, "decagram"),
    (0x500c, "decigram"),
    (0x500d, "centigram"),
    (0x500e, "milligram"),
    (0x500f, "microgram"),
    (0x5010, "nanogram"),
    (0x5011, "picogram"),
    (0x5012, "femtogram"),
    (0x5013, "attogram"),
    (0x5014, "zeptogram"),
    (0x5015, "yoctogram"),
    (0x5016, "pound (meter)"),
    (0x5017, "pound"),
    (0x5018, "pound (troy)"),
    (0x5019, "ounce (avoirdupois)"),
    (0x501a, "ounce (apothecary; troy)"),
    (0x501b, "stone"),
    (0x501c, "short ton"),
    (0x501d, "long ton"),
    (0x501e, "carat"),
    (0x501f, "carat (metric)"),
    (0x5020, "dram (avoirdupois)"),
    (0x5021, "dram (apothecary; troy)"),
    (0x5022, "pennyweight"),
    (0x5023, "tael"),
    (0x5024, "tola"),
    (0x5025, "long hundredweight"),
    (0x5026, "short hundredweight"),
    (0x5027, "grain"),
    (0x5028, "pearl grain"),
    (0x5029, "dalton"),
    (0x502a, "kilodalton"),
    (0x502b, "slug"),
    (0x6001, "kilogram per meter"),
    (0x6002, "pound per foot"),
    (0x7001, "mole"),
    (0x7002, "yottamole"),
    (0x7003, "zettamole"),
    (0x7004, "examole"),
    (0x7005, "petamole"),
    (0x7006, "teramole"),
    (0x7007, "gigamole"),
    (0x7008, "megamole"),
    (0x7009, "kilomole"),
    (0x700a, "hectomole"),
    (0x700b, "decamole"),
    (0x700c, "decimole"),
    (0x700d, "centimole"),
    (0x700e, "millimole"),
    (0x700f, "micromole"),
    (0x7010, "nanomole"),
    (0x7011, "picomole"),
    (0x7012, "femtomole"),
    (0x7013, "attomole"),
    (0x7014, "zeptomole"),
    (0x7015, "yoctomole"),
    (0x8001, "radian"),
    (0x8002, "degree"),
    (0x8003, "milliradian"),
    (0x8004, "grad"),
    (0x8005, "angular mil (NATO)"),
    (0x8006, "angular mil (Sweden)"),
    (0x8007, "angular mil (USSR)"),
    (0x8008, "angle minute"),
    (0x8009, "angle second"),
    (0x800a, "milliarc second"),
    (0x9001, "steradian"),
    (0xa001, "gram per square meter"),
    (0xa002, "gram per square inch"),
    (0xb001, "nanogram per liter"),
    (0xb002, "nanogram per deciliter"),
    (0xb003, "nanogram per milliliter"),
    (0xb004, "nanogram per microliter"),
    (0xc001, "part per million"),
    (0xc002, "part per billion"),
    (0xd001, "ampere"),
    (0xd002, "yottaampere"),
    (0xd003, "zettaampere"),
    (0xd004, "exaampere"),
    (0xd005, "petaampere"),
    (0xd006, "teraampere"),
    (0xd007, "gigaampere"),
    (0xd008, "megaampere"),
    (0xd009, "kiloampere"),
    (0xd00a, "hectoampere"),
    (0xd00b, "decaampere"),
    (0xd00c, "deciampere"),
    (0xd00d, "centiampere"),
    (0xd00e, "milliampere"),
    (0xd00f, "microampere"),
    (0xd010, "nanoampere"),
    (0xd011, "picoampere"),
    (0xd012, "femtoampere"),
    (0xd013, "attoampere"),
    (0xd014, "zeptoampere"),
    (0xd015, "yoctoampere"),
    (0xe001, "coulomb"),
    (0xe002, "ampere hour"),
    (0xe003, "milliampere hour"),
    (0xe004, "faraday"),
    (0xf001, "farad"),
    (0xf002, "yottafarad"),
    (0xf003, "zettafarad"),
    (0xf004, "exafarad"),
    (0xf005, "petafarad"),
    (0xf006, "terafarad"),
    (0xf007, "gigafarad"),
    (0xf008, "megafarad"),
    (0xf009, "kilofarad"),
    (0xf00a, "hectofarad"),
    (0xf00b, "decafarad"),
    (0xf00c, "decifarad"),
    (0xf00d, "centifarad"),
    (0xf00e, "millifarad"),
    (0xf00f, "microfarad"),
    (0xf010, "nanofarad"),
    (0xf011, "picofarad"),
    (0xf012, "femtofarad"),
    (0xf013, "attofarad"),
    (0xf014, "zeptofarad"),
    (0xf015, "yoctofarad"),
    (0xf016, "kilopicofarad"),
    (0x10001, "baud"),
    (0x10002, "bit per second"),
    (0x10003, "byte per second"),
    (0x10004, "kilobaud"),
    (0x10005, "kilobit per second"),
    (0x10006, "kilobyte per second"),
    (0x10007, "megabaud"),
    (0x10008, "megabit per second"),
    (0x10009, "megabyte per second"),
    (0x11001, "kilogram per cubic meter"),
    (0x11002, "kilogram per liter"),
    (0x11003, "gram per liter"),
    (0x11004, "microgram per milliliter"),
    (0x11005, "milligram per milliliter"),
    (0x11006, "pound per gallon"),
    (0x11007, "ounce per gallon"),
    (0x11008, "pound per cubic foot"),
    (0x11009, "pound per cubic inch"),
    (0x1100a, "gram per cubic centimeter"),
    (0x1100b, "newton square second per quartic millimeter"),
    (0x12001, "newton per cubic meter"),
    (0x12002, "kilonewton per cubic meter"),
    (0x12003, "pound force per cubic foot"),
    (0x12004, "kip per cubic inch"),
    (0x12005, "kip per cubic foot"),
    (0x13001, "joule"),
    (0x13002, "calorie"),
    (0x13003, "kilocalorie"),
    (0x13004, "British thermal unit (thermochemical)"),
    (0x13005, "British thermal unit (ISO)"),
    (0x13006, "British thermal unit (63°F)"),
    (0x13007, "British thermal unit (60°F)"),
    (0x13008, "British thermal unit (59°F)"),
    (0x13009, "British thermal unit (International Table)"),
    (0x1300a, "British thermal unit (mean)"),
    (0x1300b, "British thermal unit (39°F)"),
    (0x1300c, "kiloelectronvolt"),
    (0x1300d, "megaelectronvolt"),
    (0x1300e, "electronvolt"),
    (0x1300f, "erg"),
    (0x13010, "kilowatt hour"),
    (0x13011, "kilowatt minute"),
    (0x13012, "kilowatt second"),
    (0x13013, "therm (U.S.)"),
    (0x13014, "newton meter"),
    (0x13015, "decanewton meter"),
    (0x13016, "kilonewton meter"),
    (0x13017, "meganewton meter"),
    (0x13018, "kilogram force meter"),
    (0x13019, "kilogram force foot"),
    (0x1301a, "ton force foot"),
    (0x1301b, "ton force meter"),
    (0x1301c, "foot kilopound"),
    (0x1301d, "foot pound force"),
    (0x1301e, "calorie (20°C)"),
    (0x1301f, "calorie (thermochemical)"),
    (0x13020, "calorie (15°C)"),
    (0x13021, "calorie (mean)"),
    (0x13022, "calorie (3.98°C)"),
    (0x13023, "Therm (EC)"),
    (0x14001, "cubic meter per second"),
    (0x14002, "liter per second"),
    (0x14003, "liter per minute"),
    (0x14004, "liter per hour"),
    (0x14005, "gallon per second"),
    (0x14006, "gallon per minute"),
    (0x14007, "gallon per hour"),
    (0x14008, "gallon per day"),
    (0x14009, "milliliter per minute"),
    (0x1400a, "cubic centimeter per minute"),
    (0x1400b, "cubic foot per hour"),
    (0x1400c, "cubic foot per minute"),
    (0x1400d, "cubic foot per second"),
    (0x1400e, "cubic inch per minute"),
    (0x1400f, "cubic meter per hour"),
    (0x14010, "cubic meter per minute"),
    (0x14011, "cubic centimeter per second"),
    (0x14012, "cubic centimeter per hour"),
    (0x14013, "US gallon per hour"),
    (0x14014, "US gallon per second"),
    (0x14015, "Imp gallon per day"),
    (0x14016, "Imp gallon per hour"),
    (0x14017, "Imp gallon per minute"),
    (0x14018, "Imp gallon per second"),
    (0x14019, "Imp million gallon per day"),
    (0x1401a, "liter per day"),
    (0x1401b, "million liter per day"),
    (0x1401c, "US gallon per day"),
    (0x1401d, "US million gallon per day"),
    (0x1401e, "cubic foot per day"),
    (0x1401f, "cubic meter per day"),
    (0x14020, "cubic yard per minute"),
    (0x14021, "acre foot per day"),
    (0x14022, "acre foot per hour"),
    (0x14023, "acre foot per minute"),
    (0x14024, "acre inch per hour"),
    (0x14025, "acre inch per minute"),
    (0x14026, "cubic survey foot per second"),
    (0x15001, "kilogram per second"),
    (0x15002, "kilogram per minute"),
    (0x15003, "kilogram per hour"),
    (0x15004, "gram per second"),
    (0x15005, "gram per minute"),
    (0x15006, "gram per hour"),
    (0x15007, "pound per second"),
    (0x15008, "pound per minute"),
    (0x15009, "pound per hour"),
    (0x16001, "pint per stroke"),
    (0x16002, "quart per stroke"),
    (0x17001, "newton"),
    (0x17002, "yottanewton"),
    (0x17003, "zettanewton"),
    (0x17004, "exanewton"),
    (0x17005, "petanewton"),
    (0x17006, "teranewton"),
    (0x17007, "giganewton"),
    (0x17008, "meganewton"),
    (0x17009, "kilonewton"),
    (0x1700a, "hectonewton"),
    (0x1700b, "decanewton"),
    (0x1700c, "decinewton"),
    (0x1700d, "centinewton"),
    (0x1700e, "millinewton"),
    (0x1700f, "micronewton"),
    (0x17010, "nanonewton"),
    (0x17011, "piconewton"),
    (0x17012, "femtonewton"),
    (0x17013, "attonewton"),
    (0x17014, "zeptonewton"),
    (0x17015, "yoctonewton"),
    (0x17016, "kilopound"),
    (0x17017, "kilogram‐force"),
    (0x17018, "pound force"),
    (0x17019, "kip"),
    (0x1701a, "ton force"),
    (0x1701b, "dyne"),
    (0x1701c, "lbforce"),
    (0x1701d, "ounce force"),
    (0x18001, "newton per meter"),
    (0x18002, "kilopound per foot"),
    (0x18003, "kilogram force per meter"),
    (0x18004, "ton force per meter"),
    (0x18005, "pound‐force per foot"),
    (0x18006, "decanewton per meter"),
    (0x18007, "kilonewton per meter"),
    (0x18008, "meganewton per meter"),
    (0x18009, "kip per foot"),
    (0x1800a, "kip per inch"),
    (0x19001, "hertz"),
    (0x19002, "kilohertz"),
    (0x19003, "megahertz"),
    (0x19004, "gigahertz"),
    (0x19005, "terahertz"),
    (0x19006, "cycle per second"),
    (0x19007, "revolution per minute"),
    (0x19008, "flash per second"),
    (0x19009, "flash per minute"),
    (0x1a001, "henry"),
    (0x1a002, "nanohenry"),
    (0x1a003, "microhenry"),
    (0x1a004, "millihenry"),
    (0x1b001, "gauss"),
    (0x1b002, "milligauss"),
    (0x1b003, "tesla"),
    (0x1b004, "gamma"),
    (0x1c001, "weber"),
    (0x1c002, "maxwell"),
    (0x1d001, "watt"),
    (0x1d002, "horsepower (metric)"),
    (0x1d003, "horsepower (European electrical)"),
    (0x1d004, "horsepower (Imperial mechanical)"),
    (0x1d005, "horsepower (Imperial electrical)"),
    (0x1d006, "kilocalorie per hour"),
    (0x1d007, "kilowatt"),
    (0x1d008, "megawatt"),
    (0x1d009, "microwatt"),
    (0x1d00a, "volt ampere"),
    (0x1d00b, "millivolt ampere"),
    (0x1d00c, "kilovolt ampere"),
    (0x1d00d, "megavolt ampere"),
    (0x1d00e, "milliwatt"),
    (0x1d00f, "kilogram force meter per second"),
    (0x1d010, "foot pound‐force per second"),
    (0x1d011, "calorie per second"),
    (0x1d012, "kilocalorie per second"),
    (
        0x1d013,
        "British thermal unit (International Table) per second",
    ),
    (
        0x1d014,
        "British thermal unit (International Table) per hour",
    ),
    (
        0x1d015,
        "million British thermal unit (International Table) per hour",
    ),
    (
        0x1d016,
        "thousand British thermal unit (International Table) per hour",
    ),
    (0x1d017, "ton of refrigeration"),
    (0x1e001, "watt per cubic meter"),
    (0x1e002, "watt per cubic foot"),
    (0x1e003, "British thermal unit per hour cubic foot"),
    (0x1f001, "watt per kilogram"),
    (0x20001, "watt per square meter"),
    (0x20002, "kilowatt per square meter"),
    (0x20003, "kilowatt per square foot"),
    (0x20004, "watt per square foot"),
    (0x20005, "British thermal unit per hour square foot"),
    (0x21001, "bar"),
    (0x21002, "bar absolute"),
    (0x21003, "bar gauge"),
    (0x21004, "inch of mercury"),
    (0x21005, "inch of water"),
    (0x21006, "kilobar"),
    (0x21007, "kilogram per square centimeter"),
    (0x21008, "kilopascal"),
    (0x21009, "kilopound per square inch"),
    (0x2100a, "mega pascal"),
    (0x2100b, "millibar"),
    (0x2100c, "millimeter of mercury"),
    (0x2100d, "milli pascal"),
    (0x2100e, "pascal"),
    (0x2100f, "pound per square inch (atmosphere)"),
    (0x21010, "pound per square inch (gauge)"),
    (0x21011, "pound per square foot"),
    (0x21012, "pound per square inch"),
    (0x21013, "atmosphere (standard)"),
    (0x21014, "atmosphere (metric)"),
    (0x21015, "torr"),
    (0x21016, "newton per square millimeter"),
    (0x21017, "newton per square meter"),
    (0x21018, "decanewton per square millimeter"),
    (0x21019, "decanewton per square meter"),
    (0x2101a, "kilonewton per square meter"),
    (0x2101b, "meganewton per square meter"),
    (0x2101c, "kilopound per square foot"),
    (0x2101d, "kilogram force per square millimeter"),
    (0x2101e, "kilogram force per square centimeter"),
    (0x2101f, "kilogram force per square meter"),
    (0x21020, "ton force per square centimeter"),
    (0x21021, "ton force per square meter"),
    (0x21022, "ton force per square foot"),
    (0x21023, "pound force per square inch"),
    (0x21024, "foot of water"),
    (0x21025, "kip per square inch"),
    (0x21026, "kip per square foot"),
    (0x21027, "pound force per square foot"),
    (0x21028, "gigapascal"),
    (0x21029, "dyne per square centimeter"),
    (0x2102a, "newton per square micrometer"),
    (0x22001, "meter per newton"),
    (0x22002, "meter per kilonewton"),
    (0x22003, "foot per kip"),
    (0x23001, "square meter per newton"),
    (0x23002, "square meter per kilonewton"),
    (0x23003, "square foot per kip"),
    (0x24001, "cubic meter per newton"),
    (0x24002, "cubic meter per kilonewton"),
    (0x24003, "cubic foot per kip"),
    (0x25001, "newton‐meter per meter"),
    (0x25002, "decanewton‐meter per meter"),
    (0x25003, "kilonewton‐meter per meter"),
    (0x25004, "meganewton‐meter per meter"),
    (0x25005, "kip‐foot per foot"),
    (0x25006, "kilogram force‐meter per meter"),
    (0x25007, "ton force‐meter per meter"),
    (0x25008, "pound‐force foot per foot"),
    (0x26001, "ohm"),
    (0x26002, "kilohm"),
    (0x26003, "gigaohm"),
    (0x26004, "megohm"),
    (0x26005, "microohm"),
    (0x26006, "milliohm"),
    (0x27001, "siemens"),
    (0x27002, "mho"),
    (0x28001, "meter per second"),
    (0x28002, "millimeter per second"),
    (0x28003, "centimeter per second"),
    (0x28004, "meter per minute"),
    (0x28005, "inch per second"),
    (0x28006, "foot per second"),
    (0x28007, "inch per minute"),
    (0x28008, "foot per minute"),
    (0x28009, "kilometer per hour"),
    (0x2800a, "mile per hour"),
    (0x2800b, "centimeter per minute"),
    (0x2800c, "foot per hour"),
    (0x2800d, "inch per hour"),
    (0x2800e, "kilometer per minute"),
    (0x2800f, "kilometer per second"),
    (0x28010, "knot"),
    (0x28011, "knot (UK)"),
    (0x28012, "meter per hour"),
    (0x28013, "mile per minute"),
    (0x28014, "mile per second"),
    (0x28015, "survey mile per hour"),
    (0x28016, "survey foot per second"),
    (0x29001, "byte"),
    (0x29002, "bit"),
    (0x29003, "kilobyte"),
    (0x29004, "megabyte"),
    (0x29005, "gigabyte"),
    (0x29006, "terabyte"),
    (0x29007, "kibibyte"),
    (0x29008, "mebibyte"),
    (0x29009, "gibibyte"),
    (0x2900a, "tebibyte"),
    (0x2900b, "kilobit"),
    (0x2900c, "megabit"),
    (0x2900d, "gigabit"),
    (0x2900e, "petabyte"),
    (0x2900f, "pebibyte"),
    (0x29010, "exabyte"),
    (0x29011, "exbibyte"),
    (0x29012, "zettabyte"),
    (0x29013, "zebibyte"),
    (0x29014, "yottabyte"),
    (0x29015, "yobibyte"),
    (0x2a001, "kelvin"),
    (0x2a002, "degree Celsius"),
    (0x2a003, "degree Fahrenheit"),
    (0x2a004, "degree Rankine"),
    (0x2b001, "celsius per minute"),
    (0x2b002, "fahrenheit per minute"),
    (0x2c001, "second"),
    (0x2c002, "yottasecond"),
    (0x2c003, "zettasecond"),
    (0x2c004, "exasecond"),
    (0x2c005, "petasecond"),
    (0x2c006, "terasecond"),
    (0x2c007, "gigasecond"),
    (0x2c008, "megasecond"),
    (0x2c009, "kilosecond"),
    (0x2c00a, "hectosecond"),
    (0x2c00b, "decasecond"),
    (0x2c00c, "decisecond"),
    (0x2c00d, "centisecond"),
    (0x2c00e, "millisecond"),
    (0x2c00f, "microsecond"),
    (0x2c010, "nanosecond"),
    (0x2c011, "picosecond"),
    (0x2c012, "femtosecond"),
    (0x2c013, "attosecond"),
    (0x2c014, "zeptosecond"),
    (0x2c015, "yoctosecond"),
    (0x2c016, "minute"),
    (0x2c017, "hour"),
    (0x2c018, "day"),
    (0x2c019, "week"),
    (0x2c01a, "fortnight"),
    (0x2c01b, "month"),
    (0x2c01c, "month (hollow)"),
    (0x2c01d, "month (full)"),
    (0x2c01e, "year"),
    (0x2c01f, "year (Gregorian)"),
    (0x2c020, "year (Julian)"),
    (0x2c021, "sidereal year"),
    (0x2c022, "tropical year"),
    (0x2c023, "annum"),
    (0x2c024, "decade"),
    (0x2c025, "century"),
    (0x2c026, "century (Julian)"),
    (0x2c027, "millenium"),
    (0x2c028, "millenium (Gregorian)"),
    (0x2c029, "millenium (Julian)"),
    (0x2d001, "newton meter (torque)"),
    (0x2d002, "newton centimeter (torque)"),
    (0x2d003, "newton decameter (torque)"),
    (0x2d004, "foot pound (torque)"),
    (0x2d005, "inch pound (torque)"),
    (0x2d006, "meter kilogram (torque)"),
    (0x2d007, "centimeter kilogram (torque)"),
    (0x2d008, "inch ounce (torque)"),
    (0x2d009, "gram centimeter (torque)"),
    (0x2d00a, "decanewton meter (torque)"),
    (0x2d00b, "kilonewton meter (torque)"),
    (0x2d00c, "meganewton meter (torque)"),
    (0x2d00d, "kip foot (torque)"),
    (0x2d00e, "kilogram force meter (torque)"),
    (0x2d00f, "ton force meter (torque)"),
    (0x2d010, "pound force foot (torque)"),
    (0x2e001, "poise"),
    (0x2e002, "centipoise"),
    (0x2e003, "pascal second"),
    (0x2e004, "pound mass per foot second"),
    (0x2e005, "pound mass per foot hour"),
    (0x2f001, "stoke"),
    (0x2f002, "centistoke"),
    (0x30001, "meter per second squared"),
    (0x30002, "foot per second squared"),
    (0x30003, "survey foot per second squared"),
    (0x31001, "volt"),
    (0x31002, "kilovolt"),
    (0x31003, "microvolt"),
    (0x31004, "millivolt"),
    (0x32001, "volt (electrical potential)"),
    (0x32002, "abvolt"),
    (0x32003, "statvolt"),
    (0x33001, "candela"),
    (0x33002, "lumen per steradian"),
    (0x33003, "candlepower"),
    (0x34001, "Lux (Illuminance)"),
    (0x34002, "footcandle"),
    (0x35001, "lumen second"),
    (0x35002, "talbots"),
    (0x36001, "luminous power"),
    (0x36002, "lumen"),
    (0x37001, "candela per square meter"),
    (0x37002, "foot lambert"),
    (0x37003, "candela per square foot"),
    (0x38001, "lux (emittance)"),
    (0x39001, "lumen per watt"),
    (0x3a001, "pascal per meter"),
    (0x3a002, "inch of water per 100foot"),
    (0x3a003, "foot of water per 100foot"),
    (0x3a004, "inch of mercury per 100foot"),
    (0x3a005, "millimeter of mercury per 100foot"),
    (0x3b001, "newton meter per degree"),
    (0x3b002, "kip foot per degree"),
    (0x3b003, "kilonewton meter per degree"),
    (0x3c001, "newton meter per degree per meter"),
    (0x3c002, "kip foot per degree per foot"),
    (0x3c003, "kilonewton meter per degree per meter"),
    (0x3d001, "watt per square meter kelvin"),
    (
        0x3d002,
        "british thermal unit per hour square foot fahrenheit",
    ),
    (0x3e001, "cubic meter per second square meter"),
    (0x3e002, "cubic foot per minute square foot"),
    (0x3e003, "liter per second square meter"),
    (0x3f001, "cubic meter per second cubic meter"),
    (0x3f002, "cubic foot per minute cubic foot"),
    (0x3f003, "liter per second cubic meter"),
    (0x40001, "cubic meter per second watt"),
    (0x40002, "cubic foot per minute ton of refrigeration"),
    (0x40003, "liter per second kilowatt"),
    (0x41001, "square meter per watt"),
    (0x41002, "square foot per ton of refrigeration"),
    (0x41003, "square meter per kilowatt"),
    (
        0x41004,
        "square foot per thousand british thermal unit per hour",
    ),
    (0x42001, "square second per meter kilogram"),
    (0x42002, "inverse kilonewton"),
    (0x42003, "inverse kip"),
    (0x43001, "inverse fahrenheit"),
    (0x43002, "inverse celsius"),
    (0x43003, "micrometer per meter celsius"),
    (0x43004, "microinch per inch fahrenheit"),
    (0x44001, "oersted"),
    (0x44002, "Ampere per meter"),
    (0x45001, "watt per meter kelvin"),
    (0x45002, "watt per meter celsius"),
    (0x45003, "newton per second celsius"),
    (0x45004, "dyne per second celsius"),
    (0x45005, "BTU inch per square foot hour fahrenheit"),
    (0x45006, "BTU per inch second fahrenheit"),
    (0x45007, "BTU per foot second fahrenheit"),
    (0x45008, "BTU per foot hour fahrenheit"),
    (0x46001, "joule per gram celsius"),
    (0x46002, "joule per kilogram celsius"),
    (0x46003, "square millimeter per square second celsius"),
    (0x46004, "erg per gram celsius"),
    (0x46005, "square micrometer per square second celsius"),
    (0x46006, "BTU per pound fahrenheit"),
    (0x47001, "nanogram per pascal second square meter"),
    (0x47002, "grain per square foot hour inches mercury"),
    (0x48001, "ohm meter"),
    (0x49001, "joule per gram"),
    (0x49002, "joule per kilogram"),
    (0x49003, "BTU per pound"),
    (0x4a001, "kg CO2e per meter"),
    (0x4a002, "kg CO2e per foot"),
    (0x4a003, "t CO2e per meter"),
    (0x4a004, "t CO2e per foot"),
    (0x4b001, "kg CO2e per square meter"),
    (0x4b002, "kg CO2e per square foot"),
    (0x4b003, "t CO2e per square meter"),
    (0x4b004, "t CO2e per square foot"),
    (0x4c001, "kg CO2e per cubic meter"),
    (0x4c002, "kg CO2e per cubic foot"),
    (0x4c003, "t CO2e per cubic meter"),
    (0x4c004, "t CO2e per cubic foot"),
    (0x4d001, "kg CO2e per kiloWatthour"),
    (0x4d002, "kg CO2e per megaWatthour"),
    (0x4d003, "kg CO2e per British Thermal Unit"),
    (0x4d004, "kg CO2e per thousand British Thermal Unit"),
    (0x4d005, "kg CO2e per million British Thermal Unit"),
    (0x4d006, "t CO2e per kiloWatthour"),
    (0x4d007, "t CO2e per megaWatthour"),
    (0x4d008, "t CO2e per British Thermal Unit"),
    (0x4d009, "t CO2e per thousand British Thermal Unit"),
    (0x4d00a, "t CO2e per million British Thermal Unit"),
    (0x4e001, "kg CO2e per kilogram"),
    (0x4e002, "kg CO2e per pound"),
    (0x4e003, "t CO2e per kilogram"),
    (0x4e004, "t CO2e per pound"),
    (0x4f001, "kg CO2e per item"),
    (0x4f002, "t CO2e per item"),
];

/// The display name for `id` in a sorted `(id, name)` table; a miss reads as an empty name,
/// as the product lookup does.
pub(super) fn lookup_display_name<'a, T: Ord + Copy>(table: &'a [(T, &'a str)], id: T) -> &'a str {
    match table.binary_search_by_key(&id, |&(k, _)| k) {
        Ok(i) => table[i].1,
        Err(_) => "",
    }
}

/// The display-length rule: the UTF-16 code-unit count, plus one for the terminator when the
/// name is non-empty.
fn display_len(text: &str) -> u64 {
    let n = text.encode_utf16().count();
    if n != 0 { n as u64 + 1 } else { 0 }
}

/// The product `StringUtil::QStringToWchar` copy rule: `text` is written into `buf` as UTF-16
/// code units with a NUL terminator; `capacity` is the buffer size in code units (the product
/// callers truncate it to 32 bits) and -1 means unlimited. Returns the number of code units
/// written before the terminator. The product also writes the terminator when `capacity` is
/// 0, which a Rust reference cannot express for a zero-length buffer; that write is skipped.
fn string_to_wchar(text: &str, buf: &mut [u16], capacity: i32) -> i32 {
    if capacity == 0 {
        if let Some(slot) = buf.first_mut() {
            *slot = 0;
        }
        return 0;
    }
    let units = text.encode_utf16().count();
    let written = if capacity == -1 || units < capacity as usize {
        units
    } else {
        (capacity - 1) as usize
    };
    for (slot, unit) in buf.iter_mut().zip(text.encode_utf16()).take(written) {
        *slot = unit;
    }
    if let Some(slot) = buf.get_mut(written) {
        *slot = 0;
    }
    written as i32
}

/// The product symbol branch of `GetDisplayName`: the symbol's catalog text plus the NUL
/// terminator is copied only when it fits (`wcslen < capacity`, an unsigned 64-bit compare);
/// a symbol without catalog text, or text that does not fit, fails.
fn symbol_display_name(id: u32, buf: &mut [u16]) -> Result<(), ErrorCode> {
    // A plain unit id would select the unit's kind-1 symbol; the dispatch routes plain unit
    // ids to the unit table, so this OR is unreachable from `display_name` (ported for
    // fidelity).
    let id = if is_unit(id) { id | 0x10_0000 } else { id };
    let text = super::symbol_text(id).ok_or(ErrorCode::NotFound)?.as_str();
    let units = text.encode_utf16().count();
    if units >= buf.len() {
        return Err(ErrorCode::NotFound);
    }
    for (slot, unit) in buf.iter_mut().zip(text.encode_utf16()).take(units) {
        *slot = unit;
    }
    buf[units] = 0;
    Ok(())
}

/// The product symbol branch of `GetDisplayNameLength`: the symbol's catalog text length,
/// plus one for the terminator when non-empty; a symbol without catalog text fails.
fn symbol_display_name_length(id: u32) -> Result<u64, ErrorCode> {
    // The same plain-unit-id OR as above: unreachable from `display_name_length`.
    let id = if is_unit(id) { id | 0x10_0000 } else { id };
    let text = super::symbol_text(id).ok_or(ErrorCode::NotFound)?.as_str();
    Ok(display_len(text))
}
