//! Value formatter and parser of the material engine.
//!
//! A [`UnitsFormatter`] carries number punctuation, the numeric format and precision, per-group
//! default units, per-unit default symbols and per-symbol display/parse string overrides. The
//! punctuation does not come from the locale: every formatter starts from the same fixed
//! defaults whatever locale name it is created with.

use core::fmt::Write as _;
use std::sync::OnceLock;

use super::converter::{ErrorCode, find_converter};
use super::ids::{GroupId, SymbolId};
use super::number::{
    NumberFormat, NumberStyle, RAW_CAPACITY, StackBuf, c_printf, format_uses_grouping, post_process,
};
use super::patterns::{self, Pattern};
use super::{DEGREE_ID, DIMENSIONLESS_TAG, DimTag, symbol_rows, unit, unit_index, unit_rows};

/// Bit 0 of the formatting flags: render with zero decimals instead of the formatter's
/// precision.
pub const FLAG_ZERO_PRECISION: u32 = 1;

/// Text placed between a formatted number and its unit symbol. Confirmed: a single space, per
/// the decoded separator field and the recorded outputs (`0.5906 in`, `45.0 deg`,
/// `15.00000000 mm`) — resolved (UNCERTAIN.md item 20).
pub const VALUE_SYMBOL_SEPARATOR: &str = " ";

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

    /// The display string of a symbol: the override if one is set, else the catalog text.
    ///
    /// # Errors
    /// [`ErrorCode::NotFound`] when the symbol is neither overridden nor in the catalog.
    pub fn symbol_formatting_string(&self, symbol: SymbolId) -> Result<&str, ErrorCode> {
        if let Some((_, s)) = self.formatting_strings.iter().find(|(id, _)| *id == symbol) {
            return Ok(s);
        }
        super::symbol_text(symbol)
            .map(|t| t.as_str())
            .ok_or(ErrorCode::NotFound)
    }

    /// Overrides the display string of a symbol.
    pub fn set_symbol_formatting_string(&mut self, symbol: SymbolId, text: &str) {
        set_override(&mut self.formatting_strings, symbol, text);
    }

    /// The parse string of a symbol: the override if one is set, else the catalog text.
    ///
    /// # Errors
    /// [`ErrorCode::NotFound`] when the symbol is neither overridden nor in the catalog.
    pub fn symbol_parsing_string(&self, symbol: SymbolId) -> Result<&str, ErrorCode> {
        if let Some((_, s)) = self.parsing_strings.iter().find(|(id, _)| *id == symbol) {
            return Ok(s);
        }
        super::symbol_text(symbol)
            .map(|t| t.as_str())
            .ok_or(ErrorCode::NotFound)
    }

    /// Overrides the parse string of a symbol: the catalog text no longer parses as this
    /// symbol, `text` does.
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
    /// written, or `None` (the native -1) when `buf` is shorter than the rendering plus one.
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
        let v = if value == 0.0 { 0.0 } else { value };
        let precision = self.precision(flags);
        let Some(letter) = format.conversion_letter() else {
            return self.write_fraction(out, v, precision);
        };
        let mut raw = StackBuf::<RAW_CAPACITY>::new();
        c_printf(&mut raw, v, letter, precision as usize)?;
        post_process(out, raw.as_str(), &self.style(format))
    }

    fn write_sign<W: core::fmt::Write>(&self, out: &mut W, negative: bool) -> core::fmt::Result {
        if negative {
            if self.include_negative_sign_in_number {
                out.write_str(&self.negative_sign)?;
            }
        } else if self.include_positive_sign_in_number {
            out.write_str(&self.positive_sign)?;
        }
        Ok(())
    }

    fn write_fraction<W: core::fmt::Write>(
        &self,
        out: &mut W,
        v: f64,
        precision: u32,
    ) -> core::fmt::Result {
        let den = patterns::fraction_denominator(precision);
        let (whole, num, d) = patterns::split_fraction(v.abs(), den);
        self.write_sign(out, v < 0.0 && (whole != 0 || num != 0))?;
        patterns::write_mixed(out, whole, num, d, " ", &self.native_digits)
    }

    /// Formats `value` (expressed in `unit_id`) with the unit's symbol, appending to `out`.
    ///
    /// The symbol is the unit's default symbol if set, else symbol kind 1. A symbol without
    /// catalog text displays as the unit's global name. Pattern symbols (feet-inch,
    /// degree-minute-second, bearings) render the value in their layout. On the parse side the
    /// bare-number chain is confirmed: a bare number uses the default symbol else the kind-1
    /// fallback (unit id | 0x100000), and a symbol that does not implement the parse interface
    /// makes the parser fail; the display-side fallback to the global name is not decoded
    /// (UNCERTAIN.md item 17).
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
        let text: &str = match self.symbol_formatting_string(symbol) {
            Ok(t) => t,
            Err(_) => info.global_name(),
        };
        if let Some(p) = Pattern::from_text(text) {
            return self
                .write_pattern(out, value, p, info.global_name(), flags)
                .map_err(|_| ErrorCode::ParseFailure);
        }
        self.format_number(value, flags, out)?;
        out.push_str(VALUE_SYMBOL_SEPARATOR);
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
        let neg = value < 0.0;
        let a = value.abs();
        let precision = self.precision(flags);
        let native = &self.native_digits;
        let fixed = |w: &mut W, x: f64| self.write_number(w, x, NumberFormat::FixedPoint, flags);
        match p {
            Pattern::PrimeDouble | Pattern::PrimeDashDouble => {
                let per = patterns::minor_per_major(unit_name == "Inch");
                let (major, minor) = split_major_minor(a, per, precision);
                self.write_sign(out, neg)?;
                patterns::write_native_int(out, major, native)?;
                out.write_char('′')?;
                if p == Pattern::PrimeDashDouble {
                    out.write_char('–')?;
                }
                fixed(out, minor)?;
                out.write_char('″')
            }
            Pattern::PrimeFraction | Pattern::PrimeDashFraction => {
                let den = patterns::fraction_denominator(precision);
                let total_frac = patterns::split_fraction(a, den);
                let inches_total = total_frac.0;
                let feet = inches_total / 12;
                let inch_whole = inches_total % 12;
                self.write_sign(out, neg)?;
                patterns::write_native_int(out, feet, native)?;
                out.write_char('′')?;
                if p == Pattern::PrimeDashFraction {
                    out.write_char('–')?;
                }
                patterns::write_mixed(out, inch_whole, total_frac.1, total_frac.2, " ", native)?;
                out.write_char('″')
            }
            Pattern::Fraction | Pattern::DashFraction => {
                let den = patterns::fraction_denominator(precision);
                let (w, n, d) = patterns::split_fraction(a, den);
                self.write_sign(out, neg && (w != 0 || n != 0))?;
                let sep = if p == Pattern::DashFraction { "-" } else { " " };
                patterns::write_mixed(out, w, n, d, sep, native)?;
                out.write_char('″')
            }
            Pattern::DegreeMinuteSecond | Pattern::DegreeLetter => {
                let (d, m, s) = split_dms(a, precision);
                self.write_sign(out, neg)?;
                patterns::write_native_int(out, d, native)?;
                out.write_char(if p == Pattern::DegreeLetter {
                    'd'
                } else {
                    '°'
                })?;
                patterns::write_native_int(out, m, native)?;
                out.write_char('′')?;
                fixed(out, s)?;
                out.write_char('″')
            }
            Pattern::Bearing => {
                let az = a.rem_euclid(360.0);
                let (ns, angle, ew) = if az <= 90.0 {
                    ('N', az, 'E')
                } else if az <= 180.0 {
                    ('S', 180.0 - az, 'E')
                } else if az <= 270.0 {
                    ('S', az - 180.0, 'W')
                } else {
                    ('N', 360.0 - az, 'W')
                };
                let (d, m, s) = split_dms(angle, precision);
                out.write_char(ns)?;
                out.write_char(' ')?;
                patterns::write_native_int(out, d, native)?;
                out.write_char('°')?;
                patterns::write_native_int(out, m, native)?;
                out.write_char('′')?;
                fixed(out, s)?;
                out.write_char('″')?;
                out.write_char(' ')?;
                out.write_char(ew)
            }
        }
    }

    /// Parses `text` as a quantity and returns it in `unit_id`.
    ///
    /// The text is split into parse symbols by longest match (numbers, unit symbols, operators,
    /// spaces, dashes), evaluated against the target unit's dimension tag, and converted into
    /// the unit. A bare number is accepted as an SI value when the target tag is all zero;
    /// otherwise it takes the formatter's default unit of the target group (or unit 1 of the
    /// group) through that unit's default symbol (or symbol kind 1).
    ///
    /// # Errors
    /// [`ErrorCode::ParseFailure`] for any failure (including an unknown target unit).
    pub fn parse(&self, text: &str, unit_id: u32) -> Result<f64, ErrorCode> {
        let conv = find_converter(unit_id).ok_or(ErrorCode::ParseFailure)?;
        let tag = *conv.tag();
        let si = self
            .parse_core(text, &tag, Some(unit_id & 0xff000))
            .map_err(|_| ErrorCode::ParseFailure)?;
        conv.convert_to(si, &tag)
            .map_err(|_| ErrorCode::ParseFailure)
    }

    /// Parses `text` against a raw dimension tag and returns the SI value. A bare number takes
    /// its group from [`find_unit_group`](super::find_unit_group) on the tag.
    ///
    /// # Errors
    /// [`ErrorCode::ParseFailure`] for any failure.
    pub fn parse_si(&self, text: &str, tag: &DimTag) -> Result<f64, ErrorCode> {
        self.parse_core(text, tag, None)
            .map_err(|_| ErrorCode::ParseFailure)
    }

    /// The symbol parser. Returns the SI value, or the parser's own failure code (1 when the
    /// bare-number default symbol is not a parse symbol, 2 otherwise).
    fn parse_core(&self, text: &str, tag: &DimTag, group: Option<GroupId>) -> Result<f64, i32> {
        let mut toks = [Tok::Space; MAX_TOKENS];
        let n = self.tokenize(text.trim(), tag, &mut toks)?;
        let toks = &toks[..n];
        if toks.is_empty() {
            return Err(2);
        }
        let wide_tag = widen(tag);
        match evaluate(toks) {
            Ok(q) if q.tag == wide_tag => return Ok(q.value),
            Ok(_) | Err(()) => {}
        }
        // A lone number in a dimensioned context: append the default symbol and retry.
        if let [Tok::Number(v)] = toks {
            if *tag == DIMENSIONLESS_TAG {
                return Ok(*v);
            }
            let g = match group {
                Some(g) => g,
                None => super::find_unit_group(tag),
            };
            let unit_id = self.default_unit(g).unwrap_or(g | 1);
            let explicit = self.default_symbol(unit_id);
            let symbol = explicit.unwrap_or(unit_id | 0x10_0000);
            // An explicitly chosen default symbol must be a parse symbol (a catalog symbol or
            // an override). The kind-1 fallback stands for the unit itself.
            if explicit.is_some() && self.symbol_parsing_string(symbol).is_err() {
                return Err(1);
            }
            let Some(idx) = unit_index(symbol & 0xfffff) else {
                return Err(1);
            };
            let q = evaluate(&[Tok::Number(*v), Tok::Unit(idx)]).map_err(|()| 2)?;
            if q.tag == wide_tag {
                return Ok(q.value);
            }
        }
        Err(2)
    }

    fn tokenize(
        &self,
        text: &str,
        tag: &DimTag,
        out: &mut [Tok; MAX_TOKENS],
    ) -> Result<usize, i32> {
        let mut n = 0usize;
        let mut i = 0usize;
        let bytes_len = text.len();
        while i < bytes_len {
            let rest = &text[i..];
            let c = rest.chars().next().unwrap_or(' ');
            if c.is_whitespace() {
                if n > 0 && !matches!(out[n - 1], Tok::Space) {
                    push_tok(out, &mut n, Tok::Space)?;
                }
                i += c.len_utf8();
                continue;
            }
            let unit_match = self.longest_unit(rest, tag);
            let unit_len = unit_match.map_or(0, |(len, _)| len);
            // The negative sign belongs to a number only at the start of the input; elsewhere a
            // dash is a separator.
            let number_len = self.number_prefix_len(rest, n == 0);
            let op = operator(c);
            let op_len = if op.is_some() { c.len_utf8() } else { 0 };
            if number_len > 0 && number_len >= unit_len {
                let v = self.parse_number(&rest[..number_len]).ok_or(2)?;
                push_tok(out, &mut n, Tok::Number(v))?;
                i += number_len;
            } else if let Some((len, idx)) = unit_match.filter(|&(len, _)| len >= op_len) {
                push_tok(out, &mut n, Tok::Unit(idx))?;
                i += len;
            } else if let Some(t) = op {
                push_tok(out, &mut n, t)?;
                i += op_len;
            } else {
                return Err(2);
            }
        }
        if n > 0 && matches!(out[n - 1], Tok::Space) {
            n -= 1;
        }
        Ok(n)
    }

    /// Length of a number at the start of `s` (negative or positive sign when `allow_sign`,
    /// native digits with group separators, decimal separator, exponent). An `e`/`E` is an
    /// exponent only when no longer unit symbol starts there.
    fn number_prefix_len(&self, s: &str, allow_sign: bool) -> usize {
        let mut i = 0usize;
        let neg = self.negative_sign.as_str();
        let pos = self.positive_sign.as_str();
        if allow_sign {
            if !neg.is_empty() && s.starts_with(neg) {
                i += neg.len();
            } else if !pos.is_empty() && s.starts_with(pos) {
                i += pos.len();
            }
        }
        let mut digits = 0usize;
        let mut seen_decimal = false;
        loop {
            let rest = &s[i..];
            if let Some(c) = rest.chars().next()
                && self.digit_value(c).is_some()
            {
                i += c.len_utf8();
                digits += 1;
                continue;
            }
            if !seen_decimal
                && !self.decimal_separator.is_empty()
                && rest.starts_with(self.decimal_separator.as_str())
            {
                let after = &rest[self.decimal_separator.len()..];
                if after
                    .chars()
                    .next()
                    .is_some_and(|c| self.digit_value(c).is_some())
                    || digits > 0
                {
                    seen_decimal = true;
                    i += self.decimal_separator.len();
                    continue;
                }
            }
            if digits > 0
                && !seen_decimal
                && !self.group_separator.is_empty()
                && rest.starts_with(self.group_separator.as_str())
            {
                let after = &rest[self.group_separator.len()..];
                if after
                    .chars()
                    .next()
                    .is_some_and(|c| self.digit_value(c).is_some())
                {
                    i += self.group_separator.len();
                    continue;
                }
            }
            break;
        }
        if digits == 0 {
            return 0;
        }
        // Exponent.
        let rest = &s[i..];
        if let Some(c) = rest.chars().next()
            && (c == 'e' || c == 'E')
        {
            // A unit symbol longer than the exponent marker wins (longest match).
            if self.longest_unit_any(rest).is_some_and(|len| len > 1) {
                return i;
            }
            let mut j = 1usize;
            let after = &rest[1..];
            if !neg.is_empty() && after.starts_with(neg) {
                j += neg.len();
            } else if !self.positive_sign.is_empty()
                && after.starts_with(self.positive_sign.as_str())
            {
                j += self.positive_sign.len();
            }
            let mut ed = 0usize;
            while let Some(c) = rest[j..].chars().next() {
                if self.digit_value(c).is_some() {
                    j += c.len_utf8();
                    ed += 1;
                } else {
                    break;
                }
            }
            if ed > 0 {
                i += j;
            }
        }
        i
    }

    fn digit_value(&self, c: char) -> Option<u32> {
        self.native_digits
            .iter()
            .position(|&d| d == c)
            .map(|p| p as u32)
    }

    /// Converts a number token to f64 by mapping it onto ASCII.
    fn parse_number(&self, s: &str) -> Option<f64> {
        let mut buf = StackBuf::<RAW_CAPACITY>::new();
        let mut i = 0usize;
        let neg = self.negative_sign.as_str();
        if !neg.is_empty() && s.starts_with(neg) {
            buf.write_char('-').ok()?;
            i += neg.len();
        } else if !self.positive_sign.is_empty() && s.starts_with(self.positive_sign.as_str()) {
            i += self.positive_sign.len();
        }
        let mut in_exp = false;
        while i < s.len() {
            let rest = &s[i..];
            let c = rest.chars().next()?;
            if let Some(d) = self.digit_value(c) {
                buf.write_char(char::from_digit(d, 10)?).ok()?;
                i += c.len_utf8();
            } else if !in_exp
                && !self.decimal_separator.is_empty()
                && rest.starts_with(self.decimal_separator.as_str())
            {
                buf.write_char('.').ok()?;
                i += self.decimal_separator.len();
            } else if !in_exp
                && !self.group_separator.is_empty()
                && rest.starts_with(self.group_separator.as_str())
            {
                i += self.group_separator.len();
            } else if c == 'e' || c == 'E' {
                in_exp = true;
                buf.write_char('e').ok()?;
                i += 1;
                let r = &s[i..];
                if !neg.is_empty() && r.starts_with(neg) {
                    buf.write_char('-').ok()?;
                    i += neg.len();
                } else if !self.positive_sign.is_empty()
                    && r.starts_with(self.positive_sign.as_str())
                {
                    i += self.positive_sign.len();
                }
            } else {
                return None;
            }
        }
        buf.as_str().parse::<f64>().ok()
    }

    /// The longest unit symbol at the start of `s`, as `(byte_len, unit_index)`. Among symbols
    /// with the same text, the one whose unit's tag equals `tag` is preferred, else the first in
    /// table order.
    fn longest_unit(&self, s: &str, tag: &DimTag) -> Option<(usize, u16)> {
        let index = symbol_index();
        let mut best: Option<(usize, u16)> = None;
        // Per-instance parse-string overrides.
        for (sym, text) in &self.parsing_strings {
            if !text.is_empty()
                && s.starts_with(text.as_str())
                && best.is_none_or(|(l, _)| text.len() > l)
                && let Some(idx) = unit_index(sym & 0xfffff)
            {
                best = Some((text.len(), idx));
            }
        }
        let max = index.max_len.min(s.len());
        let mut len = max;
        while len > 0 {
            if s.is_char_boundary(len) && best.is_none_or(|(l, _)| len > l) {
                let cand = &s[..len];
                if let Some(idx) = self.lookup_exact(index, cand, tag) {
                    best = Some((len, idx));
                    break;
                }
            }
            len -= 1;
        }
        best
    }

    /// Length of the longest unit symbol at the start of `s`, regardless of tag.
    fn longest_unit_any(&self, s: &str) -> Option<usize> {
        self.longest_unit(s, &DIMENSIONLESS_TAG).map(|(l, _)| l)
    }

    fn lookup_exact(&self, index: &SymbolIndex, text: &str, tag: &DimTag) -> Option<u16> {
        let entries = &index.entries;
        let lo = entries.partition_point(|e| e.0 < text);
        let mut first: Option<u16> = None;
        for e in entries[lo..].iter().take_while(|e| e.0 == text) {
            let row = &symbol_rows()[e.1 as usize];
            let sym_id = (u32::from(row.kind) << 20) | unit_rows()[row.unit as usize].id;
            if self.parsing_strings.iter().any(|(id, _)| *id == sym_id) {
                continue;
            }
            if unit_rows()[row.unit as usize].tag == *tag {
                return Some(row.unit);
            }
            first.get_or_insert(row.unit);
        }
        first
    }
}

fn set_override(list: &mut Vec<(SymbolId, String)>, symbol: SymbolId, text: &str) {
    match list.iter_mut().find(|(id, _)| *id == symbol) {
        Some(e) => text.clone_into(&mut e.1),
        None => list.push((symbol, text.to_owned())),
    }
}

/// Splits a value into a whole major part and a minor remainder rounded to `precision`
/// decimals, carrying into the major part when the remainder rounds up to a full major unit.
fn split_major_minor(a: f64, per: f64, precision: u32) -> (u64, f64) {
    let mut major = (a / per).floor();
    let mut minor = a - major * per;
    let scale = 10f64.powi(precision as i32);
    if (minor * scale).round() / scale >= per {
        major += 1.0;
        minor = 0.0;
    }
    (major.max(0.0) as u64, minor.max(0.0))
}

fn split_dms(deg: f64, precision: u32) -> (u64, u64, f64) {
    let (d, rem_min) = split_major_minor(deg * 60.0, 60.0, 9);
    let (m, s) = split_major_minor(rem_min * 60.0, 60.0, precision);
    let (d, m) = if m >= 60 { (d + 1, m - 60) } else { (d, m) };
    (d, m, s)
}

#[derive(Debug, Clone, Copy)]
enum Tok {
    Number(f64),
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
}

fn operator(c: char) -> Option<Tok> {
    Some(match c {
        '*' | '·' | '×' => Tok::Mul,
        '/' => Tok::Div,
        '^' => Tok::Caret,
        '²' => Tok::Square,
        '³' => Tok::Cube,
        '(' => Tok::LParen,
        ')' => Tok::RParen,
        '-' | '–' => Tok::Dash,
        _ => return None,
    })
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
            .map(|(i, r)| (r.text.as_str(), i as u16))
            .collect();
        // The degree sign is a parse symbol of its own and stands for the degree.
        if let Some(row) = symbol_rows()
            .iter()
            .position(|r| unit_rows()[r.unit as usize].id == DEGREE_ID && r.kind == 2)
        {
            entries.push(("°", row as u16));
        }
        entries.sort_by(|a, b| a.0.cmp(b.0).then(a.1.cmp(&b.1)));
        let max_len = entries.iter().map(|e| e.0.len()).max().unwrap_or(0);
        SymbolIndex { entries, max_len }
    })
}

#[derive(Debug, Clone, Copy)]
struct Quantity {
    value: f64,
    tag: WideTag,
    has_unit: bool,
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
    fn peek_at(&self, k: usize) -> Option<Tok> {
        self.toks.get(self.pos + k).copied()
    }
    fn bump(&mut self) -> Option<Tok> {
        let t = self.peek();
        self.pos += 1;
        t
    }
}

/// Evaluates the parse symbols: one or more segments `number [unit-expression]`, separated by
/// spaces or dashes, summed in SI. All segments must carry the same tag. A segment's number may
/// be a fraction (`1/2`) or a mixed number (`3 1/2`, `3-1/2`).
fn evaluate(toks: &[Tok]) -> Result<Quantity, ()> {
    let mut c = Cursor { toks, pos: 0 };
    let mut total: Option<Quantity> = None;
    let mut first_negative = false;
    let mut segments = 0usize;
    while c.peek().is_some() {
        if segments > 0 && matches!(c.peek(), Some(Tok::Space | Tok::Dash)) {
            c.bump();
            if matches!(c.peek(), Some(Tok::Space)) {
                c.bump();
            }
        }
        let n = read_numeric(&mut c)?;
        if segments == 0 {
            first_negative = n.is_sign_negative();
        } else if n.is_sign_negative() {
            return Err(());
        }
        let has_unit = matches!(c.peek(), Some(Tok::Unit(_) | Tok::LParen))
            || (matches!(c.peek(), Some(Tok::Space))
                && matches!(c.peek_at(1), Some(Tok::Unit(_) | Tok::LParen)));
        let q = if has_unit {
            if matches!(c.peek(), Some(Tok::Space)) {
                c.bump();
            }
            let u = read_unit_expr(&mut c)?;
            let value = match u.lone.map(|i| unit_rows()[i as usize]) {
                Some(row) => match row.offset {
                    Some(o) => n * row.factor + o,
                    None => n * row.factor,
                },
                None => n * u.factor,
            };
            Quantity {
                value,
                tag: u.tag,
                has_unit: true,
            }
        } else {
            Quantity {
                value: n,
                tag: [0; 7],
                has_unit: false,
            }
        };
        total = Some(match total {
            None => q,
            // Later segments continue the first one: `-5′3″` is minus five feet three inches.
            Some(t) if t.has_unit && q.has_unit && t.tag == q.tag => {
                let v = if first_negative {
                    t.value - q.value
                } else {
                    t.value + q.value
                };
                Quantity { value: v, ..t }
            }
            Some(_) => return Err(()),
        });
        segments += 1;
    }
    total.ok_or(())
}

fn read_numeric(c: &mut Cursor<'_>) -> Result<f64, ()> {
    let Some(Tok::Number(a)) = c.bump() else {
        return Err(());
    };
    // a/b
    if let (Some(Tok::Div), Some(Tok::Number(b))) = (c.peek(), c.peek_at(1)) {
        c.pos += 2;
        return Ok(a / b);
    }
    // a b/c or a-b/c
    if let (
        Some(Tok::Space | Tok::Dash),
        Some(Tok::Number(b)),
        Some(Tok::Div),
        Some(Tok::Number(d)),
    ) = (c.peek(), c.peek_at(1), c.peek_at(2), c.peek_at(3))
        && b >= 0.0
    {
        c.pos += 4;
        let f = b / d;
        return Ok(if a.is_sign_negative() { a - f } else { a + f });
    }
    Ok(a)
}

fn read_unit_expr(c: &mut Cursor<'_>) -> Result<UnitAcc, ()> {
    let mut acc = read_unit_term(c)?;
    loop {
        match c.peek() {
            Some(Tok::Mul) => {
                c.bump();
                let t = read_unit_term(c)?;
                acc = UnitAcc {
                    factor: acc.factor * t.factor,
                    tag: add_tag(&acc.tag, &t.tag, 1)?,
                    lone: None,
                };
            }
            Some(Tok::Div) => {
                c.bump();
                let t = read_unit_term(c)?;
                acc = UnitAcc {
                    factor: acc.factor / t.factor,
                    tag: add_tag(&acc.tag, &t.tag, -1)?,
                    lone: None,
                };
            }
            _ => return Ok(acc),
        }
    }
}

fn read_unit_term(c: &mut Cursor<'_>) -> Result<UnitAcc, ()> {
    let base = match c.bump() {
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
    let power: i32 = match c.peek() {
        Some(Tok::Square) => {
            c.bump();
            2
        }
        Some(Tok::Cube) => {
            c.bump();
            3
        }
        Some(Tok::Caret) => {
            c.bump();
            match c.bump() {
                Some(Tok::Number(p)) if p.fract() == 0.0 && p.abs() <= 16.0 => p as i32,
                _ => return Err(()),
            }
        }
        _ => 1,
    };
    if power == 1 {
        return Ok(base);
    }
    let mut f = 1.0;
    for _ in 0..power.unsigned_abs() {
        f *= base.factor;
    }
    if power < 0 {
        f = 1.0 / f;
    }
    let mut tag = [0i32; 7];
    for (t, b) in tag.iter_mut().zip(base.tag) {
        *t = b.checked_mul(power).ok_or(())?;
    }
    check_tag(&tag)?;
    Ok(UnitAcc {
        factor: f,
        tag,
        lone: None,
    })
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
    if t.iter().all(|x| x.abs() <= MAX_TAG_EXPONENT) {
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

fn push_tok(out: &mut [Tok; MAX_TOKENS], n: &mut usize, t: Tok) -> Result<(), i32> {
    if *n >= MAX_TOKENS {
        return Err(2);
    }
    out[*n] = t;
    *n += 1;
    Ok(())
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
