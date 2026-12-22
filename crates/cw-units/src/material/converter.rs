//! Unit converters and the id-to-id conversion entry points of the material engine.

use super::{DimTag, UnitRow, ids::UNITLESS, unit_row};

/// Status codes of the material engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ErrorCode {
    /// Success.
    Ok = 0,
    /// A conversion factor is not available (converter kinds, tags or offsets differ).
    FactorNotAvailable = 1,
    /// Parse failure (formatter).
    ParseFailure = 2,
    /// Not found (formatter lookups).
    NotFound = 3,
    /// Incompatible dimension tags, or an unknown unit.
    Incompatible = 4,
}

impl ErrorCode {
    /// The numeric value of the code.
    #[inline]
    #[must_use]
    pub const fn code(self) -> i32 {
        self as i32
    }
}

impl core::fmt::Display for ErrorCode {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let s = match self {
            ErrorCode::Ok => "ok",
            ErrorCode::FactorNotAvailable => "conversion factor not available",
            ErrorCode::ParseFailure => "parse failure",
            ErrorCode::NotFound => "not found",
            ErrorCode::Incompatible => "incompatible or unknown unit",
        };
        write!(f, "{s} (code {})", self.code())
    }
}

impl std::error::Error for ErrorCode {}

/// The id value that marks an invalid unit in [`UnitsConverter`] (the 32-bit pattern of -1).
pub const INVALID_ID: u32 = u32::MAX;

/// A unit converter: a dimension tag and a factor to SI, plus an offset for linear converters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Converter {
    /// Plain factor converter: `si = v * factor`.
    Generic {
        /// Dimension tag.
        tag: DimTag,
        /// Factor to SI.
        factor: f64,
    },
    /// Linear converter with offset: `si = v * factor + offset`.
    Linear {
        /// Dimension tag.
        tag: DimTag,
        /// Factor to SI.
        factor: f64,
        /// Offset to SI.
        offset: f64,
    },
}

impl Converter {
    #[inline]
    pub(crate) fn from_row(row: &UnitRow) -> Self {
        match row.offset {
            None => Converter::Generic {
                tag: row.tag,
                factor: row.factor,
            },
            Some(offset) => Converter::Linear {
                tag: row.tag,
                factor: row.factor,
                offset,
            },
        }
    }

    /// The converter's dimension tag.
    #[inline]
    #[must_use]
    pub const fn tag(&self) -> &DimTag {
        match self {
            Converter::Generic { tag, .. } | Converter::Linear { tag, .. } => tag,
        }
    }

    /// The factor to SI.
    #[inline]
    #[must_use]
    pub const fn factor(&self) -> f64 {
        match *self {
            Converter::Generic { factor, .. } | Converter::Linear { factor, .. } => factor,
        }
    }

    /// Converts `v` in this unit to SI, provided `tag` equals the converter's tag.
    ///
    /// # Errors
    /// [`ErrorCode::Incompatible`] when the tags differ.
    #[inline]
    pub fn convert_from(&self, v: f64, tag: &DimTag) -> Result<f64, ErrorCode> {
        if tag != self.tag() {
            return Err(ErrorCode::Incompatible);
        }
        Ok(self.si_of(v))
    }

    /// Converts an SI value with dimension `tag` into this unit.
    ///
    /// # Errors
    /// [`ErrorCode::Incompatible`] when the tags differ.
    #[inline]
    pub fn convert_to(&self, si: f64, tag: &DimTag) -> Result<f64, ErrorCode> {
        if tag != self.tag() {
            return Err(ErrorCode::Incompatible);
        }
        Ok(self.value_of_si(si))
    }

    /// Converts `v` in this unit into the unit of `other`: to SI with this converter, then from
    /// SI with `other`, checked against this converter's tag. The result is
    /// `(v * fA + oA - oB) / fB`.
    ///
    /// # Errors
    /// [`ErrorCode::Incompatible`] when the tags differ.
    #[inline]
    pub fn convert_into(&self, v: f64, other: &Converter) -> Result<f64, ErrorCode> {
        other.convert_to(self.si_of(v), self.tag())
    }

    /// The ratio `f_this / f_other`, available only between two converters of the same kind
    /// with equal tags (and, for linear converters, equal offsets).
    ///
    /// # Errors
    /// [`ErrorCode::FactorNotAvailable`] otherwise.
    pub fn factor_to(&self, other: &Converter) -> Result<f64, ErrorCode> {
        match (self, other) {
            (
                Converter::Generic { tag: a, factor: fa },
                Converter::Generic { tag: b, factor: fb },
            ) if a == b => Ok(fa / fb),
            (
                Converter::Linear {
                    tag: a,
                    factor: fa,
                    offset: oa,
                },
                Converter::Linear {
                    tag: b,
                    factor: fb,
                    offset: ob,
                },
            ) if a == b && oa == ob => Ok(fa / fb),
            _ => Err(ErrorCode::FactorNotAvailable),
        }
    }

    #[inline]
    fn si_of(&self, v: f64) -> f64 {
        match *self {
            Converter::Generic { factor, .. } => v * factor,
            Converter::Linear { factor, offset, .. } => v * factor + offset,
        }
    }

    #[inline]
    fn value_of_si(&self, si: f64) -> f64 {
        match *self {
            Converter::Generic { factor, .. } => si / factor,
            Converter::Linear { factor, offset, .. } => (si - offset) / factor,
        }
    }
}

/// Finds the converter of a unit id (symbol bits ignored; group and unit indices
/// bounds-checked).
#[inline]
#[must_use]
pub fn find_converter(id: u32) -> Option<Converter> {
    unit_row(id).map(Converter::from_row)
}

/// A from/to unit pair that converts values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UnitsConverter {
    from: u32,
    to: u32,
}

impl UnitsConverter {
    /// Creates a converter for the pair without validating it.
    #[inline]
    #[must_use]
    pub const fn new(from: u32, to: u32) -> Self {
        Self { from, to }
    }

    /// The source unit id ([`INVALID_ID`] after a failed [`set_unit`](Self::set_unit)).
    #[inline]
    #[must_use]
    pub const fn from_id(&self) -> u32 {
        self.from
    }

    /// The target unit id ([`INVALID_ID`] after a failed [`set_unit`](Self::set_unit)).
    #[inline]
    #[must_use]
    pub const fn to_id(&self) -> u32 {
        self.to
    }

    /// Converts `v`. The value is returned unchanged when the two ids are equal (symbol bits
    /// ignored) or either is `Unitless`; otherwise it is converted, and a failed conversion
    /// gives 0.0.
    #[inline]
    #[must_use]
    pub fn convert_value(&self, v: f64) -> f64 {
        let (f, t) = (self.from & 0xfffff, self.to & 0xfffff);
        if f == t || f == UNITLESS || t == UNITLESS {
            return v;
        }
        Self::convert(v, self.from, self.to, true).unwrap_or(0.0)
    }

    /// Sets the pair. A 0 argument keeps the current id. The new pair is validated with a trial
    /// conversion of 1.0 (skipped for equal ids or when either is `Unitless`); on failure both
    /// ids become [`INVALID_ID`] and the error is returned.
    pub fn set_unit(&mut self, from: u32, to: u32) -> ErrorCode {
        if from != 0 {
            self.from = from;
        }
        if to != 0 {
            self.to = to;
        }
        let (f, t) = (self.from & 0xfffff, self.to & 0xfffff);
        if f == t || f == UNITLESS || t == UNITLESS {
            return ErrorCode::Ok;
        }
        match Self::convert(1.0, self.from, self.to, true) {
            Ok(_) => ErrorCode::Ok,
            Err(e) => {
                self.from = INVALID_ID;
                self.to = INVALID_ID;
                e
            }
        }
    }

    /// Converts `v` from unit `from` to unit `to`.
    ///
    /// Identity when the ids are equal, or when `allow_unitless` is set and either id is
    /// `Unitless`. Otherwise both converters are looked up (a missing one gives
    /// [`ErrorCode::Incompatible`]) and the value converted through SI.
    ///
    /// # Errors
    /// [`ErrorCode::Incompatible`] for a missing converter or differing tags. The reference out
    /// value on failure is 0.0 (see [`convert_raw`](Self::convert_raw)).
    #[inline]
    pub fn convert(v: f64, from: u32, to: u32, allow_unitless: bool) -> Result<f64, ErrorCode> {
        if from == to || (allow_unitless && (from == UNITLESS || to == UNITLESS)) {
            return Ok(v);
        }
        let (Some(a), Some(b)) = (find_converter(from), find_converter(to)) else {
            return Err(ErrorCode::Incompatible);
        };
        a.convert_into(v, &b)
    }

    /// [`convert`](Self::convert) in status-and-out form: returns the status code and the out
    /// value, which is 0.0 on failure.
    #[inline]
    #[must_use]
    pub fn convert_raw(v: f64, from: u32, to: u32, allow_unitless: bool) -> (ErrorCode, f64) {
        match Self::convert(v, from, to, allow_unitless) {
            Ok(x) => (ErrorCode::Ok, x),
            Err(e) => (e, 0.0),
        }
    }

    /// Converts an SI value of dimension `tag` into unit `to`.
    ///
    /// # Errors
    /// [`ErrorCode::Incompatible`] when `to` has no converter or the tags differ.
    pub fn convert_from_tag(v: f64, tag: &DimTag, to: u32) -> Result<f64, ErrorCode> {
        find_converter(to)
            .ok_or(ErrorCode::Incompatible)?
            .convert_to(v, tag)
    }

    /// Converts `v` in unit `from` to SI, checked against dimension `tag`.
    ///
    /// # Errors
    /// [`ErrorCode::Incompatible`] when `from` has no converter or the tags differ.
    pub fn convert_to_tag(v: f64, from: u32, tag: &DimTag) -> Result<f64, ErrorCode> {
        find_converter(from)
            .ok_or(ErrorCode::Incompatible)?
            .convert_from(v, tag)
    }

    /// The factor from `from` to `to` (`value_to = value_from * factor`): 0.0 when either id is
    /// [`INVALID_ID`], 1.0 for equal ids, 0.0 when either converter is missing or the factor is
    /// not available.
    #[must_use]
    pub fn factor(from: u32, to: u32) -> f64 {
        if from == INVALID_ID || to == INVALID_ID {
            return 0.0;
        }
        if from == to {
            return 1.0;
        }
        match (find_converter(from), find_converter(to)) {
            (Some(a), Some(b)) => a.factor_to(&b).unwrap_or(0.0),
            _ => 0.0,
        }
    }
}
