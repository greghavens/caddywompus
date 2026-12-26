//! Conversion between units of the parameter unit system.

use crate::complex::ComplexUnit;
use crate::error::UnitError;
use crate::parse::parse_unit;
use crate::system::UnitContext;

/// The special unit name for internal units.
pub const INTERNAL_UNITS: &str = "internalUnits";
/// The special unit name for the context's default length unit.
pub const DEFAULT_DISTANCE: &str = "DefaultDistance";

/// A resolved unit argument.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum UnitSpec {
    /// Internal units of whatever dimension the other side has.
    Internal,
    /// A concrete unit.
    Units(ComplexUnit),
}

/// Resolves a unit argument: `internalUnits`, `DefaultDistance` (needs a context) or a unit
/// string. An empty string is the unitless unit.
///
/// # Errors
/// Parse errors, or [`UnitError::NoContext`] for `DefaultDistance` without a context.
pub fn resolve_units(s: &str, ctx: Option<&UnitContext>) -> Result<UnitSpec, UnitError> {
    match s {
        INTERNAL_UNITS => Ok(UnitSpec::Internal),
        name if name == DEFAULT_DISTANCE || name.eq_ignore_ascii_case("DefaultLength") => ctx
            .map(|c| UnitSpec::Units(c.length.clone()))
            .ok_or(UnitError::NoContext),
        _ => parse_unit(s).map(UnitSpec::Units),
    }
}

/// A prepared conversion between two dimensionally equivalent units:
/// `out = ((v * f_from + o_from) - o_to) / f_to`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Conversion {
    from_factor: f64,
    from_offset: f64,
    to_offset: f64,
    to_factor: f64,
}

impl Conversion {
    /// The identity conversion (internal to internal).
    pub const IDENTITY: Self = Self {
        from_factor: 1.0,
        from_offset: 0.0,
        to_offset: 0.0,
        to_factor: 1.0,
    };

    /// Prepares a conversion between two units.
    ///
    /// # Errors
    /// [`UnitError::UnitMismatch`] when the units are not dimensionally equivalent.
    pub fn new(from: &ComplexUnit, to: &ComplexUnit) -> Result<Self, UnitError> {
        if !from.is_dimensionally_equivalent(to) {
            return Err(UnitError::UnitMismatch);
        }
        Ok(Self {
            from_factor: from.conversion_factor(),
            from_offset: from.offset(),
            to_offset: to.offset(),
            to_factor: to.conversion_factor(),
        })
    }

    /// Prepares a conversion between two resolved unit arguments. `Internal` on either side
    /// stands for the internal unit of the other side's dimension.
    ///
    /// # Errors
    /// [`UnitError::UnitMismatch`] when the units are not dimensionally equivalent.
    pub fn between(from: &UnitSpec, to: &UnitSpec) -> Result<Self, UnitError> {
        match (from, to) {
            (UnitSpec::Internal, UnitSpec::Internal) => Ok(Self::IDENTITY),
            (UnitSpec::Internal, UnitSpec::Units(t)) => Ok(Self::from_internal(t)),
            (UnitSpec::Units(f), UnitSpec::Internal) => Ok(Self::to_internal(f)),
            (UnitSpec::Units(f), UnitSpec::Units(t)) => Self::new(f, t),
        }
    }

    /// Conversion from a unit to internal units.
    #[must_use]
    pub fn to_internal(from: &ComplexUnit) -> Self {
        Self {
            from_factor: from.conversion_factor(),
            from_offset: from.offset(),
            ..Self::IDENTITY
        }
    }

    /// Conversion from internal units to a unit.
    #[must_use]
    pub fn from_internal(to: &ComplexUnit) -> Self {
        Self {
            to_factor: to.conversion_factor(),
            to_offset: to.offset(),
            ..Self::IDENTITY
        }
    }

    /// Applies the conversion.
    #[inline]
    #[must_use]
    pub fn apply(&self, v: f64) -> f64 {
        ((v * self.from_factor + self.from_offset) - self.to_offset) / self.to_factor
    }

    /// Applies the conversion to every element of a slice in place.
    #[inline]
    pub fn apply_slice(&self, values: &mut [f64]) {
        for v in values {
            *v = self.apply(*v);
        }
    }
}

/// Converts `value` between two nonempty unit strings. `DefaultLength` uses the
/// document length unit, while `Text` and `internalUnits` use internal values.
/// `DefaultDistance` is specific to value formatting and expression calls.
///
/// Examples: 18 `in` to `ft` gives 1.5; 2 `in` to `internalUnits` gives 5.08.
///
/// # Errors
/// Parse errors for either string; [`UnitError::UnitMismatch`] for incompatible dimensions.
/// The API reports these as [`API_FAILURE_VALUE`](crate::API_FAILURE_VALUE) with an
/// expression error.
pub fn convert(
    value: f64,
    from: &str,
    to: &str,
    ctx: Option<&UnitContext>,
) -> Result<f64, UnitError> {
    if from.is_empty() || to.is_empty() {
        return Err(UnitError::InvalidArgument);
    }
    let resolve = |s: &str| {
        if s.eq_ignore_ascii_case(INTERNAL_UNITS) || s.eq_ignore_ascii_case("Text") {
            Ok(UnitSpec::Internal)
        } else if s == DEFAULT_DISTANCE {
            Err(UnitError::BadUnitString { position: 0 })
        } else {
            resolve_units(s, ctx)
        }
    };
    let f = resolve(from)?;
    let t = resolve(to)?;
    Ok(Conversion::between(&f, &t)?.apply(value))
}

/// Converts a value between two parsed units.
///
/// # Errors
/// [`UnitError::UnitMismatch`] for incompatible dimensions.
#[inline]
pub fn convert_units(value: f64, from: &ComplexUnit, to: &ComplexUnit) -> Result<f64, UnitError> {
    Ok(Conversion::new(from, to)?.apply(value))
}

/// Converts a temperature (or any) difference between two units, ignoring offsets.
///
/// # Errors
/// [`UnitError::UnitMismatch`] for incompatible dimensions.
pub fn convert_difference(
    value: f64,
    from: &ComplexUnit,
    to: &ComplexUnit,
) -> Result<f64, UnitError> {
    if !from.is_dimensionally_equivalent(to) {
        return Err(UnitError::UnitMismatch);
    }
    Ok(value * from.conversion_factor() / to.conversion_factor())
}
