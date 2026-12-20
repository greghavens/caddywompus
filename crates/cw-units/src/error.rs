//! Errors of the parameter unit system.

use core::fmt;

/// Failure of a unit-string parse, a conversion or a formatting call.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum UnitError {
    /// The unit string is empty where a unit is required, or malformed at the given byte
    /// offset.
    BadUnitString {
        /// Byte offset of the problem in the unit string.
        position: usize,
    },
    /// A name in the unit string is not a known unit (byte offset of the name).
    UnknownUnit {
        /// Byte offset of the unknown name.
        position: usize,
    },
    /// The unit has more distinct factors than a complex unit can hold, or an exponent
    /// overflowed.
    TooComplex,
    /// The two units are not dimensionally equivalent.
    UnitMismatch,
    /// A context-dependent unit (`DefaultDistance`) was used without a context that defines it.
    NoContext,
}

impl fmt::Display for UnitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            UnitError::BadUnitString { position } => {
                write!(f, "malformed unit string at byte {position}")
            }
            UnitError::UnknownUnit { position } => write!(f, "unknown unit at byte {position}"),
            UnitError::TooComplex => f.write_str("unit expression too complex"),
            UnitError::UnitMismatch => f.write_str("units are not dimensionally equivalent"),
            UnitError::NoContext => f.write_str("unit needs a unit context"),
        }
    }
}

impl std::error::Error for UnitError {}

/// The value the native API returns from a failed numeric call (`evaluateExpression`,
/// `convert`) together with an expression error.
pub const API_FAILURE_VALUE: f64 = -1.0;

/// The API error code reported with a failed expression evaluation or conversion
/// (`ExpressionError`).
pub const EXPRESSION_ERROR_CODE: i32 = 6;
