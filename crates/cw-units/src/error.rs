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
    /// An argument is out of its documented range (for example a precision below -1).
    InvalidArgument,
    /// The state needed by the call is missing (for example no default length unit).
    Internal,
}

impl UnitError {
    /// The API error code the native call records with this failure:
    /// [`EXPRESSION_ERROR_CODE`] (6) for unit-string and dimension errors,
    /// [`INVALID_ARGUMENT_ERROR_CODE`] (3) for out-of-range arguments and
    /// [`INTERNAL_ERROR_CODE`] (2) for missing state.
    #[must_use]
    pub const fn api_code(&self) -> i32 {
        match self {
            UnitError::InvalidArgument => INVALID_ARGUMENT_ERROR_CODE,
            UnitError::Internal => INTERNAL_ERROR_CODE,
            UnitError::BadUnitString { .. }
            | UnitError::UnknownUnit { .. }
            | UnitError::TooComplex
            | UnitError::UnitMismatch
            | UnitError::NoContext => EXPRESSION_ERROR_CODE,
        }
    }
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
            UnitError::InvalidArgument => f.write_str("argument out of range"),
            UnitError::Internal => f.write_str("required unit state is missing"),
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

/// The API error code reported for an out-of-range argument (`InvalidArgument`).
pub const INVALID_ARGUMENT_ERROR_CODE: i32 = 3;

/// The API error code reported for missing internal state (`InternalValidationError`).
pub const INTERNAL_ERROR_CODE: i32 = 2;
