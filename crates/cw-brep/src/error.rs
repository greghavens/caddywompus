//! Error codes and the error type of the B-Rep construction layer.

use std::fmt;

use cw_geom::GeomError;
use cw_math::MathError;

pub use cw_geom::ErrorCode;

/// Failure of a B-Rep construction operation.
///
/// Factories return `Err` where Fusion returns null, mutators return `Err` where Fusion returns
/// false. Argument-validation failures carry the message `invalid argument <name>` with code
/// [`ErrorCode::BadApiCallError`], the spelling read from the decompiled FusionXLayer10 and
/// XLayer10 bodies.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BrepError {
    code: ErrorCode,
    message: String,
}

impl BrepError {
    /// A new error with the given code and message.
    pub fn new(code: ErrorCode, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
        }
    }

    /// An argument-validation failure: `invalid argument <name>`, code
    /// [`ErrorCode::BadApiCallError`].
    pub fn invalid_argument(name: &str) -> Self {
        Self::new(
            ErrorCode::BadApiCallError,
            format!("invalid argument {name}"),
        )
    }

    /// The Fusion error code that goes with this failure.
    #[must_use]
    pub const fn code(&self) -> ErrorCode {
        self.code
    }

    /// The message text.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }
}

impl fmt::Display for BrepError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} (code {})", self.message, self.code as i32)
    }
}

impl std::error::Error for BrepError {}

impl From<MathError> for BrepError {
    fn from(error: MathError) -> Self {
        match error {
            MathError::InvalidArgument(name) => BrepError::invalid_argument(name),
            MathError::ZeroLengthParallelTest => BrepError::new(
                ErrorCode::ClassSpecificError,
                "Vectors of zero length cannot be tested for being parallel",
            ),
            MathError::ZeroLengthPerpendicularTest => BrepError::new(
                ErrorCode::ClassSpecificError,
                "Vectors of zero length cannot be tested for being perpendicular",
            ),
            other => BrepError::new(ErrorCode::BadApiCallError, other.to_string()),
        }
    }
}

impl From<GeomError> for BrepError {
    fn from(error: GeomError) -> Self {
        BrepError::new(error.code(), error.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validation_failure_spelling_and_code() {
        let e = BrepError::invalid_argument("faces");
        assert_eq!(e.message(), "invalid argument faces");
        assert_eq!(e.code(), ErrorCode::BadApiCallError);
        assert_eq!(e.code() as i32, 3);
    }

    #[test]
    fn zero_length_predicate_messages() {
        let e = BrepError::from(MathError::ZeroLengthParallelTest);
        assert_eq!(e.code(), ErrorCode::ClassSpecificError);
        assert_eq!(
            e.message(),
            "Vectors of zero length cannot be tested for being parallel"
        );
        let e = BrepError::from(MathError::ZeroLengthPerpendicularTest);
        assert_eq!(
            e.message(),
            "Vectors of zero length cannot be tested for being perpendicular"
        );
    }

    #[test]
    fn code_values() {
        assert_eq!(ErrorCode::Ok as i32, 0);
        assert_eq!(ErrorCode::UnexpectedError as i32, 1);
        assert_eq!(ErrorCode::InternalValidationError as i32, 2);
        assert_eq!(ErrorCode::BadApiCallError as i32, 3);
        assert_eq!(ErrorCode::UnderlyingObjectDeletedError as i32, 4);
        assert_eq!(ErrorCode::OperationFailed as i32, 5);
        assert_eq!(ErrorCode::ExpressionError as i32, 6);
        assert_eq!(ErrorCode::InvalidGeometryError as i32, 7);
        assert_eq!(ErrorCode::ClassSpecificError as i32, 100);
        assert_eq!(ErrorCode::FunctionSpecificError as i32, 200);
    }
}
