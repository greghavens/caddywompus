//! Error type of the analytic geometry classes.

use std::fmt;

use cw_math::MathError;
use cw_nurbs::NurbsError;

/// Fusion's generic error codes, as an API layer reports them through `getLastError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ErrorCode {
    /// No error.
    Ok = 0,
    /// Unexpected failure.
    UnexpectedError = 1,
    /// An internal assertion failed.
    InternalValidationError = 2,
    /// An argument was rejected.
    BadApiCallError = 3,
    /// The underlying object no longer exists.
    UnderlyingObjectDeletedError = 4,
    /// The operation failed.
    OperationFailed = 5,
    /// An expression could not be evaluated.
    ExpressionError = 6,
    /// The geometry is invalid.
    InvalidGeometryError = 7,
    /// A failure specific to the class.
    ClassSpecificError = 100,
    /// A failure specific to the function.
    FunctionSpecificError = 200,
}

/// Failure of a geometry factory, setter, transform or intersection.
///
/// Factories return `Err` where Fusion returns null, setters return `Err` where Fusion returns
/// false. A failed setter or transform never modifies the object.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeomError {
    /// An argument was rejected. The payload is the complete message naming the offending
    /// argument, for example `"invalid argument for radius"` or `"invalid argument for axisVector"`.
    /// Code [`ErrorCode::BadApiCallError`].
    InvalidArgument(&'static str),
    /// A vector argument of a plane has zero length. Code [`ErrorCode::BadApiCallError`].
    ZeroLengthVector,
    /// The two direction vectors of a plane are not perpendicular. Code
    /// [`ErrorCode::BadApiCallError`].
    VectorsNotPerpendicular,
    /// Three points that should define a circle or arc are coincident or collinear. Code
    /// [`ErrorCode::BadApiCallError`].
    CollinearPoints,
    /// An internal validation check failed. The payload describes the failed condition. Code
    /// [`ErrorCode::InternalValidationError`].
    InternalValidation(&'static str),
    /// The parallel-plane failure of `Plane.intersectWithSurface`: the call reports the
    /// failure with a null result item (collection sequence recorded in the registry). Code
    /// [`ErrorCode::BadApiCallError`].
    NullCollectionItem,
    /// A failure reported by the NURBS layer (for example a NURBS curve or surface that a
    /// transform would make invalid). Code [`ErrorCode::BadApiCallError`].
    Nurbs(NurbsError),
    /// A failure reported by the math layer.
    Math(MathError),
}

impl GeomError {
    /// The Fusion error code that goes with this failure.
    #[must_use]
    pub fn code(&self) -> ErrorCode {
        match self {
            GeomError::InvalidArgument(_)
            | GeomError::ZeroLengthVector
            | GeomError::VectorsNotPerpendicular
            | GeomError::CollinearPoints
            | GeomError::NullCollectionItem
            | GeomError::Nurbs(_) => ErrorCode::BadApiCallError,
            GeomError::InternalValidation(_) => ErrorCode::InternalValidationError,
            GeomError::Math(MathError::ZeroLengthParallelTest)
            | GeomError::Math(MathError::ZeroLengthPerpendicularTest) => {
                ErrorCode::ClassSpecificError
            }
            GeomError::Math(_) => ErrorCode::BadApiCallError,
        }
    }
}

impl fmt::Display for GeomError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            GeomError::InvalidArgument(message) => f.write_str(message),
            GeomError::ZeroLengthVector => f.write_str("a vector argument has zero length"),
            GeomError::VectorsNotPerpendicular => {
                f.write_str("the direction vectors are not perpendicular")
            }
            GeomError::CollinearPoints => f.write_str("the points are coincident or collinear"),
            GeomError::InternalValidation(condition) => {
                write!(f, "InternalValidationError : {condition}")
            }
            GeomError::NullCollectionItem => f.write_str("the input is null"),
            GeomError::Nurbs(e) => e.fmt(f),
            GeomError::Math(e) => e.fmt(f),
        }
    }
}

impl std::error::Error for GeomError {}

impl From<NurbsError> for GeomError {
    #[inline]
    fn from(e: NurbsError) -> Self {
        GeomError::Nurbs(e)
    }
}

impl From<MathError> for GeomError {
    #[inline]
    fn from(e: MathError) -> Self {
        GeomError::Math(e)
    }
}

/// Shorthand for `Err(GeomError::InvalidArgument(message))`.
#[inline]
pub(crate) fn invalid<T>(message: &'static str) -> Result<T, GeomError> {
    Err(GeomError::InvalidArgument(message))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_and_messages() {
        let e = GeomError::InvalidArgument("invalid argument for axisVector");
        assert_eq!(e.code(), ErrorCode::BadApiCallError);
        assert_eq!(e.code() as i32, 3);
        assert_eq!(e.to_string(), "invalid argument for axisVector");
        let e = GeomError::InternalValidation("radius must be >= 0");
        assert_eq!(e.code() as i32, 2);
        assert_eq!(
            e.to_string(),
            "InternalValidationError : radius must be >= 0"
        );
        assert_eq!(GeomError::NullCollectionItem.code() as i32, 3);
        assert_eq!(
            GeomError::from(MathError::ZeroLengthParallelTest).code() as i32,
            100
        );
        assert_eq!(
            GeomError::from(MathError::InvalidArgument("from")).to_string(),
            "invalid argument 'from'"
        );
        assert_eq!(ErrorCode::FunctionSpecificError as i32, 200);
    }
}
