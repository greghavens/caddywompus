//! Error type of the sketch layer.
//!
//! The XLayer API wraps every validation failure as
//! `Xl::Exception(file, line, message, code)`; the `*_raw` member catches it, logs the message
//! and code (code 1 for any other C++ exception) and returns its zero value — null for
//! factories, `false` for setters, empty arrays for array returns. `SketchError` reproduces the
//! (message, code) pairs; [`SketchError::code`] gives the Fusion error code.

use std::fmt;

/// Fusion's generic error codes, as the sketch layer reports them through `getLastError`.
///
/// Verified verbatim from the `Xl::Exception` call sites in `FusionXLayer10`: the sketch
/// classes only ever throw codes 1, 2 and 3 plus the class/function-specific 100/200 ranges.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum SketchErrorCode {
    /// No error.
    Ok = 0,
    /// Unexpected failure — the code logged for any non-`Xl::Exception` C++ exception.
    UnexpectedError = 1,
    /// An internal assertion failed; message starts with `InternalValidationError : `.
    InternalValidationError = 2,
    /// An argument was rejected — the dominant user-facing failure of the sketch layer.
    BadApiCallError = 3,
    /// The underlying object no longer exists.
    UnderlyingObjectDeletedError = 4,
    /// The operation failed.
    OperationFailed = 5,
    /// A failure specific to the class.
    ClassSpecificError = 100,
    /// A failure specific to the function.
    FunctionSpecificError = 200,
}

/// Failure of a sketch factory, setter or editing operation.
///
/// Factories return `Err` where Fusion returns null, setters `Err` where Fusion returns false.
/// The payload message is the complete string Fusion logs (e.g.
/// `"midPoint is not on this sketch"`), used verbatim in the register.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SketchError {
    /// A null pointer argument: message `"Invalid parameter <name>"`, code
    /// [`SketchErrorCode::BadApiCallError`]. The name is the parameter's API name.
    InvalidParameter(&'static str),
    /// A point argument that does not belong to this sketch: message
    /// `"<name> is not on this sketch"`, code [`SketchErrorCode::BadApiCallError`].
    NotOnSketch(&'static str),
    /// A name argument that is null or empty in `itemByName`: code
    /// [`SketchErrorCode::BadApiCallError`].
    InvalidName,
    /// An index at or above `count` in a collection `item`: the call returns null and records
    /// [`SketchErrorCode::BadApiCallError`] (verified for `Sketches`, `SketchCurves` and the
    /// type-filtered typed collections through the shared lookup at 180804c30).
    IndexOutOfRange,
    /// A setter rejected its value: message `"invalid argument value"` (the 72-site variant) or
    /// another per-class spelling, code [`SketchErrorCode::BadApiCallError`].
    InvalidArgument(&'static str),
    /// A geometry precondition failed (coincident points, non-planar input, …): message varies
    /// per call site, code [`SketchErrorCode::BadApiCallError`].
    InvalidGeometry(&'static str),
    /// An internal check failed: message `"InternalValidationError : <cond>"`, code
    /// [`SketchErrorCode::InternalValidationError`]. The condition string is reproduced verbatim
    /// from the decompiled call sites where the crate models that check.
    InternalValidation(&'static str),
    /// The sketch or an entity was deleted: code
    /// [`SketchErrorCode::UnderlyingObjectDeletedError`].
    Deleted,
}

impl SketchError {
    /// The Fusion error code this failure maps to.
    #[must_use]
    pub fn code(&self) -> SketchErrorCode {
        match self {
            Self::InvalidParameter(_)
            | Self::NotOnSketch(_)
            | Self::InvalidName
            | Self::IndexOutOfRange
            | Self::InvalidArgument(_)
            | Self::InvalidGeometry(_) => SketchErrorCode::BadApiCallError,
            Self::InternalValidation(_) => SketchErrorCode::InternalValidationError,
            Self::Deleted => SketchErrorCode::UnderlyingObjectDeletedError,
        }
    }

    /// The exact message Fusion logs for this failure. `None` when Fusion logs no message of
    /// its own (the zero-value return happens silently).
    #[must_use]
    pub fn message(&self) -> Option<&'static str> {
        match self {
            // The call sites interpolate the parameter name; the logged string is
            // "Invalid parameter <name>".
            Self::InvalidParameter(name) => Some(match *name {
                "midPoint" => "Invalid parameter midPoint",
                "secondPoint" => "Invalid parameter secondPoint",
                "startPoint" => "Invalid parameter startPoint",
                "endPoint" => "Invalid parameter endPoint",
                "centerPoint" => "Invalid parameter centerPoint",
                "planeSketchPoint" => "Invalid parameter planeSketchPoint",
                _ => "Invalid parameter",
            }),
            Self::NotOnSketch(name) => Some(match *name {
                "midPoint" => "midPoint is not on this sketch",
                "secondPoint" => "secondPoint is not on this sketch",
                _ => "point is not on this sketch",
            }),
            Self::InternalValidation(cond) => Some(match *cond {
                "sketchCurves_" => "InternalValidationError : sketchCurves_",
                "sketchCurves" => "InternalValidationError : sketchCurves",
                "mSketch" => "InternalValidationError : mSketch",
                "requestData" => "InternalValidationError : requestData",
                "sketch" => "InternalValidationError : sketch",
                _ => "InternalValidationError",
            }),
            _ => None,
        }
    }
}

impl fmt::Display for SketchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.message() {
            Some(m) => write!(f, "{m} (code {})", self.code() as i32),
            None => write!(f, "{self:?} (code {})", self.code() as i32),
        }
    }
}

impl std::error::Error for SketchError {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_match_the_decompiled_call_sites() {
        assert_eq!(
            SketchError::InvalidParameter("midPoint").code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::NotOnSketch("midPoint").code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::IndexOutOfRange.code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::InternalValidation("mSketch").code(),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            SketchError::Deleted.code(),
            SketchErrorCode::UnderlyingObjectDeletedError
        );
    }

    #[test]
    fn messages_are_verbatim() {
        assert_eq!(
            SketchError::InvalidParameter("midPoint").message(),
            Some("Invalid parameter midPoint")
        );
        assert_eq!(
            SketchError::NotOnSketch("secondPoint").message(),
            Some("secondPoint is not on this sketch")
        );
        assert_eq!(
            SketchError::InternalValidation("sketchCurves_").message(),
            Some("InternalValidationError : sketchCurves_")
        );
    }
}
