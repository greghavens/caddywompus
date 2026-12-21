//! Error type of the sketch layer.
//!
//! The XLayer API wraps every validation failure as `Xl::Exception(file, line, message, code)`;
//! the `*_raw` member catches it, logs the message and code (code 1 for any other C++ exception)
//! and returns its zero value — null for factories, `false` for setters, empty arrays for array
//! returns. `SketchError` reproduces the (message, code) pairs; [`SketchError::code`] gives the
//! Fusion error code and [`SketchError::message`] the exact logged string.

use std::fmt;

/// Fusion's generic error codes, as the sketch layer reports them through `getLastError`.
///
/// The sketch classes only ever throw codes 1, 2 and 3 plus the class/function-specific
/// 100/200 ranges.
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
/// The payload is the parameter/condition name the call site interpolates into its message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SketchError {
    /// A null pointer argument: message `"Invalid parameter <name>"`, code
    /// [`SketchErrorCode::BadApiCallError`]. The name is the parameter's API name.
    InvalidParameter(&'static str),
    /// A point argument that is a SketchPoint owned by another sketch, checked by the
    /// midpoint-style creators: message `"<name> is not on this sketch"`, code
    /// [`SketchErrorCode::BadApiCallError`]. The two-point line creator rejects the same
    /// input with an internal check instead (see [`SketchError::InternalValidation`]).
    NotOnSketch(&'static str),
    /// A name argument that is null or empty in `itemByName`: message
    /// `"invalid argument name"`, code [`SketchErrorCode::BadApiCallError`].
    InvalidName,
    /// An index at or above `count` in a collection `item`: the call returns null and records
    /// message `"Bad index parameter"`, code [`SketchErrorCode::BadApiCallError`] (verified for
    /// `Sketches`, `SketchCurves` and the type-filtered typed collections through the shared
    /// lookup).
    BadIndex,
    /// A setter rejected its value: message `"invalid argument <name>"` (the dominant spelling;
    /// the 72-site variant is the bare `"invalid argument value"`), code
    /// [`SketchErrorCode::BadApiCallError`].
    InvalidArgument(&'static str),
    /// A geometry precondition failed (non-perpendicular vectors, zero length, …): message varies
    /// per call site, code [`SketchErrorCode::BadApiCallError`].
    InvalidGeometry(&'static str),
    /// A mirror input check failed (§6.6: empty array, null mirrorLine, null entry, wrong
    /// entry type, foreign entry, unsupported/unreducible/foreign mirrorLine, mirrorLine also
    /// listed among the entities). Every check fails the whole call with code 3 and an empty
    /// result; each check's message is the verified verbatim string from its decompiled call
    /// site (X14:28575–:28853).
    MirrorInput(&'static str),
    /// An internal check failed: message `"InternalValidationError : <cond>"`, code
    /// [`SketchErrorCode::InternalValidationError`]. The condition string is reproduced verbatim
    /// from the decompiled call sites where the crate models that check; conditions the crate
    /// models without a verified literal are registered in `UNCERTAIN.md`.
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
            | Self::BadIndex
            | Self::InvalidArgument(_)
            | Self::InvalidGeometry(_)
            | Self::MirrorInput(_) => SketchErrorCode::BadApiCallError,
            Self::InternalValidation(_) => SketchErrorCode::InternalValidationError,
            Self::Deleted => SketchErrorCode::UnderlyingObjectDeletedError,
        }
    }

    /// The exact message Fusion logs for this failure. Every modelled failure has a logged
    /// message; the interpolations follow the call sites (parameter names and internal
    /// condition strings).
    #[must_use]
    pub fn message(&self) -> &'static str {
        match self {
            // The call sites interpolate the parameter name; the logged string is
            // "Invalid parameter <name>".
            Self::InvalidParameter(name) => match *name {
                "midPoint" => "Invalid parameter midPoint",
                "secondPoint" => "Invalid parameter secondPoint",
                "startPoint" => "Invalid parameter startPoint",
                "endPoint" => "Invalid parameter endPoint",
                "centerPoint" => "Invalid parameter centerPoint",
                _ => "Invalid parameter",
            },
            Self::NotOnSketch(name) => match *name {
                "midPoint" => "midPoint is not on this sketch",
                "secondPoint" => "secondPoint is not on this sketch",
                "startPoint" => "startPoint is not on this sketch",
                "endPoint" => "endPoint is not on this sketch",
                "centerPoint" => "centerPoint is not on this sketch",
                _ => "point is not on this sketch",
            },
            Self::InvalidName => "invalid argument name",
            Self::BadIndex => "Bad index parameter",
            Self::InvalidArgument(name) => match *name {
                // Verified verbatim at X14:46541 (circle centre) and :46548 (radius).
                "centerPoint" => "invalid argument centerPoint",
                "radius" => "invalid argument radius",
                "normal" => "invalid argument normal",
                "angle" => "invalid argument angle",
                // The empty name is the center/start/sweep arc creator's null-argument
                // string: the body gives no argument-specific text (X14:42456/:42462).
                _ => "invalid argument value",
            },
            Self::InvalidGeometry(ctx) => match *ctx {
                "not_perpendicular" => "invalid vectors not perpendicular",
                "zero_length" => "invalid zero length vector",
                // The center/start/end arc creator's point-set and normal validation
                // (X14:42046–42135); each message is the verified verbatim string from its
                // throw site.
                "arc_points" => "Input points do not create a valid arc",
                "arc_normal_zero" => "Invalid argument normal",
                "arc_normal_line" => {
                    "Normal is not perpendicular to the line formed by the input points"
                }
                "arc_normal_plane" => {
                    "Normal is not perpendicular to the plane on which the input points lie"
                }
                _ => "invalid geometry",
            },
            Self::MirrorInput(cond) => match *cond {
                // Verified verbatim at X14:28575, :28583, :28624, :28639, :28656, :28702,
                // :28716, :28818 and :28853.
                "empty_input" => "sketchEntities must contain at least one entity",
                "null_mirror_line" => "Bad mirrorLine parameter",
                "null_entry" => "Null entity in sketchEntities",
                "not_point_or_curve" => {
                    "sketchEntities must contain only SketchPoints and SketchCurves"
                }
                "foreign_entry" => "All entities in sketchEntities must belong to this sketch",
                "unsupported_mirror_line" => {
                    "mirrorLine must be a SketchLine, linear BRepEdge, planar BRepFace, ConstructionAxis, or ConstructionPlane"
                }
                "unreducible_mirror_line" => "mirrorLine could not be projected to this sketch",
                "foreign_mirror_line" => "mirrorLine SketchLine must belong to this sketch",
                "mirror_line_in_entities" => "mirrorLine cannot also appear in sketchEntities",
                _ => "invalid mirror input",
            },
            Self::InternalValidation(cond) => match *cond {
                "sketchCurves_" => "InternalValidationError : sketchCurves_",
                "sketchCurves" => "InternalValidationError : sketchCurves",
                "mSketch" => "InternalValidationError : mSketch",
                "pStartPoint->sketch() == mSketch" => {
                    "InternalValidationError : pStartPoint->sketch() == mSketch"
                }
                "pEndPoint->sketch() == mSketch" => {
                    "InternalValidationError : pEndPoint->sketch() == mSketch"
                }
                "requestData" => "InternalValidationError : requestData",
                "sketch" => "InternalValidationError : sketch",
                // The line creators' conversion conditions (verified verbatim at
                // X14:105164/:105196 for the midpoint creator, :105718/:105742 for the
                // two-point creator).
                "getAcGePoint3D(midPoint, acMidPoint, &pMidPoint)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(midPoint, acMidPoint, &pMidPoint)"
                }
                "getAcGePoint3D(secondPoint, acSecondPoint, &pSecondPoint)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(secondPoint, acSecondPoint, &pSecondPoint)"
                }
                "getAcGePoint3D(startPoint, acStartPoint, &pStartPoint)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(startPoint, acStartPoint, &pStartPoint)"
                }
                "getAcGePoint3D(endPoint, acEndPoint, &pEndPoint)" => {
                    "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(endPoint, acEndPoint, &pEndPoint)"
                }
                // The arc/circle creators log the same condition without the
                // `Xl::Fusion::` prefix and with per-creator variable names (verified
                // verbatim at X14:41961/:41989/:42017, :42507/:42535, :46588).
                "SketchCurves::getAcGePoint3D(centerPoint, geCenterPt, &centerPt)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(centerPoint, geCenterPt, &centerPt)"
                }
                "SketchCurves::getAcGePoint3D(startPoint, geStartPt, &startPt)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(startPoint, geStartPt, &startPt)"
                }
                "SketchCurves::getAcGePoint3D(endPoint, geEndPt, &endPt)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(endPoint, geEndPt, &endPt)"
                }
                "SketchCurves::getAcGePoint3D(centerPoint, acgeCenter, &center)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(centerPoint, acgeCenter, &center)"
                }
                "SketchCurves::getAcGePoint3D(startPoint, acgeStartPt, &startPt)" => {
                    "InternalValidationError : SketchCurves::getAcGePoint3D(startPoint, acgeStartPt, &startPt)"
                }
                _ => "InternalValidationError",
            },
            Self::Deleted => "underlying object deleted",
        }
    }
}

impl fmt::Display for SketchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} (code {})", self.message(), self.code() as i32)
    }
}

impl std::error::Error for SketchError {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_match_the_call_sites() {
        assert_eq!(
            SketchError::InvalidParameter("midPoint").code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::NotOnSketch("midPoint").code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::BadIndex.code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::InvalidName.code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::MirrorInput("null_entry").code(),
            SketchErrorCode::BadApiCallError
        );
        assert_eq!(
            SketchError::InternalValidation("mSketch").code(),
            SketchErrorCode::InternalValidationError
        );
        assert_eq!(
            SketchError::InternalValidation("pStartPoint->sketch() == mSketch").code(),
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
            "Invalid parameter midPoint"
        );
        assert_eq!(
            SketchError::NotOnSketch("secondPoint").message(),
            "secondPoint is not on this sketch"
        );
        assert_eq!(
            SketchError::InternalValidation("sketchCurves_").message(),
            "InternalValidationError : sketchCurves_"
        );
        // The two-point line creator's foreign-point check logs this exact condition.
        assert_eq!(
            SketchError::InternalValidation("pStartPoint->sketch() == mSketch").message(),
            "InternalValidationError : pStartPoint->sketch() == mSketch"
        );
        // The out-of-range lookup and the name check log their own strings (verified at the
        // shared type-filtered lookup and the Sketches name lookup).
        assert_eq!(SketchError::BadIndex.message(), "Bad index parameter");
        assert_eq!(SketchError::InvalidName.message(), "invalid argument name");
        // The mirror checks log their own strings (verified at X14:28575–:28853); the
        // null-axis message is the check-specific "Bad mirrorLine parameter", not the
        // layer-wide null-argument pattern.
        assert_eq!(
            SketchError::MirrorInput("null_mirror_line").message(),
            "Bad mirrorLine parameter"
        );
        assert_eq!(
            SketchError::MirrorInput("null_entry").message(),
            "Null entity in sketchEntities"
        );
        assert_eq!(
            SketchError::MirrorInput("empty_input").message(),
            "sketchEntities must contain at least one entity"
        );
    }

    #[test]
    fn display_prints_the_message_not_the_debug_form() {
        assert_eq!(
            SketchError::NotOnSketch("centerPoint").to_string(),
            "centerPoint is not on this sketch (code 3)"
        );
        assert_eq!(
            SketchError::BadIndex.to_string(),
            "Bad index parameter (code 3)"
        );
        assert_eq!(
            SketchError::MirrorInput("null_entry").to_string(),
            "Null entity in sketchEntities (code 3)"
        );
    }
}
