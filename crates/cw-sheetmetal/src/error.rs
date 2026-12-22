//! Failure identifiers and the error type of the sheet-metal layer.
//!
//! Every validation failure of an API member is logged as a (message, code) pair to the
//! last-error record, and the member returns its zero value — null for factories, `false`
//! for setters. [`SheetMetalError`] reproduces the (message, code) pairs;
//! [`SheetMetalError::code`] gives the Fusion error code and [`SheetMetalError::message`] the
//! logged string, which matches the reference behaviour.
//!
//! The `failure` module holds the compute failure identifiers the sheet-metal compute reports
//! into the compute status (§6.10, §12.5, §12.6, §16.4); [`failure::code`] maps an identifier
//! onto the feature-layer error code used when the failure surfaces through the API.

use cw_features::FeatureErrorCode;
use std::fmt;

/// The compute failure identifiers of the sheet-metal area, as reported into the compute status.
///
/// The identifiers are the status IDs the sheet-metal compute reports into the compute
/// status; they are not thrown codes. [`code`] gives the feature-layer code the identifier surfaces
/// with when it reaches the API layer.
pub mod failure {
    use super::FeatureErrorCode;
    /// Edge flange: the profile/angle test failed (§6.11; measured with angle π).
    pub const SM_COMPUTE_FLANGE_PROFILE: &str = "SM_COMPUTE_FLANGE_PROFILE";
    /// Fold: the bend angle is outside the allowed range (§12.6 step 4, current rule).
    pub const FOLD_INVALID_ANGLE: &str = "FOLD_INVALID_ANGLE";
    /// Fold: the bend angle is outside the allowed range, legacy rule (§12.6 step 4, birthday < 100).
    pub const FOLD_INVALID_ANGLE_LEGACY: &str = "FOLD_INVALID_ANGLE_LEGACY";
    /// Fold: the effective K factor is outside [0, 1] (§12.6 step 5).
    pub const FOLD_INVALID_K_FACTOR: &str = "FOLD_INVALID_K_FACTOR";
    /// Fold: the stationary face reference does not resolve to a usable face (§12.6 steps 1, 3).
    pub const FOLD_INVALID_STATIONARY_FACE: &str = "FOLD_INVALID_STATIONARY_FACE";
    /// Fold: the resolved body is not a sheet-metal body (§12.6 step 2).
    pub const FOLD_INVALID_SHEET_METAL_BODY: &str = "FOLD_INVALID_SHEET_METAL_BODY";
    /// Fold: the effective bend radius is below 0.001 cm (§12.6 step 6).
    pub const FOLD_INVALID_RADIUS: &str = "FOLD_INVALID_RADIUS";
    /// Fold: a bend line is not on a usable sheet-metal face (§12.3).
    pub const FOLD_INVALID_BEND_LINE: &str = "FOLD_INVALID_BEND_LINE";
    /// Fold: the bend line lies outside the stationary face (§12.3).
    pub const BEND_LINE_OUTSIDE_FACE_ERROR: &str = "BEND_LINE_OUTSIDE_FACE_ERROR";
    /// Fold: the bend relief would leave less than the minimum remnant (§12.5).
    pub const FOLD_INSUFFICIENT_REMNANT_ERROR: &str = "FOLD_INSUFFICIENT_REMNANT_ERROR";
    /// Fold: an unexpected split was detected (§12.5).
    pub const FOLD_UNEXPECTED_SPLIT_DETECTED: &str = "FOLD_UNEXPECTED_SPLIT_DETECTED";
    /// Fold: the relief body could not be built (§12.5).
    pub const FOLD_RELIEF_BODY_FAILURE: &str = "FOLD_RELIEF_BODY_FAILURE";
    /// Fold: the compute utility has no feature data at all (§12.6 step 0).
    pub const FOLD_GENERIC_FEATURE_FAILURE: &str = "FOLD_GENERIC_FEATURE_FAILURE";
    /// Fold: the unfolded body intersects itself (a warning, §12.5).
    pub const FOLD_WARNING_SELF_INTERSECTING_BODY: &str = "FOLD_WARNING_SELF_INTERSECTING_BODY";
    /// Fold: the corner-relief tool wire failed (§12.6 supporting code).
    pub const CORNER_RELIEF_WIRE_FAILURE: &str = "CORNER_RELIEF_WIRE_FAILURE";
    /// Fold: the corner-relief tool body failed (§12.6 supporting code).
    pub const CORNER_RELIEF_BODY_FAILURE: &str = "CORNER_RELIEF_BODY_FAILURE";
    /// Fold/edge flange: the Round relief depth is below half the width (§12.6 step 7, §6.10).
    pub const INVALID_ROUND_BENDRELIEF_DEPTH: &str = "INVALID_ROUND_BENDRELIEF_DEPTH";
    /// Fold: the bend relief width is below 1e-5 cm (§12.6 step 7).
    pub const INVALID_BENDRELIEF_WIDTH: &str = "INVALID_BENDRELIEF_WIDTH";
    /// Fold: the two-bend relief size is below 1e-5 cm (§12.6 step 8).
    pub const INVALID_CORNERRELIEF_SIZE: &str = "INVALID_CORNERRELIEF_SIZE";
    /// Edge flange (§6.10 step 1): the effective bend radius is below 0.001 cm; zero
    /// is rejected.
    pub const INVALID_BEND_RADIUS: &str = "INVALID_BEND_RADIUS";
    /// Edge flange (§6.10 step 2): the relief depth is negative (shape not Tear).
    pub const INVALID_BENDRELIEF_DEPTH: &str = "INVALID_BENDRELIEF_DEPTH";
    /// Edge flange (§6.10 step 3): the relief remnant is negative.
    pub const INVALID_BENDRELIEF_REMNANT: &str = "INVALID_BENDRELIEF_REMNANT";
    /// Edge flange (§6.10 step 6): the three-bend RoundWithRadius radius is below 1e-5 cm.
    pub const INVALID_3BENDCORNERRELIEF_RADIUS: &str = "INVALID_3BENDCORNERRELIEF_RADIUS";
    /// Edge flange (§6.5, §6.11): the geometry builder rejected the angle as too small.
    pub const SM_FLANGE_ANGLE_TOO_SMALL: &str = "SM_FLANGE_ANGLE_TOO_SMALL";
    /// Edge flange (§6.5, §6.11): the geometry builder rejected the angle as invalid.
    pub const SM_FLANGE_ANGLE_INVALID: &str = "SM_FLANGE_ANGLE_INVALID";
    /// Flange (§6.9): the width extents intersect each other or leave geometry detached.
    pub const SM_WIDTH_EXTENTS_INVALID: &str = "SM_WIDTH_EXTENTS_INVALID";
    /// Flange (§6.9): the flange cuts into the body (a warning).
    pub const SM_FLANGE_INTERSECTION_DETECTED: &str = "SM_FLANGE_INTERSECTION_DETECTED";
    /// Flange (§6.9): the flange's bend relief is invalid.
    pub const SM_FLANGE_RELIEF_INVALID: &str = "SM_FLANGE_RELIEF_INVALID";
    /// Flange (§6.9): the flange bend failed.
    pub const SM_FLANGE_CFLANGE_BEND_FAILED: &str = "SM_FLANGE_CFLANGE_BEND_FAILED";
    /// Flange (§6.9): the flange compute hit invalid conditions.
    pub const SM_FLANGE_INVALID_CONDITIONS: &str = "SM_FLANGE_INVALID_CONDITIONS";
    /// Flange (§6.5): the trim/extend of the flange failed.
    pub const SM_TRIM_EXTEND_FAILED: &str = "SM_TRIM_EXTEND_FAILED";
    /// Contour flange (§6.11): the profile wire is closed.
    pub const CFLANGE_CLOSE_LOOP: &str = "CFLANGE_CLOSE_LOOP";
    /// Contour flange (§6.11): an arc (or an ellipse's major radius) is
    /// at most thickness + ε and its centre lies on the thickening side.
    pub const CFLANGE_CURVE_RADIUS_TOO_SMALL: &str = "CFLANGE_CURVE_RADIUS_TOO_SMALL";
    /// Contour flange (§6.11): a general curve edge (neither line nor
    /// circular/elliptical arc).
    pub const CFLANGE_INVALID_GEOM: &str = "CFLANGE_INVALID_GEOM";
    /// Contour flange (§6.11): a curved edge meets its neighbour at a
    /// corner (the tangents are not codirectional).
    pub const CFLANGE_CURVE_NOT_TANGENT: &str = "CFLANGE_CURVE_NOT_TANGENT";
    /// Contour flange (§6.11 step 1): the profile does not suit a multi-edge contour
    /// join (the flange runs along more than one edge).
    pub const CFLANGE_INVALID_CURVE_FOR_MULTIEDGE_CFJOIN: &str =
        "CFLANGE_INVALID_CURVE_FOR_MULTIEDGE_CFJOIN";
    /// Corner closure: a closure validation failed (§10.4).
    pub const CORNER_CLOSURE_FAILURE: &str = "CORNER_CLOSURE_FAILURE";
    /// Unfold: the solver failed (§13.4).
    pub const UNFOLD_ERROR: &str = "UNFOLD_ERROR";
    /// Unfold: the unfolded result interferes with itself (§13.5 step 5).
    pub const UNFOLD_COLLISION: &str = "UNFOLD_COLLISION";
    /// Unfold: a stored bend-face reference no longer resolves (§13.5 step 2).
    pub const UNFOLD_FEATURE_BENDFACE_REF_LOST: &str = "UNFOLD_FEATURE_BENDFACE_REF_LOST";
    /// Unfold: the stationary face reference resolves to no face (§13.5 step 1).
    pub const UNFOLD_FEATURE_NO_STATIONARY_FACE: &str = "UNFOLD_FEATURE_NO_STATIONARY_FACE";
    /// Unfold: no bends for the stationary face (§13.4).
    pub const UNFOLD_NO_BENDS_FOR_STATIONARAY: &str = "UNFOLD_NO_BENDS_FOR_STATIONARAY";
    /// Refold: no valid input (§13.4).
    pub const REFOLD_NO_VALID_INPUT: &str = "REFOLD_NO_VALID_INPUT";
    /// Refold: no body input (§13.4, §13.5).
    pub const REFOLD_NO_BODY_INPUT: &str = "REFOLD_NO_BODY_INPUT";
    /// Refold: no target component resolves (§13.5, the refold input check).
    pub const REFOLD_NO_TARGET_COMPONENT: &str = "REFOLD_NO_TARGET_COMPONENT";
    /// Flat pattern: the compute failed (§16.4).
    pub const FLATPATTERN_ERROR: &str = "FLATPATTERN_ERROR";
    /// Flat pattern: the unfolded result interferes with itself (§16.4).
    pub const FLATPATTERN_COLLISION: &str = "FLATPATTERN_COLLISION";
    /// Flat pattern: an alignment edge reference was lost (§16.4).
    pub const FLATPATTERN_ALIGNMENT_LOST_EDGE_REF: &str = "FLATPATTERN_ALIGNMENT_LOST_EDGE_REF";
    /// Flat pattern: no alignment face (§16.4).
    pub const FLATPATTERN_FEATURE_NO_ALIGN_FACE: &str = "FLATPATTERN_FEATURE_NO_ALIGN_FACE";
    /// Flat pattern: a cached alignment face was used (warning, §16.4).
    pub const FLATPATTERN_USING_CACHE_ALIGN_FACE: &str = "FLATPATTERN_USING_CACHE_ALIGN_FACE";
    /// Cosmetic bend: the reference line is outside the flat pattern (§14.4).
    pub const COSMETIC_BEND_LINE_OUTSIDE_PATTERN: &str = "COSMETIC_BEND_LINE_OUTSIDE_PATTERN";
    /// Cosmetic bend: the angle is outside (0, 2π] (§14.4).
    pub const COSMETIC_BEND_INVALID_ANGLE: &str = "COSMETIC_BEND_INVALID_ANGLE";
    /// Cosmetic bend: the radius override is negative (§14.4).
    pub const COSMETIC_BEND_INVALID_RADIUS: &str = "COSMETIC_BEND_INVALID_RADIUS";
    /// Cosmetic bend: the stored bend type is neither PressBrake nor Crease (§14.4).
    pub const COSMETIC_BEND_INVALID_TYPE: &str = "COSMETIC_BEND_INVALID_TYPE";
    /// Cosmetic bend: no line selection (§14.4).
    pub const COSMETIC_BEND_NO_LINE_SELECTION: &str = "COSMETIC_BEND_NO_LINE_SELECTION";
    /// Sheet-metal fillet: a junction failed (§15).
    pub const SM_FILLET_JUNCTION_FAILED: &str = "SM_FILLET_JUNCTION_FAILED";
    /// Sheet-metal fillet: too close to a bend (§15).
    pub const SM_FILLET_BEND_INTERFERENCE: &str = "SM_FILLET_BEND_INTERFERENCE";
    /// Sheet-metal chamfer: too close to a bend (§15).
    pub const SM_CHAMFER_BEND_INTERFERENCE: &str = "SM_CHAMFER_BEND_INTERFERENCE";
    /// Lofted flange (§7.1): the wire body could not be built from the two profiles.
    pub const LOFTED_FLANGE_UNABLE_BUILD_WIRE_BODY: &str = "LOFTED_FLANGE_UNABLE_BUILD_WIRE_BODY";
    /// Lofted flange (§7.1, U-33): the compute received fewer than two profile bodies.
    pub const LOFT_MIN_PROFILES_NOT_MEET: &str = "LOFT_MIN_PROFILES_NOT_MEET";
    /// Lofted flange (§7.1): the profile selection is invalid.
    pub const LOFTED_FLANGE_INVALID_SELECTION: &str = "LoftedFlangeInvalidSelection";
    /// Lofted flange (§7.1): the two sketch profiles could not be merged.
    pub const LOFTED_FLANGE_UNABLE_TO_MERGE_SKETCH_PROFILES: &str =
        "LoftedFlangeUnableToMergeSketchProfiles";
    /// Hem (§8.4): the flat-hem inputs failed the compute validation.
    pub const SM_HEM_FLAT_INVALID_INPUTS: &str = "SM_HEM_FLAT_INVALID_INPUTS";
    /// Hem (§8.4): the open-hem inputs failed the compute validation.
    pub const SM_HEM_OPEN_INVALID_INPUTS: &str = "SM_HEM_OPEN_INVALID_INPUTS";
    /// Hem (§8.4): the rolled-hem inputs failed the compute validation.
    pub const SM_HEM_ROLLED_INVALID_INPUTS: &str = "SM_HEM_ROLLED_INVALID_INPUTS";
    /// Hem (§8.4): the rope-hem inputs failed the compute validation.
    pub const SM_HEM_ROPE_INVALID_INPUTS: &str = "SM_HEM_ROPE_INVALID_INPUTS";
    /// Hem (§8.4): the teardrop-hem inputs failed the compute validation.
    pub const SM_HEM_TEARDROP_INVALID_INPUTS: &str = "SM_HEM_TEARDROP_INVALID_INPUTS";
    /// Hem (§8.4): the double-hem inputs failed the compute validation.
    pub const SM_HEM_DOUBLE_INVALID_INPUTS: &str = "SM_HEM_DOUBLE_INVALID_INPUTS";
    /// Rip (§9.4): a reference resolved to more than one entity (e.g. after an upstream split).
    pub const RIP_AMBIGUOUS_INPUTS: &str = "RIP_AMBIGUOUS_INPUTS";
    /// Rip (§9.4): a stored reference resolved to nothing.
    pub const RIP_MISSING_INPUTS: &str = "RIP_MISSING_INPUTS";
    /// Rip (§9.4): the component has no sheet-metal data.
    pub const RIP_NO_SHEET_METAL_DATA: &str = "RIP_NO_SHEET_METAL_DATA";
    /// Rip (§9.4): the rip has no target component.
    pub const RIP_NO_TARGET_COMPONENT: &str = "RIP_NO_TARGET_COMPONENT";
    /// Rip (§9.4): the rip tool body path could not be created.
    pub const RIP_UNABLE_TO_CREATE_PATH: &str = "RIP_UNABLE_TO_CREATE_PATH";
    /// Rip (§9.2): the rip edge is not tangent-continuous.
    pub const RIP_NOT_TANGENT_CONTINUOUS: &str = "RIP_NOT_TANGENT_CONTINUOUS";
    /// Rip (§9.2): the two between-points entities do not lie on the same sheet-metal face.
    pub const RIP_BETWEEN_POINTS_NO_SHARED_FACE: &str = "RipBetweenPointsNoSharedFace";
    /// Corner closure (§10.4 step 1): an edge reference is empty.
    pub const CORNER_INVALID_EDGE_SELECTION: &str = "CORNER_INVALID_EDGE_SELECTION";
    /// Corner closure (§10.4 step 2): the overlap fraction is outside [0, 1].
    pub const CORNER_INVALID_OVERLAP: &str = "CORNER_INVALID_OVERLAP";
    /// Corner closure (§10.4 step 3): the miter gap is below 1e-5 cm (both alignments).
    pub const CORNER_INVALID_MITER_GAP: &str = "CORNER_INVALID_MITER_GAP";
    /// Corner closure (§10.4 step 4): the determined corner type is neither two- nor
    /// three-bend.
    pub const CORNER_INVALID_BEND_TYPE: &str = "CORNER_INVALID_BEND_TYPE";
    /// Corner closure (§10.4 step 5): a Square two-bend shape uses the Tangent placement.
    pub const CORNER_INVALID_TWO_BEND_RELIEF_PLACEMENT: &str =
        "CORNER_INVALID_TWO_BEND_RELIEF_PLACEMENT";
    /// Corner closure (§10.4 step 5): a Round or Square two-bend relief size is below
    /// 1e-5 cm.
    pub const CORNER_INVALID_TWO_BEND_RELIEF_SIZE: &str = "CORNER_INVALID_TWO_BEND_RELIEF_SIZE";
    /// Corner closure (§10.4 step 6): a RoundWithRadius three-bend relief radius is below
    /// 1e-5 cm.
    pub const CORNER_INVALID_THREE_BEND_RELIEF_RADIUS: &str =
        "CORNER_INVALID_THREE_BEND_RELIEF_RADIUS";
    /// Corner closure (§10.3): a stored edge reference no longer resolves.
    pub const CORNER_EDGE_REFERENCE_LOST: &str = "CORNER_EDGE_REFERENCE_LOST";
    /// Corner closure (§10.3, U-71): the recomputed bend type differs from the stored one.
    pub const CORNER_BEND_TYPE_CHANGED: &str = "CORNER_BEND_TYPE_CHANGED";
    /// Corner closure (§10.3): the component has no sheet-metal data.
    pub const CORNER_NO_SHEET_METAL_DATA: &str = "CORNER_NO_SHEET_METAL_DATA";
    /// Corner closure (§10.3): the bend type is unknown.
    pub const CORNER_UNKNOWN_BEND_TYPE: &str = "CORNER_UNKNOWN_BEND_TYPE";
    /// Corner closure (§10.3): the bend type could not be determined.
    pub const CORNER_DETERMINE_BEND_TYPE_FAILED: &str = "CORNER_DETERMINE_BEND_TYPE_FAILED";
    /// Corner closure (§10.3): the corner initialization failed.
    pub const CORNER_INITIALIZATION_FAILED: &str = "CORNER_INITIALIZATION_FAILED";
    /// Corner closure (§10.3): the corner compute context is invalid.
    pub const CORNER_INVALID_CONTEXT: &str = "CORNER_INVALID_CONTEXT";
    /// Corner closure (§10.3): the two flange edges do not meet.
    pub const SM_CORNER_EDGES_DONT_MEET: &str = "SM_CORNER_EDGES_DONT_MEET";
    /// Corner closure (§10.3): the corner flat-length computation failed.
    pub const SM_CORNER_FLAT_LENGTH_ERROR: &str = "SM_CORNER_FLAT_LENGTH_ERROR";
    /// Join by bend (§11): both edges lie on the same body.
    pub const SM_BEND_SAME_BODY: &str = "SM_BEND_SAME_BODY";
    /// Join by bend (§11): the bend geometry eliminates one of the plates.
    pub const SM_BEND_GEOMETRY_ELIMINATES_PLATE: &str = "SM_BEND_GEOMETRY_ELIMINATES_PLATE";
    /// Join by bend (§11): the junction body union failed.
    pub const SM_BEND_JUNCTION_INTERSECTION_FAILED: &str = "SM_BEND_JUNCTION_INTERSECTION_FAILED";
    /// Join by bend (§11): the request split the body collection.
    pub const JOIN_BY_BEND_BODY_SPLIT: &str = "JOIN_BY_BEND_BODY_SPLIT";
    /// Join by bend (§11): a stored edge reference no longer resolves.
    pub const JOIN_BY_BEND_EDGE_REFERENCE_LOST: &str = "JOIN_BY_BEND_EDGE_REFERENCE_LOST";
    /// Join by bend (§11): the effective bend radius is below 0.001 cm or not finite; the
    /// failure is reported under this key.
    pub const JOIN_BY_BEND_INVALID_BEND_RADIUS: &str = "JoinByBendComputeUtil.InvalidBendRadius";
    /// Join by bend (§11): the compute has no valid context.
    pub const JOIN_BY_BEND_INVALID_CONTEXT: &str = "JoinByBendComputeUtil.InvalidContext";

    /// The feature-layer code a compute failure identifier surfaces with. Compute failures are
    /// status IDs, not thrown codes; when one reaches the API layer it is logged as
    /// [`FeatureErrorCode::OperationFailed`].
    #[must_use]
    pub const fn code(_id: &str) -> FeatureErrorCode {
        FeatureErrorCode::OperationFailed
    }
}

/// Failure of a sheet-metal factory, setter or editing operation.
///
/// Factories return `Err` where Fusion returns null, setters `Err` where Fusion returns
/// `false`. [`SheetMetalError::message`] is the string Fusion logs (values are interpolated
/// with the default six-significant-digit float formatting).
#[derive(Clone, Debug, PartialEq)]
pub enum SheetMetalError {
    /// An internal check failed: message `"InternalValidationError : <cond>"`, code
    /// [`FeatureErrorCode::InternalValidationError`]. The condition string names the broken
    /// internal state; conditions this crate models without a confirmed text are registered
    /// in `UNCERTAIN.md`.
    InternalValidation(&'static str),
    /// An argument was rejected: the message names the rejected argument, code
    /// [`FeatureErrorCode::BadApiCallError`].
    BadApi(&'static str),
    /// A rule value evaluated at or below its lower bound: message
    /// `"<Name> set failed: <value> < <min> min"`, code
    /// [`FeatureErrorCode::BadApiCallError`]. `<value>` and `<min>` are formatted like the
    /// rule-value expression text (stream default float, six significant digits, §22.1).
    ValueBelowMin {
        /// The bound-failure name of the message (`"Thickness"`, `"Bend Radius"`, …).
        name: &'static str,
        /// The evaluated value in cm.
        value: f64,
        /// The rejected-at-or-below bound in cm.
        min: f64,
    },
    /// A thickness set passed its bounds but the dependent-parameter refresh reported a problem:
    /// message `"Thickness set failed: <report>"`, code [`FeatureErrorCode::BadApiCallError`].
    ThicknessUpdateFailed(String),
    /// The rule-update settings request failed: message
    /// `"Failed to update sheet metal rule value: <status>"`, code
    /// [`FeatureErrorCode::BadApiCallError`].
    RuleUpdateFailed(String),
    /// The underlying model object is gone: code
    /// [`FeatureErrorCode::UnderlyingObjectDeletedError`].
    Deleted,
    /// The feature's geometry could not be built: the message says why, code
    /// [`FeatureErrorCode::BadApiCallError`] when it surfaces through `add`.
    Compute(&'static str),
    /// The rule library's profile file could not be read or written: the message says why,
    /// code [`FeatureErrorCode::OperationFailed`].
    Storage(String),
}

impl SheetMetalError {
    /// The Fusion error code this failure maps to.
    #[must_use]
    pub fn code(&self) -> FeatureErrorCode {
        match self {
            Self::InternalValidation(_) => FeatureErrorCode::InternalValidationError,
            Self::BadApi(_)
            | Self::ValueBelowMin { .. }
            | Self::ThicknessUpdateFailed(_)
            | Self::RuleUpdateFailed(_)
            | Self::Compute(_) => FeatureErrorCode::BadApiCallError,
            Self::Deleted => FeatureErrorCode::UnderlyingObjectDeletedError,
            Self::Storage(_) => FeatureErrorCode::OperationFailed,
        }
    }

    /// The exact message Fusion logs for this failure.
    #[must_use]
    pub fn message(&self) -> String {
        match self {
            Self::InternalValidation(cond) => format!("InternalValidationError : {cond}"),
            Self::BadApi(message) => (*message).to_owned(),
            Self::ValueBelowMin { name, value, min } => {
                // The thickness bound site repeats the name in the message body
                // ("Thickness set failed: Thickness %1% < %2% min"); the other sites do not.
                if *name == "Thickness" {
                    format!(
                        "{} set failed: Thickness {} < {} min",
                        name,
                        fmt6(*value),
                        fmt6(*min)
                    )
                } else {
                    format!("{} set failed: {} < {} min", name, fmt6(*value), fmt6(*min))
                }
            }
            Self::ThicknessUpdateFailed(report) => format!("Thickness set failed: {report}"),
            Self::RuleUpdateFailed(status) => {
                format!("Failed to update sheet metal rule value: {status}")
            }
            Self::Deleted => "UnderlyingObjectDeletedError".to_owned(),
            Self::Compute(reason) => (*reason).to_owned(),
            Self::Storage(reason) => format!("the rule library could not be stored: {reason}"),
        }
    }
}

impl fmt::Display for SheetMetalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message())
    }
}

impl std::error::Error for SheetMetalError {}

/// The `std::ostream` default-float formatting (precision 6, trailing zeros stripped) the
/// rule-value expression text and the bound-failure messages use (§4.3, §22.1). `1e-6` formats
/// as `1e-06`, `0.001` as `0.001`, `12.34567891` as `12.3457`, `2.5` as `2.5`.
///
/// Emulates C++ `%g`: the decimal exponent `x` is taken from the value **after** rounding to
/// six significant digits (so `999999.9` has `x = 6` and `9.999995e-5` has `x = -4`); fixed
/// notation is used for `-4 <= x < 6` (with `5 - x` decimals, trailing zeros stripped) and
/// scientific notation otherwise (mantissa with 5 decimals stripped, exponent with at least
/// two digits and a sign).
#[must_use]
pub fn fmt6(value: f64) -> String {
    if value.is_nan() {
        return "nan".to_owned();
    }
    if value.is_infinite() {
        return if value > 0.0 { "inf" } else { "-inf" }.to_owned();
    }
    if value == 0.0 {
        // C++ keeps the sign of a negative zero.
        return if value.is_sign_negative() { "-0" } else { "0" }.to_owned();
    }
    // The exponent of the six-significant-digit rounding decides the notation.
    let sci = format!("{:.*e}", 5, value);
    let (mantissa, exponent) = sci.split_once('e').expect("scientific format has an 'e'");
    let exp10: i32 = exponent.parse().expect("scientific exponent parses");
    if !(-4..6).contains(&exp10) {
        // Scientific notation: 5 decimals on the mantissa, stripped; exponent at least two
        // digits, always signed.
        let mantissa = strip_trailing_zeros(mantissa);
        let sign = if exp10 < 0 { '-' } else { '+' };
        return format!("{mantissa}e{sign}{:02}", abs_of(exp10));
    }
    let decimals = (5 - exp10).max(0) as usize;
    strip_trailing_zeros(&format!("{:.*}", decimals, value))
}

fn abs_of(value: i32) -> i32 {
    value.abs()
}

fn strip_trailing_zeros(text: &str) -> String {
    if !text.contains('.') {
        return text.to_owned();
    }
    let mut text = text.to_owned();
    while text.ends_with('0') {
        text.pop();
    }
    if text.ends_with('.') {
        text.pop();
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_match_the_feature_layer() {
        assert_eq!(
            SheetMetalError::BadApi("Invalid name").code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            SheetMetalError::InternalValidation("rule_").code(),
            FeatureErrorCode::InternalValidationError
        );
        assert_eq!(
            SheetMetalError::ValueBelowMin {
                name: "Bend Radius",
                value: 0.0005,
                min: 0.001
            }
            .code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    #[test]
    fn bound_messages_are_formatted_like_the_expression_text() {
        let error = SheetMetalError::ValueBelowMin {
            name: "Bend Radius",
            value: 0.0005,
            min: 0.001,
        };
        assert_eq!(
            error.message(),
            "Bend Radius set failed: 0.0005 < 0.001 min"
        );
        // The measured thickness bound formats as 1e-06; the thickness site repeats the name.
        let error = SheetMetalError::ValueBelowMin {
            name: "Thickness",
            value: 0.0,
            min: 1e-6,
        };
        assert_eq!(
            error.message(),
            "Thickness set failed: Thickness 0 < 1e-06 min"
        );
    }

    #[test]
    fn fmt6_matches_the_measured_readbacks() {
        // §22.1: 0.1234567891234 reads back 0.123457, 12.34567891 reads back 12.3457.
        assert_eq!(fmt6(0.1234567891234), "0.123457");
        assert_eq!(fmt6(12.34567891), "12.3457");
        assert_eq!(fmt6(0.001), "0.001");
        assert_eq!(fmt6(1e-6), "1e-06");
    }

    #[test]
    fn fmt6_picks_the_notation_after_rounding() {
        // Both sides of the 1e6 boundary: a value that rounds up to 1e6 at six significant
        // digits is printed in scientific notation, like C++ `%g`.
        assert_eq!(fmt6(999_999.4), "999999");
        assert_eq!(fmt6(999_999.9), "1e+06");
        assert_eq!(fmt6(1_000_000.0), "1e+06");
        assert_eq!(fmt6(-999_999.9), "-1e+06");
        // Both sides of the 1e-4 boundary: a value just below 1e-4 that rounds up to it is
        // printed in fixed notation.
        assert_eq!(fmt6(1e-4), "0.0001");
        assert_eq!(fmt6(9.999_995e-5), "0.0001");
        assert_eq!(fmt6(9.999_94e-5), "9.99994e-05");
        assert_eq!(fmt6(1.234_567e-4), "0.000123457");
    }
}
