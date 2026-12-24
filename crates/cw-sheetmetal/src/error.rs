//! Failure identifiers and the error type of the sheet-metal layer.
//!
//! Every validation failure of an API member is recorded as a (message, code) pair in the
//! last-error record, and the member returns its zero value — null for factories, `false`
//! for setters. [`SheetMetalError`] carries the pair: [`SheetMetalError::code`] is the API
//! error code and [`SheetMetalError::message`] the recorded text.
//!
//! The `failure` module holds the compute failure codes the sheet-metal compute reports
//! into the compute status (§6.10, §12.5, §12.6, §16.4); [`failure::code`] maps a failure
//! code onto the feature-layer error code used when the failure surfaces through the API.

use cw_features::FeatureErrorCode;
use std::fmt;

/// The compute failure codes of the sheet-metal area, as reported into the compute status.
///
/// `code` gives the feature-layer error code a failure code surfaces with when it reaches
/// the API layer.
pub mod failure {
    use super::FeatureErrorCode;
    /// Edge flange: the profile/angle test failed (§6.11; measured with angle π).
    pub const FLANGE_PROFILE_REJECTED: &str = "flange_profile_rejected";
    /// Fold: the bend angle is outside the allowed range (§12.6 step 4, current rule).
    pub const FOLD_ANGLE_OUT_OF_RANGE: &str = "fold_angle_out_of_range";
    /// Fold: the bend angle is outside the allowed range, for folds made by older documents (§12.6 step 4).
    pub const FOLD_ANGLE_OUT_OF_RANGE_OLD_RULE: &str = "fold_angle_out_of_range_old_rule";
    /// Fold: the effective K factor is outside [0, 1] (§12.6 step 5).
    pub const FOLD_K_FACTOR_OUT_OF_RANGE: &str = "fold_k_factor_out_of_range";
    /// Fold: the stationary face reference does not resolve to a usable face (§12.6 steps 1, 3).
    pub const FOLD_STATIONARY_FACE_UNUSABLE: &str = "fold_stationary_face_unusable";
    /// Fold: the resolved body is not a sheet-metal body (§12.6 step 2).
    pub const FOLD_BODY_NOT_SHEET: &str = "fold_body_not_sheet";
    /// Fold: the effective bend radius is below 0.001 cm (§12.6 step 6).
    pub const FOLD_RADIUS_TOO_SMALL: &str = "fold_radius_too_small";
    /// Fold: a bend line is not on a usable sheet-metal face (§12.3).
    pub const FOLD_LINE_UNUSABLE: &str = "fold_line_unusable";
    /// Fold: the bend line lies outside the stationary face (§12.3).
    pub const FOLD_LINE_OFF_FACE: &str = "fold_line_off_face";
    /// Fold: the bend relief would leave less than the minimum remnant (§12.5).
    pub const FOLD_REMNANT_TOO_SMALL: &str = "fold_remnant_too_small";
    /// Fold: an unexpected split was detected (§12.5).
    pub const FOLD_SPLIT_BODY: &str = "fold_split_body";
    /// Fold: the relief body could not be built (§12.5).
    pub const FOLD_RELIEF_NOT_BUILT: &str = "fold_relief_not_built";
    /// Fold: the fold has nothing to build from (§12.6 step 0).
    pub const FOLD_NO_FEATURE_DATA: &str = "fold_no_feature_data";
    /// Fold: the unfolded body intersects itself (a warning, §12.5).
    pub const FOLD_BODY_SELF_INTERSECTS: &str = "fold_body_self_intersects";
    /// Fold: the outline of a corner relief could not be built (§12.6).
    pub const FOLD_CORNER_RELIEF_OUTLINE_NOT_BUILT: &str = "fold_corner_relief_outline_not_built";
    /// Fold: the corner relief cut could not be built (§12.6).
    pub const FOLD_CORNER_RELIEF_NOT_BUILT: &str = "fold_corner_relief_not_built";
    /// Fold/edge flange: the Round relief depth is below half the width (§12.6 step 7, §6.10).
    pub const ROUND_RELIEF_TOO_SHALLOW: &str = "round_relief_too_shallow";
    /// Fold: the bend relief width is below 1e-5 cm (§12.6 step 7).
    pub const RELIEF_WIDTH_TOO_SMALL: &str = "relief_width_too_small";
    /// Fold: the two-bend relief size is below 1e-5 cm (§12.6 step 8).
    pub const CORNER_RELIEF_SIZE_TOO_SMALL: &str = "corner_relief_size_too_small";
    /// Edge flange (§6.10 step 1): the effective bend radius is below 0.001 cm; zero
    /// is rejected.
    pub const BEND_RADIUS_TOO_SMALL: &str = "bend_radius_too_small";
    /// Edge flange (§6.10 step 2): the relief depth is negative (shape not Tear).
    pub const RELIEF_DEPTH_NEGATIVE: &str = "relief_depth_negative";
    /// Edge flange (§6.10 step 3): the relief remnant is negative.
    pub const RELIEF_REMNANT_NEGATIVE: &str = "relief_remnant_negative";
    /// Edge flange (§6.10 step 6): the three-bend RoundWithRadius radius is below 1e-5 cm.
    pub const THREE_BEND_RELIEF_RADIUS_TOO_SMALL: &str = "three_bend_relief_radius_too_small";
    /// Edge flange (§6.5, §6.11): the geometry builder rejected the angle as too small.
    pub const FLANGE_ANGLE_TOO_SHALLOW: &str = "flange_angle_too_shallow";
    /// Edge flange (§6.5, §6.11): the geometry builder rejected the angle as invalid.
    pub const FLANGE_ANGLE_UNUSABLE: &str = "flange_angle_unusable";
    /// Flange (§6.9): the width extents intersect each other or leave geometry detached.
    pub const FLANGE_WIDTH_EXTENTS_CLASH: &str = "flange_width_extents_clash";
    /// Flange (§6.9): the flange cuts into the body (a warning).
    pub const FLANGE_CUTS_BODY: &str = "flange_cuts_body";
    /// Flange (§6.9): the flange's bend relief is invalid.
    pub const FLANGE_RELIEF_UNUSABLE: &str = "flange_relief_unusable";
    /// Flange (§6.9): the flange bend failed.
    pub const FLANGE_BEND_NOT_BUILT: &str = "flange_bend_not_built";
    /// Flange (§6.9): the flange compute hit invalid conditions.
    pub const FLANGE_CONDITIONS_UNUSABLE: &str = "flange_conditions_unusable";
    /// Flange (§6.5): the trim/extend of the flange failed.
    pub const FLANGE_TRIM_EXTEND_NOT_BUILT: &str = "flange_trim_extend_not_built";
    /// Contour flange (§6.11): the profile wire is closed.
    pub const CONTOUR_PROFILE_CLOSED: &str = "contour_profile_closed";
    /// Contour flange (§6.11): an arc (or an ellipse's major radius) is
    /// at most thickness + ε and its centre lies on the thickening side.
    pub const CONTOUR_ARC_TOO_TIGHT: &str = "contour_arc_too_tight";
    /// Contour flange (§6.11): a general curve edge (neither line nor
    /// circular/elliptical arc).
    pub const CONTOUR_CURVE_KIND_UNSUPPORTED: &str = "contour_curve_kind_unsupported";
    /// Contour flange (§6.11): a curved edge meets its neighbour at a
    /// corner (the tangents are not codirectional).
    pub const CONTOUR_CURVE_CORNER: &str = "contour_curve_corner";
    /// Contour flange (§6.11 step 1): the profile does not suit a multi-edge contour
    /// join (the flange runs along more than one edge).
    pub const CONTOUR_PROFILE_UNFIT_FOR_EDGE_CHAIN: &str = "contour_profile_unfit_for_edge_chain";
    /// Unfold: the solver failed (§13.4).
    pub const UNFOLD_NOT_SOLVED: &str = "unfold_not_solved";
    /// Unfold: the unfolded result interferes with itself (§13.5 step 5).
    pub const UNFOLD_SELF_OVERLAP: &str = "unfold_self_overlap";
    /// Unfold: a stored bend-face reference no longer resolves (§13.5 step 2).
    pub const UNFOLD_BEND_FACE_LOST: &str = "unfold_bend_face_lost";
    /// Unfold: the stationary face reference resolves to no face (§13.5 step 1).
    pub const UNFOLD_STATIONARY_FACE_LOST: &str = "unfold_stationary_face_lost";
    /// Unfold: no bends for the stationary face (§13.4).
    pub const UNFOLD_NO_BENDS_AT_FACE: &str = "unfold_no_bends_at_face";
    /// Unfold: a face to flatten does not have a ruled surface (§13.4).
    pub const UNFOLD_FACE_NOT_RULED: &str = "unfold_face_not_ruled";
    /// Refold: no valid input (§13.4).
    pub const REFOLD_INPUT_UNUSABLE: &str = "refold_input_unusable";
    /// Refold: no body input (§13.4, §13.5).
    pub const REFOLD_BODY_MISSING: &str = "refold_body_missing";
    /// Refold: no target component resolves (§13.5, the refold input check).
    pub const REFOLD_COMPONENT_MISSING: &str = "refold_component_missing";
    /// Flat pattern: the compute failed (§16.4).
    pub const FLAT_NOT_SOLVED: &str = "flat_not_solved";
    /// Flat pattern: the unfolded result interferes with itself (§16.4).
    pub const FLAT_SELF_OVERLAP: &str = "flat_self_overlap";
    /// Flat pattern: an alignment edge reference was lost (§16.4).
    pub const FLAT_ALIGNMENT_EDGE_LOST: &str = "flat_alignment_edge_lost";
    /// Flat pattern: no alignment face (§16.4).
    pub const FLAT_ALIGNMENT_FACE_MISSING: &str = "flat_alignment_face_missing";
    /// Flat pattern: a cached alignment face was used (warning, §16.4).
    pub const FLAT_ALIGNMENT_FACE_FROM_CACHE: &str = "flat_alignment_face_from_cache";
    /// Cosmetic bend: the reference line is outside the flat pattern (§14.4).
    pub const COSMETIC_LINE_OFF_FLAT: &str = "cosmetic_line_off_flat";
    /// Cosmetic bend: the angle is outside (0, 2π] (§14.4).
    pub const COSMETIC_ANGLE_OUT_OF_RANGE: &str = "cosmetic_angle_out_of_range";
    /// Cosmetic bend: the radius override is negative (§14.4).
    pub const COSMETIC_RADIUS_NEGATIVE: &str = "cosmetic_radius_negative";
    /// Cosmetic bend: the stored bend type is neither PressBrake nor Crease (§14.4).
    pub const COSMETIC_KIND_UNKNOWN: &str = "cosmetic_kind_unknown";
    /// Cosmetic bend: no line selection (§14.4).
    pub const COSMETIC_LINE_MISSING: &str = "cosmetic_line_missing";
    /// Sheet-metal fillet: a junction failed (§15).
    pub const FILLET_JUNCTION_NOT_BUILT: &str = "fillet_junction_not_built";
    /// Sheet-metal fillet: too close to a bend (§15).
    pub const FILLET_TOO_NEAR_BEND: &str = "fillet_too_near_bend";
    /// Sheet-metal chamfer: too close to a bend (§15).
    pub const CHAMFER_TOO_NEAR_BEND: &str = "chamfer_too_near_bend";
    /// Sheet-metal chamfer: a junction failed (§15).
    pub const CHAMFER_JUNCTION_NOT_BUILT: &str = "chamfer_junction_not_built";
    /// Sheet-metal fillet: an edge set's radius is not a positive length (§15).
    pub const FILLET_RADIUS_NOT_POSITIVE: &str = "fillet_radius_not_positive";
    /// Sheet-metal chamfer: an edge set's distance is not a positive length (§15).
    pub const CHAMFER_DISTANCE_NOT_POSITIVE: &str = "chamfer_distance_not_positive";
    /// Sheet-metal fillet or chamfer: an edge is no longer on the body (§15).
    pub const EDGE_TREATMENT_EDGE_LOST: &str = "edge_treatment_edge_lost";
    /// Lofted flange (§7.1): the outline could not be built from the two profiles.
    pub const LOFT_OUTLINE_NOT_BUILT: &str = "loft_outline_not_built";
    /// Lofted flange (§7.1): the compute received other than two profiles.
    pub const LOFT_TOO_FEW_PROFILES: &str = "loft_too_few_profiles";
    /// Lofted flange (§7.1): the profile selection is invalid.
    pub const LOFT_SELECTION_UNUSABLE: &str = "loft_selection_unusable";
    /// Lofted flange (§7.1): the two sketch profiles could not be merged.
    pub const LOFT_PROFILES_NOT_MERGED: &str = "loft_profiles_not_merged";
    /// Lofted flange (§7.2): a negative facet count, or a chord tolerance, facet
    /// distance or facet angle that is not above zero.
    pub const LOFT_FACET_VALUE_NOT_POSITIVE: &str = "loft_facet_value_not_positive";
    /// Lofted flange (§7.1): a Cut or Intersect lofted flange reaches another body, and
    /// cutting or intersecting a sheet body with it is not supported.
    pub const LOFT_BOOLEAN_NOT_SUPPORTED: &str = "loft_boolean_not_supported";
    /// Hem (§8.4): the flat-hem inputs failed the compute validation.
    pub const HEM_FLAT_VALUES_REJECTED: &str = "hem_flat_values_rejected";
    /// Hem (§8.4): the open-hem inputs failed the compute validation.
    pub const HEM_OPEN_VALUES_REJECTED: &str = "hem_open_values_rejected";
    /// Hem (§8.4): the rolled-hem inputs failed the compute validation.
    pub const HEM_ROLLED_VALUES_REJECTED: &str = "hem_rolled_values_rejected";
    /// Hem (§8.4): the rope-hem inputs failed the compute validation.
    pub const HEM_ROPE_VALUES_REJECTED: &str = "hem_rope_values_rejected";
    /// Hem (§8.4): the teardrop-hem inputs failed the compute validation.
    pub const HEM_TEARDROP_VALUES_REJECTED: &str = "hem_teardrop_values_rejected";
    /// Hem (§8.4): the double-hem inputs failed the compute validation.
    pub const HEM_DOUBLE_VALUES_REJECTED: &str = "hem_double_values_rejected";
    /// Rip (§9.4): a reference resolved to more than one entity (e.g. after an upstream split).
    pub const RIP_REFERENCE_AMBIGUOUS: &str = "rip_reference_ambiguous";
    /// Rip (§9.4): a stored reference resolved to nothing.
    pub const RIP_REFERENCE_LOST: &str = "rip_reference_lost";
    /// Rip (§9.4): the component has no sheet-metal data.
    pub const RIP_COMPONENT_NOT_SHEET: &str = "rip_component_not_sheet";
    /// Rip (§9.4): the rip has no target component.
    pub const RIP_COMPONENT_MISSING: &str = "rip_component_missing";
    /// Rip (§9.4): the rip tool body path could not be created.
    pub const RIP_CUT_NOT_BUILT: &str = "rip_cut_not_built";
    /// Rip (§9.2): the rip edge is not tangent-continuous.
    pub const RIP_EDGE_CHAIN_KINKED: &str = "rip_edge_chain_kinked";
    /// Rip (§9.2): the two between-points entities do not lie on the same sheet-metal face.
    pub const RIP_POINTS_ON_DIFFERENT_FACES: &str = "rip_points_on_different_faces";
    /// Corner closure (§10.4 step 1): an edge reference is empty.
    pub const CORNER_EDGE_MISSING: &str = "corner_edge_missing";
    /// Corner closure (§10.4 step 2): the overlap fraction is outside [0, 1].
    pub const CORNER_OVERLAP_OUT_OF_RANGE: &str = "corner_overlap_out_of_range";
    /// Corner closure (§10.4 step 3): the miter gap is below 1e-5 cm (both alignments).
    pub const CORNER_GAP_TOO_SMALL: &str = "corner_gap_too_small";
    /// Corner closure (§10.4 step 4): the determined corner type is neither two- nor
    /// three-bend.
    pub const CORNER_KIND_UNRESOLVED: &str = "corner_kind_unresolved";
    /// Corner closure: the corner could not be analysed when the feature computed (an edge
    /// is not on a flat face of a sheet, or its face has no partner across the sheet).
    pub const CORNER_NOT_ANALYSED: &str = "corner_not_analysed";
    /// Corner closure (§10.4 step 5): a Square two-bend shape uses the Tangent placement.
    pub const CORNER_SQUARE_RELIEF_TANGENT: &str = "corner_square_relief_tangent";
    /// Corner closure (§10.4 step 5): a Round or Square two-bend relief size is below
    /// 1e-5 cm.
    pub const CORNER_TWO_BEND_RELIEF_TOO_SMALL: &str = "corner_two_bend_relief_too_small";
    /// Corner closure (§10.4 step 6): a RoundWithRadius three-bend relief radius is below
    /// 1e-5 cm.
    pub const CORNER_THREE_BEND_RELIEF_TOO_SMALL: &str = "corner_three_bend_relief_too_small";
    /// Corner closure (§10.3): a stored edge reference no longer resolves.
    pub const CORNER_EDGE_LOST: &str = "corner_edge_lost";
    /// Corner closure (§10.3): the edges now form another kind of corner than the one the
    /// feature was made for (a change upstream); the feature keeps its kind.
    pub const CORNER_KIND_CHANGED: &str = "corner_kind_changed";
    /// Corner closure (§10.3): the component has no sheet-metal data.
    pub const CORNER_COMPONENT_NOT_SHEET: &str = "corner_component_not_sheet";
    /// Corner closure (§10.3): the bend type is unknown.
    pub const CORNER_KIND_UNKNOWN: &str = "corner_kind_unknown";
    /// Corner closure (§10.3): the bend type could not be determined.
    pub const CORNER_KIND_NOT_DETERMINED: &str = "corner_kind_not_determined";
    /// Corner closure (§10.3): the corner initialization failed.
    pub const CORNER_SETUP_FAILED: &str = "corner_setup_failed";
    /// Corner closure (§10.3): the corner compute context is invalid.
    pub const CORNER_CONTEXT_MISSING: &str = "corner_context_missing";
    /// Corner closure (§10.3): the two flange edges do not meet.
    pub const CORNER_EDGES_APART: &str = "corner_edges_apart";
    /// Corner closure (§10.3): the corner flat-length computation failed.
    pub const CORNER_FLAT_LENGTH_NOT_SOLVED: &str = "corner_flat_length_not_solved";
    /// Join by bend (§11): both edges lie on the same body.
    pub const JOIN_SAME_BODY: &str = "join_same_body";
    /// Join by bend (§11): the bend geometry eliminates one of the plates.
    pub const JOIN_BEND_CONSUMES_PLATE: &str = "join_bend_consumes_plate";
    /// Join by bend (§11): the junction body union failed.
    pub const JOIN_MERGE_FAILED: &str = "join_merge_failed";
    /// Join by bend (§11): the join left the sheet in more than one body.
    pub const JOIN_BODY_SPLIT: &str = "join_body_split";
    /// Join by bend (§11): a stored edge reference no longer resolves.
    pub const JOIN_EDGE_LOST: &str = "join_edge_lost";
    /// Join by bend (§11): the effective bend radius is below 0.001 cm or not finite.
    pub const JOIN_RADIUS_TOO_SMALL: &str = "join_radius_too_small";
    /// Join by bend (§11): the effective bend relief fails the relief check.
    pub const JOIN_RELIEF_INVALID: &str = "join_relief_invalid";
    /// Join by bend (§11): the compute has no valid context.
    pub const JOIN_CONTEXT_MISSING: &str = "join_context_missing";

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
/// Factories return `Err` where the API returns null, setters `Err` where it returns
/// `false`. [`SheetMetalError::code`] is the API error code and
/// [`SheetMetalError::message`] the text recorded with it as the last error (values are
/// written with the six-significant-digit formatting of [`fmt6`]).
#[derive(Clone, Debug, PartialEq)]
pub enum SheetMetalError {
    /// An internal consistency check failed; the text says which, code
    /// [`FeatureErrorCode::InternalValidationError`].
    InternalValidation(&'static str),
    /// An argument or request was rejected; the text says why, code
    /// [`FeatureErrorCode::BadApiCallError`].
    BadApi(&'static str),
    /// A rule value evaluated at or below its lower bound, code
    /// [`FeatureErrorCode::BadApiCallError`]. The message names the value and gives the
    /// evaluated value and the bound in cm (§4.3, §22.1).
    ValueBelowMin {
        /// The name of the rule value (`"thickness"`, `"bend radius"`, …).
        name: &'static str,
        /// The evaluated value in cm.
        value: f64,
        /// The rejected-at-or-below bound in cm.
        min: f64,
    },
    /// A thickness change passed its own bound but would push a dependent rule value below
    /// its bound; the report names that value, code [`FeatureErrorCode::BadApiCallError`].
    ThicknessUpdateFailed(String),
    /// A rule value could not be written back to its rule; the status says why, code
    /// [`FeatureErrorCode::BadApiCallError`].
    RuleUpdateFailed(String),
    /// The underlying model object is gone: code
    /// [`FeatureErrorCode::UnderlyingObjectDeletedError`].
    Deleted,
    /// The feature's geometry could not be built: the message says why, code
    /// [`FeatureErrorCode::BadApiCallError`] when it surfaces through `add`.
    Compute(&'static str),
    /// A compute that checks every value before it fails: each failing check's
    /// identifier, in check order (never empty). Code
    /// [`FeatureErrorCode::BadApiCallError`] when it surfaces through `add`.
    ComputeAll(Vec<&'static str>),
    /// The rule library's profile file could not be read or written: the message says why,
    /// code [`FeatureErrorCode::OperationFailed`].
    Storage(String),
    /// The operation is not available; the text says which, code
    /// [`FeatureErrorCode::OperationFailed`].
    OperationFailed(&'static str),
}

impl SheetMetalError {
    /// The API error code this failure maps to.
    #[must_use]
    pub fn code(&self) -> FeatureErrorCode {
        match self {
            Self::InternalValidation(_) => FeatureErrorCode::InternalValidationError,
            Self::BadApi(_)
            | Self::ValueBelowMin { .. }
            | Self::ThicknessUpdateFailed(_)
            | Self::RuleUpdateFailed(_)
            | Self::Compute(_)
            | Self::ComputeAll(_) => FeatureErrorCode::BadApiCallError,
            Self::Deleted => FeatureErrorCode::UnderlyingObjectDeletedError,
            Self::Storage(_) | Self::OperationFailed(_) => FeatureErrorCode::OperationFailed,
        }
    }

    /// The text recorded with the failure as the last error.
    #[must_use]
    pub fn message(&self) -> String {
        match self {
            Self::InternalValidation(what) => format!("internal check failed: {what}"),
            Self::BadApi(message) => (*message).to_owned(),
            Self::ValueBelowMin { name, value, min } => format!(
                "the {name} must be above {} cm, not {} cm",
                fmt6(*min),
                fmt6(*value)
            ),
            Self::ThicknessUpdateFailed(report) => {
                format!("the new thickness is refused: {report}")
            }
            Self::RuleUpdateFailed(status) => {
                format!("the rule value could not be updated: {status}")
            }
            Self::Deleted => "the object has been deleted".to_owned(),
            Self::Compute(reason) => (*reason).to_owned(),
            Self::ComputeAll(reasons) => reasons.join("; "),
            Self::Storage(reason) => format!("the rule library could not be stored: {reason}"),
            Self::OperationFailed(reason) => (*reason).to_owned(),
        }
    }
}

impl fmt::Display for SheetMetalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message())
    }
}

impl std::error::Error for SheetMetalError {}

/// The default six-significant-digit float formatting (trailing zeros stripped) the
/// rule-value expression text and the bound-failure messages use (§4.3, §22.1). `1e-6` formats
/// as `1e-06`, `0.001` as `0.001`, `12.34567891` as `12.3457`, `2.5` as `2.5`.
///
/// Works like the `%g` conversion of C's `printf`: the decimal exponent `x` is taken from the value **after** rounding to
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
        // `%g` keeps the sign of a negative zero.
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
            SheetMetalError::BadApi("a rejected argument").code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            SheetMetalError::InternalValidation("a broken record").code(),
            FeatureErrorCode::InternalValidationError
        );
        assert_eq!(
            SheetMetalError::ValueBelowMin {
                name: "bend radius",
                value: 0.0005,
                min: 0.001
            }
            .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            SheetMetalError::Storage(String::new()).code(),
            FeatureErrorCode::OperationFailed
        );
    }

    #[test]
    fn bound_messages_are_formatted_like_the_expression_text() {
        let error = SheetMetalError::ValueBelowMin {
            name: "bend radius",
            value: 0.0005,
            min: 0.001,
        };
        assert_eq!(
            error.message(),
            "the bend radius must be above 0.001 cm, not 0.0005 cm"
        );
        // The measured thickness bound formats as 1e-06.
        let error = SheetMetalError::ValueBelowMin {
            name: "thickness",
            value: 0.0,
            min: 1e-6,
        };
        assert_eq!(
            error.message(),
            "the thickness must be above 1e-06 cm, not 0 cm"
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
        // digits is printed in scientific notation, like `%g`.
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
