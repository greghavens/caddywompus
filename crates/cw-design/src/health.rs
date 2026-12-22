//! Timeline health (design-structure.md §2.5) and compute-status messages.
//!
//! A timeline object reports `FeatureHealthStates`: Healthy 0, Warning 1, Error 2,
//! Suppressed 3, RolledBack 4, Unknown 5. For a live object the tests run in this order:
//! suppression, roll-back, error, warning, healthy. An object without a backing feature
//! (a timeline group's own object) reports Unknown.
//!
//! A compute records a list of status codes, each a health identifier with a severity.
//! The message is looked up in two steps: the identifier names a message key (for most
//! identifiers the key is the identifier itself; the [`MESSAGE_KEY_RENAMES`] table lists
//! the ones whose key differs), and the key names a text in a [`MessageCatalog`].
//! `errorOrWarningMessage` appends the message of every status code in order, with no
//! separator, and is empty unless the state is Warning or Error.

use serde::{Deserialize, Serialize};

use crate::types::HealthState;

/// The severity of one compute status code.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Severity {
    /// The compute finished with a warning.
    Warning,
    /// The compute failed.
    Error,
}

/// One compute status code: a health identifier and its severity.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct ComputeStatus {
    /// The health identifier (for example `EXTRUDE_ZERO_DISTANCE_ERROR`).
    pub identifier: String,
    /// Warning or error.
    pub severity: Severity,
}

impl ComputeStatus {
    /// A warning status.
    #[must_use]
    pub fn warning(identifier: impl Into<String>) -> Self {
        Self {
            identifier: identifier.into(),
            severity: Severity::Warning,
        }
    }

    /// An error status.
    #[must_use]
    pub fn error(identifier: impl Into<String>) -> Self {
        Self {
            identifier: identifier.into(),
            severity: Severity::Error,
        }
    }
}

/// The health identifiers whose message key differs from the identifier, as
/// `(identifier, key)`. Every other identifier is its own key.
pub const MESSAGE_KEY_RENAMES: &[(&str, &str)] = &[
    (
        "SILHOUETTE_SPLIT_SHEET_FAIL",
        "PartingSplittingSheetFailure",
    ),
    ("SILHOUETTE_SPLIT_PARTING_LINE_FAIL", "PartingLineFailure"),
    (
        "SILHOUETTE_SPLIT_NON_PLANAR_PARTING",
        "PartingLineNonPlanarParting",
    ),
    ("SILHOUETTE_SPLIT_SPLIT_BODY_FAIL", "PartingSplitFailure"),
    (
        "SILHOUETTE_SPLIT_SPLIT_FACES_FAIL",
        "PartingFaceSplitFailure",
    ),
    ("XREF_DESIGN_MISSING", "XRefDesignMissing"),
    ("XREF_TARGETCOMPONENT_MISSING", "XRefTargetComponentMissing"),
    ("PROJECT_SOURCE_LOST", "ProjectSourceLost"),
    ("RELINK_CONSTRAINTS_REMOVED", "differentEntityTypeRelinked"),
    ("SKETCH_REFPLANE_LOST", "SketchPlaneLost"),
    (
        "HOLE_TOOLBODY_REFERENCE_EDGE_ERROR",
        "HoleToolBodyCreationReferenceError",
    ),
    ("INVALID_WEB_TOOL", "InvalidWebTool"),
    ("INVALID_RIB_TOOL", "InvalidRibTool"),
    ("RIB_COMPUTE_FAILED", "RibComputeFailed"),
    ("ALIGN_GEOMETRY_NOT_FOUND", "AlignGeometryNotFound"),
    ("ALIGN_SOLVE_FAILED", "AlignSolveFailed"),
    ("BAD_SWEEP_PATH", "BadSweepPath"),
    ("BAD_GUIDE_RAIL", "BadGuideRail"),
    ("NEGATIVE_GUIDE_RAIL", "NegativeGuideRail"),
    ("NO_TARGET_SWEEP_BODY", "NoIntersectingTargetBodyError"),
    ("NONPLANAR_SWEEP_PROF", "SweepProfileNonPlanarError"),
    ("SWEEP_TAGGING_ERROR", "SweepTaggingError"),
    ("SWEEP_PATH_MISSES_PROF", "SweepProfilePlaneNotIntersecting"),
    ("MESH_SECTION_FAILED", "MeshPlanarSectionRequestFailed"),
    ("MESH_PLANE_CUT_FAILED", "MeshPlaneCutFailed"),
    ("GENERIC_MODELING_ERROR", "GenericModelingError"),
    (
        "FAIL_TO_PROJECT_SOME_PROFILE_TO_REMOTE_SURFACE",
        "failToProjectSomeProfileToRemoteSurface",
    ),
    ("REFERENCE_GEOMETRY_CHANGED", "ReferenceGeometryChanged"),
    (
        "WorkAxisFromCurvedSurfaceNormalVectorError",
        "WorkAxisFromCurvedSurfacePointDirectionError",
    ),
    (
        "MOVE_FACES_GENERATE_MULTIPLE_LUMP_ERROR",
        "MoveFaceGeneralError",
    ),
    (
        "INVALID_LOFTED_FLANGE_SELECTION",
        "LoftedFlangeInvalidSelection",
    ),
    ("EXTRUDE_BOOLEAN_FAIL", "extendBooleanFail"),
    (
        "EXTRUDE_FAIL_TO_FIND_TO_NEXT_TARGET",
        "failTofindToNextTarget",
    ),
    (
        "EXTRUDE_FAIL_TO_PROJECT_PROFILE_TO_REMOTE_SURFACE",
        "failToProjectProfileToRemoteSurface",
    ),
    ("DRAFT_PARTING_LINE_FAILED", "DraftPartingLineFailed"),
    (
        "DRAFT_ERR_GENERAL_SPLINE_UNSUPPORTED",
        "DraftNotSupportedOnGenericSplineFaces",
    ),
    (
        "DRAFT_PARTING_LINE_NOT_INTERSECT",
        "DraftPartingLineNoIntersect",
    ),
    ("REVOLVE_AXIS_IS_INVALID", "REVOLVE_INVALID_AXIS"),
    (
        "FEATURE_ENTITY_TYPE_IS_INVALID",
        "FEATURE_ENTITY_TYPE_INVALID",
    ),
    ("DERIVED_CONTEXT_NOT_FOUND", "DERIVED_REFERENCE_NOT_FOUND"),
    ("STOCK_MODEL_COMPUTE_FAILED", "StockModelBodyCompute"),
    ("STOCK_MODEL_DELETE_FEATURE", "StockModelDeleteFeature"),
    ("LIP_MULTIPLE_BODY_ERR", "LIP_GEOM_SPLIT_BODY_ERR"),
    ("OPERATION_INTERRUPTED", "FUSION_OPERATION_INTERRUPTED"),
    ("INVALID_SKETCH_DIMENSION", "InvalidSketchDimension"),
    ("INVALID_SKETCH_CONSTRAINT", "InvalidSketchConstraint"),
];

/// The message key of a health identifier: the renamed key when the table lists one,
/// otherwise the identifier itself.
#[must_use]
pub fn message_key(identifier: &str) -> &str {
    MESSAGE_KEY_RENAMES
        .iter()
        .find(|(id, _)| *id == identifier)
        .map_or(identifier, |(_, key)| key)
}

/// The text behind a message key.
pub trait MessageCatalog {
    /// The message text of `key`.
    fn text(&self, key: &str) -> String;
}

/// The built-in catalog: messages written for caddywompus, keyed by message key. A key
/// with no written text reports a generic sentence naming the key.
#[derive(Clone, Copy, Debug, Default)]
pub struct DefaultCatalog;

impl MessageCatalog for DefaultCatalog {
    fn text(&self, key: &str) -> String {
        let text = match key {
            "GenericModelingError" => "The modeling operation could not be completed.",
            "EXTRUDE_ZERO_DISTANCE_ERROR" => "The extrusion distance must not be zero.",
            "DERIVED_REFERENCE_NOT_FOUND" => "A referenced item of the derived design is missing.",
            "FEATURE_FAILED_TO_CREATE" => "The feature could not be created.",
            "ENTITY_REFERENCE_LOST" => "An input of the feature no longer exists.",
            _ => match crate::construction::messages::text(key) {
                Some(text) => text,
                None => return format!("Compute problem: {key}."),
            },
        };
        text.to_owned()
    }
}

/// The health of one timeline object, from its state, in the settled test order:
/// no backing feature → Unknown; suppressed → Suppressed; rolled back → RolledBack; an
/// error status → Error; a warning status → Warning; otherwise Healthy.
#[must_use]
pub fn derive_health(
    has_backing_feature: bool,
    suppressed: bool,
    rolled_back: bool,
    statuses: &[ComputeStatus],
) -> HealthState {
    if !has_backing_feature {
        return HealthState::UnknownFeatureHealthState;
    }
    if suppressed {
        return HealthState::SuppressedFeatureHealthState;
    }
    if rolled_back {
        return HealthState::RolledBackFeatureHealthState;
    }
    if statuses.iter().any(|s| s.severity == Severity::Error) {
        return HealthState::ErrorFeatureHealthState;
    }
    if statuses.iter().any(|s| s.severity == Severity::Warning) {
        return HealthState::WarningFeatureHealthState;
    }
    HealthState::HealthyFeatureHealthState
}

/// `errorOrWarningMessage`: empty unless `health` is Warning or Error; otherwise the
/// message of every status code in order, appended with no separator.
#[must_use]
pub fn error_or_warning_message(
    health: HealthState,
    statuses: &[ComputeStatus],
    catalog: &dyn MessageCatalog,
) -> String {
    if !matches!(
        health,
        HealthState::WarningFeatureHealthState | HealthState::ErrorFeatureHealthState
    ) {
        return String::new();
    }
    statuses
        .iter()
        .map(|s| catalog.text(message_key(&s.identifier)))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn health_follows_the_settled_test_order() {
        let err = [ComputeStatus::error("X")];
        let warn = [ComputeStatus::warning("Y")];
        assert_eq!(
            derive_health(false, true, true, &err),
            HealthState::UnknownFeatureHealthState
        );
        assert_eq!(
            derive_health(true, true, true, &err),
            HealthState::SuppressedFeatureHealthState
        );
        assert_eq!(
            derive_health(true, false, true, &err),
            HealthState::RolledBackFeatureHealthState
        );
        let both = [ComputeStatus::warning("Y"), ComputeStatus::error("X")];
        assert_eq!(
            derive_health(true, false, false, &both),
            HealthState::ErrorFeatureHealthState
        );
        assert_eq!(
            derive_health(true, false, false, &warn),
            HealthState::WarningFeatureHealthState
        );
        assert_eq!(
            derive_health(true, false, false, &[]),
            HealthState::HealthyFeatureHealthState
        );
    }

    #[test]
    fn message_lookup_is_two_level() {
        assert_eq!(
            message_key("GENERIC_MODELING_ERROR"),
            "GenericModelingError"
        );
        assert_eq!(
            message_key("DERIVED_CONTEXT_NOT_FOUND"),
            message_key("DERIVED_REFERENCE_NOT_FOUND")
        );
        // An identifier outside the table is its own key.
        assert_eq!(
            message_key("EXTRUDE_ZERO_DISTANCE_ERROR"),
            "EXTRUDE_ZERO_DISTANCE_ERROR"
        );
        assert_eq!(MESSAGE_KEY_RENAMES.len(), 46);
    }

    #[test]
    fn message_appends_every_code_without_separator() {
        let statuses = [
            ComputeStatus::warning("EXTRUDE_ZERO_DISTANCE_ERROR"),
            ComputeStatus::error("GENERIC_MODELING_ERROR"),
        ];
        let m = error_or_warning_message(
            HealthState::ErrorFeatureHealthState,
            &statuses,
            &DefaultCatalog,
        );
        assert_eq!(
            m,
            "The extrusion distance must not be zero.\
             The modeling operation could not be completed."
        );
        assert_eq!(
            error_or_warning_message(
                HealthState::RolledBackFeatureHealthState,
                &statuses,
                &DefaultCatalog
            ),
            ""
        );
    }
}
