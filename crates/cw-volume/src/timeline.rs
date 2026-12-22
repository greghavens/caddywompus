//! The host feature/timeline model and the shared edit-precondition helper.
//!
//! Every graph-mutating method of the volumetric API (`GraphNodes.add`, `GraphNode.deleteMe`,
//! `GraphNodePin.connect`/`disconnect`, every property setter including the control-point
//! map edits and the three geometry setters, and `TransformReferenceGraphNodeProperty.value`)
//! first checks two conditions, in this order, and fails with code 3 if either does not hold:
//!
//! 1. the object must have been obtained through a **`VolumetricCustomFeature`** — a model
//!    reached only through its `VolumetricModelFeature` cannot be edited through this API;
//! 2. the **timeline marker must sit immediately after that custom feature**: its position in
//!    the creation-order feature list plus one.
//!
//! This module holds the single decision so every caller can be tested against it.
//!
//! Two documented exceptions: `registerCustomSDFCallback` has **no** timeline-marker
//! precondition, and the `GraphNode.name` setter performs no precondition check at all.

use crate::error::{VolumeError, VolumeErrorCode};

/// The feature a volumetric model object was obtained through.
///
/// Only objects obtained through a [`FeatureOwner::VolumetricCustomFeature`] are editable
/// through the graph API; a model reached only through its `VolumetricModelFeature` fails the
/// edit precondition with code 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FeatureOwner {
    /// The model belongs to a `VolumetricCustomFeature`: editable when the timeline
    /// marker sits immediately after it.
    VolumetricCustomFeature,
    /// The model belongs to a `VolumetricModelFeature`: never editable through this API,
    /// whatever the marker does.
    VolumetricModelFeature,
}

/// Where the timeline marker sits relative to the custom feature owning the model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TimelineMarkerState {
    /// The marker sits immediately after the custom feature: edits run.
    ImmediatelyAfterCustomFeature,
    /// The marker is anywhere else (before the feature, after another feature, or the
    /// timeline is not rolled back at all): edits fail with code 3.
    Elsewhere,
}

/// The shared edit precondition. `Ok(())` means the mutating method may run. The feature
/// association is checked first ([`VolumeError::NoCustomFeature`]), then the marker
/// ([`VolumeError::EditPrecondition`]); both are code 3 and leave the model unchanged.
pub fn check_edit_preconditions(
    owner: FeatureOwner,
    marker: TimelineMarkerState,
) -> Result<(), VolumeError> {
    if !owner.is_editable_owner() {
        return Err(VolumeError::NoCustomFeature);
    }
    if !marker.allows_edit() {
        return Err(VolumeError::EditPrecondition);
    }
    Ok(())
}

impl FeatureOwner {
    /// Whether a graph owned by this feature can ever be edited through the API, whatever
    /// the timeline marker does.
    #[must_use]
    pub const fn is_editable_owner(self) -> bool {
        matches!(self, Self::VolumetricCustomFeature)
    }
}

impl TimelineMarkerState {
    /// Whether the marker position allows edits for a custom-feature-owned model.
    #[must_use]
    pub const fn allows_edit(self) -> bool {
        matches!(self, Self::ImmediatelyAfterCustomFeature)
    }
}

/// The two precondition inputs bundled for callers: the model's feature owner and the
/// timeline-marker position. Every gated property operation takes one and runs
/// [`check_edit_preconditions`] before mutating anything.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct EditContext {
    /// The feature the model belongs to.
    pub owner: FeatureOwner,
    /// Where the timeline marker sits relative to that feature.
    pub marker: TimelineMarkerState,
}

impl EditContext {
    /// A context that passes the gate: custom-feature owner, marker immediately after.
    #[must_use]
    pub const fn editable() -> Self {
        Self {
            owner: FeatureOwner::VolumetricCustomFeature,
            marker: TimelineMarkerState::ImmediatelyAfterCustomFeature,
        }
    }

    /// A context that fails the gate: marker anywhere else.
    #[must_use]
    pub const fn blocked() -> Self {
        Self {
            owner: FeatureOwner::VolumetricCustomFeature,
            marker: TimelineMarkerState::Elsewhere,
        }
    }

    /// A context owned by a `VolumetricModelFeature`: never editable.
    #[must_use]
    pub const fn model_feature() -> Self {
        Self {
            owner: FeatureOwner::VolumetricModelFeature,
            marker: TimelineMarkerState::ImmediatelyAfterCustomFeature,
        }
    }

    /// The gate decision: `Ok(())` lets the gated operation run, `Err` is
    /// [`VolumeError::EditPrecondition`] (code 3) and leaves the model unchanged.
    pub fn check(&self) -> Result<(), VolumeError> {
        check_edit_preconditions(self.owner, self.marker)
    }
}

/// Re-exported so callers can assert the code without importing the error module.
pub const EDIT_PRECONDITION_CODE: VolumeErrorCode = VolumeErrorCode::BadApiCallError;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn custom_feature_with_marker_immediately_after_passes() {
        assert!(
            check_edit_preconditions(
                FeatureOwner::VolumetricCustomFeature,
                TimelineMarkerState::ImmediatelyAfterCustomFeature
            )
            .is_ok()
        );
    }

    #[test]
    fn marker_elsewhere_fails_with_code_3() {
        let err = check_edit_preconditions(
            FeatureOwner::VolumetricCustomFeature,
            TimelineMarkerState::Elsewhere,
        )
        .unwrap_err();
        assert_eq!(err, VolumeError::EditPrecondition);
        assert_eq!(err.code(), EDIT_PRECONDITION_CODE);
        assert_eq!(err.code() as i32, 3);
    }

    #[test]
    fn model_feature_graph_is_never_editable() {
        // Even with the marker immediately after (impossible in practice, but the owner
        // check alone must refuse), a VolumetricModelFeature graph is not editable.
        let err = check_edit_preconditions(
            FeatureOwner::VolumetricModelFeature,
            TimelineMarkerState::ImmediatelyAfterCustomFeature,
        )
        .unwrap_err();
        assert_eq!(err, VolumeError::NoCustomFeature);
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert!(!FeatureOwner::VolumetricModelFeature.is_editable_owner());
        // The association is checked before the marker.
        let err = check_edit_preconditions(
            FeatureOwner::VolumetricModelFeature,
            TimelineMarkerState::Elsewhere,
        )
        .unwrap_err();
        assert_eq!(err, VolumeError::NoCustomFeature);
    }

    #[test]
    fn helper_predicates_agree_with_the_gate() {
        for owner in [
            FeatureOwner::VolumetricCustomFeature,
            FeatureOwner::VolumetricModelFeature,
        ] {
            for marker in [
                TimelineMarkerState::ImmediatelyAfterCustomFeature,
                TimelineMarkerState::Elsewhere,
            ] {
                let gate = check_edit_preconditions(owner, marker).is_ok();
                assert_eq!(gate, owner.is_editable_owner() && marker.allows_edit());
            }
        }
    }
}
