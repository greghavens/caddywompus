//! The roll-back gate (§1.6): the precondition every gated setter on an existing feature
//! checks before it runs.
//!
//! Editing a feature's parameters is only permitted when the feature sits behind the timeline
//! marker (the design is *rolled back*). The gate's outcome has three states:
//!
//! - the feature has no timeline object (a direct-design feature, edited directly) or the
//!   timeline marker is not immediately before the feature → code 3, model unchanged;
//! - the handle names no feature in the collection (finding 12: a dead or foreign handle
//!   is **not** a direct feature) → code 3, model unchanged;
//! - the feature is rolled back **but suppressed** → code 3 whose message asks to unsuppress
//!   it first;
//! - rolled back and not suppressed → the edit proceeds.
//!
//! Two documented exceptions: the `name` setter is *not* gated (§3), and editing through a
//! `ModelParameter` needs no roll-back at all (§24.6) — except the volumetric to-mesh roles
//! (`paramElementSize`, `paramSmallMeshThreshold`), which §1.6 keeps rollTo-gated even for a
//! `ModelParameter` edit.
//!
//! The gate's state is read from the [`RollBackState`] the timeline records for the feature;
//! this module holds only the decision itself, so it can be tested without a timeline.

use crate::error::FeatureError;

/// The roll-back state of one feature, as the timeline records it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RollBackState {
    /// The feature has a timeline object and the timeline marker sits immediately before it.
    RolledBack,
    /// The feature has a timeline object but is suppressed.
    RolledBackSuppressed,
    /// The feature has a timeline object and sits behind the timeline marker, but the
    /// marker is not immediately before it: earlier nodes sit between the marker and
    /// this feature (finding 1 — a node behind the marker is distinguished from the
    /// node immediately after it). The design is rolled back, but not to this feature;
    /// `rollTo` it first. The gate fails with code 3 ("not rolled back"); suppression
    /// is not distinguished in this state — the marker position fails first.
    PastMarker,
    /// The feature has a timeline object but the marker is elsewhere: the design is not
    /// rolled back to this feature. Code 3 ("the feature was not rolled back").
    NotRolledBack,
    /// The feature has no timeline object: it is edited directly (direct design). Code 3
    /// with the same "not rolled back" message.
    Direct,
    /// The handle names no feature in the collection — a dead or foreign handle. Finding 12:
    /// a missing handle is **not** a direct feature; the shared lookup reads it as this
    /// distinct state so the gated setters fail with code 3 instead of reporting success
    /// without updating anything.
    Missing,
}

impl RollBackState {
    /// The gate decision for this state. `Ok(())` means the gated edit may run; the `Err`
    /// carries the failure the gated setter returns (code 3, model unchanged).
    pub const fn check(self) -> Result<(), FeatureError> {
        match self {
            Self::RolledBack => Ok(()),
            Self::RolledBackSuppressed => Err(FeatureError::Suppressed),
            Self::PastMarker | Self::NotRolledBack | Self::Direct => {
                Err(FeatureError::NotRolledBack)
            }
            Self::Missing => Err(FeatureError::InvalidArgument("feature")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rolled_back_passes_the_gate() {
        assert!(RollBackState::RolledBack.check().is_ok());
    }

    #[test]
    fn direct_feature_is_rejected_without_error_record_change() {
        let err = RollBackState::Direct.check().unwrap_err();
        assert_eq!(err, FeatureError::NotRolledBack);
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn parametric_feature_elsewhere_on_the_timeline_is_rejected_too() {
        // "If the feature has no timeline object (a direct design) or is not rolled back,
        // the call fails with code 3 (the message says the feature was not rolled back)."
        let err = RollBackState::NotRolledBack.check().unwrap_err();
        assert_eq!(err, FeatureError::NotRolledBack);
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        assert!(err.message().contains("not rolled back"));
    }

    #[test]
    fn a_node_behind_the_marker_fails_the_gate_too() {
        // Finding 1: the marker must sit immediately before the feature. A node behind
        // the marker (an earlier rolled-back node sits between them) fails with code 3
        // "not rolled back" — the same decision, but the timeline records the distinct
        // state so the two positions stay distinguishable.
        let err = RollBackState::PastMarker.check().unwrap_err();
        assert_eq!(err, FeatureError::NotRolledBack);
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        assert!(err.message().contains("not rolled back"));
    }

    #[test]
    fn suppressed_feature_asks_to_unsuppress() {
        let err = RollBackState::RolledBackSuppressed.check().unwrap_err();
        assert_eq!(err, FeatureError::Suppressed);
        assert!(err.message().contains("unsuppress"));
    }

    #[test]
    fn a_missing_handle_is_not_a_direct_feature() {
        // Finding 12: the shared lookup reads a dead or foreign handle as
        // Missing, not Direct — the gate fails with code 3 instead of letting
        // a setter report success without updating anything.
        let err = RollBackState::Missing.check().unwrap_err();
        assert_eq!(err, FeatureError::InvalidArgument("feature"));
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
    }
}
