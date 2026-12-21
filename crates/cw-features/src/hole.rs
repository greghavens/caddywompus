//! The hole family model (A–L §6): the tap types (§6.2), the per-feature hole state
//! (§6.3) and the hole-owner path of `ClearanceHoleInfo.redefine` (§6.6/§6.7).
//!
//! The hole-owned redefine is the one external reference of [`crate::clearance`]:
//! [`redefine_hole_clearance_info`] applies the roll-back gate first (only when the
//! hole is parametric, §1.6), then the same validation as
//! [`crate::clearance::ClearanceHoleInfo::create`], then rebuilds the hole input
//! from the feature, applies the new clearance key and re-executes it as an edit
//! with its own undo label: the stored key changes, the geometry does not (§6.7).

use crate::clearance::{ClearanceHoleFits, ClearanceHoleInfo};
use crate::component::Component;
use crate::error::FeatureError;
use crate::feature::FeatureId;

/// `holeTapType` (§6.2): starts [`HoleTapType::Simple`]; `setToClearanceHole` makes
/// it [`HoleTapType::Clearance`], `setToTappedHole` [`HoleTapType::Tapped`] or
/// [`HoleTapType::TaperTapped`] (a tapered thread), `setToSimpleHole` back to
/// [`HoleTapType::Simple`]. The numeric values are the request wire values: the
/// tap type starts as Simple (0), the clearance step sets 1, the thread step 2 or
/// 3 (§6.7, request builder).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum HoleTapType {
    /// A plain hole: no tap information (the default).
    #[default]
    Simple = 0,
    /// A clearance hole: the fastener key is recorded, the geometry comes from the
    /// `create*Input` call, never from the table (§6.7, U-HO4).
    Clearance = 1,
    /// A straight tapped hole.
    Tapped = 2,
    /// A tapered tapped hole.
    TaperTapped = 3,
}

impl HoleTapType {
    /// The numeric value the request builder writes (§6.7).
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

/// The stored hole state (§6.3): what the feature carries between edits. The
/// geometry parameters live in the parameter registry; this state holds the
/// tap-specific record.
#[derive(Clone, Debug)]
pub struct HoleState {
    /// The tap type (§6.2).
    pub tap_type: HoleTapType,
    /// The stored clearance fastener key (§6.7: standard, fastener type, size,
    /// fit — the info carries the hole as its owner), `None` unless the tap type
    /// is [`HoleTapType::Clearance`].
    pub clearance: Option<ClearanceHoleInfo>,
}

impl HoleState {
    /// A fresh state: a simple hole with no tap information.
    #[must_use]
    pub fn new() -> Self {
        Self {
            tap_type: HoleTapType::Simple,
            clearance: None,
        }
    }
}

impl Default for HoleState {
    fn default() -> Self {
        Self::new()
    }
}

/// `ClearanceHoleInfo.redefine` on an info taken from a hole (§6.6, §6.7):
///
/// 1. the roll-back gate runs **first** — only when the hole is parametric (§1.6:
///    the gate applies when the hole is parametric, an internal check in the
///    clearance-info implementation); a direct hole is edited directly, with no
///    gate;
/// 2. then the same validation as `create` runs in the same order — a null
///    `standard`, `fastenerType` or `size` fails with code 3 each, then the
///    combination is looked up and a failed lookup fails with code 3 (the
///    lookup's numbers are discarded: the API path never applies them, U-HO4);
/// 3. the hole input is rebuilt from the feature, `setToClearanceHole` is applied
///    to it and the edit re-executes with its own undo label: the stored key
///    changes, the geometry does not.
///
/// A hole without a stored hole state (not a hole feature, or a foreign id) fails
/// with code 2: the rebuild has nothing to rebuild from.
pub fn redefine_hole_clearance_info(
    component: &mut Component,
    hole: FeatureId,
    standard: Option<&str>,
    fastener_type: Option<&str>,
    size: Option<&str>,
    fit: ClearanceHoleFits,
) -> Result<bool, FeatureError> {
    // The gate runs first (§6.7), before the argument checks — and only for a
    // parametric hole (§1.6: the gate applies when the hole is parametric).
    if component.feature(hole).is_some_and(|f| f.is_parametric()) {
        component.rollback_state(hole).check()?;
    }

    // The same validation as `create` (§6.6): the null checks in order, then the
    // table lookup, whose numbers are discarded (§6.7).
    let mut info = ClearanceHoleInfo::create(standard, fastener_type, size, fit)?;
    info.set_owner(Some(hole));

    // The stored key changes; the geometry does not (§6.7).
    let state = component
        .hole_state_mut(hole)
        .ok_or(FeatureError::InternalValidation(
            "hole feature without a hole state",
        ))?;
    state.tap_type = HoleTapType::Clearance;
    state.clearance = Some(info);

    // The edit re-executes with its own undo label (§1.6: after the gate, the
    // setter rebuilds an input from the feature, applies the change to it and
    // re-executes it as an edit request with its own undo label). The exact label
    // text is a capture item (UNCERTAIN.md, CF-23).
    component.record_undo_label("redefine hole clearance info");
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::feature::FeatureClass;

    /// A parametric component with one hole feature carrying a state.
    fn hole_component() -> (Component, FeatureId) {
        let mut comp = Component::new();
        let hole = comp.add_feature(FeatureClass::Hole);
        comp.set_hole_state(hole, HoleState::new());
        (comp, hole)
    }

    /// The key every test installs first: ANSI Unified / Flat Head Machine Screw
    /// (82) / #4 / Normal (§6.8: normal fit 0.1285 in → 0.32639 cm).
    const KEY_STD: &str = "ANSI Unified Screw Threads";
    const KEY_TYPE: &str = "Flat Head Machine Screw (82)";
    const KEY_SIZE: &str = "#4";

    fn install_key(comp: &mut Component, hole: FeatureId, standard: &str, size: &str) {
        let state = comp.hole_state_mut(hole).expect("hole state");
        state.tap_type = HoleTapType::Clearance;
        state.clearance = Some(
            ClearanceHoleInfo::create(
                Some(standard),
                Some(KEY_TYPE),
                Some(size),
                ClearanceHoleFits::Normal,
            )
            .expect("valid key"),
        );
    }

    #[test]
    fn the_gate_runs_before_the_argument_checks() {
        // §6.7: the gate runs first — a parametric hole that is not rolled back
        // fails with code 3 even when the arguments are null.
        let (mut comp, hole) = hole_component();
        install_key(&mut comp, hole, KEY_STD, KEY_SIZE);
        // The marker is at the end: not rolled back.
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            None, // null standard: the gate must fail first
            None,
            None,
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err, FeatureError::NotRolledBack);
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::BadApiCallError,
            "the gate failure is code 3"
        );
        // The model is unchanged: the stored key is still the installed one.
        let state = comp.hole_state(hole).expect("hole state");
        let info = state.clearance.as_ref().expect("stored key");
        assert_eq!(info.size(), KEY_SIZE);
    }

    #[test]
    fn a_suppressed_hole_asks_to_unsuppress() {
        let (mut comp, hole) = hole_component();
        install_key(&mut comp, hole, KEY_STD, KEY_SIZE);
        comp.roll_to(hole).expect("roll to the hole");
        comp.set_suppressed(hole, true).expect("suppress");
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(KEY_STD),
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Loose,
        )
        .unwrap_err();
        assert_eq!(err, FeatureError::Suppressed);
        assert!(err.message().contains("unsuppress"));
    }

    #[test]
    fn a_rolled_back_hole_edits_the_stored_key() {
        let (mut comp, hole) = hole_component();
        install_key(&mut comp, hole, KEY_STD, KEY_SIZE);
        comp.roll_to(hole).expect("roll to the hole");
        let ok = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(KEY_STD),
            Some(KEY_TYPE),
            Some("#6"),
            ClearanceHoleFits::Loose,
        )
        .expect("rolled back: the edit proceeds");
        assert!(ok);
        // The stored key changed; the tap type stays Clearance.
        let state = comp.hole_state(hole).expect("hole state");
        assert_eq!(state.tap_type, HoleTapType::Clearance);
        let info = state.clearance.as_ref().expect("stored key");
        assert_eq!(info.size(), "#6");
        assert_eq!(info.fit(), ClearanceHoleFits::Loose);
        assert_eq!(info.owner(), Some(hole), "the info carries the hole");
        // The edit re-executed with its own undo label (§1.6).
        assert!(
            comp.undo_log()
                .iter()
                .any(|label| label.contains("clearance")),
            "the undo log records the edit: {:?}",
            comp.undo_log()
        );
        // The geometry is untouched: the hole's parameters keep their values.
        let params: Vec<_> = comp
            .feature(hole)
            .expect("hole feature")
            .parameters()
            .iter()
            .map(|pid| comp.param(*pid).expect("param").expression().to_owned())
            .collect();
        assert_eq!(params, vec!["0"; 3], "HoleDepth, HoleDiameter, TipAngle");
    }

    #[test]
    fn a_direct_hole_skips_the_gate() {
        // §1.6: the gate applies when the hole is parametric; a direct design
        // edits directly.
        let mut comp = Component::new_direct();
        let hole = comp.add_feature(FeatureClass::Hole);
        comp.set_hole_state(hole, HoleState::new());
        let ok = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(KEY_STD),
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Close,
        )
        .expect("a direct hole has no gate");
        assert!(ok);
        assert_eq!(
            comp.hole_state(hole).expect("state").tap_type,
            HoleTapType::Clearance
        );
    }

    #[test]
    fn the_validation_is_the_create_validation_in_the_same_order() {
        let (mut comp, hole) = hole_component();
        install_key(&mut comp, hole, KEY_STD, KEY_SIZE);
        comp.roll_to(hole).expect("roll to the hole");

        // Null standard first.
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            None,
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err, FeatureError::NullArgument("standard"));
        // Then the fastener type (a valid standard does not excuse a null type).
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(KEY_STD),
            None,
            Some(KEY_SIZE),
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err, FeatureError::NullArgument("fastenerType"));
        // Then the size.
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(KEY_STD),
            Some(KEY_TYPE),
            None,
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err, FeatureError::NullArgument("size"));
        // Then the lookup: an unknown combination fails with code 3 (the
        // numbers are discarded, so a failed lookup fails the redefine).
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some("No Such Standard"),
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        assert!(err.message().contains("not found"), "{}", err.message());
        // An empty string passes the null check (and fails the lookup) — §6.6.
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(""),
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn a_feature_without_a_hole_state_is_an_internal_failure() {
        // The rebuild has nothing to rebuild from: code 2, not a silent success.
        let mut comp = Component::new_direct();
        let extrude = comp.add_feature(FeatureClass::Extrude);
        let err = redefine_hole_clearance_info(
            &mut comp,
            extrude,
            Some(KEY_STD),
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }
}
