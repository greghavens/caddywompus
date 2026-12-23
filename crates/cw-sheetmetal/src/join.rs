//! §11 Join by Bend — the two-body join feature.
//!
//! The join takes two straight sheet-metal edges, one from each of two bodies, and
//! joins the bodies into one with a new bend between the chosen edges. The API
//! surface (§11 table): [`JoinBendFeatures`] (the collection: `item`, `count`,
//! `itemByName`, `createInput`, `add`), [`JoinBendFeatureInput`] (the only members
//! are the two overrides — the edges cannot be read or changed on the input) and
//! [`JoinBendFeature`] (`edgeOne`/`edgeTwo` get/set with the roll-back, the
//! override getters and the standard feature members).
//!
//! Verified literals (NaFusion10/FusionXLayer10):
//!
//! - `createInput` null edges: "invalid argument edgeOne" (`180b07400`), then
//!   "invalid argument edgeTwo" (`180b07420`) — code 3;
//! - the executeRequest checks (`180b06ee0`–`180b06f48`), in order: "edgeOne must
//!   set", "edgeTwo must be set", "Could not determine parent bodies of the input
//!   edges", "edgeOne and edgeTwo must belong to different bodies";
//! - [`JoinBendFeatures::add`]: "input must be created by calling
//!   joinByBendFeatures.createInput()" (`180b07470`);
//! - the feature edge setters: "Must roll timeline to immediately before this
//!   feature to edit edges" (`180b06750`);
//! - the failure wrappers: "Failed to create Join By Bend: " (`180b06f80`) and
//!   "Failed to edit Join By Bend edge: " (`180b06870`);
//! - the entitlement refusal "Join by Bend is not available since the user is
//!   restricted." — out of scope (caddywompus never refuses for a missing
//!   entitlement), recorded here for the record.
//!
//! The compute (`Na::JoinByBendComputeUtil::compute`, `1810f78a0`, driving
//! `ST::BendConnector`): without a valid compute context the feature fails with
//! the localized `JoinByBendComputeUtil.InvalidContext` message; otherwise, under
//! the kernel version lock, the passes run in order: the tag manager, the two
//! selected edges (`set_selections`; a non-OK result is reported through
//! `Na::SMTKErrorCodes::addError` and ends the compute), the bend radius, the
//! face-extension choice (`set_extend_aligned`) and the bend relief, then
//! `compute`; any non-OK toolkit result is reported the same way. The modelable
//! parts are the free functions [`join_bend_compute_check`],
//! [`join_toolkit_relief_depth`], [`join_toolkit_relief_check`] and
//! [`join_shape_toolkit_kind`]; the toolkit-side steps (context, tag manager,
//! selection, extension choice) need the component and are unmodeled
//! (UNCERTAIN SM-39).
//!
//! The geometry (U-41): the request unites a copy of body two into body one on
//! the successful distinct-body branch; the original first body survives; the
//! joining bend's geometry (which edge moves, bend angle sign) and the feature's
//! created parameters are unsettled (U-41), and the request-level failure strings
//! (`JOIN_BY_BEND_BODY_SPLIT`, `JOIN_BY_BEND_EDGE_REFERENCE_LOST`,
//! `SM_BEND_GEOMETRY_ELIMINATES_PLATE`, `SM_BEND_JUNCTION_INTERSECTION_FAILED`)
//! need real bodies — all unmodeled (UNCERTAIN SM-39). The edge order is
//! established by `18072d0d0` with edge two stored at offset 0x30
//! (`1818eeef0`) — request-level identity, modeled here as the `edge_one`/
//! `edge_two` fields.
//!
//! The standard feature members (`nativeObject`, `createForAssemblyContext`) are
//! not modeled, mirroring the crate's other feature types.

use cw_topology::EdgeId;

use crate::enums::BendReliefShapes;
use crate::error::{SheetMetalError, failure};
use crate::overrides::{BendRadiusOverride, BendReliefOverride};

/// `180b07400`: the `createInput` null-edge literal (first edge).
const INVALID_EDGE_ONE_MSG: &str = "invalid argument edgeOne";
/// `180b07420`: the `createInput` null-edge literal (second edge).
const INVALID_EDGE_TWO_MSG: &str = "invalid argument edgeTwo";
/// `180b06ee0`: the executeRequest unset-edge literal (edge one).
#[allow(dead_code)]
const EDGE_ONE_NOT_SET_MSG: &str = "edgeOne must be set";
/// `180b06f48` range: the executeRequest unset-edge literal (edge two).
#[allow(dead_code)]
const EDGE_TWO_NOT_SET_MSG: &str = "edgeTwo must be set";
/// `180b06f48` range: the executeRequest parent-body failure.
#[allow(dead_code)]
const PARENT_BODIES_MSG: &str = "Could not determine parent bodies of the input edges";
/// `180b06f48` range: the executeRequest same-body failure.
#[allow(dead_code)]
const DIFFERENT_BODIES_MSG: &str = "edgeOne and edgeTwo must belong to different bodies";
/// `180b07470`: the add's non-`createInput` literal.
#[allow(dead_code)]
const INPUT_NOT_FROM_CREATE_MSG: &str =
    "input must be created by calling joinByBendFeatures.createInput()";
/// `180b06750`: the feature edge setters' roll-back literal.
#[allow(dead_code)]
const ROLL_BACK_MSG: &str = "Must roll timeline to immediately before this feature to edit edges";
/// `180b06f80`: the create-failure wrapper prefix.
#[allow(dead_code)]
const FAILED_CREATE_PREFIX: &str = "Failed to create Join By Bend: ";
/// `180b06870`: the edge-edit-failure wrapper prefix.
#[allow(dead_code)]
const FAILED_EDIT_EDGE_PREFIX: &str = "Failed to edit Join By Bend edge: ";
/// The entitlement refusal — out of scope (caddywompus never refuses for a
/// missing entitlement); kept as the record of the verified literal.
#[allow(dead_code)]
const ENTITLEMENT_MSG: &str = "Join by Bend is not available since the user is restricted.";
/// §11 `Na::JoinByBendComputeUtil::compute` (`1810f78a0`): the radius floor (cm) —
/// an effective radius below it, or not finite, fails with
/// `JoinByBendComputeUtil.InvalidBendRadius` (the message is looked up in the
/// string table under that key, with a built-in English fallback).
const MIN_JOIN_BEND_RADIUS_CM: f64 = 0.001;
/// §11: the fixed relief depth handed to the toolkit for the **Tear** shape
/// (internal value 1) — `0.001` cm replaces the relief depth.
const TEAR_TOOLKIT_DEPTH_CM: f64 = 0.001;

/// [`JoinBendId`]: the feature identity of a created join.
///
/// The crate models sheet-metal features standalone, so it uses its own id type:
/// `cw_features::FeatureId` is not constructible outside its own crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct JoinBendId(u32);

impl JoinBendId {
    /// Wraps a raw collection index.
    #[must_use]
    pub const fn new(index: u32) -> Self {
        Self(index)
    }

    /// The raw collection index.
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }
}

// ---------------------------------------------------------------------------
// §11 the compute model (free functions — the compute is separated from `add`,
// mirroring the hem compute check and the flange rule/override validation)
// ---------------------------------------------------------------------------

/// §11 the effective rule/override values the join compute validates, in cm.
///
/// The effective radius is the override when it is active, otherwise the
/// component rule's `bendRadius`; the relief comes from the feature's relief
/// override when it is active, otherwise from the rule (shape, width, depth,
/// minimum remnant). Resolving the pairs is the caller's job (§5).
#[derive(Clone, Debug)]
pub struct JoinBendComputeValues {
    /// The effective bend radius (rule or override), cm.
    pub bend_radius: f64,
    /// The effective bend relief shape.
    pub relief_shape: BendReliefShapes,
    /// The relief width, cm.
    pub relief_width: f64,
    /// The relief depth, cm.
    pub relief_depth: f64,
    /// The relief remnant, cm.
    pub relief_remnant: f64,
}

impl Default for JoinBendComputeValues {
    fn default() -> Self {
        Self {
            bend_radius: 0.0,
            relief_shape: BendReliefShapes::Tear,
            relief_width: 0.0,
            relief_depth: 0.0,
            relief_remnant: 0.0,
        }
    }
}

/// (§11) the modelable radius pass of `Na::JoinByBendComputeUtil::compute`
/// (`1810f78a0`): the effective radius (the override when active, otherwise the
/// component rule's `bendRadius`) fails when it is below **0.001 cm** (0.01 mm)
/// or above `DBL_MAX` — the comparison shape `r < 0.001 || DBL_MAX < r` lets NaN
/// through (both comparisons are false), while +∞ fails. Returns the first
/// failing failure identifier, or `None` when the radius passes.
///
/// The passes the compute runs before and after this one (the tag manager, the
/// two selected edges via `set_selections`, the face-extension choice via
/// `set_extend_aligned`, and the toolkit relief check) are toolkit-side and
/// need the component; the relief side is modeled by
/// [`join_toolkit_relief_depth`] and [`join_toolkit_relief_check`]. Without a
/// valid compute context the feature fails with the localized
/// `JoinByBendComputeUtil.InvalidContext` message — unrepresentable standalone
/// (UNCERTAIN SM-39).
#[must_use]
pub fn join_bend_compute_check(values: &JoinBendComputeValues) -> Option<&'static str> {
    let r = values.bend_radius;
    if r < MIN_JOIN_BEND_RADIUS_CM || f64::MAX < r {
        return Some(failure::JOIN_BY_BEND_INVALID_BEND_RADIUS);
    }
    None
}

/// §11: the relief depth handed to the toolkit. For the **Tear** shape (internal
/// value 1) the depth is replaced by a fixed **0.001 cm** (`1810f78a0`); the
/// other shapes keep their depth.
#[must_use]
pub const fn join_toolkit_relief_depth(shape: BendReliefShapes, depth: f64) -> f64 {
    if matches!(shape, BendReliefShapes::Tear) {
        TEAR_TOOLKIT_DEPTH_CM
    } else {
        depth
    }
}

/// The SMTK relief check (`FUN_180028680`, reported with code 99): the gate is
/// `0.0 <= width && 0.0 <= depth && 0.0 <= remnant`, so any negative value — and
/// NaN, for which `0.0 <= x` is false — is rejected, as is any relief kind
/// outside 0 to 3; for toolkit kind 0 it also needs width ≠ 0 and
/// `width * 0.5 <= depth`, and for kind 1 width ≠ 0 and depth ≠ 0 (which the
/// fixed Tear depth satisfies). Kinds 2 and 3 carry no further requirement.
/// Returns true when the check passes.
#[must_use]
pub const fn join_toolkit_relief_check(kind: i32, width: f64, depth: f64, remnant: f64) -> bool {
    if !(0.0 <= width && 0.0 <= depth && 0.0 <= remnant) {
        return false;
    }
    match kind {
        0 => width != 0.0 && width * 0.5 <= depth,
        1 => width != 0.0 && depth != 0.0,
        2 | 3 => true,
        _ => false,
    }
}

/// The Fusion shape → toolkit kind mapping (settled, SM-40): the shape value passes
/// through as the relief kind. The internal and API enums both order Straight = 0,
/// Tear = 1, Round = 2, and the decompiled join compute (`1810f78a0`) replaces the
/// relief depth for shape value 1 (Tear) with 0.001 — matching the toolkit check's
/// kind-1 "depth ≠ 0" requirement — while no shape → kind conversion appears in the
/// compute, so the shape is handed to `set_bend_relief` unchanged.
#[must_use]
pub const fn join_shape_toolkit_kind(shape: BendReliefShapes) -> i32 {
    match shape {
        BendReliefShapes::Straight => 0,
        BendReliefShapes::Tear => 1,
        BendReliefShapes::Round => 2,
    }
}

// ---------------------------------------------------------------------------
// §11 JoinBendFeatureInput
// ---------------------------------------------------------------------------

/// §11: the join input — the only members are the two overrides; the edges
/// cannot be read or changed on the input (the input is created by
/// [`JoinBendFeatures::create_join_by_bend_feature_input`] with both edges
/// required, so the executeRequest's unset-edge checks
/// (`180b06ee0`–`180b06f48`) are unreachable through the modeled API — the
/// typed factory requires them).
#[derive(Clone, Debug)]
pub struct JoinBendFeatureInput {
    edge_one: EdgeId,
    edge_two: EdgeId,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
}

impl JoinBendFeatureInput {
    /// Builds the input from the factory (both edges required — §11).
    fn new(edge_one: EdgeId, edge_two: EdgeId) -> Self {
        Self {
            edge_one,
            edge_two,
            bend_radius_override: BendRadiusOverride::input(),
            bend_relief_override: BendReliefOverride::input(),
        }
    }

    /// `bendRadiusOverride` (§11): the input-side override (temporary —
    /// §5.2/§1.6).
    #[must_use]
    pub const fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// `bendReliefOverride` (§11): the input-side override (temporary —
    /// §5.3/§1.6).
    #[must_use]
    pub const fn bend_relief_override(&self) -> &BendReliefOverride {
        &self.bend_relief_override
    }

    /// The mutable bend-radius override, for setting the value before `add`.
    #[must_use]
    pub fn bend_radius_override_mut(&mut self) -> &mut BendRadiusOverride {
        &mut self.bend_radius_override
    }

    /// The mutable bend-relief override, for setting the values before `add`.
    #[must_use]
    pub fn bend_relief_override_mut(&mut self) -> &mut BendReliefOverride {
        &mut self.bend_relief_override
    }
}

// ---------------------------------------------------------------------------
// §11 JoinBendFeature
// ---------------------------------------------------------------------------

/// §11: the created join feature.
///
/// The edge setters need the roll-back in Fusion ("Must roll timeline to
/// immediately before this feature to edit edges", `180b06750`); the standalone
/// model applies them immediately (mirroring the hem/corner redefine pattern).
/// The edit-failure wrapper "Failed to edit Join By Bend edge: " (`180b06870`)
/// covers the geometric edit failure — unmodeled (UNCERTAIN SM-39). The null
/// handling of the edge setters was not captured.
#[derive(Clone, Debug)]
pub struct JoinBendFeature {
    id: JoinBendId,
    name: String,
    edge_one: EdgeId,
    edge_two: EdgeId,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
}

impl JoinBendFeature {
    /// The feature identity.
    #[must_use]
    pub const fn id(&self) -> JoinBendId {
        self.id
    }

    /// The timeline name (base name "Join by bend" verified; first plain, nth
    /// "Join by bend{n}" per the per-metatype counter).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `edgeOne` (§11): get.
    #[must_use]
    pub const fn edge_one(&self) -> EdgeId {
        self.edge_one
    }

    /// `edgeOne(value)` (§11): set — needs the roll-back in Fusion
    /// (`180b06750`); applied immediately here.
    pub const fn set_edge_one(&mut self, edge: EdgeId) -> bool {
        self.edge_one = edge;
        true
    }

    /// `edgeTwo` (§11): get.
    #[must_use]
    pub const fn edge_two(&self) -> EdgeId {
        self.edge_two
    }

    /// `edgeTwo(value)` (§11): set — needs the roll-back in Fusion
    /// (`180b06750`); applied immediately here.
    pub const fn set_edge_two(&mut self, edge: EdgeId) -> bool {
        self.edge_two = edge;
        true
    }

    /// `bendRadiusOverride` (§11): the feature-side override (not temporary —
    /// §5.2/§1.6); active only when the input override was active at `add`.
    #[must_use]
    pub const fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// `bendReliefOverride` (§11): the feature-side override (not temporary —
    /// §5.3/§1.6); active only when the input override was active at `add`.
    #[must_use]
    pub const fn bend_relief_override(&self) -> &BendReliefOverride {
        &self.bend_relief_override
    }
}

// ---------------------------------------------------------------------------
// §11 JoinByBendFeatures (collection)
// ---------------------------------------------------------------------------

/// §11: the join feature collection (`item`, `count`, `itemByName`,
/// `createInput`, `add`).
#[derive(Clone, Debug, Default)]
pub struct JoinByBendFeatures {
    features: Vec<JoinBendFeature>,
    count: u32,
}

impl JoinByBendFeatures {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§11).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.features.len()
    }

    /// `item` (§11): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&JoinBendFeature> {
        self.features.get(index)
    }

    /// `itemByName` (§11): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&JoinBendFeature> {
        self.features.iter().find(|feature| feature.name == name)
    }

    /// `createInput(edgeOne, edgeTwo)` (§11): the factory — both edges required
    /// ("invalid argument edgeOne" (`180b07400`) checked first, then
    /// "invalid argument edgeTwo" (`180b07420`), code 3). Both must be straight
    /// sheet-metal edges and `edgeTwo` must be on a **different body** from
    /// `edgeOne` (`SM_BEND_SAME_BODY` is the matching failure) — the
    /// straightness and the body resolution are geometric and unmodeled
    /// (UNCERTAIN SM-39), so arbitrary edge ids pass.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing null-edge literal
    /// (code 3).
    pub fn create_join_by_bend_feature_input(
        &self,
        edge_one: Option<EdgeId>,
        edge_two: Option<EdgeId>,
    ) -> Result<JoinBendFeatureInput, SheetMetalError> {
        let Some(edge_one) = edge_one else {
            return Err(SheetMetalError::BadApi(INVALID_EDGE_ONE_MSG));
        };
        let Some(edge_two) = edge_two else {
            return Err(SheetMetalError::BadApi(INVALID_EDGE_TWO_MSG));
        };
        Ok(JoinBendFeatureInput::new(edge_one, edge_two))
    }

    /// `add(input)` (§11): creates the join feature.
    ///
    /// The execute path runs first the refusals: the non-`createInput` input
    /// ("input must be created by calling
    /// joinByBendFeatures.createInput()", `180b07470`) and the unset edges
    /// ("edgeOne must be set"/"edgeTwo must be set", `180b06ee0`–`180b06f48`) —
    /// unreachable here, the typed factory requires both edges — then the
    /// parent-body resolution ("Could not determine parent bodies of the input
    /// edges") and the distinct-body check ("edgeOne and edgeTwo must belong to
    /// different bodies") — geometric and unmodeled (UNCERTAIN SM-39). The
    /// create-failure wrapper is "Failed to create Join By Bend: " (`180b06f80`).
    ///
    /// The feature then copies the input's overrides: an active input override
    /// activates the feature-side override with the same stored values (the
    /// getters' gating — the Tear relief carries no visible values — applies).
    /// An input override that is active but whose shape needs values it does not
    /// carry (reachable only via `set_shape` after activation) does not
    /// re-activate on the feature side (`setOverride` returns false); the
    /// feature's override stays inactive in that state.
    ///
    /// # Errors
    /// Never — the reachable refusals are the unmodeled geometric checks
    /// (UNCERTAIN SM-39).
    pub fn add(&mut self, input: JoinBendFeatureInput) -> Result<JoinBendFeature, SheetMetalError> {
        let mut bend_radius_override = BendRadiusOverride::feature();
        if input.bend_radius_override.is_overridden()
            && let Some(radius) = input.bend_radius_override.bend_radius_value()
        {
            bend_radius_override.set_override(Some(radius.clone()));
        }
        let mut bend_relief_override = BendReliefOverride::feature();
        if input.bend_relief_override.is_overridden() {
            bend_relief_override.set_override(
                input.bend_relief_override.shape(),
                input.bend_relief_override.width_value().cloned(),
                input.bend_relief_override.depth_value().cloned(),
                input.bend_relief_override.remnant_value().cloned(),
            );
        }
        self.count += 1;
        // Base name "Join by bend" verified: the `DcJoinByBendFeature::make`
        // factory resolves the string-table key "JoinByBendFeature" with the
        // built-in fallback "Join by bend" and writes it to the feature's name
        // member; the inherited `featureBaseName(true)` composes it with the
        // per-metatype counter (first plain, nth "Join by bend{n}").
        let name = if self.count <= 1 {
            "Join by bend".to_owned()
        } else {
            format!("Join by bend{}", self.count)
        };
        let feature = JoinBendFeature {
            id: JoinBendId::new(self.features.len() as u32),
            name,
            edge_one: input.edge_one,
            edge_two: input.edge_two,
            bend_radius_override,
            bend_relief_override,
        };
        self.features.push(feature.clone());
        Ok(feature)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::{FeatureErrorCode, ValueInput};

    fn real(value: f64) -> ValueInput {
        ValueInput::Real(value)
    }

    #[test]
    fn create_input_null_literals() {
        // §11 verified literals: edge one first, then edge two.
        let features = JoinByBendFeatures::new();
        let err = features
            .create_join_by_bend_feature_input(None, Some(EdgeId::new(2)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "invalid argument edgeOne");
        let err = features
            .create_join_by_bend_feature_input(Some(EdgeId::new(1)), None)
            .unwrap_err();
        assert_eq!(err.message(), "invalid argument edgeTwo");
    }

    #[test]
    fn input_members_and_defaults() {
        // §11: the only members are the two overrides; both are temporary and
        // inactive at creation.
        let features = JoinByBendFeatures::new();
        let input = features
            .create_join_by_bend_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
            .unwrap();
        assert!(input.bend_radius_override().is_temporary());
        assert!(!input.bend_radius_override().is_overridden());
        assert!(input.bend_relief_override().is_temporary());
        assert!(!input.bend_relief_override().is_overridden());
        // The never-activated shape is the placeholder (the constructor default —
        // overrides.rs, pinned in UNCERTAIN.md SM-19).
        assert_eq!(input.bend_relief_override().shape(), BendReliefShapes::Tear);
    }

    #[test]
    fn add_copies_edges_and_naming() {
        // §11: the feature carries the input's edges; base name "Join by bend"
        // verified (the make-factory fallback for the "JoinByBendFeature" key),
        // first plain, nth "Join by bend{n}".
        let mut features = JoinByBendFeatures::new();
        let input = features
            .create_join_by_bend_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
            .unwrap();
        let first = features.add(input).unwrap();
        assert_eq!(first.edge_one(), EdgeId::new(1));
        assert_eq!(first.edge_two(), EdgeId::new(2));
        assert_eq!(first.name(), "Join by bend");
        assert_eq!(first.id(), JoinBendId::new(0));
        let input = features
            .create_join_by_bend_feature_input(Some(EdgeId::new(3)), Some(EdgeId::new(4)))
            .unwrap();
        let second = features.add(input).unwrap();
        assert_eq!(second.name(), "Join by bend2");
        assert_eq!(features.count(), 2);
        assert!(features.item_by_name("Join by bend2").is_some());
        // The edge setters apply immediately (the roll-back is Fusion-side).
        let mut feature = features
            .add(
                features
                    .create_join_by_bend_feature_input(Some(EdgeId::new(5)), Some(EdgeId::new(6)))
                    .unwrap(),
            )
            .unwrap();
        assert!(feature.set_edge_one(EdgeId::new(7)));
        assert!(feature.set_edge_two(EdgeId::new(8)));
        assert_eq!(feature.edge_one(), EdgeId::new(7));
        assert_eq!(feature.edge_two(), EdgeId::new(8));
    }

    #[test]
    fn override_transfer() {
        // §11: an active input override activates the feature-side override with
        // the same values; an inactive one stays inactive.
        let mut features = JoinByBendFeatures::new();
        let mut input = features
            .create_join_by_bend_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
            .unwrap();
        assert!(
            input
                .bend_radius_override_mut()
                .set_override(Some(real(0.5)))
        );
        assert!(input.bend_relief_override_mut().set_override(
            BendReliefShapes::Straight,
            Some(real(0.2)),
            Some(real(0.1)),
            Some(real(0.05))
        ));
        let feature = features.add(input).unwrap();
        assert!(!feature.bend_radius_override().is_temporary());
        assert!(feature.bend_radius_override().is_overridden());
        assert_eq!(
            feature.bend_radius_override().bend_radius(),
            Some(&real(0.5))
        );
        assert!(feature.bend_relief_override().is_overridden());
        assert_eq!(
            feature.bend_relief_override().shape(),
            BendReliefShapes::Straight
        );
        assert_eq!(feature.bend_relief_override().width(), Some(&real(0.2)));
        assert_eq!(feature.bend_relief_override().depth(), Some(&real(0.1)));
        assert_eq!(feature.bend_relief_override().remnant(), Some(&real(0.05)));
        // A fresh input without overrides: the feature's overrides stay inactive.
        let mut features = JoinByBendFeatures::new();
        let input = features
            .create_join_by_bend_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
            .unwrap();
        let feature = features.add(input).unwrap();
        assert!(!feature.bend_radius_override().is_overridden());
        assert!(!feature.bend_relief_override().is_overridden());
        assert!(feature.bend_radius_override().bend_radius().is_none());
    }

    #[test]
    fn radius_check_boundaries() {
        // §11: below 0.001 cm or above DBL_MAX fails with
        // JoinByBendComputeUtil.InvalidBendRadius (`r < 0.001 || DBL_MAX < r`);
        // 0.001 itself and NaN (both comparisons false) pass.
        let values = JoinBendComputeValues {
            bend_radius: 0.0,
            ..Default::default()
        };
        assert_eq!(
            join_bend_compute_check(&values),
            Some("JoinByBendComputeUtil.InvalidBendRadius")
        );
        let values = JoinBendComputeValues {
            bend_radius: 1e-6,
            ..Default::default()
        };
        assert_eq!(
            join_bend_compute_check(&values),
            Some("JoinByBendComputeUtil.InvalidBendRadius")
        );
        let values = JoinBendComputeValues {
            bend_radius: 0.001,
            ..Default::default()
        };
        assert_eq!(join_bend_compute_check(&values), None);
        let values = JoinBendComputeValues {
            bend_radius: f64::NAN,
            ..Default::default()
        };
        assert_eq!(join_bend_compute_check(&values), None);
        let values = JoinBendComputeValues {
            bend_radius: f64::INFINITY,
            ..Default::default()
        };
        assert_eq!(
            join_bend_compute_check(&values),
            Some("JoinByBendComputeUtil.InvalidBendRadius")
        );
    }

    #[test]
    fn tear_depth_substitution() {
        // §11: the Tear depth handed to the toolkit is the fixed 0.001 cm; the
        // other shapes keep their depth.
        assert_eq!(
            join_toolkit_relief_depth(BendReliefShapes::Tear, 5.0),
            0.001
        );
        assert_eq!(
            join_toolkit_relief_depth(BendReliefShapes::Straight, 5.0),
            5.0
        );
        assert_eq!(join_toolkit_relief_depth(BendReliefShapes::Round, 0.0), 0.0);
    }

    #[test]
    fn toolkit_relief_check_boundaries() {
        // SMTK FUN_180028680: the `0.0 <= x` gate rejects negative values and
        // NaN, kinds outside 0..3 fail; kind 0 needs width ≠ 0 and
        // width*0.5 ≤ depth; kind 1 needs width ≠ 0 and depth ≠ 0.
        assert!(!join_toolkit_relief_check(0, -1.0, 1.0, 0.0));
        assert!(!join_toolkit_relief_check(0, 1.0, -1.0, 0.0));
        assert!(!join_toolkit_relief_check(0, 1.0, 1.0, -0.1));
        assert!(!join_toolkit_relief_check(4, 1.0, 1.0, 0.0));
        assert!(!join_toolkit_relief_check(-1, 1.0, 1.0, 0.0));
        // NaN fails the `0.0 <= x` gate.
        assert!(!join_toolkit_relief_check(0, f64::NAN, 1.0, 0.0));
        assert!(!join_toolkit_relief_check(2, 1.0, f64::NAN, 0.0));
        assert!(!join_toolkit_relief_check(3, 1.0, 1.0, f64::NAN));
        // Kind 0: width ≠ 0 and depth ≥ width/2.
        assert!(!join_toolkit_relief_check(0, 0.0, 1.0, 0.0));
        assert!(!join_toolkit_relief_check(0, 1.0, 0.49, 0.0));
        assert!(join_toolkit_relief_check(0, 1.0, 0.5, 0.0));
        assert!(join_toolkit_relief_check(0, 1.0, 2.0, 0.0));
        // Kind 1: width ≠ 0 and depth ≠ 0 — the fixed Tear depth satisfies it.
        assert!(!join_toolkit_relief_check(1, 0.0, 0.001, 0.0));
        assert!(!join_toolkit_relief_check(1, 1.0, 0.0, 0.0));
        assert!(join_toolkit_relief_check(1, 1.0, 0.001, 0.0));
        // Kinds 2 and 3: only the negative check applies.
        assert!(join_toolkit_relief_check(2, 0.0, 0.0, 0.0));
        assert!(join_toolkit_relief_check(3, 0.0, 0.0, 0.0));
    }

    #[test]
    fn shape_kind_mapping() {
        // UNCERTAIN SM-40: only the Tear → 1 suggestion is settled; the rest is
        // the internal enum order.
        assert_eq!(join_shape_toolkit_kind(BendReliefShapes::Straight), 0);
        assert_eq!(join_shape_toolkit_kind(BendReliefShapes::Tear), 1);
        assert_eq!(join_shape_toolkit_kind(BendReliefShapes::Round), 2);
    }
}
