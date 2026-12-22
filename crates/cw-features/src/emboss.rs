//! The emboss feature family (A-L §12): the `EmbossFeatures` collection, the
//! `EmbossFeatureInput` request builder and the `EmbossFeature` readback
//! surface, modelled on the settled §12 ground truth.
//!
//! Settled facts modelled here:
//! - §12.1 `EmbossFeatures.createInput(profiles, faces, depth)`: the profiles
//!   are Profile and/or SketchText objects and **all must be co-planar** (a
//!   kernel property this layer cannot read — capture item); a positive depth
//!   protrudes out of the body, a negative depth cuts in. The null checks run
//!   in the settled order (§24.7 EmbossFeatures row): profiles first, then the
//!   input faces, then the depth (code 3 each).
//! - §12.2 `EmbossFeatureInput` defaults: `isTangentChain` **true**,
//!   `horizontalDistance`/`verticalDistance`/`rotationAngle` **0**; `depth`
//!   comes from `createInput` (it has no default of its own — an emboss without
//!   a depth is malformed, so `add` rejects a missing depth with code 3).
//! - §24.7 emboss null checks (code 3): the input members `profiles`,
//!   `inputFaces`, `depth`, `horizontalDistance`, `verticalDistance`,
//!   `rotationAngle`. The feature-side `profiles`/`inputFaces` setters run the
//!   roll-back gate **first** and then the null check (§24.7: "null
//!   `profiles`/`inputFaces` (after the gate)").
//! - §1.6 gated entity-list getter: `EmbossFeature.inputFaces` checks
//!   `isRolledBack` directly and fails with code 3 when the marker is not
//!   immediately before the feature. The `profiles`/`isTangentChain` getters
//!   are not in that list, so they read the state without the gate.
//! - §12.3 `EmbossFeature`: `depth`, `horizontalDistance`, `verticalDistance`
//!   and `rotationAngle` are `ModelParameter`s (the §24.6 role parameters
//!   `Depth`, `Horizontal Distance`, `Vertical Distance`, `Rotation Angle`);
//!   editing through a `ModelParameter` needs no roll-back (§24.6).
//! - The geometric constraints of §12 (profiles co-planar, input faces all on
//!   the same body, "input faces that are not connected", the U-EM1 cap
//!   placement) are kernel output: this layer carries the references only
//!   (capture items, `UNCERTAIN.md`).

use cw_topology::FaceId;

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::extrude::ProfileId;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ModelParameter;

// ---------------------------------------------------------------------------
// The request builder (§12.2)
// ---------------------------------------------------------------------------

/// The emboss request builder (§12.2): the profiles, the input faces, the
/// tangent-chain flag and the four signed values.
///
/// Defaults (§12.2): `isTangentChain` true, `horizontalDistance`/
/// `verticalDistance`/`rotationAngle` 0. `depth` has **no** default — it comes
/// from `createInput` (a required argument), so a fresh input carries none and
/// [`add_emboss`] rejects a missing depth with code 3.
///
/// [`add_emboss`]: crate::add_emboss
#[derive(Clone, Debug)]
pub struct EmbossFeatureInput {
    /// The co-planar profiles (§12.1): Profile and/or SketchText objects,
    /// carried as the resolved profile references. Co-planarity is a kernel
    /// property this layer cannot read.
    pub(crate) profiles: Vec<ProfileId>,
    /// The faces the emboss sits on (§12.2); all on the same body (a kernel
    /// property this layer cannot read).
    pub(crate) input_faces: Vec<FaceId>,
    /// `isTangentChain` (§12.2): include faces tangent to the inputs; default
    /// true.
    pub(crate) is_tangent_chain: bool,
    /// `depth` (§12.2): signed — positive protrudes out of the body, negative
    /// cuts in. No default: it comes from `createInput`.
    pub(crate) depth: Option<ValueInput>,
    /// `horizontalDistance` (§12.2): an offset of the profile on the faces;
    /// default 0.
    pub(crate) horizontal_distance: Option<ValueInput>,
    /// `verticalDistance` (§12.2): an offset of the profile on the faces;
    /// default 0.
    pub(crate) vertical_distance: Option<ValueInput>,
    /// `rotationAngle` (§12.2): a rotation of the profile on the faces;
    /// default 0.
    pub(crate) rotation_angle: Option<ValueInput>,
    /// The target base feature (§3 base-class member).
    pub(crate) target_base_feature: Option<FeatureId>,
}

impl Default for EmbossFeatureInput {
    fn default() -> Self {
        Self {
            profiles: Vec::new(),
            input_faces: Vec::new(),
            is_tangent_chain: true,
            depth: None,
            horizontal_distance: Some(ValueInput::Real(0.0)),
            vertical_distance: Some(ValueInput::Real(0.0)),
            rotation_angle: Some(ValueInput::Real(0.0)),
            target_base_feature: None,
        }
    }
}

impl EmbossFeatureInput {
    /// A fresh input with the §12.2 constructor defaults.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `profiles` (get, §12.2).
    #[must_use]
    pub fn profiles(&self) -> &[ProfileId] {
        &self.profiles
    }

    /// `profiles` (set, §12.2): a null list fails with code 3 (§24.7).
    pub fn set_profiles(&mut self, profiles: Option<Vec<ProfileId>>) -> Result<(), FeatureError> {
        let Some(profiles) = profiles else {
            return Err(FeatureError::NullArgument("profiles"));
        };
        self.profiles = profiles;
        Ok(())
    }

    /// `inputFaces` (get, §12.2).
    #[must_use]
    pub fn input_faces(&self) -> &[FaceId] {
        &self.input_faces
    }

    /// `inputFaces` (set, §12.2): a null list fails with code 3 (§24.7).
    pub fn set_input_faces(&mut self, faces: Option<Vec<FaceId>>) -> Result<(), FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        self.input_faces = faces;
        Ok(())
    }

    /// `isTangentChain` (get/set, §12.2): default true.
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    /// `isTangentChain` (set, §12.2).
    pub const fn set_is_tangent_chain(&mut self, is_tangent_chain: bool) {
        self.is_tangent_chain = is_tangent_chain;
    }

    /// `depth` (get, §12.2): signed; no default (it comes from `createInput`).
    #[must_use]
    pub const fn depth(&self) -> Option<&ValueInput> {
        self.depth.as_ref()
    }

    /// `depth` (set, §12.2): a null depth fails with code 3 (§24.7).
    pub fn set_depth(&mut self, depth: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(depth) = depth else {
            return Err(FeatureError::NullArgument("depth"));
        };
        self.depth = Some(depth);
        Ok(())
    }

    /// `horizontalDistance` (get, §12.2): default 0.
    #[must_use]
    pub const fn horizontal_distance(&self) -> Option<&ValueInput> {
        self.horizontal_distance.as_ref()
    }

    /// `horizontalDistance` (set, §12.2): a null value fails with code 3
    /// (§24.7).
    pub fn set_horizontal_distance(
        &mut self,
        value: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("horizontalDistance"));
        };
        self.horizontal_distance = Some(value);
        Ok(())
    }

    /// `verticalDistance` (get, §12.2): default 0.
    #[must_use]
    pub const fn vertical_distance(&self) -> Option<&ValueInput> {
        self.vertical_distance.as_ref()
    }

    /// `verticalDistance` (set, §12.2): a null value fails with code 3
    /// (§24.7).
    pub fn set_vertical_distance(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("verticalDistance"));
        };
        self.vertical_distance = Some(value);
        Ok(())
    }

    /// `rotationAngle` (get, §12.2): default 0.
    #[must_use]
    pub const fn rotation_angle(&self) -> Option<&ValueInput> {
        self.rotation_angle.as_ref()
    }

    /// `rotationAngle` (set, §12.2): a null value fails with code 3 (§24.7).
    pub fn set_rotation_angle(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("rotationAngle"));
        };
        self.rotation_angle = Some(value);
        Ok(())
    }

    /// `targetBaseFeature` (§3 base-class member).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §3 base-class member).
    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }
}

// ---------------------------------------------------------------------------
// Stored emboss state (Component side table, indexed by FeatureId)
// ---------------------------------------------------------------------------

/// The stored state of a parametric emboss feature (§12.3). Direct features
/// have no state (§6.3 state pattern): their readbacks return null.
#[derive(Clone, Debug)]
pub struct EmbossState {
    profiles: Vec<ProfileId>,
    input_faces: Vec<FaceId>,
    is_tangent_chain: bool,
    depth: Option<ValueInput>,
    horizontal_distance: Option<ValueInput>,
    vertical_distance: Option<ValueInput>,
    rotation_angle: Option<ValueInput>,
    /// The §24.6 role parameters (`Depth`, `Horizontal Distance`, `Vertical
    /// Distance`, `Rotation Angle`), in source order.
    param_ids: Vec<crate::parameter::ParamId>,
}

impl EmbossState {
    fn new(input: &EmbossFeatureInput) -> Self {
        Self {
            profiles: input.profiles.clone(),
            input_faces: input.input_faces.clone(),
            is_tangent_chain: input.is_tangent_chain,
            depth: input.depth.clone(),
            horizontal_distance: input.horizontal_distance.clone(),
            vertical_distance: input.vertical_distance.clone(),
            rotation_angle: input.rotation_angle.clone(),
            param_ids: Vec::new(),
        }
    }

    /// Sets the §24.6 role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The profiles (§12.3).
    #[must_use]
    pub fn profiles(&self) -> &[ProfileId] {
        &self.profiles
    }

    /// The input faces (§12.3, gated getter).
    #[must_use]
    pub fn input_faces(&self) -> &[FaceId] {
        &self.input_faces
    }

    /// `isTangentChain` (§12.3): default true.
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    /// `depth` (§12.3): signed; no default.
    #[must_use]
    pub const fn depth(&self) -> Option<&ValueInput> {
        self.depth.as_ref()
    }

    /// `horizontalDistance` (§12.3): default 0.
    #[must_use]
    pub const fn horizontal_distance(&self) -> Option<&ValueInput> {
        self.horizontal_distance.as_ref()
    }

    /// `verticalDistance` (§12.3): default 0.
    #[must_use]
    pub const fn vertical_distance(&self) -> Option<&ValueInput> {
        self.vertical_distance.as_ref()
    }

    /// `rotationAngle` (§12.3): default 0.
    #[must_use]
    pub const fn rotation_angle(&self) -> Option<&ValueInput> {
        self.rotation_angle.as_ref()
    }
}

// ---------------------------------------------------------------------------
// The collection (§12.1)
// ---------------------------------------------------------------------------

/// The `EmbossFeatures` collection view (§12.1): `createInput`, `add`, `item`,
/// `count`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct EmbossFeatures<'a> {
    comp: &'a Component,
}

impl<'a> EmbossFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Emboss features in creation order (§12.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Emboss)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§12.1): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<EmbossFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(EmbossFeature::new(self.comp, id))
    }

    /// `count` (§12.1): the live Emboss features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§12.1): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<EmbossFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(EmbossFeature::new(self.comp, id))
    }

    /// §12.1 `createInput(profiles, faces, depth)`: the profiles, the input
    /// faces and the depth are stored through the input. The co-planarity of
    /// the profiles and the same-body rule of the faces are kernel properties
    /// this layer cannot read (capture items, `UNCERTAIN.md`).
    #[must_use]
    pub fn create_input(
        profiles: Vec<ProfileId>,
        faces: Vec<FaceId>,
        depth: ValueInput,
    ) -> EmbossFeatureInput {
        let mut input = EmbossFeatureInput::new();
        input.profiles = profiles;
        input.input_faces = faces;
        input.depth = Some(depth);
        input
    }

    /// §12.1 `createInput` from the raw API: a null profile list fails with
    /// code 3 first, then a null face list, then a null depth (code 3 each)
    /// (§24.7 EmbossFeatures row, settled null order).
    pub fn create_input_raw(
        profiles: Option<Vec<ProfileId>>,
        faces: Option<Vec<FaceId>>,
        depth: Option<ValueInput>,
    ) -> Result<EmbossFeatureInput, FeatureError> {
        // The null checks run in the settled order: profiles, faces, depth.
        let Some(profiles) = profiles else {
            return Err(FeatureError::NullArgument("profiles"));
        };
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        let Some(depth) = depth else {
            return Err(FeatureError::NullArgument("depth"));
        };
        Ok(EmbossFeatures::create_input(profiles, faces, depth))
    }

    /// §12.1 `add(input)`: creates the emboss. See [`add_emboss`].
    pub fn add(
        comp: &mut Component,
        input: &mut EmbossFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_emboss(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§12.1)
// ---------------------------------------------------------------------------

/// §12.1 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// Code 3 for a missing depth (the one member with no default) at request time.
pub fn add_emboss(
    comp: &mut Component,
    input: &EmbossFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_emboss(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The §24.6 role order of `DcEmbossFeature::make`: `Depth`, `Horizontal
/// Distance`, `Vertical Distance`, `Rotation Angle`. The emboss exposes all
/// four as `ModelParameter`s (§12.3), so the model allocates all four for every
/// emboss (whether any is conditional is not settled — capture item,
/// `UNCERTAIN.md`).
const EMBROSS_ROLES: &[&str] = &[
    "Depth",
    "Horizontal Distance",
    "Vertical Distance",
    "Rotation Angle",
];

/// The creation checks and the feature creation (§12.1): the depth is required
/// (the one member with no default), the feature is created with the §24.6
/// roles, and the state is stored on parametric designs only.
fn create_emboss(
    comp: &mut Component,
    input: &EmbossFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The depth is required: it has no default and comes from `createInput`. An
    // emboss without a depth is malformed, so a missing depth fails with code 3.
    if input.depth.is_none() {
        return Err(FeatureError::NullArgument("depth"));
    }

    // The request executes: the §24.6 role parameters are allocated in the fixed
    // source order. A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Emboss, EMBROSS_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Emboss, EMBROSS_ROLES)
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its readbacks
    // return null.
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh emboss feature is not live",
                ));
            }
        };
        let mut state = EmbossState::new(input);
        state.set_param_ids(param_ids);
        comp.set_emboss_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§12.3)
// ---------------------------------------------------------------------------

/// The `EmbossFeature` readback surface (§12.3).
#[derive(Clone, Copy, Debug)]
pub struct EmbossFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> EmbossFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The underlying feature record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.feature)
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a EmbossState> {
        self.comp.emboss_state(self.feature)
    }

    /// `profiles` (get, §12.3): the stored profiles. This getter is not in the
    /// §1.6 gated-entity-list list, so it reads the state without the gate;
    /// null for non-parametric.
    #[must_use]
    pub fn profiles(&self) -> Option<&'a [ProfileId]> {
        self.state().map(EmbossState::profiles)
    }

    /// `inputFaces` (get [RB], §12.3 + §1.6): the gated entity-list getter —
    /// code 3 when the marker is not immediately before the feature.
    pub fn input_faces(&self) -> Result<&'a [FaceId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state().map_or(&[], EmbossState::input_faces))
    }

    /// `isTangentChain` (get, §12.3): default true.
    #[must_use]
    pub fn is_tangent_chain(&self) -> Option<bool> {
        self.state().map(EmbossState::is_tangent_chain)
    }

    /// The feature parameter with `role`, when the feature carries it.
    fn param_by_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.feature)?;
        let pid = feature
            .parameters()
            .iter()
            .copied()
            .find(|pid| self.comp.param(*pid).is_some_and(|p| p.role() == role))?;
        self.comp.param(pid)
    }

    /// `depth` (get, §12.3): the feature's `Depth` role parameter. `None` when
    /// the feature has no such parameter (a non-parametric emboss or one whose
    /// roles were not allocated).
    #[must_use]
    pub fn depth(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("Depth")
    }

    /// `horizontalDistance` (get, §12.3): the feature's `Horizontal Distance`
    /// role parameter.
    #[must_use]
    pub fn horizontal_distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("Horizontal Distance")
    }

    /// `verticalDistance` (get, §12.3): the feature's `Vertical Distance` role
    /// parameter.
    #[must_use]
    pub fn vertical_distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("Vertical Distance")
    }

    /// `rotationAngle` (get, §12.3): the feature's `Rotation Angle` role
    /// parameter.
    #[must_use]
    pub fn rotation_angle(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("Rotation Angle")
    }

    /// `profiles` (set [RB], §12.3): the roll-back gate **first**, then the
    /// null check (§24.7: "null `profiles`/`inputFaces` (after the gate)").
    ///
    /// # Errors
    /// Code 3 when the feature cannot be edited (§1.6), then for a null profile
    /// list (§24.7).
    pub fn set_profiles(
        comp: &mut Component,
        feature: FeatureId,
        profiles: Option<Vec<ProfileId>>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(profiles) = profiles else {
            return Err(FeatureError::NullArgument("profiles"));
        };
        if let Some(s) = comp.emboss_state_mut(feature) {
            s.profiles = profiles;
        }
        Ok(())
    }

    /// `inputFaces` (set [RB], §12.3): the roll-back gate **first**, then the
    /// null check (§24.7).
    ///
    /// # Errors
    /// Code 3 when the feature cannot be edited (§1.6), then for a null face
    /// list (§24.7).
    pub fn set_input_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: Option<Vec<FaceId>>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        if let Some(s) = comp.emboss_state_mut(feature) {
            s.input_faces = faces;
        }
        Ok(())
    }

    /// `isTangentChain` (set [RB], §12.3): the roll-back gate first (§1.6).
    ///
    /// # Errors
    /// Code 3 when the feature cannot be edited (§1.6).
    pub fn set_is_tangent_chain(
        comp: &mut Component,
        feature: FeatureId,
        is_tangent_chain: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.emboss_state_mut(feature) {
            s.is_tangent_chain = is_tangent_chain;
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;
    use crate::{Component, add_emboss};

    fn profiles() -> Vec<ProfileId> {
        vec![
            ProfileId(crate::component::ComponentId::NULL, 0),
            ProfileId(crate::component::ComponentId::NULL, 1),
        ]
    }

    fn faces() -> Vec<FaceId> {
        vec![FaceId::new(1), FaceId::new(2)]
    }

    fn depth() -> ValueInput {
        ValueInput::Real(0.2)
    }

    #[test]
    fn create_input_defaults_and_null_order() {
        // §12.2 defaults: tangent chain on, the three offsets at 0, no depth.
        let input = EmbossFeatureInput::new();
        assert!(input.is_tangent_chain());
        assert!(input.depth().is_none());
        assert_eq!(input.horizontal_distance(), Some(&ValueInput::Real(0.0)));
        assert_eq!(input.vertical_distance(), Some(&ValueInput::Real(0.0)));
        assert_eq!(input.rotation_angle(), Some(&ValueInput::Real(0.0)));

        // §12.1 null order: profiles first, then input faces, then depth (code 3).
        let err = EmbossFeatures::create_input_raw(None, None, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = EmbossFeatures::create_input_raw(None, Some(faces()), Some(depth())).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("profiles")));
        let err =
            EmbossFeatures::create_input_raw(Some(profiles()), None, Some(depth())).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputFaces")));
        let err =
            EmbossFeatures::create_input_raw(Some(profiles()), Some(faces()), None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("depth")));
    }

    #[test]
    fn collection_create_input_stores_profiles_faces_depth() {
        let input = EmbossFeatures::create_input(profiles(), faces(), depth());
        assert_eq!(input.profiles().len(), 2);
        assert_eq!(input.input_faces(), &[FaceId::new(1), FaceId::new(2)][..]);
        assert_eq!(input.depth(), Some(&depth()));
        assert!(input.is_tangent_chain());
    }

    #[test]
    fn input_setters_reject_null() {
        let mut input = EmbossFeatureInput::new();
        // §24.7: null profiles / inputFaces / depth / both distances /
        // rotationAngle each fail with code 3.
        let err = input.set_profiles(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("profiles")));
        let err = input.set_input_faces(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputFaces")));
        let err = input.set_depth(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("depth")));
        let err = input.set_horizontal_distance(None).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::NullArgument("horizontalDistance")
        ));
        let err = input.set_vertical_distance(None).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::NullArgument("verticalDistance")
        ));
        let err = input.set_rotation_angle(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("rotationAngle")));
        // A non-null set stores.
        input.set_profiles(Some(profiles())).unwrap();
        input.set_depth(Some(ValueInput::Real(0.5))).unwrap();
        assert_eq!(input.profiles().len(), 2);
        assert_eq!(input.depth(), Some(&ValueInput::Real(0.5)));
    }

    #[test]
    fn add_creates_feature_with_four_roles_and_stores_state() {
        let mut comp = Component::new();
        let input = EmbossFeatures::create_input(profiles(), faces(), depth());
        let id = add_emboss(&mut comp, &input).unwrap();
        let feature = EmbossFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.profiles(), Some(&profiles()[..]));
        assert_eq!(feature.is_tangent_chain(), Some(true));
        // The §24.6 roles are allocated in source order.
        let f = feature.feature().unwrap();
        assert_eq!(f.parameters().len(), 4);
        assert_eq!(f.class(), FeatureClass::Emboss);
        // The feature-side depth parameter carries the Depth role.
        assert!(feature.depth().is_some_and(|p| p.role() == "Depth"));
        assert!(
            feature
                .horizontal_distance()
                .is_some_and(|p| p.role() == "Horizontal Distance")
        );
        assert!(
            feature
                .vertical_distance()
                .is_some_and(|p| p.role() == "Vertical Distance")
        );
        assert!(
            feature
                .rotation_angle()
                .is_some_and(|p| p.role() == "Rotation Angle")
        );
    }

    #[test]
    fn add_without_depth_fails_code_3() {
        let mut comp = Component::new();
        // An input with no depth (the one member with no default) is malformed.
        let mut input = EmbossFeatures::create_input(profiles(), faces(), depth());
        input.depth = None;
        let err = add_emboss(&mut comp, &input).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("depth")));
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(EmbossFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn direct_design_has_no_state_and_null_readbacks() {
        let mut comp = Component::new_direct();
        let input = EmbossFeatures::create_input(profiles(), faces(), depth());
        let id = add_emboss(&mut comp, &input).unwrap();
        let feature = EmbossFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        // §6.3: a direct feature has no state, so its state readbacks are null.
        // The §24.6 role parameters exist on both design kinds (the shared add
        // body allocates them), so `depth` still resolves.
        assert!(feature.profiles().is_none());
        assert!(feature.is_tangent_chain().is_none());
        assert!(feature.depth().is_some_and(|p| p.role() == "Depth"));
    }

    #[test]
    fn gated_input_faces_getter_needs_rollback() {
        let mut comp = Component::new();
        let input = EmbossFeatures::create_input(profiles(), faces(), depth());
        let id = add_emboss(&mut comp, &input).unwrap();
        // The marker is at the end: the feature is not rolled back, so the
        // gated getter fails with code 3 (§1.6).
        let err = EmbossFeatures::new(&comp)
            .item(0)
            .unwrap()
            .input_faces()
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature and the getter reads the list.
        comp.roll_to(id).unwrap();
        let got = EmbossFeatures::new(&comp)
            .item(0)
            .unwrap()
            .input_faces()
            .unwrap();
        assert_eq!(got, &[FaceId::new(1), FaceId::new(2)][..]);
    }

    #[test]
    fn feature_setters_gate_before_null_check() {
        let mut comp = Component::new();
        let input = EmbossFeatures::create_input(profiles(), faces(), depth());
        let id = add_emboss(&mut comp, &input).unwrap();
        // The marker is at the end: the gate fails first (§24.7 "after the gate"
        // means the gate runs before the null check).
        let err = EmbossFeature::set_profiles(&mut comp, id, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = EmbossFeature::set_input_faces(&mut comp, id, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the gate passes, then a null list
        // fails with code 3 (§24.7).
        comp.roll_to(id).unwrap();
        let err = EmbossFeature::set_profiles(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("profiles")));
        let err = EmbossFeature::set_input_faces(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputFaces")));
        // A non-null set stores.
        EmbossFeature::set_profiles(&mut comp, id, Some(profiles())).unwrap();
        let view = EmbossFeatures::new(&comp);
        assert_eq!(view.item(0).unwrap().profiles(), Some(&profiles()[..]));
    }

    #[test]
    fn set_is_tangent_chain_updates_state() {
        let mut comp = Component::new();
        let input = EmbossFeatures::create_input(profiles(), faces(), depth());
        let id = add_emboss(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        EmbossFeature::set_is_tangent_chain(&mut comp, id, false).unwrap();
        let view = EmbossFeatures::new(&comp);
        assert_eq!(view.item(0).unwrap().is_tangent_chain(), Some(false));
    }

    #[test]
    fn collection_counts_and_names() {
        let mut comp = Component::new();
        let input = EmbossFeatures::create_input(profiles(), faces(), depth());
        let id = add_emboss(&mut comp, &input).unwrap();
        let view = EmbossFeatures::new(&comp);
        assert_eq!(view.count(), 1);
        // The default name is the class name plus the running number.
        let name = comp.feature(id).unwrap().name().to_owned();
        assert!(view.item_by_name(&name).is_some());
        assert!(view.item_by_name("Emboss9999").is_none());
        assert_eq!(view.item(0).unwrap().id(), id);
        // Index out of range fails with code 3 (§1.2).
        let err = view.item(1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
}
