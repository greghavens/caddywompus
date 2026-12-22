//! The stitch (surface utility) feature family (M-Z §11.1): the
//! `StitchFeatures` collection, the `StitchFeatureInput` request builder and
//! the `StitchFeature` readback surface, modelled on the settled §11.1
//! ground truth.
//!
//! Settled facts modelled here:
//! - §11.1 `StitchFeatures.createInput(stitchSurfaces, tolerance, operation =
//!   NewBodyFeatureOperation)`: the surfaces are open BRepBodies. The result
//!   depends on what the surfaces enclose (several closed volumes produce
//!   several solids; connected open shells produce one non-solid body) — a
//!   kernel property this layer cannot read.
//! - §11.1 `tolerance` must be a length. A fresh Stitch dialog starts at
//!   0.01 cm (0.1 mm), but the API requires an explicit tolerance: the input
//!   carries no default tolerance and `createInput` rejects a null tolerance
//!   with code 3. The input setter rejects a null ValueInput with code 3 and
//!   performs no range or unit check at set time (§24.7 general rule — the
//!   mirror §4.1 precedent).
//! - §11.1 documents **no value filter** for `operation` (unlike the §5.1
//!   offset rule, where `add` rejects values outside {3, 4}): the model
//!   stores the raw integer everywhere — input setter, `createInput` and
//!   `add`. The input constructor default is unsettled too; the model stores
//!   0 until `createInput` applies its argument (CF-148).
//! - §11.1 `add`: the description names **no** check for the stitch family,
//!   so the feature is created with the provisional tolerance role and the
//!   state is stored on parametric designs only (§6.3). §11.1 states no
//!   empty-list rule (CF-149).
//! - §11.1 `StitchFeature`: `stitchSurfaces` RW (setter needs rollTo);
//!   `tolerance` a read-only `ModelParameter` (§21.1 property table;
//!   ModelParameter edits are not gated, §21.1d); `operation` RW (setter
//!   needs rollTo); there is **no** `setInputEntities` member (the §21.1c
//!   member listing: assemblyContext, stitchSurfaces set/get, tolerance,
//!   operation set/get, nativeObject, createForAssemblyContext). §21.1d gates
//!   exactly two members: the `operation` setter and the `stitchSurfaces`
//!   setter; the getters run no roll-back check (§21.1d: a member not
//!   listed runs none, whatever the header says).
//! - §21.2: the persisted stitch feature fields include
//!   `stitchingTol` (the best evidence for the tolerance ModelParameter role
//!   — CF-147), `isSolidOperation` and `booleanOperation` (where the
//!   operation lands in the persisted data), `sourceBodiesRef` and
//!   `deletedBodies`.
//! - §11.1 doc bug: the input's `operation` doc refers to an `isSolid`
//!   property, but the input class has no such property — the model has no
//!   `isSolid` member either.
//! - Divergences (settled precedents applied): the §21.1c member listing for
//!   `StitchFeatureInput` names no `targetBaseFeature` member, but
//!   §11.1 and the §21.1 property table list the property RW — the model
//!   stores the field. Line 138's target-base-feature check (the target must
//!   be a `BaseFeature` and be active) is not modelled at `add`, following
//!   the mirror/offset/patch precedent (CF-20 covers the edit-state
//!   question).
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in
//! `UNCERTAIN.md`): the default-name key (CF-146), the provisional tolerance
//! role (CF-147), the operation filter and constructor default (CF-148) and
//! the empty surface list at `add` (CF-149).

use cw_topology::BodyId;

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::extrude::FeatureOperations;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ModelParameter;

// ---------------------------------------------------------------------------
// The input object (§11.1)
// ---------------------------------------------------------------------------

/// The `StitchFeatureInput` request object (§11.1).
///
/// The `operation` field stores the raw API integer: §11.1 documents no value
/// filter for the stitch family (unlike the §5.1 offset rule), so every
/// surface stores whatever the caller set and the constructor default (0)
/// stands until `createInput` applies its argument (CF-148). The
/// `targetBaseFeature` field is input-only: the §21.1 property table lists it
/// on the input and not on the feature.
#[derive(Clone, Debug)]
pub struct StitchFeatureInput {
    stitch_surfaces: Vec<BodyId>,
    tolerance: Option<ValueInput>,
    operation: i32,
    target_base_feature: Option<FeatureId>,
}

impl Default for StitchFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl StitchFeatureInput {
    /// A fresh input: no surfaces, no tolerance (the API requires an explicit
    /// tolerance — §11.1), no target base feature.
    #[must_use]
    pub fn new() -> Self {
        Self {
            stitch_surfaces: Vec::new(),
            // Unobservable through the createInput path (it always applies
            // its argument); the constructor default is unsettled (CF-148).
            tolerance: None,
            operation: 0,
            target_base_feature: None,
        }
    }

    /// `stitchSurfaces` (get, §11.1).
    #[must_use]
    pub fn stitch_surfaces(&self) -> &[BodyId] {
        &self.stitch_surfaces
    }

    /// `stitchSurfaces` (set, §11.1): a null list fails with code 3 (§24.7
    /// general rule). No value filter: the surfaces need not be connected or
    /// coplanar (the result depends on what they enclose — kernel properties
    /// this layer cannot read).
    pub fn set_stitch_surfaces(
        &mut self,
        surfaces: Option<Vec<BodyId>>,
    ) -> Result<(), FeatureError> {
        let Some(surfaces) = surfaces else {
            return Err(FeatureError::NullArgument("stitchSurfaces"));
        };
        self.stitch_surfaces = surfaces;
        Ok(())
    }

    /// `tolerance` (get, §11.1): null until a successful set or `createInput`.
    #[must_use]
    pub const fn tolerance(&self) -> Option<&ValueInput> {
        self.tolerance.as_ref()
    }

    /// `tolerance` (set, §11.1): a null ValueInput fails with code 3; no
    /// range or unit check happens at set time (§24.7 general rule — the
    /// mirror §4.1 precedent). The value must be a length (§11.1: the
    /// tolerance must be a length) — the unit is a request-time concern the
    /// model does not read.
    pub fn set_tolerance(&mut self, tolerance: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(tolerance) = tolerance else {
            return Err(FeatureError::NullArgument("tolerance"));
        };
        self.tolerance = Some(tolerance);
        Ok(())
    }

    /// `operation` (get, §11.1): the raw stored integer.
    #[must_use]
    pub const fn operation(&self) -> i32 {
        self.operation
    }

    /// `operation` (get, §11.1) as the typed value: `None` outside the
    /// documented range 0..=4 (`from_api_value`).
    #[must_use]
    pub const fn operation_typed(&self) -> Option<FeatureOperations> {
        FeatureOperations::from_api_value(self.operation)
    }

    /// `operation` (set, §11.1) from the typed value: delegates to the raw
    /// setter.
    pub const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation.api_value();
    }

    /// `operation` (set, §11.1) from the raw API integer: §11.1 documents no
    /// value filter for the stitch family (unlike the §5.1 offset rule), so
    /// every value is stored (CF-148).
    pub const fn set_operation_raw(&mut self, operation: i32) {
        self.operation = operation;
    }

    /// `targetBaseFeature` (get, §11.1): null by default; input-only (the
    /// feature does not expose it).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §11.1): stores the reference; null is the
    /// default read-back.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }
}

// ---------------------------------------------------------------------------
// The feature state (§6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric stitch feature (M-Z §11.1). Direct
/// features carry no state (§6.3): their readbacks return null.
#[derive(Clone, Debug)]
pub struct StitchState {
    stitch_surfaces: Vec<BodyId>,
    tolerance: Option<ValueInput>,
    operation: i32,
    /// The tolerance role parameter(s) allocated at `add`.
    param_ids: Vec<crate::parameter::ParamId>,
}

impl StitchState {
    fn new(input: &StitchFeatureInput) -> Self {
        Self {
            stitch_surfaces: input.stitch_surfaces.clone(),
            tolerance: input.tolerance.clone(),
            operation: input.operation,
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The stitch surfaces (§11.1).
    #[must_use]
    pub fn stitch_surfaces(&self) -> &[BodyId] {
        &self.stitch_surfaces
    }

    /// The tolerance value the input carried at creation (§11.1).
    #[must_use]
    pub const fn tolerance(&self) -> Option<&ValueInput> {
        self.tolerance.as_ref()
    }

    /// The raw stored operation (§11.1).
    #[must_use]
    pub const fn operation(&self) -> i32 {
        self.operation
    }

    /// Sets the stitch surfaces (the gated setter path).
    pub fn set_stitch_surfaces(&mut self, surfaces: Vec<BodyId>) {
        self.stitch_surfaces = surfaces;
    }

    /// Sets the tolerance value (a future compute path; the API feature
    /// exposes the tolerance only as a read-only ModelParameter).
    pub fn set_tolerance(&mut self, tolerance: Option<ValueInput>) {
        self.tolerance = tolerance;
    }

    /// Sets the raw stored operation (the gated setter path).
    pub const fn set_operation(&mut self, operation: i32) {
        self.operation = operation;
    }
}

// ---------------------------------------------------------------------------
// The collection (§11.1)
// ---------------------------------------------------------------------------

/// The `StitchFeatures` collection view (§11.1): `item`, `count`,
/// `createInput`, `add`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct StitchFeatures<'a> {
    comp: &'a Component,
}

impl<'a> StitchFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Stitch features in creation order (§11.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Stitch)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§11.1): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<StitchFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(StitchFeature::new(self.comp, id))
    }

    /// `count` (§11.1): the live Stitch features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§11.1): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<StitchFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(StitchFeature::new(self.comp, id))
    }

    /// §11.1 `createInput(stitchSurfaces, tolerance, operation =
    /// NewBodyFeatureOperation)`: the three arguments fill the input. The
    /// operation is stored as the typed value (the raw path
    /// [`StitchFeatures::create_input_raw`] accepts any integer).
    #[must_use]
    pub fn create_input(
        stitch_surfaces: Vec<BodyId>,
        tolerance: ValueInput,
        operation: FeatureOperations,
    ) -> StitchFeatureInput {
        let mut input = StitchFeatureInput::new();
        input.stitch_surfaces = stitch_surfaces;
        input.tolerance = Some(tolerance);
        input.operation = operation.api_value();
        input
    }

    /// §11.1 `createInput` from the raw API: a null surface list fails with
    /// code 3 first, then a null tolerance (code 3 each — the API requires an
    /// explicit tolerance, §11.1). The **operation has no value filter**: §11.1
    /// documents none for the stitch family (CF-148), so any integer is stored.
    ///
    /// # Errors
    /// Code 3 for a null surface list or a null tolerance.
    pub fn create_input_raw(
        stitch_surfaces: Option<Vec<BodyId>>,
        tolerance: Option<ValueInput>,
        operation: i32,
    ) -> Result<StitchFeatureInput, FeatureError> {
        // The null checks run in order: surfaces, then tolerance.
        let Some(stitch_surfaces) = stitch_surfaces else {
            return Err(FeatureError::NullArgument("stitchSurfaces"));
        };
        let Some(tolerance) = tolerance else {
            return Err(FeatureError::NullArgument("tolerance"));
        };
        let mut input =
            StitchFeatures::create_input(stitch_surfaces, tolerance, FeatureOperations::default());
        input.operation = operation;
        Ok(input)
    }

    /// §11.1 `add(input)`: creates the stitch. See [`add_stitch`].
    pub fn add(
        comp: &mut Component,
        input: &StitchFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_stitch(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§11.1)
// ---------------------------------------------------------------------------

/// The provisional role of the stitch tolerance parameter. §24.6 has no
/// stitch row; §11.1 says the feature's `tolerance` is a `ModelParameter` and
/// §21.2 names the persisted stitch feature field `stitchingTol` —
/// the best evidence for the role string the model allocates (capture item,
/// CF-147).
const STITCH_ROLES: &[&str] = &["stitchingTol"];

/// §11.1 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// §11.1 documents **no** `add` check for the stitch family (unlike the §5.1
/// offset rule): the only failure path is the internal-validation guard below.
pub fn add_stitch(
    comp: &mut Component,
    input: &StitchFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_stitch(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§11.1): no argument checks — the `createInput` path
/// enforces the explicit tolerance, and the input itself carries whatever the
/// caller set. The feature is created with the provisional tolerance role,
/// and the state is stored on parametric designs only.
fn create_stitch(
    comp: &mut Component,
    input: &StitchFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // §3.5: a surface an active Remove has removed is absent (code 3).
    comp.check_body_inputs(input.stitch_surfaces())?;
    // The request executes: the provisional role parameter is allocated in the
    // fixed source order. A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Stitch, STITCH_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Stitch, STITCH_ROLES)
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its state readbacks
    // return null. The tolerance role parameter exists on both design kinds
    // (the shared add body allocates it).
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh stitch feature is not live",
                ));
            }
        };
        let mut state = StitchState::new(input);
        state.set_param_ids(param_ids);
        comp.set_stitch_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§11.1)
// ---------------------------------------------------------------------------

/// The `StitchFeature` readback surface (§11.1).
#[derive(Clone, Copy, Debug)]
pub struct StitchFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> StitchFeature<'a> {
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

    fn state(&self) -> Option<&'a StitchState> {
        self.comp.stitch_state(self.feature)
    }

    /// The feature parameter with `role`, when the feature carries it. The
    /// stitch tolerance parameter resolves on **both design kinds** (§11.1 +
    /// the shared add body allocates it; ModelParameter edits are not gated,
    /// §21.1d).
    fn param_by_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.feature)?;
        let pid = feature
            .parameters()
            .iter()
            .copied()
            .find(|pid| self.comp.param(*pid).is_some_and(|p| p.role() == role))?;
        self.comp.param(pid)
    }

    /// `stitchSurfaces` (get, §11.1): the stitched bodies; null for a direct
    /// feature (§6.3). The getter runs no roll-back check (§21.1d lists only
    /// the setter).
    #[must_use]
    pub fn stitch_surfaces(&self) -> Option<&'a [BodyId]> {
        self.state().map(StitchState::stitch_surfaces)
    }

    /// `tolerance` (§11.1): the feature's tolerance `ModelParameter` (the
    /// provisional `stitchingTol` role — CF-147). Read-only (§21.1 property
    /// table); editing through it needs no roll-back (§21.1d: ModelParameter
    /// edits are not gated). Resolves on **both design kinds** (the shared add
    /// body allocates the role).
    #[must_use]
    pub fn tolerance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("stitchingTol")
    }

    /// `operation` (get, §11.1): read-only; the raw stored integer, null for
    /// a direct feature (§6.3).
    #[must_use]
    pub fn operation(&self) -> Option<i32> {
        self.state().map(StitchState::operation)
    }

    // -----------------------------------------------------------------------
    // The gated setters (§11.1): associated functions over the component, the
    // house pattern for feature-side setters (offset §5.1 precedent). §21.1d
    // gates exactly these two members: the `stitchSurfaces` setter
    // and the `operation` setter.
    // -----------------------------------------------------------------------

    /// `stitchSurfaces` (set [RB], §11.1): a null list fails with code 3
    /// first (§1.6 precedent: the argument check runs before the gate), then
    /// the roll-back gate (code 3 when not editable), then the store. No value
    /// filter: §11.1 documents none (CF-148 applies to the surfaces too — the
    /// connectivity of the list is a kernel property).
    ///
    /// # Errors
    /// Code 3 for a null list, then for a feature that cannot be edited
    /// (§1.6).
    pub fn set_stitch_surfaces(
        comp: &mut Component,
        feature: FeatureId,
        surfaces: Option<Vec<BodyId>>,
    ) -> Result<(), FeatureError> {
        let Some(surfaces) = surfaces else {
            return Err(FeatureError::NullArgument("stitchSurfaces"));
        };
        comp.rollback_state(feature).check()?;
        comp.check_body_inputs(&surfaces)?;
        if let Some(s) = comp.stitch_state_mut(feature) {
            s.set_stitch_surfaces(surfaces);
        }
        Ok(())
    }

    /// `operation` (set [RB], §11.1) from the typed value: delegates to the
    /// raw setter, so the same path runs for both forms.
    pub fn set_operation(
        comp: &mut Component,
        feature: FeatureId,
        operation: FeatureOperations,
    ) -> Result<(), FeatureError> {
        Self::set_operation_raw(comp, feature, operation.api_value())
    }

    /// `operation` (set [RB], §11.1) from the raw API integer: §11.1 documents
    /// no value filter for the stitch family (CF-148), so no value check runs
    /// before the roll-back gate (§21.1d).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_operation_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.stitch_state_mut(feature) {
            s.set_operation(value);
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
    use crate::{Component, add_stitch};

    fn bodies() -> Vec<BodyId> {
        vec![BodyId::new(0), BodyId::new(1)]
    }

    fn tolerance() -> ValueInput {
        ValueInput::Real(0.01)
    }

    #[test]
    fn create_input_defaults() {
        // §11.1: no default tolerance (the API requires an explicit one),
        // no target base feature, empty surface list.
        let input = StitchFeatureInput::new();
        assert!(input.stitch_surfaces().is_empty());
        assert!(input.tolerance().is_none());
        assert!(input.target_base_feature().is_none());

        // The typed createInput fills the three arguments.
        let input = StitchFeatures::create_input(
            bodies(),
            tolerance(),
            FeatureOperations::NewBodyFeatureOperation,
        );
        assert_eq!(input.stitch_surfaces(), &[BodyId::new(0), BodyId::new(1)]);
        assert_eq!(input.tolerance(), Some(&ValueInput::Real(0.01)));
        assert_eq!(input.operation(), 3);
        assert_eq!(
            input.operation_typed(),
            Some(FeatureOperations::NewBodyFeatureOperation)
        );
    }

    #[test]
    fn create_input_null_order() {
        // §24.7 general rule: null surfaces first, then null tolerance (code 3
        // each — the API requires an explicit tolerance, §11.1).
        let err = StitchFeatures::create_input_raw(None, Some(tolerance()), 3).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("stitchSurfaces")));
        let err = StitchFeatures::create_input_raw(Some(bodies()), None, 3).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("tolerance")));
    }

    #[test]
    fn create_input_raw_accepts_any_operation() {
        // CF-148: §11.1 documents no value filter for the stitch family
        // (unlike the §5.1 offset rule) — any integer is stored.
        for value in [0, 2, 5, -1, i32::MAX] {
            let input =
                StitchFeatures::create_input_raw(Some(bodies()), Some(tolerance()), value).unwrap();
            assert_eq!(input.operation(), value);
        }
    }

    #[test]
    fn input_setters() {
        let mut input = StitchFeatureInput::new();
        // Null lists and null tolerance fail with code 3 (§24.7).
        let err = input.set_stitch_surfaces(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = input.set_tolerance(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        input.set_stitch_surfaces(Some(bodies())).unwrap();
        assert_eq!(input.stitch_surfaces(), &bodies());
        input.set_tolerance(Some(ValueInput::Real(0.5))).unwrap();
        assert_eq!(input.tolerance(), Some(&ValueInput::Real(0.5)));

        // The raw operation setter stores every value (CF-148); the typed
        // setter and the raw enum read-back round-trip.
        input.set_operation_raw(7);
        assert_eq!(input.operation(), 7);
        assert!(input.operation_typed().is_none());
        input.set_operation(FeatureOperations::NewComponentFeatureOperation);
        assert_eq!(
            input.operation_typed(),
            Some(FeatureOperations::NewComponentFeatureOperation)
        );

        // The target base feature stores and clears.
        let base = FeatureId(crate::component::ComponentId::NULL, 9);
        assert!(input.set_target_base_feature(Some(base)));
        assert_eq!(input.target_base_feature(), Some(base));
        input.set_target_base_feature(None);
        assert!(input.target_base_feature().is_none());
    }

    #[test]
    fn add_stores_state_parametric() {
        // §11.1 documents no add check: the creation succeeds and the readbacks
        // report the stored state.
        let mut comp = Component::new();
        let input =
            StitchFeatures::create_input(bodies(), tolerance(), FeatureOperations::default());
        let id = add_stitch(&mut comp, &input).unwrap();
        let feature = StitchFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.stitch_surfaces(), Some(&bodies()[..]));
        assert_eq!(feature.operation(), Some(0));
        assert_eq!(StitchFeatures::new(&comp).count(), 1);
    }

    #[test]
    fn add_empty_surfaces_accepted() {
        // CF-149: §11.1 states no empty-list rule; the model accepts an empty
        // surface list at createInput and add.
        let mut comp = Component::new();
        let input = StitchFeatures::create_input(
            Vec::new(),
            tolerance(),
            FeatureOperations::NewBodyFeatureOperation,
        );
        add_stitch(&mut comp, &input).unwrap();
        assert_eq!(
            StitchFeatures::new(&comp)
                .item(0)
                .unwrap()
                .stitch_surfaces(),
            Some(&[][..])
        );
    }

    #[test]
    fn add_direct_design_state_null_but_parameter_live() {
        // §6.3 state pattern: a direct feature has no state (the readbacks are
        // null), but the shared add body allocates the tolerance role parameter
        // on both design kinds.
        let mut comp = Component::new_direct();
        let input = StitchFeatures::create_input(
            bodies(),
            tolerance(),
            FeatureOperations::NewBodyFeatureOperation,
        );
        let id = add_stitch(&mut comp, &input).unwrap();
        let feature = StitchFeature::new(&comp, id);
        assert!(feature.stitch_surfaces().is_none());
        assert!(feature.operation().is_none());
        // The tolerance ModelParameter resolves on both design kinds.
        assert!(feature.tolerance().is_some());
        // The state readbacks stay null and the gated setters fail (no timeline
        // object, §1.6).
        let err = StitchFeature::set_stitch_surfaces(&mut comp, id, Some(bodies())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn tolerance_parameter_role_provisional() {
        // CF-147: §24.6 has no stitch row; the model allocates the tolerance
        // ModelParameter with the provisional role "stitchingTol" (the §21.2
        // persisted field name).
        let mut comp = Component::new();
        let input = StitchFeatures::create_input(
            bodies(),
            tolerance(),
            FeatureOperations::NewBodyFeatureOperation,
        );
        add_stitch(&mut comp, &input).unwrap();
        let feature = StitchFeatures::new(&comp).item(0).unwrap();
        let param = feature.tolerance().expect("the tolerance parameter");
        assert_eq!(param.role(), "stitchingTol");
        // role_units falls back to "cm" for unknown roles (parameter.rs): the
        // tolerance is a length.
        assert_eq!(param.units(), "cm");
    }

    #[test]
    fn gated_setters_need_rollback() {
        // §1.6/§21.1d: the marker is at the end — the feature is not rolled
        // back, so the two gated members fail with code 3.
        let mut comp = Component::new();
        let input = StitchFeatures::create_input(
            bodies(),
            tolerance(),
            FeatureOperations::NewBodyFeatureOperation,
        );
        let id = add_stitch(&mut comp, &input).unwrap();
        let err = StitchFeature::set_stitch_surfaces(&mut comp, id, Some(bodies())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = StitchFeature::set_operation_raw(&mut comp, id, 4).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The null checks run before the gate (§1.6 precedent).
        let err = StitchFeature::set_stitch_surfaces(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("stitchSurfaces")));
        // Roll the marker to the feature: the setters store.
        comp.roll_to(id).unwrap();
        StitchFeature::set_stitch_surfaces(&mut comp, id, Some(vec![BodyId::new(5)])).unwrap();
        assert_eq!(
            StitchFeatures::new(&comp)
                .item(0)
                .unwrap()
                .stitch_surfaces(),
            Some(&[BodyId::new(5)][..])
        );
        StitchFeature::set_operation(
            &mut comp,
            id,
            FeatureOperations::NewComponentFeatureOperation,
        )
        .unwrap();
        assert_eq!(
            StitchFeatures::new(&comp).item(0).unwrap().operation(),
            Some(4)
        );
    }

    #[test]
    fn collection_item_and_name() {
        // item out of range → code 3 (§1.2); itemByName exact match only.
        let mut comp = Component::new();
        let input =
            StitchFeatures::create_input(bodies(), tolerance(), FeatureOperations::default());
        add_stitch(&mut comp, &input).unwrap();
        let err = StitchFeatures::new(&comp).item(1).unwrap_err();
        assert!(matches!(err, FeatureError::BadIndex));
        let name = comp
            .feature(StitchFeatures::new(&comp).item(0).unwrap().id())
            .unwrap()
            .name()
            .to_owned();
        assert!(StitchFeatures::new(&comp).item_by_name(&name).is_some());
        assert!(StitchFeatures::new(&comp).item_by_name("nope").is_none());
    }

    #[test]
    fn a_surface_a_remove_has_removed_is_refused() {
        // §3.5: a removed body is absent from the end of its Remove onward:
        // add and the gated setter refuse it (code 3); rolled back before the
        // Remove it is a stitch surface again.
        let mut comp = Component::new();
        let gone = BodyId::new(9);
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        let input = StitchFeatures::create_input(
            vec![BodyId::new(0), gone],
            tolerance(),
            FeatureOperations::default(),
        );
        let err = add_stitch(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        let ok = StitchFeatures::create_input(bodies(), tolerance(), FeatureOperations::default());
        let id = add_stitch(&mut comp, &ok).unwrap();
        comp.roll_to(id).unwrap();
        let err = StitchFeature::set_stitch_surfaces(&mut comp, id, Some(vec![gone])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        assert!(add_stitch(&mut comp, &input).is_ok());
    }
}
