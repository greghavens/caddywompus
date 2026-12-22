//! The offset (surface) feature family (M-Z §5.1): the `OffsetFeatures`
//! collection, the `OffsetFeatureInput` request builder and the `OffsetFeature`
//! readback surface, modelled on the settled §5.1 ground truth.
//!
//! Settled facts modelled here:
//! - §5.1 `OffsetFeatures.createInput(entities, distance, operation,
//!   isChainSelection = true)`: the entities are BRepFace objects (they need
//!   not be on the same body; chaining may pull more faces in — kernel
//!   properties this layer cannot read). The input's `operation` setter has
//!   **no value filter**: `createInput` succeeds with any value (§5.1, round
//!   3), so the input stores the raw integer.
//! - §5.1 `add`: fails with code 3 (the description names the operation
//!   argument as invalid) when the value is not 3 (`NewBodyFeatureOperation`)
//!   or 4 (`NewComponentFeatureOperation`). When the creation helper edits an
//!   existing feature (the §1.6 gated setters), NewComponent (4) is also
//!   rejected with code 3.
//! - §5.1 `distance`: a positive value moves along the face normal (semantics;
//!   the §24.7 general rule settles the setter: a `ValueInput` setter checks
//!   only null, no range or unit check).
//! - §5.1 `OffsetFeatureInput` defaults: `isChainSelection` **true** (from the
//!   `createInput` default), `offsetType` **SharpOffsetType**,
//!   `targetBaseFeature` null.
//! - §5.1 `OffsetFeature`: `setInputEntities(entities, isChainSelection = true)
//!   -> bool` (needs rollTo); `entities` RW (needs rollTo on the setter);
//!   `isChainSelection` read-only; `distance` a `ModelParameter` (ModelParameter
//!   edits are not gated, §21.1d); `operation` read-only; `offsetType` RW (needs
//!   rollTo). §21.1d gates exactly three members: the `entities` setter
//!   (`180496ba0`), the `offsetType` setter (`180497830`) and `setInputEntities`
//!   (`180497ef0`); the getters run no roll-back check (§21.1d: a member not
//!   listed runs none, whatever the header says).
//! - §1.6: the gated setters rebuild an input object from the feature and re-run
//!   the family's creation helper in edit mode, so they apply the same argument
//!   checks as `add` — including the operation rule, where NewComponent (4) is
//!   rejected. The rebuilt input carries the feature's stored operation, so a
//!   NewComponent feature fails its own gated setters (capture item,
//!   `UNCERTAIN.md`).
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in `UNCERTAIN.md`):
//! the default-name key (CF-131), the provisional role name (CF-132), the empty
//! entity list at `add` (CF-133) and the edit-mode operation rebuild (CF-134).

use cw_topology::FaceId;

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::extrude::FeatureOperations;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ModelParameter;

// ---------------------------------------------------------------------------
// The offset-type enum (§2)
// ---------------------------------------------------------------------------

/// The offset type (§2): sharp or rounded corners. The shared enum-range helper
/// fails every value outside 0..=1 with code 3 (§24.7 general rule).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum OffsetTypes {
    /// Sharp corners (the default, §5.1).
    #[default]
    SharpOffsetType = 0,
    /// Rounded corners.
    RoundedOffsetType = 1,
}

impl OffsetTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None` (the
    /// setters fail with code 3 outside the range, §24.7).
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::SharpOffsetType),
            1 => Some(Self::RoundedOffsetType),
            _ => None,
        }
    }

    /// The shared range check: every value in 0..=1 is in range (§24.7 general
    /// rule for enum setters).
    #[must_use]
    pub const fn in_range(value: i32) -> bool {
        matches!(value, 0 | 1)
    }
}

// ---------------------------------------------------------------------------
// The input object (§5.1)
// ---------------------------------------------------------------------------

/// The `OffsetFeatureInput` request object (§5.1): the entity list, chaining
/// flag, distance, operation, target base feature and offset type.
///
/// The `operation` field stores the **raw** API integer: the input setter has no
/// value filter and `createInput` succeeds with any value (§5.1), so values
/// outside the enum range are representable here. The plain `0` default of a
/// directly constructed input is unobservable through the API (`createInput` is
/// the only factory and always applies its argument).
#[derive(Clone, Debug)]
pub struct OffsetFeatureInput {
    entities: Vec<FaceId>,
    is_chain_selection: bool,
    distance: Option<ValueInput>,
    operation: i32,
    target_base_feature: Option<FeatureId>,
    offset_type: OffsetTypes,
}

impl Default for OffsetFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl OffsetFeatureInput {
    /// A fresh input: chaining on, Sharp offset, no distance, no target base
    /// feature (§5.1 defaults).
    #[must_use]
    pub fn new() -> Self {
        Self {
            entities: Vec::new(),
            is_chain_selection: true,
            distance: None,
            // Unobservable through the API: `createInput` always applies its
            // operation argument (§5.1).
            operation: 0,
            target_base_feature: None,
            offset_type: OffsetTypes::SharpOffsetType,
        }
    }

    /// `entities` (get, §5.1).
    #[must_use]
    pub fn entities(&self) -> &[FaceId] {
        &self.entities
    }

    /// `entities` (set, §5.1): a null list fails with code 3 (§24.7 general
    /// rule). No value filter: the faces need not be on the same body and
    /// chaining may pull more in (§5.1 kernel properties).
    pub fn set_entities(&mut self, entities: Option<Vec<FaceId>>) -> Result<(), FeatureError> {
        let Some(entities) = entities else {
            return Err(FeatureError::NullArgument("entities"));
        };
        self.entities = entities;
        Ok(())
    }

    /// `isChainSelection` (get, §5.1): default true.
    #[must_use]
    pub const fn is_chain_selection(&self) -> bool {
        self.is_chain_selection
    }

    /// `isChainSelection` (set, §5.1).
    pub const fn set_is_chain_selection(&mut self, chain: bool) {
        self.is_chain_selection = chain;
    }

    /// `distance` (get, §5.1).
    #[must_use]
    pub const fn distance(&self) -> Option<&ValueInput> {
        self.distance.as_ref()
    }

    /// `distance` (set, §5.1): a null value fails with code 3 (§24.7 general
    /// rule: the `ValueInput` setter checks only null — no range or unit check).
    pub fn set_distance(&mut self, distance: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.distance = Some(distance);
        Ok(())
    }

    /// `operation` (get, §5.1): the raw API integer (the setter has no value
    /// filter, §5.1).
    #[must_use]
    pub const fn operation(&self) -> i32 {
        self.operation
    }

    /// `operation` as the typed enum, when the stored value is in 0..=4.
    #[must_use]
    pub const fn operation_typed(&self) -> Option<FeatureOperations> {
        FeatureOperations::from_api_value(self.operation)
    }

    /// `operation` (set, §5.1) from the typed value: delegates to the raw
    /// setter.
    pub const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation.api_value();
    }

    /// `operation` (set, §5.1) from the raw API integer: **no value filter** —
    /// every value is stored (§5.1: `createInput` succeeds with any value;
    /// `add` is where the 3/4 rule runs).
    pub const fn set_operation_raw(&mut self, operation: i32) {
        self.operation = operation;
    }

    /// `targetBaseFeature` (get, §5.1): null by default.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §5.1): stores the reference; null is the
    /// default read-back.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }

    /// `offsetType` (get, §5.1): default SharpOffsetType.
    #[must_use]
    pub const fn offset_type(&self) -> OffsetTypes {
        self.offset_type
    }

    /// `offsetType` (set, §5.1) from the typed value: delegates to the raw
    /// setter, so the range check runs (§24.7 general rule).
    pub fn set_offset_type(&mut self, offset_type: OffsetTypes) -> Result<(), FeatureError> {
        self.set_offset_type_raw(offset_type.api_value())
    }

    /// `offsetType` (set, §5.1) from the raw API integer: the shared range
    /// check fails every value outside 0..=1 with code 3 (§24.7 general rule).
    ///
    /// # Errors
    /// Code 3 for an out-of-range value.
    pub fn set_offset_type_raw(&mut self, value: i32) -> Result<(), FeatureError> {
        if !OffsetTypes::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("offsetType"));
        }
        self.offset_type = match value {
            1 => OffsetTypes::RoundedOffsetType,
            _ => OffsetTypes::SharpOffsetType,
        };
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Stored offset state (Component side table, indexed by FeatureId)
// ---------------------------------------------------------------------------

/// The stored state of a parametric offset feature (§5.1). Direct features
/// have no state (§6.3 state pattern): their state readbacks return null.
#[derive(Clone, Debug)]
pub struct OffsetState {
    entities: Vec<FaceId>,
    is_chain_selection: bool,
    distance: Option<ValueInput>,
    operation: i32,
    offset_type: OffsetTypes,
    target_base_feature: Option<FeatureId>,
    /// The role parameters allocated at `add` (the §24.6 source order; §24.6 is
    /// silent on the offset family, so the role is provisional — CF-132).
    param_ids: Vec<crate::parameter::ParamId>,
}

impl OffsetState {
    fn new(input: &OffsetFeatureInput) -> Self {
        Self {
            entities: input.entities.clone(),
            is_chain_selection: input.is_chain_selection,
            distance: input.distance.clone(),
            operation: input.operation,
            offset_type: input.offset_type,
            target_base_feature: input.target_base_feature,
            param_ids: Vec::new(),
        }
    }

    /// The stored entity list.
    #[must_use]
    pub fn entities(&self) -> &[FaceId] {
        &self.entities
    }

    /// The stored chaining flag.
    #[must_use]
    pub const fn is_chain_selection(&self) -> bool {
        self.is_chain_selection
    }

    /// The stored distance.
    #[must_use]
    pub const fn distance(&self) -> Option<&ValueInput> {
        self.distance.as_ref()
    }

    /// The stored raw operation value.
    #[must_use]
    pub const fn operation(&self) -> i32 {
        self.operation
    }

    /// The stored offset type.
    #[must_use]
    pub const fn offset_type(&self) -> OffsetTypes {
        self.offset_type
    }

    /// The stored target base feature.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// The role parameter ids allocated at `add`.
    #[must_use]
    pub fn param_ids(&self) -> &[crate::parameter::ParamId] {
        &self.param_ids
    }

    /// Stores the role parameter ids (the `add` path fills them from the fresh
    /// feature record).
    pub fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// `setInputEntities` storage: the entity list and the chaining flag
    /// together (§5.1).
    pub fn set_input_entities(&mut self, entities: Vec<FaceId>, is_chain_selection: bool) {
        self.entities = entities;
        self.is_chain_selection = is_chain_selection;
    }

    /// `entities` property storage (§5.1): the entity list alone.
    pub fn set_entities(&mut self, entities: Vec<FaceId>) {
        self.entities = entities;
    }

    /// `distance` storage (the input-level edit path).
    pub fn set_distance(&mut self, distance: Option<ValueInput>) {
        self.distance = distance;
    }

    /// `offsetType` storage (§5.1).
    pub fn set_offset_type(&mut self, offset_type: OffsetTypes) {
        self.offset_type = offset_type;
    }
}

// ---------------------------------------------------------------------------
// The collection (§5.1)
// ---------------------------------------------------------------------------

/// The `OffsetFeatures` collection view (§5.1): `createInput`, `add`, `item`,
/// `count`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct OffsetFeatures<'a> {
    comp: &'a Component,
}

impl<'a> OffsetFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Offset features in creation order (§5.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Offset)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§5.1): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<OffsetFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(OffsetFeature::new(self.comp, id))
    }

    /// `count` (§5.1): the live Offset features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§5.1): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<OffsetFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(OffsetFeature::new(self.comp, id))
    }

    /// §5.1 `createInput(entities, distance, operation, isChainSelection =
    /// true)`: the four arguments fill the input. The operation is stored as
    /// the typed value (the raw path [`OffsetFeatures::create_input_raw`]
    /// accepts any integer).
    #[must_use]
    pub fn create_input(
        entities: Vec<FaceId>,
        distance: ValueInput,
        operation: FeatureOperations,
        is_chain_selection: bool,
    ) -> OffsetFeatureInput {
        let mut input = OffsetFeatureInput::new();
        input.entities = entities;
        input.distance = Some(distance);
        input.operation = operation.api_value();
        input.is_chain_selection = is_chain_selection;
        input
    }

    /// §5.1 `createInput` from the raw API: a null entity list fails with code 3
    /// first, then a null distance (code 3 each; §24.7 general rule — the null
    /// order follows the extend §13.1 precedent, the settled §24.7 row of the
    /// offset family is not listed). The **operation has no value filter**: any
    /// integer is stored (§5.1, round 3 — `createInput` succeeds with any value
    /// and `add` is where the 3/4 rule runs).
    ///
    /// # Errors
    /// Code 3 for a null entity list or a null distance.
    pub fn create_input_raw(
        entities: Option<Vec<FaceId>>,
        distance: Option<ValueInput>,
        operation: i32,
        is_chain_selection: bool,
    ) -> Result<OffsetFeatureInput, FeatureError> {
        // The null checks run in order: entities, then distance.
        let Some(entities) = entities else {
            return Err(FeatureError::NullArgument("entities"));
        };
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        let mut input = OffsetFeatures::create_input(
            entities,
            distance,
            FeatureOperations::default(),
            is_chain_selection,
        );
        input.operation = operation;
        Ok(input)
    }

    /// §5.1 `add(input)`: creates the offset. See [`add_offset`].
    pub fn add(
        comp: &mut Component,
        input: &mut OffsetFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_offset(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§5.1)
// ---------------------------------------------------------------------------

/// §5.1 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// Code 3 when the operation is not `NewBodyFeatureOperation` (3) or
/// `NewComponentFeatureOperation` (4) (§5.1: the description names the
/// operation argument as invalid).
pub fn add_offset(
    comp: &mut Component,
    input: &OffsetFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_offset(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The provisional role of the offset distance parameter. §24.6 does not list
/// the offset family; the model allocates the single distance `ModelParameter`
/// (§5.1: `distance` is a ModelParameter) with this provisional role (capture
/// item, `UNCERTAIN.md`).
const OFFSET_ROLES: &[&str] = &["OffsetDistance"];

/// The creation checks and the feature creation (§5.1): the operation must be
/// NewBody (3) or NewComponent (4), the feature is created with the provisional
/// role, and the state is stored on parametric designs only.
fn create_offset(
    comp: &mut Component,
    input: &OffsetFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The §5.1 operation rule: only NewBody (3) and NewComponent (4) are valid.
    // The description names the operation argument as invalid.
    if input.operation != FeatureOperations::NewBodyFeatureOperation.api_value()
        && input.operation != FeatureOperations::NewComponentFeatureOperation.api_value()
    {
        return Err(FeatureError::InvalidArgument("operation"));
    }

    // The request executes: the provisional role parameter is allocated in the
    // fixed source order. A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Offset, OFFSET_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Offset, OFFSET_ROLES)
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its state readbacks
    // return null. The distance role parameter exists on both design kinds (the
    // shared add body allocates it).
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh offset feature is not live",
                ));
            }
        };
        let mut state = OffsetState::new(input);
        state.set_param_ids(param_ids);
        comp.set_offset_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§5.1)
// ---------------------------------------------------------------------------

/// The `OffsetFeature` readback surface (§5.1).
#[derive(Clone, Copy, Debug)]
pub struct OffsetFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> OffsetFeature<'a> {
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

    fn state(&self) -> Option<&'a OffsetState> {
        self.comp.offset_state(self.feature)
    }

    /// The feature parameter with `role`, when the feature carries it. The
    /// offset parameters resolve on **both design kinds** (§5.1 + the shared add
    /// body allocates them; ModelParameter edits are not gated, §21.1d).
    fn param_by_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.feature)?;
        let pid = feature
            .parameters()
            .iter()
            .copied()
            .find(|pid| self.comp.param(*pid).is_some_and(|p| p.role() == role))?;
        self.comp.param(pid)
    }

    /// The edit-mode operation check (§1.6 + §5.1): the gated setters re-run
    /// the creation helper in edit mode, where NewComponent (4) is additionally
    /// rejected with code 3. The rebuilt input carries the feature's stored
    /// operation, so a NewComponent feature fails its own gated setters (capture
    /// item, `UNCERTAIN.md`).
    fn edit_mode_operation_ok(state: &OffsetState) -> Result<(), FeatureError> {
        if state.operation() == FeatureOperations::NewComponentFeatureOperation.api_value() {
            return Err(FeatureError::InvalidArgument("operation"));
        }
        Ok(())
    }

    /// `entities` (get, §5.1): the offset faces; null for a direct feature
    /// (§6.3). The getter runs no roll-back check (§21.1d lists only the
    /// setter, the `offsetType` setter and `setInputEntities`).
    #[must_use]
    pub fn entities(&self) -> Option<&'a [FaceId]> {
        self.state().map(OffsetState::entities)
    }

    /// `isChainSelection` (get, §5.1): read-only; null for a direct feature
    /// (§6.3).
    #[must_use]
    pub fn is_chain_selection(&self) -> Option<bool> {
        self.state().map(OffsetState::is_chain_selection)
    }

    /// `distance` (§5.1): the feature's distance `ModelParameter` (the
    /// provisional `OffsetDistance` role — CF-132). Editing through it needs no
    /// roll-back (§21.1d: ModelParameter edits are not gated). Resolves on
    /// **both design kinds** (the shared add body allocates the role).
    #[must_use]
    pub fn distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("OffsetDistance")
    }

    /// `operation` (get, §5.1): read-only; the raw stored integer, null for a
    /// direct feature (§6.3).
    #[must_use]
    pub fn operation(&self) -> Option<i32> {
        self.state().map(OffsetState::operation)
    }

    /// `offsetType` (get, §5.1): null for a direct feature (§6.3).
    #[must_use]
    pub fn offset_type(&self) -> Option<OffsetTypes> {
        self.state().map(OffsetState::offset_type)
    }

    // -----------------------------------------------------------------------
    // The gated setters (§5.1): associated functions over the component, the
    // house pattern for feature-side setters (chamfer §8.4 precedent). §21.1d
    // gates exactly these three members.
    // -----------------------------------------------------------------------

    /// `setInputEntities(entities, isChainSelection = true)` (set [RB], §5.1):
    /// the roll-back gate first (code 3 when not editable), then the same
    /// argument checks as `createInput` — including the edit-mode operation
    /// rule (§1.6: the helper re-runs in edit mode). A null entity list fails
    /// with code 3 (§24.7) and the argument check runs before the gate (§1.6
    /// precedent). The success return of the `-> bool` member is settled by
    /// §5.1's signature; the model returns true.
    ///
    /// # Errors
    /// Code 3 for a null entity list (§24.7), then for a feature that cannot be
    /// edited (§1.6), then for the edit-mode operation rule (§5.1).
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        entities: Option<Vec<FaceId>>,
        is_chain_selection: bool,
    ) -> Result<bool, FeatureError> {
        let Some(entities) = entities else {
            return Err(FeatureError::NullArgument("entities"));
        };
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.offset_state_mut(feature) {
            Self::edit_mode_operation_ok(s)?;
            s.set_input_entities(entities, is_chain_selection);
        }
        Ok(true)
    }

    /// `entities` (set [RB], §5.1): the roll-back gate first (code 3 when not
    /// editable), then the same checks as [`OffsetFeature::set_input_entities`]
    /// (§1.6 edit-mode re-run). The chaining flag keeps its current value.
    ///
    /// # Errors
    /// Code 3 for a null entity list (§24.7), then for a feature that cannot be
    /// edited (§1.6), then for the edit-mode operation rule (§5.1).
    pub fn set_entities(
        comp: &mut Component,
        feature: FeatureId,
        entities: Option<Vec<FaceId>>,
    ) -> Result<(), FeatureError> {
        let Some(entities) = entities else {
            return Err(FeatureError::NullArgument("entities"));
        };
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.offset_state_mut(feature) {
            Self::edit_mode_operation_ok(s)?;
            s.set_entities(entities);
        }
        Ok(())
    }

    /// `offsetType` (set [RB], §5.1) from the typed value: delegates to the raw
    /// setter, so the range check runs (§24.7 general rule).
    pub fn set_offset_type(
        comp: &mut Component,
        feature: FeatureId,
        offset_type: OffsetTypes,
    ) -> Result<(), FeatureError> {
        Self::set_offset_type_raw(comp, feature, offset_type.api_value())
    }

    /// `offsetType` (set [RB], §5.1) from the raw API integer: the shared range
    /// check fails every value outside 0..=1 with code 3 (§24.7 general rule).
    /// The value check runs before the roll-back gate (§1.6 precedent), then the
    /// edit-mode operation rule (§5.1).
    ///
    /// # Errors
    /// Code 3 for an out-of-range value (§24.7), then for a feature that cannot
    /// be edited (§1.6), then for the edit-mode operation rule (§5.1).
    pub fn set_offset_type_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        if !OffsetTypes::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("offsetType"));
        }
        comp.rollback_state(feature).check()?;
        let offset_type = match value {
            1 => OffsetTypes::RoundedOffsetType,
            _ => OffsetTypes::SharpOffsetType,
        };
        if let Some(s) = comp.offset_state_mut(feature) {
            Self::edit_mode_operation_ok(s)?;
            s.set_offset_type(offset_type);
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
    use crate::{Component, add_offset};

    fn faces() -> Vec<FaceId> {
        vec![FaceId::new(0), FaceId::new(1)]
    }

    fn distance() -> ValueInput {
        ValueInput::Real(0.25)
    }

    #[test]
    fn create_input_defaults() {
        // §5.1 defaults: chaining on, Sharp type, no distance, null target.
        let input = OffsetFeatureInput::new();
        assert!(input.is_chain_selection());
        assert_eq!(input.offset_type(), OffsetTypes::SharpOffsetType);
        assert!(input.distance().is_none());
        assert!(input.target_base_feature().is_none());
        assert!(input.entities().is_empty());

        // The typed createInput fills the four arguments.
        let input = OffsetFeatures::create_input(
            faces(),
            distance(),
            FeatureOperations::NewBodyFeatureOperation,
            false,
        );
        assert_eq!(input.entities(), &[FaceId::new(0), FaceId::new(1)]);
        assert!(!input.is_chain_selection());
        assert_eq!(input.operation(), 3);
        assert_eq!(
            input.operation_typed(),
            Some(FeatureOperations::NewBodyFeatureOperation)
        );
    }

    #[test]
    fn create_input_null_order() {
        // §24.7 general rule: null entities first, then null distance (code 3
        // each; the order follows the extend §13.1 precedent).
        let err = OffsetFeatures::create_input_raw(None, Some(distance()), 3, true).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("entities")));
        let err = OffsetFeatures::create_input_raw(Some(faces()), None, 3, true).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("distance")));
    }

    #[test]
    fn create_input_raw_accepts_any_operation() {
        // §5.1 round 3: the input setter has no value filter — createInput
        // succeeds with any value.
        for value in [0, 2, 5, -1, i32::MAX] {
            let input =
                OffsetFeatures::create_input_raw(Some(faces()), Some(distance()), value, true)
                    .unwrap();
            assert_eq!(input.operation(), value);
        }
    }

    #[test]
    fn input_setters() {
        let mut input = OffsetFeatureInput::new();
        // Null distance fails with code 3 (§24.7: ValueInput setters check only
        // null).
        let err = input.set_distance(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        input.set_distance(Some(ValueInput::Real(1.0))).unwrap();
        assert!(input.distance().is_some());

        // The raw operation setter stores every value; the typed setter and the
        // raw enum setter round-trip.
        input.set_operation_raw(7);
        assert_eq!(input.operation(), 7);
        assert!(input.operation_typed().is_none());
        input.set_operation(FeatureOperations::NewComponentFeatureOperation);
        assert_eq!(
            input.operation_typed(),
            Some(FeatureOperations::NewComponentFeatureOperation)
        );

        // The offsetType raw setter range-checks (§24.7 general rule).
        let err = input.set_offset_type_raw(2).unwrap_err();
        assert!(matches!(err, FeatureError::EnumOutOfRange("offsetType")));
        input
            .set_offset_type(OffsetTypes::RoundedOffsetType)
            .unwrap();
        assert_eq!(input.offset_type(), OffsetTypes::RoundedOffsetType);

        // The target base feature stores and clears.
        let base = FeatureId(crate::component::ComponentId::NULL, 9);
        assert!(input.set_target_base_feature(Some(base)));
        assert_eq!(input.target_base_feature(), Some(base));
        input.set_target_base_feature(None);
        assert!(input.target_base_feature().is_none());
    }

    #[test]
    fn add_rejects_operation_outside_3_4() {
        // §5.1: add fails with code 3 (the description names the operation
        // argument as invalid) when the value is not 3 or 4.
        for value in [0, 1, 2, 5, -1] {
            let mut comp = Component::new();
            let input =
                OffsetFeatures::create_input_raw(Some(faces()), Some(distance()), value, true)
                    .unwrap();
            let err = add_offset(&mut comp, &input).unwrap_err();
            assert!(matches!(err, FeatureError::InvalidArgument("operation")));
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }
    }

    #[test]
    fn add_new_body_and_new_component_parametric() {
        // §5.1: both NewBody (3) and NewComponent (4) succeed; the state is
        // stored and the readbacks report it.
        for operation in [
            FeatureOperations::NewBodyFeatureOperation,
            FeatureOperations::NewComponentFeatureOperation,
        ] {
            let mut comp = Component::new();
            let input = OffsetFeatures::create_input(faces(), distance(), operation, true);
            let id = add_offset(&mut comp, &input).unwrap();
            let feature = OffsetFeatures::new(&comp).item(0).unwrap();
            assert_eq!(feature.id(), id);
            assert_eq!(feature.entities(), Some(&faces()[..]));
            assert_eq!(feature.is_chain_selection(), Some(true));
            assert_eq!(feature.operation(), Some(operation.api_value()));
            assert_eq!(feature.offset_type(), Some(OffsetTypes::SharpOffsetType));
        }
        assert_eq!(OffsetFeatures::new(&Component::new()).count(), 0);
    }

    #[test]
    fn add_direct_design_state_null_but_parameter_live() {
        // §6.3 state pattern: a direct feature has no state (the readbacks are
        // null), but the shared add body allocates the distance role parameter
        // on both design kinds.
        let mut comp = Component::new_direct();
        let input = OffsetFeatures::create_input(
            faces(),
            distance(),
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        let id = add_offset(&mut comp, &input).unwrap();
        let feature = OffsetFeature::new(&comp, id);
        assert!(feature.entities().is_none());
        assert!(feature.is_chain_selection().is_none());
        assert!(feature.operation().is_none());
        assert!(feature.offset_type().is_none());
        // The distance ModelParameter resolves on both design kinds.
        assert!(feature.distance().is_some());
        // The state readbacks stay null and the gated setters fail (no timeline
        // object, §1.6).
        let err = OffsetFeature::set_entities(&mut comp, id, Some(faces())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn distance_parameter_role_provisional() {
        // CF-132: §24.6 is silent on the offset family; the model allocates the
        // single distance ModelParameter with the provisional role
        // "OffsetDistance".
        let mut comp = Component::new();
        let input = OffsetFeatures::create_input(
            faces(),
            distance(),
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        let id = add_offset(&mut comp, &input).unwrap();
        let feature = OffsetFeature::new(&comp, id);
        let param = feature.distance().expect("the distance parameter");
        assert_eq!(param.role(), "OffsetDistance");
        // role_units falls back to "cm" for unknown roles (parameter.rs): the
        // distance is a length.
        assert_eq!(param.units(), "cm");
    }

    #[test]
    fn gated_setters_need_rollback() {
        // §1.6/§21.1d: the marker is at the end — the feature is not rolled
        // back, so the three gated members fail with code 3.
        let mut comp = Component::new();
        let input = OffsetFeatures::create_input(
            faces(),
            distance(),
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        let id = add_offset(&mut comp, &input).unwrap();
        let err =
            OffsetFeature::set_input_entities(&mut comp, id, Some(faces()), true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = OffsetFeature::set_entities(&mut comp, id, Some(faces())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = OffsetFeature::set_offset_type(&mut comp, id, OffsetTypes::RoundedOffsetType)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Roll the marker to the feature: the setters store.
        comp.roll_to(id).unwrap();
        assert!(OffsetFeature::set_input_entities(&mut comp, id, Some(faces()), false).unwrap());
        OffsetFeature::set_entities(&mut comp, id, Some(vec![FaceId::new(5)])).unwrap();
        OffsetFeature::set_offset_type(&mut comp, id, OffsetTypes::RoundedOffsetType).unwrap();
        let feature = OffsetFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.is_chain_selection(), Some(false));
        assert_eq!(feature.entities(), Some(&[FaceId::new(5)][..]));
        assert_eq!(feature.offset_type(), Some(OffsetTypes::RoundedOffsetType));
    }

    #[test]
    fn set_input_entities_null_runs_before_gate() {
        // §1.6 precedent: the argument check runs before the gate — a null
        // entity list fails with code 3 even when the feature is not rolled
        // back.
        let mut comp = Component::new();
        let input = OffsetFeatures::create_input(
            faces(),
            distance(),
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        let id = add_offset(&mut comp, &input).unwrap();
        let err = OffsetFeature::set_input_entities(&mut comp, id, None, true).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("entities")));
        let err = OffsetFeature::set_entities(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("entities")));
    }

    #[test]
    fn offset_type_raw_range_then_gate_then_stores() {
        // The value check runs before the gate (§1.6 precedent): an
        // out-of-range value fails first, an in-range value with the marker at
        // the end fails the gate, and after the roll the setter stores.
        let mut comp = Component::new();
        let input = OffsetFeatures::create_input(
            faces(),
            distance(),
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        let id = add_offset(&mut comp, &input).unwrap();
        let err = OffsetFeature::set_offset_type_raw(&mut comp, id, 2).unwrap_err();
        assert!(matches!(err, FeatureError::EnumOutOfRange("offsetType")));
        let err = OffsetFeature::set_offset_type_raw(&mut comp, id, 1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        OffsetFeature::set_offset_type_raw(&mut comp, id, 1).unwrap();
        let feature = OffsetFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.offset_type(), Some(OffsetTypes::RoundedOffsetType));
    }

    #[test]
    fn edit_mode_rejects_new_component_feature() {
        // §5.1 + §1.6: the gated setters re-run the creation helper in edit
        // mode, where NewComponent (4) is rejected. The rebuilt input carries
        // the stored operation, so a NewComponent feature fails its own gated
        // setters even after the roll (CF-134); a NewBody feature passes.
        let mut comp = Component::new();
        let input = OffsetFeatures::create_input(
            faces(),
            distance(),
            FeatureOperations::NewComponentFeatureOperation,
            true,
        );
        let id = add_offset(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        let err = OffsetFeature::set_offset_type(&mut comp, id, OffsetTypes::RoundedOffsetType)
            .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("operation")));
        let err =
            OffsetFeature::set_input_entities(&mut comp, id, Some(faces()), true).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("operation")));

        // The NewBody feature's setters pass after the roll.
        let input = OffsetFeatures::create_input(
            faces(),
            distance(),
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        let id2 = add_offset(&mut comp, &input).unwrap();
        comp.roll_to(id2).unwrap();
        OffsetFeature::set_offset_type(&mut comp, id2, OffsetTypes::RoundedOffsetType).unwrap();
    }

    #[test]
    fn entities_property_setter_keeps_chain_flag() {
        // §5.1: the `entities` property setter stores the entity list alone;
        // the chaining flag keeps its current value (only setInputEntities
        // touches it).
        let mut comp = Component::new();
        let input = OffsetFeatures::create_input(
            faces(),
            distance(),
            FeatureOperations::NewBodyFeatureOperation,
            false,
        );
        let id = add_offset(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        OffsetFeature::set_entities(&mut comp, id, Some(vec![FaceId::new(7)])).unwrap();
        let feature = OffsetFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.entities(), Some(&[FaceId::new(7)][..]));
        assert_eq!(feature.is_chain_selection(), Some(false));
    }

    #[test]
    fn item_by_name_and_default_name() {
        // The provisional display name (§23.3 has no Offset key — CF-131): the
        // per-class running number appends to "Offset".
        let mut comp = Component::new();
        let input = OffsetFeatures::create_input(
            faces(),
            distance(),
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        add_offset(&mut comp, &input).unwrap();
        let input2 = OffsetFeatures::create_input(
            faces(),
            distance(),
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        add_offset(&mut comp, &input2).unwrap();
        let collection = OffsetFeatures::new(&comp);
        assert_eq!(collection.count(), 2);
        let first = collection.item(0).unwrap();
        assert_eq!(first.feature().unwrap().name(), "Offset1");
        assert!(collection.item_by_name("Offset1").is_some());
        assert!(collection.item_by_name("Offset2").is_some());
        assert!(collection.item_by_name("Nope").is_none());
        assert!(collection.item(2).is_err());
    }
}
