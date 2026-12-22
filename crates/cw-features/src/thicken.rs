//! The thicken (surface utility) feature family (M-Z §11.3): the
//! `ThickenFeatures` collection, the `ThickenFeatureInput` request builder,
//! the `ThickenTypes` enum and the `ThickenFeature` readback surface, modelled
//! on the settled §11.3 ground truth.
//!
//! Settled facts modelled here:
//! - §11.3 `ThickenFeatures.createInput(inputFaces, thickness, isSymmetric,
//!   operation, isChainSelection = true)`: the faces are faces and/or patch
//!   (surface) bodies; they may come from different components or bodies and
//!   need not touch (kernel properties this layer cannot read).
//! - §11.3 sign convention: one-sided positive thickness follows the evaluated
//!   face normal; negative goes opposite; symmetric thickness gave twice the
//!   magnitude on each side of a square sheet (§22.1 fixtures). The §22.1
//!   disk fixture also observed that a symmetric thickening stored thickness
//!   0.5 for an input of 0.25 — the persisted `rThickness` carries the total
//!   span, while the model stores the input value verbatim (CF-155).
//! - §11.3 documents **no value filter** for `operation` (unlike the §5.1
//!   offset rule, where `add` rejects values outside {3, 4}): the model stores
//!   the raw integer everywhere. The bare-input constructor default is
//!   unobservable through `createInput` (which always applies its argument);
//!   the model stores 0 (CF-152).
//! - §11.3 `add`: the description names **no** check for the thicken family
//!   beyond the line-138 target-base-feature check, which the model does
//!   not run at `add` (the mirror/offset/patch precedent; CF-20 covers the
//!   edit-state question). §11.3 states no empty-list rule (CF-153).
//! - §11.3 `ThickenFeature`: `inputFaces` RW (setter needs rollTo);
//!   `thickness` a read-only `ModelParameter` (§21.1 property table;
//!   ModelParameter edits are not gated, §21.1d); `isSymmetric` RW;
//!   `operation` RW; `isChainSelection` read-only; `thickenType` RW;
//!   `setInputEntities(inputFaces, isChainSelection = true) -> bool`. §21.1d
//!   gates exactly five members: the `inputFaces` setter, the
//!   `isSymmetric` setter, the `operation` setter,
//!   `setInputEntities` and the `thickenType` setter;
//!   the getters run no roll-back check (§21.1d preamble).
//! - §11.3 has **no edit-mode operation rule** (unlike the §5.1 offset rule
//!   modelled as CF-134): the creation helper of this family runs only the
//!   line-138 target-base check, so the gated setters carry no edit-mode
//!   operation check.
//! - §21.2: the persisted thicken feature fields include `rThickness` (the
//!   best evidence for the thickness ModelParameter role — CF-151),
//!   `isSymmetric`, `booleanOperation`, `facesRefs` and `isTangentPropagation`;
//!   the API layer sets the distance-field flag for type 1 (rounded) and the
//!   getter reads this flag as the type.
//! - ThickenTypes: `SharpThickenType`=0 (default), `RoundedThickenType`=1;
//!   the enum setters range-check 0..=1 (§24.7 general rule).
//! - Divergences (settled precedents applied): the §21.1c member listing for
//!   `ThickenFeatureInput` names no `targetBaseFeature` member, but §11.3
//!   and the §21.1 property table list the property RW — the model stores
//!   the field (CF-154). Line 138's target-base-feature check is not
//!   modelled at `add` (store-only precedent).
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in
//! `UNCERTAIN.md`): the default-name key (CF-150), the provisional thickness
//! role (CF-151), the operation filter (CF-152), the empty face list at `add`
//! (CF-153), the input member-listing targetBaseFeature gap (CF-154) and the
//! symmetric-thickness persisted doubling (CF-155).

use cw_topology::FaceId;

use crate::assembly::OccurrenceId;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::extrude::FeatureOperations;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ModelParameter;

// ---------------------------------------------------------------------------
// The ThickenTypes enum (§11.3)
// ---------------------------------------------------------------------------

/// The `ThickenTypes` enum (§11.3): the corner style of a thicken feature.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ThickenTypes {
    /// Sharp corners (the default, §11.3).
    #[default]
    SharpThickenType = 0,
    /// Rounded corners (the distance-field thicken, §21.2 `bDistanceFieldThicken`).
    RoundedThickenType = 1,
}

impl ThickenTypes {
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
            0 => Some(Self::SharpThickenType),
            1 => Some(Self::RoundedThickenType),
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
// The input object (§11.3)
// ---------------------------------------------------------------------------

/// The `ThickenFeatureInput` request object (§11.3).
///
/// The `operation` field stores the **raw** API integer: §11.3 documents no
/// value filter for the thicken family (CF-152). The `targetBaseFeature` and
/// `creationOccurrence` fields are input-only: the §21.1 property table lists
/// them on the input and not on the feature.
#[derive(Clone, Debug)]
pub struct ThickenFeatureInput {
    input_faces: Vec<FaceId>,
    thickness: Option<ValueInput>,
    is_symmetric: bool,
    operation: i32,
    is_chain_selection: bool,
    target_base_feature: Option<FeatureId>,
    creation_occurrence: Option<OccurrenceId>,
    thicken_type: ThickenTypes,
}

impl Default for ThickenFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl ThickenFeatureInput {
    /// A fresh input: chaining on, Sharp thicken, no thickness, not symmetric,
    /// no target base feature, no creation occurrence (§11.3 defaults; the
    /// constructor values are confirmed).
    #[must_use]
    pub fn new() -> Self {
        Self {
            input_faces: Vec::new(),
            thickness: None,
            is_symmetric: false,
            // Unobservable through the API: `createInput` always applies its
            // operation argument (§11.3); the default is unsettled (CF-152).
            operation: 0,
            is_chain_selection: true,
            target_base_feature: None,
            creation_occurrence: None,
            thicken_type: ThickenTypes::SharpThickenType,
        }
    }

    /// `inputFaces` (get, §11.3).
    #[must_use]
    pub fn input_faces(&self) -> &[FaceId] {
        &self.input_faces
    }

    /// `inputFaces` (set, §11.3): a null list fails with code 3 (§24.7 general
    /// rule). No value filter: the faces may come from different components or
    /// bodies and need not touch (§11.3 kernel properties).
    pub fn set_input_faces(&mut self, faces: Option<Vec<FaceId>>) -> Result<(), FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        self.input_faces = faces;
        Ok(())
    }

    /// `thickness` (get, §11.3): null until a successful set or `createInput`.
    #[must_use]
    pub const fn thickness(&self) -> Option<&ValueInput> {
        self.thickness.as_ref()
    }

    /// `thickness` (set, §11.3): a null ValueInput fails with code 3; no range
    /// or unit check happens at set time (§24.7 general rule). The value is a
    /// length; one-sided positive follows the evaluated face normal and
    /// negative goes opposite (§11.3 — signs are kernel semantics).
    pub fn set_thickness(&mut self, thickness: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(thickness) = thickness else {
            return Err(FeatureError::NullArgument("thickness"));
        };
        self.thickness = Some(thickness);
        Ok(())
    }

    /// `isSymmetric` (get, §11.3): false by default; `createInput` applies its
    /// argument.
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// `isSymmetric` (set, §11.3).
    pub const fn set_is_symmetric(&mut self, symmetric: bool) {
        self.is_symmetric = symmetric;
    }

    /// `operation` (get, §11.3): the raw stored integer.
    #[must_use]
    pub const fn operation(&self) -> i32 {
        self.operation
    }

    /// `operation` (get, §11.3) as the typed value: `None` outside the
    /// documented range 0..=4 (`from_api_value`).
    #[must_use]
    pub const fn operation_typed(&self) -> Option<FeatureOperations> {
        FeatureOperations::from_api_value(self.operation)
    }

    /// `operation` (set, §11.3) from the typed value: delegates to the raw
    /// setter.
    pub const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation.api_value();
    }

    /// `operation` (set, §11.3) from the raw API integer: §11.3 documents no
    /// value filter for the thicken family (CF-152), so every value is stored.
    pub const fn set_operation_raw(&mut self, operation: i32) {
        self.operation = operation;
    }

    /// `isChainSelection` (get, §11.3): default true.
    #[must_use]
    pub const fn is_chain_selection(&self) -> bool {
        self.is_chain_selection
    }

    /// `isChainSelection` (set, §11.3).
    pub const fn set_is_chain_selection(&mut self, chain: bool) {
        self.is_chain_selection = chain;
    }

    /// `targetBaseFeature` (get, §11.3): null by default; input-only (the
    /// feature does not expose it).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §11.3): stores the reference; null is the
    /// default read-back.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }

    /// `creationOccurrence` (get, §11.3): null by default; input-only.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence` (set, §11.3): stores the reference; null is the
    /// default read-back.
    pub const fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) -> bool {
        self.creation_occurrence = occurrence;
        true
    }

    /// `thickenType` (get, §11.3): default SharpThickenType.
    #[must_use]
    pub const fn thicken_type(&self) -> ThickenTypes {
        self.thicken_type
    }

    /// `thickenType` (set, §11.3) from the typed value: delegates to the raw
    /// setter, so the range check runs (§24.7 general rule).
    pub fn set_thicken_type(&mut self, thicken_type: ThickenTypes) -> Result<(), FeatureError> {
        self.set_thicken_type_raw(thicken_type.api_value())
    }

    /// `thickenType` (set, §11.3) from the raw API integer: the shared range
    /// check fails every value outside 0..=1 with code 3 (§24.7 general rule).
    ///
    /// # Errors
    /// Code 3 for an out-of-range value.
    pub fn set_thicken_type_raw(&mut self, value: i32) -> Result<(), FeatureError> {
        if !ThickenTypes::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("thickenType"));
        }
        self.thicken_type = match value {
            1 => ThickenTypes::RoundedThickenType,
            _ => ThickenTypes::SharpThickenType,
        };
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// The feature state (§6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric thicken feature (M-Z §11.3). Direct
/// features carry no state (§6.3): their state readbacks return null.
#[derive(Clone, Debug)]
pub struct ThickenState {
    input_faces: Vec<FaceId>,
    thickness: Option<ValueInput>,
    is_symmetric: bool,
    operation: i32,
    is_chain_selection: bool,
    thicken_type: ThickenTypes,
    /// The thickness role parameter(s) allocated at `add`.
    param_ids: Vec<crate::parameter::ParamId>,
}

impl ThickenState {
    fn new(input: &ThickenFeatureInput) -> Self {
        Self {
            input_faces: input.input_faces.clone(),
            thickness: input.thickness.clone(),
            is_symmetric: input.is_symmetric,
            operation: input.operation,
            is_chain_selection: input.is_chain_selection,
            thicken_type: input.thicken_type,
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The input faces (§11.3).
    #[must_use]
    pub fn input_faces(&self) -> &[FaceId] {
        &self.input_faces
    }

    /// The thickness value the input carried at creation (§11.3).
    #[must_use]
    pub const fn thickness(&self) -> Option<&ValueInput> {
        self.thickness.as_ref()
    }

    /// The symmetric flag (§11.3).
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// The raw stored operation (§11.3).
    #[must_use]
    pub const fn operation(&self) -> i32 {
        self.operation
    }

    /// The chaining flag (§11.3).
    #[must_use]
    pub const fn is_chain_selection(&self) -> bool {
        self.is_chain_selection
    }

    /// The thicken type (§11.3).
    #[must_use]
    pub const fn thicken_type(&self) -> ThickenTypes {
        self.thicken_type
    }

    /// The `setInputEntities` storage (§11.3): the face list plus the chaining
    /// flag the call carried.
    pub fn set_input_entities(&mut self, faces: Vec<FaceId>, is_chain_selection: bool) {
        self.input_faces = faces;
        self.is_chain_selection = is_chain_selection;
    }

    /// The `inputFaces` property storage (§11.3): the face list alone.
    pub fn set_input_faces(&mut self, faces: Vec<FaceId>) {
        self.input_faces = faces;
    }

    /// The thickness storage (the input-level edit path).
    pub fn set_thickness(&mut self, thickness: Option<ValueInput>) {
        self.thickness = thickness;
    }

    /// The `isSymmetric` storage (the gated setter path).
    pub const fn set_is_symmetric(&mut self, symmetric: bool) {
        self.is_symmetric = symmetric;
    }

    /// The raw stored operation (the gated setter path).
    pub const fn set_operation(&mut self, operation: i32) {
        self.operation = operation;
    }

    /// The `thickenType` storage (the gated setter path).
    pub const fn set_thicken_type(&mut self, thicken_type: ThickenTypes) {
        self.thicken_type = thicken_type;
    }
}

// ---------------------------------------------------------------------------
// The collection (§11.3)
// ---------------------------------------------------------------------------

/// The `ThickenFeatures` collection view (§11.3): `item`, `count`,
/// `createInput`, `add`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct ThickenFeatures<'a> {
    comp: &'a Component,
}

impl<'a> ThickenFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Thicken features in creation order (§11.3).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Thicken)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§11.3): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<ThickenFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(ThickenFeature::new(self.comp, id))
    }

    /// `count` (§11.3): the live Thicken features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§11.3): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<ThickenFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(ThickenFeature::new(self.comp, id))
    }

    /// §11.3 `createInput(inputFaces, thickness, isSymmetric, operation,
    /// isChainSelection = true)`: the five arguments fill the input.
    #[must_use]
    pub fn create_input(
        input_faces: Vec<FaceId>,
        thickness: ValueInput,
        is_symmetric: bool,
        operation: FeatureOperations,
        is_chain_selection: bool,
    ) -> ThickenFeatureInput {
        let mut input = ThickenFeatureInput::new();
        input.input_faces = input_faces;
        input.thickness = Some(thickness);
        input.is_symmetric = is_symmetric;
        input.operation = operation.api_value();
        input.is_chain_selection = is_chain_selection;
        input
    }

    /// §11.3 `createInput` from the raw API: a null face list fails with code 3
    /// first, then a null thickness (code 3 each). The **operation has no value
    /// filter**: §11.3 documents none for the thicken family (CF-152), so any
    /// integer is stored.
    ///
    /// # Errors
    /// Code 3 for a null face list or a null thickness.
    pub fn create_input_raw(
        input_faces: Option<Vec<FaceId>>,
        thickness: Option<ValueInput>,
        is_symmetric: bool,
        operation: i32,
        is_chain_selection: bool,
    ) -> Result<ThickenFeatureInput, FeatureError> {
        // The null checks run in order: faces, then thickness.
        let Some(input_faces) = input_faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        let Some(thickness) = thickness else {
            return Err(FeatureError::NullArgument("thickness"));
        };
        let mut input = ThickenFeatures::create_input(
            input_faces,
            thickness,
            is_symmetric,
            FeatureOperations::default(),
            is_chain_selection,
        );
        input.operation = operation;
        Ok(input)
    }

    /// §11.3 `add(input)`: creates the thicken. See [`add_thicken`].
    pub fn add(
        comp: &mut Component,
        input: &ThickenFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_thicken(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§11.3)
// ---------------------------------------------------------------------------

/// The provisional role of the thickness parameter. §24.6 has no thicken row;
/// §11.3 says the feature's `thickness` is a `ModelParameter` and §21.2 names
/// the persisted thicken feature field `rThickness` — the best evidence for
/// the role string the model allocates (capture item, CF-151).
const THICKEN_ROLES: &[&str] = &["rThickness"];

/// §11.3 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// §11.3 documents **no** `add` check for the thicken family: the only failure
/// path is the internal-validation guard below.
pub fn add_thicken(
    comp: &mut Component,
    input: &ThickenFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_thicken(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§11.3): no argument checks — the `createInput` path
/// enforces the explicit thickness, and the input itself carries whatever the
/// caller set. The feature is created with the provisional thickness role, and
/// the state is stored on parametric designs only.
fn create_thicken(
    comp: &mut Component,
    input: &ThickenFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // §3.5: a creation occurrence an active Remove has removed is absent
    // (code 3).
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    // The request executes: the provisional role parameter is allocated in the
    // fixed source order. A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Thicken, THICKEN_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Thicken, THICKEN_ROLES)
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its state readbacks
    // return null. The thickness role parameter exists on both design kinds
    // (the shared add body allocates it).
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh thicken feature is not live",
                ));
            }
        };
        let mut state = ThickenState::new(input);
        state.set_param_ids(param_ids);
        comp.set_thicken_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§11.3)
// ---------------------------------------------------------------------------

/// The `ThickenFeature` readback surface (§11.3).
#[derive(Clone, Copy, Debug)]
pub struct ThickenFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> ThickenFeature<'a> {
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

    fn state(&self) -> Option<&'a ThickenState> {
        self.comp.thicken_state(self.feature)
    }

    /// The feature parameter with `role`, when the feature carries it. The
    /// thicken thickness parameter resolves on **both design kinds** (§11.3 +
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

    /// `inputFaces` (get, §11.3): the thickened faces; null for a direct
    /// feature (§6.3). The getter runs no roll-back check (§21.1d lists only
    /// the setter).
    #[must_use]
    pub fn input_faces(&self) -> Option<&'a [FaceId]> {
        self.state().map(ThickenState::input_faces)
    }

    /// `thickness` (§11.3): the feature's thickness `ModelParameter` (the
    /// provisional `rThickness` role — CF-151). Read-only (§21.1 property
    /// table); editing through it needs no roll-back (§21.1d: ModelParameter
    /// edits are not gated). Resolves on **both design kinds** (the shared add
    /// body allocates the role).
    #[must_use]
    pub fn thickness(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("rThickness")
    }

    /// `isSymmetric` (get, §11.3): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_symmetric(&self) -> Option<bool> {
        self.state().map(ThickenState::is_symmetric)
    }

    /// `operation` (get, §11.3): the raw stored integer; null for a direct
    /// feature (§6.3).
    #[must_use]
    pub fn operation(&self) -> Option<i32> {
        self.state().map(ThickenState::operation)
    }

    /// `isChainSelection` (get, §11.3): read-only on the feature (§11.3); null
    /// for a direct feature (§6.3).
    #[must_use]
    pub fn is_chain_selection(&self) -> Option<bool> {
        self.state().map(ThickenState::is_chain_selection)
    }

    /// `thickenType` (get, §11.3): null for a direct feature (§6.3).
    #[must_use]
    pub fn thicken_type(&self) -> Option<ThickenTypes> {
        self.state().map(ThickenState::thicken_type)
    }

    // -----------------------------------------------------------------------
    // The gated setters (§11.3): associated functions over the component, the
    // house pattern for feature-side setters (offset §5.1 precedent). §21.1d
    // gates exactly five members: the `inputFaces` setter, the
    // `isSymmetric` setter, the `operation` setter,
    // `setInputEntities` and the `thickenType` setter.
    // §11.3 has no edit-mode operation rule (unlike §5.1), so
    // no edit-mode check runs here.
    // -----------------------------------------------------------------------

    /// `setInputEntities(inputFaces, isChainSelection = true)` (set [RB],
    /// §11.3): a null face list fails with code 3 first (§1.6 precedent: the
    /// argument check runs before the gate), then the roll-back gate (code 3
    /// when not editable), then the store — the face list plus the chaining
    /// flag the call carried. The success return of the `-> bool` member is
    /// settled by §11.3's signature; the model returns true.
    ///
    /// # Errors
    /// Code 3 for a null face list (§24.7), then for a feature that cannot be
    /// edited (§1.6).
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        faces: Option<Vec<FaceId>>,
        is_chain_selection: bool,
    ) -> Result<bool, FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.thicken_state_mut(feature) {
            s.set_input_entities(faces, is_chain_selection);
        }
        Ok(true)
    }

    /// `inputFaces` (set [RB], §11.3): a null list fails with code 3 first
    /// (§1.6 precedent), then the roll-back gate (code 3 when not editable),
    /// then the store. No value filter: the faces may come from different
    /// components or bodies and need not touch (§11.3 kernel properties). The
    /// chaining flag keeps its current value (only `setInputEntities` touches
    /// it — the offset §5.1 precedent).
    ///
    /// # Errors
    /// Code 3 for a null face list (§24.7), then for a feature that cannot be
    /// edited (§1.6).
    pub fn set_input_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: Option<Vec<FaceId>>,
    ) -> Result<(), FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.thicken_state_mut(feature) {
            s.set_input_faces(faces);
        }
        Ok(())
    }

    /// `isSymmetric` (set [RB], §11.3): the roll-back gate (code 3 when not
    /// editable), then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_symmetric(
        comp: &mut Component,
        feature: FeatureId,
        symmetric: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.thicken_state_mut(feature) {
            s.set_is_symmetric(symmetric);
        }
        Ok(())
    }

    /// `operation` (set [RB], §11.3) from the typed value: delegates to the
    /// raw setter, so the same path runs for both forms.
    pub fn set_operation(
        comp: &mut Component,
        feature: FeatureId,
        operation: FeatureOperations,
    ) -> Result<(), FeatureError> {
        Self::set_operation_raw(comp, feature, operation.api_value())
    }

    /// `operation` (set [RB], §11.3) from the raw API integer: §11.3 documents
    /// no value filter for the thicken family (CF-152), so no value check runs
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
        if let Some(s) = comp.thicken_state_mut(feature) {
            s.set_operation(value);
        }
        Ok(())
    }

    /// `thickenType` (set [RB], §11.3) from the typed value: delegates to the
    /// raw setter, so the range check runs (§24.7 general rule) before the
    /// roll-back gate (§21.1d).
    pub fn set_thicken_type(
        comp: &mut Component,
        feature: FeatureId,
        thicken_type: ThickenTypes,
    ) -> Result<(), FeatureError> {
        Self::set_thicken_type_raw(comp, feature, thicken_type.api_value())
    }

    /// `thickenType` (set [RB], §11.3) from the raw API integer: the shared
    /// range check fails every value outside 0..=1 with code 3 (§24.7 general
    /// rule), then the roll-back gate (code 3 when not editable).
    ///
    /// # Errors
    /// Code 3 for an out-of-range value (§24.7), then for a feature that
    /// cannot be edited (§1.6).
    pub fn set_thicken_type_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        if !ThickenTypes::in_range(value) {
            return Err(FeatureError::EnumOutOfRange("thickenType"));
        }
        comp.rollback_state(feature).check()?;
        let thicken_type = match value {
            1 => ThickenTypes::RoundedThickenType,
            _ => ThickenTypes::SharpThickenType,
        };
        if let Some(s) = comp.thicken_state_mut(feature) {
            s.set_thicken_type(thicken_type);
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
    use crate::{Component, add_thicken};

    fn faces() -> Vec<FaceId> {
        vec![FaceId::new(0), FaceId::new(1)]
    }

    fn thickness() -> ValueInput {
        ValueInput::Real(0.25)
    }

    #[test]
    fn create_input_defaults() {
        // §11.3 defaults: chaining on, not symmetric, Sharp type, no
        // thickness, null target/occurrence.
        let input = ThickenFeatureInput::new();
        assert!(input.is_chain_selection());
        assert!(!input.is_symmetric());
        assert_eq!(input.thicken_type(), ThickenTypes::SharpThickenType);
        assert!(input.thickness().is_none());
        assert!(input.target_base_feature().is_none());
        assert!(input.creation_occurrence().is_none());
        assert!(input.input_faces().is_empty());

        // The typed createInput fills the five arguments.
        let input = ThickenFeatures::create_input(
            faces(),
            thickness(),
            true,
            FeatureOperations::NewBodyFeatureOperation,
            false,
        );
        assert_eq!(input.input_faces(), &[FaceId::new(0), FaceId::new(1)]);
        assert_eq!(input.thickness(), Some(&ValueInput::Real(0.25)));
        assert!(input.is_symmetric());
        assert_eq!(input.operation(), 3);
        assert!(!input.is_chain_selection());
    }

    #[test]
    fn create_input_null_order() {
        // §24.7 general rule: null faces first, then null thickness (code 3
        // each — the order follows the offset §5.1 precedent).
        let err =
            ThickenFeatures::create_input_raw(None, Some(thickness()), false, 3, true).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputFaces")));
        let err =
            ThickenFeatures::create_input_raw(Some(faces()), None, false, 3, true).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("thickness")));
    }

    #[test]
    fn create_input_raw_accepts_any_operation() {
        // CF-152: §11.3 documents no value filter for the thicken family
        // (unlike the §5.1 offset rule) — any integer is stored.
        for value in [0, 2, 5, -1, i32::MAX] {
            let input = ThickenFeatures::create_input_raw(
                Some(faces()),
                Some(thickness()),
                false,
                value,
                true,
            )
            .unwrap();
            assert_eq!(input.operation(), value);
        }
    }

    #[test]
    fn input_setters() {
        let mut input = ThickenFeatureInput::new();
        // Null lists and null thickness fail with code 3 (§24.7).
        let err = input.set_input_faces(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = input.set_thickness(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        input.set_input_faces(Some(faces())).unwrap();
        assert_eq!(input.input_faces(), &faces());
        input.set_thickness(Some(ValueInput::Real(0.5))).unwrap();
        assert_eq!(input.thickness(), Some(&ValueInput::Real(0.5)));

        // The raw operation setter stores every value (CF-152); the typed
        // setter and the raw enum read-back round-trip.
        input.set_operation_raw(7);
        assert_eq!(input.operation(), 7);
        assert!(input.operation_typed().is_none());
        input.set_operation(FeatureOperations::NewComponentFeatureOperation);
        assert_eq!(
            input.operation_typed(),
            Some(FeatureOperations::NewComponentFeatureOperation)
        );

        // The thickenType setter range-checks (§24.7).
        let err = input.set_thicken_type_raw(2).unwrap_err();
        assert!(matches!(err, FeatureError::EnumOutOfRange("thickenType")));
        input
            .set_thicken_type(ThickenTypes::RoundedThickenType)
            .unwrap();
        assert_eq!(input.thicken_type(), ThickenTypes::RoundedThickenType);

        // The input-only refs store and clear.
        let base = FeatureId(crate::component::ComponentId::NULL, 9);
        assert!(input.set_target_base_feature(Some(base)));
        assert_eq!(input.target_base_feature(), Some(base));
        input.set_target_base_feature(None);
        assert!(input.target_base_feature().is_none());
    }

    #[test]
    fn add_stores_state_parametric() {
        // §11.3 documents no add check: the creation succeeds and the
        // readbacks report the stored state.
        let mut comp = Component::new();
        let input = ThickenFeatures::create_input(
            faces(),
            thickness(),
            true,
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        let id = add_thicken(&mut comp, &input).unwrap();
        let feature = ThickenFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.input_faces(), Some(&faces()[..]));
        assert_eq!(feature.operation(), Some(3));
        assert_eq!(feature.is_symmetric(), Some(true));
        assert_eq!(feature.is_chain_selection(), Some(true));
        assert_eq!(feature.thicken_type(), Some(ThickenTypes::SharpThickenType));
        assert_eq!(ThickenFeatures::new(&comp).count(), 1);
    }

    #[test]
    fn add_empty_faces_accepted() {
        // CF-153: §11.3 states no empty-list rule; the model accepts an empty
        // face list at createInput and add.
        let mut comp = Component::new();
        let input = ThickenFeatures::create_input(
            Vec::new(),
            thickness(),
            false,
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        add_thicken(&mut comp, &input).unwrap();
        assert_eq!(
            ThickenFeatures::new(&comp).item(0).unwrap().input_faces(),
            Some(&[][..])
        );
    }

    #[test]
    fn add_direct_design_state_null_but_parameter_live() {
        // §6.3 state pattern: a direct feature has no state (the readbacks are
        // null), but the shared add body allocates the thickness role parameter
        // on both design kinds.
        let mut comp = Component::new_direct();
        let input = ThickenFeatures::create_input(
            faces(),
            thickness(),
            false,
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        let id = add_thicken(&mut comp, &input).unwrap();
        let feature = ThickenFeature::new(&comp, id);
        assert!(feature.input_faces().is_none());
        assert!(feature.operation().is_none());
        // The thickness ModelParameter resolves on both design kinds.
        assert!(feature.thickness().is_some());
        // The state readbacks stay null and the gated setters fail (no
        // timeline object, §1.6).
        let err = ThickenFeature::set_input_faces(&mut comp, id, Some(faces())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn thickness_parameter_role_provisional() {
        // CF-151: §24.6 has no thicken row; the model allocates the thickness
        // ModelParameter with the provisional role "rThickness" (the §21.2
        // persisted field name).
        let mut comp = Component::new();
        let input = ThickenFeatures::create_input(
            faces(),
            thickness(),
            false,
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        add_thicken(&mut comp, &input).unwrap();
        let feature = ThickenFeatures::new(&comp).item(0).unwrap();
        let param = feature.thickness().expect("the thickness parameter");
        assert_eq!(param.role(), "rThickness");
        // role_units falls back to "cm" for unknown roles (parameter.rs): the
        // thickness is a length.
        assert_eq!(param.units(), "cm");
    }

    #[test]
    fn gated_setters_need_rollback() {
        // §1.6/§21.1d: the marker is at the end — the feature is not rolled
        // back, so the five gated members fail with code 3.
        let mut comp = Component::new();
        let input = ThickenFeatures::create_input(
            faces(),
            thickness(),
            false,
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        let id = add_thicken(&mut comp, &input).unwrap();
        let err = ThickenFeature::set_input_faces(&mut comp, id, Some(faces())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = ThickenFeature::set_is_symmetric(&mut comp, id, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = ThickenFeature::set_operation_raw(&mut comp, id, 4).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err =
            ThickenFeature::set_input_entities(&mut comp, id, Some(faces()), true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = ThickenFeature::set_thicken_type_raw(&mut comp, id, 1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The null and range checks run before the gate (§1.6 precedent).
        let err = ThickenFeature::set_input_faces(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputFaces")));
        let err = ThickenFeature::set_thicken_type_raw(&mut comp, id, 5).unwrap_err();
        assert!(matches!(err, FeatureError::EnumOutOfRange("thickenType")));
        // Roll the marker to the feature: the setters store.
        comp.roll_to(id).unwrap();
        ThickenFeature::set_input_entities(&mut comp, id, Some(vec![FaceId::new(5)]), false)
            .unwrap();
        assert_eq!(
            ThickenFeatures::new(&comp).item(0).unwrap().input_faces(),
            Some(&[FaceId::new(5)][..])
        );
        assert_eq!(
            ThickenFeatures::new(&comp)
                .item(0)
                .unwrap()
                .is_chain_selection(),
            Some(false)
        );
        ThickenFeature::set_input_faces(&mut comp, id, Some(vec![FaceId::new(6)])).unwrap();
        // The property setter keeps the chaining flag (offset §5.1 precedent).
        assert_eq!(
            ThickenFeatures::new(&comp)
                .item(0)
                .unwrap()
                .is_chain_selection(),
            Some(false)
        );
        ThickenFeature::set_is_symmetric(&mut comp, id, true).unwrap();
        assert_eq!(
            ThickenFeatures::new(&comp).item(0).unwrap().is_symmetric(),
            Some(true)
        );
        ThickenFeature::set_operation(&mut comp, id, FeatureOperations::CutFeatureOperation)
            .unwrap();
        assert_eq!(
            ThickenFeatures::new(&comp).item(0).unwrap().operation(),
            Some(1)
        );
        ThickenFeature::set_thicken_type(&mut comp, id, ThickenTypes::RoundedThickenType).unwrap();
        assert_eq!(
            ThickenFeatures::new(&comp).item(0).unwrap().thicken_type(),
            Some(ThickenTypes::RoundedThickenType)
        );
    }

    #[test]
    fn thicken_types_enum() {
        // §11.3: SharpThickenType=0, RoundedThickenType=1.
        assert_eq!(ThickenTypes::SharpThickenType.api_value(), 0);
        assert_eq!(ThickenTypes::RoundedThickenType.api_value(), 1);
        assert_eq!(
            ThickenTypes::from_api_value(1),
            Some(ThickenTypes::RoundedThickenType)
        );
        assert!(ThickenTypes::from_api_value(2).is_none());
        assert!(ThickenTypes::in_range(0));
        assert!(ThickenTypes::in_range(1));
        assert!(!ThickenTypes::in_range(-1));
        assert!(!ThickenTypes::in_range(2));
    }

    #[test]
    fn collection_item_and_name() {
        // item out of range → code 3 (§1.2); itemByName exact match only.
        let mut comp = Component::new();
        let input = ThickenFeatures::create_input(
            faces(),
            thickness(),
            false,
            FeatureOperations::default(),
            true,
        );
        add_thicken(&mut comp, &input).unwrap();
        let err = ThickenFeatures::new(&comp).item(1).unwrap_err();
        assert!(matches!(err, FeatureError::BadIndex));
        let name = comp
            .feature(ThickenFeatures::new(&comp).item(0).unwrap().id())
            .unwrap()
            .name()
            .to_owned();
        assert!(ThickenFeatures::new(&comp).item_by_name(&name).is_some());
        assert!(ThickenFeatures::new(&comp).item_by_name("nope").is_none());
    }

    #[test]
    fn a_creation_occurrence_a_remove_has_removed_is_refused() {
        // §3.5: a creation occurrence an active Remove has removed is absent
        // from the end of the Remove onward, so add refuses it (code 3);
        // rolled back before the Remove it is a context again.
        let mut comp = Component::new();
        let occurrence = comp.allocate_occurrence();
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Occurrence(occurrence)),
        )
        .unwrap();
        let mut input = ThickenFeatures::create_input(
            faces(),
            thickness(),
            true,
            FeatureOperations::NewBodyFeatureOperation,
            true,
        );
        input.set_creation_occurrence(Some(occurrence));
        let err = add_thicken(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(remove).unwrap();
        assert!(add_thicken(&mut comp, &input).is_ok());
    }
}
