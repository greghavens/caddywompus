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
            operation: FeatureOperations::NewBodyFeatureOperation.api_value(),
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

    /// `operation` (set) from the raw integer: a value outside 0..=4 fails
    /// with code 3 and keeps the stored one.
    ///
    /// # Errors
    /// Code 3 for a value outside 0..=4.
    pub fn set_operation_raw(&mut self, operation: i32) -> Result<bool, FeatureError> {
        if !matches!(operation, 0..=4) {
            let err = FeatureError::InvalidArgument("operation");
            record_feature_error(&err);
            return Err(err);
        }
        self.operation = operation;
        Ok(true)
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
        let result = (|| {
            let input_faces = input_faces.ok_or(FeatureError::NullArgument("inputFaces"))?;
            let thickness = thickness.ok_or(FeatureError::NullArgument("thickness"))?;
            if !matches!(operation, 0..=4) {
                return Err(FeatureError::InvalidArgument("operation"));
            }
            Ok((input_faces, thickness))
        })();
        let (input_faces, thickness) = match result {
            Ok(pair) => pair,
            Err(err) => {
                record_feature_error(&err);
                return Err(err);
            }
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
const THICKEN_ROLES: &[&str] = &["Thickness"];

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
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    check_thicken_faces(comp, &input.input_faces)?;
    let thickness = evaluate_thickness(comp, input.thickness.as_ref())?;
    if thickness == 0.0 {
        return Err(FeatureError::RequestFailed("invalid input thickness"));
    }
    if input.input_faces.is_empty() {
        // No face group: a cut or intersect finds no target body and the
        // request fails; the other operations create no feature.
        return Err(match input.operation {
            1 | 2 => FeatureError::RequestFailed("there is no target body"),
            _ => FeatureError::InternalValidation("the thicken created no feature"),
        });
    }
    // The thickening runs as part of the creation: a failure leaves no
    // feature behind.
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let planned = plan_thicken(
        &inputs,
        &input.input_faces,
        thickness,
        input.is_symmetric,
        input.operation,
        input.is_chain_selection,
        input.thicken_type,
        &comp.next_feature_name(FeatureClass::Thicken),
    )?;
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Thicken, THICKEN_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Thicken, &[])
    };
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> =
            comp.feature(id).map(|f| f.parameters().to_vec()).ok_or(
                FeatureError::InternalValidation("the new thicken feature is not live"),
            )?;
        if let (Some(pid), Some(value)) = (param_ids.first(), input.thickness.as_ref()) {
            comp.write_value(*pid, value);
        }
        let mut state = ThickenState::new(input);
        state.set_param_ids(param_ids);
        comp.set_thicken_state(id, state);
        comp.set_feature_inputs(id, inputs);
    }
    crate::body_ops::apply_planned(comp, id, planned)?;
    Ok(id)
}

/// The thickness in cm: a real as given, an expression in the document's
/// length unit; a missing or failing value is code 2.
fn evaluate_thickness(
    comp: &Component,
    thickness: Option<&ValueInput>,
) -> Result<f64, FeatureError> {
    match thickness {
        Some(ValueInput::Real(v)) => Ok(*v),
        Some(ValueInput::Expression(text)) => comp
            .params()
            .evaluate(text, "cm", comp.document_units())
            .map_err(|_| FeatureError::InternalValidation("the thickness does not evaluate")),
        None => Err(FeatureError::InternalValidation(
            "the thicken has no thickness",
        )),
    }
}

/// Each input face must not come from a solid body (code 3); faces whose
/// body is not registered are accepted.
fn check_thicken_faces(comp: &Component, faces: &[FaceId]) -> Result<(), FeatureError> {
    for face in faces {
        if let Some((_, body)) = comp.face_owner(*face)
            && crate::topology_query::is_solid(body.topology())
        {
            return Err(FeatureError::RequestFailed(
                "input face cannot be from solid body",
            ));
        }
    }
    Ok(())
}

/// The faces a surface utility works on: the given faces, grown by every
/// face tangent-connected to them when chaining is on, grouped by the
/// captured body holding them.
pub(crate) fn chained_faces_by_owner(
    inputs: &crate::body_ops::InputSnapshot,
    faces: &[FaceId],
    chain: bool,
) -> Vec<(cw_topology::BodyId, Vec<FaceId>)> {
    let mut groups = crate::surface_ops::faces_by_owner(inputs, faces);
    if chain {
        for (owner, list) in &mut groups {
            let Some(body) = inputs.body(*owner) else {
                continue;
            };
            let handles = body.faces();
            let slots: Vec<FaceId> = list.iter().filter_map(|f| body.face_slot(*f)).collect();
            let grown = crate::topology_query::tangent_chain(body.topology(), &slots);
            *list = grown
                .into_iter()
                .filter_map(|slot| {
                    handles
                        .iter()
                        .copied()
                        .find(|h| body.face_slot(*h) == Some(slot))
                })
                .collect();
        }
    }
    groups
}

/// The thicken compute: every connected group of the faces is made into a
/// sheet and thickened into a solid, `thickness` along the face normal
/// (opposite for a negative value) or twice the thickness to each side when
/// symmetric; each solid is applied with the operation. The result lists
/// the new and changed bodies, then the bodies the faces came from. `None`
/// when no face resolves.
///
/// # Errors
/// Code 3 for a thickening the faces cannot take (an offset that
/// collapses); code 2 for faces the compute cannot follow, a rounded
/// thicken, or a Boolean the kernel cannot make.
#[allow(clippy::too_many_arguments)]
pub(crate) fn plan_thicken(
    inputs: &crate::body_ops::InputSnapshot,
    faces: &[FaceId],
    thickness: f64,
    is_symmetric: bool,
    operation: i32,
    is_chain_selection: bool,
    thicken_type: ThickenTypes,
    name: &str,
) -> Result<Option<crate::body_ops::BodyOutcome>, FeatureError> {
    let groups = chained_faces_by_owner(inputs, faces, is_chain_selection);
    if groups.is_empty() {
        return Ok(None);
    }
    if thicken_type == ThickenTypes::RoundedThickenType {
        return Err(FeatureError::InternalValidation(
            "a rounded thicken is not computed",
        ));
    }
    let operation = FeatureOperations::from_api_value(operation)
        .ok_or(FeatureError::InvalidArgument("operation"))?;
    let (lo, hi) = if is_symmetric {
        (-2.0 * thickness.abs(), 2.0 * thickness.abs())
    } else if thickness > 0.0 {
        (0.0, thickness)
    } else {
        (thickness, 0.0)
    };
    let mut work = crate::copy_ops::Work::new(inputs);
    let mut sources = Vec::new();
    for (owner, list) in groups {
        let Some(body) = inputs.body(owner) else {
            continue;
        };
        for group in crate::body_ops::connected_face_groups(body, &list) {
            let sheet = crate::body_ops::keep_faces(body, &group, true);
            let solid = crate::offset_ops::thicken_sheet(&sheet, lo, hi)
                .map_err(|e| crate::direct_edit::tweak_failure(e, name))?;
            work.apply(&solid, operation, &[])?;
        }
        sources.push(owner);
    }
    Ok(Some(work.outcome(&sources)))
}

/// The thickness a thicken feature's parameter holds, in cm.
fn current_thickness(comp: &Component, feature: FeatureId) -> Option<f64> {
    let state = comp.thicken_state(feature)?;
    state
        .param_ids
        .first()
        .and_then(|id| comp.params().value(*id, comp.document_units()).ok())
        .or_else(|| match state.thickness.as_ref()? {
            ValueInput::Real(v) => Some(*v),
            ValueInput::Expression(_) => None,
        })
}

/// Recomputes a thicken feature after an edit, from the inputs it read.
pub(crate) fn recompute_thicken(comp: &mut Component, feature: FeatureId) {
    let Some(state) = comp.thicken_state(feature).cloned() else {
        return;
    };
    let Some(thickness) = current_thickness(comp, feature) else {
        return;
    };
    let name = comp
        .feature(feature)
        .map(|f| f.name().to_owned())
        .unwrap_or_default();
    crate::body_ops::recompute_with(comp, feature, |_, inputs| {
        if thickness == 0.0 {
            return Err(FeatureError::RequestFailed("invalid input thickness"));
        }
        plan_thicken(
            inputs,
            &state.input_faces,
            thickness,
            state.is_symmetric,
            state.operation,
            state.is_chain_selection,
            state.thicken_type,
            &name,
        )
    });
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
    ///
    /// # Errors
    /// Code 3 on a direct feature, which has no thickness parameter.
    pub fn thickness(&self) -> Result<&'a ModelParameter, FeatureError> {
        self.param_by_role(THICKEN_ROLES[0]).ok_or_else(|| {
            let err = FeatureError::InvalidArgument("cannot get the property in direct modeling");
            record_feature_error(&err);
            err
        })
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
        recompute_thicken(comp, feature);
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
        recompute_thicken(comp, feature);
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
        recompute_thicken(comp, feature);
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
        let result = (|| {
            comp.rollback_state(feature).check()?;
            if !matches!(value, 0..=4) {
                return Err(FeatureError::InvalidArgument("operation"));
            }
            if value == FeatureOperations::NewComponentFeatureOperation.api_value() {
                return Err(FeatureError::InvalidArgument("invalid operation type"));
            }
            if let Some(s) = comp.thicken_state_mut(feature) {
                s.set_operation(value);
            }
            recompute_thicken(comp, feature);
            Ok(())
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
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
        recompute_thicken(comp, feature);
        Ok(())
    }
}
