//! The M-Z §3 direct-edit face operations: the five families of
//! `MergeFacesFeatures`, `OffsetFacesFeatures`, `ReplaceFaceFeatures`,
//! `ReverseNormalFeatures` and `RemoveFeatures`.
//!
//! Settled behavior modelled here (M-Z §3, §1.2, §1.4, §21.1c, §21.1d, §21.2,
//! §23.3, §25):
//!
//! - §3.1 `MergeFacesFeatures` is a collection with no feature object:
//!   `createInput(inputFaces, isChainSelection = false)` and
//!   `add(input) -> bool`. The creation helper runs the base
//!   feature check (§1.4) and then the direct-modeling-environment probe:
//!   outside that environment
//!   the helper does nothing and `add` returns false with code
//!   2 and a generic internal-validation description; inside it, a
//!   face-merge request is built and executed. The environment probe
//!   is modelled as "a direct design, or a base feature being edited" (the
//!   base-feature-edit eligibility is confirmed, §22.1 line 2026; the
//!   body-ownership probe behind it is not modelled, CF-211). Nothing is
//!   persisted beyond the modified B-Rep (§3.1), so the family has no state
//!   and no feature class.
//! - §3.2 `OffsetFacesFeatures` has the full collection shape and an input
//!   object (`faces`, `distance` ValueInput, `targetBaseFeature`). The
//!   feature carries one parameter role: `rParamDistance` (§21.2
//!   offset-faces row — confirmed, not provisional), and
//!   `add` returns the feature. In a direct design the API returns null even
//!   when the offset succeeds (§1.2 line 101); the model returns the feature
//!   view (CF-210).
//! - §3.3 `ReplaceFaceFeatures` has the full collection shape; the input
//!   carries `sourceFaces`, `targetFaces` (a surface face, surface body or
//!   construction plane), `isTangentChain` (default true) and
//!   `targetBaseFeature`. The feature exposes `setInputEntities` and
//!   `targetFaces` (both roll-back gated, §21.1d) and a read-only
//!   `isTangentChain`; it has **no** source-faces getter (§3.3). No parameter
//!   roles (§21.2: the persisted fields are data references and the
//!   tangent-propagation flag).
//! - §3.4 `ReverseNormalFeatures.add(surfaces)` takes no input object. A null
//!   collection fails with code 3, and any item that is not a BRepBody or is
//!   a solid body fails `add` with code 3 ("only surface bodies are allowed")
//!   before anything is created (§3.4 RESOLVED). The solid-body
//!   rejection is not modelled at this layer — bodies carry no geometry here
//!   (CF-212). No parameter roles (§21.2: the persisted reverse-normal feature has none
//!   of its own).
//! - §3.5 `RemoveFeatures.add(itemToRemove)` takes no input object: exactly
//!   one solid or surface body or one component occurrence. A null item fails
//!   with code 3, and in a direct-modeling design `add` **always** fails with
//!   code 3 (Remove is not supported there) (§3.5 RESOLVED).
//!   The type filter for non-body, non-occurrence items runs below the API
//!   layer (oracle test, CF-213). The feature's
//!   `itemToRemove` is read-only and runs no API-layer roll-back check
//!   (§21.1d lists no member of this class, whatever §3.5's header says).
//!   No parameter roles (§21.2: the persisted delete-body and delete-instance
//!   fields are data references and deletion records).
//! - §6.3 state pattern: the state readbacks return null for a direct feature;
//!   the OffsetFaces distance role parameter resolves on both design kinds
//!   (the shared add body allocates it).
//! - §23.3 has no rows for these families, so the four new default-name keys
//!   are provisional (Revolve precedent, CF-209).
//! - §24.6 is silent on these families; §24.7 has no rows for them either.
//!   The undocumented null rejections are modelled readings (CF-214); the
//!   documented ones (§3.1 null face array, §3.4 null collection, §3.5 null
//!   item) are settled.

use cw_topology::{BodyId, FaceId};

use crate::assembly::OccurrenceId;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::{ModelParameter, ParamId};

// ---------------------------------------------------------------------------
// §3.1 MergeFaces (collection, no feature object)
// ---------------------------------------------------------------------------

/// The `MergeFacesFeatureInput` (§3.1): the faces to merge, the chain flag and
/// the creation occurrence. All three properties are RW (§25).
#[derive(Clone, Debug, PartialEq)]
pub struct MergeFacesFeatureInput {
    /// `inputFaces`: the faces to merge. They must touch each other and all
    /// come from the same solid or surface body (§3.1) — a kernel property,
    /// not checked at this layer.
    input_faces: Vec<FaceId>,
    /// `isChainSelection` (§3.1): default false. True expands across
    /// tangent-connected faces of the same body (§22.1) — the expansion is a
    /// kernel property.
    is_chain_selection: bool,
    /// `creationOccurrence` (§3.1): default null. Must be set when the faces
    /// are in another component and the target is not the root component.
    creation_occurrence: Option<OccurrenceId>,
}

impl MergeFacesFeatureInput {
    /// A fresh input: no faces, chaining off, no creation occurrence (§3.1).
    #[must_use]
    pub fn new() -> Self {
        Self {
            input_faces: Vec::new(),
            is_chain_selection: false,
            creation_occurrence: None,
        }
    }

    /// `inputFaces` (get, §3.1): the stored faces.
    #[must_use]
    pub fn input_faces(&self) -> &[FaceId] {
        &self.input_faces
    }

    /// `inputFaces` (set, §3.1): a null list fails with code 3 (§24.7 general
    /// rule — the modelled reading, CF-214).
    ///
    /// # Errors
    /// Code 3 for a null face list.
    pub fn set_input_faces(&mut self, faces: Option<Vec<FaceId>>) -> Result<(), FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        self.input_faces = faces;
        Ok(())
    }

    /// `isChainSelection` (get, §3.1).
    #[must_use]
    pub const fn is_chain_selection(&self) -> bool {
        self.is_chain_selection
    }

    /// `isChainSelection` (set, §3.1).
    pub const fn set_is_chain_selection(&mut self, chain: bool) {
        self.is_chain_selection = chain;
    }

    /// `creationOccurrence` (get, §3.1): null when unset.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence` (set, §3.1).
    pub const fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) {
        self.creation_occurrence = occurrence;
    }
}

impl Default for MergeFacesFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

/// The `MergeFacesFeatures` collection view (§3.1). The collection has no
/// `item`/`count`/`itemByName` (§3.1: no feature object exists) — only the
/// two factories.
#[derive(Clone, Copy, Debug)]
pub struct MergeFacesFeatures<'a> {
    /// The standard view field of the `XFeatures::new(comp)` shape. §3.1 has
    /// no readback methods (no feature object exists), so nothing reads it.
    #[allow(dead_code)]
    comp: &'a Component,
}

impl<'a> MergeFacesFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// §3.1 `createInput(inputFaces, isChainSelection = false)`: the two
    /// arguments fill the input. The face-list validation (connected faces on
    /// one body, §3.1) is a kernel property, not checked here.
    #[must_use]
    pub fn create_input(
        input_faces: Vec<FaceId>,
        is_chain_selection: bool,
    ) -> MergeFacesFeatureInput {
        let mut input = MergeFacesFeatureInput::new();
        input.input_faces = input_faces;
        input.is_chain_selection = is_chain_selection;
        input
    }

    /// §3.1 `createInput` from the raw API: a null face array fails with code
    /// 3 (§3.1 RESOLVED). The chain flag is a bool and cannot be null.
    ///
    /// # Errors
    /// Code 3 for a null face array.
    pub fn create_input_raw(
        input_faces: Option<Vec<FaceId>>,
        is_chain_selection: bool,
    ) -> Result<MergeFacesFeatureInput, FeatureError> {
        let Some(input_faces) = input_faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        Ok(MergeFacesFeatures::create_input(
            input_faces,
            is_chain_selection,
        ))
    }
}

/// Whether the design is in the direct-modeling environment the §3.1 creation
/// helper probes: a direct design, or a parametric design with a base feature
/// in edit mode (§3.1: "or on a body owned by a base feature (in
/// `startEdit`/`finishEdit`)"; §22.1 line 2026 confirms the edit-mode
/// eligibility). The body-ownership probe behind the edit-mode branch is not
/// modelled (CF-211): any editing base feature admits the merge.
fn in_direct_edit_environment(comp: &Component) -> bool {
    if !comp.is_parametric_component() {
        return true;
    }
    comp.iter_creation_order()
        .filter(|f| f.class() == FeatureClass::BaseFeature)
        .any(|f| {
            comp.base_feature_state(f.id())
                .is_some_and(|s| s.is_editing())
        })
}

/// §3.1 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned. Returns the success flag — the family
/// creates no feature object (§3.1).
///
/// # Errors
/// Code 3 for a null input (§3.1 RESOLVED); code 2 (generic
/// internal-validation description) when the design is outside the
/// direct-modeling environment (§3.1).
pub fn add_merge_faces(
    comp: &mut Component,
    input: Option<&MergeFacesFeatureInput>,
) -> Result<bool, FeatureError> {
    match create_merge_faces(comp, input) {
        Ok(flag) => Ok(flag),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The merge creation (§3.1): the creation helper runs the base
/// feature check (§1.4 — the input carries no `targetBaseFeature` property,
/// §25, so the check is trivially satisfied and, per the CF-20 precedent, is
/// not modelled at add) and then the environment probe. Outside the
/// environment the helper does nothing and reports failure: `add` returns
/// false with code 2 and a generic internal-validation description. Inside it,
/// a creation occurrence an active Remove has removed fails with code 3
/// (§3.5); otherwise a face-merge request is built and executed — the
/// geometry change is
/// the compute layer's (§3.1: the result exists only as modified B-Rep;
/// nothing is stored as a parameter).
fn create_merge_faces(
    comp: &mut Component,
    input: Option<&MergeFacesFeatureInput>,
) -> Result<bool, FeatureError> {
    // §3.1 RESOLVED: `add` with a null input fails with code 3.
    let Some(input) = input else {
        return Err(FeatureError::NullArgument("input"));
    };
    if !in_direct_edit_environment(comp) {
        // The helper does nothing and reports failure (§3.1): code 2 with the
        // generic internal-validation description (modelled text).
        return Err(FeatureError::InternalValidation(
            "the design is not in the direct-modeling environment",
        ));
    }
    // §3.5: a creation occurrence an active Remove has removed is absent
    // (code 3).
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    // The request executes (compute layer — not modelled at this layer).
    Ok(true)
}

// ---------------------------------------------------------------------------
// §3.2 OffsetFaces
// ---------------------------------------------------------------------------

/// The single parameter role of the OffsetFaces family: `rParamDistance`, the
/// confirmed role of the persisted offset-faces feature (§21.2 row).
/// Unlike the web/volumetric roles this one is settled by the map (no
/// provisional pin); §24.6 itself has no row for the family.
const OFFSET_FACES_ROLES: &[&str] = &["rParamDistance"];

/// The `OffsetFacesFeatureInput` (§3.2): the faces, the distance and the
/// target base feature. All three are RW (§25).
#[derive(Clone, Debug)]
pub struct OffsetFacesFeatureInput {
    /// `faces` (§3.2): may span several bodies and components; faces in an
    /// externally referenced component are not allowed (not checked here).
    faces: Vec<FaceId>,
    /// `distance` (§3.2): a length ValueInput — a real in cm, a string the
    /// expression of the created parameter. Positive moves along the face
    /// normal, negative against it (semantics; compute layer).
    distance: Option<ValueInput>,
    /// `targetBaseFeature` (§3.2, §1.4): default null. Plain stored field
    /// (the CF-20 precedent: the target-base-feature in-edit check is not
    /// modelled at add).
    target_base_feature: Option<FeatureId>,
}

impl OffsetFacesFeatureInput {
    /// A fresh input: no faces, no distance, no target base feature. (§3.2
    /// lists no constructor defaults — the `createInput` arguments fill them.)
    #[must_use]
    pub fn new() -> Self {
        Self {
            faces: Vec::new(),
            distance: None,
            target_base_feature: None,
        }
    }

    /// `faces` (get, §3.2).
    #[must_use]
    pub fn faces(&self) -> &[FaceId] {
        &self.faces
    }

    /// `faces` (set, §3.2): a null list fails with code 3 (§24.7 general rule
    /// — the modelled reading, CF-214).
    ///
    /// # Errors
    /// Code 3 for a null face list.
    pub fn set_faces(&mut self, faces: Option<Vec<FaceId>>) -> Result<(), FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("faces"));
        };
        self.faces = faces;
        Ok(())
    }

    /// `distance` (get, §3.2): null when unset.
    #[must_use]
    pub const fn distance(&self) -> Option<&ValueInput> {
        self.distance.as_ref()
    }

    /// `distance` (set, §3.2): a null value fails with code 3 (§24.7 general
    /// rule — the modelled reading, CF-214). No value filter: §3.2 settles
    /// the sign semantics only, and zero is not rejected there.
    ///
    /// # Errors
    /// Code 3 for a null distance.
    pub fn set_distance(&mut self, distance: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.distance = Some(distance);
        Ok(())
    }

    /// `targetBaseFeature` (get, §3.2): null when unset.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §3.2).
    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }
}

impl Default for OffsetFacesFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

/// The stored OffsetFaces state (§6.3 state pattern): the input faces and the
/// role parameter ids.
#[derive(Clone, Debug)]
pub struct OffsetFacesState {
    /// The input faces as given (§3.2).
    input_faces: Vec<FaceId>,
    /// The role parameter ids allocated at `add` (the §24.6 source order).
    param_ids: Vec<ParamId>,
}

impl OffsetFacesState {
    pub(crate) fn new(input: &OffsetFacesFeatureInput) -> Self {
        Self {
            input_faces: input.faces.clone(),
            param_ids: Vec::new(),
        }
    }

    /// `inputFaces` (get, §3.2): the stored faces as given.
    #[must_use]
    pub fn input_faces(&self) -> &[FaceId] {
        &self.input_faces
    }

    /// The role parameter ids allocated at `add`.
    #[must_use]
    pub fn param_ids(&self) -> &[ParamId] {
        &self.param_ids
    }

    /// Stores the role parameter ids (the `add` path fills them from the fresh
    /// feature).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<ParamId>) {
        self.param_ids = param_ids;
    }

    pub(crate) fn set_input_faces(&mut self, faces: Vec<FaceId>) {
        self.input_faces = faces;
    }
}

// ---------------------------------------------------------------------------
// The collection view (§3.2)
// ---------------------------------------------------------------------------

/// The `OffsetFacesFeatures` collection view (§3.2).
#[derive(Clone, Copy, Debug)]
pub struct OffsetFacesFeatures<'a> {
    comp: &'a Component,
}

impl<'a> OffsetFacesFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The OffsetFaces features in creation order (§3.2).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::OffsetFaces)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§3.2): index out of range → code 3 (§1.2).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index; code 2 for an empty slot.
    pub fn item(&self, index: usize) -> Result<OffsetFacesFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(OffsetFacesFeature::new(self.comp, id))
    }

    /// `count` (§3.2): the live OffsetFaces features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§3.2): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<OffsetFacesFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(OffsetFacesFeature::new(self.comp, id))
    }

    /// §3.2 `createInput(faces, distance)`: the two arguments fill the input.
    #[must_use]
    pub fn create_input(faces: Vec<FaceId>, distance: ValueInput) -> OffsetFacesFeatureInput {
        let mut input = OffsetFacesFeatureInput::new();
        input.faces = faces;
        input.distance = Some(distance);
        input
    }

    /// §3.2 `createInput` from the raw API: the null checks run in argument
    /// order — faces, then distance (code 3 each, §24.7 general rule; the
    /// modelled readings, CF-214).
    ///
    /// # Errors
    /// Code 3 for a null face list, then for a null distance.
    pub fn create_input_raw(
        faces: Option<Vec<FaceId>>,
        distance: Option<ValueInput>,
    ) -> Result<OffsetFacesFeatureInput, FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("faces"));
        };
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        Ok(OffsetFacesFeatures::create_input(faces, distance))
    }
}

/// §3.2 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// The creation error, recorded in the last-error sink. §3.2 documents no
/// `add` failure at this layer; the §1.4 target-base-feature check of the
/// creation helper is not modelled at add (the CF-20 precedent).
pub fn add_offset_faces(
    comp: &mut Component,
    input: &OffsetFacesFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_offset_faces(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§3.2): no argument checks — the `createInput` path
/// enforces the explicit arguments, and the input itself carries whatever the
/// caller set. The feature is created with the confirmed `rParamDistance`
/// role (§21.2), and the state is stored on parametric designs only.
fn create_offset_faces(
    comp: &mut Component,
    input: &OffsetFacesFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The request executes: the role parameter is allocated in the fixed
    // source order. A direct design gets no timeline node (§3.1); the API
    // returns null there even when the offset succeeds (§1.2 line 101 — the
    // model returns the feature view, CF-210).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::OffsetFaces, OFFSET_FACES_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::OffsetFaces, OFFSET_FACES_ROLES)
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its state readbacks
    // return null. The distance role parameter exists on both design kinds
    // (the shared add body allocates it).
    if comp.is_parametric_component() {
        let param_ids: Vec<ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh offset-faces feature is not live",
                ));
            }
        };
        let mut state = OffsetFacesState::new(input);
        state.set_param_ids(param_ids);
        comp.set_offset_faces_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§3.2)
// ---------------------------------------------------------------------------

/// The `OffsetFacesFeature` readback surface (§3.2).
#[derive(Clone, Copy, Debug)]
pub struct OffsetFacesFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> OffsetFacesFeature<'a> {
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

    fn state(&self) -> Option<&'a OffsetFacesState> {
        self.comp.offset_faces_state(self.feature)
    }

    /// The feature parameter with `role`, when the feature carries it. The
    /// distance parameter resolves on **both design kinds** (the shared add
    /// body allocates it; ModelParameter edits are not gated, §24.6).
    fn param_by_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.feature)?;
        let pid = feature
            .parameters()
            .iter()
            .copied()
            .find(|pid| self.comp.param(*pid).is_some_and(|p| p.role() == role))?;
        self.comp.param(pid)
    }

    /// `distance` (§3.2): the feature's distance `ModelParameter` (the
    /// confirmed `rParamDistance` role, §21.2). Read-only (§25 property
    /// table); editing through it needs no roll-back (§24.6). Resolves on
    /// **both design kinds** (the shared add body allocates the role).
    #[must_use]
    pub fn distance(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("rParamDistance")
    }

    /// `inputFaces` (get, §3.2): the stored faces; null for a direct feature
    /// (§6.3). The getter runs no roll-back check (§21.1d lists only the
    /// setter).
    #[must_use]
    pub fn input_faces(&self) -> Option<&'a [FaceId]> {
        self.state().map(OffsetFacesState::input_faces)
    }

    // -----------------------------------------------------------------------
    // The gated setter (§21.1d): `inputFaces`. The argument check
    // runs before the gate (§1.6 precedent).
    // -----------------------------------------------------------------------

    /// `inputFaces` (set [RB], §3.2): a null list fails with code 3 first
    /// (§24.7 general rule — the modelled reading, CF-214), then the roll-back
    /// gate (code 3 when not editable), then the store.
    ///
    /// # Errors
    /// Code 3 for a null face list, then for a feature that cannot be edited
    /// (§1.6).
    pub fn set_input_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: Option<Vec<FaceId>>,
    ) -> Result<(), FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.offset_faces_state_mut(feature) {
            s.set_input_faces(faces);
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// §3.3 ReplaceFace
// ---------------------------------------------------------------------------

/// One `targetFaces` value of a ReplaceFace (§3.3): surface faces, surface
/// bodies, or construction planes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ReplaceFaceTarget {
    /// A surface face.
    Face(FaceId),
    /// A surface body.
    SurfaceBody(BodyId),
    /// A construction plane.
    ConstructionPlane(PlaneId),
}

/// The `ReplaceFaceFeatureInput` (§3.3): the source faces, the target, the
/// tangent-chain flag and the target base feature. All four are RW (§25).
#[derive(Clone, Debug)]
pub struct ReplaceFaceFeatureInput {
    /// `sourceFaces` (§3.3): the faces to replace; may be solid faces or
    /// feature faces, but all must be on the same body (a kernel property,
    /// not checked here).
    source_faces: Vec<FaceId>,
    /// `targetFaces` (§3.3): a surface face, surface body or construction
    /// plane; the new faces must fully intersect the part (kernel property).
    target_faces: Option<ReplaceFaceTarget>,
    /// `isTangentChain` (§3.3): default **true** (input object);
    /// `createInput` sets it explicitly. Adds faces tangent to the sources.
    is_tangent_chain: bool,
    /// `targetBaseFeature` (§3.3, §1.4): default null. Plain stored field
    /// (the CF-20 precedent).
    target_base_feature: Option<FeatureId>,
}

impl ReplaceFaceFeatureInput {
    /// A fresh input: no sources, no target, tangent chain **on** (§3.3
    /// default), no target base feature.
    #[must_use]
    pub fn new() -> Self {
        Self {
            source_faces: Vec::new(),
            target_faces: None,
            is_tangent_chain: true,
            target_base_feature: None,
        }
    }

    /// `sourceFaces` (get, §3.3).
    #[must_use]
    pub fn source_faces(&self) -> &[FaceId] {
        &self.source_faces
    }

    /// `sourceFaces` (set, §3.3): a null list fails with code 3 (§24.7 general
    /// rule — the modelled reading, CF-214).
    ///
    /// # Errors
    /// Code 3 for a null source list.
    pub fn set_source_faces(&mut self, faces: Option<Vec<FaceId>>) -> Result<(), FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("sourceFaces"));
        };
        self.source_faces = faces;
        Ok(())
    }

    /// `targetFaces` (get, §3.3): null when unset.
    #[must_use]
    pub const fn target_faces(&self) -> Option<ReplaceFaceTarget> {
        self.target_faces
    }

    /// `targetFaces` (set, §3.3): a null target fails with code 3 (§24.7
    /// general rule — the modelled reading, CF-214).
    ///
    /// # Errors
    /// Code 3 for a null target.
    pub fn set_target_faces(
        &mut self,
        target: Option<ReplaceFaceTarget>,
    ) -> Result<(), FeatureError> {
        let Some(target) = target else {
            return Err(FeatureError::NullArgument("targetFaces"));
        };
        self.target_faces = Some(target);
        Ok(())
    }

    /// `isTangentChain` (get, §3.3).
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    /// `isTangentChain` (set, §3.3).
    pub const fn set_is_tangent_chain(&mut self, chain: bool) {
        self.is_tangent_chain = chain;
    }

    /// `targetBaseFeature` (get, §3.3): null when unset.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §3.3).
    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }
}

impl Default for ReplaceFaceFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

/// The stored ReplaceFace state (§6.3 state pattern): the source faces, the
/// target and the tangent-chain flag. No parameter roles (§21.2: the persisted
/// fields are the bound-faces data references and the tangent-propagation
/// flag).
#[derive(Clone, Debug)]
pub struct ReplaceFaceState {
    /// The source faces as given (§3.3).
    source_faces: Vec<FaceId>,
    /// The target as given (§3.3).
    target_faces: Option<ReplaceFaceTarget>,
    /// The persisted tangent-propagation flag (§21.2): the `isTangentChain`
    /// flag.
    is_tangent_chain: bool,
}

impl ReplaceFaceState {
    pub(crate) fn new(input: &ReplaceFaceFeatureInput) -> Self {
        Self {
            source_faces: input.source_faces.clone(),
            target_faces: input.target_faces,
            is_tangent_chain: input.is_tangent_chain,
        }
    }

    /// The stored source faces (§3.3). The feature exposes no getter for
    /// them (§3.3: they can only be set) — the state readback is the model's.
    #[must_use]
    pub fn source_faces(&self) -> &[FaceId] {
        &self.source_faces
    }

    /// The stored target (§3.3).
    #[must_use]
    pub const fn target_faces(&self) -> Option<ReplaceFaceTarget> {
        self.target_faces
    }

    /// The stored tangent-chain flag (§3.3).
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    pub(crate) fn set_source_faces(&mut self, faces: Vec<FaceId>) {
        self.source_faces = faces;
    }

    pub(crate) fn set_target_faces(&mut self, target: ReplaceFaceTarget) {
        self.target_faces = Some(target);
    }

    pub(crate) fn set_is_tangent_chain(&mut self, chain: bool) {
        self.is_tangent_chain = chain;
    }
}

// ---------------------------------------------------------------------------
// The collection view (§3.3)
// ---------------------------------------------------------------------------

/// The `ReplaceFaceFeatures` collection view (§3.3).
#[derive(Clone, Copy, Debug)]
pub struct ReplaceFaceFeatures<'a> {
    comp: &'a Component,
}

impl<'a> ReplaceFaceFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The ReplaceFace features in creation order (§3.3).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::ReplaceFace)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§3.3): index out of range → code 3 (§1.2).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index; code 2 for an empty slot.
    pub fn item(&self, index: usize) -> Result<ReplaceFaceFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(ReplaceFaceFeature::new(self.comp, id))
    }

    /// `count` (§3.3): the live ReplaceFace features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§3.3): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<ReplaceFaceFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(ReplaceFaceFeature::new(self.comp, id))
    }

    /// §3.3 `createInput(sourceFaces, isTangentChain, targetFaces)`: the three
    /// arguments fill the input.
    #[must_use]
    pub fn create_input(
        source_faces: Vec<FaceId>,
        is_tangent_chain: bool,
        target_faces: ReplaceFaceTarget,
    ) -> ReplaceFaceFeatureInput {
        let mut input = ReplaceFaceFeatureInput::new();
        input.source_faces = source_faces;
        input.is_tangent_chain = is_tangent_chain;
        input.target_faces = Some(target_faces);
        input
    }

    /// §3.3 `createInput` from the raw API: the null checks run in argument
    /// order — sourceFaces, then targetFaces (code 3 each, §24.7 general rule;
    /// the modelled readings, CF-214). The chain flag is a bool and cannot be
    /// null.
    ///
    /// # Errors
    /// Code 3 for a null source list, then for a null target.
    pub fn create_input_raw(
        source_faces: Option<Vec<FaceId>>,
        is_tangent_chain: bool,
        target_faces: Option<ReplaceFaceTarget>,
    ) -> Result<ReplaceFaceFeatureInput, FeatureError> {
        let Some(source_faces) = source_faces else {
            return Err(FeatureError::NullArgument("sourceFaces"));
        };
        let Some(target_faces) = target_faces else {
            return Err(FeatureError::NullArgument("targetFaces"));
        };
        Ok(ReplaceFaceFeatures::create_input(
            source_faces,
            is_tangent_chain,
            target_faces,
        ))
    }
}

/// §3.3 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// The creation error, recorded in the last-error sink. §3.3 documents no
/// `add` failure at this layer; the §1.4 target-base-feature check of the
/// creation helper is not modelled at add (the CF-20 precedent).
pub fn add_replace_face(
    comp: &mut Component,
    input: &ReplaceFaceFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_replace_face(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§3.3): no argument checks — the `createInput` path
/// enforces the explicit arguments, and the input itself carries whatever the
/// caller set. The family allocates **no** role parameters (§21.2: the
/// persisted replace-face fields are the bound-faces data references and
/// the tangent-propagation flag), and the state is stored on parametric designs
/// only.
fn create_replace_face(
    comp: &mut Component,
    input: &ReplaceFaceFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // §3.5: a surface-body target an active Remove has removed is absent
    // in the current timeline state (code 3).
    if let Some(ReplaceFaceTarget::SurfaceBody(body)) = input.target_faces() {
        comp.check_body_inputs([&body])?;
    }
    // The request executes. A direct design gets no timeline node (§3.1).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::ReplaceFace, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::ReplaceFace, &[])
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its state readbacks
    // return null.
    if comp.is_parametric_component() {
        let state = ReplaceFaceState::new(input);
        comp.set_replace_face_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§3.3)
// ---------------------------------------------------------------------------

/// The `ReplaceFaceFeature` readback surface (§3.3). The feature exposes **no**
/// getter for the source faces (§3.3: they can only be set) — the state
/// readback [`ReplaceFaceState::source_faces`] is the model's.
#[derive(Clone, Copy, Debug)]
pub struct ReplaceFaceFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> ReplaceFaceFeature<'a> {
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

    fn state(&self) -> Option<&'a ReplaceFaceState> {
        self.comp.replace_face_state(self.feature)
    }

    /// `targetFaces` (get, §3.3): the stored target; null for a direct feature
    /// (§6.3) or when unset. The getter runs no roll-back check (§21.1d lists
    /// only the setter).
    #[must_use]
    pub fn target_faces(&self) -> Option<ReplaceFaceTarget> {
        self.state().and_then(ReplaceFaceState::target_faces)
    }

    /// `isTangentChain` (get, §3.3): read-only (§25); the stored flag; null
    /// for a direct feature (§6.3).
    #[must_use]
    pub fn is_tangent_chain(&self) -> Option<bool> {
        self.state().map(ReplaceFaceState::is_tangent_chain)
    }

    // -----------------------------------------------------------------------
    // The gated setters (§21.1d): `setInputEntities`, `targetFaces`.
    // The argument checks run before the gate (§1.6 precedent).
    // -----------------------------------------------------------------------

    /// `setInputEntities(sourceFaces, isTangentChain)` (set [RB], §3.3): a
    /// null source list fails with code 3 first (§24.7 general rule — the
    /// modelled reading, CF-214), then the roll-back gate (code 3 when not
    /// editable), then the store. Returns true (§3.3).
    ///
    /// # Errors
    /// Code 3 for a null source list, then for a feature that cannot be edited
    /// (§1.6).
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        source_faces: Option<Vec<FaceId>>,
        is_tangent_chain: bool,
    ) -> Result<bool, FeatureError> {
        let Some(source_faces) = source_faces else {
            return Err(FeatureError::NullArgument("sourceFaces"));
        };
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.replace_face_state_mut(feature) {
            s.set_source_faces(source_faces);
            s.set_is_tangent_chain(is_tangent_chain);
        }
        Ok(true)
    }

    /// `targetFaces` (set [RB], §3.3): a null target fails with code 3 first
    /// (§24.7 general rule — the modelled reading, CF-214), then the roll-back
    /// gate (code 3 when not editable), then the store.
    ///
    /// # Errors
    /// Code 3 for a null target, then for a feature that cannot be edited
    /// (§1.6).
    pub fn set_target_faces(
        comp: &mut Component,
        feature: FeatureId,
        target: Option<ReplaceFaceTarget>,
    ) -> Result<(), FeatureError> {
        let Some(target) = target else {
            return Err(FeatureError::NullArgument("targetFaces"));
        };
        comp.rollback_state(feature).check()?;
        if let ReplaceFaceTarget::SurfaceBody(body) = target {
            comp.check_body_inputs([&body])?;
        }
        if let Some(s) = comp.replace_face_state_mut(feature) {
            s.set_target_faces(target);
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// §3.4 ReverseNormal
// ---------------------------------------------------------------------------

/// The stored ReverseNormal state (§6.3 state pattern): the surface bodies.
/// No parameter roles (§21.2: the persisted reverse-normal feature has none of
/// its own).
#[derive(Clone, Debug)]
pub struct ReverseNormalState {
    /// The surface bodies as given (§3.4): every face on each listed surface
    /// body is flipped (compute layer).
    surfaces: Vec<BodyId>,
}

impl ReverseNormalState {
    pub(crate) fn new(surfaces: &[BodyId]) -> Self {
        Self {
            surfaces: surfaces.to_vec(),
        }
    }

    /// `surfaces` (get, §3.4): the stored surface bodies.
    #[must_use]
    pub fn surfaces(&self) -> &[BodyId] {
        &self.surfaces
    }

    pub(crate) fn set_surfaces(&mut self, surfaces: Vec<BodyId>) {
        self.surfaces = surfaces;
    }
}

/// §3.4 `add(surfaces)`: the failed calls are recorded into the last-error
/// sink (§24) before they are returned. There is no input object (§3.4).
///
/// # Errors
/// Code 3 for a null collection (§3.4 RESOLVED). The per-item
/// checks — any item that is not a BRepBody or is a solid body fails `add`
/// with code 3 ("only surface bodies are allowed") before anything is created,
/// and nothing is silently skipped — run before creation in the original; the
/// body-kind part is enforced by the item type, and the solid-body rejection
/// is not modelled at this layer (CF-212).
pub fn add_reverse_normal(
    comp: &mut Component,
    surfaces: Option<Vec<BodyId>>,
) -> Result<FeatureId, FeatureError> {
    match create_reverse_normal(comp, surfaces.as_deref()) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§3.4): the null collection fails with code 3 before
/// anything is created (§3.4 RESOLVED). The family allocates **no** role
/// parameters (§21.2), and the state is stored on parametric designs only.
fn create_reverse_normal(
    comp: &mut Component,
    surfaces: Option<&[BodyId]>,
) -> Result<FeatureId, FeatureError> {
    // §3.4 RESOLVED: a null collection fails with code 3.
    let Some(surfaces) = surfaces else {
        return Err(FeatureError::NullArgument("surfaces"));
    };
    // §3.5: a surface an active Remove has removed is absent (code 3).
    comp.check_body_inputs(surfaces)?;

    // The request executes (the parametric or direct reverse-normal
    // request — compute layer). A direct design gets
    // no timeline node (§3.1). Unlike Move/Scale/OffsetFaces (§1.2 line 101),
    // the collection returns the feature on both design kinds.
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::ReverseNormal, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::ReverseNormal, &[])
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its state readbacks
    // return null.
    if comp.is_parametric_component() {
        let state = ReverseNormalState::new(surfaces);
        comp.set_reverse_normal_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The collection view (§3.4)
// ---------------------------------------------------------------------------

/// The `ReverseNormalFeatures` collection view (§3.4). There is no
/// `createInput` (§3.4: no input object).
#[derive(Clone, Copy, Debug)]
pub struct ReverseNormalFeatures<'a> {
    comp: &'a Component,
}

impl<'a> ReverseNormalFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The ReverseNormal features in creation order (§3.4).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::ReverseNormal)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§3.4): index out of range → code 3 (§1.2).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index; code 2 for an empty slot.
    pub fn item(&self, index: usize) -> Result<ReverseNormalFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(ReverseNormalFeature::new(self.comp, id))
    }

    /// `count` (§3.4): the live ReverseNormal features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§3.4): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<ReverseNormalFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(ReverseNormalFeature::new(self.comp, id))
    }
}

// ---------------------------------------------------------------------------
// The feature view (§3.4)
// ---------------------------------------------------------------------------

/// The `ReverseNormalFeature` readback surface (§3.4).
#[derive(Clone, Copy, Debug)]
pub struct ReverseNormalFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> ReverseNormalFeature<'a> {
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

    fn state(&self) -> Option<&'a ReverseNormalState> {
        self.comp.reverse_normal_state(self.feature)
    }

    /// `surfaces` (get, §3.4): the stored surface bodies; null for a direct
    /// feature (§6.3). The getter runs no roll-back check (§21.1d lists only
    /// the setter).
    #[must_use]
    pub fn surfaces(&self) -> Option<&'a [BodyId]> {
        self.state().map(ReverseNormalState::surfaces)
    }

    // -----------------------------------------------------------------------
    // The gated setter (§21.1d): `surfaces`. The argument check
    // runs before the gate (§1.6 precedent).
    // -----------------------------------------------------------------------

    /// `surfaces` (set [RB], §3.4): a null collection fails with code 3 first
    /// (§24.7 general rule — the modelled reading, CF-214), then the roll-back
    /// gate (code 3 when not editable), then the store.
    ///
    /// # Errors
    /// Code 3 for a null collection, then for a feature that cannot be edited
    /// (§1.6).
    pub fn set_surfaces(
        comp: &mut Component,
        feature: FeatureId,
        surfaces: Option<Vec<BodyId>>,
    ) -> Result<(), FeatureError> {
        let Some(surfaces) = surfaces else {
            return Err(FeatureError::NullArgument("surfaces"));
        };
        comp.rollback_state(feature).check()?;
        comp.check_body_inputs(&surfaces)?;
        if let Some(s) = comp.reverse_normal_state_mut(feature) {
            s.set_surfaces(surfaces);
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// §3.5 Remove
// ---------------------------------------------------------------------------

/// One `itemToRemove` value of a Remove (§3.5): exactly one solid or surface
/// body, or one component occurrence.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RemoveItem {
    /// A solid or surface body.
    Body(BodyId),
    /// A component occurrence.
    Occurrence(OccurrenceId),
}

/// The stored Remove state (§6.3 state pattern): the removed item. No
/// parameter roles (§21.2: the persisted delete-body and delete-instance
/// fields are data references and deletion records).
#[derive(Clone, Debug)]
pub struct RemoveState {
    /// The item to remove (§3.5).
    item: RemoveItem,
}

impl RemoveState {
    pub(crate) fn new(item: RemoveItem) -> Self {
        Self { item }
    }

    /// `itemToRemove` (get, §3.5): the stored item.
    #[must_use]
    pub const fn item(&self) -> &RemoveItem {
        &self.item
    }
}

/// §3.5 `add(itemToRemove)`: the failed calls are recorded into the
/// last-error sink (§24) before they are returned. There is no input object
/// (§3.5).
///
/// # Errors
/// Code 3 for a null item (§3.5 RESOLVED); code 3 always in a
/// direct-modeling design (Remove is not supported there, §3.5). The type
/// filter for non-body, non-occurrence items runs below the API layer (oracle
/// test, CF-213); the item type enforces the two
/// allowed kinds here.
pub fn add_remove(
    comp: &mut Component,
    item: Option<RemoveItem>,
) -> Result<FeatureId, FeatureError> {
    match create_remove(comp, item) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§3.5): the null item fails with code 3, and a
/// direct-modeling design **always** fails with code 3 (Remove is not
/// supported there) — both before anything is created (§3.5 RESOLVED). The
/// family allocates **no** role parameters (§21.2), and the state is stored
/// (Remove never reaches a direct design, so the §6.3 direct-feature branch
/// is unreachable here).
fn create_remove(
    comp: &mut Component,
    item: Option<RemoveItem>,
) -> Result<FeatureId, FeatureError> {
    // §3.5 RESOLVED: a null item fails with code 3.
    let Some(item) = item else {
        return Err(FeatureError::NullArgument("itemToRemove"));
    };
    // §3.5 RESOLVED: in a direct-modeling design `add` always fails with code 3.
    if !comp.is_parametric_component() {
        return Err(FeatureError::RequestFailed(
            "remove is not supported in a direct-modeling design (§3.5)",
        ));
    }
    // §3.5: an item an active Remove has already removed is absent in the
    // current timeline state, so it cannot be removed again (code 3).
    if comp.is_item_removed(item) {
        return Err(FeatureError::InvalidArgument("itemToRemove"));
    }

    // The request executes (the soft-delete request — compute layer). The
    // direct branch above is unreachable, so the feature is always parametric.
    // The settled §3.5 timeline effect is modelled on the component: the
    // removed body or occurrence is absent from the end of this node onward
    // and rolls back with it (`Component::is_item_removed`).
    let id = comp.add_feature_with_roles(FeatureClass::Remove, &[]);

    let state = RemoveState::new(item);
    comp.set_remove_state(id, state);

    Ok(id)
}

// ---------------------------------------------------------------------------
// The collection view (§3.5)
// ---------------------------------------------------------------------------

/// The `RemoveFeatures` collection view (§3.5). There is no `createInput`
/// (§3.5: no input object).
#[derive(Clone, Copy, Debug)]
pub struct RemoveFeatures<'a> {
    comp: &'a Component,
}

impl<'a> RemoveFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Remove features in creation order (§3.5).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Remove)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§3.5): index out of range → code 3 (§1.2).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index; code 2 for an empty slot.
    pub fn item(&self, index: usize) -> Result<RemoveFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(RemoveFeature::new(self.comp, id))
    }

    /// `count` (§3.5): the live Remove features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§3.5): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<RemoveFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(RemoveFeature::new(self.comp, id))
    }
}

// ---------------------------------------------------------------------------
// The feature view (§3.5)
// ---------------------------------------------------------------------------

/// The `RemoveFeature` readback surface (§3.5).
#[derive(Clone, Copy, Debug)]
pub struct RemoveFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> RemoveFeature<'a> {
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

    /// `itemToRemove` (get, §3.5): read-only (§25). §3.5's header says it
    /// needs rollTo to read, but §21.1d lists no member of this class, so no
    /// API-layer roll-back check runs (§21.1d rule: a member that is not
    /// listed runs no roll-back check at the API layer, whatever its header
    /// says). Remove never reaches a direct design, so the readback is null
    /// only for a deleted feature.
    #[must_use]
    pub fn item_to_remove(&self) -> Option<&'a RemoveItem> {
        self.comp.remove_state(self.feature).map(RemoveState::item)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;
    use crate::{Component, add_base_feature};

    fn face(id: u32) -> FaceId {
        FaceId::new(id)
    }

    fn body(id: u32) -> BodyId {
        BodyId::new(id)
    }

    // -----------------------------------------------------------------------
    // §3.1 MergeFaces
    // -----------------------------------------------------------------------

    #[test]
    fn merge_faces_input_defaults_and_factories() {
        // §3.1: no settled constructor defaults beyond the createInput
        // arguments; isChainSelection defaults false, creationOccurrence null.
        let input = MergeFacesFeatureInput::new();
        assert!(input.input_faces().is_empty());
        assert!(!input.is_chain_selection());
        assert!(input.creation_occurrence().is_none());

        // The typed factory fills the input.
        let input = MergeFacesFeatures::create_input(vec![face(1), face(2)], true);
        assert_eq!(input.input_faces(), &[face(1), face(2)]);
        assert!(input.is_chain_selection());

        // §3.1 RESOLVED: a null face array fails createInput with code 3.
        let err = MergeFacesFeatures::create_input_raw(None, false).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("inputFaces")));
        let input = MergeFacesFeatures::create_input_raw(Some(vec![face(3)]), false).unwrap();
        assert_eq!(input.input_faces(), &[face(3)]);

        // The RW setters.
        let mut input = MergeFacesFeatureInput::new();
        input.set_input_faces(Some(vec![face(4)])).unwrap();
        assert_eq!(input.input_faces(), &[face(4)]);
        let err = input.set_input_faces(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        input.set_is_chain_selection(true);
        assert!(input.is_chain_selection());
    }

    #[test]
    fn merge_faces_add_direct_succeeds_and_parametric_fails() {
        // §3.1: in the direct-modeling environment the request runs and `add`
        // returns true; outside it, `add` returns false with code 2 (generic
        // internal-validation description).
        let mut direct = Component::new_direct();
        let input = MergeFacesFeatures::create_input(vec![face(1)], false);
        assert!(add_merge_faces(&mut direct, Some(&input)).unwrap());

        // A parametric design outside base-feature edit fails with code 2.
        let mut comp = Component::new();
        let err = add_merge_faces(&mut comp, Some(&input)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

        // §3.1 RESOLVED: a null input fails with code 3.
        let err = add_merge_faces(&mut direct, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn merge_faces_base_feature_edit_admits_the_merge() {
        // §3.1/§22.1 line 2026: direct-mode eligibility while editing a base
        // feature is confirmed — a parametric design with a base feature in
        // edit mode passes the environment probe.
        let mut comp = Component::new();
        let base = add_base_feature(&mut comp).unwrap();
        let input = MergeFacesFeatures::create_input(vec![face(1)], false);

        // Outside edit: code 2.
        assert_eq!(
            add_merge_faces(&mut comp, Some(&input)).unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );

        // In edit: the merge runs.
        assert!(crate::base_feature::BaseFeature::start_edit(
            &mut comp, base
        ));
        assert!(add_merge_faces(&mut comp, Some(&input)).unwrap());
        assert!(crate::base_feature::BaseFeature::finish_edit(
            &mut comp, base
        ));

        // Back outside edit: code 2 again.
        assert_eq!(
            add_merge_faces(&mut comp, Some(&input)).unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn merge_faces_refuses_a_creation_occurrence_a_remove_has_removed() {
        // §3.5: a creation occurrence an active Remove has removed is absent
        // in the current timeline state, so the merge refuses it (code 3,
        // recorded); a live occurrence is still accepted.
        let mut comp = Component::new();
        let gone = comp.allocate_occurrence();
        let live = comp.allocate_occurrence();
        add_remove(&mut comp, Some(RemoveItem::Occurrence(gone))).unwrap();
        let base = add_base_feature(&mut comp).unwrap();
        assert!(crate::base_feature::BaseFeature::start_edit(
            &mut comp, base
        ));
        let mut input = MergeFacesFeatures::create_input(vec![face(1)], false);
        input.set_creation_occurrence(Some(gone));
        crate::error::clear_last_error();
        let err = add_merge_faces(&mut comp, Some(&input)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            crate::error::get_last_error().code(),
            FeatureErrorCode::BadApiCallError
        );
        input.set_creation_occurrence(Some(live));
        assert!(add_merge_faces(&mut comp, Some(&input)).unwrap());
    }

    // -----------------------------------------------------------------------
    // §3.2 OffsetFaces
    // -----------------------------------------------------------------------

    #[test]
    fn offset_faces_feature_class_surface() {
        assert_eq!(FeatureClass::OffsetFaces.index(), 43);
        assert_eq!(FeatureClass::COUNT, 49);
        assert_eq!(
            FeatureClass::OffsetFaces.class_type(),
            "adsk::fusion::OffsetFacesFeature"
        );
        // CF-209: the provisional default-name key (Revolve precedent).
        assert_eq!(
            FeatureClass::OffsetFaces.default_name_key(),
            "FeatureOffsetFaces"
        );
        assert!(FeatureClass::OffsetFaces.is_proxyable());
        // The confirmed role is allocated by the add path, not by
        // `initial_parameter_roles` (§24.6 has no row for the family).
        assert!(
            FeatureClass::OffsetFaces
                .initial_parameter_roles()
                .is_empty()
        );
    }

    #[test]
    fn offset_faces_input_defaults_and_factories() {
        let input = OffsetFacesFeatureInput::new();
        assert!(input.faces().is_empty());
        assert!(input.distance().is_none());
        assert!(input.target_base_feature().is_none());

        // The typed factory fills faces and distance.
        let input = OffsetFacesFeatures::create_input(vec![face(1)], ValueInput::Real(2.0));
        assert_eq!(input.faces(), &[face(1)]);
        assert_eq!(input.distance(), Some(&ValueInput::Real(2.0)));

        // The raw factory: null checks in argument order (faces, then
        // distance — the modelled readings, CF-214).
        let err =
            OffsetFacesFeatures::create_input_raw(None, Some(ValueInput::Real(1.0))).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("faces")));
        let err = OffsetFacesFeatures::create_input_raw(Some(vec![face(2)]), None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("distance")));
        let input =
            OffsetFacesFeatures::create_input_raw(Some(vec![face(2)]), Some(ValueInput::Real(1.5)))
                .unwrap();
        assert_eq!(input.faces(), &[face(2)]);

        // The RW setters reject nulls with code 3.
        let mut input = OffsetFacesFeatureInput::new();
        assert!(matches!(
            input.set_faces(None).unwrap_err(),
            FeatureError::NullArgument("faces")
        ));
        assert!(matches!(
            input.set_distance(None).unwrap_err(),
            FeatureError::NullArgument("distance")
        ));
    }

    #[test]
    fn offset_faces_add_allocates_the_role_parameter() {
        let mut comp = Component::new();
        let input =
            OffsetFacesFeatures::create_input(vec![face(1), face(2)], ValueInput::Real(3.0));
        let id = add_offset_faces(&mut comp, &input).unwrap();

        // The feature carries the confirmed `rParamDistance` role
        // (§21.2) and resolves on the parametric design.
        let view = OffsetFacesFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.id(), id);
        assert!(view.distance().is_some());
        assert_eq!(view.distance().map(|p| p.role()), Some("rParamDistance"));

        // The state stores the input faces (parametric design).
        assert_eq!(view.input_faces(), Some(&[face(1), face(2)][..]));

        // The collection shape: count and itemByName.
        assert_eq!(OffsetFacesFeatures::new(&comp).count(), 1);
        let name = comp.feature(id).unwrap().name().to_owned();
        assert!(
            OffsetFacesFeatures::new(&comp)
                .item_by_name(&name)
                .is_some()
        );
        assert!(
            OffsetFacesFeatures::new(&comp)
                .item_by_name("nope")
                .is_none()
        );
    }

    #[test]
    fn offset_faces_add_direct_has_no_state() {
        // §1.2 line 101: a direct design returns null even when the offset
        // succeeds — the model returns the feature view (CF-210); the state
        // readbacks return null (§6.3).
        let mut comp = Component::new_direct();
        let input = OffsetFacesFeatures::create_input(vec![face(1)], ValueInput::Real(1.0));
        let id = add_offset_faces(&mut comp, &input).unwrap();
        assert!(comp.feature(id).is_some());
        let view = OffsetFacesFeatures::new(&comp).item(0).unwrap();
        assert!(view.input_faces().is_none());
        // The distance role parameter exists on both design kinds.
        assert!(view.distance().is_some());
    }

    #[test]
    fn offset_faces_set_input_faces_is_gated() {
        let mut comp = Component::new();
        let input = OffsetFacesFeatures::create_input(vec![face(1)], ValueInput::Real(1.0));
        let id = add_offset_faces(&mut comp, &input).unwrap();

        // Not rolled to the feature: the gate fails with code 3.
        let err =
            OffsetFacesFeature::set_input_faces(&mut comp, id, Some(vec![face(9)])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // The null check runs before the gate (§1.6 precedent).
        let err = OffsetFacesFeature::set_input_faces(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("inputFaces")));

        // Roll the marker to the feature: the setter stores.
        comp.roll_to(id).unwrap();
        OffsetFacesFeature::set_input_faces(&mut comp, id, Some(vec![face(9)])).unwrap();
        assert_eq!(
            OffsetFacesFeatures::new(&comp)
                .item(0)
                .unwrap()
                .input_faces(),
            Some(&[face(9)][..])
        );
    }

    // -----------------------------------------------------------------------
    // §3.3 ReplaceFace
    // -----------------------------------------------------------------------

    #[test]
    fn replace_face_feature_class_surface() {
        assert_eq!(FeatureClass::ReplaceFace.index(), 44);
        assert_eq!(
            FeatureClass::ReplaceFace.class_type(),
            "adsk::fusion::ReplaceFaceFeature"
        );
        // CF-209: the provisional default-name key (Revolve precedent).
        assert_eq!(
            FeatureClass::ReplaceFace.default_name_key(),
            "FeatureReplaceFace"
        );
        assert!(FeatureClass::ReplaceFace.is_proxyable());
        assert!(
            FeatureClass::ReplaceFace
                .initial_parameter_roles()
                .is_empty()
        );
    }

    #[test]
    fn replace_face_input_defaults_and_factories() {
        // §3.3: isTangentChain defaults true on the input object.
        let input = ReplaceFaceFeatureInput::new();
        assert!(input.source_faces().is_empty());
        assert!(input.target_faces().is_none());
        assert!(input.is_tangent_chain());
        assert!(input.target_base_feature().is_none());

        // The typed factory fills the input.
        let input = ReplaceFaceFeatures::create_input(
            vec![face(1)],
            false,
            ReplaceFaceTarget::Face(face(2)),
        );
        assert_eq!(input.source_faces(), &[face(1)]);
        assert!(!input.is_tangent_chain());
        assert_eq!(input.target_faces(), Some(ReplaceFaceTarget::Face(face(2))));

        // The raw factory: null checks in argument order (sourceFaces, then
        // targetFaces — the modelled readings, CF-214).
        let err = ReplaceFaceFeatures::create_input_raw(
            None,
            true,
            Some(ReplaceFaceTarget::SurfaceBody(body(1))),
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("sourceFaces")));
        let err =
            ReplaceFaceFeatures::create_input_raw(Some(vec![face(1)]), true, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("targetFaces")));

        // The RW setters reject nulls with code 3.
        let mut input = ReplaceFaceFeatureInput::new();
        assert!(matches!(
            input.set_source_faces(None).unwrap_err(),
            FeatureError::NullArgument("sourceFaces")
        ));
        assert!(matches!(
            input.set_target_faces(None).unwrap_err(),
            FeatureError::NullArgument("targetFaces")
        ));
    }

    #[test]
    fn replace_face_add_and_gated_setters() {
        let mut comp = Component::new();
        let input = ReplaceFaceFeatures::create_input(
            vec![face(1)],
            true,
            ReplaceFaceTarget::Face(face(2)),
        );
        let id = add_replace_face(&mut comp, &input).unwrap();

        // The feature stores the input; the read-only isTangentChain resolves.
        let view = ReplaceFaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.id(), id);
        assert_eq!(view.is_tangent_chain(), Some(true));
        assert_eq!(view.target_faces(), Some(ReplaceFaceTarget::Face(face(2))));
        // §3.3: the feature exposes no source-faces getter — the model's state
        // readback carries them.
        assert_eq!(
            comp.replace_face_state(id).unwrap().source_faces(),
            &[face(1)]
        );

        // Not rolled to the feature: both gated setters fail with code 3.
        let err = ReplaceFaceFeature::set_input_entities(&mut comp, id, Some(vec![face(3)]), false)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = ReplaceFaceFeature::set_target_faces(
            &mut comp,
            id,
            Some(ReplaceFaceTarget::SurfaceBody(body(1))),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // The null checks run before the gate (§1.6 precedent).
        let err = ReplaceFaceFeature::set_input_entities(&mut comp, id, None, false).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("sourceFaces")));
        let err = ReplaceFaceFeature::set_target_faces(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("targetFaces")));

        // Roll the marker to the feature: the setters store.
        comp.roll_to(id).unwrap();
        assert!(
            ReplaceFaceFeature::set_input_entities(&mut comp, id, Some(vec![face(3)]), false)
                .unwrap()
        );
        assert_eq!(
            ReplaceFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .is_tangent_chain(),
            Some(false)
        );
        ReplaceFaceFeature::set_target_faces(
            &mut comp,
            id,
            Some(ReplaceFaceTarget::ConstructionPlane(PlaneId::new(4))),
        )
        .unwrap();
        assert_eq!(
            ReplaceFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .target_faces(),
            Some(ReplaceFaceTarget::ConstructionPlane(PlaneId::new(4)))
        );
    }

    // -----------------------------------------------------------------------
    // §3.4 ReverseNormal
    // -----------------------------------------------------------------------

    #[test]
    fn reverse_normal_feature_class_surface() {
        assert_eq!(FeatureClass::ReverseNormal.index(), 45);
        assert_eq!(
            FeatureClass::ReverseNormal.class_type(),
            "adsk::fusion::ReverseNormalFeature"
        );
        // CF-209: the provisional default-name key (Revolve precedent).
        assert_eq!(
            FeatureClass::ReverseNormal.default_name_key(),
            "FeatureReverseNormal"
        );
        assert!(FeatureClass::ReverseNormal.is_proxyable());
        assert!(
            FeatureClass::ReverseNormal
                .initial_parameter_roles()
                .is_empty()
        );
    }

    #[test]
    fn reverse_normal_add_null_fails_and_items_store() {
        let mut comp = Component::new();

        // §3.4 RESOLVED: a null collection fails with code 3.
        let err = add_reverse_normal(&mut comp, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("surfaces")));

        // The items store as given (the solid-body rejection is not modelled,
        // CF-212); nothing is silently skipped.
        let id = add_reverse_normal(&mut comp, Some(vec![body(1), body(2)])).unwrap();
        let view = ReverseNormalFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.id(), id);
        assert_eq!(view.surfaces(), Some(&[body(1), body(2)][..]));
        assert_eq!(ReverseNormalFeatures::new(&comp).count(), 1);
    }

    #[test]
    fn reverse_normal_set_surfaces_is_gated() {
        let mut comp = Component::new();
        let id = add_reverse_normal(&mut comp, Some(vec![body(1)])).unwrap();

        // Not rolled to the feature: the gate fails with code 3.
        let err =
            ReverseNormalFeature::set_surfaces(&mut comp, id, Some(vec![body(5)])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // The null check runs before the gate (§1.6 precedent).
        let err = ReverseNormalFeature::set_surfaces(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("surfaces")));

        // Roll the marker to the feature: the setter stores.
        comp.roll_to(id).unwrap();
        ReverseNormalFeature::set_surfaces(&mut comp, id, Some(vec![body(5)])).unwrap();
        assert_eq!(
            ReverseNormalFeatures::new(&comp)
                .item(0)
                .unwrap()
                .surfaces(),
            Some(&[body(5)][..])
        );
    }

    // -----------------------------------------------------------------------
    // §3.5 Remove
    // -----------------------------------------------------------------------

    #[test]
    fn remove_feature_class_surface() {
        assert_eq!(FeatureClass::Remove.index(), 46);
        assert_eq!(
            FeatureClass::Remove.class_type(),
            "adsk::fusion::RemoveFeature"
        );
        // CF-209: the provisional default-name key (Revolve precedent).
        assert_eq!(FeatureClass::Remove.default_name_key(), "FeatureRemove");
        assert!(FeatureClass::Remove.is_proxyable());
        assert!(FeatureClass::Remove.initial_parameter_roles().is_empty());
    }

    #[test]
    fn remove_add_null_and_direct_fail_with_code_3() {
        // §3.5 RESOLVED: a null item fails with code 3.
        let mut comp = Component::new();
        let err = add_remove(&mut comp, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("itemToRemove")));

        // §3.5 RESOLVED: in a direct-modeling design `add` always fails with
        // code 3 (Remove is not supported there).
        let mut direct = Component::new_direct();
        let err = add_remove(&mut direct, Some(RemoveItem::Body(body(1)))).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn remove_add_stores_the_item_and_readback_is_ungated() {
        let mut comp = Component::new();
        let occ = comp.allocate_occurrence();
        let id = add_remove(&mut comp, Some(RemoveItem::Occurrence(occ))).unwrap();

        // The feature stores the item; the read-only readback runs no
        // API-layer roll-back check (§21.1d lists no member of this class).
        let view = RemoveFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.id(), id);
        assert_eq!(view.item_to_remove(), Some(&RemoveItem::Occurrence(occ)));

        // The body path stores too.
        let id2 = add_remove(&mut comp, Some(RemoveItem::Body(body(3)))).unwrap();
        assert_eq!(comp.feature(id2).unwrap().class(), FeatureClass::Remove);
        assert_eq!(
            RemoveFeatures::new(&comp).item(1).unwrap().item_to_remove(),
            Some(&RemoveItem::Body(body(3)))
        );
        assert_eq!(RemoveFeatures::new(&comp).count(), 2);
    }

    #[test]
    fn remove_delete_me_clears_the_state() {
        let mut comp = Component::new();
        let id = add_remove(&mut comp, Some(RemoveItem::Body(body(1)))).unwrap();
        assert!(comp.delete_me(id).unwrap());
        assert!(comp.remove_state(id).is_none());
        assert_eq!(RemoveFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn remove_timeline_effect_hides_and_restores_the_item() {
        let mut comp = Component::new();
        let occ = comp.allocate_occurrence();
        let body_item = RemoveItem::Body(body(7));
        let id = add_remove(&mut comp, Some(RemoveItem::Occurrence(occ))).unwrap();
        let id2 = add_remove(&mut comp, Some(body_item)).unwrap();

        // No rollback is active (the marker sits at the end): both nodes are
        // active, so both items are absent from the end of their Remove nodes
        // onward (§3.5). An item no Remove targets stays visible.
        assert!(comp.is_item_removed(RemoveItem::Occurrence(occ)));
        assert!(comp.is_item_removed(body_item));
        assert!(!comp.is_item_removed(RemoveItem::Body(body(8))));

        // Rolling back before the second Remove restores its item; the first
        // node is still ahead of the marker, so its item stays removed.
        comp.roll_to(id2).unwrap();
        assert!(comp.is_item_removed(RemoveItem::Occurrence(occ)));
        assert!(!comp.is_item_removed(body_item));

        // Rolling back before the first Remove restores both items (the second
        // node now sits behind the marker).
        comp.roll_to(id).unwrap();
        assert!(!comp.is_item_removed(RemoveItem::Occurrence(occ)));
        assert!(!comp.is_item_removed(body_item));

        // A marker before every node (node 0) leaves the whole timeline
        // rolled back: nothing is removed.
        comp.set_timeline_marker(Some(0));
        assert!(!comp.is_item_removed(RemoveItem::Occurrence(occ)));
        assert!(!comp.is_item_removed(body_item));
    }

    #[test]
    fn suppressed_remove_removes_nothing() {
        let mut comp = Component::new();
        let id = add_remove(&mut comp, Some(RemoveItem::Body(body(1)))).unwrap();
        assert!(comp.is_item_removed(RemoveItem::Body(body(1))));

        // A suppressed Remove is excluded from compute (§3.1): its item stays.
        comp.set_suppressed(id, true).unwrap();
        assert!(!comp.is_item_removed(RemoveItem::Body(body(1))));

        comp.set_suppressed(id, false).unwrap();
        assert!(comp.is_item_removed(RemoveItem::Body(body(1))));
    }

    #[test]
    fn deleted_remove_restores_its_item() {
        let mut comp = Component::new();
        let id = add_remove(&mut comp, Some(RemoveItem::Body(body(2)))).unwrap();
        assert!(comp.is_item_removed(RemoveItem::Body(body(2))));
        assert!(comp.delete_me(id).unwrap());
        assert!(!comp.is_item_removed(RemoveItem::Body(body(2))));
    }

    #[test]
    fn remove_predicate_applies_to_body_and_occurrence_resolution() {
        let mut comp = Component::new();
        let occ = comp.allocate_occurrence();
        let other_occ = comp.allocate_occurrence();
        let body_item = body(7);
        comp.register_body(body_item);
        comp.register_body(body(8));
        let id = add_remove(&mut comp, Some(RemoveItem::Occurrence(occ))).unwrap();
        let id2 = add_remove(&mut comp, Some(RemoveItem::Body(body_item))).unwrap();

        // No rollback is active: both Remove nodes are active, so both items
        // are absent from resolution (§3.5). Untargeted items stay visible.
        assert_eq!(comp.resolve_body(body_item), None);
        assert_eq!(comp.resolve_occurrence(occ), None);
        assert_eq!(comp.resolve_body(body(8)), Some(body(8)));
        assert_eq!(comp.resolve_occurrence(other_occ), Some(other_occ));

        // The ownership scope: a body this component never registered (foreign
        // or never allocated) does not resolve, and neither does one the
        // topology layer has unregistered (deleted).
        assert_eq!(comp.resolve_body(body(9)), None);
        comp.register_body(body(10));
        assert_eq!(comp.resolve_body(body(10)), Some(body(10)));
        assert!(comp.unregister_body(body(10)));
        assert_eq!(comp.resolve_body(body(10)), None);

        // A foreign or unallocated occurrence never resolves (§1.3 scope),
        // removed or not.
        let mut foreign = Component::new();
        let foreign_occ = foreign.allocate_occurrence();
        assert_eq!(comp.resolve_occurrence(foreign_occ), None);
        assert_eq!(
            comp.resolve_occurrence(OccurrenceId::new(comp.id(), 99)),
            None
        );

        // Rolling back before the second Remove restores its body; the first
        // node is still active, so its occurrence stays removed.
        comp.roll_to(id2).unwrap();
        assert_eq!(comp.resolve_body(body_item), Some(body_item));
        assert_eq!(comp.resolve_occurrence(occ), None);

        // Rolling back before the first Remove restores both items.
        comp.roll_to(id).unwrap();
        assert_eq!(comp.resolve_body(body_item), Some(body_item));
        assert_eq!(comp.resolve_occurrence(occ), Some(occ));

        // A suppressed Remove removes nothing: its occurrence resolves again
        // even with no rollback active.
        comp.set_timeline_marker(None);
        comp.set_suppressed(id, true).unwrap();
        assert_eq!(comp.resolve_occurrence(occ), Some(occ));
    }

    #[test]
    fn occurrence_enumeration_hides_removed_occurrences_across_rollback() {
        let mut comp = Component::new();
        let first = comp.allocate_occurrence();
        let second = comp.allocate_occurrence();
        let id = add_remove(&mut comp, Some(RemoveItem::Occurrence(second))).unwrap();

        // No rollback: the removed occurrence is absent from the enumeration
        // (§3.5); allocation order is kept.
        assert_eq!(comp.live_occurrences().collect::<Vec<_>>(), vec![first]);

        // Suppressing the Remove removes nothing: the occurrence stays.
        comp.set_suppressed(id, true).unwrap();
        assert_eq!(
            comp.live_occurrences().collect::<Vec<_>>(),
            vec![first, second]
        );
        comp.set_suppressed(id, false).unwrap();
        assert_eq!(comp.live_occurrences().collect::<Vec<_>>(), vec![first]);

        // Rolling back before the Remove restores it to the enumeration.
        comp.roll_to(id).unwrap();
        assert_eq!(
            comp.live_occurrences().collect::<Vec<_>>(),
            vec![first, second]
        );
    }

    #[test]
    fn proxy_creation_refuses_an_occurrence_a_remove_has_removed() {
        // §3.5 + §1.3: createForAssemblyContext resolves the occurrence in the
        // current timeline state. While a Remove of it is active the
        // occurrence is absent (code 3, no proxy); rolled back before the
        // Remove it is present again and the proxy is made.
        let mut comp = Component::new();
        let occ = comp.allocate_occurrence();
        let feature = add_remove(&mut comp, Some(RemoveItem::Body(body(40)))).unwrap();
        let remove = add_remove(&mut comp, Some(RemoveItem::Occurrence(occ))).unwrap();
        let err = comp.create_for_assembly_context(feature, occ).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(comp.feature(feature).unwrap().is_native());

        comp.roll_to(remove).unwrap();
        assert!(matches!(
            comp.create_for_assembly_context(feature, occ).unwrap(),
            crate::assembly::ProxyResult::Proxy(_)
        ));
    }

    #[test]
    fn body_inputs_refuse_a_body_a_remove_has_removed() {
        // §3.5: a removed body is absent from the end of its Remove onward,
        // so the body-taking direct-edit inputs refuse it (code 3) — at add
        // and at the gated setters — and Remove refuses removing it again.
        // Rolled back before the Remove, the body is consumable again.
        let mut comp = Component::new();
        let gone = body(41);
        let remove = add_remove(&mut comp, Some(RemoveItem::Body(gone))).unwrap();

        let err = add_reverse_normal(&mut comp, Some(vec![body(42), gone])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let input = ReplaceFaceFeatures::create_input(
            vec![face(1)],
            false,
            ReplaceFaceTarget::SurfaceBody(gone),
        );
        let err = add_replace_face(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = add_remove(&mut comp, Some(RemoveItem::Body(gone))).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // The gated setters refuse it on a feature that passes the gate.
        let normal = add_reverse_normal(&mut comp, Some(vec![body(42)])).unwrap();
        let replace = add_replace_face(
            &mut comp,
            &ReplaceFaceFeatures::create_input(
                vec![face(1)],
                false,
                ReplaceFaceTarget::SurfaceBody(body(42)),
            ),
        )
        .unwrap();
        comp.roll_to(normal).unwrap();
        // The marker now sits before `normal`, after the Remove: still gone.
        let err =
            ReverseNormalFeature::set_surfaces(&mut comp, normal, Some(vec![gone])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(replace).unwrap();
        let err = ReplaceFaceFeature::set_target_faces(
            &mut comp,
            replace,
            Some(ReplaceFaceTarget::SurfaceBody(gone)),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // Rolled back before the Remove, the body is present again.
        comp.roll_to(remove).unwrap();
        assert!(add_reverse_normal(&mut comp, Some(vec![gone])).is_ok());
    }
}
