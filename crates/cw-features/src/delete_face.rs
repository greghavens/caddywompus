//! The delete face feature family (A–L §20): the `DeleteFaceFeatures`
//! collection and the `DeleteFaceFeature` readback surface, modelled on the
//! settled §20 ground truth.
//!
//! Settled facts modelled here:
//! - §20: **there is no input object.** The collection methods are `item`,
//!   `itemByName`, `count` and `add(facesToDelete: Base) ->
//!   DeleteFaceFeature`; `facesToDelete` is one BRepFace or an
//!   ObjectCollection of BRepFaces. The model takes the faces as a plain
//!   `Vec<FaceId>`: the single-face form is the one-element list, and the
//!   `deletedFaces` readback is a face list either way, so the two API forms
//!   are observationally identical at this layer (the same modelling choice
//!   as the surface delete face family, M-Z §11.2).
//! - §20 behaviour (kernel semantics, doc-only): the feature removes the
//!   faces and then **heals** the body by extending or filling the
//!   neighbouring faces — a solid stays solid; when healing is impossible the
//!   operation fails (`add` returns null, §20). Contrast
//!   `SurfaceDeleteFaceFeature` (M-Z §11.2), which removes any face with no
//!   healing. The modeling layer is the delete-face feature record (§24.2,
//!   computed by the kernel's healing delete); a failed heal
//!   gives the health key `DELETE_FACES_FAILED_TO_FILL_GAP` (§24.5). Healing
//!   is geometry: the API-layer model cannot evaluate it, so the "null when
//!   healing fails" contract and the setter failure contract are compute-layer
//!   behaviour and are not modelled here (CF-162; the compute wiring is a
//!   separate scope item).
//! - §20 `DeleteFaceFeature` (§28): `deletedFaces` (BRepFace[], get/set
//!   **[RB]**), `nativeObject`, `createForAssemblyContext`.
//! - §1.6 gates both sides of `deletedFaces`: the getter is on the settled
//!   gated-getter list ("`DeleteFaceFeature.deletedFaces`" — the readers of
//!   the input-entity lists check `isRolledBack` directly and fail with code
//!   3 when it is false), and the setter carries the §20 **[RB]** mark, so
//!   it runs the shared roll-back gate (§1.6: nearly every setter on an
//!   existing feature is gated; the gate runs before any request is built).
//!   This is the opposite of the surface delete face family, whose §21.1d
//!   preamble leaves its `deletedFaces` setter ungated (M-Z CF-157).
//! - §24.7 lists no class-specific failure for `DeleteFaceFeatures` /
//!   `DeleteFaceFeature` beyond the general rules (the null `itemByName`
//!   name and the null `createForAssemblyContext` occurrence): `add` has no
//!   documented argument check — the only failure path §20 states is the
//!   healing failure, which is compute-layer (CF-162). The Rust signature
//!   makes a null argument inexpressible, as in the other families.
//! - No role parameters: §24.6 lists no roles for the family and §24.2 gives
//!   the compute step with no persisted fields of
//!   its own listed; the family allocates no parameters at `add`.
//! - The default-name key `FeatureDeleteFace` is **settled**, not provisional
//!   (§23.3 bold row; U-NM1 observed the creation reading it
//!   directly). The localized display string stays provisional under the
//!   existing CF-10 (only `Extrude1` is confirmed).
//! - §11.2-style empty-list rule: §20 states **no** rule for an empty face
//!   list; the model accepts one at `add` (CF-161, following the surface
//!   delete face precedent CF-158). §26 flags duplicate and invalid list
//!   members as a harness case; no documented dedup rule exists, so the
//!   model stores the list verbatim.
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in
//! `UNCERTAIN.md`): the empty face list at `add` (CF-161) and the
//! unmodelled heal-failure contracts (CF-162).

use cw_topology::FaceId;

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::feature::{Feature, FeatureClass, FeatureId};

// ---------------------------------------------------------------------------
// The feature state (§6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric delete face feature (A–L §20).
/// Direct features carry no state (§6.3): their state readbacks return null.
///
/// The family allocates no role parameters (§24.6 has no row for it), so
/// `param_ids` is always empty; the field exists for the uniform state shape.
#[derive(Clone, Debug)]
pub struct DeleteFaceState {
    deleted_faces: Vec<FaceId>,
    /// Always empty (§24.6: no role parameters for the family).
    param_ids: Vec<crate::parameter::ParamId>,
    /// The bodies at the feature's timeline position.
    inputs: crate::body_ops::InputSnapshot,
}

impl DeleteFaceState {
    fn new(deleted_faces: &[FaceId]) -> Self {
        Self {
            deleted_faces: deleted_faces.to_vec(),
            param_ids: Vec::new(),
            inputs: crate::body_ops::InputSnapshot::default(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation; always
    /// empty for this family — §24.6).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The deleted faces (§20).
    #[must_use]
    pub fn deleted_faces(&self) -> &[FaceId] {
        &self.deleted_faces
    }

    /// The `deletedFaces` storage (the gated setter path).
    pub fn set_deleted_faces(&mut self, faces: Vec<FaceId>) {
        self.deleted_faces = faces;
    }
}

// ---------------------------------------------------------------------------
// The collection (§20)
// ---------------------------------------------------------------------------

/// The `DeleteFaceFeatures` collection view (§20): `item`, `count`,
/// `itemByName`, `add`. There is no `createInput` — the family has no input
/// object (§1.2 "differ" table).
#[derive(Clone, Copy, Debug)]
pub struct DeleteFaceFeatures<'a> {
    comp: &'a Component,
}

impl<'a> DeleteFaceFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The DeleteFace features in creation order (§1.2, U-GEN1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::DeleteFace)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§20): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<DeleteFaceFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(DeleteFaceFeature::new(self.comp, id))
    }

    /// `count` (§20): the live DeleteFace features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§20): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<DeleteFaceFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(DeleteFaceFeature::new(self.comp, id))
    }

    /// §20 `add(facesToDelete)`: creates the feature. See
    /// [`add_delete_face`].
    ///
    /// # Errors
    /// As [`add_delete_face`].
    pub fn add(
        comp: &mut Component,
        faces: Vec<FaceId>,
    ) -> Result<Option<FeatureId>, FeatureError> {
        add_delete_face(comp, faces)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§20)
// ---------------------------------------------------------------------------

/// `add(facesToDelete)`: deletes the faces and heals the gap. With no faces
/// nothing is made and the result is `None` with no error. A gap that cannot
/// be healed is reported as the feature's health when it computes.
///
/// # Errors
/// Code 2 when the new feature is not live.
pub fn add_delete_face(
    comp: &mut Component,
    faces: Vec<FaceId>,
) -> Result<Option<FeatureId>, FeatureError> {
    if faces.is_empty() {
        return Ok(None);
    }
    let result = create_delete_face(comp, &faces);
    if let Err(err) = &result {
        record_feature_error(err);
    }
    result.map(Some)
}

/// The feature creation (§20): no argument checks — the faces go straight
/// into the state. The family allocates **no** role parameters (§24.6 has no
/// row for it), and the state is stored on parametric designs only (the §6.3
/// state pattern): a direct feature has no timeline object, so its state
/// readbacks return null.
fn create_delete_face(comp: &mut Component, faces: &[FaceId]) -> Result<FeatureId, FeatureError> {
    // The delete runs as part of the creation: a gap that cannot be healed
    // fails the add (code 3) and leaves no feature behind.
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let planned = plan_delete_face(&inputs, faces).map_err(|err| match err {
        crate::heal::HealError::CannotFill => comp.compute_failed(
            FeatureClass::DeleteFace,
            "DELETE_FACES_FAILED_TO_FILL_GAP",
            CANNOT_FILL,
        ),
        crate::heal::HealError::Kernel(e) => e,
    })?;

    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::DeleteFace, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::DeleteFace, &[])
    };

    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh delete face feature is not live",
                ));
            }
        };
        let mut state = DeleteFaceState::new(faces);
        state.set_param_ids(param_ids);
        state.inputs = inputs;
        comp.set_delete_face_state(id, state);
    }
    if let Some(outcome) = planned {
        crate::body_ops::apply_outcome(
            comp,
            id,
            outcome,
            crate::feature::FeatureHealthState::HealthyFeatureHealthState,
            String::new(),
        )?;
    }

    Ok(id)
}

/// The text of a delete whose gap cannot be healed.
const CANNOT_FILL: &str = "Cannot delete individual faces. To delete the whole body, please use the Browser or Selection Filters.";

/// The delete face compute: each body holding deleted faces loses them and
/// is healed. `None` when no face resolves to a body (the handle-only
/// model).
///
/// # Errors
/// As [`crate::heal::heal_delete`].
fn plan_delete_face(
    inputs: &crate::body_ops::InputSnapshot,
    faces: &[FaceId],
) -> Result<Option<crate::body_ops::BodyOutcome>, crate::heal::HealError> {
    let mut groups: Vec<(cw_topology::BodyId, Vec<FaceId>)> = Vec::new();
    for face in faces {
        let mut owners = inputs
            .bodies()
            .iter()
            .filter(|(_, b)| b.face(*face).is_some());
        let Some((owner, _)) = owners.next() else {
            continue;
        };
        if owners.next().is_some() {
            continue;
        }
        match groups.iter_mut().find(|(o, _)| o == owner) {
            Some((_, f)) => {
                if !f.contains(face) {
                    f.push(*face);
                }
            }
            None => groups.push((*owner, vec![*face])),
        }
    }
    if groups.is_empty() {
        return Ok(None);
    }
    let mut outcome = crate::body_ops::BodyOutcome::default();
    for (owner, faces) in groups {
        let Some(body) = inputs.body(owner) else {
            continue;
        };
        let healed = crate::heal::heal_delete(body, &faces)?;
        outcome.bodies.push((Some(owner), healed));
    }
    Ok(Some(outcome))
}

/// Recomputes a delete face after an edit: the captured inputs are put back
/// and the delete runs again; one that no longer heals is marked failed.
fn recompute_delete_face(comp: &mut Component, id: FeatureId) {
    let Some(state) = comp.delete_face_state(id).cloned() else {
        return;
    };
    if state.inputs.is_empty() {
        return;
    }
    state.inputs.restore(comp, id);
    match plan_delete_face(&state.inputs, &state.deleted_faces) {
        Ok(Some(outcome)) => {
            let _ = crate::body_ops::apply_outcome(
                comp,
                id,
                outcome,
                crate::feature::FeatureHealthState::HealthyFeatureHealthState,
                String::new(),
            );
        }
        Ok(None) => {}
        Err(err) => {
            comp.set_result_bodies(id, Vec::new());
            if let Some(f) = comp.feature_mut(id) {
                f.compute_health = crate::feature::FeatureHealthState::ErrorFeatureHealthState;
                f.error_or_warning_message = match err {
                    crate::heal::HealError::CannotFill => CANNOT_FILL.to_owned(),
                    crate::heal::HealError::Kernel(e) => e.message(),
                };
            }
        }
    }
}

// ---------------------------------------------------------------------------
// The feature view (§20)
// ---------------------------------------------------------------------------

/// The `DeleteFaceFeature` readback surface (§20).
#[derive(Clone, Copy, Debug)]
pub struct DeleteFaceFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> DeleteFaceFeature<'a> {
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

    fn state(&self) -> Option<&'a DeleteFaceState> {
        self.comp.delete_face_state(self.feature)
    }

    /// `deletedFaces` (get, §20): the deleted faces; an error when the marker
    /// is not immediately before the feature (§1.6: the input-entity-list
    /// readers check `isRolledBack` directly and fail with code 3; a direct
    /// feature has no timeline object and fails the same way). Null for a
    /// direct feature is therefore unreachable through this gated read — the
    /// gate rejects first (§6.3 state pattern).
    pub fn deleted_faces(&self) -> Result<&'a [FaceId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        self.state()
            .map(DeleteFaceState::deleted_faces)
            .ok_or(FeatureError::EmptySlot)
    }

    /// `deletedFaces` (set), in order: a null list (code 3); a direct
    /// feature (code 3); the timeline not rolled to the feature (code 3); a
    /// suppressed feature (code 3). The edit then reruns, so the feature
    /// recomputes.
    ///
    /// # Errors
    /// Code 3 as above.
    pub fn set_deleted_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: Option<Vec<FaceId>>,
    ) -> Result<bool, FeatureError> {
        let result = (|| {
            let faces = faces.ok_or(FeatureError::NullArgument("deletedFaces"))?;
            comp.rollback_state(feature).check()?;
            if let Some(s) = comp.delete_face_state_mut(feature) {
                s.set_deleted_faces(faces);
            }
            mark_recompute(comp, feature);
            Ok(true)
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }
}

// ---------------------------------------------------------------------------
// Local helpers (the loft.rs pattern)
// ---------------------------------------------------------------------------

fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
    recompute_delete_face(comp, id);
}
