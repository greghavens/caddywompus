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
//!   healing. The modeling layer is `DcDeleteFaceFeature` (§24.2,
//!   `Ns::ASMInterface::deleteFaces` — the healing delete); a failed heal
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
//!   the compute util (`DeleteFaceComputeUtil`) with no persisted fields of
//!   its own listed; the family allocates no parameters at `add`.
//! - The default-name key `FeatureDeleteFace` is **settled**, not provisional
//!   (§23.3 bold row; U-NM1 observed `DcDeleteFaceFeature::make` reading it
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
}

impl DeleteFaceState {
    fn new(deleted_faces: &[FaceId]) -> Self {
        Self {
            deleted_faces: deleted_faces.to_vec(),
            param_ids: Vec::new(),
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
    pub fn add(comp: &mut Component, faces: Vec<FaceId>) -> Result<FeatureId, FeatureError> {
        add_delete_face(comp, faces)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§20)
// ---------------------------------------------------------------------------

/// §20 `add(facesToDelete)`: the failed calls are recorded into the
/// last-error sink (§24) before they are returned.
///
/// # Errors
/// §20 documents one `add` failure — the healing failure ("null when healing
/// fails") — which is geometry and not modelled at this layer (CF-162). The
/// only modelled failure path is the internal-validation guard below. The
/// family has no input object and no role parameters, so the creation runs no
/// argument check (§24.7 lists none for the class).
pub fn add_delete_face(
    comp: &mut Component,
    faces: Vec<FaceId>,
) -> Result<FeatureId, FeatureError> {
    match create_delete_face(comp, &faces) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§20): no argument checks — the faces go straight
/// into the state. The family allocates **no** role parameters (§24.6 has no
/// row for it), and the state is stored on parametric designs only (the §6.3
/// state pattern): a direct feature has no timeline object, so its state
/// readbacks return null.
fn create_delete_face(comp: &mut Component, faces: &[FaceId]) -> Result<FeatureId, FeatureError> {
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
        comp.set_delete_face_state(id, state);
    }

    Ok(id)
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

    // -----------------------------------------------------------------------
    // The setter (§20). The §20 table marks `deletedFaces` **[RB]**, and
    // §1.6's general rule gates nearly every setter on an existing feature
    // (the gate runs before any request is built): this is the opposite of
    // the surface delete face family, whose §21.1d preamble leaves its
    // setter ungated (M-Z CF-157). §20 adds: "Setting it can fail if the
    // result cannot be healed" — the heal failure is geometry and not
    // modelled at this layer (CF-162); the modelled setter succeeds whenever
    // the gate passes.
    // -----------------------------------------------------------------------

    /// `deletedFaces` (set, §20) **[RB]**: the face list to replace. The
    /// roll-back gate runs first (§1.6); no value check exists (§24.7 lists
    /// none for the class — faces are removed with no restrictions at the
    /// kernel level). The edit rebuilds and re-executes, so the recompute flag
    /// is set (the §1.6 edit-request model).
    pub fn set_deleted_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: Vec<FaceId>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.delete_face_state_mut(feature) {
            s.set_deleted_faces(faces);
        }
        mark_recompute(comp, feature);
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Local helpers (the loft.rs pattern)
// ---------------------------------------------------------------------------

fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;
    use crate::{Component, add_delete_face};

    fn faces() -> Vec<FaceId> {
        vec![FaceId::new(0), FaceId::new(1)]
    }

    #[test]
    fn add_stores_state_parametric() {
        // §20 documents no modelled add check: the creation succeeds and the
        // readback reports the stored faces.
        let mut comp = Component::new();
        let id = add_delete_face(&mut comp, faces()).unwrap();
        let feature = DeleteFaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        comp.roll_to(id).unwrap();
        let feature = DeleteFaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.deleted_faces().unwrap(), &faces()[..]);
        assert_eq!(DeleteFaceFeatures::new(&comp).count(), 1);
        // §24.6: no role parameters for the family.
        assert!(feature.feature().unwrap().parameters().is_empty());
    }

    #[test]
    fn add_empty_faces_accepted() {
        // CF-161: §20 states no empty-list rule; the model accepts an empty
        // face list at add (the surface delete face precedent, CF-158).
        let mut comp = Component::new();
        add_delete_face(&mut comp, Vec::new()).unwrap();
        let id = DeleteFaceFeatures::new(&comp).item(0).unwrap().id();
        comp.roll_to(id).unwrap();
        assert_eq!(
            DeleteFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .deleted_faces()
                .unwrap(),
            &[][..]
        );
    }

    #[test]
    fn single_face_form() {
        // §20 `facesToDelete: Base`: one BRepFace or a collection — the
        // single-face form is the one-element list; the readback is a face
        // list either way.
        let mut comp = Component::new();
        add_delete_face(&mut comp, vec![FaceId::new(3)]).unwrap();
        let id = DeleteFaceFeatures::new(&comp).item(0).unwrap().id();
        comp.roll_to(id).unwrap();
        assert_eq!(
            DeleteFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .deleted_faces()
                .unwrap(),
            &[FaceId::new(3)][..]
        );
    }

    #[test]
    fn deleted_faces_getter_is_gated() {
        // §1.6: the input-entity-list readers (DeleteFaceFeature.deletedFaces)
        // check isRolledBack directly and fail with code 3 when the marker is
        // not immediately before the feature.
        let mut comp = Component::new();
        let id = add_delete_face(&mut comp, faces()).unwrap();

        let feature = DeleteFaceFeatures::new(&comp).item(0).unwrap();
        let err = feature.deleted_faces().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(id).unwrap();
        let feature = DeleteFaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.deleted_faces().unwrap(), &faces()[..]);
    }

    #[test]
    fn deleted_faces_setter_is_gated_and_stores() {
        // §20 **[RB]** + §1.6: the setter runs the shared gate first. The
        // marker sits at the end — the code-3 failure leaves the model
        // unchanged; after rollTo the edit commits and the recompute flag is
        // set (the §1.6 edit-request model).
        let mut comp = Component::new();
        let id = add_delete_face(&mut comp, faces()).unwrap();

        let err =
            DeleteFaceFeature::set_deleted_faces(&mut comp, id, vec![FaceId::new(5)]).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The model is unchanged: the original faces are still stored.
        assert_eq!(
            comp.delete_face_state(id).unwrap().deleted_faces(),
            &faces()[..]
        );

        comp.roll_to(id).unwrap();
        DeleteFaceFeature::set_deleted_faces(&mut comp, id, vec![FaceId::new(5)]).unwrap();
        assert_eq!(
            DeleteFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .deleted_faces()
                .unwrap(),
            &[FaceId::new(5)][..]
        );
        assert!(comp.feature(id).unwrap().recompute_pending());
    }

    #[test]
    fn direct_design_gate_rejects_state_null() {
        // §6.3 state pattern: a direct feature has no state. The getter and
        // the setter both run the gate, and a direct feature has no timeline
        // object, so both fail with code 3 (§1.6: the direct-design case)
        // before the state is read.
        let mut comp = Component::new_direct();
        let id = add_delete_face(&mut comp, faces()).unwrap();
        let err = comp.rollback_state(id).check().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(comp.delete_face_state(id).is_none());
        assert!(DeleteFaceFeature::set_deleted_faces(&mut comp, id, vec![FaceId::new(7)]).is_err());
    }

    #[test]
    fn collection_item_and_name() {
        // item out of range → code 3 (§1.2); itemByName exact match only.
        let mut comp = Component::new();
        add_delete_face(&mut comp, faces()).unwrap();
        add_delete_face(&mut comp, vec![FaceId::new(2)]).unwrap();
        let err = DeleteFaceFeatures::new(&comp).item(2).unwrap_err();
        assert!(matches!(err, FeatureError::BadIndex));
        assert_eq!(DeleteFaceFeatures::new(&comp).count(), 2);
        let name = comp
            .feature(DeleteFaceFeatures::new(&comp).item(1).unwrap().id())
            .unwrap()
            .name()
            .to_owned();
        assert!(DeleteFaceFeatures::new(&comp).item_by_name(&name).is_some());
        assert!(
            DeleteFaceFeatures::new(&comp)
                .item_by_name("nope")
                .is_none()
        );
    }

    #[test]
    fn class_index_and_identity() {
        // DeleteFace keeps its settled index 15; COUNT is now 49 (the Web,
        // volumetric, direct-edit and Sphere/Torus additions). class_type is
        // the settled §1.10 string; §1.3 lists DeleteFaceFeature among the
        // proxyable classes.
        assert_eq!(FeatureClass::DeleteFace.index(), 15);
        assert_eq!(FeatureClass::COUNT, 49);
        assert_eq!(
            FeatureClass::DeleteFace.class_type(),
            "adsk::fusion::DeleteFaceFeature"
        );
        assert!(FeatureClass::DeleteFace.is_proxyable());
        // The name key is settled (U-NM1), unlike the M-Z surface utilities.
        assert_eq!(
            FeatureClass::DeleteFace.default_name_key(),
            "FeatureDeleteFace"
        );
    }
}
