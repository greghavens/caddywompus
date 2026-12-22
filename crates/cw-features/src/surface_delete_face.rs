//! The surface delete face feature family (M-Z §11.2): the
//! `SurfaceDeleteFaceFeatures` collection and the `SurfaceDeleteFaceFeature`
//! readback surface, modelled on the settled §11.2 ground truth.
//!
//! Settled facts modelled here:
//! - §11.2: **there is no input object.** The collection methods are `item`,
//!   `itemByName`, `count` and `add(facesToDelete: Base) ->
//!   SurfaceDeleteFaceFeature`; `facesToDelete` is one BRepFace or an
//!   ObjectCollection of BRepFace. The model takes the faces as a plain
//!   `Vec<FaceId>`: the single-face form is the one-element list, and the
//!   `deletedFaces` readback is a face list either way, so the two API forms
//!   are observationally identical at this layer. §22.1 confirms the family
//!   with no input object returns the feature directly from `add`.
//! - §11.2 behaviour (kernel semantics, doc-only): faces are removed with no
//!   restrictions and **no healing**; when the first face is removed from a
//!   solid the solid becomes a surface body; the result matches deleting
//!   faces in the Patch workspace. Contrast `DeleteFaceFeature` (the A–L
//!   map class, not modelled here), which heals the gap so a solid stays
//!   solid.
//! - §11.2 `SurfaceDeleteFaceFeature`: `deletedFaces` (BRepFace[] RW, the
//!   section header says "needs rollTo"), `nativeObject`,
//!   `createForAssemblyContext`. There is no `targetBaseFeature` and no
//!   input-side reference: the family is absent from the line-138
//!   `checkTargetBaseFeature` creation-helper list (§21.1c), so the model runs
//!   no target-base check at `add` — consistent with the property's absence.
//! - §21.1d does **not** list the surface delete face class, and its preamble
//!   settles the consequence: "A member of this area that is not listed runs
//!   no roll-back check at the API layer, whatever its header says." The
//!   `deletedFaces` setter therefore runs **no** roll-back gate in the model,
//!   despite the §11.2 header's "needs rollTo" (CF-157).
//! - §21.2: the persisted `DcSurfaceDeleteFaceFeature` (a DcMultiBodyFeature)
//!   has **none of its own** fields beyond the base class — the family
//!   allocates no role parameters at `add`. The compute request is
//!   `180995840`; `computeVersion` (`180996140`) gives 1 for a birthday below
//!   84 and 2 otherwise. The API-layer creation entry is `180543750`; the
//!   request makers are `181971ea0` (`ParametricSurfaceDeleteFaceRequest`)
//!   and `181971f10` (`SurfaceDeleteFacesRequest`).
//! - §21.1c vtable listing: `SurfaceDeleteFaceFeature` slots 34
//!   (assemblyContext), 90 (deletedFaces), 91 (nativeObject), 92
//!   (createForAssemblyContext) — a single `deletedFaces` slot and no slot 89;
//!   `SurfaceDeleteFaceFeatures` slots 25 (item), 26 (itemByName), 27 (count)
//!   — no `add` slot. The listing is partial for other classes too (e.g.
//!   `RuleFilletFeatures` and `SphereFeatures` also lack an `add` slot), and
//!   §11.2 plus the §21.1 property table settle both the `add` method and the
//!   `deletedFaces` RW pair, so the model provides the collection `add` and
//!   the getter/setter pair; the listing gaps are capture artifacts, not
//!   API facts.
//! - §11.2 states **no** rule for an empty face list and no rule for a null
//!   argument (the Rust signature makes null inexpressible): the model accepts
//!   an empty list at `add` (CF-158).
//! - Divergences (settled precedents applied): the provisional default-name
//!   key (the §23.3 table covers only classes A–L and has no surface delete
//!   face row; the Revolve precedent applies — CF-156). No edit-mode check
//!   exists anywhere in the family (no operation property).
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in
//! `UNCERTAIN.md`): the default-name key (CF-156), the ungated `deletedFaces`
//! setter (CF-157) and the empty face list at `add` (CF-158).

use cw_topology::FaceId;

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::feature::{Feature, FeatureClass, FeatureId};

// ---------------------------------------------------------------------------
// The feature state (§6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric surface delete face feature (M-Z §11.2).
/// Direct features carry no state (§6.3): their state readbacks return null.
///
/// The family allocates no role parameters (§21.2: the persisted
/// `DcSurfaceDeleteFaceFeature` has none of its own fields), so `param_ids`
/// is always empty; the field exists for the uniform state shape.
#[derive(Clone, Debug)]
pub struct SurfaceDeleteFaceState {
    deleted_faces: Vec<FaceId>,
    /// Always empty (§21.2: no role parameters of its own).
    param_ids: Vec<crate::parameter::ParamId>,
}

impl SurfaceDeleteFaceState {
    fn new(deleted_faces: &[FaceId]) -> Self {
        Self {
            deleted_faces: deleted_faces.to_vec(),
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation; always
    /// empty for this family — §21.2).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The deleted faces (§11.2).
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
// The collection (§11.2)
// ---------------------------------------------------------------------------

/// The `SurfaceDeleteFaceFeatures` collection view (§11.2): `item`, `count`,
/// `itemByName`, `add`. There is no `createInput` — the family has no input
/// object.
#[derive(Clone, Copy, Debug)]
pub struct SurfaceDeleteFaceFeatures<'a> {
    comp: &'a Component,
}

impl<'a> SurfaceDeleteFaceFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The SurfaceDeleteFace features in creation order (§11.2).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::SurfaceDeleteFace)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§11.2): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<SurfaceDeleteFaceFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(SurfaceDeleteFaceFeature::new(self.comp, id))
    }

    /// `count` (§11.2): the live SurfaceDeleteFace features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§11.2): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<SurfaceDeleteFaceFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(SurfaceDeleteFaceFeature::new(self.comp, id))
    }

    /// §11.2 `add(facesToDelete)`: creates the feature. See
    /// [`add_surface_delete_face`].
    pub fn add(comp: &mut Component, faces: Vec<FaceId>) -> Result<FeatureId, FeatureError> {
        add_surface_delete_face(comp, faces)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§11.2)
// ---------------------------------------------------------------------------

/// §11.2 `add(facesToDelete)`: the failed calls are recorded into the
/// last-error sink (§24) before they are returned.
///
/// # Errors
/// §11.2 documents **no** `add` check for this family: the only failure path
/// is the internal-validation guard below. The family has no input object and
/// no `targetBaseFeature`, so the line-138 `checkTargetBaseFeature` step does
/// not apply (§21.1c creation-helper list).
pub fn add_surface_delete_face(
    comp: &mut Component,
    faces: Vec<FaceId>,
) -> Result<FeatureId, FeatureError> {
    match create_surface_delete_face(comp, &faces) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§11.2): no argument checks — the faces go straight
/// into the state. The family allocates **no** role parameters (§21.2: the
/// persisted `DcSurfaceDeleteFaceFeature` has none of its own fields), and the
/// state is stored on parametric designs only (the §6.3 state pattern): a
/// direct feature has no timeline object, so its state readbacks return null.
fn create_surface_delete_face(
    comp: &mut Component,
    faces: &[FaceId],
) -> Result<FeatureId, FeatureError> {
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::SurfaceDeleteFace, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::SurfaceDeleteFace, &[])
    };

    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh surface delete face feature is not live",
                ));
            }
        };
        let mut state = SurfaceDeleteFaceState::new(faces);
        state.set_param_ids(param_ids);
        comp.set_surface_delete_face_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§11.2)
// ---------------------------------------------------------------------------

/// The `SurfaceDeleteFaceFeature` readback surface (§11.2).
#[derive(Clone, Copy, Debug)]
pub struct SurfaceDeleteFaceFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> SurfaceDeleteFaceFeature<'a> {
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

    fn state(&self) -> Option<&'a SurfaceDeleteFaceState> {
        self.comp.surface_delete_face_state(self.feature)
    }

    /// `deletedFaces` (get, §11.2): the deleted faces; null for a direct
    /// feature (§6.3). The getter runs no roll-back check (§21.1d lists no
    /// member of this class).
    #[must_use]
    pub fn deleted_faces(&self) -> Option<&'a [FaceId]> {
        self.state().map(SurfaceDeleteFaceState::deleted_faces)
    }

    // -----------------------------------------------------------------------
    // The setters (§11.2). The §11.2 header says `deletedFaces` "needs
    // rollTo", but §21.1d does not list the surface delete face class, and
    // its preamble settles the consequence: a member that is not listed runs
    // no roll-back check at the API layer, whatever its header says (CF-157).
    // The setter therefore stores without the gate. A direct feature carries
    // no state (§6.3), so the setter is a no-op that still succeeds.
    // -----------------------------------------------------------------------

    /// `deletedFaces` (set, §11.2): the face list to replace. No roll-back
    /// check runs (§21.1d preamble; CF-157) and no value check exists (§11.2
    /// documents none: faces are removed with no restrictions — kernel
    /// semantics). The result type follows the house setter shape even though
    /// the call cannot fail.
    pub fn set_deleted_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: Vec<FaceId>,
    ) -> Result<(), FeatureError> {
        if let Some(s) = comp.surface_delete_face_state_mut(feature) {
            s.set_deleted_faces(faces);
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
    use crate::{Component, add_surface_delete_face};

    fn faces() -> Vec<FaceId> {
        vec![FaceId::new(0), FaceId::new(1)]
    }

    #[test]
    fn add_stores_state_parametric() {
        // §11.2 documents no add check: the creation succeeds and the
        // readback reports the stored faces.
        let mut comp = Component::new();
        let id = add_surface_delete_face(&mut comp, faces()).unwrap();
        let feature = SurfaceDeleteFaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.deleted_faces(), Some(&faces()[..]));
        assert_eq!(SurfaceDeleteFaceFeatures::new(&comp).count(), 1);
        // §21.2: no role parameters of its own.
        assert!(feature.feature().unwrap().parameters().is_empty());
    }

    #[test]
    fn add_empty_faces_accepted() {
        // CF-158: §11.2 states no empty-list rule; the model accepts an empty
        // face list at add.
        let mut comp = Component::new();
        add_surface_delete_face(&mut comp, Vec::new()).unwrap();
        assert_eq!(
            SurfaceDeleteFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .deleted_faces(),
            Some(&[][..])
        );
    }

    #[test]
    fn single_face_form() {
        // §11.2 `facesToDelete: Base`: one BRepFace or a collection — the
        // single-face form is the one-element list; the readback is a face
        // list either way.
        let mut comp = Component::new();
        add_surface_delete_face(&mut comp, vec![FaceId::new(3)]).unwrap();
        assert_eq!(
            SurfaceDeleteFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .deleted_faces(),
            Some(&[FaceId::new(3)][..])
        );
    }

    #[test]
    fn add_direct_design_state_null_setter_no_op() {
        // §6.3 state pattern: a direct feature has no state (the readback is
        // null), and the ungated setter is a no-op that still succeeds.
        let mut comp = Component::new_direct();
        let id = add_surface_delete_face(&mut comp, faces()).unwrap();
        SurfaceDeleteFaceFeature::set_deleted_faces(&mut comp, id, vec![FaceId::new(7)]).unwrap();
        let feature = SurfaceDeleteFaceFeature::new(&comp, id);
        assert!(feature.deleted_faces().is_none());
    }

    #[test]
    fn deleted_faces_setter_runs_no_rollback_gate() {
        // CF-157: §21.1d does not list the class and its preamble settles
        // that an unlisted member runs no roll-back check, whatever the
        // §11.2 header says. The marker sits at the end — the feature is not
        // rolled back — and the setter still succeeds.
        let mut comp = Component::new();
        let id = add_surface_delete_face(&mut comp, faces()).unwrap();
        let err = comp
            .rollback_state(id)
            .check()
            .expect_err("the gate itself fails for the marker position");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        SurfaceDeleteFaceFeature::set_deleted_faces(&mut comp, id, vec![FaceId::new(5)]).unwrap();
        assert_eq!(
            SurfaceDeleteFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .deleted_faces(),
            Some(&[FaceId::new(5)][..])
        );
    }

    #[test]
    fn collection_item_and_name() {
        // item out of range → code 3 (§1.2); itemByName exact match only.
        let mut comp = Component::new();
        add_surface_delete_face(&mut comp, faces()).unwrap();
        add_surface_delete_face(&mut comp, vec![FaceId::new(2)]).unwrap();
        let err = SurfaceDeleteFaceFeatures::new(&comp).item(2).unwrap_err();
        assert!(matches!(err, FeatureError::BadIndex));
        assert_eq!(SurfaceDeleteFaceFeatures::new(&comp).count(), 2);
        let name = comp
            .feature(SurfaceDeleteFaceFeatures::new(&comp).item(1).unwrap().id())
            .unwrap()
            .name()
            .to_owned();
        assert!(
            SurfaceDeleteFaceFeatures::new(&comp)
                .item_by_name(&name)
                .is_some()
        );
        assert!(
            SurfaceDeleteFaceFeatures::new(&comp)
                .item_by_name("nope")
                .is_none()
        );
    }

    #[test]
    fn class_index_and_identity() {
        // SurfaceDeleteFace takes index 34 (the hole the Thicken arm skipped
        // over); COUNT is now 49 (the Web, volumetric, direct-edit and
        // Sphere/Torus additions). class_type is the settled §1.10 string.
        assert_eq!(FeatureClass::SurfaceDeleteFace.index(), 34);
        assert_eq!(FeatureClass::COUNT, 49);
        assert_eq!(
            FeatureClass::SurfaceDeleteFace.class_type(),
            "adsk::fusion::SurfaceDeleteFaceFeature"
        );
        assert!(FeatureClass::SurfaceDeleteFace.is_proxyable());
    }
}
