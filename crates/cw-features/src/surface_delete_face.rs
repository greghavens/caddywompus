//! The surface delete face feature: the `SurfaceDeleteFaceFeatures`
//! collection and the `SurfaceDeleteFaceFeature` readback surface.
//!
//! There is no input object: `add` takes the faces to delete. Faces are
//! removed with no healing, so a solid that loses a face becomes a surface
//! body. The faces are grouped per body and one feature is made per group;
//! with no faces nothing is made and `add` returns no feature. The family
//! allocates no parameters.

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
/// surface delete face feature has none of its own fields), so `param_ids`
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
    ///
    /// # Errors
    /// As [`add_surface_delete_face`].
    pub fn add(
        comp: &mut Component,
        faces: Vec<FaceId>,
    ) -> Result<Option<FeatureId>, FeatureError> {
        add_surface_delete_face(comp, faces)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§11.2)
// ---------------------------------------------------------------------------

/// `add(facesToDelete)`: deletes the faces; with no faces nothing is made
/// and the result is `None` with no error.
///
/// # Errors
/// Code 2 when the new feature is not live.
pub fn add_surface_delete_face(
    comp: &mut Component,
    faces: Vec<FaceId>,
) -> Result<Option<FeatureId>, FeatureError> {
    if faces.is_empty() {
        return Ok(None);
    }
    let result = create_surface_delete_face(comp, &faces);
    if let Err(err) = &result {
        record_feature_error(err);
    }
    result.map(Some)
}

/// The feature creation; the state is stored on parametric designs only.
fn create_surface_delete_face(
    comp: &mut Component,
    faces: &[FaceId],
) -> Result<FeatureId, FeatureError> {
    // The faces are taken off as part of the creation.
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let planned = crate::surface_ops::plan_surface_delete(&inputs, faces);
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::SurfaceDeleteFace, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::SurfaceDeleteFace, &[])
    };
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> =
            comp.feature(id).map(|f| f.parameters().to_vec()).ok_or(
                FeatureError::InternalValidation("the new surface delete face feature is not live"),
            )?;
        let mut state = SurfaceDeleteFaceState::new(faces);
        state.set_param_ids(param_ids);
        comp.set_surface_delete_face_state(id, state);
        comp.set_feature_inputs(id, inputs);
    }
    crate::body_ops::apply_planned(comp, id, planned)?;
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

    /// `deletedFaces` (set), in order: a null list (code 3); a direct
    /// feature, which cannot be edited (code 3); the timeline not rolled to
    /// the feature (code 3); a suppressed feature (code 3). Then the faces
    /// are replaced.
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
            if let Some(s) = comp.surface_delete_face_state_mut(feature) {
                s.set_deleted_faces(faces.clone());
            }
            crate::body_ops::recompute_with(comp, feature, |_, inputs| {
                Ok(crate::surface_ops::plan_surface_delete(inputs, &faces))
            });
            Ok(true)
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }
}
