//! The base feature family (A–L §16): the `BaseFeatures` collection and the
//! `BaseFeature` readback surface.
//!
//! A base feature is a direct-edit container inside a parametric design. It holds
//! the source bodies (stored B-Rep), the owned construction items, sketches and
//! mesh bodies, and the edit mode toggled by `startEdit`/`finishEdit`. `add`
//! takes no arguments and creates an empty container (§16).
//!
//! The source→result body copy on `finishEdit` and the `updateBody` geometry copy
//! are compute-layer operations (CF-174); the state layer stores the source-body
//! list and the edit mode. The owned construction/sketch/mesh items are opaque
//! handles because this layer models no base-feature-owned construction geometry
//! (CF-173). The edit-mode integration with `targetBaseFeature` (§1.4) is still
//! the minimal check recorded in CF-20.
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in `UNCERTAIN.md`):
//! the owned-item opaque handles (CF-173) and the compute-layer body copies
//! (CF-174).

use cw_topology::BodyId;

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ParamId;

// ---------------------------------------------------------------------------
// The stored state (§16)
// ---------------------------------------------------------------------------

/// The state stored per base feature (§16), on parametric designs only (§6.3
/// state pattern). Direct features carry no state: their state readbacks return
/// null.
///
/// The family allocates no role parameters (§24.6 has no row for it), so
/// `param_ids` is always empty; the field exists for the uniform state shape.
#[derive(Clone, Debug)]
pub struct BaseFeatureState {
    /// The edit mode, toggled by `startEdit`/`finishEdit` (§16).
    editing: bool,
    /// The source bodies (stored B-Rep) owned by this base feature (§16). The UI
    /// shows them only during an edit session; `finishEdit` copies them into the
    /// result bodies (compute layer, CF-174).
    source_bodies: Vec<BodyId>,
    /// The owned construction planes (opaque handles; §16, CF-173).
    construction_planes: Vec<u64>,
    /// The owned construction axes (opaque handles; §16, CF-173).
    construction_axes: Vec<u64>,
    /// The owned construction points (opaque handles; §16, CF-173).
    construction_points: Vec<u64>,
    /// The owned sketches (opaque handles; §16, CF-173).
    sketches: Vec<u64>,
    /// The owned mesh bodies (opaque handles; §16, CF-173).
    mesh_bodies: Vec<u64>,
    /// Always empty (§24.6: no role parameters for the family); the field exists
    /// for the uniform state shape.
    param_ids: Vec<ParamId>,
}

impl BaseFeatureState {
    /// An empty base-feature state (§16: a new base feature holds no bodies,
    /// sketches or construction items, and starts outside edit mode).
    #[must_use]
    pub fn new() -> Self {
        Self {
            editing: false,
            source_bodies: Vec::new(),
            construction_planes: Vec::new(),
            construction_axes: Vec::new(),
            construction_points: Vec::new(),
            sketches: Vec::new(),
            mesh_bodies: Vec::new(),
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation; always
    /// empty for this family — §24.6).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<ParamId>) {
        self.param_ids = param_ids;
    }

    /// The edit mode (§16).
    #[must_use]
    pub const fn is_editing(&self) -> bool {
        self.editing
    }

    /// The `startEdit`/`finishEdit` storage (the edit-mode path).
    pub fn set_editing(&mut self, editing: bool) {
        self.editing = editing;
    }

    /// The source bodies (§16).
    #[must_use]
    pub fn source_bodies(&self) -> &[BodyId] {
        &self.source_bodies
    }

    /// The `sourceBodies` storage (the geometry workstream path).
    pub fn set_source_bodies(&mut self, bodies: Vec<BodyId>) {
        self.source_bodies = bodies;
    }

    /// The owned construction planes (§16, CF-173).
    #[must_use]
    pub fn construction_planes(&self) -> &[u64] {
        &self.construction_planes
    }

    /// The owned construction axes (§16, CF-173).
    #[must_use]
    pub fn construction_axes(&self) -> &[u64] {
        &self.construction_axes
    }

    /// The owned construction points (§16, CF-173).
    #[must_use]
    pub fn construction_points(&self) -> &[u64] {
        &self.construction_points
    }

    /// The owned sketches (§16, CF-173).
    #[must_use]
    pub fn sketches(&self) -> &[u64] {
        &self.sketches
    }

    /// The owned mesh bodies (§16, CF-173).
    #[must_use]
    pub fn mesh_bodies(&self) -> &[u64] {
        &self.mesh_bodies
    }
}

impl Default for BaseFeatureState {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------------------
// The collection (§16)
// ---------------------------------------------------------------------------

/// The `BaseFeatures` collection view (§16): `add`, `item`, `count`,
/// `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct BaseFeatureFeatures<'a> {
    comp: &'a Component,
}

impl<'a> BaseFeatureFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The BaseFeature features in creation order (§1.2, U-GEN1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::BaseFeature)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§16): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<BaseFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(BaseFeature::new(self.comp, id))
    }

    /// `count` (§16): the live base features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§16): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<BaseFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(BaseFeature::new(self.comp, id))
    }

    /// §16 `add()`: creates an empty base feature belonging to the component that
    /// owns this collection. See [`add_base_feature`].
    ///
    /// # Errors
    /// The family has no documented `add` check (§16); the failed calls are
    /// recorded into the last-error sink (§24).
    pub fn add(comp: &mut Component) -> Result<FeatureId, FeatureError> {
        add_base_feature(comp)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§16)
// ---------------------------------------------------------------------------

/// §16 `add()`: the failed calls are recorded into the last-error sink (§24)
/// before they are returned.
///
/// # Errors
/// The family has no documented `add` check (§16).
pub fn add_base_feature(comp: &mut Component) -> Result<FeatureId, FeatureError> {
    match create_base_feature(comp) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§16): `add` takes no arguments and has no documented
/// check. The feature is created with **no** role parameters (§24.6 has no
/// BaseFeature row) and the state is stored on parametric designs only (the §6.3
/// state pattern): a direct feature has no timeline object, so its state readbacks
/// return null.
fn create_base_feature(comp: &mut Component) -> Result<FeatureId, FeatureError> {
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::BaseFeature, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::BaseFeature, &[])
    };

    if comp.is_parametric_component() {
        let param_ids: Vec<ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh base feature is not live",
                ));
            }
        };
        let mut state = BaseFeatureState::new();
        state.set_param_ids(param_ids);
        comp.set_base_feature_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§16)
// ---------------------------------------------------------------------------

/// The `BaseFeature` readback surface (§16).
#[derive(Clone, Copy, Debug)]
pub struct BaseFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> BaseFeature<'a> {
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

    fn state(&self) -> Option<&'a BaseFeatureState> {
        self.comp.base_feature_state(self.feature)
    }

    // -----------------------------------------------------------------------
    // The getters (§16). §1.6's gated-getter list does not include the base
    // readers, so they are ungated: they return the stored value, or null for a
    // direct feature (§6.3).
    // -----------------------------------------------------------------------

    /// `sourceBodies` (get, §16): the source bodies; null for a direct feature.
    #[must_use]
    pub fn source_bodies(&self) -> Option<&'a [BodyId]> {
        self.state().map(BaseFeatureState::source_bodies)
    }

    /// `constructionPlanes` (get, §16): the owned construction planes; null for a
    /// direct feature.
    #[must_use]
    pub fn construction_planes(&self) -> Option<&'a [u64]> {
        self.state().map(BaseFeatureState::construction_planes)
    }

    /// `constructionAxes` (get, §16): the owned construction axes; null for a
    /// direct feature.
    #[must_use]
    pub fn construction_axes(&self) -> Option<&'a [u64]> {
        self.state().map(BaseFeatureState::construction_axes)
    }

    /// `constructionPoints` (get, §16): the owned construction points; null for a
    /// direct feature.
    #[must_use]
    pub fn construction_points(&self) -> Option<&'a [u64]> {
        self.state().map(BaseFeatureState::construction_points)
    }

    /// `sketches` (get, §16): the owned sketches; null for a direct feature.
    #[must_use]
    pub fn sketches(&self) -> Option<&'a [u64]> {
        self.state().map(BaseFeatureState::sketches)
    }

    /// `meshBodies` (get, §16): the owned mesh bodies; null for a direct feature.
    #[must_use]
    pub fn mesh_bodies(&self) -> Option<&'a [u64]> {
        self.state().map(BaseFeatureState::mesh_bodies)
    }

    // -----------------------------------------------------------------------
    // The edit-mode members (§16)
    // -----------------------------------------------------------------------

    /// §16 `startEdit()`: puts the UI into edit mode for this base feature. The
    /// base feature always returns true (the family has no edit-mode failure;
    /// §16 finding A). The edit mode is what the §1.4 `targetBaseFeature` gate
    /// reads (CF-20).
    pub fn start_edit(comp: &mut Component, feature: FeatureId) -> bool {
        if let Some(s) = comp.base_feature_state_mut(feature) {
            s.set_editing(true);
        }
        true
    }

    /// §16 `finishEdit()`: leaves edit mode. On a newly added base feature outside
    /// edit mode, two consecutive calls returned true (A): the base feature always
    /// returns true. The source→result body copy is the compute layer (CF-174).
    pub fn finish_edit(comp: &mut Component, feature: FeatureId) -> bool {
        if let Some(s) = comp.base_feature_state_mut(feature) {
            s.set_editing(false);
        }
        true
    }

    /// §16 `updateBody(sourceBody, newBody)`: copies `newBody`'s geometry into an
    /// existing source body. The geometry copy is the compute layer (CF-174); the
    /// state layer validates that `source_body` is a source body of this base
    /// feature and returns false when it is not (or for a direct feature, §6.3).
    #[must_use]
    pub fn update_body(&self, source_body: BodyId, _new_body: BodyId) -> bool {
        self.state()
            .is_some_and(|s| s.source_bodies().contains(&source_body))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Component, add_base_feature};

    #[test]
    fn add_creates_empty_base() {
        // §16: add takes no arguments; the new base feature holds no bodies,
        // sketches or construction items.
        let mut comp = Component::new();
        let id = add_base_feature(&mut comp).unwrap();
        let feature = BaseFeatureFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        comp.roll_to(id).unwrap();
        let feature = BaseFeatureFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.source_bodies().unwrap(), &[][..]);
        assert!(feature.construction_planes().unwrap().is_empty());
        assert!(feature.construction_axes().unwrap().is_empty());
        assert!(feature.construction_points().unwrap().is_empty());
        assert!(feature.sketches().unwrap().is_empty());
        assert!(feature.mesh_bodies().unwrap().is_empty());
        assert_eq!(BaseFeatureFeatures::new(&comp).count(), 1);
        // §24.6: no role parameters for the family.
        assert!(feature.feature().unwrap().parameters().is_empty());
        // The timeline name carries the running number (§1.2).
        assert_eq!(feature.feature().unwrap().name(), "Base Feature1");
    }

    #[test]
    fn add_out_of_range_and_unknown_name() {
        let mut comp = Component::new();
        let _ = add_base_feature(&mut comp).unwrap();
        assert!(matches!(
            BaseFeatureFeatures::new(&comp).item(1),
            Err(crate::error::FeatureError::BadIndex)
        ));
        assert!(
            BaseFeatureFeatures::new(&comp)
                .item_by_name("nope")
                .is_none()
        );
        let feature = BaseFeatureFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            BaseFeatureFeatures::new(&comp)
                .item_by_name("Base Feature1")
                .map(|f| f.id()),
            Some(feature.id())
        );
    }

    #[test]
    fn edit_mode_toggles() {
        // §16 finding A: the base feature always returns true; the edit mode is
        // what startEdit/finishEdit leave behind.
        let mut comp = Component::new();
        let id = add_base_feature(&mut comp).unwrap();
        assert!(
            !BaseFeature::new(&comp, id)
                .feature()
                .unwrap()
                .name()
                .is_empty()
        );
        assert!(BaseFeature::start_edit(&mut comp, id));
        assert!(BaseFeature::new(&comp, id).state().unwrap().is_editing());
        assert!(BaseFeature::finish_edit(&mut comp, id));
        assert!(!BaseFeature::new(&comp, id).state().unwrap().is_editing());
        // Repeated finishEdit outside edit mode still returns true (finding A).
        assert!(BaseFeature::finish_edit(&mut comp, id));
    }

    #[test]
    fn update_body_unknown_source_false() {
        // §16: updateBody returns false when the source body is not one of the
        // base feature's source bodies. The new base holds no bodies, so every
        // handle is unknown.
        let mut comp = Component::new();
        add_base_feature(&mut comp).unwrap();
        let feature = BaseFeatureFeatures::new(&comp).item(0).unwrap();
        assert!(!feature.update_body(BodyId::new(0), BodyId::new(1)));
    }

    #[test]
    fn direct_feature_has_null_state() {
        // §6.3: a direct feature carries no state; its state readbacks return
        // null and the edit-mode members still return true.
        let mut comp = Component::new_direct();
        let id = add_base_feature(&mut comp).unwrap();
        let feature = BaseFeatureFeatures::new(&comp).item(0).unwrap();
        assert!(feature.source_bodies().is_none());
        assert!(feature.construction_planes().is_none());
        assert!(feature.sketches().is_none());
        assert!(feature.mesh_bodies().is_none());
        assert!(!feature.update_body(BodyId::new(0), BodyId::new(1)));
        assert!(BaseFeature::start_edit(&mut comp, id));
        assert!(BaseFeature::finish_edit(&mut comp, id));
    }

    #[test]
    fn delete_me_clears_state() {
        let mut comp = Component::new();
        let id = add_base_feature(&mut comp).unwrap();
        comp.roll_to(id).unwrap();
        assert!(comp.delete_me(id).unwrap());
        assert_eq!(BaseFeatureFeatures::new(&comp).count(), 0);
        assert!(comp.base_feature_state(id).is_none());
    }
}
