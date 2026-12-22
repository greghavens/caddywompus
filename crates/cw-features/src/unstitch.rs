//! `unstitch.rs`: the unstitch family model (M-Z §17.2).
//!
//! `UnstitchFeatures` / `UnstitchFeature` (M-Z §17.2). There is **no input
//! object**: the collection's `add(faces, isChainSelection = true)` creates the
//! feature directly (the no-input-object shape, §4). The settled contracts:
//!
//! - `faces` may hold BRep faces, BRep bodies, or both — the mixed
//!   [`UnstitchEntity`] collection. A face may be split off a solid or a
//!   surface (patch) body, and the faces need not share a body.
//! - With `isChainSelection` true, every face that shares an **edge** with a
//!   selected face is pulled in as well (plain adjacency, not tangency — it
//!   differs from the chain options of the other features, which follow tangent
//!   faces). The expansion is a kernel property, so the model stores the faces
//!   as given and leaves the expansion to the compute layer (UNCERTAIN CF-188).
//! - Feature-side (§17.2): `setInputFaces(faces, isChainSelection = true) ->
//!   bool` is declared `const` in the header but changes the feature; it is the
//!   one roll-back-gated member (§21.1d). `inputFaces` needs
//!   rollTo per the header, but §21.1d lists only `setInputFaces` — per the
//!   §21.1d preamble a member that is not listed runs no roll-back check at the
//!   API layer, so the `inputFaces` read is **ungated**. `isChainSelection` is
//!   read-only.
//! - The family allocates **no** role parameters (§21.2: the persisted
//!   unstitch feature carries the `bUseChain` data field, no role
//!   fields; §24.6 is silent), so there are no ModelParameters and no initial
//!   roles.
//! - The creation helper (§21.2a)
//!   raises `InternalValidationError` (code 2) on a null feature or component —
//!   internal sanity checks that cannot occur at this layer, so the model runs
//!   no user-facing check at `add` (§17.2 documents none). A parametric design
//!   creates a parametric request, a direct design a direct one (§21.2).
//! - The default-name key is provisional (`FeatureUnstitch` / display name
//!   "Unstitch", Revolve precedent — UNCERTAIN CF-194); the instantiated timeline
//!   names carry the per-class running number ("Unstitch1", ...).
//! - Direct features carry no state (§6.3): their state readbacks return null.

use cw_topology::{BodyId, FaceId};

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::feature::{Feature, FeatureClass, FeatureId};

// ---------------------------------------------------------------------------
// The entity (§17.2)
// ---------------------------------------------------------------------------

/// An unstitch input entity (§17.2): `faces` may hold BRep faces, BRep bodies,
/// or both.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum UnstitchEntity {
    /// A BRep face.
    Face(FaceId),
    /// A BRep body.
    Body(BodyId),
}

// ---------------------------------------------------------------------------
// UnstitchState (the §6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric unstitch feature (M-Z §17.2). Direct
/// features carry no state (§6.3): their state readbacks return null. The
/// family allocates no role parameters (§21.2), so the state carries no
/// parameter ids (the boundary-fill state shape).
#[derive(Clone, Debug)]
pub struct UnstitchState {
    /// The input faces as given (§17.2). The chain expansion (plain edge
    /// adjacency with `isChainSelection`) is a kernel property, so the
    /// expanded faces are the compute layer's — the model stores the given
    /// faces and leaves the expansion unmodelled.
    faces: Vec<UnstitchEntity>,
    /// `isChainSelection` (§17.2): read-only; the persisted `bUseChain` field
    /// (§21.2).
    is_chain_selection: bool,
}

impl UnstitchState {
    pub(crate) fn new(faces: &[UnstitchEntity], is_chain_selection: bool) -> Self {
        Self {
            faces: faces.to_vec(),
            is_chain_selection,
        }
    }

    /// `inputFaces` (§17.2): the stored faces as given.
    #[must_use]
    pub fn faces(&self) -> &[UnstitchEntity] {
        &self.faces
    }

    /// `isChainSelection` (§17.2): the stored flag.
    #[must_use]
    pub const fn is_chain_selection(&self) -> bool {
        self.is_chain_selection
    }

    /// The gated `setInputFaces` path (§17.2): replaces the stored faces and
    /// flag.
    pub(crate) fn set_input_faces(&mut self, faces: &[UnstitchEntity], is_chain_selection: bool) {
        self.faces = faces.to_vec();
        self.is_chain_selection = is_chain_selection;
    }
}

// ---------------------------------------------------------------------------
// UnstitchFeature (§17.2)
// ---------------------------------------------------------------------------

/// `UnstitchFeature` (§17.2): the feature-side handle. `setInputFaces` is the
/// one roll-back-gated member (§21.1d); `inputFaces` and
/// `isChainSelection` run no gate (§21.1d lists only `setInputFaces` — the
/// header's "needs rollTo" on `inputFaces` is a data validity note).
#[derive(Clone, Copy, Debug)]
pub struct UnstitchFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> UnstitchFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a UnstitchState> {
        self.comp.unstitch_state(self.feature)
    }

    /// `inputFaces()` (§17.2): the stored faces as given. Ungated (§21.1d
    /// lists only `setInputFaces`). Direct features carry no state (§6.3), so
    /// the readback is null.
    #[must_use]
    pub fn input_faces(&self) -> Option<&'a [UnstitchEntity]> {
        self.state().map(UnstitchState::faces)
    }

    /// `isChainSelection()` (§17.2): read-only. Direct features carry no state
    /// (§6.3), so the readback is null.
    #[must_use]
    pub fn is_chain_selection(&self) -> Option<bool> {
        self.state().map(UnstitchState::is_chain_selection)
    }

    /// `setInputFaces(faces, isChainSelection = true)` (§17.2) [RB]: declared
    /// `const` in the header but changes the feature.
    /// The roll-back gate runs first; the stored faces and flag are replaced.
    /// The chain expansion of the new faces is the compute layer's (the model
    /// stores the faces as given).
    pub fn set_input_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: &[UnstitchEntity],
        is_chain_selection: bool,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        comp.check_body_inputs(&entity_bodies(faces))?;
        if let Some(state) = comp.unstitch_state_mut(feature) {
            state.set_input_faces(faces, is_chain_selection);
        }
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// UnstitchFeatures (§17.2)
// ---------------------------------------------------------------------------

/// `UnstitchFeatures` (§17.2): the typed collection of unstitch features. There
/// is no input object — creation is through the [`add_unstitch`] associated
/// function taking the faces directly (the no-input-object shape, §4); failed
/// calls are recorded into the last-error sink (§24).
#[derive(Clone, Copy, Debug)]
pub struct UnstitchFeatures<'a> {
    comp: &'a Component,
}

impl<'a> UnstitchFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The unstitch features in creation order (§17.2).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Unstitch)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: index out of range → code 3, a dead slot → code 2 (§1.2).
    pub fn item(&self, index: usize) -> Result<UnstitchFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(UnstitchFeature::new(self.comp, id))
    }

    /// `count`: the live unstitch features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: an unknown name is `None` without error (§1.2).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<UnstitchFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(UnstitchFeature::new(self.comp, id))
    }

    /// §17.2 `add(faces, isChainSelection = true)`: creates the feature
    /// directly (no input object). The signature takes `&mut Component`.
    pub fn add(
        comp: &mut Component,
        faces: Vec<UnstitchEntity>,
        is_chain_selection: bool,
    ) -> Result<FeatureId, FeatureError> {
        add_unstitch(comp, faces, is_chain_selection)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§17.2)
// ---------------------------------------------------------------------------

/// §17.2 `add(faces, isChainSelection = true)`: the failed calls are recorded
/// into the last-error sink (§24) before they are returned. §17.2 documents no
/// user-facing check at `add` (the creation helper raises only
/// internal code-2 sanity checks), so the faces go straight into the state.
pub fn add_unstitch(
    comp: &mut Component,
    faces: Vec<UnstitchEntity>,
    is_chain_selection: bool,
) -> Result<FeatureId, FeatureError> {
    match create_unstitch(comp, &faces, is_chain_selection) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§17.2): no argument checks. The family allocates
/// **no** role parameters (§21.2: the persisted unstitch feature has
/// no role fields), and the state is stored on parametric designs only (the
/// §6.3 state pattern): a direct feature has no timeline object, so its state
/// readbacks return null.
fn create_unstitch(
    comp: &mut Component,
    faces: &[UnstitchEntity],
    is_chain_selection: bool,
) -> Result<FeatureId, FeatureError> {
    // §3.5: a body an active Remove has removed is absent (code 3).
    comp.check_body_inputs(&entity_bodies(faces))?;
    let id = comp.add_feature(FeatureClass::Unstitch);
    if comp.is_parametric_component() {
        let state = UnstitchState::new(faces, is_chain_selection);
        comp.set_unstitch_state(id, state);
    }
    Ok(id)
}

/// The BRep bodies among unstitch entities (§3.5: the removed-body check
/// reads them).
fn entity_bodies(faces: &[UnstitchEntity]) -> Vec<BodyId> {
    faces
        .iter()
        .filter_map(|entity| match entity {
            UnstitchEntity::Body(body) => Some(*body),
            UnstitchEntity::Face(_) => None,
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;

    fn face(i: u32) -> UnstitchEntity {
        UnstitchEntity::Face(FaceId::new(i))
    }

    /// §17.2: `add` stores the faces as given and the chain flag; the feature
    /// is created and the collection counts it.
    #[test]
    fn add_stores_faces_as_given() {
        let mut comp = Component::new();
        let faces = vec![face(1), face(2), UnstitchEntity::Body(BodyId::new(7))];
        let id = add_unstitch(&mut comp, faces.clone(), true).unwrap();
        let features = UnstitchFeatures::new(&comp);
        assert_eq!(features.count(), 1);
        let feature = features.item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.input_faces().unwrap(), &faces[..]);
        assert_eq!(feature.is_chain_selection(), Some(true));
        assert_eq!(comp.feature(id).unwrap().name(), "Unstitch1");
        assert!(features.item_by_name("Unstitch1").is_some());
        assert!(features.item_by_name("Unstitch2").is_none());
    }

    /// §6.3: a direct feature carries no state — the state readbacks return
    /// null and the `add` still creates the feature.
    #[test]
    fn direct_feature_carries_no_state() {
        let mut comp = Component::new_direct();
        let id = add_unstitch(&mut comp, vec![face(1)], true).unwrap();
        assert!(comp.unstitch_state(id).is_none());
        assert_eq!(UnstitchFeatures::new(&comp).count(), 1);
        let feature = UnstitchFeatures::new(&comp).item(0).unwrap();
        assert!(feature.input_faces().is_none());
        assert_eq!(feature.is_chain_selection(), None);
    }

    /// §17.2/§21.1d: `setInputFaces` is gated — without the roll-back it fails
    /// code 3; rolled back it replaces the faces and flag and returns true.
    #[test]
    fn set_input_faces_is_gated() {
        let mut comp = Component::new();
        let id = add_unstitch(&mut comp, vec![face(1)], true).unwrap();
        // Not rolled back: the gate fails code 3.
        let err = UnstitchFeature::set_input_faces(&mut comp, id, &[face(2)], false).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The faces are untouched.
        let feature = UnstitchFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.input_faces().unwrap(), &[face(1)][..]);
        comp.roll_to(id).unwrap();
        assert!(
            UnstitchFeature::set_input_faces(&mut comp, id, &[face(2), face(3)], false).unwrap()
        );
        let feature = UnstitchFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.input_faces().unwrap(), &[face(2), face(3)][..]);
        assert_eq!(feature.is_chain_selection(), Some(false));
    }

    /// §17.2/§21.1d: the `inputFaces` read is ungated (§21.1d lists only
    /// `setInputFaces`) — it succeeds without the roll-back.
    #[test]
    fn input_faces_read_is_ungated() {
        let mut comp = Component::new();
        let id = add_unstitch(&mut comp, vec![face(1)], true).unwrap();
        // No rollback: the read still succeeds (ungated).
        let feature = UnstitchFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.input_faces().unwrap(), &[face(1)][..]);
    }

    /// §17.2: an empty face list is accepted (no documented rule either way —
    /// the faces go straight into the state).
    #[test]
    fn add_empty_faces_accepted() {
        let mut comp = Component::new();
        let id = add_unstitch(&mut comp, vec![], true).unwrap();
        let feature = UnstitchFeatures::new(&comp).item(0).unwrap();
        assert!(feature.input_faces().unwrap().is_empty());
        assert_eq!(comp.unstitch_state(id).unwrap().faces().len(), 0);
    }

    /// §6.3/§1.2: `delete_me` clears the state slot.
    #[test]
    fn delete_me_clears_the_state() {
        let mut comp = Component::new();
        let id = add_unstitch(&mut comp, vec![face(1)], true).unwrap();
        assert!(comp.unstitch_state(id).is_some());
        assert!(comp.delete_me(id).unwrap());
        assert!(comp.unstitch_state(id).is_none());
        assert_eq!(UnstitchFeatures::new(&comp).count(), 0);
    }

    /// §3.5: a body an active Remove has removed is absent from the end of
    /// the Remove onward: add and the gated setter refuse it (code 3);
    /// rolled back before the Remove it is an input again.
    #[test]
    fn a_body_a_remove_has_removed_is_refused() {
        let mut comp = Component::new();
        let gone = UnstitchEntity::Body(BodyId::new(9));
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(BodyId::new(9))),
        )
        .unwrap();
        let err = add_unstitch(&mut comp, vec![face(1), gone], false).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        let id = add_unstitch(&mut comp, vec![face(1)], false).unwrap();
        comp.roll_to(id).unwrap();
        let err = UnstitchFeature::set_input_faces(&mut comp, id, &[gone], false).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        assert!(add_unstitch(&mut comp, vec![gone], false).is_ok());
    }
}
