//! `unstitch.rs`: the unstitch family model (M-Z §17.2).
//!
//! `UnstitchFeatures` / `UnstitchFeature` (M-Z §17.2). There is **no input
//! object**: the collection's `add(faces, isChainSelection = true)` creates the
//! feature directly.
//!
//! - `faces` may hold BRep faces, BRep bodies, or both — the mixed
//!   [`UnstitchEntity`] collection; a null collection is refused (code 3).
//! - A body becomes a whole-body entry; a face is used as given, or with
//!   `isChainSelection` expands to every face of its body. The entries are
//!   grouped per body and de-duplicated, and the expanded set is stored.
//! - `setInputFaces` and the `inputFaces` read need the roll-back.
//! - The family allocates no role parameters.
//! - The default name is `UnStitch` plus the running number.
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

/// The stored entries of a selection: a body stays a whole-body entry, a face
/// stays as given or, with chain selection, becomes every face of its body.
/// The entries are grouped per body in first-appearance order and
/// de-duplicated. A face whose body is not registered keeps its own group.
fn expand_selection(
    comp: &Component,
    entities: &[UnstitchEntity],
    is_chain_selection: bool,
) -> Vec<UnstitchEntity> {
    let mut groups: Vec<(Option<BodyId>, Vec<UnstitchEntity>)> = Vec::new();
    let mut push = |body: Option<BodyId>, entry: UnstitchEntity| {
        let at = match groups
            .iter()
            .position(|(b, _)| *b == body && body.is_some())
        {
            Some(at) => at,
            None => {
                groups.push((body, Vec::new()));
                groups.len() - 1
            }
        };
        if !groups[at].1.contains(&entry) {
            groups[at].1.push(entry);
        }
    };
    for entity in entities {
        match *entity {
            UnstitchEntity::Body(body) => push(Some(body), UnstitchEntity::Body(body)),
            UnstitchEntity::Face(face) => match comp.face_owner(face) {
                Some((body, geometry)) if is_chain_selection => {
                    let count = geometry.topology().parts().faces.len();
                    for index in 0..count {
                        let index = u32::try_from(index).unwrap_or(u32::MAX);
                        push(Some(body), UnstitchEntity::Face(FaceId::new(index)));
                    }
                }
                Some((body, _)) => push(Some(body), UnstitchEntity::Face(face)),
                None => push(None, UnstitchEntity::Face(face)),
            },
        }
    }
    groups
        .into_iter()
        .flat_map(|(_, entries)| entries)
        .collect()
}

// ---------------------------------------------------------------------------
// UnstitchState (the §6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric unstitch feature (M-Z §17.2). Direct
/// features carry no state (§6.3). The family allocates no role parameters.
#[derive(Clone, Debug)]
pub struct UnstitchState {
    /// The expanded input entries (§17.2).
    faces: Vec<UnstitchEntity>,
    /// `isChainSelection` (§17.2): the flag as given.
    is_chain_selection: bool,
}

impl UnstitchState {
    pub(crate) fn new(faces: Vec<UnstitchEntity>, is_chain_selection: bool) -> Self {
        Self {
            faces,
            is_chain_selection,
        }
    }

    /// `inputFaces` (§17.2): the stored expanded entries.
    #[must_use]
    pub fn faces(&self) -> &[UnstitchEntity] {
        &self.faces
    }

    /// `isChainSelection` (§17.2): the stored flag.
    #[must_use]
    pub const fn is_chain_selection(&self) -> bool {
        self.is_chain_selection
    }
}

// ---------------------------------------------------------------------------
// UnstitchFeature (§17.2)
// ---------------------------------------------------------------------------

/// `UnstitchFeature` (§17.2): the feature-side handle.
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

    /// `inputFaces()` (§17.2): the stored expanded entries. A direct feature
    /// has none.
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to or is suppressed.
    pub fn input_faces(&self) -> Result<Option<&'a [UnstitchEntity]>, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state().map(UnstitchState::faces))
    }

    /// `isChainSelection()` (§17.2): read-only. Direct features carry no state
    /// (§6.3), so the readback is null.
    #[must_use]
    pub fn is_chain_selection(&self) -> Option<bool> {
        self.state().map(UnstitchState::is_chain_selection)
    }

    /// `setInputFaces(faces, isChainSelection = true)` (§17.2) [RB]: the
    /// roll-back gate runs first; the stored entries are replaced by the
    /// expanded selection.
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to or is suppressed, or for
    /// a body an active Remove has removed.
    pub fn set_input_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: &[UnstitchEntity],
        is_chain_selection: bool,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        comp.check_body_inputs(&entity_bodies(faces))?;
        let expanded = expand_selection(comp, faces, is_chain_selection);
        if let Some(state) = comp.unstitch_state_mut(feature) {
            *state = UnstitchState::new(expanded.clone(), is_chain_selection);
        }
        crate::body_ops::recompute_with(comp, feature, |_, inputs| Ok(plan(inputs, &expanded)));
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
    /// directly (no input object).
    pub fn add(
        comp: &mut Component,
        faces: Vec<UnstitchEntity>,
        is_chain_selection: bool,
    ) -> Result<FeatureId, FeatureError> {
        add_unstitch(comp, faces, is_chain_selection)
    }

    /// §17.2 `add` from the raw API: a null collection fails with code 3.
    pub fn add_raw(
        comp: &mut Component,
        faces: Option<Vec<UnstitchEntity>>,
        is_chain_selection: bool,
    ) -> Result<FeatureId, FeatureError> {
        let Some(faces) = faces else {
            let err = FeatureError::NullArgument("faces");
            record_feature_error(&err);
            return Err(err);
        };
        add_unstitch(comp, faces, is_chain_selection)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§17.2)
// ---------------------------------------------------------------------------

/// §17.2 `add(faces, isChainSelection = true)`: the failed calls are recorded
/// into the last-error sink (§24) before they are returned.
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

/// The feature creation (§17.2): the state, holding the expanded selection,
/// is stored on parametric designs only (§6.3).
fn create_unstitch(
    comp: &mut Component,
    faces: &[UnstitchEntity],
    is_chain_selection: bool,
) -> Result<FeatureId, FeatureError> {
    // §3.5: a body an active Remove has removed is absent (code 3).
    comp.check_body_inputs(&entity_bodies(faces))?;
    let expanded = expand_selection(comp, faces, is_chain_selection);
    // The faces come apart as part of the creation.
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let planned = plan(&inputs, &expanded);
    let id = comp.add_feature(FeatureClass::Unstitch);
    if comp.is_parametric_component() {
        comp.set_unstitch_state(id, UnstitchState::new(expanded, is_chain_selection));
        comp.set_feature_inputs(id, inputs);
    }
    crate::body_ops::apply_planned(comp, id, planned)?;
    Ok(id)
}

/// The unstitch compute over the expanded entries.
fn plan(
    inputs: &crate::body_ops::InputSnapshot,
    entries: &[UnstitchEntity],
) -> Option<crate::body_ops::BodyOutcome> {
    let faces: Vec<FaceId> = entries
        .iter()
        .filter_map(|e| match e {
            UnstitchEntity::Face(f) => Some(*f),
            UnstitchEntity::Body(_) => None,
        })
        .collect();
    crate::surface_ops::plan_unstitch(inputs, &faces, &entity_bodies(entries))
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

    /// §17.2: `add` stores the entries (faces of unregistered bodies as given)
    /// and the chain flag; the feature is created and the collection counts it.
    #[test]
    fn add_stores_the_entries() {
        let mut comp = Component::new();
        let faces = vec![face(1), face(2), UnstitchEntity::Body(BodyId::new(7))];
        let id = add_unstitch(&mut comp, faces.clone(), true).unwrap();
        comp.roll_to(id).unwrap();
        let features = UnstitchFeatures::new(&comp);
        assert_eq!(features.count(), 1);
        let feature = features.item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.input_faces().unwrap(), Some(&faces[..]));
        assert_eq!(feature.is_chain_selection(), Some(true));
        assert_eq!(comp.feature(id).unwrap().name(), "UnStitch1");
        assert!(features.item_by_name("UnStitch1").is_some());
        assert!(features.item_by_name("UnStitch2").is_none());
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
        assert!(feature.input_faces().is_err());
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
        assert_eq!(comp.unstitch_state(id).unwrap().faces(), &[face(1)][..]);
        comp.roll_to(id).unwrap();
        assert!(
            UnstitchFeature::set_input_faces(&mut comp, id, &[face(2), face(3)], false).unwrap()
        );
        let feature = UnstitchFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.input_faces().unwrap(),
            Some(&[face(2), face(3)][..])
        );
        assert_eq!(feature.is_chain_selection(), Some(false));
    }

    /// The `inputFaces` read needs the roll-back.
    #[test]
    fn input_faces_read_is_gated() {
        let mut comp = Component::new();
        let id = add_unstitch(&mut comp, vec![face(1)], true).unwrap();
        let feature = UnstitchFeatures::new(&comp).item(0).unwrap();
        let err = feature.input_faces().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        let feature = UnstitchFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.input_faces().unwrap(), Some(&[face(1)][..]));
    }

    /// §17.2: an empty face list is accepted (no documented rule either way —
    /// the faces go straight into the state).
    #[test]
    fn add_empty_faces_accepted() {
        let mut comp = Component::new();
        let id = add_unstitch(&mut comp, vec![], true).unwrap();
        assert!(comp.unstitch_state(id).unwrap().faces().is_empty());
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
