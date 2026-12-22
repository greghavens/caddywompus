//! The copy/paste and cut/paste body feature families (A–L §19): the
//! `CopyPasteBodies`/`CutPasteBody` and `CutPasteBodies`/`CutPasteBody`
//! collections and readback surfaces, modelled on the settled §19 ground
//! truth.
//!
//! Settled facts modelled here:
//! - §19: **there is no input object.** Both collections offer `item`,
//!   `itemByName`, `count` and `add(sourceBody: Base)`; `sourceBody` is one
//!   BRepBody or an ObjectCollection of BRepBodies. The model takes the
//!   bodies as a plain `Vec<BodyId>`: the single-body form is the
//!   one-element list, and the `sourceBody` readback is a body list either
//!   way, so the two API forms are observationally identical at this layer.
//! - §19 behaviour (kernel semantics, doc-only): `CopyPasteBodies.add`
//!   **copies** the source bodies into the owning component;
//!   `CutPasteBodies.add` **moves** them — the source bodies are removed
//!   from their original component. The move itself is geometry: the
//!   API-layer model stores the source list verbatim and the removal is a
//!   compute-layer effect (U-CP2, §25: copy and cut both preserve world
//!   placement under translation and nested rotation+translation — a
//!   geometry-level fact, resolved, not modelled here).
//! - §19: "The collection may be empty or shorter than the original list if
//!   a source body was later deleted or consumed" — the stored list is a
//!   snapshot of the source at `add` time; later deletion of a source body
//!   is compute-layer behaviour, not modelled.
//! - §28 member list: the features expose **only** `sourceBody() ->
//!   ObjectCollection` — no `nativeObject`, no `createForAssemblyContext`
//!   (§1.3 lists neither paste class among the proxyable classes; the
//!   `is_proxyable` wiring in `feature.rs` is already settled and tested),
//!   and no setters.
//! - §1.6 gated-getter list settles the readback gate **asymmetrically**:
//!   `CutPasteBody.sourceBody` is listed (it checks `isRolledBack` directly
//!   and fails with code 3 when the marker is not immediately before the
//!   feature), while `CopyPasteBody.sourceBody` is **not** listed — the copy
//!   read runs no roll-back check, like the other ungated state readers
//!   (§6.3: null for a direct feature). §24.7 agrees: its row lists
//!   `CutPasteBody.sourceBody when the feature is not rolled back` and no
//!   CopyPasteBody failure beyond the general index-out-of-range rule. §19's
//!   [RB] mark on `sourceBody` is a doc artifact; §1.6/§24.7 (failure-site
//!   settled) take precedence (CF-163 pins the asymmetry).
//! - §24.7 failure rows: `CopyPasteBodies`, `CutPasteBodies` and
//!   `CutPasteBody` → index out of range (the §1.2 general rule, modelled by
//!   `item`); `CutPasteBody.sourceBody` when the feature is not rolled back
//!   (the gate above). No class-specific `add` failure is documented.
//! - No role parameters: §24.6 lists no roles for either family; the
//!   modeling classes are the paste-bodies record and the paste instance (§24.2,
//!   compute "none"). The family allocates no parameters at `add`.
//! - Name keys (§23.3): `FeatureCopyPasteBodies` and `FeatureCutPasteBodies`
//!   are **settled** (U-NM1: the paste-bodies record reads
//!   `FeatureCopyPasteBodies`). The alternate keys `FeatureCopyPaste` /
//!   `FeatureCutPaste` belong to the paste instance / the cut instance, which
//!   this crate does not model separately — which of the two modeling
//!   classes names the API feature's timeline name is UNCERTAIN (CF-159);
//!   the crate uses the settled `*Bodies` keys.
//! - §19 states **no** rule for an empty source list; the model accepts one
//!   at `add` (CF-160, following the surface delete face precedent CF-158
//!   and the delete face precedent CF-161).
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in
//! `UNCERTAIN.md`): the timeline-name source (CF-159), the empty source list
//! (CF-160) and the readback gate asymmetry (CF-163).

use cw_topology::BodyId;

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::feature::{Feature, FeatureClass, FeatureId};

// ---------------------------------------------------------------------------
// The feature states (§6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric copy/paste body feature (A–L §19).
/// Direct features carry no state (§6.3): their state readbacks return null.
///
/// The family allocates no role parameters (§24.6 has no row for it), so
/// `param_ids` is always empty; the field exists for the uniform state shape.
#[derive(Clone, Debug)]
pub struct CopyPasteState {
    source_bodies: Vec<BodyId>,
    /// Always empty (§24.6: no role parameters for the family).
    param_ids: Vec<crate::parameter::ParamId>,
}

impl CopyPasteState {
    fn new(source_bodies: &[BodyId]) -> Self {
        Self {
            source_bodies: source_bodies.to_vec(),
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation; always
    /// empty for this family — §24.6).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The source bodies (§19).
    #[must_use]
    pub fn source_bodies(&self) -> &[BodyId] {
        &self.source_bodies
    }
}

/// The stored state of a parametric cut/paste body feature (A–L §19).
/// Direct features carry no state (§6.3): their state readbacks return null.
///
/// The family allocates no role parameters (§24.6 has no row for it), so
/// `param_ids` is always empty; the field exists for the uniform state shape.
#[derive(Clone, Debug)]
pub struct CutPasteState {
    source_bodies: Vec<BodyId>,
    /// Always empty (§24.6: no role parameters for the family).
    param_ids: Vec<crate::parameter::ParamId>,
}

impl CutPasteState {
    fn new(source_bodies: &[BodyId]) -> Self {
        Self {
            source_bodies: source_bodies.to_vec(),
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation; always
    /// empty for this family — §24.6).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The source bodies (§19).
    #[must_use]
    pub fn source_bodies(&self) -> &[BodyId] {
        &self.source_bodies
    }
}

// ---------------------------------------------------------------------------
// The copy/paste collection (§19)
// ---------------------------------------------------------------------------

/// The `CopyPasteBodies` collection view (§19): `item`, `count`,
/// `itemByName`, `add`. There is no `createInput` — the family has no input
/// object (§1.2 "differ" table).
#[derive(Clone, Copy, Debug)]
pub struct CopyPasteBodies<'a> {
    comp: &'a Component,
}

impl<'a> CopyPasteBodies<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The CopyPasteBody features in creation order (§1.2, U-GEN1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::CopyPasteBodies)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§19): index out of range → code 3 (§1.2, §24.7).
    pub fn item(&self, index: usize) -> Result<CopyPasteBody<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(CopyPasteBody::new(self.comp, id))
    }

    /// `count` (§19): the live CopyPasteBody features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§19): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<CopyPasteBody<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(CopyPasteBody::new(self.comp, id))
    }

    /// §19 `add(sourceBody)`: creates the feature. See
    /// [`add_copy_paste_bodies`].
    pub fn add(comp: &mut Component, bodies: Vec<BodyId>) -> Result<FeatureId, FeatureError> {
        add_copy_paste_bodies(comp, bodies)
    }
}

// ---------------------------------------------------------------------------
// The cut/paste collection (§19)
// ---------------------------------------------------------------------------

/// The `CutPasteBodies` collection view (§19): `item`, `count`,
/// `itemByName`, `add`. There is no `createInput` — the family has no input
/// object (§1.2 "differ" table).
#[derive(Clone, Copy, Debug)]
pub struct CutPasteBodies<'a> {
    comp: &'a Component,
}

impl<'a> CutPasteBodies<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The CutPasteBody features in creation order (§1.2, U-GEN1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::CutPasteBodies)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§19): index out of range → code 3 (§1.2, §24.7).
    pub fn item(&self, index: usize) -> Result<CutPasteBody<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(CutPasteBody::new(self.comp, id))
    }

    /// `count` (§19): the live CutPasteBody features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§19): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<CutPasteBody<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(CutPasteBody::new(self.comp, id))
    }

    /// §19 `add(sourceBody)`: creates the feature. See
    /// [`add_cut_paste_bodies`].
    pub fn add(comp: &mut Component, bodies: Vec<BodyId>) -> Result<FeatureId, FeatureError> {
        add_cut_paste_bodies(comp, bodies)
    }
}

// ---------------------------------------------------------------------------
// The creation routines (§19)
// ---------------------------------------------------------------------------

/// §19 `add(sourceBody)` (copy): the failed calls are recorded into the
/// last-error sink (§24) before they are returned.
///
/// # Errors
/// §19 documents no `add` failure for the copy family (the paste compute is
/// "none", §24.2). The only modelled failure path is the
/// internal-validation guard below. A source body an active Remove has
/// removed is absent (§3.5) and fails with code 3. The family has no input object and no
/// role parameters, so the creation runs no argument check (§24.7 lists
/// none for the class).
pub fn add_copy_paste_bodies(
    comp: &mut Component,
    bodies: Vec<BodyId>,
) -> Result<FeatureId, FeatureError> {
    match create_paste_feature(comp, FeatureClass::CopyPasteBodies, &bodies) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// §19 `add(sourceBody)` (cut): the failed calls are recorded into the
/// last-error sink (§24) before they are returned.
///
/// # Errors
/// §19 documents no `add` failure for the cut family (the paste compute is
/// "none", §24.2). The only modelled failure path is the
/// internal-validation guard below. A source body an active Remove has
/// removed is absent (§3.5) and fails with code 3. The family has no input object and no
/// role parameters, so the creation runs no argument check (§24.7 lists
/// none for the class).
pub fn add_cut_paste_bodies(
    comp: &mut Component,
    bodies: Vec<BodyId>,
) -> Result<FeatureId, FeatureError> {
    match create_paste_feature(comp, FeatureClass::CutPasteBodies, &bodies) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The shared feature creation (§19): the bodies go straight into the state.
/// The family allocates **no** role parameters (§24.6 has no row for it), and
/// the state is stored on parametric designs only (the §6.3 state pattern): a
/// direct feature has no timeline object, so its state readbacks return null.
fn create_paste_feature(
    comp: &mut Component,
    class: FeatureClass,
    bodies: &[BodyId],
) -> Result<FeatureId, FeatureError> {
    // §3.5: a source body an active Remove has removed is absent in the
    // current timeline state, so it cannot be copied or cut (code 3).
    comp.check_body_inputs(bodies)?;
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(class, &[])
    } else {
        comp.add_feature_without_timeline(class, &[])
    };

    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh paste feature is not live",
                ));
            }
        };
        match class {
            FeatureClass::CopyPasteBodies => {
                let mut state = CopyPasteState::new(bodies);
                state.set_param_ids(param_ids);
                comp.set_copy_paste_state(id, state);
            }
            FeatureClass::CutPasteBodies => {
                let mut state = CutPasteState::new(bodies);
                state.set_param_ids(param_ids);
                comp.set_cut_paste_state(id, state);
            }
            _ => {
                return Err(FeatureError::InternalValidation(
                    "unexpected feature class for the paste creation path",
                ));
            }
        }
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature views (§19)
// ---------------------------------------------------------------------------

/// The `CopyPasteBody` readback surface (§19, §28): the only member is
/// `sourceBody`.
#[derive(Clone, Copy, Debug)]
pub struct CopyPasteBody<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> CopyPasteBody<'a> {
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

    fn state(&self) -> Option<&'a CopyPasteState> {
        self.comp.copy_paste_state(self.feature)
    }

    /// `sourceBody` (get, §19): the source bodies; null for a direct feature
    /// (§6.3). The getter runs **no** roll-back check — §1.6's gated-getter
    /// list does not include `CopyPasteBody.sourceBody`, and §24.7 lists no
    /// CopyPasteBody failure beyond the general rules (CF-163 pins the
    /// asymmetry with the gated cut readback below).
    #[must_use]
    pub fn source_body(&self) -> Option<&'a [BodyId]> {
        self.state().map(CopyPasteState::source_bodies)
    }
}

/// The `CutPasteBody` readback surface (§19, §28): the only member is
/// `sourceBody`.
#[derive(Clone, Copy, Debug)]
pub struct CutPasteBody<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> CutPasteBody<'a> {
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

    fn state(&self) -> Option<&'a CutPasteState> {
        self.comp.cut_paste_state(self.feature)
    }

    /// `sourceBody` (get, §19): the source bodies; an error when the marker
    /// is not immediately before the feature (§1.6: `CutPasteBody.sourceBody`
    /// is on the settled gated-getter list — it checks `isRolledBack`
    /// directly and fails with code 3; §24.7 agrees: "CutPasteBody.sourceBody
    /// when the feature is not rolled back"). A direct feature has no
    /// timeline object and fails the same way (§6.3 state pattern).
    pub fn source_body(&self) -> Result<&'a [BodyId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        self.state()
            .map(CutPasteState::source_bodies)
            .ok_or(FeatureError::EmptySlot)
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;
    use crate::{Component, add_copy_paste_bodies, add_cut_paste_bodies};

    fn bodies() -> Vec<BodyId> {
        vec![BodyId::new(0), BodyId::new(1)]
    }

    #[test]
    fn copy_add_stores_state_parametric() {
        // §19 documents no modelled add check: the creation succeeds and the
        // readback reports the stored bodies.
        let mut comp = Component::new();
        let id = add_copy_paste_bodies(&mut comp, bodies()).unwrap();
        let feature = CopyPasteBodies::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.source_body().unwrap(), &bodies()[..]);
        assert_eq!(CopyPasteBodies::new(&comp).count(), 1);
        // §24.6: no role parameters for the family.
        assert!(feature.feature().unwrap().parameters().is_empty());
        // The cut family is a separate class: the copy add did not create one.
        assert_eq!(CutPasteBodies::new(&comp).count(), 0);
    }

    #[test]
    fn cut_add_stores_state_parametric() {
        let mut comp = Component::new();
        let id = add_cut_paste_bodies(&mut comp, bodies()).unwrap();
        let feature = CutPasteBodies::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        comp.roll_to(id).unwrap();
        let feature = CutPasteBodies::new(&comp).item(0).unwrap();
        assert_eq!(feature.source_body().unwrap(), &bodies()[..]);
        assert_eq!(CutPasteBodies::new(&comp).count(), 1);
        assert!(feature.feature().unwrap().parameters().is_empty());
        assert_eq!(CopyPasteBodies::new(&comp).count(), 0);
    }

    #[test]
    fn single_body_form() {
        // §19 `sourceBody: Base`: one BRepBody or a collection — the
        // single-body form is the one-element list; the readback is a body
        // list either way.
        let mut comp = Component::new();
        add_copy_paste_bodies(&mut comp, vec![BodyId::new(3)]).unwrap();
        let id = CopyPasteBodies::new(&comp).item(0).unwrap().id();
        assert_eq!(
            CopyPasteBodies::new(&comp)
                .item(0)
                .unwrap()
                .source_body()
                .unwrap(),
            &[BodyId::new(3)][..]
        );
        let _ = id;
    }

    #[test]
    fn empty_source_list_accepted() {
        // CF-160: §19 states no empty-list rule; the model accepts an empty
        // source list at add (the surface delete face precedent CF-158).
        let mut comp = Component::new();
        add_copy_paste_bodies(&mut comp, Vec::new()).unwrap();
        assert_eq!(
            CopyPasteBodies::new(&comp)
                .item(0)
                .unwrap()
                .source_body()
                .unwrap(),
            &[][..]
        );
        add_cut_paste_bodies(&mut comp, Vec::new()).unwrap();
        let id = CutPasteBodies::new(&comp).item(0).unwrap().id();
        comp.roll_to(id).unwrap();
        assert_eq!(
            CutPasteBodies::new(&comp)
                .item(0)
                .unwrap()
                .source_body()
                .unwrap(),
            &[][..]
        );
    }

    #[test]
    fn copy_source_body_is_ungated() {
        // §1.6: `CopyPasteBody.sourceBody` is NOT on the gated-getter list —
        // the read succeeds regardless of the marker position (CF-163).
        let mut comp = Component::new();
        add_copy_paste_bodies(&mut comp, bodies()).unwrap();

        let feature = CopyPasteBodies::new(&comp).item(0).unwrap();
        assert_eq!(feature.source_body().unwrap(), &bodies()[..]);
        // Still ungated after the marker moves away.
        comp.set_timeline_marker(None);
        let feature = CopyPasteBodies::new(&comp).item(0).unwrap();
        assert_eq!(feature.source_body().unwrap(), &bodies()[..]);
    }

    #[test]
    fn cut_source_body_is_gated() {
        // §1.6 + §24.7: `CutPasteBody.sourceBody` checks isRolledBack
        // directly — code 3 when the marker is not immediately before the
        // feature (CF-163 pins the asymmetry with the copy read above).
        let mut comp = Component::new();
        let id = add_cut_paste_bodies(&mut comp, bodies()).unwrap();

        let feature = CutPasteBodies::new(&comp).item(0).unwrap();
        let err = feature.source_body().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(id).unwrap();
        let feature = CutPasteBodies::new(&comp).item(0).unwrap();
        assert_eq!(feature.source_body().unwrap(), &bodies()[..]);
    }

    #[test]
    fn direct_design_has_no_state() {
        // §6.3 state pattern: a direct feature has no state. The ungated copy
        // read returns null; the gated cut read fails with code 3 (the
        // direct-design case of §1.6) before the state is read.
        let mut comp = Component::new_direct();
        add_copy_paste_bodies(&mut comp, bodies()).unwrap();
        add_cut_paste_bodies(&mut comp, bodies()).unwrap();

        assert!(
            CopyPasteBodies::new(&comp)
                .item(0)
                .unwrap()
                .source_body()
                .is_none()
        );
        let err = CutPasteBodies::new(&comp)
            .item(0)
            .unwrap()
            .source_body()
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn collection_item_and_name() {
        // item out of range → code 3 (§1.2, §24.7); itemByName exact match
        // only; the two families have independent collections.
        let mut comp = Component::new();
        add_copy_paste_bodies(&mut comp, bodies()).unwrap();
        add_cut_paste_bodies(&mut comp, vec![BodyId::new(2)]).unwrap();
        let err = CopyPasteBodies::new(&comp).item(1).unwrap_err();
        assert!(matches!(err, FeatureError::BadIndex));
        let err = CutPasteBodies::new(&comp).item(1).unwrap_err();
        assert!(matches!(err, FeatureError::BadIndex));
        assert_eq!(CopyPasteBodies::new(&comp).count(), 1);
        assert_eq!(CutPasteBodies::new(&comp).count(), 1);
        let name = comp
            .feature(CopyPasteBodies::new(&comp).item(0).unwrap().id())
            .unwrap()
            .name()
            .to_owned();
        assert!(CopyPasteBodies::new(&comp).item_by_name(&name).is_some());
        assert!(CopyPasteBodies::new(&comp).item_by_name("nope").is_none());
    }

    #[test]
    fn class_index_and_identity() {
        // The paste families keep their settled indices 13/14; COUNT is now
        // 49 (the Web, volumetric, direct-edit and Sphere/Torus additions).
        // class_type is the settled §1.10 string; §1.3 lists neither paste
        // class among the proxyable classes. The name keys are settled
        // (U-NM1), unlike the M-Z surface utilities.
        assert_eq!(FeatureClass::CopyPasteBodies.index(), 13);
        assert_eq!(FeatureClass::CutPasteBodies.index(), 14);
        assert_eq!(FeatureClass::COUNT, 53);
        assert_eq!(
            FeatureClass::CopyPasteBodies.class_type(),
            "adsk::fusion::CopyPasteBody"
        );
        assert_eq!(
            FeatureClass::CutPasteBodies.class_type(),
            "adsk::fusion::CutPasteBody"
        );
        assert!(!FeatureClass::CopyPasteBodies.is_proxyable());
        assert!(!FeatureClass::CutPasteBodies.is_proxyable());
        assert_eq!(
            FeatureClass::CopyPasteBodies.default_name_key(),
            "FeatureCopyPasteBodies"
        );
        assert_eq!(
            FeatureClass::CutPasteBodies.default_name_key(),
            "FeatureCutPasteBodies"
        );
    }

    #[test]
    fn paste_features_have_no_other_members() {
        // §28: the only member of either feature is `sourceBody` — no
        // setters, no nativeObject/createForAssemblyContext (the view exposes
        // only the two readbacks above plus the shared base accessors).
        let mut comp = Component::new();
        add_copy_paste_bodies(&mut comp, bodies()).unwrap();
        let feature = CopyPasteBodies::new(&comp).item(0).unwrap();
        // The base record is reachable, but the family adds no state beyond
        // the stored body list.
        assert!(feature.feature().is_some());
        assert_eq!(feature.source_body().unwrap().len(), 2);
    }

    #[test]
    fn a_source_body_a_remove_has_removed_is_refused() {
        // §3.5: a removed body is absent from the end of its Remove onward,
        // so neither paste family can take it (code 3, recorded); rolled back
        // before the Remove it is a source again.
        let mut comp = Component::new();
        let gone = BodyId::new(77);
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        crate::error::clear_last_error();
        let err = add_copy_paste_bodies(&mut comp, vec![BodyId::new(1), gone]).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            crate::error::get_last_error().code(),
            FeatureErrorCode::BadApiCallError
        );
        let err = add_cut_paste_bodies(&mut comp, vec![gone]).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(CopyPasteBodies::new(&comp).count(), 0);

        comp.roll_to(remove).unwrap();
        assert!(add_copy_paste_bodies(&mut comp, vec![gone]).is_ok());
    }
}
