//! The form feature family (A–L §17): the `FormFeatures` collection and the
//! `FormFeature` readback surface.
//!
//! A form feature is an empty T-Spline feature: it holds the form edit mode
//! toggled by `startEdit`/`finishEdit`, and the B-Rep regeneration `updateBRep`
//! triggers. `add` takes no arguments and creates an empty form (§17, §24.6
//! collection table).
//!
//! The T-Spline bodies and the manipulation manager (`tSplineBodies`,
//! PREVIEW `tSplineManager`) are the T-Spline map's scope
//! (tspline-mesh-volume.md, the `cw-tspline` crate); the state layer does not
//! model them and the bridge is a later integration step (CF-175). The
//! regeneration itself is the T-Spline kernel's work; the state layer models
//! the members' observed results only (B/G findings).
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in `UNCERTAIN.md`):
//! the unmodelled T-Spline members (CF-175) and the `finishEdit` failure text
//! (CF-176).

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ParamId;

// ---------------------------------------------------------------------------
// The stored state (§17)
// ---------------------------------------------------------------------------

/// The state stored per form feature (§17), on parametric designs only (§6.3
/// state pattern). Direct features carry no state: their state readbacks
/// return null.
///
/// The family allocates no role parameters (§24.6 has no Form row), so
/// `param_ids` is always empty; the field exists for the uniform state shape.
#[derive(Clone, Debug)]
pub struct FormState {
    /// The form edit mode, toggled by `startEdit`/`finishEdit` (§17).
    editing: bool,
    /// Always empty (§24.6: no role parameters for the family); the field
    /// exists for the uniform state shape.
    param_ids: Vec<ParamId>,
}

impl FormState {
    /// An empty form state (§17: a new form is an empty T-Spline feature and
    /// starts outside edit mode).
    #[must_use]
    pub fn new() -> Self {
        Self {
            editing: false,
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation; always
    /// empty for this family — §24.6).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<ParamId>) {
        self.param_ids = param_ids;
    }

    /// The form edit mode (§17).
    #[must_use]
    pub const fn is_editing(&self) -> bool {
        self.editing
    }

    /// The `startEdit`/`finishEdit` storage (the edit-mode path).
    pub fn set_editing(&mut self, editing: bool) {
        self.editing = editing;
    }
}

impl Default for FormState {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------------------
// The collection (§17)
// ---------------------------------------------------------------------------

/// The `FormFeatures` collection view (§17): `add`, `item`, `count`,
/// `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct FormFeatures<'a> {
    comp: &'a Component,
}

impl<'a> FormFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Form features in creation order (§1.2, U-GEN1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Form)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§17): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<FormFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(FormFeature::new(self.comp, id))
    }

    /// `count` (§17): the live form features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§17): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<FormFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(FormFeature::new(self.comp, id))
    }

    /// §17 `add()`: creates an empty form feature belonging to the component
    /// that owns this collection. See [`add_form`].
    ///
    /// # Errors
    /// The family has no documented `add` check (§17: "null on error" without
    /// a stated check); the failed calls are recorded into the last-error sink
    /// (§24).
    pub fn add(comp: &mut Component) -> Result<FeatureId, FeatureError> {
        add_form(comp)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§17)
// ---------------------------------------------------------------------------

/// §17 `add()`: the failed calls are recorded into the last-error sink (§24)
/// before they are returned.
///
/// # Errors
/// The family has no documented `add` check (§17).
pub fn add_form(comp: &mut Component) -> Result<FeatureId, FeatureError> {
    match create_form(comp) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§17): `add` takes no arguments (§24.6 collection
/// table) and has no documented check. The feature is created with **no** role
/// parameters (§24.6 has no Form row) and the state is stored on parametric
/// designs only (the §6.3 state pattern): a direct feature has no timeline
/// object, so its state readbacks return null.
fn create_form(comp: &mut Component) -> Result<FeatureId, FeatureError> {
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Form, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::Form, &[])
    };

    if comp.is_parametric_component() {
        let param_ids: Vec<ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh form feature is not live",
                ));
            }
        };
        let mut state = FormState::new();
        state.set_param_ids(param_ids);
        comp.set_form_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§17)
// ---------------------------------------------------------------------------

/// The `FormFeature` readback surface (§17).
///
/// §17 documents no state getters for the family (`tSplineBodies` and the
/// PREVIEW `tSplineManager` are the T-Spline map's scope, CF-175), so the view
/// carries the edit-mode members only; the stored mode reads through the
/// component accessor [`Component::form_state`].
#[derive(Clone, Copy, Debug)]
pub struct FormFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> FormFeature<'a> {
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

    fn state(&self) -> Option<&'a FormState> {
        self.comp.form_state(self.feature)
    }

    // -----------------------------------------------------------------------
    // The edit-mode members (§17)
    // -----------------------------------------------------------------------

    /// §17 `startEdit()`: puts the UI into form edit mode. No failure is
    /// documented for the mode entry itself (§24.7 lists only the request
    /// failures, which are compute-layer), so the member always returns true;
    /// the §1.4 `targetBaseFeature` sequence calls it between `finishEdit`.
    pub fn start_edit(comp: &mut Component, feature: FeatureId) -> bool {
        if let Some(s) = comp.form_state_mut(feature) {
            s.set_editing(true);
        }
        true
    }

    /// §17 `finishEdit()`: leaves form edit mode and regenerates the B-Rep.
    /// On a form outside edit mode the call fails with code 3 (finding B: two
    /// consecutive attempts on a new form both failed; §24.7: "`finishEdit`
    /// when no form is in edit"). The status text is the capture item
    /// (CF-176). The regeneration itself is the T-Spline kernel's work
    /// (CF-175).
    ///
    /// # Errors
    /// Code 3 when no form is in edit mode (the roll-back gate first, §1.6).
    pub fn finish_edit(comp: &mut Component, feature: FeatureId) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let editing = comp.form_state(feature).is_some_and(FormState::is_editing);
        if !editing {
            return Err(FeatureError::RequestFailed("no form in edit mode"));
        }
        if let Some(s) = comp.form_state_mut(feature) {
            s.set_editing(false);
        }
        Ok(true)
    }

    /// §17 `updateBRep()`: regenerates the B-Rep bodies from the current
    /// T-Splines **only when not in edit mode** (while editing, `finishEdit`
    /// does the regeneration). The regeneration itself is the T-Spline kernel's
    /// work (CF-175); the state layer reports the members' observed result —
    /// always true (B/G observed true in both modes) — after reading the edit
    /// mode, the regeneration's only condition.
    pub fn update_brep(&self) -> bool {
        // The edit mode is the regeneration condition (§17); the kernel work
        // is out of this layer's scope (CF-175). A direct feature carries no
        // state: no mode, the member still returns true.
        let _ = self.state().map(FormState::is_editing);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Component, add_form};

    #[test]
    fn add_creates_empty_form() {
        // §17: add takes no arguments; the new form is an empty T-Spline
        // feature outside edit mode.
        let mut comp = Component::new();
        let id = add_form(&mut comp).unwrap();
        let feature = FormFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        comp.roll_to(id).unwrap();
        assert!(!comp.form_state(id).unwrap().is_editing());
        assert_eq!(FormFeatures::new(&comp).count(), 1);
        // §24.6: no role parameters for the family.
        let feature = FormFeatures::new(&comp).item(0).unwrap();
        assert!(feature.feature().unwrap().parameters().is_empty());
        // The timeline name carries the running number (§1.2).
        assert_eq!(feature.feature().unwrap().name(), "Form1");
    }

    #[test]
    fn add_out_of_range_and_unknown_name() {
        let mut comp = Component::new();
        let _ = add_form(&mut comp).unwrap();
        assert!(matches!(
            FormFeatures::new(&comp).item(1),
            Err(crate::error::FeatureError::BadIndex)
        ));
        assert!(FormFeatures::new(&comp).item_by_name("nope").is_none());
        let feature = FormFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            FormFeatures::new(&comp)
                .item_by_name("Form1")
                .map(|f| f.id()),
            Some(feature.id())
        );
    }

    #[test]
    fn edit_mode_round_trip() {
        // §17: startEdit enters the mode, finishEdit leaves it; both return
        // true while the mode allows the call.
        let mut comp = Component::new();
        let id = add_form(&mut comp).unwrap();
        comp.roll_to(id).unwrap();
        assert!(FormFeature::start_edit(&mut comp, id));
        assert!(comp.form_state(id).unwrap().is_editing());
        assert!(FormFeature::finish_edit(&mut comp, id).unwrap());
        assert!(!comp.form_state(id).unwrap().is_editing());
    }

    #[test]
    fn finish_edit_outside_edit_mode_fails_code_3() {
        // §17 finding B: on a new form outside edit mode, both attempts to
        // finish fail with code 3 (§24.7: "finishEdit when no form is in
        // edit").
        let mut comp = Component::new();
        let id = add_form(&mut comp).unwrap();
        comp.roll_to(id).unwrap();
        let err = FormFeature::finish_edit(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::RequestFailed(_)));
        // The second attempt fails the same way.
        let err = FormFeature::finish_edit(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn update_brep_always_true() {
        // §17 finding G: updateBRep returned true in both modes (the check is
        // the return value only; the regeneration is the kernel's work).
        let mut comp = Component::new();
        let id = add_form(&mut comp).unwrap();
        comp.roll_to(id).unwrap();
        let feature = FormFeatures::new(&comp).item(0).unwrap();
        assert!(feature.update_brep());
        FormFeature::start_edit(&mut comp, id);
        let feature = FormFeatures::new(&comp).item(0).unwrap();
        assert!(feature.update_brep());
    }

    #[test]
    fn direct_form_has_null_state() {
        // §6.3: a direct feature carries no state; its state readback returns
        // null. The edit-mode members still answer: startEdit true, finishEdit
        // code 3 (the roll-back gate first — a direct feature has no timeline
        // object).
        let mut comp = Component::new_direct();
        let id = add_form(&mut comp).unwrap();
        assert!(comp.form_state(id).is_none());
        assert!(FormFeature::start_edit(&mut comp, id));
        assert!(FormFeature::new(&comp, id).update_brep());
        let err = FormFeature::finish_edit(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn delete_me_clears_state() {
        let mut comp = Component::new();
        let id = add_form(&mut comp).unwrap();
        comp.roll_to(id).unwrap();
        assert!(comp.delete_me(id).unwrap());
        assert_eq!(FormFeatures::new(&comp).count(), 0);
        assert!(comp.form_state(id).is_none());
    }
}
