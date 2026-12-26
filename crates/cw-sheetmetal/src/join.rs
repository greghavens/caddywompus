//! §11 Join by Bend — the two-body join feature.
//!
//! The join takes two straight sheet-metal edges, one from each of two bodies, and
//! joins the bodies into one with a new bend between the chosen edges. The API
//! surface (§11 table): [`JoinByBendFeatures`] (the collection: `item`, `count`,
//! `itemByName`, `createInput`, `add`), [`JoinBendFeatureInput`] (the only members
//! are the two overrides — the edges cannot be read or changed on the input) and
//! [`JoinBendFeature`] (`edgeOne`/`edgeTwo` get/set with the roll-back, the
//! override getters and the standard feature members).
//!
//! Failure messages (code 3 unless noted):
//!
//! - `createInput` null edges: the edge-one message first, then the edge-two
//!   message;
//! - [`JoinByBendFeatures::add`], in order: an edge that does not resolve to a body
//!   of the design, both edges on the same body, then the compute's value passes
//!   (radius, then relief);
//! - the feature edge setters: the timeline must be rolled to immediately before
//!   the feature.
//!
//! The compute runs the value passes ([`join_bend_compute_check`]: the effective
//! radius, then the effective relief sized by [`join_relief_size`] and checked by
//! [`join_relief_check`]),
//! then resolves both edges (`JOIN_EDGE_LOST` when one no longer resolves) and
//! refuses two edges on one body (`JOIN_SAME_BODY`). It then builds the bend on a
//! copy of the first body, joins the second body's plate to it
//! (`JOIN_BEND_CONSUMES_PLATE` when the bend would use up a plate,
//! `JOIN_MERGE_FAILED` when the pieces do not unite) and removes the second body;
//! the first body keeps its identity. The edge order is part of the feature,
//! kept as the `edge_one`/`edge_two` fields.
//!
//! The standard feature members (`nativeObject`, `createForAssemblyContext`) are
//! not modeled, mirroring the crate's other feature types.

use std::cell::{OnceCell, RefCell};
use std::rc::{Rc, Weak};

use crate::body::EdgeRef;

use crate::enums::BendReliefShapes;
use crate::error::{SheetMetalError, failure};
use crate::flanges::{EffectiveRuleValues, effective_rule};
use crate::geometry;
use crate::overrides::{BendRadiusOverride, BendReliefOverride, OverrideHost};
use crate::parameters::{Numbers, ParameterStore, Scope, Slot, normalize};
use crate::rules::{RuleBinding, SheetMetalRule};
use crate::timeline::{BodySet, ComputeStep, NameClass, Timeline, TimelineObject};
use crate::value::api;

/// The null-edge message (first edge), from `createInput` and the feature setter.
const INVALID_EDGE_ONE_MSG: &str = "a join needs its first edge";
/// The null-edge message (second edge), from `createInput` and the feature setter.
const INVALID_EDGE_TWO_MSG: &str = "a join needs its second edge";
/// The add refusal for an edge that does not resolve to a body of the design.
const PARENT_BODIES_MSG: &str = "the joined edges do not lie on sheet-metal bodies";
/// The add refusal for two edges on one body.
const DIFFERENT_BODIES_MSG: &str = "the joined edges must lie on two different bodies";
/// The feature edge setters' roll-back message.
const ROLL_BACK_MSG: &str = "roll the timeline back to just before this join to change its edges";
/// §11 the join compute's radius floor (cm) — an effective radius below it, or
/// not finite, fails with `JOIN_RADIUS_TOO_SMALL`.
const MIN_JOIN_BEND_RADIUS_CM: f64 = 0.001;
/// §11: the fixed relief width and depth a **Tear** relief is built with, cm.
const TEAR_RELIEF_SIZE_CM: f64 = 0.001;

/// [`JoinBendId`]: the feature identity of a created join.
///
/// The crate models sheet-metal features standalone, so it uses its own id type:
/// `cw_features::FeatureId` is not constructible outside its own crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct JoinBendId(u32);

impl JoinBendId {
    /// Wraps a raw collection index.
    #[must_use]
    pub const fn new(index: u32) -> Self {
        Self(index)
    }

    /// The raw collection index.
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }
}

// ---------------------------------------------------------------------------
// §11 the compute model (free functions — the compute is separated from `add`,
// mirroring the hem compute check and the flange rule/override validation)
// ---------------------------------------------------------------------------

/// §11 the effective rule/override values the join compute validates, in cm.
///
/// The effective radius is the override when it is active, otherwise the
/// component rule's `bendRadius`; the relief comes from the feature's relief
/// override when it is active, otherwise from the rule (shape, width, depth,
/// minimum remnant). Resolving the pairs is the caller's job (§5).
#[derive(Clone, Debug)]
pub struct JoinBendComputeValues {
    /// The effective bend radius (rule or override), cm.
    pub bend_radius: f64,
    /// The effective bend relief shape.
    pub relief_shape: BendReliefShapes,
    /// The relief width, cm.
    pub relief_width: f64,
    /// The relief depth, cm.
    pub relief_depth: f64,
    /// The relief remnant, cm.
    pub relief_remnant: f64,
}

impl Default for JoinBendComputeValues {
    fn default() -> Self {
        Self {
            bend_radius: 0.0,
            relief_shape: BendReliefShapes::Tear,
            relief_width: 0.0,
            relief_depth: 0.0,
            relief_remnant: 0.0,
        }
    }
}

/// §11 the value passes of the join compute, in order: the effective radius
/// (the override when active, otherwise the component rule's `bendRadius`)
/// fails with `JOIN_RADIUS_TOO_SMALL` when it is below **0.001 cm** (0.01 mm)
/// or above the largest finite value (+∞; NaN passes this test); then the effective relief, sized by [`join_relief_size`],
/// fails with `JOIN_RELIEF_INVALID` when [`join_relief_check`] refuses it.
/// Returns the first failing identifier, or `None` when both pass.
#[must_use]
pub fn join_bend_compute_check(values: &JoinBendComputeValues) -> Option<&'static str> {
    // The comparison shape lets NaN through (both comparisons are false) and fails +∞.
    let r = values.bend_radius;
    if r < MIN_JOIN_BEND_RADIUS_CM || f64::MAX < r {
        return Some(failure::JOIN_RADIUS_TOO_SMALL);
    }
    let (width, depth) = join_relief_size(
        values.relief_shape,
        values.relief_width,
        values.relief_depth,
    );
    if !join_relief_check(values.relief_shape, width, depth, values.relief_remnant) {
        return Some(failure::JOIN_RELIEF_INVALID);
    }
    None
}

/// §11: the relief width and depth the bend is built with. A **Tear** relief
/// replaces both with a fixed **0.001 cm**; the other shapes keep their values.
/// The remnant is always used as stored.
#[must_use]
pub const fn join_relief_size(shape: BendReliefShapes, width: f64, depth: f64) -> (f64, f64) {
    if matches!(shape, BendReliefShapes::Tear) {
        (TEAR_RELIEF_SIZE_CM, TEAR_RELIEF_SIZE_CM)
    } else {
        (width, depth)
    }
}

/// The relief the join's bend can be built with: no negative width, depth or remnant;
/// a Round relief also needs a nonzero width and a depth of at least half the width,
/// and a Straight relief a nonzero width and depth. A Tear relief has no further
/// requirement. Returns true when the relief passes.
#[must_use]
pub const fn join_relief_check(
    shape: BendReliefShapes,
    width: f64,
    depth: f64,
    remnant: f64,
) -> bool {
    // NaN fails: the gate needs each value to compare at or above zero.
    if !(0.0 <= width && 0.0 <= depth && 0.0 <= remnant) {
        return false;
    }
    match shape {
        BendReliefShapes::Round => width != 0.0 && width * 0.5 <= depth,
        BendReliefShapes::Straight => width != 0.0 && depth != 0.0,
        BendReliefShapes::Tear => true,
    }
}

// ---------------------------------------------------------------------------
// §11 JoinBendFeatureInput
// ---------------------------------------------------------------------------

/// §11: the join input — the only members are the two overrides; the edges
/// cannot be read or changed on the input (the input is created by
/// [`JoinByBendFeatures::create_join_by_bend_feature_input`] with both edges
/// required, so a join input without an edge cannot be built).
#[derive(Clone, Debug)]
pub struct JoinBendFeatureInput {
    edge_one: EdgeRef,
    edge_two: EdgeRef,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
}

impl JoinBendFeatureInput {
    /// Builds the input from the factory (both edges required — §11).
    fn new(edge_one: EdgeRef, edge_two: EdgeRef) -> Self {
        Self {
            edge_one,
            edge_two,
            bend_radius_override: BendRadiusOverride::input(),
            bend_relief_override: BendReliefOverride::input(),
        }
    }

    /// `bendRadiusOverride` (§11): the input-side override (temporary —
    /// §5.2/§1.6).
    #[must_use]
    pub const fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// `bendReliefOverride` (§11): the input-side override (temporary —
    /// §5.3/§1.6).
    #[must_use]
    pub const fn bend_relief_override(&self) -> &BendReliefOverride {
        &self.bend_relief_override
    }

    /// The mutable bend-radius override, for setting the value before `add`.
    #[must_use]
    pub fn bend_radius_override_mut(&mut self) -> &mut BendRadiusOverride {
        &mut self.bend_radius_override
    }

    /// The mutable bend-relief override, for setting the values before `add`.
    #[must_use]
    pub fn bend_relief_override_mut(&mut self) -> &mut BendReliefOverride {
        &mut self.bend_relief_override
    }
}

// ---------------------------------------------------------------------------
// §11 JoinBendFeature
// ---------------------------------------------------------------------------

/// The one record every handle of a created join shares.
#[derive(Debug)]
struct JoinRecord {
    id: JoinBendId,
    name: String,
    timeline: TimelineObject,
    edge_one: EdgeRef,
    edge_two: EdgeRef,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
    /// The parameters that hold the override values (a join has no values of its own).
    numbers: Numbers,
}

/// The join values parameters hold, in creation order: the active bend-radius override,
/// then the active bend-relief override.
fn override_slots<'a>(
    radius: &'a mut BendRadiusOverride,
    relief: &'a mut BendReliefOverride,
) -> Vec<Slot<'a>> {
    let mut rank = 0;
    let mut slots = radius.slots(&mut rank);
    slots.extend(relief.slots(&mut rank));
    slots
}

impl JoinRecord {
    /// Brings the join's parameters in line with its overrides.
    fn reconcile(&mut self) {
        let timeline = self.timeline.timeline();
        let entry = self.timeline.entry();
        let slots = override_slots(
            &mut self.bend_radius_override,
            &mut self.bend_relief_override,
        );
        self.numbers.reconcile(&timeline, entry, slots);
    }
}

/// The collection state the feature handles see.
#[derive(Debug, Default)]
struct JoinShared {
    records: Vec<Rc<RefCell<JoinRecord>>>,
    active_rule: RuleBinding,
}

/// The value passes of a join's compute (§11): the effective bend radius (the active
/// override's evaluated value, otherwise the rule's `bendRadius`) and the effective
/// bend relief (the active relief override, otherwise the rule's relief) through
/// [`join_bend_compute_check`]. Returns the effective radius.
fn join_compute(
    bend_radius_override: &BendRadiusOverride,
    bend_relief_override: &BendReliefOverride,
    rule: &SheetMetalRule,
    scope: &Scope,
) -> Result<f64, SheetMetalError> {
    let mut effective = EffectiveRuleValues::from_rule(rule)?;
    effective
        .apply_bend_radius(bend_radius_override, scope)
        .map_err(|_| SheetMetalError::BadApi(failure::JOIN_RADIUS_TOO_SMALL))?;
    effective
        .apply_bend_relief(bend_relief_override, scope)
        .map_err(|_| SheetMetalError::BadApi(failure::JOIN_RELIEF_INVALID))?;
    let values = JoinBendComputeValues {
        bend_radius: effective.bend_radius,
        relief_shape: effective.relief_shape,
        relief_width: effective.relief_width,
        relief_depth: effective.relief_depth,
        relief_remnant: effective.relief_remnant,
    };
    match join_bend_compute_check(&values) {
        Some(failure) => Err(SheetMetalError::BadApi(failure)),
        None => Ok(effective.bend_radius),
    }
}

/// The geometric step of a join: the second edge's body is joined into the first edge's
/// body with a bend of the effective radius, and the second body goes away.
struct JoinStep {
    record: OnceCell<Weak<RefCell<JoinRecord>>>,
    initial: (EdgeRef, EdgeRef, BendRadiusOverride, BendReliefOverride),
    shared: Weak<RefCell<JoinShared>>,
}

impl ComputeStep for JoinStep {
    fn compute(
        &self,
        bodies: &mut BodySet,
        parameters: &ParameterStore,
    ) -> Result<(), SheetMetalError> {
        let (one, two, radius_override, relief_override) =
            match self.record.get().and_then(Weak::upgrade) {
                Some(record) => {
                    let record = record.borrow();
                    (
                        record.edge_one,
                        record.edge_two,
                        record.bend_radius_override.clone(),
                        record.bend_relief_override.clone(),
                    )
                }
                None => self.initial.clone(),
            };
        let rule = self
            .shared
            .upgrade()
            .map_or_else(SheetMetalRule::fail_safe, |shared| {
                effective_rule(shared.borrow().active_rule.rule())
            });
        let scope = parameters.scope(Some(rule.thickness().value()?));
        let radius = join_compute(&radius_override, &relief_override, &rule, &scope)?;
        let lost = || SheetMetalError::Compute(failure::JOIN_EDGE_LOST);
        bodies.body_of_edge(one).ok_or_else(lost)?;
        let other = bodies.body_of_edge(two).ok_or_else(lost)?.clone();
        if one.body() == two.body() {
            return Err(SheetMetalError::Compute(failure::JOIN_SAME_BODY));
        }
        let mut body = bodies.take_copy(one.body()).ok_or_else(lost)?;
        geometry::join_by_bend(
            &mut body,
            one,
            &other,
            two,
            geometry::BendValues {
                radius,
                k_factor: rule.k_factor(),
            },
        )?;
        bodies.remove(two.body());
        bodies.replace(body)
    }
}

/// §11: the created join feature — a handle onto the one record the collection keeps,
/// so `add`, `item`, `itemByName` and every clone see the same state.
///
/// The edge setters refuse a null edge, then need the timeline marker immediately
/// before the feature ([`JoinBendFeature::timeline_object`] → `roll_to(true)`);
/// otherwise they fail with `ROLL_BACK_MSG` (code 3) and change nothing. A changed
/// edge is checked when the timeline next computes the join.
#[derive(Clone, Debug)]
pub struct JoinBendFeature {
    record: Rc<RefCell<JoinRecord>>,
}

impl JoinBendFeature {
    /// The feature identity.
    #[must_use]
    pub fn id(&self) -> JoinBendId {
        self.record.borrow().id
    }

    /// The timeline name.
    #[must_use]
    pub fn name(&self) -> String {
        self.record.borrow().name.clone()
    }

    /// `timelineObject`: the feature's node in its timeline.
    #[must_use]
    pub fn timeline_object(&self) -> TimelineObject {
        self.record.borrow().timeline.clone()
    }

    /// `edgeOne` (§11): get.
    #[must_use]
    pub fn edge_one(&self) -> EdgeRef {
        self.record.borrow().edge_one
    }

    fn set_edge(
        &self,
        edge: Option<EdgeRef>,
        missing: &'static str,
        set: impl FnOnce(&mut JoinRecord, EdgeRef),
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let Some(edge) = edge else {
                return Err(SheetMetalError::BadApi(missing));
            };
            self.record.borrow().timeline.edit_gate(ROLL_BACK_MSG)?;
            set(&mut self.record.borrow_mut(), edge);
            Ok(true)
        })
    }

    /// `edgeOne(value)` (§11): set. A null edge is refused first, then the edit
    /// gate needs the roll-back.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] (code 3) with the edge-one message for a null
    /// edge, otherwise the roll-back or suppressed message.
    pub fn set_edge_one(&self, edge: Option<EdgeRef>) -> Result<bool, SheetMetalError> {
        self.set_edge(edge, INVALID_EDGE_ONE_MSG, |record, edge| {
            record.edge_one = edge;
        })
    }

    /// `edgeTwo` (§11): get.
    #[must_use]
    pub fn edge_two(&self) -> EdgeRef {
        self.record.borrow().edge_two
    }

    /// `edgeTwo(value)` (§11): set. A null edge is refused first, then the edit
    /// gate needs the roll-back.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] (code 3) with the edge-two message for a null
    /// edge, otherwise the roll-back or suppressed message.
    pub fn set_edge_two(&self, edge: Option<EdgeRef>) -> Result<bool, SheetMetalError> {
        self.set_edge(edge, INVALID_EDGE_TWO_MSG, |record, edge| {
            record.edge_two = edge;
        })
    }

    /// `bendRadiusOverride` (§11): the feature's override, a live view whose changes edit
    /// the feature (they need the roll-back, §1.10).
    #[must_use]
    pub fn bend_radius_override(&self) -> BendRadiusOverride {
        let (read, write) = (self.clone(), self.clone());
        BendRadiusOverride::hosted(OverrideHost::new(
            self.record.borrow().timeline.timeline(),
            move || read.record.borrow().bend_radius_override.clone(),
            move |change| write.edit_record(|record| change(&mut record.bend_radius_override)),
        ))
    }

    /// `bendReliefOverride` (§11): the feature's override, a live view.
    #[must_use]
    pub fn bend_relief_override(&self) -> BendReliefOverride {
        let (read, write) = (self.clone(), self.clone());
        BendReliefOverride::hosted(OverrideHost::new(
            self.record.borrow().timeline.timeline(),
            move || read.record.borrow().bend_relief_override.clone(),
            move |change| write.edit_record(|record| change(&mut record.bend_relief_override)),
        ))
    }

    /// An override change: needs the roll-back (§1.10).
    fn edit_record(&self, change: impl FnOnce(&mut JoinRecord)) -> Result<(), SheetMetalError> {
        api(|| {
            let timeline = self.record.borrow().timeline.clone();
            timeline.edit_gate(ROLL_BACK_MSG)?;
            let mut record = self.record.borrow_mut();
            change(&mut record);
            let JoinRecord {
                bend_radius_override,
                bend_relief_override,
                ..
            } = &mut *record;
            normalize(override_slots(bend_radius_override, bend_relief_override));
            record.reconcile();
            Ok(())
        })
    }
}

// ---------------------------------------------------------------------------
// §11 JoinByBendFeatures (collection)
// ---------------------------------------------------------------------------

/// §11: the join feature collection (`item`, `count`, `itemByName`,
/// `createInput`, `add`).
///
/// `add` runs the compute's radius pass against the rule set with
/// [`JoinByBendFeatures::set_active_rule`], or the fail-safe rule when none is set
/// (§4.4).
#[derive(Debug, Default)]
pub struct JoinByBendFeatures {
    shared: Rc<RefCell<JoinShared>>,
    timeline: Timeline,
}

impl JoinByBendFeatures {
    /// An empty collection with a timeline of its own.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// An empty collection whose features go into `timeline`.
    #[must_use]
    pub fn with_timeline(timeline: &Timeline) -> Self {
        Self {
            shared: Rc::default(),
            timeline: timeline.clone(),
        }
    }

    /// The timeline the collection's features sit in.
    #[must_use]
    pub fn timeline(&self) -> Timeline {
        self.timeline.clone()
    }

    /// Sets the rule `add` validates against; `None` falls back to the fail-safe rule
    /// (§4.4).
    ///
    /// While set, the rule is used by the component: its `isUsed` reads true and its
    /// `deleteMe` is refused (§4.2).
    pub fn set_active_rule(&mut self, rule: Option<SheetMetalRule>) {
        self.shared.borrow_mut().active_rule.set(rule);
    }

    /// `count` (§11).
    #[must_use]
    pub fn count(&self) -> usize {
        self.shared.borrow().records.len()
    }

    /// `item` (§11): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<JoinBendFeature> {
        let record = Rc::clone(self.shared.borrow().records.get(index)?);
        Some(JoinBendFeature { record })
    }

    /// `itemByName` (§11): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<JoinBendFeature> {
        let record = self
            .shared
            .borrow()
            .records
            .iter()
            .find(|record| record.borrow().name == name)
            .cloned()?;
        Some(JoinBendFeature { record })
    }

    /// `createInput(edgeOne, edgeTwo)` (§11): the factory — both edges required
    /// (`INVALID_EDGE_ONE_MSG` checked first, then `INVALID_EDGE_TWO_MSG`,
    /// code 3). The factory does not look at the bodies; `add` does.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing null-edge message
    /// (code 3).
    pub fn create_join_by_bend_feature_input(
        &self,
        edge_one: Option<EdgeRef>,
        edge_two: Option<EdgeRef>,
    ) -> Result<JoinBendFeatureInput, SheetMetalError> {
        api(|| {
            let Some(edge_one) = edge_one else {
                return Err(SheetMetalError::BadApi(INVALID_EDGE_ONE_MSG));
            };
            let Some(edge_two) = edge_two else {
                return Err(SheetMetalError::BadApi(INVALID_EDGE_TWO_MSG));
            };
            Ok(JoinBendFeatureInput::new(edge_one, edge_two))
        })
    }

    /// `add(input)` (§11): creates the join feature.
    ///
    /// The checks run in order, all code 3: both edges must resolve to bodies of
    /// the design at the marker (`PARENT_BODIES_MSG`), the two bodies must differ
    /// (`DIFFERENT_BODIES_MSG`), then the compute's value passes run over the
    /// effective radius and relief: a radius below 0.001 cm, or one that does not
    /// evaluate, fails with `JOIN_RADIUS_TOO_SMALL`, and a relief the bend check
    /// refuses fails with `JOIN_RELIEF_INVALID`. The unset-edge checks cannot be
    /// reached, since the typed factory requires both edges. Nothing is added on a
    /// failure.
    ///
    /// The feature keeps feature-side copies of the input's overrides (`isTemporary`
    /// false, §1.6) and goes into the timeline at the marker.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing check.
    pub fn add(&mut self, input: JoinBendFeatureInput) -> Result<JoinBendFeature, SheetMetalError> {
        api(|| {
            let (one, two) = (input.edge_one, input.edge_two);
            self.timeline.with_bodies(|bodies| {
                if bodies.body_of_edge(one).is_none() || bodies.body_of_edge(two).is_none() {
                    return Err(SheetMetalError::BadApi(PARENT_BODIES_MSG));
                }
                if one.body() == two.body() {
                    return Err(SheetMetalError::BadApi(DIFFERENT_BODIES_MSG));
                }
                Ok(())
            })?;
            let rule = effective_rule(self.shared.borrow().active_rule.rule());
            // The join computes with the values its parameters will hold.
            let mut bend_radius_override = input.bend_radius_override.materialized();
            let mut bend_relief_override = input.bend_relief_override.materialized();
            normalize(override_slots(
                &mut bend_radius_override,
                &mut bend_relief_override,
            ));
            let scope = self.timeline.scope(Some(rule.thickness().value()?));
            join_compute(&bend_radius_override, &bend_relief_override, &rule, &scope)?;
            let step = Rc::new(JoinStep {
                record: OnceCell::new(),
                initial: (
                    one,
                    two,
                    bend_radius_override.clone(),
                    bend_relief_override.clone(),
                ),
                shared: Rc::downgrade(&self.shared),
            });
            let timeline = self.timeline.add_step(step.clone())?;
            let mut shared = self.shared.borrow_mut();
            let name = format!(
                "Join by bend{}",
                self.timeline.take_name_number(NameClass::Join)
            );
            let record = Rc::new(RefCell::new(JoinRecord {
                id: JoinBendId::new(shared.records.len() as u32),
                name,
                timeline,
                edge_one: input.edge_one,
                edge_two: input.edge_two,
                bend_radius_override,
                bend_relief_override,
                numbers: Numbers::default(),
            }));
            let _ = step.record.set(Rc::downgrade(&record));
            shared.records.push(Rc::clone(&record));
            // The rule enters the design before the override values become parameters.
            shared.active_rule.enter_design(&self.timeline)?;
            drop(shared);
            record.borrow_mut().reconcile();
            Ok(JoinBendFeature { record })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::held;
    use cw_features::{FeatureErrorCode, ValueInput};

    fn real(value: f64) -> ValueInput {
        ValueInput::Real(value)
    }

    #[test]
    fn create_input_null_literals() {
        // §11 messages: edge one first, then edge two.
        let features = JoinByBendFeatures::new();
        let err = features
            .create_join_by_bend_feature_input(None, Some(crate::testing::loose_edge(2)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_EDGE_ONE_MSG);
        let err = features
            .create_join_by_bend_feature_input(Some(crate::testing::loose_edge(1)), None)
            .unwrap_err();
        assert_eq!(err.message(), INVALID_EDGE_TWO_MSG);
    }

    #[test]
    fn input_members_and_defaults() {
        // §11: the only members are the two overrides; both are temporary and
        // inactive at creation.
        let features = JoinByBendFeatures::new();
        let input = features
            .create_join_by_bend_feature_input(
                Some(crate::testing::loose_edge(1)),
                Some(crate::testing::loose_edge(2)),
            )
            .unwrap();
        assert!(input.bend_radius_override().is_temporary());
        assert!(!input.bend_radius_override().is_overridden());
        assert!(input.bend_relief_override().is_temporary());
        assert!(!input.bend_relief_override().is_overridden());
        // A bend relief override starts as Tear.
        assert_eq!(input.bend_relief_override().shape(), BendReliefShapes::Tear);
    }

    #[test]
    fn add_copies_edges_and_naming() {
        // §11: the feature carries the input's edges; the name comes from
        // the join counter.
        let timeline = Timeline::new();
        let mut features = JoinByBendFeatures::with_timeline(&timeline);
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        let input = features
            .create_join_by_bend_feature_input(Some(one), Some(two))
            .unwrap();
        let first = features.add(input).unwrap();
        assert_eq!(first.edge_one(), one);
        assert_eq!(first.edge_two(), two);
        assert_eq!(first.name(), "Join by bend1");
        assert_eq!(first.id(), JoinBendId::new(0));
        let (one, two) = crate::testing::join_pair(&timeline, 20.0);
        let input = features
            .create_join_by_bend_feature_input(Some(one), Some(two))
            .unwrap();
        let second = features.add(input).unwrap();
        assert_eq!(second.name(), "Join by bend2");
        assert_eq!(features.count(), 2);
        assert!(features.item_by_name("Join by bend2").is_some());
        // The edge setters need the roll-back.
        let (one, two) = crate::testing::join_pair(&timeline, 40.0);
        let feature = features
            .add(
                features
                    .create_join_by_bend_feature_input(Some(one), Some(two))
                    .unwrap(),
            )
            .unwrap();
        let err = feature
            .set_edge_one(Some(crate::testing::loose_edge(7)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), ROLL_BACK_MSG);
        assert_eq!(feature.edge_one(), one);
        // A null edge is refused before the roll-back is looked at.
        assert_eq!(
            feature.set_edge_two(None).unwrap_err().message(),
            INVALID_EDGE_TWO_MSG
        );
        assert!(feature.timeline_object().roll_to(true));
        assert_eq!(
            feature.set_edge_one(None).unwrap_err().message(),
            INVALID_EDGE_ONE_MSG
        );
        assert!(
            feature
                .set_edge_one(Some(crate::testing::loose_edge(7)))
                .unwrap()
        );
        assert!(
            feature
                .set_edge_two(Some(crate::testing::loose_edge(8)))
                .unwrap()
        );
        assert_eq!(feature.edge_one(), crate::testing::loose_edge(7));
        assert_eq!(feature.edge_two(), crate::testing::loose_edge(8));
    }

    #[test]
    fn override_transfer() {
        // §11: an active input override activates the feature-side override with
        // the same values; an inactive one stays inactive.
        let timeline = Timeline::new();
        let mut features = JoinByBendFeatures::with_timeline(&timeline);
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        let mut input = features
            .create_join_by_bend_feature_input(Some(one), Some(two))
            .unwrap();
        assert!(
            input
                .bend_radius_override_mut()
                .set_override(Some(real(0.5)))
                .unwrap()
        );
        assert!(
            input
                .bend_relief_override_mut()
                .set_override(
                    BendReliefShapes::Straight,
                    Some(real(0.2)),
                    Some(real(0.1)),
                    Some(real(0.05))
                )
                .unwrap()
        );
        let feature = features.add(input).unwrap();
        assert!(!feature.bend_radius_override().is_temporary());
        assert!(feature.bend_radius_override().is_overridden());
        assert_eq!(
            held(feature.bend_radius_override().bend_radius()),
            Some(real(0.5))
        );
        assert!(feature.bend_relief_override().is_overridden());
        assert_eq!(
            feature.bend_relief_override().shape(),
            BendReliefShapes::Straight
        );
        assert_eq!(
            held(feature.bend_relief_override().width()),
            Some(real(0.2))
        );
        assert_eq!(
            held(feature.bend_relief_override().depth()),
            Some(real(0.1))
        );
        assert_eq!(
            held(feature.bend_relief_override().remnant()),
            Some(real(0.05))
        );
        // A fresh input without overrides: the feature's overrides stay inactive.
        let timeline = Timeline::new();
        let mut features = JoinByBendFeatures::with_timeline(&timeline);
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        let input = features
            .create_join_by_bend_feature_input(Some(one), Some(two))
            .unwrap();
        let feature = features.add(input).unwrap();
        assert!(!feature.bend_radius_override().is_overridden());
        assert!(!feature.bend_relief_override().is_overridden());
        assert!(feature.bend_radius_override().bend_radius().is_none());
    }

    #[test]
    fn radius_check_boundaries() {
        // §11: below 0.001 cm or above the largest finite value fails with
        // JOIN_RADIUS_TOO_SMALL; 0.001 itself and NaN (both comparisons false) pass.
        let values = JoinBendComputeValues {
            bend_radius: 0.0,
            ..Default::default()
        };
        assert_eq!(
            join_bend_compute_check(&values),
            Some(failure::JOIN_RADIUS_TOO_SMALL)
        );
        let values = JoinBendComputeValues {
            bend_radius: 1e-6,
            ..Default::default()
        };
        assert_eq!(
            join_bend_compute_check(&values),
            Some(failure::JOIN_RADIUS_TOO_SMALL)
        );
        let values = JoinBendComputeValues {
            bend_radius: 0.001,
            ..Default::default()
        };
        assert_eq!(join_bend_compute_check(&values), None);
        let values = JoinBendComputeValues {
            bend_radius: f64::NAN,
            ..Default::default()
        };
        assert_eq!(join_bend_compute_check(&values), None);
        let values = JoinBendComputeValues {
            bend_radius: f64::INFINITY,
            ..Default::default()
        };
        assert_eq!(
            join_bend_compute_check(&values),
            Some(failure::JOIN_RADIUS_TOO_SMALL)
        );
    }
    #[test]
    fn tear_size_substitution() {
        // §11: a Tear relief is built with width and depth both 0.001 cm; the
        // other shapes keep their sizes.
        assert_eq!(
            join_relief_size(BendReliefShapes::Tear, 5.0, 4.0),
            (0.001, 0.001)
        );
        assert_eq!(
            join_relief_size(BendReliefShapes::Straight, 5.0, 4.0),
            (5.0, 4.0)
        );
        assert_eq!(
            join_relief_size(BendReliefShapes::Round, 0.0, 0.0),
            (0.0, 0.0)
        );
    }

    #[test]
    fn relief_check_boundaries() {
        use BendReliefShapes::{Round, Straight, Tear};
        // Negative values fail whatever the shape.
        assert!(!join_relief_check(Round, -1.0, 1.0, 0.0));
        assert!(!join_relief_check(Round, 1.0, -1.0, 0.0));
        assert!(!join_relief_check(Tear, 1.0, 1.0, -0.1));
        // NaN fails the same gate.
        assert!(!join_relief_check(Tear, f64::NAN, 1.0, 0.0));
        assert!(!join_relief_check(Straight, 1.0, f64::NAN, 0.0));
        assert!(!join_relief_check(Round, 1.0, 1.0, f64::NAN));
        // Round: a nonzero width and a depth of at least half of it.
        assert!(!join_relief_check(Round, 0.0, 1.0, 0.0));
        assert!(!join_relief_check(Round, 1.0, 0.49, 0.0));
        assert!(join_relief_check(Round, 1.0, 0.5, 0.0));
        assert!(join_relief_check(Round, 1.0, 2.0, 0.0));
        // Straight: a nonzero width and depth.
        assert!(!join_relief_check(Straight, 0.0, 0.001, 0.0));
        assert!(!join_relief_check(Straight, 1.0, 0.0, 0.0));
        assert!(join_relief_check(Straight, 1.0, 0.001, 0.0));
        // Tear: only the negative check applies.
        assert!(join_relief_check(Tear, 0.0, 0.0, 0.0));
    }

    #[test]
    fn compute_check_runs_the_relief_after_the_radius() {
        // A Round relief shallower than half its width fails the relief pass; a
        // bad radius is reported first. A Tear relief always passes, whatever
        // its stored sizes, since both are replaced.
        let round = JoinBendComputeValues {
            bend_radius: 0.1,
            relief_shape: BendReliefShapes::Round,
            relief_width: 1.0,
            relief_depth: 0.4,
            relief_remnant: 0.0,
        };
        assert_eq!(
            join_bend_compute_check(&round),
            Some(failure::JOIN_RELIEF_INVALID)
        );
        let bad_radius = JoinBendComputeValues {
            bend_radius: 0.0,
            ..round.clone()
        };
        assert_eq!(
            join_bend_compute_check(&bad_radius),
            Some(failure::JOIN_RADIUS_TOO_SMALL)
        );
        let tear = JoinBendComputeValues {
            relief_shape: BendReliefShapes::Tear,
            relief_width: 0.0,
            relief_depth: 0.0,
            ..round.clone()
        };
        assert_eq!(join_bend_compute_check(&tear), None);
        // Straight needs a nonzero width and depth.
        let straight = JoinBendComputeValues {
            relief_shape: BendReliefShapes::Straight,
            relief_width: 0.2,
            relief_depth: 0.0,
            ..round
        };
        assert_eq!(
            join_bend_compute_check(&straight),
            Some(failure::JOIN_RELIEF_INVALID)
        );
    }

    #[test]
    fn add_checks_the_bodies_before_the_values() {
        // §11 at add: an edge that is not on a body of the design is refused, then
        // two edges on one body; nothing is added.
        let timeline = Timeline::new();
        let mut features = JoinByBendFeatures::with_timeline(&timeline);
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        let input = features
            .create_join_by_bend_feature_input(Some(one), Some(crate::testing::loose_edge(9)))
            .unwrap();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), PARENT_BODIES_MSG);
        let other_edge_of_one =
            crate::testing::edge_anywhere(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
        let input = features
            .create_join_by_bend_feature_input(Some(one), Some(other_edge_of_one))
            .unwrap();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), DIFFERENT_BODIES_MSG);
        assert_eq!(features.count(), 0);
        let input = features
            .create_join_by_bend_feature_input(Some(one), Some(two))
            .unwrap();
        assert!(features.add(input).is_ok());
    }

    #[test]
    fn add_runs_the_relief_pass() {
        // An active Round relief override shallower than half its width fails the
        // relief pass at add (code 3); nothing is added.
        let timeline = Timeline::new();
        let mut features = JoinByBendFeatures::with_timeline(&timeline);
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        let mut input = features
            .create_join_by_bend_feature_input(Some(one), Some(two))
            .unwrap();
        input
            .bend_relief_override_mut()
            .set_override(
                BendReliefShapes::Round,
                Some(real(0.2)),
                Some(real(0.05)),
                Some(real(0.0)),
            )
            .unwrap();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), failure::JOIN_RELIEF_INVALID);
        assert_eq!(features.count(), 0);
    }

    #[test]
    fn add_runs_the_radius_pass() {
        // §11 at add: an override radius of 0.0005 cm is below the 0.001 cm floor and
        // fails with the radius identifier (code 3); nothing is added. An expression
        // radius is evaluated ("0.05 mm" is 0.005 cm, so it passes).
        let timeline = Timeline::new();
        let mut features = JoinByBendFeatures::with_timeline(&timeline);
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        let mut input = features
            .create_join_by_bend_feature_input(Some(one), Some(two))
            .unwrap();
        input
            .bend_radius_override_mut()
            .set_override(Some(real(0.0005)))
            .unwrap();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), failure::JOIN_RADIUS_TOO_SMALL);
        assert_eq!(features.count(), 0);
        let mut input = features
            .create_join_by_bend_feature_input(Some(one), Some(two))
            .unwrap();
        input
            .bend_radius_override_mut()
            .set_override(Some(ValueInput::Expression("0.05 mm".to_owned())))
            .unwrap();
        assert!(features.add(input).is_ok());
        // The fail-safe rule's own radius passes.
        let (one, two) = crate::testing::join_pair(&timeline, 20.0);
        let input = features
            .create_join_by_bend_feature_input(Some(one), Some(two))
            .unwrap();
        assert!(features.add(input).is_ok());
    }

    #[test]
    fn a_join_bends_the_second_plate_onto_the_first() {
        // The 10 × 6 plate (z 0..0.25) and the plate standing at y 7..7.25 from z = 1
        // meet at a quarter bend of inner radius R = 0.25 centred at y = 6.75, z = 0.5:
        // the first plate runs on to y = 6.75 and the second down to z = 0.5.
        let timeline = Timeline::new();
        let mut features = JoinByBendFeatures::with_timeline(&timeline);
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        assert_eq!(timeline.bodies().len(), 2);
        features
            .add(
                features
                    .create_join_by_bend_feature_input(Some(one), Some(two))
                    .unwrap(),
            )
            .unwrap();
        let bodies = timeline.bodies();
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].key(), one.body());
        crate::testing::assert_bounds(&timeline, [0.0, 0.0, 0.0, 10.0, 7.25, 5.0]);
        let allowance = std::f64::consts::FRAC_PI_2 * 0.36;
        let expected = 10.0 * (6.75 + allowance + 4.5);
        assert!((bodies[0].flat_area() - expected).abs() < 1e-9);
        // Both edges on one body: add refuses them.
        let timeline = crate::testing::plate();
        let mut features = JoinByBendFeatures::with_timeline(&timeline);
        let near = crate::testing::edge(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
        let input = features
            .create_join_by_bend_feature_input(
                Some(crate::testing::far_bottom_edge(&timeline)),
                Some(near),
            )
            .unwrap();
        assert_eq!(
            features.add(input).unwrap_err().message(),
            DIFFERENT_BODIES_MSG
        );
    }

    #[test]
    fn an_edit_onto_one_body_fails_the_compute() {
        // An edge edited onto the first edge's body passes the setter; the next
        // compute reports the same-body failure.
        let timeline = Timeline::new();
        let mut features = JoinByBendFeatures::with_timeline(&timeline);
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        let feature = features
            .add(
                features
                    .create_join_by_bend_feature_input(Some(one), Some(two))
                    .unwrap(),
            )
            .unwrap();
        assert!(feature.timeline_object().compute_error().is_none());
        assert!(feature.timeline_object().roll_to(true));
        let near = crate::testing::edge_anywhere(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
        assert!(feature.set_edge_two(Some(near)).unwrap());
        timeline.move_to_end();
        assert_eq!(
            feature.timeline_object().compute_error(),
            Some(SheetMetalError::Compute(failure::JOIN_SAME_BODY))
        );
    }

    #[test]
    fn handles_share_one_record() {
        // An edge edited through the handle add returned reads back through item.
        let timeline = Timeline::new();
        let mut features = JoinByBendFeatures::with_timeline(&timeline);
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        let feature = features
            .add(
                features
                    .create_join_by_bend_feature_input(Some(one), Some(two))
                    .unwrap(),
            )
            .unwrap();
        feature.timeline_object().roll_to(true);
        feature
            .set_edge_two(Some(crate::testing::loose_edge(9)))
            .unwrap();
        assert_eq!(
            features.item(0).unwrap().edge_two(),
            crate::testing::loose_edge(9)
        );
        assert_eq!(
            features.item_by_name("Join by bend1").unwrap().edge_two(),
            crate::testing::loose_edge(9)
        );
    }

    #[test]
    fn feature_overrides_are_live_views() {
        // The feature's override edits the feature: refused at the end of the timeline,
        // applied when rolled back, and seen through every handle.
        let timeline = Timeline::new();
        let mut features = JoinByBendFeatures::with_timeline(&timeline);
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        let feature = features
            .add(
                features
                    .create_join_by_bend_feature_input(Some(one), Some(two))
                    .unwrap(),
            )
            .unwrap();
        let mut view = feature.bend_radius_override();
        assert!(!view.is_temporary());
        let err = view.set_override(Some(real(0.5))).unwrap_err();
        assert_eq!(err.message(), ROLL_BACK_MSG);
        assert!(
            !features
                .item(0)
                .unwrap()
                .bend_radius_override()
                .is_overridden()
        );
        assert!(feature.timeline_object().roll_to(true));
        assert!(view.set_override(Some(real(0.5))).unwrap());
        let other = features.item(0).unwrap().bend_radius_override();
        assert!(other.is_overridden());
        assert_eq!(held(other.bend_radius()), Some(real(0.5)));
        assert!(feature.bend_relief_override().clear_override().unwrap());
    }
}
