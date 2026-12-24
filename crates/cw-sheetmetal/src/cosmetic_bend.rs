//! §14 Cosmetic bend: the [`CosmeticBendFeatures`] collection of a flat pattern, the
//! [`CosmeticBendFeatureInput`] its factory produces and the created
//! [`CosmeticBendFeature`].
//!
//! A cosmetic bend lives inside a flat pattern ([`crate::FlatPattern::cosmetic_bend_features`]).
//! It marks a bend on the flat along a reference line drawn on the flat's top face,
//! without folding anything: either a press-brake bend with an angle, or a crease. The
//! marked line shows in the flat pattern's `bendLinesBody` (on the top face, then the same
//! line on the bottom face) and `getBendInfo` reports it with the feature's direction flag
//! and its angle — the press-brake angle, or a quarter turn for a crease.
//!
//! **Input.** The factory needs the reference line; a press-brake input takes its angle
//! from the factory (a quarter turn when none is given), a crease input ignores the angle
//! argument. The input starts as a crease with no angle, the direction up, empty notes and
//! the bend-radius override off. `setToPressBrake` and `setToCrease` both turn the
//! override off.
//!
//! **Checks**, in order, when the bend is added and every time it computes:
//! 1. no reference line → [`failure::COSMETIC_LINE_MISSING`], and nothing else is checked;
//! 2. the angle `a` (radians, both bend types) must satisfy `0 < a ≤ 2π`, so NaN fails →
//!    [`failure::COSMETIC_ANGLE_OUT_OF_RANGE`]; the checks go on;
//! 3. an active radius override below zero → [`failure::COSMETIC_RADIUS_NEGATIVE`] (zero
//!    passes);
//! 4. the line is laid on the flat: it must meet the top faces in one connected piece
//!    ([`failure::COSMETIC_LINE_OFF_FLAT`]); a line that runs past the flat is cut back to
//!    the part over it, and a line of zero length marks nothing and fails nothing.
//!
//! One failing value check is reported alone, several together in check order.
//!
//! **Feature.** The getters need a design that keeps its history; the setters and the
//! redefines are edits of the feature: they need the flat pattern's timeline marker
//! immediately before the feature, and the edited bend must pass the value checks before
//! it is written. The radius is the override's when it is on, else the bend radius of the
//! collection's active rule.

use std::cell::{OnceCell, RefCell};
use std::f64::consts::{FRAC_PI_2, TAU};
use std::rc::{Rc, Weak};

use cw_features::ValueInput;
use cw_math::Point3;

use crate::enums::CosmeticBendTypes;
use crate::error::{SheetMetalError, failure};
use crate::flanges::effective_rule;
use crate::geometry::{self, FlatLayout, FlatLine};
use crate::overrides::{BendRadiusOverride, OverrideHost};
use crate::parameters::{
    Display, Numbers, ParameterStore, Quantity, Scope, SheetMetalParameter, Slot, normalize,
};
use crate::rules::{RuleBinding, SheetMetalRule};
use crate::timeline::{
    BodySet, CANNOT_BE_EDITED_MSG, ComputeStep, NameClass, Timeline, TimelineObject,
};
use crate::value::{self, api};
use cw_features::RollBackState;

/// The factory and input-setter refusal of a missing reference line.
const REFERENCE_LINE_NEEDED_MSG: &str = "a cosmetic bend needs its reference line";
/// The input angle setter's refusal of a missing angle.
const ANGLE_NEEDED_MSG: &str = "the cosmetic bend angle needs a value";
/// The refusal of a press-brake switch without an angle.
const PRESS_BRAKE_ANGLE_NEEDED_MSG: &str = "a press-brake cosmetic bend needs its angle";
/// The feature getters' refusal in a design that keeps no history.
const HISTORY_BASED_MSG: &str = "this member needs a design that keeps its history";
/// The feature reference-line setter's refusal of a missing line (code 2, checked before
/// the edit gate).
const LINE_VALUE_NEEDED: &str = "the reference line needs a value";
/// The angle a press-brake bend gets when the factory is given none: a quarter turn.
const DEFAULT_PRESS_BRAKE_ANGLE: f64 = FRAC_PI_2;
/// The angle the flat pattern reports for a crease: a quarter turn.
const CREASE_REPORTED_ANGLE: f64 = FRAC_PI_2;
/// The base word of a cosmetic bend's default name.
const BASE_NAME: &str = "CosmeticBend";

/// [`CosmeticBendId`]: the feature identity of a created cosmetic bend.
///
/// The crate models sheet-metal features standalone, so it uses its own id type:
/// `cw_features::FeatureId` is not constructible outside its own crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct CosmeticBendId(u32);

impl CosmeticBendId {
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

/// The reference line of a cosmetic bend: a sketch line on the flat pattern's top face, by
/// its two end points in the flat pattern's model space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CosmeticBendLine {
    start: Point3,
    end: Point3,
}

impl CosmeticBendLine {
    /// The line from `start` to `end`.
    #[must_use]
    pub const fn new(start: Point3, end: Point3) -> Self {
        Self { start, end }
    }

    /// The start point.
    #[must_use]
    pub const fn start(self) -> Point3 {
        self.start
    }

    /// The end point.
    #[must_use]
    pub const fn end(self) -> Point3 {
        self.end
    }
}

// ---------------------------------------------------------------------------
// §14.2 CosmeticBendFeatureInput
// ---------------------------------------------------------------------------

/// §14.2: the input the collection factory produces.
#[derive(Clone, Debug)]
pub struct CosmeticBendFeatureInput {
    reference_line: Option<CosmeticBendLine>,
    bend_type: CosmeticBendTypes,
    angle: Option<ValueInput>,
    is_direction_up: bool,
    notes: String,
    bend_radius_override: BendRadiusOverride,
}

impl CosmeticBendFeatureInput {
    /// The defaults: no line, a crease with no angle, direction up, empty notes, the
    /// override off.
    fn new() -> Self {
        Self {
            reference_line: None,
            bend_type: CosmeticBendTypes::Crease,
            angle: None,
            is_direction_up: true,
            notes: String::new(),
            bend_radius_override: BendRadiusOverride::input(),
        }
    }

    /// `referenceLine` (§14.2): get.
    #[must_use]
    pub const fn reference_line(&self) -> Option<CosmeticBendLine> {
        self.reference_line
    }

    /// `referenceLine` (§14.2): set.
    ///
    /// # Errors
    /// Code 3 for a missing line.
    pub fn set_reference_line(
        &mut self,
        line: Option<CosmeticBendLine>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let line = line.ok_or(SheetMetalError::BadApi(REFERENCE_LINE_NEEDED_MSG))?;
            self.reference_line = Some(line);
            Ok(true)
        })
    }

    /// `bendType` (§14.2): get — changed by `setToPressBrake` and `setToCrease`.
    #[must_use]
    pub const fn bend_type(&self) -> CosmeticBendTypes {
        self.bend_type
    }

    /// `angle` (§14.2): get — null until set.
    #[must_use]
    pub const fn angle(&self) -> Option<&ValueInput> {
        self.angle.as_ref()
    }

    /// `angle` (§14.2): set; the bend type stays.
    ///
    /// # Errors
    /// Code 3 for a missing angle.
    pub fn set_angle(&mut self, angle: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        api(|| {
            let angle = angle.ok_or(SheetMetalError::BadApi(ANGLE_NEEDED_MSG))?;
            self.angle = Some(angle);
            Ok(true)
        })
    }

    /// `setToPressBrake(angle)` (§14.2): a press-brake bend with this angle; the radius
    /// override is turned off.
    ///
    /// # Errors
    /// Code 3 for a missing angle.
    pub fn set_to_press_brake(
        &mut self,
        angle: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let angle = angle.ok_or(SheetMetalError::BadApi(PRESS_BRAKE_ANGLE_NEEDED_MSG))?;
            self.bend_type = CosmeticBendTypes::PressBrake;
            self.angle = Some(angle);
            self.bend_radius_override.clear_override()?;
            Ok(true)
        })
    }

    /// `setToCrease` (§14.2): a crease; the radius override is turned off (a crease has no
    /// radius) and the angle stays.
    pub fn set_to_crease(&mut self) -> bool {
        self.bend_type = CosmeticBendTypes::Crease;
        // An input's override clears without an edit, so this cannot fail.
        let _ = self.bend_radius_override.clear_override();
        true
    }

    /// `isDirectionUp` (§14.2): get — default true.
    #[must_use]
    pub const fn is_direction_up(&self) -> bool {
        self.is_direction_up
    }

    /// `isDirectionUp` (§14.2): set.
    pub const fn set_is_direction_up(&mut self, value: bool) -> bool {
        self.is_direction_up = value;
        true
    }

    /// `notes` (§14.2): get — default empty.
    #[must_use]
    pub fn notes(&self) -> &str {
        &self.notes
    }

    /// `notes` (§14.2): set.
    pub fn set_notes(&mut self, value: &str) -> bool {
        value.clone_into(&mut self.notes);
        true
    }

    /// `bendRadiusOverride` (§14.2): never null; default off.
    #[must_use]
    pub const fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// The mutable bend-radius override, for setting the value before `add`.
    #[must_use]
    pub fn bend_radius_override_mut(&mut self) -> &mut BendRadiusOverride {
        &mut self.bend_radius_override
    }
}

// ---------------------------------------------------------------------------
// The bend's state, its checks and its line
// ---------------------------------------------------------------------------

/// What a created cosmetic bend stores.
#[derive(Clone, Debug)]
struct CosmeticState {
    reference_line: Option<CosmeticBendLine>,
    bend_type: CosmeticBendTypes,
    /// The angle; a bend made without one holds a quarter turn.
    angle: ValueInput,
    is_direction_up: bool,
    notes: String,
    bend_radius_override: BendRadiusOverride,
}

impl CosmeticState {
    /// The values parameters hold, in creation order: the angle, then the active radius
    /// override.
    fn slots(&mut self) -> Vec<Slot<'_>> {
        let mut rank = 1;
        let mut slots = vec![Slot {
            role: "BendAngle",
            ordinal: 0,
            quantity: Quantity::Angle,
            display: Display::Radians,
            rank: Some(0),
            value: &mut self.angle,
        }];
        slots.extend(self.bend_radius_override.slots(&mut rank));
        slots
    }
}

/// The evaluated values of a bend that passed its value checks.
#[derive(Clone, Copy, Debug)]
struct CosmeticValues {
    /// The angle (radians).
    angle: f64,
    /// The radius the bend is marked with (cm).
    radius: f64,
}

/// The value checks (module doc steps 1–3): every failure in check order, or the values.
fn check_values(
    state: &CosmeticState,
    rule: &SheetMetalRule,
    scope: &Scope,
) -> Result<CosmeticValues, Vec<&'static str>> {
    if state.reference_line.is_none() {
        return Err(vec![failure::COSMETIC_LINE_MISSING]);
    }
    let mut failures = Vec::new();
    let angle = scope
        .evaluate(&state.angle, value::ANGLE)
        .unwrap_or(f64::NAN);
    if !(0.0 < angle && angle <= TAU) {
        failures.push(failure::COSMETIC_ANGLE_OUT_OF_RANGE);
    }
    let radius = if state.bend_radius_override.is_overridden() {
        let radius = state
            .bend_radius_override
            .stored_radius()
            .and_then(|r| scope.evaluate(&r, value::LENGTH))
            .unwrap_or(f64::NAN);
        if radius < 0.0 {
            failures.push(failure::COSMETIC_RADIUS_NEGATIVE);
        }
        radius
    } else {
        rule.bend_radius().value().unwrap_or(0.0)
    };
    if failures.is_empty() {
        Ok(CosmeticValues { angle, radius })
    } else {
        Err(failures)
    }
}

/// The failures as one error: alone, or together in check order.
fn failures_error(failures: Vec<&'static str>) -> SheetMetalError {
    match failures.as_slice() {
        [only] => SheetMetalError::Compute(only),
        _ => SheetMetalError::ComputeAll(failures),
    }
}

/// A cosmetic bend line on a flat pattern: the line on the top face and on the bottom
/// face, the direction flag and the angle the pattern reports.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CosmeticLine {
    pub(crate) top: FlatLine,
    pub(crate) bottom: FlatLine,
    pub(crate) is_direction_up: bool,
    /// The angle `getBendInfo` reports (radians).
    pub(crate) angle: f64,
    /// The bend type.
    pub(crate) bend_type: CosmeticBendTypes,
    /// The radius the bend is marked with (cm).
    pub(crate) radius: f64,
}

/// Checks the bend and lays its line on the flat: `Ok(None)` for a line of zero length.
fn bend_line(
    layout: &FlatLayout,
    state: &CosmeticState,
    rule: &SheetMetalRule,
    scope: &Scope,
) -> Result<Option<CosmeticLine>, SheetMetalError> {
    let values = check_values(state, rule, scope).map_err(failures_error)?;
    let line = state
        .reference_line
        .ok_or(SheetMetalError::Compute(failure::COSMETIC_LINE_MISSING))?;
    let Some((top, bottom)) = geometry::cosmetic_bend_line(layout, line.start, line.end)? else {
        return Ok(None);
    };
    Ok(Some(CosmeticLine {
        top,
        bottom,
        is_direction_up: state.is_direction_up,
        angle: match state.bend_type {
            CosmeticBendTypes::PressBrake => values.angle,
            CosmeticBendTypes::Crease => CREASE_REPORTED_ANGLE,
        },
        bend_type: state.bend_type,
        radius: values.radius,
    }))
}

/// A cosmetic bend's step in the flat pattern's timeline: the bend as it stands (the one it
/// was added with until the record exists), checked and laid on the flat.
struct CosmeticStep {
    record: OnceCell<Weak<RefCell<CosmeticRecord>>>,
    initial: CosmeticState,
    shared: Weak<RefCell<CosmeticShared>>,
}

impl ComputeStep for CosmeticStep {
    fn compute(
        &self,
        _bodies: &mut BodySet,
        parameters: &ParameterStore,
    ) -> Result<(), SheetMetalError> {
        let state = match self.record.get().and_then(Weak::upgrade) {
            Some(record) => record.borrow().state.clone(),
            None => self.initial.clone(),
        };
        let shared = self
            .shared
            .upgrade()
            .ok_or(SheetMetalError::Compute(failure::FLAT_NOT_SOLVED))?;
        let shared = shared.borrow();
        let rule = effective_rule(shared.active_rule.rule());
        let scope = parameters.scope(Some(rule.thickness().value()?));
        bend_line(&shared.layout, &state, &rule, &scope).map(|_| ())
    }
}

// ---------------------------------------------------------------------------
// §14.3 CosmeticBendFeature
// ---------------------------------------------------------------------------

/// The one record every handle of a created cosmetic bend shares.
#[derive(Debug)]
struct CosmeticRecord {
    id: CosmeticBendId,
    name: String,
    timeline: TimelineObject,
    state: CosmeticState,
    history_based: bool,
    /// The parameters that hold the angle and the override value.
    numbers: Numbers,
}

impl CosmeticRecord {
    /// Brings the bend's parameters in line with its state.
    fn reconcile(&mut self) {
        let timeline = self.timeline.timeline();
        let entry = self.timeline.entry();
        self.numbers.reconcile(&timeline, entry, self.state.slots());
    }
}

/// The collection state the feature handles and the flat pattern see.
#[derive(Debug)]
struct CosmeticShared {
    records: Vec<Rc<RefCell<CosmeticRecord>>>,
    active_rule: RuleBinding,
    /// The flat the bends are laid on.
    layout: Rc<FlatLayout>,
}

/// §14.3: the created cosmetic bend — a handle onto the one record the collection keeps,
/// so `add`, `item`, `itemByName` and every clone see the same state.
#[derive(Clone, Debug)]
pub struct CosmeticBendFeature {
    record: Rc<RefCell<CosmeticRecord>>,
    shared: Rc<RefCell<CosmeticShared>>,
}

impl CosmeticBendFeature {
    /// The edit pattern: the roll-back gate, `edit` on a candidate copy of the bend, the
    /// value checks of the candidate, then the write.
    fn edit<R>(
        &self,
        edit: impl FnOnce(&mut CosmeticState) -> Result<R, SheetMetalError>,
    ) -> Result<R, SheetMetalError> {
        self.record
            .borrow()
            .timeline
            .edit_gate(CANNOT_BE_EDITED_MSG)?;
        let mut candidate = self.record.borrow().state.clone();
        let result = edit(&mut candidate)?;
        normalize(candidate.slots());
        let rule = effective_rule(self.shared.borrow().active_rule.rule());
        let timeline = self.record.borrow().timeline.timeline();
        let scope = timeline.scope(Some(rule.thickness().value()?));
        check_values(&candidate, &rule, &scope).map_err(failures_error)?;
        let mut record = self.record.borrow_mut();
        record.state = candidate;
        record.reconcile();
        Ok(result)
    }

    /// The history gate of the getters.
    fn read<R>(&self, read: impl FnOnce(&CosmeticState) -> R) -> Result<R, SheetMetalError> {
        api(|| {
            let record = self.record.borrow();
            if !record.history_based {
                return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
            }
            Ok(read(&record.state))
        })
    }

    /// The feature identity.
    #[must_use]
    pub fn id(&self) -> CosmeticBendId {
        self.record.borrow().id
    }

    /// The feature name.
    #[must_use]
    pub fn name(&self) -> String {
        self.record.borrow().name.clone()
    }

    /// `timelineObject`: the feature's node in the flat pattern's timeline.
    #[must_use]
    pub fn timeline_object(&self) -> TimelineObject {
        self.record.borrow().timeline.clone()
    }

    /// Whether the feature's design keeps its history; the getters need it.
    #[must_use]
    pub fn is_history_based(&self) -> bool {
        self.record.borrow().history_based
    }

    /// Sets whether the feature's design keeps its history.
    pub fn set_history_based(&self, history_based: bool) {
        self.record.borrow_mut().history_based = history_based;
    }

    /// `referenceLine` (§14.3): get.
    ///
    /// # Errors
    /// Code 3 in a design that keeps no history.
    pub fn reference_line(&self) -> Result<Option<CosmeticBendLine>, SheetMetalError> {
        self.read(|state| state.reference_line)
    }

    /// `referenceLine` (§14.3): set — a missing line fails first (code 2), then the edit.
    ///
    /// # Errors
    /// Code 2 for a missing line; code 3 for the roll-back gate or a failing check.
    pub fn set_reference_line(
        &self,
        line: Option<CosmeticBendLine>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let line = line.ok_or(SheetMetalError::InternalValidation(LINE_VALUE_NEEDED))?;
            self.edit(|state| {
                state.reference_line = Some(line);
                Ok(true)
            })
        })
    }

    /// `bendType` (§14.3): get.
    ///
    /// # Errors
    /// Code 3 in a design that keeps no history.
    pub fn bend_type(&self) -> Result<CosmeticBendTypes, SheetMetalError> {
        self.read(|state| state.bend_type)
    }

    /// `angle` (§14.3): the angle parameter, for both bend types.
    ///
    /// # Errors
    /// Code 3 in a design that keeps no history.
    pub fn angle(&self) -> Result<Option<SheetMetalParameter>, SheetMetalError> {
        self.read(|_| ())?;
        let record = self.record.borrow();
        Ok(record
            .numbers
            .parameter(&record.timeline.timeline(), "BendAngle", 0))
    }

    /// `isDirectionUp` (§14.3): get.
    ///
    /// # Errors
    /// Code 3 in a design that keeps no history.
    pub fn is_direction_up(&self) -> Result<bool, SheetMetalError> {
        self.read(|state| state.is_direction_up)
    }

    /// `isDirectionUp` (§14.3): set — an edit.
    ///
    /// # Errors
    /// Code 3 for the roll-back gate or a failing check.
    pub fn set_is_direction_up(&self, value: bool) -> Result<bool, SheetMetalError> {
        api(|| {
            self.edit(|state| {
                state.is_direction_up = value;
                Ok(true)
            })
        })
    }

    /// `notes` (§14.3): get.
    ///
    /// # Errors
    /// Code 3 in a design that keeps no history.
    pub fn notes(&self) -> Result<String, SheetMetalError> {
        self.read(|state| state.notes.clone())
    }

    /// `notes` (§14.3): set — an edit.
    ///
    /// # Errors
    /// Code 3 for the roll-back gate or a failing check.
    pub fn set_notes(&self, value: &str) -> Result<bool, SheetMetalError> {
        api(|| {
            self.edit(|state| {
                value.clone_into(&mut state.notes);
                Ok(true)
            })
        })
    }

    /// `bendRadiusOverride` (§14.3): the feature's override, a live view whose changes
    /// edit the feature.
    ///
    /// # Errors
    /// Code 3 in a design that keeps no history.
    pub fn bend_radius_override(&self) -> Result<BendRadiusOverride, SheetMetalError> {
        self.read(|_| ())?;
        let (read, write) = (self.clone(), self.clone());
        Ok(BendRadiusOverride::hosted(OverrideHost::new(
            self.record.borrow().timeline.timeline(),
            move || read.record.borrow().state.bend_radius_override.clone(),
            move |change| {
                api(|| {
                    write.edit(|state| {
                        change(&mut state.bend_radius_override);
                        Ok(())
                    })
                })
            },
        )))
    }

    /// `bendRadiusOverride` (§14.3): set — an edit that copies `value`: an active source
    /// turns the feature's override on with the source's radius, an inactive one turns it
    /// off, and a missing one changes nothing (the edit still runs).
    ///
    /// # Errors
    /// Code 3 for the roll-back gate or a failing check.
    pub fn set_bend_radius_override(
        &self,
        value: Option<&BendRadiusOverride>,
    ) -> Result<bool, SheetMetalError> {
        let source = value.map(|source| (source.is_overridden(), source.stored_radius()));
        api(|| {
            self.edit(|state| {
                match source {
                    Some((true, Some(radius))) => {
                        state.bend_radius_override.set_override(Some(radius))?;
                    }
                    Some((true, None)) | None => {}
                    Some((false, _)) => {
                        state.bend_radius_override.clear_override()?;
                    }
                }
                Ok(true)
            })
        })
    }

    /// `redefineAsPressBrake(angle)` (§14.3): an edit that makes the bend a press-brake
    /// bend with this angle and turns the radius override off.
    ///
    /// # Errors
    /// Code 3 for the roll-back gate, a missing angle or a failing check.
    pub fn redefine_as_press_brake(
        &self,
        angle: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            self.edit(|state| {
                let angle = angle.ok_or(SheetMetalError::BadApi(PRESS_BRAKE_ANGLE_NEEDED_MSG))?;
                state.bend_type = CosmeticBendTypes::PressBrake;
                state.angle = angle;
                state.bend_radius_override.clear_override()?;
                Ok(true)
            })
        })
    }

    /// `redefineAsCrease` (§14.3): an edit that makes the bend a crease and turns the
    /// radius override off, so its radius reads null afterwards.
    ///
    /// # Errors
    /// Code 3 for the roll-back gate or a failing check.
    pub fn redefine_as_crease(&self) -> Result<bool, SheetMetalError> {
        api(|| {
            self.edit(|state| {
                state.bend_type = CosmeticBendTypes::Crease;
                state.bend_radius_override.clear_override()?;
                Ok(true)
            })
        })
    }
}

// ---------------------------------------------------------------------------
// §14.1 CosmeticBendFeatures
// ---------------------------------------------------------------------------

/// §14.1: the cosmetic-bend collection of a flat pattern.
///
/// `add` and the feature edits check against the rule set with
/// [`CosmeticBendFeatures::set_active_rule`], or the fail-safe rule when none is set.
#[derive(Clone, Debug)]
pub struct CosmeticBendFeatures {
    shared: Rc<RefCell<CosmeticShared>>,
    timeline: Timeline,
}

impl CosmeticBendFeatures {
    /// The collection of the flat `layout`, its features going into `timeline` (the flat
    /// pattern's own).
    pub(crate) fn new(layout: Rc<FlatLayout>, timeline: Timeline) -> Self {
        Self {
            shared: Rc::new(RefCell::new(CosmeticShared {
                records: Vec::new(),
                active_rule: RuleBinding::default(),
                layout,
            })),
            timeline,
        }
    }

    /// The flat pattern's timeline the collection's features sit in.
    #[must_use]
    pub fn timeline(&self) -> Timeline {
        self.timeline.clone()
    }

    /// Sets the rule the bends take their radius from and are checked against; `None`
    /// falls back to the fail-safe rule.
    pub fn set_active_rule(&mut self, rule: Option<SheetMetalRule>) {
        self.shared.borrow_mut().active_rule.set(rule);
    }

    /// `count` (§14.1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.shared.borrow().records.len()
    }

    /// `item` (§14.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<CosmeticBendFeature> {
        let record = Rc::clone(self.shared.borrow().records.get(index)?);
        Some(CosmeticBendFeature {
            record,
            shared: Rc::clone(&self.shared),
        })
    }

    /// `itemByName` (§14.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<CosmeticBendFeature> {
        let index = self
            .shared
            .borrow()
            .records
            .iter()
            .position(|record| record.borrow().name == name)?;
        self.item(index)
    }

    /// `createInput(referenceLine, bendType, angle)` (§14.1): a press-brake input takes
    /// `angle`, a quarter turn when it is null; a crease input ignores `angle`.
    ///
    /// # Errors
    /// Code 3 for a missing reference line.
    pub fn create_input(
        &self,
        reference_line: Option<CosmeticBendLine>,
        bend_type: CosmeticBendTypes,
        angle: Option<ValueInput>,
    ) -> Result<CosmeticBendFeatureInput, SheetMetalError> {
        api(|| {
            let line = reference_line.ok_or(SheetMetalError::BadApi(REFERENCE_LINE_NEEDED_MSG))?;
            let mut input = CosmeticBendFeatureInput::new();
            input.reference_line = Some(line);
            match bend_type {
                CosmeticBendTypes::PressBrake => {
                    input.set_to_press_brake(Some(
                        angle.unwrap_or(ValueInput::Real(DEFAULT_PRESS_BRAKE_ANGLE)),
                    ))?;
                }
                CosmeticBendTypes::Crease => {
                    input.set_to_crease();
                }
            }
            Ok(input)
        })
    }

    /// `add(input)` (§14.1): creates the cosmetic bend at the flat pattern's timeline
    /// marker. The bend is checked and laid on the flat (module doc); a failing check
    /// fails the add and leaves nothing behind. The feature copies the input (its override
    /// as a feature-side copy) and is named `CosmeticBend` with the flat pattern's next
    /// number.
    ///
    /// # Errors
    /// Code 3 with the first failing check, or every failing value check together.
    pub fn add(
        &mut self,
        input: CosmeticBendFeatureInput,
    ) -> Result<CosmeticBendFeature, SheetMetalError> {
        api(|| {
            let mut state = CosmeticState {
                reference_line: input.reference_line,
                bend_type: input.bend_type,
                angle: input
                    .angle
                    .unwrap_or(ValueInput::Real(DEFAULT_PRESS_BRAKE_ANGLE)),
                is_direction_up: input.is_direction_up,
                notes: input.notes,
                bend_radius_override: input.bend_radius_override.materialized(),
            };
            // The bend computes with the values its parameters will hold.
            normalize(state.slots());
            let rule = effective_rule(self.shared.borrow().active_rule.rule());
            let scope = self.timeline.scope(Some(rule.thickness().value()?));
            check_values(&state, &rule, &scope).map_err(failures_error)?;
            let step = Rc::new(CosmeticStep {
                record: OnceCell::new(),
                initial: state.clone(),
                shared: Rc::downgrade(&self.shared),
            });
            let timeline = self.timeline.add_step(step.clone())?;
            let mut shared = self.shared.borrow_mut();
            let name = format!(
                "{BASE_NAME}{}",
                self.timeline.take_name_number(NameClass::CosmeticBend)
            );
            let record = Rc::new(RefCell::new(CosmeticRecord {
                id: CosmeticBendId::new(shared.records.len() as u32),
                name,
                timeline,
                state,
                history_based: true,
                numbers: Numbers::default(),
            }));
            let _ = step.record.set(Rc::downgrade(&record));
            shared.records.push(Rc::clone(&record));
            // The rule enters the design before the bend's values become parameters.
            shared.active_rule.enter_design(&self.timeline)?;
            drop(shared);
            record.borrow_mut().reconcile();
            Ok(CosmeticBendFeature {
                record,
                shared: Rc::clone(&self.shared),
            })
        })
    }

    /// The lines of the bends the flat pattern shows: every bend before the timeline
    /// marker that is not suppressed and computed without failure, in timeline order.
    pub(crate) fn lines(&self) -> Vec<CosmeticLine> {
        let shared = self.shared.borrow();
        let rule = effective_rule(shared.active_rule.rule());
        let Ok(thickness) = rule.thickness().value() else {
            return Vec::new();
        };
        let scope = self.timeline.scope(Some(thickness));
        let mut shown: Vec<(usize, CosmeticLine)> = Vec::new();
        for record in &shared.records {
            let record = record.borrow();
            let node = &record.timeline;
            if !node.is_valid()
                || node.is_suppressed()
                || node.rollback_state() != RollBackState::NotRolledBack
                || node.compute_error().is_some()
            {
                continue;
            }
            if let Ok(Some(line)) = bend_line(&shared.layout, &record.state, &rule, &scope) {
                shown.push((node.index(), line));
            }
        }
        shown.sort_by_key(|(index, _)| *index);
        shown.into_iter().map(|(_, line)| line).collect()
    }
}

// ---------------------------------------------------------------------------
// Tests: the factory and input, the checks, the line on the flat, the edits
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flatpattern::{ComponentFlatPattern, FlatPattern};
    use crate::testing::{flanged_plate, top_face};
    use cw_features::{FeatureErrorCode, get_last_error};

    fn real(value: f64) -> Option<ValueInput> {
        Some(ValueInput::Real(value))
    }

    fn line(x0: f64, y0: f64, x1: f64, y1: f64) -> Option<CosmeticBendLine> {
        Some(CosmeticBendLine::new(
            Point3::new(x0, y0, 0.0),
            Point3::new(x1, y1, 0.0),
        ))
    }

    /// The measured flanged plate laid flat on its top face: 10 by 8.065…, the flange's
    /// bend across it.
    fn flat() -> FlatPattern {
        let timeline = flanged_plate();
        let mut component = ComponentFlatPattern::with_timeline(&timeline);
        component
            .create_flat_pattern(Some(top_face(&timeline)))
            .unwrap()
            .clone()
    }

    fn assert_near(got: f64, want: f64) {
        assert!((got - want).abs() < 1e-9, "{got} != {want}");
    }

    /// The bend lines the pattern shows: (start, end, is up, angle).
    fn shown(pattern: &FlatPattern) -> Vec<([f64; 3], [f64; 3], bool, f64)> {
        pattern
            .shown_bend_lines()
            .into_iter()
            .map(|l| (l.line[0], l.line[1], l.is_bend_up, l.angle))
            .collect()
    }

    #[test]
    fn the_input_starts_as_a_crease_and_the_factory_sets_the_type() {
        let pattern = flat();
        let bends = pattern.cosmetic_bend_features();
        let err = bends
            .create_input(None, CosmeticBendTypes::PressBrake, None)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        // A press-brake input without an angle gets a quarter turn.
        let input = bends
            .create_input(
                line(0.0, 4.0, 10.0, 4.0),
                CosmeticBendTypes::PressBrake,
                None,
            )
            .unwrap();
        assert_eq!(input.bend_type(), CosmeticBendTypes::PressBrake);
        assert_eq!(input.angle(), Some(&ValueInput::Real(FRAC_PI_2)));
        assert!(input.is_direction_up());
        assert_eq!(input.notes(), "");
        assert!(!input.bend_radius_override().is_overridden());
        assert!(input.bend_radius_override().is_temporary());
        // A crease input ignores the angle argument.
        let input = bends
            .create_input(
                line(0.0, 4.0, 10.0, 4.0),
                CosmeticBendTypes::Crease,
                real(1.2),
            )
            .unwrap();
        assert_eq!(input.bend_type(), CosmeticBendTypes::Crease);
        assert!(input.angle().is_none());
    }

    #[test]
    fn input_setters_refuse_missing_values_and_the_switches_clear_the_override() {
        let mut input = CosmeticBendFeatureInput::new();
        assert!(input.set_reference_line(None).is_err());
        assert!(input.set_angle(None).is_err());
        assert!(input.set_to_press_brake(None).is_err());
        assert_eq!(input.bend_type(), CosmeticBendTypes::Crease);
        assert!(input.set_angle(real(0.5)).unwrap());
        assert_eq!(input.bend_type(), CosmeticBendTypes::Crease);
        input
            .bend_radius_override_mut()
            .set_override(real(0.3))
            .unwrap();
        assert!(input.set_to_press_brake(real(1.0)).unwrap());
        assert!(!input.bend_radius_override().is_overridden());
        input
            .bend_radius_override_mut()
            .set_override(real(0.3))
            .unwrap();
        assert!(input.set_to_crease());
        assert!(!input.bend_radius_override().is_overridden());
        assert_eq!(input.angle(), Some(&ValueInput::Real(1.0)));
        assert!(input.set_notes("note"));
        assert_eq!(input.notes(), "note");
        assert!(input.set_is_direction_up(false));
        assert!(!input.is_direction_up());
    }

    #[test]
    fn a_press_brake_bend_shows_its_line_on_both_faces() {
        let pattern = flat();
        let before = shown(&pattern).len();
        let mut bends = pattern.cosmetic_bend_features();
        let mut input = bends
            .create_input(
                line(0.0, 4.0, 10.0, 4.0),
                CosmeticBendTypes::PressBrake,
                real(1.2),
            )
            .unwrap();
        input.set_is_direction_up(false);
        let feature = bends.add(input).unwrap();
        assert_eq!(bends.count(), 1);
        assert_eq!(feature.name(), "CosmeticBend1");
        // Measured: the cosmetic bend's two lines show in place of the sheet's.
        let lines = shown(&pattern);
        assert_eq!(before, 2);
        assert_eq!(lines.len(), 2);
        for ((a, b, up, angle), z) in lines.iter().zip([0.0, -0.25]) {
            assert_near(a[0], 0.0);
            assert_near(b[0], 10.0);
            assert_near(a[1], 4.0);
            assert_near(b[1], 4.0);
            assert_near(a[2], z);
            assert_near(b[2], z);
            assert!(!up);
            assert_near(*angle, 1.2);
        }
        // getBendInfo reports the cosmetic lines too.
        let edges = pattern.bend_line_edges();
        let (up, angle) = pattern.get_bend_info(&edges[0]).unwrap().unwrap();
        assert!(!up);
        assert_near(angle, 1.2);
        // The angle is a parameter.
        let angle = feature.angle().unwrap().unwrap();
        assert_near(angle.value().unwrap(), 1.2);
    }

    #[test]
    fn a_crease_reports_a_quarter_turn() {
        let pattern = flat();
        let before = shown(&pattern).len();
        let mut bends = pattern.cosmetic_bend_features();
        let input = bends
            .create_input(
                line(0.0, 4.0, 10.0, 4.0),
                CosmeticBendTypes::Crease,
                real(1.2),
            )
            .unwrap();
        bends.add(input).unwrap();
        let lines = shown(&pattern);
        assert_eq!(lines.len(), before);
        for (_, _, up, angle) in &lines {
            assert!(up);
            assert_near(*angle, FRAC_PI_2);
        }
    }

    #[test]
    fn a_line_past_the_flat_is_cut_back_and_one_off_it_fails() {
        let pattern = flat();
        let before = shown(&pattern).len();
        let mut bends = pattern.cosmetic_bend_features();
        let input = bends
            .create_input(
                line(-2.0, 4.0, 12.0, 4.0),
                CosmeticBendTypes::PressBrake,
                None,
            )
            .unwrap();
        bends.add(input).unwrap();
        let lines = shown(&pattern);
        assert_eq!(lines.len(), before);
        assert_near(lines[0].0[0], 0.0);
        assert_near(lines[0].1[0], 10.0);
        // A diagonal across the flange's bend stays one piece and is cut to the flat;
        // the latest bend is the one shown.
        let input = bends
            .create_input(
                line(-1.0, -1.0, 11.0, 11.0),
                CosmeticBendTypes::PressBrake,
                None,
            )
            .unwrap();
        bends.add(input).unwrap();
        let lines = shown(&pattern);
        let (a, b, _, _) = lines[0];
        assert_near(a[0], 0.0);
        assert_near(a[1], 0.0);
        let y_max = pattern.flat_body().bounding_box().max.y;
        assert_near(b[0], y_max);
        assert_near(b[1], y_max);
        // A line that misses the flat fails the add and leaves nothing.
        let input = bends
            .create_input(
                line(0.0, 20.0, 10.0, 20.0),
                CosmeticBendTypes::PressBrake,
                None,
            )
            .unwrap();
        let err = bends.add(input).unwrap_err();
        assert_eq!(err.message(), failure::COSMETIC_LINE_OFF_FLAT);
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(bends.count(), 2);
        assert_eq!(shown(&pattern).len(), 2);
        // Measured: (-1, -1) to (11, 9) is cut to (0.2, 0) and the flat's far edge.
        let input = bends
            .create_input(
                line(-1.0, -1.0, 11.0, 9.0),
                CosmeticBendTypes::PressBrake,
                None,
            )
            .unwrap();
        bends.add(input).unwrap();
        let (a, b, _, _) = shown(&pattern)[0];
        assert!((a[0] - 0.2).abs() < 1e-6 && a[1].abs() < 1e-6);
        assert!((b[0] - 9.878_584).abs() < 1e-6 && (b[1] - 8.065_487).abs() < 1e-6);
    }

    #[test]
    fn a_zero_length_line_marks_nothing() {
        let pattern = flat();
        let before = shown(&pattern).len();
        let mut bends = pattern.cosmetic_bend_features();
        let input = bends
            .create_input(
                line(3.0, 4.0, 3.0, 4.0),
                CosmeticBendTypes::PressBrake,
                None,
            )
            .unwrap();
        bends.add(input).unwrap();
        assert_eq!(bends.count(), 1);
        assert_eq!(shown(&pattern).len(), before);
    }

    #[test]
    fn the_value_checks_run_in_order_and_report_together() {
        let pattern = flat();
        let mut bends = pattern.cosmetic_bend_features();
        let add = |bends: &mut CosmeticBendFeatures, kind, angle, radius: Option<f64>| {
            let mut input = bends
                .create_input(line(0.0, 4.0, 10.0, 4.0), kind, angle)
                .unwrap();
            if let Some(r) = radius {
                input
                    .bend_radius_override_mut()
                    .set_override(real(r))
                    .unwrap();
            }
            bends.add(input)
        };
        let angle_failure = failure::COSMETIC_ANGLE_OUT_OF_RANGE;
        // 0 < a ≤ 2π.
        assert_eq!(
            add(&mut bends, CosmeticBendTypes::PressBrake, real(0.0), None)
                .unwrap_err()
                .message(),
            angle_failure
        );
        assert_eq!(
            add(&mut bends, CosmeticBendTypes::PressBrake, real(7.0), None)
                .unwrap_err()
                .message(),
            angle_failure
        );
        assert!(add(&mut bends, CosmeticBendTypes::PressBrake, real(TAU), None).is_ok());
        // A negative radius fails; zero passes.
        assert_eq!(
            add(
                &mut bends,
                CosmeticBendTypes::PressBrake,
                real(1.0),
                Some(-0.1)
            )
            .unwrap_err()
            .message(),
            failure::COSMETIC_RADIUS_NEGATIVE
        );
        assert!(
            add(
                &mut bends,
                CosmeticBendTypes::PressBrake,
                real(1.0),
                Some(0.0)
            )
            .is_ok()
        );
        // Both failures together, in check order.
        let err = add(
            &mut bends,
            CosmeticBendTypes::PressBrake,
            real(-1.0),
            Some(-0.1),
        )
        .unwrap_err();
        assert_eq!(
            err,
            SheetMetalError::ComputeAll(vec![
                failure::COSMETIC_ANGLE_OUT_OF_RANGE,
                failure::COSMETIC_RADIUS_NEGATIVE
            ])
        );
        assert_eq!(bends.count(), 2);
    }

    #[test]
    fn the_getters_need_history_and_the_setters_the_roll_back() {
        let pattern = flat();
        let mut bends = pattern.cosmetic_bend_features();
        let input = bends
            .create_input(
                line(0.0, 4.0, 10.0, 4.0),
                CosmeticBendTypes::PressBrake,
                real(1.2),
            )
            .unwrap();
        let feature = bends.add(input).unwrap();
        feature.set_history_based(false);
        assert!(feature.reference_line().is_err());
        assert!(feature.bend_type().is_err());
        assert!(feature.angle().is_err());
        assert!(feature.bend_radius_override().is_err());
        assert!(feature.is_direction_up().is_err());
        assert!(feature.notes().is_err());
        feature.set_history_based(true);
        // A missing line fails before the edit gate, with code 2.
        let err = feature.set_reference_line(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        // At the end of the timeline the edits fail with code 3 and change nothing.
        let err = feature.set_is_direction_up(false).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(feature.is_direction_up().unwrap());
        assert!(feature.redefine_as_crease().is_err());
        // Rolled back, they apply.
        assert!(feature.timeline_object().roll_to(true));
        assert!(feature.set_is_direction_up(false).unwrap());
        assert!(feature.set_notes("a note").unwrap());
        assert_eq!(feature.notes().unwrap(), "a note");
        assert!(feature.redefine_as_crease().unwrap());
        assert_eq!(feature.bend_type().unwrap(), CosmeticBendTypes::Crease);
        assert!(feature.redefine_as_press_brake(None).is_err());
        assert!(feature.redefine_as_press_brake(real(0.7)).unwrap());
        assert_eq!(feature.bend_type().unwrap(), CosmeticBendTypes::PressBrake);
        // An edit to an angle out of range is refused and changes nothing.
        assert!(feature.redefine_as_press_brake(real(9.0)).is_err());
        assert_near(feature.angle().unwrap().unwrap().value().unwrap(), 0.7);
        // While rolled back the sheet's own bend lines show; at the end the cosmetic
        // bend's replace them, as edited.
        let sheet = shown(&pattern);
        assert_eq!(sheet.len(), 2);
        assert!(sheet.iter().all(|l| l.0[1] != 4.0 || l.1[1] != 4.0));
        pattern.timeline().move_to_end();
        let lines = shown(&pattern);
        assert_eq!(lines.len(), 2);
        assert!(!lines[0].2);
        assert_near(lines[0].3, 0.7);
    }

    #[test]
    fn the_override_setter_copies_by_the_sources_flag() {
        let pattern = flat();
        let mut bends = pattern.cosmetic_bend_features();
        let mut input = bends
            .create_input(
                line(0.0, 4.0, 10.0, 4.0),
                CosmeticBendTypes::PressBrake,
                real(1.2),
            )
            .unwrap();
        input
            .bend_radius_override_mut()
            .set_override(real(0.4))
            .unwrap();
        let feature = bends.add(input).unwrap();
        assert!(feature.bend_radius_override().unwrap().is_overridden());
        assert!(feature.timeline_object().roll_to(true));
        // A missing source changes nothing.
        assert!(feature.set_bend_radius_override(None).unwrap());
        assert!(feature.bend_radius_override().unwrap().is_overridden());
        // An active source turns it on with the source's radius.
        let mut source = BendRadiusOverride::input();
        source.set_override(real(0.9)).unwrap();
        assert!(feature.set_bend_radius_override(Some(&source)).unwrap());
        let copied = feature.bend_radius_override().unwrap();
        assert!(copied.is_overridden());
        assert_near(copied.bend_radius().unwrap().value().unwrap(), 0.9);
        // An inactive source turns it off.
        let off = BendRadiusOverride::input();
        assert!(feature.set_bend_radius_override(Some(&off)).unwrap());
        assert!(!feature.bend_radius_override().unwrap().is_overridden());
    }

    #[test]
    fn items_and_names() {
        let pattern = flat();
        let mut bends = pattern.cosmetic_bend_features();
        for y in [3.0, 4.0] {
            let input = bends
                .create_input(line(0.0, y, 10.0, y), CosmeticBendTypes::Crease, None)
                .unwrap();
            bends.add(input).unwrap();
        }
        assert_eq!(bends.item(1).unwrap().name(), "CosmeticBend2");
        assert!(bends.item(2).is_none());
        assert_eq!(bends.item_by_name("CosmeticBend1").unwrap().id().index(), 0);
        assert!(bends.item_by_name("cosmeticbend1").is_none());
    }
}
