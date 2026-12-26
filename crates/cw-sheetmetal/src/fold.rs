//! §12 Fold (bend along sketch lines) — the UI calls this "Bend".
//!
//! The fold bends a sheet-metal body along sketch lines: the stationary face does
//! not move, and each bend line (a sketch line on that face or on another
//! sheet-metal face joined to it) carries an angle. The API surface (§12 table):
//! [`FoldFeatures`] (the collection: `item`, `count`, `itemByName`, `createInput`,
//! `add`), [`FoldFeatureInput`] (`stationaryFace`, `bendLines`,
//! `isUseCornerRelief`, the three overrides — there is **no** three-bend override
//! on a fold), [`FoldFeature`] (the created feature) and
//! [`FoldBendLineDefinitions`] / [`FoldBendLineDefinition`] (the bend-line
//! collection and its entries).
//!
//! Failure messages (code 3 unless noted):
//!
//! - [`FoldFeatures::create_fold_feature_input`]: a null stationary face;
//! - the input's `stationaryFace` setter: a null face, a face that is not on a
//!   sheet-metal body of the design, a face that is not planar;
//! - [`FoldBendLineDefinitions::add`]: a null line checked first, then a null
//!   angle; the API does not range-check the angle;
//! - [`FoldFeatures::add`]: no stationary face, no bend lines, then per line an angle
//!   that does not evaluate as an angle;
//! - [`FoldBendLineDefinition::set_bend_angle_value`]: a null angle (its message
//!   differs from the collection add's); on a feature also the roll-back guard;
//! - [`FoldBendLineDefinition::delete_me`]: input path — the definition is no
//!   longer attached to an input; feature path — the roll-back guard and a line
//!   not found in the feature, then the edit is checked like `add`, so deleting
//!   the **last** line of an existing fold fails with the no-bend-lines message
//!   and leaves the fold unchanged (§1.10).
//!
//! §12.6 compute-time input validation runs before the fold geometry is built; the
//! first failure stops it. `add` and every feature edit run it over the evaluated
//! angles and the effective values (the collection's active rule, or the fail-safe
//! rule, with the active overrides applied) and fail with the identifier (code 3).
//! The checks are the free functions [`fold_validate_inputs`], [`fold_angle_check`]
//! and [`fold_compute_version`]. The geometry then checks that the stationary face is
//! a flat face of a sheet-metal body and that each line lies on it and crosses it.
//! The current angle rule's floor is the kernel's absolute positional tolerance
//! `resabs`, default **1e-6**; the model takes it as a parameter.
//!
//! Folds are numbered on the design's fold counter from 1 (`Fold1`, `Fold2`, ...).
//! The standard feature members (`nativeObject`, `createForAssemblyContext`) are not
//! part of this crate's feature types.

use std::cell::{OnceCell, RefCell};
use std::rc::{Rc, Weak};

use crate::body::FaceRef;
use cw_features::ValueInput;
use cw_math::Point3;
use cw_math::tolerance::kernel;

use crate::enums::{BendReliefShapes, FoldBendLinePositionTypes, TwoBendReliefShapes};
use crate::error::{SheetMetalError, failure};
use crate::flanges::{EffectiveRuleValues, effective_rule};
use crate::geometry;
use crate::overrides::{
    BendRadiusOverride, BendReliefOverride, OverrideHost, TwoBendCornerOverride,
};
use crate::parameters::{
    Display, Numbers, ParameterStore, Quantity, Scope, SheetMetalParameter, Slot, normalize,
};
use crate::rules::{RuleBinding, SheetMetalRule};
use crate::timeline::{
    BodySet, CANNOT_BE_EDITED_MSG, ComputeStep, NameClass, Timeline, TimelineObject,
};
use crate::value::{self, api};

/// The null-stationary-face message (createInput and the input's setter).
const INVALID_STATIONARY_FACE_ARG_MSG: &str = "a fold needs a stationary face";
/// The fold request's missing-stationary-face message.
const STATIONARY_FACE_MUST_BE_SET_MSG: &str = "the fold has no stationary face";
/// A stationary face that is not a face of a sheet-metal body of the design.
const STATIONARY_FACE_NO_BODY_MSG: &str =
    "the stationary face is not on a sheet-metal body of this design";
/// A stationary face that is not flat.
const STATIONARY_FACE_NOT_PLANAR_MSG: &str = "the stationary face must be flat";

/// The stationary-face checks after the null check (§12.2): the face must be on a
/// sheet-metal body of the design at the marker, and planar.
fn check_stationary_face(timeline: &Timeline, face: FaceRef) -> Result<(), SheetMetalError> {
    timeline.with_bodies(|bodies| {
        let body = bodies
            .body_of_face(face)
            .ok_or(SheetMetalError::BadApi(STATIONARY_FACE_NO_BODY_MSG))?;
        match body.face_surface(face) {
            Some(cw_geom::Surface::Plane(_)) => Ok(()),
            _ => Err(SheetMetalError::BadApi(STATIONARY_FACE_NOT_PLANAR_MSG)),
        }
    })
}
/// §5.6: a two-bend corner override on a fold whose bend lines meet at no corner.
const NO_CORNER_MSG: &str =
    "a two-bend corner override needs two bend lines that share an endpoint";

/// Whether two of `lines` share an endpoint, the corner a two-bend corner override acts
/// on.
fn lines_form_a_corner(lines: &[LineData]) -> bool {
    let tolerance = kernel::resabs();
    let meet = |a: Point3, b: Point3| (a - b).length() <= tolerance;
    lines.iter().enumerate().any(|(i, a)| {
        lines[i + 1..].iter().any(|b| {
            let (a, b) = (a.bend_line, b.bend_line);
            [a.start(), a.end()]
                .into_iter()
                .any(|p| meet(p, b.start()) || meet(p, b.end()))
        })
    })
}

/// The two-bend corner override's support check when it is turned on (§5.6): with at
/// least two bend lines and a stationary face that resolves in the design, the lines must
/// meet at a corner; with fewer lines, or no face to resolve, turning it on is allowed.
fn corner_support(
    timeline: &Timeline,
    face: Option<FaceRef>,
    lines: &[LineData],
) -> Result<(), SheetMetalError> {
    let face_resolves =
        face.is_some_and(|face| timeline.with_bodies(|bodies| bodies.body_of_face(face).is_some()));
    if lines.len() < 2 || !face_resolves || lines_form_a_corner(lines) {
        Ok(())
    } else {
        Err(SheetMetalError::BadApi(NO_CORNER_MSG))
    }
}

/// The fold request's zero-bend-lines message (also surfaces from the
/// feature-side `deleteMe` of the last line, §1.10).
const AT_LEAST_ONE_BEND_LINE_MSG: &str = "a fold needs at least one bend line";
/// The collection add's null-line message.
const INVALID_BEND_LINE_ARG_MSG: &str = "a bend line needs a sketch line";
/// The collection add's null-angle message.
const INVALID_BEND_ANGLE_ARG_MSG: &str = "a bend line needs a bend angle";
/// The `bendAngleValue` setter's null message — worded differently from the
/// collection add's.
#[allow(dead_code)]
const INVALID_BEND_ANGLE_VALUE_ARG_MSG: &str = "the bend angle needs a value";
/// The input-path deleteMe's not-attached message.
const DELETE_NOT_ATTACHED_MSG: &str = "only a bend line of an input can be removed this way";
/// The feature-path deleteMe's message when the line is not in the feature.
const BEND_LINE_NOT_FOUND_MSG: &str = "the fold has no such bend line";
/// The collection add's null-input message. The typed API passes the input by
/// value, so the null path is unrepresentable.
#[allow(dead_code)]
const INVALID_ARGUMENT_INPUT_MSG: &str = "a fold needs an input";
/// The collection add's wrong-type message. The typed model cannot hold a
/// wrong-type input.
#[allow(dead_code)]
const INPUT_NOT_FROM_CREATE_MSG: &str = "the input must come from this collection's factory";
/// The fold request's per-line messages — unrepresentable in the typed model (a
/// line is well-formed once added).
#[allow(dead_code)]
const INVALID_BEND_LINE_DEFINITION_MSG: &str = "a bend line is incomplete";
#[allow(dead_code)]
const INVALID_BEND_LINE_DEFINITION_TYPE_MSG: &str = "a bend line is of an unknown kind";
#[allow(dead_code)]
const INVALID_BEND_LINE_MSG: &str = "a bend line has no sketch line";
/// The fold request's per-line angle message: an angle that does not evaluate.
const INVALID_BEND_ANGLE_MSG: &str = "a bend angle does not evaluate to an angle";
/// §12.6 step 6: the fold radius floor (cm) — `r <= 0.001 && r != 0.001` fails
/// (so 0.001 itself passes; NaN passes both comparisons).
const FOLD_MIN_RADIUS_CM: f64 = 0.001;
/// §12.6 step 7: the relief width/depth floor (cm) for Straight and Round.
const FOLD_RELIEF_MIN_CM: f64 = 1e-5;
/// §12.6 step 8: the corner-relief size floor (cm) for Round and Square.
const FOLD_CORNER_RELIEF_MIN_CM: f64 = 1e-5;
/// §12.6 step 4: the kernel's per-thread absolute positional tolerance
/// (`resabs`), default 1e-6 (geometry-kernel §tolerances).
/// The current angle rule passes only `resabs <= |a|`.
pub const DEFAULT_RESABS: f64 = 1e-6;

/// [`FoldId`]: the feature identity of a created fold.
///
/// The crate models sheet-metal features standalone, so it uses its own id type:
/// `cw_features::FeatureId` is not constructible outside its own crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FoldId(u32);

impl FoldId {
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

/// A bend line: the sketch line a fold bends along, by its two end points in model space.
/// The line should lie in the plane of the stationary face; the part of it over the face
/// is used and an overhang is ignored.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FoldSketchLine {
    start: Point3,
    end: Point3,
}

impl FoldSketchLine {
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
// §12.3/§12.4 FoldBendLineDefinitions and FoldBendLineDefinition
// ---------------------------------------------------------------------------

/// One stored bend line. `serial` identifies it within its owner and is never reused, so a
/// handle to a removed line finds nothing.
#[derive(Clone, Debug)]
struct LineData {
    serial: u64,
    bend_line: FoldSketchLine,
    angle: ValueInput,
    position: FoldBendLinePositionTypes,
    allow_relief: bool,
}

/// The bend lines of one input or one feature.
#[derive(Clone, Debug, Default)]
struct LinesState {
    lines: Vec<LineData>,
    next_serial: u64,
}

impl LinesState {
    fn position(&self, serial: u64) -> Option<usize> {
        self.lines.iter().position(|line| line.serial == serial)
    }

    fn push(
        &mut self,
        bend_line: FoldSketchLine,
        angle: ValueInput,
        position: FoldBendLinePositionTypes,
        allow_relief: bool,
    ) -> u64 {
        let serial = self.next_serial;
        self.next_serial += 1;
        self.lines.push(LineData {
            serial,
            bend_line,
            angle,
            position,
            allow_relief,
        });
        serial
    }
}

/// Who owns a bend-line collection: an input (the lines are temporary) or a created
/// feature (the lines are the feature's, edited through the roll-back).
#[derive(Clone, Debug)]
enum LinesOwner {
    Input(Rc<RefCell<LinesState>>),
    Feature(FoldFeature),
}

impl LinesOwner {
    fn read<R>(&self, read: impl FnOnce(&LinesState) -> R) -> R {
        match self {
            Self::Input(lines) => read(&lines.borrow()),
            Self::Feature(feature) => read(&feature.record.borrow().state.lines),
        }
    }

    /// Applies `edit` to the lines: directly on an input; on a feature through the edit
    /// pattern (§1.10) — the roll-back gate, then the edit on a candidate copy of the
    /// feature, which is validated like `add` before it is written.
    fn edit<R>(
        &self,
        edit: impl FnOnce(&mut LinesState) -> Result<R, SheetMetalError>,
    ) -> Result<R, SheetMetalError> {
        match self {
            Self::Input(lines) => edit(&mut lines.borrow_mut()),
            Self::Feature(feature) => feature.edit(|state| edit(&mut state.lines)),
        }
    }

    const fn is_temporary(&self) -> bool {
        matches!(self, Self::Input(_))
    }
}

/// §12.4: one bend line of a fold — a handle onto the entry in its owner's collection.
///
/// `isTemporary` is true while the definition belongs to an input (§1.6); the created
/// feature's definitions are not temporary. The handle addresses its own entry in its own
/// collection: a line of another input or feature with the same position is never
/// touched, and a removed line is never found again.
#[derive(Clone, Debug)]
pub struct FoldBendLineDefinition {
    owner: LinesOwner,
    serial: u64,
}

impl FoldBendLineDefinition {
    /// A member read through the API boundary: a removed line fails with the
    /// deleted-object error.
    fn read<R>(&self, read: impl FnOnce(&LineData) -> R) -> Result<R, SheetMetalError> {
        api(|| {
            self.owner.read(|lines| {
                lines
                    .position(self.serial)
                    .map(|index| read(&lines.lines[index]))
                    .ok_or(SheetMetalError::Deleted)
            })
        })
    }

    fn edit_line(&self, edit: impl FnOnce(&mut LineData)) -> Result<bool, SheetMetalError> {
        api(|| {
            self.owner.edit(|lines| {
                let index = lines
                    .position(self.serial)
                    .ok_or(SheetMetalError::Deleted)?;
                edit(&mut lines.lines[index]);
                Ok(true)
            })
        })
    }

    /// `bendLine` (§12.4): read-only. A line is stored as its two end points, so it
    /// always resolves.
    ///
    /// # Errors
    /// [`SheetMetalError::Deleted`] when the line was removed.
    pub fn bend_line(&self) -> Result<FoldSketchLine, SheetMetalError> {
        self.read(|line| line.bend_line)
    }

    /// `bendAngle` (§12.4): the parameter that holds the line's signed angle on a created
    /// fold; null on an input's line and on a removed line.
    #[must_use]
    pub fn bend_angle(&self) -> Option<SheetMetalParameter> {
        let LinesOwner::Feature(feature) = &self.owner else {
            return None;
        };
        let record = feature.record.borrow();
        record.state.lines.position(self.serial)?;
        let ordinal = usize::try_from(self.serial).ok()?;
        record
            .numbers
            .parameter(&record.timeline.timeline(), "BendAngle", ordinal)
    }

    /// `bendAngleValue` (§12.4): get — **null on a feature** (the getter
    /// returns null there); the stored input on an input definition.
    #[must_use]
    pub fn bend_angle_value(&self) -> Option<ValueInput> {
        if !self.owner.is_temporary() {
            return None;
        }
        self.read(|line| line.angle.clone()).ok()
    }

    /// `bendAngleValue` (§12.4): set — works in both contexts. The setter
    /// null-checks the value (`INVALID_BEND_ANGLE_VALUE_ARG_MSG`); the typed
    /// `ValueInput` cannot be null, so that check is unrepresentable. On a
    /// feature it needs the roll-back (`CANNOT_BE_EDITED_MSG`, code 3) and the
    /// edited fold must pass the `add` validation (§12.6) before it is written.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] (code 3) for the roll-back gate or a failing
    /// validation; [`SheetMetalError::Deleted`] when the line was removed.
    pub fn set_bend_angle_value(&self, value: ValueInput) -> Result<bool, SheetMetalError> {
        self.edit_line(|line| line.angle = value)
    }

    /// `linePosition` (§12.4): get — whether the sketch line marks the
    /// beginning, middle or end of the bend region as seen in the flattened
    /// part.
    ///
    /// # Errors
    /// [`SheetMetalError::Deleted`] when the line was removed.
    pub fn line_position(&self) -> Result<FoldBendLinePositionTypes, SheetMetalError> {
        self.read(|line| line.position)
    }

    /// `linePosition` (§12.4): set — on a feature, the same edit pattern as
    /// `bendAngleValue` (roll-back, validated before it is written).
    ///
    /// # Errors
    /// As [`Self::set_bend_angle_value`].
    pub fn set_line_position(
        &self,
        position: FoldBendLinePositionTypes,
    ) -> Result<bool, SheetMetalError> {
        self.edit_line(|line| line.position = position)
    }

    /// `isBendReliefAllowed` (§12.4): get — bend relief at the ends of the line.
    ///
    /// # Errors
    /// [`SheetMetalError::Deleted`] when the line was removed.
    pub fn is_bend_relief_allowed(&self) -> Result<bool, SheetMetalError> {
        self.read(|line| line.allow_relief)
    }

    /// `isBendReliefAllowed` (§12.4): set — on a feature, the same edit pattern as
    /// `bendAngleValue`.
    ///
    /// # Errors
    /// As [`Self::set_bend_angle_value`].
    pub fn set_is_bend_relief_allowed(&self, allow: bool) -> Result<bool, SheetMetalError> {
        self.edit_line(|line| line.allow_relief = allow)
    }

    /// `isTemporary` (§12.4, §1.6).
    #[must_use]
    pub const fn is_temporary(&self) -> bool {
        self.owner.is_temporary()
    }

    /// `deleteMe` (§12.4): removes the line from its own collection.
    ///
    /// The member has two paths:
    ///
    /// - **Input path** (temporary): the definition is removed from its input's
    ///   collection; when it is no longer there the call fails with
    ///   `DELETE_NOT_ATTACHED_MSG` (code 3).
    /// - **Feature path**: the roll-back guard (`CANNOT_BE_EDITED_MSG`, code 3),
    ///   then the line is found in the feature (`BEND_LINE_NOT_FOUND_MSG` when
    ///   absent), then the deletion goes through the fold request — which refuses zero
    ///   bend lines, so deleting the **last** line of an existing fold fails with code 3
    ///   (`AT_LEAST_ONE_BEND_LINE_MSG`) and leaves the fold unchanged
    ///   (§1.10).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the literal of the failing step.
    pub fn delete_me(&self) -> Result<bool, SheetMetalError> {
        api(|| {
            let not_found = if self.is_temporary() {
                DELETE_NOT_ATTACHED_MSG
            } else {
                BEND_LINE_NOT_FOUND_MSG
            };
            self.owner.edit(|lines| {
                let index = lines
                    .position(self.serial)
                    .ok_or(SheetMetalError::BadApi(not_found))?;
                lines.lines.remove(index);
                Ok(true)
            })
        })
    }
}

/// §12.3: the bend-line collection of an input or of a created feature — a handle onto
/// the owner's lines.
#[derive(Clone, Debug)]
pub struct FoldBendLineDefinitions {
    owner: LinesOwner,
}

impl FoldBendLineDefinitions {
    /// `count` (§12.3).
    #[must_use]
    pub fn count(&self) -> usize {
        self.owner.read(|lines| lines.lines.len())
    }

    /// `item` (§12.3): the definition at `index`, null out of range. The raw
    /// member throws BadApiCallError out of range (§1.10 `add` preconditions);
    /// the typed model returns null, mirroring the crate's other collections.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<FoldBendLineDefinition> {
        let serial = self
            .owner
            .read(|lines| lines.lines.get(index).map(|line| line.serial))?;
        Some(FoldBendLineDefinition {
            owner: self.owner.clone(),
            serial,
        })
    }

    /// `add(bendLine, bendAngle, linePosition, allowBendRelief)` (§12.3):
    /// appends the line and returns the attached definition.
    ///
    /// The member checks the line first (`INVALID_BEND_LINE_ARG_MSG`) and then
    /// the angle (`INVALID_BEND_ANGLE_ARG_MSG`) — code 3; **there is no angle
    /// range check in the API** (the range is checked at compute, §12.6 step 4, which
    /// runs at the fold's `add`). The `bendLine` must lie on the stationary face and
    /// cross it, otherwise the compute reports `FOLD_LINE_OFF_FACE`. On a feature's
    /// collection the addition is an edit (roll-back, validated before it is written).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing null literal, or a feature
    /// edit's failure.
    pub fn add(
        &self,
        bend_line: Option<FoldSketchLine>,
        bend_angle: Option<ValueInput>,
        line_position: FoldBendLinePositionTypes,
        allow_bend_relief: bool,
    ) -> Result<FoldBendLineDefinition, SheetMetalError> {
        api(|| {
            let Some(bend_line) = bend_line else {
                return Err(SheetMetalError::BadApi(INVALID_BEND_LINE_ARG_MSG));
            };
            let Some(bend_angle) = bend_angle else {
                return Err(SheetMetalError::BadApi(INVALID_BEND_ANGLE_ARG_MSG));
            };
            let serial = self.owner.edit(|lines| {
                Ok(lines.push(bend_line, bend_angle, line_position, allow_bend_relief))
            })?;
            Ok(FoldBendLineDefinition {
                owner: self.owner.clone(),
                serial,
            })
        })
    }
}

// ---------------------------------------------------------------------------
// §12.2 FoldFeatureInput
// ---------------------------------------------------------------------------

/// §12.2: the fold input.
///
/// `isUseCornerRelief` defaults to **true**: when true, corner relief is applied where
/// two or more bend lines meet, from the override or else the rule. There is **no**
/// three-bend override on a fold (§12.2).
#[derive(Clone, Debug)]
pub struct FoldFeatureInput {
    /// The design the input checks its stationary face against.
    timeline: Timeline,
    stationary_face: Option<FaceRef>,
    bend_lines: Rc<RefCell<LinesState>>,
    is_use_corner_relief: bool,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
    two_bend_corner_override: TwoBendCornerOverride,
}

impl FoldFeatureInput {
    /// Builds the input from the factory (the stationary face required).
    fn new(timeline: Timeline, stationary_face: FaceRef) -> Self {
        Self {
            timeline,
            stationary_face: Some(stationary_face),
            bend_lines: Rc::default(),
            is_use_corner_relief: true,
            bend_radius_override: BendRadiusOverride::input(),
            bend_relief_override: BendReliefOverride::input(),
            two_bend_corner_override: TwoBendCornerOverride::input(),
        }
    }

    /// `stationaryFace` (§12.2): get — the face that does not move during the
    /// fold.
    #[must_use]
    pub const fn stationary_face(&self) -> Option<FaceRef> {
        self.stationary_face
    }

    /// `stationaryFace` (§12.2): set. The checks run in order, all code 3: a null face,
    /// a face that is not on a sheet-metal body of the design, a face that is not
    /// planar. A refused face leaves the stored one. Whether the bend lines still lie
    /// on the face is checked when the fold computes.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing check's message.
    pub fn set_stationary_face(&mut self, face: Option<FaceRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            let Some(face) = face else {
                return Err(SheetMetalError::BadApi(INVALID_STATIONARY_FACE_ARG_MSG));
            };
            check_stationary_face(&self.timeline, face)?;
            self.stationary_face = Some(face);
            Ok(true)
        })
    }

    /// `bendLines` (§12.2): the bend-line collection (empty at creation); add
    /// the lines before `add`.
    #[must_use]
    pub fn bend_lines(&self) -> FoldBendLineDefinitions {
        FoldBendLineDefinitions {
            owner: LinesOwner::Input(Rc::clone(&self.bend_lines)),
        }
    }

    /// `isUseCornerRelief` (§12.2): get — default true.
    #[must_use]
    pub const fn is_use_corner_relief(&self) -> bool {
        self.is_use_corner_relief
    }

    /// `isUseCornerRelief` (§12.2): set.
    pub const fn set_is_use_corner_relief(&mut self, use_corner_relief: bool) -> bool {
        self.is_use_corner_relief = use_corner_relief;
        true
    }

    /// `bendRadiusOverride` (§12.2): never null; default off (temporary —
    /// §5.2/§1.6).
    #[must_use]
    pub const fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// `bendReliefOverride` (§12.2): never null; default off (temporary —
    /// §5.3/§1.6).
    #[must_use]
    pub const fn bend_relief_override(&self) -> &BendReliefOverride {
        &self.bend_relief_override
    }

    /// `twoBendCornerOverride` (§12.2): never null; default off (temporary —
    /// §5.4/§1.6). There is no three-bend override on a fold.
    #[must_use]
    pub const fn two_bend_corner_override(&self) -> &TwoBendCornerOverride {
        &self.two_bend_corner_override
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

    /// The mutable two-bend corner override, for setting the values before
    /// `add`. Its `setOverride` checks the bend lines as they stand then: two or more
    /// lines that meet at no corner refuse it (code 3).
    #[must_use]
    pub fn two_bend_corner_override_mut(&mut self) -> &mut TwoBendCornerOverride {
        let (timeline, face, lines) = (
            self.timeline.clone(),
            self.stationary_face,
            Rc::clone(&self.bend_lines),
        );
        let override_ = std::mem::replace(
            &mut self.two_bend_corner_override,
            TwoBendCornerOverride::input(),
        );
        self.two_bend_corner_override =
            override_.with_support(move || corner_support(&timeline, face, &lines.borrow().lines));
        &mut self.two_bend_corner_override
    }
}

// ---------------------------------------------------------------------------
// The fold request: the validation `add` and every feature edit run
// ---------------------------------------------------------------------------

/// The state of a fold: what `add` validates and a created feature stores.
#[derive(Clone, Debug)]
struct FoldState {
    stationary_face: Option<FaceRef>,
    lines: LinesState,
    is_use_corner_relief: bool,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
    two_bend_corner_override: TwoBendCornerOverride,
}

impl FoldState {
    /// The fold values parameters hold, in creation order: one signed `BendAngle` per bend
    /// line in line order (a line keeps its parameter while it stays), then the active
    /// overrides.
    fn slots(&mut self) -> Vec<Slot<'_>> {
        let mut rank = 0;
        let mut slots: Vec<Slot<'_>> = Vec::new();
        for line in &mut self.lines.lines {
            slots.push(Slot {
                role: "BendAngle",
                ordinal: usize::try_from(line.serial).unwrap_or(usize::MAX),
                quantity: Quantity::Angle,
                display: Display::Radians,
                rank: Some(rank),
                value: &mut line.angle,
            });
            rank += 1;
        }
        slots.extend(self.bend_radius_override.slots(&mut rank));
        slots.extend(self.bend_relief_override.slots(&mut rank));
        slots.extend(self.two_bend_corner_override.slots(&mut rank));
        slots
    }
}

/// The fold request and compute validation (§1.10, §12.6): a missing stationary face,
/// zero bend lines, a bend angle that does not evaluate as an angle (a real in radians, a
/// string with bare numbers in radians), then [`fold_validate_inputs`] over the
/// effective values — `rule` with the active overrides applied. The first failure is
/// returned with code 3 (the compute identifier is the message).
fn validate_fold(
    state: &FoldState,
    rule: &SheetMetalRule,
    scope: &Scope,
) -> Result<(Vec<f64>, EffectiveRuleValues), SheetMetalError> {
    if state.stationary_face.is_none() {
        return Err(SheetMetalError::BadApi(STATIONARY_FACE_MUST_BE_SET_MSG));
    }
    if state.lines.lines.is_empty() {
        return Err(SheetMetalError::BadApi(AT_LEAST_ONE_BEND_LINE_MSG));
    }
    let bend_angles = state
        .lines
        .lines
        .iter()
        .map(|line| {
            scope
                .evaluate(&line.angle, value::ANGLE)
                .ok_or(SheetMetalError::BadApi(INVALID_BEND_ANGLE_MSG))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut effective = EffectiveRuleValues::from_rule(rule)?;
    effective
        .apply_bend_radius(&state.bend_radius_override, scope)
        .and_then(|()| effective.apply_bend_relief(&state.bend_relief_override, scope))
        .and_then(|()| effective.apply_two_bend(&state.two_bend_corner_override, scope))
        .map_err(SheetMetalError::BadApi)?;
    let values = FoldComputeValues {
        bend_angles: bend_angles.clone(),
        k_factor: rule.k_factor(),
        bend_radius: effective.bend_radius,
        relief_shape: effective.relief_shape,
        relief_width: effective.relief_width,
        relief_depth: effective.relief_depth,
        relief_allowed: state.lines.lines.iter().any(|line| line.allow_relief),
        is_use_corner_relief: state.is_use_corner_relief,
        two_bend_shape: effective.two_bend_shape,
        two_bend_size: effective.two_bend_size,
        compute_version: None,
        resabs: kernel::resabs(),
    };
    match fold_validate_inputs(&values) {
        Some(failure) => Err(SheetMetalError::BadApi(failure)),
        None => Ok((bend_angles, effective)),
    }
}

/// The stationary face does not lie on a sheet-metal body of the design.
const FOLD_BODY_MISSING: &str = failure::FOLD_BODY_NOT_SHEET;

/// The geometric step of a fold: the feature's current state (the one it was added with
/// until the record exists), validated like `add` and then folded into its body.
struct FoldStep {
    record: OnceCell<Weak<RefCell<FoldRecord>>>,
    initial: FoldState,
    shared: Weak<RefCell<FoldShared>>,
}

impl ComputeStep for FoldStep {
    fn compute(
        &self,
        bodies: &mut BodySet,
        parameters: &ParameterStore,
    ) -> Result<(), SheetMetalError> {
        let state = match self.record.get().and_then(Weak::upgrade) {
            Some(record) => record.borrow().state.clone(),
            None => self.initial.clone(),
        };
        let rule = self
            .shared
            .upgrade()
            .map_or_else(SheetMetalRule::fail_safe, |shared| {
                effective_rule(shared.borrow().active_rule.rule())
            });
        let scope = parameters.scope(Some(rule.thickness().value()?));
        let (angles, effective) = validate_fold(&state, &rule, &scope)?;
        let face = state
            .stationary_face
            .ok_or(SheetMetalError::BadApi(STATIONARY_FACE_MUST_BE_SET_MSG))?;
        let mut body = bodies
            .take_copy(face.body())
            .ok_or(SheetMetalError::Compute(FOLD_BODY_MISSING))?;
        let lines: Vec<geometry::FoldLine> = state
            .lines
            .lines
            .iter()
            .zip(angles)
            .map(|(line, angle)| geometry::FoldLine {
                start: line.bend_line.start(),
                end: line.bend_line.end(),
                angle,
                position: match line.position {
                    FoldBendLinePositionTypes::Start => geometry::FoldLinePosition::Start,
                    FoldBendLinePositionTypes::Center => geometry::FoldLinePosition::Center,
                    FoldBendLinePositionTypes::End => geometry::FoldLinePosition::End,
                },
            })
            .collect();
        geometry::fold(
            &mut body,
            face,
            &lines,
            geometry::BendValues {
                radius: effective.bend_radius,
                k_factor: rule.k_factor(),
            },
        )?;
        bodies.replace(body)
    }
}

// ---------------------------------------------------------------------------
// §12.5 FoldFeature
// ---------------------------------------------------------------------------

/// The one record every handle of a created fold shares.
#[derive(Debug)]
struct FoldRecord {
    id: FoldId,
    name: String,
    timeline: TimelineObject,
    state: FoldState,
    /// The parameters that hold the bend angles and the override values.
    numbers: Numbers,
}

impl FoldRecord {
    /// Brings the fold's parameters in line with its state.
    fn reconcile(&mut self) {
        let timeline = self.timeline.timeline();
        let entry = self.timeline.entry();
        self.numbers.reconcile(&timeline, entry, self.state.slots());
    }
}

/// The collection state the feature handles see.
#[derive(Debug, Default)]
struct FoldShared {
    records: Vec<Rc<RefCell<FoldRecord>>>,
    active_rule: RuleBinding,
}

/// §12.5: the created fold feature — a handle onto the one record the collection keeps,
/// so `add`, `item`, `itemByName` and every clone see the same state.
///
/// The setters edit an existing feature (§1.10): they need the timeline marker
/// immediately before the feature ([`FoldFeature::timeline_object`] → `roll_to(true)`),
/// otherwise they fail with code 3 (`CANNOT_BE_EDITED_MSG`) and change nothing;
/// the edited fold must then pass the `add` validation before it is written.
#[derive(Clone, Debug)]
pub struct FoldFeature {
    record: Rc<RefCell<FoldRecord>>,
    shared: Rc<RefCell<FoldShared>>,
}

impl FoldFeature {
    /// The edit pattern (§1.10): the roll-back gate, `edit` on a candidate copy of the
    /// fold, the fold validation of the candidate, then the write.
    fn edit<R>(
        &self,
        edit: impl FnOnce(&mut FoldState) -> Result<R, SheetMetalError>,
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
        validate_fold(&candidate, &rule, &scope)?;
        let mut record = self.record.borrow_mut();
        record.state = candidate;
        record.reconcile();
        Ok(result)
    }

    /// The feature identity.
    #[must_use]
    pub fn id(&self) -> FoldId {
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

    /// `stationaryFace` (§12.5): get.
    #[must_use]
    pub fn stationary_face(&self) -> Option<FaceRef> {
        self.record.borrow().state.stationary_face
    }

    /// `stationaryFace` (§12.5): set — the roll-back edit, then the input setter's checks
    /// against the bodies at the marker (just before the fold).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] (code 3) for the roll-back gate or a refused face.
    pub fn set_stationary_face(&self, face: Option<FaceRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            let timeline = self.record.borrow().timeline.timeline();
            self.edit(|state| {
                let Some(face) = face else {
                    return Err(SheetMetalError::BadApi(INVALID_STATIONARY_FACE_ARG_MSG));
                };
                check_stationary_face(&timeline, face)?;
                state.stationary_face = Some(face);
                Ok(true)
            })
        })
    }

    /// `bendLines` (§12.5): the feature's bend lines (not temporary).
    #[must_use]
    pub fn bend_lines(&self) -> FoldBendLineDefinitions {
        FoldBendLineDefinitions {
            owner: LinesOwner::Feature(self.clone()),
        }
    }

    /// `isUseCornerRelief` (§12.5): get.
    #[must_use]
    pub fn is_use_corner_relief(&self) -> bool {
        self.record.borrow().state.is_use_corner_relief
    }

    /// `isUseCornerRelief` (§12.5): set — the roll-back edit.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] (code 3) for the roll-back gate or a failing
    /// validation.
    pub fn set_is_use_corner_relief(
        &self,
        use_corner_relief: bool,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            self.edit(|state| {
                state.is_use_corner_relief = use_corner_relief;
                Ok(true)
            })
        })
    }

    /// `bendRadiusOverride` (§12.5): the feature's override, a live view whose changes
    /// edit the feature through the roll-back edit pattern.
    #[must_use]
    pub fn bend_radius_override(&self) -> BendRadiusOverride {
        let (read, write) = (self.clone(), self.clone());
        BendRadiusOverride::hosted(OverrideHost::new(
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
        ))
    }

    /// `bendReliefOverride` (§12.5): the feature's override, a live view.
    #[must_use]
    pub fn bend_relief_override(&self) -> BendReliefOverride {
        let (read, write) = (self.clone(), self.clone());
        BendReliefOverride::hosted(OverrideHost::new(
            self.record.borrow().timeline.timeline(),
            move || read.record.borrow().state.bend_relief_override.clone(),
            move |change| {
                api(|| {
                    write.edit(|state| {
                        change(&mut state.bend_relief_override);
                        Ok(())
                    })
                })
            },
        ))
    }

    /// `twoBendCornerOverride` (§12.5): the feature's override, a live view. Its
    /// `setOverride` checks the stored bend lines before the roll-back: two or more lines
    /// that meet at no corner refuse it (code 3).
    #[must_use]
    pub fn two_bend_corner_override(&self) -> TwoBendCornerOverride {
        let (read, write, check) = (self.clone(), self.clone(), self.clone());
        TwoBendCornerOverride::hosted(OverrideHost::new(
            self.record.borrow().timeline.timeline(),
            move || read.record.borrow().state.two_bend_corner_override.clone(),
            move |change| {
                api(|| {
                    write.edit(|state| {
                        change(&mut state.two_bend_corner_override);
                        Ok(())
                    })
                })
            },
        ))
        .with_support(move || {
            let record = check.record.borrow();
            corner_support(
                &record.timeline.timeline(),
                record.state.stationary_face,
                &record.state.lines.lines,
            )
        })
    }
}

// ---------------------------------------------------------------------------
// §12.1 FoldFeatures (collection)
// ---------------------------------------------------------------------------

/// §12.1: the fold feature collection (`item`, `count`, `itemByName`,
/// `createInput`, `add`).
///
/// `add` and the feature edits validate against the rule set with
/// [`FoldFeatures::set_active_rule`], or the fail-safe rule when none is set (§4.4).
#[derive(Debug, Default)]
pub struct FoldFeatures {
    shared: Rc<RefCell<FoldShared>>,
    timeline: Timeline,
}

impl FoldFeatures {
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

    /// Sets the rule `add` and the edits validate against; `None` falls back to the
    /// fail-safe rule (§4.4).
    ///
    /// While set, the rule is used by the component: its `isUsed` reads true and its
    /// `deleteMe` is refused (§4.2).
    pub fn set_active_rule(&mut self, rule: Option<SheetMetalRule>) {
        self.shared.borrow_mut().active_rule.set(rule);
    }

    /// `count` (§12.1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.shared.borrow().records.len()
    }

    /// `item` (§12.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<FoldFeature> {
        let record = Rc::clone(self.shared.borrow().records.get(index)?);
        Some(FoldFeature {
            record,
            shared: Rc::clone(&self.shared),
        })
    }

    /// `itemByName` (§12.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<FoldFeature> {
        let index = self
            .shared
            .borrow()
            .records
            .iter()
            .position(|record| record.borrow().name == name)?;
        self.item(index)
    }

    /// `createInput(stationaryFace)` (§12.1): the factory — the face that does not move
    /// during the fold; the bend lines have to lie on it. The factory refuses only a null
    /// face (code 3); the face itself is checked when the fold computes.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-face literal.
    pub fn create_fold_feature_input(
        &self,
        stationary_face: Option<FaceRef>,
    ) -> Result<FoldFeatureInput, SheetMetalError> {
        api(|| {
            let Some(stationary_face) = stationary_face else {
                return Err(SheetMetalError::BadApi(INVALID_STATIONARY_FACE_ARG_MSG));
            };
            Ok(FoldFeatureInput::new(
                self.timeline.clone(),
                stationary_face,
            ))
        })
    }

    /// `add(input)` (§12.1): creates the fold feature.
    ///
    /// The checks run in this order: a missing stationary face (unreachable here, the
    /// factory requires one), **zero bend lines**, then per line an angle that does not
    /// evaluate (`INVALID_BEND_ANGLE_MSG`). The compute validation of §12.6 then runs
    /// over the evaluated angles and the effective rule/override values, so a fold at
    /// angle 0 fails with `FOLD_ANGLE_OUT_OF_RANGE` (code 3), and the fold is built: a
    /// stationary face that is not a flat face of a sheet body, or a line that does
    /// not lie on it and cross it, fails the add.
    ///
    /// The feature then copies the input: the stationary face, the bend lines
    /// (not temporary any more), the corner-relief flag and the three overrides
    /// (feature-side copies, §1.6), and goes into the timeline at the marker.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing message or compute identifier.
    pub fn add(&mut self, input: FoldFeatureInput) -> Result<FoldFeature, SheetMetalError> {
        api(|| {
            let mut state = FoldState {
                stationary_face: input.stationary_face,
                lines: input.bend_lines.borrow().clone(),
                is_use_corner_relief: input.is_use_corner_relief,
                bend_radius_override: input.bend_radius_override.materialized(),
                bend_relief_override: input.bend_relief_override.materialized(),
                two_bend_corner_override: input.two_bend_corner_override.materialized(),
            };
            // A new fold with the two-bend corner override on needs its corner, whatever
            // the number of lines.
            if state.two_bend_corner_override.is_overridden()
                && !lines_form_a_corner(&state.lines.lines)
            {
                return Err(SheetMetalError::BadApi(NO_CORNER_MSG));
            }
            // The fold computes with the values its parameters will hold.
            normalize(state.slots());
            let rule = effective_rule(self.shared.borrow().active_rule.rule());
            let scope = self.timeline.scope(Some(rule.thickness().value()?));
            validate_fold(&state, &rule, &scope)?;
            let step = Rc::new(FoldStep {
                record: OnceCell::new(),
                initial: state.clone(),
                shared: Rc::downgrade(&self.shared),
            });
            let timeline = self.timeline.add_step(step.clone())?;
            let mut shared = self.shared.borrow_mut();
            let name = format!("Fold{}", self.timeline.take_name_number(NameClass::Fold));
            let record = Rc::new(RefCell::new(FoldRecord {
                id: FoldId::new(shared.records.len() as u32),
                name,
                timeline,
                state,
                numbers: Numbers::default(),
            }));
            let _ = step.record.set(Rc::downgrade(&record));
            shared.records.push(Rc::clone(&record));
            // The rule enters the design before the fold's values become parameters.
            shared.active_rule.enter_design(&self.timeline)?;
            drop(shared);
            record.borrow_mut().reconcile();
            Ok(FoldFeature {
                record,
                shared: Rc::clone(&self.shared),
            })
        })
    }
}

// ---------------------------------------------------------------------------
// §12.6 compute-time input validation (the modelable steps)
// ---------------------------------------------------------------------------

/// §12.6: the effective rule/override values the fold compute validates, in cm
/// and radians.
///
/// The effective values resolve rule/override pairs (§5); resolving them is the
/// caller's job. `compute_version` is the fold's compute version
/// ([`fold_compute_version`] from the feature's birthday); `None` stands for an
/// absent feature object, which uses the current angle rule. `resabs` is the
/// kernel's per-thread absolute positional tolerance (default [`DEFAULT_RESABS`]).
#[derive(Clone, Debug)]
pub struct FoldComputeValues {
    /// The bend angles, one per line, in line order (§12.6 step 4).
    pub bend_angles: Vec<f64>,
    /// The effective K factor (§12.6 step 5).
    pub k_factor: f64,
    /// The effective bend radius, cm (§12.6 step 6).
    pub bend_radius: f64,
    /// The effective bend relief shape (§12.6 step 7).
    pub relief_shape: BendReliefShapes,
    /// The relief width, cm (§12.6 step 7).
    pub relief_width: f64,
    /// The relief depth, cm (§12.6 step 7).
    pub relief_depth: f64,
    /// Whether the first bend line that allows bend relief exists (§12.6 step
    /// 7); when false the relief bounds are not checked.
    pub relief_allowed: bool,
    /// `isUseCornerRelief` (§12.6 step 8).
    pub is_use_corner_relief: bool,
    /// The two-bend corner relief shape (§12.6 step 8).
    pub two_bend_shape: TwoBendReliefShapes,
    /// The two-bend corner relief size, cm (§12.6 step 8).
    pub two_bend_size: f64,
    /// The fold's compute version (§12.6 step 4); `None` = feature absent.
    pub compute_version: Option<u32>,
    /// The kernel's absolute positional tolerance (§12.6 step 4).
    pub resabs: f64,
}

impl Default for FoldComputeValues {
    fn default() -> Self {
        Self {
            bend_angles: Vec::new(),
            k_factor: 0.0,
            bend_radius: 0.0,
            // Tear: neither relief bound applies (step 7).
            relief_shape: BendReliefShapes::Tear,
            relief_width: 0.0,
            relief_depth: 0.0,
            relief_allowed: false,
            // The input default.
            is_use_corner_relief: true,
            two_bend_shape: TwoBendReliefShapes::Tear,
            two_bend_size: 0.0,
            compute_version: None,
            resabs: DEFAULT_RESABS,
        }
    }
}

/// §12.6 step 4: the fold compute version derived from the feature's birthday:
/// below 91 gives 1, below 94 gives 2, up to and including 99 gives 3, and 100
/// or later gives 4. Only folds whose birthday is below 100 use the legacy
/// angle rule.
#[must_use]
pub const fn fold_compute_version(birthday: u32) -> u32 {
    if birthday < 91 {
        1
    } else if birthday < 94 {
        2
    } else if birthday <= 99 {
        3
    } else {
        4
    }
}

/// §12.6 step 4: the per-line angle check. Returns the first failing failure
/// identifier, or `None` when the angle passes.
///
/// **Current rule** (`legacy` false — the feature object absent or version
/// greater than 3): first fails when `a <= −π` or `a >= π`; then
/// passes only when `resabs < |a|` or `resabs == |a|` — i.e. `|a| >= resabs`
/// (the kernel tolerance, default 1e-6). So 0 and ±180° fail, and NaN
/// fails (it passes the first comparison but not the second).
///
/// **Legacy rule** (`legacy` true — version 3 or less): fails when `a <= 0` or
/// `a >= π`. Negative angles fail; NaN is **not** rejected by these comparisons
/// (it passes).
#[must_use]
pub fn fold_angle_check(angle: f64, legacy: bool, resabs: f64) -> Option<&'static str> {
    let pi = std::f64::consts::PI;
    if legacy {
        if angle <= 0.0 || angle >= pi {
            return Some(failure::FOLD_ANGLE_OUT_OF_RANGE_OLD_RULE);
        }
        return None;
    }
    if angle <= -pi || angle >= pi {
        return Some(failure::FOLD_ANGLE_OUT_OF_RANGE);
    }
    if resabs < angle.abs() || resabs == angle.abs() {
        None
    } else {
        Some(failure::FOLD_ANGLE_OUT_OF_RANGE)
    }
}

/// §12.6 the fold compute's input validation: the modelable steps, in order.
/// Returns the first failing failure identifier, or
/// `None` when all pass.
///
/// The checks on the body itself (the stationary face is a flat face of a sheet body,
/// each line lies on it and crosses it) run when the fold is built, after this
/// function passes.
///
/// The modeled steps: 4 (per-line angles, [`fold_angle_check`]), 5 (K factor in
/// [0, 1] — both bounds pass; NaN passes both comparisons), 6 (radius ≥ 0.001 cm
/// — NaN passes), 7 (for the first line that allows relief: Straight/Round need
/// width ≥ 1e-5 and depth ≥ 1e-5, then Round needs depth ≥ width/2 (the
/// shared round-relief check); Tear skips
/// everything) and 8 (`isUseCornerRelief` with Round/Square two-bend shape needs
/// size ≥ 1e-5).
#[must_use]
pub fn fold_validate_inputs(values: &FoldComputeValues) -> Option<&'static str> {
    // 4. The bend angles, in line order; the legacy rule when the stored
    //    version is 3 or less.
    let legacy = values.compute_version.is_some_and(|version| version <= 3);
    for angle in &values.bend_angles {
        if let Some(id) = fold_angle_check(*angle, legacy, values.resabs) {
            return Some(id);
        }
    }
    // 5. The effective K factor must be in [0, 1], both included
    //    (`k < 0 || 1 < k` fails; NaN passes both comparisons).
    if values.k_factor < 0.0 || 1.0 < values.k_factor {
        return Some(failure::FOLD_K_FACTOR_OUT_OF_RANGE);
    }
    // 6. The effective bend radius must be ≥ 0.001 cm
    //    (`r <= 0.001 && r != 0.001` fails; NaN passes).
    if values.bend_radius < FOLD_MIN_RADIUS_CM {
        return Some(failure::FOLD_RADIUS_TOO_SMALL);
    }
    // 7. Relief bounds, for the first line that allows relief; only Straight
    //    and Round carry them (`shape & ~2 == 0`), Tear skips everything.
    if values.relief_allowed
        && matches!(
            values.relief_shape,
            BendReliefShapes::Straight | BendReliefShapes::Round
        )
    {
        if values.relief_width < FOLD_RELIEF_MIN_CM {
            return Some(failure::RELIEF_WIDTH_TOO_SMALL);
        }
        if values.relief_depth < FOLD_RELIEF_MIN_CM {
            return Some(failure::RELIEF_DEPTH_NEGATIVE);
        }
    }
    // 7 (cont.). Round relief: depth ≥ width/2 (the shared round-relief check; the
    //    other shapes pass).
    if values.relief_allowed
        && values.relief_shape == BendReliefShapes::Round
        && values.relief_width * 0.5 > values.relief_depth
    {
        return Some(failure::ROUND_RELIEF_TOO_SHALLOW);
    }
    // 8. Corner relief: `isUseCornerRelief` with Round or Square two-bend shape
    //    needs size ≥ 1e-5 cm (`shape < 2 && size <= 1e-5 && size != 1e-5`).
    if values.is_use_corner_relief
        && matches!(
            values.two_bend_shape,
            TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
        )
        && values.two_bend_size < FOLD_CORNER_RELIEF_MIN_CM
    {
        return Some(failure::CORNER_RELIEF_SIZE_TOO_SMALL);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::FaceKind;
    use crate::testing::held;
    use cw_features::FeatureErrorCode;

    fn real(value: f64) -> ValueInput {
        ValueInput::Real(value)
    }

    thread_local! {
        /// The measured plate each test folds (one per test thread).
        static PLATE: Timeline = crate::testing::plate();
    }

    /// The plate's top face (`id` is ignored: every test folds the same face).
    fn face(_id: u32) -> FaceRef {
        PLATE.with(crate::testing::top_face)
    }

    /// The top-face line across the plate at x = `x`, drawn toward +y and overhanging
    /// both long edges.
    fn line(x: u32) -> FoldSketchLine {
        let x = f64::from(x);
        FoldSketchLine::new(Point3::new(x, -1.0, 0.25), Point3::new(x, 7.0, 0.25))
    }

    /// A fold collection on the plate's timeline.
    fn plate_folds() -> FoldFeatures {
        PLATE.with(FoldFeatures::with_timeline)
    }

    /// An input with one valid bend line, ready for `add`.
    fn one_line_input(features: &FoldFeatures) -> FoldFeatureInput {
        one_line_input_at(features, 7)
    }

    /// A one-line fold of the plate's current top face along x = `x`.
    fn one_line_input_at(features: &FoldFeatures, x: u32) -> FoldFeatureInput {
        let input = features.create_fold_feature_input(Some(face(1))).unwrap();
        input
            .bend_lines()
            .add(
                Some(line(x)),
                Some(real(-std::f64::consts::FRAC_PI_2)),
                FoldBendLinePositionTypes::Start,
                true,
            )
            .unwrap();
        input
    }

    #[test]
    fn create_input_null_stationary_face() {
        // §12.1: the factory rejects a null stationary face.
        let features = plate_folds();
        let err = features.create_fold_feature_input(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_STATIONARY_FACE_ARG_MSG);
        // The factory checks only for null; the face is checked when the fold computes.
        assert!(features.create_fold_feature_input(Some(face(3))).is_ok());
    }

    #[test]
    fn input_defaults() {
        // §12.2: isUseCornerRelief defaults true; the three
        // overrides are temporary and inactive; the bend lines are empty.
        let features = plate_folds();
        let input = features.create_fold_feature_input(Some(face(1))).unwrap();
        assert_eq!(input.stationary_face(), Some(face(1)));
        assert!(input.is_use_corner_relief());
        assert_eq!(input.bend_lines().count(), 0);
        assert!(input.bend_radius_override().is_temporary());
        assert!(!input.bend_radius_override().is_overridden());
        assert!(input.bend_relief_override().is_temporary());
        assert!(!input.bend_relief_override().is_overridden());
        assert!(input.two_bend_corner_override().is_temporary());
        assert!(!input.two_bend_corner_override().is_overridden());
    }

    #[test]
    fn stationary_face_setter_null_literal() {
        // §12.2: the setter's null-face message.
        let features = plate_folds();
        let mut input = features.create_fold_feature_input(Some(face(1))).unwrap();
        let err = input.set_stationary_face(None).unwrap_err();
        assert_eq!(err.message(), INVALID_STATIONARY_FACE_ARG_MSG);
        assert!(input.set_stationary_face(Some(face(2))).unwrap());
        assert_eq!(input.stationary_face(), Some(face(2)));
    }

    #[test]
    fn stationary_face_setter_checks_the_body_then_the_planarity() {
        // §12.2: a face of no body of the design, then a curved face, are refused and the
        // stored face is kept; a flat face of the sheet is taken.
        let timeline = crate::testing::flanged_plate();
        let features = FoldFeatures::with_timeline(&timeline);
        let top = crate::testing::top_face(&timeline);
        let mut input = features.create_fold_feature_input(Some(top)).unwrap();
        let err = input
            .set_stationary_face(Some(crate::testing::loose_face(7)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), STATIONARY_FACE_NO_BODY_MSG);
        let curved = crate::testing::faces_of(&timeline, FaceKind::BendInner)[0];
        let err = input.set_stationary_face(Some(curved)).unwrap_err();
        assert_eq!(err.message(), STATIONARY_FACE_NOT_PLANAR_MSG);
        assert_eq!(input.stationary_face(), Some(top));
        let bottom = crate::testing::largest(&timeline, FaceKind::Opposite);
        assert!(input.set_stationary_face(Some(bottom)).unwrap());
        assert_eq!(input.stationary_face(), Some(bottom));
    }

    #[test]
    fn bend_line_add_null_literals() {
        // §12.3: the line first, then the angle.
        let features = plate_folds();
        let input = features.create_fold_feature_input(Some(face(1))).unwrap();
        let err = input
            .bend_lines()
            .add(
                None,
                Some(real(0.5)),
                FoldBendLinePositionTypes::Start,
                true,
            )
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_BEND_LINE_ARG_MSG);
        let err = input
            .bend_lines()
            .add(Some(line(1)), None, FoldBendLinePositionTypes::Start, true)
            .unwrap_err();
        assert_eq!(err.message(), INVALID_BEND_ANGLE_ARG_MSG);
        // No angle range check in the API: any angle stores.
        input
            .bend_lines()
            .add(
                Some(line(1)),
                Some(real(f64::NAN)),
                FoldBendLinePositionTypes::End,
                false,
            )
            .unwrap();
        assert_eq!(input.bend_lines().count(), 1);
        let stored = input.bend_lines().item(0).unwrap();
        assert_eq!(stored.bend_line().unwrap(), line(1));
        assert_eq!(
            stored.line_position().unwrap(),
            FoldBendLinePositionTypes::End
        );
        assert!(!stored.is_bend_relief_allowed().unwrap());
        assert!(stored.is_temporary());
    }

    #[test]
    fn add_zero_bend_lines_fails() {
        // §12.1/§1.10: add with an empty bendLines fails with code 3 and
        // leaves the collection unchanged.
        let mut features = plate_folds();
        let input = features.create_fold_feature_input(Some(face(1))).unwrap();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), AT_LEAST_ONE_BEND_LINE_MSG);
        assert_eq!(features.count(), 0);
    }

    /// Folds a fresh plate along the line x = 4 (drawn toward +y across its top face) and
    /// returns the body bounds.
    fn folded_bounds(angle: ValueInput, position: FoldBendLinePositionTypes) -> [f64; 6] {
        let timeline = crate::testing::plate();
        let mut features = FoldFeatures::with_timeline(&timeline);
        let input = features
            .create_fold_feature_input(Some(crate::testing::top_face(&timeline)))
            .unwrap();
        input
            .bend_lines()
            .add(Some(line(4)), Some(angle), position, true)
            .unwrap();
        features.add(input).unwrap();
        crate::testing::bounds(&timeline)
    }

    fn assert_near(got: [f64; 6], expected: [f64; 6]) {
        for (g, e) in got.iter().zip(expected) {
            assert!(
                (g - e).abs() < 1e-8,
                "bounds {got:?}, expected {expected:?}"
            );
        }
    }

    #[test]
    fn the_measured_fold_keeps_the_reference_side_and_bends_the_other_down() {
        // §22.1: the x ≥ 4 side (the one holding the face's centre) stays; −π/2 bends the
        // rest toward −z with the bend starting on the line. R = T = 0.25, K = 0.44, so
        // the moving leg is 4 − π/2·0.36 long and hangs from z = −0.25.
        use std::f64::consts::FRAC_PI_2;
        let text = |s: &str| ValueInput::Expression(s.to_owned());
        // The measured case passes the real −π/2, which its parameter keeps to seven
        // decimals.
        let measured = folded_bounds(real(-FRAC_PI_2), FoldBendLinePositionTypes::Start);
        assert!(
            (measured[2] + 3.684_513_325_3).abs() < 1e-10,
            "{measured:?}"
        );
        let allowance = FRAC_PI_2 * 0.36;
        assert_near(
            folded_bounds(text("-90 deg"), FoldBendLinePositionTypes::Start),
            [3.5, 0.0, -0.25 - (4.0 - allowance), 10.0, 6.0, 0.25],
        );
        // Centre takes half the allowance from each side, End all of it from the
        // stationary side.
        assert_near(
            folded_bounds(text("-90 deg"), FoldBendLinePositionTypes::Center),
            [
                3.5 + allowance / 2.0,
                0.0,
                -0.25 - (4.0 - allowance / 2.0),
                10.0,
                6.0,
                0.25,
            ],
        );
        assert_near(
            folded_bounds(text("-90 deg"), FoldBendLinePositionTypes::End),
            [3.5 + allowance, 0.0, -4.25, 10.0, 6.0, 0.25],
        );
        // A positive angle bends toward the face's outward normal (+z).
        assert_near(
            folded_bounds(text("90 deg"), FoldBendLinePositionTypes::Start),
            [3.5, 0.0, 0.0, 10.0, 6.0, 0.5 + (4.0 - allowance)],
        );
    }

    #[test]
    fn add_success_naming_and_transfer() {
        // §12.1/§12.5: the feature carries the input snapshot; naming by
        // the fold counter; the overrides transfer.
        let mut features = plate_folds();
        let stationary = face(1);
        let mut input = one_line_input(&features);
        assert!(
            input
                .bend_radius_override_mut()
                .set_override(Some(real(0.4)))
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
        input.set_is_use_corner_relief(false);
        let feature = features.add(input).unwrap();
        assert_eq!(feature.name(), "Fold1");
        assert_eq!(feature.id(), FoldId::new(0));
        assert_eq!(feature.stationary_face(), Some(stationary));
        assert!(!feature.is_use_corner_relief());
        assert_eq!(feature.bend_lines().count(), 1);
        assert!(!feature.bend_lines().item(0).unwrap().is_temporary());
        assert!(feature.bend_radius_override().is_overridden());
        assert_eq!(
            held(feature.bend_radius_override().bend_radius()),
            Some(real(0.4))
        );
        assert!(feature.bend_relief_override().is_overridden());
        assert_eq!(
            feature.bend_relief_override().shape(),
            BendReliefShapes::Straight
        );
        assert!(!feature.two_bend_corner_override().is_overridden());
        // The second fold is named Fold2.
        let second = features.add(one_line_input_at(&features, 2)).unwrap();
        assert_eq!(second.name(), "Fold2");
        assert!(features.item_by_name("Fold2").is_some());
        // An input without overrides leaves the feature's overrides inactive.
        let mut features = plate_folds();
        let feature = features.add(one_line_input_at(&features, 5)).unwrap();
        assert!(!feature.bend_radius_override().is_overridden());
        assert!(!feature.bend_relief_override().is_overridden());
        assert!(!feature.two_bend_corner_override().is_overridden());
    }

    #[test]
    fn the_two_bend_corner_override_needs_bend_lines_that_meet() {
        use crate::enums::TwoBendCornerOverridePlacements::Intersection;
        let square = |o: &mut TwoBendCornerOverride| {
            o.set_override(TwoBendReliefShapes::Square, Some(real(0.7)), Intersection)
        };
        let mut features = plate_folds();
        // One line: turning it on is allowed, but add needs the corner (code 3) and
        // creates nothing.
        let mut input = one_line_input(&features);
        assert!(square(input.two_bend_corner_override_mut()).unwrap());
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), NO_CORNER_MSG);
        assert_eq!(features.count(), 0);
        // Two parallel lines meet at no corner: turning it on is refused and nothing is
        // stored.
        let mut input = one_line_input_at(&features, 3);
        input
            .bend_lines()
            .add(
                Some(line(7)),
                Some(real(-std::f64::consts::FRAC_PI_2)),
                FoldBendLinePositionTypes::Start,
                true,
            )
            .unwrap();
        let err = square(input.two_bend_corner_override_mut()).unwrap_err();
        assert_eq!(err.message(), NO_CORNER_MSG);
        assert!(!input.two_bend_corner_override().is_overridden());
        // Two lines that share an endpoint form the corner.
        let mut input = features.create_fold_feature_input(Some(face(1))).unwrap();
        for bend_line in [
            FoldSketchLine::new(Point3::new(3.0, 0.0, 0.25), Point3::new(3.0, 3.0, 0.25)),
            FoldSketchLine::new(Point3::new(3.0, 3.0, 0.25), Point3::new(10.0, 3.0, 0.25)),
        ] {
            input
                .bend_lines()
                .add(
                    Some(bend_line),
                    Some(real(-std::f64::consts::FRAC_PI_2)),
                    FoldBendLinePositionTypes::Start,
                    true,
                )
                .unwrap();
        }
        assert!(square(input.two_bend_corner_override_mut()).unwrap());
        // On a created fold the check reads the stored lines and comes before the
        // roll-back: a one-line fold at the end of the timeline gets the roll-back
        // refusal instead.
        let feature = features.add(one_line_input(&features)).unwrap();
        let err = square(&mut feature.two_bend_corner_override()).unwrap_err();
        assert_eq!(err.message(), CANNOT_BE_EDITED_MSG);
        // Rolled back, a second parallel line is stored on the fold; then the fold has
        // two lines that meet at no corner and turning the override on is refused.
        assert!(feature.timeline_object().roll_to(true));
        feature
            .bend_lines()
            .add(
                Some(line(3)),
                Some(real(-std::f64::consts::FRAC_PI_2)),
                FoldBendLinePositionTypes::Start,
                true,
            )
            .unwrap();
        let err = square(&mut feature.two_bend_corner_override()).unwrap_err();
        assert_eq!(err.message(), NO_CORNER_MSG);
        assert!(!feature.two_bend_corner_override().is_overridden());
    }

    #[test]
    fn bend_angle_value_contexts() {
        // §12.4: the getter returns the stored input on an input definition and
        // null on a feature; the setter works in both contexts.
        let mut features = plate_folds();
        let input = one_line_input(&features);
        let stored = input.bend_lines().item(0).unwrap().bend_angle_value();
        assert_eq!(stored, Some(real(-std::f64::consts::FRAC_PI_2)));
        // The setter (it takes a value, so there is no null path).
        let def = input.bend_lines().item(0).unwrap();
        assert!(def.set_bend_angle_value(real(1.0)).unwrap());
        assert_eq!(def.bend_angle_value(), Some(real(1.0)));
        // The feature's definitions return null from the getter.
        let feature = features.add(input).unwrap();
        assert!(
            feature
                .bend_lines()
                .item(0)
                .unwrap()
                .bend_angle_value()
                .is_none()
        );
    }

    #[test]
    fn delete_me_input_side() {
        // §12.4: the input path removes the line; a second deleteMe throws the
        // not-attached message.
        let features = plate_folds();
        let input = features.create_fold_feature_input(Some(face(1))).unwrap();
        let first = input
            .bend_lines()
            .add(
                Some(line(1)),
                Some(real(0.5)),
                FoldBendLinePositionTypes::Start,
                true,
            )
            .unwrap();
        let second = input
            .bend_lines()
            .add(
                Some(line(2)),
                Some(real(0.5)),
                FoldBendLinePositionTypes::Start,
                true,
            )
            .unwrap();
        // Deleting the first re-indexes the remaining owner.
        assert!(first.delete_me().unwrap());
        assert_eq!(input.bend_lines().count(), 1);
        assert_eq!(
            input.bend_lines().item(0).unwrap().bend_line().unwrap(),
            line(2)
        );
        assert!(second.delete_me().unwrap());
        assert_eq!(input.bend_lines().count(), 0);
        // The detached definition refuses a second deleteMe.
        let err = first.delete_me().unwrap_err();
        assert_eq!(err.message(), DELETE_NOT_ATTACHED_MSG);
    }

    #[test]
    fn delete_me_feature_last_line_fails() {
        // §1.10: deleting the last line of an existing fold fails with code 3
        // (the builder's zero-bend-lines check) and leaves the fold unchanged.
        let mut features = plate_folds();
        let input = one_line_input(&features);
        let feature = features.add(input).unwrap();
        assert!(feature.timeline_object().roll_to(true));
        let def = feature.bend_lines().item(0).unwrap();
        let err = def.delete_me().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), AT_LEAST_ONE_BEND_LINE_MSG);
        // The fold itself is unchanged.
        assert_eq!(feature.bend_lines().count(), 1);
    }

    #[test]
    fn compute_version_from_birthday() {
        // §12.6: <91 → 1, <94 → 2, ≤99 → 3, ≥100 → 4.
        assert_eq!(fold_compute_version(0), 1);
        assert_eq!(fold_compute_version(90), 1);
        assert_eq!(fold_compute_version(91), 2);
        assert_eq!(fold_compute_version(93), 2);
        assert_eq!(fold_compute_version(94), 3);
        assert_eq!(fold_compute_version(99), 3);
        assert_eq!(fold_compute_version(100), 4);
        assert_eq!(fold_compute_version(250), 4);
    }

    #[test]
    fn angle_rule_current() {
        // §12.6 step 4, current rule: 0 and ±π fail; NaN fails; |a| < resabs
        // fails; −π/2 passes; the resabs boundary passes.
        let pi = std::f64::consts::PI;
        assert_eq!(
            fold_angle_check(0.0, false, DEFAULT_RESABS),
            Some("fold_angle_out_of_range")
        );
        assert_eq!(
            fold_angle_check(pi, false, DEFAULT_RESABS),
            Some("fold_angle_out_of_range")
        );
        assert_eq!(
            fold_angle_check(-pi, false, DEFAULT_RESABS),
            Some("fold_angle_out_of_range")
        );
        assert_eq!(
            fold_angle_check(f64::NAN, false, DEFAULT_RESABS),
            Some("fold_angle_out_of_range")
        );
        // Below the resabs floor (default 1e-6).
        assert_eq!(
            fold_angle_check(1e-7, false, DEFAULT_RESABS),
            Some("fold_angle_out_of_range")
        );
        // Exactly the floor passes (resabs == |a|).
        assert_eq!(
            fold_angle_check(DEFAULT_RESABS, false, DEFAULT_RESABS),
            None
        );
        assert_eq!(
            fold_angle_check(-DEFAULT_RESABS, false, DEFAULT_RESABS),
            None
        );
        // The measured §22.1 angle passes.
        assert_eq!(fold_angle_check(-pi / 2.0, false, DEFAULT_RESABS), None);
    }

    #[test]
    fn angle_rule_legacy() {
        // §12.6 step 4, legacy rule: a ≤ 0 or a ≥ π fails; NaN is NOT rejected
        // by these comparisons.
        let pi = std::f64::consts::PI;
        assert_eq!(
            fold_angle_check(0.0, true, DEFAULT_RESABS),
            Some("fold_angle_out_of_range_old_rule")
        );
        assert_eq!(
            fold_angle_check(-1e-7, true, DEFAULT_RESABS),
            Some("fold_angle_out_of_range_old_rule")
        );
        assert_eq!(
            fold_angle_check(pi, true, DEFAULT_RESABS),
            Some("fold_angle_out_of_range_old_rule")
        );
        assert_eq!(fold_angle_check(pi / 2.0, true, DEFAULT_RESABS), None);
        assert_eq!(fold_angle_check(f64::NAN, true, DEFAULT_RESABS), None);
    }

    #[test]
    fn validate_inputs_order_and_bounds() {
        // §12.6: the first failing check ends validation; the order is angles,
        // K factor, radius, relief, corner relief.
        let mut values = FoldComputeValues {
            bend_angles: vec![-std::f64::consts::FRAC_PI_2],
            k_factor: 0.44,
            bend_radius: 0.25,
            relief_shape: BendReliefShapes::Tear,
            is_use_corner_relief: true,
            two_bend_shape: TwoBendReliefShapes::Tear,
            ..Default::default()
        };
        assert_eq!(fold_validate_inputs(&values), None);

        // A bad angle fails first.
        values.bend_angles = vec![-std::f64::consts::FRAC_PI_2, 0.0];
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::FOLD_ANGLE_OUT_OF_RANGE)
        );
        values.bend_angles = vec![-std::f64::consts::FRAC_PI_2];

        // The legacy rule applies when the stored version is 3 or less.
        values.compute_version = Some(3);
        values.bend_angles = vec![-1.0];
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::FOLD_ANGLE_OUT_OF_RANGE_OLD_RULE)
        );
        values.compute_version = Some(4);
        assert_eq!(fold_validate_inputs(&values), None);

        // K factor: below 0 or above 1 fails; both bounds pass; NaN passes.
        values.k_factor = -0.1;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::FOLD_K_FACTOR_OUT_OF_RANGE)
        );
        values.k_factor = 1.5;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::FOLD_K_FACTOR_OUT_OF_RANGE)
        );
        values.k_factor = 0.0;
        assert_eq!(fold_validate_inputs(&values), None);
        values.k_factor = 1.0;
        assert_eq!(fold_validate_inputs(&values), None);
        values.k_factor = f64::NAN;
        assert_eq!(fold_validate_inputs(&values), None);
        values.k_factor = 0.44;

        // Radius: below 0.001 fails; 0.001 passes; NaN passes.
        values.bend_radius = 0.0;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::FOLD_RADIUS_TOO_SMALL)
        );
        values.bend_radius = 0.001;
        assert_eq!(fold_validate_inputs(&values), None);
        values.bend_radius = f64::NAN;
        assert_eq!(fold_validate_inputs(&values), None);
        values.bend_radius = 0.25;

        // Relief: only checked when a line allows relief, and only for
        // Straight/Round.
        values.relief_allowed = false;
        values.relief_shape = BendReliefShapes::Straight;
        values.relief_width = 0.0;
        values.relief_depth = 0.0;
        assert_eq!(fold_validate_inputs(&values), None);
        values.relief_allowed = true;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::RELIEF_WIDTH_TOO_SMALL)
        );
        values.relief_width = 1e-5;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::RELIEF_DEPTH_NEGATIVE)
        );
        // The fold depth bound is 1e-5 (stricter than the edge flange's ≥ 0).
        values.relief_depth = 5e-6;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::RELIEF_DEPTH_NEGATIVE)
        );
        values.relief_depth = 1e-5;
        // Straight: no round rule.
        assert_eq!(fold_validate_inputs(&values), None);
        // Round: depth ≥ width/2 (the depth must still clear the 1e-5 floor
        // first, so the round rule is what fires).
        values.relief_shape = BendReliefShapes::Round;
        values.relief_width = 0.002;
        values.relief_depth = 1e-5;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::ROUND_RELIEF_TOO_SHALLOW)
        );
        values.relief_depth = 0.001;
        assert_eq!(fold_validate_inputs(&values), None);

        // Corner relief: isUseCornerRelief with Round/Square needs size ≥ 1e-5.
        values.relief_shape = BendReliefShapes::Tear;
        values.two_bend_shape = TwoBendReliefShapes::Square;
        values.two_bend_size = 0.0;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::CORNER_RELIEF_SIZE_TOO_SMALL)
        );
        values.two_bend_size = 1e-5;
        assert_eq!(fold_validate_inputs(&values), None);
        // Without corner relief the size is not checked.
        values.is_use_corner_relief = false;
        values.two_bend_size = 0.0;
        assert_eq!(fold_validate_inputs(&values), None);
        // Tear two-bend shape: not checked.
        values.is_use_corner_relief = true;
        values.two_bend_shape = TwoBendReliefShapes::Tear;
        assert_eq!(fold_validate_inputs(&values), None);
    }
    #[test]
    fn add_runs_the_compute_validation() {
        // §12.6 at add: a fold at angle 0 fails with FOLD_ANGLE_OUT_OF_RANGE (code 3) and is
        // not added; a bare number in an angle string reads radians, so "1.5" passes and
        // "180" (well past π) fails.
        let mut features = plate_folds();
        for (angle, expected) in [
            (real(0.0), Some(failure::FOLD_ANGLE_OUT_OF_RANGE)),
            (
                ValueInput::Expression("180".to_owned()),
                Some(failure::FOLD_ANGLE_OUT_OF_RANGE),
            ),
            (
                ValueInput::Expression("2 cm".to_owned()),
                Some(INVALID_BEND_ANGLE_MSG),
            ),
            (ValueInput::Expression("1.5".to_owned()), None),
        ] {
            let input = features.create_fold_feature_input(Some(face(1))).unwrap();
            input
                .bend_lines()
                .add(
                    Some(line(1)),
                    Some(angle),
                    FoldBendLinePositionTypes::Center,
                    true,
                )
                .unwrap();
            match expected {
                Some(message) => {
                    let err = features.add(input).unwrap_err();
                    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
                    assert_eq!(err.message(), message);
                }
                None => assert!(features.add(input).is_ok()),
            }
        }
        assert_eq!(features.count(), 1);
        // An override radius below the 0.001 cm floor fails step 6.
        let mut input = one_line_input(&features);
        input
            .bend_radius_override_mut()
            .set_override(Some(real(0.0005)))
            .unwrap();
        assert_eq!(
            features.add(input).unwrap_err().message(),
            failure::FOLD_RADIUS_TOO_SMALL
        );
    }

    #[test]
    fn feature_edits_need_the_roll_back_and_pass_the_validation() {
        // §1.10: at the timeline end setting the bend angle fails with code 3 and the
        // line keeps its angle; rolled back, an invalid angle is refused and a valid one
        // stored.
        let mut features = plate_folds();
        let feature = features.add(one_line_input(&features)).unwrap();
        let def = feature.bend_lines().item(0).unwrap();
        let err = def.set_bend_angle_value(real(1.0)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), CANNOT_BE_EDITED_MSG);
        assert!(feature.set_is_use_corner_relief(false).is_err());
        assert!(feature.is_use_corner_relief());
        assert!(feature.timeline_object().roll_to(true));
        let err = def.set_bend_angle_value(real(0.0)).unwrap_err();
        assert_eq!(err.message(), failure::FOLD_ANGLE_OUT_OF_RANGE);
        // The angle keeps the value its parameter text holds: seven decimals in radians.
        let seven_decimals = (-std::f64::consts::FRAC_PI_2 * 1e7).round() / 1e7;
        assert_eq!(held(def.bend_angle()), Some(real(seven_decimals)));
        assert!(def.set_bend_angle_value(real(1.0)).unwrap());
        // The edit is visible through every handle of the feature.
        let again = features.item(0).unwrap();
        assert_eq!(
            held(again.bend_lines().item(0).unwrap().bend_angle()),
            Some(real(1.0))
        );
        assert!(
            again
                .bend_lines()
                .item(0)
                .unwrap()
                .bend_angle_value()
                .is_none()
        );
        // A feature-side line addition is an edit too.
        let added = feature
            .bend_lines()
            .add(
                Some(line(9)),
                Some(real(0.5)),
                FoldBendLinePositionTypes::End,
                false,
            )
            .unwrap();
        assert!(!added.is_temporary());
        assert_eq!(features.item(0).unwrap().bend_lines().count(), 2);
        assert!(added.delete_me().unwrap());
        assert_eq!(feature.bend_lines().count(), 1);
    }

    #[test]
    fn a_line_handle_only_touches_its_own_collection() {
        // The first line of input A cannot delete the first line of input B.
        let features = plate_folds();
        let a = one_line_input(&features);
        let b = one_line_input(&features);
        let line_a = a.bend_lines().item(0).unwrap();
        assert!(line_a.delete_me().unwrap());
        assert_eq!(a.bend_lines().count(), 0);
        assert_eq!(b.bend_lines().count(), 1);
        // The removed handle finds nothing any more.
        assert!(line_a.delete_me().is_err());
        assert_eq!(line_a.bend_line().unwrap_err(), SheetMetalError::Deleted);
        assert_eq!(
            cw_features::get_last_error().code(),
            FeatureErrorCode::UnderlyingObjectDeletedError
        );
        // A feature-side handle refuses to delete a line removed from the feature.
        let mut features = plate_folds();
        let input = one_line_input(&features);
        input
            .bend_lines()
            .add(
                Some(line(8)),
                Some(real(0.5)),
                FoldBendLinePositionTypes::Start,
                true,
            )
            .unwrap();
        let feature = features.add(input).unwrap();
        feature.timeline_object().roll_to(true);
        let first = feature.bend_lines().item(0).unwrap();
        let stale = first.clone();
        assert!(first.delete_me().unwrap());
        assert_eq!(
            stale.delete_me().unwrap_err().message(),
            BEND_LINE_NOT_FOUND_MSG
        );
    }
}
