//! §14 Cosmetic bend: the [`CosmeticBendFeatures`] collection, the
//! [`CosmeticBendFeatureInput`] the factory produces and the created
//! [`CosmeticBendFeature`].
//!
//! A cosmetic bend decorates a sheet-metal body with a bend line drawn on a
//! sketch line of the flat pattern, without deforming the geometry: the bend
//! is either a press-brake bend (a defined angle, `setToPressBrake`) or a
//! crease (no angle, `setToCrease`). The input carries the reference sketch
//! line, the bend type, the angle value input, the direction flag, the notes
//! string and a bend-radius override that is always constructed and never
//! null (input ctor verified: referenceLine null, bendType = Crease (2),
//! angle null, isDirectionUp true, notes empty, override constructed —
//! `XLayerCosmeticBendFeatureInput.cpp` `1806f8...` ctor `0x40`/`0x50`/`0x78`
//! member layout).
//!
//! Set-time checks (verified literals, input side `XLayerCosmeticBendFeatureInput.cpp`):
//! the referenceLine setter rejects null (`"Invalid referenceLine argument"`,
//! code 3, `0x3f`); the angle setter rejects null (`"Invalid angle argument"`,
//! code 3, `0x60`) but the getter has no validation; `setToPressBrake`
//! rejects a null angle with the lowercase `"invalid argument angle"` (code 3,
//! `0x6f` — a different literal family from the input angle setter) and both
//! `setTo*` methods clear the bend-radius override through the always-present
//! override member (the `"InternalValidationError : bendRadiusOverride_"` and
//! `"...->clearOverride_raw()"` code-2 guards at `0x74`–`0x75`/`0x85`–`0x86`
//! are unrepresentable — the override is never null and the clear always
//! succeeds). The notes setter coerces a null string to empty (the typed
//! signature is non-null, so the coercion is unrepresentable).
//!
//! The feature side (`XLayerCosmeticBendFeature.cpp`) is history-gated: every
//! getter first throws `"This is currently supported just with history based
//! model"` (code 3) when the feature has no design-capture data, and every
//! setter/redefine first throws the roll-back family
//! `"Must roll timeline to immediately before this feature to edit …"`
//! (code 3) with a per-method suffix. The referenceLine setter checks the null
//! argument **before** the edit gate (`"InternalValidationError : value"`,
//! code 2, `0x6f`, then the gate at `0x71`). All setters rebuild the input
//! from the feature's stored data through the shared helper (`0x18e`/`0x191`/
//! `0x194` code-2 guards) and apply through the raw input member, whose
//! false-returns (`"InternalValidationError : input->…_raw(…)"`, code 2) are
//! unrepresentable in the typed model. Each successful setter dispatches its
//! command string (kept as constants below); the redefines dispatch
//! `"Redefine Cosmetic Bend as …"`.
//!
//! The feature-side `bendRadiusOverride(value)` setter exists in the installed
//! binary (`1806f59a0` vtable slot 3) although the header dump lists only the
//! getter: a null value is silently accepted (no-op that still dispatches
//! `"Update Cosmetic Bend override"`), a wrong-typed value throws
//! `"Only bendRadiusOverride is supported for cosmetic bend features"` (code
//! 3, `1806f8b30` `0xb3`), and the accepted value is copied into the input's
//! override gated by the source's overridden flag (the copy helper reads the
//! raw radius member, `1806e1700`). The typed model carries the override
//! value, so the type/cast guards (`"InternalValidationError : src"`, code 2)
//! are unrepresentable.
//!
//! The collection (`XLayerCosmeticBendFeatures.cpp`): `createInput` rejects a
//! null reference line (`"invalid argument referenceLine"`, code 3, `0x55`)
//! and a bend type outside {1, 2} (`"invalid argument bendType"`, code 3,
//! `0x59` — unrepresentable, the enum has no other values); on the PressBrake
//! path a null angle defaults to `createByReal(1.5707963267948966)` (π/2 =
//! 90°), and the Crease path ignores the angle argument entirely (verified:
//! the Crease branch calls `setToCrease_raw()` without touching it). `item`
//! throws `"index out of range"` (code 3, `XLayerFeaturesBase.h` `0x56`) for
//! an out-of-range index; `itemByName` rejects a null name
//! (`"invalid argument name"`, code 3, `0x3e`) and returns null when absent.
//! `add` dispatches the input's execute request (`"invalid argument input"`,
//! code 3, `0x8d`, and `"input must be created using createInput_raw()"`,
//! code 3, `0x90`, are the null guards); the execute path checks
//! `"referenceLine must be set before executing request"` (code 3, `0x13c`),
//! refuses direct modeling (`"Sheet metal operations unsupported in direct
//! modeling mode"`, code 3, `0x144` — unmodeled standalone), requires the
//! reference line to be a sketch line in a flat-pattern sketch (code 3,
//! `0x157` — geometric, unmodeled) and reports compute failures as
//! `"Failed to create Cosmetic Bend: "` plus the status (code 3, `0x16c` — no
//! compute standalone). The created feature copies the input (§1.6 override
//! transfer) and carries the base name **"CosmeticBend"** — the `make`
//! factory resolves the string-table key `"FeatureSheetMetalCosmeticBend"`
//! with the built-in fallback `"CosmeticBend"` (`"Cosmetic"` + `"Bend"`
//! immediates) and writes it to the feature name member; first instance
//! plain, nth `"CosmeticBend{n}"` per the per-metatype counter composition.
//!
//! The compute-time failure identifiers (§14.4) are registered in
//! [`crate::error`]: `COSMETIC_BEND_LINE_OUTSIDE_PATTERN`,
//! `COSMETIC_BEND_INVALID_ANGLE`, `COSMETIC_BEND_INVALID_RADIUS`,
//! `COSMETIC_BEND_INVALID_TYPE`, `COSMETIC_BEND_NO_LINE_SELECTION`.

use cw_features::ValueInput;

use crate::enums::CosmeticBendTypes;
use crate::error::SheetMetalError;
use crate::overrides::BendRadiusOverride;

// ---------------------------------------------------------------------------
// Verified literals — input side (XLayerCosmeticBendFeatureInput.cpp)
// ---------------------------------------------------------------------------

/// `0x3f`: the null-referenceLine literal of the input setter.
const INVALID_REFERENCE_LINE_ARG_MSG: &str = "Invalid referenceLine argument";
/// `0x60`: the null-angle literal of the input angle setter.
const INVALID_ANGLE_ARG_MSG: &str = "Invalid angle argument";
/// `0x6f`: the null-angle literal of `setToPressBrake` — lowercase, a
/// different family from the angle setter's.
const INVALID_ANGLE_LOWER_MSG: &str = "invalid argument angle";
/// `0x74`/`0x75`/`0x85`/`0x86`/`0x94`: the override-member guard condition.
#[allow(dead_code)]
const OVERRIDE_MEMBER_COND: &str = "bendRadiusOverride_";
/// `0x86`: the override-clear guard condition.
#[allow(dead_code)]
const CLEAR_OVERRIDE_COND: &str = "bendRadiusOverride_->clearOverride_raw()";

// ---------------------------------------------------------------------------
// Verified literals — feature side (XLayerCosmeticBendFeature.cpp)
// ---------------------------------------------------------------------------

/// Code 3, the history gate of every getter (`0x5d`/`0x87`/`0xa9`/`0x104`/
/// `0x119`/`0x13e`).
const HISTORY_BASED_MSG: &str = "This is currently supported just with history based model";
/// `0x6f`: the null-value guard of the referenceLine setter (code 2).
const INTERNAL_VALUE_COND: &str = "value";
/// `0x74`/`0xd8`/`0xc3`/`0x12d`/`0x153`/`0xf0`: the rebuild-input guard
/// (code 2).
#[allow(dead_code)]
const INTERNAL_INPUT_COND: &str = "input";
/// `0x60`/`0x8a`/`0x11c`/`0x141`: the create-data guard of the getters
/// (code 2).
#[allow(dead_code)]
const INTERNAL_DATA_COND: &str = "data";
/// `0x62`: the line-cast guard of the referenceLine getter (code 2).
#[allow(dead_code)]
const INTERNAL_LINE_COND: &str = "line";
/// `0x109`: the override guard of the bendRadiusOverride getter (code 2).
#[allow(dead_code)]
const INTERNAL_OVERRIDE_COND: &str = "override";
/// `0x75`: the referenceLine raw-apply guard (code 2).
#[allow(dead_code)]
const INPUT_REFERENCE_LINE_RAW_COND: &str = "input->referenceLine_raw(value)";
/// `0x12e`: the direction raw-apply guard (code 2).
#[allow(dead_code)]
const INPUT_DIRECTION_RAW_COND: &str = "input->isDirectionUp_raw(value)";
/// `0x154`: the notes raw-apply guard (code 2).
#[allow(dead_code)]
const INPUT_NOTES_RAW_COND: &str = "input->notes_raw(value ? value : \"\")";
/// `0xd9`: the crease-redefine raw-apply guard (code 2).
#[allow(dead_code)]
const INPUT_SET_TO_CREASE_RAW_COND: &str = "input->setToCrease_raw()";
/// `0xc5`: the press-brake-redefine raw-apply guard (code 2).
#[allow(dead_code)]
const INPUT_SET_TO_PRESS_BRAKE_RAW_COND: &str = "input->setToPressBrake_raw(angle)";
/// `0x71`: the roll-back gate of the referenceLine setter.
const ROLL_BACK_REFERENCE_LINE_MSG: &str =
    "Must roll timeline to immediately before this feature to edit referenceLine";
/// `0x12a`: the roll-back gate of the isDirectionUp setter.
const ROLL_BACK_DIRECTION_MSG: &str =
    "Must roll timeline to immediately before this feature to edit isDirectionUp";
/// `0x150`: the roll-back gate of the notes setter.
const ROLL_BACK_NOTES_MSG: &str =
    "Must roll timeline to immediately before this feature to edit notes";
/// `0xed`: the roll-back gate of the override setter.
const ROLL_BACK_OVERRIDE_MSG: &str =
    "Must roll timeline to immediately before this feature to edit this override";
/// `0xbd`: the roll-back gate of `redefineAsPressBrake`.
const ROLL_BACK_REDEFINE_PRESS_BRAKE_MSG: &str =
    "Must roll timeline to immediately before this feature to redefine as press brake";
/// `0xd5`: the roll-back gate of `redefineAsCrease`.
const ROLL_BACK_REDEFINE_CREASE_MSG: &str =
    "Must roll timeline to immediately before this feature to redefine as crease";
/// `0xb3` (helper `1806f8b30`): the wrong-type guard of the override setter.
#[allow(dead_code)]
const ONLY_BEND_RADIUS_OVERRIDE_MSG: &str =
    "Only bendRadiusOverride is supported for cosmetic bend features";
/// `0xb6` (helper): the cast guard of the override setter (code 2).
#[allow(dead_code)]
const INTERNAL_SRC_COND: &str = "src";

/// Command strings the setters dispatch after a successful apply (the
/// standalone model has no command dispatcher; the literals are kept for
/// parity with the product's dispatch sites).
#[allow(dead_code)]
mod commands {
    /// `"Update Cosmetic Bend reference line"`.
    pub const UPDATE_REFERENCE_LINE: &str = "Update Cosmetic Bend reference line";
    /// `"Update Cosmetic Bend direction"`.
    pub const UPDATE_DIRECTION: &str = "Update Cosmetic Bend direction";
    /// `"Update Cosmetic Bend notes"`.
    pub const UPDATE_NOTES: &str = "Update Cosmetic Bend notes";
    /// `"Update Cosmetic Bend override"`.
    pub const UPDATE_OVERRIDE: &str = "Update Cosmetic Bend override";
    /// `"Redefine Cosmetic Bend as press brake"`.
    pub const REDISPATCH_REDEFINE_PRESS_BRAKE: &str = "Redefine Cosmetic Bend as press brake";
    /// `"Redefine Cosmetic Bend as crease"`.
    pub const REDISPATCH_REDEFINE_CREASE: &str = "Redefine Cosmetic Bend as crease";
}

// ---------------------------------------------------------------------------
// Verified literals — collection side (XLayerCosmeticBendFeatures.cpp)
// ---------------------------------------------------------------------------

/// `0x55`: the null-referenceLine literal of `createInput`.
const INVALID_ARGUMENT_REFERENCE_LINE_MSG: &str = "invalid argument referenceLine";
/// `0x59`: the bad-bendType literal of `createInput`. Unrepresentable — the
/// [`CosmeticBendTypes`] enum has no value outside {1, 2}.
#[allow(dead_code)]
const INVALID_ARGUMENT_BEND_TYPE_MSG: &str = "invalid argument bendType";
/// `0x5c`: the component guard of `createInput` (code 2 — the standalone
/// collection has no parent component to resolve).
#[allow(dead_code)]
const INTERNAL_COMPONENT_COND: &str = "component";
/// `0x5f`: the input-construction guard of `createInput` (code 2).
#[allow(dead_code)]
const INTERNAL_INPUT_CREATE_COND: &str = "input";
/// `0x61`: the referenceLine raw-apply guard of `createInput` (code 2).
#[allow(dead_code)]
const CREATE_INPUT_REFERENCE_LINE_RAW_COND: &str = "input->referenceLine_raw(referenceLine)";
/// `0x76`: the press-brake raw-apply guard of `createInput` (code 2).
#[allow(dead_code)]
const CREATE_INPUT_PRESS_BRAKE_RAW_COND: &str = "input->setToPressBrake_raw(effectiveAngle.get())";
/// `0x7d`: the crease raw-apply guard of `createInput` (code 2).
#[allow(dead_code)]
const CREATE_INPUT_CREASE_RAW_COND: &str = "input->setToCrease_raw()";
/// `0x8d`: the null-input literal of `add`.
#[allow(dead_code)]
const INVALID_ARGUMENT_INPUT_MSG: &str = "invalid argument input";
/// `0x90`: the wrong-origin literal of `add`. Unrepresentable — the typed API
/// passes the input by value, so it can only come from `create_input`.
#[allow(dead_code)]
const INPUT_MUST_BE_CREATED_MSG: &str = "input must be created using createInput_raw()";
/// `0x3e`: the null-name literal of `itemByName`. Unrepresentable — the typed
/// signature carries `&str`.
#[allow(dead_code)]
const INVALID_ARGUMENT_NAME_MSG: &str = "invalid argument name";
/// `XLayerFeaturesBase.h` `0x56`: the out-of-range literal of `item`.
const INDEX_OUT_OF_RANGE_MSG: &str = "index out of range";
/// `0x24`: the feature-resolution guard of `item` (code 2 — unrepresentable,
/// the collection only holds cosmetic-bend features).
#[allow(dead_code)]
const INTERNAL_FEATURE_COND: &str = "cosmeticBendFeature";
/// `0x13c`: the unset-referenceLine literal of the execute request.
const REFERENCE_LINE_NOT_SET_MSG: &str = "referenceLine must be set before executing request";
/// `0x144`: the direct-modeling refusal of the execute request (unmodeled
/// standalone — the standalone model is always history-based).
#[allow(dead_code)]
const DIRECT_MODELING_MSG: &str = "Sheet metal operations unsupported in direct modeling mode";
/// `0x157`: the sketch-line-in-flat-pattern requirement of the execute
/// request (geometric, unmodeled — the typed model carries an id).
#[allow(dead_code)]
const REFERENCE_LINE_NOT_SKETCH_MSG: &str =
    "referenceLine must be a sketch line in a sketch created in a sheet metal flat pattern";
/// `0x16c`: the compute-failure prefix of the execute request (no compute
/// standalone).
#[allow(dead_code)]
const CREATE_FAILED_PREFIX: &str = "Failed to create Cosmetic Bend: ";
/// The default press-brake angle: `ValueInput::createByReal(π/2)` = 90°
/// (`1.5707963267948966`), used when `createInput`'s angle argument is null on
/// the PressBrake path (`0x68` site).
const DEFAULT_PRESS_BRAKE_ANGLE: f64 = std::f64::consts::FRAC_PI_2;
/// The base name the `make` factory writes: the string-table key
/// `"FeatureSheetMetalCosmeticBend"` resolves with the built-in fallback
/// `"CosmeticBend"` (the `"Cosmetic"` + `"Bend"` immediates).
const BASE_NAME: &str = "CosmeticBend";

/// [`CosmeticBendId`]: the feature identity of a created cosmetic bend.
///
/// The crate models sheet-metal features standalone, so it uses its own id
/// type: `cw_features::FeatureId` is not constructible outside its own crate.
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

/// §14: the reference line of a cosmetic bend — a sketch line of the flat
/// pattern (`core::Ptr<SketchLine>` in the API). The crate has no sketch
/// dependency (§1), so it uses its own id type, as [`crate::fold::FoldSketchLineId`]
/// does.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct CosmeticBendSketchLineId(u32);

impl CosmeticBendSketchLineId {
    /// Wraps a raw sketch-line index.
    #[must_use]
    pub const fn new(index: u32) -> Self {
        Self(index)
    }

    /// The raw sketch-line index.
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }
}

// ---------------------------------------------------------------------------
// §14.2 CosmeticBendFeatureInput
// ---------------------------------------------------------------------------

/// [`CosmeticBendFeatureInput`]: the input the collection factory produces.
///
/// Constructor defaults (verified member layout): bend type Crease (2), angle
/// null, direction up true, notes empty, bend-radius override constructed and
/// never null (input context, `isTemporary` true).
#[derive(Clone, Debug)]
pub struct CosmeticBendFeatureInput {
    reference_line: Option<CosmeticBendSketchLineId>,
    bend_type: CosmeticBendTypes,
    angle: Option<ValueInput>,
    is_direction_up: bool,
    notes: String,
    bend_radius_override: BendRadiusOverride,
}

impl CosmeticBendFeatureInput {
    /// A fresh input with the verified constructor defaults. The reference
    /// line is null until `create_input` (or the setter) supplies one.
    #[must_use]
    pub fn new() -> Self {
        Self {
            reference_line: None,
            bend_type: CosmeticBendTypes::Crease,
            angle: None,
            is_direction_up: true,
            notes: String::new(),
            bend_radius_override: BendRadiusOverride::input(),
        }
    }

    /// `referenceLine()` (§14.2): get — the stored reference line, null when
    /// unset (the raw getter has no validation).
    #[must_use]
    pub const fn reference_line(&self) -> Option<CosmeticBendSketchLineId> {
        self.reference_line
    }

    /// `referenceLine(value)` (§14.2): set — a null line throws
    /// `"Invalid referenceLine argument"` (code 3, `0x3f`); a stored line is
    /// kept (the raw code also adds a reference).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null literal.
    pub fn set_reference_line(
        &mut self,
        line: Option<CosmeticBendSketchLineId>,
    ) -> Result<bool, SheetMetalError> {
        let Some(line) = line else {
            return Err(SheetMetalError::BadApi(INVALID_REFERENCE_LINE_ARG_MSG));
        };
        self.reference_line = Some(line);
        Ok(true)
    }

    /// `bendType()` (§14.2): get — the raw getter returns the stored enum
    /// value (the create-time default is Crease).
    #[must_use]
    pub const fn bend_type(&self) -> CosmeticBendTypes {
        self.bend_type
    }

    /// `angle()` (§14.2): get — the stored angle value input, null when never
    /// set (the raw getter has no validation; the angle exists regardless of
    /// the bend type but only affects the geometry on PressBrake).
    #[must_use]
    pub const fn angle(&self) -> Option<&ValueInput> {
        self.angle.as_ref()
    }

    /// `angle(value)` (§14.2): set — a null value throws
    /// `"Invalid angle argument"` (code 3, `0x60`); a stored value is kept
    /// (the raw code also adds a reference). The setter does not change the
    /// bend type — `setToPressBrake` is the combined operation.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null literal.
    pub fn set_angle(&mut self, angle: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        let Some(angle) = angle else {
            return Err(SheetMetalError::BadApi(INVALID_ANGLE_ARG_MSG));
        };
        self.angle = Some(angle);
        Ok(true)
    }

    /// `setToPressBrake(angle)` (§14.2): sets the bend type to PressBrake and
    /// stores the angle; a null angle throws the lowercase
    /// `"invalid argument angle"` (code 3, `0x6f`). The method then clears the
    /// bend-radius override through the always-present override member (the
    /// `0x74`/`0x75` code-2 guards are unrepresentable).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the lowercase null literal.
    pub fn set_to_press_brake(
        &mut self,
        angle: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        let Some(angle) = angle else {
            return Err(SheetMetalError::BadApi(INVALID_ANGLE_LOWER_MSG));
        };
        self.bend_type = CosmeticBendTypes::PressBrake;
        self.angle = Some(angle);
        self.bend_radius_override.clear_override();
        Ok(true)
    }

    /// `setToCrease()` (§14.2): sets the bend type to Crease and clears any
    /// previously supplied override (the `0x85`/`0x86` code-2 override guards
    /// are unrepresentable — the override is never null and the clear always
    /// succeeds). The angle argument is not part of this method (the Crease
    /// path of `createInput` ignores it, verified).
    pub fn set_to_crease(&mut self) -> bool {
        self.bend_type = CosmeticBendTypes::Crease;
        self.bend_radius_override.clear_override();
        true
    }

    /// `isDirectionUp()` (§14.2): get — the stored direction flag (default
    /// true).
    #[must_use]
    pub const fn is_direction_up(&self) -> bool {
        self.is_direction_up
    }

    /// `isDirectionUp(value)` (§14.2): set — stores the flag (the raw code
    /// has no validation).
    pub const fn set_is_direction_up(&mut self, value: bool) -> bool {
        self.is_direction_up = value;
        true
    }

    /// `notes()` (§14.2): get — the stored notes string (default empty).
    #[must_use]
    pub fn notes(&self) -> &str {
        &self.notes
    }

    /// `notes(value)` (§14.2): set — the raw code coerces a null string to
    /// empty; the typed signature is non-null, so the coercion is
    /// unrepresentable and the value is stored as given.
    pub fn set_notes(&mut self, value: &str) -> bool {
        self.notes = value.to_owned();
        true
    }

    /// `bendRadiusOverride()` (§14.2): get — the override is always
    /// constructed (input context), never null; the raw getter's
    /// `"InternalValidationError : bendRadiusOverride_"` guard (`0x94`, code
    /// 2) is unrepresentable.
    #[must_use]
    pub const fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// The mutable override (the §1.6 input-context accessor).
    pub const fn bend_radius_override_mut(&mut self) -> &mut BendRadiusOverride {
        &mut self.bend_radius_override
    }
}

impl Default for CosmeticBendFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------------------
// §14.3 CosmeticBendFeature
// ---------------------------------------------------------------------------

/// [`CosmeticBendFeature`]: a created cosmetic bend. The feature stores the
/// input snapshot (reference line, bend type, angle, direction, notes) and the
/// §1.6-transferred bend-radius override (feature context).
#[derive(Clone, Debug)]
pub struct CosmeticBendFeature {
    id: CosmeticBendId,
    name: String,
    reference_line: CosmeticBendSketchLineId,
    bend_type: CosmeticBendTypes,
    angle: Option<ValueInput>,
    is_direction_up: bool,
    notes: String,
    bend_radius_override: BendRadiusOverride,
    history_based: bool,
    can_be_edited: bool,
}

impl CosmeticBendFeature {
    /// The feature identity.
    #[must_use]
    pub const fn id(&self) -> CosmeticBendId {
        self.id
    }

    /// The timeline name (base name "CosmeticBend" verified — the `make`
    /// factory resolves the string-table key "FeatureSheetMetalCosmeticBend"
    /// with the built-in fallback "CosmeticBend"; first plain, nth
    /// "CosmeticBend{n}" per the per-metatype counter).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `referenceLine()` (§14.3): get — the history gate first ("This is
    /// currently supported just with history based model", code 3, `0x5d`);
    /// the create-data guard (`0x60`) and the line-cast guard (`0x62`, both
    /// code 2) are unrepresentable — the feature always carries its data and
    /// the typed model only holds valid line ids.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the history literal when the feature
    /// is not history-based.
    pub fn reference_line(&self) -> Result<CosmeticBendSketchLineId, SheetMetalError> {
        if !self.history_based {
            return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
        }
        Ok(self.reference_line)
    }

    /// `referenceLine(value)` (§14.3): set — the null-value guard comes first
    /// (`"InternalValidationError : value"`, code 2, `0x6f`), then the edit
    /// gate (`"Must roll timeline to immediately before this feature to edit
    /// referenceLine"`, code 3, `0x71`), then the rebuild and the raw apply
    /// (whose false-return guard, `0x75`, is unrepresentable). A successful
    /// apply dispatches "Update Cosmetic Bend reference line".
    ///
    /// # Errors
    /// [`SheetMetalError::InternalValidation`] with the value condition when
    /// the value is null, else [`SheetMetalError::BadApi`] with the roll-back
    /// literal when the feature is not editable.
    pub fn set_reference_line(
        &mut self,
        line: Option<CosmeticBendSketchLineId>,
    ) -> Result<bool, SheetMetalError> {
        let Some(line) = line else {
            return Err(SheetMetalError::InternalValidation(INTERNAL_VALUE_COND));
        };
        if !self.can_be_edited {
            return Err(SheetMetalError::BadApi(ROLL_BACK_REFERENCE_LINE_MSG));
        }
        self.reference_line = line;
        Ok(true)
    }

    /// `bendType()` (§14.3): get — the history gate first (code 3, `0x87`);
    /// the create-data guard (`0x8a`, code 2) is unrepresentable. The raw
    /// mapping: stored bend type 1 (PressBrake) maps to PressBrake, anything
    /// else maps to Crease — the model stores the typed enum, so the mapping
    /// is the identity.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the history literal when the feature
    /// is not history-based.
    pub fn bend_type(&self) -> Result<CosmeticBendTypes, SheetMetalError> {
        if !self.history_based {
            return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
        }
        Ok(self.bend_type)
    }

    /// `angle()` (§14.3): get — the history gate first (code 3, `0xa9`); the
    /// raw getter returns the feature's bend-angle parameter as a
    /// `ModelParameter` (the crate returns the stored value; the parameter
    /// registry wraps it, §5.2 note). The parameter exists only on
    /// PressBrake features (the rebuild helper requires the angle input on
    /// that path, `0x1ae`); a Crease feature stores no angle and reads null.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the history literal when the feature
    /// is not history-based.
    pub fn angle(&self) -> Result<Option<&ValueInput>, SheetMetalError> {
        if !self.history_based {
            return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
        }
        Ok(self.angle.as_ref())
    }

    /// `bendRadiusOverride()` (§14.3): get — the history gate first (code 3,
    /// `0x104`); the override-never-null guard (`"InternalValidationError :
    /// override"`, code 2, `0x109`) is unrepresentable — the feature always
    /// carries its override.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the history literal when the feature
    /// is not history-based.
    pub fn bend_radius_override(&self) -> Result<&BendRadiusOverride, SheetMetalError> {
        if !self.history_based {
            return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
        }
        Ok(&self.bend_radius_override)
    }

    /// `bendRadiusOverride(value)` (§14.3, vtable slot 3 in the installed
    /// binary — the header dump lists only the getter): set — the edit gate
    /// first (`"Must roll timeline to immediately before this feature to edit
    /// this override"`, code 3, `0xed`), then the rebuild (`0xf0` code-2
    /// guard), then the copy helper: a null value is silently accepted (the
    /// no-op still dispatches "Update Cosmetic Bend override"); a wrong-typed
    /// value throws `"Only bendRadiusOverride is supported for cosmetic bend
    /// features"` (code 3, `0xb3`) and the failed cast throws
    /// `"InternalValidationError : src"` (code 2, `0xb6`) — both unrepresentable
    /// in the typed model. The accepted override is copied into the feature's
    /// override gated by the source's overridden flag (the copy helper reads
    /// the raw radius member): an active source activates the feature override
    /// with the same radius, an inactive source clears it. A successful apply
    /// dispatches the command.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the roll-back literal when the feature
    /// is not editable.
    pub fn set_bend_radius_override(
        &mut self,
        value: Option<&BendRadiusOverride>,
    ) -> Result<bool, SheetMetalError> {
        if !self.can_be_edited {
            return Err(SheetMetalError::BadApi(ROLL_BACK_OVERRIDE_MSG));
        }
        if let Some(source) = value {
            if source.is_overridden() {
                // Crate invariant: an active override always stores a radius.
                if let Some(radius) = source.stored_radius() {
                    self.bend_radius_override.set_override(Some(radius.clone()));
                }
            } else {
                self.bend_radius_override.clear_override();
            }
        }
        Ok(true)
    }

    /// `isDirectionUp()` (§14.3): get — the history gate first (code 3,
    /// `0x119`); the create-data guard (`0x11c`, code 2) is unrepresentable.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the history literal when the feature
    /// is not history-based.
    pub fn is_direction_up(&self) -> Result<bool, SheetMetalError> {
        if !self.history_based {
            return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
        }
        Ok(self.is_direction_up)
    }

    /// `isDirectionUp(value)` (§14.3): set — the edit gate first (`"Must roll
    /// timeline to immediately before this feature to edit isDirectionUp"`,
    /// code 3, `0x12a`), then the rebuild (`0x12d` code-2 guard), then the raw
    /// apply (whose false-return guard, `0x12e`, is unrepresentable). A
    /// successful apply dispatches "Update Cosmetic Bend direction".
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the roll-back literal when the feature
    /// is not editable.
    pub fn set_is_direction_up(&mut self, value: bool) -> Result<bool, SheetMetalError> {
        if !self.can_be_edited {
            return Err(SheetMetalError::BadApi(ROLL_BACK_DIRECTION_MSG));
        }
        self.is_direction_up = value;
        Ok(true)
    }

    /// `notes()` (§14.3): get — the history gate first (code 3, `0x13e`); the
    /// create-data guard (`0x141`, code 2) is unrepresentable.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the history literal when the feature
    /// is not history-based.
    pub fn notes(&self) -> Result<&str, SheetMetalError> {
        if !self.history_based {
            return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
        }
        Ok(&self.notes)
    }

    /// `notes(value)` (§14.3): set — the edit gate first (`"Must roll timeline
    /// to immediately before this feature to edit notes"`, code 3, `0x150`),
    /// then the rebuild (`0x153` code-2 guard), then the raw apply: the raw
    /// code coerces a null string to empty before calling
    /// `notes_raw(value ? value : "")` (whose false-return guard, `0x154`, is
    /// unrepresentable — the typed signature is non-null). A successful apply
    /// dispatches "Update Cosmetic Bend notes".
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the roll-back literal when the feature
    /// is not editable.
    pub fn set_notes(&mut self, value: &str) -> Result<bool, SheetMetalError> {
        if !self.can_be_edited {
            return Err(SheetMetalError::BadApi(ROLL_BACK_NOTES_MSG));
        }
        self.notes = value.to_owned();
        Ok(true)
    }

    /// `redefineAsPressBrake(angle)` (§14.3): redefines the feature as a
    /// press-brake bend — the edit gate first (`"Must roll timeline to
    /// immediately before this feature to redefine as press brake"`, code 3,
    /// `0xbd`), then the null-angle check with the lowercase
    /// `"invalid argument angle"` (code 3, `0xc0`), then the rebuild (`0xc3`
    /// code-2 guard) and the raw apply (whose false-return guard, `0xc5`, is
    /// unrepresentable). The applied branch sets the bend type to PressBrake,
    /// stores the angle and clears the override (`setToPressBrake` semantics).
    /// A successful redefine dispatches "Redefine Cosmetic Bend as press
    /// brake".
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the roll-back literal when the feature
    /// is not editable, else with the lowercase null literal.
    pub fn redefine_as_press_brake(
        &mut self,
        angle: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        if !self.can_be_edited {
            return Err(SheetMetalError::BadApi(ROLL_BACK_REDEFINE_PRESS_BRAKE_MSG));
        }
        let Some(angle) = angle else {
            return Err(SheetMetalError::BadApi(INVALID_ANGLE_LOWER_MSG));
        };
        self.bend_type = CosmeticBendTypes::PressBrake;
        self.angle = Some(angle);
        self.bend_radius_override.clear_override();
        Ok(true)
    }

    /// `redefineAsCrease()` (§14.3): redefines the feature as a crease — the
    /// edit gate first (`"Must roll timeline to immediately before this
    /// feature to redefine as crease"`, code 3, `0xd5`), then the rebuild
    /// (`0xd8` code-2 guard) and the raw apply (whose false-return guard,
    /// `0xd9`, is unrepresentable). The applied branch sets the bend type to
    /// Crease and clears the override (`setToCrease` semantics). A successful
    /// redefine dispatches "Redefine Cosmetic Bend as crease".
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the roll-back literal when the feature
    /// is not editable.
    pub fn redefine_as_crease(&mut self) -> Result<bool, SheetMetalError> {
        if !self.can_be_edited {
            return Err(SheetMetalError::BadApi(ROLL_BACK_REDEFINE_CREASE_MSG));
        }
        self.bend_type = CosmeticBendTypes::Crease;
        self.bend_radius_override.clear_override();
        Ok(true)
    }

    /// The history-based gate state (Fusion derives it from the feature's
    /// timeline membership; the standalone model stores it).
    #[must_use]
    pub const fn is_history_based(&self) -> bool {
        self.history_based
    }

    /// Sets the history-based gate state (modeling hook for the §14.3 gate
    /// order).
    pub const fn set_history_based(&mut self, history_based: bool) {
        self.history_based = history_based;
    }

    /// The edit gate state (Fusion's internal `canBeEdited`; the standalone
    /// model stores it).
    #[must_use]
    pub const fn can_be_edited(&self) -> bool {
        self.can_be_edited
    }

    /// Sets the edit gate state (modeling hook for the §14.3 gate order).
    pub const fn set_can_be_edited(&mut self, can_be_edited: bool) {
        self.can_be_edited = can_be_edited;
    }
}

// ---------------------------------------------------------------------------
// §14.1 CosmeticBendFeatures
// ---------------------------------------------------------------------------

/// [`CosmeticBendFeatures`]: the cosmetic-bend collection of a component
/// (§14.1).
#[derive(Clone, Debug, Default)]
pub struct CosmeticBendFeatures {
    features: Vec<CosmeticBendFeature>,
    count: u32,
}

impl CosmeticBendFeatures {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§14.1).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.features.len()
    }

    /// `item(index)` (§14.1): the feature at `index`. An out-of-range index
    /// throws `"index out of range"` (code 3, `XLayerFeaturesBase.h` `0x56`) —
    /// the parametric base implementation checks the bound before the
    /// feature resolution (whose `"InternalValidationError :
    /// cosmeticBendFeature"` guard, `0x24` code 2, is unrepresentable).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the range literal.
    pub fn item(&self, index: usize) -> Result<&CosmeticBendFeature, SheetMetalError> {
        self.features
            .get(index)
            .ok_or(SheetMetalError::BadApi(INDEX_OUT_OF_RANGE_MSG))
    }

    /// `itemByName(name)` (§14.1): exact-name match, null when absent. The raw
    /// code rejects a null name (`"invalid argument name"`, code 3, `0x3e`);
    /// the typed signature carries `&str`, so that path is unrepresentable.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&CosmeticBendFeature> {
        self.features.iter().find(|feature| feature.name == name)
    }

    /// `createInput(referenceLine, bendType, angle)` (§14.1): produces the
    /// input. The verified order: the null-referenceLine check (`"invalid
    /// argument referenceLine"`, code 3, `0x55`), the bend-type domain check
    /// (∉ {1, 2} → `"invalid argument bendType"`, code 3, `0x59` —
    /// unrepresentable), the component/input construction guards (code 2,
    /// `0x5c`/`0x5f` — unrepresentable standalone), the referenceLine apply
    /// (`0x61` code-2 guard), then the bend-type branch: PressBrake defaults a
    /// null angle to `createByReal(π/2)` (90°) and applies
    /// `setToPressBrake`; Crease applies `setToCrease` and ignores the angle
    /// argument entirely (verified — the Crease branch never touches it).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-referenceLine literal.
    pub fn create_input(
        &self,
        reference_line: Option<CosmeticBendSketchLineId>,
        bend_type: CosmeticBendTypes,
        angle: Option<ValueInput>,
    ) -> Result<CosmeticBendFeatureInput, SheetMetalError> {
        let Some(reference_line) = reference_line else {
            return Err(SheetMetalError::BadApi(INVALID_ARGUMENT_REFERENCE_LINE_MSG));
        };
        let mut input = CosmeticBendFeatureInput::new();
        // The typed setter only fails on null, and the null was rejected above;
        // the raw referenceLine apply guard (0x61, code 2) is unrepresentable.
        input.set_reference_line(Some(reference_line))?;
        match bend_type {
            CosmeticBendTypes::PressBrake => {
                let effective_angle = angle.unwrap_or(ValueInput::Real(DEFAULT_PRESS_BRAKE_ANGLE));
                input.set_to_press_brake(Some(effective_angle))?;
            }
            CosmeticBendTypes::Crease => {
                input.set_to_crease();
            }
        }
        Ok(input)
    }

    /// `add(input)` (§14.1): creates the cosmetic-bend feature from the input.
    ///
    /// The collection's own guards: the null-input check (`"invalid argument
    /// input"`, code 3, `0x8d`) is unrepresentable — the typed API passes the
    /// input by value — and the wrong-origin check (`"input must be created
    /// using createInput_raw()"`, code 3, `0x90`) likewise. The execute
    /// request then checks the unset reference line (`"referenceLine must be
    /// set before executing request"`, code 3, `0x13c` — unreachable through
    /// the factory, which rejects a null line, but verified and modeled),
    /// refuses direct modeling (code 3, `0x144` — unmodeled standalone),
    /// requires the reference line to be a sketch line in a flat-pattern
    /// sketch (code 3, `0x157` — geometric, unmodeled) and reports compute
    /// failures as `"Failed to create Cosmetic Bend: "` plus the status (code
    /// 3, `0x16c` — no compute standalone).
    ///
    /// The feature then copies the input (§1.6 override transfer: an active
    /// input override activates the feature-side override with the same
    /// stored values) and carries the base name "CosmeticBend" (first plain,
    /// nth "CosmeticBend{n}").
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the unset-referenceLine literal (the
    /// only reachable refusal; the geometric refusals are unmodeled).
    pub fn add(
        &mut self,
        input: CosmeticBendFeatureInput,
    ) -> Result<CosmeticBendFeature, SheetMetalError> {
        if input.reference_line.is_none() {
            return Err(SheetMetalError::BadApi(REFERENCE_LINE_NOT_SET_MSG));
        }
        // §1.6 override transfer: an active input override activates the
        // feature-side override with the same stored values.
        let mut bend_radius_override = BendRadiusOverride::feature();
        if input.bend_radius_override.is_overridden()
            && let Some(radius) = input.bend_radius_override.bend_radius_value()
        {
            bend_radius_override.set_override(Some(radius.clone()));
        }
        self.count += 1;
        // Base name "CosmeticBend" verified (the make-factory fallback for the
        // "FeatureSheetMetalCosmeticBend" key); first plain, nth
        // "CosmeticBend{n}" per the per-metatype counter composition.
        let name = if self.count <= 1 {
            BASE_NAME.to_owned()
        } else {
            format!("{}{}", BASE_NAME, self.count)
        };
        let feature = CosmeticBendFeature {
            id: CosmeticBendId::new(self.features.len() as u32),
            name,
            reference_line: input.reference_line.expect("reference line checked above"),
            bend_type: input.bend_type,
            angle: input.angle,
            is_direction_up: input.is_direction_up,
            notes: input.notes,
            bend_radius_override,
            history_based: true,
            can_be_edited: true,
        };
        self.features.push(feature.clone());
        Ok(feature)
    }
}

// ---------------------------------------------------------------------------
// Tests: settled behaviors (§14.1 factory/add, §14.2 input literals and
// order, §14.3 feature gates, redefine and override-copy semantics)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::FeatureErrorCode;

    fn real(value: f64) -> ValueInput {
        ValueInput::Real(value)
    }

    fn line() -> CosmeticBendSketchLineId {
        CosmeticBendSketchLineId::new(7)
    }

    fn press_brake_input() -> CosmeticBendFeatureInput {
        let mut input = CosmeticBendFeatureInput::new();
        assert!(input.set_reference_line(Some(line())).unwrap());
        assert!(input.set_to_press_brake(Some(real(1.0))).unwrap());
        input
    }

    #[test]
    fn input_defaults() {
        // Verified ctor layout: bendType Crease, angle null, direction up,
        // notes empty, override constructed and never null (inactive).
        let input = CosmeticBendFeatureInput::new();
        assert_eq!(input.bend_type(), CosmeticBendTypes::Crease);
        assert!(input.angle().is_none());
        assert!(input.is_direction_up());
        assert_eq!(input.notes(), "");
        assert!(input.reference_line().is_none());
        assert!(!input.bend_radius_override().is_overridden());
        assert!(input.bend_radius_override().is_temporary());
    }

    #[test]
    fn input_reference_line_null_rejected() {
        let mut input = CosmeticBendFeatureInput::new();
        let err = input.set_reference_line(None).expect_err("null line");
        assert_eq!(err.message(), "Invalid referenceLine argument");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(input.set_reference_line(Some(line())).unwrap());
        assert_eq!(input.reference_line(), Some(line()));
    }

    #[test]
    fn input_angle_null_rejected_but_settable() {
        let mut input = CosmeticBendFeatureInput::new();
        let err = input.set_angle(None).expect_err("null angle");
        assert_eq!(err.message(), "Invalid angle argument");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(input.set_angle(Some(real(0.5))).unwrap());
        assert_eq!(input.angle(), Some(&real(0.5)));
        // The angle setter does not change the bend type.
        assert_eq!(input.bend_type(), CosmeticBendTypes::Crease);
    }

    #[test]
    fn input_set_to_press_brake() {
        let mut input = CosmeticBendFeatureInput::new();
        let err = input.set_to_press_brake(None).expect_err("null angle");
        // The lowercase family, distinct from the angle setter's literal.
        assert_eq!(err.message(), "invalid argument angle");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(input.set_to_press_brake(Some(real(1.0))).unwrap());
        assert_eq!(input.bend_type(), CosmeticBendTypes::PressBrake);
        assert_eq!(input.angle(), Some(&real(1.0)));
    }

    #[test]
    fn set_to_press_brake_and_crease_clear_the_override() {
        let mut input = CosmeticBendFeatureInput::new();
        input
            .bend_radius_override_mut()
            .set_override(Some(real(0.3)));
        assert!(input.bend_radius_override().is_overridden());
        assert!(input.set_to_press_brake(Some(real(1.0))).unwrap());
        assert!(!input.bend_radius_override().is_overridden());

        let mut input = CosmeticBendFeatureInput::new();
        input
            .bend_radius_override_mut()
            .set_override(Some(real(0.3)));
        assert!(input.set_to_crease());
        assert_eq!(input.bend_type(), CosmeticBendTypes::Crease);
        assert!(!input.bend_radius_override().is_overridden());
    }

    #[test]
    fn input_direction_and_notes_round_trip() {
        let mut input = CosmeticBendFeatureInput::new();
        assert!(input.set_is_direction_up(false));
        assert!(!input.is_direction_up());
        assert!(input.set_is_direction_up(true));
        assert!(input.is_direction_up());
        assert!(input.set_notes("cosmetic crease"));
        assert_eq!(input.notes(), "cosmetic crease");
    }

    #[test]
    fn create_input_rejects_null_reference_line() {
        let features = CosmeticBendFeatures::new();
        let err = features
            .create_input(None, CosmeticBendTypes::Crease, None)
            .expect_err("null line");
        assert_eq!(err.message(), "invalid argument referenceLine");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn create_input_press_brake_defaults_angle_to_ninety_degrees() {
        let features = CosmeticBendFeatures::new();
        let input = features
            .create_input(Some(line()), CosmeticBendTypes::PressBrake, None)
            .expect("create");
        assert_eq!(input.bend_type(), CosmeticBendTypes::PressBrake);
        // π/2 = 90° (the createByReal default at the 0x68 site).
        assert_eq!(input.angle(), Some(&real(DEFAULT_PRESS_BRAKE_ANGLE)));
        assert_eq!(DEFAULT_PRESS_BRAKE_ANGLE, std::f64::consts::FRAC_PI_2);
    }

    #[test]
    fn create_input_press_brake_keeps_supplied_angle() {
        let features = CosmeticBendFeatures::new();
        let input = features
            .create_input(Some(line()), CosmeticBendTypes::PressBrake, Some(real(0.7)))
            .expect("create");
        assert_eq!(input.bend_type(), CosmeticBendTypes::PressBrake);
        assert_eq!(input.angle(), Some(&real(0.7)));
    }

    #[test]
    fn create_input_crease_ignores_the_angle_argument() {
        // Verified: the Crease branch calls setToCrease without touching the
        // angle argument.
        let features = CosmeticBendFeatures::new();
        let input = features
            .create_input(Some(line()), CosmeticBendTypes::Crease, Some(real(0.7)))
            .expect("create");
        assert_eq!(input.bend_type(), CosmeticBendTypes::Crease);
        assert!(input.angle().is_none());
    }

    #[test]
    fn add_copies_the_input_and_names_the_feature() {
        let mut features = CosmeticBendFeatures::new();
        let input = press_brake_input();
        let feature = features.add(input).expect("add");
        assert_eq!(feature.name(), "CosmeticBend");
        assert_eq!(feature.id(), CosmeticBendId::new(0));
        assert_eq!(feature.bend_type().unwrap(), CosmeticBendTypes::PressBrake);
        assert_eq!(feature.angle().unwrap(), Some(&real(1.0)));
        assert!(feature.is_direction_up().unwrap());
        assert_eq!(feature.notes().unwrap(), "");
        assert_eq!(feature.reference_line().unwrap(), line());

        let second = features
            .add(CosmeticBendFeatureInput::new())
            .expect_err("no reference line");
        assert_eq!(
            second.message(),
            "referenceLine must be set before executing request"
        );
        assert_eq!(second.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn add_composes_nth_names() {
        let mut features = CosmeticBendFeatures::new();
        features.add(press_brake_input()).expect("add 1");
        let mut second = press_brake_input();
        second.set_notes("second");
        features.add(second).expect("add 2");
        assert_eq!(features.count(), 2);
        assert_eq!(features.item(0).unwrap().name(), "CosmeticBend");
        assert_eq!(features.item(1).unwrap().name(), "CosmeticBend2");
        assert!(
            features
                .item_by_name("CosmeticBend2")
                .is_some_and(|feature| feature.notes().unwrap() == "second")
        );
        assert!(features.item_by_name("absent").is_none());
    }

    #[test]
    fn item_out_of_range_throws() {
        let mut features = CosmeticBendFeatures::new();
        features.add(press_brake_input()).expect("add");
        let err = features.item(1).expect_err("out of range");
        assert_eq!(err.message(), "index out of range");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(features.item(0).is_ok());
    }

    #[test]
    fn feature_getters_are_history_gated() {
        let mut features = CosmeticBendFeatures::new();
        let mut feature = features.add(press_brake_input()).expect("add");
        feature.set_history_based(false);
        let err = feature.reference_line().expect_err("history gate");
        assert_eq!(
            err.message(),
            "This is currently supported just with history based model"
        );
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(feature.bend_type().is_err());
        assert!(feature.angle().is_err());
        assert!(feature.bend_radius_override().is_err());
        assert!(feature.is_direction_up().is_err());
        assert!(feature.notes().is_err());
        feature.set_history_based(true);
        assert!(feature.reference_line().is_ok());
    }

    #[test]
    fn feature_reference_line_setter_gate_order() {
        let mut features = CosmeticBendFeatures::new();
        let mut feature = features.add(press_brake_input()).expect("add");
        // The null-value guard (code 2) precedes the edit gate (code 3).
        feature.set_can_be_edited(false);
        let err = feature.set_reference_line(None).expect_err("null value");
        assert_eq!(err.message(), "InternalValidationError : value");
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        // With a value present, the edit gate fires.
        let err = feature
            .set_reference_line(Some(CosmeticBendSketchLineId::new(9)))
            .expect_err("edit gate");
        assert_eq!(
            err.message(),
            "Must roll timeline to immediately before this feature to edit referenceLine"
        );
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // Editable: the line applies.
        feature.set_can_be_edited(true);
        assert!(
            feature
                .set_reference_line(Some(CosmeticBendSketchLineId::new(9)))
                .unwrap()
        );
        assert_eq!(
            feature.reference_line().unwrap(),
            CosmeticBendSketchLineId::new(9)
        );
    }

    #[test]
    fn feature_direction_and_notes_setters() {
        let mut features = CosmeticBendFeatures::new();
        let mut feature = features.add(press_brake_input()).expect("add");
        feature.set_can_be_edited(false);
        let err = feature.set_is_direction_up(false).expect_err("edit gate");
        assert_eq!(
            err.message(),
            "Must roll timeline to immediately before this feature to edit isDirectionUp"
        );
        let err = feature.set_notes("x").expect_err("edit gate");
        assert_eq!(
            err.message(),
            "Must roll timeline to immediately before this feature to edit notes"
        );
        feature.set_can_be_edited(true);
        assert!(feature.set_is_direction_up(false).unwrap());
        assert!(!feature.is_direction_up().unwrap());
        assert!(feature.set_notes("a note").unwrap());
        assert_eq!(feature.notes().unwrap(), "a note");
    }

    #[test]
    fn feature_override_setter_copies_by_overridden_flag() {
        // Build an editable feature with an active override, then copy.
        let mut features = CosmeticBendFeatures::new();
        let mut input = CosmeticBendFeatureInput::new();
        input.set_reference_line(Some(line())).unwrap();
        input.set_to_crease();
        input
            .bend_radius_override_mut()
            .set_override(Some(real(0.4)));
        let mut feature = features.add(input).expect("add");
        assert!(feature.bend_radius_override().unwrap().is_overridden());

        // A null value is silently accepted (the no-op still dispatches).
        assert!(feature.set_bend_radius_override(None).unwrap());
        assert!(feature.bend_radius_override().unwrap().is_overridden());

        // An active source activates the feature override with its radius.
        let source = BendRadiusOverride::feature();
        let mut active_source = source.clone();
        active_source.set_override(Some(real(0.9)));
        assert!(
            feature
                .set_bend_radius_override(Some(&active_source))
                .unwrap()
        );
        let copied = feature.bend_radius_override().unwrap();
        assert!(copied.is_overridden());
        assert_eq!(copied.bend_radius(), Some(&real(0.9)));

        // An inactive source clears the feature override.
        assert!(feature.set_bend_radius_override(Some(&source)).unwrap());
        assert!(!feature.bend_radius_override().unwrap().is_overridden());

        // The edit gate precedes everything.
        feature.set_can_be_edited(false);
        let err = feature
            .set_bend_radius_override(None)
            .expect_err("edit gate");
        assert_eq!(
            err.message(),
            "Must roll timeline to immediately before this feature to edit this override"
        );
    }

    #[test]
    fn redefine_as_press_brake() {
        let mut features = CosmeticBendFeatures::new();
        let mut input = CosmeticBendFeatureInput::new();
        input.set_reference_line(Some(line())).unwrap();
        input.set_to_crease();
        input
            .bend_radius_override_mut()
            .set_override(Some(real(0.4)));
        let mut feature = features.add(input).expect("add");

        // The edit gate precedes the null-angle check.
        feature.set_can_be_edited(false);
        let err = feature
            .redefine_as_press_brake(None)
            .expect_err("edit gate");
        assert_eq!(
            err.message(),
            "Must roll timeline to immediately before this feature to redefine as press brake"
        );
        feature.set_can_be_edited(true);
        let err = feature
            .redefine_as_press_brake(None)
            .expect_err("null angle");
        assert_eq!(err.message(), "invalid argument angle");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        assert!(feature.redefine_as_press_brake(Some(real(1.2))).unwrap());
        assert_eq!(feature.bend_type().unwrap(), CosmeticBendTypes::PressBrake);
        assert_eq!(feature.angle().unwrap(), Some(&real(1.2)));
        // setToPressBrake semantics: the override is cleared.
        assert!(!feature.bend_radius_override().unwrap().is_overridden());
    }

    #[test]
    fn redefine_as_crease() {
        let mut features = CosmeticBendFeatures::new();
        let feature = features.add(press_brake_input()).expect("add");
        let mut feature = feature;

        feature.set_can_be_edited(false);
        let err = feature.redefine_as_crease().expect_err("edit gate");
        assert_eq!(
            err.message(),
            "Must roll timeline to immediately before this feature to redefine as crease"
        );
        feature.set_can_be_edited(true);

        assert!(feature.redefine_as_crease().unwrap());
        assert_eq!(feature.bend_type().unwrap(), CosmeticBendTypes::Crease);
        assert!(!feature.bend_radius_override().unwrap().is_overridden());
    }
}
