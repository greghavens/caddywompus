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
//! Verified literals (FusionXLayer10, `strings.txt`):
//!
//! - [`FoldFeatures::create_fold_feature_input`]: "Invalid stationaryFace argument"
//!   (`18071d...`, line `0x50`) — code 3;
//! - the input's `stationaryFace` setter (`18071c9e0`): "Invalid stationaryFace
//!   argument" (`0x62`), "Invalid component context for this fold input." (line
//!   99 — internal code), "Invalid stationaryFace object." (`0x66`), "The
//!   stationary face is not associated with a valid body." (`0x6f`), "The
//!   stationary face must be on a sheet metal body." (`0x71`), "The stationary
//!   face for a fold must be planar." (`0x75`) — the geometric half (body type,
//!   planarity) is unmodeled (UNCERTAIN SM-43);
//! - [`FoldBendLineDefinitions::add`] (`1807158a0`): "Invalid bendLine argument"
//!   (line `0x42`) checked first, then "Invalid bendAngle argument" (`0x43`) —
//!   code 3; **no angle range check in the API** (U-43);
//! - [`FoldFeatures::add`] (`18071d940`): "Invalid argument input" (`0x68`) and
//!   "Input must be created using createInput()" (`0x6b`) — the typed model
//!   cannot hold a null or wrong-type input;
//! - the fold request builder (`18071af80`), in order: "Sheet metal operations
//!   unsupported in direct modeling mode" (`0x1ec`, unmodeled standalone),
//!   "Stationary face must be set" (`0x1ee`), "At least one bend line must be
//!   defined" (`0x1f0`), then per line "Invalid bend line definition" (`0x20a`),
//!   "Invalid bend line definition type" (`0x20c`), "Invalid bend line" (`0x211`)
//!   and "Invalid bend angle" (`0x21b`) — the per-line checks are unrepresentable
//!   in the typed model (a line is always well-formed once added);
//! - [`FoldBendLineDefinition::set_bend_angle_value`] (`180712b60`): "Invalid
//!   bend angle argument" (line `0x10b`) — note the spaced wording, different
//!   from the collection add's "Invalid bendAngle argument"; the feature path
//!   also carries "The feature cannot be edited" (`0x10f`, the roll-back guard)
//!   and the InternalValidationError strings `editInputWithThisDef(input, def)`
//!   / `def->bendAngleValue_raw(value)` (code 2, the edit pattern of §1.10);
//! - [`FoldBendLineDefinition::delete_me`] (`1807134a0`): input path —
//!   "deleteMe is only supported for temporary (input) bend line definitions"
//!   (line `0x16d`) when the definition is not attached; feature path — "The
//!   feature cannot be edited" (`0x152`, roll-back) and "Bend line not found in
//!   feature" (`0x155`), then the edit goes through the builder, so deleting the
//!   **last** line of an existing fold fails with the builder's "At least one
//!   bend line must be defined" and leaves the fold unchanged (§1.10).
//!
//! §12.6 compute-time input validation (`Na::SheetMetalFoldComputeUtil::validateInputs`,
//! `181106960`) runs before the fold geometry is built; on the first failure it
//! adds one ID to the compute status and stops. The modelable steps are the free
//! functions [`fold_validate_inputs`], [`fold_angle_check`] and
//! [`fold_compute_version`]; steps 1–3 (the stationary-face reference path leaf
//! type, the sheet-metal body type, the unfold engine's stationary-face test)
//! and the geometry itself need real bodies and are unmodeled (UNCERTAIN SM-43).
//! The current angle rule's floor is the kernel's per-thread absolute positional
//! tolerance `resabs` (`Ns::ASMInterface::getResabs`), default **1e-6**
//! (geometry-kernel §tolerances); the model takes it as a parameter.
//!
//! Naming: base name `Fold` verified (the `DcSheetMetalFoldFeature::make`
//! factory resolves the string-table key "FeatureSheetmetalSheetMetalFold" with
//! the built-in fallback "Fold" and writes it to the feature's name member);
//! first plain, nth `Fold{n}` per the inherited per-metatype counter. The
//! standard feature members
//! (`nativeObject`, `createForAssemblyContext`) are not modeled, mirroring the
//! crate's other feature types. Fusion's ModelParameters are not modeled (U-4,
//! U-30): the `bendAngle` ModelParameter getter of §12.4 is unmodeled.

use cw_features::ValueInput;
use cw_topology::FaceId;

use crate::enums::{BendReliefShapes, FoldBendLinePositionTypes, TwoBendReliefShapes};
use crate::error::{SheetMetalError, failure};
use crate::overrides::{BendRadiusOverride, BendReliefOverride, TwoBendCornerOverride};

/// `18071d...` line `0x50` / `18071c9e0` line `0x62`: the null-stationary-face
/// literal (createInput and the input's setter).
const INVALID_STATIONARY_FACE_ARG_MSG: &str = "Invalid stationaryFace argument";
/// `18071af80` line `0x1ee`: the builder's missing-stationary-face literal.
#[allow(dead_code)]
const STATIONARY_FACE_MUST_BE_SET_MSG: &str = "Stationary face must be set";
/// `18071af80` line `0x1f0`: the builder's zero-bend-lines literal (also
/// surfaces from the feature-side `deleteMe` of the last line, §1.10).
const AT_LEAST_ONE_BEND_LINE_MSG: &str = "At least one bend line must be defined";
/// `1807158a0` line `0x42`: the collection add's null-line literal.
const INVALID_BEND_LINE_ARG_MSG: &str = "Invalid bendLine argument";
/// `1807158a0` line `0x43`: the collection add's null-angle literal.
const INVALID_BEND_ANGLE_ARG_MSG: &str = "Invalid bendAngle argument";
/// `180712b60` line `0x10b`: the `bendAngleValue` setter's null literal —
/// the spaced wording differs from the collection add's.
#[allow(dead_code)]
const INVALID_BEND_ANGLE_VALUE_ARG_MSG: &str = "Invalid bend angle argument";
/// `1807134a0` line `0x16d`: the input-path deleteMe's not-attached literal.
const DELETE_NOT_ATTACHED_MSG: &str =
    "deleteMe is only supported for temporary (input) bend line definitions";
/// `18071d940` line `0x68`: the collection add's null-input literal. The typed
/// API passes the input by value, so the null path is unrepresentable.
#[allow(dead_code)]
const INVALID_ARGUMENT_INPUT_MSG: &str = "Invalid argument input";
/// `18071d940` line `0x6b`: the collection add's wrong-type literal. The typed
/// model cannot hold a wrong-type input.
#[allow(dead_code)]
const INPUT_NOT_FROM_CREATE_MSG: &str = "Input must be created using createInput()";
/// `18071af80` lines `0x20a`/`0x20c`/`0x211`/`0x21b`: the builder's per-line
/// literals — unrepresentable in the typed model (a line is well-formed once
/// added). Kept as the record of the verified strings.
#[allow(dead_code)]
const INVALID_BEND_LINE_DEFINITION_MSG: &str = "Invalid bend line definition";
#[allow(dead_code)]
const INVALID_BEND_LINE_DEFINITION_TYPE_MSG: &str = "Invalid bend line definition type";
#[allow(dead_code)]
const INVALID_BEND_LINE_MSG: &str = "Invalid bend line";
#[allow(dead_code)]
const INVALID_BEND_ANGLE_MSG: &str = "Invalid bend angle";
/// §12.6 step 6: the fold radius floor (cm) — `r <= 0.001 && r != 0.001` fails
/// (so 0.001 itself passes; NaN passes both comparisons, `181106960`).
const FOLD_MIN_RADIUS_CM: f64 = 0.001;
/// §12.6 step 7: the relief width/depth floor (cm) for Straight and Round.
const FOLD_RELIEF_MIN_CM: f64 = 1e-5;
/// §12.6 step 8: the corner-relief size floor (cm) for Round and Square.
const FOLD_CORNER_RELIEF_MIN_CM: f64 = 1e-5;
/// §12.6 step 4: the kernel's per-thread absolute positional tolerance
/// (`Ns::ASMInterface::getResabs`), default 1e-6 (geometry-kernel §tolerances).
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

/// A bend line's sketch line.
///
/// The API takes a `SketchLine`; this crate has no sketch dependency (§1
/// dispatch), so the line is an opaque id newtype — the same pattern as
/// [`RipId`]. The `bendLine` getter's curve-path resolution failure (§1.10) is
/// geometric and unmodeled (UNCERTAIN SM-43).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FoldSketchLineId(u32);

impl FoldSketchLineId {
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
// §12.3/§12.4 FoldBendLineDefinitions and FoldBendLineDefinition
// ---------------------------------------------------------------------------

/// §12.4: one bend line of a fold.
///
/// `temporary` is true while the definition belongs to an input (§1.6); the
/// created feature's definitions are not temporary. `serial` uniquely
/// identifies the definition within its collection — the raw API hands out
/// shared references to the collection's entries (`1807134a0` reads the owner
/// at offsets `0x50`/`0x58`), so a handle always addresses its own entry;
/// `delete_me` resolves the entry by serial, which stays correct after
/// earlier entries were removed.
#[derive(Clone, Debug)]
pub struct FoldBendLineDefinition {
    bend_line: FoldSketchLineId,
    angle: ValueInput,
    position: FoldBendLinePositionTypes,
    allow_relief: bool,
    temporary: bool,
    serial: u64,
}

impl FoldBendLineDefinition {
    /// Builds a definition (the collection's `add` is the only entry point).
    fn new(
        bend_line: FoldSketchLineId,
        angle: ValueInput,
        position: FoldBendLinePositionTypes,
        allow_relief: bool,
        temporary: bool,
        serial: u64,
    ) -> Self {
        Self {
            bend_line,
            angle,
            position,
            allow_relief,
            temporary,
            serial,
        }
    }

    /// `bendLine` (§12.4): read-only. The raw getter throws when no curve path
    /// can be resolved (§1.10) — geometric and unmodeled (UNCERTAIN SM-43).
    #[must_use]
    pub const fn bend_line(&self) -> FoldSketchLineId {
        self.bend_line
    }

    /// `bendAngle` (§12.4): the ModelParameter getter, feature context only.
    /// Fusion's ModelParameters are not modeled (U-4, U-30) — unmodeled.
    ///
    /// §12.6 step 4 validates the resolved angle; use [`fold_angle_check`] with
    /// the resolved real.
    ///
    /// [`fold_angle_check`]: crate::fold::fold_angle_check
    #[must_use]
    pub const fn bend_angle_value_stored(&self) -> &ValueInput {
        &self.angle
    }

    /// `bendAngleValue` (§12.4): get — **null on a feature** (the raw getter
    /// returns null there); the stored input on an input definition.
    #[must_use]
    pub fn bend_angle_value(&self) -> Option<&ValueInput> {
        self.temporary.then_some(()).and(Some(&self.angle))
    }

    /// `bendAngleValue` (§12.4): set — works in both contexts. The raw setter
    /// (`180712b60`) null-checks the value ("Invalid bend angle argument",
    /// line `0x10b`); the typed `ValueInput` cannot be null, so that check is
    /// unrepresentable. On a feature it needs the roll-back ("The feature
    /// cannot be edited", `0x10f`) and edits through a rebuilt input; the
    /// standalone model applies it immediately.
    ///
    /// # Errors
    /// Never — the null check is unrepresentable in the typed model.
    pub fn set_bend_angle_value(&mut self, value: ValueInput) -> Result<bool, SheetMetalError> {
        self.angle = value;
        Ok(true)
    }

    /// `linePosition` (§12.4): get — whether the sketch line marks the
    /// beginning, middle or end of the bend region as seen in the flattened
    /// part.
    #[must_use]
    pub const fn line_position(&self) -> FoldBendLinePositionTypes {
        self.position
    }

    /// `linePosition` (§12.4): set — needs the roll-back on a feature
    /// (`180712b60`-era edit pattern); applied immediately here.
    pub const fn set_line_position(&mut self, position: FoldBendLinePositionTypes) -> bool {
        self.position = position;
        true
    }

    /// `isBendReliefAllowed` (§12.4): get — bend relief at the ends of the line.
    #[must_use]
    pub const fn is_bend_relief_allowed(&self) -> bool {
        self.allow_relief
    }

    /// `isBendReliefAllowed` (§12.4): set — needs the roll-back on a feature;
    /// applied immediately here.
    pub const fn set_is_bend_relief_allowed(&mut self, allow: bool) -> bool {
        self.allow_relief = allow;
        true
    }

    /// `isTemporary` (§12.4, §1.6).
    #[must_use]
    pub const fn is_temporary(&self) -> bool {
        self.temporary
    }

    /// `deleteMe` (§12.4): removes the line from its collection.
    ///
    /// The raw member (`1807134a0`) has two paths:
    ///
    /// - **Input path** (temporary): the definition detaches and is removed from
    ///   the input's collection; when it is not attached to any input the call
    ///   throws "deleteMe is only supported for temporary (input) bend line
    ///   definitions" (line `0x16d`, code 3).
    /// - **Feature path**: `canBeEdited` (the roll-back guard, "The feature
    ///   cannot be edited", `0x152` — unmodeled standalone), then the line is
    ///   found in the feature ("Bend line not found in feature", `0x155`, when
    ///   absent — the caller passes the feature's own collection here, so it is
    ///   always found), then a rebuilt temporary line is deleted through the
    ///   fold request builder — which refuses zero bend lines, so deleting the
    ///   **last** line of an existing fold fails with code 3
    ///   ("At least one bend line must be defined", `18071af80` line `0x1f0`)
    ///   and leaves the fold unchanged (§1.10).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the not-attached literal (the handle
    /// addresses no live entry), or — for a feature-side last line — the
    /// builder's zero-bend-lines literal.
    pub fn delete_me(
        &mut self,
        lines: &mut FoldBendLineDefinitions,
    ) -> Result<bool, SheetMetalError> {
        if !self.temporary && lines.count() <= 1 {
            // The feature path edits through the builder, which refuses zero
            // bend lines (§1.10): the fold stays unchanged.
            return Err(SheetMetalError::BadApi(AT_LEAST_ONE_BEND_LINE_MSG));
        }
        let Some(index) = lines
            .lines
            .iter()
            .position(|line| line.serial == self.serial)
        else {
            return Err(SheetMetalError::BadApi(DELETE_NOT_ATTACHED_MSG));
        };
        lines.remove_at(index);
        // Invalidate the handle: a second deleteMe finds no entry.
        self.serial = u64::MAX;
        Ok(true)
    }
}

/// §12.3: the bend-line collection of an input (and the feature's snapshot).
#[derive(Clone, Debug, Default)]
pub struct FoldBendLineDefinitions {
    lines: Vec<FoldBendLineDefinition>,
    next_serial: u64,
}

impl FoldBendLineDefinitions {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§12.3).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.lines.len()
    }

    /// `item` (§12.3): the definition at `index`, null out of range. The raw
    /// member throws BadApiCallError out of range (§1.10 `add` preconditions);
    /// the typed model returns null, mirroring the crate's other collections.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&FoldBendLineDefinition> {
        self.lines.get(index)
    }

    /// The mutable definition at `index` (for the definition-side edits).
    #[must_use]
    pub fn item_mut(&mut self, index: usize) -> Option<&mut FoldBendLineDefinition> {
        self.lines.get_mut(index)
    }

    /// `add(bendLine, bendAngle, linePosition, allowBendRelief)` (§12.3):
    /// appends the line and returns the attached definition.
    ///
    /// The raw member (`1807158a0`) checks the line first ("Invalid bendLine
    /// argument", line `0x42`) and then the angle ("Invalid bendAngle
    /// argument", `0x43`) — code 3; **there is no angle range check in the API**
    /// (U-43; the range is checked only at compute, §12.6 step 4). The
    /// `bendLine` must sit on a sheet-metal face the fold can use, otherwise the
    /// compute reports `BEND_LINE_OUTSIDE_FACE_ERROR` — geometric and unmodeled
    /// (UNCERTAIN SM-43).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing null literal.
    pub fn add(
        &mut self,
        bend_line: Option<FoldSketchLineId>,
        bend_angle: Option<ValueInput>,
        line_position: FoldBendLinePositionTypes,
        allow_bend_relief: bool,
    ) -> Result<FoldBendLineDefinition, SheetMetalError> {
        let Some(bend_line) = bend_line else {
            return Err(SheetMetalError::BadApi(INVALID_BEND_LINE_ARG_MSG));
        };
        let Some(bend_angle) = bend_angle else {
            return Err(SheetMetalError::BadApi(INVALID_BEND_ANGLE_ARG_MSG));
        };
        let definition = FoldBendLineDefinition::new(
            bend_line,
            bend_angle,
            line_position,
            allow_bend_relief,
            true,
            self.next_serial,
        );
        self.next_serial += 1;
        self.lines.push(definition.clone());
        Ok(definition)
    }

    /// Removes the definition at `index` (the serials of the remaining
    /// entries are untouched — a handle resolves its entry by serial).
    fn remove_at(&mut self, index: usize) {
        if index < self.lines.len() {
            self.lines.remove(index);
        }
    }
}

// ---------------------------------------------------------------------------
// §12.2 FoldFeatureInput
// ---------------------------------------------------------------------------

/// §12.2: the fold input.
///
/// `isUseCornerRelief` defaults to **true** (constructor `180719da0`, U-42
/// resolved): when true, corner relief is applied where two or more bend lines
/// meet, from the override or else the rule. There is **no** three-bend override
/// on a fold (§12.2).
#[derive(Clone, Debug)]
pub struct FoldFeatureInput {
    stationary_face: Option<FaceId>,
    bend_lines: FoldBendLineDefinitions,
    is_use_corner_relief: bool,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
    two_bend_corner_override: TwoBendCornerOverride,
}

impl FoldFeatureInput {
    /// Builds the input from the factory (the stationary face required).
    fn new(stationary_face: FaceId) -> Self {
        Self {
            stationary_face: Some(stationary_face),
            bend_lines: FoldBendLineDefinitions::new(),
            is_use_corner_relief: true,
            bend_radius_override: BendRadiusOverride::input(),
            bend_relief_override: BendReliefOverride::input(),
            two_bend_corner_override: TwoBendCornerOverride::input(),
        }
    }

    /// `stationaryFace` (§12.2): get — the face that does not move during the
    /// fold.
    #[must_use]
    pub const fn stationary_face(&self) -> Option<FaceId> {
        self.stationary_face
    }

    /// `stationaryFace` (§12.2): set — after changing it, the bend lines must
    /// still be valid (geometric; unmodeled, UNCERTAIN SM-43). The raw setter
    /// (`18071c9e0`) checks the face first ("Invalid stationaryFace argument",
    /// line `0x62`), then the component context ("Invalid component context for
    /// this fold input.", line 99), then the object identity ("Invalid
    /// stationaryFace object.", `0x66`), then the body association ("The
    /// stationary face is not associated with a valid body.", `0x6f`), the sheet
    /// metal body type ("The stationary face must be on a sheet metal body.",
    /// `0x71`) and planarity ("The stationary face for a fold must be planar.",
    /// `0x75`) — all code 3; the geometric half is unmodeled, so an arbitrary
    /// face id passes.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-face literal.
    pub fn set_stationary_face(&mut self, face: Option<FaceId>) -> Result<bool, SheetMetalError> {
        let Some(face) = face else {
            return Err(SheetMetalError::BadApi(INVALID_STATIONARY_FACE_ARG_MSG));
        };
        self.stationary_face = Some(face);
        Ok(true)
    }

    /// `bendLines` (§12.2): the bend-line collection (empty at creation); add
    /// the lines before `add`.
    #[must_use]
    pub const fn bend_lines(&self) -> &FoldBendLineDefinitions {
        &self.bend_lines
    }

    /// The mutable bend-line collection, for adding lines before `add`.
    #[must_use]
    pub fn bend_lines_mut(&mut self) -> &mut FoldBendLineDefinitions {
        &mut self.bend_lines
    }

    /// `isUseCornerRelief` (§12.2): get — default true (U-42 resolved).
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
    /// `add`.
    #[must_use]
    pub fn two_bend_corner_override_mut(&mut self) -> &mut TwoBendCornerOverride {
        &mut self.two_bend_corner_override
    }
}

// ---------------------------------------------------------------------------
// §12.5 FoldFeature
// ---------------------------------------------------------------------------

/// §12.5: the created fold feature.
///
/// The feature keeps the input snapshot: the stationary face, the bend lines
/// (not temporary any more), the corner-relief flag and the three overrides.
/// The setters need the roll-back in Fusion (the edit pattern of §1.10); the
/// standalone model applies them immediately.
#[derive(Clone, Debug)]
pub struct FoldFeature {
    id: FoldId,
    name: String,
    stationary_face: Option<FaceId>,
    bend_lines: FoldBendLineDefinitions,
    is_use_corner_relief: bool,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
    two_bend_corner_override: TwoBendCornerOverride,
}

impl FoldFeature {
    /// The feature identity.
    #[must_use]
    pub const fn id(&self) -> FoldId {
        self.id
    }

    /// The timeline name (base name "Fold" verified; first plain, nth
    /// "Fold{n}" per the per-metatype counter).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `stationaryFace` (§12.5): get.
    #[must_use]
    pub const fn stationary_face(&self) -> Option<FaceId> {
        self.stationary_face
    }

    /// `stationaryFace` (§12.5): set — roll-back in Fusion; applied immediately
    /// here. Same validation as the input's setter (UNCERTAIN SM-43 for the
    /// geometric half).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-face literal.
    pub fn set_stationary_face(&mut self, face: Option<FaceId>) -> Result<bool, SheetMetalError> {
        let Some(face) = face else {
            return Err(SheetMetalError::BadApi(INVALID_STATIONARY_FACE_ARG_MSG));
        };
        self.stationary_face = Some(face);
        Ok(true)
    }

    /// `bendLines` (§12.5): the feature's bend lines (not temporary).
    #[must_use]
    pub const fn bend_lines(&self) -> &FoldBendLineDefinitions {
        &self.bend_lines
    }

    /// The mutable bend-line collection (for the definition-side `deleteMe`).
    #[must_use]
    pub fn bend_lines_mut(&mut self) -> &mut FoldBendLineDefinitions {
        &mut self.bend_lines
    }

    /// `isUseCornerRelief` (§12.5): get.
    #[must_use]
    pub const fn is_use_corner_relief(&self) -> bool {
        self.is_use_corner_relief
    }

    /// `isUseCornerRelief` (§12.5): set — roll-back in Fusion; applied
    /// immediately here.
    pub const fn set_is_use_corner_relief(&mut self, use_corner_relief: bool) -> bool {
        self.is_use_corner_relief = use_corner_relief;
        true
    }

    /// `bendRadiusOverride` (§12.5): the feature-side override (not temporary —
    /// §5.2/§1.6); active only when the input override was active at `add`.
    #[must_use]
    pub const fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// `bendReliefOverride` (§12.5): the feature-side override (not temporary —
    /// §5.3/§1.6).
    #[must_use]
    pub const fn bend_relief_override(&self) -> &BendReliefOverride {
        &self.bend_relief_override
    }

    /// `twoBendCornerOverride` (§12.5): the feature-side override (not temporary
    /// — §5.4/§1.6).
    #[must_use]
    pub const fn two_bend_corner_override(&self) -> &TwoBendCornerOverride {
        &self.two_bend_corner_override
    }
}

// ---------------------------------------------------------------------------
// §12.1 FoldFeatures (collection)
// ---------------------------------------------------------------------------

/// §12.1: the fold feature collection (`item`, `count`, `itemByName`,
/// `createInput`, `add`).
#[derive(Clone, Debug, Default)]
pub struct FoldFeatures {
    features: Vec<FoldFeature>,
    count: u32,
}

impl FoldFeatures {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§12.1).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.features.len()
    }

    /// `item` (§12.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&FoldFeature> {
        self.features.get(index)
    }

    /// `itemByName` (§12.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&FoldFeature> {
        self.features.iter().find(|feature| feature.name == name)
    }

    /// `createInput(stationaryFace)` (§12.1): the factory — the face that does
    /// not move during the fold. Each bend line has to be on that face, or on
    /// another sheet-metal face joined to it (geometric; unmodeled, UNCERTAIN
    /// SM-43). The raw factory rejects a null stationary face ("Invalid
    /// stationaryFace argument", line `0x50`, code 3).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-face literal.
    pub fn create_fold_feature_input(
        &self,
        stationary_face: Option<FaceId>,
    ) -> Result<FoldFeatureInput, SheetMetalError> {
        let Some(stationary_face) = stationary_face else {
            return Err(SheetMetalError::BadApi(INVALID_STATIONARY_FACE_ARG_MSG));
        };
        Ok(FoldFeatureInput::new(stationary_face))
    }

    /// `add(input)` (§12.1): creates the fold feature.
    ///
    /// The request builder (`18071af80`) throws in this order: a direct-modeling
    /// environment ("Sheet metal operations unsupported in direct modeling
    /// mode", `0x1ec` — unmodeled standalone), a missing stationary face ("Sta-
    /// tionary face must be set", `0x1ee` — unreachable here, the factory
    /// requires one), **zero bend lines** ("At least one bend line must be
    /// defined", `0x1f0`), then per line a missing definition, a definition of
    /// the wrong type, a null sketch line and a null angle (`0x20a`/`0x20c`/
    /// `0x211`/`0x21b` — unrepresentable in the typed model). So `add` with an
    /// empty `bendLines` fails with code 3 (§1.10).
    ///
    /// The feature then copies the input: the stationary face, the bend lines
    /// (not temporary any more), the corner-relief flag and the three overrides
    /// (an active input override activates the feature-side override with the
    /// same stored values — the §1.6 transfer pattern).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the zero-bend-lines literal (the only
    /// reachable refusal; the geometric refusals are unmodeled, UNCERTAIN
    /// SM-43).
    pub fn add(&mut self, input: FoldFeatureInput) -> Result<FoldFeature, SheetMetalError> {
        if input.stationary_face.is_none() {
            return Err(SheetMetalError::BadApi(STATIONARY_FACE_MUST_BE_SET_MSG));
        }
        if input.bend_lines.count() == 0 {
            return Err(SheetMetalError::BadApi(AT_LEAST_ONE_BEND_LINE_MSG));
        }
        // §1.6 override transfer: an active input override activates the
        // feature-side override with the same stored values.
        let mut bend_radius_override = BendRadiusOverride::feature();
        if input.bend_radius_override.is_overridden()
            && let Some(radius) = input.bend_radius_override.bend_radius_value()
        {
            bend_radius_override.set_override(Some(radius.clone()));
        }
        let mut bend_relief_override = BendReliefOverride::feature();
        if input.bend_relief_override.is_overridden() {
            bend_relief_override.set_override(
                input.bend_relief_override.shape(),
                input.bend_relief_override.width_value().cloned(),
                input.bend_relief_override.depth_value().cloned(),
                input.bend_relief_override.remnant_value().cloned(),
            );
        }
        let mut two_bend_corner_override = TwoBendCornerOverride::feature();
        if input.two_bend_corner_override.is_overridden() {
            two_bend_corner_override.set_override(
                input.two_bend_corner_override.shape(),
                input.two_bend_corner_override.size_value().cloned(),
                input.two_bend_corner_override.placement(),
            );
        }
        // The bend lines become the feature's snapshot (not temporary). Each
        // entry gets a fresh serial in the feature's own collection.
        let mut bend_lines = FoldBendLineDefinitions::new();
        for line in &input.bend_lines.lines {
            bend_lines.lines.push(FoldBendLineDefinition::new(
                line.bend_line,
                line.angle.clone(),
                line.position,
                line.allow_relief,
                false,
                bend_lines.next_serial,
            ));
            bend_lines.next_serial += 1;
        }
        self.count += 1;
        // Base name "Fold" verified (the make-factory fallback for the
        // "FeatureSheetmetalSheetMetalFold" key); first plain, nth "Fold{n}".
        let name = if self.count <= 1 {
            "Fold".to_owned()
        } else {
            format!("Fold{}", self.count)
        };
        let feature = FoldFeature {
            id: FoldId::new(self.features.len() as u32),
            name,
            stationary_face: input.stationary_face,
            bend_lines,
            is_use_corner_relief: input.is_use_corner_relief,
            bend_radius_override,
            bend_relief_override,
            two_bend_corner_override,
        };
        self.features.push(feature.clone());
        Ok(feature)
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
            // The input default (U-42 resolved).
            is_use_corner_relief: true,
            two_bend_shape: TwoBendReliefShapes::Tear,
            two_bend_size: 0.0,
            compute_version: None,
            resabs: DEFAULT_RESABS,
        }
    }
}

/// §12.6 step 4: the fold compute version derived from the feature's birthday
/// (`Na::DesignCapture::DcSheetMetalFoldFeature::computeVersion`, `180ae5d30`):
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
/// greater than 3, `181106960`): first fails when `a <= −π` or `a >= π`; then
/// passes only when `resabs < |a|` or `resabs == |a|` — i.e. `|a| >= resabs`
/// (`Ns::ASMInterface::getResabs`, default 1e-6). So 0 and ±180° fail, and NaN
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
            return Some(failure::FOLD_INVALID_ANGLE_LEGACY);
        }
        return None;
    }
    if angle <= -pi || angle >= pi {
        return Some(failure::FOLD_INVALID_ANGLE);
    }
    if resabs < angle.abs() || resabs == angle.abs() {
        None
    } else {
        Some(failure::FOLD_INVALID_ANGLE)
    }
}

/// §12.6 `Na::SheetMetalFoldComputeUtil::validateInputs` (`181106960`): the
/// modelable steps, in order. Returns the first failing failure identifier, or
/// `None` when all pass.
///
/// The steps this function does **not** model:
///
/// - Step 0 (no feature data at all → `FOLD_GENERIC_FEATURE_FAILURE`) — the
///   standalone caller always supplies the values;
/// - Steps 1–3 (the stationary-face reference path leaf client type, the
///   sheet-metal body type, the unfold engine's stationary-face test) and the
///   geometry — they need real bodies (UNCERTAIN SM-43);
/// - The compute failures that need the geometry
///   (`FOLD_LOST_STATIONARY_FACE`, `FOLD_INVALID_BEND_LINE`,
///   `FOLD_INSUFFICIENT_REMNANT_ERROR`, `FOLD_UNEXPECTED_SPLIT_DETECTED`,
///   `FOLD_RELIEF_BODY_FAILURE`, `FOLD_WARNING_SELF_INTERSECTING_BODY`,
///   `BEND_LINE_OUTSIDE_FACE_ERROR`) and the corner-relief tool body failures
///   (`CORNER_RELIEF_WIRE_FAILURE`, `CORNER_RELIEF_BODY_FAILURE`).
///
/// The modeled steps: 4 (per-line angles, [`fold_angle_check`]), 5 (K factor in
/// [0, 1] — both bounds pass; NaN passes both comparisons), 6 (radius ≥ 0.001 cm
/// — NaN passes), 7 (for the first line that allows relief: Straight/Round need
/// width ≥ 1e-5 and depth ≥ 1e-5, then Round needs depth ≥ width/2 —
/// `SheetMetalUtil::validateRoundBendReliefInputs`, `181d6fc00`; Tear skips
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
        return Some(failure::FOLD_INVALID_K_FACTOR);
    }
    // 6. The effective bend radius must be ≥ 0.001 cm
    //    (`r <= 0.001 && r != 0.001` fails; NaN passes).
    if values.bend_radius < FOLD_MIN_RADIUS_CM {
        return Some(failure::FOLD_INVALID_RADIUS);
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
            return Some(failure::INVALID_BENDRELIEF_WIDTH);
        }
        if values.relief_depth < FOLD_RELIEF_MIN_CM {
            return Some(failure::INVALID_BENDRELIEF_DEPTH);
        }
    }
    // 7 (cont.). Round relief: depth ≥ width/2
    //    (`validateRoundBendReliefInputs`; the other shapes pass).
    if values.relief_allowed
        && values.relief_shape == BendReliefShapes::Round
        && values.relief_width * 0.5 > values.relief_depth
    {
        return Some(failure::INVALID_ROUND_BENDRELIEF_DEPTH);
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
        return Some(failure::INVALID_CORNERRELIEF_SIZE);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::FeatureErrorCode;

    fn real(value: f64) -> ValueInput {
        ValueInput::Real(value)
    }

    fn face(id: u32) -> FaceId {
        FaceId::new(id)
    }

    fn line(id: u32) -> FoldSketchLineId {
        FoldSketchLineId::new(id)
    }

    /// An input with one valid bend line, ready for `add`.
    fn one_line_input(features: &FoldFeatures) -> FoldFeatureInput {
        let mut input = features.create_fold_feature_input(Some(face(1))).unwrap();
        input
            .bend_lines_mut()
            .add(
                Some(line(7)),
                Some(real(-std::f64::consts::FRAC_PI_2)),
                FoldBendLinePositionTypes::Start,
                true,
            )
            .unwrap();
        input
    }

    #[test]
    fn create_input_null_stationary_face() {
        // §12.1: the raw factory rejects a null stationary face (line 0x50).
        let features = FoldFeatures::new();
        let err = features.create_fold_feature_input(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Invalid stationaryFace argument");
        // A face passes (the geometric checks are unmodeled).
        assert!(features.create_fold_feature_input(Some(face(3))).is_ok());
    }

    #[test]
    fn input_defaults() {
        // §12.2: isUseCornerRelief defaults true (U-42 resolved); the three
        // overrides are temporary and inactive; the bend lines are empty.
        let features = FoldFeatures::new();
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
        // §12.2: the setter's null-face literal (line 0x62).
        let features = FoldFeatures::new();
        let mut input = features.create_fold_feature_input(Some(face(1))).unwrap();
        let err = input.set_stationary_face(None).unwrap_err();
        assert_eq!(err.message(), "Invalid stationaryFace argument");
        assert!(input.set_stationary_face(Some(face(2))).unwrap());
        assert_eq!(input.stationary_face(), Some(face(2)));
    }

    #[test]
    fn bend_line_add_null_literals() {
        // §12.3: the line first, then the angle (1807158a0 lines 0x42/0x43).
        let features = FoldFeatures::new();
        let mut input = features.create_fold_feature_input(Some(face(1))).unwrap();
        let err = input
            .bend_lines_mut()
            .add(
                None,
                Some(real(0.5)),
                FoldBendLinePositionTypes::Start,
                true,
            )
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Invalid bendLine argument");
        let err = input
            .bend_lines_mut()
            .add(Some(line(1)), None, FoldBendLinePositionTypes::Start, true)
            .unwrap_err();
        assert_eq!(err.message(), "Invalid bendAngle argument");
        // No angle range check in the API (U-43): any angle stores.
        input
            .bend_lines_mut()
            .add(
                Some(line(1)),
                Some(real(f64::NAN)),
                FoldBendLinePositionTypes::End,
                false,
            )
            .unwrap();
        assert_eq!(input.bend_lines().count(), 1);
        let stored = input.bend_lines().item(0).unwrap();
        assert_eq!(stored.bend_line(), line(1));
        assert_eq!(stored.line_position(), FoldBendLinePositionTypes::End);
        assert!(!stored.is_bend_relief_allowed());
        assert!(stored.is_temporary());
    }

    #[test]
    fn add_zero_bend_lines_fails() {
        // §12.1/§1.10: add with an empty bendLines fails with code 3 (builder
        // 0x1f0) and leaves the collection unchanged.
        let mut features = FoldFeatures::new();
        let input = features.create_fold_feature_input(Some(face(1))).unwrap();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "At least one bend line must be defined");
        assert_eq!(features.count(), 0);
    }

    #[test]
    fn add_success_naming_and_transfer() {
        // §12.1/§12.5: the feature carries the input snapshot; base name "Fold"
        // verified (first plain, nth "Fold{n}"); the overrides transfer.
        let mut features = FoldFeatures::new();
        let mut input = one_line_input(&features);
        assert!(
            input
                .bend_radius_override_mut()
                .set_override(Some(real(0.4)))
        );
        assert!(input.bend_relief_override_mut().set_override(
            BendReliefShapes::Straight,
            Some(real(0.2)),
            Some(real(0.1)),
            Some(real(0.05))
        ));
        assert!(input.two_bend_corner_override_mut().set_override(
            TwoBendReliefShapes::Square,
            Some(real(0.7)),
            crate::enums::TwoBendCornerOverridePlacements::Intersection
        ));
        input.set_is_use_corner_relief(false);
        let feature = features.add(input).unwrap();
        assert_eq!(feature.name(), "Fold");
        assert_eq!(feature.id(), FoldId::new(0));
        assert_eq!(feature.stationary_face(), Some(face(1)));
        assert!(!feature.is_use_corner_relief());
        assert_eq!(feature.bend_lines().count(), 1);
        assert!(!feature.bend_lines().item(0).unwrap().is_temporary());
        assert!(feature.bend_radius_override().is_overridden());
        assert_eq!(
            feature.bend_radius_override().bend_radius(),
            Some(&real(0.4))
        );
        assert!(feature.bend_relief_override().is_overridden());
        assert_eq!(
            feature.bend_relief_override().shape(),
            BendReliefShapes::Straight
        );
        assert!(feature.two_bend_corner_override().is_overridden());
        assert_eq!(
            feature.two_bend_corner_override().shape(),
            TwoBendReliefShapes::Square
        );
        // The second fold is named Fold2.
        let second = features.add(one_line_input(&features)).unwrap();
        assert_eq!(second.name(), "Fold2");
        assert!(features.item_by_name("Fold2").is_some());
        // An input without overrides leaves the feature's overrides inactive.
        let mut features = FoldFeatures::new();
        let feature = features.add(one_line_input(&features)).unwrap();
        assert!(!feature.bend_radius_override().is_overridden());
        assert!(!feature.bend_relief_override().is_overridden());
        assert!(!feature.two_bend_corner_override().is_overridden());
    }

    #[test]
    fn bend_angle_value_contexts() {
        // §12.4: the getter returns the stored input on an input definition and
        // null on a feature; the setter works in both contexts.
        let mut features = FoldFeatures::new();
        let input = one_line_input(&features);
        let stored = input.bend_lines().item(0).unwrap().bend_angle_value();
        assert_eq!(stored, Some(&real(-std::f64::consts::FRAC_PI_2)));
        // The setter (typed model: no null path — U-43-adjacent literal).
        let mut def = input.bend_lines().item(0).unwrap().clone();
        assert!(def.set_bend_angle_value(real(1.0)).unwrap());
        assert_eq!(def.bend_angle_value(), Some(&real(1.0)));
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
        // not-attached literal (line 0x16d).
        let features = FoldFeatures::new();
        let mut input = features.create_fold_feature_input(Some(face(1))).unwrap();
        let mut first = input
            .bend_lines_mut()
            .add(
                Some(line(1)),
                Some(real(0.5)),
                FoldBendLinePositionTypes::Start,
                true,
            )
            .unwrap();
        let mut second = input
            .bend_lines_mut()
            .add(
                Some(line(2)),
                Some(real(0.5)),
                FoldBendLinePositionTypes::Start,
                true,
            )
            .unwrap();
        // Deleting the first re-indexes the remaining owner.
        assert!(first.delete_me(input.bend_lines_mut()).unwrap());
        assert_eq!(input.bend_lines().count(), 1);
        assert_eq!(input.bend_lines().item(0).unwrap().bend_line(), line(2));
        assert!(second.delete_me(input.bend_lines_mut()).unwrap());
        assert_eq!(input.bend_lines().count(), 0);
        // The detached definition refuses a second deleteMe.
        let err = first.delete_me(input.bend_lines_mut()).unwrap_err();
        assert_eq!(
            err.message(),
            "deleteMe is only supported for temporary (input) bend line definitions"
        );
    }

    #[test]
    fn delete_me_feature_last_line_fails() {
        // §1.10: deleting the last line of an existing fold fails with code 3
        // (the builder's zero-bend-lines check) and leaves the fold unchanged.
        let mut features = FoldFeatures::new();
        let input = one_line_input(&features);
        let feature = features.add(input).unwrap();
        let mut lines = feature.bend_lines.clone();
        let mut def = lines.item_mut(0).unwrap().clone();
        let err = def.delete_me(&mut lines).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "At least one bend line must be defined");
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
            Some("FOLD_INVALID_ANGLE")
        );
        assert_eq!(
            fold_angle_check(pi, false, DEFAULT_RESABS),
            Some("FOLD_INVALID_ANGLE")
        );
        assert_eq!(
            fold_angle_check(-pi, false, DEFAULT_RESABS),
            Some("FOLD_INVALID_ANGLE")
        );
        assert_eq!(
            fold_angle_check(f64::NAN, false, DEFAULT_RESABS),
            Some("FOLD_INVALID_ANGLE")
        );
        // Below the resabs floor (default 1e-6).
        assert_eq!(
            fold_angle_check(1e-7, false, DEFAULT_RESABS),
            Some("FOLD_INVALID_ANGLE")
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
            Some("FOLD_INVALID_ANGLE_LEGACY")
        );
        assert_eq!(
            fold_angle_check(-1e-7, true, DEFAULT_RESABS),
            Some("FOLD_INVALID_ANGLE_LEGACY")
        );
        assert_eq!(
            fold_angle_check(pi, true, DEFAULT_RESABS),
            Some("FOLD_INVALID_ANGLE_LEGACY")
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
            Some(failure::FOLD_INVALID_ANGLE)
        );
        values.bend_angles = vec![-std::f64::consts::FRAC_PI_2];

        // The legacy rule applies when the stored version is 3 or less.
        values.compute_version = Some(3);
        values.bend_angles = vec![-1.0];
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::FOLD_INVALID_ANGLE_LEGACY)
        );
        values.compute_version = Some(4);
        assert_eq!(fold_validate_inputs(&values), None);

        // K factor: below 0 or above 1 fails; both bounds pass; NaN passes.
        values.k_factor = -0.1;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::FOLD_INVALID_K_FACTOR)
        );
        values.k_factor = 1.5;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::FOLD_INVALID_K_FACTOR)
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
            Some(failure::FOLD_INVALID_RADIUS)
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
            Some(failure::INVALID_BENDRELIEF_WIDTH)
        );
        values.relief_width = 1e-5;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::INVALID_BENDRELIEF_DEPTH)
        );
        // The fold depth bound is 1e-5 (stricter than the edge flange's ≥ 0).
        values.relief_depth = 5e-6;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::INVALID_BENDRELIEF_DEPTH)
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
            Some(failure::INVALID_ROUND_BENDRELIEF_DEPTH)
        );
        values.relief_depth = 0.001;
        assert_eq!(fold_validate_inputs(&values), None);

        // Corner relief: isUseCornerRelief with Round/Square needs size ≥ 1e-5.
        values.relief_shape = BendReliefShapes::Tear;
        values.two_bend_shape = TwoBendReliefShapes::Square;
        values.two_bend_size = 0.0;
        assert_eq!(
            fold_validate_inputs(&values),
            Some(failure::INVALID_CORNERRELIEF_SIZE)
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
}
