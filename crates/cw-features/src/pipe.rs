// Copyright 2026 OpenCADD
// SPDX-License-Identifier: Apache-2.0
//
// Pipe features (M-Z §7) — the model layer of the API surface: the pipe input
// factory and members (§7.1), the settled state a committed PipeFeature stores
// (§7.3) and the feature readback surface (the §7.4 member tables).
//
// Modelled exactly from the ground truth:
//
// - §7.1 (collection): `item`, `itemByName`, `count`, `createInput(path,
//   operation)`, `add(input)` — `add` takes the PipeFeatureInput object (the
//   official Autodesk help and the community scripts confirm
//   `pipes.add(pipeInput)`; the earlier draft assumption
//   `add(participantBodies, path)` is wrong).
// - §7.1 (input): `operation` (from createInput, any of the 5 values); `path`
//   (open or closed); `sectionType` (Circular default — the constructor
//   zero-inits the field the getter reads; CF-62); `sectionSize` (ValueInput
//   length, 1 cm default, §10.2 positive contract); `isHollow` (false default;
//   true → the section-thickness setter runs with 0.1, replacing any earlier
//   thickness; false clears the flag only); `sectionThickness` (the
//   constructor stores 0.0 while isHollow stays false; the setter rejects null
//   with code 3 and marks the pipe hollow, no range check at set time);
//   `creationOccurrence` / `targetBaseFeature` (null defaults);
//   `distanceOne` (unitless fraction, 1.0 default; open path: 0..1 of the
//   path length; closed: at most 1 − distanceTwo); `distanceTwo` (the
//   constructor stores 0.0; the open-path getter is header-stated null, not
//   traced — CF-63; set distanceOne first; open path: get null / set ignored;
//   closed: the reverse way around, at most 1 − distanceOne);
//   `participantBodies` (all intersected bodies by default, for cut and
//   intersect; §7.1 says it may be null before enough is defined — the §22.1
//   fixtures (items 42/51) measured zero participants for the unset and the
//   empty list alike and identical cuts, so the model stores a plain vector;
//   the exact "enough defined" trigger is unsettled — CF-64).
// - §7.1 (feature): `operation` RW; `path` RW (needs rollTo; null when
//   non-parametric); `distanceOne`/`distanceTwo` ModelParameter (distanceTwo
//   null for an open path; both null when non-parametric); `sectionType` RW;
//   `sectionSize` ModelParameter; `isHollow` RW; `sectionThickness` (null when
//   not hollow); `setThickness(ValueInput) -> bool` (also makes the pipe
//   hollow); `startFaces`/`endFaces`/`sideFaces` BRepFaces — even a physically
//   capped solid can return empty collections (§22.1 item 39 resolved: the
//   3/4/5 polyline pipe had five physical faces and all three collections
//   counted zero; the model exposes empty collections); `participantBodies`
//   RW (needs rollTo).
// - §21.1d (gating): exactly six PipeFeature members run the rollTo gate —
//   `isHollow`, `operation`, `participantBodies`, `path`, `sectionType` and
//   `setThickness`. The preamble states a member of the area that
//   is not listed runs no roll-back check, and ModelParameter edits are not
//   gated: the four numeric members are read-only ModelParameter handles here.
// - §21.2: the pipe feature is a profile-based feature; the pipe request is
//   built on the sweep request base (the compute layer's business, scope
//   item 6).
// - l.138: the shared target-base-feature check runs at
//   `add`: the target must be a BaseFeature (code 3 otherwise) and must be
//   active/in-edit (code 3 otherwise). The edit state itself is not modelled
//   at this layer (the extrude_add.rs precedent): a live base-feature target
//   is accepted.
//
// Settled behavioural facts the model implements (all cited above):
//
// 1. Section types: Circular=0, Square=1, Triangular=2 (§7.1). The sectionSize
//    measures a square side or an equilateral triangle altitude (§22.1); a
//    circular pipe needs one radius, square/triangular one side length (§10.2).
// 2. The input's `sectionType` setter rejects values outside the enum with code
//    3; the feature's gated setter runs the gate first, then the
//    enum range (the §21.1d order).
// 3. The input's `sectionThickness` setter rejects null with code 3;
//    any non-null value (no range check at set time) is stored and sets
//    isHollow = true.
// 4. The distance bounds (§7.5's stated contracts) are enforced at set time
//    with code 3 (model-layer choice: the trace does not record whether the
//    check runs at the setter or at compute; a differential pin catches the
//    difference).
// 5. Gates: the six §21.1d members. The `path` and `participantBodies` getters
//    are gated too — §7.1 attaches "needs rollTo" to the properties, the
//    boundary-fill lane gates a reader when its property table marks the gate;
//    the other readers (operation, sectionType, isHollow) carry no rollTo mark
//    and read through as plain Option values.
//
// Divergences from the original (deliberate, recorded):
//
// - The default-name key: Pipe is not in §23.3's table; the model follows the
//   Revolve precedent (provisional key + UNCERTAIN item): CF-65.
// - The feature-side ModelParameter roles (DistanceOne, DistanceTwo,
//   SectionSize, SectionThickness) are provisional — §7.1 does not state the
//   role names and `initial_parameter_roles` has no settled entry for Pipe:
//   CF-69. The unitless distance fractions fall back to the registry's
//   default length unit until the roles settle.
// - `setThickness` returns bool in the API; the model returns Result (the
//   gate throws), the bool's false case is untraced.
// - The open-path `distanceTwo` null readback is modelled as a null readback
//   while the constructor's stored 0.0 stays in the state (the stored value
//   for an open path is unconfirmed: CF-63).

use crate::assembly::OccurrenceId;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::extrude::{FeatureOperations, value_text};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::Path;
use crate::parameter::{ModelParameter, ParamId};
use cw_topology::{BodyId, FaceId};

// ---------------------------------------------------------------------------
// The section types (§7.1)
// ---------------------------------------------------------------------------

/// The pipe section types (§7.1): Circular=0, Square=1, Triangular=2.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum PipeSectionTypes {
    /// Circular (the default: the constructor zero-inits the field the getter
    /// reads — confirmed by a pin test, CF-62).
    #[default]
    Circular = 0,
    /// Square.
    Square = 1,
    /// Triangular.
    Triangular = 2,
}

impl PipeSectionTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range (0..=2) gives
    /// `None` (the setters fail with code 3 outside the range, §7.1).
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Circular),
            1 => Some(Self::Square),
            2 => Some(Self::Triangular),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// The pipe input (§7.1)
// ---------------------------------------------------------------------------

/// The pipe feature input (§7.1): the factory is
/// [`PipeFeatures::create_input`]; [`add_pipe`] commits it.
///
/// Defaults (all settled, §7.1): operation from createInput; sectionType
/// Circular (CF-62); sectionSize 1.0 (1 cm); isHollow false; sectionThickness
/// 0.0 stored while isHollow stays false; distanceOne 1.0; distanceTwo 0.0
/// stored; participantBodies empty (unset and empty are alike per §22.1,
/// CF-64); creationOccurrence/targetBaseFeature null.
#[derive(Clone, Debug)]
pub struct PipeFeatureInput {
    operation: FeatureOperations,
    path: Path,
    section_type: PipeSectionTypes,
    section_size: ValueInput,
    is_hollow: bool,
    section_thickness: ValueInput,
    creation_occurrence: Option<OccurrenceId>,
    target_base_feature: Option<FeatureId>,
    distance_one: ValueInput,
    distance_two: ValueInput,
    participant_bodies: Vec<BodyId>,
}

impl Default for PipeFeatureInput {
    fn default() -> Self {
        Self {
            operation: FeatureOperations::default(),
            path: Path::new(),
            section_type: PipeSectionTypes::default(),
            section_size: ValueInput::Real(1.0),
            is_hollow: false,
            section_thickness: ValueInput::Real(0.0),
            creation_occurrence: None,
            target_base_feature: None,
            distance_one: ValueInput::Real(1.0),
            distance_two: ValueInput::Real(0.0),
            participant_bodies: Vec::new(),
        }
    }
}

impl PipeFeatureInput {
    /// A fresh input (the defaults above).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `operation` (§7.1): from createInput, any of the 5 values.
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// Sets the operation.
    pub const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation;
    }

    /// `path` (§7.1, §6.1): open or closed.
    #[must_use]
    pub const fn path(&self) -> &Path {
        &self.path
    }

    /// Sets the path.
    pub fn set_path(&mut self, path: Path) {
        self.path = path;
    }

    /// `sectionType` (§7.1, §7.2): Circular/Square/Triangular.
    #[must_use]
    pub const fn section_type(&self) -> PipeSectionTypes {
        self.section_type
    }

    /// Sets the section type.
    pub const fn set_section_type(&mut self, section_type: PipeSectionTypes) {
        self.section_type = section_type;
    }

    /// `sectionType` from the raw API integer (the input setter): a
    /// value outside the enum fails with code 3.
    pub fn set_section_type_raw(&mut self, section_type: i32) -> Result<(), FeatureError> {
        match PipeSectionTypes::from_api_value(section_type) {
            Some(section_type) => {
                self.section_type = section_type;
                Ok(())
            }
            None => Err(FeatureError::EnumOutOfRange("sectionType")),
        }
    }

    /// `sectionSize` (§7.1, §7.2, §10.2): one radius (circular) or one side
    /// length (square/triangular); default 1.0 (1 cm).
    #[must_use]
    pub fn section_size(&self) -> &ValueInput {
        &self.section_size
    }

    /// Sets the section size; a non-positive real fails with code 3 (§10.2's
    /// "positive value" contract, enforced at set time — the trace does not
    /// record where the check runs).
    pub fn set_section_size(&mut self, size: ValueInput) -> Result<(), FeatureError> {
        if let Some(v) = size.as_real()
            && v.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater)
        {
            return Err(FeatureError::InvalidArgument("sectionSize"));
        }
        self.section_size = size;
        Ok(())
    }

    /// `isHollow` (§7.1): default false.
    #[must_use]
    pub const fn is_hollow(&self) -> bool {
        self.is_hollow
    }

    /// `setIsHollow(bool)` (§7.1): true → hollow — the setter calls the
    /// section-thickness setter with 0.1 (0.1 cm), replacing any thickness set
    /// before. False → clears the flag only (the stored thickness stays).
    pub fn set_is_hollow(&mut self, hollow: bool) {
        if hollow {
            // The reference setter calls the thickness setter
            // with 0.1 after setting the flag.
            self.section_thickness = ValueInput::Real(0.1);
            self.is_hollow = true;
        } else {
            self.is_hollow = false;
        }
    }

    /// `sectionThickness` (§7.1, §7.3): the explicit setter SweepFeatureInput
    /// does not have (§7.3). The constructor stores 0.0 while isHollow stays
    /// false. Null fails with code 3; any non-null value (no range check at
    /// set time) is stored and sets isHollow = true.
    #[must_use]
    pub fn section_thickness(&self) -> &ValueInput {
        &self.section_thickness
    }

    /// Sets the section thickness; null fails with code 3 (§7.1), a value is
    /// stored and marks the pipe hollow.
    pub fn set_section_thickness(
        &mut self,
        thickness: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let Some(thickness) = thickness else {
            return Err(FeatureError::NullArgument("sectionThickness"));
        };
        self.section_thickness = thickness;
        self.is_hollow = true;
        Ok(())
    }

    /// `creationOccurrence` (§7.1): null by default.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// Sets the creation occurrence; returns false when the value is rejected
    /// (the boundary-fill pattern: the setter discards nothing here — the
    /// input has no derived cells).
    pub fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) -> bool {
        self.creation_occurrence = occurrence;
        true
    }

    /// `targetBaseFeature` (§7.1): null by default. The `add` path checks it
    /// (l.138): it must be a BaseFeature (code 3 otherwise); the edit state
    /// itself is not modelled at this layer.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// Sets the target base feature.
    pub fn set_target_base_feature(&mut self, feature: Option<FeatureId>) {
        self.target_base_feature = feature;
    }

    /// `distanceOne` (§7.1, §7.5): the unitless travel fraction; default 1.0.
    #[must_use]
    pub fn distance_one(&self) -> &ValueInput {
        &self.distance_one
    }

    /// Sets distance one (§7.5): on an open path the fraction of the path
    /// length, 0 to 1; on a closed path at most 1 − distanceTwo (the bound is
    /// enforced at set time, code 3 — the trace does not record whether the
    /// check runs here or at compute).
    pub fn set_distance_one(&mut self, distance: ValueInput) -> Result<(), FeatureError> {
        if let Some(v) = distance.as_real() {
            if !(0.0..=1.0).contains(&v) {
                return Err(FeatureError::InvalidArgument("distanceOne"));
            }
            if self.path.is_closed() {
                let two = self.distance_two.as_real().unwrap_or(0.0);
                if v > 1.0 - two {
                    return Err(FeatureError::InvalidArgument("distanceOne"));
                }
            }
        }
        self.distance_one = distance;
        Ok(())
    }

    /// `distanceTwo` (§7.1, §7.5): closed paths only. The open-path getter is
    /// null (CF-63); the closed value goes the reverse way around, at most
    /// 1 − distanceOne. Set distanceOne first (§7.5's stated order).
    #[must_use]
    pub fn distance_two(&self) -> &ValueInput {
        &self.distance_two
    }

    /// Sets distance two (§7.5): an open path ignores the set (the getter
    /// stays null); a closed path stores a value in [0, 1 − distanceOne],
    /// code 3 outside (enforced at set time, as for distanceOne).
    pub fn set_distance_two(&mut self, distance: ValueInput) -> Result<(), FeatureError> {
        if !self.path.is_closed() {
            // "Open path: get returns null and set is ignored" (§7.1).
            return Ok(());
        }
        if let Some(v) = distance.as_real() {
            let one = self.distance_one.as_real().unwrap_or(1.0);
            if !(0.0..=(1.0 - one)).contains(&v) {
                return Err(FeatureError::InvalidArgument("distanceTwo"));
            }
        }
        self.distance_two = distance;
        Ok(())
    }

    /// `participantBodies` (§7.1): the bodies the pipe intersects or subtracts
    /// (for cut and intersect); default: every intersected body — unset and
    /// empty are alike per the §22.1 fixtures (items 42/51; the "enough
    /// defined" null trigger is unsettled, CF-64).
    #[must_use]
    pub fn participant_bodies(&self) -> &[BodyId] {
        &self.participant_bodies
    }

    /// Sets the participant bodies.
    pub fn set_participant_bodies(&mut self, bodies: Vec<BodyId>) {
        self.participant_bodies = bodies;
    }
}

// ---------------------------------------------------------------------------
// The committed state (§7.3)
// ---------------------------------------------------------------------------

/// The settled pipe state the committed feature stores (§7.3): the RW members
/// (operation, path, sectionType, isHollow, participantBodies) plus the four
/// ModelParameter handles (distanceOne, distanceTwo, sectionSize,
/// sectionThickness — read-only on the feature, §7.1).
#[derive(Clone, Debug)]
pub struct PipeState {
    operation: FeatureOperations,
    path: Path,
    section_type: PipeSectionTypes,
    is_hollow: bool,
    participant_bodies: Vec<BodyId>,
    distance_one: ParamId,
    distance_two: ParamId,
    section_size: ParamId,
    section_thickness: ParamId,
}

impl PipeState {
    /// The state captured from the input at add; the four parameter ids follow
    /// [`PIPE_ROLES`]' order (the provisional roles, CF-69).
    pub(crate) fn new(input: &PipeFeatureInput, param_ids: &[ParamId; 4]) -> Self {
        Self {
            operation: input.operation,
            path: input.path.clone(),
            section_type: input.section_type,
            is_hollow: input.is_hollow,
            participant_bodies: input.participant_bodies.clone(),
            distance_one: param_ids[0],
            distance_two: param_ids[1],
            section_size: param_ids[2],
            section_thickness: param_ids[3],
        }
    }

    /// `operation` (§7.1).
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// Sets the operation (the gated feature setter).
    pub const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation;
    }

    /// `path` (§7.1, §6.1): the input path (the read-back geometry can include
    /// trimmed curves — the compute layer's job).
    #[must_use]
    pub const fn path(&self) -> &Path {
        &self.path
    }

    /// Sets the path (the gated feature setter).
    pub fn set_path(&mut self, path: Path) {
        self.path = path;
    }

    /// `sectionType` (§7.1, §7.2).
    #[must_use]
    pub const fn section_type(&self) -> PipeSectionTypes {
        self.section_type
    }

    /// Sets the section type (the gated feature setter).
    pub const fn set_section_type(&mut self, section_type: PipeSectionTypes) {
        self.section_type = section_type;
    }

    /// `isHollow` (§7.1).
    #[must_use]
    pub const fn is_hollow(&self) -> bool {
        self.is_hollow
    }

    /// Sets the hollow flag (the gated feature setter; the thickness write is
    /// the caller's — the flag alone is the "false clears the flag" case).
    pub const fn set_is_hollow(&mut self, is_hollow: bool) {
        self.is_hollow = is_hollow;
    }

    /// `participantBodies` (§7.1).
    #[must_use]
    pub fn participant_bodies(&self) -> &[BodyId] {
        &self.participant_bodies
    }

    /// Sets the participant bodies (the gated feature setter).
    pub fn set_participant_bodies(&mut self, bodies: Vec<BodyId>) {
        self.participant_bodies = bodies;
    }

    /// The distanceOne parameter (read-only ModelParameter handle).
    #[must_use]
    pub const fn distance_one(&self) -> ParamId {
        self.distance_one
    }

    /// The distanceTwo parameter (null for an open path on the readback).
    #[must_use]
    pub const fn distance_two(&self) -> ParamId {
        self.distance_two
    }

    /// The sectionSize parameter (read-only ModelParameter handle).
    #[must_use]
    pub const fn section_size(&self) -> ParamId {
        self.section_size
    }

    /// The sectionThickness parameter (null when not hollow on the readback).
    #[must_use]
    pub const fn section_thickness(&self) -> ParamId {
        self.section_thickness
    }
}

/// The pipe's initial parameter roles. The §7.1 table does not state the role
/// names and `initial_parameter_roles` has no settled Pipe entry: the roles
/// below are provisional (UNCERTAIN.md CF-69), in the member-index order
/// (distanceOne 95, distanceTwo 96, sectionSize 99, sectionThickness 102).
pub(crate) const PIPE_ROLES: &[&str] = &[
    "DistanceOne",
    "DistanceTwo",
    "SectionSize",
    "SectionThickness",
];

// ---------------------------------------------------------------------------
// The feature surface (§7.1, §7.4)
// ---------------------------------------------------------------------------

/// The feature-side pipe handle (§7.1): the RW members through their gated
/// setters, the four numeric members as read-only ModelParameter handles, the
/// faces collections empty (§22.1 item 39).
#[derive(Clone, Copy, Debug)]
pub struct PipeFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> PipeFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    /// The base [`Feature`] record, when the feature is live.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.feature)
    }

    fn state(&self) -> Result<&'a PipeState, FeatureError> {
        self.comp
            .pipe_state(self.feature)
            .ok_or(FeatureError::EmptySlot)
    }

    /// `operation()` (§7.1): the read path is ungated — §21.1d lists the
    /// operation setter and §7.1 leaves the getter without a rollTo mark.
    /// Null when non-parametric (no stored state).
    #[must_use]
    pub fn operation(&self) -> Option<FeatureOperations> {
        self.state().ok().map(PipeState::operation)
    }

    /// `path()` (§7.1): gated ("needs rollTo") — code 3 when the marker is not
    /// immediately before the feature. Null when non-parametric (EmptySlot).
    pub fn path(&self) -> Result<&'a Path, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.path())
    }

    /// `sectionType()` (§7.1, §7.2): the read path is ungated (as `operation`).
    #[must_use]
    pub fn section_type(&self) -> Option<PipeSectionTypes> {
        self.state().ok().map(PipeState::section_type)
    }

    /// `isHollow()` (§7.1): the read path is ungated (as `operation`).
    #[must_use]
    pub fn is_hollow(&self) -> Option<bool> {
        self.state().ok().map(PipeState::is_hollow)
    }

    /// `participantBodies()` (§7.1): gated ("needs rollTo") — code 3 when the
    /// marker is not immediately before the feature.
    pub fn participant_bodies(&self) -> Result<&'a [BodyId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.participant_bodies())
    }

    /// `distanceOne()` (§7.1): the read-only ModelParameter handle; null when
    /// non-parametric.
    #[must_use]
    pub fn distance_one(&self) -> Option<&'a ModelParameter> {
        let pid = self.state().ok()?.distance_one();
        self.comp.param(pid)
    }

    /// `distanceTwo()` (§7.1, §7.5): null for an open path (CF-63) and when
    /// non-parametric.
    #[must_use]
    pub fn distance_two(&self) -> Option<&'a ModelParameter> {
        let state = self.state().ok()?;
        if !state.path().is_closed() {
            return None;
        }
        self.comp.param(state.distance_two())
    }

    /// `sectionSize()` (§7.1): the read-only ModelParameter handle; null when
    /// non-parametric.
    #[must_use]
    pub fn section_size(&self) -> Option<&'a ModelParameter> {
        let pid = self.state().ok()?.section_size();
        self.comp.param(pid)
    }

    /// `sectionThickness()` (§7.1): null when not hollow; null when
    /// non-parametric.
    #[must_use]
    pub fn section_thickness(&self) -> Option<&'a ModelParameter> {
        let state = self.state().ok()?;
        if !state.is_hollow() {
            return None;
        }
        self.comp.param(state.section_thickness())
    }

    /// `startFaces()` (§7.1): empty — even a physically capped solid can
    /// return empty collections (§22.1 item 39, RESOLVED: the model carries no
    /// geometry, so the collection is always empty).
    #[must_use]
    pub fn start_faces(&self) -> Vec<FaceId> {
        Vec::new()
    }

    /// `endFaces()` (§7.1): empty (§22.1 item 39).
    #[must_use]
    pub fn end_faces(&self) -> Vec<FaceId> {
        Vec::new()
    }

    /// `sideFaces()` (§7.1): empty (§22.1 item 39).
    #[must_use]
    pub fn side_faces(&self) -> Vec<FaceId> {
        Vec::new()
    }
}

// ---------------------------------------------------------------------------
// Gated feature edits (§21.1d: exactly the six listed members)
// ---------------------------------------------------------------------------

impl<'a> PipeFeature<'a> {
    /// `operation(value)` (§7.1): gated (the failure-site list, §21.1d).
    pub fn set_operation(
        comp: &mut Component,
        feature: FeatureId,
        operation: FeatureOperations,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.pipe_state_mut(feature) {
            state.set_operation(operation);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `operation(value)` from the raw API integer: the gate runs first (code 3
    /// when not rolled back), then the enum range check (code 3 outside 0..=4,
    /// §21.1d lists the raw-integer implementation).
    pub fn set_operation_raw(
        comp: &mut Component,
        feature: FeatureId,
        operation: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        match FeatureOperations::from_api_value(operation) {
            Some(operation) => {
                if let Some(state) = comp.pipe_state_mut(feature) {
                    state.set_operation(operation);
                }
                mark_recompute(comp, feature);
                Ok(())
            }
            None => Err(FeatureError::EnumOutOfRange("operation")),
        }
    }

    /// `path(value)` (§7.1): gated ("needs rollTo"; §21.1d).
    pub fn set_path(
        comp: &mut Component,
        feature: FeatureId,
        path: Path,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.pipe_state_mut(feature) {
            state.set_path(path);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `sectionType(value)` (§7.1, §7.2): gated (§21.1d).
    pub fn set_section_type(
        comp: &mut Component,
        feature: FeatureId,
        section_type: PipeSectionTypes,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.pipe_state_mut(feature) {
            state.set_section_type(section_type);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `sectionType(value)` from the raw API integer: the gate runs first,
    /// then the enum range check (code 3 outside 0..=2, §7.1).
    pub fn set_section_type_raw(
        comp: &mut Component,
        feature: FeatureId,
        section_type: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        match PipeSectionTypes::from_api_value(section_type) {
            Some(section_type) => {
                if let Some(state) = comp.pipe_state_mut(feature) {
                    state.set_section_type(section_type);
                }
                mark_recompute(comp, feature);
                Ok(())
            }
            None => Err(FeatureError::EnumOutOfRange("sectionType")),
        }
    }

    /// `isHollow(value)` (§7.1): gated (§21.1d). True → the section thickness
    /// setter runs with 0.1 (replacing any earlier thickness) and the pipe
    /// becomes hollow; false → clears the flag only (the stored thickness
    /// stays — the parameter keeps its expression).
    pub fn set_is_hollow(
        comp: &mut Component,
        feature: FeatureId,
        hollow: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.pipe_state_mut(feature) {
            if hollow {
                state.set_is_hollow(true);
            } else {
                state.set_is_hollow(false);
            }
        }
        if hollow
            && let Some(pid) = comp.pipe_state(feature).map(PipeState::section_thickness)
            && let Some(param) = comp.param_mut(pid)
        {
            param.set_expression(&value_text(&ValueInput::Real(0.1)));
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `participantBodies(value)` (§7.1): gated ("needs rollTo"; §21.1d).
    pub fn set_participant_bodies(
        comp: &mut Component,
        feature: FeatureId,
        bodies: Vec<BodyId>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        comp.check_body_inputs(&bodies)?;
        if let Some(state) = comp.pipe_state_mut(feature) {
            state.set_participant_bodies(bodies);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `setThickness(ValueInput)` (§7.1, §7.6): gated (§21.1d); also makes the
    /// pipe hollow (the state flag and the sectionThickness parameter move
    /// together). The API returns bool; the false case is untraced (the gate
    /// throws, so the model returns Result).
    pub fn set_thickness(
        comp: &mut Component,
        feature: FeatureId,
        thickness: ValueInput,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.pipe_state_mut(feature) {
            state.set_is_hollow(true);
        }
        if let Some(pid) = comp.pipe_state(feature).map(PipeState::section_thickness)
            && let Some(param) = comp.param_mut(pid)
        {
            param.set_expression(&value_text(&thickness));
        }
        mark_recompute(comp, feature);
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// The collection (§7.1)
// ---------------------------------------------------------------------------

/// The `PipeFeatures` collection view (§7.1): item, itemByName, count,
/// createInput, add.
#[derive(Clone, Copy, Debug)]
pub struct PipeFeatures<'a> {
    comp: &'a Component,
}

impl<'a> PipeFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The pipe features in creation order (§7.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Pipe)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<PipeFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(PipeFeature::new(self.comp, id))
    }

    /// `count`: the live pipe features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: the live pipe with the name, when there is one.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<PipeFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(PipeFeature::new(self.comp, id))
    }

    /// §7.1 `createInput(path, operation)`: the input with the path and the
    /// operation stored.
    #[must_use]
    pub fn create_input(path: Path, operation: FeatureOperations) -> PipeFeatureInput {
        let mut input = PipeFeatureInput::new();
        input.path = path;
        input.operation = operation;
        input
    }

    /// §7.1 `add(input)`: commits the input (the official API takes the
    /// PipeFeatureInput object — `pipes.add(pipeInput)`).
    pub fn add(
        comp: &mut Component,
        input: &mut PipeFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_pipe(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§7.1)
// ---------------------------------------------------------------------------

/// §7.1 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
pub fn add_pipe(
    comp: &mut Component,
    input: &mut PipeFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_pipe(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation checks and the feature creation (§7.1): the targetBaseFeature
/// check (l.138 — code 3 when the target is not a base feature; the edit state
/// itself is not modelled at this layer, the extrude_add.rs precedent), then
/// the four ModelParameters in [`PIPE_ROLES`] order with the settled
/// expressions, then the state on parametric designs only (§7.3's state
/// pattern).
fn create_pipe(
    comp: &mut Component,
    input: &mut PipeFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The target base feature (l.138): code 3 when it is not a base feature.
    if let Some(target) = input.target_base_feature {
        let ok = comp
            .feature(target)
            .is_some_and(|f| f.class() == FeatureClass::BaseFeature);
        if !ok {
            return Err(FeatureError::InvalidArgument(
                "targetBaseFeature is not a base feature in edit state",
            ));
        }
    }
    // §3.5: a participant body an active Remove has removed is absent
    // (code 3).
    comp.check_body_inputs(&input.participant_bodies)?;
    // §3.5: a creation occurrence an active Remove has removed is absent
    // (code 3).
    comp.check_occurrence_inputs(&input.creation_occurrence)?;

    // The four ModelParameters in the provisional PIPE_ROLES order (CF-69);
    // the settled expressions overwrite the "0" placeholders (§24.6).
    let id = comp.add_feature_with_roles(FeatureClass::Pipe, PIPE_ROLES);
    let param_ids: Vec<ParamId> = match comp.feature(id) {
        Some(f) => f.parameters().to_vec(),
        None => {
            return Err(FeatureError::InternalValidation(
                "the fresh pipe feature is not live",
            ));
        }
    };
    if param_ids.len() != PIPE_ROLES.len() {
        return Err(FeatureError::InternalValidation(
            "the fresh pipe feature did not allocate its parameters",
        ));
    }
    let param_ids = [param_ids[0], param_ids[1], param_ids[2], param_ids[3]];
    write_expr(comp, param_ids[0], &value_text(input.distance_one()));
    write_expr(comp, param_ids[1], &value_text(input.distance_two()));
    write_expr(comp, param_ids[2], &value_text(input.section_size()));
    write_expr(comp, param_ids[3], &value_text(input.section_thickness()));

    // The state is stored on parametric designs only (§7.3's state pattern):
    // a direct feature has no timeline object, so its readbacks return null.
    if comp.is_parametric_component() {
        let state = PipeState::new(input, &param_ids);
        comp.set_pipe_state(id, state);
    }

    Ok(id)
}

/// Overwrites one parameter's expression with the settled text.
fn write_expr(comp: &mut Component, pid: ParamId, text: &str) {
    if let Some(param) = comp.param_mut(pid) {
        param.set_expression(text);
    }
}

fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;
    use crate::error::FeatureErrorCode;
    use crate::loft::{Path, PathEntity, SketchCurveId};

    fn body(i: u32) -> BodyId {
        BodyId::new(i)
    }

    fn sketch_curve(i: u64) -> PathEntity {
        PathEntity::SketchCurve(SketchCurveId(ComponentId::NULL, i))
    }

    fn open_path() -> Path {
        Path::from_entities(vec![sketch_curve(3), sketch_curve(4)])
    }

    fn closed_path() -> Path {
        Path::from_entities_closed(vec![sketch_curve(3), sketch_curve(4)], true)
    }

    #[test]
    fn defaults_match_7_1() {
        let i = PipeFeatureInput::new();
        assert_eq!(i.section_type(), PipeSectionTypes::Circular);
        assert_eq!(i.section_size().as_real(), Some(1.0));
        assert!(!i.is_hollow());
        assert_eq!(i.section_thickness().as_real(), Some(0.0));
        assert_eq!(i.distance_one().as_real(), Some(1.0));
        assert_eq!(i.distance_two().as_real(), Some(0.0));
        assert!(i.participant_bodies().is_empty());
        assert!(i.path().is_empty());
        assert_eq!(i.creation_occurrence(), None);
        assert_eq!(i.target_base_feature(), None);
    }

    #[test]
    fn create_input_stores_path_and_operation() {
        // §7.1: createInput(path, operation) — the official API's factory.
        let path = open_path();
        let input =
            PipeFeatures::create_input(path.clone(), FeatureOperations::CutFeatureOperation);
        assert_eq!(input.path(), &path);
        assert_eq!(input.operation(), FeatureOperations::CutFeatureOperation);
    }

    #[test]
    fn add_defaults_name_and_collection() {
        let mut comp = Component::new();
        let mut input = PipeFeatureInput::new();
        input.set_path(open_path());
        let id = add_pipe(&mut comp, &mut input).unwrap();
        // The per-class running number (§23.3 pattern; the display value is the
        // class default_name "Pipe").
        assert_eq!(comp.feature(id).unwrap().name(), "Pipe1");
        let pipes = PipeFeatures::new(&comp);
        assert_eq!(pipes.count(), 1);
        assert_eq!(pipes.item(0).unwrap().id(), id);
        assert!(pipes.item(1).is_err());
        assert_eq!(pipes.item_by_name("Pipe1").map(|f| f.id()).unwrap(), id);
        assert!(pipes.item_by_name("Pipe2").is_none());
    }

    #[test]
    fn section_type_setter_rejects_out_of_enum() {
        // §7.1: the input setter rejects values outside the enum
        // with code 3.
        let mut i = PipeFeatureInput::new();
        i.set_section_type_raw(2).unwrap();
        assert_eq!(i.section_type(), PipeSectionTypes::Triangular);
        let err = i.set_section_type_raw(3).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(i.section_type(), PipeSectionTypes::Triangular);

        // The feature's gated raw setter runs the gate first (§21.1d).
        let mut comp = Component::new();
        let mut input = PipeFeatureInput::new();
        let id = add_pipe(&mut comp, &mut input).unwrap();
        let err = PipeFeature::set_section_type_raw(&mut comp, id, 1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        PipeFeature::set_section_type_raw(&mut comp, id, 1).unwrap();
        assert_eq!(
            PipeFeatures::new(&comp).item(0).unwrap().section_type(),
            Some(PipeSectionTypes::Square)
        );
        let err = PipeFeature::set_section_type_raw(&mut comp, id, 5).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn section_size_positive_10_2() {
        let mut i = PipeFeatureInput::new();
        i.set_section_size(ValueInput::Real(2.0)).unwrap();
        assert_eq!(i.section_size().as_real(), Some(2.0));
        assert!(i.set_section_size(ValueInput::Real(0.0)).is_err());
        assert!(i.set_section_size(ValueInput::Real(-1.0)).is_err());
        // An expression bypasses the set-time real check.
        i.set_section_size(ValueInput::Expression("2*cm".into()))
            .unwrap();
    }

    #[test]
    fn is_hollow_setter_replaces_thickness_7_1() {
        let mut i = PipeFeatureInput::new();
        i.set_section_thickness(Some(ValueInput::Real(0.5)))
            .unwrap();
        assert!(i.is_hollow());
        assert_eq!(i.section_thickness().as_real(), Some(0.5));
        // set isHollow(true) replaces the thickness with 0.1 (§7.1).
        i.set_is_hollow(true);
        assert_eq!(i.section_thickness().as_real(), Some(0.1));
        // false clears the flag only (the thickness stays).
        i.set_is_hollow(false);
        assert!(!i.is_hollow());
        assert_eq!(i.section_thickness().as_real(), Some(0.1));

        // The feature's gated setter moves the flag and the thickness
        // parameter together (§7.1, §21.1d).
        let mut comp = Component::new();
        let mut input = PipeFeatureInput::new();
        let id = add_pipe(&mut comp, &mut input).unwrap();
        let pipe = PipeFeatures::new(&comp).item(0).unwrap();
        assert!(!pipe.is_hollow().unwrap());
        // The thickness readback is null when not hollow (§7.1).
        assert!(pipe.section_thickness().is_none());
        // The setter is gated: the marker must sit immediately before the
        // feature (§21.1d).
        comp.roll_to(id).unwrap();
        PipeFeature::set_is_hollow(&mut comp, id, true).unwrap();
        let pipe = PipeFeatures::new(&comp).item(0).unwrap();
        assert!(pipe.is_hollow().unwrap());
        assert_eq!(pipe.section_thickness().unwrap().expression(), "0.1");
    }

    #[test]
    fn section_thickness_setter_null_code_3_and_marks_hollow() {
        let mut i = PipeFeatureInput::new();
        assert!(!i.is_hollow());
        let err = i.set_section_thickness(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(!i.is_hollow());
        i.set_section_thickness(Some(ValueInput::Real(0.2)))
            .unwrap();
        assert!(i.is_hollow());

        let mut comp = Component::new();
        let mut input = PipeFeatureInput::new();
        input
            .set_section_thickness(Some(ValueInput::Real(0.2)))
            .unwrap();
        let id = add_pipe(&mut comp, &mut input).unwrap();
        let pipe = PipeFeatures::new(&comp).item(0).unwrap();
        assert_eq!(pipe.id(), id);
        assert_eq!(pipe.section_thickness().unwrap().expression(), "0.2");
    }

    #[test]
    fn set_thickness_makes_hollow_7_6() {
        let mut comp = Component::new();
        let mut input = PipeFeatureInput::new();
        let id = add_pipe(&mut comp, &mut input).unwrap();
        // The gate runs first: no roll-back yet → code 3 (§21.1d).
        let err = PipeFeature::set_thickness(&mut comp, id, ValueInput::Real(0.3)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        PipeFeature::set_thickness(&mut comp, id, ValueInput::Real(0.3)).unwrap();
        let pipe = PipeFeatures::new(&comp).item(0).unwrap();
        assert!(pipe.is_hollow().unwrap());
        assert_eq!(pipe.section_thickness().unwrap().expression(), "0.3");
    }

    #[test]
    fn distance_rules_7_5() {
        let mut comp = Component::new();
        // Open path: distanceTwo reads null (§7.1, CF-63); the set is ignored.
        let mut i = PipeFeatureInput::new();
        i.set_path(open_path());
        assert!(i.set_distance_two(ValueInput::Real(0.5)).is_ok());
        assert_eq!(i.distance_two().as_real(), Some(0.0)); // ignored
        let id = add_pipe(&mut comp, &mut i).unwrap();
        let pipe = PipeFeatures::new(&comp).item(0).unwrap();
        assert_eq!(pipe.id(), id);
        assert!(pipe.distance_two().is_none());
        assert_eq!(pipe.distance_one().unwrap().expression(), "1");

        // Closed path: distanceTwo readable; the closed bounds hold (§7.5).
        let mut i2 = PipeFeatureInput::new();
        i2.set_path(closed_path());
        i2.set_distance_one(ValueInput::Real(0.6)).unwrap();
        i2.set_distance_two(ValueInput::Real(0.25)).unwrap();
        assert!(i2.set_distance_one(ValueInput::Real(0.9)).is_err()); // > 1 - 0.25
        let id2 = add_pipe(&mut comp, &mut i2).unwrap();
        let pipe2 = PipeFeatures::new(&comp).item(1).unwrap();
        assert_eq!(pipe2.id(), id2);
        assert!(pipe2.distance_two().is_some());
        assert_eq!(pipe2.distance_one().unwrap().expression(), "0.6");
        assert_eq!(pipe2.distance_two().unwrap().expression(), "0.25");
    }

    #[test]
    fn distance_setter_bounds_7_5() {
        let mut i = PipeFeatureInput::new();
        assert!(i.set_distance_one(ValueInput::Real(-0.5)).is_err());
        // Closed: distanceTwo must stay within [0, 1 - distanceOne].
        i.set_path(closed_path());
        i.set_distance_one(ValueInput::Real(0.6)).unwrap();
        assert!(i.set_distance_two(ValueInput::Real(-0.1)).is_err());
        assert!(i.set_distance_two(ValueInput::Real(0.4)).is_ok());
        assert!(i.set_distance_two(ValueInput::Real(0.5)).is_err());
    }

    #[test]
    fn target_base_feature_check_l_138() {
        let mut comp = Component::new();
        // A non-base target fails with code 3 (l.138; the edit state itself is
        // not modelled at this layer).
        let mut input = PipeFeatureInput::new();
        let other = comp.add_feature(FeatureClass::Extrude);
        input.set_target_base_feature(Some(other));
        let err = add_pipe(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // A live base-feature target is accepted.
        let base = comp.add_feature(FeatureClass::BaseFeature);
        let mut input = PipeFeatureInput::new();
        input.set_target_base_feature(Some(base));
        add_pipe(&mut comp, &mut input).unwrap();
    }

    #[test]
    fn model_parameter_handles_are_read_only() {
        // §7.1: the four numeric members are ModelParameter handles; editing
        // goes through the parameter (ungated, §21.1d preamble) — there is no
        // feature-side setter.
        let mut comp = Component::new();
        let mut input = PipeFeatureInput::new();
        input.set_path(closed_path());
        let id = add_pipe(&mut comp, &mut input).unwrap();
        {
            let pipe = PipeFeatures::new(&comp).item(0).unwrap();
            assert_eq!(pipe.distance_one().unwrap().role(), "DistanceOne");
            assert_eq!(pipe.section_size().unwrap().expression(), "1");
        }
        // The edit path is the parameter itself.
        let pid = comp.pipe_state(id).unwrap().distance_one();
        comp.set_parameter_expression(
            pid,
            "0.75",
            &cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram),
        )
        .unwrap();
        let pipe = PipeFeatures::new(&comp).item(0).unwrap();
        assert_eq!(pipe.distance_one().unwrap().expression(), "0.75");
    }

    #[test]
    fn non_parametric_has_null_readbacks() {
        // §7.1: distanceOne/distanceTwo null when non-parametric; the state is
        // stored on parametric designs only, so every readback is null.
        let mut comp = Component::new_direct();
        let mut input = PipeFeatureInput::new();
        input.set_path(open_path());
        let id = add_pipe(&mut comp, &mut input).unwrap();
        let pipe = PipeFeatures::new(&comp).item(0).unwrap();
        assert_eq!(pipe.id(), id);
        assert!(pipe.operation().is_none());
        assert!(pipe.section_type().is_none());
        assert!(pipe.is_hollow().is_none());
        assert!(pipe.distance_one().is_none());
        assert!(pipe.distance_two().is_none());
        assert!(pipe.section_size().is_none());
        assert!(pipe.section_thickness().is_none());
    }

    #[test]
    fn gated_setters_21_1d() {
        let mut comp = Component::new();
        let mut input = PipeFeatureInput::new();
        input.set_path(open_path());
        let id = add_pipe(&mut comp, &mut input).unwrap();
        // Without roll-back: every gated member fails with code 3 (§21.1d).
        let err =
            PipeFeature::set_operation(&mut comp, id, FeatureOperations::JoinFeatureOperation)
                .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(PipeFeature::set_path(&mut comp, id, closed_path()).is_err());
        assert!(PipeFeature::set_section_type(&mut comp, id, PipeSectionTypes::Square).is_err());
        assert!(PipeFeature::set_is_hollow(&mut comp, id, true).is_err());
        assert!(PipeFeature::set_participant_bodies(&mut comp, id, vec![body(1)]).is_err());
        assert!(PipeFeature::set_thickness(&mut comp, id, ValueInput::Real(0.2)).is_err());
        // The gated readers fail too ("needs rollTo", §7.1).
        assert!(PipeFeatures::new(&comp).item(0).unwrap().path().is_err());
        assert!(
            PipeFeatures::new(&comp)
                .item(0)
                .unwrap()
                .participant_bodies()
                .is_err()
        );

        // With roll-back: every gated edit lands.
        comp.roll_to(id).unwrap();
        PipeFeature::set_operation(&mut comp, id, FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        PipeFeature::set_path(&mut comp, id, closed_path()).unwrap();
        PipeFeature::set_section_type(&mut comp, id, PipeSectionTypes::Square).unwrap();
        PipeFeature::set_is_hollow(&mut comp, id, true).unwrap();
        PipeFeature::set_participant_bodies(&mut comp, id, vec![body(1), body(2)]).unwrap();
        PipeFeature::set_thickness(&mut comp, id, ValueInput::Real(0.2)).unwrap();
        let pipe = PipeFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            pipe.operation(),
            Some(FeatureOperations::NewBodyFeatureOperation)
        );
        assert!(pipe.path().unwrap().is_closed());
        assert_eq!(pipe.section_type(), Some(PipeSectionTypes::Square));
        assert!(pipe.is_hollow().unwrap());
        assert_eq!(pipe.participant_bodies().unwrap(), &[body(1), body(2)]);
    }

    #[test]
    fn faces_collections_are_empty_22_1() {
        // §22.1 item 39 (RESOLVED): the start/end/side collections count zero
        // even when the solid is physically capped.
        let mut comp = Component::new();
        let mut input = PipeFeatureInput::new();
        input.set_path(open_path());
        let id = add_pipe(&mut comp, &mut input).unwrap();
        let pipe = PipeFeatures::new(&comp).item(0).unwrap();
        assert_eq!(pipe.id(), id);
        assert!(pipe.start_faces().is_empty());
        assert!(pipe.end_faces().is_empty());
        assert!(pipe.side_faces().is_empty());
    }

    #[test]
    fn participant_bodies_unset_and_empty_are_alike_22_1() {
        // §22.1 items 42/51 (RESOLVED): unset and empty read alike (the
        // "enough defined" null trigger is unsettled, CF-64).
        let mut comp = Component::new();
        let mut i1 = PipeFeatureInput::new();
        i1.set_path(open_path());
        let id1 = add_pipe(&mut comp, &mut i1).unwrap();
        let mut i2 = PipeFeatureInput::new();
        i2.set_path(open_path());
        i2.set_participant_bodies(Vec::new());
        let id2 = add_pipe(&mut comp, &mut i2).unwrap();
        // The gated reader needs the marker immediately before each feature;
        // roll to one, read, roll to the other (the marker sits before one
        // node at a time).
        comp.roll_to(id1).unwrap();
        let bodies1 = PipeFeatures::new(&comp)
            .item(0)
            .unwrap()
            .participant_bodies()
            .unwrap()
            .to_vec();
        comp.roll_to(id2).unwrap();
        let bodies2 = PipeFeatures::new(&comp)
            .item(1)
            .unwrap()
            .participant_bodies()
            .unwrap()
            .to_vec();
        assert_eq!(bodies1, bodies2);
        assert!(bodies1.is_empty());
    }

    #[test]
    fn delete_me_clears_the_pipe_state() {
        let mut comp = Component::new();
        let mut input = PipeFeatureInput::new();
        input.set_path(open_path());
        let id = add_pipe(&mut comp, &mut input).unwrap();
        assert!(comp.delete_me(id).unwrap());
        assert!(comp.pipe_state(id).is_none());
    }

    #[test]
    fn a_participant_body_a_remove_has_removed_is_refused() {
        // §3.5: a participant body an active Remove has removed is absent
        // from the end of the Remove onward: add and the gated setter refuse
        // it (code 3); rolled back before the Remove it participates again.
        let mut comp = Component::new();
        let gone = BodyId::new(9);
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        let mut input = PipeFeatureInput::new();
        input.set_path(open_path());
        input.set_participant_bodies(vec![gone]);
        let err = add_pipe(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        let mut ok = PipeFeatureInput::new();
        ok.set_path(open_path());
        let id = add_pipe(&mut comp, &mut ok).unwrap();
        comp.roll_to(id).unwrap();
        let err = PipeFeature::set_participant_bodies(&mut comp, id, vec![gone]).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        assert!(add_pipe(&mut comp, &mut input).is_ok());
    }

    #[test]
    fn a_creation_occurrence_a_remove_has_removed_is_refused() {
        // §3.5: a creation occurrence an active Remove has removed is absent
        // from the end of the Remove onward, so add refuses it (code 3);
        // rolled back before the Remove it is a context again.
        let mut comp = Component::new();
        let occurrence = comp.allocate_occurrence();
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Occurrence(occurrence)),
        )
        .unwrap();
        let mut input = PipeFeatureInput::new();
        input.set_path(open_path());
        input.set_creation_occurrence(Some(occurrence));
        let err = add_pipe(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        assert!(add_pipe(&mut comp, &mut input).is_ok());
    }
}
