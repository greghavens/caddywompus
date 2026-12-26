// Copyright 2026 OpenCADD
// SPDX-License-Identifier: Apache-2.0
//
// Sweep features (M-Z §12) — the model layer of the API surface: the sweep
// input factory and members (§12.1), the state a committed SweepFeature
// stores and the feature readback surface.
//
// - Collection: `item`, `count`, `itemByName`, `add`; `createInput(profile,
//   path, operation)` — a path-only sweep; `createInputForSolid(solidBody,
//   path, operation)` — sweeps a solid tool body.
// - Profile: one Profile, one planar face, or a collection of co-planar
//   profiles and planar faces (the Profile form uses the extrude family's
//   `ProfileId`, the face form `FaceId`).
// - Four modes, decided by which inputs are set: path only; path + guide
//   rail; path + guide surfaces; solid body. The model stores the inputs.
// - Input defaults: distanceOne 1.0; distanceTwo 1.0 (it never changes by
//   itself, whatever the path); orientation Perpendicular; isSolid true;
//   guideRail null; isDirectionFlipped true; isChainSelection true;
//   profileScaling Scale; targetBaseFeature null; participantBodies empty
//   (unset and empty read the same); taperAngle 0; twistAngle 0; extent
//   PerpendicularToPath; guideSurfaces empty; solidBody null;
//   solidOrientation Perpendicular; solidAlignedAxis / solidTwistAxis null.
// - Feature: mirrors the input. Every setter runs the roll-back gate
//   (§21.1d). The readers of `profile`, `path`, `orientation`,
//   `profileScaling`, `solidBody`, `solidOrientation`, `guideRail`,
//   `guideSurfaces` and `participantBodies` run the gate too;
//   `isDirectionFlipped` and the other readers do not. `startFaces` /
//   `endFaces` / `sideFaces` are empty. `isSolid` is read-only. In a
//   non-parametric design every state-backed reader returns null.
// - Input assignment order: setting the guide rail during a solid sweep
//   keeps the solid body; one guide surface replaces the rail; setting the
//   profile clears the solid body but keeps the guide surfaces.
// - The shared target-base-feature check runs at `add`: the target must be a
//   base feature (code 3), still exist (code 2) and be in edit mode (code 3).
//
// Parameters: a sweep always creates six, in this order — `AlongDistance`,
// `AgainstDistance`, `AlongRailDistance`, `AgainstRailDistance` (unitless
// path fractions, written as generated from their values: "1"), then
// `TwistAngle` and `TaperAngle` (angles written without a unit: "0"). At add
// the profile plane cuts the path into the part ahead of the profile and the
// part behind it; distanceOne goes to the side ahead (behind when nothing is
// ahead) and distanceTwo to the side behind. The feature's `distanceOne` is
// `AlongDistance` (or `AgainstDistance` when nothing is ahead); its
// `distanceTwo` is `AgainstDistance` only when both parts exist and there is
// no guide rail or guide surface. A path or profile whose geometry is not
// registered counts as a path starting at the profile. With a guide rail the
// add sets `isDirectionFlipped` from the path: false when nothing is ahead,
// true when nothing is behind.
//
// The default name key is "FeatureSweep", shown as "Sweep": sweeps are named
// "Sweep1", "Sweep2", …. The distance fractions are checked against 0..1 at
// set time (code 3). The axis inputs use a local entity enum
// (`SweepAxisSource`) over `SketchCurveId` and a `ConstructionAxisId`
// handle.

mod compute;
use crate::assembly::OccurrenceId;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::extrude::FeatureOperations;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::Path;
use crate::loft::SketchCurveId;
use crate::parameter::{ModelParameter, ParamId};
use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, EdgeId, FaceId};

// ---------------------------------------------------------------------------
// The enums (§12.1)
// ---------------------------------------------------------------------------

/// The sweep orientations (§12.1): Parallel=0, Perpendicular=1 (the default —
/// the constructor stores 1).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum SweepOrientationTypes {
    /// Orientation parallel to the path.
    Parallel = 0,
    /// Orientation perpendicular to the path (the default).
    #[default]
    Perpendicular = 1,
}

impl SweepOrientationTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range (0..=1) gives
    /// `None` (the gated raw setters fail with code 3 outside the range).
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Parallel),
            1 => Some(Self::Perpendicular),
            _ => None,
        }
    }
}

/// The sweep profile scaling options (§12.1): Scale=0 (the default — the
/// constructor stores 0), Stretch=1, NoScaling=2. Guide rail only.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum SweepProfileScalingOptions {
    /// Scale the profile (§12.1's default).
    #[default]
    Scale = 0,
    /// Stretch the profile.
    Stretch = 1,
    /// No scaling.
    NoScaling = 2,
}

impl SweepProfileScalingOptions {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range (0..=2) gives
    /// `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Scale),
            1 => Some(Self::Stretch),
            2 => Some(Self::NoScaling),
            _ => None,
        }
    }
}

/// The sweep extent types (§12.1): PerpendicularToPath=0 (the default — the
/// constructor stores 0), FullExtents=1. Guide rail only.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum SweepExtentTypes {
    /// Perpendicular to the path (§12.1's default).
    #[default]
    PerpendicularToPath = 0,
    /// Full extents.
    FullExtents = 1,
}

impl SweepExtentTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range (0..=1) gives
    /// `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::PerpendicularToPath),
            1 => Some(Self::FullExtents),
            _ => None,
        }
    }
}

/// The solid sweep orientation types (§12.1): Perpendicular=0 (the default —
/// the constructor stores 0), Rigid=1, Aligned=2. `Aligned` requires
/// `solidAlignedAxis`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum SweepSolidOrientationTypes {
    /// Perpendicular (§12.1's default).
    #[default]
    Perpendicular = 0,
    /// Rigid.
    Rigid = 1,
    /// Aligned (requires `solidAlignedAxis`).
    Aligned = 2,
}

impl SweepSolidOrientationTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range (0..=2) gives
    /// `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Perpendicular),
            1 => Some(Self::Rigid),
            2 => Some(Self::Aligned),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// The profile and axis sources (§12.1)
// ---------------------------------------------------------------------------

/// One member of the co-planar profile collection (§12.1): a Profile or a
/// planar face.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SweepProfileMember {
    /// A profile.
    Profile(crate::extrude::ProfileId),
    /// A planar face.
    Face(FaceId),
}

/// The profile source (§12.1): one Profile, one planar face, or an
/// ObjectCollection of co-planar profiles and planar faces.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SweepProfile {
    /// A single profile.
    Profile(crate::extrude::ProfileId),
    /// A single planar face.
    Face(FaceId),
    /// Co-planar profiles and planar faces (the ObjectCollection form).
    CoPlanar(Vec<SweepProfileMember>),
}

/// A construction axis (§12.1): the model's placeholder for the API's
/// `ConstructionAxis` base object. No such type exists in the crates yet.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ConstructionAxisId(pub(crate) crate::component::ComponentId, pub(crate) u64);

impl ConstructionAxisId {
    /// Builds an axis id from its raw index, owned by no particular
    /// component (the same raw-constructor shape as [`crate::PlaneId::new`]).
    #[inline]
    #[must_use]
    pub const fn new(index: u64) -> Self {
        Self(crate::component::ComponentId::NULL, index)
    }
}

/// The axis entities `solidAlignedAxis` / `solidTwistAxis` accept (§12.1):
/// a sketch line, a linear edge, a construction axis, or — for the twist axis
/// only — an axis-defining face.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SweepAxisSource {
    /// A sketch line.
    SketchLine(SketchCurveId),
    /// A linear BRep edge.
    BRepEdge(EdgeId),
    /// A construction axis.
    ConstructionAxis(ConstructionAxisId),
    /// An axis-defining face (the twist axis accepts it; the aligned axis
    /// does not).
    Face(FaceId),
}

// ---------------------------------------------------------------------------
// The sweep input (§12.1)
// ---------------------------------------------------------------------------

/// The sweep feature input (§12.1): the factories are
/// [`SweepFeatures::create_input`] and [`SweepFeatures::create_input_for_solid`];
/// [`add_sweep`] commits it.
///
/// Defaults (all settled, §12.1): distanceOne 1.0; distanceTwo 1.0 stored
/// whatever the path; orientation Perpendicular;
/// isSolid true; guideRail null; isDirectionFlipped true;
/// profileScaling Scale; participantBodies empty (unset and empty alike,
/// §22.1); taperAngle 0; twistAngle 0; extent PerpendicularToPath;
/// guideSurfaces empty; isChainSelection true; solidBody null; solidOrientation
/// Perpendicular; both axes null; profile unset; creationOccurrence/
/// targetBaseFeature null.
#[derive(Clone, Debug)]
pub struct SweepFeatureInput {
    profile: Option<SweepProfile>,
    operation: FeatureOperations,
    path: Path,
    distance_one: ValueInput,
    distance_two: ValueInput,
    orientation: SweepOrientationTypes,
    creation_occurrence: Option<OccurrenceId>,
    is_solid: bool,
    guide_rail: Option<Path>,
    is_direction_flipped: bool,
    profile_scaling: SweepProfileScalingOptions,
    target_base_feature: Option<FeatureId>,
    participant_bodies: Vec<BodyId>,
    taper_angle: ValueInput,
    twist_angle: ValueInput,
    extent: SweepExtentTypes,
    guide_surfaces: Vec<FaceId>,
    is_chain_selection: bool,
    solid_body: Option<BodyId>,
    solid_orientation: SweepSolidOrientationTypes,
    solid_aligned_axis: Option<SweepAxisSource>,
    solid_twist_axis: Option<SweepAxisSource>,
}

impl Default for SweepFeatureInput {
    fn default() -> Self {
        Self {
            profile: None,
            operation: FeatureOperations::default(),
            path: Path::new(),
            distance_one: ValueInput::Real(1.0),
            distance_two: ValueInput::Real(1.0),
            orientation: SweepOrientationTypes::default(),
            creation_occurrence: None,
            is_solid: true,
            guide_rail: None,
            // The direction flag starts true.
            is_direction_flipped: true,
            profile_scaling: SweepProfileScalingOptions::default(),
            target_base_feature: None,
            participant_bodies: Vec::new(),
            taper_angle: ValueInput::Real(0.0),
            twist_angle: ValueInput::Real(0.0),
            extent: SweepExtentTypes::default(),
            guide_surfaces: Vec::new(),
            is_chain_selection: true,
            solid_body: None,
            solid_orientation: SweepSolidOrientationTypes::default(),
            solid_aligned_axis: None,
            solid_twist_axis: None,
        }
    }
}

impl SweepFeatureInput {
    /// A fresh input (the defaults above).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `profile` (§12.1): one Profile, one planar face, or an ObjectCollection
    /// of co-planar profiles and planar faces.
    #[must_use]
    pub const fn profile(&self) -> Option<&SweepProfile> {
        self.profile.as_ref()
    }

    /// Sets the profile. §22.1: setting the profile cleared the solid body
    /// (but kept the guide surfaces) — the model applies that rule here.
    pub fn set_profile(&mut self, profile: SweepProfile) {
        self.profile = Some(profile);
        self.solid_body = None;
    }

    /// `operation` (§12.1): from createInput, any of the 5 values.
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// Sets the operation.
    pub const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation;
    }

    /// `path` (§12.1, §6.1): open or closed.
    #[must_use]
    pub const fn path(&self) -> &Path {
        &self.path
    }

    /// Sets the path.
    pub fn set_path(&mut self, path: Path) {
        self.path = path;
    }

    /// `distanceOne` (§12.1): the unitless travel fraction, default 1.0.
    #[must_use]
    pub fn distance_one(&self) -> &ValueInput {
        &self.distance_one
    }

    /// Sets distance one (§12.1): the unitless 0..1 fraction of the path
    /// length (0 is the start, 1 the end), checked at set time with
    /// code 3.
    pub fn set_distance_one(&mut self, distance: ValueInput) -> Result<(), FeatureError> {
        if let Some(v) = distance.as_real()
            && !(0.0..=1.0).contains(&v)
        {
            return Err(FeatureError::InvalidArgument("distanceOne"));
        }
        self.distance_one = distance;
        Ok(())
    }

    /// `distanceTwo` (§12.1): the unitless 0..1 value; the default is
    /// 1.0, whatever the path. Has no effect when
    /// the profile sits at one end of the path or when a guide rail is used.
    #[must_use]
    pub fn distance_two(&self) -> &ValueInput {
        &self.distance_two
    }

    /// Sets distance two (§12.1): the unitless 0..1 value, enforced at set
    /// time (as for distanceOne).
    pub fn set_distance_two(&mut self, distance: ValueInput) -> Result<(), FeatureError> {
        if let Some(v) = distance.as_real()
            && !(0.0..=1.0).contains(&v)
        {
            return Err(FeatureError::InvalidArgument("distanceTwo"));
        }
        self.distance_two = distance;
        Ok(())
    }

    /// `orientation` (§12.1): Parallel/Perpendicular, default Perpendicular.
    #[must_use]
    pub const fn orientation(&self) -> SweepOrientationTypes {
        self.orientation
    }

    /// Sets the orientation.
    pub const fn set_orientation(&mut self, orientation: SweepOrientationTypes) {
        self.orientation = orientation;
    }

    /// `creationOccurrence` (§12.1): null by default.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// Sets the creation occurrence; returns false when the value is rejected
    /// (the boundary-fill pattern: the setter discards nothing here).
    pub fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) -> bool {
        self.creation_occurrence = occurrence;
        true
    }

    /// `isSolid` (§12.1): default true; false creates an open surface with no
    /// caps. Input-only RW — the feature side is read-only (member 104).
    #[must_use]
    pub const fn is_solid(&self) -> bool {
        self.is_solid
    }

    /// Sets the solid flag.
    pub const fn set_is_solid(&mut self, is_solid: bool) {
        self.is_solid = is_solid;
    }

    /// `guideRail` (§12.1): null by default; set null to remove. Guide rail
    /// mode only.
    #[must_use]
    pub const fn guide_rail(&self) -> Option<&Path> {
        self.guide_rail.as_ref()
    }

    /// Sets the guide rail (null removes). §22.1: setting the rail during a
    /// solid sweep kept the solid body — the model does not clear it here.
    pub fn set_guide_rail(&mut self, rail: Option<Path>) {
        self.guide_rail = rail;
    }

    /// `isDirectionFlipped` (§12.1): default true. Has an effect only when
    /// there is a guide rail and the profile sits partway along the path.
    #[must_use]
    pub const fn is_direction_flipped(&self) -> bool {
        self.is_direction_flipped
    }

    /// Sets the direction-flipped flag.
    pub const fn set_is_direction_flipped(&mut self, flipped: bool) {
        self.is_direction_flipped = flipped;
    }

    /// `profileScaling` (§12.1): Scale/Stretch/NoScaling, default Scale.
    /// Guide rail only.
    #[must_use]
    pub const fn profile_scaling(&self) -> SweepProfileScalingOptions {
        self.profile_scaling
    }

    /// Sets the profile scaling.
    pub const fn set_profile_scaling(&mut self, scaling: SweepProfileScalingOptions) {
        self.profile_scaling = scaling;
    }

    /// `targetBaseFeature` (§12.1): null by default. The `add` path checks it
    /// it must be a base feature in edit mode
    /// ([`Component::check_target_base_feature`]).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// Sets the target base feature.
    pub fn set_target_base_feature(&mut self, feature: Option<FeatureId>) {
        self.target_base_feature = feature;
    }

    /// `participantBodies` (§12.1): the bodies the sweep intersects or
    /// subtracts; default: every intersected body — unset and empty are alike
    /// per the §22.1 fixtures (items 42/51), so the model stores a plain
    /// vector.
    #[must_use]
    pub fn participant_bodies(&self) -> &[BodyId] {
        &self.participant_bodies
    }

    /// Sets the participant bodies.
    pub fn set_participant_bodies(&mut self, bodies: Vec<BodyId>) {
        self.participant_bodies = bodies;
    }

    /// `taperAngle` (§12.1): default 0; negative tapers inward, positive
    /// outward. No stated range.
    #[must_use]
    pub fn taper_angle(&self) -> &ValueInput {
        &self.taper_angle
    }

    /// Sets the taper angle.
    pub fn set_taper_angle(&mut self, angle: ValueInput) {
        self.taper_angle = angle;
    }

    /// `twistAngle` (§12.1): default 0. A solid sweep with twist requires
    /// `solidTwistAxis` (a compute-time requirement).
    #[must_use]
    pub fn twist_angle(&self) -> &ValueInput {
        &self.twist_angle
    }

    /// Sets the twist angle.
    pub fn set_twist_angle(&mut self, angle: ValueInput) {
        self.twist_angle = angle;
    }

    /// `extent` (§12.1): PerpendicularToPath/FullExtents, default
    /// PerpendicularToPath. Guide rail only.
    #[must_use]
    pub const fn extent(&self) -> SweepExtentTypes {
        self.extent
    }

    /// Sets the extent.
    pub const fn set_extent(&mut self, extent: SweepExtentTypes) {
        self.extent = extent;
    }

    /// `guideSurfaces` (§12.1): empty by default; set empty to remove. Guide
    /// surfaces mode only.
    #[must_use]
    pub fn guide_surfaces(&self) -> &[FaceId] {
        &self.guide_surfaces
    }

    /// Sets the guide surfaces. §22.1: one guide surface replaced the rail —
    /// a non-empty assignment clears the guide rail here (the rail getter
    /// then reads as removed).
    pub fn set_guide_surfaces(&mut self, surfaces: Vec<FaceId>) {
        if !surfaces.is_empty() {
            self.guide_rail = None;
        }
        self.guide_surfaces = surfaces;
    }

    /// `isChainSelection` (§12.1): default true, like
    /// the direction flag; tangent faces are added
    /// by default. Guide surfaces mode only.
    #[must_use]
    pub const fn is_chain_selection(&self) -> bool {
        self.is_chain_selection
    }

    /// Sets the chain-selection flag.
    pub const fn set_is_chain_selection(&mut self, selected: bool) {
        self.is_chain_selection = selected;
    }

    /// `solidBody` (§12.1): null by default; must be a solid. Solid body mode.
    #[must_use]
    pub const fn solid_body(&self) -> Option<BodyId> {
        self.solid_body
    }

    /// Sets the solid body. The "must be a solid" check is the compute
    /// layer's (the model carries no body solidity).
    pub fn set_solid_body(&mut self, body: Option<BodyId>) {
        self.solid_body = body;
    }

    /// `solidOrientation` (§12.1): Perpendicular/Rigid/Aligned, default
    /// Perpendicular. `Aligned` requires `solidAlignedAxis`.
    #[must_use]
    pub const fn solid_orientation(&self) -> SweepSolidOrientationTypes {
        self.solid_orientation
    }

    /// Sets the solid orientation.
    pub const fn set_solid_orientation(&mut self, orientation: SweepSolidOrientationTypes) {
        self.solid_orientation = orientation;
    }

    /// `solidAlignedAxis` (§12.1): null by default; a sketch line, a linear
    /// edge or a construction axis.
    #[must_use]
    pub const fn solid_aligned_axis(&self) -> Option<SweepAxisSource> {
        self.solid_aligned_axis
    }

    /// Sets the solid aligned axis.
    pub const fn set_solid_aligned_axis(&mut self, axis: Option<SweepAxisSource>) {
        self.solid_aligned_axis = axis;
    }

    /// `solidTwistAxis` (§12.1): null by default; a sketch line, a linear
    /// edge, a construction axis or an axis-defining face.
    #[must_use]
    pub const fn solid_twist_axis(&self) -> Option<SweepAxisSource> {
        self.solid_twist_axis
    }

    /// Sets the solid twist axis.
    pub const fn set_solid_twist_axis(&mut self, axis: Option<SweepAxisSource>) {
        self.solid_twist_axis = axis;
    }
}

// ---------------------------------------------------------------------------
// The committed state (§12.1's feature table)
// ---------------------------------------------------------------------------

/// The settled sweep state the committed feature stores (§12.1): the RW
/// members plus the four ModelParameter handles (distanceOne, distanceTwo,
/// taperAngle, twistAngle — read-only on the feature).
#[derive(Clone, Debug)]
pub struct SweepState {
    profile: Option<SweepProfile>,
    operation: FeatureOperations,
    path: Path,
    orientation: SweepOrientationTypes,
    is_solid: bool,
    guide_rail: Option<Path>,
    is_direction_flipped: bool,
    profile_scaling: SweepProfileScalingOptions,
    participant_bodies: Vec<BodyId>,
    extent: SweepExtentTypes,
    guide_surfaces: Vec<FaceId>,
    is_chain_selection: bool,
    solid_body: Option<BodyId>,
    solid_orientation: SweepSolidOrientationTypes,
    solid_aligned_axis: Option<SweepAxisSource>,
    solid_twist_axis: Option<SweepAxisSource>,
    along_distance: ParamId,
    against_distance: ParamId,
    along_rail_distance: ParamId,
    against_rail_distance: ParamId,
    twist_angle: ParamId,
    taper_angle: ParamId,
    /// Which parts of the path the profile plane leaves: ahead of the profile
    /// and behind it.
    sides: PathSides,
}

/// The parts a sweep path has on either side of the profile plane: the part
/// ahead of the profile (towards the path's end) and the part behind it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PathSides {
    /// A part of the path lies ahead of the profile.
    pub ahead: bool,
    /// A part of the path lies behind the profile.
    pub behind: bool,
}

impl PathSides {
    /// Both parts exist.
    #[must_use]
    pub const fn is_two_sided(self) -> bool {
        self.ahead && self.behind
    }
}

impl SweepState {
    /// The state captured from the input at add; the six parameter ids follow
    /// [`SWEEP_ROLES`]' order.
    pub(crate) fn new(
        input: &SweepFeatureInput,
        param_ids: &[ParamId; 6],
        sides: PathSides,
    ) -> Self {
        Self {
            profile: input.profile.clone(),
            operation: input.operation,
            path: input.path.clone(),
            orientation: input.orientation,
            is_solid: input.is_solid,
            guide_rail: input.guide_rail.clone(),
            is_direction_flipped: input.is_direction_flipped,
            profile_scaling: input.profile_scaling,
            participant_bodies: input.participant_bodies.clone(),
            extent: input.extent,
            guide_surfaces: input.guide_surfaces.clone(),
            is_chain_selection: input.is_chain_selection,
            solid_body: input.solid_body,
            solid_orientation: input.solid_orientation,
            solid_aligned_axis: input.solid_aligned_axis,
            solid_twist_axis: input.solid_twist_axis,
            along_distance: param_ids[0],
            against_distance: param_ids[1],
            along_rail_distance: param_ids[2],
            against_rail_distance: param_ids[3],
            twist_angle: param_ids[4],
            taper_angle: param_ids[5],
            sides,
        }
    }

    /// `profile` (§12.1).
    #[must_use]
    pub const fn profile(&self) -> Option<&SweepProfile> {
        self.profile.as_ref()
    }

    /// Sets the profile (the gated feature setter).
    pub fn set_profile(&mut self, profile: SweepProfile) {
        self.profile = Some(profile);
    }

    /// `operation` (§12.1).
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// Sets the operation (the gated feature setter).
    pub const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation;
    }

    /// `path` (§12.1, §6.1).
    #[must_use]
    pub const fn path(&self) -> &Path {
        &self.path
    }

    /// Sets the path (the gated feature setter).
    pub fn set_path(&mut self, path: Path) {
        self.path = path;
    }

    /// `orientation` (§12.1).
    #[must_use]
    pub const fn orientation(&self) -> SweepOrientationTypes {
        self.orientation
    }

    /// Sets the orientation (the gated feature setter).
    pub const fn set_orientation(&mut self, orientation: SweepOrientationTypes) {
        self.orientation = orientation;
    }

    /// `isSolid` (§12.1): read-only on the feature.
    #[must_use]
    pub const fn is_solid(&self) -> bool {
        self.is_solid
    }

    /// `guideRail` (§12.1).
    #[must_use]
    pub const fn guide_rail(&self) -> Option<&Path> {
        self.guide_rail.as_ref()
    }

    /// Sets the guide rail (the gated feature setter; null removes).
    pub fn set_guide_rail(&mut self, rail: Option<Path>) {
        self.guide_rail = rail;
    }

    /// `isDirectionFlipped` (§12.1).
    #[must_use]
    pub const fn is_direction_flipped(&self) -> bool {
        self.is_direction_flipped
    }

    /// Sets the direction-flipped flag (the gated feature setter).
    pub const fn set_is_direction_flipped(&mut self, flipped: bool) {
        self.is_direction_flipped = flipped;
    }

    /// `profileScaling` (§12.1).
    #[must_use]
    pub const fn profile_scaling(&self) -> SweepProfileScalingOptions {
        self.profile_scaling
    }

    /// Sets the profile scaling (the gated feature setter).
    pub const fn set_profile_scaling(&mut self, scaling: SweepProfileScalingOptions) {
        self.profile_scaling = scaling;
    }

    /// `participantBodies` (§12.1).
    #[must_use]
    pub fn participant_bodies(&self) -> &[BodyId] {
        &self.participant_bodies
    }

    /// Sets the participant bodies (the gated feature setter).
    pub fn set_participant_bodies(&mut self, bodies: Vec<BodyId>) {
        self.participant_bodies = bodies;
    }

    /// `extent` (§12.1).
    #[must_use]
    pub const fn extent(&self) -> SweepExtentTypes {
        self.extent
    }

    /// Sets the extent (the gated feature setter).
    pub const fn set_extent(&mut self, extent: SweepExtentTypes) {
        self.extent = extent;
    }

    /// `guideSurfaces` (§12.1).
    #[must_use]
    pub fn guide_surfaces(&self) -> &[FaceId] {
        &self.guide_surfaces
    }

    /// Sets the guide surfaces (the gated feature setter; empty removes).
    pub fn set_guide_surfaces(&mut self, surfaces: Vec<FaceId>) {
        self.guide_surfaces = surfaces;
    }

    /// `isChainSelection` (§12.1).
    #[must_use]
    pub const fn is_chain_selection(&self) -> bool {
        self.is_chain_selection
    }

    /// Sets the chain-selection flag (the gated feature setter).
    pub const fn set_is_chain_selection(&mut self, selected: bool) {
        self.is_chain_selection = selected;
    }

    /// `solidBody` (§12.1).
    #[must_use]
    pub const fn solid_body(&self) -> Option<BodyId> {
        self.solid_body
    }

    /// Sets the solid body (the gated feature setter).
    pub const fn set_solid_body(&mut self, body: Option<BodyId>) {
        self.solid_body = body;
    }

    /// `solidOrientation` (§12.1).
    #[must_use]
    pub const fn solid_orientation(&self) -> SweepSolidOrientationTypes {
        self.solid_orientation
    }

    /// Sets the solid orientation (the gated feature setter).
    pub const fn set_solid_orientation(&mut self, orientation: SweepSolidOrientationTypes) {
        self.solid_orientation = orientation;
    }

    /// `solidAlignedAxis` (§12.1).
    #[must_use]
    pub const fn solid_aligned_axis(&self) -> Option<SweepAxisSource> {
        self.solid_aligned_axis
    }

    /// Sets the solid aligned axis (the gated feature setter).
    pub const fn set_solid_aligned_axis(&mut self, axis: Option<SweepAxisSource>) {
        self.solid_aligned_axis = axis;
    }

    /// `solidTwistAxis` (§12.1).
    #[must_use]
    pub const fn solid_twist_axis(&self) -> Option<SweepAxisSource> {
        self.solid_twist_axis
    }

    /// Sets the solid twist axis (the gated feature setter).
    pub const fn set_solid_twist_axis(&mut self, axis: Option<SweepAxisSource>) {
        self.solid_twist_axis = axis;
    }

    /// The `AlongDistance` parameter: the fraction of the path ahead of the
    /// profile.
    #[must_use]
    pub const fn along_distance(&self) -> ParamId {
        self.along_distance
    }

    /// The `AgainstDistance` parameter: the fraction of the path behind the
    /// profile.
    #[must_use]
    pub const fn against_distance(&self) -> ParamId {
        self.against_distance
    }

    /// The `AlongRailDistance` parameter.
    #[must_use]
    pub const fn along_rail_distance(&self) -> ParamId {
        self.along_rail_distance
    }

    /// The `AgainstRailDistance` parameter.
    #[must_use]
    pub const fn against_rail_distance(&self) -> ParamId {
        self.against_rail_distance
    }

    /// The parts of the path on either side of the profile, settled at add.
    #[must_use]
    pub const fn sides(&self) -> PathSides {
        self.sides
    }

    /// The taperAngle parameter (read-only ModelParameter handle).
    #[must_use]
    pub const fn taper_angle(&self) -> ParamId {
        self.taper_angle
    }

    /// The twistAngle parameter (read-only ModelParameter handle).
    #[must_use]
    pub const fn twist_angle(&self) -> ParamId {
        self.twist_angle
    }
}

/// The sweep's parameter roles, in creation order: four unitless path
/// fractions, then the twist and taper angles.
pub(crate) const SWEEP_ROLES: &[&str] = &[
    "AlongDistance",
    "AgainstDistance",
    "AlongRailDistance",
    "AgainstRailDistance",
    "TwistAngle",
    "TaperAngle",
];

/// How far a path end may sit from the profile plane and still lie on it
/// (cm).
const PROFILE_PLANE_TOL: f64 = 1e-7;

/// The plane of the sweep profile: a profile's sketch plane, or the plane of
/// a planar face of a registered body; `None` when it cannot be resolved.
fn profile_plane(comp: &Component, profile: Option<&SweepProfile>) -> Option<(Point3, Vector3)> {
    let profile_plane = |pid: crate::extrude::ProfileId| {
        comp.profile(pid)
            .and_then(|g| g.normal.try_normalized().map(|n| (g.origin, n)))
    };
    let face_plane = |face: FaceId| {
        let (_, body) = comp.face_owner(face)?;
        let loops = crate::polyhedral::face_loops(body.topology(), face)?;
        let outer = loops.first()?;
        let normal = crate::polyhedral::newell(outer).try_normalized()?;
        Some((*outer.first()?, normal))
    };
    match profile? {
        SweepProfile::Profile(pid) => profile_plane(*pid),
        SweepProfile::Face(face) => face_plane(*face),
        SweepProfile::CoPlanar(members) => members.first().and_then(|member| match member {
            SweepProfileMember::Profile(pid) => profile_plane(*pid),
            SweepProfileMember::Face(face) => face_plane(*face),
        }),
    }
}

/// Where the profile plane cuts the path: with the path start on the plane
/// (a path starting at the profile, a closed path cut at its start point, or
/// a path lying in the plane) everything is ahead; with only the end on it
/// everything is behind; with the ends on opposite sides both parts exist. A
/// profile or path whose geometry cannot be resolved counts as a path that
/// starts at the profile.
fn path_sides(comp: &Component, profile: Option<&SweepProfile>, path: &Path) -> PathSides {
    let ahead_only = PathSides {
        ahead: true,
        behind: false,
    };
    let (Some((origin, normal)), Some((start, end))) = (
        profile_plane(comp, profile),
        crate::path_eval::PathEval::new(comp, path)
            .and_then(|p| Some((p.at(0.)?.0, p.at(p.total)?.0)))
            .or_else(|| crate::paths::path_end_points(path)),
    ) else {
        return ahead_only;
    };
    let ds = normal.dot(start - origin);
    let de = normal.dot(end - origin);
    if ds.abs() <= PROFILE_PLANE_TOL {
        ahead_only
    } else if de.abs() <= PROFILE_PLANE_TOL {
        PathSides {
            ahead: false,
            behind: true,
        }
    } else if ds * de < 0.0 {
        PathSides {
            ahead: true,
            behind: true,
        }
    } else {
        ahead_only
    }
}

// ---------------------------------------------------------------------------
// The feature surface (§12.1)
// ---------------------------------------------------------------------------

/// The feature-side sweep handle (§12.1): the RW members through their gated
/// setters, the four numeric members as read-only ModelParameter handles, and
/// the computed section faces.
#[derive(Clone, Copy, Debug)]
pub struct SweepFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> SweepFeature<'a> {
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

    fn state(&self) -> Result<&'a SweepState, FeatureError> {
        self.comp
            .sweep_state(self.feature)
            .ok_or(FeatureError::EmptySlot)
    }

    /// `profile()` (§12.1): gated — the header attaches a rollTo mark to the
    /// property (§21.1d gates the setter too). Null when non-parametric.
    pub fn profile(&self) -> Result<&'a SweepProfile, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        self.state()?.profile().ok_or(FeatureError::EmptySlot)
    }

    /// `path()` (§12.1): gated ("needs rollTo"). Null when non-parametric.
    pub fn path(&self) -> Result<&'a Path, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.path())
    }

    /// `orientation()` (§12.1): gated (the header marks the property).
    pub fn orientation(&self) -> Result<SweepOrientationTypes, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.orientation())
    }

    /// `operation()` (§12.1): the read path is ungated — §21.1d lists the
    /// operation setter, and the header states no rollTo requirement for the
    /// property. Null when non-parametric.
    #[must_use]
    pub fn operation(&self) -> Option<FeatureOperations> {
        self.state().ok().map(SweepState::operation)
    }

    /// `isSolid()` (§12.1): read-only, ungated. Null when non-parametric.
    #[must_use]
    pub fn is_solid(&self) -> Option<bool> {
        self.state().ok().map(SweepState::is_solid)
    }

    /// `guideRail()` (§12.1): gated (the header marks the property).
    pub fn guide_rail(&self) -> Result<Option<&'a Path>, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.guide_rail())
    }

    /// `isDirectionFlipped()` (§12.1): the stored flag, not gated.
    pub fn is_direction_flipped(&self) -> Result<bool, FeatureError> {
        Ok(self.state()?.is_direction_flipped())
    }

    /// `profileScaling()` (§12.1): gated (the header marks the property).
    pub fn profile_scaling(&self) -> Result<SweepProfileScalingOptions, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.profile_scaling())
    }

    /// `participantBodies()` (§12.1): gated (the header marks the property).
    pub fn participant_bodies(&self) -> Result<&'a [BodyId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.participant_bodies())
    }

    /// `extent()` (§12.1): the read path is ungated — §21.1d lists the extent
    /// setter, the header states no rollTo requirement for the property.
    #[must_use]
    pub fn extent(&self) -> Option<SweepExtentTypes> {
        self.state().ok().map(SweepState::extent)
    }

    /// `guideSurfaces()` (§12.1): gated (the header marks the property).
    pub fn guide_surfaces(&self) -> Result<&'a [FaceId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.guide_surfaces())
    }

    /// `isChainSelection()` (§12.1): the read path is ungated — §21.1d lists
    /// the setter, the header states no rollTo requirement.
    #[must_use]
    pub fn is_chain_selection(&self) -> Option<bool> {
        self.state().ok().map(SweepState::is_chain_selection)
    }

    /// `solidBody()` (§12.1): gated (the header marks the property).
    pub fn solid_body(&self) -> Result<Option<BodyId>, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.solid_body())
    }

    /// `solidOrientation()` (§12.1): gated (the header marks the property).
    pub fn solid_orientation(&self) -> Result<SweepSolidOrientationTypes, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.solid_orientation())
    }

    /// `solidAlignedAxis()` (§12.1): the read path is ungated — §21.1d lists
    /// the setter, the header states no rollTo requirement.
    #[must_use]
    pub fn solid_aligned_axis(&self) -> Option<SweepAxisSource> {
        self.state().ok().and_then(SweepState::solid_aligned_axis)
    }

    /// `solidTwistAxis()` (§12.1): the read path is ungated (as
    /// `solidAlignedAxis`).
    #[must_use]
    pub fn solid_twist_axis(&self) -> Option<SweepAxisSource> {
        self.state().ok().and_then(SweepState::solid_twist_axis)
    }

    /// `distanceOne()` (§12.1): the `AlongDistance` parameter, or
    /// `AgainstDistance` when no part of the path lies ahead of the profile;
    /// null when non-parametric.
    #[must_use]
    pub fn distance_one(&self) -> Option<&'a ModelParameter> {
        let state = self.state().ok()?;
        let pid = if state.sides().ahead {
            state.along_distance()
        } else {
            state.against_distance()
        };
        self.comp.param(pid)
    }

    /// `distanceTwo()` (§12.1): the `AgainstDistance` parameter when the
    /// profile splits the path into a part ahead and a part behind; null for
    /// a one-sided path, with a guide rail or guide surfaces, and when
    /// non-parametric.
    #[must_use]
    pub fn distance_two(&self) -> Option<&'a ModelParameter> {
        let state = self.state().ok()?;
        if state.guide_rail().is_some()
            || !state.guide_surfaces().is_empty()
            || !state.sides().is_two_sided()
        {
            return None;
        }
        self.comp.param(state.against_distance())
    }

    /// `taperAngle()` (§12.1): the read-only ModelParameter handle; null when
    /// non-parametric.
    #[must_use]
    pub fn taper_angle(&self) -> Option<&'a ModelParameter> {
        let pid = self.state().ok()?.taper_angle();
        self.comp.param(pid)
    }

    /// `twistAngle()` (§12.1): the read-only ModelParameter handle; null when
    /// non-parametric.
    #[must_use]
    pub fn twist_angle(&self) -> Option<&'a ModelParameter> {
        let pid = self.state().ok()?.twist_angle();
        self.comp.param(pid)
    }

    /// The start faces of the computed section.
    #[must_use]
    pub fn start_faces(&self) -> Vec<FaceId> {
        self.comp
            .computed(self.feature)
            .map(|c| c.start_faces.clone())
            .unwrap_or_default()
    }
    /// The end faces of the computed section.
    #[must_use]
    pub fn end_faces(&self) -> Vec<FaceId> {
        self.comp
            .computed(self.feature)
            .map(|c| c.end_faces.clone())
            .unwrap_or_default()
    }
    /// The side faces of the computed section.
    #[must_use]
    pub fn side_faces(&self) -> Vec<FaceId> {
        self.comp
            .computed(self.feature)
            .map(|c| c.side_faces.clone())
            .unwrap_or_default()
    }
}

// ---------------------------------------------------------------------------
// Gated feature edits (§21.1d: all fifteen listed members)
// ---------------------------------------------------------------------------

impl<'a> SweepFeature<'a> {
    /// `profile(value)` (§12.1): gated (§21.1d).
    pub fn set_profile(
        comp: &mut Component,
        feature: FeatureId,
        profile: SweepProfile,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_profile(profile);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `operation(value)` (§12.1): gated (§21.1d).
    pub fn set_operation(
        comp: &mut Component,
        feature: FeatureId,
        operation: FeatureOperations,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_operation(operation);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `operation(value)` from the raw API integer: the gate runs first (code 3
    /// when not rolled back), then the enum range check (code 3 outside 0..=4).
    pub fn set_operation_raw(
        comp: &mut Component,
        feature: FeatureId,
        operation: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        match FeatureOperations::from_api_value(operation) {
            Some(operation) => {
                if let Some(state) = comp.sweep_state_mut(feature) {
                    state.set_operation(operation);
                }
                mark_recompute(comp, feature);
                Ok(())
            }
            None => Err(FeatureError::EnumOutOfRange("operation")),
        }
    }

    /// `path(value)` (§12.1): gated ("needs rollTo"; §21.1d).
    pub fn set_path(
        comp: &mut Component,
        feature: FeatureId,
        path: Path,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_path(path);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `orientation(value)` (§12.1): gated (§21.1d).
    pub fn set_orientation(
        comp: &mut Component,
        feature: FeatureId,
        orientation: SweepOrientationTypes,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_orientation(orientation);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `orientation(value)` from the raw API integer: the gate runs first, then
    /// the enum range check (code 3 outside 0..=1).
    pub fn set_orientation_raw(
        comp: &mut Component,
        feature: FeatureId,
        orientation: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        match SweepOrientationTypes::from_api_value(orientation) {
            Some(orientation) => {
                if let Some(state) = comp.sweep_state_mut(feature) {
                    state.set_orientation(orientation);
                }
                mark_recompute(comp, feature);
                Ok(())
            }
            None => Err(FeatureError::EnumOutOfRange("orientation")),
        }
    }

    /// `guideRail(value)` (§12.1): gated (§21.1d); null removes.
    pub fn set_guide_rail(
        comp: &mut Component,
        feature: FeatureId,
        rail: Option<Path>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_guide_rail(rail);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `isDirectionFlipped(value)` (§12.1): gated (§21.1d).
    pub fn set_is_direction_flipped(
        comp: &mut Component,
        feature: FeatureId,
        flipped: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_is_direction_flipped(flipped);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `profileScaling(value)` (§12.1): gated (§21.1d).
    pub fn set_profile_scaling(
        comp: &mut Component,
        feature: FeatureId,
        scaling: SweepProfileScalingOptions,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_profile_scaling(scaling);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `profileScaling(value)` from the raw API integer: the gate runs first,
    /// then the enum range check (code 3 outside 0..=2).
    pub fn set_profile_scaling_raw(
        comp: &mut Component,
        feature: FeatureId,
        scaling: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        match SweepProfileScalingOptions::from_api_value(scaling) {
            Some(scaling) => {
                if let Some(state) = comp.sweep_state_mut(feature) {
                    state.set_profile_scaling(scaling);
                }
                mark_recompute(comp, feature);
                Ok(())
            }
            None => Err(FeatureError::EnumOutOfRange("profileScaling")),
        }
    }

    /// `participantBodies(value)` (§12.1): gated ("needs rollTo"; §21.1d).
    pub fn set_participant_bodies(
        comp: &mut Component,
        feature: FeatureId,
        bodies: Vec<BodyId>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        comp.check_body_inputs(&bodies)?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_participant_bodies(bodies);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `extent(value)` (§12.1): gated (§21.1d).
    pub fn set_extent(
        comp: &mut Component,
        feature: FeatureId,
        extent: SweepExtentTypes,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_extent(extent);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `extent(value)` from the raw API integer: the gate runs first, then the
    /// enum range check (code 3 outside 0..=1).
    pub fn set_extent_raw(
        comp: &mut Component,
        feature: FeatureId,
        extent: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        match SweepExtentTypes::from_api_value(extent) {
            Some(extent) => {
                if let Some(state) = comp.sweep_state_mut(feature) {
                    state.set_extent(extent);
                }
                mark_recompute(comp, feature);
                Ok(())
            }
            None => Err(FeatureError::EnumOutOfRange("extent")),
        }
    }

    /// `guideSurfaces(value)` (§12.1): gated (§21.1d); empty removes.
    pub fn set_guide_surfaces(
        comp: &mut Component,
        feature: FeatureId,
        surfaces: Vec<FaceId>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_guide_surfaces(surfaces);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `isChainSelection(value)` (§12.1): gated (§21.1d).
    pub fn set_is_chain_selection(
        comp: &mut Component,
        feature: FeatureId,
        selected: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_is_chain_selection(selected);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `solidBody(value)` (§12.1): gated (§21.1d). The "must be a solid" check
    /// is the compute layer's.
    pub fn set_solid_body(
        comp: &mut Component,
        feature: FeatureId,
        body: Option<BodyId>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        comp.check_body_inputs(&body)?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_solid_body(body);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `solidOrientation(value)` (§12.1): gated (§21.1d).
    pub fn set_solid_orientation(
        comp: &mut Component,
        feature: FeatureId,
        orientation: SweepSolidOrientationTypes,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_solid_orientation(orientation);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `solidOrientation(value)` from the raw API integer: the gate runs first,
    /// then the enum range check (code 3 outside 0..=2).
    pub fn set_solid_orientation_raw(
        comp: &mut Component,
        feature: FeatureId,
        orientation: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        match SweepSolidOrientationTypes::from_api_value(orientation) {
            Some(orientation) => {
                if let Some(state) = comp.sweep_state_mut(feature) {
                    state.set_solid_orientation(orientation);
                }
                mark_recompute(comp, feature);
                Ok(())
            }
            None => Err(FeatureError::EnumOutOfRange("solidOrientation")),
        }
    }

    /// `solidAlignedAxis(value)` (§12.1): gated (§21.1d).
    pub fn set_solid_aligned_axis(
        comp: &mut Component,
        feature: FeatureId,
        axis: Option<SweepAxisSource>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_solid_aligned_axis(axis);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `solidTwistAxis(value)` (§12.1): gated (§21.1d).
    pub fn set_solid_twist_axis(
        comp: &mut Component,
        feature: FeatureId,
        axis: Option<SweepAxisSource>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.sweep_state_mut(feature) {
            state.set_solid_twist_axis(axis);
        }
        mark_recompute(comp, feature);
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// The collection (§12.1)
// ---------------------------------------------------------------------------

/// The `SweepFeatures` collection view (§12.1): item, count, createInput, add,
/// itemByName, createInputForSolid (member indices 25-30).
#[derive(Clone, Copy, Debug)]
pub struct SweepFeatures<'a> {
    comp: &'a Component,
}

impl<'a> SweepFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The sweep features in creation order (§12.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Sweep)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<SweepFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(SweepFeature::new(self.comp, id))
    }

    /// `count`: the live sweep features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: the live sweep with the name, when there is one.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<SweepFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(SweepFeature::new(self.comp, id))
    }

    /// §12.1 `createInput(profile, path, operation)`: the path-only sweep input
    /// (no guide).
    #[must_use]
    pub fn create_input(
        profile: SweepProfile,
        path: Path,
        operation: FeatureOperations,
    ) -> SweepFeatureInput {
        let mut input = SweepFeatureInput::new();
        input.profile = Some(profile);
        input.path = path;
        input.operation = operation;
        input
    }

    /// §12.1 `createInputForSolid(solidBody, path, operation)`: the solid-body
    /// sweep input.
    #[must_use]
    pub fn create_input_for_solid(
        solid_body: BodyId,
        path: Path,
        operation: FeatureOperations,
    ) -> SweepFeatureInput {
        let mut input = SweepFeatureInput::new();
        input.solid_body = Some(solid_body);
        input.path = path;
        input.operation = operation;
        input
    }

    /// §12.1 `add(input)`: commits the input.
    pub fn add(
        comp: &mut Component,
        input: &mut SweepFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_sweep(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§12.1)
// ---------------------------------------------------------------------------

/// §12.1 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
pub fn add_sweep(
    comp: &mut Component,
    input: &mut SweepFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_sweep(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation checks and the feature creation (§12.1): the targetBaseFeature
/// check ([`Component::check_target_base_feature`]), then
/// the four ModelParameters in [`SWEEP_ROLES`] order with the settled
/// expressions, then the state on parametric designs only (§12.1's state
/// pattern).
fn create_sweep(
    comp: &mut Component,
    input: &mut SweepFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The target base feature: a base feature in edit mode.
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }
    // §3.5: a participant body or solid body an active Remove has removed is
    // absent (code 3).
    comp.check_body_inputs(input.participant_bodies.iter().chain(&input.solid_body))?;
    // §3.5: a creation occurrence an active Remove has removed is absent
    // (code 3).
    comp.check_occurrence_inputs(&input.creation_occurrence)?;

    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let planned = compute::plan(comp, &inputs, input)?;
    // The six parameters in SWEEP_ROLES order. The path fractions are
    // unitless and written as generated from their values: distanceOne goes
    // to the side ahead of the profile (behind when nothing is ahead), and
    // distanceTwo to the side behind it. The angles are written without a
    // unit.
    let sides = path_sides(comp, input.profile.as_ref(), &input.path);
    let id = comp.add_feature_with_roles(FeatureClass::Sweep, &[]);
    let param_ids = [
        comp.allocate_param_with_units(SWEEP_ROLES[0], ""),
        comp.allocate_param_with_units(SWEEP_ROLES[1], ""),
        comp.allocate_param_with_units(SWEEP_ROLES[2], ""),
        comp.allocate_param_with_units(SWEEP_ROLES[3], ""),
        comp.allocate_param(SWEEP_ROLES[4], "0"),
        comp.allocate_param(SWEEP_ROLES[5], "0"),
    ];
    let Some(feature) = comp.feature_mut(id) else {
        return Err(FeatureError::InternalValidation(
            "the fresh sweep feature is not live",
        ));
    };
    feature.param_ids.extend(param_ids);
    let (along, against) = if sides.ahead {
        (input.distance_one(), input.distance_two())
    } else {
        (input.distance_two(), input.distance_one())
    };
    comp.write_generated_value(param_ids[0], along);
    comp.write_generated_value(param_ids[1], against);
    comp.write_generated_value(param_ids[2], input.distance_one());
    comp.write_generated_value(param_ids[3], input.distance_two());
    comp.write_bare_value(param_ids[4], input.twist_angle());
    comp.write_bare_value(param_ids[5], input.taper_angle());
    // With a guide rail the direction follows the path: not flipped when
    // nothing lies ahead of the profile, flipped when nothing lies behind.
    if input.guide_rail.is_some() {
        if !sides.ahead {
            input.is_direction_flipped = false;
        } else if !sides.behind {
            input.is_direction_flipped = true;
        }
    }

    // The state is stored on parametric designs only: a direct feature has no
    // timeline object, so its readbacks return null.
    if comp.is_parametric_component() {
        let state = SweepState::new(input, &param_ids, sides);
        comp.set_sweep_state(id, state);
        comp.set_feature_inputs(id, inputs);
    }
    crate::body_ops::apply_planned(comp, id, planned)?;
    record_faces(comp, id, input.operation);

    Ok(id)
}

fn record_faces(comp: &mut Component, id: FeatureId, operation: FeatureOperations) {
    let capped =
        comp.computed(id)
            .and_then(|r| r.topology.as_ref())
            .is_some_and(|t| {
                let parts = t.parts();
                parts.shells.iter().all(|s| s.closed)
                    && parts.faces.len() >= 3
                    && parts.faces.iter().rev().take(2).all(|f| {
                        matches!(f.surface, cw_geom::Surface::Plane(_)) && !f.loops.is_empty()
                    })
            });
    comp.record_section_faces(id, operation, capped, capped);
}

pub(crate) fn recompute(comp: &mut Component, id: FeatureId) {
    crate::body_ops::recompute_with(comp, id, |comp, inputs| {
        let Some(state) = comp.sweep_state(id) else {
            return Ok(None);
        };
        let read = |p| {
            comp.params()
                .value(p, comp.document_units())
                .map(ValueInput::Real)
        };
        let input = SweepFeatureInput {
            operation: state.operation,
            path: state.path.clone(),
            profile: state.profile.clone(),
            is_solid: state.is_solid,
            orientation: state.orientation,
            guide_rail: state.guide_rail.clone(),
            profile_scaling: state.profile_scaling,
            extent: state.extent,
            is_direction_flipped: state.is_direction_flipped,
            guide_surfaces: state.guide_surfaces.clone(),
            solid_body: state.solid_body,
            participant_bodies: state.participant_bodies.clone(),
            distance_one: read(if state.sides.ahead {
                state.along_distance
            } else {
                state.against_distance
            })?,
            distance_two: read(state.against_distance)?,
            twist_angle: read(state.twist_angle)?,
            taper_angle: read(state.taper_angle)?,
            ..SweepFeatureInput::default()
        };
        compute::plan(comp, inputs, &input)
    });
    if let Some(op) = comp.sweep_state(id).map(SweepState::operation) {
        record_faces(comp, id, op);
    }
}

fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
    recompute(comp, id);
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;
    use crate::error::FeatureErrorCode;
    use crate::extrude::ProfileId;
    use crate::loft::{Path, PathEntity, SketchCurveId};

    fn body(i: u32) -> BodyId {
        BodyId::new(i)
    }

    fn face(i: u32) -> FaceId {
        FaceId::new(i)
    }

    fn profile_id(i: u64) -> ProfileId {
        ProfileId(ComponentId::NULL, i)
    }

    fn sketch_curve(i: u64) -> PathEntity {
        PathEntity::SketchCurve(SketchCurveId(ComponentId::NULL, i))
    }

    fn open_path() -> Path {
        Path::from_entities(vec![sketch_curve(3), sketch_curve(4)])
    }

    fn axis(i: u64) -> SweepAxisSource {
        SweepAxisSource::ConstructionAxis(ConstructionAxisId(ComponentId::NULL, i))
    }

    #[test]
    fn defaults_match_12_1() {
        let i = SweepFeatureInput::new();
        assert_eq!(i.profile(), None);
        assert_eq!(i.orientation(), SweepOrientationTypes::Perpendicular);
        assert!(i.is_solid());
        // The direction flag starts true.
        assert!(i.is_direction_flipped());
        assert!(i.is_chain_selection());
        assert_eq!(i.profile_scaling(), SweepProfileScalingOptions::Scale);
        assert_eq!(i.extent(), SweepExtentTypes::PerpendicularToPath);
        assert_eq!(
            i.solid_orientation(),
            SweepSolidOrientationTypes::Perpendicular
        );
        assert_eq!(i.distance_one().as_real(), Some(1.0));
        assert_eq!(i.distance_two().as_real(), Some(1.0));
        assert_eq!(i.taper_angle().as_real(), Some(0.0));
        assert_eq!(i.twist_angle().as_real(), Some(0.0));
        assert!(i.guide_surfaces().is_empty());
        assert!(i.participant_bodies().is_empty());
        assert_eq!(i.guide_rail(), None);
        assert_eq!(i.solid_body(), None);
        assert_eq!(i.solid_aligned_axis(), None);
        assert_eq!(i.solid_twist_axis(), None);
        assert!(i.path().is_empty());
        assert_eq!(i.creation_occurrence(), None);
        assert_eq!(i.target_base_feature(), None);
    }

    #[test]
    fn create_input_stores_profile_path_operation() {
        let path = open_path();
        let input = SweepFeatures::create_input(
            SweepProfile::Face(face(7)),
            path.clone(),
            FeatureOperations::CutFeatureOperation,
        );
        assert_eq!(input.profile(), Some(&SweepProfile::Face(face(7))));
        assert_eq!(input.path(), &path);
        assert_eq!(input.operation(), FeatureOperations::CutFeatureOperation);
    }

    #[test]
    fn create_input_for_solid_stores_solid_body() {
        let path = open_path();
        let input = SweepFeatures::create_input_for_solid(
            body(2),
            path.clone(),
            FeatureOperations::JoinFeatureOperation,
        );
        assert_eq!(input.solid_body(), Some(body(2)));
        assert_eq!(input.path(), &path);
        assert_eq!(input.operation(), FeatureOperations::JoinFeatureOperation);
        // The solid sweep carries no profile.
        assert_eq!(input.profile(), None);
    }

    #[test]
    fn profile_forms_accepted() {
        // §12.1: the profile accepts one Profile, one planar face, or an
        // ObjectCollection of co-planar profiles and planar faces.
        let input = SweepFeatures::create_input(
            SweepProfile::Profile(profile_id(1)),
            open_path(),
            FeatureOperations::default(),
        );
        assert_eq!(input.profile(), Some(&SweepProfile::Profile(profile_id(1))));
        // The co-planar collection form.
        let mut co = SweepFeatureInput::new();
        co.set_path(open_path());
        co.set_profile(SweepProfile::CoPlanar(vec![
            SweepProfileMember::Profile(profile_id(1)),
            SweepProfileMember::Face(face(2)),
        ]));
        match co.profile() {
            Some(SweepProfile::CoPlanar(members)) => {
                assert_eq!(members.len(), 2);
                assert_eq!(members[0], SweepProfileMember::Profile(profile_id(1)));
                assert_eq!(members[1], SweepProfileMember::Face(face(2)));
            }
            other => panic!("expected the co-planar form, got {other:?}"),
        }
    }

    #[test]
    fn add_defaults_name_and_collection() {
        let mut comp = Component::new();
        let mut input = SweepFeatureInput::new();
        input.set_path(open_path());
        let id = add_sweep(&mut comp, &mut input).unwrap();
        // The per-class running number (§23.3 pattern; the display value is the
        // class default_name "Sweep").
        assert_eq!(comp.feature(id).unwrap().name(), "Sweep1");
        let sweeps = SweepFeatures::new(&comp);
        assert_eq!(sweeps.count(), 1);
        assert_eq!(sweeps.item(0).unwrap().id(), id);
        assert!(sweeps.item(1).is_err());
        assert_eq!(sweeps.item_by_name("Sweep1").map(|f| f.id()).unwrap(), id);
        assert!(sweeps.item_by_name("Sweep2").is_none());
    }

    #[test]
    fn enum_round_trips() {
        // The four enums map their API values and reject out-of-range.
        assert_eq!(SweepOrientationTypes::Perpendicular.api_value(), 1);
        assert_eq!(
            SweepOrientationTypes::from_api_value(0),
            Some(SweepOrientationTypes::Parallel)
        );
        assert_eq!(SweepOrientationTypes::from_api_value(2), None);
        assert_eq!(SweepProfileScalingOptions::Scale.api_value(), 0);
        assert_eq!(
            SweepProfileScalingOptions::from_api_value(2),
            Some(SweepProfileScalingOptions::NoScaling)
        );
        assert_eq!(SweepProfileScalingOptions::from_api_value(3), None);
        assert_eq!(SweepExtentTypes::PerpendicularToPath.api_value(), 0);
        assert_eq!(
            SweepExtentTypes::from_api_value(1),
            Some(SweepExtentTypes::FullExtents)
        );
        assert_eq!(SweepExtentTypes::from_api_value(2), None);
        assert_eq!(SweepSolidOrientationTypes::Perpendicular.api_value(), 0);
        assert_eq!(
            SweepSolidOrientationTypes::from_api_value(2),
            Some(SweepSolidOrientationTypes::Aligned)
        );
        assert_eq!(SweepSolidOrientationTypes::from_api_value(3), None);
    }

    #[test]
    fn input_assignment_state_changes_22_1() {
        // §22.1: setting the profile cleared the solid body but kept the guide
        // surfaces; one guide surface replaced the rail; setting the rail kept
        // the solid body.
        let mut i = SweepFeatureInput::new();
        i.set_solid_body(Some(body(1)));
        i.set_guide_rail(Some(open_path()));
        assert_eq!(i.solid_body(), Some(body(1)));
        // A non-empty guide surface assignment replaces the rail.
        i.set_guide_surfaces(vec![face(1)]);
        assert_eq!(i.guide_rail(), None);
        assert_eq!(i.guide_surfaces(), &[face(1)]);
        // Setting the profile clears the solid body, keeps the guide surfaces.
        i.set_solid_body(Some(body(2)));
        i.set_profile(SweepProfile::Face(face(3)));
        assert_eq!(i.solid_body(), None);
        assert_eq!(i.guide_surfaces(), &[face(1)]);
    }

    #[test]
    fn distance_bounds_12_1() {
        let mut i = SweepFeatureInput::new();
        assert!(i.set_distance_one(ValueInput::Real(0.5)).is_ok());
        assert!(i.set_distance_one(ValueInput::Real(1.5)).is_err());
        assert!(i.set_distance_one(ValueInput::Real(-0.1)).is_err());
        assert!(i.set_distance_two(ValueInput::Real(0.0)).is_ok());
        assert!(i.set_distance_two(ValueInput::Real(1.1)).is_err());
        // An expression bypasses the set-time real check.
        i.set_distance_one(ValueInput::Expression("0.5".into()))
            .unwrap();
    }

    #[test]
    fn gated_setters_21_1d() {
        let mut comp = Component::new();
        let mut input = SweepFeatureInput::new();
        input.set_path(open_path());
        let id = add_sweep(&mut comp, &mut input).unwrap();
        // Without roll-back: every gated member fails with code 3 (§21.1d).
        let err =
            SweepFeature::set_operation(&mut comp, id, FeatureOperations::CutFeatureOperation)
                .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(SweepFeature::set_path(&mut comp, id, open_path()).is_err());
        assert!(
            SweepFeature::set_orientation(&mut comp, id, SweepOrientationTypes::Parallel).is_err()
        );
        assert!(SweepFeature::set_is_direction_flipped(&mut comp, id, false).is_err());
        assert!(
            SweepFeature::set_profile_scaling(&mut comp, id, SweepProfileScalingOptions::Stretch)
                .is_err()
        );
        assert!(SweepFeature::set_participant_bodies(&mut comp, id, vec![body(1)]).is_err());
        assert!(SweepFeature::set_extent(&mut comp, id, SweepExtentTypes::FullExtents).is_err());
        assert!(SweepFeature::set_guide_surfaces(&mut comp, id, vec![face(1)]).is_err());
        assert!(SweepFeature::set_is_chain_selection(&mut comp, id, false).is_err());
        assert!(SweepFeature::set_solid_body(&mut comp, id, Some(body(1))).is_err());
        assert!(
            SweepFeature::set_solid_orientation(&mut comp, id, SweepSolidOrientationTypes::Rigid)
                .is_err()
        );
        assert!(SweepFeature::set_solid_aligned_axis(&mut comp, id, Some(axis(1))).is_err());
        assert!(SweepFeature::set_solid_twist_axis(&mut comp, id, Some(axis(2))).is_err());
        assert!(SweepFeature::set_guide_rail(&mut comp, id, Some(open_path())).is_err());
        assert!(SweepFeature::set_profile(&mut comp, id, SweepProfile::Face(face(1))).is_err());

        // With the marker immediately before the feature: the setters run.
        comp.roll_to(id).unwrap();
        SweepFeature::set_operation(&mut comp, id, FeatureOperations::CutFeatureOperation).unwrap();
        SweepFeature::set_orientation(&mut comp, id, SweepOrientationTypes::Parallel).unwrap();
        SweepFeature::set_is_direction_flipped(&mut comp, id, false).unwrap();
        assert_eq!(
            SweepFeatures::new(&comp).item(0).unwrap().operation(),
            Some(FeatureOperations::CutFeatureOperation)
        );
        assert_eq!(
            SweepFeatures::new(&comp)
                .item(0)
                .unwrap()
                .orientation()
                .unwrap(),
            SweepOrientationTypes::Parallel
        );
        assert!(
            !SweepFeatures::new(&comp)
                .item(0)
                .unwrap()
                .is_direction_flipped()
                .unwrap()
        );
    }

    #[test]
    fn gated_readers_21_1d() {
        let mut comp = Component::new();
        let mut input = SweepFeatureInput::new();
        input.set_path(open_path());
        let id = add_sweep(&mut comp, &mut input).unwrap();
        // The ten marked properties' readers run the gate too (the
        // boundary-fill reader-gating precedent): code 3 without roll-back.
        assert!(SweepFeature::new(&comp, id).path().is_err());
        assert!(SweepFeature::new(&comp, id).orientation().is_err());
        assert!(SweepFeature::new(&comp, id).guide_rail().is_err());
        // The direction flag reads without the gate.
        assert!(SweepFeature::new(&comp, id).is_direction_flipped().unwrap());
        assert!(SweepFeature::new(&comp, id).profile_scaling().is_err());
        assert!(SweepFeature::new(&comp, id).participant_bodies().is_err());
        assert!(SweepFeature::new(&comp, id).guide_surfaces().is_err());
        assert!(SweepFeature::new(&comp, id).solid_body().is_err());
        assert!(SweepFeature::new(&comp, id).solid_orientation().is_err());
        // The unmarked readers run without the gate.
        let s = SweepFeature::new(&comp, id);
        assert_eq!(s.operation(), Some(FeatureOperations::default()));
        assert_eq!(s.extent(), Some(SweepExtentTypes::PerpendicularToPath));
        assert_eq!(s.is_chain_selection(), Some(true));
        assert_eq!(s.solid_aligned_axis(), None);
        assert_eq!(s.solid_twist_axis(), None);
        assert_eq!(s.is_solid(), Some(true));
    }

    #[test]
    fn ungated_raw_enum_setters_check_range() {
        let mut comp = Component::new();
        let mut input = SweepFeatureInput::new();
        input.set_path(open_path());
        let id = add_sweep(&mut comp, &mut input).unwrap();
        comp.roll_to(id).unwrap();
        // The raw setters run the gate first, then the enum range.
        SweepFeature::set_orientation_raw(&mut comp, id, 0).unwrap();
        assert_eq!(
            SweepFeatures::new(&comp)
                .item(0)
                .unwrap()
                .orientation()
                .unwrap(),
            SweepOrientationTypes::Parallel
        );
        let err = SweepFeature::set_orientation_raw(&mut comp, id, 5).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = SweepFeature::set_extent_raw(&mut comp, id, 9).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        SweepFeature::set_extent_raw(&mut comp, id, 1).unwrap();
        assert_eq!(
            SweepFeatures::new(&comp).item(0).unwrap().extent(),
            Some(SweepExtentTypes::FullExtents)
        );
    }

    #[test]
    fn model_parameter_handles_read_only() {
        let mut comp = Component::new();
        let mut input = SweepFeatureInput::new();
        input.set_path(open_path());
        input.set_distance_one(ValueInput::Real(0.5)).unwrap();
        input.set_taper_angle(ValueInput::Real(0.25));
        let id = add_sweep(&mut comp, &mut input).unwrap();
        {
            let s = SweepFeatures::new(&comp).item(0).unwrap();
            assert_eq!(s.id(), id);
            assert_eq!(s.distance_one().unwrap().role(), "AlongDistance");
            assert_eq!(s.distance_one().unwrap().expression(), "0.5");
            assert_eq!(s.taper_angle().unwrap().expression(), "0.25");
            // A handle-only path counts as starting at the profile: one-sided.
            assert!(s.distance_two().is_none());
        }
        // The edit path is the parameter itself (§21.1d: ModelParameter edits
        // are not gated).
        let pid = comp.sweep_state(id).unwrap().along_distance();
        comp.set_parameter_expression(
            pid,
            "0.75",
            &cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram),
        )
        .unwrap();
        let s = SweepFeatures::new(&comp).item(0).unwrap();
        assert_eq!(s.distance_one().unwrap().expression(), "0.75");
    }

    /// A straight path from (0, 0, z0) to (0, 0, z1), registered under
    /// sketch curve `id`, and a circle profile in the XY plane.
    fn line_path_and_profile(comp: &mut Component, id: u64, z0: f64, z1: f64) -> (Path, ProfileId) {
        let entity = sketch_curve(id);
        crate::paths::record_path_entity_geometry(
            entity,
            crate::paths::PathEntityGeometry::new(
                crate::brep_build::line_curve(Point3::new(0.0, 0.0, z0), Point3::new(0.0, 0.0, z1))
                    .unwrap(),
                false,
            ),
        );
        let profile = comp.add_profile(crate::extrude::ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::new(0.0, 0.0, 0.0),
            shape: crate::extrude::ProfileShape::Circle {
                center: Point3::new(0.0, 0.0, 0.0),
                radius: 0.5,
            },
        });
        (Path::from_entities(vec![entity]), profile)
    }

    /// The profile plane splits the path: a path crossing it is two-sided
    /// (distanceTwo is `AgainstDistance`); a path starting on it is ahead
    /// only; a path ending on it is behind only, and distanceOne then reads
    /// `AgainstDistance`.
    #[test]
    fn the_profile_plane_splits_the_path() {
        let mut comp = Component::new();
        let sweep = |comp: &mut Component, id: u64, z0: f64, z1: f64| {
            let (path, profile) = line_path_and_profile(comp, id, z0, z1);
            let mut input = SweepFeatures::create_input(
                SweepProfile::Profile(profile),
                path,
                FeatureOperations::NewBodyFeatureOperation,
            );
            input.set_distance_one(ValueInput::Real(0.5)).unwrap();
            input.set_distance_two(ValueInput::Real(0.25)).unwrap();
            add_sweep(comp, &mut input).unwrap()
        };
        let crossing = sweep(&mut comp, 9101, -1.0, 1.0);
        let starting = sweep(&mut comp, 9102, 0.0, 1.0);
        let ending = sweep(&mut comp, 9103, -1.0, 0.0);

        let s = SweepFeature::new(&comp, crossing);
        assert_eq!(s.distance_one().unwrap().role(), "AlongDistance");
        assert_eq!(s.distance_one().unwrap().expression(), "0.5");
        assert_eq!(s.distance_two().unwrap().role(), "AgainstDistance");
        assert_eq!(s.distance_two().unwrap().expression(), "0.25");

        let s = SweepFeature::new(&comp, starting);
        assert_eq!(s.distance_one().unwrap().role(), "AlongDistance");
        assert!(s.distance_two().is_none());

        let s = SweepFeature::new(&comp, ending);
        assert_eq!(s.distance_one().unwrap().role(), "AgainstDistance");
        assert_eq!(s.distance_one().unwrap().expression(), "0.5");
        assert!(s.distance_two().is_none());
    }

    /// With a guide rail the add sets the direction flag from the path: true
    /// when nothing lies behind the profile, false when nothing lies ahead.
    #[test]
    fn a_guide_rail_sets_the_direction_from_the_path() {
        let mut comp = Component::new();
        for (id, z0, z1, flipped) in [(9111, 0.0, 1.0, true), (9112, -1.0, 0.0, false)] {
            let (path, profile) = line_path_and_profile(&mut comp, id, z0, z1);
            let mut input = SweepFeatures::create_input(
                SweepProfile::Profile(profile),
                path,
                FeatureOperations::NewBodyFeatureOperation,
            );
            input.set_is_direction_flipped(!flipped);
            input.set_guide_rail(Some(open_path()));
            let sweep = add_sweep(&mut comp, &mut input).unwrap();
            assert_eq!(
                SweepFeature::new(&comp, sweep)
                    .is_direction_flipped()
                    .unwrap(),
                flipped
            );
        }
    }

    #[test]
    fn distance_two_null_rule_12_1() {
        // distanceTwo is null when there is a guide rail or guide surface,
        // even on a path the profile splits.
        let mut comp = Component::new();
        let mut rail = SweepFeatureInput::new();
        rail.set_path(open_path());
        rail.set_guide_rail(Some(open_path()));
        let id1 = add_sweep(&mut comp, &mut rail).unwrap();
        let mut surfaces = SweepFeatureInput::new();
        surfaces.set_path(open_path());
        surfaces.set_guide_surfaces(vec![face(1)]);
        let id2 = add_sweep(&mut comp, &mut surfaces).unwrap();
        let (path, profile) = line_path_and_profile(&mut comp, 9121, -1.0, 1.0);
        let mut plain = SweepFeatures::create_input(
            SweepProfile::Profile(profile),
            path.clone(),
            FeatureOperations::NewBodyFeatureOperation,
        );
        let id3 = add_sweep(&mut comp, &mut plain).unwrap();
        let mut railed = SweepFeatures::create_input(
            SweepProfile::Profile(profile),
            path,
            FeatureOperations::NewBodyFeatureOperation,
        );
        railed.set_guide_rail(Some(open_path()));
        let id4 = add_sweep(&mut comp, &mut railed).unwrap();
        assert!(SweepFeature::new(&comp, id1).distance_two().is_none());
        assert!(SweepFeature::new(&comp, id2).distance_two().is_none());
        assert!(SweepFeature::new(&comp, id3).distance_two().is_some());
        assert!(SweepFeature::new(&comp, id4).distance_two().is_none());
    }

    #[test]
    fn non_parametric_readers_return_none() {
        let mut comp = Component::new_direct();
        let mut input = SweepFeatureInput::new();
        input.set_path(open_path());
        let id = add_sweep(&mut comp, &mut input).unwrap();
        let s = SweepFeatures::new(&comp).item(0).unwrap();
        assert_eq!(s.id(), id);
        assert_eq!(s.operation(), None);
        assert_eq!(s.is_solid(), None);
        assert_eq!(s.distance_one(), None);
        assert_eq!(s.taper_angle(), None);
        // The ungated structural readers are None without a state.
        assert_eq!(s.extent(), None);
        assert_eq!(s.solid_aligned_axis(), None);
    }

    #[test]
    fn face_collections_empty() {
        let mut comp = Component::new();
        let mut input = SweepFeatureInput::new();
        input.set_path(open_path());
        let id = add_sweep(&mut comp, &mut input).unwrap();
        let s = SweepFeatures::new(&comp).item(0).unwrap();
        assert_eq!(s.id(), id);
        assert!(s.start_faces().is_empty());
        assert!(s.end_faces().is_empty());
        assert!(s.side_faces().is_empty());
    }

    #[test]
    fn target_base_feature_check_l_138() {
        // The target must be a base feature (code 3 otherwise).
        let mut comp = Component::new();
        let extrude = comp.add_feature(FeatureClass::Extrude);
        let mut input = SweepFeatureInput::new();
        input.set_path(open_path());
        input.set_target_base_feature(Some(extrude));
        let err = add_sweep(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // A live base feature in edit mode is accepted.
        let mut base_comp = Component::new();
        let base = crate::base_feature::BaseFeatureFeatures::add(&mut base_comp).unwrap();
        crate::base_feature::BaseFeature::start_edit(&mut base_comp, base);
        let mut ok_input = SweepFeatureInput::new();
        ok_input.set_path(open_path());
        ok_input.set_target_base_feature(Some(base));
        assert!(add_sweep(&mut base_comp, &mut ok_input).is_ok());
    }

    #[test]
    fn axis_sources_accepted() {
        let mut comp = Component::new();
        let mut input = SweepFeatureInput::new();
        input.set_path(open_path());
        input.set_solid_aligned_axis(Some(SweepAxisSource::SketchLine(SketchCurveId(
            ComponentId::NULL,
            1,
        ))));
        input.set_solid_twist_axis(Some(SweepAxisSource::Face(face(2))));
        let id = add_sweep(&mut comp, &mut input).unwrap();
        let s = SweepFeatures::new(&comp).item(0).unwrap();
        assert_eq!(s.id(), id);
        assert!(matches!(
            s.solid_aligned_axis(),
            Some(SweepAxisSource::SketchLine(_))
        ));
        assert!(matches!(
            s.solid_twist_axis(),
            Some(SweepAxisSource::Face(_))
        ));
    }

    #[test]
    fn a_body_a_remove_has_removed_is_refused() {
        // §3.5: a participant or solid body an active Remove has removed is
        // absent from the end of the Remove onward: add and the gated
        // setters refuse it (code 3); rolled back before the Remove it is an
        // input again.
        let mut comp = Component::new();
        let gone = body(9);
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        let mut input = SweepFeatureInput::new();
        input.set_path(open_path());
        input.set_participant_bodies(vec![gone]);
        let err = add_sweep(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let mut solid = SweepFeatures::create_input_for_solid(
            gone,
            open_path(),
            FeatureOperations::NewBodyFeatureOperation,
        );
        let err = add_sweep(&mut comp, &mut solid).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        let mut ok = SweepFeatureInput::new();
        ok.set_path(open_path());
        let id = add_sweep(&mut comp, &mut ok).unwrap();
        comp.roll_to(id).unwrap();
        let err = SweepFeature::set_participant_bodies(&mut comp, id, vec![gone]).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = SweepFeature::set_solid_body(&mut comp, id, Some(gone)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        assert!(add_sweep(&mut comp, &mut solid).is_ok());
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
        let mut input = SweepFeatureInput::new();
        input.set_path(open_path());
        input.set_creation_occurrence(Some(occurrence));
        let err = add_sweep(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        assert!(add_sweep(&mut comp, &mut input).is_ok());
    }
}
