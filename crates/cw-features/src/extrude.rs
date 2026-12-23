//! The Extrude family (§5): `ExtrudeFeatures` (§5.1), `ExtrudeFeatureInput` (§5.2),
//! `ExtrudeFeature` (§5.3) and the extent-validation orders of §5.4.
//!
//! Settled behaviors encoded here (with the fixture that settled them):
//!
//! - `add` without an extent fails with code **2** in the creation routine (U-EX4, §5.2
//!   check 0);
//! - `addSimple` stores a negative distance **negative** (U-EX2: −2 cm stays −20.00 mm,
//!   start-plane normal +Z; parameters d1 AlongDistance, d2 TaperAngle 0°);
//! - input `setOneSideExtent` order (§5.4): null extent → 3 unchanged; symmetric direction
//!   → 3 unchanged (message points to `setSymmetricExtent`); then the whole extent state is
//!   reset, side one stored, direction stored, null taper replaced by a real 0.0;
//! - feature `setOneSideExtent` order (§5.4): null extent → 3; direction above 2 → 3 (this
//!   first check lets `SymmetricExtentDirection` through); null taper → 3; no live
//!   parametric extrude → false without error; roll-back gate; the change is applied by
//!   rebuilding an input and calling its own `setOneSideExtent`, which rejects the symmetric
//!   direction with 3 — the call then returns false and the model is unchanged (U-EX3);
//! - thin extrude Side1 on a closed profile: radii 1 → 0.8 for r=1, t=0.2 (volume 1.08π),
//!   4×4 square Side1 0.2 over height 3 → volume 9.12; thicknesses 0/−0.2/3 pass
//!   `setThinExtrude` but `add` fails with 3 (U-EX5: first two `ASM_API_FAILED`, third
//!   `ASM_LOP_OFF_BAD_OFFSET`; parameters d1–d3 Side1WallThickness/AlongDistance/
//!   TaperAngle);
//! - `extentOne`/`extentTwo` **getters** of the input fail with code **2** when that side
//!   has no stored extent (§24.7); the feature's `extentTwo` getter returns null for
//!   one-sided extents and setting it fails (§5.3);
//! - enumeration of the typed collection is in creation order even after a timeline reorder
//!   (U-GEN1).
//!
//! Bodies, profiles and planes are opaque references owned by other layers (the geometry
//! and BRep layers); this module carries the ids and the settled API behavior around them.

use crate::error::FeatureError;
use crate::extent::{
    ExtentDefinition, ExtentDirection, ExtentEntity, ExtentId, ValueInput, Vector3D,
};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::{ModelParameter, ParamId};
use cw_math::{Point3, Vector3};

// ---------------------------------------------------------------------------
// §2 enums
// ---------------------------------------------------------------------------

/// `FeatureOperations` (§2): values count up from 0.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum FeatureOperations {
    #[default]
    JoinFeatureOperation = 0,
    CutFeatureOperation = 1,
    IntersectFeatureOperation = 2,
    NewBodyFeatureOperation = 3,
    NewComponentFeatureOperation = 4,
}

impl FeatureOperations {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range (0..=4) gives `None` (the
    /// enum setters fail with code 3 outside the range, §24.7).
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::JoinFeatureOperation),
            1 => Some(Self::CutFeatureOperation),
            2 => Some(Self::IntersectFeatureOperation),
            3 => Some(Self::NewBodyFeatureOperation),
            4 => Some(Self::NewComponentFeatureOperation),
            _ => None,
        }
    }
}

/// `ThinExtrudeWallLocation` (§2): wall placement relative to the profile curve and the
/// side normal (§5.5: `Side1` offsets inward on a closed sketch circle, U-EX5).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum ThinExtrudeWallLocation {
    #[default]
    Side1 = 0,
    Center = 1,
    Side2 = 2,
}

impl ThinExtrudeWallLocation {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Side1),
            1 => Some(Self::Center),
            2 => Some(Self::Side2),
            _ => None,
        }
    }
}

/// `FeatureExtentTypes` (§2): the created feature's extent type.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum FeatureExtentTypes {
    #[default]
    OneSideFeatureExtentType = 0,
    TwoSidesFeatureExtentType = 1,
    SymmetricFeatureExtentType = 2,
}

impl FeatureExtentTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

// ---------------------------------------------------------------------------
// Profiles (opaque references; the geometry layer owns the shapes)
// ---------------------------------------------------------------------------

/// An opaque profile reference, allocated by the component's profile arena and carrying
/// that component's id (finding 2: owner-qualified handles). `createInput` accepts a
/// single Profile, a single planar BRepFace, a single SketchText, or an ObjectCollection
/// mixing them (all members co-planar); this layer carries the resolved reference only.
/// The allocation index is wide (u64) and checked on allocation (finding 14).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ProfileId(pub(crate) crate::component::ComponentId, pub(crate) u64);

impl ProfileId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u64 {
        self.1
    }

    /// The component that allocated this id.
    #[inline]
    #[must_use]
    pub const fn component(self) -> crate::component::ComponentId {
        self.0
    }
}

/// The cross-section shape of a profile, for the compute layer (§5, dispatch item 4).
#[derive(Clone, Debug)]
pub enum ProfileShape {
    /// A circle in the profile plane.
    Circle {
        /// The circle's center (the profile-plane origin).
        center: Point3,
        /// The radius, in the internal length unit (cm).
        radius: f64,
    },
    /// A polygon through the given points (in order), in the profile plane.
    Polygon {
        /// The vertices, in order.
        points: Vec<Point3>,
        /// Whether the profile is closed (a thin extrude needs a closed profile).
        closed: bool,
    },
    /// A profile this layer cannot resolve: `add` fails with code 3 (§5.2 creation check 4).
    Unresolved,
}

/// The geometry of a profile: the sketch-plane normal, the profile-plane origin and the
/// cross-section shape.
#[derive(Clone, Debug)]
pub struct ProfileGeometry {
    /// The normal of the profile's sketch plane (a positive extent follows it, §5.2).
    pub normal: Vector3,
    /// The origin of the profile plane (the circle center for a circle profile).
    pub origin: Point3,
    /// The cross-section shape.
    pub shape: ProfileShape,
}

// ---------------------------------------------------------------------------
// Stored extrude state (Component side table, indexed by FeatureId)
// ---------------------------------------------------------------------------

/// The thin-extrude options of a feature (§5.2/§5.3/§5.5). On the feature the wall
/// thicknesses are `ModelParameter`s (allocated on demand); on the input they are
/// `ValueInput`s.
#[derive(Clone, Debug, Default)]
pub struct ThinExtrudeState {
    /// `isThinExtrude`.
    pub is_thin: bool,
    /// Wall placement of side one.
    pub location_one: ThinExtrudeWallLocation,
    /// Wall placement of side two (only applies to two-sided extents).
    pub location_two: ThinExtrudeWallLocation,
    /// Side-one wall thickness parameter.
    pub thickness_one: Option<ParamId>,
    /// Side-two wall thickness parameter.
    pub thickness_two: Option<ParamId>,
}

/// The persisted state of an extrude feature (§5.3 "Persisted state": the profile
/// references, operation, start extent, extent(s), taper parameters, participant bodies,
/// thin-wall options, and isSolid). Stored in the component's extrude-state table, indexed
/// by [`FeatureId`], so the generic [`Feature`] stays class-free.
#[derive(Clone, Debug, Default)]
pub struct ExtrudeState {
    /// The profile reference (`None` for a non-parametric feature's null read-back).
    pub profile: Option<ProfileId>,
    /// The feature operation.
    pub operation: FeatureOperations,
    /// The solid/surface choice made at creation (get only afterwards).
    pub is_solid: bool,
    /// The start extent definition (profile plane, offset or from-entity), in the extent
    /// arena.
    pub start_extent: Option<ExtentId>,
    /// Side one's extent definition, in the extent arena.
    pub extent_one: Option<ExtentId>,
    /// Side two's extent definition, in the extent arena (one-sided: none).
    pub extent_two: Option<ExtentId>,
    /// Side one's extent direction.
    pub direction_one: ExtentDirection,
    /// Side two's extent direction.
    pub direction_two: ExtentDirection,
    /// The one-sided (or symmetric, or side-one) taper parameter; `None` for a non-
    /// parametric feature.
    pub taper_one: Option<ParamId>,
    /// The side-two taper parameter (`None` for one-sided extents).
    pub taper_two: Option<ParamId>,
    /// Whether the extent state is symmetric about the profile (`setSymmetricExtent` gives
    /// `extentType = SymmetricFeatureExtentType`).
    pub symmetric: bool,
    /// `isFullLength` of the symmetric extent.
    pub is_full_length: bool,
    /// The symmetric extent definition, in the extent arena (non-null only when
    /// `symmetric`).
    pub symmetric_extent: Option<ExtentId>,
    /// The bodies affected by Cut or Intersect (opaque body references). Empty (the
    /// default, unset) selects every intersected body (U-EX8).
    pub participant_bodies: Vec<u32>,
    /// The thin-extrude options.
    pub thin: ThinExtrudeState,
}

impl ExtrudeState {
    /// The feature's `extentType` (§5.3): symmetric, two-sided or one-sided.
    #[must_use]
    pub const fn extent_type(&self) -> FeatureExtentTypes {
        if self.symmetric {
            FeatureExtentTypes::SymmetricFeatureExtentType
        } else if self.extent_two.is_some() {
            FeatureExtentTypes::TwoSidesFeatureExtentType
        } else {
            FeatureExtentTypes::OneSideFeatureExtentType
        }
    }

    /// Whether the extent state has two sides (`hasTwoExtents`).
    #[must_use]
    pub const fn has_two_extents(&self) -> bool {
        self.extent_two.is_some()
    }
}

// ---------------------------------------------------------------------------
// ExtrudeFeatureInput (§5.2)
// ---------------------------------------------------------------------------

/// The input's thin-extrude options: wall thicknesses are `ValueInput`s until `add`
/// allocates the parameters.
#[derive(Clone, Debug, Default)]
pub struct ThinExtrudeInput {
    /// `isThinExtrude`.
    pub is_thin: bool,
    /// Side-one wall location.
    pub location_one: ThinExtrudeWallLocation,
    /// Side-two wall location.
    pub location_two: ThinExtrudeWallLocation,
    /// Side-one wall thickness.
    pub thickness_one: Option<ValueInput>,
    /// Side-two wall thickness (two-sided extents only).
    pub thickness_two: Option<ValueInput>,
}

/// `ExtrudeFeatureInput` (§5.2). Initial state after `createInput`: the profile and
/// operation as passed; `isSolid = true`; `startExtent` = the profile plane
/// (`ProfilePlaneStartDefinition`); `taperAngle` = 0; `isThinExtrude = false`; no extent
/// defined (`add` without an extent fails with code 2, U-EX4).
///
/// The extent definitions are owned by value; `add` moves them into the component's extent
/// arena. The input carries no borrow of the component, so it can be rebuilt from a feature
/// during the edit path (§5.4).
#[derive(Clone, Debug)]
pub struct ExtrudeFeatureInput {
    /// The profile reference.
    pub profile: Option<ProfileId>,
    /// The feature operation.
    pub operation: FeatureOperations,
    /// `isSolid` (default true). False gives an open surface with no end caps.
    pub is_solid: bool,
    /// The retired one-sided/symmetric taper (initially a real 0).
    pub taper_angle: ValueInput,
    /// The start extent (default: the profile plane).
    pub start_extent: Option<ExtentDefinition>,
    /// Side one's extent.
    pub extent_one: Option<ExtentDefinition>,
    /// Side two's extent.
    pub extent_two: Option<ExtentDefinition>,
    /// Side one's direction.
    pub direction_one: ExtentDirection,
    /// Side two's direction.
    pub direction_two: ExtentDirection,
    /// Side one's taper (`None` until set; a null taper means a real 0.0 when stored).
    pub taper_one: Option<ValueInput>,
    /// Side two's taper.
    pub taper_two: Option<ValueInput>,
    /// Whether the extent state is symmetric (`setSymmetricExtent`).
    pub symmetric: bool,
    /// `isFullLength` of the symmetric extent.
    pub is_full_length: bool,
    /// The thin-extrude options.
    pub thin: ThinExtrudeInput,
    /// The bodies affected by Cut or Intersect (opaque references). Empty = every
    /// intersected body (U-EX8).
    pub participant_bodies: Vec<u32>,
    /// The target base feature (§1.4), checked at `add` (creation check 1).
    pub target_base_feature: Option<FeatureId>,
    /// The creation occurrence (§1.5).
    pub creation_occurrence: Option<crate::assembly::OccurrenceId>,
    /// Whether the design the input was created in is parametric (two-sided and "all"
    /// extent methods fail for non-parametric designs).
    pub design_parametric: bool,
    /// The feature this input edits (`None` for a fresh input); the edit path re-executes
    /// through the creation checks of §5.2 (check 3 rejects `NewComponentFeatureOperation`
    /// for edits).
    pub edit_of: Option<FeatureId>,
}

impl ExtrudeFeatureInput {
    /// Builds a fresh input as `createInput` does (§5.2 initial state).
    pub(crate) fn new(
        profile: Option<ProfileId>,
        operation: FeatureOperations,
        design_parametric: bool,
    ) -> Self {
        Self {
            profile,
            operation,
            is_solid: true,
            taper_angle: ValueInput::Real(0.0),
            // Default: the profile plane (ProfilePlaneStartDefinition).
            start_extent: Some(ExtentDefinition::create_profile_plane_start()),
            extent_one: None,
            extent_two: None,
            direction_one: ExtentDirection::Positive,
            direction_two: ExtentDirection::Negative,
            taper_one: None,
            taper_two: None,
            symmetric: false,
            is_full_length: false,
            thin: ThinExtrudeInput::default(),
            participant_bodies: Vec::new(),
            target_base_feature: None,
            creation_occurrence: None,
            design_parametric,
            edit_of: None,
        }
    }

    /// `profile` (get/set): accepts a profile, planar face, coplanar collection or
    /// SketchText (U-EX7 — the text acceptance is a geometry-layer fact; this layer
    /// carries the resolved reference).
    #[must_use]
    pub const fn profile(&self) -> Option<ProfileId> {
        self.profile
    }

    /// Sets the profile; a null profile fails with code 3 (§24.7).
    pub fn set_profile(&mut self, profile: Option<ProfileId>) -> Result<(), FeatureError> {
        let Some(profile) = profile else {
            return Err(FeatureError::NullArgument("profile"));
        };
        self.profile = Some(profile);
        Ok(())
    }

    /// `operation` (get/set). Out-of-range values fail with code 3 (§24.7); the raw
    /// integer path goes through [`FeatureOperations::from_api_value`].
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// Sets the operation from the raw API integer; out of range (0..=4) fails with code 3.
    pub fn set_operation_raw(&mut self, value: i32) -> Result<(), FeatureError> {
        match FeatureOperations::from_api_value(value) {
            Some(op) => {
                self.operation = op;
                Ok(())
            }
            None => Err(FeatureError::EnumOutOfRange("FeatureOperations")),
        }
    }

    /// `taperAngle` (get/set). **RETIRED** (still works): taper for one-sided or symmetric
    /// extents, or side one of a two-sided extent. Initially 0. Negative tapers inward;
    /// positive tapers outward.
    #[must_use]
    pub const fn taper_angle(&self) -> &ValueInput {
        &self.taper_angle
    }

    /// Sets the retired taper; a null argument fails with code 3 (§24.7).
    pub fn set_taper_angle(&mut self, taper: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(taper) = taper else {
            return Err(FeatureError::NullArgument("taperAngle"));
        };
        self.taper_angle = taper;
        Ok(())
    }

    /// `isSolid` (get/set). Default true. False gives an open surface with no end caps.
    #[must_use]
    pub const fn is_solid(&self) -> bool {
        self.is_solid
    }

    /// Sets `isSolid`.
    pub const fn set_is_solid(&mut self, is_solid: bool) {
        self.is_solid = is_solid;
    }

    /// `targetBaseFeature` (get/set, §1.4).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// Sets the target base feature.
    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }

    /// `creationOccurrence` (get/set, §1.5).
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<crate::assembly::OccurrenceId> {
        self.creation_occurrence
    }

    /// Sets the creation occurrence.
    pub const fn set_creation_occurrence(
        &mut self,
        occurrence: Option<crate::assembly::OccurrenceId>,
    ) {
        self.creation_occurrence = occurrence;
    }

    /// `startExtent` (get). Default: the profile plane. Can be set to
    /// `OffsetStartDefinition` (M-Z) or `FromEntityStartDefinition` (4.5).
    #[must_use]
    pub const fn start_extent(&self) -> Option<&ExtentDefinition> {
        self.start_extent.as_ref()
    }

    /// Sets the start extent; a null argument fails with code 3 (§24.7).
    pub fn set_start_extent(
        &mut self,
        start: Option<ExtentDefinition>,
    ) -> Result<(), FeatureError> {
        let Some(start) = start else {
            return Err(FeatureError::NullArgument("startExtent"));
        };
        self.start_extent = Some(start);
        Ok(())
    }

    /// `setOneSideExtent(extent, direction, taperAngle=null)` (§5.2, order settled in
    /// §5.4 for the input):
    ///
    /// 1. null `extent` → code 3, the input is unchanged;
    /// 2. `SymmetricExtentDirection` → code 3 (the message points the caller to
    ///    `setSymmetricExtent`), the input is unchanged. Out-of-range integer directions
    ///    are not checked here (the raw integer path goes through the enum);
    /// 3. the extent state is **reset** (every previously stored extent, taper and to-entity
    ///    object of both sides and the side flags are released) and the extent is stored as
    ///    side one; an extent of any kind other than Distance/ToEntity/ThroughAll/
    ///    Symmetric is stored without further processing (at `add` it takes the plain
    ///    distance branch with a zero distance, §5.4);
    /// 4. the direction is stored; a null `taperAngle` is replaced by a real-valued
    ///    `ValueInput` of 0.0, otherwise the given value is kept.
    ///
    /// An internal failure in step 3 would give code 2 **after** the reset, so a failed call
    /// can leave the input reset (§5.4); no such failure is modelled.
    pub fn set_one_side_extent(
        &mut self,
        extent: Option<ExtentDefinition>,
        direction: ExtentDirection,
        taper_angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        // 1. null extent: code 3, unchanged.
        let Some(extent) = extent else {
            return Err(FeatureError::NullArgument("extent"));
        };
        // 2. symmetric direction: code 3, unchanged.
        if direction == ExtentDirection::Symmetric {
            return Err(FeatureError::InvalidArgument(
                "a symmetric direction is not valid here; use setSymmetricExtent",
            ));
        }
        // 3. reset the whole extent state, then store side one.
        self.reset_extent_state();
        self.extent_one = Some(extent);
        // 4. direction stored; null taper becomes a real 0.0.
        self.direction_one = direction;
        self.taper_one = Some(taper_angle.unwrap_or(ValueInput::Real(0.0)));
        Ok(true)
    }

    /// `setTwoSidesExtent(sideOneExtent, sideTwoExtent, sideOneTaperAngle=null,
    /// sideTwoTaperAngle=null)` (§5.2): independent extent and taper per side; null tapers
    /// mean 0. Null extents fail with code 3 (§24.7). Side one is positive (along the sketch
    /// normal), side two negative (the two-sided convention of §5.4).
    pub fn set_two_sides_extent(
        &mut self,
        side_one: Option<ExtentDefinition>,
        side_two: Option<ExtentDefinition>,
        side_one_taper: Option<ValueInput>,
        side_two_taper: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(side_one) = side_one else {
            return Err(FeatureError::NullArgument("sideOneExtent"));
        };
        let Some(side_two) = side_two else {
            return Err(FeatureError::NullArgument("sideTwoExtent"));
        };
        self.reset_extent_state();
        self.extent_one = Some(side_one);
        self.extent_two = Some(side_two);
        self.direction_one = ExtentDirection::Positive;
        self.direction_two = ExtentDirection::Negative;
        self.taper_one = Some(side_one_taper.unwrap_or(ValueInput::Real(0.0)));
        self.taper_two = Some(side_two_taper.unwrap_or(ValueInput::Real(0.0)));
        Ok(true)
    }

    /// `setSymmetricExtent(distance, isFullLength, taperAngle=null)` (§5.4,
    /// `ExtrudeFeatureInput.setSymmetricExtent`): a null `distance` fails with code 3;
    /// otherwise the extent state is
    /// reset, the symmetric flag and `isFullLength` are stored, the direction is set to
    /// `SymmetricExtentDirection`, and a null taper becomes a real 0.0.
    /// `isFullLength=true` means `distance` is the total length; false means it is half.
    /// One taper is used on both sides. The created feature gets
    /// `extentType = SymmetricFeatureExtentType`.
    pub fn set_symmetric_extent(
        &mut self,
        distance: Option<ValueInput>,
        is_full_length: bool,
        taper_angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.reset_extent_state();
        self.symmetric = true;
        self.is_full_length = is_full_length;
        self.direction_one = ExtentDirection::Symmetric;
        self.extent_one = Some(ExtentDefinition::create_symmetric(
            Some(distance),
            is_full_length,
        ));
        self.taper_one = Some(taper_angle.unwrap_or(ValueInput::Real(0.0)));
        Ok(true)
    }

    /// The reset of step 3 of the input `setOneSideExtent` (it releases every
    /// previously stored extent, taper and to-entity object of both sides and clears the
    /// side flags).
    fn reset_extent_state(&mut self) {
        self.extent_one = None;
        self.extent_two = None;
        self.direction_one = ExtentDirection::Positive;
        self.direction_two = ExtentDirection::Negative;
        self.taper_one = None;
        self.taper_two = None;
        self.symmetric = false;
        self.is_full_length = false;
    }

    /// `extentOne` (get): the one-sided extent, or side one. **Fails with code 2** (null)
    /// when no extent is stored (§24.7 — the input's ordinary state on a new input).
    pub fn extent_one(&self) -> Result<Option<&ExtentDefinition>, FeatureError> {
        match self.extent_one.as_ref() {
            Some(extent) => Ok(Some(extent)),
            None => Err(FeatureError::InternalValidation("extentOne")),
        }
    }

    /// `extentTwo` (get): side two. **Null for one-sided extents** — reading it then fails
    /// with code 2 (§24.7).
    pub fn extent_two(&self) -> Result<Option<&ExtentDefinition>, FeatureError> {
        match self.extent_two.as_ref() {
            Some(extent) => Ok(Some(extent)),
            None => Err(FeatureError::InternalValidation("extentTwo")),
        }
    }

    /// `taperAngleOne` (get).
    #[must_use]
    pub const fn taper_angle_one(&self) -> Option<&ValueInput> {
        self.taper_one.as_ref()
    }

    /// `taperAngleTwo` (get). Null for one-sided extents.
    #[must_use]
    pub const fn taper_angle_two(&self) -> Option<&ValueInput> {
        self.taper_two.as_ref()
    }

    /// `hasTwoExtents` (get): when false, ignore `extentTwo` and `taperAngleTwo`.
    #[must_use]
    pub const fn has_two_extents(&self) -> bool {
        self.extent_two.is_some()
    }

    /// `setDistanceExtent(isSymmetric, distance)` (**RETIRED**, still works). With
    /// `isSymmetric=false`, the sign of `distance` sets the direction. Null distance fails
    /// with code 3 (§24.7).
    pub fn set_distance_extent(
        &mut self,
        is_symmetric: bool,
        distance: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.reset_extent_state();
        self.extent_one = Some(ExtentDefinition::create_distance(Some(distance))?);
        if is_symmetric {
            // The retired symmetric distance uses the half length (§5.2 ordering rules).
            self.symmetric = true;
            self.is_full_length = false;
            self.direction_one = ExtentDirection::Symmetric;
        }
        Ok(true)
    }

    /// `setTwoSidesDistanceExtent(distanceOne, distanceTwo)` (**RETIRED**). Fails for
    /// non-parametric designs (§5.2). Null distances fail with code 3 (§24.7).
    pub fn set_two_sides_distance_extent(
        &mut self,
        distance_one: Option<ValueInput>,
        distance_two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        if !self.design_parametric {
            return Err(FeatureError::InvalidArgument(
                "a two-sided distance extent is not valid in a direct design",
            ));
        }
        let Some(distance_one) = distance_one else {
            return Err(FeatureError::NullArgument("distanceOne"));
        };
        let Some(distance_two) = distance_two else {
            return Err(FeatureError::NullArgument("distanceTwo"));
        };
        self.reset_extent_state();
        self.extent_one = Some(ExtentDefinition::create_distance(Some(distance_one))?);
        self.extent_two = Some(ExtentDefinition::create_distance(Some(distance_two))?);
        self.direction_one = ExtentDirection::Positive;
        self.direction_two = ExtentDirection::Negative;
        Ok(true)
    }

    /// `setAllExtent(direction)` (**RETIRED**). Through-all: positive, negative, or
    /// symmetric. Fails for non-parametric designs (§5.2).
    pub fn set_all_extent(&mut self, direction: ExtentDirection) -> Result<bool, FeatureError> {
        if !self.design_parametric {
            return Err(FeatureError::InvalidArgument(
                "a through-all extent is not valid in a direct design",
            ));
        }
        self.reset_extent_state();
        self.extent_one = Some(ExtentDefinition::create_through_all());
        self.direction_one = direction;
        Ok(true)
    }

    /// `setOneSideToExtent(toEntity, matchShape, directionHint=null)` (**RETIRED**).
    /// `toEntity` is a BRepBody, BRepFace, BRepVertex, ConstructionPlane, or
    /// ConstructionPoint. `matchShape=true` extends the target to fully intersect the
    /// extrusion. A null `toEntity` fails with code 3 (§24.7). Otherwise the extent state is
    /// reset, the entity and `matchShape` are stored, the direction is set to Positive, and
    /// a `ToEntityExtentDefinition` built from the entity is stored as side one (§5.6).
    ///
    /// When `directionHint` is null, the API probes the model from the
    /// profile's center point along the normal and switches to Negative when the returned
    /// point lies less than 1e-6 along the normal from the center (U-EX6); the hint path
    /// compares the hint with the profile plane (exact comparison:
    /// `UNCERTAIN.md`). This layer stores the hint and the resolved direction the compute
    /// layer re-derives from the geometry; the modeled default direction is Positive.
    pub fn set_one_side_to_extent(
        &mut self,
        to_entity: Option<ExtentEntity>,
        _match_shape: bool,
        direction_hint: Option<Vector3D>,
    ) -> Result<bool, FeatureError> {
        let Some(entity) = to_entity else {
            return Err(FeatureError::NullArgument("toEntity"));
        };
        self.reset_extent_state();
        self.direction_one = ExtentDirection::Positive;
        let mut definition = ExtentDefinition::create_to_entity(Some(entity), true, None)?;
        definition.set_to_entity_direction_hint(direction_hint)?;
        // matchShape is the ToEntityExtentDefinition's chained/minimum-solution family;
        // the settled factory defaults are isChained=true, isMinimumSolution=true.
        self.extent_one = Some(definition);
        Ok(true)
    }

    /// `setTwoSidesToExtent(toEntityOne, toEntityTwo, matchShape)` (**RETIRED**). Fails for
    /// non-parametric designs (§5.2). Null entities fail with code 3 (§24.7).
    pub fn set_two_sides_to_extent(
        &mut self,
        to_entity_one: Option<ExtentEntity>,
        to_entity_two: Option<ExtentEntity>,
        _match_shape: bool,
    ) -> Result<bool, FeatureError> {
        if !self.design_parametric {
            return Err(FeatureError::InvalidArgument(
                "a two-sided to-entity extent is not valid in a direct design",
            ));
        }
        let Some(one) = to_entity_one else {
            return Err(FeatureError::NullArgument("toEntityOne"));
        };
        let Some(two) = to_entity_two else {
            return Err(FeatureError::NullArgument("toEntityTwo"));
        };
        self.reset_extent_state();
        self.extent_one = Some(ExtentDefinition::create_to_entity(Some(one), true, None)?);
        self.extent_two = Some(ExtentDefinition::create_to_entity(Some(two), true, None)?);
        self.direction_one = ExtentDirection::Positive;
        self.direction_two = ExtentDirection::Negative;
        Ok(true)
    }

    /// `participantBodies` (get/set): bodies affected by Cut or Intersect. By default
    /// (unset) every intersected body takes part; an empty list also selects every
    /// intersected body (U-EX8). A null argument fails with code 3 (§24.7).
    #[must_use]
    pub fn participant_bodies(&self) -> &[u32] {
        &self.participant_bodies
    }

    /// Sets the participant bodies; a null argument fails with code 3 (§24.7).
    pub fn set_participant_bodies(&mut self, bodies: Option<Vec<u32>>) -> Result<(), FeatureError> {
        let Some(bodies) = bodies else {
            return Err(FeatureError::NullArgument("participantBodies"));
        };
        self.participant_bodies = bodies;
        Ok(())
    }

    /// `isThinExtrude` (get/set). Default false. Setting false turns it back into a regular
    /// extrude (the thin options are cleared).
    #[must_use]
    pub const fn is_thin_extrude(&self) -> bool {
        self.thin.is_thin
    }

    /// Sets `isThinExtrude`; false clears the thin options.
    pub fn set_is_thin_extrude(&mut self, is_thin: bool) {
        self.thin.is_thin = is_thin;
        if !is_thin {
            self.thin = ThinExtrudeInput::default();
        }
    }

    /// `setThinExtrude(thinExtrudeWallLocationOne, thinExtrudeWallThicknessOne,
    /// thinExtrudeWallLocationTwo=Side1, thinExtrudeWallThicknessTwo=null)` (§5.2): valid
    /// only while `isThinExtrude` is false (already thin → code 3). The two side-two
    /// arguments apply only to two-sided extents and are ignored for one-sided ones. Null
    /// thickness arguments fail with code 3 (§24.7); the side-two thickness default null is
    /// the unset state. The settled fixtures confirm `setThinExtrude` itself passes for
    /// every thickness (0, −0.2, 3 on the square) — the failures are at `add` (U-EX5).
    pub fn set_thin_extrude(
        &mut self,
        location_one: ThinExtrudeWallLocation,
        thickness_one: Option<ValueInput>,
        location_two: ThinExtrudeWallLocation,
        thickness_two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        if self.thin.is_thin {
            return Err(FeatureError::InvalidArgument(
                "setThinExtrude is valid only while isThinExtrude is false",
            ));
        }
        let Some(thickness_one) = thickness_one else {
            return Err(FeatureError::NullArgument("thinExtrudeWallThicknessOne"));
        };
        // The side-two thickness is checked only when the extent is two-sided; for
        // one-sided extents the side-two arguments are ignored (§5.2).
        if self.has_two_extents() && thickness_two.is_none() {
            return Err(FeatureError::NullArgument("thinExtrudeWallThicknessTwo"));
        }
        self.thin.is_thin = true;
        self.thin.location_one = location_one;
        self.thin.location_two = location_two;
        self.thin.thickness_one = Some(thickness_one);
        self.thin.thickness_two = thickness_two;
        Ok(true)
    }

    /// `thinExtrudeWallLocationOne` / `thinExtrudeWallLocationTwo` (get/set, each).
    #[must_use]
    pub const fn thin_location_one(&self) -> ThinExtrudeWallLocation {
        self.thin.location_one
    }

    /// Sets the side-one wall location.
    pub const fn set_thin_location_one(&mut self, location: ThinExtrudeWallLocation) {
        self.thin.location_one = location;
    }

    /// The side-two wall location.
    #[must_use]
    pub const fn thin_location_two(&self) -> ThinExtrudeWallLocation {
        self.thin.location_two
    }

    /// Sets the side-two wall location.
    pub const fn set_thin_location_two(&mut self, location: ThinExtrudeWallLocation) {
        self.thin.location_two = location;
    }

    /// `thinExtrudeWallThicknessOne` (get/set).
    #[must_use]
    pub const fn thin_thickness_one(&self) -> Option<&ValueInput> {
        self.thin.thickness_one.as_ref()
    }

    /// Sets the side-one wall thickness; a null argument fails with code 3 (§24.7).
    pub fn set_thin_thickness_one(
        &mut self,
        thickness: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let Some(thickness) = thickness else {
            return Err(FeatureError::NullArgument("thinExtrudeWallThicknessOne"));
        };
        self.thin.thickness_one = Some(thickness);
        Ok(())
    }

    /// `thinExtrudeWallThicknessTwo` (get/set).
    #[must_use]
    pub const fn thin_thickness_two(&self) -> Option<&ValueInput> {
        self.thin.thickness_two.as_ref()
    }

    /// Sets the side-two wall thickness; a null argument fails with code 3 (§24.7).
    pub fn set_thin_thickness_two(
        &mut self,
        thickness: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let Some(thickness) = thickness else {
            return Err(FeatureError::NullArgument("thinExtrudeWallThicknessTwo"));
        };
        self.thin.thickness_two = Some(thickness);
        Ok(())
    }

    /// Rebuilds an input from a stored extrude state (§5.4: the feature setters apply their
    /// change by rebuilding an input from the feature and calling the input's own setters).
    pub(crate) fn from_state(
        state: &ExtrudeState,
        design_parametric: bool,
        edit_of: Option<FeatureId>,
    ) -> Self {
        let mut input = Self::new(state.profile, state.operation, design_parametric);
        input.is_solid = state.is_solid;
        input.symmetric = state.symmetric;
        input.is_full_length = state.is_full_length;
        input.participant_bodies = state.participant_bodies.clone();
        input.direction_one = state.direction_one;
        input.direction_two = state.direction_two;
        input.thin.is_thin = state.thin.is_thin;
        input.thin.location_one = state.thin.location_one;
        input.thin.location_two = state.thin.location_two;
        input.edit_of = edit_of;
        input
    }
}

// ---------------------------------------------------------------------------
// ExtrudeFeatures (§5.1)
// ---------------------------------------------------------------------------

/// `ExtrudeFeatures` (§5.1): the typed collection of extrude features. Enumeration is in
/// **creation order** even after a timeline reorder (U-GEN1); `item`/`count`/`itemByName`
/// follow the shared collection pattern (§1.2): index out of range → code 3, a dead slot →
/// code 2, a null `itemByName` name → code 3, an unknown name → null without error.
#[derive(Clone, Copy, Debug)]
pub struct ExtrudeFeatures<'a> {
    comp: &'a crate::component::Component,
}

impl<'a> ExtrudeFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a crate::component::Component) -> Self {
        Self { comp }
    }

    /// The extrude features in creation order.
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Extrude)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§1.2): zero-based; out of range → code 3; a dead slot → code 2.
    pub fn item(&self, index: usize) -> Result<ExtrudeFeature<'a>, FeatureError> {
        let id = self
            .live_ids()
            .get(index)
            .copied()
            .ok_or(FeatureError::BadIndex)?;
        Ok(ExtrudeFeature::new(self.comp, id))
    }

    /// `count`: the live extrude count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: first exact case-sensitive match in creation order; a null name
    /// → code 3; an unknown or empty name → null without error (§1.2, §24.7).
    pub fn item_by_name(
        &self,
        name: Option<&str>,
    ) -> Result<Option<ExtrudeFeature<'a>>, FeatureError> {
        let Some(name) = name else {
            return Err(FeatureError::NullName);
        };
        if name.is_empty() {
            return Ok(None);
        }
        for id in self.live_ids() {
            if self.comp.feature(id).is_some_and(|f| f.name() == name) {
                return Ok(Some(ExtrudeFeature::new(self.comp, id)));
            }
        }
        Ok(None)
    }

    /// `createInput(profile, operation)` (§5.1): `profile` is one of a single Profile, a
    /// single planar BRepFace, a single SketchText, or an ObjectCollection mixing profiles,
    /// planar faces and sketch texts (everything in a collection must be co-planar). A null
    /// profile fails with code 3 (§24.7). Returns null on rejection (the Rust path gives an
    /// `Err`).
    pub fn create_input(
        &self,
        profile: Option<ProfileId>,
        operation: FeatureOperations,
    ) -> Result<ExtrudeFeatureInput, FeatureError> {
        let Some(profile) = profile else {
            return Err(FeatureError::NullArgument("profile"));
        };
        Ok(ExtrudeFeatureInput::new(
            Some(profile),
            operation,
            self.comp.is_parametric_component(),
        ))
    }

    /// `add(input)` (§5.1, §5.2): creates the extrusion. The creation checks run in the
    /// settled order (0–6, §5.2); the first failing check wins.
    ///
    /// An associated function (it takes the component mutably; the collection view holds
    /// an immutable borrow, so the two cannot be live at the same call site).
    pub fn add(
        comp: &mut crate::component::Component,
        input: &ExtrudeFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        crate::extrude_add::add_extrude(comp, input)
    }

    /// `addSimple(profile, distance, operation)` (§5.1): a one-shot **solid** extrude from
    /// the profile plane: a one-sided distance extent with taper 0. A positive distance goes
    /// along the sketch normal; a negative one goes opposite (the expression retains the
    /// negative sign, U-EX2). It cannot create surfaces. Null profile fails with code 3,
    /// then null distance (§24.7).
    pub fn add_simple(
        comp: &mut crate::component::Component,
        profile: Option<ProfileId>,
        distance: Option<ValueInput>,
        operation: FeatureOperations,
    ) -> Result<FeatureId, FeatureError> {
        let Some(profile) = profile else {
            return Err(FeatureError::NullArgument("profile"));
        };
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        let mut input =
            ExtrudeFeatureInput::new(Some(profile), operation, comp.is_parametric_component());
        // One-sided distance extent with taper 0; the sign of the distance sets the
        // direction (U-EX2: the negative sign is retained, not flipped).
        input.set_distance_extent(false, Some(distance))?;
        Self::add(comp, &input)
    }
}

// ---------------------------------------------------------------------------
// ExtrudeFeature (§5.3)
// ---------------------------------------------------------------------------

/// `ExtrudeFeature` (§5.3): the view over one extrude feature. Getters borrow the
/// component; the gated setters take the component mutably and run the settled orders
/// (argument checks → direct/zombie check → roll-back gate → rebuild-and-apply → re-execute,
/// §5.4).
#[derive(Clone, Copy, Debug)]
pub struct ExtrudeFeature<'a> {
    comp: &'a crate::component::Component,
    id: FeatureId,
}

impl<'a> ExtrudeFeature<'a> {
    pub(crate) const fn new(comp: &'a crate::component::Component, id: FeatureId) -> Self {
        Self { comp, id }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.id
    }

    /// The base [`Feature`] record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.id)
    }

    /// The stored extrude state, when the feature is a live extrude.
    #[must_use]
    pub fn state(&self) -> Option<&'a ExtrudeState> {
        self.comp.extrude_state(self.id)
    }

    /// `profile` (get/set). Profile, planar face or coplanar collection. **Null for
    /// non-parametric features.** A null profile assignment fails with code 3 (§24.7). The
    /// header states no roll-back requirement for this property (U-GEN3).
    #[must_use]
    pub fn profile(&self) -> Option<ProfileId> {
        self.state().and_then(|s| s.profile)
    }

    /// Sets the profile (gated, §5.4 general rule: argument checks then the gate).
    pub fn set_profile(
        &self,
        comp: &mut crate::component::Component,
        profile: Option<ProfileId>,
    ) -> Result<bool, FeatureError> {
        let Some(profile) = profile else {
            return Err(FeatureError::NullArgument("profile"));
        };
        Self::check_editable(comp, self.id)?;
        if let Some(state) = comp.extrude_state_mut(self.id) {
            state.profile = Some(profile);
        }
        Self::mark_recompute(comp, self.id);
        Ok(true)
    }

    /// `taperAngle` (**HIDDEN**): the one-sided taper `ModelParameter`. **Null for
    /// non-parametric features.**
    #[must_use]
    pub fn taper_angle(&self) -> Option<&'a ModelParameter> {
        let pid = self.state()?.taper_one?;
        self.comp.param(pid)
    }

    /// `operation` (get/set). Requires roll-back: setting even the existing operation with
    /// the marker at the end raised code 3 in D (§5.3). Out-of-range integers fail with
    /// code 3 (§24.7).
    #[must_use]
    pub fn operation(&self) -> FeatureOperations {
        self.state()
            .map_or(FeatureOperations::JoinFeatureOperation, |s| s.operation)
    }

    /// Sets the operation (gated).
    pub fn set_operation(
        &self,
        comp: &mut crate::component::Component,
        operation: FeatureOperations,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, self.id)?;
        if let Some(state) = comp.extrude_state_mut(self.id) {
            state.operation = operation;
        }
        Self::mark_recompute(comp, self.id);
        Ok(true)
    }

    /// Sets the operation from the raw API integer; out of range (0..=4) fails with code 3.
    pub fn set_operation_raw(
        &self,
        comp: &mut crate::component::Component,
        value: i32,
    ) -> Result<bool, FeatureError> {
        let Some(operation) = FeatureOperations::from_api_value(value) else {
            return Err(FeatureError::EnumOutOfRange("FeatureOperations"));
        };
        self.set_operation(comp, operation)
    }

    /// `extentDefinition` (**HIDDEN**): the feature's current extent definition. **Null for
    /// non-parametric features.**
    #[must_use]
    pub fn extent_definition(&self) -> Option<&'a ExtentDefinition> {
        let id = self.state()?.extent_one?;
        self.comp.extent(id)
    }

    /// `extentOne` (get/set **[RB on set]**). The getter returns the stored one-sided (or
    /// side-one) extent, or null for a one-sided-less state; the setter accepts a
    /// DistanceExtentDefinition, ToEntityExtentDefinition, or ThroughAllExtentDefinition.
    #[must_use]
    pub fn extent_one(&self) -> Option<&'a ExtentDefinition> {
        let id = self.state()?.extent_one?;
        self.comp.extent(id)
    }

    /// Sets side one's extent (gated; the edit re-executes through the creation checks).
    pub fn set_extent_one(
        &self,
        comp: &mut crate::component::Component,
        extent: Option<ExtentDefinition>,
    ) -> Result<bool, FeatureError> {
        let Some(extent) = extent else {
            return Err(FeatureError::NullArgument("extent"));
        };
        Self::check_editable(comp, self.id)?;
        let id = comp.add_extent(extent);
        if let Some(state) = comp.extrude_state_mut(self.id) {
            state.extent_one = Some(id);
        }
        Self::mark_recompute(comp, self.id);
        Ok(true)
    }

    /// `extentTwo` (get/set **[RB on set]**). **Null for one-sided extents, and setting it
    /// fails in that case** (§5.3).
    #[must_use]
    pub fn extent_two(&self) -> Option<&'a ExtentDefinition> {
        let id = self.state()?.extent_two?;
        self.comp.extent(id)
    }

    /// Sets side two's extent (gated). Setting it on a one-sided extrude fails (§5.3).
    pub fn set_extent_two(
        &self,
        comp: &mut crate::component::Component,
        extent: Option<ExtentDefinition>,
    ) -> Result<bool, FeatureError> {
        let Some(extent) = extent else {
            return Err(FeatureError::NullArgument("extent"));
        };
        if !comp
            .extrude_state(self.id)
            .is_some_and(ExtrudeState::has_two_extents)
        {
            return Err(FeatureError::InvalidArgument(
                "extentTwo on a one-sided extrude",
            ));
        }
        Self::check_editable(comp, self.id)?;
        let id = comp.add_extent(extent);
        if let Some(state) = comp.extrude_state_mut(self.id) {
            state.extent_two = Some(id);
        }
        Self::mark_recompute(comp, self.id);
        Ok(true)
    }

    /// `taperAngleOne` (get): the one-sided taper parameter.
    #[must_use]
    pub fn taper_angle_one(&self) -> Option<&'a ModelParameter> {
        let pid = self.state()?.taper_one?;
        self.comp.param(pid)
    }

    /// `taperAngleTwo` (get). **Null for one-sided extents.**
    #[must_use]
    pub fn taper_angle_two(&self) -> Option<&'a ModelParameter> {
        let pid = self.state()?.taper_two?;
        self.comp.param(pid)
    }

    /// `hasTwoExtents` (get).
    #[must_use]
    pub fn has_two_extents(&self) -> bool {
        self.state().is_some_and(ExtrudeState::has_two_extents)
    }

    /// `extentType` (get): one-sided, two-sided, or symmetric (§5.3).
    #[must_use]
    pub fn extent_type(&self) -> FeatureExtentTypes {
        self.state().map_or(
            FeatureExtentTypes::OneSideFeatureExtentType,
            ExtrudeState::extent_type,
        )
    }

    /// `symmetricExtent` (get): non-null only when `extentType` is Symmetric (§5.3).
    #[must_use]
    pub fn symmetric_extent(&self) -> Option<&'a ExtentDefinition> {
        let state = self.state()?;
        if !state.symmetric {
            return None;
        }
        let id = state.symmetric_extent?;
        self.comp.extent(id)
    }

    /// `startExtent` (get/set **[RB on set]**): ProfilePlaneStartDefinition,
    /// OffsetStartDefinition, or FromEntityStartDefinition. A null argument fails with code
    /// 3 (§24.7).
    #[must_use]
    pub fn start_extent(&self) -> Option<&'a ExtentDefinition> {
        let id = self.state()?.start_extent?;
        self.comp.extent(id)
    }

    /// Sets the start extent (gated).
    pub fn set_start_extent(
        &self,
        comp: &mut crate::component::Component,
        start: Option<ExtentDefinition>,
    ) -> Result<bool, FeatureError> {
        let Some(start) = start else {
            return Err(FeatureError::NullArgument("startExtent"));
        };
        Self::check_editable(comp, self.id)?;
        let id = comp.add_extent(start);
        if let Some(state) = comp.extrude_state_mut(self.id) {
            state.start_extent = Some(id);
        }
        Self::mark_recompute(comp, self.id);
        Ok(true)
    }

    /// `setOneSideExtent(extent, direction, taperAngle=null)` on an existing feature
    /// (§5.3/§5.4), in the settled order:
    ///
    /// 1. a null `extent` fails with code 3;
    /// 2. a `direction` above 2 fails with code 3 (this first check lets
    ///    `SymmetricExtentDirection` (2) through);
    /// 3. a null `taperAngle` fails with code 3 (on the input a null taper means 0, here it
    ///    is an error, although the header gives it a null default);
    /// 4. a feature with no live parametric extrude behind it (direct design, or a deleted
    ///    "zombie" feature) makes the call return **false without raising
    ///    an error**;
    /// 5. the roll-back gate (§1.6) applies;
    /// 6. the change is applied by rebuilding an input from the feature and calling the
    ///    input's own `setOneSideExtent` (§5.4 order), which rejects
    ///    `SymmetricExtentDirection` with code 3; the feature setter then returns **false
    ///    without executing the edit** (U-EX3: the model is unchanged, the outer last-error
    ///    code is 3). Only when that call succeeds is the edit re-executed (the creation
    ///    checks of §5.2 apply).
    pub fn set_one_side_extent(
        comp: &mut crate::component::Component,
        id: FeatureId,
        extent: Option<ExtentDefinition>,
        direction: ExtentDirection,
        taper_angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        // 1. null extent: code 3.
        let Some(extent) = extent else {
            return Err(FeatureError::NullArgument("extent"));
        };
        // 2. direction above 2: code 3 (the enum cannot exceed 2; the raw path checks the
        //    integer, §5.4).
        if direction.api_value() > 2 {
            return Err(FeatureError::EnumOutOfRange("ExtentDirection"));
        }
        // 3. null taper: code 3.
        let Some(taper_angle) = taper_angle else {
            return Err(FeatureError::NullArgument("taperAngle"));
        };
        // 4. no live parametric extrude behind it: false, no error.
        let live = comp
            .feature(id)
            .is_some_and(|f| f.class() == FeatureClass::Extrude && f.is_parametric());
        if !live {
            return Ok(false);
        }
        // 5. roll-back gate.
        comp.rollback_state(id).check()?;
        // 6. rebuild an input from the feature and call its own setter: it rejects the
        //    symmetric direction with code 3; the edit is not executed.
        let mut rebuilt = Self::rebuild_input(comp, id);
        let applied = match rebuilt.set_one_side_extent(Some(extent), direction, Some(taper_angle))
        {
            Ok(applied) => applied,
            // U-EX3: the rebuilt input's own rejection (code 3) makes the feature call
            // return false without executing the edit; the model stays unchanged.
            Err(_) => return Ok(false),
        };
        if !applied {
            return Ok(false);
        }
        Self::apply_rebuilt(comp, id, rebuilt)
    }

    /// The raw-integer direction path (§5.4 check 2: the first check lets the symmetric
    /// value through; the rebuild rejects it).
    pub fn set_one_side_extent_raw_direction(
        comp: &mut crate::component::Component,
        id: FeatureId,
        extent: Option<ExtentDefinition>,
        direction: i32,
        taper_angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        // Check 2 on the raw integer: above 2 fails with code 3.
        if direction > 2 {
            return Err(FeatureError::EnumOutOfRange("ExtentDirection"));
        }
        let direction = ExtentDirection::from(direction);
        Self::set_one_side_extent(comp, id, extent, direction, taper_angle)
    }

    /// `setTwoSidesExtent(...)` on an existing feature (§5.3): reject null arguments in
    /// signature order with code 3, **including both tapers, before checking editability**
    /// (`ExtrudeFeature.setTwoSidesExtent`).
    pub fn set_two_sides_extent(
        comp: &mut crate::component::Component,
        id: FeatureId,
        side_one: Option<ExtentDefinition>,
        side_two: Option<ExtentDefinition>,
        side_one_taper: Option<ValueInput>,
        side_two_taper: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        // Null arguments in signature order, before the editability check.
        let Some(side_one) = side_one else {
            return Err(FeatureError::NullArgument("sideOneExtent"));
        };
        let Some(side_two) = side_two else {
            return Err(FeatureError::NullArgument("sideTwoExtent"));
        };
        let Some(side_one_taper) = side_one_taper else {
            return Err(FeatureError::NullArgument("sideOneTaperAngle"));
        };
        let Some(side_two_taper) = side_two_taper else {
            return Err(FeatureError::NullArgument("sideTwoTaperAngle"));
        };
        Self::check_editable(comp, id)?;
        let mut rebuilt = Self::rebuild_input(comp, id);
        // The rebuilt input's own setter rejects the change; the edit is not executed.
        match rebuilt.set_two_sides_extent(
            Some(side_one),
            Some(side_two),
            Some(side_one_taper),
            Some(side_two_taper),
        ) {
            Ok(true) => {}
            _ => return Ok(false),
        }
        Self::apply_rebuilt(comp, id, rebuilt)
    }

    /// `setSymmetricExtent(...)` on an existing feature (§5.3): reject null distance, then
    /// null taper, with 3 **before** checking editability
    /// (`ExtrudeFeature.setSymmetricExtent`).
    pub fn set_symmetric_extent(
        comp: &mut crate::component::Component,
        id: FeatureId,
        distance: Option<ValueInput>,
        is_full_length: bool,
        taper_angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        // Null distance, then null taper, before the editability check.
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        let Some(taper_angle) = taper_angle else {
            return Err(FeatureError::NullArgument("taperAngle"));
        };
        Self::check_editable(comp, id)?;
        let mut rebuilt = Self::rebuild_input(comp, id);
        // The rebuilt input's own setter rejects the change; the edit is not executed.
        match rebuilt.set_symmetric_extent(Some(distance), is_full_length, Some(taper_angle)) {
            Ok(true) => {}
            _ => return Ok(false),
        }
        Self::apply_rebuilt(comp, id, rebuilt)
    }

    /// The hidden one-sided distance edit (§5.3): same semantics as the retired input
    /// method.
    pub fn set_distance_extent(
        comp: &mut crate::component::Component,
        id: FeatureId,
        is_symmetric: bool,
        distance: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        Self::check_editable(comp, id)?;
        let mut rebuilt = Self::rebuild_input(comp, id);
        // The rebuilt input's own setter rejects the change; the edit is not executed.
        match rebuilt.set_distance_extent(is_symmetric, Some(distance)) {
            Ok(true) => {}
            _ => return Ok(false),
        }
        Self::apply_rebuilt(comp, id, rebuilt)
    }

    /// The hidden two-sided distance edit (§5.3). **Fails on non-parametric features.**
    pub fn set_two_sides_distance_extent(
        comp: &mut crate::component::Component,
        id: FeatureId,
        distance_one: Option<ValueInput>,
        distance_two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        if !comp.is_parametric_component() {
            return Err(FeatureError::InvalidArgument(
                "a two-sided distance extent is not valid in a direct design",
            ));
        }
        let Some(distance_one) = distance_one else {
            return Err(FeatureError::NullArgument("distanceOne"));
        };
        let Some(distance_two) = distance_two else {
            return Err(FeatureError::NullArgument("distanceTwo"));
        };
        Self::check_editable(comp, id)?;
        let mut rebuilt = Self::rebuild_input(comp, id);
        // The rebuilt input's own setter rejects the change; the edit is not executed.
        match rebuilt.set_two_sides_distance_extent(Some(distance_one), Some(distance_two)) {
            Ok(true) => {}
            _ => return Ok(false),
        }
        Self::apply_rebuilt(comp, id, rebuilt)
    }

    /// The hidden through-all edit (§5.3). **Fails on non-parametric features.**
    pub fn set_all_extent(
        comp: &mut crate::component::Component,
        id: FeatureId,
        direction: ExtentDirection,
    ) -> Result<bool, FeatureError> {
        if !comp.is_parametric_component() {
            return Err(FeatureError::InvalidArgument(
                "a through-all extent is not valid in a direct design",
            ));
        }
        Self::check_editable(comp, id)?;
        let mut rebuilt = Self::rebuild_input(comp, id);
        // The rebuilt input's own setter rejects the change; the edit is not executed.
        match rebuilt.set_all_extent(direction) {
            Ok(true) => {}
            _ => return Ok(false),
        }
        Self::apply_rebuilt(comp, id, rebuilt)
    }

    /// The hidden to-entity edit (§5.3).
    pub fn set_one_side_to_extent(
        comp: &mut crate::component::Component,
        id: FeatureId,
        to_entity: Option<ExtentEntity>,
        match_shape: bool,
        direction_hint: Option<Vector3D>,
    ) -> Result<bool, FeatureError> {
        let Some(to_entity) = to_entity else {
            return Err(FeatureError::NullArgument("toEntity"));
        };
        Self::check_editable(comp, id)?;
        let mut rebuilt = Self::rebuild_input(comp, id);
        // The rebuilt input's own setter rejects the change; the edit is not executed.
        match rebuilt.set_one_side_to_extent(Some(to_entity), match_shape, direction_hint) {
            Ok(true) => {}
            _ => return Ok(false),
        }
        Self::apply_rebuilt(comp, id, rebuilt)
    }

    /// The hidden two-sided to-entity edit (§5.3). **Fails on non-parametric features.**
    pub fn set_two_sides_to_extent(
        comp: &mut crate::component::Component,
        id: FeatureId,
        to_entity_one: Option<ExtentEntity>,
        to_entity_two: Option<ExtentEntity>,
        match_shape: bool,
    ) -> Result<bool, FeatureError> {
        if !comp.is_parametric_component() {
            return Err(FeatureError::InvalidArgument(
                "a two-sided to-entity extent is not valid in a direct design",
            ));
        }
        let Some(one) = to_entity_one else {
            return Err(FeatureError::NullArgument("toEntityOne"));
        };
        let Some(two) = to_entity_two else {
            return Err(FeatureError::NullArgument("toEntityTwo"));
        };
        Self::check_editable(comp, id)?;
        let mut rebuilt = Self::rebuild_input(comp, id);
        // The rebuilt input's own setter rejects the change; the edit is not executed.
        match rebuilt.set_two_sides_to_extent(Some(one), Some(two), match_shape) {
            Ok(true) => {}
            _ => return Ok(false),
        }
        Self::apply_rebuilt(comp, id, rebuilt)
    }

    /// `participantBodies` (get/set **[RB]**). A null argument fails with code 3 (§24.7).
    #[must_use]
    pub fn participant_bodies(&self) -> Option<&'a [u32]> {
        Some(&self.state()?.participant_bodies)
    }

    /// Sets the participant bodies (gated).
    pub fn set_participant_bodies(
        comp: &mut crate::component::Component,
        id: FeatureId,
        bodies: Option<Vec<u32>>,
    ) -> Result<bool, FeatureError> {
        let Some(bodies) = bodies else {
            return Err(FeatureError::NullArgument("participantBodies"));
        };
        Self::check_editable(comp, id)?;
        if let Some(state) = comp.extrude_state_mut(id) {
            state.participant_bodies = bodies;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// `isSolid` (get only): records the solid/surface choice made at creation; it cannot
    /// be changed afterwards (§5.3).
    #[must_use]
    pub fn is_solid(&self) -> Option<bool> {
        self.state().map(|s| s.is_solid)
    }

    /// `isThinExtrude` (get/set). Assigning false converts the feature back into a
    /// non-thin extrude. **Fails in a direct design** (§24.7, ExtrudeFeature row).
    #[must_use]
    pub fn is_thin_extrude(&self) -> Option<bool> {
        self.state().map(|s| s.thin.is_thin)
    }

    /// Sets `isThinExtrude` (gated; direct designs fail with code 3, §24.7).
    pub fn set_is_thin_extrude(
        comp: &mut crate::component::Component,
        id: FeatureId,
        is_thin: bool,
    ) -> Result<bool, FeatureError> {
        if !comp.is_parametric_component() {
            return Err(FeatureError::InvalidArgument(
                "the thin-extrude members are not valid in a direct design",
            ));
        }
        Self::check_editable(comp, id)?;
        if let Some(state) = comp.extrude_state_mut(id) {
            state.thin.is_thin = is_thin;
            if !is_thin {
                state.thin = ThinExtrudeState::default();
            }
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// `setThinExtrude(...)` (§5.3): same argument types as on the input. Only while not
    /// thin; once thin, edit through the properties instead. **Fails in a direct design**
    /// (§24.7).
    pub fn set_thin_extrude(
        comp: &mut crate::component::Component,
        id: FeatureId,
        location_one: ThinExtrudeWallLocation,
        thickness_one: Option<ValueInput>,
        location_two: ThinExtrudeWallLocation,
        thickness_two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        if !comp.is_parametric_component() {
            return Err(FeatureError::InvalidArgument(
                "the thin-extrude members are not valid in a direct design",
            ));
        }
        if comp.extrude_state(id).is_some_and(|s| s.thin.is_thin) {
            return Err(FeatureError::InvalidArgument(
                "setThinExtrude is valid only while isThinExtrude is false",
            ));
        }
        let Some(thickness_one) = thickness_one else {
            return Err(FeatureError::NullArgument("thinExtrudeWallThicknessOne"));
        };
        Self::check_editable(comp, id)?;
        // The thickness parameters are allocated on demand (the allocation order beyond
        // the settled fixtures is an open item, UNCERTAIN.md CF-2).
        let pid_one = comp.allocate_value_param("Side1WallThickness", &thickness_one);
        let pid_two = thickness_two
            .as_ref()
            .map(|t| comp.allocate_value_param("Side2WallThickness", t));
        if let Some(state) = comp.extrude_state_mut(id) {
            state.thin.is_thin = true;
            state.thin.location_one = location_one;
            state.thin.location_two = location_two;
            state.thin.thickness_one = Some(pid_one);
            state.thin.thickness_two = pid_two;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// `thinExtrudeWallLocationOne` / `thinExtrudeWallLocationTwo` (get/set, each).
    /// **Fail in a direct design** (§24.7).
    #[must_use]
    pub fn thin_location_one(&self) -> Option<ThinExtrudeWallLocation> {
        self.state().map(|s| s.thin.location_one)
    }

    /// Sets the side-one wall location (gated; direct designs fail, §24.7).
    pub fn set_thin_location_one(
        comp: &mut crate::component::Component,
        id: FeatureId,
        location: ThinExtrudeWallLocation,
    ) -> Result<bool, FeatureError> {
        if !comp.is_parametric_component() {
            return Err(FeatureError::InvalidArgument(
                "the thin-extrude members are not valid in a direct design",
            ));
        }
        Self::check_editable(comp, id)?;
        if let Some(state) = comp.extrude_state_mut(id) {
            state.thin.location_one = location;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// The side-two wall location.
    #[must_use]
    pub fn thin_location_two(&self) -> Option<ThinExtrudeWallLocation> {
        self.state().map(|s| s.thin.location_two)
    }

    /// Sets the side-two wall location (gated; direct designs fail, §24.7).
    pub fn set_thin_location_two(
        comp: &mut crate::component::Component,
        id: FeatureId,
        location: ThinExtrudeWallLocation,
    ) -> Result<bool, FeatureError> {
        if !comp.is_parametric_component() {
            return Err(FeatureError::InvalidArgument(
                "the thin-extrude members are not valid in a direct design",
            ));
        }
        Self::check_editable(comp, id)?;
        if let Some(state) = comp.extrude_state_mut(id) {
            state.thin.location_two = location;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// `thinExtrudeWallThicknessOne` (get only; edit through the parameter, §5.3).
    #[must_use]
    pub fn thin_thickness_one(&self) -> Option<&'a ModelParameter> {
        let pid = self.state()?.thin.thickness_one?;
        self.comp.param(pid)
    }

    /// `thinExtrudeWallThicknessTwo` (get only; edit through the parameter, §5.3).
    #[must_use]
    pub fn thin_thickness_two(&self) -> Option<&'a ModelParameter> {
        let pid = self.state()?.thin.thickness_two?;
        self.comp.param(pid)
    }

    /// `startFaces` (get): caps coincident with the sketch plane. For symmetric and
    /// two-sided extrudes, the caps on the side-one end. Always a collection, possibly
    /// empty; code 2 when the faces have not been built.
    pub fn start_faces(&self) -> Result<&'a [cw_topology::FaceId], FeatureError> {
        self.comp
            .computed(self.id)
            .map(|c| c.start_faces.as_slice())
            .ok_or(FeatureError::InternalValidation(
                "the feature's faces have not been built",
            ))
    }

    /// `endFaces` (get): caps opposite the start. Always a collection, possibly empty;
    /// code 2 when the faces have not been built.
    pub fn end_faces(&self) -> Result<&'a [cw_topology::FaceId], FeatureError> {
        self.comp
            .computed(self.id)
            .map(|c| c.end_faces.as_slice())
            .ok_or(FeatureError::InternalValidation(
                "the feature's faces have not been built",
            ))
    }

    /// `sideFaces` (get): every face of the feature that is not a start or end cap (§5.3):
    /// one cylinder or cone for a circle, both walls of a thin extrude. Always a
    /// collection, possibly empty; code 2 when the faces have not been built.
    pub fn side_faces(&self) -> Result<&'a [cw_topology::FaceId], FeatureError> {
        self.comp
            .computed(self.id)
            .map(|c| c.side_faces.as_slice())
            .ok_or(FeatureError::InternalValidation(
                "the feature's faces have not been built",
            ))
    }

    // ----- internals -----

    // The gated setters and their helpers are **associated functions** taking the
    // component and the feature id (the same shape as `ExtrudeFeatures::add`): a method
    // on a view that borrows the component cannot also take the component mutably at
    // the call site (the stored view borrow stays live across the `&mut` argument,
    // E0502). The bodies read everything through the parameters, never through a stored
    // view reference.

    /// The argument-then-gate check shared by the gated setters that have no extra
    /// argument order of their own.
    fn check_editable(
        comp: &mut crate::component::Component,
        id: FeatureId,
    ) -> Result<(), FeatureError> {
        // The gate (§1.6): a direct feature or a feature that is not rolled back fails with
        // code 3, model unchanged (U-GEN3).
        comp.rollback_state(id).check()?;
        Ok(())
    }

    /// Rebuilds an input from the feature's state (§5.4).
    fn rebuild_input(comp: &crate::component::Component, id: FeatureId) -> ExtrudeFeatureInput {
        let state = comp.extrude_state(id).cloned().unwrap_or_default();
        let design_parametric = comp.is_parametric_component();
        let mut input = ExtrudeFeatureInput::from_state(&state, design_parametric, Some(id));
        // Copy the stored extents (the input owns them by value until the next add).
        if let Some(id) = state.extent_one
            && let Some(def) = comp.extent(id)
        {
            input.extent_one = Some(def.clone());
        }
        if let Some(id) = state.extent_two
            && let Some(def) = comp.extent(id)
        {
            input.extent_two = Some(def.clone());
        }
        if let Some(id) = state.start_extent
            && let Some(def) = comp.extent(id)
        {
            input.start_extent = Some(def.clone());
        }
        if state.symmetric
            && let Some(id) = state.symmetric_extent
            && let Some(def) = comp.extent(id)
        {
            input.extent_one = Some(def.clone());
        }
        input
    }

    /// Applies a rebuilt input to the feature: stores the extent definitions in the arena
    /// and re-executes the edit (the creation checks of §5.2 apply).
    fn apply_rebuilt(
        comp: &mut crate::component::Component,
        id: FeatureId,
        input: ExtrudeFeatureInput,
    ) -> Result<bool, FeatureError> {
        // Creation check 3 (§5.2): an edit with NewComponentFeatureOperation fails with 3.
        if input.operation == FeatureOperations::NewComponentFeatureOperation {
            return Err(FeatureError::InvalidArgument(
                "NewComponentFeatureOperation is not valid when editing a feature",
            ));
        }
        // Pre-allocate the extent ids in the arena before borrowing the state mutably.
        let extent_one = input.extent_one.map(|def| comp.add_extent(def));
        let extent_two = input.extent_two.map(|def| comp.add_extent(def));
        let start_extent = input.start_extent.map(|def| comp.add_extent(def));
        if let Some(state) = comp.extrude_state_mut(id) {
            state.operation = input.operation;
            state.symmetric = input.symmetric;
            state.is_full_length = input.is_full_length;
            state.direction_one = input.direction_one;
            state.direction_two = input.direction_two;
            state.participant_bodies = input.participant_bodies.clone();
            state.extent_one = extent_one;
            state.extent_two = extent_two;
            state.start_extent = start_extent;
            state.symmetric_extent = if input.symmetric { extent_one } else { None };
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// Marks the feature for recompute (§4.1: modifying an attached extent definition
    /// recomputes the feature).
    fn mark_recompute(comp: &mut crate::component::Component, id: FeatureId) {
        if let Some(f) = comp.feature_mut(id) {
            f.recompute_pending = true;
        }
    }
}

impl std::convert::From<i32> for ExtentDirection {
    /// The raw API integer mapping (§2: 0/1/2). Values outside 0..=2 map to Positive (the
    /// raw path rejects them before reaching here, §5.4 check 2).
    fn from(value: i32) -> Self {
        match value {
            0 => Self::Positive,
            1 => Self::Negative,
            2 => Self::Symmetric,
            _ => Self::Positive,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::Component;
    use crate::error::FeatureErrorCode;

    fn circle_component() -> (Component, ProfileId) {
        let mut comp = Component::new();
        let profile = comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Circle {
                center: Point3::ORIGIN,
                radius: 1.0,
            },
        });
        (comp, profile)
    }

    fn square_profile() -> ProfileGeometry {
        ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::new(-2.0, -2.0, 0.0),
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::new(-2.0, -2.0, 0.0),
                    Point3::new(2.0, -2.0, 0.0),
                    Point3::new(2.0, 2.0, 0.0),
                    Point3::new(-2.0, 2.0, 0.0),
                ],
                closed: true,
            },
        }
    }

    #[test]
    fn add_without_an_extent_fails_code_2() {
        // U-EX4: the creation routine raises an internal-validation error.
        let (mut comp, profile) = circle_component();
        let input = ExtrudeFeatures::new(&comp)
            .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        let err = ExtrudeFeatures::add(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    }

    #[test]
    fn add_simple_stores_a_negative_distance_negative() {
        // U-EX2: −2 cm stays negative; d1 AlongDistance, d2 TaperAngle (0°).
        let (mut comp, profile) = circle_component();
        let id = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(-2.0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        let f = comp.feature(id).unwrap();
        assert_eq!(f.name(), "Extrude1");
        assert_eq!(f.parameters().len(), 2);
        assert_eq!(
            comp.param(f.parameters()[0]).unwrap().role(),
            "AlongDistance"
        );
        assert_eq!(
            comp.param(f.parameters()[0]).unwrap().expression(),
            "-2.00 cm"
        );
        assert_eq!(comp.param(f.parameters()[1]).unwrap().role(), "TaperAngle");
        assert_eq!(
            comp.param(f.parameters()[1]).unwrap().expression(),
            "0.0 deg"
        );
    }

    #[test]
    fn input_set_one_side_extent_check_order() {
        let (comp, profile) = circle_component();
        let features = ExtrudeFeatures::new(&comp);
        let mut input = features
            .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        // 1. null extent: code 3, unchanged.
        let err = input
            .set_one_side_extent(None, ExtentDirection::Positive, Some(ValueInput::Real(1.0)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(input.extent_one().is_err());
        // 2. symmetric direction: code 3, unchanged (message points to setSymmetricExtent).
        let err = input
            .set_one_side_extent(
                Some(ExtentDefinition::create_distance(Some(ValueInput::Real(1.0))).unwrap()),
                ExtentDirection::Symmetric,
                Some(ValueInput::Real(0.0)),
            )
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(err.message().contains("setSymmetricExtent"));
        assert!(input.extent_one().is_err());
        // 3/4. a valid call stores side one; a null taper becomes a real 0.0.
        assert!(
            input
                .set_one_side_extent(
                    Some(ExtentDefinition::create_distance(Some(ValueInput::Real(1.0))).unwrap()),
                    ExtentDirection::Positive,
                    None,
                )
                .unwrap()
        );
        assert!(input.extent_one().is_ok());
        assert_eq!(input.taper_angle_one(), Some(&ValueInput::Real(0.0)));
        let _ = comp;
    }

    #[test]
    fn input_extent_getters_fail_code_2_when_unset() {
        // §24.7: the extentOne/extentTwo getters fail with code 2 when that side has no
        // stored extent.
        let (_comp, profile) = circle_component();
        let features = ExtrudeFeatures::new(&_comp);
        let input = features
            .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        assert_eq!(
            input.extent_one().unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
        assert_eq!(
            input.extent_two().unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn feature_set_one_side_extent_zombie_returns_false_without_error() {
        // §5.4 check 4: a feature with no live parametric extrude behind it returns false
        // without raising an error. A direct feature is such a case.
        let mut comp = Component::new_direct();
        let profile = comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Circle {
                center: Point3::ORIGIN,
                radius: 1.0,
            },
        });
        let id = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(2.0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        let ok = ExtrudeFeature::set_one_side_extent(
            &mut comp,
            id,
            Some(ExtentDefinition::create_distance(Some(ValueInput::Real(1.0))).unwrap()),
            ExtentDirection::Positive,
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
        assert!(!ok);
    }

    #[test]
    fn feature_set_one_side_extent_symmetric_direction_returns_false_unchanged() {
        // U-EX3: the first check lets SymmetricExtentDirection through, but the rebuilt
        // input's own setter rejects it with code 3; the call returns false and the model
        // is unchanged.
        let (mut comp, profile) = circle_component();
        let id = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(2.0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        // Roll back to the feature so the gate passes.
        comp.roll_to(id).unwrap();
        let ok = ExtrudeFeature::set_one_side_extent(
            &mut comp,
            id,
            Some(ExtentDefinition::create_distance(Some(ValueInput::Real(1.0))).unwrap()),
            ExtentDirection::Symmetric,
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
        assert!(!ok);
        // The model is unchanged: still a one-sided 2 cm extrude.
        let state = comp.extrude_state(id).unwrap();
        assert!(!state.symmetric);
        assert_eq!(state.direction_one, ExtentDirection::Positive);
    }

    #[test]
    fn feature_set_one_side_extent_null_arguments_fail_in_order() {
        let (mut comp, profile) = circle_component();
        let id = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(2.0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        comp.roll_to(id).unwrap();
        // null extent: code 3.
        assert_eq!(
            ExtrudeFeature::set_one_side_extent(
                &mut comp,
                id,
                None,
                ExtentDirection::Positive,
                Some(ValueInput::Real(0.0))
            )
            .unwrap_err()
            .code(),
            FeatureErrorCode::BadApiCallError
        );
        // null taper: code 3 (on the feature a null taper is an error, §5.4).
        assert_eq!(
            ExtrudeFeature::set_one_side_extent(
                &mut comp,
                id,
                Some(ExtentDefinition::create_distance(Some(ValueInput::Real(1.0))).unwrap()),
                ExtentDirection::Positive,
                None
            )
            .unwrap_err()
            .code(),
            FeatureErrorCode::BadApiCallError
        );
        // A valid call with an explicit zero taper succeeds after the roll-back.
        assert!(
            ExtrudeFeature::set_one_side_extent(
                &mut comp,
                id,
                Some(ExtentDefinition::create_distance(Some(ValueInput::Real(1.0))).unwrap()),
                ExtentDirection::Positive,
                Some(ValueInput::Real(0.0))
            )
            .unwrap()
        );
    }

    #[test]
    fn feature_set_two_sides_rejects_nulls_before_the_gate() {
        // §5.3: reject null arguments in signature order with code 3, including both
        // tapers, before checking editability.
        let (mut comp, profile) = circle_component();
        let id = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(2.0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        // Marker at the end: the gate would fail; the null checks come first.
        let err = ExtrudeFeature::set_two_sides_extent(&mut comp, id, None, None, None, None)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            ExtrudeFeature::set_two_sides_extent(
                &mut comp,
                id,
                Some(ExtentDefinition::create_distance(Some(ValueInput::Real(1.0))).unwrap()),
                None,
                None,
                None
            )
            .unwrap_err()
            .code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    #[test]
    fn enumeration_is_creation_order_after_a_reorder() {
        // U-GEN1: the typed collection enumerates in creation order even after a timeline
        // reorder.
        let (mut comp, profile) = circle_component();
        let a = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(1.0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        let b = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(2.0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        comp.swap_timeline_slots(a, b);
        let features = ExtrudeFeatures::new(&comp);
        assert_eq!(features.count(), 2);
        assert_eq!(features.item(0).unwrap().id(), a);
        assert_eq!(features.item(1).unwrap().id(), b);
        // itemByName: exact case-sensitive, first match in creation order.
        assert_eq!(
            features
                .item_by_name(Some("Extrude1"))
                .unwrap()
                .unwrap()
                .id(),
            a
        );
        assert!(features.item_by_name(Some("Nope")).unwrap().is_none());
        assert!(features.item_by_name(Some("")).unwrap().is_none());
        // Out of range: code 3.
        assert_eq!(features.item(9).unwrap_err(), FeatureError::BadIndex);
    }

    #[test]
    fn thin_extrude_side1_circle_fixture() {
        // U-EX5 A: Side1, radius 1, thickness 0.2, height 3: radii 1 and 0.8, volume
        // 1.08π; parameters d1–d3 Side1WallThickness/AlongDistance/TaperAngle.
        let mut comp = Component::new();
        let profile = comp.add_profile(square_profile_with_radius(1.0));
        let mut input = ExtrudeFeatures::new(&comp)
            .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        input
            .set_one_side_extent(
                Some(ExtentDefinition::create_distance(Some(ValueInput::Real(3.0))).unwrap()),
                ExtentDirection::Positive,
                Some(ValueInput::Real(0.0)),
            )
            .unwrap();
        input
            .set_thin_extrude(
                ThinExtrudeWallLocation::Side1,
                Some(ValueInput::Real(0.2)),
                ThinExtrudeWallLocation::Side1,
                None,
            )
            .unwrap();
        let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
        let f = comp.feature(id).unwrap();
        assert_eq!(f.parameters().len(), 3);
        assert_eq!(
            comp.param(f.parameters()[0]).unwrap().role(),
            "Side1WallThickness"
        );
        assert_eq!(
            comp.param(f.parameters()[1]).unwrap().role(),
            "AlongDistance"
        );
        assert_eq!(comp.param(f.parameters()[2]).unwrap().role(), "TaperAngle");
        let computed = comp.compute_extrude(id).unwrap();
        assert!((computed.volume - 1.08 * std::f64::consts::PI).abs() < 1e-9);
        assert_eq!(computed.radii, vec![1.0, 0.8]);
    }

    #[test]
    fn thin_extrude_side1_square_fixture() {
        // U-EX5 E: closed 4 × 4 square, Side1 at 0.2 over height 3: volume
        // 9.12 = 3 × (16 − 3.6²).
        let mut comp = Component::new();
        let profile = comp.add_profile(square_profile());
        let mut input = ExtrudeFeatures::new(&comp)
            .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        input
            .set_one_side_extent(
                Some(ExtentDefinition::create_distance(Some(ValueInput::Real(3.0))).unwrap()),
                ExtentDirection::Positive,
                Some(ValueInput::Real(0.0)),
            )
            .unwrap();
        input
            .set_thin_extrude(
                ThinExtrudeWallLocation::Side1,
                Some(ValueInput::Real(0.2)),
                ThinExtrudeWallLocation::Side1,
                None,
            )
            .unwrap();
        let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
        let computed = comp.compute_extrude(id).unwrap();
        assert!((computed.volume - 9.12).abs() < 1e-9);
    }

    #[test]
    fn thin_extrude_bad_thicknesses_fail_add_code_3() {
        // U-EX5: thicknesses 0, −0.2 and 3 on the counterclockwise square passed
        // setThinExtrude but add failed with 3 (first two ASM_API_FAILED, third
        // ASM_LOP_OFF_BAD_OFFSET).
        for (thickness, health) in [
            (0.0, "ASM_API_FAILED"),
            (-0.2, "ASM_API_FAILED"),
            (3.0, "ASM_LOP_OFF_BAD_OFFSET"),
        ] {
            let mut comp = Component::new();
            let profile = comp.add_profile(square_profile());
            let mut input = ExtrudeFeatures::new(&comp)
                .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
                .unwrap();
            input
                .set_one_side_extent(
                    Some(ExtentDefinition::create_distance(Some(ValueInput::Real(3.0))).unwrap()),
                    ExtentDirection::Positive,
                    Some(ValueInput::Real(0.0)),
                )
                .unwrap();
            // setThinExtrude itself passes for every thickness.
            assert!(
                input
                    .set_thin_extrude(
                        ThinExtrudeWallLocation::Side1,
                        Some(ValueInput::Real(thickness)),
                        ThinExtrudeWallLocation::Side1,
                        None,
                    )
                    .unwrap()
            );
            let err = ExtrudeFeatures::add(&mut comp, &input).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert!(
                err.message().contains(health),
                "{health} in {}",
                err.message()
            );
        }
    }

    #[test]
    fn plain_prism_volume_fixture() {
        // U-EX3 fixture: a 4×4 box extruded 2 has volume 32 (healthy after the edit).
        let mut comp = Component::new();
        let profile = comp.add_profile(square_profile());
        let id = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(2.0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        let computed = comp.compute_extrude(id).unwrap();
        assert!((computed.volume - 32.0).abs() < 1e-9);
    }

    #[test]
    fn compute_extrude_rejects_draft_emboss_extend_code_2() {
        // CF-215 (active part, finding 13): the compute layer models no
        // draft/emboss/extend — the extrude-only accessor refuses the three
        // families with code 2 because they carry no extrude state. The
        // contrast fixture below proves the accessor discriminates: a valid
        // extrude computes its settled volume (the plain-prism fixture above).
        use crate::draft::{DraftFeatures, DraftPlane, add_draft};
        use crate::emboss::{EmbossFeatures, add_emboss};
        use crate::extend::{ExtendFeatures, SurfaceExtendTypes, add_extend};
        use cw_topology::FaceId;

        let mut comp = Component::new();
        let face = FaceId::new(1);
        let draft = DraftFeatures::create_input(vec![face], DraftPlane::BRepFace(face), true);
        let draft_id = add_draft(&mut comp, &draft).unwrap();
        // The selections are recorded as opaque handles; the refusal is
        // selection-independent (no extrude state exists either way).
        let emboss_profile = comp.add_profile(square_profile());
        let emboss = EmbossFeatures::create_input(
            &comp,
            vec![emboss_profile],
            vec![face],
            ValueInput::Real(0.2),
        )
        .unwrap();
        let emboss_id = add_emboss(&mut comp, &emboss).unwrap();
        let extend = ExtendFeatures::create_input(
            vec![cw_topology::EdgeId::new(0)],
            ValueInput::Real(0.5),
            SurfaceExtendTypes::NaturalSurfaceExtendType,
        );
        let extend_id = add_extend(&mut comp, &extend).unwrap();

        for id in [draft_id, emboss_id, extend_id] {
            comp.roll_to(id).unwrap();
            let err = comp.compute_extrude(id).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
            assert!(comp.computed(id).is_none());
        }

        // Contrast: a valid extrude fixture computes — the accessor is not a
        // blanket rejection.
        let profile = comp.add_profile(square_profile());
        let id = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(2.0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        let computed = comp.compute_extrude(id).unwrap();
        assert!((computed.volume - 32.0).abs() < 1e-9);
    }

    #[test]
    fn symmetric_extent_sets_the_symmetric_extent_type() {
        let (mut comp, profile) = circle_component();
        let mut input = ExtrudeFeatures::new(&comp)
            .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        // D: a distance of 2 produced a SymmetricExtentDefinition spanning z=−2 to +2
        // (isFullLength=false: the distance is the half length).
        input
            .set_symmetric_extent(
                Some(ValueInput::Real(2.0)),
                false,
                Some(ValueInput::Real(0.0)),
            )
            .unwrap();
        assert!(!input.has_two_extents());
        let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
        let view = ExtrudeFeature::new(&comp, id);
        assert_eq!(
            view.extent_type(),
            FeatureExtentTypes::SymmetricFeatureExtentType
        );
        assert!(view.symmetric_extent().is_some());
        let computed = comp.compute_extrude(id).unwrap();
        // Spanning z=−2 to +2 (total height 4) over the unit circle:
        // 4 × π × 1² = 4π.
        assert!((computed.volume - 4.0 * std::f64::consts::PI).abs() < 1e-9);
    }

    #[test]
    fn surface_extrude_accepts_only_new_body_or_new_component() {
        // §5.2 creation check 2.
        let (mut comp, profile) = circle_component();
        let mut input = ExtrudeFeatures::new(&comp)
            .create_input(Some(profile), FeatureOperations::CutFeatureOperation)
            .unwrap();
        input.set_is_solid(false);
        input
            .set_one_side_extent(
                Some(ExtentDefinition::create_distance(Some(ValueInput::Real(1.0))).unwrap()),
                ExtentDirection::Positive,
                Some(ValueInput::Real(0.0)),
            )
            .unwrap();
        let err = ExtrudeFeatures::add(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // NewBody passes.
        input.operation = FeatureOperations::NewBodyFeatureOperation;
        assert!(ExtrudeFeatures::add(&mut comp, &input).is_ok());
    }

    #[test]
    fn thin_extrude_on_a_direct_design_fails_code_3() {
        // §24.7 ExtrudeFeature row: isThinExtrude, setThinExtrude and both wall locations
        // fail in a direct design.
        let mut comp = Component::new_direct();
        let profile = comp.add_profile(square_profile());
        let id = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(2.0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        assert_eq!(
            ExtrudeFeature::set_is_thin_extrude(&mut comp, id, true)
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            ExtrudeFeature::set_thin_extrude(
                &mut comp,
                id,
                ThinExtrudeWallLocation::Side1,
                Some(ValueInput::Real(0.2)),
                ThinExtrudeWallLocation::Side1,
                None
            )
            .unwrap_err()
            .code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    fn square_profile_with_radius(radius: f64) -> ProfileGeometry {
        // A circle profile of the given radius (the thin-extrude circle fixture).
        ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Circle {
                center: Point3::ORIGIN,
                radius,
            },
        }
    }

    #[test]
    fn a_removed_to_entity_body_or_creation_occurrence_is_refused() {
        // §3.5: a to-entity body or a creation occurrence an active Remove
        // has removed is absent from the end of the Remove onward, so add
        // refuses it (code 3); rolled back before the Removes it is an input
        // again.
        let (mut comp, profile) = circle_component();
        let gone = cw_topology::BodyId::new(9);
        let occurrence = comp.allocate_occurrence();
        let first = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Occurrence(occurrence)),
        )
        .unwrap();

        let mut to_gone = ExtrudeFeatures::new(&comp)
            .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        to_gone
            .set_one_side_to_extent(Some(ExtentEntity::BRepBody), false, None)
            .unwrap();
        to_gone
            .extent_one
            .as_mut()
            .unwrap()
            .set_to_entity_identity(Some(crate::extent::GeometryIdentity::Body(gone)))
            .unwrap();
        let err = ExtrudeFeatures::add(&mut comp, &to_gone).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        let mut in_gone = ExtrudeFeatures::new(&comp)
            .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        in_gone
            .set_distance_extent(false, Some(ValueInput::Real(1.0)))
            .unwrap();
        in_gone.set_creation_occurrence(Some(occurrence));
        let err = ExtrudeFeatures::add(&mut comp, &in_gone).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(first).unwrap();
        assert!(ExtrudeFeatures::add(&mut comp, &to_gone).is_ok());
        assert!(ExtrudeFeatures::add(&mut comp, &in_gone).is_ok());
    }
}
