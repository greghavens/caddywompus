//! §6 Flanges: base, contour and edge flange inputs, the created feature record, the
//! edge-flange width definitions (§6.9), the compute-time rule/override validation of
//! §6.10 and the flange-angle test of §6.11.
//!
//! The [`FlangeFeatures`] collection owns the three factories (§6.1) and `add`; the input
//! objects are plain value objects (a factory that fails returns an error [`Result`]
//! carrying its message and code, and logs them as the last error). The created
//! [`FlangeFeature`] keeps the input snapshot, and its values live in the design's model
//! parameters (`distance`, `angle`, the edge widths and the override values).
//!
//! Base and contour flanges create a new sheet-metal body and take their values from the
//! component's active rule; with no active rule both creations succeed (§22.1). The
//! collection validates against the rule given to [`FlangeFeatures::set_active_rule`], or
//! the fail-safe rule (§4.4) when none is set. The base and contour factories and
//! profiles setters resolve each profile in the component and check its kind (closed for
//! base, open for contour). Value inputs are evaluated in their unit context at `add`
//! (lengths in cm, angle strings in degrees). The flange bodies themselves are not built
//! here: the component model has no body collection for sheet-metal features yet.
//!
//! Units: lengths in cm, angles in radians (§1.5). The edge-flange `angle` reads a real
//! in radians and a string in degrees (§6.5).

use std::cell::{OnceCell, RefCell};
use std::rc::{Rc, Weak};

use crate::body::EdgeRef;
use cw_features::extrude::{ProfileGeometry, ProfileId, ProfileShape};
use cw_features::{Component, ValueInput};
use cw_math::tolerance::kernel::resabs;
use cw_math::{Point3, Vector3};

use crate::body::{BodyKey, FaceRef, VertexRef};
use crate::enums::{
    BendPositionTypes, BendReliefShapes, FeatureOperations, FlangeDirections, FlangeExtentTypes,
    FlangeFeatureDefinitionTypes, FlangeHeightDatumTypes, FlangeOrientations, FlangeWidthTypes,
    ThreeBendReliefShapes, TwoBendReliefShapes,
};
use crate::error::{SheetMetalError, failure};
use crate::geometry;
use crate::overrides::{
    BendRadiusOverride, BendReliefOverride, OverrideHost, ThreeBendCornerOverride,
    TwoBendCornerOverride,
};
use crate::parameters::{
    Display, Numbers, ParameterStore, Quantity, Scope, SheetMetalParameter, Slot, normalize,
};
use crate::rules::{RuleBinding, SheetMetalRule};
use crate::timeline::{
    BodySet, CANNOT_BE_EDITED_MSG, ComputeStep, NameClass, Timeline, TimelineObject,
};
use crate::value::{self, api};

/// Identity of a created flange feature, allocated by [`FlangeFeatures::add`].
///
/// The crate models flanges standalone, so it uses its own id type: `cw_features::FeatureId`
/// is not constructible outside its own crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FlangeId(u32);

impl FlangeId {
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
// Profile resolution and value evaluation shared by the three inputs
// ---------------------------------------------------------------------------

/// Refusal: an edge flange needs at least one edge.
const NO_EDGES_MSG: &str = "an edge flange needs at least one edge";
/// Refusal: the same edge appears twice in the flange.
const DUPLICATE_EDGE_MSG: &str = "the same edge appears twice in the flange";
/// Refusal: a flange that runs up to an object takes a single edge definition.
const TO_OBJECT_SINGLE_EDGE_MSG: &str =
    "a flange that runs up to an object takes a single edge definition";
/// Refusal: the object a flange runs up to is of a kind it cannot run up to.
const TO_OBJECT_KIND_MSG: &str = "a flange can only run up to a flat face, a construction plane, a vertex or a construction point";
/// Refusal: the face a flange runs up to is curved.
const TO_OBJECT_FACE_NOT_FLAT_MSG: &str = "a flange can only run up to a flat face";
/// Refusal: an edge flange's to-object extent was not set before add.
const TO_OBJECT_UNSET_MSG: &str = "set the object the flange runs up to before adding it";
/// Refusal: a flange edge is not an edge of the design.
const EDGE_UNRESOLVED_MSG: &str = "the flange edge is not an edge of this design";
/// Refusal: a flange edge is not straight.
const EDGE_NOT_STRAIGHT_MSG: &str = "a flange can only be added to a straight edge";
/// Refusal: the flange edges lie on more than one body.
const EDGES_ON_SEVERAL_BODIES_MSG: &str = "the flange edges must all lie on one sheet-metal body";
/// Refusal: a flange edge does not run along the outline of a flat face of the sheet.
const EDGE_NOT_SHEET_OUTLINE_MSG: &str =
    "a flange edge must run along the outline of a flat face of the sheet";
/// Refusal: a flange width reaches past an end of its edge.
const WIDTH_TOO_WIDE_MSG: &str = "the flange width does not fit on its edge";
/// Refusal: an edge flange's distance extent was not set before add.
const DISTANCE_UNSET_MSG: &str = "set the flange distance before adding it";
/// Refusal: a symmetric flange width needs a value.
const SYMMETRIC_WIDTH_UNSET_MSG: &str = "a symmetric flange width needs a value";
/// Refusal: a symmetric flange width must be greater than zero.
const SYMMETRIC_WIDTH_MSG: &str = "a symmetric flange width must be greater than zero";
/// Refusal: a two-sided flange width needs both distances.
const TWO_SIDED_UNSET_MSG: &str = "a two-sided flange width needs both distances";
/// Refusal: both two-sided flange widths must be greater than zero.
const TWO_SIDED_WIDTH_MSG: &str = "both two-sided flange widths must be greater than zero";
/// Refusal: a flange set back from both ends needs both offsets.
const TWO_OFFSETS_UNSET_MSG: &str = "a flange set back from both ends needs both offsets";
/// Refusal: an active bend radius override needs its radius.
const RADIUS_OVERRIDE_UNSET_MSG: &str = "an active bend radius override needs its radius";
/// Refusal: the bend radius override must be greater than zero.
const RADIUS_OVERRIDE_NOT_POSITIVE_MSG: &str = "the bend radius override must be greater than zero";
/// Refusal: a base flange needs at least one profile.
const NO_PROFILES_MSG: &str = "a base flange needs at least one profile";
/// Turning on an override a flange kind does not take (code 3): a base flange takes none, a
/// contour flange only the bend radius.
const BASE_NO_OVERRIDES_MSG: &str = "a base flange takes no rule overrides";
const CONTOUR_RADIUS_ONLY_MSG: &str = "a contour flange takes only a bend radius override";
/// Refusal: the second distance needs a value.
const DISTANCE_TWO_NULL_MSG: &str = "the second distance needs a value";
/// `distanceTwo` set outside a two-sided direction.
const DISTANCE_TWO_NOT_TWO_SIDED_MSG: &str =
    "the second distance applies only to a two-sided direction: set one first";
/// The empty-profiles message of the base and contour factories (code 3).
const PROFILES_EMPTY_MSG: &str = "profiles must contain at least one profile";
/// A profile that does not resolve to geometry in the given component (code 3).
const PROFILE_UNRESOLVED_MSG: &str = "profile does not resolve to geometry in this component";
/// Profiles whose planes are not parallel (§6.1; code 3).
const PROFILES_NOT_PARALLEL_MSG: &str = "the profiles must lie in parallel planes";
/// A base flange profile that is open (§6.3: base flange profiles are closed; code 3).
const BASE_PROFILE_OPEN_MSG: &str = "base flange profiles must be closed";
/// A contour flange profile that is closed (§6.4: contour flange profiles are open; code 3).
const CONTOUR_PROFILE_CLOSED_MSG: &str = "contour flange profiles must be open";
/// A length member whose value does not evaluate to a finite length (code 3).
const DISTANCE_NOT_LENGTH_MSG: &str = "distance does not evaluate to a length";
/// The edge-flange angle when it does not evaluate to a finite angle (code 3).
const ANGLE_NOT_ANGLE_MSG: &str = "angle does not evaluate to an angle";
/// An edge-definition width, distance or offset that does not evaluate to a finite length
/// (code 3).
const EDGE_VALUE_NOT_LENGTH_MSG: &str = "edge definition value does not evaluate to a length";

/// Resolves every profile in `component` and checks it is closed (`closed` true, the
/// base flange) or open (`closed` false, the contour flange). An empty list, a profile
/// that does not resolve there, or one of the wrong kind fails with code 3.
fn check_profiles(
    component: &Component,
    profiles: &[ProfileId],
    closed: bool,
) -> Result<Vec<ProfileGeometry>, SheetMetalError> {
    if profiles.is_empty() {
        return Err(SheetMetalError::BadApi(PROFILES_EMPTY_MSG));
    }
    let mut geometry = Vec::with_capacity(profiles.len());
    for &id in profiles {
        let is_closed = match component.profile(id).map(|geometry| &geometry.shape) {
            Some(ProfileShape::Circle { .. }) => true,
            Some(ProfileShape::Polygon { closed, .. }) => *closed,
            Some(ProfileShape::Unresolved) | None => {
                return Err(SheetMetalError::BadApi(PROFILE_UNRESOLVED_MSG));
            }
        };
        if is_closed != closed {
            return Err(SheetMetalError::BadApi(if closed {
                BASE_PROFILE_OPEN_MSG
            } else {
                CONTOUR_PROFILE_CLOSED_MSG
            }));
        }
        geometry.push(
            component
                .profile(id)
                .cloned()
                .expect("the profile resolved above"),
        );
    }
    check_parallel(&geometry)?;
    Ok(geometry)
}

/// The profiles must lie in parallel planes (§6.1, §6.3, §6.4): every profile normal is
/// parallel to the first one (either sense).
fn check_parallel(geometry: &[ProfileGeometry]) -> Result<(), SheetMetalError> {
    let Some(first) = geometry.first() else {
        return Ok(());
    };
    let n0 = first.normal.normalized();
    for profile in &geometry[1..] {
        let n = profile.normal.normalized();
        if n0.cross(n).length() > 1e-9 {
            return Err(SheetMetalError::BadApi(PROFILES_NOT_PARALLEL_MSG));
        }
    }
    Ok(())
}

/// The value of a length member, or `message` (code 3) when it does not evaluate to a
/// finite length.
fn length_of(
    scope: &Scope,
    value: &ValueInput,
    message: &'static str,
) -> Result<f64, SheetMetalError> {
    scope
        .evaluate(value, value::LENGTH)
        .ok_or(SheetMetalError::BadApi(message))
}

// ---------------------------------------------------------------------------
// §6.3 BaseFlangeInput
// ---------------------------------------------------------------------------

/// [`BaseFlangeInput`]: closed profiles in parallel planes, orientation and operation.
///
/// Defaults on the new input (§6.1): `orientation` = SideOne, `operation` = NewBody.
#[derive(Clone, Debug)]
pub struct BaseFlangeInput {
    inner: Vec<ProfileGeometry>,
    profiles: Vec<ProfileId>,
    geometry: Vec<ProfileGeometry>,
    orientation: FlangeOrientations,
    operation: FeatureOperations,
}

impl BaseFlangeInput {
    /// `createBaseFlangeInput(profiles)` (§6.1). The profiles are closed and must lie in
    /// parallel planes; an empty list, a profile that does not resolve in `component`, an
    /// open profile and profiles in planes that are not parallel fail with code 3.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] for an empty list, an unresolvable or an open profile.
    pub fn new(component: &Component, profiles: Vec<ProfileId>) -> Result<Self, SheetMetalError> {
        let geometry = check_profiles(component, &profiles, true)?;
        Ok(Self {
            profiles,
            geometry,
            inner: Vec::new(),
            orientation: FlangeOrientations::SideOne,
            operation: FeatureOperations::NewBody,
        })
    }

    /// `profiles` (§6.3).
    #[must_use]
    pub fn profiles(&self) -> &[ProfileId] {
        &self.profiles
    }

    /// `setProfiles` (§6.3): replaces the list after resolving every profile in
    /// `component` — an empty list, an unresolvable or an open profile fails with code 3
    /// and leaves the stored list unchanged.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] for an empty list, an unresolvable or an open profile.
    pub fn set_profiles(
        &mut self,
        component: &Component,
        profiles: Vec<ProfileId>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            self.geometry = check_profiles(component, &profiles, true)?;
            self.profiles = profiles;
            self.inner.clear();
            Ok(true)
        })
    }

    /// Attach the inner boundaries of a single resolved sketch region. Replacing
    /// the outer selection with `set_profiles` clears these boundaries.
    ///
    /// # Errors
    /// Fails for multiple outer regions or for open, missing or off-plane loops.
    pub fn set_inner_loops(
        &mut self,
        component: &Component,
        loops: &[ProfileId],
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            if loops.is_empty() {
                self.inner.clear();
                return Ok(true);
            }
            let [outer] = self.geometry.as_slice() else {
                return Err(SheetMetalError::BadApi("select one region for inner loops"));
            };
            let inner = check_profiles(component, loops, true)?;
            let normal = outer.normal.normalized();
            for hole in &inner {
                if normal.cross(hole.normal.normalized()).length() > 1e-9
                    || (hole.origin - outer.origin).dot(normal).abs() > 1e-7
                {
                    return Err(SheetMetalError::BadApi(
                        "inner loops must lie in the profile plane",
                    ));
                }
            }
            self.inner = inner;
            Ok(true)
        })
    }

    /// `orientation` (§6.3): the side of the profile plane the thickness goes on;
    /// default SideOne.
    #[must_use]
    pub const fn orientation(&self) -> FlangeOrientations {
        self.orientation
    }

    /// `setOrientation` (§6.3): every orientation is accepted.
    pub const fn set_orientation(&mut self, orientation: FlangeOrientations) -> bool {
        self.orientation = orientation;
        true
    }

    /// `operation` (§6.3): default NewBody.
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// `setOperation` (§6.3, §1.10): Join, Cut and Intersect are rejected on this input
    /// with the base-flange message (code 3).
    pub fn set_operation(&mut self, operation: FeatureOperations) -> Result<bool, SheetMetalError> {
        api(|| match operation {
            FeatureOperations::NewBody | FeatureOperations::NewComponent => {
                self.operation = operation;
                Ok(true)
            }
            FeatureOperations::Join | FeatureOperations::Cut | FeatureOperations::Intersect => {
                Err(SheetMetalError::BadApi(
                    "Only NewBodyFeatureOperation and NewComponentFeatureOperation are \
                     supported for base flange",
                ))
            }
        })
    }
}

// ---------------------------------------------------------------------------
// §6.4 ContourFlangeInput
// ---------------------------------------------------------------------------

/// [`ContourFlangeInput`]: open profiles in parallel planes with a one-sided, symmetric
/// or two-sided extent.
///
/// Defaults on the new input (§6.1): `direction` = OneSide, `orientation` = SideOne,
/// `operation` = NewBody, bend-radius override off.
#[derive(Clone, Debug)]
pub struct ContourFlangeInput {
    profiles: Vec<ProfileId>,
    geometry: Vec<ProfileGeometry>,
    direction: FlangeDirections,
    distance: ValueInput,
    distance_two: Option<ValueInput>,
    orientation: FlangeOrientations,
    operation: FeatureOperations,
    bend_radius_override: BendRadiusOverride,
}

impl ContourFlangeInput {
    /// `createContourFlangeInput(profiles, distance)` (§6.1). `distance` is a length (a
    /// real is in cm) and becomes the flange length for a one-sided extent; the factory
    /// sets direction OneSide with it. The profiles are resolved in `component`: an empty
    /// list, an unresolvable or a closed profile, or profiles in planes that are not
    /// parallel, fail with code 3.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] for an empty list, an unresolvable or a closed profile.
    pub fn new(
        component: &Component,
        profiles: Vec<ProfileId>,
        distance: ValueInput,
    ) -> Result<Self, SheetMetalError> {
        let geometry = check_profiles(component, &profiles, false)?;
        Ok(Self {
            profiles,
            geometry,
            direction: FlangeDirections::OneSide,
            distance,
            distance_two: None,
            orientation: FlangeOrientations::SideOne,
            operation: FeatureOperations::NewBody,
            bend_radius_override: BendRadiusOverride::input(),
        })
    }

    /// `profiles` (§6.4).
    #[must_use]
    pub fn profiles(&self) -> &[ProfileId] {
        &self.profiles
    }

    /// `setProfiles` (§6.4): replaces the list after resolving every profile in
    /// `component` — an empty list, an unresolvable or a closed profile fails with code 3
    /// and leaves the stored list unchanged.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] for an empty list, an unresolvable or a closed profile.
    pub fn set_profiles(
        &mut self,
        component: &Component,
        profiles: Vec<ProfileId>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            self.geometry = check_profiles(component, &profiles, false)?;
            self.profiles = profiles;
            Ok(true)
        })
    }

    /// `setOneSideDirection(distance)` (§6.4): one-sided extrusion; a negative distance
    /// reverses the direction (geometry, not stored state).
    pub fn set_one_side_direction(&mut self, distance: ValueInput) -> bool {
        self.direction = FlangeDirections::OneSide;
        self.distance = distance;
        self.distance_two = None;
        true
    }

    /// `setSymmetricDirection(distance)` (§6.4): the same distance on both sides; the
    /// parameter retains its sign while both signs give identical measured bounds.
    pub fn set_symmetric_direction(&mut self, distance: ValueInput) -> bool {
        self.direction = FlangeDirections::Symmetric;
        self.distance = distance;
        self.distance_two = None;
        true
    }

    /// `setTwoSidesDirection(distanceOne, distanceTwo)` (§6.4).
    pub fn set_two_sides_direction(
        &mut self,
        distance_one: ValueInput,
        distance_two: ValueInput,
    ) -> bool {
        self.direction = FlangeDirections::TwoSides;
        self.distance = distance_one;
        self.distance_two = Some(distance_two);
        true
    }

    /// `direction` (§6.4): changed only by the three set methods; default OneSide.
    #[must_use]
    pub const fn direction(&self) -> FlangeDirections {
        self.direction
    }

    /// `distance` (§6.4): the one-sided or symmetric distance, or the first distance of a
    /// two-sided extent.
    #[must_use]
    pub fn distance(&self) -> &ValueInput {
        &self.distance
    }

    /// The `distance` setter (§6.4): stores the new value.
    pub fn set_distance(&mut self, distance: ValueInput) -> bool {
        self.distance = distance;
        true
    }

    /// `distanceTwo` getter (§6.4): returns the stored value only in
    /// TwoSides mode, null otherwise.
    #[must_use]
    pub fn distance_two(&self) -> Option<&ValueInput> {
        (self.direction == FlangeDirections::TwoSides)
            .then_some(())
            .and(self.distance_two.as_ref())
    }

    /// `distanceTwo(value)` setter (§6.4): outside TwoSides mode it fails (code 3) and
    /// nothing changes; in TwoSides mode a null value fails too (code 3).
    pub fn set_distance_two(&mut self, value: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        api(|| {
            if self.direction != FlangeDirections::TwoSides {
                return Err(SheetMetalError::BadApi(DISTANCE_TWO_NOT_TWO_SIDED_MSG));
            }
            let Some(value) = value else {
                return Err(SheetMetalError::BadApi(DISTANCE_TWO_NULL_MSG));
            };
            self.distance_two = Some(value);
            Ok(true)
        })
    }

    /// `orientation` (§6.4): default SideOne.
    #[must_use]
    pub const fn orientation(&self) -> FlangeOrientations {
        self.orientation
    }

    /// `setOrientation` (§6.4): every orientation is accepted.
    pub const fn set_orientation(&mut self, orientation: FlangeOrientations) -> bool {
        self.orientation = orientation;
        true
    }

    /// `operation` (§6.4): default NewBody.
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// `setOperation` (§6.4, §1.10): Join, Cut and Intersect are rejected on this input
    /// with the contour message (code 3).
    pub fn set_operation(&mut self, operation: FeatureOperations) -> Result<bool, SheetMetalError> {
        api(|| match operation {
            FeatureOperations::NewBody | FeatureOperations::NewComponent => {
                self.operation = operation;
                Ok(true)
            }
            FeatureOperations::Join | FeatureOperations::Cut | FeatureOperations::Intersect => {
                Err(SheetMetalError::BadApi(
                    "Only NewBodyFeatureOperation and NewComponentFeatureOperation are \
                     supported for contour flange",
                ))
            }
        })
    }

    /// `bendRadiusOverride` (§6.4): never null; default off. The contour input supports
    /// only this override (§5.6): the other three are refused.
    #[must_use]
    pub fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// The mutable bend-radius override, for setting the value before `add`.
    #[must_use]
    pub fn bend_radius_override_mut(&mut self) -> &mut BendRadiusOverride {
        &mut self.bend_radius_override
    }
}

// ---------------------------------------------------------------------------
// §6.9 FlangeEdgeDefinition (width definitions)
// ---------------------------------------------------------------------------

/// §6.9 FlangeEdgeDefinition and its four width subclasses, merged into one struct: the
/// width kind selects the stored values (symmetric: midpoint-to-each-side width; two-sided:
/// independent distances; two-offsets: offsets from the edge ends).
///
/// `isTemporary` (§1.6) is true while the definition is attached to an input; on a created
/// feature the `xxxValue` accessors read null and the `xxxValue` setters are refused
/// (code 3). A created feature's width values are its model parameters
/// ([`FlangeFeature::edge_width`], [`FlangeFeature::edge_distances`],
/// [`FlangeFeature::edge_offsets`]).
#[derive(Clone, Debug)]
pub struct FlangeEdgeDefinition {
    edge: EdgeRef,
    width: FlangeWidthTypes,
    /// The symmetric width (midpoint to each side; the total width is 2×width).
    width_value: Option<ValueInput>,
    /// Two-sided `distanceOne` / two-offsets `offsetOne`.
    first: Option<ValueInput>,
    /// Two-sided `distanceTwo` / two-offsets `offsetTwo`.
    second: Option<ValueInput>,
    temporary: bool,
}

/// Refusals of the edge-definition setters on a created feature's definition (code 3).
const EDGE_SET_MSG: &str =
    "the edge is set on an input's edge definition only, not on a created feature's";
const WIDTH_VALUE_MSG: &str =
    "widthValue is set on an input's edge definition only, not on a created feature's";
const DISTANCE_ONE_VALUE_MSG: &str =
    "distanceOneValue is set on an input's edge definition only, not on a created feature's";
const DISTANCE_TWO_VALUE_MSG: &str =
    "distanceTwoValue is set on an input's edge definition only, not on a created feature's";
const OFFSET_ONE_VALUE_MSG: &str =
    "offsetOneValue is set on an input's edge definition only, not on a created feature's";
const OFFSET_TWO_VALUE_MSG: &str =
    "offsetTwoValue is set on an input's edge definition only, not on a created feature's";

impl FlangeEdgeDefinition {
    fn new(edge: EdgeRef, width: FlangeWidthTypes) -> Self {
        Self {
            edge,
            width,
            width_value: None,
            first: None,
            second: None,
            temporary: true,
        }
    }

    /// `edge` (§6.9): add checks that it is a straight edge along the outline of a flat
    /// face of the sheet.
    #[must_use]
    pub const fn edge(&self) -> EdgeRef {
        self.edge
    }

    /// The `edge` setter (§6.9): input context only; a created feature's definition
    /// refuses it with code 3.
    pub fn set_edge(&mut self, edge: EdgeRef) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(EDGE_SET_MSG));
            }
            self.edge = edge;
            Ok(true)
        })
    }

    /// `widthType` (§6.9).
    #[must_use]
    pub const fn width_type(&self) -> FlangeWidthTypes {
        self.width
    }

    /// `isTemporary` (§6.9, §1.6).
    #[must_use]
    pub const fn is_temporary(&self) -> bool {
        self.temporary
    }

    /// `widthValue` (§6.9, §1.6): non-null only in the input context, for the symmetric
    /// width.
    #[must_use]
    pub fn width_value(&self) -> Option<&ValueInput> {
        (self.temporary && self.width == FlangeWidthTypes::Symmetric)
            .then_some(())
            .and(self.width_value.as_ref())
    }

    /// The symmetric `widthValue` setter (§1.6): input context only.
    pub fn set_width_value(&mut self, value: ValueInput) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(WIDTH_VALUE_MSG));
            }
            self.width_value = Some(value);
            Ok(true)
        })
    }

    /// `distanceOne` / `offsetOne` (§6.9): the first two-sided distance or the first
    /// two-offsets offset; null for the other widths.
    #[must_use]
    pub fn first_value(&self) -> Option<&ValueInput> {
        (self.temporary && self.width_uses_two())
            .then_some(())
            .and(self.first.as_ref())
    }

    /// `distanceTwo` / `offsetTwo` (§6.9): the second two-sided distance or the second
    /// two-offsets offset; null for the other widths.
    #[must_use]
    pub fn second_value(&self) -> Option<&ValueInput> {
        (self.temporary && self.width_uses_two())
            .then_some(())
            .and(self.second.as_ref())
    }

    /// The first-value setter (§1.6): input context only.
    pub fn set_first_value(&mut self, value: ValueInput) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                let msg = if self.width == FlangeWidthTypes::TwoSided {
                    DISTANCE_ONE_VALUE_MSG
                } else {
                    OFFSET_ONE_VALUE_MSG
                };
                return Err(SheetMetalError::BadApi(msg));
            }
            self.first = Some(value);
            Ok(true)
        })
    }

    /// The second-value setter (§1.6): input context only.
    pub fn set_second_value(&mut self, value: ValueInput) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                let msg = if self.width == FlangeWidthTypes::TwoSided {
                    DISTANCE_TWO_VALUE_MSG
                } else {
                    OFFSET_TWO_VALUE_MSG
                };
                return Err(SheetMetalError::BadApi(msg));
            }
            self.second = Some(value);
            Ok(true)
        })
    }

    /// The created feature's copy of this definition (§1.6): `isTemporary` false.
    fn materialized(&self) -> Self {
        Self {
            temporary: false,
            ..self.clone()
        }
    }

    fn width_uses_two(&self) -> bool {
        matches!(
            self.width,
            FlangeWidthTypes::TwoSided | FlangeWidthTypes::TwoOffsets
        )
    }
}

// ---------------------------------------------------------------------------
// §6.5 the to-object target
// ---------------------------------------------------------------------------

/// The entity a to-object edge flange runs to (§6.5). A planar face, a construction plane,
/// a vertex and a construction point are accepted; the other kinds are refused by
/// `setToObjectExtent` (code 3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FlangeToEntity {
    /// A construction plane through `origin` with unit `normal`.
    ConstructionPlane {
        /// A point on the plane.
        origin: Point3,
        /// The plane normal.
        normal: Vector3,
    },
    /// A face of a sheet body; it must be planar.
    Face(FaceRef),
    /// A vertex of a sheet body.
    Vertex(VertexRef),
    /// A construction point.
    ConstructionPoint(Point3),
    /// An edge (refused).
    Edge(crate::body::EdgeRef),
    /// A whole body (refused).
    Body(BodyKey),
    /// A sketch profile (refused).
    Profile(ProfileId),
}

impl FlangeToEntity {
    /// Whether `setToObjectExtent` accepts the kind.
    const fn is_accepted(self) -> bool {
        matches!(
            self,
            Self::ConstructionPlane { .. }
                | Self::Face(_)
                | Self::Vertex(_)
                | Self::ConstructionPoint(_)
        )
    }
}

// ---------------------------------------------------------------------------
// §6.5 EdgeFlangeInput
// ---------------------------------------------------------------------------

/// [`EdgeFlangeInput`]: straight outside edges of one sheet-metal body with a distance or
/// to-object extent.
///
/// Defaults (§6.1): extent = Distance, `angle` = 90°, `heightDatumType` = OuterFaces,
/// `bendPositionType` = StartEdge, `isMiteredCorners` = true, `isFlipped` = false, every
/// override off. `distance` may be null when a to-object extent is set afterwards.
/// The angle an edge flange bends by when none is set: 90° (the expression its parameter
/// starts with).
const DEFAULT_EDGE_FLANGE_ANGLE: &str = "90.0 deg";

#[derive(Clone, Debug)]
pub struct EdgeFlangeInput {
    edge_definitions: Vec<FlangeEdgeDefinition>,
    extent: FlangeExtentTypes,
    distance: Option<ValueInput>,
    angle: ValueInput,
    /// Whether `angle` was set; the getter reads null until then.
    angle_given: bool,
    height_datum: FlangeHeightDatumTypes,
    bend_position: BendPositionTypes,
    is_mitered_corners: bool,
    is_flipped: bool,
    to_entity: Option<FlangeToEntity>,
    to_entity_offset: Option<ValueInput>,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
    two_bend_corner_override: TwoBendCornerOverride,
    three_bend_corner_override: ThreeBendCornerOverride,
    /// The design the input was made for; a face target is looked up in it.
    timeline: Option<Timeline>,
}

impl EdgeFlangeInput {
    /// `createEdgeFlangeInput(edges, distance)` (§6.1). The edges must be straight outside
    /// edges of one sheet-metal body, which `add` checks; an empty array is accepted here,
    /// and each given edge becomes a full-length edge definition.
    #[must_use]
    pub fn new(edges: Vec<EdgeRef>, distance: Option<ValueInput>) -> Self {
        let edge_definitions = edges
            .into_iter()
            .map(|edge| FlangeEdgeDefinition::new(edge, FlangeWidthTypes::FullEdge))
            .collect();
        Self {
            edge_definitions,
            extent: FlangeExtentTypes::Distance,
            distance,
            angle: ValueInput::Expression(DEFAULT_EDGE_FLANGE_ANGLE.to_owned()),
            angle_given: false,
            height_datum: FlangeHeightDatumTypes::OuterFaces,
            bend_position: BendPositionTypes::StartEdge,
            is_mitered_corners: true,
            is_flipped: false,
            to_entity: None,
            to_entity_offset: None,
            timeline: None,
            bend_radius_override: BendRadiusOverride::input(),
            bend_relief_override: BendReliefOverride::input(),
            two_bend_corner_override: TwoBendCornerOverride::input(),
            three_bend_corner_override: ThreeBendCornerOverride::input(),
        }
    }

    /// `edgeDefinitions` (§6.9, §6.5).
    #[must_use]
    pub fn edge_definitions(&self) -> &[FlangeEdgeDefinition] {
        &self.edge_definitions
    }

    /// `addFullLengthEdge(edge)` (§6.9): the flange covers the edge from end to end. The
    /// edge is checked when the flange is added, so this returns the new definition's
    /// index.
    #[must_use]
    pub fn add_full_length_edge(&mut self, edge: EdgeRef) -> usize {
        self.edge_definitions
            .push(FlangeEdgeDefinition::new(edge, FlangeWidthTypes::FullEdge));
        self.edge_definitions.len() - 1
    }

    /// `addSymmetricEdge(edge, width)` (§6.9): centered on the edge midpoint; `width` is
    /// measured from the midpoint to each side, so the total width is 2×width.
    #[must_use]
    pub fn add_symmetric_edge(&mut self, edge: EdgeRef, width: ValueInput) -> usize {
        let mut def = FlangeEdgeDefinition::new(edge, FlangeWidthTypes::Symmetric);
        def.width_value = Some(width);
        self.edge_definitions.push(def);
        self.edge_definitions.len() - 1
    }

    /// `addTwoSidedEdge(edge, distanceOne, distanceTwo)` (§6.9): each side's width is
    /// measured independently from the edge midpoint (§22.1: `distanceOne` goes toward the
    /// topological end, `distanceTwo` toward the other end).
    #[must_use]
    pub fn add_two_sided_edge(
        &mut self,
        edge: EdgeRef,
        distance_one: ValueInput,
        distance_two: ValueInput,
    ) -> usize {
        let mut def = FlangeEdgeDefinition::new(edge, FlangeWidthTypes::TwoSided);
        def.first = Some(distance_one);
        def.second = Some(distance_two);
        self.edge_definitions.push(def);
        self.edge_definitions.len() - 1
    }

    /// `addTwoOffsetsEdge(edge, offsetOne, offsetTwo)` (§6.9): each side is offset from its
    /// end of the edge; a negative offset pulls the flange in from the edge end, a positive
    /// offset extends it past the end (§22.1).
    #[must_use]
    pub fn add_two_offsets_edge(
        &mut self,
        edge: EdgeRef,
        offset_one: ValueInput,
        offset_two: ValueInput,
    ) -> usize {
        let mut def = FlangeEdgeDefinition::new(edge, FlangeWidthTypes::TwoOffsets);
        def.first = Some(offset_one);
        def.second = Some(offset_two);
        self.edge_definitions.push(def);
        self.edge_definitions.len() - 1
    }

    /// `deleteMe` (§6.9): removes the definition at `index` from the input, the last one
    /// included (add then refuses an input with no edges).
    pub fn delete_definition(&mut self, index: usize) -> bool {
        if index >= self.edge_definitions.len() {
            return false;
        }
        self.edge_definitions.remove(index);
        true
    }

    /// `setDistanceExtent(distance)` (§6.5): sets extent = Distance with `distance` as the
    /// flange height (a length), clearing any to-object entity and offset; it succeeds
    /// when the extent is already Distance too.
    pub fn set_distance_extent(&mut self, distance: ValueInput) -> bool {
        self.extent = FlangeExtentTypes::Distance;
        self.distance = Some(distance);
        self.to_entity = None;
        self.to_entity_offset = None;
        true
    }

    /// `setToObjectExtent(toEntity, offset)` (§6.5): sets extent = ToObject and clears the
    /// distance. `toEntity` must be a planar face, a construction plane, a vertex or a
    /// construction point; a curved face and any other kind fail with code 3, each with
    /// its own message. The offset is not range-checked: a negative one shortens the
    /// flange, 0 ends it at the entity. One edge only — `add` refuses more.
    pub fn set_to_object_extent(
        &mut self,
        to_entity: FlangeToEntity,
        offset: ValueInput,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            if !to_entity.is_accepted() {
                return Err(SheetMetalError::BadApi(TO_OBJECT_KIND_MSG));
            }
            if let (FlangeToEntity::Face(face), Some(timeline)) = (to_entity, &self.timeline) {
                let curved = timeline.with_bodies(|bodies| {
                    bodies.body_of_face(face).is_some_and(|body| {
                        !matches!(body.face_surface(face), Some(cw_geom::Surface::Plane(_)))
                    })
                });
                if curved {
                    return Err(SheetMetalError::BadApi(TO_OBJECT_FACE_NOT_FLAT_MSG));
                }
            }
            self.extent = FlangeExtentTypes::ToObject;
            self.distance = None;
            self.to_entity = Some(to_entity);
            self.to_entity_offset = Some(offset);
            Ok(true)
        })
    }

    /// `angle` (§6.5): an angle; a real is in radians, and a bare number in a string is in
    /// radians too. Null until it is set; the flange then bends by its default of 90°.
    /// Only an angle within ε of ±π is refused, when the flange is added
    /// ([`flange_angle_check`]).
    #[must_use]
    pub fn angle(&self) -> Option<&ValueInput> {
        self.angle_given.then_some(&self.angle)
    }

    /// The angle the flange bends by: the value set, or the default.
    pub(crate) fn angle_value(&self) -> &ValueInput {
        &self.angle
    }

    /// The `angle` setter (§6.5): stores the value; the range test runs at compute/add.
    pub fn set_angle(&mut self, angle: ValueInput) -> bool {
        self.angle = angle;
        self.angle_given = true;
        true
    }

    /// `heightDatumType` (§6.5): default OuterFaces.
    #[must_use]
    pub const fn height_datum_type(&self) -> FlangeHeightDatumTypes {
        self.height_datum
    }

    /// The `heightDatumType` setter (§6.5).
    pub const fn set_height_datum_type(&mut self, height_datum: FlangeHeightDatumTypes) -> bool {
        self.height_datum = height_datum;
        true
    }

    /// `bendPositionType` (§6.5): default StartEdge. The setter takes every value of the
    /// enum, Legacy included.
    #[must_use]
    pub const fn bend_position_type(&self) -> BendPositionTypes {
        self.bend_position
    }

    /// The `bendPositionType` setter (§6.5): every value is accepted.
    pub const fn set_bend_position_type(&mut self, bend_position: BendPositionTypes) -> bool {
        self.bend_position = bend_position;
        true
    }

    /// `isMiteredCorners` (§6.5): default true.
    #[must_use]
    pub const fn is_mitered_corners(&self) -> bool {
        self.is_mitered_corners
    }

    /// The `isMiteredCorners` setter (§6.5).
    pub const fn set_is_mitered_corners(&mut self, is_mitered: bool) -> bool {
        self.is_mitered_corners = is_mitered;
        true
    }

    /// `isFlipped` (§6.5): default false; reverses the flange direction.
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    /// The `isFlipped` setter (§6.5).
    pub const fn set_is_flipped(&mut self, is_flipped: bool) -> bool {
        self.is_flipped = is_flipped;
        true
    }

    /// `distance` getter (§6.5): the factory value; null when the extent is ToObject.
    /// Change it with [`EdgeFlangeInput::set_distance_extent`].
    #[must_use]
    pub fn distance(&self) -> Option<&ValueInput> {
        self.distance.as_ref()
    }

    /// `toEntityOffset` getter (§6.5): null when the extent is Distance.
    #[must_use]
    pub fn to_entity_offset(&self) -> Option<&ValueInput> {
        self.to_entity_offset.as_ref()
    }

    /// `toEntity` getter (§6.5): null when the extent is Distance.
    #[must_use]
    pub const fn to_entity(&self) -> Option<FlangeToEntity> {
        self.to_entity
    }

    /// `extentType` getter (§6.5): default Distance.
    #[must_use]
    pub const fn extent_type(&self) -> FlangeExtentTypes {
        self.extent
    }

    /// `bendRadiusOverride` (§6.5, §5.6): never null; default off. The edge input
    /// supports all four overrides.
    #[must_use]
    pub fn bend_radius_override(&self) -> &BendRadiusOverride {
        &self.bend_radius_override
    }

    /// `bendReliefOverride` (§6.5, §5.6): never null; default off.
    #[must_use]
    pub fn bend_relief_override(&self) -> &BendReliefOverride {
        &self.bend_relief_override
    }

    /// `twoBendCornerOverride` (§6.5, §5.6): never null; default off.
    #[must_use]
    pub fn two_bend_corner_override(&self) -> &TwoBendCornerOverride {
        &self.two_bend_corner_override
    }

    /// `threeBendCornerOverride` (§6.5, §5.6): never null; default off.
    #[must_use]
    pub fn three_bend_corner_override(&self) -> &ThreeBendCornerOverride {
        &self.three_bend_corner_override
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

    /// The mutable two-bend corner override, for setting the values before `add`.
    #[must_use]
    pub fn two_bend_corner_override_mut(&mut self) -> &mut TwoBendCornerOverride {
        &mut self.two_bend_corner_override
    }

    /// The mutable three-bend corner override, for setting the values before `add`.
    #[must_use]
    pub fn three_bend_corner_override_mut(&mut self) -> &mut ThreeBendCornerOverride {
        &mut self.three_bend_corner_override
    }
}

// ---------------------------------------------------------------------------
// §6.2 FlangeFeatureInput (abstract base)
// ---------------------------------------------------------------------------

/// §6.2 FlangeFeatureInput: the abstract base the collection `add` accepts. The concrete
/// subclasses are [`BaseFlangeInput`], [`ContourFlangeInput`] and [`EdgeFlangeInput`].
#[derive(Clone, Debug)]
// An input is built once per add and moved into it, so the edge input's size costs
// nothing worth a box.
#[allow(clippy::large_enum_variant)]
pub enum FlangeFeatureInput {
    /// A base flange input (§6.3).
    Base(BaseFlangeInput),
    /// A contour flange input (§6.4).
    Contour(ContourFlangeInput),
    /// An edge flange input (§6.5).
    Edge(EdgeFlangeInput),
}

impl FlangeFeatureInput {
    /// The definition kind this input creates (§3 FlangeFeatureDefinitionTypes).
    #[must_use]
    pub const fn definition_type(&self) -> FlangeFeatureDefinitionTypes {
        match self {
            Self::Base(_) => FlangeFeatureDefinitionTypes::Base,
            Self::Contour(_) => FlangeFeatureDefinitionTypes::Contour,
            Self::Edge(_) => FlangeFeatureDefinitionTypes::Edge,
        }
    }

    /// The snapshot a created feature keeps (§1.6): the edge definitions and the
    /// overrides become feature-side copies (`isTemporary` false), so their `xxxValue`
    /// getters read null and their `xxxValue` setters are refused.
    fn materialized(self) -> Self {
        match self {
            Self::Base(base) => Self::Base(base),
            Self::Contour(mut contour) => {
                contour.bend_radius_override = contour.bend_radius_override.materialized();
                Self::Contour(contour)
            }
            Self::Edge(mut edge) => {
                edge.edge_definitions = edge
                    .edge_definitions
                    .iter()
                    .map(FlangeEdgeDefinition::materialized)
                    .collect();
                edge.bend_radius_override = edge.bend_radius_override.materialized();
                edge.bend_relief_override = edge.bend_relief_override.materialized();
                edge.two_bend_corner_override = edge.two_bend_corner_override.materialized();
                edge.three_bend_corner_override = edge.three_bend_corner_override.materialized();
                Self::Edge(edge)
            }
        }
    }
}

// ---------------------------------------------------------------------------
// §6.6 FlangeFeature (created feature record)
// ---------------------------------------------------------------------------

/// The one record every handle of a created flange shares.
#[derive(Debug)]
struct FlangeRecord {
    id: FlangeId,
    /// The number of the feature's default name, kept through type changes.
    number: u32,
    name: String,
    kind: FlangeFeatureDefinitionTypes,
    input: FlangeFeatureInput,
    /// The definition the geometric step computes: the input as given, before its edge
    /// definitions and overrides became feature-side copies.
    definition: FlangeFeatureInput,
    timeline: TimelineObject,
    /// The parameters that hold the flange's values and its override values.
    numbers: Numbers,
}

impl FlangeRecord {
    /// Brings the flange's parameters in line with its definition, and the feature-side
    /// copy of the input with the definition.
    fn reconcile(&mut self) {
        let timeline = self.timeline.timeline();
        let entry = self.timeline.entry();
        self.numbers
            .reconcile(&timeline, entry, flange_slots(&mut self.definition));
        self.input = self.definition.clone().materialized();
    }
}

/// A flange value a parameter holds.
fn flange_slot<'a>(
    role: &'static str,
    ordinal: usize,
    rank: Option<u32>,
    value: &'a mut ValueInput,
) -> Slot<'a> {
    let (quantity, display) = if role == "FlangeAngle" {
        (Quantity::Angle, Display::Radians)
    } else {
        (Quantity::Length, Display::Millimetres)
    };
    Slot {
        role,
        ordinal,
        quantity,
        display,
        rank,
        value,
    }
}

/// The flange values parameters hold, in creation order. A base flange holds none. A
/// contour flange holds its distance, its second distance when two-sided, then an active
/// bend-radius override. An edge flange holds the widths or offsets of each partial-width
/// edge in edge order, then its height and angle, the to-object offset when one is given
/// (never listed), then its active overrides; it lists the height and angle first.
fn flange_slots(input: &mut FlangeFeatureInput) -> Vec<Slot<'_>> {
    match input {
        FlangeFeatureInput::Base(_) => Vec::new(),
        FlangeFeatureInput::Contour(contour) => {
            let ContourFlangeInput {
                direction,
                distance,
                distance_two,
                bend_radius_override,
                ..
            } = contour;
            let mut slots = vec![flange_slot("AlongDistance", 0, Some(0), distance)];
            if *direction == FlangeDirections::TwoSides
                && let Some(two) = distance_two.as_mut()
            {
                slots.push(flange_slot("AgainstDistance", 0, Some(1), two));
            }
            let mut rank = 2;
            slots.extend(bend_radius_override.slots(&mut rank));
            slots
        }
        FlangeFeatureInput::Edge(edge) => {
            let EdgeFlangeInput {
                edge_definitions,
                extent,
                distance,
                angle,
                to_entity_offset,
                bend_radius_override,
                bend_relief_override,
                two_bend_corner_override,
                three_bend_corner_override,
                ..
            } = edge;
            let mut slots = Vec::new();
            let mut rank = 2;
            let next = |rank: &mut u32| {
                let current = *rank;
                *rank += 1;
                Some(current)
            };
            for (index, def) in edge_definitions.iter_mut().enumerate() {
                let FlangeEdgeDefinition {
                    width,
                    width_value,
                    first,
                    second,
                    ..
                } = def;
                let (one, two) = match width {
                    FlangeWidthTypes::FullEdge => continue,
                    FlangeWidthTypes::Symmetric => {
                        if let Some(value) = width_value.as_mut() {
                            slots.push(flange_slot("EdgeWidth", index, next(&mut rank), value));
                        }
                        continue;
                    }
                    FlangeWidthTypes::TwoSided => ("EdgeWidth_1", "EdgeWidth_2"),
                    FlangeWidthTypes::TwoOffsets => ("EdgeOffset_1", "EdgeOffset_2"),
                };
                if let Some(value) = first.as_mut() {
                    slots.push(flange_slot(one, index, next(&mut rank), value));
                }
                if let Some(value) = second.as_mut() {
                    slots.push(flange_slot(two, index, next(&mut rank), value));
                }
            }
            if *extent == FlangeExtentTypes::Distance
                && let Some(value) = distance.as_mut()
            {
                slots.push(flange_slot("FlangeHeight", 0, Some(0), value));
            }
            slots.push(flange_slot("FlangeAngle", 0, Some(1), angle));
            if *extent == FlangeExtentTypes::ToObject
                && let Some(value) = to_entity_offset.as_mut()
            {
                slots.push(flange_slot("ToObjectOffset", 0, None, value));
            }
            slots.extend(bend_radius_override.slots(&mut rank));
            slots.extend(bend_relief_override.slots(&mut rank));
            slots.extend(two_bend_corner_override.slots(&mut rank));
            slots.extend(three_bend_corner_override.slots(&mut rank));
            slots
        }
    }
}

/// The collection state the feature handles see: the records, the naming counters and the
/// rule `add` and `changeFlangeType` validate against.
#[derive(Debug, Default)]
struct FlangeShared {
    records: Vec<Rc<RefCell<FlangeRecord>>>,
    /// The component's active rule; `None` validates against the fail-safe rule.
    active_rule: RuleBinding,
}

/// §6.6 FlangeFeature: the created feature — a handle onto the one record the collection
/// keeps, so the handle `add` returned, `item`, `itemByName` and every clone see the same
/// state, `changeFlangeType` included. It keeps its identity and its timeline position
/// across `changeFlangeType`. The snapshot is the input as added; the values are the
/// feature's model parameters, and the overrides are live views of the feature.
#[derive(Clone, Debug)]
pub struct FlangeFeature {
    record: Rc<RefCell<FlangeRecord>>,
    shared: Rc<RefCell<FlangeShared>>,
}

impl FlangeFeature {
    /// The flange identity.
    #[must_use]
    pub fn id(&self) -> FlangeId {
        self.record.borrow().id
    }

    /// The feature name.
    #[must_use]
    pub fn name(&self) -> String {
        self.record.borrow().name.clone()
    }

    /// `timelineObject`: the feature's node in its timeline.
    #[must_use]
    pub fn timeline_object(&self) -> TimelineObject {
        self.record.borrow().timeline.clone()
    }

    /// `canBeEdited`: the feature is rolled back to and not suppressed.
    #[must_use]
    pub fn can_be_edited(&self) -> bool {
        self.record.borrow().timeline.can_be_edited()
    }

    /// `definitionType` (§6.6): Edge, Base or Contour.
    #[must_use]
    pub fn definition_type(&self) -> FlangeFeatureDefinitionTypes {
        self.record.borrow().kind
    }

    /// `definition` (§6.6): the input snapshot this feature was created from (or last
    /// changed to); cast it to the matching subclass.
    #[must_use]
    pub fn input(&self) -> FlangeFeatureInput {
        self.record.borrow().input.clone()
    }

    /// The parameter of `role` and `ordinal`, when the flange holds one.
    fn parameter(&self, role: &'static str, ordinal: usize) -> Option<SheetMetalParameter> {
        let record = self.record.borrow();
        record
            .numbers
            .parameter(&record.timeline.timeline(), role, ordinal)
    }

    /// `distance` (§6.7, §6.8): the contour flange's one-sided, symmetric or first distance,
    /// or the edge flange's height; null for a base flange and a to-object edge flange.
    #[must_use]
    pub fn distance(&self) -> Option<SheetMetalParameter> {
        match self.definition_type() {
            FlangeFeatureDefinitionTypes::Contour => self.parameter("AlongDistance", 0),
            FlangeFeatureDefinitionTypes::Edge => self.parameter("FlangeHeight", 0),
            _ => None,
        }
    }

    /// `distanceTwo` (§6.7): the second distance of a two-sided contour flange; null
    /// otherwise.
    #[must_use]
    pub fn distance_two(&self) -> Option<SheetMetalParameter> {
        self.parameter("AgainstDistance", 0)
    }

    /// `angle` (§6.8): the edge flange's angle; null for the other kinds.
    #[must_use]
    pub fn angle(&self) -> Option<SheetMetalParameter> {
        self.parameter("FlangeAngle", 0)
    }

    /// `toEntityOffset` (§6.8): the offset of a to-object edge flange given one; null
    /// otherwise. It is not listed among the design's parameters.
    #[must_use]
    pub fn to_entity_offset(&self) -> Option<SheetMetalParameter> {
        self.parameter("ToObjectOffset", 0)
    }

    /// `width` of edge definition `index` (§6.9): the symmetric width; null for the other
    /// width types.
    #[must_use]
    pub fn edge_width(&self, index: usize) -> Option<SheetMetalParameter> {
        self.parameter("EdgeWidth", index)
    }

    /// `distanceOne` / `distanceTwo` of edge definition `index` (§6.9): the two-sided
    /// widths; null for the other width types.
    #[must_use]
    pub fn edge_distances(
        &self,
        index: usize,
    ) -> (Option<SheetMetalParameter>, Option<SheetMetalParameter>) {
        (
            self.parameter("EdgeWidth_1", index),
            self.parameter("EdgeWidth_2", index),
        )
    }

    /// `offsetOne` / `offsetTwo` of edge definition `index` (§6.9): the two offsets; null
    /// for the other width types.
    #[must_use]
    pub fn edge_offsets(
        &self,
        index: usize,
    ) -> (Option<SheetMetalParameter>, Option<SheetMetalParameter>) {
        (
            self.parameter("EdgeOffset_1", index),
            self.parameter("EdgeOffset_2", index),
        )
    }

    /// An override edit (§5.1): needs the roll-back; the changed definition is validated as
    /// `add` validates an input before anything is written, then the parameters follow.
    fn edit_definition(
        &self,
        change: impl FnOnce(&mut FlangeFeatureInput),
    ) -> Result<(), SheetMetalError> {
        let object = self.record.borrow().timeline.clone();
        object.edit_gate(CANNOT_BE_EDITED_MSG)?;
        let mut candidate = self.record.borrow().definition.clone();
        change(&mut candidate);
        normalize(flange_slots(&mut candidate));
        let rule = effective_rule(self.shared.borrow().active_rule.rule());
        let timeline = object.timeline();
        let scope = timeline.scope(Some(rule.thickness().value()?));
        timeline.with_bodies(|bodies| validate_input(&candidate, &rule, bodies, &scope))?;
        let mut record = self.record.borrow_mut();
        record.definition = candidate;
        record.reconcile();
        Ok(())
    }

    /// `bendRadiusOverride` (§5.6): the feature's override, a live view whose changes edit
    /// the feature (they need the roll-back). A base flange refuses turning it on.
    #[must_use]
    pub fn bend_radius_override(&self) -> BendRadiusOverride {
        let (read, write) = (self.clone(), self.clone());
        let mut view = BendRadiusOverride::hosted(OverrideHost::new(
            self.timeline_object().timeline(),
            move || match &read.record.borrow().definition {
                FlangeFeatureInput::Contour(c) => c.bend_radius_override.clone(),
                FlangeFeatureInput::Edge(e) => e.bend_radius_override.clone(),
                FlangeFeatureInput::Base(_) => BendRadiusOverride::feature(),
            },
            move |change| {
                write.edit_definition(|definition| match definition {
                    FlangeFeatureInput::Contour(c) => change(&mut c.bend_radius_override),
                    FlangeFeatureInput::Edge(e) => change(&mut e.bend_radius_override),
                    FlangeFeatureInput::Base(_) => {}
                })
            },
        ));
        if self.definition_type() == FlangeFeatureDefinitionTypes::Base {
            view.set_refusal(Some(BASE_NO_OVERRIDES_MSG));
        }
        view
    }

    /// The refusal of an override an edge flange alone takes, for this flange's kind.
    fn edge_only_refusal(&self) -> Option<&'static str> {
        match self.definition_type() {
            FlangeFeatureDefinitionTypes::Edge => None,
            FlangeFeatureDefinitionTypes::Contour => Some(CONTOUR_RADIUS_ONLY_MSG),
            _ => Some(BASE_NO_OVERRIDES_MSG),
        }
    }

    /// `bendReliefOverride` (§5.6): a live view of an edge flange's override; the other
    /// kinds refuse turning it on.
    #[must_use]
    pub fn bend_relief_override(&self) -> BendReliefOverride {
        let (read, write) = (self.clone(), self.clone());
        let mut view = BendReliefOverride::hosted(OverrideHost::new(
            self.timeline_object().timeline(),
            move || match &read.record.borrow().definition {
                FlangeFeatureInput::Edge(e) => e.bend_relief_override.clone(),
                _ => BendReliefOverride::feature(),
            },
            move |change| {
                write.edit_definition(|definition| {
                    if let FlangeFeatureInput::Edge(e) = definition {
                        change(&mut e.bend_relief_override);
                    }
                })
            },
        ));
        view.set_refusal(self.edge_only_refusal());
        view
    }

    /// `twoBendCornerOverride` (§5.6): a live view of an edge flange's override; the other
    /// kinds refuse turning it on.
    #[must_use]
    pub fn two_bend_corner_override(&self) -> TwoBendCornerOverride {
        let (read, write) = (self.clone(), self.clone());
        let mut view = TwoBendCornerOverride::hosted(OverrideHost::new(
            self.timeline_object().timeline(),
            move || match &read.record.borrow().definition {
                FlangeFeatureInput::Edge(e) => e.two_bend_corner_override.clone(),
                _ => TwoBendCornerOverride::feature(),
            },
            move |change| {
                write.edit_definition(|definition| {
                    if let FlangeFeatureInput::Edge(e) = definition {
                        change(&mut e.two_bend_corner_override);
                    }
                })
            },
        ));
        view.set_refusal(self.edge_only_refusal());
        view
    }

    /// `threeBendCornerOverride` (§5.6): a live view of an edge flange's override; the
    /// other kinds refuse turning it on.
    #[must_use]
    pub fn three_bend_corner_override(&self) -> ThreeBendCornerOverride {
        let (read, write) = (self.clone(), self.clone());
        let mut view = ThreeBendCornerOverride::hosted(OverrideHost::new(
            self.timeline_object().timeline(),
            move || match &read.record.borrow().definition {
                FlangeFeatureInput::Edge(e) => e.three_bend_corner_override.clone(),
                _ => ThreeBendCornerOverride::feature(),
            },
            move |change| {
                write.edit_definition(|definition| {
                    if let FlangeFeatureInput::Edge(e) = definition {
                        change(&mut e.three_bend_corner_override);
                    }
                })
            },
        ));
        view.set_refusal(self.edge_only_refusal());
        view
    }

    /// §6.6 `changeFlangeType(input)`: replaces this flange's type and all its settings
    /// with the given input, then recomputes. Build the input with the
    /// `create*Input` factories. The feature keeps its identity and its timeline position
    /// (expected, not stated).
    ///
    /// An edit of an existing feature (§1.4, §1.10): the feature must be rolled back to
    /// (code 3 otherwise). The replacement is then validated exactly as `add` validates a
    /// new input **before** anything is written: an invalid replacement (an edge input
    /// with no edges, an angle of π, an invalid override, …) fails with code 3 and leaves
    /// the feature unchanged.
    ///
    /// Measured (§22.1): edge→base returns true, the type reads 2 and the name becomes
    /// `BaseFlange2`. The input is one of the three flange inputs by construction, so the
    /// wrong-input refusals have no path here.
    ///
    /// # Errors
    /// The roll-back gate or the first failing validation (code 3).
    pub fn change_flange_type(&self, input: FlangeFeatureInput) -> Result<bool, SheetMetalError> {
        api(|| {
            self.record
                .borrow()
                .timeline
                .edit_gate(CANNOT_BE_EDITED_MSG)?;
            let shared = self.shared.borrow_mut();
            let timeline = self.record.borrow().timeline.timeline();
            let mut input = input;
            normalize(flange_slots(&mut input));
            let rule = effective_rule(shared.active_rule.rule());
            let scope = timeline.scope(Some(rule.thickness().value()?));
            timeline.with_bodies(|bodies| validate_input(&input, &rule, bodies, &scope))?;
            let kind = input.definition_type();
            // The feature keeps its number and takes the new kind's base word (§22.1: the
            // second flange becomes `BaseFlange2`). Values of roles the new kind keeps stay
            // in their parameters; the rest are deleted or created.
            let mut record = self.record.borrow_mut();
            let name = kind_name(kind, record.number);
            record.kind = kind;
            record.definition = input;
            record.name = name;
            record.reconcile();
            Ok(true)
        })
    }
}

// ---------------------------------------------------------------------------
// §6.11 flange-angle test
// ---------------------------------------------------------------------------

/// §6.11 the flange-angle test: an angle whose magnitude is within ε of π folds the
/// flange flat back onto the sheet and is refused with `FLANGE_PROFILE_REJECTED`; every
/// other angle passes (a negative angle folds the other way, 0 extends the sheet flat).
/// ε is the kernel [`resabs`].
#[must_use]
pub fn flange_angle_check(angle: f64) -> Option<&'static str> {
    let eps = resabs();
    ((angle.abs() - std::f64::consts::PI).abs() < eps).then_some(failure::FLANGE_PROFILE_REJECTED)
}

// ---------------------------------------------------------------------------
// §6.10 compute-time validation of rule and override values
// ---------------------------------------------------------------------------

/// §6.10 the effective rule/override values the edge-flange compute validates, in cm.
///
/// The effective value is the rule value, or the override value when the override is
/// active; resolving the pair is the caller's job (§5).
#[derive(Clone, Debug)]
pub struct EffectiveRuleValues {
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
    /// The two-bend corner relief shape.
    pub two_bend_shape: TwoBendReliefShapes,
    /// The two-bend corner relief size, cm.
    pub two_bend_size: f64,
    /// The three-bend corner relief shape.
    pub three_bend_shape: ThreeBendReliefShapes,
    /// The three-bend corner relief radius, cm.
    pub three_bend_radius: f64,
}

impl EffectiveRuleValues {
    /// The rule's own values (§4.2), in cm — the effective values before any override.
    ///
    /// # Errors
    /// The rule's evaluation failure when a stored value does not evaluate.
    pub fn from_rule(rule: &SheetMetalRule) -> Result<Self, SheetMetalError> {
        Ok(Self {
            bend_radius: rule.bend_radius().value()?,
            relief_shape: rule.relief_shape(),
            relief_width: rule.relief_width().value()?,
            relief_depth: rule.relief_depth().value()?,
            relief_remnant: rule.relief_remnant().value()?,
            two_bend_shape: rule.two_bend_relief_shape(),
            two_bend_size: rule.two_bend_relief_size().value()?,
            three_bend_shape: rule.three_bend_relief_shape(),
            three_bend_radius: rule.three_bend_relief_radius().value()?,
        })
    }

    /// Applies an active bend-radius override (§5.2): its value replaces the rule's. A
    /// value that does not evaluate to a finite length fails as an invalid bend radius.
    pub(crate) fn apply_bend_radius(
        &mut self,
        override_: &BendRadiusOverride,
        scope: &Scope,
    ) -> Result<(), &'static str> {
        if override_.is_overridden() {
            let value = override_.stored_radius();
            self.bend_radius = value
                .and_then(|value| scope.evaluate(&value, value::LENGTH))
                .ok_or(failure::BEND_RADIUS_TOO_SMALL)?;
        }
        Ok(())
    }

    /// Applies an active bend-relief override (§5.3): the shape, and the width, depth and
    /// remnant the shape uses. A used value that does not evaluate fails as the matching
    /// invalid-relief failure.
    pub(crate) fn apply_bend_relief(
        &mut self,
        override_: &BendReliefOverride,
        scope: &Scope,
    ) -> Result<(), &'static str> {
        if !override_.is_overridden() {
            return Ok(());
        }
        self.relief_shape = override_.shape();
        let read = |value: Option<ValueInput>, failure: &'static str| {
            value
                .and_then(|value| scope.evaluate(&value, value::LENGTH))
                .ok_or(failure)
        };
        if let Some(width) = override_.stored_width() {
            self.relief_width = read(Some(width), failure::RELIEF_WIDTH_TOO_SMALL)?;
        }
        if let Some(depth) = override_.stored_depth() {
            self.relief_depth = read(Some(depth), failure::RELIEF_DEPTH_NEGATIVE)?;
        }
        if let Some(remnant) = override_.stored_remnant() {
            self.relief_remnant = read(Some(remnant), failure::RELIEF_REMNANT_NEGATIVE)?;
        }
        Ok(())
    }

    /// Applies an active two-bend corner override (§5.4): the shape and, when the shape
    /// uses it, the size.
    pub(crate) fn apply_two_bend(
        &mut self,
        override_: &TwoBendCornerOverride,
        scope: &Scope,
    ) -> Result<(), &'static str> {
        if !override_.is_overridden() {
            return Ok(());
        }
        self.two_bend_shape = override_.shape();
        if let Some(size) = override_.stored_size() {
            self.two_bend_size = scope
                .evaluate(&size, value::LENGTH)
                .ok_or(failure::CORNER_RELIEF_SIZE_TOO_SMALL)?;
        }
        Ok(())
    }

    /// Applies an active three-bend corner override (§5.5): the shape and, when the shape
    /// uses it, the radius.
    pub(crate) fn apply_three_bend(
        &mut self,
        override_: &ThreeBendCornerOverride,
        scope: &Scope,
    ) -> Result<(), &'static str> {
        if !override_.is_overridden() {
            return Ok(());
        }
        self.three_bend_shape = override_.shape();
        if let Some(radius) = override_.stored_radius() {
            self.three_bend_radius = scope
                .evaluate(&radius, value::LENGTH)
                .ok_or(failure::THREE_BEND_RELIEF_RADIUS_TOO_SMALL)?;
        }
        Ok(())
    }
}

/// The rule a collection validates against at `add` (§4.4): the active rule when one is
/// set, otherwise the fail-safe rule.
pub(crate) fn effective_rule(active: Option<&SheetMetalRule>) -> SheetMetalRule {
    active.cloned().unwrap_or_else(SheetMetalRule::fail_safe)
}

/// The effective rule/override values of an edge-flange input (§6.10): the rule values
/// with every active override applied.
fn edge_effective_values(
    rule: &SheetMetalRule,
    input: &EdgeFlangeInput,
    scope: &Scope,
) -> Result<EffectiveRuleValues, SheetMetalError> {
    let mut values = EffectiveRuleValues::from_rule(rule)?;
    values
        .apply_bend_radius(input.bend_radius_override(), scope)
        .and_then(|()| values.apply_bend_relief(input.bend_relief_override(), scope))
        .and_then(|()| values.apply_two_bend(input.two_bend_corner_override(), scope))
        .and_then(|()| values.apply_three_bend(input.three_bend_corner_override(), scope))
        .map_err(SheetMetalError::BadApi)?;
    Ok(values)
}

impl Default for EffectiveRuleValues {
    fn default() -> Self {
        Self {
            bend_radius: 0.0,
            relief_shape: BendReliefShapes::Tear,
            relief_width: 0.0,
            relief_depth: 0.0,
            relief_remnant: 0.0,
            two_bend_shape: TwoBendReliefShapes::Tear,
            two_bend_size: 0.0,
            three_bend_shape: ThreeBendReliefShapes::NoReplacement,
            three_bend_radius: 0.0,
        }
    }
}

/// §6.10 the edge-flange rule/override validation: the fixed-order checks over
/// the effective values (all lengths internal cm; the first failing check ends
/// validation). Returns the first failing failure identifier, or `None` when all pass.
#[must_use]
pub fn validate_rule_overrides(values: &EffectiveRuleValues) -> Option<&'static str> {
    // 1. Bend radius must be ≥ 0.001 cm (0.01 mm); zero is rejected.
    if values.bend_radius < 0.001 {
        return Some(failure::BEND_RADIUS_TOO_SMALL);
    }
    // 2. Shape not Tear: relief width ≥ 1e-5 cm and depth ≥ 0. With Tear, neither is
    //    checked.
    if values.relief_shape != BendReliefShapes::Tear {
        if values.relief_width < 1e-5 {
            return Some(failure::RELIEF_WIDTH_TOO_SMALL);
        }
        if values.relief_depth < 0.0 {
            return Some(failure::RELIEF_DEPTH_NEGATIVE);
        }
    }
    // 3. Relief remnant must be ≥ 0.
    if values.relief_remnant < 0.0 {
        return Some(failure::RELIEF_REMNANT_NEGATIVE);
    }
    // 4. Round relief: depth ≥ 0.5 × width.
    if values.relief_shape == BendReliefShapes::Round
        && values.relief_depth < 0.5 * values.relief_width
    {
        return Some(failure::ROUND_RELIEF_TOO_SHALLOW);
    }
    // 5. Two-bend corner relief: Round or Square size ≥ 1e-5 cm. Placement is not checked
    //    here.
    if matches!(
        values.two_bend_shape,
        TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
    ) && values.two_bend_size < 1e-5
    {
        return Some(failure::CORNER_RELIEF_SIZE_TOO_SMALL);
    }
    // 6. Three-bend corner relief: RoundWithRadius radius ≥ 1e-5 cm.
    if values.three_bend_shape == ThreeBendReliefShapes::RoundWithRadius
        && values.three_bend_radius < 1e-5
    {
        return Some(failure::THREE_BEND_RELIEF_RADIUS_TOO_SMALL);
    }
    None
}

// ---------------------------------------------------------------------------
// §6.1 FlangeFeatures (collection)
// ---------------------------------------------------------------------------

/// The base word of each flange kind's default name.
fn kind_base_name(kind: FlangeFeatureDefinitionTypes) -> &'static str {
    match kind {
        FlangeFeatureDefinitionTypes::Base => "BaseFlange",
        FlangeFeatureDefinitionTypes::Contour => "ContourFlange",
        FlangeFeatureDefinitionTypes::Edge => "EdgeFlange",
        FlangeFeatureDefinitionTypes::Undefined => "Flange",
    }
}

/// The default name of a `kind` flange with `number`: the kind's base word followed by
/// the number, which flanges, lofted flanges and hems of one design share (§22.1: a base
/// flange then an edge flange are `BaseFlange1` and `EdgeFlange2`).
pub(crate) fn kind_name(kind: FlangeFeatureDefinitionTypes, number: u32) -> String {
    format!("{}{number}", kind_base_name(kind))
}

/// The add-time angle test for an edge flange input (§6.11, §22.1 measured: angle π fails
/// add with code 3 `FLANGE_PROFILE_REJECTED`). The angle is evaluated first — a real in
/// radians, and a bare number in a string in radians too — so `"180 deg"` meets the same test as
/// π; an angle that does not evaluate fails with code 3.
fn edge_angle_check(input: &EdgeFlangeInput, scope: &Scope) -> Result<(), SheetMetalError> {
    let angle = scope
        .evaluate(input.angle_value(), value::ANGLE)
        .ok_or(SheetMetalError::BadApi(ANGLE_NOT_ANGLE_MSG))?;
    flange_angle_check(angle).map_or(Ok(()), |id| Err(SheetMetalError::BadApi(id)))
}

/// A positive finite width: `message` when the evaluated value is not above zero, the
/// not-a-length message when it does not evaluate (a NaN or infinite real included).
fn positive_width(
    scope: &Scope,
    value: &ValueInput,
    message: &'static str,
) -> Result<(), SheetMetalError> {
    let width = length_of(scope, value, EDGE_VALUE_NOT_LENGTH_MSG)?;
    if width <= 0.0 {
        return Err(SheetMetalError::BadApi(message));
    }
    Ok(())
}

/// The edge-input add-time validation (§6.1, §6.9), against the design's `bodies`: at least
/// one edge, then the extent gates (with the distance or offset evaluated as a length), then
/// each edge definition in list order (the edge, then its widths, each value evaluated as a
/// finite length). A duplicate edge fails at add in either orientation.
fn validate_edge_input(
    input: &EdgeFlangeInput,
    bodies: &BodySet,
    scope: &Scope,
) -> Result<(), SheetMetalError> {
    // The factory accepts an empty edge array; add needs at least one.
    if input.edge_definitions().is_empty() {
        return Err(SheetMetalError::BadApi(NO_EDGES_MSG));
    }
    // The extent gates (the messages keep their leading space).
    match input.extent_type() {
        FlangeExtentTypes::Distance => {
            let Some(distance) = input.distance() else {
                return Err(SheetMetalError::BadApi(DISTANCE_UNSET_MSG));
            };
            length_of(scope, distance, DISTANCE_NOT_LENGTH_MSG)?;
        }
        FlangeExtentTypes::ToObject => {
            if input.to_entity().is_none() {
                return Err(SheetMetalError::BadApi(TO_OBJECT_UNSET_MSG));
            }
            if input.edge_definitions().len() > 1 {
                return Err(SheetMetalError::BadApi(TO_OBJECT_SINGLE_EDGE_MSG));
            }
            if let Some(offset) = input.to_entity_offset() {
                length_of(scope, offset, DISTANCE_NOT_LENGTH_MSG)?;
            }
        }
    }
    // Each definition in list order: the edge resolves on a body of the design, is
    // straight, is not listed twice, lies on the first edge's body and runs along the
    // outline of a flat face of the sheet; then its widths are set, positive and fit on
    // the edge (half the edge to each side of its midpoint).
    let mut seen: Vec<EdgeRef> = Vec::with_capacity(input.edge_definitions().len());
    let first_body = input.edge_definitions()[0].edge().body();
    for def in input.edge_definitions() {
        let edge = def.edge();
        let body = bodies
            .body_of_edge(edge)
            .ok_or(SheetMetalError::BadApi(EDGE_UNRESOLVED_MSG))?;
        if !matches!(body.edge_curve(edge), Some(cw_geom::Curve3D::Line(_))) {
            return Err(SheetMetalError::BadApi(EDGE_NOT_STRAIGHT_MSG));
        }
        if seen.contains(&edge) {
            return Err(SheetMetalError::BadApi(DUPLICATE_EDGE_MSG));
        }
        seen.push(edge);
        if edge.body() != first_body {
            return Err(SheetMetalError::BadApi(EDGES_ON_SEVERAL_BODIES_MSG));
        }
        if geometry::panel_edge(body, edge).is_err() {
            return Err(SheetMetalError::BadApi(EDGE_NOT_SHEET_OUTLINE_MSG));
        }
        let half = body
            .edge_ends(edge)
            .map_or(0.0, |(a, b)| (b - a).length() / 2.0);
        let fits = |value: &ValueInput| {
            length_of(scope, value, EDGE_VALUE_NOT_LENGTH_MSG).map(|w| w <= half + 1e-7)
        };
        match def.width_type() {
            FlangeWidthTypes::FullEdge => {}
            FlangeWidthTypes::Symmetric => {
                let Some(width) = def.width_value() else {
                    return Err(SheetMetalError::BadApi(SYMMETRIC_WIDTH_UNSET_MSG));
                };
                positive_width(scope, width, SYMMETRIC_WIDTH_MSG)?;
                if !fits(width)? {
                    return Err(SheetMetalError::BadApi(WIDTH_TOO_WIDE_MSG));
                }
            }
            FlangeWidthTypes::TwoSided => {
                let (Some(one), Some(two)) = (def.first_value(), def.second_value()) else {
                    return Err(SheetMetalError::BadApi(TWO_SIDED_UNSET_MSG));
                };
                for value in [one, two] {
                    positive_width(scope, value, TWO_SIDED_WIDTH_MSG)?;
                }
                if !fits(one)? || !fits(two)? {
                    return Err(SheetMetalError::BadApi(WIDTH_TOO_WIDE_MSG));
                }
            }
            FlangeWidthTypes::TwoOffsets => {
                let (Some(one), Some(two)) = (def.first_value(), def.second_value()) else {
                    return Err(SheetMetalError::BadApi(TWO_OFFSETS_UNSET_MSG));
                };
                for value in [one, two] {
                    length_of(scope, value, EDGE_VALUE_NOT_LENGTH_MSG)?;
                }
            }
        }
    }
    Ok(())
}

/// The contour-input add-time validation: at least one profile (a list emptied after the
/// factory fails here), the distances evaluated as lengths, and an active bend-radius
/// override with a positive radius.
fn validate_contour_input(
    contour: &ContourFlangeInput,
    scope: &Scope,
) -> Result<(), SheetMetalError> {
    if contour.profiles().is_empty() {
        return Err(SheetMetalError::BadApi(PROFILES_EMPTY_MSG));
    }
    length_of(scope, contour.distance(), DISTANCE_NOT_LENGTH_MSG)?;
    if let Some(distance_two) = contour.distance_two() {
        length_of(scope, distance_two, DISTANCE_NOT_LENGTH_MSG)?;
    }
    // A contour input always has its first distance: the factory sets it.
    let override_ = contour.bend_radius_override();
    if override_.is_overridden() {
        let Some(radius) = override_.stored_radius() else {
            return Err(SheetMetalError::BadApi(RADIUS_OVERRIDE_UNSET_MSG));
        };
        let radius = length_of(scope, &radius, DISTANCE_NOT_LENGTH_MSG)?;
        if radius <= 0.0 {
            return Err(SheetMetalError::BadApi(RADIUS_OVERRIDE_NOT_POSITIVE_MSG));
        }
    }
    Ok(())
}

/// The full add-time validation of a flange input (§6.1, §6.9–§6.11), shared by `add`
/// and `changeFlangeType`: the per-kind input checks, then for an edge flange the angle
/// test and the §6.10 rule/override validation over the effective values (`rule` with the
/// active overrides applied), whose first failure fails with its failure identifier
/// (code 3).
fn validate_input(
    input: &FlangeFeatureInput,
    rule: &SheetMetalRule,
    bodies: &BodySet,
    scope: &Scope,
) -> Result<(), SheetMetalError> {
    match input {
        FlangeFeatureInput::Base(base) => {
            if base.profiles().is_empty() {
                return Err(SheetMetalError::BadApi(NO_PROFILES_MSG));
            }
        }
        FlangeFeatureInput::Contour(contour) => validate_contour_input(contour, scope)?,
        FlangeFeatureInput::Edge(edge) => {
            validate_edge_input(edge, bodies, scope)?;
            edge_angle_check(edge, scope)?;
            let values = edge_effective_values(rule, edge, scope)?;
            if let Some(failure) = validate_rule_overrides(&values) {
                return Err(SheetMetalError::BadApi(failure));
            }
        }
    }
    Ok(())
}

/// The geometric step of a flange feature: the feature's current definition (the input
/// it was added with until the record exists) applied with the collection's active rule.
struct FlangeStep {
    record: OnceCell<Weak<RefCell<FlangeRecord>>>,
    initial: FlangeFeatureInput,
    shared: Weak<RefCell<FlangeShared>>,
}

impl ComputeStep for FlangeStep {
    fn compute(
        &self,
        bodies: &mut BodySet,
        parameters: &ParameterStore,
    ) -> Result<(), SheetMetalError> {
        let input = match self.record.get().and_then(Weak::upgrade) {
            Some(record) => record.borrow().definition.clone(),
            None => self.initial.clone(),
        };
        let rule = self
            .shared
            .upgrade()
            .map_or_else(SheetMetalRule::fail_safe, |shared| {
                effective_rule(shared.borrow().active_rule.rule())
            });
        let thickness = rule.thickness().value()?;
        let scope = parameters.scope(Some(thickness));
        validate_input(&input, &rule, bodies, &scope)?;
        match &input {
            FlangeFeatureInput::Base(base) => {
                for profile in &base.geometry {
                    let key = bodies.new_key();
                    let body = geometry::base_flange_body(
                        key,
                        profile,
                        &base.inner,
                        base.orientation,
                        thickness,
                    )?;
                    bodies.insert(body)?;
                }
                Ok(())
            }
            FlangeFeatureInput::Edge(edge) => edge_flange_step(bodies, edge, &rule, &scope),
            FlangeFeatureInput::Contour(contour) => {
                contour_flange_step(bodies, contour, &rule, thickness, &scope)
            }
        }
    }
}

/// The contour flange step (§6.4): one new body per profile, swept over the evaluated
/// extent with the effective bend radius (rule or override) and the rule's K factor.
fn contour_flange_step(
    bodies: &mut BodySet,
    contour: &ContourFlangeInput,
    rule: &SheetMetalRule,
    thickness: f64,
    scope: &Scope,
) -> Result<(), SheetMetalError> {
    let distance = length_of(scope, contour.distance(), DISTANCE_NOT_LENGTH_MSG)?;
    let (from, to) = match contour.direction() {
        FlangeDirections::OneSide => (0.0, distance),
        FlangeDirections::Symmetric => (-distance.abs(), distance.abs()),
        FlangeDirections::TwoSides => {
            let two = contour
                .distance_two()
                .ok_or(SheetMetalError::BadApi(DISTANCE_NOT_LENGTH_MSG))?;
            (-length_of(scope, two, DISTANCE_NOT_LENGTH_MSG)?, distance)
        }
    };
    let mut effective = EffectiveRuleValues::from_rule(rule)?;
    effective
        .apply_bend_radius(contour.bend_radius_override(), scope)
        .map_err(SheetMetalError::BadApi)?;
    for profile in &contour.geometry {
        let key = bodies.new_key();
        let body = geometry::contour_flange_body(
            key,
            profile,
            contour.orientation(),
            from,
            to,
            thickness,
            geometry::BendValues {
                radius: effective.bend_radius,
                k_factor: rule.k_factor(),
            },
        )?;
        bodies.insert(body)?;
    }
    Ok(())
}

/// The edges do not lie on a sheet-metal body of the design (code 3 at compute).
const EDGE_BODY_MISSING_MSG: &str = "the flange edges do not lie on a sheet-metal body";
/// A to-object target that does not resolve to a plane or a point.
const TARGET_UNRESOLVED_MSG: &str = "the to-object target does not resolve to a plane or a point";
/// A flange that runs parallel to its to-object target never reaches it.
const TARGET_PARALLEL_MSG: &str = "the flange runs parallel to its to-object target";
/// A to-object flange whose target lies behind its bend.
const TARGET_BEHIND_MSG: &str = "the to-object target lies too close to the edge for the flange";

/// The width span of an edge definition, from its evaluated values.
fn width_span(
    def: &FlangeEdgeDefinition,
    scope: &Scope,
) -> Result<geometry::WidthSpan, SheetMetalError> {
    let value = |v: Option<&ValueInput>| -> Result<f64, SheetMetalError> {
        v.map_or(
            Err(SheetMetalError::BadApi(EDGE_VALUE_NOT_LENGTH_MSG)),
            |v| length_of(scope, v, EDGE_VALUE_NOT_LENGTH_MSG),
        )
    };
    Ok(match def.width {
        FlangeWidthTypes::FullEdge => geometry::WidthSpan::Full,
        FlangeWidthTypes::Symmetric => {
            geometry::WidthSpan::Symmetric(value(def.width_value.as_ref())?)
        }
        FlangeWidthTypes::TwoSided => {
            geometry::WidthSpan::TwoSided(value(def.first.as_ref())?, value(def.second.as_ref())?)
        }
        FlangeWidthTypes::TwoOffsets => {
            geometry::WidthSpan::TwoOffsets(value(def.first.as_ref())?, value(def.second.as_ref())?)
        }
    })
}

/// The plane a to-object flange ends on: (point, unit normal). A vertex or point target
/// gives the plane through it parallel to the face the flange grows from (`base_normal`).
fn target_plane(
    bodies: &BodySet,
    entity: FlangeToEntity,
    base_normal: [f64; 3],
) -> Result<([f64; 3], [f64; 3]), SheetMetalError> {
    let unresolved = SheetMetalError::Compute(TARGET_UNRESOLVED_MSG);
    let point = |p: Point3| [p.x, p.y, p.z];
    match entity {
        FlangeToEntity::ConstructionPlane { origin, normal } => {
            let n = normal.normalized();
            Ok((point(origin), [n.x, n.y, n.z]))
        }
        FlangeToEntity::Face(face) => {
            let body = bodies.body_of_face(face).ok_or(unresolved.clone())?;
            match body.face_surface(face) {
                Some(cw_geom::Surface::Plane(plane)) => {
                    let n = plane.normal().normalized();
                    Ok((point(plane.origin()), [n.x, n.y, n.z]))
                }
                _ => Err(unresolved),
            }
        }
        FlangeToEntity::Vertex(vertex) => {
            let body = bodies.body_of_vertex(vertex).ok_or(unresolved.clone())?;
            let p = body.vertex_point(vertex).ok_or(unresolved)?;
            Ok((point(p), base_normal))
        }
        FlangeToEntity::ConstructionPoint(p) => Ok((point(p), base_normal)),
        FlangeToEntity::Edge(_) | FlangeToEntity::Body(_) | FlangeToEntity::Profile(_) => {
            Err(unresolved)
        }
    }
}

/// The edge flange step (§6.5): the flange values evaluated, the effective bend radius
/// (rule or override) and the rule's K factor, applied to the edges' body.
fn edge_flange_step(
    bodies: &mut BodySet,
    input: &EdgeFlangeInput,
    rule: &SheetMetalRule,
    scope: &Scope,
) -> Result<(), SheetMetalError> {
    let values = edge_effective_values(rule, input, scope)?;
    let angle = scope
        .evaluate(input.angle_value(), value::ANGLE)
        .ok_or(SheetMetalError::BadApi(ANGLE_NOT_ANGLE_MSG))?;
    let first = input
        .edge_definitions()
        .first()
        .ok_or(SheetMetalError::BadApi(NO_EDGES_MSG))?
        .edge();
    let mut body = bodies
        .take_copy(first.body())
        .ok_or(SheetMetalError::Compute(EDGE_BODY_MISSING_MSG))?;
    let spans = input
        .edge_definitions()
        .iter()
        .map(|def| Ok((def.edge(), width_span(def, scope)?)))
        .collect::<Result<Vec<_>, SheetMetalError>>()?;
    let mut flange = geometry::EdgeFlangeGeometry {
        relief: geometry::Relief {
            shape: values.relief_shape,
            width: values.relief_width,
            depth: values.relief_depth,
            remnant: values.relief_remnant,
        },
        angle,
        distance: 0.0,
        position: input.bend_position_type(),
        datum: input.height_datum_type(),
        flipped: input.is_flipped(),
        bend: geometry::BendValues {
            radius: values.bend_radius,
            k_factor: rule.k_factor(),
        },
    };
    match input.extent_type() {
        FlangeExtentTypes::Distance => {
            let distance = input
                .distance()
                .ok_or(SheetMetalError::BadApi(DISTANCE_NOT_LENGTH_MSG))?;
            flange.distance = length_of(scope, distance, DISTANCE_NOT_LENGTH_MSG)?;
        }
        FlangeExtentTypes::ToObject => {
            let entity = input
                .to_entity()
                .ok_or(SheetMetalError::Compute(TARGET_UNRESOLVED_MSG))?;
            let offset = match input.to_entity_offset() {
                Some(offset) => length_of(scope, offset, DISTANCE_NOT_LENGTH_MSG)?,
                None => 0.0,
            };
            // The tip moves linearly with the distance: try two distances and solve for
            // the one that puts the tip on the target plane.
            let t = body.thickness();
            let minimum = flange.distance_for_straight(EPS_LENGTH, t);
            let trial = |distance: f64| -> Result<[f64; 3], SheetMetalError> {
                let mut copy = body.clone();
                let mut g = flange;
                g.distance = distance;
                Ok(geometry::edge_flange(&mut copy, &spans, &g)?[0])
            };
            let (d1, d2) = (minimum + 1.0, minimum + 2.0);
            let (tip1, tip2) = (trial(d1)?, trial(d2)?);
            let base_normal = body
                .edge_face_normal(first)
                .ok_or(SheetMetalError::Compute(EDGE_BODY_MISSING_MSG))?;
            let (origin, normal) = target_plane(bodies, entity, base_normal)?;
            let side = |tip: [f64; 3]| {
                (tip[0] - origin[0]) * normal[0]
                    + (tip[1] - origin[1]) * normal[1]
                    + (tip[2] - origin[2]) * normal[2]
            };
            let (f1, f2) = (side(tip1), side(tip2));
            if (f2 - f1).abs() < 1e-12 {
                return Err(SheetMetalError::Compute(TARGET_PARALLEL_MSG));
            }
            let reach = d1 + (d2 - d1) * (-f1) / (f2 - f1);
            flange.distance = reach + offset;
            if flange.distance < minimum {
                return Err(SheetMetalError::Compute(TARGET_BEHIND_MSG));
            }
        }
    }
    geometry::edge_flange(&mut body, &spans, &flange)?;
    bodies.replace(body)
}

/// The smallest straight length a to-object trial uses (cm).
const EPS_LENGTH: f64 = 1e-4;

/// §6.1 FlangeFeatures: the flange collection with the three factories and `add`.
///
/// The collection lists features in creation order (§22.1 measured); `itemByName` is an
/// exact match (measured: a lower-case lookup returns null). `add` and `changeFlangeType`
/// validate against the active rule set with [`FlangeFeatures::set_active_rule`], or the
/// fail-safe rule when none is set (§4.4). The features go into the collection's
/// timeline.
#[derive(Debug, Default)]
pub struct FlangeFeatures {
    shared: Rc<RefCell<FlangeShared>>,
    timeline: Timeline,
}

impl FlangeFeatures {
    /// An empty collection with a timeline of its own.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// An empty collection whose features go into `timeline`.
    #[must_use]
    pub fn with_timeline(timeline: &Timeline) -> Self {
        Self {
            timeline: timeline.clone(),
            ..Self::default()
        }
    }

    /// The timeline the collection's features sit in.
    #[must_use]
    pub fn timeline(&self) -> Timeline {
        self.timeline.clone()
    }

    /// Sets the rule `add` and `changeFlangeType` validate against (the component's
    /// active rule); `None` falls back to the fail-safe rule (§4.4).
    ///
    /// While set, the rule is used by the component: its `isUsed` reads true and its
    /// `deleteMe` is refused (§4.2).
    pub fn set_active_rule(&mut self, rule: Option<SheetMetalRule>) {
        self.shared.borrow_mut().active_rule.set(rule);
    }

    /// `count` (§6.1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.shared.borrow().records.len()
    }

    fn handle(&self, record: Rc<RefCell<FlangeRecord>>) -> FlangeFeature {
        FlangeFeature {
            record,
            shared: Rc::clone(&self.shared),
        }
    }

    /// `item` (§6.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<FlangeFeature> {
        let record = Rc::clone(self.shared.borrow().records.get(index)?);
        Some(self.handle(record))
    }

    /// `itemByName` (§6.1): exact-name match, null when absent (§22.1 measured).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<FlangeFeature> {
        let record = self
            .shared
            .borrow()
            .records
            .iter()
            .find(|record| record.borrow().name == name)
            .cloned()?;
        Some(self.handle(record))
    }

    /// `createBaseFlangeInput(profiles)` (§6.1): closed profiles in parallel planes,
    /// resolved in `component`.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] for an empty list, an unresolvable or an open profile.
    pub fn create_base_flange_input(
        &self,
        component: &Component,
        profiles: Vec<ProfileId>,
    ) -> Result<BaseFlangeInput, SheetMetalError> {
        api(|| BaseFlangeInput::new(component, profiles))
    }

    /// `createContourFlangeInput(profiles, distance)` (§6.1): open profiles in parallel
    /// planes, resolved in `component`; `distance` becomes the flange length for a
    /// one-sided extent.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] for an empty list, an unresolvable or a closed profile.
    pub fn create_contour_flange_input(
        &self,
        component: &Component,
        profiles: Vec<ProfileId>,
        distance: ValueInput,
    ) -> Result<ContourFlangeInput, SheetMetalError> {
        api(|| ContourFlangeInput::new(component, profiles, distance))
    }

    /// `createEdgeFlangeInput(edges, distance)` (§6.1): straight outside edges of one
    /// sheet-metal body; an empty array is accepted, each given edge becomes a
    /// full-length definition, and `distance` may be null when a to-object extent will be
    /// set afterwards.
    #[must_use]
    pub fn create_edge_flange_input(
        &self,
        edges: Vec<EdgeRef>,
        distance: Option<ValueInput>,
    ) -> EdgeFlangeInput {
        let mut input = EdgeFlangeInput::new(edges, distance);
        input.timeline = Some(self.timeline.clone());
        input
    }

    /// `add(input)` (§6.1): validates the input and records the feature; null on failure
    /// is this crate's `Err`, with the logged message. The angle test of §6.11 and the
    /// §6.10 rule/override validation run at add for edge flanges (§22.1 measured the π
    /// failure at add). The created feature keeps feature-side copies of the edge
    /// definitions and overrides (`isTemporary` false, §1.6) and goes into the timeline at
    /// the marker.
    pub fn add(&mut self, input: FlangeFeatureInput) -> Result<FlangeFeature, SheetMetalError> {
        api(|| {
            let rule = effective_rule(self.shared.borrow().active_rule.rule());
            // The flange computes with the values its parameters will hold.
            let mut input = input;
            normalize(flange_slots(&mut input));
            let scope = self.timeline.scope(Some(rule.thickness().value()?));
            self.timeline
                .with_bodies(|bodies| validate_input(&input, &rule, bodies, &scope))?;
            let definition = input.clone();
            let input = input.materialized();
            let step = Rc::new(FlangeStep {
                record: OnceCell::new(),
                initial: definition.clone(),
                shared: Rc::downgrade(&self.shared),
            });
            let timeline = self.timeline.add_step(step.clone())?;
            let mut shared = self.shared.borrow_mut();
            let kind = input.definition_type();
            let number = self.timeline.take_name_number(NameClass::Flange);
            let record = Rc::new(RefCell::new(FlangeRecord {
                id: FlangeId::new(shared.records.len() as u32),
                number,
                name: kind_name(kind, number),
                kind,
                input,
                definition,
                timeline,
                numbers: Numbers::default(),
            }));
            let _ = step.record.set(Rc::downgrade(&record));
            shared.records.push(Rc::clone(&record));
            // The rule enters the design before the flange's values become parameters.
            shared.active_rule.enter_design(&self.timeline)?;
            drop(shared);
            record.borrow_mut().reconcile();
            Ok(self.handle(record))
        })
    }

    /// §6.6 `changeFlangeType(input)` on the feature `id` of this collection: the
    /// feature's [`FlangeFeature::change_flange_type`].
    ///
    /// # Errors
    /// [`SheetMetalError::Deleted`] for an id that names no feature of the collection;
    /// otherwise the feature member's errors.
    pub fn change_flange_type(
        &mut self,
        id: FlangeId,
        input: FlangeFeatureInput,
    ) -> Result<bool, SheetMetalError> {
        let record = self
            .shared
            .borrow()
            .records
            .iter()
            .find(|record| record.borrow().id == id)
            .cloned();
        match record {
            Some(record) => self.handle(record).change_flange_type(input),
            None => api(|| Err(SheetMetalError::Deleted)),
        }
    }
}

// ---------------------------------------------------------------------------
// Tests: settled behaviors (§6.1 defaults, §6.4 gating, §6.9, §6.10 order, §6.11)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_features::{Component, FeatureErrorCode};
    use cw_math::{Point3, Vector3};

    /// A component with `count` profiles, closed circles or open polylines (ProfileId has
    /// no public constructor outside `cw-features`).
    fn component_with(count: usize, closed: bool) -> (Component, Vec<ProfileId>) {
        let mut component = Component::new();
        let ids = (0..count)
            .map(|_| {
                component.add_profile(ProfileGeometry {
                    normal: Vector3::new(0.0, 0.0, 1.0),
                    origin: Point3::ORIGIN,
                    shape: if closed {
                        ProfileShape::Polygon {
                            points: vec![
                                Point3::ORIGIN,
                                Point3::new(4.0, 0.0, 0.0),
                                Point3::new(4.0, 4.0, 0.0),
                                Point3::new(0.0, 4.0, 0.0),
                            ],
                            closed: true,
                        }
                    } else {
                        ProfileShape::Polygon {
                            points: vec![Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)],
                            closed: false,
                        }
                    },
                })
            })
            .collect();
        (component, ids)
    }

    fn base_input() -> BaseFlangeInput {
        let (component, profiles) = component_with(1, true);
        BaseFlangeInput::new(&component, profiles).unwrap()
    }

    fn contour_input() -> ContourFlangeInput {
        let (component, profiles) = component_with(1, false);
        ContourFlangeInput::new(&component, profiles, ValueInput::Real(1.0)).unwrap()
    }

    /// An edge flange input on an edge no body has: enough for the input members and the
    /// checks `add` runs before compute.
    fn edge_input() -> EdgeFlangeInput {
        EdgeFlangeInput::new(
            vec![crate::testing::loose_edge(0)],
            Some(ValueInput::Real(2.0)),
        )
    }

    /// The measured plate and a flange collection on its timeline.
    fn on_plate() -> (Timeline, FlangeFeatures) {
        let timeline = crate::testing::plate();
        let features = FlangeFeatures::with_timeline(&timeline);
        (timeline, features)
    }

    #[test]
    fn signed_offsets_and_reliefs_preserve_the_bend_span() {
        use BendReliefShapes::{Round, Straight, Tear};
        for (offset, shape, width, depth, folded, flat) in [
            (-2., None, 0., 0., 17.5956857782, 17.5662333471),
            (-2., Some(Straight), 0.3, 0.2, 17.5813107782, 17.5518583471),
            (-2., Some(Round), 0.3, 0.2, 17.5861393195, 17.5566868884),
            (-2., Some(Tear), 0., 0., 17.6113102782, 17.5818583471),
            (-2., Some(Straight), 0.4, 1., 17.4113107782, 17.3818583471),
            (-2., Some(Round), 0.4, 1., 17.4198948516, 17.3904424205),
            (-2., Some(Straight), 0.3, 0., 17.6113107782, 17.5818583471),
            (-0.3, Some(Straight), 0.3, 0.2, 18.4691564428, 18.4296901851),
            (-0.3, Some(Round), 0.3, 0.2, 18.4727778488, 18.433311591),
            (-0.6, Some(Straight), 0.3, 0.2, 18.2974777961, 18.2597786842),
            (0., Some(Straight), 0.3, 0.2, 18.6408350895, 18.5996016859),
            (1., Some(Straight), 0.3, 0.2, 19.0008350895, 18.9596016859),
            (-2., Some(Straight), 1.5, 0.2, 17.4363107782, 17.4068583471),
        ] {
            let (timeline, mut features) = on_plate();
            let mut input = EdgeFlangeInput::new(vec![], Some(ValueInput::Real(2.)));
            let _ = input.add_two_offsets_edge(
                crate::testing::far_bottom_edge(&timeline),
                ValueInput::Real(offset),
                ValueInput::Real(-3.),
            );
            if let Some(kind) = shape {
                let dim = |x| (kind != Tear).then_some(ValueInput::Real(x));
                input
                    .bend_relief_override_mut()
                    .set_override(kind, dim(width), dim(depth), dim(0.5))
                    .unwrap();
            }
            features.add(FlangeFeatureInput::Edge(input)).unwrap();
            let body = crate::testing::body(&timeline);
            assert!(
                (body.volume() - folded).abs() < 1e-8,
                "{offset} {shape:?}: {}",
                body.volume()
            );
            // The flat solid can omit the two micron-scale tear slots.
            let tolerance = if shape == Some(Tear) { 6e-7 } else { 1e-8 };
            assert!((body.flat_area() * body.thickness() - flat).abs() < tolerance);
            assert!(
                body.find_edge(
                    cw_math::Point3::new(3., 6., 0.),
                    cw_math::Point3::new(10. + offset.min(0.), 6., 0.)
                )
                .is_some()
            );
        }
    }

    /// A 2 cm edge flange input on the plate's near bottom edge (y = 0).
    fn near_edge_input(timeline: &Timeline) -> EdgeFlangeInput {
        EdgeFlangeInput::new(
            vec![crate::testing::edge(
                timeline,
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
            )],
            Some(ValueInput::Real(2.0)),
        )
    }

    /// A 2 cm edge flange input on the plate's far bottom edge.
    fn plate_edge_input(timeline: &Timeline) -> EdgeFlangeInput {
        EdgeFlangeInput::new(
            vec![crate::testing::far_bottom_edge(timeline)],
            Some(ValueInput::Real(2.0)),
        )
    }

    #[test]
    fn edge_input_defaults() {
        // §6.1 defaults.
        let input = EdgeFlangeInput::new(vec![], None);
        assert_eq!(input.extent_type(), FlangeExtentTypes::Distance);
        assert_eq!(input.angle(), None);
        assert_eq!(
            input.angle_value(),
            &ValueInput::Expression(DEFAULT_EDGE_FLANGE_ANGLE.to_owned())
        );
        assert_eq!(
            input.height_datum_type(),
            FlangeHeightDatumTypes::OuterFaces
        );
        assert_eq!(input.bend_position_type(), BendPositionTypes::StartEdge);
        assert!(input.is_mitered_corners());
        assert!(!input.is_flipped());
        assert!(input.distance().is_none());
        assert!(input.to_entity().is_none());
        assert!(input.to_entity_offset().is_none());
        assert!(!input.bend_radius_override().is_overridden());
        assert!(!input.bend_relief_override().is_overridden());
        assert!(!input.two_bend_corner_override().is_overridden());
        assert!(!input.three_bend_corner_override().is_overridden());
    }

    #[test]
    fn factory_edges_become_full_length_definitions() {
        // §6.1: each given edge becomes a full-length edge definition.
        let input = EdgeFlangeInput::new(
            vec![crate::testing::loose_edge(3), crate::testing::loose_edge(7)],
            None,
        );
        assert_eq!(input.edge_definitions().len(), 2);
        assert_eq!(
            input.edge_definitions()[0].width_type(),
            FlangeWidthTypes::FullEdge
        );
        assert_eq!(
            input.edge_definitions()[1].edge(),
            crate::testing::loose_edge(7)
        );
        assert!(input.edge_definitions()[0].is_temporary());
    }

    #[test]
    fn contour_direction_methods_switch_mode() {
        // §6.4: the three set methods change direction; distanceTwo reads only in
        // TwoSides mode.
        let mut input = contour_input();
        assert_eq!(input.direction(), FlangeDirections::OneSide);
        // The distanceTwo setter throws in a non-TwoSides mode; nothing changes.
        let err = input
            .set_distance_two(Some(ValueInput::Real(2.0)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), DISTANCE_TWO_NOT_TWO_SIDED_MSG);
        input.set_two_sides_direction(ValueInput::Real(1.0), ValueInput::Real(2.0));
        assert_eq!(input.direction(), FlangeDirections::TwoSides);
        assert_eq!(input.distance_two(), Some(&ValueInput::Real(2.0)));
        input.set_symmetric_direction(ValueInput::Real(-3.0));
        assert_eq!(input.direction(), FlangeDirections::Symmetric);
        assert!(input.distance_two().is_none());
        // Null in TwoSides mode is rejected (code 3).
        input.set_two_sides_direction(ValueInput::Real(1.0), ValueInput::Real(2.0));
        let err = input.set_distance_two(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn contour_bend_radius_override_gates_at_add() {
        // §6.4/§5.6: the contour input supports only the bend-radius override; the add
        // failures carry their add-time messages.
        let mut features = FlangeFeatures::new();
        let mut input = contour_input();
        input
            .bend_radius_override_mut()
            .set_override(Some(ValueInput::Real(0.5)))
            .unwrap();
        let feature = features.add(FlangeFeatureInput::Contour(input)).unwrap();
        assert_eq!(
            feature.definition_type(),
            FlangeFeatureDefinitionTypes::Contour
        );

        // Overridden without a value.
        let mut input = contour_input();
        input
            .bend_radius_override_mut()
            .set_override(Some(ValueInput::Real(0.0)))
            .unwrap();
        // Zero: not greater than zero.
        let err = features
            .add(FlangeFeatureInput::Contour(input))
            .unwrap_err();
        assert_eq!(err.message(), RADIUS_OVERRIDE_NOT_POSITIVE_MSG);
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn operation_setters_reject_join_cut_intersect() {
        // §6.3/§6.4, §1.10: the operation messages.
        let mut base = base_input();
        let err = base.set_operation(FeatureOperations::Cut).unwrap_err();
        assert_eq!(
            err.message(),
            "Only NewBodyFeatureOperation and NewComponentFeatureOperation are supported \
             for base flange"
        );
        assert!(base.set_operation(FeatureOperations::NewComponent).unwrap());
        assert_eq!(base.operation(), FeatureOperations::NewComponent);

        let mut contour = contour_input();
        let err = contour.set_operation(FeatureOperations::Join).unwrap_err();
        assert_eq!(
            err.message(),
            "Only NewBodyFeatureOperation and NewComponentFeatureOperation are supported \
             for contour flange"
        );
    }

    #[test]
    fn edge_add_rejects_missing_extent_and_duplicates() {
        // §6.1/§6.9, §22.1: the add-time gates with their messages.
        let (timeline, mut features) = on_plate();

        // No edges at all.
        let err = features
            .add(FlangeFeatureInput::Edge(EdgeFlangeInput::new(
                vec![],
                Some(ValueInput::Real(2.0)),
            )))
            .unwrap_err();
        assert_eq!(err.message(), NO_EDGES_MSG);

        // Distance extent without a distance.
        let no_distance = EdgeFlangeInput::new(
            vec![crate::testing::edge(
                &timeline,
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
            )],
            None,
        );
        let err = features
            .add(FlangeFeatureInput::Edge(no_distance))
            .unwrap_err();
        assert_eq!(err.message(), DISTANCE_UNSET_MSG);

        // Duplicate edges (measured: both orientations fail at add, code 3).
        let dup = EdgeFlangeInput::new(
            vec![
                crate::testing::edge(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
                crate::testing::edge(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
            ],
            Some(ValueInput::Real(2.0)),
        );
        let err = features.add(FlangeFeatureInput::Edge(dup)).unwrap_err();
        assert_eq!(err.message(), DUPLICATE_EDGE_MSG);
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // To-object extent without setToObjectExtent.
        let mut to_object = EdgeFlangeInput::new(
            vec![crate::testing::edge(
                &timeline,
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
            )],
            None,
        );
        to_object
            .set_to_object_extent(
                FlangeToEntity::ConstructionPlane {
                    origin: Point3::ORIGIN,
                    normal: Vector3::new(0.0, 0.0, 1.0),
                },
                ValueInput::Real(-1.0),
            )
            .unwrap();
        let mut two_edges = to_object.clone();
        let _ = two_edges.add_full_length_edge(crate::testing::edge(
            &timeline,
            [10.0, 0.0, 0.0],
            [10.0, 6.0, 0.0],
        ));
        let err = features
            .add(FlangeFeatureInput::Edge(two_edges))
            .unwrap_err();
        assert_eq!(err.message(), TO_OBJECT_SINGLE_EDGE_MSG);
    }

    #[test]
    fn to_object_extent_kind_gate() {
        // §6.5: the kind message; the accepted kinds pass the set, whatever the offset's
        // sign.
        let mut input = edge_input();
        let err = input
            .set_to_object_extent(
                FlangeToEntity::Body(crate::testing::loose_edge(0).body()),
                ValueInput::Real(-1.0),
            )
            .unwrap_err();
        assert_eq!(err.message(), TO_OBJECT_KIND_MSG);
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(
            input
                .set_to_object_extent(
                    FlangeToEntity::ConstructionPlane {
                        origin: Point3::ORIGIN,
                        normal: Vector3::new(0.0, 0.0, 1.0),
                    },
                    ValueInput::Real(-1.0)
                )
                .unwrap()
        );
        assert_eq!(input.extent_type(), FlangeExtentTypes::ToObject);
        assert!(input.distance().is_none());
        assert_eq!(input.to_entity_offset(), Some(&ValueInput::Real(-1.0)));
    }

    #[test]
    fn a_curved_face_target_is_refused_at_set_time() {
        let timeline = crate::testing::flanged_plate();
        let features = FlangeFeatures::with_timeline(&timeline);
        let mut input = features.create_edge_flange_input(
            vec![crate::testing::loose_edge(0)],
            Some(ValueInput::Real(2.0)),
        );
        let bend = crate::testing::faces_of(&timeline, crate::body::FaceKind::BendInner)[0];
        let err = input
            .set_to_object_extent(FlangeToEntity::Face(bend), ValueInput::Real(0.0))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), TO_OBJECT_FACE_NOT_FLAT_MSG);
        assert_eq!(input.extent_type(), FlangeExtentTypes::Distance);
        // A flat face is taken, with a negative offset too.
        let top = crate::testing::top_face(&timeline);
        assert!(
            input
                .set_to_object_extent(FlangeToEntity::Face(top), ValueInput::Real(-1.0))
                .unwrap()
        );
        assert_eq!(input.extent_type(), FlangeExtentTypes::ToObject);
    }

    #[test]
    fn width_set_and_positive_checks() {
        // §6.9: the representable width literals.
        let (timeline, mut features) = on_plate();
        let mut input = EdgeFlangeInput::new(
            vec![crate::testing::edge(
                &timeline,
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
            )],
            Some(ValueInput::Real(2.0)),
        );
        let _ = input.add_symmetric_edge(
            crate::testing::edge(&timeline, [10.0, 0.0, 0.0], [10.0, 6.0, 0.0]),
            ValueInput::Real(-1.0),
        );
        let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
        assert_eq!(err.message(), SYMMETRIC_WIDTH_MSG);

        let mut input = EdgeFlangeInput::new(
            vec![crate::testing::edge(
                &timeline,
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
            )],
            Some(ValueInput::Real(2.0)),
        );
        let index = input.add_two_sided_edge(
            crate::testing::edge(&timeline, [10.0, 0.0, 0.0], [10.0, 6.0, 0.0]),
            ValueInput::Real(1.0),
            ValueInput::Real(0.0),
        );
        let _ = index;
        let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
        assert_eq!(err.message(), TWO_SIDED_WIDTH_MSG);
    }

    #[test]
    fn angle_pi_fails_add_with_the_measured_failure() {
        // §6.11, §22.1 measured: angle π fails add with code 3 FLANGE_PROFILE_REJECTED;
        // a failed add takes no number, so the next success uses it.
        let (timeline, mut features) = on_plate();
        let mut input = plate_edge_input(&timeline);
        input.set_angle(ValueInput::Real(std::f64::consts::PI));
        let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
        assert_eq!(err.message(), "flange_profile_rejected");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(features.count(), 0);

        // Angles 0, 1e-8, 0.001, −0.5, 4 and 6.29 all pass (§22.1 measured).
        for angle in [0.0, 1e-8, 0.001, -0.5, 4.0, 6.29] {
            let (timeline, mut features) = on_plate();
            let mut input = plate_edge_input(&timeline);
            input.set_angle(ValueInput::Real(angle));
            assert!(
                features.add(FlangeFeatureInput::Edge(input)).is_ok(),
                "angle {angle}"
            );
        }
    }

    #[test]
    fn angle_test_boundaries() {
        // §6.11: refused exactly when |angle| is within ε of π, whatever the sign.
        let eps = resabs();
        let pi = std::f64::consts::PI;
        assert_eq!(
            flange_angle_check(pi),
            Some(failure::FLANGE_PROFILE_REJECTED)
        );
        assert_eq!(
            flange_angle_check(-pi),
            Some(failure::FLANGE_PROFILE_REJECTED)
        );
        assert_eq!(
            flange_angle_check(pi - eps / 2.0),
            Some(failure::FLANGE_PROFILE_REJECTED)
        );
        assert_eq!(flange_angle_check(pi - eps), None);
        for angle in [0.0, 1e-8, 0.001, -0.5, 4.0, 6.29] {
            assert_eq!(flange_angle_check(angle), None, "angle {angle}");
        }
    }

    #[test]
    fn validate_rule_overrides_follows_the_fixed_order() {
        // §6.10: the first failing check ends validation.
        let mut values = EffectiveRuleValues {
            bend_radius: 0.002,
            relief_shape: BendReliefShapes::Tear,
            ..Default::default()
        };
        assert_eq!(validate_rule_overrides(&values), None);

        values.bend_radius = 0.0;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::BEND_RADIUS_TOO_SMALL)
        );

        values.bend_radius = 0.002;
        values.relief_shape = BendReliefShapes::Straight;
        values.relief_width = 0.0;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::RELIEF_WIDTH_TOO_SMALL)
        );

        values.relief_width = 1e-4;
        values.relief_depth = -0.1;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::RELIEF_DEPTH_NEGATIVE)
        );

        values.relief_depth = 0.0;
        values.relief_remnant = -1e-6;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::RELIEF_REMNANT_NEGATIVE)
        );

        values.relief_remnant = 0.0;
        values.relief_shape = BendReliefShapes::Round;
        values.relief_width = 0.01;
        values.relief_depth = 0.004;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::ROUND_RELIEF_TOO_SHALLOW)
        );

        values.relief_depth = 0.005;
        values.two_bend_shape = TwoBendReliefShapes::Square;
        values.two_bend_size = 0.0;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::CORNER_RELIEF_SIZE_TOO_SMALL)
        );

        values.two_bend_size = 1e-4;
        values.three_bend_shape = ThreeBendReliefShapes::RoundWithRadius;
        values.three_bend_radius = 0.0;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::THREE_BEND_RELIEF_RADIUS_TOO_SMALL)
        );

        values.three_bend_radius = 1e-4;
        assert_eq!(validate_rule_overrides(&values), None);
    }

    #[test]
    fn collection_order_and_lookup() {
        // §22.1 measured: the collection lists features in creation order, numbered by one
        // counter from 1 (base then edge: `BaseFlange1`, `EdgeFlange2`); a lower-case
        // itemByName lookup returns null.
        let timeline = Timeline::new();
        let mut features = FlangeFeatures::with_timeline(&timeline);
        let base = features
            .add(FlangeFeatureInput::Base(base_input()))
            .unwrap();
        assert_eq!(base.name(), "BaseFlange1");
        let edge = features
            .add(FlangeFeatureInput::Edge(EdgeFlangeInput::new(
                vec![crate::testing::straight_outline_edge(&timeline)],
                Some(ValueInput::Real(2.0)),
            )))
            .unwrap();
        assert_eq!(edge.name(), "EdgeFlange2");
        assert_eq!(features.count(), 2);
        assert_eq!(features.item(0).unwrap().id(), base.id());
        assert_eq!(features.item(1).unwrap().id(), edge.id());
        assert!(features.item(2).is_none());
        assert!(features.item_by_name("BaseFlange1").is_some());
        assert!(features.item_by_name("baseflange1").is_none());
    }

    #[test]
    fn edge_definition_dual_accessors() {
        // §6.9/§1.6: the input context reads the xxxValue side; the created feature keeps
        // feature-side definitions whose xxxValue getters read null and whose xxxValue
        // and edge setters are refused with code 3.
        let (timeline, mut features) = on_plate();
        let mut input = EdgeFlangeInput::new(vec![], Some(ValueInput::Real(2.0)));
        let _ = input.add_symmetric_edge(
            crate::testing::far_bottom_edge(&timeline),
            ValueInput::Real(1.5),
        );
        let def = &input.edge_definitions()[0];
        assert!(def.is_temporary());
        assert_eq!(def.width_value(), Some(&ValueInput::Real(1.5)));

        let feature = features.add(FlangeFeatureInput::Edge(input)).unwrap();
        let FlangeFeatureInput::Edge(created) = feature.input() else {
            panic!("an edge flange keeps an edge input");
        };
        let mut def = created.edge_definitions()[0].clone();
        assert!(!def.is_temporary());
        assert!(def.width_value().is_none());
        // The width is the feature's parameter, written in millimetres.
        let width = feature.edge_width(0).unwrap();
        assert_eq!(width.expression().as_deref(), Some("15.00 mm"));
        assert!((width.value().unwrap() - 1.5).abs() < 1e-12);
        let err = def.set_width_value(ValueInput::Real(2.0)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), WIDTH_VALUE_MSG);
        let near = crate::testing::edge(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
        let err = def.set_edge(near).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), EDGE_SET_MSG);
        // On an input the edge is set, and the last definition can be deleted.
        let mut input = EdgeFlangeInput::new(vec![near], Some(ValueInput::Real(2.0)));
        let mut def = input.edge_definitions()[0].clone();
        assert!(def.set_edge(crate::testing::loose_edge(3)).unwrap());
        assert_eq!(def.edge(), crate::testing::loose_edge(3));
        assert!(input.delete_definition(0));
        assert!(input.edge_definitions().is_empty());
        // The created feature's overrides are feature-side too.
        assert!(!created.bend_radius_override().is_temporary());
        assert!(!created.bend_relief_override().is_temporary());
        assert!(!created.two_bend_corner_override().is_temporary());
        assert!(!created.three_bend_corner_override().is_temporary());
    }

    #[test]
    fn profiles_are_resolved_and_kind_checked() {
        // §6.3/§6.4: base profiles are closed, contour profiles open; both resolve in the
        // component. The wrong kind, a foreign profile and an empty list fail with code 3.
        let (closed_component, closed) = component_with(1, true);
        let (open_component, open) = component_with(1, false);
        let features = FlangeFeatures::new();
        let err = features
            .create_base_flange_input(&open_component, open.clone())
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), BASE_PROFILE_OPEN_MSG);
        let err = features
            .create_contour_flange_input(&closed_component, closed.clone(), ValueInput::Real(1.0))
            .unwrap_err();
        assert_eq!(err.message(), CONTOUR_PROFILE_CLOSED_MSG);
        let err = features
            .create_base_flange_input(&open_component, closed.clone())
            .unwrap_err();
        assert_eq!(err.message(), PROFILE_UNRESOLVED_MSG);
        let err = features
            .create_contour_flange_input(&open_component, vec![], ValueInput::Real(1.0))
            .unwrap_err();
        assert_eq!(err.message(), PROFILES_EMPTY_MSG);
        // The setters run the same checks and keep the stored list on failure.
        let mut contour = features
            .create_contour_flange_input(&open_component, open.clone(), ValueInput::Real(1.0))
            .unwrap();
        assert!(contour.set_profiles(&open_component, vec![]).is_err());
        assert!(
            contour
                .set_profiles(&closed_component, closed.clone())
                .is_err()
        );
        assert_eq!(contour.profiles(), &open[..]);
        let mut base = features
            .create_base_flange_input(&closed_component, closed.clone())
            .unwrap();
        assert!(base.set_profiles(&open_component, open).is_err());
        assert_eq!(base.profiles(), &closed[..]);
    }

    #[test]
    fn values_are_evaluated_in_their_unit_context_at_add() {
        // §1.5/§6.5: a distance is a length and an angle string reads degrees; a value of
        // the wrong dimension or an unknown identifier fails add with code 3.
        let (timeline, mut features) = on_plate();
        for distance in ["25 deg", "height"] {
            let input = EdgeFlangeInput::new(
                vec![crate::testing::edge(
                    &timeline,
                    [0.0, 0.0, 0.0],
                    [10.0, 0.0, 0.0],
                )],
                Some(ValueInput::Expression(distance.to_owned())),
            );
            let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), DISTANCE_NOT_LENGTH_MSG);
            let mut contour = contour_input();
            contour.set_one_side_direction(ValueInput::Expression(distance.to_owned()));
            let err = features
                .add(FlangeFeatureInput::Contour(contour))
                .unwrap_err();
            assert_eq!(err.message(), DISTANCE_NOT_LENGTH_MSG);
        }
        // "180 deg" is a full fold-back, rejected like π.
        let mut input = near_edge_input(&timeline);
        input.set_angle(ValueInput::Expression("180 deg".to_owned()));
        let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
        assert_eq!(err.message(), failure::FLANGE_PROFILE_REJECTED);
        let mut input = near_edge_input(&timeline);
        input.set_angle(ValueInput::Expression("2 cm".to_owned()));
        let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
        assert_eq!(err.message(), ANGLE_NOT_ANGLE_MSG);
        // A bare angle number reads in radians (90 rad, measured), and a length string
        // with units keeps them.
        let mut input = plate_edge_input(&timeline);
        input.set_angle(ValueInput::Expression("90".to_owned()));
        input.set_distance_extent(ValueInput::Expression("20 mm".to_owned()));
        assert!(features.add(FlangeFeatureInput::Edge(input)).is_ok());
        assert_eq!(features.count(), 1);
        crate::testing::assert_bounds(&timeline, [0.0, 0.0, -1.5379933272011161, 10.0, 6.5, 0.25]);
    }

    #[test]
    fn each_edge_definition_is_checked_against_the_design_in_order() {
        let timeline = crate::testing::flanged_plate();
        let mut features = FlangeFeatures::with_timeline(&timeline);
        let near = crate::testing::edge(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
        let add = |features: &mut FlangeFeatures, input: EdgeFlangeInput| {
            features
                .add(FlangeFeatureInput::Edge(input))
                .unwrap_err()
                .message()
        };
        // An edge of no body of the design.
        let input = EdgeFlangeInput::new(
            vec![crate::testing::loose_edge(0)],
            Some(ValueInput::Real(2.0)),
        );
        assert_eq!(add(&mut features, input), EDGE_UNRESOLVED_MSG);
        // The arc where the plate's side meets the bend is not straight; it is reported
        // before the duplicate that follows it.
        let arc = crate::testing::edge(&timeline, [10.0, 6.0, 0.0], [10.0, 6.25, -0.25]);
        let input = EdgeFlangeInput::new(vec![near, arc, near], Some(ValueInput::Real(2.0)));
        assert_eq!(add(&mut features, input), EDGE_NOT_STRAIGHT_MSG);
        // A thickness edge does not run along the outline of a flat face.
        let thickness = crate::testing::edge(&timeline, [10.0, 0.0, 0.0], [10.0, 0.0, 0.25]);
        let input = EdgeFlangeInput::new(vec![near, thickness], Some(ValueInput::Real(2.0)));
        assert_eq!(add(&mut features, input), EDGE_NOT_SHEET_OUTLINE_MSG);
        // A width over half the 10 cm edge does not fit; 5 cm does.
        for (width, fits) in [(5.1, false), (5.0, true)] {
            let mut input = EdgeFlangeInput::new(vec![], Some(ValueInput::Real(2.0)));
            let _ = input.add_symmetric_edge(near, ValueInput::Real(width));
            let result = features.add(FlangeFeatureInput::Edge(input));
            if fits {
                assert!(result.is_ok());
            } else {
                assert_eq!(result.unwrap_err().message(), WIDTH_TOO_WIDE_MSG);
            }
        }
        // Edges of two bodies.
        let timeline = Timeline::new();
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        let mut features = FlangeFeatures::with_timeline(&timeline);
        let input = EdgeFlangeInput::new(vec![one, two], Some(ValueInput::Real(2.0)));
        assert_eq!(add(&mut features, input), EDGES_ON_SEVERAL_BODIES_MSG);
    }

    #[test]
    fn non_finite_widths_are_rejected() {
        // A NaN or infinite symmetric or two-sided width fails add (code 3).
        let (timeline, mut features) = on_plate();
        for bad in [f64::NAN, f64::INFINITY] {
            let mut input = EdgeFlangeInput::new(vec![], Some(ValueInput::Real(2.0)));
            let _ = input.add_symmetric_edge(
                crate::testing::edge(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
                ValueInput::Real(bad),
            );
            let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), EDGE_VALUE_NOT_LENGTH_MSG);
            let mut input = EdgeFlangeInput::new(vec![], Some(ValueInput::Real(2.0)));
            let _ = input.add_two_sided_edge(
                crate::testing::edge(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
                ValueInput::Real(1.0),
                ValueInput::Real(bad),
            );
            let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
            assert_eq!(err.message(), EDGE_VALUE_NOT_LENGTH_MSG);
        }
        assert_eq!(features.count(), 0);
    }

    #[test]
    fn add_runs_the_rule_override_validation() {
        // §6.10 at add: an active bend-radius override of 0.0005 cm is below the 0.001 cm
        // floor; the failure identifier is the add message (code 3). The fail-safe rule
        // passes on its own.
        let (timeline, mut features) = on_plate();
        assert!(
            features
                .add(FlangeFeatureInput::Edge(plate_edge_input(&timeline)))
                .is_ok()
        );
        let mut input = near_edge_input(&timeline);
        input
            .bend_radius_override_mut()
            .set_override(Some(ValueInput::Real(0.0005)))
            .unwrap();
        let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), failure::BEND_RADIUS_TOO_SMALL);
        // A Round relief override whose depth is below half the width.
        let mut input = near_edge_input(&timeline);
        input
            .bend_relief_override_mut()
            .set_override(
                BendReliefShapes::Round,
                Some(ValueInput::Real(0.2)),
                Some(ValueInput::Real(0.05)),
                Some(ValueInput::Real(0.0)),
            )
            .unwrap();
        let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
        assert_eq!(err.message(), failure::ROUND_RELIEF_TOO_SHALLOW);
        assert_eq!(features.count(), 1);
        // The active rule set on the collection is the one validated against.
        let rule = SheetMetalRule::fail_safe();
        let (timeline, mut features) = on_plate();
        features.set_active_rule(Some(rule));
        assert!(
            features
                .add(FlangeFeatureInput::Edge(plate_edge_input(&timeline)))
                .is_ok()
        );
    }

    #[test]
    fn the_active_rule_is_used_by_the_component_while_set() {
        use crate::rules::SheetMetalRules;
        let library = SheetMetalRules::library();
        let design = SheetMetalRules::design("TestDesign");
        let rule = design.add_by_copy(&library.item(0).unwrap(), "R").unwrap();
        let mut features = FlangeFeatures::new();
        features.set_active_rule(Some(rule.clone()));
        assert!(rule.is_used().unwrap());
        assert_eq!(
            rule.delete_me().unwrap_err().message(),
            crate::rules::DELETE_USED_MSG
        );
        features.set_active_rule(None);
        assert!(!rule.is_used().unwrap());
        features.set_active_rule(Some(rule.clone()));
        drop(features);
        assert!(!rule.is_used().unwrap());
        rule.delete_me().unwrap();
    }

    #[test]
    fn change_flange_type_validates_before_writing() {
        // §6.6: an invalid replacement fails with code 3 and leaves the feature unchanged.
        let (timeline, mut features) = on_plate();
        let feature = features
            .add(FlangeFeatureInput::Edge(plate_edge_input(&timeline)))
            .unwrap();
        // At the end of the timeline the edit is refused before any validation.
        let err = feature
            .change_flange_type(FlangeFeatureInput::Base(base_input()))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), CANNOT_BE_EDITED_MSG);
        assert_eq!(
            feature.definition_type(),
            FlangeFeatureDefinitionTypes::Edge
        );
        assert!(feature.timeline_object().roll_to(true));
        let empty = EdgeFlangeInput::new(vec![], Some(ValueInput::Real(2.0)));
        let err = features
            .change_flange_type(feature.id(), FlangeFeatureInput::Edge(empty))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), NO_EDGES_MSG);
        let mut fold_back = edge_input();
        fold_back.set_angle(ValueInput::Real(std::f64::consts::PI));
        assert!(
            features
                .change_flange_type(feature.id(), FlangeFeatureInput::Edge(fold_back))
                .is_err()
        );
        let stored = features.item(0).unwrap();
        assert_eq!(stored.name(), "EdgeFlange2");
        assert_eq!(stored.definition_type(), FlangeFeatureDefinitionTypes::Edge);
        let FlangeFeatureInput::Edge(stored_input) = stored.input() else {
            panic!("unchanged edge input");
        };
        assert_eq!(stored_input.edge_definitions().len(), 1);
        // A valid replacement still applies, and keeps the feature's number (§22.1: the
        // second flange becomes `BaseFlange2`).
        assert!(
            features
                .change_flange_type(feature.id(), FlangeFeatureInput::Base(base_input()))
                .unwrap()
        );
        assert_eq!(
            features.item(0).unwrap().definition_type(),
            FlangeFeatureDefinitionTypes::Base
        );
        // The handle `add` returned sees the change too.
        assert_eq!(
            feature.definition_type(),
            FlangeFeatureDefinitionTypes::Base
        );
        assert_eq!(feature.name(), "BaseFlange2");
    }

    #[test]
    fn a_base_flange_builds_the_measured_plate_in_its_timeline() {
        // §22.1: the rectangle (0,0)-(10,6) gives a 0.25 cm plate from z = 0 up.
        let mut component = Component::new();
        let rect = component.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(10.0, 0.0, 0.0),
                    Point3::new(10.0, 6.0, 0.0),
                    Point3::new(0.0, 6.0, 0.0),
                ],
                closed: true,
            },
        });
        let timeline = Timeline::new();
        let mut flanges = FlangeFeatures::with_timeline(&timeline);
        let input = flanges
            .create_base_flange_input(&component, vec![rect])
            .unwrap();
        let feature = flanges.add(FlangeFeatureInput::Base(input)).unwrap();
        assert!(feature.timeline_object().compute_error().is_none());
        let bodies = timeline.bodies();
        assert_eq!(bodies.len(), 1);
        let bb = bodies[0].bounding_box();
        assert_eq!(
            [bb.min.x, bb.min.y, bb.min.z, bb.max.x, bb.max.y, bb.max.z],
            [0.0, 0.0, 0.0, 10.0, 6.0, 0.25]
        );
        // Rolled back before the flange, the body is gone; at the end it is back.
        feature.timeline_object().roll_to(true);
        assert!(timeline.bodies().is_empty());
        timeline.move_to_end();
        assert_eq!(timeline.bodies().len(), 1);
        // Suppressed, it builds nothing.
        feature.timeline_object().set_suppressed(true);
        assert!(timeline.bodies().is_empty());
    }

    /// The bounds of the contour flange of the open polyline `points` (in the XY plane).
    fn contour_bounds(
        points: &[[f64; 2]],
        orientation: FlangeOrientations,
        direction: impl FnOnce(&mut ContourFlangeInput),
    ) -> [f64; 6] {
        let mut component = Component::new();
        let profile = component.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Polygon {
                points: points
                    .iter()
                    .map(|p| Point3::new(p[0], p[1], 0.0))
                    .collect(),
                closed: false,
            },
        });
        let timeline = Timeline::new();
        let mut flanges = FlangeFeatures::with_timeline(&timeline);
        let mut input = flanges
            .create_contour_flange_input(&component, vec![profile], ValueInput::Real(5.0))
            .unwrap();
        input.set_orientation(orientation);
        direction(&mut input);
        flanges.add(FlangeFeatureInput::Contour(input)).unwrap();
        crate::testing::bounds(&timeline)
    }

    fn assert_near(got: [f64; 6], expected: [f64; 6]) {
        for (g, e) in got.iter().zip(expected) {
            assert!(
                (g - e).abs() < 1e-9,
                "bounds {got:?}, expected {expected:?}"
            );
        }
    }

    #[test]
    fn contour_flanges_sweep_their_profile_and_bend_its_corners() {
        // §22.1 measured: the segment (12,0)→(12,8) swept ±2 either way, side one puts
        // the thickness on +x.
        for d in [2.0, -2.0] {
            assert_near(
                contour_bounds(
                    &[[12.0, 0.0], [12.0, 8.0]],
                    FlangeOrientations::SideOne,
                    |i| {
                        let _ = i.set_symmetric_direction(ValueInput::Real(d));
                    },
                ),
                [12.0, 0.0, -2.0, 12.25, 8.0, 2.0],
            );
        }
        // An L turning away from the thickness: the profile is the bend's inner face
        // (radius R = 0.25), so the outer face rounds the corner at R + T.
        let l = [[0.0, 0.0], [4.0, 0.0], [4.0, 3.0]];
        assert_near(
            contour_bounds(&l, FlangeOrientations::SideOne, |_| {}),
            [0.0, -0.25, 0.0, 4.25, 3.0, 5.0],
        );
        // Side two turns toward the thickness: the profile is the outer face.
        assert_near(
            contour_bounds(&l, FlangeOrientations::SideTwo, |_| {}),
            [0.0, 0.0, 0.0, 4.0, 3.0, 5.0],
        );
        // A negative one-sided distance sweeps the other way along the normal.
        assert_near(
            contour_bounds(&l, FlangeOrientations::SideTwo, |i| {
                let _ = i.set_one_side_direction(ValueInput::Real(-5.0));
            }),
            [0.0, 0.0, -5.0, 4.0, 3.0, 0.0],
        );
    }

    #[test]
    fn profiles_in_planes_that_are_not_parallel_are_refused() {
        let mut component = Component::new();
        let make = |component: &mut Component, normal: Vector3| {
            component.add_profile(ProfileGeometry {
                normal,
                origin: Point3::ORIGIN,
                shape: ProfileShape::Circle {
                    center: Point3::ORIGIN,
                    radius: 1.0,
                },
            })
        };
        let a = make(&mut component, Vector3::new(0.0, 0.0, 1.0));
        let b = make(&mut component, Vector3::new(0.0, 0.0, -1.0));
        let c = make(&mut component, Vector3::new(1.0, 0.0, 0.0));
        let flanges = FlangeFeatures::new();
        assert!(
            flanges
                .create_base_flange_input(&component, vec![a, b])
                .is_ok()
        );
        let err = flanges
            .create_base_flange_input(&component, vec![a, c])
            .unwrap_err();
        assert_eq!(err.message(), PROFILES_NOT_PARALLEL_MSG);
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
}

#[cfg(test)]
mod measured_values {
    use super::*;

    /// The far-edge flange on the measured plate with the given angle and distance; the
    /// body bounds and the angle and height parameters' expressions.
    fn flange(angle: Option<ValueInput>, distance: ValueInput) -> ([f64; 6], String, String) {
        let timeline = crate::testing::plate();
        let mut features = FlangeFeatures::with_timeline(&timeline);
        let mut input = EdgeFlangeInput::new(
            vec![crate::testing::far_bottom_edge(&timeline)],
            Some(distance),
        );
        if let Some(angle) = angle {
            input.set_angle(angle);
        }
        let feature = features.add(FlangeFeatureInput::Edge(input)).unwrap();
        let text = |p: Option<SheetMetalParameter>| p.unwrap().expression().unwrap();
        (
            crate::testing::bounds(&timeline),
            text(feature.angle()),
            text(feature.distance()),
        )
    }

    fn near(got: [f64; 6], min: [f64; 3], max: [f64; 3]) {
        let want = [min[0], min[1], min[2], max[0], max[1], max[2]];
        for (g, w) in got.iter().zip(want) {
            assert!((g - w).abs() < 1e-9, "bounds {got:?}, expected {want:?}");
        }
    }

    #[test]
    fn reals_round_to_seven_decimals_in_their_display_unit() {
        let real = ValueInput::Real;
        let (b, angle, height) = flange(Some(real(1.234_567_891_234_5)), real(1.234_567_891_23));
        assert_eq!(
            (angle.as_str(), height.as_str()),
            ("1.2345679 rad", "12.3456789 mm")
        );
        near(
            b,
            [0.0, 0.0, -0.997_921_425_252_523_7],
            [10.0, 6.762_228_125_654_103, 0.25],
        );
        let (b, angle, height) = flange(Some(real(std::f64::consts::FRAC_PI_2)), real(2.0));
        assert_eq!(
            (angle.as_str(), height.as_str()),
            ("1.5707963 rad", "20.00 mm")
        );
        assert!((b[2] + 1.750_000_006_698_721_6).abs() < 1e-12, "{b:?}");
        let (b, angle, height) = flange(Some(real(1.0 / 3.0)), real(1.0 / 3.0));
        assert_eq!(
            (angle.as_str(), height.as_str()),
            ("0.3333333 rad", "3.3333333 mm")
        );
        near(
            b,
            [0.0, 0.0, -0.095_304_126_647_187_02],
            [10.0, 6.399_099_249_839_17, 0.25],
        );
    }

    #[test]
    fn strings_read_bare_angles_in_radians_and_the_default_is_ninety_degrees() {
        let text = |s: &str| ValueInput::Expression(s.to_owned());
        let (b, angle, _) = flange(Some(text("90")), ValueInput::Real(2.0));
        assert_eq!(angle, "90 rad");
        near(b, [0.0, 0.0, -1.537_993_327_201_116_1], [10.0, 6.5, 0.25]);
        let (b, angle, _) = flange(Some(text("1.5")), ValueInput::Real(2.0));
        assert_eq!(angle, "1.5 rad");
        near(
            b,
            [0.0, 0.0, -1.762_674_273_625_034_3],
            [10.0, 6.607_272_633_307_443, 0.25],
        );
        let (b, angle, height) = flange(None, text("20"));
        assert_eq!((angle.as_str(), height.as_str()), ("90.0 deg", "20 mm"));
        near(b, [0.0, 0.0, -1.75], [10.0, 6.5, 0.25]);
    }
    /// The far-edge flange of distance 2 at `angle`, with the bend position or height datum
    /// changed from its default when given: the (y, z) of every vertex on the x = 0 side.
    fn x0_vertices(
        angle: ValueInput,
        position: Option<BendPositionTypes>,
        datum: Option<FlangeHeightDatumTypes>,
    ) -> Vec<[f64; 2]> {
        let timeline = crate::testing::plate();
        let mut features = FlangeFeatures::with_timeline(&timeline);
        let mut input = EdgeFlangeInput::new(
            vec![crate::testing::far_bottom_edge(&timeline)],
            Some(ValueInput::Real(2.0)),
        );
        input.set_angle(angle);
        if let Some(position) = position {
            input.set_bend_position_type(position);
        }
        if let Some(datum) = datum {
            input.set_height_datum_type(datum);
        }
        features.add(FlangeFeatureInput::Edge(input)).unwrap();
        let body = crate::testing::body(&timeline);
        let mut points: Vec<[f64; 2]> = body
            .vertices()
            .into_iter()
            .filter_map(|v| body.vertex_point(v))
            .filter(|p| p.x.abs() < 1e-9)
            .map(|p| [p.y, p.z])
            .collect();
        points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        points
    }

    /// A measured flange: case name, angle (rad), position, datum and the x = 0 vertices.
    type MeasuredFlange = (
        &'static str,
        f64,
        Option<BendPositionTypes>,
        Option<FlangeHeightDatumTypes>,
        [[f64; 2]; 8],
    );

    #[test]
    fn obtuse_and_acute_flanges_match_the_measured_vertices() {
        use std::f64::consts::FRAC_PI_2;
        // Measured: (case, angle in radians, position, datum, the x = 0 vertices (y, z)
        // sorted, rounded to 12 decimals).
        let cases: [MeasuredFlange; 17] = [
            (
                "pi2_vertices",
                FRAC_PI_2,
                None,
                None,
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [6.0, 0.0],
                    [6.0, 0.25],
                    [6.25, -0.249999993301],
                    [6.250000040192, -1.750000006699],
                    [6.5, -0.249999986603],
                    [6.500000040192, -1.75],
                ],
            ),
            (
                "obtuse_pos_0",
                2.5,
                Some(BendPositionTypes::Legacy),
                None,
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [4.582756764956, -0.746658384321],
                    [4.732374800982, -0.946944288208],
                    [4.829877195145, 0.0],
                    [4.829877195145, 0.25],
                    [4.979495231171, -0.450285903887],
                    [5.129113267197, -0.650571807773],
                ],
            ),
            (
                "obtuse_pos_1",
                2.5,
                Some(BendPositionTypes::Outside),
                None,
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [5.000487151346, -0.746658384321],
                    [5.150105187372, -0.946944288208],
                    [5.247607581534, 0.0],
                    [5.247607581534, 0.25],
                    [5.39722561756, -0.450285903887],
                    [5.546843653586, -0.650571807773],
                ],
            ),
            (
                "obtuse_pos_2",
                2.5,
                Some(BendPositionTypes::Inside),
                None,
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [4.24809473288, -0.746658384321],
                    [4.397712768906, -0.946944288208],
                    [4.495215163069, 0.0],
                    [4.495215163069, 0.25],
                    [4.644833199095, -0.450285903887],
                    [4.794451235121, -0.650571807773],
                ],
            ),
            (
                "obtuse_pos_3",
                2.5,
                Some(BendPositionTypes::StartEdge),
                None,
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [5.752879569812, -0.746658384321],
                    [5.902497605838, -0.946944288208],
                    [6.0, 0.0],
                    [6.0, 0.25],
                    [6.149618036026, -0.450285903887],
                    [6.299236072052, -0.650571807773],
                ],
            ),
            (
                "obtuse_pos_4",
                2.5,
                Some(BendPositionTypes::TangentToSide),
                None,
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [5.252879569812, -0.746658384321],
                    [5.402497605838, -0.946944288208],
                    [5.5, 0.0],
                    [5.5, 0.25],
                    [5.649618036026, -0.450285903887],
                    [5.799236072052, -0.650571807773],
                ],
            ),
            (
                "obtuse_datum_0",
                2.5,
                None,
                Some(FlangeHeightDatumTypes::InnerFaces),
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [5.150105187372, -1.196944288208],
                    [5.299723223398, -1.397230192095],
                    [6.0, 0.0],
                    [6.0, 0.25],
                    [6.149618036026, -0.450285903887],
                    [6.299236072052, -0.650571807773],
                ],
            ),
            (
                "acute_datum_0",
                1.0,
                None,
                Some(FlangeHeightDatumTypes::InnerFaces),
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [6.0, 0.0],
                    [6.0, 0.25],
                    [6.210367746202, -0.114924423533],
                    [6.420735492404, 0.020151152934],
                    [7.217180234197, -1.682941969616],
                    [7.427547980399, -1.547866393149],
                ],
            ),
            (
                "obtuse_datum_1",
                2.5,
                None,
                Some(FlangeHeightDatumTypes::OuterFaces),
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [5.752879569812, -0.746658384321],
                    [5.902497605838, -0.946944288208],
                    [6.0, 0.0],
                    [6.0, 0.25],
                    [6.149618036026, -0.450285903887],
                    [6.299236072052, -0.650571807773],
                ],
            ),
            (
                "acute_datum_1",
                1.0,
                None,
                Some(FlangeHeightDatumTypes::OuterFaces),
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [6.0, 0.0],
                    [6.0, 0.25],
                    [6.210367746202, -0.114924423533],
                    [6.420735492404, 0.020151152934],
                    [7.143388110456, -1.568017546083],
                    [7.353755856658, -1.432941969616],
                ],
            ),
            (
                "obtuse_datum_2",
                2.5,
                None,
                Some(FlangeHeightDatumTypes::TangentToBend),
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [4.947902612706, -1.347994120043],
                    [5.097520648732, -1.548280023929],
                    [6.0, 0.0],
                    [6.0, 0.25],
                    [6.149618036026, -0.450285903887],
                    [6.299236072052, -0.650571807773],
                ],
            ),
            (
                "acute_datum_2",
                1.0,
                None,
                Some(FlangeHeightDatumTypes::TangentToBend),
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [6.0, 0.0],
                    [6.0, 0.25],
                    [6.210367746202, -0.114924423533],
                    [6.420735492404, 0.020151152934],
                    [7.020821205004, -1.377130900745],
                    [7.231188951206, -1.242055324278],
                ],
            ),
            (
                "acute_pos_0",
                1.0,
                Some(BendPositionTypes::Legacy),
                None,
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [5.566325601095, 0.0],
                    [5.566325601095, 0.25],
                    [5.776693347296, -0.114924423533],
                    [5.987061093498, 0.020151152934],
                    [6.709713711551, -1.568017546083],
                    [6.920081457753, -1.432941969616],
                ],
            ),
            (
                "acute_pos_1",
                1.0,
                Some(BendPositionTypes::Outside),
                None,
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [5.863424377539, 0.0],
                    [5.863424377539, 0.25],
                    [6.073792123741, -0.114924423533],
                    [6.284159869943, 0.020151152934],
                    [7.006812487995, -1.568017546083],
                    [7.217180234197, -1.432941969616],
                ],
            ),
            (
                "acute_pos_2",
                1.0,
                Some(BendPositionTypes::Inside),
                None,
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [5.726848755078, 0.0],
                    [5.726848755078, 0.25],
                    [5.93721650128, -0.114924423533],
                    [6.147584247482, 0.020151152934],
                    [6.870236865534, -1.568017546083],
                    [7.080604611736, -1.432941969616],
                ],
            ),
            (
                "acute_pos_3",
                1.0,
                Some(BendPositionTypes::StartEdge),
                None,
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [6.0, 0.0],
                    [6.0, 0.25],
                    [6.210367746202, -0.114924423533],
                    [6.420735492404, 0.020151152934],
                    [7.143388110456, -1.568017546083],
                    [7.353755856658, -1.432941969616],
                ],
            ),
            (
                "acute_pos_4",
                1.0,
                Some(BendPositionTypes::TangentToSide),
                None,
                [
                    [0.0, 0.0],
                    [0.0, 0.25],
                    [5.5, 0.0],
                    [5.5, 0.25],
                    [5.710367746202, -0.114924423533],
                    [5.920735492404, 0.020151152934],
                    [6.643388110456, -1.568017546083],
                    [6.853755856658, -1.432941969616],
                ],
            ),
        ];
        let mut wrong = Vec::new();
        for (name, angle, position, datum, want) in cases {
            let got = x0_vertices(ValueInput::Real(angle), position, datum);
            let same = got.len() == want.len()
                && got
                    .iter()
                    .zip(want)
                    .all(|(g, w)| (g[0] - w[0]).abs() < 1e-9 && (g[1] - w[1]).abs() < 1e-9);
            if !same {
                wrong.push(format!("{name}:\n  got      {got:?}\n  measured {want:?}"));
            }
        }
        assert!(wrong.is_empty(), "{}", wrong.join("\n"));
    }
}
