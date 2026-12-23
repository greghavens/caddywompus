//! §6 Flanges: base, contour and edge flange inputs, the created feature record, the
//! edge-flange width definitions (§6.9), the compute-time rule/override validation of
//! §6.10 and the flange-angle test of §6.11.
//!
//! The [`FlangeFeatures`] collection owns the three factories (§6.1) and `add`; the input
//! objects are plain value objects (Fusion's null-on-failure factories are this crate's
//! [`Result`], and the message is the exact literal of the throw site). The created
//! [`FlangeFeature`] keeps the input snapshot; Fusion's ModelParameters (U-4, U-30) are
//! not modeled here — parameter naming is registered in `UNCERTAIN.md`.
//!
//! Base and contour flanges create a new sheet-metal body and take their values from the
//! component's active rule; with no active rule both creations succeed (§22.1). This
//! crate has no component context, so the rule activation itself is not modeled.
//!
//! Units: lengths in cm, angles in radians (§1.5). The edge-flange `angle` reads a real
//! in radians and a string in degrees (§6.5).

use cw_features::extrude::ProfileId;
use cw_features::{ExtentEntity, ValueInput};
use cw_math::tolerance::kernel::resabs;
use cw_topology::EdgeId;

use crate::enums::{
    BendPositionTypes, BendReliefShapes, FeatureOperations, FlangeDirections, FlangeExtentTypes,
    FlangeFeatureDefinitionTypes, FlangeHeightDatumTypes, FlangeOrientations, FlangeWidthTypes,
    ThreeBendReliefShapes, TwoBendReliefShapes,
};
use crate::error::{SheetMetalError, failure};
use crate::overrides::{
    BendRadiusOverride, BendReliefOverride, ThreeBendCornerOverride, TwoBendCornerOverride,
};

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
// §6.3 BaseFlangeInput
// ---------------------------------------------------------------------------

/// [`BaseFlangeInput`]: closed profiles in parallel planes, orientation and operation.
///
/// Defaults on the new input (§6.1): `orientation` = SideOne, `operation` = NewBody.
#[derive(Clone, Debug)]
pub struct BaseFlangeInput {
    profiles: Vec<ProfileId>,
    orientation: FlangeOrientations,
    operation: FeatureOperations,
}

impl BaseFlangeInput {
    /// `createBaseFlangeInput(profiles)` (§6.1). The profiles are closed and must lie in
    /// parallel planes; an empty list fails with the verified factory literal. A null
    /// profile element ("profile must not be null") cannot be represented by `ProfileId`
    /// (UNCERTAIN SM-24).
    pub fn new(profiles: Vec<ProfileId>) -> Result<Self, SheetMetalError> {
        if profiles.is_empty() {
            return Err(SheetMetalError::BadApi(
                "profiles must contain at least one profile",
            ));
        }
        Ok(Self {
            profiles,
            orientation: FlangeOrientations::SideOne,
            operation: FeatureOperations::NewBody,
        })
    }

    /// `profiles` (§6.3).
    #[must_use]
    pub fn profiles(&self) -> &[ProfileId] {
        &self.profiles
    }

    /// `setProfiles` (§6.3): replaces the list. The factory emptiness check is not stated
    /// to repeat here (UNCERTAIN SM-24).
    pub fn set_profiles(&mut self, profiles: Vec<ProfileId>) -> bool {
        self.profiles = profiles;
        true
    }

    /// `orientation` (§6.3): the side of the profile plane the thickness goes on;
    /// default SideOne.
    #[must_use]
    pub const fn orientation(&self) -> FlangeOrientations {
        self.orientation
    }

    /// `setOrientation` (§6.3). The three API values are all accepted; the
    /// `"invalid flange orientation"` literal belongs to out-of-range values, which the
    /// enum cannot represent (UNCERTAIN SM-24).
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
    /// with the verified base-flange literal.
    pub fn set_operation(&mut self, operation: FeatureOperations) -> Result<bool, SheetMetalError> {
        match operation {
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
        }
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
    /// sets direction OneSide with it. The verified `"distance must not be null"` factory
    /// literal and the `setOneSideDirection_raw` internal-validation literal cannot fire:
    /// [`ValueInput`] has no null variant (UNCERTAIN SM-24).
    #[must_use]
    pub fn new(profiles: Vec<ProfileId>, distance: ValueInput) -> Self {
        Self {
            profiles,
            direction: FlangeDirections::OneSide,
            distance,
            distance_two: None,
            orientation: FlangeOrientations::SideOne,
            operation: FeatureOperations::NewBody,
            bend_radius_override: BendRadiusOverride::input(),
        }
    }

    /// `profiles` (§6.4).
    #[must_use]
    pub fn profiles(&self) -> &[ProfileId] {
        &self.profiles
    }

    /// `setProfiles` (§6.4): replaces the list.
    pub fn set_profiles(&mut self, profiles: Vec<ProfileId>) -> bool {
        self.profiles = profiles;
        true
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

    /// `distanceTwo` getter (§6.4, U-27 resolved): returns the stored value only in
    /// TwoSides mode, null otherwise.
    #[must_use]
    pub fn distance_two(&self) -> Option<&ValueInput> {
        (self.direction == FlangeDirections::TwoSides)
            .then_some(())
            .and(self.distance_two.as_ref())
    }

    /// `distanceTwo(value)` setter (§6.4, U-27 resolved): in any mode other than TwoSides
    /// the setter throws BadApiCallError with the full verified message and nothing
    /// changes; in TwoSides mode a null value is also rejected (code 3). Both message
    /// texts are verified verbatim from the input-side `distanceTwo(value)` body
    /// (UNCERTAIN SM-22, settled 2026-12-22): the wrong-mode literal is the full string
    /// (the string-dump tool split it on the em dash, leaving only the verified tail
    /// fragment), and the null-rejection literal `"distanceTwo must not be null"` is the
    /// input body's own inline string, not borrowed from the definition side.
    pub fn set_distance_two(&mut self, value: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        if self.direction != FlangeDirections::TwoSides {
            return Err(SheetMetalError::BadApi(
                "distanceTwo only applies to a two-sided direction — call setTwoSidesDirection() first",
            ));
        }
        let Some(value) = value else {
            return Err(SheetMetalError::BadApi("distanceTwo must not be null"));
        };
        self.distance_two = Some(value);
        Ok(true)
    }

    /// `orientation` (§6.4): default SideOne.
    #[must_use]
    pub const fn orientation(&self) -> FlangeOrientations {
        self.orientation
    }

    /// `setOrientation` (§6.4): the three API values are all accepted (UNCERTAIN SM-24).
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
    /// with the verified contour literal.
    pub fn set_operation(&mut self, operation: FeatureOperations) -> Result<bool, SheetMetalError> {
        match operation {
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
        }
    }

    /// `bendRadiusOverride` (§6.4): never null; default off. The contour input supports
    /// only this override (§5.6: "Contour flanges only support bendRadiusOverride").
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
/// feature the `xxxValue` accessors read null and the read-only `xxx` (ModelParameter)
/// side becomes valid. The crate cannot construct ModelParameters outside `cw-features`,
/// so the feature-side getters read the stored value (as in `overrides`). The feature-side
/// `xxxValue` setter literals are modeled after the verified override shape and are
/// registered in UNCERTAIN SM-23.
#[derive(Clone, Debug)]
pub struct FlangeEdgeDefinition {
    edge: EdgeId,
    width: FlangeWidthTypes,
    /// The symmetric width (midpoint to each side; the total width is 2×width).
    width_value: Option<ValueInput>,
    /// Two-sided `distanceOne` / two-offsets `offsetOne`.
    first: Option<ValueInput>,
    /// Two-sided `distanceTwo` / two-offsets `offsetTwo`.
    second: Option<ValueInput>,
    temporary: bool,
}

/// Modeled feature-side setter literals for the edge-definition `xxxValue` setters
/// (UNCERTAIN SM-23; the verified override shape of §1.6 is the pattern).
const WIDTH_VALUE_MSG: &str = "widthValue can only be set on temporary (input) edge definitions";
const DISTANCE_ONE_VALUE_MSG: &str =
    "distanceOneValue can only be set on temporary (input) edge definitions";
const DISTANCE_TWO_VALUE_MSG: &str =
    "distanceTwoValue can only be set on temporary (input) edge definitions";
const OFFSET_ONE_VALUE_MSG: &str =
    "offsetOneValue can only be set on temporary (input) edge definitions";
const OFFSET_TWO_VALUE_MSG: &str =
    "offsetTwoValue can only be set on temporary (input) edge definitions";

impl FlangeEdgeDefinition {
    fn new(edge: EdgeId, width: FlangeWidthTypes) -> Self {
        Self {
            edge,
            width,
            width_value: None,
            first: None,
            second: None,
            temporary: true,
        }
    }

    /// `edge` (§6.9): must be straight and on the outside (geometry checks are UNCERTAIN
    /// SM-23).
    #[must_use]
    pub const fn edge(&self) -> EdgeId {
        self.edge
    }

    /// The `edge` setter (§6.9).
    pub const fn set_edge(&mut self, edge: EdgeId) -> bool {
        self.edge = edge;
        true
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
        if !self.temporary {
            return Err(SheetMetalError::BadApi(WIDTH_VALUE_MSG));
        }
        self.width_value = Some(value);
        Ok(true)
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
    }

    /// The second-value setter (§1.6): input context only.
    pub fn set_second_value(&mut self, value: ValueInput) -> Result<bool, SheetMetalError> {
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
    }

    /// The stored value regardless of context (the feature-side ModelParameter read;
    /// UNCERTAIN SM-23).
    #[must_use]
    pub fn value(&self) -> Option<&ValueInput> {
        match self.width {
            FlangeWidthTypes::Symmetric => self.width_value.as_ref(),
            FlangeWidthTypes::TwoSided | FlangeWidthTypes::TwoOffsets => self.first.as_ref(),
            FlangeWidthTypes::FullEdge => None,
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
// §6.5 EdgeFlangeInput
// ---------------------------------------------------------------------------

/// [`EdgeFlangeInput`]: straight outside edges of one sheet-metal body with a distance or
/// to-object extent.
///
/// Defaults (§6.1): extent = Distance, `angle` = 90°, `heightDatumType` = OuterFaces,
/// `bendPositionType` = StartEdge, `isMiteredCorners` = true, `isFlipped` = false, every
/// override off. `distance` may be null when a to-object extent is set afterwards.
#[derive(Clone, Debug)]
pub struct EdgeFlangeInput {
    edge_definitions: Vec<FlangeEdgeDefinition>,
    extent: FlangeExtentTypes,
    distance: Option<ValueInput>,
    angle: ValueInput,
    height_datum: FlangeHeightDatumTypes,
    bend_position: BendPositionTypes,
    is_mitered_corners: bool,
    is_flipped: bool,
    to_entity: Option<ExtentEntity>,
    to_entity_offset: Option<ValueInput>,
    bend_radius_override: BendRadiusOverride,
    bend_relief_override: BendReliefOverride,
    two_bend_corner_override: TwoBendCornerOverride,
    three_bend_corner_override: ThreeBendCornerOverride,
}

impl EdgeFlangeInput {
    /// `createEdgeFlangeInput(edges, distance)` (§6.1). The edges must be straight outside
    /// edges of one sheet-metal body (geometry checks are UNCERTAIN SM-23); an empty array
    /// is accepted here, and each given edge becomes a full-length edge definition.
    #[must_use]
    pub fn new(edges: Vec<EdgeId>, distance: Option<ValueInput>) -> Self {
        let edge_definitions = edges
            .into_iter()
            .map(|edge| FlangeEdgeDefinition::new(edge, FlangeWidthTypes::FullEdge))
            .collect();
        Self {
            edge_definitions,
            extent: FlangeExtentTypes::Distance,
            distance,
            angle: ValueInput::Real(std::f64::consts::FRAC_PI_2),
            height_datum: FlangeHeightDatumTypes::OuterFaces,
            bend_position: BendPositionTypes::StartEdge,
            is_mitered_corners: true,
            is_flipped: false,
            to_entity: None,
            to_entity_offset: None,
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

    /// `addFullLengthEdge(edge)` (§6.9): the flange covers the edge from end to end.
    /// Fusion returns null on failure; the representable failures here are the add()-time
    /// checks (UNCERTAIN SM-23 covers the geometry ones), so the modeled method is
    /// infallible and returns the new definition's index.
    #[must_use]
    pub fn add_full_length_edge(&mut self, edge: EdgeId) -> usize {
        self.edge_definitions
            .push(FlangeEdgeDefinition::new(edge, FlangeWidthTypes::FullEdge));
        self.edge_definitions.len() - 1
    }

    /// `addSymmetricEdge(edge, width)` (§6.9): centered on the edge midpoint; `width` is
    /// measured from the midpoint to each side, so the total width is 2×width.
    #[must_use]
    pub fn add_symmetric_edge(&mut self, edge: EdgeId, width: ValueInput) -> usize {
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
        edge: EdgeId,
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
        edge: EdgeId,
        offset_one: ValueInput,
        offset_two: ValueInput,
    ) -> usize {
        let mut def = FlangeEdgeDefinition::new(edge, FlangeWidthTypes::TwoOffsets);
        def.first = Some(offset_one);
        def.second = Some(offset_two);
        self.edge_definitions.push(def);
        self.edge_definitions.len() - 1
    }

    /// `deleteMe` (§6.9): removes the definition at `index` from the collection. The
    /// stated rule is "the last definition may be removed from an input; on a rolled-back
    /// feature that removal fails with 3" — the modeled input path removes any in-range
    /// index and the restriction is UNCERTAIN SM-23.
    pub fn delete_definition(&mut self, index: usize) -> bool {
        if index >= self.edge_definitions.len() {
            return false;
        }
        self.edge_definitions.remove(index);
        true
    }

    /// `setDistanceExtent(distance)` (§6.5): sets extent = Distance; `distance` is the
    /// flange height, a length. Switches a ToObject extent back to Distance; what an
    /// already-Distance extent does is UNCERTAIN U-68 (modeled: it updates).
    pub fn set_distance_extent(&mut self, distance: ValueInput) -> bool {
        self.extent = FlangeExtentTypes::Distance;
        self.distance = Some(distance);
        self.to_entity = None;
        self.to_entity_offset = None;
        true
    }

    /// `setToObjectExtent(toEntity, offset)` (§6.5): sets extent = ToObject. `toEntity`
    /// must be one of: a planar BRepFace, a ConstructionPlane parallel to the edge, a
    /// BRepVertex or a ConstructionPoint. The kind check uses the verified literal; the
    /// planarity/parallelism geometry checks are UNCERTAIN SM-20 (measured: an edge target
    /// with offset −1 fails at set time with code 3, the XY construction plane succeeds,
    /// and a two-edge input accepts plane + −1 at set time). `offset` is a length: positive
    /// makes the flange longer, 0 ends it exactly at the entity. Valid only for a single
    /// edge — the modeled rejection is at `add` (UNCERTAIN SM-20).
    pub fn set_to_object_extent(
        &mut self,
        to_entity: ExtentEntity,
        offset: ValueInput,
    ) -> Result<bool, SheetMetalError> {
        // The flange to-object list: a planar BRepFace, a ConstructionPlane parallel to
        // the edge, a BRepVertex or a ConstructionPoint. A ConstructionPoint has no
        // dedicated `ExtentEntity` variant (UNCERTAIN SM-20); planarity/parallelism are
        // not checkable here (UNCERTAIN SM-20).
        if !matches!(
            to_entity,
            ExtentEntity::ConstructionPlane | ExtentEntity::BRepFace | ExtentEntity::BRepVertex
        ) {
            return Err(SheetMetalError::BadApi(
                "setToObjectExtent: toEntity must be a planar BRepFace, a ConstructionPlane, \
                 a BRepVertex or a ConstructionPoint",
            ));
        }
        self.extent = FlangeExtentTypes::ToObject;
        self.distance = None;
        self.to_entity = Some(to_entity);
        self.to_entity_offset = Some(offset);
        Ok(true)
    }

    /// `angle` (§6.5): an angle; a real is in radians, a string is in degrees. Default
    /// 90°. The valid range is UNCERTAIN SM-6/U-28: the toolkit test (§6.11) accepts every
    /// angle except a full fold-back.
    #[must_use]
    pub fn angle(&self) -> &ValueInput {
        &self.angle
    }

    /// The `angle` setter (§6.5): stores the value; the range test runs at compute/add.
    pub fn set_angle(&mut self, angle: ValueInput) -> bool {
        self.angle = angle;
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

    /// `bendPositionType` (§6.5): default StartEdge. U-29 resolved for the input: the raw
    /// setter accepts every value 0..4 (Legacy included) and rejects anything else with
    /// BadApiCallError (code 3); the enum below covers exactly the accepted range, so the
    /// rejection path is not representable (UNCERTAIN SM-24).
    #[must_use]
    pub const fn bend_position_type(&self) -> BendPositionTypes {
        self.bend_position
    }

    /// The `bendPositionType` setter (§6.5, U-29).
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
    pub const fn to_entity(&self) -> Option<ExtentEntity> {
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
}

// ---------------------------------------------------------------------------
// §6.6 FlangeFeature (created feature record)
// ---------------------------------------------------------------------------

/// §6.6 FlangeFeature: the created feature record. It keeps its identity and its timeline
/// position across `changeFlangeType` (expected, not stated). The snapshot is the input as
/// added; Fusion's ModelParameters are not modeled (U-4, U-30 — UNCERTAIN SM-21).
#[derive(Clone, Debug)]
pub struct FlangeFeature {
    id: FlangeId,
    name: String,
    kind: FlangeFeatureDefinitionTypes,
    input: FlangeFeatureInput,
}

impl FlangeFeature {
    /// The flange identity.
    #[must_use]
    pub const fn id(&self) -> FlangeId {
        self.id
    }

    /// The feature name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `definitionType` (§6.6): Edge, Base or Contour.
    #[must_use]
    pub const fn definition_type(&self) -> FlangeFeatureDefinitionTypes {
        self.kind
    }

    /// `definition` (§6.6): the input snapshot this feature was created from; cast it to
    /// the matching subclass.
    #[must_use]
    pub fn input(&self) -> &FlangeFeatureInput {
        &self.input
    }
}

// ---------------------------------------------------------------------------
// §6.11 flange-angle test and contour profile validation
// ---------------------------------------------------------------------------

/// §6.11 the flange-angle test outcome (`ST::SimpleFlangeOptions::validate_inputs`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FlangeAngleOutcome {
    /// The angle passes: the toolkit accepts every angle whose magnitude differs from π
    /// by at least ε.
    Accepted,
    /// A full fold-back allowed only when the height datum is the toolkit's value 3 and
    /// the bend position is 3 or 4; it is then checked as an open hem whose gap is twice
    /// the bend radius (§8.5).
    FoldBackOpenHem {
        /// The open-hem gap: 2 × bend radius.
        gap: f64,
    },
    /// The fold-back is not allowed in this datum/position combination. Measured (§22.1):
    /// angle π fails add with code 3 `SM_COMPUTE_FLANGE_PROFILE`.
    Rejected,
}

/// The toolkit flange-angle test (§6.11).
///
/// `height_datum_toolkit` and `bend_position` are the raw toolkit values. The API
/// height-datum enum tops at 2 and the toolkit's value 3 is not API-reachable, so a full
/// fold-back is always rejected through the API (matches the measured π failure). ε is
/// the kernel [`resabs`].
#[must_use]
pub fn flange_angle_outcome(
    angle: f64,
    height_datum_toolkit: i32,
    bend_position: i32,
    bend_radius: f64,
) -> FlangeAngleOutcome {
    let eps = resabs();
    if (angle.abs() - std::f64::consts::PI).abs() >= eps {
        return FlangeAngleOutcome::Accepted;
    }
    // Full fold-back: only toolkit height datum 3 with bend position 3 or 4, then the
    // open-hem check with gap = 2 × bend radius.
    if height_datum_toolkit == 3 && (bend_position == 3 || bend_position == 4) {
        return FlangeAngleOutcome::FoldBackOpenHem {
            gap: 2.0 * bend_radius,
        };
    }
    FlangeAngleOutcome::Rejected
}

/// §6.11 step 1: the multi-edge contour-join pre-check. When the flange runs along more
/// than one edge, the profile must suit a multi-edge contour join
/// (`isValidContourForMultiEdgeCFJoin`); the profile-side verdict is geometry and not
/// modeled (UNCERTAIN SM-23), so `profile_suits` is the caller's answer.
#[must_use]
pub fn contour_multiedge_check(edge_count: usize, profile_suits: bool) -> Option<&'static str> {
    if edge_count > 1 && !profile_suits {
        Some(failure::CFLANGE_INVALID_CURVE_FOR_MULTIEDGE_CFJOIN)
    } else {
        None
    }
}

/// §6.11 step 2: the toolkit finding code → failure identifier mapping (toolkit codes 40,
/// 38, 39, 36). The geometry tests behind the codes are not modeled (UNCERTAIN SM-23).
#[must_use]
pub const fn contour_toolkit_finding(code: i32) -> Option<&'static str> {
    match code {
        40 => Some(failure::CFLANGE_CLOSE_LOOP),
        38 => Some(failure::CFLANGE_CURVE_RADIUS_TOO_SMALL),
        39 => Some(failure::CFLANGE_INVALID_GEOM),
        36 => Some(failure::CFLANGE_CURVE_NOT_TANGENT),
        _ => None,
    }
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

/// §6.10 `Na::EdgeFlangeComputeUtil::validateRuleOverrides`: the fixed-order checks over
/// the effective values (all lengths internal cm; the first failing check ends
/// validation). Returns the first failing failure identifier, or `None` when all pass.
#[must_use]
pub fn validate_rule_overrides(values: &EffectiveRuleValues) -> Option<&'static str> {
    // 1. Bend radius must be ≥ 0.001 cm (0.01 mm); zero is rejected.
    if values.bend_radius < 0.001 {
        return Some(failure::INVALID_BEND_RADIUS);
    }
    // 2. Shape not Tear: relief width ≥ 1e-5 cm and depth ≥ 0. With Tear, neither is
    //    checked.
    if values.relief_shape != BendReliefShapes::Tear {
        if values.relief_width < 1e-5 {
            return Some(failure::INVALID_BENDRELIEF_WIDTH);
        }
        if values.relief_depth < 0.0 {
            return Some(failure::INVALID_BENDRELIEF_DEPTH);
        }
    }
    // 3. Relief remnant must be ≥ 0.
    if values.relief_remnant < 0.0 {
        return Some(failure::INVALID_BENDRELIEF_REMNANT);
    }
    // 4. Round relief: depth ≥ 0.5 × width.
    if values.relief_shape == BendReliefShapes::Round
        && values.relief_depth < 0.5 * values.relief_width
    {
        return Some(failure::INVALID_ROUND_BENDRELIEF_DEPTH);
    }
    // 5. Two-bend corner relief: Round or Square size ≥ 1e-5 cm. Placement is not checked
    //    here.
    if matches!(
        values.two_bend_shape,
        TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
    ) && values.two_bend_size < 1e-5
    {
        return Some(failure::INVALID_CORNERRELIEF_SIZE);
    }
    // 6. Three-bend corner relief: RoundWithRadius radius ≥ 1e-5 cm.
    if values.three_bend_shape == ThreeBendReliefShapes::RoundWithRadius
        && values.three_bend_radius < 1e-5
    {
        return Some(failure::INVALID_3BENDCORNERRELIEF_RADIUS);
    }
    None
}

// ---------------------------------------------------------------------------
// §6.1 FlangeFeatures (collection)
// ---------------------------------------------------------------------------

/// The default name of each flange kind (§22.1 measured: the first edge flange is
/// `EdgeFlange`; the naming counter beyond that is UNCERTAIN SM-21).
fn kind_base_name(kind: FlangeFeatureDefinitionTypes) -> &'static str {
    match kind {
        FlangeFeatureDefinitionTypes::Base => "BaseFlange",
        FlangeFeatureDefinitionTypes::Contour => "ContourFlange",
        FlangeFeatureDefinitionTypes::Edge => "EdgeFlange",
        FlangeFeatureDefinitionTypes::Undefined => "Flange",
    }
}

/// The modeled name of the nth flange of a kind: the plain name for the first, the base
/// name plus the counter for the rest (measured `EdgeFlange`, then `BaseFlange2` after a
/// type change — the exact counter semantics are UNCERTAIN SM-21).
fn kind_name(kind: FlangeFeatureDefinitionTypes, count: u32) -> String {
    let base = kind_base_name(kind);
    if count <= 1 {
        base.to_owned()
    } else {
        format!("{base}{count}")
    }
}

/// The add-time angle test for an edge flange input (§6.11, §22.1 measured: angle π fails
/// add with code 3 `SM_COMPUTE_FLANGE_PROFILE`). An unevaluable `angle` expression passes
/// (the evaluate path has no scope here; UNCERTAIN SM-6).
fn edge_angle_check(input: &EdgeFlangeInput) -> Result<(), SheetMetalError> {
    let ValueInput::Real(angle) = input.angle() else {
        return Ok(());
    };
    match flange_angle_outcome(
        *angle,
        input.height_datum_type() as i32,
        input.bend_position_type() as i32,
        0.0,
    ) {
        FlangeAngleOutcome::Accepted | FlangeAngleOutcome::FoldBackOpenHem { .. } => Ok(()),
        FlangeAngleOutcome::Rejected => {
            Err(SheetMetalError::BadApi(failure::SM_COMPUTE_FLANGE_PROFILE))
        }
    }
}

/// The edge-input add-time validation (§6.1 factory note, §6.9 U-31, §22.1 measurements).
/// The order below is the modeled one: the empty-edge and duplicate checks first, then the
/// extent gates, then the width checks; the measured duplicate failure is at add (both
/// orientations).
fn validate_edge_input(input: &EdgeFlangeInput) -> Result<(), SheetMetalError> {
    // The factory accepts an empty edge array; add needs at least one.
    if input.edge_definitions().is_empty() {
        return Err(SheetMetalError::BadApi("at least one edge must be defined"));
    }
    // Duplicate edges survive input creation and fail at add (U-31; §22.1 measured).
    let mut seen: Vec<EdgeId> = Vec::with_capacity(input.edge_definitions().len());
    for def in input.edge_definitions() {
        if seen.contains(&def.edge()) {
            return Err(SheetMetalError::BadApi(
                "duplicate edge in flange edge definitions",
            ));
        }
        seen.push(def.edge());
    }
    // The extent gates (verified literals, leading spaces verbatim).
    match input.extent_type() {
        FlangeExtentTypes::Distance => {
            if input.distance().is_none() {
                return Err(SheetMetalError::BadApi(
                    " call setDistanceExtent() before add()",
                ));
            }
        }
        FlangeExtentTypes::ToObject => {
            if input.to_entity().is_none() {
                return Err(SheetMetalError::BadApi(
                    " call setToObjectExtent() before add()",
                ));
            }
            if input.edge_definitions().len() > 1 {
                return Err(SheetMetalError::BadApi(
                    "a to-object extent supports only a single edge definition",
                ));
            }
        }
    }
    // The width checks (§6.9): set/positive are representable; the geometry-dependent
    // literals ("... exceeds edge length", "failed to resolve the end vertices ...") are
    // UNCERTAIN SM-23.
    for def in input.edge_definitions() {
        match def.width_type() {
            FlangeWidthTypes::FullEdge => {}
            FlangeWidthTypes::Symmetric => {
                let Some(width) = def.width_value() else {
                    return Err(SheetMetalError::BadApi(
                        "width must be set for symmetric edge",
                    ));
                };
                if matches!(width, ValueInput::Real(value) if *value <= 0.0) {
                    return Err(SheetMetalError::BadApi("symmetric width must be positive"));
                }
            }
            FlangeWidthTypes::TwoSided => {
                let (Some(one), Some(two)) = (def.first_value(), def.second_value()) else {
                    return Err(SheetMetalError::BadApi(
                        "distances must be set for two-sided edge",
                    ));
                };
                for value in [one, two] {
                    if matches!(value, ValueInput::Real(number) if *number <= 0.0) {
                        return Err(SheetMetalError::BadApi("two-sided widths must be positive"));
                    }
                }
            }
            FlangeWidthTypes::TwoOffsets => {
                if def.first_value().is_none() || def.second_value().is_none() {
                    return Err(SheetMetalError::BadApi(
                        "offsets must be set for two-offsets edge",
                    ));
                }
            }
        }
    }
    Ok(())
}

/// §6.1 FlangeFeatures: the flange collection with the three factories and `add`.
///
/// The collection lists features in creation order (§22.1 measured); `itemByName` is an
/// exact match (measured: a lower-case lookup returns null).
#[derive(Clone, Debug, Default)]
pub struct FlangeFeatures {
    features: Vec<FlangeFeature>,
    /// The naming counter per definition kind (index = kind as usize; UNCERTAIN SM-21).
    kind_counts: [u32; 4],
}

impl FlangeFeatures {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§6.1).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.features.len()
    }

    /// `item` (§6.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&FlangeFeature> {
        self.features.get(index)
    }

    /// `itemByName` (§6.1): exact-name match, null when absent (§22.1 measured).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&FlangeFeature> {
        self.features.iter().find(|feature| feature.name == name)
    }

    /// `createBaseFlangeInput(profiles)` (§6.1): closed profiles in parallel planes.
    pub fn create_base_flange_input(
        &self,
        profiles: Vec<ProfileId>,
    ) -> Result<BaseFlangeInput, SheetMetalError> {
        BaseFlangeInput::new(profiles)
    }

    /// `createContourFlangeInput(profiles, distance)` (§6.1): open profiles in parallel
    /// planes; `distance` becomes the flange length for a one-sided extent.
    #[must_use]
    pub fn create_contour_flange_input(
        &self,
        profiles: Vec<ProfileId>,
        distance: ValueInput,
    ) -> ContourFlangeInput {
        ContourFlangeInput::new(profiles, distance)
    }

    /// `createEdgeFlangeInput(edges, distance)` (§6.1): straight outside edges of one
    /// sheet-metal body; an empty array is accepted, each given edge becomes a
    /// full-length definition, and `distance` may be null when a to-object extent will be
    /// set afterwards.
    #[must_use]
    pub fn create_edge_flange_input(
        &self,
        edges: Vec<EdgeId>,
        distance: Option<ValueInput>,
    ) -> EdgeFlangeInput {
        EdgeFlangeInput::new(edges, distance)
    }

    /// `add(input)` (§6.1): validates the input and records the feature; null on failure
    /// is this crate's `Err`, with the verified throw-site literal. The angle test of
    /// §6.11 runs at add for edge flanges (§22.1 measured the π failure at add).
    pub fn add(&mut self, input: FlangeFeatureInput) -> Result<FlangeFeature, SheetMetalError> {
        match &input {
            FlangeFeatureInput::Base(base) => {
                if base.profiles().is_empty() {
                    return Err(SheetMetalError::BadApi("base flange has no profiles"));
                }
            }
            FlangeFeatureInput::Contour(contour) => {
                // "distance must be set": the factory always sets a one-sided distance,
                // so the literal cannot fire on the modeled surface (UNCERTAIN SM-24).
                let override_ = contour.bend_radius_override();
                if override_.is_overridden() {
                    match override_.bend_radius_value() {
                        None => {
                            return Err(SheetMetalError::BadApi(
                                "The bend radius override requires a bend radius value",
                            ));
                        }
                        Some(ValueInput::Real(radius)) if *radius <= 0.0 => {
                            return Err(SheetMetalError::BadApi(
                                "bendRadiusOverride must be greater than zero",
                            ));
                        }
                        Some(_) => {}
                    }
                }
            }
            FlangeFeatureInput::Edge(edge) => {
                validate_edge_input(edge)?;
                edge_angle_check(edge)?;
            }
        }
        let kind = input.definition_type();
        let index = kind as usize;
        self.kind_counts[index] += 1;
        let count = self.kind_counts[index];
        let feature = FlangeFeature {
            id: FlangeId::new(self.features.len() as u32),
            name: kind_name(kind, count),
            kind,
            input,
        };
        self.features.push(feature.clone());
        Ok(feature)
    }

    /// §6.6 `changeFlangeType(input)`: replaces this flange's type and all its settings
    /// with the given input, then recomputes. Build the input with the
    /// `create*Input` factories. The feature keeps its identity and its timeline position
    /// (expected, not stated).
    ///
    /// Measured (§22.1): edge→base returns true, the type reads 2, the name becomes
    /// `BaseFlange2` and the old distance/angle parameters are gone. The parameter fate,
    /// body tokens and downstream references are UNCERTAIN SM-21 (U-30); the crate has no
    /// ModelParameters to delete. The `"Unsupported flange type"` and
    /// `"input must be created by calling ..."` literals cannot fire on the closed
    /// [`FlangeFeatureInput`] enum (UNCERTAIN SM-24).
    pub fn change_flange_type(
        &mut self,
        id: FlangeId,
        input: FlangeFeatureInput,
    ) -> Result<bool, SheetMetalError> {
        let feature = self
            .features
            .iter_mut()
            .find(|feature| feature.id == id)
            .ok_or(SheetMetalError::Deleted)?;
        feature.kind = input.definition_type();
        feature.input = input;
        // Re-name through the target kind's counter (measured `BaseFlange2`; the exact
        // semantics are UNCERTAIN SM-21).
        let index = feature.kind as usize;
        self.kind_counts[index] += 1;
        let count = self.kind_counts[index];
        feature.name = kind_name(feature.kind, count);
        Ok(true)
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

    /// Real profile ids through `Component::add_profile` (ProfileId has no public
    /// constructor outside `cw-features`).
    fn profile_ids(count: usize) -> Vec<ProfileId> {
        let mut component = Component::new();
        (0..count)
            .map(|_| {
                component.add_profile(ProfileGeometry {
                    normal: Vector3::new(0.0, 0.0, 1.0),
                    origin: Point3::ORIGIN,
                    shape: ProfileShape::Circle {
                        center: Point3::ORIGIN,
                        radius: 1.0,
                    },
                })
            })
            .collect()
    }

    fn edge_input() -> EdgeFlangeInput {
        EdgeFlangeInput::new(vec![EdgeId::new(0)], Some(ValueInput::Real(2.0)))
    }

    #[test]
    fn edge_input_defaults() {
        // §6.1 defaults.
        let input = EdgeFlangeInput::new(vec![], None);
        assert_eq!(input.extent_type(), FlangeExtentTypes::Distance);
        assert_eq!(
            input.angle(),
            &ValueInput::Real(std::f64::consts::FRAC_PI_2)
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
        let input = EdgeFlangeInput::new(vec![EdgeId::new(3), EdgeId::new(7)], None);
        assert_eq!(input.edge_definitions().len(), 2);
        assert_eq!(
            input.edge_definitions()[0].width_type(),
            FlangeWidthTypes::FullEdge
        );
        assert_eq!(input.edge_definitions()[1].edge(), EdgeId::new(7));
        assert!(input.edge_definitions()[0].is_temporary());
    }

    #[test]
    fn contour_direction_methods_switch_mode() {
        // §6.4: the three set methods change direction; distanceTwo reads only in
        // TwoSides mode (U-27).
        let mut input = ContourFlangeInput::new(vec![], ValueInput::Real(1.0));
        assert_eq!(input.direction(), FlangeDirections::OneSide);
        // The distanceTwo setter throws in a non-TwoSides mode; nothing changes.
        let err = input
            .set_distance_two(Some(ValueInput::Real(2.0)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            err.message(),
            "distanceTwo only applies to a two-sided direction — call setTwoSidesDirection() first"
        );
        input.set_two_sides_direction(ValueInput::Real(1.0), ValueInput::Real(2.0));
        assert_eq!(input.direction(), FlangeDirections::TwoSides);
        assert_eq!(input.distance_two(), Some(&ValueInput::Real(2.0)));
        input.set_symmetric_direction(ValueInput::Real(-3.0));
        assert_eq!(input.direction(), FlangeDirections::Symmetric);
        assert!(input.distance_two().is_none());
        // Null in TwoSides mode is rejected (code 3) with the input body's own literal.
        input.set_two_sides_direction(ValueInput::Real(1.0), ValueInput::Real(2.0));
        let err = input.set_distance_two(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "distanceTwo must not be null");
    }

    #[test]
    fn contour_bend_radius_override_gates_at_add() {
        // §6.4/§5.6: the contour input supports only the bend-radius override; the add
        // literals are the verified ones.
        let mut features = FlangeFeatures::new();
        let mut input = features.create_contour_flange_input(vec![], ValueInput::Real(1.0));
        input
            .bend_radius_override_mut()
            .set_override(Some(ValueInput::Real(0.5)));
        let feature = features.add(FlangeFeatureInput::Contour(input)).unwrap();
        assert_eq!(
            feature.definition_type(),
            FlangeFeatureDefinitionTypes::Contour
        );

        // Overridden without a value.
        let mut input = features.create_contour_flange_input(vec![], ValueInput::Real(1.0));
        input
            .bend_radius_override_mut()
            .set_override(Some(ValueInput::Real(0.0)));
        // Zero: not greater than zero.
        let err = features
            .add(FlangeFeatureInput::Contour(input))
            .unwrap_err();
        assert_eq!(
            err.message(),
            "bendRadiusOverride must be greater than zero"
        );
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn operation_setters_reject_join_cut_intersect() {
        // §6.3/§6.4, §1.10: the verified literals.
        let mut base = BaseFlangeInput::new(profile_ids(1)).unwrap();
        let err = base.set_operation(FeatureOperations::Cut).unwrap_err();
        assert_eq!(
            err.message(),
            "Only NewBodyFeatureOperation and NewComponentFeatureOperation are supported \
             for base flange"
        );
        assert!(base.set_operation(FeatureOperations::NewComponent).unwrap());
        assert_eq!(base.operation(), FeatureOperations::NewComponent);

        let mut contour = ContourFlangeInput::new(vec![], ValueInput::Real(1.0));
        let err = contour.set_operation(FeatureOperations::Join).unwrap_err();
        assert_eq!(
            err.message(),
            "Only NewBodyFeatureOperation and NewComponentFeatureOperation are supported \
             for contour flange"
        );
    }

    #[test]
    fn edge_add_rejects_missing_extent_and_duplicates() {
        // §6.1/§6.9, U-31, §22.1: the add-time gates with the verified literals.
        let mut features = FlangeFeatures::new();

        // No edges at all.
        let err = features
            .add(FlangeFeatureInput::Edge(EdgeFlangeInput::new(
                vec![],
                Some(ValueInput::Real(2.0)),
            )))
            .unwrap_err();
        assert_eq!(err.message(), "at least one edge must be defined");

        // Distance extent without a distance.
        let no_distance = EdgeFlangeInput::new(vec![EdgeId::new(0)], None);
        let err = features
            .add(FlangeFeatureInput::Edge(no_distance))
            .unwrap_err();
        assert_eq!(err.message(), " call setDistanceExtent() before add()");

        // Duplicate edges (measured: both orientations fail at add, code 3).
        let dup = EdgeFlangeInput::new(
            vec![EdgeId::new(5), EdgeId::new(5)],
            Some(ValueInput::Real(2.0)),
        );
        let err = features.add(FlangeFeatureInput::Edge(dup)).unwrap_err();
        assert_eq!(err.message(), "duplicate edge in flange edge definitions");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // To-object extent without setToObjectExtent.
        let mut to_object = EdgeFlangeInput::new(vec![EdgeId::new(0)], None);
        to_object
            .set_to_object_extent(ExtentEntity::ConstructionPlane, ValueInput::Real(-1.0))
            .unwrap();
        let mut two_edges = to_object.clone();
        let _ = two_edges.add_full_length_edge(EdgeId::new(1));
        let err = features
            .add(FlangeFeatureInput::Edge(two_edges))
            .unwrap_err();
        assert_eq!(
            err.message(),
            "a to-object extent supports only a single edge definition"
        );
    }

    #[test]
    fn to_object_extent_kind_gate() {
        // §6.5: the verified kind literal; the accepted kinds pass the set (planarity is
        // UNCERTAIN SM-20).
        let mut input = edge_input();
        let err = input
            .set_to_object_extent(ExtentEntity::BRepBody, ValueInput::Real(-1.0))
            .unwrap_err();
        assert_eq!(
            err.message(),
            "setToObjectExtent: toEntity must be a planar BRepFace, a ConstructionPlane, \
             a BRepVertex or a ConstructionPoint"
        );
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(
            input
                .set_to_object_extent(ExtentEntity::ConstructionPlane, ValueInput::Real(-1.0))
                .unwrap()
        );
        assert_eq!(input.extent_type(), FlangeExtentTypes::ToObject);
        assert!(input.distance().is_none());
        assert_eq!(input.to_entity_offset(), Some(&ValueInput::Real(-1.0)));
    }

    #[test]
    fn width_set_and_positive_checks() {
        // §6.9: the representable width literals.
        let mut features = FlangeFeatures::new();
        let mut input = EdgeFlangeInput::new(vec![EdgeId::new(0)], Some(ValueInput::Real(2.0)));
        let _ = input.add_symmetric_edge(EdgeId::new(1), ValueInput::Real(-1.0));
        let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
        assert_eq!(err.message(), "symmetric width must be positive");

        let mut input = EdgeFlangeInput::new(vec![EdgeId::new(0)], Some(ValueInput::Real(2.0)));
        let index =
            input.add_two_sided_edge(EdgeId::new(1), ValueInput::Real(1.0), ValueInput::Real(0.0));
        let _ = index;
        let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
        assert_eq!(err.message(), "two-sided widths must be positive");
    }

    #[test]
    fn angle_pi_fails_add_with_the_measured_failure() {
        // §6.11, §22.1 measured: angle π fails add with code 3 SM_COMPUTE_FLANGE_PROFILE;
        // the next success reuses the failed feature's number (UNCERTAIN SM-21).
        let mut features = FlangeFeatures::new();
        let mut input = edge_input();
        input.set_angle(ValueInput::Real(std::f64::consts::PI));
        let err = features.add(FlangeFeatureInput::Edge(input)).unwrap_err();
        assert_eq!(err.message(), "SM_COMPUTE_FLANGE_PROFILE");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(features.count(), 0);

        // Angles 0, 1e-8, 0.001, −0.5, 4 and 6.29 all pass (§22.1 measured).
        for angle in [0.0, 1e-8, 0.001, -0.5, 4.0, 6.29] {
            let mut input = edge_input();
            input.set_angle(ValueInput::Real(angle));
            assert!(features.add(FlangeFeatureInput::Edge(input)).is_ok());
        }
    }

    #[test]
    fn angle_toolkit_test_boundaries() {
        // §6.11: accepted ⇔ | |angle| − π | ≥ ε; the fold-back branch needs toolkit height
        // datum 3 (not API-reachable) with bend position 3 or 4.
        let eps = resabs();
        assert_eq!(
            flange_angle_outcome(std::f64::consts::PI, 1, 3, 0.5),
            FlangeAngleOutcome::Rejected
        );
        assert_eq!(
            flange_angle_outcome(-std::f64::consts::PI, 1, 4, 0.5),
            FlangeAngleOutcome::Rejected
        );
        assert_eq!(
            flange_angle_outcome(std::f64::consts::PI, 3, 3, 0.5),
            FlangeAngleOutcome::FoldBackOpenHem { gap: 1.0 }
        );
        assert_eq!(
            flange_angle_outcome(std::f64::consts::PI, 3, 4, 0.25),
            FlangeAngleOutcome::FoldBackOpenHem { gap: 0.5 }
        );
        assert_eq!(
            flange_angle_outcome(std::f64::consts::PI - eps / 2.0, 1, 0, 0.0),
            FlangeAngleOutcome::Rejected
        );
        assert_eq!(
            flange_angle_outcome(std::f64::consts::PI - eps, 1, 0, 0.0),
            FlangeAngleOutcome::Accepted
        );
        assert_eq!(
            flange_angle_outcome(0.0, 1, 0, 0.0),
            FlangeAngleOutcome::Accepted
        );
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
            Some(failure::INVALID_BEND_RADIUS)
        );

        values.bend_radius = 0.002;
        values.relief_shape = BendReliefShapes::Straight;
        values.relief_width = 0.0;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::INVALID_BENDRELIEF_WIDTH)
        );

        values.relief_width = 1e-4;
        values.relief_depth = -0.1;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::INVALID_BENDRELIEF_DEPTH)
        );

        values.relief_depth = 0.0;
        values.relief_remnant = -1e-6;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::INVALID_BENDRELIEF_REMNANT)
        );

        values.relief_remnant = 0.0;
        values.relief_shape = BendReliefShapes::Round;
        values.relief_width = 0.01;
        values.relief_depth = 0.004;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::INVALID_ROUND_BENDRELIEF_DEPTH)
        );

        values.relief_depth = 0.005;
        values.two_bend_shape = TwoBendReliefShapes::Square;
        values.two_bend_size = 0.0;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::INVALID_CORNERRELIEF_SIZE)
        );

        values.two_bend_size = 1e-4;
        values.three_bend_shape = ThreeBendReliefShapes::RoundWithRadius;
        values.three_bend_radius = 0.0;
        assert_eq!(
            validate_rule_overrides(&values),
            Some(failure::INVALID_3BENDCORNERRELIEF_RADIUS)
        );

        values.three_bend_radius = 1e-4;
        assert_eq!(validate_rule_overrides(&values), None);
    }

    #[test]
    fn contour_toolkit_finding_mapping() {
        // §6.11: toolkit codes 40/38/39/36 map onto the failure identifiers.
        assert_eq!(
            contour_toolkit_finding(40),
            Some(failure::CFLANGE_CLOSE_LOOP)
        );
        assert_eq!(
            contour_toolkit_finding(38),
            Some(failure::CFLANGE_CURVE_RADIUS_TOO_SMALL)
        );
        assert_eq!(
            contour_toolkit_finding(39),
            Some(failure::CFLANGE_INVALID_GEOM)
        );
        assert_eq!(
            contour_toolkit_finding(36),
            Some(failure::CFLANGE_CURVE_NOT_TANGENT)
        );
        assert_eq!(contour_toolkit_finding(0), None);
        assert_eq!(
            contour_multiedge_check(2, false),
            Some(failure::CFLANGE_INVALID_CURVE_FOR_MULTIEDGE_CFJOIN)
        );
        assert_eq!(contour_multiedge_check(1, false), None);
        assert_eq!(contour_multiedge_check(2, true), None);
    }

    #[test]
    fn collection_order_and_lookup() {
        // §22.1 measured: the collection lists features in creation order; a lower-case
        // itemByName lookup returns null.
        let mut features = FlangeFeatures::new();
        let base = features
            .add(FlangeFeatureInput::Base(
                BaseFlangeInput::new(profile_ids(1)).unwrap(),
            ))
            .unwrap();
        assert_eq!(base.name(), "BaseFlange");
        let edge = features
            .add(FlangeFeatureInput::Edge(edge_input()))
            .unwrap();
        assert_eq!(edge.name(), "EdgeFlange");
        assert_eq!(features.count(), 2);
        assert_eq!(features.item(0).unwrap().id(), base.id());
        assert_eq!(features.item(1).unwrap().id(), edge.id());
        assert!(features.item(2).is_none());
        assert!(features.item_by_name("BaseFlange").is_some());
        assert!(features.item_by_name("baseflange").is_none());
    }

    #[test]
    fn edge_definition_dual_accessors() {
        // §6.9/§1.6: the input context reads the xxxValue side; the modeled feature-side
        // setter literals are UNCERTAIN SM-23.
        let mut input = EdgeFlangeInput::new(vec![], Some(ValueInput::Real(2.0)));
        let _ = input.add_symmetric_edge(EdgeId::new(0), ValueInput::Real(1.5));
        let def = &input.edge_definitions()[0];
        assert_eq!(def.width_value(), Some(&ValueInput::Real(1.5)));
        assert_eq!(def.value(), Some(&ValueInput::Real(1.5)));

        let mut def = def.clone();
        // Simulate the feature context: temporary = false.
        def.temporary = false;
        assert!(def.width_value().is_none());
        let err = def.set_width_value(ValueInput::Real(2.0)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), WIDTH_VALUE_MSG);
    }
}
