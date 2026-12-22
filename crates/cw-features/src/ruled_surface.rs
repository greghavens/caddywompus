//! `ruled_surface.rs`: the ruled-surface family (M-Z §9.5).
//!
//! `RuledSurfaceFeatures` / `RuledSurfaceFeature` / `RuledSurfaceFeatureInput`
//! and the two enums `RuledSurfaceTypes` (Tangent=0, Normal=1, Direction=2)
//! and `RuledSurfaceCornerTypes` (Rounded=0, Mitered=1). The settled
//! contracts:
//!
//! - `createInput(profile, distance, angle, ruledSurfaceType, direction =
//!   null)` builds a fresh input and then runs the `profile`, `distance`,
//!   `angle`, `ruledSurfaceType` and (when a direction is given) `direction`
//!   setters **in that order**. A setter that reports failure by returning
//!   false makes `createInput` fail with code **2**; a setter that raises its
//!   own error (code 3 for a null argument, an enum out of range) passes that
//!   error through (the §1.2 rule keeps the code-3 record).
//! - Input defaults: `alternateFace` false, `operation`
//!   `NewBodyFeatureOperation`, `cornerType` Rounded; `createInput` does not
//!   change the operation. `operation` accepts only NewBody (3) and
//!   NewComponent (4): 0, 1 and 2 fail at assignment with code 3. It lives on
//!   the input only; the feature does not expose it.
//! - Setting `direction` forces the type to `DirectionRuledSurfaceType`; the
//!   `direction` getter reads null whenever the type is not Direction. The
//!   accepted direction entities are a construction axis or a straight edge
//!   (the direction is the line) and a construction plane or a flat face (the
//!   direction is the plane normal, negated when its dot product with the
//!   reference vector is not positive).
//! - `alternateFace` picks the other face of an edge that touches two faces
//!   as the angle reference. The faces of an edge are read in kernel order:
//!   for an ordinary pair of co-edges the partner co-edge's face comes first
//!   when the edge's initial co-edge is reversed, the initial co-edge's face
//!   first otherwise. Without the flag the first face is the reference; with
//!   it the second, when there is one.
//! - The feature's `profile`, `ruledSurfaceType`, `direction`,
//!   `alternateFace` and `cornerType` setters run the roll-back gate (§21.1d);
//!   `distance` and `angle` are `ModelParameter`s (roles `ruledDistance`,
//!   `ruledAngle`).
//!   Direct designs have a direct branch: the feature gets no timeline node,
//!   no stored state and no parameters (§1.8).
//! - Fixture (§22.1 items 46/49): the free edge x = −2 of the square patch
//!   [−2,2]², tangent rule, distance 1, angle 0, NewBody gives one coplanar
//!   strip x = −3…−2 of area 4; NewComponent gives the same strip and one new
//!   occurrence of the new component.
//!
//! The compute ([`compute_ruled_surface`]) builds one strip per profile
//! edge, ruled over the signed distance. Tangent rulings are
//! cos a·T + sin a·N (T the outward in-face direction, N the face normal);
//! Normal rulings sin a·T + cos a·N; Direction rulings cos a·v + sin a·(t × v)
//! with the wire first oriented against v (its sampled area about the centre
//! of its bounding box not pointing against v; a wire without area starting
//! at the end nearer the box's minimum corner). A sketch profile reaches the
//! build as a bare wire, so only the Direction rule can rule it. `add` runs
//! the build: a failed build fails it with code 3. A Direction rule without an entity takes the sketch plane normal
//! turned to non-negative Z (+Z for a chain without area). A straight edge
//! gives a planar strip; a circular edge on a planar face an annulus piece,
//! a cylinder or a cone. Where consecutive strips leave a gap a rounded
//! corner adds a three-edged fill (a flat sector between the two rulings, or
//! a piece of the cone about v for an angled Direction rule); a mitered
//! corner drops the fill, so the strips touch at the vertex only.
//! Overlapping strips are trimmed against each other in both modes.

use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, EdgeId, FaceId, Topology};

use crate::assembly::OccurrenceId;
use crate::brep_build::BodyBuilder;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
use crate::extrude::{FeatureOperations, ProfileId, ProfileShape, value_text};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::{ModelParameter, ParamId};
use crate::polyhedral::{POINT_TOL, newell, same_point, signed_area};
use crate::sketch_driven::SketchDrivenState;
use crate::sweep::ConstructionAxisId;

// ---------------------------------------------------------------------------
// The enums (M-Z §2, §9.5)
// ---------------------------------------------------------------------------

/// `RuledSurfaceTypes` (M-Z §2): how the ruling direction is chosen.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum RuledSurfaceTypes {
    /// Tangent to the reference face, away from it.
    #[default]
    TangentRuledSurfaceType = 0,
    /// Along the reference face's normal.
    NormalRuledSurfaceType = 1,
    /// Along a given direction entity.
    DirectionRuledSurfaceType = 2,
}

impl RuledSurfaceTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::TangentRuledSurfaceType),
            1 => Some(Self::NormalRuledSurfaceType),
            2 => Some(Self::DirectionRuledSurfaceType),
            _ => None,
        }
    }
}

/// `RuledSurfaceCornerTypes` (M-Z §2): how the corners between strips are
/// closed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum RuledSurfaceCornerTypes {
    /// A circular fill about the corner vertex (the input default).
    #[default]
    RoundedRuledSurfaceCornerType = 0,
    /// The strips extend until they meet.
    MiteredRuledSurfaceCornerType = 1,
}

impl RuledSurfaceCornerTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::RoundedRuledSurfaceCornerType),
            1 => Some(Self::MiteredRuledSurfaceCornerType),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// The entities (M-Z §9.5)
// ---------------------------------------------------------------------------

/// A BRep edge of a registered body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BRepEdgeRef {
    /// The owning body.
    pub body: BodyId,
    /// The edge in the body's topology.
    pub edge: EdgeId,
}

/// The ruled-surface profile (M-Z §9.5): a sketch profile or a profile made
/// from BRep edges (`Component.createBRepEdgeProfile`).
#[derive(Clone, Debug, PartialEq)]
pub enum RuledSurfaceProfile {
    /// A sketch profile (its geometry lives in the component's profile table).
    Sketch(ProfileId),
    /// A chain of BRep edges, in chain order.
    Edges(Vec<BRepEdgeRef>),
}

/// The direction entity (M-Z §9.5).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RuledSurfaceDirection {
    /// A construction axis and the direction of its line.
    ConstructionAxis {
        /// The axis handle.
        axis: ConstructionAxisId,
        /// The direction of the axis line.
        direction: Vector3,
    },
    /// A straight BRep edge: the direction is the line.
    BRepEdge(BRepEdgeRef),
    /// A construction plane and its normal.
    ConstructionPlane {
        /// The plane handle.
        plane: PlaneId,
        /// The plane normal.
        normal: Vector3,
    },
    /// A flat BRep face: the direction is its normal.
    BRepFace {
        /// The owning body.
        body: BodyId,
        /// The face.
        face: FaceId,
    },
}

/// The direction of a direction entity, and whether it came from a plane
/// (a plane normal is sign-normalised against the reference vector).
fn direction_vector(
    comp: &Component,
    direction: &RuledSurfaceDirection,
) -> Option<(Vector3, bool)> {
    match *direction {
        RuledSurfaceDirection::ConstructionAxis { direction, .. } => {
            Some((direction.try_normalized()?, false))
        }
        RuledSurfaceDirection::ConstructionPlane { normal, .. } => {
            Some((normal.try_normalized()?, true))
        }
        RuledSurfaceDirection::BRepEdge(edge) => {
            let (a, b) = straight_edge(comp, edge)?;
            Some(((b - a).try_normalized()?, false))
        }
        RuledSurfaceDirection::BRepFace { body, face } => {
            let topo = comp.body_geometry(body)?.topology();
            let loops = crate::polyhedral::face_loops(topo, face)?;
            let normal = newell(loops.first()?).try_normalized()?;
            Some((normal, true))
        }
    }
}

/// The end points of a straight edge of a registered body.
fn straight_edge(comp: &Component, edge: BRepEdgeRef) -> Option<(Point3, Point3)> {
    let topo = comp.body_geometry(edge.body)?.topology();
    let e = topo.edge(edge.edge)?;
    if !matches!(e.curve, cw_geom::Curve3D::Line(_)) {
        return None;
    }
    Some((topo.vertex(e.start)?.point, topo.vertex(e.end)?.point))
}

/// The faces of an edge in kernel order (M-Z §9.5): for a pair of co-edges
/// the partner's face first when the initial co-edge is reversed, the
/// initial co-edge's face first otherwise.
pub(crate) fn ordered_edge_faces(topo: &Topology, edge: EdgeId) -> Vec<FaceId> {
    let coedges = topo.edge_coedges(edge);
    let face_of = |c: cw_topology::CoEdgeId| {
        let coedge = topo.coedge(c)?;
        Some(topo.loop_(coedge.in_loop)?.face)
    };
    let mut faces: Vec<FaceId> = coedges.iter().filter_map(|&c| face_of(c)).collect();
    if coedges.len() == 2 && faces.len() == 2 && topo.coedge(coedges[0]).is_some_and(|c| !c.forward)
    {
        faces.swap(0, 1);
    }
    faces
}

// ---------------------------------------------------------------------------
// The input (M-Z §9.5)
// ---------------------------------------------------------------------------

/// The `RuledSurfaceFeatureInput` request object (M-Z §9.5).
#[derive(Clone, Debug)]
pub struct RuledSurfaceFeatureInput {
    profile: Option<RuledSurfaceProfile>,
    distance: Option<ValueInput>,
    angle: Option<ValueInput>,
    ruled_surface_type: RuledSurfaceTypes,
    direction: Option<RuledSurfaceDirection>,
    alternate_face: bool,
    operation: FeatureOperations,
    corner_type: RuledSurfaceCornerTypes,
    target_base_feature: Option<FeatureId>,
    creation_occurrence: Option<OccurrenceId>,
}

impl Default for RuledSurfaceFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl RuledSurfaceFeatureInput {
    /// A fresh input: no profile, distance, angle or direction; type Tangent;
    /// `alternateFace` false, `operation` NewBody, `cornerType` Rounded (the
    /// constructor defaults, §9.5).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            profile: None,
            distance: None,
            angle: None,
            ruled_surface_type: RuledSurfaceTypes::TangentRuledSurfaceType,
            direction: None,
            alternate_face: false,
            operation: FeatureOperations::NewBodyFeatureOperation,
            corner_type: RuledSurfaceCornerTypes::RoundedRuledSurfaceCornerType,
            target_base_feature: None,
            creation_occurrence: None,
        }
    }

    /// `profile` (get).
    #[must_use]
    pub const fn profile(&self) -> Option<&RuledSurfaceProfile> {
        self.profile.as_ref()
    }

    /// `profile` (set): a null profile and an edge profile with no edges fail
    /// with code 3 (not a profile a ruled surface can use).
    ///
    /// # Errors
    /// Code 3 for a null profile or an edge profile with no edges.
    pub fn set_profile(
        &mut self,
        profile: Option<RuledSurfaceProfile>,
    ) -> Result<bool, FeatureError> {
        let Some(profile) = profile else {
            return Err(FeatureError::NullArgument("profile"));
        };
        if matches!(&profile, RuledSurfaceProfile::Edges(edges) if edges.is_empty()) {
            return Err(FeatureError::InvalidArgument("profile"));
        }
        self.profile = Some(profile);
        Ok(true)
    }

    /// `distance` (get): a ValueInput, cm for a real.
    #[must_use]
    pub const fn distance(&self) -> Option<&ValueInput> {
        self.distance.as_ref()
    }

    /// `distance` (set): only null is rejected (code 3, §24.7 general rule).
    ///
    /// # Errors
    /// Code 3 for a null distance.
    pub fn set_distance(&mut self, distance: Option<ValueInput>) -> Result<bool, FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.distance = Some(distance);
        Ok(true)
    }

    /// `angle` (get): a ValueInput, radians for a real.
    #[must_use]
    pub const fn angle(&self) -> Option<&ValueInput> {
        self.angle.as_ref()
    }

    /// `angle` (set): only null is rejected (code 3).
    ///
    /// # Errors
    /// Code 3 for a null angle.
    pub fn set_angle(&mut self, angle: Option<ValueInput>) -> Result<bool, FeatureError> {
        let Some(angle) = angle else {
            return Err(FeatureError::NullArgument("angle"));
        };
        self.angle = Some(angle);
        Ok(true)
    }

    /// `ruledSurfaceType` (get).
    #[must_use]
    pub const fn ruled_surface_type(&self) -> RuledSurfaceTypes {
        self.ruled_surface_type
    }

    /// `ruledSurfaceType` (set) from the raw API integer: outside 0..=2 fails
    /// with code 3 (the enum rule, §24.7).
    ///
    /// # Errors
    /// Code 3 for a value out of range.
    pub fn set_ruled_surface_type(&mut self, value: i32) -> Result<bool, FeatureError> {
        let Some(kind) = RuledSurfaceTypes::from_api_value(value) else {
            return Err(FeatureError::EnumOutOfRange("ruledSurfaceType"));
        };
        self.ruled_surface_type = kind;
        Ok(true)
    }

    /// `direction` (get): null whenever the type is not Direction (§9.5).
    #[must_use]
    pub fn direction(&self) -> Option<RuledSurfaceDirection> {
        if self.ruled_surface_type != RuledSurfaceTypes::DirectionRuledSurfaceType {
            return None;
        }
        self.direction
    }

    /// `direction` (set): a null entity fails with code 3. An entity that
    /// gives no direction — an edge that is not straight, a face that is not
    /// flat, an entity that does not resolve, a zero vector — reports
    /// failure (false) without an error. Success forces the type to
    /// `DirectionRuledSurfaceType` (§9.5).
    ///
    /// # Errors
    /// Code 3 for a null direction.
    pub fn set_direction(
        &mut self,
        comp: &Component,
        direction: Option<RuledSurfaceDirection>,
    ) -> Result<bool, FeatureError> {
        let Some(direction) = direction else {
            return Err(FeatureError::NullArgument("direction"));
        };
        if direction_vector(comp, &direction).is_none() {
            return Ok(false);
        }
        self.direction = Some(direction);
        self.ruled_surface_type = RuledSurfaceTypes::DirectionRuledSurfaceType;
        Ok(true)
    }

    /// `alternateFace` (get): false by default.
    #[must_use]
    pub const fn alternate_face(&self) -> bool {
        self.alternate_face
    }

    /// `alternateFace` (set).
    pub const fn set_alternate_face(&mut self, alternate: bool) {
        self.alternate_face = alternate;
    }

    /// `operation` (get): NewBody by default.
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// `operation` (set) from the raw API integer: only NewBody (3) and
    /// NewComponent (4) are accepted; 0, 1, 2 and out-of-range values fail
    /// with code 3 (§22.1 items 46/49).
    ///
    /// # Errors
    /// Code 3 for any value other than 3 or 4.
    pub fn set_operation(&mut self, value: i32) -> Result<(), FeatureError> {
        match FeatureOperations::from_api_value(value) {
            Some(
                op @ (FeatureOperations::NewBodyFeatureOperation
                | FeatureOperations::NewComponentFeatureOperation),
            ) => {
                self.operation = op;
                Ok(())
            }
            Some(_) => Err(FeatureError::InvalidArgument("operation")),
            None => Err(FeatureError::EnumOutOfRange("operation")),
        }
    }

    /// `cornerType` (get): Rounded by default.
    #[must_use]
    pub const fn corner_type(&self) -> RuledSurfaceCornerTypes {
        self.corner_type
    }

    /// `cornerType` (set) from the raw API integer: outside 0..=1 fails with
    /// code 3.
    ///
    /// # Errors
    /// Code 3 for a value out of range.
    pub fn set_corner_type(&mut self, value: i32) -> Result<(), FeatureError> {
        let Some(corner) = RuledSurfaceCornerTypes::from_api_value(value) else {
            return Err(FeatureError::EnumOutOfRange("cornerType"));
        };
        self.corner_type = corner;
        Ok(())
    }

    /// `targetBaseFeature` (get): null by default.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set): stores the reference (the base-feature
    /// check at `add` is not modelled, CF-20 precedent).
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) {
        self.target_base_feature = feature;
    }

    /// `creationOccurrence` (get): null by default.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence` (set).
    pub const fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) {
        self.creation_occurrence = occurrence;
    }
}

// ---------------------------------------------------------------------------
// The stored state
// ---------------------------------------------------------------------------

/// The stored state of a parametric ruled-surface feature. Direct features
/// carry none (§1.8).
#[derive(Clone, Debug)]
pub struct RuledSurfaceState {
    profile: RuledSurfaceProfile,
    ruled_surface_type: RuledSurfaceTypes,
    direction: Option<RuledSurfaceDirection>,
    alternate_face: bool,
    corner_type: RuledSurfaceCornerTypes,
    distance: ParamId,
    angle: ParamId,
    new_component_occurrence: Option<OccurrenceId>,
}

impl RuledSurfaceState {
    /// The profile.
    #[must_use]
    pub const fn profile(&self) -> &RuledSurfaceProfile {
        &self.profile
    }

    /// The ruled-surface type.
    #[must_use]
    pub const fn ruled_surface_type(&self) -> RuledSurfaceTypes {
        self.ruled_surface_type
    }

    /// The stored direction entity (kept even when the type changes away from
    /// Direction).
    #[must_use]
    pub const fn stored_direction(&self) -> Option<RuledSurfaceDirection> {
        self.direction
    }

    /// The alternate-face flag.
    #[must_use]
    pub const fn alternate_face(&self) -> bool {
        self.alternate_face
    }

    /// The corner type.
    #[must_use]
    pub const fn corner_type(&self) -> RuledSurfaceCornerTypes {
        self.corner_type
    }

    /// The distance parameter.
    #[must_use]
    pub const fn distance_param(&self) -> ParamId {
        self.distance
    }

    /// The angle parameter.
    #[must_use]
    pub const fn angle_param(&self) -> ParamId {
        self.angle
    }

    /// The occurrence of the new component a NewComponent ruled surface
    /// created (§22.1 items 46/49: one new root occurrence); `None` for
    /// NewBody.
    #[must_use]
    pub const fn new_component_occurrence(&self) -> Option<OccurrenceId> {
        self.new_component_occurrence
    }
}

impl Component {
    /// The stored state of a live parametric ruled-surface feature.
    #[must_use]
    pub fn ruled_surface_state(&self, id: FeatureId) -> Option<&RuledSurfaceState> {
        match self.sketch_driven_state(id)? {
            SketchDrivenState::RuledSurface(state) => Some(state),
            _ => None,
        }
    }

    pub(crate) fn ruled_surface_state_mut(
        &mut self,
        id: FeatureId,
    ) -> Option<&mut RuledSurfaceState> {
        match self.sketch_driven_state_mut(id)? {
            SketchDrivenState::RuledSurface(state) => Some(state),
            _ => None,
        }
    }

    pub(crate) fn set_ruled_surface_state(&mut self, id: FeatureId, state: RuledSurfaceState) {
        self.set_sketch_driven_state(id, SketchDrivenState::RuledSurface(state));
    }
}

// ---------------------------------------------------------------------------
// The collection (M-Z §9.5)
// ---------------------------------------------------------------------------

/// The `RuledSurfaceFeatures` collection view.
#[derive(Clone, Copy, Debug)]
pub struct RuledSurfaceFeatures<'a> {
    comp: &'a Component,
}

impl<'a> RuledSurfaceFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::RuledSurface)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: out of range fails with code 3 (§1.2).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index.
    pub fn item(&self, index: usize) -> Result<RuledSurfaceFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(RuledSurfaceFeature::new(self.comp, id))
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: null without an error when nothing matches.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<RuledSurfaceFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(RuledSurfaceFeature::new(self.comp, id))
    }

    /// `createInput(profile, distance, angle, ruledSurfaceType, direction)`
    /// (§9.5): a fresh input, then the five setters in their fixed order —
    /// profile, distance, angle, ruledSurfaceType, and direction when one is
    /// given. A setter reporting failure (false) fails the call with code 2;
    /// a setter's own error passes through.
    ///
    /// # Errors
    /// The setter's own error (code 3 for a null argument or an enum out of
    /// range); code 2 when a setter reports failure.
    pub fn create_input(
        &self,
        profile: Option<RuledSurfaceProfile>,
        distance: Option<ValueInput>,
        angle: Option<ValueInput>,
        ruled_surface_type: i32,
        direction: Option<RuledSurfaceDirection>,
    ) -> Result<RuledSurfaceFeatureInput, FeatureError> {
        let setter_failed =
            || FeatureError::InternalValidation("a ruled-surface input setter failed");
        let mut input = RuledSurfaceFeatureInput::new();
        if !input.set_profile(profile)? {
            return Err(setter_failed());
        }
        if !input.set_distance(distance)? {
            return Err(setter_failed());
        }
        if !input.set_angle(angle)? {
            return Err(setter_failed());
        }
        if !input.set_ruled_surface_type(ruled_surface_type)? {
            return Err(setter_failed());
        }
        if direction.is_some() && !input.set_direction(self.comp, direction)? {
            return Err(setter_failed());
        }
        Ok(input)
    }
}

/// `RuledSurfaceFeatures.createInput` with the failure recorded in the
/// last-error sink.
///
/// # Errors
/// As [`RuledSurfaceFeatures::create_input`].
pub fn create_ruled_surface_input(
    comp: &Component,
    profile: Option<RuledSurfaceProfile>,
    distance: Option<ValueInput>,
    angle: Option<ValueInput>,
    ruled_surface_type: i32,
    direction: Option<RuledSurfaceDirection>,
) -> Result<RuledSurfaceFeatureInput, FeatureError> {
    RuledSurfaceFeatures::new(comp)
        .create_input(profile, distance, angle, ruled_surface_type, direction)
        .inspect_err(record_feature_error)
}

// ---------------------------------------------------------------------------
// The add path
// ---------------------------------------------------------------------------

/// The roles the family allocates, in order (the stored system names).
const RULED_ROLES: [&str; 2] = ["ruledDistance", "ruledAngle"];

/// `RuledSurfaceFeatures.add(input)` (§9.5): creates the feature; failures
/// are recorded in the last-error sink.
///
/// # Errors
/// Code 2 for an input without a profile, a distance or an angle; code 3 for
/// a Direction type without a direction on an edge profile (a sketch
/// profile derives its direction); code 3 for a removed body or
/// creation occurrence.
pub fn add_ruled_surface(
    comp: &mut Component,
    input: &RuledSurfaceFeatureInput,
) -> Result<FeatureId, FeatureError> {
    create_ruled_surface(comp, input).inspect_err(record_feature_error)
}

fn create_ruled_surface(
    comp: &mut Component,
    input: &RuledSurfaceFeatureInput,
) -> Result<FeatureId, FeatureError> {
    let Some(profile) = input.profile.clone() else {
        return Err(FeatureError::InternalValidation(
            "the ruled-surface input has no profile",
        ));
    };
    let (Some(distance), Some(angle)) = (input.distance.clone(), input.angle.clone()) else {
        return Err(FeatureError::InternalValidation(
            "the ruled-surface input has no distance or angle",
        ));
    };
    if input.ruled_surface_type == RuledSurfaceTypes::DirectionRuledSurfaceType
        && input.direction.is_none()
        && matches!(profile, RuledSurfaceProfile::Edges(_))
    {
        return Err(FeatureError::InvalidArgument("direction"));
    }
    let mut bodies: Vec<BodyId> = match &profile {
        RuledSurfaceProfile::Sketch(_) => Vec::new(),
        RuledSurfaceProfile::Edges(edges) => edges.iter().map(|e| e.body).collect(),
    };
    match input.direction {
        Some(RuledSurfaceDirection::BRepEdge(edge)) => bodies.push(edge.body),
        Some(RuledSurfaceDirection::BRepFace { body, .. }) => bodies.push(body),
        _ => {}
    }
    comp.check_body_inputs(&bodies)?;
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    // The request builds the sheet: a failed build fails add with code 3.
    let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    let evaluate = |value: &ValueInput, units: &str| match value {
        ValueInput::Real(v) => Ok(*v),
        ValueInput::Expression(text) => comp.params().evaluate(text, units, &context),
    };
    let request = SheetRequest {
        profile: &profile,
        kind: input.ruled_surface_type,
        direction: input.direction,
        alternate_face: input.alternate_face,
        corner_type: input.corner_type,
        distance: evaluate(&distance, "cm")?,
        angle: evaluate(&angle, "rad")?,
    };
    compute_sheet(comp, &request).map_err(|err| match err {
        FeatureError::Expression(_) | FeatureError::InvalidArgument(_) => err,
        other => FeatureError::RequestFailedRuntime(format!(
            "Failed to create the ruled surface: {}",
            other.message()
        )),
    })?;

    if !comp.is_parametric_component() {
        // The direct branch: no timeline node, no state, no parameters.
        return Ok(comp.add_feature_without_timeline(FeatureClass::RuledSurface, &[]));
    }
    let id = comp.add_feature_with_roles(FeatureClass::RuledSurface, &RULED_ROLES);
    let params: Vec<ParamId> = comp.feature(id).map(|f| f.parameters().to_vec()).ok_or(
        FeatureError::InternalValidation("the fresh ruled-surface feature is not live"),
    )?;
    for (pid, value) in params.iter().zip([&distance, &angle]) {
        if let Some(param) = comp.param_mut(*pid) {
            param.set_expression(&value_text(value));
        }
    }
    let new_component_occurrence = (input.operation
        == FeatureOperations::NewComponentFeatureOperation)
        .then(|| comp.allocate_occurrence());
    comp.set_ruled_surface_state(
        id,
        RuledSurfaceState {
            profile,
            ruled_surface_type: input.ruled_surface_type,
            direction: input.direction,
            alternate_face: input.alternate_face,
            corner_type: input.corner_type,
            distance: params[0],
            angle: params[1],
            new_component_occurrence,
        },
    );
    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature (M-Z §9.5)
// ---------------------------------------------------------------------------

/// The `RuledSurfaceFeature` readback surface.
#[derive(Clone, Copy, Debug)]
pub struct RuledSurfaceFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> RuledSurfaceFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a RuledSurfaceState> {
        self.comp.ruled_surface_state(self.feature)
    }

    /// `profile` (get): null for a direct feature.
    #[must_use]
    pub fn profile(&self) -> Option<&'a RuledSurfaceProfile> {
        self.state().map(RuledSurfaceState::profile)
    }

    /// `distance`: the distance `ModelParameter`; null for a direct feature.
    #[must_use]
    pub fn distance(&self) -> Option<&'a ModelParameter> {
        self.comp.param(self.state()?.distance)
    }

    /// `angle`: the angle `ModelParameter`; null for a direct feature.
    #[must_use]
    pub fn angle(&self) -> Option<&'a ModelParameter> {
        self.comp.param(self.state()?.angle)
    }

    /// `ruledSurfaceType` (get).
    #[must_use]
    pub fn ruled_surface_type(&self) -> Option<RuledSurfaceTypes> {
        self.state().map(RuledSurfaceState::ruled_surface_type)
    }

    /// `direction` (get): null unless the type is Direction.
    #[must_use]
    pub fn direction(&self) -> Option<RuledSurfaceDirection> {
        let state = self.state()?;
        if state.ruled_surface_type != RuledSurfaceTypes::DirectionRuledSurfaceType {
            return None;
        }
        state.direction
    }

    /// `alternateFace` (get).
    #[must_use]
    pub fn alternate_face(&self) -> Option<bool> {
        self.state().map(RuledSurfaceState::alternate_face)
    }

    /// `cornerType` (get).
    #[must_use]
    pub fn corner_type(&self) -> Option<RuledSurfaceCornerTypes> {
        self.state().map(RuledSurfaceState::corner_type)
    }

    // The gated setters (§21.1d): profile, ruledSurfaceType, direction,
    // alternateFace, cornerType. Argument checks run before the gate.

    /// `profile` (set, gated): null fails with code 3, then the gate.
    ///
    /// # Errors
    /// Code 3 for a null profile or a feature that cannot be edited.
    pub fn set_profile(
        comp: &mut Component,
        feature: FeatureId,
        profile: Option<RuledSurfaceProfile>,
    ) -> Result<bool, FeatureError> {
        let Some(profile) = profile else {
            return Err(FeatureError::NullArgument("profile"));
        };
        comp.rollback_state(feature).check()?;
        if matches!(&profile, RuledSurfaceProfile::Edges(edges) if edges.is_empty()) {
            return Err(FeatureError::InvalidArgument("profile"));
        }
        if let Some(state) = comp.ruled_surface_state_mut(feature) {
            state.profile = profile;
        }
        Ok(true)
    }

    /// `ruledSurfaceType` (set, gated): out of range fails with code 3, then
    /// the gate.
    ///
    /// # Errors
    /// Code 3 for a value out of range or a feature that cannot be edited.
    pub fn set_ruled_surface_type(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        let Some(kind) = RuledSurfaceTypes::from_api_value(value) else {
            return Err(FeatureError::EnumOutOfRange("ruledSurfaceType"));
        };
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.ruled_surface_state_mut(feature) {
            state.ruled_surface_type = kind;
        }
        Ok(())
    }

    /// `direction` (set, gated): null fails with code 3, then the gate; an
    /// entity that gives no direction reports false; success forces the type
    /// to Direction.
    ///
    /// # Errors
    /// Code 3 for a null direction or a feature that cannot be edited.
    pub fn set_direction(
        comp: &mut Component,
        feature: FeatureId,
        direction: Option<RuledSurfaceDirection>,
    ) -> Result<bool, FeatureError> {
        let Some(direction) = direction else {
            return Err(FeatureError::NullArgument("direction"));
        };
        comp.rollback_state(feature).check()?;
        if direction_vector(comp, &direction).is_none() {
            return Ok(false);
        }
        if let Some(state) = comp.ruled_surface_state_mut(feature) {
            state.direction = Some(direction);
            state.ruled_surface_type = RuledSurfaceTypes::DirectionRuledSurfaceType;
        }
        Ok(true)
    }

    /// `alternateFace` (set, gated).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited.
    pub fn set_alternate_face(
        comp: &mut Component,
        feature: FeatureId,
        alternate: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.ruled_surface_state_mut(feature) {
            state.alternate_face = alternate;
        }
        Ok(())
    }

    /// `cornerType` (set, gated): out of range fails with code 3, then the
    /// gate.
    ///
    /// # Errors
    /// Code 3 for a value out of range or a feature that cannot be edited.
    pub fn set_corner_type(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        let Some(corner) = RuledSurfaceCornerTypes::from_api_value(value) else {
            return Err(FeatureError::EnumOutOfRange("cornerType"));
        };
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.ruled_surface_state_mut(feature) {
            state.corner_type = corner;
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// The compute
// ---------------------------------------------------------------------------

/// The computed ruled sheet.
#[derive(Clone, Debug)]
pub struct RuledSurfaceComputed {
    /// The sheet's area (cm²).
    pub area: f64,
    /// The strip faces, one per profile edge, in chain order.
    pub strip_faces: usize,
    /// The corner fill faces (rounded corners that open).
    pub corner_faces: usize,
    /// The built sheet: one open shell.
    pub topology: Topology,
}

/// A circular profile edge: travel runs counter-clockwise about `axis`.
#[derive(Clone, Copy, Debug)]
struct ArcShape {
    center: Point3,
    axis: Vector3,
    radius: f64,
    /// The swept angle (rad); a whole turn for a full circle.
    sweep: f64,
}

/// One profile edge with its reference frame.
#[derive(Clone, Copy, Debug)]
struct RuledEdge {
    start: Point3,
    end: Point3,
    /// `None` for a straight edge.
    arc: Option<ArcShape>,
    /// The unit normal of the reference face (a closed sketch profile's
    /// region, or the BRep face the edge bounds).
    normal: Vector3,
    /// A straight edge's outward unit direction: in the reference face,
    /// perpendicular to the edge, away from the face.
    outward: Vector3,
    /// A circular edge's outward side: +1 away from the center, −1 toward it.
    sigma: f64,
}

impl RuledEdge {
    fn reversed(self) -> Self {
        Self {
            start: self.end,
            end: self.start,
            arc: self.arc.map(|a| ArcShape { axis: -a.axis, ..a }),
            ..self
        }
    }

    /// The unit travel direction at `p`.
    fn tangent_at(&self, p: Point3) -> Vector3 {
        match self.arc {
            None => (self.end - self.start).normalized(),
            Some(a) => a.axis.cross(radial_unit(&a, p)),
        }
    }

    /// The outward unit direction at `p`.
    fn outward_at(&self, p: Point3) -> Vector3 {
        match self.arc {
            None => self.outward,
            Some(a) => radial_unit(&a, p) * self.sigma,
        }
    }
}

/// The unit radial direction of `p` about an arc's axis.
fn radial_unit(arc: &ArcShape, p: Point3) -> Vector3 {
    let v = p - arc.center;
    (v - arc.axis * v.dot(arc.axis)).normalized()
}

/// How the rulings are chosen once the type and direction are resolved.
#[derive(Clone, Copy, Debug)]
enum Rule {
    Tangent(f64),
    Normal(f64),
    /// The unit direction and the angle.
    Direction(Vector3, f64),
}

/// The ruling unit vector of `edge` at `p`.
fn ruling_at(edge: &RuledEdge, rule: Rule, p: Point3) -> Result<Vector3, FeatureError> {
    match rule {
        Rule::Tangent(a) => Ok(edge.outward_at(p) * a.cos() + edge.normal * a.sin()),
        Rule::Normal(a) => Ok(edge.outward_at(p) * a.sin() + edge.normal * a.cos()),
        Rule::Direction(v, a) => {
            if a.abs() <= 1e-12 {
                return Ok(v);
            }
            let side = edge.tangent_at(p).cross(v).try_normalized().ok_or(
                FeatureError::InternalValidation("a ruled-surface edge runs along the direction"),
            )?;
            Ok(v * a.cos() + side * a.sin())
        }
    }
}

/// The edges of a closed region or an open wire, in chain order, from a
/// sketch profile; the region's outward side is away from the region.
fn sketch_edges(
    comp: &Component,
    pid: ProfileId,
) -> Result<(Vec<RuledEdge>, bool, Vector3), FeatureError> {
    let geometry = comp.profile(pid).ok_or(FeatureError::InternalValidation(
        "the ruled-surface profile does not resolve",
    ))?;
    let normal = geometry
        .normal
        .try_normalized()
        .ok_or(FeatureError::InternalValidation(
            "the profile has no normal",
        ))?;
    match &geometry.shape {
        ProfileShape::Circle { center, radius } => {
            let reference = any_perpendicular(normal);
            let start = *center + reference * *radius;
            Ok((
                vec![RuledEdge {
                    start,
                    end: start,
                    arc: Some(ArcShape {
                        center: *center,
                        axis: normal,
                        radius: *radius,
                        sweep: std::f64::consts::TAU,
                    }),
                    normal,
                    outward: Vector3::new(0.0, 0.0, 0.0),
                    sigma: 1.0,
                }],
                true,
                normal,
            ))
        }
        ProfileShape::Polygon { points, closed } => {
            let flip = *closed && signed_area(points, normal) < 0.0;
            let count = if *closed {
                points.len()
            } else {
                points.len().saturating_sub(1)
            };
            let mut edges = Vec::with_capacity(count);
            for i in 0..count {
                let start = points[i];
                let end = points[(i + 1) % points.len()];
                let along =
                    (end - start)
                        .try_normalized()
                        .ok_or(FeatureError::InternalValidation(
                            "a ruled-surface profile edge has no length",
                        ))?;
                let outward = if flip {
                    normal.cross(along)
                } else {
                    along.cross(normal)
                };
                edges.push(RuledEdge {
                    start,
                    end,
                    arc: None,
                    normal,
                    outward,
                    sigma: 1.0,
                });
            }
            Ok((edges, *closed, normal))
        }
        ProfileShape::Unresolved => Err(FeatureError::InternalValidation(
            "the ruled-surface profile does not resolve",
        )),
    }
}

/// A unit vector perpendicular to `n`.
fn any_perpendicular(n: Vector3) -> Vector3 {
    let seed = if n.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    (seed - n * seed.dot(n)).normalized()
}

/// The edges of a BRep edge profile in chain order and whether the chain
/// closes.
fn brep_edges(
    comp: &Component,
    refs: &[BRepEdgeRef],
    alternate: bool,
) -> Result<(Vec<RuledEdge>, bool), FeatureError> {
    let mut edges: Vec<RuledEdge> = refs
        .iter()
        .map(|r| brep_edge_frame(comp, *r, alternate))
        .collect::<Result<_, _>>()?;
    // The first edge runs toward the second: flip it when its start is the
    // end it shares with the second edge.
    if edges.len() >= 2
        && (same_point(edges[0].start, edges[1].start) || same_point(edges[0].start, edges[1].end))
    {
        edges[0] = edges[0].reversed();
    }
    // Every later edge continues the chain from the previous end.
    for i in 1..edges.len() {
        let tail = edges[i - 1].end;
        if same_point(edges[i].end, tail) {
            edges[i] = edges[i].reversed();
        } else if !same_point(edges[i].start, tail) {
            return Err(FeatureError::InternalValidation(
                "the ruled-surface edges do not form one chain",
            ));
        }
    }
    let closed = match edges.as_slice() {
        [only] => only.arc.is_some() && same_point(only.start, only.end),
        [first, .., last] => same_point(last.end, first.start),
        [] => false,
    };
    Ok((edges, closed))
}

/// The reference frame of a BRep edge: the reference face is the first of
/// the edge's faces in kernel order, or the second when `alternate` is set
/// and the edge has two. The edge must be straight or circular and its
/// reference face planar.
fn brep_edge_frame(
    comp: &Component,
    edge: BRepEdgeRef,
    alternate: bool,
) -> Result<RuledEdge, FeatureError> {
    let not_settled = || {
        FeatureError::InternalValidation(
            "a ruled-surface edge must be straight or circular on a planar face",
        )
    };
    let body = comp.body_geometry(edge.body).ok_or_else(not_settled)?;
    let topo = body.topology();
    let e = topo.edge(edge.edge).ok_or_else(not_settled)?;
    let start = topo.vertex(e.start).ok_or_else(not_settled)?.point;
    let end = topo.vertex(e.end).ok_or_else(not_settled)?.point;
    let arc = match &e.curve {
        cw_geom::Curve3D::Line(_) => None,
        cw_geom::Curve3D::Arc(a) => Some(ArcShape {
            center: a.center(),
            axis: a.normal().normalized(),
            radius: a.radius(),
            sweep: a.sweep(),
        }),
        cw_geom::Curve3D::Circle(c) => Some(ArcShape {
            center: c.center(),
            axis: c.normal().normalized(),
            radius: c.radius(),
            sweep: std::f64::consts::TAU,
        }),
        _ => return Err(not_settled()),
    };
    let faces = ordered_edge_faces(topo, edge.edge);
    let face = match (faces.len(), alternate) {
        (0, _) => return Err(not_settled()),
        (1, _) | (_, false) => faces[0],
        (_, true) => faces[1],
    };
    // The co-edge of this edge in the reference face and its loop.
    let (coedge, loop_id) = topo
        .edge_coedges(edge.edge)
        .iter()
        .filter_map(|&c| topo.coedge(c).map(|co| (co, co.in_loop)))
        .find(|(_, l)| topo.loop_(*l).is_some_and(|lp| lp.face == face))
        .ok_or_else(not_settled)?;
    let geometric = RuledEdge {
        start,
        end,
        arc,
        normal: Vector3::new(0.0, 0.0, 1.0),
        outward: Vector3::new(0.0, 0.0, 0.0),
        sigma: 1.0,
    };
    let travel = if coedge.forward {
        geometric.tangent_at(start)
    } else {
        -geometric.tangent_at(start)
    };
    let loops = sampled_face_loops(topo, face).ok_or_else(not_settled)?;
    let loop_index = topo
        .face_loops(face)
        .iter()
        .position(|l| *l == loop_id)
        .ok_or_else(not_settled)?;
    let plane_normal = match &topo.face(face).ok_or_else(not_settled)?.surface {
        cw_geom::Surface::Plane(plane) => plane.normal().try_normalized(),
        _ => None,
    }
    .ok_or_else(not_settled)?;
    // The interior of the face lies to the left of the travel direction about
    // the normal the loop runs counter-clockwise around.
    let loop_normal = newell(&loops[loop_index]);
    let ccw = loop_normal.dot(plane_normal) > 0.0;
    let ccw = if loop_index == 0 { ccw } else { !ccw };
    let inward = if ccw {
        plane_normal.cross(travel)
    } else {
        travel.cross(plane_normal)
    };
    // The face normal points out of the material of a solid: a closed body's
    // loops follow its volume sign.
    let solid_flip = crate::polyhedral::signed_volume(topo).is_ok_and(|v| v < -POINT_TOL);
    let outer_normal = newell(&loops[0]).try_normalized().ok_or_else(not_settled)?;
    let normal = if body_is_solid(topo) {
        if solid_flip {
            -outer_normal
        } else {
            outer_normal
        }
    } else {
        plane_normal
    };
    let outward = -inward;
    let sigma = match arc {
        Some(a) => {
            if outward.dot(radial_unit(&a, start)) >= 0.0 {
                1.0
            } else {
                -1.0
            }
        }
        None => 1.0,
    };
    Ok(RuledEdge {
        start,
        end,
        arc,
        normal,
        outward,
        sigma,
    })
}

/// The loops of a planar face as point rings, curved edges sampled (enough
/// for the orientation of the loop).
fn sampled_face_loops(topo: &Topology, face: FaceId) -> Option<Vec<Vec<Point3>>> {
    use cw_math::eval::CurveEvaluator;
    let mut loops = Vec::new();
    for &loop_id in topo.face_loops(face) {
        let mut points = Vec::new();
        for &coedge_id in topo.loop_coedges(loop_id) {
            let coedge = topo.coedge(coedge_id)?;
            let edge = topo.edge(coedge.edge)?;
            if matches!(edge.curve, cw_geom::Curve3D::Line(_)) {
                let from = if coedge.forward { edge.start } else { edge.end };
                points.push(topo.vertex(from)?.point);
                continue;
            }
            let range = edge.curve.parameter_range();
            let mut samples = Vec::with_capacity(16);
            for k in 0..16 {
                let t = range.start + (range.end - range.start) * f64::from(k) / 16.0;
                samples.push(edge.curve.point_at(t).ok()?);
            }
            if !coedge.forward {
                // Run from the curve's end back toward its start.
                let end = edge.curve.point_at(range.end).ok()?;
                samples.remove(0);
                samples.push(end);
                samples.reverse();
            }
            points.extend(samples);
        }
        loops.push(points);
    }
    Some(loops)
}

/// Whether every shell of the topology is closed.
fn body_is_solid(topo: &Topology) -> bool {
    let shells = &topo.parts().shells;
    !shells.is_empty() && shells.iter().all(|s| s.closed)
}

/// The wire sampled along its curves (shared points between curves not
/// repeated).
fn chain_samples(edges: &[RuledEdge]) -> Vec<Point3> {
    let mut points: Vec<Point3> = Vec::new();
    for e in edges {
        let steps = match e.arc {
            None => 1,
            Some(_) => 100,
        };
        for k in 0..steps {
            let p = match e.arc {
                None => e.start,
                Some(a) => crate::brep_build::rotate_about(
                    e.start,
                    a.center,
                    a.axis,
                    a.sweep * f64::from(k) / f64::from(steps),
                ),
            };
            if points.last().is_none_or(|q| !same_point(*q, p)) {
                points.push(p);
            }
        }
    }
    if let Some(last) = edges.last()
        && points.last().is_none_or(|q| !same_point(*q, last.end))
    {
        points.push(last.end);
    }
    points
}

/// The corners of the wire's bounding box.
fn bounding_corners(points: &[Point3]) -> (Point3, Point3) {
    let mut lo = points[0];
    let mut hi = points[0];
    for p in points {
        lo = Point3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Point3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    (lo, hi)
}

/// Orients the wire against the direction vector: the signed area of the
/// sampled wire swept about the centre of its bounding box (consecutive
/// samples, not closed by the chord) must not point against `v`; a wire
/// without area starts at the end nearer the minimum corner of its box.
fn orient_against(edges: Vec<RuledEdge>, v: Vector3) -> Vec<RuledEdge> {
    let reverse = |edges: Vec<RuledEdge>| -> Vec<RuledEdge> {
        edges.into_iter().rev().map(RuledEdge::reversed).collect()
    };
    let points = chain_samples(&edges);
    if points.is_empty() {
        return edges;
    }
    let (lo, hi) = bounding_corners(&points);
    let c = Point3::new(
        (lo.x + hi.x) * 0.5,
        (lo.y + hi.y) * 0.5,
        (lo.z + hi.z) * 0.5,
    );
    let mut area = Vector3::new(0.0, 0.0, 0.0);
    for w in points.windows(2) {
        area += (w[0] - c).cross(w[1] - c);
    }
    let along = area.dot(v) * 0.5;
    if along.abs() > POINT_TOL {
        return if along < 0.0 { reverse(edges) } else { edges };
    }
    if (points[0] - lo).length() > (points[0] - hi).length() {
        reverse(edges)
    } else {
        edges
    }
}

/// The direction of a sketch profile when the input has no direction
/// entity: the plane normal turned to a non-negative Z component, or +Z for
/// a chain without area.
fn derived_direction(edges: &[RuledEdge], normal: Vector3) -> Vector3 {
    let z = Vector3::new(0.0, 0.0, 1.0);
    let spans_area = edges.len() > 1 || edges.iter().any(|e| e.arc.is_some());
    let collinear = edges.iter().all(|e| e.arc.is_none())
        && edges.windows(2).all(|w| {
            let a = (w[0].end - w[0].start).normalized();
            let b = (w[1].end - w[1].start).normalized();
            a.cross(b).length() <= 1e-9
        });
    if !spans_area || collinear {
        return z;
    }
    if normal.z < 0.0 { -normal } else { normal }
}

/// Computes the ruled sheet of a parametric ruled-surface feature.
///
/// # Errors
/// Code 2 when the feature has no stored state, a parameter does not
/// evaluate, an edge is neither straight nor circular on a planar face, or
/// a curved strip's rulings turn about the edge; code 3 when the distance is
/// zero, a Tangent or Normal rule has a sketch profile (a bare wire, no
/// face to rule from), or a Direction rule with an edge profile has no
/// direction.
pub fn compute_ruled_surface(
    comp: &Component,
    feature: FeatureId,
) -> Result<RuledSurfaceComputed, FeatureError> {
    let state = comp
        .ruled_surface_state(feature)
        .ok_or(FeatureError::InternalValidation(
            "the ruled-surface feature has no stored state",
        ))?;
    let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    let distance = comp.params().value(state.distance, &context)?;
    let angle = comp.params().value(state.angle, &context)?;
    compute_sheet(
        comp,
        &SheetRequest {
            profile: &state.profile,
            kind: state.ruled_surface_type,
            direction: state.direction,
            alternate_face: state.alternate_face,
            corner_type: state.corner_type,
            distance,
            angle,
        },
    )
}

/// The inputs of one ruled-sheet build.
struct SheetRequest<'a> {
    profile: &'a RuledSurfaceProfile,
    kind: RuledSurfaceTypes,
    direction: Option<RuledSurfaceDirection>,
    alternate_face: bool,
    corner_type: RuledSurfaceCornerTypes,
    distance: f64,
    angle: f64,
}

fn compute_sheet(
    comp: &Component,
    request: &SheetRequest<'_>,
) -> Result<RuledSurfaceComputed, FeatureError> {
    let (distance, angle) = (request.distance, request.angle);
    if distance.abs() <= POINT_TOL {
        return Err(FeatureError::RequestFailed(
            "a ruled surface needs a nonzero distance",
        ));
    }
    let (edges, closed, sketch_normal) = match request.profile {
        RuledSurfaceProfile::Sketch(pid) => {
            let (edges, closed, normal) = sketch_edges(comp, *pid)?;
            (edges, closed, Some(normal))
        }
        RuledSurfaceProfile::Edges(refs) => {
            let (edges, closed) = brep_edges(comp, refs, request.alternate_face)?;
            (edges, closed, None)
        }
    };
    let (edges, rule) = match request.kind {
        RuledSurfaceTypes::TangentRuledSurfaceType | RuledSurfaceTypes::NormalRuledSurfaceType => {
            // A sketch profile reaches the build as a bare wire: the Tangent
            // and Normal rules take their rulings from the face next to each
            // edge, and a wire has none.
            if sketch_normal.is_some() {
                return Err(FeatureError::RequestFailed(
                    "a sketch profile has no face to rule from: use a direction",
                ));
            }
            let rule = if request.kind == RuledSurfaceTypes::TangentRuledSurfaceType {
                Rule::Tangent(angle)
            } else {
                Rule::Normal(angle)
            };
            (edges, rule)
        }
        RuledSurfaceTypes::DirectionRuledSurfaceType => {
            let v = match (request.direction, sketch_normal) {
                (Some(d), _) => {
                    let (v, from_plane) =
                        direction_vector(comp, &d).ok_or(FeatureError::InternalValidation(
                            "the ruled-surface direction does not resolve",
                        ))?;
                    // A plane normal is negated when its dot product with the
                    // reference vector (the reference face normal) is not
                    // positive.
                    let reference = edges.first().map_or(v, |e| e.normal);
                    if from_plane && v.dot(reference) <= 0.0 {
                        -v
                    } else {
                        v
                    }
                }
                (None, Some(normal)) => derived_direction(&edges, normal),
                (None, None) => {
                    return Err(FeatureError::InvalidArgument("direction"));
                }
            };
            (orient_against(edges, v), Rule::Direction(v, angle))
        }
    };
    build_ruled_sheet(&edges, rule, closed, distance, request.corner_type)
}

/// The corner treatment at the joint where edge `a` ends and edge `b`
/// starts.
enum Corner {
    /// The rulings agree: the strips share their ruling.
    Shared,
    /// The strips overlap: both are trimmed to the meeting point of their
    /// offset lines.
    Meet(Point3),
    /// The strips leave a gap and the corner is rounded: a fill face between
    /// the two rulings.
    Fill,
    /// The strips leave a gap and the corner is mitered: the fill is
    /// dropped and the strips touch at the vertex only.
    Open,
}

fn corner(
    a: &RuledEdge,
    ra: Vector3,
    b: &RuledEdge,
    rb: Vector3,
    distance: f64,
    corner_type: RuledSurfaceCornerTypes,
) -> Result<Corner, FeatureError> {
    let vertex = a.end;
    let end_a = vertex + ra * distance;
    let start_b = vertex + rb * distance;
    if same_point(end_a, start_b) {
        return Ok(Corner::Shared);
    }
    let da = a.tangent_at(vertex);
    if (start_b - end_a).dot(da) > 0.0 {
        return Ok(
            if corner_type == RuledSurfaceCornerTypes::RoundedRuledSurfaceCornerType {
                Corner::Fill
            } else {
                Corner::Open
            },
        );
    }
    // The strips overlap: trim both at the meeting point of their offset
    // lines (straight edges with rulings in the corner plane).
    let db = b.tangent_at(vertex);
    let plane = da.cross(db).try_normalized();
    let meet = match plane {
        Some(plane)
            if a.arc.is_none()
                && b.arc.is_none()
                && ra.dot(plane).abs() <= 1e-9
                && rb.dot(plane).abs() <= 1e-9 =>
        {
            let w = start_b - end_a;
            let s = w.cross(db).dot(plane) / da.cross(db).dot(plane);
            Some(end_a + da * s)
        }
        _ => None,
    };
    meet.map(Corner::Meet)
        .ok_or(FeatureError::InternalValidation(
            "overlapping ruled-surface strips do not meet in a line",
        ))
}

/// The line edges of the sheet, shared by the faces that use them.
struct Lines {
    list: Vec<(Point3, Point3, EdgeId)>,
}

impl Lines {
    fn use_line(
        &mut self,
        b: &mut BodyBuilder,
        p: Point3,
        q: Point3,
    ) -> Result<(EdgeId, bool), FeatureError> {
        for &(x, y, e) in &self.list {
            if same_point(x, p) && same_point(y, q) {
                return Ok((e, true));
            }
            if same_point(x, q) && same_point(y, p) {
                return Ok((e, false));
            }
        }
        let e = b.line(p, q)?;
        self.list.push((p, q, e));
        Ok((e, true))
    }
}

/// The offset of a circular edge: every point moved along its ruling by
/// `distance`; the rulings must keep a fixed radial and axial part.
struct ArcOffset {
    center: Point3,
    radius: f64,
    /// The radial and axial parts of the unit ruling.
    radial: f64,
    axial: f64,
}

fn arc_offset(
    edge: &RuledEdge,
    arc: &ArcShape,
    rule: Rule,
    distance: f64,
) -> Result<ArcOffset, FeatureError> {
    let r = ruling_at(edge, rule, edge.start)?;
    let u = radial_unit(arc, edge.start);
    let t = edge.tangent_at(edge.start);
    if r.dot(t).abs() > 1e-9 {
        return Err(FeatureError::InternalValidation(
            "the rulings of a curved ruled-surface edge turn about the edge",
        ));
    }
    let radial = r.dot(u);
    let axial = r.dot(arc.axis);
    let radius = arc.radius + radial * distance;
    if radius <= POINT_TOL {
        return Err(FeatureError::RequestFailed(
            "the ruled surface of a curved edge reaches its axis",
        ));
    }
    Ok(ArcOffset {
        center: arc.center + arc.axis * (axial * distance),
        radius,
        radial,
        axial,
    })
}

fn failed_geometry(what: &'static str) -> impl Fn(cw_geom::GeomError) -> FeatureError {
    move |_| FeatureError::InternalValidation(what)
}

fn build_ruled_sheet(
    edges: &[RuledEdge],
    rule: Rule,
    closed: bool,
    distance: f64,
    corner_type: RuledSurfaceCornerTypes,
) -> Result<RuledSurfaceComputed, FeatureError> {
    use cw_geom::{Cone, Cylinder, Plane, Surface};
    let n = edges.len();
    if n == 0 {
        return Err(FeatureError::InternalValidation(
            "a ruled-surface profile without edges",
        ));
    }
    // The ruling at both ends of every strip and the offset points.
    let mut start_rulings = Vec::with_capacity(n);
    let mut end_rulings = Vec::with_capacity(n);
    for e in edges {
        start_rulings.push(ruling_at(e, rule, e.start)?);
        end_rulings.push(ruling_at(e, rule, e.end)?);
    }
    let mut starts: Vec<Point3> = (0..n)
        .map(|i| edges[i].start + start_rulings[i] * distance)
        .collect();
    let mut ends: Vec<Point3> = (0..n)
        .map(|i| edges[i].end + end_rulings[i] * distance)
        .collect();
    let mut fills: Vec<(usize, usize)> = Vec::new();
    let mut open_after: Vec<bool> = vec![false; n];
    let joints: Vec<(usize, usize)> = if closed && !(n == 1 && edges[0].arc.is_some()) {
        (0..n).map(|i| (i, (i + 1) % n)).collect()
    } else {
        (0..n.saturating_sub(1)).map(|i| (i, i + 1)).collect()
    };
    for &(i, j) in &joints {
        match corner(
            &edges[i],
            end_rulings[i],
            &edges[j],
            start_rulings[j],
            distance,
            corner_type,
        )? {
            Corner::Shared => {
                starts[j] = ends[i];
            }
            Corner::Meet(p) => {
                ends[i] = p;
                starts[j] = p;
            }
            Corner::Fill => fills.push((i, j)),
            Corner::Open => open_after[i] = true,
        }
    }
    // Strips that only touch at an open (mitered) corner belong to separate
    // groups: each group is its own shell with its own vertices.
    let mut group = vec![0usize; n];
    let mut g = 0;
    for i in 1..n {
        if open_after[i - 1] {
            g += 1;
        }
        group[i] = g;
    }
    if closed && n > 1 && !open_after[n - 1] && g > 0 {
        for k in group.iter_mut().filter(|k| **k == g) {
            *k = 0;
        }
    }
    let mut b = BodyBuilder::new()?;
    let mut area = 0.0;
    let groups: Vec<usize> = {
        let mut list = group.clone();
        list.sort_unstable();
        list.dedup();
        list
    };
    for gi in groups {
        b.forget_vertices();
        let shell = b.shell(false, false)?;
        let mut lines = Lines { list: Vec::new() };
        for i in (0..n).filter(|i| group[*i] == gi) {
            let e = &edges[i];
            match e.arc {
                None => {
                    let quad = [e.start, e.end, ends[i], starts[i]];
                    let w = newell(&quad);
                    let normal = w.try_normalized().ok_or(FeatureError::InternalValidation(
                        "a ruled-surface strip has no area",
                    ))?;
                    area += 0.5 * w.length();
                    let mut uses = Vec::with_capacity(4);
                    for k in 0..4 {
                        uses.push(lines.use_line(&mut b, quad[k], quad[(k + 1) % 4])?);
                    }
                    let plane = Plane::create(e.start, normal)
                        .map_err(failed_geometry("a ruled-surface strip plane failed"))?;
                    b.face(shell, Surface::Plane(plane), &[uses])?;
                }
                Some(arc) => {
                    let off = arc_offset(e, &arc, rule, distance)?;
                    area += arc.sweep * distance.abs() * (arc.radius + off.radial * distance * 0.5);
                    let surface = if off.radial.abs() <= 1e-12 {
                        Surface::Cylinder(
                            Cylinder::create(arc.center, arc.axis, arc.radius)
                                .map_err(failed_geometry("a ruled-surface cylinder failed"))?,
                        )
                    } else if off.axial.abs() <= 1e-12 {
                        // The loops run along the profile arc and back along the
                        // offset: clockwise about the axis when the offset is
                        // the larger circle.
                        let normal = if off.radial * distance > 0.0 {
                            -arc.axis
                        } else {
                            arc.axis
                        };
                        Surface::Plane(
                            Plane::create(arc.center, normal)
                                .map_err(failed_geometry("a ruled-surface plane failed"))?,
                        )
                    } else {
                        Surface::Cone(
                            Cone::create(
                                arc.center,
                                arc.axis,
                                arc.radius,
                                (off.radial / off.axial).atan(),
                            )
                            .map_err(failed_geometry("a ruled-surface cone failed"))?,
                        )
                    };
                    let full = same_point(e.start, e.end);
                    if full {
                        let inner = b.circle_through(arc.center, arc.axis, e.start)?;
                        let outer = b.circle_through(off.center, arc.axis, starts[i])?;
                        // On a plane the larger circle is the outer boundary.
                        let loops = if off.axial.abs() <= 1e-12 && off.radius > arc.radius {
                            [vec![(outer, false)], vec![(inner, true)]]
                        } else {
                            [vec![(inner, true)], vec![(outer, false)]]
                        };
                        b.face(shell, surface, &loops)?;
                    } else {
                        let along = b.arc(arc.center, arc.axis, e.start, e.end)?;
                        let back = b.arc(off.center, arc.axis, starts[i], ends[i])?;
                        let up = lines.use_line(&mut b, e.end, ends[i])?;
                        let down = lines.use_line(&mut b, starts[i], e.start)?;
                        b.face(
                            shell,
                            surface,
                            &[vec![(along, true), up, (back, false), down]],
                        )?;
                    }
                }
            }
        }
        for &(i, j) in fills.iter().filter(|(i, _)| group[*i] == gi) {
            let vertex = edges[i].end;
            let (from, to) = (ends[i], starts[j]);
            let (ra, rb) = (end_rulings[i], start_rulings[j]);
            // The fill runs vertex → strip j's start → (arc) → strip i's end,
            // opposite to both strips along their shared rulings.
            let up = lines.use_line(&mut b, vertex, to)?;
            let down = lines.use_line(&mut b, from, vertex)?;
            match rule {
                Rule::Direction(v, a) if a.abs() > 1e-12 => {
                    // A piece of the cone about `v` with its apex at the vertex.
                    let center = vertex + v * (distance * a.cos());
                    let radius = (distance * a.sin()).abs();
                    let pa = (ra - v * ra.dot(v)).normalized();
                    let pb = (rb - v * rb.dot(v)).normalized();
                    let turn = v.dot(pb.cross(pa)).atan2(pb.dot(pa));
                    let (axis, phi) = if turn >= 0.0 { (v, turn) } else { (-v, -turn) };
                    area += 0.5 * distance * distance * a.sin().abs() * phi;
                    let arc = b.arc(center, axis, to, from)?;
                    let cone =
                        Cone::create(center, v, radius, (radius / (distance * a.cos())).atan())
                            .map_err(failed_geometry("a ruled-surface corner cone failed"))?;
                    b.face(shell, Surface::Cone(cone), &[vec![up, (arc, true), down]])?;
                }
                _ => {
                    // A flat circular sector in the plane of the two rulings.
                    let axis = (to - vertex).cross(from - vertex).try_normalized().ok_or(
                        FeatureError::InternalValidation("a ruled-surface corner fill has no area"),
                    )?;
                    area += 0.5 * ra.angle_to(rb) * distance * distance;
                    let arc = b.arc(vertex, axis, to, from)?;
                    let plane = Plane::create(vertex, axis)
                        .map_err(failed_geometry("a ruled-surface corner plane failed"))?;
                    b.face(shell, Surface::Plane(plane), &[vec![up, (arc, true), down]])?;
                }
            }
        }
    }
    Ok(RuledSurfaceComputed {
        area,
        strip_faces: n,
        corner_faces: fills.len(),
        topology: b.finish()?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;
    use crate::error::{FeatureErrorCode, clear_last_error, get_last_error};
    use crate::extrude::ProfileGeometry;
    use crate::polyhedral::{PlanarFace, ShellSpec, build_topology, sheet_area};
    use cw_brep::BRepBody;

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    /// The square patch [−2,2]² in the XY plane as a registered sheet body;
    /// returns the body and the edge at x = −2.
    fn square_patch(comp: &mut Component) -> (BodyId, EdgeId) {
        let face = PlanarFace::polygon(
            Vector3::new(0.0, 0.0, 1.0),
            vec![vec![
                p(-2.0, -2.0, 0.0),
                p(2.0, -2.0, 0.0),
                p(2.0, 2.0, 0.0),
                p(-2.0, 2.0, 0.0),
            ]],
        );
        let topo = build_topology(&[ShellSpec {
            faces: vec![face],
            closed: false,
            void: false,
        }])
        .unwrap();
        let mut body = BRepBody::new_empty();
        *body.topology_mut() = topo;
        let id = BodyId::new(40);
        let edge = body
            .edges()
            .into_iter()
            .find(|e| {
                let edge = body.edge(*e).unwrap();
                let a = body.vertex(edge.start).unwrap().point;
                let b = body.vertex(edge.end).unwrap().point;
                a.x == -2.0 && b.x == -2.0
            })
            .unwrap();
        comp.register_body_geometry(id, body);
        (id, edge)
    }

    fn strip_input(comp: &Component, body: BodyId, edge: EdgeId) -> RuledSurfaceFeatureInput {
        RuledSurfaceFeatures::new(comp)
            .create_input(
                Some(RuledSurfaceProfile::Edges(vec![BRepEdgeRef { body, edge }])),
                Some(ValueInput::Real(1.0)),
                Some(ValueInput::Real(0.0)),
                0,
                None,
            )
            .unwrap()
    }

    #[test]
    fn enums_and_class() {
        assert_eq!(RuledSurfaceTypes::TangentRuledSurfaceType.api_value(), 0);
        assert_eq!(RuledSurfaceTypes::NormalRuledSurfaceType.api_value(), 1);
        assert_eq!(RuledSurfaceTypes::DirectionRuledSurfaceType.api_value(), 2);
        assert_eq!(RuledSurfaceTypes::from_api_value(3), None);
        assert_eq!(
            RuledSurfaceCornerTypes::RoundedRuledSurfaceCornerType.api_value(),
            0
        );
        assert_eq!(
            RuledSurfaceCornerTypes::MiteredRuledSurfaceCornerType.api_value(),
            1
        );
        assert_eq!(RuledSurfaceCornerTypes::from_api_value(2), None);
        assert_eq!(
            FeatureClass::RuledSurface.class_type(),
            "adsk::fusion::RuledSurfaceFeature"
        );
    }

    #[test]
    fn input_defaults() {
        let input = RuledSurfaceFeatureInput::new();
        assert!(!input.alternate_face());
        assert_eq!(
            input.operation(),
            FeatureOperations::NewBodyFeatureOperation
        );
        assert_eq!(
            input.corner_type(),
            RuledSurfaceCornerTypes::RoundedRuledSurfaceCornerType
        );
        assert!(input.profile().is_none());
        assert!(input.distance().is_none());
        assert!(input.angle().is_none());
        assert!(input.direction().is_none());
        assert!(input.target_base_feature().is_none());
        assert!(input.creation_occurrence().is_none());
    }

    #[test]
    fn operation_accepts_only_new_body_and_new_component() {
        let mut input = RuledSurfaceFeatureInput::new();
        for op in 0..=2 {
            assert_eq!(
                input.set_operation(op).unwrap_err().code(),
                FeatureErrorCode::BadApiCallError
            );
        }
        assert_eq!(
            input.set_operation(5).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        input.set_operation(4).unwrap();
        assert_eq!(
            input.operation(),
            FeatureOperations::NewComponentFeatureOperation
        );
        input.set_operation(3).unwrap();
        assert_eq!(
            input.operation(),
            FeatureOperations::NewBodyFeatureOperation
        );
    }

    #[test]
    fn create_input_runs_the_setters_in_order() {
        let mut comp = Component::new();
        let (body, edge) = square_patch(&mut comp);
        let features = RuledSurfaceFeatures::new(&comp);
        let profile = || Some(RuledSurfaceProfile::Edges(vec![BRepEdgeRef { body, edge }]));
        let real = |v| Some(ValueInput::Real(v));
        // A null argument: the setter's own code 3, in setter order.
        let err = features
            .create_input(None, None, None, 9, None)
            .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("profile")));
        let err = features
            .create_input(profile(), None, None, 9, None)
            .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("distance")));
        let err = features
            .create_input(profile(), real(1.0), None, 9, None)
            .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("angle")));
        let err = features
            .create_input(profile(), real(1.0), real(0.0), 9, None)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // An edge profile with no edges: the setter raises code 3, which
        // createInput passes through.
        let err = features
            .create_input(
                Some(RuledSurfaceProfile::Edges(Vec::new())),
                real(1.0),
                real(0.0),
                0,
                None,
            )
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // A direction entity that gives no direction (a zero axis vector).
        let axis = ConstructionAxisId(ComponentId::NULL, 1);
        let err = features
            .create_input(
                profile(),
                real(1.0),
                real(0.0),
                0,
                Some(RuledSurfaceDirection::ConstructionAxis {
                    axis,
                    direction: Vector3::new(0.0, 0.0, 0.0),
                }),
            )
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        // A good direction forces the Direction type.
        let input = features
            .create_input(
                profile(),
                real(1.0),
                real(0.0),
                0,
                Some(RuledSurfaceDirection::ConstructionAxis {
                    axis,
                    direction: Vector3::new(0.0, 0.0, 1.0),
                }),
            )
            .unwrap();
        assert_eq!(
            input.ruled_surface_type(),
            RuledSurfaceTypes::DirectionRuledSurfaceType
        );
        assert!(input.direction().is_some());
        // The recorded variant keeps the code in the sink.
        clear_last_error();
        create_ruled_surface_input(&comp, None, real(1.0), real(0.0), 0, None).unwrap_err();
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn direction_reads_null_unless_the_type_is_direction() {
        let comp = Component::new();
        let mut input = RuledSurfaceFeatureInput::new();
        let axis = ConstructionAxisId(ComponentId::NULL, 2);
        assert!(
            input
                .set_direction(
                    &comp,
                    Some(RuledSurfaceDirection::ConstructionAxis {
                        axis,
                        direction: Vector3::new(1.0, 0.0, 0.0),
                    }),
                )
                .unwrap()
        );
        assert!(input.direction().is_some());
        input.set_ruled_surface_type(1).unwrap();
        assert!(
            input.direction().is_none(),
            "Normal type hides the direction"
        );
        input.set_ruled_surface_type(2).unwrap();
        assert!(input.direction().is_some());
        assert!(matches!(
            input.set_direction(&comp, None),
            Err(FeatureError::NullArgument("direction"))
        ));
        // A face of an unregistered body does not resolve: false, no error.
        assert!(
            !input
                .set_direction(
                    &comp,
                    Some(RuledSurfaceDirection::BRepFace {
                        body: BodyId::new(77),
                        face: FaceId::new(0),
                    }),
                )
                .unwrap()
        );
    }

    #[test]
    fn the_free_edge_strip_fixture() {
        // §22.1 items 46/49: the free edge x = −2 of the square patch, tangent
        // rule, distance 1, angle 0, NewBody: one coplanar strip x = −3…−2 of
        // area 4.
        let mut comp = Component::new();
        let (body, edge) = square_patch(&mut comp);
        let input = strip_input(&comp, body, edge);
        let id = add_ruled_surface(&mut comp, &input).unwrap();
        let computed = compute_ruled_surface(&comp, id).unwrap();
        assert!((computed.area - 4.0).abs() < 1e-12);
        assert_eq!(computed.strip_faces, 1);
        assert_eq!(computed.corner_faces, 0);
        assert!((sheet_area(&computed.topology).unwrap() - 4.0).abs() < 1e-12);
        let xs: Vec<f64> = computed
            .topology
            .parts()
            .vertices
            .iter()
            .map(|v| v.point.x)
            .collect();
        assert!(
            xs.iter()
                .all(|x| (*x + 2.0).abs() < 1e-12 || (*x + 3.0).abs() < 1e-12)
        );
        assert!(
            computed
                .topology
                .parts()
                .vertices
                .iter()
                .all(|v| v.point.z.abs() < 1e-12),
            "the strip is coplanar with the patch"
        );
        assert!(
            comp.ruled_surface_state(id)
                .unwrap()
                .new_component_occurrence()
                .is_none()
        );
    }

    #[test]
    fn new_component_gives_the_same_strip_and_one_occurrence() {
        let mut comp = Component::new();
        let (body, edge) = square_patch(&mut comp);
        let mut input = strip_input(&comp, body, edge);
        input.set_operation(4).unwrap();
        let id = add_ruled_surface(&mut comp, &input).unwrap();
        let computed = compute_ruled_surface(&comp, id).unwrap();
        assert!((computed.area - 4.0).abs() < 1e-12);
        assert!(
            comp.ruled_surface_state(id)
                .unwrap()
                .new_component_occurrence()
                .is_some()
        );
    }

    #[test]
    fn the_feature_reads_back_its_members_and_parameters() {
        let mut comp = Component::new();
        let (body, edge) = square_patch(&mut comp);
        let input = strip_input(&comp, body, edge);
        let id = add_ruled_surface(&mut comp, &input).unwrap();
        let view = RuledSurfaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.id(), id);
        assert_eq!(comp.feature(id).unwrap().name(), "SurfaceRuled1");
        assert_eq!(
            view.ruled_surface_type(),
            Some(RuledSurfaceTypes::TangentRuledSurfaceType)
        );
        assert_eq!(view.alternate_face(), Some(false));
        assert_eq!(
            view.corner_type(),
            Some(RuledSurfaceCornerTypes::RoundedRuledSurfaceCornerType)
        );
        assert!(view.direction().is_none());
        assert_eq!(view.distance().unwrap().role(), "ruledDistance");
        assert_eq!(view.distance().unwrap().expression(), "1");
        assert_eq!(view.angle().unwrap().role(), "ruledAngle");
        assert_eq!(view.angle().unwrap().name(), "d2");
        assert!(matches!(
            view.profile(),
            Some(RuledSurfaceProfile::Edges(e)) if e.len() == 1
        ));
        assert_eq!(RuledSurfaceFeatures::new(&comp).count(), 1);
        assert!(
            RuledSurfaceFeatures::new(&comp)
                .item_by_name("SurfaceRuled1")
                .is_some()
        );
        assert!(
            RuledSurfaceFeatures::new(&comp)
                .item_by_name("nope")
                .is_none()
        );
        assert_eq!(
            RuledSurfaceFeatures::new(&comp).item(1).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    #[test]
    fn a_direct_design_stores_nothing() {
        let mut comp = Component::new_direct();
        let (body, edge) = square_patch(&mut comp);
        let input = strip_input(&comp, body, edge);
        add_ruled_surface(&mut comp, &input).unwrap();
        let view = RuledSurfaceFeatures::new(&comp).item(0).unwrap();
        assert!(view.profile().is_none());
        assert!(view.distance().is_none());
        assert!(view.angle().is_none());
        assert!(view.ruled_surface_type().is_none());
    }

    #[test]
    fn add_rejects_an_incomplete_input() {
        let mut comp = Component::new();
        let err = add_ruled_surface(&mut comp, &RuledSurfaceFeatureInput::new()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        // Direction type with no direction entity: code 3.
        let (body, edge) = square_patch(&mut comp);
        let mut input = strip_input(&comp, body, edge);
        input.set_ruled_surface_type(2).unwrap();
        let err = add_ruled_surface(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn the_gated_setters_need_the_roll_back() {
        let mut comp = Component::new();
        let (body, edge) = square_patch(&mut comp);
        let input = strip_input(&comp, body, edge);
        let id = add_ruled_surface(&mut comp, &input).unwrap();
        let gate = FeatureErrorCode::BadApiCallError;
        assert_eq!(
            RuledSurfaceFeature::set_alternate_face(&mut comp, id, true)
                .unwrap_err()
                .code(),
            gate
        );
        assert_eq!(
            RuledSurfaceFeature::set_corner_type(&mut comp, id, 1)
                .unwrap_err()
                .code(),
            gate
        );
        assert_eq!(
            RuledSurfaceFeature::set_ruled_surface_type(&mut comp, id, 1)
                .unwrap_err()
                .code(),
            gate
        );
        let profile = RuledSurfaceProfile::Edges(vec![BRepEdgeRef { body, edge }]);
        assert_eq!(
            RuledSurfaceFeature::set_profile(&mut comp, id, Some(profile.clone()))
                .unwrap_err()
                .code(),
            gate
        );
        let axis = RuledSurfaceDirection::ConstructionAxis {
            axis: ConstructionAxisId(ComponentId::NULL, 3),
            direction: Vector3::new(0.0, 0.0, 1.0),
        };
        assert_eq!(
            RuledSurfaceFeature::set_direction(&mut comp, id, Some(axis))
                .unwrap_err()
                .code(),
            gate
        );
        // Argument checks run before the gate.
        assert!(matches!(
            RuledSurfaceFeature::set_profile(&mut comp, id, None),
            Err(FeatureError::NullArgument("profile"))
        ));
        assert!(matches!(
            RuledSurfaceFeature::set_corner_type(&mut comp, id, 7),
            Err(FeatureError::EnumOutOfRange("cornerType"))
        ));
        comp.roll_to(id).unwrap();
        RuledSurfaceFeature::set_alternate_face(&mut comp, id, true).unwrap();
        RuledSurfaceFeature::set_corner_type(&mut comp, id, 1).unwrap();
        assert!(RuledSurfaceFeature::set_direction(&mut comp, id, Some(axis)).unwrap());
        let view = RuledSurfaceFeature::new(&comp, id);
        assert_eq!(view.alternate_face(), Some(true));
        assert_eq!(
            view.corner_type(),
            Some(RuledSurfaceCornerTypes::MiteredRuledSurfaceCornerType)
        );
        assert_eq!(
            view.ruled_surface_type(),
            Some(RuledSurfaceTypes::DirectionRuledSurfaceType)
        );
        assert_eq!(view.direction(), Some(axis));
        RuledSurfaceFeature::set_ruled_surface_type(&mut comp, id, 0).unwrap();
        assert!(RuledSurfaceFeature::new(&comp, id).direction().is_none());
        assert!(RuledSurfaceFeature::set_profile(&mut comp, id, Some(profile)).unwrap());
    }

    #[test]
    fn an_edge_chain_whose_first_edge_runs_backwards_still_chains() {
        // The free edges x = −2 and y = 2 of the square patch meet at
        // (−2, 2); the chain order puts x = −2 first, whatever way the body
        // stores it, and the second edge is joined at the shared corner.
        let mut comp = Component::new();
        let (body, left) = square_patch(&mut comp);
        let top = comp
            .body_geometry(body)
            .unwrap()
            .edges()
            .into_iter()
            .find(|e| {
                let g = comp.body_geometry(body).unwrap();
                let edge = g.edge(*e).unwrap();
                g.vertex(edge.start).unwrap().point.y == 2.0
                    && g.vertex(edge.end).unwrap().point.y == 2.0
            })
            .unwrap();
        for chain in [vec![left, top], vec![top, left]] {
            let profile = RuledSurfaceProfile::Edges(
                chain
                    .iter()
                    .map(|&edge| BRepEdgeRef { body, edge })
                    .collect(),
            );
            let mut input = RuledSurfaceFeatures::new(&comp)
                .create_input(
                    Some(profile),
                    Some(ValueInput::Real(1.0)),
                    Some(ValueInput::Real(0.0)),
                    0,
                    None,
                )
                .unwrap();
            input.set_corner_type(1).unwrap();
            let id = add_ruled_surface(&mut comp, &input).unwrap();
            let computed = compute_ruled_surface(&comp, id).unwrap();
            // Two mitered strips of width 1 along edges of length 4: the
            // corner fill is dropped and the strips touch at the corner.
            assert_eq!(computed.strip_faces, 2);
            assert!((computed.area - 8.0).abs() < 1e-12, "{}", computed.area);
            assert_eq!(computed.topology.parts().shells.len(), 2);
        }
    }

    #[test]
    fn the_normal_rule_rises_along_the_face_normal() {
        let mut comp = Component::new();
        let (body, edge) = square_patch(&mut comp);
        let mut input = strip_input(&comp, body, edge);
        input.set_ruled_surface_type(1).unwrap();
        let id = add_ruled_surface(&mut comp, &input).unwrap();
        let computed = compute_ruled_surface(&comp, id).unwrap();
        assert!((computed.area - 4.0).abs() < 1e-12);
        assert!(
            computed
                .topology
                .parts()
                .vertices
                .iter()
                .all(|v| (v.point.x + 2.0).abs() < 1e-12),
            "the strip stands on the edge, normal to the patch"
        );
        let zmax = computed
            .topology
            .parts()
            .vertices
            .iter()
            .map(|v| v.point.z)
            .fold(f64::MIN, f64::max);
        assert!((zmax - 1.0).abs() < 1e-12);
    }

    /// A closed 4 × 4 sketch square in the XY plane (counter-clockwise about +Z).
    fn square_profile(comp: &mut Component) -> ProfileId {
        comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: p(0.0, 0.0, 0.0),
            shape: ProfileShape::Polygon {
                points: vec![
                    p(-2.0, -2.0, 0.0),
                    p(2.0, -2.0, 0.0),
                    p(2.0, 2.0, 0.0),
                    p(-2.0, 2.0, 0.0),
                ],
                closed: true,
            },
        })
    }

    /// The boundary of the square patch as an edge profile, in loop order.
    fn patch_chain(comp: &mut Component) -> RuledSurfaceProfile {
        let (body, _) = square_patch(comp);
        let edges = comp.body_geometry(body).unwrap().edges();
        RuledSurfaceProfile::Edges(
            edges
                .into_iter()
                .map(|edge| BRepEdgeRef { body, edge })
                .collect(),
        )
    }

    /// Tangent strips around the square patch's boundary.
    fn patch_ruled(comp: &mut Component, corner: i32, angle: f64) -> RuledSurfaceComputed {
        let profile = patch_chain(comp);
        let mut input = RuledSurfaceFeatures::new(comp)
            .create_input(
                Some(profile),
                Some(ValueInput::Real(1.0)),
                Some(ValueInput::Real(angle)),
                0,
                None,
            )
            .unwrap();
        input.set_corner_type(corner).unwrap();
        let id = add_ruled_surface(comp, &input).unwrap();
        compute_ruled_surface(comp, id).unwrap()
    }

    fn sketch_ruled(comp: &mut Component, corner: i32) -> RuledSurfaceComputed {
        patch_ruled(comp, corner, 0.0)
    }

    #[test]
    fn rounded_corners_fill_the_outer_corners_with_sectors() {
        // Tangent strips of width 1 around the 4 × 4 square: four strips of
        // area 4 and four quarter discs of radius 1.
        let mut comp = Component::new();
        let computed = sketch_ruled(&mut comp, 0);
        assert_eq!(computed.strip_faces, 4);
        assert_eq!(computed.corner_faces, 4);
        assert!((computed.area - (16.0 + std::f64::consts::PI)).abs() < 1e-12);
    }

    #[test]
    fn mitered_corners_drop_the_corner_fills() {
        // The mitered sheet is the rounded one without its three-edged fill
        // faces: the four strips touch at the corner vertices only.
        let mut comp = Component::new();
        let computed = sketch_ruled(&mut comp, 1);
        assert_eq!(computed.strip_faces, 4);
        assert_eq!(computed.corner_faces, 0);
        assert!((computed.area - 16.0).abs() < 1e-12);
        assert_eq!(computed.topology.parts().faces.len(), 4);
    }

    #[test]
    fn rounded_fills_are_three_edged_faces() {
        let mut comp = Component::new();
        let computed = sketch_ruled(&mut comp, 0);
        let topo = &computed.topology;
        assert_eq!(topo.parts().faces.len(), 8);
        let three_edged = topo
            .parts()
            .faces
            .iter()
            .enumerate()
            .filter(|(i, _)| {
                let face = cw_topology::FaceId::new(*i as u32);
                topo.face_loops(face)
                    .iter()
                    .map(|l| topo.loop_coedges(*l).len())
                    .sum::<usize>()
                    == 3
            })
            .count();
        assert_eq!(three_edged, 4);
    }

    /// A ruled surface of a sketch profile with the given type, angle and
    /// direction.
    fn sketch_sheet(
        comp: &mut Component,
        shape: ProfileShape,
        kind: i32,
        angle: f64,
    ) -> Result<RuledSurfaceComputed, FeatureError> {
        let pid = comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: p(0.0, 0.0, 0.0),
            shape,
        });
        let input = RuledSurfaceFeatures::new(comp)
            .create_input(
                Some(RuledSurfaceProfile::Sketch(pid)),
                Some(ValueInput::Real(1.0)),
                Some(ValueInput::Real(angle)),
                kind,
                None,
            )
            .unwrap();
        let id = add_ruled_surface(comp, &input)?;
        compute_ruled_surface(comp, id)
    }

    #[test]
    fn a_direction_rule_without_an_entity_derives_it_from_a_sketch() {
        // The square's plane normal (+Z) is the direction: the strips are a
        // straight extrusion of height 1.
        let mut comp = Component::new();
        let square = ProfileShape::Polygon {
            points: vec![
                p(-2.0, -2.0, 0.0),
                p(2.0, -2.0, 0.0),
                p(2.0, 2.0, 0.0),
                p(-2.0, 2.0, 0.0),
            ],
            closed: true,
        };
        let computed = sketch_sheet(&mut comp, square, 2, 0.0).unwrap();
        assert!((computed.area - 16.0).abs() < 1e-12);
        assert_eq!(computed.corner_faces, 0);
        let zmax = computed
            .topology
            .parts()
            .vertices
            .iter()
            .map(|v| v.point.z)
            .fold(f64::MIN, f64::max);
        assert!((zmax - 1.0).abs() < 1e-12);
        // A single open line has no area: the direction is +Z as well.
        let line = ProfileShape::Polygon {
            points: vec![p(0.0, 0.0, 0.0), p(3.0, 0.0, 0.0)],
            closed: false,
        };
        let computed = sketch_sheet(&mut comp, line, 2, 0.0).unwrap();
        assert!((computed.area - 3.0).abs() < 1e-12);
    }

    #[test]
    fn a_direction_rule_with_an_angle_tilts_outward_and_fills_with_cones() {
        // The square seen from +Z runs counter-clockwise, so t × v points
        // out of it; each ruling leans out by the angle from +Z. Each strip
        // is a 4 × 1 rectangle (both rulings of a straight edge agree), and
        // each corner a quarter of the cone of slant 1 and radius sin a.
        let a = 0.3_f64;
        let mut comp = Component::new();
        let square = ProfileShape::Polygon {
            points: vec![
                p(-2.0, 2.0, 0.0),
                p(2.0, 2.0, 0.0),
                p(2.0, -2.0, 0.0),
                p(-2.0, -2.0, 0.0),
            ],
            closed: true,
        };
        let computed = sketch_sheet(&mut comp, square, 2, a).unwrap();
        assert_eq!(computed.corner_faces, 4);
        let strips = 4.0 * 4.0;
        let corners = 4.0 * 0.5 * a.sin() * std::f64::consts::FRAC_PI_2;
        assert!((computed.area - (strips + corners)).abs() < 1e-9);
        let xmax = computed
            .topology
            .parts()
            .vertices
            .iter()
            .map(|v| v.point.x)
            .fold(f64::MIN, f64::max);
        assert!((xmax - (2.0 + a.sin())).abs() < 1e-12);
    }

    #[test]
    fn a_sketch_circle_with_a_direction_gives_a_cylinder_or_a_cone() {
        let mut comp = Component::new();
        let circle = || ProfileShape::Circle {
            center: p(0.0, 0.0, 0.0),
            radius: 2.0,
        };
        let computed = sketch_sheet(&mut comp, circle(), 2, 0.0).unwrap();
        assert!((computed.area - 4.0 * std::f64::consts::PI).abs() < 1e-12);
        assert!(matches!(
            computed.topology.parts().faces[0].surface,
            cw_geom::Surface::Cylinder(_)
        ));
        let a = 0.25_f64;
        let computed = sketch_sheet(&mut comp, circle(), 2, a).unwrap();
        let expected = std::f64::consts::TAU * (2.0 + 0.5 * a.sin());
        assert!((computed.area - expected).abs() < 1e-12);
        assert!(matches!(
            computed.topology.parts().faces[0].surface,
            cw_geom::Surface::Cone(_)
        ));
        // The Tangent rule has no face to rule from on a sketch circle.
        assert_eq!(
            sketch_sheet(&mut comp, circle(), 0, 0.0)
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    #[test]
    fn a_circular_edge_rules_into_an_annulus_a_cylinder_or_a_cone() {
        // A disc sheet of radius 2 in the XY plane bounded by one circle.
        let mut comp = Component::new();
        let mut b = BodyBuilder::new().unwrap();
        let z = Vector3::new(0.0, 0.0, 1.0);
        let circle = b
            .circle_through(p(0.0, 0.0, 0.0), z, p(2.0, 0.0, 0.0))
            .unwrap();
        let shell = b.shell(false, false).unwrap();
        let plane = cw_geom::Plane::create(p(0.0, 0.0, 0.0), z).unwrap();
        b.face(
            shell,
            cw_geom::Surface::Plane(plane),
            &[vec![(circle, true)]],
        )
        .unwrap();
        let mut body = BRepBody::new_empty();
        *body.topology_mut() = b.finish().unwrap();
        let id = BodyId::new(41);
        comp.register_body_geometry(id, body);
        let sheet = |comp: &mut Component, kind: i32, angle: f64| {
            let input = RuledSurfaceFeatures::new(comp)
                .create_input(
                    Some(RuledSurfaceProfile::Edges(vec![BRepEdgeRef {
                        body: id,
                        edge: circle,
                    }])),
                    Some(ValueInput::Real(1.0)),
                    Some(ValueInput::Real(angle)),
                    kind,
                    None,
                )
                .unwrap();
            let f = add_ruled_surface(comp, &input).unwrap();
            compute_ruled_surface(comp, f).unwrap()
        };
        let pi = std::f64::consts::PI;
        // Tangent: the annulus between radii 2 and 3.
        let annulus = sheet(&mut comp, 0, 0.0);
        assert!((annulus.area - pi * 5.0).abs() < 1e-12);
        assert!(matches!(
            annulus.topology.parts().faces[0].surface,
            cw_geom::Surface::Plane(_)
        ));
        // Normal: the cylinder of radius 2 and height 1.
        let cylinder = sheet(&mut comp, 1, 0.0);
        assert!((cylinder.area - 4.0 * pi).abs() < 1e-12);
        assert!(matches!(
            cylinder.topology.parts().faces[0].surface,
            cw_geom::Surface::Cylinder(_)
        ));
        // Tangent at an angle: a cone of slant 1 from radius 2 to 2 + cos a.
        let a = 0.5_f64;
        let cone = sheet(&mut comp, 0, a);
        assert!((cone.area - std::f64::consts::TAU * (2.0 + 0.5 * a.cos())).abs() < 1e-12);
        assert!(matches!(
            cone.topology.parts().faces[0].surface,
            cw_geom::Surface::Cone(_)
        ));
    }

    #[test]
    fn tangent_and_normal_rules_need_a_face_under_a_sketch_profile() {
        // A sketch profile, open or closed, reaches the build as a bare wire:
        // add fails with code 3.
        let mut comp = Component::new();
        for kind in [0, 1] {
            for closed in [false, true] {
                let shape = ProfileShape::Polygon {
                    points: vec![p(0.0, 0.0, 0.0), p(3.0, 0.0, 0.0), p(3.0, 2.0, 0.0)],
                    closed,
                };
                let err = sketch_sheet(&mut comp, shape, kind, 0.0).unwrap_err();
                assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
                assert!(matches!(err, FeatureError::RequestFailedRuntime(_)));
            }
        }
        assert_eq!(RuledSurfaceFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn tilted_tangent_rulings_fill_their_corners_in_the_ruling_plane() {
        // A tangent angle lifts every ruling out of the profile plane; the
        // corner fill is the flat sector between the two rulings.
        let a = 0.4_f64;
        let mut comp = Component::new();
        let computed = patch_ruled(&mut comp, 0, a);
        assert_eq!(computed.corner_faces, 4);
        // Two rulings (cos a, 0, sin a) and (0, cos a, sin a) span the angle
        // acos(sin² a).
        let psi = (a.sin() * a.sin()).acos();
        let expected = 16.0 + 4.0 * 0.5 * psi;
        assert!((computed.area - expected).abs() < 1e-12);
    }

    #[test]
    fn edge_faces_follow_the_kernel_order() {
        // The shared edge of two faces: the face of the initial co-edge comes
        // first when that co-edge runs forward, the partner's first when it
        // is reversed.
        let n = Vector3::new(0.0, 0.0, 1.0);
        let left = PlanarFace::polygon(
            n,
            vec![vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(1.0, 1.0, 0.0),
                p(0.0, 1.0, 0.0),
            ]],
        );
        let right = PlanarFace::polygon(
            n,
            vec![vec![
                p(1.0, 0.0, 0.0),
                p(2.0, 0.0, 0.0),
                p(2.0, 1.0, 0.0),
                p(1.0, 1.0, 0.0),
            ]],
        );
        let topo = build_topology(&[ShellSpec {
            faces: vec![left, right],
            closed: false,
            void: false,
        }])
        .unwrap();
        // The shared edge x = 1 was created by the first face, traversed
        // (1,0)→(1,1) forward there.
        let shared = (0..topo.parts().edges.len())
            .map(|i| EdgeId::new(u32::try_from(i).unwrap()))
            .find(|e| topo.edge_coedges(*e).len() == 2)
            .unwrap();
        let first = topo.coedge(topo.edge_coedges(shared)[0]).unwrap();
        assert!(first.forward);
        assert_eq!(
            ordered_edge_faces(&topo, shared),
            vec![FaceId::new(0), FaceId::new(1)]
        );
        // Build the faces the other way round: the edge is created by the
        // right face, which traverses it (1,1)→(1,0); the edge stores it
        // forward, so the initial co-edge is forward again and its face first.
        let mut parts = topo.parts().clone();
        parts.coedges[topo.edge_coedges(shared)[0].index() as usize].forward = false;
        parts.coedges[topo.edge_coedges(shared)[1].index() as usize].forward = true;
        let flipped = Topology::from_parts(parts);
        assert_eq!(
            ordered_edge_faces(&flipped, shared),
            vec![FaceId::new(1), FaceId::new(0)]
        );
    }

    #[test]
    fn alternate_face_picks_the_second_face_of_an_interior_edge() {
        // Two coplanar faces sharing the edge x = 1: the tangent strip lies
        // on the side away from the reference face.
        let mut comp = Component::new();
        let n = Vector3::new(0.0, 0.0, 1.0);
        let left = PlanarFace::polygon(
            n,
            vec![vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(1.0, 1.0, 0.0),
                p(0.0, 1.0, 0.0),
            ]],
        );
        let right = PlanarFace::polygon(
            n,
            vec![vec![
                p(1.0, 0.0, 0.0),
                p(3.0, 0.0, 0.0),
                p(3.0, 1.0, 0.0),
                p(1.0, 1.0, 0.0),
            ]],
        );
        let topo = build_topology(&[ShellSpec {
            faces: vec![left, right],
            closed: false,
            void: false,
        }])
        .unwrap();
        let shared = (0..topo.parts().edges.len())
            .map(|i| EdgeId::new(u32::try_from(i).unwrap()))
            .find(|e| topo.edge_coedges(*e).len() == 2)
            .unwrap();
        let mut body = BRepBody::new_empty();
        *body.topology_mut() = topo;
        let body_id = BodyId::new(41);
        comp.register_body_geometry(body_id, body);
        let profile = RuledSurfaceProfile::Edges(vec![BRepEdgeRef {
            body: body_id,
            edge: shared,
        }]);
        let x_span = |comp: &mut Component, alternate: bool| {
            let mut input = RuledSurfaceFeatures::new(comp)
                .create_input(
                    Some(profile.clone()),
                    Some(ValueInput::Real(0.5)),
                    Some(ValueInput::Real(0.0)),
                    0,
                    None,
                )
                .unwrap();
            input.set_alternate_face(alternate);
            let id = add_ruled_surface(comp, &input).unwrap();
            let computed = compute_ruled_surface(comp, id).unwrap();
            let xs: Vec<f64> = computed
                .topology
                .parts()
                .vertices
                .iter()
                .map(|v| v.point.x)
                .collect();
            (
                xs.iter().copied().fold(f64::MAX, f64::min),
                xs.iter().copied().fold(f64::MIN, f64::max),
            )
        };
        // Reference = the left face (first): the strip grows to x = 1.5.
        assert_eq!(x_span(&mut comp, false), (1.0, 1.5));
        // Reference = the right face (alternate): the strip grows to x = 0.5.
        assert_eq!(x_span(&mut comp, true), (0.5, 1.0));
    }

    #[test]
    fn a_zero_distance_fails_add() {
        let mut comp = Component::new();
        let (body, edge) = square_patch(&mut comp);
        let mut input = strip_input(&comp, body, edge);
        input.set_distance(Some(ValueInput::Real(0.0))).unwrap();
        assert_eq!(
            add_ruled_surface(&mut comp, &input).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    #[test]
    fn a_direction_rule_orients_an_open_wire_about_its_box_centre() {
        // An L-shaped open wire (0,0) → (4,0) → (4,3) with v = +Z: about the
        // centre of its box the wire turns counter-clockwise, so it is kept;
        // reversed it is turned back. Either way the outward side of an
        // angled ruling is t × v.
        let a = 0.3_f64;
        for points in [
            vec![p(0.0, 0.0, 0.0), p(4.0, 0.0, 0.0), p(4.0, 3.0, 0.0)],
            vec![p(4.0, 3.0, 0.0), p(4.0, 0.0, 0.0), p(0.0, 0.0, 0.0)],
        ] {
            let mut comp = Component::new();
            let shape = ProfileShape::Polygon {
                points,
                closed: false,
            };
            let computed = sketch_sheet(&mut comp, shape, 2, a).unwrap();
            // Running (0,0) → (4,0), t × v = (0, −1, 0): the first strip
            // leans toward −y.
            let ymin = computed
                .topology
                .parts()
                .vertices
                .iter()
                .map(|v| v.point.y)
                .fold(f64::MAX, f64::min);
            assert!((ymin + a.sin()).abs() < 1e-12);
        }
    }
}
