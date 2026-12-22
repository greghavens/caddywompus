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
//!   `distance` and `angle` are `ModelParameter`s (provisional roles
//!   `rDistance`, `rAngle` — the persisted field names; `UNCERTAIN.md`).
//!   Direct designs have a direct branch: the feature gets no timeline node,
//!   no stored state and no parameters (§1.8).
//! - Fixture (§22.1 items 46/49): the free edge x = −2 of the square patch
//!   [−2,2]², tangent rule, distance 1, angle 0, NewBody gives one coplanar
//!   strip x = −3…−2 of area 4; NewComponent gives the same strip and one new
//!   occurrence of the new component.
//!
//! The compute ([`compute_ruled_surface`]) builds the sheet from straight
//! profile edges: one planar strip per edge, ruled along the edge's ruling
//! vector, and the corner treatment between consecutive strips whose rulings
//! differ (a circular sector for a rounded corner that opens, the meeting
//! point of the two offset lines for a mitered corner or a corner that
//! closes). Curved profile edges, corners whose rulings leave the plane of
//! the two edges and the direction rule with a nonzero angle are outside what
//! this layer settles (`UNCERTAIN.md`).

use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, EdgeId, FaceId, Topology};

use crate::assembly::OccurrenceId;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
use crate::extrude::{FeatureOperations, ProfileId, ProfileShape, value_text};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::{ModelParameter, ParamId};
use crate::polyhedral::{
    POINT_TOL, PlanarFace, Segment, ShellSpec, build_topology, newell, same_point, signed_area,
};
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

    /// `profile` (set): a null profile fails with code 3; an edge profile with
    /// no edges reports failure (false) without an error.
    ///
    /// # Errors
    /// Code 3 for a null profile.
    pub fn set_profile(
        &mut self,
        profile: Option<RuledSurfaceProfile>,
    ) -> Result<bool, FeatureError> {
        let Some(profile) = profile else {
            return Err(FeatureError::NullArgument("profile"));
        };
        if matches!(&profile, RuledSurfaceProfile::Edges(edges) if edges.is_empty()) {
            return Ok(false);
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

/// The roles the family allocates, in order (provisional: the persisted field
/// names, `UNCERTAIN.md`).
const RULED_ROLES: [&str; 2] = ["rDistance", "rAngle"];

/// `RuledSurfaceFeatures.add(input)` (§9.5): creates the feature; failures
/// are recorded in the last-error sink.
///
/// # Errors
/// Code 2 for an input without a profile, a distance or an angle; code 3 for
/// a Direction type without a direction; code 3 for a removed body or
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
            return Ok(false);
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
    /// The corner faces (rounded corners that open).
    pub corner_faces: usize,
    /// The built sheet: one open shell.
    pub topology: Topology,
}

/// One straight profile edge with its reference frame.
#[derive(Clone, Copy, Debug)]
struct RuledEdge {
    start: Point3,
    end: Point3,
    /// The outward unit normal of the reference face.
    normal: Vector3,
    /// The unit direction in the reference face, perpendicular to the edge,
    /// pointing away from the face.
    outward: Vector3,
}

/// The straight edges of a profile with their reference frames, in chain
/// order, and whether the chain is closed.
fn resolve_profile(
    comp: &Component,
    profile: &RuledSurfaceProfile,
    alternate: bool,
) -> Result<(Vec<RuledEdge>, bool), FeatureError> {
    match profile {
        RuledSurfaceProfile::Sketch(pid) => {
            let geometry = comp.profile(*pid).ok_or(FeatureError::InternalValidation(
                "the ruled-surface profile does not resolve",
            ))?;
            let ProfileShape::Polygon { points, closed } = &geometry.shape else {
                return Err(FeatureError::InternalValidation(
                    "a curved ruled-surface profile is not settled at this layer",
                ));
            };
            let normal =
                geometry
                    .normal
                    .try_normalized()
                    .ok_or(FeatureError::InternalValidation(
                        "the profile has no normal",
                    ))?;
            // For a closed profile the region is the reference face: the
            // outward side is the one away from the region. An open sketch
            // profile has no region; its outward side is to the right of the
            // travel direction (`UNCERTAIN.md`).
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
                    normal,
                    outward,
                });
            }
            Ok((edges, *closed))
        }
        RuledSurfaceProfile::Edges(refs) => {
            let mut edges: Vec<RuledEdge> = refs
                .iter()
                .map(|r| brep_edge_frame(comp, *r, alternate))
                .collect::<Result<_, _>>()?;
            // The first edge runs toward the second: flip it when its start
            // is the end it shares with the second edge.
            if edges.len() >= 2
                && (same_point(edges[0].start, edges[1].start)
                    || same_point(edges[0].start, edges[1].end))
            {
                let first = &mut edges[0];
                std::mem::swap(&mut first.start, &mut first.end);
            }
            // Every later edge continues the chain from the previous end.
            for i in 1..edges.len() {
                let tail = edges[i - 1].end;
                let edge = &mut edges[i];
                if same_point(edge.end, tail) {
                    std::mem::swap(&mut edge.start, &mut edge.end);
                } else if !same_point(edge.start, tail) {
                    return Err(FeatureError::InternalValidation(
                        "the ruled-surface edges do not form one chain",
                    ));
                }
            }
            let closed = edges.len() >= 2
                && same_point(edges.last().map_or(edges[0].end, |e| e.end), edges[0].start);
            Ok((edges, closed))
        }
    }
}

/// The reference frame of a straight BRep edge: the reference face is the
/// first of the edge's faces in kernel order, or the second when
/// `alternate` is set and the edge has two.
fn brep_edge_frame(
    comp: &Component,
    edge: BRepEdgeRef,
    alternate: bool,
) -> Result<RuledEdge, FeatureError> {
    let not_settled =
        || FeatureError::InternalValidation("a ruled-surface edge does not resolve as straight");
    let body = comp.body_geometry(edge.body).ok_or_else(not_settled)?;
    let topo = body.topology();
    let (start, end) = straight_edge(comp, edge).ok_or_else(not_settled)?;
    let faces = ordered_edge_faces(topo, edge.edge);
    let face = match (faces.len(), alternate) {
        (0, _) => return Err(not_settled()),
        (1, _) | (_, false) => faces[0],
        (_, true) => faces[1],
    };
    let along = (end - start).try_normalized().ok_or_else(not_settled)?;
    // The co-edge of this edge in the reference face and its loop.
    let (coedge, loop_id) = topo
        .edge_coedges(edge.edge)
        .iter()
        .filter_map(|&c| topo.coedge(c).map(|co| (co, co.in_loop)))
        .find(|(_, l)| topo.loop_(*l).is_some_and(|lp| lp.face == face))
        .ok_or_else(not_settled)?;
    let travel = if coedge.forward { along } else { -along };
    let loops = crate::polyhedral::face_loops(topo, face).ok_or_else(not_settled)?;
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
    Ok(RuledEdge {
        start,
        end,
        normal,
        outward: -inward,
    })
}

/// Whether every shell of the topology is closed.
fn body_is_solid(topo: &Topology) -> bool {
    let shells = &topo.parts().shells;
    !shells.is_empty() && shells.iter().all(|s| s.closed)
}

/// The ruling unit vector of an edge.
fn ruling(
    edge: &RuledEdge,
    kind: RuledSurfaceTypes,
    angle: f64,
    direction: Option<(Vector3, bool)>,
) -> Result<Vector3, FeatureError> {
    let (c, s) = (angle.cos(), angle.sin());
    match kind {
        RuledSurfaceTypes::TangentRuledSurfaceType => Ok(edge.outward * c + edge.normal * s),
        RuledSurfaceTypes::NormalRuledSurfaceType => Ok(edge.normal * c + edge.outward * s),
        RuledSurfaceTypes::DirectionRuledSurfaceType => {
            let (d, from_plane) = direction.ok_or(FeatureError::InternalValidation(
                "a Direction ruled surface without a direction",
            ))?;
            if angle.abs() > 1e-12 {
                return Err(FeatureError::InternalValidation(
                    "the direction rule with a nonzero angle is not settled at this layer",
                ));
            }
            // A plane normal is negated when its dot product with the
            // reference vector (the reference face normal) is not positive.
            if from_plane && d.dot(edge.normal) <= 0.0 {
                Ok(-d)
            } else {
                Ok(d)
            }
        }
    }
}

/// Computes the ruled sheet of a parametric ruled-surface feature.
///
/// # Errors
/// Code 2 when the feature has no stored state, a parameter does not
/// evaluate, the profile does not resolve as straight edges, or a corner is
/// not settled at this layer (rulings leaving the corner plane); code 3 when
/// the distance is zero.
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
    if distance.abs() <= POINT_TOL {
        return Err(FeatureError::RequestFailed(
            "a ruled surface needs a nonzero distance",
        ));
    }
    let direction = match state.direction {
        Some(d) if state.ruled_surface_type == RuledSurfaceTypes::DirectionRuledSurfaceType => {
            Some(
                direction_vector(comp, &d).ok_or(FeatureError::InternalValidation(
                    "the ruled-surface direction does not resolve",
                ))?,
            )
        }
        _ => None,
    };
    let (edges, closed) = resolve_profile(comp, &state.profile, state.alternate_face)?;
    let rulings: Vec<Vector3> = edges
        .iter()
        .map(|e| ruling(e, state.ruled_surface_type, angle, direction))
        .collect::<Result<_, _>>()?;
    build_ruled_sheet(&edges, &rulings, closed, distance, state.corner_type)
}

/// The corner treatment at the joint between edge `i` (incoming) and edge
/// `j` (outgoing), both meeting at `vertex`.
enum Corner {
    /// The rulings agree: the strips share their offset point.
    Shared(Point3),
    /// The offset lines meet at this point: both strips end there.
    Meet(Point3),
    /// A rounded corner that opens: a circular sector about the vertex
    /// between the two offset points.
    Sector { from: Point3, to: Point3 },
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
        return Ok(Corner::Shared(end_a));
    }
    let da = (a.end - a.start).normalized();
    let db = (b.end - b.start).normalized();
    let plane = da
        .cross(db)
        .try_normalized()
        .ok_or(FeatureError::InternalValidation(
            "a ruled-surface corner between collinear edges with differing rulings",
        ))?;
    if ra.dot(plane).abs() > 1e-9 || rb.dot(plane).abs() > 1e-9 {
        return Err(FeatureError::InternalValidation(
            "a ruled-surface corner whose rulings leave the corner plane is not settled",
        ));
    }
    // The meeting point of the two offset lines: end_a + s·da = start_b + t·db.
    let w = start_b - end_a;
    let denom = da.cross(db).dot(plane);
    let s = w.cross(db).dot(plane) / denom;
    let meet = end_a + da * s;
    if s > 0.0 && corner_type == RuledSurfaceCornerTypes::RoundedRuledSurfaceCornerType {
        Ok(Corner::Sector {
            from: end_a,
            to: start_b,
        })
    } else {
        Ok(Corner::Meet(meet))
    }
}

fn build_ruled_sheet(
    edges: &[RuledEdge],
    rulings: &[Vector3],
    closed: bool,
    distance: f64,
    corner_type: RuledSurfaceCornerTypes,
) -> Result<RuledSurfaceComputed, FeatureError> {
    let n = edges.len();
    if n == 0 {
        return Err(FeatureError::InternalValidation(
            "a ruled-surface profile without edges",
        ));
    }
    // The offset points at the start and end of every strip.
    let mut starts: Vec<Point3> = (0..n)
        .map(|i| edges[i].start + rulings[i] * distance)
        .collect();
    let mut ends: Vec<Point3> = (0..n)
        .map(|i| edges[i].end + rulings[i] * distance)
        .collect();
    let mut sectors: Vec<(Point3, Point3, Point3, f64)> = Vec::new();
    let joints: Vec<(usize, usize)> = if closed {
        (0..n).map(|i| (i, (i + 1) % n)).collect()
    } else {
        (0..n.saturating_sub(1)).map(|i| (i, i + 1)).collect()
    };
    for (i, j) in joints {
        match corner(
            &edges[i],
            rulings[i],
            &edges[j],
            rulings[j],
            distance,
            corner_type,
        )? {
            Corner::Shared(p) | Corner::Meet(p) => {
                ends[i] = p;
                starts[j] = p;
            }
            Corner::Sector { from, to } => {
                let angle = rulings[i].angle_to(rulings[j]);
                sectors.push((edges[i].end, from, to, angle));
            }
        }
    }
    let mut faces = Vec::with_capacity(n + sectors.len());
    let mut area = 0.0;
    for i in 0..n {
        let quad = vec![edges[i].start, edges[i].end, ends[i], starts[i]];
        let w = newell(&quad);
        let normal = w.try_normalized().ok_or(FeatureError::InternalValidation(
            "a ruled-surface strip has no area",
        ))?;
        area += 0.5 * w.length();
        faces.push(PlanarFace::polygon(normal, vec![quad]));
    }
    for &(vertex, from, to, angle) in &sectors {
        // The sector runs vertex → strip j's start → (arc) → strip i's end,
        // opposite to both strips along their shared rulings.
        let normal = newell(&[vertex, to, from]).try_normalized().ok_or(
            FeatureError::InternalValidation("a ruled-surface corner sector has no area"),
        )?;
        area += 0.5 * angle * distance * distance;
        faces.push(PlanarFace {
            normal,
            loops: vec![vec![
                (vertex, Segment::Line),
                (to, Segment::Arc(vertex)),
                (from, Segment::Line),
            ]],
        });
    }
    let topology = build_topology(&[ShellSpec {
        faces,
        closed: false,
        void: false,
    }])?;
    Ok(RuledSurfaceComputed {
        area,
        strip_faces: n,
        corner_faces: sectors.len(),
        topology,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;
    use crate::error::{FeatureErrorCode, clear_last_error, get_last_error};
    use crate::extrude::ProfileGeometry;
    use crate::polyhedral::sheet_area;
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
        // A setter that reports failure: code 2.
        let err = features
            .create_input(
                Some(RuledSurfaceProfile::Edges(Vec::new())),
                real(1.0),
                real(0.0),
                0,
                None,
            )
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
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
        assert_eq!(comp.feature(id).unwrap().name(), "Ruled Surface1");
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
        assert_eq!(view.distance().unwrap().role(), "rDistance");
        assert_eq!(view.distance().unwrap().expression(), "1");
        assert_eq!(view.angle().unwrap().role(), "rAngle");
        assert_eq!(view.angle().unwrap().name(), "d2");
        assert!(matches!(
            view.profile(),
            Some(RuledSurfaceProfile::Edges(e)) if e.len() == 1
        ));
        assert_eq!(RuledSurfaceFeatures::new(&comp).count(), 1);
        assert!(
            RuledSurfaceFeatures::new(&comp)
                .item_by_name("Ruled Surface1")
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
            // Two mitered strips of width 1 along edges of length 4: two
            // trapezoids of area 4.5 each.
            assert_eq!(computed.strip_faces, 2);
            assert!((computed.area - 9.0).abs() < 1e-12, "{}", computed.area);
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

    fn sketch_ruled(comp: &mut Component, corner: i32) -> RuledSurfaceComputed {
        let pid = square_profile(comp);
        let mut input = RuledSurfaceFeatures::new(comp)
            .create_input(
                Some(RuledSurfaceProfile::Sketch(pid)),
                Some(ValueInput::Real(1.0)),
                Some(ValueInput::Real(0.0)),
                0,
                None,
            )
            .unwrap();
        input.set_corner_type(corner).unwrap();
        let id = add_ruled_surface(comp, &input).unwrap();
        compute_ruled_surface(comp, id).unwrap()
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
    fn mitered_corners_extend_the_strips_until_they_meet() {
        // The strips grow into trapezoids reaching the 6 × 6 square: area
        // 36 − 16.
        let mut comp = Component::new();
        let computed = sketch_ruled(&mut comp, 1);
        assert_eq!(computed.strip_faces, 4);
        assert_eq!(computed.corner_faces, 0);
        assert!((computed.area - 20.0).abs() < 1e-12);
        assert!((sheet_area(&computed.topology).unwrap() - 20.0).abs() < 1e-12);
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
    fn a_zero_distance_fails_the_compute() {
        let mut comp = Component::new();
        let (body, edge) = square_patch(&mut comp);
        let mut input = strip_input(&comp, body, edge);
        input.set_distance(Some(ValueInput::Real(0.0))).unwrap();
        let id = add_ruled_surface(&mut comp, &input).unwrap();
        assert_eq!(
            compute_ruled_surface(&comp, id).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
    }
}
