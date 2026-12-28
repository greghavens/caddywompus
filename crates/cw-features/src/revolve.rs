//! `revolve.rs`: the revolve family (M-Z §9.1).
//!
//! `RevolveFeatures` / `RevolveFeature` / `RevolveFeatureInput`. The settled
//! contracts:
//!
//! - `createInput(profile, axis, operation)`: a null profile or axis and an
//!   operation outside 0..=4 fail with code 3. The profile is one sketch
//!   profile, one planar face, or a co-planar collection of them; the axis a
//!   sketch line, a construction axis, a straight edge or a face that has an
//!   axis (cylinder, cone, torus).
//! - Input defaults: `isSolid` true, `isProjectAxis` false, no extent,
//!   `creationOccurrence` and `targetBaseFeature` null, `participantBodies`
//!   empty.
//! - `setAngleExtent(isSymmetric, angle)`: only a null angle is refused
//!   (code 3); no range check at set time. A real angle is radians. The
//!   one-sided sign picks the direction; a symmetric angle applies on both
//!   sides. `setTwoSideAngleExtent`, `setOneSideToExtent(toEntity,
//!   directionHint)` and `setTwoSideToExtent` refuse null arguments (code 3).
//! - `add` (the creation checks, in order): unset profile → code 2;
//!   `isSolid` false with an operation a surface does not allow → code 3;
//!   profiles that cannot be converted (unresolved, not planar, not
//!   co-planar, open in a solid revolve) → code 3; an unusable to-entity →
//!   code 3; an axis that cannot be resolved → code 3; a failed request →
//!   code 3 carrying the status text. No extent is not refused by the API
//!   layer: the request runs with reset parameters and fails (code 3).
//! - The full-revolve flag is set only when a one-sided or symmetric angle
//!   evaluates to exactly 360°; two-sided angles never set it. A sweep of
//!   360° or more (one-sided 450°, symmetric 180°) is a full turn: one side
//!   face per profile edge, no start or end faces. The angle parameter keeps
//!   the entered value (450° stays 450°). A symmetric extent creates two
//!   equal angle parameters.
//! - Feature setters for profile, axis, operation, participantBodies,
//!   isProjectAxis and the four extent setters need the roll-back (code 3).
//!   Setting the operation to NewComponent on an existing feature fails with
//!   code 3. Direct designs have a direct branch: no timeline node, no state.
//!
//! The compute ([`compute_revolve`]) builds the swept body of a planar
//! profile turning about a line: each profile edge off the axis sweeps one
//! side face (a plane, cylinder, cone, sphere or torus for edges in one plane
//! with the axis, an exact rational surface of revolution otherwise), a
//! partial turn adds the start and end caps, and a full turn has none. Its
//! volume is the angle times the first moment of the profile about the axis
//! taken through the profile normal, which is Pappus' rule for a co-planar
//! axis and the exact swept volume for an inclined one (§22.1: the disk of
//! radius 1 at (2, 0) about the inclined axis gives 8.82764254 unprojected
//! and π² projected at a quarter turn). A profile whose sweep would cross
//! itself (one that straddles the axis) fails the request. To-entity stops
//! on vertices, points and planes that contain the axis end the sweep at the
//! first half-plane reached in the turning direction (the direction hint
//! picks the direction); a stop on a plane off the axis or on a body fails
//! the request.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use cw_geom::Surface;
use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, FaceId, VertexId};

use crate::assembly::OccurrenceId;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{
    ExtentDefinition, ExtentEntity, ExtentKindData, GeometryIdentity, PlaneId, ValueInput, Vector3D,
};
use crate::extrude::{FeatureOperations, ProfileId, ProfileShape};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::{ModelParameter, ParamId};
use crate::polyhedral::{POINT_TOL, newell, polygon_centroid, same_point};
use crate::ruled_surface::BRepEdgeRef;
use crate::sketch_driven::SketchDrivenState;
use crate::sweep::ConstructionAxisId;

// ---------------------------------------------------------------------------
// The entities (M-Z §9.1)
// ---------------------------------------------------------------------------

/// One region of a revolve profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RevolveProfileItem {
    /// A sketch profile (closed) or an open profile (surface revolves).
    Profile(ProfileId),
    /// A planar face of a registered body.
    Face {
        /// The owning body.
        body: BodyId,
        /// The face.
        face: FaceId,
    },
}

/// The revolve axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RevolveAxis {
    /// A sketch line (raw handle) with its model-space end points.
    SketchLine {
        /// The handle.
        id: u64,
        /// The start point.
        start: Point3,
        /// The end point.
        end: Point3,
    },
    /// A construction axis.
    ConstructionAxis {
        /// The handle.
        axis: ConstructionAxisId,
        /// A point on the axis.
        origin: Point3,
        /// The direction.
        direction: Vector3,
    },
    /// A straight edge of a registered body.
    BRepEdge(BRepEdgeRef),
    /// A face that has an axis (cylinder, cone, torus).
    Face {
        /// The owning body.
        body: BodyId,
        /// The face.
        face: FaceId,
    },
}

/// A to-entity of a revolve extent: a body, a face, a vertex, a
/// construction plane or a construction point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RevolveToEntity {
    /// A body.
    Body(BodyId),
    /// A face (extended to its surface).
    Face {
        /// The owning body.
        body: BodyId,
        /// The face.
        face: FaceId,
    },
    /// A vertex.
    Vertex {
        /// The owning body.
        body: BodyId,
        /// The vertex.
        vertex: VertexId,
    },
    /// A construction plane with its geometry.
    ConstructionPlane {
        /// The handle.
        plane: PlaneId,
        /// A point on the plane.
        origin: Point3,
        /// Its normal.
        normal: Vector3,
    },
    /// A construction point (raw handle) and its position.
    ConstructionPoint {
        /// The handle.
        id: u64,
        /// The position.
        position: Point3,
    },
}

impl RevolveToEntity {
    /// The shared extent-entity class (ToEntityExtentDefinition).
    #[must_use]
    pub const fn extent_entity(self) -> ExtentEntity {
        match self {
            Self::Body(_) => ExtentEntity::BRepBody,
            Self::Face { .. } => ExtentEntity::BRepFace,
            Self::Vertex { .. } => ExtentEntity::BRepVertex,
            Self::ConstructionPlane { .. } => ExtentEntity::ConstructionPlane,
            Self::ConstructionPoint { .. } => ExtentEntity::Other,
        }
    }

    const fn identity(self) -> Option<GeometryIdentity> {
        match self {
            Self::Body(b) => Some(GeometryIdentity::Body(b)),
            Self::Face { face, .. } => Some(GeometryIdentity::Face(face)),
            Self::Vertex { vertex, .. } => Some(GeometryIdentity::Vertex(vertex)),
            Self::ConstructionPlane { plane, .. } => Some(GeometryIdentity::Plane(plane)),
            Self::ConstructionPoint { .. } => None,
        }
    }

    const fn body(self) -> Option<BodyId> {
        match self {
            Self::Body(b) | Self::Face { body: b, .. } | Self::Vertex { body: b, .. } => Some(b),
            Self::ConstructionPlane { .. } | Self::ConstructionPoint { .. } => None,
        }
    }
}

/// The extent of a revolve input (what the `set*Extent` calls stored).
#[derive(Clone, Debug, Default, PartialEq)]
pub enum RevolveExtentInput {
    /// No extent set: the request runs with reset parameters.
    #[default]
    Unset,
    /// One-sided or symmetric angle.
    Angle {
        /// Symmetric about the profile plane.
        symmetric: bool,
        /// The angle.
        angle: ValueInput,
    },
    /// Two separate angles.
    TwoSidesAngle {
        /// Side one.
        one: ValueInput,
        /// Side two.
        two: ValueInput,
    },
    /// One side up to an entity.
    OneSideTo {
        /// The entity.
        entity: RevolveToEntity,
        /// The direction hint.
        hint: Option<Vector3>,
    },
    /// Both sides up to entities.
    TwoSidesTo {
        /// Side one's entity.
        one: RevolveToEntity,
        /// Side two's entity.
        two: RevolveToEntity,
    },
}

/// The stored extent of a parametric revolve (parameters for angles).
#[derive(Clone, Debug, PartialEq)]
pub enum RevolveExtentState {
    /// No extent.
    Unset,
    /// One-sided (`against` is `None`) or symmetric (two equal parameters).
    Angle {
        /// Symmetric.
        symmetric: bool,
        /// The along angle (`rAlongAngle`).
        along: ParamId,
        /// The against angle (`rAgainstAngle`), symmetric only.
        against: Option<ParamId>,
    },
    /// Two-sided angles.
    TwoSidesAngle {
        /// Side one (`rAlongAngle`).
        one: ParamId,
        /// Side two (`rAgainstAngle`).
        two: ParamId,
    },
    /// One side to an entity.
    OneSideTo {
        /// The entity.
        entity: RevolveToEntity,
        /// The direction hint.
        hint: Option<Vector3>,
    },
    /// Both sides to entities.
    TwoSidesTo {
        /// Side one.
        one: RevolveToEntity,
        /// Side two.
        two: RevolveToEntity,
    },
}

// ---------------------------------------------------------------------------
// The input (M-Z §9.1)
// ---------------------------------------------------------------------------

/// The `RevolveFeatureInput` request object.
#[derive(Clone, Debug)]
pub struct RevolveFeatureInput {
    profile: Option<Vec<RevolveProfileItem>>,
    axis: Option<RevolveAxis>,
    operation: FeatureOperations,
    extent: RevolveExtentInput,
    is_solid: bool,
    is_project_axis: bool,
    participant_bodies: Vec<BodyId>,
    creation_occurrence: Option<OccurrenceId>,
    target_base_feature: Option<FeatureId>,
}

impl Default for RevolveFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl RevolveFeatureInput {
    /// A bare input: no profile, axis or extent; NewBody; `isSolid` true,
    /// `isProjectAxis` false (the constructor defaults).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            profile: None,
            axis: None,
            operation: FeatureOperations::NewBodyFeatureOperation,
            extent: RevolveExtentInput::Unset,
            is_solid: true,
            is_project_axis: false,
            participant_bodies: Vec::new(),
            creation_occurrence: None,
            target_base_feature: None,
        }
    }

    /// `profile` (get).
    #[must_use]
    pub fn profile(&self) -> Option<&[RevolveProfileItem]> {
        self.profile.as_deref()
    }

    /// `profile` (set): null or empty → code 3.
    ///
    /// # Errors
    /// Code 3 for a null or empty profile.
    pub fn set_profile(
        &mut self,
        profile: Option<Vec<RevolveProfileItem>>,
    ) -> Result<(), FeatureError> {
        match profile {
            Some(items) if !items.is_empty() => {
                self.profile = Some(items);
                Ok(())
            }
            _ => Err(FeatureError::NullArgument("profile")),
        }
    }

    /// `axis` (get).
    #[must_use]
    pub const fn axis(&self) -> Option<RevolveAxis> {
        self.axis
    }

    /// `axis` (set): null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null axis.
    pub fn set_axis(&mut self, axis: Option<RevolveAxis>) -> Result<(), FeatureError> {
        self.axis = Some(axis.ok_or(FeatureError::NullArgument("axis"))?);
        Ok(())
    }

    /// `operation` (get).
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// `operation` (set) from the raw integer: outside 0..=4 → code 3.
    ///
    /// # Errors
    /// Code 3 for a value out of range.
    pub fn set_operation(&mut self, value: i32) -> Result<(), FeatureError> {
        self.operation = FeatureOperations::from_api_value(value)
            .ok_or(FeatureError::EnumOutOfRange("operation"))?;
        Ok(())
    }

    /// The stored extent.
    #[must_use]
    pub const fn extent(&self) -> &RevolveExtentInput {
        &self.extent
    }

    /// `setAngleExtent(isSymmetric, angle)`: only a null angle is refused.
    ///
    /// # Errors
    /// Code 3 for a null angle.
    pub fn set_angle_extent(
        &mut self,
        symmetric: bool,
        angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let angle = angle.ok_or(FeatureError::NullArgument("angle"))?;
        self.extent = RevolveExtentInput::Angle { symmetric, angle };
        Ok(true)
    }

    /// `setTwoSideAngleExtent(angleOne, angleTwo)`: null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null angle.
    pub fn set_two_side_angle_extent(
        &mut self,
        one: Option<ValueInput>,
        two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let one = one.ok_or(FeatureError::NullArgument("angleOne"))?;
        let two = two.ok_or(FeatureError::NullArgument("angleTwo"))?;
        self.extent = RevolveExtentInput::TwoSidesAngle { one, two };
        Ok(true)
    }

    /// `setOneSideToExtent(toEntity, directionHint)`: null entity → code 3.
    ///
    /// # Errors
    /// Code 3 for a null entity.
    pub fn set_one_side_to_extent(
        &mut self,
        entity: Option<RevolveToEntity>,
        hint: Option<Vector3>,
    ) -> Result<bool, FeatureError> {
        let entity = entity.ok_or(FeatureError::NullArgument("toEntity"))?;
        self.extent = RevolveExtentInput::OneSideTo { entity, hint };
        Ok(true)
    }

    /// `setTwoSideToExtent(toEntityOne, toEntityTwo)`: null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null entity.
    pub fn set_two_side_to_extent(
        &mut self,
        one: Option<RevolveToEntity>,
        two: Option<RevolveToEntity>,
    ) -> Result<bool, FeatureError> {
        let one = one.ok_or(FeatureError::NullArgument("toEntityOne"))?;
        let two = two.ok_or(FeatureError::NullArgument("toEntityTwo"))?;
        self.extent = RevolveExtentInput::TwoSidesTo { one, two };
        Ok(true)
    }

    /// `isSolid` (get): true by default.
    #[must_use]
    pub const fn is_solid(&self) -> bool {
        self.is_solid
    }

    /// `isSolid` (set).
    pub const fn set_is_solid(&mut self, solid: bool) {
        self.is_solid = solid;
    }

    /// `isProjectAxis` (get): false by default.
    #[must_use]
    pub const fn is_project_axis(&self) -> bool {
        self.is_project_axis
    }

    /// `isProjectAxis` (set).
    pub const fn set_is_project_axis(&mut self, project: bool) {
        self.is_project_axis = project;
    }

    /// `participantBodies` (get): empty until set.
    #[must_use]
    pub fn participant_bodies(&self) -> &[BodyId] {
        &self.participant_bodies
    }

    /// `participantBodies` (set): null reads as empty (§22.1 items 42/51:
    /// unset and an explicit empty assignment behave the same).
    pub fn set_participant_bodies(&mut self, bodies: Option<Vec<BodyId>>) {
        self.participant_bodies = bodies.unwrap_or_default();
    }

    /// `creationOccurrence` (get).
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence` (set).
    pub const fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) {
        self.creation_occurrence = occurrence;
    }

    /// `targetBaseFeature` (get).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set).
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) {
        self.target_base_feature = feature;
    }
}

// ---------------------------------------------------------------------------
// The stored state
// ---------------------------------------------------------------------------

/// The stored state of a parametric revolve.
#[derive(Clone, Debug)]
pub struct RevolveState {
    profile: Vec<RevolveProfileItem>,
    axis: RevolveAxis,
    operation: FeatureOperations,
    extent: RevolveExtentState,
    is_solid: bool,
    is_project_axis: bool,
    is_full_revolve: bool,
    participant_bodies: Vec<BodyId>,
}

impl RevolveState {
    /// The profile regions.
    #[must_use]
    pub fn profile(&self) -> &[RevolveProfileItem] {
        &self.profile
    }

    /// The axis.
    #[must_use]
    pub const fn axis(&self) -> RevolveAxis {
        self.axis
    }

    /// The operation.
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// The stored extent.
    #[must_use]
    pub const fn extent(&self) -> &RevolveExtentState {
        &self.extent
    }

    /// Solid or surface revolve.
    #[must_use]
    pub const fn is_solid(&self) -> bool {
        self.is_solid
    }

    /// The axis-projection flag.
    #[must_use]
    pub const fn is_project_axis(&self) -> bool {
        self.is_project_axis
    }

    /// The full-revolve flag: set only when a one-sided or symmetric angle
    /// evaluated to exactly 360° at creation or at the last extent edit.
    #[must_use]
    pub const fn is_full_revolve(&self) -> bool {
        self.is_full_revolve
    }

    /// The participant bodies.
    #[must_use]
    pub fn participant_bodies(&self) -> &[BodyId] {
        &self.participant_bodies
    }
}

impl Component {
    /// The stored state of a live parametric revolve feature.
    #[must_use]
    pub fn revolve_state(&self, id: FeatureId) -> Option<&RevolveState> {
        match self.sketch_driven_state(id)? {
            SketchDrivenState::Revolve(state) => Some(state),
            _ => None,
        }
    }

    fn revolve_state_mut(&mut self, id: FeatureId) -> Option<&mut RevolveState> {
        match self.sketch_driven_state_mut(id)? {
            SketchDrivenState::Revolve(state) => Some(state),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// Geometry resolution
// ---------------------------------------------------------------------------

/// A resolved axis line.
#[derive(Clone, Copy, Debug)]
struct AxisLine {
    origin: Point3,
    direction: Vector3,
}

/// A resolved profile region: its plane normal, area, centroid, the points
/// that bound it (for the straddle test) and its edges (for the face count).
#[derive(Clone, Debug)]
struct Region {
    curves: Vec<cw_geom::Curve3D>,
    void: bool,
    normal: Vector3,
    origin: Point3,
    area: f64,
    centroid: Point3,
    /// Boundary points of polygon regions; empty for a circle.
    points: Vec<Point3>,
    /// A circle's radius.
    radius: Option<f64>,
    /// The boundary segments of a polygon region.
    segments: Vec<(Point3, Point3)>,
    /// The boundary loops of a polygon region, counter-clockwise about
    /// `normal` (holes clockwise); an open profile's one chain.
    loops: Vec<Vec<Point3>>,
    closed: bool,
}

fn resolve_axis(comp: &Component, axis: RevolveAxis) -> Option<AxisLine> {
    let (origin, direction) = match axis {
        RevolveAxis::SketchLine { start, end, .. } => (start, end - start),
        RevolveAxis::ConstructionAxis {
            origin, direction, ..
        } => (origin, direction),
        RevolveAxis::BRepEdge(edge) => {
            let topo = comp.body_geometry(edge.body)?.topology();
            let e = topo.edge(edge.edge)?;
            if !matches!(e.curve, Some(cw_geom::Curve3D::Line(_))) {
                return None;
            }
            let a = topo.vertex(e.start)?.point;
            let b = topo.vertex(e.end)?.point;
            (a, b - a)
        }
        RevolveAxis::Face { body, face } => {
            let f = comp.body_geometry(body)?.face(face)?;
            match &f.surface {
                Surface::Cylinder(c) => (c.origin(), c.axis()),
                Surface::Cone(c) => (c.origin(), c.axis()),
                Surface::Torus(t) => (t.origin(), t.axis()),
                _ => return None,
            }
        }
    };
    Some(AxisLine {
        origin,
        direction: direction.try_normalized()?,
    })
}

fn resolve_region(comp: &Component, item: RevolveProfileItem) -> Option<Region> {
    match item {
        RevolveProfileItem::Profile(pid) => {
            let geometry = comp.profile(pid)?;
            let normal = geometry.normal.try_normalized()?;
            match &geometry.shape {
                ProfileShape::Circle { center, radius } => Some(Region {
                    curves: Vec::new(),
                    void: false,
                    normal,
                    origin: *center,
                    area: PI * radius * radius,
                    centroid: *center,
                    points: Vec::new(),
                    radius: Some(*radius),
                    segments: Vec::new(),
                    loops: Vec::new(),
                    closed: true,
                }),
                ProfileShape::Polygon { points, closed } => {
                    let count = if *closed {
                        points.len()
                    } else {
                        points.len().saturating_sub(1)
                    };
                    let segments = (0..count)
                        .map(|i| (points[i], points[(i + 1) % points.len()]))
                        .collect();
                    let (area, centroid) = if *closed {
                        (newell(points).length() * 0.5, polygon_centroid(points)?)
                    } else {
                        (0.0, *points.first()?)
                    };
                    let mut ring = points.clone();
                    if *closed && newell(&ring).dot(normal) < 0.0 {
                        ring.reverse();
                    }
                    Some(Region {
                        curves: Vec::new(),
                        void: false,
                        normal,
                        origin: *points.first()?,
                        area,
                        centroid,
                        points: points.clone(),
                        radius: None,
                        segments,
                        loops: vec![ring],
                        closed: *closed,
                    })
                }
                ProfileShape::Unresolved => None,
            }
        }
        RevolveProfileItem::Face { body, face } => {
            let topo = comp.body_geometry(body)?.topology();
            let loops = crate::polyhedral::face_loops(topo, face)?;
            polygon_region(loops)
        }
    }
}

pub(crate) fn revolve_section(
    loops: Vec<Vec<Point3>>,
    origin: Point3,
    direction: Vector3,
    angle: f64,
) -> Result<Option<cw_brep::BRepBody>, FeatureError> {
    let Some(region) = polygon_region(loops) else {
        return Ok(None);
    };
    Ok(build_swept(
        &[region],
        &AxisLine { origin, direction },
        0.,
        angle,
        (angle - std::f64::consts::TAU).abs() < 1e-8,
        true,
    )?
    .map(cw_brep::BRepBody::from_built_topology))
}

fn polygon_region(loops: Vec<Vec<Point3>>) -> Option<Region> {
    let outer = loops.first()?;
    let normal = newell(outer).try_normalized()?;
    // Area and first moment: the outer loop minus the holes.
    let mut area = 0.0;
    let mut moment = Vector3::new(0.0, 0.0, 0.0);
    for (i, l) in loops.iter().enumerate() {
        let a = newell(l).length() * 0.5;
        let c = polygon_centroid(l)?;
        let sign = if i == 0 { 1.0 } else { -1.0 };
        area += sign * a;
        moment += c.as_vector() * (sign * a);
    }
    if area <= POINT_TOL {
        return None;
    }
    let mean = moment * (1.0 / area);
    let centroid = Point3::new(mean.x, mean.y, mean.z);
    let mut segments = Vec::new();
    let mut points = Vec::new();
    for l in &loops {
        for i in 0..l.len() {
            segments.push((l[i], l[(i + 1) % l.len()]));
            points.push(l[i]);
        }
    }
    Some(Region {
        curves: Vec::new(),
        void: false,
        normal,
        origin: outer[0],
        area,
        centroid,
        points,
        radius: None,
        segments,
        loops,
        closed: true,
    })
}

/// The linear functional whose integral over the profile, times the angle,
/// is the swept volume: `f(p) = (p − o) · (n × a)`.
fn moment_density(axis: &AxisLine, normal: Vector3, p: Point3) -> f64 {
    (p - axis.origin).dot(normal.cross(axis.direction))
}

/// Projects the axis onto the profile plane (`isProjectAxis`); `None` when
/// the axis is normal to the plane.
fn project_axis(axis: AxisLine, region: &Region) -> Option<AxisLine> {
    let n = region.normal;
    let project = |p: Point3| p - n * (p - region.origin).dot(n);
    let a = project(axis.origin);
    let b = project(axis.origin + axis.direction);
    Some(AxisLine {
        origin: a,
        direction: (b - a).try_normalized()?,
    })
}

/// The distance of `p` from the axis line.
fn distance_to_axis(axis: &AxisLine, p: Point3) -> f64 {
    let v = p - axis.origin;
    (v - axis.direction * v.dot(axis.direction)).length()
}

/// The radial vector of `p` about the axis.
fn radial(axis: &AxisLine, p: Point3) -> Vector3 {
    let v = p - axis.origin;
    v - axis.direction * v.dot(axis.direction)
}

/// The angle from radial `u` to radial `w` turning in `sign` (+1 right-hand
/// about the axis, −1 the other way), in [0, 2π).
fn turn_angle(axis: &AxisLine, u: Vector3, w: Vector3, sign: f64) -> f64 {
    let angle = axis.direction.dot(u.cross(w)).atan2(u.dot(w)) * sign;
    if angle < 0.0 { angle + TAU } else { angle }
}

// ---------------------------------------------------------------------------
// The compute
// ---------------------------------------------------------------------------

/// The computed revolve.
#[derive(Clone, Debug, PartialEq)]
pub struct RevolveComputed {
    /// The total sweep (rad), capped at a full turn.
    pub sweep: f64,
    /// Whether the result is a full turn.
    pub full_turn: bool,
    /// The solid's volume (cm³); `None` for a surface revolve.
    pub volume: Option<f64>,
    /// The side faces: one per profile edge that does not lie on the axis.
    pub side_faces: usize,
    /// The start faces (the caps on the sketch plane; the +normal side for a
    /// symmetric revolve). None for a full turn or a surface revolve.
    pub start_faces: usize,
    /// The end faces (opposite the start caps).
    pub end_faces: usize,
    /// The swept body.
    pub topology: Option<cw_topology::Topology>,
}

/// An extent with its angles evaluated (rad).
#[derive(Clone, Copy, Debug, PartialEq)]
enum ResolvedExtent {
    Unset,
    Angle {
        symmetric: bool,
        angle: f64,
    },
    TwoSidesAngle {
        one: f64,
        two: f64,
    },
    OneSideTo {
        entity: RevolveToEntity,
        hint: Option<Vector3>,
    },
    TwoSidesTo {
        one: RevolveToEntity,
        two: RevolveToEntity,
    },
}

/// Evaluates the angle parameters of a stored extent.
fn resolve_state_extent(
    comp: &Component,
    extent: &RevolveExtentState,
) -> Result<ResolvedExtent, FeatureError> {
    let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    let value = |pid: ParamId| comp.params().value(pid, &context);
    Ok(match *extent {
        RevolveExtentState::Unset => ResolvedExtent::Unset,
        RevolveExtentState::Angle {
            symmetric, along, ..
        } => ResolvedExtent::Angle {
            symmetric,
            angle: value(along)?,
        },
        RevolveExtentState::TwoSidesAngle { one, two } => ResolvedExtent::TwoSidesAngle {
            one: value(one)?,
            two: value(two)?,
        },
        RevolveExtentState::OneSideTo { entity, hint } => {
            ResolvedExtent::OneSideTo { entity, hint }
        }
        RevolveExtentState::TwoSidesTo { one, two } => ResolvedExtent::TwoSidesTo { one, two },
    })
}

/// Evaluates the angles of an input extent the way their parameters will
/// (a real is radians; an expression is read with the angle role's unit),
/// without allocating anything.
fn resolve_input_extent(
    comp: &Component,
    extent: &RevolveExtentInput,
) -> Result<ResolvedExtent, FeatureError> {
    let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    let value = |v: &ValueInput| match v {
        ValueInput::Real(r) => Ok(*r),
        ValueInput::Expression(text) => comp.params().evaluate(text, "rad", &context),
    };
    Ok(match extent {
        RevolveExtentInput::Unset => ResolvedExtent::Unset,
        RevolveExtentInput::Angle { symmetric, angle } => ResolvedExtent::Angle {
            symmetric: *symmetric,
            angle: value(angle)?,
        },
        RevolveExtentInput::TwoSidesAngle { one, two } => ResolvedExtent::TwoSidesAngle {
            one: value(one)?,
            two: value(two)?,
        },
        RevolveExtentInput::OneSideTo { entity, hint } => ResolvedExtent::OneSideTo {
            entity: *entity,
            hint: *hint,
        },
        RevolveExtentInput::TwoSidesTo { one, two } => ResolvedExtent::TwoSidesTo {
            one: *one,
            two: *two,
        },
    })
}

/// The sweep interval of an extent: (side one, side two) angles, each
/// non-negative, side one turning positively about the axis.
fn sweep_of(
    comp: &Component,
    extent: ResolvedExtent,
    axis: &AxisLine,
    reference: Point3,
) -> Result<(f64, f64), FeatureError> {
    match extent {
        ResolvedExtent::Unset => Err(FeatureError::RequestFailed(
            "the revolve has no extent: the request ran with reset parameters",
        )),
        ResolvedExtent::Angle { symmetric, angle } => {
            if symmetric {
                Ok((angle.abs(), angle.abs()))
            } else if angle >= 0.0 {
                Ok((angle, 0.0))
            } else {
                Ok((0.0, -angle))
            }
        }
        ResolvedExtent::TwoSidesAngle { one, two } => Ok((one, two)),
        ResolvedExtent::OneSideTo { entity, hint } => {
            let u = radial(axis, reference);
            let sign = match hint {
                Some(h) if h.dot(axis.direction.cross(u)) < 0.0 => -1.0,
                _ => 1.0,
            };
            let angle = stop_angle(comp, entity, axis, u, sign)?;
            if sign > 0.0 {
                Ok((angle, 0.0))
            } else {
                Ok((0.0, angle))
            }
        }
        ResolvedExtent::TwoSidesTo { one, two } => {
            let u = radial(axis, reference);
            Ok((
                stop_angle(comp, one, axis, u, 1.0)?,
                stop_angle(comp, two, axis, u, -1.0)?,
            ))
        }
    }
}

/// The first angle, turning in `sign` from the radial `u`, at which the
/// profile reaches `entity`. Settled for points, vertices and planes that
/// contain the axis.
fn stop_angle(
    comp: &Component,
    entity: RevolveToEntity,
    axis: &AxisLine,
    u: Vector3,
    sign: f64,
) -> Result<f64, FeatureError> {
    let unusable = FeatureError::InvalidArgument("toEntity");
    let not_settled =
        FeatureError::RequestFailed("a revolve stop on this entity is not settled at this layer");
    let point_stop = |p: Point3| {
        let w = radial(axis, p);
        if w.length() <= POINT_TOL {
            return Err(FeatureError::InvalidArgument("toEntity"));
        }
        Ok(turn_angle(axis, u, w, sign))
    };
    let plane_stop = |origin: Point3, normal: Vector3| {
        let m = normal
            .try_normalized()
            .ok_or(FeatureError::InvalidArgument("toEntity"))?;
        let contains =
            m.dot(axis.direction).abs() <= 1e-9 && (axis.origin - origin).dot(m).abs() <= POINT_TOL;
        if !contains {
            return Err(FeatureError::RequestFailed(
                "a revolve stop on a plane that does not contain the axis is not settled",
            ));
        }
        let v = axis.direction.cross(m);
        let candidates = [turn_angle(axis, u, v, sign), turn_angle(axis, u, -v, sign)];
        candidates
            .into_iter()
            .filter(|a| *a > 1e-12)
            .fold(None, |m: Option<f64>, a| Some(m.map_or(a, |m| m.min(a))))
            .ok_or(FeatureError::InvalidArgument("toEntity"))
    };
    match entity {
        RevolveToEntity::ConstructionPoint { position, .. } => point_stop(position),
        RevolveToEntity::Vertex { body, vertex } => {
            let p = comp
                .body_geometry(body)
                .and_then(|b| b.vertex(vertex))
                .ok_or(unusable)?
                .point;
            point_stop(p)
        }
        RevolveToEntity::ConstructionPlane { origin, normal, .. } => plane_stop(origin, normal),
        RevolveToEntity::Face { body, face } => {
            let f = comp
                .body_geometry(body)
                .and_then(|b| b.face(face))
                .ok_or(unusable)?;
            match &f.surface {
                Surface::Plane(plane) => plane_stop(plane.origin(), plane.normal()),
                _ => Err(not_settled),
            }
        }
        RevolveToEntity::Body(_) => Err(not_settled),
    }
}

/// Resolves the profile regions (code 3 when one cannot be converted, is
/// open in a solid revolve, or the regions are not co-planar).
fn resolve_regions(
    comp: &Component,
    profile: &[RevolveProfileItem],
    solid: bool,
) -> Result<Vec<Region>, FeatureError> {
    let mut regions = Vec::with_capacity(profile.len());
    for item in profile {
        let region = resolve_region(comp, *item).ok_or(FeatureError::InvalidArgument("profile"))?;
        if solid && !region.closed {
            return Err(FeatureError::InvalidArgument("profile"));
        }
        regions.push(region);
    }
    let first = regions
        .first()
        .ok_or(FeatureError::InvalidArgument("profile"))?;
    for r in &regions[1..] {
        let coplanar = r.normal.cross(first.normal).length() <= 1e-9
            && (r.origin - first.origin).dot(first.normal).abs() <= POINT_TOL;
        if !coplanar {
            return Err(FeatureError::InvalidArgument("profile"));
        }
    }
    Ok(regions)
}

/// Resolves the (possibly projected) axis line (code 3 when it does not
/// resolve or cannot be projected onto the profile plane).
fn resolve_line(
    comp: &Component,
    axis: RevolveAxis,
    project: bool,
    region: &Region,
) -> Result<AxisLine, FeatureError> {
    let line = resolve_axis(comp, axis).ok_or(FeatureError::InvalidArgument("axis"))?;
    if project {
        return project_axis(line, region).ok_or(FeatureError::InvalidArgument("axis"));
    }
    Ok(line)
}

fn compute_from(
    comp: &Component,
    regions: &[Region],
    axis: &AxisLine,
    extent: ResolvedExtent,
    solid: bool,
) -> Result<RevolveComputed, FeatureError> {
    // The straddle test: the moment density must keep one sign over every
    // region, or the sweep would cross itself.
    let mut first_moment = 0.0;
    let mut positive = false;
    let mut negative = false;
    for r in regions {
        let grad = r.normal.cross(axis.direction).length();
        let fc = moment_density(axis, r.normal, r.centroid);
        if let Some(radius) = r.radius {
            if fc.abs() < radius * grad - POINT_TOL {
                return Err(FeatureError::RequestFailed(
                    "the revolve profile crosses the axis",
                ));
            }
            positive |= fc > 0.0;
            negative |= fc < 0.0;
        } else {
            for p in &r.points {
                let f = moment_density(axis, r.normal, *p);
                positive |= f > POINT_TOL;
                negative |= f < -POINT_TOL;
            }
        }
        first_moment += if r.void { -r.area * fc } else { r.area * fc };
    }
    if positive && negative {
        return Err(FeatureError::RequestFailed(
            "the revolve profile crosses the axis",
        ));
    }
    let reference = regions[0].centroid;
    let (one, two) = sweep_of(comp, extent, axis, reference)?;
    let total = one + two;
    if total.abs() <= 1e-12 {
        return Err(FeatureError::RequestFailed("the revolve angle is zero"));
    }
    if !total.is_finite() || total < 0.0 {
        return Err(FeatureError::RequestFailed("the revolve sides overlap"));
    }
    let full_turn = total >= TAU - 1e-12;
    let sweep = total.min(TAU);
    let mut side_faces = 0;
    for r in regions {
        if r.radius.is_some() {
            side_faces += 1;
        } else {
            side_faces += r
                .segments
                .iter()
                .filter(|(a, b)| {
                    distance_to_axis(axis, *a) > POINT_TOL || distance_to_axis(axis, *b) > POINT_TOL
                })
                .count();
        }
    }
    let caps = if full_turn || !solid {
        0
    } else {
        regions.iter().filter(|r| !r.void).count()
    };
    let (from, to) = if full_turn { (0.0, TAU) } else { (-two, one) };
    let topology = build_swept(regions, axis, from, to, full_turn, solid)?;
    Ok(RevolveComputed {
        sweep,
        full_turn,
        volume: solid.then(|| (sweep * first_moment).abs()),
        side_faces,
        start_faces: caps,
        end_faces: caps,
        topology,
    })
}

// ---------------------------------------------------------------------------
// The swept body
// ---------------------------------------------------------------------------

/// The axial coordinate and radius of `p` about the axis.
fn axial_radius(axis: &AxisLine, p: Point3) -> (f64, f64) {
    let v = p - axis.origin;
    let h = v.dot(axis.direction);
    (h, (v - axis.direction * h).length())
}

/// The loops of the swept regions: polygon boundaries counter-clockwise about
/// the common normal (holes clockwise), segments shared by two regions
/// cancelled so adjacent regions sweep as one. Circles stay separate.
fn merged_loops(regions: &[Region], normal: Vector3) -> Vec<Vec<Point3>> {
    let mut segments: Vec<(Point3, Point3)> = Vec::new();
    for r in regions.iter().filter(|r| r.radius.is_none()) {
        let flip = (r.normal.dot(normal) < 0.0) != r.void;
        for l in &r.loops {
            let n = l.len();
            let count = if r.closed { n } else { n.saturating_sub(1) };
            for i in 0..count {
                let (a, b) = (l[i], l[(i + 1) % n]);
                let (a, b) = if flip { (b, a) } else { (a, b) };
                if let Some(k) = segments
                    .iter()
                    .position(|(x, y)| same_point(*x, b) && same_point(*y, a))
                {
                    segments.remove(k);
                } else {
                    segments.push((a, b));
                }
            }
        }
    }
    let mut loops = Vec::new();
    while let Some((a, b)) = segments.first().copied() {
        segments.remove(0);
        let mut ring = vec![a];
        let mut tail = b;
        // Extend backwards too, for open chains.
        loop {
            match segments.iter().position(|(x, _)| same_point(*x, tail)) {
                Some(k) if !same_point(tail, ring[0]) => {
                    ring.push(tail);
                    tail = segments[k].1;
                    segments.remove(k);
                }
                _ => break,
            }
        }
        if !same_point(tail, ring[0]) {
            ring.push(tail);
            // An open chain: also prepend what leads into its start.
            while let Some(k) = segments.iter().position(|(_, y)| same_point(*y, ring[0])) {
                ring.insert(0, segments[k].0);
                segments.remove(k);
            }
        }
        loops.push(ring);
    }
    loops
}

/// A profile curve as a NURBS: degree, control points, weights, knots.
struct ProfileCurve {
    degree: usize,
    points: Vec<Point3>,
    weights: Vec<f64>,
    knots: Vec<f64>,
}

impl ProfileCurve {
    fn segment(a: Point3, b: Point3) -> Self {
        Self {
            degree: 1,
            points: vec![a, b],
            weights: vec![1.0, 1.0],
            knots: vec![0.0, 0.0, 1.0, 1.0],
        }
    }

    /// The full circle about `center` in the plane of unit normal `n`.
    fn circle(center: Point3, n: Vector3, radius: f64) -> Self {
        let e1 = {
            let seed = if n.x.abs() < 0.9 {
                Vector3::new(1.0, 0.0, 0.0)
            } else {
                Vector3::new(0.0, 1.0, 0.0)
            };
            (seed - n * seed.dot(n)).normalized()
        };
        let e2 = n.cross(e1);
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let dirs = [
            (1.0, 0.0),
            (1.0, 1.0),
            (0.0, 1.0),
            (-1.0, 1.0),
            (-1.0, 0.0),
            (-1.0, -1.0),
            (0.0, -1.0),
            (1.0, -1.0),
            (1.0, 0.0),
        ];
        Self {
            degree: 2,
            points: dirs
                .iter()
                .map(|(x, y)| center + e1 * (x * radius) + e2 * (y * radius))
                .collect(),
            weights: (0..9).map(|i| if i % 2 == 1 { w } else { 1.0 }).collect(),
            knots: vec![
                0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
            ],
        }
    }
}

/// The exact rational surface swept by `curve` turning about the axis from
/// `from` to `to` (U the turn, V the curve).
fn revolution_surface(
    curve: &ProfileCurve,
    axis: &AxisLine,
    from: f64,
    to: f64,
) -> Result<Surface, FeatureError> {
    circular_rows(curve, axis.direction, from, to, |_, q| {
        let (h, _) = axial_radius(axis, q);
        axis.origin + axis.direction * h
    })
}

// Each control row sweeps a rational circular arc about its own centre.
// A shared axis gives a revolution, translated axes give a round loft.
fn circular_rows(
    curve: &ProfileCurve,
    direction: Vector3,
    from: f64,
    to: f64,
    center: impl Fn(usize, Point3) -> Point3,
) -> Result<Surface, FeatureError> {
    use crate::brep_build::rotate_about;
    let sweep = to - from;
    let arcs = ((sweep.abs() / FRAC_PI_2) - 1e-9).ceil().max(1.0) as usize;
    let delta = sweep / arcs as f64;
    let wm = (delta / 2.0).cos();
    let count_u = 2 * arcs + 1;
    let count_v = curve.points.len();
    let mut points = vec![Point3::new(0.0, 0.0, 0.0); count_u * count_v];
    let mut weights = vec![0.0; count_u * count_v];
    for (j, (q, wq)) in curve.points.iter().zip(&curve.weights).enumerate() {
        let o = center(j, *q);
        for i in 0..count_u {
            let k = i / 2;
            let (p, w) = if i % 2 == 0 {
                (rotate_about(*q, o, direction, from + delta * k as f64), 1.0)
            } else {
                let mid = rotate_about(*q, o, direction, from + delta * (k as f64 + 0.5));
                (o + (mid - o) * (1.0 / wm), wm)
            };
            points[i * count_v + j] = p;
            weights[i * count_v + j] = w * wq;
        }
    }
    let mut knots_u = vec![0.0; 3];
    for k in 1..arcs {
        let t = k as f64 / arcs as f64;
        knots_u.push(t);
        knots_u.push(t);
    }
    knots_u.extend([1.0; 3]);
    let props = cw_nurbs::NurbsSurfaceProperties::RATIONAL;
    cw_nurbs::NurbsSurface::create(
        2,
        curve.degree,
        count_u,
        count_v,
        &points,
        &knots_u,
        &curve.knots,
        &weights,
        props,
        props,
    )
    .map(Surface::Nurbs)
    .map_err(|_| FeatureError::InternalValidation("a revolve surface failed"))
}

/// Whether the segment `a`–`b` lies in one plane with the axis.
fn coplanar_with_axis(axis: &AxisLine, a: Point3, b: Point3) -> bool {
    let w = b - a;
    let m = w.cross(axis.direction);
    if m.length() <= 1e-12 {
        return true; // parallel to the axis
    }
    (a - axis.origin).dot(m.normalized()).abs() <= POINT_TOL
}

/// Builds the swept body of the regions about the axis, turning from
/// `from` to `to` (rad, right-handed about the axis direction); a full turn
/// has no caps. Profile edges in one plane with the axis sweep planes,
/// cylinders, cones, spheres and tori; the rest sweep exact rational
/// surfaces of revolution.
fn build_swept(
    regions: &[Region],
    axis: &AxisLine,
    from: f64,
    to: f64,
    full: bool,
    solid: bool,
) -> Result<Option<cw_topology::Topology>, FeatureError> {
    use crate::brep_build::{BodyBuilder, rotate_about};
    use cw_geom::{Cone, Cylinder, Plane, Sphere, Torus};
    use cw_math::eval::SurfaceEvaluator;
    let Some(first) = regions.first() else {
        return Ok(None);
    };
    let n = first.normal;
    let d = axis.direction;
    let rot = |p: Point3, a: f64| rotate_about(p, axis.origin, d, a);
    let fail =
        |what: &'static str| move |_: cw_geom::GeomError| FeatureError::InternalValidation(what);
    // The motion of the region under a positive turn: along +n or −n.
    let s = {
        let r = radial(axis, first.centroid);
        if n.dot(d.cross(r)) >= 0.0 { 1.0 } else { -1.0 }
    };
    let mut b = BodyBuilder::new()?;
    let shell = b.shell(solid && regions.iter().all(|r| r.closed), false)?;
    // Every face is built for the motion along +n; for −n each loop is
    // reversed.
    let orient = |mut uses: Vec<(cw_topology::EdgeId, bool)>| {
        if s < 0.0 {
            uses.reverse();
            for u in &mut uses {
                u.1 = !u.1;
            }
        }
        uses
    };
    let mut lines: Vec<(Point3, Point3, cw_topology::EdgeId)> = Vec::new();
    let mut line = |b: &mut BodyBuilder,
                    p: Point3,
                    q: Point3|
     -> Result<(cw_topology::EdgeId, bool), FeatureError> {
        for &(x, y, e) in &lines {
            if same_point(x, p) && same_point(y, q) {
                return Ok((e, true));
            }
            if same_point(x, q) && same_point(y, p) {
                return Ok((e, false));
            }
        }
        let e = b.line(p, q)?;
        lines.push((p, q, e));
        Ok((e, true))
    };
    // The arc (or circle) every profile vertex off the axis traces.
    let mut traces: Vec<(Point3, cw_topology::EdgeId)> = Vec::new();
    let mut trace =
        |b: &mut BodyBuilder, p: Point3| -> Result<Option<cw_topology::EdgeId>, FeatureError> {
            let (h, r) = axial_radius(axis, p);
            if r <= POINT_TOL {
                return Ok(None);
            }
            if let Some((_, e)) = traces.iter().find(|(q, _)| same_point(*q, p)) {
                return Ok(Some(*e));
            }
            let center = axis.origin + d * h;
            let e = if full {
                b.circle_through(center, d, rot(p, from))?
            } else {
                b.arc(center, d, rot(p, from), rot(p, to))?
            };
            traces.push((p, e));
            Ok(Some(e))
        };
    // A face runs with its surface's normal when that normal leaves the
    // region on the profile side `out` at `p` (both at the start of the
    // turn); otherwise it is reversed.
    let set_sense = |b: &mut BodyBuilder,
                     face: cw_topology::FaceId,
                     surface: &Surface,
                     p: Point3,
                     out: Vector3|
     -> Result<(), FeatureError> {
        let natural = surface
            .parameter_at_point(p)
            .and_then(|uv| surface.normal_at_parameter(uv))
            .map_err(|_| FeatureError::InternalValidation("a revolve face normal failed"))?;
        if natural.dot(out) < 0.0 {
            b.reverse_face(face)?;
        }
        Ok(())
    };
    use cw_math::eval::CurveEvaluator;
    let curved = regions.iter().any(|r| !r.curves.is_empty());
    let mut loops = Vec::new();
    if curved {
        for r in regions.iter().filter(|r| r.radius.is_none()) {
            if r.curves.is_empty() {
                for l in &r.loops {
                    let mut points = l.clone();
                    if r.void {
                        points.reverse();
                    }
                    loops.push((points, &[][..], r.void));
                }
            } else {
                let points = r
                    .curves
                    .iter()
                    .map(|c| {
                        c.evaluate(c.parameter_range().start, 0)
                            .map(|p| p.point)
                            .map_err(|_| FeatureError::InvalidArgument("profile"))
                    })
                    .collect::<Result<Vec<_>, _>>()?;
                loops.push((points, &r.curves[..], r.void));
            }
        }
    } else {
        for l in merged_loops(regions, n) {
            let void = newell(&l).dot(n) < 0.;
            loops.push((l, &[][..], void));
        }
    }
    let closed_loops = regions.iter().all(|r| r.closed);
    // Side faces: one per segment off the axis.
    let mut cap_uses: Vec<Vec<(cw_topology::EdgeId, bool)>> = Vec::new();
    let mut end_uses: Vec<Vec<(cw_topology::EdgeId, bool)>> = Vec::new();
    for (l, curves, void) in loops {
        // A full turn closes each internal loop into its own cavity.
        let shell = if full && solid && void {
            b.shell(true, true)?
        } else {
            shell
        };
        let m = l.len();
        let count = if closed_loops { m } else { m.saturating_sub(1) };
        let mut start_loop = Vec::new();
        let mut end_loop = Vec::new();
        for i in 0..count {
            let (a, bp) = (l[i], l[(i + 1) % m]);
            let ((ha, ra), (hb, rb)) = (axial_radius(axis, a), axial_radius(axis, bp));
            let arc = curves
                .get(i)
                .filter(|c| !matches!(c, cw_geom::Curve3D::Line(_)));
            let mut meridian = |builder: &mut BodyBuilder, angle: f64| {
                let (p, q) = (rot(a, angle), rot(bp, angle));
                let Some(c) = arc else {
                    return line(builder, p, q);
                };
                let mut edge = c.clone();
                edge.transform_by(&cw_math::Matrix4::rotation(angle, d, axis.origin))
                    .map_err(fail("a meridian rotation failed"))?;
                let start = builder.vertex(p);
                let end = builder.vertex(q);
                Ok((builder.edge(edge, start, end)?, true))
            };
            if !full {
                start_loop.push(meridian(&mut b, from)?);
                end_loop.push(meridian(&mut b, to)?);
            }
            if arc.is_none() && ra <= POINT_TOL && rb <= POINT_TOL {
                continue;
            }
            let surface = if let Some(c) = arc {
                let spline = c
                    .as_nurbs_curve()
                    .map_err(fail("a meridian conversion failed"))?;
                let points = spline.control_points();
                let weights = spline.weights().unwrap_or_else(|| vec![1.; points.len()]);
                revolution_surface(
                    &ProfileCurve {
                        degree: spline.degree(),
                        points,
                        weights,
                        knots: spline.knots().to_vec(),
                    },
                    axis,
                    from,
                    to,
                )?
            } else if !coplanar_with_axis(axis, a, bp) {
                revolution_surface(&ProfileCurve::segment(a, bp), axis, from, to)?
            } else if (ha - hb).abs() <= POINT_TOL {
                // Perpendicular to the axis: the outward side of the segment.
                let out = (bp - a).cross(n);
                let normal = if out.dot(d) >= 0.0 { d } else { -d };
                Surface::Plane(
                    Plane::create(axis.origin + d * ha, normal)
                        .map_err(fail("a revolve plane failed"))?,
                )
            } else if (ra - rb).abs() <= POINT_TOL {
                Surface::Cylinder(
                    Cylinder::create(axis.origin + d * ha, d, ra)
                        .map_err(fail("a revolve cylinder failed"))?,
                )
            } else {
                Surface::Cone(
                    Cone::create(axis.origin + d * ha, d, ra, ((rb - ra) / (hb - ha)).atan())
                        .map_err(fail("a revolve cone failed"))?,
                )
            };
            let ta = trace(&mut b, a)?;
            let tb = trace(&mut b, bp)?;
            // The outward side of the segment in the profile plane, where the
            // face's material is left behind.
            let (point, tangent) = if let Some(c) = arc {
                let r = c.parameter_range();
                let jet = c
                    .evaluate(0.5 * (r.start + r.end), 1)
                    .map_err(|_| FeatureError::InvalidArgument("profile"))?;
                (jet.point, jet.d1)
            } else {
                (a + (bp - a) * 0.5, bp - a)
            };
            let out = rot_vec(tangent.cross(n), d, from);
            let mid = rot(point, from);
            if full && matches!(surface, Surface::Nurbs(_)) {
                // A closed spline face of revolution is bounded through a seam
                // along the generating segment: one loop, the rims joined by
                // the seam used both ways (a rim on the axis is a point, held
                // by a degenerate edge).
                let seam = meridian(&mut b, from)?;
                let mut uses = Vec::with_capacity(4);
                match ta {
                    Some(e) => uses.push((e, false)),
                    None => {
                        let v = b.vertex(rot(a, from));
                        uses.push((b.degenerate_edge(v)?, true));
                    }
                }
                uses.push((seam.0, seam.1));
                match tb {
                    Some(e) => uses.push((e, true)),
                    None => {
                        let v = b.vertex(rot(bp, from));
                        uses.push((b.degenerate_edge(v)?, true));
                    }
                }
                uses.push((seam.0, !seam.1));
                let f = b.face(shell, surface.clone(), &[orient(uses)])?;
                set_sense(&mut b, f, &surface, mid, out)?;
            } else if full {
                let mut face_loops = Vec::new();
                if let Some(e) = tb {
                    face_loops.push(orient(vec![(e, true)]));
                }
                if let Some(e) = ta {
                    face_loops.push(orient(vec![(e, false)]));
                }
                // A conical rim on the axis collapses to a single vertex.
                // Close the side face with a pole loop at that vertex.
                if matches!(surface, Surface::Cone(_)) && (ta.is_none() || tb.is_none()) {
                    let apex = if ta.is_none() { a } else { bp };
                    let v = b.vertex(rot(apex, from));
                    face_loops.push(orient(vec![(b.degenerate_edge(v)?, ta.is_some())]));
                }
                // On a plane the larger circle bounds the face.
                if matches!(surface, Surface::Plane(_)) && ra > rb && face_loops.len() == 2 {
                    face_loops.swap(0, 1);
                }
                let f = b.face(shell, surface.clone(), &face_loops)?;
                set_sense(&mut b, f, &surface, mid, out)?;
            } else {
                let mut uses = vec![start_loop[i]];
                if let Some(e) = tb {
                    uses.push((e, true));
                }
                let (edge, forward) = end_loop[i];
                uses.push((edge, !forward));
                if let Some(e) = ta {
                    uses.push((e, false));
                }
                let f = b.face(shell, surface.clone(), &[orient(uses)])?;
                set_sense(&mut b, f, &surface, mid, out)?;
            }
        }
        cap_uses.push(start_loop);
        end_uses.push(end_loop);
    }
    // Circle regions: a torus (or a sphere when centred on the axis) side.
    let mut circle_caps: Vec<(Point3, f64, cw_topology::EdgeId, cw_topology::EdgeId)> = Vec::new();
    for r in regions {
        let Some(rho) = r.radius else { continue };
        let shell = if full && solid && r.void {
            b.shell(true, true)?
        } else {
            shell
        };
        let (h, big) = axial_radius(axis, r.centroid);
        let center = axis.origin + d * h;
        let in_plane = r.normal.dot(d).abs() <= 1e-9
            && (r.centroid - axis.origin).dot(r.normal).abs() <= POINT_TOL;
        let surface = if !in_plane {
            revolution_surface(
                &ProfileCurve::circle(r.centroid, r.normal, rho),
                axis,
                from,
                to,
            )?
        } else if big <= POINT_TOL {
            Surface::Sphere(Sphere::create(center, rho).map_err(fail("a revolve sphere failed"))?)
        } else {
            Surface::Torus(
                Torus::create(center, d, big, rho).map_err(fail("a revolve torus failed"))?,
            )
        };
        // The circle's outward side at its farthest point from the axis.
        let start_pt = rot(
            r.centroid + radial(axis, r.centroid).normalized() * rho,
            from,
        );
        let out = rot_vec(radial(axis, r.centroid).normalized(), d, from);
        let out = if r.void { -out } else { out };
        if full {
            let f = b.closed_face(shell, surface.clone())?;
            set_sense(&mut b, f, &surface, start_pt, out)?;
        } else {
            let c0 = b.circle_through(rot(r.centroid, from), rot_vec(n, d, from), start_pt)?;
            let end_pt = rot(r.centroid + radial(axis, r.centroid).normalized() * rho, to);
            let c1 = b.circle_through(rot(r.centroid, to), rot_vec(n, d, to), end_pt)?;
            let mut face_loops = if matches!(surface, Surface::Nurbs(_)) {
                // A spline band is bounded through a seam along the turn: the
                // arc the circles' vertex traces, used both ways in one loop.
                let p0 = r.centroid + radial(axis, r.centroid).normalized() * rho;
                let seam = trace(&mut b, p0)?.ok_or(FeatureError::InternalValidation(
                    "a revolve seam lies on the axis",
                ))?;
                vec![orient(vec![
                    (c0, true),
                    (seam, true),
                    (c1, false),
                    (seam, false),
                ])]
            } else {
                vec![orient(vec![(c0, true)]), orient(vec![(c1, false)])]
            };
            if r.void {
                for lp in &mut face_loops {
                    lp.reverse();
                    for u in lp {
                        u.1 = !u.1;
                    }
                }
            }
            let f = b.face(shell, surface.clone(), &face_loops)?;
            set_sense(&mut b, f, &surface, start_pt, out)?;
            if r.void {
                cap_uses.push(vec![(c0, false)]);
                end_uses.push(vec![(c1, false)]);
            } else if regions.iter().any(|r| r.void) {
                cap_uses.insert(0, vec![(c0, true)]);
                end_uses.insert(0, vec![(c1, true)]);
            } else {
                circle_caps.push((r.centroid, rho, c0, c1));
            }
        }
    }
    if !full && solid {
        let n0 = rot_vec(n, d, from);
        let n1 = rot_vec(n, d, to);
        // The start cap faces against the motion, the end cap with it.
        if !cap_uses.is_empty() {
            let start: Vec<_> = cap_uses
                .iter()
                .map(|l| {
                    let mut l = l.clone();
                    l.reverse();
                    for u in &mut l {
                        u.1 = !u.1;
                    }
                    orient(l)
                })
                .collect();
            let p0 = rot(first.origin, from);
            b.face(
                shell,
                Surface::Plane(Plane::create(p0, -n0 * s).map_err(fail("a revolve cap failed"))?),
                &start,
            )?;
            let end: Vec<_> = end_uses.iter().map(|l| orient(l.clone())).collect();
            let p1 = rot(first.origin, to);
            b.face(
                shell,
                Surface::Plane(Plane::create(p1, n1 * s).map_err(fail("a revolve cap failed"))?),
                &end,
            )?;
        }
        for &(c, _, c0, c1) in &circle_caps {
            b.face(
                shell,
                Surface::Plane(
                    Plane::create(rot(c, from), -n0 * s).map_err(fail("a revolve cap failed"))?,
                ),
                &[orient(vec![(c0, false)])],
            )?;
            b.face(
                shell,
                Surface::Plane(
                    Plane::create(rot(c, to), n1 * s).map_err(fail("a revolve cap failed"))?,
                ),
                &[orient(vec![(c1, true)])],
            )?;
        }
    }
    Ok(Some(b.finish()?))
}

/// Circular cross-sections along a spline centre curve.
pub(crate) fn round_loft_surface(
    centers: &[Point3],
    direction: Vector3,
    points: &[Point3],
    knots: &[f64],
    span: f64,
) -> Result<Surface, FeatureError> {
    if centers.len() != points.len() || points.len() < 2 || knots.len() <= points.len() + 1 {
        return Err(FeatureError::InternalValidation(
            "invalid circular section controls",
        ));
    }
    let curve = ProfileCurve {
        degree: knots.len() - points.len() - 1,
        points: points.to_vec(),
        weights: vec![1.; points.len()],
        knots: knots.to_vec(),
    };
    circular_rows(&curve, direction, 0., span, |j, _| centers[j])
}

/// A perpendicular sweep along a circular arc is a revolution of the section.
pub(crate) fn arc_sweep(
    comp: &Component,
    items: &[RevolveProfileItem],
    origin: Point3,
    direction: Vector3,
    angle: f64,
    solid: bool,
) -> Result<Option<cw_brep::BRepBody>, FeatureError> {
    let Some(regions) = items
        .iter()
        .map(|item| resolve_region(comp, *item))
        .collect::<Option<Vec<_>>>()
    else {
        return Ok(None);
    };
    let axis = AxisLine { origin, direction };
    Ok(build_swept(
        &regions,
        &axis,
        0.,
        angle,
        (angle - std::f64::consts::TAU).abs() < 1e-8,
        solid,
    )?
    .map(cw_brep::BRepBody::from_built_topology))
}

/// Rotates a vector about the unit axis `d`.
fn rot_vec(v: Vector3, d: Vector3, angle: f64) -> Vector3 {
    let (s, c) = angle.sin_cos();
    let along = d * v.dot(d);
    along + (v - along) * c + d.cross(v) * s
}

/// Computes a parametric revolve.
///
/// # Errors
/// Code 3 for a profile or axis that does not resolve, an unusable
/// to-entity, no extent, a zero sweep, a profile that crosses the axis or a
/// stop that is not settled; code 6 when an angle does not evaluate.
pub fn compute_revolve(
    comp: &Component,
    feature: FeatureId,
) -> Result<RevolveComputed, FeatureError> {
    let state = comp
        .revolve_state(feature)
        .ok_or(FeatureError::InternalValidation(
            "the revolve feature has no stored state",
        ))?;
    let regions = resolve_regions(comp, &state.profile, state.is_solid)?;
    let axis = resolve_line(comp, state.axis, state.is_project_axis, &regions[0])?;
    let extent = resolve_state_extent(comp, &state.extent)?;
    compute_from(comp, &regions, &axis, extent, state.is_solid)
}

// ---------------------------------------------------------------------------
// The collection (M-Z §9.1)
// ---------------------------------------------------------------------------

/// The `RevolveFeatures` collection view.
#[derive(Clone, Copy, Debug)]
pub struct RevolveFeatures<'a> {
    comp: &'a Component,
}

impl<'a> RevolveFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Revolve)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: out of range → code 3.
    ///
    /// # Errors
    /// Code 3 for an out-of-range index.
    pub fn item(&self, index: usize) -> Result<RevolveFeature<'a>, FeatureError> {
        let &id = self.live_ids().get(index).ok_or(FeatureError::BadIndex)?;
        Ok(RevolveFeature::new(self.comp, id))
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<RevolveFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(RevolveFeature::new(self.comp, id))
    }

    /// `createInput(profile, axis, operation)`: null profile or axis and an
    /// operation out of range → code 3.
    ///
    /// # Errors
    /// Code 3 as above.
    pub fn create_input(
        profile: Option<Vec<RevolveProfileItem>>,
        axis: Option<RevolveAxis>,
        operation: i32,
    ) -> Result<RevolveFeatureInput, FeatureError> {
        let mut input = RevolveFeatureInput::new();
        input.set_profile(profile)?;
        input.set_axis(axis)?;
        input.set_operation(operation)?;
        Ok(input)
    }
}

/// `RevolveFeatures.createInput` with the failure recorded in the last-error
/// sink.
///
/// # Errors
/// As [`RevolveFeatures::create_input`].
pub fn create_revolve_input(
    profile: Option<Vec<RevolveProfileItem>>,
    axis: Option<RevolveAxis>,
    operation: i32,
) -> Result<RevolveFeatureInput, FeatureError> {
    RevolveFeatures::create_input(profile, axis, operation).inspect_err(record_feature_error)
}

// ---------------------------------------------------------------------------
// The add path
// ---------------------------------------------------------------------------

/// Whether a surface revolve allows the operation: NewBody and NewComponent;
/// Join, Cut and Intersect fail with code 3.
const fn surface_allows(operation: FeatureOperations) -> bool {
    matches!(
        operation,
        FeatureOperations::NewBodyFeatureOperation
            | FeatureOperations::NewComponentFeatureOperation
    )
}

/// Whether an angle value evaluates to exactly 360° (the full-revolve flag
/// rule: the value in degrees compared with 360 by exact equality, no
/// tolerance; 2π entered as a real converts to exactly 360).
fn is_exactly_full(radians: f64) -> bool {
    #[allow(clippy::float_cmp)]
    let full = radians.to_degrees() == 360.0;
    full
}

/// Converts an input extent into stored form, allocating the angle
/// parameters (`AlongAngle`, then `AgainstAngle`).
fn store_extent(
    comp: &mut Component,
    extent: &RevolveExtentInput,
) -> (RevolveExtentState, Vec<ParamId>) {
    match extent {
        RevolveExtentInput::Unset => (RevolveExtentState::Unset, Vec::new()),
        RevolveExtentInput::Angle { symmetric, angle } => {
            let along = comp.allocate_value_param("AlongAngle", angle);
            let against = symmetric.then(|| comp.allocate_value_param("AgainstAngle", angle));
            let mut params = vec![along];
            params.extend(against);
            (
                RevolveExtentState::Angle {
                    symmetric: *symmetric,
                    along,
                    against,
                },
                params,
            )
        }
        RevolveExtentInput::TwoSidesAngle { one, two } => {
            let one = comp.allocate_value_param("AlongAngle", one);
            let two = comp.allocate_value_param("AgainstAngle", two);
            (
                RevolveExtentState::TwoSidesAngle { one, two },
                vec![one, two],
            )
        }
        RevolveExtentInput::OneSideTo { entity, hint } => (
            RevolveExtentState::OneSideTo {
                entity: *entity,
                hint: *hint,
            },
            Vec::new(),
        ),
        RevolveExtentInput::TwoSidesTo { one, two } => (
            RevolveExtentState::TwoSidesTo {
                one: *one,
                two: *two,
            },
            Vec::new(),
        ),
    }
}

/// The full-revolve flag of an evaluated extent: one-sided or symmetric
/// angles at exactly 360°; never for two-sided angles or to-entity stops.
fn full_flag(extent: ResolvedExtent) -> bool {
    match extent {
        ResolvedExtent::Angle { angle, .. } => is_exactly_full(angle),
        _ => false,
    }
}

fn check_to_entities(comp: &Component, extent: &RevolveExtentInput) -> Result<(), FeatureError> {
    let entities: Vec<RevolveToEntity> = match extent {
        RevolveExtentInput::OneSideTo { entity, .. } => vec![*entity],
        RevolveExtentInput::TwoSidesTo { one, two } => vec![*one, *two],
        _ => Vec::new(),
    };
    for e in entities {
        if let Some(body) = e.body()
            && comp.resolve_body(body).is_none()
        {
            return Err(FeatureError::InvalidArgument("toEntity"));
        }
    }
    Ok(())
}

/// `RevolveFeatures.add(input)` (§9.1): the creation checks in order, then
/// the request (the compute) runs; a failed request fails with code 3 and
/// creates nothing.
///
/// # Errors
/// Code 2 for an unset profile; code 3 for an operation a surface does not
/// allow, a profile that cannot be converted, an unusable to-entity, an axis
/// that cannot be resolved, a removed body or occurrence, or a failed
/// request.
pub fn add_revolve(
    comp: &mut Component,
    input: &RevolveFeatureInput,
) -> Result<FeatureId, FeatureError> {
    create_revolve(comp, input).inspect_err(record_feature_error)
}

/// The revolve an input describes, computed without adding a feature: the input's
/// checks and the compute `add` runs before it creates anything.
///
/// # Errors
/// As [`add_revolve`], for the checks and the compute.
pub fn compute_revolve_input(
    comp: &Component,
    input: &RevolveFeatureInput,
) -> Result<RevolveComputed, FeatureError> {
    compute_contours(comp, input, &[], &[])
}

/// Revolve one sketch region with explicitly nested, disjoint inner loops.
/// The sketch profile determines containment before the loops are registered.
/// Each contour supplies its ordered spans with material on the left, or
/// an empty list for a polygon or full circle. Only topology is returned
/// since the coarse profile is used for extent and axis validation.
///
/// # Errors
/// Rejects unresolved or noncoplanar profiles, and holes on an open sweep.
pub fn revolve_sketch_topology(
    comp: &Component,
    input: &RevolveFeatureInput,
    voids: &[ProfileId],
    curves: &[Vec<cw_geom::Curve3D>],
) -> Result<Option<cw_topology::Topology>, FeatureError> {
    Ok(compute_contours(comp, input, voids, curves)?.topology)
}

fn compute_contours(
    comp: &Component,
    input: &RevolveFeatureInput,
    voids: &[ProfileId],
    curves: &[Vec<cw_geom::Curve3D>],
) -> Result<RevolveComputed, FeatureError> {
    let profile = input
        .profile
        .clone()
        .ok_or(FeatureError::InternalValidation(
            "the revolve profile is unset",
        ))?;
    if !input.is_solid && !surface_allows(input.operation) {
        return Err(FeatureError::InvalidArgument("operation"));
    }
    let mut profile = profile;
    if !voids.is_empty() && (!input.is_solid || profile.len() != 1) {
        return Err(FeatureError::InvalidArgument("profile"));
    }
    profile.extend(voids.iter().copied().map(RevolveProfileItem::Profile));
    let mut regions = resolve_regions(comp, &profile, input.is_solid)?;
    let normal = regions[0].normal;
    if !curves.is_empty() && curves.len() != regions.len() {
        return Err(FeatureError::InvalidArgument("profile"));
    }
    for (r, c) in regions.iter_mut().zip(curves) {
        r.curves.clone_from(c);
    }
    for r in regions.iter_mut().rev().take(voids.len()) {
        r.void = true;
        if r.normal.dot(normal) < 0. {
            r.normal = -r.normal;
            for l in &mut r.loops {
                l.reverse();
            }
        }
    }
    check_to_entities(comp, &input.extent)?;
    let axis = input.axis.ok_or(FeatureError::InvalidArgument("axis"))?;
    let line = resolve_line(comp, axis, input.is_project_axis, &regions[0])?;
    let resolved = resolve_input_extent(comp, &input.extent)?;
    compute_from(comp, &regions, &line, resolved, input.is_solid).map_err(request_failed)
}

fn request_failed(err: FeatureError) -> FeatureError {
    match err {
        FeatureError::Expression(_) | FeatureError::InvalidArgument(_) => err,
        other => FeatureError::RequestFailedRuntime(format!(
            "Failed to create the revolve: {}",
            other.message()
        )),
    }
}

fn create_revolve(
    comp: &mut Component,
    input: &RevolveFeatureInput,
) -> Result<FeatureId, FeatureError> {
    let profile = input
        .profile
        .clone()
        .ok_or(FeatureError::InternalValidation(
            "the revolve profile is unset",
        ))?;
    if !input.is_solid && !surface_allows(input.operation) {
        return Err(FeatureError::InvalidArgument("operation"));
    }
    let mut bodies: Vec<BodyId> = profile
        .iter()
        .filter_map(|p| match p {
            RevolveProfileItem::Face { body, .. } => Some(*body),
            RevolveProfileItem::Profile(_) => None,
        })
        .collect();
    bodies.extend(input.participant_bodies.iter().copied());
    comp.check_body_inputs(&bodies)?;
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    // Profiles, then to-entities, then the axis (the helper's check order).
    let regions = resolve_regions(comp, &profile, input.is_solid)?;
    check_to_entities(comp, &input.extent)?;
    // An unset axis is axis information that cannot be resolved.
    let axis = input.axis.ok_or(FeatureError::InvalidArgument("axis"))?;
    let line = resolve_line(comp, axis, input.is_project_axis, &regions[0])?;
    // The request: the compute runs before anything is created, so a failed
    // request leaves no feature and no parameter.
    let resolved = resolve_input_extent(comp, &input.extent)?;
    compute_from(comp, &regions, &line, resolved, input.is_solid).map_err(request_failed)?;
    if !comp.is_parametric_component() {
        // The direct branch: no timeline node, no state, no parameters.
        return Ok(comp.add_feature_without_timeline(FeatureClass::Revolve, &[]));
    }
    let id = comp.add_feature_with_roles(FeatureClass::Revolve, &[]);
    let (extent, _) = store_extent(comp, &input.extent);
    comp.set_sketch_driven_state(
        id,
        SketchDrivenState::Revolve(RevolveState {
            profile,
            axis,
            operation: input.operation,
            extent,
            is_solid: input.is_solid,
            is_project_axis: input.is_project_axis,
            is_full_revolve: full_flag(resolved),
            participant_bodies: input.participant_bodies.clone(),
        }),
    );
    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature (M-Z §9.1)
// ---------------------------------------------------------------------------

/// The `RevolveFeature` readback surface.
#[derive(Clone, Copy, Debug)]
pub struct RevolveFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> RevolveFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a RevolveState> {
        self.comp.revolve_state(self.feature)
    }

    /// `profile`: null for a direct feature.
    #[must_use]
    pub fn profile(&self) -> Option<&'a [RevolveProfileItem]> {
        self.state().map(|s| s.profile.as_slice())
    }

    /// `axis`.
    #[must_use]
    pub fn axis(&self) -> Option<RevolveAxis> {
        self.state().map(|s| s.axis)
    }

    /// `operation`.
    #[must_use]
    pub fn operation(&self) -> Option<FeatureOperations> {
        self.state().map(|s| s.operation)
    }

    /// `isSolid` (read-only).
    #[must_use]
    pub fn is_solid(&self) -> Option<bool> {
        self.state().map(|s| s.is_solid)
    }

    /// `isProjectAxis`.
    #[must_use]
    pub fn is_project_axis(&self) -> Option<bool> {
        self.state().map(|s| s.is_project_axis)
    }

    /// `participantBodies`.
    #[must_use]
    pub fn participant_bodies(&self) -> &'a [BodyId] {
        self.state()
            .map_or(&[], |s| s.participant_bodies.as_slice())
    }

    /// The angle parameters in allocation order (`rAlongAngle`, then
    /// `rAgainstAngle`).
    #[must_use]
    pub fn angle_parameters(&self) -> Vec<&'a ModelParameter> {
        let Some(state) = self.state() else {
            return Vec::new();
        };
        let ids: Vec<ParamId> = match state.extent {
            RevolveExtentState::Angle { along, against, .. } => {
                std::iter::once(along).chain(against).collect()
            }
            RevolveExtentState::TwoSidesAngle { one, two } => vec![one, two],
            _ => Vec::new(),
        };
        ids.into_iter().filter_map(|p| self.comp.param(p)).collect()
    }

    /// `extentDefinition`: the shared extent object of the stored kind
    /// (AngleExtentDefinition, TwoSidesAngleExtentDefinition,
    /// ToEntityExtentDefinition, TwoSidesToExtentDefinition); null for a
    /// direct feature or a revolve without an extent.
    #[must_use]
    pub fn extent_definition(&self) -> Option<ExtentDefinition> {
        let state = self.state()?;
        let kind = match state.extent {
            RevolveExtentState::Unset => return None,
            RevolveExtentState::Angle {
                symmetric, along, ..
            } => ExtentKindData::Angle {
                symmetric,
                angle: Some(along),
            },
            RevolveExtentState::TwoSidesAngle { one, two } => ExtentKindData::TwoSidesAngle {
                angle_one: Some(one),
                angle_two: Some(two),
            },
            RevolveExtentState::OneSideTo { entity, hint } => ExtentKindData::ToEntity {
                entity: Some(entity.extent_entity()),
                identity: entity.identity(),
                offset: None,
                is_chained: true,
                side_two: false,
                direction_hint: hint.map(|h| Vector3D {
                    x: h.x,
                    y: h.y,
                    z: h.z,
                }),
                is_minimum_solution: true,
            },
            // Revolve always behaves as matchShape = true.
            RevolveExtentState::TwoSidesTo { one, two } => ExtentKindData::TwoSidesTo {
                to_entity_one: Some(one.extent_entity()),
                to_entity_two: Some(two.extent_entity()),
                match_shape: true,
            },
        };
        Some(ExtentDefinition {
            parent: Some(self.feature),
            kind,
        })
    }

    // The gated setters (§1.6).

    /// `profile` (set, gated).
    ///
    /// # Errors
    /// Code 3 for a null profile, a feature that cannot be edited or a
    /// profile that cannot be converted.
    pub fn set_profile(
        comp: &mut Component,
        feature: FeatureId,
        profile: Option<Vec<RevolveProfileItem>>,
    ) -> Result<(), FeatureError> {
        let profile = match profile {
            Some(p) if !p.is_empty() => p,
            _ => return Err(FeatureError::NullArgument("profile")),
        };
        comp.rollback_state(feature).check()?;
        let solid = comp.revolve_state(feature).is_none_or(|s| s.is_solid);
        for item in &profile {
            match resolve_region(comp, *item) {
                Some(r) if r.closed || !solid => {}
                _ => return Err(FeatureError::InvalidArgument("profile")),
            }
        }
        if let Some(state) = comp.revolve_state_mut(feature) {
            state.profile = profile;
        }
        Ok(())
    }

    /// `axis` (set, gated).
    ///
    /// # Errors
    /// Code 3 for a null axis, a feature that cannot be edited or an axis
    /// that does not resolve.
    pub fn set_axis(
        comp: &mut Component,
        feature: FeatureId,
        axis: Option<RevolveAxis>,
    ) -> Result<(), FeatureError> {
        let axis = axis.ok_or(FeatureError::NullArgument("axis"))?;
        comp.rollback_state(feature).check()?;
        if resolve_axis(comp, axis).is_none() {
            return Err(FeatureError::InvalidArgument("axis"));
        }
        if let Some(state) = comp.revolve_state_mut(feature) {
            state.axis = axis;
        }
        Ok(())
    }

    /// `operation` (set, gated): out of range → code 3; NewComponent while
    /// editing an existing feature → code 3; a surface revolve refuses the
    /// operations a surface does not allow.
    ///
    /// # Errors
    /// Code 3 as above, or for a feature that cannot be edited.
    pub fn set_operation(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        let op = FeatureOperations::from_api_value(value)
            .ok_or(FeatureError::EnumOutOfRange("operation"))?;
        comp.rollback_state(feature).check()?;
        if op == FeatureOperations::NewComponentFeatureOperation {
            return Err(FeatureError::InvalidArgument("operation"));
        }
        if comp
            .revolve_state(feature)
            .is_some_and(|s| !s.is_solid && !surface_allows(op))
        {
            return Err(FeatureError::InvalidArgument("operation"));
        }
        if let Some(state) = comp.revolve_state_mut(feature) {
            state.operation = op;
        }
        Ok(())
    }

    /// `isProjectAxis` (set, gated).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited.
    pub fn set_is_project_axis(
        comp: &mut Component,
        feature: FeatureId,
        project: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.revolve_state_mut(feature) {
            state.is_project_axis = project;
        }
        Ok(())
    }

    /// `participantBodies` (set, gated): null reads as empty.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited or a removed body.
    pub fn set_participant_bodies(
        comp: &mut Component,
        feature: FeatureId,
        bodies: Option<Vec<BodyId>>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let bodies = bodies.unwrap_or_default();
        comp.check_body_inputs(&bodies)?;
        if let Some(state) = comp.revolve_state_mut(feature) {
            state.participant_bodies = bodies;
        }
        Ok(())
    }

    /// Replaces the stored extent (the four gated extent setters): the old
    /// angle parameters are freed, the new ones allocated.
    fn replace_extent(
        comp: &mut Component,
        feature: FeatureId,
        extent: &RevolveExtentInput,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        check_to_entities(comp, extent)?;
        let Some(old) = comp.revolve_state(feature).map(|s| s.extent.clone()) else {
            return Ok(false);
        };
        let (new, _) = store_extent(comp, extent);
        let freed: Vec<ParamId> = match old {
            RevolveExtentState::Angle { along, against, .. } => {
                std::iter::once(along).chain(against).collect()
            }
            RevolveExtentState::TwoSidesAngle { one, two } => vec![one, two],
            _ => Vec::new(),
        };
        for pid in freed {
            comp.remove_param(pid);
        }
        let full = resolve_state_extent(comp, &new).is_ok_and(full_flag);
        if let Some(state) = comp.revolve_state_mut(feature) {
            state.extent = new;
            state.is_full_revolve = full;
        }
        Ok(true)
    }

    /// `setAngleExtent(isSymmetric, angle)` (gated).
    ///
    /// # Errors
    /// Code 3 for a null angle or a feature that cannot be edited.
    pub fn set_angle_extent(
        comp: &mut Component,
        feature: FeatureId,
        symmetric: bool,
        angle: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let angle = angle.ok_or(FeatureError::NullArgument("angle"))?;
        Self::replace_extent(
            comp,
            feature,
            &RevolveExtentInput::Angle { symmetric, angle },
        )
    }

    /// `setTwoSideAngleExtent(angleOne, angleTwo)` (gated).
    ///
    /// # Errors
    /// Code 3 for a null angle or a feature that cannot be edited.
    pub fn set_two_side_angle_extent(
        comp: &mut Component,
        feature: FeatureId,
        one: Option<ValueInput>,
        two: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        let one = one.ok_or(FeatureError::NullArgument("angleOne"))?;
        let two = two.ok_or(FeatureError::NullArgument("angleTwo"))?;
        Self::replace_extent(
            comp,
            feature,
            &RevolveExtentInput::TwoSidesAngle { one, two },
        )
    }

    /// `setOneSideToExtent(toEntity, directionHint)` (gated).
    ///
    /// # Errors
    /// Code 3 for a null or unusable entity or a feature that cannot be
    /// edited.
    pub fn set_one_side_to_extent(
        comp: &mut Component,
        feature: FeatureId,
        entity: Option<RevolveToEntity>,
        hint: Option<Vector3>,
    ) -> Result<bool, FeatureError> {
        let entity = entity.ok_or(FeatureError::NullArgument("toEntity"))?;
        Self::replace_extent(
            comp,
            feature,
            &RevolveExtentInput::OneSideTo { entity, hint },
        )
    }

    /// `setTwoSidesToExtent(toEntityOne, toEntityTwo)` (gated; the feature
    /// spells it `Sides`).
    ///
    /// # Errors
    /// Code 3 for a null or unusable entity or a feature that cannot be
    /// edited.
    pub fn set_two_sides_to_extent(
        comp: &mut Component,
        feature: FeatureId,
        one: Option<RevolveToEntity>,
        two: Option<RevolveToEntity>,
    ) -> Result<bool, FeatureError> {
        let one = one.ok_or(FeatureError::NullArgument("toEntityOne"))?;
        let two = two.ok_or(FeatureError::NullArgument("toEntityTwo"))?;
        Self::replace_extent(comp, feature, &RevolveExtentInput::TwoSidesTo { one, two })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;
    use crate::error::{FeatureErrorCode, clear_last_error, get_last_error};
    use crate::extrude::ProfileGeometry;
    use std::f64::consts::FRAC_PI_2;

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    /// The XY disk of radius 1 at (2, 0).
    fn disk(comp: &mut Component) -> RevolveProfileItem {
        RevolveProfileItem::Profile(comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: p(2.0, 0.0, 0.0),
            shape: ProfileShape::Circle {
                center: p(2.0, 0.0, 0.0),
                radius: 1.0,
            },
        }))
    }

    fn y_axis() -> RevolveAxis {
        RevolveAxis::ConstructionAxis {
            axis: ConstructionAxisId(ComponentId::NULL, 2),
            origin: p(0.0, 0.0, 0.0),
            direction: Vector3::new(0.0, 1.0, 0.0),
        }
    }

    fn disk_input(comp: &mut Component) -> RevolveFeatureInput {
        let profile = disk(comp);
        RevolveFeatures::create_input(Some(vec![profile]), Some(y_axis()), 3).unwrap()
    }

    fn deg(v: f64) -> ValueInput {
        ValueInput::Expression(format!("{v} deg"))
    }

    fn revolve_volume(comp: &mut Component, input: &RevolveFeatureInput) -> RevolveComputed {
        let id = add_revolve(comp, input).unwrap();
        compute_revolve(comp, id).unwrap()
    }

    #[test]
    fn input_defaults_and_null_checks() {
        let input = RevolveFeatureInput::new();
        assert!(input.is_solid());
        assert!(!input.is_project_axis());
        assert!(input.participant_bodies().is_empty());
        assert!(input.creation_occurrence().is_none());
        assert!(input.target_base_feature().is_none());
        assert_eq!(input.extent(), &RevolveExtentInput::Unset);
        assert!(matches!(
            RevolveFeatures::create_input(None, Some(y_axis()), 3),
            Err(FeatureError::NullArgument("profile"))
        ));
        let mut comp = Component::new();
        let d = disk(&mut comp);
        assert!(matches!(
            RevolveFeatures::create_input(Some(vec![d]), None, 3),
            Err(FeatureError::NullArgument("axis"))
        ));
        assert!(matches!(
            RevolveFeatures::create_input(Some(vec![d]), Some(y_axis()), 5),
            Err(FeatureError::EnumOutOfRange("operation"))
        ));
        clear_last_error();
        create_revolve_input(None, None, 3).unwrap_err();
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        let mut input = disk_input(&mut comp);
        assert!(matches!(
            input.set_angle_extent(false, None),
            Err(FeatureError::NullArgument("angle"))
        ));
        // No range check at set time.
        assert!(input.set_angle_extent(false, Some(deg(9000.0))).unwrap());
        assert!(matches!(
            input.set_two_side_angle_extent(Some(deg(1.0)), None),
            Err(FeatureError::NullArgument("angleTwo"))
        ));
        assert!(matches!(
            input.set_one_side_to_extent(None, None),
            Err(FeatureError::NullArgument("toEntity"))
        ));
        assert!(matches!(
            input.set_two_side_to_extent(None, None),
            Err(FeatureError::NullArgument("toEntityOne"))
        ));
    }

    #[test]
    fn missing_extent_and_zero_angle_fail_with_code_3() {
        let mut comp = Component::new();
        let input = disk_input(&mut comp);
        assert_eq!(
            add_revolve(&mut comp, &input).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        let mut input = disk_input(&mut comp);
        input.set_angle_extent(false, Some(deg(0.0))).unwrap();
        assert_eq!(
            add_revolve(&mut comp, &input).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(RevolveFeatures::new(&comp).count(), 0);
        assert_eq!(
            comp.params().len(),
            0,
            "the failed request leaves no parameter"
        );
    }

    #[test]
    fn the_disk_fixture_volumes() {
        let pi2 = PI * PI;
        for (symmetric, angle, volume) in [
            (false, 90.0, pi2),
            (false, -90.0, pi2),
            (false, 180.0, 2.0 * pi2),
            (true, 90.0, 2.0 * pi2),
        ] {
            let mut comp = Component::new();
            let mut input = disk_input(&mut comp);
            input.set_angle_extent(symmetric, Some(deg(angle))).unwrap();
            let computed = revolve_volume(&mut comp, &input);
            assert!(
                (computed.volume.unwrap() - volume).abs() < 1e-9,
                "{symmetric} {angle}"
            );
            assert!(!computed.full_turn);
            assert_eq!(computed.start_faces, 1);
            assert_eq!(computed.end_faces, 1);
            assert_eq!(computed.side_faces, 1);
        }
    }

    #[test]
    fn full_turns_have_one_side_face_and_no_caps() {
        let four_pi2 = 4.0 * PI * PI;
        for (symmetric, angle, flag) in [
            (false, 360.0, true),
            (false, 450.0, false),
            (true, 180.0, false),
            (true, 360.0, true),
            (true, 450.0, false),
        ] {
            let mut comp = Component::new();
            let mut input = disk_input(&mut comp);
            input.set_angle_extent(symmetric, Some(deg(angle))).unwrap();
            let id = add_revolve(&mut comp, &input).unwrap();
            let computed = compute_revolve(&comp, id).unwrap();
            assert!(computed.full_turn);
            assert!((computed.volume.unwrap() - four_pi2).abs() < 1e-9);
            assert_eq!(computed.side_faces, 1);
            assert_eq!(computed.start_faces, 0);
            assert_eq!(computed.end_faces, 0);
            let state = comp.revolve_state(id).unwrap();
            assert_eq!(state.is_full_revolve(), flag, "{symmetric} {angle}");
            // The parameter keeps the entered value.
            let params = RevolveFeature::new(&comp, id).angle_parameters();
            assert_eq!(params[0].expression(), format!("{angle} deg"));
            assert_eq!(params.len(), if symmetric { 2 } else { 1 });
        }
    }

    #[test]
    fn two_sided_angles_never_set_the_full_flag() {
        let mut comp = Component::new();
        let mut input = disk_input(&mut comp);
        input
            .set_two_side_angle_extent(Some(deg(360.0)), Some(deg(90.0)))
            .unwrap();
        let id = add_revolve(&mut comp, &input).unwrap();
        assert!(!comp.revolve_state(id).unwrap().is_full_revolve());
        let mut comp = Component::new();
        let mut input = disk_input(&mut comp);
        input
            .set_two_side_angle_extent(Some(deg(30.0)), Some(deg(60.0)))
            .unwrap();
        let computed = revolve_volume(&mut comp, &input);
        assert!((computed.volume.unwrap() - PI * PI).abs() < 1e-9);
    }

    #[test]
    fn symmetry_creates_two_equal_angle_parameters() {
        let mut comp = Component::new();
        let mut input = disk_input(&mut comp);
        input
            .set_angle_extent(true, Some(ValueInput::Real(0.5)))
            .unwrap();
        let id = add_revolve(&mut comp, &input).unwrap();
        let params = RevolveFeature::new(&comp, id).angle_parameters();
        assert_eq!(params.len(), 2);
        assert_eq!(params[0].role(), "AlongAngle");
        assert_eq!(params[1].role(), "AgainstAngle");
        assert_eq!(params[0].expression(), params[1].expression());
        assert_eq!(params[0].name(), "d1");
        assert_eq!(params[1].name(), "d2");
        let def = RevolveFeature::new(&comp, id).extent_definition().unwrap();
        assert!(matches!(
            def.kind(),
            ExtentKindData::Angle {
                symmetric: true,
                ..
            }
        ));
        assert_eq!(def.parent_feature(), Some(id));
    }

    /// The inclined axis of §22.1 items 12/41: the YZ sketch line from (0,0)
    /// to (1,2), whose sketch x runs along model Z and sketch y along model Y.
    fn inclined_axis() -> RevolveAxis {
        RevolveAxis::SketchLine {
            id: 4,
            start: p(0.0, 0.0, 0.0),
            end: p(0.0, 2.0, 1.0),
        }
    }

    #[test]
    fn the_inclined_axis_fixture() {
        for (project, volume) in [(false, 8.827_642_54), (true, 9.869_604_40)] {
            let mut comp = Component::new();
            let d = disk(&mut comp);
            let mut input =
                RevolveFeatures::create_input(Some(vec![d]), Some(inclined_axis()), 3).unwrap();
            input.set_is_project_axis(project);
            input
                .set_angle_extent(false, Some(ValueInput::Real(FRAC_PI_2)))
                .unwrap();
            let computed = revolve_volume(&mut comp, &input);
            assert!(
                (computed.volume.unwrap() - volume).abs() < 5e-9,
                "project {project}: {:?}",
                computed.volume
            );
        }
    }

    #[test]
    fn a_profile_across_the_axis_fails() {
        let mut comp = Component::new();
        let d = RevolveProfileItem::Profile(comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: p(0.5, 0.0, 0.0),
            shape: ProfileShape::Circle {
                center: p(0.5, 0.0, 0.0),
                radius: 1.0,
            },
        }));
        let mut input = RevolveFeatures::create_input(Some(vec![d]), Some(y_axis()), 3).unwrap();
        input.set_angle_extent(false, Some(deg(90.0))).unwrap();
        let err = add_revolve(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::RequestFailedRuntime(_)));
    }

    #[test]
    fn a_rectangle_on_the_axis_gives_a_cylinder() {
        // The rectangle [0,1] × [0,2] in XY about Y: a cylinder of radius 1,
        // height 2. The edge on the axis contributes no face.
        let mut comp = Component::new();
        let rect = RevolveProfileItem::Profile(comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: p(0.0, 0.0, 0.0),
            shape: ProfileShape::Polygon {
                points: vec![
                    p(0.0, 0.0, 0.0),
                    p(1.0, 0.0, 0.0),
                    p(1.0, 2.0, 0.0),
                    p(0.0, 2.0, 0.0),
                ],
                closed: true,
            },
        }));
        let mut input = RevolveFeatures::create_input(Some(vec![rect]), Some(y_axis()), 3).unwrap();
        input.set_angle_extent(false, Some(deg(360.0))).unwrap();
        let computed = revolve_volume(&mut comp, &input);
        assert!((computed.volume.unwrap() - 2.0 * PI).abs() < 1e-9);
        assert_eq!(computed.side_faces, 3);
    }

    /// The surface kinds of a built revolve's faces, in build order.
    fn surface_kinds(computed: &RevolveComputed) -> Vec<&'static str> {
        computed
            .topology
            .as_ref()
            .unwrap()
            .parts()
            .faces
            .iter()
            .map(|f| match f.surface {
                Surface::Plane(_) => "plane",
                Surface::Cylinder(_) => "cylinder",
                Surface::Cone(_) => "cone",
                Surface::Sphere(_) => "sphere",
                Surface::Torus(_) => "torus",
                Surface::Nurbs(_) => "nurbs",
                _ => "other",
            })
            .collect()
    }

    #[test]
    fn the_swept_body_carries_the_surfaces_of_revolution() {
        // A trapezoid off the Y axis: its bottom and top edges sweep planes,
        // the outer edge a cylinder and the slanted inner edge a cone; a
        // quarter turn adds the two caps.
        let mut comp = Component::new();
        let trap = RevolveProfileItem::Profile(comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: p(1.0, 0.0, 0.0),
            shape: ProfileShape::Polygon {
                points: vec![
                    p(1.0, 0.0, 0.0),
                    p(3.0, 0.0, 0.0),
                    p(3.0, 2.0, 0.0),
                    p(2.0, 2.0, 0.0),
                ],
                closed: true,
            },
        }));
        let mut input = RevolveFeatures::create_input(Some(vec![trap]), Some(y_axis()), 3).unwrap();
        input.set_angle_extent(false, Some(deg(90.0))).unwrap();
        let computed = revolve_volume(&mut comp, &input);
        assert_eq!(
            surface_kinds(&computed),
            ["plane", "cylinder", "plane", "cone", "plane", "plane"]
        );
        // A full turn has the four side faces and no caps.
        let mut input = RevolveFeatures::create_input(Some(vec![trap]), Some(y_axis()), 3).unwrap();
        input.set_angle_extent(false, Some(deg(360.0))).unwrap();
        let computed = revolve_volume(&mut comp, &input);
        assert_eq!(
            surface_kinds(&computed),
            ["plane", "cylinder", "plane", "cone"]
        );
    }

    #[test]
    fn a_disk_sweeps_a_torus_and_a_skew_axis_a_rational_surface() {
        let mut comp = Component::new();
        let mut input = disk_input(&mut comp);
        input.set_angle_extent(false, Some(deg(90.0))).unwrap();
        let computed = revolve_volume(&mut comp, &input);
        assert_eq!(surface_kinds(&computed), ["torus", "plane", "plane"]);
        input.set_angle_extent(false, Some(deg(360.0))).unwrap();
        let computed = revolve_volume(&mut comp, &input);
        assert_eq!(surface_kinds(&computed), ["torus"]);
        // About the inclined axis without projection the disk sweeps an
        // exact rational surface: every point of it keeps its distance from
        // the axis.
        let d = disk(&mut comp);
        let mut input =
            RevolveFeatures::create_input(Some(vec![d]), Some(inclined_axis()), 3).unwrap();
        input
            .set_angle_extent(false, Some(ValueInput::Real(FRAC_PI_2)))
            .unwrap();
        let computed = revolve_volume(&mut comp, &input);
        assert_eq!(surface_kinds(&computed), ["nurbs", "plane", "plane"]);
        let topo = computed.topology.as_ref().unwrap();
        let Surface::Nurbs(surface) = &topo.parts().faces[0].surface else {
            unreachable!()
        };
        let RevolveAxis::SketchLine { start, end, .. } = inclined_axis() else {
            unreachable!()
        };
        let axis = AxisLine {
            origin: start,
            direction: (end - start).normalized(),
        };
        use cw_math::eval::SurfaceEvaluator;
        let start = surface.point_at(cw_math::Point2::new(0.0, 0.3)).unwrap();
        let end = surface.point_at(cw_math::Point2::new(1.0, 0.3)).unwrap();
        let mid = surface.point_at(cw_math::Point2::new(0.37, 0.3)).unwrap();
        let r = distance_to_axis(&axis, start);
        assert!((distance_to_axis(&axis, mid) - r).abs() < 1e-9);
        assert!((distance_to_axis(&axis, end) - r).abs() < 1e-9);
        let turned = crate::brep_build::rotate_about(start, axis.origin, axis.direction, FRAC_PI_2);
        assert!((turned - end).length() < 1e-9);
    }

    #[test]
    fn creation_check_order_and_codes() {
        let mut comp = Component::new();
        // Unset profile: code 2.
        let err = add_revolve(&mut comp, &RevolveFeatureInput::new()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        // A surface revolve with Join: code 3.
        let mut input = disk_input(&mut comp);
        input.set_angle_extent(false, Some(deg(90.0))).unwrap();
        input.set_is_solid(false);
        input.set_operation(0).unwrap();
        assert!(matches!(
            add_revolve(&mut comp, &input),
            Err(FeatureError::InvalidArgument("operation"))
        ));
        // A profile that does not resolve: code 3.
        let mut input = RevolveFeatures::create_input(
            Some(vec![RevolveProfileItem::Face {
                body: BodyId::new(30),
                face: FaceId::new(0),
            }]),
            Some(y_axis()),
            3,
        )
        .unwrap();
        input.set_angle_extent(false, Some(deg(90.0))).unwrap();
        assert!(matches!(
            add_revolve(&mut comp, &input),
            Err(FeatureError::InvalidArgument("profile"))
        ));
        // An open profile in a solid revolve: code 3; as a surface it builds.
        let open = RevolveProfileItem::Profile(comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: p(1.0, 0.0, 0.0),
            shape: ProfileShape::Polygon {
                points: vec![p(1.0, 0.0, 0.0), p(1.0, 1.0, 0.0)],
                closed: false,
            },
        }));
        let mut input = RevolveFeatures::create_input(Some(vec![open]), Some(y_axis()), 3).unwrap();
        input.set_angle_extent(false, Some(deg(90.0))).unwrap();
        assert!(matches!(
            add_revolve(&mut comp, &input),
            Err(FeatureError::InvalidArgument("profile"))
        ));
        input.set_is_solid(false);
        let computed = revolve_volume(&mut comp, &input);
        assert_eq!(computed.volume, None);
        assert_eq!(computed.side_faces, 1);
        assert_eq!(computed.start_faces, 0);
        // An unusable to-entity before an unresolvable axis: the to-entity
        // check runs first.
        let d = disk(&mut comp);
        let mut input = RevolveFeatures::create_input(
            Some(vec![d]),
            Some(RevolveAxis::BRepEdge(BRepEdgeRef {
                body: BodyId::new(31),
                edge: cw_topology::EdgeId::new(0),
            })),
            3,
        )
        .unwrap();
        input
            .set_one_side_to_extent(Some(RevolveToEntity::Body(BodyId::new(32))), None)
            .unwrap();
        assert!(matches!(
            add_revolve(&mut comp, &input),
            Err(FeatureError::InvalidArgument("toEntity"))
        ));
        input.set_angle_extent(false, Some(deg(90.0))).unwrap();
        assert!(matches!(
            add_revolve(&mut comp, &input),
            Err(FeatureError::InvalidArgument("axis"))
        ));
        // An axis normal to the profile plane cannot be projected.
        let mut input = RevolveFeatures::create_input(
            Some(vec![d]),
            Some(RevolveAxis::SketchLine {
                id: 1,
                start: p(0.0, 0.0, 0.0),
                end: p(0.0, 0.0, 1.0),
            }),
            3,
        )
        .unwrap();
        input.set_angle_extent(false, Some(deg(90.0))).unwrap();
        input.set_is_project_axis(true);
        assert!(matches!(
            add_revolve(&mut comp, &input),
            Err(FeatureError::InvalidArgument("axis"))
        ));
    }

    #[test]
    fn an_unset_axis_is_checked_after_the_profile() {
        let mut comp = Component::new();
        let mut input = RevolveFeatureInput::new();
        input
            .set_profile(Some(vec![RevolveProfileItem::Face {
                body: BodyId::new(30),
                face: FaceId::new(0),
            }]))
            .unwrap();
        input.set_angle_extent(false, Some(deg(90.0))).unwrap();
        assert!(matches!(
            add_revolve(&mut comp, &input),
            Err(FeatureError::InvalidArgument("profile"))
        ));
        let d = disk(&mut comp);
        input.set_profile(Some(vec![d])).unwrap();
        assert!(matches!(
            add_revolve(&mut comp, &input),
            Err(FeatureError::InvalidArgument("axis"))
        ));
    }

    #[test]
    fn to_entity_stops_on_points_and_axial_planes() {
        // A point at (0, 0, −2): a quarter turn about +Y takes (2,0,0) there.
        let mut comp = Component::new();
        let mut input = disk_input(&mut comp);
        input
            .set_one_side_to_extent(
                Some(RevolveToEntity::ConstructionPoint {
                    id: 1,
                    position: p(0.0, 5.0, -2.0),
                }),
                None,
            )
            .unwrap();
        let computed = revolve_volume(&mut comp, &input);
        assert!((computed.sweep - FRAC_PI_2).abs() < 1e-12);
        assert!((computed.volume.unwrap() - PI * PI).abs() < 1e-9);
        // The direction hint turns the other way: three quarters.
        let mut input = disk_input(&mut comp);
        input
            .set_one_side_to_extent(
                Some(RevolveToEntity::ConstructionPoint {
                    id: 1,
                    position: p(0.0, 5.0, -2.0),
                }),
                Some(Vector3::new(0.0, 0.0, 1.0)),
            )
            .unwrap();
        let computed = revolve_volume(&mut comp, &input);
        assert!((computed.sweep - 3.0 * FRAC_PI_2).abs() < 1e-12);
        // The YZ plane contains the axis: the first half-plane is reached
        // after a quarter turn on each side.
        let yz = RevolveToEntity::ConstructionPlane {
            plane: PlaneId(1),
            origin: p(0.0, 0.0, 0.0),
            normal: Vector3::new(1.0, 0.0, 0.0),
        };
        let mut input = disk_input(&mut comp);
        input.set_two_side_to_extent(Some(yz), Some(yz)).unwrap();
        let computed = revolve_volume(&mut comp, &input);
        assert!((computed.sweep - PI).abs() < 1e-12);
        assert!((computed.volume.unwrap() - 2.0 * PI * PI).abs() < 1e-9);
        // A plane that does not contain the axis is not settled (code 3).
        let off = RevolveToEntity::ConstructionPlane {
            plane: PlaneId(2),
            origin: p(0.0, 0.0, 0.5),
            normal: Vector3::new(0.0, 0.0, 1.0),
        };
        let mut input = disk_input(&mut comp);
        input.set_one_side_to_extent(Some(off), None).unwrap();
        assert_eq!(
            add_revolve(&mut comp, &input).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    #[test]
    fn the_gated_setters_and_the_extent_edit() {
        let mut comp = Component::new();
        let mut input = disk_input(&mut comp);
        input.set_angle_extent(false, Some(deg(90.0))).unwrap();
        let id = add_revolve(&mut comp, &input).unwrap();
        let gate = FeatureErrorCode::BadApiCallError;
        assert_eq!(
            RevolveFeature::set_is_project_axis(&mut comp, id, true)
                .unwrap_err()
                .code(),
            gate
        );
        assert_eq!(
            RevolveFeature::set_angle_extent(&mut comp, id, false, Some(deg(180.0)))
                .unwrap_err()
                .code(),
            gate
        );
        assert!(matches!(
            RevolveFeature::set_axis(&mut comp, id, None),
            Err(FeatureError::NullArgument("axis"))
        ));
        comp.roll_to(id).unwrap();
        assert!(matches!(
            RevolveFeature::set_operation(&mut comp, id, 4),
            Err(FeatureError::InvalidArgument("operation"))
        ));
        RevolveFeature::set_operation(&mut comp, id, 0).unwrap();
        assert_eq!(
            RevolveFeature::new(&comp, id).operation(),
            Some(FeatureOperations::JoinFeatureOperation)
        );
        assert!(
            RevolveFeature::set_two_side_angle_extent(
                &mut comp,
                id,
                Some(deg(90.0)),
                Some(deg(90.0))
            )
            .unwrap()
        );
        assert!((compute_revolve(&comp, id).unwrap().volume.unwrap() - 2.0 * PI * PI).abs() < 1e-9);
        let params = RevolveFeature::new(&comp, id).angle_parameters();
        assert_eq!(params.len(), 2);
        // The one-sided d1 was freed; the names stay burned.
        assert_eq!(params[0].name(), "d2");
        assert!(matches!(
            RevolveFeature::new(&comp, id)
                .extent_definition()
                .unwrap()
                .kind(),
            ExtentKindData::TwoSidesAngle { .. }
        ));
        RevolveFeature::set_is_project_axis(&mut comp, id, true).unwrap();
        assert_eq!(RevolveFeature::new(&comp, id).is_project_axis(), Some(true));
        RevolveFeature::set_participant_bodies(&mut comp, id, None).unwrap();
        assert!(
            RevolveFeature::new(&comp, id)
                .participant_bodies()
                .is_empty()
        );
    }

    #[test]
    fn a_direct_design_revolves_without_state() {
        let mut comp = Component::new_direct();
        let mut input = disk_input(&mut comp);
        input.set_angle_extent(false, Some(deg(90.0))).unwrap();
        let id = add_revolve(&mut comp, &input).unwrap();
        let view = RevolveFeature::new(&comp, id);
        assert!(view.profile().is_none());
        assert!(view.extent_definition().is_none());
        assert!(view.angle_parameters().is_empty());
        assert_eq!(comp.params().len(), 0);
        // The direct branch still runs the request: no extent fails.
        let input = disk_input(&mut comp);
        assert_eq!(
            add_revolve(&mut comp, &input).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
    }
}
