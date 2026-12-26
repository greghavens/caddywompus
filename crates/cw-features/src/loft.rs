//! The Loft family model (A-L §14): `LoftFeatures`, `LoftFeatureInput`,
//! `LoftSections`/`LoftSection`, the end-condition classes (§14.4),
//! `LoftCenterLineOrRails`/`LoftCenterLineOrRail` and the feature-side views of
//! §14.6.
//!
//! Settled behaviour (§14.1–14.6, §24.6, §24.7, §28):
//!
//! - the input constructor initializes `isSolid` true, `isClosed`
//!   false and `isTangentEdgesMerged` true (U-LO3);
//! - `createInput(operation)` stores the operation through the input setter; an
//!   operation above 4 makes that setter fail and `createInput` reports code
//!   **2** (not 3), returning null (§14.1);
//! - `add` with fewer than two sections fails with code 3 before any request
//!   runs (§14.2);
//! - the section-add type test also accepts a single BRepEdge and a single
//!   SketchCurve on the **input** path (§14.3);
//! - after adding, the input sets the new section's default end condition:
//!   PointSharp for a SketchPoint or ConstructionPoint
//!   section, Free for every other kind (U-LO4 settled for the input);
//! - the end-condition setters run the settled checks on both the input and the
//!   feature side (U-LO1): a direction
//!   condition on anything but a sketch curve or profile, a point condition on
//!   anything but a sketch or construction point, and a tangent or smooth
//!   condition on anything but a non-empty `Path` whose entities all resolve to
//!   BRepEdges each fail with code 3. Sections other than first/last fail
//!   code 3 even on a closed loft (run E, §14.3);
//! - `endCondition` reads back only on the first and last sections of an
//!   **open** loft; otherwise null (§14.3);
//! - rails: `addCenterLine` clears any existing centerline or rails and appends
//!   one centerline; `addRail` releases a centerline before appending (U-LO2);
//! - U-LO6: `reorder(newIndex)` bounds-checks the current index and rejects a
//!   destination outside `[0, count)` before any mutation — code 3, order
//!   unchanged.
//!
//! The loft entity references (`SketchCurveId`, `SketchPointId`,
//! `ConstructionPointId`) are opaque handles defined here (the `PlaneId`
//! precedent, extent.rs): cw-features does not depend on the sketch crates.

mod compute;
use crate::component::{Component, ComponentId};
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::extrude::{FeatureOperations, ProfileId};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ParamId;
use cw_topology::{BodyId, EdgeId, FaceId};

// ---------------------------------------------------------------------------
// Enumerations (§14.2, §14.5, §2 enum table)
// ---------------------------------------------------------------------------

/// The loft edge alignments (§14.2): how the loft's boundary edges are aligned.
/// The default is **FreeEdges** (U-LO5 settled).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LoftEdgeAlignments {
    /// Free edges (default).
    FreeEdges = 0,
    /// Align edges.
    AlignEdges = 1,
    /// Align to surface.
    AlignToSurface = 2,
}

impl LoftEdgeAlignments {
    /// The raw API value.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// From the raw API value; out of range → code 3 (§2 enum table).
    pub fn from_api_value(value: i32) -> Result<Self, FeatureError> {
        match value {
            0 => Ok(Self::FreeEdges),
            1 => Ok(Self::AlignEdges),
            2 => Ok(Self::AlignToSurface),
            _ => Err(FeatureError::EnumOutOfRange("LoftEdgeAlignments")),
        }
    }
}

/// The rail edge conditions (§14.5): the continuity used when a rail is a
/// BRepEdge. Default **G0**; ignored for sketch geometry (no setter rejection).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum LoftRailEdgeConditions {
    /// G0 (positional) continuity — the default.
    #[default]
    G0 = 0,
    /// G1 (tangency) continuity.
    G1 = 1,
    /// G2 (curvature) continuity.
    G2 = 2,
}

impl LoftRailEdgeConditions {
    /// The raw API value.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// From the raw API value; out of range → code 3 (§2 enum table).
    pub fn from_api_value(value: i32) -> Result<Self, FeatureError> {
        match value {
            0 => Ok(Self::G0),
            1 => Ok(Self::G1),
            2 => Ok(Self::G2),
            _ => Err(FeatureError::EnumOutOfRange("LoftRailEdgeConditions")),
        }
    }
}

// ---------------------------------------------------------------------------
// Opaque loft entity handles (the `PlaneId` precedent)
// ---------------------------------------------------------------------------

/// An opaque sketch-curve reference. cw-features does not depend on the sketch
/// crates, so the loft carries the handle only (extent.rs `PlaneId` precedent).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SketchCurveId(pub(crate) ComponentId, pub(crate) u64);

impl SketchCurveId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u64 {
        self.1
    }

    /// The component that allocated this id.
    #[inline]
    #[must_use]
    pub const fn component(self) -> ComponentId {
        self.0
    }
}

/// An opaque sketch-point reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SketchPointId(pub(crate) ComponentId, pub(crate) u64);

impl SketchPointId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u64 {
        self.1
    }

    /// The component that allocated this id.
    #[inline]
    #[must_use]
    pub const fn component(self) -> ComponentId {
        self.0
    }
}

/// An opaque construction-point reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ConstructionPointId(pub(crate) ComponentId, pub(crate) u64);

impl ConstructionPointId {
    /// The raw allocation index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u64 {
        self.1
    }

    /// The component that allocated this id.
    #[inline]
    #[must_use]
    pub const fn component(self) -> ComponentId {
        self.0
    }
}

// ---------------------------------------------------------------------------
// Path (§6.1 M-Z): an ordered chain of entities
// ---------------------------------------------------------------------------

/// One entity inside a [`Path`]: a sketch curve or a BRep edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PathEntity {
    /// A sketch curve.
    SketchCurve(SketchCurveId),
    /// A BRep edge.
    BRepEdge(EdgeId),
}

impl PathEntity {
    /// The entity kind as a stable string (diagnostics and tests).
    #[must_use]
    pub const fn kind(self) -> &'static str {
        match self {
            Self::SketchCurve(_) => "SketchCurve",
            Self::BRepEdge(_) => "BRepEdge",
        }
    }
}

/// A path: an ordered chain of connected sketch curves and/or BRep edges
/// (M-Z §6.1). Loft sections and rails accept paths; the tangent and smooth end
/// conditions require a non-empty path whose entities all resolve to BRep edges
/// (U-LO1).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Path {
    entities: Vec<PathEntity>,
    /// Whether the chain closes on itself (§6.1 `isClosed`). The original computes
    /// this from the geometry; the model settles it from the registered curve
    /// geometry when the whole chain has one
    /// ([`crate::paths::record_path_entity_geometry`]) and otherwise keeps the
    /// stored flag (the pipe's distance rules read it, M-Z §7.1).
    closed: bool,
    /// The traversal-orientation flags parallel to `entities` (§6.2
    /// `isOpposedToEntity`): `false` — the chain traverses the entity in its
    /// source's natural direction. The path builder settles them when the
    /// chain geometry is registered; a handle-only path reports the natural
    /// direction everywhere.
    opposed: Vec<bool>,
}

impl Path {
    /// An empty path.
    #[must_use]
    pub fn new() -> Self {
        Self {
            entities: Vec::new(),
            opposed: Vec::new(),
            closed: false,
        }
    }

    /// A path over `entities` in the given order (handle-only: every entity
    /// reports the natural traversal direction).
    #[must_use]
    pub fn from_entities(entities: Vec<PathEntity>) -> Self {
        Self {
            opposed: vec![false; entities.len()],
            entities,
            closed: false,
        }
    }

    /// A path over `entities` with the closure flag set (§6.1 `isClosed`).
    #[must_use]
    pub fn from_entities_closed(entities: Vec<PathEntity>, closed: bool) -> Self {
        Self {
            opposed: vec![false; entities.len()],
            entities,
            closed,
        }
    }

    /// Whether the chain closes on itself (§6.1 `isClosed`, read-only in the API).
    #[must_use]
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// The entities in chain order.
    #[must_use]
    pub fn entities(&self) -> &[PathEntity] {
        &self.entities
    }

    /// `item(index)` (§6.1): the entity in connection order; an out-of-range
    /// index gives `None` without an error (§6.1: `item` returns null).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<PathEntity> {
        self.entities.get(index).copied()
    }

    /// `count` (§6.1): the number of entities (the API-named alias of
    /// [`Path::len`]).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.entities.len()
    }

    /// Appends entities in chain order (§6.1 `addCurves` backs this; the
    /// appended entities report the natural traversal direction and the
    /// closure flag is untouched — the path builder re-settles both from the
    /// registered geometry).
    pub fn append_entities(&mut self, entities: Vec<PathEntity>) {
        self.opposed
            .extend(std::iter::repeat_n(false, entities.len()));
        self.entities.extend(entities);
    }

    /// The number of entities.
    #[must_use]
    pub fn len(&self) -> usize {
        self.entities.len()
    }

    /// True when the path has no entities.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entities.is_empty()
    }

    /// True when every entity is a BRep edge (the U-LO1 tangent/smooth check).
    #[must_use]
    pub fn all_brep_edges(&self) -> bool {
        self.entities
            .iter()
            .all(|e| matches!(e, PathEntity::BRepEdge(_)))
    }

    /// A settled view of the entity at `index` (§6.2: `curve`, `curveType`,
    /// `parentPath` and `isOpposedToEntity`); `None` past the end of the path
    /// (like [`Path::item`]).
    #[must_use]
    pub fn entity_view(&self, index: usize) -> Option<crate::paths::PathEntityView<'_>> {
        (index < self.entities.len()).then(|| crate::paths::PathEntityView::new(self, index))
    }

    /// §6.2 `isOpposedToEntity` for the entity at `index`: true when the
    /// chain traverses it opposite to the source's natural direction. The
    /// path builder settles the flags; an unset index (handle-only paths)
    /// reports the natural direction.
    pub(crate) fn is_opposed_at(&self, index: usize) -> bool {
        self.opposed.get(index).copied().unwrap_or(false)
    }

    /// Replaces the traversal-orientation flags (the path builder records the
    /// orientations it settles; the flags run parallel to `entities`).
    pub(crate) fn set_opposed_flags(&mut self, opposed: Vec<bool>) {
        self.opposed = opposed;
    }

    /// Records the computed §6.1 `isClosed` flag (the path builder settles it
    /// from the registered geometry).
    pub(crate) fn set_closed(&mut self, closed: bool) {
        self.closed = closed;
    }
}

// ---------------------------------------------------------------------------
// Section entities (§14.3)
// ---------------------------------------------------------------------------

/// The entity a loft section is defined from (§14.3). The accepted kinds on the
/// input path are BRepFace, Profile, Path, SketchPoint, ConstructionPoint and
/// a contiguous collection of Profiles; the input type test also accepts a
/// single BRepEdge and a single SketchCurve.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LoftSectionEntity {
    /// A BRep face.
    BRepFace(FaceId),
    /// A single BRep edge (input path only).
    BRepEdge(EdgeId),
    /// A profile.
    Profile(ProfileId),
    /// A sketch curve (input path only).
    SketchCurve(SketchCurveId),
    /// A sketch point.
    SketchPoint(SketchPointId),
    /// A construction point.
    ConstructionPoint(ConstructionPointId),
    /// A path of connected edges or curves.
    Path(Path),
    /// A contiguous collection of profiles whose Profiles touch each other.
    ///
    /// The contiguity is a geometric property the map does not settle a check
    /// for at this layer, so the collection is accepted without a contiguity
    /// check.
    ProfileCollection(Vec<ProfileId>),
}

impl LoftSectionEntity {
    /// The entity kind as a stable string.
    #[must_use]
    pub fn kind(&self) -> &'static str {
        match self {
            Self::BRepFace(_) => "BRepFace",
            Self::BRepEdge(_) => "BRepEdge",
            Self::Profile(_) => "Profile",
            Self::SketchCurve(_) => "SketchCurve",
            Self::SketchPoint(_) => "SketchPoint",
            Self::ConstructionPoint(_) => "ConstructionPoint",
            Self::Path(_) => "Path",
            Self::ProfileCollection(_) => "ProfileCollection",
        }
    }

    /// True for the point kinds (SketchPoint, ConstructionPoint): the point
    /// end conditions are only meaningful on these (U-LO1).
    #[must_use]
    pub fn is_point(&self) -> bool {
        matches!(self, Self::SketchPoint(_) | Self::ConstructionPoint(_))
    }
}

// ---------------------------------------------------------------------------
// End conditions (§14.4)
// ---------------------------------------------------------------------------

/// The end condition of a loft section (§14.3, §14.4). The subclasses of
/// `LoftEndCondition` are modeled as the variants of this enum; the `Base`
/// values are ValueInputs on the input side and settled expressions on the
/// feature side (§14.4).
#[derive(Clone, Debug, PartialEq)]
pub enum LoftEndCondition {
    /// Free (the default for non-point sections, U-LO4).
    Free,
    /// A direction condition: angle (radians or an angle expression, default
    /// 0.0) and weight (unitless, default 1.0, must be > 0).
    Direction {
        /// The take-off angle.
        angle: ValueInput,
        /// The take-off weight.
        weight: ValueInput,
    },
    /// Tangent to the adjacent face: weight (default 1.0, > 0); requires a
    /// non-empty path of BRep edges (U-LO1).
    Tangent {
        /// The tangency weight.
        weight: ValueInput,
    },
    /// Smooth (G2) to the adjacent face: weight (default 1.0, > 0); requires a
    /// non-empty path of BRep edges (U-LO1).
    Smooth {
        /// The smoothness weight.
        weight: ValueInput,
    },
    /// Point-sharp (the default for point sections, U-LO4).
    PointSharp,
    /// Point-tangent: weight (default 1.0, > 0); point sections only.
    PointTangent {
        /// The tangency weight.
        weight: ValueInput,
    },
}

impl LoftEndCondition {
    /// The default end condition for a section of `entity` (§14.3, U-LO4):
    /// PointSharp for a point section, Free otherwise.
    #[must_use]
    pub fn default_for(entity: &LoftSectionEntity) -> Self {
        if entity.is_point() {
            Self::PointSharp
        } else {
            Self::Free
        }
    }

    /// The condition kind as a stable string.
    #[must_use]
    pub fn kind(&self) -> &'static str {
        match self {
            Self::Free => "Free",
            Self::Direction { .. } => "Direction",
            Self::Tangent { .. } => "Tangent",
            Self::Smooth { .. } => "Smooth",
            Self::PointSharp => "PointSharp",
            Self::PointTangent { .. } => "PointTangent",
        }
    }

    /// The weight, for the conditions that carry one.
    #[must_use]
    pub fn weight(&self) -> Option<&ValueInput> {
        match self {
            Self::Direction { weight, .. }
            | Self::Tangent { weight }
            | Self::Smooth { weight }
            | Self::PointTangent { weight } => Some(weight),
            Self::Free | Self::PointSharp => None,
        }
    }

    /// The angle, for the direction condition.
    #[must_use]
    pub fn angle(&self) -> Option<&ValueInput> {
        match self {
            Self::Direction { angle, .. } => Some(angle),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// Rails (§14.5)
// ---------------------------------------------------------------------------

/// The entity a rail (or centerline) is defined from (§14.5): one sketch
/// entity, one BRepEdge, a Path, or a Profile.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LoftRailEntity {
    /// A sketch curve.
    SketchCurve(SketchCurveId),
    /// A BRep edge.
    BRepEdge(EdgeId),
    /// A path of connected edges or curves.
    Path(Path),
    /// A profile.
    Profile(ProfileId),
}

impl LoftRailEntity {
    /// The entity kind as a stable string.
    #[must_use]
    pub fn kind(&self) -> &'static str {
        match self {
            Self::SketchCurve(_) => "SketchCurve",
            Self::BRepEdge(_) => "BRepEdge",
            Self::Path(_) => "Path",
            Self::Profile(_) => "Profile",
        }
    }
}

/// The stored rail/centerline state of a loft (§14.5).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LoftRailState {
    /// The rail's entity.
    entity: LoftRailEntity,
    /// Whether this entry is a centerline (only one may exist, U-LO2).
    is_center_line: bool,
    /// The edge continuity, default G0; used only when the rail is a BRepEdge
    /// (no setter rejection for other kinds — §14.5).
    edge_condition: LoftRailEdgeConditions,
}

impl LoftRailState {
    /// A new rail state.
    pub(crate) fn new(entity: LoftRailEntity, is_center_line: bool) -> Self {
        Self {
            entity,
            is_center_line,
            edge_condition: LoftRailEdgeConditions::default(),
        }
    }

    /// `isCenterLine` (§14.5).
    #[must_use]
    pub fn is_center_line(&self) -> bool {
        self.is_center_line
    }

    /// `entity` (§14.5).
    #[must_use]
    pub fn entity(&self) -> &LoftRailEntity {
        &self.entity
    }

    /// `edgeCondition` (§14.5), default G0.
    #[must_use]
    pub fn edge_condition(&self) -> LoftRailEdgeConditions {
        self.edge_condition
    }

    /// `edgeCondition(value)` (§14.5): gated setter; the value applies to any
    /// rail kind (the "used only for BRepEdge" rule is a compute-time
    /// distinction, not a setter rejection).
    pub fn set_edge_condition(&mut self, condition: LoftRailEdgeConditions) {
        self.edge_condition = condition;
    }

    /// `entity(value)` (§14.5): gated setter; the kind must be accepted
    /// (sketch entity, BRepEdge, Path or Profile).
    pub fn set_entity(&mut self, entity: LoftRailEntity) -> Result<(), FeatureError> {
        self.entity = entity;
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Section state and loft state (§14.3, §14.6)
// ---------------------------------------------------------------------------

/// The stored state of one loft section (§14.3).
#[derive(Clone, Debug, PartialEq)]
pub struct LoftSectionState {
    /// The section's entity.
    entity: LoftSectionEntity,
    /// The section's end condition (default per U-LO4).
    end_condition: LoftEndCondition,
}

impl LoftSectionState {
    /// A new section state with the U-LO4 default end condition.
    pub(crate) fn new(entity: LoftSectionEntity) -> Self {
        let end_condition = LoftEndCondition::default_for(&entity);
        Self {
            entity,
            end_condition,
        }
    }

    /// `entity` (§14.3).
    #[must_use]
    pub fn entity(&self) -> &LoftSectionEntity {
        &self.entity
    }

    /// `endCondition` (§14.3): valid only on the first and last sections of an
    /// open loft; the view applies that gate (§14.3).
    #[must_use]
    pub fn end_condition(&self) -> &LoftEndCondition {
        &self.end_condition
    }

    /// Sets the entity; the end condition resets to the U-LO4 default for the
    /// new kind (a section's kind change re-defaults the condition).
    pub(crate) fn set_entity(&mut self, entity: LoftSectionEntity) {
        self.end_condition = LoftEndCondition::default_for(&entity);
        self.entity = entity;
    }

    /// Sets the end condition.
    pub(crate) fn set_end_condition(&mut self, condition: LoftEndCondition) {
        self.end_condition = condition;
    }
}

/// The stored state of a loft feature (§14.6). Sections and rails live in the
/// component's arena through the [`crate::component::Component`] accessors; this
/// struct carries the scalar members and the indices into the state vectors.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftState {
    /// The section states in use order (§14.3).
    sections: Vec<LoftSectionState>,
    /// The rail/centerline states (§14.5).
    rails: Vec<LoftRailState>,
    /// `operation` (§14.6).
    operation: FeatureOperations,
    /// `isSolid` (§14.2): default true (U-LO3).
    is_solid: bool,
    /// `isClosed` (§14.2): default false.
    is_closed: bool,
    /// `isTangentEdgesMerged` (§14.2): default true (U-LO3).
    is_tangent_edges_merged: bool,
    /// `startLoftEdgeAlignment` (§14.2): default FreeEdges (U-LO5).
    start_alignment: LoftEdgeAlignments,
    /// `endLoftEdgeAlignment` (§14.2): default FreeEdges (U-LO5).
    end_alignment: LoftEdgeAlignments,
    /// `participantBodies` (§14.2): unset (all intersected) is an empty vector.
    participant_bodies: Vec<BodyId>,
    /// `targetBaseFeature` (§14.2): null by default.
    target_base_feature: Option<FeatureId>,
    /// The role parameters the end conditions need, in the order Start Weight,
    /// Start TakeOff Angle, End Weight, End TakeOff Angle, skipping those the
    /// conditions do not use.
    param_ids: Vec<ParamId>,
}

impl LoftState {
    /// A new loft state from the settled input defaults (§14.2).
    pub(crate) fn new(input: &LoftFeatureInput) -> Self {
        Self {
            sections: input
                .loft_sections
                .sections
                .iter()
                .map(|s| {
                    let mut section = LoftSectionState::new(s.entity().clone());
                    section.set_end_condition(s.end_condition().clone());
                    section
                })
                .collect(),
            rails: input
                .center_line_or_rails
                .rails
                .iter()
                .map(|r| LoftRailState::new(r.entity.clone(), r.is_center_line))
                .collect(),
            operation: input.operation,
            is_solid: input.is_solid,
            is_closed: input.is_closed,
            is_tangent_edges_merged: input.is_tangent_edges_merged,
            start_alignment: input.start_alignment,
            end_alignment: input.end_alignment,
            participant_bodies: input.participant_bodies.clone(),
            target_base_feature: input.target_base_feature,
            param_ids: Vec::new(),
        }
    }

    /// The section states in use order.
    #[must_use]
    pub fn sections(&self) -> &[LoftSectionState] {
        &self.sections
    }

    /// The rail states.
    #[must_use]
    pub fn rails(&self) -> &[LoftRailState] {
        &self.rails
    }

    /// `operation`.
    #[must_use]
    pub fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// Sets the operation (§14.6, **[RB]** at the view).
    pub(crate) fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation;
    }

    /// `isSolid` (get-only, §14.6).
    #[must_use]
    pub fn is_solid(&self) -> bool {
        self.is_solid
    }

    /// `isClosed` (§14.6).
    #[must_use]
    pub fn is_closed(&self) -> bool {
        self.is_closed
    }

    /// Sets `isClosed` (§14.6).
    pub(crate) fn set_is_closed(&mut self, is_closed: bool) {
        self.is_closed = is_closed;
    }

    /// `isTangentEdgesMerged` (§14.6).
    #[must_use]
    pub fn is_tangent_edges_merged(&self) -> bool {
        self.is_tangent_edges_merged
    }

    /// Sets `isTangentEdgesMerged` (§14.6).
    pub(crate) fn set_is_tangent_edges_merged(&mut self, merged: bool) {
        self.is_tangent_edges_merged = merged;
    }

    /// `startLoftEdgeAlignment` (§14.6).
    #[must_use]
    pub fn start_alignment(&self) -> LoftEdgeAlignments {
        self.start_alignment
    }

    /// Sets `startLoftEdgeAlignment` (§14.6).
    pub(crate) fn set_start_alignment(&mut self, alignment: LoftEdgeAlignments) {
        self.start_alignment = alignment;
    }

    /// `endLoftEdgeAlignment` (§14.6).
    #[must_use]
    pub fn end_alignment(&self) -> LoftEdgeAlignments {
        self.end_alignment
    }

    /// Sets `endLoftEdgeAlignment` (§14.6).
    pub(crate) fn set_end_alignment(&mut self, alignment: LoftEdgeAlignments) {
        self.end_alignment = alignment;
    }

    /// `participantBodies` (§14.6).
    #[must_use]
    pub fn participant_bodies(&self) -> &[BodyId] {
        &self.participant_bodies
    }

    /// Sets `participantBodies` (§14.6).
    pub(crate) fn set_participant_bodies(&mut self, bodies: Vec<BodyId>) {
        self.participant_bodies = bodies;
    }

    /// `targetBaseFeature` (§14.2).
    #[must_use]
    pub fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// The §24.6 role parameter ids (set after the feature is added).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<ParamId>) {
        self.param_ids = param_ids;
    }

    /// The §24.6 role parameter ids.
    #[must_use]
    pub fn param_ids(&self) -> &[ParamId] {
        &self.param_ids
    }
}

// ---------------------------------------------------------------------------
// Input-side collections (§14.2, §14.3, §14.5)
// ---------------------------------------------------------------------------

/// One section on the input side: the entity plus the settled default end
/// condition (U-LO4).
#[derive(Clone, Debug, PartialEq)]
pub struct LoftSectionInput {
    entity: LoftSectionEntity,
    end_condition: LoftEndCondition,
}

impl LoftSectionInput {
    /// A new input section with the U-LO4 default end condition.
    pub(crate) fn new(entity: LoftSectionEntity) -> Self {
        let end_condition = LoftEndCondition::default_for(&entity);
        Self {
            entity,
            end_condition,
        }
    }

    /// The section's entity.
    #[must_use]
    pub fn entity(&self) -> &LoftSectionEntity {
        &self.entity
    }

    /// The section's end condition.
    #[must_use]
    pub fn end_condition(&self) -> &LoftEndCondition {
        &self.end_condition
    }
}

/// `LoftSectionsInput` (§14.3): the input-side section list. `add` runs the
/// settled kind test — BRepFace, Profile, Path, SketchPoint,
/// ConstructionPoint, a contiguous Profile collection, and (input path only) a
/// single BRepEdge or SketchCurve; anything else fails with code 3.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LoftSectionsInput {
    pub(crate) sections: Vec<LoftSectionInput>,
}

impl LoftSectionsInput {
    /// An empty section list.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§14.3).
    #[must_use]
    pub fn count(&self) -> usize {
        self.sections.len()
    }

    /// `item(index)` (§14.3): the signed index is out of range or negative →
    /// code 3 (§24.7).
    pub fn item(&self, index: i32) -> Result<&LoftSectionInput, FeatureError> {
        let idx = usize::try_from(index).map_err(|_| FeatureError::BadIndex)?;
        self.sections.get(idx).ok_or(FeatureError::BadIndex)
    }

    /// The sections in use order.
    #[must_use]
    pub fn items(&self) -> &[LoftSectionInput] {
        &self.sections
    }

    /// `add(entity)` (§14.3): the settled kind test, then append with the
    /// U-LO4 default end condition. Returns the new section's index.
    pub fn add(&mut self, entity: LoftSectionEntity) -> Result<usize, FeatureError> {
        match &entity {
            // Accepted kinds (§14.3): BRepFace; Profile; Path; SketchPoint;
            // ConstructionPoint; contiguous Profile collection. The input type
            // test also accepts a single BRepEdge and a single SketchCurve.
            LoftSectionEntity::BRepFace(_)
            | LoftSectionEntity::Profile(_)
            | LoftSectionEntity::Path(_)
            | LoftSectionEntity::SketchPoint(_)
            | LoftSectionEntity::ConstructionPoint(_)
            | LoftSectionEntity::ProfileCollection(_)
            | LoftSectionEntity::BRepEdge(_)
            | LoftSectionEntity::SketchCurve(_) => {}
        }
        self.sections.push(LoftSectionInput::new(entity));
        Ok(self.sections.len() - 1)
    }

    /// `setFreeEndCondition()` on an input section: first or last section
    /// only.
    pub fn set_free_end_condition(&mut self, index: i32) -> Result<(), FeatureError> {
        self.set_end_condition(index, LoftEndCondition::Free)
    }

    /// `setDirectionEndCondition(angle, weight)` on an input section: a sketch
    /// curve or profile section, first or last; angle default 0, weight
    /// default 1 and positive.
    pub fn set_direction_end_condition(
        &mut self,
        index: i32,
        angle: Option<ValueInput>,
        weight: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        self.set_end_condition(
            index,
            LoftEndCondition::Direction {
                angle: angle.unwrap_or(ValueInput::Real(0.0)),
                weight: weight.unwrap_or(ValueInput::Real(1.0)),
            },
        )
    }

    /// `setTangentEndCondition(weight)` on an input section: a non-empty path
    /// of BRep edges, first or last; weight default 1 and positive.
    pub fn set_tangent_end_condition(
        &mut self,
        index: i32,
        weight: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        self.set_end_condition(
            index,
            LoftEndCondition::Tangent {
                weight: weight.unwrap_or(ValueInput::Real(1.0)),
            },
        )
    }

    /// `setSmoothEndCondition(weight)` on an input section: the tangent rules.
    pub fn set_smooth_end_condition(
        &mut self,
        index: i32,
        weight: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        self.set_end_condition(
            index,
            LoftEndCondition::Smooth {
                weight: weight.unwrap_or(ValueInput::Real(1.0)),
            },
        )
    }

    /// `setPointSharpEndCondition()` on an input section: a point section,
    /// first or last.
    pub fn set_point_sharp_end_condition(&mut self, index: i32) -> Result<(), FeatureError> {
        self.set_end_condition(index, LoftEndCondition::PointSharp)
    }

    /// `setPointTangentEndCondition(weight)` on an input section: a point
    /// section, first or last; weight default 1 and positive.
    pub fn set_point_tangent_end_condition(
        &mut self,
        index: i32,
        weight: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        self.set_end_condition(
            index,
            LoftEndCondition::PointTangent {
                weight: weight.unwrap_or(ValueInput::Real(1.0)),
            },
        )
    }

    fn set_end_condition(
        &mut self,
        index: i32,
        condition: LoftEndCondition,
    ) -> Result<(), FeatureError> {
        let idx = end_condition_index(self.sections.len(), index)?;
        check_end_condition(&self.sections[idx].entity, &condition)?;
        self.sections[idx].end_condition = condition;
        Ok(())
    }
}

/// One rail/centerline entry on the input side.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftCenterLineOrRailInput {
    pub(crate) entity: LoftRailEntity,
    pub(crate) is_center_line: bool,
    pub(crate) edge_condition: LoftRailEdgeConditions,
}

/// `LoftCenterLineOrRailsInput` (§14.5): the input-side rail list.
/// `addCenterLine` clears any existing centerline or rails and appends one
/// centerline; `addRail` releases a centerline before appending (U-LO2).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LoftCenterLineOrRailsInput {
    pub(crate) rails: Vec<LoftCenterLineOrRailInput>,
}

impl LoftCenterLineOrRailsInput {
    /// An empty rail list.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§14.5).
    #[must_use]
    pub fn count(&self) -> usize {
        self.rails.len()
    }

    /// `item(index)` (§14.5): signed index, out of range or negative → code 3
    /// (the rails checks at two sites, §24.7).
    pub fn item(&self, index: i32) -> Result<&LoftCenterLineOrRailInput, FeatureError> {
        let idx = usize::try_from(index).map_err(|_| FeatureError::BadIndex)?;
        self.rails.get(idx).ok_or(FeatureError::BadIndex)
    }

    /// `isCenterLine` (§14.5): whether the current definition is a centerline
    /// (as opposed to rails) — true when the single entry is a centerline.
    #[must_use]
    pub fn is_center_line(&self) -> bool {
        self.rails
            .first()
            .is_some_and(|rail| rail.is_center_line && self.rails.len() == 1)
    }

    /// `addCenterLine(entity)` (§14.5): only one centerline is allowed; adding
    /// one removes any existing centerline or rails. Accepted kinds: one
    /// sketch curve, one BRepEdge, or a Path (Profile rejected, code 3 —
    /// documented from §14.5's entity list).
    pub fn add_center_line(&mut self, entity: LoftRailEntity) -> Result<usize, FeatureError> {
        match &entity {
            LoftRailEntity::SketchCurve(_) | LoftRailEntity::BRepEdge(_) => {}
            LoftRailEntity::Path(_) => {}
            LoftRailEntity::Profile(_) => {
                return Err(FeatureError::RequestFailed(
                    "a centerline must be a sketch curve, a BRepEdge or a Path",
                ));
            }
        }
        self.rails.clear();
        self.rails.push(LoftCenterLineOrRailInput {
            entity,
            is_center_line: true,
            edge_condition: LoftRailEdgeConditions::default(),
        });
        Ok(self.rails.len() - 1)
    }

    /// `addRail(entity)` (§14.5): on the input, adding a rail releases any
    /// centerline before appending the rail. Accepted kinds: one sketch
    /// entity, one BRepEdge, a Path, or a Profile.
    pub fn add_rail(&mut self, entity: LoftRailEntity) -> Result<usize, FeatureError> {
        if self.rails.first().is_some_and(|rail| rail.is_center_line) {
            self.rails.clear();
        }
        self.rails.push(LoftCenterLineOrRailInput {
            entity,
            is_center_line: false,
            edge_condition: LoftRailEdgeConditions::default(),
        });
        Ok(self.rails.len() - 1)
    }
}

/// `LoftFeatureInput` (§14.2): the settled defaults are the constructor's
/// (isSolid true, isClosed false, isTangentEdgesMerged true,
/// U-LO3) and the alignment defaults (U-LO5: FreeEdges).
#[derive(Clone, Debug, PartialEq)]
pub struct LoftFeatureInput {
    /// `loftSections` (§14.2): two or more sections are needed.
    pub loft_sections: LoftSectionsInput,
    /// `centerLineOrRails` (§14.2).
    pub center_line_or_rails: LoftCenterLineOrRailsInput,
    /// `operation` (§14.2): from `createInput`.
    pub operation: FeatureOperations,
    /// `creationOccurrence` (§14.2): null by default.
    pub creation_occurrence: Option<crate::assembly::OccurrenceId>,
    /// `isSolid` (§14.2): **true** (constructor, U-LO3).
    pub is_solid: bool,
    /// `targetBaseFeature` (§14.2): null by default.
    pub target_base_feature: Option<FeatureId>,
    /// `participantBodies` (§14.2): unset (all intersected) is empty.
    pub participant_bodies: Vec<BodyId>,
    /// `isClosed` (§14.2): **false**.
    pub is_closed: bool,
    /// `isTangentEdgesMerged` (§14.2): **true** (U-LO3).
    pub is_tangent_edges_merged: bool,
    /// `startLoftEdgeAlignment` (§14.2): **FreeEdges** (U-LO5).
    pub start_alignment: LoftEdgeAlignments,
    /// `endLoftEdgeAlignment` (§14.2): **FreeEdges** (U-LO5).
    pub end_alignment: LoftEdgeAlignments,
}

impl LoftFeatureInput {
    /// The constructor (§14.2, U-LO3): isSolid true, isClosed
    /// false, isTangentEdgesMerged true, alignments FreeEdges (U-LO5).
    #[must_use]
    pub fn new() -> Self {
        Self {
            loft_sections: LoftSectionsInput::new(),
            center_line_or_rails: LoftCenterLineOrRailsInput::new(),
            operation: FeatureOperations::NewBodyFeatureOperation,
            creation_occurrence: None,
            is_solid: true,
            target_base_feature: None,
            participant_bodies: Vec::new(),
            is_closed: false,
            is_tangent_edges_merged: true,
            start_alignment: LoftEdgeAlignments::FreeEdges,
            end_alignment: LoftEdgeAlignments::FreeEdges,
        }
    }

    /// `loftSections` (§14.2).
    #[must_use]
    pub fn loft_sections(&self) -> &LoftSectionsInput {
        &self.loft_sections
    }

    /// `loftSections` (mut).
    #[must_use]
    pub fn loft_sections_mut(&mut self) -> &mut LoftSectionsInput {
        &mut self.loft_sections
    }

    /// `centerLineOrRails` (§14.2).
    #[must_use]
    pub fn center_line_or_rails(&self) -> &LoftCenterLineOrRailsInput {
        &self.center_line_or_rails
    }

    /// `centerLineOrRails` (mut).
    #[must_use]
    pub fn center_line_or_rails_mut(&mut self) -> &mut LoftCenterLineOrRailsInput {
        &mut self.center_line_or_rails
    }

    /// `operation` (§14.2).
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// `operation(value)` (§14.2): the input setter; an operation above 4
    /// fails (code 3 at the setter; `createInput` reports code 2, §14.1).
    pub fn set_operation(&mut self, operation: FeatureOperations) -> Result<(), FeatureError> {
        self.operation = operation;
        Ok(())
    }

    /// `creationOccurrence` (§14.2).
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<crate::assembly::OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence(value)` (§14.2).
    pub fn set_creation_occurrence(
        &mut self,
        occurrence: crate::assembly::OccurrenceId,
    ) -> Result<(), FeatureError> {
        self.creation_occurrence = Some(occurrence);
        Ok(())
    }

    /// `isSolid` (§14.2): default true.
    #[must_use]
    pub const fn is_solid(&self) -> bool {
        self.is_solid
    }

    /// `isSolid(value)` (§14.2).
    pub fn set_is_solid(&mut self, is_solid: bool) -> Result<(), FeatureError> {
        self.is_solid = is_solid;
        Ok(())
    }

    /// `targetBaseFeature` (§14.2).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature(value)` (§14.2).
    pub fn set_target_base_feature(&mut self, feature: FeatureId) -> Result<(), FeatureError> {
        self.target_base_feature = Some(feature);
        Ok(())
    }

    /// `participantBodies` (§14.2).
    #[must_use]
    pub fn participant_bodies(&self) -> &[BodyId] {
        &self.participant_bodies
    }

    /// `participantBodies(value)` (§14.2).
    pub fn set_participant_bodies(&mut self, bodies: Vec<BodyId>) -> Result<(), FeatureError> {
        self.participant_bodies = bodies;
        Ok(())
    }

    /// `isClosed` (§14.2): default false.
    #[must_use]
    pub const fn is_closed(&self) -> bool {
        self.is_closed
    }

    /// `isClosed(value)` (§14.2).
    pub fn set_is_closed(&mut self, is_closed: bool) -> Result<(), FeatureError> {
        self.is_closed = is_closed;
        Ok(())
    }

    /// `isTangentEdgesMerged` (§14.2): default true (U-LO3).
    #[must_use]
    pub const fn is_tangent_edges_merged(&self) -> bool {
        self.is_tangent_edges_merged
    }

    /// `isTangentEdgesMerged(value)` (§14.2).
    pub fn set_is_tangent_edges_merged(&mut self, merged: bool) -> Result<(), FeatureError> {
        self.is_tangent_edges_merged = merged;
        Ok(())
    }

    /// `startLoftEdgeAlignment` (§14.2): default FreeEdges (U-LO5).
    #[must_use]
    pub const fn start_alignment(&self) -> LoftEdgeAlignments {
        self.start_alignment
    }

    /// `startLoftEdgeAlignment(value)` (§14.2).
    pub fn set_start_alignment(
        &mut self,
        alignment: LoftEdgeAlignments,
    ) -> Result<(), FeatureError> {
        self.start_alignment = alignment;
        Ok(())
    }

    /// `endLoftEdgeAlignment` (§14.2): default FreeEdges (U-LO5).
    #[must_use]
    pub const fn end_alignment(&self) -> LoftEdgeAlignments {
        self.end_alignment
    }

    /// `endLoftEdgeAlignment(value)` (§14.2).
    pub fn set_end_alignment(&mut self, alignment: LoftEdgeAlignments) -> Result<(), FeatureError> {
        self.end_alignment = alignment;
        Ok(())
    }
}

impl Default for LoftFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------------------
// Feature-side views (§14.3, §14.5, §14.6)
// ---------------------------------------------------------------------------

/// One feature-side section handle (§14.3). Getters read the stored state;
/// the setters are associated functions on [`LoftSections`] taking the mutable
/// component (the fillet/chamfer lane convention).
#[derive(Clone, Copy, Debug)]
pub struct LoftSection<'a> {
    comp: &'a Component,
    feature: FeatureId,
    index: usize,
}

impl<'a> LoftSection<'a> {
    fn new(comp: &'a Component, feature: FeatureId, index: usize) -> Self {
        Self {
            comp,
            feature,
            index,
        }
    }

    /// This section's 0-based use-order index (`index`, §14.3).
    #[must_use]
    pub const fn index(&self) -> usize {
        self.index
    }

    /// `entity` (§14.3).
    #[must_use]
    pub fn entity(&self) -> Option<&'a LoftSectionEntity> {
        self.comp
            .loft_state(self.feature)?
            .sections
            .get(self.index)
            .map(|s| s.entity())
    }

    /// `endCondition` (§14.3), not gated: the first section reads the stored
    /// start condition and the last the stored end condition, on open and
    /// closed lofts alike; a middle section fails with code 3. A feature
    /// without stored loft state (a direct design) reads null.
    pub fn end_condition(&self) -> Result<Option<&'a LoftEndCondition>, FeatureError> {
        let Some(state) = self.comp.loft_state(self.feature) else {
            return Ok(None);
        };
        let last = state.sections.len().wrapping_sub(1);
        if self.index != 0 && self.index != last {
            return Err(FeatureError::RequestFailed(
                "only the first and last sections have an end condition",
            ));
        }
        Ok(state
            .sections
            .get(self.index)
            .map(LoftSectionState::end_condition))
    }
}

/// `LoftSections` on a created feature (§14.3). The setters run the roll-back
/// gate first (**[RB]**), then the settled U-LO1 checks; failures leave the
/// order unchanged.
#[derive(Clone, Copy, Debug)]
pub struct LoftSections<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> LoftSections<'a> {
    fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// `count` (§14.3).
    #[must_use]
    pub fn count(&self) -> usize {
        self.comp
            .loft_state(self.feature)
            .map_or(0, |state| state.sections().len())
    }

    /// `item(index)` (§14.3): the signed index is out of range or negative →
    /// code 3; a dead slot → code 2 (§1.2).
    pub fn item(&self, index: i32) -> Result<LoftSection<'a>, FeatureError> {
        let state = self
            .comp
            .loft_state(self.feature)
            .ok_or(FeatureError::EmptySlot)?;
        let idx = usize::try_from(index).map_err(|_| FeatureError::BadIndex)?;
        if state.sections().get(idx).is_none() {
            return Err(FeatureError::BadIndex);
        }
        Ok(LoftSection::new(self.comp, self.feature, idx))
    }

    /// The stored sections' entities in use order (diagnostics and tests).
    #[must_use]
    pub fn items_indexed(&self) -> Vec<(usize, &'a LoftSectionEntity)> {
        self.comp
            .loft_state(self.feature)
            .map_or_else(Vec::new, |state| {
                state
                    .sections()
                    .iter()
                    .enumerate()
                    .map(|(i, s)| (i, s.entity()))
                    .collect()
            })
    }

    /// `add(entity)` (§14.3) **[RB]**: gate first, then the settled kind test
    /// and the U-LO4 default end condition; returns the new section's index.
    pub fn add(
        comp: &mut Component,
        feature: FeatureId,
        entity: LoftSectionEntity,
    ) -> Result<usize, FeatureError> {
        comp.rollback_state(feature).check()?;
        match &entity {
            LoftSectionEntity::BRepFace(_)
            | LoftSectionEntity::Profile(_)
            | LoftSectionEntity::Path(_)
            | LoftSectionEntity::SketchPoint(_)
            | LoftSectionEntity::ConstructionPoint(_)
            | LoftSectionEntity::ProfileCollection(_)
            | LoftSectionEntity::BRepEdge(_)
            | LoftSectionEntity::SketchCurve(_) => {}
        }
        let Some(state) = comp.loft_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        state.sections.push(LoftSectionState::new(entity));
        let index = state.sections.len() - 1;
        mark_recompute(comp, feature);
        Ok(index)
    }

    /// `entity(value)` (§14.3) **[RB]**: same kinds as `add`; the end condition
    /// re-defaults to the U-LO4 value for the new kind.
    pub fn set_entity(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
        entity: LoftSectionEntity,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.loft_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let idx = usize::try_from(index).map_err(|_| FeatureError::BadIndex)?;
        let section = state.sections.get_mut(idx).ok_or(FeatureError::BadIndex)?;
        section.set_entity(entity);
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `deleteMe()` (§14.3) **[RB]**: removes the section; the others keep
    /// their relative order.
    pub fn delete_me(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.loft_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let idx = usize::try_from(index).map_err(|_| FeatureError::BadIndex)?;
        if idx >= state.sections.len() {
            return Err(FeatureError::BadIndex);
        }
        state.sections.remove(idx);
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `reorder(newIndex)` (§14.3, U-LO6) **[RB]**: moves the section; the
    /// others keep their relative order. The current index is bounds-checked
    /// first; a destination outside `[0, count)` is rejected **before any
    /// mutation** with code 3 and the order is unchanged (the settled API
    /// returns false + code 3; the crate contract is `Err(BadIndex)`).
    pub fn reorder(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
        new_index: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.loft_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let count = state.sections.len();
        let cur = usize::try_from(index).map_err(|_| FeatureError::BadIndex)?;
        if cur >= count {
            return Err(FeatureError::BadIndex);
        }
        let dest = usize::try_from(new_index).map_err(|_| FeatureError::BadIndex)?;
        if dest >= count {
            // U-LO6 safety rule: reject before the mutation; the oracle
            // crashed twice on out-of-range destinations.
            return Err(FeatureError::BadIndex);
        }
        let section = state.sections.remove(cur);
        state.sections.insert(dest, section);
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `setFreeEndCondition()` (§14.3) **[RB]**: the default for new sections;
    /// valid for all curve types, but only on the first or last section.
    pub fn set_free_end_condition(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
    ) -> Result<(), FeatureError> {
        set_feature_end_condition(comp, feature, index, LoftEndCondition::Free)
    }

    /// `setDirectionEndCondition(angle, weight)` (§14.3, U-LO1) **[RB]**:
    /// sections defined by sketch curves or profiles only; the angle is
    /// radians for a real or an angle expression (default 0.0), the weight is
    /// unitless (default 1.0, must be > 0 — a non-positive real fails code 3;
    /// an expression is accepted at the setter and evaluated at compute).
    pub fn set_direction_end_condition(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
        angle: Option<ValueInput>,
        weight: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let condition = LoftEndCondition::Direction {
            angle: angle.unwrap_or(ValueInput::Real(0.0)),
            weight: weight.unwrap_or(ValueInput::Real(1.0)),
        };
        set_feature_end_condition(comp, feature, index, condition)
    }

    /// `setTangentEndCondition(weight)` (§14.3, U-LO1) **[RB]**: valid only on
    /// the first or last section; the section must be a non-empty Path whose
    /// entities all resolve to BRepEdges, otherwise code 3. Weight default
    /// 1.0, must be > 0.
    pub fn set_tangent_end_condition(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
        weight: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let condition = LoftEndCondition::Tangent {
            weight: weight.unwrap_or(ValueInput::Real(1.0)),
        };
        set_feature_end_condition(comp, feature, index, condition)
    }

    /// `setSmoothEndCondition(weight)` (§14.3, U-LO1) **[RB]**: curvature-
    /// continuous (G2) to the face next to the section edges; same restrictions
    /// and failures as tangent.
    pub fn set_smooth_end_condition(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
        weight: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let condition = LoftEndCondition::Smooth {
            weight: weight.unwrap_or(ValueInput::Real(1.0)),
        };
        set_feature_end_condition(comp, feature, index, condition)
    }

    /// `setPointSharpEndCondition()` (§14.3, U-LO1) **[RB]**: only meaningful
    /// when the section is a sketch or construction point, otherwise code 3.
    pub fn set_point_sharp_end_condition(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
    ) -> Result<(), FeatureError> {
        set_feature_end_condition(comp, feature, index, LoftEndCondition::PointSharp)
    }

    /// `setPointTangentEndCondition(weight)` (§14.3, U-LO1) **[RB]**: for
    /// point sections; weight default 1.0, must be > 0.
    pub fn set_point_tangent_end_condition(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
        weight: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let condition = LoftEndCondition::PointTangent {
            weight: weight.unwrap_or(ValueInput::Real(1.0)),
        };
        set_feature_end_condition(comp, feature, index, condition)
    }
}

/// The feature-side end-condition setter: the first/last check, the section
/// kind and weight checks, then the roll-back gate.
fn set_feature_end_condition(
    comp: &mut Component,
    feature: FeatureId,
    index: i32,
    condition: LoftEndCondition,
) -> Result<(), FeatureError> {
    let state = comp.loft_state(feature).ok_or(FeatureError::RequestFailed(
        "the loft section list was not found",
    ))?;
    let idx = end_condition_index(state.sections.len(), index)?;
    check_end_condition(state.sections[idx].entity(), &condition)?;
    comp.rollback_state(feature).check()?;
    let Some(state) = comp.loft_state_mut(feature) else {
        return Err(FeatureError::RequestFailed(
            "the loft section list was not found",
        ));
    };
    state.sections[idx].set_end_condition(condition);
    mark_recompute(comp, feature);
    Ok(())
}

/// The first/last check: a section index out of range fails with code 3, and
/// so does a section that is neither first nor last (a middle section fails
/// even on a closed loft).
fn end_condition_index(count: usize, index: i32) -> Result<usize, FeatureError> {
    let idx = usize::try_from(index).map_err(|_| FeatureError::BadIndex)?;
    if idx >= count {
        return Err(FeatureError::BadIndex);
    }
    if idx != 0 && idx != count - 1 {
        return Err(FeatureError::RequestFailed(
            "an end condition is only valid on the first or last section",
        ));
    }
    Ok(idx)
}

/// The section-kind and weight checks of an end condition (U-LO1), each code
/// 3: a direction needs a sketch curve or profile section, tangent and smooth
/// a non-empty path of BRep edges, the point conditions a point section; a
/// weight that is a real must be positive (an expression is evaluated at
/// compute).
fn check_end_condition(
    entity: &LoftSectionEntity,
    condition: &LoftEndCondition,
) -> Result<(), FeatureError> {
    match condition {
        LoftEndCondition::Free => {}
        LoftEndCondition::Direction { .. } => {
            if !matches!(
                entity,
                LoftSectionEntity::SketchCurve(_) | LoftSectionEntity::Profile(_)
            ) {
                return Err(FeatureError::InvalidArgument(
                    "a direction end condition needs a sketch curve or a profile section",
                ));
            }
        }
        LoftEndCondition::Tangent { .. } | LoftEndCondition::Smooth { .. } => {
            let is_path = match entity {
                LoftSectionEntity::Path(path) => !path.is_empty() && path.all_brep_edges(),
                _ => false,
            };
            if !is_path {
                return Err(FeatureError::InvalidArgument(
                    "a tangent or smooth end condition needs a non-empty path of BRep edges",
                ));
            }
        }
        LoftEndCondition::PointSharp => {
            if !entity.is_point() {
                return Err(FeatureError::InvalidArgument(
                    "a point-sharp end condition needs a point section",
                ));
            }
        }
        LoftEndCondition::PointTangent { .. } => {
            if !entity.is_point() {
                return Err(FeatureError::InvalidArgument(
                    "a point-tangent end condition needs a point section",
                ));
            }
        }
    }
    match condition.weight() {
        Some(ValueInput::Real(value)) if *value <= 0.0 => {
            Err(FeatureError::InvalidArgument("weight"))
        }
        _ => Ok(()),
    }
}

/// One feature-side rail/centerline handle (§14.5).
#[derive(Clone, Copy, Debug)]
pub struct LoftCenterLineOrRail<'a> {
    comp: &'a Component,
    feature: FeatureId,
    index: usize,
}

impl<'a> LoftCenterLineOrRail<'a> {
    fn new(comp: &'a Component, feature: FeatureId, index: usize) -> Self {
        Self {
            comp,
            feature,
            index,
        }
    }

    /// `isCenterLine` (§14.5).
    #[must_use]
    pub fn is_center_line(&self) -> Option<bool> {
        self.comp
            .loft_state(self.feature)?
            .rails()
            .get(self.index)
            .map(LoftRailState::is_center_line)
    }

    /// `entity` (§14.5).
    #[must_use]
    pub fn entity(&self) -> Option<&'a LoftRailEntity> {
        self.comp
            .loft_state(self.feature)?
            .rails()
            .get(self.index)
            .map(LoftRailState::entity)
    }

    /// `edgeCondition` (§14.5), default G0.
    #[must_use]
    pub fn edge_condition(&self) -> Option<LoftRailEdgeConditions> {
        self.comp
            .loft_state(self.feature)?
            .rails()
            .get(self.index)
            .map(LoftRailState::edge_condition)
    }
}

/// `LoftCenterLineOrRails` on a created feature (§14.5). `addCenterLine`
/// clears any existing centerline or rails and appends one centerline;
/// `addRail` releases a centerline before appending (U-LO2). The setters run
/// the roll-back gate first (**[RB]**).
#[derive(Clone, Copy, Debug)]
pub struct LoftCenterLineOrRails<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> LoftCenterLineOrRails<'a> {
    fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// `count` (§14.5).
    #[must_use]
    pub fn count(&self) -> usize {
        self.comp
            .loft_state(self.feature)
            .map_or(0, |state| state.rails().len())
    }

    /// `item(index)` (§14.5): the signed index is out of range or negative →
    /// code 3 (the rails checks at two sites, §24.7); a dead slot → code 2.
    pub fn item(&self, index: i32) -> Result<LoftCenterLineOrRail<'a>, FeatureError> {
        let state = self
            .comp
            .loft_state(self.feature)
            .ok_or(FeatureError::EmptySlot)?;
        let idx = usize::try_from(index).map_err(|_| FeatureError::BadIndex)?;
        if state.rails().get(idx).is_none() {
            return Err(FeatureError::BadIndex);
        }
        Ok(LoftCenterLineOrRail::new(self.comp, self.feature, idx))
    }

    /// `isCenterLine` (§14.5): whether the current definition is a centerline
    /// (as opposed to rails).
    #[must_use]
    pub fn is_center_line(&self) -> bool {
        self.comp
            .loft_state(self.feature)
            .is_some_and(|state| state.rails().len() == 1 && state.rails()[0].is_center_line())
    }

    /// `addCenterLine(entity)` (§14.5) **[RB]**: only one centerline is allowed;
    /// adding one removes any existing centerline or rails. Accepted kinds: one
    /// sketch curve, one BRepEdge, or a Path; a Profile fails with code 3
    /// (§14.5's entity list; documented). Returns the new rail's index.
    pub fn add_center_line(
        comp: &mut Component,
        feature: FeatureId,
        entity: LoftRailEntity,
    ) -> Result<usize, FeatureError> {
        comp.rollback_state(feature).check()?;
        match &entity {
            LoftRailEntity::SketchCurve(_)
            | LoftRailEntity::BRepEdge(_)
            | LoftRailEntity::Path(_) => {}
            LoftRailEntity::Profile(_) => {
                return Err(FeatureError::RequestFailed(
                    "a centerline must be a sketch curve, a BRepEdge or a Path",
                ));
            }
        }
        let Some(state) = comp.loft_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        state.rails.clear();
        state.rails.push(LoftRailState::new(entity, true));
        mark_recompute(comp, feature);
        Ok(0)
    }

    /// `addRail(entity)` (§14.5) **[RB]**: adds a rail; on the input adding a
    /// rail releases any centerline before appending (U-LO2). Accepted kinds:
    /// one sketch entity, one BRepEdge, a Path, or a Profile.
    pub fn add_rail(
        comp: &mut Component,
        feature: FeatureId,
        entity: LoftRailEntity,
    ) -> Result<usize, FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.loft_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        if state
            .rails
            .first()
            .is_some_and(LoftRailState::is_center_line)
        {
            state.rails.clear();
        }
        state.rails.push(LoftRailState::new(entity, false));
        let index = state.rails.len() - 1;
        mark_recompute(comp, feature);
        Ok(index)
    }

    /// `deleteMe()` (§14.5) **[RB]**: removes the rail.
    pub fn delete_me(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.loft_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let idx = usize::try_from(index).map_err(|_| FeatureError::BadIndex)?;
        if idx >= state.rails.len() {
            return Err(FeatureError::BadIndex);
        }
        state.rails.remove(idx);
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `entity(value)` (§14.5) **[RB]**: accepted kinds are one sketch entity,
    /// one BRepEdge, a Path, or a Profile.
    pub fn set_entity(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
        entity: LoftRailEntity,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.loft_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let idx = usize::try_from(index).map_err(|_| FeatureError::BadIndex)?;
        let rail = state.rails.get_mut(idx).ok_or(FeatureError::BadIndex)?;
        rail.set_entity(entity)?;
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `edgeCondition(value)` (§14.5) **[RB]**: default G0; used only when the
    /// rail is a BRepEdge (ignored for sketch geometry — no setter rejection).
    pub fn set_edge_condition(
        comp: &mut Component,
        feature: FeatureId,
        index: i32,
        condition: LoftRailEdgeConditions,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.loft_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let idx = usize::try_from(index).map_err(|_| FeatureError::BadIndex)?;
        let rail = state.rails.get_mut(idx).ok_or(FeatureError::BadIndex)?;
        rail.set_edge_condition(condition);
        mark_recompute(comp, feature);
        Ok(())
    }
}

/// `LoftFeature` (§14.6): the feature-side handle. The scalar setters run the
/// roll-back gate first (**[RB]**).
#[derive(Clone, Copy, Debug)]
pub struct LoftFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> LoftFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    /// The base [`Feature`] record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.feature)
    }

    /// The stored loft state, when the feature is a live loft.
    #[must_use]
    pub fn state(&self) -> Option<&'a LoftState> {
        self.comp.loft_state(self.feature)
    }

    /// `loftSections` (§14.6): null for non-parametric (no stored state).
    #[must_use]
    pub fn loft_sections(&self) -> Option<LoftSections<'a>> {
        self.state()?;
        Some(LoftSections::new(self.comp, self.feature))
    }

    /// `centerLineOrRails` (§14.6): null for non-parametric.
    #[must_use]
    pub fn center_line_or_rails(&self) -> Option<LoftCenterLineOrRails<'a>> {
        self.state()?;
        Some(LoftCenterLineOrRails::new(self.comp, self.feature))
    }

    /// The first cap, absent on sheets and pointed starts.
    #[must_use]
    pub fn start_face(&self) -> Option<FaceId> {
        self.comp
            .computed(self.feature)?
            .start_faces
            .first()
            .copied()
    }

    /// The last cap, absent on sheets and pointed ends.
    #[must_use]
    pub fn end_face(&self) -> Option<FaceId> {
        self.comp.computed(self.feature)?.end_faces.first().copied()
    }

    /// Faces connecting the sections.
    #[must_use]
    pub fn side_faces(&self) -> Vec<FaceId> {
        self.comp
            .computed(self.feature)
            .map(|c| c.side_faces.clone())
            .unwrap_or_default()
    }

    /// `operation` (§14.6).
    #[must_use]
    pub fn operation(&self) -> Option<FeatureOperations> {
        self.state().map(LoftState::operation)
    }

    /// `operation(value)` (§14.6) **[RB on set]**.
    pub fn set_operation(
        comp: &mut Component,
        feature: FeatureId,
        operation: FeatureOperations,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.loft_state_mut(feature) {
            state.set_operation(operation);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `isSolid` (§14.6): get-only; default true (U-LO3).
    #[must_use]
    pub fn is_solid(&self) -> Option<bool> {
        self.state().map(LoftState::is_solid)
    }

    /// `participantBodies` (§14.6).
    #[must_use]
    pub fn participant_bodies(&self) -> Option<&'a [BodyId]> {
        self.state().map(LoftState::participant_bodies)
    }

    /// `participantBodies(value)` (§14.6) **[RB]**.
    pub fn set_participant_bodies(
        comp: &mut Component,
        feature: FeatureId,
        bodies: Vec<BodyId>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        comp.check_body_inputs(&bodies)?;
        if let Some(state) = comp.loft_state_mut(feature) {
            state.set_participant_bodies(bodies);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `isClosed` (§14.6): default false.
    #[must_use]
    pub fn is_closed(&self) -> Option<bool> {
        self.state().map(LoftState::is_closed)
    }

    /// `isClosed(value)` (§14.6) **[RB]**.
    pub fn set_is_closed(
        comp: &mut Component,
        feature: FeatureId,
        is_closed: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.loft_state_mut(feature) {
            state.set_is_closed(is_closed);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `isTangentEdgesMerged` (§14.6): default true (U-LO3).
    #[must_use]
    pub fn is_tangent_edges_merged(&self) -> Option<bool> {
        self.state().map(LoftState::is_tangent_edges_merged)
    }

    /// `isTangentEdgesMerged(value)` (§14.6) **[RB]**.
    pub fn set_is_tangent_edges_merged(
        comp: &mut Component,
        feature: FeatureId,
        merged: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.loft_state_mut(feature) {
            state.set_is_tangent_edges_merged(merged);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `startLoftEdgeAlignment` (§14.6): default FreeEdges (U-LO5).
    #[must_use]
    pub fn start_alignment(&self) -> Option<LoftEdgeAlignments> {
        self.state().map(LoftState::start_alignment)
    }

    /// `startLoftEdgeAlignment(value)` (§14.6) **[RB]**.
    pub fn set_start_alignment(
        comp: &mut Component,
        feature: FeatureId,
        alignment: LoftEdgeAlignments,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.loft_state_mut(feature) {
            state.set_start_alignment(alignment);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `endLoftEdgeAlignment` (§14.6): default FreeEdges (U-LO5).
    #[must_use]
    pub fn end_alignment(&self) -> Option<LoftEdgeAlignments> {
        self.state().map(LoftState::end_alignment)
    }

    /// `endLoftEdgeAlignment(value)` (§14.6) **[RB]**.
    pub fn set_end_alignment(
        comp: &mut Component,
        feature: FeatureId,
        alignment: LoftEdgeAlignments,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.loft_state_mut(feature) {
            state.set_end_alignment(alignment);
        }
        mark_recompute(comp, feature);
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// LoftFeatures (§14.1): the typed collection
// ---------------------------------------------------------------------------

/// `LoftFeatures` (§14.1): the typed collection of loft features. Creation is
/// through the [`add_loft`] associated function taking `&mut Component` (the
/// fillet/hole pattern); failed calls are recorded into the last-error sink
/// (§24).
#[derive(Clone, Copy, Debug)]
pub struct LoftFeatures<'a> {
    comp: &'a Component,
}

impl<'a> LoftFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The loft features in creation order (§14.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Loft)
            .map(Feature::id)
            .collect()
    }

    /// `item(i)`: index out of range → code 3, a dead slot → code 2 (§1.2).
    pub fn item(&self, index: usize) -> Result<LoftFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(LoftFeature::new(self.comp, id))
    }

    /// `count`: the live loft features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: an unknown name is `None` without error (§1.2).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<LoftFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(LoftFeature::new(self.comp, id))
    }

    /// §14.1 `createInput(operation)`: the input with the settled constructor
    /// defaults (U-LO3, U-LO5); the operation is stored through the input
    /// setter.
    #[must_use]
    pub fn create_input(operation: FeatureOperations) -> LoftFeatureInput {
        let mut input = LoftFeatureInput::new();
        input.operation = operation;
        input
    }

    /// §14.1 `createInput(operation)` from the raw API integer: an operation
    /// above 4 makes the input setter fail, which `createInput` reports as
    /// code **2** (not 3), returning null (§14.1).
    pub fn create_input_raw(operation: i32) -> Result<LoftFeatureInput, FeatureError> {
        match FeatureOperations::from_api_value(operation) {
            Some(op) => Ok(LoftFeatures::create_input(op)),
            None => Err(FeatureError::InternalValidation(
                "the loft operation is out of range",
            )),
        }
    }

    /// §14.1 `add(input)`: creates the loft feature. Fewer than two sections
    /// fails with code 3 before any request runs (§14.2).
    pub fn add(comp: &mut Component, input: &LoftFeatureInput) -> Result<FeatureId, FeatureError> {
        add_loft(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§14.1, §14.2, §24.6)
// ---------------------------------------------------------------------------

/// `LoftFeatures::add(input)` (§14.1): creates the loft feature. The failed
/// calls are recorded into the last-error sink (§24) before they are returned.
pub fn add_loft(comp: &mut Component, input: &LoftFeatureInput) -> Result<FeatureId, FeatureError> {
    match create_loft(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The role parameters an end condition needs: a weight for the conditions
/// that carry one, and a take-off angle for a direction condition. Free and
/// point-sharp conditions need none.
fn end_condition_params<'c>(
    condition: &'c LoftEndCondition,
    weight_role: &'static str,
    angle_role: &'static str,
) -> Vec<(&'static str, &'c ValueInput)> {
    let mut params = Vec::new();
    if let Some(weight) = condition.weight() {
        params.push((weight_role, weight));
    }
    if let LoftEndCondition::Direction { angle, .. } = condition {
        params.push((angle_role, angle));
    }
    params
}

/// The loft creation checks and the feature creation (§14.2): fewer than two
/// sections fails with code 3 before any request runs.
fn create_loft(comp: &mut Component, input: &LoftFeatureInput) -> Result<FeatureId, FeatureError> {
    if input.loft_sections.count() < 2 {
        return Err(FeatureError::RequestFailed(
            "a loft needs at least two sections",
        ));
    }
    // §3.5: a participant body an active Remove has removed is absent
    // (code 3).
    comp.check_body_inputs(&input.participant_bodies)?;
    // §3.5: a creation occurrence an active Remove has removed is absent
    // (code 3).
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    let sections = input.loft_sections.items();
    let (Some(first), Some(last)) = (sections.first(), sections.last()) else {
        return Err(FeatureError::RequestFailed(
            "a loft needs at least two sections",
        ));
    };
    // The parameters follow the end conditions: the start condition's weight
    // and angle, then the end condition's, each holding the input value.
    let mut wanted =
        end_condition_params(first.end_condition(), "Start Weight", "Start TakeOff Angle");
    wanted.extend(end_condition_params(
        last.end_condition(),
        "End Weight",
        "End TakeOff Angle",
    ));
    let mut state = LoftState::new(input);
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let planned = compute::plan(comp, &inputs, &state)?;
    let id = comp.add_feature_with_roles(FeatureClass::Loft, &[]);
    let mut param_ids = Vec::with_capacity(wanted.len());
    for (role, value) in wanted {
        let pid = comp.allocate_param(role, "0");
        comp.write_value(pid, value);
        param_ids.push(pid);
    }
    let Some(feature) = comp.feature_mut(id) else {
        return Err(FeatureError::InternalValidation(
            "the fresh loft feature is not live",
        ));
    };
    feature.param_ids.extend(param_ids.iter().copied());
    crate::body_ops::apply_planned(comp, id, planned)?;
    compute::faces(comp, id, &state);
    // The state is stored on parametric designs only (the §6.3 state pattern).
    if comp.is_parametric_component() {
        state.set_param_ids(param_ids);
        comp.set_loft_state(id, state);
        comp.set_feature_inputs(id, inputs);
    }
    Ok(id)
}

// ---------------------------------------------------------------------------
// Local helpers (the fillet.rs pattern)
// ---------------------------------------------------------------------------

fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
    let Some(state) = comp.loft_state(id).cloned() else {
        return;
    };
    crate::body_ops::recompute_with(comp, id, |comp, inputs| compute::plan(comp, inputs, &state));
    compute::faces(comp, id, &state);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;

    fn profile(i: u64) -> ProfileId {
        ProfileId(ComponentId::NULL, i)
    }

    fn curve(i: u64) -> SketchCurveId {
        SketchCurveId(ComponentId::NULL, i)
    }

    fn point(i: u64) -> SketchPointId {
        SketchPointId(ComponentId::NULL, i)
    }

    fn construction_point(i: u64) -> ConstructionPointId {
        ConstructionPointId(ComponentId::NULL, i)
    }

    fn brep_path(edge_count: usize) -> Path {
        Path::from_entities(
            (0..edge_count as u32)
                .map(|i| PathEntity::BRepEdge(EdgeId::new(i)))
                .collect(),
        )
    }

    /// A two-section input over two profiles: the settled minimum (§14.2).
    fn two_profile_input() -> LoftFeatureInput {
        let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Profile(profile(0)))
            .unwrap();
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Profile(profile(1)))
            .unwrap();
        input
    }

    /// §14.1: `createInput` stores the operation; an operation above 4 fails the
    /// setter and `createInput` reports code 2 (§14.1, not 3).
    #[test]
    fn create_input_stores_operation_and_rejects_out_of_range() {
        let input = LoftFeatures::create_input(FeatureOperations::CutFeatureOperation);
        assert_eq!(input.operation(), FeatureOperations::CutFeatureOperation);
        assert!(LoftFeatures::create_input_raw(4).is_ok());
        let err = LoftFeatures::create_input_raw(5).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    }

    /// §14.2/U-LO3/U-LO5: the constructor defaults are isSolid true, isClosed
    /// false, isTangentEdgesMerged true and FreeEdges alignments.
    #[test]
    fn input_defaults_are_the_constructor_settled() {
        let input = LoftFeatureInput::new();
        assert!(input.is_solid());
        assert!(!input.is_closed());
        assert!(input.is_tangent_edges_merged());
        assert_eq!(input.start_alignment(), LoftEdgeAlignments::FreeEdges);
        assert_eq!(input.end_alignment(), LoftEdgeAlignments::FreeEdges);
        assert_eq!(input.loft_sections().count(), 0);
        assert_eq!(input.center_line_or_rails().count(), 0);
    }

    /// §14.2: `add` with fewer than two sections fails with code 3 before any
    /// request runs.
    #[test]
    fn add_needs_two_sections() {
        let mut comp = Component::new();
        let mut input = LoftFeatureInput::new();
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Profile(profile(0)))
            .unwrap();
        let err = LoftFeatures::add(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(LoftFeatures::new(&comp).count(), 0);

        let id = LoftFeatures::add(&mut comp, &two_profile_input()).unwrap();
        assert_eq!(LoftFeatures::new(&comp).count(), 1);
        assert_eq!(LoftFeatures::new(&comp).item(0).unwrap().id(), id);
    }

    /// §14.3/U-LO4: after adding, the input sets the new section's default end
    /// condition: PointSharp for a point section, Free for every other kind.
    #[test]
    fn input_sections_default_end_conditions() {
        let mut input = LoftSectionsInput::new();
        input.add(LoftSectionEntity::SketchPoint(point(0))).unwrap();
        input
            .add(LoftSectionEntity::ConstructionPoint(construction_point(0)))
            .unwrap();
        input.add(LoftSectionEntity::Profile(profile(0))).unwrap();
        input.add(LoftSectionEntity::Path(brep_path(2))).unwrap();
        assert_eq!(input.sections[0].end_condition().kind(), "PointSharp");
        assert_eq!(input.sections[1].end_condition().kind(), "PointSharp");
        assert_eq!(input.sections[2].end_condition().kind(), "Free");
        assert_eq!(input.sections[3].end_condition().kind(), "Free");
        // The input type test also accepts a single BRepEdge and SketchCurve.
        input
            .add(LoftSectionEntity::BRepEdge(EdgeId::new(0)))
            .unwrap();
        input.add(LoftSectionEntity::SketchCurve(curve(0))).unwrap();
        assert_eq!(input.count(), 6);
    }

    /// The add builds the state with the sections and their end conditions,
    /// and creates only the role parameters the end conditions need.
    #[test]
    fn add_builds_state_and_roles() {
        let mut comp = Component::new();
        let mut input = two_profile_input();
        input.loft_sections_mut().sections.pop();
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::SketchPoint(point(0)))
            .unwrap();
        let id = LoftFeatures::add(&mut comp, &input).unwrap();

        let feature = LoftFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        let state = feature.state().unwrap();
        assert_eq!(state.sections().len(), 2);
        assert_eq!(state.sections()[1].end_condition().kind(), "PointSharp");
        assert_eq!(
            state.operation(),
            FeatureOperations::NewBodyFeatureOperation
        );
        assert!(state.is_solid());
        assert!(!state.is_closed());
        assert!(state.is_tangent_edges_merged());

        let roles: Vec<String> = state
            .param_ids()
            .iter()
            .map(|pid| comp.param(*pid).unwrap().role().to_owned())
            .collect();
        // A free start and a point-sharp end need no parameter.
        assert!(roles.is_empty());

        // A point-tangent end with weight 2 gives one End Weight.
        let mut input = two_profile_input();
        input.loft_sections_mut().sections.pop();
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::SketchPoint(point(0)))
            .unwrap();
        input
            .loft_sections_mut()
            .set_point_tangent_end_condition(1, Some(ValueInput::Real(2.0)))
            .unwrap();
        let id = LoftFeatures::add(&mut comp, &input).unwrap();
        let params = comp.feature(id).unwrap().parameters().to_vec();
        assert_eq!(params.len(), 1);
        assert_eq!(comp.param(params[0]).unwrap().role(), "End Weight");
        assert_eq!(comp.param(params[0]).unwrap().expression(), "2");
    }

    /// U-LO1: a direction condition runs on sketch-curve/profile sections only;
    /// the defaults are angle 0.0 and weight 1.0; a non-positive weight real
    /// fails code 3; an expression is accepted at the setter.
    #[test]
    fn direction_end_condition_checks() {
        let mut comp = Component::new();
        let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Profile(profile(0)))
            .unwrap();
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Path(brep_path(2)))
            .unwrap();
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Profile(profile(1)))
            .unwrap();
        let id = LoftFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();

        // Section 0 (profile): direction succeeds with the settled defaults.
        LoftSections::set_direction_end_condition(&mut comp, id, 0, None, None).unwrap();
        let condition = LoftSections::new(&comp, id)
            .item(0)
            .unwrap()
            .end_condition()
            .unwrap()
            .cloned()
            .unwrap();
        assert_eq!(condition.kind(), "Direction");
        assert_eq!(condition.angle(), Some(&ValueInput::Real(0.0)));
        assert_eq!(condition.weight(), Some(&ValueInput::Real(1.0)));

        // Section 1 (path): a direction condition fails code 3 (U-LO1).
        let err =
            LoftSections::set_direction_end_condition(&mut comp, id, 1, None, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // Section 2 (profile): a non-positive weight fails code 3.
        let err = LoftSections::set_direction_end_condition(
            &mut comp,
            id,
            2,
            None,
            Some(ValueInput::Real(0.0)),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // An expression weight is accepted at the setter (evaluated at compute).
        LoftSections::set_direction_end_condition(
            &mut comp,
            id,
            2,
            Some(ValueInput::Expression("d1".to_owned())),
            Some(ValueInput::Expression("d2".to_owned())),
        )
        .unwrap();
    }

    /// U-LO1: tangent/smooth conditions need a non-empty Path whose entities
    /// all resolve to BRepEdges; anything else fails code 3.
    #[test]
    fn tangent_and_smooth_end_condition_checks() {
        let mut comp = Component::new();
        let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Path(brep_path(2)))
            .unwrap();
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Path(Path::new()))
            .unwrap();
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Path(Path::from_entities(vec![
                PathEntity::BRepEdge(EdgeId::new(0)),
                PathEntity::SketchCurve(curve(0)),
            ])))
            .unwrap();
        let id = LoftFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();

        // Section 0: all-BRepEdge path — tangent and smooth succeed.
        LoftSections::set_tangent_end_condition(&mut comp, id, 0, None).unwrap();
        LoftSections::set_smooth_end_condition(&mut comp, id, 0, Some(ValueInput::Real(2.0)))
            .unwrap();
        let condition = LoftSections::new(&comp, id)
            .item(0)
            .unwrap()
            .end_condition()
            .unwrap()
            .cloned()
            .unwrap();
        assert_eq!(condition.kind(), "Smooth");
        assert_eq!(condition.weight(), Some(&ValueInput::Real(2.0)));

        // Section 1: an empty path fails code 3.
        let err = LoftSections::set_tangent_end_condition(&mut comp, id, 1, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // Section 2: a path with a sketch curve fails code 3.
        let err = LoftSections::set_smooth_end_condition(&mut comp, id, 2, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    /// U-LO1: point-sharp and point-tangent conditions run on point sections
    /// only; a non-positive weight fails code 3.
    #[test]
    fn point_end_condition_checks() {
        let mut comp = Component::new();
        let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::SketchPoint(point(0)))
            .unwrap();
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Profile(profile(0)))
            .unwrap();
        let id = LoftFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();

        LoftSections::set_point_tangent_end_condition(&mut comp, id, 0, None).unwrap();
        let err = LoftSections::set_point_sharp_end_condition(&mut comp, id, 1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = LoftSections::set_point_tangent_end_condition(
            &mut comp,
            id,
            0,
            Some(ValueInput::Real(-1.0)),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    /// §14.3/run E: the end-condition setters are first/last only — a middle
    /// section fails code 3 even on a closed loft. The `endCondition` getter
    /// reads the first and last sections on open and closed lofts and fails
    /// with code 3 on a middle section.
    #[test]
    fn end_condition_first_last_gate() {
        let mut comp = Component::new();
        let mut input = two_profile_input();
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Profile(profile(2)))
            .unwrap();
        input.is_closed = true;
        let id = LoftFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();

        // The middle section (1 of 3) fails even with isClosed true (run E).
        let err = LoftSections::set_free_end_condition(&mut comp, id, 1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The first and last succeed.
        LoftSections::set_free_end_condition(&mut comp, id, 0).unwrap();
        LoftSections::set_free_end_condition(&mut comp, id, 2).unwrap();

        for closed in [true, false] {
            LoftFeature::set_is_closed(&mut comp, id, closed).unwrap();
            let sections = LoftSections::new(&comp, id);
            assert!(sections.item(0).unwrap().end_condition().unwrap().is_some());
            assert!(sections.item(2).unwrap().end_condition().unwrap().is_some());
            assert_eq!(
                sections
                    .item(1)
                    .unwrap()
                    .end_condition()
                    .unwrap_err()
                    .code(),
                FeatureErrorCode::BadApiCallError
            );
        }
    }

    /// U-LO6: `reorder` bounds-checks the current index and rejects a
    /// destination outside `[0, count)` BEFORE any mutation — code 3, order
    /// unchanged. The destination range is `[0, count)` with count the
    /// original count.
    #[test]
    fn reorder_bounds_and_safety() {
        let mut comp = Component::new();
        let mut input = two_profile_input();
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Profile(profile(2)))
            .unwrap();
        let id = LoftFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();

        // A valid move: 0 -> 2.
        LoftSections::reorder(&mut comp, id, 0, 2).unwrap();
        let order: Vec<u64> = LoftSections::new(&comp, id)
            .items_indexed()
            .iter()
            .map(|(_, e)| match e {
                LoftSectionEntity::Profile(p) => p.index(),
                _ => u64::MAX,
            })
            .collect();
        assert_eq!(order, vec![1, 2, 0]);

        // A destination equal to count is rejected before the mutation.
        let err = LoftSections::reorder(&mut comp, id, 0, 3).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // A negative destination is rejected.
        let err = LoftSections::reorder(&mut comp, id, 0, -1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The order is unchanged after both rejections.
        let order: Vec<u64> = LoftSections::new(&comp, id)
            .items_indexed()
            .iter()
            .map(|(_, e)| match e {
                LoftSectionEntity::Profile(p) => p.index(),
                _ => u64::MAX,
            })
            .collect();
        assert_eq!(order, vec![1, 2, 0]);

        // An invalid current index fails code 3.
        let err = LoftSections::reorder(&mut comp, id, 3, 0).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = LoftSections::reorder(&mut comp, id, -1, 0).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    /// U-LO2: `addCenterLine` clears any existing centerline or rails and
    /// appends one centerline; `addRail` releases a centerline before
    /// appending; `isCenterLine` reports true -> false -> true.
    #[test]
    fn centerline_and_rails_u_lo2() {
        let mut comp = Component::new();
        let mut input = two_profile_input();
        input
            .center_line_or_rails_mut()
            .add_center_line(LoftRailEntity::SketchCurve(curve(0)))
            .unwrap();
        let id = LoftFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();

        let rails = LoftCenterLineOrRails::new(&comp, id);
        assert_eq!(rails.count(), 1);
        assert!(rails.is_center_line());

        // addRail releases the centerline.
        LoftCenterLineOrRails::add_rail(&mut comp, id, LoftRailEntity::BRepEdge(EdgeId::new(1)))
            .unwrap();
        let rails = LoftCenterLineOrRails::new(&comp, id);
        assert_eq!(rails.count(), 1);
        assert!(!rails.is_center_line());

        // Rails accumulate.
        LoftCenterLineOrRails::add_rail(&mut comp, id, LoftRailEntity::Profile(profile(3)))
            .unwrap();
        assert_eq!(LoftCenterLineOrRails::new(&comp, id).count(), 2);

        // addCenterLine clears them.
        LoftCenterLineOrRails::add_center_line(&mut comp, id, LoftRailEntity::Path(brep_path(2)))
            .unwrap();
        let rails = LoftCenterLineOrRails::new(&comp, id);
        assert_eq!(rails.count(), 1);
        assert!(rails.is_center_line());
        assert_eq!(rails.item(0).unwrap().entity().unwrap().kind(), "Path");

        // A Profile is not a centerline kind (§14.5): code 3.
        let err = LoftCenterLineOrRails::add_center_line(
            &mut comp,
            id,
            LoftRailEntity::Profile(profile(4)),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(LoftCenterLineOrRails::new(&comp, id).count(), 1);
    }

    /// §14.5: the rail `item` takes a signed int; out of range and negative
    /// fail code 3 (the rails checks at two sites). The edge condition
    /// defaults to G0.
    #[test]
    fn rail_item_signed_index_and_edge_condition() {
        let mut comp = Component::new();
        let mut input = two_profile_input();
        input
            .center_line_or_rails_mut()
            .add_rail(LoftRailEntity::BRepEdge(EdgeId::new(0)))
            .unwrap();
        let id = LoftFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();

        let rails = LoftCenterLineOrRails::new(&comp, id);
        assert_eq!(
            rails.item(0).unwrap().edge_condition(),
            Some(LoftRailEdgeConditions::G0)
        );
        assert_eq!(
            rails.item(1).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            rails.item(-1).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );

        // The edge condition setters accept G1/G2 for any rail kind.
        LoftCenterLineOrRails::set_edge_condition(&mut comp, id, 0, LoftRailEdgeConditions::G2)
            .unwrap();
        assert_eq!(
            LoftCenterLineOrRails::new(&comp, id)
                .item(0)
                .unwrap()
                .edge_condition(),
            Some(LoftRailEdgeConditions::G2)
        );
        assert_eq!(
            LoftRailEdgeConditions::from_api_value(3)
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    /// §14.3/§14.6: the feature-side section add and the scalar setters run
    /// the roll-back gate first; before the roll-back they fail code 3, after
    /// `roll_to` they succeed.
    #[test]
    fn feature_side_setters_are_gated() {
        let mut comp = Component::new();
        let id = LoftFeatures::add(&mut comp, &two_profile_input()).unwrap();

        let err = LoftFeature::set_is_closed(&mut comp, id, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err =
            LoftSections::add(&mut comp, id, LoftSectionEntity::Profile(profile(9))).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(id).unwrap();
        LoftFeature::set_is_closed(&mut comp, id, true).unwrap();
        assert!(
            LoftFeatures::new(&comp)
                .item(0)
                .unwrap()
                .is_closed()
                .unwrap()
        );
        let index =
            LoftSections::add(&mut comp, id, LoftSectionEntity::Profile(profile(9))).unwrap();
        assert_eq!(index, 2);
        assert_eq!(LoftSections::new(&comp, id).count(), 3);

        // The remaining scalar setters and the alignment enums.
        LoftFeature::set_operation(&mut comp, id, FeatureOperations::JoinFeatureOperation).unwrap();
        assert_eq!(
            LoftFeatures::new(&comp).item(0).unwrap().operation(),
            Some(FeatureOperations::JoinFeatureOperation)
        );
        LoftFeature::set_is_tangent_edges_merged(&mut comp, id, false).unwrap();
        assert!(
            !LoftFeatures::new(&comp)
                .item(0)
                .unwrap()
                .is_tangent_edges_merged()
                .unwrap()
        );
        LoftFeature::set_participant_bodies(&mut comp, id, vec![BodyId::new(0)]).unwrap();
        assert_eq!(
            LoftFeatures::new(&comp)
                .item(0)
                .unwrap()
                .participant_bodies(),
            Some(&[BodyId::new(0)][..])
        );
        LoftFeature::set_start_alignment(&mut comp, id, LoftEdgeAlignments::AlignEdges).unwrap();
        LoftFeature::set_end_alignment(&mut comp, id, LoftEdgeAlignments::AlignToSurface).unwrap();
        let feature = LoftFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.start_alignment(),
            Some(LoftEdgeAlignments::AlignEdges)
        );
        assert_eq!(
            feature.end_alignment(),
            Some(LoftEdgeAlignments::AlignToSurface)
        );
        assert_eq!(
            LoftEdgeAlignments::from_api_value(3).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        // The cap faces and side faces are pending the compute layer.
        assert!(feature.start_face().is_none());
        assert!(feature.end_face().is_none());
        assert!(feature.side_faces().is_empty());
    }

    /// §14.3: the section entity setter re-defaults the end condition to the
    /// U-LO4 value for the new kind; `deleteMe` removes the section.
    #[test]
    fn section_entity_setter_and_delete() {
        let mut comp = Component::new();
        let mut input = two_profile_input();
        input.is_closed = false;
        let id = LoftFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();

        // Changing the first section to a point re-defaults it to PointSharp.
        LoftSections::set_entity(&mut comp, id, 0, LoftSectionEntity::SketchPoint(point(0)))
            .unwrap();
        assert_eq!(
            LoftSections::new(&comp, id)
                .item(0)
                .unwrap()
                .end_condition()
                .unwrap()
                .map(|c| c.kind()),
            Some("PointSharp")
        );
        // An out-of-range index fails code 3.
        let err =
            LoftSections::set_entity(&mut comp, id, 2, LoftSectionEntity::Profile(profile(1)))
                .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        LoftSections::delete_me(&mut comp, id, 0).unwrap();
        assert_eq!(LoftSections::new(&comp, id).count(), 1);
        let err = LoftSections::delete_me(&mut comp, id, 1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    /// §14.1: `LoftFeatures` enumeration is in creation order; `itemByName`
    /// finds the default name; `item` out of range fails code 3.
    #[test]
    fn collection_enumeration_and_item_by_name() {
        let mut comp = Component::new();
        let first = LoftFeatures::add(&mut comp, &two_profile_input()).unwrap();
        let second = LoftFeatures::add(&mut comp, &two_profile_input()).unwrap();
        let features = LoftFeatures::new(&comp);
        assert_eq!(features.count(), 2);
        assert_eq!(features.item(0).unwrap().id(), first);
        assert_eq!(features.item(1).unwrap().id(), second);
        assert_eq!(
            features.item(2).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        // The per-class running number gives the first loft "Loft1" (finding 14).
        assert!(features.item_by_name("Loft1").is_some());
        assert!(features.item_by_name("Nope").is_none());

        // Deleting the feature clears its stored state (the delete cleanup).
        comp.delete_me(first).unwrap();
        let features = LoftFeatures::new(&comp);
        assert_eq!(features.count(), 1);
        assert_eq!(features.item(0).unwrap().id(), second);
        assert!(features.item(0).unwrap().state().is_some());
        assert!(comp.loft_state(first).is_none());
    }

    /// §3.5: a participant body an active Remove has removed is absent from
    /// the end of the Remove onward: add and the gated setter refuse it
    /// (code 3); rolled back before the Remove it participates again.
    #[test]
    fn a_participant_body_a_remove_has_removed_is_refused() {
        let mut comp = Component::new();
        let gone = BodyId::new(9);
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        let mut input = two_profile_input();
        input.set_participant_bodies(vec![gone]).unwrap();
        let err = LoftFeatures::add(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        let id = LoftFeatures::add(&mut comp, &two_profile_input()).unwrap();
        comp.roll_to(id).unwrap();
        let err = LoftFeature::set_participant_bodies(&mut comp, id, vec![gone]).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        assert!(LoftFeatures::add(&mut comp, &input).is_ok());
    }

    /// §3.5: a creation occurrence an active Remove has removed is absent
    /// from the end of the Remove onward, so add refuses it (code 3); rolled
    /// back before the Remove it is a context again.
    #[test]
    fn a_creation_occurrence_a_remove_has_removed_is_refused() {
        let mut comp = Component::new();
        let occurrence = comp.allocate_occurrence();
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Occurrence(occurrence)),
        )
        .unwrap();
        let mut input = two_profile_input();
        input.creation_occurrence = Some(occurrence);
        let err = LoftFeatures::add(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        assert!(LoftFeatures::add(&mut comp, &input).is_ok());
    }
}
