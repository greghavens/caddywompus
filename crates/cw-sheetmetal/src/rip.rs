//! §9 Rip: the [`RipFeatures`] collection, the [`RipFeatureInput`] the factory
//! produces, the created [`RipFeature`] and its [`RipDefinition`].
//!
//! A rip removes a slit from the sheet-metal body: a whole face (`setByFace`), a
//! path along one edge with a gap width (`setAlongEdge`), or a cut between two
//! points, each point a vertex or an edge with an optional offset from the edge's
//! topological start (`setBetweenPoints`). The input has no getters (§9.2); the
//! type is Undefined until one of the `set*` methods is called (§9.1).
//!
//! Set-time checks (§9.2): the three setters refuse null arguments first, then check
//! their entities against the design the input was made for: a face rip needs a face of
//! the sheet's top or bottom; an along-edge rip an edge between exactly two such faces;
//! a between-points rip two endpoints that lie where a top or bottom face meets a side,
//! on one body, not on one edge, sharing a top or bottom face.
//!
//! Storage residue (§9.2, stored-slot semantics): each `setBetweenPoints` call
//! writes only the slots of the entity kinds it was given — the vertex branch
//! stores the vertex slot only, the edge branch stores the edge slot and the
//! matching offset **only when the offset is non-null** — and no slot is ever
//! cleared across calls; the geometric checks run after the slots are written.
//! Calling the setter twice with different kinds for one point therefore leaves both
//! slots set, and `add` then refuses the input as ambiguous. An edge endpoint without
//! an offset sits at the edge's start.
//!
//! The `add` path dispatches on the stored type and re-checks the stored entities in
//! this order: type unset; face missing; edge missing; gap missing; for a
//! between-points rip the shared face found at set time, then per point both slots
//! empty or both set, then the points' bodies. A failing compute fails `add` with
//! code 3.
//!
//! The feature-side redefine methods (§9.3) run this gate order: the
//! history-based gate (code 3), the edit gate (`CANNOT_BE_EDITED_MSG`, code 3), then
//! the setter's checks on the rebuilt definition, against the bodies before the
//! feature; a successful apply re-executes the feature. A redefinition rebuilds each
//! endpoint: a vertex endpoint has no offset, an edge endpoint takes the given offset,
//! else the one it had as an edge, else 0.
//!
//! The definitions (§9.4) are modeled as one struct with typed getters that fail with
//! a type guard on another type (as the hem definitions do). The offset getters read
//! null for a vertex endpoint (§22.1) and for an edge endpoint added without an
//! offset; an offset outside the edge resolves to the nearer end at compute.
//!
//! Units: lengths (the gap, the offsets) in cm (§1.5).

use std::cell::{OnceCell, RefCell};
use std::rc::{Rc, Weak};

use crate::body::{BodyKey, EdgeRef, FaceKind, FaceRef, SheetBody, VertexRef};
use cw_features::ValueInput;
use cw_math::Point3;

use crate::enums::RipFeatureDefinitionTypes;
use crate::error::{SheetMetalError, failure};
use crate::geometry;
use crate::parameters::{
    Display, Numbers, ParameterStore, Quantity, Scope, SheetMetalParameter, Slot, normalize,
};
use crate::timeline::{BodySet, ComputeStep, NameClass, Timeline, TimelineObject};
use crate::value::{self, api};

/// §9.2: the null-face message of `setByFace`.
const INVALID_FACE_ARG_MSG: &str = "a face rip needs a face";
/// §9.2: the null-edge message of `setAlongEdge`.
const INVALID_EDGE_ARG_MSG: &str = "an along-edge rip needs an edge";
/// §9.2: the null-gap message of `setAlongEdge` and `setBetweenPoints`.
const INVALID_GAP_ARG_MSG: &str = "a rip needs a gap";
/// §9.2: the null-first-point message of `setBetweenPoints`.
const INVALID_POINT_ONE_ARG_MSG: &str = "a between-points rip needs its first point";
/// §9.2: `setBetweenPoints` refuses a missing second point with the second point's
/// type message (the typed model cannot hold an entity of another type).
const INVALID_POINT_TWO_TYPE_MSG: &str =
    "a between-points rip needs its second point, a vertex or an edge";
/// §9 add path: the unset-type message.
const RIP_TYPE_NOT_SET_MSG: &str = "no rip type has been chosen";
/// §9 add path null-entity messages (face, edge, gap).
const INVALID_FACE_MSG: &str = "the face rip has no face";
const INVALID_EDGE_MSG: &str = "the along-edge rip has no edge";
const INVALID_GAP_DISTANCE_MSG: &str = "the rip has no gap";
/// §9 add path per-point messages: both slots null, both slots set.
const INVALID_FIRST_POINT_MSG: &str = "the first point is neither a vertex nor an edge";
const AMBIGUOUS_FIRST_POINT_MSG: &str = "the first point was given both as a vertex and as an edge";
const INVALID_SECOND_POINT_MSG: &str = "the second point is neither a vertex nor an edge";
const AMBIGUOUS_SECOND_POINT_MSG: &str =
    "the second point was given both as a vertex and as an edge";
/// §9.2: the set-time geometric refusals (code 3).
const FACE_NOT_TOP_MSG: &str = "a face rip needs a face of the sheet's top or bottom, not a side";
const EDGE_NOT_TWO_FACES_MSG: &str = "an along-edge rip needs an edge between exactly two faces";
const EDGE_NOT_BETWEEN_TOP_FACES_MSG: &str =
    "an along-edge rip needs an edge between two faces of the sheet's top or bottom";
const POINT_ONE_NOT_ON_OUTLINE_MSG: &str =
    "the first point must lie where a face of the sheet's top or bottom meets a side";
const POINT_TWO_NOT_ON_OUTLINE_MSG: &str =
    "the second point must lie where a face of the sheet's top or bottom meets a side";
const POINTS_ON_TWO_BODIES_MSG: &str = "the two points must lie on one body";
const POINTS_SHARE_EDGE_MSG: &str = "the two points must not lie on one edge";
const POINTS_NO_SHARED_FACE_MSG: &str =
    "the two points must lie on one face of the sheet's top or bottom";
/// §9.2: a face or edge that is not on a body of the design (an internal check, code 2).
const ENTITY_NOT_IN_DESIGN: &str = "the rip entity is not on a body of the design";
/// §9.3: the redefine gate messages (shared by all three methods: history, edit).
const HISTORY_BASED_MSG: &str = "this member needs a design that keeps its history";
const CANNOT_BE_EDITED_MSG: &str = "roll the timeline back to just before this rip to edit it";
/// §9.4: the per-type definition member guards.
const NOT_A_FACE_RIP_MSG: &str = "only a face rip has this member";
const NOT_AN_ALONG_EDGE_RIP_MSG: &str = "only an along-edge rip has this member";
const NOT_A_BETWEEN_POINTS_RIP_MSG: &str = "only a between-points rip has this member";
/// §9.2 resolver: the both-slots-empty internal failure (code 2).
const RESOLVER_FALSE_COND: &str = "an endpoint is neither a vertex nor an edge";
/// §9.1: the collection add's null-input message. The typed API passes the input
/// by value, so the null path is unrepresentable.
#[allow(dead_code)]
const INVALID_ARGUMENT_INPUT_MSG: &str = "a rip needs an input";

/// [`RipId`]: the feature identity of a created rip.
///
/// The crate models sheet-metal features standalone, so it uses its own id type:
/// `cw_features::FeatureId` is not constructible outside its own crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct RipId(u32);

impl RipId {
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

/// §9.2: a between-points endpoint — a BRepVertex or a BRepEdge. The typed model
/// cannot hold any other entity type.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RipPointEntity {
    /// A BRepVertex endpoint.
    Vertex(VertexRef),
    /// A BRepEdge endpoint; the matching offset is the physical distance from
    /// the edge's topological start (§9.2).
    Edge(EdgeRef),
}

/// Whether `face` is a face of the sheet's top or bottom (flat or bent), not a side face.
fn is_top_face(body: &SheetBody, face: FaceRef) -> bool {
    matches!(
        body.face_kind(face),
        Some(FaceKind::Reference | FaceKind::Opposite | FaceKind::BendInner | FaceKind::BendOuter)
    )
}

/// The body an endpoint lies on.
const fn point_body(point: RipPointEntity) -> BodyKey {
    match point {
        RipPointEntity::Edge(edge) => edge.body(),
        RipPointEntity::Vertex(vertex) => vertex.body(),
    }
}

/// The edges at an endpoint: its edge, or every edge of its vertex.
fn point_edges(body: &SheetBody, point: RipPointEntity) -> Vec<EdgeRef> {
    match point {
        RipPointEntity::Edge(edge) => vec![edge],
        RipPointEntity::Vertex(vertex) => body
            .edges()
            .into_iter()
            .filter(|&e| {
                body.edge_vertices(e)
                    .is_some_and(|(a, b)| a == vertex || b == vertex)
            })
            .collect(),
    }
}

/// `setByFace`'s geometric check: the face is on a body of the design (code 2 otherwise)
/// and is a face of the sheet's top or bottom.
fn check_rip_face(bodies: &BodySet, face: FaceRef) -> Result<(), SheetMetalError> {
    let body = bodies
        .body_of_face(face)
        .ok_or(SheetMetalError::InternalValidation(ENTITY_NOT_IN_DESIGN))?;
    if !is_top_face(body, face) {
        return Err(SheetMetalError::BadApi(FACE_NOT_TOP_MSG));
    }
    Ok(())
}

/// `setAlongEdge`'s geometric check: the edge is on a body of the design (code 2
/// otherwise), has exactly two faces, and both are faces of the sheet's top or bottom.
fn check_rip_edge(bodies: &BodySet, edge: EdgeRef) -> Result<(), SheetMetalError> {
    let body = bodies
        .body_of_edge(edge)
        .ok_or(SheetMetalError::InternalValidation(ENTITY_NOT_IN_DESIGN))?;
    let faces = body.edge_faces(edge);
    if faces.len() != 2 {
        return Err(SheetMetalError::BadApi(EDGE_NOT_TWO_FACES_MSG));
    }
    if !faces.iter().all(|&face| is_top_face(body, face)) {
        return Err(SheetMetalError::BadApi(EDGE_NOT_BETWEEN_TOP_FACES_MSG));
    }
    Ok(())
}

/// `setBetweenPoints`'s geometric checks, in order: point one lies where a top or bottom
/// face meets a side face (the faces of its edge, or of every edge at its vertex); both
/// points are on one body; point two lies where a top or bottom face meets a side; the
/// points do not share an edge; and they share a top or bottom face, which is returned.
fn check_rip_points(
    bodies: &BodySet,
    one: RipPointEntity,
    two: RipPointEntity,
) -> Result<FaceRef, SheetMetalError> {
    let at_outline = |point: RipPointEntity, message: &'static str| {
        let body = bodies
            .get(point_body(point))
            .ok_or(SheetMetalError::BadApi(message))?;
        let edges = point_edges(body, point);
        let faces: Vec<FaceRef> = edges.iter().flat_map(|&e| body.edge_faces(e)).collect();
        let mut top: Vec<FaceRef> = Vec::new();
        for &face in &faces {
            if is_top_face(body, face) && !top.contains(&face) {
                top.push(face);
            }
        }
        let side = faces
            .iter()
            .any(|&face| body.face_kind(face) == Some(FaceKind::Side));
        if top.is_empty() || !side {
            return Err(SheetMetalError::BadApi(message));
        }
        Ok((edges, top))
    };
    let (edges_one, top_one) = at_outline(one, POINT_ONE_NOT_ON_OUTLINE_MSG)?;
    if point_body(one) != point_body(two) {
        return Err(SheetMetalError::BadApi(POINTS_ON_TWO_BODIES_MSG));
    }
    let (edges_two, top_two) = at_outline(two, POINT_TWO_NOT_ON_OUTLINE_MSG)?;
    if edges_one.iter().any(|edge| edges_two.contains(edge)) {
        return Err(SheetMetalError::BadApi(POINTS_SHARE_EDGE_MSG));
    }
    top_one
        .into_iter()
        .find(|face| top_two.contains(face))
        .ok_or(SheetMetalError::BadApi(POINTS_NO_SHARED_FACE_MSG))
}

// ---------------------------------------------------------------------------
// §9.2 RipFeatureInput
// ---------------------------------------------------------------------------

/// [`RipFeatureInput`]: the input the factory `createRipFeatureInput()` produces
/// (§9.1/§9.2).
///
/// The input has no getters. The stored fields are per-kind slots: they are
/// written per setter call and **never cleared** across calls, which is what
/// makes the add path's ambiguous-point checks reachable.
#[derive(Clone, Debug)]
pub struct RipFeatureInput {
    rip_type: RipFeatureDefinitionTypes,
    face: Option<FaceRef>,
    edge: Option<EdgeRef>,
    gap: Option<ValueInput>,
    point_one_edge: Option<EdgeRef>,
    point_one_vertex: Option<VertexRef>,
    point_two_edge: Option<EdgeRef>,
    point_two_vertex: Option<VertexRef>,
    offset_one: Option<ValueInput>,
    offset_two: Option<ValueInput>,
    /// The design the input was made for; its entities are checked against it.
    timeline: Option<Timeline>,
    /// The top or bottom face both between-points endpoints share, found at set time.
    shared_face: Option<FaceRef>,
}

impl Default for RipFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl RipFeatureInput {
    /// An input whose type is Undefined until one of the `set*` methods is
    /// called (§9.1).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            rip_type: RipFeatureDefinitionTypes::Undefined,
            face: None,
            edge: None,
            gap: None,
            point_one_edge: None,
            point_one_vertex: None,
            point_two_edge: None,
            point_two_vertex: None,
            offset_one: None,
            offset_two: None,
            timeline: None,
            shared_face: None,
        }
    }

    /// The stored type (no API getter exists; used by `add` and the tests).
    #[must_use]
    pub const fn rip_type(&self) -> RipFeatureDefinitionTypes {
        self.rip_type
    }

    /// `setByFace(face)` (§9.2): the face rip removes the whole sheet-metal
    /// face.
    ///
    /// Order: a null face is refused (code 3); a face on no body of the design is an
    /// internal failure (code 2); a side face is refused (code 3). On success the face
    /// is stored and the type becomes Face. An input made outside a design skips the
    /// geometric checks.
    pub fn set_by_face(&mut self, face: Option<FaceRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            let face = face.ok_or(SheetMetalError::BadApi(INVALID_FACE_ARG_MSG))?;
            if let Some(timeline) = &self.timeline {
                timeline.with_bodies(|bodies| check_rip_face(bodies, face))?;
            }
            self.face = Some(face);
            self.rip_type = RipFeatureDefinitionTypes::Face;
            Ok(true)
        })
    }

    /// `setAlongEdge(edge, gapDistance)` (§9.2): rips along the edge with the
    /// given gap width (a length).
    ///
    /// Order: a null edge, then a null gap are refused (code 3); an edge on no body of
    /// the design is an internal failure (code 2); the edge must have exactly two faces,
    /// both of the sheet's top or bottom (code 3). On success the edge and gap are stored
    /// and the type becomes AlongEdge.
    pub fn set_along_edge(
        &mut self,
        edge: Option<EdgeRef>,
        gap: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
            let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
            if let Some(timeline) = &self.timeline {
                timeline.with_bodies(|bodies| check_rip_edge(bodies, edge))?;
            }
            self.edge = Some(edge);
            self.gap = Some(gap);
            self.rip_type = RipFeatureDefinitionTypes::AlongEdge;
            Ok(true)
        })
    }

    /// `setBetweenPoints(pointOneEntity, pointTwoEntity, gapDistance,
    /// pointOneOffset, pointTwoOffset)` (§9.2). Each point is a BRepVertex or a
    /// BRepEdge; for an edge the offset is the distance from the edge's start, and may
    /// be left out (the point is then the edge's start). An offset outside the edge
    /// resolves to the nearer end at compute; the stored value is not clamped.
    ///
    /// Order: a null point one, then a null gap, then a null point two are refused
    /// (code 3). Then the slots are written (the vertex branch stores the vertex slot
    /// only; the edge branch the edge slot and the offset when one is given; slots are
    /// never cleared, so two calls with different kinds for one point leave both set
    /// and add refuses the input as ambiguous). Then, against the input's design, the
    /// geometric checks of `check_rip_points` (code 3); the shared face they find is
    /// kept for add.
    pub fn set_between_points(
        &mut self,
        point_one: Option<RipPointEntity>,
        point_two: Option<RipPointEntity>,
        gap: Option<ValueInput>,
        point_one_offset: Option<ValueInput>,
        point_two_offset: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let point_one = point_one.ok_or(SheetMetalError::BadApi(INVALID_POINT_ONE_ARG_MSG))?;
            let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
            let point_two = point_two.ok_or(SheetMetalError::BadApi(INVALID_POINT_TWO_TYPE_MSG))?;

            match point_one {
                RipPointEntity::Vertex(vertex) => {
                    // Vertex branch: the vertex slot only — the edge slot and the
                    // offset are untouched (residue).
                    self.point_one_vertex = Some(vertex);
                }
                RipPointEntity::Edge(edge) => {
                    self.point_one_edge = Some(edge);
                    // The offset is stored only when non-null.
                    if let Some(offset) = point_one_offset {
                        self.offset_one = Some(offset);
                    }
                }
            }
            match point_two {
                RipPointEntity::Vertex(vertex) => {
                    self.point_two_vertex = Some(vertex);
                }
                RipPointEntity::Edge(edge) => {
                    self.point_two_edge = Some(edge);
                    if let Some(offset) = point_two_offset {
                        self.offset_two = Some(offset);
                    }
                }
            }
            self.gap = Some(gap);
            self.rip_type = RipFeatureDefinitionTypes::BetweenPoints;
            // The geometric checks run after the slots are written: a call that fails
            // here leaves them overwritten.
            self.shared_face = None;
            if let Some(timeline) = &self.timeline {
                self.shared_face = Some(
                    timeline
                        .with_bodies(|bodies| check_rip_points(bodies, point_one, point_two))?,
                );
            }
            Ok(true)
        })
    }
}

// ---------------------------------------------------------------------------
// §9.4 RipDefinition
// ---------------------------------------------------------------------------

/// The stored slots of a created rip. They follow the input's residue semantics — they
/// are written per edit and never cleared.
#[derive(Clone, Debug)]
struct RipData {
    rip_type: RipFeatureDefinitionTypes,
    face: Option<FaceRef>,
    edge: Option<EdgeRef>,
    gap: Option<ValueInput>,
    point_one_edge: Option<EdgeRef>,
    point_one_vertex: Option<VertexRef>,
    point_two_edge: Option<EdgeRef>,
    point_two_vertex: Option<VertexRef>,
    offset_one: Option<ValueInput>,
    offset_two: Option<ValueInput>,
}

impl RipData {
    /// The slots a successful `add` copies from the input.
    fn from_input(input: &RipFeatureInput) -> Self {
        Self {
            rip_type: input.rip_type,
            face: input.face,
            edge: input.edge,
            gap: input.gap.clone(),
            point_one_edge: input.point_one_edge,
            point_one_vertex: input.point_one_vertex,
            point_two_edge: input.point_two_edge,
            point_two_vertex: input.point_two_vertex,
            offset_one: input.offset_one.clone(),
            offset_two: input.offset_two.clone(),
        }
    }

    /// Rebuilds endpoint one (`first`) or two as `point`: a vertex endpoint drops its edge
    /// and offset; an edge endpoint drops its vertex and takes `offset`, else the offset
    /// it had as an edge, else 0 (the edge's start).
    fn set_endpoint(&mut self, first: bool, point: RipPointEntity, offset: Option<ValueInput>) {
        let (edge, vertex, stored) = if first {
            (
                &mut self.point_one_edge,
                &mut self.point_one_vertex,
                &mut self.offset_one,
            )
        } else {
            (
                &mut self.point_two_edge,
                &mut self.point_two_vertex,
                &mut self.offset_two,
            )
        };
        match point {
            RipPointEntity::Vertex(v) => {
                *vertex = Some(v);
                *edge = None;
                *stored = None;
            }
            RipPointEntity::Edge(e) => {
                let kept = if edge.is_some() { stored.take() } else { None };
                *edge = Some(e);
                *vertex = None;
                *stored = Some(offset.or(kept).unwrap_or(ValueInput::Real(0.0)));
            }
        }
    }

    /// The rip values parameters hold, in creation order: no value for a face rip; the
    /// gap for an along-edge rip; the gap, then the offset of each endpoint that is an
    /// edge, for a between-points rip.
    fn slots(&mut self) -> Vec<Slot<'_>> {
        let mut slots = Vec::new();
        let length = |role: &'static str, rank: u32, value| Slot {
            role,
            ordinal: 0,
            quantity: Quantity::Length,
            display: Display::Millimetres,
            rank: Some(rank),
            value,
        };
        match self.rip_type {
            RipFeatureDefinitionTypes::Face | RipFeatureDefinitionTypes::Undefined => {}
            RipFeatureDefinitionTypes::AlongEdge => {
                if let Some(gap) = self.gap.as_mut() {
                    slots.push(length("GapSize", 0, gap));
                }
            }
            RipFeatureDefinitionTypes::BetweenPoints => {
                if let Some(gap) = self.gap.as_mut() {
                    slots.push(length("GapSize", 0, gap));
                }
                if self.point_one_edge.is_some()
                    && let Some(offset) = self.offset_one.as_mut()
                {
                    slots.push(length("Offset1", 1, offset));
                }
                if self.point_two_edge.is_some()
                    && let Some(offset) = self.offset_two.as_mut()
                {
                    slots.push(length("Offset2", 2, offset));
                }
            }
        }
        slots
    }

    /// The type gate shared by the typed members: the definition of another
    /// kind fails with its type-guard message.
    fn require_type(
        &self,
        expected: RipFeatureDefinitionTypes,
        msg: &'static str,
    ) -> Result<(), SheetMetalError> {
        (self.rip_type == expected)
            .then_some(())
            .ok_or(SheetMetalError::BadApi(msg))
    }

    /// The resolver reading of one endpoint: the edge slot wins when both slots
    /// are set (the resolver prefers the edge), the vertex slot
    /// otherwise, and the code-2 `RESOLVER_FALSE_COND` internal failure when both are empty
    /// (unreachable on a successfully created feature).
    fn resolve_point(
        edge: Option<EdgeRef>,
        vertex: Option<VertexRef>,
    ) -> Result<RipPointEntity, SheetMetalError> {
        if let Some(edge) = edge {
            return Ok(RipPointEntity::Edge(edge));
        }
        if let Some(vertex) = vertex {
            return Ok(RipPointEntity::Vertex(vertex));
        }
        Err(SheetMetalError::InternalValidation(RESOLVER_FALSE_COND))
    }
}

/// The one record every handle of a created rip shares.
#[derive(Debug)]
struct RipRecord {
    id: RipId,
    name: String,
    timeline: TimelineObject,
    data: RipData,
    history_based: bool,
    /// The parameters that hold the gap and the endpoint offsets.
    numbers: Numbers,
}

impl RipRecord {
    /// The edit pattern of an existing rip: the history-based gate, the roll-back gate
    /// (§9.3 `CANNOT_BE_EDITED_MSG`), then `edit` on a candidate copy against the bodies
    /// before the feature; the candidate is written only when `edit` succeeds.
    fn edit<R>(
        record: &RefCell<Self>,
        edit: impl FnOnce(&mut RipData, &BodySet) -> Result<R, SheetMetalError>,
    ) -> Result<R, SheetMetalError> {
        let timeline = {
            let current = record.borrow();
            if !current.history_based {
                return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
            }
            current.timeline.edit_gate(CANNOT_BE_EDITED_MSG)?;
            current.timeline.timeline()
        };
        let mut candidate = record.borrow().data.clone();
        let result = timeline.with_bodies(|bodies| edit(&mut candidate, bodies))?;
        let mut current = record.borrow_mut();
        current.data = candidate;
        current.reconcile();
        Ok(result)
    }

    /// Brings the rip's parameters in line with its definition: a redefine keeps the gap's
    /// parameter, deletes what the new kind does not hold and creates what it adds.
    fn reconcile(&mut self) {
        let timeline = self.timeline.timeline();
        let entry = self.timeline.entry();
        self.numbers.reconcile(&timeline, entry, self.data.slots());
    }
}

/// The gap a rip uses when its gap is not a positive length (cm): such a gap is ignored.
const DEFAULT_GAP_CM: f64 = 1.0;

/// The model point an endpoint names: a vertex's point, or the point `offset` along an
/// edge from its start, an offset outside the edge snapping to the nearer end.
fn endpoint_point(
    bodies: &BodySet,
    scope: &Scope,
    edge: Option<EdgeRef>,
    vertex: Option<VertexRef>,
    offset: Option<&ValueInput>,
) -> Result<Point3, SheetMetalError> {
    let missing = || SheetMetalError::Compute(failure::RIP_REFERENCE_LOST);
    match RipData::resolve_point(edge, vertex)? {
        RipPointEntity::Vertex(vertex) => bodies
            .body_of_vertex(vertex)
            .and_then(|body| body.vertex_point(vertex))
            .ok_or_else(missing),
        RipPointEntity::Edge(edge) => {
            let (a, b) = bodies
                .body_of_edge(edge)
                .and_then(|body| body.edge_ends(edge))
                .ok_or_else(missing)?;
            // An edge endpoint without an offset sits at the edge's start.
            let offset = match offset {
                Some(value) => scope.evaluate(value, value::LENGTH).ok_or_else(missing)?,
                None => 0.0,
            };
            let length = (b - a).length();
            let s = offset.clamp(0.0, length);
            Ok(a + (b - a) * (s / length))
        }
    }
}

/// The geometric step of a rip: the body the rip's entities lie on is cut (a whole face,
/// a slot along a bend edge or a slot between two points), and the parts it falls into
/// become bodies of their own, the largest keeping the body.
struct RipStep {
    record: OnceCell<Weak<RefCell<RipRecord>>>,
    initial: RipData,
}

impl ComputeStep for RipStep {
    fn compute(
        &self,
        bodies: &mut BodySet,
        parameters: &ParameterStore,
    ) -> Result<(), SheetMetalError> {
        let data = match self.record.get().and_then(Weak::upgrade) {
            Some(record) => record.borrow().data.clone(),
            None => self.initial.clone(),
        };
        let missing = || SheetMetalError::Compute(failure::RIP_REFERENCE_LOST);
        let scope = parameters.scope(None);
        let gap = || -> Result<f64, SheetMetalError> {
            let gap = data
                .gap
                .as_ref()
                .and_then(|value| scope.evaluate(value, value::LENGTH))
                .ok_or_else(missing)?;
            Ok(if gap > 0.0 { gap } else { DEFAULT_GAP_CM })
        };
        let (key, parts) = match data.rip_type {
            RipFeatureDefinitionTypes::Undefined => return Err(missing()),
            RipFeatureDefinitionTypes::Face => {
                let face = data.face.ok_or_else(missing)?;
                let body = bodies.body_of_face(face).ok_or_else(missing)?.clone();
                let key = body.key();
                (key, geometry::rip_face(body, face, || bodies.new_key())?)
            }
            RipFeatureDefinitionTypes::AlongEdge => {
                let edge = data.edge.ok_or_else(missing)?;
                let gap = gap()?;
                let body = bodies.body_of_edge(edge).ok_or_else(missing)?.clone();
                let key = body.key();
                (
                    key,
                    geometry::rip_along_edge(body, edge, gap, || bodies.new_key())?,
                )
            }
            RipFeatureDefinitionTypes::BetweenPoints => {
                let gap = gap()?;
                let a = endpoint_point(
                    bodies,
                    &scope,
                    data.point_one_edge,
                    data.point_one_vertex,
                    data.offset_one.as_ref(),
                )?;
                let b = endpoint_point(
                    bodies,
                    &scope,
                    data.point_two_edge,
                    data.point_two_vertex,
                    data.offset_two.as_ref(),
                )?;
                let body_of = |edge: Option<EdgeRef>, vertex: Option<VertexRef>| {
                    edge.map(|e| e.body()).or(vertex.map(|v| v.body()))
                };
                let key =
                    body_of(data.point_one_edge, data.point_one_vertex).ok_or_else(missing)?;
                if body_of(data.point_two_edge, data.point_two_vertex) != Some(key) {
                    return Err(SheetMetalError::Compute(
                        failure::RIP_POINTS_ON_DIFFERENT_FACES,
                    ));
                }
                let body = bodies.take_copy(key).ok_or_else(missing)?;
                (
                    key,
                    geometry::rip_between_points(body, a, b, gap, || bodies.new_key())?,
                )
            }
        };
        bodies.remove(key);
        for part in parts {
            bodies.insert(part)?;
        }
        Ok(())
    }
}

/// [`RipDefinition`]: the rip definition of a created feature (§9.4), a handle onto the
/// feature's record — every handle of the same feature reads and edits the same state.
///
/// The three definition subclasses are modeled as one handle: the typed getters
/// below fail with a type guard (code 3) when the feature is of another type (mirroring [`crate::hem::HemDefinition`]). The
/// endpoint setters rebuild their endpoint (see [`RipDefinition::set_point_one_entity`]).
/// The setters edit an existing feature: the gates of the redefine methods apply
/// (history-based, then the roll-back gate, code 3).
///
/// The `gapDistance` member exists on the along-edge and between-points
/// definitions (§9.4); the getter reads the stored value for those types and `None`
/// on a face feature — also after a redefinition to a face rip, whose stored gap slot
/// survives but is not the face definition's. The offset getters return `None` when
/// their own endpoint is a vertex (§22.1), has no offset, or the feature is not a
/// between-points rip.
#[derive(Clone, Debug)]
pub struct RipDefinition {
    record: Rc<RefCell<RipRecord>>,
}

impl RipDefinition {
    fn data(&self) -> std::cell::Ref<'_, RipData> {
        std::cell::Ref::map(self.record.borrow(), |record| &record.data)
    }

    fn edit(
        &self,
        edit: impl FnOnce(&mut RipData, &BodySet) -> Result<(), SheetMetalError>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            RipRecord::edit(&self.record, |data, bodies| {
                edit(data, bodies)?;
                Ok(true)
            })
        })
    }

    /// The between-points definition setters: the rip must be a between-points rip, the
    /// endpoint is rebuilt (an edge keeps the offset it had as an edge, else sits at the
    /// edge's start) and both endpoints pass the set-time checks again.
    fn set_endpoint(&self, first: bool, entity: RipPointEntity) -> Result<bool, SheetMetalError> {
        self.edit(|data, bodies| {
            data.require_type(
                RipFeatureDefinitionTypes::BetweenPoints,
                NOT_A_BETWEEN_POINTS_RIP_MSG,
            )?;
            data.set_endpoint(first, entity, None);
            let one = RipData::resolve_point(data.point_one_edge, data.point_one_vertex)?;
            let two = RipData::resolve_point(data.point_two_edge, data.point_two_vertex)?;
            check_rip_points(bodies, one, two)?;
            Ok(())
        })
    }

    /// The definition kind.
    #[must_use]
    pub fn definition_type(&self) -> RipFeatureDefinitionTypes {
        self.data().rip_type
    }

    /// `ripFace` (§9.4, FaceRipFeatureDefinition): get.
    ///
    /// # Errors
    /// The type guard on another kind.
    pub fn rip_face(&self) -> Result<FaceRef, SheetMetalError> {
        api(|| {
            let data = self.data();
            data.require_type(RipFeatureDefinitionTypes::Face, NOT_A_FACE_RIP_MSG)?;
            data.face.ok_or(SheetMetalError::BadApi(INVALID_FACE_MSG))
        })
    }

    /// `ripFace(value)` (§9.4): set — an edit of the feature (the redefine gates). The
    /// typed face cannot be null; the setter's internal-error path is unrepresentable,
    /// mirroring the hem `hemEdge` setter.
    ///
    /// # Errors
    /// The history-based or roll-back gate, or the face check of `setByFace` (code 3).
    pub fn set_rip_face(&self, face: FaceRef) -> Result<bool, SheetMetalError> {
        self.edit(|data, bodies| {
            check_rip_face(bodies, face)?;
            data.face = Some(face);
            Ok(())
        })
    }

    /// `ripEdge` (§9.4, AlongEdgeRipFeatureDefinition): get.
    ///
    /// # Errors
    /// The type guard on another kind.
    pub fn rip_edge(&self) -> Result<EdgeRef, SheetMetalError> {
        api(|| {
            let data = self.data();
            data.require_type(
                RipFeatureDefinitionTypes::AlongEdge,
                NOT_AN_ALONG_EDGE_RIP_MSG,
            )?;
            data.edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_MSG))
        })
    }

    /// `ripEdge(value)` (§9.4): set — like [`RipDefinition::set_rip_face`].
    ///
    /// # Errors
    /// The history-based or roll-back gate (code 3).
    pub fn set_rip_edge(&self, edge: EdgeRef) -> Result<bool, SheetMetalError> {
        self.edit(|data, bodies| {
            check_rip_edge(bodies, edge)?;
            data.edge = Some(edge);
            Ok(())
        })
    }

    /// `gapDistance` (§9.4): get — the stored value on an along-edge or between-points
    /// definition, `None` on a face definition (no message is known for the
    /// wrong-class read).
    #[must_use]
    pub fn gap_distance(&self) -> Option<SheetMetalParameter> {
        self.parameter("GapSize")
    }

    /// The parameter of `role`, when the rip holds one.
    fn parameter(&self, role: &'static str) -> Option<SheetMetalParameter> {
        let record = self.record.borrow();
        record
            .numbers
            .parameter(&record.timeline.timeline(), role, 0)
    }

    /// `pointOneEntity` (§9.4, BetweenPointsRipFeatureDefinition): get.
    ///
    /// # Errors
    /// The type guard on another kind.
    pub fn point_one_entity(&self) -> Result<RipPointEntity, SheetMetalError> {
        api(|| {
            let data = self.data();
            data.require_type(
                RipFeatureDefinitionTypes::BetweenPoints,
                NOT_A_BETWEEN_POINTS_RIP_MSG,
            )?;
            RipData::resolve_point(data.point_one_edge, data.point_one_vertex)
        })
    }

    /// `pointOneEntity(value)` (§9.4): set — the rip must be a between-points rip; the
    /// endpoint is rebuilt: a vertex drops the edge and its offset, an edge drops the
    /// vertex and keeps the offset it had as an edge, else sits at the edge's start
    /// (offset 0). Both endpoints then pass the set-time checks again.
    ///
    /// # Errors
    /// The redefine gates, the type guard or a set-time check (code 3).
    pub fn set_point_one_entity(&self, entity: RipPointEntity) -> Result<bool, SheetMetalError> {
        self.set_endpoint(true, entity)
    }

    /// `pointTwoEntity` (§9.4): get.
    ///
    /// # Errors
    /// The type guard on another kind.
    pub fn point_two_entity(&self) -> Result<RipPointEntity, SheetMetalError> {
        api(|| {
            let data = self.data();
            data.require_type(
                RipFeatureDefinitionTypes::BetweenPoints,
                NOT_A_BETWEEN_POINTS_RIP_MSG,
            )?;
            RipData::resolve_point(data.point_two_edge, data.point_two_vertex)
        })
    }

    /// `pointTwoEntity(value)` (§9.4): set — like [`RipDefinition::set_point_one_entity`].
    ///
    /// # Errors
    /// The redefine gates, the type guard or a set-time check (code 3).
    pub fn set_point_two_entity(&self, entity: RipPointEntity) -> Result<bool, SheetMetalError> {
        self.set_endpoint(false, entity)
    }

    /// `pointOneOffset` (§9.4): get — null when the feature is not a between-points rip
    /// or point one is a vertex (§22.1); the stored value otherwise, not clamped (an
    /// offset outside the edge resolves to the nearer end at compute).
    #[must_use]
    pub fn point_one_offset(&self) -> Option<SheetMetalParameter> {
        self.parameter("Offset1")
    }

    /// `pointTwoOffset` (§9.4): get — null when the feature is not a between-points rip
    /// or point two is a vertex (§22.1).
    #[must_use]
    pub fn point_two_offset(&self) -> Option<SheetMetalParameter> {
        self.parameter("Offset2")
    }
}

// ---------------------------------------------------------------------------
// §9.3 RipFeature
// ---------------------------------------------------------------------------

/// [`RipFeature`]: the created rip feature (§9.3) — a handle onto the one record the
/// collection keeps, so `add`, `item`, `itemByName` and every clone see the same state.
///
/// The redefine methods run this gate order: the history-based gate, the edit gate
/// (`CANNOT_BE_EDITED_MSG`, code 3 — the feature must be rolled back to:
/// [`RipFeature::timeline_object`] → `roll_to(true)`), the input retrieval, then the
/// nullable arguments through the input setter's checks against the bodies before the
/// feature. A failed call changes nothing. Every feature here sits in a timeline, so it
/// is history-based.
#[derive(Clone, Debug)]
pub struct RipFeature {
    record: Rc<RefCell<RipRecord>>,
}

impl RipFeature {
    /// The feature identity.
    #[must_use]
    pub fn id(&self) -> RipId {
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

    /// `definitionType` (§9.3): get.
    #[must_use]
    pub fn definition_type(&self) -> RipFeatureDefinitionTypes {
        self.record.borrow().data.rip_type
    }

    /// `definition` (§9.3): get — a handle onto this feature's definition; cast it to
    /// the matching subclass through the typed getters of [`RipDefinition`].
    #[must_use]
    pub fn definition(&self) -> RipDefinition {
        RipDefinition {
            record: Rc::clone(&self.record),
        }
    }

    /// The history-based gate state (a modeling hook for the §9.3 gate order).
    #[must_use]
    pub fn is_history_based(&self) -> bool {
        self.record.borrow().history_based
    }

    /// Sets the history-based gate state (modeling hook for the §9.3 gate order).
    pub fn set_history_based(&self, history_based: bool) {
        self.record.borrow_mut().history_based = history_based;
    }

    /// `canBeEdited`: the feature is rolled back to and not suppressed.
    #[must_use]
    pub fn can_be_edited(&self) -> bool {
        self.record.borrow().timeline.can_be_edited()
    }

    /// `setByFace(face)` (§9.3): redefines this feature as a face rip — it is
    /// named `setByFace`, not `redefineToFace`. The nullable argument reaches
    /// the input setter's checks (a null face throws `INVALID_FACE_ARG_MSG`).
    ///
    /// # Errors
    /// The gates or the input setter's literal (code 3).
    pub fn set_by_face(&self, face: Option<FaceRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            RipRecord::edit(&self.record, |data, bodies| {
                let face = face.ok_or(SheetMetalError::BadApi(INVALID_FACE_ARG_MSG))?;
                check_rip_face(bodies, face)?;
                data.face = Some(face);
                data.rip_type = RipFeatureDefinitionTypes::Face;
                Ok(true)
            })
        })
    }

    /// `redefineToAlongEdge(edge, gapDistance)` (§9.3): same rules as the input
    /// method (§9.2). A failed call changes nothing.
    ///
    /// # Errors
    /// The gates or the input setter's literals (code 3).
    pub fn redefine_to_along_edge(
        &self,
        edge: Option<EdgeRef>,
        gap: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            RipRecord::edit(&self.record, |data, bodies| {
                let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
                let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
                check_rip_edge(bodies, edge)?;
                data.edge = Some(edge);
                data.gap = Some(gap);
                data.rip_type = RipFeatureDefinitionTypes::AlongEdge;
                Ok(true)
            })
        })
    }

    /// `redefineToBetweenPoints(pointOneEntity, pointTwoEntity, gapDistance,
    /// pointOneOffset, pointTwoOffset)` (§9.3): same rules as the input method
    /// (§9.2), including the residue semantics — the applied branches write
    /// their own slots and never clear the others — and an edge endpoint needs its
    /// offset. A failed call changes nothing.
    ///
    /// # Errors
    /// The gates, the input setter's literals or the missing-offset message (code 3).
    pub fn redefine_to_between_points(
        &self,
        point_one: Option<RipPointEntity>,
        point_two: Option<RipPointEntity>,
        gap: Option<ValueInput>,
        point_one_offset: Option<ValueInput>,
        point_two_offset: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            RipRecord::edit(&self.record, |data, bodies| {
                let point_one =
                    point_one.ok_or(SheetMetalError::BadApi(INVALID_POINT_ONE_ARG_MSG))?;
                let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
                let point_two =
                    point_two.ok_or(SheetMetalError::BadApi(INVALID_POINT_TWO_TYPE_MSG))?;
                data.set_endpoint(true, point_one, point_one_offset);
                data.set_endpoint(false, point_two, point_two_offset);
                data.gap = Some(gap);
                data.rip_type = RipFeatureDefinitionTypes::BetweenPoints;
                check_rip_points(bodies, point_one, point_two)?;
                Ok(true)
            })
        })
    }
}

// ---------------------------------------------------------------------------
// §9.1 RipFeatures
// ---------------------------------------------------------------------------

/// [`RipFeatures`]: the rip collection of a component (§9.1).
#[derive(Debug, Default)]
pub struct RipFeatures {
    records: Rc<RefCell<Vec<Rc<RefCell<RipRecord>>>>>,
    timeline: Timeline,
}

impl RipFeatures {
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

    /// `count` (§9.1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.records.borrow().len()
    }

    /// `item` (§9.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<RipFeature> {
        let record = Rc::clone(self.records.borrow().get(index)?);
        Some(RipFeature { record })
    }

    /// `itemByName` (§9.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<RipFeature> {
        let record = self
            .records
            .borrow()
            .iter()
            .find(|record| record.borrow().name == name)
            .cloned()?;
        Some(RipFeature { record })
    }

    /// `createRipFeatureInput()` (§9.1): an empty input — its type is Undefined
    /// until one of the `set*` methods is called.
    #[must_use]
    pub fn create_rip_feature_input(&self) -> RipFeatureInput {
        let mut input = RipFeatureInput::new();
        input.timeline = Some(self.timeline.clone());
        input
    }

    /// `add(input)` (§9.1): creates the rip feature from the input.
    ///
    /// The collection's own null-input check (`INVALID_ARGUMENT_INPUT_MSG`, code 3)
    /// is unrepresentable — the typed API passes the input by value. The
    /// type dispatch and the stored-entity checks run in the order of the module docs
    /// (an input made outside a design has its between-points checks run against this
    /// collection's design here), then the compute; a failing compute fails add with
    /// code 3. The feature goes into the timeline at the marker.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing literal (code 3).
    pub fn add(&mut self, input: RipFeatureInput) -> Result<RipFeature, SheetMetalError> {
        api(|| {
            match input.rip_type {
                RipFeatureDefinitionTypes::Undefined => {
                    return Err(SheetMetalError::BadApi(RIP_TYPE_NOT_SET_MSG));
                }
                RipFeatureDefinitionTypes::Face => {
                    input
                        .face
                        .ok_or(SheetMetalError::BadApi(INVALID_FACE_MSG))?;
                }
                RipFeatureDefinitionTypes::AlongEdge => {
                    input
                        .edge
                        .ok_or(SheetMetalError::BadApi(INVALID_EDGE_MSG))?;
                    input
                        .gap
                        .as_ref()
                        .ok_or(SheetMetalError::BadApi(INVALID_GAP_DISTANCE_MSG))?;
                }
                RipFeatureDefinitionTypes::BetweenPoints => {
                    // The shared top or bottom face found at set time comes first; an
                    // input made outside a design is checked against this one now.
                    let shared_face = match (&input.timeline, input.shared_face) {
                        (Some(_), face) => face,
                        (None, _) => {
                            let one = RipData::resolve_point(
                                input.point_one_edge,
                                input.point_one_vertex,
                            );
                            let two = RipData::resolve_point(
                                input.point_two_edge,
                                input.point_two_vertex,
                            );
                            match (one, two) {
                                (Ok(one), Ok(two)) => Some(
                                    self.timeline
                                        .with_bodies(|bodies| check_rip_points(bodies, one, two))?,
                                ),
                                _ => None,
                            }
                        }
                    };
                    if shared_face.is_none() {
                        return Err(SheetMetalError::BadApi(POINTS_NO_SHARED_FACE_MSG));
                    }
                    match (input.point_one_vertex, input.point_one_edge) {
                        (None, None) => {
                            return Err(SheetMetalError::BadApi(INVALID_FIRST_POINT_MSG));
                        }
                        (Some(_), Some(_)) => {
                            return Err(SheetMetalError::BadApi(AMBIGUOUS_FIRST_POINT_MSG));
                        }
                        _ => {}
                    }
                    match (input.point_two_vertex, input.point_two_edge) {
                        (None, None) => {
                            return Err(SheetMetalError::BadApi(INVALID_SECOND_POINT_MSG));
                        }
                        (Some(_), Some(_)) => {
                            return Err(SheetMetalError::BadApi(AMBIGUOUS_SECOND_POINT_MSG));
                        }
                        _ => {}
                    }
                    let body_of = |edge: Option<EdgeRef>, vertex: Option<VertexRef>| {
                        edge.map(|e| e.body()).or(vertex.map(|v| v.body()))
                    };
                    if body_of(input.point_one_edge, input.point_one_vertex)
                        != body_of(input.point_two_edge, input.point_two_vertex)
                    {
                        return Err(SheetMetalError::BadApi(POINTS_ON_TWO_BODIES_MSG));
                    }
                    input
                        .gap
                        .as_ref()
                        .ok_or(SheetMetalError::BadApi(INVALID_GAP_DISTANCE_MSG))?;
                }
            }
            let mut data = RipData::from_input(&input);
            // The rip computes with the values its parameters will hold.
            normalize(data.slots());
            let step = Rc::new(RipStep {
                record: OnceCell::new(),
                initial: data.clone(),
            });
            let timeline = self.timeline.add_step(step.clone())?;
            let name = format!("Rip{}", self.timeline.take_name_number(NameClass::Rip));
            let record = Rc::new(RefCell::new(RipRecord {
                id: RipId::new(self.records.borrow().len() as u32),
                name,
                timeline,
                data,
                history_based: true,
                numbers: Numbers::default(),
            }));
            let _ = step.record.set(Rc::downgrade(&record));
            self.records.borrow_mut().push(Rc::clone(&record));
            record.borrow_mut().reconcile();
            Ok(RipFeature { record })
        })
    }
}

// ---------------------------------------------------------------------------
// Tests: settled behaviors (§9.1/§9.2 setter literals and order, residue
// semantics, §9.3 redefine gates, §9.4 definition guards)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{FaceKind, SheetBody};
    use crate::testing::held;
    use cw_features::FeatureErrorCode;

    fn real(value: f64) -> ValueInput {
        ValueInput::Real(value)
    }

    fn gap() -> ValueInput {
        real(0.2)
    }

    /// The tangent edge where the flanged plate's flat meets its bend, on the reference
    /// side (from (10, 6, 0) to (0, 6, 0)).
    fn bend_edge(timeline: &Timeline) -> EdgeRef {
        crate::testing::edge(timeline, [10.0, 6.0, 0.0], [0.0, 6.0, 0.0])
    }

    fn along_edge_input(timeline: &Timeline) -> RipFeatureInput {
        let mut input = RipFeatureInput::new();
        assert!(
            input
                .set_along_edge(Some(bend_edge(timeline)), Some(gap()))
                .unwrap()
        );
        input
    }

    /// The plate's corners (0, 0, 0) and (10, 6, 0): a rip across its diagonal.
    fn vertex_vertex_input(timeline: &Timeline) -> RipFeatureInput {
        let mut input = RipFeatureInput::new();
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Vertex(crate::testing::vertex(
                        timeline,
                        [0.0, 0.0, 0.0]
                    ))),
                    Some(RipPointEntity::Vertex(crate::testing::vertex(
                        timeline,
                        [10.0, 6.0, 0.0]
                    ))),
                    Some(gap()),
                    None,
                    None
                )
                .unwrap()
        );
        input
    }

    /// The plate's bottom edges along y = 0 (starting at (0, 0, 0)) and y = 6 (starting
    /// at (10, 6, 0)).
    fn plate_edges(timeline: &Timeline) -> (EdgeRef, EdgeRef) {
        (
            crate::testing::edge(timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
            crate::testing::far_bottom_edge(timeline),
        )
    }

    fn edge_edge_input(timeline: &Timeline, one: f64, two: f64) -> RipFeatureInput {
        let (near, far) = plate_edges(timeline);
        let mut input = RipFeatureInput::new();
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Edge(near)),
                    Some(RipPointEntity::Edge(far)),
                    Some(gap()),
                    Some(real(one)),
                    Some(real(two))
                )
                .unwrap()
        );
        input
    }

    /// The flat areas of the timeline's bodies, largest first.
    fn areas(timeline: &Timeline) -> Vec<f64> {
        let mut areas: Vec<f64> = timeline.bodies().iter().map(SheetBody::flat_area).collect();
        areas.sort_by(|a, b| b.total_cmp(a));
        areas
    }

    fn assert_near(got: f64, expected: f64) {
        assert!((got - expected).abs() < 1e-9, "{got} != {expected}");
    }

    #[test]
    fn undefined_type_fails_add() {
        // §9.1: an input whose type is still Undefined fails add with the
        // add-path message (code 3).
        let mut features = RipFeatures::new();
        let err = features
            .add(features.create_rip_feature_input())
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), RIP_TYPE_NOT_SET_MSG);
    }

    #[test]
    fn setter_null_literals_and_order() {
        // §9.2 messages, in order.
        let mut input = RipFeatureInput::new();
        let err = input.set_by_face(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_FACE_ARG_MSG);

        let err = input.set_along_edge(None, Some(gap())).unwrap_err();
        assert_eq!(err.message(), INVALID_EDGE_ARG_MSG);
        let err = input
            .set_along_edge(Some(crate::testing::loose_edge(3)), None)
            .unwrap_err();
        assert_eq!(err.message(), INVALID_GAP_ARG_MSG);

        let err = input
            .set_between_points(
                None,
                Some(RipPointEntity::Vertex(crate::testing::loose_vertex(2))),
                Some(gap()),
                None,
                None,
            )
            .unwrap_err();
        assert_eq!(err.message(), INVALID_POINT_ONE_ARG_MSG);
        let err = input
            .set_between_points(
                Some(RipPointEntity::Vertex(crate::testing::loose_vertex(1))),
                Some(RipPointEntity::Vertex(crate::testing::loose_vertex(2))),
                None,
                None,
                None,
            )
            .unwrap_err();
        assert_eq!(err.message(), INVALID_GAP_ARG_MSG);
        // A missing second point carries the second point's type message.
        let err = input
            .set_between_points(
                Some(RipPointEntity::Vertex(crate::testing::loose_vertex(1))),
                None,
                Some(gap()),
                None,
                None,
            )
            .unwrap_err();
        assert_eq!(err.message(), INVALID_POINT_TWO_TYPE_MSG);
    }

    #[test]
    fn along_edge_cuts_the_slot_across_the_bend_edge() {
        // The slot is centred on the edge: the flat loses half the gap beside the edge
        // and the bend the other half, so the flange comes away as a body of its own.
        let timeline = crate::testing::flanged_plate();
        let key = crate::testing::body(&timeline).key();
        let flange_area = crate::testing::body(&timeline).flat_area() - 60.0;
        let mut features = RipFeatures::with_timeline(&timeline);
        let edge = bend_edge(&timeline);
        let feature = features.add(along_edge_input(&timeline)).unwrap();
        assert_eq!(
            feature.definition_type(),
            RipFeatureDefinitionTypes::AlongEdge
        );
        assert_eq!(feature.definition().rip_edge().unwrap(), edge);
        assert_eq!(
            held(feature.definition().gap_distance()),
            Some(ValueInput::Real(0.2))
        );
        assert_eq!(timeline.bodies().len(), 2);
        // The plate holds the most material and keeps the body.
        let plate = timeline.body(key).unwrap();
        assert_near(plate.flat_area(), 10.0 * 5.9);
        let bb = plate.bounding_box();
        assert_near(bb.max.y, 5.9);
        assert_near(bb.min.z, 0.0);
        // The bend loses the arc whose chord on its 0.25 cm inner surface is 0.1: the
        // angle 2·asin(0.2) of its quarter turn, that share of its flat width.
        let bend_width = std::f64::consts::FRAC_PI_2 * (0.25 + 0.44 * 0.25);
        let lost = bend_width * (2.0 * 0.2f64.asin() / std::f64::consts::FRAC_PI_2);
        assert_near(areas(&timeline)[1], flange_area - 10.0 * lost);
        // Wrong-type guards.
        let err = feature.definition().rip_face().unwrap_err();
        assert_eq!(err.message(), NOT_A_FACE_RIP_MSG);
        let err = feature.definition().point_one_entity().unwrap_err();
        assert_eq!(err.message(), NOT_A_BETWEEN_POINTS_RIP_MSG);
    }

    #[test]
    fn along_edge_needs_a_bend_edge() {
        // An outline edge of a flat plate is not where a flat meets a bend.
        let timeline = crate::testing::plate();
        let mut features = RipFeatures::with_timeline(&timeline);
        let mut input = RipFeatureInput::new();
        input
            .set_along_edge(
                Some(crate::testing::far_bottom_edge(&timeline)),
                Some(gap()),
            )
            .unwrap();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), failure::RIP_EDGE_CHAIN_KINKED);
        assert_eq!(features.count(), 0);
        assert_eq!(timeline.bodies().len(), 1);
    }

    #[test]
    fn face_rip_removes_the_bend() {
        let timeline = crate::testing::flanged_plate();
        let key = crate::testing::body(&timeline).key();
        let bend = crate::testing::faces_of(&timeline, FaceKind::BendInner)[0];
        let mut features = RipFeatures::with_timeline(&timeline);
        let mut input = RipFeatureInput::new();
        assert!(input.set_by_face(Some(bend)).unwrap());
        let feature = features.add(input).unwrap();
        assert_eq!(feature.definition_type(), RipFeatureDefinitionTypes::Face);
        assert_eq!(feature.definition().rip_face().unwrap(), bend);
        assert_eq!(feature.definition().gap_distance(), None);
        // The plate and the flange part: 10 × 6 and 10 × 1.5.
        assert_eq!(timeline.bodies().len(), 2);
        assert_near(timeline.body(key).unwrap().flat_area(), 60.0);
        assert_near(areas(&timeline)[1], 15.0);
        let flange = timeline
            .bodies()
            .into_iter()
            .find(|b| b.key() != key)
            .unwrap();
        let bb = flange.bounding_box();
        assert_near(bb.max.z, -0.25);
        assert_near(bb.min.z, -1.75);
    }

    #[test]
    fn face_rip_of_a_side_face_fails() {
        let timeline = crate::testing::plate();
        let side = crate::testing::faces_of(&timeline, FaceKind::Side)[0];
        let mut features = RipFeatures::with_timeline(&timeline);
        let mut input = RipFeatureInput::new();
        input.set_by_face(Some(side)).unwrap();
        assert!(features.add(input).is_err());
        assert_eq!(features.count(), 0);
    }

    #[test]
    fn between_points_with_edge_offsets_splits_the_plate() {
        // The measured edge-edge case: offsets 1 and 2 along the two 10 cm edges, from
        // their starts (0, 0) and (10, 6), so the slot runs from (1, 0) to (8, 6).
        let timeline = crate::testing::plate();
        let (near, far) = plate_edges(&timeline);
        let mut features = RipFeatures::with_timeline(&timeline);
        let feature = features.add(edge_edge_input(&timeline, 1.0, 2.0)).unwrap();
        assert_eq!(
            feature.definition().point_one_entity().unwrap(),
            RipPointEntity::Edge(near)
        );
        assert_eq!(
            feature.definition().point_two_entity().unwrap(),
            RipPointEntity::Edge(far)
        );
        assert_eq!(
            held(feature.definition().point_one_offset()),
            Some(ValueInput::Real(1.0))
        );
        assert_eq!(
            held(feature.definition().point_two_offset()),
            Some(ValueInput::Real(2.0))
        );
        // Across the 6 cm depth the slot is 0.2·√85/6 wide in x.
        let half = 0.1 * 85f64.sqrt() / 6.0;
        let got = areas(&timeline);
        assert_eq!(got.len(), 2);
        assert_near(got[0], 33.0 - 6.0 * half);
        assert_near(got[1], 27.0 - 6.0 * half);
    }

    #[test]
    fn between_points_offsets_outside_the_edge_snap_to_its_ends() {
        // −1 snaps to the near edge's start (0, 0) and 20 to the far edge's end (0, 6):
        // the slot runs along the plate's side and trims half the gap off it.
        let timeline = crate::testing::plate();
        let mut features = RipFeatures::with_timeline(&timeline);
        features
            .add(edge_edge_input(&timeline, -1.0, 20.0))
            .unwrap();
        assert_eq!(timeline.bodies().len(), 1);
        crate::testing::assert_bounds(&timeline, [0.1, 0.0, 0.0, 10.0, 6.0, 0.25]);
    }

    #[test]
    fn between_points_vertices_split_the_plate_in_halves() {
        // Each offset getter is null precisely for its own vertex endpoint (§22.1); the
        // diagonal slot leaves two halves of equal area.
        let timeline = crate::testing::plate();
        let origin = crate::testing::vertex(&timeline, [0.0, 0.0, 0.0]);
        let mut features = RipFeatures::with_timeline(&timeline);
        let feature = features.add(vertex_vertex_input(&timeline)).unwrap();
        assert_eq!(
            feature.definition().point_one_entity().unwrap(),
            RipPointEntity::Vertex(origin)
        );
        assert_eq!(feature.definition().point_one_offset(), None);
        assert_eq!(feature.definition().point_two_offset(), None);
        let got = areas(&timeline);
        assert_eq!(got.len(), 2);
        // Each half is its triangle shrunk by the slot's half width over the triangle's
        // height above the diagonal (60 / √136).
        let half = 30.0 * (1.0 - 0.1 * 136f64.sqrt() / 60.0).powi(2);
        assert_near(got[0], half);
        assert_near(got[1], half);
    }

    #[test]
    fn between_points_needs_a_shared_face() {
        // A point on the reference side and one on the opposite side share no face.
        // The set call refuses them (code 3) after writing its slots, and add refuses the
        // input for the same reason.
        let timeline = crate::testing::plate();
        let mut features = RipFeatures::with_timeline(&timeline);
        let mut input = features.create_rip_feature_input();
        let err = input
            .set_between_points(
                Some(RipPointEntity::Vertex(crate::testing::vertex(
                    &timeline,
                    [0.0, 0.0, 0.0],
                ))),
                Some(RipPointEntity::Vertex(crate::testing::vertex(
                    &timeline,
                    [10.0, 6.0, 0.25],
                ))),
                Some(gap()),
                None,
                None,
            )
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), POINTS_NO_SHARED_FACE_MSG);
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), POINTS_NO_SHARED_FACE_MSG);
        assert_eq!(features.count(), 0);
    }

    #[test]
    fn a_gap_that_is_not_positive_is_ignored() {
        // A gap of zero or less is ignored: the rip cuts the default 1 cm slot.
        for bad in [0.0, -0.2] {
            let timeline = crate::testing::flanged_plate();
            let key = crate::testing::body(&timeline).key();
            let mut features = RipFeatures::with_timeline(&timeline);
            let mut input = RipFeatureInput::new();
            input
                .set_along_edge(Some(bend_edge(&timeline)), Some(real(bad)))
                .unwrap();
            features.add(input).unwrap();
            assert_eq!(timeline.bodies().len(), 2);
            assert_near(timeline.body(key).unwrap().bounding_box().max.y, 5.5);
        }
    }

    #[test]
    fn references_to_no_body_fail_at_add() {
        let timeline = crate::testing::plate();
        let mut features = RipFeatures::with_timeline(&timeline);
        let mut input = RipFeatureInput::new();
        input
            .set_by_face(Some(crate::testing::loose_face(0)))
            .unwrap();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), failure::RIP_REFERENCE_LOST);
        assert_eq!(features.count(), 0);
    }

    #[test]
    fn residue_makes_add_ambiguous() {
        // §9.2 residue: the slots are never cleared, so switching one point
        // from a vertex to an edge leaves both slots set and the add path
        // raises the ambiguity message.
        let timeline = crate::testing::plate();
        let mut features = RipFeatures::with_timeline(&timeline);
        let (near, _) = plate_edges(&timeline);
        let origin = crate::testing::vertex(&timeline, [0.0, 0.0, 0.0]);
        let corner = crate::testing::vertex(&timeline, [10.0, 6.0, 0.0]);
        let mut input = features.create_rip_feature_input();
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Vertex(origin)),
                    Some(RipPointEntity::Vertex(corner)),
                    Some(gap()),
                    None,
                    None
                )
                .unwrap()
        );
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Edge(near)),
                    Some(RipPointEntity::Vertex(corner)),
                    Some(gap()),
                    Some(real(1.0)),
                    None
                )
                .unwrap()
        );
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), AMBIGUOUS_FIRST_POINT_MSG);
    }

    #[test]
    fn offset_residue_edge_then_edge_null_keeps_offset() {
        // The offset is stored only when non-null: an edge endpoint whose
        // second call passes a null offset keeps the first call's offset.
        let timeline = crate::testing::plate();
        let (near, _) = plate_edges(&timeline);
        let corner = crate::testing::vertex(&timeline, [10.0, 6.0, 0.0]);
        let mut input = RipFeatureInput::new();
        for offset in [Some(real(1.0)), None] {
            assert!(
                input
                    .set_between_points(
                        Some(RipPointEntity::Edge(near)),
                        Some(RipPointEntity::Vertex(corner)),
                        Some(gap()),
                        offset,
                        None
                    )
                    .unwrap()
            );
        }
        let mut features = RipFeatures::with_timeline(&timeline);
        let feature = features.add(input).unwrap();
        assert_eq!(
            held(feature.definition().point_one_offset()),
            Some(ValueInput::Real(1.0))
        );
    }

    #[test]
    fn redefine_gate_order() {
        // §9.3 gate messages: history gate first, then the edit gate.
        let timeline = crate::testing::flanged_plate();
        let mut features = RipFeatures::with_timeline(&timeline);
        let feature = features.add(along_edge_input(&timeline)).unwrap();
        feature.set_history_based(false);
        let bend = crate::testing::faces_of(&timeline, FaceKind::BendInner);
        let err = feature.set_by_face(bend.first().copied()).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), HISTORY_BASED_MSG);
        feature.set_history_based(true);
        // At the timeline end the feature is not rolled back to.
        assert!(!feature.can_be_edited());
        let edge = feature.definition().rip_edge().unwrap();
        let err = feature
            .redefine_to_along_edge(Some(edge), Some(gap()))
            .unwrap_err();
        assert_eq!(err.message(), CANNOT_BE_EDITED_MSG);
        assert!(feature.timeline_object().roll_to(true));
        assert!(feature.can_be_edited());
        // Rolled back, the references are read on the body before the rip.
        let before = crate::testing::body(&timeline);
        let other = before
            .find_edge(
                Point3::new(10.0, 6.25, -0.25),
                Point3::new(0.0, 6.25, -0.25),
            )
            .unwrap();
        assert!(
            feature
                .redefine_to_along_edge(Some(other), Some(gap()))
                .unwrap()
        );
        assert_eq!(
            feature.definition_type(),
            RipFeatureDefinitionTypes::AlongEdge
        );
        assert_eq!(feature.definition().rip_edge().unwrap(), other);
        // Moving on recomputes the rip at the bend's other edge: the flat keeps its
        // whole depth and the flange part loses half the gap below the bend.
        timeline.move_to_end();
        assert!(feature.timeline_object().compute_error().is_none());
        assert_eq!(timeline.bodies().len(), 2);
        assert_near(areas(&timeline)[1], 15.0 - 10.0 * 0.1);
    }

    #[test]
    fn feature_redefine_residue_and_resolver_preference() {
        // §9.3 redefine applies the same residue semantics; the resolver
        // reading prefers the edge slot when both are set.
        let timeline = crate::testing::plate();
        let (near, _) = plate_edges(&timeline);
        let mut features = RipFeatures::with_timeline(&timeline);
        let feature = features.add(vertex_vertex_input(&timeline)).unwrap();
        assert!(feature.timeline_object().roll_to(true));
        let corner = crate::testing::vertex(&timeline, [10.0, 6.0, 0.0]);
        assert!(
            feature
                .redefine_to_between_points(
                    Some(RipPointEntity::Edge(near)),
                    Some(RipPointEntity::Vertex(corner)),
                    Some(gap()),
                    Some(real(1.5)),
                    None
                )
                .unwrap()
        );
        // The vertex slot was never cleared; the resolver prefers the edge.
        assert_eq!(
            feature.definition().point_one_entity().unwrap(),
            RipPointEntity::Edge(near)
        );
        assert_eq!(
            held(feature.definition().point_one_offset()),
            Some(ValueInput::Real(1.5))
        );
        timeline.move_to_end();
        assert!(feature.timeline_object().compute_error().is_none());
        assert_eq!(timeline.bodies().len(), 2);
    }

    #[test]
    fn names_count_up_from_one() {
        // Rips are numbered on their own counter from 1; a failed add takes no number.
        let timeline = crate::testing::plate();
        crate::testing::add_plate(
            &timeline,
            &[
                [20.0, 0.0, 0.0],
                [30.0, 0.0, 0.0],
                [30.0, 6.0, 0.0],
                [20.0, 6.0, 0.0],
            ],
            [0.0, 0.0, 1.0],
        );
        let mut features = RipFeatures::with_timeline(&timeline);
        let first = features.add(vertex_vertex_input(&timeline)).unwrap();
        assert_eq!(first.name(), "Rip1");
        let mut bad = RipFeatureInput::new();
        bad.set_by_face(Some(crate::testing::loose_face(0)))
            .unwrap();
        assert!(features.add(bad).is_err());
        let a = crate::testing::vertex_anywhere(&timeline, [20.0, 0.0, 0.0]);
        let b = crate::testing::vertex_anywhere(&timeline, [30.0, 6.0, 0.0]);
        let mut input = RipFeatureInput::new();
        input
            .set_between_points(
                Some(RipPointEntity::Vertex(a)),
                Some(RipPointEntity::Vertex(b)),
                Some(gap()),
                None,
                None,
            )
            .unwrap();
        let second = features.add(input).unwrap();
        assert_eq!(second.name(), "Rip2");
        assert_eq!(features.count(), 2);
        assert!(features.item_by_name("Rip2").is_some());
        assert!(features.item_by_name("rip").is_none());
        assert_eq!(timeline.bodies().len(), 4);
    }

    #[test]
    fn edge_endpoints_without_an_offset_sit_at_the_edge_start() {
        // §9.2: an edge endpoint's offset may be left out; the point is then the edge's
        // start. Add keeps no offset; a definition edit that turns a vertex endpoint into
        // an edge one puts it at offset 0, and turning it back drops the offset.
        let timeline = crate::testing::plate();
        let (near, _) = plate_edges(&timeline);
        let start = crate::testing::body(&timeline).edge_ends(near).unwrap().0;
        // The corner diagonally across from the edge's start.
        let across = crate::testing::vertex(&timeline, [10.0 - start.x, 6.0, 0.0]);
        let mut features = RipFeatures::with_timeline(&timeline);
        let mut input = features.create_rip_feature_input();
        input
            .set_between_points(
                Some(RipPointEntity::Edge(near)),
                Some(RipPointEntity::Vertex(across)),
                Some(gap()),
                None,
                None,
            )
            .unwrap();
        let feature = features.add(input).unwrap();
        assert!(feature.definition().point_one_offset().is_none());
        // The same cut as an explicit offset of 0.
        let other = crate::testing::plate();
        let (other_near, _) = plate_edges(&other);
        let mut other_features = RipFeatures::with_timeline(&other);
        let mut input = other_features.create_rip_feature_input();
        input
            .set_between_points(
                Some(RipPointEntity::Edge(other_near)),
                Some(RipPointEntity::Vertex(crate::testing::vertex(
                    &other,
                    [10.0 - start.x, 6.0, 0.0],
                ))),
                Some(gap()),
                Some(real(0.0)),
                None,
            )
            .unwrap();
        other_features.add(input).unwrap();
        assert_eq!(timeline.bodies().len(), other.bodies().len());
        for (a, b) in timeline.bodies().iter().zip(other.bodies().iter()) {
            assert!((a.flat_area() - b.flat_area()).abs() < 1e-9);
        }
        // Definition edits: vertex → edge gives offset 0, edge → vertex drops it.
        let timeline = crate::testing::plate();
        let mut features = RipFeatures::with_timeline(&timeline);
        let feature = features.add(vertex_vertex_input(&timeline)).unwrap();
        feature.timeline_object().roll_to(true);
        let origin = crate::testing::vertex(&timeline, [0.0, 0.0, 0.0]);
        let far = crate::testing::far_bottom_edge(&timeline);
        assert!(
            feature
                .definition()
                .set_point_two_entity(RipPointEntity::Edge(far))
                .unwrap()
        );
        assert_eq!(
            held(feature.definition().point_two_offset()),
            Some(real(0.0))
        );
        assert!(
            feature
                .definition()
                .set_point_two_entity(RipPointEntity::Vertex(crate::testing::vertex(
                    &timeline,
                    [10.0, 6.0, 0.0]
                )))
                .unwrap()
        );
        assert!(feature.definition().point_two_offset().is_none());
        assert_eq!(
            feature.definition().point_one_entity().unwrap(),
            RipPointEntity::Vertex(origin)
        );
    }

    #[test]
    fn member_access_follows_the_active_definition() {
        // An along-edge rip redefined as a face rip no longer exposes its gap; a
        // between-points rip redefined as along-edge no longer exposes its offsets.
        let timeline = crate::testing::flanged_plate();
        let bend = crate::testing::faces_of(&timeline, FaceKind::BendInner)[0];
        let mut features = RipFeatures::with_timeline(&timeline);
        let feature = features.add(along_edge_input(&timeline)).unwrap();
        feature.timeline_object().roll_to(true);
        assert!(feature.set_by_face(Some(bend)).unwrap());
        assert_eq!(feature.definition().gap_distance(), None);
        timeline.move_to_end();
        assert!(feature.timeline_object().compute_error().is_none());

        let timeline = crate::testing::flanged_plate();
        let mut features = RipFeatures::with_timeline(&timeline);
        let (near, _) = plate_edges(&timeline);
        let right = crate::testing::edge(&timeline, [10.0, 0.0, 0.0], [10.0, 6.0, 0.0]);
        let mut input = features.create_rip_feature_input();
        input
            .set_between_points(
                Some(RipPointEntity::Edge(near)),
                Some(RipPointEntity::Edge(right)),
                Some(gap()),
                Some(real(1.0)),
                Some(real(2.0)),
            )
            .unwrap();
        let feature = features.add(input).unwrap();
        feature.timeline_object().roll_to(true);
        assert_eq!(
            held(feature.definition().point_one_offset()),
            Some(real(1.0))
        );
        feature
            .redefine_to_along_edge(Some(bend_edge(&timeline)), Some(gap()))
            .unwrap();
        assert_eq!(feature.definition().point_one_offset(), None);
        assert_eq!(feature.definition().point_two_offset(), None);
        assert_eq!(held(feature.definition().gap_distance()), Some(gap()));
        // The edit is seen through the collection's handle too.
        assert_eq!(
            features.item(0).unwrap().definition_type(),
            RipFeatureDefinitionTypes::AlongEdge
        );
    }

    #[test]
    fn definition_setters_need_the_roll_back() {
        let timeline = crate::testing::flanged_plate();
        let edge = bend_edge(&timeline);
        let other = crate::testing::edge(&timeline, [10.0, 6.25, -0.25], [0.0, 6.25, -0.25]);
        let mut features = RipFeatures::with_timeline(&timeline);
        let feature = features.add(along_edge_input(&timeline)).unwrap();
        let err = feature.definition().set_rip_edge(other).unwrap_err();
        assert_eq!(err.message(), CANNOT_BE_EDITED_MSG);
        assert_eq!(feature.definition().rip_edge().unwrap(), edge);
        feature.timeline_object().roll_to(true);
        assert!(feature.definition().set_rip_edge(other).unwrap());
        assert_eq!(feature.definition().rip_edge().unwrap(), other);
    }

    #[test]
    fn the_set_calls_check_their_entities_against_the_design() {
        let timeline = crate::testing::flanged_plate();
        let features = RipFeatures::with_timeline(&timeline);
        let mut input = features.create_rip_feature_input();
        // A side face is no face of the sheet's top or bottom; a face of no body of the
        // design is an internal failure (code 2). Nothing is stored.
        let side = crate::testing::faces_of(&timeline, FaceKind::Side)[0];
        let err = input.set_by_face(Some(side)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), FACE_NOT_TOP_MSG);
        let err = input
            .set_by_face(Some(crate::testing::loose_face(0)))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert_eq!(input.rip_type(), RipFeatureDefinitionTypes::Undefined);
        // A thickness edge lies between two side faces.
        let thickness = crate::testing::edge(&timeline, [10.0, 0.0, 0.0], [10.0, 0.0, 0.25]);
        let err = input
            .set_along_edge(Some(thickness), Some(gap()))
            .unwrap_err();
        assert_eq!(err.message(), EDGE_NOT_BETWEEN_TOP_FACES_MSG);
        // The edge where the plate meets the bend has no side face: no rip endpoint.
        let tangent = bend_edge(&timeline);
        let (near, _) = plate_edges(&timeline);
        let err = input
            .set_between_points(
                Some(RipPointEntity::Edge(tangent)),
                Some(RipPointEntity::Edge(near)),
                Some(gap()),
                None,
                None,
            )
            .unwrap_err();
        assert_eq!(err.message(), POINT_ONE_NOT_ON_OUTLINE_MSG);
        // The slots were written before the check failed.
        assert_eq!(input.rip_type(), RipFeatureDefinitionTypes::BetweenPoints);
        // Two vertices of one edge share it.
        let err = input
            .set_between_points(
                Some(RipPointEntity::Vertex(crate::testing::vertex(
                    &timeline,
                    [0.0, 0.0, 0.0],
                ))),
                Some(RipPointEntity::Vertex(crate::testing::vertex(
                    &timeline,
                    [10.0, 0.0, 0.0],
                ))),
                Some(gap()),
                None,
                None,
            )
            .unwrap_err();
        assert_eq!(err.message(), POINTS_SHARE_EDGE_MSG);
        // Points on two bodies.
        let timeline = Timeline::new();
        let (one, two) = crate::testing::join_pair(&timeline, 0.0);
        let features = RipFeatures::with_timeline(&timeline);
        let mut input = features.create_rip_feature_input();
        let err = input
            .set_between_points(
                Some(RipPointEntity::Edge(one)),
                Some(RipPointEntity::Edge(two)),
                Some(gap()),
                None,
                None,
            )
            .unwrap_err();
        assert_eq!(err.message(), POINTS_ON_TWO_BODIES_MSG);
    }

    #[test]
    fn the_endpoint_setters_need_a_between_points_rip() {
        let timeline = crate::testing::flanged_plate();
        let mut features = RipFeatures::with_timeline(&timeline);
        let feature = features.add(along_edge_input(&timeline)).unwrap();
        feature.timeline_object().roll_to(true);
        let (near, _) = plate_edges(&timeline);
        let err = feature
            .definition()
            .set_point_one_entity(RipPointEntity::Edge(near))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), NOT_A_BETWEEN_POINTS_RIP_MSG);
    }
}
