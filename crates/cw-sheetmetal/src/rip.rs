//! §9 Rip: the [`RipFeatures`] collection, the [`RipFeatureInput`] the factory
//! produces, the created [`RipFeature`] and its [`RipDefinition`].
//!
//! A rip removes a slit from the sheet-metal body: a whole face (`setByFace`), a
//! path along one edge with a gap width (`setAlongEdge`), or a cut between two
//! points, each point a vertex or an edge with an optional offset from the edge's
//! topological start (`setBetweenPoints`). The input has no getters (§9.2); the
//! type is Undefined until one of the `set*` methods is called (§9.1).
//!
//! Set-time checks (§9.2): the three setters reject null arguments in the order
//! below. The geometric
//! checks they also run (the face/edge must be a sheet-metal top face, an edge
//! must have exactly two faces, both between-points inputs must lie on the same
//! body and the same top face and not on the same edge) need real geometry and
//! are not evaluable standalone — they are documented at each setter and left
//! unmodeled (UNCERTAIN SM-35).
//!
//! Storage residue (§9.2, stored-slot semantics): each `setBetweenPoints` call
//! writes only the slots of the entity kinds it was given — the vertex branch
//! stores the vertex slot only, the edge branch stores the edge slot and the
//! matching offset **only when the offset is non-null** — and no slot is ever
//! cleared across calls. Calling the setter twice with different kinds for one
//! point therefore leaves both slots set, and `add` then raises
//! `AMBIGUOUS_FIRST_POINT_MSG` / `AMBIGUOUS_SECOND_POINT_MSG`.
//!
//! The `add` path dispatches on the stored type and re-checks the
//! stored entities in this order: type unset → "Rip type has not been
//! set."; face null → `INVALID_FACE_MSG`; edge null → `INVALID_EDGE_MSG`; gap null →
//! `INVALID_GAP_DISTANCE_MSG`; per between-points point, both slots null → "Invalid
//! first/second point" and both slots set → "Ambiguous first/second point".
//! The path-resolution and body checks along the way (shared-face path empty →
//! "The input points do not lie on same sheet metal top face." family, point
//! bodies differing → "Invalid target body") are geometric and unmodeled
//! (UNCERTAIN SM-35); a compute failure would surface as "Failed to create Rip: "
//! plus the status (code 3), and the standalone model has no compute.
//!
//! The feature-side redefine methods (§9.3) run this gate order: the
//! history-based gate ("This is currently supported just with history based
//! model", code 3), the edit gate (`CANNOT_BE_EDITED_MSG`, code 3), the
//! input retrieval (whose internal failure "InternalValidationError :
//! ripFeatureInput", code 2, is unrepresentable — the standalone feature always
//! carries its own input), then the nullable arguments are passed to the input
//! setter, whose checks throw here; a successful apply re-executes the feature.
//! The edit gate is the roll-back gate: the feature must be rolled back to.
//!
//! The definitions (§9.4) are modeled as one struct with typed getters that fail with
//! the "This rip feature is not an {along edge,between points,face} rip"
//! guard on another type (mirroring the hem definitions, UNCERTAIN SM-30 for
//! hems; the same reading applies here). The offset getters restate the §9.2
//! clamping rule: an out-of-range offset resolves to the corresponding vertex;
//! §22.1 measured that each offset getter is null precisely for its own vertex
//! endpoint. Whether switching an endpoint between vertex and edge creates or
//! deletes the offset parameter is unresolved (U-38, UNCERTAIN SM-34).
//!
//! Units: lengths (the gap, the offsets) in cm (§1.5).

use std::cell::{OnceCell, RefCell};
use std::rc::{Rc, Weak};

use crate::body::{EdgeRef, FaceRef, VertexRef};
use cw_features::ValueInput;
use cw_math::Point3;

use crate::enums::RipFeatureDefinitionTypes;
use crate::error::{SheetMetalError, failure};
use crate::geometry;
use crate::timeline::{BodySet, ComputeStep, Timeline, TimelineObject};
use crate::value::{api, evaluate};

/// §9.2: the null-face message of `setByFace`.
const INVALID_FACE_ARG_MSG: &str = "a face rip needs a face";
/// §9.2: the null-edge message of `setAlongEdge`.
const INVALID_EDGE_ARG_MSG: &str = "an along-edge rip needs an edge";
/// §9.2: the null-gap message of `setAlongEdge` and `setBetweenPoints`.
const INVALID_GAP_ARG_MSG: &str = "a rip needs a gap";
/// §9.2: the null-first-point message of `setBetweenPoints`.
const INVALID_POINT_ONE_ARG_MSG: &str = "a between-points rip needs its first point";
/// §9.2: the wrong-type messages of `setBetweenPoints`. The typed model cannot hold
/// a wrong-typed entity, so only the null-second-point path reaches the second
/// message (no dedicated null-second message is known — the second point is not
/// null-checked before use; UNCERTAIN SM-33).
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
/// §9.2: an edge endpoint needs its offset (the distance from the edge's topological
/// start); checked at `add` and on every redefinition (code 3).
const POINT_ONE_OFFSET_REQUIRED_MSG: &str =
    "a first point on an edge needs its offset along the edge";
const POINT_TWO_OFFSET_REQUIRED_MSG: &str =
    "a second point on an edge needs its offset along the edge";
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

/// §9.2: a between-points endpoint — a BRepVertex or a BRepEdge (`core::Base`
/// in the API). The typed model cannot hold any other entity type, so the
/// setter's "Invalid …Entity type" checks are reachable only through the modeled
/// null-second-point path (UNCERTAIN SM-33).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RipPointEntity {
    /// A BRepVertex endpoint.
    Vertex(VertexRef),
    /// A BRepEdge endpoint; the matching offset is the physical distance from
    /// the edge's topological start (§9.2).
    Edge(EdgeRef),
}

// ---------------------------------------------------------------------------
// §9.2 RipFeatureInput
// ---------------------------------------------------------------------------

/// [`RipFeatureInput`]: the input the factory `createRipFeatureInput()` produces
/// (§9.1/§9.2).
///
/// The input has no getters. The stored fields are per-kind slots: they are
/// written per setter call and **never cleared** across calls, which is what
/// makes the add path's "Ambiguous first/second point" checks reachable.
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
    /// Order: a null face throws `INVALID_FACE_ARG_MSG` (code 3); the
    /// internal face/body resolutions throw code-2 internal-validation errors
    /// (unrepresentable here); a face that is not a sheet-metal top face throws
    /// "Input face is not a sheet metal top face." (code 3) — geometric, not
    /// evaluable standalone (UNCERTAIN SM-35). On success the face is stored and
    /// the type becomes Face.
    pub fn set_by_face(&mut self, face: Option<FaceRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            let face = face.ok_or(SheetMetalError::BadApi(INVALID_FACE_ARG_MSG))?;
            self.face = Some(face);
            self.rip_type = RipFeatureDefinitionTypes::Face;
            Ok(true)
        })
    }

    /// `setAlongEdge(edge, gapDistance)` (§9.2): rips along the edge with the
    /// given gap width (a length).
    ///
    /// Order: a null edge throws `INVALID_EDGE_ARG_MSG` (code 3), a
    /// null gap throws `INVALID_GAP_ARG_MSG` (code 3); the edge must
    /// have exactly two faces and lie between two sheet-metal top faces
    /// (geometric literals `INVALID_EDGE_MSG` / "Input edge is not a between two
    /// sheet metal top faces.", not evaluable standalone — UNCERTAIN SM-35). On
    /// success the edge and gap are stored and the type becomes AlongEdge.
    pub fn set_along_edge(
        &mut self,
        edge: Option<EdgeRef>,
        gap: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
            let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
            self.edge = Some(edge);
            self.gap = Some(gap);
            self.rip_type = RipFeatureDefinitionTypes::AlongEdge;
            Ok(true)
        })
    }

    /// `setBetweenPoints(pointOneEntity, pointTwoEntity, gapDistance,
    /// pointOneOffset, pointTwoOffset)` (§9.2). Each point is a BRepVertex or a
    /// BRepEdge; when it is an edge, the matching offset **must** be given —
    /// the offset is the physical distance from the edge's topological start,
    /// and a negative offset or one longer than the edge snaps to the matching
    /// end vertex (the snap happens at compute; the stored value is not
    /// clamped — UNCERTAIN SM-34).
    ///
    /// Order: a null point one throws "Invalid pointOneEntity
    /// argument" (code 3), a null gap throws `INVALID_GAP_ARG_MSG`
    /// (code 3), then the entity-type checks ("Invalid pointOneEntity type" /
    /// `INVALID_POINT_TWO_TYPE_MSG`, code 3). Fusion has **no** dedicated null
    /// check for point two; the modeled
    /// rejection uses the second type message (UNCERTAIN SM-33).
    ///
    /// Storage residue: the vertex branch stores the vertex slot only; the edge
    /// branch stores the edge slot and the matching offset only when the offset
    /// is non-null. Slots are never cleared, so calling this twice with
    /// different kinds for one point leaves both slots set (the add path then
    /// raises "Ambiguous first/second point"). The geometric validation that
    /// runs before the type is stored (same body, same top face, not the same
    /// edge, point between a top face and a side face) is not evaluable
    /// standalone (UNCERTAIN SM-35).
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
            // Point two: Fusion has no dedicated null check; the modeled
            // rejection carries the second type message (UNCERTAIN SM-33).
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

    /// §9.2: an endpoint that resolves to an edge needs its offset (the resolver prefers
    /// the edge slot when both slots are set).
    fn check_edge_offsets(&self) -> Result<(), SheetMetalError> {
        if self.rip_type != RipFeatureDefinitionTypes::BetweenPoints {
            return Ok(());
        }
        if self.point_one_edge.is_some() && self.offset_one.is_none() {
            return Err(SheetMetalError::BadApi(POINT_ONE_OFFSET_REQUIRED_MSG));
        }
        if self.point_two_edge.is_some() && self.offset_two.is_none() {
            return Err(SheetMetalError::BadApi(POINT_TWO_OFFSET_REQUIRED_MSG));
        }
        Ok(())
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
}

impl RipRecord {
    /// The edit pattern of an existing rip: the history-based gate, the roll-back gate
    /// (§9.3 `CANNOT_BE_EDITED_MSG`), then `edit` on a candidate copy, which must
    /// leave every edge endpoint with its offset (§9.2) before it is written.
    fn edit<R>(
        record: &RefCell<Self>,
        edit: impl FnOnce(&mut RipData) -> Result<R, SheetMetalError>,
    ) -> Result<R, SheetMetalError> {
        {
            let current = record.borrow();
            if !current.history_based {
                return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
            }
            current.timeline.edit_gate(CANNOT_BE_EDITED_MSG)?;
        }
        let mut candidate = record.borrow().data.clone();
        let result = edit(&mut candidate)?;
        candidate.check_edge_offsets()?;
        record.borrow_mut().data = candidate;
        Ok(result)
    }
}

/// The gap a rip uses when its gap is not a positive length (cm): such a gap is ignored.
const DEFAULT_GAP_CM: f64 = 1.0;

/// The model point an endpoint names: a vertex's point, or the point `offset` along an
/// edge from its start, an offset outside the edge snapping to the nearer end.
fn endpoint_point(
    bodies: &BodySet,
    edge: Option<EdgeRef>,
    vertex: Option<VertexRef>,
    offset: Option<&ValueInput>,
) -> Result<Point3, SheetMetalError> {
    let missing = || SheetMetalError::Compute(failure::RIP_MISSING_INPUTS);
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
            let offset = offset
                .and_then(|value| evaluate(value, "cm"))
                .ok_or_else(missing)?;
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
    fn compute(&self, bodies: &mut BodySet) -> Result<(), SheetMetalError> {
        let data = match self.record.get().and_then(Weak::upgrade) {
            Some(record) => record.borrow().data.clone(),
            None => self.initial.clone(),
        };
        let missing = || SheetMetalError::Compute(failure::RIP_MISSING_INPUTS);
        let gap = || -> Result<f64, SheetMetalError> {
            let gap = data
                .gap
                .as_ref()
                .and_then(|value| evaluate(value, "cm"))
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
                    data.point_one_edge,
                    data.point_one_vertex,
                    data.offset_one.as_ref(),
                )?;
                let b = endpoint_point(
                    bodies,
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
                        failure::RIP_BETWEEN_POINTS_NO_SHARED_FACE,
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
/// below fail with the "This rip feature is not an … rip" guard when the
/// feature is of another type (mirroring [`crate::hem::HemDefinition`]). The
/// stored slots follow the input's residue semantics — they are written per
/// edit and never cleared. The setters edit an existing feature: the gates of the
/// redefine methods apply (history-based, then the roll-back gate, code 3).
///
/// The `gapDistance` member exists on the along-edge and between-points
/// definitions (§9.4); the getter reads the stored value for those types and `None`
/// on a face feature — also after a redefinition to a face rip, whose stored gap slot
/// survives but is not the face definition's. The offset getters restate the clamping
/// rule of §9.2 and return `None` precisely when their own endpoint is a vertex (§22.1)
/// or the feature is not a between-points rip; the endpoint-switching questions are
/// U-38 (UNCERTAIN SM-34).
#[derive(Clone, Debug)]
pub struct RipDefinition {
    record: Rc<RefCell<RipRecord>>,
}

impl RipDefinition {
    fn data(&self) -> std::cell::Ref<'_, RipData> {
        std::cell::Ref::map(self.record.borrow(), |record| &record.data)
    }

    fn edit(&self, edit: impl FnOnce(&mut RipData)) -> Result<bool, SheetMetalError> {
        api(|| {
            RipRecord::edit(&self.record, |data| {
                edit(data);
                Ok(true)
            })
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
    /// The history-based or roll-back gate (code 3).
    pub fn set_rip_face(&self, face: FaceRef) -> Result<bool, SheetMetalError> {
        self.edit(|data| data.face = Some(face))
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
        self.edit(|data| data.edge = Some(edge))
    }

    /// `gapDistance` (§9.4): get — the stored value on an along-edge or between-points
    /// definition, `None` on a face definition (no message is known for the
    /// wrong-class read).
    #[must_use]
    pub fn gap_distance(&self) -> Option<ValueInput> {
        let data = self.data();
        match data.rip_type {
            RipFeatureDefinitionTypes::AlongEdge | RipFeatureDefinitionTypes::BetweenPoints => {
                data.gap.clone()
            }
            RipFeatureDefinitionTypes::Face | RipFeatureDefinitionTypes::Undefined => None,
        }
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

    /// `pointOneEntity(value)` (§9.4): set — writes the entity's own slot only
    /// (the vertex branch stores the vertex slot, the edge branch the edge
    /// slot); the other slot and the offsets are untouched. An edge endpoint left
    /// without an offset fails (§9.2) and nothing changes. Whether the definition edit
    /// creates/deletes the offset parameter is U-38 (UNCERTAIN SM-34).
    ///
    /// # Errors
    /// The redefine gates, or the missing-offset message (code 3).
    pub fn set_point_one_entity(&self, entity: RipPointEntity) -> Result<bool, SheetMetalError> {
        self.edit(|data| match entity {
            RipPointEntity::Vertex(vertex) => data.point_one_vertex = Some(vertex),
            RipPointEntity::Edge(edge) => data.point_one_edge = Some(edge),
        })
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
    /// The redefine gates, or the missing-offset message (code 3).
    pub fn set_point_two_entity(&self, entity: RipPointEntity) -> Result<bool, SheetMetalError> {
        self.edit(|data| match entity {
            RipPointEntity::Vertex(vertex) => data.point_two_vertex = Some(vertex),
            RipPointEntity::Edge(edge) => data.point_two_edge = Some(edge),
        })
    }

    /// `pointOneOffset` (§9.4): get — null when the feature is not a between-points rip
    /// or point one is a vertex (§22.1); the stored value otherwise (the §9.2 snap rule
    /// applies at compute; the stored value is not clamped — UNCERTAIN SM-34).
    #[must_use]
    pub fn point_one_offset(&self) -> Option<ValueInput> {
        let data = self.data();
        (data.rip_type == RipFeatureDefinitionTypes::BetweenPoints && data.point_one_edge.is_some())
            .then(|| data.offset_one.clone())
            .flatten()
    }

    /// `pointTwoOffset` (§9.4): get — null when the feature is not a between-points rip
    /// or point two is a vertex (§22.1).
    #[must_use]
    pub fn point_two_offset(&self) -> Option<ValueInput> {
        let data = self.data();
        (data.rip_type == RipFeatureDefinitionTypes::BetweenPoints && data.point_two_edge.is_some())
            .then(|| data.offset_two.clone())
            .flatten()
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
/// nullable arguments through the input setter's checks; the redefined rip must leave
/// every edge endpoint with its offset (§9.2). A failed call changes nothing. The
/// history-based state is stored (a modeling hook: every feature here sits in a
/// timeline). The input-retrieval failure ("InternalValidationError :
/// ripFeatureInput", code 2) is unrepresentable — the feature always carries its own
/// input.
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
            RipRecord::edit(&self.record, |data| {
                let face = face.ok_or(SheetMetalError::BadApi(INVALID_FACE_ARG_MSG))?;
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
            RipRecord::edit(&self.record, |data| {
                let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
                let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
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
            RipRecord::edit(&self.record, |data| {
                let point_one =
                    point_one.ok_or(SheetMetalError::BadApi(INVALID_POINT_ONE_ARG_MSG))?;
                let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
                let point_two =
                    point_two.ok_or(SheetMetalError::BadApi(INVALID_POINT_TWO_TYPE_MSG))?;
                match point_one {
                    RipPointEntity::Vertex(vertex) => data.point_one_vertex = Some(vertex),
                    RipPointEntity::Edge(edge) => {
                        data.point_one_edge = Some(edge);
                        if let Some(offset) = point_one_offset {
                            data.offset_one = Some(offset);
                        }
                    }
                }
                match point_two {
                    RipPointEntity::Vertex(vertex) => data.point_two_vertex = Some(vertex),
                    RipPointEntity::Edge(edge) => {
                        data.point_two_edge = Some(edge);
                        if let Some(offset) = point_two_offset {
                            data.offset_two = Some(offset);
                        }
                    }
                }
                data.gap = Some(gap);
                data.rip_type = RipFeatureDefinitionTypes::BetweenPoints;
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
    count: u32,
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
        RipFeatureInput::new()
    }

    /// `add(input)` (§9.1): creates the rip feature from the input.
    ///
    /// The collection's own null-input check (`INVALID_ARGUMENT_INPUT_MSG`, code 3)
    /// is unrepresentable — the typed API passes the input by value. The
    /// execute path runs first the unrepresentable context
    /// checks (target base feature, component/asset/asset-adapter resolution,
    /// the direct-modeling-mode refusal "Sheet metal operations unsupported in
    /// direct modeling mode"), then the type dispatch and the stored-entity
    /// checks in the order above, then (§9.2) an edge endpoint without its offset,
    /// then the geometric path/body checks (unmodeled, UNCERTAIN SM-35) and the
    /// compute (no compute standalone; a failure would surface as "Failed to
    /// create Rip: " plus the status, code 3). The feature goes into the timeline at
    /// the marker.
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
                    // The shared-face path check precedes the point checks; it is
                    // geometric and unmodeled (UNCERTAIN SM-35).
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
                    // The "point bodies differ" check ("Invalid target body") is
                    // geometric and unmodeled (UNCERTAIN SM-35).
                    input
                        .gap
                        .as_ref()
                        .ok_or(SheetMetalError::BadApi(INVALID_GAP_DISTANCE_MSG))?;
                }
            }
            let data = RipData::from_input(&input);
            data.check_edge_offsets()?;
            let step = Rc::new(RipStep {
                record: OnceCell::new(),
                initial: data.clone(),
            });
            let timeline = self.timeline.add_step(step.clone())?;
            self.count += 1;
            // Naming by the flange/hem convention (first plain, nth "Rip{n}") —
            // unmeasured for rips (UNCERTAIN SM-32).
            let name = if self.count <= 1 {
                "Rip".to_owned()
            } else {
                format!("Rip{}", self.count)
            };
            let record = Rc::new(RefCell::new(RipRecord {
                id: RipId::new(self.records.borrow().len() as u32),
                name,
                timeline,
                data,
                history_based: true,
            }));
            let _ = step.record.set(Rc::downgrade(&record));
            self.records.borrow_mut().push(Rc::clone(&record));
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
        // No dedicated null-point-two message is known; the modeled rejection
        // carries the second type message (UNCERTAIN SM-33).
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
            feature.definition().gap_distance(),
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
        assert_eq!(err.message(), failure::RIP_NOT_TANGENT_CONTINUOUS);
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
            feature.definition().point_one_offset(),
            Some(ValueInput::Real(1.0))
        );
        assert_eq!(
            feature.definition().point_two_offset(),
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
        let timeline = crate::testing::plate();
        let mut features = RipFeatures::with_timeline(&timeline);
        let mut input = RipFeatureInput::new();
        input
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
            .unwrap();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.message(), failure::RIP_BETWEEN_POINTS_NO_SHARED_FACE);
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
        assert_eq!(err.message(), failure::RIP_MISSING_INPUTS);
        assert_eq!(features.count(), 0);
    }

    #[test]
    fn residue_makes_add_ambiguous() {
        // §9.2 residue: the slots are never cleared, so switching one point
        // from a vertex to an edge leaves both slots set and the add path
        // raises the ambiguity message.
        let mut input = RipFeatureInput::new();
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Vertex(crate::testing::loose_vertex(1))),
                    Some(RipPointEntity::Vertex(crate::testing::loose_vertex(2))),
                    Some(gap()),
                    None,
                    None
                )
                .unwrap()
        );
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Edge(crate::testing::loose_edge(5))),
                    Some(RipPointEntity::Vertex(crate::testing::loose_vertex(3))),
                    Some(gap()),
                    Some(real(1.0)),
                    None
                )
                .unwrap()
        );
        let mut features = RipFeatures::new();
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
            feature.definition().point_one_offset(),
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
            feature.definition().point_one_offset(),
            Some(ValueInput::Real(1.5))
        );
        timeline.move_to_end();
        assert!(feature.timeline_object().compute_error().is_none());
        assert_eq!(timeline.bodies().len(), 2);
    }

    #[test]
    fn naming_is_modeled_by_convention() {
        // First plain, nth "Rip{n}"; a failed add takes no name.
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
        assert_eq!(first.name(), "Rip");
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
    fn edge_endpoints_need_their_offsets() {
        // §9.2: an edge endpoint needs its offset. A between-points rip with an edge
        // endpoint and no offset fails at add (code 3); a redefinition that leaves an
        // edge endpoint without one fails and changes nothing.
        let timeline = crate::testing::plate();
        let (near, far) = plate_edges(&timeline);
        let origin = crate::testing::vertex(&timeline, [0.0, 0.0, 0.0]);
        let corner = crate::testing::vertex(&timeline, [10.0, 6.0, 0.0]);
        let mut input = RipFeatureInput::new();
        input
            .set_between_points(
                Some(RipPointEntity::Edge(near)),
                Some(RipPointEntity::Vertex(corner)),
                Some(gap()),
                None,
                None,
            )
            .unwrap();
        let mut features = RipFeatures::with_timeline(&timeline);
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), POINT_ONE_OFFSET_REQUIRED_MSG);
        let mut input = RipFeatureInput::new();
        input
            .set_between_points(
                Some(RipPointEntity::Vertex(origin)),
                Some(RipPointEntity::Edge(far)),
                Some(gap()),
                None,
                None,
            )
            .unwrap();
        assert_eq!(
            features.add(input).unwrap_err().message(),
            POINT_TWO_OFFSET_REQUIRED_MSG
        );
        assert_eq!(features.count(), 0);
        // Redefinition.
        let feature = features.add(vertex_vertex_input(&timeline)).unwrap();
        feature.timeline_object().roll_to(true);
        let err = feature
            .redefine_to_between_points(
                Some(RipPointEntity::Vertex(origin)),
                Some(RipPointEntity::Edge(far)),
                Some(gap()),
                None,
                None,
            )
            .unwrap_err();
        assert_eq!(err.message(), POINT_TWO_OFFSET_REQUIRED_MSG);
        assert_eq!(
            feature.definition().point_two_entity().unwrap(),
            RipPointEntity::Vertex(corner)
        );
        let err = feature
            .definition()
            .set_point_one_entity(RipPointEntity::Edge(near))
            .unwrap_err();
        assert_eq!(err.message(), POINT_ONE_OFFSET_REQUIRED_MSG);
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
        let (near, far) = plate_edges(&timeline);
        let mut input = RipFeatureInput::new();
        input
            .set_between_points(
                Some(RipPointEntity::Edge(near)),
                Some(RipPointEntity::Edge(far)),
                Some(gap()),
                Some(real(1.0)),
                Some(real(2.0)),
            )
            .unwrap();
        let feature = features.add(input).unwrap();
        feature.timeline_object().roll_to(true);
        assert_eq!(feature.definition().point_one_offset(), Some(real(1.0)));
        feature
            .redefine_to_along_edge(Some(bend_edge(&timeline)), Some(gap()))
            .unwrap();
        assert_eq!(feature.definition().point_one_offset(), None);
        assert_eq!(feature.definition().point_two_offset(), None);
        assert_eq!(feature.definition().gap_distance(), Some(gap()));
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
}
