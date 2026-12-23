//! §9 Rip: the [`RipFeatures`] collection, the [`RipFeatureInput`] the factory
//! produces, the created [`RipFeature`] and its [`RipDefinition`].
//!
//! A rip removes a slit from the sheet-metal body: a whole face (`setByFace`), a
//! path along one edge with a gap width (`setAlongEdge`), or a cut between two
//! points, each point a vertex or an edge with an optional offset from the edge's
//! topological start (`setBetweenPoints`). The input has no getters (§9.2); the
//! type is Undefined until one of the `set*` methods is called (§9.1).
//!
//! Set-time checks (§9.2, verified literals `180b0c480`–`180b0cf10`): the three
//! setters reject null arguments in the verified order below. The geometric
//! checks they also run (the face/edge must be a sheet-metal top face, an edge
//! must have exactly two faces, both between-points inputs must lie on the same
//! body and the same top face and not on the same edge) need real geometry and
//! are not evaluable standalone — they are documented at each setter and left
//! unmodeled (UNCERTAIN SM-35).
//!
//! Storage residue (§9.2, raw field semantics): each `setBetweenPoints` call
//! writes only the slots of the entity kinds it was given — the vertex branch
//! stores the vertex slot only, the edge branch stores the edge slot and the
//! matching offset **only when the offset is non-null** — and no slot is ever
//! cleared across calls. Calling the setter twice with different kinds for one
//! point therefore leaves both slots set, and `add` then raises the verified
//! "Ambiguous first point" / "Ambiguous second point" (`18073ecb0` add path).
//!
//! The `add` path (`18073ecb0`) dispatches on the stored type and re-checks the
//! stored entities in the verified order: type unset → "Rip type has not been
//! set."; face null → "Invalid face"; edge null → "Invalid edge"; gap null →
//! "Invalid gap distance"; per between-points point, both slots null → "Invalid
//! first/second point" and both slots set → "Ambiguous first/second point".
//! The path-resolution and body checks along the way (shared-face path empty →
//! "The input points do not lie on same sheet metal top face." family, point
//! bodies differing → "Invalid target body") are geometric and unmodeled
//! (UNCERTAIN SM-35); a compute failure would surface as "Failed to create Rip: "
//! plus the status (code 3), and the standalone model has no compute.
//!
//! The feature-side redefine methods (§9.3) run the verified gate order: the
//! history-based gate ("This is currently supported just with history based
//! model", code 3), the edit gate ("The feature cannot be edited", code 3), the
//! input retrieval (whose internal failure "InternalValidationError :
//! ripFeatureInput", code 2, is unrepresentable — the standalone feature always
//! carries its own input), then the nullable arguments are passed to the input
//! setter, whose checks throw here; a successful apply re-executes the feature.
//! None of the three states a roll-back requirement (U-1): they apply
//! immediately in this standalone model.
//!
//! The definitions (§9.4) are modeled as one struct with typed getters that throw
//! the verified "This rip feature is not an {along edge,between points,face} rip"
//! guard on another type (mirroring the hem definitions, UNCERTAIN SM-30 for
//! hems; the same reading applies here). The offset getters restate the §9.2
//! clamping rule: an out-of-range offset resolves to the corresponding vertex;
//! §22.1 measured that each offset getter is null precisely for its own vertex
//! endpoint. Whether switching an endpoint between vertex and edge creates or
//! deletes the offset parameter is unresolved (U-38, UNCERTAIN SM-34).
//!
//! Units: lengths (the gap, the offsets) in cm (§1.5).

use cw_features::ValueInput;
use cw_topology::{EdgeId, FaceId, VertexId};

use crate::enums::RipFeatureDefinitionTypes;
use crate::error::SheetMetalError;

/// §9.2: the null-face literal of `setByFace` (`180b0c...` line `0x96`).
const INVALID_FACE_ARG_MSG: &str = "Invalid face argument";
/// §9.2: the null-edge literal of `setAlongEdge` (`0xbd`).
const INVALID_EDGE_ARG_MSG: &str = "Invalid edge argument";
/// §9.2: the null-gap literal of `setAlongEdge` (`0xbe`) and `setBetweenPoints`
/// (`0xf2`).
const INVALID_GAP_ARG_MSG: &str = "Invalid gapDistance argument";
/// §9.2: the null-first-point literal of `setBetweenPoints` (`0xf0`).
const INVALID_POINT_ONE_ARG_MSG: &str = "Invalid pointOneEntity argument";
/// §9.2: the wrong-type literals of `setBetweenPoints` (`0x103` / `0x115`). The
/// typed model cannot hold a wrong-typed entity, so only the null-second-point
/// path reaches the second literal (no verified null-second literal exists —
/// the raw code dereferences it without a check; UNCERTAIN SM-33).
const INVALID_POINT_TWO_TYPE_MSG: &str = "Invalid pointTwoEntity type";
/// §9 add path: the unset-type literal (`18073ecb0` line `0x1b8`).
const RIP_TYPE_NOT_SET_MSG: &str = "Rip type has not been set.";
/// §9 add path null-entity literals (`0x146` face, `0x156` edge, `0x15f`/`0x1b1`
/// gap).
const INVALID_FACE_MSG: &str = "Invalid face";
const INVALID_EDGE_MSG: &str = "Invalid edge";
const INVALID_GAP_DISTANCE_MSG: &str = "Invalid gap distance";
/// §9 add path per-point literals: both slots null (`0x17c` first, `0x19c`
/// second), both slots set (`0x170` first, `0x190` second).
const INVALID_FIRST_POINT_MSG: &str = "Invalid first point";
const AMBIGUOUS_FIRST_POINT_MSG: &str = "Ambiguous first point";
const INVALID_SECOND_POINT_MSG: &str = "Invalid second point";
const AMBIGUOUS_SECOND_POINT_MSG: &str = "Ambiguous second point";
/// §9.3: the redefine gate literals (shared by all three methods: `0x85`/`0x9f`/
/// `0xbf` history, `0x86`/`0xa0`/`0xc0` edit).
const HISTORY_BASED_MSG: &str = "This is currently supported just with history based model";
const CANNOT_BE_EDITED_MSG: &str = "The feature cannot be edited";
/// §9.4: the per-type definition member guards (`180aeba00`, `180aee7a0`,
/// `180af8d10`).
const NOT_A_FACE_RIP_MSG: &str = "This rip feature is not a face rip";
const NOT_AN_ALONG_EDGE_RIP_MSG: &str = "This rip feature is not an along edge rip";
const NOT_A_BETWEEN_POINTS_RIP_MSG: &str = "This rip feature is not a between points rip";
/// §9.2 resolver: the both-slots-empty internal failure (`0x3e`, code 2).
const RESOLVER_FALSE_COND: &str = "false";
/// §9.1: the collection add's null-input literal (`180b0d...` line `0x5a`). The
/// typed API passes the input by value, so the null path is unrepresentable.
#[allow(dead_code)]
const INVALID_ARGUMENT_INPUT_MSG: &str = "Invalid argument input.";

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
    Vertex(VertexId),
    /// A BRepEdge endpoint; the matching offset is the physical distance from
    /// the edge's topological start (§9.2).
    Edge(EdgeId),
}

// ---------------------------------------------------------------------------
// §9.2 RipFeatureInput
// ---------------------------------------------------------------------------

/// [`RipFeatureInput`]: the input the factory `createRipFeatureInput()` produces
/// (§9.1/§9.2).
///
/// The input has no getters. The stored fields mirror the raw slots: they are
/// written per setter call and **never cleared** across calls, which is what
/// makes the add path's "Ambiguous first/second point" checks reachable.
#[derive(Clone, Debug)]
pub struct RipFeatureInput {
    rip_type: RipFeatureDefinitionTypes,
    face: Option<FaceId>,
    edge: Option<EdgeId>,
    gap: Option<ValueInput>,
    point_one_edge: Option<EdgeId>,
    point_one_vertex: Option<VertexId>,
    point_two_edge: Option<EdgeId>,
    point_two_vertex: Option<VertexId>,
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
    /// Verified order: a null face throws "Invalid face argument" (code 3); the
    /// internal face/body resolutions throw code-2 internal-validation errors
    /// (unrepresentable here); a face that is not a sheet-metal top face throws
    /// "Input face is not a sheet metal top face." (code 3) — geometric, not
    /// evaluable standalone (UNCERTAIN SM-35). On success the face is stored and
    /// the type becomes Face.
    pub fn set_by_face(&mut self, face: Option<FaceId>) -> Result<bool, SheetMetalError> {
        let face = face.ok_or(SheetMetalError::BadApi(INVALID_FACE_ARG_MSG))?;
        self.face = Some(face);
        self.rip_type = RipFeatureDefinitionTypes::Face;
        Ok(true)
    }

    /// `setAlongEdge(edge, gapDistance)` (§9.2): rips along the edge with the
    /// given gap width (a length).
    ///
    /// Verified order: a null edge throws "Invalid edge argument" (code 3), a
    /// null gap throws "Invalid gapDistance argument" (code 3); the edge must
    /// have exactly two faces and lie between two sheet-metal top faces
    /// (geometric literals "Invalid edge" / "Input edge is not a between two
    /// sheet metal top faces.", not evaluable standalone — UNCERTAIN SM-35). On
    /// success the edge and gap are stored and the type becomes AlongEdge.
    pub fn set_along_edge(
        &mut self,
        edge: Option<EdgeId>,
        gap: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
        let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
        self.edge = Some(edge);
        self.gap = Some(gap);
        self.rip_type = RipFeatureDefinitionTypes::AlongEdge;
        Ok(true)
    }

    /// `setBetweenPoints(pointOneEntity, pointTwoEntity, gapDistance,
    /// pointOneOffset, pointTwoOffset)` (§9.2). Each point is a BRepVertex or a
    /// BRepEdge; when it is an edge, the matching offset **must** be given —
    /// the offset is the physical distance from the edge's topological start,
    /// and a negative offset or one longer than the edge snaps to the matching
    /// end vertex (the snap happens at compute; the stored value is not
    /// clamped — UNCERTAIN SM-34).
    ///
    /// Verified order: a null point one throws "Invalid pointOneEntity
    /// argument" (code 3), a null gap throws "Invalid gapDistance argument"
    /// (code 3), then the entity-type checks ("Invalid pointOneEntity type" /
    /// "Invalid pointTwoEntity type", code 3). The raw code has **no** null
    /// check for point two — it dereferences the pointer directly, so a null
    /// point two crashes the raw host. The scripted binding's entity unwrap
    /// throws "could not get Object Argument." for a null or undefined
    /// argument first, so the script path never reaches the crash. The modeled
    /// rejection uses the second type literal — what the raw type check would
    /// throw for a pointer that is neither a vertex nor an edge.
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
        let point_one = point_one.ok_or(SheetMetalError::BadApi(INVALID_POINT_ONE_ARG_MSG))?;
        let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
        // Point two: the raw code dereferences without a null check; the modeled
        // rejection carries the second type literal (UNCERTAIN SM-33).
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
    }
}

// ---------------------------------------------------------------------------
// §9.4 RipDefinition
// ---------------------------------------------------------------------------

/// [`RipDefinition`]: the rip definition of a created feature (§9.4).
///
/// The three definition subclasses are modeled as one struct: the typed getters
/// below throw the verified "This rip feature is not an … rip" guard when the
/// feature is of another type (mirroring [`crate::hem::HemDefinition`]). The
/// stored slots mirror the input's raw residue semantics — they are written per
/// edit and never cleared.
///
/// The `gapDistance` member exists on the along-edge and between-points
/// definitions (§9.4); the modeled getter returns the stored value for those
/// types and `None` on a face feature (no verified throw literal exists for the
/// wrong-class read, and a face rip never stores a gap). The offset getters
/// restate the clamping rule of §9.2 and return `None` precisely when their own
/// endpoint is a vertex (§22.1); the endpoint-switching questions are U-38
/// (UNCERTAIN SM-34).
#[derive(Clone, Debug)]
pub struct RipDefinition {
    rip_type: RipFeatureDefinitionTypes,
    face: Option<FaceId>,
    edge: Option<EdgeId>,
    gap: Option<ValueInput>,
    point_one_edge: Option<EdgeId>,
    point_one_vertex: Option<VertexId>,
    point_two_edge: Option<EdgeId>,
    point_two_vertex: Option<VertexId>,
    offset_one: Option<ValueInput>,
    offset_two: Option<ValueInput>,
}

impl RipDefinition {
    /// Builds the definition a successful `add` creates from the input's stored
    /// slots.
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

    /// The definition kind.
    #[must_use]
    pub const fn definition_type(&self) -> RipFeatureDefinitionTypes {
        self.rip_type
    }

    /// The type gate shared by the typed members: the definition of another
    /// kind throws its verified literal.
    fn require_type(
        &self,
        expected: RipFeatureDefinitionTypes,
        msg: &'static str,
    ) -> Result<(), SheetMetalError> {
        (self.rip_type == expected)
            .then_some(())
            .ok_or(SheetMetalError::BadApi(msg))
    }

    /// `ripFace` (§9.4, FaceRipFeatureDefinition): get.
    pub fn rip_face(&self) -> Result<FaceId, SheetMetalError> {
        self.require_type(RipFeatureDefinitionTypes::Face, NOT_A_FACE_RIP_MSG)?;
        self.face.ok_or(SheetMetalError::BadApi(INVALID_FACE_MSG))
    }

    /// `ripFace(value)` (§9.4): set. The typed face cannot be null; the stored
    /// slot is written unconditionally (the raw setter's internal-error path is
    /// unrepresentable, mirroring the hem `hemEdge` setter).
    pub fn set_rip_face(&mut self, face: FaceId) -> bool {
        self.face = Some(face);
        true
    }

    /// `ripEdge` (§9.4, AlongEdgeRipFeatureDefinition): get.
    pub fn rip_edge(&self) -> Result<EdgeId, SheetMetalError> {
        self.require_type(
            RipFeatureDefinitionTypes::AlongEdge,
            NOT_AN_ALONG_EDGE_RIP_MSG,
        )?;
        self.edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_MSG))
    }

    /// `ripEdge(value)` (§9.4): set — written unconditionally, like
    /// [`RipDefinition::set_rip_face`].
    pub fn set_rip_edge(&mut self, edge: EdgeId) -> bool {
        self.edge = Some(edge);
        true
    }

    /// `gapDistance` (§9.4): get. The member exists on the along-edge and
    /// between-points definitions; the modeled getter returns the stored value
    /// for those kinds and `None` on a face feature (no verified throw literal
    /// for the wrong-class read).
    #[must_use]
    pub fn gap_distance(&self) -> Option<&ValueInput> {
        self.gap.as_ref()
    }

    /// The resolver reading of one endpoint: the edge slot wins when both slots
    /// are set (the raw resolver `18073fde0` prefers the edge), the vertex slot
    /// otherwise, and the code-2 "false" internal failure when both are empty
    /// (unreachable on a successfully created feature).
    fn resolve_point(
        &self,
        edge: Option<EdgeId>,
        vertex: Option<VertexId>,
    ) -> Result<RipPointEntity, SheetMetalError> {
        if let Some(edge) = edge {
            return Ok(RipPointEntity::Edge(edge));
        }
        if let Some(vertex) = vertex {
            return Ok(RipPointEntity::Vertex(vertex));
        }
        Err(SheetMetalError::InternalValidation(RESOLVER_FALSE_COND))
    }

    /// `pointOneEntity` (§9.4, BetweenPointsRipFeatureDefinition): get.
    pub fn point_one_entity(&self) -> Result<RipPointEntity, SheetMetalError> {
        self.require_type(
            RipFeatureDefinitionTypes::BetweenPoints,
            NOT_A_BETWEEN_POINTS_RIP_MSG,
        )?;
        self.resolve_point(self.point_one_edge, self.point_one_vertex)
    }

    /// `pointOneEntity(value)` (§9.4): set — writes the entity's own slot only
    /// (the vertex branch stores the vertex slot, the edge branch the edge
    /// slot); the other slot and the offsets are untouched. Whether the raw
    /// definition edit creates/deletes the offset parameter is U-38 (UNCERTAIN
    /// SM-34).
    pub fn set_point_one_entity(&mut self, entity: RipPointEntity) -> bool {
        match entity {
            RipPointEntity::Vertex(vertex) => self.point_one_vertex = Some(vertex),
            RipPointEntity::Edge(edge) => self.point_one_edge = Some(edge),
        }
        true
    }

    /// `pointTwoEntity` (§9.4): get.
    pub fn point_two_entity(&self) -> Result<RipPointEntity, SheetMetalError> {
        self.require_type(
            RipFeatureDefinitionTypes::BetweenPoints,
            NOT_A_BETWEEN_POINTS_RIP_MSG,
        )?;
        self.resolve_point(self.point_two_edge, self.point_two_vertex)
    }

    /// `pointTwoEntity(value)` (§9.4): set — like [`RipDefinition::set_point_one_entity`].
    pub fn set_point_two_entity(&mut self, entity: RipPointEntity) -> bool {
        match entity {
            RipPointEntity::Vertex(vertex) => self.point_two_vertex = Some(vertex),
            RipPointEntity::Edge(edge) => self.point_two_edge = Some(edge),
        }
        true
    }

    /// `pointOneOffset` (§9.4): get — null precisely when point one is a vertex
    /// (§22.1); the stored value otherwise (the §9.2 snap rule applies at
    /// compute; the stored value is not clamped — UNCERTAIN SM-34).
    #[must_use]
    pub fn point_one_offset(&self) -> Option<&ValueInput> {
        if self.point_one_edge.is_some() {
            self.offset_one.as_ref()
        } else {
            None
        }
    }

    /// `pointTwoOffset` (§9.4): get — null precisely when point two is a vertex
    /// (§22.1).
    #[must_use]
    pub fn point_two_offset(&self) -> Option<&ValueInput> {
        if self.point_two_edge.is_some() {
            self.offset_two.as_ref()
        } else {
            None
        }
    }
}

// ---------------------------------------------------------------------------
// §9.3 RipFeature
// ---------------------------------------------------------------------------

/// [`RipFeature`]: the created rip feature (§9.3).
///
/// The redefine methods run the verified gate order (history-based gate, edit
/// gate, input retrieval, then the nullable arguments through the input
/// setter's checks). The gate states are derived by Fusion from the timeline
/// and the edit context; the standalone model stores them so the gate order is
/// exercisable. The input-retrieval failure ("InternalValidationError :
/// ripFeatureInput", code 2) is unrepresentable — the feature always carries
/// its own input. None of the three redefine methods states a roll-back
/// requirement (U-1): they apply immediately here.
#[derive(Clone, Debug)]
pub struct RipFeature {
    id: RipId,
    name: String,
    definition: RipDefinition,
    history_based: bool,
    can_be_edited: bool,
}

impl RipFeature {
    /// The feature identity.
    #[must_use]
    pub const fn id(&self) -> RipId {
        self.id
    }

    /// The feature name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `definitionType` (§9.3): get.
    #[must_use]
    pub const fn definition_type(&self) -> RipFeatureDefinitionTypes {
        self.definition.rip_type
    }

    /// `definition` (§9.3): get — cast it to the matching subclass through the
    /// typed getters of [`RipDefinition`].
    #[must_use]
    pub const fn definition(&self) -> &RipDefinition {
        &self.definition
    }

    /// The mutable definition (the definition edits apply immediately in this
    /// standalone model).
    pub const fn definition_mut(&mut self) -> &mut RipDefinition {
        &mut self.definition
    }

    /// The history-based gate state (Fusion derives it from the feature's
    /// timeline membership; the standalone model stores it).
    #[must_use]
    pub const fn is_history_based(&self) -> bool {
        self.history_based
    }

    /// Sets the history-based gate state (modeling hook for the §9.3 gate
    /// order).
    pub const fn set_history_based(&mut self, history_based: bool) {
        self.history_based = history_based;
    }

    /// The edit gate state (Fusion's internal `canBeEdited`; the standalone
    /// model stores it).
    #[must_use]
    pub const fn can_be_edited(&self) -> bool {
        self.can_be_edited
    }

    /// Sets the edit gate state (modeling hook for the §9.3 gate order).
    pub const fn set_can_be_edited(&mut self, can_be_edited: bool) {
        self.can_be_edited = can_be_edited;
    }

    /// The verified redefine gate order shared by the three methods below
    /// (`0x85`/`0x9f`/`0xbf`, `0x86`/`0xa0`/`0xc0`).
    fn check_redefine_gates(&self) -> Result<(), SheetMetalError> {
        if !self.history_based {
            return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
        }
        if !self.can_be_edited {
            return Err(SheetMetalError::BadApi(CANNOT_BE_EDITED_MSG));
        }
        Ok(())
    }

    /// `setByFace(face)` (§9.3): redefines this feature as a face rip — it is
    /// named `setByFace`, not `redefineToFace`. The nullable argument reaches
    /// the input setter's checks (a null face throws "Invalid face argument");
    /// a successful apply re-executes the feature (no compute standalone).
    pub fn set_by_face(&mut self, face: Option<FaceId>) -> Result<bool, SheetMetalError> {
        self.check_redefine_gates()?;
        let face = face.ok_or(SheetMetalError::BadApi(INVALID_FACE_ARG_MSG))?;
        self.definition.face = Some(face);
        self.definition.rip_type = RipFeatureDefinitionTypes::Face;
        Ok(true)
    }

    /// `redefineToAlongEdge(edge, gapDistance)` (§9.3): same rules as the input
    /// method (§9.2). A failed call changes nothing.
    pub fn redefine_to_along_edge(
        &mut self,
        edge: Option<EdgeId>,
        gap: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        self.check_redefine_gates()?;
        let edge = edge.ok_or(SheetMetalError::BadApi(INVALID_EDGE_ARG_MSG))?;
        let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
        self.definition.edge = Some(edge);
        self.definition.gap = Some(gap);
        self.definition.rip_type = RipFeatureDefinitionTypes::AlongEdge;
        Ok(true)
    }

    /// `redefineToBetweenPoints(pointOneEntity, pointTwoEntity, gapDistance,
    /// pointOneOffset, pointTwoOffset)` (§9.3): same rules as the input method
    /// (§9.2), including the residue semantics — the applied branches write
    /// their own slots and never clear the others.
    pub fn redefine_to_between_points(
        &mut self,
        point_one: Option<RipPointEntity>,
        point_two: Option<RipPointEntity>,
        gap: Option<ValueInput>,
        point_one_offset: Option<ValueInput>,
        point_two_offset: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        self.check_redefine_gates()?;
        let point_one = point_one.ok_or(SheetMetalError::BadApi(INVALID_POINT_ONE_ARG_MSG))?;
        let gap = gap.ok_or(SheetMetalError::BadApi(INVALID_GAP_ARG_MSG))?;
        let point_two = point_two.ok_or(SheetMetalError::BadApi(INVALID_POINT_TWO_TYPE_MSG))?;
        match point_one {
            RipPointEntity::Vertex(vertex) => self.definition.point_one_vertex = Some(vertex),
            RipPointEntity::Edge(edge) => {
                self.definition.point_one_edge = Some(edge);
                if let Some(offset) = point_one_offset {
                    self.definition.offset_one = Some(offset);
                }
            }
        }
        match point_two {
            RipPointEntity::Vertex(vertex) => self.definition.point_two_vertex = Some(vertex),
            RipPointEntity::Edge(edge) => {
                self.definition.point_two_edge = Some(edge);
                if let Some(offset) = point_two_offset {
                    self.definition.offset_two = Some(offset);
                }
            }
        }
        self.definition.gap = Some(gap);
        self.definition.rip_type = RipFeatureDefinitionTypes::BetweenPoints;
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// §9.1 RipFeatures
// ---------------------------------------------------------------------------

/// [`RipFeatures`]: the rip collection of a component (§9.1).
#[derive(Clone, Debug, Default)]
pub struct RipFeatures {
    features: Vec<RipFeature>,
    count: u32,
}

impl RipFeatures {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§9.1).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.features.len()
    }

    /// `item` (§9.1): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&RipFeature> {
        self.features.get(index)
    }

    /// `itemByName` (§9.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&RipFeature> {
        self.features.iter().find(|feature| feature.name == name)
    }

    /// `createRipFeatureInput()` (§9.1): an empty input — its type is Undefined
    /// until one of the `set*` methods is called.
    #[must_use]
    pub fn create_rip_feature_input(&self) -> RipFeatureInput {
        RipFeatureInput::new()
    }

    /// `add(input)` (§9.1): creates the rip feature from the input.
    ///
    /// The collection's own null-input check ("Invalid argument input.", code 3)
    /// is unrepresentable — the typed API passes the input by value. The
    /// execute path (`18073ecb0`) runs first the unrepresentable context
    /// checks (target base feature, component/asset/asset-adapter resolution,
    /// the direct-modeling-mode refusal "Sheet metal operations unsupported in
    /// direct modeling mode"), then the type dispatch and the stored-entity
    /// checks in the verified order (UNCERTAIN: none — all literals verified),
    /// then the geometric path/body checks (unmodeled, UNCERTAIN SM-35) and the
    /// compute (no compute standalone; a failure would surface as "Failed to
    /// create Rip: " plus the status, code 3).
    pub fn add(&mut self, input: RipFeatureInput) -> Result<RipFeature, SheetMetalError> {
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
        self.count += 1;
        // Base name "Rip" verified (the rip constructor resolves it from the
        // FeatureSheetMetalRip string-table key); first plain, nth "Rip{n}"
        // per the per-metatype counter composition.
        let name = if self.count <= 1 {
            "Rip".to_owned()
        } else {
            format!("Rip{}", self.count)
        };
        let feature = RipFeature {
            id: RipId::new(self.features.len() as u32),
            name,
            definition: RipDefinition::from_input(&input),
            history_based: true,
            can_be_edited: true,
        };
        self.features.push(feature.clone());
        Ok(feature)
    }
}

// ---------------------------------------------------------------------------
// Tests: settled behaviors (§9.1/§9.2 setter literals and order, residue
// semantics, §9.3 redefine gates, §9.4 definition guards)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::FeatureErrorCode;

    fn real(value: f64) -> ValueInput {
        ValueInput::Real(value)
    }

    fn gap() -> ValueInput {
        real(0.2)
    }

    fn along_edge_input() -> RipFeatureInput {
        let mut input = RipFeatureInput::new();
        assert!(
            input
                .set_along_edge(Some(EdgeId::new(3)), Some(gap()))
                .unwrap()
        );
        input
    }

    fn vertex_vertex_input() -> RipFeatureInput {
        let mut input = RipFeatureInput::new();
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Vertex(VertexId::new(1))),
                    Some(RipPointEntity::Vertex(VertexId::new(2))),
                    Some(gap()),
                    None,
                    None
                )
                .unwrap()
        );
        input
    }

    #[test]
    fn undefined_type_fails_add() {
        // §9.1: an input whose type is still Undefined fails add with the
        // verified add-path literal (code 3).
        let mut features = RipFeatures::new();
        let err = features
            .add(features.create_rip_feature_input())
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Rip type has not been set.");
    }

    #[test]
    fn setter_null_literals_and_order() {
        // §9.2 verified literals, in the verified order.
        let mut input = RipFeatureInput::new();
        let err = input.set_by_face(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Invalid face argument");

        let err = input.set_along_edge(None, Some(gap())).unwrap_err();
        assert_eq!(err.message(), "Invalid edge argument");
        let err = input
            .set_along_edge(Some(EdgeId::new(3)), None)
            .unwrap_err();
        assert_eq!(err.message(), "Invalid gapDistance argument");

        let err = input
            .set_between_points(
                None,
                Some(RipPointEntity::Vertex(VertexId::new(2))),
                Some(gap()),
                None,
                None,
            )
            .unwrap_err();
        assert_eq!(err.message(), "Invalid pointOneEntity argument");
        let err = input
            .set_between_points(
                Some(RipPointEntity::Vertex(VertexId::new(1))),
                Some(RipPointEntity::Vertex(VertexId::new(2))),
                None,
                None,
                None,
            )
            .unwrap_err();
        assert_eq!(err.message(), "Invalid gapDistance argument");
        // No verified null-point-two literal exists; the modeled rejection
        // carries the second type literal (UNCERTAIN SM-33).
        let err = input
            .set_between_points(
                Some(RipPointEntity::Vertex(VertexId::new(1))),
                None,
                Some(gap()),
                None,
                None,
            )
            .unwrap_err();
        assert_eq!(err.message(), "Invalid pointTwoEntity type");
    }

    #[test]
    fn along_edge_flow_and_definition_guards() {
        let mut features = RipFeatures::new();
        let feature = features.add(along_edge_input()).unwrap();
        assert_eq!(
            feature.definition_type(),
            RipFeatureDefinitionTypes::AlongEdge
        );
        assert_eq!(feature.definition().rip_edge().unwrap(), EdgeId::new(3));
        assert_eq!(
            feature.definition().gap_distance(),
            Some(&ValueInput::Real(0.2))
        );
        // Wrong-type guards (verified literals).
        let err = feature.definition().rip_face().unwrap_err();
        assert_eq!(err.message(), "This rip feature is not a face rip");
        let err = feature.definition().point_one_entity().unwrap_err();
        assert_eq!(
            err.message(),
            "This rip feature is not a between points rip"
        );
    }

    #[test]
    fn face_flow() {
        let mut features = RipFeatures::new();
        let mut input = RipFeatureInput::new();
        assert!(input.set_by_face(Some(FaceId::new(9))).unwrap());
        let feature = features.add(input).unwrap();
        assert_eq!(feature.definition_type(), RipFeatureDefinitionTypes::Face);
        assert_eq!(feature.definition().rip_face().unwrap(), FaceId::new(9));
        // A face rip never stores a gap; the modeled getter returns None
        // (no verified throw literal for the wrong-class read).
        assert_eq!(feature.definition().gap_distance(), None);
    }

    #[test]
    fn between_points_flow_and_offset_getters() {
        let mut features = RipFeatures::new();
        // Vertex-vertex: each offset getter is null precisely for its own
        // vertex endpoint (§22.1).
        let feature = features.add(vertex_vertex_input()).unwrap();
        assert_eq!(
            feature.definition().point_one_entity().unwrap(),
            RipPointEntity::Vertex(VertexId::new(1))
        );
        assert_eq!(feature.definition().point_one_offset(), None);
        assert_eq!(feature.definition().point_two_offset(), None);

        // Edge endpoints with offsets.
        let mut input = RipFeatureInput::new();
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Edge(EdgeId::new(5))),
                    Some(RipPointEntity::Edge(EdgeId::new(6))),
                    Some(gap()),
                    Some(real(1.0)),
                    Some(real(2.0))
                )
                .unwrap()
        );
        let feature = features.add(input).unwrap();
        assert_eq!(
            feature.definition().point_one_entity().unwrap(),
            RipPointEntity::Edge(EdgeId::new(5))
        );
        assert_eq!(
            feature.definition().point_one_offset(),
            Some(&ValueInput::Real(1.0))
        );
        assert_eq!(
            feature.definition().point_two_offset(),
            Some(&ValueInput::Real(2.0))
        );
    }

    #[test]
    fn residue_makes_add_ambiguous() {
        // §9.2 residue: the slots are never cleared, so switching one point
        // from a vertex to an edge leaves both slots set and the add path
        // raises the verified ambiguity literal.
        let mut input = RipFeatureInput::new();
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Vertex(VertexId::new(1))),
                    Some(RipPointEntity::Vertex(VertexId::new(2))),
                    Some(gap()),
                    None,
                    None
                )
                .unwrap()
        );
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Edge(EdgeId::new(5))),
                    Some(RipPointEntity::Vertex(VertexId::new(3))),
                    Some(gap()),
                    Some(real(1.0)),
                    None
                )
                .unwrap()
        );
        let mut features = RipFeatures::new();
        let err = features.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "Ambiguous first point");
    }

    #[test]
    fn offset_residue_edge_then_edge_null_keeps_offset() {
        // The offset is stored only when non-null: an edge endpoint whose
        // second call passes a null offset keeps the first call's offset.
        let mut input = RipFeatureInput::new();
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Edge(EdgeId::new(5))),
                    Some(RipPointEntity::Vertex(VertexId::new(2))),
                    Some(gap()),
                    Some(real(1.0)),
                    None
                )
                .unwrap()
        );
        assert!(
            input
                .set_between_points(
                    Some(RipPointEntity::Edge(EdgeId::new(5))),
                    Some(RipPointEntity::Vertex(VertexId::new(2))),
                    Some(gap()),
                    None,
                    None
                )
                .unwrap()
        );
        let mut features = RipFeatures::new();
        let feature = features.add(input).unwrap();
        assert_eq!(
            feature.definition().point_one_offset(),
            Some(&ValueInput::Real(1.0))
        );
    }

    #[test]
    fn redefine_gate_order() {
        // §9.3 verified gate literals: history gate first, then the edit gate.
        let mut features = RipFeatures::new();
        let mut feature = features.add(along_edge_input()).unwrap();
        feature.set_history_based(false);
        let err = feature.set_by_face(Some(FaceId::new(9))).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            err.message(),
            "This is currently supported just with history based model"
        );
        feature.set_history_based(true);
        feature.set_can_be_edited(false);
        let err = feature
            .redefine_to_along_edge(Some(EdgeId::new(4)), Some(gap()))
            .unwrap_err();
        assert_eq!(err.message(), "The feature cannot be edited");
        feature.set_can_be_edited(true);
        assert!(
            feature
                .redefine_to_along_edge(Some(EdgeId::new(4)), Some(gap()))
                .unwrap()
        );
        assert_eq!(
            feature.definition_type(),
            RipFeatureDefinitionTypes::AlongEdge
        );
        assert_eq!(feature.definition().rip_edge().unwrap(), EdgeId::new(4));
    }

    #[test]
    fn feature_redefine_residue_and_resolver_preference() {
        // §9.3 redefine applies the same residue semantics; the resolver
        // reading prefers the edge slot when both are set (18073fde0).
        let mut features = RipFeatures::new();
        let mut feature = features.add(vertex_vertex_input()).unwrap();
        assert!(
            feature
                .redefine_to_between_points(
                    Some(RipPointEntity::Edge(EdgeId::new(7))),
                    Some(RipPointEntity::Vertex(VertexId::new(2))),
                    Some(gap()),
                    Some(real(1.5)),
                    None
                )
                .unwrap()
        );
        // The vertex slot was never cleared; the resolver prefers the edge.
        assert_eq!(
            feature.definition().point_one_entity().unwrap(),
            RipPointEntity::Edge(EdgeId::new(7))
        );
        assert_eq!(
            feature.definition().point_one_offset(),
            Some(&ValueInput::Real(1.5))
        );
    }

    #[test]
    fn naming_is_modeled_by_convention() {
        // Base name "Rip" verified; first plain, nth "Rip{n}" per the counter.
        let mut features = RipFeatures::new();
        let first = features.add(along_edge_input()).unwrap();
        assert_eq!(first.name(), "Rip");
        let second = features.add(along_edge_input()).unwrap();
        assert_eq!(second.name(), "Rip2");
        assert_eq!(features.count(), 2);
        assert!(features.item_by_name("Rip2").is_some());
        assert!(features.item_by_name("rip").is_none());
    }
}
