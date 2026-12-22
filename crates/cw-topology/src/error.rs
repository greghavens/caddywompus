//! The error type: construction-time reference failures and every structural
//! problem [`validity::check`](crate::validity::check) can report.
//!
//! Each structural problem carries the crate-owned diagnostic slug it maps
//! to, where one exists: a topology slug (`broken-coedge-structure`,
//! `misoriented-faces`, `closed-shell-with-boundary`,
//! `solid-without-closed-shell`, `face-loop-error`, the geometry slugs
//! `vertex-not-on-face`, `coedge-off-face`, `vertex-on-edge`,
//! `edge-without-geometry`, `cone-apex-missing`, `wire-without-coedges`), or
//! a B-Rep body definition
//! outcome code (33: a face has no loops, 41: an edge repeated on a face, 43:
//! a loop has no edges). [`TopologyError::spec_identifier`] gives the slug as
//! text. The slugs are the crate's own wording.

use std::fmt;

/// Which kind of entity an index refers to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EntityKind {
    /// A vertex.
    Vertex,
    /// An edge.
    Edge,
    /// A co-edge.
    CoEdge,
    /// A loop.
    Loop,
    /// A face.
    Face,
    /// A shell.
    Shell,
    /// A lump.
    Lump,
    /// A body.
    Body,
    /// A wire.
    Wire,
}

impl EntityKind {
    /// The lowercase name used in messages ("vertex", "edge", ...).
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Vertex => "vertex",
            Self::Edge => "edge",
            Self::CoEdge => "co-edge",
            Self::Loop => "loop",
            Self::Face => "face",
            Self::Shell => "shell",
            Self::Lump => "lump",
            Self::Body => "body",
            Self::Wire => "wire",
        }
    }
}

impl fmt::Display for EntityKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// Why the loops of a face do not bound a valid region.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FaceLoopProblem {
    /// A loop classifies as an outer loop while one or more loops separate
    /// the periodic face: the face cannot have both.
    OuterWithSeparation,
    /// More than one loop classifies as an outer loop: a hole wound the
    /// same way as its outer loop is a second outer loop.
    TooManyOuterLoops,
    /// A hole (or an unclassifiable loop) is not inside the face's outer
    /// loop.
    HoleOutsideOuter,
    /// Two holes are not each on the material side of the other: they
    /// overlap or one is nested in the other.
    HolesNotDisjoint,
    /// The two loops separating a periodic face do not each contain the
    /// other, or a hole is not inside both of them.
    SeparationContainment,
    /// More than two loops separate the periodic face.
    TooManySeparationLoops,
    /// Every loop of the face is a hole, which only a closed surface (a
    /// sphere or a torus) can carry.
    AllHoles,
    /// Two loops of the face share a vertex.
    SharedVertex,
    /// A loop has no co-edges, or co-edges that do not resolve.
    BrokenLoop,
    /// Every loop of a planar face is unclassifiable: the face has no
    /// outer boundary.
    NoOuterBoundary,
    /// Two edges each used twice in one loop join the same vertices: a
    /// slit doubled on a face closed in neither direction.
    SlitEdges,
    /// The co-edges ending at a vertex turn through sectors that overlap, or
    /// whose total exceeds a full turn: the boundary touches or crosses
    /// itself there.
    SectorOverlap,
    /// A co-edge is followed by another use of the same edge: the boundary
    /// doubles back on itself.
    DoublesBack,
    /// A loop of one curve-less co-edge sits on the boundary of another
    /// loop.
    PointLoopOnLoop,
}

/// How a loop's co-edge chain breaks, walking forward from its first
/// co-edge or back from where the forward walk ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ChainBreak {
    /// A co-edge has no next co-edge.
    NextOpen,
    /// A co-edge (not the first) is its own next co-edge.
    NextInconsistent,
    /// A co-edge has no previous co-edge.
    PreviousOpen,
    /// A co-edge is its own previous co-edge.
    PreviousInconsistent,
}

impl FaceLoopProblem {
    /// A short description of the problem.
    #[must_use]
    pub fn description(self) -> &'static str {
        match self {
            Self::OuterWithSeparation => "an outer loop beside separating loops",
            Self::TooManyOuterLoops => "more than one outer loop",
            Self::HoleOutsideOuter => "a hole is not inside the outer loop",
            Self::HolesNotDisjoint => "two holes overlap or nest",
            Self::SeparationContainment => "the separating loops do not enclose the face",
            Self::TooManySeparationLoops => "more than two separating loops",
            Self::AllHoles => "every loop is a hole on an open surface",
            Self::SharedVertex => "two loops share a vertex",
            Self::BrokenLoop => "a loop has no co-edges",
            Self::NoOuterBoundary => "no loop bounds the planar face",
            Self::SlitEdges => "two slit edges join the same vertices",
            Self::SectorOverlap => "the boundary overlaps itself at a vertex",
            Self::DoublesBack => "the boundary doubles back along an edge",
            Self::PointLoopOnLoop => "a point loop lies on another loop",
        }
    }
}

impl fmt::Display for FaceLoopProblem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.description())
    }
}

/// Anything wrong with a topology, at construction or at validation.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum TopologyError {
    /// A construction reference points at an entity that does not exist (an
    /// invalid argument to a constructor).
    MissingReference {
        /// The kind of the missing entity.
        kind: EntityKind,
        /// Its raw index.
        index: u32,
    },
    /// Co-edge structure that is not a valid solid model: a dangling
    /// reference, or a loop whose co-edges do not chain vertex to vertex.
    /// Crate-owned slug `broken-coedge-structure`. The index is the offending
    /// co-edge, loop or face.
    BrokenCoedgeStructure {
        /// Raw index of the offending entity.
        index: u32,
    },
    /// The co-edges around an edge are out of order: on single-sided faces
    /// the co-edges met in turn around the edge must alternate in direction
    /// (two uses run opposite ways, a seam's two uses are opposed, and a
    /// non-manifold edge needs an even number of uses alternating around
    /// it). Crate-owned slug `misoriented-faces`. The index is the edge.
    MisorientedFaces {
        /// Raw index of the edge.
        index: u32,
    },
    /// A shell marked closed has a boundary edge (an edge with a single
    /// co-edge reachable from its faces). Crate-owned slug
    /// `closed-shell-with-boundary`.
    ClosedShellWithBoundary {
        /// Raw index of the shell.
        index: u32,
    },
    /// The faces of a shell do not form one connected sheet: a face is not
    /// reachable from the rest of the shell across the shell's own edges.
    /// Crate-owned slug `shell-not-connected`.
    ShellNotConnected {
        /// Raw index of the shell.
        index: u32,
    },
    /// A body claimed solid has no closed shell. Crate-owned slug
    /// `solid-without-closed-shell`.
    SolidWithoutClosedShell {
        /// Raw index of the body.
        index: u32,
    },
    /// A face that has no loops on a surface other than a sphere or a torus
    /// (B-Rep body definition outcome code 33). A full sphere or torus face
    /// has no loops and is valid.
    FaceWithoutLoops {
        /// Raw index of the face.
        index: u32,
    },
    /// A loop that has no edges (B-Rep body definition outcome code 43).
    LoopWithoutEdges {
        /// Raw index of the loop.
        index: u32,
    },
    /// A vertex farther from the ends of its edges' curves, or from the
    /// surfaces of its faces, than the modelling resolution
    /// ([`validity::RESOLUTION`](crate::validity::RESOLUTION)): its tolerance
    /// is too small for its neighbours. Crate-owned slug
    /// `vertex-tolerance-too-small`.
    VertexToleranceTooSmall {
        /// Raw index of the vertex.
        vertex: u32,
    },
    /// Two vertices of the body's edges closer than the modelling
    /// resolution. Crate-owned slug `duplicate-vertices`.
    DuplicateVertices {
        /// Raw index of the first vertex.
        first: u32,
        /// Raw index of the second vertex.
        second: u32,
    },
    /// A lump without shells. Crate-owned slug `lump-without-shells`.
    LumpWithoutShells {
        /// Raw index of the lump.
        index: u32,
    },
    /// A shell with neither a face nor a wire. Crate-owned slug
    /// `empty-shell`.
    EmptyShell {
        /// Raw index of the shell.
        index: u32,
    },
    /// A body holding both faces and wires. Crate-owned slug
    /// `body-with-faces-and-wires`.
    BodyWithFacesAndWires {
        /// Raw index of the body.
        index: u32,
    },
    /// A planar face, none of whose loops is an outer loop, encloses no area
    /// (under the square of the modelling resolution). Crate-owned slug
    /// `face-zero-area`.
    FaceZeroArea {
        /// Raw index of the face.
        face: u32,
    },
    /// A planar face, none of whose loops is an outer loop, encloses a
    /// negative area. Crate-owned slug `face-negative-area`.
    FaceNegativeArea {
        /// Raw index of the face.
        face: u32,
    },
    /// A loop of a torus face from which no step into the face lands inside
    /// the face: the loop runs the wrong way round. Crate-owned slug
    /// `torus-loop-orientation`.
    TorusLoopOrientation {
        /// Raw index of the loop.
        index: u32,
    },
    /// A degenerate edge (one without a curve) whose two ends are different
    /// vertices. Crate-owned slug `edge-without-geometry`.
    EdgeWithoutGeometry {
        /// Raw index of the edge.
        index: u32,
    },
    /// A vertex at the start or end of a loop co-edge lies off the face's
    /// surface by more than the modelling resolution
    /// ([`validity::RESOLUTION`](crate::validity::RESOLUTION)). Crate-owned
    /// slug `vertex-not-on-face`.
    VertexNotOnFace {
        /// Raw index of the vertex.
        vertex: u32,
        /// Raw index of the face.
        face: u32,
    },
    /// The interior of a loop co-edge leaves the face's surface: of the 21
    /// evenly spaced samples of the edge curve, the farthest from the surface
    /// is more than the modelling resolution away. Crate-owned slug
    /// `coedge-off-face`.
    CoEdgeOffFace {
        /// Raw index of the co-edge.
        coedge: u32,
        /// Raw index of the face.
        face: u32,
        /// The largest sampled distance from the surface, in centimetres.
        distance: f64,
    },
    /// A vertex lies on the interior of an edge it does not bound (within
    /// the modelling resolution). Crate-owned slug `vertex-on-edge`.
    VertexOnEdge {
        /// Raw index of the vertex.
        vertex: u32,
        /// Raw index of the edge.
        edge: u32,
    },
    /// The loops of a face do not bound a valid region. Crate-owned slug
    /// `face-loop-error`.
    FaceLoopError {
        /// Raw index of the face.
        face: u32,
        /// What is wrong.
        problem: FaceLoopProblem,
    },
    /// A cone face whose region encloses the cone's apex without a
    /// degenerate edge or a loop vertex there. Crate-owned slug
    /// `cone-apex-missing`.
    ConeApexMissing {
        /// Raw index of the face.
        face: u32,
    },
    /// A loop's co-edge chain is open or points back at itself. Crate-owned
    /// slug `loop-chain-broken`.
    LoopChainBroken {
        /// Raw index of the loop.
        index: u32,
        /// How the chain breaks.
        problem: ChainBreak,
    },
    /// A degenerate torus face with no outer loop holding an apex of the
    /// torus strictly inside. Crate-owned slug `torus-apex-missing`.
    TorusApexMissing {
        /// Raw index of the face.
        face: u32,
    },
    /// A wire without co-edges. Crate-owned slug `wire-without-coedges`.
    WireWithoutCoedges {
        /// Raw index of the wire.
        index: u32,
    },
    /// An edge whose curve no product edge can carry: a polyline, or a curve
    /// with no bounded parameter range (an infinite line used over its whole
    /// range). Crate-owned slug `unsupported-edge-curve`. Degenerate edges
    /// have no curve and are exempt.
    UnsupportedEdgeCurve {
        /// Raw index of the edge.
        index: u32,
    },
    /// Two loops of a face that passed the loop rules do not each lie on
    /// the other's material side. Reported once per face. Crate-owned slug
    /// `face-loop-orientation`.
    FaceLoopOrientation {
        /// Raw index of the face.
        face: u32,
    },
    /// A loop of a planar face crosses or touches itself: two non-adjacent
    /// boundary segments intersect in the face plane (a bowtie, or a wire
    /// revisiting a vertex). No crate-owned slug.
    SelfIntersectingLoop {
        /// Raw index of the loop.
        index: u32,
    },
    /// Two inner loops (holes) of one planar face intersect or one is nested
    /// in the other: holes must be disjoint. No crate-owned slug.
    HolesIntersecting {
        /// Raw index of one hole.
        first: u32,
        /// Raw index of the other hole.
        second: u32,
    },
    /// A query on a body that is missing or has no lumps.
    MissingOrEmptyBody {
        /// Raw index of the body.
        index: u32,
    },
    /// A reference from one entity to an entity that does not exist, reported
    /// with both the referring entity and the bad reference (for example
    /// `"lump 0"` → `"body 7"`). Covers the edge end vertices and the whole
    /// hierarchy, which the constructors validate but stored parts may not.
    DanglingReference {
        /// The referring entity, e.g. `"lump 0"`.
        entity: String,
        /// The bad reference, e.g. `"body 7"`.
        reference: String,
    },
    /// A hierarchy reference that disagrees with the reverse reference: a
    /// child listed under a parent it does not name, a child listed twice
    /// under its parent, or a child that names an existing parent which does
    /// not list it.
    HierarchyMismatch {
        /// The referring entity, e.g. `"shell 0"`.
        entity: String,
        /// The disagreement, e.g. `"face 3 names shell 1"`.
        reference: String,
    },
    /// An arena grew past the capacity of `u32` entity ids: ids are `u32`
    /// indices into the arena collections, so a collection can hold at most
    /// `u32::MAX + 1` entries. A fallible entry point reports this instead of
    /// wrapping the index onto an existing entity (2³² onto 0) or panicking
    /// through the slot conversion.
    ArenaCapacityExceeded {
        /// The kind of entity whose collection overflowed.
        kind: EntityKind,
        /// The first collection slot that does not fit a `u32` entity id.
        slot: usize,
    },
}

impl TopologyError {
    /// The crate-owned diagnostic slug (or outcome code) this problem maps
    /// to, when it has one.
    #[must_use]
    pub fn spec_identifier(&self) -> Option<&'static str> {
        match self {
            Self::BrokenCoedgeStructure { .. } => Some("broken-coedge-structure"),
            Self::MisorientedFaces { .. } => Some("misoriented-faces"),
            Self::ClosedShellWithBoundary { .. } => Some("closed-shell-with-boundary"),
            Self::ShellNotConnected { .. } => Some("shell-not-connected"),
            Self::SolidWithoutClosedShell { .. } => Some("solid-without-closed-shell"),
            Self::EdgeWithoutGeometry { .. } => Some("edge-without-geometry"),
            Self::VertexNotOnFace { .. } => Some("vertex-not-on-face"),
            Self::CoEdgeOffFace { .. } => Some("coedge-off-face"),
            Self::VertexOnEdge { .. } => Some("vertex-on-edge"),
            Self::FaceLoopError { .. } => Some("face-loop-error"),
            Self::ConeApexMissing { .. } => Some("cone-apex-missing"),
            Self::WireWithoutCoedges { .. } => Some("wire-without-coedges"),
            Self::TorusApexMissing { .. } => Some("torus-apex-missing"),
            Self::LoopChainBroken { .. } => Some("loop-chain-broken"),
            Self::FaceLoopOrientation { .. } => Some("face-loop-orientation"),
            Self::FaceWithoutLoops { .. } => Some("face-without-loops"),
            Self::LoopWithoutEdges { .. } => Some("loop-without-edges"),
            Self::UnsupportedEdgeCurve { .. } => Some("unsupported-edge-curve"),
            Self::VertexToleranceTooSmall { .. } => Some("vertex-tolerance-too-small"),
            Self::DuplicateVertices { .. } => Some("duplicate-vertices"),
            Self::LumpWithoutShells { .. } => Some("lump-without-shells"),
            Self::EmptyShell { .. } => Some("empty-shell"),
            Self::BodyWithFacesAndWires { .. } => Some("body-with-faces-and-wires"),
            Self::FaceZeroArea { .. } => Some("face-zero-area"),
            Self::FaceNegativeArea { .. } => Some("face-negative-area"),
            Self::TorusLoopOrientation { .. } => Some("torus-loop-orientation"),
            Self::MissingReference { .. }
            | Self::MissingOrEmptyBody { .. }
            | Self::DanglingReference { .. }
            | Self::HierarchyMismatch { .. }
            | Self::SelfIntersectingLoop { .. }
            | Self::HolesIntersecting { .. }
            | Self::ArenaCapacityExceeded { .. } => None,
        }
    }
}

impl fmt::Display for TopologyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingReference { kind, index } => {
                write!(f, "missing {kind} {index}")
            }
            Self::BrokenCoedgeStructure { index } => {
                write!(f, "co-edge structure broken at entity {index}")
            }
            Self::MisorientedFaces { index } => {
                write!(f, "the co-edges around edge {index} are out of order")
            }
            Self::ClosedShellWithBoundary { index } => {
                write!(f, "shell {index} is marked closed but has a boundary edge")
            }
            Self::ShellNotConnected { index } => {
                write!(f, "shell {index} is not a connected sheet")
            }
            Self::SolidWithoutClosedShell { index } => {
                write!(f, "body {index} has no closed shell")
            }
            Self::FaceWithoutLoops { index } => {
                write!(f, "face {index} has no loops")
            }
            Self::LoopWithoutEdges { index } => {
                write!(f, "loop {index} has no edges")
            }
            Self::VertexToleranceTooSmall { vertex } => {
                write!(
                    f,
                    "vertex {vertex} lies off the ends of its edges or off its faces"
                )
            }
            Self::DuplicateVertices { first, second } => {
                write!(f, "vertices {first} and {second} coincide")
            }
            Self::LumpWithoutShells { index } => write!(f, "lump {index} has no shells"),
            Self::EmptyShell { index } => write!(f, "shell {index} has no faces or wires"),
            Self::BodyWithFacesAndWires { index } => {
                write!(f, "body {index} has both faces and wires")
            }
            Self::FaceZeroArea { face } => write!(f, "face {face} has zero area"),
            Self::FaceNegativeArea { face } => write!(f, "face {face} has negative area"),
            Self::TorusLoopOrientation { index } => {
                write!(f, "torus loop {index} runs the wrong way round")
            }
            Self::EdgeWithoutGeometry { index } => {
                write!(
                    f,
                    "edge {index} has no curve but two different end vertices"
                )
            }
            Self::VertexNotOnFace { vertex, face } => {
                write!(f, "vertex {vertex} is not on the surface of face {face}")
            }
            Self::CoEdgeOffFace {
                coedge,
                face,
                distance,
            } => {
                write!(
                    f,
                    "co-edge {coedge} leaves the surface of face {face} by {distance} cm"
                )
            }
            Self::VertexOnEdge { vertex, edge } => {
                write!(f, "vertex {vertex} lies on the interior of edge {edge}")
            }
            Self::FaceLoopError { face, problem } => {
                write!(f, "face {face}: {problem}")
            }
            Self::ConeApexMissing { face } => {
                write!(
                    f,
                    "cone face {face} encloses its apex without an apex edge or vertex"
                )
            }
            Self::LoopChainBroken { index, problem } => {
                write!(f, "loop {index}: co-edge chain broken ({problem:?})")
            }
            Self::TorusApexMissing { face } => {
                write!(f, "degenerate torus face {face} encloses an apex")
            }
            Self::WireWithoutCoedges { index } => {
                write!(f, "wire {index} has no co-edges")
            }
            Self::UnsupportedEdgeCurve { index } => {
                write!(f, "edge {index}: no edge can carry its curve")
            }
            Self::FaceLoopOrientation { face } => {
                write!(f, "face {face} has a loop on the wrong side of another")
            }
            Self::SelfIntersectingLoop { index } => {
                write!(f, "loop {index} crosses or touches itself")
            }
            Self::HolesIntersecting { first, second } => {
                write!(f, "holes {first} and {second} intersect")
            }
            Self::MissingOrEmptyBody { index } => {
                write!(f, "body {index} is missing or empty")
            }
            Self::DanglingReference { entity, reference } => {
                write!(f, "{entity} references missing {reference}")
            }
            Self::HierarchyMismatch { entity, reference } => {
                write!(f, "{entity}: {reference}")
            }
            Self::ArenaCapacityExceeded { kind, slot } => {
                write!(
                    f,
                    "the {kind} collection cannot hold slot {slot}: entity ids are u32 indices (max {} entries)",
                    u32::MAX as usize + 1
                )
            }
        }
    }
}

impl std::error::Error for TopologyError {}
