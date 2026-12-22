//! The error type: construction-time reference failures and every structural
//! problem [`validity::check`](crate::validity::check) can report.
//!
//! Each structural problem carries the crate-owned diagnostic slug it maps
//! to, where one exists: a topology slug (`broken-coedge-structure`,
//! `misoriented-faces`, `edge-used-more-than-twice`,
//! `closed-shell-with-boundary`, `solid-without-closed-shell`), a degenerate
//! edge slug (`degenerate-edge-used-both-ways`), or a B-Rep body definition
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
        }
    }
}

impl fmt::Display for EntityKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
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
    /// Co-edge structure that is not a valid solid model: a dangling reference,
    /// an unused-edge situation, or a seam on a non-periodic surface.
    /// Crate-owned slug `broken-coedge-structure`. The index is the offending
    /// co-edge, edge or loop.
    BrokenCoedgeStructure {
        /// Raw index of the offending entity.
        index: u32,
    },
    /// Faces oriented inconsistently: two co-edges of a manifold edge inside a
    /// closed shell run the same way, or a seam's co-edges are not opposed.
    /// Crate-owned slug `misoriented-faces`. The index is the
    /// offending edge or co-edge.
    MisorientedFaces {
        /// Raw index of the offending entity.
        index: u32,
    },
    /// An edge used by more than two co-edges. Crate-owned slug
    /// `edge-used-more-than-twice`; the manifold counterpart is
    /// [`Topology::is_manifold`](crate::Topology::is_manifold), true when
    /// the body is manifold.
    EdgeUsedMoreThanTwice {
        /// Raw index of the edge.
        index: u32,
    },
    /// The co-edges incident to a vertex do not form one fan: two
    /// disconnected fans (faces meeting at the vertex without sharing an
    /// edge) or a branching fan. An ordinary manifold vertex has one cycle
    /// (interior) or one path (sheet boundary).
    BrokenVertexFan {
        /// Raw index of the vertex.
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
    /// A degenerate (zero-length) edge used from both sides: its co-edges run
    /// in both directions. Crate-owned slug `degenerate-edge-used-both-ways`.
    DegenerateEdgeUsedBothWays {
        /// Raw index of the edge.
        index: u32,
    },
    /// A face that has no loops (B-Rep body definition outcome code 33).
    FaceWithoutLoops {
        /// Raw index of the face.
        index: u32,
    },
    /// A loop that has no edges (B-Rep body definition outcome code 43).
    LoopWithoutEdges {
        /// Raw index of the loop.
        index: u32,
    },
    /// An edge repeated on one face through different loops (B-Rep body
    /// definition outcome code 41).
    RepeatedEdgeOnFace {
        /// Raw index of the face.
        face: u32,
        /// Raw index of the edge.
        edge: u32,
    },
    /// A degenerate edge that is not on the singular locus of an owning
    /// face's surface. Zero-length edges only occur at surface singularities
    /// (a sphere pole, a cone apex): the surface must have singularities,
    /// and the edge vertex must lie on their locus. Every owning face is
    /// checked, not just the first.
    DegenerateEdgeOnRegularSurface {
        /// Raw index of the edge.
        edge: u32,
        /// Raw index of the owning face.
        face: u32,
    },
    /// An edge whose curve is not valid bounded edge geometry, or whose curve
    /// ends disagree with the end vertices. Valid curve types are arc,
    /// circle, ellipse, elliptical arc, line and NURBS — not an infinite line
    /// or a polyline; a closed curve must carry the same vertex at both ends;
    /// and the curve's parameter-range ends must agree with the vertex points
    /// under the global point tolerance. Checked at body-definition time,
    /// outcome code 37. Degenerate (pole) edges are exempt: their curve is a
    /// stand-in with no trimmed geometry (pole validity is governed by the
    /// surface singularity rules).
    EdgeGeometryMismatch {
        /// Raw index of the edge.
        index: u32,
    },
    /// An inner loop of a planar face that is not strictly inside the outer
    /// loop (a vertex outside it, or a crossing or touching segment). The
    /// crate-owned slug is `inner-loop-outside-outer`.
    InnerLoopOutsideOuter {
        /// Raw index of the inner loop.
        inner: u32,
        /// Raw index of the outer loop.
        outer: u32,
    },
    /// A loop of a planar face crosses or touches itself: two non-adjacent
    /// boundary segments intersect in the face plane (a bowtie, or a wire
    /// revisiting a vertex). No crate-owned slug: Fusion reports self-
    /// intersection for the body as a whole.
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
            Self::EdgeUsedMoreThanTwice { .. } => Some("edge-used-more-than-twice"),
            Self::ClosedShellWithBoundary { .. } => Some("closed-shell-with-boundary"),
            Self::ShellNotConnected { .. } => Some("shell-not-connected"),
            Self::SolidWithoutClosedShell { .. } => Some("solid-without-closed-shell"),
            Self::DegenerateEdgeUsedBothWays { .. } => Some("degenerate-edge-used-both-ways"),
            Self::InnerLoopOutsideOuter { .. } => Some("inner-loop-outside-outer"),
            Self::FaceWithoutLoops { .. } => Some("outcome code 33: face has no loops"),
            Self::LoopWithoutEdges { .. } => Some("outcome code 43: loop has no edges"),
            Self::RepeatedEdgeOnFace { .. } => Some("outcome code 41: edge repeated on face"),
            Self::EdgeGeometryMismatch { .. } => {
                Some("outcome code 37: edge curve disagrees with its vertices")
            }
            Self::MissingReference { .. }
            | Self::DegenerateEdgeOnRegularSurface { .. }
            | Self::MissingOrEmptyBody { .. }
            | Self::DanglingReference { .. }
            | Self::HierarchyMismatch { .. }
            | Self::BrokenVertexFan { .. }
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
                write!(f, "faces misoriented at entity {index}")
            }
            Self::EdgeUsedMoreThanTwice { index } => {
                write!(f, "edge {index} is used more than twice")
            }
            Self::BrokenVertexFan { index } => {
                write!(
                    f,
                    "non-manifold vertex {index}: its incident faces do not form one fan"
                )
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
            Self::DegenerateEdgeUsedBothWays { index } => {
                write!(f, "degenerate edge {index} used from both sides")
            }
            Self::FaceWithoutLoops { index } => {
                write!(f, "face {index} has no loops")
            }
            Self::LoopWithoutEdges { index } => {
                write!(f, "loop {index} has no edges")
            }
            Self::RepeatedEdgeOnFace { face, edge } => {
                write!(f, "edge {edge} repeated on face {face}")
            }
            Self::DegenerateEdgeOnRegularSurface { edge, face } => {
                write!(
                    f,
                    "degenerate edge {edge} on the regular surface of face {face}"
                )
            }
            Self::EdgeGeometryMismatch { index } => {
                write!(
                    f,
                    "edge {index}: curve geometry disagrees with its end vertices"
                )
            }
            Self::InnerLoopOutsideOuter { inner, outer } => {
                write!(f, "inner loop {inner} is not inside outer loop {outer}")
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
