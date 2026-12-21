//! The error type: construction-time reference failures and every structural
//! problem [`validity::check`](crate::validity::check) can report.
//!
//! Each structural problem carries the kernel error identifier it maps to,
//! where the spec has one: the topology-tool identifiers (`INCONSISTENT_-
//! COEDGES`, `INCONSISTENT_ORIENTATION`, `NONMANIFOLD_EDGE`, `SHEET_NOT_-
//! CLOSED`, `NO_OUTSIDE_SHELL`), the Euler-operator identifier
//! (`SPUR_AT_BOTH_ENDS`), or the B-Rep body definition outcome codes
//! (33: a face without loops, 41: repeated edges on a face, 43: a loop without
//! edges). [`TopologyError::spec_identifier`] gives the identifier as text.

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
    /// A construction reference points at an entity that does not exist.
    /// Mirrors the "invalid argument startVertex/endVertex/..." messages.
    MissingReference {
        /// The kind of the missing entity.
        kind: EntityKind,
        /// Its raw index.
        index: u32,
    },
    /// Co-edge structure the kernel cannot represent: a dangling reference,
    /// an unused-edge situation, or a seam on a non-periodic surface. Kernel
    /// identifier `INCONSISTENT_COEDGES`. The index is the offending
    /// co-edge, edge or loop.
    InconsistentCoedges {
        /// Raw index of the offending entity.
        index: u32,
    },
    /// Faces oriented inconsistently: two co-edges of a manifold edge inside a
    /// closed shell run the same way, or a seam's co-edges are not opposed.
    /// Kernel identifier `INCONSISTENT_ORIENTATION`. The index is the
    /// offending edge or co-edge.
    InconsistentOrientation {
        /// Raw index of the offending entity.
        index: u32,
    },
    /// An edge used by more than two co-edges. Kernel identifier
    /// `NONMANIFOLD_EDGE`; the aggregate query result the kernel calls
    /// `IS_NONMANIFOLD` is [`Topology::is_manifold`](crate::Topology::is_manifold).
    NonManifoldEdge {
        /// Raw index of the edge.
        index: u32,
    },
    /// The co-edges incident to a vertex do not form one fan: two
    /// disconnected fans (faces meeting at the vertex without sharing an
    /// edge) or a branching fan. An ordinary manifold vertex has one cycle
    /// (interior) or one path (sheet boundary).
    NonManifoldVertex {
        /// Raw index of the vertex.
        index: u32,
    },
    /// A shell marked closed has a boundary edge (an edge with a single
    /// co-edge reachable from its faces). Kernel identifier `SHEET_NOT_CLOSED`.
    SheetNotClosed {
        /// Raw index of the shell.
        index: u32,
    },
    /// The faces of a shell do not form one connected sheet: a face is not
    /// reachable from the rest of the shell across the shell's own edges.
    /// Kernel identifier `DISCONNECTED_SHEET`.
    ShellNotConnected {
        /// Raw index of the shell.
        index: u32,
    },
    /// A body claimed solid has no closed shell. Kernel identifier
    /// `NO_OUTSIDE_SHELL`.
    NoOutsideShell {
        /// Raw index of the body.
        index: u32,
    },
    /// A degenerate (zero-length) edge used from both sides: its co-edges run
    /// in both directions. Euler-operator identifier `SPUR_AT_BOTH_ENDS`.
    SpurAtBothEnds {
        /// Raw index of the edge.
        index: u32,
    },
    /// A face without loops (B-Rep body definition outcome code 33).
    FaceWithoutLoops {
        /// Raw index of the face.
        index: u32,
    },
    /// A loop without edges (B-Rep body definition outcome code 43).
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
    /// nearest kernel identifier is `UNZIP_OUTSIDE_FACE`.
    InnerLoopOutsideOuter {
        /// Raw index of the inner loop.
        inner: u32,
        /// Raw index of the outer loop.
        outer: u32,
    },
    /// A loop of a planar face crosses or touches itself: two non-adjacent
    /// boundary segments intersect in the face plane (a bowtie, or a wire
    /// revisiting a vertex). No kernel identifier: the kernel's self-
    /// intersection checks are body-level.
    SelfIntersectingLoop {
        /// Raw index of the loop.
        index: u32,
    },
    /// Two inner loops (holes) of one planar face intersect or one is nested
    /// in the other: holes must be disjoint. No kernel identifier.
    HolesIntersecting {
        /// Raw index of one hole.
        first: u32,
        /// Raw index of the other hole.
        second: u32,
    },
    /// A query on a body without geometry ("Body has no geometry").
    BodyHasNoGeometry {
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
    /// The kernel error identifier this problem maps to, when it has one.
    #[must_use]
    pub fn spec_identifier(&self) -> Option<&'static str> {
        match self {
            Self::InconsistentCoedges { .. } => Some("INCONSISTENT_COEDGES"),
            Self::InconsistentOrientation { .. } => Some("INCONSISTENT_ORIENTATION"),
            Self::NonManifoldEdge { .. } => Some("NONMANIFOLD_EDGE"),
            Self::SheetNotClosed { .. } => Some("SHEET_NOT_CLOSED"),
            Self::ShellNotConnected { .. } => Some("DISCONNECTED_SHEET"),
            Self::NoOutsideShell { .. } => Some("NO_OUTSIDE_SHELL"),
            Self::SpurAtBothEnds { .. } => Some("SPUR_AT_BOTH_ENDS"),
            Self::InnerLoopOutsideOuter { .. } => Some("UNZIP_OUTSIDE_FACE"),
            Self::FaceWithoutLoops { .. } => Some("outcome code 33: a face without loops"),
            Self::LoopWithoutEdges { .. } => Some("outcome code 43: a loop without edges"),
            Self::RepeatedEdgeOnFace { .. } => Some("outcome code 41: repeated edges on a face"),
            Self::EdgeGeometryMismatch { .. } => {
                Some("outcome code 37: edge curve disagrees with its vertices")
            }
            Self::MissingReference { .. }
            | Self::DegenerateEdgeOnRegularSurface { .. }
            | Self::BodyHasNoGeometry { .. }
            | Self::DanglingReference { .. }
            | Self::HierarchyMismatch { .. }
            | Self::NonManifoldVertex { .. }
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
            Self::InconsistentCoedges { index } => {
                write!(f, "inconsistent co-edges at entity {index}")
            }
            Self::InconsistentOrientation { index } => {
                write!(f, "inconsistent orientation at entity {index}")
            }
            Self::NonManifoldEdge { index } => {
                write!(f, "non-manifold edge {index}")
            }
            Self::NonManifoldVertex { index } => {
                write!(
                    f,
                    "non-manifold vertex {index}: its incident faces do not form one fan"
                )
            }
            Self::SheetNotClosed { index } => {
                write!(f, "shell {index} is marked closed but has a boundary edge")
            }
            Self::ShellNotConnected { index } => {
                write!(f, "shell {index} is not a connected sheet")
            }
            Self::NoOutsideShell { index } => {
                write!(f, "body {index} has no closed shell")
            }
            Self::SpurAtBothEnds { index } => {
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
            Self::BodyHasNoGeometry { index } => {
                write!(f, "body {index} has no geometry")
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
