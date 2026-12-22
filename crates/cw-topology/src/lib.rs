//! B-rep topology: the entity model, adjacency queries, traversal and the
//! validity and repair rules for solid models.
//!
//! # Placement decision
//!
//! The topology layer is a new crate rather than an extension of `cw-geom`.
//! `cw-geom` holds pure geometry — analytic and NURBS curves and surfaces with
//! evaluators and intersections (the kernel's geometry classes). The topology
//! entities (`BODY`, `LUMP`, `SHELL`, `FACE`, `LOOP`, `COEDGE`, `EDGE`,
//! `VERTEX`) are the kernel's entity model, and the topology tools sit above
//! it; the dependency runs one way only: topology entities bind `cw-geom`
//! `Curve3D` and `Surface` values as their edge and face geometry, while
//! geometry knows nothing about topology. A later SAB/SMB reader or
//! construction/builder crate can therefore depend on this crate without
//! touching `cw-geom`.
//!
//! # Model
//!
//! The hierarchy follows the B-Rep construction spec (section 6): a body owns
//! lumps, a lump owns shells, a shell owns faces, a face owns loops (first is
//! the outer loop, the rest are holes), a loop owns an ordered list of
//! co-edges, and a co-edge is one face's directed use of an edge. Edges carry
//! the 3D curve geometry and their two end vertices; vertices carry points;
//! faces carry the untrimmed surface. Collections are append-only and their
//! order is the kernel's natural order (the order entities were added in), as
//! in the spec's collection rules; back-references (edge to co-edges) are
//! maintained by the constructors and rebuilt by [`Topology::from_parts`].
//!
//! Units are centimetres and radians, as everywhere in caddywompus.
//!
//! # Validity
//!
//! [`validity::check`] runs every structural check and collects all problems
//! as [`TopologyError`] values, each carrying the crate-owned diagnostic slug
//! it maps to where one exists (`broken-coedge-structure`, `edge-used-more-than-twice`,
//! `degenerate-edge-used-both-ways`, the import outcome codes 33/41/43, and others).
//! [`repair`] holds the in-place fixes (loop reversal, co-edge flipping).
//! Behaviour choices not yet confirmed against Fusion are listed in the
//! crate's `UNCERTAIN.md`.

#![warn(missing_docs)]

mod entities;
mod error;
mod ids;
pub mod planar;
pub mod repair;
pub mod traversal;
pub mod validity;

mod topology;

pub use entities::{Body, CoEdge, Edge, Face, Loop, Lump, Shell, TopologyParts, Vertex};
pub use error::{EntityKind, TopologyError};
pub use ids::{BodyId, CoEdgeId, EdgeId, FaceId, LoopId, LumpId, ShellId, VertexId};
pub use topology::Topology;
