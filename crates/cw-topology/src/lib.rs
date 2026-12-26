//! B-rep topology: the entity model, adjacency queries, traversal and the
//! validity and repair rules for solid models.
//!
//! # Placement decision
//!
//! The topology layer is a new crate rather than an extension of `cw-geom`.
//! `cw-geom` holds pure geometry — analytic and NURBS curves and surfaces with
//! evaluators and intersections. The topology entities (body, lump, shell, face,
//! loop, co-edge, edge, vertex) are the solid model's structure, and the topology tools sit above
//! it; the dependency runs one way only: topology entities bind `cw-geom`
//! `Curve3D` and `Surface` values as their edge and face geometry, while
//! geometry knows nothing about topology. A later SAB/SMB reader or
//! construction/builder crate can therefore depend on this crate without
//! touching `cw-geom`.
//!
//! # Model
//!
//! The hierarchy matches the public B-Rep object model (`BRepBody` down to
//! `BRepVertex`): a body owns lumps and free wires, a lump owns shells, a
//! shell owns faces and wires, a face owns loops, a loop or a wire owns an
//! ordered list of co-edges, and a co-edge is one directed use of an edge.
//! Edges carry the 3D curve geometry (none for a degenerate edge such as a
//! cone apex), the range of it they use, their sense along it and their two
//! end vertices; vertices carry points; faces carry the untrimmed surface,
//! their sense relative to it and their sidedness; a co-edge may carry its
//! curve in the face's parameter space. A loop's role (outer, hole,
//! separating a periodic face) is computed by [`loops::loop_type`], not
//! stored. Collections are append-only and their order is insertion order
//! (the order entities were added in); back-references (edge to co-edges)
//! are maintained by the constructors and rebuilt by
//! [`Topology::from_parts`]. The co-edges around an edge form a ring
//! ([`traversal::coedge_ring`]), sorted by angle for a non-manifold edge.
//!
//! Units are centimetres and radians, as everywhere in caddywompus.
//!
//! # Validity
//!
//! [`validity::check`] runs every structural check and collects all problems
//! as [`TopologyError`] values, each carrying the crate-owned diagnostic slug
//! it maps to where one exists (`broken-coedge-structure`,
//! `misoriented-faces`, `face-loop-error`, `vertex-not-on-face`, the import
//! outcome codes 33/37/41/43, and others). [`repair`] holds the in-place
//! fixes (loop reversal, co-edge flipping, vertex welding).

#![warn(missing_docs)]

mod collections;
pub mod convexity;
mod entities;
mod error;
mod face_checks;
mod ids;
pub mod loops;
mod passes;
pub mod planar;
pub mod repair;
pub mod traversal;
pub mod validity;
mod vertex_checks;

mod topology;

pub use entities::{
    Body, CoEdge, CoEdgeOwner, Edge, Face, FaceSides, Loop, Lump, Shell, SingularSide,
    TopologyParts, Vertex, Wire, WireOwner,
};
pub use error::{ChainBreak, EntityKind, FaceLoopProblem, TopologyError};
pub use ids::{BodyId, CoEdgeId, EdgeId, FaceId, LoopId, LumpId, ShellId, VertexId, WireId};
pub use loops::LoopType;
pub use topology::Topology;
