//! `cw-brep`: the B-Rep construction layer — the transient geometry value types the API
//! adds on top of `cw-math`/`cw-geom`/`cw-nurbs`, the `BRepBodyDefinition` builder tree,
//! the temporary `BRepBody` it produces, and the `TemporaryBRepManager` singleton with
//! the kernel operations on temporary bodies.
//!
//! The transient points, vectors, matrices, curves, surfaces and evaluators themselves
//! live in `cw-math`, `cw-geom` and `cw-nurbs`; construction geometry (planes, axes,
//! points, user coordinate systems) lives in the design crates. This crate covers the
//! body layer built on them.
//!
//! Source of truth: the B-Rep construction feature map (§§2, 5, 7, 8 and the §15.2
//! catalogue).
//!
//! Units: lengths in centimetres, angles in radians everywhere (§2.1).

pub mod bbox;
pub mod body;
pub mod builder;
pub mod conventions;
pub mod convexity;
pub mod error;
pub mod facet;
pub mod heal;
pub mod manager;

mod contact;
mod extent;
mod face_area;
mod face_eval;
mod file_io;
mod kernel;
mod mass;
mod prism;
mod solid;

pub use bbox::{BoundingBox3D, OrientedBoundingBox3D};
pub use body::{BRepBody, BRepEntity, BooleanType, FaceRef};
pub use builder::{
    BRepBodyDefinition, BRepCoEdgeDefinition, BRepCoEdgeDefinitions, BRepEdgeDefinition,
    BRepFaceDefinition, BRepFaceDefinitions, BRepLoopDefinition, BRepLoopDefinitions,
    BRepLumpDefinition, BRepLumpDefinitions, BRepShellDefinition, BRepShellDefinitions,
    BRepVertexDefinition, BRepWireDefinition, BRepWireEdgeDefinition, BRepWireEdgeDefinitions,
};
pub use conventions::{
    POINT_EQUALITY_TOL, VECTOR_EQUALITY_TOL, points_equal, vectors_equal, vectors_parallel,
    vectors_perpendicular,
};
pub use error::{BRepError, GenericErrorCode};
pub use face_eval::FaceEvaluator;
pub use file_io::{bodies_from_bytes, bodies_to_bytes, geometry_revision};
pub use manager::{ImprintOutput, TemporaryBRepManager};
pub use mass::{MassProperties, PrincipalMoments, principal_moments_of_inertia};
pub use solid::Shadow;
