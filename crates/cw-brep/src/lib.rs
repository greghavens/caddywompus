//! `cw-brep`: the B-Rep construction layer — the transient geometry value types the API
//! adds on top of `cw-math`/`cw-geom`/`cw-nurbs`, the `BRepBodyDefinition` builder tree,
//! the temporary `BRepBody` it produces, and the `TemporaryBRepManager` singleton with
//! the kernel operations on temporary bodies.
//!
//! Source of truth: the B-Rep construction feature map (§§2, 5, 7, 8 and the §15.2
//! catalogue) cross-checked against the decompiled `FusionXLayer10` bodies. Where a
//! behaviour is left open the crate registers it in `UNCERTAIN.md` with an ignored pin
//! test in `tests/uncertain.rs`.
//!
//! Units: lengths in centimetres, angles in radians everywhere (§2.1).

pub mod bbox;
pub mod body;
pub mod builder;
pub mod conventions;
pub mod coordinate_system;
pub mod error;
pub mod manager;

mod file_io;
mod kernel;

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
pub use coordinate_system::CoordinateSystem3D;
pub use error::{BRepError, GenericErrorCode};
pub use manager::{ImprintOutput, TemporaryBRepManager};
