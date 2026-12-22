//! Construction geometry (construction planes, axes and points, snap points and user
//! coordinate systems).
//!
//! A construction entity belongs to a component. In a parametric design it is a timeline
//! feature: its definition keeps the references and values it was made from, model
//! parameters carry its values, and every recompute evaluates the definition again. In a
//! direct design, or inside a base or form feature, it is made once from its inputs and
//! keeps the resulting geometry with no timeline entry.

pub mod api;
pub(crate) mod compute;
pub mod definition;
pub mod defs;
pub mod entity;
pub mod geometry;
pub mod input;
pub mod messages;
pub mod record;
pub mod snap;
pub mod ucs;

pub use entity::{
    ConstructionEntity, ConstructionKey, ConstructionKind, EdgeRef, FaceRef, OriginItem,
    PathDistanceType, PathMember, ProfileRef, SketchCurveRef, SketchPointRef, SketchRef,
    SnapPointType, UcsKey, VertexRef,
};
pub use geometry::{AxisLine, CurveGeometry, PlaneFrame, SurfaceGeometry, SurfaceKind};
