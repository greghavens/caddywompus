//! cw-tspline — T-Spline (form) bodies, creation and editing.
//!
//! This crate models the `adsk::fusion` T-Spline layer of the reference
//! implementation: `TSplineBody`, the `TSplineBodies` creation collection
//! with its six shape inputs, the `TSplineManager` editing API with its
//! Form inputs, and the TSM line-oriented ASCII format of the T-Spline
//! kernel (module `tsm`).
//!
//! Conventions (§2 of the area spec): lengths are centimetres, angles are
//! radians; setters return `bool`; failures carry a Fusion error code —
//! **3** ([`GenericErrorCode::BadApiCallError`](error::GenericErrorCode))
//! for caller mistakes and **2**
//! ([`GenericErrorCode::InternalValidationError`](error::GenericErrorCode))
//! for internal post-condition failures — with the neutral return value
//! (null, empty array, `false`) on failure.

pub mod body;
pub mod cage;
pub mod creation;
pub mod enums;
pub mod error;
pub mod manager;
pub mod tsm;

pub use body::{FormFeatureHandle, TsplineBody};
pub use cage::{
    Cage, CageBox, CageEdge, CageEdgeId, CageFace, CageFaceId, CageGrip, CageGripId, CageVertex,
    CageVertexId,
};
pub use creation::{
    BodiesOwner, BoxInput, CylinderInput, FaceCorner, PlaneInput, QuadballInput, ShapeInput,
    ShapeInputBase, SphereInput, TorusInput, TsplineBodies,
};
pub use enums::{DisplayMode, FormEdgeInsertionSide, FormInsertionMode, RelationshipType};
pub use error::{GenericErrorCode, TsplineError};
pub use manager::{
    EditFormInput, Entity, FormSubdivideInput, InsertPointLocation, MUTATOR_NAMES, Manager,
    ManagerOwner, SoftModification,
};
pub use tsm::{CapType, TsmError, TsmSurface, VertexDirection, read_tsm, write_tsm};
