//! cw-tspline — T-Spline (form) bodies, creation and editing.
//!
//! This crate models the T-Spline layer of the product API: `TSplineBody`,
//! the `TSplineBodies` creation collection with its six shape inputs, the
//! `TSplineManager` editing API with its Form inputs, and the TSM
//! line-oriented ASCII format (module `tsm`).
//!
//! The control frame ([`Cage`]) is the single geometric model of a body: the
//! TSM text is written from it and read back into it, the smooth geometry is
//! evaluated from it ([`limit`]), and every edit — body and entity
//! transforms, the manager's mutators, crease and grip changes — works on it
//! inside an undoable transaction.
//!
//! Conventions (§2 of the area spec): lengths are centimetres, angles are
//! radians; setters return `bool`; failures carry an error code —
//! **3** ([`GenericErrorCode::BadApiCallError`](error::GenericErrorCode))
//! for caller mistakes and **2**
//! ([`GenericErrorCode::InternalValidationError`](error::GenericErrorCode))
//! for internal post-condition failures — with the neutral return value
//! (null, empty array, `false`) on failure.

pub mod body;
mod brep;
pub mod cage;
pub mod creation;
pub mod design;
pub mod enums;
pub mod error;
#[allow(dead_code)]
pub(crate) mod face_frame;
pub mod fbx;
pub(crate) mod grip_rows;
#[allow(dead_code)]
pub(crate) mod grip_walker;
#[allow(dead_code)]
pub(crate) mod irregular;
#[allow(dead_code)]
pub(crate) mod knots;
pub mod limit;
pub mod manager;
pub mod ops;
#[allow(dead_code)]
pub(crate) mod patch;
#[allow(dead_code)]
pub(crate) mod refine;
pub(crate) mod refiner;
pub mod relations;
pub(crate) mod repair;
pub mod symmetry;
pub mod texture;
pub mod topology;
pub mod tsm;
pub mod tss;
#[allow(dead_code)]
pub(crate) mod walker;

pub use body::{DerivedBRep, FormFeatureHandle, TsplineBody};
pub use cage::{
    Cage, CageBox, CageEdge, CageEdgeId, CageFace, CageFaceId, CageGrip, CageGripId, CageVertex,
    CageVertexId,
};
pub use creation::{
    BoxInput, CylinderInput, KERNEL_REFUSAL_TEXT, PlaneInput, QuadballInput, ShapeInput,
    ShapeInputBase, SphereInput, TorusInput, TsplineBodies,
};
pub use design::{BodiesContext, BodiesOwner, Design, OccurrenceId};
pub use enums::{DisplayMode, FormEdgeInsertionSide, FormInsertionMode, RelationshipType};
pub use error::{GenericErrorCode, TsplineError};
pub use manager::{
    EditFormInput, Entity, EntityTarget, FaceCorner, FormAddFaceInput, FormInsertEdgeInput,
    FormInsertPointInput, FormSubdivideInput, InsertPointLocation, MUTATOR_NAMES, Manager,
    ManagerOwner, SoftModification,
};
pub use ops::{SnapKind, SnapTarget};
pub use symmetry::Symmetry;
pub use texture::{
    ProjectedTextureMapType, TextureMapControl, TextureMapControlKind, TextureMapping, WoodMapping,
};
pub use topology::{
    TsplineEdge, TsplineEdges, TsplineFace, TsplineFaces, TsplineGrip, TsplineGrips, TsplineVertex,
    TsplineVertices,
};
pub use tsm::{
    CapType, TsmError, TsmErrorKind, TsmSurface, VertexDirection, decode_cage, encode_cage,
    read_tsm, read_tsm_file, read_tsm_stream, write_tsm,
};
