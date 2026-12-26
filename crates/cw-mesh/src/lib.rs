//! `cw-mesh`: mesh bodies, mesh timeline features and tessellation data of the
//! caddywompus Fusion reimplementation.
//!
//! The crate models the settled parts of the Fusion mesh API (spec §§2-3 and
//! 7-9):
//!
//! - [`error`]: the error model (codes 2/3) of the mesh layer;
//! - [`enums`]: the §3.2 enumerations with their exact API-boundary ordinals;
//! - [`mesh_data`]: `TriangleMesh`, `TriangleMeshList`, `PolygonMesh`,
//!   `TextureImage` (the §9.2 calculator is the B-Rep crate's, re-exported);
//! - [`parameters`]: the design parameter table the features fill (names, roles, expressions);
//! - [`hull`]: the §9.5 `convexHull` 3-D hull kernel (GeometricTools
//!   `ConvexHull3`/`ConvexHull2` port);
//! - [`body`]: `MeshBody`, `MeshBodyList` and `MeshBodies` (§3.1, §3.3);
//! - [`features`]: the §8 mesh feature classes (`MeshCombineFeatures`,
//!   `MeshConvertFeatures`, `MeshReduceFeatures`, `MeshRemeshFeatures`,
//!   `MeshPlaneCutFeatures`, `MeshRepairFeatures`, `MeshSeparateFeatures`,
//!   `MeshGenerateFaceGroupsFeatures`, `MeshRemoveFeatures`,
//!   `TessellateFeatures`) and the input classes of §8.1;
//! - [`readers`]: the STL (§7.1 step 7), OBJ (§7.1 step 6) and 3MF (§7.1 step 8)
//!   readers and the §7.1 `add` orchestration.
//!
//! Open questions are listed in `UNCERTAIN.md` with ignored pins
//! (`#[ignore = "needs differential confirmation"]`).
//!
//! Units: the mesh layer's document unit is centimetres. An STL/OBJ import
//! carries a millimetres-per-file-unit factor (§7.1 step 3); the product
//! composes it with a fixed 0.1 mm→cm transform at 32-bit precision (the f32
//! constant widened to f64), so imported file coordinates come out in cm at
//! that precision; a 3MF import uses the file's own declared units.
//! `cw-math` points are unitless and carry the values the layers settled on.

pub mod body;
pub mod enums;
pub mod error;
pub mod features;
pub mod hull;
pub mod mesh_data;
pub(crate) mod octree;
pub mod parameters;
pub mod query;
pub mod readers;
pub mod silhouette;

pub use body::{DisplayOverride, MeshBodies, MeshBody, MeshBodyList};
/// The triangle mesh calculator: faceting belongs to the B-Rep layer.
pub use cw_brep::facet::TriangleMeshCalculator;
pub use enums::{
    MeshCombineAlgorithmTypes, MeshCombineOperationTypes, MeshConvertAccuracyTypes,
    MeshConvertMethodTypes, MeshConvertOperationTypes, MeshConvertResolutionTypes,
    MeshGenerateFaceGroupsMethodTypes, MeshPlaneCutFillTypes, MeshPlaneCutTypes,
    MeshReduceMethodTypes, MeshReduceTargetTypes, MeshRemeshMethodTypes, MeshRemeshTargetTypes,
    MeshRepairRebuildTypes, MeshRepairTypes, MeshSeparateTypes, MeshUnits,
    TessellateRefinementTypes, TriangleMeshQualityOptions, valid_raw,
};
pub use error::{GenericErrorCode, MeshError};
pub use features::{
    ComputeFailure, ConvertEntitlements, DesignMode, FaceGroup, FaceGroups,
    MeshCombineFaceGroupsFeature, MeshCombineFaceGroupsFeatureInput, MeshCombineFaceGroupsFeatures,
    MeshCombineFeature, MeshCombineFeatureInput, MeshCombineFeatures, MeshConvertFeature,
    MeshConvertFeatureInput, MeshConvertFeatures, MeshGenerateFaceGroupsFeature,
    MeshGenerateFaceGroupsFeatureInput, MeshGenerateFaceGroupsFeatures, MeshPlaneCutFeature,
    MeshPlaneCutFeatureInput, MeshPlaneCutFeatures, MeshReduceFeature, MeshReduceFeatureInput,
    MeshReduceFeatures, MeshRemeshFeature, MeshRemeshFeatureInput, MeshRemeshFeatures,
    MeshRemoveFeature, MeshRemoveFeatureInput, MeshRemoveFeatures, MeshRepairFeature,
    MeshRepairFeatureInput, MeshRepairFeatures, MeshReverseNormalFeature,
    MeshReverseNormalFeatureInput, MeshReverseNormalFeatures, MeshSelection, MeshSeparateFeature,
    MeshSeparateFeatureInput, MeshSeparateFeatures, MeshShellFeature, MeshShellFeatureInput,
    MeshShellFeatures, MeshSmoothFeature, MeshSmoothFeatureInput, MeshSmoothFeatures, MeshTimeline,
    ModelParameter, PlaneCutPlane, TessellateFeature, TessellateFeatureInput, TessellateFeatures,
    ValueInput,
};
pub use mesh_data::{PolygonMesh, TextureImage, TriangleMesh, TriangleMeshList};
pub use parameters::{ParameterTable, ParameterUnit};
pub use readers::{ImportFormat, add_mesh_file};
