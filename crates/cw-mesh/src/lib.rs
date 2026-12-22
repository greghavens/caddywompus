//! `cw-mesh`: mesh bodies, mesh timeline features and tessellation data of the
//! caddywompus Fusion reimplementation.
//!
//! The crate models the settled parts of the Fusion mesh API (the A-L map §§2-3,
//! 7-9 and the M-Z map §12 register references):
//!
//! - [`error`]: the error model (codes 2/3) of the mesh layer;
//! - [`enums`]: the §3.2 enumerations with their exact API-boundary ordinals;
//! - [`mesh_data`]: `TriangleMesh`, `TriangleMeshList`, `PolygonMesh`,
//!   `TextureImage` and the §9.2 tessellation calculator;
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
//! Open questions are registered in `UNCERTAIN.md` with ignored pins
//! (`#[ignore = "needs differential confirmation"]`).
//!
//! Units: the mesh layer works in millimetres internally (the import request's unit
//! factor, §7.1 step 3; registry cw-mesh r1 fix relocation B11); `cw-math` points
//! are unitless and carry the file-unit values after the factor was applied by
//! the caller-facing layers.

pub mod body;
pub mod enums;
pub mod error;
pub mod features;
pub mod hull;
pub mod mesh_data;
pub mod readers;

pub use body::{MeshBodies, MeshBody, MeshBodyList};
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
    ConvertEntitlements, DesignMode, FaceGroup, FaceGroups, MeshCombineFaceGroupsFeature,
    MeshCombineFaceGroupsFeatureInput, MeshCombineFaceGroupsFeatures, MeshCombineFeature,
    MeshCombineFeatureInput, MeshCombineFeatures, MeshConvertFeature, MeshConvertFeatureInput,
    MeshConvertFeatures, MeshGenerateFaceGroupsFeature, MeshGenerateFaceGroupsFeatureInput,
    MeshGenerateFaceGroupsFeatures, MeshPlaneCutFeature, MeshPlaneCutFeatureInput,
    MeshPlaneCutFeatures, MeshReduceFeature, MeshReduceFeatureInput, MeshReduceFeatures,
    MeshRemeshFeature, MeshRemeshFeatureInput, MeshRemeshFeatures, MeshRemoveFeature,
    MeshRemoveFeatureInput, MeshRemoveFeatures, MeshRepairFeature, MeshRepairFeatureInput,
    MeshRepairFeatures, MeshReverseNormalFeature, MeshReverseNormalFeatureInput,
    MeshReverseNormalFeatures, MeshSelection, MeshSeparateFeature, MeshSeparateFeatureInput,
    MeshSeparateFeatures, MeshShellFeature, MeshShellFeatureInput, MeshShellFeatures,
    MeshSmoothFeature, MeshSmoothFeatureInput, MeshSmoothFeatures, MeshTimeline, ModelParameter,
    PlaneCutPlane, TessellateFeature, TessellateFeatureInput, TessellateFeatures, ValueInput,
};
pub use mesh_data::{
    PolygonMesh, TextureImage, TriangleMesh, TriangleMeshCalculator, TriangleMeshList,
};
pub use readers::{ImportFormat, add_mesh_file};
