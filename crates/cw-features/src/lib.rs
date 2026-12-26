//! `cw-features`: the feature base model of the caddywompus Fusion reimplementation.
//!
//! The crate models the settled parts of the Fusion feature API (the A-L map §§1-4,
//! 6, 23, 25 and the M-Z map §§1-2, 8, 13, 15):
//!
//! - [`error`]: the error model (codes 2/3), the last-error sink and the call scope;
//! - [`rollback`]: the roll-back gate decision (§1.6);
//! - [`feature`]: the feature base (§3.1), `FeatureList` (§3.2), the `classType` strings
//!   (§1.10), the default-name table (§23.3) and the unique-name helper;
//! - [`collections`]: the shared typed-collection pattern (§1.2);
//! - [`chamfer`]: the chamfer family model (§8, m-z §16.1–16.2): the two settled
//!   enums, the edge-set inputs and feature-side sets (§24.6 parameter roles, the
//!   settled add-time checks), the [`chamfer::ChamferFeatures`] collection and the
//!   retired single-type members with their settled failure codes;
//! - [`extent`]: the extent definitions (§4.1–4.5, M-Z §8/§13/§15);
//! - [`parameter`]: the parameter model (§24.6, U-GEN4): `d1, d2, ...` in the feature's
//!   fixed source order, monotonic per component, never compacted;
//! - [`assembly`]: the assembly-context proxy model (§1.3);
//! - [`component`]: the aggregate owning the feature arena, the extent arena, the
//!   parameter registry, the per-class name counters and the timeline marker/slots
//!   (U-GEN1: enumeration is in creation order);
//! - [`clearance`]: the clearance-hole tables and lookup (§6.5–6.8): the fits enum, the
//!   fastener-parameter lookup and the `ClearanceHoleInfo` key model;
//! - [`hole`]: the hole family model (§6): tap types, the per-feature hole state,
//!   the [`hole::HoleFeatureInput`]/[`hole::HoleFeature`]/[`hole::HoleFeatures`]
//!   family and the hole-owned `ClearanceHoleInfo.redefine` path;
//! - [`hole_add`]: the `HoleFeatures::add` creation routine (§6.1);
//! - [`fillet`]: the fillet family model (§7, m-z §9.6 rule fillet, m-z §16.3–16.4
//!   variable radius): the three fillet kinds, the edge-set inputs and feature-side
//!   sets (§24.6 parameter order, the settled add-time checks), the full-round and
//!   rule fillet states and the [`fillet::FilletFeatures`] collection;
//! - [`loft`]: the loft family model (A-L §14): the settled enums, the section/rail
//!   entities and paths, the end conditions (§14.4, U-LO1/U-LO4), the input and
//!   feature-side views (§14.3/§14.5/§14.6, U-LO6 reorder safety) and the
//!   [`loft::LoftFeatures`] collection (§14.1, §24.6 role parameters);
//! - [`hole_tables`]: the shipped thread tables (§14.4): the 24 families, their sizes,
//!   designations and entries, in the reader's map order;
//! - [`ruled_surface`], [`scale`], [`revolve`], [`rib`], [`shell`]: the
//!   sketch-driven families (M-Z §9), with [`polyhedral`] holding the planar
//!   geometry their computes share and [`sketch_driven`] their state table.
//!
//! Open questions are registered in `UNCERTAIN.md` with ignored pins
//! (`#[ignore = "needs differential confirmation"]`).

pub mod assembly;
pub mod base_feature;
pub mod body_ops;
pub mod boss;
pub mod boundary_fill;
pub(crate) mod brep_build;
pub mod chamfer;
pub mod circular_pattern;
pub mod clearance;
pub mod collections;
pub mod combine;
pub mod component;
pub mod compute;
pub(crate) mod copy_ops;
pub mod copy_paste;
pub(crate) mod csg;
pub mod custom_feature;
pub mod delete_face;
pub mod derive;
pub mod direct_edit;
pub mod draft;
mod draft_compute;
pub mod emboss;
pub mod error;
pub mod extend;
mod extend_compute;
pub mod extent;
pub mod extrude;
pub mod extrude_add;
pub(crate) mod extrude_solid;
pub(crate) mod face_split;
pub mod feature;
pub mod fillet;
pub mod form;
pub(crate) mod heal;
pub mod hole;
pub mod hole_add;
pub(crate) mod hole_geometry;
pub mod hole_tables;
pub mod lip;
pub mod loft;
pub mod mirror;
pub mod r#move;
pub mod offset;
pub(crate) mod offset_ops;
pub mod parameter;
pub mod patch;
pub(crate) mod path_eval;
pub mod path_pattern;
pub mod paths;
pub mod pattern_elements;
pub mod pipe;
pub(crate) mod polyhedral;
pub mod primitives;
pub(crate) mod ray;
pub mod rectangular_pattern;
pub mod rest;
pub mod revolve;
pub mod rib;
pub mod rollback;
pub mod ruled_surface;
pub mod scale;
pub mod shell;
pub mod sketch_driven;
pub mod snap_fit;
pub mod sphere_torus;
pub mod split;
pub(crate) mod split_compute;
pub mod stitch;
pub mod surface_delete_face;
mod sections;
pub(crate) mod surface_ops;
pub mod sweep;
pub mod thicken;
pub mod thread;
pub mod thread_add;
pub(crate) mod topology_query;
pub mod trim;
pub(crate) mod tweak;
pub mod unstitch;
pub mod untrim;
pub mod volumetric;
pub mod web;

pub use assembly::{OccurrenceId, ProxyHandle, ProxyResult};
pub use base_feature::{BaseFeature, BaseFeatureFeatures, BaseFeatureState, add_base_feature};
pub use boundary_fill::{
    BRepCell, BRepCells, BoundaryFillFeature, BoundaryFillFeatureInput, BoundaryFillFeatures,
    BoundaryFillState, BoundaryFillTool, SculptRequest, add_boundary_fill,
};
pub use chamfer::{
    ChamferCornerTypes, ChamferEdgeSet, ChamferEdgeSetInput, ChamferEdgeSetInputs,
    ChamferEdgeSetKind, ChamferEdgeSets, ChamferFeature, ChamferFeatureInput, ChamferFeatures,
    ChamferState, ChamferTypeDefinition, ChamferTypes, LegacyChamferSetting, add_chamfer,
};
pub use circular_pattern::{
    CircularPatternEntity, CircularPatternFeature, CircularPatternFeatureInput,
    CircularPatternFeatures, CircularPatternState, ElementAngles, ElementAnglesIter, PatternAxis,
    PatternCompute, PatternComputeOptions, PatternEntityTypes, add_circular_pattern,
    compute_circular_pattern, essentially_zero,
};
pub use collections::{CollectionKind, TypedCollection, copy_to};
pub use combine::{
    CombineFeature, CombineFeatureInput, CombineFeatures, CombineState, add_combine,
};
pub use component::{Component, ComponentId, DesignId, TimelineNode};
pub use copy_paste::{
    CopyPasteBodies, CopyPasteBody, CopyPasteState, CutPasteBodies, CutPasteBody, CutPasteState,
    add_copy_paste_bodies, add_cut_paste_bodies,
};
pub use custom_feature::{
    COMPUTE_STATUS_ERROR, COMPUTE_STATUS_OK, COMPUTE_STATUS_WARNING, CustomDependencyEntity,
    CustomFeature, CustomFeatureDefinition, CustomFeatureDependencies, CustomFeatureDependency,
    CustomFeatureEvent, CustomFeatureEventArgs, CustomFeatureEventHandler, CustomFeatureInput,
    CustomFeatureParameter, CustomFeatureParameters, CustomFeatureState, CustomFeatures,
    CustomNamedValues, CustomParameterSpec, add_custom, claim_ui_thread, compute_custom_timeline,
    compute_status_to_health, dispatch_custom_compute, is_ui_thread, register_command_definition,
    set_add_in_folder, unregister_command_definition,
};
pub use delete_face::{DeleteFaceFeature, DeleteFaceFeatures, DeleteFaceState, add_delete_face};
pub use derive::{
    DeriveEntity, DeriveFeature, DeriveFeatureInput, DeriveFeatures, DeriveState,
    DocumentReference, LineageId, LinkStatus, add_derive, bind_design_lineage,
    derive_would_close_cycle, design_lineage, record_source_version, register_source_design,
    register_source_entity, set_source_design_available,
};
pub use direct_edit::{
    MergeFacesFeatureInput, MergeFacesFeatures, OffsetFacesFeature, OffsetFacesFeatureInput,
    OffsetFacesFeatures, OffsetFacesState, RemoveFeature, RemoveFeatures, RemoveItem, RemoveState,
    ReplaceFaceFeature, ReplaceFaceFeatureInput, ReplaceFaceFeatures, ReplaceFaceState,
    ReplaceFaceTarget, ReverseNormalFeature, ReverseNormalFeatures, ReverseNormalState,
    add_merge_faces, add_offset_faces, add_remove, add_replace_face, add_reverse_normal,
    add_reverse_normal_raw,
};
pub use draft::{
    DraftFeature, DraftFeatureInput, DraftFeatureTypes, DraftFeatures, DraftPartingCurve,
    DraftPlane, DraftRequestSides, DraftState, FixedPlaneAngleModes, MovingPartingLineDirections,
    PartingLineTypes, add_draft,
};
pub use emboss::{EmbossFeature, EmbossFeatureInput, EmbossFeatures, EmbossState, add_emboss};
pub use error::{
    CallScope, FeatureError, FeatureErrorCode, LastErrorRecord, call_member, clear_last_error,
    get_last_error, log_error, log_error_at, record_feature_error,
};
pub use extend::{
    ExtendFeature, ExtendFeatureInput, ExtendFeatures, ExtendState, SurfaceExtendAlignment,
    SurfaceExtendTypes, add_extend,
};
pub use extent::{
    BaseMember, ExtentDefinition, ExtentDirection, ExtentEntity, ExtentId, ExtentKindData,
    ExtentOwner, PlaneId, ValueInput, Vector3D,
};
pub use feature::{
    ExtentBindings, ExtentRole, Feature, FeatureClass, FeatureHealthState, FeatureId, FeatureList,
    unique_name,
};
pub use fillet::{
    BlendEntity, FilletConvertInput, FilletEdgeSet, FilletEdgeSetInput, FilletEdgeSetInputs,
    FilletEdgeSetKind, FilletEdgeSets, FilletFeature, FilletFeatureInput, FilletFeatureTypes,
    FilletFeatures, FilletState, FullRoundFilletFaceSet, FullRoundFilletFaceSets,
    FullRoundFilletFeatureInput, RuleFilletFeatureInput, RuleFilletRuleTypes, RuleFilletState,
    RuleFilletTopologyTypes, SurfaceContinuityTypes, add_fillet, add_full_round_fillet,
    add_rule_fillet,
};
pub use form::{FormFeature, FormFeatures, FormState, add_form};
pub use hole::{
    HOLE_DEFAULT_TIP_ANGLE, HoleEdgePositions, HoleFeature, HoleFeatureInput, HoleFeatures,
    HolePositionDefinition, HoleState, HoleTapType, HoleTypes, PlanarEntity, PositionPoint,
    SketchPoint, SketchRef, TappedRecord, redefine_hole_clearance_info,
};
pub use hole_tables::{
    THREAD_DESIGNS, THREAD_ENTRIES, THREAD_FAMILIES, THREAD_FAMILY_SIZES, THREAD_SIZES,
    ThreadDesignationData, ThreadEntryData, ThreadFamilyData, family_index_by_name,
};
pub use loft::{
    ConstructionPointId, LoftCenterLineOrRail, LoftCenterLineOrRailInput, LoftCenterLineOrRails,
    LoftCenterLineOrRailsInput, LoftEdgeAlignments, LoftEndCondition, LoftFeature,
    LoftFeatureInput, LoftFeatures, LoftRailEdgeConditions, LoftRailEntity, LoftRailState,
    LoftSection, LoftSectionEntity, LoftSectionInput, LoftSectionState, LoftSections,
    LoftSectionsInput, LoftState, Path, PathEntity, SketchCurveId, SketchPointId, add_loft,
};
pub use mirror::{
    DEFAULT_STITCH_TOLERANCE, MirrorEntity, MirrorFeature, MirrorFeatureInput, MirrorFeatures,
    MirrorPlane, MirrorState, add_mirror,
};
pub use r#move::{
    MoveEntity, MoveFeature, MoveFeatureDefinition, MoveFeatureInput, MoveFeatures,
    MoveLinearEntity, MovePointEntity, MoveState, MoveTransform, MoveType, add_move,
};
pub use offset::{
    OffsetFeature, OffsetFeatureInput, OffsetFeatures, OffsetState, OffsetTypes, add_offset,
};
pub use parameter::{ModelParameter, ParamId, ParameterRegistry, role_units};
pub use patch::{
    PatchBoundaryCurve, PatchFeature, PatchFeatureInput, PatchFeatures, PatchInteriorEntity,
    PatchState, add_patch,
};
pub use path_pattern::{
    DEFAULT_START_POINT, PathPatternEntity, PathPatternFeature, PathPatternFeatureInput,
    PathPatternFeatures, PathPatternState, PatternDistanceType, add_path_pattern,
};
pub use paths::{
    ChainedCurveOptions, ChainedCurveSource, PathEntityGeometry, PathEntityView, add_curves,
    add_curves_raw, create_path, create_path_raw, record_path_entity_geometry,
};
pub use pattern_elements::{PatternElement, PatternElements, PatternElementsIter};
pub use pipe::{
    PipeFeature, PipeFeatureInput, PipeFeatures, PipeSectionTypes, PipeState, add_pipe,
};
pub use primitives::{
    BoxFeature, BoxFeatures, CoilFeature, CoilFeatureInput, CoilFeatureSectionPositions,
    CoilFeatureSectionTypes, CoilFeatureTypes, CylinderFeature, CylinderFeatures,
};
pub use rectangular_pattern::{
    RectangularDirectionEntity, RectangularPatternEntity, RectangularPatternFeature,
    RectangularPatternFeatureInput, RectangularPatternFeatures, RectangularPatternState,
    add_rectangular_pattern,
};
pub use revolve::{
    RevolveAxis, RevolveComputed, RevolveExtentInput, RevolveExtentState, RevolveFeature,
    RevolveFeatureInput, RevolveFeatures, RevolveProfileItem, RevolveState, RevolveToEntity,
    add_revolve, compute_revolve, create_revolve_input,
};
pub use rib::{
    RibComputed, RibCurve, RibFeature, RibFeatureInput, RibFeatures, RibPullDirection, RibState,
    add_rib, compute_rib, create_rib_input,
};
pub use rollback::RollBackState;
pub use ruled_surface::{
    BRepEdgeRef, RuledSurfaceComputed, RuledSurfaceCornerTypes, RuledSurfaceDirection,
    RuledSurfaceFeature, RuledSurfaceFeatureInput, RuledSurfaceFeatures, RuledSurfaceProfile,
    RuledSurfaceState, RuledSurfaceTypes, add_ruled_surface, compute_ruled_surface,
    create_ruled_surface_input,
};
pub use scale::{
    ScaleComputed, ScaleFeature, ScaleFeatureInput, ScaleFeatures, ScaleInputEntity, ScalePoint,
    ScaleState, ScaledBody, add_scale, compute_scale, create_scale_input,
};
pub use shell::{
    ShellComputed, ShellFeature, ShellFeatureInput, ShellFeatures, ShellInputEntity, ShellState,
    ShellTypes, ShelledBody, SortedShellInput, add_shell, compute_shell, create_shell_input,
    sort_shell_input,
};
pub use sphere_torus::{SphereFeature, SphereFeatures, TorusFeature, TorusFeatures};
pub use split::{
    SplitBodyFeature, SplitBodyFeatureInput, SplitBodyFeatures, SplitBodyState, SplitFaceDirection,
    SplitFaceFeature, SplitFaceFeatureInput, SplitFaceFeatures, SplitFaceSplitTypes,
    SplitFaceState, SplitTool, SplitToolSource, add_split_body, add_split_face,
};
pub use stitch::{StitchFeature, StitchFeatureInput, StitchFeatures, StitchState, add_stitch};
pub use surface_delete_face::{
    SurfaceDeleteFaceFeature, SurfaceDeleteFaceFeatures, SurfaceDeleteFaceState,
    add_surface_delete_face,
};
pub use sweep::{
    ConstructionAxisId, SweepAxisSource, SweepExtentTypes, SweepFeature, SweepFeatureInput,
    SweepFeatures, SweepOrientationTypes, SweepProfile, SweepProfileMember,
    SweepProfileScalingOptions, SweepSolidOrientationTypes, SweepState, add_sweep,
};
pub use thicken::{
    ThickenFeature, ThickenFeatureInput, ThickenFeatures, ThickenState, ThickenTypes, add_thicken,
};
pub use trim::{
    TrimBRepCells, TrimFeature, TrimFeatureInput, TrimFeatures, TrimRequest, TrimState, TrimTool,
    add_trim,
};
pub use unstitch::{
    UnstitchEntity, UnstitchFeature, UnstitchFeatures, UnstitchState, add_unstitch,
};
pub use untrim::{
    UntrimFeature, UntrimFeatureInput, UntrimFeatures, UntrimLoopTypes, UntrimState, add_untrim,
};
pub use volumetric::{
    VolumetricBoundaryBody, VolumetricCustomEntity, VolumetricCustomFeature,
    VolumetricCustomFeatureInput, VolumetricCustomFeatures, VolumetricCustomState,
    VolumetricMeshRefinementTypes, VolumetricMeshingApproachTypes, VolumetricModelFeature,
    VolumetricModelFeatureInput, VolumetricModelFeatures, VolumetricModelState,
    VolumetricModelToMeshFeature, VolumetricModelToMeshFeatureInput, VolumetricModelToMeshFeatures,
    VolumetricModelToMeshState, add_volumetric_custom, add_volumetric_model,
    add_volumetric_model_to_mesh, forget_boundary_body, forget_volumetric_model,
    record_boundary_body, record_volumetric_model,
};
pub use web::{RibWebExtentTypes, WebFeature, WebFeatureInput, WebFeatures, WebState, add_web};
