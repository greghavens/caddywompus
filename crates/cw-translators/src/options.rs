//! The ATF option classes with their settled defaults (translators-and-derivatives.md §3).
//!
//! Each struct's `Default` is the constructor of the reference option class: the values a
//! run uses when the per-format translator does not set the option.

use crate::atf::settings::{FlattenSettings, TessellationSettings, UnitScaleSettings};

/// `ApplicationProtocalEnum` dispatch of the STEP writer (§3): value 2 (and no options at
/// all) select AP214, 3 selects AP242 and **every other value** AP203 edition 2.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum StepProtocol {
    /// AP203 edition 2 (`CONFIG_CONTROL_DESIGN`).
    Ap203e2,
    /// AP214 (`AUTOMOTIVE_DESIGN`).
    Ap214,
    /// AP242 (`AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF`).
    Ap242,
}

impl StepProtocol {
    /// The exporter an `ApplicationProtocal` value selects; out-of-range values do not
    /// fail, they silently select AP203e2.
    #[must_use]
    pub const fn from_value(value: i32) -> Self {
        match value {
            2 => Self::Ap214,
            3 => Self::Ap242,
            _ => Self::Ap203e2,
        }
    }
}

/// `ATF::STEPConsumerOptions` (`atf_step_consumer`).
#[derive(Clone, Debug, PartialEq)]
pub struct StepConsumerOptions {
    /// `WantLayer` (the Na STEP exporter forces false).
    pub want_layer: bool,
    /// `WantCurveASMConversion`.
    pub want_curve_asm_conversion: bool,
    /// `WantCompression`: write the compressed `step-zip` form.
    pub want_compression: bool,
    /// `Tolerance`: the `DISTANCE_ACCURACY_VALUE` uncertainty, in the length unit.
    pub tolerance: f64,
    /// `Authorization`.
    pub authorization: String,
    /// `Author`.
    pub author: String,
    /// `Organizaton` (sic).
    pub organization: String,
    /// `Description`.
    pub description: String,
    /// `OriginatingSystem`.
    pub originating_system: String,
    /// `ApplicationProtocal` (sic): 2 = AP214.
    pub application_protocol: i32,
    /// `ConsumeGeometricSet`: 1 (the default) maps no container; 0 maps containers with
    /// the default mapping type; 2 and 3 select container-mapping types 4 and 5 (see
    /// [`step_container_mapping`]).
    pub consume_geometric_set: i32,
    /// `KeepNestingInConsumingGeometricSet`.
    pub keep_nesting_in_consuming_geometric_set: bool,
    /// `WantSemanticPMI`.
    pub want_semantic_pmi: bool,
    /// `SplitAllPeriodicSurfaces`.
    pub split_all_periodic_surfaces: bool,
    /// `PMIGraphicPresentation`: 1 and 3 write the tessellated presentation (a
    /// triangulated surface set), 2 the polyline/curve presentation.
    pub pmi_graphic_presentation: i32,
    /// `FlattenSettings`.
    pub flatten: Option<FlattenSettings>,
    /// `UnitScaleSettings`.
    pub unit_scale: Option<UnitScaleSettings>,
    /// `WantNullStyle`.
    pub want_null_style: bool,
    /// `WantBodyOverrideAttribute`.
    pub want_body_override_attribute: bool,
    /// `WantPersistentTopologyIds`.
    pub want_persistent_topology_ids: bool,
}

impl Default for StepConsumerOptions {
    fn default() -> Self {
        Self {
            want_layer: true,
            want_curve_asm_conversion: true,
            want_compression: false,
            tolerance: 0.001,
            authorization: String::new(),
            author: String::new(),
            organization: String::new(),
            description: String::new(),
            originating_system: String::new(),
            application_protocol: 2,
            consume_geometric_set: 1,
            keep_nesting_in_consuming_geometric_set: false,
            want_semantic_pmi: false,
            split_all_periodic_surfaces: false,
            pmi_graphic_presentation: 2,
            flatten: None,
            unit_scale: None,
            want_null_style: true,
            want_body_override_attribute: false,
            want_persistent_topology_ids: false,
        }
    }
}

impl StepConsumerOptions {
    /// The exporter the options select.
    #[must_use]
    pub const fn protocol(&self) -> StepProtocol {
        StepProtocol::from_value(self.application_protocol)
    }
}

/// `ATF::STEPProducerOptions` (`atf_step_producer`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StepProducerOptions {
    /// `ConvertFacetedBrepToBrep`.
    pub convert_faceted_brep_to_brep: bool,
    /// `ProduceExternalFile`.
    pub produce_external_file: bool,
    /// `WantAssociativeTessellation`.
    pub want_associative_tessellation: bool,
    /// `WantConstructiveGeometry`.
    pub want_constructive_geometry: bool,
    /// `WantUserDefinedAttributes`: read user-defined attributes into the property database
    /// (validation properties follow the consumer's accepted extension ids instead).
    pub want_user_defined_attributes: bool,
}

impl Default for StepProducerOptions {
    fn default() -> Self {
        Self {
            convert_faceted_brep_to_brep: false,
            produce_external_file: true,
            want_associative_tessellation: true,
            want_constructive_geometry: true,
            want_user_defined_attributes: false,
        }
    }
}

/// `DWGIGESDrawingOptions` (`atf_dwg_iges_extension_data`, §5.6): the 2D drawing exchange
/// options; held by pointer, `None` means drawings are not exchanged.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DwgIgesDrawingOptions {
    /// Map radius dimensions (default on).
    pub radius_dimension_mapping: bool,
    /// The group mapping (default 1).
    pub group_mapping: i32,
    /// Text font name → IGES text font number.
    pub text_fonts: Vec<(String, i32)>,
    /// The text font used for names not in the table (default 1).
    pub default_text_font: i32,
    /// Line font name → IGES line pattern number.
    pub line_fonts: Vec<(String, i32)>,
    /// The line pattern used for names not in the table (default 2).
    pub default_line_pattern: i32,
}

impl Default for DwgIgesDrawingOptions {
    fn default() -> Self {
        Self {
            radius_dimension_mapping: true,
            group_mapping: 1,
            text_fonts: Vec::new(),
            default_text_font: 1,
            line_fonts: Vec::new(),
            default_line_pattern: 2,
        }
    }
}

impl DwgIgesDrawingOptions {
    /// Sets (or replaces) the IGES text font of a font name.
    pub fn set_text_font(&mut self, name: &str, font: i32) {
        match self.text_fonts.iter_mut().find(|(n, _)| n == name) {
            Some(e) => e.1 = font,
            None => self.text_fonts.push((name.to_string(), font)),
        }
    }

    /// Sets (or replaces) the IGES line pattern of a line font name.
    pub fn set_line_font(&mut self, name: &str, pattern: i32) {
        match self.line_fonts.iter_mut().find(|(n, _)| n == name) {
            Some(e) => e.1 = pattern,
            None => self.line_fonts.push((name.to_string(), pattern)),
        }
    }

    /// The IGES text font of a font name (the default font for unknown names).
    #[must_use]
    pub fn text_font(&self, name: &str) -> i32 {
        self.text_fonts
            .iter()
            .find(|(n, _)| n == name)
            .map_or(self.default_text_font, |e| e.1)
    }

    /// The IGES line pattern of a line font name (the default pattern for unknown names).
    #[must_use]
    pub fn line_pattern(&self, name: &str) -> i32 {
        self.line_fonts
            .iter()
            .find(|(n, _)| n == name)
            .map_or(self.default_line_pattern, |e| e.1)
    }

    /// True when the line font name has a definition.
    #[must_use]
    pub fn has_line_font(&self, name: &str) -> bool {
        self.line_fonts.iter().any(|(n, _)| n == name)
    }
}

/// The container mapping the STEP writer applies for a `ConsumeGeometricSet` value:
/// `None` for 1 (no mapping), `Some(None)` for 0 (mapping on, default type), `Some(Some(4))`
/// for 2 and `Some(Some(5))` for 3.
#[must_use]
pub fn step_container_mapping(value: i32) -> Option<Option<i32>> {
    match value {
        0 => Some(None),
        2 => Some(Some(4)),
        3 => Some(Some(5)),
        _ => None,
    }
}

/// The container mapping of the IGES writer: 0 (the default) none, 1 type 4, 2 type 5.
#[must_use]
pub fn iges_container_mapping(value: i32) -> Option<i32> {
    match value {
        1 => Some(4),
        2 => Some(5),
        _ => None,
    }
}

/// `ATF::IGESConsumerOptions` (`atf_iges_consumer`).
#[derive(Clone, Debug, PartialEq)]
pub struct IgesConsumerOptions {
    /// `WantCurveASMConversion`.
    pub want_curve_asm_conversion: bool,
    /// `WantSolidLayer`.
    pub want_solid_layer: bool,
    /// `WantSketchLayer`.
    pub want_sketch_layer: bool,
    /// `WantGroupBrepOutput`.
    pub want_group_brep_output: bool,
    /// `Tolerance`.
    pub tolerance: f64,
    /// `SolidOutputType`: 1 (default) a manifold solid B-Rep object (entity 186 with
    /// shells 514, faces 510, loops 508, edge and vertex lists 504/502); 0 the surfaces in
    /// an unordered group (402); 2 wireframe (lines 110 and curves).
    pub solid_output_type: i32,
    /// `SheetOutputType`: 0 (default) surfaces; 1 shell/face B-Rep (514/510/508); 2
    /// wireframe.
    pub sheet_output_type: i32,
    /// `SurfaceOutputType`: 0 (default) bounded surfaces (143 with boundaries 141); 1
    /// trimmed surfaces (144 with curves on surface 142); 2 wireframe (also for sheets).
    pub surface_output_type: i32,
    /// `SolidFaceType`: 0 (default) writes analytic surfaces as NURBS (128) in 186
    /// output; nonzero keeps analytic and revolved surfaces.
    pub solid_face_type: i32,
    /// `SheetFaceType` (as `SolidFaceType`, for sheets).
    pub sheet_face_type: i32,
    /// `StartSection`: free text of the IGES start section.
    pub start_section: String,
    /// `WantDWGDrawing`.
    pub want_dwg_drawing: Option<DwgIgesDrawingOptions>,
    /// `ConsumeGeometricSet`.
    pub consume_geometric_set: i32,
    /// `KeepNestingInConsumingGeometricSet`.
    pub keep_nesting_in_consuming_geometric_set: bool,
    /// `UseSourceToleranceAsMinResolution`.
    pub use_source_tolerance_as_min_resolution: bool,
    /// `SplitClosedEdge`.
    pub split_closed_edge: bool,
    /// `SplitAllPeriodicSurfaces`.
    pub split_all_periodic_surfaces: bool,
    /// `FlattenSettings`.
    pub flatten: Option<FlattenSettings>,
    /// `UnitScaleSettings`.
    pub unit_scale: Option<UnitScaleSettings>,
}

impl Default for IgesConsumerOptions {
    fn default() -> Self {
        Self {
            want_curve_asm_conversion: true,
            want_solid_layer: false,
            want_sketch_layer: false,
            want_group_brep_output: false,
            tolerance: 0.001,
            solid_output_type: 1,
            sheet_output_type: 0,
            surface_output_type: 0,
            solid_face_type: 0,
            sheet_face_type: 0,
            start_section: String::new(),
            want_dwg_drawing: None,
            consume_geometric_set: 0,
            keep_nesting_in_consuming_geometric_set: false,
            use_source_tolerance_as_min_resolution: false,
            split_closed_edge: false,
            split_all_periodic_surfaces: false,
            flatten: None,
            unit_scale: None,
        }
    }
}

/// `ATF::IGESProducerOptions`: every flag false, no drawing options.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct IgesProducerOptions {
    /// `WantGeometryUsedAsAnnotation`.
    pub want_geometry_used_as_annotation: bool,
    /// `WantGeometryUsedAsParametric`.
    pub want_geometry_used_as_parametric: bool,
    /// `WantGeometryUsedAsConstruction`.
    pub want_geometry_used_as_construction: bool,
    /// `WantGeometryUsedAsDefinition`.
    pub want_geometry_used_as_definition: bool,
    /// `KeepNestedGroup`.
    pub keep_nested_group: bool,
    /// `WantTransformationAsWorkPlane`.
    pub want_transformation_as_work_plane: bool,
    /// `WantUnboundedPlaneAsWorkPlane`.
    pub want_unbounded_plane_as_work_plane: bool,
    /// `WantIGESDrawing`.
    pub want_iges_drawing: Option<DwgIgesDrawingOptions>,
}

/// `ATF::DwgConsumerOptions` (`atf_dwg_consumer`). Its flatten and unit-scale accessors
/// always return none.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DwgConsumerOptions {
    /// `ExportVersion` (`DwgVersionEnum`, see [`crate::formats::dwg::dwg_version_code`]).
    pub export_version: i32,
    /// `WantMeshes`: meshes go to the layer `ATF$Meshes`.
    pub want_meshes: bool,
    /// `WantMeshesOnFrozenLayer`.
    pub want_meshes_on_frozen_layer: bool,
    /// The frozen mesh layer name.
    pub meshes_frozen_layer_name: String,
    /// `WantInvisibilityPerObject`.
    pub want_invisibility_per_object: bool,
    /// `WantInvisibleObjectsOnFrozenLayer`.
    pub want_invisible_objects_on_frozen_layer: bool,
    /// The frozen invisible-object layer name.
    pub invisible_frozen_layer_name: String,
    /// `WantKeepPartHierarchy`.
    pub want_keep_part_hierarchy: bool,
    /// `WantConvertImageAsOLEObject`.
    pub want_convert_image_as_ole_object: bool,
    /// `InsertionUnit`: the `$INSUNITS` value.
    pub insertion_unit: i32,
}

impl Default for DwgConsumerOptions {
    fn default() -> Self {
        Self {
            export_version: 0,
            want_meshes: true,
            want_meshes_on_frozen_layer: false,
            meshes_frozen_layer_name: String::new(),
            want_invisibility_per_object: true,
            want_invisible_objects_on_frozen_layer: false,
            invisible_frozen_layer_name: String::new(),
            want_keep_part_hierarchy: false,
            want_convert_image_as_ole_object: false,
            insertion_unit: 0,
        }
    }
}

/// `ATF::FBXConsumerOptions` (`atf_fbx_consumer`).
#[derive(Clone, Debug, PartialEq)]
pub struct FbxConsumerOptions {
    /// `WantHierarchy`.
    pub want_hierarchy: bool,
    /// `WantTransform`.
    pub want_transform: bool,
    /// `WantDisableSimplification`.
    pub want_disable_simplification: bool,
    /// `WantDisableHealing`.
    pub want_disable_healing: bool,
    /// `WantPreserveSurfaceParam`.
    pub want_preserve_surface_param: bool,
    /// `WantZUpAxis`.
    pub want_z_up_axis: bool,
    /// `WantBinary`.
    pub want_binary: bool,
    /// `WantCurveASMConversion`.
    pub want_curve_asm_conversion: bool,
    /// `FBXFileVersion` (see [`fbx_version_string`]).
    pub fbx_file_version: i32,
    /// `WantASMTesselation`.
    pub want_asm_tessellation: bool,
    /// The tessellation settings (none by default).
    pub tessellation: Option<TessellationSettings>,
    /// `TextureFileType`.
    pub texture_file_type: i32,
    /// `WantCamera`.
    pub want_camera: bool,
    /// `WantLight`.
    pub want_light: bool,
    /// `WantBookMark`.
    pub want_bookmark: bool,
    /// `UnitScaleSettings`.
    pub unit_scale: Option<UnitScaleSettings>,
}

impl Default for FbxConsumerOptions {
    fn default() -> Self {
        Self {
            want_hierarchy: true,
            want_transform: true,
            want_disable_simplification: true,
            want_disable_healing: false,
            want_preserve_surface_param: true,
            want_z_up_axis: true,
            want_binary: true,
            want_curve_asm_conversion: true,
            fbx_file_version: 10,
            want_asm_tessellation: false,
            tessellation: None,
            texture_file_type: 1,
            want_camera: true,
            want_light: true,
            want_bookmark: true,
            unit_scale: None,
        }
    }
}

/// The FBX SDK file-format version string of an `FBXFileVersion` value (§6.4): 0–6, 8,
/// 9 and 10 are tabulated; 7 and every other value give `FBX201600`.
#[must_use]
pub const fn fbx_version_string(version: i32) -> &'static str {
    match version {
        0 => "FBX200611",
        1 => "FBX200900",
        2 => "FBX201000",
        3 => "FBX201100",
        4 => "FBX201200",
        5 => "FBX201300",
        6 => "FBX201400",
        8 => "FBX201800",
        9 => "FBX201900",
        10 => "FBX202000",
        _ => "FBX201600",
    }
}

/// `ATF::FBXProducerOptions`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FbxProducerOptions {
    /// `TriangulateMeshes`.
    pub triangulate_meshes: bool,
    /// `WantHierarchy`.
    pub want_hierarchy: bool,
    /// `WantZUpAxis`.
    pub want_z_up_axis: bool,
}

impl Default for FbxProducerOptions {
    fn default() -> Self {
        Self {
            triangulate_meshes: true,
            want_hierarchy: true,
            want_z_up_axis: true,
        }
    }
}

/// `ATF::STLConsumerOptions` (inlined constructor).
#[derive(Clone, Debug, PartialEq)]
pub struct StlConsumerOptions {
    /// `WantBinary`.
    pub want_binary: bool,
    /// `WantASMTessellation`.
    pub want_asm_tessellation: bool,
    /// `WantColor`.
    pub want_color: bool,
    /// `FileSaveMode` (0 = one file).
    pub file_save_mode: i32,
    /// A fresh tessellation settings object.
    pub tessellation: Option<TessellationSettings>,
    /// `FlattenSettings`.
    pub flatten: Option<FlattenSettings>,
    /// `UnitScaleSettings`.
    pub unit_scale: Option<UnitScaleSettings>,
}

impl Default for StlConsumerOptions {
    fn default() -> Self {
        Self {
            want_binary: true,
            want_asm_tessellation: true,
            want_color: true,
            file_save_mode: 0,
            tessellation: Some(TessellationSettings::default()),
            flatten: None,
            unit_scale: None,
        }
    }
}

/// `ATF::STLProducerOptions`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StlProducerOptions {
    /// `WantColor`.
    pub want_color: bool,
    /// `ColorSchema`: 0 reads the Materialise Magics layout (red in bits 0–4, a `COLOR=`
    /// header), 1 the VisCAM/SolidView layout (red in bits 10–14).
    pub color_schema: i32,
    /// `UnitType`: 0 is "no unit", read as centimetres.
    pub unit_type: i32,
}

impl StlProducerOptions {
    /// The settled defaults: colour on, schema 0, unit 0.
    #[must_use]
    pub fn new() -> Self {
        Self {
            want_color: true,
            color_schema: 0,
            unit_type: 0,
        }
    }
}

/// `ATF::OBJConsumerOptions` (inlined constructor).
#[derive(Clone, Debug, PartialEq)]
pub struct ObjConsumerOptions {
    /// `WantASMTessellation`.
    pub want_asm_tessellation: bool,
    /// `WantKeepFaceSegments`: one group per source face.
    pub want_keep_face_segments: bool,
    /// `FileSaveMode`.
    pub file_save_mode: i32,
    /// A fresh tessellation settings object.
    pub tessellation: Option<TessellationSettings>,
    /// `WantNormalizedMeshNormal`.
    pub want_normalized_mesh_normal: bool,
    /// `UnitScaleSettings`.
    pub unit_scale: Option<UnitScaleSettings>,
}

impl Default for ObjConsumerOptions {
    fn default() -> Self {
        Self {
            want_asm_tessellation: true,
            want_keep_face_segments: false,
            file_save_mode: 0,
            tessellation: Some(TessellationSettings::default()),
            want_normalized_mesh_normal: false,
            unit_scale: None,
        }
    }
}

/// `ATF::OBJProducerOptions`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ObjProducerOptions {
    /// `RespectHierarchy` (`HierarchyTypeEnum`): 0 one mesh for the file, 1 one mesh per
    /// group, 2 one mesh per object; see [`crate::formats::obj::read_obj`].
    pub respect_hierarchy: i32,
    /// `UnitType`.
    pub unit_type: i32,
    /// How polygons are read: 0 splits them into triangles, 2 keeps each polygon
    /// (as the fan of its triangles with its size recorded).
    pub polygon_mode: i32,
}

/// `ATF::C3MFConsumerOptions` (inlined constructor).
#[derive(Clone, Debug, PartialEq)]
pub struct C3mfConsumerOptions {
    /// Byte 0 (no exported getter): 1.
    pub reserved_flag: bool,
    /// `WantASMTessellation`.
    pub want_asm_tessellation: bool,
    /// `WantColor`.
    pub want_color: bool,
    /// `WantTexture`.
    pub want_texture: bool,
    /// `Want3MFComponentStructure`.
    pub want_3mf_component_structure: bool,
    /// `WantExportIfNoMesh`.
    pub want_export_if_no_mesh: bool,
    /// `WantUsePartStyle`.
    pub want_use_part_style: bool,
    /// `WantUseMeshStyle`.
    pub want_use_mesh_style: bool,
    /// `ResolutionType`: 0 low, 1 medium, 2 high, 3 custom (the supplied tessellation
    /// settings as they are); see [`crate::formats::tmf::resolution_settings`].
    pub resolution_type: i32,
    /// A fresh tessellation settings object.
    pub tessellation: Option<TessellationSettings>,
    /// `FlattenSettings`.
    pub flatten: Option<FlattenSettings>,
    /// Unit-scale settings created with scaling on, type 1 and target 14 (mm).
    pub unit_scale: Option<UnitScaleSettings>,
    /// `OverrideLib3mfPath`.
    pub override_lib3mf_path: String,
    /// `PathToThumbnail`.
    pub path_to_thumbnail: String,
}

impl Default for C3mfConsumerOptions {
    fn default() -> Self {
        Self {
            reserved_flag: true,
            want_asm_tessellation: true,
            want_color: true,
            want_texture: true,
            want_3mf_component_structure: false,
            want_export_if_no_mesh: true,
            want_use_part_style: true,
            want_use_mesh_style: true,
            resolution_type: 3,
            tessellation: Some(TessellationSettings::default()),
            flatten: None,
            unit_scale: Some(UnitScaleSettings {
                want_unit_scale: true,
                unit_scale_type: 1,
                constant_target_unit: 14,
            }),
            override_lib3mf_path: String::new(),
            path_to_thumbnail: String::new(),
        }
    }
}

/// `ATF::C3MFProducerOptions`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct C3mfProducerOptions {
    /// `UnitType`.
    pub unit_type: i32,
    /// `WantMergeModel`.
    pub want_merge_model: bool,
    /// `WantMetaData`.
    pub want_metadata: bool,
    /// `WantColor`.
    pub want_color: bool,
    /// `WantMaterial`.
    pub want_material: bool,
    /// `WantTexture`.
    pub want_texture: bool,
    /// Byte 6 (no getter): 1.
    pub reserved_flag: bool,
    /// `OverrideLib3mfPath`.
    pub override_lib3mf_path: String,
}

impl Default for C3mfProducerOptions {
    fn default() -> Self {
        Self {
            unit_type: 0,
            want_merge_model: false,
            want_metadata: true,
            want_color: true,
            want_material: true,
            want_texture: true,
            reserved_flag: true,
            override_lib3mf_path: String::new(),
        }
    }
}

/// `ATF::SATConsumerOptions` (`atf_sat_consumer`; version rules in [`crate::formats::sat`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SatConsumerOptions {
    /// `SATVersionEnumVal` (the ASM major version).
    pub sat_version: i32,
    /// `IsBinary`.
    pub is_binary: bool,
    /// `DisableEdgeSplitAndMerge`.
    pub disable_edge_split_and_merge: bool,
    /// `DisableFaceSplitAndMerge`.
    pub disable_face_split_and_merge: bool,
    /// `AllowBlendSurfaceCreation`.
    pub allow_blend_surface_creation: bool,
    /// `WantProECustomAttribute`.
    pub want_proe_custom_attribute: bool,
    /// `WantOverrideStyleWithMaterialStyle`.
    pub want_override_style_with_material_style: bool,
}

impl Default for SatConsumerOptions {
    fn default() -> Self {
        Self {
            sat_version: 7,
            is_binary: false,
            disable_edge_split_and_merge: false,
            disable_face_split_and_merge: false,
            allow_blend_surface_creation: false,
            want_proe_custom_attribute: true,
            want_override_style_with_material_style: false,
        }
    }
}

/// `ATF::SATProducerOptions`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SatProducerOptions {
    /// `BackUpPartLengthUnit` (13 = cm).
    pub backup_part_length_unit: i32,
    /// `WantRestoreInsecureASMFiles`.
    pub want_restore_insecure_asm_files: bool,
    /// `OverrideLengthUnit` (0 = none).
    pub override_length_unit: i32,
}

impl Default for SatProducerOptions {
    fn default() -> Self {
        Self {
            backup_part_length_unit: 13,
            want_restore_insecure_asm_files: false,
            override_length_unit: 0,
        }
    }
}

/// `ATF::XMLProducerOptions` (the diagnostic ATF XML reader, §6.6).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct XmlProducerOptions {
    /// `WantRestoreInsecureASMFiles`.
    pub want_restore_insecure_asm_files: bool,
}

/// `ATF::P21CuttingToolProducerOption` (ISO 13399 tool data).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct P21CuttingToolProducerOption {
    /// `RoseErrorReporterMaxCount`.
    pub error_reporter_max_count: i32,
    /// `RoseErrorReporterThreshold`.
    pub error_reporter_threshold: i32,
}

impl Default for P21CuttingToolProducerOption {
    fn default() -> Self {
        Self {
            error_reporter_max_count: 10,
            error_reporter_threshold: 2,
        }
    }
}

/// The USD writer options (`atf_usd_consumer`, §3): ASM tessellation and high-quality
/// texture baking on, face-style priority and USDZ structure preservation off, geometry
/// type 2, scaling on in mode 2 with constant target 13 (cm).
#[derive(Clone, Debug, PartialEq)]
pub struct UsdConsumerOptions {
    /// ASM tessellation.
    pub want_asm_tessellation: bool,
    /// `SetEnableHighQualityTextureBakingOption`.
    pub high_quality_texture_baking: bool,
    /// `SetFaceStyleWithHigherPriorityOption`.
    pub face_style_with_higher_priority: bool,
    /// USDZ structure preservation.
    pub preserve_usdz_structure: bool,
    /// Geometry type.
    pub geometry_type: i32,
    /// Unit scaling.
    pub unit_scale: UnitScaleSettings,
    /// Tessellation settings.
    pub tessellation: TessellationSettings,
}

impl Default for UsdConsumerOptions {
    fn default() -> Self {
        Self {
            want_asm_tessellation: true,
            high_quality_texture_baking: true,
            face_style_with_higher_priority: false,
            preserve_usdz_structure: false,
            geometry_type: 2,
            unit_scale: UnitScaleSettings {
                want_unit_scale: true,
                unit_scale_type: 2,
                constant_target_unit: 13,
            },
            tessellation: TessellationSettings::default(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drawing_options_and_container_mappings() {
        let mut d = DwgIgesDrawingOptions::default();
        assert!(d.radius_dimension_mapping);
        assert_eq!(
            (d.group_mapping, d.text_font("x"), d.line_pattern("x")),
            (1, 1, 2)
        );
        d.set_line_font("DASHED", 5);
        d.set_line_font("DASHED", 6);
        d.set_text_font("Arial", 3);
        assert_eq!((d.line_pattern("DASHED"), d.text_font("Arial")), (6, 3));
        assert!(d.has_line_font("DASHED") && !d.has_line_font("CENTER"));
        assert_eq!(d.line_fonts.len(), 1);
        assert_eq!(step_container_mapping(1), None);
        assert_eq!(step_container_mapping(0), Some(None));
        assert_eq!(step_container_mapping(3), Some(Some(5)));
        assert_eq!(iges_container_mapping(0), None);
        assert_eq!(iges_container_mapping(1), Some(4));
    }

    #[test]
    fn step_protocol_dispatch() {
        assert_eq!(StepProtocol::from_value(2), StepProtocol::Ap214);
        assert_eq!(StepProtocol::from_value(3), StepProtocol::Ap242);
        for v in [0, 1, 4, 99, -1] {
            assert_eq!(StepProtocol::from_value(v), StepProtocol::Ap203e2);
        }
        let o = StepConsumerOptions::default();
        assert_eq!(o.protocol(), StepProtocol::Ap214);
        assert!(o.want_layer && o.want_null_style && !o.want_semantic_pmi);
        assert_eq!(o.tolerance, 0.001);
        assert_eq!(o.pmi_graphic_presentation, 2);
    }

    #[test]
    fn fbx_version_table() {
        assert_eq!(fbx_version_string(10), "FBX202000");
        assert_eq!(fbx_version_string(0), "FBX200611");
        assert_eq!(fbx_version_string(7), "FBX201600");
        assert_eq!(fbx_version_string(11), "FBX201600");
        assert_eq!(fbx_version_string(-3), "FBX201600");
        assert_eq!(FbxConsumerOptions::default().fbx_file_version, 10);
    }

    #[test]
    fn mesh_writer_defaults() {
        let stl = StlConsumerOptions::default();
        assert!(stl.want_binary && stl.want_color && stl.want_asm_tessellation);
        let tmf = C3mfConsumerOptions::default();
        assert_eq!(tmf.resolution_type, 3);
        assert_eq!(tmf.unit_scale.unwrap().constant_target_unit, 14);
        assert!(!tmf.want_3mf_component_structure);
        let p = C3mfProducerOptions::default();
        assert!(p.want_metadata && !p.want_merge_model);
        assert_eq!(SatConsumerOptions::default().sat_version, 7);
        assert_eq!(SatProducerOptions::default().backup_part_length_unit, 13);
        assert!(StlProducerOptions::new().want_color);
        assert_eq!(
            P21CuttingToolProducerOption::default().error_reporter_max_count,
            10
        );
        let usd = UsdConsumerOptions::default();
        assert_eq!(usd.unit_scale.unit_scale_type, 2);
        assert_eq!(usd.geometry_type, 2);
        let dwg = DwgConsumerOptions::default();
        assert!(dwg.want_meshes && dwg.want_invisibility_per_object);
        let iges = IgesConsumerOptions::default();
        assert_eq!(iges.solid_output_type, 1);
        assert!(iges.want_dwg_drawing.is_none());
    }
}
