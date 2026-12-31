//! The design-side bridge (translators-and-derivatives.md §4, ui-commands-file-io.md §9.6):
//! the Neutron producer that presents a design to the pipeline on export, and the Neutron
//! and Fusion consumers that turn a translated universe into design data on import.
//!
//! The design crate is not part of this build, so the bridge works on [`LocalDesign`], a
//! small local stand-in carrying exactly what the translators read and write: components
//! with bodies (B-Rep, mesh, T-spline limit mesh), sketches, construction geometry,
//! annotations, named views and occurrences. A later integration maps the real design
//! model onto it.

use std::collections::HashMap;

use cw_brep::{BRepBody, TemporaryBRepManager};
use cw_geom::Curve3D;
use cw_math::{BoundingBox3, Matrix4, Point3, Vector3};
use cw_topology::Topology;

use crate::atf::extension::{ExtensionData, ExtensionIdSet};
use crate::atf::model::{
    AtfData, AtfMesh, AtfNode, Camera, FileProperties, NodeId, ObjectKind, RenderStyle, Rgba,
    Universe, mul,
};
use crate::atf::processor::{
    ConsumeContext, Consumer, ConsumptionReturn, EventManager, Producer, Severity,
};
use crate::atf::settings::TessellationSettings;
use crate::error::{Result, TranslatorError};
use crate::ext::physical_material::{
    PHYSICAL_MATERIAL_TYPE_ID, PhysicalMaterialDefinition, PhysicalMaterialExtensionData2,
};
use crate::tess;
use crate::units::AtfUnit;

// ---------------------------------------------------------------------------
// The local design stand-in.

/// The geometry of a design body.
#[derive(Clone, Debug)]
pub enum BodyGeometry {
    /// A boundary-representation body.
    Brep(Box<BRepBody>),
    /// A mesh body.
    Mesh(AtfMesh),
    /// A T-spline body, carried as its limit-surface mesh.
    TSpline(AtfMesh),
}

/// A body of a component.
#[derive(Clone, Debug)]
pub struct DesignBody {
    /// The body name.
    pub name: String,
    /// The geometry.
    pub geometry: BodyGeometry,
    /// Solid (true) or surface body (B-Rep only).
    pub solid: bool,
    /// Visibility.
    pub visible: bool,
    /// Marked for export (the `exportOnlyFlaggedBodies` filter).
    pub flagged_for_export: bool,
    /// The appearance colour, when one is assigned.
    pub appearance: Option<Rgba>,
    /// The appearance's name, when it is known.
    pub appearance_name: Option<String>,
    /// The physical material name, when one is assigned.
    pub material: Option<String>,
    /// The body's physical material definition (its own, or its component's), when known.
    pub physical_material: Option<PhysicalMaterialDefinition>,
    /// User attributes as (name, value) pairs.
    pub attributes: Vec<(String, String)>,
    /// The session-temporary id.
    pub temp_id: u32,
}

impl DesignBody {
    /// A visible, unflagged body with no appearance, material or attributes.
    #[must_use]
    pub fn new(name: impl Into<String>, geometry: BodyGeometry) -> Self {
        let solid = matches!(geometry, BodyGeometry::Brep(_));
        Self {
            name: name.into(),
            geometry,
            solid,
            visible: true,
            flagged_for_export: false,
            appearance: None,
            appearance_name: None,
            material: None,
            physical_material: None,
            attributes: Vec::new(),
            temp_id: 0,
        }
    }
}

/// A sketch of a component (curves and points in component space).
#[derive(Clone, Debug)]
pub struct DesignSketch {
    /// The sketch name.
    pub name: String,
    /// The sketch plane placement.
    pub transform: Matrix4,
    /// The curves.
    pub curves: Vec<Curve3D>,
    /// The points.
    pub points: Vec<Point3>,
    /// Visibility.
    pub visible: bool,
}

/// A construction (work) feature.
#[derive(Clone, Debug, PartialEq)]
pub enum Construction {
    /// A plane through `origin` with unit `normal` and in-plane `x_axis`.
    Plane {
        /// Origin.
        origin: Point3,
        /// Normal.
        normal: Vector3,
        /// X direction.
        x_axis: Vector3,
    },
    /// An axis.
    Axis {
        /// Origin.
        origin: Point3,
        /// Direction.
        direction: Vector3,
    },
    /// A point.
    Point(Point3),
}

/// A named construction feature.
#[derive(Clone, Debug, PartialEq)]
pub struct DesignConstruction {
    /// The name.
    pub name: String,
    /// The geometry.
    pub geometry: Construction,
    /// Visibility.
    pub visible: bool,
}

/// A text annotation (product manufacturing information note).
#[derive(Clone, Debug, PartialEq)]
pub struct DesignAnnotation {
    /// The note text.
    pub text: String,
    /// The anchor point.
    pub position: Point3,
}

/// A named view.
#[derive(Clone, Debug, PartialEq)]
pub struct DesignView {
    /// The view name.
    pub name: String,
    /// The camera.
    pub camera: Camera,
    /// True for the active view.
    pub active: bool,
}

/// An occurrence: a placed reference to a component.
#[derive(Clone, Debug, PartialEq)]
pub struct DesignOccurrence {
    /// The occurrence name.
    pub name: String,
    /// The placed component (index into [`LocalDesign::components`]).
    pub component: usize,
    /// The placement in the parent component.
    pub transform: Matrix4,
    /// Visibility.
    pub visible: bool,
    /// True for an external reference (another design inserted by reference).
    pub is_external: bool,
}

/// A component.
#[derive(Clone, Debug, Default)]
pub struct DesignComponent {
    /// The component name.
    pub name: String,
    /// The bodies.
    pub bodies: Vec<DesignBody>,
    /// The sketches.
    pub sketches: Vec<DesignSketch>,
    /// Construction geometry.
    pub construction: Vec<DesignConstruction>,
    /// Annotations.
    pub annotations: Vec<DesignAnnotation>,
    /// Named views.
    pub views: Vec<DesignView>,
    /// Child occurrences.
    pub occurrences: Vec<DesignOccurrence>,
    /// The component's physical material definition, when it has one.
    pub physical_material: Option<PhysicalMaterialDefinition>,
}

impl DesignComponent {
    /// An empty component.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Self::default()
        }
    }
}

/// The local design stand-in: components (index 0 is the root), the length unit, the
/// document camera and the file properties.
#[derive(Clone, Debug)]
pub struct LocalDesign {
    /// The design name.
    pub name: String,
    /// The display length unit.
    pub length_unit: AtfUnit,
    /// The components; index 0 is the root component.
    pub components: Vec<DesignComponent>,
    /// The active camera.
    pub camera: Option<Camera>,
    /// The document properties.
    pub properties: FileProperties,
}

impl LocalDesign {
    /// A design with an empty root component named after the design, in centimetres.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        let name = name.into();
        Self {
            components: vec![DesignComponent::new(name.clone())],
            name,
            length_unit: AtfUnit::Centimeter,
            camera: None,
            properties: FileProperties::default(),
        }
    }

    /// The root component.
    #[must_use]
    pub fn root(&self) -> &DesignComponent {
        &self.components[0]
    }

    /// The root component, mutably.
    pub fn root_mut(&mut self) -> &mut DesignComponent {
        &mut self.components[0]
    }

    /// Adds a component and returns its index.
    pub fn add_component(&mut self, component: DesignComponent) -> usize {
        self.components.push(component);
        self.components.len() - 1
    }

    /// Every body reached from the root with its world transform, visibility (the body's
    /// own and every occurrence above it) and occurrence path. External references are
    /// skipped when `traverse_external` is false; occurrence cycles are cut.
    #[must_use]
    pub fn body_occurrences(&self, traverse_external: bool) -> Vec<BodyOccurrence> {
        let mut out = Vec::new();
        let mut path = Vec::new();
        let mut stack = vec![0];
        self.walk_bodies(
            0,
            Matrix4::IDENTITY,
            true,
            traverse_external,
            &mut path,
            &mut stack,
            &mut out,
        );
        out
    }

    #[allow(clippy::too_many_arguments)]
    fn walk_bodies(
        &self,
        component: usize,
        world: Matrix4,
        visible: bool,
        traverse_external: bool,
        path: &mut Vec<usize>,
        stack: &mut Vec<usize>,
        out: &mut Vec<BodyOccurrence>,
    ) {
        let c = &self.components[component];
        for (i, b) in c.bodies.iter().enumerate() {
            out.push(BodyOccurrence {
                component,
                body: i,
                path: path.clone(),
                world,
                visible: visible && b.visible,
            });
        }
        for (k, o) in c.occurrences.iter().enumerate() {
            if (o.is_external && !traverse_external)
                || stack.contains(&o.component)
                || o.component >= self.components.len()
            {
                continue;
            }
            path.push(k);
            stack.push(o.component);
            self.walk_bodies(
                o.component,
                mul(&world, &o.transform),
                visible && o.visible,
                traverse_external,
                path,
                stack,
                out,
            );
            stack.pop();
            path.pop();
        }
    }

    /// Resolves an occurrence path (occurrence indices from the root) to its component
    /// and accumulated transform.
    #[must_use]
    pub fn resolve_path(&self, path: &[usize]) -> Option<(usize, Matrix4)> {
        let mut component = 0;
        let mut world = Matrix4::IDENTITY;
        for &k in path {
            let o = self.components.get(component)?.occurrences.get(k)?;
            world = mul(&world, &o.transform);
            component = o.component;
        }
        Some((component, world))
    }
}

/// A body as reached through the occurrence tree.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyOccurrence {
    /// The owning component.
    pub component: usize,
    /// The body index in the component.
    pub body: usize,
    /// The occurrence indices from the root.
    pub path: Vec<usize>,
    /// The world transform.
    pub world: Matrix4,
    /// Effective visibility.
    pub visible: bool,
}

/// An occurrence path for per-body export: the occurrence indices from the root and the
/// body index in the reached component. The default (empty, no body) means the whole
/// design.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct OccurrencePath {
    /// Occurrence indices from the root.
    pub occurrences: Vec<usize>,
    /// The body index, when the path names one body.
    pub body: Option<usize>,
}

impl OccurrencePath {
    /// True for the empty path.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.occurrences.is_empty() && self.body.is_none()
    }
}

// ---------------------------------------------------------------------------
// Options.

/// The process-wide default of `markAllMeshBodyForExport` (initially false; settable).
static MARK_ALL_MESH_BODY_FOR_EXPORT_DEFAULT: std::sync::atomic::AtomicBool =
    std::sync::atomic::AtomicBool::new(false);

/// Sets the process-wide `markAllMeshBodyForExportDefault` that new producer options copy.
pub fn set_mark_all_mesh_body_for_export_default(value: bool) {
    MARK_ALL_MESH_BODY_FOR_EXPORT_DEFAULT.store(value, std::sync::atomic::Ordering::Relaxed);
}

/// The process-wide `markAllMeshBodyForExportDefault`.
#[must_use]
pub fn mark_all_mesh_body_for_export_default() -> bool {
    MARK_ALL_MESH_BODY_FOR_EXPORT_DEFAULT.load(std::sync::atomic::Ordering::Relaxed)
}

/// `Na::NeutronProducerOptions` (§4): what an exporter reads out of the design.
#[derive(Clone, Debug, PartialEq)]
pub struct NeutronProducerOptions {
    /// `exportSketchesEnabled`.
    pub export_sketches_enabled: bool,
    /// `exportAttributes`.
    pub export_attributes: bool,
    /// `preservePositionOverStructure`: per-body export keeps the body's world position.
    pub preserve_position_over_structure: bool,
    /// `exportOnlyFlaggedBodies`.
    pub export_only_flagged_bodies: bool,
    /// `surfaceTolerance`: 0 means the translator's own tolerance.
    pub surface_tolerance: f64,
    /// `outputTSplineAsMesh`.
    pub output_tspline_as_mesh: bool,
    /// `outputBRepBodyAsMesh`.
    pub output_brep_body_as_mesh: bool,
    /// `ouputMaterialsAsProteinAssets` (sic).
    pub output_materials_as_protein_assets: bool,
    /// `outputMaterialXExtensionData`.
    pub output_materialx_extension_data: bool,
    /// `outputViewData`.
    pub output_view_data: bool,
    /// `includeTopologyData`.
    pub include_topology_data: bool,
    /// `markAllMeshBodyForExport` (copied from the process-wide default).
    pub mark_all_mesh_body_for_export: bool,
    /// `traverseXRef`.
    pub traverse_xref: bool,
    /// `outputTempIds` (not written by the reference constructor; treated as false).
    pub output_temp_ids: bool,
    /// `allowedAssetsIds`.
    pub allowed_assets_ids: Vec<String>,
    /// `ObjectIDScheme`: kept for the option API; no translator sets or reads it, so it
    /// has no effect.
    pub object_id_scheme: Option<i32>,
    /// `exportMethodForMaterialsOfMeshes`: 0 (default) mesh materials are not exported,
    /// 1 they are exported as materials (the Fusion producer with its JSON option
    /// `ExportMaterialsOfMeshes`), 2 as colours (OBJ with materials converted to colour,
    /// 3MF with colour).
    pub export_method_for_materials_of_meshes: i32,
    /// `exportFaceGroupsOfMeshesAsColorInfo`.
    pub export_face_groups_of_meshes_as_color_info: bool,
    /// `pathForPerBodyExport`.
    pub path_for_per_body_export: OccurrencePath,
    /// `exportVolumetricLattices`.
    pub export_volumetric_lattices: bool,
    /// `exportNeutronCamera`.
    pub export_neutron_camera: bool,
    /// `fileExtension`.
    pub file_extension: String,
    /// `wantPMI`.
    pub want_pmi: bool,
}

impl Default for NeutronProducerOptions {
    fn default() -> Self {
        Self {
            export_sketches_enabled: true,
            export_attributes: false,
            preserve_position_over_structure: true,
            export_only_flagged_bodies: false,
            surface_tolerance: 0.0,
            output_tspline_as_mesh: true,
            output_brep_body_as_mesh: false,
            output_materials_as_protein_assets: false,
            output_materialx_extension_data: false,
            output_view_data: false,
            include_topology_data: false,
            mark_all_mesh_body_for_export: mark_all_mesh_body_for_export_default(),
            traverse_xref: true,
            output_temp_ids: false,
            allowed_assets_ids: Vec::new(),
            object_id_scheme: None,
            export_method_for_materials_of_meshes: 0,
            export_face_groups_of_meshes_as_color_info: false,
            path_for_per_body_export: OccurrencePath::default(),
            export_volumetric_lattices: false,
            export_neutron_camera: true,
            file_extension: String::new(),
            want_pmi: false,
        }
    }
}

/// `Na::NeutronConsumerOptions` (§4): how an import lands in the design.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NeutronConsumerOptions {
    /// `isInsertImport`: the import is wrapped as one occurrence for insertion.
    pub insert_import: bool,
    /// `wantMultiBodyForMultiLump`: multi-lump solids become one body per lump.
    pub want_multi_body_for_multi_lump: bool,
    /// `isLocalImport`.
    pub is_local_import: bool,
    /// `processTagging`: imported attributes are kept.
    pub process_tagging: bool,
    /// `isIncrementalReimport`.
    pub is_incremental_reimport: bool,
    /// `isAnyCADImport`.
    pub is_anycad_import: bool,
    /// `includeCAMData`.
    pub include_cam_data: bool,
    /// `wantPMI`.
    pub want_pmi: bool,
    /// `wantIPolygonMeshToTSplines`: meshes become T-spline bodies.
    pub want_ipolygon_mesh_to_tsplines: bool,
    /// `wantWireframeSketch`: free curves and points land in a sketch.
    pub want_wireframe_sketch: bool,
    /// `anyCADData`.
    pub anycad_data: String,
    /// `designDescriptionPath`.
    pub design_description_path: String,
    /// `createF3ZWithXRefs`.
    pub create_f3z_with_xrefs: bool,
    /// `rootWorkingPath`.
    pub root_working_path: String,
    /// `designHistory`.
    pub design_history: String,
}

impl Default for NeutronConsumerOptions {
    fn default() -> Self {
        Self {
            insert_import: false,
            want_multi_body_for_multi_lump: true,
            is_local_import: false,
            process_tagging: true,
            is_incremental_reimport: false,
            is_anycad_import: false,
            include_cam_data: false,
            want_pmi: false,
            want_ipolygon_mesh_to_tsplines: false,
            want_wireframe_sketch: false,
            anycad_data: String::new(),
            design_description_path: String::new(),
            create_f3z_with_xrefs: false,
            root_working_path: String::new(),
            design_history: String::new(),
        }
    }
}

// ---------------------------------------------------------------------------
// Producer.

/// The tessellation settings a producer uses for mesh output: the option's surface
/// tolerance when set, else the translator's own (`fallback`).
#[must_use]
pub fn mesh_settings(
    options: &NeutronProducerOptions,
    fallback: &TessellationSettings,
) -> TessellationSettings {
    let mut s = *fallback;
    if options.surface_tolerance > 0.0 {
        s.surface_tolerance = options.surface_tolerance;
    }
    s
}

/// `Na::NeutronProducer`: presents a [`LocalDesign`] to the pipeline.
///
/// The universe mirrors the occurrence tree: a component with occurrences is an
/// assembly whose own geometry sits in a part placed at identity; a component without
/// occurrences is a part. Components are converted once and shared by their instances.
#[derive(Debug)]
pub struct NeutronProducer<'a> {
    design: &'a LocalDesign,
    options: NeutronProducerOptions,
    tessellation: TessellationSettings,
    /// The extension ids the consumer accepts.
    accepted: ExtensionIdSet,
}

impl<'a> NeutronProducer<'a> {
    /// A producer over `design`; `tessellation` is the translator's own mesh setting
    /// (used when B-Rep bodies are exported as meshes).
    #[must_use]
    pub fn new(
        design: &'a LocalDesign,
        options: NeutronProducerOptions,
        tessellation: TessellationSettings,
    ) -> Self {
        Self {
            design,
            options,
            tessellation,
            accepted: ExtensionIdSet::new(),
        }
    }

    /// The options.
    #[must_use]
    pub fn options(&self) -> &NeutronProducerOptions {
        &self.options
    }

    /// Attaches the physical-material extension data of a component's material to its
    /// part or assembly node, when the consumer accepts it.
    fn attach_material(&self, u: &mut Universe, id: NodeId, m: &PhysicalMaterialDefinition) {
        if self.accepted.contains(PHYSICAL_MATERIAL_TYPE_ID) {
            u.node_mut(id)
                .extensions
                .push(PhysicalMaterialExtensionData2::from_definition(m).to_content());
        }
    }

    fn body_node(&self, body: &DesignBody, events: &mut EventManager) -> Result<Option<AtfNode>> {
        let o = &self.options;
        let is_mesh = matches!(body.geometry, BodyGeometry::Mesh(_));
        if o.export_only_flagged_bodies
            && !body.flagged_for_export
            && !(is_mesh && o.mark_all_mesh_body_for_export)
        {
            return Ok(None);
        }
        let data = match &body.geometry {
            BodyGeometry::Brep(b) => {
                if o.output_brep_body_as_mesh {
                    let s = mesh_settings(o, &self.tessellation);
                    AtfData::PolygonMesh(tess::tessellate_body(b, &s)?)
                } else {
                    AtfData::Brep {
                        body: b.clone(),
                        solid: body.solid,
                    }
                }
            }
            BodyGeometry::Mesh(m) => {
                let mut m = m.clone();
                if o.export_face_groups_of_meshes_as_color_info && !m.face_segments.is_empty() {
                    m.triangle_colors = m.face_segments.iter().map(|&g| group_color(g)).collect();
                }
                AtfData::PolygonMesh(m)
            }
            BodyGeometry::TSpline(m) => {
                if o.output_tspline_as_mesh {
                    AtfData::PolygonMesh(m.clone())
                } else {
                    events.warning(format!("T-spline body '{}' skipped", body.name));
                    return Ok(None);
                }
            }
        };
        let mut node = AtfNode::new(body.name.clone(), data);
        node.visible = body.visible;
        if o.export_attributes {
            node.attributes.clone_from(&body.attributes);
        }
        if o.output_temp_ids {
            node.persistent_id = Some(body.temp_id.to_string());
        }
        Ok(Some(node))
    }

    /// Adds the component's own content (bodies, sketches, construction, annotations,
    /// views) under `part`.
    fn fill_part(
        &self,
        u: &mut Universe,
        part: NodeId,
        c: &DesignComponent,
        events: &mut EventManager,
    ) -> Result<()> {
        for b in &c.bodies {
            if let Some(mut node) = self.body_node(b, events)? {
                if let Some(color) = b.appearance {
                    let style = RenderStyle {
                        color,
                        texture: None,
                    };
                    let mut appearance = AtfNode::new(
                        b.appearance_name
                            .clone()
                            .unwrap_or_else(|| format!("{} appearance", b.name)),
                        AtfData::RenderStyle(style.clone()),
                    );
                    if self.options.output_materialx_extension_data
                        && self.accepted.contains(crate::atf::materialx::TYPE_ID)
                    {
                        let content = crate::atf::materialx::Surface::from(&style)
                            .content()
                            .map_err(|e| TranslatorError::failed(e.to_string()))?;
                        appearance.extensions.push(content);
                    }
                    node.style = Some(u.add(appearance));
                }
                if let Some(m) = &b.physical_material
                    && c.physical_material.as_ref().is_none_or(|cm| cm.id != m.id)
                    && self.accepted.contains(PHYSICAL_MATERIAL_TYPE_ID)
                {
                    node.extensions
                        .push(PhysicalMaterialExtensionData2::from_definition(m).to_content());
                }
                if let Some(m) = &b.material {
                    let mat = u.add(AtfNode::new(
                        m.clone(),
                        AtfData::Material(crate::atf::model::Material { density: None }),
                    ));
                    node.material = Some(mat);
                }
                u.add_child(part, node);
            }
        }
        if self.options.export_sketches_enabled {
            for s in &c.sketches {
                let mut node = AtfNode::new(
                    s.name.clone(),
                    AtfData::Sketch {
                        transform: s.transform,
                        curves: s.curves.clone(),
                        points: s.points.clone(),
                    },
                );
                node.visible = s.visible;
                u.add_child(part, node);
            }
        }
        for w in &c.construction {
            let data = match w.geometry {
                Construction::Plane {
                    origin,
                    normal,
                    x_axis,
                } => AtfData::WorkPlane {
                    origin,
                    normal,
                    x_axis,
                },
                Construction::Axis { origin, direction } => AtfData::WorkAxis { origin, direction },
                Construction::Point(p) => AtfData::WorkPoint(p),
            };
            let mut node = AtfNode::new(w.name.clone(), data);
            node.visible = w.visible;
            u.add_child(part, node);
        }
        if self.options.want_pmi {
            for a in &c.annotations {
                u.add_child(
                    part,
                    AtfNode::new(
                        a.text.clone(),
                        AtfData::AnnotationCallout {
                            text: a.text.clone(),
                            position: a.position,
                        },
                    ),
                );
            }
        }
        if self.options.output_view_data {
            for v in &c.views {
                u.add_child(
                    part,
                    AtfNode::new(
                        v.name.clone(),
                        AtfData::View {
                            camera: v.camera,
                            active: v.active,
                        },
                    ),
                );
            }
        }
        Ok(())
    }

    /// The node of component `index` (created on first use).
    fn component_node(
        &self,
        u: &mut Universe,
        index: usize,
        memo: &mut HashMap<usize, NodeId>,
        stack: &mut Vec<usize>,
        events: &mut EventManager,
    ) -> Result<NodeId> {
        if let Some(&n) = memo.get(&index) {
            return Ok(n);
        }
        let c = &self.design.components[index];
        let occs: Vec<&DesignOccurrence> = c
            .occurrences
            .iter()
            .filter(|o| self.options.traverse_xref || !o.is_external)
            .collect();
        let id = if occs.is_empty() {
            let part = u.add(AtfNode::new(
                c.name.clone(),
                AtfData::Part {
                    children: Vec::new(),
                },
            ));
            self.fill_part(u, part, c, events)?;
            part
        } else {
            let asm = u.add(AtfNode::new(
                c.name.clone(),
                AtfData::Assembly {
                    children: Vec::new(),
                },
            ));
            self.place_children(u, asm, index, &occs, memo, stack, events)?;
            asm
        };
        if let Some(m) = &c.physical_material {
            self.attach_material(u, id, m);
        }
        memo.insert(index, id);
        Ok(id)
    }

    #[allow(clippy::too_many_arguments)]
    fn place_children(
        &self,
        u: &mut Universe,
        asm: NodeId,
        index: usize,
        occs: &[&DesignOccurrence],
        memo: &mut HashMap<usize, NodeId>,
        stack: &mut Vec<usize>,
        events: &mut EventManager,
    ) -> Result<()> {
        let c = &self.design.components[index];
        let own = !c.bodies.is_empty()
            || !c.sketches.is_empty()
            || !c.construction.is_empty()
            || !c.annotations.is_empty()
            || !c.views.is_empty();
        if own {
            let part = u.add(AtfNode::new(
                c.name.clone(),
                AtfData::Part {
                    children: Vec::new(),
                },
            ));
            self.fill_part(u, part, c, events)?;
            if let Some(m) = &c.physical_material {
                self.attach_material(u, part, m);
            }
            u.add_child(
                asm,
                AtfNode::new(
                    c.name.clone(),
                    AtfData::Instance {
                        target: part,
                        transform: Matrix4::IDENTITY,
                    },
                ),
            );
        }
        stack.push(index);
        for o in occs {
            if stack.contains(&o.component) || o.component >= self.design.components.len() {
                events.object(
                    Severity::Error,
                    None,
                    format!("occurrence '{}' cycle cut", o.name),
                );
                continue;
            }
            let target = self.component_node(u, o.component, memo, stack, events)?;
            let mut node = AtfNode::new(
                o.name.clone(),
                AtfData::Instance {
                    target,
                    transform: o.transform,
                },
            );
            node.visible = o.visible;
            u.add_child(asm, node);
        }
        stack.pop();
        Ok(())
    }

    /// The universe of a per-body export: one part holding the named body.
    fn per_body_universe(&self, events: &mut EventManager) -> Result<Universe> {
        let path = &self.options.path_for_per_body_export;
        let (component, world) = self
            .design
            .resolve_path(&path.occurrences)
            .ok_or_else(|| TranslatorError::invalid("per-body export path does not resolve"))?;
        let c = &self.design.components[component];
        let index = path.body.unwrap_or(0);
        let body = c
            .bodies
            .get(index)
            .ok_or_else(|| TranslatorError::invalid("per-body export path names no body"))?;
        let mut u = Universe::new(body.name.clone(), Some(self.design.length_unit), false);
        u.file.properties = self.design.properties.clone();
        if let Some(mut node) = self.body_node(body, events)? {
            if self.options.preserve_position_over_structure {
                place_node(&mut node, &world)?;
            }
            u.add_child(u.root(), node);
        }
        Ok(u)
    }
}

/// Moves a geometry node by `m` (B-Rep and mesh bodies).
fn place_node(node: &mut AtfNode, m: &Matrix4) -> Result<()> {
    if *m == Matrix4::IDENTITY {
        return Ok(());
    }
    match &mut node.data {
        AtfData::Brep { body, .. } => {
            TemporaryBRepManager::get()
                .transform(Some(body), Some(*m))
                .map_err(|e| TranslatorError::failed(format!("body placement: {e}")))?;
        }
        AtfData::PolygonMesh(mesh) => *mesh = mesh.transformed(m),
        _ => {}
    }
    Ok(())
}

/// A distinct colour per mesh face group (golden-angle hue walk).
#[must_use]
pub fn group_color(group: u32) -> Rgba {
    let hue = (f64::from(group) * 137.507_764_050_037_85).rem_euclid(360.0);
    let (r, g, b) = hsv_to_rgb(hue, 0.6, 0.9);
    Rgba { r, g, b, a: 255 }
}

fn hsv_to_rgb(h: f64, s: f64, v: f64) -> (u8, u8, u8) {
    let c = v * s;
    let x = c * (1.0 - ((h / 60.0).rem_euclid(2.0) - 1.0).abs());
    let m = v - c;
    let (r, g, b) = match (h / 60.0) as u32 {
        0 => (c, x, 0.0),
        1 => (x, c, 0.0),
        2 => (0.0, c, x),
        3 => (0.0, x, c),
        4 => (x, 0.0, c),
        _ => (c, 0.0, x),
    };
    let q = |t: f64| ((t + m) * 255.0).round().clamp(0.0, 255.0) as u8;
    (q(r), q(g), q(b))
}

impl Producer for NeutronProducer<'_> {
    fn startup(&mut self, accepted: &ExtensionIdSet) -> Result<()> {
        self.accepted = accepted.clone();
        Ok(())
    }

    fn load_universe(&mut self, events: &mut EventManager) -> Result<Universe> {
        if self.design.components.is_empty() {
            return Err(TranslatorError::invalid("the design has no root component"));
        }
        if !self.options.path_for_per_body_export.is_empty() {
            return self.per_body_universe(events);
        }
        let mut u = Universe::new(
            self.design.name.clone(),
            Some(self.design.length_unit),
            false,
        );
        let mut memo = HashMap::new();
        let mut stack = Vec::new();
        let root = self.component_node(&mut u, 0, &mut memo, &mut stack, events)?;
        // Re-root on the converted root component (the initial empty part stays unlinked).
        u.file.root = root;
        u.file.properties = self.design.properties.clone();
        if self.options.export_neutron_camera
            && let Some(cam) = self.design.camera
        {
            let node = AtfNode::new("Camera", AtfData::Camera(cam));
            if let AtfData::Part { .. } = u.node(root).data {
                u.add_child(root, node);
            } else {
                // An assembly holds instances only: the camera goes in its own part.
                let part = u.add(AtfNode::new(
                    "Camera",
                    AtfData::Part {
                        children: Vec::new(),
                    },
                ));
                u.add_child(part, node);
                u.add_child(
                    root,
                    AtfNode::new(
                        "Camera",
                        AtfData::Instance {
                            target: part,
                            transform: Matrix4::IDENTITY,
                        },
                    ),
                );
            }
        }
        Ok(u)
    }
}

// ---------------------------------------------------------------------------
// Consumers.

/// `ProcessorExtensionDataTypeIds::kExtensionData_EnableASMDeepCopy` (§5.2).
pub const EXT_ENABLE_ASM_DEEP_COPY: &str = "1B6368C8-95C0-488F-B2B9-F43D1AB212C2";

/// The accept-subdivision-mesh extension id the Fusion consumer adds.
pub const EXT_ACCEPT_SUBDIV_MESH: &str = "0C46B962-76AE-431F-AA0C-5F2398F534CE";

/// The two further fixed ids the Fusion consumer always adds.
pub const EXT_FUSION_FIXED: [&str; 2] = [
    "6649895B-13FF-4084-A3C9-B6BC5143E05C",
    "66A95D96-E267-4B3C-940D-EFC0B536759F",
];

/// The link-information id the Fusion consumer adds when `createF3ZWithXRefs` is set.
pub const EXT_LINK_INFO: &str = "6B881DD0-3B71-40CF-B713-07D5C11C54DA";

/// The CAM data id the Neutron consumer's plug-in registry contributes when
/// `includeCAMData` is set (its only registered handler).
pub const EXT_CAM_DATA: &str = "766B8F82-D7A4-414B-B35A-27E2D5691398";

/// The five PMI extension-data ids the Fusion consumer adds when PMI is wanted, in order:
/// semantic, targeted object, dimensioning standard, PMI target (its braces are part of
/// the id) and visual PMI.
pub const EXT_PMI: [&str; 5] = [
    "27B0057A-06C7-403d-B4EF-B46472F6EF0C",
    "77F8E8B9-630C-4ac6-8F28-5E28FF58C868",
    "432AB125-78D8-4bbe-A388-B988331BE82B",
    "{82BAD6C3-5A10-4EC6-A33B-8544DAF6DCEB}",
    "B96925C9-FE0A-45f2-8F3F-8E2D9F820EE2",
];

/// The default sketch wireframe lands in (this crate's name).
pub const WIREFRAME_SKETCH_NAME: &str = "Wireframe";

/// `Na::NeutronConsumer`: builds a [`LocalDesign`] from the translated universe.
///
/// Containers become components (each converted once and shared by its instances);
/// instances become occurrences; geometry lands in the component of its nearest part or
/// assembly. Multi-lump solids are split when `wantMultiBodyForMultiLump` is on; meshes
/// become mesh bodies (T-spline bodies when `wantIPolygonMeshToTSplines` is on); free
/// curves and points go to a wireframe sketch when `wantWireframeSketch` is on and are
/// dropped otherwise; annotations are kept when `wantPMI` is on; attributes when
/// `processTagging` is on.
#[derive(Debug)]
pub struct NeutronConsumer {
    options: NeutronConsumerOptions,
    keep_meshes: bool,
    design: Option<LocalDesign>,
    components: HashMap<NodeId, usize>,
    occurrences: HashMap<(usize, NodeId), usize>,
    seen: HashMap<(usize, NodeId), ()>,
}

impl NeutronConsumer {
    /// A consumer with the given options.
    #[must_use]
    pub fn new(options: NeutronConsumerOptions) -> Self {
        Self {
            options,
            keep_meshes: true,
            design: None,
            components: HashMap::new(),
            occurrences: HashMap::new(),
            seen: HashMap::new(),
        }
    }

    /// The options.
    #[must_use]
    pub fn options(&self) -> &NeutronConsumerOptions {
        &self.options
    }

    /// The design built by the last run (after `end_process`).
    #[must_use]
    pub fn design(&self) -> Option<&LocalDesign> {
        self.design.as_ref()
    }

    /// Takes the design built by the last run.
    pub fn take_design(&mut self) -> Option<LocalDesign> {
        self.design.take()
    }

    fn component_for(&mut self, u: &Universe, node: NodeId) -> usize {
        if let Some(&c) = self.components.get(&node) {
            return c;
        }
        let design = self
            .design
            .get_or_insert_with(|| LocalDesign::new(u.file.name.clone()));
        let index = if node == u.root() {
            design.components[0].name = u.node(node).name.clone();
            0
        } else {
            design.add_component(DesignComponent::new(u.node(node).name.clone()))
        };
        self.components.insert(node, index);
        index
    }

    /// The component that owns a leaf: the nearest part or assembly on the container path.
    fn owner(&mut self, u: &Universe, ctx: &ConsumeContext) -> usize {
        let owner = ctx
            .container_path
            .iter()
            .rev()
            .copied()
            .find(|&n| matches!(u.node(n).kind(), ObjectKind::Part | ObjectKind::Assembly))
            .unwrap_or(u.root());
        self.component_for(u, owner)
    }

    fn add_body(&mut self, component: usize, body: DesignBody) {
        if let Some(d) = self.design.as_mut() {
            d.components[component].bodies.push(body);
        }
    }

    fn wireframe_sketch(&mut self, component: usize) -> Option<&mut DesignSketch> {
        let d = self.design.as_mut()?;
        let c = &mut d.components[component];
        let pos = match c
            .sketches
            .iter()
            .position(|s| s.name == WIREFRAME_SKETCH_NAME)
        {
            Some(p) => p,
            None => {
                c.sketches.push(DesignSketch {
                    name: WIREFRAME_SKETCH_NAME.to_string(),
                    transform: Matrix4::IDENTITY,
                    curves: Vec::new(),
                    points: Vec::new(),
                    visible: true,
                });
                c.sketches.len() - 1
            }
        };
        c.sketches.get_mut(pos)
    }

    fn leaf(&mut self, u: &Universe, ctx: &ConsumeContext, events: &mut EventManager) {
        let component = self.owner(u, ctx);
        // A part instanced several times is converted once.
        if self.seen.insert((component, ctx.node), ()).is_some() {
            return;
        }
        let node = u.node(ctx.node);
        let attributes = if self.options.process_tagging {
            node.attributes.clone()
        } else {
            Vec::new()
        };
        let appearance = node.style.and_then(|s| match &u.node(s).data {
            AtfData::RenderStyle(r) => Some(r.color),
            _ => None,
        });
        let material = node.material.map(|m| u.node(m).name.clone());
        let make = |name: String, geometry: BodyGeometry, solid: bool| {
            let mut b = DesignBody::new(name, geometry);
            b.solid = solid;
            b.visible = node.visible;
            b.attributes.clone_from(&attributes);
            b.appearance = appearance;
            b.material.clone_from(&material);
            b
        };
        match &node.data {
            AtfData::Brep { body, solid } => {
                let parts = if self.options.want_multi_body_for_multi_lump {
                    split_lumps(body)
                } else {
                    vec![(**body).clone()]
                };
                let many = parts.len() > 1;
                for (i, p) in parts.into_iter().enumerate() {
                    let name = if many {
                        format!("{} ({})", node.name, i + 1)
                    } else {
                        node.name.clone()
                    };
                    self.add_body(
                        component,
                        make(name, BodyGeometry::Brep(Box::new(p)), *solid),
                    );
                }
            }
            AtfData::PolygonMesh(m) => {
                if !self.keep_meshes {
                    // The Fusion consumer drops polygon meshes (mesh import has its own path).
                    return;
                }
                let geometry = if self.options.want_ipolygon_mesh_to_tsplines {
                    BodyGeometry::TSpline(m.clone())
                } else {
                    BodyGeometry::Mesh(m.clone())
                };
                self.add_body(component, make(node.name.clone(), geometry, false));
            }
            AtfData::Curve(c) => {
                if self.options.want_wireframe_sketch {
                    if let Some(s) = self.wireframe_sketch(component) {
                        s.curves.push(c.clone());
                    }
                } else {
                    events.object(Severity::Info, Some(ctx.node), "free curve not imported");
                }
            }
            AtfData::Point(p) => {
                if self.options.want_wireframe_sketch {
                    if let Some(s) = self.wireframe_sketch(component) {
                        s.points.push(*p);
                    }
                } else {
                    events.object(Severity::Info, Some(ctx.node), "free point not imported");
                }
            }
            AtfData::Sketch {
                transform,
                curves,
                points,
            } => {
                if let Some(d) = self.design.as_mut() {
                    d.components[component].sketches.push(DesignSketch {
                        name: node.name.clone(),
                        transform: *transform,
                        curves: curves.clone(),
                        points: points.clone(),
                        visible: node.visible,
                    });
                }
            }
            AtfData::WorkPlane {
                origin,
                normal,
                x_axis,
            } => self.add_construction(
                component,
                node,
                Construction::Plane {
                    origin: *origin,
                    normal: *normal,
                    x_axis: *x_axis,
                },
            ),
            AtfData::WorkAxis { origin, direction } => self.add_construction(
                component,
                node,
                Construction::Axis {
                    origin: *origin,
                    direction: *direction,
                },
            ),
            AtfData::WorkPoint(p) => {
                self.add_construction(component, node, Construction::Point(*p));
            }
            AtfData::AnnotationCallout { text, position } => {
                if self.options.want_pmi
                    && let Some(d) = self.design.as_mut()
                {
                    d.components[component].annotations.push(DesignAnnotation {
                        text: text.clone(),
                        position: *position,
                    });
                }
            }
            AtfData::View { camera, active } => {
                if let Some(d) = self.design.as_mut() {
                    d.components[component].views.push(DesignView {
                        name: node.name.clone(),
                        camera: *camera,
                        active: *active,
                    });
                }
            }
            AtfData::Camera(c) => {
                if let Some(d) = self.design.as_mut() {
                    d.camera = Some(*c);
                }
            }
            _ => {}
        }
    }

    fn add_construction(&mut self, component: usize, node: &AtfNode, geometry: Construction) {
        if let Some(d) = self.design.as_mut() {
            d.components[component]
                .construction
                .push(DesignConstruction {
                    name: node.name.clone(),
                    geometry,
                    visible: node.visible,
                });
        }
    }
}

impl Consumer for NeutronConsumer {
    /// The ids contributed by the plug-in registry: the CAM handler's id when
    /// `includeCAMData` is set, nothing otherwise.
    fn supported_extensions(&self) -> ExtensionIdSet {
        let mut set = ExtensionIdSet::new();
        if self.options.include_cam_data {
            set.insert(EXT_CAM_DATA);
        }
        set
    }

    fn begin_process(&mut self, u: &Universe, _events: &mut EventManager) -> Result<()> {
        let mut d = LocalDesign::new(u.file.name.clone());
        if let Some(unit) = u.file.length_unit {
            d.length_unit = unit;
        }
        d.properties = u.file.properties.clone();
        self.design = Some(d);
        self.components.clear();
        self.occurrences.clear();
        self.seen.clear();
        self.components.insert(u.root(), 0);
        Ok(())
    }

    fn consume(
        &mut self,
        u: &Universe,
        ctx: &ConsumeContext,
        events: &mut EventManager,
    ) -> ConsumptionReturn {
        let node = u.node(ctx.node);
        match &node.data {
            AtfData::Part { .. } | AtfData::Assembly { .. } => {
                self.component_for(u, ctx.node);
            }
            AtfData::GeometricSet { .. } | AtfData::Group { .. } | AtfData::Layer { .. } => {}
            AtfData::Instance { target, transform } => {
                let parent_node = ctx
                    .container_path
                    .iter()
                    .rev()
                    .copied()
                    .find(|&n| matches!(u.node(n).kind(), ObjectKind::Part | ObjectKind::Assembly))
                    .unwrap_or(u.root());
                let parent = self.component_for(u, parent_node);
                let child = self.component_for(u, *target);
                if !self.occurrences.contains_key(&(parent, ctx.node))
                    && let Some(d) = self.design.as_mut()
                {
                    d.components[parent].occurrences.push(DesignOccurrence {
                        name: node.name.clone(),
                        component: child,
                        transform: *transform,
                        visible: node.visible,
                        is_external: false,
                    });
                    let k = d.components[parent].occurrences.len() - 1;
                    self.occurrences.insert((parent, ctx.node), k);
                }
                // The traversal still visits a component instanced again; its leaves
                // are converted once (`leaf` keeps a per-component record).
                self.seen.insert((child, *target), ());
            }
            _ => self.leaf(u, ctx, events),
        }
        ConsumptionReturn::Release
    }

    fn end_process(&mut self, _u: &Universe, _events: &mut EventManager) -> Result<()> {
        if !self.options.insert_import {
            return Ok(());
        }
        // An inserted import is one new occurrence of the imported root.
        if let Some(mut d) = self.design.take() {
            let imported = std::mem::take(&mut d.components[0]);
            let name = imported.name.clone();
            let index = d.components.len();
            d.components.push(imported);
            // Fix occurrence targets that referred to the old root slot.
            for c in &mut d.components {
                for o in &mut c.occurrences {
                    if o.component == 0 {
                        o.component = index;
                    }
                }
            }
            d.components[0] = DesignComponent::new(d.name.clone());
            d.components[0].occurrences.push(DesignOccurrence {
                name,
                component: index,
                transform: Matrix4::IDENTITY,
                visible: true,
                is_external: false,
            });
            self.design = Some(d);
        }
        Ok(())
    }
}

/// `Na::FusionConsumer`: the Neutron consumer as used on open and import. It drops polygon
/// meshes (mesh import goes through its own path) and reports the extra extension ids.
#[derive(Debug)]
pub struct FusionConsumer {
    inner: NeutronConsumer,
}

impl FusionConsumer {
    /// A consumer with the given options.
    #[must_use]
    pub fn new(options: NeutronConsumerOptions) -> Self {
        let mut inner = NeutronConsumer::new(options);
        inner.keep_meshes = false;
        Self { inner }
    }

    /// The design built by the last run.
    #[must_use]
    pub fn design(&self) -> Option<&LocalDesign> {
        self.inner.design()
    }

    /// Takes the design built by the last run.
    pub fn take_design(&mut self) -> Option<LocalDesign> {
        self.inner.take_design()
    }
}

impl Consumer for FusionConsumer {
    fn supported_extensions(&self) -> ExtensionIdSet {
        let mut set = self.inner.supported_extensions();
        for id in EXT_FUSION_FIXED {
            set.insert(id);
        }
        set.insert(EXT_ENABLE_ASM_DEEP_COPY);
        set.insert(EXT_ACCEPT_SUBDIV_MESH);
        if self.inner.options.create_f3z_with_xrefs {
            set.insert(EXT_LINK_INFO);
        }
        if self.inner.options.want_pmi {
            for id in EXT_PMI {
                set.insert(id);
            }
        }
        set
    }

    fn begin_process(&mut self, u: &Universe, events: &mut EventManager) -> Result<()> {
        self.inner.begin_process(u, events)
    }

    fn consume(
        &mut self,
        u: &Universe,
        ctx: &ConsumeContext,
        events: &mut EventManager,
    ) -> ConsumptionReturn {
        self.inner.consume(u, ctx, events)
    }

    fn end_process(&mut self, u: &Universe, events: &mut EventManager) -> Result<()> {
        self.inner.end_process(u, events)
    }
}

// ---------------------------------------------------------------------------
// Lump splitting.

/// One body per lump of `body` (a single-lump body is returned as is). Each part keeps
/// the lump's shells, faces, loops, co-edges, edges and vertices.
#[must_use]
pub fn split_lumps(body: &BRepBody) -> Vec<BRepBody> {
    let topo = body.topology();
    let Some(b) = topo.body(body.body_id()) else {
        return vec![body.clone()];
    };
    if b.lumps.len() <= 1 {
        return vec![body.clone()];
    }
    let mut out = Vec::with_capacity(b.lumps.len());
    for &lump in &b.lumps {
        let mut t = Topology::new();
        let nb = t.add_body();
        let Ok(nl) = t.add_lump(nb) else { continue };
        let mut vmap = HashMap::new();
        let mut emap = HashMap::new();
        let mut points = Vec::new();
        let Some(l) = topo.lump(lump) else { continue };
        for &shell in &l.shells {
            let Some(sh) = topo.shell(shell) else {
                continue;
            };
            let Ok(ns) = t.add_shell(nl, sh.closed) else {
                continue;
            };
            if sh.void
                && let Some(s) = t.parts_mut().shells.get_mut(ns.index() as usize)
            {
                s.void = true;
            }
            for &f in &sh.faces {
                let Some(face) = topo.face(f) else { continue };
                let Ok(nf) = t.add_face(face.surface.clone(), ns) else {
                    continue;
                };
                for &lp in &face.loops {
                    let Ok(nlp) = t.add_loop(nf) else { continue };
                    for &ce in topo.loop_coedges(lp) {
                        let Some(co) = topo.coedge(ce) else { continue };
                        let ne = match emap.get(&co.edge) {
                            Some(&e) => e,
                            None => {
                                let Some(e) = topo.edge(co.edge) else {
                                    continue;
                                };
                                let mut vid = |v: cw_topology::VertexId, t: &mut Topology| {
                                    *vmap.entry(v).or_insert_with(|| {
                                        let p = topo.vertex(v).map_or(Point3::ORIGIN, |x| x.point);
                                        points.push(p);
                                        t.add_vertex(p)
                                    })
                                };
                                let s = vid(e.start, &mut t);
                                let en = vid(e.end, &mut t);
                                let Ok(ne) = t.add_edge_like(e, s, en) else {
                                    continue;
                                };
                                emap.insert(co.edge, ne);
                                ne
                            }
                        };
                        let _ = t.add_coedge(ne, nlp, co.forward);
                    }
                }
            }
        }
        let mut part = BRepBody::new_empty();
        *part.topology_mut() = t;
        // The extent: a coarse facet of the part (curved faces bulge past the vertices).
        let coarse = TessellationSettings {
            surface_tolerance: 0.0,
            ..TessellationSettings::default()
        };
        part.set_bounding_box(body.bounding_box());
        let extent = tess::tessellate_body(&part, &coarse)
            .ok()
            .and_then(|m| m.bounding_box())
            .or_else(|| BoundingBox3::from_points(&points))
            .unwrap_or(BoundingBox3::EMPTY);
        part.set_bounding_box(extent);
        out.push(part);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atf::filter::ProcessorOptions;
    use crate::atf::processor::{HostProductInfo, TranslationProcessor};
    use cw_brep::OrientedBoundingBox3D;

    fn cube(at: Point3, size: f64) -> BRepBody {
        let obb = OrientedBoundingBox3D::create(
            at,
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            size,
            size,
            size,
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&obb).unwrap()
    }

    fn sample() -> LocalDesign {
        let mut d = LocalDesign::new("Design");
        let mut part = DesignComponent::new("Bracket");
        part.bodies.push(DesignBody::new(
            "Body1",
            BodyGeometry::Brep(Box::new(cube(Point3::ORIGIN, 1.0))),
        ));
        let mut hidden = DesignBody::new(
            "Body2",
            BodyGeometry::Brep(Box::new(cube(Point3::new(5.0, 0.0, 0.0), 1.0))),
        );
        hidden.flagged_for_export = true;
        part.bodies.push(hidden);
        part.sketches.push(DesignSketch {
            name: "Sketch1".into(),
            transform: Matrix4::IDENTITY,
            curves: Vec::new(),
            points: vec![Point3::ORIGIN],
            visible: true,
        });
        let p = d.add_component(part);
        let t = Matrix4::from_translation(Vector3::new(10.0, 0.0, 0.0));
        d.root_mut().occurrences.push(DesignOccurrence {
            name: "Bracket:1".into(),
            component: p,
            transform: Matrix4::IDENTITY,
            visible: true,
            is_external: false,
        });
        d.root_mut().occurrences.push(DesignOccurrence {
            name: "Bracket:2".into(),
            component: p,
            transform: t,
            visible: true,
            is_external: true,
        });
        d
    }

    fn produce(d: &LocalDesign, o: NeutronProducerOptions) -> Universe {
        let mut p = NeutronProducer::new(d, o, TessellationSettings::mesh_export_defaults());
        p.load_universe(&mut EventManager::default()).unwrap()
    }

    #[test]
    fn materialx_requires_the_option_and_consumer_support() {
        use crate::atf::materialx::{Surface, TYPE_ID};
        let mut d = sample();
        let color = Rgba {
            r: 128,
            g: 54,
            b: 25,
            a: 99,
        };
        d.components[1].bodies[0].appearance = Some(color);
        for (enabled, accepted) in [(false, true), (true, false), (true, true)] {
            let options = NeutronProducerOptions {
                output_materialx_extension_data: enabled,
                ..Default::default()
            };
            let mut producer =
                NeutronProducer::new(&d, options, TessellationSettings::mesh_export_defaults());
            if accepted {
                producer.startup(&[TYPE_ID].into_iter().collect()).unwrap();
            }
            let u = producer
                .load_universe(&mut EventManager::default())
                .unwrap();
            let extension = u.nodes().iter().find_map(|n| n.extension(TYPE_ID));
            assert_eq!(extension.is_some(), enabled && accepted);
            if let Some(extension) = extension {
                assert_eq!(Surface::read(&extension.data).unwrap().style().color, color);
            }
        }
    }

    #[test]
    fn physical_material_extension_on_parts_and_differing_bodies() {
        let steel = PhysicalMaterialDefinition {
            id: "steel".into(),
            name: "Steel".into(),
            density: 0.00785,
            ..PhysicalMaterialDefinition::default()
        };
        let brass = PhysicalMaterialDefinition {
            id: "brass".into(),
            name: "Brass".into(),
            density: 0.0085,
            ..PhysicalMaterialDefinition::default()
        };
        let mut d = sample();
        d.components[1].physical_material = Some(steel.clone());
        d.components[1].bodies[0].physical_material = Some(steel);
        d.components[1].bodies[1].physical_material = Some(brass);
        let names = |u: &Universe| -> Vec<(String, String)> {
            u.nodes()
                .iter()
                .filter_map(|n| {
                    let c = n.extension(PHYSICAL_MATERIAL_TYPE_ID)?;
                    let m = PhysicalMaterialExtensionData2::from_content(c).ok()?;
                    Some((n.name.clone(), m.material_name().to_string()))
                })
                .collect()
        };
        // Not requested: nothing attached.
        assert!(names(&produce(&d, NeutronProducerOptions::default())).is_empty());
        let mut p = NeutronProducer::new(
            &d,
            NeutronProducerOptions::default(),
            TessellationSettings::mesh_export_defaults(),
        );
        let accepted: ExtensionIdSet = [PHYSICAL_MATERIAL_TYPE_ID].into_iter().collect();
        p.startup(&accepted).unwrap();
        let u = p.load_universe(&mut EventManager::default()).unwrap();
        assert_eq!(
            names(&u),
            [
                ("Bracket".to_string(), "Steel".to_string()),
                ("Body2".to_string(), "Brass".to_string())
            ]
        );
    }

    #[test]
    fn producer_defaults_match_the_record() {
        let o = NeutronProducerOptions::default();
        assert!(o.export_sketches_enabled && o.preserve_position_over_structure);
        assert!(o.output_tspline_as_mesh && o.traverse_xref && o.export_neutron_camera);
        assert!(!o.export_attributes && !o.output_brep_body_as_mesh && !o.want_pmi);
        assert!(!o.mark_all_mesh_body_for_export && !o.output_temp_ids);
        assert_eq!(o.surface_tolerance, 0.0);
        assert!(o.path_for_per_body_export.is_empty());
        let c = NeutronConsumerOptions::default();
        assert!(c.want_multi_body_for_multi_lump && c.process_tagging);
        assert!(!c.insert_import && !c.want_pmi && !c.want_wireframe_sketch);
    }

    #[test]
    fn producer_mirrors_the_occurrence_tree_and_shares_components() {
        let d = sample();
        let u = produce(&d, NeutronProducerOptions::default());
        assert!(u.is_assembly());
        let occ = u.occurrences();
        // Two instances × (two bodies + one sketch).
        assert_eq!(occ.len(), 6);
        let breps = occ
            .iter()
            .filter(|o| u.node(o.node).kind() == ObjectKind::Brep)
            .count();
        assert_eq!(breps, 4);
        // Shared part: the same node under both instances.
        assert_eq!(occ[0].node, occ[3].node);
        assert_eq!(occ[3].world.m[0][3], 10.0);
    }

    #[test]
    fn producer_filters_follow_the_options() {
        let d = sample();
        let o = NeutronProducerOptions {
            traverse_xref: false,
            export_sketches_enabled: false,
            export_only_flagged_bodies: true,
            ..NeutronProducerOptions::default()
        };
        let u = produce(&d, o);
        let occ = u.occurrences();
        assert_eq!(occ.len(), 1);
        assert_eq!(u.node(occ[0].node).name, "Body2");
    }

    #[test]
    fn brep_as_mesh_and_per_body_export_with_position() {
        let d = sample();
        let o = NeutronProducerOptions {
            output_brep_body_as_mesh: true,
            path_for_per_body_export: OccurrencePath {
                occurrences: vec![1],
                body: Some(0),
            },
            ..NeutronProducerOptions::default()
        };
        let u = produce(&d, o.clone());
        let occ = u.occurrences();
        assert_eq!(occ.len(), 1);
        let AtfData::PolygonMesh(m) = &u.node(occ[0].node).data else {
            panic!("mesh expected")
        };
        assert_eq!(m.triangles.len(), 12);
        let bb = m.bounding_box().unwrap();
        assert!((bb.min.x - 9.5).abs() < 1e-9 && (bb.max.x - 10.5).abs() < 1e-9);
        // Without position preservation the body stays where the component has it.
        let u = produce(
            &d,
            NeutronProducerOptions {
                preserve_position_over_structure: false,
                ..o
            },
        );
        let AtfData::PolygonMesh(m) = &u.node(u.occurrences()[0].node).data else {
            panic!("mesh expected")
        };
        assert!((m.bounding_box().unwrap().min.x + 0.5).abs() < 1e-9);
    }

    #[test]
    fn round_trip_through_the_processor_rebuilds_the_structure() {
        let d = sample();
        let mut producer = NeutronProducer::new(
            &d,
            NeutronProducerOptions::default(),
            TessellationSettings::mesh_export_defaults(),
        );
        let mut consumer = NeutronConsumer::new(NeutronConsumerOptions::default());
        let mut proc = TranslationProcessor::new(
            HostProductInfo::new("test"),
            &mut producer,
            &mut consumer,
            ProcessorOptions::default(),
        );
        assert!(proc.process());
        drop(proc);
        let out = consumer.take_design().unwrap();
        assert_eq!(out.root().occurrences.len(), 2);
        let part = &out.components[out.root().occurrences[0].component];
        assert_eq!(
            out.root().occurrences[1].component,
            out.root().occurrences[0].component
        );
        assert_eq!(part.bodies.len(), 2);
        assert_eq!(part.sketches.len(), 1);
        assert_eq!(out.body_occurrences(true).len(), 4);
    }

    #[test]
    fn fusion_consumer_drops_meshes_and_reports_extensions() {
        let mut u = Universe::new("m", Some(AtfUnit::Millimeter), false);
        let mesh =
            tess::tessellate_body(&cube(Point3::ORIGIN, 1.0), &TessellationSettings::default())
                .unwrap();
        u.add_child(u.root(), AtfNode::new("mesh", AtfData::PolygonMesh(mesh)));
        struct Fixed(Option<Universe>);
        impl Producer for Fixed {
            fn load_universe(&mut self, _: &mut EventManager) -> Result<Universe> {
                self.0.take().ok_or_else(|| TranslatorError::failed("once"))
            }
        }
        let mut fusion = FusionConsumer::new(NeutronConsumerOptions {
            want_pmi: true,
            ..NeutronConsumerOptions::default()
        });
        let ids = fusion.supported_extensions();
        assert!(ids.contains(EXT_ENABLE_ASM_DEEP_COPY) && ids.contains(EXT_ACCEPT_SUBDIV_MESH));
        assert!(ids.contains("{82BAD6C3-5A10-4EC6-A33B-8544DAF6DCEB}"));
        assert_eq!(ids.len(), 9);
        let all = FusionConsumer::new(NeutronConsumerOptions {
            include_cam_data: true,
            create_f3z_with_xrefs: true,
            ..NeutronConsumerOptions::default()
        })
        .supported_extensions();
        assert!(all.contains(EXT_CAM_DATA) && all.contains(EXT_LINK_INFO));
        assert_eq!(all.len(), 6);
        assert!(
            NeutronConsumer::new(NeutronConsumerOptions::default())
                .supported_extensions()
                .is_empty()
        );
        let mut p = Fixed(Some(u.clone()));
        let mut proc = TranslationProcessor::new(
            HostProductInfo::new("t"),
            &mut p,
            &mut fusion,
            ProcessorOptions::default(),
        );
        assert!(proc.process());
        drop(proc);
        let d = fusion.take_design().unwrap();
        assert!(d.root().bodies.is_empty());
        assert_eq!(d.length_unit, AtfUnit::Millimeter);
        // The Neutron consumer keeps it, as a T-spline when asked.
        let mut neutron = NeutronConsumer::new(NeutronConsumerOptions {
            want_ipolygon_mesh_to_tsplines: true,
            ..NeutronConsumerOptions::default()
        });
        let mut p = Fixed(Some(u));
        let mut proc = TranslationProcessor::new(
            HostProductInfo::new("t"),
            &mut p,
            &mut neutron,
            ProcessorOptions::default(),
        );
        assert!(proc.process());
        drop(proc);
        let d = neutron.take_design().unwrap();
        assert!(matches!(
            d.root().bodies[0].geometry,
            BodyGeometry::TSpline(_)
        ));
    }

    #[test]
    fn split_lumps_makes_one_body_per_lump() {
        let a = cube(Point3::ORIGIN, 1.0);
        let b = cube(Point3::new(3.0, 0.0, 0.0), 1.0);
        // Merge b's topology into a second lump of a.
        let mut t = a.topology().clone();
        let body = a.body_id();
        let lump = t.add_lump(body).unwrap();
        let bt = b.topology();
        let mut vmap = HashMap::new();
        let mut emap = HashMap::new();
        for &l in &bt.body(b.body_id()).unwrap().lumps {
            for &s in &bt.lump(l).unwrap().shells {
                let ns = t.add_shell(lump, true).unwrap();
                for &f in bt.shell_faces(s) {
                    let nf = t.add_face(bt.face(f).unwrap().surface.clone(), ns).unwrap();
                    for &lp in bt.face_loops(f) {
                        let nl = t.add_loop(nf).unwrap();
                        for &ce in bt.loop_coedges(lp) {
                            let co = bt.coedge(ce).unwrap();
                            let e = bt.edge(co.edge).unwrap();
                            let ne = *emap.entry(co.edge).or_insert_with(|| {
                                let mut v = |x| {
                                    *vmap.entry(x).or_insert_with(|| {
                                        t.add_vertex(bt.vertex(x).unwrap().point)
                                    })
                                };
                                let (s, en) = (v(e.start), v(e.end));
                                t.add_edge_like(e, s, en).unwrap()
                            });
                            t.add_coedge(ne, nl, co.forward).unwrap();
                        }
                    }
                }
            }
        }
        let mut two = a.clone();
        *two.topology_mut() = t;
        let parts = split_lumps(&two);
        assert_eq!(parts.len(), 2);
        assert_eq!(parts[0].faces().len(), 6);
        assert_eq!(parts[1].faces().len(), 6);
        assert!(parts[1].validate().is_empty());
        assert!((parts[1].bounding_box().min.x - 2.5).abs() < 1e-9);
        let v = tess::mesh_volume(
            &tess::tessellate_body(&parts[1], &TessellationSettings::default()).unwrap(),
        );
        assert!((v - 1.0).abs() < 1e-9);
    }
}
