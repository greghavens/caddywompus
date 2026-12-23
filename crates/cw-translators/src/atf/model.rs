//! The neutral object model (translators-and-derivatives.md §2.7).
//!
//! A run moves one [`Universe`] from a producer to a consumer. The universe holds one
//! [`AtfFile`] (name, length unit, file properties) whose root is an assembly or a part, and
//! an arena of [`AtfNode`]s. Containers ([`AtfData::Assembly`], [`AtfData::Part`],
//! [`AtfData::GeometricSet`]) own their children; an [`AtfData::Instance`] places a part or
//! an assembly with a transform. The model is in memory only (§2.7: no ATF object is
//! persisted; only the consumer's format is).
//!
//! [`ObjectKind`] lists the 32 object kinds a full consumer accepts, in the order of the
//! `Consume` overloads (§2.4).

use cw_brep::BRepBody;
use cw_geom::Curve3D;
use cw_math::{BoundingBox3, Matrix4, Point3, Vector3};

use super::extension::ExtensionDataContent;
use crate::units::AtfUnit;

/// An index into the universe's node arena.
pub type NodeId = usize;

/// The 32 object kinds of `IConsumer::Consume` (§2.4), in the order of the overload list.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ObjectKind {
    /// `SnapshotStream`.
    SnapshotStream,
    /// `IAnimation`.
    Animation,
    /// `IAnnotationCallout`.
    AnnotationCallout,
    /// `IAnnotationCalloutElement`.
    AnnotationCalloutElement,
    /// `IAssembly`.
    Assembly,
    /// `IAssemblyFeatureOverride`.
    AssemblyFeatureOverride,
    /// `IBrep`.
    Brep,
    /// `ICamera`.
    Camera,
    /// `IConfig`.
    Config,
    /// `ICoordSys`.
    CoordSys,
    /// `ICurve`.
    Curve,
    /// `IExtensionGeometry`.
    ExtensionGeometry,
    /// `IFile`.
    File,
    /// `IGenericObject`.
    GenericObject,
    /// `IGeometricSet`.
    GeometricSet,
    /// `IGroup`.
    Group,
    /// `IInstance`.
    Instance,
    /// `ILayer`.
    Layer,
    /// `ILight`.
    Light,
    /// `ILod`.
    Lod,
    /// `IMaterial`.
    Material,
    /// `IMaterialTexture`.
    MaterialTexture,
    /// `IPart`.
    Part,
    /// `IPoint`.
    Point,
    /// `IPointCloud`.
    PointCloud,
    /// `IPolygonMesh`.
    PolygonMesh,
    /// `IRenderStyle`.
    RenderStyle,
    /// `ISketch`.
    Sketch,
    /// `IView`.
    View,
    /// `IWorkAxis`.
    WorkAxis,
    /// `IWorkPlane`.
    WorkPlane,
    /// `IWorkPoint`.
    WorkPoint,
}

impl ObjectKind {
    /// The 32 kinds in overload order.
    pub const ALL: [ObjectKind; 32] = [
        Self::SnapshotStream,
        Self::Animation,
        Self::AnnotationCallout,
        Self::AnnotationCalloutElement,
        Self::Assembly,
        Self::AssemblyFeatureOverride,
        Self::Brep,
        Self::Camera,
        Self::Config,
        Self::CoordSys,
        Self::Curve,
        Self::ExtensionGeometry,
        Self::File,
        Self::GenericObject,
        Self::GeometricSet,
        Self::Group,
        Self::Instance,
        Self::Layer,
        Self::Light,
        Self::Lod,
        Self::Material,
        Self::MaterialTexture,
        Self::Part,
        Self::Point,
        Self::PointCloud,
        Self::PolygonMesh,
        Self::RenderStyle,
        Self::Sketch,
        Self::View,
        Self::WorkAxis,
        Self::WorkPlane,
        Self::WorkPoint,
    ];

    /// True for the kinds that own children in the traversal.
    #[must_use]
    pub const fn is_container(self) -> bool {
        matches!(self, Self::Assembly | Self::Part | Self::GeometricSet)
    }
}

/// An 8-bit RGBA colour.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub struct Rgba {
    /// Red.
    pub r: u8,
    /// Green.
    pub g: u8,
    /// Blue.
    pub b: u8,
    /// Alpha (255 is opaque).
    pub a: u8,
}

impl Rgba {
    /// An opaque colour.
    #[must_use]
    pub const fn rgb(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b, a: 255 }
    }

    /// The colour as unit floats.
    #[must_use]
    pub fn to_unit(self) -> [f64; 4] {
        [self.r, self.g, self.b, self.a].map(|c| f64::from(c) / 255.0)
    }
}

/// A triangle mesh in the neutral model (`IPolygonMesh`, §2.7).
///
/// Normals and texture coordinates, when present, are per position. `face_segments`, when
/// present, gives the source B-Rep face of every triangle (`PolygonMeshWithSrcBrepInfo`);
/// `triangle_colors`, when present, one colour per triangle.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AtfMesh {
    /// Vertex positions.
    pub positions: Vec<Point3>,
    /// Per-vertex normals (empty when absent).
    pub normals: Vec<Vector3>,
    /// Per-vertex texture coordinates (empty when absent).
    pub uvs: Vec<[f64; 2]>,
    /// Triangles as position indices, counter-clockwise seen from outside.
    pub triangles: Vec<[u32; 3]>,
    /// Source face index per triangle (empty when absent).
    pub face_segments: Vec<u32>,
    /// Colour per triangle (empty when absent).
    pub triangle_colors: Vec<Rgba>,
    /// The polygons the triangles came from (empty when the mesh is plain triangles):
    /// polygon `k` has `polygon_sizes[k]` corners and is the fan of its next
    /// `polygon_sizes[k] - 2` triangles, all sharing the polygon's first corner.
    pub polygon_sizes: Vec<u32>,
}

impl AtfMesh {
    /// True when the mesh has no triangle.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }

    /// The geometric normal of triangle `i` (unit length; zero for a degenerate triangle).
    #[must_use]
    pub fn triangle_normal(&self, i: usize) -> Vector3 {
        let [a, b, c] = self.triangles[i].map(|k| self.positions[k as usize]);
        (b - a)
            .cross(c - a)
            .try_normalized()
            .unwrap_or(Vector3::new(0.0, 0.0, 0.0))
    }

    /// The mesh with every position (and normal) transformed by `m`.
    #[must_use]
    pub fn transformed(&self, m: &Matrix4) -> AtfMesh {
        let mut out = self.clone();
        for p in &mut out.positions {
            *p = m.transform_point(*p);
        }
        for n in &mut out.normals {
            *n = m.transform_vector(*n).try_normalized().unwrap_or(*n);
        }
        // A mirroring transform flips the winding.
        if m.determinant() < 0.0 {
            if let Some(polys) = self.polygons() {
                let reversed: Vec<Vec<u32>> = polys
                    .into_iter()
                    .map(|p| {
                        std::iter::once(p[0])
                            .chain(p[1..].iter().rev().copied())
                            .collect()
                    })
                    .collect();
                out.set_polygons(&reversed);
            } else {
                for t in &mut out.triangles {
                    t.swap(1, 2);
                }
            }
        }
        out
    }

    /// The polygons as corner lists, when `polygon_sizes` describes the triangles.
    #[must_use]
    pub fn polygons(&self) -> Option<Vec<Vec<u32>>> {
        if self.polygon_sizes.is_empty() {
            return None;
        }
        let mut out = Vec::with_capacity(self.polygon_sizes.len());
        let mut t = 0usize;
        for &n in &self.polygon_sizes {
            if n < 3 {
                return None;
            }
            let fan = self.triangles.get(t..t + n as usize - 2)?;
            let mut corners = vec![fan[0][0], fan[0][1], fan[0][2]];
            for w in fan.windows(2) {
                if w[1][0] != fan[0][0] || w[1][1] != w[0][2] {
                    return None;
                }
                corners.push(w[1][2]);
            }
            out.push(corners);
            t += n as usize - 2;
        }
        (t == self.triangles.len()).then_some(out)
    }

    /// Replaces the triangles with the fans of `polygons` and records their sizes; the
    /// per-triangle channels are cleared when their length no longer matches.
    pub fn set_polygons(&mut self, polygons: &[Vec<u32>]) {
        self.triangles.clear();
        self.polygon_sizes.clear();
        for p in polygons.iter().filter(|p| p.len() >= 3) {
            for k in 1..p.len() - 1 {
                self.triangles.push([p[0], p[k], p[k + 1]]);
            }
            self.polygon_sizes
                .push(u32::try_from(p.len()).unwrap_or(u32::MAX));
        }
        if self.face_segments.len() != self.triangles.len() {
            self.face_segments.clear();
        }
        if self.triangle_colors.len() != self.triangles.len() {
            self.triangle_colors.clear();
        }
    }

    /// The mesh with every coordinate multiplied by `s`.
    #[must_use]
    pub fn scaled(&self, s: f64) -> AtfMesh {
        let mut out = self.clone();
        for p in &mut out.positions {
            *p = Point3::new(p.x * s, p.y * s, p.z * s);
        }
        out
    }

    /// Appends `other`, offsetting its indices. Optional channels survive only when both
    /// meshes carry them (or `self` is empty).
    pub fn append(&mut self, other: &AtfMesh) {
        let was_empty = self.positions.is_empty();
        let base = u32::try_from(self.positions.len()).unwrap_or(u32::MAX);
        let keep = |mine: bool, theirs: bool| (was_empty || mine) && theirs;
        let normals = keep(!self.normals.is_empty(), !other.normals.is_empty());
        let uvs = keep(!self.uvs.is_empty(), !other.uvs.is_empty());
        let segs = keep(
            !self.face_segments.is_empty(),
            !other.face_segments.is_empty(),
        );
        let cols = keep(
            !self.triangle_colors.is_empty(),
            !other.triangle_colors.is_empty(),
        );
        let polys = keep(
            !self.polygon_sizes.is_empty(),
            !other.polygon_sizes.is_empty(),
        );
        self.positions.extend_from_slice(&other.positions);
        if normals {
            self.normals.extend_from_slice(&other.normals);
        } else {
            self.normals.clear();
        }
        if uvs {
            self.uvs.extend_from_slice(&other.uvs);
        } else {
            self.uvs.clear();
        }
        self.triangles
            .extend(other.triangles.iter().map(|t| t.map(|i| i + base)));
        if segs {
            self.face_segments.extend_from_slice(&other.face_segments);
        } else {
            self.face_segments.clear();
        }
        if cols {
            self.triangle_colors
                .extend_from_slice(&other.triangle_colors);
        } else {
            self.triangle_colors.clear();
        }
        if polys {
            self.polygon_sizes.extend_from_slice(&other.polygon_sizes);
        } else {
            self.polygon_sizes.clear();
        }
    }

    /// The bounding box of the positions.
    #[must_use]
    pub fn bounding_box(&self) -> Option<BoundingBox3> {
        BoundingBox3::from_points(&self.positions)
    }

    /// Unit area-weighted vertex normals computed from the triangles.
    #[must_use]
    pub fn computed_normals(&self) -> Vec<Vector3> {
        let mut acc = vec![Vector3::new(0.0, 0.0, 0.0); self.positions.len()];
        for t in &self.triangles {
            let [a, b, c] = t.map(|k| self.positions[k as usize]);
            let n = (b - a).cross(c - a);
            for &k in t {
                acc[k as usize] += n;
            }
        }
        acc.into_iter()
            .map(|n| n.try_normalized().unwrap_or(Vector3::new(0.0, 0.0, 1.0)))
            .collect()
    }
}

/// A camera (`ICamera`, §2.7).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    /// Eye point.
    pub eye: Point3,
    /// Target point.
    pub target: Point3,
    /// Up vector.
    pub up: Vector3,
    /// Perspective (true) or orthographic.
    pub perspective: bool,
    /// Vertical field of view, radians (perspective).
    pub field_of_view: f64,
}

/// The light types of §2.7 (`IDirectionalLightData`, `IDiskLightData`, `IDomeLightData`,
/// `IRectLightData`, `ISphereLightData`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LightKind {
    /// Directional light.
    Directional,
    /// Disk light.
    Disk,
    /// Dome (environment) light.
    Dome,
    /// Rectangular area light.
    Rect,
    /// Sphere light.
    Sphere,
}

/// A light (`ILight`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Light {
    /// The light type.
    pub kind: LightKind,
    /// Colour.
    pub color: Rgba,
    /// Intensity (unitless multiplier).
    pub intensity: f64,
    /// Placement.
    pub transform: Matrix4,
}

/// A render style (`IRenderStyle` / `CommonRenderStyle`): the visual appearance.
#[derive(Clone, Debug, PartialEq)]
pub struct RenderStyle {
    /// Diffuse colour.
    pub color: Rgba,
    /// Optional texture image file.
    pub texture: Option<String>,
}

/// A physical material (`IMaterial`).
#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    /// Density, kg/m³, when known.
    pub density: Option<f64>,
}

/// The payload of a node.
#[derive(Clone, Debug, PartialEq)]
pub enum AtfData {
    /// `IAssembly`: children are instances (and sets).
    Assembly {
        /// Child nodes.
        children: Vec<NodeId>,
    },
    /// `IPart`: children are geometry and geometric sets.
    Part {
        /// Child nodes.
        children: Vec<NodeId>,
    },
    /// `IInstance`: places `target` (a part or an assembly).
    Instance {
        /// The placed part or assembly.
        target: NodeId,
        /// The placement.
        transform: Matrix4,
    },
    /// `IGeometricSet`: a geometry container inside a part.
    GeometricSet {
        /// Child nodes.
        children: Vec<NodeId>,
    },
    /// `IGroup`: a named membership list.
    Group {
        /// Member nodes.
        members: Vec<NodeId>,
    },
    /// `ILayer`: a named membership list.
    Layer {
        /// Member nodes.
        members: Vec<NodeId>,
    },
    /// `IBrep`: a B-Rep body; `solid` false means a surface (sheet) body.
    Brep {
        /// The body.
        body: Box<BRepBody>,
        /// Solid (true) or surface body.
        solid: bool,
    },
    /// `IPolygonMesh`.
    PolygonMesh(AtfMesh),
    /// `ICurve`: a free curve (wireframe).
    Curve(Curve3D),
    /// `IPoint`: a free point.
    Point(Point3),
    /// `ISketch`: curves and points in a placed sketch plane (stored in model space).
    Sketch {
        /// The sketch placement.
        transform: Matrix4,
        /// The sketch curves, model space.
        curves: Vec<Curve3D>,
        /// The sketch points, model space.
        points: Vec<Point3>,
    },
    /// `IWorkPlane`.
    WorkPlane {
        /// Origin.
        origin: Point3,
        /// Unit normal.
        normal: Vector3,
        /// In-plane X direction.
        x_axis: Vector3,
    },
    /// `IWorkAxis`.
    WorkAxis {
        /// Origin.
        origin: Point3,
        /// Unit direction.
        direction: Vector3,
    },
    /// `IWorkPoint`.
    WorkPoint(Point3),
    /// `ICoordSys`.
    CoordSys(Matrix4),
    /// `ICamera`.
    Camera(Camera),
    /// `IView`: a named view with its camera.
    View {
        /// The view camera.
        camera: Camera,
        /// True for the active view of its component.
        active: bool,
    },
    /// `ILight`.
    Light(Light),
    /// `IMaterial`.
    Material(Material),
    /// `IMaterialTexture`: a texture image file.
    MaterialTexture {
        /// The image path.
        path: String,
    },
    /// `IRenderStyle`.
    RenderStyle(RenderStyle),
    /// `IConfig`.
    Config,
    /// `ILod`: a level of detail.
    Lod {
        /// The level.
        level: u32,
    },
    /// `IPointCloud`.
    PointCloud(Vec<Point3>),
    /// `IAnimation`.
    Animation,
    /// `IAnnotationCallout`.
    AnnotationCallout {
        /// The callout text.
        text: String,
        /// The anchor.
        position: Point3,
    },
    /// `IAnnotationCalloutElement`.
    AnnotationCalloutElement {
        /// The element text.
        text: String,
    },
    /// `IAssemblyFeatureOverride`.
    AssemblyFeatureOverride,
    /// `IExtensionGeometry`: geometry carried only as extension data.
    ExtensionGeometry,
    /// `IGenericObject`.
    GenericObject,
    /// `SnapshotStream`: an opaque byte stream.
    SnapshotStream(Vec<u8>),
}

impl AtfData {
    /// The object kind of the payload.
    #[must_use]
    pub fn kind(&self) -> ObjectKind {
        match self {
            Self::Assembly { .. } => ObjectKind::Assembly,
            Self::Part { .. } => ObjectKind::Part,
            Self::Instance { .. } => ObjectKind::Instance,
            Self::GeometricSet { .. } => ObjectKind::GeometricSet,
            Self::Group { .. } => ObjectKind::Group,
            Self::Layer { .. } => ObjectKind::Layer,
            Self::Brep { .. } => ObjectKind::Brep,
            Self::PolygonMesh(_) => ObjectKind::PolygonMesh,
            Self::Curve(_) => ObjectKind::Curve,
            Self::Point(_) => ObjectKind::Point,
            Self::Sketch { .. } => ObjectKind::Sketch,
            Self::WorkPlane { .. } => ObjectKind::WorkPlane,
            Self::WorkAxis { .. } => ObjectKind::WorkAxis,
            Self::WorkPoint(_) => ObjectKind::WorkPoint,
            Self::CoordSys(_) => ObjectKind::CoordSys,
            Self::Camera(_) => ObjectKind::Camera,
            Self::View { .. } => ObjectKind::View,
            Self::Light(_) => ObjectKind::Light,
            Self::Material(_) => ObjectKind::Material,
            Self::MaterialTexture { .. } => ObjectKind::MaterialTexture,
            Self::RenderStyle(_) => ObjectKind::RenderStyle,
            Self::Config => ObjectKind::Config,
            Self::Lod { .. } => ObjectKind::Lod,
            Self::PointCloud(_) => ObjectKind::PointCloud,
            Self::Animation => ObjectKind::Animation,
            Self::AnnotationCallout { .. } => ObjectKind::AnnotationCallout,
            Self::AnnotationCalloutElement { .. } => ObjectKind::AnnotationCalloutElement,
            Self::AssemblyFeatureOverride => ObjectKind::AssemblyFeatureOverride,
            Self::ExtensionGeometry => ObjectKind::ExtensionGeometry,
            Self::GenericObject => ObjectKind::GenericObject,
            Self::SnapshotStream(_) => ObjectKind::SnapshotStream,
        }
    }

    /// The children a container owns (empty for leaves).
    #[must_use]
    pub fn children(&self) -> &[NodeId] {
        match self {
            Self::Assembly { children }
            | Self::Part { children }
            | Self::GeometricSet { children } => children,
            _ => &[],
        }
    }
}

/// One object of the universe.
#[derive(Clone, Debug, PartialEq)]
pub struct AtfNode {
    /// Display name.
    pub name: String,
    /// Visibility of the object itself.
    pub visible: bool,
    /// The render style applied to the object, when any.
    pub style: Option<NodeId>,
    /// Render styles of single faces of a B-Rep body (face id in the body's topology,
    /// style node); a face style wins over the body's style.
    pub face_styles: Vec<(cw_topology::FaceId, NodeId)>,
    /// Sub-entity ids of single faces of a B-Rep body (face id, sub-entity id), the names
    /// semantic PMI uses to refer to the faces.
    pub sub_entities: Vec<(cw_topology::FaceId, String)>,
    /// The physical material of the object, when any.
    pub material: Option<NodeId>,
    /// Persistent id (`PersistentIdSet`), when the producer exports one.
    pub persistent_id: Option<String>,
    /// Entity attributes (name/value pairs; the attribute `Consume` overload, §2.4).
    pub attributes: Vec<(String, String)>,
    /// Extension data attached to the object (§2.8).
    pub extensions: Vec<ExtensionDataContent>,
    /// The ids of the properties in the universe's property database linked to the object.
    pub property_ids: Vec<String>,
    /// The payload.
    pub data: AtfData,
}

impl AtfNode {
    /// A visible node without style, material, attributes or extension data.
    pub fn new(name: impl Into<String>, data: AtfData) -> Self {
        Self {
            name: name.into(),
            visible: true,
            style: None,
            face_styles: Vec::new(),
            sub_entities: Vec::new(),
            material: None,
            persistent_id: None,
            attributes: Vec::new(),
            extensions: Vec::new(),
            property_ids: Vec::new(),
            data,
        }
    }

    /// The object kind.
    #[must_use]
    pub fn kind(&self) -> ObjectKind {
        self.data.kind()
    }

    /// The first extension of `type_id`, when attached.
    #[must_use]
    pub fn extension(&self, type_id: &str) -> Option<&ExtensionDataContent> {
        self.extensions
            .iter()
            .find(|e| e.type_id.eq_ignore_ascii_case(type_id))
    }
}

/// `FileProperties` (§2.7): the descriptive header data most writers carry.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FileProperties {
    /// Title.
    pub title: String,
    /// Author.
    pub author: String,
    /// Organisation.
    pub organization: String,
    /// Description.
    pub description: String,
    /// Authorisation.
    pub authorization: String,
    /// The originating system.
    pub originating_system: String,
    /// Copyright notice.
    pub copyright: String,
    /// Custom string properties (name, value), in order.
    pub custom: Vec<(String, String)>,
}

impl FileProperties {
    /// The value of a custom string property.
    #[must_use]
    pub fn custom(&self, name: &str) -> Option<&str> {
        self.custom
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, v)| v.as_str())
    }
}

/// The value of a property in the property database.
#[derive(Clone, Debug, PartialEq)]
pub enum PropertyValue {
    /// A string.
    Text(String),
    /// A 32-bit integer.
    Integer(i32),
    /// A double.
    Real(f64),
    /// A boolean.
    Boolean(bool),
    /// A number with its unit, stored as given in the source (not converted).
    Measure {
        /// The number.
        value: f64,
        /// The unit's name (`millimetre`, `square inch`, `kilogram`, ...).
        unit: String,
    },
    /// Several values, in order.
    Set(Vec<PropertyValue>),
    /// References to other properties by id (a group of properties).
    References(Vec<String>),
}

/// One property of the property database.
#[derive(Clone, Debug, PartialEq)]
pub struct Property {
    /// The property id (unique per source entity).
    pub id: String,
    /// The display name.
    pub name: String,
    /// The value.
    pub value: PropertyValue,
}

/// `IFile`: the root of a translated file.
#[derive(Clone, Debug, PartialEq)]
pub struct AtfFile {
    /// File (design) name.
    pub name: String,
    /// The length unit of the file; `None` when the producer gives none (the STEP writer
    /// logs an error then, §6.1).
    pub length_unit: Option<AtfUnit>,
    /// File properties.
    pub properties: FileProperties,
    /// The root container (an assembly or a part).
    pub root: NodeId,
}

/// One placed leaf object reached through the instance tree.
#[derive(Clone, Debug, PartialEq)]
pub struct Occurrence {
    /// The leaf node.
    pub node: NodeId,
    /// Instance nodes from the root down to the leaf's container.
    pub path: Vec<NodeId>,
    /// The accumulated world transform.
    pub world: Matrix4,
    /// True when the leaf and every instance on the path are visible.
    pub visible: bool,
}

/// `ViewingData`: the scene's orientation vectors as a producer states them; each is
/// absent unless the producer specifies it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ViewingData {
    /// The world up vector.
    pub up: Option<Vector3>,
    /// The world front vector.
    pub front: Option<Vector3>,
    /// The world north vector.
    pub north: Option<Vector3>,
}

/// `IUniverse`: the arena of one run.
#[derive(Clone, Debug, PartialEq)]
pub struct Universe {
    nodes: Vec<AtfNode>,
    /// The scene's viewing data, when the producer supplies any. The design producer
    /// supplies none.
    pub viewing: Option<ViewingData>,
    /// The root file.
    pub file: AtfFile,
    /// The property database: typed properties nodes refer to by id.
    pub properties: Vec<Property>,
}

impl Universe {
    /// A universe whose root is a fresh empty part (or assembly when `assembly`).
    pub fn new(name: impl Into<String>, length_unit: Option<AtfUnit>, assembly: bool) -> Self {
        let name = name.into();
        let data = if assembly {
            AtfData::Assembly {
                children: Vec::new(),
            }
        } else {
            AtfData::Part {
                children: Vec::new(),
            }
        };
        Self {
            nodes: vec![AtfNode::new(name.clone(), data)],
            viewing: None,
            file: AtfFile {
                name,
                length_unit,
                properties: FileProperties::default(),
                root: 0,
            },
            properties: Vec::new(),
        }
    }

    /// Adds a node without linking it.
    pub fn add(&mut self, node: AtfNode) -> NodeId {
        self.nodes.push(node);
        self.nodes.len() - 1
    }

    /// Adds `node` as the last child of the container `parent`. A node added under a
    /// non-container is still added but stays unlinked.
    pub fn add_child(&mut self, parent: NodeId, node: AtfNode) -> NodeId {
        let id = self.add(node);
        if let Some(
            AtfData::Assembly { children }
            | AtfData::Part { children }
            | AtfData::GeometricSet { children },
        ) = self.nodes.get_mut(parent).map(|n| &mut n.data)
        {
            children.push(id);
        }
        id
    }

    /// The node `id`.
    ///
    /// # Panics
    /// When `id` is not in the arena.
    #[must_use]
    pub fn node(&self, id: NodeId) -> &AtfNode {
        &self.nodes[id]
    }

    /// The node `id`, mutably.
    ///
    /// # Panics
    /// When `id` is not in the arena.
    pub fn node_mut(&mut self, id: NodeId) -> &mut AtfNode {
        &mut self.nodes[id]
    }

    /// The node `id`, when present.
    #[must_use]
    pub fn get(&self, id: NodeId) -> Option<&AtfNode> {
        self.nodes.get(id)
    }

    /// Every node in arena order.
    #[must_use]
    pub fn nodes(&self) -> &[AtfNode] {
        &self.nodes
    }

    /// The root container.
    #[must_use]
    pub fn root(&self) -> NodeId {
        self.file.root
    }

    /// True when the root is an assembly.
    #[must_use]
    pub fn is_assembly(&self) -> bool {
        self.node(self.root()).kind() == ObjectKind::Assembly
    }

    /// Every leaf object reached from the root through containers and instances, in
    /// depth-first order, with its world transform. Instance cycles are cut.
    #[must_use]
    pub fn occurrences(&self) -> Vec<Occurrence> {
        let mut out = Vec::new();
        let mut path = Vec::new();
        self.walk(self.root(), Matrix4::IDENTITY, true, &mut path, &mut out);
        out
    }

    fn walk(
        &self,
        id: NodeId,
        world: Matrix4,
        visible: bool,
        path: &mut Vec<NodeId>,
        out: &mut Vec<Occurrence>,
    ) {
        let node = self.node(id);
        let visible = visible && node.visible;
        match &node.data {
            AtfData::Instance { target, transform } => {
                if path.contains(&id) {
                    return;
                }
                let mut w = world;
                // World = parent world · local placement.
                w = mul(&w, transform);
                path.push(id);
                self.walk(*target, w, visible, path, out);
                path.pop();
            }
            data if data.kind().is_container() => {
                for &c in data.children() {
                    self.walk(c, world, visible, path, out);
                }
            }
            _ => out.push(Occurrence {
                node: id,
                path: path.clone(),
                world,
                visible,
            }),
        }
    }
}

/// `a · b` for 4×4 matrices (column-vector convention: `b` is applied first).
#[must_use]
pub fn mul(a: &Matrix4, b: &Matrix4) -> Matrix4 {
    let mut m = [[0.0; 4]; 4];
    for (r, row) in m.iter_mut().enumerate() {
        for (c, cell) in row.iter_mut().enumerate() {
            *cell = (0..4).map(|k| a.m[r][k] * b.m[k][c]).sum();
        }
    }
    Matrix4::from_rows(m)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tri() -> AtfMesh {
        AtfMesh {
            positions: vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
            ],
            triangles: vec![[0, 1, 2]],
            ..AtfMesh::default()
        }
    }

    #[test]
    fn thirty_two_kinds_in_overload_order() {
        assert_eq!(ObjectKind::ALL.len(), 32);
        assert_eq!(ObjectKind::ALL[0], ObjectKind::SnapshotStream);
        assert_eq!(ObjectKind::ALL[31], ObjectKind::WorkPoint);
        let mut sorted = ObjectKind::ALL;
        sorted.sort();
        assert_eq!(sorted, ObjectKind::ALL);
    }

    #[test]
    fn occurrences_accumulate_transforms_and_visibility() {
        let mut u = Universe::new("asm", Some(AtfUnit::Centimeter), true);
        let part = u.add(AtfNode::new(
            "p",
            AtfData::Part {
                children: Vec::new(),
            },
        ));
        u.add_child(part, AtfNode::new("m", AtfData::PolygonMesh(tri())));
        let t = Matrix4::from_translation(Vector3::new(5.0, 0.0, 0.0));
        u.add_child(
            u.root(),
            AtfNode::new(
                "i1",
                AtfData::Instance {
                    target: part,
                    transform: t,
                },
            ),
        );
        let mut hidden = AtfNode::new(
            "i2",
            AtfData::Instance {
                target: part,
                transform: Matrix4::IDENTITY,
            },
        );
        hidden.visible = false;
        u.add_child(u.root(), hidden);
        let occ = u.occurrences();
        assert_eq!(occ.len(), 2);
        assert_eq!(
            occ[0].world.transform_point(Point3::new(0.0, 0.0, 0.0)),
            Point3::new(5.0, 0.0, 0.0)
        );
        assert!(occ[0].visible);
        assert!(!occ[1].visible);
        assert_eq!(occ[0].path.len(), 1);
    }

    #[test]
    fn mirrored_mesh_flips_winding() {
        let m = Matrix4::from_rows([
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        let t = tri().transformed(&m);
        assert_eq!(t.triangles[0], [0, 2, 1]);
        assert!(t.triangle_normal(0).z > 0.0);
    }

    #[test]
    fn append_offsets_indices_and_drops_missing_channels() {
        let mut a = tri();
        a.normals = vec![Vector3::new(0.0, 0.0, 1.0); 3];
        let b = tri();
        a.append(&b);
        assert_eq!(a.triangles[1], [3, 4, 5]);
        assert!(a.normals.is_empty());
        assert_eq!(a.computed_normals().len(), 6);
    }

    #[test]
    fn polygon_fans_survive_mirroring_and_appending() {
        let mut m = AtfMesh {
            positions: (0..5)
                .map(|k| Point3::new(f64::from(k), f64::from(k * k), 0.0))
                .collect(),
            ..AtfMesh::default()
        };
        m.set_polygons(&[vec![0, 1, 2, 3], vec![1, 4, 2], vec![0, 1]]);
        assert_eq!(m.polygon_sizes, [4, 3]);
        assert_eq!(m.triangles, [[0, 1, 2], [0, 2, 3], [1, 4, 2]]);
        let mut mirror = Matrix4::IDENTITY;
        mirror.set_cell(0, 0, -1.0).unwrap();
        let r = m.transformed(&mirror);
        assert_eq!(r.polygons().unwrap(), [vec![0, 3, 2, 1], vec![1, 2, 4]]);
        // Mirrored and rewound, each polygon still faces the way it did.
        for (k, first) in [(0, 0), (1, 0), (2, 2)] {
            assert!(
                r.triangle_normal(k).z * m.triangle_normal(first).z > 0.0,
                "{k}"
            );
        }
        // Appending a plain triangle mesh drops the polygon record.
        let mut a = m.clone();
        a.append(&tri());
        assert!(a.polygon_sizes.is_empty() && a.polygons().is_none());
        let mut b = m.clone();
        b.append(&m);
        assert_eq!(b.polygon_sizes, [4, 3, 4, 3]);
        assert_eq!(b.polygons().unwrap()[2], [5, 6, 7, 8]);
        // Sizes that do not match the triangles are not polygons.
        let mut bad = m.clone();
        bad.polygon_sizes = vec![5];
        assert!(bad.polygons().is_none());
    }
}
