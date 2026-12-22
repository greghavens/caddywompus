//! The assembly-relationship export of the active document.
//!
//! The export writes the components and their instances, the joints, the constraints, the
//! motion links and the component-pair relationships of the open design to one compact JSON
//! file, byte for byte as the original writes it (see [`crate::json_text`]). The top level,
//! each joint, each constraint, the joint alignment and motion, each degree of freedom and
//! each motion link keep their keys in the order written; every other object is written
//! with its keys sorted byte-wise. Joints and constraints carry a content hash, and each
//! component pair a relationship hash, computed by [`joint_hash`], [`constraint_hash`] and
//! [`relationship_hash`].
//!
//! The export is an internal tool in the original: a production build refuses it unless
//! the user holds an internal licence. It runs on any design with a root component,
//! single-part designs included.

use std::path::{Path, PathBuf};

use base64::Engine;
use sha2::{Digest, Sha256};

use crate::json_text::Json;

/// The folder, under `derivative` in the export temporary directory, that receives exports
/// written without an explicit path.
pub const DEFAULT_EXPORT_FOLDER: &str = "AssemblyRelationshipsInfo";

/// Whether the export may run: always outside production builds, and in a production build
/// only with an internal licence.
pub fn export_allowed(production_build: bool, internal_licence: bool) -> bool {
    !production_build || internal_licence
}

/// The stem of a default export file. The display name loses a trailing `.f3d` (letter
/// case ignored); then an empty name becomes `Unnamed`, characters below U+0020 are
/// removed, each of `<>:"/\|?*` becomes `_`, trailing dots and spaces are stripped, and an
/// empty result becomes `Unnamed`; last come `_` and the root component's persistent id.
pub fn default_export_stem(display_name: &str, root_component_id: &str) -> String {
    let bytes = display_name.as_bytes();
    let name = if bytes.len() >= 4 && bytes[bytes.len() - 4..].eq_ignore_ascii_case(b".f3d") {
        &display_name[..display_name.len() - 4]
    } else {
        display_name
    };
    let name = if name.is_empty() { "Unnamed" } else { name };
    let cleaned: String = name
        .chars()
        .filter(|&c| c >= '\u{20}')
        .map(|c| if "<>:\"/\\|?*".contains(c) { '_' } else { c })
        .collect();
    let trimmed = cleaned.trim_end_matches(['.', ' ']);
    let base = if trimmed.is_empty() {
        "Unnamed"
    } else {
        trimmed
    };
    format!("{base}_{root_component_id}")
}

/// The file an export without an explicit path writes:
/// `<temp>/Neutron/derivative/AssemblyRelationshipsInfo/<stem>/<stem>.json`, where `temp`
/// is the system temporary directory.
pub fn default_export_path(temp_dir: &Path, stem: &str) -> PathBuf {
    temp_dir
        .join("Neutron")
        .join("derivative")
        .join(DEFAULT_EXPORT_FOLDER)
        .join(stem)
        .join(format!("{stem}.json"))
}

/// A point or direction, written as `{x, y, z}`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[allow(missing_docs)]
pub struct Xyz {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Xyz {
    fn json(self) -> Json {
        Json::sorted(vec![
            ("x", Json::Float(self.x)),
            ("y", Json::Float(self.y)),
            ("z", Json::Float(self.z)),
        ])
    }
}

/// A 4×4 transform: its 16 values in the order held.
pub type Transform16 = [f64; 16];

/// The identity transform.
pub const IDENTITY: Transform16 = [
    1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
];

/// The kind of a referenced geometry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum GeomType {
    Face,
    Edge,
    Axis,
    Plane,
    SketchProfile,
    SketchEdge,
    SketchPoint,
    Point,
    #[default]
    Unknown,
}

impl GeomType {
    /// The written name.
    pub fn name(self) -> &'static str {
        match self {
            Self::Face => "face",
            Self::Edge => "edge",
            Self::Axis => "axis",
            Self::Plane => "plane",
            Self::SketchProfile => "sketch_profile",
            Self::SketchEdge => "sketch_edge",
            Self::SketchPoint => "sketch_point",
            Self::Point => "point",
            Self::Unknown => "unknown",
        }
    }
}

/// One `{geometry, role}` reference of a work geometry's definition.
#[derive(Clone, Debug, PartialEq)]
pub struct DefinitionReference {
    /// The referenced geometry.
    pub geometry: Geometry,
    /// Its role.
    pub role: String,
}

/// The coordinate system of a work geometry.
#[derive(Clone, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct WorkCoordinateSystem {
    pub definition_references: Vec<DefinitionReference>,
    pub has_default_name: bool,
    pub name: String,
    pub transform: Transform16,
}

/// What a geometry knows about the work geometry it is.
#[derive(Clone, Debug, PartialEq)]
pub struct WorkGeomInfo {
    /// `origin`, `construction`, `coordinate_system` or `unknown`.
    pub work_geometry_kind: String,
    /// The name.
    pub name: String,
    /// Whether the name is the default one.
    pub has_default_name: bool,
    /// `root`, `occurrence` or `unknown`.
    pub owner_scope: String,
    /// The owning occurrence's depth.
    pub owner_occurrence_depth: i64,
    /// The origin geometry's name, when it is one.
    pub origin_name: Option<String>,
    /// The plane definition name, when known.
    pub definition_type: Option<String>,
    /// The definition's parameter value, when it has one.
    pub parameter_value: Option<f64>,
    /// The frame `(origin, direction)`, when known.
    pub frame: Option<(Xyz, Xyz)>,
    /// The coordinate system, when it is one.
    pub coordinate_system: Option<WorkCoordinateSystem>,
    /// The definition's references; omitted when empty.
    pub definition_references: Vec<DefinitionReference>,
}

fn references_json(refs: &[DefinitionReference]) -> Json {
    Json::Array(
        refs.iter()
            .map(|r| {
                Json::sorted(vec![
                    ("geometry", r.geometry.json()),
                    ("role", Json::str(&r.role)),
                ])
            })
            .collect(),
    )
}

impl WorkGeomInfo {
    fn json(&self) -> Json {
        let mut e = vec![
            ("work_geometry_kind", Json::str(&self.work_geometry_kind)),
            ("name", Json::str(&self.name)),
            ("has_default_name", Json::Bool(self.has_default_name)),
            ("owner_scope", Json::str(&self.owner_scope)),
            (
                "owner_occurrence_depth",
                Json::Int(self.owner_occurrence_depth),
            ),
        ];
        if let Some(o) = &self.origin_name {
            e.push(("origin_name", Json::str(o)));
        }
        if let Some(d) = &self.definition_type {
            e.push(("definition_type", Json::str(d)));
        }
        if let Some(p) = self.parameter_value {
            e.push(("parameter_value", Json::Float(p)));
        }
        if let Some((origin, direction)) = self.frame {
            e.push((
                "frame",
                Json::sorted(vec![
                    ("direction", direction.json()),
                    ("origin", origin.json()),
                ]),
            ));
        }
        if let Some(cs) = &self.coordinate_system {
            let mut c = vec![
                ("has_default_name", Json::Bool(cs.has_default_name)),
                ("name", Json::str(&cs.name)),
                ("transform", Json::floats(&cs.transform)),
            ];
            if !cs.definition_references.is_empty() {
                c.push((
                    "definition_references",
                    references_json(&cs.definition_references),
                ));
            }
            e.push(("coordinate_system", Json::sorted(c)));
        }
        if !self.definition_references.is_empty() {
            e.push((
                "definition_references",
                references_json(&self.definition_references),
            ));
        }
        Json::sorted(e)
    }
}

/// A referenced geometry: `{body_tag, geom_type, sequence_id, tags, work_geom_info}`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Geometry {
    /// The kind.
    pub geom_type: GeomType,
    /// The naming tags.
    pub tags: String,
    /// The sequence id; written as `null` when absent or negative.
    pub sequence_id: Option<i64>,
    /// The body tag; written as `null` when absent or empty.
    pub body_tag: Option<String>,
    /// The work-geometry information, when the geometry is work geometry.
    pub work_geom_info: Option<WorkGeomInfo>,
}

impl Geometry {
    /// Whether nothing is known about the geometry: unknown kind and no tags. Such a
    /// geometry is written as `{}` in a joint.
    pub fn is_empty(&self) -> bool {
        self.geom_type == GeomType::Unknown && self.tags.is_empty()
    }

    fn json(&self) -> Json {
        let mut e = vec![
            (
                "body_tag",
                match &self.body_tag {
                    Some(t) if !t.is_empty() => Json::str(t),
                    _ => Json::Null,
                },
            ),
            ("geom_type", Json::str(self.geom_type.name())),
            (
                "sequence_id",
                match self.sequence_id {
                    Some(s) if s >= 0 => Json::Int(s),
                    _ => Json::Null,
                },
            ),
            ("tags", Json::str(&self.tags)),
        ];
        if let Some(w) = &self.work_geom_info {
            e.push(("work_geom_info", w.json()));
        }
        Json::sorted(e)
    }

    fn slot_json(&self) -> Json {
        if self.is_empty() {
            Json::Object(Vec::new())
        } else {
            self.json()
        }
    }
}

/// How two vectors are aligned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum AxisAlignment {
    Aligned,
    AntiAligned,
    Parallel,
}

impl AxisAlignment {
    /// The written name.
    pub fn name(self) -> &'static str {
        match self {
            Self::Aligned => "Aligned",
            Self::AntiAligned => "AntiAligned",
            Self::Parallel => "Parallel",
        }
    }
}

/// The relationship kind, written as `type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum RelationshipType {
    Align,
    Angle,
    Center,
    Tangent,
    Joint,
    AsBuilt,
    JointConstraint,
    Unknown,
}

impl RelationshipType {
    /// The written name.
    pub fn name(self) -> &'static str {
        match self {
            Self::Align => "Align",
            Self::Angle => "Angle",
            Self::Center => "Center",
            Self::Tangent => "Tangent",
            Self::Joint => "Joint",
            Self::AsBuilt => "As-Built",
            Self::JointConstraint => "JointConstraint",
            Self::Unknown => "Unknown",
        }
    }
}

/// A joint's motion kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum MotionType {
    Rigid,
    Revolute,
    Slider,
    Cylindrical,
    PinSlot,
    Planar,
    Ball,
    RigidGroup,
    PinPlane,
    RollPlane,
    BallSlot,
    BallPlane,
    Unknown,
}

impl MotionType {
    /// The written name.
    pub fn name(self) -> &'static str {
        match self {
            Self::Rigid => "Rigid",
            Self::Revolute => "Revolute",
            Self::Slider => "Slider",
            Self::Cylindrical => "Cylindrical",
            Self::PinSlot => "Pin-Slot",
            Self::Planar => "Planar",
            Self::Ball => "Ball",
            Self::RigidGroup => "Rigid Group",
            Self::PinPlane => "Pin-Plane",
            Self::RollPlane => "Roll-Plane",
            Self::BallSlot => "Ball-Slot",
            Self::BallPlane => "Ball-Plane",
            Self::Unknown => "Unknown",
        }
    }
}

/// The constraint sub-type names, indexed by sub-type code.
pub const CONSTRAINT_SUB_TYPES: [&str; 28] = [
    "VecVec",
    "PointPoint",
    "PointLine",
    "PointPlane",
    "LineLine",
    "LinePlane",
    "PlanePlane",
    "Insert",
    "PointMidplane",
    "LineMidplane",
    "PlaneMidplane",
    "MidplaneMidplane",
    "CylPlane",
    "PlaneCone",
    "SpherePlane",
    "CylCyl",
    "CylCone",
    "CylSphere",
    "ConeCone",
    "SphereCone",
    "SphereSphere",
    "PlaneCir",
    "CirCyl",
    "LineCyl",
    "CirCir",
    "LineCir",
    "SurSur",
    "Transitional",
];

/// The written sub-type of a code: its name, or an empty string when absent or out of range.
pub fn constraint_sub_type_name(code: Option<usize>) -> &'static str {
    code.and_then(|c| CONSTRAINT_SUB_TYPES.get(c).copied())
        .unwrap_or("")
}

/// The rotation of a joint's motion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum Rotation {
    None,
    X,
    Y,
    Z,
    GimbaledZxz,
    Unknown,
}

impl Rotation {
    /// The written name.
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::X => "X",
            Self::Y => "Y",
            Self::Z => "Z",
            Self::GimbaledZxz => "GimbaledZXZ",
            Self::Unknown => "Unknown",
        }
    }
}

/// The translation of a joint's motion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum Translation {
    None,
    X,
    Y,
    Z,
    Xy,
    Xz,
    Yz,
    Unknown,
}

impl Translation {
    /// The written name.
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::X => "X",
            Self::Y => "Y",
            Self::Z => "Z",
            Self::Xy => "XY",
            Self::Xz => "XZ",
            Self::Yz => "YZ",
            Self::Unknown => "Unknown",
        }
    }
}

/// One instance of a component.
#[derive(Clone, Debug, PartialEq)]
pub struct ComponentInstance {
    /// The instance id.
    pub instance: String,
    /// The per-component instance counter as text: `0` for the root, then `1`, `2`, ….
    pub occurrence_index: String,
    /// The occurrence ids from the root down; empty for the root.
    pub occurrence_path: Vec<String>,
    /// The placement.
    pub transform: Transform16,
}

/// A component with its instances.
#[derive(Clone, Debug, PartialEq)]
pub struct ComponentInstances {
    /// The component id.
    pub component: String,
    /// Its instances.
    pub component_instances: Vec<ComponentInstance>,
}

impl ComponentInstances {
    fn json(&self) -> Json {
        Json::sorted(vec![
            ("component", Json::str(&self.component)),
            (
                "component_instances",
                Json::Array(
                    self.component_instances
                        .iter()
                        .map(|i| {
                            Json::sorted(vec![
                                ("instance", Json::str(&i.instance)),
                                ("occurrence_index", Json::str(&i.occurrence_index)),
                                ("occurrence_path", Json::strs(&i.occurrence_path)),
                                ("transform", Json::floats(&i.transform)),
                            ])
                        })
                        .collect(),
                ),
            ),
        ])
    }
}

/// A joint's alignment.
#[derive(Clone, Copy, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct JointAlignment {
    pub angle_z: f64,
    pub angle_x: f64,
    pub angle_y: f64,
    pub offset_x: f64,
    pub offset_y: f64,
    pub offset_z: f64,
    pub z_axis_alignment: AxisAlignment,
    pub x_axis_alignment: AxisAlignment,
}

impl JointAlignment {
    fn json(&self) -> Json {
        Json::ordered(vec![
            ("angle_z", Json::Float(self.angle_z)),
            ("angle_x", Json::Float(self.angle_x)),
            ("angle_y", Json::Float(self.angle_y)),
            ("offset_x", Json::Float(self.offset_x)),
            ("offset_y", Json::Float(self.offset_y)),
            ("offset_z", Json::Float(self.offset_z)),
            ("z_axis_alignment", Json::str(self.z_axis_alignment.name())),
            ("x_axis_alignment", Json::str(self.x_axis_alignment.name())),
        ])
    }

    fn numbers(&self) -> [f64; 6] {
        [
            self.angle_z,
            self.angle_x,
            self.angle_y,
            self.offset_x,
            self.offset_y,
            self.offset_z,
        ]
    }
}

/// A joint's motion.
#[derive(Clone, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct JointMotion {
    pub rotation: Rotation,
    pub translation: Translation,
    pub primary_direction: Geometry,
    pub primary_direction_relative_to_operand1: bool,
    pub secondary_direction: Geometry,
    pub secondary_direction_relative_to_operand1: bool,
}

impl JointMotion {
    fn json(&self) -> Json {
        Json::ordered(vec![
            ("rotation", Json::str(self.rotation.name())),
            ("translation", Json::str(self.translation.name())),
            ("primary_direction", self.primary_direction.slot_json()),
            (
                "primary_direction_relative_to_operand1",
                Json::Bool(self.primary_direction_relative_to_operand1),
            ),
            ("secondary_direction", self.secondary_direction.slot_json()),
            (
                "secondary_direction_relative_to_operand1",
                Json::Bool(self.secondary_direction_relative_to_operand1),
            ),
        ])
    }
}

/// One degree of freedom of a joint.
#[derive(Clone, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct Dof {
    /// As stored (`Rotate`, `Translate`, …).
    pub dof_type: String,
    pub home: f64,
    pub min: Option<f64>,
    pub max: Option<f64>,
    pub rest: Option<f64>,
    pub reverse: bool,
    pub current_value: f64,
    pub is_locked: bool,
}

impl Dof {
    fn json(&self) -> Json {
        Json::ordered(vec![
            ("dof_type", Json::str(&self.dof_type)),
            ("home", Json::Float(self.home)),
            ("min", Json::opt_float(self.min)),
            ("max", Json::opt_float(self.max)),
            ("rest", Json::opt_float(self.rest)),
            ("reverse", Json::Bool(self.reverse)),
            ("current_value", Json::Float(self.current_value)),
            ("is_locked", Json::Bool(self.is_locked)),
        ])
    }
}

/// How a joint origin is positioned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum PositionMode {
    Simple,
    BetweenTwoFaces,
    TwoEdgeIntersection,
}

impl PositionMode {
    /// The written name.
    pub fn name(self) -> &'static str {
        match self {
            Self::Simple => "Simple",
            Self::BetweenTwoFaces => "Between two faces",
            Self::TwoEdgeIntersection => "Two edge intersection",
        }
    }
}

/// The reorientation of a joint origin.
#[derive(Clone, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct Reorient {
    pub angle_z: f64,
    pub offset_x: f64,
    pub offset_y: f64,
    pub offset_z: f64,
    pub x_axis: Geometry,
    pub z_axis: Geometry,
    pub z_flipped: bool,
}

/// The global reorientation of a joint origin.
#[derive(Clone, Copy, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct GlobalReorient {
    pub angle: f64,
    pub param_u: f64,
    pub param_v: f64,
    pub polar_angle: f64,
}

/// The snap parameters of a joint origin.
#[derive(Clone, Debug, Default, PartialEq)]
#[allow(missing_docs)]
pub struct SnapParameters {
    pub bounding_box_index: Option<i64>,
    pub local_point: Option<Xyz>,
    pub path_distance: Option<f64>,
    pub path_parameter: Option<f64>,
    pub raw_t: Option<f64>,
    pub raw_u: Option<f64>,
    pub raw_v: Option<f64>,
    pub t: Option<f64>,
    /// `(param0, param1, param2)`; all three within 1e-6 of -1 mean unset and give `{}`.
    pub tangent_params: Option<[f64; 3]>,
    pub u: Option<f64>,
    pub v: Option<f64>,
}

impl SnapParameters {
    fn json(&self) -> Json {
        let tangent = match self.tangent_params {
            None => Json::Null,
            Some(p) if p.iter().all(|x| (x + 1.0).abs() <= 1e-6) => Json::Object(Vec::new()),
            Some([a, b, c]) => Json::sorted(vec![
                ("param0", Json::Float(a)),
                ("param1", Json::Float(b)),
                ("param2", Json::Float(c)),
            ]),
        };
        Json::sorted(vec![
            (
                "bounding_box_index",
                self.bounding_box_index.map_or(Json::Null, Json::Int),
            ),
            (
                "local_point",
                self.local_point.map_or(Json::Null, Xyz::json),
            ),
            ("path_distance", Json::opt_float(self.path_distance)),
            ("path_parameter", Json::opt_float(self.path_parameter)),
            ("raw_t", Json::opt_float(self.raw_t)),
            ("raw_u", Json::opt_float(self.raw_u)),
            ("raw_v", Json::opt_float(self.raw_v)),
            ("t", Json::opt_float(self.t)),
            ("tangent_params", tangent),
            ("u", Json::opt_float(self.u)),
            ("v", Json::opt_float(self.v)),
        ])
    }
}

/// One side's joint origin.
#[derive(Clone, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct JointOrigin {
    /// `None` gives `{}`.
    pub global_reorient: Option<GlobalReorient>,
    pub name: String,
    pub position_mode: PositionMode,
    pub reference_geometry1: Geometry,
    pub reference_geometry2: Geometry,
    pub reorient: Reorient,
    pub secondary_snap_geometry: Geometry,
    /// A key-point name (`StartKeyPoint` … `ParameterPointOnAxis`).
    pub secondary_snap_geometry_point: String,
    pub snap_geometry: Geometry,
    /// A key-point name.
    pub snap_geometry_point: String,
    pub snap_parameters: SnapParameters,
    pub tags: String,
    pub transform: Transform16,
    pub x_axis_reference: Geometry,
}

impl JointOrigin {
    fn json(&self) -> Json {
        let r = &self.reorient;
        Json::sorted(vec![
            (
                "global_reorient",
                match self.global_reorient {
                    None => Json::Object(Vec::new()),
                    Some(g) => Json::sorted(vec![
                        ("angle", Json::Float(g.angle)),
                        ("param_u", Json::Float(g.param_u)),
                        ("param_v", Json::Float(g.param_v)),
                        ("polar_angle", Json::Float(g.polar_angle)),
                    ]),
                },
            ),
            ("name", Json::str(&self.name)),
            ("position_mode", Json::str(self.position_mode.name())),
            ("reference_geometry1", self.reference_geometry1.slot_json()),
            ("reference_geometry2", self.reference_geometry2.slot_json()),
            (
                "reorient",
                Json::sorted(vec![
                    ("angle_z", Json::Float(r.angle_z)),
                    ("offset_x", Json::Float(r.offset_x)),
                    ("offset_y", Json::Float(r.offset_y)),
                    ("offset_z", Json::Float(r.offset_z)),
                    ("x_axis", r.x_axis.slot_json()),
                    ("z_axis", r.z_axis.slot_json()),
                    ("z_flipped", Json::Bool(r.z_flipped)),
                ]),
            ),
            (
                "secondary_snap_geometry",
                self.secondary_snap_geometry.slot_json(),
            ),
            (
                "secondary_snap_geometry_point",
                Json::str(&self.secondary_snap_geometry_point),
            ),
            ("snap_geometry", self.snap_geometry.slot_json()),
            ("snap_geometry_point", Json::str(&self.snap_geometry_point)),
            ("snap_parameters", self.snap_parameters.json()),
            ("tags", Json::str(&self.tags)),
            ("transform", Json::floats(&self.transform)),
            ("x_axis_reference", self.x_axis_reference.slot_json()),
        ])
    }
}

/// One joint.
#[derive(Clone, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct ExportJoint {
    pub name: String,
    pub display_name: String,
    pub entity_id: Option<u64>,
    pub document_guid: Option<String>,
    /// The two occurrence ids.
    pub occurrences: [String; 2],
    /// The two component ids; the key is written only when either is non-empty.
    pub components: [String; 2],
    pub group_occurrences: Vec<String>,
    pub joint_type: RelationshipType,
    pub motion_type: MotionType,
    pub alignment: JointAlignment,
    pub motion: JointMotion,
    pub dofs: Vec<Dof>,
    pub component1_joint_origin: JointOrigin,
    pub component2_joint_origin: JointOrigin,
    pub joint_with_root: bool,
    pub is_operand_swapped: bool,
    pub is_suppressed: bool,
    pub is_visible: bool,
    /// Tag text to signature numbers, in the order held.
    pub topology_signatures: Vec<(String, Vec<f64>)>,
}

fn signatures_json(sigs: &[(String, Vec<f64>)]) -> Json {
    Json::Object(
        sigs.iter()
            .map(|(k, v)| (k.clone(), Json::floats(v)))
            .collect(),
    )
}

fn opt_str(s: &Option<String>) -> Json {
    s.as_deref().map_or(Json::Null, Json::str)
}

impl ExportJoint {
    /// The joint's object without `hash`.
    fn json_without_hash(&self) -> Json {
        let mut e = vec![
            ("name", Json::str(&self.name)),
            ("display_name", Json::str(&self.display_name)),
            ("entity_id", self.entity_id.map_or(Json::Null, Json::UInt)),
            ("document_guid", opt_str(&self.document_guid)),
            ("occurrences", Json::strs(&self.occurrences)),
        ];
        if self.components.iter().any(|c| !c.is_empty()) {
            e.push(("components", Json::strs(&self.components)));
        }
        e.extend([
            ("group_occurrences", Json::strs(&self.group_occurrences)),
            ("type", Json::str(self.joint_type.name())),
            ("motion_type", Json::str(self.motion_type.name())),
            ("alignment", self.alignment.json()),
            ("motion", self.motion.json()),
            (
                "dofs",
                Json::Array(self.dofs.iter().map(Dof::json).collect()),
            ),
            (
                "component1_joint_origin",
                self.component1_joint_origin.json(),
            ),
            (
                "component2_joint_origin",
                self.component2_joint_origin.json(),
            ),
            ("joint_with_root", Json::Bool(self.joint_with_root)),
            ("is_operand_swapped", Json::Bool(self.is_operand_swapped)),
            ("is_suppressed", Json::Bool(self.is_suppressed)),
            ("is_visible", Json::Bool(self.is_visible)),
            (
                "topology_signatures",
                signatures_json(&self.topology_signatures),
            ),
        ]);
        Json::ordered(e)
    }

    /// The joint as written, its hash last.
    pub fn json(&self) -> Json {
        with_hash(self.json_without_hash(), &joint_hash(self))
    }
}

fn with_hash(object: Json, hash: &str) -> Json {
    match object {
        Json::Object(mut e) => {
            e.push(("hash".into(), Json::str(hash)));
            Json::Object(e)
        }
        other => other,
    }
}

/// A constraint's offset.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[allow(missing_docs)]
pub struct ConstraintOffset {
    pub value: f64,
    pub min: Option<f64>,
    pub max: Option<f64>,
    pub rest: Option<f64>,
}

/// The reference of an angle constraint.
#[derive(Clone, Debug, PartialEq)]
pub struct AngleReference {
    /// The component id; written only when non-empty.
    pub component: String,
    /// The reference direction's origin.
    pub geom_origin: Xyz,
    /// The reference direction.
    pub geom_direction: Xyz,
    /// `plane` or `vector`.
    pub geom_type: String,
    /// The referenced geometry; written only when not empty.
    pub geometry: Geometry,
    /// The reference transform in component 1's coordinate system. Without it the whole
    /// `reference` key is left out.
    pub transform_in_comp1_cs: Option<Transform16>,
}

/// One constraint.
#[derive(Clone, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct ExportConstraint {
    pub name: String,
    pub display_name: String,
    pub entity_id: Option<u64>,
    pub document_guid: Option<String>,
    pub occurrences: [String; 2],
    pub constraint_type: RelationshipType,
    /// The sub-type code; see [`constraint_sub_type_name`].
    pub sub_type: Option<usize>,
    pub component1_geometry1: Geometry,
    pub component2_geometry1: Geometry,
    /// The second geometries; written for center constraints.
    pub component1_geometry2: Geometry,
    pub component2_geometry2: Geometry,
    pub geoms_normal_sense: AxisAlignment,
    pub offset: ConstraintOffset,
    pub offset_as_rest: bool,
    pub constraint_with_root: bool,
    pub is_operand_swapped: bool,
    pub is_suppressed: bool,
    pub topology_signatures: Vec<(String, Vec<f64>)>,
    /// The reference of an angle constraint.
    pub reference: Option<AngleReference>,
}

impl ExportConstraint {
    fn is_center(&self) -> bool {
        self.constraint_type == RelationshipType::Center
    }

    fn json_without_hash(&self) -> Json {
        let o = self.offset;
        let mut e = vec![
            ("name", Json::str(&self.name)),
            ("display_name", Json::str(&self.display_name)),
            ("entity_id", self.entity_id.map_or(Json::Null, Json::UInt)),
            ("document_guid", opt_str(&self.document_guid)),
            ("occurrences", Json::strs(&self.occurrences)),
            ("type", Json::str(self.constraint_type.name())),
            (
                "sub_type",
                Json::str(constraint_sub_type_name(self.sub_type)),
            ),
            ("component1_geometry1", self.component1_geometry1.json()),
            ("component2_geometry1", self.component2_geometry1.json()),
            (
                "geoms_normal_sense",
                Json::str(self.geoms_normal_sense.name()),
            ),
            (
                "offset",
                Json::sorted(vec![
                    ("max", Json::opt_float(o.max)),
                    ("min", Json::opt_float(o.min)),
                    ("rest", Json::opt_float(o.rest)),
                    ("value", Json::Float(o.value)),
                ]),
            ),
            ("offset_as_rest", Json::Bool(self.offset_as_rest)),
            (
                "constraint_with_root",
                Json::Bool(self.constraint_with_root),
            ),
            ("is_operand_swapped", Json::Bool(self.is_operand_swapped)),
            ("is_suppressed", Json::Bool(self.is_suppressed)),
            (
                "topology_signatures",
                signatures_json(&self.topology_signatures),
            ),
        ];
        if self.constraint_type == RelationshipType::Angle
            && let Some(r) = &self.reference
            && let Some(t) = r.transform_in_comp1_cs
        {
            let mut re = vec![(
                "geom",
                Json::sorted(vec![
                    ("geom_direction", r.geom_direction.json()),
                    ("geom_origin", r.geom_origin.json()),
                    ("geom_type", Json::str(&r.geom_type)),
                ]),
            )];
            if !r.component.is_empty() {
                re.push(("component", Json::str(&r.component)));
            }
            if !r.geometry.is_empty() {
                re.push(("geometry", r.geometry.json()));
            }
            re.push(("transform_in_comp1_cs", Json::floats(&t)));
            e.push(("reference", Json::sorted(re)));
        }
        if self.is_center() {
            e.push(("component1_geometry2", self.component1_geometry2.json()));
            e.push(("component2_geometry2", self.component2_geometry2.json()));
        }
        Json::ordered(e)
    }

    /// The constraint as written, its hash last.
    pub fn json(&self) -> Json {
        with_hash(self.json_without_hash(), &constraint_hash(self))
    }
}

/// One motion link.
#[derive(Clone, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct MotionLink {
    pub name: String,
    pub entity_id: Option<u64>,
    pub joint1_id: String,
    pub joint2_id: String,
    pub dof1_type: String,
    pub dof2_type: String,
    pub relation_type: String,
    pub value1: f64,
    pub value2: f64,
    pub offset: f64,
    pub reverse: bool,
    pub is_suppressed: bool,
}

impl MotionLink {
    fn json(&self) -> Json {
        Json::ordered(vec![
            ("name", Json::str(&self.name)),
            ("entity_id", self.entity_id.map_or(Json::Null, Json::UInt)),
            ("joint1_id", Json::str(&self.joint1_id)),
            ("joint2_id", Json::str(&self.joint2_id)),
            ("dof1_type", Json::str(&self.dof1_type)),
            ("dof2_type", Json::str(&self.dof2_type)),
            ("relation_type", Json::str(&self.relation_type)),
            ("value1", Json::Float(self.value1)),
            ("value2", Json::Float(self.value2)),
            ("offset", Json::Float(self.offset)),
            ("reverse", Json::Bool(self.reverse)),
            ("is_suppressed", Json::Bool(self.is_suppressed)),
        ])
    }
}

/// A constraint set taking part in a relationship.
#[derive(Clone, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct ConstraintSet {
    pub name: String,
    pub display_name: String,
    pub entity_id: Option<u64>,
    /// Positions in the constraints list as text; empty when not found.
    pub constraint_ids: Vec<String>,
}

/// A constraint item of a `relationships` element.
#[derive(Clone, Debug, PartialEq)]
pub enum RelationshipConstraint {
    /// A single constraint: its position in the constraints list as text.
    Single(String),
    /// A constraint set.
    Set(ConstraintSet),
}

fn id_objects(key: &str, ids: &[String]) -> Json {
    Json::Array(
        ids.iter()
            .map(|id| Json::sorted(vec![(key, Json::str(id))]))
            .collect(),
    )
}

/// One element of `relationships`: the constraints and joints between a component pair.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RelationshipEntry {
    /// The constraints; written only when non-empty.
    pub constraints: Vec<RelationshipConstraint>,
    /// The joints' positions in the joints list as text; written only when non-empty.
    pub joint_ids: Vec<String>,
}

impl RelationshipEntry {
    fn json(&self) -> Json {
        let mut e = Vec::new();
        if !self.constraints.is_empty() {
            let items = self
                .constraints
                .iter()
                .map(|c| match c {
                    RelationshipConstraint::Single(id) => {
                        Json::sorted(vec![("constraint_id", Json::str(id))])
                    }
                    RelationshipConstraint::Set(s) => Json::sorted(vec![
                        (
                            "constraints",
                            id_objects("constraint_id", &s.constraint_ids),
                        ),
                        ("display_name", Json::str(&s.display_name)),
                        ("entity_id", s.entity_id.map_or(Json::Null, Json::UInt)),
                        ("name", Json::str(&s.name)),
                    ]),
                })
                .collect();
            e.push(("constraints", Json::Array(items)));
        }
        if !self.joint_ids.is_empty() {
            e.push(("joints", id_objects("joint_id", &self.joint_ids)));
        }
        Json::sorted(e)
    }
}

/// A constraint as the relationship hash sees it.
#[derive(Clone, Debug, PartialEq)]
pub struct ConstraintMember {
    /// The written type name.
    pub type_name: String,
    /// The written sub-type name.
    pub sub_type_name: String,
    /// The constraint's hash.
    pub hash: String,
    /// Whether it is suppressed.
    pub suppressed: bool,
}

impl ConstraintMember {
    /// The member of a constraint.
    pub fn of(c: &ExportConstraint) -> Self {
        Self {
            type_name: c.constraint_type.name().into(),
            sub_type_name: constraint_sub_type_name(c.sub_type).into(),
            hash: constraint_hash(c),
            suppressed: c.is_suppressed,
        }
    }
}

/// One relation of a component pair: ids are positions in the joints or constraints list
/// as text, and each member's hash is kept for the relationship hash.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Relation {
    /// The constraint ids (from constraints and constraint sets alike).
    pub constraint_ids: Vec<String>,
    /// The joint ids.
    pub joint_ids: Vec<String>,
    /// The relation's constraints as the relationship hash sees them.
    pub constraint_hashes: Vec<ConstraintMember>,
    /// The hashes of the relation's joints, in relation order, with whether each is
    /// suppressed.
    pub joint_hashes: Vec<(String, bool)>,
}

impl Relation {
    fn json(&self) -> Json {
        let mut e = Vec::new();
        if !self.constraint_ids.is_empty() {
            e.push((
                "constraints_set",
                Json::sorted(vec![(
                    "constraints",
                    id_objects("constraint_id", &self.constraint_ids),
                )]),
            ));
        }
        if !self.joint_ids.is_empty() {
            e.push(("joints", id_objects("joint_id", &self.joint_ids)));
        }
        Json::sorted(e)
    }
}

/// A screw-like freedom between two components.
#[derive(Clone, Copy, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct Freedom {
    pub direction: [f64; 3],
    /// `rotation`, `translation`, `screw`, `planar_translation`, `free_rotation` or
    /// `free_translation`.
    pub kind: &'static str,
    pub origin: [f64; 3],
    pub pitch: f64,
}

/// The relative motion of a component pair.
#[derive(Clone, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct RelativeMotion {
    pub diagnostics: Vec<String>,
    pub dof_count: i64,
    pub freedoms: Vec<Freedom>,
    pub is_accurate: bool,
    pub max_residual: Option<f64>,
    /// `consistent`, `inconsistent` or `unsolved`; `None` gives `null`.
    pub solve_state: Option<&'static str>,
    /// `solved`, `not_satisfied_at_pose`, `incomplete_input`, `unsupported`,
    /// `not_computed`, `unsolved` or `inconsistent`.
    pub status: &'static str,
    pub twist_basis: Vec<[f64; 6]>,
}

impl RelativeMotion {
    fn json(&self) -> Json {
        Json::sorted(vec![
            ("diagnostics", Json::strs(&self.diagnostics)),
            ("dof_count", Json::Int(self.dof_count)),
            (
                "freedoms",
                Json::Array(
                    self.freedoms
                        .iter()
                        .map(|f| {
                            Json::sorted(vec![
                                ("direction", Json::floats(&f.direction)),
                                ("kind", Json::str(f.kind)),
                                ("origin", Json::floats(&f.origin)),
                                ("pitch", Json::Float(f.pitch)),
                            ])
                        })
                        .collect(),
                ),
            ),
            ("geometry_frame", Json::str("component1_local")),
            ("is_accurate", Json::Bool(self.is_accurate)),
            ("max_residual", Json::opt_float(self.max_residual)),
            (
                "solve_state",
                self.solve_state.map_or(Json::Null, Json::str),
            ),
            ("status", Json::str(self.status)),
            (
                "twist_basis",
                Json::Array(self.twist_basis.iter().map(|t| Json::floats(t)).collect()),
            ),
        ])
    }
}

/// One element of `relationship_metadata`: a component pair's relationship.
#[derive(Clone, Debug, PartialEq)]
pub struct RelationshipMetadata {
    /// The two occurrence ids, from the pair's first joint or constraint.
    pub occurrences: [String; 2],
    /// Component 2's placement in component 1; `None` when it was not computed.
    pub component2_xform_in_component1: Option<Transform16>,
    /// The relations.
    pub relations: Vec<Relation>,
    /// The relative motion.
    pub relative_motion: RelativeMotion,
}

impl RelationshipMetadata {
    fn json(&self) -> Json {
        Json::sorted(vec![
            (
                "component_pair_relationship",
                Json::sorted(vec![
                    (
                        "component2_xform_in_component1",
                        self.component2_xform_in_component1
                            .map_or(Json::Null, |t| Json::floats(&t)),
                    ),
                    (
                        "relations",
                        Json::Array(self.relations.iter().map(Relation::json).collect()),
                    ),
                    (
                        "relationship_hash",
                        Json::str(&relationship_hash(&self.relations)),
                    ),
                    ("relative_motion", self.relative_motion.json()),
                ]),
            ),
            ("occurrences", Json::strs(&self.occurrences)),
        ])
    }
}

/// The whole export.
#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyRelationships {
    /// The root component id.
    pub source_component: String,
    /// The components and their instances.
    pub components_instances: Vec<ComponentInstances>,
    /// The constraints; written only when non-empty.
    pub constraints: Vec<ExportConstraint>,
    /// The joints; written only when non-empty.
    pub joints: Vec<ExportJoint>,
    /// The motion links.
    pub motion_links: Vec<MotionLink>,
    /// The component-pair entries.
    pub relationships: Vec<RelationshipEntry>,
    /// The component-pair relationships.
    pub relationship_metadata: Vec<RelationshipMetadata>,
}

impl AssemblyRelationships {
    /// The document as written: units are always centimetres and radians.
    pub fn json(&self) -> Json {
        let mut e = vec![
            ("source_component", Json::str(&self.source_component)),
            (
                "components_instances",
                Json::Array(
                    self.components_instances
                        .iter()
                        .map(ComponentInstances::json)
                        .collect(),
                ),
            ),
            (
                "units",
                Json::sorted(vec![
                    ("angle_unit", Json::str("radian")),
                    ("length_unit", Json::str("centimeter")),
                ]),
            ),
        ];
        if !self.constraints.is_empty() {
            e.push((
                "constraints",
                Json::Array(
                    self.constraints
                        .iter()
                        .map(ExportConstraint::json)
                        .collect(),
                ),
            ));
        }
        if !self.joints.is_empty() {
            e.push((
                "joints",
                Json::Array(self.joints.iter().map(ExportJoint::json).collect()),
            ));
        }
        e.extend([
            (
                "motion_links",
                Json::Array(self.motion_links.iter().map(MotionLink::json).collect()),
            ),
            (
                "relationships",
                Json::Array(
                    self.relationships
                        .iter()
                        .map(RelationshipEntry::json)
                        .collect(),
                ),
            ),
            (
                "relationship_metadata",
                Json::Array(
                    self.relationship_metadata
                        .iter()
                        .map(RelationshipMetadata::json)
                        .collect(),
                ),
            ),
        ]);
        Json::ordered(e)
    }

    /// The file bytes: compact, no trailing newline.
    pub fn to_bytes(&self) -> Vec<u8> {
        self.json().dump().into_bytes()
    }
}

// ---------------------------------------------------------------------------------------
// Hashes
// ---------------------------------------------------------------------------------------

/// Keys removed at every depth before hashing.
pub const HASH_IGNORED_KEYS: [&str; 15] = [
    "hash",
    "topology_signatures",
    "name",
    "display_name",
    "entity_id",
    "document_guid",
    "relative_transform",
    "relative_motion",
    "is_operand_swapped",
    "occurrences",
    "group_occurrences",
    "component",
    "sequence_id",
    "body_tag",
    "work_geom_info",
];

fn remove_keys(v: &mut Json, keys: &[&str]) {
    match v {
        Json::Object(e) => {
            e.retain(|(k, _)| !keys.contains(&k.as_str()));
            for (_, c) in e {
                remove_keys(c, keys);
            }
        }
        Json::Array(items) => items.iter_mut().for_each(|c| remove_keys(c, keys)),
        _ => {}
    }
}

fn is_prunable(v: &Json) -> bool {
    match v {
        Json::Null => true,
        Json::Object(e) => e.is_empty(),
        Json::Str(s) => s.is_empty() || s == "Unknown" || s == "unknown",
        _ => false,
    }
}

fn prune(v: &mut Json) {
    match v {
        Json::Object(e) => {
            for (_, c) in e.iter_mut() {
                prune(c);
            }
            e.retain(|(_, c)| !is_prunable(c));
        }
        Json::Array(items) => items.iter_mut().for_each(prune),
        _ => {}
    }
}

/// Rounds to the nearest multiple of 1e-6 as the original does: divide by 1e-6, round
/// halves away from zero, multiply by 1e-6; a zero result (either sign) is +0.
pub fn hash_round(x: f64) -> f64 {
    let r = (x / 1e-6).round() * 1e-6;
    if r == 0.0 { 0.0 } else { r }
}

/// Rounds every number to a double; false when one is not finite.
fn round_numbers(v: &mut Json) -> bool {
    match v {
        Json::Int(i) => {
            *v = Json::Float(hash_round(*i as f64));
            true
        }
        Json::UInt(u) => {
            *v = Json::Float(hash_round(*u as f64));
            true
        }
        Json::Float(x) => {
            let r = hash_round(*x);
            *v = Json::Float(r);
            r.is_finite()
        }
        Json::Object(e) => e.iter_mut().all(|(_, c)| round_numbers(c)),
        Json::Array(items) => items.iter_mut().all(round_numbers),
        _ => true,
    }
}

fn digest(text: &str) -> String {
    base64::engine::general_purpose::URL_SAFE_NO_PAD.encode(Sha256::digest(text.as_bytes()))
}

/// The shared hashing steps: sort, drop identity keys, prune, round, check, stamp
/// `schema_version` 1, digest. `None` when a number is not finite.
fn normalised_hash(payload: Json) -> Option<String> {
    let mut v = payload.into_sorted();
    remove_keys(&mut v, &HASH_IGNORED_KEYS);
    prune(&mut v);
    if !round_numbers(&mut v) {
        return None;
    }
    let Json::Object(mut e) = v else {
        return None;
    };
    e.retain(|(k, _)| k != "schema_version");
    e.push(("schema_version".into(), Json::Int(1)));
    Some(digest(&Json::Object(e).into_sorted().dump()))
}

fn object_entries(v: &mut Json) -> Option<&mut Vec<(String, Json)>> {
    match v {
        Json::Object(e) => Some(e),
        _ => None,
    }
}

fn take(e: &mut [(String, Json)], key: &str) -> Option<usize> {
    e.iter().position(|(k, _)| k == key)
}

fn swap_values(e: &mut [(String, Json)], a: &str, b: &str) {
    if let (Some(i), Some(j)) = (take(e, a), take(e, b)) {
        let tmp = std::mem::replace(&mut e[i].1, Json::Null);
        e[i].1 = std::mem::replace(&mut e[j].1, tmp);
    }
}

fn swap_occurrences(e: &mut [(String, Json)]) {
    if let Some(i) = take(e, "occurrences")
        && let Json::Array(items) = &mut e[i].1
        && items.len() == 2
    {
        items.swap(0, 1);
    }
}

fn remove(e: &mut Vec<(String, Json)>, keys: &[&str]) {
    e.retain(|(k, _)| !keys.contains(&k.as_str()));
}

fn origin_numbers_finite(o: &JointOrigin) -> bool {
    let s = &o.snap_parameters;
    let r = &o.reorient;
    let snap = [
        s.t,
        s.u,
        s.v,
        s.raw_t,
        s.raw_u,
        s.raw_v,
        s.path_parameter,
        s.path_distance,
    ];
    let point = s.local_point.map_or([0.0; 3], |p| [p.x, p.y, p.z]);
    o.transform.iter().all(|x| x.is_finite())
        && snap.iter().flatten().all(|x| x.is_finite())
        && [r.offset_x, r.offset_y, r.offset_z, r.angle_z]
            .iter()
            .all(|x| x.is_finite())
        && point.iter().all(|x| x.is_finite())
}

/// The checks made before a joint is hashed: both origins (transform, set snap
/// parameters, reorientation, local point), the alignment and every degree of freedom
/// (home, set range values, current value) must be finite.
fn joint_numbers_finite(joint: &ExportJoint) -> bool {
    origin_numbers_finite(&joint.component1_joint_origin)
        && origin_numbers_finite(&joint.component2_joint_origin)
        && joint.alignment.numbers().iter().all(|x| x.is_finite())
        && joint.dofs.iter().all(|d| {
            std::iter::once(d.home)
                .chain(d.min)
                .chain(d.max)
                .chain(d.rest)
                .chain(std::iter::once(d.current_value))
                .all(f64::is_finite)
        })
}

/// A joint's hash; empty when it cannot be computed.
pub fn joint_hash(joint: &ExportJoint) -> String {
    if !joint_numbers_finite(joint) {
        return String::new();
    }
    if joint.motion_type == MotionType::RigidGroup && joint.components.iter().any(|c| !c.is_empty())
    {
        let payload = Json::ordered(vec![
            ("type", Json::str(joint.joint_type.name())),
            ("motion_type", Json::str(joint.motion_type.name())),
            ("components", Json::strs(&joint.components)),
            ("is_operand_swapped", Json::Bool(joint.is_operand_swapped)),
            ("schema_version", Json::Int(1)),
        ]);
        return digest(&payload.dump());
    }
    let side_key = |o: &JointOrigin| {
        let mut j = o.json();
        if let Some(e) = object_entries(&mut j) {
            remove(e, &["name", "tags", "transform"]);
            if let Some(i) = take(e, "snap_parameters")
                && let Some(s) = object_entries(&mut e[i].1)
            {
                remove(s, &["raw_t", "raw_u", "raw_v"]);
            }
        }
        j.dump()
    };
    let swap = side_key(&joint.component1_joint_origin).as_bytes()
        > side_key(&joint.component2_joint_origin).as_bytes();
    let mut j = joint.json_without_hash();
    let Some(e) = object_entries(&mut j) else {
        return String::new();
    };
    if swap {
        swap_values(e, "component1_joint_origin", "component2_joint_origin");
        swap_occurrences(e);
    }
    remove(e, &["is_suppressed", "is_visible"]);
    for key in ["component1_joint_origin", "component2_joint_origin"] {
        if let Some(i) = take(e, key)
            && let Some(o) = object_entries(&mut e[i].1)
        {
            remove(o, &["name", "tags", "transform"]);
            if let Some(s) = take(o, "snap_parameters")
                && let Some(sp) = object_entries(&mut o[s].1)
            {
                remove(sp, &["raw_t", "raw_u", "raw_v"]);
            }
        }
    }
    if let Some(i) = take(e, "dofs")
        && let Json::Array(dofs) = &mut e[i].1
    {
        for d in dofs.iter_mut() {
            if let Some(de) = object_entries(d) {
                remove(de, &["current_value", "is_locked"]);
            }
        }
    }
    normalised_hash(j).unwrap_or_default()
}

/// A constraint's hash; empty when it cannot be computed.
pub fn constraint_hash(c: &ExportConstraint) -> String {
    let o = c.offset;
    let finite = std::iter::once(o.value)
        .chain(o.min)
        .chain(o.max)
        .chain(o.rest)
        .all(f64::is_finite);
    if !finite {
        return String::new();
    }
    let brief = |g: &Geometry| {
        if g.is_empty() {
            Json::Object(Vec::new())
        } else {
            Json::sorted(vec![
                ("geom_type", Json::str(g.geom_type.name())),
                ("tags", Json::str(&g.tags)),
            ])
        }
    };
    let side_key = |g1: &Geometry, g2: &Geometry| {
        if c.is_center() {
            Json::sorted(vec![("geometry1", brief(g1)), ("geometry2", brief(g2))]).dump()
        } else {
            brief(g1).dump()
        }
    };
    let k1 = side_key(&c.component1_geometry1, &c.component1_geometry2);
    let k2 = side_key(&c.component2_geometry1, &c.component2_geometry2);
    let swap = k1.as_bytes() > k2.as_bytes();
    let mut j = c.json_without_hash();
    let Some(e) = object_entries(&mut j) else {
        return String::new();
    };
    if swap {
        swap_values(e, "component1_geometry1", "component2_geometry1");
        if c.is_center() {
            swap_values(e, "component1_geometry2", "component2_geometry2");
        }
        swap_occurrences(e);
    }
    remove(e, &["is_suppressed"]);
    normalised_hash(j).unwrap_or_default()
}

/// A component pair's relationship hash, from its relations' member hashes. Empty when a
/// member hash is empty.
pub fn relationship_hash(relations: &[Relation]) -> String {
    let mut entries = Vec::new();
    for r in relations {
        let any_failed = r.joint_hashes.iter().any(|(h, _)| h.is_empty())
            || r.constraint_hashes.iter().any(|c| c.hash.is_empty());
        if any_failed {
            return String::new();
        }
        let joints: Vec<&str> = r
            .joint_hashes
            .iter()
            .filter(|(_, s)| !s)
            .map(|(h, _)| h.as_str())
            .collect();
        let mut members: Vec<&ConstraintMember> = r
            .constraint_hashes
            .iter()
            .filter(|c| !c.suppressed)
            .collect();
        let norm = |s: &str| s.trim().to_lowercase();
        members.sort_by(|a, b| {
            norm(&a.type_name)
                .cmp(&norm(&b.type_name))
                .then_with(|| norm(&a.sub_type_name).cmp(&norm(&b.sub_type_name)))
                .then_with(|| a.hash.cmp(&b.hash))
        });
        let constraints: Vec<&str> = members.iter().map(|c| c.hash.as_str()).collect();
        let any_suppressed = r.joint_hashes.iter().any(|(_, s)| *s)
            || r.constraint_hashes.iter().any(|c| c.suppressed);
        if joints.is_empty() && constraints.is_empty() && any_suppressed {
            continue;
        }
        let mut e = Vec::new();
        if !constraints.is_empty() {
            e.push(("constraints", Json::str(&constraints.join("-"))));
        }
        if !joints.is_empty() {
            e.push(("joints", Json::strs(&joints)));
        }
        entries.push(Json::sorted(e));
    }
    normalised_hash(Json::sorted(vec![("relations", Json::Array(entries))])).unwrap_or_default()
}

/// The key of a component pair: the two occurrence ids, byte-wise smaller first, joined
/// with `|`. `None` when either id is empty.
pub fn pair_key(occurrences: &[String; 2]) -> Option<String> {
    let [a, b] = occurrences;
    if a.is_empty() || b.is_empty() {
        return None;
    }
    let (lo, hi) = if a.as_bytes() <= b.as_bytes() {
        (a, b)
    } else {
        (b, a)
    };
    Some(format!("{lo}|{hi}"))
}

/// The joints and constraints of one component pair.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PairGroup {
    /// The pair key.
    pub key: String,
    /// The pair's occurrences: those of its first constraint, or of its first joint when it
    /// has none, in that item's operand order.
    pub occurrences: [String; 2],
    /// Positions of the pair's joints in the joints list, in list order.
    pub joints: Vec<usize>,
    /// Positions of the pair's constraints in the constraints list, in list order.
    pub constraints: Vec<usize>,
}

/// Buckets joints and constraints (each given by its two occurrence ids, rigid groups
/// already expanded into their pairwise joints) by pair key; the groups come in byte-wise
/// key order and items with an empty occurrence are left out. Each group is the single
/// relation of one `relationship_metadata` entry.
pub fn group_pairs(joints: &[[String; 2]], constraints: &[[String; 2]]) -> Vec<PairGroup> {
    let mut groups: std::collections::BTreeMap<String, PairGroup> = Default::default();
    let mut add = |occ: &[String; 2], index: usize, is_joint: bool| {
        let Some(key) = pair_key(occ) else { return };
        let g = groups.entry(key.clone()).or_insert_with(|| PairGroup {
            key,
            occurrences: occ.clone(),
            joints: Vec::new(),
            constraints: Vec::new(),
        });
        if is_joint {
            g.joints.push(index);
        } else {
            if g.constraints.is_empty() {
                g.occurrences = occ.clone();
            }
            g.constraints.push(index);
        }
    };
    for (i, occ) in joints.iter().enumerate() {
        add(occ, i, true);
    }
    for (i, occ) in constraints.iter().enumerate() {
        add(occ, i, false);
    }
    groups.into_values().collect()
}

// ---------------------------------------------------------------------------------------
// Running the export
// ---------------------------------------------------------------------------------------

/// Why an export did not run or did not complete.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ExportError {
    /// A production build without an internal licence.
    NotAllowed,
    /// There is no active document.
    NoActiveDocument,
    /// The active document has no design (a drawing, for example).
    NoDesign,
    /// The design has no root component.
    NoRootComponent,
    /// The output folder could not be created; nothing was written.
    CreateFolder(PathBuf),
    /// The file could not be written; the extraction issues follow.
    Write(Vec<String>),
}

/// A completed export.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExportOutcome {
    /// The file written.
    pub path: PathBuf,
    /// Whether extraction reported issues, so the file holds partial data.
    pub partial: bool,
}

/// What the export needs from the active document.
#[derive(Clone, Debug, PartialEq)]
pub enum ActiveDocument<'a> {
    /// No document is open.
    None,
    /// A document without a design.
    NotADesign,
    /// A design; `relationships` is `None` when it has no root component.
    Design {
        /// The document's display name.
        display_name: &'a str,
        /// The root component's persistent id.
        root_component_id: &'a str,
        /// The extracted relationships.
        relationships: Option<&'a AssemblyRelationships>,
        /// Issues extraction reported.
        extraction_issues: &'a [String],
    },
}

/// Runs the export: with `output` the JSON goes to that file, otherwise to
/// [`default_export_path`] under `temp_dir`. The parent folder is created with all missing
/// levels first; the file is truncated and written in binary.
pub fn export_active_document(
    document: ActiveDocument<'_>,
    output: Option<&Path>,
    temp_dir: &Path,
    allowed: bool,
) -> Result<ExportOutcome, ExportError> {
    if !allowed {
        return Err(ExportError::NotAllowed);
    }
    let (display_name, root_id, data, issues) = match document {
        ActiveDocument::None => return Err(ExportError::NoActiveDocument),
        ActiveDocument::NotADesign => return Err(ExportError::NoDesign),
        ActiveDocument::Design {
            relationships: None,
            ..
        } => return Err(ExportError::NoRootComponent),
        ActiveDocument::Design {
            display_name,
            root_component_id,
            relationships: Some(data),
            extraction_issues,
        } => (display_name, root_component_id, data, extraction_issues),
    };
    let path = match output {
        Some(p) => p.to_path_buf(),
        None => default_export_path(temp_dir, &default_export_stem(display_name, root_id)),
    };
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
        && std::fs::create_dir_all(parent).is_err()
    {
        return Err(ExportError::CreateFolder(parent.to_path_buf()));
    }
    if std::fs::write(&path, data.to_bytes()).is_err() {
        return Err(ExportError::Write(issues.to_vec()));
    }
    Ok(ExportOutcome {
        path,
        partial: !issues.is_empty(),
    })
}

#[cfg(test)]
mod tests;
