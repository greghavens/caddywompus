//! The assembly-relationship export of the active document.
//!
//! The export writes the components, their instances, the joints or constraints and the
//! derived component-pair relationships of the open design to one JSON file. It is an
//! internal tool in the original: a production build refuses it unless the user holds an
//! internal licence. It runs on any design with a root component, single-part designs
//! included; the sibling commands that find designs through the cloud hub have no local
//! counterpart.

use std::path::{Path, PathBuf};

use serde::Serialize;

/// The folder, under the derivative folder of the temporary directory, that receives
/// exports written without an explicit path.
pub const DEFAULT_EXPORT_FOLDER: &str = "AssemblyRelationshipsInfo";

/// Whether the export may run: always outside production builds, and in a production build
/// only with an internal licence.
pub fn export_allowed(production_build: bool, internal_licence: bool) -> bool {
    !production_build || internal_licence
}

/// The base name of a default export file: the document's display name without a trailing
/// four-character extension (such as `.f3d`), with control characters and any of
/// `<>:"/\|?*` replaced by `_`, trailing dots and spaces removed, `Unnamed` when nothing is
/// left, then `_` and the root component's persistent id.
pub fn default_export_base_name(display_name: &str, root_component_id: &str) -> String {
    let chars: Vec<char> = display_name.chars().collect();
    let stem: String = if chars.len() >= 4 && chars[chars.len() - 4] == '.' {
        chars[..chars.len() - 4].iter().collect()
    } else {
        display_name.to_string()
    };
    let cleaned: String = stem
        .chars()
        .map(|c| {
            if c.is_control() || "<>:\"/\\|?*".contains(c) {
                '_'
            } else {
                c
            }
        })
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
/// `<temp>/Neutron/derivative/AssemblyRelationshipsInfo/<base>/<base>.json`, where `temp`
/// is the system temporary directory.
pub fn default_export_path(temp_dir: &Path, base_name: &str) -> PathBuf {
    temp_dir
        .join("Neutron")
        .join("derivative")
        .join(DEFAULT_EXPORT_FOLDER)
        .join(base_name)
        .join(format!("{base_name}.json"))
}

/// One instance of a component.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ComponentInstance {
    /// The instance.
    pub instance: serde_json::Value,
    /// The occurrence index, as text.
    pub occurrence_index: String,
    /// The occurrence path: GUIDs from the root down.
    pub occurrence_path: Vec<String>,
    /// The placement: 16 numbers, row-major, translation in the fourth column.
    pub transform: [f64; 16],
}

/// A component with its instances.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ComponentInstances {
    /// The component.
    pub component: serde_json::Value,
    /// Its instances.
    pub component_instances: Vec<ComponentInstance>,
}

/// The units of the export.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ExportUnits {
    /// The length unit.
    pub length_unit: String,
    /// The angle unit.
    pub angle_unit: String,
}

impl Default for ExportUnits {
    fn default() -> Self {
        Self {
            length_unit: "centimeter".into(),
            angle_unit: "radian".into(),
        }
    }
}

/// The alignment of a joint.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[allow(missing_docs)]
pub struct JointAlignment {
    pub angle_z: serde_json::Value,
    pub angle_x: serde_json::Value,
    pub angle_y: serde_json::Value,
    pub offset_x: serde_json::Value,
    pub offset_y: serde_json::Value,
    pub offset_z: serde_json::Value,
    pub z_axis_alignment: serde_json::Value,
    pub x_axis_alignment: serde_json::Value,
}

/// The motion of a joint.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[allow(missing_docs)]
pub struct JointMotion {
    pub rotation: serde_json::Value,
    pub translation: serde_json::Value,
    pub primary_direction: serde_json::Value,
    pub primary_direction_relative_to_operand1: serde_json::Value,
    pub secondary_direction: serde_json::Value,
    pub secondary_direction_relative_to_operand1: serde_json::Value,
}

/// One joint. Values whose form the export does not fix are carried as JSON values.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[allow(missing_docs)]
pub struct ExportJoint {
    pub name: String,
    pub display_name: String,
    pub entity_id: i64,
    pub document_guid: String,
    pub occurrences: serde_json::Value,
    pub group_occurrences: serde_json::Value,
    #[serde(rename = "type")]
    pub joint_type: serde_json::Value,
    pub motion_type: serde_json::Value,
    pub alignment: JointAlignment,
    pub motion: JointMotion,
    pub dofs: serde_json::Value,
    pub component1_joint_origin: serde_json::Value,
    pub component2_joint_origin: serde_json::Value,
    pub joint_with_root: bool,
    pub is_operand_swapped: bool,
    pub is_suppressed: bool,
    pub is_visible: bool,
    pub topology_signatures: serde_json::Value,
    pub hash: serde_json::Value,
}

/// The geometry a constraint refers to.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[allow(missing_docs)]
pub struct ConstraintGeometry {
    pub body_tag: serde_json::Value,
    pub geom_type: serde_json::Value,
    pub sequence_id: serde_json::Value,
    pub tags: serde_json::Value,
}

/// The offset of a constraint.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ConstraintOffset {
    /// The offset value.
    pub value: serde_json::Value,
}

/// One constraint. Values whose form the export does not fix are carried as JSON values.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[allow(missing_docs)]
pub struct ExportConstraint {
    pub name: String,
    pub display_name: String,
    pub entity_id: i64,
    pub document_guid: String,
    pub occurrences: serde_json::Value,
    #[serde(rename = "type")]
    pub constraint_type: serde_json::Value,
    pub sub_type: serde_json::Value,
    pub component1_geometry1: ConstraintGeometry,
    pub component2_geometry1: ConstraintGeometry,
    pub geoms_normal_sense: serde_json::Value,
    pub offset: ConstraintOffset,
    pub offset_as_rest: serde_json::Value,
    pub constraint_with_root: bool,
    pub is_operand_swapped: bool,
    pub is_suppressed: bool,
    pub topology_signatures: serde_json::Value,
    pub hash: serde_json::Value,
}

/// One degree of freedom between two components.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[allow(missing_docs)]
pub struct Freedom {
    pub direction: serde_json::Value,
    pub kind: serde_json::Value,
    pub origin: serde_json::Value,
    pub pitch: serde_json::Value,
}

/// The relative motion between two components.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[allow(missing_docs)]
pub struct RelativeMotion {
    pub diagnostics: serde_json::Value,
    pub dof_count: serde_json::Value,
    pub freedoms: Vec<Freedom>,
}

/// A joint taking part in a relation.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct RelationJoint {
    /// The joint id.
    pub joint_id: serde_json::Value,
}

/// One relation of a component pair.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Relation {
    /// The joints of the relation.
    pub joints: Vec<RelationJoint>,
}

/// The relationship of one component pair.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[allow(missing_docs)]
pub struct ComponentPairRelationship {
    pub component2_xform_in_component1: [f64; 16],
    pub relations: Vec<Relation>,
    pub relationship_hash: serde_json::Value,
    pub relative_motion: RelativeMotion,
}

/// One entry of the relationships list.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Relationship {
    /// The component-pair relationship.
    pub component_pair_relationship: ComponentPairRelationship,
}

/// The whole export document, keys in file order.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct AssemblyRelationships {
    /// The GUID of the root component.
    pub source_component: String,
    /// The components and their instances.
    pub components_instances: Vec<ComponentInstances>,
    /// The units.
    pub units: ExportUnits,
    /// The joints, when the design is described by joints.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub joints: Option<Vec<ExportJoint>>,
    /// The constraints, when the design is described by constraints.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub constraints: Option<Vec<ExportConstraint>>,
    /// The motion links.
    pub motion_links: Vec<serde_json::Value>,
    /// The component-pair relationships.
    pub relationships: Vec<Relationship>,
    /// The relationship metadata.
    pub relationship_metadata: Vec<serde_json::Value>,
}

/// Why an export did not run.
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
    /// The file or its folders could not be written.
    Write(String),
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
    },
}

/// Runs the export: with `output` the JSON goes to that file (missing folders are created);
/// without, to [`default_export_path`] under `temp_dir`. Returns the file written.
pub fn export_active_document(
    document: ActiveDocument<'_>,
    output: Option<&Path>,
    temp_dir: &Path,
    allowed: bool,
) -> Result<PathBuf, ExportError> {
    if !allowed {
        return Err(ExportError::NotAllowed);
    }
    let (display_name, root_id, data) = match document {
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
        } => (display_name, root_component_id, data),
    };
    let path = match output {
        Some(p) => p.to_path_buf(),
        None => default_export_path(temp_dir, &default_export_base_name(display_name, root_id)),
    };
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| ExportError::Write(e.to_string()))?;
    }
    let text = serde_json::to_string_pretty(data).map_err(|e| ExportError::Write(e.to_string()))?;
    std::fs::write(&path, text).map_err(|e| ExportError::Write(e.to_string()))?;
    Ok(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn identity() -> [f64; 16] {
        [
            1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        ]
    }

    fn sample() -> AssemblyRelationships {
        AssemblyRelationships {
            source_component: "root-guid".into(),
            components_instances: vec![ComponentInstances {
                component: json!("c-guid"),
                component_instances: vec![ComponentInstance {
                    instance: json!("i-guid"),
                    occurrence_index: "1".into(),
                    occurrence_path: vec!["o-guid".into()],
                    transform: identity(),
                }],
            }],
            units: ExportUnits::default(),
            joints: Some(Vec::new()),
            constraints: None,
            motion_links: Vec::new(),
            relationships: vec![Relationship {
                component_pair_relationship: ComponentPairRelationship {
                    component2_xform_in_component1: identity(),
                    relations: vec![Relation {
                        joints: vec![RelationJoint { joint_id: json!(3) }],
                    }],
                    relationship_hash: json!("h"),
                    relative_motion: RelativeMotion {
                        diagnostics: json!([]),
                        dof_count: json!(0),
                        freedoms: Vec::new(),
                    },
                },
            }],
            relationship_metadata: Vec::new(),
        }
    }

    fn scratch(name: &str) -> PathBuf {
        let base = std::env::var_os("CARGO_TARGET_TMPDIR")
            .map(PathBuf::from)
            .unwrap_or_else(std::env::temp_dir);
        base.join(format!("cw-pim-export-{name}-{}", std::process::id()))
    }

    #[test]
    fn base_names_are_sanitised() {
        assert_eq!(default_export_base_name("Gearbox.f3d", "R1"), "Gearbox_R1");
        assert_eq!(default_export_base_name("a<b>:c?.f3d", "R"), "a_b__c__R");
        assert_eq!(default_export_base_name("trail. .f3d", "R"), "trail_R");
        assert_eq!(default_export_base_name("...f3d", "R"), "Unnamed_R");
        assert_eq!(default_export_base_name("tab\there", "R"), "tab_here_R");
        assert_eq!(default_export_base_name("no-ext", "R"), "no-ext_R");
    }

    #[test]
    fn default_path_layout() {
        assert_eq!(
            default_export_path(Path::new("tmp"), "G_R1"),
            Path::new("tmp/Neutron/derivative/AssemblyRelationshipsInfo/G_R1/G_R1.json")
        );
    }

    #[test]
    fn top_level_keys_are_in_file_order() {
        let text = serde_json::to_string(&sample()).unwrap();
        let order = [
            "\"source_component\"",
            "\"components_instances\"",
            "\"units\"",
            "\"joints\"",
            "\"motion_links\"",
            "\"relationships\"",
            "\"relationship_metadata\"",
        ];
        let positions: Vec<usize> = order.iter().map(|k| text.find(k).unwrap()).collect();
        assert!(positions.windows(2).all(|w| w[0] < w[1]), "{text}");
        assert!(!text.contains("\"constraints\""));
        assert!(text.contains(r#""units":{"length_unit":"centimeter","angle_unit":"radian"}"#));
    }

    #[test]
    fn export_refusals() {
        let t = Path::new("unused");
        assert_eq!(
            export_active_document(ActiveDocument::None, None, t, false),
            Err(ExportError::NotAllowed)
        );
        assert!(export_allowed(false, false));
        assert!(!export_allowed(true, false));
        assert!(export_allowed(true, true));
        assert_eq!(
            export_active_document(ActiveDocument::None, None, t, true),
            Err(ExportError::NoActiveDocument)
        );
        assert_eq!(
            export_active_document(ActiveDocument::NotADesign, None, t, true),
            Err(ExportError::NoDesign)
        );
        let doc = ActiveDocument::Design {
            display_name: "P.f3d",
            root_component_id: "R",
            relationships: None,
        };
        assert_eq!(
            export_active_document(doc, None, t, true),
            Err(ExportError::NoRootComponent)
        );
    }

    #[test]
    fn export_writes_to_the_given_and_the_default_path() {
        let dir = scratch("write");
        let data = sample();
        let explicit = dir.join("new/folder/out.json");
        let doc = ActiveDocument::Design {
            display_name: "Gearbox.f3d",
            root_component_id: "R1",
            relationships: Some(&data),
        };
        let written = export_active_document(doc.clone(), Some(&explicit), &dir, true).unwrap();
        assert_eq!(written, explicit);
        let back: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(&written).unwrap()).unwrap();
        assert_eq!(back["source_component"], "root-guid");
        let default = export_active_document(doc, None, &dir, true).unwrap();
        assert_eq!(default, default_export_path(&dir, "Gearbox_R1"));
        assert!(default.exists());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
