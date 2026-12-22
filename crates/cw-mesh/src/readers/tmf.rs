//! The 3MF reader (§7.1 step 8).
//!
//! Settled behavior reproduced:
//!
//! - the file is read with a zip reader and a model reader (a read failure
//!   fails the whole import — code 2 here);
//! - the **build items** are walked in document order; each item contributes
//!   its results in iterator order, so the bodies are one per mesh leaf in
//!   build-item document order (settled 2026-12-21 against the settled walk);
//! - for a mesh object the reader takes the item's transform, the mesh, and
//!   the model's **unit**, and turns the unit into a scale to cm (settled
//!   table below);
//! - a mesh object with **no triangles adds nothing**;
//! - a components object is expanded recursively, carrying the accumulated
//!   transform; at each mesh leaf the same unit scale is
//!   applied;
//! - the `units` argument of `MeshBodies.add` is **not used** on this path;
//! - a reference to a missing object (build item or component) fails the
//!   whole import (code 2 here).
//!
//! Unit table (settled): unit 0 (micrometre) ×0.1 mm, 1
//! (millimetre) ×1 mm, 2 (centimetre) ×10 mm, 3 (inch) ×25.4 mm, 4 (foot)
//! ×304.8 mm, 5 (metre) ×1000 mm, each then multiplied by 0.1 to give cm.
//! The 0.1, 25.4 and 304.8 constants (and the final 0.1 factor) are not
//! exact binary values (1, 10 and 1000 are exact), so even millimetre files
//! are scaled by 0.10000000149011612 rather than exactly 0.1.
//! **The micrometre entry is 0.1 mm, not 0.001 mm**, so micrometre files
//! come in 100 times too large (to confirm with a fixture).
//!
//! Composition (settled 2026-12-21): a component child
//! composes as `accumulated * child-local`, and the unit scale is composed
//! onto each mesh leaf's transform — so
//! build-item translations are scaled with the unit. Scaling the composed
//! coordinates here is the equivalent. Repeated instances of one resource
//! each contribute their own body.
//!
//! A resource is a mesh object when it has a `<mesh>` element and a
//! components object when it has `<components>`; the `type` attribute (whose
//! 3MF default is `model`) does not decide the kind. Resources are kept in a
//! map keyed by id, so a large id costs nothing. Malformed component graphs
//! fail the whole import with code 2 before any body is built: a cycle on
//! the active expansion path, nesting deeper than [`MAX_COMPONENT_DEPTH`], or
//! an expansion past [`MAX_LEAF_INSTANCES`] mesh instances or
//! [`MAX_EXPANDED_ELEMENTS`] vertices and triangles in total. The graph is
//! checked and sized first (memoised per object, so a shared child is counted
//! once however often it is referenced), then expanded.

use std::collections::HashMap;

use cw_zip::ZipArchive;
use xml::attribute::OwnedAttribute;
use xml::reader::{EventReader, XmlEvent};

use crate::MeshError;
use crate::body::MeshBody;
use crate::mesh_data::{PolygonFace, PolygonMesh};

/// The settled unit table (§7.1 step 8): millimetres per file unit
/// (the same values as Fusion, at 32-bit float precision).
///
/// **Quirk**: the micrometre entry is 0.1 mm, not the correct 0.001 mm — that
/// is Fusion's value — so micrometre files come in 100 times too large.
const UNIT_MM: [f32; 6] = [0.1, 1.0, 10.0, 25.4, 304.8, 1000.0];

/// The final ×0.1 factor (mm → cm), single-precision widened to double:
/// 0.10000000149011612.
const MM_TO_CM: f64 = 0.1f32 as f64;

/// Deepest component nesting expanded before the import fails.
pub(crate) const MAX_COMPONENT_DEPTH: usize = 256;

/// Most mesh instances (bodies) one package may expand to before the import
/// fails.
pub(crate) const MAX_LEAF_INSTANCES: usize = 1 << 20;

/// Most vertices plus triangles, summed over every expanded instance, before
/// the import fails.
pub(crate) const MAX_EXPANDED_ELEMENTS: usize = 1 << 28;

/// The 3MF core namespace (elements are matched by local name; Fusion's
/// reader does not namespace-check either).
const MODEL_PART: &str = "3D/3dmodel.model";

/// One parsed `<object>` resource.
struct ObjectResource {
    id: u32,
    /// True when the object holds `<components>` and no `<mesh>`.
    is_component: bool,
    name: Option<String>,
    /// Triangle connectivity for a mesh object (`(v1, v2, v3)`), or `None` for
    /// a components object.
    triangles: Option<Vec<[u32; 3]>>,
    /// Vertex positions for a mesh object, in file units.
    vertices: Vec<[f64; 3]>,
    /// `(objectid, transform)` pairs for a components object, in document
    /// order.
    components: Vec<(u32, Option<String>)>,
}

/// One parsed `<item>` build entry: the referenced object id and its transform.
struct BuildItem {
    object_id: u32,
    transform: Option<String>,
}

/// Reads 3MF bytes into one [`MeshBody`] per built leaf (§7.1 step 8). The
/// `units` argument of `MeshBodies.add` is not used on this path.
///
/// # Errors
/// Code 2 for any failure: an unreadable zip, a missing or malformed model
/// part, or invalid XML (the settled error texts are UNCERTAIN.md item 1).
pub fn read(bytes: &[u8]) -> Result<Vec<MeshBody>, MeshError> {
    // The file is read with a model and reader; a read failure fails the
    // import.
    let archive = ZipArchive::new(bytes)
        .map_err(|e| MeshError::internal(format!("3mf: cannot open package: {e}")))?;
    let model = find_model_part(&archive)?;
    let data = archive
        .read(model)
        .map_err(|e| MeshError::internal(format!("3mf: cannot read model part: {e}")))?;
    let text = std::str::from_utf8(&data)
        .map_err(|e| MeshError::internal(format!("3mf: model part is not UTF-8: {e}")))?;

    let doc = parse_model(text)?;

    // Walk the build items; each item contributes its results in document
    // order (settled 2026-12-21).
    let unit_mm = f64::from(UNIT_MM[doc.unit]);
    let cm_per_unit = unit_mm * MM_TO_CM;
    // Check the whole component graph and size the expansion before any
    // body is built, so a malformed package fails without partial output.
    let mut census = Census {
        objects: &doc.objects,
        memo: HashMap::new(),
        path: Vec::new(),
    };
    let mut total = Expansion::default();
    let mut roots = Vec::with_capacity(doc.build.len());
    for item in &doc.build {
        let Some(object) = doc.object(item.object_id) else {
            // Settled (2026-12-21): Fusion fails the whole import
            // when a build item's object lookup is null.
            return Err(MeshError::internal(format!(
                "3mf: build item references missing object {}",
                item.object_id
            )));
        };
        total = total.plus(census.count(object)?);
        roots.push(object);
    }
    if total.leaves > MAX_LEAF_INSTANCES as u64 {
        return Err(MeshError::internal(format!(
            "3mf: components expand to more than {MAX_LEAF_INSTANCES} mesh instances"
        )));
    }
    if total.elements > MAX_EXPANDED_ELEMENTS as u64 {
        return Err(MeshError::internal(format!(
            "3mf: components expand to more than {MAX_EXPANDED_ELEMENTS} vertices and triangles"
        )));
    }

    let mut bodies = Vec::with_capacity(total.leaves as usize);
    for (item, object) in doc.build.iter().zip(roots) {
        let item_transform = item
            .transform
            .as_deref()
            .and_then(parse_transform)
            .unwrap_or_else(cw_math::Matrix4::default);
        emit_leaves(
            object,
            &item_transform,
            cm_per_unit,
            &doc.objects,
            &mut bodies,
        );
    }
    Ok(bodies)
}

/// Finds the model part: the conventional `3D/3dmodel.model`, else the first
/// entry whose name ends in `.model`.
fn find_model_part<'a>(archive: &'a ZipArchive<'a>) -> Result<&'a cw_zip::Entry<'a>, MeshError> {
    if let Some(entry) = archive.by_name(MODEL_PART) {
        return Ok(entry);
    }
    archive
        .entries()
        .iter()
        .find(|e| e.name().is_some_and(|n| n.ends_with(".model")))
        .ok_or_else(|| MeshError::internal("3mf: package contains no model part"))
}

/// The parsed model: unit ordinal, resources by id, build items.
struct ParsedModel {
    unit: usize,
    objects: HashMap<u32, ObjectResource>,
    build: Vec<BuildItem>,
}

impl ParsedModel {
    fn object(&self, id: u32) -> Option<&ObjectResource> {
        self.objects.get(&id)
    }
}

/// Parses the model XML: `<model unit>` → unit ordinal, `<resources>` →
/// objects by id, `<build>` → items in document order.
fn parse_model(text: &str) -> Result<ParsedModel, MeshError> {
    let mut unit = "millimeter".to_string(); // the 3MF spec default.
    let mut objects: HashMap<u32, ObjectResource> = HashMap::new();
    let mut build: Vec<BuildItem> = Vec::new();

    let mut current: Option<ObjectResource> = None;
    let mut has_mesh = false;
    let mut has_components = false;
    let mut in_mesh = false;
    let mut in_components = false;
    let mut mesh_vertices: Vec<[f64; 3]> = Vec::new();
    let mut mesh_triangles: Vec<[u32; 3]> = Vec::new();
    let mut components: Vec<(u32, Option<String>)> = Vec::new();

    let parser = EventReader::from_str(text);
    for event in parser {
        match event {
            Ok(XmlEvent::StartElement {
                name, attributes, ..
            }) => match name.local_name.as_str() {
                "model" => {
                    for attr in &attributes {
                        if attr.name.local_name == "unit" {
                            unit = attr.value.clone();
                        }
                    }
                }
                "object" => {
                    let id = resource_id(&attributes, "id")?;
                    let obj_name = attributes
                        .iter()
                        .find(|a| a.name.local_name == "name")
                        .map(|a| a.value.clone());
                    current = Some(ObjectResource {
                        id: id.unwrap_or(0),
                        is_component: false,
                        name: obj_name,
                        triangles: None,
                        vertices: Vec::new(),
                        components: Vec::new(),
                    });
                    mesh_vertices.clear();
                    mesh_triangles.clear();
                    components.clear();
                    has_mesh = false;
                    has_components = false;
                    in_mesh = false;
                    in_components = false;
                }
                "mesh" if current.is_some() => {
                    in_mesh = true;
                    has_mesh = true;
                }
                "components" if current.is_some() => {
                    in_components = true;
                    has_components = true;
                }
                "vertex" if in_mesh => {
                    let x = attr_f64(&attributes, "x");
                    let y = attr_f64(&attributes, "y");
                    let z = attr_f64(&attributes, "z");
                    mesh_vertices.push([x, y, z]);
                }
                "triangle" if in_mesh => {
                    let v1 = attr_u32(&attributes, "v1");
                    let v2 = attr_u32(&attributes, "v2");
                    let v3 = attr_u32(&attributes, "v3");
                    if let (Some(a), Some(b), Some(c)) = (v1, v2, v3) {
                        mesh_triangles.push([a, b, c]);
                    }
                }
                "component" if in_components => {
                    let objectid = resource_id(&attributes, "objectid")?;
                    if let Some(id) = objectid {
                        // A component may only name an object read before it, so a
                        // self reference or a reference forward in the file fails.
                        if !objects.contains_key(&id) {
                            return Err(MeshError::internal(format!(
                                "3mf: component references object {id}, which is not defined before it"
                            )));
                        }
                        let transform = attributes
                            .iter()
                            .find(|a| a.name.local_name == "transform")
                            .map(|a| a.value.clone());
                        components.push((id, transform));
                    }
                }
                "item" => {
                    let objectid = resource_id(&attributes, "objectid")?;
                    if let Some(id) = objectid {
                        let transform = attributes
                            .iter()
                            .find(|a| a.name.local_name == "transform")
                            .map(|a| a.value.clone());
                        build.push(BuildItem {
                            object_id: id,
                            transform,
                        });
                    }
                }
                _ => {}
            },
            Ok(XmlEvent::EndElement { name, .. }) => match name.local_name.as_str() {
                "object" => {
                    if let Some(mut object) = current.take() {
                        // The kind follows the content: a `<mesh>` makes a mesh object,
                        // a `<components>` a components object; both or neither fails.
                        if has_mesh == has_components {
                            return Err(MeshError::internal(format!(
                                "3mf: object {} must hold exactly one of a mesh or components",
                                object.id
                            )));
                        }
                        object.is_component = has_components;
                        if object.is_component {
                            object.components = std::mem::take(&mut components);
                        } else {
                            object.vertices = std::mem::take(&mut mesh_vertices);
                            object.triangles = Some(std::mem::take(&mut mesh_triangles));
                        }
                        objects.insert(object.id, object);
                    }
                }
                "mesh" => in_mesh = false,
                "components" => in_components = false,
                _ => {}
            },
            Err(e) => {
                return Err(MeshError::internal(format!("3mf: invalid model XML: {e}")));
            }
            _ => {}
        }
    }
    Ok(ParsedModel {
        unit: unit_ordinal(&unit),
        objects,
        build,
    })
}

/// The model `unit` attribute → settled ordinal (spec enumeration order:
/// micron, millimeter, centimeter, inch, foot, meter). An unrecognised value
/// falls back to the spec default (millimetre); the settled behaviour
/// for malformed unit values is UNCERTAIN.
fn unit_ordinal(name: &str) -> usize {
    match name {
        "micron" => 0,
        "millimeter" => 1,
        "centimeter" => 2,
        "inch" => 3,
        "foot" => 4,
        "meter" => 5,
        _ => 1,
    }
}

/// A 3MF `transform` attribute: twelve numbers, a 4×3 affine matrix in
/// row-vector order; the last three are the translation.
fn parse_transform(text: &str) -> Option<cw_math::Matrix4> {
    let v: Vec<f64> = text
        .split_whitespace()
        .filter_map(|t| t.parse().ok())
        .collect();
    if v.len() < 12 {
        return None;
    }
    // Row-vector order: x' = x·m0 + y·m3 + z·m6 + m9 (and similarly for y, z).
    // Stored as the usual column-vector Matrix4.
    Some(cw_math::Matrix4::from_rows([
        [v[0], v[3], v[6], v[9]],
        [v[1], v[4], v[7], v[10]],
        [v[2], v[5], v[8], v[11]],
        [0.0, 0.0, 0.0, 1.0],
    ]))
}

/// Composes two transforms: `parent` after `local` (the local transform applies
/// first, then the parent places the result). Settled (2026-12-21): this is
/// Fusion's order.
fn compose(parent: &cw_math::Matrix4, local: &cw_math::Matrix4) -> cw_math::Matrix4 {
    let mut out = cw_math::Matrix4::IDENTITY;
    for r in 0..4 {
        for c in 0..4 {
            let mut sum = 0.0;
            for k in 0..4 {
                sum += parent.m[r][k] * local.m[k][c];
            }
            out.m[r][c] = sum;
        }
    }
    out
}

/// How much one object expands to: mesh instances (bodies) and vertices plus
/// triangles over all of them. Saturating, so a huge expansion is counted
/// without overflow.
#[derive(Clone, Copy, Default)]
struct Expansion {
    leaves: u64,
    elements: u64,
}

impl Expansion {
    fn plus(self, other: Expansion) -> Expansion {
        Expansion {
            leaves: self.leaves.saturating_add(other.leaves),
            elements: self.elements.saturating_add(other.elements),
        }
    }
}

/// Validates the component graph and sizes its expansion, memoised per object.
struct Census<'a> {
    objects: &'a HashMap<u32, ObjectResource>,
    memo: HashMap<u32, Expansion>,
    /// Ids of the components objects on the active expansion path.
    path: Vec<u32>,
}

impl Census<'_> {
    /// The expansion of `object`.
    ///
    /// # Errors
    /// Code 2 for a missing child, a cycle on the active path, or nesting past
    /// [`MAX_COMPONENT_DEPTH`].
    fn count(&mut self, object: &ObjectResource) -> Result<Expansion, MeshError> {
        if !object.is_component {
            let triangles = object.triangles.as_deref().unwrap_or(&[]);
            if triangles.is_empty() {
                return Ok(Expansion::default());
            }
            return Ok(Expansion {
                leaves: 1,
                elements: (object.vertices.len() as u64).saturating_add(triangles.len() as u64),
            });
        }
        if let Some(known) = self.memo.get(&object.id) {
            return Ok(*known);
        }
        if self.path.contains(&object.id) {
            return Err(MeshError::internal(format!(
                "3mf: object {} contains itself through its components",
                object.id
            )));
        }
        if self.path.len() >= MAX_COMPONENT_DEPTH {
            return Err(MeshError::internal(format!(
                "3mf: components nest deeper than {MAX_COMPONENT_DEPTH} levels"
            )));
        }
        self.path.push(object.id);
        let mut total = Expansion::default();
        for (child_id, _) in &object.components {
            let Some(child) = self.objects.get(child_id) else {
                // Settled (2026-12-21): a null component reference fails the
                // walk — the import fails.
                return Err(MeshError::internal(format!(
                    "3mf: component references missing object {child_id}"
                )));
            };
            total = total.plus(self.count(child)?);
        }
        self.path.pop();
        self.memo.insert(object.id, total);
        Ok(total)
    }
}

/// Emits one body per mesh leaf reached from `object` under `accumulated`.
///
/// A mesh object with no triangles adds nothing. A components object is
/// expanded recursively, carrying the accumulated transform; at each mesh
/// leaf the same unit scale is applied. The graph has already passed
/// [`Census::count`], so every reference resolves, there is no cycle and the
/// expansion is within budget.
fn emit_leaves(
    object: &ObjectResource,
    accumulated: &cw_math::Matrix4,
    cm_per_unit: f64,
    objects: &HashMap<u32, ObjectResource>,
    bodies: &mut Vec<MeshBody>,
) {
    if object.is_component {
        for (child_id, transform) in &object.components {
            let Some(child) = objects.get(child_id) else {
                continue; // unreachable after the census.
            };
            let local = transform
                .as_deref()
                .and_then(parse_transform)
                .unwrap_or_else(cw_math::Matrix4::default);
            let next = compose(accumulated, &local);
            emit_leaves(child, &next, cm_per_unit, objects, bodies);
        }
        return;
    }
    // A mesh leaf: a mesh object with no triangles adds nothing.
    let triangles = object.triangles.as_deref().unwrap_or(&[]);
    if triangles.is_empty() {
        return;
    }
    let mut mesh = PolygonMesh::new();
    for vertex in &object.vertices {
        let [x, y, z, _] = apply_matrix(accumulated, vertex);
        mesh.add_node([
            (x * cm_per_unit) as f32,
            (y * cm_per_unit) as f32,
            (z * cm_per_unit) as f32,
        ]);
    }
    for [a, b, c] in triangles {
        mesh.add_face(PolygonFace::Triangle([*a as i32, *b as i32, *c as i32]));
    }
    let mut body = MeshBody::new(
        object
            .name
            .clone()
            .filter(|n| !n.is_empty())
            .unwrap_or_else(|| "MeshBody".to_string()),
    );
    body.set_mesh(mesh);
    bodies.push(body);
}

/// Applies a Matrix4 to a point (column-vector convention).
fn apply_matrix(m: &cw_math::Matrix4, p: &[f64; 3]) -> [f64; 4] {
    let mut out = [0.0; 4];
    for r in 0..3 {
        out[r] = m.m[r][0] * p[0] + m.m[r][1] * p[1] + m.m[r][2] * p[2] + m.m[r][3];
    }
    out[3] = 1.0;
    out
}

fn attr_f64(attributes: &[OwnedAttribute], name: &str) -> f64 {
    attributes
        .iter()
        .find(|a| a.name.local_name == name)
        .and_then(|a| a.value.parse().ok())
        .unwrap_or(0.0)
}

/// A resource id attribute (`id`, `objectid`): `None` when absent. A present value must be an
/// unsigned 32-bit integer below `u32::MAX` (4294967294 is the largest accepted id); anything
/// else fails the import.
fn resource_id(attributes: &[OwnedAttribute], name: &str) -> Result<Option<u32>, MeshError> {
    let Some(attr) = attributes.iter().find(|a| a.name.local_name == name) else {
        return Ok(None);
    };
    match attr.value.parse::<u32>() {
        Ok(id) if id != u32::MAX => Ok(Some(id)),
        _ => Err(MeshError::internal(format!(
            "3mf: {name} value {:?} is not a valid resource id",
            attr.value
        ))),
    }
}

fn attr_u32(attributes: &[OwnedAttribute], name: &str) -> Option<u32> {
    attributes
        .iter()
        .find(|a| a.name.local_name == name)
        .and_then(|a| a.value.parse().ok())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Builds a minimal 3MF package zip in memory (stored, no compression).
    fn make_3mf(model_xml: &str) -> Vec<u8> {
        // A minimal zip writer for tests: one stored entry.
        let name = MODEL_PART.as_bytes();
        let data = model_xml.as_bytes();
        let mut out = Vec::new();
        let name_offset = out.len() as u32;
        // Local file header.
        out.extend_from_slice(&0x04034b50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed
        out.extend_from_slice(&0u16.to_le_bytes()); // flags
        out.extend_from_slice(&0u16.to_le_bytes()); // stored
        out.extend_from_slice(&0u16.to_le_bytes()); // time
        out.extend_from_slice(&0x2134u16.to_le_bytes()); // date (2024-ish)
        out.extend_from_slice(&crc32(data).to_le_bytes());
        out.extend_from_slice(&(data.len() as u32).to_le_bytes());
        out.extend_from_slice(&(data.len() as u32).to_le_bytes());
        out.extend_from_slice(&(name.len() as u16).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(name);
        out.extend_from_slice(data);
        // Central directory.
        let cd_offset = out.len() as u32;
        out.extend_from_slice(&0x02014b50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0x2134u16.to_le_bytes());
        out.extend_from_slice(&crc32(data).to_le_bytes());
        out.extend_from_slice(&(data.len() as u32).to_le_bytes());
        out.extend_from_slice(&(data.len() as u32).to_le_bytes());
        out.extend_from_slice(&(name.len() as u16).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());
        out.extend_from_slice(&name_offset.to_le_bytes());
        out.extend_from_slice(name);
        // End of central directory.
        let cd_size = (out.len() - cd_offset as usize) as u32;
        out.extend_from_slice(&0x06054b50u32.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&1u16.to_le_bytes());
        out.extend_from_slice(&1u16.to_le_bytes());
        out.extend_from_slice(&cd_size.to_le_bytes());
        out.extend_from_slice(&cd_offset.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out
    }

    fn crc32(data: &[u8]) -> u32 {
        let mut crc = 0xFFFF_FFFFu32;
        for &b in data {
            crc ^= u32::from(b);
            for _ in 0..8 {
                crc = if crc & 1 != 0 {
                    (crc >> 1) ^ 0xEDB8_8320
                } else {
                    crc >> 1
                };
            }
        }
        !crc
    }

    const SIMPLE_MODEL: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" type="model" name="cube">
      <mesh>
        <vertices>
          <vertex x="0" y="0" z="0"/>
          <vertex x="1" y="0" z="0"/>
          <vertex x="0" y="1" z="0"/>
        </vertices>
        <triangles>
          <triangle v1="0" v2="1" v3="2"/>
        </triangles>
      </mesh>
    </object>
  </resources>
  <build>
    <item objectid="1"/>
  </build>
</model>"#;

    /// §7.1 step 8: a simple millimetre model produces one body; coordinates
    /// are scaled by 0.10000000149011612 (f32 0.1 widened) into cm.
    #[test]
    fn simple_model_one_body() {
        let bytes = make_3mf(SIMPLE_MODEL);
        let bodies = read(&bytes).expect("read");
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].name(), "cube");
        let nodes = bodies[0].mesh().node_coordinates_as_double();
        assert_eq!(nodes.len(), 3);
        // 1 mm × 0.10000000149011612 = 0.10000000149011612 cm.
        assert!((nodes[1][0] - f64::from(0.1f32)).abs() < 1e-9);
        assert_eq!(bodies[0].mesh().triangle_count(), 1);
    }

    /// §7.1 step 8: a mesh object with no triangles adds nothing.
    #[test]
    fn empty_mesh_adds_nothing() {
        let model = r#"<?xml version="1.0" encoding="UTF-8"?>
<model xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" type="model">
      <mesh><vertices/><triangles/></mesh>
    </object>
  </resources>
  <build><item objectid="1"/></build>
</model>"#;
        let bodies = read(&make_3mf(model)).expect("read");
        assert!(bodies.is_empty());
    }

    /// §7.1 step 8: components objects are expanded recursively, carrying the
    /// accumulated transform.
    #[test]
    fn components_expanded() {
        let model = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" type="model">
      <mesh>
        <vertices>
          <vertex x="0" y="0" z="0"/>
          <vertex x="1" y="0" z="0"/>
          <vertex x="0" y="1" z="0"/>
        </vertices>
        <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
      </mesh>
    </object>
    <object id="2" type="component">
      <components>
        <component objectid="1" transform="1 0 0 0 0 1 0 0 0 0 1 5"/>
      </components>
    </object>
  </resources>
  <build><item objectid="2"/></build>
</model>"#;
        let bodies = read(&make_3mf(model)).expect("read");
        assert_eq!(bodies.len(), 1);
        // The translation (0, 0, 5) mm survives: z = 5 × 0.1 cm = 0.5 cm.
        let nodes = bodies[0].mesh().node_coordinates_as_double();
        assert!((nodes[0][2] - 0.5).abs() < 1e-6);
    }

    /// §7.1 step 8: the micrometre entry is 0.1 mm, not 0.001 mm — micrometre
    /// files come in 100 times too large (to confirm with a fixture).
    #[test]
    fn micron_quirk_100x_too_large() {
        let model = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="micron" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" type="model">
      <mesh>
        <vertices>
          <vertex x="0" y="0" z="0"/>
          <vertex x="1000" y="0" z="0"/>
          <vertex x="0" y="1000" z="0"/>
        </vertices>
        <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
      </mesh>
    </object>
  </resources>
  <build><item objectid="1"/></build>
</model>"#;
        let bodies = read(&make_3mf(model)).expect("read");
        let nodes = bodies[0].mesh().node_coordinates_as_double();
        // 1000 µm should be 0.1 cm; Fusion's table gives 1000 × 0.1 mm × 0.1
        // = 10 cm — 100 times too large.
        assert!((nodes[1][0] - 10.0).abs() < 1e-6);
    }

    /// §7.1 step 8: build items are walked in document order.
    #[test]
    fn document_order() {
        let model = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" type="model" name="first">
      <mesh>
        <vertices><vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/><vertex x="0" y="1" z="0"/></vertices>
        <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
      </mesh>
    </object>
    <object id="2" type="model" name="second">
      <mesh>
        <vertices><vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/><vertex x="0" y="1" z="0"/></vertices>
        <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
      </mesh>
    </object>
  </resources>
  <build>
    <item objectid="2"/>
    <item objectid="1"/>
  </build>
</model>"#;
        let bodies = read(&make_3mf(model)).expect("read");
        assert_eq!(bodies.len(), 2);
        assert_eq!(bodies[0].name(), "second");
        assert_eq!(bodies[1].name(), "first");
    }

    /// One triangle as a mesh object with the given id and `type` attribute text.
    fn triangle_object(id: &str, type_attr: &str) -> String {
        format!(
            r#"<object id="{id}"{type_attr}>
      <mesh>
        <vertices><vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/><vertex x="0" y="1" z="0"/></vertices>
        <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
      </mesh>
    </object>"#
        )
    }

    fn model_with(resources: &str, build: &str) -> String {
        format!(
            r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>{resources}</resources>
  <build>{build}</build>
</model>"#
        )
    }

    /// The resource kind comes from the content (`<mesh>` or `<components>`), not from the
    /// `type` attribute: the same triangle reads as one body with and without
    /// `type="model"`.
    #[test]
    fn mesh_object_without_type_attribute_is_a_mesh() {
        for type_attr in ["", r#" type="model""#] {
            let model = model_with(&triangle_object("1", type_attr), r#"<item objectid="1"/>"#);
            let bodies = read(&make_3mf(&model)).expect("read");
            assert_eq!(bodies.len(), 1, "type attribute {type_attr:?}");
            assert_eq!(bodies[0].mesh().triangle_count(), 1);
            assert_eq!(bodies[0].mesh().node_count(), 3);
        }
    }

    /// A resource id near `u32::MAX` is a key, not a length: the largest accepted id,
    /// 4294967294, reads without allocating a slot per smaller id.
    #[test]
    fn sparse_resource_id_reads_without_dense_allocation() {
        let model = model_with(
            &triangle_object("4294967294", ""),
            r#"<item objectid="4294967294"/>"#,
        );
        let bodies = read(&make_3mf(&model)).expect("read");
        assert_eq!(bodies.len(), 1);
    }

    /// Ids equal to `u32::MAX`, beyond it, or malformed fail the whole import (code 2).
    #[test]
    fn out_of_range_or_malformed_resource_id_fails_import() {
        for id in ["4294967295", "4294967296", "", "7x", "-1"] {
            let model = model_with(&triangle_object(id, ""), r#"<item objectid="1"/>"#);
            let err = read(&make_3mf(&model)).expect_err(id);
            assert_eq!(
                err.code(),
                cw_geom::ErrorCode::InternalValidationError,
                "{id:?}"
            );
        }
        let model = model_with(
            &triangle_object("1", ""),
            r#"<item objectid="4294967295"/>"#,
        );
        assert!(read(&make_3mf(&model)).is_err());
    }

    /// A component naming an object defined later in the file fails the import (code 2);
    /// the same component after the object reads.
    #[test]
    fn forward_component_reference_fails_import() {
        let assembly =
            r#"<object id="2"><components><component objectid="1"/></components></object>"#;
        let forward = format!("{assembly}{}", triangle_object("1", ""));
        let model = model_with(&forward, r#"<item objectid="2"/>"#);
        let err = read(&make_3mf(&model)).expect_err("forward reference");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
        let backward = format!("{}{assembly}", triangle_object("1", ""));
        let model = model_with(&backward, r#"<item objectid="2"/>"#);
        assert_eq!(read(&make_3mf(&model)).expect("read").len(), 1);
    }

    /// An object must hold exactly one of a mesh or components: neither or both fails.
    #[test]
    fn object_without_or_with_both_contents_fails_import() {
        let empty = r#"<object id="1"/>"#;
        let model = model_with(empty, r#"<item objectid="1"/>"#);
        assert!(read(&make_3mf(&model)).is_err());
        let both = r#"<object id="1"><mesh><vertices/><triangles/></mesh><components/></object>"#;
        let model = model_with(both, r#"<item objectid="1"/>"#);
        assert!(read(&make_3mf(&model)).is_err());
    }

    /// A component cycle fails the whole import (code 2), even when the cyclic object also
    /// has a valid mesh child: no partial set of bodies is returned.
    #[test]
    fn component_cycle_fails_import() {
        let resources = format!(
            r#"{}
    <object id="2" type="model">
      <components><component objectid="1"/><component objectid="2"/></components>
    </object>"#,
            triangle_object("1", "")
        );
        let model = model_with(&resources, r#"<item objectid="1"/><item objectid="2"/>"#);
        let err = read(&make_3mf(&model)).expect_err("cyclic components");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
    }

    /// Each level referencing the level below twice doubles the instance count; the
    /// expansion budget fails the import (code 2) instead of expanding 2^n leaves.
    #[test]
    fn exponential_component_expansion_fails_import() {
        let mut resources = triangle_object("1", "");
        for level in 2..=80 {
            let child = level - 1;
            resources.push_str(&format!(
                r#"<object id="{level}"><components><component objectid="{child}"/><component objectid="{child}"/></components></object>"#
            ));
        }
        let model = model_with(&resources, r#"<item objectid="80"/>"#);
        let err = read(&make_3mf(&model)).expect_err("expansion budget");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
    }

    /// A non-zip file fails to import (code 2).
    #[test]
    fn not_a_zip_is_code_2() {
        let err = read(b"not a zip").expect_err("not a zip");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
    }

    /// Settled (2026-12-21): a reference to a missing object — from a build
    /// item or from a component — fails the whole import with code 2 (the
    /// settled disposition).
    #[test]
    fn missing_object_reference_fails_import() {
        let model = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources/>
  <build><item objectid="7"/></build>
</model>"#;
        let err = read(&make_3mf(model)).expect_err("missing object");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);

        let model = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" type="component">
      <components><component objectid="9"/></components>
    </object>
  </resources>
  <build><item objectid="1"/></build>
</model>"#;
        let err = read(&make_3mf(model)).expect_err("missing component reference");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
    }
}
