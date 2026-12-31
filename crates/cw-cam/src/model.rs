//! The design-side geometry a CAM document references (the integration seam with the design
//! layer).
//!
//! CAM never owns design geometry: setups, selections and fixtures hold [`EntityRef`]s (a kind
//! plus a stable reference path, the CAM counterpart of a CAD reference), and every geometric
//! question goes through the [`DesignModel`] trait. [`InMemoryModel::from_design`] resolves
//! the placed bodies, faces and curves of the current design for local manufacturing.
//!
//! Lengths are in centimetres.

use crate::{additive::support::Mesh, machine::solver::Rigid};
use std::collections::BTreeMap;
mod design;
pub(crate) use design::sheet_model_of;

use cw_math::{BoundingBox3, Point3, Vector3};

/// Kind of design entity a CAM reference points at.
#[derive(
    serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord,
)]
pub enum EntityKind {
    /// An occurrence of a component.
    Occurrence,
    /// A component (re-matched to its occurrence in the CAM model tree).
    Component,
    /// A solid or surface B-Rep body.
    BRepBody,
    /// A mesh body.
    MeshBody,
    /// A B-Rep face.
    BRepFace,
    /// A B-Rep edge.
    BRepEdge,
    /// A sketch curve.
    SketchCurve,
    /// A whole sketch.
    Sketch,
    /// A manufacturing model.
    ManufacturingModel,
}

/// A reference to a design entity: its kind and a stable reference path.
#[derive(
    serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord,
)]
pub struct EntityRef {
    /// Entity kind.
    pub kind: EntityKind,
    /// Stable reference path in the design (unique per entity).
    pub path: String,
}

impl EntityRef {
    /// A reference of `kind` at `path`.
    pub fn new(kind: EntityKind, path: impl Into<String>) -> Self {
        EntityRef {
            kind,
            path: path.into(),
        }
    }
}

/// A closed planar loop (counter-clockwise for outer boundaries, clockwise for holes when
/// viewed from +Z of the loop plane) at height `z`, in model coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct PlanarLoop {
    /// Vertices (x, y); the loop closes from the last vertex back to the first.
    pub points: Vec<(f64, f64)>,
    /// Height of the loop plane.
    pub z: f64,
}

impl PlanarLoop {
    /// Signed area (positive for counter-clockwise loops).
    #[must_use]
    pub fn signed_area(&self) -> f64 {
        let n = self.points.len();
        (0..n)
            .map(|i| {
                let (x0, y0) = self.points[i];
                let (x1, y1) = self.points[(i + 1) % n];
                x0 * y1 - x1 * y0
            })
            .sum::<f64>()
            * 0.5
    }
}

/// The geometric questions CAM asks the design layer.
pub trait DesignModel {
    /// World-space print mesh and current occurrence placement.
    fn print_mesh(&self, _entity: &EntityRef) -> Option<(Mesh, Rigid)> {
        None
    }
    /// Set an absolute occurrence placement. Read-only hosts refuse changes.
    fn place_print_mesh(&mut self, _entity: &EntityRef, _placement: Rigid) -> bool {
        false
    }

    /// True when the referenced entity exists in the current design.
    fn contains(&self, entity: &EntityRef) -> bool;
    /// Model-space bounding box of a body, occurrence, face, edge or sketch.
    fn bounding_box(&self, entity: &EntityRef) -> Option<BoundingBox3>;
    /// Closed planar loops of a planar face, a sketch or a body silhouette (outer loops first).
    fn planar_loops(&self, entity: &EntityRef) -> Option<Vec<PlanarLoop>>;
    /// Horizontal boundary faces grouped by face. The sign is the outward Z
    /// normal, so an opening can be paired with its floor or through exit.
    fn horizontal_faces(&self, _body: &EntityRef) -> Vec<(f64, Vec<PlanarLoop>)> {
        Vec::new()
    }
    /// Ordered points of an edge or sketch curve.
    fn curve_points(&self, entity: &EntityRef) -> Option<Vec<Point3>>;
    /// Normal of a planar face, `None` for a non-planar face or another entity.
    fn planar_normal(&self, entity: &EntityRef) -> Option<Vector3>;
    /// Bodies contained in an occurrence (or the body itself).
    fn bodies_of(&self, entity: &EntityRef) -> Vec<EntityRef>;
    /// Change revision of the design; a change invalidates dependent operations.
    fn revision(&self) -> u64;
}

/// What the in-memory model stores per entity.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ModelEntity {
    /// Bounding box.
    pub bounding_box: Option<BoundingBox3>,
    /// Planar loops (planar faces, sketches, silhouettes).
    pub loops: Vec<PlanarLoop>,
    /// Curve points (edges, sketch curves).
    pub curve: Vec<Point3>,
    /// Normal (planar faces).
    pub normal: Option<Vector3>,
    /// Child bodies (occurrences).
    pub bodies: Vec<EntityRef>,
}

/// A local, in-memory [`DesignModel`].
#[derive(Clone, Debug, Default)]
pub struct InMemoryModel {
    entities: BTreeMap<EntityRef, ModelEntity>,
    // Viewport slot to every placed copy. Document operations retain the
    // persistent entity reference, never this revision-local slot.
    solid_instances: BTreeMap<usize, Vec<EntityRef>>,
    revision: u64,
    meshes: BTreeMap<EntityRef, (Mesh, Rigid)>,
    sheet_models: BTreeMap<String, std::sync::Arc<crate::nesting::sheet_model::ModelGeometry>>,
}

impl InMemoryModel {
    /// An empty model.
    #[must_use]
    pub fn new() -> Self {
        InMemoryModel::default()
    }

    /// Adds or replaces an entity and bumps the revision.
    pub fn insert(&mut self, entity: EntityRef, data: ModelEntity) {
        self.meshes.remove(&entity);
        self.entities.insert(entity, data);
        self.revision += 1;
    }

    /// Removes an entity and bumps the revision; true when it existed.
    pub fn remove(&mut self, entity: &EntityRef) -> bool {
        self.meshes.remove(entity);
        let existed = self.entities.remove(entity).is_some();
        self.revision += 1;
        existed
    }

    /// Adds a box-shaped body from `min` to `max` with its top face `<path>/top` (a planar
    /// face whose loop is the box outline at the top height).
    pub fn add_box_body(&mut self, path: &str, min: Point3, max: Point3) -> EntityRef {
        let body = EntityRef::new(EntityKind::BRepBody, path);
        let bbox = BoundingBox3::new(min, max);
        let outline = vec![
            (min.x, min.y),
            (max.x, min.y),
            (max.x, max.y),
            (min.x, max.y),
        ];
        self.insert(
            body.clone(),
            ModelEntity {
                bounding_box: Some(bbox),
                loops: vec![PlanarLoop {
                    points: outline.clone(),
                    z: max.z,
                }],
                ..ModelEntity::default()
            },
        );
        self.insert(
            EntityRef::new(EntityKind::BRepFace, format!("{path}/top")),
            ModelEntity {
                bounding_box: Some(BoundingBox3::new(Point3::new(min.x, min.y, max.z), max)),
                loops: vec![PlanarLoop {
                    points: outline,
                    z: max.z,
                }],
                normal: Some(Vector3::new(0.0, 0.0, 1.0)),
                ..ModelEntity::default()
            },
        );
        let nodes = (0..8)
            .map(|i| {
                Point3::new(
                    if i & 1 == 0 { min.x } else { max.x },
                    if i & 2 == 0 { min.y } else { max.y },
                    if i & 4 == 0 { min.z } else { max.z },
                )
            })
            .collect();
        let faces = vec![
            [0, 2, 1],
            [1, 2, 3],
            [4, 5, 6],
            [5, 7, 6],
            [0, 1, 4],
            [1, 5, 4],
            [2, 6, 3],
            [3, 6, 7],
            [0, 4, 2],
            [2, 4, 6],
            [1, 3, 5],
            [3, 7, 5],
        ];
        self.meshes
            .insert(body.clone(), (Mesh { nodes, faces }, Rigid::IDENTITY));
        body
    }

    /// Register the bounding box and tessellated surface of a solid.
    pub fn add_brep_body(&mut self, path: &str, body: &cw_brep::BRepBody) -> EntityRef {
        self.add_placed_body(path, body, Rigid::IDENTITY)
    }

    fn add_placed_body(&mut self, path: &str, body: &cw_brep::BRepBody, pose: Rigid) -> EntityRef {
        let r = EntityRef::new(EntityKind::BRepBody, path);
        self.insert(
            r.clone(),
            ModelEntity {
                bounding_box: Some(body.bounding_box()),
                ..ModelEntity::default()
            },
        );
        use cw_brep::facet::face::{FaceSettings, facet_body};
        let settings = FaceSettings {
            surface_tol: 0.005,
            normal_tol: 10.,
            max_edge_length: 0.,
            grid_aspect_ratio: 0.,
        };
        if let Ok(parts) = facet_body(body, &settings) {
            let mut mesh = Mesh::default();
            for part in parts {
                let offset = mesh.nodes.len();
                mesh.nodes.extend(part.positions);
                mesh.faces.extend(
                    part.triangles
                        .into_iter()
                        .map(|t| t.map(|i| offset + i as usize)),
                );
            }
            self.meshes.insert(r.clone(), (mesh, pose));
        }
        self.subentities(body, path, pose);
        r
    }
}

impl DesignModel for InMemoryModel {
    fn print_mesh(&self, entity: &EntityRef) -> Option<(Mesh, Rigid)> {
        let (mut mesh, placement) = self.meshes.get(entity)?.clone();
        for p in &mut mesh.nodes {
            let [x, y, z] = placement.apply(p.as_array());
            *p = Point3::new(x, y, z);
        }
        Some((mesh, placement))
    }
    fn place_print_mesh(&mut self, entity: &EntityRef, placement: Rigid) -> bool {
        let Some((mesh, current)) = self.meshes.get_mut(entity) else {
            return false;
        };
        if mesh.nodes.is_empty() {
            return false;
        }
        let mut bounds: Option<BoundingBox3> = None;
        for p in &mesh.nodes {
            let [x, y, z] = placement.apply(p.as_array());
            if ![x, y, z].into_iter().all(f64::is_finite) {
                return false;
            }
            let q = Point3::new(x, y, z);
            let b = BoundingBox3::new(q, q);
            if let Some(bb) = &mut bounds {
                bb.combine(&b);
            } else {
                bounds = Some(b);
            }
        }
        *current = placement;
        self.entities
            .get_mut(entity)
            .expect("registered mesh")
            .bounding_box = bounds;
        self.revision += 1;
        true
    }

    fn contains(&self, entity: &EntityRef) -> bool {
        self.entities.contains_key(entity)
    }

    fn bounding_box(&self, entity: &EntityRef) -> Option<BoundingBox3> {
        let e = self.entities.get(entity)?;
        if let Some(b) = e.bounding_box {
            return Some(b);
        }
        let mut acc: Option<BoundingBox3> = None;
        for b in &e.bodies {
            if let Some(bb) = self.bounding_box(b) {
                match &mut acc {
                    Some(a) => a.combine(&bb),
                    None => acc = Some(bb),
                }
            }
        }
        acc
    }

    fn planar_loops(&self, entity: &EntityRef) -> Option<Vec<PlanarLoop>> {
        let e = self.entities.get(entity)?;
        (!e.loops.is_empty()).then(|| e.loops.clone())
    }

    fn horizontal_faces(&self, body: &EntityRef) -> Vec<(f64, Vec<PlanarLoop>)> {
        let prefix = format!("{}/face/", body.path);
        self.entities
            .range(EntityRef::new(EntityKind::BRepFace, &prefix)..)
            .take_while(|(r, _)| r.kind == EntityKind::BRepFace && r.path.starts_with(&prefix))
            .filter_map(|(_, face)| {
                let nz = face.normal?.z;
                (nz.abs() > 1. - 1e-10 && !face.loops.is_empty()).then(|| (nz, face.loops.clone()))
            })
            .collect()
    }
    fn curve_points(&self, entity: &EntityRef) -> Option<Vec<Point3>> {
        let e = self.entities.get(entity)?;
        (!e.curve.is_empty()).then(|| e.curve.clone())
    }

    fn planar_normal(&self, entity: &EntityRef) -> Option<Vector3> {
        self.entities.get(entity)?.normal
    }

    fn bodies_of(&self, entity: &EntityRef) -> Vec<EntityRef> {
        match self.entities.get(entity) {
            Some(e) if !e.bodies.is_empty() => e.bodies.clone(),
            Some(_) if matches!(entity.kind, EntityKind::BRepBody | EntityKind::MeshBody) => {
                vec![entity.clone()]
            }
            _ => Vec::new(),
        }
    }

    fn revision(&self) -> u64 {
        self.revision
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn box_body_has_a_top_face() {
        let mut m = InMemoryModel::new();
        let b = m.add_box_body(
            "part",
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(4.0, 2.0, 1.0),
        );
        assert!(m.contains(&b));
        let top = EntityRef::new(EntityKind::BRepFace, "part/top");
        assert_eq!(m.planar_normal(&top), Some(Vector3::new(0.0, 0.0, 1.0)));
        let loops = m.planar_loops(&top).unwrap();
        assert_eq!(loops[0].z, 1.0);
        assert_eq!(loops[0].signed_area(), 8.0);
        assert_eq!(m.bodies_of(&b), vec![b.clone()]);
        let rev = m.revision();
        m.remove(&top);
        assert!(m.revision() > rev);
    }

    #[test]
    fn occurrence_bounding_box_combines_its_bodies() {
        let mut m = InMemoryModel::new();
        let a = m.add_box_body("a", Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0));
        let b = m.add_box_body("b", Point3::new(2.0, 0.0, 0.0), Point3::new(3.0, 1.0, 2.0));
        let occ = EntityRef::new(EntityKind::Occurrence, "occ");
        m.insert(
            occ.clone(),
            ModelEntity {
                bodies: vec![a, b],
                ..ModelEntity::default()
            },
        );
        let bb = m.bounding_box(&occ).unwrap();
        assert_eq!(bb.max, Point3::new(3.0, 1.0, 2.0));
    }

    #[test]
    fn brep_body_adapter_uses_the_body_bounding_box() {
        let mut body = cw_brep::BRepBody::new_empty();
        body.set_bounding_box(BoundingBox3::new(
            Point3::new(-1.0, -1.0, 0.0),
            Point3::new(1.0, 1.0, 2.0),
        ));
        let mut m = InMemoryModel::new();
        let r = m.add_brep_body("brep", &body);
        assert_eq!(
            m.bounding_box(&r).unwrap().min,
            Point3::new(-1.0, -1.0, 0.0)
        );
    }
}
