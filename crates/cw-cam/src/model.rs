//! The design-side geometry a CAM document references (the integration seam with the design
//! layer).
//!
//! CAM never owns design geometry: setups, selections and fixtures hold [`EntityRef`]s (a kind
//! plus a stable reference path, the CAM counterpart of a CAD reference), and every geometric
//! question goes through the [`DesignModel`] trait. The design crate implements that trait for
//! its document once it lands; until then [`InMemoryModel`] is a complete local implementation
//! (used by tests and headless tools), and [`InMemoryModel::add_brep_body`] registers a
//! `cw-brep` body by its bounding box.
//!
//! Lengths are in centimetres.

use std::collections::BTreeMap;

use cw_math::{BoundingBox3, Point3, Vector3};

/// Kind of design entity a CAM reference points at.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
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
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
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
    /// True when the referenced entity exists in the current design.
    fn contains(&self, entity: &EntityRef) -> bool;
    /// Model-space bounding box of a body, occurrence, face, edge or sketch.
    fn bounding_box(&self, entity: &EntityRef) -> Option<BoundingBox3>;
    /// Closed planar loops of a planar face, a sketch or a body silhouette (outer loops first).
    fn planar_loops(&self, entity: &EntityRef) -> Option<Vec<PlanarLoop>>;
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
    revision: u64,
}

impl InMemoryModel {
    /// An empty model.
    #[must_use]
    pub fn new() -> Self {
        InMemoryModel::default()
    }

    /// Adds or replaces an entity and bumps the revision.
    pub fn insert(&mut self, entity: EntityRef, data: ModelEntity) {
        self.entities.insert(entity, data);
        self.revision += 1;
    }

    /// Removes an entity and bumps the revision; true when it existed.
    pub fn remove(&mut self, entity: &EntityRef) -> bool {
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
        body
    }

    /// Registers a `cw-brep` body under `path` by its bounding box.
    pub fn add_brep_body(&mut self, path: &str, body: &cw_brep::BRepBody) -> EntityRef {
        let r = EntityRef::new(EntityKind::BRepBody, path);
        self.insert(
            r.clone(),
            ModelEntity {
                bounding_box: Some(body.bounding_box()),
                ..ModelEntity::default()
            },
        );
        r
    }
}

impl DesignModel for InMemoryModel {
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
