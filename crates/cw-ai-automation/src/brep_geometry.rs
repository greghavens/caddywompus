//! A geometry backend over B-rep bodies: the measurements the B-rep kernel provides,
//! read through the [`GeometrySeam`] the Read tool's geometry queries use.
//!
//! The kernel lists a body's faces and edges, evaluates a face's area, and names each
//! face's surface type and each edge's curve type. It does not yet compute body volume,
//! edge length, centroids or edge convexity, so those queries find nothing here: the
//! measurements that need them return `None` and the lists that carry them are empty.
//!
//! Tokens name a body by its place in the list (`b0`), and a face or edge by its body
//! and its kernel handle (`b0.f3`, `b0.e7`).

use cw_brep::BRepBody;
use cw_math::eval::SurfaceEvaluator;
use cw_topology::{EdgeId, FaceId};

use crate::geometry::{BodyMeasure, EdgeMeasure, EdgeType, FaceMeasure, GeometrySeam};

/// One body of the model, with its name.
#[derive(Debug)]
pub struct NamedBody {
    /// The body name.
    pub name: String,
    /// The body's B-rep.
    pub body: BRepBody,
}

/// The geometry backend over a model's bodies, in their natural order.
#[derive(Debug, Default)]
pub struct BrepGeometry {
    bodies: Vec<NamedBody>,
}

/// What a token names.
enum Entity {
    Body,
    Face(usize, FaceId),
    Edge(usize, EdgeId),
}

impl BrepGeometry {
    /// The backend over `bodies`.
    #[must_use]
    pub fn new(bodies: Vec<NamedBody>) -> Self {
        Self { bodies }
    }

    /// The token of the body at `index`.
    #[must_use]
    pub fn body_token(index: usize) -> String {
        format!("b{index}")
    }

    /// The token of a face of the body at `index`.
    #[must_use]
    pub fn face_token(index: usize, face: FaceId) -> String {
        format!("b{index}.f{}", face.index())
    }

    /// The token of an edge of the body at `index`.
    #[must_use]
    pub fn edge_token(index: usize, edge: EdgeId) -> String {
        format!("b{index}.e{}", edge.index())
    }

    fn parse(&self, token: &str) -> Option<Entity> {
        let rest = token.strip_prefix('b')?;
        let (body, part) = match rest.split_once('.') {
            Some((body, part)) => (body, Some(part)),
            None => (rest, None),
        };
        let index: usize = body.parse().ok()?;
        let named = self.bodies.get(index)?;
        let Some(part) = part else {
            return Some(Entity::Body);
        };
        if let Some(face) = part.strip_prefix('f') {
            let face = FaceId::new(face.parse().ok()?);
            named.body.face(face)?;
            return Some(Entity::Face(index, face));
        }
        let edge = EdgeId::new(part.strip_prefix('e')?.parse().ok()?);
        named.body.edge(edge)?;
        Some(Entity::Edge(index, edge))
    }

    fn area_of(&self, index: usize, face: FaceId) -> Option<f64> {
        self.bodies[index].body.face_evaluator(face)?.area().ok()
    }
}

impl GeometrySeam for BrepGeometry {
    fn body_volume(&self, _token: &str) -> Option<f64> {
        None
    }

    fn face_area(&self, token: &str) -> Option<f64> {
        match self.parse(token)? {
            Entity::Face(index, face) => self.area_of(index, face),
            _ => None,
        }
    }

    fn body_surface_area(&self, _token: &str) -> Option<f64> {
        None
    }

    fn edge_length(&self, _token: &str) -> Option<f64> {
        None
    }

    fn edge_curve_type(&self, token: &str) -> Option<i32> {
        match self.parse(token)? {
            Entity::Edge(index, edge) => Some(
                self.bodies[index]
                    .body
                    .edge(edge)?
                    .curve
                    .as_ref()?
                    .curve_type() as i32,
            ),
            _ => None,
        }
    }

    fn face_surface_type(&self, token: &str) -> Option<i32> {
        match self.parse(token)? {
            Entity::Face(index, face) => {
                Some(self.bodies[index].body.face(face)?.surface.surface_type() as i32)
            }
            _ => None,
        }
    }

    fn centroid(&self, _token: &str) -> Option<[f64; 3]> {
        None
    }

    fn list_faces(&self) -> Vec<FaceMeasure> {
        let mut faces = Vec::new();
        for (index, named) in self.bodies.iter().enumerate() {
            for face in named.body.faces() {
                // A face whose area the kernel cannot evaluate is left out.
                if let Some(area) = self.area_of(index, face) {
                    faces.push(FaceMeasure {
                        token: Self::face_token(index, face),
                        area_cm2: area,
                    });
                }
            }
        }
        faces
    }

    fn list_bodies(&self) -> Vec<BodyMeasure> {
        Vec::new()
    }

    fn list_edges(&self) -> Vec<EdgeMeasure> {
        Vec::new()
    }

    fn body_edges(&self, _token: &str) -> Vec<EdgeMeasure> {
        Vec::new()
    }

    fn face_edges(&self, _token: &str) -> Vec<EdgeMeasure> {
        Vec::new()
    }

    fn body_edges_of_type(&self, _token: &str, _edge_type: EdgeType) -> Vec<EdgeMeasure> {
        Vec::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Point3, Vector3};

    fn box_body(length: f64, width: f64, height: f64) -> BRepBody {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            length,
            width,
            height,
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&obb).unwrap()
    }

    #[test]
    fn a_box_lists_six_planar_faces_with_their_kernel_areas() {
        let geometry = BrepGeometry::new(vec![NamedBody {
            name: "Body1".to_owned(),
            body: box_body(2.0, 3.0, 4.0),
        }]);
        let faces = geometry.list_faces();
        assert_eq!(faces.len(), 6);
        let mut areas: Vec<f64> = faces.iter().map(|f| f.area_cm2).collect();
        areas.sort_by(f64::total_cmp);
        for (area, expected) in areas.iter().zip([6.0, 6.0, 8.0, 8.0, 12.0, 12.0]) {
            assert!((area - expected).abs() < 1e-9, "{area} vs {expected}");
        }
        let token = &faces[0].token;
        assert_eq!(geometry.face_area(token), Some(faces[0].area_cm2));
        assert_eq!(geometry.face_surface_type(token), Some(0));
        // A body token is not a face; an unknown token is nothing.
        assert_eq!(geometry.face_area("b0"), None);
        assert_eq!(geometry.face_area("b1.f0"), None);
        let edge = BrepGeometry::edge_token(0, EdgeId::new(0));
        assert_eq!(geometry.edge_curve_type(&edge), Some(0));
    }
}
