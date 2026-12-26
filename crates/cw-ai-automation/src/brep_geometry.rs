//! A geometry backend over B-rep bodies: the measurements the B-rep kernel provides,
//! read through the [`GeometrySeam`] the Read tool's geometry queries use.
//!
//! Body properties and bounded curve lengths use kernel measurements. Face
//! centroids are area-weighted over the trimmed face mesh and are approximate
//! on curved surfaces and outlines.
//!
//! Tokens name a body by its place in the list (`b0`), and a face or edge by its body
//! and its kernel handle (`b0.f3`, `b0.e7`).

use cw_brep::BRepBody;
use cw_brep::facet::face::{FaceSettings, facet_body};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point3, Vector3};

const ACCURACY: f64 = 1e-6;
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
    Body(usize),
    Face(usize, FaceId),
    Edge(usize, EdgeId),
}

impl BrepGeometry {
    /// The backend over `bodies`.
    #[must_use]
    pub fn new(bodies: Vec<NamedBody>) -> Self {
        Self { bodies }
    }

    /// Collect the current solid results once per component definition.
    /// Only associate names if feature outputs can be paired with history bodies.
    pub(crate) fn from_design(design: &cw_design::Design) -> Self {
        let solids = design.solid_bodies();
        let owners = design.solid_body_components();
        let mut bodies = Vec::with_capacity(solids.len());
        for component in design.all_components() {
            let keys = design.component_bodies(component).unwrap_or_default();
            let local = solids
                .iter()
                .zip(&owners)
                .filter(|(_, owner)| **owner == component);
            let paired = local.clone().count() == keys.len();
            for (i, (body, _)) in local.enumerate() {
                let name = paired
                    .then(|| design.body_name(keys[i]).ok())
                    .flatten()
                    .unwrap_or_else(|| format!("Body{}", i + 1));
                bodies.push(NamedBody {
                    name,
                    body: body.clone(),
                });
            }
        }
        Self::new(bodies)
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
            return Some(Entity::Body(index));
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

    fn body_index(&self, token: &str) -> Option<usize> {
        match self.parse(token)? {
            Entity::Body(index) => Some(index),
            _ => None,
        }
    }

    fn length_of(&self, index: usize, edge: EdgeId) -> Option<f64> {
        let e = self.bodies[index].body.edge(edge)?;
        let Some(curve) = &e.curve else {
            return Some(0.);
        };
        let range = e.range.unwrap_or_else(|| curve.parameter_range());
        curve
            .length_between(range.start, range.end)
            .ok()
            .filter(|x| x.is_finite())
    }

    fn measure_edges(&self, index: usize, edges: Vec<EdgeId>) -> Vec<EdgeMeasure> {
        edges
            .into_iter()
            .filter_map(|edge| {
                Some(EdgeMeasure {
                    token: Self::edge_token(index, edge),
                    length_cm: self.length_of(index, edge)?,
                })
            })
            .collect()
    }

    fn face_center(&self, index: usize, face: FaceId) -> Option<Point3> {
        let body = &self.bodies[index].body;
        let slot = body.faces().iter().position(|&f| f == face)?;
        let meshes = facet_body(
            body,
            &FaceSettings {
                surface_tol: 0.001,
                normal_tol: 5.,
                max_edge_length: 0.,
                grid_aspect_ratio: 0.,
            },
        )
        .ok()?;
        let mesh = meshes.get(slot)?;
        let origin = *mesh.positions.first()?;
        let mut total = 0.;
        let mut moment = Vector3::new(0., 0., 0.);
        for t in &mesh.triangles {
            let [a, b, c] = t.map(|i| mesh.positions[i as usize] - origin);
            let weight = (b - a).cross(c - a).length();
            total += weight;
            moment = moment + (a + b + c) * weight;
        }
        (total > 0.).then(|| origin + moment * (1. / (3. * total)))
    }

    fn area_of(&self, index: usize, face: FaceId) -> Option<f64> {
        self.bodies[index].body.face_evaluator(face)?.area().ok()
    }
}

impl GeometrySeam for BrepGeometry {
    fn body_volume(&self, token: &str) -> Option<f64> {
        self.bodies[self.body_index(token)?]
            .body
            .volume(ACCURACY)
            .ok()
    }

    fn face_area(&self, token: &str) -> Option<f64> {
        match self.parse(token)? {
            Entity::Face(index, face) => self.area_of(index, face),
            _ => None,
        }
    }

    fn body_surface_area(&self, token: &str) -> Option<f64> {
        self.bodies[self.body_index(token)?].body.area().ok()
    }

    fn edge_length(&self, token: &str) -> Option<f64> {
        let Entity::Edge(i, e) = self.parse(token)? else {
            return None;
        };
        self.length_of(i, e)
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

    fn centroid(&self, token: &str) -> Option<[f64; 3]> {
        let point = match self.parse(token)? {
            Entity::Body(i) => self.bodies[i].body.mass_properties(ACCURACY).ok()?.centroid,
            Entity::Face(i, f) => self.face_center(i, f)?,
            Entity::Edge(..) => return None,
        };
        Some([point.x, point.y, point.z])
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
        self.bodies
            .iter()
            .enumerate()
            .filter_map(|(i, b)| {
                Some(BodyMeasure {
                    token: Self::body_token(i),
                    name: b.name.clone(),
                    volume_cm3: b.body.volume(ACCURACY).ok()?,
                })
            })
            .collect()
    }

    fn list_edges(&self) -> Vec<EdgeMeasure> {
        self.bodies
            .iter()
            .enumerate()
            .flat_map(|(i, b)| self.measure_edges(i, b.body.edges()))
            .collect()
    }

    fn body_edges(&self, token: &str) -> Vec<EdgeMeasure> {
        self.body_edges_of_type(token, EdgeType::All)
    }

    fn face_edges(&self, token: &str) -> Vec<EdgeMeasure> {
        let Some(Entity::Face(i, f)) = self.parse(token) else {
            return vec![];
        };
        let body = &self.bodies[i].body;
        let Some(slot) = body.face_slot(f) else {
            return vec![];
        };
        self.measure_edges(i, body.topology().face_edges(slot))
    }

    fn body_edges_of_type(&self, token: &str, edge_type: EdgeType) -> Vec<EdgeMeasure> {
        let Some(i) = self.body_index(token) else {
            return vec![];
        };
        let body = &self.bodies[i].body;
        self.measure_edges(
            i,
            match edge_type {
                EdgeType::All => body.edges(),
                EdgeType::Concave => body.concave_edges(),
                EdgeType::Convex => body.convex_edges(),
            },
        )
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

    #[test]
    fn body_face_and_edge_queries_agree_on_a_box() {
        let g = BrepGeometry::new(vec![NamedBody {
            name: "Block".into(),
            body: box_body(2., 3., 4.),
        }]);
        let bodies = g.list_bodies();
        assert_eq!(bodies.len(), 1);
        let b = &bodies[0];
        assert_eq!(b.name, "Block");
        assert!((b.volume_cm3 - 24.).abs() < 1e-8);
        assert_eq!(g.body_volume(&b.token), Some(b.volume_cm3));
        assert!((g.body_surface_area(&b.token).unwrap() - 52.).abs() < 1e-8);
        assert!(g.centroid(&b.token).unwrap().iter().all(|x| x.abs() < 1e-8));
        let edges = g.list_edges();
        assert_eq!(edges.len(), 12);
        assert_eq!(g.body_edges("b0"), edges);
        assert_eq!(g.body_edges_of_type("b0", EdgeType::Convex).len(), 12);
        assert!(g.body_edges_of_type("b0", EdgeType::Concave).is_empty());
        assert!((edges.iter().map(|e| e.length_cm).sum::<f64>() - 36.).abs() < 1e-8);
        for e in edges {
            assert_eq!(g.edge_length(&e.token), Some(e.length_cm));
            assert_eq!(g.body_volume(&e.token), None);
        }
        for f in g.list_faces() {
            assert_eq!(g.face_edges(&f.token).len(), 4);
            let center = g.centroid(&f.token).unwrap();
            let distance = center.iter().map(|x| x * x).sum::<f64>().sqrt();
            assert!((distance * f.area_cm2 - 12.).abs() < 1e-8);
        }
    }
}
