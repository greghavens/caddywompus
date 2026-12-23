//! The B-Rep bodies behind reported solids, and their mass properties as the B-Rep
//! kernel computes them.
//!
//! A reported solid (a union of convex pieces, each given by its planar faces running
//! counter-clockwise about their outward normals) becomes one closed B-Rep body: each
//! piece is built face by face with shared vertices and edges, and the pieces are united.
//! The volume, centroid and second moments then come from the kernel's mass-property
//! routine, and the area is the sum of the body's face areas.

use std::collections::BTreeMap;

use cw_brep::{BRepBody, BRepBodyDefinition, BooleanType, TemporaryBRepManager};
use cw_geom::{Curve3D, Line3D, Plane, Surface};
use cw_math::{Point3, SurfaceEvaluator, Vector3};

use crate::properties::inertia::InertiaTensor;
use crate::properties::solid::{BodySolid, ConvexPiece, SolidMoments, cross};

/// Points closer than this are the same vertex (cm).
const MERGE: f64 = 1e-9;

fn point(p: [f64; 3]) -> Point3 {
    Point3::new(p[0], p[1], p[2])
}

/// The index of `p` among the piece's vertices, adding it when new.
fn vertex_of(vertices: &mut Vec<[f64; 3]>, p: [f64; 3]) -> usize {
    if let Some(i) = vertices
        .iter()
        .position(|v| (0..3).all(|k| (v[k] - p[k]).abs() <= MERGE))
    {
        return i;
    }
    vertices.push(p);
    vertices.len() - 1
}

/// The outward normal of a counter-clockwise face (Newell's method), unit length.
fn face_normal(face: &[[f64; 3]]) -> Option<Vector3> {
    let mut n = [0.0; 3];
    for (i, a) in face.iter().enumerate() {
        let b = face[(i + 1) % face.len()];
        let c = cross(*a, b);
        n = [n[0] + c[0], n[1] + c[1], n[2] + c[2]];
    }
    let v = Vector3::new(n[0], n[1], n[2]);
    let len = v.length();
    (len > 1e-15).then(|| v * (1.0 / len))
}

/// One convex piece as a closed B-Rep body.
fn piece_body(piece: &ConvexPiece) -> Option<BRepBody> {
    let def = BRepBodyDefinition::create();
    let mut vertices: Vec<[f64; 3]> = Vec::new();
    let faces: Vec<Vec<usize>> = piece
        .faces
        .iter()
        .map(|f| {
            let mut ids: Vec<usize> = f.iter().map(|p| vertex_of(&mut vertices, *p)).collect();
            ids.dedup();
            if ids.len() > 1 && ids.first() == ids.last() {
                ids.pop();
            }
            ids
        })
        .filter(|ids| ids.len() >= 3)
        .collect();
    if faces.len() < 4 {
        return None;
    }
    let vdefs: Vec<_> = vertices
        .iter()
        .map(|p| def.create_vertex_definition(point(*p)))
        .collect();
    // Each edge is made once, running from its lower to its higher vertex index.
    let mut edges = BTreeMap::new();
    for ids in &faces {
        for (i, &a) in ids.iter().enumerate() {
            let b = ids[(i + 1) % ids.len()];
            let key = (a.min(b), a.max(b));
            if edges.contains_key(&key) {
                continue;
            }
            let line = Line3D::create(point(vertices[key.0]), point(vertices[key.1])).ok()?;
            edges.insert(
                key,
                def.create_edge_definition_by_curve(
                    vdefs[key.0].clone(),
                    vdefs[key.1].clone(),
                    Curve3D::Line(line),
                ),
            );
        }
    }
    let shell = def.lump_definitions().add().shell_definitions().add();
    for ids in &faces {
        let pts: Vec<[f64; 3]> = ids.iter().map(|&i| vertices[i]).collect();
        let normal = face_normal(&pts)?;
        let plane = Plane::create(point(pts[0]), normal).ok()?;
        let face = shell.face_definitions().add(Surface::Plane(plane), false);
        let co = face.loop_definitions().add().b_rep_co_edge_definitions();
        for (i, &a) in ids.iter().enumerate() {
            let b = ids[(i + 1) % ids.len()];
            let key = (a.min(b), a.max(b));
            co.add(edges[&key].clone(), a > b);
        }
    }
    def.create_body()
}

/// The B-Rep body of a reported solid: its pieces built and united. `None` when a piece
/// does not build or the pieces do not unite.
#[must_use]
pub fn solid_body(solid: &BodySolid) -> Option<BRepBody> {
    let mut pieces = solid.pieces.iter();
    let mut body = piece_body(pieces.next()?)?;
    for p in pieces {
        let tool = piece_body(p)?;
        TemporaryBRepManager::get()
            .boolean_operation(Some(&mut body), Some(&tool), BooleanType::Union.to_raw())
            .ok()?;
    }
    Some(body)
}

/// The volume, area, centroid and second moments about the origin (unit density) of a
/// B-Rep body, to a relative accuracy. `None` when the kernel cannot compute them.
#[must_use]
pub fn body_moments(body: &BRepBody, accuracy: f64) -> Option<SolidMoments> {
    let m = body.mass_properties(accuracy).ok()?;
    let mut area = 0.0;
    for f in body.faces() {
        area += body.face_evaluator(f)?.area().ok()?;
    }
    Some(SolidMoments {
        volume: m.volume,
        area,
        centroid: [m.centroid.x, m.centroid.y, m.centroid.z],
        second: InertiaTensor::from_parts(m.moments, m.products),
    })
}

/// The moments of a reported solid through its B-Rep body.
#[must_use]
pub fn solid_moments(solid: &BodySolid, accuracy: f64) -> Option<SolidMoments> {
    body_moments(&solid_body(solid)?, accuracy)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_box_and_two_stacked_boxes_match_the_exact_moments() {
        let one = BodySolid::cuboid([1.0, 2.0, 0.0], [3.0, 4.0, 4.0]);
        let exact = one.moments();
        let m = solid_moments(&one, 1e-6).expect("box moments");
        assert!((m.volume - exact.volume).abs() < 1e-9);
        assert!((m.area - exact.area).abs() < 1e-9);
        for i in 0..3 {
            assert!((m.centroid[i] - exact.centroid[i]).abs() < 1e-9);
            for j in 0..3 {
                assert!((m.second.m[i][j] - exact.second.m[i][j]).abs() < 1e-6);
            }
        }
        // Two touching boxes unite: the shared face is not counted in the area.
        let two = BodySolid {
            pieces: vec![
                ConvexPiece::cuboid([0.0; 3], [1.0, 1.0, 1.0]),
                ConvexPiece::cuboid([1.0, 0.0, 0.0], [2.0, 1.0, 1.0]),
            ],
        };
        let m = solid_moments(&two, 1e-6).expect("united moments");
        assert!((m.volume - 2.0).abs() < 1e-9);
        assert!((m.area - 10.0).abs() < 1e-9);
    }
}

/// A B-Rep body held inside the design, saved with it as the kernel's body-file bytes.
/// It carries the bodies of direct designs that have exact geometry but no convex
/// pieces, such as a curved interference body that `createBodies` keeps.
#[derive(Clone, Debug, PartialEq)]
pub struct InlineBrep(pub BRepBody);

impl InlineBrep {
    /// The size box of the body.
    #[must_use]
    pub fn extent(&self) -> crate::recompute::BodyExtent {
        let b = self.0.bounding_box();
        crate::recompute::BodyExtent {
            min: [b.min.x, b.min.y, b.min.z],
            max: [b.max.x, b.max.y, b.max.z],
        }
    }
}

impl serde::Serialize for InlineBrep {
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        let bytes = cw_brep::bodies_to_bytes(std::slice::from_ref(&self.0))
            .map_err(|_| serde::ser::Error::custom("the body could not be encoded"))?;
        s.serialize_bytes(&bytes)
    }
}

impl<'de> serde::Deserialize<'de> for InlineBrep {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let bytes: Vec<u8> = serde::Deserialize::deserialize(d)?;
        let mut bodies = cw_brep::bodies_from_bytes(&bytes)
            .map_err(|_| serde::de::Error::custom("the stored body could not be read"))?;
        match (bodies.pop(), bodies.is_empty()) {
            (Some(body), true) => Ok(Self(body)),
            _ => Err(serde::de::Error::custom("the stored body is not one body")),
        }
    }
}

/// The geometry of one body added to a direct design without history.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[allow(clippy::large_enum_variant)]
pub enum DirectSolid {
    /// A union of convex pieces.
    Pieces(BodySolid),
    /// An exact B-Rep body.
    Exact(InlineBrep),
}
