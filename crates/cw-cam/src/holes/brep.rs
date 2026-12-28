//! Read analytic hole surfaces and directed loop adjacency from live solids.
use super::recognition::{EdgeConvexity, FaceRef, HoleModel, HoleSurface, ModelEdge, ModelLoop};
use cw_brep::{
    BRepBody,
    convexity::EdgeConvexity as Turn,
    facet::face::{FaceSettings, edge_points},
};
use cw_geom::{Curve3D, Surface};
use cw_math::{Point3, Vector3, eval::SurfaceEvaluator};
use cw_topology::{CoEdgeId, EdgeId, FaceId, loops::loop_is_outer, traversal::coedge_partner};
use std::collections::HashMap;

/// Bodies indexed in caller order. Face references are unique even where two
/// solids reuse the same topology indices. Neighbours are looked up by slot,
/// while face evaluators use the persistent face handle.
#[derive(Debug)]
pub struct SolidModel<'a> {
    bodies: Vec<&'a BRepBody>,
    faces: Vec<(usize, FaceId)>,
    by_slot: HashMap<(usize, FaceId), FaceRef>,
    points: Vec<HashMap<EdgeId, Vec<Point3>>>,
}

impl<'a> SolidModel<'a> {
    /// Prepare the topology for recognition or hole grouping.
    pub fn new(bodies: impl IntoIterator<Item = &'a BRepBody>) -> Self {
        let bodies: Vec<_> = bodies.into_iter().collect();
        let mut faces = Vec::new();
        let mut by_slot = HashMap::new();
        let mut points = Vec::new();
        let settings = FaceSettings {
            surface_tol: 0.0001,
            normal_tol: 5.,
            max_edge_length: 0.,
            grid_aspect_ratio: 0.,
        };
        for (i, body) in bodies.iter().enumerate() {
            for id in body.faces() {
                if let Some(slot) = body.face_slot(id) {
                    by_slot.insert((i, slot), faces.len());
                    faces.push((i, id));
                }
            }
            let samples = edge_points(body, &settings).unwrap_or_default();
            points.push(
                samples
                    .into_iter()
                    .map(|(e, run)| (e, run.into_iter().map(|v| v.point).collect()))
                    .collect(),
            );
        }
        Self {
            bodies,
            faces,
            by_slot,
            points,
        }
    }

    /// Recover the input body index and native face handle for a hole segment.
    #[must_use]
    pub fn source(&self, face: FaceRef) -> Option<(usize, FaceId)> {
        self.faces.get(face).copied()
    }

    fn boundary(&self, i: usize, key: CoEdgeId) -> Option<ModelEdge> {
        let body = self.bodies[i];
        let topo = body.topology();
        let co = topo.coedge(key)?;
        let e = topo.edge(co.edge)?;
        let start = topo.vertex(e.start)?.point;
        let end = topo.vertex(e.end)?.point;
        let mut points = self.points[i]
            .get(&co.edge)
            .cloned()
            .unwrap_or_else(|| vec![start, end]);
        if !co.forward {
            points.reverse();
        }
        let circle = match e.curve.as_ref() {
            Some(Curve3D::Circle(c)) => Some((c.center(), c.normal(), c.radius())),
            Some(Curve3D::Arc(c)) => Some((c.center(), c.normal(), c.radius())),
            _ => None,
        };
        let partner = coedge_partner(topo, key).and_then(|other| {
            let neighbour = topo.coedge(other)?.in_loop()?;
            let face = topo.loop_(neighbour)?.face;
            Some((
                *self.by_slot.get(&(i, face))?,
                loop_is_outer(topo, neighbour),
            ))
        });
        let convexity = match body.edge_convexity(co.edge) {
            Ok(Turn::Concave) => EdgeConvexity::Concave,
            Ok(Turn::Tangent) => EdgeConvexity::Smooth,
            _ => EdgeConvexity::Convex,
        };
        Some(ModelEdge {
            points,
            end_point: if co.forward { end } else { start },
            circle,
            partner,
            convexity,
        })
    }
}

impl HoleModel for SolidModel<'_> {
    fn faces(&self, body: usize) -> Vec<FaceRef> {
        self.faces
            .iter()
            .enumerate()
            .filter_map(|(f, (i, _))| (*i == body).then_some(f))
            .collect()
    }
    fn surface(&self, f: FaceRef) -> HoleSurface {
        let (i, id) = self.faces[f];
        let body = self.bodies[i];
        let Some(face) = body.face(id) else {
            return HoleSurface::Other;
        };
        match &face.surface {
            Surface::Plane(p) => HoleSurface::Plane {
                point: p.origin(),
                normal: self.normal_at(f, p.origin()),
            },
            Surface::Cylinder(c) => HoleSurface::Cylinder {
                point: c.origin(),
                axis: c.axis(),
                radius: c.radius(),
            },
            Surface::EllipticalCylinder(_) => HoleSurface::EllipticalCylinder,
            Surface::Cone(c) => HoleSurface::Cone {
                apex: c.apex(),
                axis: c.axis(),
                half_angle: c.half_angle().abs(),
            },
            Surface::Sphere(s) => HoleSurface::Sphere {
                centre: s.origin(),
                radius: s.radius(),
            },
            Surface::Torus(t) => {
                let Some(ev) = body.face_evaluator(id) else {
                    return HoleSurface::Other;
                };
                let range = ev.parametric_range();
                HoleSurface::Torus {
                    centre: t.origin(),
                    axis: t.axis(),
                    major: t.major_radius(),
                    minor: t.minor_radius(),
                    start_angle: range.min.y,
                    sweep: range.max.y - range.min.y,
                }
            }
            _ => HoleSurface::Other,
        }
    }
    fn loops(&self, f: FaceRef) -> Vec<ModelLoop> {
        let (i, id) = self.faces[f];
        let body = self.bodies[i];
        let topo = body.topology();
        let Some(face) = body.face(id) else {
            return vec![];
        };
        face.loops
            .iter()
            .map(|&k| ModelLoop {
                external: loop_is_outer(topo, k),
                edges: topo
                    .loop_coedges(k)
                    .iter()
                    .filter_map(|&co| self.boundary(i, co))
                    .collect(),
            })
            .collect()
    }
    fn point_on(&self, f: FaceRef) -> Point3 {
        let (i, id) = self.faces[f];
        let body = self.bodies[i];
        let topo = body.topology();
        let origin = Point3::new(0., 0., 0.);
        let Some(face) = body.face(id) else {
            return origin;
        };
        // Use a boundary sample away from a cone's singular apex.
        for &l in &face.loops {
            for &key in topo.loop_coedges(l) {
                if let Some(edge) = topo.coedge(key)
                    && let Some(run) = self.points[i].get(&edge.edge)
                    && let Some(p) = run.get(run.len() / 2)
                    && face.surface.normal_at_point(*p).is_ok()
                {
                    return *p;
                }
            }
        }
        origin
    }
    fn normal_at(&self, f: FaceRef, p: Point3) -> Vector3 {
        let (i, id) = self.faces[f];
        self.bodies[i]
            .face_evaluator(id)
            .and_then(|ev| ev.normal_at_point(p).ok())
            .unwrap_or_else(|| Vector3::new(0., 0., 0.))
    }
    fn thread_features(&self, _f: FaceRef) -> Vec<String> {
        vec![]
    }
}

#[cfg(test)]
mod tests {
    use super::super::recognition::{recognize_hole_groups, recognize_holes};
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};

    #[test]
    fn a_transverse_blind_bore_is_oriented_towards_its_mouth() {
        let m = TemporaryBRepManager::get();
        let mut block = m
            .create_box(
                &OrientedBoundingBox3D::create(
                    Point3::new(4., 0., 0.),
                    Vector3::new(1., 0., 0.),
                    Vector3::new(0., 1., 0.),
                    6.,
                    4.,
                    4.,
                )
                .unwrap(),
            )
            .unwrap();
        let bore = m
            .create_cylinder_or_cone(Point3::new(0., 0., 0.), 0.6, Point3::new(3., 0., 0.), 0.6)
            .unwrap();
        assert!(
            m.boolean_operation(Some(&mut block), Some(&bore), 0)
                .unwrap()
        );
        let model = SolidModel::new([&block]);
        let holes = recognize_holes(&model, &[Some(0)], None).unwrap();
        assert_eq!(holes.len(), 1);
        let hole = &holes[0];
        assert!(!hole.is_through && !hole.has_errors, "{hole:?}");
        assert!((hole.axis.x + 1.).abs() < 1e-9);
        assert!((hole.top.x - 1.).abs() < 1e-9 && (hole.bottom.x - 3.).abs() < 1e-9);
        assert_eq!(hole.segments.last().unwrap().hole_segment_type, 2);
    }

    #[test]
    fn through_holes_share_a_group_across_bodies_and_outward_cylinders_are_rejected() {
        let m = TemporaryBRepManager::get();
        let cut = |x| {
            let mut block = m
                .create_box(
                    &OrientedBoundingBox3D::create(
                        Point3::new(x, 0., 1.),
                        Vector3::new(1., 0., 0.),
                        Vector3::new(0., 1., 0.),
                        4.,
                        4.,
                        2.,
                    )
                    .unwrap(),
                )
                .unwrap();
            let bore = m
                .create_cylinder_or_cone(Point3::new(x, 0., -1.), 0.5, Point3::new(x, 0., 3.), 0.5)
                .unwrap();
            assert!(
                m.boolean_operation(Some(&mut block), Some(&bore), 0)
                    .unwrap()
            );
            (block, bore)
        };
        let (a, pin) = cut(0.);
        let (b, _) = cut(5.);
        let model = SolidModel::new([&a, &pin, &b]);
        let ids = [Some(0), Some(1), Some(2)];
        let holes = recognize_holes(&model, &ids, None).unwrap();
        assert_eq!(holes.len(), 2, "{holes:?}");
        for hole in holes {
            assert!(hole.is_through && !hole.has_errors);
            assert!((hole.top_diameter - 1.).abs() < 1e-8);
            assert!((hole.total_length - 2.).abs() < 1e-8);
            assert!(hole.axis.z > 0.999);
            assert!(model.source(hole.segments[0].faces[0]).is_some());
        }
        let groups = recognize_hole_groups(&model, &ids, None).unwrap();
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].holes.len(), 2);
    }
}
