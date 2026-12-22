//! Where a hole sits and which way it drills (§6.2, §6.4), resolved against the
//! geometry the component holds: registered sketch normals, construction planes and
//! body geometry.
//!
//! - The natural direction runs against the sketch normal (a sketch-point
//!   position) or the plane normal (a planar-entity position); `isDefaultDirection`
//!   false reverses it.
//! - A vertex resolves to its point; `AtCenter` to the centre of the circular or
//!   elliptical edge; `OnEdge` to the edge's start, middle or end point;
//!   `PlaneAndOffsets` projects the seed onto the plane and moves it to the given
//!   distances from the one or two straight edges.
//! - A through-all hole searches from all its origins along its direction for the
//!   farthest body.

use cw_geom::{Curve3D, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};
use cw_topology::{EdgeId, FaceId, VertexId};
use cw_units::{UnitContext, UnitSystem};

use crate::component::Component;
use crate::error::FeatureError;
use crate::hole::{HoleEdgePositions, HolePositionDefinition, PlanarEntity, PositionPoint};

fn unresolved(what: &'static str) -> FeatureError {
    FeatureError::InternalValidation(what)
}

/// The geometry of the one registered body that owns `pick`'s entity.
fn unique<T>(comp: &Component, pick: impl Fn(&cw_brep::BRepBody) -> Option<T>) -> Option<T> {
    let mut found = comp
        .resolved_body_geometries()
        .into_iter()
        .filter_map(|(_, body)| pick(body));
    match (found.next(), found.next()) {
        (Some(t), None) => Some(t),
        _ => None,
    }
}

fn edge_curve(comp: &Component, edge: EdgeId) -> Option<Curve3D> {
    unique(comp, |b| b.edge(edge).map(|e| e.curve.clone()))
}

fn vertex_point(comp: &Component, vertex: VertexId) -> Option<Point3> {
    unique(comp, |b| b.vertex(vertex).map(|v| v.point))
}

fn face_plane(comp: &Component, face: FaceId) -> Option<cw_geom::Plane> {
    unique(comp, |b| match b.face(face).map(|f| &f.surface) {
        Some(Surface::Plane(p)) => Some(p.clone()),
        _ => None,
    })
}

/// The plane a planar-entity position sits on.
fn entity_plane(comp: &Component, entity: PlanarEntity) -> Result<cw_geom::Plane, FeatureError> {
    match entity {
        PlanarEntity::Plane(id) => comp.plane_geometry(id).cloned(),
        PlanarEntity::Face(face) => face_plane(comp, face),
    }
    .ok_or(unresolved("the hole's plane cannot be resolved"))
}

/// The direction the hole drills, before `isDefaultDirection` reverses it.
fn natural_direction(
    comp: &Component,
    position: &HolePositionDefinition,
) -> Result<Vector3, FeatureError> {
    let normal = match position {
        HolePositionDefinition::SketchPoint { sketch_point } => comp
            .sketch_normal(sketch_point.sketch)
            .ok_or(unresolved("the hole's sketch plane cannot be resolved"))?,
        HolePositionDefinition::SketchPoints { points } => {
            let first = points.first().ok_or(unresolved("the hole has no points"))?;
            comp.sketch_normal(first.sketch)
                .ok_or(unresolved("the hole's sketch plane cannot be resolved"))?
        }
        HolePositionDefinition::AtCenter { planar_entity, .. }
        | HolePositionDefinition::OnEdge { planar_entity, .. }
        | HolePositionDefinition::PlaneAndOffsets { planar_entity, .. }
        | HolePositionDefinition::Point { planar_entity, .. } => {
            entity_plane(comp, *planar_entity)?.unit_normal()
        }
    };
    normal
        .try_normalized()
        .map(|n| -n)
        .ok_or(unresolved("the hole's plane has no normal"))
}

/// The direction the hole drills.
///
/// # Errors
/// Code 2 when the sketch or plane cannot be resolved.
pub(crate) fn hole_direction(
    comp: &Component,
    position: &HolePositionDefinition,
    is_default_direction: bool,
) -> Result<Vector3, FeatureError> {
    let natural = natural_direction(comp, position)?;
    Ok(if is_default_direction {
        natural
    } else {
        -natural
    })
}

/// The point of `curve` at the start, middle or end.
fn edge_point(curve: &Curve3D, at: HoleEdgePositions) -> Option<Point3> {
    let range = curve.parameter_range();
    let t = match at {
        HoleEdgePositions::EdgeStartPointPosition => range.start,
        HoleEdgePositions::EdgeMidPointPosition => (range.start + range.end) / 2.0,
        HoleEdgePositions::EdgeEndPointPosition => range.end,
    };
    curve.point_at(t).ok()
}

/// The centre of a circular or elliptical curve.
fn curve_center(curve: &Curve3D) -> Option<Point3> {
    match curve {
        Curve3D::Circle(c) => Some(c.center()),
        Curve3D::Arc(a) => Some(a.center()),
        Curve3D::Ellipse(e) => Some(e.center()),
        Curve3D::EllipticalArc(e) => Some(e.center()),
        _ => None,
    }
}

/// The straight line of a linear edge, as a point and a unit direction.
fn edge_line(comp: &Component, edge: EdgeId) -> Result<(Point3, Vector3), FeatureError> {
    let curve = edge_curve(comp, edge).ok_or(unresolved("the hole's edge cannot be resolved"))?;
    let Curve3D::Line(line) = curve else {
        return Err(unresolved("an offset edge must be straight"));
    };
    let dir = (line.end_point() - line.start_point())
        .try_normalized()
        .ok_or(unresolved("an offset edge has no length"))?;
    Ok((line.start_point(), dir))
}

/// Moves `p` (in the plane with unit normal `n`) along the in-plane perpendicular of
/// the line so that it sits `offset` from it, on the side `p` already lies on.
fn offset_from_line(p: Point3, n: Vector3, line: (Point3, Vector3), offset: f64) -> (Vector3, f64) {
    let across = n.cross(line.1);
    let side = (p - line.0).dot(across);
    let across = if side < 0.0 { -across } else { across };
    // The offset line: points x with (x - origin)·across = offset.
    (across, line.0.as_vector().dot(across) + offset)
}

/// The world origins of the hole: one per point for sketch points, one otherwise.
///
/// # Errors
/// Code 2 when an entity cannot be resolved or the offsets have no solution.
pub(crate) fn hole_origins(
    comp: &Component,
    position: &HolePositionDefinition,
) -> Result<Vec<Point3>, FeatureError> {
    let context = UnitContext::for_system(UnitSystem::CentimeterGram);
    match position {
        HolePositionDefinition::SketchPoint { sketch_point } => Ok(vec![sketch_point.point]),
        HolePositionDefinition::SketchPoints { points } => {
            Ok(points.iter().map(|p| p.point).collect())
        }
        HolePositionDefinition::Point {
            planar_entity,
            point,
        } => match point {
            PositionPoint::Vertex(v) => {
                Ok(vec![vertex_point(comp, *v).ok_or(unresolved(
                    "the hole's vertex cannot be resolved",
                ))?])
            }
            PositionPoint::Point(p) => {
                let plane = entity_plane(comp, *planar_entity)?;
                let n = plane.unit_normal();
                Ok(vec![*p - n * (*p - plane.origin()).dot(n)])
            }
        },
        HolePositionDefinition::AtCenter { center_edge, .. } => {
            let curve = edge_curve(comp, *center_edge)
                .ok_or(unresolved("the hole's edge cannot be resolved"))?;
            Ok(vec![curve_center(&curve).ok_or(unresolved(
                "the centre edge must be circular or elliptical",
            ))?])
        }
        HolePositionDefinition::OnEdge { edge, position, .. } => {
            let curve =
                edge_curve(comp, *edge).ok_or(unresolved("the hole's edge cannot be resolved"))?;
            Ok(vec![edge_point(&curve, *position).ok_or(unresolved(
                "the hole's edge point cannot be resolved",
            ))?])
        }
        HolePositionDefinition::PlaneAndOffsets {
            planar_entity,
            point,
            edge_one,
            offset_one,
            edge_two,
            offset_two,
        } => {
            let plane = entity_plane(comp, *planar_entity)?;
            let n = plane.unit_normal();
            let seed = *point - n * (*point - plane.origin()).dot(n);
            let d1 = crate::compute::eval_value_input(&Some(offset_one.clone()), &context)?;
            let (a1, c1) = offset_from_line(seed, n, edge_line(comp, *edge_one)?, d1);
            match (edge_two, offset_two) {
                (Some(edge_two), Some(offset_two)) => {
                    let d2 = crate::compute::eval_value_input(&Some(offset_two.clone()), &context)?;
                    let (a2, c2) = offset_from_line(seed, n, edge_line(comp, *edge_two)?, d2);
                    // Solve a1·x = c1, a2·x = c2, n·x = n·seed.
                    solve3([a1, a2, n], [c1, c2, n.dot(seed.as_vector())])
                        .map(|p| vec![p])
                        .ok_or(unresolved("the hole offsets have no solution"))
                }
                _ => {
                    let shift = c1 - a1.dot(seed.as_vector());
                    Ok(vec![seed + a1 * shift])
                }
            }
        }
    }
}

/// Solves the 3×3 system `rows[i]·x = rhs[i]`.
fn solve3(rows: [Vector3; 3], rhs: [f64; 3]) -> Option<Point3> {
    let det = rows[0].dot(rows[1].cross(rows[2]));
    if det.abs() < 1e-12 {
        return None;
    }
    let x = (rows[1].cross(rows[2]) * rhs[0]
        + rows[2].cross(rows[0]) * rhs[1]
        + rows[0].cross(rows[1]) * rhs[2])
        / det;
    Some(Point3::new(x.x, x.y, x.z))
}

/// The farthest distance a through-all hole reaches from its origins along `dir`;
/// `None` when no body lies along it.
pub(crate) fn through_reach(comp: &Component, origins: &[Point3], dir: Vector3) -> Option<f64> {
    let mut best = 0.0_f64;
    for (_, body) in comp.resolved_body_geometries() {
        let far = origins
            .iter()
            .flat_map(|p| crate::ray::ray_hits(body.topology(), *p, dir, 1e-6))
            .fold(0.0_f64, f64::max);
        if far > best + 1e-6 {
            best = far;
        }
    }
    (best > 0.0).then_some(best)
}

/// The distance from `origin` along `dir` to a face-target plane.
pub(crate) fn face_target_reach(
    comp: &Component,
    identity: crate::extent::GeometryIdentity,
    origin: Point3,
    dir: Vector3,
) -> Result<f64, FeatureError> {
    let plane = match identity {
        crate::extent::GeometryIdentity::Face(face) => face_plane(comp, face),
        crate::extent::GeometryIdentity::Plane(id) => comp.plane_geometry(id).cloned(),
        crate::extent::GeometryIdentity::Vertex(v) => {
            vertex_point(comp, v).and_then(|p| cw_geom::Plane::create(p, dir).ok())
        }
        crate::extent::GeometryIdentity::Body(_) => None,
    }
    .ok_or(unresolved("the hole's target cannot be resolved"))?;
    let n = plane.unit_normal();
    let cos = n.dot(dir);
    if cos.abs() < 1e-12 {
        return Err(FeatureError::RequestFailed(
            "the hole does not reach its target",
        ));
    }
    let t = n.dot(plane.origin() - origin) / cos;
    if t <= 1e-6 {
        return Err(FeatureError::RequestFailed(
            "the hole does not reach its target",
        ));
    }
    Ok(t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hole::{SketchPoint, SketchRef};

    #[test]
    fn a_sketch_point_drills_against_the_sketch_normal() {
        let mut comp = Component::new();
        comp.register_sketch_normal(SketchRef::new(0), Vector3::new(0.0, 0.0, 1.0));
        let position = HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
        };
        assert_eq!(
            hole_direction(&comp, &position, true).unwrap(),
            Vector3::new(0.0, 0.0, -1.0)
        );
        assert_eq!(
            hole_direction(&comp, &position, false).unwrap(),
            Vector3::new(0.0, 0.0, 1.0)
        );
        // An unregistered sketch cannot be resolved.
        let other = HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(9)),
        };
        assert!(hole_direction(&comp, &other, true).is_err());
    }

    #[test]
    fn plane_and_offsets_place_the_point() {
        let mut comp = Component::new();
        let obb = cw_brep::OrientedBoundingBox3D::create(
            Point3::new(2.0, 2.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            4.0,
            4.0,
            2.0,
        )
        .unwrap();
        let body = cw_brep::TemporaryBRepManager::get()
            .create_box(&obb)
            .unwrap();
        // Two straight edges of the box meeting at a corner, both in the top face.
        let top = body
            .faces()
            .into_iter()
            .find(|f| match &body.face(*f).unwrap().surface {
                Surface::Plane(p) => p.unit_normal().z > 0.5,
                _ => false,
            })
            .unwrap();
        let edges: Vec<EdgeId> = body
            .edges()
            .into_iter()
            .filter(|e| {
                let edge = body.edge(*e).unwrap();
                let a = body.vertex(edge.start).unwrap().point;
                let b = body.vertex(edge.end).unwrap().point;
                (a.z - 2.0).abs() < 1e-9
                    && (b.z - 2.0).abs() < 1e-9
                    && (a.x.min(b.x) < 1e-9 || a.y.min(b.y) < 1e-9)
                    && ((a.x < 1e-9 && b.x < 1e-9) || (a.y < 1e-9 && b.y < 1e-9))
            })
            .collect();
        assert_eq!(edges.len(), 2);
        comp.register_body_geometry(cw_topology::BodyId::new(1), body);
        let position = HolePositionDefinition::PlaneAndOffsets {
            planar_entity: PlanarEntity::Face(top),
            point: Point3::new(1.0, 1.0, 5.0),
            edge_one: edges[0],
            offset_one: crate::extent::ValueInput::Real(0.5),
            edge_two: Some(edges[1]),
            offset_two: Some(crate::extent::ValueInput::Real(1.5)),
        };
        let p = hole_origins(&comp, &position).unwrap()[0];
        assert!((p.z - 2.0).abs() < 1e-9);
        let mut xy = [p.x, p.y];
        xy.sort_by(f64::total_cmp);
        assert!((xy[0] - 0.5).abs() < 1e-9 && (xy[1] - 1.5).abs() < 1e-9);
    }
}
