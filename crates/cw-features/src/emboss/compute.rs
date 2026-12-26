//! Geometry of raised and recessed profiles on planar faces.
use super::{Component, EMBOSS_NOT_PLACED, EmbossState, FeatureError, ValueInput};
use crate::body_ops::{BodyOutcome, InputSnapshot, boolean};
use crate::extrude::ProfileShape;
use cw_brep::BooleanType;
use cw_math::{BoundingBox3, Matrix4, Point3, Vector3};

const MISSED: FeatureError = FeatureError::RequestFailed(EMBOSS_NOT_PLACED);

/// Clip a polygon to the half planes of a convex face.
fn clip(mut points: Vec<Point3>, boundary: &[Point3]) -> Vec<Point3> {
    let n = crate::polyhedral::newell(boundary).normalized();
    for (p, q) in boundary.iter().zip(boundary.iter().cycle().skip(1)) {
        let inward = n.cross(*q - *p);
        if boundary.iter().any(|v| (*v - *p).dot(inward) < -1e-8) {
            return points;
        }
    }
    for (p, q) in boundary.iter().zip(boundary.iter().cycle().skip(1)) {
        let inward = n.cross(*q - *p);
        let mut out = Vec::new();
        for (a, b) in points.iter().zip(points.iter().cycle().skip(1)) {
            let x = (*a - *p).dot(inward);
            let y = (*b - *p).dot(inward);
            if x >= -1e-9 {
                out.push(*a);
            }
            if (x < -1e-9 && y > 1e-9) || (x > 1e-9 && y < -1e-9) {
                out.push(*a + (*b - *a) * (x / (x - y)));
            }
        }
        points = out;
    }
    points
}

pub(super) fn plan(
    c: &Component,
    inputs: &InputSnapshot,
    state: &EmbossState,
) -> Result<Option<BodyOutcome>, FeatureError> {
    let Some(face) = state.input_faces.first() else {
        return Ok(None);
    };
    let Some(owner) = crate::surface_ops::owner_of(inputs, *face) else {
        return Ok(None);
    };
    let Some(body) = inputs.body(owner) else {
        return Ok(None);
    };
    let Some(target) = body.face(*face) else {
        return Ok(None);
    };
    let value = |index: usize, v: &Option<ValueInput>, unit: &str| {
        if let Some(id) = state.param_ids.get(index) {
            return c.params().value(*id, c.document_units());
        }
        match v {
            Some(ValueInput::Expression(text)) => {
                c.params().evaluate(text, unit, c.document_units())
            }
            Some(ValueInput::Real(x)) => Ok(*x),
            None => Ok(0.),
        }
    };
    let depth = value(0, &state.depth, "cm")?;
    if depth.abs() < 1e-9 {
        return Err(FeatureError::RequestFailed("the emboss depth is zero"));
    }
    let h = value(1, &state.horizontal_distance, "cm")?;
    let v = value(2, &state.vertical_distance, "cm")?;
    let angle = value(3, &state.rotation_angle, "rad")?;
    if let cw_geom::Surface::Cylinder(cyl) = &target.surface {
        return Ok(
            super::wrap::wrap(c, body, state, cyl, [depth, h, v, angle])?.map(|b| BodyOutcome {
                bodies: vec![(Some(owner), b)],
                ..BodyOutcome::default()
            }),
        );
    }
    let cw_geom::Surface::Plane(plane) = &target.surface else {
        return Ok(None);
    };
    let normal = if body.is_param_reversed(*face) {
        -plane.unit_normal()
    } else {
        plane.unit_normal()
    };
    // Internal seams between selected pieces of the same plane do not
    // bound the emboss. Grow the clipping face in adjacency order, leaving
    // the original target available for the boolean.
    let mut selected = if state.is_tangent_chain {
        crate::topology_query::tangent_chain(body.topology(), &state.input_faces)
    } else {
        state.input_faces.clone()
    };
    selected.retain(|id| id != face);
    let mut joined = None;
    while let Some((i, merged)) = selected.iter().enumerate().find_map(|(i, &next)| {
        joined
            .as_ref()
            .unwrap_or(body)
            .merge_faces(*face, next)
            .map(|b| (i, b))
    }) {
        joined = Some(merged);
        selected.remove(i);
    }
    let boundary = crate::body_ops::face_outer_polyline(joined.as_ref().unwrap_or(body), *face)
        .ok_or(MISSED)?;
    let mut result = body.clone();
    let op = if depth > 0. {
        BooleanType::Union
    } else {
        BooleanType::Difference
    };
    for profile in &state.profiles {
        let Some(g) = c.profile(*profile) else {
            return Ok(None);
        };
        let axis = g.normal.try_normalized().ok_or(MISSED)?;
        if axis.dot(normal).abs() < 1e-8 {
            return Err(MISSED);
        }
        let basis = if axis.x.abs() < 0.99 {
            Vector3::X
        } else {
            Vector3::Y
        };
        let y = axis.cross(basis).normalized();
        let x = y.cross(axis);
        let mut bounds = BoundingBox3::EMPTY;
        match &g.shape {
            ProfileShape::Polygon {
                points,
                closed: true,
            } if points.len() >= 3 => {
                for p in points {
                    bounds.expand(*p);
                }
            }
            ProfileShape::Circle { center, .. } => bounds.expand(*center),
            _ => return Ok(None),
        }
        let rotate = Matrix4::rotation(angle, axis, bounds.center());
        let place = |p: Point3| {
            let p = rotate.transform_point(p) + x * h + y * v;
            p + axis * ((plane.origin() - p).dot(normal) / axis.dot(normal))
        };
        let direction = normal * depth.signum();
        match &g.shape {
            ProfileShape::Polygon { points, .. } => {
                let mut ring = clip(points.iter().map(|p| place(*p)).collect(), &boundary);
                let winding = crate::polyhedral::newell(&ring).dot(direction);
                if ring.len() < 3 || winding.abs() < 1e-10 {
                    return Err(MISSED);
                }
                if winding < 0. {
                    ring.reverse();
                }
                let end = ring.iter().map(|p| *p + normal * depth).collect();
                let tool = crate::sections::polygon(&[ring, end], true, true)?;
                let operation = if depth > 0. {
                    crate::csg::CsgOp::Union
                } else {
                    crate::csg::CsgOp::Subtract
                };
                result = crate::csg::combine(&result, &tool, operation)?;
            }
            ProfileShape::Circle { center, radius } => {
                let a = place(*center);
                if !crate::csg::face_polygons(normal, std::slice::from_ref(&boundary))
                    .iter()
                    .any(|p| p.contains(a, 1e-7))
                {
                    return Err(MISSED);
                }
                let tool = cw_brep::TemporaryBRepManager::get()
                    .create_cylinder_or_cone(a, *radius, a + normal * depth, *radius)
                    .map_err(|_| MISSED)?;
                result = boolean(&result, &tool, op)?.ok_or(MISSED)?;
            }
            ProfileShape::Unresolved => return Ok(None),
        }
    }
    Ok(Some(BodyOutcome {
        bodies: vec![(Some(owner), result)],
        ..BodyOutcome::default()
    }))
}
