//! Develop a sketch onto a cylindrical wall in arc-length and axial coordinates.
use super::{Component, EMBOSS_NOT_PLACED, EmbossState, FeatureError};
use crate::brep_build::{arc_curve, line_curve};
use crate::extrude::ProfileShape;
use cw_brep::BRepBody;
use cw_geom::{Cylinder, Plane, Surface};
use cw_math::{BoundingBox3, Matrix4, Vector3};
use cw_topology::{EdgeId, FaceId, Topology};

const BAD: FeatureError = FeatureError::RequestFailed(EMBOSS_NOT_PLACED);

fn boundary(
    topo: &mut Topology,
    face: FaceId,
    edges: impl IntoIterator<Item = (EdgeId, bool)>,
) -> Result<(), FeatureError> {
    let l = topo.add_loop(face).map_err(|_| BAD)?;
    for (e, along) in edges {
        topo.add_coedge(e, l, along).map_err(|_| BAD)?;
    }
    Ok(())
}

pub(super) fn wrap(
    comp: &Component,
    body: &BRepBody,
    state: &EmbossState,
    cylinder: &Cylinder,
    [depth, h, v, rotation]: [f64; 4],
) -> Result<Option<BRepBody>, FeatureError> {
    let handle = state.input_faces[0];
    let face = body.face_slot(handle).ok_or(BAD)?;
    let wall = body.face(handle).ok_or(BAD)?;
    if body.is_param_reversed(handle) || wall.loops.len() != 2 {
        return Ok(None);
    }
    let (origin, axis, radius) = cylinder.get_data();
    let axis = axis.normalized();
    let raised = radius + depth;
    if raised <= 1e-8 {
        return Err(BAD);
    }
    let mut limits = Vec::new();
    for l in &wall.loops {
        let [edge] = body.topology().loop_edges(*l)[..] else {
            return Ok(None);
        };
        let p = body
            .vertex(body.edge(edge).ok_or(BAD)?.start)
            .ok_or(BAD)?
            .point;
        limits.push((p - origin).dot(axis));
    }
    limits.sort_by(f64::total_cmp);
    let mut topo = body.topology().clone();
    let fail = |_| BAD;
    for pid in &state.profiles {
        let Some(g) = comp.profile(*pid) else {
            return Ok(None);
        };
        let ProfileShape::Polygon {
            points,
            closed: true,
        } = &g.shape
        else {
            return Ok(None);
        };
        if points.len() < 3 {
            return Err(BAD);
        }
        let normal = g.normal.normalized();
        if normal.dot(axis).abs() > 1e-8 {
            return Ok(None);
        }
        let tangent = axis.cross(normal);
        let mut bounds = BoundingBox3::EMPTY;
        for p in points {
            bounds.expand(*p);
        }
        let rotate = Matrix4::rotation(rotation, normal, bounds.center());
        let x = if normal.x.abs() < 0.99 {
            Vector3::X
        } else {
            Vector3::Y
        };
        let y = normal.cross(x).normalized();
        let shift = y.cross(normal) * h + y * v;
        let mut coords: Vec<_> = points
            .iter()
            .map(|p| {
                let d = rotate.transform_point(*p) - origin + shift;
                (d.dot(tangent) / radius, d.dot(axis))
            })
            .collect();
        let n = coords.len();
        if coords
            .iter()
            .any(|(_, z)| *z <= limits[0] || *z >= limits[1])
        {
            return Err(BAD);
        }
        if (0..n)
            .map(|i| {
                let (a, b) = coords[i];
                let (c, d) = coords[(i + 1) % n];
                a * d - b * c
            })
            .sum::<f64>()
            < 0.
        {
            coords.reverse();
        }
        let radial = |t: f64| normal * t.cos() + tangent * t.sin();
        let point = |i: usize, r: f64| origin + axis * coords[i].1 + radial(coords[i].0) * r;
        let mut base = Vec::new();
        let mut top = Vec::new();
        let mut risers = Vec::new();
        let vertices: Vec<_> = (0..n)
            .map(|i| {
                [
                    topo.add_vertex(point(i, radius)),
                    topo.add_vertex(point(i, raised)),
                ]
            })
            .collect();
        for (i, pair) in vertices.iter().enumerate() {
            risers.push(
                topo.add_edge(
                    line_curve(point(i, radius), point(i, raised))?,
                    pair[0],
                    pair[1],
                )
                .map_err(fail)?,
            );
        }
        for i in 0..n {
            let j = (i + 1) % n;
            let (t, z) = coords[i];
            let dt = coords[j].0 - t;
            let dz = coords[j].1 - z;
            if dt.abs() > 1e-9 && dz.abs() > 1e-9 {
                return Ok(None);
            }
            if dt.abs() >= std::f64::consts::TAU {
                return Err(BAD);
            }
            let curve = |r| {
                if dt.abs() < 1e-9 {
                    line_curve(point(i, r), point(j, r))
                } else {
                    arc_curve(
                        origin + axis * z,
                        axis * dt.signum(),
                        point(i, r),
                        point(j, r),
                    )
                }
            };
            let lo = topo
                .add_edge(curve(radius)?, vertices[i][0], vertices[j][0])
                .map_err(fail)?;
            let hi = topo
                .add_edge(curve(raised)?, vertices[i][1], vertices[j][1])
                .map_err(fail)?;
            base.push((lo, false));
            top.push((hi, true));
            let outward = if dt.abs() < 1e-9 {
                axis.cross(radial(t)) * dz.signum()
            } else {
                -axis * dt.signum()
            };
            let side =
                Plane::create(point(i, radius), outward * depth.signum()).map_err(|_| BAD)?;
            let f = topo
                .add_face(Surface::Plane(side), wall.shell)
                .map_err(fail)?;
            boundary(
                &mut topo,
                f,
                [
                    (lo, true),
                    (risers[j], true),
                    (hi, false),
                    (risers[i], false),
                ],
            )?;
        }
        boundary(&mut topo, face, base.into_iter().rev())?;
        let mut cap = *cylinder;
        cap.set_radius(raised).map_err(|_| BAD)?;
        let f = topo
            .add_face(Surface::Cylinder(cap), wall.shell)
            .map_err(fail)?;
        boundary(&mut topo, f, top)?;
    }
    if !cw_topology::validity::check(&topo).is_empty() {
        return Err(BAD);
    }
    Ok(Some(body.with_edited_topology(topo)))
}
