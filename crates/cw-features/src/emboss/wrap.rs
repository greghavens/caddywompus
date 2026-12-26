//! Develop a sketch onto a cylindrical wall in arc-length and axial coordinates.
use super::{Component, EMBOSS_NOT_PLACED, EmbossState, FeatureError};
use crate::brep_build::{arc_curve, line_curve};
use crate::extrude::ProfileShape;
use cw_brep::BRepBody;
use cw_geom::{Curve3D, Cylinder, Plane, Surface};
use cw_math::{BoundingBox3, Matrix4, Point3, Vector3};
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

/// Rulings join matching angular parameters on the two cylinders.
/// Subdivide long edges so each polynomial spans at most a quarter turn.
fn helical_wall(
    origin: Point3,
    axis: Vector3,
    radial: impl Fn(f64) -> Vector3,
    [t, z, dt, dz]: [f64; 4],
    radii: [f64; 2],
) -> Result<(Curve3D, Curve3D, Surface), FeatureError> {
    const DEG: usize = 12;
    let count = (dt.abs() / std::f64::consts::FRAC_PI_2).ceil() as usize;
    let mut knots = vec![0.; DEG + 1];
    let mut rails = [Vec::new(), Vec::new()];
    for span in 0..count {
        if span > 0 {
            knots.extend([span as f64 / count as f64; DEG]);
        }
        let angle = dt / count as f64;
        let start = t + span as f64 * angle;
        let mut directions =
            crate::sections::angular_controls(radial(start + angle * 0.5), axis, angle);
        directions[0] = radial(start);
        directions[DEG] = radial(start + angle);
        for (i, d) in directions
            .into_iter()
            .enumerate()
            .skip(usize::from(span > 0))
        {
            let f = (span * DEG + i) as f64 / (count * DEG) as f64;
            let p = origin + axis * (z + dz * f);
            for (rail, r) in rails.iter_mut().zip(radii) {
                rail.push(p + d * r);
            }
        }
    }
    knots.extend([1.; DEG + 1]);
    ruled_wall(&rails, DEG, &knots)
}

fn ruled_wall(
    rails: &[Vec<Point3>; 2],
    degree: usize,
    knots: &[f64],
) -> Result<(Curve3D, Curve3D, Surface), FeatureError> {
    use cw_nurbs::{NurbsCurve3, NurbsSurface, NurbsSurfaceProperties as Props};
    let curve = |p: &[Point3]| {
        NurbsCurve3::create_non_rational(p, degree, knots, false)
            .map(Curve3D::Nurbs)
            .map_err(|_| BAD)
    };
    let controls: Vec<_> = rails[0]
        .iter()
        .zip(&rails[1])
        .flat_map(|(a, b)| [*a, *b])
        .collect();
    let surface = NurbsSurface::create(
        degree,
        1,
        rails[0].len(),
        2,
        &controls,
        knots,
        &[0., 0., 1., 1.],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .map_err(|_| BAD)?;
    Ok((
        curve(&rails[0])?,
        curve(&rails[1])?,
        Surface::Nurbs(surface),
    ))
}

/// Quintic Hermite spans match position and both derivatives at every
/// join. Use one closed edge on each cylinder and a single radial seam.
fn circular_wall(
    origin: Point3,
    axis: Vector3,
    radial: impl Fn(f64) -> Vector3,
    [t, z, size]: [f64; 3],
    radii: [f64; 2],
) -> Result<(Curve3D, Curve3D, Surface), FeatureError> {
    const COUNT: usize = 48;
    let step = std::f64::consts::TAU / COUNT as f64;
    let ratio = size / radii[0];
    let mut knots = vec![0.; 6];
    let mut rails = [Vec::new(), Vec::new()];
    for i in 0..=COUNT {
        if i != 0 && i != COUNT {
            knots.extend([i as f64 / COUNT as f64; 5]);
        }
        let (s, c) = ((i % COUNT) as f64 * step).sin_cos();
        let d = radial(t + ratio * c);
        let tangent = axis.cross(d);
        for (rail, r) in rails.iter_mut().zip(radii) {
            let point = origin + axis * (z + size * s) + d * r;
            let velocity = (axis * (size * c) - tangent * (r * ratio * s)) * step;
            let acceleration =
                (-axis * (size * s) - tangent * (r * ratio * c) - d * (r * ratio * ratio * s * s))
                    * (step * step);
            if i > 0 {
                rail.push(point - velocity * 0.4 + acceleration * 0.05);
                rail.push(point - velocity * 0.2);
            }
            rail.push(point);
            if i < COUNT {
                rail.push(point + velocity * 0.2);
                rail.push(point + velocity * 0.4 + acceleration * 0.05);
            }
        }
    }
    knots.extend([1.; 6]);
    ruled_wall(&rails, 5, &knots)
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
        let normal = g.normal.normalized();
        if normal.dot(axis).abs() > 1e-8 {
            return Ok(None);
        }
        let tangent = axis.cross(normal);
        let x = if normal.x.abs() < 0.99 {
            Vector3::X
        } else {
            Vector3::Y
        };
        let y = normal.cross(x).normalized();
        let shift = y.cross(normal) * h + y * v;
        let radial = |t: f64| normal * t.cos() + tangent * t.sin();
        if let ProfileShape::Circle {
            center,
            radius: size,
        } = g.shape
        {
            let offset = center - origin + shift;
            let z = offset.dot(axis);
            let t = offset.dot(tangent) / radius;
            if size <= 0.
                || size >= radius * std::f64::consts::PI
                || z - size <= limits[0]
                || z + size >= limits[1]
            {
                return Err(BAD);
            }
            let (lo, hi, side) =
                circular_wall(origin, axis, radial, [t, z, size], [radius, raised])?;
            let point = |r: f64| origin + axis * z + radial(t + size / radius) * r;
            let a = topo.add_vertex(point(radius));
            let b = topo.add_vertex(point(raised));
            let low = topo.add_edge(lo, a, a).map_err(fail)?;
            let high = topo.add_edge(hi, b, b).map_err(fail)?;
            let seam = topo
                .add_edge(line_curve(point(radius), point(raised))?, a, b)
                .map_err(fail)?;
            let f = topo.add_face(side, wall.shell).map_err(fail)?;
            boundary(
                &mut topo,
                f,
                [(low, true), (seam, true), (high, false), (seam, false)],
            )?;
            boundary(&mut topo, face, [(low, false)])?;
            let mut cap = *cylinder;
            cap.set_radius(raised).map_err(|_| BAD)?;
            let f = topo
                .add_face(Surface::Cylinder(cap), wall.shell)
                .map_err(fail)?;
            boundary(&mut topo, f, [(high, true)])?;
            continue;
        }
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
        let mut bounds = BoundingBox3::EMPTY;
        for p in points {
            bounds.expand(*p);
        }
        let rotate = Matrix4::rotation(rotation, normal, bounds.center());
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
            let (low, high, side) = if dt.abs() >= 1e-9 && dz.abs() >= 1e-9 {
                helical_wall(origin, axis, radial, [t, z, dt, dz], [radius, raised])?
            } else {
                let outward = if dt.abs() < 1e-9 {
                    axis.cross(radial(t)) * dz.signum()
                } else {
                    -axis * dt.signum()
                };
                let side =
                    Plane::create(point(i, radius), outward * depth.signum()).map_err(|_| BAD)?;
                (curve(radius)?, curve(raised)?, Surface::Plane(side))
            };
            let lo = topo
                .add_edge(low, vertices[i][0], vertices[j][0])
                .map_err(fail)?;
            let hi = topo
                .add_edge(high, vertices[i][1], vertices[j][1])
                .map_err(fail)?;
            base.push((lo, false));
            top.push((hi, true));
            let f = topo.add_face(side, wall.shell).map_err(fail)?;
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
