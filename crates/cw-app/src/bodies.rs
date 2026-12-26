//! The display meshes of a design's solid bodies: each face cut into triangles, each edge
//! into a polyline, and the face under a view ray.
//!
//! Planar faces are triangulated in their plane with their holes; a cylinder face closed
//! by two circles becomes a strip between them; any other face is triangulated in the
//! surface's parameter space and mapped back onto the surface.

use cw_brep::BRepBody;
use cw_geom::{Curve3D, Surface};
use cw_math::{CurveEvaluator, Point3, SurfaceEvaluator, Vector3};
use cw_topology::{FaceId, Topology};

/// Segments of a full circle.
const CIRCLE_SEGMENTS: usize = 48;

/// One face's triangles.
#[derive(Clone, Debug)]
pub struct FaceMesh {
    /// The body's index in the design's build order.
    pub body: usize,
    /// The face's index in the body's face list.
    pub face: usize,
    /// The triangles.
    pub triangles: Vec<[Point3; 3]>,
    /// The face's plane (origin and outward normal) when it is planar.
    pub plane: Option<(Point3, Vector3)>,
}

/// The display meshes of a set of bodies.
#[derive(Clone, Debug, Default)]
pub struct BodyMeshes {
    /// Every face, body by body.
    pub faces: Vec<FaceMesh>,
    /// The edge polylines.
    pub edges: Vec<Vec<Point3>>,
    /// The body index of each edge polyline.
    pub edge_bodies: Vec<usize>,
    /// The index of each edge polyline in its body's edge list.
    pub edge_ids: Vec<usize>,
    /// The body vertices.
    pub vertices: Vec<Point3>,
    /// The body index of each vertex.
    pub vertex_bodies: Vec<usize>,
    /// The index of each vertex in its body's vertex list.
    pub vertex_ids: Vec<usize>,
}

/// `m` (row-major 4x4, translation in the last column) applied to a point.
fn place_point(m: &[f64; 16], p: Point3) -> Point3 {
    Point3::new(
        m[0] * p.x + m[1] * p.y + m[2] * p.z + m[3],
        m[4] * p.x + m[5] * p.y + m[6] * p.z + m[7],
        m[8] * p.x + m[9] * p.y + m[10] * p.z + m[11],
    )
}

/// `m` applied to a direction.
fn place_vector(m: &[f64; 16], v: Vector3) -> Vector3 {
    Vector3::new(
        m[0] * v.x + m[1] * v.y + m[2] * v.z,
        m[4] * v.x + m[5] * v.y + m[6] * v.z,
        m[8] * v.x + m[9] * v.y + m[10] * v.z,
    )
}

impl BodyMeshes {
    /// Meshes the bodies.
    #[must_use]
    pub fn build(bodies: &[BRepBody]) -> Self {
        let mut out = Self::default();
        for (b, body) in bodies.iter().enumerate() {
            let topo = body.topology();
            for (f, face) in body.faces().into_iter().enumerate() {
                let reversed = body.is_param_reversed(face);
                if let Some(mesh) = face_mesh(topo, face, reversed) {
                    out.faces.push(FaceMesh {
                        body: b,
                        face: f,
                        triangles: mesh.0,
                        plane: mesh.1,
                    });
                }
            }
            for (n, e) in body.edges().into_iter().enumerate() {
                // A degenerate edge (no curve) has nothing to draw.
                if let Some(edge) = topo.edge(e)
                    && let Some(curve) = &edge.curve
                {
                    let (Some(a), Some(z)) = (topo.vertex(edge.start), topo.vertex(edge.end))
                    else {
                        continue;
                    };
                    out.edges.push(sample_curve(curve, a.point, z.point));
                    out.edge_bodies.push(b);
                    out.edge_ids.push(n);
                }
            }
            for (n, v) in body.vertices().into_iter().enumerate() {
                if let Some(v) = topo.vertex(v) {
                    out.vertices.push(v.point);
                    out.vertex_bodies.push(b);
                    out.vertex_ids.push(n);
                }
            }
        }
        out
    }

    /// The meshes placed in the design: body `i` drawn once at each placement of
    /// `placements[i]` (none: not drawn; a body past the list: drawn where it is).
    #[must_use]
    pub fn placed(&self, placements: &[Vec<[f64; 16]>]) -> Self {
        let identity = [vec![[
            1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        ]]];
        let of = |b: usize| placements.get(b).unwrap_or(&identity[0]);
        let mut out = Self::default();
        for face in &self.faces {
            for m in of(face.body) {
                out.faces.push(FaceMesh {
                    body: face.body,
                    face: face.face,
                    triangles: face
                        .triangles
                        .iter()
                        .map(|t| t.map(|p| place_point(m, p)))
                        .collect(),
                    plane: face.plane.map(|(o, n)| {
                        (
                            place_point(m, o),
                            place_vector(m, n).try_normalized().unwrap_or(n),
                        )
                    }),
                });
            }
        }
        for ((edge, b), n) in self.edges.iter().zip(&self.edge_bodies).zip(&self.edge_ids) {
            for m in of(*b) {
                out.edges
                    .push(edge.iter().map(|p| place_point(m, *p)).collect());
                out.edge_bodies.push(*b);
                out.edge_ids.push(*n);
            }
        }
        for ((p, b), n) in self
            .vertices
            .iter()
            .zip(&self.vertex_bodies)
            .zip(&self.vertex_ids)
        {
            for m in of(*b) {
                out.vertices.push(place_point(m, *p));
                out.vertex_bodies.push(*b);
                out.vertex_ids.push(*n);
            }
        }
        out
    }

    /// The face nearest the eye along a ray, with the hit point.
    #[must_use]
    pub fn pick(&self, origin: Point3, direction: Vector3) -> Option<(&FaceMesh, Point3)> {
        let mut best: Option<(&FaceMesh, f64)> = None;
        for face in &self.faces {
            for t in &face.triangles {
                if let Some(d) = ray_triangle(origin, direction, t)
                    && best.is_none_or(|(_, b)| d < b)
                {
                    best = Some((face, d));
                }
            }
        }
        best.map(|(f, d)| (f, origin + direction * d))
    }
}

/// The triangles of a face and its plane when planar.
type Mesh = (Vec<[Point3; 3]>, Option<(Point3, Vector3)>);

/// The triangles of a face, each wound so its normal points out of the material (the
/// surface normal, against it for a reversed face).
fn face_mesh(topo: &Topology, face: FaceId, reversed: bool) -> Option<Mesh> {
    let (mut tris, plane) = face_mesh_unoriented(topo, face, reversed)?;
    let surface = &topo.face(face)?.surface;
    for t in &mut tris {
        let centre = Point3::new(
            (t[0].x + t[1].x + t[2].x) / 3.0,
            (t[0].y + t[1].y + t[2].y) / 3.0,
            (t[0].z + t[1].z + t[2].z) / 3.0,
        );
        let outward = match plane {
            Some((_, n)) => Some(n),
            None => surface
                .normal_at_point(centre)
                .ok()
                .map(|n| if reversed { n * -1.0 } else { n }),
        };
        let normal = (t[1] - t[0]).cross(t[2] - t[0]);
        if outward.is_some_and(|n| normal.dot(n) < 0.0) {
            t.swap(1, 2);
        }
    }
    Some((tris, plane))
}

fn face_mesh_unoriented(topo: &Topology, face: FaceId, reversed: bool) -> Option<Mesh> {
    let f = topo.face(face)?;
    let loops: Vec<Vec<Point3>> = f
        .loops
        .iter()
        .filter_map(|l| loop_points(topo, *l))
        .filter(|l| l.len() >= 2)
        .collect();
    match &f.surface {
        Surface::Plane(plane) => {
            let n = if reversed {
                plane.normal() * -1.0
            } else {
                plane.normal()
            };
            let o = plane.origin();
            let u = plane.u_direction();
            let v = n.cross(u);
            let flat: Vec<Vec<[f64; 2]>> = loops
                .iter()
                .map(|l| {
                    l.iter()
                        .map(|p| {
                            let d = *p - o;
                            [d.dot(u), d.dot(v)]
                        })
                        .collect()
                })
                .collect();
            let tris = triangulate(&flat)?;
            let all: Vec<Point3> = loops.iter().flatten().copied().collect();
            Some((
                tris.into_iter()
                    .map(|[a, b, c]| [all[a], all[b], all[c]])
                    .collect(),
                Some((o, n)),
            ))
        }
        Surface::Cylinder(cylinder) => {
            let (origin, axis, radius) = cylinder.get_data();
            let axis = axis.try_normalized()?;
            // The common hole or boss side: two closed circles.
            // Each loop is a circle: all its points at one height along the axis (its
            // closing point is left out, so a loop is never closed as a polyline).
            let flat = |l: &[Point3]| {
                let hs: Vec<f64> = l.iter().map(|p| (*p - origin).dot(axis)).collect();
                let (lo, hi) = hs
                    .iter()
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), h| {
                        (a.min(*h), b.max(*h))
                    });
                l.len() >= 3 && hi - lo < 1e-6
            };
            if loops.len() == 2 && loops.iter().all(|l| flat(l)) {
                let ring = |l: &[Point3]| -> Option<(f64, Vector3)> {
                    let c = l
                        .iter()
                        .fold(Vector3::ZERO, |s, p| s + (*p - Point3::ORIGIN))
                        * (1.0 / l.len() as f64);
                    let h = (Point3::ORIGIN + c - origin).dot(axis);
                    Some((h, c))
                };
                let (h0, _) = ring(&loops[0])?;
                let (h1, _) = ring(&loops[1])?;
                let r = axis.arbitrary_perpendicular().try_normalized()?;
                let s = axis.cross(r);
                let at = |k: usize, h: f64| {
                    let a = std::f64::consts::TAU * k as f64 / CIRCLE_SEGMENTS as f64;
                    origin + axis * h + (r * a.cos() + s * a.sin()) * radius
                };
                let mut tris = Vec::with_capacity(CIRCLE_SEGMENTS * 2);
                for k in 0..CIRCLE_SEGMENTS {
                    let (a, b) = (at(k, h0), at(k + 1, h0));
                    let (c, d) = (at(k + 1, h1), at(k, h1));
                    tris.push([a, b, c]);
                    tris.push([a, c, d]);
                }
                return Some((tris, None));
            }
            param_mesh(&f.surface, &loops)
        }
        other => param_mesh(other, &loops),
    }
}

/// Segments of each direction of a face with no boundary (a whole sphere or torus).
const CLOSED_SEGMENTS: usize = 32;

/// Triangulates a face in its surface's parameter space; a face with no boundary covers
/// the surface's whole parameter range.
fn param_mesh(surface: &Surface, loops: &[Vec<Point3>]) -> Option<Mesh> {
    if loops.is_empty() {
        let (u, v) = (surface.u_range(), surface.v_range());
        if !(u.start.is_finite() && u.end.is_finite() && v.start.is_finite() && v.end.is_finite()) {
            return None;
        }
        let n = CLOSED_SEGMENTS;
        let at = |i: usize, j: usize| {
            surface
                .point_at(cw_math::Point2::new(
                    u.start + (u.end - u.start) * i as f64 / n as f64,
                    v.start + (v.end - v.start) * j as f64 / n as f64,
                ))
                .ok()
        };
        let mut out = Vec::with_capacity(n * n * 2);
        for i in 0..n {
            for j in 0..n {
                let (a, b, c, d) = (at(i, j)?, at(i + 1, j)?, at(i + 1, j + 1)?, at(i, j + 1)?);
                out.push([a, b, c]);
                out.push([a, c, d]);
            }
        }
        return Some((out, None));
    }
    let uv: Vec<Vec<[f64; 2]>> = loops
        .iter()
        .map(|l| {
            l.iter()
                .filter_map(|p| surface.parameter_at_point(*p).ok())
                .map(|q| [q.x, q.y])
                .collect()
        })
        .collect();
    let tris = triangulate(&uv)?;
    let all: Vec<[f64; 2]> = uv.into_iter().flatten().collect();
    let at = |k: usize| -> Option<Point3> {
        let q = all.get(k)?;
        surface.point_at(cw_math::Point2::new(q[0], q[1])).ok()
    };
    let mut out = Vec::with_capacity(tris.len());
    for [a, b, c] in tris {
        out.push([at(a)?, at(b)?, at(c)?]);
    }
    Some((out, None))
}

/// Ear-clips an outer polygon with holes (2D); vertex indexes run over the loops in order.
fn triangulate(loops: &[Vec<[f64; 2]>]) -> Option<Vec<[usize; 3]>> {
    let mut coords = Vec::new();
    let mut holes = Vec::new();
    for (i, l) in loops.iter().enumerate() {
        if i > 0 {
            holes.push(coords.len() / 2);
        }
        for p in l {
            coords.push(p[0]);
            coords.push(p[1]);
        }
    }
    let idx = earcutr::earcut(&coords, &holes, 2).ok()?;
    Some(idx.as_chunks::<3>().0.to_vec())
}

/// The points of a loop in order (the closing point left out).
fn loop_points(topo: &Topology, id: cw_topology::LoopId) -> Option<Vec<Point3>> {
    let lp = topo.loop_(id)?;
    let mut out = Vec::new();
    for c in &lp.coedges {
        let co = topo.coedge(*c)?;
        let edge = topo.edge(co.edge)?;
        let (a, z) = (topo.vertex(edge.start)?.point, topo.vertex(edge.end)?.point);
        // A degenerate edge (no curve) contributes its one point.
        let mut pts = edge
            .curve
            .as_ref()
            .map_or_else(|| vec![a], |curve| sample_curve(curve, a, z));
        if !co.forward {
            pts.reverse();
        }
        // Each edge's last point is the next one's first.
        pts.pop();
        out.extend(pts);
    }
    Some(out)
}

/// Points along an edge curve from `a` to `z` (a closed curve when they coincide).
fn sample_curve(curve: &Curve3D, a: Point3, z: Point3) -> Vec<Point3> {
    if let Curve3D::Line(_) = curve {
        return vec![a, z];
    }
    let (Ok(t0), Ok(mut t1)) = (curve.parameter_at_point(a), curve.parameter_at_point(z)) else {
        return vec![a, z];
    };
    if let Some(period) = curve.period() {
        if (a - z).length() < 1e-9 {
            t1 = t0 + period;
        } else if t1 < t0 {
            t1 += period;
        }
    }
    let span = (t1 - t0).abs();
    let full = curve.period().unwrap_or(std::f64::consts::TAU);
    let n = ((CIRCLE_SEGMENTS as f64 * span / full).ceil() as usize).clamp(2, 4 * CIRCLE_SEGMENTS);
    let mut out: Vec<Point3> = (0..=n)
        .filter_map(|k| curve.point_at(t0 + (t1 - t0) * k as f64 / n as f64).ok())
        .collect();
    if out.len() < 2 {
        out = vec![a, z];
    }
    out
}

/// The ray parameter of a ray–triangle hit (Möller–Trumbore), front or back.
fn ray_triangle(o: Point3, d: Vector3, t: &[Point3; 3]) -> Option<f64> {
    let (e1, e2) = (t[1] - t[0], t[2] - t[0]);
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-14 {
        return None;
    }
    let inv = 1.0 / det;
    let s = o - t[0];
    let u = s.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = d.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let dist = e2.dot(q) * inv;
    (dist > 0.0).then_some(dist)
}

/// The blend input of edge `edge` (its index in the body's edge list): a straight edge
/// between two planar faces, with each face's outward normal and a point inside it
/// beside the edge. `None` for any other edge.
#[must_use]
pub fn blend_edge(body: &BRepBody, edge: usize) -> Option<cw_design::geometry::BlendEdge> {
    let topo = body.topology();
    let id = *body.edges().get(edge)?;
    let e = topo.edge(id)?;
    if !matches!(e.curve, Some(Curve3D::Line(_))) {
        return None;
    }
    let (a, z) = (topo.vertex(e.start)?.point, topo.vertex(e.end)?.point);
    let along = z - a;
    let length = along.length();
    if length <= 1e-12 {
        return None;
    }
    let dir = along * (1.0 / length);
    let mid = a + along * 0.5;
    let faces = topo.edge_faces(id);
    let [f1, f2] = faces.as_slice() else {
        return None;
    };
    let side = |face: FaceId| -> Option<([f64; 3], [f64; 3])> {
        let (tris, plane) = face_mesh(topo, face, body.is_param_reversed(face))?;
        let (_, n) = plane?;
        let across = dir.cross(n);
        let step = length.min(1.0) * 1e-3;
        for sign in [1.0, -1.0] {
            let p = mid + across * (sign * step);
            if tris.iter().any(|t| in_triangle(p, t, n)) {
                return Some(([n.x, n.y, n.z], [p.x, p.y, p.z]));
            }
        }
        None
    };
    let (n1, p1) = side(*f1)?;
    let (n2, p2) = side(*f2)?;
    Some(cw_design::geometry::BlendEdge {
        start: [a.x, a.y, a.z],
        end: [z.x, z.y, z.z],
        normals: [n1, n2],
        inside: [p1, p2],
    })
}

/// Whether `p`, on the plane of a triangle with normal `n`, lies inside it.
fn in_triangle(p: Point3, t: &[Point3; 3], n: Vector3) -> bool {
    let s = |a: Point3, b: Point3| (b - a).cross(p - a).dot(n);
    let (x, y, z) = (s(t[0], t[1]), s(t[1], t[2]), s(t[2], t[0]));
    (x >= 0.0 && y >= 0.0 && z >= 0.0) || (x <= 0.0 && y <= 0.0 && z <= 0.0)
}

/// The centres of a face's display triangles (cm), for a point on the face and its
/// centroid.
#[must_use]
pub fn face_points(body: &BRepBody, face: FaceId) -> Vec<[f64; 3]> {
    face_mesh(body.topology(), face, body.is_param_reversed(face))
        .map(|(tris, _)| {
            tris.iter()
                .map(|t| {
                    let c = |k: fn(&Point3) -> f64| (k(&t[0]) + k(&t[1]) + k(&t[2])) / 3.0;
                    [c(|p| p.x), c(|p| p.y), c(|p| p.z)]
                })
                .collect()
        })
        .unwrap_or_default()
}

/// The points of each edge round face `face` (by its index in the body's faces) of body
/// `body`, one run per edge.
#[must_use]
pub fn face_edge_runs(bodies: &[BRepBody], body: usize, face: usize) -> Vec<Vec<[f64; 3]>> {
    let Some(b) = bodies.get(body) else {
        return Vec::new();
    };
    let topo = b.topology();
    let Some(f) = b.faces().get(face).and_then(|id| topo.face(*id)) else {
        return Vec::new();
    };
    let mut runs = Vec::new();
    for l in &f.loops {
        let Some(lp) = topo.loop_(*l) else {
            continue;
        };
        for c in &lp.coedges {
            let Some(edge) = topo.coedge(*c).and_then(|co| topo.edge(co.edge)) else {
                continue;
            };
            let (Some(a), Some(z)) = (topo.vertex(edge.start), topo.vertex(edge.end)) else {
                continue;
            };
            let Some(curve) = &edge.curve else {
                continue;
            };
            runs.push(
                sample_curve(curve, a.point, z.point)
                    .into_iter()
                    .map(|p| [p.x, p.y, p.z])
                    .collect(),
            );
        }
    }
    runs
}
