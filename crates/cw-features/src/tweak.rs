//! `tweak.rs`: the face tweak shared by the direct edits that move faces
//! without changing the body's topology (offset faces, replace face, move
//! faces, draft).
//!
//! Each tweaked face takes a new surface; every edge of a tweaked face is
//! rebuilt as the intersection of its two faces' surfaces, and every vertex
//! of a tweaked face moves to where its faces' surfaces meet. The faces,
//! edges and vertices keep their identities and their order. A tweak that
//! would turn an edge round or shrink it to nothing changes the topology,
//! which this operation does not do: it fails.

use cw_brep::BRepBody;
use cw_geom::{Curve3D, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point3, Vector3};
use cw_topology::{CoEdgeOwner, EdgeId, FaceId, Topology, VertexId};

/// Why a tweak cannot be made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum TweakError {
    /// The new surfaces turn an edge round, shrink it to nothing or leave a
    /// vertex without a meeting point: the shape would change topology.
    TopologyChange,
    /// Two faces of an edge whose surfaces the kernel cannot intersect, or
    /// a face the operation cannot read.
    Unsupported,
}

/// The length below which an edge has shrunk to nothing.
const EDGE_TOL: f64 = 1e-7;

/// The faces that use an edge (topology slots), in co-edge order.
pub(crate) fn edge_faces(topo: &Topology, edge: EdgeId) -> Vec<FaceId> {
    let mut out = Vec::new();
    for c in topo.edge_coedges(edge) {
        let Some(coedge) = topo.coedge(*c) else {
            continue;
        };
        if let CoEdgeOwner::Loop(l) = coedge.owner
            && let Some(lp) = topo.loop_(l)
            && !out.contains(&lp.face)
        {
            out.push(lp.face);
        }
    }
    out
}

/// The outward normal of face `slot` at the surface point nearest `p`.
fn outward_normal(surface: &Surface, reversed: bool, p: Point3) -> Option<Vector3> {
    let n = surface.normal_at_point(p).ok()?;
    Some(if reversed { -n } else { n })
}

/// The point nearest `p` on `surface`.
fn project(surface: &Surface, p: Point3) -> Option<Point3> {
    let uv = surface.parameter_at_point(p).ok()?;
    Some(surface.evaluate(uv, 0).ok()?.point)
}

/// Where the surfaces meet nearest `start`: Newton steps on the tangent
/// planes at the nearest points, solved in the least-squares sense.
fn meeting_point(surfaces: &[&Surface], start: Point3) -> Option<Point3> {
    let mut p = start;
    for _ in 0..64 {
        // Accumulate AᵀA and Aᵀb for the planes n·x = n·q.
        let mut ata = [[0.0f64; 3]; 3];
        let mut atb = [0.0f64; 3];
        let mut worst: f64 = 0.0;
        for s in surfaces {
            let q = project(s, p)?;
            let n = s.normal_at_point(q).ok()?.normalized();
            let row = [n.x, n.y, n.z];
            let rhs = n.dot(q - Point3::ORIGIN);
            worst = worst.max((p - q).length());
            for i in 0..3 {
                for j in 0..3 {
                    ata[i][j] += row[i] * row[j];
                }
                atb[i] += row[i] * rhs;
            }
        }
        if worst <= 1e-12 {
            return Some(p);
        }
        // Directions the planes leave free keep the current position: a
        // small pull to it regularises the solve.
        let pc = [p.x, p.y, p.z];
        for i in 0..3 {
            ata[i][i] += 1e-12;
            atb[i] += 1e-12 * pc[i];
        }
        let x = solve3(ata, atb)?;
        let next = Point3::new(x[0], x[1], x[2]);
        if (next - p).length() <= 1e-13 {
            p = next;
            break;
        }
        p = next;
    }
    let off = surfaces
        .iter()
        .filter_map(|s| project(s, p).map(|q| (p - q).length()))
        .fold(0.0f64, f64::max);
    (off <= 1e-7).then_some(p)
}

/// Solves the 3 × 3 system `a x = b` (Gaussian elimination with partial
/// pivoting). `None` for a singular system.
fn solve3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let pivot = (col..3).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() < 1e-300 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..3 {
            let f = a[row][col] / a[col][col];
            for k in col..3 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; 3];
    for row in (0..3).rev() {
        let mut s = b[row];
        for k in row + 1..3 {
            s -= a[row][k] * x[k];
        }
        x[row] = s / a[row][row];
    }
    Some(x)
}

/// The curve where two surfaces meet that passes through `a` and `b`
/// (within the meeting tolerance). `None` when the kernel cannot intersect
/// the pair or no branch passes through both points.
fn meeting_curve(s1: &Surface, s2: &Surface, a: Point3, b: Point3) -> Option<Curve3D> {
    let (plane, other) = match (s1, s2) {
        (Surface::Plane(p), other) | (other, Surface::Plane(p)) => (p, other),
        _ => return None,
    };
    let hits = plane.intersect_with_surface(other).ok()?;
    let on = |c: &Curve3D, p: Point3| {
        c.parameter_at_point(p)
            .ok()
            .and_then(|t| c.evaluate(t, 0).ok())
            .is_some_and(|d| (d.point - p).length() <= 1e-6)
    };
    hits.iter()
        .filter_map(|h| match h {
            cw_geom::intersect::SurfaceIntersection::Curve(c) => Some(c.clone()),
            cw_geom::intersect::SurfaceIntersection::Point(_) => None,
        })
        .find(|c| on(c, a) && on(c, b))
}

/// Tweaks `body`: each listed face (handle) takes the listed surface; its
/// side of material stays where it was (the face's `isParamReversed` flag
/// follows the new surface's normal).
///
/// # Errors
/// As [`TweakError`].
pub(crate) fn tweak_faces(
    body: &BRepBody,
    changes: &[(FaceId, Surface)],
) -> Result<BRepBody, TweakError> {
    tweak_with_sides(body, changes, &[])
}

/// [`tweak_faces`] on a body with free edges (an open sheet): each free
/// edge of a tweaked face, listed by topology slot in `sides`, is rebuilt
/// where the face's new surface meets the edge's side surface, and its
/// vertices also lie on that side surface. A free edge without a side
/// surface cannot be rebuilt.
///
/// # Errors
/// As [`TweakError`].
pub(crate) fn tweak_with_sides(
    body: &BRepBody,
    changes: &[(FaceId, Surface)],
    sides: &[(EdgeId, Surface)],
) -> Result<BRepBody, TweakError> {
    let side_of = |e: EdgeId| sides.iter().find(|(s, _)| *s == e).map(|(_, s)| s);
    let topo = body.topology();
    let mut parts = topo.parts().clone();
    let mut changed: Vec<FaceId> = Vec::new();
    for (handle, surface) in changes {
        let slot = body.face_slot(*handle).ok_or(TweakError::Unsupported)?;
        let face = topo.face(slot).ok_or(TweakError::Unsupported)?;
        // The old outward normal at a point of the face, against the new
        // surface's normal at its nearest point.
        let probe = face_probe(body, *handle).ok_or(TweakError::Unsupported)?;
        let old_n =
            outward_normal(&face.surface, face.reversed, probe).ok_or(TweakError::Unsupported)?;
        let near = project(surface, probe).ok_or(TweakError::Unsupported)?;
        let new_n = surface
            .normal_at_point(near)
            .map_err(|_| TweakError::Unsupported)?;
        let f = &mut parts.faces[slot.index() as usize];
        f.surface = surface.clone();
        f.reversed = new_n.dot(old_n) < 0.0;
        if !changed.contains(&slot) {
            changed.push(slot);
        }
    }
    let surface_of = |slot: FaceId| &parts.faces[slot.index() as usize].surface;

    // The edges and vertices the tweak moves.
    let mut edges: Vec<EdgeId> = Vec::new();
    for (i, _) in topo.parts().edges.iter().enumerate() {
        let e = EdgeId::new(i as u32);
        if edge_faces(topo, e).iter().any(|f| changed.contains(f)) {
            edges.push(e);
        }
    }
    let mut vertices: Vec<VertexId> = Vec::new();
    for e in &edges {
        let edge = topo.edge(*e).ok_or(TweakError::Unsupported)?;
        for v in [edge.start, edge.end] {
            if !vertices.contains(&v) {
                vertices.push(v);
            }
        }
    }

    // Each moved vertex goes where its faces' surfaces meet.
    let mut moved: Vec<(VertexId, Point3)> = Vec::new();
    for v in &vertices {
        let old = topo.vertex(*v).ok_or(TweakError::Unsupported)?.point;
        let mut faces: Vec<FaceId> = Vec::new();
        let mut side_surfaces: Vec<&Surface> = Vec::new();
        for e in topo.vertex_edges(*v) {
            for f in edge_faces(topo, e) {
                if !faces.contains(&f) {
                    faces.push(f);
                }
            }
            if let Some(s) = side_of(e) {
                side_surfaces.push(s);
            }
        }
        let mut surfaces: Vec<&Surface> = faces.iter().map(|f| surface_of(*f)).collect();
        surfaces.extend(side_surfaces);
        let p = meeting_point(&surfaces, old).ok_or(TweakError::TopologyChange)?;
        moved.push((*v, p));
    }
    let position = |v: VertexId| -> Option<Point3> {
        moved
            .iter()
            .find(|(m, _)| *m == v)
            .map(|(_, p)| *p)
            .or_else(|| topo.vertex(v).map(|x| x.point))
    };

    // Every edge at a moved vertex is rebuilt: an edge of a tweaked face
    // runs along its faces' new meeting curve, any other keeps its curve
    // between its moved ends.
    for v in &vertices {
        for e in topo.vertex_edges(*v) {
            if !edges.contains(&e) {
                edges.push(e);
            }
        }
    }
    let mut rebuilt: Vec<(EdgeId, Curve3D, bool, Option<cw_math::Interval>)> = Vec::new();
    for e in &edges {
        let edge = topo.edge(*e).ok_or(TweakError::Unsupported)?;
        let faces = edge_faces(topo, *e);
        let (a, b) = (
            position(edge.start).ok_or(TweakError::Unsupported)?,
            position(edge.end).ok_or(TweakError::Unsupported)?,
        );
        let old_a = topo
            .vertex(edge.start)
            .ok_or(TweakError::Unsupported)?
            .point;
        let old_b = topo.vertex(edge.end).ok_or(TweakError::Unsupported)?.point;
        let closed = edge.start == edge.end;
        if !closed {
            let chord = b - a;
            if chord.length() <= EDGE_TOL || chord.dot(old_b - old_a) <= 0.0 {
                return Err(TweakError::TopologyChange);
            }
        }
        let curve = if faces.iter().any(|f| changed.contains(f)) {
            let (s1, s2) = match (&faces[..], side_of(*e)) {
                ([f1, f2], _) => (surface_of(*f1), surface_of(*f2)),
                ([f1], Some(side)) => (surface_of(*f1), side),
                _ => return Err(TweakError::Unsupported),
            };
            meeting_curve(s1, s2, a, b).ok_or(TweakError::Unsupported)?
        } else {
            edge.curve.clone().ok_or(TweakError::Unsupported)?
        };
        if let Curve3D::InfiniteLine(_) | Curve3D::Line(_) = curve {
            if closed {
                return Err(TweakError::TopologyChange);
            }
            let line = crate::brep_build::line_curve(a, b).map_err(|_| TweakError::Unsupported)?;
            rebuilt.push((*e, line, false, None));
            continue;
        }
        // A curved edge keeps the sense it had: its tangent at the start
        // points the way the old edge's did.
        let old_curve = edge.curve.as_ref().ok_or(TweakError::Unsupported)?;
        let old_t = old_curve
            .parameter_at_point(old_a)
            .ok()
            .and_then(|t| old_curve.evaluate(t, 1).ok())
            .map(|d| d.d1)
            .ok_or(TweakError::Unsupported)?;
        let old_dir = if edge.reversed { -old_t } else { old_t };
        // A closed circle starts at its vertex and runs the old way.
        if let (true, Curve3D::Circle(c)) = (closed, &curve) {
            let n = c.normal();
            let axis = if n.cross(a - c.center()).dot(old_dir) < 0.0 {
                -n
            } else {
                n
            };
            let full = crate::brep_build::arc_curve_full(c.center(), axis, a)
                .map_err(|_| TweakError::Unsupported)?;
            rebuilt.push((*e, full, false, None));
            continue;
        }
        let ta = curve
            .parameter_at_point(a)
            .map_err(|_| TweakError::Unsupported)?;
        let tb = curve
            .parameter_at_point(b)
            .map_err(|_| TweakError::Unsupported)?;
        let tangent = curve
            .evaluate(ta, 1)
            .ok()
            .map(|d| d.d1)
            .ok_or(TweakError::Unsupported)?;
        let reversed = tangent.dot(old_dir) < 0.0;
        let range = curve.parameter_range();
        let interval = if closed {
            None
        } else {
            let (lo, hi) = if reversed { (tb, ta) } else { (ta, tb) };
            let hi = if hi <= lo {
                match curve.period() {
                    Some(p) => hi + p,
                    None => return Err(TweakError::TopologyChange),
                }
            } else {
                hi
            };
            if (range.start - lo).abs() <= 1e-12 && (range.end - hi).abs() <= 1e-12 {
                None
            } else {
                Some(cw_math::Interval::new(lo, hi))
            }
        };
        rebuilt.push((*e, curve, reversed, interval));
    }

    for (v, p) in &moved {
        parts.vertices[v.index() as usize].point = *p;
    }
    for (e, curve, reversed, range) in rebuilt {
        let edge = &mut parts.edges[e.index() as usize];
        edge.curve = Some(curve);
        edge.reversed = reversed;
        edge.range = range;
    }
    // The faces whose boundary moved map their edges afresh.
    let mut touched: Vec<FaceId> = Vec::new();
    for e in &edges {
        for f in edge_faces(topo, *e) {
            if !touched.contains(&f) {
                touched.push(f);
            }
        }
    }
    for coedge in &mut parts.coedges {
        if let CoEdgeOwner::Loop(l) = coedge.owner
            && let Some(lp) = parts.loops.get(l.index() as usize)
            && touched.contains(&lp.face)
        {
            coedge.pcurve = None;
        }
    }
    let out = body.with_edited_topology(Topology::from_parts(parts));
    if crate::body_ops::is_solid_body(body) {
        let m = crate::body_ops::measure(&out).map_err(|_| TweakError::TopologyChange)?;
        if m.volume <= 0.0 {
            return Err(TweakError::TopologyChange);
        }
    }
    Ok(out)
}

/// A point inside face `face` (handle): the middle of its parameter range
/// when that lies on the face, else its first vertex.
pub(crate) fn face_probe(body: &BRepBody, face: FaceId) -> Option<Point3> {
    let outline = crate::body_ops::face_outer_polyline(body, face)?;
    let (_, mean) = crate::body_ops::newell(&outline);
    let slot = body.face_slot(face)?;
    let surface = &body.topology().face(slot)?.surface;
    project(surface, mean)
}

/// The surface `distance` from `surface` along its own normal: the exact
/// offset of a plane, cylinder, cone, sphere or torus. `None` for a
/// surface whose offset is not of its own kind (an elliptical cylinder or
/// cone, a NURBS surface), or an offset that passes through the surface's
/// axis or centre.
pub(crate) fn offset_surface(surface: &Surface, distance: f64) -> Option<Surface> {
    // Whether the surface normal points away from the axis or centre, read
    // at the middle of the surface's parameter range.
    let outward = |away: &dyn Fn(Point3) -> Vector3| -> Option<f64> {
        let (u, v) = (surface.u_range(), surface.v_range());
        let mid = |r: cw_math::Interval| {
            if r.is_bounded() {
                0.5 * (r.start + r.end)
            } else {
                0.0
            }
        };
        let uv = cw_math::Point2::new(mid(u), mid(v));
        let p = surface.evaluate(uv, 0).ok()?.point;
        let n = surface.normal_at_parameter(uv).ok()?;
        Some(if n.dot(away(p)) >= 0.0 { 1.0 } else { -1.0 })
    };
    let radial = |origin: Point3, axis: Vector3| {
        move |p: Point3| {
            let a = axis.normalized();
            let w = p - origin;
            w - a * w.dot(a)
        }
    };
    let positive = |r: f64| (r > 1e-12).then_some(r);
    Some(match surface {
        Surface::Plane(p) => {
            let mut out = *p;
            out.set_origin(p.origin() + p.normal().normalized() * distance)
                .ok()?;
            Surface::Plane(out)
        }
        Surface::Cylinder(c) => {
            let s = outward(&radial(c.origin(), c.axis()))?;
            let mut out = *c;
            out.set_radius(positive(c.radius() + s * distance)?).ok()?;
            Surface::Cylinder(out)
        }
        Surface::Cone(c) => {
            let s = outward(&radial(c.origin(), c.axis()))?;
            let mut out = *c;
            let r = c.radius() + s * distance / c.half_angle().cos();
            out.set_radius(positive(r)?).ok()?;
            Surface::Cone(out)
        }
        Surface::Sphere(sp) => {
            let centre = sp.origin();
            let s = outward(&|p: Point3| p - centre)?;
            let mut out = *sp;
            out.set_radius(positive(sp.radius() + s * distance)?).ok()?;
            Surface::Sphere(out)
        }
        Surface::Torus(t) => {
            let (o, a, major) = (t.origin(), t.axis().normalized(), t.major_radius());
            let tube = move |p: Point3| {
                let w = p - o;
                let r = w - a * w.dot(a);
                let ring = if r.length() > 1e-12 {
                    o + r.normalized() * major
                } else {
                    o
                };
                p - ring
            };
            let s = outward(&tube)?;
            let mut out = *t;
            out.set_minor_radius(positive(t.minor_radius() + s * distance)?)
                .ok()?;
            Surface::Torus(out)
        }
        _ => return None,
    })
}
