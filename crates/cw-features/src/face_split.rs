//! `face_split.rs`: splitting one face of a body where a surface crosses it,
//! shared by the split face compute and the two-sided drafts.
//!
//! The cut surface meets the face's surface along one or more curves. Every
//! boundary edge the surface crosses is split at the crossing (in every face
//! that uses it), and each stretch of a meeting curve between two crossings
//! whose middle lies inside the face (and inside the bounding face, for a
//! cut that is not extended) becomes a new edge. A cut edge that joins two
//! points of one loop divides the face in two: the piece behind the cut
//! surface (against its normal) keeps the face, the piece in front becomes a
//! new face on the same surface. A cut that joins two loops merges them, and
//! a closed meeting curve inside the face divides it between its loops.

use cw_brep::BRepBody;
use cw_geom::{Curve3D, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Interval, Point3};
use cw_topology::{
    CoEdge, CoEdgeId, CoEdgeOwner, Edge, EdgeId, Face, FaceId, Loop, LoopId, Topology,
    TopologyParts, Vertex, VertexId,
};

use crate::brep_build::{arc_curve, arc_curve_full, line_curve};
use crate::error::FeatureError;

/// The distance within which a point lies on the cut surface.
const ON_TOL: f64 = 1e-9;

/// How many samples each edge is searched with for crossings.
const SAMPLES: usize = 64;

/// A cut: the surface, and, when it is not extended, the test of the points
/// of the surface the cutting tool covers.
pub(crate) struct Cut<'a> {
    pub surface: Surface,
    pub bound: Option<Box<dyn Fn(Point3) -> bool + 'a>>,
}

/// Whether `p` lies on face `face` of `body` (the bound of a face tool that
/// is not extended).
pub(crate) fn within_face(body: &BRepBody, face: FaceId, p: Point3) -> bool {
    on_face(body, face, p)
}

fn failed(what: &'static str) -> FeatureError {
    FeatureError::InternalValidation(what)
}

/// The signed distance of `p` from `surface`, positive on its normal side.
fn side(surface: &Surface, p: Point3) -> f64 {
    if let Surface::Plane(plane) = surface {
        return (p - plane.origin()).dot(plane.normal().normalized());
    }
    let Ok(uv) = surface.parameter_at_point(p) else {
        return f64::NAN;
    };
    let (Ok(d), Ok(n)) = (surface.evaluate(uv, 0), surface.normal_at_parameter(uv)) else {
        return f64::NAN;
    };
    (p - d.point).dot(n.normalized())
}

/// Whether `p` lies on face `face` of `body`.
fn on_face(body: &BRepBody, face: FaceId, p: Point3) -> bool {
    let Some(eval) = body.face_evaluator(face) else {
        return false;
    };
    eval.parameter_at_point(p)
        .is_ok_and(|uv| eval.is_parameter_on_face(uv))
        && eval
            .parameter_at_point(p)
            .ok()
            .and_then(|uv| eval.evaluate(uv, 0).ok())
            .is_some_and(|d| (d.point - p).length() <= 1e-6)
}

/// The curves along which `cut` meets `surface`. One of the two must be a
/// plane.
fn meeting_curves(surface: &Surface, cut: &Surface) -> Result<Vec<Curve3D>, FeatureError> {
    let hits = match (surface, cut) {
        (Surface::Plane(p), other) | (other, Surface::Plane(p)) => p
            .intersect_with_surface(other)
            .map_err(|_| failed("the cut surface and the face surface cannot be intersected"))?,
        _ => {
            return Err(failed(
                "the cut surface and the face surface cannot be intersected",
            ));
        }
    };
    Ok(hits
        .iter()
        .filter_map(|h| match h {
            cw_geom::intersect::SurfaceIntersection::Curve(c) => Some(c.clone()),
            cw_geom::intersect::SurfaceIntersection::Point(_) => None,
        })
        .collect())
}

/// The start vertex of a co-edge (in its running direction).
fn coedge_start(parts: &TopologyParts, c: CoEdgeId) -> VertexId {
    let coedge = &parts.coedges[c.index() as usize];
    let edge = &parts.edges[coedge.edge.index() as usize];
    if coedge.forward { edge.start } else { edge.end }
}

/// The point halfway along a co-edge's edge.
fn coedge_mid(parts: &TopologyParts, c: CoEdgeId) -> Option<Point3> {
    let edge = &parts.edges[parts.coedges[c.index() as usize].edge.index() as usize];
    let curve = edge.curve.as_ref()?;
    let r = edge.parameter_range()?;
    curve
        .evaluate(0.5 * (r.start + r.end), 0)
        .ok()
        .map(|d| d.point)
}

/// Splits edge `e` at curve parameter `t` with a new vertex at `p`: the edge
/// keeps its start, a new edge runs from the new vertex to its old end, and
/// every co-edge of the edge is followed by (or, running against it,
/// preceded by) a co-edge of the new edge. Returns the new vertex.
fn split_edge_at(parts: &mut TopologyParts, e: EdgeId, t: f64, p: Point3) -> VertexId {
    let v = VertexId::new(parts.vertices.len() as u32);
    parts.vertices.push(Vertex {
        tolerance: parts.edges[e.index() as usize].tolerance,
        point: p,
        edges: Vec::new(),
    });
    let e2 = EdgeId::new(parts.edges.len() as u32);
    let old = parts.edges[e.index() as usize].clone();
    let r = old.parameter_range().unwrap_or_else(|| Interval::new(t, t));
    let (first, second) = if old.reversed {
        (Interval::new(t, r.end), Interval::new(r.start, t))
    } else {
        (Interval::new(r.start, t), Interval::new(t, r.end))
    };
    {
        let edge = &mut parts.edges[e.index() as usize];
        edge.end = v;
        edge.range = Some(first);
    }
    parts.edges.push(Edge {
        curve: old.curve.clone(),
        start: v,
        end: old.end,
        reversed: old.reversed,
        range: Some(second),
        coedge: None,
        convexity: old.convexity,
        tolerance: old.tolerance,
        stored_parameters: None,
        // The same curve: the same discontinuities.
        stored_discontinuities: old.stored_discontinuities.clone(),
    });
    // The old end now meets the new edge, not the shortened one.
    for stored in &mut parts.vertices[old.end.index() as usize].edges {
        if *stored == e {
            *stored = e2;
        }
    }
    parts.vertices[v.index() as usize].edges.push(e);
    let users: Vec<CoEdgeId> = (0..parts.coedges.len())
        .map(|i| CoEdgeId::new(i as u32))
        .filter(|c| parts.coedges[c.index() as usize].edge == e)
        .collect();
    for c in users {
        let coedge = parts.coedges[c.index() as usize].clone();
        let c2 = CoEdgeId::new(parts.coedges.len() as u32);
        parts.coedges.push(CoEdge {
            edge: e2,
            owner: coedge.owner,
            forward: coedge.forward,
            pcurve: None,
            singular_side: None,
        });
        parts.coedges[c.index() as usize].pcurve = None;
        if parts.edges[e2.index() as usize].coedge.is_none() {
            parts.edges[e2.index() as usize].coedge = Some(c2);
        }
        let list = match coedge.owner {
            CoEdgeOwner::Loop(l) => &mut parts.loops[l.index() as usize].coedges,
            CoEdgeOwner::Wire(w) => &mut parts.wires[w.index() as usize].coedges,
        };
        if let Some(i) = list.iter().position(|x| *x == c) {
            let at = if coedge.forward { i + 1 } else { i };
            list.insert(at, c2);
        }
        // The loop maps its edges afresh.
        let members = list.clone();
        for m in members {
            parts.coedges[m.index() as usize].pcurve = None;
        }
    }
    v
}

/// The parameter of `curve` at `p`, when `p` lies on it.
fn param_on(curve: &Curve3D, p: Point3) -> Option<f64> {
    let t = curve.parameter_at_point(p).ok()?;
    let q = curve.evaluate(t, 0).ok()?.point;
    ((q - p).length() <= 1e-7).then_some(t)
}

/// The curve of a cut stretch of `curve` from `a` to `b` through `mid`.
fn stretch(curve: &Curve3D, a: Point3, b: Point3, mid: Point3) -> Result<Curve3D, FeatureError> {
    let bad = || failed("a cut edge cannot be built");
    match curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => line_curve(a, b),
        Curve3D::Circle(_) | Curve3D::Arc(_) => {
            let (center, normal) = match curve {
                Curve3D::Circle(c) => (c.center(), c.normal()),
                Curve3D::Arc(c) => (c.center(), c.normal()),
                _ => return Err(bad()),
            };
            if (a - b).length() <= ON_TOL {
                return arc_curve_full(center, normal, a);
            }
            for axis in [normal, -normal] {
                let arc = arc_curve(center, axis, a, b)?;
                if let Some(t) = param_on(&arc, mid) {
                    let r = arc.parameter_range();
                    if t >= r.start - 1e-9 && t <= r.end + 1e-9 {
                        return Ok(arc);
                    }
                }
            }
            Err(bad())
        }
        _ => Err(failed("a cut along a curve of this kind is not computed")),
    }
}

/// Which face currently holds a loop.
fn loop_face(parts: &TopologyParts, l: LoopId) -> FaceId {
    parts.loops[l.index() as usize].face
}

/// The loop among `faces` whose co-edges start at `v`, with the position.
fn find_vertex(
    parts: &TopologyParts,
    faces: &[FaceId],
    v: VertexId,
) -> Option<(FaceId, LoopId, usize)> {
    for f in faces {
        for l in &parts.faces[f.index() as usize].loops {
            let coedges = &parts.loops[l.index() as usize].coedges;
            if let Some(i) = coedges.iter().position(|c| coedge_start(parts, *c) == v) {
                return Some((*f, *l, i));
            }
        }
    }
    None
}

/// Adds a face like `like` (same surface, shell, sense and sides) with no
/// loops; returns it.
fn add_face_like(parts: &mut TopologyParts, like: FaceId) -> FaceId {
    let template = parts.faces[like.index() as usize].clone();
    let id = FaceId::new(parts.faces.len() as u32);
    parts.faces.push(Face {
        loops: Vec::new(),
        stored_loop_order: Vec::new(),
        ..template
    });
    let shell = parts.faces[id.index() as usize].shell;
    let list = &mut parts.shells[shell.index() as usize].faces;
    let at = list
        .iter()
        .position(|f| *f == like)
        .map_or(list.len(), |i| i + 1);
    list.insert(at, id);
    id
}

/// The side of the cut a loop lies on: the sign at the first co-edge
/// middle (or vertex) off the cut.
fn loop_side(parts: &TopologyParts, cut: &Surface, l: LoopId) -> f64 {
    for c in &parts.loops[l.index() as usize].coedges {
        if let Some(m) = coedge_mid(parts, *c) {
            let s = side(cut, m);
            if s.abs() > 1e-7 {
                return s;
            }
        }
        let p = parts.vertices[coedge_start(parts, *c).index() as usize].point;
        let s = side(cut, p);
        if s.abs() > 1e-7 {
            return s;
        }
    }
    0.0
}

/// Moves `l` to face `f`.
fn move_loop(parts: &mut TopologyParts, l: LoopId, f: FaceId) {
    let from = loop_face(parts, l);
    parts.faces[from.index() as usize].loops.retain(|x| *x != l);
    parts.faces[f.index() as usize].loops.push(l);
    parts.loops[l.index() as usize].face = f;
}

/// Adds a co-edge of `edge` to loop `l` at the end.
fn push_coedge(parts: &mut TopologyParts, l: LoopId, edge: EdgeId, forward: bool) -> CoEdgeId {
    let c = CoEdgeId::new(parts.coedges.len() as u32);
    parts.coedges.push(CoEdge::in_loop_of(edge, l, forward));
    parts.loops[l.index() as usize].coedges.push(c);
    if parts.edges[edge.index() as usize].coedge.is_none() {
        parts.edges[edge.index() as usize].coedge = Some(c);
    }
    c
}

/// Takes loop `l` (no longer used by any co-edge) out of the arena; the
/// later loops move down one place.
fn remove_loop(parts: &mut TopologyParts, l: LoopId) {
    let face = parts.loops[l.index() as usize].face;
    parts.faces[face.index() as usize].loops.retain(|x| *x != l);
    parts.loops.remove(l.index() as usize);
    let shift = |x: LoopId| {
        if x.index() > l.index() {
            LoopId::new(x.index() - 1)
        } else {
            x
        }
    };
    for f in &mut parts.faces {
        for x in &mut f.loops {
            *x = shift(*x);
        }
    }
    for c in &mut parts.coedges {
        if let CoEdgeOwner::Loop(x) = c.owner {
            c.owner = CoEdgeOwner::Loop(shift(x));
        }
    }
}

/// Adds a new loop to face `f` and returns it.
fn add_loop(parts: &mut TopologyParts, f: FaceId) -> LoopId {
    let l = LoopId::new(parts.loops.len() as u32);
    parts.loops.push(Loop {
        face: f,
        coedges: Vec::new(),
    });
    parts.faces[f.index() as usize].loops.push(l);
    l
}

/// Splits face `face` (handle) of `body` where `cut` crosses it. Returns
/// the body and the handles of the new faces (the faces in front of the
/// cut), or `None` when the cut does not divide the face.
///
/// # Errors
/// Code 2 when the face's surface and the cut cannot be intersected, a
/// meeting curve is of a kind the split does not follow, or the result is
/// not a valid body.
pub(crate) fn split_face(
    body: &BRepBody,
    face: FaceId,
    cut: &Cut<'_>,
) -> Result<Option<(BRepBody, Vec<FaceId>)>, FeatureError> {
    let slot = body
        .face_slot(face)
        .ok_or(failed("the face to split does not resolve"))?;
    let topo = body.topology();
    let surface = topo
        .face(slot)
        .ok_or(failed("the face to split does not resolve"))?
        .surface
        .clone();
    let curves = meeting_curves(&surface, &cut.surface)?;
    if curves.is_empty() {
        return Ok(None);
    }
    let mut parts = topo.parts().clone();

    // The crossings of the boundary edges, split where they fall inside an
    // edge; the vertices on the cut are kept.
    let mut on_cut: Vec<VertexId> = Vec::new();
    let mut boundary: Vec<EdgeId> = Vec::new();
    for l in topo.face_loops(slot) {
        for c in topo.loop_coedges(*l) {
            let e = topo
                .coedge(*c)
                .ok_or(failed("a co-edge does not resolve"))?
                .edge;
            if !boundary.contains(&e) {
                boundary.push(e);
            }
        }
    }
    for e in boundary {
        let edge = parts.edges[e.index() as usize].clone();
        for v in [edge.start, edge.end] {
            if side(&cut.surface, parts.vertices[v.index() as usize].point).abs() <= ON_TOL
                && !on_cut.contains(&v)
            {
                on_cut.push(v);
            }
        }
        let (Some(curve), Some(range)) = (edge.curve.as_ref(), edge.parameter_range()) else {
            continue;
        };
        let at = |t: f64| curve.evaluate(t, 0).map(|d| d.point).ok();
        let f = |t: f64| at(t).map_or(f64::NAN, |p| side(&cut.surface, p));
        let mut crossings: Vec<f64> = Vec::new();
        let step = (range.end - range.start) / SAMPLES as f64;
        let mut t0 = range.start;
        let mut f0 = f(t0);
        for k in 1..=SAMPLES {
            let t1 = range.start + step * k as f64;
            let f1 = f(t1);
            if f0.abs() > ON_TOL && f1.abs() > ON_TOL && f0.signum() != f1.signum() {
                let (mut lo, mut hi, mut flo) = (t0, t1, f0);
                for _ in 0..100 {
                    let mid = 0.5 * (lo + hi);
                    let fm = f(mid);
                    if fm.abs() <= ON_TOL * 1e-3 {
                        lo = mid;
                        hi = mid;
                        break;
                    }
                    if fm.signum() == flo.signum() {
                        lo = mid;
                        flo = fm;
                    } else {
                        hi = mid;
                    }
                }
                crossings.push(0.5 * (lo + hi));
            } else if f1.abs() <= ON_TOL && k < SAMPLES {
                // A crossing exactly at a sample inside the edge.
                let before = f0;
                let after = f(t1 + step);
                if before.abs() > ON_TOL && after.abs() > ON_TOL {
                    crossings.push(t1);
                }
            }
            t0 = t1;
            f0 = f1;
        }
        // Split from the far end so the earlier parameters stay on `e`.
        let mut order = crossings;
        order.sort_by(f64::total_cmp);
        if edge.reversed {
            order.reverse();
        }
        let mut current = e;
        for t in order {
            let Some(p) = at(t) else { continue };
            let v = split_edge_at(&mut parts, current, t, p);
            on_cut.push(v);
            current = EdgeId::new(parts.edges.len() as u32 - 1);
        }
    }

    // The cut stretches.
    let inside =
        |p: Point3| on_face(body, face, p) && cut.bound.as_ref().is_none_or(|bound| bound(p));
    let mut stretches: Vec<(Curve3D, VertexId, VertexId, Point3)> = Vec::new();
    for curve in &curves {
        let mut on: Vec<(f64, VertexId)> = on_cut
            .iter()
            .filter_map(|v| {
                param_on(curve, parts.vertices[v.index() as usize].point).map(|t| (t, *v))
            })
            .collect();
        on.sort_by(|a, b| a.0.total_cmp(&b.0));
        on.dedup_by(|a, b| a.1 == b.1);
        let closed = curve.period().is_some();
        let point = |t: f64| curve.evaluate(t, 0).map(|d| d.point).ok();
        if on.is_empty() {
            if closed {
                let r = curve.parameter_range();
                let (Some(start), Some(mid)) = (point(r.start), point(0.5 * (r.start + r.end)))
                else {
                    continue;
                };
                if inside(mid) && inside(start) {
                    let v = VertexId::new(parts.vertices.len() as u32);
                    parts.vertices.push(Vertex {
                        tolerance: None,
                        point: start,
                        edges: Vec::new(),
                    });
                    stretches.push((stretch(curve, start, start, mid)?, v, v, mid));
                }
            }
            continue;
        }
        let n = on.len();
        let pairs = if closed { n } else { n.saturating_sub(1) };
        for i in 0..pairs {
            let (ta, va) = on[i];
            let (mut tb, vb) = on[(i + 1) % n];
            if closed && i + 1 == n {
                tb += curve.period().unwrap_or(0.0);
            }
            if va == vb && !closed {
                continue;
            }
            let Some(mid) = point(0.5 * (ta + tb)) else {
                continue;
            };
            if !inside(mid) {
                continue;
            }
            // A stretch along an edge the face already has is no cut.
            let along_edge = parts.loops.iter().any(|lp| {
                lp.face == slot
                    && lp.coedges.iter().any(|c| {
                        let e =
                            &parts.edges[parts.coedges[c.index() as usize].edge.index() as usize];
                        ((e.start == va && e.end == vb) || (e.start == vb && e.end == va))
                            && coedge_mid(&parts, *c).is_some_and(|m| (m - mid).length() <= 1e-6)
                    })
            });
            if along_edge {
                continue;
            }
            let a = parts.vertices[va.index() as usize].point;
            let b = parts.vertices[vb.index() as usize].point;
            stretches.push((stretch(curve, a, b, mid)?, va, vb, mid));
        }
    }
    if stretches.is_empty() {
        return Ok(None);
    }

    // Divide the face along each stretch.
    let mut faces = vec![slot];
    let mut made: Vec<FaceId> = Vec::new();
    for (curve, va, vb, mid) in stretches {
        let e = EdgeId::new(parts.edges.len() as u32);
        parts.edges.push(Edge::new(curve.clone(), va, vb));
        if va == vb {
            // A closed cut: the piece to the left of the cut run forward
            // (seen from the face normal) is on the probe's side.
            // The face it runs through: the one with loops on both sides.
            let f = faces
                .iter()
                .copied()
                .find(|f| {
                    let sides: Vec<f64> = parts.faces[f.index() as usize]
                        .loops
                        .iter()
                        .map(|l| loop_side(&parts, &cut.surface, *l))
                        .collect();
                    sides.iter().any(|s| *s < 0.0) && sides.iter().any(|s| *s > 0.0)
                })
                .unwrap_or(slot);
            let reversed = parts.faces[f.index() as usize].reversed;
            let t = param_on(&curve, mid).ok_or(failed("a cut edge cannot be built"))?;
            let tangent = curve
                .evaluate(t, 1)
                .map_err(|_| failed("a cut edge cannot be built"))?
                .d1;
            let n = surface
                .normal_at_point(mid)
                .map_err(|_| failed("a cut edge cannot be built"))?;
            let n = if reversed { -n } else { n };
            let left = n.cross(tangent);
            let left_side = side(&cut.surface, mid + left.normalized() * 1e-4);
            let new_face = add_face_like(&mut parts, f);
            made.push(new_face);
            faces.push(new_face);
            // The loops in front of the cut go to the new face.
            let loops = parts.faces[f.index() as usize].loops.clone();
            for l in loops {
                if loop_side(&parts, &cut.surface, l) > 0.0 {
                    move_loop(&mut parts, l, new_face);
                }
            }
            let behind_loop = add_loop(&mut parts, f);
            push_coedge(&mut parts, behind_loop, e, left_side < 0.0);
            let front_loop = add_loop(&mut parts, new_face);
            push_coedge(&mut parts, front_loop, e, left_side > 0.0);
            continue;
        }
        let (fa, la, ia) =
            find_vertex(&parts, &faces, va).ok_or(failed("a cut end is not on the face"))?;
        let (fb, lb, ib) =
            find_vertex(&parts, &faces, vb).ok_or(failed("a cut end is not on the face"))?;
        if fa != fb {
            continue;
        }
        let ring = parts.loops[la.index() as usize].coedges.clone();
        if la != lb {
            // Joining two loops of one face: one loop runs out along the
            // cut, round the other loop and back.
            let other = parts.loops[lb.index() as usize].coedges.clone();
            let mut joined: Vec<(Option<CoEdgeId>, bool)> = Vec::new();
            for k in 0..ring.len() {
                joined.push((Some(ring[(ia + k) % ring.len()]), true));
            }
            joined.push((None, true));
            for k in 0..other.len() {
                joined.push((Some(other[(ib + k) % other.len()]), true));
            }
            joined.push((None, false));
            let mut list = Vec::new();
            for (c, forward) in joined {
                match c {
                    Some(c) => list.push(c),
                    None => {
                        let id = CoEdgeId::new(parts.coedges.len() as u32);
                        parts.coedges.push(CoEdge::in_loop_of(e, la, forward));
                        if parts.edges[e.index() as usize].coedge.is_none() {
                            parts.edges[e.index() as usize].coedge = Some(id);
                        }
                        list.push(id);
                    }
                }
            }
            // The cut runs out from `va` to `vb` (with the edge) and back
            // (against it).
            for c in &other {
                parts.coedges[c.index() as usize].owner = CoEdgeOwner::Loop(la);
            }
            parts.loops[la.index() as usize].coedges = list;
            remove_loop(&mut parts, lb);
            continue;
        }
        // One loop divided: the path from `va` to `vb` closed by the cut run
        // back, and the path from `vb` to `va` closed by the cut run on.
        let n = ring.len();
        let path_ab: Vec<CoEdgeId> = (0..(ib + n - ia) % n).map(|k| ring[(ia + k) % n]).collect();
        let path_ba: Vec<CoEdgeId> = (0..(ia + n - ib) % n).map(|k| ring[(ib + k) % n]).collect();
        let probe = Loop {
            face: fa,
            coedges: path_ab.clone(),
        };
        let probe_id = LoopId::new(parts.loops.len() as u32);
        parts.loops.push(probe);
        let ab_side = loop_side(&parts, &cut.surface, probe_id);
        parts.loops.pop();
        let new_face = add_face_like(&mut parts, fa);
        made.push(new_face);
        faces.push(new_face);
        let (stay, go) = if ab_side <= 0.0 {
            (path_ab, path_ba)
        } else {
            (path_ba, path_ab)
        };
        let stay_is_ab = ab_side <= 0.0;
        parts.loops[la.index() as usize].coedges = stay;
        // The staying loop closes with the cut run from its last vertex back
        // to its first: against the cut (vb → va) for the a→b path.
        let c_stay = CoEdgeId::new(parts.coedges.len() as u32);
        parts.coedges.push(CoEdge::in_loop_of(e, la, !stay_is_ab));
        parts.loops[la.index() as usize].coedges.push(c_stay);
        if parts.edges[e.index() as usize].coedge.is_none() {
            parts.edges[e.index() as usize].coedge = Some(c_stay);
        }
        let new_loop = add_loop(&mut parts, new_face);
        for c in &go {
            parts.coedges[c.index() as usize].owner = CoEdgeOwner::Loop(new_loop);
        }
        parts.loops[new_loop.index() as usize].coedges = go;
        push_coedge(&mut parts, new_loop, e, stay_is_ab);
        // The other loops of the face go with the piece on their side.
        let others: Vec<LoopId> = parts.faces[fa.index() as usize]
            .loops
            .iter()
            .copied()
            .filter(|l| *l != la)
            .collect();
        for l in others {
            if loop_side(&parts, &cut.surface, l) > 0.0 {
                move_loop(&mut parts, l, new_face);
            }
        }
    }
    if made.is_empty() {
        return Ok(None);
    }
    // The divided faces map their edges afresh.
    for coedge in &mut parts.coedges {
        if let CoEdgeOwner::Loop(l) = coedge.owner
            && faces.contains(&parts.loops[l.index() as usize].face)
        {
            coedge.pcurve = None;
        }
    }
    let mut topo = Topology::from_parts(parts);
    topo.rebuild_index();
    let out = body.with_edited_topology(topo);
    let problems = cw_topology::validity::check(out.topology());
    if !problems.is_empty() {
        return Err(failed("the split face is not a valid body"));
    }
    let handles = out.faces();
    let new_handles = made
        .iter()
        .filter_map(|slot| {
            handles
                .iter()
                .copied()
                .find(|h| out.face_slot(*h) == Some(*slot))
        })
        .collect();
    Ok(Some((out, new_handles)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body_ops::measure;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_geom::Plane;
    use cw_math::Vector3;

    fn std_box() -> BRepBody {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            4.0,
            4.0,
            2.0,
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&obb).unwrap()
    }

    fn face_at(body: &BRepBody, pick: impl Fn(&[Point3]) -> bool) -> FaceId {
        body.faces()
            .into_iter()
            .find(|f| crate::body_ops::face_outer_polyline(body, *f).is_some_and(|p| pick(&p)))
            .unwrap()
    }

    fn merge_split(out: BRepBody, keep: FaceId, drop: FaceId, chain: bool) -> BRepBody {
        use crate::direct_edit::{MergeFacesFeatures, add_merge_faces};
        let mut comp = crate::Component::new_direct();
        let id = cw_topology::BodyId::new(0);
        comp.register_body_geometry(id, out);
        let faces = if chain { vec![keep] } else { vec![keep, drop] };
        let input = MergeFacesFeatures::create_input(faces, chain).unwrap();
        assert!(add_merge_faces(&mut comp, Some(&input)).unwrap());
        let result = comp.body_geometry(id).unwrap();
        assert!(result.face(keep).is_some() && result.face(drop).is_none());
        assert!(result.validate().is_empty());
        result.clone()
    }

    #[test]
    fn the_top_splits_in_two_along_a_plane() {
        let body = std_box();
        let top = face_at(&body, |p| p.iter().all(|q| q.z == 2.0));
        let cut = Cut {
            surface: Surface::Plane(
                Plane::create(Point3::ORIGIN, Vector3::new(1.0, 0.0, 0.0)).unwrap(),
            ),
            bound: None,
        };
        let (out, made) = split_face(&body, top, &cut).unwrap().unwrap();
        assert_eq!(made.len(), 1);
        let m = measure(&out).unwrap();
        assert!(m.is_solid && (m.volume - 32.0).abs() < 1e-9 && (m.area - 64.0).abs() < 1e-9);
        assert_eq!([m.faces, m.edges, m.vertices], [7, 15, 10]);
        // The piece behind the plane keeps the face.
        let kept = crate::body_ops::face_outer_polyline(&out, top).unwrap();
        assert!(kept.iter().all(|q| q.x <= 1e-12));
        let front = crate::body_ops::face_outer_polyline(&out, made[0]).unwrap();
        assert!(front.iter().all(|q| q.x >= -1e-12));
        let restored = merge_split(out, top, made[0], false);
        let m = measure(&restored).unwrap();
        assert_eq!([m.faces, m.edges, m.vertices], [6, 12, 8]);
        assert!(
            m.is_solid
                && m.faces == 6
                && (m.volume - 32.).abs() < 1e-9
                && (m.area - 64.).abs() < 1e-9
        );
    }

    #[test]
    fn every_vertex_still_reaches_its_edges_after_a_split() {
        // A side face split across its middle: the split side edges'
        // far ends meet the new edges.
        let body = std_box();
        let side = face_at(&body, |p| p.iter().all(|q| q.x == 2.0));
        let cut = Cut {
            surface: Surface::Plane(
                Plane::create(Point3::new(0.0, 0.0, 1.0), Vector3::new(0.0, 0.0, 1.0)).unwrap(),
            ),
            bound: None,
        };
        let (out, _) = split_face(&body, side, &cut).unwrap().unwrap();
        let topo = out.topology();
        for (i, vertex) in topo.parts().vertices.iter().enumerate() {
            let v = VertexId::new(i as u32);
            let edges = topo.vertex_edges(v);
            assert_eq!(edges.len(), 3, "the edges at {:?}", vertex.point);
            for e in edges {
                let edge = topo.edge(e).unwrap();
                assert!(edge.start == v || edge.end == v);
            }
        }
    }

    #[test]
    fn a_cylinder_side_splits_round_a_circle() {
        let body = TemporaryBRepManager::get()
            .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 1.0)
            .unwrap();
        let side = body
            .faces()
            .into_iter()
            .find(|f| matches!(body.face(*f).unwrap().surface, Surface::Cylinder(_)))
            .unwrap();
        let cut = Cut {
            surface: Surface::Plane(
                Plane::create(Point3::new(0.0, 0.0, 1.0), Vector3::new(0.0, 0.0, 1.0)).unwrap(),
            ),
            bound: None,
        };
        let (out, made) = split_face(&body, side, &cut).unwrap().unwrap();
        assert_eq!(made.len(), 1);
        let m = measure(&out).unwrap();
        assert!(m.is_solid && (m.volume - 2.0 * std::f64::consts::PI).abs() < 1e-9);
        assert_eq!([m.faces, m.edges, m.vertices], [4, 3, 3]);
        let area = |f: FaceId| out.face_evaluator(f).unwrap().area().unwrap();
        assert!((area(side) - 2.0 * std::f64::consts::PI).abs() < 1e-9);
        assert!((area(made[0]) - 2.0 * std::f64::consts::PI).abs() < 1e-9);
        let (_, hi) = crate::body_ops::extent(&crate::body_ops::keep_faces(&out, &[side], true));
        assert!((hi.z - 1.0).abs() < 1e-9);
        let restored = merge_split(out, side, made[0], true);
        let m = measure(&restored).unwrap();
        assert_eq!([m.faces, m.edges, m.vertices], [3, 2, 2]);
        assert!(m.is_solid && (m.volume - 2. * std::f64::consts::PI).abs() < 1e-9);
    }

    #[test]
    fn a_cut_through_a_hole_divides_the_face_around_it() {
        let hole = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, -1.0),
                0.5,
                Point3::new(0.0, 0.0, 3.0),
                0.5,
            )
            .unwrap();
        let body = crate::body_ops::boolean(&std_box(), &hole, cw_brep::BooleanType::Difference)
            .unwrap()
            .unwrap();
        let top = face_at(&body, |p| p.iter().all(|q| q.z == 2.0));
        let cut = Cut {
            surface: Surface::Plane(
                Plane::create(Point3::ORIGIN, Vector3::new(1.0, 0.0, 0.0)).unwrap(),
            ),
            bound: None,
        };
        let before = measure(&body).unwrap();
        let (out, made) = split_face(&body, top, &cut).unwrap().unwrap();
        assert_eq!(made.len(), 1);
        let m = measure(&out).unwrap();
        assert!(m.is_solid && (m.volume - before.volume).abs() < 1e-9);
        assert_eq!(m.faces, before.faces + 1);
        let area = |f: FaceId| out.face_evaluator(f).unwrap().area().unwrap();
        let half = 0.5 * (16.0 - std::f64::consts::PI * 0.25);
        assert!((area(top) - half).abs() < 1e-9 && (area(made[0]) - half).abs() < 1e-9);
        let restored = merge_split(out, top, made[0], false);
        assert_eq!(restored.face(top).unwrap().loops.len(), 2);
        let m = measure(&restored).unwrap();
        assert!(
            m.is_solid
                && m.faces == before.faces
                && (m.volume - before.volume).abs() < 1e-9
                && (m.area - before.area).abs() < 1e-9
        );
    }

    #[test]
    fn a_plane_missing_the_face_leaves_it_whole() {
        let body = std_box();
        let top = face_at(&body, |p| p.iter().all(|q| q.z == 2.0));
        let cut = Cut {
            surface: Surface::Plane(
                Plane::create(Point3::new(5.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0)).unwrap(),
            ),
            bound: None,
        };
        assert!(split_face(&body, top, &cut).unwrap().is_none());
    }
}
