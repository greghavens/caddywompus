//! `extend_compute.rs`: the surface extend compute.
//!
//! The extended edges are free edges of open bodies; with chaining on, each
//! grows by the free edges that continue it smoothly. Each edge moves (or
//! grows a face) `distance` away from its face:
//!
//! - **Natural**: the face itself grows: every extended edge moves out
//!   across the face's surface to where the surface swept along its normals
//!   from the moved edge cuts it, and the edges next to it stretch to meet
//!   (sharp corners). The body keeps its faces.
//! - **Tangent**: one new face per chain of extended edges of a face,
//!   continuing the face's surface from the chain: on a plane, the region
//!   between the chain and the chain moved `distance` out, rounded about
//!   each convex corner and capped square at the chain's ends; on a
//!   cylinder whose circular edge is extended, the cylinder continued along
//!   its axis.
//! - **Perpendicular**: one new face per extended edge, swept from the edge
//!   along the face normal by the signed distance.
//!
//! The new faces are sewn to the body.

use cw_brep::BRepBody;
use cw_geom::{Curve3D, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, CoEdgeOwner, EdgeId, FaceId, Topology};

use crate::body_ops::{BodyOutcome, InputSnapshot};
use crate::brep_build::{arc_curve, line_curve};
use crate::error::FeatureError;
use crate::extend::SurfaceExtendTypes;

/// The tolerance the new faces are sewn with.
const SEW_TOL: f64 = 1e-6;

/// Two directions within this angle (as the length of their cross product)
/// continue each other.
const SMOOTH_TOL: f64 = 1e-6;

fn failed(what: &'static str) -> FeatureError {
    FeatureError::InternalValidation(what)
}

/// What the extend compute reads.
#[derive(Clone, Debug)]
pub(crate) struct ExtendRun {
    pub edges: Vec<EdgeId>,
    pub distance: f64,
    pub kind: SurfaceExtendTypes,
    pub chain: bool,
}

/// One extended edge, run the way its face's loop runs it.
#[derive(Clone, Debug)]
struct Run {
    /// The face (topology slot) the edge bounds.
    face: FaceId,
    curve: Curve3D,
    /// The curve parameters at the run's start and end.
    t0: f64,
    t1: f64,
    start: Point3,
    end: Point3,
}

impl Run {
    fn point(&self, f: f64) -> Option<Point3> {
        let t = self.t0 + (self.t1 - self.t0) * f;
        self.curve.evaluate(t, 0).ok().map(|d| d.point)
    }

    /// The direction the run goes at fraction `f` of the way along it.
    fn tangent(&self, f: f64) -> Option<Vector3> {
        let t = self.t0 + (self.t1 - self.t0) * f;
        let d = self.curve.evaluate(t, 1).ok()?.d1;
        let d = if self.t1 < self.t0 { -d } else { d };
        d.try_normalized()
    }
}

/// The face handle of topology slot `slot`.
fn handle_of(body: &BRepBody, slot: FaceId) -> Option<FaceId> {
    body.faces()
        .into_iter()
        .find(|h| body.face_slot(*h) == Some(slot))
}

/// The unit normal of face `slot` (its outward or sheet side) at the point
/// of its surface nearest `p`.
fn face_normal(topo: &Topology, slot: FaceId, p: Point3) -> Option<Vector3> {
    let face = topo.face(slot)?;
    let n = face.surface.normal_at_point(p).ok()?.try_normalized()?;
    Some(if face.reversed { -n } else { n })
}

/// The free edge `edge` as its face's loop runs it.
fn run_of(topo: &Topology, edge: EdgeId) -> Result<Run, FeatureError> {
    let e = topo
        .edge(edge)
        .ok_or(failed("an extended edge does not resolve"))?;
    let curve = e
        .curve
        .clone()
        .ok_or(failed("an extended edge has no curve"))?;
    let coedge = topo
        .edge_coedges(edge)
        .first()
        .and_then(|c| topo.coedge(*c))
        .ok_or(failed("an extended edge has no face"))?;
    let CoEdgeOwner::Loop(l) = coedge.owner else {
        return Err(failed("an extended edge has no face"));
    };
    let face = topo
        .loop_(l)
        .ok_or(failed("an extended edge has no face"))?
        .face;
    let range = e
        .parameter_range()
        .unwrap_or_else(|| curve.parameter_range());
    // The edge runs along its curve unless reversed; the loop runs the edge
    // forward or back.
    let along = e.reversed != coedge.forward;
    let (t0, t1) = if along {
        (range.start, range.end)
    } else {
        (range.end, range.start)
    };
    let at = |t: f64| curve.evaluate(t, 0).map(|d| d.point);
    let start = at(t0).map_err(|_| failed("an extended edge cannot be read"))?;
    let end = at(t1).map_err(|_| failed("an extended edge cannot be read"))?;
    Ok(Run {
        face,
        curve,
        t0,
        t1,
        start,
        end,
    })
}

/// The direction across the face away from it at fraction `f` along a run.
fn outward(body: &BRepBody, run: &Run, f: f64) -> Result<Vector3, FeatureError> {
    let topo = body.topology();
    let p = run
        .point(f)
        .ok_or(failed("an extended edge cannot be read"))?;
    let t = run
        .tangent(f)
        .ok_or(failed("an extended edge cannot be read"))?;
    let n = face_normal(topo, run.face, p).ok_or(failed("an extended face cannot be read"))?;
    let w = t
        .cross(n)
        .try_normalized()
        .ok_or(failed("an extended edge runs along the face normal"))?;
    // The loop keeps the face on its left; check against the face itself.
    let handle = handle_of(body, run.face).ok_or(failed("an extended face cannot be read"))?;
    let (lo, hi) = crate::body_ops::extent(body);
    let eps = 1e-4 * (hi - lo).length().max(1e-3);
    let surface = &topo
        .face(run.face)
        .ok_or(failed("an extended face cannot be read"))?
        .surface;
    let probe = |q: Point3| {
        surface
            .parameter_at_point(q)
            .ok()
            .and_then(|uv| surface.evaluate(uv, 0).ok())
            .is_some_and(|d| crate::face_split::within_face(body, handle, d.point))
    };
    Ok(if probe(p + w * eps) && !probe(p - w * eps) {
        -w
    } else {
        w
    })
}

/// The free edges smoothly continuing `edges` end to end (with `edges`
/// first).
fn chained(topo: &Topology, edges: &[EdgeId]) -> Result<Vec<EdgeId>, FeatureError> {
    let free: Vec<EdgeId> = crate::offset_ops::free_edges(topo)
        .into_iter()
        .map(|(e, _)| e)
        .collect();
    let mut out: Vec<EdgeId> = edges.to_vec();
    let mut k = 0;
    while k < out.len() {
        let run = run_of(topo, out[k])?;
        k += 1;
        for other in &free {
            if out.contains(other) {
                continue;
            }
            let o = run_of(topo, *other)?;
            let joins = [
                (run.end, o.start, run.tangent(1.0), o.tangent(0.0)),
                (o.end, run.start, o.tangent(1.0), run.tangent(0.0)),
            ];
            if joins.iter().any(|(a, b, ta, tb)| {
                (*a - *b).length() <= SEW_TOL
                    && matches!((ta, tb), (Some(x), Some(y)) if x.cross(*y).length() <= SMOOTH_TOL && x.dot(*y) > 0.0)
            }) {
                out.push(*other);
            }
        }
    }
    Ok(out)
}

/// The extend compute on the captured bodies. `None` when no edge resolves
/// (the handle-only model).
///
/// # Errors
/// Code 3 for an extension the face cannot take (an edge that would run
/// through the face's other edges); code 2 for an edge or face the compute
/// cannot follow.
pub(crate) fn plan_extend(
    inputs: &InputSnapshot,
    run: &ExtendRun,
    name: &str,
) -> Result<Option<BodyOutcome>, FeatureError> {
    // The edges by the one captured body holding each.
    let mut groups: Vec<(BodyId, Vec<EdgeId>)> = Vec::new();
    for e in &run.edges {
        let mut owners = inputs.bodies().iter().filter(|(_, b)| b.edge(*e).is_some());
        let Some((owner, _)) = owners.next() else {
            continue;
        };
        if owners.next().is_some() {
            continue;
        }
        match groups.iter_mut().find(|(o, _)| o == owner) {
            Some((_, list)) if !list.contains(e) => list.push(*e),
            Some(_) => {}
            None => groups.push((*owner, vec![*e])),
        }
    }
    if groups.is_empty() {
        return Ok(None);
    }
    let mut outcome = BodyOutcome::default();
    for (owner, mut edges) in groups {
        let Some(body) = inputs.body(owner) else {
            continue;
        };
        if run.chain {
            edges = chained(body.topology(), &edges)?;
        }
        let extended = match run.kind {
            SurfaceExtendTypes::NaturalSurfaceExtendType => {
                natural(body, &edges, run.distance, name)?
            }
            // A face whose extended edge ends at a corner another face's
            // free edge holds grows itself, as the natural extension does
            // (the reference adds no face there).
            SurfaceExtendTypes::TangentSurfaceExtendType
                if held_corner(body.topology(), &edges)? =>
            {
                natural(body, &edges, run.distance, name)?
            }
            SurfaceExtendTypes::TangentSurfaceExtendType => tangent(body, &edges, run.distance)?,
            SurfaceExtendTypes::PerpendicularSurfaceExtendType => {
                perpendicular(body, &edges, run.distance)?
            }
        };
        outcome.bodies.push((Some(owner), extended));
    }
    Ok(Some(outcome))
}

/// The natural extension: the faces of the edges keep their surfaces, each
/// extended edge is rebuilt on its side surface moved out by `distance`,
/// every other free edge of those faces on its own side surface.
pub(crate) fn natural(
    body: &BRepBody,
    edges: &[EdgeId],
    distance: f64,
    name: &str,
) -> Result<BRepBody, FeatureError> {
    let pinned;
    let body = if distance > 0.0 {
        pinned = pin_corners(body, edges, distance)?;
        &pinned
    } else {
        body
    };
    let topo = body.topology();
    let mut faces: Vec<FaceId> = Vec::new();
    for e in edges {
        let r = run_of(topo, *e)?;
        if !faces.contains(&r.face) {
            faces.push(r.face);
        }
    }
    let mut changes = Vec::new();
    for slot in &faces {
        let handle = handle_of(body, *slot).ok_or(failed("an extended face cannot be read"))?;
        let surface = topo
            .face(*slot)
            .ok_or(failed("an extended face cannot be read"))?
            .surface
            .clone();
        changes.push((handle, surface));
    }
    let mut sides = Vec::new();
    for (e, f) in crate::offset_ops::free_edges(topo) {
        if !faces.contains(&f) {
            continue;
        }
        let r = run_of(topo, e)?;
        let surface = &topo
            .face(f)
            .ok_or(failed("an extended face cannot be read"))?
            .surface;
        let side = crate::offset_ops::side_surface(surface, &r.curve)
            .ok_or(failed("the face cannot be extended across this edge"))?;
        let side = if edges.contains(&e) {
            moved_out(body, &r, &side, distance)?
        } else {
            side
        };
        sides.push((e, side));
    }
    crate::tweak::tweak_with_sides(body, &changes, &sides)
        .map_err(|e| crate::direct_edit::tweak_failure(e, name))
}

/// Whether corner `v` of extended edge `e` (on face `face`) is also an end
/// of a free edge of another face that is not extended.
fn holds(
    topo: &Topology,
    free: &[(EdgeId, FaceId)],
    edges: &[EdgeId],
    e: EdgeId,
    face: FaceId,
    v: cw_topology::VertexId,
) -> bool {
    topo.vertex_edges(v).into_iter().any(|g| {
        g != e && !edges.contains(&g) && free.iter().any(|(fe, ff)| *fe == g && *ff != face)
    })
}

/// Whether any corner of the extended `edges` is held by another face's
/// free edge left in place.
fn held_corner(topo: &Topology, edges: &[EdgeId]) -> Result<bool, FeatureError> {
    let free = crate::offset_ops::free_edges(topo);
    for e in edges {
        let face = run_of(topo, *e)?.face;
        let edge = topo
            .edge(*e)
            .ok_or(failed("an extended edge does not resolve"))?;
        if [edge.start, edge.end]
            .into_iter()
            .any(|v| holds(topo, &free, edges, *e, face, v))
        {
            return Ok(true);
        }
    }
    Ok(false)
}

/// `body` with each corner of the extended `edges` that a free edge left in
/// place also holds kept where it is: the extended edge's face goes on past
/// it along the face's other edge there, by a new free edge from the corner
/// to a new end of the extended edge (the tweak then puts that end where the
/// new edge's side surface meets the moved one). The extension grows the
/// face beside the corner, never moves the corner the other face holds.
fn pin_corners(body: &BRepBody, edges: &[EdgeId], distance: f64) -> Result<BRepBody, FeatureError> {
    use cw_topology::{CoEdge, CoEdgeId, Edge, Vertex, VertexId};
    let topo = body.topology();
    let free: Vec<(EdgeId, FaceId)> = crate::offset_ops::free_edges(topo);
    let mut parts = topo.parts().clone();
    let bad = || failed("an extended corner cannot be followed");
    for e in edges {
        let run = run_of(topo, *e)?;
        let edge = topo.edge(*e).ok_or_else(bad)?.clone();
        let c_e = *topo.edge_coedges(*e).first().ok_or_else(bad)?;
        let CoEdgeOwner::Loop(l) = topo.coedge(c_e).ok_or_else(bad)?.owner else {
            return Err(bad());
        };
        for (v, at_end) in [(edge.start, false), (edge.end, true)] {
            let p = topo.vertex(v).ok_or_else(bad)?.point;
            // The loop reaches the corner at the run's end or leaves it at
            // the run's start.
            let run_end = (run.end - p).length() <= (run.start - p).length();
            if !holds(topo, &free, edges, *e, run.face, v) {
                continue;
            }
            // The face's other edge at the corner: the loop's neighbour of
            // the extended edge there.
            let list = parts.loops[l.index() as usize].coedges.clone();
            let i = list.iter().position(|c| *c == c_e).ok_or_else(bad)?;
            let j = if run_end {
                (i + 1) % list.len()
            } else {
                (i + list.len() - 1) % list.len()
            };
            let s = parts.coedges[list[j].index() as usize].edge;
            let s_edge = topo.edge(s).ok_or_else(bad)?;
            let other = if s_edge.start == v {
                s_edge.end
            } else {
                s_edge.start
            };
            let q = topo.vertex(other).ok_or_else(bad)?.point;
            let curve = s_edge.curve.as_ref().ok_or_else(bad)?;
            let t = curve.parameter_at_point(p).map_err(|_| bad())?;
            let d1 = curve.evaluate(t, 1).map_err(|_| bad())?.d1;
            let dir = d1.try_normalized().ok_or_else(bad)?;
            let dir = if dir.dot(p - q) < 0.0 { -dir } else { dir };
            let p2 = p + dir * distance;

            let v2 = VertexId::new(parts.vertices.len() as u32);
            let n = EdgeId::new(parts.edges.len() as u32);
            let cn = CoEdgeId::new(parts.coedges.len() as u32);
            parts.vertices.push(Vertex {
                tolerance: None,
                point: p2,
                edges: vec![n],
            });
            parts.edges.push(Edge {
                curve: Some(line_curve(p, p2)?),
                start: v,
                end: v2,
                reversed: false,
                range: None,
                coedge: Some(cn),
                convexity: edge.convexity,
                tolerance: None,
                stored_parameters: None,
                stored_discontinuities: None,
            });
            // The loop runs the new edge toward the corner after the
            // extended edge, away from it before.
            parts.coedges.push(CoEdge {
                edge: n,
                owner: CoEdgeOwner::Loop(l),
                forward: !run_end,
                pcurve: None,
                singular_side: None,
            });
            let ex = &mut parts.edges[e.index() as usize];
            if at_end {
                ex.end = v2;
            } else {
                ex.start = v2;
            }
            for stored in &mut parts.vertices[v.index() as usize].edges {
                if *stored == *e {
                    *stored = n;
                }
            }
            let coedges = &mut parts.loops[l.index() as usize].coedges;
            let at = coedges.iter().position(|c| *c == c_e).ok_or_else(bad)?;
            coedges.insert(if run_end { at + 1 } else { at }, cn);
            for m in coedges.clone() {
                parts.coedges[m.index() as usize].pcurve = None;
            }
        }
    }
    Ok(body.with_edited_topology(Topology::from_parts(parts)))
}

/// The normal of the plane a perpendicular wall from `run` lies in (the
/// run's side surface), when that is a plane.
fn wall_plane(topo: &Topology, run: &Run) -> Result<Vector3, FeatureError> {
    let face = topo
        .face(run.face)
        .ok_or(failed("an extended face cannot be read"))?;
    match crate::offset_ops::side_surface(&face.surface, &run.curve) {
        Some(Surface::Plane(p)) => Ok(p.normal()),
        _ => Err(failed("the face cannot be extended across this edge")),
    }
}

/// The extended edges grouped into chains of runs joined end to start whose
/// perpendicular walls lie in one plane, in loop order, with whether each
/// chain closes on itself.
#[allow(clippy::type_complexity)]
fn wall_chains(
    topo: &Topology,
    edges: &[EdgeId],
) -> Result<Vec<(Vec<(EdgeId, Run)>, bool)>, FeatureError> {
    let plane_of = |r: &Run| -> Option<(Vector3, f64)> {
        let n = wall_plane(topo, r).ok()?.try_normalized()?;
        Some((n, n.dot(r.start - Point3::ORIGIN)))
    };
    let same = |a: &Run, b: &Run| match (plane_of(a), plane_of(b)) {
        (Some((n1, d1)), Some((n2, d2))) => {
            n1.cross(n2).length() <= SMOOTH_TOL
                && (n1.dot(b.start - Point3::ORIGIN) - d1).abs() <= SEW_TOL
                && (n2.dot(a.start - Point3::ORIGIN) - d2).abs() <= SEW_TOL
        }
        _ => false,
    };
    let mut runs: Vec<(EdgeId, Run)> = edges
        .iter()
        .map(|e| run_of(topo, *e).map(|r| (*e, r)))
        .collect::<Result<_, _>>()?;
    let mut out = Vec::new();
    while !runs.is_empty() {
        let mut chain = vec![runs.remove(0)];
        loop {
            let last = &chain[chain.len() - 1].1;
            match runs
                .iter()
                .position(|(_, r)| (r.start - last.end).length() <= SEW_TOL && same(last, r))
            {
                Some(i) => chain.push(runs.remove(i)),
                None => break,
            }
        }
        loop {
            let first = &chain[0].1;
            match runs
                .iter()
                .position(|(_, r)| (r.end - first.start).length() <= SEW_TOL && same(r, first))
            {
                Some(i) => chain.insert(0, runs.remove(i)),
                None => break,
            }
        }
        let closed = chain.len() > 1
            && (chain[chain.len() - 1].1.end - chain[0].1.start).length() <= SEW_TOL;
        out.push((chain, closed));
    }
    Ok(out)
}

/// `side` moved `distance` away from the face of `run`.
fn moved_out(
    body: &BRepBody,
    run: &Run,
    side: &Surface,
    distance: f64,
) -> Result<Surface, FeatureError> {
    let w = outward(body, run, 0.5)?;
    let p = run
        .point(0.5)
        .ok_or(failed("an extended edge cannot be read"))?;
    for d in [distance, -distance] {
        let moved = crate::tweak::offset_surface(side, d)
            .ok_or(failed("the edge's side surface has no exact offset"))?;
        let q = moved
            .parameter_at_point(p)
            .ok()
            .and_then(|uv| moved.evaluate(uv, 0).ok())
            .map(|x| x.point)
            .ok_or(failed("the edge's side surface cannot be read"))?;
        if (q - p).dot(w) > 0.0 {
            return Ok(moved);
        }
    }
    Err(failed("the edge's side surface cannot be moved out"))
}

/// The extended runs grouped by face into chains joined end to start, each
/// chain in loop order, with whether it closes on itself.
fn chains(topo: &Topology, edges: &[EdgeId]) -> Result<Vec<(Vec<Run>, bool)>, FeatureError> {
    let mut runs: Vec<Run> = edges
        .iter()
        .map(|e| run_of(topo, *e))
        .collect::<Result<_, _>>()?;
    let mut out = Vec::new();
    while let Some(seed) = runs.pop() {
        let mut chain = vec![seed];
        // Grow forward, then back.
        loop {
            let end = chain[chain.len() - 1].end;
            let face = chain[0].face;
            match runs
                .iter()
                .position(|r| r.face == face && (r.start - end).length() <= SEW_TOL)
            {
                Some(i) => chain.push(runs.remove(i)),
                None => break,
            }
        }
        loop {
            let start = chain[0].start;
            let face = chain[0].face;
            match runs
                .iter()
                .position(|r| r.face == face && (r.end - start).length() <= SEW_TOL)
            {
                Some(i) => chain.insert(0, runs.remove(i)),
                None => break,
            }
        }
        let closed = (chain[chain.len() - 1].end - chain[0].start).length() <= SEW_TOL;
        out.push((chain, closed));
    }
    Ok(out)
}

/// The curve of a run moved `distance` along `w` (a line) or out from its
/// centre (an arc in the face plane), running the run's way.
fn offset_run(
    run: &Run,
    w0: Vector3,
    w1: Vector3,
    distance: f64,
    normal: Vector3,
) -> Result<(Curve3D, Point3, Point3), FeatureError> {
    let a = run.start + w0 * distance;
    let b = run.end + w1 * distance;
    match &run.curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => Ok((line_curve(a, b)?, a, b)),
        Curve3D::Arc(_) | Curve3D::Circle(_) => {
            let centre = match &run.curve {
                Curve3D::Arc(c) => c.center(),
                Curve3D::Circle(c) => c.center(),
                _ => return Err(failed("an extended edge cannot be offset")),
            };
            // The arc keeps turning the run's way about the face normal.
            let t = run
                .tangent(0.0)
                .ok_or(failed("an extended edge cannot be read"))?;
            let axis = if normal.cross(run.start - centre).dot(t) >= 0.0 {
                normal
            } else {
                -normal
            };
            if (a - centre).length() <= 1e-12 {
                return Err(FeatureError::RequestFailed(
                    "the extension closes an arc on its centre",
                ));
            }
            if (a - b).length() <= SEW_TOL {
                let c = crate::brep_build::arc_curve_full(centre, axis, a)?;
                return Ok((c, a, b));
            }
            Ok((arc_curve(centre, axis, a, b)?, a, b))
        }
        _ => Err(failed("an extended edge cannot be offset")),
    }
}

/// The tangent extension: one new face per chain.
fn tangent(body: &BRepBody, edges: &[EdgeId], distance: f64) -> Result<BRepBody, FeatureError> {
    let topo = body.topology();
    let mut strips: Vec<BRepBody> = Vec::new();
    for (chain, closed) in chains(topo, edges)? {
        let surface = topo
            .face(chain[0].face)
            .ok_or(failed("an extended face cannot be read"))?
            .surface
            .clone();
        let strip = match &surface {
            Surface::Plane(_) => planar_strip(body, &chain, closed, distance)?,
            Surface::Cylinder(c) => cylinder_strip(body, c, &chain, closed, distance)?,
            _ => return Err(failed("the face's surface cannot be continued")),
        };
        strips.push(strip);
    }
    let mut all: Vec<&BRepBody> = vec![body];
    all.extend(strips.iter());
    crate::surface_ops::sew(&all, SEW_TOL)
}

/// The plane region between a chain and the chain moved out.
fn planar_strip(
    body: &BRepBody,
    chain: &[Run],
    closed: bool,
    distance: f64,
) -> Result<BRepBody, FeatureError> {
    let topo = body.topology();
    let normal = face_normal(topo, chain[0].face, chain[0].start)
        .ok_or(failed("an extended face cannot be read"))?;
    let mut dirs = Vec::new();
    for r in chain {
        dirs.push((outward(body, r, 0.0)?, outward(body, r, 1.0)?));
    }
    strip_in_plane(chain, closed, distance, normal, &dirs)
}

/// The plane region (normal `normal`) between a chain and the chain moved
/// `distance` along `dirs` (each run's direction at its start and end):
/// convex corners joined by an arc about the corner, concave ones mitred.
fn strip_in_plane(
    chain: &[Run],
    closed: bool,
    distance: f64,
    normal: Vector3,
    dirs: &[(Vector3, Vector3)],
) -> Result<BRepBody, FeatureError> {
    // The moved pieces, then the joins between consecutive ones.
    let mut moved: Vec<(Curve3D, Point3, Point3, Vector3, Vector3)> = Vec::new();
    for (r, (w0, w1)) in chain.iter().zip(dirs) {
        let (w0, w1) = (*w0, *w1);
        let (c, a, b) = offset_run(r, w0, w1, distance, normal)?;
        moved.push((c, a, b, w0, w1));
    }
    let n = chain.len();
    let joins = if closed { n } else { n - 1 };
    let mut outer: Vec<Curve3D> = Vec::new();
    let mut starts: Vec<Point3> = moved.iter().map(|m| m.1).collect();
    let mut ends: Vec<Point3> = moved.iter().map(|m| m.2).collect();
    let mut corner_arcs: Vec<Option<Curve3D>> = vec![None; n];
    for k in 0..joins {
        let next = (k + 1) % n;
        let vertex = chain[k].end;
        let w_out = moved[k].4;
        let w_in = moved[next].3;
        let turn = w_out.cross(w_in).dot(normal);
        if w_out.cross(w_in).length() <= SMOOTH_TOL && w_out.dot(w_in) > 0.0 {
            continue;
        }
        // At a convex corner (the run turns toward the face, so the moved
        // pieces part) a round join about the corner closes the gap.
        let t_out = chain[k]
            .tangent(1.0)
            .ok_or(failed("an extended edge cannot be read"))?;
        let convex = t_out.dot(w_in) > 0.0;
        if convex {
            let axis = if turn >= 0.0 { normal } else { -normal };
            corner_arcs[k] = Some(rounded_corner(
                vertex,
                axis,
                vertex + w_out * distance,
                vertex + w_in * distance,
            )?);
        } else {
            // A concave corner: the moved lines meet.
            let (Curve3D::Line(_), Curve3D::Line(_)) = (&moved[k].0, &moved[next].0) else {
                return Err(failed(
                    "a concave corner between curved edges cannot be joined",
                ));
            };
            let d1 = (ends[k] - starts[k])
                .try_normalized()
                .ok_or(failed("an extended edge has no length"))?;
            let d2 = (ends[next] - starts[next])
                .try_normalized()
                .ok_or(failed("an extended edge has no length"))?;
            // starts[k] + s d1 = starts[next] + u d2, in the plane.
            let r = starts[next] - starts[k];
            let cross = d1.cross(d2);
            let denom = cross.length_squared();
            if denom <= 1e-24 {
                return Err(failed("the moved edges do not meet"));
            }
            let s = r.cross(d2).dot(cross) / denom;
            let meet = starts[k] + d1 * s;
            ends[k] = meet;
            starts[next] = meet;
        }
    }
    for k in 0..n {
        let piece = match &moved[k].0 {
            Curve3D::Line(_) | Curve3D::InfiniteLine(_) => {
                if (ends[k] - starts[k]).dot(chain[k].end - chain[k].start) <= 0.0 {
                    return Err(FeatureError::RequestFailed(
                        "the extension folds back over the face",
                    ));
                }
                line_curve(starts[k], ends[k])?
            }
            other => other.clone(),
        };
        outer.push(piece);
        if let Some(arc) = &corner_arcs[k] {
            outer.push(arc.clone());
        }
    }
    let inner: Vec<Curve3D> = chain
        .iter()
        .map(|r| r.curve_piece())
        .collect::<Result<_, _>>()?;
    let loops = if closed {
        vec![outer, inner]
    } else {
        // The chain, the cap at its end, the moved chain back, the cap at
        // its start.
        let mut lp = inner;
        lp.push(line_curve(chain[n - 1].end, ends[n - 1])?);
        lp.extend(outer.into_iter().rev());
        lp.push(line_curve(starts[0], chain[0].start)?);
        vec![lp]
    };
    crate::surface_ops::planar_sheet(&loops, Some(normal))
        .ok_or(failed("the extension face cannot be built"))
}

impl Run {
    /// The run's own curve, bounded to the run.
    fn curve_piece(&self) -> Result<Curve3D, FeatureError> {
        match &self.curve {
            Curve3D::Line(_) | Curve3D::InfiniteLine(_) => line_curve(self.start, self.end),
            Curve3D::Arc(_) | Curve3D::Circle(_) => {
                let (centre, normal) = match &self.curve {
                    Curve3D::Arc(c) => (c.center(), c.normal()),
                    Curve3D::Circle(c) => (c.center(), c.normal()),
                    _ => return Err(failed("an extended edge cannot be read")),
                };
                let t = self
                    .tangent(0.0)
                    .ok_or(failed("an extended edge cannot be read"))?;
                let axis = if normal.cross(self.start - centre).dot(t) >= 0.0 {
                    normal
                } else {
                    -normal
                };
                if (self.start - self.end).length() <= SEW_TOL {
                    crate::brep_build::arc_curve_full(centre, axis, self.start)
                } else {
                    arc_curve(centre, axis, self.start, self.end)
                }
            }
            _ => Err(failed("an extended edge cannot be read")),
        }
    }
}

/// A cylinder continued along its axis past an extended circular edge.
fn cylinder_strip(
    body: &BRepBody,
    cylinder: &cw_geom::Cylinder,
    chain: &[Run],
    closed: bool,
    distance: f64,
) -> Result<BRepBody, FeatureError> {
    let (_, axis, _) = cylinder.get_data();
    let axis = axis
        .try_normalized()
        .ok_or(failed("the cylinder has no axis"))?;
    let w = outward(body, &chain[0], 0.5)?;
    // The continuation runs along the axis, away from the face.
    let along = if w.dot(axis) >= 0.0 { axis } else { -axis };
    if w.cross(along).length() > 1e-6 {
        return Err(failed(
            "only a circular edge of a cylinder can be continued",
        ));
    }
    let shift = along * distance;
    sweep_strip(body, chain, closed, shift, Surface::Cylinder(*cylinder))
}

/// The face swept from the chain by `shift`, on `surface`.
fn sweep_strip(
    body: &BRepBody,
    chain: &[Run],
    closed: bool,
    shift: Vector3,
    surface: Surface,
) -> Result<BRepBody, FeatureError> {
    use crate::brep_build::BodyBuilder;
    let _ = body;
    let mut b = BodyBuilder::new()?;
    let shell = b.shell(false, false)?;
    let mut bottom: Vec<(cw_topology::EdgeId, bool)> = Vec::new();
    let mut top: Vec<(cw_topology::EdgeId, bool)> = Vec::new();
    for r in chain {
        let c = r.curve_piece()?;
        let (va, vb) = (b.vertex(r.start), b.vertex(r.end));
        bottom.push((b.edge(c.clone(), va, vb)?, true));
        let moved = moved_curve(&c, shift)?;
        let (ta, tb) = (b.vertex(r.start + shift), b.vertex(r.end + shift));
        top.push((b.edge(moved, ta, tb)?, true));
    }
    let loops = if closed {
        let top_back: Vec<(cw_topology::EdgeId, bool)> =
            top.iter().rev().map(|(e, s)| (*e, !s)).collect();
        vec![bottom, top_back]
    } else {
        let n = chain.len();
        let (e0, e1) = (chain[n - 1].end, chain[0].start);
        let cap_end = {
            let (va, vb) = (b.vertex(e0), b.vertex(e0 + shift));
            b.edge(line_curve(e0, e0 + shift)?, va, vb)?
        };
        let cap_start = {
            let (va, vb) = (b.vertex(e1 + shift), b.vertex(e1));
            b.edge(line_curve(e1 + shift, e1)?, va, vb)?
        };
        let mut lp = bottom;
        lp.push((cap_end, true));
        lp.extend(top.iter().rev().map(|(e, s)| (*e, !s)));
        lp.push((cap_start, true));
        vec![lp]
    };
    // The face lies on the left of its loops about the surface normal: the
    // chain runs with the face on its left when the normal is along T × S.
    let t = chain[0]
        .tangent(0.5)
        .ok_or(failed("an extended edge cannot be read"))?;
    let mid = chain[0]
        .point(0.5)
        .ok_or(failed("an extended edge cannot be read"))?;
    let n = surface
        .normal_at_point(mid + shift * 0.5)
        .map_err(|_| failed("the extension surface cannot be read"))?;
    let loops = if n.dot(t.cross(shift)) < 0.0 {
        loops
            .into_iter()
            .map(|lp| lp.into_iter().rev().map(|(e, s)| (e, !s)).collect())
            .collect()
    } else {
        loops
    };
    b.face(shell, surface, &loops)?;
    let mut topo = b.finish()?;
    for f in &mut topo.parts_mut().faces {
        f.sides = cw_topology::FaceSides::Sheet;
    }
    Ok(BRepBody::from_built_topology(topo))
}

/// `curve` moved by `shift` (lines and arcs exactly).
fn moved_curve(curve: &Curve3D, shift: Vector3) -> Result<Curve3D, FeatureError> {
    let mut out = curve.clone();
    out.transform_by(&cw_math::Matrix4::from_translation(shift))
        .map_err(|_| failed("an edge curve cannot be moved"))?;
    Ok(out)
}

/// The perpendicular extension: one wall per extended edge, swept along
/// the face normal by the signed distance.
fn perpendicular(
    body: &BRepBody,
    edges: &[EdgeId],
    distance: f64,
) -> Result<BRepBody, FeatureError> {
    let topo = body.topology();
    let mut walls: Vec<BRepBody> = Vec::new();
    // Runs joined end to start whose walls lie in one plane make one face,
    // offset in that plane along the face normal.
    let mut rest: Vec<EdgeId> = Vec::new();
    for (chain, closed) in wall_chains(topo, edges)? {
        if chain.len() < 2 {
            rest.extend(chain.iter().map(|(e, _)| *e));
            continue;
        }
        let runs: Vec<Run> = chain.iter().map(|(_, r)| r.clone()).collect();
        let sign = distance.signum();
        let mut dirs = Vec::new();
        for r in &runs {
            let n0 = face_normal(topo, r.face, r.start)
                .ok_or(failed("an extended face cannot be read"))?;
            let n1 = face_normal(topo, r.face, r.end)
                .ok_or(failed("an extended face cannot be read"))?;
            dirs.push((n0 * sign, n1 * sign));
        }
        let plane = wall_plane(topo, &runs[0])?;
        walls.push(strip_in_plane(&runs, closed, distance.abs(), plane, &dirs)?);
    }
    for e in &rest {
        let r = run_of(topo, *e)?;
        let face = topo
            .face(r.face)
            .ok_or(failed("an extended face cannot be read"))?;
        let side = crate::offset_ops::side_surface(&face.surface, &r.curve)
            .ok_or(failed("the face cannot be extended across this edge"))?;
        let n0 =
            face_normal(topo, r.face, r.start).ok_or(failed("an extended face cannot be read"))?;
        let n1 =
            face_normal(topo, r.face, r.end).ok_or(failed("an extended face cannot be read"))?;
        if n0.cross(n1).length() > SMOOTH_TOL {
            return Err(failed("the face normal turns along the edge"));
        }
        let closed = (r.start - r.end).length() <= SEW_TOL;
        walls.push(sweep_strip(
            body,
            std::slice::from_ref(&r),
            closed,
            n0 * distance,
            side,
        )?);
    }
    let mut all: Vec<&BRepBody> = vec![body];
    all.extend(walls.iter());
    crate::surface_ops::sew(&all, SEW_TOL)
}

/// The kernel's rounded corner about `center` from `a` to `b`, turning about `axis`: the
/// projection onto the sphere about the corner through `a` of the cubic between the moved
/// edges, which the kernel holds as a line in the sphere's parameters (and evaluates as
/// such) with its cubic approximation.
///
/// - **Sphere:** centred on the corner, its radius `|center − a|`, its zero direction
///   `(center − a)/radius` and its pole `axis`.
/// - **Parameter-space line:** from the sphere's parameters of `a` to those of `b`, over
///   `[0, |b − a|]`.
/// - **Curve:** the kernel's cubic approximation of that curve on the sphere to `1e-3`.
fn rounded_corner(
    center: Point3,
    axis: Vector3,
    a: Point3,
    b: Point3,
) -> Result<Curve3D, FeatureError> {
    use cw_geom::kernel::spline_curve::Bs3;
    use cw_geom::kernel::surface::KernelSurface;
    let bad = || failed("a rounded corner cannot be built");
    let axis = axis
        .try_normalized()
        .ok_or(failed("an arc axis has no direction"))?;
    let d = [center.x - a.x, center.y - a.y, center.z - a.z];
    let radius = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if radius <= 0.0 {
        return Err(failed("an arc has no radius"));
    }
    let zero_dir = Vector3::new(d[0] / radius, d[1] / radius, d[2] / radius);
    let sphere = KernelSurface::Sphere {
        centre: [center.x, center.y, center.z],
        radius,
        uv_oridir: [zero_dir.x, zero_dir.y, zero_dir.z],
        pole_dir: [axis.x, axis.y, axis.z],
        reverse_v: false,
    };
    let p0 = sphere.param([a.x, a.y, a.z], None);
    let p1 = sphere.param([b.x, b.y, b.z], None);
    let c = [b.x - a.x, b.y - a.y, b.z - a.z];
    let chord = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
    let line = Bs3 {
        degree: 1,
        knots: vec![0.0, 0.0, chord, chord],
        points: vec![[p0[0], p0[1], 0.0], [p1[0], p1[1], 0.0]],
        weights: None,
        periodic: false,
    };
    let (bs, fit_err) = cw_law::parcur::ParCurve::new(sphere, line.clone())
        .approximate(1e-3)
        .map_err(|_| bad())?
        .ok_or_else(bad)?;
    let pts: Vec<Point3> = bs
        .points
        .iter()
        .map(|p| Point3::new(p[0], p[1], p[2]))
        .collect();
    let approx = cw_nurbs::NurbsCurve::create_non_rational(&pts, bs.degree, &bs.knots, false)
        .map_err(|_| bad())?;
    Ok(Curve3D::Projected(Box::new(
        cw_geom::ProjectedCurve3D::new(center, radius, zero_dir, axis, line, approx, fit_err),
    )))
}
