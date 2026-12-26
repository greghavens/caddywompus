//! `surface_ops.rs`: the computes of the surface utilities: surface delete
//! face, unstitch, stitch, patch and reverse normal.
//!
//! - **Surface delete face** removes the faces and leaves the rest as an
//!   open sheet (no healing).
//! - **Unstitch** takes faces out of their body: each becomes its own sheet
//!   body (in the body's face order); the faces left keep the body, as an
//!   open sheet, and a body left with no face goes.
//! - **Stitch** sews sheets whose free edges meet within the tolerance into
//!   one body: matching edges become one, the faces are turned to agree, and
//!   a closed result is a solid with its normals out.
//! - **Patch** fills a closed planar boundary with a planar sheet face.
//! - **Reverse normal** turns every face of the surface bodies over.

use cw_brep::BRepBody;
use cw_geom::{Curve3D, Plane, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, EdgeId, FaceId, FaceSides, VertexId};

use crate::body_ops::{BodyOutcome, InputSnapshot, connected_face_groups, keep_faces};
use crate::brep_build::BodyBuilder;
use crate::error::FeatureError;

/// The body owning a face among the captured bodies (the one body holding
/// it).
pub(crate) fn owner_of(inputs: &InputSnapshot, face: FaceId) -> Option<BodyId> {
    let mut owners = inputs
        .bodies()
        .iter()
        .filter(|(_, b)| b.face(face).is_some());
    let (owner, _) = owners.next()?;
    owners.next().is_none().then_some(*owner)
}

/// Faces grouped by their owning body, in first-seen order.
pub(crate) fn faces_by_owner(
    inputs: &InputSnapshot,
    faces: &[FaceId],
) -> Vec<(BodyId, Vec<FaceId>)> {
    let mut groups: Vec<(BodyId, Vec<FaceId>)> = Vec::new();
    for face in faces {
        let Some(owner) = owner_of(inputs, *face) else {
            continue;
        };
        match groups.iter_mut().find(|(o, _)| *o == owner) {
            Some((_, f)) => {
                if !f.contains(face) {
                    f.push(*face);
                }
            }
            None => groups.push((owner, vec![*face])),
        }
    }
    groups
}

/// The surface delete face compute: each owning body keeps its other faces
/// as an open sheet; a body left with no face goes. `None` when no face
/// resolves.
pub(crate) fn plan_surface_delete(inputs: &InputSnapshot, faces: &[FaceId]) -> Option<BodyOutcome> {
    let groups = faces_by_owner(inputs, faces);
    if groups.is_empty() {
        return None;
    }
    let mut outcome = BodyOutcome::default();
    for (owner, deleted) in groups {
        let body = inputs.body(owner)?;
        let kept: Vec<FaceId> = body
            .faces()
            .into_iter()
            .filter(|f| !deleted.contains(f))
            .collect();
        if kept.is_empty() {
            outcome.removed.push(owner);
        } else {
            outcome
                .bodies
                .push((Some(owner), keep_faces(body, &kept, true)));
        }
    }
    Some(outcome)
}

/// The unstitch compute: per owning body, the faces taken out (all of them
/// for a whole-body entry) each become a sheet body, in the body's face
/// order; the faces left keep the body as an open sheet (one body per
/// connected group, the first keeping the identity). `None` when nothing
/// resolves.
pub(crate) fn plan_unstitch(
    inputs: &InputSnapshot,
    faces: &[FaceId],
    bodies: &[BodyId],
) -> Option<BodyOutcome> {
    let mut groups = faces_by_owner(inputs, faces);
    for b in bodies {
        let Some(g) = inputs.body(*b) else {
            continue;
        };
        let all = g.faces();
        match groups.iter_mut().find(|(o, _)| o == b) {
            Some((_, f)) => *f = all,
            None => groups.push((*b, all)),
        }
    }
    if groups.is_empty() {
        return None;
    }
    let mut kept_bodies = Vec::new();
    let mut new_bodies = Vec::new();
    let mut removed = Vec::new();
    for (owner, taken) in groups {
        let body = inputs.body(owner)?;
        let all = body.faces();
        let kept: Vec<FaceId> = all.iter().copied().filter(|f| !taken.contains(f)).collect();
        if kept.is_empty() {
            removed.push(owner);
        } else {
            for (i, group) in connected_face_groups(body, &kept).into_iter().enumerate() {
                let piece = keep_faces(body, &group, true);
                if i == 0 {
                    kept_bodies.push((Some(owner), piece));
                } else {
                    new_bodies.push((None, piece));
                }
            }
        }
        for f in all.iter().filter(|f| taken.contains(f)) {
            new_bodies.push((None, keep_faces(body, &[*f], true)));
        }
    }
    let mut outcome = BodyOutcome {
        removed,
        ..BodyOutcome::default()
    };
    outcome.bodies.extend(kept_bodies);
    outcome.bodies.extend(new_bodies);
    Some(outcome)
}

/// The reverse normal compute: every face of each surface body turned over.
/// `None` when no body resolves.
pub(crate) fn plan_reverse_normal(
    inputs: &InputSnapshot,
    bodies: &[BodyId],
) -> Option<BodyOutcome> {
    let mut outcome = BodyOutcome::default();
    for b in bodies {
        let Some(g) = inputs.body(*b) else {
            continue;
        };
        let mut turned = g.clone();
        for f in g.faces() {
            turned.reverse_face_sense(f);
        }
        outcome.bodies.push((Some(*b), turned));
    }
    (!outcome.bodies.is_empty()).then_some(outcome)
}

/// One face's boundary use of an edge: the curve as run, and its ends.
struct EdgeUse {
    curve: Curve3D,
    start: Point3,
    end: Point3,
    mid: Point3,
    /// Whether the curve runs from `start` to `end`.
    along: bool,
    /// Whether the edge closes on itself (one vertex at both ends).
    closed: bool,
    /// The way the use runs at `mid`.
    dir: Vector3,
}

/// One face to sew: its surface, sense and loops.
struct SewFace {
    surface: Surface,
    reversed: bool,
    loops: Vec<Vec<EdgeUse>>,
}

/// The faces of a body as sewing input.
fn sew_faces(body: &BRepBody) -> Result<Vec<SewFace>, FeatureError> {
    let bad = || FeatureError::InternalValidation("a stitched face cannot be read");
    let topo = body.topology();
    let mut out = Vec::new();
    for h in body.faces() {
        let slot = body.face_slot(h).ok_or_else(bad)?;
        let face = topo.face(slot).ok_or_else(bad)?;
        let mut loops = Vec::new();
        for l in topo.face_loops(slot) {
            let mut uses = Vec::new();
            for c in topo.loop_coedges(*l) {
                let coedge = topo.coedge(*c).ok_or_else(bad)?;
                let edge = topo.edge(coedge.edge).ok_or_else(bad)?;
                let curve = edge.curve.clone().ok_or_else(bad)?;
                let range = edge.parameter_range().ok_or_else(bad)?;
                let at = |t: f64| curve.evaluate(t, 0).map(|d| d.point).map_err(|_| bad());
                let along = coedge.forward != edge.reversed;
                let closed = edge.start == edge.end;
                // A closed edge is met at its vertex; its middle is half a
                // turn on from there, whatever the curve's parameter start.
                let (a, b, tm) = if closed {
                    let v = topo.vertex(edge.start).ok_or_else(bad)?.point;
                    let span = range.end - range.start;
                    let t0 = curve.parameter_at_point(v).map_err(|_| bad())?;
                    let mut tm = t0 + 0.5 * span;
                    if tm > range.end {
                        tm -= span;
                    }
                    (v, v, tm)
                } else {
                    (
                        at(range.start)?,
                        at(range.end)?,
                        0.5 * (range.start + range.end),
                    )
                };
                let mid = at(tm)?;
                let d1 = curve.evaluate(tm, 1).map_err(|_| bad())?.d1;
                let (start, end) = if along { (a, b) } else { (b, a) };
                uses.push(EdgeUse {
                    curve,
                    start,
                    end,
                    mid,
                    along,
                    closed,
                    dir: if along { d1 } else { -d1 },
                });
            }
            loops.push(uses);
        }
        out.push(SewFace {
            surface: face.surface.clone(),
            reversed: face.reversed,
            loops,
        });
    }
    Ok(out)
}

/// Splits each straight edge use at the corners of other uses lying inside
/// it, so a face's edge that only part of a neighbour's edge meets is sewn
/// along that part (the T-junction where one face ends partway along
/// another's edge).
fn split_at_corners(faces: &mut [SewFace], tol: f64) -> Result<(), FeatureError> {
    let corners: Vec<Point3> = faces
        .iter()
        .flat_map(|f| f.loops.iter().flatten())
        .flat_map(|u| [u.start, u.end])
        .collect();
    for face in faces.iter_mut() {
        for lp in &mut face.loops {
            let mut out: Vec<EdgeUse> = Vec::with_capacity(lp.len());
            for u in lp.drain(..) {
                let straight = matches!(u.curve, Curve3D::Line(_) | Curve3D::InfiniteLine(_));
                let chord = u.end - u.start;
                let len = chord.length();
                if u.closed || !straight || len <= 2.0 * tol {
                    out.push(u);
                    continue;
                }
                let d = chord * (1.0 / len);
                let mut cuts: Vec<f64> = corners
                    .iter()
                    .filter_map(|p| {
                        let s = (*p - u.start).dot(d);
                        let off = (*p - (u.start + d * s)).length();
                        (off <= tol && s > tol && s < len - tol).then_some(s)
                    })
                    .collect();
                if cuts.is_empty() {
                    out.push(u);
                    continue;
                }
                cuts.sort_by(f64::total_cmp);
                cuts.dedup_by(|a, b| (*a - *b).abs() <= tol);
                let mut stops = vec![u.start];
                stops.extend(cuts.iter().map(|s| u.start + d * *s));
                stops.push(u.end);
                for w in stops.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    out.push(EdgeUse {
                        curve: crate::brep_build::line_curve(a, b)?,
                        start: a,
                        end: b,
                        mid: a + (b - a) * 0.5,
                        along: true,
                        closed: false,
                        dir: b - a,
                    });
                }
            }
            *lp = out;
        }
    }
    Ok(())
}

/// Sews sheet bodies within `tolerance`.
///
/// # Errors
/// Code 2 when the sewn faces do not form a valid body.
pub(crate) fn sew(sheets: &[&BRepBody], tolerance: f64) -> Result<BRepBody, FeatureError> {
    let mut faces = Vec::new();
    for s in sheets {
        faces.extend(sew_faces(s)?);
    }
    let tol = tolerance.max(1e-9);
    split_at_corners(&mut faces, tol)?;
    // Shared vertices and edges.
    let mut points: Vec<Point3> = Vec::new();
    let mut vertex_gaps = Vec::<f64>::new();
    let mut vertex_of = |p: Point3| -> usize {
        if let Some(i) = points.iter().position(|q| (*q - p).length() <= tol) {
            vertex_gaps[i] = vertex_gaps[i].max(points[i].distance_to(p));
            return i;
        }
        vertex_gaps.push(0.);
        points.push(p);
        points.len() - 1
    };
    // Each use: (face, loop, index) → (edge key, sense on the key's curve).
    struct KeyEdge {
        a: usize,
        b: usize,
        mid: Point3,
        /// The curve, running from vertex `a` to vertex `b`.
        curve: Curve3D,
        /// The way the curve runs at `mid`.
        dir: Vector3,
        /// How many face uses the edge has.
        uses: usize,
        gap: f64,
    }
    let mut edges: Vec<KeyEdge> = Vec::new();
    let mut use_keys: Vec<Vec<Vec<(usize, bool)>>> = Vec::new();
    for face in &faces {
        let mut fl = Vec::new();
        for lp in &face.loops {
            let mut ul = Vec::new();
            for u in lp {
                let (va, vb) = (vertex_of(u.start), vertex_of(u.end));
                let found = edges.iter().position(|e| {
                    ((e.a == va && e.b == vb) || (e.a == vb && e.b == va))
                        && (e.mid - u.mid).length() <= tol
                });
                let (k, sense) = match found {
                    // A closed edge's ends coincide: its sense is read from
                    // the way it runs.
                    Some(k) if u.closed => {
                        edges[k].uses += 1;
                        (k, u.dir.dot(edges[k].dir) > 0.0)
                    }
                    Some(k) => {
                        edges[k].uses += 1;
                        (k, edges[k].a == va && edges[k].b == vb)
                    }
                    None if u.closed => {
                        edges.push(KeyEdge {
                            a: va,
                            b: vb,
                            mid: u.mid,
                            curve: u.curve.clone(),
                            dir: if u.along { u.dir } else { -u.dir },
                            uses: 1,
                            gap: 0.,
                        });
                        (edges.len() - 1, u.along)
                    }
                    None => {
                        let curve = if u.along {
                            u.curve.clone()
                        } else {
                            reversed_curve(&u.curve)?
                        };
                        edges.push(KeyEdge {
                            a: va,
                            b: vb,
                            mid: u.mid,
                            curve,
                            dir: u.dir,
                            uses: 1,
                            gap: 0.,
                        });
                        (edges.len() - 1, true)
                    }
                };
                let edge = &mut edges[k];
                edge.gap = edge.gap.max(edge.mid.distance_to(u.mid));
                // The surface frame may have rounded its origin independently
                // of the trimming curves. Include the actual normal distance.
                if edge.uses > 1 {
                    let distance = face.surface.distance_to(edge.mid);
                    if distance <= tol + cw_math::tolerance::kernel::RESMCH {
                        edge.gap = edge.gap.max(distance);
                    }
                }
                ul.push((k, sense));
            }
            fl.push(ul);
        }
        use_keys.push(fl);
    }
    // Turn faces to agree: neighbours across an edge run it opposite ways.
    let n = faces.len();
    let mut flip: Vec<Option<bool>> = vec![None; n];
    for seed in 0..n {
        if flip[seed].is_some() {
            continue;
        }
        flip[seed] = Some(false);
        let mut stack = vec![seed];
        while let Some(f) = stack.pop() {
            let ff = flip[f].unwrap_or(false);
            for lp in &use_keys[f] {
                for (k, s) in lp {
                    let s = *s != ff;
                    for g in 0..n {
                        if g == f || flip[g].is_some() {
                            continue;
                        }
                        for gl in &use_keys[g] {
                            if let Some((_, gs)) = gl.iter().find(|(gk, _)| gk == k) {
                                flip[g] = Some(*gs == s);
                                stack.push(g);
                                break;
                            }
                        }
                    }
                }
            }
        }
    }
    let closed = edges.iter().all(|e| e.uses == 2);
    let build = |turn_all: bool| -> Result<BRepBody, FeatureError> {
        let mut b = BodyBuilder::new()?;
        let vids: Vec<VertexId> = points.iter().map(|p| b.vertex(*p)).collect();
        let mut eids: Vec<EdgeId> = Vec::with_capacity(edges.len());
        for e in &edges {
            eids.push(b.edge(e.curve.clone(), vids[e.a], vids[e.b])?);
        }
        let shell = b.shell(closed, false)?;
        for (i, face) in faces.iter().enumerate() {
            let turn = flip[i].unwrap_or(false) != turn_all;
            let loops: Vec<Vec<(EdgeId, bool)>> = use_keys[i]
                .iter()
                .map(|lp| {
                    let mut l: Vec<(EdgeId, bool)> =
                        lp.iter().map(|(k, s)| (eids[*k], *s != turn)).collect();
                    if turn && l.len() > 1 {
                        l[1..].reverse();
                    }
                    l
                })
                .collect();
            let fid = b.face(shell, face.surface.clone(), &loops)?;
            if face.reversed != turn {
                b.reverse_face(fid)?;
            }
        }
        // Only the seams that actually moved need a stored radius.
        for (&v, &gap) in vids.iter().zip(&vertex_gaps) {
            b.vertex_gap(v, gap);
        }
        for (&e, k) in eids.iter().zip(&edges) {
            if k.uses > 1 {
                b.edge_gap(e, k.gap.max(vertex_gaps[k.a]).max(vertex_gaps[k.b]));
            }
        }
        let mut topo = b.finish()?;
        if !closed {
            for f in &mut topo.parts_mut().faces {
                f.sides = FaceSides::Sheet;
            }
        }
        Ok(BRepBody::from_built_topology(topo))
    };
    let body = build(false)?;
    if closed {
        // A closed result has its normals out: a point just behind a face
        // lies inside.
        if let Some(probe) = inner_probe(&body)
            && !crate::copy_ops::point_inside(&body, probe)
        {
            return build(true);
        }
    }
    Ok(body)
}

/// A point just behind the first face of a body (against its normal).
fn inner_probe(body: &BRepBody) -> Option<Point3> {
    use cw_math::eval::SurfaceEvaluator;
    let f = *body.faces().first()?;
    let eval = body.face_evaluator(f)?;
    let r = eval.parametric_range();
    let mid = cw_math::Point2::new(0.5 * (r.min.x + r.max.x), 0.5 * (r.min.y + r.max.y));
    let p = eval.evaluate(mid, 0).ok()?.point;
    let n = eval.normal_at_parameter(mid).ok()?;
    let (lo, hi) = crate::body_ops::extent(body);
    Some(p - n * (1e-4 * (hi - lo).length().max(1.0)))
}

/// A curve run the other way (lines and arcs exactly; others through their
/// NURBS form).
fn reversed_curve(curve: &Curve3D) -> Result<Curve3D, FeatureError> {
    let bad = || FeatureError::InternalValidation("an edge curve cannot be reversed");
    let range = curve.parameter_range();
    let a = curve.evaluate(range.start, 0).map_err(|_| bad())?.point;
    let b = curve.evaluate(range.end, 0).map_err(|_| bad())?.point;
    match curve {
        Curve3D::Line(_) => crate::brep_build::line_curve(b, a),
        _ => {
            let mut nurbs = curve.as_nurbs_curve().map_err(|_| bad())?;
            nurbs.reverse();
            Ok(Curve3D::Nurbs(nurbs))
        }
    }
}

/// A planar sheet face over closed loops of curves: the first loop is the
/// outer one; its normal is the plane's. `None` when the loops are not
/// closed or not planar.
pub(crate) fn planar_sheet(
    loops: &[Vec<Curve3D>],
    normal_hint: Option<Vector3>,
) -> Option<BRepBody> {
    let mut b = BodyBuilder::new().ok()?;
    let shell = b.shell(false, false).ok()?;
    let mut built: Vec<Vec<(EdgeId, bool)>> = Vec::new();
    let mut samples: Vec<Vec<Point3>> = Vec::new();
    for lp in loops {
        let mut uses = Vec::new();
        let mut pts = Vec::new();
        let mut end: Option<Point3> = None;
        for c in lp {
            let r = c.parameter_range();
            let a = c.evaluate(r.start, 0).ok()?.point;
            let z = c.evaluate(r.end, 0).ok()?.point;
            let along = match end {
                None => true,
                Some(e) => (a - e).length() <= 1e-6 || (z - e).length() > 1e-6,
            };
            let (s, t) = if along { (a, z) } else { (z, a) };
            let (vs, vt) = (b.vertex(s), b.vertex(t));
            let (va, vz) = if along { (vs, vt) } else { (vt, vs) };
            let e = b.edge(c.clone(), va, vz).ok()?;
            uses.push((e, along));
            for k in 0..16 {
                let tt = r.start + (r.end - r.start) * f64::from(k) / 16.0;
                pts.push(c.evaluate(tt, 0).ok()?.point);
            }
            if !along {
                let n = pts.len();
                pts[n - 16..].reverse();
            }
            end = Some(t);
        }
        built.push(uses);
        samples.push(pts);
    }
    let outer = samples.first()?;
    let (newell, centre) = crate::body_ops::newell(outer);
    if newell.length() <= 1e-12 {
        return None;
    }
    let mut n = newell.normalized();
    if samples
        .iter()
        .flatten()
        .any(|p| (*p - centre).dot(n).abs() > 1e-7)
    {
        return None;
    }
    // The outer loop runs counter-clockwise about the face normal, the holes
    // the other way; the sheet takes the hinted side when there is one.
    let flip_all = normal_hint.is_some_and(|h| h.dot(n) < 0.0);
    if flip_all {
        n = -n;
    }
    let mut loops_out = Vec::new();
    for (i, mut uses) in built.into_iter().enumerate() {
        let pts = &samples[i];
        let (nw, _) = crate::body_ops::newell(pts);
        let ccw = nw.dot(n) > 0.0;
        let want_ccw = i == 0;
        if ccw != want_ccw {
            uses.reverse();
            for u in &mut uses {
                u.1 = !u.1;
            }
        }
        loops_out.push(uses);
    }
    let plane = Plane::create(centre, n).ok()?;
    b.face(shell, Surface::Plane(plane), &loops_out).ok()?;
    let mut topo = b.finish().ok()?;
    for f in &mut topo.parts_mut().faces {
        f.sides = FaceSides::Sheet;
    }
    Some(BRepBody::from_built_topology(topo))
}

#[cfg(test)]
mod seam_tests {
    use super::*;

    fn square(x: f64, z: f64) -> BRepBody {
        let corners = [
            Point3::new(x, 0., z),
            Point3::new(x + 1., 0., z),
            Point3::new(x + 1., 1., z),
            Point3::new(x, 1., z),
        ];
        let edges = (0..4)
            .map(|i| crate::brep_build::line_curve(corners[i], corners[(i + 1) % 4]).unwrap())
            .collect();
        planar_sheet(&[edges], Some(Vector3::Z)).unwrap()
    }

    #[test]
    fn stitch_records_the_mismatch_only_on_the_join() {
        let gap = 0.0001;
        let body = sew(&[&square(0., 0.), &square(1., gap)], 0.01).unwrap();
        let topo = body.topology();
        let parts = topo.parts();
        let edges: Vec<_> = parts.edges.iter().filter_map(|e| e.tolerance).collect();
        let vertices: Vec<_> = parts.vertices.iter().filter_map(|v| v.tolerance).collect();
        assert_eq!(edges.len(), 1);
        assert!((edges[0] - gap).abs() < 1e-12);
        assert_eq!(vertices, [gap, gap]);
        assert!(
            !cw_topology::validity::check(topo)
                .iter()
                .any(|err| matches!(
                    err,
                    cw_topology::TopologyError::CoEdgeOffFace { .. }
                        | cw_topology::TopologyError::VertexToleranceTooSmall { .. }
                ))
        );
    }
}
