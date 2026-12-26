//! Where two solids touch over an area, for any surface kinds: the sheet part of a
//! non-regularized intersection of two solids that share no volume.
//!
//! Two solids touch over an area where a face of one lies on a face of the other and the
//! two face away from each other (their outward normals are opposite). For every such
//! pair the touching region is the part of the plane, cylinder, cone, sphere, torus or
//! spline surface they share that lies inside both faces. Its boundary is made of pieces
//! of the two faces' own edges:
//!
//! 1. every edge of the first face is cut where it crosses the second face's boundary,
//!    and a piece is kept when the material of the first face next to it lies on the
//!    second face (a piece running along the second face's boundary is kept only when
//!    both faces lie on the same side of it);
//! 2. every edge of the second face is cut the same way and a piece is kept when it runs
//!    strictly inside the first face; its direction is turned round, because the second
//!    face's loops run the other way about the shared normal;
//! 3. the kept pieces are chained end to end into loops of a face on the first face's
//!    surface, with the first face's orientation.
//!
//! Seam edges (an edge a face uses twice) bound nothing and are left out. Faces that
//! share an edge piece belong to one lump; every other face is a lump of its own. Every
//! shell of the sheet is open.

use cw_geom::{Arc3D, Curve3D, EllipticalArc3D, Line3D};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};
use cw_topology::{FaceId, Topology, VertexId};

use crate::body::BRepBody;
use crate::conventions::KERNEL_POINT_TOL;
use crate::error::BRepError;
use crate::face_eval::{FaceEvaluator, FaceLocation};
use crate::prism::Outcome;

/// How far apart two surfaces may be at a sample point and still count as one surface,
/// in centimetres.
const COINCIDENCE_TOL: f64 = KERNEL_POINT_TOL;

/// The samples per edge that look for crossings before bisection narrows them.
const SAMPLES: usize = 64;

/// The bisection steps that narrow a crossing (each halves the parameter interval).
const BISECTIONS: usize = 60;

/// The distance into a face's material at which the side test of a boundary piece looks,
/// in centimetres: well above the point tolerance, well below any feature size.
const SIDE_STEP: f64 = 1e-4;

/// The sample grid per surface direction of the coincidence test.
const GRID: usize = 5;

/// A piece of an edge curve between two of its parameters, running from `t0` to `t1`
/// along the loop (`t1` may be below `t0` for a piece used against the curve).
#[derive(Clone, Debug)]
struct Piece {
    curve: Curve3D,
    t0: f64,
    t1: f64,
}

impl Piece {
    fn at(&self, t: f64) -> Option<Point3> {
        self.curve.evaluate(t, 0).ok().map(|d| d.point)
    }

    fn start(&self) -> Option<Point3> {
        self.at(self.t0)
    }

    fn end(&self) -> Option<Point3> {
        self.at(self.t1)
    }

    fn mid(&self) -> Option<Point3> {
        self.at(0.5 * (self.t0 + self.t1))
    }

    fn reversed(&self) -> Self {
        Self {
            curve: self.curve.clone(),
            t0: self.t1,
            t1: self.t0,
        }
    }

    /// Whether the piece closes on itself (a whole circle, ellipse or closed spline).
    fn is_closed(&self) -> bool {
        match (self.start(), self.end()) {
            (Some(a), Some(b)) => a.distance_to(b) <= KERNEL_POINT_TOL,
            _ => false,
        }
    }
}

/// The boundary pieces of a face in loop order, seams left out: one piece per co-edge,
/// running the way the co-edge runs.
fn face_pieces(body: &BRepBody, face: FaceId) -> Vec<Piece> {
    let topo = body.topology();
    let Some(slot) = body.face_slot(face) else {
        return Vec::new();
    };
    let mut uses: std::collections::HashMap<u32, usize> = std::collections::HashMap::new();
    for &l in topo.face_loops(slot) {
        for &c in topo.loop_coedges(l) {
            if let Some(co) = topo.coedge(c) {
                *uses.entry(co.edge.index()).or_default() += 1;
            }
        }
    }
    let mut out = Vec::new();
    for &l in topo.face_loops(slot) {
        for &c in topo.loop_coedges(l) {
            let Some(co) = topo.coedge(c) else { continue };
            if uses.get(&co.edge.index()).copied().unwrap_or(0) > 1 {
                continue;
            }
            let Some(edge) = topo.edge(co.edge) else {
                continue;
            };
            let Some(curve) = edge.curve.as_ref() else {
                continue;
            };
            let range = curve.parameter_range();
            if !range.is_bounded() {
                continue;
            }
            let (t0, t1) = if co.forward {
                (range.start, range.end)
            } else {
                (range.end, range.start)
            };
            out.push(Piece {
                curve: curve.clone(),
                t0,
                t1,
            });
        }
    }
    out
}

/// The point of the face's surface nearest `p`, with the face normal there.
fn surface_point(eval: &FaceEvaluator<'_>, p: Point3) -> Option<(Point3, Vector3)> {
    let uv = eval.parameter_at_point(p).ok()?;
    let q = eval.evaluate(uv, 0).ok()?.point;
    let n = eval.normal_at_parameter(uv).ok()?;
    Some((q, n))
}

/// Whether the two faces lie on one surface and face away from each other: points
/// spread over each face's parameter box land on the other surface, with the normals
/// opposite there.
fn touching(a: &FaceEvaluator<'_>, b: &FaceEvaluator<'_>) -> bool {
    let mut seen_common = false;
    for (one, two) in [(a, b), (b, a)] {
        let bbox = one.parametric_range();
        let (lo, hi) = (bbox.min, bbox.max);
        if !(lo.x.is_finite() && lo.y.is_finite() && hi.x.is_finite() && hi.y.is_finite()) {
            return false;
        }
        let mut any = false;
        for i in 0..GRID {
            for j in 0..GRID {
                let s = (i as f64 + 0.5) / GRID as f64;
                let t = (j as f64 + 0.5) / GRID as f64;
                let uv = Point2::new(lo.x + s * (hi.x - lo.x), lo.y + t * (hi.y - lo.y));
                let Ok(d) = one.evaluate(uv, 0) else {
                    continue;
                };
                let Ok(n1) = one.normal_at_parameter(uv) else {
                    continue;
                };
                let Some((q, n2)) = surface_point(two, d.point) else {
                    return false;
                };
                if q.distance_to(d.point) > COINCIDENCE_TOL {
                    return false;
                }
                if n1.dot(n2) > -0.5 {
                    return false;
                }
                any = true;
            }
        }
        seen_common |= any;
    }
    seen_common
}

/// The model point a short step into a face's material from a point of its boundary
/// piece, back on the face's surface: the material lies to the left of a loop piece
/// about the face normal.
fn step_inside(eval: &FaceEvaluator<'_>, piece: &Piece, t: f64) -> Option<Point3> {
    let d = piece.curve.evaluate(t, 1).ok()?;
    let mut tangent = d.d1;
    if piece.t1 < piece.t0 {
        tangent = -tangent;
    }
    let (_, n) = surface_point(eval, d.point)?;
    let left = n.cross(tangent);
    let len = left.length();
    if !(len.is_finite() && len > 0.0) {
        return None;
    }
    let moved = d.point + left * (SIDE_STEP / len);
    surface_point(eval, moved).map(|(q, _)| q)
}

/// The parameter in `[lo, hi]` where `test` changes, `test(lo)` being `from`.
fn bisect(mut lo: f64, mut hi: f64, from: bool, test: &dyn Fn(f64) -> bool) -> f64 {
    for _ in 0..BISECTIONS {
        let m = 0.5 * (lo + hi);
        if test(m) == from {
            lo = m;
        } else {
            hi = m;
        }
    }
    0.5 * (lo + hi)
}

/// Cuts a piece where it leaves the other face and returns the parts on it (its
/// boundary included), each running the piece's way. `locate` places the piece's point
/// at a parameter against the other face. The boundary is a band of the point
/// tolerance's width: where a piece crosses it from inside to outside the cut is the
/// middle of the band, where the true boundary runs.
fn kept_parts(piece: &Piece, locate: &dyn Fn(f64) -> FaceLocation) -> Vec<Piece> {
    let (a, b) = (piece.t0, piece.t1);
    let at = |k: usize| a + (b - a) * (k as f64 / SAMPLES as f64);
    let on = |t: f64| locate(t) != FaceLocation::Outside;
    let inside = |t: f64| locate(t) == FaceLocation::Inside;
    // The state of each sample interval, read at its middle.
    let mid = |k: usize| 0.5 * (at(k) + at(k + 1));
    let mut cuts = vec![a];
    let mut states = Vec::new();
    let mut previous = on(mid(0));
    states.push(previous);
    for k in 1..SAMPLES {
        let current = on(mid(k));
        if current != previous {
            // The change lies between the middles of intervals k-1 and k.
            let (lo, hi) = (mid(k - 1), mid(k));
            let outer = bisect(lo, hi, previous, &on);
            let cut = if inside(lo) != inside(hi) {
                0.5 * (outer + bisect(lo, hi, inside(lo), &inside))
            } else {
                outer
            };
            cuts.push(cut);
            states.push(current);
            previous = current;
        }
    }
    cuts.push(b);
    let mut out = Vec::new();
    for (i, &state) in states.iter().enumerate() {
        if state {
            out.push(Piece {
                curve: piece.curve.clone(),
                t0: cuts[i],
                t1: cuts[i + 1],
            });
        }
    }
    // A closed piece kept on both sides of its seam joins up again.
    if out.len() > 1 && piece.is_closed() && states[0] && states[states.len() - 1] {
        let first = out.remove(0);
        if let Some(last) = out.last_mut() {
            let period = piece.curve.period().unwrap_or(0.0) * (b - a).signum();
            last.t1 = first.t1 + period;
        }
    }
    out
}

/// The touching region of two faces as loops of pieces on the first face's surface.
fn overlap(
    one: &BRepBody,
    fa: FaceId,
    ea: &FaceEvaluator<'_>,
    two: &BRepBody,
    fb: FaceId,
    eb: &FaceEvaluator<'_>,
) -> Option<Vec<Vec<Piece>>> {
    let a_pieces = face_pieces(one, fa);
    let b_pieces = face_pieces(two, fb);
    let mut kept: Vec<Piece> = Vec::new();
    // Pieces are cut where they leave the other face (its boundary counts as on it),
    // so the cuts of both faces land at the same points. A part that runs along the
    // other face's boundary is kept from the first face when its material lies on the
    // other face there, and never from the second face.
    let along = |e: &FaceEvaluator<'_>, part: &Piece| {
        part.mid()
            .is_some_and(|q| e.locate(q) == FaceLocation::Boundary)
    };
    for p in &a_pieces {
        let locate = |t: f64| p.at(t).map_or(FaceLocation::Outside, |q| eb.locate(q));
        for part in kept_parts(p, &locate) {
            if along(eb, &part) {
                let t = 0.5 * (part.t0 + part.t1);
                let material = step_inside(ea, &part, t)
                    .is_some_and(|q| eb.locate(q) != FaceLocation::Outside);
                if !material {
                    continue;
                }
            }
            kept.push(part);
        }
    }
    for p in &b_pieces {
        let locate = |t: f64| p.at(t).map_or(FaceLocation::Outside, |q| ea.locate(q));
        for part in kept_parts(p, &locate) {
            if !along(ea, &part) {
                kept.push(part.reversed());
            }
        }
    }
    if kept.is_empty() {
        // No boundary inside the other face: the region is all of a face that lies
        // inside the other, or nothing.
        let inside_b = a_pieces.is_empty()
            || a_pieces.iter().any(|p| {
                p.mid()
                    .is_some_and(|q| eb.locate(q) != FaceLocation::Outside)
            });
        let inside_a = b_pieces.is_empty()
            || b_pieces.iter().any(|p| {
                p.mid()
                    .is_some_and(|q| ea.locate(q) != FaceLocation::Outside)
            });
        return (inside_a && inside_b && a_pieces.is_empty() && b_pieces.is_empty()).then(Vec::new);
    }
    Some(chain(kept))
}

/// Chains pieces end to end into loops; a closed piece is a loop of its own.
fn chain(mut pieces: Vec<Piece>) -> Vec<Vec<Piece>> {
    let tol = 1e3 * KERNEL_POINT_TOL;
    let mut loops = Vec::new();
    while let Some(first) = pieces.pop() {
        if first.is_closed() {
            loops.push(vec![first]);
            continue;
        }
        let Some(origin) = first.start() else {
            continue;
        };
        let mut lp = vec![first];
        while let Some(tail) = lp.last().and_then(Piece::end) {
            if tail.distance_to(origin) <= tol && lp.len() > 1 {
                break;
            }
            let next = pieces
                .iter()
                .enumerate()
                .filter_map(|(i, p)| p.start().map(|s| (i, s.distance_to(tail))))
                .filter(|(_, d)| *d <= tol)
                .min_by(|x, y| x.1.total_cmp(&y.1));
            match next {
                Some((i, _)) => lp.push(pieces.swap_remove(i)),
                None => break,
            }
        }
        loops.push(lp);
    }
    loops
}

/// The curve of a piece between its two parameters, in the curve's own direction, and
/// whether the piece runs that way.
fn piece_curve(p: &Piece) -> Result<(Curve3D, bool), BRepError> {
    let forward = p.t1 >= p.t0;
    let (lo, hi) = if forward { (p.t0, p.t1) } else { (p.t1, p.t0) };
    let point = |t: f64| {
        p.curve
            .evaluate(t, 0)
            .map(|d| d.point)
            .map_err(|_| BRepError::internal("contact: an edge does not evaluate"))
    };
    let curve = match &p.curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) | Curve3D::Polyline(_) => {
            Curve3D::Line(Line3D::create_proper(point(lo)?, point(hi)?)?)
        }
        Curve3D::Circle(c) => Curve3D::Arc(Arc3D::create_by_center(
            c.center(),
            c.normal(),
            c.reference_vector(),
            c.radius(),
            lo,
            hi,
        )?),
        Curve3D::Arc(c) => Curve3D::Arc(Arc3D::create_by_center(
            c.center(),
            c.normal(),
            c.reference_vector(),
            c.radius(),
            lo,
            hi,
        )?),
        Curve3D::Ellipse(e) => {
            let (center, normal, major, rmaj, rmin) = e.get_data();
            Curve3D::EllipticalArc(EllipticalArc3D::create(
                center, normal, major, rmaj, rmin, lo, hi,
            )?)
        }
        Curve3D::EllipticalArc(e) => {
            let (center, normal, major, rmaj, rmin, _, _) = e.get_data();
            Curve3D::EllipticalArc(EllipticalArc3D::create(
                center, normal, major, rmaj, rmin, lo, hi,
            )?)
        }
        Curve3D::Nurbs(n) => Curve3D::Nurbs(
            n.extract(lo, hi)
                .map_err(|_| BRepError::internal("contact: a spline edge does not split"))?,
        ),
        _ => {
            return Err(BRepError::internal(
                "contact: an edge curve kind is not known",
            ));
        }
    };
    Ok((curve, forward))
}

/// One face of the sheet.
struct SheetFace {
    surface: cw_geom::Surface,
    reversed: bool,
    loops: Vec<Vec<Piece>>,
}

/// The vertex at `p`, shared with any vertex already made within the point tolerance.
fn vertex_at(topo: &mut Topology, made: &mut Vec<(Point3, VertexId)>, p: Point3) -> VertexId {
    if let Some((_, v)) = made
        .iter()
        .find(|(q, _)| q.distance_to(p) <= 1e3 * KERNEL_POINT_TOL)
    {
        return *v;
    }
    let v = topo.add_vertex(p);
    made.push((p, v));
    v
}

/// Whether two faces of the sheet share a boundary piece.
fn share_piece(a: &SheetFace, b: &SheetFace) -> bool {
    let mids = |f: &SheetFace| -> Vec<Point3> {
        f.loops.iter().flatten().filter_map(Piece::mid).collect()
    };
    let (ma, mb) = (mids(a), mids(b));
    ma.iter().any(|p| {
        mb.iter()
            .any(|q| p.distance_to(*q) <= 1e3 * KERNEL_POINT_TOL)
    })
}

/// Assembles the sheet: faces sharing a piece in one lump, each lump one open shell.
fn assemble(faces: Vec<SheetFace>) -> Result<Outcome, BRepError> {
    let topo_err = |_| BRepError::internal("contact: the sheet topology does not assemble");
    // Union-find over shared pieces.
    let mut parent: Vec<usize> = (0..faces.len()).collect();
    fn root(parent: &mut [usize], i: usize) -> usize {
        let mut r = i;
        while parent[r] != r {
            r = parent[r];
        }
        parent[i] = r;
        r
    }
    for i in 0..faces.len() {
        for j in (i + 1)..faces.len() {
            if share_piece(&faces[i], &faces[j]) {
                let (ri, rj) = (root(&mut parent, i), root(&mut parent, j));
                parent[rj] = ri;
            }
        }
    }
    let mut topo = Topology::new();
    let body = topo.add_body();
    let mut shells: std::collections::BTreeMap<usize, cw_topology::ShellId> =
        std::collections::BTreeMap::new();
    let mut made: Vec<(Point3, VertexId)> = Vec::new();
    let mut reversed = Vec::new();
    for (i, f) in faces.into_iter().enumerate() {
        let r = root(&mut parent, i);
        let shell = match shells.get(&r) {
            Some(s) => *s,
            None => {
                let lump = topo.add_lump(body).map_err(topo_err)?;
                let s = topo.add_shell(lump, false).map_err(topo_err)?;
                shells.insert(r, s);
                s
            }
        };
        let face = topo.add_face(f.surface.clone(), shell).map_err(topo_err)?;
        if f.reversed {
            reversed.push(face);
        }
        for lp in &f.loops {
            let l = topo.add_loop(face).map_err(topo_err)?;
            for p in lp {
                let (curve, forward) = piece_curve(p)?;
                let (s, e) = match (p.start(), p.end()) {
                    (Some(s), Some(e)) => (s, e),
                    _ => return Err(BRepError::internal("contact: an edge does not evaluate")),
                };
                let (lo, hi) = if forward { (s, e) } else { (e, s) };
                let vs = vertex_at(&mut topo, &mut made, lo);
                let ve = if p.is_closed() {
                    vs
                } else {
                    vertex_at(&mut topo, &mut made, hi)
                };
                let edge = topo.add_edge(curve, vs, ve).map_err(topo_err)?;
                topo.add_coedge(edge, l, forward).map_err(topo_err)?;
            }
        }
    }
    Ok(Outcome {
        topology: topo,
        reversed,
    })
}

/// Where two solids touch over an area: the faces of `one` lying on a face of `two`
/// that faces the other way, cut to the region they share, as an open sheet with
/// `one`'s outward normals. Both bodies are taken in their own coordinates (no assembly
/// transform). The sheet has no faces when the solids do not touch over an area.
///
/// # Errors
/// An internal error (code 2) when an edge or the sheet's topology cannot be built.
pub(crate) fn contact(one: &BRepBody, two: &BRepBody) -> Result<Outcome, BRepError> {
    let mut faces = Vec::new();
    for fa in one.faces() {
        let Some(ea) = one.face_evaluator(fa) else {
            continue;
        };
        for fb in two.faces() {
            let Some(eb) = two.face_evaluator(fb) else {
                continue;
            };
            if !touching(&ea, &eb) {
                continue;
            }
            let Some(loops) = overlap(one, fa, &ea, two, fb, &eb) else {
                continue;
            };
            let Some(surface) = one.face(fa).map(|f| f.surface.clone()) else {
                continue;
            };
            faces.push(SheetFace {
                surface,
                reversed: one.is_param_reversed(fa),
                loops,
            });
        }
    }
    assemble(faces)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use cw_math::{Point3, Vector3};

    use crate::{OrientedBoundingBox3D, TemporaryBRepManager};

    /// The general sheet over curved faces: a shaft in a matching bore touches over its
    /// whole side, and the end faces, which face the same way as the block's, do not.
    #[test]
    fn a_shaft_in_its_bore_touches_over_its_side() {
        let manager = TemporaryBRepManager::get();
        let shaft = manager
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, -2.0),
                1.0,
                Point3::new(0.0, 0.0, 2.0),
                1.0,
            )
            .expect("shaft");
        let obb =
            OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 4.0, 4.0, 4.0)
                .expect("box");
        let mut block = manager.create_box(&obb).expect("block");
        assert!(
            manager
                .boolean_operation(Some(&mut block), Some(&shaft), 0)
                .expect("bore")
        );
        for (one, two) in [(&shaft, &block), (&block, &shaft)] {
            let outcome = super::contact(one, two).expect("contact");
            let mut sheet = crate::kernel::copy_body(one);
            sheet.replace_topology(outcome.topology);
            for face in outcome.reversed {
                sheet.mark_param_reversed(face);
            }
            assert_eq!(sheet.faces().len(), 1);
            let area = sheet.area().expect("area");
            assert!((area - 8.0 * PI).abs() < 1e-6, "{area}");
        }
    }
}
