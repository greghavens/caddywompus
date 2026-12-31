//! The common edges of two operands: every point where the edges and faces of one meet the
//! other becomes a vertex, every edge and every curve in which two faces meet is cut at
//! them, and each piece goes to the faces it divides.

use cw_geom::Curve3D;
use cw_geom::intersect::{CurveMeets, curve_meets_surface};
use cw_math::{BoundingBox3, Interval, Point3};
use cw_topology::EdgeId;

use super::model::{Face, Solid, on, same_surface};
use super::sheet::{Edge, Place, TOL, grown};
use crate::error::BRepError;

/// How near a cut an edge of the other body must be for the two to be compared: a touch is
/// found only to the root of the tolerance along the edge.
const NEAR: f64 = 2e-3;

/// A piece of edge between two vertices.
#[derive(Clone, Debug)]
pub(super) struct Piece {
    pub(super) edge: Edge,
    /// The vertices at the start and the end of the range.
    pub(super) ends: [usize; 2],
    /// The operand's edge this is the whole of.
    pub(super) whole: Option<(usize, EdgeId)>,
    /// The curve it is part of: pieces of one curve join again where nothing divides them.
    pub(super) source: usize,
}

/// The operands cut along their common edges.
pub(super) struct Imprint {
    pub(super) vertices: Vec<Point3>,
    pub(super) pieces: Vec<Piece>,
    /// Per operand and edge: its pieces, each with whether it runs the edge's way.
    pub(super) of_edge: [Vec<Vec<(usize, bool)>>; 2],
    /// Per operand and face: the pieces that divide it.
    pub(super) on_face: [Vec<Vec<usize>>; 2],
}

fn snap(vertices: &mut Vec<Point3>, p: Point3) -> usize {
    let near = vertices
        .iter()
        .enumerate()
        .map(|(k, v)| (k, v.distance_to(p)))
        .min_by(|a, b| a.1.total_cmp(&b.1));
    match near {
        Some((k, d)) if d <= TOL => k,
        _ => {
            vertices.push(p);
            vertices.len() - 1
        }
    }
}

/// The nearest approach of two edges from parameters near it, and its distance.
fn approach(a: &Edge, b: &Edge, mut s: f64, mut t: f64) -> (f64, f64, f64) {
    use cw_math::eval::CurveEvaluator;
    for _ in 0..60 {
        let (Ok(p), Ok(q)) = (a.curve.evaluate(s, 1), b.curve.evaluate(t, 1)) else {
            break;
        };
        let f = p.point - q.point;
        let (u, v) = (p.d1, -q.d1);
        let (uu, uv, vv) = (u.dot(u), u.dot(v), v.dot(v));
        let (g, h) = (-u.dot(f), -v.dot(f));
        let det = uu * vv - uv * uv;
        let (ds, dt) = if det > 1e-14 * uu * vv {
            ((g * vv - h * uv) / det, (h * uu - g * uv) / det)
        } else if uu > 0.0 {
            (g / uu, 0.0)
        } else {
            break;
        };
        let ns = (s + ds).clamp(a.range.start, a.range.end);
        let nt = (t + dt).clamp(b.range.start, b.range.end);
        let moved = (ns - s).abs() + (nt - t).abs();
        (s, t) = (ns, nt);
        if moved <= 1e-15 * (1.0 + s.abs() + t.abs()) {
            break;
        }
    }
    (s, t, a.at(s).distance_to(b.at(t)))
}

/// Where two edges cross or touch, as parameters on each; a shared stretch gives nothing
/// but its ends, which are vertices.
fn contacts(a: &Edge, b: &Edge) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    let span = |e: &Edge, k: usize| {
        let (s, t) = (e.samples[k], e.samples[k + 1]);
        let bulge = (s.1.distance_to(t.1)) * 0.25 + TOL;
        let box_ = BoundingBox3::from_points(&[s.1, t.1]).map(|x| grown(&x, bulge));
        (0.5 * (s.0 + t.0), box_)
    };
    let spans = |e: &Edge| -> Vec<(f64, Option<BoundingBox3>)> {
        (0..e.samples.len() - 1).map(|k| span(e, k)).collect()
    };
    let (sa, sb) = (spans(a), spans(b));
    for (s, x) in &sa {
        for (t, y) in &sb {
            let (Some(x), Some(y)) = (x, y) else { continue };
            if !x.intersects(y) {
                continue;
            }
            let (s, t, d) = approach(a, b, *s, *t);
            if d > TOL {
                continue;
            }
            let p = a.at(s);
            if out.iter().any(|&(o, _)| a.at(o).distance_to(p) <= TOL) {
                continue;
            }
            // Along one another on either side: no crossing.
            let h = 0.01 * a.range.length();
            let shared = [s - h, s + h]
                .into_iter()
                .any(|q| a.range.start <= q && q <= a.range.end && b.nearest(a.at(q)).1 <= TOL);
            if !shared {
                out.push((s, t));
            }
        }
    }
    out
}

/// The cuts of an edge: parameters with their vertices.
type Cuts = Vec<(f64, usize)>;

/// Cuts an edge where vertex `v` lies on it.
fn cut_at(e: &Edge, cuts: &mut Cuts, vertices: &[Point3], v: usize, band: f64) {
    if cuts.iter().any(|c| c.1 == v) {
        return;
    }
    let p = vertices[v];
    if !grown(&e.bounds, band).contains(p) {
        return;
    }
    let (t, d) = e.nearest(p);
    if d <= band {
        cuts.push((t, v));
    }
}

/// The pieces of an edge between its cuts, with their vertices.
fn cut_up(e: &Edge, mut cuts: Cuts, vertices: &mut Vec<Point3>) -> Vec<(Interval, [usize; 2])> {
    let round = e.is_closed() && matches!(e.curve, Curve3D::Circle(_) | Curve3D::Ellipse(_));
    if !round || cuts.is_empty() {
        for t in [e.range.start, e.range.end] {
            let v = snap(vertices, e.at(t));
            if !cuts
                .iter()
                .any(|c| c.1 == v && (c.0 - t).abs() < 0.5 * e.range.length())
            {
                cuts.push((t, v));
            }
        }
    }
    cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<(Interval, [usize; 2])> = cuts
        .windows(2)
        .map(|w| (Interval::new(w[0].0, w[1].0), [w[0].1, w[1].1]))
        .collect();
    if round && let (Some(&first), Some(&last)) = (cuts.first(), cuts.last()) {
        let turn = first.0 + e.range.length();
        if turn - last.0 > 1e-12 {
            out.push((Interval::new(last.0, turn), [last.1, first.1]));
        }
    }
    out.retain(|(r, ends)| {
        r.length() > 0.0
            && (ends[0] != ends[1]
                || Edge::new(e.curve.clone(), *r).is_some_and(|p| p.length() > 4.0 * TOL))
    });
    out
}

/// Where a piece that crosses no boundary of a face lies against it.
fn piece_place(face: &Face, piece: &Edge) -> Result<Place, BRepError> {
    let mut edge = None;
    for f in [0.5, 0.27, 0.77] {
        match face.locate(piece.at(piece.part(f)), 2.0 * TOL)? {
            Place::Boundary(k, t) => edge = Some(Place::Boundary(k, t)),
            place => return Ok(place),
        }
    }
    Ok(edge.unwrap_or(Place::Outside))
}

struct Work<'a> {
    solids: &'a [Solid; 2],
    vertices: Vec<Point3>,
    cuts: [Vec<Cuts>; 2],
}

impl Work<'_> {
    fn cut(&mut self, side: usize, edge: usize, t: f64, v: usize) {
        let cuts = &mut self.cuts[side][edge];
        if !cuts.iter().any(|c| c.1 == v) {
            cuts.push((t, v));
        }
    }

    /// The vertices where an edge of one operand meets a face of the other.
    fn edge_face(&mut self, side: usize, ei: usize, fi: usize) -> Result<(), BRepError> {
        let other = 1 - side;
        let (e, face) = (&self.solids[side].edges[ei], &self.solids[other].faces[fi]);
        if !e.bounds.intersects(&face.bounds) {
            return Ok(());
        }
        let ts = match curve_meets_surface(&e.curve, e.range, &face.sheet.surface, TOL) {
            CurveMeets::At(ts) => ts,
            CurveMeets::Along => {
                for (k, u) in face.uses.iter().enumerate() {
                    for (s, t) in contacts(e, &face.sheet.edges[k]) {
                        let v = snap(&mut self.vertices, e.at(s));
                        self.cut(side, ei, s, v);
                        self.cut(other, u.edge, t, v);
                    }
                }
                return Ok(());
            }
        };
        for t in ts {
            let p = e.at(t);
            if !grown(&face.bounds, NEAR).contains(p) {
                continue;
            }
            // Beside an edge of the face the two edges may meet: their own crossing is
            // sharper than a touch of the surface.
            if let Some((k, tk, _)) = face.sheet.on_edge(p, NEAR) {
                let (s, tb, d) = approach(e, &face.sheet.edges[k], t, tk);
                if d <= TOL && e.at(s).distance_to(p) <= NEAR {
                    let v = snap(&mut self.vertices, e.at(s));
                    self.cut(side, ei, s, v);
                    self.cut(other, face.uses[k].edge, tb, v);
                    continue;
                }
            }
            match face.locate(p, TOL)? {
                Place::Outside => {}
                Place::Inside => {
                    let v = snap(&mut self.vertices, p);
                    self.cut(side, ei, t, v);
                }
                Place::Boundary(k, tk) => {
                    let v = snap(&mut self.vertices, p);
                    self.cut(side, ei, t, v);
                    self.cut(other, face.uses[k].edge, tk, v);
                }
            }
        }
        Ok(())
    }
}

impl Imprint {
    pub(super) fn of(solids: &[Solid; 2]) -> Result<Self, BRepError> {
        let mut work = Work {
            solids,
            vertices: Vec::new(),
            cuts: [0, 1].map(|s| vec![Vec::new(); solids[s].edges.len()]),
        };
        for (side, solid) in solids.iter().enumerate() {
            for (ei, e) in solid.edges.iter().enumerate() {
                // A whole circle's seam vertex stays one.
                for t in [e.range.start, e.range.end] {
                    let v = snap(&mut work.vertices, e.at(t));
                    work.cut(side, ei, t, v);
                }
            }
            for face in &solid.faces {
                for &p in &face.poles {
                    snap(&mut work.vertices, p);
                }
            }
        }
        for side in 0..2 {
            for ei in 0..solids[side].edges.len() {
                for fi in 0..solids[1 - side].faces.len() {
                    work.edge_face(side, ei, fi)?;
                }
            }
        }
        let mut vertices = std::mem::take(&mut work.vertices);
        for side in 0..2 {
            for (ei, e) in solids[side].edges.iter().enumerate() {
                for v in 0..vertices.len() {
                    cut_at(e, &mut work.cuts[side][ei], &vertices, v, TOL);
                }
            }
        }

        let mut out = Self {
            vertices: Vec::new(),
            pieces: Vec::new(),
            of_edge: [Vec::new(), Vec::new()],
            on_face: [0, 1].map(|s| vec![Vec::new(); solids[s].faces.len()]),
        };
        let mut source = 0;
        for side in 0..2 {
            for (ei, e) in solids[side].edges.iter().enumerate() {
                let parts = cut_up(e, std::mem::take(&mut work.cuts[side][ei]), &mut vertices);
                let whole = (parts.len() == 1).then_some((side, solids[side].slots[ei]));
                let mut own = Vec::new();
                for (range, ends) in parts {
                    own.push(out.add(e, range, ends, whole, source)?);
                }
                out.of_edge[side].push(own);
                source += 1;
            }
        }
        // The curves in which the faces meet.
        for fa in 0..solids[0].faces.len() {
            for fb in 0..solids[1].faces.len() {
                let (a, b) = (&solids[0].faces[fa], &solids[1].faces[fb]);
                if !a.bounds.intersects(&b.bounds) {
                    continue;
                }
                let region = BoundingBox3 {
                    min: Point3::new(
                        a.bounds.min.x.max(b.bounds.min.x),
                        a.bounds.min.y.max(b.bounds.min.y),
                        a.bounds.min.z.max(b.bounds.min.z),
                    ),
                    max: Point3::new(
                        a.bounds.max.x.min(b.bounds.max.x),
                        a.bounds.max.y.min(b.bounds.max.y),
                        a.bounds.max.z.min(b.bounds.max.z),
                    ),
                };
                if same_surface(&a.sheet.surface, &b.sheet.surface, &region).is_some() {
                    continue;
                }
                let seeds: Vec<Point3> = vertices
                    .iter()
                    .copied()
                    .filter(|&p| {
                        grown(&region, TOL).contains(p) && a.on_surface(p) && b.on_surface(p)
                    })
                    .collect();
                let curves: Vec<Edge> = a
                    .sheet
                    .surface
                    .intersect_with_surface(&b.sheet.surface, &region, &seeds)?
                    .into_iter()
                    .filter_map(|curve| {
                        use cw_math::eval::CurveEvaluator;
                        let range = curve.parameter_range();
                        Edge::new(curve, range)
                    })
                    .collect();
                // Where the surfaces touch, two of their curves cross.
                for (i, c) in curves.iter().enumerate() {
                    for d in &curves[i + 1..] {
                        for (s, _) in contacts(c, d) {
                            snap(&mut vertices, c.at(s));
                        }
                    }
                }
                for e in curves {
                    let mut cuts = Cuts::new();
                    for v in 0..vertices.len() {
                        cut_at(&e, &mut cuts, &vertices, v, 2.0 * TOL);
                    }
                    for (range, ends) in cut_up(&e, cuts, &mut vertices) {
                        let Some(piece) = Edge::new(e.curve.clone(), range) else {
                            continue;
                        };
                        // An end of the untrimmed curve is a vertex only of a piece kept.
                        if piece_place(a, &piece)? == Place::Inside
                            && piece_place(b, &piece)? == Place::Inside
                        {
                            let (id, _) = out.add(&e, range, ends, None, source)?;
                            for (side, f) in [(0, fa), (1, fb)] {
                                if !out.on_face[side][f].contains(&id) {
                                    out.on_face[side][f].push(id);
                                }
                            }
                        }
                    }
                    source += 1;
                }
            }
        }
        // The edges of one operand that run across a face of the other.
        for side in 0..2 {
            let mut own: Vec<usize> = out.of_edge[side].iter().flatten().map(|p| p.0).collect();
            own.sort_unstable();
            own.dedup();
            for (fi, face) in solids[1 - side].faces.iter().enumerate() {
                for &id in &own {
                    let piece = &out.pieces[id].edge;
                    if out.on_face[1 - side][fi].contains(&id)
                        || !piece.bounds.intersects(&face.bounds)
                        || ![0.5, 0.27, 0.77]
                            .iter()
                            .all(|&f| on(&face.sheet.surface, piece.at(piece.part(f))))
                    {
                        continue;
                    }
                    if piece_place(face, piece)? == Place::Inside {
                        out.on_face[1 - side][fi].push(id);
                    }
                }
            }
        }
        out.vertices = vertices;
        Ok(out)
    }

    /// Adds the piece of `e` over `range`, or finds the piece already running there; the
    /// second value tells whether that one runs the same way.
    fn add(
        &mut self,
        e: &Edge,
        range: Interval,
        ends: [usize; 2],
        whole: Option<(usize, EdgeId)>,
        source: usize,
    ) -> Result<(usize, bool), BRepError> {
        let edge = Edge::new(e.curve.clone(), range)
            .ok_or_else(|| BRepError::internal("solid engine: an edge does not evaluate"))?;
        let probes = [0.5, 0.31, 0.83].map(|f| edge.at(edge.part(f)));
        for (k, p) in self.pieces.iter().enumerate() {
            let same = p.ends == ends;
            if !(same || p.ends == [ends[1], ends[0]]) || !p.edge.bounds.intersects(&edge.bounds) {
                continue;
            }
            if probes.iter().all(|&q| p.edge.nearest(q).1 <= 3.0 * TOL) {
                let forward = if ends[0] == ends[1] {
                    let mid = edge.part(0.31);
                    let (t, _) = p.edge.nearest(edge.at(mid));
                    p.edge.tangent(t).dot(edge.tangent(mid)) > 0.0
                } else {
                    same
                };
                return Ok((k, forward));
            }
        }
        self.pieces.push(Piece {
            edge,
            ends,
            whole,
            source,
        });
        Ok((self.pieces.len() - 1, true))
    }
}
