//! A body's nest shape: its silhouette seen along its nesting face's normal, as the lines and
//! arcs of the body's own edges.
//!
//! Projecting a whole body into a sketch on its nesting face gives the body's outline along the
//! face normal: the outer boundary and every hole that goes right through. Features that stop
//! inside the body (a pocket, a chamfer on the far side) leave nothing, and a curved edge parallel
//! to the face stays an exact arc. The region the body covers is the union of its projected
//! faces; an edge is part of the shape when its projection lies on that region's boundary.
//! Edges projecting onto the same curve count once, the first in the body's edge order, and
//! where outline edges overlap the outline is cut at every outline edge's end, each stretch
//! written once.

use super::model::{NestSegment, NestSource, SourceKind};
use super::nesting_face::largest_area_planar_face;
use cw_brep::BRepBody;
use cw_clipper::clipper::{ClipType, Clipper, IntPoint, Path, Paths, PolyFillType, PolyType, area};
use cw_geom::{Curve3D, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};
use cw_topology::FaceId;
use std::f64::consts::TAU;

/// Grid units per centimetre the region union works in.
const SCALE: f64 = 1e7;
/// Samples along a curved edge.
const CURVE_SAMPLES: usize = 256;
/// How far (cm) a projected edge may lie from the region boundary and still be on it.
const ON_BOUNDARY: f64 = 1e-4;
/// Projected curves closer than this (cm) are the same curve.
const SAME: f64 = 1e-7;

/// The plane a shape is drawn in: an origin and two in-plane axes.
#[derive(Clone, Copy, Debug)]
pub struct ShapeFrame {
    origin: Point3,
    x: Vector3,
    y: Vector3,
    normal: Vector3,
    /// Added to every in-plane x (cm).
    shift: f64,
}

impl ShapeFrame {
    /// The frame of a planar face: its plane's origin, the face's outward normal, and in-plane
    /// axes by the arbitrary-axis rule (`x` from world Y or Z crossed with the normal, `y`
    /// completing a right-handed frame). `None` for a face that is not planar.
    #[must_use]
    pub fn of_face(body: &BRepBody, face: FaceId) -> Option<Self> {
        let f = body.face(face)?;
        let Surface::Plane(plane) = &f.surface else {
            return None;
        };
        let mut normal = plane.normal();
        if body.is_param_reversed(face) {
            normal = -normal;
        }
        let normal = normal.normalized();
        let x = if normal.x.abs() < 1.0 / 64.0 && normal.y.abs() < 1.0 / 64.0 {
            Vector3::Y.cross(normal)
        } else {
            Vector3::Z.cross(normal)
        }
        .normalized();
        Some(Self {
            origin: plane.origin(),
            x,
            y: normal.cross(x),
            normal,
            shift: 0.0,
        })
    }

    /// The frame turned half a turn about its y axis through the point at the origin's world
    /// x and y and a world z of zero, as a flipped body is seen: from the side away from the
    /// face. In-plane x becomes twice that point's x less the unflipped x; y is kept.
    #[must_use]
    pub fn flipped(self) -> Self {
        Self {
            x: -self.x,
            normal: -self.normal,
            shift: 2.0 * self.origin.x - self.shift,
            ..self
        }
    }

    /// The frame's in-plane axes and its normal.
    #[must_use]
    pub fn axes(&self) -> (Vector3, Vector3, Vector3) {
        (self.x, self.y, self.normal)
    }

    /// A point's in-plane coordinates (cm).
    fn project(&self, p: Point3) -> (f64, f64) {
        let d = p - self.origin;
        (d.dot(self.x) + self.shift, d.dot(self.y))
    }
}

/// A projected edge.
#[derive(Clone, Debug)]
enum Piece {
    /// A polyline of in-plane points (a straight edge has two).
    Polyline(Vec<(f64, f64)>),
    /// An elliptical edge sampled into one spline of in-plane points.
    Spline(Vec<(f64, f64)>),
    /// An arc about `center` from `start` to `end` (equal for a whole circle).
    Arc {
        start: (f64, f64),
        end: (f64, f64),
        center: (f64, f64),
        radius: f64,
        clockwise: bool,
        samples: Vec<(f64, f64)>,
    },
}

impl Piece {
    fn samples(&self) -> &[(f64, f64)] {
        match self {
            Piece::Polyline(p) | Piece::Spline(p) => p,
            Piece::Arc { samples, .. } => samples,
        }
    }

    /// Points a quarter of the way apart along the piece, its ends included.
    fn probes(&self) -> Vec<(f64, f64)> {
        let s = self.samples();
        if let [a, b] = s {
            return (0..=4)
                .map(|k| {
                    let t = f64::from(k) / 4.0;
                    (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
                })
                .collect();
        }
        [0, s.len() / 4, s.len() / 2, 3 * s.len() / 4, s.len() - 1]
            .iter()
            .map(|&k| s[k])
            .collect()
    }

    fn same_as(&self, other: &Piece) -> bool {
        let near = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) <= SAME;
        match (self, other) {
            (Piece::Polyline(a), Piece::Polyline(b)) | (Piece::Spline(a), Piece::Spline(b))
                if a.len() == b.len() =>
            {
                a.iter().zip(b).all(|(p, q)| near(*p, *q))
                    || a.iter().zip(b.iter().rev()).all(|(p, q)| near(*p, *q))
            }
            (
                Piece::Arc {
                    start: s1,
                    end: e1,
                    center: c1,
                    radius: r1,
                    clockwise: w1,
                    ..
                },
                Piece::Arc {
                    start: s2,
                    end: e2,
                    center: c2,
                    radius: r2,
                    clockwise: w2,
                    ..
                },
            ) => {
                near(*c1, *c2)
                    && (r1 - r2).abs() <= SAME
                    && ((near(*s1, *s2) && near(*e1, *e2) && w1 == w2)
                        || (near(*s1, *e2) && near(*e1, *s2) && w1 != w2))
            }
            _ => false,
        }
    }
}

impl Piece {
    /// The piece's end points (none for a whole circle).
    fn ends(&self) -> Vec<(f64, f64)> {
        match self {
            Piece::Polyline(p) | Piece::Spline(p) => vec![p[0], p[p.len() - 1]],
            Piece::Arc { start, end, .. } if start == end => Vec::new(),
            Piece::Arc { start, end, .. } => vec![*start, *end],
        }
    }

    /// The piece cut at every point of `cuts` that lies inside it, in order along it.
    fn split(&self, cuts: &[(f64, f64)]) -> Vec<Piece> {
        let near = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) <= SAME;
        match self {
            Piece::Polyline(p) | Piece::Spline(p) => {
                let mut runs = vec![vec![p[0]]];
                for w in p.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                    let len2 = dx * dx + dy * dy;
                    let mut at: Vec<(f64, (f64, f64))> = cuts
                        .iter()
                        .filter(|&&c| !near(c, a) && !near(c, b))
                        .filter_map(|&c| {
                            let t = ((c.0 - a.0) * dx + (c.1 - a.1) * dy) / len2;
                            let foot = (a.0 + t * dx, a.1 + t * dy);
                            (t > 0.0 && t < 1.0 && near(foot, c)).then_some((t, c))
                        })
                        .collect();
                    at.sort_by(|x, y| x.0.total_cmp(&y.0));
                    at.dedup_by(|x, y| near(x.1, y.1));
                    for (_, c) in at {
                        runs.last_mut().expect("a run").push(c);
                        runs.push(vec![c]);
                    }
                    runs.last_mut().expect("a run").push(b);
                    // A cut at an inner vertex of the polyline.
                    if b != p[p.len() - 1] && cuts.iter().any(|&c| near(c, b)) {
                        runs.push(vec![b]);
                    }
                }
                let kind = if matches!(self, Piece::Spline(_)) {
                    Piece::Spline
                } else {
                    Piece::Polyline
                };
                runs.into_iter().map(kind).collect()
            }
            Piece::Arc {
                start,
                end,
                center,
                radius,
                clockwise,
                ..
            } => {
                let dir = if *clockwise { -1.0 } else { 1.0 };
                let angle = |q: (f64, f64)| (q.1 - center.1).atan2(q.0 - center.0);
                let a0 = angle(*start);
                let along = |q: (f64, f64)| (dir * (angle(q) - a0)).rem_euclid(TAU);
                let whole = start == end;
                let sweep = if whole { TAU } else { along(*end) };
                let mut at: Vec<(f64, (f64, f64))> = cuts
                    .iter()
                    .filter(|&&c| !near(c, *start) && !near(c, *end))
                    .filter(|&&c| ((c.0 - center.0).hypot(c.1 - center.1) - radius).abs() <= SAME)
                    .map(|&c| (along(c), c))
                    .filter(|&(t, _)| t > 0.0 && t < sweep)
                    .collect();
                at.sort_by(|x, y| x.0.total_cmp(&y.0));
                at.dedup_by(|x, y| near(x.1, y.1));
                if at.is_empty() {
                    return vec![self.clone()];
                }
                let mut stops: Vec<(f64, (f64, f64))> = vec![(0.0, *start)];
                stops.extend(at);
                stops.push((sweep, *end));
                let arc = |t0: f64, p0: (f64, f64), t1: f64, p1: (f64, f64)| {
                    let samples = (0..=CURVE_SAMPLES)
                        .map(|k| {
                            let a = a0 + dir * (t0 + (t1 - t0) * k as f64 / CURVE_SAMPLES as f64);
                            (center.0 + radius * a.cos(), center.1 + radius * a.sin())
                        })
                        .collect();
                    Piece::Arc {
                        start: p0,
                        end: p1,
                        center: *center,
                        radius: *radius,
                        clockwise: *clockwise,
                        samples,
                    }
                };
                let mut out: Vec<Piece> = stops
                    .windows(2)
                    .map(|w| arc(w[0].0, w[0].1, w[1].0, w[1].1))
                    .collect();
                if whole {
                    // A whole circle cut at points starts at its first cut, not at its seam.
                    let first = out.remove(0);
                    let last = out.pop().expect("two pieces");
                    if let (Piece::Arc { start: s, .. }, Piece::Arc { end: e, .. }) =
                        (&last, &first)
                    {
                        let t = stops[stops.len() - 2].0;
                        out.push(arc(t, *s, sweep + stops[1].0, *e));
                    }
                }
                out
            }
        }
    }
}

/// Points along an edge from its start to its end, `n` intervals.
fn edge_points(curve: &Curve3D, lo: f64, hi: f64, n: usize) -> Option<Vec<Point3>> {
    (0..=n)
        .map(|k| {
            curve
                .evaluate(lo + (hi - lo) * k as f64 / n as f64, 0)
                .ok()
                .map(|d| d.point)
        })
        .collect()
}

/// The edge's projection, or `None` for an edge that projects to a point or cannot be evaluated.
fn project_edge(frame: &ShapeFrame, curve: &Curve3D, lo: f64, hi: f64) -> Option<Piece> {
    let pts = edge_points(curve, lo, hi, CURVE_SAMPLES)?;
    let samples: Vec<_> = pts.iter().map(|&p| frame.project(p)).collect();
    let extent = samples
        .iter()
        .map(|&(x, y)| (x - samples[0].0).hypot(y - samples[0].1))
        .fold(0.0, f64::max);
    if extent <= SAME {
        return None;
    }
    let circular = |center: Point3, normal: Vector3, radius: f64, whole: bool| {
        let parallel = normal.normalized().cross(frame.normal).length() <= 1e-12;
        parallel.then(|| Piece::Arc {
            start: samples[0],
            end: if whole {
                samples[0]
            } else {
                samples[samples.len() - 1]
            },
            center: frame.project(center),
            radius,
            clockwise: normal.dot(frame.normal) < 0.0,
            samples: samples.clone(),
        })
    };
    let arc = match curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => {
            return Some(Piece::Polyline(vec![
                samples[0],
                samples[samples.len() - 1],
            ]));
        }
        Curve3D::Arc(a) => circular(a.center(), a.normal(), a.radius(), false),
        // A whole circle ends where it starts.
        Curve3D::Circle(c) => circular(c.center(), c.normal(), c.radius(), true),
        _ => None,
    };
    if let Some(arc) = arc {
        return Some(arc);
    }
    // A circle seen at a slant and an ellipse project to an ellipse.
    if matches!(
        curve,
        Curve3D::Arc(_) | Curve3D::Circle(_) | Curve3D::Ellipse(_) | Curve3D::EllipticalArc(_)
    ) && let Some(points) = ellipse_samples(frame, curve, lo, hi)
    {
        return Some(Piece::Spline(points));
    }
    // A free-form curve is sampled where it bends.
    if matches!(curve, Curve3D::Nurbs(_) | Curve3D::Projected(_))
        && let Some(points) = adaptive_samples(frame, curve, lo, hi)
    {
        return Some(Piece::Spline(points));
    }
    Some(Piece::Polyline(samples))
}

/// The most times an interval is halved.
const MOST_HALVINGS: u32 = 20;
/// The narrowest parameter interval that is halved.
const NARROWEST: f64 = 1e-9;
/// Where, besides its middle, an interval is checked against its chord.
const CHECK_AT: f64 = 0.689_736_281_928_7;

/// The in-plane samples of a curve from `lo` to `hi`, as a free-form curve is sampled: an
/// interval is halved, at most twenty times over, until the curve at its middle and at
/// 0.31 and 0.69 of the way along lies within the tolerance of its chord.
fn adaptive_samples(
    frame: &ShapeFrame,
    curve: &Curve3D,
    lo: f64,
    hi: f64,
) -> Option<Vec<(f64, f64)>> {
    struct Sampler<'a> {
        at: &'a dyn Fn(f64) -> Option<(f64, f64)>,
        out: Vec<(f64, f64)>,
    }
    impl Sampler<'_> {
        fn halve(
            &mut self,
            (a, pa): (f64, (f64, f64)),
            (b, pb): (f64, (f64, f64)),
            depth: u32,
        ) -> Option<()> {
            if depth > MOST_HALVINGS || b - a < NARROWEST {
                return Some(());
            }
            let off = |q: (f64, f64), t: f64| {
                let chord = (pa.0 + (pb.0 - pa.0) * t, pa.1 + (pb.1 - pa.1) * t);
                (q.0 - chord.0).hypot(q.1 - chord.1)
            };
            let m = (a + b) * 0.5;
            let pm = (self.at)(m)?;
            let flat = off(pm, 0.5) < ELLIPSE_TOLERANCE
                && off((self.at)(a + (b - a) * (1.0 - CHECK_AT))?, 1.0 - CHECK_AT)
                    < ELLIPSE_TOLERANCE
                && off((self.at)(a + (b - a) * CHECK_AT)?, CHECK_AT) < ELLIPSE_TOLERANCE;
            if !flat {
                self.halve((a, pa), (m, pm), depth + 1)?;
                self.out.push(pm);
                self.halve((m, pm), (b, pb), depth + 1)?;
            }
            Some(())
        }
    }
    let at = |t: f64| curve.evaluate(t, 0).ok().map(|d| frame.project(d.point));
    let (pa, pb) = (at(lo)?, at(hi)?);
    let mut sampler = Sampler {
        at: &at,
        out: vec![pa],
    };
    sampler.halve((lo, pa), (hi, pb), 1)?;
    sampler.out.push(pb);
    Some(sampler.out)
}

/// How far (cm) an ellipse's samples may stray from it.
const ELLIPSE_TOLERANCE: f64 = 0.001;
/// The most runs an ellipse is sampled into.
const ELLIPSE_MOST_RUNS: i32 = 1500;

/// The in-plane samples of an elliptical curve (`p(t) = c + u cos t + v sin t`) from `lo` to
/// `hi`, as an ellipse is sampled: equal parameter steps, each turning no more than a third
/// of a turn and no more than the major radius allows within the tolerance. `None` for a
/// curve that projects to a line.
fn ellipse_samples(
    frame: &ShapeFrame,
    curve: &Curve3D,
    lo: f64,
    hi: f64,
) -> Option<Vec<(f64, f64)>> {
    let at = |t: f64| curve.evaluate(t, 0).ok().map(|d| frame.project(d.point));
    let (a, b, c) = (
        at(0.0)?,
        at(std::f64::consts::FRAC_PI_2)?,
        at(std::f64::consts::PI)?,
    );
    let center = ((a.0 + c.0) / 2.0, (a.1 + c.1) / 2.0);
    let u = (a.0 - center.0, a.1 - center.1);
    let v = (b.0 - center.0, b.1 - center.1);
    // the radii: the square roots of the extremes of |u cos t + v sin t|²
    let (uu, vv, uv) = (
        u.0 * u.0 + u.1 * u.1,
        v.0 * v.0 + v.1 * v.1,
        u.0 * v.0 + u.1 * v.1,
    );
    let spread = ((uu - vv) * (uu - vv) + 4.0 * uv * uv).sqrt();
    let major = ((uu + vv + spread) / 2.0).sqrt();
    let minor = ((uu + vv - spread) / 2.0).max(0.0).sqrt();
    if minor <= SAME {
        return None;
    }
    let mut tolerance = ELLIPSE_TOLERANCE;
    if tolerance < 0.0 || major + major < tolerance {
        tolerance = major * 0.5;
    }
    let half = ((major - tolerance) / major).clamp(-1.0, 1.0).acos();
    let step = (half + half).min(TAU / 3.0);
    #[allow(clippy::cast_possible_truncation)]
    let mut runs = ((hi - lo) / step) as i32 + 1;
    if !(1..=ELLIPSE_MOST_RUNS).contains(&runs) {
        runs = ELLIPSE_MOST_RUNS;
    }
    let dt = (hi - lo) / f64::from(runs);
    Some(
        (0..=runs)
            .map(|k| {
                let (sin, cos) = (lo + dt * f64::from(k)).sin_cos();
                (
                    center.0 + u.0 * cos + v.0 * sin,
                    center.1 + u.1 * cos + v.1 * sin,
                )
            })
            .collect(),
    )
}

/// A face's projected region: its loops' projections combined even-odd. Each edge is taken
/// at the points its cut profile is made of, so a profile edge lies on the region's boundary.
fn face_region(frame: &ShapeFrame, body: &BRepBody, face: FaceId) -> Option<Paths> {
    let topo = body.topology();
    let f = body.face(face)?;
    let mut loops: Paths = Vec::new();
    for &lp in &f.loops {
        let mut ring: Path = Vec::new();
        for &co in topo.loop_coedges(lp) {
            let coedge = topo.coedge(co)?;
            let edge = topo.edge(coedge.edge)?;
            let Some(curve) = &edge.curve else {
                continue;
            };
            let r = edge.range.unwrap_or_else(|| curve.parameter_range());
            let mut pts = match project_edge(frame, curve, r.start, r.end) {
                Some(piece) => piece.samples().to_vec(),
                // an edge seen end on is a point
                None => vec![frame.project(curve.evaluate(r.start, 0).ok()?.point)],
            };
            if edge.reversed == coedge.forward {
                pts.reverse();
            }
            for (x, y) in pts {
                ring.push(IntPoint::new(
                    (x * SCALE).round() as i64,
                    (y * SCALE).round() as i64,
                ));
            }
        }
        if ring.len() >= 3 {
            loops.push(ring);
        }
    }
    let mut clip = Clipper::new(0);
    clip.add_paths(&loops, PolyType::Subject, true).ok()?;
    clip.execute(
        ClipType::Union,
        PolyFillType::EvenOdd,
        PolyFillType::EvenOdd,
    )
    .ok()
    .flatten()
}

/// The distance (cm) from a point to the nearest edge of the region boundary.
fn boundary_distance(region: &Paths, p: (f64, f64)) -> f64 {
    let (px, py) = (p.0 * SCALE, p.1 * SCALE);
    let mut best = f64::INFINITY;
    for ring in region {
        for k in 0..ring.len() {
            let a = ring[k];
            let b = ring[(k + 1) % ring.len()];
            let (ax, ay, bx, by) = (a.x as f64, a.y as f64, b.x as f64, b.y as f64);
            let (dx, dy) = (bx - ax, by - ay);
            let len2 = dx * dx + dy * dy;
            let t = if len2 == 0.0 {
                0.0
            } else {
                (((px - ax) * dx + (py - ay) * dy) / len2).clamp(0.0, 1.0)
            };
            best = best.min((px - ax - t * dx).hypot(py - ay - t * dy));
        }
    }
    best / SCALE
}

/// A body's nest shape in millimetres, in the frame of its nesting face.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NestShape {
    /// The shape's profile as it is cut: every outline and through-hole edge, once.
    pub segments: Vec<NestSegment>,
    /// The outer boundary of the area the body covers, a closed polygon.
    pub outline: Vec<(f64, f64)>,
}

/// The body's nest shape on the face `frame` was taken from, in millimetres; empty when the
/// body has no faces that cover any area.
#[must_use]
pub fn nest_segments(body: &BRepBody, frame: &ShapeFrame) -> Vec<NestSegment> {
    nest_shape(body, frame).segments
}

/// The body's nest shape (profile and outline) on the face `frame` was taken from; empty when
/// the body has no faces that cover any area.
#[must_use]
pub fn nest_shape(body: &BRepBody, frame: &ShapeFrame) -> NestShape {
    let mut regions: Paths = Vec::new();
    for face in body.faces() {
        if let Some(mut paths) = face_region(frame, body, face) {
            regions.append(&mut paths);
        }
    }
    let mut clip = Clipper::new(0);
    if clip.add_paths(&regions, PolyType::Subject, true).is_err() {
        return NestShape::default();
    }
    let Ok(Some(region)) = clip.execute(
        ClipType::Union,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    ) else {
        return NestShape::default();
    };
    if region.iter().map(area).sum::<f64>() == 0.0 {
        return NestShape::default();
    }
    let outline: Vec<(f64, f64)> = region
        .iter()
        .max_by(|a, b| area(a).abs().total_cmp(&area(b).abs()))
        .map(|p| {
            p.iter()
                .map(|q| (q.x as f64 / SCALE * 10.0, q.y as f64 / SCALE * 10.0))
                .collect()
        })
        .unwrap_or_default();
    let topo = body.topology();
    let mut kept: Vec<Piece> = Vec::new();
    for id in body.edges() {
        let Some(edge) = topo.edge(id) else {
            continue;
        };
        let Some(curve) = &edge.curve else {
            continue;
        };
        let r = edge.range.unwrap_or_else(|| curve.parameter_range());
        let Some(piece) = project_edge(frame, curve, r.start, r.end) else {
            continue;
        };
        if piece
            .probes()
            .into_iter()
            .all(|q| boundary_distance(&region, q) <= ON_BOUNDARY)
            && !kept.iter().any(|k| k.same_as(&piece))
        {
            kept.push(piece);
        }
    }
    // Where outline edges overlap (a face raised or lowered at the outline), the outline is cut
    // at every kept edge's end and each stretch is written once.
    let cuts: Vec<(f64, f64)> = kept.iter().flat_map(Piece::ends).collect();
    let mut pieces: Vec<Piece> = Vec::new();
    for piece in kept.iter().flat_map(|p| p.split(&cuts)) {
        if !pieces.iter().any(|k| k.same_as(&piece)) {
            pieces.push(piece);
        }
    }
    let kept = pieces;
    let mm = |(x, y): (f64, f64)| (x * 10.0, y * 10.0);
    let line = |a, b| NestSegment::Line {
        start: mm(a),
        end: mm(b),
        layer: 1,
        pen: 1,
    };
    let mut segments = Vec::new();
    for piece in kept {
        match piece {
            Piece::Polyline(p) => segments.extend(p.windows(2).map(|w| line(w[0], w[1]))),
            Piece::Spline(p) => segments.push(NestSegment::Spline {
                start: mm(p[0]),
                end: mm(p[p.len() - 1]),
                points: p[1..p.len() - 1].iter().map(|&q| mm(q)).collect(),
                layer: 1,
                pen: 1,
            }),
            Piece::Arc {
                start,
                end,
                center,
                clockwise,
                ..
            } => segments.push(NestSegment::Arc {
                start: mm(start),
                end: mm(end),
                center: mm(center),
                clockwise,
                layer: 1,
                pen: 1,
            }),
        }
    }
    NestShape { segments, outline }
}

impl NestSource {
    /// A design body as a nest source: its shape on its nesting face (`face`, or the body's
    /// largest planar face by the nesting-face rule, in a scene that is Z up or not), seen
    /// from the side away from the face when `flipped` (see
    /// [`NestAuthoring::is_flipped`](super::authoring::NestAuthoring::is_flipped)). `None`
    /// when the body has no planar face or covers no area.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn from_body(
        url: String,
        occurrence: Option<String>,
        material_id: String,
        quantity: i32,
        body: &BRepBody,
        face: Option<FaceId>,
        z_up: bool,
        flipped: bool,
    ) -> Option<Self> {
        let face = match face {
            Some(f) => f,
            None => largest_area_planar_face(body, z_up)?,
        };
        let mut frame = ShapeFrame::of_face(body, face)?;
        if flipped {
            frame = frame.flipped();
        }
        let shape = nest_shape(body, &frame);
        (!shape.outline.is_empty()).then_some(NestSource {
            url,
            occurrence,
            data_file: None,
            material_id,
            kind: SourceKind::Body,
            outline: shape.outline,
            segments: shape.segments,
            quantity,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};

    fn block(center: Point3, l: f64, w: f64, h: f64) -> BRepBody {
        let obb = OrientedBoundingBox3D::create(center, Vector3::X, Vector3::Y, l, w, h)
            .expect("a valid box");
        TemporaryBRepManager::get()
            .create_box(&obb)
            .expect("the box builds")
    }

    fn cut(target: &mut BRepBody, tool: &BRepBody) {
        TemporaryBRepManager::get()
            .boolean_operation(Some(target), Some(tool), 0)
            .expect("the cut succeeds");
    }

    fn rod(x: f64, y: f64, z0: f64, z1: f64, r: f64) -> BRepBody {
        TemporaryBRepManager::get()
            .create_cylinder_or_cone(Point3::new(x, y, z0), r, Point3::new(x, y, z1), r)
            .expect("the cylinder builds")
    }

    fn shape(body: &BRepBody) -> Vec<NestSegment> {
        let face = largest_area_planar_face(body, false).expect("a nesting face");
        nest_segments(
            body,
            &ShapeFrame::of_face(body, face).expect("a planar face"),
        )
    }

    fn length(s: &NestSegment) -> f64 {
        match *s {
            NestSegment::Line { start, end, .. } => (end.0 - start.0).hypot(end.1 - start.1),
            NestSegment::Arc { .. } | NestSegment::Spline { .. } => 0.0,
        }
    }

    fn arcs(segments: &[NestSegment]) -> Vec<(f64, f64, f64)> {
        segments
            .iter()
            .filter_map(|s| match s {
                NestSegment::Arc {
                    start, end, center, ..
                } => Some((start.0 - center.0).hypot(start.1 - center.1))
                    .map(|r| (r, start.0 - end.0, start.1 - end.1)),
                NestSegment::Line { .. } | NestSegment::Spline { .. } => None,
            })
            .collect()
    }

    #[test]
    fn a_plate_nests_as_its_outline() {
        let s = shape(&block(Point3::ORIGIN, 10.0, 6.0, 1.0));
        assert_eq!(s.len(), 4);
        let total: f64 = s.iter().map(length).sum();
        assert!((total - 320.0).abs() < 1e-9, "{total}");
    }

    #[test]
    fn through_holes_belong_to_the_shape_and_a_blind_pocket_does_not() {
        let mut plate = block(Point3::ORIGIN, 10.0, 6.0, 1.0);
        cut(&mut plate, &rod(-3.0, -1.0, -1.0, 1.0, 0.75));
        cut(
            &mut plate,
            &block(Point3::new(1.5, -0.5, 0.0), 3.0, 3.0, 2.0),
        );
        let s = shape(&plate);
        let lines: Vec<_> = s
            .iter()
            .filter(|s| matches!(s, NestSegment::Line { .. }))
            .collect();
        assert_eq!(lines.len(), 8);
        let total: f64 = lines.iter().map(|s| length(s)).sum();
        assert!((total - 440.0).abs() < 1e-9, "{total}");
        let a = arcs(&s);
        assert_eq!(a.len(), 1);
        assert!(
            (a[0].0 - 7.5).abs() < 1e-9 && a[0].1 == 0.0 && a[0].2 == 0.0,
            "{a:?}"
        );

        let mut pocketed = block(Point3::ORIGIN, 10.0, 6.0, 1.0);
        cut(
            &mut pocketed,
            &block(Point3::new(1.5, -0.5, 0.5), 3.0, 3.0, 0.8),
        );
        assert_eq!(shape(&pocketed).len(), 4);
    }

    #[test]
    fn a_curved_notch_stays_an_exact_arc() {
        let mut plate = block(Point3::ORIGIN, 10.0, 6.0, 1.0);
        cut(&mut plate, &rod(5.0, 3.0, -1.0, 1.0, 1.5));
        let s = shape(&plate);
        let a = arcs(&s);
        assert_eq!(a.len(), 1, "{s:?}");
        assert!((a[0].0 - 15.0).abs() < 1e-9);
        assert_eq!(s.len(), 5);
    }

    fn line_lengths(segments: &[NestSegment]) -> Vec<f64> {
        let mut l: Vec<f64> = segments
            .iter()
            .map(|s| match s {
                NestSegment::Line { .. } => (length(s) * 1e6).round() / 1e6,
                NestSegment::Arc { .. } | NestSegment::Spline { .. } => f64::NAN,
            })
            .collect();
        l.sort_by(f64::total_cmp);
        l
    }

    #[test]
    fn an_outline_lowered_in_part_is_cut_where_the_lowered_face_meets_it() {
        // A notch cut 0.4 cm into the top at the outline, x -1..1 (the reference returns the top
        // edge as three lines, split at the notch, and does not repeat the bottom face's edge).
        let mut notched = block(Point3::ORIGIN, 10.0, 6.0, 1.0);
        cut(
            &mut notched,
            &block(Point3::new(0.0, 2.0, 0.5), 2.0, 4.0, 0.8),
        );
        assert_eq!(
            line_lengths(&shape(&notched)),
            [20.0, 40.0, 40.0, 60.0, 60.0, 100.0]
        );
        // A step lowering the whole of x < -1: both long edges split at x = -1.
        let mut stepped = block(Point3::ORIGIN, 10.0, 6.0, 1.0);
        cut(
            &mut stepped,
            &block(Point3::new(-4.0, 0.0, 0.5), 6.0, 8.0, 0.8),
        );
        assert_eq!(
            line_lengths(&shape(&stepped)),
            [40.0, 40.0, 60.0, 60.0, 60.0, 60.0]
        );
    }

    /// Asserts a closed spline sampled over a whole turn lies on the ellipse of the given
    /// radii (mm) about the samples' mean, its axes along the plane's, and returns its
    /// interior point count.
    fn on_ellipse(s: &NestSegment, a: f64, b: f64) -> usize {
        let NestSegment::Spline {
            start, end, points, ..
        } = s
        else {
            panic!("not a spline: {s:?}");
        };
        let all: Vec<_> = std::iter::once(start).chain(points).chain([end]).collect();
        let lo = |k: fn(&(f64, f64)) -> f64| all.iter().map(|p| k(p)).fold(f64::MAX, f64::min);
        let hi = |k: fn(&(f64, f64)) -> f64| all.iter().map(|p| k(p)).fold(f64::MIN, f64::max);
        let (w, h) = (hi(|p| p.0) - lo(|p| p.0), hi(|p| p.1) - lo(|p| p.1));
        let (a, b) = if w > h { (a, b) } else { (b, a) };
        // a whole turn in equal steps: the samples before the closing one average to the centre
        let turn = &all[..all.len() - 1];
        let n = turn.len() as f64;
        let c = (
            turn.iter().map(|p| p.0).sum::<f64>() / n,
            turn.iter().map(|p| p.1).sum::<f64>() / n,
        );
        for p in &all {
            let e = ((p.0 - c.0) / a).powi(2) + ((p.1 - c.1) / b).powi(2);
            assert!((e - 1.0).abs() < 1e-9, "{p:?} off the ellipse ({e})");
        }
        points.len()
    }

    /// A planar sheet `w` x `h` cm about the origin with an elliptical hole of radii `a` and
    /// `b` cm.
    fn sheet_with_elliptical_hole(w: f64, h: f64, a: f64, b: f64) -> BRepBody {
        let m = TemporaryBRepManager::get();
        let (x, y) = (w / 2.0, h / 2.0);
        let corners = [(-x, -y), (x, -y), (x, y), (-x, y)];
        let sides: Vec<Curve3D> = (0..4)
            .map(|i| {
                let (p, q) = (corners[i], corners[(i + 1) % 4]);
                Curve3D::Line(
                    cw_geom::Line3D::create(Point3::new(p.0, p.1, 0.0), Point3::new(q.0, q.1, 0.0))
                        .expect("a line"),
                )
            })
            .collect();
        let hole = Curve3D::Ellipse(
            cw_geom::Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, a, b)
                .expect("an ellipse"),
        );
        let outer = m.create_wire_from_curves(&sides, false).expect("a wire").0;
        let inner = m.create_wire_from_curves(&[hole], false).expect("a wire").0;
        m.create_face_from_planar_wires(&[outer, inner])
            .expect("the face builds")
    }

    #[test]
    fn an_elliptical_hole_is_one_spline_sampled_as_an_ellipse_is() {
        // (sheet, hole radii in cm, inner points): a 2 cm major radius within 0.001 cm takes
        // steps of 2 acos(0.9995), 100 runs a turn; a 20 cm one 2 acos(0.99995), 315 runs
        for (w, h, a, b, inner) in [(10.0, 6.0, 2.0, 1.0, 99), (60.0, 40.0, 20.0, 10.0, 314)] {
            let s = shape(&sheet_with_elliptical_hole(w, h, a, b));
            let splines: Vec<_> = s
                .iter()
                .filter(|g| matches!(g, NestSegment::Spline { .. }))
                .collect();
            assert_eq!((s.len(), splines.len()), (5, 1), "{s:?}");
            assert_eq!(on_ellipse(splines[0], a * 10.0, b * 10.0), inner);
            let NestSegment::Spline { start, end, .. } = splines[0] else {
                unreachable!()
            };
            assert!((start.0 - end.0).hypot(start.1 - end.1) < 1e-9);
        }
    }

    #[test]
    fn a_circle_seen_at_a_slant_is_sampled_as_an_ellipse() {
        let frame = ShapeFrame {
            origin: Point3::ORIGIN,
            x: Vector3::X,
            y: Vector3::Y,
            normal: Vector3::Z,
            shift: 0.0,
        };
        // tilted 60 degrees about X: radius 3 across X, 1.5 along Y
        let tilt = std::f64::consts::FRAC_PI_3;
        let normal = Vector3::new(0.0, -tilt.sin(), tilt.cos());
        let circle = Curve3D::Circle(
            cw_geom::Circle3D::create_by_center(Point3::new(1.0, 2.0, 3.0), normal, 3.0)
                .expect("a circle"),
        );
        let Some(Piece::Spline(p)) = project_edge(&frame, &circle, 0.0, TAU) else {
            panic!("not a spline");
        };
        let mm: Vec<_> = p.iter().map(|q| (q.0 * 10.0, q.1 * 10.0)).collect();
        let segment = NestSegment::Spline {
            start: mm[0],
            end: mm[mm.len() - 1],
            points: mm[1..mm.len() - 1].to_vec(),
            layer: 1,
            pen: 1,
        };
        // a 3 cm major radius: steps of 2 acos(2999/3000), 122 runs a turn
        assert_eq!(on_ellipse(&segment, 30.0, 15.0), 121);
        // seen square on, it stays an exact circle
        let flat = Curve3D::Circle(
            cw_geom::Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 3.0).expect("a circle"),
        );
        assert!(matches!(
            project_edge(&frame, &flat, 0.0, TAU),
            Some(Piece::Arc { .. })
        ));
        // seen edge on, it is no ellipse
        let edge_on = Curve3D::Circle(
            cw_geom::Circle3D::create_by_center(Point3::ORIGIN, Vector3::X, 3.0).expect("a circle"),
        );
        assert!(matches!(
            project_edge(&frame, &edge_on, 0.0, TAU),
            Some(Piece::Polyline(_))
        ));
    }

    #[test]
    fn a_tiny_ellipse_turns_at_most_a_third_of_a_turn_a_step() {
        let frame = ShapeFrame {
            origin: Point3::ORIGIN,
            x: Vector3::X,
            y: Vector3::Y,
            normal: Vector3::Z,
            shift: 0.0,
        };
        // a major radius of 0.0015 cm would allow steps of 2 acos(1/3) within the tolerance;
        // three quarters of a turn takes three steps, not two
        let arc = Curve3D::EllipticalArc(
            cw_geom::EllipticalArc3D::create(
                Point3::ORIGIN,
                Vector3::Z,
                Vector3::X,
                0.0015,
                0.001,
                0.0,
                1.5 * std::f64::consts::PI,
            )
            .expect("an elliptical arc"),
        );
        let Some(Piece::Spline(p)) = project_edge(&frame, &arc, 0.0, 1.5 * std::f64::consts::PI)
        else {
            panic!("not a spline");
        };
        assert_eq!(p.len(), 4);
    }

    #[test]
    fn a_free_form_edge_is_sampled_where_it_bends() {
        let frame = ShapeFrame {
            origin: Point3::ORIGIN,
            x: Vector3::X,
            y: Vector3::Y,
            normal: Vector3::Z,
            shift: 0.0,
        };
        let bezier = Curve3D::Nurbs(
            cw_geom::NurbsCurve3::create_non_rational(
                &[
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(1.0, 2.0, 1.0),
                    Point3::new(3.0, -2.0, 2.0),
                    Point3::new(4.0, 0.0, 0.0),
                ],
                3,
                &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                false,
            )
            .expect("a curve"),
        );
        let Some(Piece::Spline(p)) = project_edge(&frame, &bezier, 0.0, 1.0) else {
            panic!("not a spline");
        };
        // halved until flat to 0.001 cm at the middle and at 0.31 and 0.69 of each interval:
        // 62 intervals, the first ending at 1/128 of the way
        assert_eq!(p.len(), 63);
        let at = |t: f64| {
            let u = 1.0 - t;
            (
                3.0 * u * u * t + 9.0 * u * t * t + 4.0 * t * t * t,
                6.0 * u * u * t - 6.0 * u * t * t,
            )
        };
        let near = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) < 1e-12;
        assert!(near(p[0], at(0.0)) && near(p[1], at(1.0 / 128.0)));
        assert!(near(p[62], at(1.0)));
        // nearly straight curves whose middles stay near their chords are halved for what
        // lies 0.31 or 0.69 of the way along
        for (p1, p2, n) in [
            ((1.49, -0.002), (1.95, 0.0115), 25),
            ((1.62, 0.0049), (1.84, -0.0017), 28),
            ((1.48, 0.0098), (1.92, 0.0059), 27),
        ] {
            let curve = Curve3D::Nurbs(
                cw_geom::NurbsCurve3::create_non_rational(
                    &[
                        Point3::ORIGIN,
                        Point3::new(p1.0, p1.1, 0.0),
                        Point3::new(p2.0, p2.1, 0.0),
                        Point3::new(3.0, 0.0, 0.0),
                    ],
                    3,
                    &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                    false,
                )
                .expect("a curve"),
            );
            let Some(Piece::Spline(p)) = project_edge(&frame, &curve, 0.0, 1.0) else {
                panic!("not a spline");
            };
            assert_eq!(p.len(), n, "{p1:?} {p2:?}");
        }
        // a corner a third of the way along is halved towards twenty times over, and no
        // interval narrower than 1e-9 is halved
        for (range, size, n) in [(1.0, 1e4, 22), (1e-6, 1.0, 12)] {
            let corner = Curve3D::Nurbs(
                cw_geom::NurbsCurve3::create_non_rational(
                    &[
                        Point3::ORIGIN,
                        Point3::new(size, size, 0.0),
                        Point3::new(2.0 * size, 0.0, 0.0),
                    ],
                    1,
                    &[0.0, 0.0, range / 3.0, range, range],
                    false,
                )
                .expect("a curve"),
            );
            let Some(Piece::Spline(p)) = project_edge(&frame, &corner, 0.0, range) else {
                panic!("not a spline");
            };
            assert_eq!(p.len(), n, "{range} {size}");
        }
    }

    #[test]
    fn a_flipped_body_is_seen_from_the_side_away_from_its_face() {
        // a plate off the origin with a notch at one corner and a round hole
        let mut plate = block(Point3::new(7.0, 4.0, 0.5), 10.0, 6.0, 1.0);
        cut(
            &mut plate,
            &block(Point3::new(3.0, 6.0, 0.5), 2.0, 2.0, 2.0),
        );
        cut(&mut plate, &rod(9.0, 4.0, -1.0, 2.0, 1.0));
        let face = largest_area_planar_face(&plate, false).expect("a nesting face");
        let frame = ShapeFrame::of_face(&plate, face).expect("a planar face");
        let flipped = frame.flipped();
        assert_eq!(flipped.normal, -frame.normal);
        assert_eq!(flipped.flipped().shift, 0.0);
        let mirror = |(x, y): (f64, f64)| (20.0 * frame.origin.x - x, y);
        let seen = nest_segments(&plate, &frame);
        let expected: Vec<NestSegment> = seen
            .iter()
            .map(|s| match s.clone() {
                NestSegment::Line {
                    start,
                    end,
                    layer,
                    pen,
                } => NestSegment::Line {
                    start: mirror(start),
                    end: mirror(end),
                    layer,
                    pen,
                },
                NestSegment::Arc {
                    start,
                    end,
                    center,
                    clockwise,
                    layer,
                    pen,
                } => NestSegment::Arc {
                    start: mirror(start),
                    end: mirror(end),
                    center: mirror(center),
                    clockwise: !clockwise,
                    layer,
                    pen,
                },
                NestSegment::Spline { .. } => unreachable!(),
            })
            .collect();
        let got = nest_segments(&plate, &flipped);
        assert_eq!(got.len(), expected.len());
        let near = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) < 1e-9;
        for (g, e) in got.iter().zip(&expected) {
            match (g, e) {
                (
                    NestSegment::Line { start, end, .. },
                    NestSegment::Line {
                        start: s2, end: e2, ..
                    },
                ) => assert!(near(*start, *s2) && near(*end, *e2), "{g:?} {e:?}"),
                (
                    NestSegment::Arc {
                        start,
                        end,
                        center,
                        clockwise,
                        ..
                    },
                    NestSegment::Arc {
                        start: s2,
                        end: e2,
                        center: c2,
                        clockwise: w2,
                        ..
                    },
                ) => assert!(
                    near(*start, *s2) && near(*end, *e2) && near(*center, *c2) && clockwise == w2,
                    "{g:?} {e:?}"
                ),
                _ => panic!("{g:?} {e:?}"),
            }
        }
        assert!(seen.iter().any(|s| matches!(s, NestSegment::Arc { .. })));
        // a source from the body takes the flip it is given
        let source = |flip| {
            NestSource::from_body(
                String::new(),
                None,
                String::new(),
                1,
                &plate,
                None,
                false,
                flip,
            )
            .expect("a nest source")
            .segments
        };
        assert_eq!(source(false), seen);
        assert_eq!(source(true), got);
        // the turn is about the point at the origin's world x
        let off = ShapeFrame {
            origin: Point3::new(3.0, 1.0, 2.0),
            x: Vector3::X,
            y: Vector3::Y,
            normal: Vector3::Z,
            shift: 0.0,
        };
        let p = Point3::new(5.0, 2.0, 2.0);
        assert_eq!(off.project(p), (2.0, 1.0));
        assert_eq!(off.flipped().project(p), (4.0, 1.0));
    }

    #[test]
    fn a_boss_inside_the_outline_leaves_only_the_outline() {
        let mut bossed = block(Point3::ORIGIN, 10.0, 6.0, 1.0);
        TemporaryBRepManager::get()
            .boolean_operation(Some(&mut bossed), Some(&rod(0.0, 0.0, 0.5, 1.0, 1.0)), 2)
            .expect("the union succeeds");
        assert_eq!(line_lengths(&shape(&bossed)), [60.0, 60.0, 100.0, 100.0]);
    }

    #[test]
    fn a_whole_circle_cut_at_points_wraps_through_its_seam() {
        let samples = vec![(1.0, 0.0); 3];
        let circle = Piece::Arc {
            start: (1.0, 0.0),
            end: (1.0, 0.0),
            center: (0.0, 0.0),
            radius: 1.0,
            clockwise: false,
            samples,
        };
        let parts = circle.split(&[(0.0, 1.0), (0.0, -1.0)]);
        let ends: Vec<_> = parts
            .iter()
            .map(|p| match p {
                Piece::Arc { start, end, .. } => (*start, *end),
                _ => unreachable!(),
            })
            .collect();
        assert_eq!(ends, [((0.0, 1.0), (0.0, -1.0)), ((0.0, -1.0), (0.0, 1.0))]);
    }

    #[test]
    fn a_polyline_is_cut_at_an_inner_vertex_and_inside_a_segment() {
        let p = Piece::Polyline(vec![(0.0, 0.0), (1.0, 0.0), (2.0, 1.0)]);
        let parts: Vec<_> = p
            .split(&[(1.0, 0.0), (1.5, 0.5)])
            .into_iter()
            .map(|q| match q {
                Piece::Polyline(v) => v,
                _ => unreachable!(),
            })
            .collect();
        assert_eq!(
            parts,
            [
                vec![(0.0, 0.0), (1.0, 0.0)],
                vec![(1.0, 0.0), (1.5, 0.5)],
                vec![(1.5, 0.5), (2.0, 1.0)]
            ]
        );
    }

    #[test]
    fn an_open_arc_is_cut_only_at_points_on_it() {
        let arc = Piece::Arc {
            start: (1.0, 0.0),
            end: (-1.0, 0.0),
            center: (0.0, 0.0),
            radius: 1.0,
            clockwise: true,
            samples: Vec::new(),
        };
        // Clockwise from (1, 0) the arc passes (0, -1), not (0, 1).
        let ends: Vec<_> = arc
            .split(&[(0.0, 1.0), (0.0, -1.0), (0.5, 0.0)])
            .iter()
            .map(|p| match p {
                Piece::Arc { start, end, .. } => (*start, *end),
                _ => unreachable!(),
            })
            .collect();
        assert_eq!(
            ends,
            [((1.0, 0.0), (0.0, -1.0)), ((0.0, -1.0), (-1.0, 0.0))]
        );
    }
}
