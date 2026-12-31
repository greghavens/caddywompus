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
        })
    }

    /// A point's in-plane coordinates (cm).
    fn project(&self, p: Point3) -> (f64, f64) {
        let d = p - self.origin;
        (d.dot(self.x), d.dot(self.y))
    }
}

/// A projected edge.
#[derive(Clone, Debug)]
enum Piece {
    /// A polyline of in-plane points (a straight edge has two).
    Polyline(Vec<(f64, f64)>),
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
            Piece::Polyline(p) => p,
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
            (Piece::Polyline(a), Piece::Polyline(b)) if a.len() == b.len() => {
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
            Piece::Polyline(p) => vec![p[0], p[p.len() - 1]],
            Piece::Arc { start, end, .. } if start == end => Vec::new(),
            Piece::Arc { start, end, .. } => vec![*start, *end],
        }
    }

    /// The piece cut at every point of `cuts` that lies inside it, in order along it.
    fn split(&self, cuts: &[(f64, f64)]) -> Vec<Piece> {
        let near = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) <= SAME;
        match self {
            Piece::Polyline(p) => {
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
                runs.into_iter().map(Piece::Polyline).collect()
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
    Some(arc.unwrap_or(Piece::Polyline(samples)))
}

/// A face's projected region: its loops' projections combined even-odd.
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
            let n = if matches!(curve, Curve3D::Line(_)) {
                1
            } else {
                CURVE_SAMPLES
            };
            let mut pts = edge_points(curve, r.start, r.end, n)?;
            if edge.reversed == coedge.forward {
                pts.reverse();
            }
            for p in pts {
                let (x, y) = frame.project(p);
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
    /// largest planar face by the nesting-face rule, seen through `to_world` in a scene that
    /// is Z up or not). `None` when the body has no planar face or covers no area.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn from_body(
        url: String,
        occurrence: Option<String>,
        material_id: String,
        quantity: i32,
        body: &BRepBody,
        face: Option<FaceId>,
        to_world: impl Fn(Vector3) -> Vector3,
        z_up: bool,
    ) -> Option<Self> {
        let face = match face {
            Some(f) => f,
            None => largest_area_planar_face(body, to_world, z_up)?,
        };
        let shape = nest_shape(body, &ShapeFrame::of_face(body, face)?);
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
        let face = largest_area_planar_face(body, |v| v, false).expect("a nesting face");
        nest_segments(
            body,
            &ShapeFrame::of_face(body, face).expect("a planar face"),
        )
    }

    fn length(s: &NestSegment) -> f64 {
        match *s {
            NestSegment::Line { start, end, .. } => (end.0 - start.0).hypot(end.1 - start.1),
            NestSegment::Arc { .. } => 0.0,
        }
    }

    fn arcs(segments: &[NestSegment]) -> Vec<(f64, f64, f64)> {
        segments
            .iter()
            .filter_map(|s| match *s {
                NestSegment::Arc {
                    start, end, center, ..
                } => Some((start.0 - center.0).hypot(start.1 - center.1))
                    .map(|r| (r, start.0 - end.0, start.1 - end.1)),
                NestSegment::Line { .. } => None,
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
                NestSegment::Arc { .. } => f64::NAN,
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
                Piece::Polyline(_) => unreachable!(),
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
                Piece::Arc { .. } => unreachable!(),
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
                Piece::Polyline(_) => unreachable!(),
            })
            .collect();
        assert_eq!(
            ends,
            [((1.0, 0.0), (0.0, -1.0)), ((0.0, -1.0), (-1.0, 0.0))]
        );
    }
}
