//! A body's nest shape: its silhouette seen along its nesting face's normal, as the lines and
//! arcs of the body's own edges.
//!
//! Projecting a whole body into a sketch on its nesting face gives the body's outline along the
//! face normal: the outer boundary and every hole that goes right through. Features that stop
//! inside the body (a pocket, a chamfer on the far side) leave nothing, and a curved edge parallel
//! to the face stays an exact arc. The region the body covers is the union of its projected
//! faces; a curved face that folds over along the view (a rod lying on its side, a dome) covers
//! what lies under it as well, out to its silhouette. An edge, or a face's silhouette seen along the normal, is part
//! of the shape where the body covers one side of its projection and not the other, told from
//! the exact faces: a silhouette lying just inside another part of the body is no edge of the
//! shape however near the boundary it runs. A piece partly hidden under the rest of the body
//! keeps its stretches between the points where it crosses other pieces. A circle seen edge on
//! runs straight to where it turns back.
//! Edges projecting onto the same curve count once, the first in the body's edge order, and
//! where outline edges overlap the outline is cut at every outline edge's end, each stretch
//! written once.

use super::model::{NestSegment, NestSource, SourceKind};
use super::nesting_face::largest_area_planar_face;
use cw_brep::conventions::KERNEL_POINT_TOL;
use cw_brep::facet::face::{FaceMesh, FaceSettings, facet_body};
use cw_brep::{BRepBody, Shadow};
use cw_clipper::clipper::{ClipType, Clipper, IntPoint, Path, Paths, PolyFillType, PolyType, area};
use cw_geom::intersect::even_samples;
use cw_geom::{Curve3D, NurbsCurve3, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Interval, Matrix4, Point2, Point3, Vector3};
use cw_topology::FaceId;
use std::collections::HashMap;
use std::f64::consts::TAU;

/// Grid units per centimetre the region union works in.
const SCALE: f64 = 1e7;
/// Samples along a curved edge.
const CURVE_SAMPLES: usize = 256;
/// Projected curves closer than this (cm) are the same curve: the distance within which the
/// kernel takes two points for one. The body's shadow is asked for this far to either side
/// of a piece, so a piece is off the outline as soon as it is another curve than the outline.
const SAME: f64 = KERNEL_POINT_TOL;
/// How far (cm) a crossing found where two curves all but touch may lie along them from the
/// end of a curve that is the same point.
const ALONG: f64 = 5e-5;
/// The facets a folded face's shadow is made of: within this chord tolerance (cm).
const FOLD_FACETS: FaceSettings = FaceSettings {
    surface_tol: 1e-3,
    normal_tol: 0.0,
    max_edge_length: 0.0,
    grid_aspect_ratio: 0.0,
};
/// How far (cm) inside the region known to be covered a point has to lie to be taken for
/// hidden: many times what rounding to the region's grid moves the corner two straight edges
/// make, but for edges [`SLIGHT`]ly apart.
const CLEAR: f64 = 1e-4;
/// The sine of the angle below which two straight edges are all but parallel.
const SLIGHT: f64 = 0.01;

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
    /// The frame of a sketch, for curves already in its space.
    pub(super) const SKETCH: Self = Self {
        origin: Point3::ORIGIN,
        x: Vector3::X,
        y: Vector3::Y,
        normal: Vector3::Z,
        shift: 0.0,
    };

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

    /// The transform into the frame's space (cm): in-plane x and y, and the height above
    /// the frame's plane.
    pub(super) fn matrix(&self) -> Matrix4 {
        let row = |axis: Vector3, shift: f64| {
            let origin = self.origin - Point3::ORIGIN;
            [axis.x, axis.y, axis.z, shift - origin.dot(axis)]
        };
        Matrix4::from_rows([
            row(self.x, self.shift),
            row(self.y, 0.0),
            row(self.normal, 0.0),
            [0.0, 0.0, 0.0, 1.0],
        ])
    }

    /// The point of the plane with these in-plane coordinates (cm).
    fn lift(&self, q: (f64, f64)) -> Point3 {
        self.origin + self.x * (q.0 - self.shift) + self.y * q.1
    }

    /// A point's in-plane coordinates (cm).
    fn project(&self, p: Point3) -> (f64, f64) {
        let d = p - self.origin;
        (d.dot(self.x) + self.shift, d.dot(self.y))
    }
}

/// A projected edge.
#[derive(Clone, Debug)]
pub(super) enum Piece {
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
    pub(super) fn samples(&self) -> &[(f64, f64)] {
        match self {
            Piece::Polyline(p) | Piece::Spline(p) => p,
            Piece::Arc { samples, .. } => samples,
        }
    }

    /// The points a quarter, half and three quarters of the way along the piece, each with
    /// the direction across it.
    fn probes(&self) -> Vec<((f64, f64), (f64, f64))> {
        let s = self.samples();
        let lengths: Vec<f64> = s
            .windows(2)
            .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
            .collect();
        let whole: f64 = lengths.iter().sum();
        [0.25, 0.5, 0.75]
            .into_iter()
            .filter_map(|f| {
                let mut left = f * whole;
                let mut k = 0;
                while k + 1 < lengths.len() && left > lengths[k] {
                    left -= lengths[k];
                    k += 1;
                }
                let l = *lengths.get(k).filter(|l| **l > 0.0)?;
                let (a, b) = (s[k], s[k + 1]);
                let d = ((b.0 - a.0) / l, (b.1 - a.1) / l);
                let q = (a.0 + d.0 * left, a.1 + d.1 * left);
                if let Piece::Arc { center, radius, .. } = self {
                    let (x, y) = (q.0 - center.0, q.1 - center.1);
                    let r = x.hypot(y);
                    let n = (x / r, y / r);
                    return Some(((center.0 + n.0 * radius, center.1 + n.1 * radius), n));
                }
                Some((q, (-d.1, d.0)))
            })
            .collect()
    }

    fn length(&self) -> f64 {
        self.samples()
            .windows(2)
            .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
            .sum()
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
                    samples: a,
                    ..
                },
                Piece::Arc {
                    start: s2,
                    end: e2,
                    center: c2,
                    radius: r2,
                    samples: b,
                    ..
                },
            ) => {
                if s1 == e1 || s2 == e2 {
                    // No point of one whole circle lies farther from the other than their
                    // centres are apart and their radii differ, together.
                    let apart = (c1.0 - c2.0).hypot(c1.1 - c2.1) + (r1 - r2).abs();
                    return s1 == e1 && s2 == e2 && apart <= SAME;
                }
                let middle = |s: &[(f64, f64)]| s.get(s.len() / 2).copied();
                ((near(*s1, *s2) && near(*e1, *e2)) || (near(*s1, *e2) && near(*e1, *s2)))
                    && match (middle(a), middle(b)) {
                        (Some(p), Some(q)) => near(p, q),
                        _ => false,
                    }
            }
            _ => false,
        }
    }
}

impl Piece {
    /// The area a closed piece goes round.
    fn within(&self) -> f64 {
        match self {
            Piece::Arc { radius, .. } => std::f64::consts::PI * radius * radius,
            Piece::Polyline(s) | Piece::Spline(s) => {
                let o = s[0];
                let twice: f64 = s
                    .windows(2)
                    .map(|w| (w[0].0 - o.0) * (w[1].1 - o.1) - (w[1].0 - o.0) * (w[0].1 - o.1))
                    .sum();
                0.5 * twice.abs()
            }
        }
    }

    /// Whether a point lies on the piece: on its chords, or on its arc within its sweep.
    fn holds(&self, q: (f64, f64)) -> bool {
        self.comes_within(q, SAME)
    }

    /// Whether the piece's chords come within `reach` (cm) of a point; whether a point lies on
    /// its arc within its sweep.
    fn comes_within(&self, q: (f64, f64), reach: f64) -> bool {
        match self {
            Piece::Polyline(p) | Piece::Spline(p) => p.windows(2).any(|w| {
                let (a, b) = (w[0], w[1]);
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let len2 = dx * dx + dy * dy;
                let t = if len2 == 0.0 {
                    0.0
                } else {
                    (((q.0 - a.0) * dx + (q.1 - a.1) * dy) / len2).clamp(0.0, 1.0)
                };
                (q.0 - a.0 - t * dx).hypot(q.1 - a.1 - t * dy) <= reach
            }),
            Piece::Arc {
                start,
                end,
                center,
                radius,
                clockwise,
                ..
            } => {
                if ((q.0 - center.0).hypot(q.1 - center.1) - radius).abs() > SAME {
                    return false;
                }
                if start == end {
                    return true;
                }
                let dir = if *clockwise { -1.0 } else { 1.0 };
                let angle = |p: (f64, f64)| (p.1 - center.1).atan2(p.0 - center.0);
                let a0 = angle(*start);
                let along = |p: (f64, f64)| (dir * (angle(p) - a0)).rem_euclid(TAU);
                along(q) <= along(*end) + SAME / radius
            }
        }
    }

    /// The piece's end points (none for a closed one, whose seam is a point like any other).
    fn ends(&self) -> Vec<(f64, f64)> {
        match self {
            _ if self.is_closed() => Vec::new(),
            Piece::Polyline(p) | Piece::Spline(p) => vec![p[0], p[p.len() - 1]],
            Piece::Arc { start, end, .. } => vec![*start, *end],
        }
    }

    /// Whether the piece ends where it starts.
    fn is_closed(&self) -> bool {
        match self {
            Piece::Polyline(_) => false,
            Piece::Spline(p) => {
                let (a, b) = (p[0], p[p.len() - 1]);
                p.len() > 3 && (a.0 - b.0).hypot(a.1 - b.1) <= SAME
            }
            Piece::Arc { start, end, .. } => start == end,
        }
    }

    /// Parts of the piece that follow one another, as one: without the points it was only
    /// cut at.
    fn rejoined(&self, parts: &[Piece]) -> Piece {
        let own = self.samples();
        let mut all: Vec<(f64, f64)> = Vec::new();
        for (k, part) in parts.iter().enumerate() {
            let s = part.samples();
            if k == 0 {
                all.extend(s);
                continue;
            }
            let joint = s[0];
            if !own
                .iter()
                .any(|q| (q.0 - joint.0).hypot(q.1 - joint.1) <= SAME)
            {
                all.pop();
            }
            all.extend(&s[1..]);
        }
        match (self, parts.first(), parts.last()) {
            (Piece::Polyline(_), ..) => Piece::Polyline(all),
            (Piece::Spline(_), ..) => Piece::Spline(all),
            (
                Piece::Arc {
                    center,
                    radius,
                    clockwise,
                    ..
                },
                Some(Piece::Arc { start, .. }),
                Some(Piece::Arc { end, .. }),
            ) => Piece::Arc {
                start: *start,
                end: *end,
                center: *center,
                radius: *radius,
                clockwise: *clockwise,
                samples: all,
            },
            _ => self.clone(),
        }
    }

    /// The piece cut at every point of `cuts` that lies inside it, in order along it. A point
    /// at the seam of a closed piece is inside it like any other; one at an end of an open
    /// piece is not. Of a sampled curve all `cuts` are known to lie on it, beside its chords.
    fn split(&self, cuts: &[(f64, f64)]) -> Vec<Piece> {
        let near = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) <= SAME;
        match self {
            Piece::Polyline(p) | Piece::Spline(p) => {
                let last = p.len() - 1;
                let closed = self.is_closed();
                // The chords each cut is on and how far along: every chord of straight
                // runs, which can double back, and the nearest of a sampled curve's.
                let mut at: Vec<(usize, f64, (f64, f64))> = cuts
                    .iter()
                    .flat_map(|&c| {
                        let feet = (0..last).map(move |k| {
                            let (a, b) = (p[k], p[k + 1]);
                            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                            let len2 = dx * dx + dy * dy;
                            let t = if len2 > 0.0 {
                                (((c.0 - a.0) * dx + (c.1 - a.1) * dy) / len2).clamp(0.0, 1.0)
                            } else {
                                0.0
                            };
                            let foot = (a.0 + t * dx, a.1 + t * dy);
                            (k, t, (foot.0 - c.0).hypot(foot.1 - c.1))
                        });
                        let on: Vec<(usize, f64, f64)> = if matches!(self, Piece::Spline(_)) {
                            // Where it crosses itself two chords hold the point exactly.
                            let feet: Vec<_> = feet.collect();
                            let exact: Vec<_> =
                                feet.iter().copied().filter(|f| f.2 <= SAME).collect();
                            if exact.len() > 1 {
                                exact
                            } else {
                                feet.into_iter()
                                    .min_by(|x, y| x.2.total_cmp(&y.2))
                                    .into_iter()
                                    .collect()
                            }
                        } else {
                            feet.collect()
                        };
                        on.into_iter()
                            .filter(move |&(k, t, d)| {
                                let start = k == 0 && near(c, p[0]) && t < 0.5;
                                let end = k + 1 == last && near(c, p[last]) && t > 0.5;
                                let inside =
                                    closed || (k > 0 || t > 0.0) && (k + 1 < last || t < 1.0);
                                let on = matches!(self, Piece::Spline(_)) || d <= SAME;
                                on && inside && !start && !end
                            })
                            .map(move |(k, t, _)| (k, t, c))
                    })
                    .collect();
                at.sort_by(|x, y| x.0.cmp(&y.0).then(x.1.total_cmp(&y.1)));
                // A cut at an inner vertex is on both its chords.
                at.dedup_by(|x, y| {
                    near(x.2, y.2) && (x.0 == y.0 || (x.0 == y.0 + 1 && x.1 < 0.5 && y.1 > 0.5))
                });
                let mut runs = vec![vec![p[0]]];
                let mut cut = at.into_iter().peekable();
                for (k, &b) in p.iter().enumerate().skip(1) {
                    while let Some((_, _, c)) = cut.next_if(|c| c.0 < k) {
                        let run = runs.last_mut().expect("a run");
                        // A cut at an inner vertex takes the vertex's place.
                        if run.len() > 1 && near(run[run.len() - 1], c) {
                            run.pop();
                        }
                        run.push(c);
                        runs.push(vec![c]);
                    }
                    let run = runs.last_mut().expect("a run");
                    if !near(run[run.len() - 1], b) {
                        run.push(b);
                    }
                }
                // A closed piece runs from cut to cut: its seam is an end only where a cut is.
                if closed {
                    if let Some(&c) = cuts.iter().find(|&&c| near(c, p[0])) {
                        runs[0][0] = c;
                        if let Some(end) = runs.last_mut().and_then(|r| r.last_mut()) {
                            *end = c;
                        }
                    } else if runs.len() > 1 {
                        let first = runs.remove(0);
                        if let Some(run) = runs.last_mut() {
                            run.extend(&first[1..]);
                        }
                    }
                }
                runs.retain(|r| r.len() > 1);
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
                    .filter(|&&c| whole || !near(c, *start) && !near(c, *end))
                    .filter(|&&c| ((c.0 - center.0).hypot(c.1 - center.1) - radius).abs() <= SAME)
                    .map(|&c| (along(c), c))
                    .filter(|&(t, _)| whole || t > 0.0 && t < sweep)
                    .collect();
                at.sort_by(|x, y| x.0.total_cmp(&y.0));
                at.dedup_by(|x, y| near(x.1, y.1));
                if at.is_empty() {
                    return vec![self.clone()];
                }
                let stops: Vec<(f64, (f64, f64))> = if whole {
                    // A whole circle runs from cut to cut: its seam is no end.
                    if at.len() > 1 && near(at[0].1, at[at.len() - 1].1) {
                        at.pop();
                    }
                    let first = at[0];
                    at.push((first.0 + TAU, first.1));
                    at
                } else {
                    let mut stops = vec![(0.0, *start)];
                    stops.extend(at);
                    stops.push((sweep, *end));
                    stops
                };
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
                stops
                    .windows(2)
                    .map(|w| arc(w[0].0, w[0].1, w[1].0, w[1].1))
                    .collect()
            }
        }
    }
}

#[cfg(test)]
thread_local! {
    /// Nearest-point searches, starts of a search for a crossing and halvings done, and the
    /// most there may be.
    static WORK: std::cell::Cell<(u64, u64)> = const { std::cell::Cell::new((0, u64::MAX)) };
}

/// Counts a step of work for the tests.
fn count_work() {
    #[cfg(test)]
    WORK.with(|w| {
        let (done, most) = w.get();
        w.set((done + 1, most));
        assert!(done < most, "more than {most} steps of work");
    });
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

/// What is certain about where a curve's projection runs between two of its parameters, however
/// narrow a bend it has there.
enum Bound {
    Straight,
    /// A circle or ellipse `c + u cos t + v sin t` no farther than this (cm) from `c`.
    Conic(f64),
    /// Polynomial arcs: the parameters they run between, and each one's control points
    /// `(w x, w y, w)`, whose hull it cannot leave. The curve keeps within `off` (cm) of them.
    Arcs {
        stops: Vec<f64>,
        nets: Vec<Vec<[f64; 3]>>,
        period: Option<f64>,
        off: f64,
    },
    Unknown,
}

/// How far (cm) a curve is sure to keep to a chord.
#[derive(Clone, Copy)]
struct Height {
    /// What it bends by between the chord's ends: halving the stretch makes it less.
    bend: f64,
    /// What it is not known to any better than, however short the stretch.
    known_to: f64,
}

impl Height {
    fn whole(self) -> f64 {
        self.bend + self.known_to
    }
}

impl Bound {
    /// The accuracy (cm) the curve itself is given to.
    fn given_to(&self) -> f64 {
        match self {
            Self::Arcs { off, .. } => *off,
            _ => 0.0,
        }
    }

    fn of(frame: &ShapeFrame, curve: &Curve3D) -> Self {
        let flat = |w: [f64; 4]| {
            let o = frame.origin;
            let d = Vector3::new(w[0] - w[3] * o.x, w[1] - w[3] * o.y, w[2] - w[3] * o.z);
            [d.dot(frame.x) + w[3] * frame.shift, d.dot(frame.y), w[3]]
        };
        let spline = |c: &NurbsCurve3, off: f64| {
            let r = c.parameter_range();
            let mut stops: Vec<f64> = c
                .knots()
                .iter()
                .copied()
                .filter(|&k| k > r.start && k < r.end)
                .collect();
            stops.extend([r.start, r.end]);
            stops.sort_by(f64::total_cmp);
            stops.dedup();
            let nets: Vec<Vec<[f64; 3]>> = c
                .bezier_segments()
                .into_iter()
                .map(|net| net.into_iter().map(flat).collect())
                .collect();
            // A point of weight zero or less is outside no hull.
            let sound = nets.iter().all(|n| {
                !n.is_empty()
                    && n.iter()
                        .all(|q| q[2] > 0.0 && q[0].is_finite() && q[1].is_finite())
            });
            if nets.len() + 1 != stops.len() || !sound {
                return Self::Unknown;
            }
            Self::Arcs {
                stops,
                nets,
                period: c.period(),
                off,
            }
        };
        match curve {
            Curve3D::Line(_) | Curve3D::InfiniteLine(_) => Self::Straight,
            Curve3D::Arc(_)
            | Curve3D::Circle(_)
            | Curve3D::Ellipse(_)
            | Curve3D::EllipticalArc(_) => conic_of(frame, curve)
                .map_or(Self::Unknown, |[_, u, v]| Self::Conic(radii_of(u, v).0)),
            Curve3D::Polyline(c) => {
                let at: Vec<[f64; 3]> = c
                    .points()
                    .iter()
                    .map(|p| flat([p.x, p.y, p.z, 1.0]))
                    .collect();
                Self::Arcs {
                    stops: polyline_stops(c.points()),
                    nets: at.windows(2).map(<[_]>::to_vec).collect(),
                    period: None,
                    off: 0.0,
                }
            }
            Curve3D::Nurbs(c) => spline(c, 0.0),
            // It is kept within that distance of its approximation.
            Curve3D::Projected(c) => spline(c.approximation(), c.fitol()),
            _ => Self::Unknown,
        }
    }

    /// The control points of the arcs the curve follows from `a` to `b`, or `None` where it
    /// has none.
    fn arcs_over(&self, a: f64, b: f64) -> Option<Vec<Vec<[f64; 3]>>> {
        let Self::Arcs {
            stops,
            nets,
            period,
            ..
        } = self
        else {
            return None;
        };
        let (first, last) = (stops[0], stops[stops.len() - 1]);
        let hair = 1e-9 * (last - first);
        let mut out = Vec::new();
        let turns = match period {
            Some(p) if *p > 0.0 => (
                ((a - first + hair) / p).floor(),
                ((b - first - hair) / p).floor(),
            ),
            _ if a >= first - hair && b <= last + hair => (0.0, 0.0),
            _ => return None,
        };
        let mut turn = turns.0;
        while turn <= turns.1 {
            let by = turn * period.unwrap_or(0.0);
            let (a, b) = ((a - by).max(first), (b - by).min(last));
            let from = stops.partition_point(|&s| s <= a).saturating_sub(1);
            for k in from..nets.len() {
                let (s, e) = (stops[k], stops[k + 1]);
                if s >= b && b > a {
                    break;
                }
                let of = |t: f64| ((t - s) / (e - s)).clamp(0.0, 1.0);
                if e > s {
                    out.push(between(&nets[k], of(a), of(b)));
                }
                if s >= b {
                    break;
                }
            }
            turn += 1.0;
        }
        Some(out)
    }

    /// No less than the distance (cm) the curve from `a` to `b` gets to from the chord
    /// between its ends there. Its bend is no more than a little or `fine` above the least
    /// that is certain; once that is known to be over `enough`, any bend over that. `None`
    /// when nothing is certain.
    ///
    /// A curve known by an approximation bends as that does from its own chord, which halving
    /// always makes less, and lies as far again as the two chords are apart and the
    /// approximation is off.
    fn height(
        &self,
        (a, pa): (f64, (f64, f64)),
        (b, pb): (f64, (f64, f64)),
        fine: f64,
        enough: f64,
    ) -> Option<Height> {
        let exact = |bend: f64| Height {
            bend,
            known_to: 0.0,
        };
        let off = match self {
            Self::Straight => return Some(exact(0.0)),
            // An ellipse is a circle drawn out: so is the sagitta.
            Self::Conic(far) => {
                let half = (0.5 * (b - a).abs()).min(std::f64::consts::PI);
                return Some(exact(2.0 * far * (0.5 * half).sin().powi(2)));
            }
            Self::Unknown => return None,
            Self::Arcs { off, .. } => *off,
        };
        let nets = self.arcs_over(a, b)?;
        let (pa, pb, apart) = if off > 0.0 {
            let on = |q: &[f64; 3]| (q[0] / q[2], q[1] / q[2]);
            let (qa, qb) = (on(nets.first()?.first()?), on(nets.last()?.last()?));
            let away = |p: (f64, f64), q: (f64, f64)| (p.0 - q.0).hypot(p.1 - q.1);
            (qa, qb, away(pa, qa).max(away(pb, qb)))
        } else {
            (pa, pb, 0.0)
        };
        let (dx, dy) = (pb.0 - pa.0, pb.1 - pa.1);
        let len2 = dx * dx + dy * dy;
        let away = |q: &[f64; 3]| {
            let (x, y) = (q[0] / q[2] - pa.0, q[1] / q[2] - pa.1);
            let t = if len2 > 0.0 {
                ((x * dx + y * dy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (x - t * dx).hypot(y - t * dy)
        };
        let mut left: Vec<(Vec<[f64; 3]>, u32)> = nets.into_iter().map(|n| (n, 0)).collect();
        // The farthest the curve is known to get, and the farthest it may.
        let mut known = left
            .iter()
            .flat_map(|(n, _)| [away(&n[0]), away(&n[n.len() - 1])])
            .fold(0.0, f64::max);
        let mut most = 0.0_f64;
        let mut work = 0;
        while let Some((net, halved)) = left.pop() {
            if known > enough {
                most = known;
                break;
            }
            let far = net.iter().map(away).fold(0.0, f64::max);
            let done = halved >= MOST_HALVINGS || work >= MOST_WORK_ON_A_CHORD;
            if far <= fine.max(1.05 * known) || done {
                most = most.max(far);
                continue;
            }
            count_work();
            work += 1;
            let (one, two) = halves(&net);
            known = known.max(away(&two[0]));
            left.push((one, halved + 1));
            left.push((two, halved + 1));
        }
        Some(Height {
            bend: most,
            known_to: apart + off,
        })
    }

    /// Whether two curves are one by their control points, run the same way or not.
    fn is(&self, other: &Self) -> bool {
        let (
            Self::Arcs {
                stops: a,
                nets: p,
                off: o1,
                ..
            },
            Self::Arcs {
                stops: b,
                nets: q,
                off: o2,
                ..
            },
        ) = (self, other)
        else {
            return false;
        };
        let near = |p: &[f64; 3], q: &[f64; 3]| {
            (p[2] - q[2]).abs() <= 1e-9 * p[2]
                && (p[0] / p[2] - q[0] / q[2]).hypot(p[1] / p[2] - q[1] / q[2]) <= 0.5 * SAME
        };
        let one = |p: &mut dyn Iterator<Item = &[f64; 3]>,
                   q: &mut dyn Iterator<Item = &[f64; 3]>| {
            p.zip(q).all(|(p, q)| near(p, q))
        };
        // Weights to one scale, and the curves between the same parameters or not.
        p.len() == q.len()
            && a.len() == b.len()
            && o1 + o2 <= 0.5 * SAME
            && p.iter().zip(q).all(|(p, q)| p.len() == q.len())
            && (one(&mut p.iter().flatten(), &mut q.iter().flatten())
                || one(
                    &mut p.iter().flatten(),
                    &mut q.iter().rev().flat_map(|n| n.iter().rev()),
                ))
    }
}

/// The accumulated chord lengths a polyline's parameter runs through.
fn polyline_stops(points: &[Point3]) -> Vec<f64> {
    let mut at = 0.0;
    std::iter::once(0.0)
        .chain(points.windows(2).map(|w| {
            at += w[0].distance_to(w[1]);
            at
        }))
        .collect()
}

/// The control points of both halves of a polynomial arc.
fn halves(net: &[[f64; 3]]) -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
    parted(net, 0.5)
}

/// The control points of a polynomial arc's parts before and after `t`.
fn parted(net: &[[f64; 3]], t: f64) -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
    let mut c = net.to_vec();
    let mut before = Vec::with_capacity(c.len());
    for n in (1..=c.len()).rev() {
        before.push(c[0]);
        for i in 1..n {
            for x in 0..3 {
                c[i - 1][x] += (c[i][x] - c[i - 1][x]) * t;
            }
        }
    }
    (before, c)
}

/// The control points of a polynomial arc's part from `s` to `t`.
fn between(net: &[[f64; 3]], s: f64, t: f64) -> Vec<[f64; 3]> {
    let head = if t < 1.0 {
        parted(net, t).0
    } else {
        net.to_vec()
    };
    if s > 0.0 && t > 0.0 {
        parted(&head, (s / t).min(1.0)).1
    } else {
        head
    }
}

/// A circle's or ellipse's projection `c + u cos t + v sin t`.
fn conic_of(frame: &ShapeFrame, curve: &Curve3D) -> Option<[(f64, f64); 3]> {
    let round = |c: Point3, x: Vector3, n: Vector3, r: f64| (c, x * r, n.cross(x) * r);
    let (c, a, b) = match curve {
        Curve3D::Circle(k) => round(k.center(), k.reference_vector(), k.normal(), k.radius()),
        Curve3D::Arc(k) => round(k.center(), k.reference_vector(), k.normal(), k.radius()),
        Curve3D::Ellipse(k) => (
            k.center(),
            k.major_axis() * k.major_radius(),
            k.minor_axis() * k.minor_radius(),
        ),
        Curve3D::EllipticalArc(k) => (
            k.center(),
            k.major_axis() * k.major_radius(),
            k.minor_axis() * k.minor_radius(),
        ),
        _ => return None,
    };
    let flat = |v: Vector3| (v.dot(frame.x), v.dot(frame.y));
    Some([frame.project(c), flat(a), flat(b)])
}

/// The edge's projection, or `None` for an edge that projects to a point or cannot be evaluated.
pub(super) fn project_edge(frame: &ShapeFrame, curve: &Curve3D, lo: f64, hi: f64) -> Option<Piece> {
    project_curve(frame, curve, lo, hi).map(|(piece, _)| piece)
}

/// The edge's projection and for every chord of its samples a distance (cm) the curve is sure
/// not to leave it by: infinite where nothing is sure.
fn project_curve(
    frame: &ShapeFrame,
    curve: &Curve3D,
    lo: f64,
    hi: f64,
) -> Option<(Piece, Vec<f64>)> {
    let bound = Bound::of(frame, curve);
    // A straight edge needs its ends.
    let steps = match curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => 1,
        _ => CURVE_SAMPLES,
    };
    let pts = edge_points(curve, lo, hi, steps)?;
    let samples: Vec<_> = pts.iter().map(|&p| frame.project(p)).collect();
    let extent = samples
        .iter()
        .map(|&(x, y)| (x - samples[0].0).hypot(y - samples[0].1))
        .fold(0.0, f64::max);
    if extent <= SAME
        && bound
            .height(
                (lo, samples[0]),
                (hi, samples[0]),
                0.1 * SAME,
                f64::INFINITY,
            )
            .is_none_or(|h| h.bend <= 2.0 * SAME)
    {
        return None;
    }
    // Of `n` equal steps.
    let even = |n: usize| {
        let (a, b) = ((lo, samples[0]), (lo + (hi - lo) / n as f64, samples[0]));
        let height = match bound {
            Bound::Conic(_) => bound.height(a, b, 0.0, f64::INFINITY),
            _ => None,
        };
        vec![height.map_or(f64::INFINITY, Height::whole); n]
    };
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
            let ends = vec![samples[0], samples[samples.len() - 1]];
            return Some((Piece::Polyline(ends), vec![0.0]));
        }
        Curve3D::Polyline(c) => {
            let stops = polyline_stops(c.points());
            let inner = stops
                .iter()
                .zip(c.points())
                .filter(|(t, _)| **t > lo && **t < hi);
            let mut points = vec![samples[0]];
            points.extend(inner.map(|(_, p)| frame.project(*p)));
            points.push(samples[samples.len() - 1]);
            let chords = points.len() - 1;
            return Some((Piece::Polyline(points), vec![0.0; chords]));
        }
        Curve3D::Arc(a) => circular(a.center(), a.normal(), a.radius(), false),
        // A whole circle ends where it starts.
        Curve3D::Circle(c) => circular(c.center(), c.normal(), c.radius(), true),
        _ => None,
    };
    if let Some(arc) = arc {
        return Some((arc, even(CURVE_SAMPLES)));
    }
    // A circle seen at a slant and an ellipse project to an ellipse.
    if matches!(
        curve,
        Curve3D::Arc(_) | Curve3D::Circle(_) | Curve3D::Ellipse(_) | Curve3D::EllipticalArc(_)
    ) {
        if let Some(points) = ellipse_samples(frame, curve, lo, hi) {
            let heights = even(points.len() - 1);
            return Some((Piece::Spline(points), heights));
        }
        // seen edge on, it runs straight to where it turns back and on to its end
        if let Some(points) = edge_on_turns(frame, curve, lo, hi) {
            let chords = points.len() - 1;
            return Some((Piece::Polyline(points), vec![SAME; chords]));
        }
    }
    // A free-form curve is sampled where it bends.
    if matches!(curve, Curve3D::Nurbs(_) | Curve3D::Projected(_))
        && let Some((points, heights)) = adaptive_samples(frame, curve, &bound, lo, hi)
    {
        return Some((Piece::Spline(points), heights));
    }
    Some((Piece::Polyline(samples), vec![f64::INFINITY; CURVE_SAMPLES]))
}

/// The most times an interval is halved.
const MOST_HALVINGS: u32 = 20;
/// The most halvings of a whole curve's stretches together: many times what any bend takes, so
/// that none can have them all halved to the last.
const MOST_WORK: usize = 1 << 16;
/// The same for what a curve keeps to one chord.
const MOST_WORK_ON_A_CHORD: usize = 1 << 10;
/// The narrowest parameter interval that is halved.
const NARROWEST: f64 = 1e-9;
/// Where, besides its middle, an interval is checked against its chord.
const CHECK_AT: f64 = 0.689_736_281_928_7;
/// How many tolerances from its chord a curve may get between the places it is checked at.
const BETWEEN: f64 = 2.0;

/// The in-plane samples of a curve from `lo` to `hi`, as a free-form curve is sampled: an
/// interval is halved, at most twenty times over, until the curve at its middle and at
/// 0.31 and 0.69 of the way along lies within the tolerance of its chord, and is sure to bend
/// no more than [`BETWEEN`] tolerances from it anywhere else: a bend can be narrower than what
/// lies between those places. With them goes the distance it is sure to keep to each chord.
#[allow(clippy::type_complexity)]
fn adaptive_samples(
    frame: &ShapeFrame,
    curve: &Curve3D,
    bound: &Bound,
    lo: f64,
    hi: f64,
) -> Option<(Vec<(f64, f64)>, Vec<f64>)> {
    struct Sampler<'a> {
        at: &'a dyn Fn(f64) -> Option<(f64, f64)>,
        bound: &'a Bound,
        out: Vec<(f64, f64)>,
        heights: Vec<f64>,
        work: usize,
    }
    impl Sampler<'_> {
        fn halve(
            &mut self,
            (a, pa): (f64, (f64, f64)),
            (b, pb): (f64, (f64, f64)),
            depth: u32,
        ) -> Option<()> {
            let height = |enough: f64| {
                let fine = 0.05 * ELLIPSE_TOLERANCE;
                self.bound.height((a, pa), (b, pb), fine, enough)
            };
            if depth > MOST_HALVINGS || b - a < NARROWEST || self.work >= MOST_WORK {
                let height = height(f64::INFINITY);
                self.heights
                    .push(height.map_or(f64::INFINITY, Height::whole));
                return Some(());
            }
            let off = |q: (f64, f64), t: f64| {
                let chord = (pa.0 + (pb.0 - pa.0) * t, pa.1 + (pb.1 - pa.1) * t);
                (q.0 - chord.0).hypot(q.1 - chord.1)
            };
            count_work();
            let m = (a + b) * 0.5;
            let pm = (self.at)(m)?;
            let flat = off(pm, 0.5) < ELLIPSE_TOLERANCE
                && off((self.at)(a + (b - a) * (1.0 - CHECK_AT))?, 1.0 - CHECK_AT)
                    < ELLIPSE_TOLERANCE
                && off((self.at)(a + (b - a) * CHECK_AT)?, CHECK_AT) < ELLIPSE_TOLERANCE;
            let most = BETWEEN * ELLIPSE_TOLERANCE;
            let height = if flat { height(most) } else { None };
            if flat && height.is_none_or(|h| h.bend <= most) {
                self.heights
                    .push(height.map_or(f64::INFINITY, Height::whole));
            } else {
                self.work += 1;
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
        bound,
        out: vec![pa],
        heights: Vec::new(),
        work: 0,
    };
    sampler.halve((lo, pa), (hi, pb), 1)?;
    sampler.out.push(pb);
    Some((sampler.out, sampler.heights))
}

/// An elliptical curve (`p(t) = c + u cos t + v sin t`) seen edge on, from `lo` to `hi`: its
/// start, the points where it turns back along its line, and its end.
fn edge_on_turns(frame: &ShapeFrame, curve: &Curve3D, lo: f64, hi: f64) -> Option<Vec<(f64, f64)>> {
    let at = |t: f64| curve.evaluate(t, 0).ok().map(|d| frame.project(d.point));
    let (a, b, c) = (
        at(0.0)?,
        at(std::f64::consts::FRAC_PI_2)?,
        at(std::f64::consts::PI)?,
    );
    let center = ((a.0 + c.0) / 2.0, (a.1 + c.1) / 2.0);
    let (u, v) = (
        (a.0 - center.0, a.1 - center.1),
        (b.0 - center.0, b.1 - center.1),
    );
    // the line it lies along, and where along it the curve is furthest either way
    let d = if u.0.hypot(u.1) >= v.0.hypot(v.1) {
        u
    } else {
        v
    };
    let (du, dv) = (u.0 * d.0 + u.1 * d.1, v.0 * d.0 + v.1 * d.1);
    let t0 = dv.atan2(du);
    let mut turns: Vec<f64> = (-4..=4)
        .map(|k| t0 + f64::from(k) * std::f64::consts::PI)
        .filter(|&t| t > lo && t < hi)
        .collect();
    turns.sort_by(f64::total_cmp);
    let mut points = vec![at(lo)?];
    for t in turns {
        let (sin, cos) = t.sin_cos();
        points.push((
            center.0 + u.0 * cos + v.0 * sin,
            center.1 + u.1 * cos + v.1 * sin,
        ));
    }
    points.push(at(hi)?);
    Some(points)
}

/// How far (cm) an ellipse's samples may stray from it.
const ELLIPSE_TOLERANCE: f64 = 0.001;
/// The most runs an ellipse is sampled into.
const ELLIPSE_MOST_RUNS: i32 = 1500;

/// The radii of `u cos t + v sin t`: the square roots of the extremes of its square.
fn radii_of(u: (f64, f64), v: (f64, f64)) -> (f64, f64) {
    let (uu, vv, uv) = (
        u.0 * u.0 + u.1 * u.1,
        v.0 * v.0 + v.1 * v.1,
        u.0 * v.0 + u.1 * v.1,
    );
    let spread = ((uu - vv) * (uu - vv) + 4.0 * uv * uv).sqrt();
    (
        ((uu + vv + spread) / 2.0).sqrt(),
        ((uu + vv - spread) / 2.0).max(0.0).sqrt(),
    )
}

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
    let (major, minor) = radii_of(u, v);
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
/// With it the part of the region the exact face is sure to cover: what its curved edges may
/// take from it between two samples is left out.
fn face_region(frame: &ShapeFrame, body: &BRepBody, face: FaceId) -> Option<(Paths, Paths)> {
    let topo = body.topology();
    let f = body.face(face)?;
    let mut loops: Paths = Vec::new();
    let mut strips: Paths = Vec::new();
    let mut sound = true;
    for &lp in &f.loops {
        let mut ring: Path = Vec::new();
        for &co in topo.loop_coedges(lp) {
            let coedge = topo.coedge(co)?;
            let edge = topo.edge(coedge.edge)?;
            let Some(curve) = &edge.curve else {
                continue;
            };
            let r = edge.range.unwrap_or_else(|| curve.parameter_range());
            let mut pts = match project_curve(frame, curve, r.start, r.end) {
                Some((piece, heights)) => {
                    sound &= heights.iter().all(|h| h.is_finite());
                    if sound && heights.iter().any(|&h| h > 0.0) {
                        strips.extend(strips_along(piece.samples(), &heights));
                    }
                    piece.samples().to_vec()
                }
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
    let less = |strips: &Paths| {
        let mut clip = Clipper::new(0);
        clip.add_paths(&loops, PolyType::Subject, true).ok()?;
        if !strips.is_empty() {
            clip.add_paths(strips, PolyType::Clip, true).ok()?;
        }
        clip.execute(
            ClipType::Difference,
            PolyFillType::EvenOdd,
            PolyFillType::NonZero,
        )
        .ok()
        .flatten()
    };
    let whole = less(&Paths::new())?;
    let sure = if !sound {
        Paths::new()
    } else if strips.is_empty() {
        whole.clone()
    } else {
        less(&strips).unwrap_or_default()
    };
    Some((whole, sure))
}

/// Strips that cover all points no farther from a chord of `p` than its height and a little
/// more, one for every stretch without a sharp turn.
fn strips_along(p: &[(f64, f64)], heights: &[f64]) -> Paths {
    let ahead: Vec<(f64, f64, f64)> = p
        .windows(2)
        .zip(heights)
        .filter_map(|(w, h)| {
            let (dx, dy) = (w[1].0 - w[0].0, w[1].1 - w[0].1);
            let l = dx.hypot(dy);
            (l > 0.0).then(|| (dx / l, dy / l, h + 2.0 * SAME))
        })
        .collect();
    let at: Vec<(f64, f64)> = p
        .iter()
        .enumerate()
        .filter(|&(k, q)| k == 0 || *q != p[k - 1])
        .map(|(_, q)| *q)
        .collect();
    let point =
        |x: f64, y: f64| IntPoint::new((x * SCALE).round() as i64, (y * SCALE).round() as i64);
    let mut out = Paths::new();
    let mut from = 0;
    for k in 0..ahead.len() {
        // The cosine of the turn at the chord's end.
        let on = ahead
            .get(k + 1)
            .is_some_and(|b| ahead[k].0 * b.0 + ahead[k].1 * b.1 > 0.5);
        if on {
            continue;
        }
        let (mut left, mut right) = (Vec::new(), Vec::new());
        for i in from..=k + 1 {
            let (a, b) = (ahead[i.max(from + 1) - 1], ahead[i.min(k)]);
            let wide = a.2.max(b.2);
            let (tx, ty) = (a.0 + b.0, a.1 + b.1);
            let l = tx.hypot(ty);
            let (tx, ty) = (tx / l, ty / l);
            // Out to where the sides along the two chords meet, and on past both ends.
            let side = wide / (tx * a.0 + ty * a.1);
            let past = if i == from {
                -wide
            } else if i == k + 1 {
                wide
            } else {
                0.0
            };
            let (x, y) = (at[i].0 + past * tx, at[i].1 + past * ty);
            left.push(point(x - side * ty, y + side * tx));
            right.push(point(x + side * ty, y - side * tx));
        }
        left.reverse();
        right.extend(left);
        out.push(right);
        from = k + 1;
    }
    out
}

/// The shadows of a face's triangles, each turned anticlockwise; those seen edge on are left
/// out.
fn mesh_shadow(frame: &ShapeFrame, mesh: &FaceMesh) -> Paths {
    let at = |i: u32| {
        let (x, y) = frame.project(mesh.positions[i as usize]);
        IntPoint::new((x * SCALE).round() as i64, (y * SCALE).round() as i64)
    };
    mesh.triangles
        .iter()
        .filter_map(|t| {
            let mut tri: Path = t.iter().map(|&i| at(i)).collect();
            let a = area(&tri);
            if a == 0.0 {
                return None;
            }
            if a < 0.0 {
                tri.reverse();
            }
            Some(tri)
        })
        .collect()
}

/// A box in the plane: least x and y, greatest x and y.
type Box2 = (f64, f64, f64, f64);

fn box_of(s: &[(f64, f64)]) -> Box2 {
    s.iter().fold(
        (
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        ),
        |(x0, y0, x1, y1), &(x, y)| (x0.min(x), y0.min(y), x1.max(x), y1.max(y)),
    )
}

fn apart(a: Box2, b: Box2, pad: f64) -> bool {
    a.0 > b.2 + pad || b.0 > a.2 + pad || a.1 > b.3 + pad || b.1 > a.3 + pad
}

/// The points where two pieces made of lines and arcs cross.
fn crossings(a: &Piece, b: &Piece) -> Vec<(f64, f64)> {
    let (sa, sb) = (a.samples(), b.samples());
    // Samples of an arc stop short of its farthest points: its circle's box does not.
    let bounds = |piece: &Piece| match piece {
        Piece::Arc { center, radius, .. } => (
            center.0 - radius,
            center.1 - radius,
            center.0 + radius,
            center.1 + radius,
        ),
        Piece::Polyline(s) | Piece::Spline(s) => box_of(s),
    };
    let (ba, bb) = (bounds(a), bounds(b));
    if apart(ba, bb, SAME) {
        return Vec::new();
    }
    let mut out = Vec::new();
    match (a, b) {
        (
            Piece::Arc {
                center: c1,
                radius: r1,
                ..
            },
            Piece::Arc {
                center: c2,
                radius: r2,
                ..
            },
        ) => {
            let (dx, dy) = (c2.0 - c1.0, c2.1 - c1.1);
            let d = dx.hypot(dy);
            // Two circles that are not one cross, however near their centres.
            if d > 0.0 && d <= r1 + r2 + SAME && d >= (r1 - r2).abs() - SAME {
                let along = ((r1 - r2) * (r1 + r2) + d * d) / (2.0 * d);
                let h = (r1 * r1 - along * along).max(0.0).sqrt();
                let (mx, my) = (c1.0 + along * dx / d, c1.1 + along * dy / d);
                for sign in [1.0, -1.0] {
                    out.push((mx - sign * h * dy / d, my + sign * h * dx / d));
                }
            }
        }
        (Piece::Arc { center, radius, .. }, other) | (other, Piece::Arc { center, radius, .. }) => {
            for w in other.samples().windows(2) {
                out.extend(circle_chord(*center, *radius, w[0], w[1]));
            }
        }
        _ => {
            for w in sa.windows(2) {
                for v in sb.windows(2) {
                    if let Some(p) = chord_chord(w[0], w[1], v[0], v[1]) {
                        out.push(p);
                    }
                }
            }
        }
    }
    out.retain(|&p| a.holds(p) && b.holds(p));
    out
}

/// Where a sampled curve crosses itself: the silhouette of a ring seen aslant does.
fn self_crossings(piece: &Piece) -> Vec<(f64, f64)> {
    let Piece::Spline(p) = piece else {
        return Vec::new();
    };
    let last = p.len() - 1;
    let closed = (p[0].0 - p[last].0).hypot(p[0].1 - p[last].1) <= SAME;
    let mut out = Vec::new();
    for i in 0..last {
        let (a, b) = (p[i], p[i + 1]);
        let (x0, x1) = (a.0.min(b.0), a.0.max(b.0));
        let (y0, y1) = (a.1.min(b.1), a.1.max(b.1));
        for j in i + 2..last {
            let (c, d) = (p[j], p[j + 1]);
            if (closed && i == 0 && j + 1 == last)
                || c.0.min(d.0) > x1
                || c.0.max(d.0) < x0
                || c.1.min(d.1) > y1
                || c.1.max(d.1) < y0
            {
                continue;
            }
            out.extend(chord_chord(a, b, c, d));
        }
    }
    out
}

/// Where the chord from `a` to `b` crosses the circle.
fn circle_chord(c: (f64, f64), r: f64, a: (f64, f64), b: (f64, f64)) -> Vec<(f64, f64)> {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let (fx, fy) = (a.0 - c.0, a.1 - c.1);
    let qa = dx * dx + dy * dy;
    if qa == 0.0 {
        return Vec::new();
    }
    let qb = 2.0 * (fx * dx + fy * dy);
    let qc = fx * fx + fy * fy - r * r;
    let disc = qb * qb - 4.0 * qa * qc;
    if disc < 0.0 {
        return Vec::new();
    }
    let root = disc.sqrt();
    [(-qb - root) / (2.0 * qa), (-qb + root) / (2.0 * qa)]
        .into_iter()
        .filter(|t| (0.0..=1.0).contains(t))
        .map(|t| (a.0 + t * dx, a.1 + t * dy))
        .collect()
}

/// Where the chord from `a` to `b` crosses the chord from `c` to `d`.
fn chord_chord(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> Option<(f64, f64)> {
    let (rx, ry) = (b.0 - a.0, b.1 - a.1);
    let (sx, sy) = (d.0 - c.0, d.1 - c.1);
    let den = rx * sy - ry * sx;
    if den == 0.0 {
        return None;
    }
    let t = ((c.0 - a.0) * sy - (c.1 - a.1) * sx) / den;
    let u = ((c.0 - a.0) * ry - (c.1 - a.1) * rx) / den;
    ((0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u)).then_some((a.0 + t * rx, a.1 + t * ry))
}

/// The curve a piece is the projection of, for finding the exact place of a point its samples
/// only come near.
struct Track<'a> {
    curve: Curve3D,
    lo: f64,
    hi: f64,
    /// The surface whose silhouette the curve follows, when it is one.
    fold: Option<&'a Surface>,
    /// The projection at close steps of the parameter, each with its parameter.
    places: Vec<(f64, (f64, f64))>,
    /// The box of each run of [`RUN`] steps, the curve's bulge past them included.
    runs: Vec<Box2>,
    /// How far (cm) the curve may lie from the one it stands for: a spline surface's
    /// silhouette is followed by straight steps.
    slack: f64,
    /// How far (cm) the curve is sure not to get from the chord of each step.
    bulges: Vec<f64>,
    bound: Bound,
    /// The same for the chords of the samples of the piece it belongs to.
    heights: Vec<f64>,
}

/// More than a curve nothing certain is known of bulges over step `k`, turning there as it does
/// between the steps beside it.
fn bulge_by_bend(places: &[(f64, (f64, f64))], k: usize) -> f64 {
    let last = places.len() - 1;
    let bend = |i: usize| {
        if i == 0 || i >= last {
            return 0.0;
        }
        let (a, b, c) = (places[i - 1].1, places[i].1, places[i + 1].1);
        (a.0 - 2.0 * b.0 + c.0).hypot(a.1 - 2.0 * b.1 + c.1)
    };
    0.5 * (bend(k) + bend(k + 1))
}

/// A curve as a candidate for the outline: its projection and the curve it is that of.
fn candidate<'a>(
    frame: &ShapeFrame,
    curve: &Curve3D,
    (lo, hi): (f64, f64),
    fold: Option<&'a Surface>,
) -> Option<(Piece, Track<'a>)> {
    let (piece, heights) = project_curve(frame, curve, lo, hi)?;
    let mut track = Track::new(frame, curve, lo, hi, fold)?;
    track.heights = heights;
    Some((piece, track))
}

/// Steps of a track boxed together.
const RUN: usize = 32;
/// Places a silhouette is checked at for how far it lies from the fold it follows.
const FOLD_CHECKS: usize = 64;

impl<'a> Track<'a> {
    fn new(
        frame: &ShapeFrame,
        curve: &Curve3D,
        lo: f64,
        hi: f64,
        fold: Option<&'a Surface>,
    ) -> Option<Self> {
        // A line needs its ends, a spline steps between every two knots.
        let stops = match curve {
            Curve3D::Line(_) | Curve3D::InfiniteLine(_) => vec![lo, hi],
            curve => even_samples(curve, Interval::new(lo, hi)),
        };
        let each = if stops.len() == 2 {
            1
        } else {
            (4 * CURVE_SAMPLES).div_ceil(stops.len() - 1)
        };
        let bound = Bound::of(frame, curve);
        // Steps no shorter than what the curve is known to tell nothing more apart.
        let at = |t: f64| curve.evaluate(t, 0).ok().map(|d| frame.project(d.point));
        let ends: Vec<(f64, f64)> = stops.iter().map(|&t| at(t)).collect::<Option<_>>()?;
        let length: f64 = ends
            .windows(2)
            .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
            .sum();
        let grain = (2.0 * bound.given_to()).max(4.0 * SAME);
        let each = each.min((length / grain / (stops.len() - 1) as f64).ceil().max(1.0) as usize);
        let mut params: Vec<f64> = stops
            .windows(2)
            .flat_map(|w| {
                let (a, b) = (w[0], w[1]);
                (0..each).map(move |k| a + (b - a) * k as f64 / each as f64)
            })
            .collect();
        params.push(hi);
        if let Curve3D::Polyline(c) = curve {
            params = vec![lo, hi];
            let inner = polyline_stops(c.points());
            params.extend(inner.into_iter().filter(|t| *t > lo && *t < hi));
            params.sort_by(f64::total_cmp);
        }
        let mut places = params
            .into_iter()
            .map(|t| Some((t, at(t)?)))
            .collect::<Option<Vec<_>>>()?;
        // No step hides a bend.
        let step = |a, b| bound.height(a, b, 0.25 * ELLIPSE_TOLERANCE, ELLIPSE_TOLERANCE);
        if matches!(bound, Bound::Arcs { .. }) {
            let mut fine = vec![places[0]];
            let mut work = 0;
            for w in places.windows(2) {
                let mut left = vec![(w[1], 0)];
                while let Some((b, halved)) = left.pop() {
                    let a = fine[fine.len() - 1];
                    let mid = 0.5 * (a.0 + b.0);
                    if halved < MOST_HALVINGS
                        && work < MOST_WORK
                        && mid > a.0
                        && mid < b.0
                        && step(a, b).is_some_and(|h| h.bend > ELLIPSE_TOLERANCE)
                    {
                        count_work();
                        work += 1;
                        left.push((b, halved + 1));
                        left.push(((mid, at(mid)?), halved + 1));
                    } else {
                        fine.push(b);
                    }
                }
            }
            places = fine;
        }
        let bulges = (0..places.len() - 1)
            .map(|k| {
                let fine = 0.25 * ELLIPSE_TOLERANCE;
                bound
                    .height(places[k], places[k + 1], fine, f64::INFINITY)
                    .map_or_else(|| bulge_by_bend(&places, k), Height::whole)
            })
            .collect();
        let mut track = Self {
            curve: curve.clone(),
            lo,
            hi,
            fold,
            places,
            runs: Vec::new(),
            slack: 10.0 * SAME,
            bulges,
            bound,
            heights: Vec::new(),
        };
        let steps = track.places.len() - 1;
        track.runs = (0..steps.div_ceil(RUN))
            .map(|r| {
                let of = |k: usize| track.step_box(k);
                (r * RUN..((r + 1) * RUN).min(steps))
                    .map(of)
                    .reduce(|a, b| (a.0.min(b.0), a.1.min(b.1), a.2.max(b.2), a.3.max(b.3)))
                    .unwrap_or((0.0, 0.0, 0.0, 0.0))
            })
            .collect();
        if let Some(surface @ Surface::Nurbs(_)) = fold {
            let reach = track.fold_reach();
            let off = (0..FOLD_CHECKS).filter_map(|k| {
                // Nowhere in step with the silhouette's own steps.
                let t = (k as f64 + 0.5 * (k as f64 * 0.618).fract()) / FOLD_CHECKS as f64;
                let p = track.curve.evaluate(lo + (hi - lo) * t, 0).ok()?.point;
                Some(p.distance_to(onto_fold(surface, frame.normal, p, reach)?))
            });
            track.slack = off.fold(track.slack, |most, d| most.max(2.0 * d));
        }
        Some(track)
    }

    /// The farthest (cm) a silhouette's own curve may lie from the samples it is followed
    /// through: less than one of its steps.
    fn fold_reach(&self) -> f64 {
        let b = self
            .runs
            .iter()
            .copied()
            .reduce(|a, b| (a.0.min(b.0), a.1.min(b.1), a.2.max(b.2), a.3.max(b.3)))
            .unwrap_or((0.0, 0.0, 0.0, 0.0));
        (b.2 - b.0).hypot(b.3 - b.1) / 32.0
    }

    /// The box of the curve over step `k`: the chord's, wider by as much as it can bulge.
    fn step_box(&self, k: usize) -> Box2 {
        let bulge = self.bulges[k] + 1e-9;
        let b = box_of(&[self.places[k].1, self.places[k + 1].1]);
        (b.0 - bulge, b.1 - bulge, b.2 + bulge, b.3 + bulge)
    }

    /// The projection at a parameter and its rate.
    fn at(&self, frame: &ShapeFrame, t: f64) -> Option<((f64, f64), (f64, f64))> {
        let d = self.curve.evaluate(t, 1).ok()?;
        Some((
            frame.project(d.point),
            (d.d1.dot(frame.x), d.d1.dot(frame.y)),
        ))
    }

    /// Whether all of the curve lies on another, as well as the two are known: points of it
    /// do, and between them it bends no more than that.
    fn lies_on(&self, other: &Track<'_>, frame: &ShapeFrame) -> bool {
        let agree = self.agreement(other);
        let fine = agree.max(10.0 * SAME);
        let on = |q: (f64, f64)| {
            other
                .nearest(frame, q)
                .is_some_and(|(p, _)| (p.0 - q.0).hypot(p.1 - q.1) <= agree)
        };
        let (first, last) = (self.places[0], self.places[self.places.len() - 1]);
        // Nothing is certain between two places of a curve without a bound: all are asked for.
        if matches!(self.bound, Bound::Unknown) {
            return self.places.iter().all(|p| on(p.1));
        }
        if !(on(first.1) && on(last.1)) {
            return false;
        }
        let mut work = 0;
        let mut left = vec![(first, last, 0)];
        while let Some((a, b, halved)) = left.pop() {
            let height = self.bound.height(a, b, 0.5 * fine, fine);
            if halved > 0 && height.is_some_and(|h| h.bend <= fine) {
                continue;
            }
            // A jump, or more bends than there is work for: not shown to be one.
            if height.is_none() || halved >= 2 * MOST_HALVINGS || work >= MOST_WORK {
                return false;
            }
            work += 1;
            let mid = 0.5 * (a.0 + b.0);
            match self.at(frame, mid) {
                Some((p, _)) if on(p) => {
                    left.push((a, (mid, p), halved + 1));
                    left.push(((mid, p), b, halved + 1));
                }
                _ => return false,
            }
        }
        true
    }

    /// How near (cm) two curves come that are one: a curve given to some accuracy is known no
    /// better than that.
    fn agreement(&self, other: &Track<'_>) -> f64 {
        SAME + self.bound.given_to() + other.bound.given_to()
    }

    /// Whether the curve passes through a point.
    fn passes(&self, frame: &ShapeFrame, q: (f64, f64)) -> bool {
        let here = (q.0, q.1, q.0, q.1);
        if self.runs.iter().all(|r| apart(*r, here, 2.0 * self.slack)) {
            return false;
        }
        self.nearest(frame, q)
            .is_some_and(|(p, _)| (p.0 - q.0).hypot(p.1 - q.1) <= self.slack)
    }

    /// Where a circle's or ellipse's projection crosses the line from `p` to `q`: the two
    /// roots of a quadratic, however slight the angle.
    fn line_crossings(
        &self,
        frame: &ShapeFrame,
        p: (f64, f64),
        q: (f64, f64),
    ) -> Option<Vec<(f64, f64)>> {
        let [c, u, v] = conic_of(frame, &self.curve)?;
        let l = (q.0 - p.0).hypot(q.1 - p.1);
        let d = ((q.0 - p.0) / l, (q.1 - p.1) / l);
        // Across the line: a cos t + b sin t = h.
        let across = |w: (f64, f64)| w.1 * d.0 - w.0 * d.1;
        let (a, b) = (across(u), across(v));
        let h = across((p.0 - c.0, p.1 - c.1));
        let reach = a.hypot(b);
        let left = (reach - h) * (reach + h);
        if l <= SAME || reach == 0.0 || left < 0.0 {
            return Some(Vec::new());
        }
        let (top, half) = (b.atan2(a), left.sqrt().atan2(h));
        let turns = [top - half, top + half];
        Some(
            turns
                .into_iter()
                .filter_map(|t| {
                    // Within the arc, whichever turn it is given on.
                    let slack = SAME / u.0.hypot(u.1).max(v.0.hypot(v.1));
                    let t = self.lo - slack + (t - self.lo + slack).rem_euclid(TAU);
                    if t > self.hi + slack {
                        return None;
                    }
                    let (sin, cos) = t.sin_cos();
                    let o = (c.0 + u.0 * cos + v.0 * sin, c.1 + u.1 * cos + v.1 * sin);
                    let s = (o.0 - p.0) * d.0 + (o.1 - p.1) * d.1;
                    (s >= -SAME && s <= l + SAME).then_some(o)
                })
                .collect(),
        )
    }

    /// Whether another curve that is not this one passes just beside `q` on the side
    /// `toward` points to.
    fn beside(&self, frame: &ShapeFrame, q: (f64, f64), toward: (f64, f64)) -> bool {
        let here = (q.0, q.1, q.0, q.1);
        if self.runs.iter().all(|r| apart(*r, here, SAME)) {
            return false;
        }
        self.nearest(frame, q).is_some_and(|(p, _)| {
            let w = (p.0 - q.0, p.1 - q.1);
            w.0.hypot(w.1) <= SAME && w.0 * toward.0 + w.1 * toward.1 > 0.01 * SAME
        })
    }

    /// The points where the projections of two curves cross, on the curves themselves: a
    /// circle or ellipse and a line by the quadratic they make; of any others, two crossings
    /// within one step of both are told apart from either end of the step. Where the curves
    /// run along one another there are none.
    fn crossings(&self, other: &Track<'_>, frame: &ShapeFrame) -> Vec<(f64, f64)> {
        let line = |t: &Track<'_>| {
            matches!(t.curve, Curve3D::Line(_) | Curve3D::InfiniteLine(_))
                .then(|| (t.places[0].1, t.places[t.places.len() - 1].1))
        };
        for (a, b) in [(self, other), (other, self)] {
            if let Some((p, q)) = line(b)
                && let Some(found) = a.line_crossings(frame, p, q)
            {
                return found;
            }
        }
        let mut out: Vec<(f64, f64)> = Vec::new();
        let mut work = 0;
        let steps =
            |track: &Track<'_>, r: usize| r * RUN..((r + 1) * RUN).min(track.places.len() - 1);
        for (i, a) in self.runs.iter().enumerate() {
            for (j, b) in other.runs.iter().enumerate() {
                if apart(*a, *b, SAME) {
                    continue;
                }
                for k in steps(self, i) {
                    let a = self.step_box(k);
                    if apart(a, *b, SAME) {
                        continue;
                    }
                    for l in steps(other, j) {
                        if apart(a, other.step_box(l), SAME) {
                            continue;
                        }
                        // That many places near one another: they run along one another.
                        work += 1;
                        if work > MOST_WORK {
                            return out;
                        }
                        for (f, g) in [(0.0, 0.0), (0.0, 1.0), (1.0, 0.0), (1.0, 1.0), (0.5, 0.5)] {
                            if let Some(q) = self.meet(other, frame, (k, f), (l, g))
                                && !out.iter().any(|o| (o.0 - q.0).hypot(o.1 - q.1) <= 1e-9)
                            {
                                out.push(q);
                            }
                        }
                    }
                }
            }
        }
        out
    }

    /// The crossing Newton's method finds from a fraction of the way along a step of each.
    fn meet(
        &self,
        other: &Track<'_>,
        frame: &ShapeFrame,
        (k, f): (usize, f64),
        (l, g): (usize, f64),
    ) -> Option<(f64, f64)> {
        count_work();
        let span = |track: &Track<'_>, k: usize| (track.places[k].0, track.places[k + 1].0);
        let ((a0, a1), (b0, b1)) = (span(self, k), span(other, l));
        let (mut s, mut t) = (a0 + (a1 - a0) * f, b0 + (b1 - b0) * g);
        for _ in 0..40 {
            let ((p, u), (q, v)) = (self.at(frame, s)?, other.at(frame, t)?);
            let (dx, dy) = (q.0 - p.0, q.1 - p.1);
            let det = v.0 * u.1 - u.0 * v.1;
            if det.abs() <= 1e-13 * u.0.hypot(u.1) * v.0.hypot(v.1) {
                return None;
            }
            let (ds, dt) = ((v.0 * dy - v.1 * dx) / det, (u.0 * dy - u.1 * dx) / det);
            // Not beyond the steps beside these.
            let hold = |x: f64, a: f64, b: f64, lo: f64, hi: f64| {
                x.clamp((2.0 * a - b).max(lo), (2.0 * b - a).min(hi))
            };
            let (ns, nt) = (
                hold(s + ds, a0, a1, self.lo, self.hi),
                hold(t + dt, b0, b1, other.lo, other.hi),
            );
            let still = (ns - s).abs() <= 1e-14 * (1.0 + s.abs())
                && (nt - t).abs() <= 1e-14 * (1.0 + t.abs());
            (s, t) = (ns, nt);
            if still {
                break;
            }
        }
        let ((p, u), (q, v)) = (self.at(frame, s)?, other.at(frame, t)?);
        if (p.0 - q.0).hypot(p.1 - q.1) > 1e-8 {
            return None;
        }
        // It has to have arrived, unless it is on its way past an end of either curve.
        let (dx, dy) = (q.0 - p.0, q.1 - p.1);
        let det = v.0 * u.1 - u.0 * v.1;
        if det != 0.0 {
            let (ds, dt) = ((v.0 * dy - v.1 * dx) / det, (u.0 * dy - u.1 * dx) / det);
            let inside = (self.lo..=self.hi).contains(&(s + ds))
                && (other.lo..=other.hi).contains(&(t + dt));
            if inside && (ds * u.0.hypot(u.1)).abs().max((dt * v.0.hypot(v.1)).abs()) > SAME {
                return None;
            }
        }
        let sine = (v.0 * u.1 - u.0 * v.1).abs() / (u.0.hypot(u.1) * v.0.hypot(v.1));
        if sine <= 1e-5 {
            // All but parallel: no crossing where they stay one curve on both sides.
            let one = [2.0 * a0 - a1, 2.0 * a1 - a0].into_iter().all(|s| {
                let s = s.clamp(self.lo, self.hi);
                self.at(frame, s)
                    .and_then(|(p, _)| Some((p, other.nearest(frame, p)?.0)))
                    .is_some_and(|(p, q)| (p.0 - q.0).hypot(p.1 - q.1) <= 1e-3 * SAME)
            });
            if one {
                return None;
            }
        }
        Some(p)
    }

    /// The exact point of the projection nearest `q`, and the direction across it there.
    fn nearest(&self, frame: &ShapeFrame, q: (f64, f64)) -> Option<((f64, f64), (f64, f64))> {
        count_work();
        let at = |t: f64| {
            self.curve
                .evaluate(t, 0)
                .ok()
                .map(|d| frame.project(d.point))
        };
        let off = |t: f64| at(t).map_or(f64::INFINITY, |p| (p.0 - q.0).hypot(p.1 - q.1));
        let away = |k: usize| {
            let p = self.places[k].1;
            (p.0 - q.0).hypot(p.1 - q.1)
        };
        let last = self.places.len() - 1;
        let k = (0..=last).min_by(|&a, &b| away(a).total_cmp(&away(b)))?;
        let (mut a, mut b) = (
            self.places[k.saturating_sub(1)].0,
            self.places[(k + 1).min(last)].0,
        );
        let step = b - a;
        for _ in 0..60 {
            let (c, d) = (a + (b - a) * 0.382, a + (b - a) * 0.618);
            if off(c) < off(d) {
                b = d;
            } else {
                a = c;
            }
        }
        let t = 0.5 * (a + b);
        let h = 1e-3 * step;
        let (p, r) = (at((t - h).max(self.lo))?, at((t + h).min(self.hi))?);
        let l = (r.0 - p.0).hypot(r.1 - p.1);
        (l > 0.0).then_some(())?;
        let mut point = self.curve.evaluate(t, 0).ok()?.point;
        if let Some(surface) = self.fold {
            point = onto_fold(surface, frame.normal, point, self.fold_reach()).unwrap_or(point);
        }
        Some((frame.project(point), (-(r.1 - p.1) / l, (r.0 - p.0) / l)))
    }
}

/// Whether two sampled curves are one, sampled from different points or the other way round.
fn same_course(frame: &ShapeFrame, a: &(Piece, Track<'_>), b: &(Piece, Track<'_>)) -> bool {
    let (Piece::Spline(p), Piece::Spline(q)) = (&a.0, &b.0) else {
        return false;
    };
    let near = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) <= SAME;
    let ends = |s: &[(f64, f64)]| (s[0], s[s.len() - 1]);
    let ((p0, p1), (q0, q1)) = (ends(p), ends(q));
    if !((near(p0, p1) && near(q0, q1))
        || (near(p0, q0) && near(p1, q1))
        || (near(p0, q1) && near(p1, q0)))
    {
        return false;
    }
    let agree = a.1.agreement(&b.1);
    let on = |s: &[(f64, f64)], track: &Track<'_>| {
        s.iter().step_by((s.len() / 16).max(1)).all(|&c| {
            track
                .nearest(frame, c)
                .is_some_and(|(p, _)| (p.0 - c.0).hypot(p.1 - c.1) <= agree)
        })
    };
    if !(on(p, &b.1) && on(q, &a.1)) {
        return false;
    }
    // Two conics with as many points in common are one, and so are curves with the same
    // control points. Any others may part between those places.
    let conics = matches!((&a.1.bound, &b.1.bound), (Bound::Conic(_), Bound::Conic(_)));
    conics || a.1.bound.is(&b.1.bound) || (a.1.lies_on(&b.1, frame) && b.1.lies_on(&a.1, frame))
}

/// The point of a surface near `p` where its normal is at right angles to the view: a
/// silhouette followed through samples only comes near it. `None` when it is farther than
/// `reach`.
fn onto_fold(surface: &Surface, view: Vector3, p: Point3, reach: f64) -> Option<Point3> {
    let mut uv = match surface {
        Surface::Nurbs(s) => s.closest_parameters(p),
        s => s.parameter_at_point(p).ok()?,
    };
    let lean = |uv: Point2| surface.normal_at_parameter(uv).ok().map(|n| n.dot(view));
    for _ in 0..20 {
        let d = surface.evaluate(uv, 1).ok()?;
        let (lu, lv) = (d.du.length(), d.dv.length());
        let (hu, hv) = (1e-6 / lu.max(1e-12), 1e-6 / lv.max(1e-12));
        let g = lean(uv)?;
        // How the lean changes per unit of length along each parameter.
        let gu = (lean(Point2::new(uv.x + hu, uv.y))? - lean(Point2::new(uv.x - hu, uv.y))?)
            / (2.0 * hu * lu);
        let gv = (lean(Point2::new(uv.x, uv.y + hv))? - lean(Point2::new(uv.x, uv.y - hv))?)
            / (2.0 * hv * lv);
        let slope = gu * gu + gv * gv;
        if slope < 1e-12 {
            return None;
        }
        uv = Point2::new(uv.x - g * gu / slope / lu, uv.y - g * gv / slope / lv);
        if g.abs() < 1e-12 {
            break;
        }
    }
    let q = surface.point_at(uv).ok()?;
    (q.distance_to(p) < reach).then_some(q)
}

/// The part of the plane the body is sure to cover, its boundary's edges sorted into rows, for
/// telling what is hidden.
struct Cover {
    /// Grid units: the low side of the rows and the height of one.
    low: f64,
    height: f64,
    edges: Vec<[f64; 4]>,
    /// The edges that reach into each row.
    rows: Vec<Vec<u32>>,
}

impl Cover {
    fn new(region: &Paths) -> Self {
        let edges: Vec<[f64; 4]> = region
            .iter()
            .flat_map(|ring| {
                (0..ring.len()).map(|k| {
                    let (a, b) = (&ring[k], &ring[(k + 1) % ring.len()]);
                    [a.x as f64, a.y as f64, b.x as f64, b.y as f64]
                })
            })
            .collect();
        let (low, high) = edges.iter().fold((f64::MAX, f64::MIN), |(low, high), e| {
            (low.min(e[1]).min(e[3]), high.max(e[1]).max(e[3]))
        });
        let rows = ((edges.len() as f64).sqrt().ceil() as usize).clamp(1, 1024);
        let mut cover = Self {
            low,
            height: ((high - low) / rows as f64).max(1.0),
            edges,
            rows: vec![Vec::new(); rows],
        };
        for (k, e) in cover.edges.iter().enumerate() {
            for row in cover.row(e[1].min(e[3]))..=cover.row(e[1].max(e[3])) {
                cover.rows[row].push(k as u32);
            }
        }
        cover
    }

    /// The row a height (grid units) is in, the nearest one for a height outside them all.
    fn row(&self, y: f64) -> usize {
        (((y - self.low) / self.height).max(0.0) as usize).min(self.rows.len() - 1)
    }

    fn in_row(&self, row: usize) -> impl Iterator<Item = &[f64; 4]> {
        self.rows[row].iter().map(|&k| &self.edges[k as usize])
    }

    /// Whether all points (cm) within `clear` of the line from `a` to `b` are covered.
    fn hides(&self, a: (f64, f64), b: (f64, f64), clear: f64) -> bool {
        let clear = clear * SCALE;
        let units = |p: (f64, f64)| (p.0 * SCALE, p.1 * SCALE);
        let (a, b) = (units(a), units(b));
        let row = self.row(a.1);
        let over = |e: &&[f64; 4]| {
            (e[1] > a.1) != (e[3] > a.1)
                && e[0] + (a.1 - e[1]) / (e[3] - e[1]) * (e[2] - e[0]) > a.0
        };
        if self.in_row(row).filter(over).count() % 2 == 0 {
            return false;
        }
        let here = box_of(&[a, b]);
        let off = |p: (f64, f64), a: (f64, f64), b: (f64, f64)| {
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let len2 = dx * dx + dy * dy;
            let t = if len2 == 0.0 {
                0.0
            } else {
                (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0)
            };
            (p.0 - a.0 - t * dx).hypot(p.1 - a.1 - t * dy)
        };
        !(self.row(here.1 - clear)..=self.row(here.3 + clear)).any(|row| {
            self.in_row(row).any(|e| {
                let (c, d) = ((e[0], e[1]), (e[2], e[3]));
                !apart(here, box_of(&[c, d]), clear)
                    && (off(a, c, d) <= clear
                        || off(b, c, d) <= clear
                        || off(c, a, b) <= clear
                        || off(d, a, b) <= clear
                        || chord_chord(a, b, c, d).is_some())
            })
        })
    }

    /// Whether no part of a piece, as far from its chords as `heights`, can be on the outline.
    fn hides_piece(&self, piece: &Piece, heights: &[f64]) -> bool {
        piece
            .samples()
            .windows(2)
            .zip(heights)
            .all(|(w, h)| h.is_finite() && self.hides(w[0], w[1], h + CLEAR))
    }

    /// Whether both sides of a place where two pieces cross are hidden.
    fn hides_crossing(&self, a: &Piece, b: &Piece, c: (f64, f64)) -> bool {
        if let (Piece::Polyline(p), Piece::Polyline(q)) = (a, b) {
            // Rounding can move the corner of two such edges any distance along them.
            let way = |p: &[(f64, f64)]| {
                p.windows(2)
                    .map(|w| (w[1].0 - w[0].0, w[1].1 - w[0].1))
                    .max_by(|a, b| a.0.hypot(a.1).total_cmp(&b.0.hypot(b.1)))
                    .unwrap_or((0.0, 0.0))
            };
            let (u, v) = (way(p), way(q));
            if (u.0 * v.1 - u.1 * v.0).abs() <= SLIGHT * u.0.hypot(u.1) * v.0.hypot(v.1) {
                return false;
            }
        }
        self.hides(c, c, CLEAR)
    }
}

/// The region paths cover, taken together.
fn union_of(paths: &Paths) -> Option<Paths> {
    let mut clip = Clipper::new(0);
    clip.add_paths(paths, PolyType::Subject, true).ok()?;
    clip.execute(
        ClipType::Union,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    )
    .ok()
    .flatten()
}

/// The largest ring of a region, in millimetres.
fn outer_ring(region: &Paths) -> Vec<(f64, f64)> {
    region
        .iter()
        .max_by(|a, b| area(a).abs().total_cmp(&area(b).abs()))
        .map(|p| {
            p.iter()
                .map(|q| (q.x as f64 / SCALE * 10.0, q.y as f64 / SCALE * 10.0))
                .collect()
        })
        .unwrap_or_default()
}

/// The closed rings the outline's pieces make end to end, all turned one way; `None` when
/// one of them does not close. Ends no farther than `join` (cm) from one another meet.
fn rings(pieces: &[Piece], join: f64) -> Option<Paths> {
    let gap = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
    let mut left: Vec<Vec<(f64, f64)>> = pieces.iter().map(|p| p.samples().to_vec()).collect();
    let mut out = Paths::new();
    while let Some(mut ring) = left.pop() {
        while let (Some(&first), Some(&end)) = (ring.first(), ring.last()) {
            let closed = gap(first, end);
            let next = left
                .iter()
                .enumerate()
                .flat_map(|(k, p)| {
                    [(false, p.first()), (true, p.last())]
                        .map(|(back, q)| (k, back, q.map_or(f64::INFINITY, |&q| gap(end, q))))
                })
                .min_by(|a, b| a.2.total_cmp(&b.2));
            match next {
                Some((k, back, d)) if d <= join && (ring.len() < 3 || d < closed) => {
                    let mut p = left.swap_remove(k);
                    if back {
                        p.reverse();
                    }
                    ring.extend(p.into_iter().skip(1));
                }
                _ => {
                    if closed > join || ring.len() < 3 {
                        return None;
                    }
                    let mut path: Path = ring
                        .iter()
                        .map(|q| {
                            IntPoint::new(
                                (q.0 * SCALE).round() as i64,
                                (q.1 * SCALE).round() as i64,
                            )
                        })
                        .collect();
                    if area(&path) < 0.0 {
                        path.reverse();
                    }
                    out.push(path);
                    break;
                }
            }
        }
    }
    Some(out)
}

/// Whether a stretch of a piece that nothing crosses is on the outline: the body covers one
/// side of it and not the other, and no other curve runs just outside it. Most of its probes decide, as a crossing of two sampled
/// curves is only as near as the samples.
fn on_outline(
    frame: &ShapeFrame,
    shadow: Option<&Shadow>,
    cover: &Cover,
    part: &Piece,
    track: &Track<'_>,
    others: &[&Track<'_>],
) -> bool {
    let probes = part.probes();
    let on = probes
        .iter()
        .filter(|&&(q, across)| {
            let (q, across) = if matches!(part, Piece::Spline(_)) || track.fold.is_some() {
                track.nearest(frame, q).unwrap_or((q, across))
            } else {
                (q, across)
            };
            let side = |s: f64| {
                let p = frame.lift((q.0 + across.0 * s, q.1 + across.1 * s));
                shadow.and_then(|shadow| shadow.covers(p).ok())
            };
            match (side(SAME), side(-SAME)) {
                // Of curves nearer one another than the tolerance the outermost is it.
                (Some(a), Some(b)) => {
                    let out = if a { -1.0 } else { 1.0 };
                    let toward = (across.0 * out, across.1 * out);
                    a != b && !others.iter().any(|o| o.beside(frame, q, toward))
                }
                // The exact faces do not tell: the region known to be covered does.
                _ => !cover.hides(q, q, CLEAR),
            }
        })
        .count();
    2 * on > probes.len()
}

/// Whether a point lies on a candidate: on a sampled one's exact curve.
fn on_course(frame: &ShapeFrame, c: &(Piece, Track<'_>), q: (f64, f64)) -> bool {
    if matches!(c.0, Piece::Spline(_)) {
        c.1.passes(frame, q)
    } else {
        c.0.holds(q)
    }
}

/// The ends of all candidates, sorted into small squares for finding those beside a point.
struct Ends {
    side: f64,
    squares: HashMap<(i64, i64), Vec<(f64, f64)>>,
}

impl Ends {
    /// For finding ends no farther than `reach` from a point.
    fn new(all: impl Iterator<Item = (f64, f64)>, reach: f64) -> Self {
        let mut ends = Self {
            side: reach,
            squares: HashMap::new(),
        };
        for e in all {
            ends.squares.entry(ends.square(e)).or_default().push(e);
        }
        ends
    }

    fn square(&self, p: (f64, f64)) -> (i64, i64) {
        let of = |v: f64| (v / self.side).floor() as i64;
        (of(p.0), of(p.1))
    }

    /// The ends in the square a point is in and those round it.
    fn around(&self, p: (f64, f64)) -> impl Iterator<Item = (f64, f64)> + '_ {
        let (x, y) = self.square(p);
        (-1..=1)
            .flat_map(move |i| (-1..=1).map(move |j| (x + i, y + j)))
            .filter_map(|square| self.squares.get(&square))
            .flatten()
            .copied()
    }
}

/// Where each candidate is crossed by the others. A crossing is found once for both, so that
/// each is cut at the very point the other is; one beside an end that lies on both is that
/// end. Two candidates not in `seen` are both hidden and are not crossed; a crossing that is
/// `hidden` is left out for both.
fn shared_crossings(
    frame: &ShapeFrame,
    all: &[(Piece, Track<'_>)],
    seen: &[bool],
    hidden: impl Fn(&Piece, &Piece, (f64, f64)) -> bool,
) -> Vec<Vec<(f64, f64)>> {
    let sampled = |c: &(Piece, Track<'_>)| matches!(c.0, Piece::Spline(_));
    let slack = all.iter().map(|c| c.1.slack).fold(ALONG, f64::max);
    let ends = Ends::new(all.iter().flat_map(|(p, _)| p.ends()), slack);
    let mut out = vec![Vec::new(); all.len()];
    for (i, a) in all.iter().enumerate() {
        for (j, b) in all.iter().enumerate().skip(i + 1) {
            if !seen[i] && !seen[j] {
                continue;
            }
            let (mut found, along) = if sampled(a) || sampled(b) {
                (
                    a.1.crossings(&b.1, frame),
                    ALONG.max(a.1.slack).max(b.1.slack),
                )
            } else {
                (crossings(&a.0, &b.0), 2.0 * SAME)
            };
            found.retain(|&c| !hidden(&a.0, &b.0, c));
            for c in found {
                let away = |e: &(f64, f64)| (e.0 - c.0).hypot(e.1 - c.1);
                let end = ends
                    .around(c)
                    .filter(|e| away(e) <= along)
                    .filter(|&e| on_course(frame, a, e) && on_course(frame, b, e))
                    .min_by(|x, y| away(x).total_cmp(&away(y)));
                let at = end.unwrap_or(c);
                out[i].push(at);
                out[j].push(at);
            }
        }
    }
    out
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
    // the curved faces seen with a fold along the view, and the pieces of their silhouettes
    let manager = cw_brep::TemporaryBRepManager::get();
    let mut folded = Vec::new();
    let mut silhouettes: Vec<(Piece, Track<'_>)> = Vec::new();
    for face in body.faces() {
        let Ok(wire) = manager.create_silhouette_curves(body, face, frame.normal, true) else {
            continue;
        };
        let topo = wire.topology();
        let mut any = false;
        for id in wire.edges() {
            if let Some(edge) = topo.edge(id)
                && let Some(curve) = &edge.curve
            {
                let r = edge.range.unwrap_or_else(|| curve.parameter_range());
                let fold = body.face(face).map(|f| &f.surface);
                if let Some(c) = candidate(frame, curve, (r.start, r.end), fold) {
                    silhouettes.push(c);
                    any = true;
                }
            }
        }
        if any {
            folded.push(face);
        }
    }
    // The faces' projected loops: the whole covered region when no face folds over.
    let (mut regions, mut sure) = (Paths::new(), Paths::new());
    for (whole, part) in body
        .faces()
        .into_iter()
        .filter_map(|face| face_region(frame, body, face))
    {
        regions.extend(whole);
        sure.extend(part);
    }
    let region = union_of(&regions).unwrap_or_default();
    if folded.is_empty() && region.iter().map(area).sum::<f64>() == 0.0 {
        return NestShape::default();
    }
    let topo = body.topology();
    let mut candidates: Vec<(Piece, Track<'_>)> = Vec::new();
    for id in body.edges() {
        let Some(edge) = topo.edge(id) else {
            continue;
        };
        let Some(curve) = &edge.curve else {
            continue;
        };
        let r = edge.range.unwrap_or_else(|| curve.parameter_range());
        candidates.extend(candidate(frame, curve, (r.start, r.end), None));
    }
    candidates.extend(silhouettes);
    // A surface split into faces gives its silhouette once for each, and the rims of a
    // straight wall project onto one another.
    let mut own: Vec<(Piece, Track<'_>)> = Vec::new();
    for c in candidates {
        // Of two that are one curve the outer is the outline's.
        let same = |o: &(Piece, Track<'_>)| o.0.same_as(&c.0) || same_course(frame, o, &c);
        let outer = own
            .iter()
            .filter(|o| same(o))
            .all(|o| o.0.within() < c.0.within());
        if outer {
            own.retain(|o| !same(o));
            own.push(c);
        }
    }
    let candidates = own;
    // With no face folded over, what lies inside the region the faces are sure to cover is
    // hidden: a piece with nothing outside it, and both sides of a crossing within it.
    let cover = if sure == regions {
        Cover::new(&region)
    } else {
        Cover::new(&union_of(&sure).unwrap_or_default())
    };
    let flat = folded.is_empty();
    let seen: Vec<bool> = candidates
        .iter()
        .map(|(piece, track)| !flat || !cover.hides_piece(piece, &track.heights))
        .collect();
    let shared = shared_crossings(frame, &candidates, &seen, |a, b, c| {
        flat && cover.hides_crossing(a, b, c)
    });
    let shadow = body.shadow(frame.normal).ok();
    let mut kept: Vec<(Piece, usize)> = Vec::new();
    for (i, (piece, track)) in candidates.iter().enumerate() {
        if !seen[i] {
            continue;
        }
        // Whether a stretch is on the outline changes only where another piece crosses it
        // or ends on it.
        let others = || {
            candidates
                .iter()
                .enumerate()
                .filter(|&(j, _)| j != i)
                .map(|(_, other)| other)
        };
        let mut cuts: Vec<(f64, f64)> = others()
            .flat_map(|(other, _)| other.ends())
            .filter(|&e| on_course(frame, &candidates[i], e))
            .collect();
        cuts.extend(&shared[i]);
        cuts.extend(self_crossings(piece));
        let mut parts = if cuts.is_empty() {
            vec![piece.clone()]
        } else {
            piece.split(&cuts)
        };
        let tracks: Vec<&Track<'_>> = others().map(|(_, track)| track).collect();
        let mut on: Vec<Option<bool>> = parts
            .iter()
            .map(|part| {
                // Too short to have two sides told apart: it goes with its neighbour.
                (part.length() > 2.0 * SAME)
                    .then(|| on_outline(frame, shadow.as_ref(), &cover, part, track, &tracks))
            })
            .collect();
        for k in 1..on.len() {
            on[k] = on[k].or(on[k - 1]);
        }
        for k in (1..on.len()).rev() {
            on[k - 1] = on[k - 1].or(on[k]);
        }
        let mut add = |piece: Piece| {
            if !kept.iter().any(|(k, _)| k.same_as(&piece)) {
                kept.push((piece, i));
            }
        };
        if on.iter().all(|o| *o == Some(true)) {
            add(piece.clone());
            continue;
        }
        // The stretches on the outline, whole between the points where it leaves it: a closed
        // piece's go on past where its parts begin.
        if piece.is_closed()
            && let Some(off) = on.iter().position(|o| *o != Some(true))
        {
            on.rotate_left(off);
            parts.rotate_left(off);
        }
        let mut k = 0;
        while k < parts.len() {
            let run = on[k..].iter().take_while(|o| **o == Some(true)).count();
            if run > 0 {
                add(piece.rejoined(&parts[k..k + run]));
            }
            k += run.max(1);
        }
    }
    // Where outline edges overlap (a face raised or lowered at the outline), the outline is cut
    // at every kept edge's end and each stretch is written once.
    let cuts: Vec<(f64, f64)> = kept.iter().flat_map(|(p, _)| p.ends()).collect();
    let mut pieces: Vec<Piece> = Vec::new();
    for piece in kept.iter().flat_map(|(p, i)| {
        if matches!(p, Piece::Spline(_)) {
            // An end that only lies near the samples is another curve's.
            let track = &candidates[*i].1;
            let reach = track.heights.iter().copied().fold(SAME, f64::max) + SAME;
            let own: Vec<(f64, f64)> = cuts
                .iter()
                .copied()
                .filter(|&c| p.comes_within(c, reach) && track.passes(frame, c))
                .collect();
            p.split(&own)
        } else {
            p.split(&cuts)
        }
    }) {
        if !pieces.iter().any(|k| k.same_as(&piece)) {
            pieces.push(piece);
        }
    }
    let kept = pieces;
    let outline = if folded.is_empty() {
        outer_ring(&region)
    } else {
        // The covered region reaches past the faces' loops: its boundary is what was kept.
        // Two pieces end where they cross, each as near the place as its curve is known.
        let join = 4.0 * candidates.iter().map(|c| c.1.slack).fold(ALONG, f64::max);
        let closed = rings(&kept, join)
            .and_then(|r| union_of(&r))
            .filter(|r| r.iter().map(area).sum::<f64>() != 0.0);
        outer_ring(&closed.unwrap_or_else(|| {
            let mut all = regions;
            for mesh in facet_body(body, &FOLD_FACETS).unwrap_or_default() {
                all.extend(mesh_shadow(frame, &mesh));
            }
            union_of(&all).unwrap_or_default()
        }))
    };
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
            label: String::new(),
            url,
            occurrence,
            data_file: None,
            material_id,
            kind: SourceKind::Body,
            outline: shape.outline,
            segments: shape.segments,
            quantity,
            grain: 0.0,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_geom::{Line3D, Plane};
    use cw_topology::{EdgeId, Topology, VertexId};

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
    #[test]
    fn a_curved_face_that_overhangs_the_plate_is_cut_along_its_silhouette() {
        // a rod of 8 mm radius lying across a 40 × 40 × 2 mm plate, its axis 6 mm above the
        // plate and 6 mm in from its edge: the rod's side reaches 2 mm past the edge although
        // the faces where it meets the plate are inside it
        use cw_design::Design;
        use cw_design::geometry::{PrimitiveShape, SketchPlane};
        let mut d = Design::new_parametric();
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["4 cm", "4 cm", "0.2 cm"],
            3,
        )
        .unwrap();
        d.add_primitive(
            PrimitiveShape::Cylinder,
            SketchPlane {
                origin: [-1.4, 1.0, 0.8],
                x_axis: [1., 0., 0.],
                y_axis: [0., 0., 1.],
            },
            &["1.6 cm", "2 cm"],
            0,
        )
        .unwrap();
        let bodies = d.solid_bodies();
        assert_eq!(bodies.len(), 1);
        let plate = bodies[0].clone();
        let joined = plate.bounding_box();
        assert!((joined.min.x + 2.2).abs() < 1e-9, "{joined:?}");
        let source = NestSource::from_body(
            String::new(),
            None,
            String::new(),
            1,
            &plate,
            None,
            false,
            false,
        )
        .expect("a shape");
        // the outline takes in the overhang
        let xs = source.outline.iter().map(|p| p.0);
        let (lo, hi) = (
            xs.clone().fold(f64::INFINITY, f64::min),
            xs.fold(f64::NEG_INFINITY, f64::max),
        );
        assert!((hi - lo - 42.0).abs() < 0.05, "{lo} {hi}");
        // the cut runs along the rod's outer side and its ends past the edge, and along the
        // plate's edge only where it shows
        let mut got: Vec<[i64; 4]> = source
            .segments
            .iter()
            .map(|s| match s {
                NestSegment::Line { start, end, .. } => {
                    let (a, b) = if start <= end {
                        (start, end)
                    } else {
                        (end, start)
                    };
                    [a.0, a.1, b.0, b.1].map(|v| (v * 1e6).round() as i64)
                }
                other => panic!("{other:?}"),
            })
            .collect();
        got.sort_unstable();
        let mut want: Vec<[i64; 4]> = [
            [-20., -20., -20., 20.],
            [-20., -20., 20., -20.],
            [-20., 20., 20., 20.],
            [20., -20., 20., -10.],
            [20., 10., 20., 20.],
            [20., -10., 22., -10.],
            [20., 10., 22., 10.],
            [22., -10., 22., 10.],
        ]
        .iter()
        .map(|w| w.map(|v: f64| (v * 1e6).round() as i64))
        .collect();
        want.sort_unstable();
        assert_eq!(got, want);
    }

    fn join(target: &mut BRepBody, tool: &BRepBody) {
        TemporaryBRepManager::get()
            .boolean_operation(Some(target), Some(tool), 2)
            .expect("the union succeeds");
    }

    /// The shape seen on the plate's bottom.
    fn shape_from_below(body: &BRepBody) -> NestShape {
        let bottom = body
            .faces()
            .into_iter()
            .find(|&f| {
                ShapeFrame::of_face(body, f)
                    .is_some_and(|fr| fr.normal.z < -0.5 && fr.origin.z.abs() < 1e-9)
            })
            .expect("the bottom face");
        nest_shape(body, &ShapeFrame::of_face(body, bottom).expect("a plane"))
    }

    /// A 40 x 40 x 2 mm plate with a rod of 8 mm radius lying across part of it, its side
    /// `inside` cm in from the plate's edge.
    fn plate_with_rod(inside: f64) -> BRepBody {
        let mut plate = block(Point3::new(0.0, 0.0, 0.1), 4.0, 4.0, 0.2);
        let x = -2.0 + inside + 0.8;
        let rod = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(x, -1.0, 0.8),
                0.8,
                Point3::new(x, 1.0, 0.8),
                0.8,
            )
            .expect("the rod builds");
        join(&mut plate, &rod);
        plate
    }

    #[test]
    fn a_silhouette_just_inside_the_edge_is_not_cut() {
        // the rod's side 0.01 mm inside the plate's edge, then nearer, down to a little more
        // than the distance the kernel takes for none
        for inside in [1e-3, 1e-4, 1e-5, 2.5e-6, 1.2e-6, 5e-7] {
            let s = shape_from_below(&plate_with_rod(inside)).segments;
            assert_eq!(line_lengths(&s), [40.0; 4], "{inside}: {s:?}");
        }
        // as far past the edge it is the outline, and the edge behind it is not
        let s = shape_from_below(&plate_with_rod(-1e-3)).segments;
        assert_eq!(
            line_lengths(&s),
            [0.01, 0.01, 10.0, 10.0, 20.0, 40.0, 40.0, 40.0],
            "{s:?}"
        );
    }

    #[test]
    fn an_overhang_between_two_samples_is_found() {
        // a ball past the plate's edge by 0.0004 mm, its farthest point halfway between two
        // of its silhouette's samples; and a tapered pin whose slanted end is past it as little
        let m = TemporaryBRepManager::get();
        let reach = 4e-5;
        for degrees in [45.703_125_f64, 0.0, 30.0, 44.296_875] {
            let turn = degrees.to_radians();
            let out = Vector3::new(turn.cos(), turn.sin(), 0.0);
            let along = Vector3::new(-turn.sin(), turn.cos(), 0.0);
            let obb = OrientedBoundingBox3D::create(
                Point3::new(0.0, 0.0, 0.1),
                out,
                along,
                4.0,
                4.0,
                0.2,
            )
            .expect("a box");
            let plate = m.create_box(&obb).expect("a plate");
            let up = Vector3::new(0.0, 0.0, 1.0);
            let ball = m
                .create_sphere(Point3::new(0.0, 0.0, 0.8) + out * (2.0 + reach - 0.8), 0.8)
                .expect("a ball");
            // The pin's axis leans out by 0.6 to 0.8 up: its end reaches 0.8 r past its
            // centre, and nothing else of it as far.
            let lean = out * 0.6 + up * 0.8;
            let tip = Point3::new(0.0, 0.0, 1.0) + out * (2.0 + reach - 0.8 * 0.3);
            let pin = m
                .create_cylinder_or_cone(tip - lean * 1.2, 0.2, tip, 0.3)
                .expect("a pin");
            for (k, (tool, half)) in [
                (ball, (2.0 * 0.8 * reach).sqrt()),
                (pin, 0.3 * (2.0 * reach / 0.24_f64).sqrt()),
            ]
            .iter()
            .enumerate()
            {
                let mut body = plate.clone();
                join(&mut body, tool);
                let s = shape_from_below(&body).segments;
                let lines: Vec<NestSegment> = s
                    .iter()
                    .filter(|s| matches!(s, NestSegment::Line { .. }))
                    .cloned()
                    .collect();
                assert_eq!((lines.len(), s.len()), (5, 6), "{degrees} {k}: {s:?}");
                let total: f64 = lines.iter().map(length).sum();
                assert!(
                    (160.0 - total - 20.0 * half).abs() < 1e-3 * half * 20.0 + 1e-6,
                    "{degrees} {k}: {total} {half}"
                );
            }
        }
    }

    fn plan_view() -> ShapeFrame {
        ShapeFrame {
            origin: Point3::ORIGIN,
            x: Vector3::X,
            y: Vector3::Y,
            normal: Vector3::Z,
            shift: 0.0,
        }
    }

    #[test]
    fn a_flat_ellipse_crosses_a_line_at_the_slightest_angle() {
        // semiaxes of 20 000 mm and 0.01 mm, and a line at y = 0.0099 mm past both its ends
        let frame = plan_view();
        let ellipse = Curve3D::Ellipse(
            cw_geom::Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2000.0, 1e-3)
                .expect("an ellipse"),
        );
        let line = |x: f64| {
            Curve3D::Line(
                cw_geom::Line3D::create(
                    Point3::new(-x, 9.9e-4, 0.0),
                    Point3::new(2500.0, 9.9e-4, 0.0),
                )
                .expect("a line"),
            )
        };
        let a = Track::new(&frame, &ellipse, 0.0, TAU, None).expect("a track");
        let at = 2000.0 * (1.0 - 0.99_f64 * 0.99).sqrt();
        for (x, count) in [(2500.0, 2), (0.0, 1)] {
            let b = Track::new(&frame, &line(x), 0.0, 1.0, None).expect("a track");
            for found in [a.crossings(&b, &frame), b.crossings(&a, &frame)] {
                assert_eq!(found.len(), count, "{found:?}");
                for p in found {
                    assert!((p.0.abs() - at).abs() < 1e-6 && (p.1 - 9.9e-4).abs() < 1e-12);
                }
            }
        }
        // the same crossings of an arc that reaches only one of them
        let half = Curve3D::EllipticalArc(
            cw_geom::EllipticalArc3D::create(
                Point3::ORIGIN,
                Vector3::Z,
                Vector3::X,
                2000.0,
                1e-3,
                -1.0,
                1.5,
            )
            .expect("an arc"),
        );
        let a = Track::new(&frame, &half, -1.0, 1.5, None).expect("a track");
        let b = Track::new(&frame, &line(2500.0), 0.0, 1.0, None).expect("a track");
        let found = a.crossings(&b, &frame);
        assert!(
            matches!(found[..], [p] if (p.0 - at).abs() < 1e-6),
            "{found:?}"
        );
    }

    #[test]
    fn the_outer_of_two_rims_is_cut() {
        // two rims of 10 and 10.000009 mm radius, 0.000008 mm apart in plan, as a solid
        // between two discs: the larger reaches 0.000017 mm past the smaller
        let small = rod(0.0, 0.0, 0.0, 0.2, 1.0);
        for (radius, offset) in [(1.000_000_9, 8e-7), (1.000_000_4, 3e-7), (1.000_01, 5e-6)] {
            let large = rod(offset, 0.0, 0.2, 0.4, radius);
            for (first, second) in [(&small, &large), (&large, &small)] {
                let mut body = first.clone();
                join(&mut body, second);
                let face = body
                    .faces()
                    .into_iter()
                    .find(|&f| {
                        ShapeFrame::of_face(&body, f).is_some_and(|fr| fr.normal.z.abs() > 0.5)
                    })
                    .expect("a flat face");
                let s = nest_segments(&body, &ShapeFrame::of_face(&body, face).expect("a frame"));
                let found = arcs(&s);
                assert_eq!((s.len(), found.len()), (1, 1), "{radius}: {s:?}");
                assert!((found[0].0 - 10.0 * radius).abs() < 1e-9, "{radius}: {s:?}");
            }
        }
        // told apart only by both differences together
        let ring = |x: f64, radius: f64| {
            let c =
                cw_geom::Circle3D::create_by_center(Point3::new(x, 0.0, 0.0), Vector3::Z, radius);
            project_edge(
                &plan_view(),
                &Curve3D::Circle(c.expect("a circle")),
                0.0,
                TAU,
            )
            .expect("a piece")
        };
        assert!(!ring(0.0, 1.0).same_as(&ring(8e-7, 1.000_000_9)));
        assert!(ring(0.0, 1.0).same_as(&ring(4e-7, 1.000_000_5)));
    }

    /// The shape of a body in the frame of a flat face looking up.
    fn shape_from_above(body: &BRepBody) -> NestShape {
        let face = body
            .faces()
            .into_iter()
            .find(|&f| ShapeFrame::of_face(body, f).is_some_and(|fr| fr.normal.z > 0.5))
            .expect("a flat face");
        nest_shape(body, &ShapeFrame::of_face(body, face).expect("a frame"))
    }

    /// Two flanges of 10 and 10.000004 mm radius on a stem, their centres 0.000008 mm apart in
    /// plan and their rims' seams at the given angles from that offset, leave one outline.
    fn check_round_rims((one, two, swap): (f64, f64, bool)) {
        let m = TemporaryBRepManager::get();
        let flange = |x: f64, z: f64, radius: f64, seam: f64| {
            let mut disc = rod(0.0, 0.0, z, z + 0.2, radius);
            let start = disc
                .topology()
                .parts()
                .vertices
                .first()
                .expect("a seam")
                .point;
            let turn = seam.to_radians() - start.y.atan2(start.x);
            let mut place = Matrix4::rotation(turn, Vector3::Z, Point3::ORIGIN);
            place.set_translation(Vector3::new(x, 0.0, 0.0));
            m.transform(Some(&mut disc), Some(place)).expect("a move");
            disc
        };
        let (r1, r2, d) = (1.0, 1.000_000_4, 8e-7);
        let (a, b) = (flange(0.0, 0.0, r1, one), flange(d, 0.8, r2, two));
        let (mut body, last) = if swap { (b, a) } else { (a, b) };
        join(&mut body, &rod(0.0, 0.0, 0.2, 0.8, 0.5));
        join(&mut body, &last);
        let shape = shape_from_above(&body);
        let mut ends = Vec::new();
        let mut whole = 0.0;
        for s in &shape.segments {
            let NestSegment::Arc {
                start,
                end,
                center,
                clockwise,
                ..
            } = s
            else {
                panic!("{s:?}");
            };
            let angle = |p: &(f64, f64)| (p.1 - center.1).atan2(p.0 - center.0);
            let turn = (angle(end) - angle(start)) * if *clockwise { -1.0 } else { 1.0 };
            whole += if start == end {
                TAU
            } else {
                turn.rem_euclid(TAU)
            };
            if start != end {
                ends.extend([*start, *end]);
            }
        }
        let what = format!("{one} {two} {swap}: {:?}", shape.segments);
        assert_eq!(shape.segments.len(), 2, "{what}");
        assert!((whole - TAU).abs() < 1e-5, "{whole} {what}");
        for e in &ends {
            let near = |o: &&(f64, f64)| (o.0 - e.0).hypot(o.1 - e.1) < 1e-5;
            assert_eq!(ends.iter().filter(near).count(), 2, "{what}");
        }
    }

    #[test]
    fn two_rims_that_cross_leave_one_outline() {
        // the rims cross at 120 and 240 degrees
        let seams = [
            (315.0, 135.0),
            (135.0, 315.0),
            (0.0, 0.0),
            (90.0, 200.0),
            (120.0, 0.0),
            (0.0, 120.0),
            (120.0, 240.0),
            (119.999_99, 240.000_01),
        ];
        std::thread::scope(|scope| {
            for (one, two) in seams {
                for swap in [false, true] {
                    scope.spawn(move || check_round_rims((one, two, swap)));
                }
            }
        });
    }

    /// A cylinder along z with the seam of its rims at an angle (degrees) from x.
    fn rod_with_seam(x: f64, (z0, z1): (f64, f64), radius: f64, seam: f64) -> BRepBody {
        let mut disc = rod(0.0, 0.0, z0, z1, radius);
        let start = disc.topology().parts().vertices[0].point;
        let turn = seam.to_radians() - start.y.atan2(start.x);
        let mut place = Matrix4::rotation(turn, Vector3::Z, Point3::ORIGIN);
        place.set_translation(Vector3::new(x, 0.0, 0.0));
        TemporaryBRepManager::get()
            .transform(Some(&mut disc), Some(place))
            .expect("a move");
        disc
    }

    /// Two equal circles whose crossings lie `half` degrees to either side of the line between
    /// their centres, seams at the given angles: as flanges on a stem their outer arcs are
    /// the outline, as holes through two plates on one another the lens they share is open.
    fn check_equal_rims((radius, half, seams, holes): (f64, f64, (f64, f64), bool)) {
        let apart = 2.0 * radius * half.to_radians().cos();
        let middle = 0.5 * apart;
        let (low, high) = ((0.0, 0.2), (0.8, 1.0));
        let body = if holes {
            let plate =
                |z: f64| block(Point3::new(middle, 0.0, z), 6.0 * radius, 4.0 * radius, 0.5);
            let mut plates = [plate(0.25), plate(0.75)];
            cut(
                &mut plates[0],
                &rod_with_seam(0.0, (-1.0, 2.0), radius, seams.0),
            );
            cut(
                &mut plates[1],
                &rod_with_seam(apart, (-1.0, 2.0), radius, seams.1),
            );
            let [mut body, other] = plates;
            join(&mut body, &other);
            body
        } else {
            let mut body = rod_with_seam(0.0, low, radius, seams.0);
            let stem = 0.5 * (radius - middle);
            join(&mut body, &rod(middle, 0.0, low.1, high.0, stem));
            join(&mut body, &rod_with_seam(apart, high, radius, seams.1));
            body
        };
        let shape = shape_from_above(&body);
        let what = format!("{radius} {half} {seams:?} {holes}: {:?}", shape.segments);
        let (mut ends, mut lines) = (Vec::new(), 0);
        for s in &shape.segments {
            let (start, end, center, clockwise) = match s {
                NestSegment::Arc {
                    start,
                    end,
                    center,
                    clockwise,
                    ..
                } => (start, end, center, clockwise),
                _ => {
                    lines += 1;
                    continue;
                }
            };
            let angle = |p: &(f64, f64)| (p.1 - center.1).atan2(p.0 - center.0);
            let turn = (angle(end) - angle(start)) * if *clockwise { -1.0 } else { 1.0 };
            let open = 2.0 * half.to_radians();
            let expected = if holes { open } else { TAU - open };
            assert!(
                (turn.rem_euclid(TAU) - expected).abs() < 1e-5,
                "{turn} {what}"
            );
            ends.extend([*start, *end]);
        }
        assert_eq!(
            (ends.len(), lines),
            (4, if holes { 4 } else { 0 }),
            "{what}"
        );
        for e in &ends {
            let near = |o: &&(f64, f64)| (o.0 - e.0).hypot(o.1 - e.1) < 1e-5;
            assert_eq!(ends.iter().filter(near).count(), 2, "{what}");
        }
    }

    #[test]
    fn rims_of_any_size_are_cut_between_their_samples() {
        // From 1 mm to 10 m across, crossing half way between two samples and elsewhere; the
        // holes' last lens is thinner than what the samples of either leave of it.
        let step = 360.0 / CURVE_SAMPLES as f64;
        std::thread::scope(|scope| {
            for radius in [0.05, 1.0, 200.0, 1000.0] {
                for (half, seams) in [
                    (32.5 * step, (0.0, 0.0)),
                    (60.0, (0.3 * step, 77.0)),
                    (0.4 * step, (0.0, 0.0)),
                ] {
                    for holes in [false, true] {
                        // no stem fits between flanges that all but touch
                        if holes || half > step {
                            scope.spawn(move || check_equal_rims((radius, half, seams, holes)));
                        }
                    }
                }
            }
        });
    }

    /// Two equal ovals, `size` times 20 by 12 mm, on a stem, the upper one moved off by `size`
    /// times `off` and its seam at the far end of the long axis when `turned`, leave one
    /// outline of two stretches.
    fn check_oval_rims((size, off, turned, splines): (f64, (f64, f64), bool, bool)) {
        let m = TemporaryBRepManager::get();
        let oval = |x: f64, y: f64, z: f64, axis: Vector3| {
            let (bottom, top) = (Point3::new(x, y, z), Point3::new(x, y, z + 0.2));
            m.create_elliptical_cylinder_or_cone(bottom, size, 0.6 * size, top, size, axis)
                .expect("an oval")
        };
        let off = (size * off.0, size * off.1);
        let mut body = oval(0.0, 0.0, 0.0, Vector3::X);
        join(
            &mut body,
            &rod(off.0 / 2.0, off.1 / 2.0, 0.2, 0.8, 0.1 * size),
        );
        let axis = Vector3::X * if turned { -1.0 } else { 1.0 };
        join(&mut body, &oval(off.0, off.1, 0.8, axis));
        if splines {
            let mut topo = body.topology().clone();
            for e in &mut topo.parts_mut().edges {
                if let Some(c @ Curve3D::Ellipse(_)) = &e.curve {
                    e.curve = Some(Curve3D::Nurbs(c.as_nurbs_curve().expect("a spline")));
                }
            }
            body = BRepBody::from_built_topology(topo);
        }
        let shape = shape_from_above(&body);
        let mut ends = Vec::new();
        let mut length = 0.0;
        for s in &shape.segments {
            let NestSegment::Spline {
                start, end, points, ..
            } = s
            else {
                panic!("{s:?}");
            };
            let mut all = vec![*start];
            all.extend(points);
            all.push(*end);
            length += all
                .windows(2)
                .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
                .sum::<f64>();
            ends.extend([*start, *end]);
        }
        let what = format!("{size} {off:?} {turned} {splines}: {length} {ends:?}");
        assert_eq!(ends.len(), 4, "{what}");
        for e in &ends {
            let near = |o: &&(f64, f64)| (o.0 - e.0).hypot(o.1 - e.1) < 2e-5;
            assert_eq!(ends.iter().filter(near).count(), 2, "{what}");
        }
        // Once round one oval, and out to the other and back, with a notch where they cross.
        let around = 51.054 * size;
        let far = 22.0 * off.0.hypot(off.1);
        let slack = 0.05 * size + 0.02;
        assert!(
            length > around - slack && length < around + far + slack,
            "{what}"
        );
    }

    /// The offset that takes an oval's point at `degrees` to the other's seam, and `by` past it.
    fn onto_seam(degrees: f64, by: f64) -> (f64, f64) {
        let t = degrees.to_radians();
        (1.0 - t.cos(), by - 0.6 * t.sin())
    }

    #[test]
    fn two_oval_rims_that_cross_at_a_seam_leave_one_outline() {
        // moved along the short axis by less than a tolerance or two, they cross at both seams
        let offs = [
            (0.0, 3e-6),
            (0.2, 0.0),
            onto_seam(30.0, 0.0),
            onto_seam(-60.0, 4e-7),
        ];
        std::thread::scope(|scope| {
            for off in offs {
                for (turned, splines) in [(false, false), (true, true)] {
                    scope.spawn(move || check_oval_rims((1.0, off, turned, splines)));
                }
            }
        });
    }

    #[test]
    fn oval_rims_of_any_size_are_cut_where_they_cross() {
        // from 1 mm to 10 m, where an ellipse is not sampled as closely as the tolerance asks
        std::thread::scope(|scope| {
            for size in [0.05, 200.0, 1000.0] {
                for (off, splines) in [
                    ((0.2, 0.13), false),
                    ((0.31, -0.4), true),
                    ((0.003, 0.002), false),
                ] {
                    scope.spawn(move || check_oval_rims((size, off, false, splines)));
                }
            }
        });
    }

    #[test]
    fn a_closed_piece_is_cut_at_its_seam_like_anywhere() {
        let at = |t: f64| (t.cos(), t.sin());
        for step in 0..72 {
            let seam = (5.0 * f64::from(step)).to_radians();
            let round = |k: i32| at(seam + TAU * f64::from(k) / 720.0);
            let mut samples: Vec<_> = (0..720).map(round).collect();
            samples.push(round(0));
            let circle = |clockwise| Piece::Arc {
                start: round(0),
                end: round(0),
                center: (0.0, 0.0),
                radius: 1.0,
                clockwise,
                samples: samples.clone(),
            };
            let pieces = [circle(false), circle(true), Piece::Spline(samples.clone())];
            for (which, piece) in pieces.iter().enumerate() {
                assert!(piece.ends().is_empty());
                for by in [
                    0.0, 4e-7, -4e-7, 9e-7, -9e-7, 1.1e-6, -1.1e-6, 3e-6, -3e-6, 1.0,
                ] {
                    let cuts = [at(seam + by), at(seam + 2.0)];
                    let parts = piece.split(&cuts);
                    let what = format!("{which} {step} {by}: {parts:?}");
                    assert_eq!(parts.len(), 2, "{what}");
                    let ends: Vec<_> = parts.iter().flat_map(Piece::ends).collect();
                    assert_eq!((ends[1], ends[3]), (ends[2], ends[0]), "{what}");
                    assert!(cuts.iter().all(|c| ends.contains(c)), "{what}");
                    let length: f64 = parts.iter().map(Piece::length).sum();
                    assert!((length - TAU).abs() < 1e-4, "{length} {what}");
                }
            }
        }
    }

    /// A square plate `size` cm wide and 1 cm thick with `n` blind grooves along x in its top
    /// and `n` along y in its bottom, all ending `margin` short of its edges, a web between.
    fn grooved_plate(n: usize, size: f64, margin: f64) -> BRepBody {
        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo.add_lump(body).expect("a body");
        let shell = topo.add_shell(lump, true).expect("a lump");
        let mut corners: HashMap<[i64; 3], VertexId> = HashMap::new();
        let mut edges: HashMap<(VertexId, VertexId), EdgeId> = HashMap::new();
        // A flat face from its loops, each walked with the face on its left.
        let mut face = |normal: Vector3, loops: &[[Point3; 4]]| {
            let plane = Plane::create(loops[0][0], normal).expect("a plane");
            let face = topo
                .add_face(Surface::Plane(plane), shell)
                .expect("a shell");
            for points in loops {
                let id = topo.add_loop(face).expect("a face");
                let ends = points.map(|p| {
                    let key = [p.x, p.y, p.z].map(|v| (v * 1e6).round() as i64);
                    *corners.entry(key).or_insert_with(|| topo.add_vertex(p))
                });
                for k in 0..4 {
                    let (a, b) = (ends[k], ends[(k + 1) % 4]);
                    let back = edges.get(&(b, a)).copied();
                    let edge = back.unwrap_or_else(|| {
                        let line = Line3D::create(points[k], points[(k + 1) % 4]).expect("a line");
                        topo.add_edge(Curve3D::Line(line), a, b).expect("its ends")
                    });
                    edges.insert((a, b), edge);
                    topo.add_coedge(edge, id, back.is_none()).expect("an edge");
                }
            }
        };
        let ring = |x: [f64; 2], y: [f64; 2], z: f64| {
            [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(i, j)| Point3::new(x[i], y[j], z))
        };
        let back = |r: [Point3; 4]| [r[0], r[3], r[2], r[1]];
        // The walls between two rings, `side` away from the space the rings go round.
        let walls = |face: &mut dyn FnMut(Vector3, &[[Point3; 4]]),
                     low: [Point3; 4],
                     high: [Point3; 4],
                     out: bool| {
            for (k, normal) in [-Vector3::Y, Vector3::X, Vector3::Y, -Vector3::X]
                .into_iter()
                .enumerate()
            {
                let l = (k + 1) % 4;
                if out {
                    face(normal, &[[low[k], low[l], high[l], high[k]]]);
                } else {
                    face(-normal, &[[low[l], low[k], high[k], high[l]]]);
                }
            }
        };
        let whole = [0.0, size];
        let (long, pitch) = ([margin, size - margin], (size - 2.0) / n as f64);
        let across = |k: usize| {
            let a = 1.0 + (k as f64 + 0.25) * pitch;
            [a, a + 0.5 * pitch]
        };
        let (mut top, mut bottom) = (
            vec![ring(whole, whole, 1.0)],
            vec![back(ring(whole, whole, 0.0))],
        );
        walls(
            &mut face,
            ring(whole, whole, 0.0),
            ring(whole, whole, 1.0),
            true,
        );
        for k in 0..n {
            let (low, high) = (ring(long, across(k), 0.7), ring(long, across(k), 1.0));
            top.push(back(high));
            face(Vector3::Z, &[low]);
            walls(&mut face, low, high, false);
            let (low, high) = (ring(across(k), long, 0.0), ring(across(k), long, 0.3));
            bottom.push(low);
            face(-Vector3::Z, &[back(high)]);
            walls(&mut face, low, high, false);
        }
        face(Vector3::Z, &top);
        face(-Vector3::Z, &bottom);
        BRepBody::from_built_topology(topo)
    }

    #[test]
    fn hidden_grooves_cost_nothing() {
        // the grooves of the two faces cross in plan at every one of 90,000 places, out of
        // sight behind the web; in the second plate they end within the outline's tolerance
        for (n, margin) in [(300, 0.5), (60, 0.004)] {
            let body = grooved_plate(n, 42.0, margin);
            let start = std::time::Instant::now();
            let shape = shape_from_above(&body);
            let took = start.elapsed();
            assert_eq!(line_lengths(&shape.segments), [420.0; 4], "{n} {margin}");
            assert_eq!(shape.segments.len(), 4);
            assert_eq!(shape.outline.len(), 4);
            assert!(took.as_secs_f64() < 10.0, "{n} {margin}: {took:?}");
        }
    }

    #[test]
    fn what_lies_inside_is_hidden() {
        // a triangle with a long slanted side and a square hole
        let scaled = |x: f64, y: f64| IntPoint::new((x * SCALE) as i64, (y * SCALE) as i64);
        let mut ring: Path = (0..100).map(|k| scaled(0.1 * f64::from(k), 0.0)).collect();
        ring.extend([scaled(10.0, 0.0), scaled(0.0, 7.0)]);
        let hole = [(1.0, 1.0), (1.0, 2.0), (2.0, 2.0), (2.0, 1.0)].map(|(x, y)| scaled(x, y));
        let cover = Cover::new(&vec![ring, hole.to_vec()]);
        let long = 10.0_f64.hypot(7.0);
        let out = (7.0 / long, 10.0 / long);
        for k in 1..1000 {
            let t = f64::from(k) / 1000.0;
            for by in [3.0, 0.011, 0.0, -0.009, -0.011] {
                let q = (10.0 * t + out.0 * by, 7.0 * (1.0 - t) + out.1 * by);
                let hidden = by < -0.01 && q.0 > 0.01 && q.1 > 0.01;
                assert_eq!(cover.hides(q, q, 0.01), hidden, "{t} {by}");
            }
        }
        for (a, b, hidden) in [
            ((0.5, 0.5), (3.0, 0.5), true),
            ((0.5, 1.5), (3.0, 1.5), false),
            ((1.5, 1.5), (1.6, 1.5), false),
            ((0.5, 2.5), (2.5, 2.5), true),
            ((3.0, 3.0), (9.0, 3.0), false),
            ((-5.0, 3.0), (-4.0, 3.0), false),
        ] {
            assert_eq!(cover.hides(a, b, 0.01), hidden, "{a:?} {b:?}");
            assert_eq!(cover.hides(b, a, 0.01), hidden, "{b:?} {a:?}");
        }
    }

    /// A spline face over a plan that leans out past its edges: for any `v` its `x` runs
    /// along `u` from `shift(v)` out to `8/7 + shift(v)` and back to `1/2 + shift(v)`, at
    /// `y = 4 v`; all `size` times over.
    fn leaning_face(size: f64) -> BRepBody {
        use cw_geom::NurbsSurfaceProperties as Flags;
        let at = |x: f64, y: f64, z: f64| Point3::new(size * x, size * y, size * z);
        let shift = [0.0, 1.5, -1.0, 0.3];
        let (xs, zs) = ([0.0, 2.0, 0.5], [0.0, 0.5, 1.0]);
        let point = |i: usize, j: usize| at(xs[i] + shift[j], 4.0 / 3.0 * j as f64, zs[i]);
        let knots = |degree: usize| [vec![0.0; degree + 1], vec![1.0; degree + 1]].concat();
        let net: Vec<Point3> = (0..3)
            .flat_map(|i| (0..4).map(move |j| (i, j)))
            .map(|(i, j)| point(i, j))
            .collect();
        let surface = cw_geom::NurbsSurface::create(
            2,
            3,
            3,
            4,
            &net,
            &knots(2),
            &knots(3),
            &[],
            Flags::OPEN,
            Flags::OPEN,
        )
        .expect("a spline");
        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo.add_lump(body).expect("a body");
        let shell = topo.add_shell(lump, false).expect("a lump");
        let face = topo
            .add_face(Surface::Nurbs(surface), shell)
            .expect("a shell");
        let id = topo.add_loop(face).expect("a face");
        let corner = [(0, 0), (2, 0), (2, 3), (0, 3)].map(|(i, j)| topo.add_vertex(point(i, j)));
        let sides: [Vec<Point3>; 4] = [
            (0..3).map(|i| point(i, 0)).collect(),
            (0..4).map(|j| point(2, j)).collect(),
            (0..3).rev().map(|i| point(i, 3)).collect(),
            (0..4).rev().map(|j| point(0, j)).collect(),
        ];
        for (k, side) in sides.into_iter().enumerate() {
            let degree = side.len() - 1;
            let curve =
                cw_geom::NurbsCurve3::create_non_rational(&side, degree, &knots(degree), false)
                    .expect("a side");
            let edge = topo
                .add_edge(Curve3D::Nurbs(curve), corner[k], corner[(k + 1) % 4])
                .expect("its ends");
            topo.add_coedge(edge, id, true).expect("an edge");
        }
        BRepBody::from_built_topology(topo)
    }

    /// The leaning face's outline at one size, and how well its silhouette knows itself.
    fn check_leaning_face(size: f64) {
        let body = leaning_face(size);
        let frame = plan_view();
        let shape = nest_shape(&body, &frame);
        let mut ends = Vec::new();
        for s in &shape.segments {
            let NestSegment::Spline { start, end, .. } = s else {
                panic!("{s:?}");
            };
            ends.extend([*start, *end]);
        }
        // one side, the silhouette, and each end in three, as it folds back over itself: the
        // other side lies under the fold
        assert_eq!(shape.segments.len(), 8, "{size}: {ends:?}");
        for e in &ends {
            let near = |o: &&(f64, f64)| (o.0 - e.0).hypot(o.1 - e.1) < 1e-3 * size;
            assert!(ends.iter().filter(near).count() >= 2, "{size}: {ends:?}");
        }
        let face = body.faces()[0];
        let wire = TemporaryBRepManager::get()
            .create_silhouette_curves(&body, face, Vector3::Z, true)
            .expect("a silhouette");
        let shift = |v: f64| {
            let w = 1.0 - v;
            4.5 * v * w * w - 3.0 * v * v * w + 0.3 * v * v * v
        };
        for id in wire.edges() {
            let edge = wire.topology().edge(id).expect("an edge");
            let curve = edge.curve.as_ref().expect("a curve");
            let r = edge.range.unwrap_or_else(|| curve.parameter_range());
            let fold = body.face(face).map(|f| &f.surface);
            let track = Track::new(&frame, curve, r.start, r.end, fold).expect("a track");
            let off = track
                .places
                .iter()
                .map(|(_, p)| (p.0 - size * (8.0 / 7.0 + shift(0.25 * p.1 / size))).abs())
                .fold(0.0, f64::max);
            assert!(track.slack >= off, "{size}: {} {off}", track.slack);
            assert!(track.slack <= 5e-3 * size, "{size}: {}", track.slack);
        }
    }

    #[test]
    fn a_spline_face_is_cut_along_its_silhouette_at_any_size() {
        std::thread::scope(|scope| {
            for size in [0.05, 1.0, 10.0] {
                scope.spawn(move || check_leaning_face(size));
            }
        });
    }

    /// A spline along x from 0 to `size` at y = 0, with a relief `deep` cm deep round each of
    /// the places in `at` (fractions of it, and half widths), and `spans` even spans besides.
    fn edge_with_reliefs(size: f64, deep: f64, at: &[(f64, f64)], spans: usize) -> Curve3D {
        let mut knots: Vec<f64> = (1..spans).map(|k| k as f64 / spans as f64).collect();
        for (c, w) in at {
            knots.extend([1.0, 0.9, 0.8, 0.7, 0.6].map(|d| c - d * w));
            knots.extend([0.6, 0.7, 0.8, 0.9, 1.0].map(|d| c + d * w));
        }
        knots.sort_by(f64::total_cmp);
        let knots = [vec![0.0; 4], knots, vec![1.0; 4]].concat();
        // Control points over the averages of their knots keep x even along the parameter.
        let points: Vec<Point3> = (0..knots.len() - 4)
            .map(|i| {
                let x = (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3.0;
                let low = at
                    .iter()
                    .any(|(c, w)| knots[i] >= c - 1.0001 * w && knots[i + 4] <= c + 1.0001 * w);
                Point3::new(size * x, if low { deep } else { 0.0 }, 0.0)
            })
            .collect();
        Curve3D::Nurbs(
            cw_geom::NurbsCurve3::create_non_rational(&points, 3, &knots, false).expect("a spline"),
        )
    }

    /// Level faces, each at its height within its edges, given one after the other.
    fn level_faces(faces: Vec<(f64, Vec<Curve3D>)>) -> BRepBody {
        let mut topo = Topology::new();
        let body = topo.add_body();
        for (z, edges) in faces {
            let lump = topo.add_lump(body).expect("a body");
            let shell = topo.add_shell(lump, false).expect("a lump");
            let plane = Plane::create(Point3::new(0.0, 0.0, z), Vector3::Z).expect("a plane");
            let face = topo
                .add_face(Surface::Plane(plane), shell)
                .expect("a shell");
            let id = topo.add_loop(face).expect("a face");
            let n = edges.len();
            let corners: Vec<VertexId> = edges
                .iter()
                .map(|e| {
                    let r = e.parameter_range();
                    topo.add_vertex(e.evaluate(r.start, 0).expect("a start").point)
                })
                .collect();
            for (k, e) in edges.into_iter().enumerate() {
                let edge = topo
                    .add_edge(e, corners[k], corners[(k + 1) % n])
                    .expect("its ends");
                topo.add_coedge(edge, id, true).expect("an edge");
            }
        }
        BRepBody::from_built_topology(topo)
    }

    /// A plate `size` cm long with reliefs in its front edge and over each a tab half as wide
    /// that comes to within `front` of the edge's line: every tab's front is cut.
    fn check_reliefs(size: f64, deep: f64, front: f64, at: &[(f64, f64)], spans: usize) {
        let to = |a: (f64, f64), b: (f64, f64), z: f64| {
            let p = |(x, y)| Point3::new(x, y, z);
            Curve3D::Line(Line3D::create(p(a), p(b)).expect("a line"))
        };
        let back = 0.5 * size;
        let mut faces = vec![(
            0.0,
            vec![
                edge_with_reliefs(size, deep, at, spans),
                to((size, 0.0), (size, back), 0.0),
                to((size, back), (0.0, back), 0.0),
                to((0.0, back), (0.0, 0.0), 0.0),
            ],
        )];
        for (c, w) in at {
            let (a, b) = (size * (c - 0.5 * w), size * (c + 0.5 * w));
            let corners = [(a, front), (b, front), (b, 0.4 * size), (a, 0.4 * size)];
            let sides = (0..4).map(|k| to(corners[k], corners[(k + 1) % 4], 1.0));
            faces.push((1.0, sides.collect()));
        }
        let shape = nest_shape(&level_faces(faces), &plan_view());
        let what = format!("{size} {deep} {front} {at:?} {spans}");
        let (mut ends, mut fronts) = (Vec::new(), Vec::new());
        for s in &shape.segments {
            let (a, b) = match s {
                NestSegment::Line { start, end, .. } => {
                    if (start.1 - end.1).abs() < 1e-9 && (start.1 - 10.0 * front).abs() < 1e-6 {
                        fronts.push((start.0.min(end.0), start.0.max(end.0)));
                    }
                    (start, end)
                }
                NestSegment::Spline { start, end, .. } => (start, end),
                NestSegment::Arc { .. } => panic!("{s:?}"),
            };
            ends.extend([*a, *b]);
        }
        fronts.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert_eq!(fronts.len(), at.len(), "{what}: {fronts:?}");
        for ((a, b), (c, w)) in fronts.iter().zip(at) {
            let (from, to) = (10.0 * size * (c - 0.5 * w), 10.0 * size * (c + 0.5 * w));
            assert!(
                (a - from).abs() + (b - to).abs() < 1e-6,
                "{what}: {fronts:?}"
            );
        }
        // The front, its tabs' fronts and both sides of each, and three sides more.
        assert_eq!(shape.segments.len(), 4 + 4 * at.len(), "{what}: {ends:?}");
        for e in &ends {
            let near = |o: &&(f64, f64)| (o.0 - e.0).hypot(o.1 - e.1) < 2e-5;
            assert_eq!(ends.iter().filter(near).count(), 2, "{what}: {ends:?}");
        }
    }

    #[test]
    fn a_tab_in_a_narrow_relief_is_cut() {
        // 400 mm with a relief from 96 to 104 mm, 0.2 mm deep, where no check of the sampler
        // falls, and a tab in it from 98 to 102 mm whose front lies 0.03 mm inside
        check_reliefs(40.0, 0.02, 0.003, &[(0.25, 0.01)], 1);
        // narrower ones at other places, one and several to the edge, a few spans and many
        for spans in [1, 3, 200] {
            for k in 0..12 {
                let c = 0.07 + 0.072 * f64::from(k);
                let w = [0.01, 1e-3, 1e-4][k as usize % 3];
                check_reliefs(40.0, 0.02, 0.003, &[(c, w)], spans);
            }
            let several = [
                (0.11, 2e-3),
                (0.26, 1e-4),
                (0.27, 1e-4),
                (0.55, 0.01),
                (0.83, 1e-3),
            ];
            check_reliefs(40.0, 0.02, 0.003, &several, spans);
        }
    }

    #[test]
    fn a_curve_keeps_within_its_bound_of_its_samples() {
        let frame = plan_view();
        let reliefs = [(0.25, 0.01), (0.4, 1e-4), (0.77, 3e-3)];
        let wave: Vec<Point3> = (0..40)
            .map(|k| {
                let t = f64::from(k);
                Point3::new(t, (1.7 * t).sin(), 0.3 * t)
            })
            .collect();
        let arc = cw_geom::Arc3D::create_by_center(
            Point3::new(1.0, 2.0, 0.0),
            Vector3::Z,
            Vector3::X,
            1000.0,
            0.3,
            4.0,
        );
        let arc = Curve3D::Arc(arc.expect("an arc"));
        let arc_as_spline = Curve3D::Nurbs(arc.as_nurbs_curve().expect("a rational spline"));
        let ellipse = cw_geom::Ellipse3D::create(
            Point3::ORIGIN,
            Vector3::new(0.1, 0.2, 1.0).normalized(),
            Vector3::new(1.0, 0.0, -0.1).normalized(),
            900.0,
            20.0,
        );
        let curves = [
            edge_with_reliefs(40.0, 0.02, &reliefs, 1),
            edge_with_reliefs(40.0, 0.02, &reliefs, 57),
            Curve3D::Polyline(cw_geom::Polyline3D::create(wave).expect("a polyline")),
            arc,
            Curve3D::Ellipse(ellipse.expect("an ellipse")),
            arc_as_spline,
        ];
        for (which, curve) in curves.iter().enumerate() {
            let r = curve.parameter_range();
            let (piece, heights) = project_curve(&frame, curve, r.start, r.end).expect("a piece");
            let p = piece.samples();
            assert_eq!(p.len(), heights.len() + 1, "{which}");
            assert!(heights.iter().all(|h| h.is_finite()), "{which}");
            let mut at: Vec<f64> = (0..=20_000)
                .map(|k| r.start + (r.end - r.start) * f64::from(k) / 20_000.0)
                .collect();
            for (c, w) in reliefs {
                at.extend(
                    (-50..=50).map(|k| r.start + (r.end - r.start) * (c + w * f64::from(k) / 50.0)),
                );
            }
            at.sort_by(f64::total_cmp);
            for t in at {
                let q = frame.project(curve.evaluate(t, 0).expect("a point").point);
                let within = p
                    .windows(2)
                    .zip(&heights)
                    .any(|(w, h)| Piece::Polyline(w.to_vec()).comes_within(q, h + 1e-9));
                assert!(within, "{which} at {t}");
            }
        }
    }

    #[test]
    fn two_edges_alike_but_for_a_relief_are_two() {
        let frame = plan_view();
        let of = |at: &[(f64, f64)], spans: usize| {
            let curve = edge_with_reliefs(40.0, 0.02, at, spans);
            candidate(&frame, &curve, (0.0, 1.0), None).expect("a piece")
        };
        let plain = of(&[], 1);
        for (c, w) in [(0.2604, 1e-3), (0.61, 1e-4), (0.9, 1e-2)] {
            let relieved = of(&[(c, w)], 1);
            assert!(!same_course(&frame, &plain, &relieved));
            assert!(!same_course(&frame, &relieved, &plain));
            assert!(same_course(&frame, &relieved, &of(&[(c, w)], 1)));
        }
        // the same curve with knots of no effect
        assert!(same_course(&frame, &plain, &of(&[], 9)));
    }

    /// The recorded rounded corner of a sheet extension: a 60 degree arc of 10 mm radius about
    /// (2, 0, 0) as it is kept on a sphere, its approximation said to be within `off` cm.
    fn rounded_corner(off: f64) -> Curve3D {
        let knots = [vec![0.0; 4], vec![0.719_061_695_437_225_3; 3], vec![1.0; 4]].concat();
        let points = [
            (2.866_025_403_784_438_4, -0.5),
            (2.991_525_344_887_961, -0.282_627_725_661_797_06),
            (3.030_878_708_257_170_7, -0.017_030_259_245_778_695),
            (2.973_802_808_186_231_3, 0.227_394_130_901_855_37),
            (2.951_503_182_578_203_4, 0.322_891_046_114_551_9),
            (2.915_058_387_880_349, 0.415_072_380_299_166_4),
            (2.866_025_403_784_439, 0.5),
        ]
        .map(|(x, y)| Point3::new(x, y, 0.0));
        let line = cw_geom::kernel::spline_curve::Bs3 {
            degree: 1,
            knots: vec![0.0, 0.0, 1.0, 1.0],
            points: vec![
                [0.0, -std::f64::consts::PI, 0.0],
                [0.0, -2.0 * std::f64::consts::FRAC_PI_3, 0.0],
            ],
            weights: None,
            periodic: false,
        };
        Curve3D::Projected(Box::new(cw_geom::ProjectedCurve3D::new(
            Point3::new(2.0, 0.0, 0.0),
            1.0,
            Vector3::new(-0.866_025_403_784_438_6, 0.5, 0.0),
            Vector3::Z,
            line,
            NurbsCurve3::create_non_rational(&points, 3, &knots, false).expect("a fit"),
            off,
        )))
    }

    /// What `run` returns and the steps of work it took, which may be no more than `most`.
    fn working<T>(most: u64, run: impl FnOnce() -> T) -> (T, u64) {
        WORK.with(|w| w.set((0, most)));
        let out = run();
        let done = WORK.with(|w| w.replace((0, u64::MAX)).0);
        (out, done)
    }

    /// Two rims, a rounded corner and the analytic arc of it, one displaced from the other
    /// along a view 30 degrees off their normal: the shape they share, and the work it took.
    fn shape_of_matching_rims(off: f64, most: u64) -> (NestShape, u64) {
        let lean = Vector3::new(0.5, 0.0, 0.75_f64.sqrt());
        let frame = ShapeFrame {
            x: Vector3::Y,
            y: lean.cross(Vector3::Y),
            normal: lean,
            ..plan_view()
        };
        let to = |a: Point3, b: Point3| Curve3D::Line(Line3D::create(a, b).expect("a line"));
        let half = std::f64::consts::FRAC_PI_6;
        let (low, high) = (
            Point3::new(2.0 + half.cos(), -0.5, 0.0),
            Point3::new(2.0 + half.cos(), 0.5, 0.0),
        );
        let up = lean * 0.6;
        let arc = cw_geom::Arc3D::create_by_center(
            Point3::new(2.0, 0.0, 0.0) + up,
            Vector3::Z,
            Vector3::X,
            1.0,
            -half,
            half,
        );
        let body = level_faces(vec![
            (0.0, vec![rounded_corner(off), to(high, low)]),
            (
                up.z,
                vec![Curve3D::Arc(arc.expect("an arc")), to(high + up, low + up)],
            ),
        ]);
        working(most, || nest_shape(&body, &frame))
    }

    #[test]
    fn two_matching_rims_are_one_however_loosely_one_is_known() {
        // the recorded distance of its approximation; looser than it is sampled to; and less
        // than it is off by, as a file might have it
        for off in [0.000_829_375_665_461_424_1, 0.003, 0.05, 1e-9] {
            let (shape, _) = shape_of_matching_rims(off, 10_000);
            let [a, b] = &shape.segments[..] else {
                panic!("{off}: {:?}", shape.segments);
            };
            assert!(
                matches!(
                    (a, b),
                    (NestSegment::Spline { .. }, NestSegment::Line { .. })
                        | (NestSegment::Line { .. }, NestSegment::Spline { .. })
                ),
                "{off}: {:?}",
                shape.segments
            );
        }
    }

    #[test]
    fn a_loosely_known_edge_is_not_one_with_a_deeper_relief() {
        // the arc of the rounded corner in short straight steps, with a relief in it between
        // the places two curves are first compared at
        let frame = plan_view();
        let corner = rounded_corner(0.000_829_375_665_461_424_1);
        let relieved = |deep: f64, half: i32| {
            let points: Vec<Point3> = (0..=2000_i32)
                .map(|k| {
                    let t = (f64::from(k) / 2000.0 - 0.5) * std::f64::consts::FRAC_PI_3;
                    let r = if (k - 713).abs() <= half {
                        1.0 - deep
                    } else {
                        1.0
                    };
                    Point3::new(2.0 + r * t.cos(), r * t.sin(), 0.0)
                })
                .collect();
            let n = points.len();
            let knots: Vec<f64> = std::iter::once(0.0)
                .chain((0..n).map(|k| k as f64))
                .chain([(n - 1) as f64])
                .collect();
            Curve3D::Nurbs(
                NurbsCurve3::create_non_rational(&points, 1, &knots, false).expect("a spline"),
            )
        };
        for (deep, half, one) in [
            (0.0, 0, true),
            (0.003, 0, false),
            (0.003, 20, false),
            (0.02, 3, false),
        ] {
            let edge = relieved(deep, half);
            let ((there, back), _) = working(10_000, || {
                let of = |c: &Curve3D| {
                    let r = c.parameter_range();
                    candidate(&frame, c, (r.start, r.end), None).expect("a piece")
                };
                let (a, b) = (of(&corner), of(&edge));
                (same_course(&frame, &a, &b), same_course(&frame, &b, &a))
            });
            assert_eq!((there, back), (one, one), "{deep} {half}");
        }
    }

    #[test]
    fn a_wall_seen_end_on_is_cut_once() {
        // a round disc's two rims start opposite one another
        let disc = rod(0.3, 0.2, 0.0, 0.4, 1.5);
        let s = shape(&disc);
        assert_eq!((s.len(), arcs(&s).len()), (1, 1), "{s:?}");
        // and a hole through a plate leaves one circle as well
        let mut plate = block(Point3::ORIGIN, 10.0, 6.0, 1.0);
        cut(&mut plate, &rod(1.0, 0.5, -1.0, 1.0, 0.75));
        assert_eq!(arcs(&shape(&plate)).len(), 1);
        // an elliptical one too
        let oval = TemporaryBRepManager::get()
            .create_elliptical_cylinder_or_cone(
                Point3::ORIGIN,
                2.0,
                1.0,
                Point3::new(0.0, 0.0, 0.4),
                2.0,
                Vector3::X,
            )
            .expect("an oval disc");
        assert_eq!(shape(&oval).len(), 1);
    }

    #[test]
    fn a_ball_that_overhangs_the_plate_is_cut_along_its_arc() {
        // a ball of 8 mm radius centred 6 mm above the plate and 6 mm in from its edge
        let mut plate = block(Point3::new(0.0, 0.0, 0.1), 4.0, 4.0, 0.2);
        let ball = TemporaryBRepManager::get()
            .create_sphere(Point3::new(-1.4, 0.0, 0.8), 0.8)
            .expect("the ball builds");
        join(&mut plate, &ball);
        let shape = shape_from_below(&plate);
        // the edge is hidden where the ball passes it, 2 sqrt(8² - 6²) mm long
        let hidden = 2.0 * 28.0_f64.sqrt();
        let lines: Vec<NestSegment> = shape
            .segments
            .iter()
            .filter(|s| matches!(s, NestSegment::Line { .. }))
            .cloned()
            .collect();
        let part = ((20.0 - 0.5 * hidden) * 1e6).round() / 1e6;
        assert_eq!(line_lengths(&lines), [part, part, 40.0, 40.0, 40.0]);
        let round = arcs(&shape.segments);
        assert_eq!((round.len(), shape.segments.len()), (1, 6), "{shape:?}");
        assert!((round[0].0 - 8.0).abs() < 1e-9);
        assert!((round[0].1.hypot(round[0].2) - hidden).abs() < 1e-6);
        let xs = shape.outline.iter().map(|p| p.0);
        let wide = xs.clone().fold(f64::NEG_INFINITY, f64::max) - xs.fold(f64::INFINITY, f64::min);
        assert!((wide - 42.0).abs() < 0.02, "{wide}");
    }

    #[test]
    fn a_ball_just_inside_the_edge_leaves_the_plate_alone() {
        let mut plate = block(Point3::new(0.0, 0.0, 0.1), 4.0, 4.0, 0.2);
        let ball = TemporaryBRepManager::get()
            .create_sphere(Point3::new(-1.199, 0.3, 0.8), 0.8)
            .expect("the ball builds");
        join(&mut plate, &ball);
        let s = shape_from_below(&plate).segments;
        assert_eq!(line_lengths(&s), [40.0; 4], "{s:?}");
    }

    #[test]
    fn a_ring_lying_over_the_edge_is_cut_along_both_its_silhouettes() {
        // a ring of 15 and 3 mm radii lying on the plate, its hole reaching past the edge
        let mut plate = block(Point3::new(0.0, 0.0, 0.1), 4.0, 4.0, 0.2);
        let ring = TemporaryBRepManager::get()
            .create_torus(Point3::new(-2.0, 0.0, 0.3), Vector3::Z, 1.5, 0.3)
            .expect("the ring builds");
        join(&mut plate, &ring);
        let s = shape_from_below(&plate).segments;
        let mut radii: Vec<f64> = arcs(&s).iter().map(|a| (a.0 * 1e6).round() / 1e6).collect();
        radii.sort_by(f64::total_cmp);
        assert_eq!(radii, [12.0, 18.0], "{s:?}");
        assert_eq!(
            line_lengths(
                &s.iter()
                    .filter(|s| matches!(s, NestSegment::Line { .. }))
                    .cloned()
                    .collect::<Vec<_>>()
            ),
            [2.0, 2.0, 24.0, 40.0, 40.0, 40.0],
            "{s:?}"
        );
    }

    #[test]
    fn slanted_solids_over_the_edge_leave_a_closed_outline() {
        // balls, rods, tapers and rings at slants, joined to the plate where they reach past
        // its edge: the pieces kept close end to end round just what the body covers
        let m = TemporaryBRepManager::get();
        let at = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        let ring = |x: f64, y: f64, z: f64, axis: Vector3| {
            m.create_torus(at(x, y, z), axis, 1.0, 0.35)
                .expect("a ring")
        };
        let rod = |a: Point3, ra: f64, b: Point3, rb: f64| {
            m.create_cylinder_or_cone(a, ra, b, rb).expect("a rod")
        };
        let tools = [
            m.create_sphere(at(1.7, -1.6, 0.6), 0.8).expect("a ball"),
            rod(at(1.1, 0.4, 0.1), 0.5, at(2.9, 1.0, 0.8), 0.5),
            rod(at(-1.0, 1.2, 0.4), 0.7, at(-2.4, 2.3, 0.9), 0.3),
            ring(-1.9, 0.3, 0.5, Vector3::new(0.3, 0.2, 0.9)),
            // seen almost, and not quite, across its axis
            ring(0.93, 1.8, 0.69, Vector3::new(0.78, -0.3, -0.011)),
        ];
        for (k, tool) in tools.iter().enumerate() {
            let mut plate = block(at(0.0, 0.0, 0.1), 4.0, 4.0, 0.2);
            join(&mut plate, tool);
            let shape = shape_from_below(&plate);
            let ends: Vec<(f64, f64)> = shape
                .segments
                .iter()
                .flat_map(|s| match s {
                    NestSegment::Line { start, end, .. }
                    | NestSegment::Arc { start, end, .. }
                    | NestSegment::Spline { start, end, .. } => [*start, *end],
                })
                .collect();
            for e in &ends {
                let here = ends
                    .iter()
                    .filter(|o| (o.0 - e.0).hypot(o.1 - e.1) < 0.02)
                    .count();
                assert_eq!(here % 2, 0, "{k}: an open end at {e:?}: {shape:?}");
            }
            let size = |f: fn(&(f64, f64)) -> f64| {
                let v = shape.outline.iter().map(f);
                v.clone().fold(f64::NEG_INFINITY, f64::max) - v.fold(f64::INFINITY, f64::min)
            };
            let mut got = [size(|p| p.0), size(|p| p.1)];
            let b = plate.bounding_box();
            let mut want = [(b.max.x - b.min.x) * 10.0, (b.max.y - b.min.y) * 10.0];
            got.sort_by(f64::total_cmp);
            want.sort_by(f64::total_cmp);
            for (g, w) in got.iter().zip(want) {
                assert!((g - w).abs() < 0.03, "{k}: {got:?} against {want:?}");
            }
        }
    }
}
